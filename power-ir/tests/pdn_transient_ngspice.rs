//! Differential check of the transient PDN solver against `ngspice`.
//!
//! The test writes a SPICE deck of the transient fixture of `common`: every
//! resistive element of the model, a voltage source behind a series
//! resistance and inductance for each supply, the capacitances with their
//! series resistances, constant current sources for the taps and
//! piecewise-linear current sources for the waveforms. It runs one
//! `ngspice -b` transient analysis of `steps` steps and compares the voltage
//! of every node at every step end with the printed value. The deck carries
//! only the input values, so the oracle never sees the solver's arithmetic.
//! Without an `ngspice` executable on `PATH` the test skips.

mod transient_mesh;

use std::ffi::OsStr;
use std::fs;
use std::io::ErrorKind;
use std::path::{Path, PathBuf};
use std::process::Command;

use power_ir::pdn::transient::{Dynamics, Method, TransientOptions};
use power_ir::pdn::{BranchKind, Model, NodeId, Pad, SolveOptions};
use transient_mesh::{transient_mesh, MESH_STEP, MESH_STEPS};

/// Largest accepted difference between a solver voltage and the `ngspice`
/// transient at a step end, in volts. `ngspice` chooses its own internal
/// steps, which it keeps far below the output step, so the difference is
/// the solver's truncation error: backward Euler is within 8e-5 V of the
/// reference on the fixture and TR-BDF2 within 3e-6 V.
fn tolerance(method: Method) -> f64 {
    match method {
        Method::BackwardEuler => 2e-4,
        Method::TrBdf2 => 1e-5,
    }
}

/// A deck directory that removes itself when the test is done with it.
struct Scratch {
    dir: PathBuf,
}

impl Drop for Scratch {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.dir);
    }
}

/// The SPICE deck of `model` and `dynamics`: model node `i` becomes `n{i}`,
/// the source of a supply `s{k}`, the node between its resistance and
/// inductance `x{k}`, the capacitance node of a capacitance behind a
/// resistance `c{k}`, and the ground reference is the SPICE node `0`.
fn deck(model: &Model, dynamics: &Dynamics, step: f64, steps: usize) -> String {
    let node = |id: NodeId| format!("n{}", id.index());
    let vectors = (0..model.node_count())
        .map(|index| format!("v(n{index})"))
        .collect::<Vec<_>>()
        .join(" ");
    let mut lines = format!(
        "* power-ir transient PDN differential deck\n.control\nset numdgt=15\ntran {step} {}\nwrdata out.txt {vectors}\n.endc\n",
        steps as f64 * step
    );
    for (k, branch) in model.branches().iter().enumerate() {
        let name = match branch.kind {
            BranchKind::Segment => "Rb",
            BranchKind::Via => "Rv",
        };
        lines.push_str(&format!(
            "{name}{k} {} {} {}\n",
            node(branch.a),
            node(branch.b),
            branch.resistance
        ));
    }
    for (k, pad) in model.pads().iter().enumerate() {
        match *pad {
            Pad::Ideal { node: id, volts } => {
                lines.push_str(&format!("Vi{k} {} 0 {volts}\n", node(id)));
            }
            Pad::Thevenin {
                node: id,
                volts,
                resistance,
            } => {
                lines.push_str(&format!(
                    "Vt{k} t{k} 0 {volts}\nRt{k} {} t{k} {resistance}\n",
                    node(id)
                ));
            }
        }
    }
    for (k, supply) in dynamics.supplies.iter().enumerate() {
        lines.push_str(&format!(
            "Vs{k} s{k} 0 {}\nRs{k} s{k} x{k} {}\nLs{k} x{k} {} {}\n",
            supply.volts,
            supply.resistance,
            node(supply.node),
            supply.inductance
        ));
    }
    for (k, capacitor) in dynamics.capacitors.iter().enumerate() {
        if capacitor.series_resistance > 0.0 {
            lines.push_str(&format!(
                "Rc{k} {} c{k} {}\nCc{k} c{k} 0 {}\n",
                node(capacitor.node),
                capacitor.series_resistance,
                capacitor.farads
            ));
        } else {
            lines.push_str(&format!(
                "Cc{k} {} 0 {}\n",
                node(capacitor.node),
                capacitor.farads
            ));
        }
    }
    for (k, tap) in model.current_taps().iter().enumerate() {
        lines.push_str(&format!("Ic{k} {} 0 {}\n", node(tap.node), tap.current));
    }
    for (k, waveform) in dynamics.waveforms.iter().enumerate() {
        let points = waveform
            .points
            .iter()
            .map(|(time, amps)| format!("{time} {amps}"))
            .collect::<Vec<_>>()
            .join(" ");
        lines.push_str(&format!("Iw{k} {} 0 PWL({points})\n", node(waveform.node)));
    }
    // `interp` reports the solution at every multiple of the step.
    lines.push_str(".options interp\n.end\n");
    lines
}

/// The rows of a `wrdata` file, which prints the time before every vector:
/// `(time, [voltage of each node])`.
fn rows(output: &str, nodes: usize) -> Result<Vec<(f64, Vec<f64>)>, &'static str> {
    let mut rows = Vec::new();
    for line in output.lines().filter(|line| !line.trim().is_empty()) {
        let fields = line.split_whitespace().collect::<Vec<_>>();
        if fields.len() != 2 * nodes {
            return Err("has a row with the wrong number of columns");
        }
        let mut parsed = Vec::with_capacity(fields.len());
        for field in &fields {
            let value: f64 = field.parse().map_err(|_| "prints an unreadable number")?;
            if !value.is_finite() {
                return Err("prints a non-finite number");
            }
            parsed.push(value);
        }
        let volts = (0..nodes).map(|k| parsed[2 * k + 1]).collect();
        rows.push((parsed[0], volts));
    }
    if rows.is_empty() {
        return Err("has no rows");
    }
    Ok(rows)
}

/// Where to look for `ngspice`: each entry of `search_path`, `PATH` itself
/// when `None`, resolved against `caller` as a shell would.
#[derive(Debug, Clone, Copy)]
struct Lookup<'a> {
    caller: &'a Path,
    search_path: Option<&'a OsStr>,
}

/// Runs one `ngspice -b` transient of `steps` steps over `step` and returns
/// the node voltages at every step end, by node index, or `None` when no
/// `ngspice` is installed.
fn ngspice_transient(
    case: &str,
    model: &Model,
    dynamics: &Dynamics,
    step: f64,
    steps: usize,
    lookup: Lookup<'_>,
) -> Option<Result<Vec<Vec<f64>>, String>> {
    let dir = std::env::temp_dir().join(format!(
        "power-ir-ngspice-tran-{}-{case}",
        std::process::id()
    ));
    fs::create_dir(&dir).expect("create the deck directory");
    let scratch = Scratch { dir };
    fs::write(
        scratch.dir.join("deck.cir"),
        deck(model, dynamics, step, steps),
    )
    .expect("write the deck");
    // Resolve relative (including empty) PATH entries against the caller,
    // before the simulator changes into the scratch directory.
    let candidates: Vec<PathBuf> = match lookup.search_path {
        Some(search_path) => std::env::split_paths(search_path)
            .map(|entry| lookup.caller.join(entry).join("ngspice"))
            .collect(),
        None => vec![PathBuf::from("ngspice")],
    };
    let mut denied = None;
    let output = candidates.iter().find_map(|program| {
        match Command::new(program)
            .args(["-b", "-n"])
            .arg("deck.cir")
            .current_dir(&scratch.dir)
            .output()
        {
            Ok(output) => Some(output),
            Err(error) => match error.kind() {
                ErrorKind::NotFound | ErrorKind::NotADirectory => None,
                ErrorKind::PermissionDenied => {
                    denied = Some(error);
                    None
                }
                _ => panic!("{case}: cannot run ngspice: {error}"),
            },
        }
    });
    let Some(output) = output else {
        if let Some(error) = denied {
            panic!("{case}: cannot run ngspice: {error}");
        }
        return None;
    };
    let stdout = String::from_utf8_lossy(&output.stdout);
    let stderr = String::from_utf8_lossy(&output.stderr);
    if !output.status.success() {
        return Some(Err(format!(
            "{case}: ngspice {}:\n{stdout}\n{stderr}",
            output.status
        )));
    }
    let written = fs::read_to_string(scratch.dir.join("out.txt"))
        .map_err(|error| format!("{case}: ngspice wrote no data: {error}"));
    let table = written.and_then(|written| {
        rows(&written, model.node_count())
            .map_err(|message| format!("{case}: ngspice output {message}:\n{stdout}\n{stderr}"))
    });
    Some(table.map(|rows| {
        let mut by_node = vec![Vec::new(); model.node_count()];
        for (time, volts) in rows {
            let index = (time / step).round();
            if (time - index * step).abs() > 1e-6 * step || index < 0.0 || index > steps as f64 {
                panic!("{case}: ngspice reports time {time}, which is not on the grid");
            }
            for (node, &voltage) in volts.iter().enumerate() {
                by_node[node].push(voltage);
            }
        }
        by_node
    }))
}

/// Compares the voltage of every node of `probes` at every step end with the
/// `ngspice` transient found through `lookup`.
fn assert_matches_ngspice(
    case: &str,
    model: &Model,
    dynamics: &Dynamics,
    options: &TransientOptions,
    steps: usize,
    probes: &[NodeId],
    lookup: Lookup<'_>,
) {
    let Some(reference) = ngspice_transient(case, model, dynamics, options.step, steps, lookup)
    else {
        eprintln!("skipping `{case}`: no ngspice executable on PATH");
        return;
    };
    let reference = reference.unwrap_or_else(|message| panic!("{message}"));
    let result = model
        .transient(dynamics, options, probes)
        .expect("the run solves");
    assert!(result.charge.conserves_charge());
    let per_step = if options.method == Method::TrBdf2 {
        2
    } else {
        1
    };
    let mut worst = 0.0_f64;
    for (node, volts) in probes.iter().zip(&reference) {
        let ends: Vec<f64> = result
            .waveform_by_index(node.index())
            .expect("the node was named")
            .iter()
            .step_by(per_step)
            .map(|sample| sample.voltage)
            .collect();
        assert_eq!(ends.len(), volts.len(), "{case}: node {}", node.index());
        for (k, (&solver, &ngspice)) in ends.iter().zip(volts).enumerate() {
            worst = worst.max((solver - ngspice).abs());
            assert!(
                (solver - ngspice).abs() <= tolerance(options.method),
                "{case}: node `{}` at step {k}: solver {solver} V, ngspice {ngspice} V",
                model.node(*node).unwrap().name
            );
        }
    }
    eprintln!("{case}: largest difference {worst:.3e} V");
}

#[test]
fn two_layer_mesh_matches_ngspice_transient() {
    let (model, dynamics, nodes) = transient_mesh(MESH_STEP);
    let caller = std::env::current_dir().expect("caller directory");
    let search_path = std::env::var_os("PATH");
    let lookup = Lookup {
        caller: &caller,
        search_path: search_path.as_deref(),
    };
    for method in [Method::BackwardEuler, Method::TrBdf2] {
        let options = TransientOptions {
            method,
            step: MESH_STEP,
            stop: MESH_STEPS as f64 * MESH_STEP,
            solve: SolveOptions::default(),
            max_items: 8,
        };
        assert_matches_ngspice(
            &format!("two_layer_mesh_{method}"),
            &model,
            &dynamics,
            &options,
            MESH_STEPS,
            &nodes,
            lookup,
        );
    }
}

/// A one-node network: a 1 V Thevenin pad through 0.1 ohm, 1 nF to ground
/// and a 0.5 A ramp over the only step, which ends with the node near
/// 0.975 V under backward Euler.
fn one_node() -> (Model, Dynamics, Vec<NodeId>, TransientOptions) {
    let mut model = Model::new();
    let rail = model.add_node("rail");
    model.add_thevenin_pad(rail, 1.0, 0.1);
    let mut dynamics = Dynamics::new();
    dynamics.add_capacitor(rail, 1e-9, 0.0);
    dynamics.add_waveform(rail, [(0.0, 0.0), (1e-10, 0.5)]);
    let options = TransientOptions {
        method: Method::BackwardEuler,
        step: 1e-10,
        stop: 1e-10,
        solve: SolveOptions::default(),
        max_items: 8,
    };
    (model, dynamics, vec![rail], options)
}

/// A stand-in for `ngspice` that writes `output` to `out.txt` when run in a
/// directory holding `deck.cir`, in a directory whose name holds a colon so
/// that it can only be reached through a `PATH` entry resolved against the
/// caller.
fn simulator(output: &str, name: &str) -> Scratch {
    #[cfg(unix)]
    use std::os::unix::fs::PermissionsExt;

    // Not the temporary directory, which may be mounted `noexec`.
    let dir = Path::new(env!("CARGO_TARGET_TMPDIR")).join(format!(
        "power-ir-ngspice-tran-{}-{name}:tools",
        std::process::id()
    ));
    fs::create_dir_all(&dir).expect("create simulator directory");
    let scratch = Scratch { dir };
    fs::write(
        scratch.dir.join("ngspice"),
        format!("#!/bin/sh\n[ -f deck.cir ] || exit 1\nprintf '{output}' > out.txt\n"),
    )
    .expect("write simulator fixture");
    #[cfg(unix)]
    fs::set_permissions(
        scratch.dir.join("ngspice"),
        fs::Permissions::from_mode(0o755),
    )
    .expect("make simulator fixture executable");
    scratch
}

fn caller_of(scratch: &Scratch) -> std::path::PathBuf {
    std::env::current_dir()
        .expect("caller directory")
        .join(&scratch.dir)
}

// Exercise the real launcher without requiring ngspice on the test host or
// mutating the process-wide PATH (other oracle tests may be running).
#[cfg(unix)]
#[test]
fn relative_path_finds_simulator_from_caller_directory() {
    let (model, dynamics, _, _) = one_node();
    // `wrdata` prints the time before each vector it is asked for: two
    // columns for one node.
    let _scratch = simulator("0.0 1.0\\n1e-10 0.95\\n", "launch");
    let caller = caller_of(&_scratch);
    for relative in [".", "", "missing:."] {
        let lookup = Lookup {
            caller: &caller,
            search_path: Some(OsStr::new(relative)),
        };
        assert_eq!(
            ngspice_transient("relative_path", &model, &dynamics, 1e-10, 1, lookup)
                .map(|table| table.map(|_| ())),
            Some(Ok(())),
            "{relative}"
        );
    }
    let lookup = Lookup {
        caller: &caller,
        search_path: Some(OsStr::new("missing")),
    };
    assert_eq!(
        ngspice_transient("missing_tool", &model, &dynamics, 1e-10, 1, lookup)
            .map(|table| table.map(|_| ())),
        None
    );
}

#[cfg(unix)]
#[test]
fn comparison_skips_without_a_simulator() {
    let (model, dynamics, nodes, options) = one_node();
    let scratch = simulator("0.0 1.0\\n1e-10 0.0\\n", "skip");
    assert_matches_ngspice(
        "skip",
        &model,
        &dynamics,
        &options,
        1,
        &nodes,
        Lookup {
            caller: &caller_of(&scratch),
            search_path: Some(OsStr::new("missing")),
        },
    );
}

#[cfg(unix)]
#[test]
#[should_panic(expected = "solver 0.975 V, ngspice 0.25 V")]
fn comparison_fails_on_a_mismatch() {
    let (model, dynamics, nodes, options) = one_node();
    let scratch = simulator("0.0 1.0\\n1e-10 0.25\\n", "wrong");
    assert_matches_ngspice(
        "wrong",
        &model,
        &dynamics,
        &options,
        1,
        &nodes,
        Lookup {
            caller: &caller_of(&scratch),
            search_path: Some(OsStr::new(".")),
        },
    );
}

#[cfg(unix)]
#[test]
#[should_panic(expected = "has a row with the wrong number of columns")]
fn comparison_fails_on_an_unreadable_table() {
    let (model, dynamics, nodes, options) = one_node();
    let scratch = simulator("garbage\\n", "garbage");
    assert_matches_ngspice(
        "garbage",
        &model,
        &dynamics,
        &options,
        1,
        &nodes,
        Lookup {
            caller: &caller_of(&scratch),
            search_path: Some(OsStr::new(".")),
        },
    );
}

#[test]
fn wrdata_rows_pair_every_vector_with_its_time() {
    let parsed = rows("0 1 0 1\n1e-10 2 1e-10 3\n", 2).expect("two rows");
    assert_eq!(parsed.len(), 2);
    assert_eq!((parsed[0].0, parsed[0].1.clone()), (0.0, vec![1.0, 1.0]));
    assert_eq!((parsed[1].0, parsed[1].1.clone()), (1e-10, vec![2.0, 3.0]));
    assert_eq!(rows("", 1), Err("has no rows"));
    assert_eq!(
        rows("0 1\n", 2),
        Err("has a row with the wrong number of columns")
    );
    assert_eq!(rows("0 x\n", 1), Err("prints an unreadable number"));
    assert_eq!(rows("0 inf\n", 1), Err("prints a non-finite number"));
}
