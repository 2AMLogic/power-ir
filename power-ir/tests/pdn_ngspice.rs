//! Differential check of the resistive PDN DC solver against `ngspice`.
//!
//! Each test writes a fresh SPICE deck for a synthetic resistive mesh, runs
//! one `ngspice -b` operating point on it and compares every solved node
//! voltage with the printed value. The deck carries only the model's element
//! values, so the oracle never sees the solver's arithmetic. Without an
//! `ngspice` executable on `PATH` the tests skip.

use std::ffi::OsStr;
use std::fs;
use std::path::Path;

use power_ir::pdn::{DcSolution, Model, NodeId, SolveOptions};

#[path = "common/ngspice.rs"]
mod ngspice;

use ngspice::launch::Scratch;
use ngspice::ngspice_operating_point;

/// Largest accepted difference between a solver voltage and the ngspice
/// operating point, in volts.
const VOLTS_TOL: f64 = 1e-6;

/// Compares every solved node voltage with the ngspice operating point.
fn assert_matches_ngspice(case: &str, model: &Model, solution: &DcSolution) {
    let caller = std::env::current_dir().expect("caller directory");
    let search_path = std::env::var_os("PATH");
    let Some(oracle) = ngspice_operating_point(case, model, &caller, search_path.as_deref()) else {
        eprintln!("skipping `{case}`: no ngspice executable on PATH");
        return;
    };
    for (node, volts) in solution.voltages() {
        let reference = oracle[node.index()]
            .unwrap_or_else(|| panic!("{case}: ngspice prints no voltage for n{}", node.index()));
        assert!(
            (volts - reference).abs() <= VOLTS_TOL,
            "{case}: node `{}`: solver {volts} V, ngspice {reference} V",
            model.node(node).unwrap().name
        );
    }
}

fn next_ohms(seed: &mut u64) -> f64 {
    *seed = seed
        .wrapping_mul(6364136223846793005)
        .wrapping_add(1442695040888963407);
    0.005 + 0.015 * ((*seed >> 11) as f64 / (1u64 << 53) as f64)
}

/// An ideal pad feeding a ladder of segments with distributed sinks.
fn ideal_ladder() -> Model {
    let segment_ohms = [
        0.02, 0.05, 0.01, 0.1, 0.03, 0.2, 0.005, 0.07, 0.04, 0.15, 0.06,
    ];
    let sink_amps = [0.1, 0.2, 0.4, 0.3, 0.5, 0.05, 0.6, 0.25, 0.45, 0.35, 0.15];
    let mut model = Model::new();
    let rail: Vec<NodeId> = (0..=segment_ohms.len())
        .map(|k| model.add_node(format!("rail{k}")))
        .collect();
    model.add_ideal_pad(rail[0], 0.8);
    for (k, &ohms) in segment_ohms.iter().enumerate() {
        model.add_segment(rail[k], rail[k + 1], ohms);
    }
    for (k, &amps) in sink_amps.iter().enumerate() {
        model.add_current_sink(rail[k + 1], amps);
    }
    model
}

/// A Thevenin supply through a segment, a via and a second segment to a
/// tapped node that returns to an ideal 0 V pad, with one tap injecting
/// current and another on the pad node itself.
fn via_chain() -> Model {
    let mut model = Model::new();
    let src = model.add_node("M9[src]");
    let top = model.add_node("M9[top]");
    let bot = model.add_node("M5[bot]");
    let tap = model.add_node("M5[tap]");
    let gnd = model.add_node("VSS[gnd]");
    model.add_thevenin_pad(src, 1.0, 0.05);
    model.add_segment(src, top, 0.05);
    model.add_via(top, bot, 0.1);
    model.add_segment(bot, tap, 0.05);
    model.add_segment(tap, gnd, 0.25);
    model.add_ideal_pad(gnd, 0.0);
    model.add_current_sink(tap, 2.0);
    model.add_current_sink(bot, -0.5);
    model.add_current_sink(gnd, 0.25);
    model
}

/// Two 4x3 layers of segments tied by vias, fed by two Thevenin pads and
/// loaded with taps that draw and inject.
fn two_layer_mesh() -> Model {
    const ROWS: usize = 4;
    const COLS: usize = 3;
    let mut model = Model::new();
    let mut seed = 0xd00d_u64;
    let mut layer = |name: &str, seed: &mut u64| -> Vec<Vec<NodeId>> {
        let nodes: Vec<Vec<NodeId>> = (0..ROWS)
            .map(|r| {
                (0..COLS)
                    .map(|c| model.add_node(format!("{name}[{r},{c}]")))
                    .collect()
            })
            .collect();
        for r in 0..ROWS {
            for c in 0..COLS {
                if c + 1 < COLS {
                    model.add_segment(nodes[r][c], nodes[r][c + 1], next_ohms(seed));
                }
                if r + 1 < ROWS {
                    model.add_segment(nodes[r][c], nodes[r + 1][c], next_ohms(seed));
                }
            }
        }
        nodes
    };
    let top = layer("M9", &mut seed);
    let bottom = layer("M5", &mut seed);
    for (r, c) in [(0, 0), (1, 2), (2, 1), (3, 0), (3, 2)] {
        model.add_via(top[r][c], bottom[r][c], 0.002);
    }
    model.add_thevenin_pad(top[0][0], 1.0, 0.02);
    model.add_thevenin_pad(top[0][2], 0.98, 0.05);
    model.add_current_sink(bottom[1][1], 0.5);
    model.add_current_sink(bottom[2][0], 0.3);
    model.add_current_sink(bottom[3][2], -0.1);
    model.add_current_sink(top[3][2], 0.2);
    model.add_current_sink(top[2][1], 0.1);
    model
}

// Exercise the real launcher without requiring ngspice on the test host or
// mutating the process-wide PATH (other oracle tests may be running).
#[cfg(unix)]
#[test]
fn relative_path_finds_simulator_from_caller_directory() {
    use std::os::unix::fs::PermissionsExt;

    // Not the temporary directory, which may be mounted `noexec`. The colon
    // stands for a checkout path that cannot be listed in `PATH`.
    let dir = Path::new(env!("CARGO_TARGET_TMPDIR"))
        .join(format!("power-ir-ngspice-{}-two:tools", std::process::id()));
    fs::create_dir_all(&dir).expect("create simulator directory");
    let scratch = Scratch { dir };
    let executable = scratch.dir.join("ngspice");
    fs::write(
        &executable,
        "#!/bin/sh\n[ -f deck.cir ] || exit 1\nprintf 'Node Voltage\\nn0 0.5\\n\\n'\n",
    )
    .expect("write simulator fixture");
    fs::set_permissions(&executable, fs::Permissions::from_mode(0o755))
        .expect("make simulator fixture executable");

    let caller = std::env::current_dir()
        .expect("caller directory")
        .join(&scratch.dir);
    let mut model = Model::new();
    model.add_node("n0");
    for relative in [".", "", "missing:."] {
        assert_eq!(
            ngspice_operating_point("relative_path", &model, &caller, Some(OsStr::new(relative))),
            Some(vec![Some(0.5)])
        );
    }
    assert_eq!(
        ngspice_operating_point("missing_tool", &model, &caller, Some(OsStr::new("missing"))),
        None
    );
}

#[test]
fn ideal_supply_ladder_matches_ngspice_operating_point() {
    let model = ideal_ladder();
    let solution = model
        .solve(&SolveOptions::default())
        .expect("ladder solves");
    assert_matches_ngspice("ideal_supply_ladder", &model, &solution);
}

#[test]
fn via_chain_with_thevenin_and_ideal_supplies_matches_ngspice_operating_point() {
    let model = via_chain();
    let solution = model
        .solve(&SolveOptions::default())
        .expect("via chain solves");
    assert_matches_ngspice(
        "via_chain_with_thevenin_and_ideal_supplies",
        &model,
        &solution,
    );
}

#[test]
fn two_layer_mesh_with_thevenin_pads_matches_ngspice_operating_point() {
    let model = two_layer_mesh();
    let solution = model
        .solve(&SolveOptions::default())
        .expect("two-layer mesh solves");
    assert_matches_ngspice("two_layer_mesh_with_thevenin_pads", &model, &solution);
}
