//! Times the DC solve on a generated PDN grid and compares one with OpenROAD
//! `psm`. The method and the recorded results are in `docs/pdn-scaling.md`.
//!
//! ```text
//! cargo run --release -p power-ir --example pdn_grid -- bench STRAPS PITCH OFFSET MEAN_UA
//! cargo run --release -p power-ir --example pdn_grid -- psm STRAPS PITCH OFFSET MEAN_UA
//! ```
//!
//! `MEAN_UA` is the mean load at a crossing in microamperes; the other
//! arguments are the fields of `Grid` in `tests/common/grid.rs`.
//!
//! Each prints one JSON object. OpenROAD runs as an outside program only: this
//! file writes its own input files and reads what it writes.

use std::fs;
use std::time::Instant;

use power_ir::pdn::SolveOptions;
use serde_json::json;

#[path = "../tests/common/grid.rs"]
mod grid;
#[path = "../tests/common/lef.rs"]
mod lef;
#[path = "../tests/common/openroad.rs"]
mod openroad;

use grid::{track, Grid, DBU, M1_OHM_SQ, M2_OHM_SQ, SUPPLY_V, VIA_OHM, WIDTH_UM};
use openroad::{Openroad, Scratch, PROGRAM};

/// The resistor `psm` puts in front of every instance terminal.
const TERMINAL_OHM: f64 = 1e-3;
/// Agreement required of a terminal voltage, in volts. `psm` prints six
/// decimals, a rounding of up to `5e-7` V.
const VOLTS_TOL: f64 = 1e-6;
const ARGS: &[&str] = &["-no_init", "-exit", "pdn.tcl"];

/// Peak resident memory of this process in MiB (Linux `VmHWM`).
fn peak_rss_mib() -> Option<f64> {
    let status = fs::read_to_string("/proc/self/status").ok()?;
    let line = status.lines().find_map(|l| l.strip_prefix("VmHWM:"))?;
    let kib: f64 = line.split_whitespace().next()?.parse().ok()?;
    Some(kib / 1024.0)
}

fn profile() -> &'static str {
    if cfg!(debug_assertions) {
        "debug"
    } else {
        "release"
    }
}

fn bench(grid: Grid) {
    let options = SolveOptions::default();
    let start = Instant::now();
    let (model, _) = grid.network(None);
    let build_s = start.elapsed().as_secs_f64();
    let build_rss = peak_rss_mib();
    let start = Instant::now();
    let result = model.solve(&options);
    let solve_s = start.elapsed().as_secs_f64();
    let mut record = json!({
        "straps": grid.straps,
        "pad_pitch": grid.pad_pitch,
        "pad_offset": grid.pad_offset,
        "pads": grid.pad_count(),
        "mean_load_a": grid.mean_load_amps,
        "nodes": model.node_count(),
        "profile": profile(),
        "build_s": build_s,
        "solve_s": solve_s,
        "peak_rss_after_build_mib": build_rss,
        "peak_rss_mib": peak_rss_mib(),
    });
    match result {
        Ok(solution) => {
            record["converged"] = json!(true);
            record["iterations"] = json!(solution.iterations());
            record["relative_residual"] = json!(solution.residual_norm() / solution.rhs_norm());
            record["worst_drop_v"] = json!(solution
                .voltages()
                .map(|(_, v)| SUPPLY_V - v)
                .fold(0.0, f64::max));
        }
        Err(error) => {
            record["converged"] = json!(false);
            record["error"] = json!(error.to_string());
        }
    }
    println!("{record}");
}

fn def(grid: Grid) -> String {
    let n = grid.straps;
    let die = (grid.strap_end() + 10) * DBU;
    let mut text = format!(
        "VERSION 5.8 ;\nDIVIDERCHAR \"/\" ;\nBUSBITCHARS \"[]\" ;\nDESIGN top ;\n\
         UNITS DISTANCE MICRONS {DBU} ;\nDIEAREA ( 0 0 ) ( {die} {die} ) ;\n\
         COMPONENTS {} ;\n",
        n * n
    );
    // A 1 um cell centred on the crossing.
    for i in 0..n {
        for j in 0..n {
            text.push_str(&format!(
                "- u{i}_{j} load + PLACED ( {} {} ) N ;\n",
                track(i) * DBU - DBU / 2,
                track(j) * DBU - DBU / 2
            ));
        }
    }
    let width = WIDTH_UM * DBU;
    let (first, last) = (track(0) * DBU, track(n - 1) * DBU);
    let end = grid.strap_end() * DBU;
    let mut routes = Vec::new();
    for k in 0..n {
        let at = track(k) * DBU;
        routes.push(format!("M1 {width} ( {first} {at} ) ( {last} {at} )"));
        routes.push(format!("M2 {width} ( {at} 0 ) ( {at} {end} )"));
    }
    for i in 0..n {
        for j in 0..n {
            let (x, y) = (track(i) * DBU, track(j) * DBU);
            routes.push(format!("M1 0 ( {x} {y} ) via12"));
        }
    }
    text.push_str(&format!(
        "END COMPONENTS\nSPECIALNETS 1 ;\n- VDD ( * VDD ) + USE POWER\n + ROUTED {}\n ;\nEND SPECIALNETS\nEND DESIGN\n",
        routes.join("\n   NEW ")
    ));
    text
}

fn sources(grid: Grid) -> String {
    let mut text = String::new();
    for i in grid.pad_indices() {
        for j in grid.pad_indices() {
            text.push_str(&format!("{},{},0.1,{SUPPLY_V}\n", track(i), track(j)));
        }
    }
    text
}

fn tcl(grid: Grid) -> String {
    let mut text = format!(
        "read_lef pdn.lef\nread_def pdn.def\nset_pdnsim_net_voltage -net VDD -voltage {SUPPLY_V}\n"
    );
    for i in 0..grid.straps {
        for j in 0..grid.straps {
            text.push_str(&format!(
                "set_pdnsim_inst_power -inst u{i}_{j} -power {}\n",
                grid.load_amps(i, j) * SUPPLY_V
            ));
        }
    }
    text.push_str(
        "analyze_power_grid -net VDD -vsrc sources.csv -voltage_file volts.rpt\n\
         write_pg_spice -net VDD -vsrc sources.csv pg.sp\n",
    );
    text
}

/// What one run of `psm` reports.
struct Theirs {
    version: String,
    seconds: f64,
    /// Terminal voltage of the load at `(i, j)` at index `i * straps + j`.
    volts: Vec<Option<f64>>,
    /// `Worstcase IR drop` of the console summary, as printed.
    worst_drop: String,
    /// Sorted node names of the voltage sources in the extracted netlist.
    sources: Vec<String>,
}

fn run_psm(grid: Grid) -> Theirs {
    let caller = std::env::current_dir().expect("caller directory");
    let openroad = Openroad::new(&caller);
    let version = openroad
        .run(&["-version"], &std::env::temp_dir())
        .expect("openroad on PATH");
    let scratch = Scratch::new("psm-grid");
    let lef = lef::lef("VDD", "POWER", DBU, M1_OHM_SQ, VIA_OHM, M2_OHM_SQ);
    for (name, content) in [
        ("pdn.lef", lef),
        ("pdn.def", def(grid)),
        ("sources.csv", sources(grid)),
        ("pdn.tcl", tcl(grid)),
    ] {
        fs::write(scratch.dir.join(name), content).expect("write a file of the run");
    }
    let start = Instant::now();
    let output = openroad.run(ARGS, &scratch.dir).expect("openroad on PATH");
    let seconds = start.elapsed().as_secs_f64();
    let stdout = String::from_utf8_lossy(&output.stdout);
    assert!(
        output.status.success(),
        "{PROGRAM} exited with {}:\n{stdout}\n{}",
        output.status,
        String::from_utf8_lossy(&output.stderr)
    );
    let read = |name: &str| {
        fs::read_to_string(scratch.dir.join(name))
            .unwrap_or_else(|error| panic!("no readable {name}: {error}\n{stdout}"))
    };

    let n = grid.straps;
    let mut volts = vec![None; n * n];
    for line in read("volts.rpt").lines().skip(1) {
        let fields: Vec<&str> = line.split(',').collect();
        let [instance, "VDD", "M1", x, y, value] = fields[..] else {
            panic!("unexpected voltage row {line:?}");
        };
        let (i, j) = instance
            .strip_prefix('u')
            .and_then(|rest| rest.split_once('_'))
            .expect("an instance name");
        let (i, j): (usize, usize) = (i.parse().unwrap(), j.parse().unwrap());
        assert_eq!(
            (x.parse::<f64>().unwrap(), y.parse::<f64>().unwrap()),
            (track(i) as f64, track(j) as f64),
            "{line}"
        );
        let slot = &mut volts[i * n + j];
        assert!(slot.replace(value.parse().unwrap()).is_none(), "{line}");
    }
    let worst_drop = stdout
        .lines()
        .find_map(|line| line.strip_prefix("Worstcase IR drop:"))
        .and_then(|rest| rest.split_whitespace().next())
        .unwrap_or_else(|| panic!("no worst drop in {stdout}"))
        .to_owned();
    let mut placed: Vec<String> = read("pg.sp")
        .lines()
        .filter(|line| line.starts_with('V'))
        .map(|line| line.split_whitespace().nth(1).expect("a node").to_owned())
        .collect();
    placed.sort_unstable();
    Theirs {
        version: String::from_utf8_lossy(&version.stdout).trim().to_owned(),
        seconds,
        volts,
        worst_drop,
        sources: placed,
    }
}

fn psm(grid: Grid) {
    let (model, terminals) = grid.network(Some(TERMINAL_OHM));
    let solution = model
        .solve(&SolveOptions::default())
        .expect("the grid solves");
    let theirs = run_psm(grid);

    let mut requested: Vec<String> = grid
        .pad_indices()
        .flat_map(|i| {
            grid.pad_indices()
                .map(move |j| format!("Node_M2_{}_{}", track(i) * DBU, track(j) * DBU))
        })
        .collect();
    requested.sort_unstable();
    assert_eq!(theirs.sources, requested, "{PROGRAM} moved a source");

    let mut differences = Vec::with_capacity(terminals.len());
    let mut worst = [0.0_f64; 2];
    for (&node, &value) in terminals.iter().zip(&theirs.volts) {
        let ours = solution.voltage(node).expect("a solved node");
        let value = value.expect("every load terminal is reported");
        differences.push((ours - value).abs());
        worst[0] = worst[0].max(SUPPLY_V - ours);
        worst[1] = worst[1].max(SUPPLY_V - value);
    }
    differences.sort_unstable_by(f64::total_cmp);
    let count = differences.len();
    let at = |percent: usize| differences[(count - 1) * percent / 100];
    let record = json!({
        "program": PROGRAM,
        "version": theirs.version,
        "command": format!("{PROGRAM} {}", ARGS.join(" ")),
        "program_wall_s": theirs.seconds,
        "straps": grid.straps,
        "pad_pitch": grid.pad_pitch,
        "pad_offset": grid.pad_offset,
        "pads": grid.pad_count(),
        "mean_load_a": grid.mean_load_amps,
        "nodes": model.node_count(),
        "profile": profile(),
        "iterations": solution.iterations(),
        "terminals_compared": count,
        "worst_terminal_drop_v": { "power_ir": worst[0], "psm": worst[1], "difference": (worst[0] - worst[1]).abs() },
        "summary_worst_drop_printed": theirs.worst_drop,
        "power_ir_worst_drop_all_nodes_v": solution.voltages().map(|(_, v)| SUPPLY_V - v).fold(0.0, f64::max),
        "difference_v": {
            "max": differences[count - 1],
            "mean": differences.iter().sum::<f64>() / count as f64,
            "median": at(50),
            "p90": at(90),
            "p99": at(99),
        },
        "tolerance_v": VOLTS_TOL,
        "over_tolerance": differences.iter().filter(|&&d| d > VOLTS_TOL).count(),
    });
    println!("{record}");
    assert!(
        differences[count - 1] <= VOLTS_TOL,
        "a terminal differs by more than {VOLTS_TOL} V"
    );
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let usage = "usage: pdn_grid bench|psm STRAPS PAD_PITCH PAD_OFFSET MEAN_UA";
    let [mode, straps, pad_pitch, pad_offset, mean_ua] = &args[..] else {
        panic!("{usage}");
    };
    let number = |text: &str| text.parse::<usize>().expect(usage);
    let grid = Grid {
        straps: number(straps),
        pad_pitch: number(pad_pitch),
        pad_offset: number(pad_offset),
        mean_load_amps: mean_ua.parse::<f64>().expect(usage) * 1e-6,
    };
    assert!(grid.pad_pitch > 0 && grid.pad_count() > 0, "{usage}");
    match mode.as_str() {
        "bench" => bench(grid),
        "psm" => psm(grid),
        _ => panic!("{usage}"),
    }
}
