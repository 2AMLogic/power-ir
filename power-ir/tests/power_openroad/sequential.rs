//! A three-register pipeline with an inverter between the first two stages
//! and one on the output. The fixture contains the complete Liberty, LEF,
//! Verilog, Tcl, version and reports of the external OpenROAD run. Captured
//! on x86-64 Linux (Xeon Platinum 8488C) with `26Q3-1510-g6cb3f2b704`.
//! Reproduce with `cargo test --test power_openroad sequential` and that
//! binary on PATH.
//!
//! Only the 100 MHz primary clock and the data input (duty 0.3, 0.2
//! toggles/cycle) receive activity. Leakage of the two inverters observes
//! the propagated duty. Every stage drives a known nonzero capacitance.
//! On this design the recorded switching powers correspond to 0.2 toggles
//! per cycle at each stage. Our independent samples have mismatch
//! probability 2 × 0.3 × 0.7 = 0.42, so each switching power differs by
//! exactly that rate ratio up to the oracle's rounding.
use super::*;
use power_ir::power::propagate_sequential_activity;

const SEQUENTIAL: &str = include_str!("../fixtures/report_power_openroad_sequential.txt");

fn report(capture: &Capture) -> Report {
    let lib = Library::parse(&capture.inputs["power.lib"]).unwrap();
    let options = power_ir::verilog::Options {
        supply_v: SUPPLY_V,
        default_activity: Activity::vectorless(1.0 / PERIOD_S),
        wire_capacitance_f: 0.0,
        slew_s: 15.0 * PS,
    };
    let mut design = power_ir::verilog::read(&capture.inputs["top.v"], &lib, &options)
        .unwrap()
        .netlist;
    for net in &mut design.nets {
        let (toggles, duty) = match net.name.as_str() {
            "clk" => (2.0, 0.5),
            "d" => (0.2, 0.3),
            "y" => {
                net.wire_capacitance_f = 5.0 * FF;
                continue;
            }
            _ => continue,
        };
        net.activity = Some(Activity::Aggregate {
            toggles_per_s: toggles / PERIOD_S,
            static_probability: duty,
        });
    }
    let result = propagate_sequential_activity(&lib, &design, &["clk"]);
    assert_eq!(result.diagnostics, Default::default());
    analyze(&lib, &result.netlist, Boundary::Clamp).unwrap()
}

#[test]
fn sequential_power_matches_duty_and_the_measured_rate_difference() {
    let capture = parse_capture(SEQUENTIAL);
    let oracle = Oracle::parse(
        &capture.reports[INSTANCES_COMMAND],
        &capture.reports[SUMMARY_COMMAND],
    )
    .unwrap();
    let ours = report(&capture);
    assert_eq!(ours.instances.len(), 5);
    let scaled = switching_scaled(&ours, 0.2 / 0.42);
    let mismatches = differences(&subjects(&scaled), &oracle);
    assert!(mismatches.is_empty(), "{}", joined(&mismatches));
    assert!(oracle.instances.values().all(|row| row.switching > 0.0));
}

#[test]
fn live_openroad_reproduces_the_sequential_capture() {
    let capture = parse_capture(SEQUENTIAL);
    let inputs: Vec<_> = capture
        .inputs
        .iter()
        .map(|(name, text)| (name.as_str(), text.clone()))
        .collect();
    let Some(run) = fresh_run_of(&std::env::current_dir().unwrap(), "sequential", &inputs) else {
        eprintln!("skipping: no {PROGRAM} executable on PATH");
        return;
    };
    let recorded = Oracle::parse(
        &capture.reports[INSTANCES_COMMAND],
        &capture.reports[SUMMARY_COMMAND],
    )
    .unwrap();
    let mismatches = differences(&oracle_subjects(&run.oracle), &recorded);
    assert!(mismatches.is_empty(), "{}", joined(&mismatches));
}
