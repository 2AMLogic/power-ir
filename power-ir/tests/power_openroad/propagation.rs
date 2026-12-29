//! Differential check of propagated activity: both tools are given activity
//! on the primary inputs only and estimate every other net themselves.
//!
//! The design is original:
//!
//! ```text
//! in_a -> u1 inv -> n1 -+
//! in_b -----------------+- u2 xor2 -> n2 -+
//! in_c -----------------------------------+- u3 and2 -> n3 -> u4 inv -> out -> u5 sink
//! ```
//!
//! No net reconverges, so the local independence approximation of `power` is
//! exact for the design's logic. `u3` and `u4` have state-dependent leakage,
//! which follows the propagated duty of their inputs, and every driven net
//! has a known load whose switching power follows the propagated density.
//! Internal energies are on input pins and on the single-input output arcs
//! and both arcs of the two-input cells.
//!
//! # A difference this design avoids
//!
//! `power` shares the output transitions of a cell between its arcs in
//! proportion to the related nets' toggle rates. Given `function`,
//! OpenROAD `26Q3-1510-g6cb3f2b704` was observed to share them in proportion
//! to each rate times the probability that the output is sensitized to that
//! input: with `u3`'s `A` slew at 15 ps and `B` at 25 ps its internal power
//! matched a share of 0.5205 for `A`, against 0.4783 by rate, 1% lower in
//! total than `power` for `u3`. The two shares coincide for XOR. Both inputs
//! of `u3` have one slew here, so its arcs cost the same and the share does
//! not matter. This check therefore does not cover the arc split.
//!
//! The capture is `fixtures/report_power_openroad_propagation.txt`; the
//! harness, the tolerance [`REL_TOL`] and the parsers are the parent's. The
//! largest relative difference of the capture is printed by
//! `propagated_capture_agrees_with_power_ir`.

use power_ir::power::propagate_activity;

use super::*;

const CAPTURE: &str = include_str!("../fixtures/report_power_openroad_propagation.txt");

/// Toggles per cycle and static probability of each primary input.
const INPUTS: &[(&str, f64, f64)] = &[("in_a", 0.2, 0.3), ("in_b", 0.35, 0.8), ("in_c", 0.6, 0.45)];

/// The driven nets: name, wire capacitance in femtofarads and slew in
/// picoseconds of the driver.
const DRIVEN: &[(&str, f64, f64)] = &[
    ("n1", 2.0, 30.0),
    ("n2", 1.5, 25.0),
    ("n3", 0.5, 25.0),
    ("out", 4.0, 30.0),
];

/// Slew of every primary input in picoseconds.
const INPUT_SLEW_PS: f64 = 25.0;

/// Instance, cell, input pins with their nets, and output net.
type Gate = (
    &'static str,
    &'static str,
    &'static [(&'static str, &'static str)],
    Option<&'static str>,
);

const GATES: &[Gate] = &[
    ("u1", "inv", &[("A", "in_a")], Some("n1")),
    ("u2", "xor2", &[("A", "n1"), ("B", "in_b")], Some("n2")),
    ("u3", "and2", &[("A", "n2"), ("B", "in_c")], Some("n3")),
    ("u4", "inv", &[("A", "n3")], Some("out")),
    ("u5", "sink", &[("I", "out")], None),
];

/// Cell, input pins, Liberty function, timing sense, output slew in
/// picoseconds and the leakage groups.
type Logic = (
    &'static str,
    &'static [&'static str],
    &'static str,
    &'static str,
    f64,
    &'static str,
);

const LOGIC: &[Logic] = &[
    (
        "inv",
        &["A"],
        "!A",
        "negative_unate",
        30.0,
        "leakage_power () { when : \"A\" ; value : 11.0 ; }",
    ),
    ("xor2", &["A", "B"], "A^B", "non_unate", INPUT_SLEW_PS, ""),
    (
        "and2",
        &["A", "B"],
        "A&B",
        "positive_unate",
        25.0,
        "leakage_power () { when : \"A&B\" ; value : 40.0 ; }\n    \
         leakage_power () { when : \"!A&!B\" ; value : 1.0 ; }",
    ),
];

/// `inv` drives both `n1` and `out`, so both have its slew.
fn liberty() -> String {
    let header = &LIBERTY[..LIBERTY.find("  cell (inv)").expect("the shared header")];
    let mut text = header.to_owned();
    let pg = "pg_pin (VDD) { voltage_name : VDD ; pg_type : primary_power ; }\n    \
              pg_pin (VSS) { voltage_name : VSS ; pg_type : primary_ground ; }";
    for (name, inputs, function, sense, slew, leakage) in LOGIC {
        text.push_str(&format!(
            "  cell ({name}) {{\n    area : 1.0 ;\n    cell_leakage_power : 5.0 ;\n    \
             {leakage}\n    {pg}\n"
        ));
        for pin in *inputs {
            text.push_str(&format!(
                "    pin ({pin}) {{\n      direction : input ;\n      capacitance : 2.0 ;\n      \
                 internal_power () {{\n        rise_power (scalar) {{ values (\"0.5\") ; }}\n        \
                 fall_power (scalar) {{ values (\"1.5\") ; }}\n      }}\n    }}\n"
            ));
        }
        text.push_str(&format!(
            "    pin (Y) {{\n      direction : output ;\n      function : \"{function}\" ;\n"
        ));
        for pin in *inputs {
            text.push_str(&format!(
                "      internal_power () {{\n        related_pin : \"{pin}\" ;\n        \
                 rise_power (sl) {{ values (\"1, 2, 4\", \"2, 4, 8\", \"3, 6, 12\") ; }}\n        \
                 fall_power (sl) {{ values (\"2, 3, 5\", \"4, 7, 11\", \"6, 10, 16\") ; }}\n      }}\n      \
                 timing () {{\n        related_pin : \"{pin}\" ;\n        timing_sense : {sense} ;\n        \
                 timing_type : combinational ;\n        cell_rise (scalar) {{ values (\"20\") ; }}\n        \
                 cell_fall (scalar) {{ values (\"20\") ; }}\n        \
                 rise_transition (scalar) {{ values (\"{slew}\") ; }}\n        \
                 fall_transition (scalar) {{ values (\"{slew}\") ; }}\n      }}\n"
            ));
        }
        text.push_str("    }\n  }\n");
    }
    text.push_str(&format!(
        "  cell (sink) {{\n    area : 1.0 ;\n    {pg}\n    \
         pin (I) {{ direction : input ; capacitance : 6.0 ; }}\n  }}\n}}\n"
    ));
    text
}

fn lef() -> String {
    let mut text = super::lef();
    text.truncate(text.find("MACRO").expect("the shared LEF header"));
    let cells = LOGIC
        .iter()
        .map(|&(name, inputs, ..)| {
            let pins = inputs.iter().map(|&pin| (pin, "INPUT"));
            (name, pins.chain([("Y", "OUTPUT")]).collect::<Vec<_>>())
        })
        .chain([("sink", vec![("I", "INPUT")])]);
    for (name, pins) in cells {
        text.push_str(&format!(
            "MACRO {name}\n  CLASS CORE ;\n  ORIGIN 0 0 ;\n  SIZE 1 BY 1 ;\n  SITE unit ;\n"
        ));
        for (pin, direction) in pins {
            text.push_str(&format!(
                "  PIN {pin}\n    DIRECTION {direction} ;\n    USE SIGNAL ;\n    PORT\n      \
                 LAYER met1 ;\n      RECT 0 0 0.1 0.1 ;\n    END\n  END {pin}\n"
            ));
        }
        text.push_str(&format!("END {name}\n"));
    }
    text.push_str("END LIBRARY\n");
    text
}

fn verilog() -> String {
    let mut text = String::from(
        "module top (in_a, in_b, in_c, out);\n  input in_a, in_b, in_c;\n  output out;\n",
    );
    for &(name, cell, inputs, output) in GATES {
        let pins: Vec<String> = inputs
            .iter()
            .copied()
            .chain(output.map(|net| ("Y", net)))
            .map(|(pin, net)| format!(".{pin}({net})"))
            .collect();
        text.push_str(&format!("  {cell} {name} ({});\n", pins.join(", ")));
    }
    text.push_str("endmodule\n");
    text
}

/// Activity is set on the input ports and nowhere else.
fn tcl() -> String {
    let mut script = String::from(
        "read_lef top.lef\nread_liberty power.lib\nread_verilog top.v\nlink_design top\n",
    );
    script.push_str(&format!("create_clock -name clk -period {PERIOD_PS}\n"));
    for (name, toggles, probability) in INPUTS {
        script.push_str(&format!(
            "set_input_transition {INPUT_SLEW_PS} [get_ports {name}]\n\
             set_power_activity -input_ports [get_ports {name}] -activity {toggles} -duty {probability}\n"
        ));
    }
    for (name, wire_f, _) in DRIVEN {
        script.push_str(&format!("set_load {wire_f} [get_nets {name}]\n"));
    }
    script.push_str(&format!("{SUMMARY_COMMAND} > {SUMMARY_JSON}\n"));
    script.push_str(&format!("{INSTANCES_COMMAND} > {INSTANCES_JSON}\n"));
    script
}

fn inputs() -> [(&'static str, String); 4] {
    [
        ("top.lef", lef()),
        ("power.lib", liberty()),
        ("top.v", verilog()),
        ("power.tcl", tcl()),
    ]
}

/// The design with activity on its primary inputs only.
fn netlist() -> Netlist {
    let net = |name: &str, wire_f: f64, slew_ps: f64, activity| Net {
        name: name.into(),
        wire_capacitance_f: wire_f * FF,
        slew_s: slew_ps * PS,
        activity,
    };
    let primary = INPUTS.iter().map(|&(name, toggles, probability)| {
        let activity = Activity::Aggregate {
            toggles_per_s: toggles / PERIOD_S,
            static_probability: probability,
        };
        net(name, 0.0, INPUT_SLEW_PS, Some(activity))
    });
    let driven = DRIVEN
        .iter()
        .map(|&(name, wire_f, slew_ps)| net(name, wire_f, slew_ps, None));
    let connection = |pin: &str, net: &str, role| Connection {
        pin: pin.into(),
        net: net.into(),
        role,
    };
    Netlist {
        supply_v: SUPPLY_V,
        default_activity: Activity::vectorless(1.0 / PERIOD_S),
        nets: primary.chain(driven).collect(),
        instances: GATES
            .iter()
            .map(|&(name, cell, inputs, output)| Instance {
                name: name.into(),
                cell: cell.into(),
                pins: inputs
                    .iter()
                    .map(|&(pin, net)| connection(pin, net, PinRole::Receiver))
                    .chain(output.map(|net| connection("Y", net, PinRole::Driver)))
                    .collect(),
            })
            .collect(),
    }
}

/// What `power` reports, with or without propagation.
fn report(mut netlist: Netlist, propagate: bool) -> Report {
    let library = Library::parse(&liberty()).expect("the library parses");
    if propagate {
        let result = propagate_activity(&library, &netlist);
        assert_eq!(result.diagnostics.items, []);
        netlist = result.netlist;
    }
    analyze(&library, &netlist, Boundary::Clamp).expect("the design analyzes without diagnostics")
}

fn load() -> (Capture, Oracle) {
    let capture = parse_capture(CAPTURE);
    let run = Oracle::parse(
        &capture.reports[INSTANCES_COMMAND],
        &capture.reports[SUMMARY_COMMAND],
    )
    .expect("the captured reports parse");
    (capture, run)
}

#[track_caller]
fn assert_agrees(report: &Report, recorded: &Oracle) {
    let mismatches = differences(&subjects(report), recorded);
    assert!(
        mismatches.is_empty(),
        "beyond {REL_TOL} relative:\n{}",
        joined(&mismatches)
    );
}

#[test]
fn propagated_capture_holds_the_files_of_the_run() {
    let (capture, _) = load();
    let files: BTreeMap<String, String> = inputs()
        .into_iter()
        .map(|(name, content)| (name.to_owned(), content))
        .collect();
    assert_eq!(capture.inputs, files);
}

#[test]
fn propagated_capture_agrees_with_power_ir() {
    let (_, recorded) = load();
    let report = report(netlist(), true);
    eprintln!(
        "largest relative difference from the capture: {:.3e}",
        largest_relative_difference(&subjects(&report), &recorded)
    );
    assert_agrees(&report, &recorded);
}

#[test]
fn waveform_inputs_agree_with_the_propagated_capture() {
    use power_ir::wavequery::{annotate, Options, Scope};

    let mut design = netlist();
    for net in &mut design.nets {
        net.activity = None;
    }
    let options = Options {
        scope: Some(Scope::UnambiguousPath("top")),
        ..Default::default()
    };
    let summary = include_str!("../fixtures/wavequery/inputs.json");
    let annotation = annotate(summary, &mut design, &options).unwrap();
    assert_eq!(annotation.annotated, INPUTS.len());
    assert!(annotation.unmatched.items.is_empty());
    assert_eq!(annotation.unannotated.total, DRIVEN.len());
    for &(name, toggles, duty) in INPUTS {
        let input = design
            .nets
            .iter()
            .find(|n| n.name == name)
            .unwrap()
            .activity
            .unwrap();
        assert!((input.toggles_per_s() * PERIOD_S - toggles).abs() < 1e-15);
        assert_eq!(input.static_probability(), duty);
    }
    let (_, recorded) = load();
    assert_agrees(&report(design, true), &recorded);
}

/// The observables are sensitive to the estimates: the flat default
/// disagrees in every component of the total.
#[test]
fn the_flat_default_fails_against_the_propagated_capture() {
    let (_, recorded) = load();
    let components: Vec<_> = differences(&subjects(&report(netlist(), false)), &recorded)
        .into_iter()
        .filter(|mismatch| mismatch.subject == Subject::TOTAL)
        .map(|mismatch| mismatch.component)
        .collect();
    assert_eq!(components, ["leakage", "internal", "switching"]);
}

#[test]
fn live_openroad_agrees_with_the_propagated_design() {
    let caller = std::env::current_dir().expect("caller directory");
    let Some(run) = fresh_run_of(&caller, "propagation", &inputs()) else {
        eprintln!("skipping: no {PROGRAM} executable on PATH");
        return;
    };
    let (_, recorded) = load();
    let mismatches = differences(&oracle_subjects(&run.oracle), &recorded);
    assert!(mismatches.is_empty(), "{}", joined(&mismatches));
    assert_agrees(&report(netlist(), true), &run.oracle);
}

#[test]
#[ignore = "records the committed capture with the openroad on PATH; set POWER_IR_RECORD_PROPAGATION_CAPTURE to the destination file"]
fn record_propagation_capture() {
    let destination = std::env::var_os("POWER_IR_RECORD_PROPAGATION_CAPTURE")
        .expect("set POWER_IR_RECORD_PROPAGATION_CAPTURE to the destination file");
    let caller = std::env::current_dir().expect("caller directory");
    let inputs = inputs();
    let run = fresh_run_of(&caller, "record-propagation", &inputs)
        .unwrap_or_else(|| panic!("recording needs {PROGRAM} on PATH"));
    let version = version(&caller).expect("the program reports a version");
    fs::write(
        Path::new(&destination),
        capture_text(&run, &version, &inputs),
    )
    .expect("write the capture");
}
