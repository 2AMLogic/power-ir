//! Analytic tests for vectorless activity propagation. The library is an
//! original synthetic fixture and every expected value is a hand calculation.

#[path = "power_propagation/sequential.rs"]
mod sequential;

use std::collections::HashSet;

use power_ir::liberty::{Boundary, Library};
use power_ir::power::{
    analyze, propagate_activity, Activity, Connection, DriverPin, Instance, Net, Netlist, PinRole,
    Propagation, PropagationDiagnostic, PropagationReason as Reason, MAX_DIAGNOSTICS,
    MAX_FUNCTION_BYTES, MAX_FUNCTION_PINS,
};

/// Reference clock rate in hertz; density tolerances are relative to it.
const CLOCK_HZ: f64 = 1.0e9;
const TOL: f64 = 1e-12;

fn cell(name: &str, inputs: &[&str], output: &str) -> String {
    let pins: String = inputs
        .iter()
        .map(|pin| format!("pin ({pin}) {{ capacitance : 1.0 ; }} "))
        .collect();
    format!("cell ({name}) {{ {pins} pin (Y) {{ {output} }} }}\n")
}

fn library() -> Library {
    let function = |expression: &str| format!("function : \"{expression}\" ;");
    let wide: Vec<String> = (0..=MAX_FUNCTION_PINS).map(|i| format!("I{i}")).collect();
    let wide: Vec<&str> = wide.iter().map(String::as_str).collect();
    let cells = [
        cell("not", &["A"], &function("!A")),
        cell("buf", &["A"], &function("A")),
        cell("and2", &["A", "B"], &function("A&B")),
        cell("nand2", &["A", "B"], &function("(A B)'")),
        cell("or2", &["A", "B"], &function("A|B")),
        cell("nor2", &["A", "B"], &function("!(A+B)")),
        cell("xor2", &["A", "B"], &function("A^B")),
        cell("mux2", &["A", "B", "S"], &function("(A !S) | (B S)")),
        cell("tie0", &[], &function("0")),
        cell("tie1", &[], &function("1")),
        cell("nofunc", &["A"], ""),
        cell("bad", &["A"], &function("A &")),
        cell("twice", &["A"], "function : \"A\" ; function : \"!A\" ;"),
        cell(
            "tri",
            &["A", "EN"],
            "function : \"A\" ; three_state : \"!EN\" ;",
        ),
        cell("internal", &["A"], &function("A & IQ")),
        cell("long", &["A"], &function(&"A|".repeat(MAX_FUNCTION_BYTES))),
        cell("wide", &wide, &function(&wide.join("|"))),
        "cell (dff) { ff (IQ, IQN) { clocked_on : \"C\" ; next_state : \"D\" ; } \
         pin (C) { capacitance : 1.0 ; } pin (D) { capacitance : 1.0 ; } \
         pin (Y) { function : \"IQ\" ; } }\n"
            .to_owned(),
    ]
    .concat();
    Library::parse(&format!(
        "library (syn) {{ capacitive_load_unit (1, pF) ;\n{cells}}}"
    ))
    .unwrap()
}

fn aggregate(toggles_per_s: f64, static_probability: f64) -> Activity {
    Activity::Aggregate {
        toggles_per_s,
        static_probability,
    }
}

fn net(name: &str, activity: Option<Activity>) -> Net {
    Net {
        name: name.into(),
        wire_capacitance_f: 1e-15,
        slew_s: 1e-11,
        activity,
    }
}

/// An instance of `cell` reading `inputs` on the pins it names and driving
/// `output` from `Y`.
fn gate(name: &str, cell: &str, inputs: &[(&str, &str)], output: &str) -> Instance {
    let mut pins: Vec<_> = inputs
        .iter()
        .map(|&(pin, net)| Connection {
            pin: pin.into(),
            net: net.into(),
            role: PinRole::Receiver,
        })
        .collect();
    pins.push(Connection {
        pin: "Y".into(),
        net: output.into(),
        role: PinRole::Driver,
    });
    Instance {
        name: name.into(),
        cell: cell.into(),
        pins,
    }
}

const PA: f64 = 0.3;
const PB: f64 = 0.8;
const PS: f64 = 0.6;
const DA: f64 = 0.1 * CLOCK_HZ;
const DB: f64 = 0.35 * CLOCK_HZ;
const DS: f64 = 0.7 * CLOCK_HZ;

/// Annotated roots `a`, `b`, `s` and one unannotated net per entry of `gates`.
fn netlist(gates: Vec<Instance>) -> Netlist {
    let mut nets = vec![
        net("a", Some(aggregate(DA, PA))),
        net("b", Some(aggregate(DB, PB))),
        net("s", Some(aggregate(DS, PS))),
    ];
    let mut seen: HashSet<String> = nets.iter().map(|net| net.name.clone()).collect();
    for instance in &gates {
        let output = &instance.pins.last().unwrap().net;
        if seen.insert(output.clone()) {
            nets.push(net(output, None));
        }
    }
    Netlist {
        supply_v: 1.0,
        default_activity: Activity::vectorless(CLOCK_HZ),
        nets,
        instances: gates,
    }
}

fn activity(result: &Propagation, name: &str) -> Option<Activity> {
    result
        .netlist
        .nets
        .iter()
        .find(|net| net.name == name)
        .unwrap()
        .activity
}

#[track_caller]
fn assert_activity(result: &Propagation, name: &str, probability: f64, density: f64) {
    let found = activity(result, name).unwrap_or_else(|| panic!("{name} is not estimated"));
    assert!(
        (found.static_probability() - probability).abs() <= TOL,
        "{name}: probability {} against {probability}",
        found.static_probability()
    );
    assert!(
        (found.toggles_per_s() - density).abs() <= TOL * CLOCK_HZ,
        "{name}: density {} against {density}",
        found.toggles_per_s()
    );
}

#[test]
fn gate_functions_match_closed_forms() {
    let ab = [("A", "a"), ("B", "b")];
    let tied = [("A", "a"), ("B", "a")];
    let result = propagate_activity(
        &library(),
        &netlist(vec![
            gate("u0", "not", &[("A", "a")], "not"),
            gate("u1", "buf", &[("A", "a")], "buf"),
            gate("u2", "and2", &ab, "and"),
            gate("u3", "nand2", &ab, "nand"),
            gate("u4", "or2", &ab, "or"),
            gate("u5", "nor2", &ab, "nor"),
            gate("u6", "xor2", &ab, "xor"),
            gate("u7", "mux2", &[("A", "a"), ("B", "b"), ("S", "s")], "mux"),
            gate("u8", "tie0", &[], "zero"),
            gate("u9", "tie1", &[], "one"),
            gate("u10", "xor2", &tied, "txor"),
            gate("u11", "and2", &tied, "tand"),
        ]),
    );
    assert_eq!(result.diagnostics.items, []);
    assert_activity(&result, "not", 1.0 - PA, DA);
    assert_activity(&result, "buf", PA, DA);
    let and_density = PB * DA + PA * DB;
    assert_activity(&result, "and", PA * PB, and_density);
    assert_activity(&result, "nand", 1.0 - PA * PB, and_density);
    let or_density = (1.0 - PB) * DA + (1.0 - PA) * DB;
    let or = PA + PB - PA * PB;
    assert_activity(&result, "or", or, or_density);
    assert_activity(&result, "nor", 1.0 - or, or_density);
    assert_activity(&result, "xor", PA + PB - 2.0 * PA * PB, DA + DB);
    assert_activity(
        &result,
        "mux",
        (1.0 - PS) * PA + PS * PB,
        (1.0 - PS) * DA + PS * DB + (PA * (1.0 - PB) + PB * (1.0 - PA)) * DS,
    );
    assert_activity(&result, "zero", 0.0, 0.0);
    assert_activity(&result, "one", 1.0, 0.0);
    assert_activity(&result, "txor", 0.0, 0.0);
    assert_activity(&result, "tand", PA, DA);
}

#[test]
fn a_cone_propagates_in_any_order_and_keeps_annotations() {
    let gates = vec![
        gate("u1", "and2", &[("A", "a"), ("B", "root")], "n1"),
        gate("u2", "not", &[("A", "n1")], "n2"),
        gate("u3", "and2", &[("A", "n2"), ("B", "b")], "n3"),
        gate("u4", "not", &[("A", "n3")], "pinned"),
        gate("u5", "buf", &[("A", "pinned")], "n5"),
        gate("u6", "dff", &[("C", "a"), ("D", "n3")], "q"),
        gate("u7", "dff", &[("C", "a"), ("D", "q")], "held"),
        gate("u8", "and2", &[("A", "q"), ("B", "held")], "n8"),
    ];
    let pinned = Activity::Edges {
        rise_per_s: 3.0e7,
        fall_per_s: 1.0e7,
        static_probability: 0.9,
    };
    let held = aggregate(0.5 * CLOCK_HZ, 0.25);
    let mut input = netlist(gates);
    input.nets.push(net("root", None));
    for net in &mut input.nets {
        match net.name.as_str() {
            "pinned" => net.activity = Some(pinned),
            "held" => net.activity = Some(held),
            _ => {}
        }
    }
    let result = propagate_activity(&library(), &input);
    assert_eq!(result.diagnostics.items, []);
    let default = 0.1 * CLOCK_HZ;
    let p1 = PA * 0.5;
    let d1 = 0.5 * DA + PA * default;
    assert_activity(&result, "n1", p1, d1);
    assert_activity(&result, "n2", 1.0 - p1, d1);
    assert_activity(&result, "n3", (1.0 - p1) * PB, PB * d1 + (1.0 - p1) * DB);
    assert_eq!(activity(&result, "pinned"), Some(pinned));
    assert_activity(&result, "n5", 0.9, 4.0e7);
    // The sequential output and the root stay on the default.
    assert_eq!(activity(&result, "q"), None);
    assert_eq!(activity(&result, "root"), None);
    assert_eq!(activity(&result, "held"), Some(held));
    assert_activity(&result, "n8", 0.125, 0.25 * default + 0.5 * 0.5 * CLOCK_HZ);

    let mut reversed = input.clone();
    reversed.instances.reverse();
    assert_eq!(
        propagate_activity(&library(), &reversed).netlist.nets,
        result.netlist.nets
    );
}

fn diagnostic(net: &str, instance: &str, reason: Reason) -> PropagationDiagnostic {
    PropagationDiagnostic {
        net: net.into(),
        driver: Some(DriverPin {
            instance: instance.into(),
            pin: "Y".into(),
        }),
        reason,
    }
}

#[test]
fn unusable_drivers_fall_back_and_the_rest_propagates() {
    let a = [("A", "a")];
    let wide_nets: Vec<(String, String)> = (0..=MAX_FUNCTION_PINS)
        .map(|i| (format!("I{i}"), format!("w{i:02}")))
        .collect();
    let wide: Vec<(&str, &str)> = wide_nets
        .iter()
        .map(|(pin, net)| (pin.as_str(), net.as_str()))
        .collect();
    let mut input = netlist(vec![
        gate("u0", "nofunc", &a, "n00"),
        gate("u1", "bad", &a, "n01"),
        gate("u2", "twice", &a, "n02"),
        gate("u4", "tri", &[("A", "a"), ("EN", "b")], "n04"),
        gate("u5", "internal", &a, "n05"),
        gate("u6", "and2", &a, "n06"),
        gate("u7", "long", &a, "n07"),
        gate("u8", "wide", &wide, "n08"),
        // A two-net cycle, a self loop, and logic below the cycle.
        gate("c1", "and2", &[("A", "a"), ("B", "c2")], "c1"),
        gate("c2", "not", &[("A", "c1")], "c2"),
        gate("c3", "not", &[("A", "c3")], "c3"),
        gate("d0", "not", &[("A", "c2")], "below_cycle"),
        gate("d1", "not", &[("A", "n00")], "below_missing"),
        gate("d2", "not", &a, "independent"),
        gate("m1", "buf", &a, "multi"),
        gate("m2", "buf", &a, "multi"),
    ]);
    input
        .nets
        .extend(wide_nets.iter().map(|(_, name)| net(name, None)));
    let result = propagate_activity(&library(), &input);
    let cycle = Reason::CombinationalCycle;
    let mut expected = vec![
        diagnostic("c1", "c1", cycle.clone()),
        diagnostic("c2", "c2", cycle.clone()),
        diagnostic("c3", "c3", cycle),
        PropagationDiagnostic {
            net: "multi".into(),
            driver: None,
            reason: Reason::MultipleDrivers,
        },
        diagnostic("n00", "u0", Reason::MissingFunction),
        diagnostic("n01", "u1", Reason::UnsupportedFunction { position: 3 }),
        diagnostic("n02", "u2", Reason::UnsupportedFunction { position: 0 }),
        diagnostic("n04", "u4", Reason::ThreeState),
        diagnostic("n05", "u5", Reason::UnresolvedInput { pin: "IQ".into() }),
        diagnostic("n06", "u6", Reason::UnresolvedInput { pin: "B".into() }),
        diagnostic(
            "n07",
            "u7",
            Reason::FunctionTooLong {
                bytes: 2 * MAX_FUNCTION_BYTES,
            },
        ),
        diagnostic(
            "n08",
            "u8",
            Reason::FanIn {
                nets: MAX_FUNCTION_PINS + 1,
            },
        ),
    ];
    assert_eq!(result.diagnostics.items, expected);
    assert_eq!(result.diagnostics.omitted, 0);
    for entry in &expected {
        assert_eq!(activity(&result, &entry.net), None, "{entry}");
    }
    let default = 0.1 * CLOCK_HZ;
    assert_activity(&result, "below_cycle", 0.5, default);
    assert_activity(&result, "below_missing", 0.5, default);
    assert_activity(&result, "independent", 1.0 - PA, DA);

    let mut reversed = input.clone();
    reversed.instances.reverse();
    reversed.nets.reverse();
    // The first driver of the shared net is not named, so order is immaterial.
    expected.sort_by(|left, right| left.net.cmp(&right.net));
    assert_eq!(
        propagate_activity(&library(), &reversed).diagnostics.items,
        expected
    );
}

#[test]
fn diagnostics_are_bounded_in_net_name_order() {
    let total = MAX_DIAGNOSTICS + 5;
    let gates = (0..total)
        .rev()
        .map(|i| {
            gate(
                &format!("u{i:02}"),
                "nofunc",
                &[("A", "a")],
                &format!("n{i:02}"),
            )
        })
        .collect();
    let result = propagate_activity(&library(), &netlist(gates));
    assert_eq!(result.diagnostics.omitted, 5);
    let names: Vec<_> = result
        .diagnostics
        .items
        .iter()
        .map(|d| d.net.clone())
        .collect();
    let first: Vec<_> = (0..MAX_DIAGNOSTICS).map(|i| format!("n{i:02}")).collect();
    assert_eq!(names, first);
}

#[test]
fn invalid_inputs_are_left_to_analyze() {
    let mut input = netlist(vec![gate("u1", "not", &[("A", "a")], "n1")]);
    input.nets[0].activity = Some(aggregate(DA, 1.5));
    let result = propagate_activity(&library(), &input);
    assert_eq!(
        result.diagnostics.items,
        [diagnostic("n1", "u1", Reason::InvalidActivity)]
    );
    assert!(analyze(&library(), &result.netlist, Boundary::Clamp).is_err());
}

#[test]
fn a_long_chain_reaches_analysis_with_the_estimated_activity() {
    let count = 50_000;
    let gates = (0..count)
        .rev()
        .map(|i| {
            let from = if i == 0 {
                "a".into()
            } else {
                format!("n{}", i - 1)
            };
            gate(&format!("u{i}"), "buf", &[("A", &from)], &format!("n{i}"))
        })
        .collect();
    let mut input = netlist(gates);
    input.nets.sort_by(|left, right| right.name.cmp(&left.name));
    let result = propagate_activity(&library(), &input);
    assert_activity(&result, &format!("n{}", count - 1), PA, DA);

    // 2 fF on every net but the last, which has no receiver.
    let mut two = netlist(vec![
        gate("u1", "and2", &[("A", "a"), ("B", "b")], "n1"),
        gate("u2", "buf", &[("A", "n1")], "n2"),
    ]);
    two.nets[3].wire_capacitance_f = 0.0;
    let library = library();
    let flat = analyze(&library, &two, Boundary::Clamp).unwrap();
    let estimated = propagate_activity(&library, &two).netlist;
    let report = analyze(&library, &estimated, Boundary::Clamp).unwrap();
    let watts = |capacitance_f: f64, density: f64| 0.5 * capacitance_f * density;
    let density = PB * DA + PA * DB;
    let u1 = report.instance("u1").unwrap().power.switching_w;
    assert!((u1 - watts(1e-12, density)).abs() <= TOL * u1);
    assert!(u1 != flat.instance("u1").unwrap().power.switching_w);
}
