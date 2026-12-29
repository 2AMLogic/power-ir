//! Analytic tests for gate-level leakage, internal and switching power.
//!
//! The library and the netlists below are original, synthetic fixtures. The
//! main library declares `10ps`, `1V`, `1pF` and `1nW`, so one internal-energy
//! table unit is `1pF x (1V)^2 = 1pJ` and one leakage value is `1nW`. Every
//! expected watt value is a hand calculation with the formulas documented on
//! `power`.

use power_ir::liberty::{Boundary, Cell, Library, LookupError, Pin, Units};
use power_ir::power::{
    analyze, analyze_with_pin_capacitance, Activity, Connection, Diagnostic, Edge, Instance, Net,
    Netlist, PinCapacitance, PinRole, Power, Summary, MAX_CONDITION_PINS, MAX_DIAGNOSTICS,
    VECTORLESS_STATIC_PROBABILITY, VECTORLESS_TOGGLES_PER_CYCLE,
};

macro_rules! assert_close {
    ($actual:expr, $expected:expr) => {{
        let (actual, expected) = ($actual, $expected);
        assert!(
            (actual - expected).abs() <= 1e-12 * actual.abs().max(expected.abs()),
            "{actual} is not close to {expected}"
        );
    }};
}

/// Joules per picojoule, the table unit of the main fixture.
const PJ: f64 = 1e-12;
/// Seconds per picosecond.
const PS: f64 = 1e-12;
/// Farads per picofarad.
const PF: f64 = 1e-12;
/// Watts per nanowatt.
const NW: f64 = 1e-9;
/// Transitions per second per megahertz of toggle rate.
const MHZ: f64 = 1e6;

const CLAMP: Boundary = Boundary::Clamp;

/// The `sl` template: slew 100, 200 ps over load 6, 12 pF.
const UNITS: &str = concat!(
    "time_unit : \"10ps\" ; voltage_unit : \"1V\" ; capacitive_load_unit (1, pF) ;",
    " leakage_power_unit : \"1nW\" ;\n",
    "lu_table_template (sl) { variable_1 : input_net_transition ;",
    " variable_2 : total_output_net_capacitance ; index_1 (\"10, 20\") ;",
    " index_2 (\"6, 12\") ; }\n",
);

/// `inv`: input `A` of 1 pF whose transitions cost 0.5 pJ rising and 1.5 pJ
/// falling; output `Z` whose unconditional `sl` table rises in 1 to 4 pJ and
/// falls in 10 to 40 pJ, and whose `!A` state costs 4 pJ rising and 8 pJ
/// falling. Leakage is 10 nW when `A` is high and 2 nW otherwise.
const INV: &str = r#"
cell (inv) {
  cell_leakage_power : 2.0 ;
  leakage_power () { when : "A" ; value : 10.0 ; }
  pin (A) {
    capacitance : 1.0 ;
    internal_power () {
      rise_power (scalar) { values ("0.5") ; }
      fall_power (scalar) { values ("1.5") ; }
    }
  }
  pin (Z) {
    capacitance : 0.0 ;
    internal_power () {
      related_pin : "A" ;
      rise_power (sl) { values ("1, 2", "3, 4") ; }
      fall_power (sl) { values ("10, 20", "30, 40") ; }
    }
    internal_power () {
      related_pin : "A" ;
      when : "!A" ;
      rise_power (scalar) { values ("4") ; }
      fall_power (scalar) { values ("8") ; }
    }
  }
}
"#;

/// `and2` leaks 8 nF when `A&B`, 1 nW when `!A&!B` and 3 nW otherwise.
const AND2: &str = r#"
cell (and2) {
  cell_leakage_power : 3.0 ;
  leakage_power () { when : "A&B" ; value : 8.0 ; }
  leakage_power () { when : "!A&!B" ; value : 1.0 ; }
  pin (A) { capacitance : 1.0 ; }
  pin (B) { capacitance : 1.0 ; }
  pin (Z) { capacitance : 0.0 ; }
}
"#;

/// `sink`: a load of 3 pF with no power model of its own.
const SINK: &str = "cell (sink) { pin (I) { capacitance : 3.0 ; } }\n";

/// A library with the unit declarations, the `sl` template and `cells`.
fn parse_library(cells: &str) -> Library {
    let source = format!("library (syn) {{\n{UNITS}{cells}}}\n");
    Library::parse(&source).unwrap()
}

/// The library of the main fixture: `inv`, `and2` and `sink`.
fn main_library() -> Library {
    parse_library(&format!("{INV}{AND2}{SINK}"))
}

fn aggregate(toggles_per_s: f64, static_probability: f64) -> Activity {
    Activity::Aggregate {
        toggles_per_s,
        static_probability,
    }
}

fn edges(rise_per_s: f64, fall_per_s: f64, static_probability: f64) -> Activity {
    Activity::Edges {
        rise_per_s,
        fall_per_s,
        static_probability,
    }
}

fn net(name: &str, wire_pf: f64, slew_ps: f64, activity: Option<Activity>) -> Net {
    Net {
        name: name.into(),
        wire_capacitance_f: wire_pf * PF,
        slew_s: slew_ps * PS,
        activity,
    }
}

fn connection(pin: &str, net: &str, role: PinRole) -> Connection {
    Connection {
        pin: pin.into(),
        net: net.into(),
        role,
    }
}

fn instance(name: &str, cell: &str, pins: Vec<Connection>) -> Instance {
    Instance {
        name: name.into(),
        cell: cell.into(),
        pins,
    }
}

/// `n1`: 2 pF of wire, toggling 10 million times per second, high half of
/// the time.
const N1: Activity = Activity::Aggregate {
    toggles_per_s: 1.0e7,
    static_probability: 0.5,
};

/// The main netlist at 1 V:
///
/// - `u1` (`inv`) reads the undriven input `in`, whose activity is `input`,
///   and drives `n1`, whose activity is `n1` and whose 2 pF
///   of wire and receiver capacitances of 1 pF (`u2.A`) and 3 pF (`u3.I`) make
///   a 6 pF load;
/// - `u2` (`inv`) reads `n1` and drives `out`, a 4 pF load that carries no
///   activity of its own and takes `default_activity`;
/// - `u3` and `u4` (`sink`) are receivers only;
/// - `u5` (`and2`) reads `c1`, high a quarter of the time, and `c2`, high
///   half of the time, and drives nothing.
fn netlist(input: Activity, n1: Activity, default_activity: Activity) -> Netlist {
    Netlist {
        supply_v: 1.0,
        default_activity,
        nets: vec![
            net("in", 0.0, 100.0, Some(input)),
            net("n1", 2.0, 150.0, Some(n1)),
            net("out", 1.0, 100.0, None),
            net("c1", 0.0, 0.0, Some(aggregate(1.0e3, 0.25))),
            net("c2", 0.0, 0.0, Some(aggregate(1.0e3, 0.5))),
        ],
        instances: vec![
            instance(
                "u1",
                "inv",
                vec![
                    connection("A", "in", PinRole::Receiver),
                    connection("Z", "n1", PinRole::Driver),
                ],
            ),
            instance(
                "u2",
                "inv",
                vec![
                    connection("A", "n1", PinRole::Receiver),
                    connection("Z", "out", PinRole::Driver),
                ],
            ),
            instance("u3", "sink", vec![connection("I", "n1", PinRole::Receiver)]),
            instance(
                "u4",
                "sink",
                vec![connection("I", "out", PinRole::Receiver)],
            ),
            instance(
                "u5",
                "and2",
                vec![
                    connection("A", "c1", PinRole::Receiver),
                    connection("B", "c2", PinRole::Receiver),
                ],
            ),
        ],
    }
}

/// One `inv` that reads the undriven `in` and drives `n1` at 1 V.
fn driver_netlist() -> Netlist {
    Netlist {
        supply_v: 1.0,
        default_activity: N1,
        nets: vec![
            net("in", 0.0, 100.0, Some(aggregate(1.0e6, 0.5))),
            net("n1", 2.0, 150.0, Some(N1)),
        ],
        instances: vec![instance(
            "u1",
            "inv",
            vec![
                connection("A", "in", PinRole::Receiver),
                connection("Z", "n1", PinRole::Driver),
            ],
        )],
    }
}

/// One instance of `cell` whose `A` and `B` pins read `a_net` and `b_net`,
/// both of which toggle too rarely to matter and are high with probability
/// `p`.
fn condition_netlist(cell: &str, a_net: &str, b_net: &str, p: f64) -> Netlist {
    Netlist {
        supply_v: 1.0,
        default_activity: N1,
        nets: vec![
            net("na", 0.0, 0.0, Some(aggregate(1.0e3, p))),
            net("nb", 0.0, 0.0, Some(aggregate(1.0e3, p))),
        ],
        instances: vec![instance(
            "u1",
            cell,
            vec![
                connection("A", a_net, PinRole::Receiver),
                connection("B", b_net, PinRole::Receiver),
            ],
        )],
    }
}

/// A cell of two inputs `A` and `B` and one output `Z` whose leakage is
/// selected by `condition`.
fn leaking_cell(condition: &str) -> String {
    format!(
        "cell (c) {{ cell_leakage_power : 1.0 ;\n\
         leakage_power () {{ when : \"{condition}\" ; value : 5.0 ; }}\n\
         pin (A) {{ capacitance : 1.0 ; }} pin (B) {{ capacitance : 1.0 ; }}\n\
         pin (Z) {{ capacitance : 0.0 ; }} }}\n"
    )
}

/// At 100 ps input slew and 6 pF load, `u1`'s output costs 1 pJ rising and
/// 10 pJ falling in the `A` state and 12 pJ per cycle in the `!A` state.
/// The output edge rates are 5 MHz each.
fn u1_internal_w(p_in_high: f64, input_cost_w: f64) -> f64 {
    p_in_high * (1.0 + 10.0) * PJ * 5.0 * MHZ
        + (1.0 - p_in_high) * (4.0 + 8.0) * PJ * 5.0 * MHZ
        + input_cost_w
}

/// Leakage of an `inv` whose input is high with probability `p`.
fn inv_leakage_w(p: f64) -> f64 {
    (p * 10.0 + (1.0 - p) * 2.0) * NW
}

#[test]
fn per_receiver_maxima_set_both_switching_and_internal_load() {
    let design = fanout_netlist();
    let baseline = fanout_library("capacitance : 12;", "capacitance : 0.5;");
    let edges = fanout_library(
        "capacitance : 12; rise_capacitance : 2; fall_capacitance : 5;",
        "capacitance : 0.5; rise_capacitance : 4; fall_capacitance : 1;",
    );
    let original = analyze(&baseline, &design, CLAMP).unwrap();
    let nominal = analyze(&edges, &design, CLAMP).unwrap();
    assert_eq!(original, nominal);
    let json = |report| Summary::new(report, 2).unwrap().to_string();
    assert_eq!(json(&original).as_bytes(), json(&nominal).as_bytes());

    // 1 fF wire + 5 fF on A + 4 fF on B. The output pin adds nothing.
    // The table energies at 10 fF are 20 fJ rising and 40 fJ falling.
    let report =
        analyze_with_pin_capacitance(&edges, &design, CLAMP, PinCapacitance::MaxEdge).unwrap();
    let driver = report.instance("u1").unwrap().power;
    assert_close!(
        driver.switching_w,
        0.5 * 10e-15 * 1.2_f64.powi(2) * 10.0 * MHZ
    );
    assert_close!(driver.internal_w, (20e-15 + 40e-15) * 5.0 * MHZ);
}

fn fanout_library(a: &str, b: &str) -> Library {
    let driver = r#"
      power_lut_template (load) {
        variable_1 : total_output_net_capacitance; index_1 ("0, 20");
      }
      cell (inv) {
        pin (A) {}
        pin (Z) {
          capacitance : 30; rise_capacitance : 40; fall_capacitance : 50;
          internal_power () {
            related_pin : "A";
            rise_power (load) { values ("0, 40"); }
            fall_power (load) { values ("0, 80"); }
          }
        }
      }"#;
    Library::parse(&format!(
        "library (fanout) {{ capacitive_load_unit (1, fF); {driver}
                  cell (sink) {{ pin (A) {{ {a} }} pin (B) {{ {b} }} }} }}"
    ))
    .unwrap()
}

fn fanout_netlist() -> Netlist {
    let mut design = driver_netlist();
    design.supply_v = 1.2;
    design.nets[1].wire_capacitance_f = 1e-15;
    design.instances.push(instance(
        "u2",
        "sink",
        vec![
            connection("A", "n1", PinRole::Receiver),
            connection("B", "n1", PinRole::Receiver),
        ],
    ));
    design
}

#[test]
fn max_edge_uses_available_edges_before_nominal_and_reports_missing_loads() {
    let design = fanout_netlist();
    let missing = vec![Diagnostic::MissingCapacitance {
        instance: "u2".into(),
        pin: "A".into(),
    }];
    for (attributes, receiver_ff) in [
        ("rise_capacitance : 1; fall_capacitance : 3;", 3.0),
        ("rise_capacitance : 2;", 2.0),
        ("fall_capacitance : 4;", 4.0),
        ("capacitance : 8; fall_capacitance : 0;", 0.0),
        ("capacitance : 5;", 5.0),
    ] {
        let library = fanout_library(attributes, "capacitance : 0;");
        let report =
            analyze_with_pin_capacitance(&library, &design, CLAMP, PinCapacitance::MaxEdge)
                .unwrap();
        let switching = report.instance("u1").unwrap().power.switching_w;
        assert_close!(
            switching,
            0.5 * (1.0 + receiver_ff) * 1e-15 * 1.2_f64.powi(2) * 10.0 * MHZ
        );
    }
    let edge_only = fanout_library(
        "rise_capacitance : 1; fall_capacitance : 3;",
        "capacitance : 0;",
    );
    assert_eq!(
        analyze(&edge_only, &design, CLAMP).unwrap_err().items,
        missing
    );
    let absent = fanout_library("", "capacitance : 0;");
    assert_eq!(
        analyze_with_pin_capacitance(&absent, &design, CLAMP, PinCapacitance::MaxEdge)
            .unwrap_err()
            .items,
        missing
    );
}

#[test]
fn analytic_netlist_yields_hand_calculated_power_in_watts() {
    let report = analyze(
        &main_library(),
        &netlist(edges(1.0e6, 3.0e6, 0.25), N1, Activity::vectorless(1.0e9)),
        CLAMP,
    )
    .unwrap();

    let u1 = report.instance("u1").unwrap();
    assert_close!(u1.power.leakage_w, inv_leakage_w(0.25));
    assert_close!(u1.power.internal_w, u1_internal_w(0.25, 5.0e-6));
    assert_close!(u1.power.switching_w, 0.5 * 6.0 * PF * 1.0e7);
    assert_close!(
        u1.power.total_w(),
        u1.power.leakage_w + u1.power.internal_w + u1.power.switching_w
    );

    let u2 = report.instance("u2").unwrap();
    assert_close!(u2.power.leakage_w, inv_leakage_w(0.5));
    assert_close!(
        u2.power.internal_w,
        0.5 * (2.0 + 20.0) * PJ * 50.0 * MHZ + 0.5 * (4.0 + 8.0) * PJ * 50.0 * MHZ + 10.0e-6
    );
    assert_close!(u2.power.switching_w, 0.5 * 4.0 * PF * 1.0e8);

    let u5 = report.instance("u5").unwrap();
    assert_close!(
        u5.power.leakage_w,
        (0.125 * 8.0 + 0.125 * 3.0 + 0.375 * 3.0 + 0.375 * 1.0) * NW
    );

    for name in ["u3", "u4", "u5"] {
        let power = &report.instance(name).unwrap().power;
        assert_eq!(power.internal_w, 0.0, "{name}");
        assert_eq!(power.switching_w, 0.0, "{name}");
    }
    assert_eq!(report.instance("u3").unwrap().power.leakage_w, 0.0);
    assert_eq!(report.instance("u4").unwrap().power.leakage_w, 0.0);

    assert_eq!(report.instances.len(), 5);
    let names: Vec<&str> = report
        .instances
        .iter()
        .map(|instance| instance.instance.as_str())
        .collect();
    assert_eq!(names, ["u1", "u2", "u3", "u4", "u5"]);
}

#[test]
fn design_totals_are_the_sums_of_instance_contributions() {
    let report = analyze(
        &main_library(),
        &netlist(edges(1.0e6, 3.0e6, 0.25), N1, Activity::vectorless(1.0e9)),
        CLAMP,
    )
    .unwrap();

    let sum = |component: fn(&Power) -> f64| {
        report
            .instances
            .iter()
            .map(|instance| component(&instance.power))
            .sum::<f64>()
    };
    assert_close!(report.total.leakage_w, sum(|power| power.leakage_w));
    assert_close!(report.total.internal_w, sum(|power| power.internal_w));
    assert_close!(report.total.switching_w, sum(|power| power.switching_w));
    assert_close!(report.total.total_w(), sum(|power| power.total_w()));

    assert_close!(report.total.leakage_w, 12.875 * NW);
    assert_close!(
        report.total.internal_w,
        u1_internal_w(0.25, 5.0e-6) + 8.60e-4
    );
    assert_close!(report.total.switching_w, 2.3e-4);
}

#[test]
fn extrapolation_continues_the_load_axis_beyond_its_breakpoints() {
    let report = analyze(
        &main_library(),
        &netlist(edges(1.0e6, 3.0e6, 0.25), N1, Activity::vectorless(1.0e9)),
        Boundary::Extrapolate,
    )
    .unwrap();

    assert_close!(
        report.instance("u1").unwrap().power.internal_w,
        u1_internal_w(0.25, 5.0e-6)
    );
    assert_close!(
        report.instance("u2").unwrap().power.internal_w,
        0.5 * (5.0 / 3.0 + 50.0 / 3.0) * PJ * 50.0 * MHZ
            + 0.5 * (4.0 + 8.0) * PJ * 50.0 * MHZ
            + 10.0e-6
    );
    assert_close!(report.total.switching_w, 2.3e-4);
}

#[test]
fn a_related_input_supplies_slew_and_only_the_characterized_output_supplies_load() {
    let library = parse_library(&INV.replace("pin (Z)", "pin (W) {} pin (Z)"));
    let mut netlist = driver_netlist();
    netlist.nets[0].activity = Some(aggregate(0.0, 1.0));
    netlist.nets[1].wire_capacitance_f = 6.0 * PF;

    let report = analyze(&library, &netlist, CLAMP).unwrap();
    assert_close!(report.total.internal_w, 55.0e-6);

    netlist.nets[0].slew_s = 200.0 * PS;
    let report = analyze(&library, &netlist, CLAMP).unwrap();
    assert_close!(report.total.internal_w, 165.0e-6);

    netlist
        .nets
        .push(net("idle", 6.0, 100.0, Some(aggregate(0.0, 0.0))));
    netlist.instances[0]
        .pins
        .push(connection("W", "idle", PinRole::Driver));
    let report = analyze(&library, &netlist, CLAMP).unwrap();
    assert_close!(report.total.internal_w, 165.0e-6);
    assert_close!(report.total.switching_w, 30.0e-6);
}

#[test]
fn an_input_power_group_with_a_load_axis_requires_a_unique_output() {
    let mut library = parse_library(&INV.replace("pin (Z)", "pin (W) {} pin (Z)"));
    let groups = &mut library.cells[0].internal_power;
    let mut input = groups.remove(1);
    input.pin = Some("A".into());
    input.related_pins.clear();
    *groups = vec![input];

    let mut netlist = driver_netlist();
    netlist.nets[0].activity = Some(N1);
    netlist.nets[1].wire_capacitance_f = 6.0 * PF;
    assert_close!(
        analyze(&library, &netlist, CLAMP).unwrap().total.internal_w,
        55.0e-6
    );

    netlist
        .nets
        .push(net("idle", 6.0, 100.0, Some(aggregate(0.0, 0.0))));
    netlist.instances[0]
        .pins
        .push(connection("W", "idle", PinRole::Driver));
    assert_eq!(
        analyze(&library, &netlist, CLAMP).unwrap_err().items,
        [Diagnostic::UnresolvedOutputLoad {
            instance: "u1".into(),
            pin: "A".into(),
            group: 0,
        }]
    );
}

#[test]
fn exclusive_arcs_keep_the_full_state_weight_even_with_a_quiet_input() {
    let mut library = parse_library(&INV.replace("pin (Z)", "pin (B) {} pin (Z)"));
    let groups = &mut library.cells[0].internal_power;
    groups[1].when = Some("A".into());
    groups[2].related_pins = vec!["B".into()];
    let mut netlist = driver_netlist();
    netlist.nets[0].activity = Some(aggregate(1.0e6, 0.5));
    netlist
        .nets
        .push(net("quiet", 0.0, 100.0, Some(aggregate(0.0, 0.5))));
    netlist.instances[0]
        .pins
        .push(connection("B", "quiet", PinRole::Receiver));

    let report = analyze(&library, &netlist, CLAMP).unwrap();
    assert_close!(
        report.total.internal_w,
        0.5 * (12.0 + 11.0) * PJ * 5.0 * MHZ + 1.0e-6
    );
}

fn scalar_arc(related: &str, energy_pj: u32) -> String {
    format!(
        r#"internal_power () {{
        related_pin : "{related}" ;
        rise_power (scalar) {{ values ("{energy_pj}") ; }}
        fall_power (scalar) {{ values ("{energy_pj}") ; }}
    }}"#
    )
}

fn two_input_library(arcs: &str) -> Library {
    parse_library(&format!(
        "cell (inv) {{ pin (A) {{}} pin (B) {{}} pin (Z) {{ {arcs} }} }}"
    ))
}

fn two_input_netlist(a_rate: f64, b_rate: f64) -> Netlist {
    let mut netlist = driver_netlist();
    netlist.nets[0].activity = Some(aggregate(a_rate, 0.5));
    netlist.nets[1].activity = Some(aggregate(MHZ, 0.5));
    netlist
        .nets
        .push(net("b", 0.0, 200.0, Some(aggregate(b_rate, 0.5))));
    netlist.instances[0]
        .pins
        .push(connection("B", "b", PinRole::Receiver));
    netlist
}

#[test]
fn overlapping_arcs_apportion_each_output_transition_once() {
    let a = scalar_arc("A", 2);
    let b = scalar_arc("B", 6);
    let ab = two_input_library(&format!("{a}{b}"));
    let ba = two_input_library(&format!("{b}{a}"));
    let single = two_input_library(&a);
    let equal = two_input_library(&format!("{a}{}", scalar_arc("B", 2)));
    for (a_rate, b_rate, expected_uw) in [
        (MHZ, MHZ, 4.0),
        (MHZ, 3.0 * MHZ, 5.0),
        (MHZ, 0.0, 2.0),
        (0.0, MHZ, 6.0),
        (0.0, 0.0, 4.0),
        (f64::MAX, f64::MAX, 4.0),
    ] {
        let netlist = two_input_netlist(a_rate, b_rate);
        let power = |lib| analyze(lib, &netlist, CLAMP).unwrap().total.internal_w;
        let actual = power(&ab);
        assert_close!(actual, expected_uw * PJ * MHZ);
        assert!((2.0 * PJ * MHZ..=6.0 * PJ * MHZ).contains(&actual));
        assert_eq!(actual, power(&ba));
        assert_close!(power(&equal), power(&single));
    }
}

#[test]
fn overlapping_arcs_use_their_own_slew_and_share_once_across_supplies() {
    // A at 100 ps costs 1 pJ. B at 200 ps costs 3 pJ on V1 and 5 pJ on V2.
    let slew_arc = r#"internal_power () { related_pin : "A" ; related_pg_pin : "V1" ;
        rise_power (sl) { values ("1, 1", "3, 3") ; }
        fall_power (sl) { values ("1, 1", "3, 3") ; } }"#;
    let rail = scalar_arc("B", 5).replace("rise_power", "related_pg_pin : \"V2\" ; rise_power");
    let library = two_input_library(&format!(
        "{slew_arc}{}{rail}",
        slew_arc.replace("\"A\"", "\"B\"")
    ));
    let netlist = two_input_netlist(MHZ, 3.0 * MHZ);
    assert_close!(
        analyze(&library, &netlist, CLAMP).unwrap().total.internal_w,
        6.25e-6
    );

    let mut mixed = library;
    mixed.cells[0].internal_power[2].related_pg_pin = None;
    assert_eq!(
        analyze(&mixed, &netlist, CLAMP).unwrap_err().items,
        [Diagnostic::AmbiguousInternalPower {
            instance: "u1".into(),
            pin: "Z".into()
        }]
    );
}

#[test]
fn multi_pin_arc_uses_the_busiest_related_pin_in_each_matching_state() {
    let a = scalar_arc("A", 2);
    let conditional = scalar_arc("A B", 6).replace("rise_power", "when : \"A\" ; rise_power");
    let library = two_input_library(&format!("{a}{conditional}"));
    let netlist = two_input_netlist(MHZ, 3.0 * MHZ);
    // A low: only the 2 pJ arc. A high: 1:3 split gives 5 pJ.
    assert_close!(
        analyze(&library, &netlist, CLAMP).unwrap().total.internal_w,
        3.5e-6
    );
}

#[test]
fn reordering_distinct_conditional_arcs_preserves_the_result() {
    let a = scalar_arc("A", 2).replace("rise_power", "when : \"A\" ; rise_power");
    let b = scalar_arc("B", 7).replace("rise_power", "when : \"B\" ; rise_power");
    let both = scalar_arc("A B", 13);
    let forward = two_input_library(&format!("{a}{b}{both}"));
    let reverse = two_input_library(&format!("{both}{b}{a}"));
    let mut netlist = two_input_netlist(MHZ, 3.0 * MHZ);
    netlist.nets[0].activity = Some(aggregate(MHZ, 0.17));
    netlist.nets[2].activity = Some(aggregate(3.0 * MHZ, 0.37));
    assert_eq!(
        analyze(&forward, &netlist, CLAMP),
        analyze(&reverse, &netlist, CLAMP)
    );
}

#[test]
fn separate_supply_groups_contribute_in_either_declaration_order() {
    let mut library = parse_library(&INV.replace(
        "leakage_power () { when : \"A\" ; value : 10.0 ; }",
        "leakage_power () { related_pg_pin : \"V1\" ; value : 2.0 ; }
         leakage_power () { related_pg_pin : \"V2\" ; value : 5.0 ; }",
    ));
    let inv = &mut library.cells[0];
    inv.internal_power[1].related_pg_pin = Some("V1".into());
    inv.internal_power[2].related_pg_pin = Some("V2".into());
    inv.internal_power[2].when = None;
    let netlist = driver_netlist();
    for order in 0..2 {
        if order == 1 {
            let inv = &mut library.cells[0];
            inv.state_leakage.reverse();
            inv.internal_power.reverse();
        }
        let report = analyze(&library, &netlist, CLAMP).unwrap();
        assert_close!(report.total.leakage_w, 7.0 * NW);
        assert_close!(
            report.total.internal_w,
            (11.0 + 12.0) * PJ * 5.0 * MHZ + 1.0e-6
        );
    }
}

#[test]
fn only_connected_power_pins_require_their_condition_pins() {
    let library = parse_library(&INV.replace(
        "pin (Z)",
        "pin (B) {}
         pin (W) {
           internal_power () {
             when : \"B\" ;
             rise_power (scalar) { values (\"4\") ; }
             fall_power (scalar) { values (\"8\") ; }
           }
         }
         pin (Z)",
    ));
    let mut netlist = driver_netlist();
    let report = analyze(&library, &netlist, CLAMP).unwrap();
    assert_close!(report.total.internal_w, u1_internal_w(0.5, 1.0e-6));

    netlist.nets.push(net("nw", 0.0, 100.0, Some(N1)));
    netlist.instances.push(instance(
        "u2",
        "inv",
        vec![
            connection("A", "in", PinRole::Receiver),
            connection("W", "nw", PinRole::Driver),
        ],
    ));
    assert_eq!(
        analyze(&library, &netlist, CLAMP).unwrap_err().items,
        [Diagnostic::UnconnectedConditionPin {
            instance: "u2".into(),
            pin: "B".into()
        }]
    );
}

#[test]
fn zero_toggles_give_zero_dynamic_power_and_unchanged_leakage() {
    let report = analyze(
        &main_library(),
        &netlist(
            aggregate(0.0, 0.25),
            aggregate(0.0, 0.5),
            aggregate(0.0, 0.5),
        ),
        CLAMP,
    )
    .unwrap();

    for instance in &report.instances {
        assert_eq!(instance.power.internal_w, 0.0, "{}", instance.instance);
        assert_eq!(instance.power.switching_w, 0.0, "{}", instance.instance);
        assert_eq!(instance.power.total_w(), instance.power.leakage_w);
    }
    assert_close!(report.total.leakage_w, 12.875 * NW);
    assert_close!(report.total.total_w(), 12.875 * NW);
}

#[test]
fn quiet_power_pins_need_no_arc_attribution() {
    let library = parse_library(
        r#"cell (inv) {
             cell_leakage_power : 2 ;
             pin (A) {} pin (B) {}
             pin (Z) {
               internal_power () {
                 related_pin : "A" ;
                 rise_power (scalar) { values ("1") ; }
                 fall_power (scalar) { values ("2") ; }
               }
               internal_power () {
                 related_pin : "B" ;
                 rise_power (scalar) { values ("3") ; }
                 fall_power (scalar) { values ("4") ; }
               }
             }
           }"#,
    );
    let mut netlist = driver_netlist();
    netlist.nets.push(net("b", 0.0, 0.0, None));
    netlist.instances[0]
        .pins
        .push(connection("B", "b", PinRole::Receiver));
    for net in &mut netlist.nets {
        net.activity = Some(aggregate(0.0, 0.5));
    }
    let report = analyze(&library, &netlist, CLAMP).unwrap();
    assert_close!(report.total.leakage_w, 2.0 * NW);
    assert_eq!(report.total.internal_w, 0.0);
    assert_eq!(report.total.switching_w, 0.0);

    netlist.nets[1].activity = Some(edges(0.0, MHZ, 0.5));
    // Both inputs are quiet. Split falling edges evenly between 2 and 4 pJ.
    assert_close!(
        analyze(&library, &netlist, CLAMP).unwrap().total.internal_w,
        3.0 * PJ * MHZ
    );
}

#[test]
fn only_an_active_edge_requires_its_table_and_coordinates() {
    let mut library = parse_library(
        r#"cell (inv) {
             pin (A) {
               internal_power () {
                 rise_power (sl) { values ("1, 2", "3, 4") ; }
                 fall_power (scalar) { values ("3") ; }
               }
             }
             pin (Z) {} pin (W) {}
           }"#,
    );
    let mut netlist = driver_netlist();
    netlist.nets.push(net("nw", 0.0, 0.0, None));
    netlist.instances[0]
        .pins
        .push(connection("W", "nw", PinRole::Driver));

    netlist.nets[0].activity = Some(edges(0.0, MHZ, 0.5));
    let report = analyze(&library, &netlist, CLAMP).unwrap();
    assert_close!(report.total.internal_w, 3.0 * PJ * MHZ);

    let group = &mut library.cells[0].internal_power[0];
    std::mem::swap(&mut group.rise_power, &mut group.fall_power);
    netlist.nets[0].activity = Some(edges(MHZ, 0.0, 0.5));
    let report = analyze(&library, &netlist, CLAMP).unwrap();
    assert_close!(report.total.internal_w, 3.0 * PJ * MHZ);
}

#[test]
fn explicit_edge_rates_and_aggregate_toggles_supply_the_edge_frequencies() {
    let explicit = analyze(
        &main_library(),
        &netlist(edges(1.0e6, 3.0e6, 0.25), N1, Activity::vectorless(1.0e9)),
        CLAMP,
    )
    .unwrap();
    let split = analyze(
        &main_library(),
        &netlist(aggregate(4.0e6, 0.25), N1, Activity::vectorless(1.0e9)),
        CLAMP,
    )
    .unwrap();

    assert_close!(
        explicit.instance("u1").unwrap().power.internal_w,
        u1_internal_w(0.25, (0.5 * 1.0e6 + 1.5 * 3.0e6) * PJ)
    );
    assert_close!(
        split.instance("u1").unwrap().power.internal_w,
        u1_internal_w(0.25, (0.5 + 1.5) * 2.0e6 * PJ)
    );
    assert_close!(
        explicit.instance("u1").unwrap().power.internal_w - 1.0e-6,
        split.instance("u1").unwrap().power.internal_w
    );
    for name in ["u2", "u3", "u4", "u5"] {
        assert_eq!(
            explicit.instance(name).unwrap().power,
            split.instance(name).unwrap().power,
            "{name}"
        );
    }
}

#[test]
fn vectorless_default_activity_supplies_nets_without_one() {
    let vectorless = Activity::vectorless(2.0e9);
    assert_close!(
        vectorless.toggles_per_s(),
        VECTORLESS_TOGGLES_PER_CYCLE * 2.0e9
    );
    assert_eq!(
        vectorless.static_probability(),
        VECTORLESS_STATIC_PROBABILITY
    );

    let mut netlist = driver_netlist();
    netlist.default_activity = aggregate(1.0e7, 0.5);
    netlist.nets[1].activity = None;
    netlist.instances.push(instance(
        "u2",
        "inv",
        vec![connection("A", "n1", PinRole::Receiver)],
    ));
    netlist.instances.push(instance(
        "u3",
        "sink",
        vec![connection("I", "n1", PinRole::Receiver)],
    ));

    let report = analyze(&main_library(), &netlist, CLAMP).unwrap();
    assert_close!(report.instance("u1").unwrap().power.switching_w, 30.0e-6);
    assert_eq!(report.instance("u2").unwrap().power.switching_w, 0.0);
    assert_eq!(report.instance("u3").unwrap().power.switching_w, 0.0);
    assert_close!(report.total.switching_w, 30.0e-6);
    assert_close!(
        report.instance("u2").unwrap().power.leakage_w,
        inv_leakage_w(0.5)
    );

    netlist.default_activity = aggregate(1.0e6, 0.25);
    let report = analyze(&main_library(), &netlist, CLAMP).unwrap();
    assert_close!(report.total.switching_w, 3.0e-6);
    assert_close!(
        report.instance("u2").unwrap().power.leakage_w,
        inv_leakage_w(0.25)
    );
}

#[test]
fn conditional_leakage_blends_the_matching_state_with_the_cell_level_value() {
    let library = parse_library(
        "cell (c) { cell_leakage_power : 4.0 ;\n\
         leakage_power () { when : \"A&B\" ; value : 12.0 ; }\n\
         pin (A) { capacitance : 1.0 ; } pin (B) { capacitance : 1.0 ; }\n\
         pin (Z) { capacitance : 0.0 ; } }\n",
    );
    let mut netlist = condition_netlist("c", "na", "nb", 0.5);
    netlist.nets[0].activity = Some(aggregate(1.0e3, 1.0));

    let report = analyze(&library, &netlist, CLAMP).unwrap();
    assert_close!(
        report.instance("u1").unwrap().power.leakage_w,
        (0.5 * 12.0 + 0.5 * 4.0) * NW
    );

    netlist.nets[0].activity = Some(aggregate(1.0e3, 0.0));
    let report = analyze(&library, &netlist, CLAMP).unwrap();
    assert_close!(report.instance("u1").unwrap().power.leakage_w, 4.0 * NW);
}

#[test]
fn whole_cell_leakage_and_its_resolved_fallback_must_be_nonnegative() {
    let netlist = Netlist {
        supply_v: 1.0,
        default_activity: aggregate(0.0, 0.5),
        nets: vec![],
        instances: vec![instance("idle", "c", vec![])],
    };
    for (source, group) in [
        ("cell (c) { leakage_power () { value : -3 ; } }", Some(0)),
        ("default_cell_leakage_power : -3 ; cell (c) {}", None),
    ] {
        let diagnostics = analyze(&parse_library(source), &netlist, CLAMP).unwrap_err();
        assert_eq!(
            diagnostics.items,
            [Diagnostic::InvalidCellLeakage {
                instance: "idle".into(),
                group,
                power_w: -3.0 * NW,
            }]
        );
    }

    let library =
        parse_library("default_cell_leakage_power : 7 ; cell (c) { cell_leakage_power : -3 ; }");
    assert_close!(
        analyze(&library, &netlist, CLAMP).unwrap().total.leakage_w,
        7.0 * NW
    );
}

#[test]
fn overlapping_conditions_take_the_first_in_document_order_per_state() {
    let library = parse_library(
        "cell (c) { cell_leakage_power : 2.0 ;\n\
         leakage_power () { when : \"A&B\" ; value : 99.0 ; }\n\
         leakage_power () { when : \"A\" ; value : 10.0 ; }\n\
         pin (A) { capacitance : 1.0 ; } pin (B) { capacitance : 1.0 ; }\n\
         pin (Z) { capacitance : 0.0 ; } }\n",
    );

    let independent = analyze(&library, &condition_netlist("c", "na", "nb", 0.5), CLAMP).unwrap();
    assert_close!(
        independent.instance("u1").unwrap().power.leakage_w,
        (0.25 * 99.0 + 0.25 * 10.0 + 0.5 * 2.0) * NW
    );

    let shared = analyze(&library, &condition_netlist("c", "na", "na", 0.5), CLAMP).unwrap();
    assert_close!(
        shared.instance("u1").unwrap().power.leakage_w,
        (0.5 * 99.0 + 0.5 * 2.0) * NW
    );
}

#[test]
fn undriven_nets_carry_no_switching_power() {
    let mut netlist = driver_netlist();
    netlist.nets[0].wire_capacitance_f = 5.0 * PF;
    let report = analyze(&main_library(), &netlist, CLAMP).unwrap();
    assert_close!(report.total.switching_w, 0.5 * 2.0 * PF * 1.0e7);
    assert_close!(report.total.internal_w, u1_internal_w(0.5, 1.0e-6));
}

#[test]
fn missing_and_ambiguous_references_are_diagnosed_with_their_names() {
    let mut netlist = driver_netlist();
    netlist.instances[0].cell = "mux".into();
    assert_eq!(
        analyze(&main_library(), &netlist, CLAMP).unwrap_err().items,
        vec![Diagnostic::UnknownCell {
            instance: "u1".into(),
            cell: "mux".into(),
        }]
    );

    let mut netlist = driver_netlist();
    netlist.instances[0].pins[1].pin = "Q".into();
    assert_eq!(
        analyze(&main_library(), &netlist, CLAMP).unwrap_err().items,
        vec![Diagnostic::UnknownPin {
            instance: "u1".into(),
            pin: "Q".into(),
        }]
    );

    let mut netlist = driver_netlist();
    netlist.instances[0].pins[1].net = "n2".into();
    assert_eq!(
        analyze(&main_library(), &netlist, CLAMP).unwrap_err().items,
        vec![Diagnostic::UnknownNet {
            instance: "u1".into(),
            pin: "Z".into(),
            net: "n2".into(),
        }]
    );

    let mut netlist = driver_netlist();
    netlist.instances.push(instance(
        "u1",
        "sink",
        vec![connection("I", "n1", PinRole::Receiver)],
    ));
    assert_eq!(
        analyze(&main_library(), &netlist, CLAMP).unwrap_err().items,
        vec![Diagnostic::DuplicateInstance {
            instance: "u1".into(),
        }]
    );

    let mut netlist = driver_netlist();
    netlist.nets.push(net("n1", 0.0, 0.0, Some(N1)));
    assert_eq!(
        analyze(&main_library(), &netlist, CLAMP).unwrap_err().items,
        vec![Diagnostic::DuplicateNet { net: "n1".into() }]
    );

    let mut netlist = driver_netlist();
    netlist.instances[0].pins[1].pin = "A".into();
    assert_eq!(
        analyze(&main_library(), &netlist, CLAMP).unwrap_err().items,
        vec![Diagnostic::DuplicatePin {
            instance: "u1".into(),
            pin: "A".into(),
        }]
    );

    let mut netlist = driver_netlist();
    netlist.instances.push(instance(
        "u2",
        "inv",
        vec![
            connection("A", "in", PinRole::Receiver),
            connection("Z", "n1", PinRole::Driver),
        ],
    ));
    assert_eq!(
        analyze(&main_library(), &netlist, CLAMP).unwrap_err().items,
        vec![Diagnostic::MultipleDrivers {
            net: "n1".into(),
            drivers: 2,
        }]
    );

    let library = parse_library(&format!(
        "{INV}cell (naked) {{ pin (I) {{ direction : input ; }} }}\n"
    ));
    let mut netlist = driver_netlist();
    netlist.instances.push(instance(
        "u2",
        "naked",
        vec![connection("I", "n1", PinRole::Receiver)],
    ));
    assert_eq!(
        analyze(&library, &netlist, CLAMP).unwrap_err().items,
        vec![Diagnostic::MissingCapacitance {
            instance: "u2".into(),
            pin: "I".into(),
        }]
    );

    let library = Library {
        name: "hand".into(),
        units: Units::default(),
        nom_voltage_v: Some(1.0),
        default_cell_leakage_power_w: 0.0,
        templates: Vec::new(),
        cells: vec![Cell {
            name: "load".into(),
            leakage_power_w: 0.0,
            state_leakage: Vec::new(),
            pg_pins: Vec::new(),
            internal_power: Vec::new(),
            sequential: false,
            sequential_model: None,
            pins: vec![Pin {
                name: "I".into(),
                direction: None,
                capacitance_f: Some(-PF),
                rise_capacitance_f: None,
                fall_capacitance_f: None,
                function: None,
                three_state: false,
                state_function: false,
            }],
        }],
        skipped_groups: Vec::new(),
        skipped_groups_omitted: 0,
    };
    netlist.instances[1].cell = "load".into();
    assert_eq!(
        analyze(&library, &netlist, CLAMP).unwrap_err().items,
        vec![
            Diagnostic::UnknownCell {
                instance: "u1".into(),
                cell: "inv".into(),
            },
            Diagnostic::InvalidPinCapacitance {
                instance: "u2".into(),
                pin: "I".into(),
                capacitance_f: -PF,
            },
        ]
    );
}

#[test]
fn invalid_physical_quantities_and_activity_are_diagnosed() {
    for supply_v in [0.0, -1.0, f64::INFINITY] {
        let mut netlist = driver_netlist();
        netlist.supply_v = supply_v;
        assert_eq!(
            analyze(&main_library(), &netlist, CLAMP).unwrap_err().items,
            vec![Diagnostic::InvalidSupplyVoltage { supply_v }],
            "{supply_v}"
        );
    }

    let mut netlist = driver_netlist();
    netlist.supply_v = f64::NAN;
    assert!(matches!(
        analyze(&main_library(), &netlist, CLAMP)
            .unwrap_err()
            .items[..],
        [Diagnostic::InvalidSupplyVoltage { supply_v }] if supply_v.is_nan()
    ));

    for (field, expected) in [
        (
            "wire",
            Diagnostic::InvalidWireCapacitance {
                net: "n1".into(),
                capacitance_f: -PF,
            },
        ),
        (
            "slew",
            Diagnostic::InvalidSlew {
                net: "n1".into(),
                slew_s: -PS,
            },
        ),
    ] {
        let mut netlist = driver_netlist();
        if field == "wire" {
            netlist.nets[1].wire_capacitance_f = -PF;
        } else {
            netlist.nets[1].slew_s = -PS;
        }
        assert_eq!(
            analyze(&main_library(), &netlist, CLAMP).unwrap_err().items,
            vec![expected],
            "{field}"
        );
    }

    let mut netlist = driver_netlist();
    netlist.nets[1].wire_capacitance_f = f64::NAN;
    assert!(matches!(
        analyze(&main_library(), &netlist, CLAMP)
            .unwrap_err()
            .items.first(),
        Some(Diagnostic::InvalidWireCapacitance { net, .. }) if net == "n1"
    ));

    let mut netlist = driver_netlist();
    netlist.nets[1].slew_s = f64::INFINITY;
    assert!(matches!(
        analyze(&main_library(), &netlist, CLAMP)
            .unwrap_err()
            .items.first(),
        Some(Diagnostic::InvalidSlew { net, .. }) if net == "n1"
    ));

    for activity in [
        aggregate(-1.0, 0.5),
        aggregate(-f64::from_bits(1), 0.5),
        aggregate(1.0, -0.1),
        aggregate(1.0, 1.1),
        edges(1.0, -1.0, 0.5),
        edges(f64::INFINITY, 1.0, 0.5),
        edges(f64::MAX, f64::MAX, 0.5),
        edges(1.0, 1.0, 2.0),
    ] {
        let mut netlist = driver_netlist();
        netlist.nets[1].activity = Some(activity);
        assert_eq!(
            analyze(&main_library(), &netlist, CLAMP).unwrap_err().items,
            vec![Diagnostic::InvalidActivity {
                net: Some("n1".into()),
                activity,
            }],
            "{activity:?}"
        );

        let mut netlist = driver_netlist();
        netlist.default_activity = activity;
        assert_eq!(
            analyze(&main_library(), &netlist, CLAMP).unwrap_err().items,
            vec![Diagnostic::InvalidActivity {
                net: None,
                activity
            }],
            "{activity:?}"
        );
    }

    for activity in [aggregate(f64::NAN, 0.5), aggregate(1.0, f64::NAN)] {
        let mut netlist = driver_netlist();
        netlist.nets[1].activity = Some(activity);
        assert!(matches!(
            analyze(&main_library(), &netlist, CLAMP).unwrap_err().items[..],
            [Diagnostic::InvalidActivity { net: Some(_), .. }]
        ));

        let mut netlist = driver_netlist();
        netlist.default_activity = activity;
        assert!(matches!(
            analyze(&main_library(), &netlist, CLAMP).unwrap_err().items[..],
            [Diagnostic::InvalidActivity { net: None, .. }]
        ));
    }
}

#[test]
fn receiver_capacitance_and_derived_load_must_be_finite() {
    let mut library = main_library();
    let mut netlist = driver_netlist();
    netlist.instances.push(instance(
        "u2",
        "sink",
        vec![connection("I", "n1", PinRole::Receiver)],
    ));
    let sink = library
        .cells
        .iter_mut()
        .find(|cell| cell.name == "sink")
        .unwrap();
    sink.pins[0].capacitance_f = Some(f64::INFINITY);
    sink.pins[0].rise_capacitance_f = Some(PF);
    sink.pins[0].fall_capacitance_f = Some(-PF);
    assert_eq!(
        analyze(&library, &netlist, CLAMP).unwrap_err().items,
        [Diagnostic::InvalidPinCapacitance {
            instance: "u2".into(),
            pin: "I".into(),
            capacitance_f: f64::INFINITY,
        }]
    );
    assert_eq!(
        analyze_with_pin_capacitance(&library, &netlist, CLAMP, PinCapacitance::MaxEdge)
            .unwrap_err()
            .items,
        [Diagnostic::InvalidPinCapacitance {
            instance: "u2".into(),
            pin: "I".into(),
            capacitance_f: -PF,
        }]
    );

    let sink = library
        .cells
        .iter_mut()
        .find(|cell| cell.name == "sink")
        .unwrap();
    sink.pins[0].capacitance_f = Some(f64::MAX);
    netlist.nets[1].wire_capacitance_f = f64::MAX;
    assert_eq!(
        analyze(&library, &netlist, CLAMP).unwrap_err().items,
        [Diagnostic::NonFiniteNetLoad { net: "n1".into() }]
    );
}

#[test]
fn non_finite_components_and_totals_are_reported_at_the_level_that_overflows() {
    let mut library = parse_library("cell (inv) { pin (A) {} pin (Z) {} }");
    let mut netlist = driver_netlist();
    netlist.nets[1].wire_capacitance_f = f64::MAX;
    netlist.nets[1].activity = Some(aggregate(4.0, 0.5));
    let instance_overflow = [Diagnostic::NonFiniteInstancePower {
        instance: "u1".into(),
    }];
    assert_eq!(
        analyze(&library, &netlist, CLAMP).unwrap_err().items,
        instance_overflow
    );

    netlist.nets[1].activity = Some(aggregate(2.0, 0.5));
    assert_eq!(
        analyze(&library, &netlist, CLAMP).unwrap().total.total_w(),
        f64::MAX
    );
    library.cells[0].leakage_power_w = f64::MAX;
    assert_eq!(
        analyze(&library, &netlist, CLAMP).unwrap_err().items,
        instance_overflow
    );

    library.cells[0].leakage_power_w = 0.0;
    netlist.nets.push(Net {
        name: "n2".into(),
        ..netlist.nets[1].clone()
    });
    netlist.instances.push(instance(
        "u2",
        "inv",
        vec![connection("Z", "n2", PinRole::Driver)],
    ));
    assert_eq!(
        analyze(&library, &netlist, CLAMP).unwrap_err().items,
        [Diagnostic::NonFiniteDesignPower {
            instance: "u2".into()
        }]
    );
}

#[test]
fn condition_precedence_and_spacing_follow_the_liberty_truth_tables() {
    for state in 0..8 {
        let [a, b, c] = [1, 2, 4].map(|bit| state & bit != 0);
        let probabilities = [a, b, c, false].map(f64::from);
        for (condition, selected) in [
            ("A+B*C", a || (b && c)),
            ("!A'", a),
            ("A B^C", a && (b ^ c)),
            ("A^B\tC", (a ^ b) && c),
            ("(A+B)'", !(a || b)),
            (" ! A ^ B ' ", !a ^ !b),
            (" ( A )  ( B + C ) ", a && (b || c)),
            (" A '  ! B ", !a && !b),
            ("( 1 & A ) | ( B * 0 )", a),
        ] {
            let power = conditional_power(condition, probabilities);
            assert_close!(power.leakage_w, if selected { 5.0 * NW } else { NW });
            assert_close!(power.internal_w, if selected { PJ * MHZ } else { 0.0 });
        }
    }
}

/// The condition gates both a 5 nW leakage group and a 1 pJ internal group.
/// Independent nets have fixed probabilities and one million transitions/s.
fn conditional_power(condition: &str, probabilities: [f64; 4]) -> Power {
    let library = parse_library(&format!(
        r#"
        cell (c) {{
            cell_leakage_power : 1 ;
            leakage_power () {{ when : "{condition}" ; value : 5 ; }}
            pin (A) {{
                internal_power () {{
                    when : "{condition}" ;
                    rise_power (scalar) {{ values ("1") ; }}
                    fall_power (scalar) {{ values ("1") ; }}
                }}
            }}
            pin (B) {{}} pin (C) {{}} pin (D) {{}}
        }}"#
    ));
    let pins = ["A", "B", "C", "D"];
    let design = Netlist {
        supply_v: 1.0,
        default_activity: N1,
        nets: pins
            .iter()
            .zip(probabilities)
            .map(|(pin, p)| net(pin, 0.0, 0.0, Some(aggregate(MHZ, p))))
            .collect(),
        instances: vec![instance(
            "u1",
            "c",
            pins.iter()
                .map(|pin| connection(pin, pin, PinRole::Receiver))
                .collect(),
        )],
    };
    analyze(&library, &design, CLAMP)
        .unwrap_or_else(|e| panic!("{condition:?}: {e}"))
        .total
}

/// Replaying a seed changes only the spelling of its fully parenthesized tree.
struct Spelling {
    and: &'static str,
    or: &'static str,
    postfix: bool,
    expand_xor: bool,
}

impl Spelling {
    fn expression(&self, seed: &mut u32, depth: usize) -> String {
        *seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        let choice = (*seed >> 16) as usize;
        if depth == 0 {
            return ["A", "B", "C", "D"][choice % 4].into();
        }
        let left = self.expression(seed, depth - 1);
        if choice.is_multiple_of(4) {
            return if self.postfix {
                format!("({left}')")
            } else {
                format!("(!{left})")
            };
        }
        let right = self.expression(seed, depth - 1);
        match choice % 4 {
            1 => format!("({left}{}{right})", self.and),
            2 => format!("({left}{}{right})", self.or),
            _ if self.expand_xor => format!("(({left}&!{right})|(!{left}&{right}))"),
            _ => format!("({left}^{right})"),
        }
    }
}

#[test]
fn seeded_condition_spellings_preserve_leakage_and_internal_power() {
    let basic = Spelling {
        and: "&",
        or: "|",
        postfix: false,
        expand_xor: true,
    };
    let probabilities = [0.125, 0.375, 0.625, 0.875];
    for seed in 1..=64 {
        let generate = |spelling: &Spelling| {
            let mut state = seed;
            spelling.expression(&mut state, 3)
        };
        let reference = generate(&basic);
        let expected = conditional_power(&reference, probabilities);
        for and in ["&", "*", " "] {
            for or in ["|", "+"] {
                for postfix in [false, true] {
                    let spelling = Spelling {
                        and,
                        or,
                        postfix,
                        expand_xor: false,
                    };
                    let condition = generate(&spelling);
                    let actual = conditional_power(&condition, probabilities);
                    assert_eq!(actual, expected, "{condition} versus {reference}");
                }
            }
        }
    }
}

#[test]
fn unsupported_conditions_are_diagnosed_with_their_position() {
    for (condition, position) in [
        ("A~B", 1),
        ("(A", 2),
        ("A&B&", 4),
        ("A * ", 4),
        ("A ^ +B", 4),
        ("A + (B ", 7),
        ("(A)(B)", 3),
        ("A!B", 1),
        ("A'B", 2),
        ("", 0),
        ("   ", 3),
        ("A)", 1),
        ("!A|", 3),
    ] {
        let library = parse_library(&leaking_cell(condition));
        let diagnostics =
            analyze(&library, &condition_netlist("c", "na", "nb", 0.5), CLAMP).unwrap_err();
        assert_eq!(
            diagnostics.items,
            vec![Diagnostic::UnsupportedCondition {
                instance: "u1".into(),
                pin: None,
                condition: condition.into(),
                position,
            }],
            "{condition:?}"
        );
    }

    let library = parse_library(
        "cell (c) {\n\
         pin (A) { capacitance : 1.0 ; internal_power () { when : \"A~B\" ;\n\
         rise_power (scalar) { values (\"1\") ; } fall_power (scalar) { values (\"1\") ; } } }\n\
         pin (B) { capacitance : 1.0 ; }\n\
         pin (Z) { capacitance : 0.0 ; } }\n",
    );
    assert_eq!(
        analyze(&library, &condition_netlist("c", "na", "nb", 0.5), CLAMP)
            .unwrap_err()
            .items,
        vec![Diagnostic::UnsupportedCondition {
            instance: "u1".into(),
            pin: Some("A".into()),
            condition: "A~B".into(),
            position: 1,
        }]
    );
}

#[test]
fn condition_pins_must_exist_and_be_connected() {
    let library = parse_library(&leaking_cell("Q"));
    assert_eq!(
        analyze(&library, &condition_netlist("c", "na", "nb", 0.5), CLAMP)
            .unwrap_err()
            .items,
        vec![Diagnostic::UnknownConditionPin {
            instance: "u1".into(),
            condition: "Q".into(),
            pin: "Q".into(),
        }]
    );

    let netlist = Netlist {
        supply_v: 1.0,
        default_activity: N1,
        nets: vec![net("n1", 2.0, 150.0, Some(N1))],
        instances: vec![instance(
            "u1",
            "inv",
            vec![connection("Z", "n1", PinRole::Driver)],
        )],
    };
    assert_eq!(
        analyze(&main_library(), &netlist, CLAMP).unwrap_err().items,
        vec![Diagnostic::UnconnectedConditionPin {
            instance: "u1".into(),
            pin: "A".into(),
        }]
    );

    let pins: Vec<String> = (0..=MAX_CONDITION_PINS)
        .map(|index| format!("P{index}"))
        .collect();
    let declarations: String = pins
        .iter()
        .map(|pin| format!("pin ({pin}) {{ capacitance : 1.0 ; }}"))
        .collect();
    let library = parse_library(&format!(
        "cell (wide) {{ cell_leakage_power : 1.0 ;\n\
         leakage_power () {{ when : \"{}\" ; value : 5.0 ; }}\n\
         {declarations} }}\n",
        pins.join("&")
    ));
    let nets: Vec<Net> = pins
        .iter()
        .map(|pin| net(pin, 0.0, 0.0, Some(aggregate(1.0e3, 0.5))))
        .collect();
    let connections: Vec<Connection> = pins
        .iter()
        .map(|pin| connection(pin, pin, PinRole::Receiver))
        .collect();
    let netlist = Netlist {
        supply_v: 1.0,
        default_activity: N1,
        nets,
        instances: vec![instance("u1", "wide", connections)],
    };
    assert_eq!(
        analyze(&library, &netlist, CLAMP).unwrap_err().items,
        vec![Diagnostic::ConditionFanIn {
            instance: "u1".into(),
            pins: MAX_CONDITION_PINS + 1,
        }]
    );
}

#[test]
fn ambiguous_internal_power_groups_are_diagnosed() {
    let library = parse_library(
        "cell (c) { internal_power () { rise_power (scalar) { values (\"1\") ; } fall_power (scalar) { values (\"1\") ; } } pin (A) { capacitance : 1.0 ; } pin (B) { capacitance : 1.0 ; } }\n",
    );
    assert_eq!(
        analyze(&library, &condition_netlist("c", "na", "nb", 0.5), CLAMP)
            .unwrap_err()
            .items,
        vec![Diagnostic::CellLevelInternalPower {
            instance: "u1".into(),
        }]
    );

    let library = parse_library(&INV.replacen("related_pin : \"A\"", "related_pin : \"Q\"", 1));
    assert_eq!(
        analyze(&library, &driver_netlist(), CLAMP)
            .unwrap_err()
            .items,
        vec![Diagnostic::UnknownRelatedPin {
            instance: "u1".into(),
            pin: "Z".into(),
            related_pin: "Q".into(),
        }]
    );
}

#[test]
fn a_failed_table_lookup_is_a_diagnostic() {
    let mut netlist = driver_netlist();
    netlist.nets[0].slew_s = f64::MAX;
    assert_eq!(
        analyze(&main_library(), &netlist, Boundary::Extrapolate)
            .unwrap_err()
            .items,
        vec![Diagnostic::Lookup {
            instance: "u1".into(),
            pin: "Z".into(),
            group: 1,
            edge: Edge::Rise,
            source: LookupError::NonFiniteResult,
        }]
    );
    assert!(analyze(&main_library(), &netlist, CLAMP).is_ok());
}

#[test]
fn diagnostics_are_bounded_and_count_what_they_omit() {
    let instances: Vec<Instance> = (0..40)
        .map(|index| instance(&format!("u{index}"), "missing", Vec::new()))
        .collect();
    let netlist = Netlist {
        supply_v: 1.0,
        default_activity: N1,
        nets: Vec::new(),
        instances,
    };
    let diagnostics = analyze(&main_library(), &netlist, CLAMP).unwrap_err();
    assert_eq!(diagnostics.items.len(), MAX_DIAGNOSTICS);
    assert_eq!(diagnostics.omitted, 40 - MAX_DIAGNOSTICS);
    assert_eq!(
        diagnostics.items[0],
        Diagnostic::UnknownCell {
            instance: "u0".into(),
            cell: "missing".into(),
        }
    );
    assert!(diagnostics.to_string().contains("omitted"));
}

#[test]
fn waveform_and_spef_feed_propagation_and_asymmetric_power() {
    use power_ir::{power::propagate_activity, spef, wavequery};

    let cell = r#"
        cell (inv) {
          pin (A) {
            internal_power () {
              rise_power (scalar) { values ("2") ; }
              fall_power (scalar) { values ("5") ; }
            }
          }
          pin (Z) { function : "!A" ; }
        }
    "#;
    let library = parse_library(&format!("{cell}{SINK}"));
    let mut design = Netlist {
        supply_v: 1.2,
        default_activity: Activity::vectorless(1e6),
        nets: vec![net("pulse", 0.0, 100.0, None), net("out", 0.0, 100.0, None)],
        instances: vec![
            instance(
                "u1",
                "inv",
                vec![
                    connection("A", "pulse", PinRole::Receiver),
                    connection("Z", "out", PinRole::Driver),
                ],
            ),
            instance(
                "load",
                "sink",
                vec![connection("I", "out", PinRole::Receiver)],
            ),
        ],
    };
    let parasitics = spef::parse(
        "*SPEF \"IEEE 1481-1999\"\n*DESIGN \"top\"\n*C_UNIT 1 PF\n*D_NET out 4\n*END\n",
    )
    .unwrap();
    assert_eq!(spef::annotate(&parasitics, &mut design, 10).annotated, 1);
    let options = wavequery::Options {
        scope: Some(wavequery::Scope::UnambiguousPath("tb.dut.u")),
        ..Default::default()
    };
    let waveform = include_str!("fixtures/wavequery/activity.json");
    assert_eq!(
        wavequery::annotate(waveform, &mut design, &options)
            .unwrap()
            .annotated,
        1
    );
    assert_eq!(design.nets[1].activity, None);

    let result = propagate_activity(&library, &design);
    assert!(result.diagnostics.items.is_empty());
    let (rise, fall) = (3e8, 2e8);
    assert_eq!(
        result.netlist.nets[0].activity,
        Some(edges(rise, fall, 0.7))
    );
    let out = result.netlist.nets[1].activity.unwrap();
    assert_close!(out.static_probability(), 0.3);
    assert_close!(out.toggles_per_s(), rise + fall);
    let report = analyze(&library, &result.netlist, CLAMP).unwrap();
    // 4 pF of wire and the sink's 3 pF, at 1.2 V. Only the input pin
    // dissipates internal energy, 2 pJ per rise and 5 pJ per fall.
    assert_close!(
        report.total.switching_w,
        0.5 * 7.0 * PF * 1.2_f64.powi(2) * (rise + fall)
    );
    assert_close!(report.total.internal_w, (2.0 * rise + 5.0 * fall) * PJ);
}

/// Transitions per second of the pins and output of the arc-split fixtures.
const SPLIT_RATE: f64 = MHZ;

/// The internal power in watts of one cell whose output `Z` has a scalar arc
/// per entry of `arcs`, `(related pin, picojoules)`, and `attributes`. Each
/// pin of `inputs` is `(pin, net, static probability)`; every net toggles
/// [`SPLIT_RATE`] times per second. A pin with an empty net name is declared
/// but left unconnected.
fn split_power(attributes: &str, arcs: &[(&str, u32)], inputs: &[(&str, &str, f64)]) -> f64 {
    let pins: String = inputs
        .iter()
        .map(|(pin, ..)| format!("pin ({pin}) {{ capacitance : 0.0 ; }} "))
        .collect();
    let groups: String = arcs
        .iter()
        .map(|&(related, pj)| scalar_arc(related, pj))
        .collect();
    let library = parse_library(&format!(
        "cell (g) {{ {pins}pin (Z) {{ {attributes} {groups} }} }}\n"
    ));
    let mut nets = vec![net("out", 0.0, 0.0, Some(aggregate(SPLIT_RATE, 0.5)))];
    let mut connections = vec![connection("Z", "out", PinRole::Driver)];
    for &(pin, name, probability) in inputs {
        if name.is_empty() {
            continue;
        }
        connections.push(connection(pin, name, PinRole::Receiver));
        if nets.iter().all(|net| net.name != name) {
            let activity = aggregate(SPLIT_RATE, probability);
            nets.push(net(name, 0.0, 0.0, Some(activity)));
        }
    }
    let netlist = Netlist {
        supply_v: 1.0,
        default_activity: aggregate(0.0, 0.5),
        nets,
        instances: vec![instance("u", "g", connections)],
    };
    analyze(&library, &netlist, CLAMP).unwrap().total.internal_w
}

/// The watts of `energy` picojoules at each output transition.
fn split_watts(energy: f64) -> f64 {
    energy * PJ * SPLIT_RATE
}

const A_AND_B: &str = "function : \"A&B\" ;";
const UNEQUAL: &[(&str, &str, f64)] = &[("A", "a", 0.9), ("B", "b", 0.1)];
const TWO_AND_SIX: &[(&str, u32)] = &[("A", 2), ("B", 6)];

#[test]
fn arcs_are_weighed_by_the_probability_of_sensitisation() {
    // A moves Z while B is high (0.1), B while A is high (0.9).
    let actual = split_power(A_AND_B, TWO_AND_SIX, UNEQUAL);
    assert_close!(actual, split_watts(0.1 * 2.0 + 0.9 * 6.0));
}

#[test]
fn arcs_without_a_usable_function_are_shared_by_rate() {
    let by_rate = split_watts(4.0);
    for attributes in [
        "",
        "function : \"A&\" ;",
        "function : \"A&B\" ; three_state : \"!B\" ;",
        // `IQ` is no connected pin, so the duty of `A` is unknown.
        "function : \"A&IQ\" ;",
    ] {
        assert_close!(split_power(attributes, TWO_AND_SIX, UNEQUAL), by_rate);
    }
}

#[test]
fn a_related_pin_outside_the_function_has_duty_one_half() {
    // Duties: A 0.1 (B high), C 0.5 (not in the function).
    let inputs = [("A", "a", 0.9), ("B", "b", 0.1), ("C", "c", 0.9)];
    let actual = split_power(A_AND_B, &[("A", 2), ("C", 6)], &inputs);
    assert_close!(actual, split_watts((0.1 * 2.0 + 0.5 * 6.0) / 0.6));
    // Both arcs of a state-variable function are outside it.
    let actual = split_power("function : \"IQ\" ;", TWO_AND_SIX, UNEQUAL);
    assert_close!(actual, split_watts(4.0));
}

#[test]
fn an_unconnected_related_pin_has_no_weight() {
    // B is open and the function does not name it, so A keeps its duty and
    // takes every transition.
    let inputs = [("A", "a", 0.9), ("B", "", 0.5)];
    let actual = split_power("function : \"A\" ;", TWO_AND_SIX, &inputs);
    assert_close!(actual, split_watts(2.0));
    // The function names the open B, so the duty of A is unknown.
    let actual = split_power(A_AND_B, TWO_AND_SIX, &inputs);
    assert_close!(actual, split_watts(2.0));
}

#[test]
fn pins_on_one_net_change_together() {
    // With A and B on one net, A&B is that net: both duties are one. A^B is
    // constant, so every weight is zero and the arcs share equally.
    let tied = [("A", "a", 0.9), ("B", "a", 0.9)];
    for attributes in [A_AND_B, "function : \"A^B\" ;"] {
        let actual = split_power(attributes, TWO_AND_SIX, &tied);
        assert_close!(actual, split_watts(4.0));
    }
    // (A&C)|(B&!C) with A and B on one net is that net, whatever C is.
    let inputs = [("A", "a", 0.9), ("B", "a", 0.9), ("C", "c", 0.2)];
    let actual = split_power(
        "function : \"(A&C)|(B&!C)\" ;",
        &[("A", 2), ("C", 6)],
        &inputs,
    );
    assert_close!(actual, split_watts(2.0));
}
