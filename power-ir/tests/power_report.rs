//! Analytic checks for the gate-power summary and its PDN current taps.
//!
//! The reports below are built by hand from exact watt values, so every
//! expected total, ranking and JSON byte is a hand calculation with the rules
//! documented on `power::report`. One test runs `analyze` on an original
//! synthetic library to reach the same surfaces from a real netlist.

use power_ir::liberty::{Boundary, Library};
use power_ir::pdn::{CurrentTap, Model, NodeId, SolveOptions};
use power_ir::power::{
    analyze, current_taps, Activity, Connection, HierarchyGroup, Instance, InstancePower, Net,
    Netlist, PinRole, Power, PowerTotal, RankedPower, Report, Summary, SummaryError, TapError,
    TapMapping,
};

/// Seconds per picosecond.
const PS: f64 = 1e-12;
/// Farads per picofarad.
const PF: f64 = 1e-12;

fn watts(leakage_w: f64, internal_w: f64, switching_w: f64) -> Power {
    Power {
        leakage_w,
        internal_w,
        switching_w,
    }
}

fn entry(name: &str, power: Power) -> InstancePower {
    InstancePower {
        instance: name.into(),
        power,
    }
}

fn report_of(entries: &[InstancePower]) -> Report {
    Report {
        instances: entries.to_vec(),
        total: Power::default(),
    }
}

fn summarize(entries: &[InstancePower], top_k: usize) -> Summary {
    Summary::new(&report_of(entries), top_k).unwrap()
}

fn total(leakage_w: f64, internal_w: f64, switching_w: f64, total_w: f64) -> PowerTotal {
    PowerTotal {
        leakage_w,
        internal_w,
        switching_w,
        total_w,
    }
}

fn names(top: &[RankedPower]) -> Vec<&str> {
    top.iter().map(|ranked| ranked.instance.as_str()).collect()
}

fn paths(summary: &Summary) -> Vec<&str> {
    summary
        .hierarchy
        .iter()
        .map(|group| group.path.as_str())
        .collect()
}

fn assert_near(actual: f64, expected: f64, tolerance: f64) {
    assert!(
        (actual - expected).abs() <= tolerance,
        "{actual} is not within {tolerance} of {expected}"
    );
}

fn assert_close(actual: f64, expected: f64) {
    assert_near(actual, expected, 1e-12 * actual.abs().max(expected.abs()));
}

fn assert_total_close(actual: PowerTotal, expected: PowerTotal) {
    assert_close(actual.leakage_w, expected.leakage_w);
    assert_close(actual.internal_w, expected.internal_w);
    assert_close(actual.switching_w, expected.switching_w);
    assert_close(actual.total_w, expected.total_w);
}

/// `assert_eq!` for errors: NaN never equals itself, so compare the Debug
/// rendering too.
fn assert_error<T: PartialEq + std::fmt::Debug>(actual: T, expected: T) {
    let rendered = format!("{actual:?}");
    assert!(
        actual == expected || rendered == format!("{expected:?}"),
        "got {actual:?}, expected {expected:?}"
    );
}

/// Every ordering of `0..n`, each once.
fn permutations(n: usize) -> Vec<Vec<usize>> {
    fn insert(first: usize, rest: Vec<Vec<usize>>) -> Vec<Vec<usize>> {
        rest.into_iter()
            .flat_map(|permutation| {
                (0..=permutation.len()).map(move |at| {
                    let mut ordered = permutation.clone();
                    ordered.insert(at, first);
                    ordered
                })
            })
            .collect()
    }
    (0..n)
        .rev()
        .fold(vec![Vec::new()], |orders, first| insert(first, orders))
}

fn reordered(entries: &[InstancePower], order: &[usize]) -> Vec<InstancePower> {
    order.iter().map(|&index| entries[index].clone()).collect()
}

/// Three flat instances of 0.1, 0.2 and 0.3 W, in netlist order `c`, `a`,
/// `b`. Their sum depends on the addition order: `(0.1 + 0.2) + 0.3` is not
/// `0.6`, and the canonical order `a`, `b`, `c` gives `(0.2 + 0.3) + 0.1`,
/// which is.
fn floating_entries() -> Vec<InstancePower> {
    vec![
        entry("c", watts(0.0, 0.0, 0.1)),
        entry("a", watts(0.0, 0.0, 0.2)),
        entry("b", watts(0.0, 0.0, 0.3)),
    ]
}

/// Five instances over three levels and one flat name, in an order that is
/// neither canonical nor by power.
fn hierarchy_entries() -> Vec<InstancePower> {
    vec![
        entry("u5", watts(0.5, 0.0, 0.0)),
        entry("io/u0", watts(1000.0, 2000.0, 3000.0)),
        entry("core/ctrl/u0", watts(100.0, 200.0, 300.0)),
        entry("core/alu/u1", watts(10.0, 20.0, 30.0)),
        entry("core/alu/u0", watts(1.0, 2.0, 3.0)),
    ]
}

#[test]
fn json_is_byte_identical_whatever_the_instance_order() {
    let entries = floating_entries();
    let naive = entries
        .iter()
        .fold(0.0, |sum, entry| sum + entry.power.switching_w);
    assert_ne!(naive, 0.6);

    let canonical = summarize(&entries, 2).to_string();
    assert_eq!(
        canonical,
        concat!(
            "{\"schema\":\"power-ir/power-report/1\",\"total_count\":3,\"top_k\":2,",
            "\"truncated\":true,\"design\":{\"leakage_w\":0.0,\"internal_w\":0.0,",
            "\"switching_w\":0.6,\"total_w\":0.6},\"hierarchy\":[],\"top\":[",
            "{\"rank\":1,\"instance\":\"b\",\"leakage_w\":0.0,\"internal_w\":0.0,",
            "\"switching_w\":0.3,\"total_w\":0.3},",
            "{\"rank\":2,\"instance\":\"a\",\"leakage_w\":0.0,\"internal_w\":0.0,",
            "\"switching_w\":0.2,\"total_w\":0.2}]}"
        )
    );
    for order in permutations(3) {
        assert_eq!(
            summarize(&reordered(&entries, &order), 2).to_string(),
            canonical
        );
    }
}

#[test]
fn hierarchy_json_is_byte_identical_whatever_the_instance_order() {
    let entries = hierarchy_entries();
    for top_k in [0, 2, 3, 9] {
        let canonical = summarize(&entries, top_k).to_string();
        for order in permutations(5) {
            assert_eq!(
                summarize(&reordered(&entries, &order), top_k).to_string(),
                canonical,
                "top_k {top_k}, order {order:?}"
            );
        }
    }
}

#[test]
fn component_totals_roll_up_the_hierarchy() {
    let summary = summarize(&hierarchy_entries(), 9);
    assert_eq!(summary.total_count, 5);
    assert_total_close(summary.design, total(1111.5, 2222.0, 3333.0, 6666.5));
    assert_eq!(paths(&summary), ["core", "core/alu", "core/ctrl", "io"]);
    assert_eq!(
        summary.hierarchy,
        [
            HierarchyGroup {
                path: "core".into(),
                instance_count: 3,
                total: total(111.0, 222.0, 333.0, 666.0),
            },
            HierarchyGroup {
                path: "core/alu".into(),
                instance_count: 2,
                total: total(11.0, 22.0, 33.0, 66.0),
            },
            HierarchyGroup {
                path: "core/ctrl".into(),
                instance_count: 1,
                total: total(100.0, 200.0, 300.0, 600.0),
            },
            HierarchyGroup {
                path: "io".into(),
                instance_count: 1,
                total: total(1000.0, 2000.0, 3000.0, 6000.0),
            },
        ]
    );
    // The flat instance is in no group, and the design total counts every
    // instance once: it is the top-level groups plus `u5`, not the sum of
    // all four groups.
    let top_level = summary.hierarchy[0].total.total_w + summary.hierarchy[3].total.total_w;
    assert_eq!(summary.design.total_w - top_level, 0.5);
    let every_group: f64 = summary
        .hierarchy
        .iter()
        .map(|group| group.total.total_w)
        .sum();
    assert_ne!(every_group, summary.design.total_w);
    assert_eq!(
        summary.to_string(),
        concat!(
            "{\"schema\":\"power-ir/power-report/1\",\"total_count\":5,\"top_k\":9,",
            "\"truncated\":false,\"design\":{\"leakage_w\":1111.5,\"internal_w\":2222.0,",
            "\"switching_w\":3333.0,\"total_w\":6666.5},\"hierarchy\":[",
            "{\"path\":\"core\",\"instance_count\":3,\"leakage_w\":111.0,\"internal_w\":222.0,",
            "\"switching_w\":333.0,\"total_w\":666.0},",
            "{\"path\":\"core/alu\",\"instance_count\":2,\"leakage_w\":11.0,\"internal_w\":22.0,",
            "\"switching_w\":33.0,\"total_w\":66.0},",
            "{\"path\":\"core/ctrl\",\"instance_count\":1,\"leakage_w\":100.0,\"internal_w\":200.0,",
            "\"switching_w\":300.0,\"total_w\":600.0},",
            "{\"path\":\"io\",\"instance_count\":1,\"leakage_w\":1000.0,\"internal_w\":2000.0,",
            "\"switching_w\":3000.0,\"total_w\":6000.0}],\"top\":[",
            "{\"rank\":1,\"instance\":\"io/u0\",\"leakage_w\":1000.0,\"internal_w\":2000.0,",
            "\"switching_w\":3000.0,\"total_w\":6000.0},",
            "{\"rank\":2,\"instance\":\"core/ctrl/u0\",\"leakage_w\":100.0,\"internal_w\":200.0,",
            "\"switching_w\":300.0,\"total_w\":600.0},",
            "{\"rank\":3,\"instance\":\"core/alu/u1\",\"leakage_w\":10.0,\"internal_w\":20.0,",
            "\"switching_w\":30.0,\"total_w\":60.0},",
            "{\"rank\":4,\"instance\":\"core/alu/u0\",\"leakage_w\":1.0,\"internal_w\":2.0,",
            "\"switching_w\":3.0,\"total_w\":6.0},",
            "{\"rank\":5,\"instance\":\"u5\",\"leakage_w\":0.5,\"internal_w\":0.0,",
            "\"switching_w\":0.0,\"total_w\":0.5}]}"
        )
    );
}

#[test]
fn a_deep_instance_counts_at_every_level_once() {
    let summary = summarize(
        &[
            entry("a/b/c/d", watts(1.0, 0.0, 0.0)),
            entry("a/b/e", watts(0.0, 2.0, 0.0)),
            entry("a/f", watts(0.0, 0.0, 4.0)),
            entry("g", watts(0.0, 0.0, 8.0)),
        ],
        4,
    );
    assert_eq!(paths(&summary), ["a", "a/b", "a/b/c"]);
    let counts: Vec<usize> = summary
        .hierarchy
        .iter()
        .map(|group| group.instance_count)
        .collect();
    assert_eq!(counts, [3, 2, 1]);
    let totals: Vec<f64> = summary
        .hierarchy
        .iter()
        .map(|group| group.total.total_w)
        .collect();
    assert_eq!(totals, [7.0, 3.0, 1.0]);
    assert_eq!((summary.total_count, summary.design.total_w), (4, 15.0));
}

#[test]
fn equal_power_ties_break_by_instance_name_across_the_cutoff() {
    // `a`, `b` and `c` each total 1 W from different components; `d` leads.
    let entries = [
        entry("d", watts(0.0, 2.0, 0.0)),
        entry("c", watts(1.0, 0.0, 0.0)),
        entry("b", watts(0.0, 0.0, 1.0)),
        entry("a", watts(0.5, 0.5, 0.0)),
    ];
    for order in permutations(4) {
        let shuffled = reordered(&entries, &order);
        let cut = summarize(&shuffled, 2);
        assert_eq!(names(&cut.top), ["d", "a"]);
        assert_eq!((cut.total_count, cut.truncated), (4, true));
        let past = summarize(&shuffled, 3);
        assert_eq!(names(&past.top), ["d", "a", "b"]);
        assert_eq!((past.total_count, past.truncated), (4, true));
        let whole = summarize(&shuffled, 4);
        assert_eq!(names(&whole.top), ["d", "a", "b", "c"]);
        assert_eq!((whole.total_count, whole.truncated), (4, false));
    }
}

#[test]
fn signed_zero_totals_tie_by_name() {
    let entries = [
        entry("b", watts(0.0, 0.0, 0.0)),
        entry("a", watts(-0.0, -0.0, -0.0)),
    ];
    assert!(entries[1].power.total_w().is_sign_negative());
    assert_eq!(names(&summarize(&entries, 2).top), ["a", "b"]);
}

#[test]
fn top_k_bounds_the_ranked_list_and_nothing_else() {
    let entries = hierarchy_entries();
    let whole = summarize(&entries, 5);
    for top_k in [0, 1, 4, 5, 6, usize::MAX] {
        let summary = summarize(&entries, top_k);
        let kept = top_k.min(5);
        assert_eq!(summary.top_k, top_k);
        assert_eq!(summary.total_count, 5);
        assert_eq!(summary.top.len(), kept);
        assert_eq!(summary.truncated, top_k < 5);
        assert_eq!(summary.design, whole.design);
        assert_eq!(summary.hierarchy, whole.hierarchy);
        assert_eq!(names(&summary.top), names(&whole.top)[..kept]);
        let ranks: Vec<usize> = summary.top.iter().map(|ranked| ranked.rank).collect();
        assert_eq!(ranks, (1..=kept).collect::<Vec<_>>());
    }
    assert_eq!(names(&summarize(&entries, 0).top), Vec::<&str>::new());
    assert_eq!(
        names(&summarize(&entries, 2).top),
        ["io/u0", "core/ctrl/u0"]
    );
}

#[test]
fn json_escapes_instance_names_and_paths() {
    let summary = summarize(
        &[entry(
            "a/\"q\"\\tab\tline\n\x01\u{7f}",
            watts(1.0, 0.0, 0.0),
        )],
        1,
    );
    assert_eq!(
        summary.to_string(),
        concat!(
            "{\"schema\":\"power-ir/power-report/1\",\"total_count\":1,\"top_k\":1,",
            "\"truncated\":false,\"design\":{\"leakage_w\":1.0,\"internal_w\":0.0,",
            "\"switching_w\":0.0,\"total_w\":1.0},\"hierarchy\":[",
            "{\"path\":\"a\",\"instance_count\":1,\"leakage_w\":1.0,\"internal_w\":0.0,",
            "\"switching_w\":0.0,\"total_w\":1.0}],\"top\":[",
            "{\"rank\":1,\"instance\":\"a/\\\"q\\\"\\\\tab\\tline\\n\\u0001\\u007f\",",
            "\"leakage_w\":1.0,\"internal_w\":0.0,\"switching_w\":0.0,\"total_w\":1.0}]}"
        )
    );
}

#[test]
fn a_non_finite_value_written_after_construction_renders_as_null() {
    let mut summary = summarize(&[entry("u1", watts(1.0, 0.0, 0.0))], 1);
    summary.design.total_w = f64::NAN;
    assert!(summary
        .to_string()
        .contains("\"switching_w\":0.0,\"total_w\":null},\"hierarchy\""));
}

#[test]
fn an_empty_report_summarizes_to_empty_lists() {
    let summary = summarize(&[], 3);
    assert_eq!((summary.total_count, summary.truncated), (0, false));
    assert!(summary.hierarchy.is_empty() && summary.top.is_empty());
    assert_eq!(
        summary.to_string(),
        concat!(
            "{\"schema\":\"power-ir/power-report/1\",\"total_count\":0,\"top_k\":3,",
            "\"truncated\":false,\"design\":{\"leakage_w\":0.0,\"internal_w\":0.0,",
            "\"switching_w\":0.0,\"total_w\":0.0},\"hierarchy\":[],\"top\":[]}"
        )
    );
}

#[test]
fn summary_rejects_duplicate_names_and_non_finite_power() {
    let duplicated = report_of(&[
        entry("u1", watts(1.0, 0.0, 0.0)),
        entry("u1", watts(2.0, 0.0, 0.0)),
    ]);
    assert_eq!(
        Summary::new(&duplicated, 1),
        Err(SummaryError::DuplicateInstance {
            instance: "u1".into()
        })
    );
    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let invalid = report_of(&[entry("u1", watts(0.0, bad, 0.0))]);
        assert_eq!(
            Summary::new(&invalid, 1),
            Err(SummaryError::NonFiniteInstancePower {
                instance: "u1".into()
            })
        );
    }
    let overflowing = report_of(&[
        entry("u1", watts(f64::MAX, 0.0, 0.0)),
        entry("u2", watts(f64::MAX, 0.0, 0.0)),
    ]);
    assert_eq!(
        Summary::new(&overflowing, 1),
        Err(SummaryError::NonFiniteTotal {
            instance: "u2".into()
        })
    );
}

/// The unit declarations and the `sl` template of every library fixture.
const UNITS: &str = concat!(
    "time_unit : \"10ps\" ; voltage_unit : \"1V\" ; capacitive_load_unit (1, pF) ;",
    " leakage_power_unit : \"1nW\" ;\n",
);

/// `buf`: leaks 2 nW and reads `A` through 1 pF. It has no internal-power
/// tables, so its power is leakage plus the switching of its driven net.
const BUF: &str = r#"
cell (buf) {
  cell_leakage_power : 2.0 ;
  pin (A) { capacitance : 1.0 ; }
  pin (Z) { capacitance : 0.0 ; }
}
"#;

fn net(name: &str, wire_pf: f64, toggles_per_s: f64) -> Net {
    Net {
        name: name.into(),
        wire_capacitance_f: wire_pf * PF,
        slew_s: 100.0 * PS,
        activity: Some(Activity::Aggregate {
            toggles_per_s,
            static_probability: 0.5,
        }),
    }
}

fn instance(name: &str, pins: Vec<Connection>) -> Instance {
    Instance {
        name: name.into(),
        cell: "buf".into(),
        pins,
    }
}

fn connection(pin: &str, net: &str, role: PinRole) -> Connection {
    Connection {
        pin: pin.into(),
        net: net.into(),
        role,
    }
}

/// Three `buf` at 1 V: `core/alu/u0` drives `n1`, a 3 pF load toggling
/// 10 million times per second, so it switches `1.5e-5 W`; `core/u1` reads
/// `n1` and drives the quiet `n2`; `io/u2` reads `n2` and drives nothing.
/// Each leaks 2 nW.
fn netlist() -> Netlist {
    Netlist {
        supply_v: 1.0,
        default_activity: Activity::vectorless(0.0),
        nets: vec![
            net("in", 0.0, 1.0e6),
            net("n1", 2.0, 1.0e7),
            net("n2", 1.0, 0.0),
        ],
        instances: vec![
            instance(
                "core/alu/u0",
                vec![
                    connection("A", "in", PinRole::Receiver),
                    connection("Z", "n1", PinRole::Driver),
                ],
            ),
            instance(
                "core/u1",
                vec![
                    connection("A", "n1", PinRole::Receiver),
                    connection("Z", "n2", PinRole::Driver),
                ],
            ),
            instance("io/u2", vec![connection("A", "n2", PinRole::Receiver)]),
        ],
    }
}

#[test]
fn a_report_from_analyze_summarizes_and_feeds_the_pdn() {
    let library = Library::parse(&format!("library (syn) {{\n{UNITS}{BUF}}}")).unwrap();
    let report = analyze(&library, &netlist(), Boundary::Clamp).unwrap();
    let summary = Summary::new(&report, 2).unwrap();

    assert_eq!((summary.total_count, summary.truncated), (3, true));
    assert_eq!(paths(&summary), ["core", "core/alu", "io"]);
    // `core/u1` and `io/u2` tie at their 2 nW of leakage and are ordered
    // by name across the cutoff.
    assert_eq!(names(&summary.top), ["core/alu/u0", "core/u1"]);
    assert_total_close(summary.design, total(6e-9, 0.0, 1.5e-5, 6e-9 + 1.5e-5));
    assert_eq!(summary.hierarchy[0].instance_count, 2);
    assert_total_close(
        summary.hierarchy[0].total,
        total(4e-9, 0.0, 1.5e-5, 4e-9 + 1.5e-5),
    );
    assert_eq!(
        summary.hierarchy[1].total.total_w,
        report.instance("core/alu/u0").unwrap().power.total_w()
    );
    assert_total_close(summary.hierarchy[2].total, total(2e-9, 0.0, 0.0, 2e-9));
    assert!(summary.to_string().starts_with(
        "{\"schema\":\"power-ir/power-report/1\",\"total_count\":3,\"top_k\":2,\"truncated\":true,\"design\":"
    ));

    // The taps come from every instance, so together they draw the design
    // total whatever the ranking kept.
    let mut pdn = Model::new();
    let pad = pdn.add_node("pad");
    let core = pdn.add_node("core");
    let io = pdn.add_node("io");
    pdn.add_segment(pad, core, 1.0);
    pdn.add_segment(pad, io, 1.0);
    pdn.add_ideal_pad(pad, 1.0);
    let taps = current_taps(
        &report,
        &pdn,
        1.0,
        &[
            mapping("core/alu/u0", core),
            mapping("core/u1", core),
            mapping("io/u2", io),
        ],
    )
    .unwrap();
    assert_eq!(
        taps.iter().map(|tap| tap.node).collect::<Vec<_>>(),
        [core, io]
    );
    assert_eq!(
        taps[1].current,
        report.instance("io/u2").unwrap().power.total_w()
    );
    assert_close(
        taps.iter().map(|tap| tap.current).sum(),
        summary.design.total_w,
    );
    for tap in &taps {
        pdn.add_current_sink(tap.node, tap.current);
    }
    let solution = pdn.solve(&SolveOptions::default()).unwrap();
    assert_near(
        solution.voltage(core).unwrap(),
        1.0 - (4e-9 + 1.5e-5),
        1e-12,
    );
}

/// A 1 V ideal pad on `pad` behind a 2 Ω segment to `load`.
fn two_node_pdn() -> (Model, NodeId, NodeId) {
    let mut pdn = Model::new();
    let pad = pdn.add_node("pad");
    let load = pdn.add_node("load");
    pdn.add_segment(pad, load, 2.0);
    pdn.add_ideal_pad(pad, 1.0);
    (pdn, pad, load)
}

fn mapping(instance: &str, node: NodeId) -> TapMapping {
    TapMapping {
        instance: instance.into(),
        node,
    }
}

#[test]
fn instances_sharing_a_node_share_one_tap_and_drop_sixty_millivolts() {
    let (mut pdn, pad, load) = two_node_pdn();
    // 10 mW, and 20 mW split over the three components.
    let report = report_of(&[
        entry("u1", watts(0.0, 0.0, 0.010)),
        entry("u2", watts(0.005, 0.005, 0.010)),
    ]);
    let mappings = [mapping("u1", load), mapping("u2", load)];

    let taps = current_taps(&report, &pdn, 1.0, &mappings).unwrap();
    assert_eq!(taps.len(), 1);
    assert_eq!((taps[0].node, taps[0].current >= 0.0), (load, true));
    assert_near(taps[0].current, 0.030, 1e-15);

    for tap in &taps {
        pdn.add_current_sink(tap.node, tap.current);
    }
    let solution = pdn.solve(&SolveOptions::default()).unwrap();
    assert_near(solution.voltage(pad).unwrap(), 1.0, 1e-12);
    assert_near(solution.voltage(load).unwrap(), 0.94, 1e-9);
    assert_near(
        solution.voltage(pad).unwrap() - solution.voltage(load).unwrap(),
        0.060,
        1e-9,
    );
}

#[test]
fn taps_preserve_the_total_current_and_ignore_the_ranking_cap() {
    let mut pdn = Model::new();
    let pad = pdn.add_node("pad");
    let a = pdn.add_node("a");
    let b = pdn.add_node("b");
    pdn.add_segment(pad, a, 1.0);
    pdn.add_segment(pad, b, 1.0);
    pdn.add_ideal_pad(pad, 1.0);
    let report = report_of(&[
        entry("u1", watts(0.0, 0.0, 0.010)),
        entry("u2", watts(0.0, 0.0, 0.020)),
        entry("u3", watts(0.005, 0.0, 0.0)),
    ]);
    let mappings = [mapping("u1", a), mapping("u2", a), mapping("u3", b)];
    let taps = current_taps(&report, &pdn, 1.0, &mappings).unwrap();

    // One tap per node that draws, in node order.
    assert_eq!(taps.iter().map(|tap| tap.node).collect::<Vec<_>>(), [a, b]);
    assert_near(taps[0].current, 0.030, 1e-15);
    assert_eq!(taps[1].current, 0.005);
    for top_k in [0, 1, 2, 3, 10] {
        let summary = Summary::new(&report, top_k).unwrap();
        assert_eq!(summary.top.len(), top_k.min(3));
        assert_eq!(current_taps(&report, &pdn, 1.0, &mappings).unwrap(), taps);
    }
    let reversed = [mapping("u3", b), mapping("u2", a), mapping("u1", a)];
    assert_eq!(current_taps(&report, &pdn, 1.0, &reversed).unwrap(), taps);
    let shuffled = report_of(&[
        entry("u3", watts(0.005, 0.0, 0.0)),
        entry("u2", watts(0.0, 0.0, 0.020)),
        entry("u1", watts(0.0, 0.0, 0.010)),
    ]);
    assert_eq!(current_taps(&shuffled, &pdn, 1.0, &mappings).unwrap(), taps);

    let drawn: f64 = taps.iter().map(|tap| tap.current).sum();
    assert_close(drawn, Summary::new(&report, 1).unwrap().design.total_w);
    assert_near(drawn, 0.035, 1e-15);
}

#[test]
fn taps_reject_a_missing_mapping_a_foreign_node_and_a_bad_supply_voltage() {
    let (pdn, _, load) = two_node_pdn();
    let report = report_of(&[
        entry("u1", watts(0.0, 0.0, 0.010)),
        entry("u2", watts(0.0, 0.0, 0.020)),
    ]);
    let mappings = [mapping("u1", load), mapping("u2", load)];

    assert_eq!(
        current_taps(&report, &pdn, 1.0, &[mapping("u1", load)]),
        Err(TapError::MissingMapping {
            instance: "u2".into()
        })
    );
    assert_eq!(
        current_taps(&report, &pdn, 1.0, &[]),
        Err(TapError::MissingMapping {
            instance: "u1".into()
        })
    );

    // Another model mints `load` at the same index; the identifier is
    // still not this model's.
    let (other, _, other_load) = two_node_pdn();
    assert_eq!(other_load.index(), load.index());
    assert_ne!(other_load, load);
    assert_eq!(
        current_taps(
            &report,
            &pdn,
            1.0,
            &[mapping("u1", load), mapping("u2", other_load)]
        ),
        Err(TapError::UnknownNode {
            instance: "u2".into(),
            node: other_load
        })
    );
    assert_eq!(
        current_taps(&report, &other, 1.0, &mappings),
        Err(TapError::UnknownNode {
            instance: "u1".into(),
            node: load
        })
    );
    // A clone keeps the identifiers of the model it was cloned from.
    assert!(current_taps(&report, &pdn.clone(), 1.0, &mappings).is_ok());

    for supply_v in [0.0, -1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert_error(
            current_taps(&report, &pdn, supply_v, &mappings),
            Err(TapError::InvalidSupplyVoltage { supply_v }),
        );
    }
    // The supply voltage is checked before the mapping.
    assert_eq!(
        current_taps(&report, &pdn, 0.0, &[]),
        Err(TapError::InvalidSupplyVoltage { supply_v: 0.0 })
    );
    assert_eq!(
        current_taps(
            &report,
            &pdn,
            1.0,
            &[
                mapping("u1", load),
                mapping("u1", load),
                mapping("u2", load)
            ]
        ),
        Err(TapError::DuplicateMapping {
            instance: "u1".into()
        })
    );
}

#[test]
fn a_non_finite_current_is_a_conversion_error() {
    let (pdn, _, load) = two_node_pdn();
    let mappings = [mapping("u1", load)];

    let huge = report_of(&[entry("u1", watts(f64::MAX, 0.0, 0.0))]);
    assert_eq!(
        current_taps(&huge, &pdn, 1e-300, &mappings),
        Err(TapError::NonFiniteCurrent {
            instance: "u1".into(),
            current: f64::INFINITY
        })
    );
    for bad in [f64::NAN, f64::INFINITY] {
        let invalid = report_of(&[entry("u1", watts(bad, 0.0, 0.0))]);
        assert_error(
            current_taps(&invalid, &pdn, 1.0, &mappings),
            Err(TapError::NonFiniteCurrent {
                instance: "u1".into(),
                current: bad,
            }),
        );
    }

    // Each current is finite; their sum at the shared node is not.
    let three_quarters = f64::MAX * 0.75;
    let overflowing = report_of(&[
        entry("u1", watts(three_quarters, 0.0, 0.0)),
        entry("u2", watts(three_quarters, 0.0, 0.0)),
    ]);
    assert_eq!(
        current_taps(
            &overflowing,
            &pdn,
            1.0,
            &[mapping("u1", load), mapping("u2", load)]
        ),
        Err(TapError::NonFiniteNodeCurrent {
            node: load,
            current: f64::INFINITY
        })
    );
}

#[test]
fn an_empty_report_has_no_taps_and_an_unused_mapping_is_ignored() {
    let (pdn, _, load) = two_node_pdn();
    assert_eq!(current_taps(&report_of(&[]), &pdn, 1.0, &[]), Ok(vec![]));
    assert_eq!(
        current_taps(&report_of(&[]), &pdn, 1.0, &[mapping("u9", load)]),
        Ok(vec![])
    );
    // A negative power injects, as a negative tap current.
    let negative = report_of(&[entry("u1", watts(-0.5, 0.0, 0.0))]);
    assert_eq!(
        current_taps(
            &negative,
            &pdn,
            1.0,
            &[mapping("u1", load), mapping("u9", load)]
        ),
        Ok(vec![CurrentTap {
            node: load,
            current: -0.5
        }])
    );
}
