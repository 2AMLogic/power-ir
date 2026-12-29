use std::collections::BTreeMap;

use power_ir::power::{Activity, Net, Netlist, MAX_DIAGNOSTICS};
use power_ir::wavequery::{annotate, Error, Options, Scope, UnknownDwell};
use serde_json::{json, Value};

const VCD: &str = include_str!("fixtures/wavequery/activity.json");
const LIMITED: &str = include_str!("fixtures/wavequery/limited.json");
const FST: &str = include_str!("fixtures/wavequery/inputs.json");
const SCOPES: &str = include_str!("fixtures/wavequery/scopes.json");
const PRIOR: Activity = Activity::Aggregate {
    toggles_per_s: 25.0,
    static_probability: 0.25,
};

fn net(name: &str) -> Net {
    Net {
        name: name.into(),
        wire_capacitance_f: 0.0,
        slew_s: 0.0,
        activity: Some(PRIOR),
    }
}

fn design(names: &[&str]) -> Netlist {
    Netlist {
        supply_v: 1.0,
        default_activity: Activity::vectorless(1e6),
        instances: vec![],
        nets: names.iter().map(|name| net(name)).collect(),
    }
}

fn edges(rise_per_s: f64, fall_per_s: f64, static_probability: f64) -> Activity {
    Activity::Edges {
        rise_per_s,
        fall_per_s,
        static_probability,
    }
}

#[test]
fn vcd_matches_ranges_scope_and_literal_names_and_preserves_glitches() {
    const ESCAPED: &str = r"\flag.with/slash";
    for pulse in ["u/pulse", "u.pulse"] {
        let mut design = design(&[pulse, ESCAPED, "tap[8]", "plain[0]", "floating", "extra"]);
        for i in 0..4 {
            design.nets.push(net(&format!("up[{i}]")));
            design.nets.push(net(&format!("down[{}]", 4 + i)));
        }
        let options = Options {
            scope: Some(Scope::UnambiguousPath("tb.dut")),
            signal_map: BTreeMap::from([(r"tb.dut.\flag.with/slash", [ESCAPED].as_slice())]),
            ..Default::default()
        };
        let report = annotate(VCD, &mut design, &options).unwrap();
        let activity: BTreeMap<_, _> = design
            .nets
            .iter()
            .map(|net| (net.name.clone(), net.activity.unwrap()))
            .collect();

        // Three rises and two falls in 10 ns, including both window endpoints
        // and the zero-width low pulse at tick 3.
        assert_eq!(activity[pulse], edges(3e8, 2e8, 0.7));
        assert_eq!(activity[ESCAPED], edges(0.0, 0.0, 1.0));
        assert_eq!(activity["plain[0]"], edges(0.0, 0.0, 1.0));
        for (bit, duty) in [1.0, 0.8, 0.5, 0.3].into_iter().enumerate() {
            assert_eq!(
                activity[&format!("down[{}]", 4 + bit)],
                edges(1e8, 0.0, duty)
            );
            assert_eq!(activity[&format!("up[{}]", 3 - bit)], edges(1e8, 0.0, duty));
        }
        assert_eq!(activity["tap[8]"], edges(0.0, 0.0, 5.0 / 7.0));
        assert_eq!(activity["floating"], edges(1e8, 0.0, 0.5));
        assert_eq!(activity["extra"], PRIOR);
        assert!(!report.truncated);
        assert_eq!(report.annotated, 13);
        assert_eq!(report.unannotated.items, ["extra"]);
        // Only plain[1] is missing, so the signal is listed once.
        assert_eq!(report.unmatched.items, ["tb.dut.plain"]);
        assert_eq!(
            report.unknown_dwell.items,
            [
                UnknownDwell {
                    signal: "tb.dut.floating".into(),
                    bit: 0,
                    x_ticks: 3,
                    z_ticks: 7
                },
                UnknownDwell {
                    signal: "tb.dut.tap[8]".into(),
                    bit: 0,
                    x_ticks: 1,
                    z_ticks: 2
                },
            ]
        );
    }
}

#[test]
fn truncated_summary_requires_opt_in_and_scope_ends_at_a_boundary() {
    let mut design = design(&["pulse", "u/pulse", "floating", "t/u/pulse"]);
    let original = design.clone();
    let mut options = Options {
        scope: Some(Scope::UnambiguousPath("tb.dut.u")),
        ..Default::default()
    };
    assert!(matches!(
        annotate(LIMITED, &mut design, &options),
        Err(Error::Truncated)
    ));
    assert_eq!(design, original);
    options.allow_truncated = true;
    options.scope = Some(Scope::UnambiguousPath("tb.du"));
    let outside = annotate(LIMITED, &mut design, &options).unwrap();
    assert_eq!(outside.annotated, 0);
    assert_eq!(outside.unmatched.items, ["tb.dut.u.pulse"]);
    assert_eq!(design, original);
    options.scope = Some(Scope::UnambiguousPath("tb.dut"));
    let report = annotate(LIMITED, &mut design, &options).unwrap();
    assert!(report.truncated);
    assert_eq!(report.annotated, 1);
    assert_eq!(report.unannotated.items, ["floating", "pulse", "t/u/pulse"]);
    assert_eq!(design.nets[1].activity, Some(edges(3e8, 2e8, 0.7)));
}

#[test]
fn partial_netlist_annotates_pulse_and_reports_unrelated_escaped_signal() {
    let mut design = design(&["u/pulse"]);
    let options = Options {
        scope: Some(Scope::UnambiguousPath("tb.dut")),
        ..Default::default()
    };
    let report = annotate(VCD, &mut design, &options).unwrap();
    assert_eq!(design.nets[0].activity, Some(edges(3e8, 2e8, 0.7)));
    assert_eq!(report.annotated, 1);
    assert_eq!(report.unmatched.total, 6);
    assert_eq!(
        report.unmatched.items,
        [
            r"tb.dut.\flag.with/slash",
            "tb.dut.down[7:4]",
            "tb.dut.floating",
            "tb.dut.plain",
            "tb.dut.tap[8]",
            "tb.dut.up[0:3]",
        ]
    );
    assert_eq!(report.unknown_dwell.total, 2);
}

#[test]
fn escaped_vector_requires_a_mapping_only_for_plausible_bits() {
    let mut capture: Value = serde_json::from_str(VCD).unwrap();
    capture["signals"][3]["name"] = json!(r"tb.dut.\blk.name.\data/bus[7:4]");
    let options = Options {
        scope: Some(Scope::UnambiguousPath("tb.dut")),
        ..Default::default()
    };
    // The suffix can be a declaration range or part of the escaped name.
    for target in [
        r"\blk.name /\data/bus [4]",
        r"\blk.name /\data/bus[7:4] [0]",
    ] {
        let mut design = design(&["u/pulse", target]);
        let original = design.clone();
        assert!(matches!(
            annotate(&capture.to_string(), &mut design, &options),
            Err(Error::AmbiguousName(_))
        ));
        assert_eq!(design, original);
    }
    let mut design = design(&["u/pulse", r"\blk.name /\data/bus [3]"]);
    let report = annotate(&capture.to_string(), &mut design, &options).unwrap();
    assert_eq!(report.annotated, 1);
    assert_eq!(report.unmatched.total, 6);
    assert_eq!(design.nets[1].activity, Some(PRIOR));
}

#[test]
fn duplicate_display_paths_outside_scope_do_not_compete_for_a_target() {
    let mut design = design(&["flag"]);
    let options = Options {
        scope: Some(Scope::UnambiguousPath("top.observer")),
        ..Default::default()
    };
    let report = annotate(SCOPES, &mut design, &options).unwrap();
    assert_eq!(report.annotated, 1);
    assert_eq!(design.nets[0].activity, Some(edges(0.0, 0.0, 0.0)));
    assert_eq!(report.unmatched.total, 2);
    assert_eq!(report.unmatched.items, ["top.dut.shadow.flag"; 2]);
}

#[test]
fn declaration_indices_keep_a_dotted_sibling_out_of_the_dut() {
    let mut design = design(&["shadow/flag"]);
    let options = Options {
        scope: Some(Scope::Declarations {
            path: "top.dut",
            indices: [0].into(),
        }),
        ..Default::default()
    };
    let mut capture: Value = serde_json::from_str(SCOPES).unwrap();
    // Move the selected declaration away from array position zero.
    capture["signals"].as_array_mut().unwrap().reverse();
    let report = annotate(&capture.to_string(), &mut design, &options).unwrap();
    assert_eq!(report.annotated, 1);
    assert_eq!(design.nets[0].activity, Some(edges(0.0, 0.0, 0.0)));
    assert_eq!(
        report.unmatched.items,
        ["top.dut.shadow.flag", "top.observer.flag"]
    );

    design.nets[0].activity = Some(PRIOR);
    // As in a partial dump, only the escaped sibling's flag was measured.
    capture["signals"]
        .as_array_mut()
        .unwrap()
        .retain(|s| s["index"] == 1);
    let report = annotate(&capture.to_string(), &mut design, &options).unwrap();
    assert_eq!(report.annotated, 0);
    assert_eq!(report.unmatched.items, ["top.dut.shadow.flag"]);
    assert_eq!(design.nets[0].activity, Some(PRIOR));
    // The excluded declaration still has to cover the measurement window.
    capture["signals"][0]["bits"][0]["dwell_ticks"]["1"] = json!(0);
    assert!(matches!(
        annotate(&capture.to_string(), &mut design, &options),
        Err(Error::InvalidDwell { .. })
    ));
    assert_eq!(design.nets[0].activity, Some(PRIOR));
}

#[test]
fn invalid_measurements_return_typed_errors_without_applying_a_prefix() {
    let mut design = design(&["top/in_a", "top/in_b", "top/in_c"]);
    let original = design.clone();
    let options = Options::default();
    assert!(matches!(
        annotate("{", &mut design, &options),
        Err(Error::Json(_))
    ));
    let fst: Value = serde_json::from_str(FST).unwrap();
    macro_rules! reject {
        ($path:expr, $value:expr, $pattern:pat) => {{
            let mut bad = fst.clone();
            *bad.pointer_mut($path).unwrap() = json!($value);
            let error = annotate(&bad.to_string(), &mut design, &options).unwrap_err();
            assert!(matches!(error, $pattern), "{}: {error}", $path);
            assert_eq!(design, original);
        }};
    }
    reject!("/format", "raw", Error::UnsupportedFormat(_));
    reject!("/timescale", Value::Null, Error::InvalidTimescale);
    reject!("/timescale/unit", "as", Error::InvalidTimescale);
    reject!("/timescale/magnitude", 2, Error::InvalidTimescale);
    reject!("/start", 400, Error::InvalidWindow);
    reject!("/start", 401, Error::InvalidWindow);
    reject!("/seconds", 4e-8, Error::InconsistentSeconds);
    reject!("/seconds", Value::Null, Error::InconsistentSeconds);
    reject!("/signals/2/width", 0, Error::InvalidWidth(_));
    reject!("/signals/2/width", 2, Error::InvalidWidth(_));
    reject!("/signals/2/name", "top.data[7:4]", Error::InvalidWidth(_));
    reject!("/signals/2/bits/0/bit", 1, Error::InvalidBit { .. });
    reject!(
        "/signals/2/bits/0/dwell_ticks/1",
        u64::MAX,
        Error::InvalidDwell { .. }
    );
    reject!(
        "/signals/2/bits/0/dwell_ticks/0",
        219,
        Error::InvalidDwell { .. }
    );

    let mut missing = fst;
    missing.as_object_mut().unwrap().remove("timescale");
    assert!(matches!(
        annotate(&missing.to_string(), &mut design, &options),
        Err(Error::InvalidTimescale)
    ));
    let mut vcd: Value = serde_json::from_str(VCD).unwrap();
    vcd["signals"][3]["bits"][1]["bit"] = json!(0);
    let outside = Options {
        scope: Some(Scope::UnambiguousPath("unused")),
        ..Default::default()
    };
    assert!(matches!(
        annotate(&vcd.to_string(), &mut design, &outside),
        Err(Error::InvalidBit { .. })
    ));
    assert_eq!(design, original);
}

#[test]
fn duration_uses_integer_tick_difference_and_counts_over_seconds() {
    let mut fst: Value = serde_json::from_str(FST).unwrap();
    fst["start"] = json!(u64::MAX - 400);
    fst["end"] = json!(u64::MAX);
    fst["timescale"] = json!({"magnitude": 10, "unit": "ps"});
    fst["seconds"] = json!(4e-9);
    // Keep the redundant per-second fields at their original values.
    let mut design = design(&["top/in_b"]);
    annotate(&fst.to_string(), &mut design, &Options::default()).unwrap();
    assert_eq!(
        design.nets[0].activity,
        Some(edges(7.0 / 4e-9, 7.0 / 4e-9, 0.8))
    );
}

#[test]
fn ambiguous_names_and_duplicate_targets_are_atomic() {
    let mut aliases = design(&["top/in_a", "top/in_b", "top.in_b"]);
    let original = aliases.clone();
    assert!(matches!(
        annotate(FST, &mut aliases, &Options::default()),
        Err(Error::AmbiguousName(_))
    ));
    assert_eq!(aliases, original);
    let options = Options {
        signal_map: BTreeMap::from([("top.in_b", ["top.in_b"].as_slice())]),
        ..Default::default()
    };
    assert_eq!(annotate(FST, &mut aliases, &options).unwrap().annotated, 2);
    assert_eq!(aliases.nets[1].activity, Some(PRIOR));

    let mut nets = design(&["top/in_a", "top/in_b"]);
    let original = nets.clone();
    let mut options = Options::default();
    options.signal_map.insert("top.in_b", &["top/in_a"]);
    assert!(matches!(
        annotate(FST, &mut nets, &options),
        Err(Error::DuplicateTarget(_))
    ));
    assert_eq!(nets, original);
    options.signal_map.insert("top.in_b", &["missing"]);
    assert!(matches!(
        annotate(FST, &mut nets, &options),
        Err(Error::InvalidMapping(_))
    ));
    assert_eq!(nets, original);

    let mut duplicate: Value = serde_json::from_str(FST).unwrap();
    duplicate["signals"][1]["name"] = json!("top.in_a");
    assert!(matches!(
        annotate(&duplicate.to_string(), &mut nets, &Options::default()),
        Err(Error::AmbiguousName(_))
    ));
    assert_eq!(nets, original);
    let mut overlapping: Value = serde_json::from_str(VCD).unwrap();
    // A scalar declaration and the vector both select down[4].
    overlapping["signals"][0]["name"] = json!("tb.dut.down[4]");
    overlapping["signals"].as_array_mut().unwrap().remove(1);
    let mut bus = design(&["tb/dut/down[4]"]);
    let original = bus.clone();
    assert!(matches!(
        annotate(&overlapping.to_string(), &mut bus, &Options::default()),
        Err(Error::DuplicateTarget(_))
    ));
    assert_eq!(bus, original);

    let mut escaped = design(&["tb.dut.u.pulse", r"tb/dut/\flag.with/slash"]);
    let original = escaped.clone();
    assert!(matches!(
        annotate(VCD, &mut escaped, &Options::default()),
        Err(Error::AmbiguousName(_))
    ));
    assert_eq!(escaped, original);
}

#[test]
fn previews_are_capped_in_name_order_under_reordered_inputs() {
    let mut json: Value = serde_json::from_str(VCD).unwrap();
    let bit = json["signals"][6]["bits"][0].clone();
    let count = MAX_DIAGNOSTICS + 7;
    let mut design = design(&[]);
    let mut signals = vec![];
    for i in (0..count).rev() {
        let name = format!("bus{i:03}");
        design.nets.push(net(&format!("{name}[0]")));
        design.nets.push(net(&format!("missing{i:03}")));
        let mut next = bit.clone();
        next["bit"] = json!(1);
        signals.push(json!({"index": i, "name": name, "width": 2, "bits": [bit, next]}));
    }
    json["signals"] = signals.into();
    let mut other = design.clone();
    let report = annotate(&json.to_string(), &mut design, &Options::default()).unwrap();
    assert_eq!(report.annotated, count);
    assert_eq!(report.unmatched.total, count);
    assert_eq!(report.unannotated.total, count);
    assert_eq!(report.unknown_dwell.total, 2 * count);
    assert_eq!(report.unmatched.items.len(), MAX_DIAGNOSTICS);
    assert_eq!(report.unannotated.items.len(), MAX_DIAGNOSTICS);
    assert_eq!(report.unknown_dwell.items.len(), MAX_DIAGNOSTICS);
    for i in 0..MAX_DIAGNOSTICS {
        assert_eq!(report.unmatched.items[i], format!("bus{i:03}"));
        assert_eq!(report.unannotated.items[i], format!("missing{i:03}"));
        assert_eq!(
            report.unknown_dwell.items[i].signal,
            format!("bus{:03}", i / 2)
        );
        assert_eq!(report.unknown_dwell.items[i].bit, i % 2);
    }
    let signals = json["signals"].as_array_mut().unwrap();
    signals.reverse();
    for signal in signals {
        signal["bits"].as_array_mut().unwrap().reverse();
    }
    other.nets.reverse();
    assert_eq!(
        report,
        annotate(&json.to_string(), &mut other, &Options::default()).unwrap()
    );
    other.nets.reverse();
    assert_eq!(other, design);
}
