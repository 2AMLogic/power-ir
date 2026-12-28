//! Analytical checks and end-to-end tests for `power-ir check`.

use std::io::Write;
use std::process::{Child, Command, Output, Stdio};
use std::time::{Duration, Instant};

use power_ir::em::{Basis, BranchSpec, Check, Geometry, Statistic, Status};
use power_ir::pdn::{Model, SolveOptions};
use serde_json::{json, Value};

fn input() -> Value {
    json!({
        "nodes": ["source", "load"],
        "pads": [{"node": 0, "volts": 1.0}],
        "taps": [{"node": 1, "current_a": 0.25}],
        "branches": [{
            "from": 0, "to": 1, "resistance_ohm": 1.0,
            "em": {"layer": "M1", "geometry": {"cross_um": 2.0}}
        }],
        "check": {
            "supply_volts": 1.25, "operating_k": 300.0, "max_violations": 2,
            "layers": {
                "M1": {"basis": "ma_per_um", "dc": 125.0,
                       "reference_k": 300.0, "activation_ev": 0.6, "exponent": 2.0}
            }
        }
    })
}

fn start(input: &str) -> Child {
    let mut child = Command::new(env!("CARGO_BIN_EXE_power-ir"))
        .arg("check")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    child
        .stdin
        .take()
        .unwrap()
        .write_all(input.as_bytes())
        .unwrap();
    child
}

fn run(input: &str) -> Output {
    start(input).wait_with_output().unwrap()
}

fn report(input: &Value, code: i32) -> Value {
    read_report(run(&input.to_string()), code)
}

fn read_report(output: Output, code: i32) -> Value {
    assert_eq!(output.status.code(), Some(code), "{output:?}");
    assert!(output.stderr.is_empty());
    serde_json::from_slice(&output.stdout).unwrap()
}

#[test]
fn cli_reports_ir_but_only_em_controls_status() {
    let mut model = Model::new();
    let a = model.add_node("source");
    let b = model.add_node("load");
    model
        .add_ideal_pad(a, 1.0)
        .add_segment(a, b, 1.0)
        .add_current_sink(b, 0.25);
    let dc = model.solve(&SolveOptions::default()).unwrap();
    let ir = model.ir_drop_report(&dc, 1.25, 0).unwrap();
    let mut data = input();
    let pass = report(&data, 0);
    assert_eq!(pass["worst_drop"], json!(ir.worst_drop));
    assert_eq!(pass["worst_drop"]["drop_mv"], 500.0);
    assert_eq!(pass["status"], "pass");
    assert_eq!(pass["worst_em_ratio"], 1.0);
    assert_eq!(pass["total_violations"], 0);
    assert_eq!(pass["hotspots"], json!([]));

    data["check"]["layers"]["M1"]["dc"] = json!(62.5);
    let fail = report(&data, 1);
    assert_eq!(fail["status"], "fail");
    assert_eq!(fail["worst_em_ratio"], 2.0);
    assert_eq!(fail["total_violations"], 1);
    assert_eq!(
        fail["hotspots"],
        json!([{
            "branch_index": 0, "kind": "metal", "layer": "M1", "statistic": "dc",
            "current_a": 0.25, "current_limit_a": 0.125, "margin_a": -0.125, "ratio": 2.0
        }])
    );
}

fn metal() -> (Model, Check, BranchSpec) {
    // Exact binary fractions on ideal pads avoid solve tolerances at the limit.
    let mut model = Model::new();
    let a = model.add_node("a");
    let b = model.add_node("b");
    model
        .add_ideal_pad(a, 1.0)
        .add_ideal_pad(b, 0.75)
        .add_segment(a, b, 1.0);
    let mut data = input();
    let check = serde_json::from_value(data["check"].take()).unwrap();
    let spec = serde_json::from_value(data["branches"][0]["em"].take()).unwrap();
    (model, check, spec)
}

#[test]
fn cross_section_direction_and_one_step_over_the_limit() {
    let (model, mut check, spec) = metal();
    let mut reversed = Model::new();
    let a = reversed.add_node("a");
    let b = reversed.add_node("b");
    reversed
        .add_ideal_pad(a, 1.0)
        .add_ideal_pad(b, 0.75)
        .add_segment(b, a, 1.0);
    let layer = check.layers.get_mut("M1").unwrap();
    layer.basis = Basis::Density { thickness_um: 0.25 };
    // 2 um * 0.25 um * 0.5 A/um^2 = 0.25 A.
    layer.dc = 0.5;
    let analyze = |model: &Model, check: &Check| {
        let dc = model.solve(&SolveOptions::default()).unwrap();
        check
            .analyze(model, &dc, std::slice::from_ref(&spec))
            .unwrap()
    };
    let exact = analyze(&model, &check);
    assert_eq!(exact.status, Status::Pass);
    assert_eq!(exact.worst_em_ratio, Some(1.0));
    check.layers.get_mut("M1").unwrap().dc = 0.5_f64.next_down();
    let over = analyze(&model, &check);
    assert_eq!(over.status, Status::Fail);
    assert_eq!(over.hotspots[0].ratio, 1.0_f64.next_up());
    assert_eq!(over, analyze(&reversed, &check));
}

#[test]
fn width_limits_hold_at_equality_and_one_step_above() {
    let mut data = input();
    data["taps"] = json!([]);
    data["check"]["max_violations"] = json!(3);
    for (rate, width, limit) in [
        (125.0, 0.1048, 0.0131_f64),
        (125.0, 0.1532, 0.01915),
        (3.125, 35.0, 0.109375),
        (3.125, 145.0, 0.453125),
    ] {
        for statistic in ["dc", "rms", "peak"] {
            data["check"]["layers"]["M1"][statistic] = json!(rate);
        }
        data["branches"][0]["em"]["geometry"]["cross_um"] = json!(width);
        for (current, code) in [(limit, 0), (limit.next_up(), 1)] {
            data["pads"] = json!([{"node":0, "volts":current}, {"node":1, "volts":0.0}]);
            data["branches"][0]["em"]["rms_a"] = json!(current);
            data["branches"][0]["em"]["peak_a"] = json!(current);
            let result = report(&data, code);
            assert_eq!(result["worst_em_ratio"], current / limit);
            assert_eq!(result["total_violations"], 3 * code);
            for hit in result["hotspots"].as_array().unwrap() {
                assert_eq!(hit["current_limit_a"], limit);
            }
        }
    }

    // The ampere limit is finite even when the intermediate mA value overflows.
    data["branches"][0]["em"]["geometry"]["cross_um"] = json!(1000.0);
    for statistic in ["dc", "rms", "peak"] {
        data["check"]["layers"]["M1"][statistic] = json!(f64::MAX);
    }
    assert_eq!(
        report(&data, 0)["worst_em_ratio"],
        0.453125_f64.next_up() / f64::MAX
    );
}

#[test]
fn equivalent_density_and_width_limits_agree_at_adjacent_currents() {
    let mut data = input();
    data["taps"] = json!([]);
    data["check"]["max_violations"] = json!(3);
    for (width, density, width_rate, limit) in [
        (0.1, 0.75, 562.5, 0.05625_f64),
        (0.177, 1.25, 937.5, 0.1659375),
    ] {
        data["branches"][0]["em"]["geometry"]["cross_um"] = json!(width);
        for (current, code) in [(limit, 0), (limit.next_up(), 1)] {
            data["pads"] = json!([{"node":0, "volts":current}, {"node":1, "volts":0}]);
            data["branches"][0]["em"]["rms_a"] = json!(current);
            data["branches"][0]["em"]["peak_a"] = json!(current);
            for (basis, rate) in [
                (json!({"a_per_um2":{"thickness_um":0.75}}), density),
                (json!("ma_per_um"), width_rate),
            ] {
                let rule = &mut data["check"]["layers"]["M1"];
                rule["basis"] = basis;
                for statistic in ["dc", "rms", "peak"] {
                    rule[statistic] = json!(rate);
                }
                let result = report(&data, code);
                assert_eq!(result["worst_em_ratio"], current / limit);
                assert_eq!(result["total_violations"], 3 * code);
                for hit in result["hotspots"].as_array().unwrap() {
                    assert_eq!(hit["current_limit_a"], limit);
                }
            }
        }
    }
}

#[test]
fn via_with_one_supply_path_carries_the_tap_current_at_the_limit() {
    let mut data = input();
    data["nodes"] = json!(["source", "wire_end", "load"]);
    data["branches"][0]["resistance_ohm"] = json!(2.0);
    data["branches"].as_array_mut().unwrap().push(json!({
        "from": 1, "to": 2, "resistance_ohm": 2.0,
        "em": {"layer": "V1", "geometry": {"n_cuts": 4}}
    }));
    data["check"]["layers"]["V1"] = json!({
        "basis": "a_per_cut", "dc": 0.03125,
        "reference_k": 300.0, "activation_ev": 0.6, "exponent": 2.0
    });
    let limit = 0.125_f64;
    for (current, code) in [(limit.next_down(), 0), (limit, 0), (limit.next_up(), 1)] {
        data["taps"] = json!([{"node": 2, "current_a": current}]);
        let result = report(&data, code);
        assert_eq!(result["worst_em_ratio"], current / limit);
        assert_eq!(result["total_violations"], code);
        if code == 1 {
            let via = &result["hotspots"][0];
            assert_eq!(via["branch_index"], 1);
            assert_eq!(via["current_a"], current);
            assert_eq!(via["margin_a"], limit - current);
        }
    }

    // The net stays finite even when adding the taps in their input order
    // would overflow. The via still sees the one-step overload.
    let taps = data["taps"].as_array_mut().unwrap();
    for current in [f64::MAX, f64::MAX, -f64::MAX, -f64::MAX] {
        taps.push(json!({"node": 2, "current_a": current}));
    }
    assert_eq!(
        report(&data, 1)["hotspots"][0]["current_a"],
        limit.next_up()
    );
}

#[test]
fn sole_feed_sums_taps_across_parallel_branches_and_respects_a_second_pad() {
    let mut data = input();
    data["nodes"] = json!(["source", "split", "load", "other_load"]);
    data["branches"] = json!([
        {"from": 1, "to": 0, "resistance_ohm": 2.0,
         "em": {"layer": "V1", "geometry": {"n_cuts": 4}}},
        {"from": 1, "to": 2, "resistance_ohm": 1.0,
         "em": {"layer": "M1", "geometry": {"cross_um": 2.0}}},
        {"from": 1, "to": 2, "resistance_ohm": 1.0,
         "em": {"layer": "M1", "geometry": {"cross_um": 2.0}}},
        {"from": 1, "to": 3, "resistance_ohm": 1.0,
         "em": {"layer": "M1", "geometry": {"cross_um": 2.0}}}
    ]);
    data["check"]["layers"]["V1"] = json!({
        "basis": "a_per_cut", "dc": 0.03125,
        "reference_k": 300.0, "activation_ev": 0.6, "exponent": 2.0
    });
    // Each wire carries half the load, below this 93.75 mA limit.
    data["check"]["layers"]["M1"]["dc"] = json!(46.875);
    let limit = 0.125_f64;
    data["taps"] = json!([
        {"node": 2, "current_a": limit},
        {"node": 3, "current_a": limit.next_up() - limit}
    ]);
    let overloaded = report(&data, 1);
    assert_eq!(overloaded["total_violations"], 1);
    assert_eq!(overloaded["hotspots"][0]["branch_index"], 0);
    assert_eq!(overloaded["hotspots"][0]["current_a"], limit.next_up());

    data["pads"].as_array_mut().unwrap().push(json!({
        "node": 2, "volts": 1.0, "resistance_ohm": 2.0
    }));
    assert_eq!(report(&data, 0)["total_violations"], 0);
}

#[test]
fn parallel_and_diamond_paths_resolve_adjacent_loads() {
    let mut data = input();
    data["check"]["layers"] = json!({"V1":{
        "basis":"a_per_cut", "dc":0.03125,
        "reference_k":300.0, "activation_ev":0.6, "exponent":2.0
    }});
    // Two identical paths, first with a single resistor each and then
    // with an intermediate node on each arm. Reverse one arm as well.
    for (nodes, edges) in [
        (2, vec![(0, 1), (1, 0)]),
        (4, vec![(0, 2), (2, 1), (1, 3), (3, 0)]),
    ] {
        data["nodes"] = json!((0..nodes).map(|i| i.to_string()).collect::<Vec<_>>());
        data["branches"] = edges
            .iter()
            .map(|&(from, to)| {
                json!({
                    "from":from, "to":to, "resistance_ohm":1.0,
                    "em":{"layer":"V1", "geometry":{"n_cuts":4}}
                })
            })
            .collect();
        data["check"]["max_violations"] = json!(edges.len());
        for (load, code) in [
            (0.25_f64.next_down(), 0),
            (0.25, 0),
            (0.25_f64.next_up(), 1),
        ] {
            data["taps"][0]["current_a"] = json!(load);
            let result = report(&data, code);
            assert_eq!(result["worst_em_ratio"], load / 0.25);
            assert_eq!(result["total_violations"], edges.len() * code as usize);
            for hit in result["hotspots"].as_array().unwrap() {
                assert_eq!(hit["current_a"], load / 2.0);
                assert_eq!(hit["current_limit_a"], 0.125);
            }
        }
    }
}

fn via(from: usize, to: usize, ohms: f64, layer: &str) -> Value {
    json!({"from":from, "to":to, "resistance_ohm":ohms,
           "em":{"layer":layer, "geometry":{"n_cuts":1}}})
}

#[test]
fn capped_diamond_ranks_unique_and_tied_worst_branches() {
    let mut data = input();
    data["nodes"] = json!(["pad", "load", "left", "right"]);
    data["branches"] = json!([
        via(0, 2, 1.0, "V1"),
        via(2, 1, 1.0, "V1"),
        via(1, 3, 1.0, "V1"),
        via(3, 0, 1.0, "V1")
    ]);
    data["check"]["layers"] = json!({"V1":{
        "basis":"a_per_cut", "dc":0.0625,
        "reference_k":300, "activation_ev":0.6, "exponent":2
    }});
    // All four vias carry exactly 1/8 A. First break the tie by branch
    // index, then give branch 0 a tighter rule on a later-sorting layer.
    for (layer, limit) in [("V1", 0.0625_f64), ("V2", 0.0625_f64.next_down())] {
        data["branches"][0]["em"]["layer"] = json!(layer);
        let mut rule = data["check"]["layers"]["V1"].clone();
        rule["dc"] = json!(limit);
        data["check"]["layers"][layer] = rule;
        for cap in [1, 0] {
            data["check"]["max_violations"] = json!(cap);
            let result = report(&data, 1);
            assert_eq!(result["worst_em_ratio"], 0.125 / limit);
            assert_eq!(result["total_violations"], 4);
            assert_eq!(result["hotspots"].as_array().unwrap().len(), cap);
            if cap == 1 {
                assert_eq!(result["hotspots"][0]["branch_index"], 0);
                assert_eq!(result["hotspots"][0]["current_a"], 0.125);
            }
        }
    }
}

#[test]
fn a_passing_grid_reports_the_same_maximum_with_an_idle_branch_first() {
    let mut data = input();
    let side = 16;
    data["nodes"] = json!((0..side * side).map(|i| i.to_string()).collect::<Vec<_>>());
    let mut pads = Vec::new();
    let mut taps = Vec::new();
    let mut horizontal = Vec::new();
    let mut vertical = Vec::new();
    for row in 0..side {
        let left = row * side;
        pads.push(json!({"node":left, "volts":1.0}));
        taps.push(json!({"node":left + side - 1, "current_a":0.001}));
        for col in 1..side {
            let node = left + col;
            horizontal.push(via(node - 1, node, 0.1, "V1"));
            if row + 1 < side {
                vertical.push(via(node, node + side, 1.0, "V1"));
            }
        }
    }
    data["pads"] = json!(pads);
    data["taps"] = json!(taps);
    data["check"]["layers"] = json!({"V1":{
        "basis":"a_per_cut", "dc":0.01,
        "reference_k":300, "activation_ev":0.6, "exponent":2
    }});
    let first_idle = horizontal.len();
    horizontal.extend(vertical);
    data["branches"] = json!(horizontal);

    let grid_report = |data: &Value| {
        let mut child = start(&data.to_string());
        let deadline = Instant::now() + Duration::from_secs(10);
        while child.try_wait().unwrap().is_none() {
            if Instant::now() >= deadline {
                let _ = child.kill();
                let _ = child.wait();
                panic!("checking the passing grid exceeded 10 seconds");
            }
            std::thread::sleep(Duration::from_millis(10));
        }
        read_report(child.wait_with_output().unwrap(), 0)
    };

    // Each row carries the same load. Vertical branches connect nodes at
    // the same voltage and cannot determine the maximum.
    let result = grid_report(&data);
    assert_eq!(result["worst_em_ratio"], 0.1);
    assert_eq!(result["total_violations"], 0);
    data["branches"].as_array_mut().unwrap()[..=first_idle].rotate_right(1);
    assert_eq!(grid_report(&data), result);
}

#[test]
fn midpoint_via_sharing_a_pad_with_an_independent_feeder() {
    let mut data = input();
    data["nodes"] = json!((0..66).map(|i| i.to_string()).collect::<Vec<_>>());
    let mut branches = vec![via(0, 1, 3.0, "V1"), via(0, 1, 5.0, "V2")];
    let mut taps = vec![json!({"node":1, "current_a":0.1})];
    let mut previous = 0;
    for node in 2..66 {
        branches.push(via(previous, node, 1.0, "V1"));
        taps.push(json!({"node":node, "current_a":1.0 / 8192.0}));
        previous = node;
    }
    data["branches"] = json!(branches);
    data["taps"] = json!(taps);
    let rule = json!({"basis":"a_per_cut", "dc":1.0,
                      "reference_k":300, "activation_ev":0.6, "exponent":2});
    data["check"]["layers"] = json!({"V1":rule, "V2":rule});
    // Three eighths of the parsed load is exactly halfway between two
    // representable currents. The even one is just above 0.0375 A.
    let amps = 0.0375_f64.next_up();
    for (limit, code) in [(0.04, 0), (amps, 0), (0.0375, 1)] {
        data["check"]["layers"]["V2"]["dc"] = json!(limit);
        let result = report(&data, code);
        assert_eq!(result["worst_em_ratio"], amps / limit);
        assert_eq!(result["total_violations"], code);
        if code == 1 {
            assert_eq!(result["hotspots"][0]["branch_index"], 1);
            assert_eq!(result["hotspots"][0]["current_a"], amps);
        }
    }
}

#[test]
fn unequal_parallel_paths_round_midpoint_currents_to_even() {
    // A 3Ω and a 5Ω branch take 5/8 and 3/8 of the tap respectively.
    // Raising the tap by one ULP raises the 5Ω current by exactly 1.5
    // ULPs. Its nearest-even value is two steps above 0.09375 A.
    let mut data = input();
    let branch = data["branches"][0].clone();
    data["branches"] = json!([branch, branch]);
    data["branches"][0]["resistance_ohm"] = json!(3);
    data["branches"][1]["resistance_ohm"] = json!(5);
    data["branches"][1]["em"]["geometry"]["cross_um"] = json!(0.75);
    data["taps"][0]["current_a"] = json!(0.25_f64.next_up());
    let result = report(&data, 1);
    assert_eq!(result["total_violations"], 1);
    assert_eq!(result["hotspots"][0]["branch_index"], 1);
    assert_eq!(
        result["hotspots"][0]["current_a"],
        0.09375_f64.next_up().next_up()
    );
}

#[test]
fn cross_linked_mesh_with_a_thevenin_feed_resolves_each_branch() {
    // For taps of i at D and 2i at C, drops at B, C, D are i, 4i, 2i
    // volts respectively. Every resistor, including the Thevenin feed,
    // carries i. The large common voltage stresses voltage subtraction.
    let source = 2.0_f64.powi(40);
    let mut data = input();
    data["nodes"] = json!(["A", "B", "C", "D"]);
    data["pads"] = json!([
        {"node":0, "volts":source},
        {"node":1, "volts":source, "resistance_ohm":1.0}
    ]);
    data["branches"] = [(0, 1, 1), (0, 3, 2), (1, 3, 1), (1, 2, 3), (3, 2, 2)]
        .iter()
        .map(|&(from, to, ohms)| {
            json!({
                "from":from, "to":to, "resistance_ohm":ohms,
                "em":{"layer":"M1", "geometry":{"cross_um":1.0}}
            })
        })
        .collect();
    data["check"]["max_violations"] = json!(5);
    for (amps, code) in [
        (0.125_f64.next_down(), 0),
        (0.125, 0),
        (0.125_f64.next_up(), 1),
    ] {
        data["taps"] = json!([{"node":3, "current_a":amps}, {"node":2, "current_a":2.0 * amps}]);
        let result = report(&data, code);
        assert_eq!(result["total_violations"], 5 * code);
        assert_eq!(result["worst_em_ratio"], amps / 0.125);
        for hit in result["hotspots"].as_array().unwrap() {
            assert_eq!(hit["current_a"], amps);
        }
    }
}

#[test]
fn via_array_shares_current_equally() {
    let mut data = input();
    let branch = &mut data["branches"][0];
    branch["em"] = json!({"layer":"V1", "geometry":{"n_cuts":1}});
    data["check"]["layers"] = json!({
        "V1": {"basis":"a_per_cut", "dc":0.03125,
               "reference_k":300.0, "activation_ev":0.6, "exponent":2.0}
    });
    for (cuts, ratio) in [(1, 8.0), (4, 2.0), (8, 1.0)] {
        data["branches"][0]["em"]["geometry"]["n_cuts"] = json!(cuts);
        let result = report(&data, i32::from(ratio > 1.0));
        assert_eq!(result["worst_em_ratio"], ratio);
        if ratio > 1.0 {
            assert_eq!(result["hotspots"][0]["kind"], "via");
        }
    }
    // Eight cuts carry the load exactly at 300 K, but fail at 330 K.
    data["check"]["operating_k"] = json!(330.0);
    let hot = report(&data, 1);
    assert!((hot["worst_em_ratio"].as_f64().unwrap() - 1.0 / 0.3482076809518628).abs() < 1e-13);
}

#[test]
fn blacks_law_scales_all_limits_at_fixed_lifetime() {
    let (model, mut check, mut spec) = metal();
    let dc = model.solve(&SolveOptions::default()).unwrap();
    let rule = check.layers.get_mut("M1").unwrap();
    rule.rms = Some(250.0);
    rule.peak = Some(500.0);
    spec.rms_a = Some(0.5);
    spec.peak_a = Some(1.0);
    check.max_violations = 3;
    // E_a = 0.6 eV and n = 2 give E_a/(n k) = 3481.3554... K.
    // Exponents relative to 300 K are -1.05495619... and +1.28939090...
    for (temp, scale) in [
        (300.0, 1.0),
        (330.0, 0.3482076809518628),
        (270.0, 3.630574507905152),
    ] {
        check.operating_k = temp;
        let result = check
            .analyze(&model, &dc, std::slice::from_ref(&spec))
            .unwrap();
        assert!((result.worst_em_ratio.unwrap() - 1.0 / scale).abs() < 1e-13);
        if temp == 330.0 {
            assert_eq!(result.total_violations, 3);
            for (i, statistic) in [Statistic::Dc, Statistic::Rms, Statistic::Peak]
                .into_iter()
                .enumerate()
            {
                let hit = &result.hotspots[i];
                assert_eq!(hit.statistic, statistic);
                assert!((hit.current_limit_a - hit.current_a * scale).abs() < 1e-14);
            }
        } else {
            assert_eq!(result.status, Status::Pass);
        }
    }
}

#[test]
fn adjacent_currents_straddle_the_derated_limit_for_all_bases() {
    let mut data = input();
    data["taps"] = json!([]);
    // The two pads differ by the applied DC current in volts across 1 ohm.
    // Each basis gives a 0.125 A limit at the reference temperature.
    for (basis, geometry, reference_limit) in [
        (json!("a_per_cut"), json!({"n_cuts":2}), 0.0625),
        (json!("ma_per_um"), json!({"cross_um":1.0}), 125.0),
        (
            json!({"a_per_um2":{"thickness_um":0.5}}),
            json!({"cross_um":1.0}),
            0.25,
        ),
    ] {
        data["check"]["max_violations"] = json!(3);
        // Evaluate Black's law with the exact SI constants, then round the
        // result to binary64. The last pair differs by only one temperature ULP.
        for (reference, operating, limit) in [
            (350.0, 355.0, 0.11122643541947536_f64),
            (300.0, 330.0, 0.05189298288893668),
            (300.0, 270.0, 0.36606325852414323),
            (389.0, 389.0_f64.next_up(), 0.12499999999999986),
        ] {
            data["check"]["operating_k"] = json!(operating);
            data["check"]["layers"] = json!({"L":{
                "basis":basis, "dc":reference_limit, "rms":reference_limit, "peak":reference_limit,
                "reference_k":reference, "activation_ev":0.5, "exponent":2.0
            }});
            for (current, exit, violations) in [(limit, 0, 0), (limit.next_up(), 1, 3)] {
                data["pads"] = json!([{"node":0,"volts":0.0}, {"node":1,"volts":current}]);
                data["branches"][0]["em"] =
                    json!({"layer":"L", "geometry":geometry, "rms_a":current, "peak_a":current});
                let result = report(&data, exit);
                assert_eq!(result["total_violations"], violations);
                assert_eq!(result["worst_em_ratio"], current / limit);
                for hit in result["hotspots"].as_array().unwrap() {
                    assert_eq!(hit["current_limit_a"], limit);
                }
            }
        }
    }
}

#[test]
fn only_supplied_statistics_with_matching_limits_are_checked() {
    let mut data = input();
    data["check"]["layers"]["M1"]["rms"] = json!(62.5);
    data["check"]["layers"]["M1"]["peak"] = json!(31.25);
    assert_eq!(report(&data, 0)["worst_em_ratio"], 1.0);
    data["branches"][0]["em"]["rms_a"] = json!(0.375);
    let rms = report(&data, 1);
    assert_eq!(rms["total_violations"], 1);
    assert_eq!(rms["hotspots"][0]["statistic"], "rms");
    assert_eq!(rms["worst_em_ratio"], 3.0);
    data["branches"][0]["em"]["peak_a"] = json!(0.5);
    data["check"]["layers"]["M1"]
        .as_object_mut()
        .unwrap()
        .remove("rms");
    let peak = report(&data, 1);
    assert_eq!(peak["total_violations"], 1);
    assert_eq!(peak["hotspots"][0]["statistic"], "peak");
    assert_eq!(peak["worst_em_ratio"], 8.0);
}

#[test]
fn rank_all_branches_before_applying_even_a_zero_cap() {
    let mut data = input();
    data["pads"] = json!([{"node":0, "volts":1.0}, {"node":1, "volts":0.5}]);
    data["taps"] = json!([]);
    data["check"]["layers"]["M2"] = data["check"]["layers"]["M1"].clone();
    data["branches"] = json!(vec![data["branches"][0].clone(); 20]);
    for i in [0, 19] {
        data["branches"][i]["em"]["layer"] = json!("M2");
    }
    // The last edge has double the current. All the others tie.
    data["branches"][19]["resistance_ohm"] = json!(0.5);
    for cap in [3, 1, 0] {
        data["check"]["max_violations"] = json!(cap);
        let first = run(&data.to_string());
        assert_eq!(first.status.code(), Some(1), "{first:?}");
        assert_eq!(first.stdout, run(&data.to_string()).stdout);
        let result: Value = serde_json::from_slice(&first.stdout).unwrap();
        assert_eq!(result["status"], "fail");
        assert_eq!(result["max_violations"], cap);
        assert_eq!(result["truncated"], true);
        assert_eq!(result["worst_em_ratio"], 4.0);
        assert_eq!(result["total_violations"], 20);
        let hits = result["hotspots"].as_array().unwrap();
        assert_eq!(hits.len(), cap);
        for (hit, expected) in hits.iter().zip([19, 1, 2]) {
            assert_eq!(hit["branch_index"], expected);
        }
    }
    data["branches"][19]["em"]["layer"] = json!("unknown");
    invalid(&data.to_string(), "unknown");
}

fn invalid(input: &str, element: &str) {
    let output = run(input);
    assert_eq!(output.status.code(), Some(2), "{output:?}");
    assert!(output.stdout.is_empty());
    let diagnostic: Value = serde_json::from_slice(&output.stderr).unwrap();
    assert!(
        diagnostic["error"].as_str().unwrap().contains(element),
        "{diagnostic}"
    );
}

#[test]
fn cli_rejects_duplicate_layer_rules_in_either_order() {
    let mut data = input();
    data["branches"][0]["em"] = json!({"layer": "V1", "geometry": {"n_cuts": 2}});
    let rule = |dc| {
        json!({
            "basis": "a_per_cut", "dc": dc,
            "reference_k": 300.0, "activation_ev": 0.6, "exponent": 2.0
        })
    };
    let tight = rule(0.03125);
    let loose = rule(0.125);
    data["check"]["layers"] = json!({"V1": loose});
    let original = data.to_string();
    for (first, second) in [(&tight, &loose), (&loose, &tight)] {
        let duplicate = original.replace(
            &format!(r#""V1":{loose}"#),
            &format!(r#""V1":{first},"V1":{second}"#),
        );
        invalid(&duplicate, r#"duplicate layer rule for "V1""#);
    }
}

#[test]
fn cli_rejects_bad_or_uncheckable_elements() {
    for (field, bad, element) in [
        ("/check/operating_k", json!(0), "operating_k"),
        ("/check/operating_k", json!(1.0), "M1"), // factor underflows
        ("/check/layers/M1/reference_k", json!(-1), "M1"),
        ("/check/layers/M1/exponent", json!(0), "M1"),
        ("/check/layers/M1/dc", json!(0), "M1"),
        (
            "/check/layers/M1/basis",
            json!({"a_per_um2":{"thickness_um":0}}),
            "M1",
        ),
        ("/branches/0/em/geometry", json!({"cross_um":0}), "branch 0"),
        ("/branches/0/em/geometry", json!({"n_cuts":1}), "branch 0"),
        ("/branches/0/em/layer", json!("M9"), "M9"),
        ("/branches/0/to", json!(42), "branch 0"),
        ("/pads", json!([]), "supply pad"),
    ] {
        let mut data = input();
        *data.pointer_mut(field).unwrap() = bad;
        invalid(&data.to_string(), element);
    }
    let mut data = input();
    data["check"]["layers"]["M1"]["basis"] = json!("a_per_cut");
    data["branches"][0]["em"]["geometry"] = json!({"n_cuts":0});
    invalid(&data.to_string(), "branch 0");
    data["branches"][0]["em"]
        .as_object_mut()
        .unwrap()
        .remove("geometry");
    invalid(&data.to_string(), "branches[0]");
    invalid(&input().to_string().replace("125.0", "1e999"), "M1");
    invalid(&format!("{} {{}}", input()), "trailing");
}

#[test]
fn empty_network_and_idle_wire_have_distinct_maxima() {
    let mut data = input();
    data["taps"] = json!([]);
    data["pads"][0]["resistance_ohm"] = json!(1.0);
    let idle = report(&data, 0);
    assert_eq!(idle["worst_em_ratio"], 0.0);
    assert_eq!(idle["truncated"], false);
    data["nodes"] = json!([]);
    data["pads"] = json!([]);
    data["branches"] = json!([]);
    let empty = report(&data, 0);
    assert_eq!(empty["worst_em_ratio"], Value::Null);
    assert_eq!(empty["worst_drop"], Value::Null);
}

#[test]
fn library_rejects_partial_coverage_and_non_finite_data() {
    let (model, mut check, mut spec) = metal();
    let solution = model.solve(&SolveOptions::default()).unwrap();
    let error = |check: &Check, specs: &[BranchSpec]| {
        check
            .analyze(&model, &solution, specs)
            .unwrap_err()
            .to_string()
    };
    assert!(error(&check, &[]).contains("branch 0"));
    assert!(error(&check, &[spec.clone(), spec.clone()]).contains("branch 1"));
    let width = spec.geometry;
    for bad in [Geometry::Width(f64::NAN), Geometry::Cuts(2)] {
        spec.geometry = bad;
        assert!(error(&check, &[spec.clone()]).contains("branch 0"));
    }
    spec.geometry = width;
    spec.rms_a = Some(f64::INFINITY);
    assert!(error(&check, &[spec.clone()]).contains("branch 0"));
    spec.rms_a = None;
    check.layers.get_mut("M1").unwrap().peak = Some(f64::NAN);
    assert!(error(&check, &[spec]).contains("M1"));
}
