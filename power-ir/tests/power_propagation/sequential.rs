//! Vectorless storage estimates. The toy library has no technology data.

use super::*;
use power_ir::power::propagate_sequential_activity;

fn library_with(cells: &str) -> Library {
    let text = format!(
        r#"library (test) {{
        cell (ff) {{ ff (S, SN) {{ next_state : "D"; clocked_on : "C"; }}
                     pin (C) {{}} pin (D) {{}} pin (Y) {{ function : "S"; }} }}
        cell (inv) {{ pin (A) {{}} pin (Y) {{ function : "!A"; }} }}
        cell (buf) {{ pin (A) {{}} pin (Y) {{ function : "A"; }} }}
        cell (and) {{ pin (A) {{}} pin (B) {{}} pin (Y) {{ function : "A B"; }} }}
        cell (or) {{ pin (A) {{}} pin (B) {{}} pin (Y) {{ function : "A+B"; }} }}
        {cells}
    }}"#
    );
    Library::parse(&text).unwrap()
}

fn design(gates: Vec<Instance>) -> Netlist {
    let mut design = netlist(gates);
    design
        .nets
        .push(net("clk", Some(aggregate(2.0 * CLOCK_HZ, 0.5))));
    design
}

fn ff(name: &str, clock: &str, data: &str, output: &str) -> Instance {
    gate(name, "ff", &[("C", clock), ("D", data)], output)
}

#[test]
fn shift_toggle_and_enabled_registers_match_transition_probabilities() {
    let lib = library_with(
        r#"
        cell (toggle) { ff (S,SN) { clocked_on : "!C"; next_state : "SN"; }
            pin (C) {} pin (Y) { function : "!SN"; } }
        cell (enabled) { ff (S,SN) { clocked_on : "C"; next_state : "(EN & D) | (!EN & S)"; }
            pin (C) {} pin (EN) {} pin (D) {} pin (Y) { function : "SN"; } pin (Q) { function : "S"; } }
    "#,
    );
    let mut input = design(vec![
        ff("u3", "clk", "q2", "q3"),
        ff("u2", "clk", "q1", "q2"),
        ff("u1", "clk", "a", "q1"),
        gate("t", "toggle", &[("C", "clk")], "toggle"),
        gate(
            "e",
            "enabled",
            &[("C", "clk"), ("D", "a"), ("EN", "enable")],
            "qn",
        ),
    ]);
    input.nets.push(net("enable", Some(aggregate(0.0, 0.25))));
    input.nets.push(net("q", None));
    input.instances.last_mut().unwrap().pins.push(Connection {
        pin: "Q".into(),
        net: "q".into(),
        role: PinRole::Driver,
    });
    let result = propagate_sequential_activity(&lib, &input, &["clk"]);
    assert_eq!(result.diagnostics, Default::default());
    for q in ["q1", "q2", "q3"] {
        assert_activity(&result, q, 0.3, 0.42 * CLOCK_HZ);
    }
    assert_activity(&result, "toggle", 0.5, CLOCK_HZ);
    assert_activity(&result, "q", 0.3, 0.105 * CLOCK_HZ);
    assert_activity(&result, "qn", 0.7, 0.105 * CLOCK_HZ);
    let old = propagate_activity(&lib, &input);
    assert_eq!(old.netlist, input);
    assert_eq!(old.diagnostics, Default::default());
}

#[test]
fn buffered_inverted_and_gated_clocks_supply_sampling_edges() {
    let lib = library_with(
        r#"cell (gff) { ff (S,SN) { clocked_on : "C & G"; next_state : "!S"; }
              pin (C) {} pin (G) {} pin (Y) { function : "S"; } }"#,
    );
    let mut input = design(vec![
        gate("b", "buf", &[("A", "clk")], "c1"),
        gate("i", "inv", &[("A", "c1")], "c2"),
        gate("g", "and", &[("A", "c2"), ("B", "enable")], "cg"),
        ff("u", "cg", "a", "q"),
        gate("t", "gff", &[("C", "clk"), ("G", "enable")], "toggle"),
        ff("undriven", "missing", "a", "fallback"),
        gate("db", "buf", &[("A", "missing")], "buffered_data"),
        ff("unknown", "buffered_data", "a", "still_unknown"),
        ff("unmarked", "a", "a", "data_as_clock"),
    ]);
    input.nets.extend([
        net("enable", Some(aggregate(0.0, 0.25))),
        net("missing", None),
    ]);
    let result = propagate_sequential_activity(&lib, &input, &["clk", "missing"]);
    assert_activity(&result, "c1", 0.5, 2.0 * CLOCK_HZ);
    assert_activity(&result, "c2", 0.5, 2.0 * CLOCK_HZ);
    assert_activity(&result, "cg", 0.125, 0.5 * CLOCK_HZ);
    assert_activity(&result, "q", 0.3, 0.105 * CLOCK_HZ);
    assert_activity(&result, "toggle", 0.5, 0.25 * CLOCK_HZ);
    // The gate itself can switch on enable edges. Only clock-derived
    // edges sample the register, including when the gate is fully closed.
    let en = input.nets.iter().position(|n| n.name == "enable").unwrap();
    input.nets[en].activity = Some(aggregate(0.4 * CLOCK_HZ, 0.25));
    let moving = propagate_sequential_activity(&lib, &input, &["clk"]);
    assert_activity(&moving, "cg", 0.125, 0.7 * CLOCK_HZ);
    assert_activity(&moving, "q", 0.3, 0.105 * CLOCK_HZ);
    input.nets[en].activity = Some(aggregate(0.0, 0.0));
    let stopped = propagate_sequential_activity(&lib, &input, &["clk"]);
    assert_activity(&stopped, "q", 0.5, 0.0);

    let diagnostics: Vec<_> = result
        .diagnostics
        .items
        .iter()
        .map(|d| (d.net.as_str(), &d.reason))
        .collect();
    assert_eq!(
        diagnostics,
        [
            ("data_as_clock", &Reason::UnknownClock),
            ("fallback", &Reason::UnknownClock),
            ("still_unknown", &Reason::UnknownClock)
        ]
    );
}

#[test]
fn a_transparent_latch_passes_edges_and_can_change_on_opening() {
    let lib = library_with(
        r#"
        cell (lat) { latch (S,SN) { enable : "G"; data_in : "D"; clear : "!RN"; preset : "SET"; }
            pin (G) {} pin (D) {} pin (RN) {} pin (SET) {} pin (Y) { function : "S"; } }
    "#,
    );
    let latch = |name, g, rn, set| {
        gate(
            name,
            "lat",
            &[("D", "a"), ("G", g), ("RN", rn), ("SET", set)],
            name,
        )
    };
    let mut input = design(vec![
        latch("pass", "hi", "hi", "lo"),
        latch("hold", "lo", "hi", "lo"),
        latch("window", "en", "hi", "lo"),
        latch("clear", "en", "lo", "lo"),
        latch("preset", "en", "hi", "hi"),
        latch("ambiguous", "en", "lo", "hi"),
        gate("gbuf", "buf", &[("A", "undriven")], "unknown_en"),
        latch("unknown", "unknown_en", "hi", "lo"),
    ]);
    input.nets.extend([
        net("hi", Some(aggregate(0.0, 1.0))),
        net("lo", Some(aggregate(0.0, 0.0))),
        net("en", Some(aggregate(0.2 * CLOCK_HZ, 0.25))),
        net("undriven", None),
    ]);
    let result = propagate_sequential_activity(&lib, &input, &[]);
    assert_eq!(
        result.diagnostics.items,
        [
            diagnostic("ambiguous", "ambiguous", Reason::UnsupportedSequential),
            diagnostic("unknown", "unknown", Reason::UnknownClock)
        ]
    );
    assert_activity(&result, "pass", PA, DA);
    assert_activity(&result, "hold", 0.5, 0.0);
    assert_activity(&result, "window", PA, 0.25 * DA + 0.1 * CLOCK_HZ * 0.42);
    assert_activity(&result, "clear", 0.0, 0.0);
    assert_activity(&result, "preset", 1.0, 0.0);
}

#[test]
fn asynchronous_overrides_use_both_liberty_collision_values() {
    let cell = |name, output| {
        format!(
            r#"cell ({name}) {{ ff (S,SN) {{ next_state : "D"; clocked_on : "C";
        clear : "R"; preset : "P"; clear_preset_var1 : H; clear_preset_var2 : H; }}
        pin (C) {{}} pin (D) {{}} pin (R) {{}} pin (P) {{}} pin (Y) {{ function : "{output}"; }} }}"#
        )
    };
    let lib = library_with(&(cell("reg", "S") + &cell("regn", "SN")));
    let reg = |name, cell, r, p| {
        gate(
            name,
            cell,
            &[("C", "clk"), ("D", "a"), ("R", r), ("P", p)],
            name,
        )
    };
    let mut input = design(vec![
        reg("q", "reg", "r", "lo"),
        reg("qnb", "regn", "lo", "r"),
        reg("both", "reg", "hi", "hi"),
        reg("both_n", "regn", "hi", "hi"),
    ]);
    input.nets.extend([
        net("hi", Some(aggregate(0.0, 1.0))),
        net("lo", Some(aggregate(0.0, 0.0))),
        net("r", Some(aggregate(0.08 * CLOCK_HZ, 0.2))),
    ]);
    let result = propagate_sequential_activity(&lib, &input, &["clk"]);
    assert_eq!(result.diagnostics, Default::default());
    assert_activity(
        &result,
        "q",
        0.8 * 0.3,
        (0.8 * 0.42 + 0.3 * 0.08) * CLOCK_HZ,
    );
    assert_activity(
        &result,
        "qnb",
        0.8 * 0.7,
        (0.8 * 0.42 + 0.7 * 0.08) * CLOCK_HZ,
    );
    assert_activity(&result, "both", 1.0, 0.0);
    assert_activity(&result, "both_n", 1.0, 0.0);
}

#[test]
fn feedback_is_iterated_per_component_and_combinational_cycles_keep_their_reason() {
    let lib = library_with("");
    let mut input = design(vec![
        ff("converges", "clk", "next", "q"),
        gate("set", "or", &[("A", "b"), ("B", "q")], "next"),
        ff("oscillates", "clk", "neg", "osc"),
        gate("negative", "inv", &[("A", "osc")], "neg"),
        ff("in_large_loop", "clk", "comb", "sample"),
        gate("cl", "or", &[("A", "sample"), ("B", "comb")], "comb"),
        gate("below", "inv", &[("A", "neg")], "below"),
    ]);
    input.default_activity = aggregate(0.1 * CLOCK_HZ, 0.3);
    let result = propagate_sequential_activity(&lib, &input, &["clk"]);
    assert_activity(&result, "q", 1.0, 0.0);
    assert_activity(&result, "next", 1.0, 0.0);
    assert_activity(&result, "below", 0.7, 0.1 * CLOCK_HZ);
    assert_activity(&result, "sample", 0.3, 0.42 * CLOCK_HZ);
    assert_eq!(
        result.diagnostics.items,
        [
            diagnostic("comb", "cl", Reason::CombinationalCycle),
            diagnostic("neg", "negative", Reason::SequentialFeedback),
            diagnostic("osc", "oscillates", Reason::SequentialFeedback),
        ]
    );
    input.instances.reverse();
    assert_eq!(
        propagate_sequential_activity(&lib, &input, &["clk"]).diagnostics,
        result.diagnostics
    );
}

#[test]
fn unsupported_models_are_bounded_sorted_and_annotations_take_priority() {
    let mut cells = String::new();
    let mut gates = Vec::new();
    for (i, model) in [
        "ff_bank (S,SN,2) {}",
        "latch_bank (S,SN,2) {}",
        "statetable (D,S) {}",
        "ff (S,SN) { clocked_on : C; next_state : D; } latch (X,XN) {}",
        "ff (S,SN) { clocked_on : C; next_state : \"D &\"; }",
        "ff (S,SN) { clocked_on : C; next_state : D; }",
    ]
    .iter()
    .enumerate()
    {
        let state_function = if i == 5 { "state_function : S;" } else { "" };
        cells.push_str(&format!("cell (bad{i}) {{ {model} pin (C) {{}} pin (D) {{}} pin (Y) {{ function : S; {state_function} }} }}"));
    }
    for i in (0..(MAX_DIAGNOSTICS + 6)).rev() {
        gates.push(gate(
            &format!("u{i}"),
            &format!("bad{}", i % 6),
            &[("D", "a"), ("C", "clk")],
            &format!("n{i:02}"),
        ));
    }
    let lib = library_with(&cells);
    let mut input = design(gates);
    let annotated = aggregate(1.0, 0.7);
    input
        .nets
        .iter_mut()
        .find(|n| n.name == "n00")
        .unwrap()
        .activity = Some(annotated);
    let result = propagate_sequential_activity(&lib, &input, &["clk"]);
    assert_eq!(activity(&result, "n00"), Some(annotated));
    assert_eq!(result.diagnostics.omitted, 5);
    assert_eq!(result.diagnostics.items.len(), MAX_DIAGNOSTICS);
    for (i, d) in result.diagnostics.items.iter().enumerate() {
        assert_eq!(d.net, format!("n{:02}", i + 1));
        assert_eq!(activity(&result, &d.net), None);
        if (i + 1) % 6 == 4 {
            assert!(matches!(d.reason, Reason::UnsupportedFunction { .. }));
        } else {
            assert_eq!(d.reason, Reason::UnsupportedSequential);
        }
    }
}

#[test]
fn a_register_wired_to_its_own_output_samples_the_stored_bit() {
    let lib = library_with(
        r#"cell (dff) { ff (S,SN) { clocked_on : "C"; next_state : "D"; }
              pin (C) {} pin (D) {} pin (Q) { function : "S"; } pin (QN) { function : "SN"; } }"#,
    );
    for (feedback, rate) in [("q", 0.0), ("qn", CLOCK_HZ)] {
        let mut dff = gate("u", "dff", &[("C", "clk"), ("D", feedback)], "unused");
        dff.pins.retain(|c| c.pin != "Y");
        for (pin, net) in [("Q", "q"), ("QN", "qn")] {
            dff.pins.push(Connection {
                pin: pin.into(),
                net: net.into(),
                role: PinRole::Driver,
            });
        }
        let mut input = design(vec![dff]);
        input.nets.extend([net("q", None), net("qn", None)]);
        let result = propagate_sequential_activity(&lib, &input, &["clk"]);
        assert_eq!(result.diagnostics, Default::default(), "{feedback}");
        assert_activity(&result, "q", 0.5, rate);
        assert_activity(&result, "qn", 0.5, rate);
    }
}

#[test]
fn a_clock_mux_selecting_an_unknown_source_is_diagnosed() {
    // S selects A, otherwise B.
    let lib = library_with(
        r#"cell (mux) { pin (S) {} pin (A) {} pin (B) {} pin (Y) { function : "(S A) + (!S B)"; } }"#,
    );
    for (a, b, level) in [("missing", "clk", 1.0), ("clk", "missing", 0.0)] {
        let mut input = design(vec![
            gate("m", "mux", &[("S", "sel"), ("A", a), ("B", b)], "ck"),
            ff("u", "ck", "a", "q"),
        ]);
        input.nets.extend([
            net("sel", Some(aggregate(0.0, level))),
            net("missing", None),
        ]);
        let result = propagate_sequential_activity(&lib, &input, &["clk", "missing"]);
        assert_eq!(
            result.diagnostics.items,
            [diagnostic("q", "u", Reason::UnknownClock)]
        );
        assert_eq!(activity(&result, "q"), None);
    }
}

#[test]
fn an_asserted_control_forces_the_output_of_an_unclocked_register() {
    let lib = library_with(
        r#"cell (dffr) { ff (S,SN) { clocked_on : "C"; next_state : "D"; clear : "R"; }
              pin (C) {} pin (D) {} pin (R) {} pin (Y) { function : "S"; } }
           cell (lats) { latch (S,SN) { enable : "G"; data_in : "D"; preset : "P"; }
              pin (G) {} pin (D) {} pin (P) {} pin (Y) { function : "S"; } }"#,
    );
    let mut input = design(vec![
        gate(
            "r",
            "dffr",
            &[("C", "missing"), ("D", "a"), ("R", "hi")],
            "r",
        ),
        gate(
            "t",
            "lats",
            &[("G", "missing"), ("D", "a"), ("P", "hi")],
            "t",
        ),
        gate(
            "f",
            "dffr",
            &[("C", "missing"), ("D", "a"), ("R", "lo")],
            "f",
        ),
        gate(
            "x",
            "dffr",
            &[("C", "missing"), ("D", "a"), ("R", "missing")],
            "x",
        ),
    ]);
    input.nets.extend([
        net("hi", Some(aggregate(0.0, 1.0))),
        net("lo", Some(aggregate(0.0, 0.0))),
        net("missing", None),
    ]);
    let result = propagate_sequential_activity(&lib, &input, &["clk"]);
    assert_activity(&result, "r", 0.0, 0.0);
    assert_activity(&result, "t", 1.0, 0.0);
    assert_eq!(activity(&result, "f"), None);
    assert_eq!(activity(&result, "x"), None);
    assert_eq!(
        result.diagnostics.items,
        ["f", "r", "t", "x"].map(|n| diagnostic(n, n, Reason::UnknownClock))
    );
}
