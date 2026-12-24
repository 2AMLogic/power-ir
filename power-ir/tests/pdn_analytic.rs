//! Analytical checks for the resistive PDN DC solver.
//!
//! Every expected voltage is a closed-form value derived by hand, or comes from
//! an independent dense Gaussian-elimination reference, so the solver is never
//! compared against its own arithmetic.

use power_ir::pdn::{
    DcSolution, ElementKind, ElementRef, Field, Island, Model, NodeId, NodeLabel, Pad, SolveError,
    SolveOptions, MAX_LISTED_ISLANDS, MAX_LISTED_ISLAND_NODES,
};

/// Largest accepted deviation from a closed-form voltage, in volts.
const VOLTS_TOL: f64 = 1e-9;

fn volts(solution: &DcSolution, node: NodeId) -> f64 {
    solution
        .voltage(node)
        .expect("node belongs to the solved model")
}

fn assert_volts(model: &Model, solution: &DcSolution, node: NodeId, expected: f64) {
    let actual = volts(solution, node);
    assert!(
        (actual - expected).abs() <= VOLTS_TOL,
        "node `{}`: got {actual} V, expected {expected} V",
        model.node(node).unwrap().name
    );
}

fn norm2(values: &[f64]) -> f64 {
    values.iter().map(|x| x * x).sum::<f64>().sqrt()
}

/// `assert_eq!` for errors: NaN never equals itself, so compare the Debug
/// rendering too.
fn assert_error(actual: SolveError, expected: SolveError) {
    let rendered = format!("{actual:?}");
    assert!(
        actual == expected || rendered == format!("{expected:?}"),
        "got {actual:?}, expected {expected:?}"
    );
}

fn ideal_pad(model: &Model, node: NodeId) -> Option<&Pad> {
    model
        .pads()
        .iter()
        .find(|pad| matches!(pad, Pad::Ideal { node: n, .. } if *n == node))
}

/// The 2-norm of the free-node KCL residuals and of the matching right-hand
/// side, both re-derived from the model definition rather than read back from
/// the solver.
fn free_node_residual(model: &Model, solution: &DcSolution) -> (f64, f64) {
    let v = |node: &NodeId| volts(solution, *node);
    let mut residual = Vec::new();
    let mut rhs = Vec::new();
    for (node, _) in solution.voltages() {
        if ideal_pad(model, node).is_some() {
            continue;
        }
        let vi = v(&node);
        let (mut kcl, mut source) = (0.0, 0.0);
        for branch in model.branches() {
            let other = if branch.a == node {
                branch.b
            } else if branch.b == node {
                branch.a
            } else {
                continue;
            };
            let g = 1.0 / branch.resistance;
            kcl += (vi - v(&other)) * g;
            if let Some(Pad::Ideal { volts, .. }) = ideal_pad(model, other) {
                source += g * volts;
            }
        }
        for pad in model.pads() {
            if let Pad::Thevenin {
                node: n,
                volts,
                resistance,
            } = pad
            {
                if *n == node {
                    let g = 1.0 / resistance;
                    kcl += (vi - volts) * g;
                    source += g * volts;
                }
            }
        }
        for tap in model.current_taps() {
            if tap.node == node {
                kcl += tap.current;
                source -= tap.current;
            }
        }
        residual.push(kcl);
        rhs.push(source);
    }
    (norm2(&residual), norm2(&rhs))
}

fn assert_residual_within_tolerance(model: &Model, solution: &DcSolution, options: &SolveOptions) {
    let (residual, rhs) = free_node_residual(model, solution);
    assert!(
        residual <= options.tolerance * rhs,
        "free-node residual {residual} exceeds {} * {rhs}",
        options.tolerance
    );
    assert_eq!(solution.tolerance(), options.tolerance);
    assert!(solution.residual_norm() <= solution.tolerance() * solution.rhs_norm());
}

fn dense_reference(model: &Model) -> Vec<f64> {
    let n = model.node_count();
    let mut a = vec![vec![0.0; n]; n];
    let mut b = vec![0.0; n];
    for branch in model.branches() {
        let (i, j) = (branch.a.index(), branch.b.index());
        let g = 1.0 / branch.resistance;
        a[i][i] += g;
        a[j][j] += g;
        a[i][j] -= g;
        a[j][i] -= g;
    }
    for pad in model.pads() {
        let i = pad.node().index();
        match *pad {
            Pad::Ideal { volts, .. } => {
                a[i] = vec![0.0; n];
                a[i][i] = 1.0;
                b[i] = volts;
            }
            Pad::Thevenin {
                volts, resistance, ..
            } => {
                let g = 1.0 / resistance;
                a[i][i] += g;
                b[i] += g * volts;
            }
        }
    }
    for tap in model.current_taps() {
        b[tap.node.index()] -= tap.current;
    }
    gaussian_elimination(a, b)
}

fn gaussian_elimination(mut a: Vec<Vec<f64>>, mut b: Vec<f64>) -> Vec<f64> {
    let n = b.len();
    for col in 0..n {
        let pivot = (col..n)
            .max_by(|&x, &y| a[x][col].abs().total_cmp(&a[y][col].abs()))
            .unwrap();
        a.swap(col, pivot);
        b.swap(col, pivot);
        let (done, rest) = a.split_at_mut(col + 1);
        let pivot_row = &done[col];
        for (offset, row_vec) in rest.iter_mut().enumerate() {
            let row = col + 1 + offset;
            let factor = row_vec[col] / pivot_row[col];
            for (cell, &piv) in row_vec[col..n].iter_mut().zip(&pivot_row[col..n]) {
                *cell -= factor * piv;
            }
            b[row] -= factor * b[col];
        }
    }
    let mut x = vec![0.0; n];
    for row in (0..n).rev() {
        let mut s = b[row];
        for k in row + 1..n {
            s -= a[row][k] * x[k];
        }
        x[row] = s / a[row][row];
    }
    x
}

fn next_ohms(seed: &mut u64) -> f64 {
    *seed = seed
        .wrapping_mul(6364136223846793005)
        .wrapping_add(1442695040888963407);
    0.005 + 0.015 * ((*seed >> 11) as f64 / (1u64 << 53) as f64)
}

fn two_layer_mesh() -> Model {
    const ROWS: usize = 4;
    const COLS: usize = 3;
    let mut model = Model::new();
    let mut seed = 0x5eed_u64;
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
    model.add_thevenin_pad(top[0][2], 1.0, 0.05);
    model.add_current_sink(bottom[1][1], 0.5);
    model.add_current_sink(bottom[2][0], 0.3);
    model.add_current_sink(top[3][2], 0.2);
    model.add_current_sink(top[2][1], 0.1);
    model
}

/// A 3x3 node grid of uniform resistors with all four corners held at 1 V.
fn grounded_grid() -> (Model, Vec<Vec<NodeId>>, f64) {
    let ohms = 0.1;
    let mut model = Model::new();
    let nodes: Vec<Vec<NodeId>> = (0..3)
        .map(|r| {
            (0..3)
                .map(|c| model.add_node(format!("g[{r},{c}]")))
                .collect()
        })
        .collect();
    for r in 0..3 {
        for c in 0..3 {
            if c + 1 < 3 {
                model.add_segment(nodes[r][c], nodes[r][c + 1], ohms);
            }
            if r + 1 < 3 {
                model.add_segment(nodes[r][c], nodes[r + 1][c], ohms);
            }
        }
    }
    for (r, c) in [(0, 0), (0, 2), (2, 0), (2, 2)] {
        model.add_ideal_pad(nodes[r][c], 1.0);
    }
    (model, nodes, ohms)
}

fn wheatstone(ohms: [f64; 5]) -> (Model, NodeId, NodeId) {
    let [r1, r2, r3, r4, r5] = ohms;
    let mut model = Model::new();
    let a = model.add_node("A");
    let b = model.add_node("B");
    let c = model.add_node("C");
    let d = model.add_node("D");
    model.add_ideal_pad(a, 1.0).add_ideal_pad(d, 0.0);
    model
        .add_segment(a, b, r1)
        .add_segment(b, d, r2)
        .add_segment(a, c, r3)
        .add_segment(c, d, r4)
        .add_segment(b, c, r5);
    (model, b, c)
}

#[test]
fn ladder_with_distributed_sinks_matches_closed_form() {
    let segment_ohms = [0.02, 0.05, 0.01, 0.1, 0.03];
    let sink_amps = [0.1, 0.2, 0.4, 0.3, 0.5];
    let supply_volts = 1.0;

    let mut model = Model::new();
    let rail: Vec<NodeId> = (0..=segment_ohms.len())
        .map(|k| model.add_node(format!("rail{k}")))
        .collect();
    model.add_ideal_pad(rail[0], supply_volts);
    for (k, &ohms) in segment_ohms.iter().enumerate() {
        model.add_segment(rail[k], rail[k + 1], ohms);
    }
    for (k, &amps) in sink_amps.iter().enumerate() {
        model.add_current_sink(rail[k + 1], amps);
    }

    let options = SolveOptions::default();
    let solution = model.solve(&options).expect("ladder solves");

    // Current through segment k is the sum of every downstream sink, so node k
    // sits at the supply minus the accumulated IR drop.
    let mut expected = vec![supply_volts];
    for k in 0..segment_ohms.len() {
        let downstream: f64 = sink_amps[k..].iter().sum();
        expected.push(expected[k] - segment_ohms[k] * downstream);
    }
    for (k, &node) in rail.iter().enumerate() {
        assert_volts(&model, &solution, node, expected[k]);
    }
    assert_residual_within_tolerance(&model, &solution, &options);
}

#[test]
fn wheatstone_bridge_matches_closed_form() {
    // A --R1-- B --R2-- D, A --R3-- C --R4-- D and the bridge R5 between B and
    // C, with A held at 1 V and D at 0 V.  B and C are free:
    //   (g1 + g2 + g5) vB - g5 vC = g1
    //   -g5 vB + (g3 + g4 + g5) vC = g3
    // which Cramer's rule solves below.
    let ohms = [1.0, 2.0, 3.0, 4.0, 5.0];
    let [g1, g2, g3, g4, g5] = ohms.map(|r| 1.0 / r);
    let (m11, m12, m22) = (g1 + g2 + g5, -g5, g3 + g4 + g5);
    let det = m11 * m22 - m12 * m12;
    let v_b = (g1 * m22 - m12 * g3) / det;
    let v_c = (m11 * g3 - g1 * m12) / det;

    let (model, b, c) = wheatstone(ohms);
    let options = SolveOptions::default();
    let solution = model.solve(&options).expect("unbalanced bridge solves");
    assert_volts(&model, &solution, b, v_b);
    assert_volts(&model, &solution, c, v_c);
    assert_residual_within_tolerance(&model, &solution, &options);

    // Balanced bridge: no current crosses R5, so by symmetry B and C both sit
    // at the midpoint of the supply.
    let (model, b, c) = wheatstone([1.0; 5]);
    let solution = model.solve(&options).expect("balanced bridge solves");
    assert_volts(&model, &solution, b, 0.5);
    assert_volts(&model, &solution, c, 0.5);
}

#[test]
fn grounded_grid_tap_matches_closed_form() {
    // With the corners fixed, the four edge nodes are equivalent.  Each edge
    // node feeds two corner resistors and one centre resistor:
    //   3 v_edge = 2 V + v_centre          (KCL at an edge node)
    //   4 (v_centre - v_edge) = -I R       (KCL at the centre: the tap draws I)
    // so v_centre = V - 3 I R / 8 and v_edge = V - I R / 8.
    let (mut model, nodes, ohms) = grounded_grid();
    let (supply_volts, tap_amps) = (1.0, 0.8);
    model.add_current_sink(nodes[1][1], tap_amps);

    let options = SolveOptions::default();
    let solution = model.solve(&options).expect("grid solves");
    let drop = tap_amps * ohms;
    for (r, grid_row) in nodes.iter().enumerate() {
        for (c, &node) in grid_row.iter().enumerate() {
            let (rr, cc) = (r as isize, c as isize);
            let expected = match (rr - 1).abs() + (cc - 1).abs() {
                0 => supply_volts - 3.0 * drop / 8.0,
                1 => supply_volts - drop / 8.0,
                _ => supply_volts,
            };
            assert_volts(&model, &solution, node, expected);
        }
    }
    assert_residual_within_tolerance(&model, &solution, &options);
}

#[test]
fn two_layer_mesh_matches_dense_reference() {
    let model = two_layer_mesh();
    let options = SolveOptions::default();
    let solution = model.solve(&options).expect("two-layer mesh solves");
    let reference = dense_reference(&model);
    assert_eq!(reference.len(), model.node_count());
    for (node, actual) in solution.voltages() {
        assert!(
            (actual - reference[node.index()]).abs() <= VOLTS_TOL,
            "node `{}`: got {actual} V, dense reference {} V",
            model.node(node).unwrap().name,
            reference[node.index()]
        );
    }
    assert_residual_within_tolerance(&model, &solution, &options);
}

#[test]
fn via_and_thevenin_pad_match_closed_form() {
    // A 1.0 V Thevenin pad (0.05 ohm) feeds a top-layer segment (0.05 ohm), a
    // via (0.10 ohm) and a bottom-layer segment (0.05 ohm) to the tapped node:
    // a 0.25 ohm path.  The tapped node also returns to an ideal 0 V pad
    // through a 0.25 ohm segment, and the tap draws 2 A.
    let (source_volts, source_ohms, top_ohms, via_ohms, bottom_ohms, return_ohms, tap_amps) =
        (1.0, 0.05, 0.05, 0.10, 0.05, 0.25, 2.0);

    let mut model = Model::new();
    let src = model.add_node("M9[src]");
    let top = model.add_node("M9[top]");
    let bot = model.add_node("M5[bot]");
    let tap = model.add_node("M5[tap]");
    let gnd = model.add_node("VSS[gnd]");
    model.add_thevenin_pad(src, source_volts, source_ohms);
    model.add_segment(src, top, top_ohms);
    model.add_via(top, bot, via_ohms);
    model.add_segment(bot, tap, bottom_ohms);
    model.add_segment(tap, gnd, return_ohms);
    model.add_ideal_pad(gnd, 0.0);
    model.add_current_sink(tap, tap_amps);

    let options = SolveOptions::default();
    let solution = model.solve(&options).expect("via chain solves");

    // Path and return conductances in parallel feed the tap:
    //   v_tap = (V_s / R_path - I) / (1 / R_path + 1 / R_return)
    let r_path = source_ohms + top_ohms + via_ohms + bottom_ohms;
    let (g_path, g_return) = (1.0 / r_path, 1.0 / return_ohms);
    let v_tap = (source_volts * g_path - tap_amps) / (g_path + g_return);
    let i_path = (source_volts - v_tap) / r_path;
    assert_volts(&model, &solution, tap, v_tap);
    assert_volts(&model, &solution, bot, v_tap + i_path * bottom_ohms);
    assert_volts(
        &model,
        &solution,
        top,
        v_tap + i_path * (bottom_ohms + via_ohms),
    );
    assert_volts(&model, &solution, src, source_volts - i_path * source_ohms);

    // The source-to-tap drop is the 3 A path current through the 0.25 ohm path.
    let drop = source_volts - volts(&solution, tap);
    assert!(
        (drop - 0.75).abs() <= VOLTS_TOL,
        "source-to-tap drop {drop} V"
    );

    // The ideal pad stays a fixed boundary condition.
    assert_volts(&model, &solution, gnd, 0.0);
    assert_residual_within_tolerance(&model, &solution, &options);
}

#[test]
fn parallel_branches_add_conductance() {
    // Two 2 ohm segments and a 4 ohm via in parallel make 0.8 ohm.
    let mut model = Model::new();
    let pad = model.add_node("pad");
    let x = model.add_node("x");
    let y = model.add_node("y");
    model.add_ideal_pad(pad, 1.0);
    model.add_segment(pad, x, 1.0);
    model.add_segment(x, y, 2.0);
    model.add_segment(x, y, 2.0);
    model.add_via(x, y, 4.0);
    model.add_current_sink(y, 1.0);

    let solution = model
        .solve(&SolveOptions::default())
        .expect("parallel branches solve");
    assert_volts(&model, &solution, x, 0.0);
    assert_volts(&model, &solution, y, -0.8);
}

#[test]
fn network_without_sinks_is_flat_at_the_pad_voltage() {
    let mut model = Model::new();
    let vdd = model.add_node("VDD");
    let a = model.add_node("v1");
    let b = model.add_node("v2");
    let gnd = model.add_node("VSS");
    let g = model.add_node("g1");
    model.add_ideal_pad(vdd, 1.0);
    model.add_ideal_pad(gnd, 0.0);
    model.add_segment(vdd, a, 0.3);
    model.add_segment(a, b, 0.7);
    model.add_via(b, a, 0.1);
    model.add_segment(gnd, g, 0.2);

    let solution = model
        .solve(&SolveOptions::default())
        .expect("sink-free model solves");
    for node in [vdd, a, b] {
        assert!((volts(&solution, node) - 1.0).abs() <= 1e-12);
    }
    for node in [gnd, g] {
        assert_volts(&model, &solution, node, 0.0);
    }
    assert!(solution.residual_norm() <= solution.tolerance() * solution.rhs_norm());
    assert!(
        solution.iterations() <= 3,
        "flat network took {} iterations",
        solution.iterations()
    );
}

#[test]
fn empty_model_solves_to_an_empty_solution() {
    let solution = Model::new()
        .solve(&SolveOptions::default())
        .expect("empty model solves");
    assert_eq!(solution.voltages().count(), 0);
    assert_eq!(solution.iterations(), 0);
    assert_eq!(solution.residual_norm(), 0.0);
}

#[test]
fn voltages_are_keyed_by_their_input_identifiers() {
    let (model, nodes, _) = grounded_grid();
    let solution = model.solve(&SolveOptions::default()).expect("grid solves");
    let listed: Vec<(NodeId, f64)> = solution.voltages().collect();
    assert_eq!(listed.len(), model.node_count());
    for (position, (node, value)) in listed.iter().enumerate() {
        assert_eq!(node.index(), position);
        assert_eq!(solution.voltage(*node), Some(*value));
    }
    assert_eq!(solution.voltage(nodes[1][1]), Some(listed[4].1));
}

#[test]
fn disconnected_island_is_reported_with_its_nodes() {
    // A powered rail next to a three-node island that even carries a tap: the
    // island's equations are singular, so it must be diagnosed before solving.
    let mut model = Model::new();
    let pad = model.add_node("pad");
    let fed = model.add_node("fed");
    model.add_ideal_pad(pad, 1.0);
    model.add_segment(pad, fed, 0.1);
    model.add_current_sink(fed, 0.1);

    let c1 = model.add_node("c1");
    let c2 = model.add_node("c2");
    let c3 = model.add_node("c3");
    model.add_segment(c1, c2, 0.1);
    model.add_via(c2, c3, 0.1);
    model.add_current_sink(c2, 1.0);

    let error = model.solve(&SolveOptions::default()).unwrap_err();
    let names = |error: &SolveError| -> Vec<Vec<String>> {
        match error {
            SolveError::Unpowered { islands } => islands
                .iter()
                .map(|island| island.nodes.iter().map(|n| n.name.clone()).collect())
                .collect(),
            other => panic!("expected an unpowered diagnostic, got {other:?}"),
        }
    };
    assert_eq!(
        names(&error),
        vec![vec!["c1".to_string(), "c2".into(), "c3".into()]]
    );
    let text = error.to_string();
    assert!(
        text.contains("c1") && text.contains("c2") && text.contains("c3"),
        "{text}"
    );
    assert!(!text.contains("fed"), "{text}");
}

#[test]
fn isolated_node_and_island_are_reported_beside_a_powered_component() {
    let mut model = Model::new();
    let pad = model.add_node("pad");
    let fed = model.add_node("fed");
    model.add_ideal_pad(pad, 1.0);
    model.add_segment(pad, fed, 0.1);

    let iso = model.add_node("iso");
    let d1 = model.add_node("d1");
    let d2 = model.add_node("d2");
    model.add_segment(d1, d2, 0.1);
    let lone = model.add_node("lone");

    let error = model.solve(&SolveOptions::default()).unwrap_err();
    assert_eq!(
        error,
        SolveError::Unpowered {
            islands: vec![
                Island {
                    nodes: vec![NodeLabel {
                        id: iso,
                        name: "iso".to_string()
                    }]
                },
                Island {
                    nodes: vec![
                        NodeLabel {
                            id: d1,
                            name: "d1".to_string()
                        },
                        NodeLabel {
                            id: d2,
                            name: "d2".to_string()
                        }
                    ]
                },
                Island {
                    nodes: vec![NodeLabel {
                        id: lone,
                        name: "lone".to_string()
                    }]
                }
            ]
        }
    );
}

#[test]
fn unpowered_diagnostic_display_is_bounded() {
    let mut model = Model::new();
    let pad = model.add_node("pad");
    model.add_ideal_pad(pad, 1.0);
    let chain: Vec<NodeId> = (0..MAX_LISTED_ISLAND_NODES + 5)
        .map(|k| model.add_node(format!("chain{k}")))
        .collect();
    for pair in chain.windows(2) {
        model.add_segment(pair[0], pair[1], 0.1);
    }
    let error = model.solve(&SolveOptions::default()).unwrap_err();
    let text = error.to_string();
    assert!(text.contains("chain0"), "{text}");
    assert!(
        !text.contains(&format!("chain{MAX_LISTED_ISLAND_NODES}")),
        "{text}"
    );
    assert!(text.contains("not shown"), "{text}");

    let mut model = Model::new();
    let pad = model.add_node("pad");
    model.add_ideal_pad(pad, 1.0);
    for k in 0..MAX_LISTED_ISLANDS + 2 {
        model.add_node(format!("float{k}"));
    }
    let error = model.solve(&SolveOptions::default()).unwrap_err();
    let text = error.to_string();
    assert!(text.contains("float0"), "{text}");
    assert!(
        !text.contains(&format!("float{MAX_LISTED_ISLANDS}")),
        "{text}"
    );
    assert!(text.contains("not shown"), "{text}");
}

#[test]
fn inconsistent_ideal_pads_are_rejected() {
    let mut model = Model::new();
    let node = model.add_node("rail");
    model.add_ideal_pad(node, 1.0).add_ideal_pad(node, 0.9);
    assert_error(
        model.solve(&SolveOptions::default()).unwrap_err(),
        SolveError::InconsistentPads {
            node: NodeLabel {
                id: node,
                name: "rail".to_string(),
            },
            volts: [1.0, 0.9],
        },
    );

    // Repeated but equal ideal pads are consistent.
    let mut model = Model::new();
    let node = model.add_node("rail");
    model.add_ideal_pad(node, 1.0).add_ideal_pad(node, 1.0);
    assert_volts(
        &model,
        &model.solve(&SolveOptions::default()).unwrap(),
        node,
        1.0,
    );
}

#[test]
fn invalid_inputs_are_rejected() {
    let mut base = Model::new();
    let a = base.add_node("a");
    let b = base.add_node("b");
    let segment = ElementRef {
        kind: ElementKind::Segment,
        index: 0,
    };
    let via = ElementRef {
        kind: ElementKind::Via,
        index: 0,
    };
    let pad = ElementRef {
        kind: ElementKind::Pad,
        index: 0,
    };
    let tap = ElementRef {
        kind: ElementKind::CurrentTap,
        index: 0,
    };
    let solve = |model: &Model| model.solve(&SolveOptions::default()).unwrap_err();

    for bad in [0.0, -1.0, f64::INFINITY, f64::NAN] {
        let mut model = base.clone();
        model.add_segment(a, b, bad);
        assert_error(
            solve(&model),
            SolveError::InvalidValue {
                element: segment,
                field: Field::Resistance,
                value: bad,
            },
        );
    }

    let mut model = base.clone();
    model.add_via(a, b, f64::NAN);
    assert_error(
        solve(&model),
        SolveError::InvalidValue {
            element: via,
            field: Field::Resistance,
            value: f64::NAN,
        },
    );

    let mut model = base.clone();
    model.add_via(a, a, 1.0);
    assert_error(solve(&model), SolveError::DegenerateBranch { element: via });

    for (volts, resistance, field, value) in [
        (1.0, 0.0, Field::Resistance, 0.0),
        (1.0, -0.5, Field::Resistance, -0.5),
        (f64::NAN, 0.1, Field::Voltage, f64::NAN),
        (f64::INFINITY, 0.1, Field::Voltage, f64::INFINITY),
    ] {
        let mut model = base.clone();
        model.add_thevenin_pad(a, volts, resistance);
        assert_error(
            solve(&model),
            SolveError::InvalidValue {
                element: pad,
                field,
                value,
            },
        );
    }

    let mut model = base.clone();
    model.add_ideal_pad(a, f64::NAN);
    assert_error(
        solve(&model),
        SolveError::InvalidValue {
            element: pad,
            field: Field::Voltage,
            value: f64::NAN,
        },
    );

    let mut model = base.clone();
    model.add_ideal_pad(a, 1.0).add_current_sink(b, f64::NAN);
    assert_error(
        solve(&model),
        SolveError::InvalidValue {
            element: tap,
            field: Field::Current,
            value: f64::NAN,
        },
    );

    // A node id minted by a different model is out of range here: the base
    // model has two nodes, the other one three.
    let mut other = Model::new();
    let foreign = (0..3)
        .map(|k| other.add_node(format!("foreign{k}")))
        .last()
        .unwrap();
    let mut model = base.clone();
    model.add_segment(a, foreign, 1.0);
    assert_error(
        solve(&model),
        SolveError::UnknownNode {
            element: segment,
            node: foreign,
            node_count: 2,
        },
    );
}

#[test]
fn foreign_node_at_a_local_index_is_rejected() {
    let mut other = Model::new();
    let foreign = other.add_node("rail");
    let mut model = Model::new();
    let local = model.add_node("rail");
    assert_eq!(foreign.index(), local.index());
    assert_eq!(model.node(foreign), None);

    let mut powered = model.clone();
    powered.add_ideal_pad(local, 1.5);
    let solution = powered.solve(&SolveOptions::default()).unwrap();
    assert_eq!(solution.voltage(foreign), None);
    assert_eq!(solution.voltages().collect::<Vec<_>>(), [(local, 1.5)]);

    let rejects = |model: &Model, kind| {
        assert_eq!(
            model.solve(&SolveOptions::default()),
            Err(SolveError::UnknownNode {
                element: ElementRef { kind, index: 0 },
                node: foreign,
                node_count: 1,
            })
        );
    };
    rejects(
        model.clone().add_segment(foreign, local, 1.0),
        ElementKind::Segment,
    );
    rejects(model.clone().add_via(local, foreign, 1.0), ElementKind::Via);
    rejects(model.clone().add_ideal_pad(foreign, 1.5), ElementKind::Pad);
    rejects(
        model.clone().add_thevenin_pad(foreign, 1.5, 1.0),
        ElementKind::Pad,
    );
    rejects(
        model.add_current_sink(foreign, 0.1),
        ElementKind::CurrentTap,
    );
}

#[test]
fn clones_share_existing_node_ids_and_issue_distinct_new_ones() {
    let mut model = Model::new();
    let shared = model.add_node("shared");
    let mut copy = model.clone();
    let original = model.add_node("original");
    let added = copy.add_node("added");
    assert_eq!(original.index(), added.index());
    assert_eq!(copy.node(shared), model.node(shared));
    assert!(model.node(added).is_none());
    assert!(copy.node(original).is_none());

    copy.add_ideal_pad(shared, 1.0)
        .add_segment(shared, added, 0.1);
    let solution = copy.solve(&SolveOptions::default()).unwrap();
    assert_eq!(solution.voltage(original), None);
    assert_eq!(
        solution.voltages().map(|(id, _)| id).collect::<Vec<_>>(),
        [shared, added]
    );
}

#[test]
fn invalid_solver_options_are_rejected() {
    let (model, _, _) = grounded_grid();
    for tolerance in [0.0, -1e-9, f64::NAN, f64::INFINITY] {
        let options = SolveOptions {
            tolerance,
            max_iterations: 10,
        };
        assert_error(
            model.solve(&options).unwrap_err(),
            SolveError::InvalidTolerance { tolerance },
        );
    }
    let options = SolveOptions {
        tolerance: 1e-12,
        max_iterations: 0,
    };
    assert_error(
        model.solve(&options).unwrap_err(),
        SolveError::InvalidIterationLimit { max_iterations: 0 },
    );
}

#[test]
fn true_residual_meets_tolerance_on_the_last_iteration() {
    let mut model = Model::new();
    let pad = model.add_node("pad");
    let middle = model.add_node("middle");
    let tap = model.add_node("tap");
    model
        .add_ideal_pad(pad, 1.0)
        .add_segment(pad, middle, 0.1)
        .add_segment(middle, tap, 1e-7)
        .add_current_sink(tap, 0.25);

    let options = SolveOptions {
        max_iterations: 2,
        ..SolveOptions::default()
    };
    let solution = model.solve(&options).unwrap();
    assert_eq!(solution.iterations(), 2);
    assert!(solution.residual_norm() <= options.tolerance * solution.rhs_norm());
    assert_volts(&model, &solution, tap, 1.0 - 0.25 * (0.1 + 1e-7));
}

#[test]
fn non_convergence_is_reported() {
    let (model, _, _) = grounded_grid();
    // A one-step budget cannot reach a 1e-15 residual on five unknowns.
    let options = SolveOptions {
        tolerance: 1e-15,
        max_iterations: 1,
    };
    let error = model.solve(&options).unwrap_err();
    match error {
        SolveError::NotConverged {
            iterations,
            residual_norm,
            rhs_norm,
            tolerance,
        } => {
            assert_eq!(iterations, 1);
            assert_eq!(tolerance, 1e-15);
            assert!(residual_norm > tolerance * rhs_norm);
        }
        other => panic!("expected a convergence failure, got {other:?}"),
    }
    let relaxed = SolveOptions {
        tolerance: 1e-15,
        max_iterations: 100,
    };
    assert!(model.solve(&relaxed).is_ok());
}
