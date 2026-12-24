//! Analytical checks for the resistive PDN DC solver and its IR-drop report.
//!
//! Every expected voltage is a closed-form value derived by hand, or comes from
//! an independent dense Gaussian-elimination reference, so the solver is never
//! compared against its own arithmetic.

use std::cmp::Ordering;

use power_ir::pdn::{
    DcSolution, ElementKind, ElementRef, Field, IrDropReport, Island, Model, NodeDrop, NodeId,
    NodeLabel, Pad, ReportError, SolveError, SolveOptions, MAX_LISTED_ISLANDS,
    MAX_LISTED_ISLAND_NODES,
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
fn assert_error<T: PartialEq + std::fmt::Debug>(actual: T, expected: T) {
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

fn assert_within(actual: f64, expected: f64, tolerance: f64, what: &str) {
    assert!(
        (actual - expected).abs() <= tolerance,
        "{what}: got {actual}, expected {expected}"
    );
}

/// Solves `model`, reports it and decodes its JSON again, so every check
/// reads what a consumer of the JSON reads.
fn decoded_report(model: &Model, supply_volts: f64, max_items: usize) -> IrDropReport {
    let solution = model.solve(&SolveOptions::default()).expect("model solves");
    let report = model
        .ir_drop_report(&solution, supply_volts, max_items)
        .expect("the supply voltage is valid");
    let decoded: IrDropReport =
        serde_json::from_str(&report.to_json()).expect("the report JSON decodes");
    assert_eq!(decoded, report, "the JSON carries the report");
    decoded
}

fn assert_drop(
    entry: &NodeDrop,
    supply_volts: f64,
    index: usize,
    name: &str,
    voltage: f64,
    drop_mv: f64,
    drop_percent: f64,
) {
    assert_eq!((entry.index, entry.name.as_str()), (index, name));
    assert_within(entry.voltage, voltage, VOLTS_TOL, "voltage");
    assert_within(entry.drop_mv, drop_mv, VOLTS_TOL * 1e3, "drop in mV");
    assert_within(
        entry.drop_percent,
        drop_percent,
        VOLTS_TOL * 1e2 / supply_volts,
        "drop in percent",
    );
}

/// The list is ranked by descending drop, and equal drops by node index.
fn assert_ranked(report: &IrDropReport) {
    for pair in report.worst_drop_nodes.windows(2) {
        let first_drop = report.supply_volts - pair[0].voltage;
        let second_drop = report.supply_volts - pair[1].voltage;
        let order = first_drop.total_cmp(&second_drop);
        assert_ne!(
            order,
            Ordering::Less,
            "{} mV at node {} follows {} mV",
            pair[1].drop_mv,
            pair[1].index,
            pair[0].drop_mv
        );
        if order == Ordering::Equal {
            assert!(
                pair[0].index < pair[1].index,
                "tied drops list node {} before node {}",
                pair[0].index,
                pair[1].index
            );
        }
    }
}

#[test]
fn report_of_ideal_supply_ladder_matches_hand_calculation() {
    // The ladder of `ladder_with_distributed_sinks_matches_closed_form`:
    // v[k] = 1 V minus 0.02 * 1.5, 0.05 * 1.4, 0.01 * 1.2, 0.1 * 0.8 and
    // 0.03 * 0.5 V along the rail.
    let (segment_ohms, sink_amps, supply_volts) = (
        [0.02, 0.05, 0.01, 0.1, 0.03],
        [0.1, 0.2, 0.4, 0.3, 0.5],
        1.0,
    );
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

    let report = decoded_report(&model, supply_volts, rail.len());
    assert_eq!(report.supply_volts, supply_volts);
    assert_eq!(report.node_count, rail.len());
    assert_within(
        report.min_voltage.unwrap(),
        0.793,
        VOLTS_TOL,
        "minimum voltage",
    );
    assert_within(
        report.max_voltage.unwrap(),
        1.0,
        VOLTS_TOL,
        "maximum voltage",
    );
    assert_within(report.supply_current_a, 1.5, VOLTS_TOL, "supply current");
    assert_drop(
        report.worst_drop.as_ref().unwrap(),
        supply_volts,
        5,
        "rail5",
        0.793,
        207.0,
        20.7,
    );

    let expected = [
        (5, "rail5", 0.793),
        (4, "rail4", 0.808),
        (3, "rail3", 0.888),
        (2, "rail2", 0.9),
        (1, "rail1", 0.97),
        (0, "rail0", 1.0),
    ];
    assert_eq!(report.worst_drop_nodes.len(), expected.len());
    for (entry, (index, name, voltage)) in report.worst_drop_nodes.iter().zip(expected) {
        let drop_mv = (supply_volts - voltage) * 1e3;
        assert_drop(
            entry,
            supply_volts,
            index,
            name,
            voltage,
            drop_mv,
            drop_mv / 10.0,
        );
    }
    assert_ranked(&report);
}

#[test]
fn report_of_thevenin_supply_chain_matches_hand_calculation() {
    // The chain of `via_and_thevenin_pad_match_closed_form`, with 0.5 A
    // injected into the bottom node and a 0.25 A tap on the grounded pad
    // node.  KCL of the four free nodes, scaled by 0.05, 0.1, 0.1 and
    // 0.25 ohm:
    //   2 v_src - v_top = 1
    //   3 v_top - 2 v_src - v_bot = 0
    //   3 v_bot - v_top - 2 v_tap = 0.05
    //   6 v_tap - 5 v_bot = -0.5
    // so v_src = 0.865 V, v_top = 0.73 V, v_bot = 0.46 V and v_tap = 0.3 V.
    let (source_volts, source_ohms, top_ohms, via_ohms, bottom_ohms, return_ohms) =
        (1.0, 0.05, 0.05, 0.10, 0.05, 0.25);
    let (tap_amps, injected_amps, pad_tap_amps) = (2.0, 0.5, 0.25);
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
    model.add_current_sink(bot, -injected_amps);
    model.add_current_sink(gnd, pad_tap_amps);

    // Against a 0.8 V nominal supply the source node lies above the
    // reference and takes a negative drop, while the grounded pad node
    // drops the whole nominal supply.
    let supply_volts = 0.8;
    let report = decoded_report(&model, supply_volts, model.node_count());
    assert_within(
        report.min_voltage.unwrap(),
        0.0,
        VOLTS_TOL,
        "minimum voltage",
    );
    assert_within(
        report.max_voltage.unwrap(),
        0.865,
        VOLTS_TOL,
        "maximum voltage",
    );
    assert_within(
        report.supply_current_a,
        tap_amps - injected_amps + pad_tap_amps,
        VOLTS_TOL,
        "supply current",
    );
    assert_drop(
        report.worst_drop.as_ref().unwrap(),
        supply_volts,
        4,
        "VSS[gnd]",
        0.0,
        800.0,
        100.0,
    );

    let expected = [
        (4, "VSS[gnd]", 0.0),
        (3, "M5[tap]", 0.3),
        (2, "M5[bot]", 0.46),
        (1, "M9[top]", 0.73),
        (0, "M9[src]", 0.865),
    ];
    assert_eq!(report.worst_drop_nodes.len(), expected.len());
    for (entry, (index, name, voltage)) in report.worst_drop_nodes.iter().zip(expected) {
        let drop_mv = (supply_volts - voltage) * 1e3;
        assert_drop(
            entry,
            supply_volts,
            index,
            name,
            voltage,
            drop_mv,
            drop_mv / supply_volts / 10.0,
        );
    }
    assert_ranked(&report);
}

#[test]
fn report_json_is_byte_identical_across_repeated_and_reconstructed_models() {
    let model = two_layer_mesh();
    let solution = model.solve(&SolveOptions::default()).expect("mesh solves");
    let json = |max_items: usize| {
        model
            .ir_drop_report(&solution, 1.0, max_items)
            .expect("the supply voltage is valid")
            .to_json()
    };
    assert_eq!(json(5), json(5));

    // A second construction mints new node identifiers; none may leak.
    let copy = two_layer_mesh();
    let copy_solution = copy.solve(&SolveOptions::default()).expect("mesh solves");
    let copy_json = copy
        .ir_drop_report(&copy_solution, 1.0, 5)
        .expect("the supply voltage is valid")
        .to_json();
    assert_eq!(json(5), copy_json);

    // An ideal pad holds the same voltage regardless of tap insertion order.
    // Both the positive-only and signed sums must serialize identically.
    let pad_report = |currents: [f64; 3]| {
        let mut model = Model::new();
        let pad = model.add_node("pad");
        model.add_ideal_pad(pad, 1.0);
        for current in currents {
            model.add_current_sink(pad, current);
        }
        decoded_report(&model, 1.0, 1)
    };
    for (currents, expected) in [([0.1, 0.2, 0.3], 0.6), ([0.1, 0.2, -0.3], 0.0)] {
        let report = pad_report(currents);
        let mut reversed = currents;
        reversed.reverse();
        assert_eq!(report.to_json(), pad_report(reversed).to_json());
        assert_within(
            report.supply_current_a,
            expected,
            VOLTS_TOL,
            "supply current",
        );
    }
}

#[test]
fn reordering_taps_preserves_the_worst_free_node_and_report_json() {
    let report = |taps_on_a: [f64; 2]| {
        let mut model = Model::new();
        for (name, taps) in [("a", taps_on_a), ("b", [0.1, 0.2])] {
            let node = model.add_node(name);
            model.add_thevenin_pad(node, 1.0, 1.0);
            for amps in taps {
                model.add_current_sink(node, amps);
            }
        }
        decoded_report(&model, 1.0, 1)
    };

    let forward = report([0.1, 0.2]);
    let reversed = report([0.2, 0.1]);
    assert_eq!(forward.to_json(), reversed.to_json());
    let worst = forward.worst_drop.as_ref().unwrap();
    assert_drop(worst, 1.0, 0, "a", 0.7, 300.0, 30.0);
    assert_eq!(
        forward.worst_drop_nodes.as_slice(),
        std::slice::from_ref(worst)
    );
}

#[test]
fn reordering_zero_volt_ideal_pads_preserves_report_json() {
    let report = |voltages: [f64; 2]| {
        let mut model = Model::new();
        let ground = model.add_node("ground");
        for volts in voltages {
            model.add_ideal_pad(ground, volts);
        }
        decoded_report(&model, 1.0, 1).to_json()
    };
    assert_eq!(report([0.0, -0.0]), report([-0.0, 0.0]));
}

#[test]
fn tied_drops_rank_by_node_index() {
    // One pad feeds three identical 0.1 ohm branches that each draw 1 A, so
    // all three far ends sit at 0.9 V, and a second pad has no drop at all.
    let mut model = Model::new();
    let pad = model.add_node("pad");
    let ends: Vec<NodeId> = (0..3).map(|k| model.add_node(format!("end{k}"))).collect();
    model.add_ideal_pad(pad, 1.0);
    for &end in &ends {
        model.add_segment(pad, end, 0.1);
        model.add_current_sink(end, 1.0);
    }
    let spare = model.add_node("spare");
    model.add_ideal_pad(spare, 1.0);

    let report = decoded_report(&model, 1.0, model.node_count());
    let ranked: Vec<usize> = report
        .worst_drop_nodes
        .iter()
        .map(|entry| entry.index)
        .collect();
    assert_eq!(ranked, [1, 2, 3, 0, 4]);
    assert_drop(
        &report.worst_drop_nodes[0],
        1.0,
        1,
        "end0",
        0.9,
        100.0,
        10.0,
    );
    assert_drop(&report.worst_drop_nodes[4], 1.0, 4, "spare", 1.0, 0.0, 0.0);
    assert_ranked(&report);
}

#[test]
fn worst_drop_list_is_bounded_without_touching_the_summary() {
    let model = two_layer_mesh();
    let node_count = model.node_count();
    let full = decoded_report(&model, 1.0, node_count);
    assert!(!full.truncated);
    assert_eq!(full.worst_drop_nodes.len(), node_count);
    assert_ranked(&full);

    let below = node_count - 1;
    for (max_items, listed, truncated) in [
        (0, 0, true),
        (1, 1, true),
        (below, below, true),
        (node_count, node_count, false),
        (node_count + 5, node_count, false),
    ] {
        let report = decoded_report(&model, 1.0, max_items);
        assert_eq!(report.max_items, max_items);
        assert_eq!(report.truncated, truncated, "max_items = {max_items}");
        assert_eq!(
            report.worst_drop_nodes.len(),
            listed,
            "max_items = {max_items}"
        );
        assert_eq!(
            report.worst_drop_nodes,
            full.worst_drop_nodes[..listed],
            "max_items = {max_items}"
        );
        assert_eq!(report.supply_volts, full.supply_volts);
        assert_eq!(report.node_count, full.node_count);
        assert_eq!(report.min_voltage, full.min_voltage);
        assert_eq!(report.max_voltage, full.max_voltage);
        assert_eq!(report.worst_drop, full.worst_drop);
        assert_eq!(report.supply_current_a, full.supply_current_a);
    }
}

#[test]
fn empty_solution_reports_an_empty_list_and_null_metrics() {
    let model = Model::new();
    let solution = model
        .solve(&SolveOptions::default())
        .expect("empty model solves");
    let report = model
        .ir_drop_report(&solution, 1.0, 10)
        .expect("the supply voltage is valid");
    assert_eq!(
        report.to_json(),
        r#"{"supply_volts":1.0,"node_count":0,"min_voltage":null,"max_voltage":null,"worst_drop":null,"supply_current_a":0.0,"max_items":10,"truncated":false,"worst_drop_nodes":[]}"#
    );
    assert_eq!(report.node_count, 0);
    assert_eq!(report.min_voltage, None);
    assert_eq!(report.max_voltage, None);
    assert_eq!(report.worst_drop, None);
    assert!(report.supply_current_a == 0.0);
    assert!(!report.truncated);
    assert!(report.worst_drop_nodes.is_empty());
}

#[test]
fn report_rejects_a_non_positive_or_non_finite_supply_voltage() {
    let (model, _, _) = grounded_grid();
    let solution = model.solve(&SolveOptions::default()).expect("grid solves");
    for supply_volts in [0.0, -0.0, -1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert_error(
            model
                .ir_drop_report(&solution, supply_volts, 4)
                .unwrap_err(),
            ReportError::InvalidSupplyVoltage { supply_volts },
        );
    }
    let error = model
        .ir_drop_report(&solution, 0.0, 4)
        .unwrap_err()
        .to_string();
    assert!(
        error.contains("finite and positive") && error.contains("0"),
        "{error}"
    );
}

#[test]
fn report_rejects_the_solution_of_another_model() {
    let (model, _, _) = grounded_grid();
    let solution = model.solve(&SolveOptions::default()).expect("grid solves");
    let (other, _, _) = grounded_grid();
    assert_error(
        other.ir_drop_report(&solution, 1.0, 4).unwrap_err(),
        ReportError::UnknownNode { index: 0 },
    );
    let error = other
        .ir_drop_report(&solution, 1.0, 4)
        .unwrap_err()
        .to_string();
    assert!(error.contains("index 0"), "{error}");
}

#[test]
fn report_rejects_metrics_that_are_not_finite() {
    // A pad at 1 V reported against the smallest positive nominal supply
    // overflows its percentage.
    let mut model = Model::new();
    let pad = model.add_node("pad");
    model.add_ideal_pad(pad, 1.0);
    let solution = model.solve(&SolveOptions::default()).expect("model solves");
    assert_error(
        model
            .ir_drop_report(&solution, f64::MIN_POSITIVE, 4)
            .unwrap_err(),
        ReportError::NonFinite { node: Some(0) },
    );
    let error = model
        .ir_drop_report(&solution, f64::MIN_POSITIVE, 4)
        .unwrap_err()
        .to_string();
    assert!(
        error.contains("not finite") && error.contains("index 0"),
        "{error}"
    );
}

#[test]
fn balanced_current_taps_cancel_exactly() {
    // Three +0.1 A and three -0.1 A taps on one node behind a huge Thevenin
    // resistance cancel exactly, so the node stays at the 0 V pad voltage.
    let mut model = Model::new();
    let x = model.add_node("x");
    model.add_thevenin_pad(x, 0.0, 1e12);
    for _ in 0..3 {
        model.add_current_sink(x, 0.1);
        model.add_current_sink(x, -0.1);
    }
    let solution = model.solve(&SolveOptions::default()).expect("solves");
    assert!(volts(&solution, x).abs() < 1e-12, "{}", volts(&solution, x));
    let report = model.ir_drop_report(&solution, 1.0, 1).expect("report");
    assert_eq!(report.supply_current_a, 0.0);
}

#[test]
fn large_opposing_current_taps_cancel_in_the_solver_and_report() {
    let large = 2.0_f64.powi(1023);
    // The intermediate sum of either sign alone overflows. Include an
    // unequal-magnitude case with a small nonzero residual as well.
    for (currents, expected) in [
        (vec![1e308, -1e308, 1e308, -1e308], 0.0),
        (vec![large, large, -1.5 * large, -0.5 * large, 0.25], 0.25),
        // Each pair cancels exactly, but their rounding errors dwarf the load.
        (vec![1e32, -1e32, 1e32, -1e32, 1e32, -1e32, 0.25], 0.25),
    ] {
        for ideal in [false, true] {
            let mut json = None;
            for reverse in [false, true] {
                let mut model = Model::new();
                let x = model.add_node("x");
                if ideal {
                    model.add_ideal_pad(x, 0.0);
                } else {
                    model.add_thevenin_pad(x, 0.0, 1.0);
                }
                let mut taps = currents.clone();
                if reverse {
                    taps.reverse();
                }
                for current in taps {
                    model.add_current_sink(x, current);
                }
                let solution = model.solve(&SolveOptions::default()).expect("solves");
                assert_eq!(volts(&solution, x), if ideal { 0.0 } else { -expected });
                let report = model.ir_drop_report(&solution, 1.0, 1).expect("report");
                assert_eq!(report.supply_current_a, expected);
                let encoded = report.to_json();
                if let Some(previous) = &json {
                    assert_eq!(&encoded, previous);
                }
                json = Some(encoded);
            }
        }
    }
}

#[test]
fn report_preserves_a_finite_current_at_the_floating_point_limit() {
    let step = 2.0_f64.powi(969);
    // The exact total is MAX, although rounding the partial sums in
    // magnitude order overflows on the final addition.
    let currents = [
        2.0_f64.powi(1021) + step,
        2.0_f64.powi(1021) + 2.0 * step,
        2.0_f64.powi(1022) - 5.0 * step,
        2.0_f64.powi(1023) - 2.0 * step,
    ];
    for sign in [-1.0, 1.0] {
        let mut model = Model::new();
        let pad = model.add_node("pad");
        model.add_ideal_pad(pad, 0.0);
        for current in currents {
            model.add_current_sink(pad, sign * current);
        }
        let report = decoded_report(&model, 1.0, 1);
        assert_eq!(report.supply_current_a, sign * f64::MAX);
    }
}

#[test]
fn unrepresentable_current_total_is_diagnosed() {
    for sign in [-1.0, 1.0] {
        let mut ideal = Model::new();
        let node = ideal.add_node("pad");
        ideal.add_ideal_pad(node, 0.0);
        ideal.add_current_sink(node, sign * f64::MAX);
        ideal.add_current_sink(node, sign * f64::MAX);
        let solution = ideal.solve(&SolveOptions::default()).expect("solves");
        assert_error(
            ideal.ir_drop_report(&solution, 1.0, 1).unwrap_err(),
            ReportError::NonFinite { node: None },
        );

        let mut thevenin = Model::new();
        let node = thevenin.add_node("pad");
        thevenin.add_thevenin_pad(node, 0.0, 1.0);
        thevenin.add_current_sink(node, sign * f64::MAX);
        thevenin.add_current_sink(node, sign * f64::MAX);
        assert_error(
            thevenin.solve(&SolveOptions::default()).unwrap_err(),
            SolveError::DegenerateSystem { row: 0 },
        );
    }
}

#[test]
fn worst_node_uses_unrounded_drop_when_millivolts_tie() {
    // Drops of 0.938 V and 0.9380000000000001 V both print as 938.0 mV; the
    // second pad has the larger drop and must be named worst.
    let mut model = Model::new();
    let a = model.add_node("A");
    let b = model.add_node("B");
    model.add_ideal_pad(a, 0.062);
    model.add_ideal_pad(b, 0.06199999999999999);
    let solution = model.solve(&SolveOptions::default()).expect("solves");
    let report = model.ir_drop_report(&solution, 1.0, 1).expect("report");
    let worst = report.worst_drop.as_ref().expect("worst node");
    assert_eq!(worst.index, b.index());
    assert_eq!(report.worst_drop_nodes[0].index, b.index());

    let full = model.ir_drop_report(&solution, 1.0, 2).expect("report");
    assert_eq!(
        full.worst_drop_nodes[0].drop_mv,
        full.worst_drop_nodes[1].drop_mv
    );
    assert_eq!(full.worst_drop_nodes[1].index, a.index());
    assert_ranked(&full);
}
