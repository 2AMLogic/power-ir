//! Analytical checks for the currents recovered from a solved PDN.
//!
//! Every expected current and power is a closed-form value derived by hand, or
//! comes from an independent dense Gaussian-elimination reference, so the
//! calculation is never compared against its own arithmetic.

use power_ir::pdn::{
    Balance, Currents, CurrentsError, DcSolution, ElementKind, ElementRef, Field, Model, NodeId,
    Pad, PadCurrent, SolveError, SolveOptions,
};

/// Largest accepted relative error against a closed-form value. A zero
/// expectation is met by anything below this many amperes or watts.
const REL_TOL: f64 = 1e-9;

const SUPPLY_VOLTS: f64 = 1.0;

const LADDER_OHMS: [f64; 5] = [0.02, 0.05, 0.01, 0.1, 0.03];

const LADDER_AMPS: [f64; 5] = [0.1, 0.2, 0.4, 0.3, 0.5];

fn assert_rel(actual: f64, expected: f64, what: &str) {
    let error = (actual - expected).abs();
    let allowed = REL_TOL * if expected == 0.0 { 1.0 } else { expected.abs() };
    assert!(
        error <= allowed,
        "{what}: got {actual}, expected {expected} (error {error} above {allowed})"
    );
}

/// `assert_eq!` for errors: NaN never equals itself, so compare the Debug
/// rendering too.
fn assert_error(actual: &CurrentsError, expected: &CurrentsError) {
    let rendered = format!("{actual:?}");
    assert!(
        actual == expected || rendered == format!("{expected:?}"),
        "got {actual:?}, expected {expected:?}"
    );
}

fn solved(model: &Model) -> (DcSolution, Currents) {
    let solution = model.solve(&SolveOptions::default()).expect("model solves");
    let currents = model.currents(&solution).expect("currents are recovered");
    (solution, currents)
}

/// Checks both conservation identities and that no node residual exceeds the
/// current tolerance.
fn assert_conserves(currents: &Currents) {
    let balance = currents.balance;
    let current_error = (balance.pad_current - balance.tap_current).abs();
    let power_error =
        (balance.pad_power - balance.tap_power - balance.branch_loss - balance.thevenin_loss).abs();
    assert!(
        current_error <= balance.current_tolerance,
        "pads and taps differ by {current_error} A, above the tolerance {}",
        balance.current_tolerance
    );
    assert!(
        power_error <= balance.power_tolerance,
        "power balance is off by {power_error} W, above the tolerance {}",
        balance.power_tolerance
    );
    for (node, &residual) in currents.node_residuals.iter().enumerate() {
        assert!(
            residual.abs() <= balance.current_tolerance,
            "node {node} residual {residual} A exceeds the tolerance {}",
            balance.current_tolerance
        );
    }
    assert!(balance.conserves_current());
    assert!(balance.balances_power());
}

/// Checks the conservation identities of a solve at the default tolerance,
/// and that their tolerances are far below the currents and powers they
/// guard. The scales are gross sums, which also cover a network whose pads
/// deliver and sink as much as each other.
fn assert_conserved(currents: &Currents) {
    assert_conserves(currents);
    let balance = currents.balance;
    let current_scale: f64 = currents.branches.iter().map(|amps| amps.abs()).sum();
    let power_scale = balance.pad_power.abs()
        + balance.tap_power.abs()
        + balance.branch_loss
        + balance.thevenin_loss;
    assert!(
        balance.current_tolerance <= REL_TOL * current_scale,
        "current tolerance {} is not tight against {current_scale} A",
        balance.current_tolerance
    );
    assert!(
        balance.power_tolerance <= REL_TOL * power_scale,
        "power tolerance {} is not tight against {power_scale} W",
        balance.power_tolerance
    );
}

/// The ladder of `pdn_analytic.rs`: a 1 V pad at `rail0`, five segments and a
/// sink at the far end of each. Reversed segments are inserted from `b` to `a`.
fn ladder(reversed: bool) -> (Model, Vec<NodeId>) {
    let mut model = Model::new();
    let rail: Vec<NodeId> = (0..=LADDER_OHMS.len())
        .map(|k| model.add_node(format!("rail{k}")))
        .collect();
    model.add_ideal_pad(rail[0], SUPPLY_VOLTS);
    for (k, &ohms) in LADDER_OHMS.iter().enumerate() {
        let (a, b) = if reversed {
            (rail[k + 1], rail[k])
        } else {
            (rail[k], rail[k + 1])
        };
        model.add_segment(a, b, ohms);
    }
    for (k, &amps) in LADDER_AMPS.iter().enumerate() {
        model.add_current_sink(rail[k + 1], amps);
    }
    (model, rail)
}

/// The Wheatstone bridge of `pdn_analytic.rs`: A --R1-- B --R2-- D,
/// A --R3-- C --R4-- D and R5 between B and C, with A at 1 V and D at 0 V.
fn wheatstone(ohms: [f64; 5], reversed: bool) -> Model {
    let mut model = Model::new();
    let a = model.add_node("A");
    let b = model.add_node("B");
    let c = model.add_node("C");
    let d = model.add_node("D");
    model.add_ideal_pad(a, SUPPLY_VOLTS).add_ideal_pad(d, 0.0);
    let ends = [(a, b), (b, d), (a, c), (c, d), (b, c)];
    for (&(x, y), &r) in ends.iter().zip(&ohms) {
        if reversed {
            model.add_segment(y, x, r);
        } else {
            model.add_segment(x, y, r);
        }
    }
    model
}

/// Voltages of `model` from a dense Gaussian elimination with partial
/// pivoting, an independent reference for the conjugate-gradient solve.
fn dense_volts(model: &Model) -> Vec<f64> {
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
                a[i][i] += 1.0 / resistance;
                b[i] += volts / resistance;
            }
        }
    }
    for tap in model.current_taps() {
        b[tap.node.index()] -= tap.current;
    }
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

/// A two-layer 3x3 mesh: 0.2 ohm top segments, 0.3 ohm bottom segments and
/// 0.05 ohm vias at five of the nine positions. Two Thevenin pads feed the
/// top corners and four taps, one of them injecting, load the bottom layer,
/// so every ampere reaches its tap through a via.
fn two_layer_mesh() -> Model {
    let mut model = Model::new();
    let mut layer = |name: &str, ohms: f64| -> Vec<Vec<NodeId>> {
        let nodes: Vec<Vec<NodeId>> = (0..3)
            .map(|r| {
                (0..3)
                    .map(|c| model.add_node(format!("{name}[{r},{c}]")))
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
        nodes
    };
    let top = layer("M9", 0.2);
    let bottom = layer("M5", 0.3);
    for (r, c) in [(0, 0), (0, 2), (1, 1), (2, 0), (2, 2)] {
        model.add_via(top[r][c], bottom[r][c], 0.05);
    }
    model.add_thevenin_pad(top[0][0], 1.0, 0.1);
    model.add_thevenin_pad(top[2][2], 1.0, 0.2);
    model.add_current_sink(bottom[0][1], 0.3);
    model.add_current_sink(bottom[1][0], 0.5);
    model.add_current_sink(bottom[1][2], -0.2);
    model.add_current_sink(bottom[2][1], 0.4);
    model
}

#[test]
fn ladder_currents_match_closed_form_in_both_orientations() {
    let total: f64 = LADDER_AMPS.iter().sum();
    for reversed in [false, true] {
        let (model, rail) = ladder(reversed);
        let (_, currents) = solved(&model);
        let balance = currents.balance;
        let sign = if reversed { -1.0 } else { 1.0 };

        // Current through segment k is the sum of every sink downstream of
        // it, and node k sits at the supply minus the accumulated IR drop.
        let downstream: Vec<f64> = (0..LADDER_OHMS.len())
            .map(|k| LADDER_AMPS[k..].iter().sum())
            .collect();
        let mut volts = vec![SUPPLY_VOLTS];
        for k in 0..LADDER_OHMS.len() {
            volts.push(volts[k] - LADDER_OHMS[k] * downstream[k]);
        }

        assert_eq!(currents.branches.len(), LADDER_OHMS.len());
        for (k, &amps) in downstream.iter().enumerate() {
            assert_rel(currents.branches[k], sign * amps, &format!("segment {k}"));
        }
        assert_eq!(currents.pads.len(), 1);
        assert!(matches!(currents.pads[0], PadCurrent::Own { .. }));
        assert_rel(currents.pads[0].amps(), total, "pad current");

        assert_eq!(currents.node_residuals.len(), rail.len());
        assert_conserved(&currents);
        assert_rel(balance.tap_current, total, "tap current");
        assert_rel(balance.pad_power, SUPPLY_VOLTS * total, "pad power");
        let tap_power: f64 = LADDER_AMPS
            .iter()
            .zip(&volts[1..])
            .map(|(&amps, &v)| amps * v)
            .sum();
        let branch_loss: f64 = downstream
            .iter()
            .zip(LADDER_OHMS)
            .map(|(&amps, ohms)| amps * amps * ohms)
            .sum();
        assert_rel(balance.tap_power, tap_power, "tap power");
        assert_rel(balance.branch_loss, branch_loss, "branch loss");
        assert_rel(balance.thevenin_loss, 0.0, "Thevenin loss");
    }
}

#[test]
fn wheatstone_currents_match_closed_form_in_both_orientations() {
    // B and C are free:
    //   (g1 + g2 + g5) vB - g5 vC = g1
    //   -g5 vB + (g3 + g4 + g5) vC = g3
    // which Cramer's rule solves below; every branch current then follows
    // from Ohm's law.
    let ohms = [1.0, 2.0, 3.0, 4.0, 5.0];
    let [g1, g2, g3, g4, g5] = ohms.map(|r| 1.0 / r);
    let (m11, m12, m22) = (g1 + g2 + g5, -g5, g3 + g4 + g5);
    let det = m11 * m22 - m12 * m12;
    let v_b = (g1 * m22 - m12 * g3) / det;
    let v_c = (m11 * g3 - g1 * m12) / det;
    let expected = [
        (SUPPLY_VOLTS - v_b) * g1,
        v_b * g2,
        (SUPPLY_VOLTS - v_c) * g3,
        v_c * g4,
        (v_b - v_c) * g5,
    ];
    let loss: f64 = expected
        .iter()
        .zip(ohms)
        .map(|(&amps, r)| amps * amps * r)
        .sum();

    for reversed in [false, true] {
        let sign = if reversed { -1.0 } else { 1.0 };
        let model = wheatstone(ohms, reversed);
        let (_, currents) = solved(&model);
        let balance = currents.balance;

        assert_eq!(currents.branches.len(), 5);
        for (k, &amps) in expected.iter().enumerate() {
            assert_rel(currents.branches[k], sign * amps, &format!("branch {k}"));
        }

        // Pad A feeds both upper branches. Pad D, at 0 V, takes both lower
        // ones, so it sinks current and its delivered current is negative.
        assert_eq!(currents.pads.len(), 2);
        assert!(matches!(currents.pads[0], PadCurrent::Own { .. }));
        assert!(matches!(currents.pads[1], PadCurrent::Own { .. }));
        assert_rel(currents.pads[0].amps(), expected[0] + expected[2], "pad A");
        assert_rel(
            currents.pads[1].amps(),
            -(expected[1] + expected[3]),
            "pad D",
        );
        assert!(currents.pads[1].amps() < 0.0, "pad D sinks");

        assert_conserved(&currents);
        assert_rel(balance.tap_current, 0.0, "tap current");
        assert_rel(balance.tap_power, 0.0, "tap power");
        assert_rel(balance.pad_power, expected[0] + expected[2], "pad power");
        assert_rel(balance.branch_loss, loss, "branch loss");
    }

    // Balanced bridge: no current crosses R5, so each half carries 1 A from
    // A to D, split evenly between its two 1 ohm branches.
    let model = wheatstone([1.0; 5], false);
    let (_, currents) = solved(&model);
    for (k, &amps) in [0.5, 0.5, 0.5, 0.5, 0.0].iter().enumerate() {
        assert_rel(currents.branches[k], amps, &format!("balanced branch {k}"));
    }
    assert_rel(currents.pads[0].amps(), 1.0, "balanced pad A");
    assert_rel(currents.pads[1].amps(), -1.0, "balanced pad D");
    assert_conserved(&currents);
}

#[test]
fn ideal_and_thevenin_pads_match_a_hand_calculation() {
    // A 1 V ideal pad on `a` and a Thevenin pad on `b`, `emf` V behind 0.1
    // ohm, joined by a 0.2 ohm segment that a tap at `b` loads:
    //   (v_b - 1) / 0.2 + (v_b - emf) / 0.1 + tap = 0
    // The lower Thevenin pad sinks what the ideal pad pushes into it; the
    // higher one drives the segment the other way, so the ideal pad sinks.
    let (branch_ohms, series_ohms) = (0.2, 0.1);
    let (g_branch, g_series) = (1.0 / branch_ohms, 1.0 / series_ohms);
    for (emf, tap) in [(0.8, 0.5), (0.8, -0.25), (1.2, 0.5), (1.2, -0.25)] {
        for reversed in [false, true] {
            let sign = if reversed { -1.0 } else { 1.0 };
            let v_b = (SUPPLY_VOLTS * g_branch + emf * g_series - tap) / (g_branch + g_series);
            let i_branch = (SUPPLY_VOLTS - v_b) * g_branch;
            let i_thevenin = (emf - v_b) * g_series;
            assert!(
                (i_branch + i_thevenin - tap).abs() < 1e-12,
                "the taps draw what the pads deliver"
            );

            let mut model = Model::new();
            let a = model.add_node("a");
            let b = model.add_node("b");
            model
                .add_ideal_pad(a, SUPPLY_VOLTS)
                .add_thevenin_pad(b, emf, series_ohms);
            if reversed {
                model.add_segment(b, a, branch_ohms);
            } else {
                model.add_segment(a, b, branch_ohms);
            }
            model.add_current_sink(b, tap);

            let (_, currents) = solved(&model);
            let balance = currents.balance;
            assert_eq!(currents.branches.len(), 1);
            assert_rel(currents.branches[0], sign * i_branch, "segment");
            assert_eq!(currents.pads.len(), 2);
            assert!(matches!(currents.pads[0], PadCurrent::Own { .. }));
            assert!(matches!(currents.pads[1], PadCurrent::Own { .. }));
            // The ideal pad feeds the segment on its own.
            assert_rel(currents.pads[0].amps(), i_branch, "ideal pad");
            assert_rel(currents.pads[1].amps(), i_thevenin, "Thevenin pad");
            if emf < SUPPLY_VOLTS {
                assert!(i_thevenin < 0.0, "the lower Thevenin pad sinks");
            } else {
                assert!(i_branch < 0.0, "the ideal pad sinks");
            }
            assert_conserved(&currents);
            assert_rel(balance.tap_current, tap, "tap current");
            assert_rel(
                balance.pad_power,
                SUPPLY_VOLTS * i_branch + emf * i_thevenin,
                "pad power",
            );
            assert_rel(balance.tap_power, v_b * tap, "tap power");
            assert_rel(
                balance.branch_loss,
                i_branch * i_branch * branch_ohms,
                "branch loss",
            );
            assert_rel(
                balance.thevenin_loss,
                i_thevenin * i_thevenin * series_ohms,
                "Thevenin loss",
            );
        }
    }
}

#[test]
fn tap_on_an_ideal_pad_node_counts_toward_its_pad() {
    // The pad node draws 0.3 A of its own and feeds 0.6 A through a 1 ohm
    // segment to a second tap, so its pad delivers 0.9 A.
    let (own, far, ohms) = (0.3, 0.6, 1.0);
    let mut model = Model::new();
    let pad = model.add_node("pad");
    let load = model.add_node("load");
    model
        .add_ideal_pad(pad, SUPPLY_VOLTS)
        .add_segment(pad, load, ohms)
        .add_current_sink(pad, own)
        .add_current_sink(load, far);
    let (_, currents) = solved(&model);
    let balance = currents.balance;

    assert_rel(currents.branches[0], far, "segment");
    assert_eq!(currents.pads.len(), 1);
    assert!(matches!(currents.pads[0], PadCurrent::Own { .. }));
    assert_rel(currents.pads[0].amps(), own + far, "pad current");
    // The pad node's residual is zero by construction: its pad absorbs the tap.
    assert_eq!(currents.node_residuals[pad.index()], 0.0);
    assert_conserved(&currents);
    assert_rel(balance.tap_current, own + far, "tap current");
    assert_rel(
        balance.tap_power,
        SUPPLY_VOLTS * own + (SUPPLY_VOLTS - far * ohms) * far,
        "tap power",
    );
    assert_rel(balance.branch_loss, far * far * ohms, "branch loss");
}

#[test]
fn two_ideal_pads_on_one_node_report_one_combined_current() {
    // `pair` carries two ideal pads and feeds the load through 0.5 ohm while
    // `single`, with one ideal pad, feeds it through 1 ohm: the parallel
    // 1/3 ohm drops 1/3 V under the 1 A tap, so `pair` delivers 2/3 A and
    // `single` 1/3 A. A 1.1 V Thevenin pad on `pair` pushes 1 A into the
    // 1 V node, which leaves the ideal pair sinking 1/3 A together.
    let mut model = Model::new();
    let pair = model.add_node("pair");
    let single = model.add_node("single");
    let load = model.add_node("load");
    model
        .add_ideal_pad(pair, SUPPLY_VOLTS)
        .add_ideal_pad(pair, SUPPLY_VOLTS)
        .add_thevenin_pad(pair, 1.1, 0.1)
        .add_ideal_pad(single, SUPPLY_VOLTS)
        .add_segment(pair, load, 0.5)
        .add_segment(single, load, 1.0)
        .add_current_sink(load, 1.0);
    let (_, currents) = solved(&model);
    let balance = currents.balance;

    assert_eq!(currents.branches.len(), 2);
    assert_rel(currents.branches[0], 2.0 / 3.0, "segment pair-load");
    assert_rel(currents.branches[1], 1.0 / 3.0, "segment single-load");
    assert_eq!(currents.pads.len(), 4);
    for pad in &currents.pads[..2] {
        assert!(
            matches!(pad, PadCurrent::Shared { pads: 2, .. }),
            "the ideal pair reports one combined current, got {pad:?}"
        );
        assert_rel(pad.amps(), 2.0 / 3.0 - 1.0, "combined current of the pair");
    }
    assert_eq!(currents.pads[0].amps(), currents.pads[1].amps());
    assert!(
        currents.pads[0].amps() < 0.0,
        "the ideal pair sinks together"
    );
    assert!(matches!(currents.pads[2], PadCurrent::Own { .. }));
    assert!(matches!(currents.pads[3], PadCurrent::Own { .. }));
    assert_rel(
        currents.pads[2].amps(),
        1.0,
        "Thevenin pad on the pair node",
    );
    assert_rel(currents.pads[3].amps(), 1.0 / 3.0, "single ideal pad");
    // Summing the pad entries would count the pair's current twice.
    assert_rel(balance.pad_current, 1.0, "pad current");
    assert_conserved(&currents);
    assert_rel(balance.thevenin_loss, 1.0 * 1.0 * 0.1, "Thevenin loss");
}

#[test]
fn two_layer_mesh_currents_match_a_dense_reference_and_conserve() {
    let model = two_layer_mesh();
    let (solution, currents) = solved(&model);
    let balance = currents.balance;
    let reference = dense_volts(&model);
    let tap_total = 0.3 + 0.5 - 0.2 + 0.4;

    // Every branch and pad current is Ohm's law over two voltages from an
    // independent solve.
    assert_eq!(currents.branches.len(), model.branches().len());
    for (k, branch) in model.branches().iter().enumerate() {
        let expected =
            (reference[branch.a.index()] - reference[branch.b.index()]) / branch.resistance;
        assert_rel(currents.branches[k], expected, &format!("branch {k}"));
    }
    assert_eq!(currents.pads.len(), 2);
    let mut thevenin_loss = 0.0;
    for (k, pad) in model.pads().iter().enumerate() {
        let Pad::Thevenin {
            node,
            volts,
            resistance,
        } = *pad
        else {
            panic!("the mesh pads are Thevenin pads");
        };
        let expected = (volts - reference[node.index()]) / resistance;
        assert_rel(currents.pads[k].amps(), expected, &format!("pad {k}"));
        thevenin_loss += expected * expected * resistance;
    }
    assert_rel(balance.tap_current, tap_total, "tap current");
    let loss: f64 = model
        .branches()
        .iter()
        .zip(&currents.branches)
        .map(|(branch, &amps)| amps * amps * branch.resistance)
        .sum();
    assert_rel(balance.branch_loss, loss, "branch loss");
    assert_rel(balance.thevenin_loss, thevenin_loss, "Thevenin loss");
    assert_conserved(&currents);

    // Each tolerance starts at the solver's residual norm widened by the
    // square root of the 18 free nodes, the power one scaled by the largest
    // node voltage; only the rounding allowance is added to that.
    let residual_bound = (model.node_count() as f64).sqrt() * solution.residual_norm();
    let volts_max = solution
        .voltages()
        .map(|(_, volts)| volts.abs())
        .fold(0.0, f64::max);
    assert!(balance.current_tolerance >= residual_bound);
    assert!(balance.power_tolerance >= volts_max * residual_bound);
}

#[test]
fn conservation_tolerance_tracks_the_solver_residual() {
    // The tolerance is the solver's residual norm widened by the square root
    // of the free-node count, so a loose solve widens it and both solves
    // still conserve within it.
    let model = two_layer_mesh();
    let (tight_solution, tight) = solved(&model);
    let loose_options = SolveOptions {
        tolerance: 1e-6,
        ..SolveOptions::default()
    };
    let loose_solution = model.solve(&loose_options).unwrap();
    let loose = model.currents(&loose_solution).unwrap();
    assert_conserves(&tight);
    assert_conserves(&loose);
    assert_conserved(&tight);
    assert!(
        loose_solution.residual_norm() > 1e3 * tight_solution.residual_norm(),
        "loose {} vs tight {}",
        loose_solution.residual_norm(),
        tight_solution.residual_norm()
    );
    assert!(
        loose.balance.current_tolerance > 1e3 * tight.balance.current_tolerance,
        "loose {} vs tight {}",
        loose.balance.current_tolerance,
        tight.balance.current_tolerance
    );
    assert!(
        loose.balance.power_tolerance > 1e3 * tight.balance.power_tolerance,
        "loose {} vs tight {}",
        loose.balance.power_tolerance,
        tight.balance.power_tolerance
    );
}

#[test]
fn solution_of_another_model_is_refused() {
    let mut model = Model::new();
    let a = model.add_node("a");
    let b = model.add_node("b");
    model
        .add_ideal_pad(a, SUPPLY_VOLTS)
        .add_segment(a, b, 1.0)
        .add_current_sink(b, 0.5);
    let solution = model.solve(&SolveOptions::default()).unwrap();

    // An unchanged clone shares every node identifier and accepts it.
    assert_eq!(model.clone().currents(&solution), model.currents(&solution));

    // Same node count, other identifiers.
    let mut twin = Model::new();
    twin.add_node("a");
    twin.add_node("b");
    let error = twin.currents(&solution).unwrap_err();
    assert_error(&error, &CurrentsError::ForeignNode { position: 0 });
    assert!(error.to_string().contains("position 0"), "{error}");

    // A node added to a clone makes the counts differ.
    let mut larger = model.clone();
    larger.add_node("c");
    let error = larger.currents(&solution).unwrap_err();
    assert_error(
        &error,
        &CurrentsError::NodeCount {
            solution_nodes: 2,
            node_count: 3,
        },
    );
    let text = error.to_string();
    assert!(
        text.contains("2 node(s)") && text.contains("has 3"),
        "{text}"
    );

    // Clones share the nodes they were cloned with, so the solution of one
    // is refused by the other only at a node each added on its own.
    let mut original = model.clone();
    let mut copy = model.clone();
    let own = original.add_node("original");
    original.add_segment(b, own, 1.0);
    copy.add_node("copy");
    let solution = original.solve(&SolveOptions::default()).unwrap();
    assert_error(
        &copy.currents(&solution).unwrap_err(),
        &CurrentsError::ForeignNode { position: 2 },
    );
    assert!(original.currents(&solution).is_ok());
}

#[test]
fn added_ideal_pad_must_match_the_stored_voltage() {
    let mut model = Model::new();
    let supply = model.add_node("supply");
    let load = model.add_node("load");
    model
        .add_ideal_pad(supply, 1.0)
        .add_segment(supply, load, 1.0)
        .add_current_sink(load, 0.25);
    let solution = model.solve(&SolveOptions::default()).unwrap();
    assert_eq!(solution.voltage(load), Some(0.75));

    let mut matching = model.clone();
    matching.add_ideal_pad(load, 0.75);
    let currents = matching.currents(&solution).unwrap();
    assert_eq!(currents.branches, [0.25]);
    assert_eq!(currents.pads[1].amps(), 0.0);
    assert_conserves(&currents);

    model.add_ideal_pad(load, 1.0);
    let error = model.currents(&solution).unwrap_err();
    assert_eq!(
        error,
        CurrentsError::IdealPadVoltage {
            node: load,
            solution_volts: 0.75,
            pad_volts: 1.0,
        }
    );
    assert!(error.to_string().contains("0.75 V"), "{error}");
    let (_, fresh) = solved(&model);
    assert_eq!(fresh.branches, [0.0]);
    assert_eq!(fresh.pads[0].amps(), 0.0);
    assert_eq!(fresh.pads[1].amps(), 0.25);
}

#[test]
fn zero_current_at_extreme_resistances_has_finite_tolerances() {
    // The first pair overflows (|Va| + |Vb|) / R, the second the voltage
    // sum itself. In the third, scaling the voltages first would underflow.
    for (volts, ohms) in [(1.0, 1e-308), (1e308, 1e308), (1e-310, 1e-310)] {
        let mut model = Model::new();
        let a = model.add_node("a");
        model.add_ideal_pad(a, volts);
        let mut thevenin = model.clone();
        thevenin.add_thevenin_pad(a, volts, ohms);
        let b = model.add_node("b");
        model.add_ideal_pad(b, volts).add_segment(a, b, ohms);

        for network in [model, thevenin] {
            let (_, currents) = solved(&network);
            let balance = currents.balance;
            assert_eq!(balance.pad_current, 0.0);
            assert_eq!(balance.pad_power, 0.0);
            assert!(balance.current_tolerance.is_finite() && balance.current_tolerance > 0.0);
            assert!(balance.power_tolerance.is_finite());
            assert_conserves(&currents);
        }
    }
}

#[test]
fn cancelling_tap_powers_have_a_finite_rounding_allowance() {
    let mut model = Model::new();
    let pad = model.add_node("pad");
    model
        .add_ideal_pad(pad, 1e100)
        .add_current_sink(pad, 1e208)
        .add_current_sink(pad, -1e208);
    let (_, currents) = solved(&model);
    assert_eq!(currents.balance.tap_power, 0.0);
    assert!(currents.balance.power_tolerance.is_finite());
    assert_conserves(&currents);
}

#[test]
fn opposite_node_residuals_can_cancel_in_both_balances() {
    let mut model = Model::new();
    let supply = model.add_node("supply");
    let a = model.add_node("a");
    let b = model.add_node("b");
    model
        .add_ideal_pad(supply, 1.0)
        .add_segment(supply, a, 1.0)
        .add_segment(supply, b, 1.0);
    let solution = model.solve(&SolveOptions::default()).unwrap();

    model.add_current_sink(a, 0.25).add_current_sink(b, -0.25);
    let currents = model.currents(&solution).unwrap();
    assert_eq!(currents.node_residuals, [0.0, 0.25, -0.25]);
    assert!(currents.balance.conserves_current());
    assert!(currents.balance.balances_power());
}

#[test]
fn element_added_after_the_solve_is_validated() {
    let (mut model, rail) = ladder(false);
    let solution = model.solve(&SolveOptions::default()).unwrap();
    model.add_segment(rail[1], rail[3], f64::NAN);
    let error = model.currents(&solution).unwrap_err();
    assert_error(
        &error,
        &CurrentsError::InvalidModel {
            source: SolveError::InvalidValue {
                element: ElementRef {
                    kind: ElementKind::Segment,
                    index: LADDER_OHMS.len(),
                },
                field: Field::Resistance,
                value: f64::NAN,
            },
        },
    );
    let text = error.to_string();
    assert!(
        text.contains("segment #5") && text.contains("resistance"),
        "{text}"
    );
}

#[test]
fn solution_of_a_mutated_model_is_not_refused_but_breaks_the_balance() {
    // A solution records node identifiers only, so a tap added after the
    // solve leaves it matching the model. The old voltages then fail KCL at
    // the tapped node by exactly the added current.
    let (mut model, rail) = ladder(false);
    let solution = model.solve(&SolveOptions::default()).unwrap();
    let added = 0.75;
    model.add_current_sink(rail[3], added);
    let currents = model.currents(&solution).unwrap();
    let balance = currents.balance;
    let total: f64 = LADDER_AMPS.iter().sum();
    assert_rel(balance.pad_current, total, "pad current");
    assert_rel(balance.tap_current, total + added, "tap current");
    assert_rel(
        balance.tap_current - balance.pad_current,
        added,
        "current mismatch",
    );
    assert_rel(currents.node_residuals[rail[3].index()], added, "residual");
    assert!(!balance.conserves_current());
    assert!(!balance.balances_power());
}

#[test]
fn empty_model_returns_empty_currents() {
    let model = Model::new();
    let (solution, currents) = solved(&model);
    assert!(currents.branches.is_empty());
    assert!(currents.pads.is_empty());
    assert!(currents.node_residuals.is_empty());
    assert_eq!(
        currents.balance,
        Balance {
            pad_current: 0.0,
            tap_current: 0.0,
            current_tolerance: 0.0,
            pad_power: 0.0,
            tap_power: 0.0,
            branch_loss: 0.0,
            thevenin_loss: 0.0,
            power_tolerance: 0.0,
        }
    );
    assert!(currents.balance.conserves_current());
    assert!(currents.balance.balances_power());
    assert_eq!(solution.voltages().count(), 0);
}
