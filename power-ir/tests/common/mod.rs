//! Fixtures and an independent reference shared by the PDN integration tests.
//!
//! The reference solves a model by dense Gaussian elimination straight from
//! the model definition, so the solver under test is never compared against
//! its own arithmetic.

use power_ir::pdn::{Model, NodeId, Pad};

pub const SUPPLY_VOLTS: f64 = 1.0;

pub const LADDER_OHMS: [f64; 5] = [0.02, 0.05, 0.01, 0.1, 0.03];

pub const LADDER_AMPS: [f64; 5] = [0.1, 0.2, 0.4, 0.3, 0.5];

/// A 1 V pad at `rail0`, five segments and a sink at the far end of each.
/// Reversed segments are inserted from `b` to `a`.
pub fn ladder(reversed: bool) -> (Model, Vec<NodeId>) {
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

/// A Wheatstone bridge: A --R1-- B --R2-- D, A --R3-- C --R4-- D and R5
/// between B and C, with A at 1 V and D at 0 V. Returns the model and the
/// free nodes B and C. Reversed segments are inserted from `b` to `a`.
pub fn wheatstone(ohms: [f64; 5], reversed: bool) -> (Model, NodeId, NodeId) {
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
    (model, b, c)
}

/// Voltages of `model` from a dense Gaussian elimination with partial
/// pivoting, an independent reference for the conjugate-gradient solve.
pub fn dense_reference(model: &Model) -> Vec<f64> {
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
