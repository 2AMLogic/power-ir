//! Iterative refinement and exact elimination on one connected set of free
//! nodes. In the error network every fixed voltage is grounded. A unit
//! injection drives at most one ampere through any resistor: across a cut
//! at a potential between its endpoints, all currents have the same sign.
//! By superposition the residual's L1 norm bounds every branch-current error.

use std::collections::{BTreeMap, BTreeSet};

use num_rational::BigRational;
use num_traits::{Signed, Zero};

use super::{exact, rounded, Resistor};
use crate::pdn::solve::FreeNodeSystem;

pub(super) struct Row {
    pub diagonal: BigRational,
    // G_ii V_i = rhs_i + sum(g_ij V_j), with positive mutual conductances.
    pub neighbors: BTreeMap<usize, BigRational>,
    pub rhs: BigRational,
}

pub(super) struct Block {
    rows: BTreeMap<usize, Row>,
    system: Option<FreeNodeSystem>,
    residual: Vec<BigRational>,
    bound: BigRational,
    corrections: usize,
}

impl Block {
    pub(super) fn new(rows: BTreeMap<usize, Row>, voltage: &[BigRational]) -> Self {
        let mut block = Self {
            rows,
            system: None,
            residual: Vec::new(),
            bound: BigRational::zero(),
            corrections: 0,
        };
        block.update_residual(voltage);
        block
    }

    fn update_residual(&mut self, voltage: &[BigRational]) {
        self.residual = self
            .rows
            .iter()
            .map(|(&node, row)| {
                let mut residual = &row.rhs - &row.diagonal * &voltage[node];
                for (&neighbor, g) in &row.neighbors {
                    residual += g * &voltage[neighbor];
                }
                residual
            })
            .collect();
        // n ||r||∞ bounds ||r||₁ without accumulating a denominator that
        // spans every resistance in the block.
        let peak = self
            .residual
            .iter()
            .map(Signed::abs)
            .max()
            .unwrap_or_default();
        self.bound = peak * BigRational::from_integer(self.rows.len().into());
    }

    pub(super) fn current(&mut self, edge: &Resistor, voltage: &mut [BigRational]) -> f64 {
        loop {
            let center = edge.current(voltage);
            if self.bound.is_zero() {
                return rounded(&center);
            }
            let low = rounded(&(&center - &self.bound));
            if low == rounded(&(&center + &self.bound)) {
                return low;
            }
            // A single unknown costs one exact division. In larger blocks
            // try sparse corrections first. At a rounding midpoint even an
            // arbitrarily small nonzero interval may need an exact solve.
            if self.rows.len() > 1 && self.corrections < 3 && self.correct(voltage) {
                self.corrections += 1;
            } else {
                self.finish_exact(voltage);
            }
        }
    }

    fn correction_system(&self) -> Option<FreeNodeSystem> {
        let nodes: Vec<_> = self.rows.keys().copied().collect();
        let local: BTreeMap<_, _> = nodes
            .iter()
            .enumerate()
            .map(|(i, &node)| (node, i))
            .collect();
        let matrix = self
            .rows
            .values()
            .enumerate()
            .map(|(i, row)| {
                let mut entries: Vec<_> = row
                    .neighbors
                    .iter()
                    .map(|(node, g)| (local[node], -rounded(g)))
                    .collect();
                entries.push((i, rounded(&row.diagonal)));
                entries
            })
            .collect();
        // If the double-precision matrix cannot represent the block, the
        // positive-definite rational equations are still available.
        FreeNodeSystem::from_rows(nodes, matrix, vec![Vec::new(); self.rows.len()]).ok()
    }

    fn correct(&mut self, voltage: &mut [BigRational]) -> bool {
        if self.system.is_none() {
            self.system = self.correction_system();
        }
        let Some(system) = &mut self.system else {
            return false;
        };
        // Round the scaled residual only for the sparse correction solver.
        // Accumulate the voltage update exactly before certifying it.
        let scale = exact(rounded(&self.bound).clamp(f64::from_bits(1), f64::MAX));
        let rhs = self
            .residual
            .iter()
            .map(|r| rounded(&(r / &scale)))
            .collect();
        let Ok(update) = system.correction(rhs) else {
            return false;
        };
        for (&node, dv) in system.free_nodes.iter().zip(update) {
            voltage[node] += exact(dv) * &scale;
        }
        self.update_residual(voltage);
        true
    }

    fn finish_exact(&mut self, voltage: &mut [BigRational]) {
        let mut rows = std::mem::take(&mut self.rows);
        // Eliminate the least-connected unknown first to limit fill. Each
        // pivot is positive because the grounded block is positive definite.
        let mut degrees: BTreeSet<_> = rows.iter().map(|(&i, r)| (r.neighbors.len(), i)).collect();
        let mut eliminated = Vec::with_capacity(rows.len());
        while let Some((_, pivot)) = degrees.pop_first() {
            let row = rows.remove(&pivot).expect("active pivot");
            for (&j, g) in &row.neighbors {
                let neighbor = rows.get_mut(&j).expect("active neighbor");
                degrees.remove(&(neighbor.neighbors.len(), j));
                neighbor.neighbors.remove(&pivot);
                // Substitute the pivot equation into its neighbor's KCL.
                let share = g / &row.diagonal;
                neighbor.rhs += &share * &row.rhs;
                neighbor.diagonal -= &share * g;
                for (&k, mutual) in &row.neighbors {
                    if k != j {
                        *neighbor.neighbors.entry(k).or_default() += &share * mutual;
                    }
                }
                degrees.insert((neighbor.neighbors.len(), j));
            }
            eliminated.push((pivot, row));
        }
        for (node, row) in eliminated.into_iter().rev() {
            let mut rhs = row.rhs;
            for (other, g) in row.neighbors {
                rhs += g * &voltage[other];
            }
            voltage[node] = rhs / row.diagonal;
        }
        self.bound = BigRational::zero();
        self.system = None;
        self.residual.clear();
    }
}
