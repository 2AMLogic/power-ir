//! DC current recovery for EM limits and hotspot ranking.

mod block;

use std::collections::BTreeMap;

use num_rational::BigRational;
use num_traits::{ToPrimitive, Zero};

use super::{CurrentsError, DcSolution, Model, Pad, SolveError};
use block::{Block, Row};

fn exact(value: f64) -> BigRational {
    BigRational::from_float(value).expect("validated finite PDN value")
}

fn rounded(value: &BigRational) -> f64 {
    value
        .to_f64()
        .expect("a rational rounds to a number or infinity")
}

pub(crate) struct SignoffCurrents<'a> {
    model: &'a Model,
    solution: &'a DcSolution,
    amps: Vec<f64>,
    bridges: Vec<bool>,
    uncertainty: f64,
    refined: Option<Mesh>,
}

impl<'a> SignoffCurrents<'a> {
    pub(crate) fn new(model: &'a Model, solution: &'a DcSolution) -> Result<Self, CurrentsError> {
        let currents = model.currents(solution)?;
        let mut amps = currents.branches;
        let bridges = model.recover_bridge_currents(&mut amps);
        // The L1 norm of the KCL residual bounds the current correction on
        // any one resistor (see block). Include the residual of these
        // voltages even when the caller supplied an old solution.
        let measured = currents.node_residuals.iter().map(|r| r.abs()).sum::<f64>();
        let terms = model.branches().len() + model.pads().len() + model.current_taps().len();
        let underflow = f64::MIN_POSITIVE * (terms as f64 + 1.0);
        let uncertainty = 2.0 * (currents.balance.current_tolerance + measured + underflow);
        Ok(Self {
            model,
            solution,
            amps,
            bridges,
            uncertainty,
            refined: None,
        })
    }

    /// Conservative bounds on the binary64 magnitude. These can exclude
    /// branches that cannot contribute to any reported value.
    pub(crate) fn bounds(&self, index: usize) -> (f64, f64) {
        let amps = self.amps[index].abs();
        if self.bridges[index] {
            return (amps, amps);
        }
        if !amps.is_finite() || !self.uncertainty.is_finite() {
            return (0.0, f64::INFINITY);
        }
        (
            (amps - self.uncertainty).next_down().max(0.0),
            (amps + self.uncertainty).next_up(),
        )
    }

    pub(crate) fn magnitude(&mut self, index: usize) -> Result<f64, CurrentsError> {
        if self.bridges[index] {
            return Ok(self.amps[index].abs());
        }
        let refined = match &mut self.refined {
            Some(refined) => refined,
            slot => slot.insert(
                Mesh::new(self.model, self.solution)
                    .map_err(|source| CurrentsError::InvalidModel { source })?,
            ),
        };
        Ok(refined.branch_current(index).abs())
    }
}

struct Resistor {
    a: usize,
    b: usize,
    conductance: BigRational,
}

impl Resistor {
    fn current(&self, voltage: &[BigRational]) -> BigRational {
        (&voltage[self.a] - &voltage[self.b]) * &self.conductance
    }
}

// Eliminating ideal-pad voltages separates the nodal equations into
// independent blocks. Discover each block on the first branch that needs it.
struct Mesh {
    resistors: Vec<Resistor>,
    free: Vec<bool>,
    incident: Vec<Vec<usize>>,
    injection: Vec<BigRational>,
    voltage: Vec<BigRational>,
    block_of: Vec<Option<usize>>,
    blocks: Vec<Block>,
}

impl Mesh {
    fn new(model: &Model, solution: &DcSolution) -> Result<Self, SolveError> {
        let islands = model.unpowered_islands();
        if !islands.is_empty() {
            return Err(SolveError::Unpowered { islands });
        }
        let mut voltage: Vec<_> = solution.voltages().map(|(_, v)| exact(v)).collect();
        let mut free = vec![true; voltage.len()];
        let mut resistors: Vec<_> = model
            .branches()
            .iter()
            .map(|br| Resistor {
                a: br.a.index(),
                b: br.b.index(),
                conductance: exact(br.resistance).recip(),
            })
            .collect();
        for &pad in model.pads() {
            match pad {
                Pad::Ideal { node, .. } => free[node.index()] = false,
                Pad::Thevenin {
                    node,
                    volts,
                    resistance,
                } => {
                    // The pad's series resistor ends at a fixed source node.
                    resistors.push(Resistor {
                        a: node.index(),
                        b: voltage.len(),
                        conductance: exact(resistance).recip(),
                    });
                    voltage.push(exact(volts));
                    free.push(false);
                }
            }
        }
        let mut injection = vec![BigRational::zero(); voltage.len()];
        for tap in model.current_taps() {
            if free[tap.node.index()] {
                injection[tap.node.index()] -= exact(tap.current);
            }
        }
        let mut incident = vec![Vec::new(); voltage.len()];
        for (index, edge) in resistors.iter().enumerate() {
            for node in [edge.a, edge.b] {
                if free[node] {
                    incident[node].push(index);
                }
            }
        }
        Ok(Self {
            resistors,
            free,
            incident,
            injection,
            block_of: vec![None; voltage.len()],
            voltage,
            blocks: Vec::new(),
        })
    }

    fn branch_current(&mut self, index: usize) -> f64 {
        let edge = &self.resistors[index];
        let Some(node) = [edge.a, edge.b].into_iter().find(|&node| self.free[node]) else {
            return rounded(&edge.current(&self.voltage));
        };
        let block = match self.block_of[node] {
            Some(block) => block,
            None => self.collect_block(node),
        };
        self.blocks[block].current(&self.resistors[index], &mut self.voltage)
    }

    fn collect_block(&mut self, start: usize) -> usize {
        let block = self.blocks.len();
        let mut rows = BTreeMap::new();
        let mut pending = vec![start];
        self.block_of[start] = Some(block);
        while let Some(node) = pending.pop() {
            let mut row = Row {
                diagonal: BigRational::zero(),
                neighbors: BTreeMap::new(),
                rhs: self.injection[node].clone(),
            };
            for &index in &self.incident[node] {
                let edge = &self.resistors[index];
                let other = if edge.a == node { edge.b } else { edge.a };
                row.diagonal += &edge.conductance;
                if self.free[other] {
                    *row.neighbors.entry(other).or_default() += &edge.conductance;
                    if self.block_of[other].is_none() {
                        self.block_of[other] = Some(block);
                        pending.push(other);
                    }
                } else {
                    row.rhs += &edge.conductance * &self.voltage[other];
                }
            }
            rows.insert(node, row);
        }
        self.blocks.push(Block::new(rows, &self.voltage));
        block
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pdn::SolveOptions;

    #[test]
    fn a_midpoint_current_refines_only_its_free_node_block() {
        let mut model = Model::new();
        let pad = model.add_node("pad");
        let load = model.add_node("load");
        let left = model.add_node("left");
        let right = model.add_node("right");
        let other = model.add_node("independent load");
        model
            .add_ideal_pad(pad, 1.0)
            .add_current_sink(load, 0.1)
            .add_current_sink(other, 0.25)
            .add_via(pad, load, 5.0)
            .add_via(pad, other, 1.0);
        // Each arm is (1 || 6) + (6 || 36) = 6 ohms. Their midpoints
        // are equipotential, so together the arms present exactly 3 ohms.
        for mid in [left, right] {
            model
                .add_via(pad, mid, 1.0)
                .add_via(pad, mid, 6.0)
                .add_via(mid, load, 6.0)
                .add_via(mid, load, 36.0);
        }
        model.add_via(left, right, 11.0);

        let solution = model.solve(&SolveOptions::default()).unwrap();
        let mut mesh = Mesh::new(&model, &solution).unwrap();
        assert_eq!(mesh.branch_current(0), 0.0375_f64.next_up());
        // The 5-ohm via is exactly at a rounding midpoint. The internal
        // voltages have a factor of seven in the denominator, so dyadic
        // correction steps alone cannot bring the block residual to zero.
        let mid_voltage = exact(1.0) - exact(0.1) * exact(15.0) / exact(56.0);
        assert_eq!(mesh.voltage[left.index()], mid_voltage);
        assert_eq!(mesh.voltage[right.index()], mid_voltage);
        assert!(mesh.block_of[other.index()].is_none());
        assert_eq!(mesh.branch_current(1), 0.25);
    }
}
