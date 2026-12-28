//! DC current recovery for EM limits and hotspot ranking.

mod block;

use std::collections::BTreeMap;

use num_rational::BigRational;
use num_traits::{Signed, ToPrimitive, Zero};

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
        if let Some(bounds) = self.refined.as_ref().and_then(|mesh| mesh.bounds(index)) {
            return bounds;
        }
        if !amps.is_finite() || !self.uncertainty.is_finite() {
            return (0.0, f64::INFINITY);
        }
        (
            (amps - self.uncertainty).next_down().max(0.0),
            (amps + self.uncertainty).next_up(),
        )
    }

    /// Try sparse corrections while the current interval leaves the report
    /// undecided. Each correction updates the bounds for the whole block.
    pub(crate) fn refine_bounds(
        &mut self,
        index: usize,
        is_decided: impl Fn((f64, f64)) -> bool,
    ) -> Result<(f64, f64), CurrentsError> {
        if self.bridges[index] {
            return Ok(self.bounds(index));
        }
        Ok(self.mesh()?.refine_bounds(index, is_decided))
    }

    /// Resolve a magnitude still needed after all candidates were refined.
    pub(crate) fn exact_magnitude(&mut self, index: usize) -> Result<f64, CurrentsError> {
        if self.bridges[index] {
            return Ok(self.amps[index].abs());
        }
        Ok(self.mesh()?.exact_magnitude(index))
    }

    fn mesh(&mut self) -> Result<&mut Mesh, CurrentsError> {
        Ok(match &mut self.refined {
            Some(mesh) => mesh,
            slot => slot.insert(
                Mesh::new(self.model, self.solution)
                    .map_err(|source| CurrentsError::InvalidModel { source })?,
            ),
        })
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

    fn free_endpoint(&self, index: usize) -> Option<usize> {
        let edge = &self.resistors[index];
        [edge.a, edge.b].into_iter().find(|&node| self.free[node])
    }

    fn branch_block(&mut self, index: usize) -> Option<usize> {
        let node = self.free_endpoint(index)?;
        Some(self.block_of[node].unwrap_or_else(|| self.collect_block(node)))
    }

    fn bounds(&self, index: usize) -> Option<(f64, f64)> {
        let edge = &self.resistors[index];
        let Some(node) = self.free_endpoint(index) else {
            let magnitude = rounded(&edge.current(&self.voltage).abs());
            return Some((magnitude, magnitude));
        };
        Some(self.blocks[self.block_of[node]?].bounds(edge, &self.voltage))
    }

    fn refine_bounds(
        &mut self,
        index: usize,
        is_decided: impl Fn((f64, f64)) -> bool,
    ) -> (f64, f64) {
        let block = self.branch_block(index);
        loop {
            let bounds = self.bounds(index).expect("initialized branch bounds");
            if is_decided(bounds)
                || bounds.0 == bounds.1
                || !block.is_some_and(|i| self.blocks[i].try_correction(&mut self.voltage))
            {
                return bounds;
            }
        }
    }

    fn exact_magnitude(&mut self, index: usize) -> f64 {
        if let Some(block) = self.branch_block(index) {
            self.blocks[block].finish_exact(&mut self.voltage);
        }
        rounded(&self.resistors[index].current(&self.voltage).abs())
    }

    fn collect_block(&mut self, start: usize) -> usize {
        let block = self.blocks.len();
        let mut rows = BTreeMap::new();
        let mut flat = true;
        let mut boundary_node = None;
        let mut pending = vec![start];
        self.block_of[start] = Some(block);
        while let Some(node) = pending.pop() {
            let mut row = Row {
                diagonal: BigRational::zero(),
                neighbors: BTreeMap::new(),
                rhs: self.injection[node].clone(),
            };
            flat &= row.rhs.is_zero();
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
                    let boundary = *boundary_node.get_or_insert(other);
                    flat &= self.voltage[other] == self.voltage[boundary];
                    row.rhs += &edge.conductance * &self.voltage[other];
                }
            }
            rows.insert(node, row);
        }
        // With no free-node injection and equal boundary voltages, the
        // constant voltage solves the block exactly, even if the DC
        // solution held slightly unequal values from the iterative solve.
        if flat {
            let volts = self.voltage[boundary_node.expect("powered block")].clone();
            for &node in rows.keys() {
                self.voltage[node] = volts.clone();
            }
        }
        self.blocks.push(Block::new(rows, &self.voltage));
        block
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::em::{Basis, BranchSpec, Check, Geometry, LayerRule, Status};
    use crate::pdn::SolveOptions;

    fn check_passing_grid(tap: Option<f64>, horizontal_ohms: f64, idle_first: bool) {
        const SIDE: usize = 16;
        const LIMIT: f64 = 0.01;
        let mut model = Model::new();
        let nodes: Vec<_> = (0..SIDE * SIDE)
            .map(|i| model.add_node(i.to_string()))
            .collect();
        let mut horizontal = Vec::new();
        let mut vertical = Vec::new();
        for row in 0..SIDE {
            let left = row * SIDE;
            model.add_ideal_pad(nodes[left], 1.0);
            if let Some(amps) = tap {
                model.add_current_sink(nodes[left + SIDE - 1], amps);
            }
            for col in 1..SIDE {
                let node = left + col;
                horizontal.push((node - 1, node, horizontal_ohms));
                if row + 1 < SIDE {
                    vertical.push((node, node + SIDE, 1.0));
                }
            }
        }
        let first_idle = horizontal.len();
        horizontal.extend(vertical);
        if idle_first {
            horizontal[..=first_idle].rotate_right(1);
        }
        for (from, to, ohms) in horizontal {
            model.add_via(nodes[from], nodes[to], ohms);
        }
        let check = Check {
            supply_volts: 1.0,
            operating_k: 300.0,
            max_violations: 1,
            layers: BTreeMap::from([(
                "V1".to_owned(),
                LayerRule {
                    basis: Basis::Cut,
                    dc: LIMIT,
                    reference_k: 300.0,
                    activation_ev: 0.6,
                    exponent: 2.0,
                    rms: None,
                    peak: None,
                },
            )]),
        };
        let specs = vec![
            BranchSpec {
                layer: "V1".to_owned(),
                geometry: Geometry::Cuts(1),
                rms_a: None,
                peak_a: None,
            };
            model.branches().len()
        ];
        let solution = model.solve(&SolveOptions::default()).unwrap();
        block::ALLOW_EXACT_ELIMINATION.set(false);
        let report = check.analyze(&model, &solution, &specs).unwrap();
        block::ALLOW_EXACT_ELIMINATION.set(true);
        assert_eq!(report.status, Status::Pass);
        assert_eq!(report.total_violations, 0);
        assert_eq!(report.worst_em_ratio, Some(tap.unwrap_or(0.0) / LIMIT));
    }

    #[test]
    fn low_drop_grid_without_elimination() {
        // Identical taps give every horizontal edge the tap current and
        // every vertical edge zero, including the edge at (1, 17).
        check_passing_grid(Some(1e-6), 0.0001, false);
        check_passing_grid(Some(1e-6), 0.0001, true);
    }

    #[test]
    fn unloaded_grid_without_elimination() {
        check_passing_grid(None, 0.1, false);
    }

    #[test]
    fn unlisted_violations_without_elimination() {
        const SIDE: usize = 16;
        let mut model = Model::new();
        let nodes: Vec<_> = (0..SIDE * SIDE)
            .map(|i| model.add_node(i.to_string()))
            .collect();
        let mut vertical = Vec::new();
        let mut parallel = Vec::new();
        for row in 0..SIDE {
            let left = row * SIDE;
            model.add_ideal_pad(nodes[left], 1.0);
            model.add_current_sink(nodes[left + SIDE - 1], 0.0015625);
            for col in 1..SIDE {
                let node = left + col;
                let last = col == SIDE - 1;
                let ohms = if last { 3.0 } else { 0.0001 };
                model.add_via(nodes[node - 1], nodes[node], ohms);
                if last {
                    parallel.push((node - 1, node, 5.0));
                }
                if row + 1 < SIDE {
                    vertical.push((node, node + SIDE, 1.0));
                }
            }
        }
        for (from, to, ohms) in vertical.into_iter().chain(parallel) {
            model.add_via(nodes[from], nodes[to], ohms);
        }
        let mut check = Check {
            supply_volts: 1.0,
            operating_k: 300.0,
            max_violations: 0,
            layers: BTreeMap::from([(
                "V1".to_owned(),
                LayerRule {
                    basis: Basis::Cut,
                    dc: 0.0005,
                    reference_k: 300.0,
                    activation_ev: 0.6,
                    exponent: 2.0,
                    rms: None,
                    peak: None,
                },
            )]),
        };
        let specs = vec![
            BranchSpec {
                layer: "V1".to_owned(),
                geometry: Geometry::Cuts(1),
                rms_a: None,
                peak_a: None,
            };
            model.branches().len()
        ];
        let solution = model.solve(&SolveOptions::default()).unwrap();
        block::ALLOW_EXACT_ELIMINATION.set(false);
        for cap in [0, 1] {
            check.max_violations = cap;
            let report = check.analyze(&model, &solution, &specs).unwrap();
            assert_eq!(report.status, Status::Fail);
            assert_eq!(report.total_violations, 256);
            assert!(report.truncated);
            assert_eq!(report.worst_em_ratio, Some(3.125));
            assert_eq!(report.hotspots.len(), cap);
            if cap == 1 {
                assert_eq!(report.hotspots[0].branch_index, 0);
                assert_eq!(report.hotspots[0].current_a, 0.0015625);
            }
        }
        block::ALLOW_EXACT_ELIMINATION.set(true);
    }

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
        let (lower, upper) = mesh.refine_bounds(0, |_| false);
        assert!(lower < upper);
        assert_eq!(mesh.exact_magnitude(0), 0.0375_f64.next_up());
        // The 5-ohm via is exactly at a rounding midpoint. The internal
        // voltages have a factor of seven in the denominator, so dyadic
        // correction steps alone cannot bring the block residual to zero.
        let mid_voltage = exact(1.0) - exact(0.1) * exact(15.0) / exact(56.0);
        assert_eq!(mesh.voltage[left.index()], mid_voltage);
        assert_eq!(mesh.voltage[right.index()], mid_voltage);
        assert!(mesh.block_of[other.index()].is_none());
        assert_eq!(mesh.exact_magnitude(1), 0.25);
    }
}
