//! DC current recovery for comparisons at the resolution of a binary64 limit.

use num_rational::BigRational;
use num_traits::{Signed, ToPrimitive, Zero};

use super::{solve::FreeNodeSystem, CurrentsError, DcSolution, Model, Pad, SolveError};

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
    refined: Option<Refinement>,
}

impl<'a> SignoffCurrents<'a> {
    pub(crate) fn new(model: &'a Model, solution: &'a DcSolution) -> Result<Self, CurrentsError> {
        let currents = model.currents(solution)?;
        let mut amps = currents.branches;
        let bridges = model.recover_bridge_currents(&mut amps);
        // The L1 norm of the KCL residual bounds the current correction on
        // any one resistor (see Refinement). Include the residual of these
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

    pub(crate) fn magnitude(&mut self, index: usize, limit: f64) -> Result<f64, CurrentsError> {
        let amps = self.amps[index].abs();
        if self.bridges[index] || (amps.is_finite() && (amps - limit).abs() > self.uncertainty) {
            return Ok(amps);
        }
        let refined = match &mut self.refined {
            Some(refined) => refined,
            slot => slot.insert(
                Refinement::new(self.model, self.solution)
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

/// Higher-precision iterative refinement of the original nodal solution.
/// In the error network all voltage sources are grounded. A unit current
/// injection at a free node drives at most one ampere through any resistor:
/// cut the nodes at a potential between its endpoints, and all currents
/// crossing the cut flow in the same direction. By superposition the sum of
/// absolute nodal residuals bounds the error in *each* branch current.
struct Refinement {
    resistors: Vec<Resistor>,
    free: Vec<bool>,
    injection: Vec<BigRational>,
    voltage: Vec<BigRational>,
    residual: Vec<BigRational>,
    bound: BigRational,
    system: FreeNodeSystem,
    corrections: usize,
}

impl Refinement {
    fn new(model: &Model, solution: &DcSolution) -> Result<Self, SolveError> {
        let islands = model.unpowered_islands();
        if !islands.is_empty() {
            return Err(SolveError::Unpowered { islands });
        }
        let mut voltage: Vec<_> = solution.voltages().map(|(_, v)| exact(v)).collect();
        let mut fixed = vec![None; voltage.len()];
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
                Pad::Ideal { node, volts } => fixed[node.index()] = Some(volts),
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
                }
            }
        }
        let mut free: Vec<_> = fixed.iter().map(Option::is_none).collect();
        free.resize(voltage.len(), false);
        let mut injection = vec![BigRational::zero(); voltage.len()];
        for tap in model.current_taps() {
            if free[tap.node.index()] {
                injection[tap.node.index()] -= exact(tap.current);
            }
        }
        let system = FreeNodeSystem::assemble(model, &fixed)?;
        let mut result = Self {
            resistors,
            free,
            injection,
            voltage,
            residual: Vec::new(),
            bound: BigRational::zero(),
            system,
            corrections: 0,
        };
        result.update_residual();
        Ok(result)
    }

    // G v on free nodes, with zero rows at fixed potentials.
    fn product(&self, voltage: &[BigRational]) -> Vec<BigRational> {
        let mut out = vec![BigRational::zero(); voltage.len()];
        for edge in &self.resistors {
            let amps = edge.current(voltage);
            if self.free[edge.a] {
                out[edge.a] += &amps;
            }
            if self.free[edge.b] {
                out[edge.b] -= amps;
            }
        }
        out
    }

    fn update_residual(&mut self) {
        self.residual = self
            .injection
            .iter()
            .zip(self.product(&self.voltage))
            .map(|(i, gv)| i - gv)
            .collect();
        // n ||r||∞ bounds ||r||₁ without accumulating one rational with
        // a denominator spanning every resistance in the grid.
        let peak = self
            .residual
            .iter()
            .map(Signed::abs)
            .max()
            .unwrap_or_default();
        self.bound = peak * BigRational::from_integer(self.system.free_nodes.len().into());
    }

    fn branch_current(&mut self, index: usize) -> f64 {
        loop {
            let edge = &self.resistors[index];
            let center = edge.current(&self.voltage);
            if self.bound.is_zero() || (!self.free[edge.a] && !self.free[edge.b]) {
                return rounded(&center);
            }
            let low = rounded(&(&center - &self.bound));
            if low == rounded(&(&center + &self.bound)) {
                return low;
            }
            // Residuals are formed from the original elements, including
            // exact divisions by resistance. Round only the correction RHS
            // fed to the sparse solver, then accumulate its update exactly.
            if self.corrections < 3 {
                self.corrections += 1;
                // A binary scale keeps each updated voltage dyadic.
                let scale = exact(rounded(&self.bound).clamp(f64::from_bits(1), f64::MAX));
                let rhs: Vec<_> = self
                    .residual
                    .iter()
                    .map(|r| rounded(&(r / &scale)))
                    .collect();
                if let Ok(update) = self.system.correction(&rhs) {
                    for (&node, dv) in self.system.free_nodes.iter().zip(update) {
                        self.voltage[node] += exact(dv) * &scale;
                    }
                    self.update_residual();
                    continue;
                }
            }
            // An interval can permanently straddle a binary64 rounding
            // midpoint. Finish the SPD correction in rational arithmetic.
            self.finish_exact();
        }
    }

    fn finish_exact(&mut self) {
        let mut direction = self.residual.clone();
        let mut norm = dot(&self.residual, &self.residual);
        while !norm.is_zero() {
            let product = self.product(&direction);
            let step = &norm / dot(&direction, &product);
            for (v, d) in self.voltage.iter_mut().zip(&direction) {
                *v += &step * d;
            }
            for (r, gd) in self.residual.iter_mut().zip(product) {
                *r -= &step * gd;
            }
            let next = dot(&self.residual, &self.residual);
            let beta = &next / norm;
            for (d, r) in direction.iter_mut().zip(&self.residual) {
                *d = r + &beta * &*d;
            }
            norm = next;
        }
        self.bound = BigRational::zero();
    }
}

fn dot(a: &[BigRational], b: &[BigRational]) -> BigRational {
    a.iter().zip(b).map(|(a, b)| a * b).sum()
}
