//! Branch, pad and node currents recovered from a solved DC PDN, with the
//! conservation and power-balance checks they make possible.
//!
//! [`Model::currents`] takes a [`Model`] and the [`DcSolution`] of its solve.
//! A branch carries `(v_a - v_b) / R` from `a` to `b` and a Thevenin pad
//! delivers `(V - v_node) / R` into the network, while an ideal pad delivers
//! whatever Kirchhoff's current law leaves at its node. Summed over the
//! network, the taps draw what the pads deliver plus the residuals of the
//! nodes without an ideal pad, and the power the pads deliver is the power
//! the taps draw plus the heat lost in the branches and in the Thevenin
//! resistances. A [`Balance`] compares these network totals. Inspect
//! [`Currents::node_residuals`] to check current conservation at each node.

use std::fmt;

use super::{DcSolution, ExactSum, Model, NodeId, Pad, SolveError};

/// Relative rounding allowance used in the tolerances of a [`Balance`].
/// The allowance covers, with room to spare, the error of
/// the compensated sums here and of the plain sums the solver evaluates its
/// residual with, which grows with the number of terms at a node.
const ROUNDING: f64 = 16.0 * f64::EPSILON;

/// Rounding allowance for the two voltage terms in a resistive current.
/// Scale before adding or dividing large terms. For small resistances,
/// scaling the divisor also preserves voltages too small to scale directly.
pub(super) fn resistive_roundoff(a: f64, b: f64, resistance: f64) -> f64 {
    if resistance < 1.0 {
        let scaled_resistance = resistance / ROUNDING;
        a.abs() / scaled_resistance + b.abs() / scaled_resistance
    } else {
        (ROUNDING * a.abs()) / resistance + (ROUNDING * b.abs()) / resistance
    }
}

/// A running sum that carries the rounding error of each addition in a second
/// accumulator (Neumaier, 1974). The error of the finished sum stays near
/// `2^-53` times the summed magnitudes, whatever the number and the order of
/// the terms.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub(crate) struct Sum {
    value: f64,
    lost: f64,
}

impl From<f64> for Sum {
    fn from(value: f64) -> Self {
        Self { value, lost: 0.0 }
    }
}

impl Sum {
    /// Apply a correction and renormalize both terms. This preserves even a
    /// sub-ulp voltage drop when the absolute rail voltage rounds back to 1 V.
    pub(super) fn shifted(mut self, correction: f64) -> Self {
        self.push(correction);
        let mut normalized = Self::from(self.value);
        normalized.push(self.lost);
        normalized
    }

    /// Difference of two compensated values, subtracting their leading terms
    /// before rounding either voltage to a single number.
    pub(super) fn difference(self, other: Self) -> f64 {
        (self.value - other.value) + (self.lost - other.lost)
    }

    pub(crate) fn push(&mut self, term: f64) {
        let next = self.value + term;
        self.lost += if self.value.abs() >= term.abs() {
            (self.value - next) + term
        } else {
            (term - next) + self.value
        };
        self.value = next;
    }

    pub(crate) fn total(self) -> f64 {
        self.value + self.lost
    }
}

/// What one supply pad delivers into the network.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum PadCurrent {
    /// The pad delivers `amps` into the network on its own: a Thevenin pad,
    /// or the only ideal pad on its node.
    Own {
        /// Current in amperes; negative when the pad sinks current.
        amps: f64,
    },
    /// An ideal pad that shares its node with other ideal pads. The network
    /// fixes only what they deliver together, so `amps` is that combined
    /// current and each of the `pads` ideal pads on the node reports it.
    Shared {
        /// Combined current in amperes; negative when the pads sink together.
        amps: f64,
        /// How many ideal pads share the node.
        pads: usize,
    },
}

impl PadCurrent {
    /// The current in amperes: the pad's own, or the combined current of the
    /// ideal pads on its node.
    pub fn amps(self) -> f64 {
        match self {
            Self::Own { amps } | Self::Shared { amps, .. } => amps,
        }
    }
}

/// The current totals and the power balance of a solved PDN.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Balance {
    /// What every pad delivers into the network, in amperes. Ideal pads that
    /// share a node are counted once, through their combined current.
    pub pad_current: f64,
    /// What every tap draws, in amperes.
    pub tap_current: f64,
    /// Largest `|pad_current - tap_current|` the residual the solver reports
    /// can explain, in amperes: the residual norm times the square root of the
    /// number of nodes without an ideal pad, plus a rounding allowance.
    pub current_tolerance: f64,
    /// Power the pads deliver, in watts: the open-circuit voltage of a
    /// Thevenin pad and the node voltage of an ideal one, times the current
    /// it delivers.
    pub pad_power: f64,
    /// Power the taps draw, in watts: node voltage times drawn current.
    pub tap_power: f64,
    /// Power dissipated in the segments and vias, in watts.
    pub branch_loss: f64,
    /// Power dissipated in the series resistances of the Thevenin pads, in
    /// watts.
    pub thevenin_loss: f64,
    /// Largest `|pad_power - tap_power - branch_loss - thevenin_loss|` the
    /// residual the solver reports can explain, in watts: the largest node
    /// voltage times the residual bound behind `current_tolerance`, plus a
    /// rounding allowance.
    pub power_tolerance: f64,
}

impl Balance {
    /// Whether the pads and the taps agree on the total current to within
    /// `current_tolerance`.
    pub fn conserves_current(&self) -> bool {
        (self.pad_current - self.tap_current).abs() <= self.current_tolerance
    }

    /// Whether the pads deliver the power the taps draw and the resistances
    /// dissipate, to within `power_tolerance`.
    pub fn balances_power(&self) -> bool {
        (self.pad_power - self.tap_power - self.branch_loss - self.thevenin_loss).abs()
            <= self.power_tolerance
    }
}

/// The currents of a solved DC PDN.
#[derive(Debug, Clone, PartialEq)]
pub struct Currents {
    /// Signed current of every segment and via, in the order of
    /// [`Model::branches`], in amperes: positive from `a` to `b`.
    pub branches: Vec<f64>,
    /// What every pad delivers, in the order of [`Model::pads`].
    pub pads: Vec<PadCurrent>,
    /// Current-conservation residual of every node, in the order of
    /// [`Model::nodes`], in amperes: the current leaving it through branches
    /// and taps minus what the pads deliver into it. A node an ideal pad
    /// holds always reports zero, since its pad takes whatever remains; every
    /// other node reports a value below `balance.current_tolerance` when the
    /// voltages solve the model.
    pub node_residuals: Vec<f64>,
    /// The current totals and the power balance.
    pub balance: Balance,
}

/// Why the currents of a solved PDN could not be recovered.
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub enum CurrentsError {
    /// The solution holds a different number of nodes than the model.
    NodeCount {
        /// How many nodes the solution holds.
        solution_nodes: usize,
        /// How many nodes the model has.
        node_count: usize,
    },
    /// The node at some position of the solution is not the model's node at
    /// that position.
    ForeignNode {
        /// Position of the first node whose identifier differs.
        position: usize,
    },
    /// The stored voltage disagrees with an ideal pad on the same node.
    IdealPadVoltage {
        /// The node held by the ideal pad.
        node: NodeId,
        /// Voltage stored in the solution, in volts.
        solution_volts: f64,
        /// Voltage prescribed by the ideal pad, in volts.
        pad_volts: f64,
    },
    /// An element of the model fails a check [`Model::solve`] applies, such
    /// as an element added after the solve.
    InvalidModel {
        /// The rejection [`Model::solve`] would return.
        source: SolveError,
    },
}

impl fmt::Display for CurrentsError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NodeCount {
                solution_nodes,
                node_count,
            } => write!(
                f,
                "the solution holds {solution_nodes} node(s) but the model has {node_count}"
            ),
            Self::ForeignNode { position } => write!(
                f,
                "the node at position {position} of the solution does not belong to the model"
            ),
            Self::IdealPadVoltage {
                node,
                solution_volts,
                pad_volts,
            } => write!(
                f,
                "the solution holds {solution_volts} V at node {} but its ideal pad prescribes {pad_volts} V",
                node.index()
            ),
            Self::InvalidModel { source } => write!(f, "the model is not valid: {source}"),
        }
    }
}

impl std::error::Error for CurrentsError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::InvalidModel { source } => Some(source),
            Self::NodeCount { .. } | Self::ForeignNode { .. } | Self::IdealPadVoltage { .. } => {
                None
            }
        }
    }
}

/// Running totals of the calculation, each a compensated sum.
#[derive(Debug, Clone, Copy, Default)]
struct Totals {
    pad_current: Sum,
    tap_current: Sum,
    pad_power: Sum,
    tap_power: Sum,
    branch_loss: Sum,
    thevenin_loss: Sum,
    /// Rounding allowance summed over the magnitudes of all power terms.
    power_roundoff: Sum,
    /// Rounding allowance of each node equation, weighted by its term count.
    equation_roundoff: Sum,
}

struct DfsFrame {
    node: usize,
    incoming_edge: usize,
    next_neighbor: usize,
    low: usize,
    load: Option<Box<ExactSum>>,
}

impl Model {
    /// Improves branch currents whose magnitude is fixed by current conservation.
    /// A branch that is the sole connection to a pad-free region carries that
    /// region's net tap current, independent of the solved voltages.
    pub(super) fn recover_bridge_currents(&self, currents: &mut [f64]) -> Vec<bool> {
        let mut bridges = vec![false; currents.len()];
        // One extra node joins all supply pads. A bridge in this augmented
        // graph cuts off a pad-free region on the far side from the root.
        let root = self.nodes.len();
        let mut adjacency = vec![Vec::new(); root + 1];
        for (edge, branch) in self.branches().iter().enumerate() {
            let (a, b) = (branch.a.index(), branch.b.index());
            adjacency[a].push((b, edge));
            adjacency[b].push((a, edge));
        }
        for (index, pad) in self.pads().iter().enumerate() {
            let node = pad.node().index();
            let edge = self.branches.len() + index;
            adjacency[root].push((node, edge));
            adjacency[node].push((root, edge));
        }
        let mut taps = vec![Vec::new(); root];
        for tap in self.current_taps() {
            taps[tap.node.index()].push(tap.current);
        }

        // Iterative depth-first search. A subtree whose lowest reachable
        // visit index exceeds its parent's can reach the parent only over
        // the incoming edge. Tracking edges also handles parallel branches.
        let mut visit = vec![0; root + 1];
        visit[root] = 1;
        let mut next_visit = 2;
        let mut stack = vec![DfsFrame {
            node: root,
            incoming_edge: usize::MAX,
            next_neighbor: 0,
            low: 1,
            load: None,
        }];
        while let Some(frame) = stack.last_mut() {
            if let Some(&(node, edge)) = adjacency[frame.node].get(frame.next_neighbor) {
                frame.next_neighbor += 1;
                if edge == frame.incoming_edge {
                    continue;
                }
                if visit[node] == 0 {
                    visit[node] = next_visit;
                    stack.push(DfsFrame {
                        node,
                        incoming_edge: edge,
                        next_neighbor: 0,
                        low: next_visit,
                        load: None,
                    });
                    next_visit += 1;
                } else {
                    frame.low = frame.low.min(visit[node]);
                }
                continue;
            }

            let mut child = stack.pop().unwrap();
            if let Some(parent) = stack.last_mut() {
                parent.low = parent.low.min(child.low);
                // Merge exact tap totals and round only when reporting a
                // bridge current, retaining small taps through cancellation.
                for &amps in &taps[child.node] {
                    child.load.get_or_insert_with(Box::default).push(amps);
                }
                if child.low > visit[parent.node] && child.incoming_edge < self.branches.len() {
                    let edge = child.incoming_edge;
                    bridges[edge] = true;
                    let amps = child.load.as_deref().map_or(0.0, ExactSum::rounded);
                    currents[edge] = if self.branches[edge].b.index() == child.node {
                        amps
                    } else {
                        -amps
                    };
                }
                if let Some(load) = child.load {
                    match &mut parent.load {
                        Some(total) => total.merge(&load),
                        slot => *slot = Some(load),
                    }
                }
            }
        }
        bridges
    }

    /// Recovers the currents of `solution`, a DC solve of this model.
    ///
    /// The currents follow the solved voltages: each branch from `a` to `b`,
    /// each pad into the network, and each tap out of it, so a pad that sinks
    /// current reports a negative one. An ideal pad delivers what its node's
    /// branches and taps take beyond its other pads, and where several ideal
    /// pads hold one node only their combined current is determined, so each
    /// of them reports it as a [`PadCurrent::Shared`].
    ///
    /// The residuals and the two tolerances make the solution checkable. The
    /// taps draw what the pads deliver plus the residuals of the nodes
    /// without an ideal pad, and the power balance is off by those residuals
    /// weighted with their node voltages. A residual vector of 2-norm `r`
    /// therefore lets the currents differ by at most `sqrt(n) r` and the
    /// power by `v sqrt(n) r`, with `n` the number of those nodes and `v` the
    /// largest absolute node voltage. Each tolerance evaluates its bound at
    /// [`DcSolution::residual_norm`] and adds a rounding allowance.
    /// Each node contributes a fixed multiple of machine epsilon times the
    /// conductance-voltage products and source currents each node's equation
    /// combines, weighted by the number of terms there. The power tolerance
    /// also includes the same multiple of the summed power magnitudes.
    /// Residuals at different nodes can cancel in both totals. Inspect
    /// [`Currents::node_residuals`] to check each node individually.
    ///
    /// Recovery validates the model and checks the node identifiers and
    /// ideal-pad voltages against the solution. An unchanged clone passes
    /// these checks. Adding branches, pads or taps can also preserve the
    /// identifiers and fixed voltages, so the caller should solve again
    /// after editing the model to obtain currents for the new network.
    ///
    /// # Errors
    ///
    /// [`CurrentsError::NodeCount`] or [`CurrentsError::ForeignNode`] when
    /// `solution` holds other nodes than this model, [`CurrentsError::InvalidModel`]
    /// when the model fails validation, or [`CurrentsError::IdealPadVoltage`]
    /// when a stored voltage differs from its ideal-pad constraint.
    ///
    /// # Examples
    ///
    /// A 1 V pad feeds a 0.25 A tap through a 2 ohm segment, which drops
    /// 0.5 V and dissipates 0.125 W:
    ///
    /// ```
    /// use power_ir::pdn::{Model, PadCurrent, SolveOptions};
    ///
    /// let mut pdn = Model::new();
    /// let pad = pdn.add_node("pad");
    /// let load = pdn.add_node("load");
    /// pdn.add_ideal_pad(pad, 1.0)
    ///     .add_segment(pad, load, 2.0)
    ///     .add_current_sink(load, 0.25);
    /// let solution = pdn.solve(&SolveOptions::default()).unwrap();
    ///
    /// let currents = pdn.currents(&solution).unwrap();
    /// assert_eq!(currents.branches.len(), 1);
    /// assert!((currents.branches[0] - 0.25).abs() < 1e-12);
    /// assert!(matches!(currents.pads[0], PadCurrent::Own { amps } if (amps - 0.25).abs() < 1e-12));
    /// assert!(currents.balance.conserves_current());
    /// assert!(currents.balance.balances_power());
    /// assert!((currents.balance.pad_power - 0.25).abs() < 1e-12);
    /// assert!((currents.balance.branch_loss - 0.125).abs() < 1e-12);
    /// ```
    pub fn currents(&self, solution: &DcSolution) -> Result<Currents, CurrentsError> {
        let node_count = self.nodes.len();
        if solution.voltages.len() != node_count {
            return Err(CurrentsError::NodeCount {
                solution_nodes: solution.voltages.len(),
                node_count,
            });
        }
        if let Some(position) = solution
            .voltages
            .iter()
            .zip(&self.node_ids)
            .position(|(&(id, _), &own)| id != own)
        {
            return Err(CurrentsError::ForeignNode { position });
        }
        let fixed = self
            .validate()
            .map_err(|source| CurrentsError::InvalidModel { source })?;
        let mut volts = Vec::with_capacity(node_count);
        // The solver copies ideal-pad voltages directly into the solution.
        for ((node, solution_volts), &constraint) in solution.voltages().zip(&fixed) {
            if let Some(pad_volts) = constraint {
                if solution_volts != pad_volts {
                    return Err(CurrentsError::IdealPadVoltage {
                        node,
                        solution_volts,
                        pad_volts,
                    });
                }
            }
            volts.push(solution_volts);
        }

        let mut nets = vec![Sum::default(); node_count];
        let mut equations = vec![(0.0_f64, 0_usize); node_count];
        let mut ideal_pads = vec![0; node_count];
        let mut ideal_amps = vec![0.0; node_count];
        let mut pad_amps = vec![0.0; self.pads.len()];
        let mut branches = Vec::with_capacity(self.branches.len());
        let mut totals = Totals::default();

        for branch in self.branches() {
            let (a, b) = (branch.a.index(), branch.b.index());
            let drop = volts[a] - volts[b];
            let amps = drop / branch.resistance;
            branches.push(amps);
            nets[a].push(amps);
            nets[b].push(-amps);
            totals.branch_loss.push(amps * drop);
            totals.power_roundoff.push(ROUNDING * (amps * drop).abs());
            let roundoff = resistive_roundoff(volts[a], volts[b], branch.resistance);
            for node in [a, b] {
                let (allowance, terms) = &mut equations[node];
                *allowance += roundoff;
                *terms += 1;
            }
        }
        for (index, pad) in self.pads.iter().enumerate() {
            let node = pad.node().index();
            match *pad {
                Pad::Ideal { .. } => ideal_pads[node] += 1,
                Pad::Thevenin {
                    volts: source,
                    resistance,
                    ..
                } => {
                    let rise = source - volts[node];
                    let amps = rise / resistance;
                    pad_amps[index] = amps;
                    nets[node].push(-amps);
                    totals.pad_current.push(amps);
                    totals.pad_power.push(source * amps);
                    totals.thevenin_loss.push(amps * rise);
                    totals.power_roundoff.push(ROUNDING * (source * amps).abs());
                    totals.power_roundoff.push(ROUNDING * (amps * rise).abs());
                    let (allowance, terms) = &mut equations[node];
                    *allowance += resistive_roundoff(source, volts[node], resistance);
                    *terms += 1;
                }
            }
        }
        for tap in self.current_taps() {
            let node = tap.node.index();
            nets[node].push(tap.current);
            totals.tap_current.push(tap.current);
            totals.tap_power.push(volts[node] * tap.current);
            totals
                .power_roundoff
                .push(ROUNDING * (volts[node] * tap.current).abs());
            let (allowance, terms) = &mut equations[node];
            *allowance += ROUNDING * tap.current.abs();
            *terms += 1;
        }

        let free_nodes = fixed.iter().filter(|volts| volts.is_none()).count();
        let mut node_residuals = Vec::with_capacity(node_count);
        for (node, net) in nets.into_iter().enumerate() {
            let net = net.total();
            if fixed[node].is_some() {
                ideal_amps[node] = net;
                totals.pad_current.push(net);
                totals.pad_power.push(volts[node] * net);
                totals
                    .power_roundoff
                    .push(ROUNDING * (volts[node] * net).abs());
                node_residuals.push(0.0);
            } else {
                node_residuals.push(net);
            }
            let (allowance, terms) = equations[node];
            totals
                .equation_roundoff
                .push((terms + 1) as f64 * allowance);
        }

        let pads = self
            .pads
            .iter()
            .enumerate()
            .map(|(index, pad)| match *pad {
                Pad::Ideal { node, .. } => {
                    let node = node.index();
                    let amps = ideal_amps[node];
                    if ideal_pads[node] > 1 {
                        PadCurrent::Shared {
                            amps,
                            pads: ideal_pads[node],
                        }
                    } else {
                        PadCurrent::Own { amps }
                    }
                }
                Pad::Thevenin { .. } => PadCurrent::Own {
                    amps: pad_amps[index],
                },
            })
            .collect();

        let volts_max = volts
            .iter()
            .fold(0.0_f64, |highest, &volts| highest.max(volts.abs()));
        let residual = (free_nodes as f64).sqrt() * solution.residual_norm();
        let current_tolerance = residual + totals.equation_roundoff.total();
        let balance = Balance {
            pad_current: totals.pad_current.total(),
            tap_current: totals.tap_current.total(),
            current_tolerance,
            pad_power: totals.pad_power.total(),
            tap_power: totals.tap_power.total(),
            branch_loss: totals.branch_loss.total(),
            thevenin_loss: totals.thevenin_loss.total(),
            power_tolerance: volts_max * current_tolerance + totals.power_roundoff.total(),
        };
        Ok(Currents {
            branches,
            pads,
            node_residuals,
            balance,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pdn::{NodeId, SolveOptions};

    const OHMS: [f64; 5] = [0.02, 0.05, 0.01, 0.1, 0.03];

    fn ladder() -> (Model, Vec<NodeId>) {
        let mut model = Model::new();
        let rail: Vec<NodeId> = (0..=OHMS.len())
            .map(|k| model.add_node(format!("rail{k}")))
            .collect();
        model.add_ideal_pad(rail[0], 1.0);
        for (k, &ohms) in OHMS.iter().enumerate() {
            model.add_segment(rail[k], rail[k + 1], ohms);
            model.add_current_sink(rail[k + 1], 0.1 * (k as f64 + 1.0));
        }
        (model, rail)
    }

    #[test]
    fn compensated_sum_keeps_small_terms_next_to_large_ones() {
        let mut sum = Sum::default();
        for term in [1e16, 1.0, -1e16] {
            sum.push(term);
        }
        assert_eq!(sum.total(), 1.0);

        let mut sum = Sum::default();
        for _ in 0..10_000 {
            sum.push(0.1);
        }
        assert!((sum.total() - 1000.0).abs() <= 1e-12, "{}", sum.total());
    }

    #[test]
    fn a_perturbed_free_voltage_fails_the_residuals_and_the_balance() {
        let (model, rail) = ladder();
        let mut solution = model.solve(&SolveOptions::default()).unwrap();
        let clean = model.currents(&solution).unwrap();
        assert!(clean.balance.conserves_current());
        assert!(clean.balance.balances_power());

        // One microvolt on the node next to the pad drives `delta / R` along
        // each of its two segments, so its residual grows by their sum and
        // its neighbour's by the share that reaches it, to within the
        // rounding of the ampere-sized branch currents. The solver still
        // reports its original residual, which the totals now exceed.
        let (fed, next) = (rail[1].index(), rail[2].index());
        let (g_pad, g_fed, g_next) = (1.0 / OHMS[0], 1.0 / OHMS[0] + 1.0 / OHMS[1], 1.0 / OHMS[1]);
        let before = solution.voltages[fed].1;
        solution.voltages[fed].1 += 1e-6;
        let delta = solution.voltages[fed].1 - before;
        let corrupt = model.currents(&solution).unwrap();
        let balance = corrupt.balance;
        assert!(
            (corrupt.node_residuals[fed] - clean.node_residuals[fed] - delta * g_fed).abs()
                <= 1e-14,
            "{} vs {}",
            corrupt.node_residuals[fed] - clean.node_residuals[fed],
            delta * g_fed
        );
        assert!(
            (corrupt.node_residuals[next] - clean.node_residuals[next] + delta * g_next).abs()
                <= 1e-14
        );
        assert!(corrupt.node_residuals[fed].abs() > balance.current_tolerance);
        let growth = balance.tap_current
            - balance.pad_current
            - (clean.balance.tap_current - clean.balance.pad_current);
        assert!((growth - delta * g_pad).abs() <= 1e-14, "{growth}");
        assert!(!balance.conserves_current());
        assert!(!balance.balances_power());
    }
}
