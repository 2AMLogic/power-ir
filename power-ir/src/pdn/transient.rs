//! Transient rail droop of a PDN with decoupling capacitance and package
//! resistance and inductance.
//!
//! [`Model::transient`] takes the resistive [`Model`], a [`Dynamics`] that
//! describes what a direct-current solve cannot see, and steps the network
//! from its operating point at time zero to a stop time at a fixed step.
//! The DC API and its results stay as they are.
//!
//! # The dynamic parts
//!
//! - A [`Capacitor`] from a node to ground behind an optional series
//!   resistance. A non-zero series resistance adds one internal node between
//!   the resistance and the capacitance.
//! - A [`Supply`]: an ideal source behind a series resistance and inductance,
//!   connected to its node in parallel with whatever DC pads the node carries.
//!   At the operating point the inductance is a short, so the supply acts as
//!   a Thevenin pad `(volts, resistance)` and carries
//!   `(volts - v_node) / resistance`; this is why its resistance must be
//!   positive.
//! - A [`Waveform`]: a piecewise-linear current drawn from a node, on top of
//!   the model's constant current taps.
//!
//! # Time grid
//!
//! The grid is `t_n = n * step` for `n = 0 ..= N` with `N` the number of
//! steps in `stop`: `stop / step` rounded to the nearest integer when it is
//! within a few rounding errors of one, and its floor otherwise. A stop time
//! off the grid therefore ends the run at the last grid point before it, and
//! a stop time meant as a whole number of steps keeps its last step. A run
//! needs at most [`MAX_STEPS`] steps. The waveform is evaluated wherever a stage needs it; a breakpoint
//! between two grid points is therefore not aligned with the grid, and the
//! step that straddles it carries a first-order error. Put breakpoints on
//! the grid when they matter.
//!
//! # Methods
//!
//! Every method replaces each energy storage element by its companion model,
//! a conductance and a current source that depend on the stage, and solves
//! the resulting symmetric positive-definite system with the same
//! Jacobi-preconditioned conjugate gradient as the DC solve. Writing the
//! time derivative of a state `x` (a capacitance voltage or an inductance
//! current) as the linear combination
//!
//! ```text
//! x' = k0 x_new + k1 x_a + k2 x_b - trapezoid * x'_a
//! ```
//!
//! of the state at the new point, at one or two known points `a`, `b` and,
//! for the trapezoidal rule, its derivative at `a`, the three stages are:
//!
//! | Stage | `k0` | `k1` | `k2` | `trapezoid` | points `a`, `b` |
//! |---|---|---|---|---|---|
//! | Backward Euler | `1/h` | `-1/h` | `0` | no | old |
//! | TR-BDF2, trapezoidal | `2/(gamma h)` | `-2/(gamma h)` | `0` | yes | old |
//! | TR-BDF2, BDF2 | `d0/h` | `d1/h` | `d2/h` | no | intermediate, old |
//!
//! with `h` the step and `gamma = 2 - sqrt(2)`. The BDF2 stage differentiates
//! the quadratic through `(t_n, x_n)`, `(t_n + gamma h, x_intermediate)` and
//! `(t_n + h, x_new)`, which gives
//! `d0 = (2 - gamma) / (1 - gamma)`, `d1 = -1 / (gamma (1 - gamma))` and
//! `d2 = (1 - gamma) / gamma`. A capacitance `C` then carries the current
//! `C x'` into its capacitance node, and a supply with resistance `R` and
//! inductance `L` delivers the current
//! `g ((volts - v_node) - L (k1 i_a + k2 i_b) + trapezoid * v_L,a)`, where
//! `g = 1 / (R + L k0)` and `v_L,a` is the inductor voltage at point `a`.
//!
//! The method and the value of `gamma` are those of Bank, Coughran,
//! Fichtner, Grosse, Rose and Smith, "Transient simulation of silicon
//! devices and circuits", *IEEE Transactions on Computer-Aided Design*
//! 4(4), 1985; the one-step reading of the second stage follows Hosea and
//! Shampine, "Analysis and implementation of TR-BDF2", *Applied Numerical
//! Mathematics* 20(1-2), 1996; and the backward-Euler companion models are
//! the standard ones of Chua and Lin, *Computer-Aided Analysis of Electronic
//! Circuits*, Prentice-Hall, 1975.
//!
//! TR-BDF2 is one step of two solves. Its weights on the derivative at the
//! start of the step, at the intermediate time and at the end of the step
//! are `h w`, `h w` and `h (1 - 2w)` with
//! `w = 1 / (2 (1 - gamma) d0)`, about `0.3536 h` and `0.2929 h`.
//!
//! # Conventions
//!
//! **Jumps.** Two points of a waveform at one time are accepted and mean a
//! jump; the waveform is right-continuous there. The operating point at time
//! zero uses the first point of every waveform, so a jump at time zero acts
//! on a network settled with the earlier value. A jump belongs to the step
//! that starts at it: a stage that ends exactly at a jump uses the earlier
//! value, and [`Waveform::before`] is that evaluation. The derivative a
//! one-step method stores at the start of a step belongs to the time before
//! a jump, so a TR-BDF2 step that starts at a jump, the first step
//! included, is taken with backward Euler instead; this keeps the order of
//! the method, which would otherwise drop to one at every jump.
//!
//! **Droop reference.** A node's droop is its operating-point voltage minus
//! its lowest voltage, the quantity the transient adds to the IR drop. A
//! drop against a nominal supply is `V_nominal - min_voltage`.
//!
//! **Statistics.** Every stage solution is a sample, including the
//! intermediate one of TR-BDF2, and every time integral, the charges of the
//! balance as well as the average and the RMS current, is the method's own
//! quadrature: a backward-Euler step weights its end sample with `h`; a
//! TR-BDF2 step weights its start, intermediate and end samples with the
//! weights above. The weights of a run sum to its duration. With no step
//! the average and the RMS current are zero. The extrema are taken over the
//! same samples, the first occurrence of an extreme kept.
//!
//! **Solver tolerance.** Each stage is held to the relative tolerance of
//! [`SolveOptions`], measured against a right-hand side whose companion
//! terms can dominate the norm. The result therefore reports the largest
//! residual norm and right-hand-side norm of the run, and the bounds that
//! depend on them allow for the latter.
//!
//! # Checks
//!
//! **Error bound.** For a linear network the voltage of a numerical sample
//! at `t_n` differs from the closed form by at most
//! `sum_k |c_k| |r(lambda_k h) - exp(-lambda_k h)| (1 - m_k^n) / (1 - m_k)`,
//! where `lambda_k` is a decay rate of the homogeneous solution, `c_k` the
//! amplitude of that mode in the voltage, `r(z)` the amplification factor of
//! the method for `x' = -lambda x` and `m_k = max(|r|, exp(-Re lambda_k h))`:
//! `r(z) = 1 / (1 + z)` for backward Euler and
//! `r(z) = (-d1 (1 - gamma z / 2) / (1 + gamma z / 2) - d2) / (d0 + z)` for
//! TR-BDF2. Both factors are at most 1 for `Re z >= 0`, so the identity
//! `|a^n - b^n| = |a - b| |sum_j a^j b^(n-1-j)|` gives the bound. A step
//! taken with backward Euler inside a TR-BDF2 run contributes one backward
//! Euler factor. The tests evaluate this bound for an RC node, a
//! capacitance behind a series resistance and an RLC supply in both damping
//! regimes, and check that leaving the inductance out of the closed form
//! exceeds it.
//!
//! **Charge balance.** Summing Kirchhoff's current law over all nodes makes
//! the branches cancel and leaves the pads, the taps and the capacitors.
//! With the method's quadrature the capacitor currents telescope exactly to
//! the change of charge on the capacitors, so the charge from the pads equals
//! the charge the taps draw plus that change, up to the residual of every
//! stage solve and rounding. [`ChargeBalance::tolerance`] is that allowance:
//! each sample's residual norm times the square root of the number of
//! unknowns and its weight, plus a rounding term.
//!
//! **Operating point.** With constant loads the transient solution is the
//! operating point itself, and a sample departs from it in the 2-norm by at
//! most the stage's residual norm over the smallest eigenvalue of its
//! matrix.
//!
//! # Convergence order
//!
//! One RC node (`R = 0.1 ohm`, `C = 1 nF`, time constant `RC`) at rest,
//! driven by a sinusoidal current of 0.1 A with a period of 20 `RC` that the
//! waveform samples at `RC / 128`: the largest difference from the closed
//! form at the grid points of a run to two periods.
//! `cargo test -p power-ir --test pdn_transient convergence_order -- --nocapture`
//! prints the table:
//!
//! | `h / RC` | Backward Euler | TR-BDF2 |
//! |---|---|---|
//! | 1/4 | 1.27e-4 V | 3.21e-6 V |
//! | 1/8 | 6.67e-5 V | 7.94e-7 V |
//! | 1/16 | 3.43e-5 V | 1.98e-7 V |
//! | 1/32 | 1.74e-5 V | 4.95e-8 V |
//!
//! The error halves for backward Euler and quarters for TR-BDF2; the test
//! asserts the ratios. The numbers were observed on x86-64 with `rustc`
//! 1.100.0 in debug mode.
//!
//! # Differential check
//!
//! `power-ir/tests/pdn_transient_ngspice.rs` runs the same comparison
//! against `ngspice` `.tran` on a two-layer mesh with capacitances of both
//! kinds, an RLC supply and two ramps: at a step of 0.05 ns the largest
//! difference over every node and step end is 7.6e-5 V for backward Euler
//! and 2.1e-6 V for TR-BDF2, with `ngspice-47`. The test skips when `ngspice`
//! is not on `PATH`.

use std::fmt;

use serde::{Deserialize, Serialize};

use super::currents::Sum;
use super::solve::{conjugate_gradient, stamp, Converged, Csr};
use super::{
    reproducible_sum, BranchKind, DcSolution, Field, Model, NodeId, Pad, SolveError, SolveOptions,
};

/// Largest number of steps one run may take.
pub const MAX_STEPS: usize = 1_000_000;

/// Stage split of TR-BDF2, `2 - sqrt(2)`.
const GAMMA: f64 = 2.0 - std::f64::consts::SQRT_2;
/// Coefficients of the BDF2 stage of TR-BDF2 on the new, intermediate and
/// old state.
const D0: f64 = (2.0 - GAMMA) / (1.0 - GAMMA);
/// See [`D0`].
const D1: f64 = -1.0 / (GAMMA * (1.0 - GAMMA));
/// See [`D0`].
const D2: f64 = (1.0 - GAMMA) / GAMMA;
/// Fraction of a TR-BDF2 step that weights the derivative at its start and
/// at its intermediate time; the end takes `1 - 2 * WEIGHT_START`.
const WEIGHT_START: f64 = 1.0 / (2.0 * (1.0 - GAMMA) * D0);
/// Relative rounding allowance for the charge balance.
const ROUNDING: f64 = 16.0 * f64::EPSILON;

/// The time-stepping method of a transient run.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum Method {
    /// Backward Euler, first order.
    BackwardEuler,
    /// Trapezoidal rule followed by BDF2 on each step, second order.
    TrBdf2,
}

impl Method {
    /// Whether the method takes an intermediate stage within each step.
    fn has_intermediate_stage(self) -> bool {
        matches!(self, Method::TrBdf2)
    }
}

impl fmt::Display for Method {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Method::BackwardEuler => "backward Euler",
            Method::TrBdf2 => "TR-BDF2",
        })
    }
}

/// A decoupling capacitance from a node to ground, behind a series resistance.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Capacitor {
    /// Node the capacitance decouples.
    pub node: NodeId,
    /// Capacitance in farads; must be finite and positive.
    pub farads: f64,
    /// Series resistance in ohms; zero for an ideal capacitance, otherwise
    /// finite and non-negative.
    pub series_resistance: f64,
}

/// A supply pad: an ideal source behind a series resistance and inductance.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Supply {
    /// Node the supply feeds.
    pub node: NodeId,
    /// Open-circuit voltage in volts; must be finite.
    pub volts: f64,
    /// Series resistance in ohms; must be finite and positive, so that the
    /// direct current of the supply is determined by the operating point.
    pub resistance: f64,
    /// Series inductance in henries; must be finite and non-negative.
    pub inductance: f64,
}

/// A piecewise-linear current drawn from a node.
///
/// Each point is `(seconds, amperes)`; a positive current draws from the
/// node. Times never decrease and the first point is at time zero. Between
/// two points with different times the current is linear; before the first
/// and after the last point it holds that value. Two points at one time are
/// a jump, and the waveform is right-continuous there.
#[derive(Debug, Clone, PartialEq)]
pub struct Waveform {
    /// Node the current is drawn from.
    pub node: NodeId,
    /// The `(seconds, amperes)` points, in time order.
    pub points: Vec<(f64, f64)>,
}

impl Waveform {
    /// The current at `time`, taking the later value at a jump.
    pub fn at(&self, time: f64) -> f64 {
        let points = &self.points;
        let reached = points.partition_point(|&(at, _)| at <= time);
        if reached == 0 {
            return points[0].1;
        }
        match points.get(reached) {
            None => points[reached - 1].1,
            Some(&(at, current)) => {
                let (before, previous) = points[reached - 1];
                previous + (current - previous) * (time - before) / (at - before)
            }
        }
    }

    /// The current at `time` as the stage that ends there sees it: the
    /// earlier value when a jump falls exactly on `time`, otherwise
    /// [`Waveform::at`].
    pub fn before(&self, time: f64) -> f64 {
        match self.points.partition_point(|&(at, _)| at < time) {
            first
                if self.points.get(first).is_some_and(|&(at, _)| at == time)
                    && self
                        .points
                        .get(first + 1)
                        .is_some_and(|&(at, _)| at == time) =>
            {
                self.points[first].1
            }
            _ => self.at(time),
        }
    }

    fn jump_at(&self, time: f64) -> bool {
        let first = self.points.partition_point(|&(at, _)| at < time);
        self.points.get(first).is_some_and(|&(at, _)| at == time)
            && self
                .points
                .get(first + 1)
                .is_some_and(|&(at, _)| at == time)
    }
}

/// The dynamic parts of a PDN for a transient run.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Dynamics {
    /// Decoupling capacitances.
    pub capacitors: Vec<Capacitor>,
    /// Supplies with series resistance and inductance.
    pub supplies: Vec<Supply>,
    /// Piecewise-linear load currents.
    pub waveforms: Vec<Waveform>,
}

impl Dynamics {
    /// No dynamic parts.
    pub fn new() -> Self {
        Self::default()
    }

    /// Adds a capacitance of `farads` from `node` to ground behind
    /// `series_resistance` ohms.
    pub fn add_capacitor(
        &mut self,
        node: NodeId,
        farads: f64,
        series_resistance: f64,
    ) -> &mut Self {
        self.capacitors.push(Capacitor {
            node,
            farads,
            series_resistance,
        });
        self
    }

    /// Adds a supply of `volts` behind `resistance` ohms and `inductance`
    /// henries feeding `node`.
    pub fn add_supply(
        &mut self,
        node: NodeId,
        volts: f64,
        resistance: f64,
        inductance: f64,
    ) -> &mut Self {
        self.supplies.push(Supply {
            node,
            volts,
            resistance,
            inductance,
        });
        self
    }

    /// Adds a piecewise-linear current drawn from `node`.
    pub fn add_waveform(&mut self, node: NodeId, points: impl Into<Vec<(f64, f64)>>) -> &mut Self {
        self.waveforms.push(Waveform {
            node,
            points: points.into(),
        });
        self
    }
}

/// Controls for a transient run.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TransientOptions {
    /// The time-stepping method.
    pub method: Method,
    /// Step in seconds; must be finite and positive.
    pub step: f64,
    /// Stop time in seconds; must be finite and positive. The run ends at the
    /// last grid point not after it, or on `stop` when it is a whole number
    /// of steps.
    pub stop: f64,
    /// Residual tolerance and iteration budget of every solve, the operating
    /// point included.
    pub solve: SolveOptions,
    /// Greatest number of nodes in [`TransientResult::nodes`] and of branches
    /// in [`TransientResult::branches`].
    pub max_items: usize,
}

/// One solved time of a [`NodeWaveform`].
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Sample {
    /// Time in seconds.
    pub time: f64,
    /// Node voltage in volts.
    pub voltage: f64,
}

/// The voltage of one named node over a run.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct NodeWaveform {
    /// Position of the node in the model.
    pub index: usize,
    /// The node's name in the model.
    pub name: String,
    /// Every sample of the run, in time order.
    pub samples: Vec<Sample>,
}

/// The voltage extrema of one node over a run.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct NodeExtrema {
    /// Position of the node in the model.
    pub index: usize,
    /// The node's name in the model.
    pub name: String,
    /// Node voltage at time zero, the operating point, in volts.
    pub dc_voltage: f64,
    /// Lowest sampled voltage in volts.
    pub min_voltage: f64,
    /// Time of the lowest sampled voltage in seconds.
    pub min_time: f64,
    /// Highest sampled voltage in volts.
    pub max_voltage: f64,
    /// Time of the highest sampled voltage in seconds.
    pub max_time: f64,
    /// `dc_voltage - min_voltage` in volts.
    pub droop: f64,
}

/// The current statistics of one branch over a run.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BranchCurrents {
    /// Position of the branch in [`Model::branches`].
    pub index: usize,
    /// Segment or via.
    pub kind: BranchKind,
    /// Smallest sampled current in amperes.
    pub min_current: f64,
    /// Largest sampled current in amperes.
    pub max_current: f64,
    /// Time average of the current in amperes, positive from `a` to `b`.
    pub average_current: f64,
    /// Time average of the squared current, square-rooted, in amperes.
    pub rms_current: f64,
}

/// The charge bookkeeping of a transient run.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ChargeBalance {
    /// Charge every pad delivers into the network over the run, in coulombs:
    /// ideal and Thevenin pads and supplies, ideal pads taking whatever
    /// Kirchhoff's current law leaves at their node.
    pub pad_charge: f64,
    /// Charge every tap draws over the run, in coulombs: the constant taps
    /// and the waveforms.
    pub tap_charge: f64,
    /// Change of the charge stored on the capacitances over the run, in
    /// coulombs.
    pub capacitor_charge_change: f64,
    /// Largest `|pad_charge - tap_charge - capacitor_charge_change|` the
    /// residual of every stage solve and rounding can explain, in coulombs.
    pub tolerance: f64,
}

impl ChargeBalance {
    /// Whether the pads, the taps and the capacitances agree on the charge of
    /// the run to within [`ChargeBalance::tolerance`].
    pub fn conserves_charge(&self) -> bool {
        (self.pad_charge - self.tap_charge - self.capacitor_charge_change).abs() <= self.tolerance
    }
}

/// The solver's work over a transient run.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct SolverStats {
    /// Relative residual tolerance every solve was held to.
    pub tolerance: f64,
    /// Largest true residual norm `||b - A x||_2` over the operating point
    /// and every stage, in amperes.
    pub max_residual_norm: f64,
    /// Largest right-hand-side norm `||b||_2` over the same solves, in
    /// amperes.
    pub max_rhs_norm: f64,
    /// Conjugate-gradient iterations of every solve added up.
    pub total_iterations: usize,
    /// Largest iteration count of one solve.
    pub max_iterations: usize,
}

/// The result of a transient run.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TransientResult {
    /// The method of the run.
    pub method: Method,
    /// The step in seconds.
    pub step: f64,
    /// The stop time in seconds.
    pub stop: f64,
    /// Time of the last sample in seconds.
    pub final_time: f64,
    /// Steps taken.
    pub steps: usize,
    /// Number of solved nodes, listed or not.
    pub node_count: usize,
    /// Number of branches, listed or not.
    pub branch_count: usize,
    /// Greatest number of nodes and branches listed.
    pub max_items: usize,
    /// The node with the lowest sampled voltage, ties by node index; `None`
    /// for a model without nodes.
    pub lowest_voltage: Option<NodeExtrema>,
    /// The node with the largest droop, ties by node index; `None` for a
    /// model without nodes.
    pub worst_droop: Option<NodeExtrema>,
    /// Whether solved nodes are missing from `nodes`.
    pub nodes_truncated: bool,
    /// The nodes by descending droop, ties by node index, at most `max_items`.
    pub nodes: Vec<NodeExtrema>,
    /// Whether branches are missing from `branches`.
    pub branches_truncated: bool,
    /// The branches by descending RMS current, ties by branch index, at most
    /// `max_items`.
    pub branches: Vec<BranchCurrents>,
    /// The full waveform of every node named in the call, in that order. A
    /// node named twice appears twice.
    pub waveforms: Vec<NodeWaveform>,
    /// The charge bookkeeping of the run.
    pub charge: ChargeBalance,
    /// The solver's work.
    pub solver: SolverStats,
}

impl TransientResult {
    /// The report as one line of JSON, with the fields in declaration order.
    pub fn to_json(&self) -> String {
        serde_json::to_string(self).expect("a transient result serializes")
    }

    /// The waveform of `node`, the first one when the node was named more
    /// than once, or `None` when it was not named.
    pub fn waveform(&self, node: NodeId) -> Option<&[Sample]> {
        self.waveforms
            .iter()
            .find(|waveform| waveform.index == node.index())
            .map(|waveform| waveform.samples.as_slice())
    }
}

/// Which dynamic list a [`DynamicRef`] indexes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum DynamicKind {
    /// A capacitance, indexed within [`Dynamics::capacitors`].
    Capacitor,
    /// A supply, indexed within [`Dynamics::supplies`].
    Supply,
    /// A waveform, indexed within [`Dynamics::waveforms`].
    Waveform,
    /// A node named for its waveform, indexed within the call's probes.
    Probe,
}

impl fmt::Display for DynamicKind {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            DynamicKind::Capacitor => "capacitor",
            DynamicKind::Supply => "supply",
            DynamicKind::Waveform => "waveform",
            DynamicKind::Probe => "probe",
        })
    }
}

/// Locates one element of a [`Dynamics`]: `index` is its position in the
/// list named by `kind`, or in the call's probes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct DynamicRef {
    /// Capacitance, supply, waveform or probe.
    pub kind: DynamicKind,
    /// Position in the matching list.
    pub index: usize,
}

impl fmt::Display for DynamicRef {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} #{}", self.kind, self.index)
    }
}

/// Why a transient run did not produce a result.
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub enum TransientError {
    /// `step` is not finite or not positive.
    InvalidStep {
        /// The rejected value.
        step: f64,
    },
    /// `stop` is not finite or not positive.
    InvalidStop {
        /// The rejected value.
        stop: f64,
    },
    /// The run would take more than [`MAX_STEPS`] steps.
    TooManySteps {
        /// `stop / step`.
        steps: f64,
        /// The limit.
        max_steps: usize,
    },
    /// A dynamic element or a probe names a node the model does not have.
    UnknownNode {
        /// The offending element.
        element: DynamicRef,
        /// The identifier that does not belong to this model.
        node: NodeId,
        /// How many nodes the model has.
        node_count: usize,
    },
    /// A capacitance, resistance, inductance, voltage, time or current is not
    /// finite, or is out of range: a capacitance or a supply resistance that
    /// is not positive, a negative series resistance or inductance.
    InvalidValue {
        /// The offending element.
        element: DynamicRef,
        /// Which input.
        field: Field,
        /// The rejected value.
        value: f64,
    },
    /// A waveform has no points.
    EmptyWaveform {
        /// Position of the waveform in [`Dynamics::waveforms`].
        waveform: usize,
    },
    /// The first point of a waveform is not at time zero.
    WaveformStartsAfterZero {
        /// Position of the waveform in [`Dynamics::waveforms`].
        waveform: usize,
        /// The time of its first point.
        time: f64,
    },
    /// The points of a waveform are not in time order.
    UnsortedWaveform {
        /// Position of the waveform in [`Dynamics::waveforms`].
        waveform: usize,
        /// The first point whose time is earlier than its predecessor's.
        point: usize,
    },
    /// A stage's companion-model system has a non-finite coefficient or a
    /// non-positive diagonal.
    CompanionSystem {
        /// The rejection.
        source: SolveError,
    },
    /// The operating point at time zero was not solved: an option is invalid,
    /// the model fails a check [`Model::solve`] applies, a component is
    /// unpowered, or the solve did not converge.
    OperatingPoint {
        /// The rejection.
        source: SolveError,
    },
    /// A stage solve did not produce a solution.
    StepFailed {
        /// The step being taken, from zero.
        step: usize,
        /// The rejection.
        source: SolveError,
    },
}

impl fmt::Display for TransientError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidStep { step } => {
                write!(f, "step must be finite and positive, got {step}")
            }
            Self::InvalidStop { stop } => {
                write!(f, "stop time must be finite and positive, got {stop}")
            }
            Self::TooManySteps { steps, max_steps } => write!(
                f,
                "the run would take {steps} steps, more than the limit of {max_steps}"
            ),
            Self::UnknownNode {
                element,
                node,
                node_count,
            } => write!(
                f,
                "{element} refers to an unknown node at index {} in a model with {node_count} node(s)",
                node.index()
            ),
            Self::InvalidValue {
                element,
                field,
                value,
            } => write!(
                f,
                "{element}: {field} must be {}, got {value}",
                field.requirement()
            ),
            Self::EmptyWaveform { waveform } => {
                write!(f, "waveform #{waveform} has no points")
            }
            Self::WaveformStartsAfterZero { waveform, time } => write!(
                f,
                "waveform #{waveform} starts at {time} s, not at time zero"
            ),
            Self::UnsortedWaveform { waveform, point } => write!(
                f,
                "waveform #{waveform} has point #{point} earlier than its predecessor"
            ),
            Self::CompanionSystem { source } => write!(
                f,
                "a stage's companion-model system is degenerate: {source}"
            ),
            Self::OperatingPoint { source } => {
                write!(f, "the operating point at time zero was not solved: {source}")
            }
            Self::StepFailed { step, source } => {
                write!(f, "step {step} did not solve: {source}")
            }
        }
    }
}

impl std::error::Error for TransientError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::CompanionSystem { source } | Self::OperatingPoint { source } => Some(source),
            Self::StepFailed { source, .. } => Some(source),
            Self::InvalidStep { .. }
            | Self::InvalidStop { .. }
            | Self::TooManySteps { .. }
            | Self::UnknownNode { .. }
            | Self::InvalidValue { .. }
            | Self::EmptyWaveform { .. }
            | Self::WaveformStartsAfterZero { .. }
            | Self::UnsortedWaveform { .. } => None,
        }
    }
}

/// The linear combination of states a stage uses for a time derivative:
/// `x' = k0 x_new + k1 x_a + k2 x_b - trapezoid * x'_a`.
#[derive(Debug, Clone, Copy)]
struct Derivative {
    k0: f64,
    k1: f64,
    k2: f64,
    trapezoid: bool,
}

impl Derivative {
    fn backward_euler(step: f64) -> Self {
        Self {
            k0: 1.0 / step,
            k1: -1.0 / step,
            k2: 0.0,
            trapezoid: false,
        }
    }

    fn trapezoid(step: f64) -> Self {
        let k = 2.0 / (GAMMA * step);
        Self {
            k0: k,
            k1: -k,
            k2: 0.0,
            trapezoid: true,
        }
    }

    fn bdf2(step: f64) -> Self {
        Self {
            k0: D0 / step,
            k1: D1 / step,
            k2: D2 / step,
            trapezoid: false,
        }
    }
}

/// The network at one time: the node voltages and, for every energy storage
/// element, what its companion model remembers.
#[derive(Debug, Clone, PartialEq)]
struct State {
    volts: Vec<f64>,
    cap_volts: Vec<f64>,
    cap_currents: Vec<f64>,
    supply_currents: Vec<f64>,
}

/// The unknowns of the transient systems and the voltages held by ideal pads.
struct Layout {
    /// Row of every model node, or `None` when an ideal pad holds it.
    row_of: Vec<Option<usize>>,
    /// Row of the node across every capacitance: the network node for an
    /// ideal capacitance, an internal node behind a series resistance. An
    /// ideal capacitance on a held node has none.
    cap_row: Vec<Option<usize>>,
    /// Voltage of every held node.
    held_volts: Vec<f64>,
    unknowns: usize,
}

impl Layout {
    fn new(model: &Model, dynamics: &Dynamics) -> Self {
        let mut held: Vec<Option<f64>> = vec![None; model.node_count()];
        for pad in model.pads() {
            if let Pad::Ideal { node, volts } = *pad {
                held[node.index()] = Some(volts);
            }
        }
        let mut next = 0;
        let row_of: Vec<Option<usize>> = (0..model.node_count())
            .map(|node| {
                if held[node].is_some() {
                    None
                } else {
                    next += 1;
                    Some(next - 1)
                }
            })
            .collect();
        let cap_row = dynamics
            .capacitors
            .iter()
            .map(|capacitor| {
                if capacitor.series_resistance > 0.0 {
                    next += 1;
                    Some(next - 1)
                } else {
                    row_of[capacitor.node.index()]
                }
            })
            .collect();
        Self {
            row_of,
            cap_row,
            held_volts: held.iter().map(|volts| volts.unwrap_or_default()).collect(),
            unknowns: next,
        }
    }

    /// How a model node connects to a conductance.
    fn terminal(&self, node: NodeId) -> Terminal {
        match self.row_of[node.index()] {
            Some(row) => Terminal::Unknown(row),
            None => Terminal::Fixed(self.held_volts[node.index()]),
        }
    }
}

/// A connection point of a conductance: an unknown, or a held voltage.
#[derive(Debug, Clone, Copy)]
enum Terminal {
    Unknown(usize),
    Fixed(f64),
}

/// Equations under construction: unsorted matrix rows and right-hand-side
/// terms.
#[derive(Debug, Clone, Default)]
struct Builder {
    rows: Vec<Vec<(usize, f64)>>,
    terms: Vec<Vec<f64>>,
}

impl Builder {
    fn new(unknowns: usize) -> Self {
        Self {
            rows: vec![Vec::new(); unknowns],
            terms: vec![Vec::new(); unknowns],
        }
    }

    /// Stamps a conductance `g` between `a` and `b`.
    fn link(&mut self, a: Terminal, b: Terminal, g: f64) {
        for (from, to) in [(a, b), (b, a)] {
            if let Terminal::Unknown(row) = from {
                self.rows[row].push((row, g));
                match to {
                    Terminal::Unknown(other) => self.rows[row].push((other, -g)),
                    Terminal::Fixed(volts) => self.terms[row].push(g * volts),
                }
            }
        }
    }

    /// Adds a current `amps` leaving the node of `row`.
    fn draws(&mut self, row: Option<usize>, amps: f64) {
        if let Some(row) = row {
            self.terms[row].push(-amps);
        }
    }
}

/// The equations of one kind of stage: a constant matrix and, per row, the
/// constant right-hand-side terms followed by the stage terms, which are
/// rewritten before every solve.
struct Stage {
    derivative: Derivative,
    matrix: Csr,
    diagonal: Vec<f64>,
    terms: Vec<Vec<f64>>,
    constant_len: Vec<usize>,
    rhs: Vec<f64>,
    /// Companion conductance `C k0` of every capacitance.
    capacitance: Vec<f64>,
    /// Companion conductance `1 / (R + L k0)` of every supply.
    conductance: Vec<f64>,
}

impl Stage {
    /// Assembles the stage over the model's resistive equations, which `base`
    /// holds, with the companion models of `derivative`.
    fn new(
        base: &Builder,
        layout: &Layout,
        dynamics: &Dynamics,
        derivative: Derivative,
    ) -> Result<Self, TransientError> {
        let mut builder = base.clone();
        let mut conductance = Vec::with_capacity(dynamics.supplies.len());
        for supply in &dynamics.supplies {
            let g = 1.0 / (supply.resistance + supply.inductance * derivative.k0);
            conductance.push(g);
            builder.link(
                layout.terminal(supply.node),
                Terminal::Fixed(supply.volts),
                g,
            );
        }
        let mut capacitance = Vec::with_capacity(dynamics.capacitors.len());
        for (capacitor, &own) in dynamics.capacitors.iter().zip(&layout.cap_row) {
            let g = capacitor.farads * derivative.k0;
            capacitance.push(g);
            if let Some(own) = own {
                if capacitor.series_resistance > 0.0 {
                    builder.link(
                        layout.terminal(capacitor.node),
                        Terminal::Unknown(own),
                        1.0 / capacitor.series_resistance,
                    );
                }
                builder.link(Terminal::Unknown(own), Terminal::Fixed(0.0), g);
            }
        }
        let Builder { rows, terms } = builder;
        let constant_len = terms.iter().map(Vec::len).collect();
        let (matrix, _, diagonal) = stamp(rows, terms.clone())
            .map_err(|source| TransientError::CompanionSystem { source })?;
        Ok(Self {
            derivative,
            matrix,
            diagonal,
            rhs: vec![0.0; terms.len()],
            terms,
            constant_len,
            capacitance,
            conductance,
        })
    }

    /// Solves the stage that ends at `time` from `latest`, the state at the
    /// start of the step, and for a BDF2 stage also `earlier`, the state
    /// before the intermediate one. Returns the new state and the solver's
    /// outcome.
    fn advance(
        &mut self,
        run: &Run<'_>,
        latest: &State,
        earlier: Option<&State>,
        time: f64,
        step_end: bool,
        solve: &SolveOptions,
    ) -> Result<(State, Converged), SolveError> {
        for (terms, &len) in self.terms.iter_mut().zip(&self.constant_len) {
            terms.truncate(len);
        }
        let derivative = self.derivative;
        let (a, b) = (latest, earlier.unwrap_or(latest));
        let mut supply_history = Vec::with_capacity(self.conductance.len());
        for ((k, supply), &g) in run
            .dynamics
            .supplies
            .iter()
            .enumerate()
            .zip(&self.conductance)
        {
            let mut history = -supply.inductance
                * (derivative.k1 * a.supply_currents[k] + derivative.k2 * b.supply_currents[k]);
            if derivative.trapezoid && supply.inductance > 0.0 {
                let node = supply.node.index();
                history += supply.volts - a.volts[node] - supply.resistance * a.supply_currents[k];
            }
            supply_history.push(history);
            if let Some(row) = run.layout.row_of[supply.node.index()] {
                self.terms[row].push(g * history);
            }
        }
        let mut cap_history = Vec::with_capacity(self.capacitance.len());
        for (k, capacitor) in run.dynamics.capacitors.iter().enumerate() {
            let mut history = capacitor.farads
                * (derivative.k1 * a.cap_volts[k] + derivative.k2 * b.cap_volts[k]);
            if derivative.trapezoid {
                history -= a.cap_currents[k];
            }
            cap_history.push(history);
            if let Some(row) = run.layout.cap_row[k] {
                self.terms[row].push(-history);
            }
        }
        for (amps, waveform) in run
            .waveform_currents(time, false, step_end)
            .into_iter()
            .zip(&run.dynamics.waveforms)
        {
            if let Some(row) = run.layout.row_of[waveform.node.index()] {
                self.terms[row].push(-amps);
            }
        }
        for (rhs, terms) in self.rhs.iter_mut().zip(&self.terms) {
            *rhs = reproducible_sum(terms);
        }
        let converged = conjugate_gradient(
            &self.matrix,
            &self.rhs,
            &self.diagonal,
            solve.tolerance,
            solve.max_iterations,
        )?;
        let x = &converged.solution;

        let mut volts = latest.volts.clone();
        for (node, &row) in run.layout.row_of.iter().enumerate() {
            if let Some(row) = row {
                volts[node] = x[row];
            }
        }
        let cap_volts = run
            .layout
            .cap_row
            .iter()
            .zip(run.dynamics.capacitors.iter())
            .map(|(&row, capacitor)| row.map_or(volts[capacitor.node.index()], |row| x[row]))
            .collect::<Vec<f64>>();
        let cap_currents = cap_volts
            .iter()
            .zip(run.dynamics.capacitors.iter())
            .zip(&cap_history)
            .map(|((&volts, capacitor), &history)| {
                capacitor.farads * derivative.k0 * volts + history
            })
            .collect();
        let supply_currents = run
            .dynamics
            .supplies
            .iter()
            .zip(&self.conductance)
            .zip(&supply_history)
            .map(|((supply, &g), &history)| {
                g * (supply.volts - volts[supply.node.index()] + history)
            })
            .collect();
        Ok((
            State {
                volts,
                cap_volts,
                cap_currents,
                supply_currents,
            },
            converged,
        ))
    }
}

/// The currents of one sample that the charge and the statistics accumulate.
#[derive(Debug, Clone)]
struct SampleCurrents {
    branches: Vec<f64>,
    pad: f64,
    pad_magnitude: f64,
    tap: f64,
    tap_magnitude: f64,
    residual_norm: f64,
}

/// What a run accumulates between its samples.
struct Run<'a> {
    model: &'a Model,
    dynamics: &'a Dynamics,
    layout: &'a Layout,
    probe_nodes: Vec<NodeId>,
    node_min: Vec<f64>,
    node_min_time: Vec<f64>,
    node_max: Vec<f64>,
    node_max_time: Vec<f64>,
    branch_min: Vec<f64>,
    branch_max: Vec<f64>,
    branch_integral: Vec<Sum>,
    branch_square_integral: Vec<Sum>,
    pad_charge: Sum,
    tap_charge: Sum,
    magnitude: Sum,
    stored: Sum,
    residual_allowance: Sum,
    probes: Vec<Vec<Sample>>,
    last: Option<SampleCurrents>,
    max_residual_norm: f64,
    max_rhs_norm: f64,
    total_iterations: usize,
    max_iterations: usize,
}

impl<'a> Run<'a> {
    fn new(
        model: &'a Model,
        dynamics: &'a Dynamics,
        layout: &'a Layout,
        probes: &[NodeId],
    ) -> Self {
        let branches = model.branches().len();
        Self {
            model,
            dynamics,
            layout,
            probe_nodes: probes.to_vec(),
            node_min: vec![f64::INFINITY; model.node_count()],
            node_min_time: vec![0.0; model.node_count()],
            node_max: vec![f64::NEG_INFINITY; model.node_count()],
            node_max_time: vec![0.0; model.node_count()],
            branch_min: vec![f64::INFINITY; branches],
            branch_max: vec![f64::NEG_INFINITY; branches],
            branch_integral: vec![Sum::default(); branches],
            branch_square_integral: vec![Sum::default(); branches],
            pad_charge: Sum::default(),
            tap_charge: Sum::default(),
            magnitude: Sum::default(),
            stored: Sum::default(),
            residual_allowance: Sum::default(),
            probes: probes.iter().map(|_| Vec::new()).collect(),
            last: None,
            max_residual_norm: 0.0,
            max_rhs_norm: 0.0,
            total_iterations: 0,
            max_iterations: 0,
        }
    }

    /// The current of every waveform at a sample: the first point at the
    /// operating point, the value a stage ending at a jump uses at the end
    /// of a step, and [`Waveform::at`] elsewhere.
    fn waveform_currents(&self, time: f64, operating_point: bool, step_end: bool) -> Vec<f64> {
        self.dynamics
            .waveforms
            .iter()
            .map(|waveform| {
                if operating_point {
                    waveform.points[0].1
                } else if step_end {
                    waveform.before(time)
                } else {
                    waveform.at(time)
                }
            })
            .collect()
    }

    /// Notes the outcome of one solve.
    fn record(&mut self, converged: &Converged) {
        self.max_residual_norm = self.max_residual_norm.max(converged.residual_norm);
        self.max_rhs_norm = self.max_rhs_norm.max(converged.rhs_norm);
        self.total_iterations += converged.iterations;
        self.max_iterations = self.max_iterations.max(converged.iterations);
    }

    /// Records a solved sample: its extrema and its probe values.
    /// `coefficients` is the sum of the absolute derivative coefficients of
    /// the stage that produced the sample, times the step, and sizes its
    /// rounding allowance. The sample's currents are kept as the latest ones
    /// of the run and returned.
    fn account(
        &mut self,
        state: &State,
        time: f64,
        residual_norm: f64,
        operating_point: bool,
        step_end: bool,
        coefficients: f64,
    ) -> SampleCurrents {
        let mut leaving = vec![0.0_f64; self.model.node_count()];
        let mut branches = Vec::with_capacity(self.model.branches().len());
        for (k, branch) in self.model.branches().iter().enumerate() {
            let (a, b) = (branch.a.index(), branch.b.index());
            let amps = (state.volts[a] - state.volts[b]) / branch.resistance;
            branches.push(amps);
            leaving[a] += amps;
            leaving[b] -= amps;
            self.branch_min[k] = self.branch_min[k].min(amps);
            self.branch_max[k] = self.branch_max[k].max(amps);
        }
        let (mut pad, mut pad_magnitude) = (Sum::default(), Sum::default());
        for pad_element in self.model.pads() {
            let node = pad_element.node().index();
            if let Pad::Thevenin {
                volts, resistance, ..
            } = *pad_element
            {
                let amps = (volts - state.volts[node]) / resistance;
                pad.push(amps);
                pad_magnitude.push(amps.abs());
                leaving[node] -= amps;
            }
        }
        for (k, supply) in self.dynamics.supplies.iter().enumerate() {
            let amps = state.supply_currents[k];
            pad.push(amps);
            pad_magnitude.push(amps.abs());
            leaving[supply.node.index()] -= amps;
        }
        let (mut tap, mut tap_magnitude) = (Sum::default(), Sum::default());
        for element in self.model.current_taps() {
            tap.push(element.current);
            tap_magnitude.push(element.current.abs());
            leaving[element.node.index()] += element.current;
        }
        for (amps, waveform) in self
            .waveform_currents(time, operating_point, step_end)
            .into_iter()
            .zip(&self.dynamics.waveforms)
        {
            tap.push(amps);
            tap_magnitude.push(amps.abs());
            leaving[waveform.node.index()] += amps;
        }
        for (k, capacitor) in self.dynamics.capacitors.iter().enumerate() {
            leaving[capacitor.node.index()] += state.cap_currents[k];
            self.stored
                .push(coefficients * (capacitor.farads * state.cap_volts[k]).abs());
        }
        // An ideal pad delivers whatever its node takes beyond its other pads.
        for pad_element in self.model.pads() {
            if let Pad::Ideal { node, .. } = *pad_element {
                let amps = leaving[node.index()];
                pad.push(amps);
                pad_magnitude.push(amps.abs());
            }
        }

        for (k, &volts) in state.volts.iter().enumerate() {
            if volts < self.node_min[k] {
                self.node_min[k] = volts;
                self.node_min_time[k] = time;
            }
            if volts > self.node_max[k] {
                self.node_max[k] = volts;
                self.node_max_time[k] = time;
            }
        }
        for (samples, &node) in self.probes.iter_mut().zip(&self.probe_nodes) {
            samples.push(Sample {
                time,
                voltage: state.volts[node.index()],
            });
        }
        let sample = SampleCurrents {
            branches,
            pad: pad.total(),
            pad_magnitude: pad_magnitude.total(),
            tap: tap.total(),
            tap_magnitude: tap_magnitude.total(),
            residual_norm,
        };
        self.last = Some(sample.clone());
        sample
    }

    /// Adds a sample's currents to the integrals with `weight`.
    fn accumulate(&mut self, sample: &SampleCurrents, weight: f64) {
        if weight <= 0.0 {
            return;
        }
        self.pad_charge.push(weight * sample.pad);
        self.tap_charge.push(weight * sample.tap);
        self.magnitude
            .push(weight * (sample.pad_magnitude + sample.tap_magnitude));
        self.residual_allowance
            .push(weight * (self.layout.unknowns as f64).sqrt() * sample.residual_norm);
        for ((integral, square), &amps) in self
            .branch_integral
            .iter_mut()
            .zip(&mut self.branch_square_integral)
            .zip(&sample.branches)
        {
            integral.push(weight * amps);
            square.push(weight * amps * amps);
        }
    }

    /// Reduces the run to its result.
    fn finish(
        mut self,
        options: &TransientOptions,
        steps: usize,
        initial: &State,
        final_state: &State,
    ) -> TransientResult {
        let duration = steps as f64 * options.step;
        let nodes: Vec<NodeExtrema> = self
            .model
            .nodes()
            .iter()
            .enumerate()
            .map(|(index, node)| NodeExtrema {
                index,
                name: node.name.clone(),
                dc_voltage: initial.volts[index],
                min_voltage: self.node_min[index],
                min_time: self.node_min_time[index],
                max_voltage: self.node_max[index],
                max_time: self.node_max_time[index],
                droop: initial.volts[index] - self.node_min[index],
            })
            .collect();
        let mut ranked: Vec<&NodeExtrema> = nodes.iter().collect();
        ranked.sort_by(|a, b| {
            b.droop
                .total_cmp(&a.droop)
                .then_with(|| a.index.cmp(&b.index))
        });
        let worst_droop = ranked.first().map(|node| (*node).clone());
        let lowest_voltage = nodes
            .iter()
            .min_by(|a, b| {
                a.min_voltage
                    .total_cmp(&b.min_voltage)
                    .then_with(|| a.index.cmp(&b.index))
            })
            .cloned();
        let node_count = nodes.len();
        let mut nodes: Vec<NodeExtrema> = ranked.into_iter().cloned().collect();
        nodes.truncate(options.max_items);

        let branches: Vec<BranchCurrents> = self
            .model
            .branches()
            .iter()
            .enumerate()
            .map(|(index, branch)| BranchCurrents {
                index,
                kind: branch.kind,
                min_current: self.branch_min[index],
                max_current: self.branch_max[index],
                average_current: if duration > 0.0 {
                    self.branch_integral[index].total() / duration
                } else {
                    0.0
                },
                rms_current: if duration > 0.0 {
                    (self.branch_square_integral[index].total() / duration).sqrt()
                } else {
                    0.0
                },
            })
            .collect();
        let mut ranked_branches: Vec<&BranchCurrents> = branches.iter().collect();
        ranked_branches.sort_by(|a, b| {
            b.rms_current
                .total_cmp(&a.rms_current)
                .then_with(|| a.index.cmp(&b.index))
        });
        let branch_count = branches.len();
        let mut branches: Vec<BranchCurrents> = ranked_branches.into_iter().cloned().collect();
        branches.truncate(options.max_items);

        let mut capacitor_charge = Sum::default();
        let mut stored_magnitude = Sum::default();
        for (capacitor, (end, start)) in self
            .dynamics
            .capacitors
            .iter()
            .zip(final_state.cap_volts.iter().zip(&initial.cap_volts))
        {
            let farads = capacitor.farads;
            capacitor_charge.push(farads * (end - start));
            stored_magnitude.push((farads * end).abs() + (farads * start).abs());
        }

        TransientResult {
            method: options.method,
            step: options.step,
            stop: options.stop,
            final_time: duration,
            steps,
            node_count,
            branch_count,
            max_items: options.max_items,
            lowest_voltage,
            worst_droop,
            nodes_truncated: node_count > options.max_items,
            nodes,
            branches_truncated: branch_count > options.max_items,
            branches,
            waveforms: self
                .probe_nodes
                .iter()
                .zip(&mut self.probes)
                .map(|(&node, samples)| NodeWaveform {
                    index: node.index(),
                    name: self.model.nodes()[node.index()].name.clone(),
                    samples: std::mem::take(samples),
                })
                .collect(),
            charge: ChargeBalance {
                pad_charge: self.pad_charge.total(),
                tap_charge: self.tap_charge.total(),
                capacitor_charge_change: capacitor_charge.total(),
                tolerance: self.residual_allowance.total()
                    + ROUNDING
                        * (self.magnitude.total() + self.stored.total() + stored_magnitude.total()),
            },
            solver: SolverStats {
                tolerance: options.solve.tolerance,
                max_residual_norm: self.max_residual_norm,
                max_rhs_norm: self.max_rhs_norm,
                total_iterations: self.total_iterations,
                max_iterations: self.max_iterations,
            },
        }
    }
}

impl Model {
    /// Solves the transient response of this model from its operating point
    /// at time zero to `options.stop`, in steps of `options.step`.
    ///
    /// The operating point is the DC solution of the model with every supply
    /// of `dynamics` acting as a Thevenin pad, since an inductance is a short
    /// at direct current, and every waveform drawing its first value; a
    /// component without a resistive path to a pad is refused as by
    /// [`Model::solve`]. Each step is one solve for backward Euler and two
    /// for TR-BDF2. The stage equations and the conventions on jumps, the
    /// time grid, the droop reference and the statistics are those of the
    /// [module documentation](self).
    ///
    /// The result holds the extrema of every node and the current statistics
    /// of every branch, of which at most `options.max_items` are listed by
    /// descending droop and RMS current, and the full waveform of the nodes
    /// named in `probes`, in that order.
    ///
    /// # Errors
    ///
    /// Every input is checked before the operating point is solved, and a
    /// failing stage ends the run: see [`TransientError`].
    ///
    /// # Examples
    ///
    /// A 0.5 A step at time zero on a rail held at 1 V through 0.02 ohm and
    /// decoupled by 1 nF, a time constant of 20 ps, settles at the 10 mV
    /// IR drop well within 2 ns:
    ///
    /// ```
    /// use power_ir::pdn::transient::{Dynamics, Method, TransientOptions};
    /// use power_ir::pdn::{Model, SolveOptions};
    ///
    /// let mut pdn = Model::new();
    /// let pad = pdn.add_node("pad");
    /// let rail = pdn.add_node("rail");
    /// pdn.add_ideal_pad(pad, 1.0).add_segment(pad, rail, 0.02);
    /// let mut dynamics = Dynamics::new();
    /// dynamics.add_capacitor(rail, 1e-9, 0.0);
    /// dynamics.add_waveform(rail, [(0.0, 0.0), (0.0, 0.5)]);
    /// let options = TransientOptions {
    ///     method: Method::TrBdf2,
    ///     step: 2e-12,
    ///     stop: 2e-9,
    ///     solve: SolveOptions::default(),
    ///     max_items: 8,
    /// };
    ///
    /// let result = pdn.transient(&dynamics, &options, &[rail])?;
    /// let droop = &result.nodes[0];
    /// assert_eq!(droop.name, "rail");
    /// assert!((droop.min_voltage - (1.0 - 0.010)).abs() < 1e-4);
    /// assert!((result.charge.tap_charge - 0.5 * 2e-9).abs() < 1e-12);
    /// assert!(result.charge.conserves_charge());
    /// // The step that starts at the jump restarts with backward Euler, so it
    /// // has no intermediate sample.
    /// assert_eq!(result.waveforms[0].samples.len(), 2 * result.steps);
    /// # Ok::<(), Box<dyn std::error::Error>>(())
    /// ```
    pub fn transient(
        &self,
        dynamics: &Dynamics,
        options: &TransientOptions,
        probes: &[NodeId],
    ) -> Result<TransientResult, TransientError> {
        validate(self, dynamics, options, probes)?;
        let steps = step_count(options)?;
        let operating = operating_point(self, dynamics, &options.solve)?;
        let mut state = operating_state(dynamics, &operating);
        let layout = Layout::new(self, dynamics);
        let base = base_equations(self, &layout);
        let euler = Stage::new(
            &base,
            &layout,
            dynamics,
            Derivative::backward_euler(options.step),
        )?;
        let mut trapezoid = None;
        let mut bdf2 = None;
        if options.method.has_intermediate_stage() {
            trapezoid = Some(Stage::new(
                &base,
                &layout,
                dynamics,
                Derivative::trapezoid(options.step),
            )?);
            bdf2 = Some(Stage::new(
                &base,
                &layout,
                dynamics,
                Derivative::bdf2(options.step),
            )?);
        }
        let mut euler = euler;
        let mut run = Run::new(self, dynamics, &layout, probes);
        run.account(&state, 0.0, operating.residual_norm(), true, false, 1.0);

        let step = options.step;
        for n in 0..steps {
            let failed = |source| TransientError::StepFailed { step: n, source };
            let (t0, t1) = (n as f64 * step, (n as f64 + 1.0) * step);
            let restart = dynamics.waveforms.iter().any(|w| w.jump_at(t0));
            let next = match trapezoid.as_mut().filter(|_| !restart) {
                None => {
                    let (next, converged) = euler
                        .advance(&run, &state, None, t1, true, &options.solve)
                        .map_err(failed)?;
                    run.record(&converged);
                    let sample = run.account(&next, t1, converged.residual_norm, false, true, 2.0);
                    run.accumulate(&sample, step);
                    next
                }
                Some(trapezoid) => {
                    let intermediate = (n as f64 + GAMMA) * step;
                    if let Some(last) = run.last.clone() {
                        run.accumulate(&last, WEIGHT_START * step);
                    }
                    let (mid, converged) = trapezoid
                        .advance(&run, &state, None, intermediate, false, &options.solve)
                        .map_err(failed)?;
                    run.record(&converged);
                    let sample = run.account(
                        &mid,
                        intermediate,
                        converged.residual_norm,
                        false,
                        false,
                        4.0 / GAMMA,
                    );
                    run.accumulate(&sample, WEIGHT_START * step);
                    let (next, converged) = bdf2
                        .as_mut()
                        .expect("a BDF2 stage accompanies the trapezoidal one")
                        .advance(&run, &mid, Some(&state), t1, true, &options.solve)
                        .map_err(failed)?;
                    run.record(&converged);
                    let sample = run.account(
                        &next,
                        t1,
                        converged.residual_norm,
                        false,
                        true,
                        D0 - D1 + D2,
                    );
                    run.accumulate(&sample, (1.0 - 2.0 * WEIGHT_START) * step);
                    next
                }
            };
            state = next;
        }
        let initial = operating_state(dynamics, &operating);
        Ok(run.finish(options, steps, &initial, &state))
    }
}

/// The resistive equations of the model: branches, Thevenin pads and the
/// constant current taps.
fn base_equations(model: &Model, layout: &Layout) -> Builder {
    let mut builder = Builder::new(layout.unknowns);
    for branch in model.branches() {
        builder.link(
            layout.terminal(branch.a),
            layout.terminal(branch.b),
            1.0 / branch.resistance,
        );
    }
    for pad in model.pads() {
        if let Pad::Thevenin {
            node,
            volts,
            resistance,
        } = *pad
        {
            builder.link(
                layout.terminal(node),
                Terminal::Fixed(volts),
                1.0 / resistance,
            );
        }
    }
    for tap in model.current_taps() {
        builder.draws(layout.row_of[tap.node.index()], tap.current);
    }
    builder
}

/// The operating point at time zero: the DC solution of the model with every
/// supply as a Thevenin pad and every waveform drawing its first value.
fn operating_point(
    model: &Model,
    dynamics: &Dynamics,
    solve: &SolveOptions,
) -> Result<DcSolution, TransientError> {
    let mut augmented = model.clone();
    for supply in &dynamics.supplies {
        augmented.add_thevenin_pad(supply.node, supply.volts, supply.resistance);
    }
    for waveform in &dynamics.waveforms {
        augmented.add_current_sink(waveform.node, waveform.points[0].1);
    }
    augmented
        .solve(solve)
        .map_err(|source| TransientError::OperatingPoint { source })
}

/// The state at the operating point: capacitances charged to their node and
/// carrying no current, supplies carrying their direct current.
fn operating_state(dynamics: &Dynamics, operating: &DcSolution) -> State {
    let volts: Vec<f64> = operating.voltages().map(|(_, volts)| volts).collect();
    State {
        cap_volts: dynamics
            .capacitors
            .iter()
            .map(|capacitor| volts[capacitor.node.index()])
            .collect(),
        cap_currents: vec![0.0; dynamics.capacitors.len()],
        supply_currents: dynamics
            .supplies
            .iter()
            .map(|supply| (supply.volts - volts[supply.node.index()]) / supply.resistance)
            .collect(),
        volts,
    }
}

fn validate(
    model: &Model,
    dynamics: &Dynamics,
    options: &TransientOptions,
    probes: &[NodeId],
) -> Result<(), TransientError> {
    if !(options.step.is_finite() && options.step > 0.0) {
        return Err(TransientError::InvalidStep { step: options.step });
    }
    if !(options.stop.is_finite() && options.stop > 0.0) {
        return Err(TransientError::InvalidStop { stop: options.stop });
    }
    let node_count = model.node_count();
    let known = |element: DynamicRef, node: NodeId| -> Result<(), TransientError> {
        if model.node(node).is_none() {
            return Err(TransientError::UnknownNode {
                element,
                node,
                node_count,
            });
        }
        Ok(())
    };
    let value =
        |element: DynamicRef, field: Field, x: f64, ok: bool| -> Result<(), TransientError> {
            if !ok {
                return Err(TransientError::InvalidValue {
                    element,
                    field,
                    value: x,
                });
            }
            Ok(())
        };
    for (index, capacitor) in dynamics.capacitors.iter().enumerate() {
        let element = DynamicRef {
            kind: DynamicKind::Capacitor,
            index,
        };
        known(element, capacitor.node)?;
        value(
            element,
            Field::Capacitance,
            capacitor.farads,
            capacitor.farads.is_finite() && capacitor.farads > 0.0,
        )?;
        value(
            element,
            Field::SeriesResistance,
            capacitor.series_resistance,
            capacitor.series_resistance.is_finite() && capacitor.series_resistance >= 0.0,
        )?;
    }
    for (index, supply) in dynamics.supplies.iter().enumerate() {
        let element = DynamicRef {
            kind: DynamicKind::Supply,
            index,
        };
        known(element, supply.node)?;
        value(
            element,
            Field::Voltage,
            supply.volts,
            supply.volts.is_finite(),
        )?;
        value(
            element,
            Field::Resistance,
            supply.resistance,
            supply.resistance.is_finite() && supply.resistance > 0.0,
        )?;
        value(
            element,
            Field::Inductance,
            supply.inductance,
            supply.inductance.is_finite() && supply.inductance >= 0.0,
        )?;
    }
    for (index, waveform) in dynamics.waveforms.iter().enumerate() {
        let element = DynamicRef {
            kind: DynamicKind::Waveform,
            index,
        };
        known(element, waveform.node)?;
        let Some(&(time, _)) = waveform.points.first() else {
            return Err(TransientError::EmptyWaveform { waveform: index });
        };
        if time != 0.0 {
            return Err(TransientError::WaveformStartsAfterZero {
                waveform: index,
                time,
            });
        }
        for (point, &(at, amps)) in waveform.points.iter().enumerate() {
            value(element, Field::Time, at, at.is_finite())?;
            value(element, Field::Current, amps, amps.is_finite())?;
            if point > 0 && at < waveform.points[point - 1].0 {
                return Err(TransientError::UnsortedWaveform {
                    waveform: index,
                    point,
                });
            }
        }
    }
    for (index, &node) in probes.iter().enumerate() {
        known(
            DynamicRef {
                kind: DynamicKind::Probe,
                index,
            },
            node,
        )?;
    }
    Ok(())
}

/// The number of steps of the grid, `n` with `n * step` at or before `stop`,
/// capped at [`MAX_STEPS`].
fn step_count(options: &TransientOptions) -> Result<usize, TransientError> {
    let ratio = options.stop / options.step;
    let limit = MAX_STEPS as f64;
    if !ratio.is_finite() || ratio > limit {
        return Err(TransientError::TooManySteps {
            steps: ratio,
            max_steps: MAX_STEPS,
        });
    }
    // `3e-9 / 1e-9` falls an rounding error short of 3, so a quotient that
    // close to an integer counts as that integer: a stop time meant as a
    // whole number of steps gets its last step.
    let nearest = ratio.round();
    let steps = if (nearest - ratio).abs() <= 4.0 * f64::EPSILON * ratio.max(1.0) {
        nearest
    } else {
        ratio.floor()
    };
    Ok(steps as usize)
}
