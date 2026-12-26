//! Resistive power-distribution network (PDN) model and its DC IR-drop solve.
//!
//! The network is a weighted graph. Nodes are rail points (a point on a metal
//! layer), branches are same-layer segments or inter-layer vias, and every
//! branch is a resistor measured in ohms. A supply pad is either ideal (a
//! fixed voltage) or Thevenin (an open-circuit voltage behind a series
//! resistance); a current tap draws amperes from a node. All quantities are SI.
//!
//! [`geometry`] builds the resistive network from metal straps and vias in
//! database units and maps supply and instance positions to its nodes.
//!
//! [`Model::solve`] eliminates the ideal pads, checks that every component has
//! a resistive path to a supply, and solves the remaining symmetric
//! positive-definite conductance system `G v = i` with a Jacobi-preconditioned
//! conjugate gradient (Hestenes and Stiefel, 1952). Matrix storage is sparse
//! (compressed rows) throughout.
//!
//! [`Model::ir_drop_report`] summarizes a solution against a nominal supply
//! voltage as an [`IrDropReport`], whose JSON lists the worst-drop nodes.
//!
//! [`Model::transient`] steps the same network in time with decoupling
//! capacitance, package resistance and inductance, and piecewise-linear load
//! currents described by a [`transient::Dynamics`]; see [`transient`] for its
//! methods and conventions.

use std::collections::VecDeque;
use std::fmt;
use std::sync::atomic::{AtomicU64, Ordering};

use serde::{Deserialize, Serialize};

mod currents;
pub mod geometry;
mod report;
mod signoff;
mod solve;
pub mod transient;

pub(crate) use signoff::SignoffCurrents;

pub use currents::{Balance, Currents, CurrentsError, PadCurrent};
pub use report::{IrDropReport, NodeDrop, ReportError};

fn by_magnitude(a: &f64, b: &f64) -> std::cmp::Ordering {
    a.abs().total_cmp(&b.abs()).then_with(|| a.total_cmp(b))
}

/// The exact sum of `terms`, rounded once to the nearest `f64` with ties to
/// even. A small term therefore survives the cancellation of much larger ones,
/// and the result does not depend on the order of the terms. Returns NaN for a
/// non-finite term and an infinity when the sum is out of range.
///
/// The sum is held as a signed integer in units of 2^-1074, the spacing of the
/// smallest `f64`, so no addition rounds or overflows.
fn reproducible_sum(terms: &[f64]) -> f64 {
    let mut sum = ExactSum::default();
    for &term in terms {
        if !term.is_finite() {
            return f64::NAN;
        }
        sum.push(term);
    }
    sum.rounded()
}

/// Exact accumulation of finite currents, including across groups of taps.
struct ExactSum {
    digits: [i64; Self::DIGITS],
}

impl Default for ExactSum {
    fn default() -> Self {
        Self {
            digits: [0; Self::DIGITS],
        }
    }
}

impl ExactSum {
    // 32-bit digits, least significant first, spanning every finite `f64` with
    // room for carries. The spare upper half of each `i64` defers carrying for
    // up to 2^31 terms.
    const DIGITS: usize = 70;
    const LOW: i64 = u32::MAX as i64;

    fn push(&mut self, term: f64) {
        debug_assert!(term.is_finite());
        let bits = term.to_bits();
        let exponent = ((bits >> 52) & 0x7ff) as usize;
        let fraction = bits & ((1 << 52) - 1);
        let (mantissa, shift) = match exponent {
            0 => (fraction, 0),
            _ => (fraction | 1 << 52, exponent - 1),
        };
        let spread = u128::from(mantissa) << (shift % 32);
        for k in 0..3 {
            let chunk = (spread >> (32 * k)) as i64 & Self::LOW;
            self.digits[shift / 32 + k] += if term < 0.0 { -chunk } else { chunk };
        }
    }

    fn merge(&mut self, other: &Self) {
        for (digit, other) in self.digits.iter_mut().zip(&other.digits) {
            *digit += other;
        }
    }

    fn rounded(&self) -> f64 {
        // Leaves every digit in 0..2^32. The returned carry is -1 when negative.
        let carry_up = |digits: &mut [i64; Self::DIGITS]| {
            digits.iter_mut().fold(0, |carry, digit| {
                let value = *digit + carry;
                *digit = value & Self::LOW;
                value >> 32
            })
        };
        let mut digits = self.digits;
        let negative = carry_up(&mut digits) < 0;
        if negative {
            digits.iter_mut().for_each(|digit| *digit = -*digit);
            carry_up(&mut digits);
        }

        let Some(high) = digits.iter().rposition(|&digit| digit != 0) else {
            return 0.0;
        };
        let top = 32 * high + 31 - (digits[high] as u32).leading_zeros() as usize;
        let bit = |i: usize| (digits[i / 32] >> (i % 32)) as u64 & 1;
        // Keep 53 bits from the top. Below that the integer is the encoding itself.
        let shift = top.saturating_sub(52);
        let mut mantissa = (shift..=top).rev().fold(0, |m, i| m << 1 | bit(i));
        if shift > 0
            && bit(shift - 1) == 1
            && (mantissa & 1 == 1 || (0..shift - 1).any(|i| bit(i) == 1))
        {
            mantissa += 1;
        }
        // The implicit leading bit of `mantissa`, and any carry out of rounding,
        // add into the exponent field.
        let encoded = ((shift as u64) << 52) + mantissa;
        let magnitude = f64::from_bits(encoded.min(f64::INFINITY.to_bits()));
        if negative {
            -magnitude
        } else {
            magnitude
        }
    }
}

/// Bound on how many unpowered components a [`SolveError`] message lists.
pub const MAX_LISTED_ISLANDS: usize = 8;

/// Bound on how many nodes per unpowered component a [`SolveError`] message
/// lists. The error itself always carries every node.
pub const MAX_LISTED_ISLAND_NODES: usize = 16;

/// Identity of a node within one [`Model`], minted by [`Model::add_node`].
///
/// Cloning a model preserves the identifiers of its existing nodes. Nodes
/// added after the clone receive distinct identifiers in each model.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct NodeId {
    index: usize,
    serial: u64,
}

impl NodeId {
    fn new(index: usize) -> Self {
        static NEXT_SERIAL: AtomicU64 = AtomicU64::new(0);
        let serial = NEXT_SERIAL
            .try_update(Ordering::Relaxed, Ordering::Relaxed, |n| n.checked_add(1))
            .expect("node identifier space exhausted");
        Self { index, serial }
    }

    /// Position of the node in [`Model::nodes`].
    pub fn index(self) -> usize {
        self.index
    }
}

/// A named rail point of the network.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Node {
    /// Caller-chosen name, echoed in diagnostics.
    pub name: String,
}

/// Which kind of resistive element a [`Branch`] is.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum BranchKind {
    /// A rail segment on one metal layer.
    Segment,
    /// An inter-layer connection.
    Via,
}

/// A resistive connection between two distinct nodes.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Branch {
    /// First endpoint.
    pub a: NodeId,
    /// Second endpoint.
    pub b: NodeId,
    /// Resistance in ohms.
    pub resistance: f64,
    /// Segment or via.
    pub kind: BranchKind,
}

/// A supply pad.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Pad {
    /// Fixed-voltage boundary condition, in volts.
    Ideal {
        /// Node the pad holds.
        node: NodeId,
        /// Voltage in volts.
        volts: f64,
    },
    /// Open-circuit voltage in volts behind a series resistance in ohms.
    Thevenin {
        /// Node the pad feeds.
        node: NodeId,
        /// Open-circuit voltage in volts.
        volts: f64,
        /// Series resistance in ohms.
        resistance: f64,
    },
}

impl Pad {
    /// The node the pad is attached to.
    pub fn node(&self) -> NodeId {
        match *self {
            Pad::Ideal { node, .. } | Pad::Thevenin { node, .. } => node,
        }
    }
}

/// A load that draws current from a node.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CurrentTap {
    /// Node the current is drawn from.
    pub node: NodeId,
    /// Current in amperes; a positive value draws from the node, a negative
    /// one injects into it.
    pub current: f64,
}

/// Which model list an [`ElementRef`] indexes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ElementKind {
    /// A segment, indexed within [`Model::branches`].
    Segment,
    /// A via, indexed within [`Model::branches`].
    Via,
    /// A pad, indexed within [`Model::pads`].
    Pad,
    /// A current tap, indexed within [`Model::current_taps`].
    CurrentTap,
}

impl fmt::Display for ElementKind {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            ElementKind::Segment => "segment",
            ElementKind::Via => "via",
            ElementKind::Pad => "pad",
            ElementKind::CurrentTap => "current tap",
        })
    }
}

/// Locates one element of a [`Model`]: `index` is its position in the list
/// named by `kind`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct ElementRef {
    /// Segment, via, pad or current tap.
    pub kind: ElementKind,
    /// Position in the matching list.
    pub index: usize,
}

impl fmt::Display for ElementRef {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} #{}", self.kind, self.index)
    }
}

/// The numeric input of an element that failed validation.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Field {
    /// A resistance in ohms.
    Resistance,
    /// A voltage in volts.
    Voltage,
    /// A current in amperes.
    Current,
}

impl Field {
    fn requirement(self) -> &'static str {
        match self {
            Field::Resistance => "finite and positive",
            Field::Voltage | Field::Current => "finite",
        }
    }
}

impl fmt::Display for Field {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Field::Resistance => "resistance",
            Field::Voltage => "voltage",
            Field::Current => "current",
        })
    }
}

/// A node and its name, as carried in diagnostics.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct NodeLabel {
    /// The node.
    pub id: NodeId,
    /// Its name in the model.
    pub name: String,
}

/// One connected component with no resistive path to a supply pad.
///
/// A single node with no branches is an island of its own.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Island {
    /// Every node of the component, in node order.
    pub nodes: Vec<NodeLabel>,
}

/// Why a DC solve did not produce a solution.
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub enum SolveError {
    /// `tolerance` is not finite or not positive.
    InvalidTolerance {
        /// The rejected value.
        tolerance: f64,
    },
    /// `max_iterations` is zero.
    InvalidIterationLimit {
        /// The rejected value.
        max_iterations: usize,
    },
    /// An element names a node the model does not have.
    UnknownNode {
        /// The offending element.
        element: ElementRef,
        /// The identifier that does not belong to this model.
        node: NodeId,
        /// How many nodes the model has.
        node_count: usize,
    },
    /// A branch joins a node to itself.
    DegenerateBranch {
        /// The offending element.
        element: ElementRef,
    },
    /// A resistance, voltage or current is not finite, or a resistance is not
    /// positive.
    InvalidValue {
        /// The offending element.
        element: ElementRef,
        /// Which input.
        field: Field,
        /// The rejected value.
        value: f64,
    },
    /// One node carries ideal pads at two different voltages.
    InconsistentPads {
        /// The node.
        node: NodeLabel,
        /// The first and the conflicting voltage, in volts.
        volts: [f64; 2],
    },
    /// Components with no path to a supply pad were found before solving.
    Unpowered {
        /// Every unpowered component, in node order.
        islands: Vec<Island>,
    },
    /// Equation `row` of the assembled free-node system has a non-finite
    /// coefficient or right-hand side, or a non-positive diagonal, so it is
    /// not a positive-definite conductance row.
    DegenerateSystem {
        /// The free-node equation, in row order.
        row: usize,
    },
    /// The solver used its whole iteration budget without meeting the
    /// residual tolerance.
    NotConverged {
        /// Iterations performed.
        iterations: usize,
        /// True residual `||i - G v||_2` reached.
        residual_norm: f64,
        /// `||i||_2` of the free-node right-hand side.
        rhs_norm: f64,
        /// The relative tolerance that was not met.
        tolerance: f64,
    },
    /// The iteration produced a non-finite or non-positive quantity.
    NumericalBreakdown {
        /// The iteration it happened in.
        iteration: usize,
    },
}

impl fmt::Display for SolveError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidTolerance { tolerance } => write!(
                f,
                "residual tolerance must be finite and positive, got {tolerance}"
            ),
            Self::InvalidIterationLimit { max_iterations } => write!(
                f,
                "iteration limit must be at least 1, got {max_iterations}"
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
            Self::DegenerateBranch { element } => write!(f, "{element} connects a node to itself"),
            Self::InvalidValue {
                element,
                field,
                value,
            } => write!(
                f,
                "{element}: {field} must be {}, got {value}",
                field.requirement()
            ),
            Self::InconsistentPads { node, volts } => write!(
                f,
                "node `{}` carries ideal pads at conflicting voltages {} V and {} V",
                node.name, volts[0], volts[1]
            ),
            Self::Unpowered { islands } => fmt_islands(f, islands),
            Self::DegenerateSystem { row } => write!(
                f,
                "free-node equation {row} has a non-finite coefficient or a non-positive diagonal"
            ),
            Self::NotConverged {
                iterations,
                residual_norm,
                rhs_norm,
                tolerance,
            } => write!(
                f,
                "conjugate gradient stopped after {iterations} iteration(s) with residual \
                 {residual_norm} above {tolerance} of the right-hand side {rhs_norm}"
            ),
            Self::NumericalBreakdown { iteration } => {
                write!(f, "conjugate gradient broke down at iteration {iteration}")
            }
        }
    }
}

impl std::error::Error for SolveError {}

fn fmt_islands(f: &mut fmt::Formatter<'_>, islands: &[Island]) -> fmt::Result {
    let total: usize = islands.iter().map(|island| island.nodes.len()).sum();
    write!(
        f,
        "{} component(s) with no resistive path to a supply pad ({total} node(s) total)",
        islands.len()
    )?;
    for (island, n) in islands.iter().take(MAX_LISTED_ISLANDS).zip(1..) {
        write!(f, "\n  component {n} ({} node(s)): [", island.nodes.len())?;
        for (position, node) in island
            .nodes
            .iter()
            .take(MAX_LISTED_ISLAND_NODES)
            .enumerate()
        {
            if position > 0 {
                f.write_str(", ")?;
            }
            f.write_str(&node.name)?;
        }
        f.write_str("]")?;
        let hidden = island.nodes.len().saturating_sub(MAX_LISTED_ISLAND_NODES);
        if hidden > 0 {
            write!(f, " ... {hidden} more not shown")?;
        }
    }
    let hidden = islands.len().saturating_sub(MAX_LISTED_ISLANDS);
    if hidden > 0 {
        write!(f, "\n  ... {hidden} more component(s) not shown")?;
    }
    Ok(())
}

/// A resistive PDN: nodes, branches, supply pads and current taps.
///
/// Build one with the `add_*` methods and solve it with [`Model::solve`].
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Model {
    nodes: Vec<Node>,
    node_ids: Vec<NodeId>,
    branches: Vec<Branch>,
    pads: Vec<Pad>,
    taps: Vec<CurrentTap>,
}

impl Model {
    /// An empty model.
    pub fn new() -> Self {
        Self::default()
    }

    /// Adds a named node and returns its identifier.
    pub fn add_node(&mut self, name: impl Into<String>) -> NodeId {
        let id = NodeId::new(self.nodes.len());
        self.nodes.push(Node { name: name.into() });
        self.node_ids.push(id);
        id
    }

    /// Adds a same-layer rail segment of `resistance` ohms between `a` and `b`.
    pub fn add_segment(&mut self, a: NodeId, b: NodeId, resistance: f64) -> &mut Self {
        self.add_branch(a, b, resistance, BranchKind::Segment)
    }

    /// Adds an inter-layer via of `resistance` ohms between `a` and `b`.
    pub fn add_via(&mut self, a: NodeId, b: NodeId, resistance: f64) -> &mut Self {
        self.add_branch(a, b, resistance, BranchKind::Via)
    }

    fn add_branch(&mut self, a: NodeId, b: NodeId, resistance: f64, kind: BranchKind) -> &mut Self {
        self.branches.push(Branch {
            a,
            b,
            resistance,
            kind,
        });
        self
    }

    /// Holds `node` at a fixed `volts`.
    pub fn add_ideal_pad(&mut self, node: NodeId, volts: f64) -> &mut Self {
        self.pads.push(Pad::Ideal { node, volts });
        self
    }

    /// Feeds `node` from `volts` behind `resistance` ohms.
    pub fn add_thevenin_pad(&mut self, node: NodeId, volts: f64, resistance: f64) -> &mut Self {
        self.pads.push(Pad::Thevenin {
            node,
            volts,
            resistance,
        });
        self
    }

    /// Draws `current` amperes from `node`; a negative current injects.
    pub fn add_current_sink(&mut self, node: NodeId, current: f64) -> &mut Self {
        self.taps.push(CurrentTap { node, current });
        self
    }

    /// Number of nodes.
    pub fn node_count(&self) -> usize {
        self.nodes.len()
    }

    /// The node with that identifier, if the model has it.
    pub fn node(&self, id: NodeId) -> Option<&Node> {
        (self.node_ids.get(id.index()) == Some(&id)).then(|| &self.nodes[id.index()])
    }

    /// All nodes, in identifier order.
    pub fn nodes(&self) -> &[Node] {
        &self.nodes
    }

    /// All segments and vias, in insertion order.
    pub fn branches(&self) -> &[Branch] {
        &self.branches
    }

    /// All supply pads, in insertion order.
    pub fn pads(&self) -> &[Pad] {
        &self.pads
    }

    /// All current taps, in insertion order.
    pub fn current_taps(&self) -> &[CurrentTap] {
        &self.taps
    }

    /// Solves for the DC node voltages.
    ///
    /// Ideal pads are eliminated as fixed boundary conditions, every component
    /// must reach a supply pad, and the free-node system is solved to
    /// `options.tolerance`. Errors are returned before any iteration.
    pub fn solve(&self, options: &SolveOptions) -> Result<DcSolution, SolveError> {
        if !(options.tolerance.is_finite() && options.tolerance > 0.0) {
            return Err(SolveError::InvalidTolerance {
                tolerance: options.tolerance,
            });
        }
        if options.max_iterations == 0 {
            return Err(SolveError::InvalidIterationLimit { max_iterations: 0 });
        }
        let fixed = self.validate()?;
        let islands = self.unpowered_islands();
        if !islands.is_empty() {
            return Err(SolveError::Unpowered { islands });
        }
        solve::solve(self, &fixed, options)
    }

    /// Checks every element and returns each node's ideal-pad voltage, if any.
    fn validate(&self) -> Result<Vec<Option<f64>>, SolveError> {
        let node_count = self.nodes.len();
        let check = |element: ElementRef, node: NodeId| -> Result<usize, SolveError> {
            if self.node(node).is_some() {
                Ok(node.index())
            } else {
                Err(SolveError::UnknownNode {
                    element,
                    node,
                    node_count,
                })
            }
        };
        let positive = |value: f64| value.is_finite() && value > 0.0;

        for (index, branch) in self.branches.iter().enumerate() {
            let element = ElementRef {
                kind: match branch.kind {
                    BranchKind::Segment => ElementKind::Segment,
                    BranchKind::Via => ElementKind::Via,
                },
                index,
            };
            let a = check(element, branch.a)?;
            let b = check(element, branch.b)?;
            if a == b {
                return Err(SolveError::DegenerateBranch { element });
            }
            if !positive(branch.resistance) {
                return Err(SolveError::InvalidValue {
                    element,
                    field: Field::Resistance,
                    value: branch.resistance,
                });
            }
        }

        let mut fixed = vec![None; node_count];
        for (index, pad) in self.pads.iter().enumerate() {
            let element = ElementRef {
                kind: ElementKind::Pad,
                index,
            };
            match *pad {
                Pad::Ideal { node, volts } => {
                    let i = check(element, node)?;
                    if !volts.is_finite() {
                        return Err(SolveError::InvalidValue {
                            element,
                            field: Field::Voltage,
                            value: volts,
                        });
                    }
                    match fixed[i] {
                        // Both signs of zero describe the same boundary voltage.
                        None => fixed[i] = Some(if volts == 0.0 { 0.0 } else { volts }),
                        Some(previous) if previous == volts => {}
                        Some(previous) => {
                            return Err(SolveError::InconsistentPads {
                                node: NodeLabel {
                                    id: node,
                                    name: self.nodes[i].name.clone(),
                                },
                                volts: [previous, volts],
                            });
                        }
                    }
                }
                Pad::Thevenin {
                    node,
                    volts,
                    resistance,
                } => {
                    check(element, node)?;
                    if !volts.is_finite() {
                        return Err(SolveError::InvalidValue {
                            element,
                            field: Field::Voltage,
                            value: volts,
                        });
                    }
                    if !positive(resistance) {
                        return Err(SolveError::InvalidValue {
                            element,
                            field: Field::Resistance,
                            value: resistance,
                        });
                    }
                }
            }
        }

        for (index, tap) in self.taps.iter().enumerate() {
            let element = ElementRef {
                kind: ElementKind::CurrentTap,
                index,
            };
            check(element, tap.node)?;
            if !tap.current.is_finite() {
                return Err(SolveError::InvalidValue {
                    element,
                    field: Field::Current,
                    value: tap.current,
                });
            }
        }
        Ok(fixed)
    }

    /// Groups the nodes with no resistive path to any supply pad.
    fn unpowered_islands(&self) -> Vec<Island> {
        self.components_without(self.pads.iter().map(Pad::node))
            .into_iter()
            .map(|members| Island {
                nodes: members
                    .into_iter()
                    .map(|index| NodeLabel {
                        id: self.node_ids[index],
                        name: self.nodes[index].name.clone(),
                    })
                    .collect(),
            })
            .collect()
    }

    /// Resistively connected components with no path to any of the given nodes.
    fn components_without(&self, anchors: impl IntoIterator<Item = NodeId>) -> Vec<Vec<usize>> {
        let mut adjacency: Vec<Vec<usize>> = vec![Vec::new(); self.nodes.len()];
        for branch in &self.branches {
            let (a, b) = (branch.a.index(), branch.b.index());
            adjacency[a].push(b);
            adjacency[b].push(a);
        }
        let mut reached = vec![false; self.nodes.len()];
        let mut queue: VecDeque<usize> = VecDeque::new();
        for anchor in anchors {
            let node = anchor.index();
            if !reached[node] {
                reached[node] = true;
                queue.push_back(node);
            }
        }
        while let Some(node) = queue.pop_front() {
            for &next in &adjacency[node] {
                if !reached[next] {
                    reached[next] = true;
                    queue.push_back(next);
                }
            }
        }

        let mut islands = Vec::new();
        for start in 0..self.nodes.len() {
            if reached[start] {
                continue;
            }
            reached[start] = true;
            queue.push_back(start);
            let mut members = Vec::new();
            while let Some(node) = queue.pop_front() {
                members.push(node);
                for &next in &adjacency[node] {
                    if !reached[next] {
                        reached[next] = true;
                        queue.push_back(next);
                    }
                }
            }
            members.sort_unstable();
            islands.push(members);
        }
        islands
    }
}

/// Controls for the iterative solve.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SolveOptions {
    /// Relative residual tolerance: the solve succeeds once the free-node
    /// residual satisfies `||i - G v||_2 <= tolerance * ||i||_2`. Must be
    /// finite and positive.
    pub tolerance: f64,
    /// Iteration budget. Must be at least 1.
    pub max_iterations: usize,
}

impl Default for SolveOptions {
    /// A relative tolerance of `1e-12` and a budget of 10 000 iterations.
    fn default() -> Self {
        Self {
            tolerance: 1e-12,
            max_iterations: 10_000,
        }
    }
}

/// The node voltages of a converged DC solve.
#[derive(Debug, Clone, PartialEq)]
pub struct DcSolution {
    pub(crate) voltages: Vec<(NodeId, f64)>,
    pub(crate) iterations: usize,
    pub(crate) residual_norm: f64,
    pub(crate) rhs_norm: f64,
    pub(crate) tolerance: f64,
}

impl DcSolution {
    /// The voltage of `node` in volts, if it belongs to the solved model.
    pub fn voltage(&self, node: NodeId) -> Option<f64> {
        self.voltages
            .get(node.index())
            .filter(|(id, _)| *id == node)
            .map(|&(_, volts)| volts)
    }

    /// Every node with its voltage in volts, in identifier order.
    pub fn voltages(&self) -> impl Iterator<Item = (NodeId, f64)> + '_ {
        self.voltages.iter().copied()
    }

    /// Conjugate-gradient iterations performed.
    pub fn iterations(&self) -> usize {
        self.iterations
    }

    /// True residual `||i - G v||_2` of the free-node equations, in amperes.
    pub fn residual_norm(&self) -> f64 {
        self.residual_norm
    }

    /// `||i||_2` of the free-node right-hand side, in amperes.
    pub fn rhs_norm(&self) -> f64 {
        self.rhs_norm
    }

    /// The relative tolerance the residual was held to.
    pub fn tolerance(&self) -> f64 {
        self.tolerance
    }
}

#[cfg(test)]
mod tests {
    use super::reproducible_sum;

    #[test]
    fn reproducible_sum_rounds_the_exact_total_once() {
        let half_ulp = f64::EPSILON / 2.0;
        let tiny = f64::from_bits(1);
        for sign in [-1.0, 1.0] {
            for (terms, expected) in [
                // Ties go to even; anything beyond a tie rounds away.
                (vec![1.0, half_ulp], 1.0),
                (vec![1.0 + f64::EPSILON, half_ulp], 1.0 + 2.0 * f64::EPSILON),
                (vec![1.0, half_ulp, tiny], 1.0 + f64::EPSILON),
                (vec![f64::MAX, tiny, -f64::MAX], tiny),
                (vec![f64::MIN_POSITIVE, -tiny], f64::MIN_POSITIVE - tiny),
                (vec![f64::MAX, f64::MAX], f64::INFINITY),
            ] {
                let terms: Vec<f64> = terms.iter().map(|term| sign * term).collect();
                assert_eq!(reproducible_sum(&terms), sign * expected, "{terms:?}");
            }
        }
    }
}
