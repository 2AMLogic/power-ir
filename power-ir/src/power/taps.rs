//! Current-sink taps of a PDN model, derived from gate power.
//!
//! [`current_taps`] turns every instance of a [`Report`] into a
//! [`CurrentTap`] on the PDN node the caller maps it to: an instance whose
//! total power is `P` draws `I_tap = P / V_dd` from its node, as a positive
//! current. The taps are those of the target [`Model`], so applying them is
//! one [`Model::add_current_sink`] per tap. Instances that share a node
//! share one tap whose current is their sum, so the total sink current is
//! the same wherever the instances draw it from.
//!
//! The mapping is explicit, a [`TapMapping`] per instance, and a [`NodeId`]
//! belongs only to the [`Model`] that minted it and to that model's clones.
//! Every instance of the report needs exactly one mapping; a mapping that
//! names no instance of the report is not used. The taps cover every
//! instance of the report, whatever a [`Summary`](super::Summary) ranks.
//!
//! The taps are the whole load of the report, averaged over a cycle.
//! [`current_waveforms`](super::current_waveforms) spreads the same load
//! over the cycle as the waveforms a transient run takes instead; installing
//! both on one model counts the load twice.
//!
//! # Examples
//!
//! Two instances draw 10 mW and 20 mW from one load node behind a 2 Ω
//! segment from a 1 V pad, so the node sits 60 mV below the pad:
//!
//! ```
//! use power_ir::pdn::{Model, SolveOptions};
//! use power_ir::power::{current_taps, InstancePower, Power, Report, TapMapping};
//!
//! let report = Report {
//!     instances: vec![
//!         InstancePower {
//!             instance: "u1".into(),
//!             power: Power { switching_w: 0.010, ..Power::default() },
//!         },
//!         InstancePower {
//!             instance: "u2".into(),
//!             power: Power { switching_w: 0.020, ..Power::default() },
//!         },
//!     ],
//!     total: Power::default(),
//! };
//! let mut pdn = Model::new();
//! let pad = pdn.add_node("pad");
//! let load = pdn.add_node("load");
//! pdn.add_segment(pad, load, 2.0);
//! pdn.add_ideal_pad(pad, 1.0);
//! let mapping = [
//!     TapMapping { instance: "u1".into(), node: load },
//!     TapMapping { instance: "u2".into(), node: load },
//! ];
//!
//! let taps = current_taps(&report, &pdn, 1.0, &mapping).unwrap();
//! assert_eq!(taps.len(), 1);
//! assert!((taps[0].current - 0.030).abs() < 1e-15);
//!
//! for tap in &taps {
//!     pdn.add_current_sink(tap.node, tap.current);
//! }
//! let solution = pdn.solve(&SolveOptions::default()).unwrap();
//! assert!((solution.voltage(load).unwrap() - 0.94).abs() < 1e-9);
//! ```

use std::collections::{BTreeMap, HashMap};
use std::fmt;

use super::Report;
use crate::pdn::{CurrentTap, Model, NodeId};

/// One entry of an instance-to-PDN-node mapping.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TapMapping {
    /// Instance name, as in [`Report::instances`].
    pub instance: String,
    /// Node of the PDN model the instance draws from.
    pub node: NodeId,
}

/// Why the current taps of a [`Report`] could not be derived.
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub enum TapError {
    /// The supply voltage is not finite or not positive.
    InvalidSupplyVoltage {
        /// The voltage in volts.
        supply_v: f64,
    },
    /// An instance of the report has no mapping.
    MissingMapping {
        /// Instance name.
        instance: String,
    },
    /// An instance has two mappings.
    DuplicateMapping {
        /// Instance name.
        instance: String,
    },
    /// A mapping names a node the model does not have.
    UnknownNode {
        /// Instance name.
        instance: String,
        /// The identifier that does not belong to the model.
        node: NodeId,
    },
    /// The current of an instance, its power over the supply voltage, is
    /// not finite.
    NonFiniteCurrent {
        /// Instance name.
        instance: String,
        /// The current in amperes.
        current: f64,
    },
    /// The summed current of a node is not finite.
    NonFiniteNodeCurrent {
        /// The node.
        node: NodeId,
        /// The current in amperes.
        current: f64,
    },
}

impl fmt::Display for TapError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidSupplyVoltage { supply_v } => {
                write!(f, "supply voltage {supply_v} V is not finite and positive")
            }
            Self::MissingMapping { instance } => {
                write!(f, "instance {instance:?} has no PDN node mapping")
            }
            Self::DuplicateMapping { instance } => {
                write!(f, "instance {instance:?} has two PDN node mappings")
            }
            Self::UnknownNode { instance, node } => write!(
                f,
                "mapping of instance {instance:?} names node {}, which does not belong to the PDN model",
                node.index()
            ),
            Self::NonFiniteCurrent { instance, current } => {
                write!(f, "current {current} A of instance {instance:?} is not finite")
            }
            Self::NonFiniteNodeCurrent { node, current } => write!(
                f,
                "current {current} A drawn from node {} is not finite",
                node.index()
            ),
        }
    }
}

impl std::error::Error for TapError {}

/// Derives the current-sink taps of `report` on `model` at `supply_v` volts.
///
/// The instances are visited in the order of [`Report::instances`] and the
/// taps are returned in node order, one per node an instance maps to.
///
/// # Errors
///
/// The first defect found: a `supply_v` that is not finite and positive; an
/// instance named twice in `mapping`; then, for each instance of the report
/// in turn, a missing mapping, a node `model` does not have, or a current
/// that is not finite; and the summed current of a node that is not finite.
pub fn current_taps(
    report: &Report,
    model: &Model,
    supply_v: f64,
    mapping: &[TapMapping],
) -> Result<Vec<CurrentTap>, TapError> {
    if !(supply_v.is_finite() && supply_v > 0.0) {
        return Err(TapError::InvalidSupplyVoltage { supply_v });
    }
    let mut nodes = HashMap::with_capacity(mapping.len());
    for entry in mapping {
        if nodes.insert(entry.instance.as_str(), entry.node).is_some() {
            return Err(TapError::DuplicateMapping {
                instance: entry.instance.clone(),
            });
        }
    }
    let mut taps: BTreeMap<NodeId, f64> = BTreeMap::new();
    for entry in &report.instances {
        let Some(&node) = nodes.get(entry.instance.as_str()) else {
            return Err(TapError::MissingMapping {
                instance: entry.instance.clone(),
            });
        };
        if model.node(node).is_none() {
            return Err(TapError::UnknownNode {
                instance: entry.instance.clone(),
                node,
            });
        }
        let current = entry.power.total_w() / supply_v;
        if !current.is_finite() {
            return Err(TapError::NonFiniteCurrent {
                instance: entry.instance.clone(),
                current,
            });
        }
        let sum = taps.entry(node).or_insert(0.0);
        *sum += current;
        if !sum.is_finite() {
            return Err(TapError::NonFiniteNodeCurrent {
                node,
                current: *sum,
            });
        }
    }
    Ok(taps
        .into_iter()
        .map(|(node, current)| CurrentTap { node, current })
        .collect())
}
