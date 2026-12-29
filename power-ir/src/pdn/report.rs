//! Deterministic JSON summary of a solved DC PDN.
//!
//! [`Model::ir_drop_report`] reduces a model and its [`DcSolution`] to the
//! node-voltage extrema, the worst IR drop against a nominal supply voltage,
//! the net supply current and a bounded list of the worst-drop nodes.
//! [`IrDropReport::to_json`] renders it as one line of JSON with a fixed field
//! order, so the same model always yields the same bytes.

use std::fmt;

use serde::{Deserialize, Serialize};

use super::{reproducible_sum, DcSolution, Model};

/// One solved node of an [`IrDropReport`], identified by its name and its
/// position in [`Model::nodes`] rather than by its process-local serial.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct NodeDrop {
    /// Position of the node in the model.
    pub index: usize,
    /// The node's name in the model.
    pub name: String,
    /// Node voltage in volts.
    pub voltage: f64,
    /// Signed drop `V_supply - voltage` in millivolts.
    pub drop_mv: f64,
    /// Signed drop `V_supply - voltage` as a percentage of the nominal
    /// supply voltage.
    pub drop_percent: f64,
}

/// The IR-drop summary of one solved PDN.
///
/// Every value is a JSON number, except the extrema and the worst drop of an
/// empty solution, which are `null`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct IrDropReport {
    /// Nominal supply voltage the drops refer to, in volts.
    pub supply_volts: f64,
    /// Number of solved nodes, listed or not.
    pub node_count: usize,
    /// Lowest solved node voltage in volts.
    pub min_voltage: Option<f64>,
    /// Highest solved node voltage in volts.
    pub max_voltage: Option<f64>,
    /// The solved node with the largest signed drop.
    pub worst_drop: Option<NodeDrop>,
    /// Net current the supplies deliver to the network in amperes: the signed
    /// sum of the current taps, positive when the network draws current.
    pub supply_current_a: f64,
    /// Greatest number of nodes `worst_drop_nodes` may list.
    pub max_items: usize,
    /// Whether solved nodes are missing from `worst_drop_nodes`.
    pub truncated: bool,
    /// The solved nodes by descending drop, ties by node index, at most
    /// `max_items` of them.
    pub worst_drop_nodes: Vec<NodeDrop>,
}

/// Why an IR-drop report could not be produced.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub enum ReportError {
    /// `supply_volts` is not finite or not positive.
    InvalidSupplyVoltage {
        /// The rejected value.
        supply_volts: f64,
    },
    /// The solution carries a node the model does not have.
    UnknownNode {
        /// Index of the foreign node.
        index: usize,
    },
    /// A derived value is not finite, so it has no JSON number.
    NonFinite {
        /// The node whose drop is not finite, or `None` for the supply
        /// current.
        node: Option<usize>,
    },
}

impl fmt::Display for ReportError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Self::InvalidSupplyVoltage { supply_volts } => write!(
                f,
                "nominal supply voltage must be finite and positive, got {supply_volts}"
            ),
            Self::UnknownNode { index } => write!(
                f,
                "the solution has a node at index {index} that the model does not have"
            ),
            Self::NonFinite { node } => match node {
                None => f.write_str("the total supply current is not finite"),
                Some(index) => {
                    write!(f, "the IR drop of the node at index {index} is not finite")
                }
            },
        }
    }
}

impl std::error::Error for ReportError {}

impl Model {
    /// Summarizes `solution`, a DC solve of this model, against the nominal
    /// supply voltage `supply_volts`.
    ///
    /// Every drop is the signed difference `supply_volts - V_node`: a node
    /// held above the nominal supply has a negative drop and ranks after every
    /// node below it, and the worst drop is the largest of them. The nominal
    /// voltage is the caller's reference rather than a pad voltage, and every
    /// solved node takes part, so a model that also carries a return rail
    /// ranks those nodes first. The extrema, the worst drop and the supply
    /// current cover every solved node; `worst_drop_nodes` lists at most
    /// `max_items` of them by descending drop, ties by node index.
    ///
    /// The solution must come from the current state of this model. Solve
    /// again after changing the model, since the report reads voltages from
    /// the solution and current taps from the model.
    pub fn ir_drop_report(
        &self,
        solution: &DcSolution,
        supply_volts: f64,
        max_items: usize,
    ) -> Result<IrDropReport, ReportError> {
        if !(supply_volts.is_finite() && supply_volts > 0.0) {
            return Err(ReportError::InvalidSupplyVoltage { supply_volts });
        }
        let mut ranked = Vec::with_capacity(solution.voltages.len());
        for (id, voltage) in solution.voltages() {
            let Some(node) = self.node(id) else {
                return Err(ReportError::UnknownNode { index: id.index() });
            };
            let drop_volts = supply_volts - voltage;
            ranked.push((
                drop_volts,
                NodeDrop {
                    index: id.index(),
                    name: node.name.clone(),
                    voltage,
                    drop_mv: drop_volts * 1000.0,
                    drop_percent: drop_volts / supply_volts * 100.0,
                },
            ));
        }
        let currents: Vec<f64> = self.current_taps().iter().map(|tap| tap.current).collect();
        let supply_current_a = reproducible_sum(&currents);
        if !supply_current_a.is_finite() {
            return Err(ReportError::NonFinite { node: None });
        }
        if let Some((_, node)) = ranked
            .iter()
            .find(|(_, node)| !(node.drop_mv.is_finite() && node.drop_percent.is_finite()))
        {
            return Err(ReportError::NonFinite {
                node: Some(node.index),
            });
        }
        // Rank by the unscaled signed drop: the scaled `drop_mv` can round two
        // different drops to the same value and hide the true worst node.
        ranked.sort_by(|(da, a), (db, b)| db.total_cmp(da).then_with(|| a.index.cmp(&b.index)));
        let node_count = ranked.len();
        let worst_drop = ranked.first().map(|(_, node)| node.clone());
        let min_voltage = ranked.iter().map(|(_, node)| node.voltage).reduce(f64::min);
        let max_voltage = ranked.iter().map(|(_, node)| node.voltage).reduce(f64::max);
        let worst_drop_nodes = ranked
            .into_iter()
            .take(max_items)
            .map(|(_, node)| node)
            .collect();
        Ok(IrDropReport {
            supply_volts,
            node_count,
            min_voltage,
            max_voltage,
            worst_drop,
            supply_current_a,
            max_items,
            truncated: node_count > max_items,
            worst_drop_nodes,
        })
    }
}

impl IrDropReport {
    /// The report as one line of JSON, with the fields in declaration order.
    pub fn to_json(&self) -> String {
        serde_json::to_string(self).expect("an IR-drop report serializes")
    }
}
