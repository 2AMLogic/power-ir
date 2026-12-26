//! Electromigration checks for a solved resistive network.
//!
//! [`Check::analyze`] takes signed DC currents from [`Model::currents`].
//! For the sole feed to a pad-free region it uses the net tap current,
//! which avoids losing precision in the difference of solved node voltages.
//! Mesh currents that can affect the verdict, maximum or hotspot list are
//! refined to binary64 precision. Each layer limit is checked against the current
//! magnitude, using optional RMS and peak measurements only when provided.
//! A violation is one branch and statistic over its limit. IR drop is informational.

use std::cmp::Ordering;
use std::collections::BTreeMap;
use std::fmt;

use serde::{Deserialize, Serialize};

use crate::pdn::{CurrentsError, DcSolution, Model, NodeDrop, ReportError, SignoffCurrents};

mod rules;
pub use rules::{Basis, BranchSpec, Geometry, LayerRule};

/// Technology and operating conditions for one signoff report.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Check {
    /// Nominal voltage for [`Model::ir_drop_report`].
    pub supply_volts: f64,
    /// Absolute operating temperature in kelvin.
    pub operating_k: f64,
    /// Maximum number of individual violations to list, possibly zero.
    pub max_violations: usize,
    /// One rule per metal or via layer name.
    #[serde(deserialize_with = "rules::deserialize_layers")]
    pub layers: BTreeMap<String, LayerRule>,
}

/// EM verdict over all checked currents, independent of truncation.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum Status {
    Pass,
    Fail,
}

/// Current statistic, in tie-breaking order.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum Statistic {
    Dc,
    Rms,
    Peak,
}

/// One exceeded limit, expressed in total branch amperes.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Hotspot {
    /// Zero-based position in [`Model::branches`].
    pub branch_index: usize,
    /// `metal` or `via`.
    pub kind: &'static str,
    /// Name of the checked layer.
    pub layer: String,
    /// Which current was over its limit.
    pub statistic: Statistic,
    /// Current magnitude in amperes.
    pub current_a: f64,
    /// Allowed amperes at operating temperature.
    pub current_limit_a: f64,
    /// Remaining headroom in amperes, negative for violations.
    pub margin_a: f64,
    /// Current magnitude divided by the allowed current.
    pub ratio: f64,
}

impl Hotspot {
    fn rank(&self, other: &Self) -> Ordering {
        other
            .ratio
            .total_cmp(&self.ratio)
            .then_with(|| self.layer.cmp(&other.layer))
            .then_with(|| self.branch_index.cmp(&other.branch_index))
            .then_with(|| self.statistic.cmp(&other.statistic))
    }
}

/// Combined IR/EM signoff report. Only the hotspot list is truncated.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Report {
    /// Fails if any current exceeds its limit.
    pub status: Status,
    /// Largest signed drop relative to the nominal supply, if any nodes exist.
    pub worst_drop: Option<NodeDrop>,
    /// Maximum utilization, including passing branches. Absent for no branches.
    pub worst_em_ratio: Option<f64>,
    /// Number of violated limits before truncation.
    pub total_violations: usize,
    /// Requested bound.
    pub max_violations: usize,
    /// Whether any violations were omitted.
    pub truncated: bool,
    /// Highest ratios first, then layer, branch index and statistic.
    pub hotspots: Vec<Hotspot>,
}

impl Report {
    /// One line of JSON with fields in declaration order.
    pub fn to_json(&self) -> String {
        serde_json::to_string(self).expect("a signoff report serializes")
    }

    fn check_current(
        &mut self,
        branch_index: usize,
        spec: &BranchSpec,
        statistic: Statistic,
        current_a: f64,
        current_limit_a: f64,
    ) -> Result<(), &'static str> {
        let ratio = current_a / current_limit_a;
        if !ratio.is_finite() {
            return Err("non-finite current or utilization");
        }
        self.worst_em_ratio = Some(self.worst_em_ratio.unwrap_or(0.0).max(ratio));
        if current_a <= current_limit_a {
            return Ok(());
        }
        self.status = Status::Fail;
        self.total_violations += 1;
        self.truncated = self.total_violations > self.max_violations;
        if self.max_violations == 0 {
            return Ok(());
        }
        self.hotspots.push(Hotspot {
            branch_index,
            kind: match spec.geometry {
                Geometry::Width(_) => "metal",
                Geometry::Cuts(_) => "via",
            },
            layer: spec.layer.clone(),
            statistic,
            current_a,
            current_limit_a,
            margin_a: current_limit_a - current_a,
            ratio,
        });
        // At 2K candidates, discard the lower half. Each discarded violation
        // already ranks behind K others, even before checking the rest.
        if self.hotspots.len() == self.max_violations.saturating_mul(2) {
            self.hotspots
                .select_nth_unstable_by(self.max_violations, Hotspot::rank);
            self.hotspots.truncate(self.max_violations);
        }
        Ok(())
    }
}

/// A rejected check produces no partial verdict.
#[derive(Debug)]
#[non_exhaustive]
pub enum CheckError {
    Currents(CurrentsError),
    IrDrop(ReportError),
    OperatingTemperature,
    Layer { layer: String, reason: &'static str },
    Branch { index: usize, reason: String },
}

impl CheckError {
    fn branch(index: usize, spec: &BranchSpec, reason: &str) -> Self {
        Self::Branch {
            index,
            reason: format!("layer {:?}: {reason}", spec.layer),
        }
    }
}

impl fmt::Display for CheckError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Currents(e) => e.fmt(f),
            Self::IrDrop(e) => e.fmt(f),
            Self::OperatingTemperature => f.write_str("operating_k must be finite and positive"),
            Self::Layer { layer, reason } => write!(f, "layer {layer:?}: {reason}"),
            Self::Branch { index, reason } => write!(f, "branch {index}: {reason}"),
        }
    }
}

impl std::error::Error for CheckError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Currents(e) => Some(e),
            Self::IrDrop(e) => Some(e),
            _ => None,
        }
    }
}

impl Check {
    /// Checks each branch of `model` with its corresponding [`BranchSpec`].
    /// Supply a fresh solution after changing the network. Missing or extra
    /// specifications, unknown layers and invalid values are input errors.
    pub fn analyze(
        &self,
        model: &Model,
        solution: &DcSolution,
        specs: &[BranchSpec],
    ) -> Result<Report, CheckError> {
        let branches = model.branches();
        if specs.len() != branches.len() {
            return Err(CheckError::Branch {
                index: specs.len().min(branches.len()),
                reason: format!(
                    "expected {} specifications, got {}",
                    branches.len(),
                    specs.len()
                ),
            });
        }
        if !self.operating_k.is_finite() || self.operating_k <= 0.0 {
            return Err(CheckError::OperatingTemperature);
        }
        let mut rules = BTreeMap::new();
        for (name, rule) in &self.layers {
            let limits =
                rule.operating_limits(self.operating_k)
                    .map_err(|reason| CheckError::Layer {
                        layer: name.clone(),
                        reason,
                    })?;
            rules.insert(name, limits);
        }
        let mut currents = SignoffCurrents::new(model, solution).map_err(CheckError::Currents)?;
        let ir = model
            .ir_drop_report(solution, self.supply_volts, 0)
            .map_err(CheckError::IrDrop)?;
        let mut report = Report {
            status: Status::Pass,
            worst_drop: ir.worst_drop,
            worst_em_ratio: None,
            total_violations: 0,
            max_violations: self.max_violations,
            truncated: false,
            hotspots: Vec::new(),
        };
        let mut dc_limits = Vec::with_capacity(specs.len());
        let mut max_lower_ratio = 0.0_f64;
        for (index, spec) in specs.iter().enumerate() {
            let error = |reason: &str| CheckError::branch(index, spec, reason);
            let rule = rules.get(&spec.layer).ok_or_else(|| error("no rule"))?;
            let kind = branches[index].kind;
            let dimension = spec.dimension(kind, rule.basis).map_err(error)?;
            let limit_a = |rate: &rules::AmpereRate| {
                rules::positive(rate.amperes(dimension), "current limit out of range")
                    .map_err(error)
            };
            let dc_limit = limit_a(&rule.dc)?;
            let (lower, upper) = currents.bounds(index);
            max_lower_ratio = max_lower_ratio.max(lower / dc_limit);
            dc_limits.push((dc_limit, upper));
            for (statistic, current, limit) in [
                (Statistic::Rms, spec.rms_a, &rule.rms),
                (Statistic::Peak, spec.peak_a, &rule.peak),
            ] {
                if let (Some(amps), Some(limit)) = (current, limit) {
                    report
                        .check_current(index, spec, statistic, amps, limit_a(limit)?)
                        .map_err(error)?;
                }
            }
        }
        // Use bounds from every branch before refining any DC current. A
        // passing branch strictly below the design-wide lower bound cannot set
        // the maximum. Ties can be skipped once the report has that ratio.
        for (index, (spec, (limit, upper))) in specs.iter().zip(dc_limits).enumerate() {
            let upper_ratio = upper / limit;
            let cannot_set_max = upper_ratio < max_lower_ratio
                || report.worst_em_ratio.is_some_and(|max| upper_ratio <= max);
            if upper <= limit && cannot_set_max {
                continue;
            }
            let dc = currents.magnitude(index).map_err(CheckError::Currents)?;
            report
                .check_current(index, spec, Statistic::Dc, dc, limit)
                .map_err(|reason| CheckError::branch(index, spec, reason))?;
        }
        report.hotspots.sort_unstable_by(Hotspot::rank);
        report.hotspots.truncate(self.max_violations);
        Ok(report)
    }
}
