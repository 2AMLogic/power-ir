//! Bounded, deterministic summary of a [`Report`] as JSON.
//!
//! [`Summary`] reduces the per-instance power of a [`Report`] to what a
//! report reader needs: the component totals of the design, the same totals
//! over the hierarchy of the instance names, and the `k` instances with the
//! highest total power. Its [`fmt::Display`] renders the summary as one line
//! of JSON.
//!
//! # Canonical order
//!
//! Every sum is taken over the instances in ascending instance-name order.
//! [`Report::instances`] is in netlist order, and a floating-point sum
//! depends on the order of its terms, so summing in that order would make
//! the bytes of two equivalent reports differ. In canonical order they are
//! byte-identical, whatever the netlist order and whatever `k` is.
//!
//! # Hierarchy
//!
//! Instance names are slash-separated paths. The groups of `core/alu/u0` are
//! `core` and `core/alu`: every prefix of the path that ends in a slash. A
//! group counts the instances under it at any depth, a name without a slash
//! belongs to no group, and the design total counts every instance exactly
//! once. Groups are listed in ascending path order.
//!
//! # Ranking
//!
//! The ranked list holds the `k` instances with the highest [`Power::total_w`],
//! descending, with equal totals ordered by ascending instance name. It holds
//! `k` entries or `total_count` of them, whichever is fewer, and `truncated`
//! is set when `k` is the fewer. The cap applies to the ranked list only: the
//! design and hierarchy totals always cover every instance.
//!
//! # JSON
//!
//! The layout is fixed: an object of `schema`, `total_count`, `top_k`,
//! `truncated`, `design`, `hierarchy` and `top`, in that order, with no
//! whitespace. It is written by `serde_json`: every power is a number in
//! watts, in a shortest form that round-trips, and strings are escaped as
//! RFC 8259 requires. JSON has no number for a non-finite value:
//! [`Summary::new`] rejects one, and a value made non-finite in a summary
//! afterwards renders as `null`.

use std::cmp::Ordering;
use std::collections::BTreeMap;
use std::fmt;

use serde::Serialize;

use super::{InstancePower, Power, Report};

/// Identifier and version of the JSON a [`Summary`] renders.
const SCHEMA: &str = "power-ir/power-report/1";

/// Power summed over a set of instances, in watts.
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize)]
pub struct PowerTotal {
    /// Sum of the expected leakage power.
    pub leakage_w: f64,
    /// Sum of the internal power.
    pub internal_w: f64,
    /// Sum of the net switching power.
    pub switching_w: f64,
    /// Sum of the total power of the instances, each as [`Power::total_w`]
    /// computes it. Being a sum of its own, it can differ from
    /// `leakage_w + internal_w + switching_w` by rounding.
    pub total_w: f64,
}

impl PowerTotal {
    fn is_finite(self) -> bool {
        self.leakage_w.is_finite()
            && self.internal_w.is_finite()
            && self.switching_w.is_finite()
            && self.total_w.is_finite()
    }
}

/// The instances of a [`Report`] under one hierarchy path.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct HierarchyGroup {
    /// The path, a prefix ending in a slash of every instance name counted.
    pub path: String,
    /// Instances under the path, at any depth.
    pub instance_count: usize,
    /// Sum of their power.
    #[serde(flatten)]
    pub total: PowerTotal,
}

/// One instance of the ranked list of a [`Summary`].
#[derive(Debug, Clone, PartialEq)]
pub struct RankedPower {
    /// Position in the list, starting at 1.
    pub rank: usize,
    /// Instance name.
    pub instance: String,
    /// Power of the instance.
    pub power: Power,
}

/// A bounded summary of a [`Report`]; this module documents its model.
#[derive(Debug, Clone, PartialEq)]
pub struct Summary {
    /// Instances in the summarized report, before any truncation.
    pub total_count: usize,
    /// Cap that was applied to `top`.
    pub top_k: usize,
    /// Whether `top` omits instances: `total_count` exceeds `top_k`.
    pub truncated: bool,
    /// Sum over every instance of the report.
    pub design: PowerTotal,
    /// Groups in ascending path order.
    pub hierarchy: Vec<HierarchyGroup>,
    /// The instances with the highest total power, descending, at most
    /// `top_k` of them.
    pub top: Vec<RankedPower>,
}

/// Why a [`Report`] could not be summarized.
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub enum SummaryError {
    /// Two instances share a name, so there is no canonical order.
    DuplicateInstance {
        /// The repeated instance name.
        instance: String,
    },
    /// A power component or its sum is non-finite for an instance.
    NonFiniteInstancePower {
        /// Instance name.
        instance: String,
    },
    /// Adding an instance made a running total non-finite.
    NonFiniteTotal {
        /// Instance whose contribution overflowed the total.
        instance: String,
    },
}

impl fmt::Display for SummaryError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::DuplicateInstance { instance } => {
                write!(f, "instance name {instance:?} is repeated")
            }
            Self::NonFiniteInstancePower { instance } => {
                write!(f, "power of instance {instance:?} is not finite")
            }
            Self::NonFiniteTotal { instance } => write!(
                f,
                "a summary total is not finite after adding instance {instance:?}"
            ),
        }
    }
}

impl std::error::Error for SummaryError {}

impl Summary {
    /// Summarizes `report`, ranking at most `top_k` instances.
    ///
    /// # Errors
    ///
    /// [`SummaryError::DuplicateInstance`] if two instances of `report`
    /// share a name, and [`SummaryError::NonFiniteInstancePower`] or
    /// [`SummaryError::NonFiniteTotal`] if a power or a running total is
    /// not finite. A [`Report`] from [`analyze`](super::analyze) has
    /// unique instance names and finite instance power.
    ///
    /// # Examples
    ///
    /// ```
    /// use power_ir::power::{InstancePower, Power, Report, Summary};
    ///
    /// let report = Report {
    ///     instances: vec![
    ///         InstancePower {
    ///             instance: "core/alu/u1".into(),
    ///             power: Power { switching_w: 0.03, ..Power::default() },
    ///         },
    ///         InstancePower {
    ///             instance: "core/alu/u0".into(),
    ///             power: Power { switching_w: 0.01, ..Power::default() },
    ///         },
    ///         InstancePower {
    ///             instance: "io/u0".into(),
    ///             power: Power { switching_w: 0.02, ..Power::default() },
    ///         },
    ///     ],
    ///     total: Power::default(),
    /// };
    /// let summary = Summary::new(&report, 2).unwrap();
    ///
    /// let paths: Vec<&str> = summary.hierarchy.iter().map(|group| group.path.as_str()).collect();
    /// assert_eq!(paths, ["core", "core/alu", "io"]);
    /// let top: Vec<&str> = summary.top.iter().map(|ranked| ranked.instance.as_str()).collect();
    /// assert_eq!(top, ["core/alu/u1", "io/u0"]);
    /// assert!(summary.truncated);
    /// assert!(summary.to_string().starts_with(
    ///     "{\"schema\":\"power-ir/power-report/1\",\"total_count\":3,\"top_k\":2,\"truncated\":true,"
    /// ));
    /// ```
    pub fn new(report: &Report, top_k: usize) -> Result<Self, SummaryError> {
        let mut order: Vec<&InstancePower> = report.instances.iter().collect();
        order.sort_unstable_by(|a, b| a.instance.cmp(&b.instance));
        if let Some(duplicate) = order
            .windows(2)
            .find_map(|pair| (pair[0].instance == pair[1].instance).then_some(pair[1]))
        {
            return Err(SummaryError::DuplicateInstance {
                instance: duplicate.instance.clone(),
            });
        }
        for entry in &order {
            if !entry.power.is_finite() {
                return Err(SummaryError::NonFiniteInstancePower {
                    instance: entry.instance.clone(),
                });
            }
        }

        let mut design = PowerTotal::default();
        let mut groups: BTreeMap<&str, (usize, PowerTotal)> = BTreeMap::new();
        for entry in &order {
            add(&mut design, entry)?;
            let name = entry.instance.as_str();
            for (slash, _) in name.match_indices('/') {
                let group = groups.entry(&name[..slash]).or_default();
                group.0 += 1;
                add(&mut group.1, entry)?;
            }
        }

        let mut ranked = order.clone();
        ranked.sort_unstable_by(|a, b| {
            b.power
                .total_w()
                .partial_cmp(&a.power.total_w())
                .unwrap_or(Ordering::Equal)
                .then_with(|| a.instance.cmp(&b.instance))
        });
        Ok(Self {
            total_count: order.len(),
            top_k,
            truncated: ranked.len() > top_k,
            design,
            hierarchy: groups
                .into_iter()
                .map(|(path, (instance_count, total))| HierarchyGroup {
                    path: path.to_owned(),
                    instance_count,
                    total,
                })
                .collect(),
            top: ranked
                .iter()
                .take(top_k)
                .enumerate()
                .map(|(index, entry)| RankedPower {
                    rank: index + 1,
                    instance: entry.instance.clone(),
                    power: entry.power,
                })
                .collect(),
        })
    }
}

/// Adds `entry` to `total`, which is finite before the addition.
fn add(total: &mut PowerTotal, entry: &InstancePower) -> Result<(), SummaryError> {
    total.leakage_w += entry.power.leakage_w;
    total.internal_w += entry.power.internal_w;
    total.switching_w += entry.power.switching_w;
    total.total_w += entry.power.total_w();
    if total.is_finite() {
        Ok(())
    } else {
        Err(SummaryError::NonFiniteTotal {
            instance: entry.instance.clone(),
        })
    }
}

/// The JSON layout of a [`Summary`], in field order.
#[derive(Serialize)]
struct SummaryJson<'a> {
    schema: &'static str,
    total_count: usize,
    top_k: usize,
    truncated: bool,
    design: PowerTotal,
    hierarchy: &'a [HierarchyGroup],
    top: Vec<RankedJson<'a>>,
}

/// The JSON layout of a [`RankedPower`], with its computed total.
#[derive(Serialize)]
struct RankedJson<'a> {
    rank: usize,
    instance: &'a str,
    #[serde(flatten)]
    power: PowerTotal,
}

impl fmt::Display for Summary {
    /// Renders the summary as one line of JSON, as this module documents.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let json = SummaryJson {
            schema: SCHEMA,
            total_count: self.total_count,
            top_k: self.top_k,
            truncated: self.truncated,
            design: self.design,
            hierarchy: &self.hierarchy,
            top: self
                .top
                .iter()
                .map(|entry| RankedJson {
                    rank: entry.rank,
                    instance: &entry.instance,
                    power: PowerTotal {
                        leakage_w: entry.power.leakage_w,
                        internal_w: entry.power.internal_w,
                        switching_w: entry.power.switching_w,
                        total_w: entry.power.total_w(),
                    },
                })
                .collect(),
        };
        f.write_str(&serde_json::to_string(&json).map_err(|_| fmt::Error)?)
    }
}
