//! Switching-current waveforms of a gate-power report for the transient
//! droop solver.
//!
//! [`current_taps`](super::current_taps) gives every node one constant current: the average of
//! its instances over a cycle. Loads with the same average draw different
//! peak currents when their switching coincides, and only a waveform carries
//! that to [`Model::transient`]. [`current_waveforms`] derives one
//! [`Waveform`] per mapped node from the same [`Report`], the same
//! [`TapMapping`]s and the same supply voltage as the taps, once the caller
//! says when each instance switches: a [`SwitchingTiming`] with the cycle
//! period, a [`SwitchingWindow`] per instance and the number of cycles. The
//! result models the timing of an average cycle: every cycle is the same,
//! and in it each instance draws the power [`analyze`](super::analyze) found
//! for it, at the time the caller gives it.
//!
//! # The current of one instance
//!
//! Over a cycle of `T` seconds at a supply of `V` volts, an instance whose
//! [`Power`] is leakage `L`, internal `N` and switching `S` watts draws:
//!
//! - a constant `L / V` amperes, from time zero to the end of the waveform;
//! - one triangle over its window, which opens `start` seconds into the
//!   cycle and lasts `duration` seconds. The current rises linearly from
//!   zero at `start` to `2 (N + S) T / (V duration)` at the midpoint and
//!   falls linearly to zero at `start + duration`.
//!
//! The triangle's signed area is `(N + S) T / V` ampere-seconds, the charge
//! the two dynamic components move per cycle, so its mean over the cycle is
//! `(N + S) / V`: with the leakage, the current of the instance's tap. A
//! negative `N`, which Liberty tables allow, makes a negative triangle that
//! injects; the sign is kept, nothing is clamped, and the energy accounting
//! closes. An instance with `N + S = 0` draws no triangle. Which edge an
//! internal energy belongs to, and how a net's switching spreads over the
//! window, are not modeled: the window is the caller's and the dynamic power
//! is spread over it whatever its source.
//!
//! Everything is SI: seconds, amperes, ampere-seconds. A positive current
//! draws from the node, as for [`CurrentTap`](crate::pdn::CurrentTap) and for
//! [`Waveform`].
//!
//! # The waveform of a node
//!
//! The instances mapped to a node add pointwise, so two windows that overlap
//! add their triangles where they overlap. The waveform is piecewise linear,
//! with points at time zero, at the start, midpoint and end of every window
//! and at the period, in time order; the waveforms come in node order, one
//! per node an instance maps to. Every point is the node's leakage plus its
//! triangles there, added over [`Report::instances`] in order, so the same
//! report, timing and mapping give the same waveform whatever the order of
//! the mapping and of the windows.
//!
//! At time zero and at the period the current is the node's leakage alone,
//! because every window lies within the cycle and every triangle is zero at
//! its ends. The operating point of a transient run is therefore the one the
//! leakage settles, and the triangles move the node away from it. A window
//! that opens at time zero or ends at the period is allowed and makes no
//! jump.
//!
//! # Several cycles
//!
//! [`SwitchingTiming::cycles`] repeats the cycle. The points of cycle `k`
//! are those of the first cycle, `k T` seconds later, and the point two
//! cycles share is written once. Since consecutive cycles join on the
//! leakage with no jump, a run may stop anywhere up to `cycles * T`. The
//! solver holds the last value after the last point, which is the leakage,
//! so a run that continues past `cycles * T` sees cycles without switching:
//! stop it there or ask for more cycles.
//!
//! # One load, counted once
//!
//! A waveform is the whole modeled load of its node, leakage and dynamic
//! power together, with the same cycle mean as the node's tap. Installing
//! the [`current_taps`](super::current_taps) of the same report on the same model as well counts
//! that load twice. Use the taps for a DC solve and the waveforms for a
//! transient one.
//!
//! # Refusals
//!
//! Every defect is a [`WaveformError`] and names its instance where it has
//! one: a supply voltage or a period that is not finite and positive, a
//! timing of no cycle, an instance named twice in the mapping or in the
//! windows; then, for each instance of the report in turn, a missing mapping,
//! a node the model does not have, no window when [`Untimed::Reject`] is
//! set, a window that is not finite, has no positive duration at its start,
//! opens before the cycle or ends after it, or a leakage current or peak
//! that is not finite; and the summed current of a node that is not finite.
//! A window that names no instance of the report is not used.
//!
//! # Examples
//!
//! One instance of 2 mW leakage and 18 mW switching over a 1 ns cycle at
//! 1 V, switching from 200 ps for 200 ps: a leakage of 2 mA, a triangle of
//! area 18 pC and so a peak of 180 mA, drawn from a node behind 0.1 ohm
//! from 1 V and decoupled by 1 nF:
//!
//! ```
//! use power_ir::pdn::transient::{Dynamics, Method, TransientOptions};
//! use power_ir::pdn::{Model, SolveOptions};
//! use power_ir::power::{
//!     current_waveforms, InstancePower, Power, Report, SwitchingTiming, SwitchingWindow,
//!     TapMapping, Untimed,
//! };
//!
//! let report = Report {
//!     instances: vec![InstancePower {
//!         instance: "u1".into(),
//!         power: Power { leakage_w: 0.002, switching_w: 0.018, ..Power::default() },
//!     }],
//!     total: Power::default(),
//! };
//! let mut pdn = Model::new();
//! let pad = pdn.add_node("pad");
//! let load = pdn.add_node("load");
//! pdn.add_segment(pad, load, 0.1).add_ideal_pad(pad, 1.0);
//! let timing = SwitchingTiming {
//!     period_s: 1e-9,
//!     cycles: 1,
//!     untimed: Untimed::Reject,
//!     windows: vec![SwitchingWindow { instance: "u1".into(), start_s: 2e-10, duration_s: 2e-10 }],
//! };
//! let mapping = [TapMapping { instance: "u1".into(), node: load }];
//!
//! let waveforms = current_waveforms(&report, &pdn, 1.0, &timing, &mapping)?;
//! assert_eq!(waveforms.len(), 1);
//! let points = &waveforms[0].points;
//! // Time zero, the start, midpoint and end of the window, and the period.
//! let at: Vec<f64> = points.iter().map(|&(at, _)| at).collect();
//! assert_eq!(at, [0.0, 2e-10, 3e-10, 4e-10, 1e-9]);
//! // Leakage alone at time zero and at the period, leakage and peak between.
//! assert!((points[0].1 - 0.002).abs() < 1e-18);
//! assert!((points[2].1 - 0.182).abs() < 1e-14);
//! assert_eq!(points[4].1, points[0].1);
//!
//! let mut dynamics = Dynamics::new();
//! dynamics.add_capacitor(load, 1e-9, 0.0);
//! dynamics.waveforms = waveforms;
//! let options = TransientOptions {
//!     method: Method::TrBdf2,
//!     step: 1e-12,
//!     stop: 1e-9,
//!     solve: SolveOptions::default(),
//!     max_items: 8,
//! };
//! let result = pdn.transient(&dynamics, &options, &[load])?;
//! let droop = &result.nodes[0];
//! // The pulse drives the node down from its operating point, by less than
//! // the IR drop of its peak.
//! assert!(droop.droop > 0.0 && droop.droop < 0.1 * 0.182);
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```

use std::collections::{BTreeMap, HashMap};
use std::fmt;

use super::{Report, TapMapping};
use crate::pdn::transient::Waveform;
use crate::pdn::{Model, NodeId};

/// The switching window of one instance within a cycle.
///
/// Over the window the instance draws its internal and switching power as
/// one triangle: zero when the window opens at `start_s`, peaking at its
/// midpoint and zero again `duration_s` seconds later.
#[derive(Debug, Clone, PartialEq)]
pub struct SwitchingWindow {
    /// Instance name, as in [`Report::instances`].
    pub instance: String,
    /// Time from the start of the cycle at which the window opens, in
    /// seconds; finite and not negative.
    pub start_s: f64,
    /// Length of the window, in seconds; finite and positive, long enough
    /// that its midpoint falls strictly inside it at `start_s`, and such
    /// that the window ends within the cycle.
    pub duration_s: f64,
}

/// How an instance of the report without a [`SwitchingWindow`] is timed.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Untimed {
    /// Refuse the report; the error names the first such instance. This is
    /// the default.
    #[default]
    Reject,
    /// Give the instance one triangle over the whole cycle, from time zero
    /// to the period, peaking at half the period. Of all the windows it
    /// could have, this is the one with the lowest peak for its average
    /// power.
    WholeCycle,
}

/// The switching timing of a report.
#[derive(Debug, Clone, PartialEq)]
pub struct SwitchingTiming {
    /// Cycle period in seconds; finite and positive.
    pub period_s: f64,
    /// Consecutive cycles the waveforms cover; at least one.
    pub cycles: usize,
    /// How an instance without a window is timed.
    pub untimed: Untimed,
    /// At most one window per instance of the report. A window that names no
    /// instance of the report is not used.
    pub windows: Vec<SwitchingWindow>,
}

/// Why the switching-current waveforms of a [`Report`] could not be derived.
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub enum WaveformError {
    /// The supply voltage is not finite or not positive.
    InvalidSupplyVoltage {
        /// The voltage in volts.
        supply_v: f64,
    },
    /// The cycle period is not finite or not positive.
    InvalidPeriod {
        /// The period in seconds.
        period_s: f64,
    },
    /// The timing covers no cycle.
    NoCycles {
        /// The number of cycles.
        cycles: usize,
    },
    /// An instance has two mappings.
    DuplicateMapping {
        /// Instance name.
        instance: String,
    },
    /// An instance has two switching windows.
    DuplicateWindow {
        /// Instance name.
        instance: String,
    },
    /// An instance of the report has no mapping.
    MissingMapping {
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
    /// An instance has no switching window and the timing refuses one.
    MissingWindow {
        /// Instance name.
        instance: String,
    },
    /// The start or the duration of a window is not finite.
    NonFiniteWindow {
        /// Instance name.
        instance: String,
        /// The start in seconds.
        start_s: f64,
        /// The duration in seconds.
        duration_s: f64,
    },
    /// The duration of a window is not positive, or is too short to open a
    /// window at its start.
    InvalidDuration {
        /// Instance name.
        instance: String,
        /// The start in seconds.
        start_s: f64,
        /// The duration in seconds.
        duration_s: f64,
    },
    /// A window opens before the cycle or ends after it.
    WindowOutsideCycle {
        /// Instance name.
        instance: String,
        /// The start in seconds.
        start_s: f64,
        /// The duration in seconds.
        duration_s: f64,
        /// The period in seconds.
        period_s: f64,
    },
    /// The leakage current or the pulse peak of an instance is not finite.
    NonFiniteCurrent {
        /// Instance name.
        instance: String,
        /// The current in amperes.
        current: f64,
    },
    /// The summed current of a node is not finite at some time of the cycle.
    NonFiniteNodeCurrent {
        /// The node.
        node: NodeId,
        /// The time in seconds.
        time: f64,
        /// The current in amperes.
        current: f64,
    },
}

impl fmt::Display for WaveformError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidSupplyVoltage { supply_v } => {
                write!(f, "supply voltage {supply_v} V is not finite and positive")
            }
            Self::InvalidPeriod { period_s } => {
                write!(f, "cycle period {period_s} s is not finite and positive")
            }
            Self::NoCycles { cycles } => write!(f, "the timing covers {cycles} cycles"),
            Self::DuplicateMapping { instance } => {
                write!(f, "instance {instance:?} has two PDN node mappings")
            }
            Self::DuplicateWindow { instance } => {
                write!(f, "instance {instance:?} has two switching windows")
            }
            Self::MissingMapping { instance } => {
                write!(f, "instance {instance:?} has no PDN node mapping")
            }
            Self::UnknownNode { instance, node } => write!(
                f,
                "mapping of instance {instance:?} names node {}, which does not belong to the PDN model",
                node.index()
            ),
            Self::MissingWindow { instance } => {
                write!(f, "instance {instance:?} has no switching window")
            }
            Self::NonFiniteWindow {
                instance,
                start_s,
                duration_s,
            } => {
                write!(f, "switching window of instance {instance:?} opens at {start_s} s")?;
                write!(f, " and lasts {duration_s} s, which is not finite")
            }
            Self::InvalidDuration {
                instance,
                start_s,
                duration_s,
            } => {
                write!(f, "switching window of instance {instance:?} opens at {start_s} s")?;
                write!(
                    f,
                    " and lasts {duration_s} s, which is not a positive duration at that start"
                )
            }
            Self::WindowOutsideCycle {
                instance,
                start_s,
                duration_s,
                period_s,
            } => {
                write!(f, "switching window of instance {instance:?} opens at {start_s} s")?;
                write!(
                    f,
                    " and ends at {} s, outside a cycle of {period_s} s",
                    start_s + duration_s
                )
            }
            Self::NonFiniteCurrent { instance, current } => {
                write!(f, "current {current} A of instance {instance:?} is not finite")
            }
            Self::NonFiniteNodeCurrent {
                node,
                time,
                current,
            } => write!(
                f,
                "current {current} A drawn from node {} at {time} s is not finite",
                node.index()
            ),
        }
    }
}

impl std::error::Error for WaveformError {}

/// Derives the switching-current [`Waveform`]s of `report` on `model` over
/// the cycles of `timing`, at `supply_v` volts.
///
/// Every instance draws its [`Report`] leakage as a constant
/// `leakage_w / supply_v` amperes and its internal and switching power as
/// one triangle over its [`SwitchingWindow`], of signed area
/// `(internal_w + switching_w) * period / supply_v` ampere-seconds, peaking
/// at `2 * area / duration`. The instances mapped to one node add pointwise,
/// so overlapping windows add their triangles where they overlap. At time
/// zero and at the period the current is the node's leakage alone, so a
/// transient run starts from the operating point of the leakage and
/// consecutive cycles join without a jump. The waveforms are the whole load
/// of the report, with the same cycle mean as its [`current_taps`](super::current_taps): they
/// replace those taps, and must not accompany them.
///
/// The waveforms come in node order, one per node an instance of `report`
/// maps to, ready for
/// [`Dynamics::waveforms`](crate::pdn::transient::Dynamics::waveforms). The
/// model of the mapping is the one the transient run solves; its
/// identifiers do not carry over to another model.
///
/// # Errors
///
/// The first defect found: a `supply_v` or a period that is not finite and
/// positive, a timing of no cycles, an instance named twice in `mapping` or
/// in the windows; then, for each instance of the report in turn, a missing
/// mapping, a node `model` does not have, no window when
/// [`Untimed::Reject`] is set, a window that is not finite, has no positive
/// duration at its start, opens before the cycle or ends after it, or a
/// leakage current or peak that is not finite; and the summed current of a
/// node that is not finite.
pub fn current_waveforms(
    report: &Report,
    model: &Model,
    supply_v: f64,
    timing: &SwitchingTiming,
    mapping: &[TapMapping],
) -> Result<Vec<Waveform>, WaveformError> {
    if !(supply_v.is_finite() && supply_v > 0.0) {
        return Err(WaveformError::InvalidSupplyVoltage { supply_v });
    }
    let period = timing.period_s;
    if !(period.is_finite() && period > 0.0) {
        return Err(WaveformError::InvalidPeriod { period_s: period });
    }
    if timing.cycles == 0 {
        return Err(WaveformError::NoCycles { cycles: 0 });
    }
    let mut nodes = HashMap::with_capacity(mapping.len());
    for entry in mapping {
        if nodes.insert(entry.instance.as_str(), entry.node).is_some() {
            return Err(WaveformError::DuplicateMapping {
                instance: entry.instance.clone(),
            });
        }
    }
    let whole_cycle = SwitchingWindow {
        instance: String::new(),
        start_s: 0.0,
        duration_s: period,
    };
    let mut windows: HashMap<&str, &SwitchingWindow> = HashMap::with_capacity(timing.windows.len());
    for window in &timing.windows {
        if windows.insert(window.instance.as_str(), window).is_some() {
            return Err(WaveformError::DuplicateWindow {
                instance: window.instance.clone(),
            });
        }
    }
    let mut loads: BTreeMap<NodeId, Load> = BTreeMap::new();
    for entry in &report.instances {
        let instance = &entry.instance;
        let Some(&node) = nodes.get(instance.as_str()) else {
            return Err(WaveformError::MissingMapping {
                instance: instance.clone(),
            });
        };
        if model.node(node).is_none() {
            return Err(WaveformError::UnknownNode {
                instance: instance.clone(),
                node,
            });
        }
        let window = match windows.get(instance.as_str()) {
            Some(window) => *window,
            None => match timing.untimed {
                Untimed::Reject => {
                    return Err(WaveformError::MissingWindow {
                        instance: instance.clone(),
                    });
                }
                Untimed::WholeCycle => &whole_cycle,
            },
        };
        let (start, duration) = (window.start_s, window.duration_s);
        if !(start.is_finite() && duration.is_finite()) {
            return Err(WaveformError::NonFiniteWindow {
                instance: instance.clone(),
                start_s: start,
                duration_s: duration,
            });
        }
        let (mid, end) = (start + duration / 2.0, start + duration);
        if !(duration > 0.0 && start < mid && mid < end) {
            return Err(WaveformError::InvalidDuration {
                instance: instance.clone(),
                start_s: start,
                duration_s: duration,
            });
        }
        if start < 0.0 || end > period {
            return Err(WaveformError::WindowOutsideCycle {
                instance: instance.clone(),
                start_s: start,
                duration_s: duration,
                period_s: period,
            });
        }
        let leakage_a = entry.power.leakage_w / supply_v;
        if !leakage_a.is_finite() {
            return Err(WaveformError::NonFiniteCurrent {
                instance: instance.clone(),
                current: leakage_a,
            });
        }
        let area = (entry.power.internal_w + entry.power.switching_w) * period / supply_v;
        let peak = 2.0 * area / duration;
        if !peak.is_finite() {
            return Err(WaveformError::NonFiniteCurrent {
                instance: instance.clone(),
                current: peak,
            });
        }
        let load = loads.entry(node).or_default();
        load.leakage_a += leakage_a;
        if peak != 0.0 {
            load.pulses.push(Pulse {
                start,
                mid,
                end,
                peak,
            });
        }
    }
    let mut waveforms = Vec::with_capacity(loads.len());
    for (node, load) in loads {
        let cycle = load.cycle(period);
        if let Some(&(time, current)) = cycle.iter().find(|(_, amps)| !amps.is_finite()) {
            return Err(WaveformError::NonFiniteNodeCurrent {
                node,
                time,
                current,
            });
        }
        // The point two cycles share is that of the later cycle, so every
        // time is `k * period + at` rounded once.
        let mut points = Vec::new();
        for cycle_index in 0..timing.cycles {
            let base = cycle_index as f64;
            for &(at, amps) in &cycle[..cycle.len() - 1] {
                points.push((base.mul_add(period, at), amps));
            }
        }
        let last = ((timing.cycles - 1) as f64).mul_add(period, period);
        points.push((last, load.leakage_a));
        waveforms.push(Waveform { node, points });
    }
    Ok(waveforms)
}

/// One triangle of a node: zero at `start` and `end`, `peak` at `mid`.
#[derive(Debug, Clone, Copy)]
struct Pulse {
    start: f64,
    mid: f64,
    end: f64,
    peak: f64,
}

impl Pulse {
    /// The current at `time`, exact at the three knots.
    fn at(&self, time: f64) -> f64 {
        if time <= self.start || time >= self.end {
            0.0
        } else if time == self.mid {
            self.peak
        } else if time < self.mid {
            self.peak * (time - self.start) / (self.mid - self.start)
        } else {
            self.peak * (self.end - time) / (self.end - self.mid)
        }
    }
}

/// What the instances mapped to one node draw over a cycle.
#[derive(Default)]
struct Load {
    leakage_a: f64,
    pulses: Vec<Pulse>,
}

impl Load {
    /// The current at `time`: the leakage and every triangle, in the order
    /// the report lists their instances.
    fn at(&self, time: f64) -> f64 {
        self.pulses
            .iter()
            .fold(self.leakage_a, |sum, pulse| sum + pulse.at(time))
    }

    /// The points of one cycle, from time zero to the period. A knot at
    /// either end of the cycle carries the leakage, as the end point does,
    /// so it is not repeated.
    fn cycle(&self, period: f64) -> Vec<(f64, f64)> {
        let mut knots: Vec<f64> = self
            .pulses
            .iter()
            .flat_map(|pulse| [pulse.start, pulse.mid, pulse.end])
            .collect();
        knots.sort_by(f64::total_cmp);
        knots.dedup();
        let mut points = vec![(0.0, self.leakage_a)];
        points.extend(
            knots
                .into_iter()
                .filter(|&knot| knot > 0.0 && knot < period)
                .map(|knot| (knot, self.at(knot))),
        );
        points.push((period, self.leakage_a));
        points
    }
}
