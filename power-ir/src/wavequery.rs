//! Apply a [Wavequery activity summary](https://github.com/2AMLogic/wavequery/blob/fb98c7ad485105f0af529f94d25281ce5aed247f/wavequery/README.md)
//! to an existing power netlist.
//!
//! # Measurements
//!
//! Edge rates are the individual known rise and fall counts divided by the
//! full window in seconds. This includes endpoint and same-tick edges.
//! The redundant per-second fields are ignored. Duty is high ticks divided
//! by known (low + high) ticks. With only X/Z dwell, duty is 0.5 and any
//! observed edge counts still apply. Every bit with X/Z dwell contributes a diagnostic.
//!
//! # Annotation
//!
//! Wavequery joins hierarchy with dots. Netlist hierarchy may use dots or
//! slashes. A vector's bit zero is its rightmost declared index, or index
//! zero without a range. A single index stays part of the name.
//!
//! Wavequery's display path loses the terminator of Verilog escaped names.
//! Supply an exact signal-to-net mapping for those names using
//! [`Options::signal_map`]. Multiple candidates for an automatic match and
//! multiple measurements of the same target are errors.

use std::collections::{BTreeMap, BTreeSet};
use std::fmt;

use serde::{Deserialize, Serialize};

use crate::power::{Activity, Netlist, MAX_DIAGNOSTICS};

/// Controls name matching and partial waveform input.
#[derive(Debug, Default)]
pub struct Options<'a> {
    /// Waveform scope to strip, e.g. `Some("tb.dut")`. Signals outside it
    /// are reported as unmatched. `None` matches the full waveform path.
    pub scope: Option<&'a str>,
    /// Accept all whole signals supplied by a truncated summary.
    pub allow_truncated: bool,
    /// Full waveform display name to exact netlist names in producer bit
    /// order (rightmost first). Applied within the selected scope.
    pub signal_map: BTreeMap<&'a str, &'a [&'a str]>,
}

/// The first [`MAX_DIAGNOSTICS`] items in name order, plus the full count.
#[derive(Debug, PartialEq, Eq, Serialize)]
pub struct Preview<T> {
    pub items: Vec<T>,
    pub total: usize,
}

impl<T: Ord> Preview<T> {
    fn new() -> Self {
        Self {
            items: Vec::new(),
            total: 0,
        }
    }

    fn record(&mut self, item: T) {
        self.total += 1;
        let position = self.items.partition_point(|other| other < &item);
        if position < MAX_DIAGNOSTICS {
            if self.items.len() == MAX_DIAGNOSTICS {
                self.items.pop();
            }
            self.items.insert(position, item);
        }
    }
}

/// Unknown dwell on one waveform bit, ordered by display name then position.
#[derive(Debug, PartialEq, Eq, PartialOrd, Ord, Serialize)]
pub struct UnknownDwell {
    pub signal: String,
    pub bit: usize,
    pub x_ticks: u64,
    pub z_ticks: u64,
}

/// Result of one successful annotation.
#[derive(Debug, PartialEq, Eq, Serialize)]
pub struct Annotation {
    /// Number of netlist nets assigned measured activity.
    pub annotated: usize,
    /// Whether Wavequery omitted selected signals due to its bit budget.
    pub truncated: bool,
    /// Netlist nets whose existing activity was kept.
    pub unannotated: Preview<String>,
    /// Waveform signals with at least one unmatched bit, each counted once.
    pub unmatched: Preview<String>,
    /// All supplied bits with any unknown dwell, including unmatched bits.
    pub unknown_dwell: Preview<UnknownDwell>,
}

/// An invalid summary or an unresolved name collision.
#[derive(Debug)]
pub enum Error {
    Json(serde_json::Error),
    UnsupportedFormat(String),
    InvalidTimescale,
    InvalidWindow,
    InconsistentSeconds,
    Truncated,
    InvalidWidth(String),
    InvalidBit { signal: String, bit: usize },
    InvalidDwell { signal: String, bit: usize },
    AmbiguousName(String),
    DuplicateTarget(String),
    InvalidMapping(String),
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Json(error) => write!(f, "invalid activity JSON: {error}"),
            Self::UnsupportedFormat(format) => write!(f, "unsupported waveform format {format:?}"),
            Self::InvalidTimescale => f.write_str("missing or invalid waveform timescale"),
            Self::InvalidWindow => f.write_str("the activity window must span at least one tick"),
            Self::InconsistentSeconds => {
                f.write_str("seconds disagree with the tick window and timescale")
            }
            Self::Truncated => f.write_str("the activity summary was truncated"),
            Self::InvalidWidth(name) => write!(f, "inconsistent width or range for {name:?}"),
            Self::InvalidBit { signal, bit } => {
                write!(f, "invalid or repeated bit {bit} of {signal:?}")
            }
            Self::InvalidDwell { signal, bit } => write!(
                f,
                "dwell of bit {bit} of {signal:?} does not cover the window"
            ),
            Self::AmbiguousName(name) => write!(f, "ambiguous waveform name {name:?}"),
            Self::DuplicateTarget(name) => write!(f, "duplicate annotation target {name:?}"),
            Self::InvalidMapping(name) => {
                write!(f, "mapping for {name:?} must name one existing net per bit")
            }
        }
    }
}

impl std::error::Error for Error {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Json(error) => Some(error),
            _ => None,
        }
    }
}

#[derive(Deserialize)]
struct Summary {
    format: String,
    timescale: Option<Timescale>,
    start: u64,
    end: u64,
    seconds: Option<f64>,
    truncated: bool,
    signals: Vec<Signal>,
}

#[derive(Deserialize)]
struct Timescale {
    magnitude: u64,
    unit: String,
}

impl Summary {
    fn window(&self) -> Result<(u64, f64), Error> {
        if !matches!(self.format.as_str(), "vcd" | "fst") {
            return Err(Error::UnsupportedFormat(self.format.clone()));
        }
        let scale = self.timescale.as_ref().ok_or(Error::InvalidTimescale)?;
        let unit_s = match scale.unit.as_str() {
            "s" => 1.0,
            "ms" => 1e-3,
            "us" => 1e-6,
            "ns" => 1e-9,
            "ps" => 1e-12,
            "fs" => 1e-15,
            _ => return Err(Error::InvalidTimescale),
        };
        if !matches!(scale.magnitude, 1 | 10 | 100) {
            return Err(Error::InvalidTimescale);
        }
        let ticks = self
            .end
            .checked_sub(self.start)
            .filter(|&n| n > 0)
            .ok_or(Error::InvalidWindow)?;
        let seconds = self.seconds.ok_or(Error::InconsistentSeconds)?;
        let expected = ticks as f64 * (scale.magnitude as f64 * unit_s);
        // The producer converts via femtoseconds, rounding in a different order.
        if (seconds - expected).abs() > 4.0 * f64::EPSILON * expected {
            return Err(Error::InconsistentSeconds);
        }
        Ok((ticks, seconds))
    }
}

#[derive(Deserialize)]
struct Signal {
    name: String,
    width: usize,
    bits: Vec<Bit>,
}

#[derive(Deserialize)]
struct Bit {
    bit: usize,
    rising: u64,
    falling: u64,
    dwell_ticks: Dwell,
}

#[derive(Deserialize)]
struct Dwell {
    #[serde(rename = "0")]
    low: u64,
    #[serde(rename = "1")]
    high: u64,
    x: u64,
    z: u64,
}

impl Bit {
    fn activity(&self, signal: &str, ticks: u64, seconds: f64) -> Result<Activity, Error> {
        let dwell = &self.dwell_ticks;
        let known = u128::from(dwell.low) + u128::from(dwell.high);
        if known + u128::from(dwell.x) + u128::from(dwell.z) != u128::from(ticks) {
            return Err(Error::InvalidDwell {
                signal: signal.into(),
                bit: self.bit,
            });
        }
        Ok(Activity::Edges {
            rise_per_s: self.rising as f64 / seconds,
            fall_per_s: self.falling as f64 / seconds,
            static_probability: if known == 0 {
                0.5
            } else {
                dwell.high as f64 / known as f64
            },
        })
    }
}

/// Project a netlist path into Wavequery's display spelling. The contents
/// of an escaped identifier are literal until its terminating whitespace.
fn display_name(net: &str) -> String {
    let mut name = String::new();
    let mut escaped = false;
    for c in net.chars() {
        if escaped && c.is_ascii_whitespace() {
            escaped = false;
        } else if !escaped && c == '\\' {
            escaped = true;
        } else if !escaped && c == '/' {
            name.push('.');
        } else {
            name.push(c);
        }
    }
    name
}

/// A vector of a declared range is indexed from its right endpoint.
fn declared_range(name: &str, width: usize) -> Result<Option<(&str, i64, i64)>, Error> {
    let Some((base, indices)) = name.strip_suffix(']').and_then(|s| s.rsplit_once('[')) else {
        return Ok(None);
    };
    let Some((left, right)) = indices.split_once(':') else {
        return Ok(None);
    };
    let invalid = || Error::InvalidWidth(name.to_owned());
    let left: i64 = left.parse().map_err(|_| invalid())?;
    let right: i64 = right.parse().map_err(|_| invalid())?;
    if base.is_empty() || u128::from(left.abs_diff(right)) + 1 != width as u128 {
        return Err(invalid());
    }
    Ok(Some((base, left, right)))
}

/// Netlist indices by exact spelling and by projected waveform path.
struct Targets<'a> {
    exact: BTreeMap<&'a str, usize>,
    automatic: BTreeMap<String, Option<usize>>,
}

impl<'a> Targets<'a> {
    fn new(netlist: &'a Netlist) -> Result<Self, Error> {
        let mut exact = BTreeMap::new();
        let mut automatic = BTreeMap::new();
        for (i, net) in netlist.nets.iter().enumerate() {
            if exact.insert(net.name.as_str(), i).is_some() {
                return Err(Error::DuplicateTarget(net.name.clone()));
            }
            // A flattened escape or a collision requires an exact mapping.
            let index = (!net.name.contains('\\')).then_some(i);
            automatic
                .entry(display_name(&net.name))
                .and_modify(|v| *v = None)
                .or_insert(index);
        }
        Ok(Self { exact, automatic })
    }

    fn resolve(&self, signal: &Signal, options: &Options<'_>) -> Result<Vec<Option<usize>>, Error> {
        let name = signal.name.as_str();
        let escaped = name.contains('\\');
        let relative = match options.scope {
            None => Some(name),
            Some(scope) => name
                .strip_prefix(scope)
                .and_then(|rest| rest.strip_prefix('.')),
        };
        let range = if escaped {
            None
        } else {
            declared_range(relative.unwrap_or(name), signal.width)?
        };
        let Some(relative) = relative else {
            return Ok(vec![None; signal.width]);
        };
        if let Some(nets) = options.signal_map.get(name) {
            let invalid = || Error::InvalidMapping(name.into());
            if nets.len() != signal.width {
                return Err(invalid());
            }
            return nets
                .iter()
                .map(|&net| self.exact.get(net).copied().map(Some).ok_or_else(invalid))
                .collect();
        }
        if escaped {
            return Err(Error::AmbiguousName(name.into()));
        }
        (0..signal.width)
            .map(|position| {
                let key = match range {
                    Some((base, left, right)) => {
                        let offset = position as i128;
                        let index =
                            i128::from(right) + if left >= right { offset } else { -offset };
                        format!("{base}[{index}]")
                    }
                    None if signal.width > 1 => format!("{relative}[{position}]"),
                    None => relative.into(),
                };
                match self.automatic.get(&key) {
                    Some(None) => Err(Error::AmbiguousName(key)),
                    Some(&index) => Ok(index),
                    None => Ok(None),
                }
            })
            .collect()
    }
}

/// Apply a `wq activity` JSON document atomically. Existing activity is
/// overwritten only on matched nets. On any error the netlist is unchanged.
///
/// ```
/// use power_ir::{power::Netlist, wavequery::{annotate, Annotation, Error, Options}};
///
/// fn apply_trace(json: &str, design: &mut Netlist) -> Result<Annotation, Error> {
///     let mut options = Options { scope: Some("tb.dut"), ..Default::default() };
///     options.signal_map.insert(r"tb.dut.\gate.ready", &["ready"]);
///     annotate(json, design, &options)
/// }
/// ```
pub fn annotate(
    json: &str,
    netlist: &mut Netlist,
    options: &Options<'_>,
) -> Result<Annotation, Error> {
    let summary: Summary = serde_json::from_str(json).map_err(Error::Json)?;
    let (ticks, seconds) = summary.window()?;
    if summary.truncated && !options.allow_truncated {
        return Err(Error::Truncated);
    }

    let targets = Targets::new(netlist)?;
    let mut pending = vec![None; netlist.nets.len()];
    let mut seen = BTreeSet::new();
    let mut unmatched = Preview::new();
    let mut unknown_dwell = Preview::new();
    for mut signal in summary.signals {
        let name = signal.name.as_str();
        if !seen.insert(signal.name.clone()) {
            return Err(Error::AmbiguousName(signal.name));
        }
        if name.is_empty() || signal.width == 0 || signal.width != signal.bits.len() {
            return Err(Error::InvalidWidth(signal.name));
        }
        let indices = targets.resolve(&signal, options)?;
        let mut missed = false;
        signal.bits.sort_unstable_by_key(|b| b.bit);
        for (position, bit) in signal.bits.into_iter().enumerate() {
            if bit.bit != position {
                return Err(Error::InvalidBit {
                    signal: signal.name,
                    bit: bit.bit,
                });
            }
            let activity = bit.activity(name, ticks, seconds)?;
            if bit.dwell_ticks.x != 0 || bit.dwell_ticks.z != 0 {
                unknown_dwell.record(UnknownDwell {
                    signal: name.into(),
                    bit: position,
                    x_ticks: bit.dwell_ticks.x,
                    z_ticks: bit.dwell_ticks.z,
                });
            }
            if let Some(i) = indices[position] {
                if pending[i].replace(activity).is_some() {
                    return Err(Error::DuplicateTarget(netlist.nets[i].name.clone()));
                }
            } else {
                missed = true;
            }
        }
        if missed {
            unmatched.record(signal.name);
        }
    }

    let mut unannotated = Preview::new();
    let mut annotated = 0;
    for (net, measurement) in netlist.nets.iter_mut().zip(pending) {
        if measurement.is_some() {
            net.activity = measurement;
            annotated += 1;
        } else {
            unannotated.record(net.name.clone());
        }
    }
    Ok(Annotation {
        annotated,
        truncated: summary.truncated,
        unannotated,
        unmatched,
        unknown_dwell,
    })
}
