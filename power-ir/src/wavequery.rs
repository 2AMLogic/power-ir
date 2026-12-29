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
//! Automatic matching assumes dots in the waveform display path are hierarchy
//! separators. A literal dot in an identifier can have the same spelling,
//! even without a visible backslash. When scope membership is uncertain,
//! use [`Scope::Declarations`] with indices established from the original
//! waveform hierarchy. For ambiguous names within that scope, supply exact
//! targets in [`Options::signal_map`].

use std::collections::{BTreeMap, BTreeSet};
use std::fmt;

use serde::{Deserialize, Serialize};

use crate::power::{Activity, Netlist, MAX_DIAGNOSTICS};

/// Which waveform declarations may annotate a design, and the prefix to strip.
#[derive(Debug)]
pub enum Scope<'a> {
    /// Select by dotted display path when the caller knows the prefix and its
    /// trailing dot are unambiguous hierarchy boundaries in this waveform.
    UnambiguousPath(&'a str),
    /// Select only these producer declaration indices from this waveform.
    /// The path is the scope's display spelling, e.g. `"tb.dut"`, or `""`
    /// for the waveform root.
    /// Obtain the indices from the actual declarations in the source file.
    Declarations {
        path: &'a str,
        indices: BTreeSet<usize>,
    },
}

/// Controls name matching and partial waveform input.
#[derive(Debug, Default)]
pub struct Options<'a> {
    /// Signals outside this scope are reported as unmatched. With `None`,
    /// automatic matching uses full display paths.
    pub scope: Option<Scope<'a>>,
    /// Accept all whole signals supplied by a truncated summary.
    pub allow_truncated: bool,
    /// Full waveform display name to exact netlist names in producer bit
    /// order (rightmost first). Applied within the selected scope.
    pub signal_map: BTreeMap<&'a str, &'a [&'a str]>,
}

impl Options<'_> {
    fn relative_name<'s>(&self, signal: &'s Signal) -> Option<&'s str> {
        let path = match &self.scope {
            None => return Some(&signal.name),
            Some(Scope::UnambiguousPath(path)) => path,
            Some(Scope::Declarations { path, indices }) => {
                if !indices.contains(&signal.index) {
                    return None;
                }
                path
            }
        };
        if path.is_empty() {
            Some(&signal.name)
        } else {
            signal.name.strip_prefix(*path)?.strip_prefix('.')
        }
    }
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
    index: usize,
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
fn display_name(net: &str, keep_escapes: bool) -> String {
    let mut name = String::new();
    let mut escaped = false;
    for c in net.chars() {
        if escaped && c.is_ascii_whitespace() {
            escaped = false;
        } else if !escaped && c == '\\' {
            escaped = true;
            if keep_escapes {
                name.push(c);
            }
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

/// A missing range leaves a scalar name intact or numbers a vector from zero.
fn bit_name(name: &str, width: usize, position: usize, range: Option<(&str, i64, i64)>) -> String {
    match range {
        Some((base, left, right)) => {
            let offset = position as i128;
            let index = i128::from(right) + if left >= right { offset } else { -offset };
            format!("{base}[{index}]")
        }
        None if width > 1 => format!("{name}[{position}]"),
        None => name.into(),
    }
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
            let bare = display_name(&net.name, false);
            if net.name.contains('\\') {
                automatic.insert(bare, None);
                // A producer may retain escape markers while dropping their
                // terminating whitespace between hierarchy components.
                automatic.insert(display_name(&net.name, true), None);
            } else {
                automatic
                    .entry(bare)
                    .and_modify(|v| *v = None)
                    .or_insert(Some(i));
            }
        }
        Ok(Self { exact, automatic })
    }

    fn could_match_escaped(&self, key: &str) -> bool {
        // Only a backslash at the start of a component can be its escape
        // marker. An embedded backslash is part of the identifier.
        let bare = key.strip_prefix('\\').unwrap_or(key).replace(".\\", ".");
        self.automatic.contains_key(key)
            || self.automatic.contains_key(&bare)
            || self.exact.contains_key(bare.as_str())
    }

    fn resolve(&self, signal: &Signal, options: &Options<'_>) -> Result<Vec<Option<usize>>, Error> {
        let name = signal.name.as_str();
        let relative = options.relative_name(signal);
        let spelling = relative.unwrap_or(name);
        let escaped = spelling.contains('\\');
        // Wavequery drops escape terminators. A bracket suffix after an
        // escape can belong to the identifier or describe a vector range.
        let range = match declared_range(spelling, signal.width) {
            Err(_) if escaped => None,
            result => result?,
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
        (0..signal.width)
            .map(|position| {
                let spelling = |range| bit_name(relative, signal.width, position, range);
                let key = spelling(range);
                if escaped {
                    if self.could_match_escaped(&key)
                        || (range.is_some() && self.could_match_escaped(&spelling(None)))
                    {
                        return Err(Error::AmbiguousName(name.into()));
                    }
                    return Ok(None);
                }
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
/// use power_ir::{power::Netlist, wavequery::{annotate, Annotation, Error, Options, Scope}};
///
/// fn apply_trace(json: &str, design: &mut Netlist) -> Result<Annotation, Error> {
///     // Indices 0 and 1 belong to tb.dut in this waveform's declarations.
///     let scope = Scope::Declarations { path: "tb.dut", indices: [0, 1].into() };
///     let mut options = Options { scope: Some(scope), ..Default::default() };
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
    let mut matched_names = BTreeSet::new();
    let mut unmatched = Preview::new();
    let mut unknown_dwell = Preview::new();
    for mut signal in summary.signals {
        let name = signal.name.as_str();
        if name.is_empty() || signal.width == 0 || signal.width != signal.bits.len() {
            return Err(Error::InvalidWidth(signal.name));
        }
        let indices = targets.resolve(&signal, options)?;
        if indices.iter().any(Option::is_some) && !matched_names.insert(signal.name.clone()) {
            return Err(Error::AmbiguousName(signal.name));
        }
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
