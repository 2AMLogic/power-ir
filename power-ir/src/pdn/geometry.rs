//! Extract a resistive [`Model`] from named, axis-aligned metal straps.
//!
//! All coordinates, widths and distances use the same integer database unit.
//! Metal is the closed **centreline**. Width enters only the resistance.
//! Same-layer crossings, T-junctions and abutting ends share one node.
//! Positive-length collinear overlap on a layer is ambiguous and rejected.
//! Distinct parallel centrelines stay separate even if the drawn edges touch.
//! Layers connect only through explicit vias, which must land exactly on
//! both centrelines.
//!
//! [`Geometry::build`] projects each supply or tap onto the nearest centreline
//! of its layer, including endpoints. The limit is inclusive and the distance
//! is Manhattan (`|dx| + |dy|`). Ties go to the least `(x, y)` in lexicographic
//! order. Coincident projections share a node, including at junctions.
//!
//! Each piece of length `L` and width `W` has resistance `R_sheet * (L / W)`
//! in ohms. This follows from `R = resistivity * L / (thickness * W)` for
//! a uniform conductor, with sheet resistance equal to resistivity divided
//! by thickness. The database unit cancels.
//!
//! The result contains just the metal. Use the supply nodes with
//! [`Model::add_ideal_pad`] or [`Model::add_thevenin_pad`] to specify voltages
//! and source resistances. Tap keys are instance names, unique by construction
//! in the input map. [`Extraction::tap_mappings`] supplies one mapping per key
//! for [`crate::power::current_taps`].
//!
//! # Example
//!
//! A tap one unit off the rail draws 10 mA through four squares of metal.
//!
//! ```
//! use power_ir::pdn::geometry::{Geometry, Location, Strap};
//! use power_ir::pdn::SolveOptions;
//!
//! let mut g = Geometry::default();
//! g.layers.insert("M1".into(), 0.5);
//! g.straps.insert("rail".into(), Strap {
//!     layer: "M1".into(), start: (0, 0), end: (20, 0), width: 2,
//! });
//! let point = |at| Location { layer: "M1".into(), at };
//! g.supplies.insert("pad".into(), point((0, 0)));
//! g.taps.insert("u1".into(), point((8, 1)));
//!
//! let mut grid = g.build(1)?;
//! let tap = grid.taps["u1"];
//! assert_eq!(tap.at, (8, 0));
//! grid.model.add_ideal_pad(grid.supplies["pad"].node, 1.0);
//! grid.model.add_current_sink(tap.node, 0.010);
//! let dc = grid.model.solve(&SolveOptions::default())?;
//! assert!((dc.voltage(tap.node).unwrap() - 0.98).abs() < 1e-12);
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```

use std::collections::{BTreeMap, BTreeSet};
use std::fmt;

use super::{Model, NodeId};
use crate::power::TapMapping;

/// An `(x, y)` pair in database units.
pub type Position = (i64, i64);

/// One position on a named metal layer.
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord)]
pub struct Location {
    /// Layer name in [`Geometry::layers`].
    pub layer: String,
    /// Position on the layer.
    pub at: Position,
}

/// A horizontal or vertical metal centreline, in either direction.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Strap {
    /// Layer name in [`Geometry::layers`].
    pub layer: String,
    /// First endpoint.
    pub start: Position,
    /// Other endpoint, at a positive distance that fits in an `i64`.
    pub end: Position,
    /// Positive width in database units.
    pub width: u64,
}

/// A resistive connection at one position on two distinct layers.
#[derive(Debug, Clone, PartialEq)]
pub struct Via {
    /// First layer name.
    pub lower: String,
    /// Second layer name.
    pub upper: String,
    /// Position common to both layers.
    pub at: Position,
    /// Finite positive resistance in ohms.
    pub resistance: f64,
}

/// Input keyed by caller-chosen names, unique within each map.
#[derive(Debug, Clone, Default)]
pub struct Geometry {
    /// Finite positive sheet resistance in ohms per square by layer.
    pub layers: BTreeMap<String, f64>,
    /// Same-layer conductors by strap name.
    pub straps: BTreeMap<String, Strap>,
    /// Inter-layer conductors by via name.
    pub vias: BTreeMap<String, Via>,
    /// Supply positions by pad name.
    pub supplies: BTreeMap<String, Location>,
    /// Current-drawing positions by instance name.
    pub taps: BTreeMap<String, Location>,
}

/// One piece between consecutive split points of a strap.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Piece {
    /// The piece, in increasing coordinate order, with its layer and width.
    pub segment: Strap,
    /// Index in [`Model::branches`].
    pub branch: usize,
}

/// Where a supply or tap landed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Attachment {
    /// Node in [`Extraction::model`].
    pub node: NodeId,
    /// Projected position on the requested layer.
    pub at: Position,
    /// Manhattan distance moved in database units, zero for an exact hit.
    pub distance: u64,
}

/// An extracted network and its correspondence to the input geometry.
#[derive(Debug, Default)]
pub struct Extraction {
    /// Metal only, ready for the caller to add sources and sinks.
    pub model: Model,
    /// All endpoints, junctions and attachments, keyed by layer and position.
    pub nodes: BTreeMap<Location, NodeId>,
    /// Pieces by original strap name in increasing coordinate order.
    pub pieces: BTreeMap<String, Vec<Piece>>,
    /// Index in [`Model::branches`] by via name.
    pub vias: BTreeMap<String, usize>,
    /// Attachment by pad name.
    pub supplies: BTreeMap<String, Attachment>,
    /// Attachment by instance name.
    pub taps: BTreeMap<String, Attachment>,
}

impl Extraction {
    /// One mapping per instance in name order, even if several share a node.
    pub fn tap_mappings(&self) -> Vec<TapMapping> {
        self.taps
            .iter()
            .map(|(instance, tap)| TapMapping {
                instance: instance.clone(),
                node: tap.node,
            })
            .collect()
    }
}

/// Which input map contains a rejected element.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Element {
    Layer,
    Strap,
    Via,
    Supply,
    Tap,
}

/// A defect in one named input.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct GeometryError {
    /// Input map.
    pub element: Element,
    /// Key in that map.
    pub name: String,
    /// Reason extraction failed.
    pub kind: ErrorKind,
}

/// Why a geometry element was rejected.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub enum ErrorKind {
    /// The layer is absent from the sheet resistance map.
    UnknownLayer(String),
    /// A sheet, via or computed piece resistance is non-positive or non-finite.
    InvalidResistance,
    /// Strap width is zero.
    ZeroWidth,
    /// Strap endpoints coincide.
    ZeroLength,
    /// Strap endpoints differ in both coordinates.
    Diagonal,
    /// Strap length exceeds `i64::MAX`, or a search with limit `u64::MAX`
    /// found that even the nearest attachment distance exceeds `u64::MAX`.
    CoordinateOverflow,
    /// Positive-length collinear overlap with the named strap.
    Overlap(String),
    /// Both via terminals name the same layer.
    SameLayer,
    /// No centreline at the via on the named layer.
    ViaOffMetal(String),
    /// No strap on the requested layer within the given distance.
    PointTooFar {
        /// Requested metal layer.
        layer: String,
        /// Inclusive attachment limit in database units.
        limit: u64,
    },
}

impl Element {
    fn error(self, name: &str, kind: ErrorKind) -> GeometryError {
        GeometryError {
            element: self,
            name: name.into(),
            kind,
        }
    }
}

impl fmt::Display for GeometryError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{:?} {:?} ", self.element, self.name)?;
        match &self.kind {
            ErrorKind::UnknownLayer(layer) => write!(f, "names unknown layer {layer:?}"),
            ErrorKind::InvalidResistance => f.write_str("requires finite positive resistance"),
            ErrorKind::ZeroWidth => f.write_str("has zero width"),
            ErrorKind::ZeroLength => f.write_str("has zero length"),
            ErrorKind::Diagonal => f.write_str("is diagonal"),
            ErrorKind::CoordinateOverflow => f.write_str("has an out-of-range length or distance"),
            ErrorKind::Overlap(other) => write!(f, "overlaps strap {other:?}"),
            ErrorKind::SameLayer => f.write_str("connects a layer to itself"),
            ErrorKind::ViaOffMetal(layer) => write!(f, "misses metal on {layer:?}"),
            ErrorKind::PointTooFar { layer, limit } => {
                write!(f, "has no strap within {limit} database units on {layer:?}")
            }
        }
    }
}

impl std::error::Error for GeometryError {}

// Group straps by direction. On a given row or column, spans
// are disjoint except for shared endpoints, so both ends are monotone.
#[derive(Default)]
struct Layer<'a> {
    rows: Lines<'a>,
    columns: Lines<'a>,
}

type Lines<'a> = BTreeMap<i64, Vec<Span<'a>>>;
type Cuts<'a> = BTreeMap<&'a str, BTreeSet<Position>>;

struct Span<'a> {
    start: i64,
    end: i64,
    name: &'a str,
}

// All spans intersecting a closed interval, including both sides of a joint.
fn intersecting<'s, 'a>(line: &'s [Span<'a>], lo: i64, hi: i64) -> &'s [Span<'a>] {
    let first = line.partition_point(|s| s.end < lo);
    let after = line.partition_point(|s| s.start <= hi);
    &line[first..after]
}

impl<'a> Layer<'a> {
    fn insert(&mut self, name: &'a str, strap: &Strap) -> Result<(), GeometryError> {
        let error = |kind| Element::Strap.error(name, kind);
        if strap.width == 0 {
            return Err(error(ErrorKind::ZeroWidth));
        }
        let (x0, y0) = strap.start.min(strap.end);
        let (x1, y1) = strap.start.max(strap.end);
        let (line, start, end) = if y0 == y1 {
            (self.rows.entry(y0).or_default(), x0, x1)
        } else if x0 == x1 {
            (self.columns.entry(x0).or_default(), y0, y1)
        } else {
            return Err(error(ErrorKind::Diagonal));
        };
        if start == end {
            return Err(error(ErrorKind::ZeroLength));
        }
        if end.checked_sub(start).is_none() {
            return Err(error(ErrorKind::CoordinateOverflow));
        }
        line.push(Span { start, end, name });
        Ok(())
    }

    fn split_crossings(&mut self, cuts: &mut Cuts<'a>) -> Result<(), GeometryError> {
        for line in self.rows.values_mut().chain(self.columns.values_mut()) {
            line.sort_by_key(|span| span.start);
            for pair in line.windows(2) {
                if pair[0].end > pair[1].start {
                    return Err(
                        Element::Strap.error(pair[1].name, ErrorKind::Overlap(pair[0].name.into()))
                    );
                }
            }
        }

        for (&y, row) in &self.rows {
            for h in row {
                for (&x, column) in self.columns.range(h.start..=h.end) {
                    for v in intersecting(column, y, y) {
                        cuts.entry(h.name).or_default().insert((x, y));
                        cuts.entry(v.name).or_default().insert((x, y));
                    }
                }
            }
        }
        Ok(())
    }

    // Search a square of radius `limit`. The caller checks the winning
    // Manhattan distance, which can still exceed the limit at the corners.
    // A wider sum keeps even opposite i64 corners comparable.
    fn nearest(&self, (x, y): Position, limit: u64) -> Option<(u128, Position, &'a str)> {
        let bounds = |v: i64| v.saturating_sub_unsigned(limit)..=v.saturating_add_unsigned(limit);
        let mut best = None;
        for (lines, fixed, along, horizontal) in
            [(&self.rows, y, x, true), (&self.columns, x, y, false)]
        {
            let (lo, hi) = bounds(along).into_inner();
            for (&track, line) in lines.range(bounds(fixed)) {
                for span in intersecting(line, lo, hi) {
                    let p = along.clamp(span.start, span.end);
                    let at = if horizontal { (p, track) } else { (track, p) };
                    let distance =
                        u128::from(fixed.abs_diff(track)) + u128::from(along.abs_diff(p));
                    let candidate = (distance, at, span.name);
                    if best.is_none_or(|old| candidate < old) {
                        best = Some(candidate);
                    }
                }
            }
        }
        best
    }
}

// Collect cuts before emitting any branches. Each strap starts with both
// endpoints, and a set coalesces every reason to split at the same location.
struct Layout<'a> {
    layers: BTreeMap<&'a str, Layer<'a>>,
    cuts: Cuts<'a>,
}

impl<'a> Layout<'a> {
    fn new(input: &'a Geometry) -> Result<Self, GeometryError> {
        let mut layers = BTreeMap::new();
        for (name, &sheet) in &input.layers {
            if !sheet.is_finite() || sheet <= 0.0 {
                return Err(Element::Layer.error(name, ErrorKind::InvalidResistance));
            }
            layers.insert(name.as_str(), Layer::default());
        }
        let mut cuts = Cuts::new();
        for (name, strap) in &input.straps {
            let layer = layers.get_mut(strap.layer.as_str()).ok_or_else(|| {
                Element::Strap.error(name, ErrorKind::UnknownLayer(strap.layer.clone()))
            })?;
            layer.insert(name, strap)?;
            cuts.insert(name, BTreeSet::from([strap.start, strap.end]));
        }
        for layer in layers.values_mut() {
            layer.split_crossings(&mut cuts)?;
        }
        Ok(Self { layers, cuts })
    }

    fn attach(
        &mut self,
        element: Element,
        name: &str,
        layer: &str,
        position: Position,
        limit: u64,
    ) -> Result<(Position, u64), GeometryError> {
        let error = |kind| element.error(name, kind);
        let metal = self
            .layers
            .get(layer)
            .ok_or_else(|| error(ErrorKind::UnknownLayer(layer.into())))?;
        let miss = || {
            error(match element {
                Element::Via => ErrorKind::ViaOffMetal(layer.into()),
                _ => ErrorKind::PointTooFar {
                    layer: layer.into(),
                    limit,
                },
            })
        };
        let (distance, at, strap) = metal.nearest(position, limit).ok_or_else(miss)?;
        // A bounded square may omit closer straps. At u64::MAX it covers the
        // whole layer, so a failed conversion proves the nearest distance overflows.
        if limit < u64::MAX && distance > u128::from(limit) {
            return Err(miss());
        }
        let distance = u64::try_from(distance).map_err(|_| error(ErrorKind::CoordinateOverflow))?;
        // If several straps contain this position, it is already an
        // endpoint or a same-layer crossing on every one of them.
        self.cuts.entry(strap).or_default().insert(at);
        Ok((at, distance))
    }
}

impl Geometry {
    /// Split the grid and build a network with a common supply and tap
    /// attachment limit in database units. Pass zero for exact hits only.
    ///
    /// Nodes are numbered on first use, visiting supplies, taps and straps
    /// in that order, each by name. Branches follow strap name and increasing
    /// coordinate, then via name. Reversing a strap leaves both orders intact.
    ///
    /// # Errors
    ///
    /// Returns a [`GeometryError`] naming the first invalid input. This also
    /// covers piece resistances outside the positive finite `f64` range.
    pub fn build(&self, max_distance: u64) -> Result<Extraction, GeometryError> {
        let mut layout = Layout::new(self)?;
        for (name, via) in &self.vias {
            let error = |kind| Element::Via.error(name, kind);
            if via.lower == via.upper {
                return Err(error(ErrorKind::SameLayer));
            }
            if !via.resistance.is_finite() || via.resistance <= 0.0 {
                return Err(error(ErrorKind::InvalidResistance));
            }
            for side in [&via.lower, &via.upper] {
                layout.attach(Element::Via, name, side, via.at, 0)?;
            }
        }

        let mut out = Extraction::default();
        for (element, points) in [
            (Element::Supply, &self.supplies),
            (Element::Tap, &self.taps),
        ] {
            for (name, point) in points {
                let (at, distance) =
                    layout.attach(element, name, &point.layer, point.at, max_distance)?;
                let node = out.node(&point.layer, at);
                let attachment = Attachment { node, at, distance };
                let target = if element == Element::Supply {
                    &mut out.supplies
                } else {
                    &mut out.taps
                };
                target.insert(name.clone(), attachment);
            }
        }

        for (name, positions) in layout.cuts {
            let strap = &self.straps[name];
            out.add_pieces(name, strap, self.layers[&strap.layer], positions)?;
        }
        for (name, via) in &self.vias {
            let [lower, upper] = [&via.lower, &via.upper].map(|layer| {
                out.nodes[&Location {
                    layer: layer.clone(),
                    at: via.at,
                }]
            });
            out.vias.insert(name.clone(), out.model.branches().len());
            out.model.add_via(lower, upper, via.resistance);
        }
        Ok(out)
    }
}

impl Extraction {
    fn node(&mut self, layer: &str, at: Position) -> NodeId {
        *self
            .nodes
            .entry(Location {
                layer: layer.into(),
                at,
            })
            .or_insert_with(|| self.model.add_node(format!("{layer}@{},{}", at.0, at.1)))
    }

    fn add_pieces(
        &mut self,
        name: &str,
        strap: &Strap,
        sheet: f64,
        positions: BTreeSet<Position>,
    ) -> Result<(), GeometryError> {
        let mut pieces = Vec::with_capacity(positions.len() - 1);
        let mut positions = positions.into_iter();
        let mut start = positions.next().expect("each strap has two endpoints");
        let mut a = self.node(&strap.layer, start);
        for end in positions {
            let b = self.node(&strap.layer, end);
            // One axis is constant and the full span was checked at insertion.
            let length = start.0.abs_diff(end.0) + start.1.abs_diff(end.1);
            let resistance = sheet * (length as f64 / strap.width as f64);
            if !resistance.is_finite() || resistance <= 0.0 {
                return Err(Element::Strap.error(name, ErrorKind::InvalidResistance));
            }
            pieces.push(Piece {
                segment: Strap {
                    start,
                    end,
                    ..strap.clone()
                },
                branch: self.model.branches().len(),
            });
            self.model.add_segment(a, b, resistance);
            start = end;
            a = b;
        }
        self.pieces.insert(name.into(), pieces);
        Ok(())
    }
}
