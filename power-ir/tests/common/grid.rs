//! A generated two-layer PDN grid, built through [`Geometry`].
//!
//! `straps` horizontal M1 rails cross `straps` vertical M2 straps at a fixed
//! pitch, with a via and a load at every crossing and ideal pads on M2 at a
//! chosen pitch. Nothing is random: the same [`Grid`] always gives the same
//! input. Coordinates keep every via and pad at an odd `y` in microns, so that
//! OpenROAD `psm` moves none of them (see `pdn_openroad_psm.rs`).

use power_ir::pdn::geometry::{Geometry, Location, Strap, Via};
use power_ir::pdn::{Model, NodeId};

/// Database units per micron.
pub const DBU: i64 = 1000;
/// Spacing of the rails and of the straps in microns.
pub const PITCH_UM: i64 = 10;
/// Width of every rail and strap in microns.
pub const WIDTH_UM: i64 = 1;
/// Supply voltage of every pad in volts.
pub const SUPPLY_V: f64 = 1.1;
pub const M1_OHM_SQ: f64 = 0.4;
pub const M2_OHM_SQ: f64 = 0.2;
pub const VIA_OHM: f64 = 0.5;

/// Pads sit on the crossings whose two indices are both among `pad_offset`,
/// `pad_offset + pad_pitch`, ... below `straps`.
#[derive(Debug, Clone, Copy)]
pub struct Grid {
    /// Number of rails, and of straps. At least 2.
    pub straps: usize,
    /// Pad spacing in crossings. At least 1.
    pub pad_pitch: usize,
    /// Crossing index of the first pad in each direction.
    pub pad_offset: usize,
    /// Mean current drawn at a crossing, in amperes. Loads range from half to
    /// one and a half times this.
    pub mean_load_amps: f64,
}

/// The coordinate in microns of rail or strap `k`.
pub fn track(k: usize) -> i64 {
    1 + PITCH_UM * k as i64
}

impl Grid {
    /// The current drawn at crossing `(i, j)` in amperes.
    pub fn load_amps(self, i: usize, j: usize) -> f64 {
        ((7 * i + 13 * j) % 5 + 2) as f64 * (self.mean_load_amps / 4.0)
    }

    /// Pad indices in one direction.
    pub fn pad_indices(self) -> impl Iterator<Item = usize> + Clone {
        (self.pad_offset..self.straps).step_by(self.pad_pitch)
    }

    pub fn pad_count(self) -> usize {
        self.pad_indices().count().pow(2)
    }

    /// Where the straps end in microns. They start at zero.
    pub fn strap_end(self) -> i64 {
        track(self.straps - 1) + 1
    }

    pub fn geometry(self) -> Geometry {
        assert!(self.straps >= 2, "a grid needs two rails");
        let mut geometry = Geometry::default();
        geometry.layers.insert("M1".into(), M1_OHM_SQ);
        geometry.layers.insert("M2".into(), M2_OHM_SQ);
        let strap = |layer: &str, start: (i64, i64), end: (i64, i64)| Strap {
            layer: layer.into(),
            start: (start.0 * DBU, start.1 * DBU),
            end: (end.0 * DBU, end.1 * DBU),
            width: (WIDTH_UM * DBU) as u64,
        };
        let location = |layer: &str, i, j| Location {
            layer: layer.into(),
            at: (track(i) * DBU, track(j) * DBU),
        };
        let (first, last) = (track(0), track(self.straps - 1));
        for k in 0..self.straps {
            let at = track(k);
            let rail = strap("M1", (first, at), (last, at));
            geometry.straps.insert(format!("r{k}"), rail);
            let upper = strap("M2", (at, 0), (at, self.strap_end()));
            geometry.straps.insert(format!("s{k}"), upper);
        }
        for i in 0..self.straps {
            for j in 0..self.straps {
                let via = Via {
                    lower: "M1".into(),
                    upper: "M2".into(),
                    at: (track(i) * DBU, track(j) * DBU),
                    resistance: VIA_OHM,
                };
                geometry.vias.insert(format!("v{i}_{j}"), via);
                geometry
                    .taps
                    .insert(format!("u{i}_{j}"), location("M1", i, j));
            }
        }
        for i in self.pad_indices() {
            for j in self.pad_indices() {
                geometry
                    .supplies
                    .insert(format!("p{i}_{j}"), location("M2", i, j));
            }
        }
        geometry
    }

    /// Builds the geometry, extracts it and adds the pads and loads. With
    /// `terminal_ohm`, each load sits behind that resistance on a node of its
    /// own, as `psm` models an instance pin. The second value holds the node
    /// each load draws from, that of crossing `(i, j)` at `i * straps + j`.
    pub fn network(self, terminal_ohm: Option<f64>) -> (Model, Vec<NodeId>) {
        let extraction = self.geometry().build(0).expect("the grid extracts");
        let mut model = extraction.model;
        for pad in extraction.supplies.values() {
            model.add_ideal_pad(pad.node, SUPPLY_V);
        }
        let mut loads = Vec::with_capacity(self.straps * self.straps);
        for i in 0..self.straps {
            for j in 0..self.straps {
                let mut node = extraction.taps[&format!("u{i}_{j}")].node;
                if let Some(ohms) = terminal_ohm {
                    let terminal = model.add_node(format!("u{i}_{j}"));
                    model.add_segment(node, terminal, ohms);
                    node = terminal;
                }
                model.add_current_sink(node, self.load_amps(i, j));
                loads.push(node);
            }
        }
        (model, loads)
    }
}
