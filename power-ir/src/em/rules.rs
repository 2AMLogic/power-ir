//! Current limits at fixed lifetime. J. R. Black, “Electromigration — A
//! brief survey and some recent results”, IEEE Transactions on Electron
//! Devices 16 (1969). Holding `J^-n exp(E_a / (k T))` constant gives
//! `J(T) / J(ref) = exp((E_a / (n k)) (1/T - 1/T_ref))`.

use std::collections::btree_map::Entry;
use std::collections::BTreeMap;
use std::fmt;

use num_rational::BigRational;
use num_traits::ToPrimitive;
use serde::de::{self, MapAccess, Visitor};
use serde::{Deserialize, Deserializer};

use crate::pdn::BranchKind;

// Boltzmann constant in eV/K, using the exact SI definitions of k and e.
const K_EV_PER_K: f64 = 1.380_649e-23 / 1.602_176_634e-19;

/// Unit shared by all three current limits of a layer.
#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub enum Basis {
    /// Amperes per square micrometre of metal cross-section.
    #[serde(rename = "a_per_um2")]
    Density {
        /// Metal thickness in micrometres.
        thickness_um: f64,
    },
    /// Milliamperes per micrometre of wire width.
    #[serde(rename = "ma_per_um")]
    Width,
    /// Amperes per identical, equally loaded via cut.
    #[serde(rename = "a_per_cut")]
    Cut,
}

impl Basis {
    pub(super) fn limit_amperes(self, limit: f64, geometry: f64) -> f64 {
        match self {
            Self::Width => {
                // Both inputs are binary64 values. Round the physical
                // quantity once, after the exact mA-to-A conversion.
                let amps_per_um = limit / 1000.0;
                if amps_per_um.mul_add(1000.0, -limit) == 0.0 {
                    return amps_per_um * geometry;
                }
                let rate = BigRational::from_float(limit).expect("validated rate");
                let width = BigRational::from_float(geometry).expect("validated width");
                (rate * width / BigRational::from_integer(1000.into()))
                    .to_f64()
                    .expect("a rational converts to a number or infinity")
            }
            _ => limit * geometry,
        }
    }
}

/// Limits at the reference temperature. Every supplied value must be
/// finite and positive. The same Black factor scales DC, RMS and peak
/// limits, including via limits. Below the reference it increases the
/// allowed current without clamping.
#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LayerRule {
    /// Absolute reference temperature in kelvin.
    pub reference_k: f64,
    /// Activation energy in electronvolts.
    pub activation_ev: f64,
    /// Current exponent n in Black's equation.
    pub exponent: f64,
    /// How to convert the limits to branch amperes.
    pub basis: Basis,
    /// Required DC limit.
    pub dc: f64,
    /// Limit applied only to a supplied RMS current.
    pub rms: Option<f64>,
    /// Limit applied only to a supplied peak current.
    pub peak: Option<f64>,
}

pub(super) fn deserialize_layers<'de, D>(
    deserializer: D,
) -> Result<BTreeMap<String, LayerRule>, D::Error>
where
    D: Deserializer<'de>,
{
    struct Layers;

    impl<'de> Visitor<'de> for Layers {
        type Value = BTreeMap<String, LayerRule>;

        fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
            f.write_str("a map with one rule per layer")
        }

        fn visit_map<M: MapAccess<'de>>(self, mut map: M) -> Result<Self::Value, M::Error> {
            let mut layers = BTreeMap::new();
            while let Some(layer) = map.next_key::<String>()? {
                match layers.entry(layer) {
                    Entry::Vacant(entry) => {
                        entry.insert(map.next_value()?);
                    }
                    Entry::Occupied(entry) => {
                        return Err(de::Error::custom(format_args!(
                            "duplicate layer rule for {:?}",
                            entry.key()
                        )));
                    }
                }
            }
            Ok(layers)
        }
    }

    deserializer.deserialize_map(Layers)
}

/// Physical dimensions for one branch. The layer rule supplies thickness.
#[derive(Debug, Clone, Copy, Deserialize)]
pub enum Geometry {
    /// Metal width in micrometres, perpendicular to current flow.
    #[serde(rename = "cross_um")]
    Width(f64),
    /// Number of parallel cuts in a via array.
    #[serde(rename = "n_cuts")]
    Cuts(u32),
}

/// One entry per branch in the order of [`crate::pdn::Model::branches`].
/// Optional measurements are magnitudes for the whole branch in amperes.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BranchSpec {
    /// Key of the metal or via layer in [`super::Check::layers`].
    pub layer: String,
    /// Dimensions matching the branch kind.
    pub geometry: Geometry,
    /// Measured root mean square current, if available.
    pub rms_a: Option<f64>,
    /// Measured peak magnitude, if available.
    pub peak_a: Option<f64>,
}

pub(super) fn positive(value: f64, error: &'static str) -> Result<f64, &'static str> {
    if value.is_finite() && value > 0.0 {
        Ok(value)
    } else {
        Err(error)
    }
}

impl LayerRule {
    // Compute once per layer, including validation of unused optional limits.
    pub(super) fn factor(self, operating_k: f64) -> Result<f64, &'static str> {
        positive(self.reference_k, "invalid reference_k")?;
        positive(self.activation_ev, "invalid activation_ev")?;
        positive(self.exponent, "invalid exponent")?;
        positive(self.dc, "invalid dc limit")?;
        if let Some(rms) = self.rms {
            positive(rms, "invalid rms limit")?;
        }
        if let Some(peak) = self.peak {
            positive(peak, "invalid peak limit")?;
        }
        if let Basis::Density { thickness_um } = self.basis {
            positive(thickness_um, "invalid thickness_um")?;
        }
        if operating_k == self.reference_k {
            return Ok(1.0);
        }
        let exponent = self.activation_ev / (self.exponent * K_EV_PER_K)
            * (operating_k.recip() - self.reference_k.recip());
        positive(exponent.exp(), "temperature factor out of range")
    }
}

impl BranchSpec {
    // Geometry in the unit of the rule's denominator (area, width or cuts).
    pub(super) fn multiplier(&self, kind: BranchKind, basis: Basis) -> Result<f64, &'static str> {
        for value in [self.rms_a, self.peak_a].into_iter().flatten() {
            if !value.is_finite() || value < 0.0 {
                return Err("RMS and peak currents must be finite and nonnegative");
            }
        }
        match (kind, self.geometry, basis) {
            (BranchKind::Segment, Geometry::Width(w), Basis::Density { thickness_um }) => {
                positive(w * thickness_um, "invalid metal cross-section")
            }
            (BranchKind::Segment, Geometry::Width(w), Basis::Width) => {
                positive(w, "invalid cross_um")
            }
            (BranchKind::Via, Geometry::Cuts(n), Basis::Cut) => {
                positive(f64::from(n), "n_cuts must be positive")
            }
            _ => Err("branch kind, geometry and layer rule disagree"),
        }
    }
}
