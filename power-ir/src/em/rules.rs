//! Current limits at fixed lifetime. J. R. Black, “Electromigration — A
//! brief survey and some recent results”, IEEE Transactions on Electron
//! Devices 16 (1969). Holding `J^-n exp(E_a / (k T))` constant gives
//! `J(T) / J(ref) = exp((E_a / (n k)) (1/T - 1/T_ref))`.

use std::collections::btree_map::Entry;
use std::collections::BTreeMap;
use std::fmt;

use num_rational::BigRational;
use num_traits::{One, Signed, ToPrimitive, Zero};
use serde::de::{self, MapAccess, Visitor};
use serde::{Deserialize, Deserializer};

use crate::pdn::BranchKind;

// Evaluate exp(x) in fixed point to carry extra precision through the
// conversion to branch amperes. Halving ten times reduces |x| < 750 to
// below one for the Taylor series, with extra fraction bits for the squarings.
fn temperature_exp(exponent: BigRational) -> BigRational {
    const FRACTION_BITS: usize = 128;
    const HALVINGS: usize = 10;
    let unit = BigRational::one().to_integer() << FRACTION_BITS;
    let argument = (exponent.abs() * (&unit >> HALVINGS)).to_integer();
    if argument.is_zero() {
        // The linear term preserves the direction of even a tiny derating.
        return BigRational::one() + exponent;
    }

    let mut term = unit.clone();
    let mut sum = term.clone();
    for n in 1_u32.. {
        term = ((term * &argument) >> FRACTION_BITS) / n;
        if term.is_zero() {
            break;
        }
        sum += &term;
    }
    for _ in 0..HALVINGS {
        sum = (&sum * &sum) >> FRACTION_BITS;
    }
    if exponent.is_negative() {
        BigRational::new(unit, sum)
    } else {
        BigRational::new(sum, unit)
    }
}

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

// Normalize the layer's rates once. A branch supplies just the width or cut
// count. Keeping the rate exact until then gives equivalent physical units
// the same binary64 limit, even when an intermediate product is out of range.
pub(super) enum AmpereRate {
    Binary(f64),
    Rational(BigRational),
}

impl AmpereRate {
    fn new(limit: f64, scale: &BigRational) -> Self {
        let rate = BigRational::from_float(limit).expect("validated limit") * scale;
        let rounded = rate.to_f64().expect("rational converts to binary64");
        if BigRational::from_float(rounded).as_ref() == Some(&rate) {
            Self::Binary(rounded)
        } else {
            Self::Rational(rate)
        }
    }

    pub(super) fn amperes(&self, dimension: f64) -> f64 {
        match self {
            Self::Binary(rate) => rate * dimension,
            Self::Rational(rate) => {
                let dimension = BigRational::from_float(dimension).expect("validated dimension");
                (rate * dimension)
                    .to_f64()
                    .expect("rational converts to binary64")
            }
        }
    }
}

pub(super) struct OperatingLimits {
    pub basis: Basis,
    pub dc: AmpereRate,
    pub rms: Option<AmpereRate>,
    pub peak: Option<AmpereRate>,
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
    pub(super) fn operating_limits(
        self,
        operating_k: f64,
    ) -> Result<OperatingLimits, &'static str> {
        let mut scale = self.factor(operating_k)?;
        match self.basis {
            Basis::Density { thickness_um } => {
                scale *= BigRational::from_float(thickness_um).expect("validated thickness");
            }
            Basis::Width => scale /= BigRational::from_integer(1000.into()),
            Basis::Cut => {}
        }
        let rate = |limit| AmpereRate::new(limit, &scale);
        Ok(OperatingLimits {
            basis: self.basis,
            dc: rate(self.dc),
            rms: self.rms.map(rate),
            peak: self.peak.map(rate),
        })
    }

    // Compute once per layer, including validation of unused optional limits.
    fn factor(self, operating_k: f64) -> Result<BigRational, &'static str> {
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
            return Ok(BigRational::one());
        }

        let exact = |value| BigRational::from_float(value).expect("validated temperature or rule");
        let reference = exact(self.reference_k);
        let operating = exact(operating_k);
        // Boltzmann's constant in eV/K, 1.380649e-23 / 1.602176634e-19.
        let k = BigRational::new(1_380_649.into(), 16_021_766_340_i64.into());
        let exponent = exact(self.activation_ev) * (&reference - &operating)
            / (exact(self.exponent) * k * reference * operating);
        let out_of_range = "temperature factor out of range";
        // Beyond this magnitude exp(x) overflows binary64 or rounds to zero.
        if exponent.abs() >= BigRational::from_integer(750.into()) {
            return Err(out_of_range);
        }
        let factor = temperature_exp(exponent);
        positive(
            factor.to_f64().expect("rational converts to binary64"),
            out_of_range,
        )?;
        Ok(factor)
    }
}

impl BranchSpec {
    // The branch dimension applied to the layer's normalized rate.
    pub(super) fn dimension(&self, kind: BranchKind, basis: Basis) -> Result<f64, &'static str> {
        for value in [self.rms_a, self.peak_a].into_iter().flatten() {
            if !value.is_finite() || value < 0.0 {
                return Err("RMS and peak currents must be finite and nonnegative");
            }
        }
        match (kind, self.geometry, basis) {
            (BranchKind::Segment, Geometry::Width(w), Basis::Density { .. } | Basis::Width) => {
                positive(w, "invalid cross_um")
            }
            (BranchKind::Via, Geometry::Cuts(n), Basis::Cut) => {
                positive(f64::from(n), "n_cuts must be positive")
            }
            _ => Err("branch kind, geometry and layer rule disagree"),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn density_rate_and_dimensions_round_only_at_the_final_limit() {
        for (rate, width, thickness_um, limit) in [
            // Rounding any pair first moves the final limit by one ULP.
            (0.1, 0.337, 0.1, 0.0033700000000000006),
            // Keep a finite answer when the normalized rate or area overflows.
            (f64::MAX, 0.25, 2.0, f64::MAX / 2.0),
            (0.25, f64::MAX, 2.0, f64::MAX / 2.0),
        ] {
            let layer = LayerRule {
                reference_k: 300.0,
                activation_ev: 0.6,
                exponent: 2.0,
                basis: Basis::Density { thickness_um },
                dc: rate,
                rms: None,
                peak: None,
            };
            assert_eq!(
                layer.operating_limits(300.0).unwrap().dc.amperes(width),
                limit
            );
        }
    }
}
