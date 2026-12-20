//! Evaluation of normalized power tables at an input slew and an output
//! load.
//!
//! [`evaluate`] interpolates a [`PowerTable`] linearly along each of its
//! axes and bilinearly over a table with two axes. A table holds the
//! energies characterized at the breakpoints of its axes and says nothing
//! about the points between or beyond them, so the treatment of a coordinate
//! outside the breakpoints is an argument of every call ([`Boundary`])
//! rather than state held anywhere else.

use std::fmt;

use super::{Axis, PowerTable, Quantity};

/// What a lookup does with a coordinate outside the breakpoints of its axis.
///
/// A coordinate inside the breakpoints is treated the same by both variants.
///
/// # Interpolation
///
/// Along an axis with breakpoints `x_0 < ... < x_(n-1)`, a coordinate `x`
/// falls in cell `i`, the interval `[x_i, x_(i+1)]` that contains it, or in
/// the first or last cell when `x` is outside the breakpoints. With
///
/// `t = (x - x_i) / (x_(i+1) - x_i)`
///
/// the values `y_i` and `y_(i+1)` of the cell interpolate to
///
/// `y = y_i * (1 - t) + y_(i+1) * t`
///
/// A coordinate on a breakpoint has `t` equal to 0 or 1 and returns that
/// breakpoint's value exactly. An axis with one breakpoint has no cell and
/// contributes its only value at every coordinate. Over a table with a slew
/// axis and a load axis the result is interpolated along slew first and
/// along load second:
///
/// `E(s, l) = (1 - w) * ((1 - u) * v_i,j + u * v_(i+1),j) + w * ((1 - u) * v_i,(j+1) + u * v_(i+1),(j+1))`
///
/// where `v_a,b` is the energy at slew breakpoint `a` and load breakpoint
/// `b`, and `u` and `w` are `t` of the slew cell and of the load cell. The
/// order follows the quantity, not the order the library declares the axes
/// in, so a table and its transpose evaluate identically.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Boundary {
    /// The coordinate is held at the nearest breakpoint, so the first or
    /// last value of the axis continues as a constant beyond the
    /// breakpoints.
    Clamp,
    /// The first or last cell keeps its fraction `t`, which is then below 0
    /// or above 1, so the straight line through the two values of the cell
    /// continues beyond the breakpoints.
    Extrapolate,
}

/// Why a power table could not be evaluated.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub enum LookupError {
    /// The coordinate of an axis the table has is `nan` or infinite.
    NonFiniteCoordinate {
        /// The axis the coordinate belongs to.
        quantity: Quantity,
    },
    /// An axis has no breakpoints.
    EmptyAxis {
        /// The axis.
        quantity: Quantity,
    },
    /// An axis breakpoint is `nan` or infinite.
    NonFiniteBreakpoint {
        /// The axis.
        quantity: Quantity,
        /// Position of the breakpoint along the axis, from 0.
        index: usize,
    },
    /// An axis breakpoint is not greater than the one before it.
    NonMonotonicAxis {
        /// The axis.
        quantity: Quantity,
        /// Position of the first breakpoint that does not increase, from 0.
        index: usize,
    },
    /// Two axes measure the same quantity.
    RepeatedAxisQuantity {
        /// The quantity both axes measure.
        quantity: Quantity,
    },
    /// The table has more than two axes.
    UnsupportedTableDimension {
        /// Number of axes.
        dimensions: usize,
    },
    /// The values of a table are not one row per breakpoint of its first
    /// axis and one value per breakpoint of its second axis.
    TableShapeMismatch {
        /// Rows the axes require.
        expected_rows: usize,
        /// Values per row the axes require.
        expected_cols: usize,
    },
    /// A table value is `nan` or infinite.
    NonFiniteValue {
        /// Position of the value in [`PowerTable::values`], from 0.
        index: usize,
    },
    /// Interpolation produced a `nan` or infinite energy, which finite
    /// table values only do when an extrapolation overflows.
    NonFiniteResult,
}

impl fmt::Display for LookupError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let axis = |quantity: &Quantity| match quantity {
            Quantity::Time => "slew",
            Quantity::Capacitance => "load",
        };
        match self {
            Self::NonFiniteCoordinate { quantity } => {
                write!(f, "{} coordinate is not finite", axis(quantity))
            }
            Self::EmptyAxis { quantity } => {
                write!(f, "{} axis has no breakpoints", axis(quantity))
            }
            Self::NonFiniteBreakpoint { quantity, index } => {
                write!(
                    f,
                    "{} axis breakpoint {index} is not finite",
                    axis(quantity)
                )
            }
            Self::NonMonotonicAxis { quantity, index } => {
                write!(
                    f,
                    "{} axis breakpoint {index} is not greater than its predecessor",
                    axis(quantity)
                )
            }
            Self::RepeatedAxisQuantity { quantity } => {
                write!(f, "two axes measure {}", axis(quantity))
            }
            Self::UnsupportedTableDimension { dimensions } => {
                write!(f, "{dimensions}-dimensional table is not supported")
            }
            Self::TableShapeMismatch {
                expected_rows,
                expected_cols,
            } => write!(
                f,
                "table must have {expected_rows} row(s) of {expected_cols} value(s) each"
            ),
            Self::NonFiniteValue { index } => write!(f, "table value {index} is not finite"),
            Self::NonFiniteResult => write!(f, "interpolation produced a non-finite energy"),
        }
    }
}

impl std::error::Error for LookupError {}

/// Energy in joules that `table` holds for an input slew of `slew_s` seconds
/// and an output load of `load_f` farads.
///
/// The coordinates are SI, as are the axes and values of the table, so no
/// unit is converted. `boundary` decides what a coordinate outside the
/// breakpoints of an axis does; the interpolation itself is defined on
/// [`Boundary`].
///
/// # Table shapes
///
/// The axes are found by quantity: [`Quantity::Time`] is the slew axis,
/// whether the library names it `input_net_transition` or
/// `input_transition_time`, and [`Quantity::Capacitance`] is the load axis.
/// A table with one axis interpolates along it and does not examine the
/// other coordinate, an axis with one breakpoint returns its value without
/// interpolating, and the `scalar` table returns its only value for every
/// coordinate.
///
/// # Errors
///
/// On a breakpoint of every axis the result is the table's own value, and
/// every `Ok` value is finite. Every defect returns a [`LookupError`]:
/// `evaluate` does not panic on a table.
pub fn evaluate(
    table: &PowerTable,
    slew_s: f64,
    load_f: f64,
    boundary: Boundary,
) -> Result<f64, LookupError> {
    let cols = validate(table)?;
    let slew = bracket(table, Quantity::Time, cols, slew_s, boundary)?;
    let load = bracket(table, Quantity::Capacitance, cols, load_f, boundary)?;
    let at = |s: usize, c: usize| table.values[s * slew.stride + c * load.stride];
    let along_slew = |c: usize| lerp(at(slew.lower, c), at(slew.upper, c), slew.fraction);
    let energy = lerp(
        along_slew(load.lower),
        along_slew(load.upper),
        load.fraction,
    );
    if energy.is_finite() {
        Ok(energy)
    } else {
        Err(LookupError::NonFiniteResult)
    }
}

/// Checks a table and returns its column count, the number of breakpoints
/// of its second axis or 1.
fn validate(table: &PowerTable) -> Result<usize, LookupError> {
    if table.axes.len() > 2 {
        return Err(LookupError::UnsupportedTableDimension {
            dimensions: table.axes.len(),
        });
    }
    for (position, axis) in table.axes.iter().enumerate() {
        let quantity = axis.variable.quantity();
        if position == 1 && table.axes[0].variable.quantity() == quantity {
            return Err(LookupError::RepeatedAxisQuantity { quantity });
        }
        check_axis(axis)?;
    }
    let rows = table.axes.first().map_or(1, |axis| axis.breakpoints.len());
    let cols = table.axes.get(1).map_or(1, |axis| axis.breakpoints.len());
    let shaped = table.cols() == cols
        && rows
            .checked_mul(cols)
            .is_some_and(|count| count == table.values.len());
    if !shaped {
        return Err(LookupError::TableShapeMismatch {
            expected_rows: rows,
            expected_cols: cols,
        });
    }
    match table.values.iter().position(|value| !value.is_finite()) {
        Some(index) => Err(LookupError::NonFiniteValue { index }),
        None => Ok(cols),
    }
}

/// Checks that an axis is nonempty, finite and strictly increasing.
fn check_axis(axis: &Axis) -> Result<(), LookupError> {
    let quantity = axis.variable.quantity();
    if axis.breakpoints.is_empty() {
        return Err(LookupError::EmptyAxis { quantity });
    }
    if let Some(index) = axis
        .breakpoints
        .iter()
        .position(|breakpoint| !breakpoint.is_finite())
    {
        return Err(LookupError::NonFiniteBreakpoint { quantity, index });
    }
    match axis
        .breakpoints
        .windows(2)
        .position(|pair| pair[0] >= pair[1])
    {
        Some(index) => Err(LookupError::NonMonotonicAxis {
            quantity,
            index: index + 1,
        }),
        None => Ok(()),
    }
}

/// The cell of the axis measuring `quantity` that holds `coordinate`, or
/// [`Bracket::ABSENT`] when the table has no such axis.
fn bracket(
    table: &PowerTable,
    quantity: Quantity,
    cols: usize,
    coordinate: f64,
    boundary: Boundary,
) -> Result<Bracket, LookupError> {
    let Some((position, axis)) = table
        .axes
        .iter()
        .enumerate()
        .find(|(_, axis)| axis.variable.quantity() == quantity)
    else {
        return Ok(Bracket::ABSENT);
    };
    if !coordinate.is_finite() {
        return Err(LookupError::NonFiniteCoordinate { quantity });
    }
    Ok(Bracket::new(
        &axis.breakpoints,
        if position == 0 { cols } else { 1 },
        coordinate,
        boundary,
    ))
}

/// `y_i * (1 - t) + y_(i+1) * t`.
fn lerp(low: f64, high: f64, fraction: f64) -> f64 {
    low * (1.0 - fraction) + high * fraction
}

/// The cell of one axis that holds a coordinate, and the layout of the axis
/// in the table values.
#[derive(Debug, Clone, Copy)]
struct Bracket {
    /// Position of the first breakpoint of the cell along the axis.
    lower: usize,
    /// Position of the second breakpoint of the cell along the axis; equal to
    /// `lower` when the axis has one breakpoint.
    upper: usize,
    /// Distance between the entries of neighboring breakpoints of the axis
    /// in [`PowerTable::values`].
    stride: usize,
    /// The fraction `t` of [`Boundary`] once its rule is applied; 0 when the
    /// axis has one breakpoint.
    fraction: f64,
}

impl Bracket {
    /// The bracket of an axis the table does not have.
    const ABSENT: Self = Self {
        lower: 0,
        upper: 0,
        stride: 0,
        fraction: 0.0,
    };

    /// Brackets `coordinate` in a nonempty, finite and strictly increasing
    /// axis, as [`check_axis`] accepts.
    fn new(breakpoints: &[f64], stride: usize, coordinate: f64, boundary: Boundary) -> Self {
        let last = breakpoints.len() - 1;
        if last == 0 {
            return Self {
                lower: 0,
                upper: 0,
                stride,
                fraction: 0.0,
            };
        }
        let coordinate = match boundary {
            Boundary::Clamp => coordinate.clamp(breakpoints[0], breakpoints[last]),
            Boundary::Extrapolate => coordinate,
        };
        let below = breakpoints.partition_point(|&breakpoint| breakpoint <= coordinate);
        let cell = below.saturating_sub(1).min(last - 1);
        let (start, end) = (breakpoints[cell], breakpoints[cell + 1]);
        Self {
            lower: cell,
            upper: cell + 1,
            stride,
            fraction: (coordinate - start) / (end - start),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::liberty::Variable;

    fn time(breakpoints: &[f64]) -> Axis {
        Axis {
            variable: Variable::InputNetTransition,
            breakpoints: breakpoints.to_vec(),
        }
    }

    fn load(breakpoints: &[f64]) -> Axis {
        Axis {
            variable: Variable::TotalOutputNetCapacitance,
            breakpoints: breakpoints.to_vec(),
        }
    }

    fn table(axes: Vec<Axis>, values: &[f64]) -> PowerTable {
        PowerTable {
            template: String::from("test"),
            ncols: axes.get(1).map_or(1, |axis| axis.breakpoints.len()),
            axes,
            values: values.to_vec(),
        }
    }

    fn error(table: &PowerTable) -> LookupError {
        evaluate(table, 1.0, 1.0, Boundary::Extrapolate).expect_err("table is invalid")
    }

    #[test]
    fn every_table_defect_has_its_own_diagnostic() {
        let cases = [
            (
                table(vec![], &[1.0, 2.0]),
                LookupError::TableShapeMismatch {
                    expected_rows: 1,
                    expected_cols: 1,
                },
            ),
            (
                table(vec![time(&[1.0])], &[1.0, 2.0]),
                LookupError::TableShapeMismatch {
                    expected_rows: 1,
                    expected_cols: 1,
                },
            ),
            (
                table(vec![time(&[1.0, 2.0])], &[1.0]),
                LookupError::TableShapeMismatch {
                    expected_rows: 2,
                    expected_cols: 1,
                },
            ),
            (
                table(vec![time(&[1.0, 2.0]), load(&[1.0, 2.0, 4.0])], &[1.0; 5]),
                LookupError::TableShapeMismatch {
                    expected_rows: 2,
                    expected_cols: 3,
                },
            ),
            (
                table(vec![time(&[])], &[1.0]),
                LookupError::EmptyAxis {
                    quantity: Quantity::Time,
                },
            ),
            (
                table(vec![time(&[1.0]), load(&[])], &[1.0]),
                LookupError::EmptyAxis {
                    quantity: Quantity::Capacitance,
                },
            ),
            (
                table(vec![time(&[1.0, f64::NAN, 3.0])], &[1.0; 3]),
                LookupError::NonFiniteBreakpoint {
                    quantity: Quantity::Time,
                    index: 1,
                },
            ),
            (
                table(vec![time(&[1.0]), load(&[0.0, f64::INFINITY])], &[1.0; 2]),
                LookupError::NonFiniteBreakpoint {
                    quantity: Quantity::Capacitance,
                    index: 1,
                },
            ),
            (
                table(vec![load(&[1.0, 2.0, 2.0])], &[1.0; 3]),
                LookupError::NonMonotonicAxis {
                    quantity: Quantity::Capacitance,
                    index: 2,
                },
            ),
            (
                table(vec![time(&[1.0, 2.0]), time(&[1.0])], &[1.0, 2.0]),
                LookupError::RepeatedAxisQuantity {
                    quantity: Quantity::Time,
                },
            ),
            (
                table(vec![time(&[1.0]), time(&[2.0]), time(&[3.0])], &[1.0; 3]),
                LookupError::UnsupportedTableDimension { dimensions: 3 },
            ),
            (
                table(vec![time(&[1.0, 2.0])], &[1.0, f64::NEG_INFINITY]),
                LookupError::NonFiniteValue { index: 1 },
            ),
        ];
        for (broken, expected) in cases {
            assert_eq!(error(&broken), expected, "{broken:?}");
        }
    }

    #[test]
    fn a_layout_that_disagrees_with_the_axes_is_a_shape_mismatch() {
        let valid = table(
            vec![time(&[1.0, 2.0]), load(&[1.0, 2.0])],
            &[1.0, 2.0, 3.0, 4.0],
        );
        assert_eq!(evaluate(&valid, 1.5, 1.5, Boundary::Clamp), Ok(2.5));
        let mismatch = LookupError::TableShapeMismatch {
            expected_rows: 2,
            expected_cols: 2,
        };
        for ncols in [0, 1, 3, usize::MAX] {
            let mut corrupt = valid.clone();
            corrupt.ncols = ncols;
            assert_eq!(error(&corrupt), mismatch, "ncols = {ncols}");
        }

        let mut swapped = table(vec![time(&[1.0, 2.0]), load(&[1.0, 2.0, 4.0])], &[1.0; 6]);
        swapped.axes.swap(0, 1);
        assert_eq!(
            error(&swapped),
            LookupError::TableShapeMismatch {
                expected_rows: 3,
                expected_cols: 2,
            }
        );
    }

    #[test]
    fn a_table_and_its_transpose_evaluate_to_the_same_bits() {
        let slew_first = table(
            vec![time(&[1.0, 2.0, 4.0]), load(&[1.0, 3.0])],
            &[1.0, 3.0, 2.0, 6.0, 4.0, 9.0],
        );
        let load_first = table(
            vec![load(&[1.0, 3.0]), time(&[1.0, 2.0, 4.0])],
            &[1.0, 2.0, 4.0, 3.0, 6.0, 9.0],
        );
        let points = [
            (1.5, 2.0),
            (3.0, 1.25),
            (0.5, 2.0),
            (7.0, 1.0),
            (2.0, 0.5),
            (2.0, 7.0),
            (0.5, 7.0),
        ];
        for boundary in [Boundary::Clamp, Boundary::Extrapolate] {
            for &(slew, load) in &points {
                let (a, b) = (
                    evaluate(&slew_first, slew, load, boundary).unwrap(),
                    evaluate(&load_first, slew, load, boundary).unwrap(),
                );
                assert_eq!(a.to_bits(), b.to_bits(), "{boundary:?} at ({slew}, {load})");
            }
        }
        assert_eq!(
            evaluate(&slew_first, 2.0, 3.0, Boundary::Extrapolate),
            Ok(6.0)
        );
        assert_eq!(evaluate(&slew_first, 1.5, 2.0, Boundary::Clamp), Ok(3.0));
        assert_eq!(
            evaluate(&slew_first, 3.0, 1.25, Boundary::Extrapolate),
            Ok(3.5625)
        );
    }

    #[test]
    fn an_energy_that_overflows_is_a_diagnostic() {
        let steep = table(vec![time(&[1.0, 2.0])], &[0.0, 1e308]);
        assert_eq!(
            evaluate(&steep, 10.0, 0.0, Boundary::Extrapolate),
            Err(LookupError::NonFiniteResult)
        );
        assert_eq!(evaluate(&steep, 10.0, 0.0, Boundary::Clamp), Ok(1e308));
    }

    #[test]
    fn every_error_renders_its_cause() {
        let cases = [
            (
                LookupError::NonFiniteCoordinate {
                    quantity: Quantity::Time,
                },
                "slew coordinate is not finite",
            ),
            (
                LookupError::NonFiniteCoordinate {
                    quantity: Quantity::Capacitance,
                },
                "load coordinate is not finite",
            ),
            (
                LookupError::EmptyAxis {
                    quantity: Quantity::Capacitance,
                },
                "load axis has no breakpoints",
            ),
            (
                LookupError::NonFiniteBreakpoint {
                    quantity: Quantity::Time,
                    index: 2,
                },
                "slew axis breakpoint 2 is not finite",
            ),
            (
                LookupError::NonMonotonicAxis {
                    quantity: Quantity::Time,
                    index: 1,
                },
                "slew axis breakpoint 1 is not greater than its predecessor",
            ),
            (
                LookupError::RepeatedAxisQuantity {
                    quantity: Quantity::Time,
                },
                "two axes measure slew",
            ),
            (
                LookupError::UnsupportedTableDimension { dimensions: 3 },
                "3-dimensional table is not supported",
            ),
            (
                LookupError::TableShapeMismatch {
                    expected_rows: 3,
                    expected_cols: 2,
                },
                "table must have 3 row(s) of 2 value(s) each",
            ),
            (
                LookupError::NonFiniteValue { index: 4 },
                "table value 4 is not finite",
            ),
            (
                LookupError::NonFiniteResult,
                "interpolation produced a non-finite energy",
            ),
        ];
        for (error, message) in cases {
            assert_eq!(error.to_string(), message);
        }
        fn is_std_error(_: &dyn std::error::Error) {}
        is_std_error(&LookupError::NonFiniteResult);
    }
}
