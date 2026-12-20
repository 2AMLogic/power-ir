//! Lookup tests for the power-related Liberty subset.
//!
//! Every library below is an original, synthetic fixture. Each declares
//! `10ps`, `100mV` and `100ff`, so one table unit is
//! `100ff x (100mV)^2 = 1fJ`. Expected energies are hand calculations with
//! the formulas in the documentation of `Boundary`.

use power_ir::liberty::{evaluate, Boundary, Library, LookupError, PowerTable, Quantity, Variable};

macro_rules! assert_close {
    ($actual:expr, $expected:expr) => {{
        let (actual, expected) = ($actual, $expected);
        assert!(
            (actual - expected).abs() <= 1e-12 * actual.abs().max(expected.abs()),
            "{actual} is not close to {expected}"
        );
    }};
}

macro_rules! assert_close_slice {
    ($actual:expr, $expected:expr) => {{
        let (actual, expected): (&[f64], &[f64]) = (&$actual, &$expected);
        assert_eq!(
            actual.len(),
            expected.len(),
            "length mismatch in {actual:?}"
        );
        for (a, e) in actual.iter().zip(expected) {
            assert_close!(a, e);
        }
    }};
}

/// Seconds per picosecond.
const PS: f64 = 1e-12;
/// Farads per femtofarad.
const FF: f64 = 1e-15;
/// Joules per femtojoule, the table unit of every fixture.
const FJ: f64 = 1e-15;

const BOTH: [Boundary; 2] = [Boundary::Clamp, Boundary::Extrapolate];

/// Slew 10, 20, 40 ps as `index_1` and load 100, 300 fF as `index_2`.
const SLEW_LOAD: &str = "lu_table_template (t) { variable_1 : input_net_transition ; variable_2 : total_output_net_capacitance ; index_1 (\"1, 2, 4\") ; index_2 (\"1, 3\") ; }";
/// The same axes with load as `index_1` and slew as `index_2`.
const LOAD_SLEW: &str = "lu_table_template (t) { variable_1 : total_output_net_capacitance ; variable_2 : input_net_transition ; index_1 (\"1, 3\") ; index_2 (\"1, 2, 4\") ; }";
/// Slew 10, 20, 40 ps as the only axis.
const BY_SLEW: &str =
    "lu_table_template (t) { variable_1 : input_net_transition ; index_1 (\"1, 2, 4\") ; }";
/// A slew axis named with the `power_lut_template` spelling.
const BY_TRANSITION: &str =
    "power_lut_template (t) { variable_1 : input_transition_time ; index_1 (\"1, 2, 4\") ; }";
/// Load 100, 300 fF as the only axis.
const BY_LOAD: &str =
    "lu_table_template (t) { variable_1 : total_output_net_capacitance ; index_1 (\"1, 3\") ; }";
/// One slew breakpoint at 20 ps over load 100, 300 fF.
const FLAT_SLEW: &str = "lu_table_template (t) { variable_1 : input_net_transition ; variable_2 : total_output_net_capacitance ; index_1 (\"2\") ; index_2 (\"1, 3\") ; }";
/// One load breakpoint at 100 fF over slew 10, 20, 40 ps.
const FLAT_LOAD: &str = "lu_table_template (t) { variable_1 : total_output_net_capacitance ; variable_2 : input_net_transition ; index_1 (\"1\") ; index_2 (\"1, 2, 4\") ; }";
/// A 1x1 table: 20 ps and 100 fF.
const UNIT: &str = "lu_table_template (t) { variable_1 : input_net_transition ; variable_2 : total_output_net_capacitance ; index_1 (\"2\") ; index_2 (\"1\") ; }";

/// A library with template `t`, whose one cell has a rising table `t` with
/// `values` and a scalar falling table.
fn library(template: &str, values: &str) -> Library {
    Library::parse(&format!(
        "library (syn) {{\n\
         time_unit : \"10ps\" ; voltage_unit : \"100mV\" ;\n\
         capacitive_load_unit (100, ff) ;\n\
         {template}\n\
         cell (c) {{\n\
         internal_power () {{\n\
         related_pin : \"A\" ;\n\
         rise_power (t) {{ values ({values}) ; }}\n\
         fall_power (scalar) {{ values (\"1\") ; }}\n\
         }}\n\
         }}\n\
         }}\n"
    ))
    .unwrap()
}

/// The rising table of [`library`].
fn rise(library: &Library) -> PowerTable {
    library.cell("c").unwrap().internal_power[0]
        .rise_power
        .clone()
}

/// The scalar falling table of [`library`].
fn scalar(library: &Library) -> PowerTable {
    library.cell("c").unwrap().internal_power[0]
        .fall_power
        .clone()
}

/// Energy in fJ over slew 10, 20, 40 ps (rows) and load 100, 300 fF
/// (columns):
///
/// | slew \ load | 100 fF | 300 fF |
/// |-------------|--------|--------|
/// | 10 ps       | 1      | 3      |
/// | 20 ps       | 2      | 6      |
/// | 40 ps       | 4      | 9      |
fn slew_load() -> PowerTable {
    rise(&library(SLEW_LOAD, "\"1, 3\", \"2, 6\", \"4, 9\""))
}

/// The same energies with load as rows and slew as columns.
fn load_slew() -> PowerTable {
    rise(&library(LOAD_SLEW, "\"1, 2, 4\", \"3, 6, 9\""))
}

fn energy(table: &PowerTable, slew_s: f64, load_f: f64, boundary: Boundary) -> f64 {
    evaluate(table, slew_s, load_f, boundary).unwrap()
}

#[test]
fn energies_come_out_in_joules_after_si_scaling() {
    let lib = library(SLEW_LOAD, "\"1, 3\", \"2, 6\", \"4, 9\"");
    let table = rise(&lib);
    assert_close!(lib.units.internal_energy_j().unwrap(), 1.0 * FJ);
    assert_close_slice!(table.axes[0].breakpoints, [10.0 * PS, 20.0 * PS, 40.0 * PS]);
    assert_close_slice!(table.axes[1].breakpoints, [100.0 * FF, 300.0 * FF]);
    assert_close!(table.get(2, 1).unwrap(), 9.0 * FJ);
    assert_close!(
        energy(&table, 15.0 * PS, 200.0 * FF, Boundary::Clamp),
        3.0 * FJ
    );
    assert_close!(
        energy(&table, 5.0 * PS, 700.0 * FF, Boundary::Extrapolate),
        3.5 * FJ
    );
}

#[test]
fn knots_return_their_table_value_exactly() {
    let table = slew_load();
    for boundary in BOTH {
        for (row, &slew) in table.axes[0].breakpoints.iter().enumerate() {
            for (col, &load) in table.axes[1].breakpoints.iter().enumerate() {
                assert_eq!(
                    energy(&table, slew, load, boundary),
                    table.get(row, col).unwrap()
                );
            }
        }
    }
    assert_close!(table.get(0, 0).unwrap(), 1.0 * FJ);
    assert_close!(table.get(2, 1).unwrap(), 9.0 * FJ);
}

/// Halfway between the four cells 1, 3, 2 and 6 is their mean. At 30 ps the
/// slew is halfway between the 20 and 40 ps rows, giving 3 fJ at 100 fF and
/// 7.5 fJ at 300 fF; a quarter of the way along load is `3 x 0.75 + 7.5 x
/// 0.25 = 4.125` fJ.
#[test]
fn two_dimensional_interior_values_match_hand_calculations() {
    let table = slew_load();
    let halfway = (1.0 + 3.0 + 2.0 + 6.0) / 4.0 * FJ;
    assert_close!(
        energy(&table, 15.0 * PS, 200.0 * FF, Boundary::Clamp),
        halfway
    );
    assert_close!(
        energy(&table, 15.0 * PS, 200.0 * FF, Boundary::Extrapolate),
        halfway
    );
    assert_close!(
        energy(&table, 30.0 * PS, 150.0 * FF, Boundary::Clamp),
        4.125 * FJ
    );
    assert_close!(
        energy(&table, 30.0 * PS, 150.0 * FF, Boundary::Extrapolate),
        4.125 * FJ
    );
    assert_close!(
        energy(&table, 20.0 * PS, 200.0 * FF, Boundary::Clamp),
        (2.0 + 6.0) / 2.0 * FJ
    );
    assert_close!(
        energy(&table, 30.0 * PS, 300.0 * FF, Boundary::Clamp),
        (6.0 + 9.0) / 2.0 * FJ
    );
}

#[test]
fn both_axis_orders_give_identical_results() {
    let (slew_first, load_first) = (slew_load(), load_slew());
    assert_eq!(
        load_first.axes[0].variable,
        Variable::TotalOutputNetCapacitance
    );
    let points = [
        (10.0 * PS, 100.0 * FF),
        (40.0 * PS, 300.0 * FF),
        (15.0 * PS, 200.0 * FF),
        (30.0 * PS, 150.0 * FF),
        (5.0 * PS, 200.0 * FF),
        (80.0 * PS, 100.0 * FF),
        (20.0 * PS, 50.0 * FF),
        (20.0 * PS, 700.0 * FF),
        (5.0 * PS, 700.0 * FF),
    ];
    for boundary in BOTH {
        for &(slew, load) in &points {
            assert_eq!(
                energy(&slew_first, slew, load, boundary),
                energy(&load_first, slew, load, boundary),
                "{boundary:?} at slew {slew} s and load {load} F"
            );
        }
    }
}

/// 5 ps is halfway below the 10 ps row on the line through (10 ps, 1) and
/// (20 ps, 2): 0.5 fJ at 100 fF and 1.5 fJ at 300 fF, so 1 fJ at 200 fF.
/// 80 ps is at `t = 3` on the line through (20 ps, 2) and (40 ps, 4): 8 fJ.
/// 50 fF is a quarter below the 100 fF column: `2 x 1.25 - 6 x 0.25 = 1`
/// fJ, and 700 fF is at `t = 3`: `6 x 3 - 2 x 2 = 14` fJ. Beyond both axes
/// the 0.5 and 1.5 fF row continues along load to `1.5 x 3 - 0.5 x 2 = 3.5`
/// fJ.
#[test]
fn boundaries_clamp_or_extrapolate_on_each_side_of_each_axis() {
    let table = slew_load();
    let (clamp, extrapolate) = (Boundary::Clamp, Boundary::Extrapolate);
    assert_close!(energy(&table, 5.0 * PS, 200.0 * FF, clamp), 2.0 * FJ);
    assert_close!(energy(&table, 5.0 * PS, 200.0 * FF, extrapolate), 1.0 * FJ);
    assert_close!(energy(&table, 80.0 * PS, 100.0 * FF, clamp), 4.0 * FJ);
    assert_close!(energy(&table, 80.0 * PS, 100.0 * FF, extrapolate), 8.0 * FJ);
    assert_close!(energy(&table, 20.0 * PS, 50.0 * FF, clamp), 2.0 * FJ);
    assert_close!(energy(&table, 20.0 * PS, 50.0 * FF, extrapolate), 1.0 * FJ);
    assert_close!(energy(&table, 20.0 * PS, 700.0 * FF, clamp), 6.0 * FJ);
    assert_close!(
        energy(&table, 20.0 * PS, 700.0 * FF, extrapolate),
        14.0 * FJ
    );
    assert_close!(energy(&table, 5.0 * PS, 700.0 * FF, clamp), 3.0 * FJ);
    assert_close!(energy(&table, 5.0 * PS, 700.0 * FF, extrapolate), 3.5 * FJ);
}

#[test]
fn one_dimensional_tables_interpolate_along_their_axis_only() {
    let by_slew = rise(&library(BY_SLEW, "\"1, 2, 4\""));
    let by_load = rise(&library(BY_LOAD, "\"10, 30\""));
    let by_transition = rise(&library(BY_TRANSITION, "\"1, 2, 4\""));
    assert_eq!(by_slew.axes.len(), 1);
    assert_eq!(
        by_transition.axes[0].variable,
        Variable::InputTransitionTime
    );

    for boundary in BOTH {
        for (row, &slew) in by_slew.axes[0].breakpoints.iter().enumerate() {
            assert_eq!(
                energy(&by_slew, slew, 0.0, boundary),
                by_slew.get(row, 0).unwrap()
            );
            assert_eq!(
                energy(&by_transition, slew, 0.0, boundary),
                by_transition.get(row, 0).unwrap()
            );
        }
        for (row, &load) in by_load.axes[0].breakpoints.iter().enumerate() {
            assert_eq!(
                energy(&by_load, 0.0, load, boundary),
                by_load.get(row, 0).unwrap()
            );
        }
    }

    for load in [0.0, -1.0, 1.0, f64::NAN, f64::INFINITY] {
        assert_close!(energy(&by_slew, 15.0 * PS, load, Boundary::Clamp), 1.5 * FJ);
        assert_close!(
            energy(&by_transition, 15.0 * PS, load, Boundary::Clamp),
            1.5 * FJ
        );
    }
    for slew in [0.0, -1.0, 1.0, f64::NAN, f64::INFINITY] {
        assert_close!(
            energy(&by_load, slew, 200.0 * FF, Boundary::Clamp),
            20.0 * FJ
        );
    }

    let (clamp, extrapolate) = (Boundary::Clamp, Boundary::Extrapolate);
    assert_close!(energy(&by_slew, 30.0 * PS, 0.0, clamp), 3.0 * FJ);
    assert_close!(energy(&by_slew, 5.0 * PS, 0.0, clamp), 1.0 * FJ);
    assert_close!(energy(&by_slew, 5.0 * PS, 0.0, extrapolate), 0.5 * FJ);
    assert_close!(energy(&by_slew, 80.0 * PS, 0.0, clamp), 4.0 * FJ);
    assert_close!(energy(&by_slew, 80.0 * PS, 0.0, extrapolate), 8.0 * FJ);
    assert_close!(energy(&by_load, 0.0, 50.0 * FF, clamp), 10.0 * FJ);
    assert_close!(energy(&by_load, 0.0, 50.0 * FF, extrapolate), 5.0 * FJ);
    assert_close!(energy(&by_load, 0.0, 700.0 * FF, clamp), 30.0 * FJ);
    assert_close!(energy(&by_load, 0.0, 700.0 * FF, extrapolate), 70.0 * FJ);
}

#[test]
fn single_point_axes_and_scalar_tables_do_not_interpolate() {
    let flat_slew = rise(&library(FLAT_SLEW, "\"5, 7\""));
    let flat_load = rise(&library(FLAT_LOAD, "\"5, 7, 9\""));
    let unit = rise(&library(UNIT, "\"2.5\""));
    let (flat_slew_load, unit_load) = (
        flat_slew.axes[1].breakpoints[0],
        unit.axes[1].breakpoints[0],
    );
    assert_eq!((flat_slew.rows(), flat_slew.cols()), (1, 2));
    assert_eq!((flat_load.rows(), flat_load.cols()), (1, 3));
    assert_eq!((unit.rows(), unit.cols()), (1, 1));

    for boundary in BOTH {
        for slew in [-1.0, 0.0, 20.0 * PS, 1.0] {
            assert_close!(energy(&flat_slew, slew, 200.0 * FF, boundary), 6.0 * FJ);
            assert_eq!(
                energy(&flat_slew, slew, flat_slew_load, boundary),
                flat_slew.get(0, 0).unwrap()
            );
            assert_close!(energy(&unit, slew, 200.0 * FF, boundary), 2.5 * FJ);
            assert_eq!(
                energy(&unit, slew, unit_load, boundary),
                unit.get(0, 0).unwrap()
            );
        }
        for load in [-1.0, 0.0, 300.0 * FF, 1.0] {
            assert_close!(energy(&flat_load, 15.0 * PS, load, boundary), 6.0 * FJ);
            assert_close!(energy(&flat_load, 30.0 * PS, load, boundary), 8.0 * FJ);
        }
    }

    let (clamp, extrapolate) = (Boundary::Clamp, Boundary::Extrapolate);
    assert_close!(energy(&flat_load, 5.0 * PS, 0.0, clamp), 5.0 * FJ);
    assert_close!(energy(&flat_load, 5.0 * PS, 0.0, extrapolate), 4.0 * FJ);
    assert_close!(energy(&flat_slew, 0.0, 50.0 * FF, clamp), 5.0 * FJ);
    assert_close!(energy(&flat_slew, 0.0, 50.0 * FF, extrapolate), 4.5 * FJ);

    let scalar = scalar(&library(BY_SLEW, "\"1, 2, 4\""));
    assert!(scalar.axes.is_empty());
    assert_close!(scalar.get(0, 0).unwrap(), 1.0 * FJ);
    for boundary in BOTH {
        for (slew, load) in [(0.0, 0.0), (1.0, -1.0), (f64::NAN, f64::INFINITY)] {
            assert_eq!(
                energy(&scalar, slew, load, boundary),
                scalar.get(0, 0).unwrap()
            );
        }
    }
}

#[test]
fn non_finite_coordinates_are_a_diagnostic_for_the_axis_that_uses_them() {
    let table = slew_load();
    let by_slew = rise(&library(BY_SLEW, "\"1, 2, 4\""));
    let by_load = rise(&library(BY_LOAD, "\"10, 30\""));
    let flat_slew = rise(&library(FLAT_SLEW, "\"5, 7\""));
    let slew_error = || LookupError::NonFiniteCoordinate {
        quantity: Quantity::Time,
    };
    let load_error = || LookupError::NonFiniteCoordinate {
        quantity: Quantity::Capacitance,
    };
    for boundary in BOTH {
        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert_eq!(
                evaluate(&table, bad, 100.0 * FF, boundary),
                Err(slew_error())
            );
            assert_eq!(
                evaluate(&table, 20.0 * PS, bad, boundary),
                Err(load_error())
            );
            assert_eq!(evaluate(&table, bad, bad, boundary), Err(slew_error()));
            assert_eq!(evaluate(&by_slew, bad, 0.0, boundary), Err(slew_error()));
            assert_eq!(evaluate(&by_load, 0.0, bad, boundary), Err(load_error()));
            assert_eq!(
                evaluate(&flat_slew, bad, 100.0 * FF, boundary),
                Err(slew_error())
            );
        }
    }
    let message = evaluate(&table, f64::NAN, 0.0, Boundary::Clamp).unwrap_err();
    assert_eq!(message.to_string(), "slew coordinate is not finite");
}

#[test]
fn corrupt_tables_are_a_diagnostic_rather_than_a_panic() {
    let fresh = || slew_load();
    let (slew, load) = (20.0 * PS, 100.0 * FF);
    let lookup = |table: &PowerTable| evaluate(table, slew, load, Boundary::Clamp);

    let mut table = fresh();
    table.axes[0].breakpoints[1] = 0.0;
    assert_eq!(
        lookup(&table),
        Err(LookupError::NonMonotonicAxis {
            quantity: Quantity::Time,
            index: 1,
        })
    );

    let mut table = fresh();
    table.values.push(0.0);
    assert_eq!(
        lookup(&table),
        Err(LookupError::TableShapeMismatch {
            expected_rows: 3,
            expected_cols: 2,
        })
    );

    let mut table = fresh();
    table.axes[1].breakpoints.push(500.0 * FF);
    assert_eq!(
        lookup(&table),
        Err(LookupError::TableShapeMismatch {
            expected_rows: 3,
            expected_cols: 3,
        })
    );

    let mut table = fresh();
    table.axes.swap(0, 1);
    assert_eq!(
        lookup(&table),
        Err(LookupError::TableShapeMismatch {
            expected_rows: 2,
            expected_cols: 3,
        })
    );

    let mut table = fresh();
    table.axes[0].breakpoints.clear();
    assert_eq!(
        lookup(&table),
        Err(LookupError::EmptyAxis {
            quantity: Quantity::Time,
        })
    );

    let mut table = fresh();
    table.axes.push(table.axes[1].clone());
    assert_eq!(
        lookup(&table),
        Err(LookupError::UnsupportedTableDimension { dimensions: 3 })
    );

    let mut table = fresh();
    table.axes[1].variable = Variable::InputTransitionTime;
    assert_eq!(
        lookup(&table),
        Err(LookupError::RepeatedAxisQuantity {
            quantity: Quantity::Time,
        })
    );

    let mut table = fresh();
    table.values[3] = f64::NAN;
    assert_eq!(
        lookup(&table),
        Err(LookupError::NonFiniteValue { index: 3 })
    );

    let mut table = fresh();
    table.axes[0].breakpoints[2] = f64::INFINITY;
    assert_eq!(
        lookup(&table),
        Err(LookupError::NonFiniteBreakpoint {
            quantity: Quantity::Time,
            index: 2,
        })
    );

    assert_close!(lookup(&fresh()).unwrap(), 2.0 * FJ);
}
