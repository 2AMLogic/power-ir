//! Reader tests for the power-related Liberty subset.
//!
//! Every library below is an original, synthetic fixture. Unit expectations are
//! hand calculations of the form `value x multiplier x SI prefix`.

use power_ir::liberty::{Error, Library, PgPin, PgType, Quantity, Variable, MAX_SKIPPED_GROUPS};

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

fn line_of(src: &str, needle: &str) -> usize {
    src.lines()
        .position(|line| line.contains(needle))
        .unwrap_or_else(|| panic!("fixture has no line containing {needle:?}"))
        + 1
}

fn parse_error(src: &str) -> Error {
    match Library::parse(src) {
        Ok(library) => panic!("expected an error, parsed {}", library.name),
        Err(error) => error,
    }
}

const LEAKAGE_LIB: &str = r#"/* original synthetic fixture */
library (syn_leak) {
  delay_model : table_lookup ;
  time_unit : "1ns" ;
  voltage_unit : "1V" ;
  current_unit : "1mA" ;
  leakage_power_unit : "nW" ;
  capacitive_load_unit (1.0, pf) ;
  nom_voltage : 0.9 ;
  default_cell_leakage_power : 0.25 ;
  operating_conditions (typical) {
    process : 1 ;
    temperature : 25 ;
    voltage : 0.9 ;
  }
  cell (nand2) {
    area : 1.0 ;
    cell_leakage_power : 12.5 ;
    pg_pin (VDD) { pg_type : primary_power ; voltage_name : VDD ; }
    pin (A) {
      direction : input ;
      capacitance : 1.5 ;
      timing () {
        related_pin : "Z" ;
        timing_sense : negative_unate ;
        cell_rise (scalar) { values ("0.1") ; }
      }
    }
    pin (B) { direction : input ; capacitance : 2.5 ; }
    pin (Z) { direction : output ; function : "(A B)'" ; }
    leakage_power () {
      when : "!A !B" ;
      value : 20.0 ;
    }
    leakage_power () {
      when : "A B" ;
      value : 4.0 ;
    }
  }
  cell (buf) {
    cell_leakage_power : -1.0 ;
    pin (I) { direction : input ; }
    pin (Z) { direction : output ; capacitance : 0.0 ; }
    leakage_power () { value : 3.0 ; }
  }
}
"#;

#[test]
fn reads_library_units_and_nominal_voltage() {
    let lib = Library::parse(LEAKAGE_LIB).unwrap();
    assert_eq!(lib.name, "syn_leak");
    assert_close!(lib.units.time_s, 1e-9);
    assert_close!(lib.units.voltage_v, 1.0);
    assert_close!(lib.units.leakage_power_w.unwrap(), 1e-9);
    assert_close!(lib.units.capacitance_f.unwrap(), 1e-12);
    assert_close!(lib.units.internal_energy_j().unwrap(), 1e-12);
    assert_close!(lib.nom_voltage_v.unwrap(), 0.9);
    assert_close!(lib.default_cell_leakage_power_w, 0.25e-9);
}

#[test]
fn reads_cell_and_pin_names_and_leakage_conditions() {
    let lib = Library::parse(LEAKAGE_LIB).unwrap();
    assert_eq!(lib.cells.len(), 2);
    assert!(lib.cell("nand2").is_some());
    assert!(lib.cell("missing").is_none());

    let nand2 = lib.cell("nand2").unwrap();
    assert_close!(nand2.leakage_power_w, 12.5e-9);
    let pins: Vec<&str> = nand2.pins.iter().map(|pin| pin.name.as_str()).collect();
    assert_eq!(pins, ["A", "B", "Z"]);
    assert_close!(nand2.pin("A").unwrap().capacitance_f.unwrap(), 1.5e-12);
    assert_close!(nand2.pin("B").unwrap().capacitance_f.unwrap(), 2.5e-12);
    assert!(nand2.pin("Z").unwrap().capacitance_f.is_none());
    assert!(nand2.pin("missing").is_none());

    let conditions: Vec<Option<&str>> = nand2
        .state_leakage
        .iter()
        .map(|s| s.when.as_deref())
        .collect();
    assert_eq!(conditions, [Some("!A !B"), Some("A B")]);
    let powers: Vec<f64> = nand2.state_leakage.iter().map(|s| s.power_w).collect();
    assert_close_slice!(powers, [20.0e-9, 4.0e-9]);
}

#[test]
fn negative_cell_leakage_falls_back_to_the_library_default() {
    let lib = Library::parse(LEAKAGE_LIB).unwrap();
    let buf = lib.cell("buf").unwrap();
    assert_close!(buf.leakage_power_w, 0.25e-9);
    assert_eq!(buf.state_leakage.len(), 1);
    assert!(buf.state_leakage[0].when.is_none());
    assert_close!(buf.state_leakage[0].power_w, 3.0e-9);
    assert_close!(buf.pin("Z").unwrap().capacitance_f.unwrap(), 0.0);
}

#[test]
fn missing_cell_leakage_uses_the_library_default() {
    let src = r#"
library (syn) {
  leakage_power_unit : "nW" ;
  default_cell_leakage_power : 0.5 ;
  cell (c) { area : 1.0 ; }
}
"#;
    let lib = Library::parse(src).unwrap();
    assert_close!(lib.cell("c").unwrap().leakage_power_w, 0.5e-9);

    let src = src.replace("default_cell_leakage_power : 0.5 ;", "");
    let lib = Library::parse(&src).unwrap();
    assert_close!(lib.default_cell_leakage_power_w, 0.0);
    assert_close!(lib.cell("c").unwrap().leakage_power_w, 0.0);
}

#[test]
fn unrelated_groups_are_skipped_and_reported() {
    let lib = Library::parse(LEAKAGE_LIB).unwrap();
    assert_eq!(lib.skipped_groups, ["operating_conditions", "timing"]);
    assert_eq!(lib.skipped_groups_omitted, 0);
    assert_close!(lib.cell("nand2").unwrap().leakage_power_w, 12.5e-9);
    assert_eq!(lib.cell("nand2").unwrap().state_leakage.len(), 2);
}

#[test]
fn sloppy_unrelated_groups_do_not_disturb_power_data() {
    let src = r#"
library (syn) {
  time_unit : "1ns" ; voltage_unit : "1V" ; current_unit : "1mA" ; capacitive_load_unit (1.0, pf) ;
  leakage_power_unit : "nW" ;
  define (bork, pin, string) ;
  cell (c) {
    test_cell () {
      vendor_extension / \ ;
      arbitrary_payload ( "quoted } ) { (" ) { data ; }

      pin (TA) {
        direction : input
        timing () { related_pin : "TZ" timing_sense : positive_unate }
        noise_margin_above (vec) { index_1("1"); values ("[0 1] # $ @"); }
      }
      ff (IQ, QN) { clock : "CLK" ; }
    }
    pin (A) {
      timing () { vendor_extension ; }
      direction : input ; capacitance : 1.0 ;
    }
    cell_leakage_power : 1.0 ;
    internal_power () {
      related_pin : "A" ;
      related_pg_pin : VDD ;
      rise_power (scalar) { values ("1.0") ; }
      fall_power (scalar) { values ("1.0") ; }
    }
    leakage_power () { related_pg_pin : VDD ; when : "A" ; value : 2.0 ; }
  }
}
"#;
    let lib = Library::parse(src).unwrap();
    let cell = lib.cell("c").unwrap();
    assert_close!(cell.leakage_power_w, 1.0e-9);
    assert_close!(cell.pin("A").unwrap().capacitance_f.unwrap(), 1.0e-12);
    assert_eq!(cell.internal_power.len(), 1);
    assert_eq!(
        cell.internal_power[0].related_pg_pin.as_deref(),
        Some("VDD")
    );
    assert_eq!(cell.state_leakage[0].related_pg_pin.as_deref(), Some("VDD"));
    assert_eq!(lib.skipped_groups, ["test_cell", "timing"]);
}

#[test]
fn skipped_group_names_are_bounded() {
    let mut src = String::from("library (syn) {\n  leakage_power_unit : \"nW\" ;\n");
    for n in 0..40 {
        src.push_str(&format!("  grp{n} () {{ }}\n"));
    }
    // Once the name limit is reached, count each omitted group occurrence.
    src.push_str("  grp0 () { }\n  grp39 () { }\n");
    src.push_str("  cell (c) { cell_leakage_power : 1.0 ; }\n}\n");
    let lib = Library::parse(&src).unwrap();
    assert_eq!(lib.skipped_groups.len(), MAX_SKIPPED_GROUPS);
    assert_eq!(lib.skipped_groups_omitted, 41 - MAX_SKIPPED_GROUPS);
    assert_eq!(lib.skipped_groups[0], "grp0");
    assert_close!(lib.cell("c").unwrap().leakage_power_w, 1.0e-9);
}

const POWER_LIB: &str = r#"
library (syn_power) {
  time_unit : "1ns" ;
  voltage_unit : "1V" ;
  current_unit : "1mA" ;
  capacitive_load_unit (1.0, pf) ;
  leakage_power_unit : "1pW" ;
  lu_table_template (slew_load) {
    variable_1 : input_net_transition ;
    variable_2 : total_output_net_capacitance ;
    index_1 ("0.01, 0.05, 0.2") ;
    index_2 ("0.0, 5.0, 20.0") ;
  }
  lu_table_template (load_slew) {
    variable_1 : total_output_net_capacitance ;
    variable_2 : input_net_transition ;
    index_1 ("0.0, 10.0") ;
    index_2 ("0.02, 0.1") ;
  }
  lu_table_template (by_load) {
    variable_1 : total_output_net_capacitance ;
    index_1 ("1.0, 2.0, 4.0") ;
  }
  lu_table_template (by_slew) {
    variable_1 : input_net_transition ;
    index_1 ("0.01, 0.1") ;
  }
  power_lut_template (by_trans) {
    variable_1 : input_transition_time ;
    index_1 ("0.1, 0.4") ;
  }
  lu_table_template (timing_only) {
    variable_1 : related_pin_transition ;
    variable_2 : constrained_pin_transition ;
    index_1 ("0.1, 0.2") ;
    index_2 ("0.1, 0.2") ;
  }
  cell (nand2) {
    pin (A) { direction : input ; }
    pin (B) { direction : input ; }
    pin (Z) {
      direction : output ;
      internal_power (A_Z) {
        related_pin : "A" ;
        rise_power (slew_load) {
          values ( "1, 2, 3", "4, 5, 6", "7, 8, 9" ) ;
        }
        fall_power (slew_load) {
          index_1 ("0.02, 0.1") ;
          index_2 ("1.0, 2.0") ;
          values ( "1, 2", "3, 4" ) ;
        }
      }
      internal_power (B_Z) {
        related_pin : "B" ;
        when : "!A" ;
        rise_power (by_trans) { values ("0.5, 0.25") ; }
        fall_power (by_slew) { values ("8", "6") ; }
      }
    }
    internal_power () {
      related_pin : "A B" ;
      rise_power (by_load) { values ("10, 20, 30") ; }
      fall_power (scalar) { values ("0.75") ; }
    }
  }
}
"#;

#[test]
fn reads_edge_tables_with_related_pins_and_state() {
    let lib = Library::parse(POWER_LIB).unwrap();
    let cell = lib.cell("nand2").unwrap();
    assert_eq!(cell.internal_power.len(), 3);

    let a_z = &cell.internal_power[0];
    assert_eq!(a_z.pin.as_deref(), Some("Z"));
    assert_eq!(a_z.related_pins, ["A"]);
    assert!(a_z.when.is_none());
    assert_eq!(a_z.rise_power.template, "slew_load");
    assert_eq!(a_z.rise_power.rows(), 3);
    assert_eq!(a_z.rise_power.cols(), 3);
    assert_close_slice!(
        a_z.rise_power.values,
        [1.0e-12, 2.0e-12, 3.0e-12, 4.0e-12, 5.0e-12, 6.0e-12, 7.0e-12, 8.0e-12, 9.0e-12]
    );
    assert_close!(a_z.rise_power.get(1, 2).unwrap(), 6.0e-12);
    assert_close!(a_z.fall_power.get(1, 0).unwrap(), 3.0e-12);
    assert!(a_z.rise_power.get(3, 0).is_none());
    assert!(a_z.rise_power.get(0, 3).is_none());

    let b_z = &cell.internal_power[1];
    assert_eq!(b_z.pin.as_deref(), Some("Z"));
    assert_eq!(b_z.related_pins, ["B"]);
    assert_eq!(b_z.when.as_deref(), Some("!A"));
    assert_eq!(b_z.rise_power.rows(), 2);
    assert_close_slice!(b_z.rise_power.values, [0.5e-12, 0.25e-12]);
    assert_close_slice!(b_z.fall_power.values, [8.0e-12, 6.0e-12]);

    let cell_level = &cell.internal_power[2];
    assert!(cell_level.pin.is_none());
    assert_eq!(cell_level.related_pins, ["A", "B"]);
    assert_close_slice!(cell_level.rise_power.values, [10.0e-12, 20.0e-12, 30.0e-12]);
    assert_eq!(cell_level.fall_power.template, "scalar");
    assert!(cell_level.fall_power.axes.is_empty());
    assert_eq!(cell_level.fall_power.rows(), 1);
    assert_close!(cell_level.fall_power.values[0], 0.75e-12);
}

#[test]
fn templates_resolve_axis_identity_in_both_orders() {
    let lib = Library::parse(POWER_LIB).unwrap();
    let names: Vec<&str> = lib.templates.iter().map(|t| t.name.as_str()).collect();
    assert_eq!(names, ["slew_load", "by_trans", "by_slew", "by_load"]);
    assert!(lib.template("timing_only").is_none());
    assert!(lib.template("load_slew").is_none());

    let slew_load = lib.template("slew_load").unwrap();
    assert_eq!(slew_load.axes[0].variable, Variable::InputNetTransition);
    assert_eq!(slew_load.axes[0].variable.quantity(), Quantity::Time);
    assert_close_slice!(slew_load.axes[0].breakpoints, [1e-11, 5e-11, 2e-10]);
    assert_eq!(
        slew_load.axes[1].variable,
        Variable::TotalOutputNetCapacitance
    );
    assert_eq!(slew_load.axes[1].variable.quantity(), Quantity::Capacitance);
    assert_close_slice!(slew_load.axes[1].breakpoints, [0.0, 5e-12, 2e-11]);

    let by_trans = lib.template("by_trans").unwrap();
    assert_eq!(by_trans.axes.len(), 1);
    assert_eq!(by_trans.axes[0].variable, Variable::InputTransitionTime);
    assert_eq!(by_trans.axes[0].variable.quantity(), Quantity::Time);
    assert_eq!(by_trans.axes[0].variable.name(), "input_transition_time");
    assert_close_slice!(by_trans.axes[0].breakpoints, [1e-10, 4e-10]);

    assert_eq!(Variable::InputNetTransition.name(), "input_net_transition");
    assert_eq!(
        Variable::from_name("total_output_net_capacitance"),
        Some(Variable::TotalOutputNetCapacitance)
    );
    assert_eq!(Variable::from_name("input_voltage"), None);
}

#[test]
fn table_axes_follow_the_template_order_with_si_breakpoints() {
    let lib = Library::parse(POWER_LIB).unwrap();
    let internal = &lib.cell("nand2").unwrap().internal_power;

    let rise = &internal[0].rise_power;
    assert_eq!(rise.axes.len(), 2);
    assert_eq!(rise.axes[0].variable, Variable::InputNetTransition);
    assert_eq!(rise.axes[1].variable, Variable::TotalOutputNetCapacitance);
    assert_close_slice!(
        rise.axis(Variable::TotalOutputNetCapacitance)
            .unwrap()
            .breakpoints,
        [0.0, 5e-12, 2e-11]
    );
    assert!(rise.axis(Variable::InputTransitionTime).is_none());

    let load_first = &internal[2].rise_power;
    assert_eq!(
        load_first.axes[0].variable,
        Variable::TotalOutputNetCapacitance
    );
    assert_close_slice!(load_first.axes[0].breakpoints, [1e-12, 2e-12, 4e-12]);

    let by_trans = &internal[1].rise_power;
    assert_eq!(by_trans.axes[0].variable, Variable::InputTransitionTime);
    assert_close_slice!(
        by_trans
            .axis(Variable::InputTransitionTime)
            .unwrap()
            .breakpoints,
        [1e-10, 4e-10]
    );
}

#[test]
fn table_index_overrides_replace_the_template_breakpoints() {
    let lib = Library::parse(POWER_LIB).unwrap();
    let fall = &lib.cell("nand2").unwrap().internal_power[0].fall_power;
    assert_eq!(fall.rows(), 2);
    assert_eq!(fall.cols(), 2);
    assert_close_slice!(fall.axes[0].breakpoints, [2e-11, 1e-10]);
    assert_close_slice!(fall.axes[1].breakpoints, [1e-12, 2e-12]);
    assert_close_slice!(fall.values, [1.0e-12, 2.0e-12, 3.0e-12, 4.0e-12]);

    let declared = lib.template("slew_load").unwrap();
    assert_close_slice!(declared.axes[0].breakpoints, [1e-11, 5e-11, 2e-10]);
}

#[test]
fn a_table_may_override_one_axis_only() {
    let src = r#"
library (syn) {
  time_unit : "1ns" ; voltage_unit : "1V" ; current_unit : "1mA" ;
  capacitive_load_unit (1.0, pf) ;
  lu_table_template (two_d) {
    variable_1 : input_net_transition ;
    variable_2 : total_output_net_capacitance ;
    index_1 ("0.01, 0.1") ;
    index_2 ("1.0, 2.0") ;
  }
  cell (c) {
    internal_power () {
      rise_power (two_d) { index_2 ("3.0, 4.0") ; values ("1, 2", "3, 4") ; }
      fall_power (two_d) { values ("1, 2", "3, 4") ; }
    }
  }
}
"#;
    let lib = Library::parse(src).unwrap();
    let internal = &lib.cell("c").unwrap().internal_power[0];
    assert_close_slice!(internal.rise_power.axes[0].breakpoints, [1e-11, 1e-10]);
    assert_close_slice!(internal.rise_power.axes[1].breakpoints, [3e-12, 4e-12]);
    assert_close_slice!(internal.fall_power.axes[1].breakpoints, [1e-12, 2e-12]);
}

const TIME: &str = "time_unit : \"1ns\" ;";
const VOLTAGE: &str = "voltage_unit : \"1V\" ;";
const CURRENT: &str = "current_unit : \"1mA\" ;";
const LEAKAGE: &str = "leakage_power_unit : \"1W\" ;";
const CAPACITANCE: &str = "capacitive_load_unit (1, F) ;";

fn units(declarations: &[&str]) -> String {
    declarations
        .iter()
        .copied()
        .filter(|declaration| !declaration.is_empty())
        .collect::<Vec<&str>>()
        .join("\n")
}

fn probe_library(units: &str) -> String {
    format!(
        "library (syn) {{\n{units}\n\
         nom_voltage : 2.0 ;\n\
         lu_table_template (by_slew) {{ variable_1 : input_net_transition ; index_1 (\"1.0\") ; }}\n\
         cell (c) {{\n\
         cell_leakage_power : 1.0 ;\n\
         pin (A) {{ direction : input ; capacitance : 1.0 ; }}\n\
         internal_power () {{ related_pin : \"A\" ;\n\
         rise_power (by_slew) {{ values (\"1.0\") ; }}\n\
         fall_power (scalar) {{ values (\"1.0\") ; }}\n\
         }}\n\
         }}\n\
         }}\n"
    )
}

#[test]
fn time_unit_hand_calculations() {
    let cases = [
        ("time_unit : \"1ns\" ;", 1e-9),
        ("time_unit : \"1ps\" ;", 1e-12),
        ("time_unit : \"10ps\" ;", 1e-11),
        ("time_unit : \"100ps\" ;", 1e-10),
        ("", 1e-9),
    ];
    for (declaration, seconds) in cases {
        let src = probe_library(&units(&[
            declaration,
            VOLTAGE,
            CURRENT,
            LEAKAGE,
            CAPACITANCE,
        ]));
        let lib = Library::parse(&src).unwrap();
        assert_close!(lib.units.time_s, seconds);
        let slew = lib.cell("c").unwrap().internal_power[0].rise_power.axes[0].breakpoints[0];
        assert_close!(slew, seconds);
    }
}

#[test]
fn voltage_unit_hand_calculations() {
    let cases = [
        ("voltage_unit : \"1V\" ;", 2.0),
        ("voltage_unit : \"1mV\" ;", 2e-3),
        ("voltage_unit : \"10mV\" ;", 2e-2),
        ("voltage_unit : \"100mV\" ;", 0.2),
        ("", 2.0),
    ];
    for (declaration, volts) in cases {
        let src = probe_library(&units(&[TIME, declaration, CURRENT, LEAKAGE, CAPACITANCE]));
        let lib = Library::parse(&src).unwrap();
        assert_close!(lib.nom_voltage_v.unwrap(), volts);
    }
}

#[test]
fn edge_capacitances_are_independent_and_scaled_to_farads() {
    let src = r#"library (edges) {
      capacitive_load_unit (2, pf);
      cell (c) {
        pin (A) { rise_capacitance : 1; fall_capacitance : 3; }
        pin (B) { rise_capacitance : 0; }
        pin (C) { fall_capacitance : -0.00E-400; }
        pin (D) { capacitance : 2; }
      }
    }"#;
    let library = Library::parse(src).unwrap();
    let cell = library.cell("c").unwrap();
    for (name, nominal, rise, fall) in [
        ("A", None, Some(2e-12), Some(6e-12)),
        ("B", None, Some(0.0), None),
        ("C", None, None, Some(0.0)),
        ("D", Some(4e-12), None, None),
    ] {
        let pin = cell.pin(name).unwrap();
        assert_eq!(
            (
                pin.capacitance_f,
                pin.rise_capacitance_f,
                pin.fall_capacitance_f
            ),
            (nominal, rise, fall),
            "pin {name}"
        );
    }
}

#[test]
fn malformed_edge_capacitances_report_the_offending_line() {
    for edge in ["rise_capacitance", "fall_capacitance"] {
        let source = |unit: &str, declaration: &str| {
            format!("library (edges) {{\n{unit}\ncell (c) {{ pin (A) {{\n{edge} {declaration}\n}} }} }}")
        };
        for declaration in [
            "(1);",
            ": garbage;",
            ": 1 2;",
            ": -1;",
            ": -1e-400;",
            ": NaN;",
            ": inf;",
            ": 1e308;",
        ] {
            // Two farads per unit makes the last, finite input overflow in SI.
            let src = source("capacitive_load_unit (2, F);", declaration);
            assert_eq!(parse_error(&src).line(), 4, "{edge} {declaration}");
        }
        assert_eq!(
            parse_error(&source("", ": 0;")),
            Error::MissingUnit {
                line: 4,
                unit: "capacitive_load_unit",
            }
        );
        let repeated = format!(": 1;\n{edge} : 2;");
        assert_eq!(
            parse_error(&source("capacitive_load_unit (1, pf);", &repeated)),
            Error::DuplicateAttribute {
                line: 5,
                attribute: edge.to_owned()
            }
        );
    }
}

#[test]
fn capacitance_unit_hand_calculations() {
    let cases = [
        ("capacitive_load_unit (1, ff) ;", 1e-15),
        ("capacitive_load_unit (1.0, pf) ;", 1e-12),
        ("capacitive_load_unit (0.059, pf) ;", 5.9e-14),
    ];
    for (declaration, farads) in cases {
        let src = probe_library(&units(&[TIME, VOLTAGE, CURRENT, LEAKAGE, declaration]));
        let lib = Library::parse(&src).unwrap();
        assert_close!(lib.units.capacitance_f.unwrap(), farads);
        assert_close!(
            lib.cell("c")
                .unwrap()
                .pin("A")
                .unwrap()
                .capacitance_f
                .unwrap(),
            farads
        );
    }
}

#[test]
fn leakage_power_unit_hand_calculations() {
    let cases = [
        ("leakage_power_unit : \"pW\" ;", 1e-12),
        ("leakage_power_unit : \"nW\" ;", 1e-9),
        ("leakage_power_unit : \"uW\" ;", 1e-6),
        ("leakage_power_unit : \"mW\" ;", 1e-3),
        ("leakage_power_unit : \"W\" ;", 1.0),
        ("leakage_power_unit : \"100pW\" ;", 1e-10),
        ("leakage_power_unit : \"1mW\" ;", 1e-3),
        ("leakage_power_unit : \"10nW\" ;", 1e-8),
    ];
    for (declaration, watts) in cases {
        let src = probe_library(&units(&[TIME, VOLTAGE, CURRENT, declaration, CAPACITANCE]));
        let lib = Library::parse(&src).unwrap();
        assert_close!(lib.units.leakage_power_w.unwrap(), watts);
        assert_close!(lib.cell("c").unwrap().leakage_power_w, watts);
    }
}

/// Internal energy per table unit is `capacitive_load_unit x voltage_unit^2`.
///
/// Hand calculations:
/// - 1pF x (1 V)^2 = 1e-12 J (1 pJ), which is the supply energy C x V^2 of a
///   1 pF load charged to 1 V. For this consistent unit set it equals
///   1 V x 1 mA x 1 ns.
/// - 1ff x (1 V)^2 = 1e-15 J.
/// - 1pF x (100 mV)^2 = 1e-12 x 1e-2 = 1e-14 J.
/// - 0.059pF x (1 V)^2 = 5.9e-14 J.
/// - Neither `current_unit` nor `time_unit` enters: 10mA and 10ps with 1pF and
///   1V leave the unit at 1e-12 J. OpenROAD 26Q3-1510 `report_power` printed
///   1.000000047497e-03 W for a scalar table of 1.0 at 1pF, 1V toggled once per
///   nanosecond, the first case here.
#[test]
fn internal_energy_unit_hand_calculations() {
    let cases = [
        ("1ns", "1V", "1mA", "(1.0, pf)", 1e-12),
        ("1ns", "1V", "1mA", "(1.0, ff)", 1e-15),
        ("1ns", "100mV", "1mA", "(1.0, pf)", 1e-14),
        ("1ns", "1V", "1mA", "(0.059, pf)", 5.9e-14),
        ("10ps", "1V", "10mA", "(1.0, pf)", 1e-12),
        ("1ns", "1V", "1uA", "(1.0, pf)", 1e-12),
    ];
    for (time, voltage, current, capacitance, joules) in cases {
        let src = probe_library(&units(&[
            &format!("time_unit : \"{time}\" ;"),
            &format!("voltage_unit : \"{voltage}\" ;"),
            &format!("current_unit : \"{current}\" ;"),
            LEAKAGE,
            &format!("capacitive_load_unit {capacitance} ;"),
        ]));
        let lib = Library::parse(&src).unwrap();
        assert_close!(lib.units.internal_energy_j().unwrap(), joules);
        let internal = &lib.cell("c").unwrap().internal_power[0];
        assert_close!(internal.rise_power.values[0], joules);
        assert_close!(internal.fall_power.values[0], joules);
    }
}

#[test]
fn lexical_forms_are_accepted() {
    let src = r#"library (syn) {
  time_unit : "1ns" ;
  // line comment
  voltage_unit : "1V" ; // trailing comment
  current_unit : "1mA" ;
  capacitive_load_unit(1.0,pf);
  leakage_power_unit : "nW" ;
  lu_table_template (t) {
    variable_1 : input_net_transition ;
    variable_2 : total_output_net_capacitance ;
    index_1 ("0.01, 0.1") ;
    index_2 ("1.0, 2.0, 4.0") ;
  }
  cell (c) {
    cell_leakage_power : 1.5 ;
    pin (A) { direction : input ; function : " \"1A\" + \"1B\" " ; }
    internal_power () {
      related_pin : "A" ;
      rise_power (t) {
        values ( "1, 2, 3", \
                 "4, 5, 6" ) ;
      }
      fall_power (t) {
        values ("1, 2, 3", "4, 5, 6") ;
      }
    }
    leakage_power () { when : "A" ; value : .5 ; }
  }
}
"#;
    let src = format!("\u{feff}{}", src.replace('\n', "\r\n"));
    let lib = Library::parse(&src).unwrap();
    assert_eq!(lib.name, "syn");
    let cell = lib.cell("c").unwrap();
    assert_close_slice!(
        cell.internal_power[0].rise_power.values,
        [1.0e-12, 2.0e-12, 3.0e-12, 4.0e-12, 5.0e-12, 6.0e-12]
    );
    assert_close!(cell.state_leakage[0].power_w, 0.5e-9);
    assert_close_slice!(
        lib.template("t").unwrap().axes[1].breakpoints,
        [1e-12, 2e-12, 4e-12]
    );
}

#[test]
fn published_examples_without_terminating_semicolons_are_accepted() {
    let src = r#"
library (syn) {
  time_unit : "1ns"
  voltage_unit : "1V"
  current_unit : "1mA"
  capacitive_load_unit (1.0, pf)
  leakage_power_unit : "1pW"
  cell (c) {
    cell_leakage_power : 1.0
    pin (A) {
      direction : input
      capacitance : 0.1
    }
    leakage_power () {
      when : "!A"
      value : 2.0
    }
  }
}
"#;
    let lib = Library::parse(src).unwrap();
    let cell = lib.cell("c").unwrap();
    assert_close!(cell.leakage_power_w, 1.0e-12);
    assert_close!(cell.pin("A").unwrap().capacitance_f.unwrap(), 0.1e-12);
    assert_eq!(cell.state_leakage[0].when.as_deref(), Some("!A"));
    assert_close!(cell.state_leakage[0].power_w, 2.0e-12);
}

#[test]
fn capacitance_units_require_a_multiplier_and_a_separate_unit() {
    for args in [
        "1, 0, pf", "pf", "1pf", "1 pf", "1,,pf", "1,pf,", "1, 2pf", "1p, f",
    ] {
        let src = format!("library (syn) {{\n  capacitive_load_unit ({args});\n  cell (c) {{ pin (P) {{ capacitance : 1; }} }}\n}}");
        let error = parse_error(&src);
        assert!(matches!(
            error,
            Error::UnexpectedToken { .. } | Error::UnknownUnit { .. }
        ));
        assert_eq!(error.line(), 2, "arguments {args}");
    }
}

#[test]
fn leakage_power_requires_a_group_body() {
    let src = "library (syn) {\n  cell (c) {\n    leakage_power ();\n  }\n}";
    assert!(matches!(
        parse_error(src),
        Error::UnexpectedToken { line: 3, .. }
    ));
}

#[test]
fn cell_leakage_power_requires_a_simple_attribute() {
    for declaration in ["cell_leakage_power (12) {}", "cell_leakage_power (12);"] {
        let src = format!("library (syn) {{\n  leakage_power_unit : \"nW\";\n  cell (c) {{\n    {declaration}\n  }}\n}}");
        assert!(matches!(
            parse_error(&src),
            Error::UnexpectedToken { line: 4, .. }
        ));
    }
}

#[test]
fn recognized_statements_are_checked_in_their_power_context() {
    for body in [
        "\nvoltage_unit (1V) {}",
        "\ncapacitive_load_unit : 1, pf;",
        "\ncell (c);",
        "cell (c) {\ninternal_power : x; }",
        "cell (c) { pin (P) {\ncapacitance (1) {} } }",
    ] {
        let src = format!("library (syn) {{ {body} }}");
        assert!(
            matches!(parse_error(&src), Error::UnexpectedToken { line: 2, .. }),
            "{body}"
        );
    }
}

#[test]
fn template_statement_forms_are_checked_when_used_for_power() {
    let template = r#"lu_table_template (t) { variable_1 : input_net_transition;
        index_1 ("1") {} }"#;
    Library::parse(&format!("library (syn) {{ {template} }}")).unwrap();
    let src = power_lib(template, r#"rise_power (t) { values ("1"); }"#);
    assert_eq!(parse_error(&src).line(), line_of(&src, "index_1"));
}

#[test]
fn duplicate_power_tables_report_the_second_edge() {
    for edge in ["rise_power", "fall_power"] {
        let src = format!(
            r#"library (syn) {{
  capacitive_load_unit (1, pf);
  cell (c) {{
    internal_power () {{
      rise_power (scalar) {{ values ("1"); }}
      fall_power (scalar) {{ values ("2"); }}
      {edge} (scalar) {{ values ("3"); }}
    }}
  }}
}}"#
        );
        assert_eq!(
            parse_error(&src),
            Error::DuplicatePowerTable {
                line: line_of(&src, r#"values ("3")"#),
                group: edge.to_owned(),
            }
        );
    }
}

fn assert_duplicate_attribute(src: &str, declaration: &str, other: &str) {
    assert!(src.contains(declaration), "fixture lacks {declaration}");
    for (first, second) in [(declaration, other), (other, declaration)] {
        let pair = format!("{first}\n/* repeated */ {second}");
        let src = src.replacen(declaration, &pair, 1);
        let error = parse_error(&src);
        assert_eq!(
            error,
            Error::DuplicateAttribute {
                line: line_of(&src, "/* repeated */"),
                attribute: declaration.split_whitespace().next().unwrap().to_owned(),
            },
            "{pair}"
        );
    }
}

#[test]
fn duplicate_library_and_cell_power_attributes_report_the_second_declaration() {
    let src = LEAKAGE_LIB.replace(
        r#"when : "!A !B" ;"#,
        r#"when : "!A !B" ; related_pg_pin : VDD ;"#,
    );
    for (declaration, other) in [
        (r#"time_unit : "1ns" ;"#, r#"time_unit : "1ps" ;"#),
        (r#"voltage_unit : "1V" ;"#, r#"voltage_unit : "bogus" ;"#),
        (
            "capacitive_load_unit (1.0, pf) ;",
            "capacitive_load_unit (1, ff) ;",
        ),
        (
            r#"leakage_power_unit : "nW" ;"#,
            r#"leakage_power_unit : "mW" ;"#,
        ),
        (
            "default_cell_leakage_power : 0.25 ;",
            "default_cell_leakage_power : 1 ;",
        ),
        ("nom_voltage : 0.9 ;", "nom_voltage : 1 ;"),
        ("cell_leakage_power : 12.5 ;", "cell_leakage_power : -1 ;"),
        ("capacitance : 1.5 ;", "capacitance : 2 ;"),
        (r#"when : "!A !B" ;"#, r#"when : "A" ;"#),
        ("related_pg_pin : VDD ;", "related_pg_pin : VCC ;"),
        ("value : 20.0 ;", "value : 1 ;"),
    ] {
        assert_duplicate_attribute(&src, declaration, other);
    }
}

#[test]
fn duplicate_internal_power_and_axis_attributes_report_the_second_declaration() {
    let src = POWER_LIB.replace(
        r#"when : "!A" ;"#,
        r#"when : "!A" ; related_pg_pin : VDD ;"#,
    );
    for (declaration, other) in [
        (r#"related_pin : "A" ;"#, r#"related_pin : "B C" ;"#),
        (r#"when : "!A" ;"#, r#"when : "A" ;"#),
        ("related_pg_pin : VDD ;", "related_pg_pin : VCC ;"),
        (
            "variable_1 : input_net_transition ;",
            "variable_1 : total_output_net_capacitance ;",
        ),
        (
            "variable_2 : total_output_net_capacitance ;",
            "variable_2 : input_net_transition ;",
        ),
        (r#"index_1 ("0.01, 0.05, 0.2") ;"#, "index_1 (0) ;"),
        (r#"index_2 ("0.0, 5.0, 20.0") ;"#, "index_2 (0) ;"),
        (r#"index_1 ("0.02, 0.1") ;"#, "index_1 (0) ;"),
        (r#"index_2 ("1.0, 2.0") ;"#, "index_2 (0) ;"),
        (r#"values ("0.5, 0.25") ;"#, "values (100, 200, 300) ;"),
    ] {
        assert_duplicate_attribute(&src, declaration, other);
    }
}

#[test]
fn duplicate_attributes_in_unused_templates_and_unrelated_groups_are_ignored() {
    let src = POWER_LIB.replace(
        "variable_1 : related_pin_transition ;",
        "variable_1 : related_pin_transition ; variable_1 : other ;",
    );
    let src = src.replace(
        "direction : input ;",
        "direction : input ; direction : input ; timing () { when : A ; when : B ; }",
    );
    Library::parse(&src).unwrap();
}

#[test]
fn unknown_units_are_structured_errors() {
    let cases: [(String, &str, &str); 7] = [
        (
            units(&[
                "time_unit : \"1V\" ;",
                VOLTAGE,
                CURRENT,
                LEAKAGE,
                CAPACITANCE,
            ]),
            "time_unit",
            "1V",
        ),
        (
            units(&[
                TIME,
                "voltage_unit : \"1nF\" ;",
                CURRENT,
                LEAKAGE,
                CAPACITANCE,
            ]),
            "voltage_unit",
            "1nF",
        ),
        (
            units(&[
                TIME,
                VOLTAGE,
                CURRENT,
                "leakage_power_unit : \"nJ\" ;",
                CAPACITANCE,
            ]),
            "leakage_power_unit",
            "nJ",
        ),
        (
            units(&[
                TIME,
                VOLTAGE,
                CURRENT,
                "leakage_power_unit : \"furlongs\" ;",
                CAPACITANCE,
            ]),
            "leakage_power_unit",
            "furlongs",
        ),
        (
            units(&[
                TIME,
                VOLTAGE,
                CURRENT,
                LEAKAGE,
                "capacitive_load_unit (1, nm) ;",
            ]),
            "capacitive_load_unit",
            "1nm",
        ),
        (
            units(&[
                TIME,
                VOLTAGE,
                CURRENT,
                LEAKAGE,
                "capacitive_load_unit (0, pf) ;",
            ]),
            "capacitive_load_unit",
            "0pf",
        ),
        (
            units(&[
                TIME,
                VOLTAGE,
                CURRENT,
                LEAKAGE,
                "capacitive_load_unit (-1, pf) ;",
            ]),
            "capacitive_load_unit",
            "-1pf",
        ),
    ];
    for (block, needle, text) in cases {
        let src = probe_library(&block);
        let error = parse_error(&src);
        assert_eq!(
            error,
            Error::UnknownUnit {
                line: line_of(&src, needle),
                text: text.to_owned(),
            }
        );
        assert_eq!(error.line(), line_of(&src, needle));
    }
}

#[test]
fn undeclared_units_stay_unknown_until_a_quantity_needs_them() {
    let src = r#"
library (syn) {
  cell (c) { area : 1.0 ; }
}
"#;
    let lib = Library::parse(src).unwrap();
    assert_close!(lib.units.time_s, 1e-9);
    assert_close!(lib.units.voltage_v, 1.0);
    assert!(lib.units.capacitance_f.is_none());
    assert!(lib.units.leakage_power_w.is_none());
    assert!(lib.units.internal_energy_j().is_none());
}

#[test]
fn missing_units_are_reported_where_a_quantity_needs_them() {
    let src = r#"
library (syn) {
  time_unit : "1ns" ; voltage_unit : "1V" ; current_unit : "1mA" ; leakage_power_unit : "nW" ;
  lu_table_template (t) { variable_1 : total_output_net_capacitance ; index_1 ("1.0") ; }
  cell (c) {
    internal_power () {
      rise_power (t) { values ("1.0") ; }
      fall_power (scalar) { values ("1.0") ; }
    }
  }
}
"#;
    let error = parse_error(src);
    assert_eq!(
        error,
        Error::MissingUnit {
            line: line_of(src, "rise_power (t)"),
            unit: "capacitive_load_unit"
        }
    );
    assert_eq!(error.line(), 7);

    let src = r#"
library (syn) {
  time_unit : "1ns" ; voltage_unit : "1V" ; leakage_power_unit : "nW" ; capacitive_load_unit (1.0, pf) ;
  lu_table_template (t) { variable_1 : total_output_net_capacitance ; index_1 ("1.0") ; }
  cell (c) {
    internal_power () {
      rise_power (scalar) { values ("2.0") ; }
      fall_power (scalar) { values ("2.0") ; }
    }
    pin (Z) { direction : output ; }
  }
}
"#;
    let lib = Library::parse(src).unwrap();
    assert_close!(
        lib.cell("c").unwrap().internal_power[0].rise_power.values[0],
        2e-12
    );

    let src = r#"
library (syn) {
  time_unit : "1ns" ; voltage_unit : "1V" ; leakage_power_unit : "nW" ;
  lu_table_template (t) { variable_1 : total_output_net_capacitance ; index_1 ("1.0") ; }
  cell (c) {
    internal_power () {
      rise_power (t) { values ("2.0") ; }
      fall_power (scalar) { values ("2.0") ; }
    }
  }
}
"#;
    assert_eq!(
        parse_error(src),
        Error::MissingUnit {
            line: line_of(src, "rise_power (t)"),
            unit: "capacitive_load_unit"
        }
    );

    let src = r#"
library (syn) {
  voltage_unit : "1V" ;
  cell (c) { cell_leakage_power : 1.0 ; }
}
"#;
    assert_eq!(
        parse_error(src),
        Error::MissingUnit {
            line: line_of(src, "cell_leakage_power"),
            unit: "leakage_power_unit"
        }
    );

    let src = r#"
library (syn) {
  voltage_unit : "1V" ;
  cell (c) { pin (A) { capacitance : 1.0 ; } }
}
"#;
    assert_eq!(
        parse_error(src),
        Error::MissingUnit {
            line: line_of(src, "capacitance :"),
            unit: "capacitive_load_unit"
        }
    );
}

fn power_lib(template: &str, rise: &str) -> String {
    format!(
        "library (syn) {{\n\
         time_unit : \"1ns\" ; voltage_unit : \"1V\" ; current_unit : \"1mA\" ;\n\
         capacitive_load_unit (1.0, pf) ; leakage_power_unit : \"nW\" ;\n\
         {template}\n\
         cell (c) {{\n\
         internal_power () {{\n\
         related_pin : \"A\" ;\n\
         {rise}\n\
         fall_power (scalar) {{ values (\"1.0\") ; }}\n\
         }}\n\
         }}\n\
         }}\n"
    )
}

const SLEW_TEMPLATE: &str =
    "lu_table_template (t) { variable_1 : input_net_transition ; index_1 (\"0.1, 0.2\") ; }";
const TWO_D_TEMPLATE: &str = "lu_table_template (t) { variable_1 : input_net_transition ; variable_2 : total_output_net_capacitance ; index_1 (\"0.1, 0.2\") ; index_2 (\"1.0, 2.0, 3.0\") ; }";

#[test]
fn value_count_must_match_the_index_lengths() {
    let src = power_lib(
        TWO_D_TEMPLATE,
        "rise_power (t) { values (\"1, 2\", \"3\") ; }",
    );
    assert_eq!(
        parse_error(&src),
        Error::TableShapeMismatch {
            line: line_of(&src, "values (\"1, 2\""),
            expected: 6,
            found: 3
        }
    );

    let src = power_lib(
        TWO_D_TEMPLATE,
        "rise_power (t) { values (\"1, 2\", \"3, 4\") ; }",
    );
    assert_eq!(
        parse_error(&src),
        Error::TableShapeMismatch {
            line: line_of(&src, "values (\"1, 2\""),
            expected: 6,
            found: 4
        }
    );

    let src = power_lib(SLEW_TEMPLATE, "rise_power (t) { values (\"1.0\") ; }");
    assert_eq!(
        parse_error(&src),
        Error::TableShapeMismatch {
            line: line_of(&src, "values (\"1.0\""),
            expected: 2,
            found: 1
        }
    );

    let src = power_lib("", "rise_power (scalar) { values (\"1.0, 2.0\") ; }");
    assert_eq!(
        parse_error(&src),
        Error::TableShapeMismatch {
            line: line_of(&src, "values (\"1.0, 2.0\""),
            expected: 1,
            found: 2
        }
    );
}

#[test]
fn non_finite_entries_are_structured_errors() {
    let src = power_lib("", "rise_power (scalar) { values (\"nan\") ; }");
    assert_eq!(
        parse_error(&src),
        Error::NonFiniteValue {
            line: line_of(&src, "values (\"nan\""),
            text: "nan".to_owned()
        }
    );

    let src = power_lib("", "rise_power (scalar) { values (\"-inf\") ; }");
    assert_eq!(
        parse_error(&src),
        Error::NonFiniteValue {
            line: line_of(&src, "values (\"-inf\""),
            text: "-inf".to_owned()
        }
    );

    let src = power_lib(
        "lu_table_template (t) { variable_1 : input_net_transition ; index_1 (\"0.1, inf\") ; }",
        "rise_power (t) { values (\"1.0, 2.0\") ; }",
    );
    assert_eq!(
        parse_error(&src),
        Error::NonFiniteValue {
            line: line_of(&src, "index_1"),
            text: "inf".to_owned()
        }
    );

    let src =
        "library (syn) { leakage_power_unit : \"nW\" ; cell (c) { cell_leakage_power : NaN ; } }";
    assert_eq!(
        parse_error(src),
        Error::NonFiniteValue {
            line: 1,
            text: "NaN".to_owned()
        }
    );
}

#[test]
fn invalid_numbers_are_structured_errors() {
    let src = power_lib(SLEW_TEMPLATE, "rise_power (t) { values (\"1.0, two\") ; }");
    assert_eq!(
        parse_error(&src),
        Error::InvalidNumber {
            line: line_of(&src, "values (\"1.0, two\""),
            text: "two".to_owned()
        }
    );

    let src = power_lib(
        "lu_table_template (t) { variable_1 : input_net_transition ; index_1 (\"0.1, 0x2\") ; }",
        "rise_power (t) { values (\"1.0, 2.0\") ; }",
    );
    assert_eq!(
        parse_error(&src),
        Error::InvalidNumber {
            line: line_of(&src, "index_1"),
            text: "0x2".to_owned()
        }
    );

    let src = power_lib(SLEW_TEMPLATE, "rise_power (t) { values (\"1.0, 2.0,\") ; }");
    assert_eq!(
        parse_error(&src),
        Error::InvalidNumber {
            line: line_of(&src, "values (\"1.0, 2.0,\")"),
            text: String::new(),
        }
    );
}

#[test]
fn empty_entries_in_table_values_report_the_comma_line() {
    for (template, values) in [
        (TWO_D_TEMPLATE, "\"1,2,3\",\n, \"4,5,6\""),
        (SLEW_TEMPLATE, "1,\n,3"),
        (SLEW_TEMPLATE, "\n,1,3"),
        (SLEW_TEMPLATE, "1,3\n,"),
    ] {
        let rise = format!("rise_power (t) {{ values ({values}); }}");
        let src = power_lib(template, &rise);
        assert_eq!(
            parse_error(&src),
            Error::UnexpectedToken {
                line: line_of(&src, "values (") + 1,
                expected: "a nonempty numeric list entry",
            },
            "{values}"
        );
    }
}

#[test]
fn empty_entries_in_template_and_table_indices_report_the_comma_line() {
    let bad_index = "index_1 (1,\n,2)";
    for (template, rise) in [
        (
            SLEW_TEMPLATE.replace(r#"index_1 ("0.1, 0.2")"#, bad_index),
            "rise_power (t) { values (1,2); }".to_owned(),
        ),
        (
            SLEW_TEMPLATE.to_owned(),
            format!("rise_power (t) {{ {bad_index}; values (1,2); }}"),
        ),
    ] {
        let src = power_lib(&template, &rise);
        assert_eq!(
            parse_error(&src),
            Error::UnexpectedToken {
                line: line_of(&src, ",2)"),
                expected: "a nonempty numeric list entry",
            }
        );
    }
}

#[test]
fn nested_value_lists_are_not_silently_discarded() {
    let src = power_lib("", r#"rise_power (scalar) { values ("1", ("2")) ; }"#);
    assert_eq!(
        parse_error(&src),
        Error::UnexpectedToken {
            line: line_of(&src, "values ("),
            expected: "a number or a quoted number list",
        }
    );
}

#[test]
fn axis_breakpoints_must_be_nonnegative_and_strictly_increasing() {
    let template = |index: &str| {
        format!("lu_table_template (t) {{ variable_1 : input_net_transition ; index_1 (\"{index}\") ; }}")
    };
    let cases = ["0.2, 0.1", "0.1, 0.1", "-0.1, 0.1", "0.1, 0.2, 0.2"];
    for index in cases {
        let src = power_lib(
            &template(index),
            "rise_power (t) { values (\"1.0, 2.0\") ; }",
        );
        assert_eq!(
            parse_error(&src),
            Error::InvalidAxis {
                line: line_of(&src, "index_1"),
                variable: "input_net_transition".to_owned()
            },
            "{index}"
        );
    }

    let src = power_lib(
        SLEW_TEMPLATE,
        "rise_power (t) { index_1 (\"0.3, 0.2\") ; values (\"1.0, 2.0\") ; }",
    );
    assert_eq!(
        parse_error(&src),
        Error::InvalidAxis {
            line: line_of(&src, "0.3, 0.2"),
            variable: "input_net_transition".to_owned()
        }
    );
}

#[test]
fn unknown_axis_variables_are_structured_errors() {
    let src = power_lib(
        "lu_table_template (t) { variable_1 : related_pin_transition ; index_1 (\"0.1, 0.2\") ; }",
        "rise_power (t) { values (\"1.0, 2.0\") ; }",
    );
    assert_eq!(
        parse_error(&src),
        Error::UnknownAxisVariable {
            line: line_of(&src, "variable_1 : related_pin_transition"),
            variable: "related_pin_transition".to_owned()
        }
    );

    let src = power_lib(
        "lu_table_template (t) { variable_1 : input_net_transition ; variable_2 : equal_or_opposite_output_net_capacitance ; index_1 (\"0.1, 0.2\") ; index_2 (\"1.0\") ; }",
        "rise_power (t) { values (\"1.0, 2.0\") ; }",
    );
    assert_eq!(
        parse_error(&src),
        Error::UnknownAxisVariable {
            line: line_of(
                &src,
                "variable_2 : equal_or_opposite_output_net_capacitance"
            ),
            variable: "equal_or_opposite_output_net_capacitance".to_owned()
        }
    );
}

#[test]
fn three_dimensional_tables_are_unsupported() {
    let src = power_lib(
        "lu_table_template (t) { variable_1 : input_net_transition ; variable_2 : total_output_net_capacitance ; variable_3 : total_output_net_capacitance ; index_1 (\"0.1\") ; index_2 (\"1.0\") ; index_3 (\"1.0\") ; }",
        "rise_power (t) { values (\"1.0\") ; }",
    );
    assert_eq!(
        parse_error(&src),
        Error::UnsupportedTableDimension {
            line: line_of(&src, "variable_3"),
            dimensions: 3
        }
    );

    let src = power_lib(
        SLEW_TEMPLATE,
        "rise_power (t) { index_3 (\"1.0\") ; values (\"1.0, 2.0\") ; }",
    );
    assert_eq!(
        parse_error(&src),
        Error::UnsupportedTableDimension {
            line: line_of(&src, "index_3"),
            dimensions: 3
        }
    );
}

#[test]
fn template_problems_are_structured_errors() {
    let src = power_lib(
        SLEW_TEMPLATE,
        "rise_power (missing) { values (\"1.0, 2.0\") ; }",
    );
    assert_eq!(
        parse_error(&src),
        Error::UnknownTemplate {
            line: line_of(&src, "rise_power (missing)"),
            name: "missing".to_owned()
        }
    );

    let src = power_lib(SLEW_TEMPLATE, "rise_power () { values (\"1.0, 2.0\") ; }");
    assert_eq!(
        parse_error(&src),
        Error::MissingTemplateName {
            line: line_of(&src, "rise_power ()")
        }
    );

    let src = power_lib(
        "lu_table_template (t) { variable_1 : input_net_transition ; }",
        "rise_power (t) { values (\"1.0\") ; }",
    );
    assert_eq!(
        parse_error(&src),
        Error::MissingAttribute {
            line: line_of(&src, "lu_table_template (t)"),
            attribute: "index_1"
        }
    );

    let src = power_lib(
        "lu_table_template (t) { index_1 (\"0.1\") ; }",
        "rise_power (t) { values (\"1.0\") ; }",
    );
    assert_eq!(
        parse_error(&src),
        Error::MissingAttribute {
            line: line_of(&src, "lu_table_template (t)"),
            attribute: "variable_1"
        }
    );

    let src = power_lib(
        "lu_table_template (t) { variable_1 : input_net_transition ; variable_2 : total_output_net_capacitance ; index_1 (\"0.1\") ; }",
        "rise_power (t) { values (\"1.0\") ; }",
    );
    assert_eq!(
        parse_error(&src),
        Error::MissingAttribute {
            line: line_of(&src, "lu_table_template (t)"),
            attribute: "index_2"
        }
    );

    let src = power_lib(
        "lu_table_template (t) { variable_1 : input_net_transition ; index_1 (\"0.1\") ; index_2 (\"1.0\") ; }",
        "rise_power (t) { values (\"1.0\") ; }",
    );
    assert_eq!(
        parse_error(&src),
        Error::MissingAttribute {
            line: line_of(&src, "lu_table_template (t)"),
            attribute: "variable_2"
        }
    );
}

#[test]
fn referenced_template_names_must_be_unique() {
    let rise = "rise_power (t) { values (3,5); }";
    for kind in ["lu_table_template", "power_lut_template"] {
        let load = format!(
            "{kind} (\"t\") {{ variable_1 : total_output_net_capacitance; index_1 (0.1,0.2); }}"
        );
        for slew_kind in ["lu_table_template", "power_lut_template"] {
            let slew = SLEW_TEMPLATE.replace("lu_table_template", slew_kind);
            for (first, second, duplicate_kind) in [
                (slew.as_str(), load.as_str(), kind),
                (load.as_str(), slew.as_str(), slew_kind),
            ] {
                let template = format!("{first}\n/* duplicate */ {second}");
                let src = power_lib(&template, rise);
                assert_eq!(
                    parse_error(&src),
                    Error::DuplicateGroupName {
                        line: line_of(&src, "/* duplicate */"),
                        group: duplicate_kind.to_owned(),
                        name: "t".to_owned(),
                    }
                );

                // Templates that no power table refers to need no validation.
                let src = power_lib(&template, "rise_power (scalar) { values (1); }");
                assert!(Library::parse(&src).unwrap().templates.is_empty());
            }
        }
    }
}

#[test]
fn cell_names_must_be_unique_within_the_library() {
    let src = r#"
library (syn) {
  leakage_power_unit : "nW";
  cell (C) { cell_leakage_power : 1; }
  cell ("C") { cell_leakage_power : 7; }
}
"#;
    assert_eq!(
        parse_error(src),
        Error::DuplicateGroupName {
            line: line_of(src, "cell (\"C\")"),
            group: "cell".to_owned(),
            name: "C".to_owned(),
        }
    );
}

#[test]
fn pin_names_must_be_unique_within_each_cell() {
    let src = r#"
library (syn) {
  capacitive_load_unit (1, pf);
  cell (C) {
    pin (A) { capacitance : 2; }
    pin ("A") { capacitance : 8; }
  }
}
"#;
    assert_eq!(
        parse_error(src),
        Error::DuplicateGroupName {
            line: line_of(src, "pin (\"A\")"),
            group: "pin".to_owned(),
            name: "A".to_owned(),
        }
    );

    let src = r#"
library (syn) {
  capacitive_load_unit (1, pf);
  cell (C) { pin (A) { capacitance : 2; } }
  cell (D) { pin (A) { capacitance : 8; } }
}
"#;
    let library = Library::parse(src).unwrap();
    assert_close!(
        library
            .cell("C")
            .unwrap()
            .pin("A")
            .unwrap()
            .capacitance_f
            .unwrap(),
        2e-12
    );
    assert_close!(
        library
            .cell("D")
            .unwrap()
            .pin("A")
            .unwrap()
            .capacitance_f
            .unwrap(),
        8e-12
    );
}

#[test]
fn stray_punctuation_in_numeric_lists_is_rejected_at_its_source_line() {
    for punctuation in ['/', '\\'] {
        let rise = format!("rise_power (t) {{ values (3\n{punctuation}5); }}");
        let src = power_lib(SLEW_TEMPLATE, &rise);
        assert_eq!(
            parse_error(&src),
            Error::UnexpectedToken {
                line: line_of(&src, &format!("{punctuation}5")),
                expected: "a number or a quoted number list",
            }
        );

        let index = format!("index_1 (1\n{punctuation}2)");
        let template = SLEW_TEMPLATE.replace(r#"index_1 ("0.1, 0.2")"#, &index);
        for (template, rise) in [
            (template, "rise_power (t) { values (3,5); }".to_owned()),
            (
                SLEW_TEMPLATE.to_owned(),
                format!("rise_power (t) {{ {index}; values (3,5); }}"),
            ),
        ] {
            let src = power_lib(&template, &rise);
            assert_eq!(
                parse_error(&src),
                Error::UnexpectedToken {
                    line: line_of(&src, &format!("{punctuation}2")),
                    expected: "a number or a quoted number list",
                }
            );
        }
    }
}

#[test]
fn comments_and_continuations_in_numeric_lists_are_accepted() {
    let template = r#"lu_table_template (t) {
        variable_1 : input_net_transition;
        index_1 (1 /* comment */, \
                 2);
    }"#;
    let rise = r#"rise_power (t) {
        values (3, // comment
                \
                5);
    }"#;
    let src = power_lib(template, rise);
    let library = Library::parse(&src).unwrap();
    assert_close_slice!(
        library.template("t").unwrap().axes[0].breakpoints,
        [1e-9, 2e-9]
    );
    assert_close_slice!(
        library.cell("c").unwrap().internal_power[0]
            .rise_power
            .values,
        [3e-12, 5e-12]
    );
}

#[test]
fn unsupported_power_data_is_a_structured_error() {
    let src = power_lib(
        SLEW_TEMPLATE,
        "rise_power (t) { domain : x ; values (\"1.0, 2.0\") ; }",
    );
    assert_eq!(
        parse_error(&src),
        Error::UnsupportedAttribute {
            line: line_of(&src, "domain : x"),
            attribute: "domain".to_owned()
        }
    );

    let src = power_lib(
        SLEW_TEMPLATE,
        "rise_power (t) { index_2 (\"1.0\") ; values (\"1.0, 2.0\") ; }",
    );
    assert_eq!(
        parse_error(&src),
        Error::UnsupportedAttribute {
            line: line_of(&src, "index_2 (\"1.0\") ; values"),
            attribute: "index_2".to_owned()
        }
    );

    let src = power_lib(
        "",
        "rise_power (scalar) { values (\"1.0\") ; } power (scalar) { values (\"1.0\") ; }",
    );
    assert_eq!(
        parse_error(&src),
        Error::UnsupportedGroup {
            line: line_of(&src, "power (scalar)"),
            group: "power".to_owned()
        }
    );

    let src = "library (syn) { cell (c) { leakage_power () { mode (rw, read) ; value : 1.0 ; } } }";
    assert_eq!(
        parse_error(src),
        Error::UnsupportedAttribute {
            line: 1,
            attribute: "mode".to_owned()
        }
    );

    let src = "library (syn) { cell (c) { internal_power () { related_pin : \"A\" ; mode (rw, read) ; } } }";
    assert_eq!(
        parse_error(src),
        Error::UnsupportedAttribute {
            line: 1,
            attribute: "mode".to_owned()
        }
    );
}

#[test]
fn missing_power_attributes_are_structured_errors() {
    let src = power_lib("", "rise_power (scalar) { }");
    assert_eq!(
        parse_error(&src),
        Error::MissingAttribute {
            line: line_of(&src, "rise_power (scalar) { }"),
            attribute: "values"
        }
    );

    let src = r#"
library (syn) {
  time_unit : "1ns" ; voltage_unit : "1V" ; current_unit : "1mA" ; capacitive_load_unit (1.0, pf) ;
  cell (c) {
    internal_power () { related_pin : "A" ; rise_power (scalar) { values ("1.0") ; } }
  }
}
"#;
    assert_eq!(
        parse_error(src),
        Error::MissingAttribute {
            line: line_of(src, "internal_power ()"),
            attribute: "fall_power"
        }
    );

    let src = r#"
library (syn) {
  time_unit : "1ns" ; voltage_unit : "1V" ; current_unit : "1mA" ; capacitive_load_unit (1.0, pf) ;
  cell (c) {
    internal_power () { related_pin : "A" ; fall_power (scalar) { values ("1.0") ; } }
  }
}
"#;
    assert_eq!(
        parse_error(src),
        Error::MissingAttribute {
            line: line_of(src, "internal_power ()"),
            attribute: "rise_power"
        }
    );

    let src = r#"
library (syn) {
  cell (c) { leakage_power () { when : "A" ; } }
}
"#;
    assert_eq!(
        parse_error(src),
        Error::MissingAttribute {
            line: line_of(src, "leakage_power ()"),
            attribute: "value"
        }
    );
}

#[test]
fn malformed_statements_in_power_groups_are_structured_errors() {
    let src = r#"
library (syn) {
  leakage_power_unit : "nW" ;
  cell (c) { cell_leakage_power : 1.0 2.0 ; }
}
"#;
    assert_eq!(
        parse_error(src),
        Error::UnexpectedToken {
            line: line_of(src, "cell_leakage_power"),
            expected: "a number"
        }
    );

    let src = r#"
library (syn) {
  leakage_power_unit : "nW" ;
  cell () { cell_leakage_power : 1.0 ; }
}
"#;
    assert_eq!(
        parse_error(src),
        Error::UnexpectedToken {
            line: line_of(src, "cell ()"),
            expected: "a group name"
        }
    );

    let src = r#"
library (syn) {
  time_unit : ;
  cell (c) { area : 1.0 ; }
}
"#;
    assert_eq!(
        parse_error(src),
        Error::UnexpectedToken {
            line: line_of(src, "time_unit"),
            expected: "a unit"
        }
    );

    let src = "library (syn) {\n  cell (c) { area : 1.0 ; }\n}\n;\n";
    assert_eq!(
        parse_error(src),
        Error::UnexpectedToken {
            line: 4,
            expected: "a statement name"
        }
    );

    let src = "library (syn) {\n  cell (c) { : ; }\n}\n";
    assert_eq!(
        parse_error(src),
        Error::UnexpectedToken {
            line: 2,
            expected: "a statement name"
        }
    );
}

#[test]
fn a_missing_library_group_is_a_structured_error() {
    assert_eq!(parse_error(""), Error::MissingLibrary { line: 1 });
    assert_eq!(
        parse_error("/* nothing here */\n"),
        Error::MissingLibrary { line: 1 }
    );
    assert_eq!(
        parse_error("cell (c) { area : 1.0 ; }\n"),
        Error::MissingLibrary { line: 1 }
    );
}

#[test]
fn unterminated_constructs_are_structured_errors() {
    let src = "library (syn) {\n  cell (c) {\n    cell_leakage_power : 1.0 ;\n";
    assert_eq!(parse_error(src), Error::UnterminatedGroup { line: 2 });

    let src = "library (syn) {\n  cell (c\n  { area : 1.0 ; }\n}\n";
    assert_eq!(parse_error(src), Error::UnterminatedGroup { line: 2 });

    let src = "library (syn) {\n  leakage_power_unit : \"nW\" ;\n  cell (c) { leakage_power () { when : \"!A ; value : 1.0 ; } }\n}\n";
    assert_eq!(parse_error(src), Error::UnterminatedString { line: 3 });

    let src = "library (syn) {\n  /* never closed\n  cell (c) { area : 1.0 ; }\n}\n";
    assert_eq!(parse_error(src), Error::UnterminatedComment { line: 2 });
}

#[test]
fn empty_axes_are_rejected_in_templates_and_overrides() {
    let cases = [
        (
            SLEW_TEMPLATE.replace("index_1 (\"0.1, 0.2\")", "index_1 ()"),
            "rise_power (t) { values () ; }",
            "index_1 ()",
        ),
        (
            TWO_D_TEMPLATE.replace("index_2 (\"1.0, 2.0, 3.0\")", "index_2 ()"),
            "rise_power (t) { values () ; }",
            "index_2 ()",
        ),
        (
            SLEW_TEMPLATE.to_owned(),
            "rise_power (t) { index_1 () ; values () ; }",
            "index_1 ()",
        ),
        (
            TWO_D_TEMPLATE.to_owned(),
            "rise_power (t) { index_2 () ; values () ; }",
            "index_2 ()",
        ),
    ];
    for (template, rise, needle) in cases {
        let src = power_lib(&template, rise);
        let error = parse_error(&src);
        assert!(matches!(error, Error::InvalidAxis { .. }));
        assert_eq!(error.line(), line_of(&src, needle));
    }
}

#[test]
fn two_dimensional_tables_require_each_row_to_match_even_with_the_right_total() {
    for values in [
        r#""1", "2, 3, 4, 5, 6""#,
        r#""1, 2, 3, 4, 5, 6""#,
        r#""1, 2", "3, 4", "5, 6""#,
    ] {
        let rise = format!("rise_power (t) {{ values ({values}) ; }}");
        let src = power_lib(TWO_D_TEMPLATE, &rise);
        assert_eq!(
            parse_error(&src),
            Error::TableRowShapeMismatch {
                line: line_of(&src, "values ("),
                expected_rows: 2,
                expected_cols: 3,
            }
        );
    }

    let src = power_lib(
        TWO_D_TEMPLATE,
        r#"rise_power (t) {
            index_2 ("1, 2") ;
            values (
                "1",
                "2, 3, 4"
            ) ;
        }"#,
    );
    assert_eq!(
        parse_error(&src),
        Error::TableRowShapeMismatch {
            line: line_of(&src, r#""1","#),
            expected_rows: 2,
            expected_cols: 2,
        }
    );
}

#[test]
fn scalar_tables_and_templates_cannot_discard_declared_axes() {
    for index in ["index_1", "index_2"] {
        let rise = format!(r#"rise_power (scalar) {{ {index} ("1, 2") ; values ("1") ; }}"#);
        let src = power_lib("", &rise);
        assert_eq!(
            parse_error(&src),
            Error::UnsupportedAttribute {
                line: line_of(&src, &rise),
                attribute: index.to_owned(),
            }
        );
    }
    for template in [
        r#"lu_table_template (t) { variable_2 : input_net_transition ; index_2 ("1") ; }"#,
        r#"lu_table_template (t) { index_2 ("1") ; }"#,
        r#"lu_table_template (t) { }"#,
    ] {
        let src = power_lib(template, r#"rise_power (t) { values ("1") ; }"#);
        assert_eq!(
            parse_error(&src),
            Error::MissingAttribute {
                line: line_of(&src, template),
                attribute: "variable_1",
            }
        );
    }

    for (extra, dimension) in [
        (r#"index_3 ("1") ;"#, 3),
        (r#"variable_4 : input_net_transition ; index_4 ("1") ;"#, 4),
    ] {
        let template = SLEW_TEMPLATE.replace(" }", &format!(" {extra} }}"));
        let src = power_lib(&template, r#"rise_power (t) { values ("1, 2") ; }"#);
        assert_eq!(
            parse_error(&src),
            Error::UnsupportedTableDimension {
                line: line_of(&src, extra),
                dimensions: dimension,
            }
        );
    }
}

#[test]
fn si_conversion_must_produce_finite_quantities() {
    let cases = [
        ("voltage_unit : \"10V\" ;", "nom_voltage : 1e308 ;"),
        (
            "leakage_power_unit : \"10W\" ;",
            "default_cell_leakage_power : 1e308 ;",
        ),
        (
            "leakage_power_unit : \"10W\" ;",
            "cell (c) { cell_leakage_power : 1e308 ; }",
        ),
        (
            "leakage_power_unit : \"10W\" ;",
            "cell (c) { leakage_power () { value : 1e308 ; } }",
        ),
        (
            "capacitive_load_unit (10, F) ;",
            "cell (c) { pin (A) { capacitance : 1e308 ; } }",
        ),
    ];
    for (unit, body) in cases {
        let src = format!("library (syn) {{\n{unit}\n{body}\n}}");
        let error = parse_error(&src);
        assert!(matches!(error, Error::NonFiniteValue { .. }));
        assert_eq!(error.line(), 3);
    }

    let src = power_lib(SLEW_TEMPLATE, r#"rise_power (t) { values ("1e308, 2") ; }"#)
        .replace("1.0, pf", "10, F");
    let error = parse_error(&src);
    assert!(matches!(error, Error::NonFiniteValue { .. }));
    assert_eq!(error.line(), line_of(&src, "1e308"));

    let src = power_lib(
        &SLEW_TEMPLATE.replace("0.1, 0.2", "0, 1e308"),
        r#"rise_power (t) { values ("1, 2") ; }"#,
    )
    .replace("1ns", "10s");
    let error = parse_error(&src);
    assert!(matches!(error, Error::NonFiniteValue { .. }));
    assert_eq!(error.line(), line_of(&src, "1e308"));
}

#[test]
fn effective_axes_must_be_strictly_increasing_after_si_conversion() {
    let template = SLEW_TEMPLATE.replace("0.1, 0.2", "0, 1e-316");
    let cases = [
        (template.as_str(), r#"rise_power (t) { values ("1, 2") ; }"#),
        (
            SLEW_TEMPLATE,
            r#"rise_power (t) { index_1 ("0, 1e-316") ; values ("1, 2") ; }"#,
        ),
    ];
    for (template, rise) in cases {
        let src = power_lib(template, rise);
        assert_eq!(
            parse_error(&src),
            Error::InvalidAxis {
                line: line_of(&src, "1e-316"),
                variable: "input_net_transition".to_owned(),
            }
        );
    }
}

#[test]
fn skipped_groups_still_require_balanced_delimiters() {
    for body in ["vendor_extension (", "nested {"] {
        let src = format!("library (syn) {{\ncell (c) {{\npin (A) {{\ntiming () {{ {body}");
        let error = parse_error(&src);
        assert!(matches!(error, Error::UnterminatedGroup { .. }));
        assert_eq!(error.line(), 4);
    }
    let src = "library (syn) { cell (c) { pin (A) { timing () { payload ( } } } }";
    assert!(matches!(
        parse_error(src),
        Error::UnterminatedGroup { .. } | Error::UnexpectedToken { .. }
    ));
}

#[test]
fn two_dimensional_templates_reject_repeated_quantities() {
    let slew = ["input_net_transition", "input_transition_time"];
    let load = "total_output_net_capacitance";
    let mut repeated = Vec::new();
    for a in slew {
        for b in slew {
            repeated.push((a, b));
        }
    }
    repeated.push((load, load));
    for group in ["lu_table_template", "power_lut_template"] {
        for (first, second) in &repeated {
            let template = format!(
                "{group} (t) {{\n variable_1 : {first} ;\n variable_2 : {second} ;\n index_1 (\"1, 2\") ;\n index_2 (\"3, 4\") ;\n }}"
            );
            let src = power_lib(
                &template,
                "rise_power (t) { values (\"1, 2\", \"3, 4\") ; }",
            );
            assert_eq!(
                parse_error(&src),
                Error::RepeatedAxisQuantity {
                    line: line_of(&src, "variable_2"),
                    first: (*first).to_owned(),
                    second: (*second).to_owned(),
                },
                "{group} {first} {second}"
            );
        }
        for (first, second) in [
            ("input_net_transition", load),
            ("input_transition_time", load),
            (load, "input_net_transition"),
            (load, "input_transition_time"),
        ] {
            let template = format!(
                "{group} (t) {{ variable_1 : {first} ; variable_2 : {second} ; index_1 (\"1, 2\") ; index_2 (\"3, 4\") ; }}"
            );
            let src = power_lib(
                &template,
                "rise_power (t) { values (\"1, 2\", \"3, 4\") ; }",
            );
            assert!(Library::parse(&src).is_ok(), "{group} {first} {second}");
        }
    }
}

#[test]
fn optional_storage_model_keeps_the_power_readers_delimiter_checks() {
    let source = |body| format!("library (t) {{ cell (x) {{ ff (A, B) {{ {body} }} }} }}");
    let lib = Library::parse(&source("vendor tokens;")).unwrap();
    let cell = lib.cell("x").unwrap();
    assert!(cell.sequential);
    assert!(cell.sequential_model.is_none());
    assert!(Library::parse(&source("next_state : D);")).is_err());
}

const PG_LIB: &str = r#"library (syn_pg) {
  cell (retention) {
    pg_pin (VDD) { pg_type : primary_power ; voltage_name : VDD ; std_cell_main_rail : true ; }
    pg_pin (VSS) { pg_type : "primary_ground" ; voltage_name : "GND" ; }
    pg_pin (VDDB) { pg_type : backup_power ; std_cell_main_rail : false ; }
    pg_pin (VPW) {
      pg_type : pwell ;
      physical_connection : device_layer ;
    }
    pg_pin (VNW) { pg_type : nwell ; }
    pin (A) { direction : input ; }
  }
  cell (plain) { pin (A) { direction : input ; } }
}
"#;

#[test]
fn reads_power_and_ground_pins() {
    let lib = Library::parse(PG_LIB).unwrap();
    let cell = lib.cell("retention").unwrap();
    let expected = [
        ("VDD", PgType::PrimaryPower, Some("VDD"), Some(true)),
        ("VSS", PgType::PrimaryGround, Some("GND"), None),
        ("VDDB", PgType::BackupPower, None, Some(false)),
        ("VPW", PgType::Pwell, None, None),
        ("VNW", PgType::Nwell, None, None),
    ]
    .map(|(name, pg_type, voltage_name, std_cell_main_rail)| PgPin {
        name: name.to_owned(),
        pg_type,
        voltage_name: voltage_name.map(str::to_owned),
        std_cell_main_rail,
    });
    assert_eq!(cell.pg_pins, expected);
    assert_eq!(cell.pg_pin("VSS"), Some(&expected[1]));
    assert!(cell.pg_pin("A").is_none());
    assert!(cell.pin("VDD").is_none());
    assert_eq!(cell.pin("A").unwrap().name, "A");
    assert_eq!(cell.pins.len(), 1);
    assert!(lib.skipped_groups.is_empty());
    assert!(lib.cell("plain").unwrap().pg_pins.is_empty());
}

#[test]
fn every_pg_type_keyword_is_recognized() {
    for (name, pg_type) in [
        ("primary_power", PgType::PrimaryPower),
        ("primary_ground", PgType::PrimaryGround),
        ("backup_power", PgType::BackupPower),
        ("backup_ground", PgType::BackupGround),
        ("internal_power", PgType::InternalPower),
        ("internal_ground", PgType::InternalGround),
        ("pwell", PgType::Pwell),
        ("nwell", PgType::Nwell),
        ("deepnwell", PgType::DeepNwell),
        ("deeppwell", PgType::DeepPwell),
    ] {
        assert_eq!(PgType::from_name(name), Some(pg_type));
    }
    assert_eq!(PgType::from_name("power"), None);
}

#[test]
fn rejects_colliding_and_malformed_pg_pins() {
    // The body of a cell, starting at line 3.
    let parse = |body: &str| {
        let src = format!("library (l) {{\ncell (c) {{\n{body}\n}}\n}}\n");
        Library::parse(&src).map(|_| ())
    };
    let pg = "pg_pin (V) { pg_type : primary_power ; }";
    let signal = "pin (V) { direction : input ; }";
    for (first, second, group) in [
        (pg, pg, "pg_pin"),
        (signal, pg, "pg_pin"),
        (pg, signal, "pin"),
    ] {
        assert_eq!(
            parse(&format!("{first}\n{second}")),
            Err(Error::DuplicateGroupName {
                line: 4,
                group: group.into(),
                name: "V".into(),
            })
        );
    }
    let missing = Err(Error::MissingAttribute {
        line: 3,
        attribute: "pg_type",
    });
    assert_eq!(parse("pg_pin (V) { voltage_name : V ; }"), missing);
    for body in [
        "pg_pin () { pg_type : primary_power ; }",
        "pg_pin (\"\") { pg_type : primary_power ; }",
        "pg_pin (V, W) { pg_type : primary_power ; }",
        "pg_pin (V) ;",
        "pg_pin : V ;",
    ] {
        let error = parse(body).expect_err(body);
        assert_eq!(error.line(), 3, "{body}: {error}");
    }
    // The defective attribute is at line 4.
    for attribute in [
        "pg_type : supply ;",
        "pg_type : ;",
        "pg_type : primary_power primary_ground ;",
        "pg_type (primary_power) ;",
        "voltage_name : ;",
        "voltage_name : \"\" ;",
        "voltage_name : V W ;",
        "voltage_name (V) ;",
        "std_cell_main_rail : yes ;",
        "std_cell_main_rail : ;",
        "std_cell_main_rail (true) ;",
    ] {
        let pg_type = if attribute.starts_with("pg_type") {
            ""
        } else {
            "pg_type : primary_power ;"
        };
        let body = format!("pg_pin (V) {{ {pg_type}\n{attribute} }}");
        let error = parse(&body).expect_err(&body);
        assert!(
            matches!(error, Error::UnexpectedToken { line: 4, .. }),
            "{body}: {error}"
        );
    }
    assert_eq!(
        parse("pg_pin (V) { pg_type : pwell ;\npg_type : nwell ; }"),
        Err(Error::DuplicateAttribute {
            line: 4,
            attribute: "pg_type".into(),
        })
    );
}
