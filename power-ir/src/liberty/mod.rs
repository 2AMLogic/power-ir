//! Liberty (`.lib`) reader for the power-related subset of a cell library.
//!
//! The reader walks the `library`, `cell`, `pin` and `pg_pin` groups of one
//! library and lifts `cell_leakage_power`, `leakage_power()`, `internal_power()`
//! and pin `capacitance`, `rise_capacitance` and `fall_capacitance` into typed,
//! SI-normalized structs. It keeps the pin `direction`, and the power and
//! ground pins of each cell, for [`crate::verilog`]. For activity propagation
//! it also keeps output functions and single-bit flip-flop and latch models.
//! Other groups are skipped by balanced-brace matching, so timing, noise
//! and power-intent data cannot disturb the power data. Each table keeps the
//! axis identity declared by its template, so a later lookup can resolve the
//! axis order without reading the library again.
//!
//! # Specification
//!
//! Behaviour follows the *Liberty User Guides and Reference Manual Suite,
//! Version 2017.06* (Synopsys, Inc.), cited below as Vol. 1 or Reference
//! Manual with their printed page numbers:
//!
//! - Statement forms and backslash line continuation: Vol. 1, ch. 1,
//!   "Statements", pp. 1-3 to 1-5. An escaped `\"` inside a string: Reference
//!   Manual, ch. 2, `function` attribute, p. 2-35.
//! - Library units: Vol. 1, ch. 2, "Defining Units", pp. 2-9 to 2-11, and
//!   Reference Manual, ch. 1: `time_unit` and `voltage_unit` (p. 1-17),
//!   `capacitive_load_unit` (pp. 1-19 to 1-20) and `leakage_power_unit`
//!   (p. 1-12).
//! - Leakage power: Vol. 1, ch. 8, "Modeling for Leakage Power", pp. 8-4 to
//!   8-9, and Reference Manual, ch. 2: `cell_leakage_power` (p. 2-6) and the
//!   `leakage_power` group (p. 2-101).
//! - Internal power tables: Vol. 1, ch. 8, pp. 8-13 to 8-41, and Reference
//!   Manual: ch. 1, `power_lut_template` group (pp. 1-69 to 1-71) and
//!   `lu_table_template` group (pp. 1-50 to 1-55); ch. 3, `internal_power`
//!   group (pp. 3-70 to 3-77) and the `fall_power`, `power` and `rise_power`
//!   groups (pp. 3-78 to 3-81).
//! - Power and ground pins: Reference Manual, ch. 2, the `pg_pin` group of a
//!   `cell`, with its `pg_type`, `voltage_name` and `std_cell_main_rail`
//!   attributes.
//!
//! # Units
//!
//! A unit is declared as `<multiplier><SI prefix><symbol>`, for example
//! `1ns`, `100mV`, `(1.0, pf)` or `nW`. The suite enumerates particular
//! entries (`1ps`, `10ps`, `100ps`, `1ns` for time; `ff` and `pf` for
//! capacitance; Table 8-2 of Vol. 1 for leakage power). The reader accepts any
//! SI prefix with the matching symbol, which covers the enumerated entries and
//! the bare prefixed forms such as `nW`. Anything else, including a unit of
//! the wrong quantity or a zero scale, is [`Error::UnknownUnit`].
//!
//! | Quantity | Declaration | Scale when absent |
//! |---|---|---|
//! | time | `time_unit` | `1ns` |
//! | voltage | `voltage_unit` | `1V` |
//! | capacitance | `capacitive_load_unit (value, unit)` | none; [`Error::MissingUnit`] once capacitance or internal energy is read |
//! | leakage power | `leakage_power_unit` | none; [`Error::MissingUnit`] once leakage is read |
//! | internal energy | `capacitive_load_unit x voltage_unit^2` | see below |
//!
//! ## Internal energy
//!
//! The published text fixes the meaning of a table value but not its unit.
//! Reference Manual, ch. 3, `rise_power` and `fall_power` groups (pp. 3-78 to
//! 3-80): the `values` are the amount of energy the cell consumes internally
//! per transition, converted to power by multiplying by the transitions per
//! unit time, with `nindex_1 x nindex_2` numbers for a two-dimensional table
//! and each quoted group forming a row. Vol. 1, ch. 14, p. 14-2 likewise calls
//! them the internal energy data of the nonlinear power model. No clause of
//! the suite names the unit of that energy, and `leakage_power_unit` is
//! defined only for leakage-power values.
//!
//! The reader uses the convention
//!
//! `1 table unit = capacitive_load_unit x voltage_unit^2`
//!
//! which the available evidence supports:
//!
//! - The worked table of Vol. 1 (p. 8-40) holds a few units per transition
//!   against loads up to 20.0, in the capacitance unit of the guide's
//!   complete library examples, `pf` (pp. 2-11, 8-9): picojoules under this
//!   rule. The product `leakage_power_unit x time_unit` would instead make
//!   those values zeptojoules in the guide's `1pW`, `1ns` example library
//!   (p. 8-9), which no cell dissipates in one transition.
//! - `report_power` of OpenROAD 26Q3-1510-g6cb3f2b704, run as an external
//!   black box, scaled the internal power of a cell whose scalar rise and
//!   fall tables are 1.0 by `capacitive_load_unit` and by the square of
//!   `voltage_unit`, and by neither `current_unit`, `time_unit`,
//!   `leakage_power_unit` nor the supply voltage (measured 2026-12-20). For
//!   one such cell at `1V` and `1pF`, `create_clock -period 1`,
//!   `set_power_activity -global -activity 1.0 -duty 0.5` and
//!   `report_power -instances {u1} -digits 12` printed
//!   `1.000000047497e-03` W: one picojoule per nanosecond.
//! - Two public libraries declare units under which the candidate rules
//!   disagree: Nangate45 (`1mA`, `1ns`, `1ff`) and IHP SG13G2 (`1uA`,
//!   `1ns`, `1pf`). Read with this rule, their rising tables hold 1.8 to 3.8
//!   fJ for a Nangate45 AND2_X1 and 6.9 to 13.4 fJ for an SG13G2 a21o_1.
//!   Under `voltage_unit x current_unit x time_unit` the Nangate45 energies
//!   would be 1000 times larger, several picojoules, where the `C x V^2`
//!   switching energy of its largest tabulated load is only 73 fJ (60.6 ff at
//!   the 1.1 V supply), and the SG13G2 energies 1000 times smaller.
//!
//! For a consistent unit set the rule equals `voltage_unit x current_unit x
//! time_unit`: at `1V`, `1mA`, `1ns`, `1pF` one unit is `1e-12 F x (1 V)^2 =
//! 1e-12 J`, the supply energy `C x V^2` of a 1 pF load charged to 1 V.
//! With `1V` and `1ff` it is `1e-15 J`; with `100mV` and `1pF`, `1e-14 J`.
//! These cases are asserted in `tests/liberty_parse.rs`.
//!
//! # Tables
//!
//! A table names its template, the predefined `scalar` or a
//! `lu_table_template`/`power_lut_template` group. `index_1` and `index_2`
//! given in the table replace the template breakpoints for that table
//! (Reference Manual, ch. 1, p. 1-70). Breakpoints must be non-negative and
//! strictly increasing (Vol. 1, ch. 8, "Template Breakpoints", p. 8-17), including
//! after conversion to SI. Every axis must contain at least one breakpoint.
//! Two-dimensional tables require one row per `index_1` breakpoint and one
//! value per `index_2` breakpoint in every row. Validated values are stored
//! row-major in joules, axes in seconds or farads.
//!
//! Supported axis variables are `input_net_transition` and
//! `total_output_net_capacitance` (the `lu_table_template` names) and
//! `input_transition_time` (the `power_lut_template` name, Reference Manual,
//! ch. 1, p. 1-69). Three-dimensional tables and any other variable are
//! rejected, but only for templates a power table actually references.
//!
//! [`evaluate`] returns the energy a table holds at an input slew and an
//! output load, interpolating between the breakpoints and treating a
//! coordinate beyond them as the caller's [`Boundary`] choice.
//!
//! # Scope of interpretation
//!
//! Inside `leakage_power` and `internal_power` groups the reader interprets
//! `when`, `value`, `related_pin` and `related_pg_pin` and rejects anything
//! else, so mode-dependent or three-dimensional data is refused rather than
//! misread. `internal_power` groups are accepted inside a `pin` group, as
//! published, and directly inside a `cell` group, where common libraries place
//! them. A negative or missing `cell_leakage_power` falls back to
//! `default_cell_leakage_power` (Reference Manual, ch. 2, p. 2-6).
//!
//! A `pg_pin` group must name one pin and declare a `pg_type` of
//! [`PgType`]. `voltage_name`, when declared, is one nonempty name and
//! `std_cell_main_rail` is `true` or `false`. Its other attributes and groups
//! are not interpreted.
//!
//! Cell names must be unique within the library, the names of `pin` and
//! `pg_pin` groups together within their cell,
//! and each referenced template name must identify exactly one definition
//! across both supported template group types.

mod lookup;
mod parse;
#[cfg(test)]
mod power_survey;

use std::collections::HashSet;
use std::fmt;

use parse::{Attribute, Group, Statement, Token, Value};

pub use lookup::{evaluate, Boundary, LookupError};

/// Maximum number of distinct skipped group names kept in
/// [`Library::skipped_groups`].
pub const MAX_SKIPPED_GROUPS: usize = 32;

/// Physical quantity of a lookup-table axis.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Quantity {
    /// Seconds.
    Time,
    /// Farads.
    Capacitance,
}

/// Axis variable of a lookup-table template.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Variable {
    /// `input_net_transition`, the transition time at the related input pin.
    InputNetTransition,
    /// `input_transition_time`, the `power_lut_template` spelling of the same
    /// quantity.
    InputTransitionTime,
    /// `total_output_net_capacitance`, the load on the output net.
    TotalOutputNetCapacitance,
}

impl Variable {
    /// The Liberty keyword for the variable, or `None` for any other name.
    pub fn from_name(name: &str) -> Option<Self> {
        match name {
            "input_net_transition" => Some(Self::InputNetTransition),
            "input_transition_time" => Some(Self::InputTransitionTime),
            "total_output_net_capacitance" => Some(Self::TotalOutputNetCapacitance),
            _ => None,
        }
    }

    /// The Liberty keyword for the variable.
    pub fn name(self) -> &'static str {
        match self {
            Self::InputNetTransition => "input_net_transition",
            Self::InputTransitionTime => "input_transition_time",
            Self::TotalOutputNetCapacitance => "total_output_net_capacitance",
        }
    }

    /// The quantity measured along the axis.
    pub fn quantity(self) -> Quantity {
        match self {
            Self::InputNetTransition | Self::InputTransitionTime => Quantity::Time,
            Self::TotalOutputNetCapacitance => Quantity::Capacitance,
        }
    }
}

/// SI scale of the units declared by a library.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Units {
    /// Seconds per library time unit.
    pub time_s: f64,
    /// Volts per library voltage unit.
    pub voltage_v: f64,
    /// Farads per library capacitance unit; absent when undeclared.
    pub capacitance_f: Option<f64>,
    /// Watts per library leakage power unit; absent when undeclared.
    pub leakage_power_w: Option<f64>,
}

impl Default for Units {
    fn default() -> Self {
        Self {
            time_s: 1e-9,
            voltage_v: 1.0,
            capacitance_f: None,
            leakage_power_w: None,
        }
    }
}

impl Units {
    /// Joules per internal-power table unit, the product of the capacitance
    /// scale and the square of the voltage scale; absent when
    /// `capacitive_load_unit` is undeclared.
    pub fn internal_energy_j(&self) -> Option<f64> {
        self.capacitance_f
            .map(|capacitance| capacitance * self.voltage_v * self.voltage_v)
    }
}

/// One axis of a lookup table: its variable and its breakpoints in SI units.
#[derive(Debug, Clone, PartialEq)]
pub struct Axis {
    /// The quantity measured along the axis.
    pub variable: Variable,
    /// Nonempty, strictly increasing breakpoints, in seconds or farads.
    pub breakpoints: Vec<f64>,
}

/// A `lu_table_template` or `power_lut_template` referenced by a power table.
#[derive(Debug, Clone, PartialEq)]
pub struct TableTemplate {
    /// Template name.
    pub name: String,
    /// Declared axes in `variable_1`, `variable_2` order.
    pub axes: Vec<Axis>,
}

/// A `rise_power` or `fall_power` table with SI axes and joule values.
#[derive(Debug, Clone, PartialEq)]
pub struct PowerTable {
    /// Name of the template the table names.
    pub template: String,
    /// Axes in `index_1`, `index_2` order; empty for the `scalar` template.
    pub axes: Vec<Axis>,
    /// Energy per transition in joules, row-major over the axes.
    pub values: Vec<f64>,
    ncols: usize,
}

impl PowerTable {
    /// Number of rows: one for each `index_1` breakpoint, or for each value of
    /// a one-dimensional table.
    pub fn rows(&self) -> usize {
        self.values.len() / self.ncols
    }

    /// Number of columns: one for each `index_2` breakpoint, or 1 for a scalar
    /// or one-dimensional table.
    pub fn cols(&self) -> usize {
        self.ncols
    }

    /// Energy in joules at a row and column, or `None` outside the table.
    pub fn get(&self, row: usize, col: usize) -> Option<f64> {
        (row < self.rows() && col < self.ncols).then(|| self.values[row * self.ncols + col])
    }

    /// The axis measuring `variable`, or `None` when the table has none.
    pub fn axis(&self, variable: Variable) -> Option<&Axis> {
        self.axes.iter().find(|axis| axis.variable == variable)
    }
}

/// State-dependent leakage power of a cell.
#[derive(Debug, Clone, PartialEq)]
pub struct StateLeakage {
    /// Liberty Boolean expression selecting the state; `None` for the
    /// unconditional value.
    pub when: Option<String>,
    /// `related_pg_pin`, kept as an identity only; `None` when absent.
    pub related_pg_pin: Option<String>,
    /// Leakage power in watts.
    pub power_w: f64,
}

/// Internal energy of one pin transition.
#[derive(Debug, Clone, PartialEq)]
pub struct InternalPower {
    /// Pin whose group contains the `internal_power` group; `None` for a
    /// cell-level group.
    pub pin: Option<String>,
    /// Names in `related_pin`.
    pub related_pins: Vec<String>,
    /// Liberty Boolean expression selecting the state; `None` when absent.
    pub when: Option<String>,
    /// `related_pg_pin`, kept as an identity only; `None` when absent.
    pub related_pg_pin: Option<String>,
    /// Energy per rising output transition.
    pub rise_power: PowerTable,
    /// Energy per falling output transition.
    pub fall_power: PowerTable,
}

/// The `direction` a pin declares.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Direction {
    /// `input`.
    Input,
    /// `output`.
    Output,
    /// `inout`.
    Inout,
    /// `internal`.
    Internal,
}

/// A cell pin.
#[derive(Debug, Clone, PartialEq)]
pub struct Pin {
    /// Pin name.
    pub name: String,
    /// The `direction` of the pin; `None` when it declares none, repeats the
    /// attribute or gives any other value. [`crate::verilog`] needs it.
    pub direction: Option<Direction>,
    /// Nominal pin capacitance in farads, when declared.
    pub capacitance_f: Option<f64>,
    /// Rising-edge pin capacitance in farads, when declared.
    pub rise_capacitance_f: Option<f64>,
    /// Falling-edge pin capacitance in farads, when declared.
    pub fall_capacitance_f: Option<f64>,
    /// The `function` expression as the library spells it; `None` when the
    /// pin declares none. A declaration that is repeated or is not a single
    /// string is kept as the empty string, which no consumer can evaluate.
    pub function: Option<String>,
    /// Whether the pin declares `three_state`, so that `function` alone does
    /// not describe the value of its net.
    pub three_state: bool,
    /// Whether this output uses the state-table attribute `state_function`.
    pub state_function: bool,
}

/// The sampling event and data function of one bit of storage.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Storage {
    /// An edge-triggered Liberty `ff` group.
    FlipFlop {
        /// Boolean expression whose rising edge captures the data.
        clocked_on: String,
        /// Value captured on that edge.
        next_state: String,
    },
    /// A level-sensitive Liberty `latch` group.
    Latch {
        /// Boolean expression selecting the transparent phase.
        enable: String,
        /// Value passed during that phase.
        data_in: String,
    },
}

/// A single Liberty `ff` or `latch` (Liberty Reference Manual, ch. 2,
/// groups of those names). Expressions retain the library's spelling.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Sequential {
    /// First and second state variable, in declaration order.
    pub variables: [String; 2],
    /// Clock or enable and data.
    pub storage: Storage,
    /// Asynchronous clear expression, active when true.
    pub clear: Option<String>,
    /// Asynchronous preset expression, active when true.
    pub preset: Option<String>,
    /// Values of both state variables during simultaneous clear and preset.
    pub clear_preset: [Option<String>; 2],
}

/// The `pg_type` of a `pg_pin`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PgType {
    /// `primary_power`.
    PrimaryPower,
    /// `primary_ground`.
    PrimaryGround,
    /// `backup_power`.
    BackupPower,
    /// `backup_ground`.
    BackupGround,
    /// `internal_power`.
    InternalPower,
    /// `internal_ground`.
    InternalGround,
    /// `pwell`.
    Pwell,
    /// `nwell`.
    Nwell,
    /// `deepnwell`.
    DeepNwell,
    /// `deeppwell`.
    DeepPwell,
}

impl PgType {
    /// The type a Liberty keyword names, or `None` for any other text.
    pub fn from_name(name: &str) -> Option<Self> {
        match name {
            "primary_power" => Some(Self::PrimaryPower),
            "primary_ground" => Some(Self::PrimaryGround),
            "backup_power" => Some(Self::BackupPower),
            "backup_ground" => Some(Self::BackupGround),
            "internal_power" => Some(Self::InternalPower),
            "internal_ground" => Some(Self::InternalGround),
            "pwell" => Some(Self::Pwell),
            "nwell" => Some(Self::Nwell),
            "deepnwell" => Some(Self::DeepNwell),
            "deeppwell" => Some(Self::DeepPwell),
            _ => None,
        }
    }
}

/// A power, ground or well pin of a cell, from a `pg_pin` group.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PgPin {
    /// Pin name.
    pub name: String,
    /// `pg_type`.
    pub pg_type: PgType,
    /// `voltage_name`; `None` when absent.
    pub voltage_name: Option<String>,
    /// `std_cell_main_rail`; `None` when absent.
    pub std_cell_main_rail: Option<bool>,
}

/// A cell of the library.
#[derive(Debug, Clone, PartialEq)]
pub struct Cell {
    /// Cell name.
    pub name: String,
    /// `cell_leakage_power` in watts, or the library default when the
    /// attribute is missing or negative.
    pub leakage_power_w: f64,
    /// `leakage_power` groups in document order.
    pub state_leakage: Vec<StateLeakage>,
    /// `pin` groups in document order.
    pub pins: Vec<Pin>,
    /// `pg_pin` groups in document order.
    pub pg_pins: Vec<PgPin>,
    /// `internal_power` groups in document order, pin-level and cell-level.
    pub internal_power: Vec<InternalPower>,
    /// Whether the cell holds an `ff`, `latch`, `ff_bank`, `latch_bank` or
    /// `statetable` group, so its outputs depend on stored state.
    pub sequential: bool,
    /// Model of an unambiguous single-bit sequential group.
    pub sequential_model: Option<Sequential>,
}

impl Cell {
    /// The pin with the given name.
    pub fn pin(&self, name: &str) -> Option<&Pin> {
        self.pins.iter().find(|pin| pin.name == name)
    }

    /// The power or ground pin with the given name.
    pub fn pg_pin(&self, name: &str) -> Option<&PgPin> {
        self.pg_pins.iter().find(|pin| pin.name == name)
    }
}

/// The power-related content of one Liberty library.
#[derive(Debug, Clone, PartialEq)]
pub struct Library {
    /// Library name.
    pub name: String,
    /// Declared units.
    pub units: Units,
    /// `nom_voltage` in volts.
    pub nom_voltage_v: Option<f64>,
    /// `default_cell_leakage_power` in watts, 0.0 when undeclared.
    pub default_cell_leakage_power_w: f64,
    /// Templates referenced by power tables, in first-reference order.
    pub templates: Vec<TableTemplate>,
    /// Cells in document order.
    pub cells: Vec<Cell>,
    /// Distinct names of skipped groups, at most [`MAX_SKIPPED_GROUPS`].
    pub skipped_groups: Vec<String>,
    /// Skipped group occurrences whose names could not be retained after
    /// reaching [`MAX_SKIPPED_GROUPS`], including repeated omitted names.
    pub skipped_groups_omitted: usize,
}

impl Library {
    /// Reads the power-related content of the first `library` group in a
    /// Liberty source.
    pub fn parse(src: &str) -> Result<Self, Error> {
        let statements = parse::parse(src)?;
        let root = statements.iter().find_map(|statement| match statement {
            Statement::Group(group) if group.name == "library" => Some(group),
            _ => None,
        });
        read_library(root.ok_or(Error::MissingLibrary { line: 1 })?)
    }

    /// The cell with the given name.
    pub fn cell(&self, name: &str) -> Option<&Cell> {
        self.cells.iter().find(|cell| cell.name == name)
    }

    /// The referenced template with the given name.
    pub fn template(&self, name: &str) -> Option<&TableTemplate> {
        self.templates.iter().find(|template| template.name == name)
    }
}

/// A malformed or unsupported Liberty input. Every variant names the line
/// where the problem was found.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Error {
    /// A string literal is never closed.
    UnterminatedString {
        /// Line of the opening quote.
        line: usize,
    },
    /// A `/*` comment is never closed.
    UnterminatedComment {
        /// Line of the opening `/*`.
        line: usize,
    },
    /// A `(` or `{` is never closed.
    UnterminatedGroup {
        /// Line of the opening parenthesis or brace.
        line: usize,
    },
    /// A statement is malformed or an attribute has the wrong shape.
    UnexpectedToken {
        /// Line of the offending token.
        line: usize,
        /// What the reader expected instead.
        expected: &'static str,
    },
    /// The input holds no `library` group.
    MissingLibrary {
        /// Line where the group was expected.
        line: usize,
    },
    /// A unit declaration does not name a unit of the expected quantity.
    UnknownUnit {
        /// Line of the declaration.
        line: usize,
        /// Declared text.
        text: String,
    },
    /// A quantity is read but its unit is not declared.
    MissingUnit {
        /// Line where the quantity is read.
        line: usize,
        /// Name of the missing unit attribute.
        unit: &'static str,
    },
    /// A number does not parse.
    InvalidNumber {
        /// Line of the number.
        line: usize,
        /// Offending text.
        text: String,
    },
    /// A number or its SI conversion is `nan` or infinite.
    NonFiniteValue {
        /// Line of the number.
        line: usize,
        /// Offending text.
        text: String,
    },
    /// A referenced template declares an axis variable the reader supports
    /// neither.
    UnknownAxisVariable {
        /// Line of the `variable_n` attribute.
        line: usize,
        /// Declared variable name.
        variable: String,
    },
    /// A referenced table or template has more than two axes.
    UnsupportedTableDimension {
        /// Line of the third variable or index.
        line: usize,
        /// Number of axes declared.
        dimensions: usize,
    },
    /// A table names a template the library does not define.
    UnknownTemplate {
        /// Line of the table.
        line: usize,
        /// Template name.
        name: String,
    },
    /// A table group names no template.
    MissingTemplateName {
        /// Line of the table group.
        line: usize,
    },
    /// A group lacks an attribute the reader requires.
    MissingAttribute {
        /// Line of the group.
        line: usize,
        /// Name of the missing attribute.
        attribute: &'static str,
    },
    /// A group declares a single-valued power attribute more than once.
    DuplicateAttribute {
        /// Line of the repeated declaration.
        line: usize,
        /// Name of the repeated attribute.
        attribute: String,
    },
    /// More than one cell, `pin` or `pg_pin`, or referenced template has the
    /// same name within its parent.
    DuplicateGroupName {
        /// Line of the repeated group declaration.
        line: usize,
        /// Type of the repeated group.
        group: String,
        /// The ambiguous name.
        name: String,
    },
    /// An interpreted power group holds an attribute the reader does not
    /// support.
    UnsupportedAttribute {
        /// Line of the attribute.
        line: usize,
        /// Attribute name.
        attribute: String,
    },
    /// An interpreted power group holds a group the reader does not support.
    UnsupportedGroup {
        /// Line of the group.
        line: usize,
        /// Group name.
        group: String,
    },
    /// An internal power characterization declares the same edge twice.
    DuplicatePowerTable {
        /// Line of the second table group.
        line: usize,
        /// Name of the repeated table group.
        group: String,
    },
    /// The number of table values differs from the product of the index
    /// lengths.
    TableShapeMismatch {
        /// Line of the values attribute.
        line: usize,
        /// Required number of values.
        expected: usize,
        /// Number of values found.
        found: usize,
    },
    /// A two-dimensional table has an incorrect row count or row width.
    TableRowShapeMismatch {
        /// Line of the values attribute or offending row.
        line: usize,
        /// Required number of rows.
        expected_rows: usize,
        /// Required number of values per row.
        expected_cols: usize,
    },
    /// Both axes of a template measure the same physical quantity.
    RepeatedAxisQuantity {
        /// Line of the second variable declaration.
        line: usize,
        /// Variable name of the first axis.
        first: String,
        /// Variable name of the second axis.
        second: String,
    },
    /// Axis breakpoints are empty, negative or not strictly increasing.
    InvalidAxis {
        /// Line of the index attribute.
        line: usize,
        /// Variable name of the axis.
        variable: String,
    },
}

impl Error {
    /// Line of the input where the error was found.
    pub fn line(&self) -> usize {
        match self {
            Self::UnterminatedString { line }
            | Self::UnterminatedComment { line }
            | Self::UnterminatedGroup { line }
            | Self::UnexpectedToken { line, .. }
            | Self::MissingLibrary { line }
            | Self::UnknownUnit { line, .. }
            | Self::MissingUnit { line, .. }
            | Self::InvalidNumber { line, .. }
            | Self::NonFiniteValue { line, .. }
            | Self::UnknownAxisVariable { line, .. }
            | Self::UnsupportedTableDimension { line, .. }
            | Self::UnknownTemplate { line, .. }
            | Self::MissingTemplateName { line }
            | Self::MissingAttribute { line, .. }
            | Self::DuplicateAttribute { line, .. }
            | Self::DuplicateGroupName { line, .. }
            | Self::UnsupportedAttribute { line, .. }
            | Self::UnsupportedGroup { line, .. }
            | Self::DuplicatePowerTable { line, .. }
            | Self::TableShapeMismatch { line, .. }
            | Self::TableRowShapeMismatch { line, .. }
            | Self::RepeatedAxisQuantity { line, .. }
            | Self::InvalidAxis { line, .. } => *line,
        }
    }
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::UnterminatedString { line } => {
                write!(f, "unterminated string literal at line {line}")
            }
            Self::UnterminatedComment { line } => write!(f, "unterminated comment at line {line}"),
            Self::UnterminatedGroup { line } => {
                write!(
                    f,
                    "group or argument list opened at line {line} is never closed"
                )
            }
            Self::UnexpectedToken { line, expected } => {
                write!(f, "expected {expected} at line {line}")
            }
            Self::MissingLibrary { line } => write!(f, "no library group at line {line}"),
            Self::UnknownUnit { line, text } => {
                write!(f, "unknown unit {text:?} at line {line}")
            }
            Self::MissingUnit { line, unit } => {
                write!(f, "missing {unit} for a value read at line {line}")
            }
            Self::InvalidNumber { line, text } => {
                write!(f, "invalid number {text:?} at line {line}")
            }
            Self::NonFiniteValue { line, text } => {
                write!(f, "non-finite number {text:?} at line {line}")
            }
            Self::UnknownAxisVariable { line, variable } => {
                write!(f, "unsupported axis variable {variable:?} at line {line}")
            }
            Self::UnsupportedTableDimension { line, dimensions } => {
                write!(
                    f,
                    "{dimensions}-dimensional table at line {line} is not supported"
                )
            }
            Self::UnknownTemplate { line, name } => {
                write!(f, "unknown template {name:?} at line {line}")
            }
            Self::MissingTemplateName { line } => {
                write!(f, "table at line {line} names no template")
            }
            Self::MissingAttribute { line, attribute } => {
                write!(f, "missing {attribute} in the group at line {line}")
            }
            Self::DuplicateAttribute { line, attribute } => {
                write!(f, "duplicate attribute {attribute:?} at line {line}")
            }
            Self::DuplicateGroupName { line, group, name } => {
                write!(f, "duplicate {group} name {name:?} at line {line}")
            }
            Self::UnsupportedAttribute { line, attribute } => {
                write!(f, "unsupported attribute {attribute:?} at line {line}")
            }
            Self::UnsupportedGroup { line, group } => {
                write!(f, "unsupported group {group:?} at line {line}")
            }
            Self::DuplicatePowerTable { line, group } => {
                write!(f, "duplicate {group} table at line {line}")
            }
            Self::TableShapeMismatch {
                line,
                expected,
                found,
            } => {
                write!(
                    f,
                    "table at line {line} holds {found} values where the index lengths require {expected}"
                )
            }
            Self::TableRowShapeMismatch {
                line,
                expected_rows,
                expected_cols,
            } => write!(
                f,
                "table at line {line} must have {expected_rows} rows of {expected_cols} values each"
            ),
            Self::RepeatedAxisQuantity {
                line,
                first,
                second,
            } => write!(
                f,
                "axes {first:?} and {second:?} measure the same quantity (second declared at line {line})"
            ),
            Self::InvalidAxis { line, variable } => {
                write!(
                    f,
                    "axis {variable:?} at line {line} must be nonempty, non-negative and strictly increasing"
                )
            }
        }
    }
}

impl std::error::Error for Error {}

struct Reader<'a> {
    units: Units,
    default_leakage_w: f64,
    templates: Vec<&'a Group>,
    resolved: Vec<TableTemplate>,
    skipped_groups: Vec<String>,
    skipped_groups_omitted: usize,
}

fn read_library(group: &Group) -> Result<Library, Error> {
    let units = read_units(group)?;
    let mut reader = Reader {
        units,
        default_leakage_w: 0.0,
        templates: group
            .body
            .iter()
            .filter_map(|statement| match statement {
                Statement::Group(template)
                    if matches!(
                        template.name.as_str(),
                        "lu_table_template" | "power_lut_template"
                    ) =>
                {
                    Some(template)
                }
                _ => None,
            })
            .collect(),
        resolved: Vec::new(),
        skipped_groups: Vec::new(),
        skipped_groups_omitted: 0,
    };
    if let Some(attribute) = group.attribute("default_cell_leakage_power") {
        reader.default_leakage_w =
            scaled_number(attribute, leakage_scale(&units, attribute.line)?)?;
    }
    let nom_voltage_v = group
        .attribute("nom_voltage")
        .map(|attribute| scaled_number(attribute, units.voltage_v))
        .transpose()?;
    let mut cells = Vec::new();
    let mut cell_names = HashSet::new();
    for statement in &group.body {
        if let Statement::Group(sub) = statement {
            match sub.name.as_str() {
                "cell" => {
                    let name = unique_group_name(sub, &mut cell_names)?;
                    cells.push(read_cell(sub, name, &mut reader)?);
                }
                "lu_table_template" | "power_lut_template" => {}
                _ => reader.skip(&sub.name),
            }
        }
    }
    Ok(Library {
        name: group_name(group)?.to_owned(),
        units,
        nom_voltage_v,
        default_cell_leakage_power_w: reader.default_leakage_w,
        templates: reader.resolved,
        cells,
        skipped_groups: reader.skipped_groups,
        skipped_groups_omitted: reader.skipped_groups_omitted,
    })
}

fn read_units(group: &Group) -> Result<Units, Error> {
    let mut units = Units::default();
    if let Some(attribute) = group.attribute("time_unit") {
        units.time_s = unit(attribute, "s")?;
    }
    if let Some(attribute) = group.attribute("voltage_unit") {
        units.voltage_v = unit(attribute, "V")?;
    }
    units.capacitance_f = group
        .attribute("capacitive_load_unit")
        .map(capacitance_unit)
        .transpose()?;
    units.leakage_power_w = group
        .attribute("leakage_power_unit")
        .map(|attribute| unit(attribute, "W"))
        .transpose()?;
    Ok(units)
}

fn read_cell(group: &Group, name: &str, reader: &mut Reader) -> Result<Cell, Error> {
    let mut cell = Cell {
        name: name.to_owned(),
        leakage_power_w: reader.default_leakage_w,
        state_leakage: Vec::new(),
        pins: Vec::new(),
        pg_pins: Vec::new(),
        internal_power: Vec::new(),
        sequential: false,
        sequential_model: None,
    };
    let mut pin_names = HashSet::new();
    for statement in &group.body {
        match statement {
            Statement::Attribute(attribute) if attribute.name == "cell_leakage_power" => {
                let watts = single_number(attribute)?;
                if watts >= 0.0 {
                    cell.leakage_power_w = scale_value(
                        watts,
                        leakage_scale(&reader.units, attribute.line)?,
                        attribute.line,
                    )?;
                }
            }
            Statement::Group(sub) => match sub.name.as_str() {
                "leakage_power" => cell
                    .state_leakage
                    .push(read_leakage_power(sub, &reader.units)?),
                "internal_power" => cell
                    .internal_power
                    .push(read_internal_power(sub, None, reader)?),
                "pin" => {
                    let name = unique_group_name(sub, &mut pin_names)?;
                    read_pin(sub, name, &mut cell, reader)?;
                }
                "pg_pin" => {
                    // One namespace with `pin`: a connection names either.
                    let name = unique_group_name(sub, &mut pin_names)?;
                    cell.pg_pins.push(read_pg_pin(sub, name, reader)?);
                }
                "ff" | "latch" | "ff_bank" | "latch_bank" | "statetable" => {
                    cell.sequential_model = if cell.sequential {
                        None
                    } else {
                        read_storage(sub)
                    };
                    cell.sequential = true;
                    if cell.sequential_model.is_none() {
                        reader.skip(&sub.name);
                    }
                }
                name => reader.skip(name),
            },
            Statement::Attribute(_) => {}
        }
    }
    Ok(cell)
}

// Keep an unusable or ambiguous model out of propagation without rejecting
// the rest of the cell's power data.
fn read_storage(group: &Group) -> Option<Sequential> {
    let [first, comma, second] = group.args.as_slice() else {
        return None;
    };
    if comma.token != Token::Comma {
        return None;
    }
    let first = string_value(first, "a state name").ok()?;
    let second = string_value(second, "a state name").ok()?;
    if first.is_empty() || second.is_empty() || first == second {
        return None;
    }
    let attr = |name: &str| {
        let mut matches = group.body.iter().filter_map(|s| match s {
            Statement::Attribute(a) if a.name == name => Some(a),
            _ => None,
        });
        let first = matches.next()?;
        Some(
            string_attribute(first, "a sequential attribute")
                .ok()
                .filter(|_| matches.next().is_none())
                .unwrap_or_default()
                .to_owned(),
        )
    };
    let storage = match group.name.as_str() {
        "ff" if attr("clocked_on_also").is_none() => Storage::FlipFlop {
            clocked_on: attr("clocked_on")?,
            next_state: attr("next_state")?,
        },
        "latch" if attr("enable_also").is_none() => Storage::Latch {
            enable: attr("enable")?,
            data_in: attr("data_in")?,
        },
        _ => return None,
    };
    Some(Sequential {
        variables: [first.to_owned(), second.to_owned()],
        storage,
        clear: attr("clear"),
        preset: attr("preset"),
        clear_preset: [attr("clear_preset_var1"), attr("clear_preset_var2")],
    })
}

fn read_pin(group: &Group, name: &str, cell: &mut Cell, reader: &mut Reader) -> Result<(), Error> {
    let mut pin = Pin {
        name: name.to_owned(),
        direction: None,
        capacitance_f: None,
        rise_capacitance_f: None,
        fall_capacitance_f: None,
        function: None,
        three_state: false,
        state_function: false,
    };
    let mut directions = 0;
    for statement in &group.body {
        match statement {
            Statement::Attribute(attribute) if attribute.name == "direction" => {
                // Lenient, as for `function`: power analysis does not need it.
                directions += 1;
                pin.direction = match string_attribute(attribute, "a pin direction") {
                    Ok("input") if directions == 1 => Some(Direction::Input),
                    Ok("output") if directions == 1 => Some(Direction::Output),
                    Ok("inout") if directions == 1 => Some(Direction::Inout),
                    Ok("internal") if directions == 1 => Some(Direction::Internal),
                    _ => None,
                };
            }
            Statement::Attribute(attribute) if attribute.name == "capacitance" => {
                pin.capacitance_f = Some(scaled_number(
                    attribute,
                    reader.capacitance_scale(attribute.line)?,
                )?);
            }
            Statement::Attribute(attribute) if attribute.name == "rise_capacitance" => {
                pin.rise_capacitance_f = Some(reader.edge_capacitance(attribute)?);
            }
            Statement::Attribute(attribute) if attribute.name == "fall_capacitance" => {
                pin.fall_capacitance_f = Some(reader.edge_capacitance(attribute)?);
            }
            Statement::Attribute(attribute) if attribute.name == "function" => {
                // Lenient: an unusable declaration must not reject a library
                // whose power data is sound.
                let text = string_attribute(attribute, "a Boolean expression")
                    .ok()
                    .filter(|_| pin.function.is_none());
                pin.function = Some(text.unwrap_or_default().to_owned());
            }
            Statement::Attribute(attribute) if attribute.name == "state_function" => {
                pin.state_function = true;
            }
            Statement::Attribute(attribute) if attribute.name == "three_state" => {
                pin.three_state = true;
            }
            Statement::Group(sub) => match sub.name.as_str() {
                "internal_power" => {
                    cell.internal_power
                        .push(read_internal_power(sub, Some(name), reader)?)
                }
                _ => reader.skip(&sub.name),
            },
            Statement::Attribute(_) => {}
        }
    }
    cell.pins.push(pin);
    Ok(())
}

fn read_pg_pin(group: &Group, name: &str, reader: &mut Reader) -> Result<PgPin, Error> {
    let invalid = |line, expected| Error::UnexpectedToken { line, expected };
    if name.is_empty() {
        return Err(invalid(group.line, "a pin name"));
    }
    let mut pg_type = None;
    let mut voltage_name = None;
    let mut std_cell_main_rail = None;
    for statement in &group.body {
        match statement {
            Statement::Attribute(attribute) => match attribute.name.as_str() {
                "pg_type" => {
                    let expected = "a supported pg_type";
                    let text = string_attribute(attribute, expected)?;
                    pg_type = Some(
                        PgType::from_name(text).ok_or_else(|| invalid(attribute.line, expected))?,
                    );
                }
                "voltage_name" => {
                    let expected = "a voltage name";
                    let text = string_attribute(attribute, expected)?;
                    if text.is_empty() {
                        return Err(invalid(attribute.line, expected));
                    }
                    voltage_name = Some(text.to_owned());
                }
                "std_cell_main_rail" => {
                    let expected = "`true` or `false`";
                    std_cell_main_rail = Some(match string_attribute(attribute, expected)? {
                        "true" => true,
                        "false" => false,
                        _ => return Err(invalid(attribute.line, expected)),
                    });
                }
                _ => {}
            },
            Statement::Group(sub) => reader.skip(&sub.name),
        }
    }
    Ok(PgPin {
        name: name.to_owned(),
        pg_type: pg_type.ok_or(Error::MissingAttribute {
            line: group.line,
            attribute: "pg_type",
        })?,
        voltage_name,
        std_cell_main_rail,
    })
}

fn read_leakage_power(group: &Group, units: &Units) -> Result<StateLeakage, Error> {
    let mut when = None;
    let mut related_pg_pin = None;
    let mut watts = None;
    for statement in &group.body {
        match statement {
            Statement::Attribute(attribute) => match attribute.name.as_str() {
                "when" => {
                    when = Some(string_attribute(attribute, "a Boolean expression")?.to_owned())
                }
                "related_pg_pin" => {
                    related_pg_pin = Some(string_attribute(attribute, "a pin name")?.to_owned())
                }
                "value" => {
                    watts = Some(scaled_number(
                        attribute,
                        leakage_scale(units, attribute.line)?,
                    )?)
                }
                other => {
                    return Err(Error::UnsupportedAttribute {
                        line: attribute.line,
                        attribute: other.to_owned(),
                    })
                }
            },
            Statement::Group(sub) => {
                return Err(Error::UnsupportedGroup {
                    line: sub.line,
                    group: sub.name.clone(),
                })
            }
        }
    }
    Ok(StateLeakage {
        when,
        related_pg_pin,
        power_w: watts.ok_or(Error::MissingAttribute {
            line: group.line,
            attribute: "value",
        })?,
    })
}

fn read_internal_power(
    group: &Group,
    pin: Option<&str>,
    reader: &mut Reader,
) -> Result<InternalPower, Error> {
    let mut related_pins = Vec::new();
    let mut when = None;
    let mut related_pg_pin = None;
    let mut rise_power = None;
    let mut fall_power = None;
    for statement in &group.body {
        match statement {
            Statement::Attribute(attribute) => match attribute.name.as_str() {
                "related_pin" => {
                    related_pins = string_attribute(attribute, "a pin name list")?
                        .split_whitespace()
                        .map(str::to_owned)
                        .collect()
                }
                "when" => {
                    when = Some(string_attribute(attribute, "a Boolean expression")?.to_owned())
                }
                "related_pg_pin" => {
                    related_pg_pin = Some(string_attribute(attribute, "a pin name")?.to_owned())
                }
                other => {
                    return Err(Error::UnsupportedAttribute {
                        line: attribute.line,
                        attribute: other.to_owned(),
                    })
                }
            },
            Statement::Group(sub) => {
                let table = match sub.name.as_str() {
                    "rise_power" => &mut rise_power,
                    "fall_power" => &mut fall_power,
                    other => {
                        return Err(Error::UnsupportedGroup {
                            line: sub.line,
                            group: other.to_owned(),
                        })
                    }
                };
                if table.is_some() {
                    return Err(Error::DuplicatePowerTable {
                        line: sub.line,
                        group: sub.name.clone(),
                    });
                }
                *table = Some(reader.read_power_table(sub)?);
            }
        }
    }
    Ok(InternalPower {
        pin: pin.map(str::to_owned),
        related_pins,
        when,
        related_pg_pin,
        rise_power: rise_power.ok_or(Error::MissingAttribute {
            line: group.line,
            attribute: "rise_power",
        })?,
        fall_power: fall_power.ok_or(Error::MissingAttribute {
            line: group.line,
            attribute: "fall_power",
        })?,
    })
}

impl Reader<'_> {
    fn read_power_table(&mut self, group: &Group) -> Result<PowerTable, Error> {
        let (template, template_line) = match group.args.as_slice() {
            [] => return Err(Error::MissingTemplateName { line: group.line }),
            [value] => (
                string_value(value, "a template name")?.to_owned(),
                value.line,
            ),
            _ => {
                return Err(Error::UnexpectedToken {
                    line: group.line,
                    expected: "one template name",
                })
            }
        };
        let mut index: [Option<(usize, Vec<f64>)>; 2] = [None, None];
        let mut values = None;
        for statement in &group.body {
            match statement {
                Statement::Attribute(attribute) => match attribute.name.as_str() {
                    "index_1" => index[0] = Some((attribute.line, number_list(attribute)?)),
                    "index_2" => index[1] = Some((attribute.line, number_list(attribute)?)),
                    "index_3" => {
                        return Err(Error::UnsupportedTableDimension {
                            line: attribute.line,
                            dimensions: 3,
                        })
                    }
                    "values" => {
                        let rows = attribute
                            .list_items()
                            .map(|item| {
                                let source = item?;
                                Ok((source.line, numbers_in_value(source)?))
                            })
                            .collect::<Result<Vec<_>, _>>()?;
                        values = Some((attribute, rows));
                    }
                    other => {
                        return Err(Error::UnsupportedAttribute {
                            line: attribute.line,
                            attribute: other.to_owned(),
                        })
                    }
                },
                Statement::Group(sub) => {
                    return Err(Error::UnsupportedGroup {
                        line: sub.line,
                        group: sub.name.clone(),
                    })
                }
            }
        }
        let (values, rows) = values.ok_or(Error::MissingAttribute {
            line: group.line,
            attribute: "values",
        })?;
        let joules = self.units.internal_energy_j().ok_or(Error::MissingUnit {
            line: group.line,
            unit: "capacitive_load_unit",
        })?;
        let template_axes = if template == "scalar" {
            Vec::new()
        } else {
            self.resolve_template(&template, template_line)?.axes
        };
        let mut axes = Vec::with_capacity(template_axes.len());
        for (position, template_axis) in template_axes.into_iter().enumerate() {
            let breakpoints = match index[position].take() {
                Some((line, raw)) => self.scale_axis(template_axis.variable, raw, line)?,
                None => template_axis.breakpoints,
            };
            axes.push(Axis {
                variable: template_axis.variable,
                breakpoints,
            });
        }
        for (position, extra) in index.into_iter().enumerate() {
            if let Some((line, _)) = extra {
                return Err(Error::UnsupportedAttribute {
                    line,
                    attribute: format!("index_{}", position + 1),
                });
            }
        }

        let nrows = axes.first().map_or(1, |axis| axis.breakpoints.len());
        let ncols = axes.get(1).map_or(1, |axis| axis.breakpoints.len());
        let expected = nrows.checked_mul(ncols).ok_or(Error::UnexpectedToken {
            line: values.line,
            expected: "table dimensions that fit in usize",
        })?;
        check_shape(
            rows.iter().map(|(_, row)| row.len()).sum(),
            expected,
            values.line,
        )?;
        if axes.len() == 2 {
            if rows.len() != nrows {
                return Err(Error::TableRowShapeMismatch {
                    line: values.line,
                    expected_rows: nrows,
                    expected_cols: ncols,
                });
            }
            for (line, row) in &rows {
                if row.len() != ncols {
                    return Err(Error::TableRowShapeMismatch {
                        line: *line,
                        expected_rows: nrows,
                        expected_cols: ncols,
                    });
                }
            }
        }
        let mut scaled = Vec::with_capacity(expected);
        for (line, row) in rows {
            for value in row {
                scaled.push(scale_value(value, joules, line)?);
            }
        }
        Ok(PowerTable {
            ncols,
            template,
            axes,
            values: scaled,
        })
    }

    fn resolve_template(&mut self, name: &str, line: usize) -> Result<TableTemplate, Error> {
        if let Some(found) = self.resolved.iter().find(|t| t.name == name) {
            return Ok(found.clone());
        }
        let mut matching = self
            .templates
            .iter()
            .copied()
            .filter(|group| group_name(group).is_ok_and(|found| found == name));
        let group = matching.next().ok_or_else(|| Error::UnknownTemplate {
            line,
            name: name.to_owned(),
        })?;
        if let Some(duplicate) = matching.next() {
            return Err(Error::DuplicateGroupName {
                line: duplicate.line,
                group: duplicate.name.clone(),
                name: name.to_owned(),
            });
        }
        let template = self.read_template(group)?;
        self.resolved.push(template.clone());
        Ok(template)
    }

    fn read_template(&self, group: &Group) -> Result<TableTemplate, Error> {
        parse::check_declarations(Some(&group.name), &group.body)?;
        for statement in &group.body {
            let Statement::Attribute(attribute) = statement else {
                continue;
            };
            let Some(suffix) = attribute
                .name
                .strip_prefix("variable_")
                .or_else(|| attribute.name.strip_prefix("index_"))
            else {
                continue;
            };
            match suffix.parse::<usize>() {
                Ok(dimensions) if dimensions > 2 => {
                    return Err(Error::UnsupportedTableDimension {
                        line: attribute.line,
                        dimensions,
                    });
                }
                _ if matches!(suffix, "1" | "2") => {}
                _ => {
                    return Err(Error::UnsupportedAttribute {
                        line: attribute.line,
                        attribute: attribute.name.clone(),
                    });
                }
            }
        }
        let mut axes = Vec::new();
        for position in 1..=2 {
            let variable_attribute = group.attribute(&format!("variable_{position}"));
            let variable = variable_attribute.map(axis_variable).transpose()?;
            if let (Some(first), Some(second), Some(attribute)) = (
                axes.first().map(|axis: &Axis| axis.variable),
                variable,
                variable_attribute,
            ) {
                if first.quantity() == second.quantity() {
                    return Err(Error::RepeatedAxisQuantity {
                        line: attribute.line,
                        first: first.name().to_owned(),
                        second: second.name().to_owned(),
                    });
                }
            }
            let index = group.attribute(&format!("index_{position}"));
            match (variable, index) {
                (None, None) if position == 2 => break,
                (Some(variable), Some(index)) => axes.push(Axis {
                    variable,
                    breakpoints: self.scale_axis(variable, number_list(index)?, index.line)?,
                }),
                (None, _) => {
                    return Err(Error::MissingAttribute {
                        line: group.line,
                        attribute: if position == 1 {
                            "variable_1"
                        } else {
                            "variable_2"
                        },
                    })
                }
                (Some(_), None) => {
                    return Err(Error::MissingAttribute {
                        line: group.line,
                        attribute: if position == 1 { "index_1" } else { "index_2" },
                    })
                }
            }
        }
        Ok(TableTemplate {
            name: group_name(group)?.to_owned(),
            axes,
        })
    }

    fn scale_axis(
        &self,
        variable: Variable,
        raw: Vec<f64>,
        line: usize,
    ) -> Result<Vec<f64>, Error> {
        let invalid_axis = || Error::InvalidAxis {
            line,
            variable: variable.name().to_owned(),
        };
        if raw.is_empty() || raw.iter().any(|value| *value < 0.0) {
            return Err(invalid_axis());
        }
        let scale = match variable.quantity() {
            Quantity::Time => self.units.time_s,
            Quantity::Capacitance => self.capacitance_scale(line)?,
        };
        let scaled = raw
            .into_iter()
            .map(|value| scale_value(value, scale, line))
            .collect::<Result<Vec<_>, _>>()?;
        if scaled.windows(2).any(|w| w[0] >= w[1]) {
            return Err(invalid_axis());
        }
        Ok(scaled)
    }

    fn capacitance_scale(&self, line: usize) -> Result<f64, Error> {
        self.units.capacitance_f.ok_or(Error::MissingUnit {
            line,
            unit: "capacitive_load_unit",
        })
    }

    fn edge_capacitance(&self, attribute: &Attribute) -> Result<f64, Error> {
        let scale = self.capacitance_scale(attribute.line)?;
        let token = single(attribute, "a number")?;
        let text = string_value(token, "a number")?;
        let value = number(text, token.line)?;
        // Even when a negative literal rounds to -0.0, its significand
        // distinguishes it from a genuine signed zero.
        let mut significand = text.bytes().take_while(|&b| !matches!(b, b'e' | b'E'));
        if value.is_sign_negative() && significand.any(|b| matches!(b, b'1'..=b'9')) {
            return Err(Error::UnexpectedToken {
                line: attribute.line,
                expected: "a non-negative pin capacitance",
            });
        }
        scale_value(value, scale, attribute.line)
    }

    fn skip(&mut self, name: &str) {
        if self.skipped_groups.iter().any(|known| known == name) {
            return;
        }
        if self.skipped_groups.len() < MAX_SKIPPED_GROUPS {
            self.skipped_groups.push(name.to_owned());
        } else {
            self.skipped_groups_omitted += 1;
        }
    }
}

fn check_shape(found: usize, expected: usize, line: usize) -> Result<(), Error> {
    if found == expected {
        Ok(())
    } else {
        Err(Error::TableShapeMismatch {
            line,
            expected,
            found,
        })
    }
}

impl Group {
    fn attribute(&self, name: &str) -> Option<&Attribute> {
        self.body.iter().find_map(|statement| match statement {
            Statement::Attribute(attribute) if attribute.name == name => Some(attribute),
            _ => None,
        })
    }
}

fn group_name(group: &Group) -> Result<&str, Error> {
    match group.args.as_slice() {
        [value] => string_value(value, "a group name"),
        _ => Err(Error::UnexpectedToken {
            line: group.line,
            expected: "a group name",
        }),
    }
}

fn unique_group_name<'a>(group: &'a Group, seen: &mut HashSet<&'a str>) -> Result<&'a str, Error> {
    let name = group_name(group)?;
    if !seen.insert(name) {
        return Err(Error::DuplicateGroupName {
            line: group.line,
            group: group.name.clone(),
            name: name.to_owned(),
        });
    }
    Ok(name)
}

fn leakage_scale(units: &Units, line: usize) -> Result<f64, Error> {
    units.leakage_power_w.ok_or(Error::MissingUnit {
        line,
        unit: "leakage_power_unit",
    })
}

fn unit(attribute: &Attribute, symbol: &str) -> Result<f64, Error> {
    let text = string_attribute(attribute, "a unit")?.trim();
    let end = text
        .find(|c: char| !c.is_ascii_digit() && c != '.')
        .unwrap_or(text.len());
    let (multiplier, suffix) = text.split_at(end);
    let multiplier = if multiplier.is_empty() {
        "1"
    } else {
        multiplier
    };
    unit_scale(multiplier, suffix, symbol).ok_or_else(|| Error::UnknownUnit {
        line: attribute.line,
        text: text.to_owned(),
    })
}

fn capacitance_unit(attribute: &Attribute) -> Result<f64, Error> {
    let [multiplier, Value {
        token: Token::Comma,
        ..
    }, suffix] = attribute.values.as_slice()
    else {
        return Err(Error::UnexpectedToken {
            line: attribute.line,
            expected: "a capacitance multiplier and unit separated by a comma",
        });
    };
    let multiplier = string_value(multiplier, "a capacitance multiplier")?.trim();
    let suffix = string_value(suffix, "a capacitance unit")?.trim();
    unit_scale(multiplier, suffix, "F").ok_or_else(|| Error::UnknownUnit {
        line: attribute.line,
        text: format!("{multiplier}{suffix}"),
    })
}

fn si_prefix(prefix: char) -> Option<f64> {
    match prefix {
        'a' => Some(1e-18),
        'f' => Some(1e-15),
        'p' => Some(1e-12),
        'n' => Some(1e-9),
        'u' | 'µ' | 'μ' => Some(1e-6),
        'm' => Some(1e-3),
        'k' => Some(1e3),
        'M' => Some(1e6),
        'G' => Some(1e9),
        'T' => Some(1e12),
        _ => None,
    }
}

fn unit_scale(multiplier: &str, suffix: &str, symbol: &str) -> Option<f64> {
    let multiplier = multiplier.parse::<f64>().ok()?;
    let prefix = if suffix.eq_ignore_ascii_case(symbol) {
        1.0
    } else {
        let first = suffix.chars().next()?;
        if !suffix[first.len_utf8()..].eq_ignore_ascii_case(symbol) {
            return None;
        }
        si_prefix(first)?
    };
    let scale = multiplier * prefix;
    (scale.is_finite() && scale > 0.0).then_some(scale)
}

fn axis_variable(attribute: &Attribute) -> Result<Variable, Error> {
    let name = string_attribute(attribute, "an axis variable name")?;
    Variable::from_name(name).ok_or_else(|| Error::UnknownAxisVariable {
        line: attribute.line,
        variable: name.to_owned(),
    })
}

fn number_list(attribute: &Attribute) -> Result<Vec<f64>, Error> {
    let mut numbers = Vec::new();
    for value in attribute.list_items() {
        numbers.extend(numbers_in_value(value?)?);
    }
    Ok(numbers)
}

fn numbers_in_value(value: &Value) -> Result<Vec<f64>, Error> {
    match &value.token {
        Token::Str(text) => text
            .split(',')
            .map(|piece| number(piece, value.line))
            .collect(),
        Token::Word(word) => Ok(vec![number(word, value.line)?]),
        _ => Err(Error::UnexpectedToken {
            line: value.line,
            expected: "a number or a quoted number list",
        }),
    }
}

fn number(text: &str, line: usize) -> Result<f64, Error> {
    let text = text.trim();
    let value: f64 = text.parse().map_err(|_| Error::InvalidNumber {
        line,
        text: text.to_owned(),
    })?;
    if value.is_finite() {
        Ok(value)
    } else {
        Err(Error::NonFiniteValue {
            line,
            text: text.to_owned(),
        })
    }
}

fn single<'a>(attribute: &'a Attribute, expected: &'static str) -> Result<&'a Value, Error> {
    match attribute.values.as_slice() {
        [value] => Ok(value),
        _ => Err(Error::UnexpectedToken {
            line: attribute.line,
            expected,
        }),
    }
}

fn string_value<'a>(value: &'a Value, expected: &'static str) -> Result<&'a str, Error> {
    match &value.token {
        Token::Word(text) | Token::Str(text) => Ok(text),
        _ => Err(Error::UnexpectedToken {
            line: value.line,
            expected,
        }),
    }
}

fn string_attribute<'a>(
    attribute: &'a Attribute,
    expected: &'static str,
) -> Result<&'a str, Error> {
    string_value(single(attribute, expected)?, expected)
}

fn single_number(attribute: &Attribute) -> Result<f64, Error> {
    let value = single(attribute, "a number")?;
    number(string_value(value, "a number")?, value.line)
}

fn scale_value(value: f64, scale: f64, line: usize) -> Result<f64, Error> {
    let scaled = value * scale;
    if scaled.is_finite() {
        Ok(scaled)
    } else {
        Err(Error::NonFiniteValue {
            line,
            text: format!("{value:e} x {scale:e}"),
        })
    }
}

fn scaled_number(attribute: &Attribute, scale: f64) -> Result<f64, Error> {
    scale_value(single_number(attribute)?, scale, attribute.line)
}
