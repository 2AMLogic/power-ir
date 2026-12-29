//! Differential check of gate-level power against `report_power` of OpenROAD.
//!
//! OpenROAD carries the `report_power` command of OpenSTA, a copyleft program
//! that this repository runs only as an external black box
//! ([`CONTRIBUTING.md`](../../CONTRIBUTING.md)). No source, script or test
//! file of it is read or copied: this test writes its own Liberty library,
//! LEF, Verilog netlist and Tcl script, runs one `openroad` process on them
//! and compares the JSON it prints with [`power_ir::power::analyze`].
//!
//! # The design
//!
//! [`NETS`], [`INSTANCES`] and [`CELLS`] hold one small design: three
//! inverters, a NAND2 and a load cell. Every net carries its wire
//! capacitance, slew and activity in library units (picoseconds,
//! femtofarads, toggles per clock cycle). [`LIBERTY`] is the library both
//! tools read: `inv` has a state-dependent leakage group, an input-pin arc
//! and a 2-D `(slew, load)` table; `nand2` has two arcs into its output,
//! each with its own 2-D table, and two leakage groups; `inv1d` has a 1-D
//! table over load and one over slew; `sink` only loads its net.
//!
//! [`netlist`] builds the `power::Netlist`, and [`lef`], [`verilog`] and
//! [`tcl`] the files of the external program, from those tables alone.
//!
//! # How each value reaches the external program
//!
//! Observed on OpenROAD `26Q3-1510-g6cb3f2b704`; a build that behaves
//! differently fails the live test rather than skipping it.
//!
//! - **Activity.** `set_power_activity -activity a -duty p` takes `a`, the
//!   toggles per cycle of [`NETS`], and `p`, its static probability. It is
//!   set on the port of a primary input, on every instance input pin and on
//!   the driving pin of every driven net. The program splits `a` evenly into
//!   rising and falling transitions per cycle. No `-global` activity is set:
//!   a global value masks the per-pin ones.
//! - **Load.** The pin capacitances of [`LIBERTY`] plus `set_load` with the
//!   wire capacitance of the net. No output pin declares a capacitance,
//!   because the program counts the driving pin's capacitance in the load
//!   and `power` does not.
//! - **Slew.** `set_input_transition` on an input port, and the constant
//!   `rise_transition` and `fall_transition` tables of the driver for an
//!   internal net. `internal_slews_match_their_drivers` pins the latter to
//!   `Cell::output_slew_ps`. The program looks `rise_power` up with the
//!   falling transition of the input and `fall_power` with its rising one;
//!   `power` has one slew per net, so both are made equal here.
//! - **Supply.** `voltage_map (VDD, ...)` and the operating conditions; both
//!   tools multiply the switching energy by the square of the supply.
//! - **Energy unit.** `capacitive_load_unit (1, fF)` with `voltage_unit
//!   "1V"`: one table unit is `1 fF x (1 V)^2 = 1 fJ`.
//!
//! # Where the two agree
//!
//! - Leakage with and without `when` groups, for conditions that do not
//!   overlap: the first group in document order whose condition holds, and
//!   `cell_leakage_power` for the remaining probability.
//! - Internal energy of an input-pin arc at the pin's own rate, 1-D and 2-D
//!   tables linearly interpolated between breakpoints, and output arcs
//!   weighted by the split below.
//! - The output transitions of a cell with several arcs into one pin are
//!   shared in proportion to the toggle rates of the related pins, as
//!   `power` documents.
//! - Switching power `0.5 * C * V^2 * f` of each driven net, charged to its
//!   driver.
//!
//! Conditional `internal_power` arcs, `related_pg_pin`, arcs with several
//! related pins and nets without a driver are outside this comparison.
//!
//! # The SPEF variant
//!
//! [`Load::ReadSpef`] runs the same design with the loads read from a SPEF
//! instead of `set_load`: [`spef`] writes one `*D_NET` block per net of
//! [`NETS`] whose total is the wire capacitance of the net, through a name
//! map that lists every instance and net. The internal nets hold a resistor
//! from their driver to an internal node and on to each receiver, and
//! capacitors to ground at the node. A capacitor of `0.25` fF couples the
//! internal nodes of `n1` and `n2`; the SPEF lists it in the block of each
//! of the two nets at its full value, as the format does, and each block's
//! ground capacitors make up the rest of its total.
//!
//! `read_spef -coupling_reduction_factor 1.0` loads every driven net with
//! the sum of the records of its block, the coupling capacitor included at
//! full value in both of its nets, so the wire loads are those of
//! [`Load::SetLoad`] and the two captures agree. Under a factor of `0.0`
//! the program drops the coupling capacitor from both nets; `power` counts
//! it in each net whose driver charges it, so the comparison fixes the
//! factor at `1.0`. The program ignores a declared total that differs from
//! the records of its block, as `spef` does, and takes the declared total
//! of a block without records.
//!
//! `power` reads the same SPEF with `spef::parse` and sets the wire
//! capacitances with `spef::annotate` on a netlist that holds a sentinel
//! in every net, so a net the annotation misses fails the comparison.
//!
//! # The capture
//!
//! `fixtures/report_power_openroad.txt` and
//! `fixtures/report_power_openroad_spef.txt` are the outputs of one run
//! each, with the program version, the command and every input file. The
//! capture tests always run. `live_openroad_agrees_with_the_capture_and_power_ir`
//! and `live_openroad_agrees_with_the_spef_capture_and_power_ir` run the
//! program when it is on `PATH` and skip when it is not; with the program
//! present, a nonzero exit or an output that does not parse is a failure.
//! `record_capture` and `record_spef_capture` write fresh captures, for a
//! new program version.

use std::collections::BTreeMap;
use std::ffi::OsString;
use std::fs;
use std::io::ErrorKind;
use std::path::{Path, PathBuf};
use std::process::{Command, Output};

use power_ir::liberty::{Boundary, Library};
use power_ir::power::{
    analyze, Activity, Connection, Instance, Net, Netlist, PinRole, Power, Report,
};
use power_ir::spef::{annotate, parse, Spef};
use serde::Deserialize;

/// The second design: only its primary inputs carry activity.
#[path = "power_openroad/propagation.rs"]
mod propagation;

/// Seconds per picosecond.
const PS: f64 = 1e-12;
/// Farads per femtofarad.
const FF: f64 = 1e-15;
/// Clock period of the design in picoseconds.
const PERIOD_PS: f64 = 10_000.0;
/// Clock period of the design in seconds.
const PERIOD_S: f64 = PERIOD_PS * PS;
/// Supply voltage of the design in volts.
const SUPPLY_V: f64 = 0.9;

/// Largest accepted relative difference between a value of `power` and one
/// of the external program. The program evaluates and sums in single
/// precision, whatever `-digits` asks for, so its printed values carry a
/// round-off near `2^-24 = 6e-8` per operation; in the capture the largest
/// difference from the double-precision values of `power` is `8.2e-8`
/// relative.
const REL_TOL: f64 = 1e-6;

const CAPTURE: &str = include_str!("fixtures/report_power_openroad.txt");
const SPEF_CAPTURE: &str = include_str!("fixtures/report_power_openroad_spef.txt");

/// How the external program learns the wire capacitance of each net.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Load {
    /// `set_load` on each driven net, in femtofarads of [`NETS`].
    SetLoad,
    /// `read_spef` of the file [`spef`] writes, with every coupling
    /// capacitor at full value.
    ReadSpef,
}

/// The SPEF file of [`Load::ReadSpef`].
const SPEF_FILE: &str = "power.spef";
/// The `read_spef` command of [`Load::ReadSpef`].
const READ_SPEF: &str = "read_spef -coupling_reduction_factor 1.0 power.spef";

/// The capacitors between two nets of the SPEF: the two nets and the
/// capacitance in femtofarads, listed in the block of each of them.
const COUPLING_FF: &[(&str, &str, f64)] = &[("n1", "n2", 0.25), ("n2", "n1", 0.25)];

/// Resistance in ohms of every resistor of the SPEF: one from the driver
/// to the internal node of the net and one from it to each receiver.
const RESISTANCE_OHM: f64 = 10.0;

/// The wire capacitance in femtofarads the netlist of [`Load::ReadSpef`]
/// holds before the annotation, in every net: a value no net of [`NETS`]
/// has, so a net the annotation misses fails the comparison.
const SENTINEL_F: f64 = 99.0;

/// The external program, as resolved on `PATH`.
const PROGRAM: &str = "openroad";
/// Arguments of the one run the capture records.
const ARGS: &[&str] = &["-no_init", "-exit", "power.tcl"];
/// The two reports of [`tcl`], as written by the program.
const SUMMARY_JSON: &str = "power_summary.json";
const INSTANCES_JSON: &str = "power_instances.json";
const SUMMARY_COMMAND: &str = "report_power -digits 9 -format json";
const INSTANCES_COMMAND: &str = "report_power -digits 9 -format json -instances {u1 u2 u3 u4 u5}";

/// The instance of [`INSTANCES`] with arcs into one output pin.
const MULTI_ARC_INSTANCE: &str = "u2";

/// A pin of a cell of the design.
struct Pin {
    name: &'static str,
    /// Whether the pin loads its net instead of driving it.
    input: bool,
}

/// A cell of [`LIBERTY`], with the geometry the [`lef`] gives it.
struct Cell {
    name: &'static str,
    pins: &'static [Pin],
    /// Slew in picoseconds of the net the output drives, which the constant
    /// `rise_transition` and `fall_transition` tables of the cell hand to
    /// the external program; `None` for a cell without an output.
    output_slew_ps: Option<f64>,
}

const CELLS: &[Cell] = &[
    Cell {
        name: "inv",
        pins: &[
            Pin {
                name: "A",
                input: true,
            },
            Pin {
                name: "Z",
                input: false,
            },
        ],
        output_slew_ps: Some(30.0),
    },
    Cell {
        name: "nand2",
        pins: &[
            Pin {
                name: "A",
                input: true,
            },
            Pin {
                name: "B",
                input: true,
            },
            Pin {
                name: "Z",
                input: false,
            },
        ],
        output_slew_ps: Some(15.0),
    },
    Cell {
        name: "inv1d",
        pins: &[
            Pin {
                name: "A",
                input: true,
            },
            Pin {
                name: "Z",
                input: false,
            },
        ],
        output_slew_ps: Some(22.0),
    },
    Cell {
        name: "sink",
        pins: &[Pin {
            name: "I",
            input: true,
        }],
        output_slew_ps: None,
    },
];

/// The library of the design, shared by `power` and the external program.
/// The former reads the power groups and the pin capacitances; the `pg_pin`,
/// `operating_conditions` and `timing` groups exist for the program.
const LIBERTY: &str = r#"library (oracle_cells) {
  technology (cmos) ;
  delay_model : table_lookup ;
  time_unit : "1ps" ;
  voltage_unit : "1V" ;
  current_unit : "1mA" ;
  leakage_power_unit : "1nW" ;
  capacitive_load_unit (1, fF) ;
  pulling_resistance_unit : "1kohm" ;
  nom_process : 1.0 ;
  nom_voltage : 0.9 ;
  nom_temperature : 25.0 ;
  default_operating_conditions : typical ;
  operating_conditions (typical) {
    process : 1.0 ;
    voltage : 0.9 ;
    temperature : 25.0 ;
  }
  voltage_map (VDD, 0.9) ;
  voltage_map (VSS, 0.0) ;

  power_lut_template (sl) {
    variable_1 : input_transition_time ;
    variable_2 : total_output_net_capacitance ;
    index_1 ("10, 20, 40") ;
    index_2 ("2, 6, 14") ;
  }
  power_lut_template (slew_1d) {
    variable_1 : input_transition_time ;
    index_1 ("10, 20, 40") ;
  }
  power_lut_template (load_1d) {
    variable_1 : total_output_net_capacitance ;
    index_1 ("2, 6, 14") ;
  }

  cell (inv) {
    area : 1.0 ;
    cell_leakage_power : 3.0 ;
    leakage_power () { when : "A" ; value : 11.0 ; }
    pg_pin (VDD) { voltage_name : VDD ; pg_type : primary_power ; }
    pg_pin (VSS) { voltage_name : VSS ; pg_type : primary_ground ; }
    pin (A) {
      direction : input ;
      capacitance : 2.0 ;
      internal_power () {
        rise_power (scalar) { values ("0.5") ; }
        fall_power (scalar) { values ("1.5") ; }
      }
    }
    pin (Z) {
      direction : output ;
      internal_power () {
        related_pin : "A" ;
        rise_power (sl) { values ("1, 2, 4", "2, 4, 8", "3, 6, 12") ; }
        fall_power (sl) { values ("2, 3, 5", "4, 7, 11", "6, 10, 16") ; }
      }
      timing () {
        related_pin : "A" ;
        timing_sense : negative_unate ;
        timing_type : combinational ;
        cell_rise (scalar) { values ("20") ; }
        cell_fall (scalar) { values ("20") ; }
        rise_transition (scalar) { values ("30") ; }
        fall_transition (scalar) { values ("30") ; }
      }
    }
  }

  cell (nand2) {
    area : 1.5 ;
    cell_leakage_power : 5.0 ;
    leakage_power () { when : "A&B" ; value : 40.0 ; }
    leakage_power () { when : "!A&!B" ; value : 1.0 ; }
    pg_pin (VDD) { voltage_name : VDD ; pg_type : primary_power ; }
    pg_pin (VSS) { voltage_name : VSS ; pg_type : primary_ground ; }
    pin (A) {
      direction : input ;
      capacitance : 3.0 ;
      internal_power () {
        rise_power (scalar) { values ("0.7") ; }
        fall_power (scalar) { values ("1.1") ; }
      }
    }
    pin (B) {
      direction : input ;
      capacitance : 4.0 ;
      internal_power () {
        rise_power (scalar) { values ("0.9") ; }
        fall_power (scalar) { values ("1.3") ; }
      }
    }
    pin (Z) {
      direction : output ;
      internal_power () {
        related_pin : "A" ;
        rise_power (sl) { values ("2, 3, 5", "4, 7, 11", "6, 10, 16") ; }
        fall_power (sl) { values ("5, 4, 2", "11, 7, 4", "16, 10, 6") ; }
      }
      internal_power () {
        related_pin : "B" ;
        rise_power (sl) { values ("1, 1, 2", "1, 2, 4", "2, 4, 8") ; }
        fall_power (sl) { values ("3, 2, 1", "5, 3, 2", "9, 5, 3") ; }
      }
      timing () {
        related_pin : "A" ;
        timing_sense : negative_unate ;
        timing_type : combinational ;
        cell_rise (scalar) { values ("20") ; }
        cell_fall (scalar) { values ("20") ; }
        rise_transition (scalar) { values ("15") ; }
        fall_transition (scalar) { values ("15") ; }
      }
      timing () {
        related_pin : "B" ;
        timing_sense : negative_unate ;
        timing_type : combinational ;
        cell_rise (scalar) { values ("20") ; }
        cell_fall (scalar) { values ("20") ; }
        rise_transition (scalar) { values ("15") ; }
        fall_transition (scalar) { values ("15") ; }
      }
    }
  }

  cell (inv1d) {
    area : 1.0 ;
    cell_leakage_power : 8.0 ;
    pg_pin (VDD) { voltage_name : VDD ; pg_type : primary_power ; }
    pg_pin (VSS) { voltage_name : VSS ; pg_type : primary_ground ; }
    pin (A) {
      direction : input ;
      capacitance : 2.5 ;
      internal_power () {
        rise_power (scalar) { values ("0.25") ; }
        fall_power (scalar) { values ("0.75") ; }
      }
    }
    pin (Z) {
      direction : output ;
      internal_power () {
        related_pin : "A" ;
        rise_power (load_1d) { values ("3, 5, 9") ; }
        fall_power (slew_1d) { values ("2, 5, 11") ; }
      }
      timing () {
        related_pin : "A" ;
        timing_sense : negative_unate ;
        timing_type : combinational ;
        cell_rise (scalar) { values ("20") ; }
        cell_fall (scalar) { values ("20") ; }
        rise_transition (scalar) { values ("22") ; }
        fall_transition (scalar) { values ("22") ; }
      }
    }
  }

  cell (sink) {
    area : 1.0 ;
    pg_pin (VDD) { voltage_name : VDD ; pg_type : primary_power ; }
    pg_pin (VSS) { voltage_name : VSS ; pg_type : primary_ground ; }
    pin (I) {
      direction : input ;
      capacitance : 6.0 ;
    }
  }
}
"#;

/// A net of the design.
struct NetDef {
    name: &'static str,
    /// Wire capacitance in femtofarads.
    wire_f: f64,
    /// Slew in picoseconds.
    slew_ps: f64,
    /// Transitions per clock cycle, rises and falls together.
    toggles_per_cycle: f64,
    /// Probability that the net is at logic 1 while it is not switching.
    static_probability: f64,
}

/// The nets of the design. The slews lie strictly between the breakpoints
/// `10, 20, 40` ps of the tables, and the loads of the driven nets (`5`,
/// `3.5`, `3` and `10` fF of wire and unequal pin capacitances) strictly
/// between `2, 6, 14` fF.
const NETS: &[NetDef] = &[
    NetDef {
        name: "in_a",
        wire_f: 0.0,
        slew_ps: 25.0,
        toggles_per_cycle: 0.2,
        static_probability: 0.3,
    },
    NetDef {
        name: "in_b",
        wire_f: 0.0,
        slew_ps: 35.0,
        toggles_per_cycle: 0.3,
        static_probability: 0.7,
    },
    NetDef {
        name: "n1",
        wire_f: 2.0,
        slew_ps: 30.0,
        toggles_per_cycle: 0.25,
        static_probability: 0.4,
    },
    NetDef {
        name: "n2",
        wire_f: 1.5,
        slew_ps: 15.0,
        toggles_per_cycle: 0.1,
        static_probability: 0.6,
    },
    NetDef {
        name: "n3",
        wire_f: 0.5,
        slew_ps: 30.0,
        toggles_per_cycle: 0.4,
        static_probability: 0.2,
    },
    NetDef {
        name: "out",
        wire_f: 4.0,
        slew_ps: 22.0,
        toggles_per_cycle: 0.15,
        static_probability: 0.5,
    },
];

/// One connection of an instance.
struct Term {
    pin: &'static str,
    net: &'static str,
}

macro_rules! terms {
    ($($pin:literal $net:literal),* $(,)?) => {
        &[$(Term { pin: $pin, net: $net }),*]
    };
}

/// The instances of the design, as [`Report::instances`] lists them.
struct Inst {
    name: &'static str,
    cell: &'static str,
    terms: &'static [Term],
}

const INSTANCES: &[Inst] = &[
    Inst {
        name: "u1",
        cell: "inv",
        terms: terms!("A" "in_a", "Z" "n1"),
    },
    Inst {
        name: "u2",
        cell: "nand2",
        terms: terms!("A" "n1", "B" "in_b", "Z" "n2"),
    },
    Inst {
        name: "u3",
        cell: "inv",
        terms: terms!("A" "n2", "Z" "n3"),
    },
    Inst {
        name: "u4",
        cell: "inv1d",
        terms: terms!("A" "n3", "Z" "out"),
    },
    Inst {
        name: "u5",
        cell: "sink",
        terms: terms!("I" "out"),
    },
];

/// The ports of the Verilog module: a name and whether it is an input.
const PORTS: &[(&str, bool)] = &[("in_a", true), ("in_b", true), ("out", false)];

fn cell(name: &str) -> &'static Cell {
    CELLS
        .iter()
        .find(|cell| cell.name == name)
        .expect("a cell of CELLS")
}

/// Whether `pin` of the cell of `inst` loads its net instead of driving it.
fn is_input(inst: &Inst, pin: &str) -> bool {
    cell(inst.cell)
        .pins
        .iter()
        .any(|candidate| candidate.input && candidate.name == pin)
}

/// The instance that drives `net_name`, with the pin that drives it.
fn driver(net_name: &str) -> Option<(&'static Inst, &'static str)> {
    INSTANCES
        .iter()
        .flat_map(|inst| inst.terms.iter().map(move |term| (inst, term)))
        .find(|(inst, term)| term.net == net_name && !is_input(inst, term.pin))
        .map(|(inst, term)| (inst, term.pin))
}

/// The instance input pins on `net_name`, in table order.
fn receivers(net_name: &str) -> impl Iterator<Item = (&'static str, &'static str)> + '_ {
    INSTANCES
        .iter()
        .flat_map(|inst| inst.terms.iter().map(move |term| (inst, term)))
        .filter(move |(inst, term)| term.net == net_name && is_input(inst, term.pin))
        .map(|(inst, term)| (inst.name, term.pin))
}

/// The design as `power` reads it.
fn netlist() -> Netlist {
    Netlist {
        supply_v: SUPPLY_V,
        // Every net carries its own activity.
        default_activity: Activity::vectorless(0.0),
        nets: NETS
            .iter()
            .map(|net| Net {
                name: net.name.into(),
                wire_capacitance_f: net.wire_f * FF,
                slew_s: net.slew_ps * PS,
                activity: Some(Activity::Aggregate {
                    toggles_per_s: net.toggles_per_cycle / PERIOD_S,
                    static_probability: net.static_probability,
                }),
            })
            .collect(),
        instances: INSTANCES
            .iter()
            .map(|inst| Instance {
                name: inst.name.into(),
                cell: inst.cell.into(),
                pins: inst
                    .terms
                    .iter()
                    .map(|term| Connection {
                        pin: term.pin.into(),
                        net: term.net.into(),
                        role: if is_input(inst, term.pin) {
                            PinRole::Receiver
                        } else {
                            PinRole::Driver
                        },
                    })
                    .collect(),
            })
            .collect(),
    }
}

/// The LEF the external program needs to link the Verilog netlist: one
/// macro per cell of [`CELLS`], with a signal pin of the right direction.
fn lef() -> String {
    let mut text = String::from(
        "VERSION 5.8 ;\n\
         BUSBITCHARS \"[]\" ;\n\
         DIVIDERCHAR \"/\" ;\n\
         UNITS\n  DATABASE MICRONS 1000 ;\nEND UNITS\n\
         MANUFACTURINGGRID 0.005 ;\n\
         SITE unit\n  SIZE 0.2 BY 0.2 ;\n  CLASS CORE ;\n  SYMMETRY Y ;\nEND unit\n\
         LAYER met1\n  TYPE ROUTING ;\n  DIRECTION HORIZONTAL ;\n  PITCH 0.2 ;\n  WIDTH 0.1 ;\nEND met1\n",
    );
    for cell in CELLS {
        text.push_str(&format!(
            "MACRO {}\n  CLASS CORE ;\n  ORIGIN 0 0 ;\n  SIZE 1 BY 1 ;\n  SITE unit ;\n",
            cell.name
        ));
        for pin in cell.pins {
            text.push_str(&format!(
                "  PIN {}\n    DIRECTION {} ;\n    USE SIGNAL ;\n    PORT\n      LAYER met1 ;\n      RECT 0 0 0.1 0.1 ;\n    END\n  END {}\n",
                pin.name,
                if pin.input { "INPUT" } else { "OUTPUT" },
                pin.name
            ));
        }
        text.push_str(&format!("END {}\n", cell.name));
    }
    text.push_str("END LIBRARY\n");
    text
}

/// The Verilog netlist of the design.
fn verilog() -> String {
    let mut ports: Vec<&str> = PORTS.iter().map(|(name, _)| *name).collect();
    ports.sort_unstable();
    let mut text = format!("module top ({});\n", ports.join(", "));
    for input in [true, false] {
        let names: Vec<&str> = PORTS
            .iter()
            .filter(|(_, is_input)| *is_input == input)
            .map(|(name, _)| *name)
            .collect();
        text.push_str(&format!(
            "  {} {};\n",
            if input { "input" } else { "output" },
            names.join(", ")
        ));
    }
    for inst in INSTANCES {
        let pins: Vec<String> = inst
            .terms
            .iter()
            .map(|term| format!(".{}({})", term.pin, term.net))
            .collect();
        text.push_str(&format!(
            "  {} {} ({});\n",
            inst.cell,
            inst.name,
            pins.join(", ")
        ));
    }
    text.push_str("endmodule\n");
    text
}

/// The Tcl script of the one run: read the design, set the clock, the
/// slews, the loads and the activities of [`NETS`], and write the two
/// reports to files. The loads come from `set_load` or from the SPEF.
fn tcl(load: Load) -> String {
    let mut script = String::from(
        "read_lef top.lef\nread_liberty power.lib\nread_verilog top.v\nlink_design top\n",
    );
    script.push_str(&format!("create_clock -name clk -period {PERIOD_PS}\n"));
    for net in NETS {
        let activity = format!(
            "-activity {} -duty {}",
            net.toggles_per_cycle, net.static_probability
        );
        match driver(net.name) {
            None => {
                script.push_str(&format!(
                    "set_input_transition {} [get_ports {}]\n",
                    net.slew_ps, net.name
                ));
                script.push_str(&format!(
                    "set_power_activity -input_ports [get_ports {}] {activity}\n",
                    net.name
                ));
            }
            Some((inst, pin)) => {
                if load == Load::SetLoad {
                    script.push_str(&format!(
                        "set_load {} [get_nets {}]\n",
                        net.wire_f, net.name
                    ));
                }
                script.push_str(&format!(
                    "set_power_activity -pins [get_pins {}/{}] {activity}\n",
                    inst.name, pin
                ));
            }
        }
        for (inst, pin) in receivers(net.name) {
            script.push_str(&format!(
                "set_power_activity -pins [get_pins {inst}/{pin}] {activity}\n"
            ));
        }
    }
    if load == Load::ReadSpef {
        script.push_str(READ_SPEF);
        script.push('\n');
    }
    script.push_str(&format!("{SUMMARY_COMMAND} > {SUMMARY_JSON}\n"));
    script.push_str(&format!("{INSTANCES_COMMAND} > {INSTANCES_JSON}\n"));
    script
}

/// The index of `name` in the name map of the SPEF: the instances of
/// [`INSTANCES`], then the nets of [`NETS`], numbered from one.
fn mapped(name: &str) -> String {
    let position = INSTANCES
        .iter()
        .map(|inst| inst.name)
        .chain(NETS.iter().map(|net| net.name))
        .position(|candidate| candidate == name)
        .expect("a name of the design");
    format!("*{}", position + 1)
}

/// The coupling capacitors listed in the block of `net`, as the other net
/// and the capacitance in femtofarads.
fn couplings(net: &str) -> impl Iterator<Item = (&'static str, f64)> + '_ {
    COUPLING_FF
        .iter()
        .filter(move |(from, _, _)| *from == net)
        .map(|(_, other, capacitance_f)| (*other, *capacitance_f))
}

/// The SPEF of [`Load::ReadSpef`], as [the module documents](self#the-spef-variant).
fn spef() -> String {
    let mut text = String::from(
        "*SPEF \"IEEE 1481-1999\"\n\
         *DESIGN \"top\"\n\
         *DATE \"1970-01-01T00:00:00Z\"\n\
         *VENDOR \"power-ir\"\n\
         *PROGRAM \"power-ir\"\n\
         *VERSION \"0\"\n\
         *DESIGN_FLOW \"FULL_CONNECTIVITY\" \"NAME_SCOPE LOCAL\"\n\
         *DIVIDER /\n\
         *DELIMITER :\n\
         *BUS_DELIMITER [ ]\n\
         *T_UNIT 1 PS\n\
         *C_UNIT 1 FF\n\
         *R_UNIT 1 OHM\n\
         *L_UNIT 1 HENRY\n\n",
    );
    text.push_str("*NAME_MAP\n");
    for name in INSTANCES
        .iter()
        .map(|inst| inst.name)
        .chain(NETS.iter().map(|net| net.name))
    {
        text.push_str(&format!("{} {name}\n", mapped(name)));
    }
    for net in NETS {
        text.push_str(&format!(
            "\n*D_NET {} {}\n*CONN\n",
            mapped(net.name),
            net.wire_f
        ));
        let receivers: Vec<String> = receivers(net.name)
            .map(|(inst, pin)| format!("{}:{pin}", mapped(inst)))
            .collect();
        let source = match driver(net.name) {
            None => {
                text.push_str(&format!("*P {} I\n", mapped(net.name)));
                None
            }
            Some((inst, pin)) => {
                text.push_str(&format!("*I {}:{pin} O\n", mapped(inst.name)));
                Some(format!("{}:{pin}", mapped(inst.name)))
            }
        };
        for receiver in &receivers {
            text.push_str(&format!("*I {receiver} I\n"));
        }
        let Some(source) = source else {
            text.push_str("*END\n");
            continue;
        };
        let node = format!("{}:1", mapped(net.name));
        let coupling_f: f64 = couplings(net.name)
            .map(|(_, capacitance_f)| capacitance_f)
            .sum();
        text.push_str("*CAP\n");
        text.push_str(&format!("1 {node} {}\n", net.wire_f - coupling_f));
        for (index, (other, capacitance_f)) in couplings(net.name).enumerate() {
            text.push_str(&format!(
                "{} {node} {}:1 {capacitance_f}\n",
                index + 2,
                mapped(other)
            ));
        }
        text.push_str("*RES\n");
        text.push_str(&format!("1 {source} {node} {RESISTANCE_OHM}\n"));
        for (index, receiver) in receivers.iter().enumerate() {
            text.push_str(&format!(
                "{} {node} {receiver} {RESISTANCE_OHM}\n",
                index + 2
            ));
        }
        text.push_str("*END\n");
    }
    text
}

/// Every file the run reads, by name and content.
fn inputs(load: Load) -> Vec<(&'static str, String)> {
    let files = vec![
        ("top.lef", lef()),
        ("power.lib", LIBERTY.to_owned()),
        ("top.v", verilog()),
        ("power.tcl", tcl(load)),
    ];
    match load {
        Load::SetLoad => files,
        Load::ReadSpef => {
            let mut files = files;
            files.push((SPEF_FILE, spef()));
            files
        }
    }
}

/// What `analyze` makes of `design` with the shared library.
fn power_of(design: &Netlist) -> Report {
    let library = Library::parse(LIBERTY).expect("the shared library parses");
    // Every coordinate lies inside the breakpoints of its table, so the
    // boundary policy never applies.
    analyze(&library, design, Boundary::Clamp).expect("the design analyzes without diagnostics")
}

/// What `analyze` makes of the design once `mutate` has changed the
/// library it reads.
fn power_with(mutate: impl FnOnce(&mut Library)) -> Report {
    let mut library = Library::parse(LIBERTY).expect("the shared library parses");
    mutate(&mut library);
    analyze(&library, &netlist(), Boundary::Clamp).expect("the design analyzes without diagnostics")
}

/// What `analyze` makes of the design.
fn power() -> Report {
    power_with(|_| {})
}

/// The SPEF of the design as `power` reads it.
fn parasitics() -> Spef {
    parse(&spef()).expect("the SPEF of the design parses")
}

/// The design with the wire capacitance of every net set to `wire_f`
/// femtofarads, in place of the wire capacitance of [`NETS`].
fn with_wire(wire_f: f64) -> Netlist {
    let mut design = netlist();
    for net in &mut design.nets {
        net.wire_capacitance_f = wire_f * FF;
    }
    design
}

/// The design with the sentinel in every net, before the SPEF is
/// annotated.
fn sentinel() -> Netlist {
    with_wire(SENTINEL_F)
}

/// The design with no wire capacitance at all: what the analysis sees
/// when the SPEF is left out.
fn no_wire_load() -> Netlist {
    with_wire(0.0)
}

/// The design once the SPEF is annotated onto it, and what the annotation
/// reported.
fn spef_netlist() -> (Netlist, power_ir::spef::Annotation) {
    let mut design = sentinel();
    let annotation = annotate(&parasitics(), &mut design, 0);
    (design, annotation)
}

/// What `analyze` makes of the design once the SPEF is annotated onto it.
fn spef_power() -> Report {
    power_of(&spef_netlist().0)
}

/// One line of a `report_power -format json`: watts.
#[derive(Debug, Clone, Copy, Deserialize, PartialEq)]
struct Row {
    internal: f64,
    switching: f64,
    leakage: f64,
    total: f64,
}

impl From<Row> for Power {
    fn from(row: Row) -> Self {
        Self {
            leakage_w: row.leakage,
            internal_w: row.internal,
            switching_w: row.switching,
        }
    }
}

impl Row {
    fn components(&self) -> [(&'static str, f64); 3] {
        [
            ("leakage", self.leakage),
            ("internal", self.internal),
            ("switching", self.switching),
        ]
    }
}

/// What one run of the external program reports.
#[derive(Debug)]
struct Oracle {
    instances: BTreeMap<String, Row>,
    total: Row,
}

impl Oracle {
    /// Parses the two reports of a run.
    fn parse(instances_json: &str, summary_json: &str) -> Result<Self, serde_json::Error> {
        #[derive(Deserialize)]
        struct InstanceRow {
            name: String,
            #[serde(flatten)]
            power: Row,
        }
        /// The `Total` entry of a design summary; its group entries are not
        /// read.
        #[derive(Deserialize)]
        struct Summary {
            #[serde(rename = "Total")]
            total: Row,
        }
        let instances: Vec<InstanceRow> = serde_json::from_str(instances_json)?;
        let summary: Summary = serde_json::from_str(summary_json)?;
        Ok(Self {
            instances: instances
                .into_iter()
                .map(|row| (row.name, row.power))
                .collect(),
            total: summary.total,
        })
    }
}

/// One reported subject, an instance or the design total, with its three
/// components in watts.
#[derive(Debug, Clone, PartialEq)]
struct Subject {
    name: String,
    leakage: f64,
    internal: f64,
    switching: f64,
}

impl Subject {
    /// Name of the design total.
    const TOTAL: &'static str = "total";

    fn new(name: &str, power: impl Into<Power>) -> Self {
        let power = power.into();
        Self {
            name: name.to_owned(),
            leakage: power.leakage_w,
            internal: power.internal_w,
            switching: power.switching_w,
        }
    }

    fn components(&self) -> [(&'static str, f64); 3] {
        [
            ("leakage", self.leakage),
            ("internal", self.internal),
            ("switching", self.switching),
        ]
    }
}

/// A value of `power` or of a fresh run outside [`REL_TOL`] of the capture.
#[derive(Debug, PartialEq)]
struct Mismatch {
    subject: String,
    component: &'static str,
    ours: f64,
    recorded: f64,
}

impl std::fmt::Display for Mismatch {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let Self {
            subject,
            component,
            ours,
            recorded,
        } = self;
        write!(f, "{subject} {component}: {ours} W against {recorded} W")
    }
}

/// `|a - b|` relative to the larger of the two.
fn relative_difference(ours: f64, recorded: f64) -> f64 {
    (ours - recorded).abs() / ours.abs().max(recorded.abs())
}

/// The row of the `recorded` run that reports `subject`. A subject the run
/// does not report is a defect of the run.
fn recorded_row(subject: &Subject, recorded: &Oracle) -> Row {
    if subject.name == Subject::TOTAL {
        recorded.total
    } else {
        *recorded
            .instances
            .get(&subject.name)
            .unwrap_or_else(|| panic!("openroad reports no {}", subject.name))
    }
}

/// For each component of `subject`, its value, the value the `recorded` run
/// reports and the relative difference between the two.
fn comparisons(subject: &Subject, recorded: &Oracle) -> [(&'static str, f64, f64, f64); 3] {
    let mut components = subject
        .components()
        .into_iter()
        .zip(recorded_row(subject, recorded).components());
    let mut next = move || {
        let ((component, ours), (_, recorded_w)) = components.next().expect("three components");
        (
            component,
            ours,
            recorded_w,
            relative_difference(ours, recorded_w),
        )
    };
    [next(), next(), next()]
}

/// Where each `subject` differs from the `recorded` run, beyond
/// [`REL_TOL`].
fn differences<'a>(
    subjects: impl IntoIterator<Item = &'a Subject>,
    recorded: &Oracle,
) -> Vec<Mismatch> {
    subjects
        .into_iter()
        .flat_map(|subject| {
            comparisons(subject, recorded)
                .into_iter()
                .filter(|&(_, _, _, relative)| relative > REL_TOL)
                .map(move |(component, ours, recorded_w, _)| Mismatch {
                    subject: subject.name.clone(),
                    component,
                    ours,
                    recorded: recorded_w,
                })
        })
        .collect()
}

/// The largest relative difference between any component of `subjects` and
/// the `recorded` run.
fn largest_relative_difference(subjects: &[Subject], recorded: &Oracle) -> f64 {
    subjects
        .iter()
        .flat_map(|subject| comparisons(subject, recorded))
        .map(|(_, _, _, relative)| relative)
        .fold(0.0, f64::max)
}

/// The instances of `report` in netlist order, then the design total.
fn subjects(report: &Report) -> Vec<Subject> {
    report
        .instances
        .iter()
        .map(|entry| Subject::new(&entry.instance, entry.power))
        .chain(std::iter::once(Subject::new(Subject::TOTAL, report.total)))
        .collect()
}

/// The instances of a run in name order, then the design total.
fn oracle_subjects(oracle: &Oracle) -> Vec<Subject> {
    oracle
        .instances
        .iter()
        .map(|(name, row)| Subject::new(name, *row))
        .chain(std::iter::once(Subject::new(Subject::TOTAL, oracle.total)))
        .collect()
}

fn joined(mismatches: &[Mismatch]) -> String {
    mismatches
        .iter()
        .map(ToString::to_string)
        .collect::<Vec<_>>()
        .join("\n")
}

/// The committed capture: its header, the files of the run and the two
/// reports it printed.
struct Capture {
    header: BTreeMap<String, String>,
    inputs: BTreeMap<String, String>,
    reports: BTreeMap<String, String>,
}

enum Section {
    Header,
    Input(String),
    Report(String),
    Closed,
}

fn parse_capture(text: &str) -> Capture {
    const FILE_MARKER: &str = "----- file: ";
    const REPORT_MARKER: &str = "----- output: ";
    const END_MARKER: &str = "----- end -----";
    let mut capture = Capture {
        header: BTreeMap::new(),
        inputs: BTreeMap::new(),
        reports: BTreeMap::new(),
    };
    let mut section = Section::Header;
    for line in text.split_inclusive('\n') {
        let body = line.trim_end_matches(['\r', '\n']);
        let marker = |prefix: &str| {
            body.strip_prefix(prefix)
                .and_then(|rest| rest.strip_suffix(" -----"))
        };
        if let Some(name) = marker(FILE_MARKER) {
            section = Section::Input(name.to_owned());
        } else if let Some(name) = marker(REPORT_MARKER) {
            section = Section::Report(name.to_owned());
        } else if body == END_MARKER {
            section = Section::Closed;
        } else {
            match (&mut section, body.split_once(": ")) {
                (Section::Input(name), _) => capture
                    .inputs
                    .entry(name.clone())
                    .or_default()
                    .push_str(line),
                (Section::Report(name), _) => capture
                    .reports
                    .entry(name.clone())
                    .or_default()
                    .push_str(line),
                (Section::Header, Some((key, value))) => {
                    capture.header.insert(key.to_owned(), value.to_owned());
                }
                (Section::Header, None) => panic!("unreadable capture header line {body:?}"),
                (Section::Closed, _) => panic!("unexpected text after {END_MARKER}: {body:?}"),
            }
        }
    }
    assert!(
        capture.reports.contains_key(SUMMARY_COMMAND),
        "the capture holds the design summary"
    );
    assert!(
        capture.reports.contains_key(INSTANCES_COMMAND),
        "the capture holds the instance report"
    );
    capture
}

impl Capture {
    /// The committed capture of `load` with its run parsed.
    fn load(load: Load) -> (Self, Oracle) {
        let capture = parse_capture(match load {
            Load::SetLoad => CAPTURE,
            Load::ReadSpef => SPEF_CAPTURE,
        });
        let run = Oracle::parse(
            &capture.reports[INSTANCES_COMMAND],
            &capture.reports[SUMMARY_COMMAND],
        )
        .expect("the captured reports parse");
        (capture, run)
    }
}

/// A directory under the system temporary directory that removes itself
/// when the test is done with it. A containerized `openroad` mounts that
/// directory, so a run keeps its files there.
struct Scratch {
    dir: PathBuf,
}

impl Scratch {
    fn new(tag: &str) -> Self {
        let dir =
            std::env::temp_dir().join(format!("power-ir-openroad-{tag}-{}", std::process::id()));
        fs::create_dir(&dir).expect("create the scratch directory");
        Self { dir }
    }
}

impl Drop for Scratch {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.dir);
    }
}

/// `openroad` as resolved on `PATH`.
struct Openroad<'a> {
    caller: &'a Path,
    search_path: Option<OsString>,
}

impl<'a> Openroad<'a> {
    fn new(caller: &'a Path) -> Self {
        Self {
            caller,
            search_path: std::env::var_os("PATH"),
        }
    }

    /// The candidates for the program, in `PATH` order. Relative (including
    /// empty) entries resolve against the caller, before a run changes into
    /// its scratch directory. Each candidate is run by its own path: an
    /// absolute directory holding a colon cannot be joined back into a
    /// `PATH` list.
    fn candidates(&self) -> Vec<PathBuf> {
        match &self.search_path {
            Some(search_path) => std::env::split_paths(search_path)
                .map(|entry| self.caller.join(entry).join(PROGRAM))
                .collect(),
            None => vec![PathBuf::from(PROGRAM)],
        }
    }

    /// Runs the program with `args` in `dir`, or `None` when no candidate
    /// could be started. As in a `PATH` search, a candidate that may not be
    /// run is reported only when no later one runs.
    fn run(&self, args: &[&str], dir: &Path) -> Option<Output> {
        let mut denied = None;
        let output = self.candidates().into_iter().find_map(|program| {
            match Command::new(program)
                .args(args)
                .current_dir(dir)
                // The containerized program mounts the directory this
                // variable names, which otherwise still names the caller.
                .env("PWD", dir)
                .output()
            {
                Ok(output) => Some(output),
                Err(error) => match error.kind() {
                    ErrorKind::NotFound | ErrorKind::NotADirectory => None,
                    ErrorKind::PermissionDenied => {
                        denied = Some(error);
                        None
                    }
                    _ => panic!("cannot run {PROGRAM}: {error}"),
                },
            }
        });
        match (output, denied) {
            (Some(output), _) => Some(output),
            (None, Some(error)) => panic!("cannot run {PROGRAM}: {error}"),
            (None, None) => None,
        }
    }
}

/// The reports of one fresh run of the program, and what they say.
struct FreshRun {
    instances_json: String,
    summary_json: String,
    oracle: Oracle,
}

/// Runs the program on the supplied files in a fresh scratch directory
/// and returns its reports, or `None` when no `openroad` is on `PATH`. With
/// the program present, a nonzero exit or an output that does not parse is
/// a failure.
fn fresh_run_of(caller: &Path, tag: &str, inputs: &[(&str, String)]) -> Option<FreshRun> {
    let scratch = Scratch::new(tag);
    for (name, content) in inputs {
        fs::write(scratch.dir.join(name), content).expect("write a file of the run");
    }
    let output = Openroad::new(caller).run(ARGS, &scratch.dir)?;
    let stdout = String::from_utf8_lossy(&output.stdout);
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(
        output.status.success(),
        "{PROGRAM} {} exited with {}:\n{stdout}\n{stderr}",
        ARGS.join(" "),
        output.status
    );
    let read = |name: &str| {
        fs::read_to_string(scratch.dir.join(name)).unwrap_or_else(|error| {
            panic!("{PROGRAM} wrote no readable {name}: {error}\n{stdout}\n{stderr}")
        })
    };
    let instances_json = read(INSTANCES_JSON);
    let summary_json = read(SUMMARY_JSON);
    let oracle = Oracle::parse(&instances_json, &summary_json).unwrap_or_else(|error| {
        panic!("{PROGRAM} output cannot be parsed: {error}\n{instances_json}\n{summary_json}")
    });
    Some(FreshRun {
        instances_json,
        summary_json,
        oracle,
    })
}

/// The version the program prints for `-version`, if it is on `PATH`.
fn version(caller: &Path) -> Option<String> {
    let dir = std::env::temp_dir();
    let output = Openroad::new(caller).run(&["-version"], &dir)?;
    assert!(
        output.status.success(),
        "{PROGRAM} -version exited with {}",
        output.status
    );
    Some(String::from_utf8_lossy(&output.stdout).trim().to_owned())
}

/// The text of a capture of `run` by the program of `version`.
fn capture_text(run: &FreshRun, version: &str, inputs: &[(&str, String)]) -> String {
    let mut text = format!(
        "power-ir differential capture: gate-level power against report_power of OpenROAD\n\
         program: {PROGRAM}\n\
         version: {version}\n\
         command: {PROGRAM} {}\n",
        ARGS.join(" ")
    );
    for (name, content) in inputs {
        text.push_str("----- file: ");
        text.push_str(name);
        text.push_str(" -----\n");
        text.push_str(content);
    }
    text.push_str(&format!(
        "----- output: {SUMMARY_COMMAND} -----\n{}",
        run.summary_json
    ));
    text.push_str(&format!(
        "----- output: {INSTANCES_COMMAND} -----\n{}",
        run.instances_json
    ));
    text.push_str("----- end -----\n");
    text
}

/// A copy of `report` with the switching power of every entry scaled.
fn switching_scaled(report: &Report, factor: f64) -> Report {
    let scale = |power: &Power| Power {
        leakage_w: power.leakage_w,
        internal_w: power.internal_w,
        switching_w: factor * power.switching_w,
    };
    Report {
        instances: report
            .instances
            .iter()
            .map(|entry| power_ir::power::InstancePower {
                instance: entry.instance.clone(),
                power: scale(&entry.power),
            })
            .collect(),
        total: scale(&report.total),
    }
}

#[test]
fn internal_slews_match_their_drivers() {
    for net in NETS {
        if let Some((inst, _)) = driver(net.name) {
            assert_eq!(
                cell(inst.cell).output_slew_ps,
                Some(net.slew_ps),
                "net {}",
                net.name
            );
        }
    }
}

#[test]
fn the_capture_names_the_run_and_holds_its_files() {
    let (capture, oracle) = Capture::load(Load::SetLoad);
    let header = |key: &str| capture.header.get(key).map(String::as_str);
    assert_eq!(header("program"), Some(PROGRAM));
    assert_eq!(
        header("command"),
        Some(format!("{PROGRAM} {}", ARGS.join(" ")).as_str())
    );
    assert!(header("version").is_some_and(|version| !version.is_empty()));
    let files: BTreeMap<String, String> = inputs(Load::SetLoad)
        .into_iter()
        .map(|(name, content)| (name.to_owned(), content))
        .collect();
    assert_eq!(
        capture.inputs, files,
        "the capture holds the files the tables generate"
    );
    let names: Vec<&str> = oracle.instances.keys().map(String::as_str).collect();
    assert_eq!(
        names,
        INSTANCES.iter().map(|inst| inst.name).collect::<Vec<_>>()
    );
}

#[test]
fn capture_agrees_with_power_ir_per_instance_and_in_total() {
    let (_, oracle) = Capture::load(Load::SetLoad);
    let subjects = subjects(&power());
    eprintln!(
        "largest relative difference from the capture: {:.3e}",
        largest_relative_difference(&subjects, &oracle)
    );
    let mismatches = differences(&subjects, &oracle);
    assert!(
        mismatches.is_empty(),
        "beyond {REL_TOL} relative:\n{}",
        joined(&mismatches)
    );
}

#[test]
fn the_multi_arc_instance_agrees_on_its_own() {
    let (_, oracle) = Capture::load(Load::SetLoad);
    let report = power();
    let entry = report
        .instance(MULTI_ARC_INSTANCE)
        .expect("the multi-arc instance");
    let ours = entry.power.internal_w;
    let recorded = oracle.instances[MULTI_ARC_INSTANCE].internal;
    eprintln!("{MULTI_ARC_INSTANCE} internal power: power-ir {ours} W, {PROGRAM} {recorded} W");
    assert!(ours > 0.0);
    let mismatches = differences(&[Subject::new(MULTI_ARC_INSTANCE, entry.power)], &oracle);
    assert!(
        mismatches.is_empty(),
        "beyond {REL_TOL} relative:\n{}",
        joined(&mismatches)
    );
}

#[test]
fn doubled_internal_energy_fails_against_the_capture() {
    let (_, oracle) = Capture::load(Load::SetLoad);
    let affected = power()
        .instances
        .iter()
        .filter(|entry| entry.power.internal_w > 0.0)
        .count();
    let doubled = power_with(|library| {
        for table in library
            .cells
            .iter_mut()
            .flat_map(|cell| cell.internal_power.iter_mut())
            .flat_map(|group| [&mut group.rise_power, &mut group.fall_power])
        {
            table.values.iter_mut().for_each(|value| *value *= 2.0);
        }
    });
    let mismatches = differences(&subjects(&doubled), &oracle);
    assert_eq!(
        mismatches.len(),
        affected + 1,
        "every instance with internal power and the total"
    );
    assert!(
        mismatches
            .iter()
            .all(|mismatch| mismatch.component == "internal"),
        "{mismatches:?}"
    );
}

#[test]
fn switching_power_without_the_half_fails_against_the_capture() {
    let (_, oracle) = Capture::load(Load::SetLoad);
    let report = power();
    let affected = report
        .instances
        .iter()
        .filter(|entry| entry.power.switching_w > 0.0)
        .count();
    let mismatches = differences(&subjects(&switching_scaled(&report, 2.0)), &oracle);
    assert_eq!(
        mismatches.len(),
        affected + 1,
        "every instance with switching power and the total"
    );
    assert!(
        mismatches
            .iter()
            .all(|mismatch| mismatch.component == "switching"),
        "{mismatches:?}"
    );
}

#[test]
fn live_openroad_agrees_with_the_capture_and_power_ir() {
    let caller = std::env::current_dir().expect("caller directory");
    let Some(run) = fresh_run_of(&caller, "set-load", &inputs(Load::SetLoad)) else {
        eprintln!("skipping: no {PROGRAM} executable on PATH");
        return;
    };
    let (capture, recorded) = Capture::load(Load::SetLoad);
    let mismatches = differences(&oracle_subjects(&run.oracle), &recorded);
    if !mismatches.is_empty() {
        let live = version(&caller).unwrap_or_else(|| "unknown".to_owned());
        panic!(
            "openroad {live} against the capture of openroad {}:\n{}",
            capture.header.get("version").map_or("?", String::as_str),
            joined(&mismatches)
        );
    }
    let mismatches = differences(&subjects(&power()), &run.oracle);
    assert!(
        mismatches.is_empty(),
        "beyond {REL_TOL} relative:\n{}",
        joined(&mismatches)
    );
}

#[test]
#[ignore = "records the committed capture with the openroad on PATH; set POWER_IR_RECORD_CAPTURE to the destination file"]
fn record_capture() {
    let destination = std::env::var_os("POWER_IR_RECORD_CAPTURE")
        .expect("set POWER_IR_RECORD_CAPTURE to the destination file");
    let caller = std::env::current_dir().expect("caller directory");
    let inputs = inputs(Load::SetLoad);
    let run = fresh_run_of(&caller, "record-set-load", &inputs)
        .unwrap_or_else(|| panic!("recording needs {PROGRAM} on PATH"));
    let version = version(&caller).expect("the program reports a version");
    fs::write(
        Path::new(&destination),
        capture_text(&run, &version, &inputs),
    )
    .expect("write the capture");
}

/// The instances with internal power, with the design total: the subjects
/// whose internal power depends on a load.
fn load_sensitive() -> Vec<String> {
    let mut subjects: Vec<String> = power()
        .instances
        .iter()
        .filter(|entry| entry.power.internal_w > 0.0)
        .map(|entry| entry.instance.clone())
        .collect();
    subjects.push(Subject::TOTAL.to_owned());
    subjects
}

/// The instances that drive a net, with the design total: the subjects
/// whose switching power depends on a load.
fn driven() -> Vec<String> {
    let mut subjects: Vec<String> = INSTANCES
        .iter()
        .filter(|inst| inst.terms.iter().any(|term| !is_input(inst, term.pin)))
        .map(|inst| inst.name.to_owned())
        .collect();
    subjects.push(Subject::TOTAL.to_owned());
    subjects
}

/// The mismatches of `component` among `mismatches`.
fn component<'a>(mismatches: &'a [Mismatch], component: &'static str) -> Vec<&'a Mismatch> {
    mismatches
        .iter()
        .filter(|mismatch| mismatch.component == component)
        .collect()
}

/// Whether `mismatches` holds exactly one mismatch of each subject of
/// `subjects`.
fn exactly(mismatches: &[&Mismatch], subjects: &[String]) -> bool {
    mismatches.len() == subjects.len()
        && subjects.iter().all(|subject| {
            mismatches
                .iter()
                .any(|mismatch| mismatch.subject == *subject)
        })
}

/// Whether `actual` is `expected` within `1e-15` relative error.
fn assert_close(actual: f64, expected: f64, what: &str) {
    let relative = relative_difference(actual, expected);
    assert!(
        actual == expected || relative <= 1e-15,
        "{what}: {actual:e} against {expected:e}, {relative:e} relative"
    );
}

#[test]
fn the_spef_blocks_match_the_nets_of_the_design() {
    let parasitics = parasitics();
    assert_eq!(parasitics.header.design, "top");
    assert!(
        parasitics.unsupported.is_empty(),
        "{:?}",
        parasitics.unsupported
    );
    let names: Vec<&str> = parasitics
        .nets
        .iter()
        .map(|net| net.name.as_str())
        .collect();
    assert_eq!(names, NETS.iter().map(|net| net.name).collect::<Vec<_>>());
    for net in NETS {
        let block = parasitics.net(net.name).expect("a block per net");
        assert_close(block.wire_capacitance_f(), net.wire_f * FF, net.name);
        assert_close(
            block.declared_total_f,
            block.wire_capacitance_f(),
            "the records sum to the declared total",
        );
        if driver(net.name).is_some() {
            let ground: f64 = block
                .capacitors
                .iter()
                .filter(|capacitor| capacitor.other.is_none())
                .map(|capacitor| capacitor.capacitance_f)
                .sum();
            let listed: Vec<(Option<&str>, f64)> = block
                .capacitors
                .iter()
                .filter(|capacitor| capacitor.other.is_some())
                .map(|capacitor| (capacitor.other.as_deref(), capacitor.capacitance_f / FF))
                .collect();
            let expected: Vec<(Option<String>, f64)> = couplings(net.name)
                .map(|(other, capacitance_f)| {
                    let other = parasitics.net(other).expect("the other net");
                    (Some(format!("{}:1", other.name)), capacitance_f)
                })
                .collect();
            let expected: Vec<(Option<&str>, f64)> = expected
                .iter()
                .map(|(node, capacitance_f)| (node.as_deref(), *capacitance_f))
                .collect();
            assert_eq!(listed, expected, "net {}", net.name);
            let total_f = net.wire_f - couplings(net.name).map(|(_, f)| f).sum::<f64>();
            assert_close(ground, total_f * FF, "the ground capacitors");
            assert_eq!(block.resistors.len(), 2);
            for resistor in &block.resistors {
                assert_eq!(resistor.resistance_ohm, RESISTANCE_OHM);
            }
        } else {
            assert!(block.capacitors.is_empty() && block.resistors.is_empty());
        }
    }
}

#[test]
fn the_annotation_replaces_every_sentinel() {
    let (design, annotation) = spef_netlist();
    assert_eq!(annotation.annotated, NETS.len());
    assert_eq!(annotation.unannotated_total, 0);
    assert_eq!(annotation.spef_only_total, 0);
    assert!(annotation.unannotated.is_empty() && annotation.spef_only.is_empty());
    assert_eq!(power_of(&design), spef_power());
    assert_ne!(power_of(&sentinel()), spef_power());
    assert!(power_of(&no_wire_load()).total.switching_w < spef_power().total.switching_w);
}

#[test]
fn the_spef_capture_names_the_run_and_holds_its_files() {
    let (capture, oracle) = Capture::load(Load::ReadSpef);
    let header = |key: &str| capture.header.get(key).map(String::as_str);
    assert_eq!(header("program"), Some(PROGRAM));
    assert_eq!(
        header("command"),
        Some(format!("{PROGRAM} {}", ARGS.join(" ")).as_str())
    );
    let set_load = Capture::load(Load::SetLoad).0;
    assert_eq!(
        capture.header.get("version"),
        set_load.header.get("version")
    );
    let files: BTreeMap<String, String> = inputs(Load::ReadSpef)
        .into_iter()
        .map(|(name, content)| (name.to_owned(), content))
        .collect();
    assert_eq!(
        capture.inputs, files,
        "the capture holds the files the tables generate"
    );
    assert!(capture.inputs["power.tcl"].contains(READ_SPEF));
    assert!(!capture.inputs["power.tcl"].contains("set_load"));
    let names: Vec<&str> = oracle.instances.keys().map(String::as_str).collect();
    assert_eq!(
        names,
        INSTANCES.iter().map(|inst| inst.name).collect::<Vec<_>>()
    );
}

#[test]
fn capture_writer_records_the_files_for_each_load_mode() {
    for (mode, expected) in [(Load::SetLoad, CAPTURE), (Load::ReadSpef, SPEF_CAPTURE)] {
        let (capture, oracle) = Capture::load(mode);
        let run = FreshRun {
            summary_json: capture.reports[SUMMARY_COMMAND].clone(),
            instances_json: capture.reports[INSTANCES_COMMAND].clone(),
            oracle,
        };
        let text = capture_text(&run, &capture.header["version"], &inputs(mode));
        assert_eq!(text, expected, "{mode:?}");
    }
}

#[test]
fn the_spef_capture_agrees_with_the_capture_of_set_load() {
    let (_, recorded) = Capture::load(Load::SetLoad);
    let (_, spef) = Capture::load(Load::ReadSpef);
    let mismatches = differences(&oracle_subjects(&spef), &recorded);
    assert!(
        mismatches.is_empty(),
        "beyond {REL_TOL} relative:\n{}",
        joined(&mismatches)
    );
}

#[test]
fn spef_capture_agrees_with_power_ir_per_instance_and_in_total() {
    let (_, oracle) = Capture::load(Load::ReadSpef);
    let report = spef_power();
    let subjects = subjects(&report);
    eprintln!(
        "largest relative difference from the SPEF capture: {:.3e}",
        largest_relative_difference(&subjects, &oracle)
    );
    let mismatches = differences(&subjects, &oracle);
    assert!(
        mismatches.is_empty(),
        "beyond {REL_TOL} relative:\n{}",
        joined(&mismatches)
    );
    let (_, set_load) = Capture::load(Load::SetLoad);
    let mismatches = differences(&subjects, &set_load);
    assert!(
        mismatches.is_empty(),
        "beyond {REL_TOL} relative from the set_load capture:\n{}",
        joined(&mismatches)
    );
}

#[test]
fn without_the_spef_loads_the_design_fails_against_the_spef_capture() {
    let (_, oracle) = Capture::load(Load::ReadSpef);
    let report = power_of(&no_wire_load());
    let mismatches = differences(&subjects(&report), &oracle);
    let internal = component(&mismatches, "internal");
    let switching = component(&mismatches, "switching");
    assert!(exactly(&internal, &load_sensitive()), "{mismatches:?}");
    assert!(exactly(&switching, &driven()), "{mismatches:?}");
    assert_eq!(
        internal.len() + switching.len(),
        mismatches.len(),
        "{mismatches:?}"
    );
    for mismatch in &switching {
        assert!(mismatch.ours < mismatch.recorded, "{mismatch}");
    }
    assert!(
        mismatches.iter().all(|mismatch| mismatch.subject != "u5"),
        "the sink drives nothing and is unaffected: {mismatches:?}"
    );
}

#[test]
fn coupling_counted_twice_fails_against_the_spef_capture() {
    let (_, oracle) = Capture::load(Load::ReadSpef);
    let mut design = spef_netlist().0;
    for net in &mut design.nets {
        if couplings(net.name.as_str()).next().is_some() {
            net.wire_capacitance_f += COUPLING_FF[0].2 * FF;
        }
    }
    let mismatches = differences(&subjects(&power_of(&design)), &oracle);
    let internal = component(&mismatches, "internal");
    let switching = component(&mismatches, "switching");
    let subjects = [
        MULTI_ARC_INSTANCE.to_owned(),
        "u1".to_owned(),
        Subject::TOTAL.to_owned(),
    ];
    assert!(exactly(&internal, &subjects), "{mismatches:?}");
    assert!(exactly(&switching, &subjects), "{mismatches:?}");
    assert_eq!(
        internal.len() + switching.len(),
        mismatches.len(),
        "{mismatches:?}"
    );
}

#[test]
fn live_openroad_agrees_with_the_spef_capture_and_power_ir() {
    let caller = std::env::current_dir().expect("caller directory");
    let Some(run) = fresh_run_of(&caller, "spef", &inputs(Load::ReadSpef)) else {
        eprintln!("skipping: no {PROGRAM} executable on PATH");
        return;
    };
    let (capture, recorded) = Capture::load(Load::ReadSpef);
    let mismatches = differences(&oracle_subjects(&run.oracle), &recorded);
    if !mismatches.is_empty() {
        let live = version(&caller).unwrap_or_else(|| "unknown".to_owned());
        panic!(
            "openroad {live} against the SPEF capture of openroad {}:\n{}",
            capture.header.get("version").map_or("?", String::as_str),
            joined(&mismatches)
        );
    }
    let mismatches = differences(&subjects(&spef_power()), &run.oracle);
    assert!(
        mismatches.is_empty(),
        "beyond {REL_TOL} relative:\n{}",
        joined(&mismatches)
    );
}

#[test]
#[ignore = "records the committed SPEF capture with the openroad on PATH; set POWER_IR_RECORD_SPEF_CAPTURE to the destination file"]
fn record_spef_capture() {
    let destination = std::env::var_os("POWER_IR_RECORD_SPEF_CAPTURE")
        .expect("set POWER_IR_RECORD_SPEF_CAPTURE to the destination file");
    let caller = std::env::current_dir().expect("caller directory");
    let inputs = inputs(Load::ReadSpef);
    let run = fresh_run_of(&caller, "record-spef", &inputs)
        .unwrap_or_else(|| panic!("recording needs {PROGRAM} on PATH"));
    let version = version(&caller).expect("the program reports a version");
    fs::write(
        Path::new(&destination),
        capture_text(&run, &version, &inputs),
    )
    .expect("write the capture");
}
