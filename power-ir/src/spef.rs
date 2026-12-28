//! Reader for the net parasitics of the Standard Parasitic Exchange Format
//! (SPEF) of IEEE Std 1481, and their [annotation](#annotation) of a
//! [`Netlist`] for
//! [`power::analyze`](crate::power::analyze).
//!
//! # Specification
//!
//! IEEE Std 1481-2009, *IEEE Standard for Integrated Circuit (IC) Delay and
//! Power Calculation System*, the Standard Parasitic Exchange Format: its
//! header records and name map, and the `*D_NET` block with its `*CONN`,
//! `*CAP` and `*RES` sections. The unit records `*T_UNIT`, `*C_UNIT`,
//! `*R_UNIT` and `*L_UNIT` of IEEE Std 1481-1999 are read as well: writers
//! in current use, `pex` among them, still emit them in place of `*UNITS`.
//!
//! # Input
//!
//! A file is a sequence of records, one per line. A record is a keyword and
//! its fields, separated by white space; a double-quoted string is one
//! field. `//` comments to the end of the line and `/* ... */` is a
//! comment, within a line or across lines. [`parse`] reads:
//!
//! - The header. `*SPEF "<version>"` is the first record and `*DESIGN
//!   "<name>"` is declared before the first section; each at most once.
//!   `*DIVIDER`, `*DELIMITER` and `*BUS_DELIMITER` declare the [name
//!   syntax](#names) and default to `/`, `:` and `[ ]`. The [units](#units)
//!   may be declared. `*DATE`, `*VENDOR`, `*PROGRAM`, `*VERSION` and
//!   `*DESIGN_FLOW` are not read.
//! - `*NAME_MAP`, once or several times.
//! - Every `*D_NET` block, in file order.
//!
//! Everything else is outside the subset and is reported, not read:
//! [`Spef::unsupported`] lists `*PORTS`, `*POWER_NETS`, `*GROUND_NETS`,
//! `*PHYSICAL_PORTS`, `*DEFINE` and `*PDEFINE` at the line of their
//! keyword, and every reduced or power block, `*R_NET`, `*D_PNET` and
//! `*R_PNET`, at its line and by its net once its `*END` is found. An
//! unsupported net block yields no [`Net`], so it [annotates](#annotation)
//! nothing. Any other record is [`Error::UnknownRecord`], so the corner and
//! triplet records of the standard are refused. Nothing is reduced: an RC
//! tree enters as its records and leaves as [one capacitance](#wire-capacitance).
//!
//! # Units
//!
//! A value of the file is a number of the unit declared for its quantity.
//! Two declarations are read, and each quantity is declared at most once:
//!
//! - `*T_UNIT`, `*C_UNIT`, `*R_UNIT` and `*L_UNIT` take a multiplier and a
//!   unit; a value is `number * multiplier * unit`.
//! - `*UNITS` takes pairs of a quantity and its unit, `TIME`, `CAP`, `RES`
//!   and `IND`, in any order; the multiplier is one.
//!
//! | Quantity | Units accepted | SI value | When undeclared |
//! |---|---|---|---|
//! | Time | `PS`, `NS`, `US` | `1e-12`, `1e-9`, `1e-6` s | `NS` |
//! | Capacitance | `FF`, `PF` | `1e-15`, `1e-12` F | `PF` |
//! | Resistance | `OHM`, `KOHM`, `KOH` | `1`, `1e3`, `1e3` ohm | `OHM` |
//! | Inductance | `HENRY`, `MH`, `UH`, `NH` | `1`, `1e-3`, `1e-6`, `1e-9` H | `HENRY` |
//!
//! [`Units`] holds the multipliers, so the reader converts every value of
//! the file to SI with one multiplication. The siblings agree: `pex` writes
//! `*C_UNIT 1 FF` and `chronos` reads femtofarads.
//!
//! # Names
//!
//! A port, a pin, a net or a node is written by its name, or through the
//! name map. The reader produces the string a caller matches a netlist name
//! against:
//!
//! - `*<index>` stands for the name the map lists under `<index>`; a map
//!   entry is `<index> <name>`, with or without a leading `*`. A reference
//!   may be followed by a suffix that begins with the divider, the
//!   delimiter, the left bus delimiter or an escape, so `*1:Z` is the pin
//!   `Z` of the instance the map lists as `1`. A reference is allowed at
//!   the start of a name and after each unescaped divider or delimiter; a
//!   mapped name is inserted as it is and never rescanned.
//! - A backslash escapes the next character, so `a\/b` is the one name
//!   `a/b` and `a\\b` the one name `a\b`; the backslash is removed.
//! - The divider joins the levels of a hierarchy and a bus bit keeps its
//!   delimiters: `top/u1/A` and `data[3]` are read as written.
//! - A `/` before a `*` opens a comment, as anywhere in a file. With the
//!   default divider a reference cannot follow a literal divider, so a
//!   writer maps the whole prefix of such a name, or uses another divider.
//!
//! # A net block
//!
//! `*D_NET <name> <total>` opens a block and `*END` closes it; the
//! sections `*CONN`, `*CAP` and `*RES` follow in that order, each at most
//! once. A `*CONN` record is `*P` for a port or `*I` for an instance pin,
//! the pin, `I`, `O` or `B`, and attributes, `*C`, `*L` and `*S`, that are
//! not read. A `*CAP` record is an index, one node for a capacitor to
//! ground or two nodes for a capacitor between them, and the capacitance; a
//! capacitor between a node of the net and a node of another net is a
//! coupling capacitor. A `*RES` record is an index, two nodes and the
//! resistance. A node is a name or a number; a number is kept as written.
//!
//! Every capacitance and resistance must be a finite number of at least
//! zero; otherwise the reader fails with [`Error::InvalidCapacitance`] or
//! [`Error::InvalidResistance`] at the line of the value.
//!
//! # Wire capacitance
//!
//! [`Net::wire_capacitance_f`] is the load a net draws from its driver
//! through its wires, and what [`annotate`] writes into
//! [`wire_capacitance_f`](crate::power::Net::wire_capacitance_f): `power`
//! adds the receiver pin capacitances of the Liberty library itself, so
//! the `*L` attributes of a `*CONN` section, which hold pin loads, are not
//! read.
//!
//! - A lumped block, one without a `*CAP` section, has the total on its
//!   `*D_NET` record as its wire capacitance.
//! - A distributed block has the sum of its `*CAP` records. Every record
//!   counts once at its full value: a capacitor to ground, one between two
//!   nodes of the net, and a coupling capacitor. A coupling capacitor is
//!   listed in the block of each of its two nets and counts in each, as the
//!   driver of either net charges it. The records are the authority and the
//!   declared total is checked against their sum: they agree when
//!   `|declared - summed|` is at most [`CAPACITANCE_TOTAL_TOLERANCE`] times
//!   the larger of the two, and a total beyond that is
//!   [`Error::CapacitanceTotalMismatch`] at the line of the `*D_NET`
//!   record.
//!
//! [`Net::summed_f`] is `None` for a lumped block and the sum for a
//! distributed one, so a caller can tell the two apart.
//!
//! # Annotation
//!
//! [`annotate`] sets the wire capacitance of every net of a
//! [`Netlist`] whose name is the resolved name of a
//! `*D_NET` block and leaves every other net as it is. The [`Annotation`]
//! it returns is bounded and deterministic: the unannotated nets and the
//! nets of the file that the netlist does not hold are listed in name
//! order, each list truncated to the `limit` the caller passes, and each
//! with its total count. A net of the netlist for which the file holds only
//! an unsupported block is unannotated: its value is kept and it is listed,
//! never set to zero.
//!
//! # Differential check
//!
//! `tests/power_openroad.rs` compares the power of the design it describes
//! with `report_power` of OpenROAD `26Q3-1510-g6cb3f2b704` after `read_spef
//! -coupling_reduction_factor 1.0`, the program run as an external black
//! box (`cargo test --test power_openroad`; the capture is
//! `tests/fixtures/report_power_openroad_spef.txt`; measured on an x86-64
//! Linux host with the container image of that build). The external program
//! loads a driven net with the sum of the records of its block, a coupling
//! capacitor at full value under that factor and not at all under `0.0`,
//! and a lumped block with its declared total; a declared total that
//! differs from the records does not change its result. Its switching and
//! internal power agree with this model for every instance and in total;
//! the largest relative difference of the capture is `8.2e-8`, the order of
//! the single precision round-off of the external program.

use std::collections::{BTreeMap, BTreeSet};
use std::fmt;

use crate::power::Netlist;

/// Largest accepted relative difference between the total declared on a
/// `*D_NET` record and the sum of the `*CAP` records of the block: the
/// rounding of a total printed with three significant digits, on top of
/// that of its records.
pub const CAPACITANCE_TOTAL_TOLERANCE: f64 = 1e-3;

/// Maximum number of unsupported constructs kept in [`Spef::unsupported`].
pub const MAX_UNSUPPORTED: usize = 32;

/// The units of a file, as multipliers to SI.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Units {
    /// Seconds per unit of time.
    pub time_s: f64,
    /// Farads per unit of capacitance.
    pub capacitance_f: f64,
    /// Ohms per unit of resistance.
    pub resistance_ohm: f64,
    /// Henries per unit of inductance.
    pub inductance_h: f64,
}

impl Default for Units {
    /// The units of a file that declares none.
    fn default() -> Self {
        Self {
            time_s: 1e-9,
            capacitance_f: 1e-12,
            resistance_ohm: 1.0,
            inductance_h: 1.0,
        }
    }
}

/// The header of a file.
#[derive(Debug, Clone, PartialEq)]
pub struct Header {
    /// The `*DESIGN` name.
    pub design: String,
    /// The version string of the `*SPEF` record.
    pub version: String,
    /// The `*DIVIDER` character.
    pub divider: char,
    /// The `*DELIMITER` character.
    pub delimiter: char,
    /// The left and the right `*BUS_DELIMITER` character.
    pub bus_delimiters: (char, char),
    /// The units of the file.
    pub units: Units,
}

/// A file: its header, its distributed nets and what it holds outside the
/// subset.
#[derive(Debug, Clone, PartialEq)]
pub struct Spef {
    /// The header.
    pub header: Header,
    /// The `*D_NET` blocks, in file order, distinct by resolved name.
    pub nets: Vec<Net>,
    /// Constructs outside the subset, in file order, at most
    /// [`MAX_UNSUPPORTED`].
    pub unsupported: Vec<Unsupported>,
    /// Constructs found beyond [`MAX_UNSUPPORTED`].
    pub unsupported_omitted: usize,
}

impl Spef {
    /// The block whose resolved name is `name`.
    pub fn net(&self, name: &str) -> Option<&Net> {
        self.nets.iter().find(|net| net.name == name)
    }
}

/// One `*D_NET` block.
#[derive(Debug, Clone, PartialEq)]
pub struct Net {
    /// The resolved name of the net.
    pub name: String,
    /// The line of the `*D_NET` record.
    pub line: usize,
    /// The total declared on the `*D_NET` record, in farads.
    pub declared_total_f: f64,
    /// The sum of the `*CAP` records in farads, or `None` for a lumped
    /// block without a `*CAP` section.
    pub summed_f: Option<f64>,
    /// The connections, in file order.
    pub connections: Vec<Connection>,
    /// The capacitors, in file order.
    pub capacitors: Vec<Capacitor>,
    /// The resistors, in file order.
    pub resistors: Vec<Resistor>,
}

impl Net {
    /// The wire capacitance in farads: the declared total of a lumped
    /// block, the sum of the records of a distributed one.
    pub fn wire_capacitance_f(&self) -> f64 {
        self.summed_f.unwrap_or(self.declared_total_f)
    }
}

/// What a connection joins the net to.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ConnectionKind {
    /// A port of the design, a `*P` record.
    Port,
    /// A pin of an instance, an `*I` record.
    InstancePin,
}

/// Which way a net goes through a connection.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Direction {
    /// Into the design or the instance: `I`.
    Input,
    /// Out of the design or the instance: `O`.
    Output,
    /// Both: `B`.
    InOut,
}

/// One connection of a `*CONN` section.
#[derive(Debug, Clone, PartialEq)]
pub struct Connection {
    /// The resolved name of the port or the pin.
    pub name: String,
    /// The port or the pin.
    pub kind: ConnectionKind,
    /// The direction of the net through it.
    pub direction: Direction,
    /// The line of the record.
    pub line: usize,
}

/// One capacitor of a `*CAP` section.
#[derive(Debug, Clone, PartialEq)]
pub struct Capacitor {
    /// The first node of the record.
    pub node: String,
    /// The second node, or `None` for a capacitor to ground.
    pub other: Option<String>,
    /// The capacitance in farads.
    pub capacitance_f: f64,
    /// The line of the record.
    pub line: usize,
}

/// One resistor of a `*RES` section.
#[derive(Debug, Clone, PartialEq)]
pub struct Resistor {
    /// One node of the resistor.
    pub from: String,
    /// The other node.
    pub to: String,
    /// The resistance in ohms.
    pub resistance_ohm: f64,
    /// The line of the record.
    pub line: usize,
}

/// A record the reader does not support.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum UnsupportedRecord {
    /// `*PORTS`: the ports of the design.
    Ports,
    /// `*POWER_NETS`: the nets that supply power.
    PowerNets,
    /// `*GROUND_NETS`: the nets that carry the reference.
    GroundNets,
    /// `*PHYSICAL_PORTS`: the ports with their placement.
    PhysicalPorts,
    /// `*DEFINE`: a named group of nodes.
    Define,
    /// `*PDEFINE`: a named group of placed pins.
    Pdefine,
    /// `*R_NET`: a reduced net block.
    RNet,
    /// `*D_PNET`: a distributed power net block.
    DPnet,
    /// `*R_PNET`: a reduced power net block.
    RPnet,
}

impl UnsupportedRecord {
    fn of(keyword: &str) -> Option<Self> {
        Some(match keyword {
            "*PORTS" => Self::Ports,
            "*POWER_NETS" => Self::PowerNets,
            "*GROUND_NETS" => Self::GroundNets,
            "*PHYSICAL_PORTS" => Self::PhysicalPorts,
            "*DEFINE" => Self::Define,
            "*PDEFINE" => Self::Pdefine,
            "*R_NET" => Self::RNet,
            "*D_PNET" => Self::DPnet,
            "*R_PNET" => Self::RPnet,
            _ => return None,
        })
    }

    fn is_net_block(self) -> bool {
        matches!(self, Self::RNet | Self::DPnet | Self::RPnet)
    }
}

impl fmt::Display for UnsupportedRecord {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Ports => "*PORTS",
            Self::PowerNets => "*POWER_NETS",
            Self::GroundNets => "*GROUND_NETS",
            Self::PhysicalPorts => "*PHYSICAL_PORTS",
            Self::Define => "*DEFINE",
            Self::Pdefine => "*PDEFINE",
            Self::RNet => "*R_NET",
            Self::DPnet => "*D_PNET",
            Self::RPnet => "*R_PNET",
        })
    }
}

/// A construct outside the subset.
#[derive(Debug, Clone, PartialEq)]
pub struct Unsupported {
    /// The record.
    pub record: UnsupportedRecord,
    /// The line of the record.
    pub line: usize,
    /// The net of a net block, by resolved name.
    pub net: Option<String>,
}

impl fmt::Display for Unsupported {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match &self.net {
            Some(net) => {
                write!(
                    f,
                    "{} block of net {net:?} at line {}",
                    self.record, self.line
                )
            }
            None => write!(f, "{} section at line {}", self.record, self.line),
        }
    }
}

/// Why no file was read. Every variant names the line of the record or of
/// the value at fault.
#[derive(Debug, Clone, PartialEq)]
pub enum Error {
    /// The first record is not `*SPEF`, or there is none.
    MissingSpef {
        /// The line of the first record, or of the end of the input.
        line: usize,
    },
    /// No `*DESIGN` record precedes the name map or the first net block.
    MissingDesign {
        /// The line where the record was expected.
        line: usize,
    },
    /// A record is none the reader knows.
    UnknownRecord {
        /// The line of the record.
        line: usize,
        /// The keyword of the record.
        record: String,
    },
    /// A record appears where another was expected: a section out of order
    /// or twice in a block, a record in the wrong section, or `*END` or a
    /// net block before the `*END` of an open block.
    UnexpectedRecord {
        /// The line of the record.
        line: usize,
        /// The keyword, or the first word, of the record.
        record: String,
        /// What the reader expected instead.
        expected: &'static str,
    },
    /// A record lacks a field, has one too many, or holds a malformed one.
    MalformedRecord {
        /// The line of the record.
        line: usize,
        /// What the reader expected instead.
        expected: &'static str,
    },
    /// A header record, or a quantity within it, is declared twice.
    DuplicateRecord {
        /// The line of the repeated declaration.
        line: usize,
        /// The keyword, or the quantity, declared twice.
        record: String,
    },
    /// A double-quoted string or a `/*` comment is never closed.
    Unterminated {
        /// The line of the opening quote or `/*`.
        line: usize,
    },
    /// A unit names no unit the reader accepts.
    UnknownUnit {
        /// The line of the unit.
        line: usize,
        /// The declared unit.
        text: String,
    },
    /// A number is not one or is not finite: a unit multiplier, a record
    /// index or a name-map index.
    InvalidNumber {
        /// The line of the number.
        line: usize,
        /// The offending text.
        text: String,
    },
    /// A capacitance is not a number, is negative or is not finite.
    InvalidCapacitance {
        /// The line of the value.
        line: usize,
        /// The offending text.
        text: String,
    },
    /// A resistance is not a number, is negative or is not finite.
    InvalidResistance {
        /// The line of the value.
        line: usize,
        /// The offending text.
        text: String,
    },
    /// A name references `*<index>` and the name map does not hold it.
    UnknownNameMapIndex {
        /// The line of the reference.
        line: usize,
        /// The index.
        index: usize,
    },
    /// Two name-map entries share an index.
    DuplicateNameMapIndex {
        /// The line of the repeated entry.
        line: usize,
        /// The index.
        index: usize,
    },
    /// Two net blocks resolve to the same name.
    DuplicateNet {
        /// The line of the second `*D_NET` record.
        line: usize,
        /// The resolved name.
        net: String,
    },
    /// The total declared on a `*D_NET` record differs from the sum of the
    /// `*CAP` records of its block by more than
    /// [`CAPACITANCE_TOTAL_TOLERANCE`] times the larger of the two.
    CapacitanceTotalMismatch {
        /// The line of the `*D_NET` record.
        line: usize,
        /// The resolved name of the net.
        net: String,
        /// The declared total in farads.
        declared_f: f64,
        /// The summed records in farads.
        summed_f: f64,
    },
    /// A net block is not closed by `*END` before the input ends.
    UnterminatedNet {
        /// The line of the record that opened the block.
        line: usize,
        /// The resolved name of the net.
        net: String,
    },
}

impl Error {
    /// Line of the input where the error was found.
    pub fn line(&self) -> usize {
        match self {
            Self::MissingSpef { line }
            | Self::MissingDesign { line }
            | Self::UnknownRecord { line, .. }
            | Self::UnexpectedRecord { line, .. }
            | Self::MalformedRecord { line, .. }
            | Self::DuplicateRecord { line, .. }
            | Self::Unterminated { line }
            | Self::UnknownUnit { line, .. }
            | Self::InvalidNumber { line, .. }
            | Self::InvalidCapacitance { line, .. }
            | Self::InvalidResistance { line, .. }
            | Self::UnknownNameMapIndex { line, .. }
            | Self::DuplicateNameMapIndex { line, .. }
            | Self::DuplicateNet { line, .. }
            | Self::CapacitanceTotalMismatch { line, .. }
            | Self::UnterminatedNet { line, .. } => *line,
        }
    }
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::MissingSpef { line } => write!(f, "no *SPEF record at line {line}"),
            Self::MissingDesign { line } => write!(f, "no *DESIGN record before line {line}"),
            Self::UnknownRecord { line, record } => {
                write!(f, "unknown record {record:?} at line {line}")
            }
            Self::UnexpectedRecord {
                line,
                record,
                expected,
            } => write!(
                f,
                "unexpected {record:?} at line {line}, expected {expected}"
            ),
            Self::MalformedRecord { line, expected } => {
                write!(f, "malformed record at line {line}, expected {expected}")
            }
            Self::DuplicateRecord { line, record } => {
                write!(f, "duplicate declaration of {record} at line {line}")
            }
            Self::Unterminated { line } => {
                write!(f, "unterminated string or comment at line {line}")
            }
            Self::UnknownUnit { line, text } => write!(f, "unknown unit {text:?} at line {line}"),
            Self::InvalidNumber { line, text } => {
                write!(f, "invalid number {text:?} at line {line}")
            }
            Self::InvalidCapacitance { line, text } => write!(
                f,
                "capacitance {text:?} at line {line} is not a finite number of at least zero"
            ),
            Self::InvalidResistance { line, text } => write!(
                f,
                "resistance {text:?} at line {line} is not a finite number of at least zero"
            ),
            Self::UnknownNameMapIndex { line, index } => {
                write!(
                    f,
                    "name map holds no entry {index} for the reference at line {line}"
                )
            }
            Self::DuplicateNameMapIndex { line, index } => {
                write!(f, "duplicate name map entry {index} at line {line}")
            }
            Self::DuplicateNet { line, net } => {
                write!(f, "duplicate net {net:?} at line {line}")
            }
            Self::CapacitanceTotalMismatch {
                line,
                net,
                declared_f,
                summed_f,
            } => write!(
                f,
                "net {net:?} at line {line} declares {declared_f} F where its records sum to \
                 {summed_f} F, beyond {CAPACITANCE_TOTAL_TOLERANCE} relative"
            ),
            Self::UnterminatedNet { line, net } => {
                write!(f, "net {net:?} opened at line {line} has no *END")
            }
        }
    }
}

impl std::error::Error for Error {}

/// A net of the netlist that the file does not describe.
#[derive(Debug, Clone, PartialEq)]
pub struct Unannotated {
    /// The net name.
    pub net: String,
    /// The wire capacitance in farads the net keeps.
    pub wire_capacitance_f: f64,
}

/// What [`annotate`] did, bounded by the limit its caller passed.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Annotation {
    /// Nets of the netlist whose wire capacitance was set from the file.
    pub annotated: usize,
    /// Nets of the netlist the file does not describe, in name order, at
    /// most `limit` of them.
    pub unannotated: Vec<Unannotated>,
    /// The number of unannotated nets, listed or not.
    pub unannotated_total: usize,
    /// Nets of the file the netlist does not hold, in name order, at most
    /// `limit` of them.
    pub spef_only: Vec<String>,
    /// The number of nets of the file the netlist does not hold, listed or
    /// not.
    pub spef_only_total: usize,
}

impl fmt::Display for Annotation {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "annotated {} nets", self.annotated)?;
        write!(f, "; unannotated ({}):", self.unannotated_total)?;
        if self.unannotated.is_empty() {
            f.write_str(" none listed")?;
        }
        for (index, net) in self.unannotated.iter().enumerate() {
            if index > 0 {
                f.write_str(",")?;
            }
            write!(f, " {} ({} F kept)", net.net, net.wire_capacitance_f)?;
        }
        write!(f, "; in the file only ({}):", self.spef_only_total)?;
        if self.spef_only.is_empty() {
            f.write_str(" none listed")?;
        }
        for (index, net) in self.spef_only.iter().enumerate() {
            if index > 0 {
                f.write_str(",")?;
            }
            write!(f, " {net}")?;
        }
        Ok(())
    }
}

/// Sets the wire capacitance of the nets of `netlist` that `spef`
/// describes, as [the module documents](self#annotation).
///
/// At most `limit` unannotated nets and `limit` nets of the file outside
/// the netlist are returned; the totals count them all.
pub fn annotate(spef: &Spef, netlist: &mut Netlist, limit: usize) -> Annotation {
    let by_name: BTreeMap<&str, f64> = spef
        .nets
        .iter()
        .map(|net| (net.name.as_str(), net.wire_capacitance_f()))
        .collect();
    let mut annotation = Annotation::default();
    let mut known: BTreeSet<&str> = BTreeSet::new();
    for net in &mut netlist.nets {
        known.insert(net.name.as_str());
        match by_name.get(net.name.as_str()) {
            Some(&capacitance_f) => {
                net.wire_capacitance_f = capacitance_f;
                annotation.annotated += 1;
            }
            None => annotation.unannotated.push(Unannotated {
                net: net.name.clone(),
                wire_capacitance_f: net.wire_capacitance_f,
            }),
        }
    }
    annotation.spef_only = spef
        .nets
        .iter()
        .filter(|net| !known.contains(net.name.as_str()))
        .map(|net| net.name.clone())
        .collect();
    annotation
        .unannotated
        .sort_unstable_by(|a, b| a.net.cmp(&b.net));
    annotation.spef_only.sort_unstable();
    annotation.unannotated_total = annotation.unannotated.len();
    annotation.spef_only_total = annotation.spef_only.len();
    annotation.unannotated.truncate(limit);
    annotation.spef_only.truncate(limit);
    annotation
}

/// Reads a file. Every value is SI and every name is resolved.
///
/// # Errors
///
/// The first defect in file order, as an [`Error`] at its line. Nothing is
/// returned for a file with a defect, whatever else it holds.
pub fn parse(src: &str) -> Result<Spef, Error> {
    let (records, eof_line) = records(src)?;
    let mut reader = Reader {
        records: &records,
        pos: 0,
        eof_line,
        header: Header {
            design: String::new(),
            version: String::new(),
            divider: '/',
            delimiter: ':',
            bus_delimiters: ('[', ']'),
            units: Units::default(),
        },
        name_map: BTreeMap::new(),
    };
    reader.header()?;
    reader.body()
}

/// One field of a record.
struct Word {
    text: String,
    line: usize,
}

/// One line of the input with its comments removed and its fields split.
struct Record {
    /// The line of the first field.
    line: usize,
    words: Vec<Word>,
}

impl Record {
    /// The keyword of the record: its first word.
    fn keyword(&self) -> &str {
        &self.words[0].text
    }

    /// The `N` fields after the keyword, or [`Error::MalformedRecord`] when
    /// there are fewer or more.
    fn fields<const N: usize>(&self, expected: &'static str) -> Result<&[Word; N], Error> {
        (self.words.len() == N + 1)
            .then(|| &self.words[1..])
            .and_then(|fields| fields.first_chunk::<N>())
            .ok_or(Error::MalformedRecord {
                line: self.line,
                expected,
            })
    }

    /// The one character of a field that must hold exactly one.
    fn character(word: &Word, expected: &'static str) -> Result<char, Error> {
        let mut chars = word.text.chars();
        match (chars.next(), chars.next()) {
            (Some(c), None) => Ok(c),
            _ => Err(Error::MalformedRecord {
                line: word.line,
                expected,
            }),
        }
    }
}

fn is_keyword(word: &str) -> bool {
    word.strip_prefix('*')
        .is_some_and(|rest| rest.starts_with(|c: char| !c.is_ascii_digit()))
}

/// The index of a name-map entry or of a capacitor or resistor record: a
/// run of digits, with a leading `*` or without.
fn index(word: &str) -> Option<usize> {
    let digits = word.strip_prefix('*').unwrap_or(word);
    (!digits.is_empty() && digits.bytes().all(|byte| byte.is_ascii_digit()))
        .then(|| digits.parse().ok())
        .flatten()
}

/// A finite number, or `None`.
fn number(text: &str) -> Option<f64> {
    text.parse::<f64>().ok().filter(|value| value.is_finite())
}

/// Splits `src` into records, tracking the line of every field. Returns
/// the records and the line after the last one.
fn records(src: &str) -> Result<(Vec<Record>, usize), Error> {
    let bytes = src.as_bytes();
    let mut i = if bytes.starts_with(&[0xEF, 0xBB, 0xBF]) {
        3
    } else {
        0
    };
    let mut line = 1;
    let mut records = Vec::new();
    let mut words: Vec<Word> = Vec::new();
    let mut record_line = 1;
    while i < bytes.len() {
        let byte = bytes[i];
        let comment = byte == b'/' && matches!(bytes.get(i + 1), Some(b'/') | Some(b'*'));
        if byte == b'\n' || byte.is_ascii_whitespace() || byte == b'"' || comment {
            if byte == b'\n' {
                if !words.is_empty() {
                    records.push(Record {
                        line: record_line,
                        words: std::mem::take(&mut words),
                    });
                }
                line += 1;
                i += 1;
            } else if byte.is_ascii_whitespace() {
                i += 1;
            } else if byte == b'"' {
                let start = line;
                let from = i + 1;
                i = from;
                while i < bytes.len() && bytes[i] != b'"' && bytes[i] != b'\n' {
                    i += 1;
                }
                if bytes.get(i) != Some(&b'"') {
                    return Err(Error::Unterminated { line: start });
                }
                words.push(Word {
                    text: src[from..i].to_owned(),
                    line: start,
                });
                i += 1;
            } else if bytes[i + 1] == b'/' {
                while i < bytes.len() && bytes[i] != b'\n' {
                    i += 1;
                }
            } else {
                let start = line;
                i += 2;
                loop {
                    match bytes.get(i) {
                        None => return Err(Error::Unterminated { line: start }),
                        Some(b'*') if bytes.get(i + 1) == Some(&b'/') => {
                            i += 2;
                            break;
                        }
                        Some(b'\n') => line += 1,
                        _ => {}
                    }
                    i += 1;
                }
            }
        } else {
            let start = line;
            let from = i;
            while i < bytes.len()
                && !bytes[i].is_ascii_whitespace()
                && bytes[i] != b'"'
                && !(bytes[i] == b'/' && matches!(bytes.get(i + 1), Some(b'/') | Some(b'*')))
            {
                i += 1;
            }
            words.push(Word {
                text: src[from..i].to_owned(),
                line: start,
            });
        }
        if words.len() == 1 {
            record_line = words[0].line;
        }
    }
    if !words.is_empty() {
        records.push(Record {
            line: record_line,
            words,
        });
    }
    Ok((records, line))
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Quantity {
    Time,
    Capacitance,
    Resistance,
    Inductance,
}

impl Quantity {
    fn of_record(keyword: &str) -> Option<Self> {
        Some(match keyword {
            "*T_UNIT" => Self::Time,
            "*C_UNIT" => Self::Capacitance,
            "*R_UNIT" => Self::Resistance,
            "*L_UNIT" => Self::Inductance,
            _ => return None,
        })
    }

    fn of(keyword: &str) -> Option<Self> {
        Some(match keyword {
            "TIME" => Self::Time,
            "CAP" => Self::Capacitance,
            "RES" => Self::Resistance,
            "IND" => Self::Inductance,
            _ => return None,
        })
    }

    fn record(self) -> &'static str {
        match self {
            Self::Time => "*T_UNIT",
            Self::Capacitance => "*C_UNIT",
            Self::Resistance => "*R_UNIT",
            Self::Inductance => "*L_UNIT",
        }
    }

    /// The SI value of `unit`, or `None` when the unit names no unit of
    /// the quantity.
    fn scale(self, unit: &str) -> Option<f64> {
        Some(match (self, unit) {
            (Self::Time, "PS") => 1e-12,
            (Self::Time, "NS") => 1e-9,
            (Self::Time, "US") => 1e-6,
            (Self::Capacitance, "FF") => 1e-15,
            (Self::Capacitance, "PF") => 1e-12,
            (Self::Resistance, "OHM") => 1.0,
            (Self::Resistance, "KOHM" | "KOH") => 1e3,
            (Self::Inductance, "HENRY") => 1.0,
            (Self::Inductance, "MH") => 1e-3,
            (Self::Inductance, "UH") => 1e-6,
            (Self::Inductance, "NH") => 1e-9,
            _ => return None,
        })
    }

    fn set(self, units: &mut Units, value: f64) {
        match self {
            Self::Time => units.time_s = value,
            Self::Capacitance => units.capacitance_f = value,
            Self::Resistance => units.resistance_ohm = value,
            Self::Inductance => units.inductance_h = value,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum Section {
    Start,
    Conn,
    Cap,
    Res,
}

impl Section {
    fn expected(self) -> &'static str {
        match self {
            Self::Start => "*CONN, *CAP, *RES or *END",
            Self::Conn => "*P, *I, *CAP, *RES or *END",
            Self::Cap => "a capacitor record, *RES or *END",
            Self::Res => "a resistor record or *END",
        }
    }
}

struct Reader<'a> {
    records: &'a [Record],
    pos: usize,
    eof_line: usize,
    header: Header,
    name_map: BTreeMap<usize, String>,
}

impl<'a> Reader<'a> {
    /// The header: the `*SPEF` record, then every header record up to the
    /// first record that is none.
    fn header(&mut self) -> Result<(), Error> {
        let records = self.records;
        let Some(first) = records.first() else {
            return Err(Error::MissingSpef {
                line: self.eof_line,
            });
        };
        if first.keyword() != "*SPEF" {
            return Err(Error::MissingSpef { line: first.line });
        }
        let [version] = first.fields::<1>("one version string after *SPEF")?;
        let mut design = None;
        let mut divider = None;
        let mut delimiter = None;
        let mut bus_delimiters = None;
        let mut units = Units::default();
        let mut declared = [false; 4];
        let mut pos = 1;
        while let Some(record) = records.get(pos) {
            let keyword = record.keyword();
            match keyword {
                "*DESIGN" => {
                    let [name] = record.fields::<1>("one design name after *DESIGN")?;
                    if design.is_some() {
                        return Err(Error::DuplicateRecord {
                            line: record.line,
                            record: keyword.to_owned(),
                        });
                    }
                    design = Some(name.text.clone());
                }
                "*DIVIDER" => {
                    let [word] = record.fields::<1>("one divider character after *DIVIDER")?;
                    if divider.is_some() {
                        return Err(Error::DuplicateRecord {
                            line: record.line,
                            record: keyword.to_owned(),
                        });
                    }
                    divider = Some(Record::character(word, "one divider character")?);
                }
                "*DELIMITER" => {
                    let [word] = record.fields::<1>("one delimiter character after *DELIMITER")?;
                    if delimiter.is_some() {
                        return Err(Error::DuplicateRecord {
                            line: record.line,
                            record: keyword.to_owned(),
                        });
                    }
                    delimiter = Some(Record::character(word, "one delimiter character")?);
                }
                "*BUS_DELIMITER" => {
                    let fields = &record.words[1..];
                    let pair = match fields {
                        [both] => {
                            let mut chars = both.text.chars();
                            match (chars.next(), chars.next(), chars.next()) {
                                (Some(left), Some(right), None) => (left, right),
                                _ => {
                                    return Err(Error::MalformedRecord {
                                        line: both.line,
                                        expected: "two bus delimiter characters",
                                    });
                                }
                            }
                        }
                        [left, right] => (
                            Record::character(left, "one left bus delimiter character")?,
                            Record::character(right, "one right bus delimiter character")?,
                        ),
                        _ => {
                            return Err(Error::MalformedRecord {
                                line: record.line,
                                expected: "two bus delimiter characters after *BUS_DELIMITER",
                            });
                        }
                    };
                    if bus_delimiters.is_some() {
                        return Err(Error::DuplicateRecord {
                            line: record.line,
                            record: keyword.to_owned(),
                        });
                    }
                    bus_delimiters = Some(pair);
                }
                "*T_UNIT" | "*C_UNIT" | "*R_UNIT" | "*L_UNIT" => {
                    let quantity = Quantity::of_record(keyword).expect("a unit record");
                    let [multiplier, unit] = record.fields::<2>("a multiplier and a unit")?;
                    if declared[quantity as usize] {
                        return Err(Error::DuplicateRecord {
                            line: record.line,
                            record: quantity.record().to_owned(),
                        });
                    }
                    let scale = quantity
                        .scale(&unit.text)
                        .ok_or_else(|| Error::UnknownUnit {
                            line: unit.line,
                            text: unit.text.clone(),
                        })?;
                    let factor = number(&multiplier.text).filter(|value| *value > 0.0);
                    let value = factor
                        .map(|factor| factor * scale)
                        .filter(|value| value.is_finite() && *value > 0.0)
                        .ok_or_else(|| Error::InvalidNumber {
                            line: multiplier.line,
                            text: multiplier.text.clone(),
                        })?;
                    quantity.set(&mut units, value);
                    declared[quantity as usize] = true;
                }
                "*UNITS" => {
                    let fields = &record.words[1..];
                    if fields.len() % 2 != 0 {
                        return Err(Error::MalformedRecord {
                            line: record.line,
                            expected: "pairs of a quantity and a unit after *UNITS",
                        });
                    }
                    for pair in fields.as_chunks::<2>().0 {
                        let quantity =
                            Quantity::of(&pair[0].text).ok_or_else(|| Error::MalformedRecord {
                                line: pair[0].line,
                                expected: "a quantity TIME, CAP, RES or IND",
                            })?;
                        if declared[quantity as usize] {
                            return Err(Error::DuplicateRecord {
                                line: pair[0].line,
                                record: quantity.record().to_owned(),
                            });
                        }
                        let scale =
                            quantity
                                .scale(&pair[1].text)
                                .ok_or_else(|| Error::UnknownUnit {
                                    line: pair[1].line,
                                    text: pair[1].text.clone(),
                                })?;
                        quantity.set(&mut units, scale);
                        declared[quantity as usize] = true;
                    }
                }
                "*DATE" | "*VENDOR" | "*PROGRAM" | "*VERSION" | "*DESIGN_FLOW" => {}
                _ => break,
            }
            pos += 1;
        }
        self.pos = pos;
        let line = records.get(pos).map_or(self.eof_line, |record| record.line);
        let design = design.ok_or(Error::MissingDesign { line })?;
        self.header.design = design;
        self.header.version = version.text.clone();
        self.header.divider = divider.unwrap_or('/');
        self.header.delimiter = delimiter.unwrap_or(':');
        self.header.bus_delimiters = bus_delimiters.unwrap_or(('[', ']'));
        self.header.units = units;
        Ok(())
    }

    /// The name a reference stands for, as the module documents.
    fn resolve(&self, word: &Word) -> Result<String, Error> {
        if word.text.is_empty() {
            return Err(Error::MalformedRecord {
                line: word.line,
                expected: "a nonempty name",
            });
        }
        let mut resolved = String::with_capacity(word.text.len());
        let mut rest = word.text.as_str();
        let mut component_start = true;
        while let Some(c) = rest.chars().next() {
            rest = &rest[c.len_utf8()..];
            if c == '*' && component_start {
                let digits = rest.bytes().take_while(u8::is_ascii_digit).count();
                let index = index(&rest[..digits]).ok_or(Error::MalformedRecord {
                    line: word.line,
                    expected: "a name-map reference *<index>",
                })?;
                let mapped = self
                    .name_map
                    .get(&index)
                    .ok_or(Error::UnknownNameMapIndex {
                        line: word.line,
                        index,
                    })?;
                rest = &rest[digits..];
                if let Some(next) = rest.chars().next() {
                    if ![
                        self.header.divider,
                        self.header.delimiter,
                        self.header.bus_delimiters.0,
                        '\\',
                    ]
                    .contains(&next)
                    {
                        return Err(Error::MalformedRecord {
                            line: word.line,
                            expected:
                                "a divider, delimiter, bus delimiter or escape after a name-map reference",
                        });
                    }
                }
                resolved.push_str(mapped);
            } else if c == '\\' {
                if let Some(literal) = rest.chars().next() {
                    resolved.push(literal);
                    rest = &rest[literal.len_utf8()..];
                }
                component_start = false;
            } else {
                resolved.push(c);
                component_start = c == self.header.divider || c == self.header.delimiter;
            }
        }
        Ok(resolved)
    }

    /// A capacitance in farads.
    fn capacitance(&self, word: &Word) -> Result<f64, Error> {
        scaled(word, self.header.units.capacitance_f).ok_or_else(|| Error::InvalidCapacitance {
            line: word.line,
            text: word.text.clone(),
        })
    }

    /// A resistance in ohms.
    fn resistance(&self, word: &Word) -> Result<f64, Error> {
        scaled(word, self.header.units.resistance_ohm).ok_or_else(|| Error::InvalidResistance {
            line: word.line,
            text: word.text.clone(),
        })
    }

    /// The name map, the net blocks and the constructs outside the subset.
    fn body(&mut self) -> Result<Spef, Error> {
        let records = self.records;
        let mut nets = Vec::new();
        let mut names: BTreeSet<String> = BTreeSet::new();
        let mut unsupported: Vec<Unsupported> = Vec::new();
        let mut unsupported_omitted = 0;
        while let Some(record) = records.get(self.pos) {
            let keyword = record.keyword();
            match UnsupportedRecord::of(keyword) {
                Some(kind) if kind.is_net_block() => {
                    let Some(name) = record.words.get(1) else {
                        return Err(Error::MalformedRecord {
                            line: record.line,
                            expected: "a net name after the block keyword",
                        });
                    };
                    let name = self.resolve(name)?;
                    self.pos += 1;
                    self.skip_block(record.line, &name)?;
                    keep(
                        &mut unsupported,
                        &mut unsupported_omitted,
                        Unsupported {
                            record: kind,
                            line: record.line,
                            net: Some(name),
                        },
                    );
                }
                Some(kind) => {
                    record.fields::<0>("no field after the section keyword")?;
                    self.pos += 1;
                    while records
                        .get(self.pos)
                        .is_some_and(|record| !is_keyword(record.keyword()))
                    {
                        self.pos += 1;
                    }
                    keep(
                        &mut unsupported,
                        &mut unsupported_omitted,
                        Unsupported {
                            record: kind,
                            line: record.line,
                            net: None,
                        },
                    );
                }
                None => match keyword {
                    "*NAME_MAP" => {
                        record.fields::<0>("no field after *NAME_MAP")?;
                        self.pos += 1;
                        while let Some(entry) = records.get(self.pos) {
                            if is_keyword(entry.keyword()) {
                                break;
                            }
                            let index = index(entry.keyword()).ok_or(Error::MalformedRecord {
                                line: entry.line,
                                expected: "a name-map index and a name",
                            })?;
                            let [name] = entry.fields::<1>("one name after a name-map index")?;
                            let name = self.resolve(name)?;
                            if self.name_map.insert(index, name).is_some() {
                                return Err(Error::DuplicateNameMapIndex {
                                    line: entry.line,
                                    index,
                                });
                            }
                            self.pos += 1;
                        }
                    }
                    "*D_NET" => {
                        let net = self.d_net(&mut names)?;
                        nets.push(net);
                    }
                    "*END" => {
                        return Err(Error::UnexpectedRecord {
                            line: record.line,
                            record: keyword.to_owned(),
                            expected: "a net block or a design section",
                        });
                    }
                    _ => {
                        return Err(Error::UnknownRecord {
                            line: record.line,
                            record: keyword.to_owned(),
                        });
                    }
                },
            }
        }
        Ok(Spef {
            header: self.header.clone(),
            nets,
            unsupported,
            unsupported_omitted,
        })
    }

    /// Steps over the records of an unsupported net block up to and
    /// including its `*END`.
    fn skip_block(&mut self, open_line: usize, net: &str) -> Result<(), Error> {
        while let Some(record) = self.records.get(self.pos) {
            match record.keyword() {
                "*END" => {
                    self.pos += 1;
                    return Ok(());
                }
                "*D_NET" | "*R_NET" | "*D_PNET" | "*R_PNET" => {
                    return Err(Error::UnexpectedRecord {
                        line: record.line,
                        record: record.keyword().to_owned(),
                        expected: "*END before the next block",
                    });
                }
                _ => self.pos += 1,
            }
        }
        Err(Error::UnterminatedNet {
            line: open_line,
            net: net.to_owned(),
        })
    }

    /// One `*D_NET` block, from its `*D_NET` record through its `*END`.
    fn d_net(&mut self, names: &mut BTreeSet<String>) -> Result<Net, Error> {
        let records = self.records;
        let record = &records[self.pos];
        let [name, total] =
            record.fields::<2>("a net name and a total capacitance after *D_NET")?;
        let name = self.resolve(name)?;
        if !names.insert(name.clone()) {
            return Err(Error::DuplicateNet {
                line: record.line,
                net: name,
            });
        }
        let mut net = Net {
            name,
            line: record.line,
            declared_total_f: self.capacitance(total)?,
            summed_f: None,
            connections: Vec::new(),
            capacitors: Vec::new(),
            resistors: Vec::new(),
        };
        let mut section = Section::Start;
        self.pos += 1;
        while let Some(record) = records.get(self.pos) {
            let keyword = record.keyword();
            match keyword {
                "*CONN" | "*CAP" | "*RES" => {
                    record.fields::<0>("no field after the section keyword")?;
                    let next = match keyword {
                        "*CONN" => Section::Conn,
                        "*CAP" => Section::Cap,
                        _ => Section::Res,
                    };
                    if next <= section {
                        return Err(Error::UnexpectedRecord {
                            line: record.line,
                            record: keyword.to_owned(),
                            expected: "the sections in the order *CONN, *CAP, *RES, each once",
                        });
                    }
                    section = next;
                }
                "*END" => {
                    record.fields::<0>("no field after *END")?;
                    self.pos += 1;
                    if let Some(summed_f) = net.summed_f {
                        let declared_f = net.declared_total_f;
                        if !summed_f.is_finite()
                            || (declared_f - summed_f).abs()
                                > CAPACITANCE_TOTAL_TOLERANCE * declared_f.max(summed_f)
                        {
                            return Err(Error::CapacitanceTotalMismatch {
                                line: net.line,
                                net: net.name,
                                declared_f,
                                summed_f,
                            });
                        }
                    }
                    return Ok(net);
                }
                "*P" | "*I" if section == Section::Conn => {
                    let kind = if keyword == "*P" {
                        ConnectionKind::Port
                    } else {
                        ConnectionKind::InstancePin
                    };
                    let [name, direction, ..] = &record.words[1..] else {
                        return Err(Error::MalformedRecord {
                            line: record.line,
                            expected:
                                "a pin name and a direction I, O or B after the connection keyword",
                        });
                    };
                    let name = self.resolve(name)?;
                    let direction = match direction.text.as_str() {
                        "I" => Direction::Input,
                        "O" => Direction::Output,
                        "B" => Direction::InOut,
                        _ => {
                            return Err(Error::MalformedRecord {
                                line: direction.line,
                                expected: "a direction I, O or B",
                            });
                        }
                    };
                    net.connections.push(Connection {
                        name,
                        kind,
                        direction,
                        line: record.line,
                    });
                }
                _ if section == Section::Cap && index(keyword).is_some() => {
                    let (node, other, value) = match &record.words[1..] {
                        [node, value] => (node, None, value),
                        [node, other, value] => (node, Some(other), value),
                        _ => {
                            return Err(Error::MalformedRecord {
                                line: record.line,
                                expected: "one or two nodes and a capacitance",
                            });
                        }
                    };
                    let capacitance_f = self.capacitance(value)?;
                    net.capacitors.push(Capacitor {
                        node: self.resolve(node)?,
                        other: other.map(|other| self.resolve(other)).transpose()?,
                        capacitance_f,
                        line: record.line,
                    });
                    net.summed_f = Some(net.summed_f.unwrap_or(0.0) + capacitance_f);
                }
                _ if section == Section::Res && index(keyword).is_some() => {
                    let [from, to, value] = record.fields::<3>("two nodes and a resistance")?;
                    net.resistors.push(Resistor {
                        from: self.resolve(from)?,
                        to: self.resolve(to)?,
                        resistance_ohm: self.resistance(value)?,
                        line: record.line,
                    });
                }
                _ => {
                    return Err(Error::UnexpectedRecord {
                        line: record.line,
                        record: keyword.to_owned(),
                        expected: section.expected(),
                    });
                }
            }
            self.pos += 1;
        }
        Err(Error::UnterminatedNet {
            line: net.line,
            net: net.name,
        })
    }
}

/// `number * scale`, or `None` unless the product is finite and of at least
/// zero.
fn scaled(word: &Word, scale: f64) -> Option<f64> {
    number(&word.text)
        .map(|value| value * scale)
        .filter(|value| value.is_finite() && *value >= 0.0)
}

/// Keeps at most [`MAX_UNSUPPORTED`] constructs and counts the rest.
fn keep(unsupported: &mut Vec<Unsupported>, omitted: &mut usize, item: Unsupported) {
    if unsupported.len() < MAX_UNSUPPORTED {
        unsupported.push(item);
    } else {
        *omitted += 1;
    }
}
