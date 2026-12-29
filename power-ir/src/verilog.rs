//! Reader of one mapped, structural Verilog module into a [`Netlist`] for
//! [`power::analyze`](crate::power::analyze).
//!
//! # Syntax
//!
//! The text is parsed by [`chronos::netlist::parse`] of the sibling
//! `chronos` (MIT), pinned by revision in `Cargo.toml`; its own linker and
//! Liberty model are not used. It reads the structural subset of IEEE 1364:
//! one `module`, scalar and vector `input`, `output`, `inout` and `wire`
//! declarations, instances with named connections, bit and part selects,
//! concatenations in `assign`, constants, `assign`, escaped identifiers,
//! comments and `` `timescale ``. Anything else, including attributes
//! `(* ... *)`, parameters, positional connections, behavioural statements
//! and a concatenation on a pin, is an [`Error`] with a line and a column;
//! no statement is skipped. With Yosys, flatten the design and write it with
//! `write_verilog -noattr`.
//!
//! The file holds exactly one module, so a hierarchical netlist is refused.
//!
//! # Cells and pins
//!
//! Every instance names a cell of the [`Library`] and every connection a `pin`
//! or `pg_pin` the cell declares, open connections `.A()` included. A pin of
//! `direction : input` becomes a [`PinRole::Receiver`] and one of `output` a
//! [`PinRole::Driver`]. `inout`, `internal` and a missing direction are
//! errors. The Liberty reader does not list the pins of `bus` or `bundle`
//! groups, so a connection to one is an unknown pin. Every pin is one bit
//! wide.
//!
//! # Power and ground
//!
//! A connection of a `pg_pin`, as in a powered netlist, is a [`PgBinding`] of
//! [`Design::pg_bindings`], which names the rail net its node has under the
//! rules of [Aliases](#aliases). It is not part of the signal model: it is not
//! in [`Instance::pins`], and a node a `pg_pin` is connected to is in neither
//! [`Netlist::nets`] nor [`Design::aliases`]. A node cannot be on both a `pin`
//! and a `pg_pin`, and a constant written on a `pg_pin` names no rail; both
//! are errors. An omitted or open connection makes no binding. A declared
//! rail that no `pg_pin` is connected to is an ordinary net.
//!
//! # Names
//!
//! An instance keeps its name and a scalar net its name; bit `i` of a vector
//! is the net `name[i]` with its declared index. An escaped identifier is
//! its text without the leading backslash and the terminating blank, so
//! `\u1/n ` is `u1/n`. An escaped name that spells a vector bit, `\a[0] `
//! beside `wire [0:0] a`, is [`ErrorKind::NameCollision`].
//!
//! Against the annotators:
//!
//! - [`crate::spef`] also removes its escaping backslashes, so SPEF
//!   `u1\/n` or `a\[0\]` matches these names exactly.
//! - [`crate::wavequery`] matches a waveform name written without a
//!   backslash as it documents: `.` and `[n]` in an escaped name match, but
//!   a `/` is read as `.`, so such a signal is listed in
//!   [`Annotation::unmatched`](crate::wavequery::Annotation::unmatched). A
//!   waveform name that keeps the backslash is
//!   [`AmbiguousName`](crate::wavequery::Error::AmbiguousName). Both are
//!   resolved with [`Options::signal_map`](crate::wavequery::Options::signal_map).
//!
//! # Aliases
//!
//! The bits an `assign` joins are one electrical node and one [`Net`]. Its
//! name is the byte-wise smallest name among its port bits, or among all its
//! bits when none is a port. [`Design::aliases`] maps every other name of a
//! node to the name of its net. The annotators match net names only: SPEF
//! data under an alias is listed in
//! [`Annotation::spef_only`](crate::spef::Annotation::spef_only) and activity
//! under an alias in
//! [`Annotation::unmatched`](crate::wavequery::Annotation::unmatched).
//! An alias can be applied to activity through `signal_map` with the name
//! [`Design::aliases`] gives.
//!
//! The two sides of an `assign` have the same width; nothing is truncated or
//! extended. A name a connection or the left side of an `assign` uses without
//! declaring it is an implicit scalar net, as the language has it.
//!
//! # Constants
//!
//! A node assigned `0` or `1` has no transitions and static probability 0
//! or 1, so it never takes the default activity. A constant written on a pin,
//! `.A(1'b0)`, connects it to one shared net named `1'b0` or `1'b1`. `x` and
//! `z` bits are refused, as is a constant node with an output pin on it.
//!
//! # Values Verilog does not carry
//!
//! The caller gives the supply voltage, the default activity and one initial
//! slew and wire capacitance for every net in [`Options`]. Per-net values are
//! then set on [`Design::netlist`], whose fields are public, directly or
//! with [`crate::spef::annotate`] and [`crate::wavequery::annotate`].

use std::collections::{BTreeMap, HashMap, HashSet};
use std::fmt;

use chronos::netlist::{parse, Constant, Module, NetRef, Range, Select, Value};

use crate::liberty::{Direction, Library};
use crate::power::{Activity, Connection, Instance, Net, Netlist, PinRole};

/// Maximum number of net bits the declarations of a module may state.
pub const MAX_NET_BITS: usize = 1 << 22;

/// The values of a [`Netlist`] that a Verilog file does not state.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Options {
    /// [`Netlist::supply_v`], in volts.
    pub supply_v: f64,
    /// [`Netlist::default_activity`].
    pub default_activity: Activity,
    /// Initial [`Net::slew_s`] of every net, in seconds.
    pub slew_s: f64,
    /// Initial [`Net::wire_capacitance_f`] of every net, in farads.
    pub wire_capacitance_f: f64,
}

/// A power or ground pin of an instance connected to a rail.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PgBinding {
    /// Instance name.
    pub instance: String,
    /// Name of the cell's `pg_pin`.
    pub pin: String,
    /// Name of the rail net, resolved through `assign`.
    pub net: String,
}

/// A module read by [`read`].
#[derive(Debug, Clone, PartialEq)]
pub struct Design {
    /// Module name.
    pub module: String,
    /// Instances in source order; nets in declaration order, ports first.
    /// Holds the signal pins and nets only.
    pub netlist: Netlist,
    /// The `pg_pin` connections, by instance and then by connection, both in
    /// source order.
    pub pg_bindings: Vec<PgBinding>,
    /// Every name `assign` joined to a net under another name, with the name
    /// of that net.
    pub aliases: BTreeMap<String, String>,
}

/// The first defect of a file, and where it is.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Error {
    /// Line, from 1.
    pub line: usize,
    /// Column, from 1.
    pub column: usize,
    /// What is wrong.
    pub kind: ErrorKind,
}

/// What is wrong with a file.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ErrorKind {
    /// Text outside the supported syntax, or a conflicting declaration.
    Syntax(String),
    /// The file holds more than one module.
    MultipleModules,
    /// The declarations state more than [`MAX_NET_BITS`] bits.
    TooManyNetBits,
    /// Two different nets would have this name.
    NameCollision(String),
    /// A name used where only a declared net can be, or selected from
    /// without a declaration.
    UndeclaredNet(String),
    /// A select of a scalar, outside the declared range or running against it.
    InvalidSelect(String),
    /// The sides of an `assign`, or a pin and its connection, differ in width.
    WidthMismatch { expected: usize, found: usize },
    /// A constant with an `x` or `z` bit.
    UnknownConstant,
    /// The cell of an instance is not in the library.
    UnknownCell(String),
    /// The cell does not declare the pin.
    UnknownPin { cell: String, pin: String },
    /// The pin is neither `input` nor `output` in the library.
    PinDirection { cell: String, pin: String },
    /// An instance connects a pin twice.
    DuplicatePin { instance: String, pin: String },
    /// An `assign` drives an input port.
    AssignedInput(String),
    /// An output pin drives the node of an input port.
    DrivenInput(String),
    /// A node is assigned both `0` and `1`.
    ConflictingConstants(String),
    /// An output pin drives a constant.
    DrivenConstant(String),
    /// A constant is written on a `pg_pin`.
    ConstantPgPin { instance: String, pin: String },
    /// This connection puts a `pin` and a `pg_pin` on one node.
    SignalPgConflict {
        instance: String,
        pin: String,
        net: String,
    },
}

impl fmt::Display for ErrorKind {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Syntax(message) => f.write_str(message),
            Self::MultipleModules => f.write_str("more than one module; flatten the design first"),
            Self::TooManyNetBits => write!(f, "more than {MAX_NET_BITS} net bits"),
            Self::NameCollision(name) => write!(f, "two different nets are named {name:?}"),
            Self::UndeclaredNet(name) => write!(f, "net {name:?} is not declared"),
            Self::InvalidSelect(name) => write!(f, "invalid select of net {name:?}"),
            Self::WidthMismatch { expected, found } => {
                write!(f, "expected {expected} bits, found {found}")
            }
            Self::UnknownConstant => f.write_str("constants with x or z bits are not supported"),
            Self::UnknownCell(cell) => write!(f, "cell {cell:?} is not in the library"),
            Self::UnknownPin { cell, pin } => write!(f, "cell {cell:?} declares no pin {pin:?}"),
            Self::PinDirection { cell, pin } => write!(
                f,
                "pin {pin:?} of cell {cell:?} is neither input nor output"
            ),
            Self::DuplicatePin { instance, pin } => {
                write!(f, "instance {instance:?} connects pin {pin:?} twice")
            }
            Self::AssignedInput(net) => write!(f, "assign drives input port net {net:?}"),
            Self::DrivenInput(net) => write!(f, "an output pin drives input port net {net:?}"),
            Self::ConflictingConstants(net) => write!(f, "net {net:?} is tied to both 0 and 1"),
            Self::DrivenConstant(net) => write!(f, "an output pin drives constant net {net:?}"),
            Self::ConstantPgPin { instance, pin } => write!(
                f,
                "instance {instance:?} ties power or ground pin {pin:?} to a constant"
            ),
            Self::SignalPgConflict { instance, pin, net } => write!(
                f,
                "pin {pin:?} of instance {instance:?} puts net {net:?} on both \
                 a signal pin and a power or ground pin"
            ),
        }
    }
}

impl fmt::Display for Error {
    /// `line:column: message`.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}:{}: {}", self.line, self.column, self.kind)
    }
}

impl std::error::Error for Error {}

/// A position in the file, as `(line, column)`.
type At = (usize, usize);

fn error((line, column): At, kind: ErrorKind) -> Error {
    Error { line, column, kind }
}

macro_rules! at {
    ($span:expr) => {
        ($span.start.line, $span.start.col)
    };
}

/// One declared or implicit net bit.
struct BitNet {
    name: String,
    port: bool,
    input: bool,
}

/// One bit of a connection or of a side of an assignment.
#[derive(Clone, Copy)]
enum Bit {
    Net(usize),
    Const(bool),
}

#[derive(Default)]
struct Nets<'a> {
    bits: Vec<BitNet>,
    by_name: HashMap<String, usize>,
    /// Declared name to its first bit and range.
    declared: HashMap<&'a str, (usize, Option<Range>)>,
    /// Union-find parent of every bit.
    parent: Vec<usize>,
}

impl<'a> Nets<'a> {
    fn declare(
        &mut self,
        name: &'a str,
        range: Option<Range>,
        port: Option<chronos::netlist::Direction>,
        at: At,
    ) -> Result<(), Error> {
        let first = self.bits.len();
        let width = range.map_or(1, Range::width);
        if width > (MAX_NET_BITS - first) as u128 {
            return Err(error(at, ErrorKind::TooManyNetBits));
        }
        for offset in 0..width as i64 {
            let bit_name = match range {
                None => name.to_owned(),
                Some(range) => {
                    let step = if range.msb >= range.lsb { -1 } else { 1 };
                    format!("{name}[{}]", range.msb + step * offset)
                }
            };
            let id = self.bits.len();
            if self.by_name.insert(bit_name.clone(), id).is_some() {
                return Err(error(at, ErrorKind::NameCollision(bit_name)));
            }
            self.bits.push(BitNet {
                name: bit_name,
                port: port.is_some(),
                input: port == Some(chronos::netlist::Direction::Input),
            });
            self.parent.push(id);
        }
        self.declared.insert(name, (first, range));
        Ok(())
    }

    /// Declares an undeclared plain name as an implicit scalar net.
    fn implicit(&mut self, reference: &NetRef<'a>) -> Result<(), Error> {
        if reference.select == Select::Whole && !self.declared.contains_key(reference.name) {
            self.declare(reference.name, None, None, at!(reference.name_span))?;
        }
        Ok(())
    }

    /// The bits a reference names, from its left to its right.
    fn resolve(&self, reference: &NetRef<'a>, bits: &mut Vec<Bit>) -> Result<(), Error> {
        let at = at!(reference.name_span);
        let &(first, range) = self
            .declared
            .get(reference.name)
            .ok_or_else(|| error(at, ErrorKind::UndeclaredNet(reference.name.into())))?;
        let invalid = || error(at, ErrorKind::InvalidSelect(reference.name.into()));
        let position = |index: i64| {
            range
                .filter(|range| range.contains(index))
                .map(|range| first + range.msb.abs_diff(index) as usize)
                .ok_or_else(invalid)
        };
        let (left, right) = match reference.select {
            Select::Whole => (first, first + range.map_or(1, Range::width) as usize - 1),
            Select::Bit(index) => (position(index)?, position(index)?),
            Select::Part(part) => (position(part.msb)?, position(part.lsb)?),
        };
        if left > right {
            return Err(invalid());
        }
        bits.extend((left..=right).map(Bit::Net));
        Ok(())
    }

    fn value(&self, value: &Value<'a>, bits: &mut Vec<Bit>) -> Result<(), Error> {
        match value {
            Value::Net(reference) => self.resolve(reference, bits),
            Value::Const(constant) => constant_bits(constant, bits),
            Value::Concat(parts) => parts.iter().try_for_each(|part| self.value(part, bits)),
        }
    }

    fn root(&mut self, mut id: usize) -> usize {
        while self.parent[id] != id {
            self.parent[id] = self.parent[self.parent[id]];
            id = self.parent[id];
        }
        id
    }
}

fn constant_bits(constant: &Constant, bits: &mut Vec<Bit>) -> Result<(), Error> {
    if constant.is_unknown() {
        return Err(error(at!(constant.span), ErrorKind::UnknownConstant));
    }
    bits.extend(
        (0..constant.width)
            .rev()
            .map(|index| Bit::Const((constant.value >> index) & 1 == 1)),
    );
    Ok(())
}

/// The names [`Value`] refers to.
fn references<'s, 'a>(value: &'s Value<'a>, into: &mut Vec<&'s NetRef<'a>>) {
    match value {
        Value::Net(reference) => into.push(reference),
        Value::Const(_) => {}
        Value::Concat(parts) => parts.iter().for_each(|part| references(part, into)),
    }
}

/// Reads the one module of `src` with the cells of `library`.
///
/// # Errors
///
/// The first defect found, as an [`Error`] at its line and column.
pub fn read(src: &str, library: &Library, options: &Options) -> Result<Design, Error> {
    let parsed = parse(src).map_err(|e| error(at!(e.span), ErrorKind::Syntax(e.message)))?;
    if let Some(second) = parsed.modules.get(1) {
        return Err(error(at!(second.name_span), ErrorKind::MultipleModules));
    }
    // `parse` fails on a file without a module.
    elaborate(&parsed.modules[0], library, options)
}

fn elaborate(module: &Module<'_>, library: &Library, options: &Options) -> Result<Design, Error> {
    let mut nets = Nets::default();
    for port in &module.ports {
        nets.declare(
            port.name,
            port.range,
            Some(port.direction),
            at!(port.name_span),
        )?;
    }
    for wire in &module.nets {
        // The parser has checked that a port's `wire` repeats its range.
        if !nets.declared.contains_key(wire.name) {
            nets.declare(wire.name, wire.range, None, at!(wire.name_span))?;
        }
    }

    let mut used = Vec::new();
    for assign in &module.assigns {
        used.extend(&assign.lhs);
    }
    for instance in &module.instances {
        for value in instance.connections.iter().filter_map(|c| c.value.as_ref()) {
            references(value, &mut used);
        }
    }
    for reference in used {
        nets.implicit(reference)?;
    }

    let mut ties = Vec::new();
    for assign in &module.assigns {
        let (mut lhs, mut rhs) = (Vec::new(), Vec::new());
        for reference in &assign.lhs {
            nets.resolve(reference, &mut lhs)?;
        }
        nets.value(&assign.rhs, &mut rhs)?;
        if lhs.len() != rhs.len() {
            return Err(error(
                at!(assign.span),
                ErrorKind::WidthMismatch {
                    expected: lhs.len(),
                    found: rhs.len(),
                },
            ));
        }
        for (left, right) in lhs.into_iter().zip(rhs) {
            // `resolve` yields nets only.
            let Bit::Net(left) = left else { continue };
            if nets.bits[left].input {
                return Err(error(
                    at!(assign.span),
                    ErrorKind::AssignedInput(nets.bits[left].name.clone()),
                ));
            }
            match right {
                Bit::Net(right) => {
                    let (left, right) = (nets.root(left), nets.root(right));
                    nets.parent[left] = right;
                }
                Bit::Const(high) => ties.push((left, high, at!(assign.span))),
            }
        }
    }

    // The name of every node, indexed by its root.
    let roots: Vec<usize> = (0..nets.bits.len()).map(|id| nets.root(id)).collect();
    let mut canonical: Vec<usize> = (0..nets.bits.len()).collect();
    let mut input = vec![false; nets.bits.len()];
    let key = |id: usize| (!nets.bits[id].port, &nets.bits[id].name);
    for (id, &root) in roots.iter().enumerate() {
        if key(id) < key(canonical[root]) {
            canonical[root] = id;
        }
        input[root] |= nets.bits[id].input;
    }
    let name_of = |id: usize| &nets.bits[canonical[roots[id]]].name;

    let mut constant = vec![None; nets.bits.len()];
    for (id, high, at) in ties {
        if constant[roots[id]].replace(high).is_some_and(|h| h != high) {
            return Err(error(
                at,
                ErrorKind::ConflictingConstants(name_of(id).clone()),
            ));
        }
    }

    let cells: HashMap<&str, _> = library.cells.iter().map(|c| (c.name.as_str(), c)).collect();
    let mut literals = [false; 2];
    let mut instances = Vec::with_capacity(module.instances.len());
    let mut pg_bindings = Vec::new();
    // Per node root, whether the pins on it are `pg_pin`s.
    let mut on_pg: Vec<Option<bool>> = vec![None; nets.bits.len()];
    for instance in &module.instances {
        let cell = cells.get(instance.cell).ok_or_else(|| {
            error(
                at!(instance.cell_span),
                ErrorKind::UnknownCell(instance.cell.into()),
            )
        })?;
        let directions: HashMap<&str, _> = cell
            .pins
            .iter()
            .map(|pin| (pin.name.as_str(), pin.direction))
            .collect();
        let mut seen = HashSet::new();
        let mut pins = Vec::new();
        for connection in &instance.connections {
            let at = at!(connection.pin_span);
            let pin = || connection.pin.to_owned();
            let cell_name = || instance.cell.to_owned();
            // `None` for a `pg_pin`.
            let role = match directions.get(connection.pin) {
                Some(Some(Direction::Input)) => Some(PinRole::Receiver),
                Some(Some(Direction::Output)) => Some(PinRole::Driver),
                Some(_) => {
                    return Err(error(
                        at,
                        ErrorKind::PinDirection {
                            cell: cell_name(),
                            pin: pin(),
                        },
                    ))
                }
                None if cell.pg_pin(connection.pin).is_some() => None,
                None => {
                    return Err(error(
                        at,
                        ErrorKind::UnknownPin {
                            cell: cell_name(),
                            pin: pin(),
                        },
                    ))
                }
            };
            if !seen.insert(connection.pin) {
                return Err(error(
                    at,
                    ErrorKind::DuplicatePin {
                        instance: instance.name.into(),
                        pin: pin(),
                    },
                ));
            }
            let Some(value) = &connection.value else {
                continue;
            };
            let mut bits = Vec::new();
            nets.value(value, &mut bits)?;
            let &[bit] = bits.as_slice() else {
                return Err(error(
                    at,
                    ErrorKind::WidthMismatch {
                        expected: 1,
                        found: bits.len(),
                    },
                ));
            };
            if let Bit::Net(id) = bit {
                let is_pg = role.is_none();
                if on_pg[roots[id]].replace(is_pg).is_some_and(|p| p != is_pg) {
                    return Err(error(
                        at,
                        ErrorKind::SignalPgConflict {
                            instance: instance.name.into(),
                            pin: pin(),
                            net: name_of(id).clone(),
                        },
                    ));
                }
            }
            let Some(role) = role else {
                let Bit::Net(id) = bit else {
                    return Err(error(
                        at,
                        ErrorKind::ConstantPgPin {
                            instance: instance.name.into(),
                            pin: pin(),
                        },
                    ));
                };
                pg_bindings.push(PgBinding {
                    instance: instance.name.into(),
                    pin: pin(),
                    net: name_of(id).clone(),
                });
                continue;
            };
            let net = match bit {
                Bit::Net(id) => {
                    if role == PinRole::Driver {
                        let name = || name_of(id).clone();
                        if input[roots[id]] {
                            return Err(error(at, ErrorKind::DrivenInput(name())));
                        }
                        if constant[roots[id]].is_some() {
                            return Err(error(at, ErrorKind::DrivenConstant(name())));
                        }
                    }
                    name_of(id).clone()
                }
                Bit::Const(high) => {
                    let name = literal_name(high);
                    if nets.by_name.contains_key(name) {
                        return Err(error(at, ErrorKind::NameCollision(name.into())));
                    }
                    if role == PinRole::Driver {
                        return Err(error(at, ErrorKind::DrivenConstant(name.into())));
                    }
                    literals[usize::from(high)] = true;
                    name.to_owned()
                }
            };
            pins.push(Connection {
                pin: pin(),
                net,
                role,
            });
        }
        instances.push(Instance {
            name: instance.name.into(),
            cell: instance.cell.into(),
            pins,
        });
    }

    let net = |name: &str, constant: Option<bool>| Net {
        name: name.into(),
        wire_capacitance_f: options.wire_capacitance_f,
        slew_s: options.slew_s,
        activity: constant.map(|high| Activity::Edges {
            rise_per_s: 0.0,
            fall_per_s: 0.0,
            static_probability: if high { 1.0 } else { 0.0 },
        }),
    };
    let mut design_nets = Vec::new();
    let mut aliases = BTreeMap::new();
    let mut emitted = vec![false; nets.bits.len()];
    for (id, bit) in nets.bits.iter().enumerate() {
        let root = roots[id];
        if on_pg[root] == Some(true) {
            continue;
        }
        if !std::mem::replace(&mut emitted[root], true) {
            design_nets.push(net(name_of(id), constant[root]));
        }
        if id != canonical[root] {
            aliases.insert(bit.name.clone(), name_of(id).clone());
        }
    }
    for high in [false, true] {
        if literals[usize::from(high)] {
            design_nets.push(net(literal_name(high), Some(high)));
        }
    }

    Ok(Design {
        module: module.name.into(),
        netlist: Netlist {
            supply_v: options.supply_v,
            default_activity: options.default_activity,
            nets: design_nets,
            instances,
        },
        pg_bindings,
        aliases,
    })
}

/// The name of the shared net of a constant written on a pin.
fn literal_name(high: bool) -> &'static str {
    if high {
        "1'b1"
    } else {
        "1'b0"
    }
}
