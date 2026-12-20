//! Gate-level leakage, internal and switching power of a mapped netlist.
//!
//! [`analyze`] joins a Liberty library, as read by [`crate::liberty`], with a
//! mapped gate-level netlist, [`Netlist`], and returns the power of every
//! instance and of the whole design in watts. Every quantity is SI and the
//! one list the analysis can grow, its diagnostics, is bounded, so the same
//! functions serve a library caller and a future report or `wavequery`
//! adapter.
//!
//! # Specification
//!
//! - Leakage: *Liberty User Guides and Reference Manual Suite, Version
//!   2017.06* (Synopsys, Inc.), Vol. 1, ch. 8, "Modeling for Leakage Power",
//!   pp. 8-4 to 8-9, and Reference Manual, ch. 2: `cell_leakage_power`
//!   (p. 2-6) and the `leakage_power` group (p. 2-101).
//! - Internal energy: Vol. 1, ch. 8, pp. 8-13 to 8-41, and Reference Manual,
//!   ch. 3, the `internal_power` group (pp. 3-70 to 3-77). Its unit and
//!   tables are the ones the [`crate::liberty`] module documents.
//! - Conditions: Reference Manual, ch. 2, the `when` attribute.
//! - Switching power and the probability model are first principles.
//!
//! # Input
//!
//! A [`Netlist`] holds [`Instance`]s and [`Net`]s. An instance names its
//! [`Instance::cell`] in the library and one [`Connection`] per pin it uses.
//! The normalized Liberty pin model carries a capacitance and no direction, so
//! every connection states its [`PinRole`]: a [`PinRole::Driver`] drives its
//! net and a [`PinRole::Receiver`] only loads it. Every net carries its wire
//! capacitance, its slew and an optional [`Activity`]; a net without one takes
//! [`Netlist::default_activity`]. [`Netlist::supply_v`] is the one supply
//! voltage of the design and applies to every power ground pin.
//!
//! # Activity
//!
//! [`Activity`] is the normalized form of a switching-activity summary, in
//! transitions per second and a probability, with no time window, unit or
//! file format of its own. An adapter that reads such a summary converts a
//! toggle count `n` over a window of `t` seconds to `n / t` and a duty ratio
//! to `static_probability`.
//!
//! - `toggles_per_s`, or the sum of `rise_per_s` and `fall_per_s`, is the
//!   number of transitions of the net per second.
//! - `static_probability` is the probability that the net is at logic 1 while
//!   it is not switching.
//! - [`Activity::Edges`] gives the two edge rates separately.
//!   [`Activity::Aggregate`] gives only the total; the net then rises and
//!   falls at `toggles_per_s / 2` each, because a net alternates the two
//!   edges and its rise and fall counts differ by at most one over any window.
//!
//! ## Vectorless default
//!
//! The vectorless path supplies no activity per net. [`Activity::vectorless`]
//! is the documented default for that case: [`VECTORLESS_TOGGLES_PER_CYCLE`]
//! transitions per clock cycle, so `0.1 * clock_hz` transitions per second,
//! and a static probability of [`VECTORLESS_STATIC_PROBABILITY`]. Assigned to
//! [`Netlist::default_activity`] it reaches every net whose activity is
//! `None`.
//!
//! # Conditions
//!
//! A `when` condition is a Boolean expression over the pins of its cell. The
//! supported syntax is the constants `0` and `1`, pin names made of letters,
//! digits, `_`, `[` and `]`, the operators `!` (NOT), `&` (AND) and `|` (OR)
//! and parentheses, with `!` binding tightest, then `&`, then `|`. Whitespace
//! is free. Any other character, a missing operand or an unbalanced
//! parenthesis is [`Diagnostic::UnsupportedCondition`], which gives the byte
//! position of the defect; an unsupported condition is never guessed at.
//!
//! # Leakage
//!
//! With no `leakage_power` group the leakage of a cell is its
//! `cell_leakage_power`. With state-dependent groups the analysis takes the
//! expected leakage over the states of the cell, assuming distinct nets are
//! statistically independent, so the probability of a state is the product
//! over its signals, each `static_probability` or its complement:
//!
//! `P_leak = sum over states s of P(s) * L(s)`
//!
//! `L(s)` is the `value` of the first `leakage_power` group in document
//! order whose `when` holds in `s`. When none holds, `L(s)` is the value of
//! the first group without a `when`, and when the cell has none it is
//! `cell_leakage_power`. For a single conditional group that rule is
//!
//! `P_leak = P(when) * L_when + (1 - P(when)) * L_cell`
//!
//! so the cell-level value carries the probability of every state the
//! condition does not match. Two condition pins on the same net are one
//! signal, not two independent ones.
//!
//! # Internal power
//!
//! An `internal_power` group describes the energy the cell dissipates when
//! the pin holding the group, its power pin, makes a transition. The net on
//! the power pin supplies the transition frequency: the net's rise rate
//! multiplies `rise_power` and its fall rate multiplies `fall_power`.
//!
//! `P_internal = sum over groups g of w_g * (E_rise,g * f_rise + E_fall,g * f_fall)`
//!
//! `w_g` is the probability that `g` is the group in effect: the first group
//! of the same power pin whose conditional `when` holds, or, when none holds,
//! the first group of that pin without a `when`. Each table is evaluated once
//! per instance with [`crate::liberty::evaluate`], for a scalar, one-axis or
//! two-axis table alike, at the coordinates of the lookup policy below.
//!
//! # Lookup policy
//!
//! - The slew coordinate is the slew of the net on the power pin.
//! - The load coordinate is the sum of the total loads of the nets the
//!   instance drives. For a cell with one output that is its output load,
//!   whichever pin holds the group.
//! - `related_pin` must name pins of the cell but selects no coordinate, and
//!   `related_pg_pin` is not read: one supply voltage applies to every power
//!   ground pin.
//! - A coordinate outside the breakpoints of its axis is clamped or
//!   extrapolated as the [`Boundary`] argument of [`analyze`] says.
//! - A power pin the instance does not connect makes no transition, so its
//!   groups contribute nothing.
//!
//! # Switching power
//!
//! A driven net draws `C_load * V_dd^2` from the supply on a rising edge and
//! nothing on a falling one, so each of its transitions costs half that:
//!
//! `P_switch = 0.5 * C_load * V_dd^2 * f_toggle`
//!
//! `C_load` is the wire capacitance of the net plus the `capacitance` of each
//! of its receiver pins; the capacitance of the driving pin is not part of the
//! load it drives. Each net has at most one driver pin, and the whole of its
//! switching power is charged once to the instance of that pin. A net without
//! a driver pin, such as a primary input, carries no switching power and its
//! load is not evaluated.
//!
//! # Totals
//!
//! [`Report::total`] is the sum of the instance contributions in netlist
//! order, component by component.
//!
//! # Diagnostics
//!
//! Every defect is a [`Diagnostic`] that names the instance and the pin or net
//! it concerns. [`analyze`] collects them in a fixed order, supply voltage,
//! default activity, nets, instance references, net structure and loads, then
//! the analysis of each instance, keeps at most [`MAX_DIAGNOSTICS`] and counts
//! the rest in [`Diagnostics::omitted`]. A nonempty list is returned as the
//! error of [`analyze`]; an `Ok` report rests on no invalid quantity.

use std::collections::hash_map::Entry;
use std::collections::{HashMap, HashSet};
use std::fmt;

use crate::liberty::{self, Boundary, Cell, Library, LookupError};

/// Transitions per clock cycle of the vectorless default activity.
pub const VECTORLESS_TOGGLES_PER_CYCLE: f64 = 0.1;

/// Static probability of the vectorless default activity.
pub const VECTORLESS_STATIC_PROBABILITY: f64 = 0.5;

/// Maximum number of diagnostics kept in [`Diagnostics::items`].
pub const MAX_DIAGNOSTICS: usize = 32;

/// Maximum number of distinct signals the conditions of a cell may name. The
/// probability model enumerates every state of those signals, so a cell whose
/// conditions name more is [`Diagnostic::ConditionFanIn`].
pub const MAX_CONDITION_PINS: usize = 16;

/// Switching activity of a net, in transitions per second and a probability.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Activity {
    /// Aggregate transitions per second; rise and fall each take half.
    Aggregate {
        /// Transitions per second, rises and falls together.
        toggles_per_s: f64,
        /// Probability that the net is at logic 1 while not switching.
        static_probability: f64,
    },
    /// Explicit transition rates per second of each edge.
    Edges {
        /// Rising transitions per second.
        rise_per_s: f64,
        /// Falling transitions per second.
        fall_per_s: f64,
        /// Probability that the net is at logic 1 while not switching.
        static_probability: f64,
    },
}

impl Activity {
    /// The vectorless default for a clock of `clock_hz` hertz, as documented
    /// on this module.
    pub fn vectorless(clock_hz: f64) -> Self {
        Self::Aggregate {
            toggles_per_s: VECTORLESS_TOGGLES_PER_CYCLE * clock_hz,
            static_probability: VECTORLESS_STATIC_PROBABILITY,
        }
    }

    /// Transitions per second, rises and falls together.
    pub fn toggles_per_s(&self) -> f64 {
        match *self {
            Self::Aggregate { toggles_per_s, .. } => toggles_per_s,
            Self::Edges {
                rise_per_s,
                fall_per_s,
                ..
            } => rise_per_s + fall_per_s,
        }
    }

    /// Rising and falling transitions per second.
    pub fn edge_rates(&self) -> (f64, f64) {
        match *self {
            Self::Aggregate { toggles_per_s, .. } => (toggles_per_s / 2.0, toggles_per_s / 2.0),
            Self::Edges {
                rise_per_s,
                fall_per_s,
                ..
            } => (rise_per_s, fall_per_s),
        }
    }

    /// Probability that the net is at logic 1 while not switching.
    pub fn static_probability(&self) -> f64 {
        let (Self::Aggregate {
            static_probability, ..
        }
        | Self::Edges {
            static_probability, ..
        }) = *self;
        static_probability
    }

    fn is_valid(&self) -> bool {
        let (rise_per_s, fall_per_s) = self.edge_rates();
        is_non_negative(rise_per_s)
            && is_non_negative(fall_per_s)
            && (0.0..=1.0).contains(&self.static_probability())
    }
}

/// What a pin does on the net it is connected to.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum PinRole {
    /// The pin drives the net.
    Driver,
    /// The pin loads the net without driving it.
    Receiver,
}

/// A net of the mapped netlist.
#[derive(Debug, Clone, PartialEq)]
pub struct Net {
    /// Net name, unique in the netlist.
    pub name: String,
    /// Wire capacitance in farads.
    pub wire_capacitance_f: f64,
    /// Slew of the net in seconds.
    pub slew_s: f64,
    /// Activity of the net; `None` takes [`Netlist::default_activity`].
    pub activity: Option<Activity>,
}

/// The connection of one pin of an instance to a net.
#[derive(Debug, Clone, PartialEq)]
pub struct Connection {
    /// Pin name in the cell of the instance.
    pub pin: String,
    /// Net name.
    pub net: String,
    /// Whether the pin drives or only loads the net.
    pub role: PinRole,
}

/// One cell instance of the mapped netlist.
#[derive(Debug, Clone, PartialEq)]
pub struct Instance {
    /// Instance name, unique in the netlist.
    pub name: String,
    /// Cell name in the Liberty library.
    pub cell: String,
    /// Pin connections.
    pub pins: Vec<Connection>,
}

/// A mapped gate-level netlist with its physical and activity inputs.
#[derive(Debug, Clone, PartialEq)]
pub struct Netlist {
    /// Supply voltage `V_dd` in volts.
    pub supply_v: f64,
    /// Activity of every net whose own activity is `None`.
    pub default_activity: Activity,
    /// Nets.
    pub nets: Vec<Net>,
    /// Instances, in the order [`Report::instances`] lists them.
    pub instances: Vec<Instance>,
}

/// Power in watts.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Power {
    /// Expected leakage power.
    pub leakage_w: f64,
    /// Internal energy per transition times the edge rates.
    pub internal_w: f64,
    /// Net switching power of the nets the instance drives.
    pub switching_w: f64,
}

impl Power {
    /// The sum of the three components.
    pub fn total_w(&self) -> f64 {
        self.leakage_w + self.internal_w + self.switching_w
    }
}

/// The power of one instance.
#[derive(Debug, Clone, PartialEq)]
pub struct InstancePower {
    /// Instance name.
    pub instance: String,
    /// Power of the instance.
    pub power: Power,
}

/// The power of every instance and of the design.
#[derive(Debug, Clone, PartialEq)]
pub struct Report {
    /// One entry per instance, in netlist order.
    pub instances: Vec<InstancePower>,
    /// Sum of the instance contributions.
    pub total: Power,
}

impl Report {
    /// The entry of the instance with the given name.
    pub fn instance(&self, name: &str) -> Option<&InstancePower> {
        self.instances.iter().find(|entry| entry.instance == name)
    }
}

/// The transition whose table could not be evaluated.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Edge {
    /// The `rise_power` table.
    Rise,
    /// The `fall_power` table.
    Fall,
}

impl fmt::Display for Edge {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Rise => "rise",
            Self::Fall => "fall",
        })
    }
}

/// A defect of the netlist or of the library data an instance uses.
#[derive(Debug, Clone, PartialEq)]
pub enum Diagnostic {
    /// The supply voltage is not finite or not positive.
    InvalidSupplyVoltage {
        /// The voltage in volts.
        supply_v: f64,
    },
    /// The wire capacitance of a net is negative or not finite.
    InvalidWireCapacitance {
        /// Net name.
        net: String,
        /// The capacitance in farads.
        capacitance_f: f64,
    },
    /// The slew of a net is negative or not finite.
    InvalidSlew {
        /// Net name.
        net: String,
        /// The slew in seconds.
        slew_s: f64,
    },
    /// A toggle rate is negative or not finite, or a static probability is
    /// outside `[0, 1]`.
    InvalidActivity {
        /// Net name; `None` for [`Netlist::default_activity`].
        net: Option<String>,
        /// The activity.
        activity: Activity,
    },
    /// The `capacitance` of a receiver pin on a driven net is negative.
    InvalidPinCapacitance {
        /// Instance name.
        instance: String,
        /// Pin name.
        pin: String,
        /// The capacitance in farads.
        capacitance_f: f64,
    },
    /// A receiver pin on a driven net declares no `capacitance`.
    MissingCapacitance {
        /// Instance name.
        instance: String,
        /// Pin name.
        pin: String,
    },
    /// Two instances share a name.
    DuplicateInstance {
        /// The repeated instance name.
        instance: String,
    },
    /// Two nets share a name.
    DuplicateNet {
        /// The repeated net name.
        net: String,
    },
    /// An instance connects one pin twice.
    DuplicatePin {
        /// Instance name.
        instance: String,
        /// The repeated pin name.
        pin: String,
    },
    /// A connection names a net the netlist does not hold.
    UnknownNet {
        /// Instance name.
        instance: String,
        /// Pin name of the connection.
        pin: String,
        /// The missing net name.
        net: String,
    },
    /// An instance names a cell the library does not define.
    UnknownCell {
        /// Instance name.
        instance: String,
        /// The missing cell name.
        cell: String,
    },
    /// A connection names a pin the cell does not have.
    UnknownPin {
        /// Instance name.
        instance: String,
        /// The missing pin name.
        pin: String,
    },
    /// More than one pin drives a net.
    MultipleDrivers {
        /// Net name.
        net: String,
        /// Number of driving pins.
        drivers: usize,
    },
    /// A `when` condition is outside the supported syntax or malformed.
    UnsupportedCondition {
        /// Instance name.
        instance: String,
        /// Power pin of the group, or `None` for a leakage group.
        pin: Option<String>,
        /// The condition as the library spells it.
        condition: String,
        /// Byte position of the defect in the condition.
        position: usize,
    },
    /// A `when` condition names a pin the cell does not have.
    UnknownConditionPin {
        /// Instance name.
        instance: String,
        /// The first condition that names the pin.
        condition: String,
        /// The missing pin name.
        pin: String,
    },
    /// A `when` condition names a pin the instance does not connect.
    UnconnectedConditionPin {
        /// Instance name.
        instance: String,
        /// Pin name.
        pin: String,
    },
    /// The conditions of a cell name more signals than the probability model
    /// enumerates.
    ConditionFanIn {
        /// Instance name.
        instance: String,
        /// Number of distinct signals named.
        pins: usize,
    },
    /// A cell holds an `internal_power` group outside every pin group, so no
    /// pin's activity supplies its transition frequency.
    CellLevelInternalPower {
        /// Instance name.
        instance: String,
    },
    /// `related_pin` names a pin the cell does not have.
    UnknownRelatedPin {
        /// Instance name.
        instance: String,
        /// Power pin of the group.
        pin: String,
        /// The missing pin name.
        related_pin: String,
    },
    /// An internal-energy table could not be evaluated.
    Lookup {
        /// Instance name.
        instance: String,
        /// Power pin of the group.
        pin: String,
        /// Position of the group in the internal-power groups of its cell.
        group: usize,
        /// The table that failed.
        edge: Edge,
        /// The lookup failure.
        source: LookupError,
    },
}

impl fmt::Display for Diagnostic {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidSupplyVoltage { supply_v } => {
                write!(f, "supply voltage {supply_v} V is not finite and positive")
            }
            Self::InvalidWireCapacitance { net, capacitance_f } => write!(
                f,
                "wire capacitance {capacitance_f} F of net {net:?} is not finite and non-negative"
            ),
            Self::InvalidSlew { net, slew_s } => write!(
                f,
                "slew {slew_s} s of net {net:?} is not finite and non-negative"
            ),
            Self::InvalidActivity { net, activity } => match net {
                Some(net) => write!(f, "activity {activity:?} of net {net:?} is invalid"),
                None => write!(f, "default activity {activity:?} is invalid"),
            },
            Self::InvalidPinCapacitance {
                instance,
                pin,
                capacitance_f,
            } => write!(
                f,
                "capacitance {capacitance_f} F of pin {pin:?} of instance {instance:?} is negative"
            ),
            Self::MissingCapacitance { instance, pin } => write!(
                f,
                "pin {pin:?} of instance {instance:?} declares no capacitance"
            ),
            Self::DuplicateInstance { instance } => {
                write!(f, "instance name {instance:?} is repeated")
            }
            Self::DuplicateNet { net } => write!(f, "net name {net:?} is repeated"),
            Self::DuplicatePin { instance, pin } => {
                write!(f, "pin {pin:?} of instance {instance:?} is connected twice")
            }
            Self::UnknownNet { instance, pin, net } => write!(
                f,
                "pin {pin:?} of instance {instance:?} names unknown net {net:?}"
            ),
            Self::UnknownCell { instance, cell } => {
                write!(f, "instance {instance:?} names unknown cell {cell:?}")
            }
            Self::UnknownPin { instance, pin } => {
                write!(f, "instance {instance:?} names unknown pin {pin:?}")
            }
            Self::MultipleDrivers { net, drivers } => {
                write!(f, "net {net:?} has {drivers} driving pins")
            }
            Self::UnsupportedCondition {
                instance,
                pin,
                condition,
                position,
            } => match pin {
                Some(pin) => write!(
                    f,
                    "condition {condition:?} at byte {position} of pin {pin:?} of instance {instance:?} is not supported"
                ),
                None => write!(
                    f,
                    "leakage condition {condition:?} at byte {position} of instance {instance:?} is not supported"
                ),
            },
            Self::UnknownConditionPin {
                instance,
                condition,
                pin,
            } => write!(
                f,
                "condition {condition:?} of instance {instance:?} names unknown pin {pin:?}"
            ),
            Self::UnconnectedConditionPin { instance, pin } => write!(
                f,
                "a condition of instance {instance:?} names pin {pin:?}, which is not connected"
            ),
            Self::ConditionFanIn { instance, pins } => write!(
                f,
                "conditions of instance {instance:?} name {pins} signals, more than the {MAX_CONDITION_PINS} supported"
            ),
            Self::CellLevelInternalPower { instance } => write!(
                f,
                "cell of instance {instance:?} holds an internal_power group outside every pin"
            ),
            Self::UnknownRelatedPin {
                instance,
                pin,
                related_pin,
            } => write!(
                f,
                "internal power of pin {pin:?} of instance {instance:?} names unknown related pin {related_pin:?}"
            ),
            Self::Lookup {
                instance,
                pin,
                group,
                edge,
                source,
            } => write!(
                f,
                "{edge} power table {group} of pin {pin:?} of instance {instance:?}: {source}"
            ),
        }
    }
}

/// The diagnostics of one analysis, at most [`MAX_DIAGNOSTICS`] of them.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Diagnostics {
    /// Diagnostics in the order the analysis found them.
    pub items: Vec<Diagnostic>,
    /// Diagnostics found beyond [`MAX_DIAGNOSTICS`].
    pub omitted: usize,
}

impl Diagnostics {
    fn push(&mut self, diagnostic: Diagnostic) {
        if self.items.len() < MAX_DIAGNOSTICS {
            self.items.push(diagnostic);
        } else {
            self.omitted += 1;
        }
    }
}

impl fmt::Display for Diagnostics {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self.items.split_first() {
            None => f.write_str("no diagnostics"),
            Some((first, rest)) => {
                write!(f, "{first}")?;
                for item in rest {
                    write!(f, "; {item}")?;
                }
                if self.omitted > 0 {
                    write!(f, "; {} more omitted", self.omitted)?;
                }
                Ok(())
            }
        }
    }
}

impl std::error::Error for Diagnostics {}

/// Computes the power of every instance of `netlist` and of the design.
///
/// The cells come from `library` and every table lookup treats a coordinate
/// outside its breakpoints as `boundary` says. The module documentation
/// defines every model the result rests on.
///
/// # Errors
///
/// Every defect found is a [`Diagnostic`]; the first [`MAX_DIAGNOSTICS`] are
/// returned in the order the analysis found them and the rest are counted.
pub fn analyze(
    library: &Library,
    netlist: &Netlist,
    boundary: Boundary,
) -> Result<Report, Diagnostics> {
    let mut diagnostics = Diagnostics::default();
    let supply_v = netlist.supply_v;
    if !(supply_v.is_finite() && supply_v > 0.0) {
        diagnostics.push(Diagnostic::InvalidSupplyVoltage { supply_v });
    }

    let net_count = netlist.nets.len();
    let mut nets = Nets {
        index: HashMap::with_capacity(net_count),
        activity: Vec::with_capacity(net_count),
        slew_s: Vec::with_capacity(net_count),
        load_f: vec![None; net_count],
        driver_count: vec![0; net_count],
        receivers: vec![Vec::new(); net_count],
    };
    let default_activity = netlist.default_activity;
    if !default_activity.is_valid() {
        diagnostics.push(Diagnostic::InvalidActivity {
            net: None,
            activity: default_activity,
        });
    }
    for (index, net) in netlist.nets.iter().enumerate() {
        match nets.index.entry(net.name.clone()) {
            Entry::Vacant(entry) => {
                entry.insert(index);
            }
            Entry::Occupied(_) => {
                diagnostics.push(Diagnostic::DuplicateNet {
                    net: net.name.clone(),
                });
            }
        }
        if net.activity.is_some_and(|activity| !activity.is_valid()) {
            diagnostics.push(Diagnostic::InvalidActivity {
                net: Some(net.name.clone()),
                activity: net.activity.unwrap_or(default_activity),
            });
        }
        if !is_non_negative(net.wire_capacitance_f) {
            diagnostics.push(Diagnostic::InvalidWireCapacitance {
                net: net.name.clone(),
                capacitance_f: net.wire_capacitance_f,
            });
        }
        if !is_non_negative(net.slew_s) {
            diagnostics.push(Diagnostic::InvalidSlew {
                net: net.name.clone(),
                slew_s: net.slew_s,
            });
        }
        nets.activity.push(net.activity.unwrap_or(default_activity));
        nets.slew_s.push(net.slew_s);
    }

    let instance_count = netlist.instances.len();
    let mut cells: Vec<Option<&Cell>> = Vec::with_capacity(instance_count);
    let mut names: HashSet<&str> = HashSet::with_capacity(instance_count);
    for (index, instance) in netlist.instances.iter().enumerate() {
        if !names.insert(instance.name.as_str()) {
            diagnostics.push(Diagnostic::DuplicateInstance {
                instance: instance.name.clone(),
            });
        }
        let cell = library.cell(&instance.cell);
        if cell.is_none() {
            diagnostics.push(Diagnostic::UnknownCell {
                instance: instance.name.clone(),
                cell: instance.cell.clone(),
            });
        }
        cells.push(cell);
        let mut pins: HashSet<&str> = HashSet::new();
        for (connection_index, connection) in instance.pins.iter().enumerate() {
            if !pins.insert(connection.pin.as_str()) {
                diagnostics.push(Diagnostic::DuplicatePin {
                    instance: instance.name.clone(),
                    pin: connection.pin.clone(),
                });
                continue;
            }
            if cell.is_some_and(|cell| cell.pin(&connection.pin).is_none()) {
                diagnostics.push(Diagnostic::UnknownPin {
                    instance: instance.name.clone(),
                    pin: connection.pin.clone(),
                });
                continue;
            }
            let Some(&net) = nets.index.get(&connection.net) else {
                diagnostics.push(Diagnostic::UnknownNet {
                    instance: instance.name.clone(),
                    pin: connection.pin.clone(),
                    net: connection.net.clone(),
                });
                continue;
            };
            match connection.role {
                PinRole::Driver => nets.driver_count[net] += 1,
                PinRole::Receiver => nets.receivers[net].push((index, connection_index)),
            }
        }
    }

    for (index, net) in netlist.nets.iter().enumerate() {
        if nets.driver_count[index] > 1 {
            diagnostics.push(Diagnostic::MultipleDrivers {
                net: net.name.clone(),
                drivers: nets.driver_count[index],
            });
        }
        if nets.driver_count[index] == 0 {
            continue;
        }
        let mut load_f = net.wire_capacitance_f;
        for &(instance_index, connection_index) in &nets.receivers[index] {
            let instance = &netlist.instances[instance_index];
            let pin = &instance.pins[connection_index].pin;
            let capacitance_f = cells[instance_index]
                .and_then(|cell| cell.pin(pin))
                .and_then(|pin| pin.capacitance_f);
            match capacitance_f {
                Some(capacitance_f) if capacitance_f >= 0.0 => load_f += capacitance_f,
                Some(capacitance_f) => {
                    diagnostics.push(Diagnostic::InvalidPinCapacitance {
                        instance: instance.name.clone(),
                        pin: pin.clone(),
                        capacitance_f,
                    });
                }
                None => diagnostics.push(Diagnostic::MissingCapacitance {
                    instance: instance.name.clone(),
                    pin: pin.clone(),
                }),
            }
        }
        nets.load_f[index] = Some(load_f);
    }

    let mut cache: HashMap<&str, Compiled> = HashMap::new();
    let mut instances: Vec<InstancePower> = Vec::with_capacity(instance_count);
    for (index, instance) in netlist.instances.iter().enumerate() {
        let Some(cell) = cells[index] else {
            instances.push(InstancePower {
                instance: instance.name.clone(),
                power: Power::default(),
            });
            continue;
        };
        let compiled = match cache.entry(cell.name.as_str()) {
            Entry::Vacant(entry) => entry.insert(Compiled::compile(cell)),
            Entry::Occupied(entry) => entry.into_mut(),
        };
        let power = if compiled.problems.is_empty() {
            instance_power(
                instance,
                cell,
                compiled,
                &nets,
                supply_v,
                boundary,
                &mut diagnostics,
            )
        } else {
            for problem in &compiled.problems {
                diagnostics.push(problem.report(&instance.name));
            }
            Power::default()
        };
        instances.push(InstancePower {
            instance: instance.name.clone(),
            power,
        });
    }

    let total = instances
        .iter()
        .fold(Power::default(), |total, entry| Power {
            leakage_w: total.leakage_w + entry.power.leakage_w,
            internal_w: total.internal_w + entry.power.internal_w,
            switching_w: total.switching_w + entry.power.switching_w,
        });
    if diagnostics.items.is_empty() {
        Ok(Report { instances, total })
    } else {
        Err(diagnostics)
    }
}

/// Per-net state resolved from the netlist.
struct Nets {
    index: HashMap<String, usize>,
    activity: Vec<Activity>,
    slew_s: Vec<f64>,
    /// Total load in farads of each driven net; `None` for an undriven net.
    load_f: Vec<Option<f64>>,
    driver_count: Vec<usize>,
    /// Instance and connection of each receiver pin, in netlist order.
    receivers: Vec<Vec<(usize, usize)>>,
}

fn instance_power(
    instance: &Instance,
    cell: &Cell,
    compiled: &Compiled,
    nets: &Nets,
    supply_v: f64,
    boundary: Boundary,
    diagnostics: &mut Diagnostics,
) -> Power {
    let name = instance.name.as_str();
    let net_of = |pin: &str| {
        instance
            .pins
            .iter()
            .find(|connection| connection.pin == pin)
            .and_then(|connection| nets.index.get(&connection.net).copied())
    };

    let mut signals: Vec<(usize, f64)> = Vec::new();
    let mut signal_of: Vec<usize> = Vec::with_capacity(compiled.pins.len());
    for pin in &compiled.pins {
        let Some(net) = net_of(pin) else {
            diagnostics.push(Diagnostic::UnconnectedConditionPin {
                instance: name.to_owned(),
                pin: pin.clone(),
            });
            return Power::default();
        };
        let signal = match signals.iter().position(|&(other, _)| other == net) {
            Some(signal) => signal,
            None => {
                signals.push((net, nets.activity[net].static_probability()));
                signals.len() - 1
            }
        };
        signal_of.push(signal);
    }
    if signals.len() > MAX_CONDITION_PINS {
        diagnostics.push(Diagnostic::ConditionFanIn {
            instance: name.to_owned(),
            pins: signals.len(),
        });
        return Power::default();
    }

    let mut weights = vec![0.0; cell.internal_power.len()];
    let mut chosen = vec![None; compiled.power_pins.len()];
    let mut high = vec![false; compiled.pins.len()];
    let mut leakage_w = 0.0;
    for state in 0..1usize << signals.len() {
        let mut weight = 1.0;
        for (signal, &(_, probability)) in signals.iter().enumerate() {
            weight *= if state & (1 << signal) == 0 {
                1.0 - probability
            } else {
                probability
            };
        }
        for (pin, &signal) in signal_of.iter().enumerate() {
            high[pin] = state & (1 << signal) != 0;
        }
        if !cell.state_leakage.is_empty() {
            let group = compiled
                .leakage
                .iter()
                .position(|condition| condition.evaluate(&high))
                .or(compiled.unconditional_leakage);
            leakage_w += weight
                * group.map_or(cell.leakage_power_w, |group| {
                    cell.state_leakage[group].power_w
                });
        }
        chosen.fill(None);
        for (group, condition) in compiled.internal.iter().enumerate() {
            let power_pin = compiled.power_pin_of[group];
            if compiled.conditional[group]
                && chosen[power_pin].is_none()
                && condition.evaluate(&high)
            {
                chosen[power_pin] = Some(group);
            }
        }
        for (power_pin, group) in chosen.iter().enumerate() {
            if let Some(group) = group.or(compiled.unconditional[power_pin]) {
                weights[group] += weight;
            }
        }
    }
    if cell.state_leakage.is_empty() {
        leakage_w = cell.leakage_power_w;
    }

    let mut driven_load_f = 0.0;
    let mut switching_w = 0.0;
    for connection in instance
        .pins
        .iter()
        .filter(|connection| connection.role == PinRole::Driver)
    {
        if let Some(net) = net_of(&connection.pin) {
            if let Some(load_f) = nets.load_f[net] {
                driven_load_f += load_f;
                switching_w +=
                    0.5 * load_f * supply_v * supply_v * nets.activity[net].toggles_per_s();
            }
        }
    }

    let mut internal_w = 0.0;
    for (group, internal) in cell.internal_power.iter().enumerate() {
        let weight = weights[group];
        if weight == 0.0 {
            continue;
        }
        let Some(pin) = internal.pin.as_deref() else {
            continue;
        };
        let Some(net) = net_of(pin) else {
            continue;
        };
        let (rise_per_s, fall_per_s) = nets.activity[net].edge_rates();
        let slew_s = nets.slew_s[net];
        let rise_j = match liberty::evaluate(&internal.rise_power, slew_s, driven_load_f, boundary)
        {
            Ok(energy_j) => energy_j,
            Err(source) => {
                diagnostics.push(Diagnostic::Lookup {
                    instance: name.to_owned(),
                    pin: pin.to_owned(),
                    group,
                    edge: Edge::Rise,
                    source,
                });
                continue;
            }
        };
        let fall_j = match liberty::evaluate(&internal.fall_power, slew_s, driven_load_f, boundary)
        {
            Ok(energy_j) => energy_j,
            Err(source) => {
                diagnostics.push(Diagnostic::Lookup {
                    instance: name.to_owned(),
                    pin: pin.to_owned(),
                    group,
                    edge: Edge::Fall,
                    source,
                });
                0.0
            }
        };
        internal_w += weight * (rise_j * rise_per_s + fall_j * fall_per_s);
    }

    Power {
        leakage_w,
        internal_w,
        switching_w,
    }
}

fn is_non_negative(value: f64) -> bool {
    value.is_finite() && value >= 0.0
}

/// A parsed `when` condition over the condition pins of a cell.
#[derive(Debug, Clone)]
enum Condition {
    Constant(bool),
    Pin(usize),
    Not(Box<Condition>),
    And(Box<Condition>, Box<Condition>),
    Or(Box<Condition>, Box<Condition>),
}

impl Condition {
    fn parse(source: &str, pins: &mut Vec<String>) -> Result<Self, usize> {
        let mut parser = ConditionParser {
            source: source.as_bytes(),
            position: 0,
            pins,
        };
        let condition = parser.expression()?;
        match parser.peek() {
            None => Ok(condition),
            Some(_) => Err(parser.position),
        }
    }

    fn evaluate(&self, high: &[bool]) -> bool {
        match self {
            Self::Constant(value) => *value,
            Self::Pin(index) => high[*index],
            Self::Not(inner) => !inner.evaluate(high),
            Self::And(left, right) => left.evaluate(high) && right.evaluate(high),
            Self::Or(left, right) => left.evaluate(high) || right.evaluate(high),
        }
    }
}

struct ConditionParser<'a> {
    source: &'a [u8],
    position: usize,
    pins: &'a mut Vec<String>,
}

impl ConditionParser<'_> {
    fn peek(&mut self) -> Option<u8> {
        while self
            .source
            .get(self.position)
            .is_some_and(u8::is_ascii_whitespace)
        {
            self.position += 1;
        }
        self.source.get(self.position).copied()
    }

    fn expression(&mut self) -> Result<Condition, usize> {
        let mut left = self.term()?;
        while self.peek() == Some(b'|') {
            self.position += 1;
            let right = self.term()?;
            left = Condition::Or(Box::new(left), Box::new(right));
        }
        Ok(left)
    }

    fn term(&mut self) -> Result<Condition, usize> {
        let mut left = self.factor()?;
        while self.peek() == Some(b'&') {
            self.position += 1;
            let right = self.factor()?;
            left = Condition::And(Box::new(left), Box::new(right));
        }
        Ok(left)
    }

    fn factor(&mut self) -> Result<Condition, usize> {
        match self.peek() {
            Some(b'!') => {
                self.position += 1;
                Ok(Condition::Not(Box::new(self.factor()?)))
            }
            Some(b'(') => {
                self.position += 1;
                let inner = self.expression()?;
                if self.peek() == Some(b')') {
                    self.position += 1;
                    Ok(inner)
                } else {
                    Err(self.position.min(self.source.len()))
                }
            }
            Some(byte) if is_name_byte(byte) => {
                let start = self.position;
                while self
                    .source
                    .get(self.position)
                    .is_some_and(|byte| is_name_byte(*byte))
                {
                    self.position += 1;
                }
                let name =
                    std::str::from_utf8(&self.source[start..self.position]).unwrap_or_default();
                match name {
                    "0" => Ok(Condition::Constant(false)),
                    "1" => Ok(Condition::Constant(true)),
                    _ => {
                        let index = match self.pins.iter().position(|pin| pin == name) {
                            Some(index) => index,
                            None => {
                                self.pins.push(name.to_owned());
                                self.pins.len() - 1
                            }
                        };
                        Ok(Condition::Pin(index))
                    }
                }
            }
            _ => Err(self.position.min(self.source.len())),
        }
    }
}

fn is_name_byte(byte: u8) -> bool {
    byte.is_ascii_alphanumeric() || matches!(byte, b'_' | b'[' | b']')
}

/// The conditions of one cell, parsed once for all of its instances.
struct Compiled {
    /// Leakage groups in document order; a group without a `when` parses to a
    /// condition that never holds.
    leakage: Vec<Condition>,
    /// The first leakage group without a `when`, if any.
    unconditional_leakage: Option<usize>,
    /// Internal-power groups, as `leakage`.
    internal: Vec<Condition>,
    /// For each internal-power group, whether it has a `when`.
    conditional: Vec<bool>,
    /// Distinct power pins with internal-power groups, in document order.
    power_pins: Vec<String>,
    /// For each internal-power group, its position in `power_pins`.
    power_pin_of: Vec<usize>,
    /// For each power pin, its first group without a `when`, if any.
    unconditional: Vec<Option<usize>>,
    /// Distinct pins the conditions name, in first-appearance order.
    pins: Vec<String>,
    /// For each condition pin, the first condition that names it.
    condition_of: Vec<String>,
    /// Defects of the cell data that every instance of the cell reports.
    problems: Vec<Problem>,
}

/// A defect of the conditions or internal-power groups of a cell.
enum Problem {
    Unsupported {
        pin: Option<String>,
        condition: String,
        position: usize,
    },
    UnknownPin {
        condition: String,
        pin: String,
    },
    CellLevel,
    RelatedPin {
        pin: String,
        related_pin: String,
    },
}

impl Problem {
    fn report(&self, instance: &str) -> Diagnostic {
        match self {
            Self::Unsupported {
                pin,
                condition,
                position,
            } => Diagnostic::UnsupportedCondition {
                instance: instance.to_owned(),
                pin: pin.clone(),
                condition: condition.clone(),
                position: *position,
            },
            Self::UnknownPin { condition, pin } => Diagnostic::UnknownConditionPin {
                instance: instance.to_owned(),
                condition: condition.clone(),
                pin: pin.clone(),
            },
            Self::CellLevel => Diagnostic::CellLevelInternalPower {
                instance: instance.to_owned(),
            },
            Self::RelatedPin { pin, related_pin } => Diagnostic::UnknownRelatedPin {
                instance: instance.to_owned(),
                pin: pin.clone(),
                related_pin: related_pin.clone(),
            },
        }
    }
}

impl Compiled {
    fn compile(cell: &Cell) -> Self {
        let mut compiled = Self {
            leakage: Vec::new(),
            unconditional_leakage: None,
            internal: Vec::new(),
            conditional: Vec::new(),
            power_pins: Vec::new(),
            power_pin_of: Vec::new(),
            unconditional: Vec::new(),
            pins: Vec::new(),
            condition_of: Vec::new(),
            problems: Vec::new(),
        };
        for group in &cell.state_leakage {
            match &group.when {
                None => {
                    compiled.leakage.push(Condition::Constant(false));
                    compiled
                        .unconditional_leakage
                        .get_or_insert(compiled.leakage.len() - 1);
                }
                Some(when) => {
                    let condition = compiled.condition(None, when);
                    compiled.leakage.push(condition);
                }
            }
        }
        for group in &cell.internal_power {
            let Some(pin) = group.pin.as_deref() else {
                compiled.problems.push(Problem::CellLevel);
                continue;
            };
            for related_pin in &group.related_pins {
                if cell.pin(related_pin).is_none() {
                    compiled.problems.push(Problem::RelatedPin {
                        pin: pin.to_owned(),
                        related_pin: related_pin.clone(),
                    });
                }
            }
            let power_pin = match compiled.power_pins.iter().position(|seen| seen == pin) {
                Some(position) => position,
                None => {
                    compiled.power_pins.push(pin.to_owned());
                    compiled.unconditional.push(None);
                    compiled.power_pins.len() - 1
                }
            };
            compiled.power_pin_of.push(power_pin);
            match &group.when {
                None => {
                    compiled.internal.push(Condition::Constant(false));
                    compiled.conditional.push(false);
                    compiled.unconditional[power_pin].get_or_insert(compiled.internal.len() - 1);
                }
                Some(when) => {
                    let condition = compiled.condition(Some(pin), when);
                    compiled.internal.push(condition);
                    compiled.conditional.push(true);
                }
            }
        }
        for (index, pin) in compiled.pins.iter().enumerate() {
            if cell.pin(pin).is_none() {
                compiled.problems.push(Problem::UnknownPin {
                    condition: compiled.condition_of[index].clone(),
                    pin: pin.clone(),
                });
            }
        }
        compiled
    }

    fn condition(&mut self, pin: Option<&str>, when: &str) -> Condition {
        let before = self.pins.len();
        let parsed = Condition::parse(when, &mut self.pins);
        self.condition_of.extend(std::iter::repeat_n(
            when.to_owned(),
            self.pins.len() - before,
        ));
        parsed.unwrap_or_else(|position| {
            self.problems.push(Problem::Unsupported {
                pin: pin.map(str::to_owned),
                condition: when.to_owned(),
                position,
            });
            Condition::Constant(false)
        })
    }
}
