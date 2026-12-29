//! Gate-level leakage, internal and switching power of a mapped netlist.
//!
//! [`analyze`] joins a Liberty library, as read by [`crate::liberty`], with a
//! mapped gate-level netlist, [`Netlist`], and returns the power of every
//! instance and of the whole design in watts. Every quantity is SI and the
//! diagnostics returned by the analysis are bounded.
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
//! - Conditions: Vol. 1, ch. 8, table 8-1 (p. 8-7) and Reference Manual,
//!   ch. 3, table 3-4 (p. 3-77), the `when` attribute for leakage and
//!   internal power respectively.
//! - Switching power and the probability model are first principles.
//!
//! # Input
//!
//! A [`Netlist`] holds [`Instance`]s and [`Net`]s. An instance names its
//! [`Instance::cell`] in the library and one [`Connection`] per pin it uses.
//! [`analyze`] does not read the direction of a Liberty pin;
//! every connection states its [`PinRole`]: a [`PinRole::Driver`] drives its
//! net and a [`PinRole::Receiver`] only loads it. Every net carries its wire
//! capacitance, its slew and an optional [`Activity`]; a net without one takes
//! [`Netlist::default_activity`]. [`Netlist::supply_v`] is the one supply
//! voltage of the design and applies to every power ground pin. The wire
//! capacitance is the wire alone, in farads: [`crate::spef`] reads it from
//! the `*D_NET` blocks of a SPEF file and [`crate::spef::annotate`] sets it
//! on the nets of a netlist by name. [`crate::verilog::read`] builds a
//! [`Netlist`] from a mapped Verilog module.
//!
//! # Activity
//!
//! [`Activity`] is the normalized form of a switching-activity summary, in
//! transitions per second and a probability, with no time window, unit or
//! file format of its own. [`crate::wavequery::annotate`] converts edge counts
//! from `wq activity` to these rates and high dwell to `static_probability`.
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
//! ## Propagation
//!
//! [`analyze`] itself never propagates: it gives every net without an
//! activity the flat default. [`propagate_activity`] is the separate step
//! that first estimates the activity of combinationally driven nets from the
//! Liberty output functions; pass its [`Propagation::netlist`] to
//! [`analyze`].
//!
//! For a driven net `Y = F(X_1, ..., X_n)` under zero delay (F. N. Najm,
//! "Transition density: a new measure of activity in digital circuits",
//! IEEE Transactions on Computer-Aided Design 12(2), 1993):
//!
//! - `P(Y) = P(F(X) = 1)`
//! - `D(Y) = sum_i P(F(X_i = 0) != F(X_i = 1)) * D(X_i)`
//!
//! `P` is `static_probability`, `D` is `toggles_per_s`, and `X_i` are the
//! *distinct input nets* of the cell, so pins tied to one net change
//! together. The estimate is [`Activity::Aggregate`], so the net rises and
//! falls at `D(Y) / 2` each, whatever the edge rates of its inputs.
//!
//! **Independence approximation.** At each cell the input nets are taken as
//! statistically independent. Where fanout reconverges they are not, and
//! both `P` and `D` of the nets below can be wrong in either direction.
//! Correlation is not tracked. `D` counts one toggle of each input at a time
//! and no glitches, so simultaneous input transitions are not merged.
//!
//! An explicit [`Net::activity`], on a primary input or an internal net, is
//! kept exactly and feeds the fanout; it also cuts a cycle through its net.
//! An undriven net without one takes the default, as does the output of a
//! sequential cell (see [`Cell::sequential`]), which is a boundary. A net
//! that cannot be estimated keeps the default too, is reported as a
//! [`PropagationDiagnostic`], and the logic below it is still estimated.
//!
//! [`propagate_sequential_activity`] also estimates flip-flops and latches
//! with explicit clock roots. Its documentation gives the model and limits.
//!
//! `tests/power_openroad/propagation.rs` compares the estimates with OpenROAD
//! `26Q3-1510-g6cb3f2b704` through the power of a five-instance design with
//! activity on its primary inputs only. Its XOR has duty one for both inputs
//! and the two inputs of its AND have one slew, so that comparison does not
//! cover the duty weighting of "Internal power".
//!
//! # Conditions
//!
//! A `when` condition accepts the constants `0` and `1` and cell pin names
//! made of ASCII letters, digits, `_`, `[` and `]`. From highest to lowest
//! precedence the operators are NOT (prefix `!` or postfix `'`), XOR (`^`),
//! AND (`&`, `*` or a blank), and OR (`|` or `+`). Binary operators of equal
//! precedence associate left to right. Parentheses override precedence.
//! ASCII whitespace acts as AND between operands, including parenthesized
//! operands. Elsewhere it is ignored. Juxtaposition without a separator,
//! such as `(A)(B)`, requires an explicit operator. Malformed expressions
//! produce [`Diagnostic::UnsupportedCondition`] at the offending byte, or
//! at the byte length of the string when input ends prematurely.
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
//! Within each `related_pg_pin`, the first conditional group in document
//! order whose `when` holds supplies the leakage in state `s`, with the
//! first unconditional group as a fallback. `L(s)` sums the selected rail
//! values, or uses `cell_leakage_power` if no group is selected. Groups
//! without a rail describe cell-wide leakage and cannot be mixed with
//! rail-specific groups. Cell-wide group values and the resolved
//! `cell_leakage_power` fallback must be finite and non-negative.
//! For a single conditional group the rule is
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
//! `w_g` is the expected share of transitions assigned to `g`. Groups with the
//! same power pin, set of related pins, and supply use the first matching
//! conditional group, falling back to the first unconditional group.
//! Distinct supplies for an arc contribute separately. A mix of implicit
//! and explicit supplies on an arc is ambiguous.
//!
//! Net activity does not identify which input caused a particular output
//! edge. We model both edge directions with the same split: in each state,
//! the matching arcs share transitions in proportion to their weights. The
//! weight of an arc is its related net's toggle rate times its *duty*, the
//! probability that the power pin is sensitised to the related pin; a
//! multi-pin arc takes the largest such product of its connected related
//! pins. An arc with no connected related pin has weight zero. If all
//! matching weights are zero, the arcs share equally. A sole matching arc
//! therefore receives the entire state probability. Each selected supply on
//! an arc receives that arc's share.
//!
//! The duty comes from the `function` `F` of the power pin. For a related pin
//! `X_i` that `F` names it is `P(F(X_i = 0) != F(X_i = 1))`, the factor of
//! `D(X_i)` under "Propagation": the other distinct input nets are
//! independent with their `static_probability`, and pins tied to the net of
//! `X_i` change with it. It uses the activity of the nets as [`analyze`] has
//! them, so a net without one has the probability of
//! [`Netlist::default_activity`]. A related pin that `F` does not name, such
//! as the clock or reset of a flip-flop whose `function` is a state variable,
//! has duty 0.5.
//!
//! The arcs of a power pin are shared by toggle rate alone, every duty being
//! one, when the pin has no `function`, one that is `three_state`, longer
//! than [`MAX_FUNCTION_BYTES`] or outside the syntax of "Conditions", or when
//! `F` names a connected related pin and another name of `F` is not a
//! connected pin (an internal state variable) or `F` reads more than
//! [`MAX_FUNCTION_PINS`] nets. None of these is a diagnostic. A duty is not
//! conditioned on the `when` of the arc.
//!
//! Only edges with a positive rate require a lookup. Each selected table for
//! such an edge is evaluated once per instance with [`crate::liberty::evaluate`].
//!
//! ## Differential check
//!
//! `tests/power_openroad.rs` compares this model with `report_power` of
//! OpenROAD `26Q3-1510-g6cb3f2b704`, run as an external black box, on three
//! inverters and a two-input NAND whose tables are read between their
//! breakpoints (`cargo test --test power_openroad`; the committed capture is
//! `tests/fixtures/report_power_openroad.txt`; measured on an x86-64 Linux
//! host with the container image of that build). Leakage, internal and
//! switching power agree for every instance and in total; the largest
//! relative difference of the design is `8.2e-8`, the order of the single
//! precision round-off of the external program.
//!
//! The NAND declares its `function`, so the split above is compared too: its
//! `A` net toggles `0.25` times per cycle and is high with probability `0.4`,
//! and its `B` net `0.3` and `0.7`. The duties are `0.7` and `0.4`, the arcs
//! take `0.175/0.295` and `0.12/0.295` of its output transitions, and its
//! internal power agrees with `report_power`. Two conventions of the external
//! program differ from this
//! model by design and are kept out of that netlist: it counts the
//! capacitance of the driving pin in the load of its net, and it looks
//! `rise_power` up with the falling transition of the input and `fall_power`
//! with the rising one.
//!
//! The comparison on a routed SKY130 HD block (`docs/sky130-power.md`,
//! `scripts/sky130-power.sh`) shows two more on a full library. The external
//! program loads a net with the larger of `rise_capacitance` and
//! `fall_capacitance` of each receiver. Select [`PinCapacitance::MaxEdge`]
//! with [`analyze_with_pin_capacitance`] to use this convention. OpenROAD
//! reads the tables of the clock pins of an ideal clock at zero transition.
//!
//! # Lookup policy
//!
//! - An input-transition axis uses the net slew on the connected receiver
//!   named by `related_pin`. For a group on a receiver with no
//!   `related_pin`, that receiver supplies the slew. An input-transition
//!   axis requires a single identifiable input.
//! - A load axis uses the driven net of the power pin. A group on a
//!   receiver can use the load of the instance's sole driven output. If no
//!   unique output can be identified, analysis reports a diagnostic.
//! - A coordinate outside the breakpoints of its axis is clamped or
//!   extrapolated as the [`Boundary`] argument of [`analyze`] says.
//! - A disconnected or quiet power pin contributes no internal power. Its
//!   groups require neither arc selection nor condition pins.
//!
//! # Switching power
//!
//! A driven net draws `C_load * V_dd^2` from the supply on a rising edge and
//! nothing on a falling one, so each of its transitions costs half that:
//!
//! `P_switch = 0.5 * C_load * V_dd^2 * f_toggle`
//!
//! `C_load` is the wire capacitance of the net plus the selected
//! [`PinCapacitance`] of each receiver. The driving pin is excluded from the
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
//!
//! # Reports and PDN taps
//!
//! [`Summary`] is the bounded report of a [`Report`]: the component totals
//! of the design, the same totals over the slash-separated hierarchy of the
//! instance names, and the `k` instances with the highest total power. Every
//! sum is taken in ascending instance-name order, so the JSON its `Display`
//! renders is byte-identical for equivalent reports whatever their instance
//! order. [`current_taps`] turns the instances into the
//! [`CurrentTap`](crate::pdn::CurrentTap)s a PDN
//! [`Model`](crate::pdn::Model) draws from the nodes the caller maps them
//! to; [`current_waveforms`] turns them into the time-resolved currents of
//! an average cycle that a transient run takes instead, once the caller
//! says when each instance switches.

mod propagate;
mod report;
mod sensitise;
mod taps;
mod waveforms;

use std::collections::hash_map::Entry;
use std::collections::{BTreeMap, HashMap, HashSet};
use std::fmt;

use crate::liberty::{self, Boundary, Cell, Library, LookupError, Quantity};

pub use propagate::{
    propagate_activity, propagate_sequential_activity, DriverPin, Propagation,
    PropagationDiagnostic, PropagationDiagnostics, PropagationReason, MAX_FUNCTION_BYTES,
    MAX_FUNCTION_PINS,
};
pub use report::{HierarchyGroup, PowerTotal, RankedPower, Summary, SummaryError};
use sensitise::OutputFunction;
pub use taps::{current_taps, TapError, TapMapping};
pub use waveforms::{current_waveforms, SwitchingTiming, SwitchingWindow, Untimed, WaveformError};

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

/// Which Liberty capacitance a receiver contributes to its driven net.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum PinCapacitance {
    /// Use only `capacitance`. This is the policy of [`analyze`].
    #[default]
    Nominal,
    /// Take the larger of the declared rise and fall capacitances, the only
    /// edge if just one is present, or the nominal value if neither is present.
    MaxEdge,
}

impl PinCapacitance {
    /// The receiver's contribution in farads, or `None` if it is missing.
    /// For a hand-built pin, an invalid capacitance used by the policy is
    /// returned so analysis can report it against the instance and pin.
    pub fn farads(self, pin: &liberty::Pin) -> Option<f64> {
        if self == Self::Nominal {
            return pin.capacitance_f;
        }
        let edges = [pin.rise_capacitance_f, pin.fall_capacitance_f]
            .into_iter()
            .flatten();
        if let Some(invalid) = edges.clone().find(|&f| !is_non_negative(f)) {
            return Some(invalid);
        }
        edges.reduce(f64::max).or(pin.capacitance_f)
    }
}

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
        is_non_negative(self.toggles_per_s())
            && is_non_negative(rise_per_s)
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

impl Instance {
    fn connection(&self, pin: &str) -> Option<&Connection> {
        self.pins.iter().find(|connection| connection.pin == pin)
    }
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

    fn is_finite(&self) -> bool {
        self.leakage_w.is_finite()
            && self.internal_w.is_finite()
            && self.switching_w.is_finite()
            && self.total_w().is_finite()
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
    /// A receiver capacitance on a driven net is negative or non-finite.
    InvalidPinCapacitance {
        /// Instance name.
        instance: String,
        /// Pin name.
        pin: String,
        /// The capacitance in farads.
        capacitance_f: f64,
    },
    /// A driven receiver has no capacitance for the selected [`PinCapacitance`].
    MissingCapacitance {
        /// Instance name.
        instance: String,
        /// Pin name.
        pin: String,
    },
    /// Summing a driven net's wire and receiver capacitances overflowed.
    NonFiniteNetLoad {
        /// Net name.
        net: String,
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
    /// A slew-dependent group has no unique connected receiver for its slew.
    UnresolvedInputSlew {
        /// Instance name.
        instance: String,
        /// Power pin of the group.
        pin: String,
        /// Position of the group in the cell.
        group: usize,
    },
    /// A load-dependent group has no unique connected output for its load.
    UnresolvedOutputLoad {
        /// Instance name.
        instance: String,
        /// Power pin of the group.
        pin: String,
        /// Position of the group in the cell.
        group: usize,
    },
    /// An internal-power arc mixes implicit and explicit supplies.
    AmbiguousInternalPower {
        /// Instance name.
        instance: String,
        /// Power pin shared by the groups.
        pin: String,
    },
    /// Cell-wide and rail-specific leakage groups would overlap.
    MixedLeakageSupplies {
        /// Instance name.
        instance: String,
    },
    /// A whole-cell leakage value is negative or non-finite.
    InvalidCellLeakage {
        /// Instance name.
        instance: String,
        /// Index in the cell's leakage groups, or `None` for the resolved fallback.
        group: Option<usize>,
        /// The leakage power in watts.
        power_w: f64,
    },
    /// A power component or its sum is non-finite for an instance.
    NonFiniteInstancePower {
        /// Instance name.
        instance: String,
    },
    /// Adding an instance made a component or the design total non-finite.
    NonFiniteDesignPower {
        /// Instance whose contribution overflowed the running design total.
        instance: String,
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
                "capacitance {capacitance_f} F of pin {pin:?} of instance {instance:?} is not finite and non-negative"
            ),
            Self::MissingCapacitance { instance, pin } => write!(
                f,
                "pin {pin:?} of instance {instance:?} declares no capacitance"
            ),
            Self::NonFiniteNetLoad { net } => write!(f, "total load of net {net:?} is not finite"),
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
            Self::UnresolvedInputSlew {
                instance,
                pin,
                group,
            } => write!(
                f,
                "internal power group {group} of pin {pin:?} of instance {instance:?} requires a single connected input for its slew"
            ),
            Self::UnresolvedOutputLoad {
                instance,
                pin,
                group,
            } => write!(
                f,
                "internal power group {group} of pin {pin:?} of instance {instance:?} requires a single driven output for its load"
            ),
            Self::AmbiguousInternalPower { instance, pin } => write!(
                f,
                "internal power groups of pin {pin:?} of instance {instance:?} mix implicit and explicit supplies"
            ),
            Self::MixedLeakageSupplies { instance } => write!(
                f,
                "instance {instance:?} mixes cell-wide and rail-specific leakage groups"
            ),
            Self::InvalidCellLeakage { instance, group, power_w } => {
                write!(f, "instance {instance:?} has invalid whole-cell leakage {power_w} W ")?;
                match group {
                    Some(index) => write!(f, "in leakage group {index}"),
                    None => f.write_str("as its resolved cell leakage"),
                }
            }
            Self::NonFiniteInstancePower { instance } => {
                write!(f, "power of instance {instance:?} is not finite")
            }
            Self::NonFiniteDesignPower { instance } => {
                write!(f, "design power is not finite after adding instance {instance:?}")
            }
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

/// Computes the power of every instance of `netlist` and of the design
/// using nominal receiver pin capacitances.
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
    analyze_with_pin_capacitance(library, netlist, boundary, PinCapacitance::Nominal)
}

/// Computes power as [`analyze`] does, selecting the capacitance of each
/// receiver before summing the load for switching power and internal tables.
///
/// # Errors
///
/// Returns the bounded [`Diagnostics`] described by [`analyze`].
pub fn analyze_with_pin_capacitance(
    library: &Library,
    netlist: &Netlist,
    boundary: Boundary,
    pin_capacitance: PinCapacitance,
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
    let default_activity = if netlist.default_activity.is_valid() {
        netlist.default_activity
    } else {
        diagnostics.push(Diagnostic::InvalidActivity {
            net: None,
            activity: netlist.default_activity,
        });
        Activity::vectorless(0.0)
    };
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
        let activity = match net.activity {
            Some(activity) if activity.is_valid() => activity,
            Some(activity) => {
                diagnostics.push(Diagnostic::InvalidActivity {
                    net: Some(net.name.clone()),
                    activity,
                });
                Activity::vectorless(0.0)
            }
            None => default_activity,
        };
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
        nets.activity.push(activity);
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
                .and_then(|pin| pin_capacitance.farads(pin));
            match capacitance_f {
                Some(capacitance_f) if is_non_negative(capacitance_f) => load_f += capacitance_f,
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
        if net.wire_capacitance_f.is_finite() && !load_f.is_finite() {
            diagnostics.push(Diagnostic::NonFiniteNetLoad {
                net: net.name.clone(),
            });
        } else {
            nets.load_f[index] = Some(load_f);
        }
    }

    let mut cache = HashMap::new();
    let mut instances: Vec<InstancePower> = Vec::with_capacity(instance_count);
    for (index, instance) in netlist.instances.iter().enumerate() {
        let Some(cell) = cells[index] else {
            instances.push(InstancePower {
                instance: instance.name.clone(),
                power: Power::default(),
            });
            continue;
        };
        let groups: Vec<_> = cell
            .internal_power
            .iter()
            .enumerate()
            .filter_map(|(group, internal)| {
                let active = internal.pin.as_deref().is_none_or(|pin| {
                    instance
                        .connection(pin)
                        .and_then(|connection| nets.index.get(&connection.net))
                        .is_some_and(|&net| nets.activity[net].edge_rates() != (0.0, 0.0))
                });
                active.then_some(group)
            })
            .collect();
        let compiled = cache
            .entry((cell.name.as_str(), groups))
            .or_insert_with_key(|(_, groups)| Compiled::compile(cell, groups));
        let mut power = if compiled.problems.is_empty() {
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
        if !power.is_finite() {
            diagnostics.push(Diagnostic::NonFiniteInstancePower {
                instance: instance.name.clone(),
            });
            power = Power::default();
        }
        instances.push(InstancePower {
            instance: instance.name.clone(),
            power,
        });
    }

    let mut total = Power::default();
    for entry in &instances {
        total.leakage_w += entry.power.leakage_w;
        total.internal_w += entry.power.internal_w;
        total.switching_w += entry.power.switching_w;
        if !total.is_finite() {
            diagnostics.push(Diagnostic::NonFiniteDesignPower {
                instance: entry.instance.clone(),
            });
            break;
        }
    }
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
    compiled: &Compiled<'_>,
    nets: &Nets,
    supply_v: f64,
    boundary: Boundary,
    diagnostics: &mut Diagnostics,
) -> Power {
    let name = instance.name.as_str();
    let net_of = |pin: &str| {
        instance
            .connection(pin)
            .and_then(|connection| nets.index.get(&connection.net).copied())
    };

    let mut condition_nets = Vec::with_capacity(compiled.pins.len());
    for pin in &compiled.pins {
        let Some(net) = net_of(pin) else {
            diagnostics.push(Diagnostic::UnconnectedConditionPin {
                instance: name.to_owned(),
                pin: pin.clone(),
            });
            return Power::default();
        };
        condition_nets.push(net);
    }
    // Visit states in net order regardless of the order of the Liberty arcs.
    let mut signals = condition_nets.clone();
    signals.sort_unstable();
    signals.dedup();
    if signals.len() > MAX_CONDITION_PINS {
        diagnostics.push(Diagnostic::ConditionFanIn {
            instance: name.to_owned(),
            pins: signals.len(),
        });
        return Power::default();
    }

    let signal_of: Vec<_> = condition_nets
        .iter()
        .map(|net| signals.binary_search(net).unwrap())
        .collect();
    let probabilities: Vec<_> = signals
        .iter()
        .map(|&net| nets.activity[net].static_probability())
        .collect();
    let mut pin_arcs: Vec<Vec<_>> = compiled
        .internal
        .iter()
        .map(|(&power_pin, arcs)| {
            // The duty of every connected related pin, or `None` to share by
            // toggle rate alone.
            let duties = compiled.functions.get(power_pin).and_then(|function| {
                arcs.keys()
                    .flatten()
                    .filter(|&&pin| net_of(pin).is_some())
                    .map(|&pin| {
                        let probability = |net: usize| nets.activity[net].static_probability();
                        Some((pin, function.duty(pin, net_of, probability)?))
                    })
                    .collect::<Option<BTreeMap<_, _>>>()
            });
            arcs.iter()
                .map(|(pins, supplies)| {
                    let weight = pins
                        .iter()
                        .filter_map(|&pin| {
                            // An open pin has no net and no duty.
                            let net = net_of(pin)?;
                            let duty = duties.as_ref().map_or(1.0, |duties| duties[pin]);
                            Some(nets.activity[net].toggles_per_s() * duty)
                        })
                        .fold(0.0, f64::max);
                    InstanceArc {
                        weight,
                        supplies,
                        selected: Vec::with_capacity(supplies.len()),
                    }
                })
                .collect()
        })
        .collect();
    let mut weights = vec![0.0; cell.internal_power.len()];
    let mut high = vec![false; compiled.pins.len()];
    let mut leakage_w = 0.0;
    for state in 0..1usize << signals.len() {
        let mut weight = 1.0;
        for (signal, &probability) in probabilities.iter().enumerate() {
            weight *= if state & (1 << signal) == 0 {
                1.0 - probability
            } else {
                probability
            };
        }
        if weight == 0.0 {
            continue;
        }
        for (pin, &signal) in signal_of.iter().enumerate() {
            high[pin] = state & (1 << signal) != 0;
        }
        if !compiled.leakage.is_empty() {
            let mut selected = compiled
                .leakage
                .values()
                .filter_map(|groups| groups.select(&high))
                .peekable();
            if selected.peek().is_none() {
                leakage_w += weight * cell.leakage_power_w;
            } else {
                leakage_w += selected
                    .map(|group| weight * cell.state_leakage[group].power_w)
                    .sum::<f64>();
            }
        }
        for arcs in &mut pin_arcs {
            apportion_state(arcs, &high, weight, &mut weights);
        }
    }
    if cell.state_leakage.is_empty() {
        leakage_w = cell.leakage_power_w;
    }

    let driven_nets: Vec<_> = instance
        .pins
        .iter()
        .filter(|connection| connection.role == PinRole::Driver)
        .filter_map(|connection| nets.index.get(&connection.net).copied())
        .collect();
    let mut switching_w = 0.0;
    if supply_v.is_finite() && supply_v > 0.0 {
        for &net in &driven_nets {
            let toggles_per_s = nets.activity[net].toggles_per_s();
            if let Some(load_f) = nets.load_f[net].filter(|&load| is_non_negative(load)) {
                if load_f == 0.0 || toggles_per_s == 0.0 {
                    continue;
                }
                switching_w += 0.5 * load_f * supply_v * supply_v * toggles_per_s;
            }
        }
    }

    let mut internal_w = 0.0;
    for group in compiled.internal_group_indices() {
        let weight = weights[group];
        if weight == 0.0 {
            continue;
        }
        let internal = &cell.internal_power[group];
        let Some(pin) = internal.pin.as_deref() else {
            continue;
        };
        let Some(net) = net_of(pin) else {
            continue;
        };
        let (rise_per_s, fall_per_s) = nets.activity[net].edge_rates();
        let active_edges = [
            (Edge::Rise, rise_per_s, &internal.rise_power),
            (Edge::Fall, fall_per_s, &internal.fall_power),
        ]
        .into_iter()
        .filter(|(_, rate, _)| *rate > 0.0);
        let needs_coordinate = |quantity| {
            active_edges
                .clone()
                .flat_map(|(_, _, table)| &table.axes)
                .any(|axis| axis.variable.quantity() == quantity)
        };
        let mut slew_s = 0.0;
        if needs_coordinate(Quantity::Time) {
            let mut related_pins = internal.related_pins.iter().map(String::as_str);
            let slew_pin = related_pins.next().unwrap_or(pin);
            let slew_net = net_of(slew_pin).filter(|_| {
                related_pins.all(|related| related == slew_pin)
                    && instance
                        .connection(slew_pin)
                        .is_some_and(|connection| connection.role == PinRole::Receiver)
            });
            let Some(slew_net) = slew_net else {
                diagnostics.push(Diagnostic::UnresolvedInputSlew {
                    instance: name.to_owned(),
                    pin: pin.to_owned(),
                    group,
                });
                continue;
            };
            slew_s = nets.slew_s[slew_net];
        }
        let mut load_f = 0.0;
        if needs_coordinate(Quantity::Capacitance) {
            let load_net = match (instance.connection(pin), driven_nets.as_slice()) {
                (Some(connection), _) if connection.role == PinRole::Driver => net,
                (_, [output]) => *output,
                _ => {
                    diagnostics.push(Diagnostic::UnresolvedOutputLoad {
                        instance: name.to_owned(),
                        pin: pin.to_owned(),
                        group,
                    });
                    continue;
                }
            };
            let Some(load) = nets.load_f[load_net] else {
                continue;
            };
            load_f = load;
        }
        let mut group_power_w = 0.0;
        for (edge, rate, table) in active_edges {
            match liberty::evaluate(table, slew_s, load_f, boundary) {
                Ok(energy_j) => group_power_w += energy_j * (weight * rate),
                Err(source) => {
                    diagnostics.push(Diagnostic::Lookup {
                        instance: name.to_owned(),
                        pin: pin.to_owned(),
                        group,
                        edge,
                        source,
                    });
                    break;
                }
            }
        }
        internal_w += group_power_w;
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
    Xor(Box<Condition>, Box<Condition>),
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
            Self::Xor(left, right) => left.evaluate(high) ^ right.evaluate(high),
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
        while matches!(self.peek(), Some(b'|' | b'+')) {
            self.position += 1;
            let right = self.term()?;
            left = Condition::Or(Box::new(left), Box::new(right));
        }
        Ok(left)
    }

    fn term(&mut self) -> Result<Condition, usize> {
        let mut left = self.exclusive_or()?;
        while self.take_and() {
            let right = self.exclusive_or()?;
            left = Condition::And(Box::new(left), Box::new(right));
        }
        Ok(left)
    }

    fn take_and(&mut self) -> bool {
        match self.peek() {
            Some(b'&' | b'*') => {
                self.position += 1;
                true
            }
            // peek leaves the cursor at the next token. If it starts an
            // operand, the whitespace immediately before it supplies AND.
            Some(next) if is_name_byte(next) || matches!(next, b'!' | b'(') => self.source
                [..self.position]
                .last()
                .is_some_and(u8::is_ascii_whitespace),
            _ => false,
        }
    }

    fn exclusive_or(&mut self) -> Result<Condition, usize> {
        let mut left = self.factor()?;
        while self.peek() == Some(b'^') {
            self.position += 1;
            let right = self.factor()?;
            left = Condition::Xor(Box::new(left), Box::new(right));
        }
        Ok(left)
    }

    fn factor(&mut self) -> Result<Condition, usize> {
        let mut inverted = false;
        while self.peek() == Some(b'!') {
            self.position += 1;
            inverted = !inverted;
        }
        let operand = self.primary()?;
        while self.peek() == Some(b'\'') {
            self.position += 1;
            inverted = !inverted;
        }
        Ok(if inverted {
            Condition::Not(Box::new(operand))
        } else {
            operand
        })
    }

    fn primary(&mut self) -> Result<Condition, usize> {
        match self.peek() {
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

/// Alternative characterizations of the same contribution.
#[derive(Default)]
struct Groups {
    conditional: Vec<(usize, Condition)>,
    unconditional: Option<usize>,
}

impl Groups {
    fn insert(&mut self, group: usize, condition: Option<Condition>) {
        if let Some(condition) = condition {
            self.conditional.push((group, condition));
        } else {
            self.unconditional.get_or_insert(group);
        }
    }

    fn select(&self, high: &[bool]) -> Option<usize> {
        self.conditional
            .iter()
            .find_map(|(group, condition)| condition.evaluate(high).then_some(*group))
            .or(self.unconditional)
    }
}

type Supplies<'a> = BTreeMap<Option<&'a str>, Groups>;
type Arcs<'a> = BTreeMap<Vec<&'a str>, Supplies<'a>>;

struct InstanceArc<'a> {
    /// Toggle rate of the related pin times its duty.
    weight: f64,
    supplies: &'a Supplies<'a>,
    /// Group selected for each matching supply in the current state.
    selected: Vec<usize>,
}

fn apportion_state(
    arcs: &mut [InstanceArc<'_>],
    high: &[bool],
    probability: f64,
    weights: &mut [f64],
) {
    let mut max_weight = 0.0_f64;
    for arc in arcs.iter_mut() {
        arc.selected.clear();
        arc.selected.extend(
            arc.supplies
                .values()
                .filter_map(|groups| groups.select(high)),
        );
        if !arc.selected.is_empty() {
            max_weight = max_weight.max(arc.weight);
        }
    }
    // Scale before summing so even several f64::MAX rates yield finite shares.
    let relative = |weight| {
        if max_weight > 0.0 {
            weight / max_weight
        } else {
            1.0
        }
    };
    let matching = arcs.iter().filter(|arc| !arc.selected.is_empty());
    let total: f64 = matching.clone().map(|arc| relative(arc.weight)).sum();
    for arc in matching {
        let share = probability * (relative(arc.weight) / total);
        for &group in &arc.selected {
            weights[group] += share;
        }
    }
}

/// Parsed groups for a cell and a set of active power pins.
#[derive(Default)]
struct Compiled<'a> {
    leakage: Supplies<'a>,
    /// Indexed by power pin, related pin set and supply.
    internal: BTreeMap<&'a str, Arcs<'a>>,
    /// Functions of the power pins that several arcs share.
    functions: BTreeMap<&'a str, OutputFunction>,
    /// Distinct pins the conditions name, in first-appearance order.
    pins: Vec<String>,
    /// For each condition pin, the first condition that names it.
    condition_of: Vec<String>,
    /// Defects of the groups used by these instances.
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
    MixedInternalSupplies {
        pin: String,
    },
    MixedLeakageSupplies,
    InvalidCellLeakage {
        group: Option<usize>,
        power_w: f64,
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
            Self::MixedInternalSupplies { pin } => Diagnostic::AmbiguousInternalPower {
                instance: instance.to_owned(),
                pin: pin.clone(),
            },
            Self::MixedLeakageSupplies => Diagnostic::MixedLeakageSupplies {
                instance: instance.to_owned(),
            },
            Self::InvalidCellLeakage { group, power_w } => Diagnostic::InvalidCellLeakage {
                instance: instance.to_owned(),
                group: *group,
                power_w: *power_w,
            },
        }
    }
}

impl<'a> Compiled<'a> {
    /// Sum contributions in power pin, related pin and rail order.
    fn internal_group_indices(&self) -> impl Iterator<Item = usize> + '_ {
        self.internal
            .values()
            .flat_map(|arcs| arcs.values())
            .flat_map(|supplies| supplies.values())
            .flat_map(|groups| {
                groups
                    .conditional
                    .iter()
                    .map(|(index, _)| *index)
                    .chain(groups.unconditional)
            })
    }

    fn compile(cell: &'a Cell, groups: &[usize]) -> Self {
        let mut compiled = Self::default();
        if !is_non_negative(cell.leakage_power_w) {
            compiled.problems.push(Problem::InvalidCellLeakage {
                group: None,
                power_w: cell.leakage_power_w,
            });
        }
        for (index, group) in cell.state_leakage.iter().enumerate() {
            if group.related_pg_pin.is_none() && !is_non_negative(group.power_w) {
                compiled.problems.push(Problem::InvalidCellLeakage {
                    group: Some(index),
                    power_w: group.power_w,
                });
            }
            let condition = group
                .when
                .as_deref()
                .map(|when| compiled.condition(None, when));
            compiled
                .leakage
                .entry(group.related_pg_pin.as_deref())
                .or_default()
                .insert(index, condition);
        }
        if compiled.leakage.len() > 1 && compiled.leakage.contains_key(&None) {
            compiled.problems.push(Problem::MixedLeakageSupplies);
        }
        for &index in groups {
            let group = &cell.internal_power[index];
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
            let mut related_pins: Vec<_> = group.related_pins.iter().map(String::as_str).collect();
            related_pins.sort_unstable();
            related_pins.dedup();
            let condition = group
                .when
                .as_deref()
                .map(|when| compiled.condition(Some(pin), when));
            compiled
                .internal
                .entry(pin)
                .or_default()
                .entry(related_pins)
                .or_default()
                .entry(group.related_pg_pin.as_deref())
                .or_default()
                .insert(index, condition);
        }
        for (&pin, arcs) in &compiled.internal {
            if arcs.len() > 1 {
                if let Some(function) = cell.pin(pin).and_then(OutputFunction::parse) {
                    compiled.functions.insert(pin, function);
                }
            }
            if arcs
                .values()
                .any(|rails| rails.len() > 1 && rails.contains_key(&None))
            {
                compiled.problems.push(Problem::MixedInternalSupplies {
                    pin: pin.to_owned(),
                });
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
