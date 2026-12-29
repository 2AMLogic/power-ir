//! Zero-delay propagation of static probability and transition density
//! through gate functions and, optionally, single-bit sequential cells.

use std::collections::{BTreeMap, HashMap};
use std::fmt;
use std::rc::Rc;

mod sequential;
pub use sequential::propagate_sequential_activity;
use sequential::Register;

use super::{Activity, Condition, Instance, Netlist, PinRole, MAX_DIAGNOSTICS};
use crate::liberty::{Cell, Library};

/// Maximum number of distinct input nets of a function. The model enumerates
/// every state of them, so a wider function is [`PropagationReason::FanIn`].
pub const MAX_FUNCTION_PINS: usize = 16;

/// Maximum length in bytes of a `function` expression; a longer one is
/// [`PropagationReason::FunctionTooLong`].
pub const MAX_FUNCTION_BYTES: usize = 1024;

/// The pin driving a net.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DriverPin {
    /// Instance name.
    pub instance: String,
    /// Pin name.
    pub pin: String,
}

/// Why the activity of a driven net was not estimated.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PropagationReason {
    /// The library gives the driving pin no `function`, or does not define
    /// the cell or the pin.
    MissingFunction,
    /// The `function` is outside the syntax of `when` conditions, or is
    /// malformed, at this byte.
    UnsupportedFunction {
        /// Byte position of the defect.
        position: usize,
    },
    /// The driving pin is `three_state`.
    ThreeState,
    /// The `function` is longer than [`MAX_FUNCTION_BYTES`].
    FunctionTooLong {
        /// Length in bytes.
        bytes: usize,
    },
    /// The function names something that is not a pin of the cell connected
    /// to a net of the netlist.
    UnresolvedInput {
        /// The name in the function.
        pin: String,
    },
    /// The function reads more than [`MAX_FUNCTION_PINS`] distinct nets.
    FanIn {
        /// Number of distinct nets.
        nets: usize,
    },
    /// The net lies on a combinational cycle.
    CombinationalCycle,
    /// Sequential description outside the supported single-bit model.
    UnsupportedSequential,
    /// No clock can be traced to an annotated clock root (or no latch enable activity).
    UnknownClock,
    /// A component containing register feedback did not settle within the iteration bound.
    SequentialFeedback,
    /// The net has more than one driving pin.
    MultipleDrivers,
    /// An input net has an invalid activity, or the density overflowed.
    InvalidActivity,
}

/// One driven net that keeps the default activity, or whose register has an
/// unknown clock or enable while clear or preset forces the net.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PropagationDiagnostic {
    /// Net name.
    pub net: String,
    /// The driving pin; `None` when the net has several.
    pub driver: Option<DriverPin>,
    /// Why the net was not estimated.
    pub reason: PropagationReason,
}

impl fmt::Display for PropagationDiagnostic {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "net {:?}", self.net)?;
        if let Some(driver) = &self.driver {
            write!(
                f,
                " driven by pin {:?} of instance {:?}",
                driver.pin, driver.instance
            )?;
        }
        // A forced output keeps its estimate despite an unknown clock.
        if self.reason == PropagationReason::UnknownClock {
            f.write_str(": ")?;
        } else {
            f.write_str(" takes the default activity: ")?;
        }
        match &self.reason {
            PropagationReason::MissingFunction => f.write_str("no function"),
            PropagationReason::UnsupportedFunction { position } => {
                write!(f, "unsupported function at byte {position}")
            }
            PropagationReason::ThreeState => f.write_str("three-state output"),
            PropagationReason::FunctionTooLong { bytes } => write!(
                f,
                "function of {bytes} bytes, more than the {MAX_FUNCTION_BYTES} supported"
            ),
            PropagationReason::UnresolvedInput { pin } => {
                write!(f, "function input {pin:?} is unresolved")
            }
            PropagationReason::FanIn { nets } => write!(
                f,
                "function of {nets} nets, more than the {MAX_FUNCTION_PINS} supported"
            ),
            PropagationReason::CombinationalCycle => f.write_str("combinational cycle"),
            PropagationReason::UnsupportedSequential => f.write_str("unsupported sequential model"),
            PropagationReason::UnknownClock => f.write_str("unknown clock or enable activity"),
            PropagationReason::SequentialFeedback => {
                f.write_str("sequential feedback did not settle")
            }
            PropagationReason::MultipleDrivers => f.write_str("multiple drivers"),
            PropagationReason::InvalidActivity => f.write_str("invalid input activity"),
        }
    }
}

/// The diagnostics of one propagation, at most [`MAX_DIAGNOSTICS`] of them,
/// in ascending net-name order.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct PropagationDiagnostics {
    /// The first diagnostics in net-name order.
    pub items: Vec<PropagationDiagnostic>,
    /// Diagnostics beyond [`MAX_DIAGNOSTICS`].
    pub omitted: usize,
}

/// Estimated activity and diagnostics from combinational or sequential propagation.
#[derive(Debug, Clone, PartialEq)]
pub struct Propagation {
    /// The input netlist with [`super::Net::activity`] set on every net that
    /// was estimated. Annotated nets are unchanged and the others stay `None`.
    pub netlist: Netlist,
    /// Driven nets that could not be estimated.
    pub diagnostics: PropagationDiagnostics,
}

type Reason = PropagationReason;
type Parsed = Result<Rc<(Condition, Vec<String>)>, Reason>;

struct Node {
    model: Model,
    signals: Vec<usize>,
    driver: DriverPin,
}

enum Model {
    Gate(Expression),
    Storage(Box<Register>),
}

/// Values of a net during propagation. Only a declared oscillator or a
/// function sensitive to a clock can supply a sampling rate.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Signal {
    activity: Activity,
    clock_toggles: Option<f64>,
    uses_default: bool,
    /// Forced by clear or preset although its clock or enable is unknown.
    unclocked: bool,
}

impl Signal {
    fn data(activity: Activity) -> Self {
        Self {
            activity,
            clock_toggles: None,
            uses_default: false,
            unclocked: false,
        }
    }
}

/// Estimates the activity of every combinationally driven net of `netlist`
/// that has none, from the output functions of `library`.
///
/// The parent module documents the model. This never fails: a net it cannot
/// estimate keeps the default activity and is reported in
/// [`Propagation::diagnostics`]. It does not validate the netlist; that is
/// [`super::analyze`]'s job on [`Propagation::netlist`].
pub fn propagate_activity(library: &Library, netlist: &Netlist) -> Propagation {
    propagate(library, netlist, None)
}

fn propagate(library: &Library, netlist: &Netlist, clocks: Option<&[&str]>) -> Propagation {
    let mut index: HashMap<&str, usize> = HashMap::with_capacity(netlist.nets.len());
    for (position, net) in netlist.nets.iter().enumerate() {
        index.entry(net.name.as_str()).or_insert(position);
    }
    // The first driving pin of each net and the number of them.
    let mut drivers: Vec<Option<(&Instance, &str, usize)>> = vec![None; netlist.nets.len()];
    for instance in &netlist.instances {
        for connection in &instance.pins {
            if connection.role != PinRole::Driver {
                continue;
            }
            if let Some(&net) = index.get(connection.net.as_str()) {
                drivers[net]
                    .get_or_insert((instance, connection.pin.as_str(), 0))
                    .2 += 1;
            }
        }
    }

    let mut found = BTreeMap::new();
    let mut parsed = HashMap::new();
    let mut nodes = Vec::with_capacity(drivers.len());
    for (net, driven) in drivers.into_iter().enumerate() {
        let mut node = None;
        if let (None, Some((instance, pin, count))) = (netlist.nets[net].activity, driven) {
            let driver = DriverPin {
                instance: instance.name.clone(),
                pin: pin.to_owned(),
            };
            let cell = library.cell(&instance.cell);
            if count > 1 {
                found.insert(net, (None, Reason::MultipleDrivers));
            } else if clocks.is_some() || !cell.is_some_and(|cell| cell.sequential) {
                let model = cell.ok_or(Reason::MissingFunction).and_then(|cell| {
                    let pins = Pins {
                        cell,
                        instance,
                        index: &index,
                    };
                    Model::bind(&pins, pin, clocks.is_some(), &mut parsed)
                });
                match model {
                    Ok(model) => {
                        let signals = match &model {
                            Model::Storage(reg) => reg.nets(),
                            Model::Gate(expr) => expr.bindings.nets.clone(),
                        };
                        node = Some(Node {
                            model,
                            signals,
                            driver,
                        })
                    }
                    Err(reason) => {
                        found.insert(net, (Some(driver), reason));
                    }
                }
            }
        }
        nodes.push(node);
    }

    // Cut storage edges first. A real combinational loop can live inside a
    // larger register-feedback component and must retain its own diagnostic.
    let comb = components(nodes.len(), |net| match &nodes[net] {
        Some(Node {
            model: Model::Gate(_),
            signals,
            ..
        }) => signals,
        _ => &[],
    });
    for component in comb.iter().filter(|c| c.cyclic) {
        for &net in &component.nets {
            let driver = nodes[net].take().expect("cycle member has a driver").driver;
            found.insert(net, (Some(driver), Reason::CombinationalCycle));
        }
    }

    let mut values: Vec<_> = netlist
        .nets
        .iter()
        .map(|net| net.activity.map(Signal::data))
        .collect();
    let order = if let Some(clocks) = clocks {
        for clock in clocks {
            if let Some(signal) = index.get(clock).and_then(|&i| values[i].as_mut()) {
                signal.clock_toggles = Some(signal.activity.toggles_per_s());
            }
        }
        components(nodes.len(), |net| {
            nodes[net].as_ref().map_or(&[], |n| n.signals.as_slice())
        })
    } else {
        comb
    };
    for component in order {
        if nodes[component.nets[0]].is_none() {
            continue;
        }
        let result = component.solve(&nodes, &mut values, netlist.default_activity);
        for (net, value) in component.nets.into_iter().zip(result) {
            values[net] = value.as_ref().ok().copied();
            let reason = match value {
                Ok(signal) => signal.unclocked.then_some(Reason::UnknownClock),
                Err(reason) => Some(reason),
            };
            if let Some(reason) = reason {
                let driver = &nodes[net]
                    .as_ref()
                    .expect("estimated net has a driver")
                    .driver;
                found.insert(net, (Some(driver.clone()), reason));
            }
        }
    }

    let mut estimated = netlist.clone();
    for (net, value) in estimated.nets.iter_mut().zip(values) {
        net.activity = value.map(|signal| signal.activity);
    }
    let mut items: Vec<_> = found
        .into_iter()
        .map(|(net, (driver, reason))| PropagationDiagnostic {
            net: netlist.nets[net].name.clone(),
            driver,
            reason,
        })
        .collect();
    items.sort_by(|left, right| left.net.cmp(&right.net));
    let omitted = items.len().saturating_sub(MAX_DIAGNOSTICS);
    items.truncate(MAX_DIAGNOSTICS);
    Propagation {
        netlist: estimated,
        diagnostics: PropagationDiagnostics { items, omitted },
    }
}

impl Model {
    fn bind<'a>(
        pins: &Pins<'a>,
        pin: &str,
        sequential: bool,
        parsed: &mut HashMap<&'a str, Parsed>,
    ) -> Result<Self, Reason> {
        let pin = pins.cell.pin(pin).ok_or(Reason::MissingFunction)?;
        if sequential && pin.state_function {
            return Err(Reason::UnsupportedSequential);
        }
        if pin.three_state {
            return Err(Reason::ThreeState);
        }
        if pins.cell.sequential {
            return Ok(Self::Storage(Box::new(Register::bind(pins, pin, parsed)?)));
        }
        let source = pin.function.as_deref().ok_or(Reason::MissingFunction)?;
        Ok(Self::Gate(Expression::bind(source, pins, None, parsed)?))
    }

    fn evaluate(&self, values: &[Option<Signal>], default: Activity) -> Result<Signal, Reason> {
        match self {
            Self::Gate(expr) => expr.evaluate(values, default),
            Self::Storage(register) => register.evaluate(values, default),
        }
    }
}

struct Component {
    nets: Vec<usize>,
    cyclic: bool,
}

impl Component {
    fn solve(
        &self,
        nodes: &[Option<Node>],
        values: &mut [Option<Signal>],
        default: Activity,
    ) -> Vec<Result<Signal, Reason>> {
        for _ in 0..sequential::MAX_ITERATIONS {
            let next: Vec<_> = self
                .nets
                .iter()
                .map(|&net| {
                    nodes[net]
                        .as_ref()
                        .expect("estimated net has a driver")
                        .model
                        .evaluate(values, default)
                })
                .collect();
            if !self.cyclic
                || self
                    .nets
                    .iter()
                    .zip(&next)
                    .all(|(&net, new)| sequential::settled(values[net], new.as_ref().ok().copied()))
            {
                return next;
            }
            for (&net, result) in self.nets.iter().zip(next) {
                values[net] = result.ok();
            }
        }
        vec![Err(Reason::SequentialFeedback); self.nets.len()]
    }
}

fn condition(source: &str, names: &mut Vec<String>) -> Result<Condition, Reason> {
    if source.len() > MAX_FUNCTION_BYTES {
        return Err(Reason::FunctionTooLong {
            bytes: source.len(),
        });
    }
    Condition::parse(source, names).map_err(|position| Reason::UnsupportedFunction { position })
}

fn parse(source: &str) -> Parsed {
    let mut names = Vec::new();
    let expr = condition(source, &mut names)?;
    Ok(Rc::new((expr, names)))
}

struct Pins<'a> {
    cell: &'a Cell,
    instance: &'a Instance,
    index: &'a HashMap<&'a str, usize>,
}

impl Pins<'_> {
    fn net(&self, name: &str) -> Result<usize, Reason> {
        self.cell
            .pin(name)
            .and_then(|_| self.instance.connection(name))
            .and_then(|connection| self.index.get(connection.net.as_str()).copied())
            .ok_or_else(|| Reason::UnresolvedInput {
                pin: name.to_owned(),
            })
    }
}

enum Input {
    Net(usize),
    State(usize),
}

struct Bindings {
    nets: Vec<usize>,
    inputs: Vec<Input>,
}

impl Bindings {
    fn new(names: &[String], pins: &Pins, variables: Option<&[String; 2]>) -> Result<Self, Reason> {
        let mut nets = Vec::new();
        let mut inputs = Vec::new();
        for name in names {
            if let Some(bit) = variables.and_then(|v| v.iter().position(|s| s == name)) {
                inputs.push(Input::State(bit));
            } else {
                let net = pins.net(name)?;
                nets.push(net);
                inputs.push(Input::Net(net));
            }
        }
        nets.sort_unstable();
        nets.dedup();
        if nets.len() > MAX_FUNCTION_PINS {
            return Err(Reason::FanIn { nets: nets.len() });
        }
        for input in &mut inputs {
            if let Input::Net(net) = input {
                *net = nets.partition_point(|s| s < net);
            }
        }
        Ok(Self { nets, inputs })
    }

    fn assign(&self, high: &mut [bool], word: usize, state: [bool; 2]) {
        for (value, input) in high.iter_mut().zip(&self.inputs) {
            *value = match *input {
                Input::State(bit) => state[bit],
                Input::Net(bit) => word & (1 << bit) != 0,
            };
        }
    }

    fn signals(&self, values: &[Option<Signal>], default: Activity) -> Vec<Signal> {
        self.nets
            .iter()
            .map(|&net| {
                values[net].unwrap_or(Signal {
                    activity: default,
                    clock_toggles: None,
                    uses_default: true,
                    unclocked: false,
                })
            })
            .collect()
    }
}

struct Expression {
    syntax: Rc<(Condition, Vec<String>)>,
    bindings: Bindings,
}

impl Expression {
    fn bind<'a>(
        source: &'a str,
        pins: &Pins,
        variables: Option<&[String; 2]>,
        parsed: &mut HashMap<&'a str, Parsed>,
    ) -> Result<Self, Reason> {
        let syntax = parsed
            .entry(source)
            .or_insert_with(|| parse(source))
            .clone()?;
        let bindings = Bindings::new(&syntax.1, pins, variables)?;
        Ok(Self { syntax, bindings })
    }

    fn table(&self, q: bool) -> Vec<bool> {
        let mut high = vec![false; self.bindings.inputs.len()];
        (0..1usize << self.bindings.nets.len())
            .map(|word| {
                self.bindings.assign(&mut high, word, [q, !q]);
                self.syntax.0.evaluate(&high)
            })
            .collect()
    }

    fn evaluate(&self, values: &[Option<Signal>], default: Activity) -> Result<Signal, Reason> {
        evaluate(&self.table(false), &self.bindings.signals(values, default))
    }
}

/// Probability of an assignment over every signal but `skipped`.
fn weight(state: usize, inputs: &[Signal], skipped: Option<usize>) -> f64 {
    inputs
        .iter()
        .enumerate()
        .filter(|&(i, _)| Some(i) != skipped)
        .map(|(i, input)| {
            let p = input.activity.static_probability();
            if state & (1 << i) == 0 {
                1.0 - p
            } else {
                p
            }
        })
        .product()
}

fn probability(table: &[bool], inputs: &[Signal], level: bool) -> f64 {
    table
        .iter()
        .enumerate()
        .filter(|&(_, &bit)| bit == level)
        .map(|(word, _)| weight(word, inputs, None))
        .sum::<f64>()
        .min(1.0)
}

fn evaluate(table: &[bool], inputs: &[Signal]) -> Result<Signal, Reason> {
    if !inputs.iter().all(|s| s.activity.is_valid()) {
        return Err(Reason::InvalidActivity);
    }
    let probability = probability(table, inputs, true);
    let mut clock_toggles = None;
    let mut clock_selected = false;
    let mut uses_default = false;
    let mut toggles_per_s = 0.0;
    for (signal, input) in inputs.iter().enumerate() {
        let bit = 1 << signal;
        let mut changing = (0..table.len())
            .filter(|&state| state & bit == 0 && table[state] != table[state | bit])
            .peekable();
        if changing.peek().is_none() {
            continue;
        }
        let sensitized = changing
            .map(|state| weight(state, inputs, Some(signal)))
            .sum::<f64>()
            .min(1.0);
        uses_default |= input.uses_default && sensitized > 0.0;
        clock_selected |= input.clock_toggles.is_some() && sensitized > 0.0;
        if let Some(rate) = input.clock_toggles {
            *clock_toggles.get_or_insert(0.0) += sensitized * rate;
        }
        toggles_per_s += sensitized * input.activity.toggles_per_s();
    }
    // With no clock input selected, only a provably static output (a closed
    // gate) is a stopped clock. Anything else comes from an unresolved source.
    if !clock_selected && (uses_default || toggles_per_s > 0.0) {
        clock_toggles = None;
    }
    let activity = Activity::Aggregate {
        toggles_per_s,
        static_probability: probability,
    };
    activity
        .is_valid()
        .then_some(Signal {
            activity,
            clock_toggles,
            uses_default,
            unclocked: false,
        })
        .ok_or(Reason::InvalidActivity)
}

/// The strongly connected components of the graph from each node to the nets
/// it reads, each after every component it reads (R. Tarjan, "Depth-first
/// search and linear graph algorithms", SIAM J. Comput. 1(2), 1972). The
/// traversal keeps its own stack, so a long chain cannot overflow.
fn components<'a>(count: usize, reads: impl Fn(usize) -> &'a [usize]) -> Vec<Component> {
    const UNSEEN: usize = usize::MAX;
    const DONE: usize = usize::MAX - 1;
    let mut order = vec![UNSEEN; count];
    let mut low = vec![0; count];
    let mut stack = Vec::new();
    let mut path: Vec<(usize, usize)> = Vec::new();
    let mut components = Vec::new();
    let mut seen = 0;
    for root in 0..count {
        if order[root] != UNSEEN {
            continue;
        }
        path.push((root, 0));
        while let Some(&mut (net, ref mut next)) = path.last_mut() {
            if *next == 0 && order[net] == UNSEEN {
                order[net] = seen;
                low[net] = seen;
                seen += 1;
                stack.push(net);
            }
            if let Some(&input) = reads(net).get(*next) {
                *next += 1;
                match order[input] {
                    UNSEEN => path.push((input, 0)),
                    DONE => {}
                    reached => low[net] = low[net].min(reached),
                }
                continue;
            }
            path.pop();
            if let Some(&(parent, _)) = path.last() {
                low[parent] = low[parent].min(low[net]);
            }
            if low[net] == order[net] {
                let start = stack.iter().rposition(|&member| member == net).unwrap_or(0);
                let component = stack.split_off(start);
                for &member in &component {
                    order[member] = DONE;
                }
                let cyclic = component.len() > 1 || reads(net).contains(&net);
                components.push(Component {
                    nets: component,
                    cyclic,
                });
            }
        }
    }
    components
}
