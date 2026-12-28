//! Zero-delay propagation of static probability and transition density
//! through combinational cells. The model is documented on the parent module.

use std::collections::{BTreeMap, HashMap};
use std::fmt;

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
    /// The net has more than one driving pin.
    MultipleDrivers,
    /// An input net has an invalid activity, or the density overflowed.
    InvalidActivity,
}

/// One net that keeps the default activity although a pin drives it.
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
        f.write_str(" takes the default activity: ")?;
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

/// The result of [`propagate_activity`].
#[derive(Debug, Clone, PartialEq)]
pub struct Propagation {
    /// The input netlist with [`super::Net::activity`] set on every net that
    /// was estimated. Annotated nets are unchanged and the others stay `None`.
    pub netlist: Netlist,
    /// Driven nets that could not be estimated.
    pub diagnostics: PropagationDiagnostics,
}

/// A parsed function and the names it reads.
type Function = Result<(Condition, Vec<String>), PropagationReason>;

/// The function of one net to estimate.
struct Node {
    /// Index into the parsed functions.
    function: usize,
    /// Distinct input nets, in ascending net order.
    signals: Vec<usize>,
    /// Position in `signals` of each name of the function.
    signal_of: Vec<usize>,
    driver: DriverPin,
}

/// Estimates the activity of every combinationally driven net of `netlist`
/// that has none, from the output functions of `library`.
///
/// The parent module documents the model. This never fails: a net it cannot
/// estimate keeps the default activity and is reported in
/// [`Propagation::diagnostics`]. It does not validate the netlist; that is
/// [`super::analyze`]'s job on [`Propagation::netlist`].
pub fn propagate_activity(library: &Library, netlist: &Netlist) -> Propagation {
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
    let mut functions: Vec<Function> = Vec::new();
    let mut parsed: HashMap<(&str, &str), usize> = HashMap::new();
    let mut nodes: Vec<Option<Node>> = Vec::with_capacity(netlist.nets.len());
    for (net, driver) in drivers.into_iter().enumerate() {
        let mut node = None;
        if let (None, Some((instance, pin, count))) = (netlist.nets[net].activity, driver) {
            let driver = DriverPin {
                instance: instance.name.clone(),
                pin: pin.to_owned(),
            };
            let cell = library.cell(&instance.cell);
            if count > 1 {
                found.insert(net, (None, PropagationReason::MultipleDrivers));
            } else if !cell.is_some_and(|cell| cell.sequential) {
                let function = *parsed
                    .entry((instance.cell.as_str(), pin))
                    .or_insert_with(|| {
                        functions.push(parse_function(cell, pin));
                        functions.len() - 1
                    });
                match resolve(&functions[function], cell, instance, &index) {
                    Ok((signals, signal_of)) => {
                        node = Some(Node {
                            function,
                            signals,
                            signal_of,
                            driver,
                        });
                    }
                    Err(reason) => {
                        found.insert(net, (Some(driver), reason));
                    }
                }
            }
        }
        nodes.push(node);
    }

    let mut estimated = netlist.clone();
    // Components arrive with every net they read before them.
    for component in components(&nodes) {
        let cyclic = component.len() > 1
            || nodes[component[0]]
                .as_ref()
                .is_some_and(|node| node.signals.contains(&component[0]));
        for net in component {
            let Some(node) = &nodes[net] else {
                continue;
            };
            let reason = if cyclic {
                PropagationReason::CombinationalCycle
            } else {
                let Ok((function, _)) = &functions[node.function] else {
                    continue;
                };
                let inputs: Vec<_> = node
                    .signals
                    .iter()
                    .map(|&input| {
                        estimated.nets[input]
                            .activity
                            .unwrap_or(netlist.default_activity)
                    })
                    .collect();
                match evaluate(function, &node.signal_of, &inputs) {
                    Some(activity) => {
                        estimated.nets[net].activity = Some(activity);
                        continue;
                    }
                    None => PropagationReason::InvalidActivity,
                }
            };
            found.insert(net, (Some(node.driver.clone()), reason));
        }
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

/// The function of `pin` of `cell`, parsed.
fn parse_function(cell: Option<&Cell>, pin: &str) -> Function {
    let pin = cell
        .and_then(|cell| cell.pin(pin))
        .ok_or(PropagationReason::MissingFunction)?;
    if pin.three_state {
        return Err(PropagationReason::ThreeState);
    }
    let source = pin
        .function
        .as_deref()
        .ok_or(PropagationReason::MissingFunction)?;
    if source.len() > MAX_FUNCTION_BYTES {
        return Err(PropagationReason::FunctionTooLong {
            bytes: source.len(),
        });
    }
    let mut names = Vec::new();
    let function = Condition::parse(source, &mut names)
        .map_err(|position| PropagationReason::UnsupportedFunction { position })?;
    Ok((function, names))
}

/// The distinct nets `function` reads on `instance`, and the net of each of
/// its names.
fn resolve(
    function: &Function,
    cell: Option<&Cell>,
    instance: &Instance,
    index: &HashMap<&str, usize>,
) -> Result<(Vec<usize>, Vec<usize>), PropagationReason> {
    let (_, names) = function.as_ref().map_err(Clone::clone)?;
    let nets = names
        .iter()
        .map(|name| {
            cell.and_then(|cell| cell.pin(name))
                .and_then(|_| instance.connection(name))
                .and_then(|connection| index.get(connection.net.as_str()).copied())
                .ok_or_else(|| PropagationReason::UnresolvedInput { pin: name.clone() })
        })
        .collect::<Result<Vec<_>, _>>()?;
    let mut signals = nets.clone();
    signals.sort_unstable();
    signals.dedup();
    if signals.len() > MAX_FUNCTION_PINS {
        return Err(PropagationReason::FanIn {
            nets: signals.len(),
        });
    }
    let signal_of = nets
        .iter()
        .map(|net| signals.partition_point(|signal| signal < net))
        .collect();
    Ok((signals, signal_of))
}

/// The activity of `function` over independent signals of activity `inputs`;
/// `None` when an input is invalid or the density is not finite.
fn evaluate(function: &Condition, signal_of: &[usize], inputs: &[Activity]) -> Option<Activity> {
    if !inputs.iter().all(Activity::is_valid) {
        return None;
    }
    let mut high = vec![false; signal_of.len()];
    let table: Vec<bool> = (0..1usize << inputs.len())
        .map(|state| {
            for (value, &signal) in high.iter_mut().zip(signal_of) {
                *value = state & (1 << signal) != 0;
            }
            function.evaluate(&high)
        })
        .collect();
    // Probability of `state` over every signal but `skipped`.
    let weight = |state: usize, skipped: Option<usize>| {
        inputs
            .iter()
            .enumerate()
            .filter(|&(signal, _)| Some(signal) != skipped)
            .map(|(signal, input)| {
                if state & (1 << signal) == 0 {
                    1.0 - input.static_probability()
                } else {
                    input.static_probability()
                }
            })
            .product::<f64>()
    };
    let probability: f64 = (0..table.len())
        .filter(|&state| table[state])
        .map(|state| weight(state, None))
        .sum();
    let mut toggles_per_s = 0.0;
    for (signal, input) in inputs.iter().enumerate() {
        let bit = 1 << signal;
        let sensitized: f64 = (0..table.len())
            .filter(|&state| state & bit == 0 && table[state] != table[state | bit])
            .map(|state| weight(state, Some(signal)))
            .sum();
        toggles_per_s += sensitized.min(1.0) * input.toggles_per_s();
    }
    let activity = Activity::Aggregate {
        toggles_per_s,
        // Round-off can carry the sum of the state probabilities past one.
        static_probability: probability.min(1.0),
    };
    activity.is_valid().then_some(activity)
}

/// The strongly connected components of the graph from each node to the nets
/// it reads, each after every component it reads (R. Tarjan, "Depth-first
/// search and linear graph algorithms", SIAM J. Comput. 1(2), 1972). The
/// traversal keeps its own stack, so a long chain cannot overflow.
fn components(nodes: &[Option<Node>]) -> Vec<Vec<usize>> {
    const UNSEEN: usize = usize::MAX;
    const DONE: usize = usize::MAX - 1;
    let reads = |net: usize| {
        nodes[net]
            .as_ref()
            .map_or(&[][..], |node| node.signals.as_slice())
    };
    let mut order = vec![UNSEEN; nodes.len()];
    let mut low = vec![0; nodes.len()];
    let mut stack = Vec::new();
    let mut path: Vec<(usize, usize)> = Vec::new();
    let mut components = Vec::new();
    let mut seen = 0;
    for root in 0..nodes.len() {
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
                components.push(component);
            }
        }
    }
    components
}
