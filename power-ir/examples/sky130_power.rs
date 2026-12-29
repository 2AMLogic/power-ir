//! Compares `power_ir::power` with OpenROAD `report_power` on a routed SKY130
//! HD block. `scripts/sky130-power.sh` prepares the inputs and runs it; the
//! method and the recorded result are in `docs/sky130-power.md`.
//!
//! OpenROAD runs as an outside program only: this file writes its own Tcl,
//! starts the program and reads what it prints.

use std::collections::{BTreeMap, HashMap};
use std::fmt::Write as _;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

use power_ir::liberty::{evaluate, Boundary, Library, Quantity};
use power_ir::power::{
    analyze, propagate_activity, Activity, Connection, Instance, Net, Netlist, PinRole, Power,
};
use power_ir::{spef, verilog};
use serde::Deserialize;

type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

const SUPPLY_V: f64 = 1.8;
const PERIOD_S: f64 = 10e-9;
/// The clock net of the block, which the SDC constrains.
const CLOCK: &str = "clk";

struct Args {
    lib: PathBuf,
    lefs: Vec<PathBuf>,
    netlist: PathBuf,
    spef: PathBuf,
    sdc: PathBuf,
    top: String,
    openroad: PathBuf,
    out: PathBuf,
}

fn args() -> Result<Args> {
    let mut values: HashMap<String, Vec<String>> = HashMap::new();
    let mut argv = std::env::args().skip(1);
    while let Some(flag) = argv.next() {
        let value = argv.next().ok_or_else(|| format!("{flag} needs a value"))?;
        values.entry(flag).or_default().push(value);
    }
    let one = |flag: &str| -> Result<PathBuf> {
        Ok(values
            .get(flag)
            .and_then(|v| v.first())
            .ok_or_else(|| format!("missing {flag}"))?
            .into())
    };
    Ok(Args {
        lib: one("--lib")?,
        lefs: values
            .get("--lef")
            .ok_or("missing --lef")?
            .iter()
            .map(PathBuf::from)
            .collect(),
        netlist: one("--netlist")?,
        spef: one("--spef")?,
        sdc: one("--sdc")?,
        top: one("--top")?.to_string_lossy().into_owned(),
        openroad: one("--openroad")?,
        out: one("--out")?,
    })
}

/// FNV-1a, so that the activity of a net depends on its name alone.
fn hash(name: &str) -> u64 {
    name.bytes().fold(0xcbf2_9ce4_8422_2325, |h, b| {
        (h ^ u64::from(b)).wrapping_mul(0x0000_0100_0000_01b3)
    })
}

/// Toggles per clock cycle and static probability of a net.
fn activity_of(net: &str, constant: Option<f64>) -> (f64, f64) {
    if let Some(level) = constant {
        return (0.0, level);
    }
    if net == CLOCK {
        return (2.0, 0.5);
    }
    let h = hash(net);
    // 0.02 ..= 0.50 transitions per cycle and 0.10 ..= 0.90 high.
    (
        0.02 * (1 + h % 25) as f64,
        0.1 + 0.05 * ((h >> 32) % 17) as f64,
    )
}

/// The pins and ports on each net, as the external program names them.
struct Topology {
    /// Per net: `(instance, pin, role)`.
    pins: Vec<Vec<(usize, String, PinRole)>>,
    /// Per net: whether it is an input port of the module.
    input_port: Vec<bool>,
}

fn topology(netlist: &Netlist, inputs: &[String]) -> Topology {
    let index: HashMap<&str, usize> = netlist
        .nets
        .iter()
        .enumerate()
        .map(|(i, n)| (n.name.as_str(), i))
        .collect();
    let mut pins = vec![Vec::new(); netlist.nets.len()];
    for (i, instance) in netlist.instances.iter().enumerate() {
        for c in &instance.pins {
            pins[index[c.net.as_str()]].push((i, c.pin.clone(), c.role));
        }
    }
    let input_port = netlist
        .nets
        .iter()
        .map(|n| is_port_bit(inputs, &n.name))
        .collect();
    Topology { pins, input_port }
}

/// The names of the ports of one direction, `"input "` or `"output "`.
fn ports(verilog: &str, direction: &str) -> Vec<String> {
    verilog
        .lines()
        .filter_map(|line| line.trim().strip_prefix(direction))
        .filter_map(|rest| {
            rest.trim_end_matches(';')
                .split_whitespace()
                .last()
                .map(str::to_owned)
        })
        .collect()
}

fn is_port_bit(ports: &[String], net: &str) -> bool {
    let base = net.split('[').next().unwrap_or_default();
    ports.iter().any(|p| p == base)
}

/// The load of `set_load -pin_load <pF> [all_outputs]`.
fn output_load_pf(sdc: &str) -> Result<f64> {
    Ok(sdc
        .lines()
        .find_map(|l| {
            l.trim()
                .strip_prefix("set_load -pin_load ")?
                .strip_suffix(" [all_outputs]")
        })
        .ok_or("the SDC states no load on all outputs")?
        .trim()
        .parse()?)
}

/// `library` with the capacitance of every pin replaced by the larger of its
/// `rise_capacitance` and `fall_capacitance`, in picofarads in this file:
/// what the external program was observed to load a net with.
fn larger_edge_capacitance(library: &Library, source: &str) -> Result<Library> {
    let mut larger: HashMap<(&str, &str), f64> = HashMap::new();
    let (mut cell, mut pin) = ("", "");
    for line in source.lines().map(str::trim) {
        let quoted = || line.split('"').nth(1).unwrap_or_default();
        if line.starts_with("cell (") {
            cell = quoted();
        } else if line.starts_with("pin (") {
            pin = quoted();
        } else if line.starts_with("rise_capacitance :") || line.starts_with("fall_capacitance :") {
            let value: f64 = line
                .split(':')
                .nth(1)
                .unwrap_or_default()
                .trim_end_matches(';')
                .trim()
                .parse()?;
            let entry = larger.entry((cell, pin)).or_insert(0.0);
            *entry = entry.max(value * 1e-12);
        }
    }
    let mut library = library.clone();
    for c in &mut library.cells {
        for p in &mut c.pins {
            if let Some(&value) = larger.get(&(c.name.as_str(), p.name.as_str())) {
                p.capacitance_f = Some(value);
            }
        }
    }
    Ok(library)
}

/// The probability that the output `out` of `cell` follows a change of its
/// input `related`, over the inputs as connected: `propagate_activity` on the
/// one cell, with one transition on `related` and none elsewhere. `None` when
/// `related` is not an input of the function of `out`.
fn sensitization(
    library: &Library,
    netlist: &Netlist,
    instance: &Instance,
    out: &str,
    related: &str,
) -> Option<f64> {
    let function = library
        .cell(&instance.cell)?
        .pin(out)?
        .function
        .as_deref()?;
    if !function
        .split(|c: char| !(c.is_ascii_alphanumeric() || c == '_'))
        .any(|name| name == related)
    {
        return None;
    }
    let mut nets = Vec::new();
    let mut pins = Vec::new();
    for c in &instance.pins {
        let source = netlist.nets.iter().find(|n| n.name == c.net)?;
        let activity = (c.role == PinRole::Receiver).then(|| Activity::Aggregate {
            toggles_per_s: if c.pin == related { 1.0 } else { 0.0 },
            static_probability: source.activity.map_or(0.5, |a| a.static_probability()),
        });
        nets.push(Net {
            name: c.pin.clone(),
            activity,
            ..source.clone()
        });
        pins.push(Connection {
            pin: c.pin.clone(),
            net: c.pin.clone(),
            role: c.role,
        });
    }
    let alone = Netlist {
        nets,
        instances: vec![Instance {
            pins,
            ..instance.clone()
        }],
        ..netlist.clone()
    };
    let estimate = propagate_activity(library, &alone).netlist;
    let net = estimate.nets.iter().find(|n| n.name == out)?;
    Some(net.activity?.toggles_per_s())
}

/// The internal power of one instance under the weighting the external
/// program prints with `sta::set_debug power 3`: the arcs into a pin share
/// its transitions in proportion to the toggle rate of the related pin times
/// a duty, which is the probability that the output follows that pin, or 0.5
/// when the pin is not in the output's function.
///
/// `None` when the cell conditions an internal-power arc (`when`), names no
/// single related pin where several arcs share a pin, or a lookup fails.
fn replay_internal(
    library: &Library,
    netlist: &Netlist,
    index: &HashMap<&str, usize>,
    loads_f: &[f64],
    instance: &Instance,
) -> Option<f64> {
    let cell = library.cell(&instance.cell)?;
    let net_of = |pin: &str| {
        instance
            .pins
            .iter()
            .find(|c| c.pin == pin)
            .map(|c| index[c.net.as_str()])
    };
    let rate = |n: usize| netlist.nets[n].activity.map_or(0.0, |a| a.toggles_per_s());
    let mut arcs: BTreeMap<&str, Vec<(f64, usize)>> = BTreeMap::new();
    for (g, group) in cell.internal_power.iter().enumerate() {
        let pin = group.pin.as_deref()?;
        if group.when.is_some() || group.related_pins.len() > 1 {
            return None;
        }
        if net_of(pin).is_none() {
            continue;
        }
        let weight = match group.related_pins.first() {
            Some(related) => {
                let duty = sensitization(library, netlist, instance, pin, related).unwrap_or(0.5);
                net_of(related).map_or(0.0, rate) * duty
            }
            None => 1.0,
        };
        arcs.entry(pin).or_default().push((weight, g));
    }
    let mut internal_w = 0.0;
    for (pin, arcs) in arcs {
        let net = net_of(pin)?;
        let (rise_per_s, fall_per_s) = netlist.nets[net].activity?.edge_rates();
        let total: f64 = arcs.iter().map(|a| a.0).sum();
        for &(weight, g) in &arcs {
            let share = if total > 0.0 {
                weight / total
            } else {
                1.0 / arcs.len() as f64
            };
            if share == 0.0 {
                continue;
            }
            let group = &cell.internal_power[g];
            let slew_pin = group.related_pins.first().map_or(pin, String::as_str);
            for (table, edge_rate) in [
                (&group.rise_power, rise_per_s),
                (&group.fall_power, fall_per_s),
            ] {
                if edge_rate == 0.0 {
                    continue;
                }
                let needs = |q| table.axes.iter().any(|a| a.variable.quantity() == q);
                let slew_s = if needs(Quantity::Time) {
                    netlist.nets[net_of(slew_pin)?].slew_s
                } else {
                    0.0
                };
                let load_f = if needs(Quantity::Capacitance) {
                    loads_f[net]
                } else {
                    0.0
                };
                let energy = evaluate(table, slew_s, load_f, Boundary::Extrapolate).ok()?;
                internal_w += share * edge_rate * energy;
            }
        }
    }
    Some(internal_w)
}

/// The load of every net: its wire and the pins it drives.
fn loads_f(library: &Library, netlist: &Netlist, topo: &Topology) -> Vec<f64> {
    netlist
        .nets
        .iter()
        .zip(&topo.pins)
        .map(|(net, pins)| {
            net.wire_capacitance_f
                + pins
                    .iter()
                    .filter(|p| p.2 == PinRole::Receiver)
                    .filter_map(|(i, pin, _)| {
                        library
                            .cell(&netlist.instances[*i].cell)?
                            .pin(pin)?
                            .capacitance_f
                    })
                    .sum::<f64>()
        })
        .collect()
}

/// The script of one run. `slews_ns` assigns one slew per net to every pin.
fn script(
    a: &Args,
    netlist: &Netlist,
    topo: &Topology,
    activity: &[(f64, f64)],
    slews_ns: Option<&[f64]>,
    tag: &str,
) -> Result<String> {
    let path = |p: &Path| -> Result<String> { Ok(fs::canonicalize(p)?.display().to_string()) };
    let mut s = String::new();
    for lef in &a.lefs {
        writeln!(s, "read_lef {{{}}}", path(lef)?)?;
    }
    writeln!(s, "read_liberty {{{}}}", path(&a.lib)?)?;
    writeln!(s, "read_verilog {{{}}}", path(&a.netlist)?)?;
    writeln!(s, "link_design {}", a.top)?;
    writeln!(s, "read_sdc {{{}}}", path(&a.sdc)?)?;
    // Coupling capacitors at full value, as `power_ir::spef` counts them.
    writeln!(
        s,
        "read_spef -coupling_reduction_factor 1.0 {{{}}}",
        path(&a.spef)?
    )?;
    for (n, net) in netlist.nets.iter().enumerate() {
        let (toggles, high) = activity[n];
        let set = format!("-activity {toggles} -duty {high}");
        let mut targets = Vec::new();
        if topo.input_port[n] {
            writeln!(
                s,
                "set_power_activity -input_ports [get_ports {{{}}}] {set}",
                net.name
            )?;
        }
        for (i, pin, _) in &topo.pins[n] {
            targets.push(format!("{}/{pin}", netlist.instances[*i].name));
        }
        for t in &targets {
            writeln!(s, "set_power_activity -pins [get_pins {{{t}}}] {set}")?;
        }
        if let Some(slews) = slews_ns {
            for t in &targets {
                writeln!(s, "set_assigned_transition {} [get_pins {{{t}}}]", slews[n])?;
            }
        }
    }
    writeln!(s, "report_parasitic_annotation -report_unannotated")?;
    writeln!(s, "puts \"COUNT instances [llength [get_cells *]]\"")?;
    writeln!(s, "puts \"COUNT nets [llength [get_nets *]]\"")?;
    writeln!(
        s,
        "report_power -digits 9 -format json -instances [get_cells *] > {tag}_instances.json"
    )?;
    writeln!(s, "report_power -digits 9 -format json > {tag}_total.json")?;
    writeln!(s, "set f [open {tag}_pins.txt w]")?;
    writeln!(s, "foreach pin [get_pins */*] {{")?;
    writeln!(
        s,
        "  puts $f \"[get_full_name $pin] [get_property $pin slew_max_rise] \
         [get_property $pin slew_max_fall] [get_property $pin activity]\""
    )?;
    writeln!(s, "}}\nclose $f")?;
    Ok(s)
}

#[derive(Deserialize, Clone, Copy, Default)]
struct Reported {
    leakage: f64,
    internal: f64,
    switching: f64,
}

#[derive(Deserialize)]
struct ReportedInstance {
    name: String,
    #[serde(flatten)]
    power: Reported,
}

/// What a pin is to the external program.
#[derive(Clone, Copy)]
struct PinState {
    rise_ns: f64,
    fall_ns: f64,
    /// Transitions per second.
    density: f64,
    high: f64,
}

struct Oracle {
    instances: BTreeMap<String, Power>,
    total: Power,
    pins: HashMap<String, PinState>,
    log: String,
}

fn power_of(r: Reported) -> Power {
    Power {
        leakage_w: r.leakage,
        internal_w: r.internal,
        switching_w: r.switching,
    }
}

fn run(a: &Args, tag: &str, tcl: &str) -> Result<Oracle> {
    let tcl_name = format!("{tag}.tcl");
    fs::write(a.out.join(&tcl_name), tcl)?;
    for stale in ["instances.json", "total.json", "pins.txt"] {
        let _ = fs::remove_file(a.out.join(format!("{tag}_{stale}")));
    }
    let output = Command::new(fs::canonicalize(&a.openroad)?)
        .args(["-no_init", "-no_splash", "-exit", &tcl_name])
        .current_dir(&a.out)
        .env("PWD", fs::canonicalize(&a.out)?)
        .output()?;
    let log = format!(
        "{}{}",
        String::from_utf8_lossy(&output.stdout),
        String::from_utf8_lossy(&output.stderr)
    );
    fs::write(a.out.join(format!("{tag}.log")), &log)?;
    if !output.status.success() || log.lines().any(|l| l.starts_with("Error")) {
        return Err(format!("openroad failed, see {tag}.log").into());
    }
    let read = |name: &str| fs::read_to_string(a.out.join(format!("{tag}_{name}")));
    let instances: Vec<ReportedInstance> = serde_json::from_str(&read("instances.json")?)?;
    #[derive(Deserialize)]
    struct Total {
        #[serde(rename = "Total")]
        total: Reported,
    }
    let total: Total = serde_json::from_str(&read("total.json")?)?;
    let mut pins = HashMap::new();
    for line in read("pins.txt")?.lines() {
        let f: Vec<&str> = line.split_whitespace().collect();
        // name, rise slew, fall slew, density, duty, origin
        if f.len() < 5 {
            return Err(format!("unreadable pin line {line:?}").into());
        }
        pins.insert(
            f[0].replace('\\', ""),
            PinState {
                rise_ns: f[1].parse()?,
                fall_ns: f[2].parse()?,
                density: f[3].parse()?,
                high: f[4].parse()?,
            },
        );
    }
    Ok(Oracle {
        instances: instances
            .into_iter()
            .map(|i| (i.name.replace('\\', ""), power_of(i.power)))
            .collect(),
        total: power_of(total.total),
        pins,
        log,
    })
}

/// Relative difference above which two values differ. The external program
/// computes and prints in single precision.
const REL_TOL: f64 = 1e-5;
/// Difference in watts below which two values never differ.
const ABS_TOL_W: f64 = 1e-12;
/// Entries of each list of largest differences.
const LARGEST: usize = 10;
/// Entries of the other lists of the summary.
const LISTED: usize = 64;

fn differs(a: f64, b: f64) -> bool {
    // A NaN, an instance that could not be replayed, always differs.
    let diff = (a - b).abs();
    !(diff <= ABS_TOL_W || diff <= REL_TOL * a.abs().max(b.abs()))
}

#[derive(Clone, Copy)]
struct Component {
    name: &'static str,
    of: fn(&Power) -> f64,
}

const COMPONENTS: [Component; 3] = [
    Component {
        name: "leakage",
        of: |p| p.leakage_w,
    },
    Component {
        name: "internal",
        of: |p| p.internal_w,
    },
    Component {
        name: "switching",
        of: |p| p.switching_w,
    },
];

/// One instance under every model.
struct Row<'a> {
    name: &'a str,
    cell: &'a str,
    /// `power_ir::power::analyze`, unchanged.
    ours: Power,
    /// The external program with its own slews.
    natural: Power,
    /// The external program with the slews `ours` was given.
    assigned: Power,
    /// `analyze` with the larger-edge pin capacitance.
    larger_cap: Power,
    /// `larger_cap` with the external program's arc weighting.
    replay: Power,
}

/// The causes of the differences of one instance, each shown by a change of
/// the inputs that moves the value.
#[derive(Default, Clone, Copy)]
struct Causes {
    slew: bool,
    capacitance: bool,
    weighting: bool,
    unexplained: bool,
}

impl Row<'_> {
    fn above(&self) -> bool {
        COMPONENTS
            .iter()
            .any(|c| differs((c.of)(&self.ours), (c.of)(&self.natural)))
    }

    fn causes(&self) -> Causes {
        let moved = |a: &Power, b: &Power| COMPONENTS.iter().any(|c| differs((c.of)(a), (c.of)(b)));
        Causes {
            slew: moved(&self.natural, &self.assigned),
            capacitance: moved(&self.ours, &self.larger_cap),
            weighting: moved(&self.larger_cap, &self.replay),
            unexplained: moved(&self.replay, &self.assigned),
        }
    }
}

/// Lines of the logs that report a problem, with their number of runs.
fn warnings(logs: &[&str]) -> BTreeMap<String, usize> {
    let mut found = BTreeMap::new();
    for line in logs.iter().flat_map(|log| log.lines()) {
        if line.starts_with("[WARNING")
            || line.starts_with("Warning")
            || line.starts_with("Error")
            || line.starts_with("Found ")
            || line.starts_with("COUNT ")
            || line.starts_with(' ') && line.contains('/') && !line.contains("LEF")
        {
            *found.entry(line.trim_end().to_owned()).or_insert(0) += 1;
        }
    }
    found
}

/// Pins whose activity the external program reports otherwise than set.
fn activity_mismatches(
    netlist: &Netlist,
    topo: &Topology,
    activity: &[(f64, f64)],
    oracle: &Oracle,
) -> (usize, Vec<String>) {
    let mut checked = 0;
    let mut wrong = Vec::new();
    for (n, pins) in topo.pins.iter().enumerate() {
        let (toggles, high) = activity[n];
        for (i, pin, _) in pins {
            let name = format!("{}/{pin}", netlist.instances[*i].name);
            checked += 1;
            match oracle.pins.get(&name) {
                // Printed with three digits of duty and six of density.
                Some(s)
                    if (s.density - toggles / PERIOD_S).abs() <= 1e-5 * toggles / PERIOD_S
                        && (s.high - high).abs() <= 5e-4 => {}
                Some(s) => wrong.push(format!(
                    "{name}: set {:e}/s {high}, reported {:e}/s {}",
                    toggles / PERIOD_S,
                    s.density,
                    s.high
                )),
                None => wrong.push(format!("{name}: not reported")),
            }
        }
    }
    (checked, wrong)
}

fn main() -> Result<()> {
    let a = args()?;
    fs::create_dir_all(&a.out)?;
    let lib_source = fs::read_to_string(&a.lib)?;
    let library = Library::parse(&lib_source)?;
    let source = fs::read_to_string(&a.netlist)?;
    let design = verilog::read(
        &source,
        &library,
        &verilog::Options {
            supply_v: SUPPLY_V,
            default_activity: Activity::vectorless(1.0 / PERIOD_S),
            slew_s: 0.0,
            wire_capacitance_f: 0.0,
        },
    )?;
    let mut netlist = design.netlist;
    let parasitics = spef::parse(&fs::read_to_string(&a.spef)?)?;
    let annotation = spef::annotate(&parasitics, &mut netlist, usize::MAX);
    let topo = topology(&netlist, &ports(&source, "input "));
    // The SDC loads every output port; that capacitance is no part of the
    // SPEF, so it is added to the wire of each output port's net.
    let port_load_f = output_load_pf(&fs::read_to_string(&a.sdc)?)? * 1e-12;
    let outputs = ports(&source, "output ");
    for net in &mut netlist.nets {
        if is_port_bit(&outputs, &net.name) {
            net.wire_capacitance_f += port_load_f;
        }
    }

    // Explicit activity on every net, so no default reaches either tool.
    let mut activity = Vec::with_capacity(netlist.nets.len());
    for (n, net) in netlist.nets.iter_mut().enumerate() {
        let constant = match net.name.as_str() {
            "1'b0" => Some(0.0),
            "1'b1" => Some(1.0),
            _ => topo.pins[n]
                .iter()
                .find(|(i, _, role)| {
                    *role == PinRole::Driver && netlist.instances[*i].cell.contains("__conb_")
                })
                .map(|(_, pin, _)| if pin == "HI" { 1.0 } else { 0.0 }),
        };
        let (toggles, high) = activity_of(&net.name, constant);
        activity.push((toggles, high));
        net.activity = Some(Activity::Aggregate {
            toggles_per_s: toggles / PERIOD_S,
            static_probability: high,
        });
    }

    // Run 1: the external program computes its own slews.
    let natural = run(
        &a,
        "natural",
        &script(&a, &netlist, &topo, &activity, None, "natural")?,
    )?;
    // The one slew of a net: the mean of both edges over its receiver pins,
    // or over its driver when nothing receives it. The clock of the SDC is
    // ideal, so the external program reads the tables of clock pins at zero
    // transition whatever it reports there, and so does this mapping.
    let mut clock_reported_ns = 0.0;
    let mut slews_ns = Vec::with_capacity(netlist.nets.len());
    for (net, pins) in netlist.nets.iter().zip(&topo.pins) {
        let of = |role: PinRole| -> Vec<f64> {
            pins.iter()
                .filter(|p| p.2 == role)
                .filter_map(|(i, pin, _)| {
                    natural
                        .pins
                        .get(&format!("{}/{pin}", netlist.instances[*i].name))
                })
                .map(|s| (s.rise_ns + s.fall_ns) / 2.0)
                .collect()
        };
        let mut slews = of(PinRole::Receiver);
        if slews.is_empty() {
            slews = of(PinRole::Driver);
        }
        let mean = slews.iter().sum::<f64>() / slews.len().max(1) as f64;
        if net.name == CLOCK {
            clock_reported_ns = mean;
            slews_ns.push(0.0);
        } else {
            slews_ns.push(mean);
        }
    }
    for (net, slew) in netlist.nets.iter_mut().zip(&slews_ns) {
        net.slew_s = slew * 1e-9;
    }
    // Run 2: the external program is given the same slews.
    let assigned = run(
        &a,
        "assigned",
        &script(&a, &netlist, &topo, &activity, Some(&slews_ns), "assigned")?,
    )?;

    let power = |library: &Library, netlist: &Netlist| {
        analyze(library, netlist, Boundary::Extrapolate).map_err(|d| format!("power-ir: {d}"))
    };
    let report = power(&library, &netlist)?;
    let library_max = larger_edge_capacitance(&library, &lib_source)?;
    let larger = power(&library_max, &netlist)?;
    // What the reported clock slew would have given.
    let mut clocked = netlist.clone();
    for net in clocked.nets.iter_mut().filter(|n| n.name == CLOCK) {
        net.slew_s = clock_reported_ns * 1e-9;
    }
    let clock_moved = power(&library, &clocked)?
        .instances
        .iter()
        .zip(&report.instances)
        .filter(|(x, y)| differs(x.power.internal_w, y.power.internal_w))
        .count();

    let index: HashMap<&str, usize> = netlist
        .nets
        .iter()
        .enumerate()
        .map(|(i, n)| (n.name.as_str(), i))
        .collect();
    let loads = loads_f(&library_max, &netlist, &topo);
    let mut rows = Vec::with_capacity(netlist.instances.len());
    let mut missing = Vec::new();
    for ((entry, again), instance) in report
        .instances
        .iter()
        .zip(&larger.instances)
        .zip(&netlist.instances)
    {
        let (Some(n), Some(s)) = (
            natural.instances.get(&entry.instance),
            assigned.instances.get(&entry.instance),
        ) else {
            missing.push(entry.instance.clone());
            continue;
        };
        let internal_w =
            replay_internal(&library_max, &netlist, &index, &loads, instance).unwrap_or(f64::NAN);
        rows.push(Row {
            name: &entry.instance,
            cell: &instance.cell,
            ours: entry.power,
            natural: *n,
            assigned: *s,
            larger_cap: again.power,
            replay: Power {
                internal_w,
                ..again.power
            },
        });
    }
    let extra: Vec<&String> = natural
        .instances
        .keys()
        .filter(|name| report.instance(name).is_none())
        .collect();

    let mut csv = String::from("instance,cell");
    for c in COMPONENTS {
        for model in ["power_ir", "openroad", "openroad_same_slew", "replay"] {
            write!(csv, ",{}_{model}_w", c.name)?;
        }
    }
    csv.push('\n');
    for r in &rows {
        write!(csv, "{},{}", r.name, r.cell)?;
        for c in COMPONENTS {
            for p in [&r.ours, &r.natural, &r.assigned, &r.replay] {
                write!(csv, ",{:e}", (c.of)(p))?;
            }
        }
        csv.push('\n');
    }
    fs::write(a.out.join("instances.csv"), csv)?;

    let mut o = String::new();
    writeln!(o, "# power-ir against OpenROAD report_power\n")?;
    writeln!(o, "## Coverage\n")?;
    writeln!(o, "| | power-ir | OpenROAD |\n|---|---:|---:|")?;
    let count = |key: &str| {
        natural
            .log
            .lines()
            .find_map(|l| l.strip_prefix(&format!("COUNT {key} ")))
            .unwrap_or("?")
            .to_owned()
    };
    writeln!(
        o,
        "| instances linked | {} | {} |",
        netlist.instances.len(),
        count("instances")
    )?;
    writeln!(
        o,
        "| instances reported | {} | {} |",
        report.instances.len(),
        natural.instances.len()
    )?;
    let connected = topo.pins.iter().filter(|p| !p.is_empty()).count();
    writeln!(
        o,
        "| nets | {} ({connected} with a cell pin) | {} |",
        netlist.nets.len(),
        count("nets")
    )?;
    writeln!(
        o,
        "\nInstances matched: {}. In power-ir only: {}. In OpenROAD only: {}.",
        rows.len(),
        missing.len(),
        extra.len()
    )?;
    writeln!(
        o,
        "power-ir SPEF annotation: {} annotated, {} unannotated, {} in the SPEF only.",
        annotation.annotated, annotation.unannotated_total, annotation.spef_only_total
    )?;
    let used: Vec<&str> = annotation
        .unannotated
        .iter()
        .filter(|u| {
            index
                .get(u.net.as_str())
                .is_some_and(|&n| !topo.pins[n].is_empty())
        })
        .map(|u| u.net.as_str())
        .collect();
    writeln!(
        o,
        "Unannotated nets with a cell pin: {} {used:?}",
        used.len()
    )?;
    let names: Vec<&str> = annotation
        .unannotated
        .iter()
        .take(LISTED)
        .map(|u| u.net.as_str())
        .collect();
    writeln!(o, "Unannotated nets ({} listed): {names:?}", names.len())?;
    for (tag, oracle) in [("natural", &natural), ("assigned", &assigned)] {
        let (checked, wrong) = activity_mismatches(&netlist, &topo, &activity, oracle);
        writeln!(
            o,
            "Activity, {tag} run: {checked} pins checked, {} differ {:?}",
            wrong.len(),
            &wrong[..wrong.len().min(LISTED)]
        )?;
    }
    writeln!(o, "\n## Diagnostics\n")?;
    writeln!(
        o,
        "power-ir: none from `verilog::read`, `spef::parse` or `analyze`."
    )?;
    writeln!(
        o,
        "Liberty groups the reader skipped ({} more not named): {:?}",
        library.skipped_groups_omitted, library.skipped_groups
    )?;
    writeln!(o, "OpenROAD, both runs:\n\n```text")?;
    for (line, times) in warnings(&[&natural.log, &assigned.log]) {
        writeln!(o, "{line}  (x{times})")?;
    }
    writeln!(o, "```")?;

    writeln!(o, "\n## Totals (W)\n")?;
    writeln!(
        o,
        "| component | power-ir | OpenROAD | difference | OpenROAD, same slews | replay |\n\
         |---|---:|---:|---:|---:|---:|"
    )?;
    let sum = |f: &dyn Fn(&Row) -> f64| rows.iter().map(f).sum::<f64>();
    for c in COMPONENTS {
        let ours = sum(&|r| (c.of)(&r.ours));
        let theirs = (c.of)(&natural.total);
        writeln!(
            o,
            "| {} | {ours:.6e} | {theirs:.6e} | {:+.3} % | {:.6e} | {:.6e} |",
            c.name,
            100.0 * (ours - theirs) / theirs,
            (c.of)(&assigned.total),
            sum(&|r| (c.of)(&r.replay))
        )?;
    }

    writeln!(o, "\n## Instances above the threshold\n")?;
    writeln!(
        o,
        "A value differs when it is more than {ABS_TOL_W:e} W and more than {REL_TOL:e} \
         relative from the other.\n"
    )?;
    writeln!(o, "| component | power-ir vs OpenROAD | vs same slews | replay vs same slews |\n|---|---:|---:|---:|")?;
    for c in COMPONENTS {
        let n = |f: &dyn Fn(&Row) -> (Power, Power)| {
            rows.iter()
                .filter(|r| {
                    let (x, y) = f(r);
                    differs((c.of)(&x), (c.of)(&y))
                })
                .count()
        };
        writeln!(
            o,
            "| {} | {} | {} | {} |",
            c.name,
            n(&|r| (r.ours, r.natural)),
            n(&|r| (r.ours, r.assigned)),
            n(&|r| (r.replay, r.assigned))
        )?;
    }
    let above: Vec<Causes> = rows.iter().filter(|r| r.above()).map(Row::causes).collect();
    let with = |f: &dyn Fn(&Causes) -> bool| above.iter().filter(|c| f(c)).count();
    writeln!(
        o,
        "\nInstances above the threshold: {} of {}. Causes, several per instance:\n",
        above.len(),
        rows.len()
    )?;
    writeln!(o, "| cause | evidence | instances |\n|---|---|---:|")?;
    writeln!(
        o,
        "| input slew | OpenROAD moves when given power-ir's slews | {} |",
        with(&|c| c.slew)
    )?;
    writeln!(
        o,
        "| pin capacitance convention | power-ir moves with larger-edge capacitance | {} |",
        with(&|c| c.capacitance)
    )?;
    writeln!(
        o,
        "| arc weighting | the replay moves with OpenROAD's duty factor | {} |",
        with(&|c| c.weighting)
    )?;
    writeln!(
        o,
        "| unexplained | the replay still differs from OpenROAD | {} |",
        with(&|c| c.unexplained)
    )?;
    writeln!(
        o,
        "| no cause | none of the above | {} |",
        with(&|c| !(c.slew || c.capacitance || c.weighting || c.unexplained))
    )?;
    let unexplained: Vec<&str> = rows
        .iter()
        .filter(|r| r.causes().unexplained)
        .map(|r| r.name)
        .take(LISTED)
        .collect();
    writeln!(o, "\nUnexplained instances listed: {unexplained:?}")?;
    writeln!(
        o,
        "\nClock slew: OpenROAD reports {clock_reported_ns:.6} ns on `{CLOCK}` but reads the \
         tables at 0. Giving power-ir the reported value would move the internal power of \
         {} instances.",
        clock_moved
    )?;

    for c in COMPONENTS {
        writeln!(o, "\n## Largest differences: {}\n", c.name)?;
        writeln!(o, "| instance | cell | power-ir W | OpenROAD W | relative | same slews W | causes |\n|---|---|---:|---:|---:|---:|---|")?;
        let diff = |r: &Row| ((c.of)(&r.ours) - (c.of)(&r.natural)).abs();
        let mut order: Vec<&Row> = rows
            .iter()
            .filter(|r| differs((c.of)(&r.ours), (c.of)(&r.natural)))
            .collect();
        order.sort_by(|a, b| diff(b).total_cmp(&diff(a)).then(a.name.cmp(b.name)));
        for r in order.into_iter().take(LARGEST) {
            let causes = r.causes();
            let named: Vec<&str> = [
                (causes.slew, "slew"),
                (causes.capacitance, "capacitance"),
                (causes.weighting, "weighting"),
                (causes.unexplained, "UNEXPLAINED"),
            ]
            .iter()
            .filter(|c| c.0)
            .map(|c| c.1)
            .collect();
            let (ours, theirs) = ((c.of)(&r.ours), (c.of)(&r.natural));
            writeln!(
                o,
                "| `{}` | `{}` | {ours:.6e} | {theirs:.6e} | {:+.2} % | {:.6e} | {} |",
                r.name,
                r.cell.trim_start_matches("sky130_fd_sc_hd__"),
                100.0 * (ours - theirs) / theirs,
                (c.of)(&r.assigned),
                named.join(", ")
            )?;
        }
    }
    fs::write(a.out.join("summary.md"), &o)?;
    print!("{o}");
    if !missing.is_empty() || !extra.is_empty() {
        return Err("INCOMPLETE: the two tools did not report the same instances".into());
    }
    Ok(())
}
