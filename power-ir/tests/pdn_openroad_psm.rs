//! Differential check of PDN geometry extraction and the DC solve against
//! `analyze_power_grid` (`psm`, BSD-3-Clause) of OpenROAD, and `ngspice`.
//!
//! [`TOPOLOGIES`] holds two self-authored grids in whole microns. From that one
//! table [`geometry`] builds the [`Geometry`] input of `power-ir` and [`lef`],
//! [`def`], [`tcl`] and [`sources`] build the files of the external program,
//! so the two tools extract their networks independently from one physical
//! description. No external test file is read or copied. Each topology runs
//! once as a power net (`VDD`, [`SUPPLY_V`]) and once as a ground net (`VSS`,
//! 0 V, the loads injecting current).
//!
//! - `mesh`: four M1 rails under three M2 straps of unequal widths, one
//!   crossing left without a via, two ideal pads and uneven loads.
//! - `hotspot`: four Thevenin pads and a cluster of heavy loads. The program
//!   takes one external resistance for all sources
//!   (`set_pdnsim_source_settings -external_resistance`); no per-source
//!   value was found, so all four pads have the same resistance.
//!
//! # Conventions of the external program
//!
//! Observed on OpenROAD `26Q3-1510-g6cb3f2b704`; a build that behaves
//! differently fails the live test.
//!
//! - **Discretisation.** The top layer of the net (M2) is cut into pieces of
//!   2 um (with the M2 pitch of [`lef`]) counted from the start of a strap,
//!   with one node at the centre of each piece: at odd `y`. A via or a source
//!   elsewhere moves to one of those nodes, which would change the network.
//!   Every M1 rail, and therefore every via, and every pad sits at an odd
//!   `y`, so nothing moves. M1 is not cut this way.
//! - **Source placement.** The `-vsrc` point is snapped to a node, so it is
//!   not assumed: the run also writes the extracted network with
//!   `write_pg_spice`, and the node of every voltage source in it must be the
//!   requested point. That netlist omits the external resistance, which is
//!   still part of the analysis.
//! - **Terminal resistor.** The program puts [`TERMINAL_OHM`] between the
//!   rail node and each instance terminal. The test adds the same resistor to
//!   the `power-ir` model; [`Geometry::build`] does not.
//! - **Terminals.** Each instance pin is centred on its rail centreline.
//!   An off-centre pin makes the program split the rail at other points.
//! - **Load.** `set_pdnsim_inst_power` is a power; the current is that power
//!   over the supply voltage of `VDD`, also on the ground net. The ground runs
//!   therefore declare a `VDD` net, a stub rail away from the grid.
//!
//! # What is compared, and the tolerances
//!
//! - `power-ir` and `ngspice`: every node voltage within [`SPICE_VOLTS_TOL`]
//!   and every pad current within [`SPICE_AMPS_TOL`].
//! - Every instance-terminal voltage: the program prints six decimals, a
//!   rounding of up to `5e-7` V; [`VOLTS_TOL`] allows that and as much again
//!   for the two solvers.
//! - Worst drop or bounce: the worst terminal of the voltage file within
//!   [`VOLTS_TOL`], and the worst over all `power-ir` nodes against the
//!   console summary within half a unit of its third significant digit.
//! - Pad currents: the program reports none as such. A pad here is at the end
//!   of a strap, so its current is that of the one resistor at its node in the
//!   `-em_outfile` table, printed with four significant digits; the tolerance
//!   is half a unit of the last one. This reads the table, not an EM check.
//!
//! Voltages of rail nodes other than terminals, the average drop (the two
//! node sets differ) and branch currents away from the pads are not compared.
//!
//! # The capture
//!
//! `fixtures/pdn_psm_openroad.txt` holds the version, the command, every
//! input file and the outputs of one run per case. The capture comparison
//! always runs. `live_openroad_agrees_with_the_capture_and_power_ir` runs the
//! program when it is installed and skips when it is not. `record_capture`
//! writes a fresh capture.

use std::collections::BTreeMap;
use std::fs;
use std::path::Path;

use power_ir::pdn::geometry::{Geometry, Location, Strap, Via};
use power_ir::pdn::{DcSolution, Model, NodeId, SolveOptions};

#[path = "common/ngspice.rs"]
mod ngspice;
#[path = "common/openroad.rs"]
mod openroad;

use openroad::{Openroad, Scratch, PROGRAM};

const CAPTURE: &str = include_str!("fixtures/pdn_psm_openroad.txt");
const ARGS: &[&str] = &["-no_init", "-exit", "pdn.tcl"];

/// Database units per micron, in the DEF and in the [`Geometry`].
const DBU: i64 = 1000;
/// Supply voltage of the `VDD` net in volts.
const SUPPLY_V: f64 = 1.1;
const M1_OHM_SQ: f64 = 0.4;
const M2_OHM_SQ: f64 = 0.2;
const VIA_OHM: f64 = 0.5;
/// The resistor the program puts in front of every instance terminal.
const TERMINAL_OHM: f64 = 1e-3;

/// `power-ir` against `ngspice`, in volts.
const SPICE_VOLTS_TOL: f64 = 1e-6;
/// `power-ir` against `ngspice`, in amperes.
const SPICE_AMPS_TOL: f64 = 1e-8;
/// `power-ir` against the six-decimal voltages of the program, in volts.
const VOLTS_TOL: f64 = 1e-6;

/// A rail (M1, horizontal) or strap (M2, vertical) in microns.
struct Wire {
    name: &'static str,
    /// The `y` of a rail or the `x` of a strap.
    track: i64,
    /// Extent along the wire, from zero.
    length: i64,
    width: i64,
}

struct Load {
    name: &'static str,
    at: (i64, i64),
    amps: f64,
}

struct Topology {
    name: &'static str,
    rails: &'static [Wire],
    straps: &'static [Wire],
    /// `(strap x, rail y)` of every via.
    vias: &'static [(i64, i64)],
    /// Position of every pad, on M2.
    pads: &'static [(i64, i64)],
    /// Series resistance of every pad, or `None` for ideal pads.
    pad_ohms: Option<f64>,
    loads: &'static [Load],
}

const fn wire(name: &'static str, track: i64, length: i64, width: i64) -> Wire {
    Wire {
        name,
        track,
        length,
        width,
    }
}

const fn load(name: &'static str, x: i64, y: i64, amps: f64) -> Load {
    Load {
        name,
        at: (x, y),
        amps,
    }
}

const TOPOLOGIES: &[Topology] = &[
    Topology {
        name: "mesh",
        rails: &[
            wire("r0", 5, 60, 2),
            wire("r1", 15, 60, 2),
            wire("r2", 25, 60, 1),
            wire("r3", 35, 60, 2),
        ],
        straps: &[
            wire("s0", 10, 40, 4),
            wire("s1", 30, 40, 2),
            wire("s2", 50, 40, 4),
        ],
        vias: &[
            (10, 5),
            (10, 15),
            (10, 25),
            (10, 35),
            (30, 5),
            (30, 15),
            (30, 35),
            (50, 5),
            (50, 15),
            (50, 25),
            (50, 35),
        ],
        pads: &[(10, 39), (50, 1)],
        pad_ohms: None,
        loads: &[
            load("u1", 18, 5, 0.004),
            load("u2", 44, 5, 0.012),
            load("u3", 22, 15, 0.006),
            load("u4", 37, 25, 0.015),
            load("u5", 56, 25, 0.009),
            load("u6", 6, 35, 0.003),
        ],
    },
    Topology {
        name: "hotspot",
        rails: &[
            wire("r0", 11, 40, 1),
            wire("r1", 19, 40, 1),
            wire("r2", 21, 40, 1),
            wire("r3", 29, 40, 1),
        ],
        straps: &[wire("s0", 5, 40, 4), wire("s1", 35, 40, 4)],
        vias: &[
            (5, 11),
            (5, 19),
            (5, 21),
            (5, 29),
            (35, 11),
            (35, 19),
            (35, 21),
            (35, 29),
        ],
        pads: &[(5, 1), (5, 39), (35, 1), (35, 39)],
        pad_ohms: Some(0.25),
        loads: &[
            load("u1", 18, 19, 0.020),
            load("u2", 20, 19, 0.025),
            load("u3", 22, 21, 0.030),
            load("u4", 20, 21, 0.020),
            load("u5", 30, 11, 0.002),
            load("u6", 10, 29, 0.004),
        ],
    },
];

#[derive(Debug, Clone, Copy, PartialEq)]
enum Kind {
    Power,
    Ground,
}

impl Kind {
    fn net(self) -> &'static str {
        match self {
            Kind::Power => "VDD",
            Kind::Ground => "VSS",
        }
    }

    fn volts(self) -> f64 {
        match self {
            Kind::Power => SUPPLY_V,
            Kind::Ground => 0.0,
        }
    }

    /// The signed current of a load in the `power-ir` model.
    fn sink(self, amps: f64) -> f64 {
        match self {
            Kind::Power => amps,
            Kind::Ground => -amps,
        }
    }

    fn use_(self) -> &'static str {
        match self {
            Kind::Power => "POWER",
            Kind::Ground => "GROUND",
        }
    }
}

/// One topology on one net.
#[derive(Clone, Copy)]
struct Case {
    topology: &'static Topology,
    kind: Kind,
}

impl Case {
    fn name(self) -> String {
        format!("{}-{}", self.topology.name, self.kind.net())
    }
}

fn cases() -> impl Iterator<Item = Case> {
    TOPOLOGIES
        .iter()
        .flat_map(|topology| [Kind::Power, Kind::Ground].map(|kind| Case { topology, kind }))
}

// The `power-ir` side of the table.

fn geometry(topology: &Topology) -> Geometry {
    let dbu = |(x, y): (i64, i64)| (x * DBU, y * DBU);
    let mut geometry = Geometry::default();
    geometry.layers.insert("M1".into(), M1_OHM_SQ);
    geometry.layers.insert("M2".into(), M2_OHM_SQ);
    let strap = |layer: &str, start, end, width: i64| Strap {
        layer: layer.into(),
        start: dbu(start),
        end: dbu(end),
        width: (width * DBU) as u64,
    };
    for w in topology.rails {
        let rail = strap("M1", (0, w.track), (w.length, w.track), w.width);
        geometry.straps.insert(w.name.into(), rail);
    }
    for w in topology.straps {
        let upper = strap("M2", (w.track, 0), (w.track, w.length), w.width);
        geometry.straps.insert(w.name.into(), upper);
    }
    for &at in topology.vias {
        geometry.vias.insert(
            format!("v{}_{}", at.0, at.1),
            Via {
                lower: "M1".into(),
                upper: "M2".into(),
                at: dbu(at),
                resistance: VIA_OHM,
            },
        );
    }
    let location = |layer: &str, at| Location {
        layer: layer.into(),
        at: dbu(at),
    };
    for (k, &at) in topology.pads.iter().enumerate() {
        geometry
            .supplies
            .insert(format!("p{k}"), location("M2", at));
    }
    for l in topology.loads {
        geometry.taps.insert(l.name.into(), location("M1", l.at));
    }
    geometry
}

/// A solved `power-ir` model of one case.
struct Ours {
    model: Model,
    solution: DcSolution,
    /// The terminal node of every load by instance name.
    terminals: BTreeMap<&'static str, NodeId>,
    /// What each pad delivers, in the order of [`Topology::pads`].
    pad_amps: Vec<f64>,
}

impl Ours {
    fn solve(case: Case, geometry: &Geometry) -> Self {
        let topology = case.topology;
        let extraction = geometry.build(0).expect("the geometry extracts");
        let mut model = extraction.model;
        for k in 0..topology.pads.len() {
            let node = extraction.supplies[&format!("p{k}")].node;
            match topology.pad_ohms {
                Some(ohms) => model.add_thevenin_pad(node, case.kind.volts(), ohms),
                None => model.add_ideal_pad(node, case.kind.volts()),
            };
        }
        let mut terminals = BTreeMap::new();
        for l in topology.loads {
            let terminal = model.add_node(format!("{}/{}", l.name, case.kind.net()));
            model.add_segment(extraction.taps[l.name].node, terminal, TERMINAL_OHM);
            model.add_current_sink(terminal, case.kind.sink(l.amps));
            terminals.insert(l.name, terminal);
        }
        let solution = model
            .solve(&SolveOptions::default())
            .expect("the grid solves");
        let pad_amps: Vec<f64> = model
            .currents(&solution)
            .expect("the currents resolve")
            .pads
            .iter()
            .map(|pad| pad.amps())
            .collect();
        assert_eq!(
            pad_amps.len(),
            topology.pads.len(),
            "{}: expected one current per declared pad",
            case.name()
        );
        Self {
            model,
            solution,
            terminals,
            pad_amps,
        }
    }

    fn volts(&self, node: NodeId) -> f64 {
        self.solution.voltage(node).expect("a solved node")
    }

    /// The largest distance of any node from the supply voltage.
    fn worst(&self, kind: Kind) -> f64 {
        self.solution
            .voltages()
            .map(|(_, volts)| (volts - kind.volts()).abs())
            .fold(0.0, f64::max)
    }
}

// The files of the external program.

fn lef(kind: Kind) -> String {
    let net = kind.net();
    let use_ = kind.use_();
    format!(
        "VERSION 5.8 ;\n\
         BUSBITCHARS \"[]\" ;\n\
         DIVIDERCHAR \"/\" ;\n\
         UNITS\n DATABASE MICRONS {DBU} ;\nEND UNITS\n\
         LAYER M1\n TYPE ROUTING ;\n DIRECTION HORIZONTAL ;\n PITCH 0.2 ;\n WIDTH 0.1 ;\n RESISTANCE RPERSQ {M1_OHM_SQ} ;\nEND M1\n\
         LAYER V1\n TYPE CUT ;\n RESISTANCE {VIA_OHM} ;\nEND V1\n\
         LAYER M2\n TYPE ROUTING ;\n DIRECTION VERTICAL ;\n PITCH 0.2 ;\n WIDTH 0.1 ;\n RESISTANCE RPERSQ {M2_OHM_SQ} ;\nEND M2\n\
         VIA via12 DEFAULT\n \
         LAYER M1 ;\n  RECT -0.5 -0.5 0.5 0.5 ;\n \
         LAYER V1 ;\n  RECT -0.05 -0.05 0.05 0.05 ;\n \
         LAYER M2 ;\n  RECT -0.5 -0.5 0.5 0.5 ;\n\
         END via12\n\
         SITE core\n CLASS CORE ;\n SIZE 1 BY 1 ;\nEND core\n\
         MACRO load\n CLASS CORE ;\n ORIGIN 0 0 ;\n SIZE 1 BY 1 ;\n SITE core ;\n \
         PIN {net}\n  DIRECTION INOUT ;\n  USE {use_} ;\n  PORT\n   LAYER M1 ;\n   RECT 0.4 0.4 0.6 0.6 ;\n  END\n END {net}\n\
         END load\n\
         END LIBRARY\n"
    )
}

fn def(case: Case) -> String {
    let topology = case.topology;
    let (net, use_) = (case.kind.net(), case.kind.use_());
    let half = DBU / 2;
    let mut text = format!(
        "VERSION 5.8 ;\nDIVIDERCHAR \"/\" ;\nBUSBITCHARS \"[]\" ;\nDESIGN top ;\n\
         UNITS DISTANCE MICRONS {DBU} ;\nDIEAREA ( 0 0 ) ( {} {} ) ;\n\
         COMPONENTS {} ;\n",
        70 * DBU,
        110 * DBU,
        topology.loads.len()
    );
    for l in topology.loads {
        text.push_str(&format!(
            "- {} load + PLACED ( {} {} ) N ;\n",
            l.name,
            l.at.0 * DBU - half,
            l.at.1 * DBU - half
        ));
    }
    let mut routes = Vec::new();
    for w in topology.rails {
        let y = w.track * DBU;
        routes.push(format!(
            "M1 {} ( 0 {y} ) ( {} {y} )",
            w.width * DBU,
            w.length * DBU
        ));
    }
    for w in topology.straps {
        let x = w.track * DBU;
        routes.push(format!(
            "M2 {} ( {x} 0 ) ( {x} {} )",
            w.width * DBU,
            w.length * DBU
        ));
    }
    for &(x, y) in topology.vias {
        routes.push(format!("M1 0 ( {} {} ) via12", x * DBU, y * DBU));
    }
    let nets = if case.kind == Kind::Ground { 2 } else { 1 };
    text.push_str(&format!(
        "END COMPONENTS\nSPECIALNETS {nets} ;\n- {net} ( * {net} ) + USE {use_}\n + ROUTED {}\n ;\n",
        routes.join("\n   NEW ")
    ));
    if case.kind == Kind::Ground {
        let y = 100 * DBU;
        text.push_str(&format!(
            "- VDD + USE POWER\n + ROUTED M1 {} ( 0 {y} ) ( {} {y} )\n ;\n",
            2 * DBU,
            10 * DBU
        ));
    }
    text.push_str("END SPECIALNETS\nEND DESIGN\n");
    text
}

fn sources(case: Case) -> String {
    case.topology
        .pads
        .iter()
        .map(|(x, y)| format!("{x},{y},0.1,{}\n", case.kind.volts()))
        .collect()
}

fn tcl(case: Case) -> String {
    let net = case.kind.net();
    let mut text = String::from("read_lef pdn.lef\nread_def pdn.def\n");
    text.push_str(&format!(
        "set_pdnsim_net_voltage -net VDD -voltage {SUPPLY_V}\n"
    ));
    if case.kind == Kind::Ground {
        text.push_str("set_pdnsim_net_voltage -net VSS -voltage 0.0\n");
    }
    for l in case.topology.loads {
        text.push_str(&format!(
            "set_pdnsim_inst_power -inst {} -power {}\n",
            l.name,
            l.amps * SUPPLY_V
        ));
    }
    if let Some(ohms) = case.topology.pad_ohms {
        text.push_str(&format!(
            "set_pdnsim_source_settings -external_resistance {ohms}\n"
        ));
    }
    text.push_str(&format!(
        "analyze_power_grid -net {net} -vsrc sources.csv -voltage_file volts.rpt -enable_em -em_outfile em.rpt\n\
         write_pg_spice -net {net} -vsrc sources.csv pg.sp\n"
    ));
    text
}

fn inputs(case: Case) -> Vec<(&'static str, String)> {
    vec![
        ("pdn.lef", lef(case.kind)),
        ("pdn.def", def(case)),
        ("sources.csv", sources(case)),
        ("pdn.tcl", tcl(case)),
    ]
}

// The outputs of the external program.

/// What is kept of one run, as text: the voltage and current files, the
/// console summary and the voltage sources of the extracted netlist.
#[derive(Debug, Default, Clone, PartialEq)]
struct Outputs {
    volts: String,
    currents: String,
    summary: String,
    netlist_sources: String,
}

impl Outputs {
    fn sections(&self) -> [(&'static str, &str); 4] {
        [
            ("volts.rpt", &self.volts),
            ("em.rpt", &self.currents),
            ("summary", &self.summary),
            ("pg.sp sources", &self.netlist_sources),
        ]
    }

    fn section_mut(&mut self, name: &str) -> &mut String {
        match name {
            "volts.rpt" => &mut self.volts,
            "em.rpt" => &mut self.currents,
            "summary" => &mut self.summary,
            "pg.sp sources" => &mut self.netlist_sources,
            other => panic!("unknown captured output {other:?}"),
        }
    }
}

/// Instance to terminal voltage, after checking where each row sits.
fn terminal_volts(case: Case, outputs: &Outputs) -> BTreeMap<String, f64> {
    let mut lines = outputs.volts.lines();
    assert_eq!(
        lines.next(),
        Some("Instance,Terminal,Layer,X location,Y location,Voltage")
    );
    let mut volts = BTreeMap::new();
    for line in lines {
        let fields: Vec<&str> = line.split(',').collect();
        let [instance, terminal, layer, x, y, value] = fields[..] else {
            panic!("unreadable voltage row {line:?}");
        };
        let load = case
            .topology
            .loads
            .iter()
            .find(|l| l.name == instance)
            .unwrap_or_else(|| panic!("voltage row of unknown instance {instance:?}"));
        assert_eq!((terminal, layer), (case.kind.net(), "M1"), "{line}");
        assert_eq!(
            (number(x), number(y)),
            (load.at.0 as f64, load.at.1 as f64),
            "{line}"
        );
        assert!(volts.insert(instance.into(), number(value)).is_none());
    }
    assert_eq!(volts.len(), case.topology.loads.len(), "{}", outputs.volts);
    volts
}

fn number(text: &str) -> f64 {
    text.parse()
        .unwrap_or_else(|_| panic!("unreadable number {text:?}"))
}

/// Half a unit of the last digit of a number printed as `d.ddde-xx`.
fn half_unit(text: &str) -> f64 {
    let (mantissa, exponent) = text.split_once('e').expect("scientific notation");
    let decimals = mantissa.split_once('.').map_or(0, |(_, d)| d.len());
    let exponent: i32 = exponent.parse().expect("an exponent");
    0.5 * 10f64.powi(exponent - decimals as i32)
}

/// The printed current of the one resistor at `(x, y)` on M2.
fn pad_current(outputs: &Outputs, (x, y): (i64, i64)) -> &str {
    let at = ("M2", x as f64, y as f64);
    let mut found = Vec::new();
    for line in outputs.currents.lines().skip(1) {
        let fields: Vec<&str> = line.split(',').collect();
        let [l0, x0, y0, l1, x1, y1, amps] = fields[..] else {
            panic!("unreadable current row {line:?}");
        };
        if (l0, number(x0), number(y0)) == at || (l1, number(x1), number(y1)) == at {
            found.push(amps);
        }
    }
    let [amps] = found[..] else {
        panic!("pad ({x}, {y}) has resistor currents {found:?}, not exactly one");
    };
    amps
}

/// The printed `Worstcase IR drop` of the console summary.
fn worst_drop(outputs: &Outputs) -> &str {
    outputs
        .summary
        .lines()
        .find_map(|line| line.strip_prefix("Worstcase IR drop:"))
        .and_then(|rest| rest.split_whitespace().next())
        .unwrap_or_else(|| panic!("no worst drop in {:?}", outputs.summary))
}

/// Every source of the extracted netlist sits on a requested pad.
fn assert_sources_placed(case: Case, outputs: &Outputs) {
    let mut placed: Vec<&str> = outputs
        .netlist_sources
        .lines()
        .map(|line| line.split_whitespace().nth(1).expect("a source node"))
        .collect();
    placed.sort_unstable();
    let mut requested: Vec<String> = case
        .topology
        .pads
        .iter()
        .map(|(x, y)| format!("Node_M2_{}_{}", x * DBU, y * DBU))
        .collect();
    requested.sort_unstable();
    assert_eq!(placed, requested, "{}: source placement", case.name());
}

/// Every way `ours` differs from the external program beyond tolerance.
fn mismatches(case: Case, ours: &Ours, outputs: &Outputs) -> Vec<String> {
    let mut found = Vec::new();
    let mut check = |what: String, ours: f64, theirs: f64, tolerance: f64| {
        if ours.is_nan() || theirs.is_nan() || (ours - theirs).abs() > tolerance {
            found.push(format!(
                "{what}: power-ir {ours}, {PROGRAM} {theirs}, tolerance {tolerance:e}"
            ));
        }
    };
    let theirs = terminal_volts(case, outputs);
    let mut worst_terminal = [0.0_f64; 2];
    for (&instance, &node) in &ours.terminals {
        let (a, b) = (ours.volts(node), theirs[instance]);
        check(format!("terminal {instance}"), a, b, VOLTS_TOL);
        worst_terminal[0] = worst_terminal[0].max((a - case.kind.volts()).abs());
        worst_terminal[1] = worst_terminal[1].max((b - case.kind.volts()).abs());
    }
    let [a, b] = worst_terminal;
    check("worst terminal drop".into(), a, b, VOLTS_TOL);
    let printed = worst_drop(outputs);
    check(
        "worst drop of the summary".into(),
        ours.worst(case.kind),
        number(printed),
        half_unit(printed),
    );
    for (&at, &amps) in case.topology.pads.iter().zip(&ours.pad_amps) {
        let printed = pad_current(outputs, at);
        check(
            format!("current of pad {at:?}"),
            amps.abs(),
            number(printed),
            half_unit(printed),
        );
    }
    found
}

// Running the program and the capture.

/// Runs one case, or `None` when no `openroad` is installed. With the program
/// present, a nonzero exit or a missing output is a failure.
fn run(caller: &Path, case: Case) -> Option<Outputs> {
    let scratch = Scratch::new(&format!("psm-{}", case.name()));
    for (name, content) in inputs(case) {
        fs::write(scratch.dir.join(name), content).expect("write a file of the run");
    }
    let output = Openroad::new(caller).run(ARGS, &scratch.dir)?;
    let stdout = String::from_utf8_lossy(&output.stdout);
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(
        output.status.success(),
        "{}: {PROGRAM} exited with {}:\n{stdout}\n{stderr}",
        case.name(),
        output.status
    );
    let read = |name: &str| {
        fs::read_to_string(scratch.dir.join(name)).unwrap_or_else(|error| {
            panic!("{PROGRAM} wrote no readable {name}: {error}\n{stdout}\n{stderr}")
        })
    };
    let summary: String = stdout
        .lines()
        .skip_while(|line| !line.contains("IR report"))
        .skip(1)
        .take_while(|line| !line.starts_with('#'))
        .map(|line| format!("{line}\n"))
        .collect();
    let netlist_sources = read("pg.sp")
        .lines()
        .filter(|line| line.starts_with('V'))
        .map(|line| format!("{line}\n"))
        .collect();
    Some(Outputs {
        volts: read("volts.rpt"),
        currents: read("em.rpt"),
        summary,
        netlist_sources,
    })
}

fn version(caller: &Path) -> Option<String> {
    let output = Openroad::new(caller).run(&["-version"], &std::env::temp_dir())?;
    assert!(output.status.success(), "{PROGRAM} -version failed");
    Some(String::from_utf8_lossy(&output.stdout).trim().to_owned())
}

struct Capture {
    header: BTreeMap<String, String>,
    inputs: BTreeMap<String, String>,
    outputs: BTreeMap<String, Outputs>,
}

fn parse_capture(text: &str) -> Capture {
    let mut capture = Capture {
        header: BTreeMap::new(),
        inputs: BTreeMap::new(),
        outputs: BTreeMap::new(),
    };
    // The section the lines belong to: `(is an output, case, file)`.
    let mut section: Option<(bool, String, String)> = None;
    for line in text.split_inclusive('\n') {
        let body = line.trim_end();
        let marker = body
            .strip_prefix("----- ")
            .and_then(|rest| rest.strip_suffix(" -----"));
        if let Some(marker) = marker {
            section = marker.split_once(": ").map(|(kind, path)| {
                let (case, file) = path.split_once('/').expect("case/file");
                (kind == "output", case.into(), file.into())
            });
            continue;
        }
        match &section {
            None => {
                let (key, value) = body.split_once(": ").unwrap_or((body, ""));
                capture.header.insert(key.into(), value.into());
            }
            Some((false, case, file)) => capture
                .inputs
                .entry(format!("{case}/{file}"))
                .or_default()
                .push_str(line),
            Some((true, case, file)) => capture
                .outputs
                .entry(case.clone())
                .or_default()
                .section_mut(file)
                .push_str(line),
        }
    }
    capture
}

fn capture_text(version: &str, runs: &[(Case, Outputs)]) -> String {
    let mut text = format!(
        "power-ir differential capture: PDN DC solve against analyze_power_grid of OpenROAD\n\
         program: {PROGRAM}\n\
         version: {version}\n\
         command: {PROGRAM} {}\n",
        ARGS.join(" ")
    );
    for (case, outputs) in runs {
        let name = case.name();
        for (file, content) in inputs(*case) {
            text.push_str(&format!("----- file: {name}/{file} -----\n{content}"));
        }
        for (file, content) in outputs.sections() {
            text.push_str(&format!("----- output: {name}/{file} -----\n{content}"));
        }
    }
    text.push_str("----- end -----\n");
    text
}

fn captured(case: Case) -> Outputs {
    parse_capture(CAPTURE)
        .outputs
        .remove(&case.name())
        .unwrap_or_else(|| panic!("the capture has no run of {}", case.name()))
}

fn assert_agrees(case: Case, outputs: &Outputs) {
    assert_sources_placed(case, outputs);
    let ours = Ours::solve(case, &geometry(case.topology));
    let found = mismatches(case, &ours, outputs);
    assert!(found.is_empty(), "{}: {found:#?}", case.name());
}

// Tests.

#[test]
fn vias_and_pads_sit_on_the_top_layer_nodes() {
    for topology in TOPOLOGIES {
        for &(_, y) in topology.vias.iter().chain(topology.pads) {
            assert_eq!(y % 2, 1, "{}: y = {y}", topology.name);
        }
    }
}

#[test]
fn the_capture_names_the_run_and_holds_its_inputs() {
    let capture = parse_capture(CAPTURE);
    assert_eq!(capture.header["program"], PROGRAM);
    assert!(!capture.header["version"].is_empty());
    assert_eq!(
        capture.header["command"],
        format!("{PROGRAM} {}", ARGS.join(" "))
    );
    let expected: BTreeMap<String, String> = cases()
        .flat_map(|case| {
            inputs(case)
                .into_iter()
                .map(move |(file, content)| (format!("{}/{file}", case.name()), content))
        })
        .collect();
    assert_eq!(capture.inputs, expected);
    assert_eq!(capture.outputs.len(), cases().count());
}

#[test]
fn capture_agrees_with_power_ir() {
    for case in cases() {
        assert_agrees(case, &captured(case));
    }
}

#[test]
fn power_ir_agrees_with_ngspice() {
    let caller = std::env::current_dir().expect("caller directory");
    let search_path = std::env::var_os("PATH");
    for case in cases() {
        let name = case.name();
        let ours = Ours::solve(case, &geometry(case.topology));
        let Some(printed) =
            ngspice::ngspice_output(&name, &ours.model, &caller, search_path.as_deref())
        else {
            eprintln!("skipping `{name}`: no ngspice executable on PATH");
            return;
        };
        let volts = ngspice::node_voltages(&name, &ours.model, &printed);
        for (node, value) in ours.solution.voltages() {
            let reference = volts[node.index()].expect("ngspice prints every node");
            assert!(
                (value - reference).abs() <= SPICE_VOLTS_TOL,
                "{name}: node {}: {value} V, ngspice {reference} V",
                node.index()
            );
        }
        let prefix = if case.topology.pad_ohms.is_some() {
            "vt"
        } else {
            "vi"
        };
        for (k, &amps) in ours.pad_amps.iter().enumerate() {
            let branch = format!("{prefix}{k}#branch");
            // A source's branch current is what flows into its `+` node.
            let reference = -printed
                .lines()
                .find_map(|line| line.trim().strip_prefix(&branch))
                .map(|rest| number(rest.trim()))
                .unwrap_or_else(|| panic!("{name}: no {branch} in {printed}"));
            assert!(
                (amps - reference).abs() <= SPICE_AMPS_TOL,
                "{name}: pad {k}: {amps} A, ngspice {reference} A"
            );
        }
    }
}

/// Negative control: each perturbation of the `power-ir` geometry alone, with
/// the program's run unchanged, must show in the terminal voltages.
#[test]
fn a_perturbed_geometry_fails_against_the_capture() {
    type Perturbation = (&'static str, fn(&mut Geometry));
    let perturbations: [Perturbation; 2] = [
        ("one rail 1% wider", |g| {
            let rail = g.straps.get_mut("r1").expect("rail r1");
            rail.width += rail.width / 100;
        }),
        ("one via 1% more resistive", |g| {
            let via = g.vias.values_mut().next().expect("a via");
            via.resistance *= 1.01;
        }),
    ];
    for case in cases() {
        let outputs = captured(case);
        for (what, perturb) in perturbations {
            let mut input = geometry(case.topology);
            perturb(&mut input);
            let found = mismatches(case, &Ours::solve(case, &input), &outputs);
            assert!(
                found.iter().any(|m| m.starts_with("terminal ")),
                "{}: {what} passes: {found:?}",
                case.name()
            );
        }
    }
}

#[test]
fn live_openroad_agrees_with_the_capture_and_power_ir() {
    let caller = std::env::current_dir().expect("caller directory");
    for case in cases() {
        let Some(outputs) = run(&caller, case) else {
            eprintln!("skipping: no {PROGRAM} executable on PATH");
            return;
        };
        assert_agrees(case, &outputs);
        assert_eq!(outputs, captured(case), "{}: drift", case.name());
    }
}

#[test]
#[ignore = "records the committed capture with the openroad on PATH; set POWER_IR_RECORD_PSM_CAPTURE to the destination file"]
fn record_capture() {
    let destination =
        std::env::var_os("POWER_IR_RECORD_PSM_CAPTURE").expect("set POWER_IR_RECORD_PSM_CAPTURE");
    let caller = std::env::current_dir().expect("caller directory");
    let version = version(&caller).expect("openroad on PATH");
    let runs: Vec<(Case, Outputs)> = cases()
        .map(|case| (case, run(&caller, case).expect("openroad on PATH")))
        .collect();
    fs::write(caller.join(destination), capture_text(&version, &runs)).expect("write the capture");
}
