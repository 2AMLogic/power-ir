//! WASI WebAssembly runner for `power-ir` gate-level power and resistive PDN
//! IR-drop analysis.
//!
//! Reads an RFC 8259 JSON request from standard input, runs Liberty power-table
//! parsing (`power_ir::liberty`), gate-level leakage/internal/switching power
//! analysis and current-tap derivation (`power_ir::power`), and sparse
//! conjugate-gradient multi-layer DC PDN IR-drop solving with unpowered island
//! diagnostics (`power_ir::pdn`), then writes deterministic RFC 8259 JSON to
//! standard output using only the Rust standard library.

#![forbid(unsafe_code)]

mod json;

use std::cmp::Ordering;
use std::collections::{BTreeMap, HashMap};
use std::io::{self, Read};
use std::process::ExitCode;

use json::{parse as parse_json, Fields, JsonWriter};
use power_ir::liberty::{Boundary, Library};
use power_ir::pdn::{
    BranchKind, Currents, DcSolution, Island, Model, NodeId, PadCurrent, SolveError, SolveOptions,
    MAX_LISTED_ISLANDS, MAX_LISTED_ISLAND_NODES,
};
use power_ir::power::{
    analyze, current_taps, Activity, Connection, Instance, Net, Netlist, PinRole, Report, Summary,
    TapMapping,
};
use serde_json::Value;

const SCHEMA: &str = "power-ir/workbench-response/1";
const DEFAULT_TOP_K: usize = 12;
const MAX_TOP_K: usize = 64;
const MAX_LISTED_CELLS: usize = 64;
const MAX_MESH_NODES: usize = 512;
const MAX_MESH_BRANCHES: usize = 1024;
const MAX_NODE_INSTANCES: usize = 16;

fn main() -> ExitCode {
    let mut input = String::new();
    if let Err(err) = io::stdin().read_to_string(&mut input) {
        eprintln!("[stdin] failed to read JSON request: {err}");
        return ExitCode::FAILURE;
    }
    match run_workbench_json(&input) {
        Ok(out) => {
            println!("{out}");
            ExitCode::SUCCESS
        }
        Err(err) => {
            eprintln!("{err}");
            ExitCode::FAILURE
        }
    }
}

#[derive(Debug)]
struct Request {
    design: String,
    liberty: String,
    supply_v_override: Option<f64>,
    clock_hz: f64,
    toggle_scale: f64,
    boundary: Boundary,
    top_k: usize,
    ir_drop_warn_mv: f64,
    ir_drop_limit_mv: f64,
    netlist: NetlistSpec,
    pdn: PdnSpec,
}

#[derive(Debug)]
struct NetlistSpec {
    supply_v: Option<f64>,
    nets: Vec<NetSpec>,
    instances: Vec<InstanceSpec>,
}

#[derive(Debug)]
struct NetSpec {
    name: String,
    wire_capacitance_f: f64,
    slew_s: f64,
    activity: Option<ActivitySpec>,
}

#[derive(Debug, Clone, Copy)]
enum ActivitySpec {
    Aggregate {
        toggles_per_s: f64,
        static_probability: f64,
        scale_with_toggle: bool,
    },
    Edges {
        rise_per_s: f64,
        fall_per_s: f64,
        static_probability: f64,
        scale_with_toggle: bool,
    },
}

#[derive(Debug)]
struct InstanceSpec {
    name: String,
    cell: String,
    pdn_node: String,
    pins: Vec<Connection>,
}

#[derive(Debug)]
struct PdnSpec {
    nominal_v: Option<f64>,
    nodes: Vec<PdnNodeSpec>,
    branches: Vec<PdnBranchSpec>,
    pads: Vec<PdnPadSpec>,
    extra_taps: Vec<ExtraTapSpec>,
}

#[derive(Debug)]
struct PdnNodeSpec {
    name: String,
    layer: String,
    x: f64,
    y: f64,
}

#[derive(Debug)]
struct PdnBranchSpec {
    a: String,
    b: String,
    resistance_ohm: f64,
    kind: BranchKind,
    layer: String,
}

#[derive(Debug)]
enum PdnPadKind {
    Ideal,
    Thevenin { resistance_ohm: f64 },
}

#[derive(Debug)]
struct PdnPadSpec {
    node: String,
    volts_override: Option<f64>,
    kind: PdnPadKind,
    label: String,
}

#[derive(Debug)]
struct ExtraTapSpec {
    node: String,
    current_a: f64,
}

fn parse_request(raw: &str) -> Result<Request, String> {
    let root = parse_json(raw)?;
    if root.as_object().is_none() {
        return Err("[json] top-level request must be a JSON object".to_owned());
    }

    let design = root
        .opt_str("request", "design")?
        .unwrap_or("unnamed_block")
        .trim()
        .to_owned();
    let liberty = root.req_str("request", "liberty")?.to_owned();
    if liberty.trim().is_empty() {
        return Err("[liberty] `liberty` buffer is empty".to_owned());
    }

    let supply_v_override = root.opt_f64("request", "supply_v")?;
    let clock_hz = root.opt_f64("request", "clock_hz")?.unwrap_or(1.0e9);
    if !clock_hz.is_finite() || clock_hz < 0.0 {
        return Err(format!(
            "[request] `clock_hz` must be finite and non-negative, got {clock_hz}"
        ));
    }
    let toggle_scale = root.opt_f64("request", "toggle_scale")?.unwrap_or(1.0);
    if !toggle_scale.is_finite() || toggle_scale < 0.0 {
        return Err(format!(
            "[request] `toggle_scale` must be finite and non-negative, got {toggle_scale}"
        ));
    }

    let boundary = match root.opt_str("request", "boundary")?.unwrap_or("clamp") {
        "clamp" | "Clamp" | "CLAMP" => Boundary::Clamp,
        "extrapolate" | "Extrapolate" | "EXTRAPOLATE" => Boundary::Extrapolate,
        other => {
            return Err(format!(
                "[request] unsupported `boundary` {other:?}; expected \"clamp\" or \"extrapolate\""
            ))
        }
    };

    let top_k = root
        .opt_usize("request", "top_k")?
        .unwrap_or(DEFAULT_TOP_K)
        .clamp(1, MAX_TOP_K);
    let ir_drop_warn_mv = root.opt_f64("request", "ir_drop_warn_mv")?.unwrap_or(25.0);
    let ir_drop_limit_mv = root.opt_f64("request", "ir_drop_limit_mv")?.unwrap_or(45.0);
    if !ir_drop_warn_mv.is_finite()
        || ir_drop_warn_mv <= 0.0
        || !ir_drop_limit_mv.is_finite()
        || ir_drop_limit_mv < ir_drop_warn_mv
    {
        return Err(
            "[request] `ir_drop_warn_mv` and `ir_drop_limit_mv` must satisfy 0 < warn <= limit"
                .to_owned(),
        );
    }

    let netlist_val = root.req_field("request", "netlist")?;
    let netlist = parse_netlist_spec(netlist_val)?;

    let pdn_val = root.req_field("request", "pdn")?;
    let pdn = parse_pdn_spec(pdn_val)?;

    Ok(Request {
        design,
        liberty,
        supply_v_override,
        clock_hz,
        toggle_scale,
        boundary,
        top_k,
        ir_drop_warn_mv,
        ir_drop_limit_mv,
        netlist,
        pdn,
    })
}

fn parse_netlist_spec(v: &Value) -> Result<NetlistSpec, String> {
    if v.as_object().is_none() {
        return Err("[netlist] `netlist` must be a JSON object".to_owned());
    }
    let supply_v = v.opt_f64("netlist", "supply_v")?;
    let nets_arr = v.req_array("netlist", "nets")?;
    let mut nets = Vec::with_capacity(nets_arr.len());
    for (idx, item) in nets_arr.iter().enumerate() {
        let ctx = format!("netlist.nets[{idx}]");
        if item.as_object().is_none() {
            return Err(format!("[netlist] {ctx} must be an object"));
        }
        let name = item.req_str(&ctx, "name")?.to_owned();
        let wire_capacitance_f = if let Some(f) = item.opt_f64(&ctx, "wire_capacitance_f")? {
            f
        } else if let Some(pf) = item.opt_f64(&ctx, "wire_cap_pf")? {
            pf * 1e-12
        } else if let Some(ff) = item.opt_f64(&ctx, "wire_cap_ff")? {
            ff * 1e-15
        } else {
            0.0
        };
        let slew_s = if let Some(s) = item.opt_f64(&ctx, "slew_s")? {
            s
        } else if let Some(ps) = item.opt_f64(&ctx, "slew_ps")? {
            ps * 1e-12
        } else {
            40e-12
        };
        let activity = match item.get("activity") {
            None | Some(Value::Null) => None,
            Some(act_val) => Some(parse_activity_spec(act_val, &format!("{ctx}.activity"))?),
        };
        nets.push(NetSpec {
            name,
            wire_capacitance_f,
            slew_s,
            activity,
        });
    }

    let inst_arr = v.req_array("netlist", "instances")?;
    let mut instances = Vec::with_capacity(inst_arr.len());
    for (idx, item) in inst_arr.iter().enumerate() {
        let ctx = format!("netlist.instances[{idx}]");
        if item.as_object().is_none() {
            return Err(format!("[netlist] {ctx} must be an object"));
        }
        let name = item.req_str(&ctx, "name")?.to_owned();
        let cell = item.req_str(&ctx, "cell")?.to_owned();
        let pdn_node = item.req_str(&ctx, "pdn_node")?.to_owned();
        let pins_arr = item.req_array(&ctx, "pins")?;
        let mut pins = Vec::with_capacity(pins_arr.len());
        for (p_idx, p_val) in pins_arr.iter().enumerate() {
            let p_ctx = format!("{ctx}.pins[{p_idx}]");
            if p_val.as_object().is_none() {
                return Err(format!("[netlist] {p_ctx} must be an object"));
            }
            let pin = p_val.req_str(&p_ctx, "pin")?.to_owned();
            let net = p_val.req_str(&p_ctx, "net")?.to_owned();
            let role = match p_val.req_str(&p_ctx, "role")? {
                "driver" | "Driver" | "output" => PinRole::Driver,
                "receiver" | "Receiver" | "input" => PinRole::Receiver,
                other => {
                    return Err(format!(
                        "[netlist] {p_ctx} invalid `role` {other:?}; expected \"driver\" or \"receiver\""
                    ))
                }
            };
            pins.push(Connection { pin, net, role });
        }
        instances.push(InstanceSpec {
            name,
            cell,
            pdn_node,
            pins,
        });
    }

    Ok(NetlistSpec {
        supply_v,
        nets,
        instances,
    })
}

fn parse_activity_spec(v: &Value, ctx: &str) -> Result<ActivitySpec, String> {
    if v.as_object().is_none() {
        return Err(format!("[netlist] {ctx} must be an object"));
    }
    let kind = v.opt_str(ctx, "kind")?.unwrap_or("aggregate");
    let static_probability = v
        .opt_f64(ctx, "static_prob")?
        .or(v.opt_f64(ctx, "static_probability")?)
        .unwrap_or(0.5);
    let scale_with_toggle = v.opt_bool(ctx, "scale_with_toggle")?.unwrap_or(true);

    match kind {
        "aggregate" => {
            let toggles_per_s = if let Some(tps) = v.opt_f64(ctx, "toggles_per_s")? {
                tps
            } else if let Some(ghz) = v.opt_f64(ctx, "toggles_ghz")? {
                ghz * 1e9
            } else if let Some(mhz) = v.opt_f64(ctx, "toggles_mhz")? {
                mhz * 1e6
            } else {
                return Err(format!(
                    "[netlist] {ctx} requires `toggles_ghz`, `toggles_mhz`, or `toggles_per_s`"
                ));
            };
            Ok(ActivitySpec::Aggregate {
                toggles_per_s,
                static_probability,
                scale_with_toggle,
            })
        }
        "edges" => {
            let rise_per_s = if let Some(rps) = v.opt_f64(ctx, "rise_per_s")? {
                rps
            } else if let Some(ghz) = v.opt_f64(ctx, "rise_ghz")? {
                ghz * 1e9
            } else {
                return Err(format!(
                    "[netlist] {ctx} (`edges`) requires `rise_ghz` or `rise_per_s`"
                ));
            };
            let fall_per_s = if let Some(fps) = v.opt_f64(ctx, "fall_per_s")? {
                fps
            } else if let Some(ghz) = v.opt_f64(ctx, "fall_ghz")? {
                ghz * 1e9
            } else {
                return Err(format!(
                    "[netlist] {ctx} (`edges`) requires `fall_ghz` or `fall_per_s`"
                ));
            };
            Ok(ActivitySpec::Edges {
                rise_per_s,
                fall_per_s,
                static_probability,
                scale_with_toggle,
            })
        }
        other => Err(format!(
            "[netlist] {ctx} unknown activity `kind` {other:?}; expected \"aggregate\" or \"edges\""
        )),
    }
}

fn parse_pdn_spec(v: &Value) -> Result<PdnSpec, String> {
    if v.as_object().is_none() {
        return Err("[pdn] `pdn` must be a JSON object".to_owned());
    }
    let nominal_v = v.opt_f64("pdn", "nominal_v")?;

    let nodes_arr = v.req_array("pdn", "nodes")?;
    if nodes_arr.is_empty() {
        return Err("[pdn] `pdn.nodes` must contain at least one node".to_owned());
    }
    let mut nodes = Vec::with_capacity(nodes_arr.len());
    for (idx, item) in nodes_arr.iter().enumerate() {
        let ctx = format!("pdn.nodes[{idx}]");
        if item.as_object().is_none() {
            return Err(format!("[pdn] {ctx} must be an object"));
        }
        let name = item.req_str(&ctx, "name")?.to_owned();
        let layer = item.opt_str(&ctx, "layer")?.unwrap_or("M1").to_owned();
        let x = item.opt_f64(&ctx, "x")?.unwrap_or(0.0);
        let y = item.opt_f64(&ctx, "y")?.unwrap_or(0.0);
        if !x.is_finite() || !y.is_finite() {
            return Err(format!(
                "[pdn] {ctx} coordinates `x` and `y` must be finite"
            ));
        }
        nodes.push(PdnNodeSpec { name, layer, x, y });
    }

    let branches_arr = v.req_array("pdn", "branches")?;
    let mut branches = Vec::with_capacity(branches_arr.len());
    for (idx, item) in branches_arr.iter().enumerate() {
        let ctx = format!("pdn.branches[{idx}]");
        if item.as_object().is_none() {
            return Err(format!("[pdn] {ctx} must be an object"));
        }
        let a = item.req_str(&ctx, "a")?.to_owned();
        let b = item.req_str(&ctx, "b")?.to_owned();
        let resistance_ohm = if let Some(r) = item.opt_f64(&ctx, "resistance_ohm")? {
            r
        } else {
            item.req_f64(&ctx, "resistance")?
        };
        let kind = match item.opt_str(&ctx, "kind")?.unwrap_or("segment") {
            "segment" | "Segment" => BranchKind::Segment,
            "via" | "Via" => BranchKind::Via,
            other => {
                return Err(format!(
                    "[pdn] {ctx} invalid `kind` {other:?}; expected \"segment\" or \"via\""
                ))
            }
        };
        let default_layer = match kind {
            BranchKind::Segment => "M1",
            BranchKind::Via => "VIA",
        };
        let layer = item
            .opt_str(&ctx, "layer")?
            .unwrap_or(default_layer)
            .to_owned();
        branches.push(PdnBranchSpec {
            a,
            b,
            resistance_ohm,
            kind,
            layer,
        });
    }

    let pads_arr = v.req_array("pdn", "pads")?;
    let mut pads = Vec::with_capacity(pads_arr.len());
    for (idx, item) in pads_arr.iter().enumerate() {
        let ctx = format!("pdn.pads[{idx}]");
        if item.as_object().is_none() {
            return Err(format!("[pdn] {ctx} must be an object"));
        }
        let node = item.req_str(&ctx, "node")?.to_owned();
        let volts_override = item.opt_f64(&ctx, "volts")?;
        let label = item.opt_str(&ctx, "label")?.unwrap_or("").to_owned();
        let kind = match item.opt_str(&ctx, "kind")?.unwrap_or("ideal") {
            "ideal" | "Ideal" => PdnPadKind::Ideal,
            "thevenin" | "Thevenin" => {
                let r = if let Some(r) = item.opt_f64(&ctx, "resistance_ohm")? {
                    r
                } else {
                    item.req_f64(&ctx, "resistance")?
                };
                PdnPadKind::Thevenin { resistance_ohm: r }
            }
            other => {
                return Err(format!(
                    "[pdn] {ctx} invalid `kind` {other:?}; expected \"ideal\" or \"thevenin\""
                ))
            }
        };
        pads.push(PdnPadSpec {
            node,
            volts_override,
            kind,
            label,
        });
    }

    let mut extra_taps = Vec::new();
    if let Some(taps_val) = v.get("extra_taps") {
        if !taps_val.is_null() {
            let taps_arr = taps_val
                .as_array()
                .ok_or_else(|| "[pdn] `pdn.extra_taps` must be an array".to_owned())?;
            for (idx, item) in taps_arr.iter().enumerate() {
                let ctx = format!("pdn.extra_taps[{idx}]");
                if item.as_object().is_none() {
                    return Err(format!("[pdn] {ctx} must be an object"));
                }
                let node = item.req_str(&ctx, "node")?.to_owned();
                let current_a = if let Some(a) = item.opt_f64(&ctx, "current_a")? {
                    a
                } else {
                    item.req_f64(&ctx, "current_ma")? * 1e-3
                };
                extra_taps.push(ExtraTapSpec { node, current_a });
            }
        }
    }

    Ok(PdnSpec {
        nominal_v,
        nodes,
        branches,
        pads,
        extra_taps,
    })
}

impl ActivitySpec {
    fn to_activity(self, toggle_scale: f64) -> Activity {
        match self {
            Self::Aggregate {
                toggles_per_s,
                static_probability,
                scale_with_toggle,
            } => {
                let scale = if scale_with_toggle { toggle_scale } else { 1.0 };
                Activity::Aggregate {
                    toggles_per_s: toggles_per_s * scale,
                    static_probability,
                }
            }
            Self::Edges {
                rise_per_s,
                fall_per_s,
                static_probability,
                scale_with_toggle,
            } => {
                let scale = if scale_with_toggle { toggle_scale } else { 1.0 };
                Activity::Edges {
                    rise_per_s: rise_per_s * scale,
                    fall_per_s: fall_per_s * scale,
                    static_probability,
                }
            }
        }
    }
}

pub fn run_workbench_json(raw_input: &str) -> Result<String, String> {
    let req = parse_request(raw_input)?;

    // 1. Parse Liberty library using power_ir::liberty.
    let library = Library::parse(&req.liberty).map_err(|err| format!("[liberty] {err}"))?;

    let supply_v = req
        .supply_v_override
        .or(req.pdn.nominal_v)
        .or(req.netlist.supply_v)
        .or(library.nom_voltage_v)
        .unwrap_or(0.90);
    if !supply_v.is_finite() || supply_v <= 0.0 {
        return Err(format!(
            "[power] supply voltage must be finite and positive, got {supply_v}"
        ));
    }

    // 2. Build power_ir::power::Netlist and compute driven net total loads for telemetry.
    let default_activity = Activity::vectorless(req.clock_hz * req.toggle_scale);
    let nets: Vec<Net> = req
        .netlist
        .nets
        .iter()
        .map(|n| Net {
            name: n.name.clone(),
            wire_capacitance_f: n.wire_capacitance_f,
            slew_s: n.slew_s,
            activity: n.activity.map(|a| a.to_activity(req.toggle_scale)),
        })
        .collect();

    let instances: Vec<Instance> = req
        .netlist
        .instances
        .iter()
        .map(|inst| Instance {
            name: inst.name.clone(),
            cell: inst.cell.clone(),
            pins: inst.pins.clone(),
        })
        .collect();

    let netlist = Netlist {
        supply_v,
        default_activity,
        nets,
        instances,
    };

    // 3. Run gate-level power analysis and canonical Summary via power_ir::power.
    let power_report =
        analyze(&library, &netlist, req.boundary).map_err(|diag| format!("[power] {diag}"))?;
    let power_summary =
        Summary::new(&power_report, req.top_k).map_err(|err| format!("[power] {err}"))?;

    // Compute total driven net load (wire + receiver pin capacitances) per net for UI inspection.
    let mut net_load_f: HashMap<&str, f64> = req
        .netlist
        .nets
        .iter()
        .map(|n| (n.name.as_str(), n.wire_capacitance_f))
        .collect();
    for inst in &req.netlist.instances {
        if let Some(cell) = library.cell(&inst.cell) {
            for conn in &inst.pins {
                if conn.role == PinRole::Receiver {
                    if let Some(cap_f) = cell.pin(&conn.pin).and_then(|p| p.capacitance_f) {
                        if let Some(slot) = net_load_f.get_mut(conn.net.as_str()) {
                            *slot += cap_f;
                        }
                    }
                }
            }
        }
    }

    // 4. Assemble power_ir::pdn::Model.
    let mut pdn_model = Model::new();
    let mut node_by_name: HashMap<&str, NodeId> = HashMap::with_capacity(req.pdn.nodes.len());
    for node_spec in &req.pdn.nodes {
        if node_by_name.contains_key(node_spec.name.as_str()) {
            return Err(format!(
                "[pdn] duplicate PDN node name {:?}",
                node_spec.name
            ));
        }
        let id = pdn_model.add_node(&node_spec.name);
        node_by_name.insert(node_spec.name.as_str(), id);
    }

    let mut segment_count = 0usize;
    let mut via_count = 0usize;
    let mut branch_endpoints: Vec<(usize, usize)> = Vec::with_capacity(req.pdn.branches.len());
    for (idx, br) in req.pdn.branches.iter().enumerate() {
        let &a = node_by_name.get(br.a.as_str()).ok_or_else(|| {
            format!(
                "[pdn] branch #{idx} endpoint `a` ({:?}) does not match any PDN node",
                br.a
            )
        })?;
        let &b = node_by_name.get(br.b.as_str()).ok_or_else(|| {
            format!(
                "[pdn] branch #{idx} endpoint `b` ({:?}) does not match any PDN node",
                br.b
            )
        })?;
        match br.kind {
            BranchKind::Segment => {
                pdn_model.add_segment(a, b, br.resistance_ohm);
                segment_count += 1;
            }
            BranchKind::Via => {
                pdn_model.add_via(a, b, br.resistance_ohm);
                via_count += 1;
            }
        }
        branch_endpoints.push((a.index(), b.index()));
    }

    let mut pad_node_indices: Vec<usize> = Vec::with_capacity(req.pdn.pads.len());
    let mut pad_volts_applied: Vec<f64> = Vec::with_capacity(req.pdn.pads.len());
    let mut node_pad_meta: Vec<Option<(&'static str, usize)>> = vec![None; req.pdn.nodes.len()];
    for (idx, pad) in req.pdn.pads.iter().enumerate() {
        let &node_id = node_by_name
            .get(pad.node.as_str())
            .ok_or_else(|| format!("[pdn] pad #{idx} refers to unknown PDN node {:?}", pad.node))?;
        let volts = pad.volts_override.unwrap_or(supply_v);
        let kind_str = match pad.kind {
            PdnPadKind::Ideal => {
                pdn_model.add_ideal_pad(node_id, volts);
                "ideal"
            }
            PdnPadKind::Thevenin { resistance_ohm } => {
                pdn_model.add_thevenin_pad(node_id, volts, resistance_ohm);
                "thevenin"
            }
        };
        pad_node_indices.push(node_id.index());
        pad_volts_applied.push(volts);
        if node_pad_meta[node_id.index()].is_none() || kind_str == "ideal" {
            node_pad_meta[node_id.index()] = Some((kind_str, idx));
        }
    }

    // 5. Derive PDN current-sink taps from gate-level power using power_ir::power::current_taps.
    let mut tap_mappings = Vec::with_capacity(req.netlist.instances.len());
    let mut inst_meta_by_name: HashMap<&str, (&InstanceSpec, f64)> =
        HashMap::with_capacity(req.netlist.instances.len());
    let mut instances_on_node: Vec<Vec<&str>> = vec![Vec::new(); req.pdn.nodes.len()];

    for inst in &req.netlist.instances {
        let &node_id = node_by_name.get(inst.pdn_node.as_str()).ok_or_else(|| {
            format!(
                "[taps] instance {:?} maps to unknown PDN node {:?}",
                inst.name, inst.pdn_node
            )
        })?;
        tap_mappings.push(TapMapping {
            instance: inst.name.clone(),
            node: node_id,
        });
        instances_on_node[node_id.index()].push(inst.name.as_str());
        let driven_load_f: f64 = inst
            .pins
            .iter()
            .filter(|c| c.role == PinRole::Driver)
            .filter_map(|c| net_load_f.get(c.net.as_str()).copied())
            .sum();
        inst_meta_by_name.insert(inst.name.as_str(), (inst, driven_load_f));
    }
    for list in &mut instances_on_node {
        list.sort_unstable();
    }

    let derived_taps = current_taps(&power_report, &pdn_model, supply_v, &tap_mappings)
        .map_err(|err| format!("[taps] {err}"))?;

    let mut tap_amps_by_node = vec![0.0_f64; req.pdn.nodes.len()];
    for tap in &derived_taps {
        pdn_model.add_current_sink(tap.node, tap.current);
        tap_amps_by_node[tap.node.index()] += tap.current;
    }
    for (idx, extra) in req.pdn.extra_taps.iter().enumerate() {
        let &node_id = node_by_name.get(extra.node.as_str()).ok_or_else(|| {
            format!(
                "[pdn] extra_taps[{idx}] refers to unknown PDN node {:?}",
                extra.node
            )
        })?;
        if extra.current_a != 0.0 {
            pdn_model.add_current_sink(node_id, extra.current_a);
            tap_amps_by_node[node_id.index()] += extra.current_a;
        }
    }

    // 6. Solve DC resistive PDN via power_ir::pdn::Model::solve.
    let reference_v = pad_volts_applied
        .iter()
        .copied()
        .fold(0.0_f64, f64::max)
        .max(supply_v);

    let (solved, unpowered) = match pdn_model.solve(&SolveOptions::default()) {
        Ok(solution) => {
            let solved = SolvedPdn::new(
                &pdn_model,
                solution,
                &pad_node_indices,
                &req.pdn.nodes,
                reference_v,
            )?;
            (Some(solved), None)
        }
        Err(err @ SolveError::Unpowered { .. }) => {
            let message = err.to_string();
            let SolveError::Unpowered { islands } = err else {
                unreachable!("the arm above matched `Unpowered`")
            };
            (
                None,
                Some(UnpoweredIslands::new(message, islands, &tap_amps_by_node)),
            )
        }
        Err(other_err) => return Err(format!("[pdn] {other_err}")),
    };
    let solved = solved.as_ref();
    let island_of = |idx: usize| unpowered.as_ref().and_then(|d| d.island_of_node[idx]);

    let mut j = JsonWriter::new();
    j.begin_obj();
    j.field_str("schema", SCHEMA);
    j.field_str("design", &req.design);
    j.field_str("library", &library.name);

    let status = match solved {
        Some(s) if s.worst_drop_mv > req.ir_drop_limit_mv => "HOTSPOT",
        Some(s) if s.worst_drop_mv > req.ir_drop_warn_mv => "WARN",
        Some(_) => "CLEAN",
        None => "UNPOWERED_ISLAND",
    };
    j.field_str("status", status);

    write_common_sections(
        &mut j,
        &req,
        supply_v,
        &library,
        &power_report,
        &power_summary,
        &inst_meta_by_name,
    );

    j.key("pdn");
    j.begin_obj();
    j.field_bool("solved", solved.is_some());
    j.field_usize("node_count", req.pdn.nodes.len());
    j.field_usize("branch_count", req.pdn.branches.len());
    j.field_usize("segment_count", segment_count);
    j.field_usize("via_count", via_count);
    j.field_usize("pad_count", req.pdn.pads.len());
    j.field_usize("tap_count", pdn_model.current_taps().len());
    j.field_f64("reference_v", reference_v);
    j.field_opt_f64("min_voltage_v", solved.map(|s| s.min_voltage_v));
    j.field_opt_f64("worst_drop_mv", solved.map(|s| s.worst_drop_mv));
    j.field_opt_f64(
        "worst_drop_pct",
        solved.map(|s| drop_pct(s.worst_drop_mv, reference_v)),
    );
    j.field_opt_str(
        "worst_node",
        solved
            .and_then(|s| s.worst_node_idx)
            .map(|i| req.pdn.nodes[i].name.as_str()),
    );
    j.field_f64(
        "max_branch_current_ma",
        solved.map_or(0.0, |s| s.max_branch_current_ma),
    );
    j.field_opt_usize(
        "hottest_branch_index",
        solved.and_then(|s| s.hottest_branch_idx),
    );

    j.key("solver");
    match solved {
        Some(s) => {
            j.begin_obj();
            j.field_usize("iterations", s.solution.iterations());
            j.field_f64("residual_norm_a", s.solution.residual_norm());
            j.field_f64("rhs_norm_a", s.solution.rhs_norm());
            j.field_f64("tolerance", s.solution.tolerance());
            j.end_obj();
        }
        None => j.null_val(),
    }

    j.key("balance");
    match solved {
        Some(s) => {
            let bal = s.currents.balance;
            j.begin_obj();
            j.field_f64("pad_current_ma", bal.pad_current * 1e3);
            j.field_f64("tap_current_ma", bal.tap_current * 1e3);
            j.field_f64("current_tolerance_a", bal.current_tolerance);
            j.field_bool("conserves_current", bal.conserves_current());
            j.field_f64("pad_power_mw", bal.pad_power * 1e3);
            j.field_f64("tap_power_mw", bal.tap_power * 1e3);
            j.field_f64("branch_loss_mw", bal.branch_loss * 1e3);
            j.field_f64("thevenin_loss_mw", bal.thevenin_loss * 1e3);
            j.field_f64("power_tolerance_w", bal.power_tolerance);
            j.field_bool("balances_power", bal.balances_power());
            j.end_obj();
        }
        None => j.null_val(),
    }

    j.key("island_diagnostic");
    match &unpowered {
        Some(d) => write_island_diagnostic(&mut j, d, &tap_amps_by_node),
        None => j.null_val(),
    }

    // Mesh nodes (bounded).
    j.field_bool("nodes_truncated", req.pdn.nodes.len() > MAX_MESH_NODES);
    j.key("nodes");
    j.begin_arr();
    for (idx, n_spec) in req.pdn.nodes.iter().take(MAX_MESH_NODES).enumerate() {
        let volts = solved.map(|s| s.node_volts[idx]);
        let drop_mv = solved.map(|s| s.node_drops_mv[idx]);
        let island = island_of(idx);
        j.begin_obj();
        j.field_usize("index", idx);
        j.field_str("name", &n_spec.name);
        j.field_str("layer", &n_spec.layer);
        j.field_f64("x", n_spec.x);
        j.field_f64("y", n_spec.y);
        j.field_opt_f64("volts", volts);
        j.field_opt_f64("drop_mv", drop_mv);
        j.field_opt_f64("drop_pct", drop_mv.map(|d| drop_pct(d, reference_v)));
        j.field_f64("tap_ma", tap_amps_by_node[idx] * 1e3);
        j.field_opt_f64("residual_a", solved.map(|s| s.currents.node_residuals[idx]));
        j.field_bool("is_pad", node_pad_meta[idx].is_some());
        j.field_opt_str("pad_kind", node_pad_meta[idx].map(|(k, _)| k));
        j.field_opt_f64(
            "pad_amps_ma",
            node_pad_meta[idx]
                .and(solved)
                .map(|s| s.node_pad_amps[idx] * 1e3),
        );
        j.field_bool("is_island", island.is_some());
        j.field_opt_usize("island_index", island);
        write_node_instances(&mut j, &instances_on_node[idx]);
        j.end_obj();
    }
    j.end_arr();

    // Mesh branches (bounded).
    j.field_bool(
        "branches_truncated",
        req.pdn.branches.len() > MAX_MESH_BRANCHES,
    );
    j.key("branches");
    j.begin_arr();
    for (idx, br_spec) in req.pdn.branches.iter().take(MAX_MESH_BRANCHES).enumerate() {
        let (a_idx, b_idx) = branch_endpoints[idx];
        let flow = solved.map(|s| {
            (
                s.currents.branches[idx],
                s.node_volts[a_idx] - s.node_volts[b_idx],
            )
        });
        j.begin_obj();
        j.field_usize("index", idx);
        j.field_str("a", &br_spec.a);
        j.field_str("b", &br_spec.b);
        j.field_usize("a_index", a_idx);
        j.field_usize("b_index", b_idx);
        j.field_str("kind", branch_kind_str(br_spec.kind));
        j.field_str("layer", &br_spec.layer);
        j.field_f64("resistance_ohm", br_spec.resistance_ohm);
        j.field_opt_f64("current_ma", flow.map(|(amps, _)| amps * 1e3));
        j.field_opt_f64("abs_current_ma", flow.map(|(amps, _)| amps.abs() * 1e3));
        j.field_opt_f64("drop_mv", flow.map(|(_, drop_v)| drop_v.abs() * 1e3));
        j.field_opt_f64(
            "loss_uw",
            flow.map(|(amps, drop_v)| (amps * drop_v).abs() * 1e6),
        );
        j.field_bool(
            "is_island",
            island_of(a_idx).is_some() || island_of(b_idx).is_some(),
        );
        j.end_obj();
    }
    j.end_arr();

    // Pads.
    j.key("pads");
    j.begin_arr();
    for (idx, pad_spec) in req.pdn.pads.iter().enumerate() {
        let pad_curr = solved.map(|s| s.currents.pads[idx]);
        let shared_pads = match pad_curr {
            Some(PadCurrent::Shared { pads, .. }) => pads,
            Some(PadCurrent::Own { .. }) | None => 1,
        };
        let (kind_name, res_opt) = match pad_spec.kind {
            PdnPadKind::Ideal => ("ideal", None),
            PdnPadKind::Thevenin { resistance_ohm } => ("thevenin", Some(resistance_ohm)),
        };
        j.begin_obj();
        j.field_usize("index", idx);
        j.field_str("node", &pad_spec.node);
        j.field_usize("node_index", pad_node_indices[idx]);
        j.field_str("kind", kind_name);
        j.field_f64("volts", pad_volts_applied[idx]);
        j.field_opt_f64("resistance_ohm", res_opt);
        j.field_opt_f64("current_ma", pad_curr.map(|c| c.amps() * 1e3));
        j.field_usize("shared_pads", shared_pads);
        j.field_str("label", &pad_spec.label);
        j.end_obj();
    }
    j.end_arr();

    // Bounded top-K worst IR-drop nodes.
    j.field_bool(
        "top_drop_truncated",
        solved.is_some_and(|s| s.drop_order.len() > req.top_k),
    );
    j.key("top_drop_nodes");
    j.begin_arr();
    if let Some(s) = solved {
        for (rank, &idx) in s.drop_order.iter().take(req.top_k).enumerate() {
            let drop_mv = s.node_drops_mv[idx];
            j.begin_obj();
            j.field_usize("rank", rank + 1);
            j.field_usize("node_index", idx);
            j.field_str("node", &req.pdn.nodes[idx].name);
            j.field_str("layer", &req.pdn.nodes[idx].layer);
            j.field_f64("volts", s.node_volts[idx]);
            j.field_f64("drop_mv", drop_mv);
            j.field_f64("drop_pct", drop_pct(drop_mv, reference_v));
            j.field_f64("tap_ma", tap_amps_by_node[idx] * 1e3);
            j.end_obj();
        }
    }
    j.end_arr();

    // Bounded top-K highest-current branches.
    j.field_bool(
        "top_branches_truncated",
        solved.is_some_and(|s| s.branch_order.len() > req.top_k),
    );
    j.key("top_branches");
    j.begin_arr();
    if let Some(s) = solved {
        for (rank, &idx) in s.branch_order.iter().take(req.top_k).enumerate() {
            let br_spec = &req.pdn.branches[idx];
            let (a_idx, b_idx) = branch_endpoints[idx];
            let amps = s.currents.branches[idx];
            let (from_name, to_name) = if amps >= 0.0 {
                (br_spec.a.as_str(), br_spec.b.as_str())
            } else {
                (br_spec.b.as_str(), br_spec.a.as_str())
            };
            let drop_v = (s.node_volts[a_idx] - s.node_volts[b_idx]).abs();
            j.begin_obj();
            j.field_usize("rank", rank + 1);
            j.field_usize("branch_index", idx);
            j.field_str("from", from_name);
            j.field_str("to", to_name);
            j.field_str("kind", branch_kind_str(br_spec.kind));
            j.field_str("layer", &br_spec.layer);
            j.field_f64("resistance_ohm", br_spec.resistance_ohm);
            j.field_f64("abs_current_ma", amps.abs() * 1e3);
            j.field_f64("drop_mv", drop_v * 1e3);
            j.field_f64("loss_uw", amps.abs() * drop_v * 1e6);
            j.end_obj();
        }
    }
    j.end_arr();

    j.end_obj(); // end pdn

    j.end_obj();
    Ok(j.finish())
}

#[derive(Debug)]
struct SolvedPdn {
    solution: DcSolution,
    node_volts: Vec<f64>,
    node_drops_mv: Vec<f64>,
    currents: Currents,
    node_pad_amps: Vec<f64>,
    min_voltage_v: f64,
    worst_drop_mv: f64,
    worst_node_idx: Option<usize>,
    max_branch_current_ma: f64,
    hottest_branch_idx: Option<usize>,
    drop_order: Vec<usize>,
    branch_order: Vec<usize>,
}

impl SolvedPdn {
    fn new(
        model: &Model,
        solution: DcSolution,
        pad_node_indices: &[usize],
        nodes: &[PdnNodeSpec],
        reference_v: f64,
    ) -> Result<Self, String> {
        let currents = model
            .currents(&solution)
            .map_err(|err| format!("[pdn] failed to recover currents: {err}"))?;

        let mut node_volts = vec![0.0_f64; nodes.len()];
        for (nid, v) in solution.voltages() {
            node_volts[nid.index()] = v;
        }

        let mut node_drops_mv = Vec::with_capacity(nodes.len());
        let mut min_voltage_v = f64::INFINITY;
        let mut worst_drop_mv = 0.0_f64;
        let mut worst_node_idx: Option<usize> = None;
        for (idx, &v) in node_volts.iter().enumerate() {
            min_voltage_v = min_voltage_v.min(v);
            let drop_mv = ((reference_v - v) * 1e3).max(0.0);
            node_drops_mv.push(drop_mv);
            if worst_node_idx.is_none() || drop_mv > worst_drop_mv {
                worst_drop_mv = drop_mv;
                worst_node_idx = Some(idx);
            }
        }
        if !min_voltage_v.is_finite() {
            min_voltage_v = reference_v;
        }

        // Aggregate delivered current per node from pads.
        let mut node_pad_amps = vec![0.0_f64; nodes.len()];
        let mut ideal_seen_on_node = vec![false; nodes.len()];
        for (p_idx, pad_curr) in currents.pads.iter().enumerate() {
            let n_idx = pad_node_indices[p_idx];
            match *pad_curr {
                PadCurrent::Own { amps } => node_pad_amps[n_idx] += amps,
                PadCurrent::Shared { amps, .. } => {
                    if !ideal_seen_on_node[n_idx] {
                        node_pad_amps[n_idx] += amps;
                        ideal_seen_on_node[n_idx] = true;
                    }
                }
            }
        }

        let mut max_branch_current_ma = 0.0_f64;
        let mut hottest_branch_idx: Option<usize> = None;
        for (b_idx, &amps) in currents.branches.iter().enumerate() {
            let abs_ma = amps.abs() * 1e3;
            if hottest_branch_idx.is_none() || abs_ma > max_branch_current_ma {
                max_branch_current_ma = abs_ma;
                hottest_branch_idx = Some(b_idx);
            }
        }

        let mut drop_order: Vec<usize> = (0..nodes.len()).collect();
        drop_order.sort_by(|&a, &b| {
            node_drops_mv[b]
                .partial_cmp(&node_drops_mv[a])
                .unwrap_or(Ordering::Equal)
                .then_with(|| nodes[a].name.cmp(&nodes[b].name))
        });

        let mut branch_order: Vec<usize> = (0..currents.branches.len()).collect();
        branch_order.sort_by(|&a, &b| {
            currents.branches[b]
                .abs()
                .partial_cmp(&currents.branches[a].abs())
                .unwrap_or(Ordering::Equal)
                .then_with(|| a.cmp(&b))
        });

        Ok(Self {
            solution,
            node_volts,
            node_drops_mv,
            currents,
            node_pad_amps,
            min_voltage_v,
            worst_drop_mv,
            worst_node_idx,
            max_branch_current_ma,
            hottest_branch_idx,
            drop_order,
            branch_order,
        })
    }
}

#[derive(Debug)]
struct UnpoweredIslands {
    message: String,
    islands: Vec<Island>,
    island_of_node: Vec<Option<usize>>,
    total_unpowered_nodes: usize,
    unserved_tap_a: f64,
}

impl UnpoweredIslands {
    fn new(message: String, islands: Vec<Island>, tap_amps_by_node: &[f64]) -> Self {
        let mut island_of_node = vec![None; tap_amps_by_node.len()];
        let mut total_unpowered_nodes = 0;
        let mut unserved_tap_a = 0.0;
        for (isl_idx, isl) in islands.iter().enumerate() {
            total_unpowered_nodes += isl.nodes.len();
            for label in &isl.nodes {
                let n_idx = label.id.index();
                island_of_node[n_idx] = Some(isl_idx);
                unserved_tap_a += tap_amps_by_node[n_idx];
            }
        }
        Self {
            message,
            islands,
            island_of_node,
            total_unpowered_nodes,
            unserved_tap_a,
        }
    }
}

fn drop_pct(drop_mv: f64, reference_v: f64) -> f64 {
    if reference_v > 0.0 {
        (drop_mv * 1e-3 / reference_v) * 100.0
    } else {
        0.0
    }
}

fn write_island_diagnostic(
    j: &mut JsonWriter,
    unpowered: &UnpoweredIslands,
    tap_amps_by_node: &[f64],
) {
    let islands = &unpowered.islands;
    j.begin_obj();
    j.field_str("message", &unpowered.message);
    j.field_usize("total_islands", islands.len());
    j.field_usize("total_unpowered_nodes", unpowered.total_unpowered_nodes);
    j.field_f64("unserved_tap_ma", unpowered.unserved_tap_a * 1e3);
    j.field_usize(
        "omitted_islands",
        islands.len().saturating_sub(MAX_LISTED_ISLANDS),
    );
    j.key("islands");
    j.begin_arr();
    for (isl_idx, isl) in islands.iter().take(MAX_LISTED_ISLANDS).enumerate() {
        let isl_tap_ma: f64 = isl
            .nodes
            .iter()
            .map(|l| tap_amps_by_node[l.id.index()] * 1e3)
            .sum();
        j.begin_obj();
        j.field_usize("index", isl_idx);
        j.field_usize("node_count", isl.nodes.len());
        j.field_f64("tap_ma", isl_tap_ma);
        j.field_usize(
            "omitted_nodes",
            isl.nodes.len().saturating_sub(MAX_LISTED_ISLAND_NODES),
        );
        j.key("nodes");
        j.begin_arr();
        for label in isl.nodes.iter().take(MAX_LISTED_ISLAND_NODES) {
            j.str_val(&label.name);
        }
        j.end_arr();
        j.end_obj();
    }
    j.end_arr();
    j.end_obj();
}

fn write_common_sections(
    j: &mut JsonWriter,
    req: &Request,
    supply_v: f64,
    library: &Library,
    power_report: &Report,
    power_summary: &Summary,
    inst_meta_by_name: &HashMap<&str, (&InstanceSpec, f64)>,
) {
    let boundary_str = match req.boundary {
        Boundary::Clamp => "clamp",
        Boundary::Extrapolate => "extrapolate",
    };

    j.key("operating_point");
    j.begin_obj();
    j.field_f64("supply_v", supply_v);
    j.field_f64("clock_hz", req.clock_hz);
    j.field_f64("toggle_scale", req.toggle_scale);
    j.field_f64(
        "effective_clock_ghz",
        (req.clock_hz * req.toggle_scale) * 1e-9,
    );
    j.field_str("boundary", boundary_str);
    j.field_f64("ir_drop_warn_mv", req.ir_drop_warn_mv);
    j.field_f64("ir_drop_limit_mv", req.ir_drop_limit_mv);
    j.field_usize("top_k", req.top_k);
    j.field_usize("net_count", req.netlist.nets.len());
    j.field_usize("instance_count", req.netlist.instances.len());
    j.end_obj();

    j.key("liberty_info");
    j.begin_obj();
    j.field_str("name", &library.name);
    j.field_opt_f64("nom_voltage_v", library.nom_voltage_v);
    j.field_f64("time_unit_s", library.units.time_s);
    j.field_f64("voltage_unit_v", library.units.voltage_v);
    j.field_opt_f64("capacitance_unit_f", library.units.capacitance_f);
    j.field_opt_f64("leakage_unit_w", library.units.leakage_power_w);
    j.field_opt_f64("internal_energy_unit_j", library.units.internal_energy_j());
    j.field_usize("cell_count", library.cells.len());
    j.field_usize("template_count", library.templates.len());
    j.field_bool("cells_truncated", library.cells.len() > MAX_LISTED_CELLS);
    j.key("cells");
    j.begin_arr();
    for cell in library.cells.iter().take(MAX_LISTED_CELLS) {
        let mut min_fj = f64::INFINITY;
        let mut max_fj = 0.0_f64;
        for ip in &cell.internal_power {
            for &val_j in ip.rise_power.values.iter().chain(&ip.fall_power.values) {
                min_fj = min_fj.min(val_j * 1e15);
                max_fj = max_fj.max(val_j * 1e15);
            }
        }
        j.begin_obj();
        j.field_str("name", &cell.name);
        j.field_f64("leakage_uw", cell.leakage_power_w * 1e6);
        j.field_usize("state_leakage_groups", cell.state_leakage.len());
        j.field_usize("pin_count", cell.pins.len());
        j.field_usize("internal_power_groups", cell.internal_power.len());
        j.field_opt_f64("min_internal_fj", min_fj.is_finite().then_some(min_fj));
        j.field_opt_f64(
            "max_internal_fj",
            (!cell.internal_power.is_empty()).then_some(max_fj),
        );
        j.end_obj();
    }
    j.end_arr();
    j.end_obj();

    let design_total_w = power_summary.design.total_w;

    // Cell-type usage breakdown in deterministic BTreeMap order.
    let mut by_cell: BTreeMap<&str, (usize, f64)> = BTreeMap::new();
    for entry in &power_report.instances {
        if let Some(&(spec, _)) = inst_meta_by_name.get(entry.instance.as_str()) {
            let slot = by_cell.entry(spec.cell.as_str()).or_insert((0, 0.0));
            slot.0 += 1;
            slot.1 += entry.power.total_w();
        }
    }

    j.key("power");
    j.begin_obj();
    j.field_raw_json("report_summary", &power_summary.to_string());
    j.field_f64("total_tap_current_ma", (design_total_w / supply_v) * 1e3);
    j.field_bool("instances_truncated", power_summary.truncated);
    j.key("instances");
    j.begin_arr();
    for entry in &power_summary.top {
        let (cell_name, pdn_node, driven_net, driven_load_f) =
            match inst_meta_by_name.get(entry.instance.as_str()) {
                Some(&(spec, load_f)) => {
                    let first_driven = spec
                        .pins
                        .iter()
                        .find(|c| c.role == PinRole::Driver)
                        .map(|c| c.net.as_str());
                    (
                        spec.cell.as_str(),
                        spec.pdn_node.as_str(),
                        first_driven,
                        load_f,
                    )
                }
                None => ("", "", None, 0.0),
            };
        let total_w = entry.power.total_w();
        let share_pct = if design_total_w > 0.0 {
            (total_w / design_total_w) * 100.0
        } else {
            0.0
        };
        j.begin_obj();
        j.field_usize("rank", entry.rank);
        j.field_str("instance", &entry.instance);
        j.field_str("cell", cell_name);
        j.field_str("pdn_node", pdn_node);
        j.field_opt_str("driven_net", driven_net);
        j.field_f64("driven_load_pf", driven_load_f * 1e12);
        j.field_f64("leakage_uw", entry.power.leakage_w * 1e6);
        j.field_f64("internal_uw", entry.power.internal_w * 1e6);
        j.field_f64("switching_uw", entry.power.switching_w * 1e6);
        j.field_f64("total_uw", total_w * 1e6);
        j.field_f64("total_mw", total_w * 1e3);
        j.field_f64("tap_ma", (total_w / supply_v) * 1e3);
        j.field_f64("share_pct", share_pct);
        j.end_obj();
    }
    j.end_arr();

    j.key("by_cell");
    j.begin_arr();
    for (cell_name, (count, power_w)) in by_cell {
        j.begin_obj();
        j.field_str("cell", cell_name);
        j.field_usize("instance_count", count);
        j.field_f64("total_mw", power_w * 1e3);
        j.end_obj();
    }
    j.end_arr();
    j.end_obj();
}

fn write_node_instances(j: &mut JsonWriter, names: &[&str]) {
    j.field_usize(
        "omitted_instances",
        names.len().saturating_sub(MAX_NODE_INSTANCES),
    );
    j.key("instances");
    j.begin_arr();
    for &name in names.iter().take(MAX_NODE_INSTANCES) {
        j.str_val(name);
    }
    j.end_arr();
}

fn branch_kind_str(kind: BranchKind) -> &'static str {
    match kind {
        BranchKind::Segment => "segment",
        BranchKind::Via => "via",
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SAMPLE_LIB: &str = r#"
      library (cmos28_demo) {
        time_unit : "1ps";
        voltage_unit : "1V";
        capacitive_load_unit (1.0, pf);
        leakage_power_unit : "1uW";
        nom_voltage : 0.90;

        power_lut_template (lut_2x2) {
          variable_1 : input_transition_time;
          variable_2 : total_output_net_capacitance;
          index_1 ("20.0, 80.0");
          index_2 ("0.2, 1.0");
        }

        cell (BUF_BANK) {
          cell_leakage_power : 40.0;
          leakage_power () { when : "A"; value : 60.0; }
          leakage_power () { when : "!A"; value : 20.0; }
          pin (A) { capacitance : 0.10; }
          pin (Z) {
            capacitance : 0.0;
            internal_power () {
              related_pin : "A";
              rise_power (lut_2x2) { values ("0.40, 0.90", "0.60, 1.20"); }
              fall_power (lut_2x2) { values ("0.35, 0.85", "0.55, 1.15"); }
            }
          }
        }
      }
    "#;

    fn sample_request(include_via: bool, toggle_scale: f64, supply_v: f64) -> String {
        let via_entry = if include_via {
            r#",{"a":"m5_1","b":"m4_1","resistance_ohm":0.25,"kind":"via","layer":"VIA45"}"#
        } else {
            ""
        };
        let mut w = JsonWriter::new();
        w.begin_obj();
        w.field_str("design", "unit_demo");
        w.field_str("liberty", SAMPLE_LIB);
        w.field_f64("supply_v", supply_v);
        w.field_f64("clock_hz", 1.0e9);
        w.field_f64("toggle_scale", toggle_scale);
        w.field_str("boundary", "clamp");
        w.field_usize("top_k", 8);
        w.field_f64("ir_drop_warn_mv", 10.0);
        w.field_f64("ir_drop_limit_mv", 25.0);
        w.field_raw_json(
            "netlist",
            r#"{
              "nets":[
                {"name":"in0","wire_cap_pf":0.05,"slew_ps":40.0,"activity":{"kind":"aggregate","toggles_ghz":1.0,"static_prob":0.5}},
                {"name":"n0","wire_cap_pf":0.50,"slew_ps":50.0,"activity":{"kind":"aggregate","toggles_ghz":1.0,"static_prob":0.5}},
                {"name":"out0","wire_cap_pf":0.60,"slew_ps":50.0}
              ],
              "instances":[
                {"name":"core/u0","cell":"BUF_BANK","pdn_node":"m4_0","pins":[
                  {"pin":"A","net":"in0","role":"receiver"},
                  {"pin":"Z","net":"n0","role":"driver"}
                ]},
                {"name":"core/u1","cell":"BUF_BANK","pdn_node":"m4_1","pins":[
                  {"pin":"A","net":"n0","role":"receiver"},
                  {"pin":"Z","net":"out0","role":"driver"}
                ]}
              ]
            }"#,
        );
        let pdn_raw = format!(
            r#"{{
              "nodes":[
                {{"name":"m5_0","layer":"M5","x":0.0,"y":0.0}},
                {{"name":"m5_1","layer":"M5","x":100.0,"y":0.0}},
                {{"name":"m4_0","layer":"M4","x":0.0,"y":0.0}},
                {{"name":"m4_1","layer":"M4","x":100.0,"y":0.0}}
              ],
              "branches":[
                {{"a":"m5_0","b":"m5_1","resistance_ohm":0.50,"kind":"segment","layer":"M5"}},
                {{"a":"m5_0","b":"m4_0","resistance_ohm":0.25,"kind":"via","layer":"VIA45"}}
                {via_entry}
              ],
              "pads":[
                {{"node":"m5_0","kind":"ideal","label":"VDD_NW"}}
              ]
            }}"#
        );
        w.field_raw_json("pdn", &pdn_raw);
        w.end_obj();
        w.finish()
    }

    #[test]
    fn solves_gate_power_taps_and_pdn_ir_drop_with_conservation() {
        let req = sample_request(true, 1.0, 0.90);
        let out = run_workbench_json(&req).expect("solve succeeds");
        let parsed = parse_json(&out).expect("output is valid RFC 8259 JSON");

        assert_eq!(parsed.req_str("root", "status").unwrap(), "CLEAN");
        let pdn = parsed.req_field("root", "pdn").unwrap();
        assert_eq!(pdn.opt_bool("pdn", "solved").unwrap(), Some(true));
        let drop_mv = pdn.req_f64("pdn", "worst_drop_mv").unwrap();
        assert!(
            drop_mv > 0.25 && drop_mv < 10.0,
            "unexpected drop {drop_mv}"
        );

        let bal = pdn.req_field("pdn", "balance").unwrap();
        assert_eq!(
            bal.opt_bool("bal", "conserves_current").unwrap(),
            Some(true)
        );
        assert_eq!(bal.opt_bool("bal", "balances_power").unwrap(), Some(true));

        // Pushing toggle_scale high increases current and crosses IR-drop hotspot threshold.
        let hot_req = sample_request(true, 120.0, 1.10);
        let hot_out = run_workbench_json(&hot_req).expect("hot solve succeeds");
        let hot_parsed = parse_json(&hot_out).expect("valid JSON");
        assert_eq!(hot_parsed.req_str("root", "status").unwrap(), "HOTSPOT");
    }

    #[test]
    fn surfaces_unpowered_island_diagnostic_with_gate_power_intact() {
        let req = sample_request(false, 1.0, 0.90);
        let out = run_workbench_json(&req).expect("unpowered island returns structured diagnostic");
        let parsed = parse_json(&out).expect("valid JSON");

        assert_eq!(
            parsed.req_str("root", "status").unwrap(),
            "UNPOWERED_ISLAND"
        );
        let pdn = parsed.req_field("root", "pdn").unwrap();
        assert_eq!(pdn.opt_bool("pdn", "solved").unwrap(), Some(false));

        let diag = pdn.req_field("pdn", "island_diagnostic").unwrap();
        assert_eq!(diag.opt_usize("diag", "total_islands").unwrap(), Some(1));
        assert_eq!(
            diag.opt_usize("diag", "total_unpowered_nodes").unwrap(),
            Some(1)
        );
        assert!(diag.req_f64("diag", "unserved_tap_ma").unwrap() > 0.0);
        let msg = diag.req_str("diag", "message").unwrap();
        assert!(msg.contains("m4_1"), "{msg}");
    }

    #[test]
    fn deeply_nested_input_returns_a_json_error_instead_of_aborting() {
        let err =
            run_workbench_json(&"[".repeat(200_000)).expect_err("deeply nested input is rejected");
        assert!(err.starts_with("[json] "), "{err}");
    }

    fn chain_request(stages: usize, top_k: usize) -> String {
        let mut nets = vec![r#"{"name":"in0","wire_cap_pf":0.05,"slew_ps":40.0,"activity":{"kind":"aggregate","toggles_ghz":1.0,"static_prob":0.5}}"#.to_owned()];
        let mut instances = Vec::new();
        for i in 0..stages {
            nets.push(format!(
                r#"{{"name":"out_{i}","wire_cap_ff":{},"slew_ps":50.0}}"#,
                100 + 100 * i
            ));
            instances.push(format!(
                r#"{{"name":"u_{i}","cell":"BUF_BANK","pdn_node":"m4_{}","pins":[{{"pin":"A","net":"in0","role":"receiver"}},{{"pin":"Z","net":"out_{i}","role":"driver"}}]}}"#,
                i % 2
            ));
        }
        let netlist = format!(
            r#"{{"nets":[{}],"instances":[{}]}}"#,
            nets.join(","),
            instances.join(",")
        );

        let mut w = JsonWriter::new();
        w.begin_obj();
        w.field_str("design", "chain_demo");
        w.field_str("liberty", SAMPLE_LIB);
        w.field_f64("supply_v", 0.90);
        w.field_f64("clock_hz", 1.0e9);
        w.field_f64("toggle_scale", 1.0);
        w.field_str("boundary", "clamp");
        w.field_usize("top_k", top_k);
        w.field_f64("ir_drop_warn_mv", 10.0);
        w.field_f64("ir_drop_limit_mv", 25.0);
        w.field_raw_json("netlist", &netlist);
        w.field_raw_json(
            "pdn",
            r#"{"nodes":[
                  {"name":"m5_0","layer":"M5","x":0.0,"y":0.0},
                  {"name":"m4_0","layer":"M4","x":0.0,"y":0.0},
                  {"name":"m4_1","layer":"M4","x":100.0,"y":0.0}
                ],
                "branches":[
                  {"a":"m5_0","b":"m4_0","resistance_ohm":0.25,"kind":"via","layer":"VIA45"},
                  {"a":"m4_0","b":"m4_1","resistance_ohm":0.50,"kind":"segment","layer":"M4"}
                ],
                "pads":[{"node":"m5_0","kind":"ideal","label":"VDD"}]}"#,
        );
        w.end_obj();
        w.finish()
    }

    /// Runs a request and returns the raw response alongside its parsed value.
    fn run_response(request: &str) -> (String, Value) {
        let out = run_workbench_json(request).expect("request succeeds");
        let parsed = parse_json(&out).expect("output is valid RFC 8259 JSON");
        (out, parsed)
    }

    fn parse_response(request: &str) -> Value {
        run_response(request).1
    }

    fn pdn_field<'a>(root: &'a Value, key: &str) -> &'a Value {
        root.req_field("root", "pdn")
            .unwrap()
            .req_field("pdn", key)
            .unwrap()
    }

    /// Keys, in emission order, of the object whose opening brace ends the
    /// first occurrence of `needle` in the raw response.
    fn raw_object_keys(raw: &str, needle: &str) -> Vec<String> {
        let open = raw
            .find(needle)
            .unwrap_or_else(|| panic!("missing {needle}"))
            + needle.len()
            - 1;
        let (mut depth, mut in_str, mut escaped, mut start) = (0usize, false, false, 0);
        let mut keys = Vec::new();
        for (i, b) in raw.bytes().enumerate().skip(open) {
            if in_str {
                if escaped {
                    escaped = false;
                } else if b == b'\\' {
                    escaped = true;
                } else if b == b'"' {
                    in_str = false;
                    if depth == 1 && raw.as_bytes().get(i + 1) == Some(&b':') {
                        keys.push(raw[start..i].to_owned());
                    }
                }
            } else {
                match b {
                    b'"' => {
                        in_str = true;
                        start = i + 1;
                    }
                    b'{' | b'[' => depth += 1,
                    b'}' | b']' => {
                        depth -= 1;
                        if depth == 0 {
                            break;
                        }
                    }
                    _ => {}
                }
            }
        }
        keys
    }

    #[test]
    fn pdn_object_keeps_one_schema_for_solved_and_unpowered_outcomes() {
        let (solved_raw, solved) = run_response(&sample_request(true, 1.0, 0.90));
        let (unpowered_raw, unpowered) = run_response(&sample_request(false, 1.0, 0.90));
        let solved_pdn = solved.req_field("root", "pdn").unwrap();
        let unpowered_pdn = unpowered.req_field("root", "pdn").unwrap();

        // `serde_json::Value` sorts object keys, so emission order is compared
        // on the raw responses rather than on the parsed values.
        for needle in [
            "\"pdn\":{",
            "\"nodes\":[{",
            "\"branches\":[{",
            "\"pads\":[{",
        ] {
            let solved_keys = raw_object_keys(&solved_raw, needle);
            assert!(!solved_keys.is_empty(), "{needle}: no keys scanned");
            assert_eq!(
                solved_keys,
                raw_object_keys(&unpowered_raw, needle),
                "{needle}"
            );
        }

        for key in [
            "min_voltage_v",
            "worst_drop_mv",
            "worst_drop_pct",
            "worst_node",
            "hottest_branch_index",
            "solver",
            "balance",
        ] {
            assert!(!pdn_field(&solved, key).is_null(), "solved {key}");
            assert!(pdn_field(&unpowered, key).is_null(), "unpowered {key}");
        }
        assert!(pdn_field(&solved, "island_diagnostic").is_null());
        assert!(!pdn_field(&unpowered, "island_diagnostic").is_null());

        for (list, key) in [
            ("nodes", "volts"),
            ("branches", "current_ma"),
            ("pads", "current_ma"),
        ] {
            let solved_item = &solved_pdn.req_array("pdn", list).unwrap()[0];
            let unpowered_item = &unpowered_pdn.req_array("pdn", list).unwrap()[0];
            assert!(
                !solved_item.req_field(list, key).unwrap().is_null(),
                "solved {list}[0].{key}"
            );
            assert!(
                unpowered_item.req_field(list, key).unwrap().is_null(),
                "unpowered {list}[0].{key}"
            );
        }
    }

    #[test]
    fn power_section_lists_the_ranked_top_and_rolls_up_every_instance() {
        let parsed = parse_response(&chain_request(6, 2));
        let power = parsed.req_field("root", "power").unwrap();
        let summary = power.req_field("power", "report_summary").unwrap();

        let names = |value: &Value, ctx: &str, list: &str, item: &str| -> Vec<String> {
            value
                .req_array(ctx, list)
                .unwrap()
                .iter()
                .map(|entry| entry.req_str(ctx, item).unwrap().to_owned())
                .collect()
        };
        let listed = names(power, "power", "instances", "instance");
        assert_eq!(listed, names(summary, "summary", "top", "instance"));
        assert_eq!(listed.len(), 2);
        let ranks: Vec<usize> = power
            .req_array("power", "instances")
            .unwrap()
            .iter()
            .map(|entry| entry.opt_usize("instances[]", "rank").unwrap().unwrap())
            .collect();
        assert_eq!(ranks, [1, 2]);
        assert_eq!(
            power.opt_bool("power", "instances_truncated").unwrap(),
            summary.opt_bool("summary", "truncated").unwrap()
        );
        assert_eq!(
            power.opt_bool("power", "instances_truncated").unwrap(),
            Some(true)
        );

        let by_cell = power.req_array("power", "by_cell").unwrap();
        assert_eq!(by_cell.len(), 1);
        assert_eq!(by_cell[0].req_str("by_cell", "cell").unwrap(), "BUF_BANK");
        let rolled_up = by_cell[0].opt_usize("by_cell", "instance_count").unwrap();
        assert_eq!(
            rolled_up,
            summary.opt_usize("summary", "total_count").unwrap()
        );
        assert_eq!(rolled_up, Some(6));
        let total_mw = by_cell[0].req_f64("by_cell", "total_mw").unwrap();
        let design_mw = summary
            .req_field("summary", "design")
            .unwrap()
            .req_f64("design", "total_w")
            .unwrap()
            * 1e3;
        assert!(
            (total_mw - design_mw).abs() <= 1e-9 * design_mw,
            "{total_mw} vs {design_mw}"
        );
    }
}
