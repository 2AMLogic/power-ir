//! `power-ir check [FILE]` reads one JSON network and writes a signoff report.

use std::env;
use std::error::Error;
use std::fs::File;
use std::io::{self, BufReader, Read, Write};
use std::process::ExitCode;

use power_ir::em::{BranchSpec, Check, Geometry, Report, Status};
use power_ir::pdn::{Model, SolveOptions};
use serde::Deserialize;

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Input {
    nodes: Vec<String>,
    branches: Vec<Branch>,
    pads: Vec<Pad>,
    taps: Vec<Tap>,
    check: Check,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Branch {
    from: usize,
    to: usize,
    resistance_ohm: f64,
    em: BranchSpec,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Pad {
    node: usize,
    volts: f64,
    resistance_ohm: Option<f64>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Tap {
    node: usize,
    current_a: f64,
}

impl Input {
    fn solve(self) -> Result<Report, Box<dyn Error>> {
        let mut model = Model::new();
        let nodes: Vec<_> = self
            .nodes
            .into_iter()
            .map(|name| model.add_node(name))
            .collect();
        let node = |index: usize, kind: &str, i: usize| {
            nodes
                .get(index)
                .copied()
                .ok_or_else(|| format!("{kind} {i}: unknown node {index}"))
        };
        let mut specs = Vec::with_capacity(self.branches.len());
        for (i, branch) in self.branches.into_iter().enumerate() {
            let from = node(branch.from, "branch", i)?;
            let to = node(branch.to, "branch", i)?;
            match branch.em.geometry {
                Geometry::Width(_) => model.add_segment(from, to, branch.resistance_ohm),
                Geometry::Cuts(_) => model.add_via(from, to, branch.resistance_ohm),
            };
            specs.push(branch.em);
        }
        for (i, pad) in self.pads.into_iter().enumerate() {
            let id = node(pad.node, "pad", i)?;
            match pad.resistance_ohm {
                Some(r) => model.add_thevenin_pad(id, pad.volts, r),
                None => model.add_ideal_pad(id, pad.volts),
            };
        }
        for (i, tap) in self.taps.into_iter().enumerate() {
            model.add_current_sink(node(tap.node, "tap", i)?, tap.current_a);
        }
        let dc = model.solve(&SolveOptions::default())?;
        Ok(self.check.analyze(&model, &dc, &specs)?)
    }
}

fn run() -> Result<ExitCode, Box<dyn Error>> {
    let mut args = env::args_os().skip(1);
    if args.next().as_deref() != Some("check".as_ref()) || args.len() > 1 {
        return Err("usage: power-ir check [FILE]".into());
    }
    let reader: Box<dyn Read> = match args.next() {
        Some(path) => Box::new(BufReader::new(File::open(path)?)),
        None => Box::new(io::stdin().lock()),
    };
    // Include the element path even for numbers outside the range of f64.
    let mut json = serde_json::Deserializer::from_reader(reader);
    let input: Input = serde_path_to_error::deserialize(&mut json)?;
    json.end()?;
    let report = input.solve()?;
    writeln!(io::stdout().lock(), "{}", report.to_json())?;
    Ok(match report.status {
        Status::Pass => ExitCode::SUCCESS,
        Status::Fail => ExitCode::FAILURE,
    })
}

fn main() -> ExitCode {
    run().unwrap_or_else(|error| {
        eprintln!("{}", serde_json::json!({"error": error.to_string()}));
        ExitCode::from(2)
    })
}
