//! Opt-in single-instance power survey of an unpacked Liberty file.
//! Run `POWER_IR_LIBERTY=/path/to/corner.lib cargo test --lib power_survey -- --nocapture`.

use super::{group_name, parse, read_library, string_attribute, Boundary, Group, Statement};
use crate::power::{analyze, Activity, Connection, Instance, Net, Netlist, PinRole};
use std::{collections::BTreeMap, env, fs};

fn groups<'a>(body: &'a [Statement], name: &'a str) -> impl Iterator<Item = &'a Group> {
    body.iter().filter_map(move |statement| match statement {
        Statement::Group(group) if group.name == name => Some(group),
        _ => None,
    })
}

// The public power model takes directions from the netlist. Read the original
// Liberty directions for this fixture, including inouts driving an isolated net.
fn single_instance(cell: &Group, supply_v: f64) -> Result<Netlist, String> {
    let mut pins = Vec::new();
    let mut nets = Vec::new();
    for pin in groups(&cell.body, "pin") {
        let name = group_name(pin).unwrap();
        let direction = pin
            .attribute("direction")
            .and_then(|attr| string_attribute(attr, "a pin direction").ok());
        let role = match direction {
            Some("output" | "inout") => PinRole::Driver,
            Some("input" | "internal") => PinRole::Receiver,
            other => {
                return Err(format!(
                    "cannot assign role for pin {name} with direction {other:?}"
                ))
            }
        };
        pins.push(Connection {
            pin: name.into(),
            net: name.into(),
            role,
        });
        nets.push(Net {
            name: name.into(),
            wire_capacitance_f: 1e-15,
            slew_s: 50e-12,
            activity: None,
        });
    }
    Ok(Netlist {
        instances: vec![Instance {
            name: "u".into(),
            cell: group_name(cell).unwrap().into(),
            pins,
        }],
        nets,
        default_activity: Activity::vectorless(1e8),
        supply_v,
    })
}

#[test]
fn analyze_each_cell() {
    let Some(path) = env::var_os("POWER_IR_LIBERTY") else {
        eprintln!("Skipping Liberty power survey: set POWER_IR_LIBERTY to a .lib file");
        return;
    };
    let source = fs::read_to_string(&path).unwrap_or_else(|err| panic!("{path:?}: {err}"));
    let statements = parse::parse(&source).unwrap();
    let root = groups(&statements, "library")
        .next()
        .expect("missing library");
    let library = read_library(root).unwrap();
    let mut analyzed = 0;
    let mut failures = BTreeMap::new();
    for cell in groups(&root.body, "cell") {
        let result =
            single_instance(cell, library.nom_voltage_v.unwrap_or(1.0)).and_then(|netlist| {
                analyze(&library, &netlist, Boundary::Clamp).map_err(|err| err.items[0].to_string())
            });
        match result {
            Ok(_) => analyzed += 1,
            Err(reason) => {
                let (count, _) = failures
                    .entry(reason)
                    .or_insert((0, group_name(cell).unwrap()));
                *count += 1;
            }
        }
    }
    let total = library.cells.len();
    let failed: usize = failures.values().map(|(count, _)| count).sum();
    assert!(total > 0, "library has no cells");
    assert_eq!(analyzed + failed, total);
    eprintln!(
        "{}: {analyzed}/{total} analyzed, {failed} failed",
        library.name
    );
    for (reason, (count, example)) in failures.iter().take(20) {
        eprintln!("  {count} with first diagnostic {reason} (e.g. {example})");
    }
    if failures.len() > 20 {
        eprintln!(
            "  {} additional failure reasons omitted",
            failures.len() - 20
        );
    }
}
