//! The deck writer, launcher and `.op` parser shared by the differential
//! tests against `ngspice`.

use std::ffi::OsStr;
use std::fs;
use std::io::ErrorKind;
use std::path::{Path, PathBuf};
use std::process::Command;

use power_ir::pdn::{Model, NodeId, Pad};

/// A deck directory that removes itself when the test is done with it.
pub struct Scratch {
    pub dir: PathBuf,
}

impl Drop for Scratch {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.dir);
    }
}

/// The SPICE deck of `model`: model node `i` becomes `n{i}`, and the ground
/// reference is the SPICE node `0` every source returns to.
fn deck(model: &Model) -> String {
    let node = |id: NodeId| format!("n{}", id.index());
    let mut lines = String::from(
        "* power-ir resistive PDN differential deck\n.control\nset numdgt=15\n.endc\n",
    );
    for (k, branch) in model.branches().iter().enumerate() {
        lines.push_str(&format!(
            "Rb{k} {} {} {}\n",
            node(branch.a),
            node(branch.b),
            branch.resistance
        ));
    }
    for (k, pad) in model.pads().iter().enumerate() {
        match *pad {
            Pad::Ideal { node: id, volts } => {
                lines.push_str(&format!("Vi{k} {} 0 {volts}\n", node(id)));
            }
            Pad::Thevenin {
                node: id,
                volts,
                resistance,
            } => {
                lines.push_str(&format!(
                    "Vt{k} t{k} 0 {volts}\nRt{k} {} t{k} {resistance}\n",
                    node(id)
                ));
            }
        }
    }
    for (k, tap) in model.current_taps().iter().enumerate() {
        lines.push_str(&format!("I{k} {} 0 {}\n", node(tap.node), tap.current));
    }
    lines.push_str(".op\n.end\n");
    lines
}

/// The rows of the `Node  Voltage` table a batch `.op` prints, as
/// `(model node index, volts)`.
fn operating_point(output: &str) -> Result<Vec<(usize, f64)>, &'static str> {
    let mut lines = output
        .lines()
        .skip_while(|line| !(line.contains("Node") && line.contains("Voltage")));
    lines.next().ok_or("has no node-voltage table")?;
    let mut rows = Vec::new();
    for line in lines {
        let line = line.trim();
        if line.is_empty() {
            break;
        }
        let mut fields = line.split_whitespace();
        let Some(index) = fields
            .next()
            .and_then(|name| name.strip_prefix('n'))
            .and_then(|digits| digits.parse().ok())
        else {
            continue;
        };
        let volts = fields
            .next()
            .ok_or("prints a node without a voltage")?
            .parse()
            .map_err(|_| "prints an unreadable voltage")?;
        rows.push((index, volts));
    }
    if rows.is_empty() {
        return Err("has no node voltages");
    }
    Ok(rows)
}

/// Runs one `ngspice -b` operating point of `model` and returns what it
/// printed, or `None` when no `ngspice` is installed.
pub fn ngspice_output(
    case: &str,
    model: &Model,
    caller: &Path,
    search_path: Option<&OsStr>,
) -> Option<String> {
    let dir = std::env::temp_dir().join(format!("power-ir-ngspice-{}-{case}", std::process::id()));
    fs::create_dir(&dir).expect("create the deck directory");
    let scratch = Scratch { dir };
    let path = scratch.dir.join("deck.cir");
    fs::write(&path, deck(model)).expect("write the deck");
    // Resolve relative (including empty) PATH entries against the caller,
    // before the simulator changes into the scratch directory. Each candidate
    // is run by its own path: an absolute directory holding a colon cannot be
    // joined back into a PATH list.
    let candidates: Vec<PathBuf> = match search_path {
        Some(search_path) => std::env::split_paths(search_path)
            .map(|entry| caller.join(entry).join("ngspice"))
            .collect(),
        None => vec![PathBuf::from("ngspice")],
    };
    // As in a PATH search, a candidate that may not be run is reported only
    // when no later one runs.
    let mut denied = None;
    let output = candidates.iter().find_map(|program| {
        match Command::new(program)
            .args(["-b", "-n"])
            .arg("deck.cir")
            .current_dir(&scratch.dir)
            .output()
        {
            Ok(output) => Some(output),
            Err(error) => match error.kind() {
                ErrorKind::NotFound | ErrorKind::NotADirectory => None,
                ErrorKind::PermissionDenied => {
                    denied = Some(error);
                    None
                }
                _ => panic!("{case}: cannot run ngspice: {error}"),
            },
        }
    });
    let Some(output) = output else {
        if let Some(error) = denied {
            panic!("{case}: cannot run ngspice: {error}");
        }
        return None;
    };
    let stdout = String::from_utf8_lossy(&output.stdout);
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(
        output.status.success(),
        "{case}: ngspice {}:\n{stdout}\n{stderr}",
        output.status
    );
    Some(stdout.into_owned())
}

/// The node voltages [`ngspice_output`] printed for `model`, by model node
/// index.
pub fn node_voltages(case: &str, model: &Model, stdout: &str) -> Vec<Option<f64>> {
    let rows = operating_point(stdout)
        .unwrap_or_else(|message| panic!("{case}: ngspice output {message}:\n{stdout}"));
    let mut volts = vec![None; model.node_count()];
    for (index, value) in rows {
        let slot = volts.get_mut(index).unwrap_or_else(|| {
            panic!("{case}: ngspice reports node n{index}, which the model does not have")
        });
        *slot = Some(value);
    }
    volts
}

/// Runs `ngspice` on `model` and returns its node voltages by model node
/// index, or `None` when no `ngspice` is installed.
#[allow(dead_code)]
pub fn ngspice_operating_point(
    case: &str,
    model: &Model,
    caller: &Path,
    search_path: Option<&OsStr>,
) -> Option<Vec<Option<f64>>> {
    let stdout = ngspice_output(case, model, caller, search_path)?;
    Some(node_voltages(case, model, &stdout))
}
