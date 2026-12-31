//! The scratch directory and `ngspice` launcher shared by the DC and
//! transient differential tests.

use std::ffi::OsStr;
use std::fs;
use std::io::ErrorKind;
use std::path::{Path, PathBuf};
use std::process::{Command, Output};

/// A deck directory that removes itself when the test is done with it.
pub struct Scratch {
    pub dir: PathBuf,
}

impl Drop for Scratch {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.dir);
    }
}

/// Runs `ngspice -b` on the `deck.cir` of `dir` and returns what the process
/// left, whatever its exit status, or `None` when no `ngspice` is installed.
///
/// `ngspice` is looked for in each entry of `search_path`, `PATH` itself when
/// `None`, resolved against `caller` as a shell would.
pub fn run_ngspice(
    case: &str,
    dir: &Path,
    caller: &Path,
    search_path: Option<&OsStr>,
) -> Option<Output> {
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
            .current_dir(dir)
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
    if output.is_none() {
        if let Some(error) = denied {
            panic!("{case}: cannot run ngspice: {error}");
        }
    }
    output
}
