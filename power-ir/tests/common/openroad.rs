//! The `openroad` launcher shared by the differential tests against it.

use std::ffi::OsString;
use std::fs;
use std::io::ErrorKind;
use std::path::{Path, PathBuf};
use std::process::{Command, Output};

/// The program, as looked up on `PATH`.
pub const PROGRAM: &str = "openroad";

/// A directory under the system temporary directory that removes itself
/// when the test is done with it. A containerized `openroad` mounts that
/// directory, so a run keeps its files there.
pub struct Scratch {
    pub dir: PathBuf,
}

impl Scratch {
    pub fn new(tag: &str) -> Self {
        let dir =
            std::env::temp_dir().join(format!("power-ir-openroad-{tag}-{}", std::process::id()));
        fs::create_dir(&dir).expect("create the scratch directory");
        Self { dir }
    }
}

impl Drop for Scratch {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.dir);
    }
}

/// `openroad` as resolved on `PATH`.
pub struct Openroad<'a> {
    pub caller: &'a Path,
    pub search_path: Option<OsString>,
}

impl<'a> Openroad<'a> {
    pub fn new(caller: &'a Path) -> Self {
        Self {
            caller,
            search_path: std::env::var_os("PATH"),
        }
    }

    /// The candidates for the program, in `PATH` order. Relative (including
    /// empty) entries resolve against the caller, before a run changes into
    /// its scratch directory. Each candidate is run by its own path: an
    /// absolute directory holding a colon cannot be joined back into a
    /// `PATH` list.
    fn candidates(&self) -> Vec<PathBuf> {
        match &self.search_path {
            Some(search_path) => std::env::split_paths(search_path)
                .map(|entry| self.caller.join(entry).join(PROGRAM))
                .collect(),
            None => vec![PathBuf::from(PROGRAM)],
        }
    }

    /// Runs the program with `args` in `dir`, or `None` when no candidate
    /// could be started. As in a `PATH` search, a candidate that may not be
    /// run is reported only when no later one runs.
    pub fn run(&self, args: &[&str], dir: &Path) -> Option<Output> {
        let mut denied = None;
        let output = self.candidates().into_iter().find_map(|program| {
            match Command::new(program)
                .args(args)
                .current_dir(dir)
                // The containerized program mounts the directory this
                // variable names, which otherwise still names the caller.
                .env("PWD", dir)
                .output()
            {
                Ok(output) => Some(output),
                Err(error) => match error.kind() {
                    ErrorKind::NotFound | ErrorKind::NotADirectory => None,
                    ErrorKind::PermissionDenied => {
                        denied = Some(error);
                        None
                    }
                    _ => panic!("cannot run {PROGRAM}: {error}"),
                },
            }
        });
        match (output, denied) {
            (Some(output), _) => Some(output),
            (None, Some(error)) => panic!("cannot run {PROGRAM}: {error}"),
            (None, None) => None,
        }
    }
}
