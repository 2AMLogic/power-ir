use std::collections::BTreeMap;
use std::fs::{self, File};
use std::io::Read;
use std::path::{Path, PathBuf};
use std::process::Command;

const MIT_GRANT: &str =
    "Permission is hereby granted, free of charge, to any person obtaining a copy";
const COPYLEFT_FAMILIES: &[&str] = &["GPL", "LGPL", "AGPL"];
const COPYLEFT_BOILERPLATE: &[&str] = &["general public license", "gnu public license"];
const HEADER_LINES: usize = 30;
const HEADER_BYTES: u64 = 64 * 1024;
const MAX_REPORTED: usize = 40;

/// Tracked paths the licence-header scan skips; every other tracked file is
/// scanned, so a path added later is covered without editing this list.
const EXEMPT_PATHS: &[&str] = &[
    // Spec route (CONTRIBUTING.md): behavioural specs name their copyleft
    // source and its licence on purpose.
    "docs/specs/",
    // Policy docs that name copyleft tools on purpose.
    "CLAUDE.md",
    "CONTRIBUTING.md",
    // Installed Loom and Repo Skills tooling, refreshed wholesale by resyncs.
    ".loom/",
    ".claude/",
    ".agents/",
    // This gate's own source: its fixtures carry the headers it searches for.
    "power-ir/tests/licence_gate.rs",
];

fn workspace_root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .expect("package directory inside the workspace")
        .to_path_buf()
}

fn tracked_paths(root: &Path) -> Vec<String> {
    let output = Command::new("git")
        .current_dir(root)
        .args(["ls-files", "-z", "--cached"])
        .output()
        .expect("`git ls-files` runs: the licence gate scans tracked files");
    assert!(
        output.status.success(),
        "`git ls-files` failed: {}",
        String::from_utf8_lossy(&output.stderr).trim()
    );
    let paths: Vec<String> = output
        .stdout
        .split(|byte| *byte == 0)
        .filter(|entry| !entry.is_empty())
        .map(|entry| String::from_utf8_lossy(entry).into_owned())
        .collect();
    assert!(!paths.is_empty(), "`git ls-files` listed no files");
    paths
}

fn read_header(root: &Path, path: &str) -> std::io::Result<String> {
    let mut bytes = Vec::new();
    File::open(root.join(path))?
        .take(HEADER_BYTES)
        .read_to_end(&mut bytes)?;
    Ok(String::from_utf8_lossy(&bytes).into_owned())
}

fn is_exempt(path: &str) -> bool {
    EXEMPT_PATHS
        .iter()
        .any(|exempt| path == *exempt || (exempt.ends_with('/') && path.starts_with(*exempt)))
}

fn non_mit_header(head: &str) -> Option<(usize, String)> {
    head.split('\n')
        .take(HEADER_LINES)
        .enumerate()
        .find_map(|(index, line)| {
            let reason = spdx_licences(line)
                .and_then(|licences| licence_problem(&licences))
                .or_else(|| {
                    is_copyleft_boilerplate(line)
                        .then(|| "GNU Public License boilerplate".to_owned())
                })?;
            Some((index + 1, reason))
        })
}

fn spdx_licences(line: &str) -> Option<Vec<String>> {
    let key = "spdx-license-identifier";
    let start = line.to_ascii_lowercase().find(key)? + key.len();
    let expression = line[start..]
        .trim_start()
        .trim_start_matches(':')
        .trim_start();
    let end = ["*/", "-->", "#", "//"]
        .iter()
        .filter_map(|marker| expression.find(marker))
        .min()
        .unwrap_or(expression.len());
    Some(
        expression[..end]
            .split_whitespace()
            .filter(|token| !is_spdx_operator(token))
            .map(|token| {
                token
                    .trim_matches(|c: char| matches!(c, '(' | ')' | ',' | ';' | '.'))
                    .to_owned()
            })
            .filter(|token| !token.is_empty())
            .collect(),
    )
}

fn is_spdx_operator(token: &str) -> bool {
    ["AND", "OR", "WITH"]
        .iter()
        .any(|operator| token.eq_ignore_ascii_case(operator))
}

fn licence_problem(licences: &[String]) -> Option<String> {
    let copyleft: Vec<&str> = licences
        .iter()
        .filter(|licence| is_copyleft(licence))
        .map(String::as_str)
        .collect();
    if !copyleft.is_empty() {
        return Some(format!(
            "SPDX licence identifier names copyleft {}",
            copyleft.join(", ")
        ));
    }
    if licences.is_empty() {
        return Some("SPDX licence identifier is empty".to_owned());
    }
    (licences.iter().map(String::as_str).ne(["MIT"])).then(|| {
        format!(
            "SPDX licence identifier `{}` is not MIT",
            licences.join(" ")
        )
    })
}

fn is_copyleft(licence: &str) -> bool {
    let family = licence
        .split('-')
        .next()
        .unwrap_or_default()
        .to_ascii_uppercase();
    COPYLEFT_FAMILIES.contains(&family.as_str())
}

fn is_copyleft_boilerplate(line: &str) -> bool {
    let lower = line.to_ascii_lowercase();
    COPYLEFT_BOILERPLATE
        .iter()
        .any(|phrase| lower.contains(phrase))
}

fn scan(files: &[(&str, &str)]) -> Vec<String> {
    files
        .iter()
        .filter(|(path, _)| !is_exempt(path))
        .filter_map(|(path, head)| {
            non_mit_header(head).map(|(line, reason)| format!("{path}:{line}: {reason}"))
        })
        .collect()
}

fn report(violations: &[String]) -> String {
    let mut text = violations
        .iter()
        .take(MAX_REPORTED)
        .cloned()
        .collect::<Vec<_>>()
        .join("\n");
    if violations.len() > MAX_REPORTED {
        text.push_str(&format!(
            "\n... and {} more",
            violations.len() - MAX_REPORTED
        ));
    }
    text
}

fn is_mit_licence(text: &str) -> bool {
    text.trim_start()
        .lines()
        .next()
        .is_some_and(|title| title.trim() == "MIT License")
        && text.contains(MIT_GRANT)
        && !text.lines().any(is_copyleft_boilerplate)
}

fn strip_comment(line: &str) -> &str {
    let mut quote = None;
    for (index, ch) in line.char_indices() {
        match (quote, ch) {
            (Some(open), _) if ch == open => quote = None,
            (Some(_), _) => {}
            (None, '"' | '\'') => quote = Some(ch),
            (None, '#') => return &line[..index],
            (None, _) => {}
        }
    }
    line
}

fn tables(text: &str) -> BTreeMap<String, Vec<String>> {
    let mut tables: BTreeMap<String, Vec<String>> = BTreeMap::new();
    let mut current = String::new();
    for raw in text.lines() {
        let line = strip_comment(raw).trim();
        if line.is_empty() {
            continue;
        }
        if let Some(header) = line.strip_prefix('[').and_then(|l| l.strip_suffix(']')) {
            current = header.trim().to_owned();
        } else {
            tables
                .entry(current.clone())
                .or_default()
                .push(line.to_owned());
        }
    }
    tables
}

fn string_field(tables: &BTreeMap<String, Vec<String>>, table: &str, key: &str) -> Option<String> {
    tables.get(table)?.iter().find_map(|line| {
        let (name, value) = line.split_once('=')?;
        (name.trim() == key).then(|| {
            value
                .trim()
                .trim_matches(|quote| quote == '"' || quote == '\'')
                .to_owned()
        })
    })
}

fn inherits_workspace(tables: &BTreeMap<String, Vec<String>>, table: &str, key: &str) -> bool {
    tables.get(table).is_some_and(|lines| {
        lines.iter().any(|line| {
            let Some((name, value)) = line.split_once('=') else {
                return false;
            };
            let dotted = name.trim() == format!("{key}.workspace") && value.trim() == "true";
            let inline = name.trim() == key && value.replace(' ', "") == "{workspace=true}";
            dotted || inline
        })
    })
}

fn manifest_licence_problem(
    manifest: &str,
    root_tables: &BTreeMap<String, Vec<String>>,
) -> Option<String> {
    let manifest = tables(manifest);
    manifest.get("package")?;
    if inherits_workspace(&manifest, "package", "license") {
        return (string_field(root_tables, "workspace.package", "license").as_deref()
            != Some("MIT"))
        .then(|| {
            "inherits `license` from [workspace.package], which does not declare MIT".to_owned()
        });
    }
    match string_field(&manifest, "package", "license").as_deref() {
        Some("MIT") => None,
        Some(other) => Some(format!("declares `license = \"{other}\"`, expected MIT")),
        None => Some("declares no `license`".to_owned()),
    }
}

#[test]
fn licence_files_are_mit() {
    let root = workspace_root();
    let licences: Vec<String> = tracked_paths(&root)
        .into_iter()
        .filter(|path| {
            Path::new(path)
                .file_name()
                .is_some_and(|name| name == "LICENSE")
        })
        .collect();
    assert!(
        licences.iter().any(|path| path == "LICENSE"),
        "no tracked root LICENSE file"
    );
    for path in licences {
        let text =
            fs::read_to_string(root.join(&path)).unwrap_or_else(|err| panic!("{path}: {err}"));
        assert!(is_mit_licence(&text), "{path} is not the MIT licence");
    }
}

#[test]
fn manifests_declare_mit() {
    let root = workspace_root();
    let root_tables =
        tables(&fs::read_to_string(root.join("Cargo.toml")).expect("root Cargo.toml"));
    assert!(
        root_tables.contains_key("workspace"),
        "root Cargo.toml is not a workspace manifest"
    );
    assert_eq!(
        string_field(&root_tables, "workspace.package", "license").as_deref(),
        Some("MIT"),
        "[workspace.package] must declare `license = \"MIT\"`"
    );
    let problems: Vec<String> = tracked_paths(&root)
        .into_iter()
        .filter(|path| {
            Path::new(path)
                .file_name()
                .is_some_and(|name| name == "Cargo.toml")
        })
        .filter_map(|path| {
            let manifest =
                fs::read_to_string(root.join(&path)).unwrap_or_else(|err| panic!("{path}: {err}"));
            manifest_licence_problem(&manifest, &root_tables)
                .map(|problem| format!("{path} {problem}"))
        })
        .collect();
    assert!(problems.is_empty(), "{}", report(&problems));
}

#[test]
fn tracked_files_carry_no_copyleft_headers() {
    let root = workspace_root();
    let files: Vec<(String, String)> = tracked_paths(&root)
        .into_iter()
        .map(|path| {
            let head = read_header(&root, &path).unwrap_or_else(|err| panic!("{path}: {err}"));
            (path, head)
        })
        .collect();
    let scanned: Vec<(&str, &str)> = files
        .iter()
        .map(|(path, head)| (path.as_str(), head.as_str()))
        .collect();
    let violations = scan(&scanned);
    assert!(
        violations.is_empty(),
        "licence headers outside the MIT licence:\n{}",
        report(&violations)
    );
}

#[test]
fn copyleft_spdx_identifiers_are_flagged() {
    for line in [
        "// SPDX-License-Identifier: GPL-3.0",
        "/* SPDX-License-Identifier: LGPL-2.1-or-later */",
        "# SPDX-License-Identifier: AGPL-3.0-only",
        "<!-- SPDX-License-Identifier: MIT OR GPL-3.0 -->",
        " * SPDX-License-Identifier: (GPL-2.0 WITH Classpath-exception-2.0 OR MIT)",
    ] {
        assert!(matches!(non_mit_header(line), Some((1, _))), "{line}");
    }
}

#[test]
fn other_spdx_licences_are_flagged_as_third_party() {
    for line in [
        "// SPDX-License-Identifier: Apache-2.0",
        "/* SPDX-License-Identifier: BSD-3-Clause WITH LLVM-exception */",
        "// SPDX-License-Identifier: MIT OR Apache-2.0",
    ] {
        let (_, reason) = non_mit_header(line).unwrap_or_else(|| panic!("{line}"));
        assert!(reason.contains("is not MIT"), "{line}: {reason}");
    }
}

#[test]
fn copyleft_boilerplate_is_flagged() {
    for line in [
        " * it under the terms of the GNU General Public License as published by",
        "GNU Lesser General Public License",
        "GNU Affero General Public License",
        "GNU GENERAL PUBLIC LICENSE",
        "GNU Public License",
    ] {
        assert!(matches!(non_mit_header(line), Some((1, _))), "{line}");
    }
}

#[test]
fn mit_headers_and_bare_mentions_pass() {
    for line in [
        "// SPDX-License-Identifier: MIT",
        "/* SPDX-License-Identifier: MIT */",
        "<!-- SPDX-License-Identifier: MIT -->",
        "# SPDX-License-Identifier: MIT # see LICENSE",
        "Copyleft tool sources (OpenSTA (GPL-3.0) or any GPL/LGPL/AGPL tool)",
        "Licence:   GPL-3.0",
        "OpenSTA is GPL-3.0: run it as an external black-box binary.",
    ] {
        assert_eq!(non_mit_header(line), None, "{line}");
    }
}

#[test]
fn only_leading_lines_are_scanned() {
    let filler: Vec<String> = (0..HEADER_LINES).map(|_| "// filler".to_owned()).collect();
    let planted = "// SPDX-License-Identifier: GPL-3.0";
    let within: Vec<String> = filler[..HEADER_LINES - 1]
        .iter()
        .cloned()
        .chain([planted.to_owned()])
        .collect();
    assert!(matches!(
        non_mit_header(&within.join("\n")),
        Some((HEADER_LINES, _))
    ));
    let beyond: Vec<String> = filler.iter().cloned().chain([planted.to_owned()]).collect();
    assert_eq!(non_mit_header(&beyond.join("\n")), None);
}

#[test]
fn scan_reports_a_planted_header_outside_specs_only() {
    let planted = "// SPDX-License-Identifier: GPL-3.0\n//! module\n";
    let scanned = [
        ("power-ir/src/lib.rs", planted),
        ("docs/specs/opensta.md", planted),
        ("CLAUDE.md", "GNU General Public License\n"),
        (".loom/scripts/lib.sh", planted),
        ("Cargo.toml", "[workspace]\n"),
        (
            "README.md",
            "OpenSTA (GPL-3.0) is run as an external black box.\n",
        ),
    ];
    assert_eq!(
        scan(&scanned),
        ["power-ir/src/lib.rs:1: SPDX licence identifier names copyleft GPL-3.0"]
    );
}

#[test]
fn exempt_paths_are_exact_files_or_whole_directories() {
    for path in [
        "docs/specs/README.md",
        "docs/specs/opensta/report-power.md",
        ".loom/scripts/tests/test-loom-daemon-watchdog.sh",
        "CLAUDE.md",
        "power-ir/tests/licence_gate.rs",
    ] {
        assert!(is_exempt(path), "{path}");
    }
    for path in [
        "docs/README.md",
        "docs/specs.md",
        "power-ir/src/lib.rs",
        "power-ir/tests/other.rs",
        "Cargo.toml",
        "CLAUDE.md.bak",
        "crates/new-crate/src/lib.rs",
    ] {
        assert!(!is_exempt(path), "{path}");
    }
}

#[test]
fn mit_licence_text_is_recognised() {
    assert!(is_mit_licence(include_str!("../LICENSE")));
    assert!(!is_mit_licence(""));
    assert!(!is_mit_licence(
        "GNU GENERAL PUBLIC LICENSE\nVersion 3, 29 June 2007\n"
    ));
    assert!(!is_mit_licence(&format!(
        "GNU GENERAL PUBLIC LICENSE\n\n{}",
        include_str!("../LICENSE")
    )));
}

fn root_tables() -> BTreeMap<String, Vec<String>> {
    tables(
        "[workspace]\nmembers = [\"power-ir\"]\n\n[workspace.package]\nlicense = \"MIT\" # inherited by crates\n",
    )
}

#[test]
fn manifests_accept_explicit_or_inherited_mit() {
    for manifest in [
        "[package]\nname = \"a\"\nlicense = \"MIT\"\n",
        "[package]\nname = \"a\"\nlicense = 'MIT'\n",
        "[package]\nname = \"a\"\nlicense.workspace = true\n",
        "[package]\nname = \"a\"\nlicense = { workspace = true }\n",
        "[workspace]\nmembers = [\"a\"]\n",
    ] {
        assert_eq!(
            manifest_licence_problem(manifest, &root_tables()),
            None,
            "{manifest}"
        );
    }
}

#[test]
fn manifests_reject_other_or_missing_licences() {
    let inherited_from_bsd = tables("[workspace.package]\nlicense = \"BSD-3-Clause\"\n");
    for (manifest, root) in [
        ("[package]\nlicense = \"Apache-2.0\"\n", root_tables()),
        (
            "[package]\nlicense = \"MIT OR Apache-2.0\"\n",
            root_tables(),
        ),
        ("[package]\nname = \"a\"\n", root_tables()),
        ("[package]\nlicense.workspace = true\n", inherited_from_bsd),
    ] {
        assert!(
            manifest_licence_problem(manifest, &root).is_some(),
            "{manifest}"
        );
    }
}
