use std::borrow::Cow;
use std::fs::{self, File};
use std::io::Read;
use std::path::{Path, PathBuf};
use std::process::Command;

// Independent reference: a change to either tracked LICENSE must be checked
// against the complete grant, notice condition and disclaimer.
const MIT_BODY: &str = r#"Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE."#;

const HEADER_LINES: usize = 30;
const HEADER_BYTES: u64 = 64 * 1024;
const MAX_REPORTED: usize = 40;
const SPDX_FIELD: &str = "spdx-license-identifier:";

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
];

fn workspace_root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .expect("package directory inside the workspace")
        .to_path_buf()
}

fn tracked_project_paths(root: &Path) -> Vec<String> {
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
        .filter(|path| !is_exempt(path))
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
    let lines: Vec<_> = header_lines(head).collect();
    let mut starts_statement = true;
    for (index, &(content, continued)) in lines.iter().enumerate() {
        let at_start = starts_statement || !continued;
        let mut lower = content.to_ascii_lowercase();
        let metadata = is_header_metadata(&lower) || (at_start && is_filename_banner(content));
        starts_statement = metadata || ends_sentence(content);
        if content.is_empty() {
            continue;
        }
        if lower.starts_with(SPDX_FIELD) {
            if let Some(reason) = spdx_problem(&content[SPDX_FIELD.len()..]) {
                return Some((index + 1, reason));
            }
            continue;
        }

        // A wrapped sentence retains its subject. An implicit grant or copy
        // attribution cannot start midway through a citation. Explicit
        // declarations about this file can also follow a header title.
        if metadata || (!at_start && lower.split_whitespace().next() != Some("this")) {
            continue;
        }

        let mut notice = Cow::Borrowed(content);
        let mut last_line = content;
        let mut remaining = lines[index + 1..].iter();
        loop {
            if is_copyleft_boilerplate(&lower) {
                return Some((index + 1, "GNU Public License boilerplate".to_owned()));
            }
            if is_source_copy_notice(&lower) {
                return Some((
                    index + 1,
                    format!("third-party source attribution: {notice}"),
                ));
            }
            if ends_sentence(last_line) {
                break;
            }
            let Some(&(next, true)) = remaining.next() else {
                break;
            };
            let next_lower = next.to_ascii_lowercase();
            if next.is_empty() || is_header_metadata(&next_lower) {
                break;
            }
            let text = notice.to_mut();
            text.push(' ');
            text.push_str(next);
            lower.push(' ');
            lower.push_str(&next_lower);
            last_line = next;
        }
        // These verbs also introduce citations, so what follows them decides.
        // Judge the whole statement: a wrapped "(1976)" changes the answer.
        if is_derived_code_notice(&notice, &lower) {
            return Some((
                index + 1,
                format!("third-party source attribution: {notice}"),
            ));
        }
    }
    None
}

// Sentence endings and standalone metadata delimit notices within a comment.
fn ends_sentence(line: &str) -> bool {
    line.is_empty() || line.ends_with(['.', '!', '?'])
}

fn is_header_metadata(lower: &str) -> bool {
    lower.starts_with("copyright ")
        || lower.starts_with('©')
        || ["copyright:", "file:", "filename:", "author:", "authors:"]
            .iter()
            .any(|field| lower.starts_with(field))
        || lower.split_once(':').is_some_and(|(field, _)| {
            field.starts_with("spdx-") && !field.contains(char::is_whitespace)
        })
}

// A filename can form a header by itself. Only treat it as metadata at
// the start of a statement, so a filename within a wrapped citation
// does not lose the surrounding prose.
fn is_filename_banner(line: &str) -> bool {
    !line.contains(char::is_whitespace)
        && Path::new(line)
            .extension()
            .and_then(|extension| extension.to_str())
            .is_some_and(|extension| {
                extension.starts_with(|c: char| c.is_ascii_alphabetic())
                    && extension.chars().all(|c| c.is_ascii_alphanumeric())
            })
}

// Return each line's text and whether it belongs to the preceding text or comment.
fn header_lines(head: &str) -> impl Iterator<Item = (&str, bool)> {
    let mut block_end = None;
    let mut previous_marker = None;
    head.lines().take(HEADER_LINES).map(move |line| {
        let line = line.trim_start_matches('\u{feff}').trim();
        let continued_block = block_end.is_some();
        let (content, end) = if let Some(end) = block_end {
            (line, end)
        } else if let Some(content) = line.strip_prefix("<!--") {
            (content, "-->")
        } else if let Some(content) = line.strip_prefix("/*") {
            (content, "*/")
        } else {
            let marker = ["///", "//!", "//", "*", "#", "--", ";"]
                .into_iter()
                .find(|marker| line.starts_with(marker))
                .unwrap_or("");
            let continues = previous_marker == Some(marker);
            previous_marker = Some(marker);
            return (line[marker.len()..].trim(), continues);
        };

        previous_marker = None;
        let content = if let Some((content, _)) = content.split_once(end) {
            block_end = None;
            content
        } else {
            block_end = Some(end);
            content
        };
        let content = match (end, continued_block) {
            ("*/", true) => content.strip_prefix('*').unwrap_or(content),
            ("*/", false) => content.strip_prefix(['*', '!']).unwrap_or(content),
            _ => content,
        };
        (content.trim(), continued_block)
    })
}

fn spdx_problem(expression: &str) -> Option<String> {
    // Permit an explanatory comment after the identifier.
    let end = ["#", "//"]
        .iter()
        .filter_map(|marker| expression.find(marker))
        .min()
        .unwrap_or(expression.len());
    let expression = expression[..end].trim();
    let mut unwrapped = expression;
    while let Some(inner) = unwrapped
        .strip_prefix('(')
        .and_then(|s| s.strip_suffix(')'))
    {
        unwrapped = inner.trim();
    }
    if unwrapped == "MIT" {
        return None;
    }
    if expression.is_empty() {
        return Some("SPDX licence identifier is empty".to_owned());
    }
    for licence in expression.split(|c: char| c.is_whitespace() || matches!(c, '(' | ')')) {
        let family = licence.split('-').next().unwrap_or_default();
        if ["GPL", "LGPL", "AGPL"]
            .iter()
            .any(|name| family.eq_ignore_ascii_case(name))
        {
            return Some(format!("SPDX licence identifier names copyleft {licence}"));
        }
    }
    Some(format!("SPDX licence identifier `{expression}` is not MIT"))
}

fn is_copyleft_boilerplate(line: &str) -> bool {
    let titles = [
        "gnu general public license",
        "gnu lesser general public license",
        "gnu library general public license",
        "gnu affero general public license",
        "gnu public license",
    ];
    if titles.iter().any(|title| {
        line == *title
            || line.strip_prefix(title).is_some_and(|rest| {
                rest.strip_prefix(", version ")
                    .or_else(|| rest.strip_prefix(" version "))
                    .is_some_and(|version| version.starts_with(|c: char| c.is_ascii_digit()))
            })
    }) {
        return true;
    }
    // Recognize a grant with an explicit subject or a standalone clause.
    let clause = strip_self_subject(line)
        .and_then(|rest| rest.strip_prefix("is "))
        .unwrap_or(line);
    let licence = [
        "it under the terms of the ",
        "under the terms of the ",
        "licensed under the terms of the ",
        "distributed under the terms of the ",
        "licensed under the ",
        "distributed under the ",
        "licensed under ",
        "distributed under ",
    ]
    .iter()
    .find_map(|prefix| clause.strip_prefix(prefix));
    let is_gnu = |name: &str| {
        titles.iter().any(|title| name.starts_with(title)) || is_gnu_abbreviation(name)
    };
    if licence.is_some_and(is_gnu) {
        return true;
    }

    // A standard redistribution grant can name the program instead of
    // using "this program". Require its GNU licence in the same statement.
    let grant = clause.strip_prefix("free software").or_else(|| {
        let (_, grant) = line.split_once(" is free software")?;
        let grant = grant.trim_start_matches([':', ';', ',', ' ']);
        grant.starts_with("you can redistribute ").then_some(grant)
    });
    grant.is_some_and(|grant| {
        let statement = grant.split(['.', '!', '?']).next().unwrap_or_default();
        statement.split_once("under the ").is_some_and(|(_, name)| {
            let name = name.strip_prefix("terms of the ").unwrap_or(name);
            is_gnu(name)
        })
    })
}

/// Whether `name` starts with GPL, LGPL or AGPL, optionally after "GNU" and
/// followed by a version such as `v3` or `-3.0-or-later`.
fn is_gnu_abbreviation(name: &str) -> bool {
    let name = name.strip_prefix("gnu ").unwrap_or(name);
    ["gpl", "lgpl", "agpl"]
        .iter()
        .find_map(|family| name.strip_prefix(family))
        .is_some_and(|rest| {
            let version = rest.strip_prefix('v').unwrap_or(rest);
            version.starts_with(|c: char| c.is_ascii_digit())
                || !rest.starts_with(|c: char| c.is_ascii_alphabetic())
        })
}

/// The text after a subject that refers to the file carrying the header, such
/// as "this module " or "the following code ".
fn strip_self_subject(line: &str) -> Option<&str> {
    let noun = line
        .strip_prefix("this ")
        .or_else(|| line.strip_prefix("the following "))?;
    [
        "source file",
        "source code",
        "file",
        "program",
        "library",
        "software",
        "module",
        "code",
        "work",
        "implementation",
        "function",
        "solver",
    ]
    .iter()
    .find_map(|name| noun.strip_prefix(name)?.strip_prefix(' '))
}

/// The predicate of an attribution: what remains after an optional subject and
/// "was" or "is".
fn attribution_predicate(line: &str) -> &str {
    let subject = strip_self_subject(line).or_else(|| {
        ["source code ", "source ", "code "]
            .iter()
            .find_map(|prefix| line.strip_prefix(prefix))
    });
    let predicate = subject.unwrap_or(line);
    predicate
        .strip_prefix("was ")
        .or_else(|| predicate.strip_prefix("is "))
        .unwrap_or(predicate)
}

fn is_source_copy_notice(line: &str) -> bool {
    // Restrict these verbs to attribution headers about code. Algorithm,
    // paper and specification citations are normal clean-room documentation.
    let predicate = attribution_predicate(line);
    predicate.starts_with("copied verbatim from ")
        || predicate.starts_with("copied from ")
        || predicate.starts_with("ported from ")
        || predicate.starts_with("transliterated from ")
}

/// "Adapted from" and similar verbs cite papers as often as code, so they are
/// reported only when their object looks like code: a source file, "code
/// from", a possessive such as "X's solver", or a lone CamelCase tool name.
/// `lower` is the ASCII-lowercased `notice`.
fn is_derived_code_notice(notice: &str, lower: &str) -> bool {
    let predicate = attribution_predicate(lower);
    let Some(object) = [
        "adapted from ",
        "derived from ",
        "based on ",
        "taken from ",
        "translated from ",
    ]
    .iter()
    .find_map(|verb| predicate.strip_prefix(verb)) else {
        return false;
    };
    // `predicate` is a suffix of `lower`, so lengths locate the original case.
    let original = &notice[notice.len() - object.len()..];
    let object = object.split(". ").next().unwrap_or_default();

    let names_source_file = object.split_whitespace().any(|word| {
        let word = word.trim_matches(|c: char| !c.is_ascii_alphanumeric());
        word.rsplit_once('.').is_some_and(|(_, extension)| {
            [
                "c", "cc", "cpp", "h", "hh", "hpp", "rs", "py", "tcl", "go", "java",
            ]
            .contains(&extension)
        })
    });
    let possessive_code = object.split_once("'s ").is_some_and(|(_, owned)| {
        owned.split_whitespace().take(2).any(|word| {
            let word = word.trim_matches(|c: char| !c.is_ascii_alphanumeric());
            [
                "code",
                "source",
                "implementation",
                "solver",
                "parser",
                "routine",
                "function",
            ]
            .contains(&word)
        })
    });
    // A name followed by more words ("McCormick (1976)") reads as a citation.
    let first = original.split_whitespace().next().unwrap_or_default();
    let lone = first.len() == original.trim_end().len() || first.ends_with([',', '.']);
    let camel_case = first.chars().skip(1).any(|c| c.is_ascii_uppercase())
        && first.chars().any(|c| c.is_ascii_lowercase());

    object.starts_with("code from ") || names_source_file || possessive_code || (lone && camel_case)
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
    let mut lines = text.lines().map(str::trim).filter(|line| !line.is_empty());
    let is_notice = |line: &str| {
        line.split_whitespace()
            .next()
            .is_some_and(|word| word.eq_ignore_ascii_case("Copyright") || word == "©")
    };
    let title = lines.next().unwrap_or_default();
    if !title.split_whitespace().eq(["MIT", "License"]) || !lines.next().is_some_and(is_notice) {
        return false;
    }
    lines
        .skip_while(|line| is_notice(line))
        .flat_map(str::split_whitespace)
        .eq(MIT_BODY.split_whitespace())
}

fn read_manifest(path: &Path) -> toml::Table {
    let text = fs::read_to_string(path).unwrap_or_else(|err| panic!("{}: {err}", path.display()));
    text.parse()
        .unwrap_or_else(|err| panic!("{}: {err}", path.display()))
}

fn workspace_licence(root: &toml::Table) -> Option<&str> {
    root.get("workspace")?
        .get("package")?
        .get("license")?
        .as_str()
}

fn manifest_licence_problem(
    manifest: &toml::Table,
    inherited_licence: impl FnOnce() -> Option<String>,
) -> Option<String> {
    // Virtual workspaces have no package of their own. Cargo also accepts
    // the legacy [project] spelling for the package table.
    let package = manifest
        .get("package")
        .or_else(|| manifest.get("project"))?;
    let licence = package.get("license");
    let resolved = if licence
        .and_then(|v| v.get("workspace"))
        .and_then(toml::Value::as_bool)
        == Some(true)
    {
        inherited_licence()
    } else {
        licence.and_then(toml::Value::as_str).map(str::to_owned)
    };
    match resolved.as_deref() {
        Some("MIT") => None,
        Some(other) => Some(format!("declares licence `{other}`, expected MIT")),
        None => Some("has no resolved package licence".to_owned()),
    }
}

fn tracked_manifest_licence_problem(root: &Path, path: &str) -> Option<String> {
    let manifest_path = root.join(path);
    let manifest = read_manifest(&manifest_path);
    manifest_licence_problem(&manifest, || {
        // Cargo handles nested workspaces and explicit package.workspace paths.
        let output = Command::new(env!("CARGO"))
            .current_dir(root)
            .args([
                "locate-project",
                "--workspace",
                "--message-format",
                "plain",
                "--manifest-path",
            ])
            .arg(&manifest_path)
            .output()
            .unwrap_or_else(|err| panic!("{path}: could not run cargo locate-project: {err}"));
        assert!(
            output.status.success(),
            "{path}: cargo locate-project failed: {}",
            String::from_utf8_lossy(&output.stderr).trim()
        );
        let workspace_path = std::str::from_utf8(&output.stdout)
            .unwrap_or_else(|err| panic!("{path}: invalid workspace manifest path: {err}"))
            .trim_end_matches(['\n', '\r']);
        workspace_licence(&read_manifest(Path::new(workspace_path))).map(str::to_owned)
    })
}

#[test]
fn licence_files_are_mit() {
    let root = workspace_root();
    let licences: Vec<String> = tracked_project_paths(&root)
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
    let manifest = read_manifest(&root.join("Cargo.toml"));
    let workspace = workspace_licence(&manifest);
    assert_eq!(
        workspace,
        Some("MIT"),
        "[workspace.package] must declare `license = \"MIT\"`"
    );
    let problems: Vec<String> = tracked_project_paths(&root)
        .into_iter()
        .filter(|path| {
            Path::new(path)
                .file_name()
                .is_some_and(|name| name == "Cargo.toml")
        })
        .filter_map(|path| {
            tracked_manifest_licence_problem(&root, &path)
                .map(|problem| format!("{path} {problem}"))
        })
        .collect();
    assert!(problems.is_empty(), "{}", report(&problems));
}

fn scan_project_headers(
    root: &Path,
    read: impl Fn(&Path, &str) -> std::io::Result<String>,
) -> Vec<String> {
    tracked_project_paths(root)
        .into_iter()
        .filter_map(|path| {
            let head = read(root, &path).unwrap_or_else(|err| panic!("{path}: {err}"));
            non_mit_header(&head).map(|(line, reason)| format!("{path}:{line}: {reason}"))
        })
        .collect()
}

#[test]
fn tracked_files_carry_no_copyleft_headers() {
    let violations = scan_project_headers(&workspace_root(), read_header);
    assert!(
        violations.is_empty(),
        "licence or provenance violations:\n{}",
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
        "/* This file is licensed under the GNU General Public License. */",
        "// GNU GENERAL PUBLIC LICENSE, Version 3",
    ] {
        assert!(matches!(non_mit_header(line), Some((1, _))), "{line}");
    }
}

#[test]
fn explicit_source_copy_notices_are_flagged() {
    for line in [
        "// This source file was copied verbatim from ExampleTool, src/solve.rs.",
        "/* Code copied from ExampleTool's solver. */",
        "// Copied verbatim from ExampleTool.",
        "// Ported from ExampleTool/src/solve.rs.",
        "//! This implementation was ported from ExampleTool's solver.",
    ] {
        assert!(matches!(non_mit_header(line), Some((1, _))), "{line}");
    }
}

#[test]
fn derived_source_attributions_are_flagged() {
    for line in [
        "// This file was adapted from ExampleTool, src/solve.rs.",
        "// This implementation was derived from ExampleTool's solver.",
        "// Based on code from ExampleTool, src/solve.rs.",
        "// This function was taken from ExampleTool.",
        "// This file was translated from ExampleTool's C++ solver.",
        "// Adapted from ExampleTool.",
        "// Derived from ExampleTool.",
        "// Adapted from\n// ExampleTool.",
    ] {
        assert!(matches!(non_mit_header(line), Some((1, _))), "{line}");
    }
}

#[test]
fn citations_using_attribution_verbs_pass() {
    for line in [
        "// Based on the Liberty specification, section 4.2.",
        "// This implementation is derived from Black (1969).",
        "// This code is based on the method of Kozhaya and Nassif.",
        "// Values are derived from the node voltages.",
        "// Derived from McCormick\n// (1976).",
        "// Based on Black's equation.",
    ] {
        assert_eq!(non_mit_header(line), None, "{line}");
    }
}

#[test]
fn subject_and_abbreviation_grants_are_flagged() {
    for line in [
        "// This module is licensed under the terms of the GNU General Public License.",
        "// This code is licensed under the GNU General Public License.",
        "// This work is distributed under the terms of the GNU General Public License.",
        "// The following code is licensed under the GNU General Public License.",
        "// Licensed under the GPLv3.",
        "// This file is licensed under GPL-3.0-or-later.",
        "// This file is licensed under the terms of the GNU GPL, version 3.",
        "// Licensed under the LGPL.",
        "// Licensed under AGPL-3.0.",
    ] {
        assert!(matches!(non_mit_header(line), Some((1, _))), "{line}");
    }
    assert_eq!(
        non_mit_header("We use ExampleTool, licensed under GPL-3.0, for comparisons."),
        None
    );
}

#[test]
fn wrapped_notices_report_the_starting_line() {
    for (header, line, expected) in [
        (
            "This file is licensed under the terms of the GNU General\nPublic License.",
            1,
            "GNU Public License boilerplate",
        ),
        (
            "Copyright 2026 Example Authors\nThis library is distributed under the GNU Lesser\nGeneral Public License.",
            2,
            "GNU Public License boilerplate",
        ),
        (
            "// Module entry point\n// This file is licensed under the terms of the GNU General\n// Public License.",
            2,
            "GNU Public License boilerplate",
        ),
        (
            "An introductory sentence.\nCopied verbatim from\nExampleTool.",
            2,
            "third-party source attribution: Copied verbatim from ExampleTool.",
        ),
        (
            "// Copyright 2026 Example Authors\n// This file is licensed under the terms of the GNU General\n// Public License as published by the Free Software Foundation.",
            2,
            "GNU Public License boilerplate",
        ),
        (
            "// This source file was copied verbatim from\n// ExampleTool, src/solve.rs.",
            1,
            "third-party source attribution: This source file was copied verbatim from ExampleTool, src/solve.rs.",
        ),
        (
            "/*\n * This program is free software: you can redistribute it\n * under the terms of the GNU General Public License.\n */",
            2,
            "GNU Public License boilerplate",
        ),
        (
            "// ExampleTool is free software: you can redistribute it and/or modify\n// it under the terms of the GNU General Public License as published by\n// the Free Software Foundation, either version 3 of the License, or\n// (at your option) any later version.",
            1,
            "GNU Public License boilerplate",
        ),
        (
            "// solver.rs\n// Copied verbatim from ExampleTool, src/solve.rs.",
            2,
            "third-party source attribution: Copied verbatim from ExampleTool, src/solve.rs.",
        ),
        (
            "// SPDX-FileCopyrightText: 2026 Example Authors\n// GNU GENERAL PUBLIC LICENSE",
            2,
            "GNU Public License boilerplate",
        ),
        (
            "# File: solver.py\n# Ported from\n# ExampleTool.",
            2,
            "third-party source attribution: Ported from ExampleTool.",
        ),
        (
            "<!-- This source file was copied verbatim from\nExampleTool, src/solve.rs. -->",
            1,
            "third-party source attribution: This source file was copied verbatim from ExampleTool, src/solve.rs.",
        ),
        (
            "/**/\n// This source file was copied verbatim from\n// ExampleTool.",
            2,
            "third-party source attribution: This source file was copied verbatim from ExampleTool.",
        ),
    ] {
        assert_eq!(non_mit_header(header), Some((line, expected.to_owned())), "{header}");
    }
}

#[test]
fn wrapped_prose_and_separate_comments_pass() {
    for header in [
        "We use ExampleTool,\ndistributed under the GNU General Public License, for comparisons.",
        "// We use ExampleTool,\n// distributed under the GNU General Public License, for comparisons.",
        "We test against tools licensed under the\nGNU General Public License",
        "/* We use ExampleTool,\n * distributed under the GNU General Public License, for comparisons. */",
        "We compare results from reference code\ncopied verbatim from ExampleTool.",
        "// We compare results from reference\n// code copied verbatim from ExampleTool.",
        "We use ExampleTool, distributed under the GNU General\nPublic License, for comparisons.",
        "// We use ExampleTool, distributed under the GNU General\n// Public License, for comparisons.",
        "// Based on the Liberty specification,\n// section 4.2.",
        "// This source file was copied verbatim from\n\n// ExampleTool.",
        "/* This source file was copied verbatim from */\n/* ExampleTool. */",
        "// SPDX-License-Identifier: MIT\n// Copyright 2026 Example Authors",
        "// SPDX-License-Identifier: MIT\n// This program is free software.\n// We compare against ExampleTool, distributed under the GNU General Public License.",
        "// This program is free software. We compare against ExampleTool, distributed under the GNU General Public License.",
        "// We compare results from\n// solver.rs\n// copied verbatim from ExampleTool.",
        "// ExampleTool is free software.\n// We compare against another tool distributed under the GNU General Public License.",
    ] {
        assert_eq!(non_mit_header(header), None, "{header}");
    }
}

#[test]
fn classification_survives_word_boundary_wrapping() {
    for (text, expected) in [
        (
            "This file is licensed under the terms of the GNU General Public License.",
            Some(1),
        ),
        (
            "This source file was copied verbatim from ExampleTool.",
            Some(1),
        ),
        (
            "ExampleTool is free software: you can redistribute it and/or modify it under the terms of the GNU General Public License as published by the Free Software Foundation.",
            Some(1),
        ),
        (
            "ExampleTool is free software; you can redistribute it under the terms of the GNU Lesser General Public License.",
            Some(1),
        ),
        ("GNU GENERAL PUBLIC LICENSE", Some(1)),
        (
            "This program is free software. We compare against ExampleTool, distributed under the GNU General Public License.",
            None,
        ),
        (
            "We use ExampleTool, distributed under the GNU General Public License, for comparisons.",
            None,
        ),
        (
            "We compare results from reference code copied verbatim from ExampleTool.",
            None,
        ),
    ] {
        for (split, _) in text.match_indices(' ') {
            for marker in ["", "// "] {
                let wrapped = format!("{marker}{}\n{marker}{}", &text[..split], &text[split + 1..]);
                assert_eq!(
                    non_mit_header(&wrapped).map(|(line, _)| line),
                    expected,
                    "{wrapped}"
                );
                for metadata in ["solver.rs", "SPDX-FileCopyrightText: 2026 Example Authors"] {
                    let header = format!("{marker}{metadata}\n{wrapped}");
                    assert_eq!(
                        non_mit_header(&header).map(|(line, _)| line),
                        expected.map(|line| line + 1),
                        "{header}"
                    );
                }
            }
        }
    }
}

#[test]
fn mit_headers_and_bare_mentions_pass() {
    for line in [
        "// SPDX-License-Identifier: MIT",
        "/* SPDX-License-Identifier: MIT */",
        "// SPDX-License-Identifier: ( MIT )",
        "<!-- SPDX-License-Identifier: MIT -->",
        "# SPDX-License-Identifier: MIT # see LICENSE",
        "Copyleft tool sources (OpenSTA (GPL-3.0) or any GPL/LGPL/AGPL tool)",
        "Licence:   GPL-3.0",
        "We use ExampleTool, distributed under the GNU General Public License, for comparisons.",
        "We test against tools licensed under the terms of the GNU General Public License.",
        r#"const EXAMPLE: &str = "under the terms of the GNU General Public License";"#,
        "The SPDX-License-Identifier: GPL-3.0 line is an example.",
        "// SPDX-License-Identifier without a colon is prose.",
        r#"const EXAMPLE: &str = "SPDX-License-Identifier: GPL-3.0";"#,
        "//! Implements the method of Black (1969), equation 2.",
        "// Based on the Liberty specification, section 4.2.",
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
fn scan_reports_planted_headers_including_its_own_and_never_opens_exempt_paths() {
    let violations = scan_project_headers(&workspace_root(), |_, path| {
        assert!(!is_exempt(path), "opened exempt path {path}");
        let header = match path {
            "power-ir/src/lib.rs" | "power-ir/tests/licence_gate.rs" => {
                "// SPDX-License-Identifier: GPL-3.0"
            }
            _ => "",
        };
        Ok(header.to_owned())
    });
    assert_eq!(
        violations,
        [
            "power-ir/src/lib.rs:1: SPDX licence identifier names copyleft GPL-3.0",
            "power-ir/tests/licence_gate.rs:1: SPDX licence identifier names copyleft GPL-3.0",
        ]
    );
}

#[test]
fn exempt_paths_are_exact_files_or_whole_directories() {
    for path in [
        "docs/specs/README.md",
        "docs/specs/opensta/report-power.md",
        "CONTRIBUTING.md",
        ".claude/commands/example.md",
        ".agents/skills/example.md",
        ".loom/scripts/tests/test-loom-daemon-watchdog.sh",
        "CLAUDE.md",
    ] {
        assert!(is_exempt(path), "{path}");
    }
    for path in [
        "docs/README.md",
        "docs/specs.md",
        "power-ir/src/lib.rs",
        "power-ir/tests/licence_gate.rs",
        "Cargo.toml",
        "CLAUDE.md.bak",
        "crates/new-crate/src/lib.rs",
    ] {
        assert!(!is_exempt(path), "{path}");
    }
}

#[test]
fn mit_licence_text_is_recognised() {
    let original = format!("MIT License\n\nCopyright (c) 2026 Example Authors\n\n{MIT_BODY}");
    assert!(is_mit_licence(&original));
    let (truncated, _) = original.split_once("of this software").unwrap();
    assert!(!is_mit_licence(truncated));
    assert!(!is_mit_licence(
        &original.replace("WITHOUT WARRANTY", "WITH WARRANTY")
    ));
    assert!(is_mit_licence(
        &original
            .replace(
                "Copyright (c) 2026 Example Authors",
                "© 2030 Another Author"
            )
            .replace("Permission is hereby", "Permission\r\n  is\thereby")
    ));
    assert!(!is_mit_licence(""));
    assert!(!is_mit_licence(
        "GNU GENERAL PUBLIC LICENSE\nVersion 3, 29 June 2007\n"
    ));
    assert!(!is_mit_licence(&format!(
        "GNU GENERAL PUBLIC LICENSE\n\n{original}"
    )));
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
            manifest_licence_problem(&manifest.parse().unwrap(), || Some("MIT".to_owned())),
            None,
            "{manifest}"
        );
    }
}

#[test]
fn manifests_reject_other_or_missing_licences() {
    let root = "[workspace.'package']\n'license' = 'BSD-3-Clause'"
        .parse()
        .unwrap();
    let inherited_from_bsd = workspace_licence(&root);
    assert_eq!(inherited_from_bsd, Some("BSD-3-Clause"));
    for (manifest, root) in [
        ("[package]\nlicense = \"Apache-2.0\"\n", Some("MIT")),
        ("[\"package\"]\n\"license\" = \"Apache-2.0\"", Some("MIT")),
        ("[package]\nlicense = \"MIT OR Apache-2.0\"\n", Some("MIT")),
        ("[package]\nname = \"a\"\n", Some("MIT")),
        ("[package]\nlicense.workspace = true\n", inherited_from_bsd),
    ] {
        assert!(
            manifest_licence_problem(&manifest.parse().unwrap(), || root.map(str::to_owned))
                .is_some(),
            "{manifest}"
        );
    }
}

#[test]
fn manifests_inherit_from_their_actual_workspace() {
    let fixture = Path::new(env!("CARGO_TARGET_TMPDIR"))
        .join(format!("licence-workspaces-{}", std::process::id()));
    for (path, manifest) in [
        (
            "Cargo.toml",
            r#"[workspace]
resolver = "2"
members = ["nested/redirected"]

[workspace.package]
license = "MIT"
"#,
        ),
        (
            "nested/Cargo.toml",
            r#"[package]
name = "nested"
version = "0.1.0"
license.workspace = true

[workspace]
resolver = "2"

[workspace.package]
license = "Apache-2.0"
"#,
        ),
        (
            "nested/redirected/Cargo.toml",
            r#"[package]
name = "redirected"
version = "0.1.0"
workspace = "../.."
license.workspace = true
"#,
        ),
    ] {
        let manifest_path = fixture.join(path);
        let directory = manifest_path.parent().unwrap();
        fs::create_dir_all(directory.join("src")).unwrap();
        fs::write(directory.join("src/lib.rs"), "").unwrap();
        fs::write(manifest_path, manifest).unwrap();
    }

    let nested = tracked_manifest_licence_problem(&fixture, "nested/Cargo.toml");
    let redirected = tracked_manifest_licence_problem(&fixture, "nested/redirected/Cargo.toml");
    fs::remove_dir_all(&fixture).unwrap();

    assert_eq!(
        nested.as_deref(),
        Some("declares licence `Apache-2.0`, expected MIT")
    );
    assert_eq!(redirected, None);
}
