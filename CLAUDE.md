# Working in power-ir

Clean-room MIT Rust static/dynamic power analyzer, resistive/transient PDN IR-drop solver, and electromigration margin checker. Read [`README.md`](README.md) for the plan and
[`CONTRIBUTING.md`](CONTRIBUTING.md) before writing code.

## Rules for this repo

- **Licence boundary.** Never copy or translate code, comments, grammars, or
  test files from another EDA tool. Copyleft tool sources (OpenSTA (GPL-3.0) or any GPL/LGPL/AGPL power or rail-analysis tool)
  may be opened **only** on a `Spec:` issue by a reading session that writes
  prose/math behavioural notes under `docs/specs/` and zero engine code
  (`CONTRIBUTING.md` §The spec route for copyleft sources).
- **Published specs and external oracles.** Implement from published format
  specifications, peer-reviewed literature, and first-principles math, and test
  differentially against external black-box binaries (OpenROAD `psm` (BSD-3-Clause), OpenSTA `report_power` (run strictly as an external black-box binary), and `ngspice` DC/transient resistive-capacitive mesh sweeps).
- **Bounded, deterministic agent output.** CLI and library query/report surfaces
  emit deterministic JSON schemas and enforce explicit pagination/truncation bounds
  on potentially large diagnostic lists.
- **No unmeasured performance claims.** Every speed or accuracy claim in docs
  must cite the benchmark, hardware, reference version, and reproducing command.
- **Public repo.** Nothing from any private 2AM Logic repository (unpublished
  designs, internal fleet topology, unreleased plans) enters code, docs, issues,
  or commit messages here.
- **Siblings first.** Coordinate shared interchange formats with `chronos`, `pex`, `wavequery`, `iapyx`, `capsaicin`, `ariadne-pnr`, and `klayout-tools`
  rather than inventing duplicate ad-hoc schemas.
