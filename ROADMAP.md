# Roadmap

`power-ir` is a clean-room, MIT-licensed Rust engine for physical power signoff:
gate-level static and dynamic power from Liberty tables and switching activity,
static and transient IR drop on the power-delivery network (PDN), and
Black's-law electromigration (EM) margins, each reported as bounded,
deterministic JSON. It is driving toward the five milestones of
[`README.md` §The plan](README.md#the-plan), ending in a LEF/DEF + SPEF bridge
that takes a routed power grid straight into the IR/EM solver. Every module is
held to analytical networks with exact answers and to differential checks
against external black-box oracles (OpenROAD `psm`, OpenSTA `report_power`,
`ngspice`), with no oracle source shared
([`README.md` §Correctness](README.md#correctness)).

Status as of 2026-12-21, `main` @ `6f97c4b`. This file orders the work. It is
not the evidence: what is built is shown by the code and tests under
[`power-ir/`](power-ir/), the rules are in [`CLAUDE.md`](CLAUDE.md) and
[`CONTRIBUTING.md`](CONTRIBUTING.md), and the live queue is the issue tracker.
`WORK_PLAN.md` is a generated snapshot of that tracker, not direction.

## Where it stands

The README numbers five milestones. On `main`:

| # | Milestone | State |
|---|---|---|
| 1 | Licence gate and PDN resistive mesh solver | Partly landed. Tracker #1. |
| 2 | Liberty leakage, internal-energy and switching power engine | Landed. #2 closed. |
| 3 | Wire and via current-density and EM checker | Not started. #3. |
| 4 | Transient RLC / decap rail-droop solver | Not started. No issue. |
| 5 | LEF/DEF + SPEF PDN extraction bridge | Not started. No issue. |

Done and tested on `main`:

- **DC PDN solver** (#5, PR #14): rail segments, vias, ideal and Thevenin
  pads, current-sink taps; island detection before the solve; a sparse
  Jacobi-preconditioned conjugate-gradient solve
  ([`power-ir/src/pdn/`](power-ir/src/pdn/)), checked against closed-form
  networks in [`power-ir/tests/pdn_analytic.rs`](power-ir/tests/pdn_analytic.rs).
- **Liberty power reader and table lookup** (#7, #8; PRs #15, #19): the
  power subset of `.lib` normalized to SI, with 1-D and 2-D interpolation
  ([`power-ir/src/liberty/`](power-ir/src/liberty/)).
- **Gate-level power** (#9, PR #21): per-instance and design leakage,
  internal and switching power, with a documented vectorless default activity
  ([`power-ir/src/power/mod.rs`](power-ir/src/power/mod.rs)).
- **Power reports and current taps** (#10, PR #22): deterministic JSON with
  hierarchy rollups and a bounded top-K list, and `I_tap = P_instance / V_dd`
  taps exported into the PDN model
  ([`power-ir/src/power/report.rs`](power-ir/src/power/report.rs),
  [`power-ir/src/power/taps.rs`](power-ir/src/power/taps.rs)).
- **`report_power` differential of the gate-power engine** (#40): leakage,
  internal and switching power of a small netlist compared with OpenROAD
  `report_power`, run as an external black box, against a committed capture
  and live when the program is installed
  ([`power-ir/tests/power_openroad.rs`](power-ir/tests/power_openroad.rs),
  [`power-ir/tests/fixtures/report_power_openroad.txt`](power-ir/tests/fixtures/report_power_openroad.txt)).

Not on `main`:

- No licence gate runs in CI yet (#4; PR #12 is open).
- No IR-drop report and no `ngspice` differential test (#6; PR #17 is open).
  The solver is so far verified analytically only.
- No differential test against OpenROAD `psm`. The gate-power engine is
  checked against OpenROAD `report_power` (#40); the DC solver has no `psm`
  comparison yet.
- The crate is a library only: there is no `src/main.rs` and no CLI. The first
  CLI is scoped in #3.
- `docs/specs/` holds only its [`README.md`](docs/specs/README.md): no
  copyleft source has been read under the spec route, and the `docs/sources.md`
  that route names does not exist yet.
- The crate description in `power-ir/Cargo.toml` still reads "Placeholder
  release: no functionality yet."

## Now

Finish milestone 1 (tracker #1). Both remaining children have an open pull
request:

- **#4, CI clean-room licence and provenance gate.** PR #12 is approved and
  awaiting merge.
- **#6, IR-drop JSON summary and `ngspice` `.op` differential test.** PR #17
  has changes requested. It closes the second half of #1's acceptance
  criterion: agreement with `ngspice` to `<= 1e-6 V`.

#1 closes when both land.

## Next

- **#3, current-density and Black's-law EM margin checker** (milestone 3).
  It recovers branch currents from a solved PDN, checks them against
  per-layer limits with temperature derating, and adds the first CLI
  entrypoint and a combined IR/EM JSON signoff report. It reuses the
  worst-drop calculation from #6.
- **#18, licence-gate coverage gaps.** A follow-up to PR #12: the gate misses
  paraphrased copyleft grants and source-copy phrasings such as "adapted
  from" and "derived from". It is in triage and cannot start before #12 lands.

## Later

In README order; neither has an issue yet:

- **Milestone 4, transient RLC / decap rail-droop solver.** Backward-Euler /
  TR-BDF2 time-stepping over on-die decoupling capacitance and package RLC
  models, driven by switching current waveforms
  ([`README.md` §The plan](README.md#the-plan)). The RMS and peak EM limits
  in #3 are evaluated only when matching branch-current statistics are
  supplied, which a DC solve does not produce.
- **Milestone 5, LEF/DEF + SPEF PDN extraction bridge.** Ingest routed DEF
  `SPECIALNETS` power grids and cell instance locations into the IR/EM
  solver, with deterministic JSON and text signoff reports.
- **An activity adapter for `wavequery` summaries.** The README names
  `wavequery` toggle/duty summaries as an activity source, and #9 defined the
  normalized activity inputs so that "a future wavequery JSON adapter" can
  supply them. No issue tracks the adapter. Per
  [`CLAUDE.md`](CLAUDE.md) (Siblings first), the interchange schema is
  coordinated with the sibling, not invented here.

## Blocked and waiting

- **#3** carries `loom:blocked`, citing #5 and #6. #5 is closed; the live
  blocker is #6 (PR #17).
- **#18** carries `loom:blocked`: it extends
  `power-ir/tests/licence_gate.rs`, which exists only on PR #12.
- **PR #17** is held on a critical-file change to `power-ir/Cargo.toml` and
  is out for fixes (digest in #13).
- **PR #12** was under a critical-file hold; the digest in #13 lists it as
  released and not yet merged.

## Not planned

Only what the repository already rules out:

- **No code, comments, grammars, lookup tables, error messages or test
  fixtures copied or translated from another EDA tool**
  ([`CONTRIBUTING.md`](CONTRIBUTING.md)).
- **No reading of copyleft tool source by an implementing session.** OpenSTA
  and any GPL/LGPL/AGPL power or rail-analysis tool run as external black-box
  programs only; their source is reachable solely through the spec route
  ([`CONTRIBUTING.md` §The spec route for copyleft sources](CONTRIBUTING.md#the-spec-route-for-copyleft-sources)).
- **No unbounded or non-deterministic report output.** Every query and report
  surface emits a deterministic JSON schema with explicit pagination or
  truncation bounds ([`CLAUDE.md`](CLAUDE.md)).
- **No unmeasured performance or accuracy claims.** Each one cites the
  benchmark, hardware, reference version and reproducing command
  ([`CLAUDE.md`](CLAUDE.md)).
- **No duplicate ad-hoc interchange schemas** where a sibling project already
  owns the format ([`CLAUDE.md`](CLAUDE.md), Siblings first).

## Open direction questions

1. Milestones 4 (transient rail-droop solver) and 5 (LEF/DEF + SPEF bridge) have no issues. Should they be filed now so they can be curated while #3 is built, or only after #3 lands, and is the README's numbering the order to build them in?
2. The README promises differential checks against OpenROAD `psm` and OpenSTA `report_power`. The `report_power` differential of the gate-power engine landed with #40, and the `ngspice` comparison (#6) has its issue; the `psm` differential of the DC solver has none. Is it wanted as its own issue now, or deferred until milestone 5 can feed the tool a real design?
3. The README's milestone 2 names "vectorless propagation"; what landed in #9 is a fixed vectorless default activity per net, with no propagation through the netlist. Is activity propagation still in scope, or is the default plus a `wavequery` adapter the intended end state?
4. The `wavequery` activity adapter has no issue and #2 is closed. Is it wanted next, and which repository's schema is the authority for the toggle/duty summary it reads?
5. `power-ir/Cargo.toml` still describes a placeholder release and declares the `command-line-utilities` category. Is a published crate release planned, and if so after which milestone?
