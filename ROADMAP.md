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

Status as of 2027-01-02, `main` @ `1feb9e6`. This file orders the work. It is
not the evidence: what is built is shown by the code and tests under
[`power-ir/`](power-ir/), the rules are in [`CLAUDE.md`](CLAUDE.md) and
[`CONTRIBUTING.md`](CONTRIBUTING.md), and the live queue is the issue tracker.
`WORK_PLAN.md` is a generated snapshot of that tracker, not direction.

## Where it stands

The README numbers five milestones. On `main`:

| # | Milestone | State |
|---|---|---|
| 1 | Licence gate and PDN resistive mesh solver | Landed. #1, #4, #5 and #6 closed. |
| 2 | Liberty leakage, internal-energy and switching power engine | Landed. #2 closed. |
| 3 | Wire and via current-density and EM checker | Not on `main`. #3 is open; its PR #51 is held for an operator. |
| 4 | Transient RLC / decap rail-droop solver | Landed. #38 and #71 closed. |
| 5 | LEF/DEF + SPEF PDN extraction bridge | Partly landed: geometry-built PDN models (#39) and a SPEF reader for signal-net loads (#62). No LEF/DEF reader; #50 is open. |

Done and tested on `main`:

- **Clean-room licence and provenance gate** (#4, #18):
  [`power-ir/tests/licence_gate.rs`](power-ir/tests/licence_gate.rs), run by
  `cargo test --workspace` in [CI](.github/workflows/ci.yml).
- **DC PDN solver** (#5): rail segments, vias, ideal and Thevenin pads,
  current-sink taps; island detection before the solve; a sparse
  Jacobi-preconditioned conjugate-gradient solve
  ([`power-ir/src/pdn/`](power-ir/src/pdn/)), checked against closed-form
  networks in [`power-ir/tests/pdn_analytic.rs`](power-ir/tests/pdn_analytic.rs).
- **IR-drop report and `ngspice` `.op` differential** (#6): bounded JSON of
  the worst-drop nodes
  ([`power-ir/src/pdn/report.rs`](power-ir/src/pdn/report.rs),
  [`power-ir/tests/pdn_ngspice.rs`](power-ir/tests/pdn_ngspice.rs)).
- **Branch and pad currents** (#26), with conservation and power-balance
  checks ([`power-ir/src/pdn/currents.rs`](power-ir/src/pdn/currents.rs),
  [`power-ir/tests/pdn_currents.rs`](power-ir/tests/pdn_currents.rs)).
- **PDN model from strap and via geometry** (#39), with supply and instance
  locations mapped to nodes
  ([`power-ir/src/pdn/geometry.rs`](power-ir/src/pdn/geometry.rs),
  [`power-ir/tests/pdn_geometry.rs`](power-ir/tests/pdn_geometry.rs)).
- **OpenROAD `psm` differential and solver scaling** (#67, #77): self-authored
  grids against `analyze_power_grid`
  ([`power-ir/tests/pdn_openroad_psm.rs`](power-ir/tests/pdn_openroad_psm.rs)),
  and larger generated grids timed and compared in
  [`docs/pdn-scaling.md`](docs/pdn-scaling.md).
- **Transient rail-droop solver** (#38): backward Euler and TR-BDF2 with
  decoupling capacitance and package RL
  ([`power-ir/src/pdn/transient.rs`](power-ir/src/pdn/transient.rs)), checked
  analytically and against `ngspice`
  ([`power-ir/tests/pdn_transient.rs`](power-ir/tests/pdn_transient.rs),
  [`power-ir/tests/pdn_transient_ngspice.rs`](power-ir/tests/pdn_transient_ngspice.rs)).
- **Switching-current waveforms** (#71) from a gate-power report, as loads for
  the transient solver
  ([`power-ir/src/power/waveforms.rs`](power-ir/src/power/waveforms.rs),
  [`power-ir/tests/power_waveforms.rs`](power-ir/tests/power_waveforms.rs)).
- **Liberty power reader and table lookup** (#7, #8, #32, #85, #86): the
  power subset of `.lib` normalized to SI, with 1-D and 2-D interpolation,
  `when` conditions, rise and fall pin capacitance and `pg_pin` groups
  ([`power-ir/src/liberty/`](power-ir/src/liberty/),
  [`power-ir/tests/liberty_parse.rs`](power-ir/tests/liberty_parse.rs),
  [`power-ir/tests/liberty_lookup.rs`](power-ir/tests/liberty_lookup.rs)).
- **Gate-level power** (#9, #31, #79): per-instance and design leakage,
  internal and switching power, with internal-power arcs weighted by output
  sensitisation ([`power-ir/src/power/mod.rs`](power-ir/src/power/mod.rs),
  [`power-ir/tests/power_analytic.rs`](power-ir/tests/power_analytic.rs)).
- **Vectorless activity propagation**, opt-in, through combinational logic
  (PR #63 for #61) and through flip-flops and latches (#76)
  ([`power-ir/src/power/propagate.rs`](power-ir/src/power/propagate.rs),
  [`power-ir/tests/power_propagation.rs`](power-ir/tests/power_propagation.rs)).
  `power::analyze` alone still gives an unannotated net the flat default.
- **Netlist inputs**: a mapped structural Verilog reader (#70), IEEE 1481 SPEF
  wire loads (#62) and `wavequery` activity summaries (#66)
  ([`power-ir/src/verilog.rs`](power-ir/src/verilog.rs),
  [`power-ir/src/spef.rs`](power-ir/src/spef.rs),
  [`power-ir/src/wavequery.rs`](power-ir/src/wavequery.rs), each with a test
  file of the same name under [`power-ir/tests/`](power-ir/tests/)).
- **Power reports and current taps** (#10): deterministic JSON with hierarchy
  rollups and a bounded top-K list, and `I_tap = P_instance / V_dd` taps
  exported into the PDN model
  ([`power-ir/src/power/report.rs`](power-ir/src/power/report.rs),
  [`power-ir/src/power/taps.rs`](power-ir/src/power/taps.rs),
  [`power-ir/tests/power_report.rs`](power-ir/tests/power_report.rs)).
- **`report_power` differentials** (#40, #75): small netlists against OpenROAD
  `report_power`, run as an external black box
  ([`power-ir/tests/power_openroad.rs`](power-ir/tests/power_openroad.rs)),
  and an opt-in comparison on a routed SKY130 block
  ([`docs/sky130-power.md`](docs/sky130-power.md)).

Not on `main`:

- No EM checker: there is no `power-ir/src/em/` (#3).
- The `power-ir` crate is a library only: there is no `src/main.rs` and no
  CLI. The first CLI is scoped in #3.
- No DEF or LEF reader (#50). The SPEF reader sets signal-net wire loads for
  gate power; it does not extract a PDN. #50 leaves SPEF out of scope, and no
  other open issue covers SPEF for the PDN.
- CI does not install `ngspice` or OpenROAD. Without them the live
  differential tests skip; the OpenROAD tests then still check against
  captures committed under
  [`power-ir/tests/fixtures/`](power-ir/tests/fixtures/).
- `docs/specs/` holds only its [`README.md`](docs/specs/README.md): no
  copyleft source has been read under the spec route, and the `docs/sources.md`
  that route names does not exist yet.

## Now

- **#3, current-density and Black's-law EM margin checker** (milestone 3).
  It checks the branch currents of a solved PDN against per-layer limits with
  temperature derating, and adds the first CLI entrypoint and a combined IR/EM
  JSON signoff report. PR #51 implements it and waits on an operator (see
  [Blocked and waiting](#blocked-and-waiting)).

## Next

- **#50, LEF/DEF ingest for end-to-end IR-drop and EM signoff** (the rest of
  milestone 5, minus SPEF). It reads DEF `SPECIALNETS` and LEF layer and via
  resistance into the PDN model, applies per-instance supply-pin currents, and
  reports through the #3 checker and CLI.

## Later

Cleanups with no change to the analysis results:

- **#89**, remove placeholder right-hand-side assembly from the PDN correction
  matrices.
- **#94**, build the browser workbench response with `serde_json` and remove
  the hand-written `JsonWriter`.

## Blocked and waiting

- **#3** waits on PR #51, which has changes requested and carries
  `loom:blocked` and `loom:operator`. Its last five reviewed heads each drew a
  blocking verdict, so automated fixing has stopped and a person decides what
  happens next.
- **#50** carries `loom:blocked` on #3: it needs the EM checker and the CLI.
- **#89** carries `loom:blocked` on #3: PR #51 changes the same constructor.
- **#94** waits on an operator decision, because it changes the response bytes
  (key order and number format).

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

1. `power-ir/Cargo.toml` still reads "Placeholder release: no functionality yet." and declares the `command-line-utilities` category, though the library is functional and has no CLI. Is a published crate release planned, and if so after which milestone?
