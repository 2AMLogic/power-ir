# power-ir

Clean-room MIT Rust static/dynamic power analyzer, resistive/transient PDN IR-drop solver, and electromigration margin checker.

**Status: early implementation.** The Rust library includes a resistive DC PDN
solver with island detection, Liberty power-table parsing and interpolation,
gate-level power calculation, bounded power reports and PDN current-tap export,
and JSON IR-drop reports. It also builds PDN models from strap and via geometry
and solves transient rail droop with decoupling capacitance and package RL.
The [`power-ir check` CLI](#checking-a-network) reports wire and via EM
violations alongside the worst IR drop.
The workspace tests include a clean-room licence and provenance gate, plus
differential checks against `ngspice` and OpenROAD `report_power`.

## Why build this

Physical signoff needs deterministic power and rail-integrity answers that join [chronos](https://github.com/2AMLogic/chronos) Liberty timing/power tables, [wavequery](https://github.com/2AMLogic/wavequery) and [iapyx](https://github.com/2AMLogic/iapyx) switching activity, [pex](https://github.com/2AMLogic/pex) extracted parasitics, and [klayout-tools](https://github.com/2AMLogic/klayout-tools) PDN geometry. `power-ir` provides a from-scratch MIT Rust power, static/transient IR-drop, and Black's-law electromigration engine with bounded JSON hotspot diagnostics.

## The plan

1. **Licence gate and PDN resistive mesh solver.** Nodal conductance assembly over multi-layer metal straps, vias, voltage pads, and current taps with sparse Cholesky/CG DC IR-drop solve, differentially verified against `ngspice` resistive mesh benchmarks.
2. **Liberty `.lib` leakage, internal-energy, and switching power engine.** Evaluate cell leakage tables, 2-D `(slew, load)` internal energy tables, and `0.5 * C_load * V^2 * f` net switching power from `wavequery` toggle/duty summaries or vectorless propagation.
3. **Wire and via current-density and electromigration (EM) checker.** Compute segment DC/RMS/peak current densities against per-layer foundry limits and Black's-law temperature derating, emitting bounded JSON hotspot rankings for `klayout-tools`.
4. **Transient RLC / decap rail-droop solver.** Backward-Euler / TR-BDF2 time-stepping over distributed on-die decoupling capacitance and package RLC models driven by cycle-accurate switching current waveforms.
5. **LEF/DEF + SPEF PDN extraction bridge.** Ingest routed DEF `SPECIALNETS` power grids and cell instance locations directly into the IR/EM solver with deterministic JSON and text signoff reports.

## Checking a network

Run `cargo run -p power-ir -- check network.json` from the workspace root,
or omit the file to read one JSON object from standard input. This synthetic
example draws 125 mA through a wire and a two-cut via. The wire can carry
250 mA. The via can carry 62.5 mA, so the report identifies branch 1 at
about twice its limit and the command exits with code 1.

```json
{
  "nodes": ["source", "wire_end", "load"],
  "pads": [{"node": 0, "volts": 1.0}],
  "taps": [{"node": 2, "current_a": 0.125}],
  "branches": [
    {"from": 0, "to": 1, "resistance_ohm": 1.0,
     "em": {"layer": "M1", "geometry": {"cross_um": 2.0}}},
    {"from": 1, "to": 2, "resistance_ohm": 1.0,
     "em": {"layer": "V1", "geometry": {"n_cuts": 2}}}
  ],
  "check": {
    "supply_volts": 1.0, "operating_k": 300, "max_violations": 5,
    "layers": {
      "M1": {"basis": {"a_per_um2": {"thickness_um": 0.5}}, "dc": 0.25,
             "reference_k": 300, "activation_ev": 0.6, "exponent": 2},
      "V1": {"basis": "a_per_cut", "dc": 0.03125,
             "reference_k": 300, "activation_ev": 0.6, "exponent": 2}
    }
  }
}
```

Node references and branch indices are zero-based array positions. Pads are
ideal unless given a series `resistance_ohm`. Positive taps draw amperes.
Each branch needs its total resistance, its layer and exactly one geometry.
For a via array give the equivalent resistance of the whole array.

| Layer `basis` | Branch geometry | Limit in amperes at the reference temperature |
|---|---|---|
| `{"a_per_um2":{"thickness_um":0.5}}` | `cross_um` wire width in µm | A/µm² × width × thickness |
| `"ma_per_um"` | `cross_um` wire width in µm | mA/µm × width / 1000 |
| `"a_per_cut"` | `n_cuts` identical parallel cuts | A/cut × cut count, assuming equal sharing |

Layer names must be unique. Every layer requires a `dc` limit. Optional
`rms` and `peak` limits use the same units and apply only when the branch's
`em` object includes the corresponding `rms_a` or `peak_a` magnitude in
amperes. DC currents follow the solved voltages. When a branch is the only
feed to a region without pads, the checker uses the net tap current in that
region directly. On meshed paths, the checker resolves the branch current
to binary64 precision whenever it can affect a violation, the maximum ratio
or the hotspot list. If the numerical error bounds straddle a rounding
midpoint, the exact solve is confined to the connected free nodes between
fixed-voltage boundaries.

The checker combines each layer rate, its unit conversion, the branch
dimensions and the temperature factor before rounding the limit in amperes.
All limits use the fixed-lifetime Black factor
`exp(activation_ev / (exponent × k) × (1/operating_k − 1/reference_k))`,
with temperatures in kelvin, energy in eV and Boltzmann's constant in eV/K.
The factor is one at the reference temperature, smaller above it and larger
below it, without clamping. Dimensions, cut counts, limits, temperatures,
activation energy and exponent must be finite and positive.

The command writes one JSON report to stdout. Only EM determines `status`.
Equality passes. Exit 0 means `pass` and exit 1 means `fail`. Invalid input,
including an unknown layer or missing geometry, or a failed solve produces
a JSON `error` on stderr and exit 2.

- `worst_drop` is the node from `Model::ir_drop_report` with the largest
  signed drop from `supply_volts`. It includes the node index, name, voltage
  in volts, `drop_mv` and `drop_percent`. It is null for an empty network.
- `worst_em_ratio` is the maximum current magnitude divided by its adjusted
  limit, including passing branches. It is null when there are no branches.
- `total_violations` counts every exceeded branch/limit pair. `hotspots`
  lists up to `max_violations` in descending `ratio` order, breaking ties by
  `layer`, `branch_index`, then `statistic` (DC, RMS, peak). `truncated`
  indicates omissions. A zero cap preserves the verdict, count and maxima.
- The [`klt power` edge diagnostics](https://github.com/2AMLogic/klayout-tools/blob/main/docs/cli/power.md#em_verdict-phase-1c)
  supply the conventions for `kind` (`metal` or `via`), `layer`, `current_a`
  (magnitude), `current_limit_a` and `margin_a` (limit minus magnitude).
  This report identifies individual model branches and has its own bounded
  format.

## Correctness

Every module is tested against analytical and synthetic networks with known exact
answers and differentially checked against OpenROAD `psm` (BSD-3-Clause), OpenSTA `report_power` (run strictly as an external black-box binary), and `ngspice` DC/transient resistive-capacitive mesh sweeps — sharing zero
oracle source code.

## Licence

MIT. See [`LICENSE`](LICENSE) and [`CONTRIBUTING.md`](CONTRIBUTING.md).
