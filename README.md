# power-ir

Clean-room MIT Rust static/dynamic power analyzer, resistive/transient PDN IR-drop solver, and electromigration margin checker.

**Status: early implementation.** The Rust library includes a resistive DC PDN
solver with island detection, Liberty power-table parsing and interpolation,
gate-level power calculation with IEEE 1481 SPEF wire loads and `wq activity`
measurements, opt-in vectorless propagation through combinational logic,
flip-flops and latches,
bounded power reports, PDN current-tap export, switching-current load waveforms
derived from a power report for the transient solver, and JSON IR-drop reports.
A mapped, flattened structural Verilog module can be read into the power model
(`power_ir::verilog`), with the parser of the sibling
[chronos](https://github.com/2AMLogic/chronos) pinned by revision. In a powered
netlist, each instance's `pg_pin` connections are reported with their rail net,
apart from the signal model; power is not yet allocated per rail.
It also builds PDN models from strap and via geometry and solves transient rail droop with
decoupling capacitance and package RL.
The workspace tests include a clean-room licence and provenance gate, plus
differential checks against `ngspice`, OpenROAD `report_power` and OpenROAD
`psm` (`analyze_power_grid`, on self-authored grids).
The DC solve has also been timed on generated grids of about 10,000 to
1,000,000 nodes, and compared with `psm` at the 25,600 load terminals of a
generated grid of 77,120 nodes. The figures, hardware, reference version,
commands and the cases that do not converge are in
[`docs/pdn-scaling.md`](docs/pdn-scaling.md).
An opt-in script also compares gate power on a routed 1,103-instance SKY130 HD
block; the method, the result and the differences are in
[`docs/sky130-power.md`](docs/sky130-power.md).

## Why build this

Physical signoff needs deterministic power and rail-integrity answers that join [chronos](https://github.com/2AMLogic/chronos) Liberty timing/power tables, [wavequery](https://github.com/2AMLogic/wavequery) and [iapyx](https://github.com/2AMLogic/iapyx) switching activity, [pex](https://github.com/2AMLogic/pex) extracted parasitics, and [klayout-tools](https://github.com/2AMLogic/klayout-tools) PDN geometry. `power-ir` provides a from-scratch MIT Rust power, static/transient IR-drop, and Black's-law electromigration engine with bounded JSON hotspot diagnostics.

## The plan

1. **Licence gate and PDN resistive mesh solver.** Nodal conductance assembly over multi-layer metal straps, vias, voltage pads, and current taps with sparse Cholesky/CG DC IR-drop solve, differentially verified against `ngspice` resistive mesh benchmarks.
2. **Liberty `.lib` leakage, internal-energy, and switching power engine.** Evaluate cell leakage tables, 2-D `(slew, load)` internal energy tables, and `0.5 * C_load * V^2 * f` net switching power from `wavequery` toggle/duty summaries or vectorless propagation.
3. **Wire and via current-density and electromigration (EM) checker.** Compute segment DC/RMS/peak current densities against per-layer foundry limits and Black's-law temperature derating, emitting bounded JSON hotspot rankings for `klayout-tools`.
4. **Transient RLC / decap rail-droop solver.** Backward-Euler / TR-BDF2 time-stepping over distributed on-die decoupling capacitance and package RLC models driven by cycle-accurate switching current waveforms.
5. **LEF/DEF + SPEF PDN extraction bridge.** Ingest routed DEF `SPECIALNETS` power grids and cell instance locations directly into the IR/EM solver with deterministic JSON and text signoff reports.

## Correctness

Every module is tested against analytical and synthetic networks with known exact
answers and differentially checked against OpenROAD `psm` (BSD-3-Clause), OpenSTA `report_power` (run strictly as an external black-box binary), and `ngspice` DC/transient resistive-capacitive mesh sweeps — sharing zero
oracle source code.

## Licence

MIT. See [`LICENSE`](LICENSE) and [`CONTRIBUTING.md`](CONTRIBUTING.md).
