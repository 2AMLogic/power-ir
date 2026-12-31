# Work Log

Chronological record of completed work in this repository, maintained by the Guide role.

Entries are grouped by date, newest first. Each entry references the merged PR or closed issue.

<!-- Maintained automatically by the Guide triage agent. Manual edits are fine but may be overwritten. -->

## Archives

## Entries

### 2026-12-31

- **PR #93**: Serialize the power summary with serde_json
- **PR #92**: Share the ngspice launcher across PDN differential tests
- **Issue #83** (closed): Simplify: serialize the power summary with serde_json instead of a hand-written JSON encoder
- **Issue #90** (closed): Share the ngspice launcher across PDN differential tests

### 2026-12-29

- **Issue #85** (closed): Parse Liberty pin rise_capacitance and fall_capacitance and add a max-edge load option
- **PR #88**: Support max-edge Liberty receiver loads in power analysis
- **Issue #86** (closed): Parse Liberty cell pg_pin groups and accept power/ground connections in power_ir::verilog::read
- **PR #87**: Read Liberty pg_pin groups and bind powered-netlist PG connections to rails
- **Issue #77** (closed): Benchmark the IR-drop solver on large grids and check one against OpenROAD psm
- **PR #84**: Benchmark the IR-drop solver on large grids and check one against OpenROAD psm
- **Issue #79** (closed): Weigh internal-power arcs by output sensitisation, not toggle rate alone
- **PR #82**: fix(power): weigh internal-power arcs by output sensitisation
- **Issue #76** (closed): Carry estimated activity through flip-flops and latches
- **PR #81**: Estimate activity through flip-flops and latches
- **Issue #75** (closed): Compare the power of a real SKY130 block with OpenROAD report_power
- **PR #80**: Compare the power of a routed SKY130 block with OpenROAD report_power
- **Issue #78** (closed): Support sequential and dual-output cell internal-power lookup (related_output_pin, equal_or_opposite_output, and 3-D power LUTs) with OpenROAD report_power validation
- **Issue #71** (closed): Turn gate-level power into switching-current waveforms for the transient droop solver
- **PR #74**: feat(power): turn gate-level power into switching-current waveforms
- **Issue #70** (closed): Read a mapped Verilog netlist into the gate-power model
- **PR #73**: Read a mapped Verilog netlist into the gate-power model
- **Issue #60** (closed): Collect IR-drop ranking keys and node records together
- **PR #72**: Collect IR-drop ranking keys and node records together
- **Issue #67** (closed): Add OpenROAD psm (analyze_power_grid) differential validation suite for pdn::geometry and pdn::Model::solve
- **PR #69**: test(pdn): OpenROAD psm differential for pdn::geometry and Model::solve
- **Issue #66** (closed): Add wavequery wq-activity JSON switching-activity adapter and hierarchical netlist annotator
- **PR #68**: Annotate power netlists from Wavequery activity summaries
- **Issue #61** (closed): Propagate vectorless static probabilities and transition rates across combinational gate netlists
- **Issue #62** (closed): Add IEEE 1481 SPEF parasitic capacitance reader for gate-level switching and internal power
- **PR #64**: feat: read IEEE 1481 SPEF net parasitics and annotate power netlists

### 2026-12-28

- **PR #63**: Propagate vectorless activity across combinational gate netlists

### 2026-12-27

- **Issue #56** (closed): Remove the per-row merge buffer from PDN sparse matrix assembly
- **PR #58**: refactor(pdn): write CSR rows directly without a per-row merge buffer

### 2026-12-26

- **Issue #41** (closed): Replace the hand-written JSON parser in power-ir-wasm with serde_json (deeply nested input aborts the runner)
- **PR #53**: fix: parse workbench requests with serde_json to bound nesting depth
- **Issue #38** (closed): Add a transient rail-droop solver with decoupling capacitance and package RL to the PDN model
- **PR #52**: feat: add transient rail-droop solver with decap and package RL
- **Issue #39** (closed): Build a PDN model from strap and via geometry, with instance locations mapped to nodes
- **PR #49**: feat: build PDN models from strap and via geometry

### 2026-12-25

- **Issue #40** (closed): Compare gate-level power with OpenSTA report_power as a black-box oracle
- **PR #48**: test: compare gate-level power with OpenROAD report_power
- **PR #46**: test: flag paraphrased copyleft grants and source-copy verbs in the licence gate
- **Issue #18** (closed): Licence gate misses paraphrased copyleft grants and non-verbatim source-copy verbs
- **PR #43**: refactor: share one PDN dense reference and network fixtures across the tests
- **PR #12**: test: add clean-room licence and provenance gate
- **Issue #29** (closed): Unify the duplicated PDN dense reference and compensated-sum helpers
- **Issue #4** (closed): CI clean-room licence and provenance gate
- **Issue #1** (closed): CI clean-room licence gate and multi-layer PDN resistive mesh DC IR-drop solver vs ngspice
- **PR #17**: feat: add JSON IR-drop report with ngspice differential test
- **Issue #6** (closed): PDN IR-drop JSON summary and ngspice .op differential test

### 2026-12-24

- **PR #37**: refactor: write the workbench pdn object once for every solve outcome
- **Issue #36** (closed): Write the workbench response's pdn object once instead of once per solve outcome

### 2026-12-22

- **PR #33**: fix: apportion internal power across matching Liberty arcs
- **PR #34**: feat: support Liberty Boolean operators in power conditions
- **Issue #31** (closed): Gate power analysis rejects every multi-input cell whose output arcs can overlap, including NAND2 in sky130 and gf180mcu
- **Issue #32** (closed): Accept the Liberty AND, OR, NOT and XOR spellings `*`, `+`, `'`, `^` and blank in `when` conditions
- **PR #27**: feat: recover per-pad and per-branch currents from a DC solution
- **Issue #26** (closed): Recover per-pad and per-branch currents from a DC solution, with conservation and power-balance checks
- **PR #24**: Bump Repo Skills 0.29.28 -> 0.29.29

### 2026-12-21

- **PR #25**: docs: write the roadmap

### 2026-12-20

- **Issue #2** (closed): Liberty (.lib) cell leakage, 2-D internal energy, and net switching power engine
- **Issue #10** (closed): Bounded deterministic gate-power JSON reports and PDN current-tap export
- **PR #22**: feat: add deterministic gate-power JSON summary and PDN current taps
- **Issue #9** (closed): Compute gate-level leakage, internal and net switching power
- **PR #21**: feat: compute gate-level leakage, internal and switching power
- **PR #19**: feat: interpolate Liberty power tables at a slew and load
- **Issue #8** (closed): Evaluate Liberty 1-D and 2-D internal-energy lookup tables
- **PR #15**: feat: add Liberty power reader with SI-normalized tables
- **Issue #7** (closed): Parse Liberty cell power data into normalized SI tables
- **PR #14**: feat: add resistive PDN mesh DC solver with island detection
- **Issue #5** (closed): Multi-layer PDN resistive mesh DC IR-drop solver with island detection
