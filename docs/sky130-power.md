# Gate power on a routed SKY130 block against OpenROAD `report_power`

The first comparison of `power_ir::power` with an outside tool on a full PDK
library and a routed block with extracted wires. It is opt-in and outside CI:
`cargo test` needs no network, docker or OpenROAD, and no PDK file is
committed.

```sh
scripts/sky130-power.sh
```

The script needs docker, and network for the first run. It fetches the inputs
below, fails on any SHA-256 that differs, places, routes and extracts the
block, runs both tools, and writes `summary.md`, `instances.csv` (every
instance, component and model), `provenance.txt`, the Tcl and the logs to
`target/sky130-power/run/`. OpenROAD runs as a separate program only
([`CONTRIBUTING.md`](../CONTRIBUTING.md)).

## Result

No defect was found in the netlist, SPEF, table lookup, leakage or switching
arithmetic of `power-ir`: **0 instances are unexplained.** Leakage agrees on
every instance. Internal and switching power differ on almost every instance,
for two conventions and the slews each tool used.

The first run of this comparison also found a limitation of `power-ir`: it
shared the output arcs of a cell by toggle rate alone
([#79](https://github.com/2AMLogic/power-ir/issues/79)). That moved 652
instances and left the internal total 0.241 % from OpenROAD. `power-ir` now
weighs each arc by sensitisation too, and the figures below are of that model.

| Component | `power-ir` W | OpenROAD W | Difference of `power-ir` | Instances above threshold |
|---|---:|---:|---:|---:|
| leakage | 4.432462e-9 | 4.432461e-9 | +0.000 % | 0 |
| internal | 1.139103e-3 | 1.138170e-3 | +0.082 % | 1097 |
| switching | 5.150477e-4 | 5.255360e-4 | −1.996 % | 1093 |

The small difference of the internal total hides differences of up to 10 %
on single instances. With OpenROAD given `power-ir`'s slews the largest is
0.72 %.

**Threshold.** A value differs when it is more than 1e-12 W and more than 1e-5
relative from the other. OpenROAD computes in single precision.

### Causes

1102 of 1103 instances are above the threshold in some component. An instance
can have several causes; each is shown by changing one thing and seeing the
value move.

| Cause | Evidence | Instances |
|---|---|---:|
| Input slew | OpenROAD's own value moves when it is given the slews `power-ir` was given | 1097 |
| Pin capacitance convention | `power-ir` moves when each pin takes the larger of `rise_capacitance` and `fall_capacitance` | 1093 |
| Arc weighting (#79, resolved) | the replayed internal power moves with OpenROAD's duty factor | 0 |
| Unexplained | the replay still differs from OpenROAD at the same slews | 0 |

The component totals above use nominal pin loads, the default of
`power::analyze`. The comparison also runs `power::analyze_with_pin_capacitance` with
`PinCapacitance::MaxEdge` on the same library and netlist. The *replay* uses
those loads and independently recomputes internal power with OpenROAD's arc
weighting rule. At matched slews every instance and component agrees within
the threshold. The independent weighting step moves zero instances.

* **Input slew.** `power-ir` takes one slew per net. OpenROAD has one per pin
  and edge. The mapping is the mean of both edges over the receiver pins of
  the net (over its driver when nothing receives it), taken from a first
  OpenROAD run. A second run gets exactly those values through
  `set_assigned_transition`, so the two runs isolate the effect of the mapping.
* **Ideal clock.** OpenROAD reports 0.262710 ns on the `CLK` pins but reads
  their tables at zero transition, because the SDC's clock is ideal. The
  mapping gives `clk` a slew of 0. Passing the reported value would move the
  internal power of the 202 flip-flops.
* **Pin capacitance.** OpenROAD's switching power follows the maximum pin
  capacitance from `report_net`. The nominal switching total is 2.0 % lower.
  `MaxEdge` takes the larger declared edge of each receiver, uses a sole edge
  when present, and falls back to `capacitance` when both edges are absent.
  It adds those loads to the wire capacitance for switching power and
  internal-energy lookup. All the asymmetric pins in this block have a
  larger rise value. A separate two-cell run with `inv_1` driving
  `sky130_fd_sc_hd__dfxtp_1.D` observed the larger fall value. The captured
  and live tests in `power-ir/tests/power_openroad.rs` exercise that direction
  with a synthetic receiver.
* **Arc weighting.** With `sta::set_debug power 3` OpenROAD prints, per output
  arc, a duty and a weight. The weight follows the related pin's toggle rate
  times the duty: the probability that the output is sensitised to the pin,
  or 0.5 when the pin is not in the output's function (`CLK`, `RESET_B`,
  `SET_B`). `power-ir` uses the same rule (the
  `power` module documents its fallbacks). No internal-power group of the
  cells used here has a `when`, so conditional arcs are not exercised.

### Largest differences

From the first OpenROAD run. "Same slews" is OpenROAD given `power-ir`'s
slews. The program lists ten per component; five are shown here.

| Component | Instance | Cell | `power-ir` W | OpenROAD W | Same slews W | Causes |
|---|---|---|---:|---:|---:|---|
| internal | `_1876_` | `dfrtp_1` | 2.599734e-6 | 2.580965e-6 | 2.581180e-6 | slew, capacitance |
| internal | `_1843_` | `dfrtp_1` | 4.980738e-6 | 4.962166e-6 | 4.980642e-6 | slew, capacitance |
| internal | `_1849_` | `dfrtp_1` | 5.091551e-6 | 5.073861e-6 | 5.091451e-6 | slew, capacitance |
| internal | `_1845_` | `dfrtp_1` | 5.065745e-6 | 5.049178e-6 | 5.065649e-6 | slew, capacitance |
| internal | `_1847_` | `dfrtp_1` | 4.802844e-6 | 4.787297e-6 | 4.802767e-6 | slew, capacitance |
| switching | `_1876_` | `dfrtp_1` | 4.373705e-5 | 4.410408e-5 | 4.410408e-5 | slew, capacitance |
| switching | `_1685_` | `nand2_1` | 8.279266e-6 | 8.468239e-6 | 8.468239e-6 | slew, capacitance |
| switching | `_1639_` | `nand2_1` | 6.216072e-6 | 6.359691e-6 | 6.359691e-6 | slew, capacitance |
| switching | `_1700_` | `nand2_1` | 6.156602e-6 | 6.300221e-6 | 6.300221e-6 | slew, capacitance |
| switching | `_1268_` | `nor2_1` | 6.007610e-6 | 6.150241e-6 | 6.150241e-6 | slew, capacitance |

The causes column names every cause of the instance, not of the one component.

## Coverage

| | `power-ir` | OpenROAD |
|---|---:|---:|
| Instances linked and reported | 1103 | 1103 |
| Nets | 1180, of which 1143 have a cell pin | 1143 |

* All 1103 instances are matched; none is on one side only. Tap cells are not
  in the netlist.
* SPEF: `power-ir` annotates 1143 nets; no net of the file is unknown to it.
  The 37 unannotated nets (`_0001_[0..4]`, `prod_s2_q[0]`, `sum[0..14]` and
  `sum_ext[0..15]`) have no cell pin. OpenROAD reports one unannotated driver, `TIEOFF_one_/LO`, the
  unconnected output of the tie cell, and no partially unannotated one.
* `power-ir` diagnostics: none from `verilog::read`, `spef::parse` or
  `power::analyze`. Its Liberty reader skips the groups `operating_conditions`,
  `wire_load`, `normalized_driver_waveform`, `pg_pin`, `timing`, `ff`,
  `statetable`, `latch` and `test_cell`, all named, none omitted.
* OpenROAD warnings: `STA-0310`, activity cannot be set on clock ports. The
  clock port takes its activity from the clock, which is the value set on
  every clock pin.

## Inputs common to both tools

* **Netlist and SPEF.** The routed netlist and the OpenRCX SPEF of the run,
  with coupling capacitors at full value
  (`read_spef -coupling_reduction_factor 1.0`).
* **Activity.** Every net gets an explicit activity, set on every pin and
  input port: `clk` 2 toggles per 10 ns cycle; tie outputs none; any other net
  a rate of 0.02 to 0.50 per cycle and a static probability of 0.10 to 0.90,
  both from a hash of its name. No default or propagated activity is used. All
  4026 pins read back the value set, in both runs. The values are synthetic:
  they exercise the models and do not represent a workload.
* **Output load.** The SDC's 10 fF on each output port is not in the SPEF, so
  the comparison adds it to those nets' wire capacitance.
* **Supply.** 1.80 V.

## Versions, hardware and pinned files

Recorded on 2026-12-29 at revision `17aca81` (the commit that adds the
sensitisation weighting), in one run of about 5 minutes on an AWS dispatch
worker: Linux 7.0.0-1021-aws x86_64, Intel Xeon Platinum 8488C, 16 CPUs visible, rustc 1.100.0
(0ef1bc386 2026-11-09), release profile, host shared with other work.

* Image `openroad/orfs@sha256:bb7f31697fb8466ab61852fc796376cc16d9df38f762ccb733218b8a5e55824b`,
  OpenROAD `26Q3-1510-g6cb3f2b704`.
* Liberty and LEF from OpenROAD-flow-scripts
  `b5dceb3c08fd30c9a1c5c0587bc6a57e0392080a`, `flow/platforms/sky130hd/`.
* The block (1,102 mapped cells, plus one tie cell after routing), its SDC and
  its place-and-route Tcl from [chronos](https://github.com/2AMLogic/chronos)
  `34193992d44b177ac106aab495f6eadc0e30d2b7`,
  `chronos-harness/probes/sky130/`.

| File | SHA-256 |
|---|---|
| `sky130_fd_sc_hd__tt_025C_1v80.lib` | `ec0e1067a35c8bf20b11e58d1e8ac53326067e4dac84a125cc1b917a3518d0d9` |
| `sky130_fd_sc_hd.tlef` | `fc5585b2618123f0f660082307f1be920491d2d0d35c50e90459db09d145c1c1` |
| `sky130_fd_sc_hd_merged.lef` | `31fb89ed453fc41c4a5f95c1cbdc59ae2605e7971d6c2f7796029554d0eb2c72` |
| `sky130_block_netlist.v` | `a67a34bdf813d5d19f1151e07adfa45fb8c2d39b6c9895dbc0f4bcd372c6ae82` |
| `sky130_block.sdc` | `ebd8f259da04d7ced7cb98b335c8df25bbde2e79e83938b579fc9eb8d97c4b94` |
| `route.tcl` | `6b7869fa5ec73eacc92ff9fe908d4334c39c1e1cd105bf9ce18731f9d4dc495b` |
| `netlist.tcl` | `0f0a82434b277199818b3c04d9710b250d3301a6885cced877856c8feb3cf1bb` |
| `routed.v` (generated) | `cf9de349953d9b9080354be429a1bb9301a55e413d7ceccc9d6bb0b64cab2a34` |
| `routed.spef` without its `*DATE` line (generated) | `6697abfeb29f31c1494b30be301735045d2468ca328516f87f19482979ca0b3b` |

Place-and-route uses the platform files inside the image; the fetched LEF files
are what the power run links against.

## Limits

One block, one corner (`tt_025C_1v80`), synthetic activity, and a netlist with
no buffering or clock tree, so the reset net's slew is far outside the tables
and is extrapolated by both tools. The result says nothing about the absolute
accuracy of either tool against silicon or SPICE.
