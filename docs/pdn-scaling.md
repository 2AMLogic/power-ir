# DC solver scaling and a large `psm` comparison

Measured on 2026-12-29 at commit `98d36c8`. The solver is the
Jacobi-preconditioned conjugate gradient of `power_ir::pdn` with
`SolveOptions::default()`: relative residual tolerance `1e-12`, 10,000
iterations.

## Setup

- **CPU:** Intel Xeon Platinum 8488C, 16 virtual CPUs, x86-64 Linux, 30 GiB.
- **Host load:** the machine was shared and heavily oversubscribed, with a
  one-minute load average between 40 and 74. The solver is single threaded.
  Times are what this run took under that load, not the best the hardware can
  do, and they vary from run to run. Iterations and residuals do not.
- **Build:** release profile, `rustc 1.101.0`.
- **Grid:** `power-ir/tests/common/grid.rs`. `n` M1 rails cross `n` M2 straps
  at a 10 um pitch, all 1 um wide (0.4 and 0.2 ohm per square), with a 0.5 ohm
  via and a load at every crossing and ideal 1.1 V pads on M2. Loads vary by a
  fixed pattern from half to one and a half times the mean. The extracted
  network has `2n^2 + 2n` nodes.

## Command

```sh
cargo run --release -p power-ir --example pdn_grid -- bench STRAPS PITCH OFFSET MEAN_UA
```

Pads sit on the crossings whose two indices are both among `OFFSET`,
`OFFSET + PITCH`, ... below `STRAPS`. `PITCH` is in crossings of 10 um, so a
pitch of 16 is a pad every 160 um. `MEAN_UA` is the mean load in microamperes.
Each run prints one JSON object. Run one case per process, so that the peak
memory belongs to that case.

## Results

Build time covers generating the geometry, `Geometry::build` and adding pads
and loads. Solve time covers `Model::solve`. Peak memory is the process's
`VmHWM`, which includes the input geometry. The residual is
`||i - G v|| / ||i||`.

| arguments | nodes | pads | worst drop | build | solve | peak memory | iterations | residual |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `71 16 8 20` | 10,224 | 16 | 20 mV | 0.047 s | 0.20 s | 10 MiB | 792 | 9.5e-13 |
| `224 16 8 20` | 100,800 | 196 | 9.3 mV | 0.45 s | 2.7 s | 75 MiB | 766 | 9.6e-13 |
| `708 16 8 20` | 1,003,944 | 1,936 | 14 mV | 5.7 s | 38 s | 773 MiB | 876 | 9.5e-13 |
| `71 71 0 2` | 10,224 | 1, corner | 81 mV | 0.034 s | 0.38 s | 10 MiB | 980 | 9.5e-13 |
| `224 224 0 0.2` | 100,800 | 1, corner | 101 mV | 0.42 s | 6.9 s | 75 MiB | 2,975 | 7.3e-13 |
| `708 708 0 0.02` | 1,003,944 | 1, corner | 122 mV | 4.8 s | 372 s | 764 MiB | 9,263 | 7.0e-13 |
| `708 708 354 0.02` | 1,003,944 | 1, centre | 34 mV | 8.4 s | 401 s | 764 MiB | 8,581 | 6.7e-13 |

The single-pad rows use a smaller load as the grid grows, to keep the drop a
fraction of the supply.

Iterations depend far more on pad spacing than on size. With a pad every 160 um
they stay below 900 up to a million nodes. With one pad they grow with the
grid, and **at a million nodes they use 86 to 93 percent of the default
budget**. A somewhat larger or less regular grid with very few pads should be
expected to need a larger `max_iterations`.

## Cases that do not converge

| arguments | nodes | pads | iterations | residual reached / required | solve |
| --- | --- | --- | --- | --- | --- |
| `708 708 0 20` | 1,003,944 | 1, corner | 10,000 | 1.4e-9 / 5.9e-12 A | 477 s |
| `708 708 354 20` | 1,003,944 | 1, centre | 10,000 | 1.4e-11 / 2.3e-12 A | 615 s |

These are the two single-pad million-node grids above with 1,000 times the
load. One pad then feeds about 20 A, and because the network is linear the
worst drop is 1,000 times that of the converging runs: 122 V with the corner pad
and 34 V with the centre pad, on a 1.1 V supply. No real design has such a
drop. The matrix is the same as in the converging runs.

The tolerance also appears to be out of reach of `f64` for these two.
Neighbouring numbers near 120 V are `1.4e-14` V apart, and a node's
conductances add up to about 3 S, so rounding the voltages alone leaves about
`4e-14` A at a node, or `4e-11` A in the norm over a million nodes, against
`5.9e-12` A required. With the centre pad, near 34 V, the same estimate is
about `2e-11` A against `2.3e-12` A. These are estimates, not measured limits.
The corner run had also not come down to its estimate when the budget ran out.

## No stronger preconditioner

None was added. Every recorded case with a physically plausible load converges
within the default options, at the iteration counts above. For the two that do
not, the tolerance is too tight for voltages of that size, which a
preconditioner does not change.

## Comparison with OpenROAD `psm`

```sh
cargo run --release -p power-ir --example pdn_grid -- psm 160 16 8 20
```

- **Program:** OpenROAD `26Q3-1510-g6cb3f2b704`, `analyze_power_grid`, run as
  an outside program as `openroad -no_init -exit pdn.tcl`. The example writes
  the LEF, DEF, source file and Tcl from the same grid and needs `openroad` on
  `PATH`.
- **Grid:** 160 rails and straps, 100 ideal pads, 25,600 loads, mean 20 uA.
  Each load is behind the 1 mohm resistor that `psm` puts in front of an
  instance pin, so the `power-ir` model has 77,120 nodes. The run checks that
  `psm` left every source where it was asked for.
- **Compared:** the voltage of all 25,600 load terminals, one on every M1
  crossing. This is every node whose voltage both tools report.
- **Not compared:** the M1 and M2 grid nodes themselves and the strap ends,
  which the `psm` voltage file does not list (`psm` also cuts M2 into more
  nodes than `power-ir` has), and branch and pad currents.
- **Tolerance:** `1e-6` V. `psm` prints six decimals, a rounding of up to
  `5e-7` V.

| difference over the 25,600 terminals | volts |
| --- | --- |
| maximum | 5.24e-7 |
| 99th percentile | 5.14e-7 |
| 90th percentile | 4.50e-7 |
| median | 2.48e-7 |
| mean | 2.49e-7 |
| terminals over the tolerance | 0 |

The worst terminal drop is 9.304781 mV in `power-ir` and 9.305000 mV in `psm`,
a difference of 2.2e-7 V. The differences are what six-decimal printing alone
would give.

`power-ir` took 2,439 iterations on this model, against about 800 for similar
grids without the pin resistors. Their 1,000 S conductance raises the rounding
floor of the residual to near the tolerance.

`psm` ran for 6.4 s of wall time, which includes reading the files and writing
the netlist, so it is not a solver time and is not compared with the times
above.

## Test

`power-ir/tests/pdn_grid.rs` runs under `cargo test --workspace`. It solves two
10,224-node grids and checks convergence, the current balance computed from
the model, and bit-identical voltages from a second build and solve.
