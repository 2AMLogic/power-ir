# Wavequery activity captures

The JSON files are the output of `wq activity` at Wavequery commit
`fb98c7ad485105f0af529f94d25281ce5aed247f`. The VCD and Verilog inputs
were written for these tests. To build the producer in a Wavequery checkout:

```sh
git checkout fb98c7ad485105f0af529f94d25281ce5aed247f
cargo build --locked --bin wq
```

With that `wq` on `PATH`, run in a scratch copy of this fixture directory:

```sh
wq activity activity.vcd --scope tb.dut --start 1 --end 11 > activity.json
wq activity activity.vcd --scope tb.dut --start 1 --end 11 --limit 1 > limited.json
iverilog -o inputs-sim inputs.v
vvp inputs-sim -fst
wq activity inputs.fst --scope top --start 0 --end 400 > inputs.json
iverilog -o scopes-sim scopes.v
vvp scopes-sim -fst
wq activity scopes.fst --scope top > scopes.json
```

Both FST files were recorded with Icarus Verilog 13.0. Over the 400 ns window
in `inputs.fst`, `in_a`, `in_b` and `in_c` complete 4, 7 and 12 pulses and
spend 120, 320 and 180 ns high.
These are the rates and duties of the committed OpenROAD propagation run.

In `scopes.fst`, declaration 0 is the quiet flag under `dut` and its child
`shadow`. Declaration 1 is the flag under the single instance `\dut.shadow`
and rises twice in 4 ns. Both display as `top.dut.shadow.flag`. Declaration 2
is the separate observer flag.
