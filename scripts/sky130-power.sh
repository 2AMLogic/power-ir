#!/usr/bin/env bash
# Compares power-ir with OpenROAD report_power on a routed SKY130 HD block
# (docs/sky130-power.md). Opt-in, outside CI: needs docker, and network for
# the first run.
#
#   scripts/sky130-power.sh
#
# Fetches the pinned inputs, checks every SHA-256, places, routes and extracts
# the block in a pinned OpenROAD image, then runs both tools on that netlist
# and SPEF. Everything is written under target/; nothing fetched is committed.
# The comparison runs nominal and max-edge receiver loads at matched slews
# and checks the arc weights independently.
# OpenROAD runs as a separate program; nothing of it is linked or vendored.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT"

IMAGE="openroad/orfs@sha256:bb7f31697fb8466ab61852fc796376cc16d9df38f762ccb733218b8a5e55824b"
OPENROAD=/OpenROAD-flow-scripts/tools/install/OpenROAD/bin/openroad

# The library and LEF files, at the revision the sibling chronos pins them.
PLATFORM="https://raw.githubusercontent.com/The-OpenROAD-Project/OpenROAD-flow-scripts/b5dceb3c08fd30c9a1c5c0587bc6a57e0392080a/flow/platforms/sky130hd"
# The block, its constraints and its place-and-route scripts (MIT).
BLOCK="https://raw.githubusercontent.com/2AMLogic/chronos/34193992d44b177ac106aab495f6eadc0e30d2b7/chronos-harness/probes/sky130"
TOP=chronos_sky130_block
LIB=sky130_fd_sc_hd__tt_025C_1v80.lib

PDK_DIR="$ROOT/target/pdk"
IN="$ROOT/target/sky130-power"
OUT="$IN/run"

command -v docker >/dev/null || { echo "INCOMPLETE: docker is needed" >&2; exit 1; }
mkdir -p "$PDK_DIR" "$OUT"

# The download in progress, removed however the script ends.
part=""
trap '[[ -z "$part" ]] || rm -f "$part"' EXIT

# fetch <directory> <url> <sha256>: downloads the file when absent and fails
# unless its hash is the stated one.
fetch() {
    local file sha="$3" got
    file="$1/${2##*/}"
    if [[ ! -f "$file" ]]; then
        part="$(mktemp "$file.part.XXXXXX")"
        curl -fsSL --max-time 600 -o "$part" "$2"
        got="$(sha256sum "$part" | cut -d' ' -f1)"
        if [[ "$got" != "$sha" ]]; then
            echo "sha256 mismatch for ${2##*/}: expected $sha, got $got" >&2
            exit 1
        fi
        chmod 644 "$part"
        mv -f "$part" "$file"
        part=""
    fi
    got="$(sha256sum "$file" | cut -d' ' -f1)"
    if [[ "$got" != "$sha" ]]; then
        echo "sha256 mismatch for $file: expected $sha, got $got (remove it to fetch again)" >&2
        exit 1
    fi
    echo "ok ${file##*/} $got"
}

fetch "$PDK_DIR" "$PLATFORM/lib/$LIB" ec0e1067a35c8bf20b11e58d1e8ac53326067e4dac84a125cc1b917a3518d0d9
fetch "$PDK_DIR" "$PLATFORM/lef/sky130_fd_sc_hd.tlef" fc5585b2618123f0f660082307f1be920491d2d0d35c50e90459db09d145c1c1
fetch "$PDK_DIR" "$PLATFORM/lef/sky130_fd_sc_hd_merged.lef" 31fb89ed453fc41c4a5f95c1cbdc59ae2605e7971d6c2f7796029554d0eb2c72
fetch "$IN" "$BLOCK/sky130_block_netlist.v" a67a34bdf813d5d19f1151e07adfa45fb8c2d39b6c9895dbc0f4bcd372c6ae82
fetch "$IN" "$BLOCK/sky130_block.sdc" ebd8f259da04d7ced7cb98b335c8df25bbde2e79e83938b579fc9eb8d97c4b94
fetch "$IN" "$BLOCK/route.tcl" 6b7869fa5ec73eacc92ff9fe908d4334c39c1e1cd105bf9ce18731f9d4dc495b
fetch "$IN" "$BLOCK/netlist.tcl" 0f0a82434b277199818b3c04d9710b250d3301a6885cced877856c8feb3cf1bb

# `openroad` of the image, with this repository mounted where it is.
WRAPPER="$IN/openroad"
cat >"$WRAPPER" <<EOF
#!/bin/sh
exec docker run --rm --user $(id -u):$(id -g) -e HOME=/tmp -e PROBE_DIR="$IN" -e OUT_DIR="$IN" \\
    -v "$ROOT:$ROOT" -w "\$PWD" $IMAGE $OPENROAD "\$@"
EOF
chmod +x "$WRAPPER"

rm -f "$IN"/routed.{def,v,spef}
if ! (cd "$IN" && "$WRAPPER" -no_init -no_splash -exit route.tcl >pnr.log 2>&1 \
    && "$WRAPPER" -no_init -no_splash -exit netlist.tcl >netlist.log 2>&1) \
    || [[ ! -s "$IN/routed.v" || ! -s "$IN/routed.spef" ]]; then
    echo "INCOMPLETE: place-and-route or extraction failed, see $IN/pnr.log and netlist.log" >&2
    exit 1
fi

export CARGO_TARGET_DIR="$ROOT/target"
cargo build --release -q -j2 -p power-ir --example sky130_power

{
    echo "image: $IMAGE"
    echo "openroad: $("$WRAPPER" -version)"
    echo "host: $(uname -srm), $(grep -m1 'model name' /proc/cpuinfo | cut -d: -f2 | sed 's/^ //'), $(nproc) cpus"
    echo "rustc: $(rustc --version), release profile"
    echo "commit: $(git rev-parse HEAD)$(git diff --quiet HEAD || echo ' (modified)')"
    echo "sha256:"
    (cd "$IN" && sha256sum routed.v)
    echo "$(grep -v '^\*DATE' "$IN/routed.spef" | sha256sum | cut -d' ' -f1)  routed.spef without its *DATE line"
} | tee "$OUT/provenance.txt"

"$ROOT/target/release/examples/sky130_power" \
    --lib "$PDK_DIR/$LIB" \
    --lef "$PDK_DIR/sky130_fd_sc_hd.tlef" \
    --lef "$PDK_DIR/sky130_fd_sc_hd_merged.lef" \
    --netlist "$IN/routed.v" \
    --spef "$IN/routed.spef" \
    --sdc "$IN/sky130_block.sdc" \
    --top "$TOP" \
    --openroad "$WRAPPER" \
    --out "$OUT"
