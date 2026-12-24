/* power-ir.2amlogic.com interactive Liberty gate-power & resistive PDN IR-drop workbench.
 * Drives power_ir_wasm.wasm (wasm32-wasip1) inside workbench-worker.js via RFC 8259 JSON
 * over stdin/stdout and renders multi-layer PDN heatmaps, branch currents, island
 * diagnostics, and hierarchical gate-level Liberty power tables.
 */
"use strict";

const CMOS28_LIBERTY = `/* cmos28_block_cells.lib
 * Synthetic 28nm block-level Liberty power library (1 ps, 1 V, 1 pF, 1 uW).
 * Internal energy scale = capacitive_load_unit * voltage_unit^2 = 1 pF * (1 V)^2 = 1 pJ.
 * Clean-room MIT fixture authored from scratch for power-ir.
 */
library ( "cmos28_block_cells" ) {
  time_unit : "1ps";
  voltage_unit : "1V";
  capacitive_load_unit ( 1.0, pf );
  leakage_power_unit : "1uW";
  nom_voltage : 0.90;
  default_cell_leakage_power : 25.0;

  power_lut_template ( energy_3x3 ) {
    variable_1 : input_transition_time;
    variable_2 : total_output_net_capacitance;
    index_1 ( "15.0, 45.0, 110.0" );
    index_2 ( "0.40, 1.80, 5.20" );
  }

  power_lut_template ( ck_slew_1d ) {
    variable_1 : input_transition_time;
    index_1 ( "15.0, 45.0, 110.0" );
  }

  /* 32-bit inverter stage with state-dependent leakage */
  cell ( INV_BANK_X4 ) {
    cell_leakage_power : 38.0;
    leakage_power () { when : "A";  value : 52.0; }
    leakage_power () { when : "!A"; value : 26.0; }
    pin ( A ) {
      capacitance : 0.45;
    }
    pin ( ZN ) {
      capacitance : 0.0;
      internal_power () {
        related_pin : "A";
        rise_power ( energy_3x3 ) {
          values ( "0.14, 0.28, 0.54", "0.19, 0.35, 0.64", "0.26, 0.45, 0.78" );
        }
        fall_power ( energy_3x3 ) {
          values ( "0.12, 0.25, 0.50", "0.17, 0.32, 0.60", "0.24, 0.42, 0.74" );
        }
      }
    }
  }

  /* 32-bit arithmetic logic slice */
  cell ( ALU_SLICE_X8 ) {
    cell_leakage_power : 95.0;
    leakage_power () { when : "A & B";   value : 145.0; }
    leakage_power () { when : "!A & !B"; value : 58.0; }
    pin ( A ) { capacitance : 0.65; }
    pin ( B ) { capacitance : 0.65; }
    pin ( Z ) {
      capacitance : 0.0;
      internal_power () {
        related_pin : "A";
        rise_power ( energy_3x3 ) {
          values ( "0.28, 0.52, 0.96", "0.36, 0.64, 1.12", "0.48, 0.78, 1.32" );
        }
        fall_power ( energy_3x3 ) {
          values ( "0.26, 0.48, 0.90", "0.33, 0.60, 1.06", "0.44, 0.74, 1.25" );
        }
      }
      internal_power () {
        related_pin : "B";
        rise_power ( energy_3x3 ) {
          values ( "0.27, 0.50, 0.94", "0.35, 0.62, 1.10", "0.46, 0.76, 1.28" );
        }
        fall_power ( energy_3x3 ) {
          values ( "0.25, 0.46, 0.88", "0.32, 0.58, 1.02", "0.42, 0.72, 1.22" );
        }
      }
    }
  }

  /* 32-bit parity / tag XOR slice */
  cell ( XOR_TAG_X4 ) {
    cell_leakage_power : 64.0;
    leakage_power () { when : "A ^ B"; value : 92.0; }
    pin ( A ) { capacitance : 0.55; }
    pin ( B ) { capacitance : 0.55; }
    pin ( Z ) {
      capacitance : 0.0;
      internal_power () {
        related_pin : "A";
        rise_power ( energy_3x3 ) {
          values ( "0.20, 0.38, 0.72", "0.26, 0.46, 0.84", "0.35, 0.58, 1.00" );
        }
        fall_power ( energy_3x3 ) {
          values ( "0.18, 0.35, 0.68", "0.24, 0.43, 0.80", "0.32, 0.54, 0.95" );
        }
      }
      internal_power () {
        related_pin : "B";
        rise_power ( energy_3x3 ) {
          values ( "0.20, 0.38, 0.72", "0.26, 0.46, 0.84", "0.35, 0.58, 1.00" );
        }
        fall_power ( energy_3x3 ) {
          values ( "0.18, 0.35, 0.68", "0.24, 0.43, 0.80", "0.32, 0.54, 0.95" );
        }
      }
    }
  }

  /* 16x16 Carry-Save Multiplier-Accumulator Tile */
  cell ( MAC_CSA_TILE ) {
    cell_leakage_power : 220.0;
    leakage_power () { when : "A & B";   value : 340.0; }
    leakage_power () { when : "!A & !B"; value : 140.0; }
    pin ( A )   { capacitance : 1.15; }
    pin ( B )   { capacitance : 1.15; }
    pin ( ACC ) { capacitance : 0.95; }
    pin ( SUM ) {
      capacitance : 0.0;
      internal_power () {
        related_pin : "A";
        rise_power ( energy_3x3 ) {
          values ( "0.58, 0.96, 1.62", "0.70, 1.14, 1.85", "0.88, 1.38, 2.15" );
        }
        fall_power ( energy_3x3 ) {
          values ( "0.54, 0.90, 1.54", "0.66, 1.08, 1.76", "0.82, 1.30, 2.05" );
        }
      }
      internal_power () {
        related_pin : "B";
        rise_power ( energy_3x3 ) {
          values ( "0.56, 0.94, 1.58", "0.68, 1.10, 1.80", "0.85, 1.34, 2.10" );
        }
        fall_power ( energy_3x3 ) {
          values ( "0.52, 0.88, 1.50", "0.64, 1.04, 1.72", "0.80, 1.26, 2.00" );
        }
      }
    }
    pin ( CARRY ) {
      capacitance : 0.0;
      internal_power () {
        related_pin : "ACC";
        rise_power ( energy_3x3 ) {
          values ( "0.42, 0.72, 1.24", "0.52, 0.85, 1.42", "0.66, 1.02, 1.65" );
        }
        fall_power ( energy_3x3 ) {
          values ( "0.40, 0.68, 1.18", "0.49, 0.80, 1.35", "0.62, 0.96, 1.58" );
        }
      }
    }
  }

  /* 32-bit edge-triggered flip-flop bank */
  cell ( REG_BANK32 ) {
    cell_leakage_power : 115.0;
    pin ( CK ) {
      capacitance : 0.95;
      internal_power () {
        rise_power ( ck_slew_1d ) { values ( "0.14, 0.18, 0.24" ); }
        fall_power ( ck_slew_1d ) { values ( "0.12, 0.16, 0.22" ); }
      }
    }
    pin ( D ) {
      capacitance : 0.50;
    }
    pin ( Q ) {
      capacitance : 0.0;
      internal_power () {
        related_pin : "CK";
        rise_power ( energy_3x3 ) {
          values ( "0.24, 0.44, 0.80", "0.30, 0.52, 0.92", "0.40, 0.65, 1.08" );
        }
        fall_power ( energy_3x3 ) {
          values ( "0.22, 0.42, 0.76", "0.28, 0.50, 0.88", "0.38, 0.62, 1.04" );
        }
      }
    }
  }

  /* Standard-Vt clock spine rib buffer */
  cell ( CLK_SPINE_X16 ) {
    cell_leakage_power : 180.0;
    pin ( A ) { capacitance : 0.90; }
    pin ( Z ) {
      capacitance : 0.0;
      internal_power () {
        related_pin : "A";
        rise_power ( energy_3x3 ) {
          values ( "0.42, 0.74, 1.28", "0.52, 0.88, 1.46", "0.66, 1.06, 1.72" );
        }
        fall_power ( energy_3x3 ) {
          values ( "0.40, 0.70, 1.22", "0.49, 0.84, 1.40", "0.62, 1.00, 1.65" );
        }
      }
    }
  }

  /* Ultra-Low-Vt (ULVT) high-speed clock spine buffer (high static leakage) */
  cell ( CLK_SPINE_ULVT_X24 ) {
    cell_leakage_power : 1580.0;
    leakage_power () { when : "A";  value : 1960.0; }
    leakage_power () { when : "!A"; value : 1220.0; }
    pin ( A ) { capacitance : 1.25; }
    pin ( Z ) {
      capacitance : 0.0;
      internal_power () {
        related_pin : "A";
        rise_power ( energy_3x3 ) {
          values ( "0.55, 0.92, 1.56", "0.68, 1.08, 1.78", "0.85, 1.30, 2.08" );
        }
        fall_power ( energy_3x3 ) {
          values ( "0.52, 0.88, 1.48", "0.64, 1.02, 1.70", "0.80, 1.24, 1.98" );
        }
      }
    }
  }
}
`;

function buildMesh4x4(opts) {
  const m5R = opts.m5ResistanceOhm;
  const m4R = opts.m4ResistanceOhm;
  const viaR = opts.viaResistanceOhm;
  const omitVias = new Set(opts.omitVias || []);
  const omitM4Links = new Set(opts.omitM4Links || []);

  const nodes = [];
  const pitch = 100.0;
  for (let row = 0; row < 4; row++) {
    for (let col = 0; col < 4; col++) {
      nodes.push({
        name: `m5_${col}_${row}`,
        layer: "M5",
        x: col * pitch,
        y: row * pitch
      });
    }
  }
  for (let row = 0; row < 4; row++) {
    for (let col = 0; col < 4; col++) {
      nodes.push({
        name: `m4_${col}_${row}`,
        layer: "M4",
        x: col * pitch,
        y: row * pitch
      });
    }
  }

  const branches = [];
  // M5 vertical global power straps (along y within each column) plus top/bottom M5 ring ties.
  for (let col = 0; col < 4; col++) {
    for (let row = 0; row < 3; row++) {
      branches.push({
        a: `m5_${col}_${row}`,
        b: `m5_${col}_${row + 1}`,
        resistance_ohm: m5R,
        kind: "segment",
        layer: "M5"
      });
    }
  }
  if (opts.m5RingOhm) {
    for (const row of [0, 3]) {
      for (let col = 0; col < 3; col++) {
        branches.push({
          a: `m5_${col}_${row}`,
          b: `m5_${col + 1}_${row}`,
          resistance_ohm: opts.m5RingOhm,
          kind: "segment",
          layer: "M5"
        });
      }
    }
  }

  // M4 horizontal standard-cell rails (along x within each row).
  for (let row = 0; row < 4; row++) {
    for (let col = 0; col < 3; col++) {
      const key = `${col}_${row}->${col + 1}_${row}`;
      if (omitM4Links.has(key)) continue;
      branches.push({
        a: `m4_${col}_${row}`,
        b: `m4_${col + 1}_${row}`,
        resistance_ohm: m4R,
        kind: "segment",
        layer: "M4"
      });
    }
  }

  // VIA45 inter-layer connections at (col, row) intersections.
  for (let row = 0; row < 4; row++) {
    for (let col = 0; col < 4; col++) {
      const key = `${col}_${row}`;
      if (omitVias.has(key)) continue;
      branches.push({
        a: `m5_${col}_${row}`,
        b: `m4_${col}_${row}`,
        resistance_ohm: viaR,
        kind: "via",
        layer: "VIA45"
      });
    }
  }

  return {
    nominal_v: opts.nominalV || 0.90,
    nodes,
    branches,
    pads: opts.pads
  };
}

const PRESETS = {
  corner_pad_asic: {
    design: "corner_pad_asic",
    defaultSupplyV: 0.90,
    defaultToggleScale: 1.00,
    clockHz: 1.0e9,
    warnMv: 25.0,
    limitMv: 45.0,
    pdn: buildMesh4x4({
      nominalV: 0.90,
      m5ResistanceOhm: 0.85,
      m5RingOhm: 1.05,
      m4ResistanceOhm: 2.40,
      viaResistanceOhm: 0.55,
      pads: [
        { node: "m5_0_0", kind: "thevenin", resistance_ohm: 0.35, label: "C4_NW" },
        { node: "m5_3_0", kind: "thevenin", resistance_ohm: 0.35, label: "C4_NE" },
        { node: "m5_0_3", kind: "thevenin", resistance_ohm: 0.35, label: "C4_SW" },
        { node: "m5_3_3", kind: "thevenin", resistance_ohm: 0.35, label: "C4_SE" }
      ]
    }),
    netlist: {
      nets: [
        { name: "clk_in", wire_cap_pf: 0.25, slew_ps: 25.0, activity: { kind: "aggregate", toggles_ghz: 2.0, static_prob: 0.5 } },
        { name: "clk_tree_n", wire_cap_pf: 0.85, slew_ps: 28.0, activity: { kind: "aggregate", toggles_ghz: 2.0, static_prob: 0.5 } },
        { name: "clk_tree_s", wire_cap_pf: 0.85, slew_ps: 28.0, activity: { kind: "aggregate", toggles_ghz: 2.0, static_prob: 0.5 } },
        { name: "in_a", wire_cap_pf: 0.15, slew_ps: 40.0, activity: { kind: "aggregate", toggles_ghz: 0.35, static_prob: 0.5 } },
        { name: "in_b", wire_cap_pf: 0.15, slew_ps: 40.0, activity: { kind: "aggregate", toggles_ghz: 0.30, static_prob: 0.45 } },
        { name: "reg_a", wire_cap_pf: 0.48, slew_ps: 42.0, activity: { kind: "aggregate", toggles_ghz: 0.40, static_prob: 0.5 } },
        { name: "reg_b", wire_cap_pf: 0.48, slew_ps: 42.0, activity: { kind: "aggregate", toggles_ghz: 0.38, static_prob: 0.5 } },
        { name: "alu0_out", wire_cap_pf: 0.62, slew_ps: 48.0, activity: { kind: "aggregate", toggles_ghz: 0.45, static_prob: 0.5 } },
        { name: "alu1_out", wire_cap_pf: 0.62, slew_ps: 48.0, activity: { kind: "aggregate", toggles_ghz: 0.42, static_prob: 0.5 } },
        { name: "inv0_out", wire_cap_pf: 0.38, slew_ps: 36.0, activity: { kind: "aggregate", toggles_ghz: 0.45, static_prob: 0.5 } },
        { name: "inv1_out", wire_cap_pf: 0.38, slew_ps: 36.0, activity: { kind: "aggregate", toggles_ghz: 0.42, static_prob: 0.5 } },
        { name: "xor_out", wire_cap_pf: 0.52, slew_ps: 46.0, activity: { kind: "aggregate", toggles_ghz: 0.36, static_prob: 0.5 } },
        { name: "wb_q0", wire_cap_pf: 0.45, slew_ps: 44.0 },
        { name: "wb_q1", wire_cap_pf: 0.45, slew_ps: 44.0 }
      ],
      instances: [
        {
          name: "core/clk/spine_n",
          cell: "CLK_SPINE_X16",
          pdn_node: "m4_1_0",
          pins: [
            { pin: "A", net: "clk_in", role: "receiver" },
            { pin: "Z", net: "clk_tree_n", role: "driver" }
          ]
        },
        {
          name: "core/clk/spine_s",
          cell: "CLK_SPINE_X16",
          pdn_node: "m4_2_3",
          pins: [
            { pin: "A", net: "clk_in", role: "receiver" },
            { pin: "Z", net: "clk_tree_s", role: "driver" }
          ]
        },
        {
          name: "core/regs/in_bank_a",
          cell: "REG_BANK32",
          pdn_node: "m4_0_1",
          pins: [
            { pin: "CK", net: "clk_tree_n", role: "receiver" },
            { pin: "D", net: "in_a", role: "receiver" },
            { pin: "Q", net: "reg_a", role: "driver" }
          ]
        },
        {
          name: "core/regs/in_bank_b",
          cell: "REG_BANK32",
          pdn_node: "m4_3_1",
          pins: [
            { pin: "CK", net: "clk_tree_n", role: "receiver" },
            { pin: "D", net: "in_b", role: "receiver" },
            { pin: "Q", net: "reg_b", role: "driver" }
          ]
        },
        {
          name: "core/alu/slice_lo",
          cell: "ALU_SLICE_X8",
          pdn_node: "m4_1_1",
          pins: [
            { pin: "A", net: "reg_a", role: "receiver" },
            { pin: "B", net: "reg_b", role: "receiver" },
            { pin: "Z", net: "alu0_out", role: "driver" }
          ]
        },
        {
          name: "core/alu/slice_hi",
          cell: "ALU_SLICE_X8",
          pdn_node: "m4_2_1",
          pins: [
            { pin: "A", net: "reg_a", role: "receiver" },
            { pin: "B", net: "reg_b", role: "receiver" },
            { pin: "Z", net: "alu1_out", role: "driver" }
          ]
        },
        {
          name: "core/ctrl/inv_lo",
          cell: "INV_BANK_X4",
          pdn_node: "m4_1_2",
          pins: [
            { pin: "A", net: "alu0_out", role: "receiver" },
            { pin: "ZN", net: "inv0_out", role: "driver" }
          ]
        },
        {
          name: "core/ctrl/inv_hi",
          cell: "INV_BANK_X4",
          pdn_node: "m4_2_2",
          pins: [
            { pin: "A", net: "alu1_out", role: "receiver" },
            { pin: "ZN", net: "inv1_out", role: "driver" }
          ]
        },
        {
          name: "core/alu/parity_xor",
          cell: "XOR_TAG_X4",
          pdn_node: "m4_1_2",
          pins: [
            { pin: "A", net: "inv0_out", role: "receiver" },
            { pin: "B", net: "inv1_out", role: "receiver" },
            { pin: "Z", net: "xor_out", role: "driver" }
          ]
        },
        {
          name: "core/regs/wb_bank_lo",
          cell: "REG_BANK32",
          pdn_node: "m4_0_2",
          pins: [
            { pin: "CK", net: "clk_tree_s", role: "receiver" },
            { pin: "D", net: "inv0_out", role: "receiver" },
            { pin: "Q", net: "wb_q0", role: "driver" }
          ]
        },
        {
          name: "core/regs/wb_bank_hi",
          cell: "REG_BANK32",
          pdn_node: "m4_3_2",
          pins: [
            { pin: "CK", net: "clk_tree_s", role: "receiver" },
            { pin: "D", net: "xor_out", role: "receiver" },
            { pin: "Q", net: "wb_q1", role: "driver" }
          ]
        }
      ]
    }
  },

  mac_hotspot: {
    design: "mac_hotspot",
    defaultSupplyV: 0.90,
    defaultToggleScale: 1.00,
    clockHz: 1.25e9,
    warnMv: 25.0,
    limitMv: 45.0,
    pdn: buildMesh4x4({
      nominalV: 0.90,
      m5ResistanceOhm: 0.98,
      m5RingOhm: 1.18,
      m4ResistanceOhm: 2.85,
      viaResistanceOhm: 0.48,
      pads: [
        { node: "m5_0_0", kind: "thevenin", resistance_ohm: 0.40, label: "PKG_N0" },
        { node: "m5_3_0", kind: "thevenin", resistance_ohm: 0.40, label: "PKG_N3" }
      ]
    }),
    netlist: {
      nets: [
        { name: "clk_root", wire_cap_pf: 0.30, slew_ps: 22.0, activity: { kind: "aggregate", toggles_ghz: 2.5, static_prob: 0.5 } },
        { name: "mac_clk", wire_cap_pf: 1.35, slew_ps: 30.0, activity: { kind: "aggregate", toggles_ghz: 2.5, static_prob: 0.5 } },
        { name: "act_in", wire_cap_pf: 0.30, slew_ps: 35.0, activity: { kind: "aggregate", toggles_ghz: 1.6, static_prob: 0.55 } },
        { name: "wgt_in", wire_cap_pf: 0.30, slew_ps: 35.0, activity: { kind: "aggregate", toggles_ghz: 1.6, static_prob: 0.50 } },
        { name: "act_q", wire_cap_pf: 0.95, slew_ps: 38.0, activity: { kind: "aggregate", toggles_ghz: 1.8, static_prob: 0.55 } },
        { name: "wgt_q", wire_cap_pf: 0.95, slew_ps: 38.0, activity: { kind: "aggregate", toggles_ghz: 1.8, static_prob: 0.50 } },
        { name: "pe0_sum", wire_cap_pf: 1.15, slew_ps: 46.0, activity: { kind: "aggregate", toggles_ghz: 2.1, static_prob: 0.5 } },
        { name: "pe0_car", wire_cap_pf: 0.90, slew_ps: 46.0, activity: { kind: "aggregate", toggles_ghz: 1.9, static_prob: 0.5 } },
        { name: "pe1_sum", wire_cap_pf: 1.15, slew_ps: 48.0, activity: { kind: "aggregate", toggles_ghz: 2.2, static_prob: 0.5 } },
        { name: "pe1_car", wire_cap_pf: 0.90, slew_ps: 48.0, activity: { kind: "aggregate", toggles_ghz: 1.9, static_prob: 0.5 } },
        { name: "pe2_sum", wire_cap_pf: 1.25, slew_ps: 50.0, activity: { kind: "aggregate", toggles_ghz: 2.3, static_prob: 0.5 } },
        { name: "pe2_car", wire_cap_pf: 0.95, slew_ps: 50.0, activity: { kind: "aggregate", toggles_ghz: 2.0, static_prob: 0.5 } },
        { name: "pe3_sum", wire_cap_pf: 1.30, slew_ps: 52.0, activity: { kind: "aggregate", toggles_ghz: 2.4, static_prob: 0.5 } },
        { name: "pe3_car", wire_cap_pf: 1.00, slew_ps: 52.0, activity: { kind: "aggregate", toggles_ghz: 2.1, static_prob: 0.5 } },
        { name: "acc_final", wire_cap_pf: 0.85, slew_ps: 45.0, activity: { kind: "aggregate", toggles_ghz: 2.0, static_prob: 0.5 } },
        { name: "acc_q", wire_cap_pf: 0.70, slew_ps: 40.0, activity: { kind: "aggregate", toggles_ghz: 1.5, static_prob: 0.5 } }
      ],
      instances: [
        {
          name: "mac/clk_spine",
          cell: "CLK_SPINE_X16",
          pdn_node: "m4_2_1",
          pins: [
            { pin: "A", net: "clk_root", role: "receiver" },
            { pin: "Z", net: "mac_clk", role: "driver" }
          ]
        },
        {
          name: "ctrl/act_regs",
          cell: "REG_BANK32",
          pdn_node: "m4_1_1",
          pins: [
            { pin: "CK", net: "mac_clk", role: "receiver" },
            { pin: "D", net: "act_in", role: "receiver" },
            { pin: "Q", net: "act_q", role: "driver" }
          ]
        },
        {
          name: "ctrl/wgt_regs",
          cell: "REG_BANK32",
          pdn_node: "m4_2_1",
          pins: [
            { pin: "CK", net: "mac_clk", role: "receiver" },
            { pin: "D", net: "wgt_in", role: "receiver" },
            { pin: "Q", net: "wgt_q", role: "driver" }
          ]
        },
        {
          name: "mac/array/pe_00",
          cell: "MAC_CSA_TILE",
          pdn_node: "m4_2_2",
          pins: [
            { pin: "A", net: "act_q", role: "receiver" },
            { pin: "B", net: "wgt_q", role: "receiver" },
            { pin: "ACC", net: "act_in", role: "receiver" },
            { pin: "SUM", net: "pe0_sum", role: "driver" },
            { pin: "CARRY", net: "pe0_car", role: "driver" }
          ]
        },
        {
          name: "mac/array/pe_01",
          cell: "MAC_CSA_TILE",
          pdn_node: "m4_3_2",
          pins: [
            { pin: "A", net: "act_q", role: "receiver" },
            { pin: "B", net: "pe0_sum", role: "receiver" },
            { pin: "ACC", net: "pe0_car", role: "receiver" },
            { pin: "SUM", net: "pe1_sum", role: "driver" },
            { pin: "CARRY", net: "pe1_car", role: "driver" }
          ]
        },
        {
          name: "mac/array/pe_10",
          cell: "MAC_CSA_TILE",
          pdn_node: "m4_2_3",
          pins: [
            { pin: "A", net: "wgt_q", role: "receiver" },
            { pin: "B", net: "pe1_sum", role: "receiver" },
            { pin: "ACC", net: "pe1_car", role: "receiver" },
            { pin: "SUM", net: "pe2_sum", role: "driver" },
            { pin: "CARRY", net: "pe2_car", role: "driver" }
          ]
        },
        {
          name: "mac/array/pe_11",
          cell: "MAC_CSA_TILE",
          pdn_node: "m4_3_3",
          pins: [
            { pin: "A", net: "pe2_sum", role: "receiver" },
            { pin: "B", net: "pe1_sum", role: "receiver" },
            { pin: "ACC", net: "pe2_car", role: "receiver" },
            { pin: "SUM", net: "pe3_sum", role: "driver" },
            { pin: "CARRY", net: "pe3_car", role: "driver" }
          ]
        },
        {
          name: "mac/reduce/final_alu",
          cell: "ALU_SLICE_X8",
          pdn_node: "m4_3_3",
          pins: [
            { pin: "A", net: "pe3_sum", role: "receiver" },
            { pin: "B", net: "pe3_car", role: "receiver" },
            { pin: "Z", net: "acc_final", role: "driver" }
          ]
        },
        {
          name: "mac/reduce/acc_out_reg",
          cell: "REG_BANK32",
          pdn_node: "m4_2_3",
          pins: [
            { pin: "CK", net: "mac_clk", role: "receiver" },
            { pin: "D", net: "acc_final", role: "receiver" },
            { pin: "Q", net: "acc_q", role: "driver" }
          ]
        }
      ]
    }
  },

  missing_via_island: {
    design: "missing_via_island",
    defaultSupplyV: 0.90,
    defaultToggleScale: 1.00,
    clockHz: 1.0e9,
    warnMv: 25.0,
    limitMv: 45.0,
    missingViasToStitch: [
      { a: "m5_2_3", b: "m4_2_3", resistance_ohm: 0.22, kind: "via", layer: "VIA45" },
      { a: "m5_3_3", b: "m4_3_3", resistance_ohm: 0.22, kind: "via", layer: "VIA45" }
    ],
    pdn: buildMesh4x4({
      nominalV: 0.90,
      m5ResistanceOhm: 0.42,
      m5RingOhm: 0.55,
      m4ResistanceOhm: 1.30,
      viaResistanceOhm: 0.22,
      // Split M4 rail domain cut between col 1 and col 2 on row 3, AND VIA45 omitted on (2,3) & (3,3)!
      omitM4Links: ["1_3->2_3"],
      omitVias: ["2_3", "3_3"],
      pads: [
        { node: "m5_0_0", kind: "ideal", label: "C4_NW" },
        { node: "m5_3_0", kind: "ideal", label: "C4_NE" },
        { node: "m5_0_3", kind: "ideal", label: "C4_SW" },
        { node: "m5_3_3", kind: "ideal", label: "C4_SE" }
      ]
    }),
    netlist: {
      nets: [
        { name: "clk_in", wire_cap_pf: 0.22, slew_ps: 24.0, activity: { kind: "aggregate", toggles_ghz: 2.0, static_prob: 0.5 } },
        { name: "clk_main", wire_cap_pf: 0.90, slew_ps: 28.0, activity: { kind: "aggregate", toggles_ghz: 2.0, static_prob: 0.5 } },
        { name: "din_a", wire_cap_pf: 0.20, slew_ps: 38.0, activity: { kind: "aggregate", toggles_ghz: 0.5, static_prob: 0.5 } },
        { name: "din_b", wire_cap_pf: 0.20, slew_ps: 38.0, activity: { kind: "aggregate", toggles_ghz: 0.5, static_prob: 0.5 } },
        { name: "main_alu", wire_cap_pf: 0.65, slew_ps: 45.0, activity: { kind: "aggregate", toggles_ghz: 0.6, static_prob: 0.5 } },
        { name: "main_q", wire_cap_pf: 0.50, slew_ps: 42.0, activity: { kind: "aggregate", toggles_ghz: 0.5, static_prob: 0.5 } },
        { name: "tag_x0", wire_cap_pf: 0.58, slew_ps: 44.0, activity: { kind: "aggregate", toggles_ghz: 0.85, static_prob: 0.5 } },
        { name: "tag_x1", wire_cap_pf: 0.58, slew_ps: 44.0, activity: { kind: "aggregate", toggles_ghz: 0.85, static_prob: 0.5 } },
        { name: "tag_q", wire_cap_pf: 0.60, slew_ps: 40.0, activity: { kind: "aggregate", toggles_ghz: 0.80, static_prob: 0.5 } }
      ],
      instances: [
        {
          name: "core/clk_buf",
          cell: "CLK_SPINE_X16",
          pdn_node: "m4_1_0",
          pins: [
            { pin: "A", net: "clk_in", role: "receiver" },
            { pin: "Z", net: "clk_main", role: "driver" }
          ]
        },
        {
          name: "core/alu_main",
          cell: "ALU_SLICE_X8",
          pdn_node: "m4_1_1",
          pins: [
            { pin: "A", net: "din_a", role: "receiver" },
            { pin: "B", net: "din_b", role: "receiver" },
            { pin: "Z", net: "main_alu", role: "driver" }
          ]
        },
        {
          name: "core/reg_main",
          cell: "REG_BANK32",
          pdn_node: "m4_1_2",
          pins: [
            { pin: "CK", net: "clk_main", role: "receiver" },
            { pin: "D", net: "main_alu", role: "receiver" },
            { pin: "Q", net: "main_q", role: "driver" }
          ]
        },
        {
          name: "aux_tag/xor_stage0",
          cell: "XOR_TAG_X4",
          pdn_node: "m4_2_3",
          pins: [
            { pin: "A", net: "main_q", role: "receiver" },
            { pin: "B", net: "din_b", role: "receiver" },
            { pin: "Z", net: "tag_x0", role: "driver" }
          ]
        },
        {
          name: "aux_tag/xor_stage1",
          cell: "XOR_TAG_X4",
          pdn_node: "m4_3_3",
          pins: [
            { pin: "A", net: "tag_x0", role: "receiver" },
            { pin: "B", net: "din_a", role: "receiver" },
            { pin: "Z", net: "tag_x1", role: "driver" }
          ]
        },
        {
          name: "aux_tag/tag_out_reg",
          cell: "REG_BANK32",
          pdn_node: "m4_3_3",
          pins: [
            { pin: "CK", net: "clk_main", role: "receiver" },
            { pin: "D", net: "tag_x1", role: "receiver" },
            { pin: "Q", net: "tag_q", role: "driver" }
          ]
        }
      ]
    }
  },

  clock_spine_ulvt: {
    design: "clock_spine_ulvt",
    defaultSupplyV: 0.90,
    defaultToggleScale: 1.00,
    clockHz: 3.2e9,
    warnMv: 25.0,
    limitMv: 45.0,
    pdn: buildMesh4x4({
      nominalV: 0.90,
      m5ResistanceOhm: 0.76,
      m5RingOhm: 0.88,
      m4ResistanceOhm: 2.10,
      viaResistanceOhm: 0.38,
      pads: [
        { node: "m5_0_0", kind: "thevenin", resistance_ohm: 0.24, label: "C4_NW" },
        { node: "m5_3_0", kind: "thevenin", resistance_ohm: 0.24, label: "C4_NE" },
        { node: "m5_0_3", kind: "thevenin", resistance_ohm: 0.24, label: "C4_SW" },
        { node: "m5_3_3", kind: "thevenin", resistance_ohm: 0.24, label: "C4_SE" }
      ]
    }),
    netlist: {
      nets: [
        { name: "pll_clk", wire_cap_pf: 0.35, slew_ps: 18.0, activity: { kind: "aggregate", toggles_ghz: 6.4, static_prob: 0.5 } },
        { name: "spine_mid", wire_cap_pf: 1.45, slew_ps: 20.0, activity: { kind: "aggregate", toggles_ghz: 6.4, static_prob: 0.5 } },
        { name: "rib_north_w", wire_cap_pf: 1.10, slew_ps: 22.0, activity: { kind: "aggregate", toggles_ghz: 6.4, static_prob: 0.5 } },
        { name: "rib_north_e", wire_cap_pf: 1.10, slew_ps: 22.0, activity: { kind: "aggregate", toggles_ghz: 6.4, static_prob: 0.5 } },
        { name: "rib_south_w", wire_cap_pf: 1.10, slew_ps: 22.0, activity: { kind: "aggregate", toggles_ghz: 6.4, static_prob: 0.5 } },
        { name: "rib_south_e", wire_cap_pf: 1.10, slew_ps: 22.0, activity: { kind: "aggregate", toggles_ghz: 6.4, static_prob: 0.5 } },
        { name: "d_in0", wire_cap_pf: 0.25, slew_ps: 32.0, activity: { kind: "aggregate", toggles_ghz: 0.64, static_prob: 0.65 } },
        { name: "d_in1", wire_cap_pf: 0.25, slew_ps: 32.0, activity: { kind: "aggregate", toggles_ghz: 0.64, static_prob: 0.35 } },
        { name: "q_nw", wire_cap_pf: 0.55, slew_ps: 34.0 },
        { name: "q_ne", wire_cap_pf: 0.55, slew_ps: 34.0 },
        { name: "q_sw", wire_cap_pf: 0.55, slew_ps: 34.0 },
        { name: "q_se", wire_cap_pf: 0.55, slew_ps: 34.0 },
        { name: "dp_sum_n", wire_cap_pf: 0.70, slew_ps: 38.0 },
        { name: "dp_sum_s", wire_cap_pf: 0.70, slew_ps: 38.0 }
      ],
      instances: [
        {
          name: "clk_spine/root_ulvt",
          cell: "CLK_SPINE_ULVT_X24",
          pdn_node: "m4_1_1",
          pins: [
            { pin: "A", net: "pll_clk", role: "receiver" },
            { pin: "Z", net: "spine_mid", role: "driver" }
          ]
        },
        {
          name: "clk_spine/rib_nw_ulvt",
          cell: "CLK_SPINE_ULVT_X24",
          pdn_node: "m4_1_1",
          pins: [
            { pin: "A", net: "spine_mid", role: "receiver" },
            { pin: "Z", net: "rib_north_w", role: "driver" }
          ]
        },
        {
          name: "clk_spine/rib_ne_ulvt",
          cell: "CLK_SPINE_ULVT_X24",
          pdn_node: "m4_2_1",
          pins: [
            { pin: "A", net: "spine_mid", role: "receiver" },
            { pin: "Z", net: "rib_north_e", role: "driver" }
          ]
        },
        {
          name: "clk_spine/rib_sw_ulvt",
          cell: "CLK_SPINE_ULVT_X24",
          pdn_node: "m4_1_2",
          pins: [
            { pin: "A", net: "spine_mid", role: "receiver" },
            { pin: "Z", net: "rib_south_w", role: "driver" }
          ]
        },
        {
          name: "clk_spine/rib_se_ulvt",
          cell: "CLK_SPINE_ULVT_X24",
          pdn_node: "m4_2_2",
          pins: [
            { pin: "A", net: "spine_mid", role: "receiver" },
            { pin: "Z", net: "rib_south_e", role: "driver" }
          ]
        },
        {
          name: "regs/bank_nw",
          cell: "REG_BANK32",
          pdn_node: "m4_0_1",
          pins: [
            { pin: "CK", net: "rib_north_w", role: "receiver" },
            { pin: "D", net: "d_in0", role: "receiver" },
            { pin: "Q", net: "q_nw", role: "driver" }
          ]
        },
        {
          name: "regs/bank_ne",
          cell: "REG_BANK32",
          pdn_node: "m4_3_1",
          pins: [
            { pin: "CK", net: "rib_north_e", role: "receiver" },
            { pin: "D", net: "d_in1", role: "receiver" },
            { pin: "Q", net: "q_ne", role: "driver" }
          ]
        },
        {
          name: "regs/bank_sw",
          cell: "REG_BANK32",
          pdn_node: "m4_0_2",
          pins: [
            { pin: "CK", net: "rib_south_w", role: "receiver" },
            { pin: "D", net: "dp_sum_n", role: "receiver" },
            { pin: "Q", net: "q_sw", role: "driver" }
          ]
        },
        {
          name: "regs/bank_se",
          cell: "REG_BANK32",
          pdn_node: "m4_3_2",
          pins: [
            { pin: "CK", net: "rib_south_e", role: "receiver" },
            { pin: "D", net: "dp_sum_s", role: "receiver" },
            { pin: "Q", net: "q_se", role: "driver" }
          ]
        },
        {
          name: "datapath/alu_north",
          cell: "ALU_SLICE_X8",
          pdn_node: "m4_2_1",
          pins: [
            { pin: "A", net: "q_nw", role: "receiver" },
            { pin: "B", net: "q_ne", role: "receiver" },
            { pin: "Z", net: "dp_sum_n", role: "driver" }
          ]
        },
        {
          name: "datapath/alu_south",
          cell: "ALU_SLICE_X8",
          pdn_node: "m4_1_2",
          pins: [
            { pin: "A", net: "q_sw", role: "receiver" },
            { pin: "B", net: "q_se", role: "receiver" },
            { pin: "Z", net: "dp_sum_s", role: "driver" }
          ]
        }
      ]
    }
  }
};

const SVG_NS = "http://www.w3.org/2000/svg";

const state = {
  presetKey: "corner_pad_asic",
  activeTab: "liberty",
  buffers: {
    liberty: CMOS28_LIBERTY,
    netlist: "",
    pdn: ""
  },
  design: "corner_pad_asic",
  supplyV: 0.90,
  toggleScale: 1.00,
  clockHz: 1.0e9,
  boundary: "clamp",
  warnMv: 25.0,
  limitMv: 45.0,
  heatmapMetric: "drop", // "drop" | "current"
  layerFilter: "all", // "all" | "M4" | "M5"
  selection: null, // { kind: "node" | "branch" | "pad", index: number }
  lastResponse: null,
  worker: null,
  reqCounter: 0,
  inFlightId: null,
  queuedPayload: null,
  wasmBytes: 0
};

const dom = {};

function bindDom() {
  dom.engineStatus = document.getElementById("engine-status");
  dom.statusText = document.getElementById("status-text");
  dom.statusMeta = document.getElementById("status-meta");
  dom.activeDesignBadge = document.getElementById("active-design-badge");
  dom.presetGrid = document.getElementById("preset-grid");
  dom.presetBtns = Array.from(document.querySelectorAll(".preset-btn"));

  dom.cornerReadout = document.getElementById("corner-readout");
  dom.vddSlider = document.getElementById("vdd-slider");
  dom.vddNumber = document.getElementById("vdd-number");
  dom.toggleSlider = document.getElementById("toggle-slider");
  dom.toggleNumber = document.getElementById("toggle-number");
  dom.boundaryClampBtn = document.getElementById("boundary-clamp-btn");
  dom.boundaryExtrapBtn = document.getElementById("boundary-extrap-btn");
  dom.resetPresetBtn = document.getElementById("reset-preset-btn");

  dom.errorBanner = document.getElementById("error-banner");
  dom.islandBanner = document.getElementById("island-banner");
  dom.islandBannerSummary = document.getElementById("island-banner-summary");
  dom.islandBannerDetail = document.getElementById("island-banner-detail");
  dom.stitchViaBtn = document.getElementById("stitch-via-btn");

  dom.kpiStatusCard = document.getElementById("kpi-status-card");
  dom.kpiStatus = document.getElementById("kpi-status");
  dom.kpiBudgetSub = document.getElementById("kpi-budget-sub");
  dom.kpiDropCard = document.getElementById("kpi-drop-card");
  dom.kpiWorstDrop = document.getElementById("kpi-worst-drop");
  dom.kpiWorstNode = document.getElementById("kpi-worst-node");
  dom.kpiTotalPower = document.getElementById("kpi-total-power");
  dom.kpiDesignCounts = document.getElementById("kpi-design-counts");
  dom.kpiPowerSplit = document.getElementById("kpi-power-split");
  dom.kpiPowerMwSplit = document.getElementById("kpi-power-mw-split");
  dom.kpiTotalCurrent = document.getElementById("kpi-total-current");
  dom.kpiRailLoss = document.getElementById("kpi-rail-loss");
  dom.kpiSolver = document.getElementById("kpi-solver");
  dom.kpiSolverSub = document.getElementById("kpi-solver-sub");

  dom.metricBtns = Array.from(document.querySelectorAll("[data-metric]"));
  dom.layerBtns = Array.from(document.querySelectorAll("[data-layer]"));
  dom.svg = document.getElementById("pdn-svg");
  dom.inspectorText = document.getElementById("inspector-text");
  dom.inspectorRight = document.getElementById("inspector-right");

  dom.dropTableMeta = document.getElementById("drop-table-meta");
  dom.topDropsTbody = document.getElementById("top-drops-tbody");
  dom.branchTableMeta = document.getElementById("branch-table-meta");
  dom.topBranchesTbody = document.getElementById("top-branches-tbody");

  dom.powerSchemaBadge = document.getElementById("power-schema-badge");
  dom.hierarchyStrip = document.getElementById("hierarchy-strip");
  dom.powerInstancesTbody = document.getElementById("power-instances-tbody");

  dom.tabBtns = Array.from(document.querySelectorAll(".tab-btn"));
  dom.sourceEditor = document.getElementById("source-editor");
  dom.editorHint = document.getElementById("editor-hint");
  dom.wasmSizeReadout = document.getElementById("wasm-size-readout");
  dom.copyReportBtn = document.getElementById("copy-report-btn");
  dom.reanalyzeBtn = document.getElementById("reanalyze-btn");
}

function fmtNum(val, digits = 2) {
  if (val === null || val === undefined || !Number.isFinite(val)) return "--";
  return val.toFixed(digits);
}

function fmtSci(val) {
  if (val === null || val === undefined || !Number.isFinite(val)) return "--";
  if (val === 0) return "0.0e0";
  return val.toExponential(1);
}

function setStatus(kind, text, metaText) {
  dom.engineStatus.setAttribute("data-state", kind);
  dom.statusText.textContent = text;
  if (metaText !== undefined) {
    dom.statusMeta.textContent = metaText;
  }
}

function updateCornerReadout() {
  const effGhz = (state.clockHz * state.toggleScale) / 1e9;
  dom.cornerReadout.textContent = `${state.supplyV.toFixed(2)} V · ${state.toggleScale.toFixed(2)}× (${effGhz.toFixed(2)} GHz)`;
}

function flushEditorToState() {
  state.buffers[state.activeTab] = dom.sourceEditor.value;
}

function syncEditorFromState() {
  dom.sourceEditor.value = state.buffers[state.activeTab] || "";
  const labels = {
    liberty: "Liberty (.lib)",
    netlist: "Gate Netlist & Activity (.json)",
    pdn: "PDN Mesh (.json)"
  };
  dom.editorHint.textContent = `Editing ${labels[state.activeTab]} buffer. Press Cmd/Ctrl+Enter or click Re-analyze in WASM to run.`;
}

function loadPreset(key) {
  const preset = PRESETS[key];
  if (!preset) return;
  state.presetKey = key;
  state.design = preset.design;
  state.supplyV = preset.defaultSupplyV;
  state.toggleScale = preset.defaultToggleScale;
  state.clockHz = preset.clockHz;
  state.warnMv = preset.warnMv;
  state.limitMv = preset.limitMv;
  state.selection = null;

  state.buffers.liberty = CMOS28_LIBERTY;
  state.buffers.netlist = JSON.stringify(preset.netlist, null, 2);
  state.buffers.pdn = JSON.stringify(preset.pdn, null, 2);

  dom.activeDesignBadge.textContent = `design: ${preset.design}`;
  for (const btn of dom.presetBtns) {
    btn.classList.toggle("active", btn.dataset.preset === key);
  }
  dom.vddSlider.value = String(state.supplyV);
  dom.vddNumber.value = state.supplyV.toFixed(2);
  dom.toggleSlider.value = String(state.toggleScale);
  dom.toggleNumber.value = state.toggleScale.toFixed(2);

  updateCornerReadout();
  syncEditorFromState();
  requestAnalysis();
}

function buildRequestJson() {
  let netlistObj;
  let pdnObj;
  try {
    netlistObj = JSON.parse(state.buffers.netlist);
  } catch (err) {
    throw new Error(`[netlist JSON] ${err.message}`);
  }
  try {
    pdnObj = JSON.parse(state.buffers.pdn);
  } catch (err) {
    throw new Error(`[pdn JSON] ${err.message}`);
  }

  return JSON.stringify({
    design: state.design,
    liberty: state.buffers.liberty,
    supply_v: state.supplyV,
    clock_hz: state.clockHz,
    toggle_scale: state.toggleScale,
    boundary: state.boundary,
    top_k: 14,
    ir_drop_warn_mv: state.warnMv,
    ir_drop_limit_mv: state.limitMv,
    netlist: netlistObj,
    pdn: pdnObj
  });
}

function requestAnalysis() {
  let payload;
  try {
    payload = buildRequestJson();
  } catch (err) {
    showError(err.message || String(err));
    return;
  }
  if (state.inFlightId !== null) {
    state.queuedPayload = payload;
    return;
  }
  dispatchPayload(payload);
}

function dispatchPayload(payload) {
  const id = ++state.reqCounter;
  state.inFlightId = id;
  setStatus("loading", "SOLVING");
  state.worker.postMessage({ id, type: "analyze", payload });
}

function showError(msg) {
  dom.errorBanner.hidden = false;
  dom.errorBanner.textContent = msg;
  setStatus("error", "DIAGNOSTIC");
}

function clearError() {
  dom.errorBanner.hidden = true;
  dom.errorBanner.textContent = "";
}

/* Color interpolation across the 2AM nocturnal palette:
 *   0.0 -> neon-cyan   (#3ee0e8: 62, 224, 232)
 *   mid -> neon-orange (#ffa028: 255, 160, 40)
 *   1.0 -> neon-red    (#ff4d4d: 255, 77, 77)
 */
function lerpRgb(a, b, t) {
  const u = Math.max(0, Math.min(1, t));
  const r = Math.round(a[0] + (b[0] - a[0]) * u);
  const g = Math.round(a[1] + (b[1] - a[1]) * u);
  const bl = Math.round(a[2] + (b[2] - a[2]) * u);
  return `rgb(${r}, ${g}, ${bl})`;
}

const RGB_CYAN = [62, 224, 232];
const RGB_ORANGE = [255, 160, 40];
const RGB_RED = [255, 77, 77];
const RGB_SLATE = [68, 80, 98];

function colorForDrop(dropMv, warnMv, limitMv) {
  if (dropMv === null || dropMv === undefined || !Number.isFinite(dropMv)) {
    return "#ff4d4d";
  }
  if (dropMv <= warnMv) {
    return lerpRgb(RGB_CYAN, RGB_ORANGE, warnMv > 0 ? dropMv / warnMv : 0);
  }
  const span = Math.max(1.0, limitMv - warnMv);
  return lerpRgb(RGB_ORANGE, RGB_RED, (dropMv - warnMv) / span);
}

function colorForCurrent(absMa, maxMa) {
  if (absMa === null || absMa === undefined || !Number.isFinite(absMa)) {
    return "#ff4d4d";
  }
  if (maxMa <= 0) return "rgb(62, 224, 232)";
  const ratio = Math.max(0, Math.min(1, absMa / maxMa));
  if (ratio < 0.35) {
    return lerpRgb(RGB_SLATE, RGB_CYAN, ratio / 0.35);
  }
  if (ratio < 0.72) {
    return lerpRgb(RGB_CYAN, RGB_ORANGE, (ratio - 0.35) / 0.37);
  }
  return lerpRgb(RGB_ORANGE, RGB_RED, (ratio - 0.72) / 0.28);
}

function svgEl(tag, attrs = {}, text = null) {
  const el = document.createElementNS(SVG_NS, tag);
  for (const [k, v] of Object.entries(attrs)) {
    if (v !== null && v !== undefined) {
      el.setAttribute(k, String(v));
    }
  }
  if (text !== null) {
    el.textContent = text;
  }
  return el;
}

function renderResponse(resp, wallMs) {
  state.lastResponse = resp;
  clearError();

  const kb = state.wasmBytes > 0 ? `${(state.wasmBytes / 1024).toFixed(1)} KB` : "wasm";
  setStatus("ready", "WASM READY", `${wallMs.toFixed(1)} ms · ${kb}`);
  dom.wasmSizeReadout.textContent = `power_ir_wasm.wasm (${kb}) · last solve ${wallMs.toFixed(2)} ms`;

  const op = resp.operating_point;
  const pdn = resp.pdn;
  const pwrSummary = resp.power.report_summary;
  const designPwr = pwrSummary.design;

  // Island diagnostic banner
  if (resp.status === "UNPOWERED_ISLAND" && pdn.island_diagnostic) {
    const diag = pdn.island_diagnostic;
    dom.islandBanner.hidden = false;
    dom.islandBannerSummary.textContent = `${diag.total_islands} disconnected island(s) (${diag.total_unpowered_nodes} node(s), ${fmtNum(diag.unserved_tap_ma, 2)} mA stranded load)`;
    dom.islandBannerDetail.textContent = diag.message;
    dom.stitchViaBtn.hidden = !canStitchMissingVias();
  } else {
    dom.islandBanner.hidden = true;
  }

  // KPI 1: Rail Sign-Off
  dom.kpiBudgetSub.textContent = `warn ${fmtNum(op.ir_drop_warn_mv, 0)} mV / limit ${fmtNum(op.ir_drop_limit_mv, 0)} mV`;
  dom.kpiStatus.className = "kpi-value";
  dom.kpiWorstDrop.className = "kpi-value";
  if (resp.status === "CLEAN") {
    dom.kpiStatusCard.setAttribute("data-alert", "clean");
    dom.kpiDropCard.setAttribute("data-alert", "clean");
    dom.kpiStatus.textContent = "CLEAN";
    dom.kpiStatus.classList.add("val-cyan");
    dom.kpiWorstDrop.classList.add("val-cyan");
  } else if (resp.status === "WARN") {
    dom.kpiStatusCard.setAttribute("data-alert", "warn");
    dom.kpiDropCard.setAttribute("data-alert", "warn");
    dom.kpiStatus.textContent = "IR WARN";
    dom.kpiStatus.classList.add("val-orange");
    dom.kpiWorstDrop.classList.add("val-orange");
  } else if (resp.status === "HOTSPOT") {
    dom.kpiStatusCard.setAttribute("data-alert", "violated");
    dom.kpiDropCard.setAttribute("data-alert", "violated");
    dom.kpiStatus.textContent = "HOTSPOT";
    dom.kpiStatus.classList.add("val-red");
    dom.kpiWorstDrop.classList.add("val-red");
  } else {
    dom.kpiStatusCard.setAttribute("data-alert", "violated");
    dom.kpiDropCard.setAttribute("data-alert", "violated");
    dom.kpiStatus.textContent = "ISLAND";
    dom.kpiStatus.classList.add("val-red");
    dom.kpiWorstDrop.classList.add("val-red");
  }

  // KPI 2: Worst IR drop
  if (pdn.solved) {
    dom.kpiWorstDrop.textContent = `${fmtNum(pdn.worst_drop_mv, 2)} mV`;
    dom.kpiWorstNode.textContent = `${fmtNum(pdn.worst_drop_pct, 2)}% V_dd @ ${pdn.worst_node || "--"}`;
  } else {
    dom.kpiWorstDrop.textContent = "UNSOLVED";
    dom.kpiWorstNode.textContent = `${pdn.island_diagnostic ? pdn.island_diagnostic.total_unpowered_nodes : 0} floating rail node(s)`;
  }

  // KPI 3: Total Gate Power
  const totalMw = designPwr.total_w * 1e3;
  const leakMw = designPwr.leakage_w * 1e3;
  const intMw = designPwr.internal_w * 1e3;
  const swMw = designPwr.switching_w * 1e3;
  dom.kpiTotalPower.textContent = `${fmtNum(totalMw, 2)} mW`;
  dom.kpiDesignCounts.textContent = `${op.instance_count} instances / ${op.net_count} nets`;

  // KPI 4: Power Split
  const denom = totalMw > 0 ? totalMw : 1;
  const leakPct = Math.round((leakMw / denom) * 100);
  const intPct = Math.round((intMw / denom) * 100);
  const swPct = Math.max(0, 100 - leakPct - intPct);
  dom.kpiPowerSplit.textContent = `${leakPct}% / ${intPct}% / ${swPct}%`;
  dom.kpiPowerMwSplit.textContent = `${fmtNum(leakMw, 2)} / ${fmtNum(intMw, 2)} / ${fmtNum(swMw, 2)} mW`;

  // KPI 5: Supply Current & Rail I^2R Loss
  if (pdn.solved && pdn.balance) {
    const lossMw = pdn.balance.branch_loss_mw + pdn.balance.thevenin_loss_mw;
    dom.kpiTotalCurrent.textContent = `${fmtNum(pdn.balance.pad_current_ma, 2)} mA`;
    dom.kpiRailLoss.textContent = `I²R loss: ${fmtNum(lossMw, 3)} mW (max strap ${fmtNum(pdn.max_branch_current_ma, 1)} mA)`;
  } else {
    dom.kpiTotalCurrent.textContent = `${fmtNum(resp.power.total_tap_current_ma, 2)} mA`;
    dom.kpiRailLoss.textContent = "demand (halted by island)";
  }

  // KPI 6: Sparse CG Solver & KCL Balance
  if (pdn.solved && pdn.solver && pdn.balance) {
    const kclOk = pdn.balance.conserves_current && pdn.balance.balances_power;
    dom.kpiSolver.textContent = `${pdn.solver.iterations} CG · ${kclOk ? "KCL OK" : "DRIFT"}`;
    dom.kpiSolver.className = `kpi-value ${kclOk ? "val-cyan" : "val-red"}`;
    dom.kpiSolverSub.textContent = `||r||₂ ${fmtSci(pdn.solver.residual_norm_a)} A · ${pdn.node_count}N/${pdn.branch_count}B`;
  } else {
    dom.kpiSolver.textContent = "BFS HALT";
    dom.kpiSolver.className = "kpi-value val-red";
    dom.kpiSolverSub.textContent = `caught pre-solve (${pdn.node_count}N/${pdn.branch_count}B)`;
  }

  renderPdnSvg(resp);
  renderTopDropTable(resp);
  renderTopBranchTable(resp);
  renderPowerSection(resp);
  updateInspectorText();
}

function canStitchMissingVias() {
  const preset = PRESETS[state.presetKey];
  if (!preset || !preset.missingViasToStitch) return false;
  try {
    const pdnObj = JSON.parse(state.buffers.pdn);
    if (!Array.isArray(pdnObj.branches)) return false;
    return preset.missingViasToStitch.some(
      (mv) => !pdnObj.branches.some((b) => b.a === mv.a && b.b === mv.b)
    );
  } catch (_e) {
    return false;
  }
}

function stitchMissingVias() {
  const preset = PRESETS[state.presetKey];
  if (!preset || !preset.missingViasToStitch) return;
  flushEditorToState();
  let pdnObj;
  try {
    pdnObj = JSON.parse(state.buffers.pdn);
  } catch (_e) {
    return;
  }
  if (!Array.isArray(pdnObj.branches)) return;
  for (const mv of preset.missingViasToStitch) {
    const exists = pdnObj.branches.some((b) => b.a === mv.a && b.b === mv.b);
    if (!exists) {
      pdnObj.branches.push({ ...mv });
    }
  }
  state.buffers.pdn = JSON.stringify(pdnObj, null, 2);
  if (state.activeTab === "pdn") {
    syncEditorFromState();
  }
  requestAnalysis();
}

function computeNodeScreenCoords(nodes) {
  let minX = Infinity;
  let maxX = -Infinity;
  let minY = Infinity;
  let maxY = -Infinity;
  for (const n of nodes) {
    minX = Math.min(minX, n.x);
    maxX = Math.max(maxX, n.x);
    minY = Math.min(minY, n.y);
    maxY = Math.max(maxY, n.y);
  }
  if (!Number.isFinite(minX)) {
    minX = 0;
    maxX = 300;
    minY = 0;
    maxY = 300;
  }
  const spanX = Math.max(1, maxX - minX);
  const spanY = Math.max(1, maxY - minY);

  const boxLeft = 112;
  const boxRight = 736;
  const boxTop = 92;
  const boxBottom = 398;

  return nodes.map((n) => {
    const gx = boxLeft + ((n.x - minX) / spanX) * (boxRight - boxLeft);
    const gy = boxTop + ((n.y - minY) / spanY) * (boxBottom - boxTop);
    // Isometric layer offset so M5 global straps and M4 local cell rails are both distinct and connected by diagonal VIA45 pillars!
    const isUpper = n.layer === "M5" || n.layer === "M6" || n.layer === "M3";
    const ox = isUpper ? -16 : 15;
    const oy = isUpper ? -14 : 14;
    return {
      sx: gx + ox,
      sy: gy + oy,
      gx,
      gy,
      isUpper
    };
  });
}

function layerVisible(layerName) {
  if (state.layerFilter === "all") return true;
  if (state.layerFilter === "M4") {
    return layerName !== "M5" && layerName !== "VIA45";
  }
  if (state.layerFilter === "M5") {
    return layerName === "M5";
  }
  return true;
}

function renderPdnSvg(resp) {
  const svg = dom.svg;
  while (svg.firstChild) svg.removeChild(svg.firstChild);

  const pdn = resp.pdn;
  const op = resp.operating_point;
  const nodes = pdn.nodes || [];
  const branches = pdn.branches || [];
  const pads = pdn.pads || [];
  const coords = computeNodeScreenCoords(nodes);

  // Subtle die boundary frame
  svg.appendChild(
    svgEl("rect", {
      x: 24,
      y: 16,
      width: 806,
      height: 448,
      fill: "rgba(16, 20, 27, 0.55)",
      stroke: "#232a36",
      "stroke-width": 1
    })
  );
  svg.appendChild(
    svgEl(
      "text",
      {
        x: 36,
        y: 34,
        fill: "#8d97a5",
        "font-family": "ui-monospace, Menlo, monospace",
        "font-size": 10.5,
        "letter-spacing": "0.06em"
      },
      `DIE FLOORPLAN (${resp.design.toUpperCase()}) · V_DD = ${op.supply_v.toFixed(2)} V · M5 VERTICAL STRAPS + VIA45 + M4 CELL RAILS`
    )
  );

  // 1. If unpowered islands exist, draw crisp #ff4d4d dashed island bounding boxes first.
  if (!pdn.solved && pdn.island_diagnostic) {
    for (const isl of pdn.island_diagnostic.islands) {
      const memberCoords = nodes
        .filter((n) => n.island_index === isl.index)
        .map((n) => coords[n.index]);
      if (memberCoords.length > 0) {
        const minSx = Math.min(...memberCoords.map((c) => c.sx)) - 42;
        const maxSx = Math.max(...memberCoords.map((c) => c.sx)) + 68;
        const minSy = Math.min(...memberCoords.map((c) => c.sy)) - 18;
        const maxSy = Math.max(...memberCoords.map((c) => c.sy)) + 34;
        svg.appendChild(
          svgEl("rect", {
            x: minSx,
            y: minSy,
            width: maxSx - minSx,
            height: maxSy - minSy,
            fill: "rgba(255, 77, 77, 0.08)",
            stroke: "#ff4d4d",
            "stroke-width": 1.5,
            "stroke-dasharray": "6 4"
          })
        );
        svg.appendChild(
          svgEl(
            "text",
            {
              x: minSx + 6,
              y: maxSy - 6,
              fill: "#ff4d4d",
              "font-family": "ui-monospace, Menlo, monospace",
              "font-size": 10,
              "font-weight": "700"
            },
            `UNPOWERED ISLAND #${isl.index + 1} (${isl.node_count} nodes · ${fmtNum(isl.tap_ma, 2)} mA stranded)`
          )
        );
      }
    }

    // Highlight omitted via sites where an M5 node and M4 node share (x, y) without a via!
    const viaPairs = new Set(
      branches
        .filter((b) => b.kind === "via")
        .map((b) => `${Math.min(b.a_index, b.b_index)}:${Math.max(b.a_index, b.b_index)}`)
    );
    for (const n4 of nodes) {
      if (!n4.is_island || n4.layer !== "M4") continue;
      const partner = nodes.find((m) => m.layer === "M5" && m.x === n4.x && m.y === n4.y);
      if (!partner) continue;
      const key = `${Math.min(n4.index, partner.index)}:${Math.max(n4.index, partner.index)}`;
      if (!viaPairs.has(key)) {
        const c5 = coords[partner.index];
        const c4 = coords[n4.index];
        const mx = (c5.sx + c4.sx) / 2;
        const my = (c5.sy + c4.sy) / 2;
        svg.appendChild(
          svgEl("line", {
            x1: c5.sx,
            y1: c5.sy,
            x2: c4.sx,
            y2: c4.sy,
            stroke: "#ff4d4d",
            "stroke-width": 1.6,
            "stroke-dasharray": "3 3"
          })
        );
        svg.appendChild(
          svgEl(
            "text",
            {
              x: mx - 24,
              y: my - 5,
              fill: "#ff4d4d",
              "font-family": "ui-monospace, Menlo, monospace",
              "font-size": 9.5,
              "font-weight": "700"
            },
            "MISSING VIA"
          )
        );
      }
    }
  }

  // 2. Draw branches in layer order: M4 segments -> VIA45 pillars -> M5 global straps.
  const orderedBranches = branches.slice().sort((a, b) => {
    const rank = (br) => (br.layer === "M4" ? 0 : br.kind === "via" ? 1 : 2);
    return rank(a) - rank(b);
  });

  const maxBrCurr = Math.max(0.01, pdn.max_branch_current_ma || 0.01);

  for (const br of orderedBranches) {
    const ca = coords[br.a_index];
    const cb = coords[br.b_index];
    if (!ca || !cb) continue;

    const vis =
      state.layerFilter === "all" ||
      (state.layerFilter === "M4" && br.layer === "M4") ||
      (state.layerFilter === "M5" && br.layer === "M5");
    const opacity = vis ? 1.0 : 0.14;

    const na = nodes[br.a_index];
    const nb = nodes[br.b_index];
    let strokeColor;
    if (br.is_island) {
      strokeColor = "#ff4d4d";
    } else if (!pdn.solved) {
      strokeColor = br.layer === "M5" ? "#2aa8b0" : "#5c6878";
    } else if (state.heatmapMetric === "current") {
      strokeColor = colorForCurrent(br.abs_current_ma, maxBrCurr);
    } else {
      const avgDrop = ((na.drop_mv || 0) + (nb.drop_mv || 0)) * 0.5;
      strokeColor = colorForDrop(avgDrop, op.ir_drop_warn_mv, op.ir_drop_limit_mv);
    }

    const isSelected =
      state.selection && state.selection.kind === "branch" && state.selection.index === br.index;

    const baseWidth =
      br.kind === "via"
        ? 2.4
        : br.layer === "M5"
          ? 4.8
          : 3.1;
    const currBoost =
      pdn.solved && br.abs_current_ma
        ? (br.abs_current_ma / maxBrCurr) * 2.2
        : 0;

    const g = svgEl("g", {
      class: "svg-clickable",
      opacity
    });

    if (isSelected) {
      g.appendChild(
        svgEl("line", {
          x1: ca.sx,
          y1: ca.sy,
          x2: cb.sx,
          y2: cb.sy,
          stroke: "#ffa028",
          "stroke-width": baseWidth + currBoost + 5,
          "stroke-linecap": "round",
          opacity: 0.35
        })
      );
    }

    g.appendChild(
      svgEl("line", {
        x1: ca.sx,
        y1: ca.sy,
        x2: cb.sx,
        y2: cb.sy,
        stroke: strokeColor,
        "stroke-width": baseWidth + currBoost,
        "stroke-linecap": "round",
        "stroke-dasharray": br.is_island ? "5 3" : null
      })
    );

    // Via cut square at midpoint of inter-layer vias
    if (br.kind === "via") {
      const mx = (ca.sx + cb.sx) * 0.5;
      const my = (ca.sy + cb.sy) * 0.5;
      g.appendChild(
        svgEl("rect", {
          x: mx - 4,
          y: my - 4,
          width: 8,
          height: 8,
          fill: "#0b0e13",
          stroke: strokeColor,
          "stroke-width": 1.6
        })
      );
    } else if (pdn.solved && br.abs_current_ma > maxBrCurr * 0.08 && vis) {
      // Directional current chevron pointing along conventional current flow!
      const forward = (br.current_ma || 0) >= 0;
      const p0 = forward ? ca : cb;
      const p1 = forward ? cb : ca;
      const mx = (p0.sx + p1.sx) * 0.5;
      const my = (p0.sy + p1.sy) * 0.5;
      const ang = (Math.atan2(p1.sy - p0.sy, p1.sx - p0.sx) * 180) / Math.PI;
      g.appendChild(
        svgEl("polygon", {
          points: "-5,-3.8 5,0 -5,3.8",
          fill: "#0b0e13",
          stroke: strokeColor,
          "stroke-width": 1.3,
          transform: `translate(${mx.toFixed(1)}, ${my.toFixed(1)}) rotate(${ang.toFixed(1)})`
        })
      );
      if (state.heatmapMetric === "current" || br.abs_current_ma >= maxBrCurr * 0.42) {
        const isVert = Math.abs(p1.sy - p0.sy) > Math.abs(p1.sx - p0.sx);
        g.appendChild(
          svgEl(
            "text",
            {
              x: isVert ? mx - 8 : mx,
              y: isVert ? my + 3 : my - 8,
              "text-anchor": isVert ? "end" : "middle",
              fill: "#c6cdd6",
              "font-family": "ui-monospace, Menlo, monospace",
              "font-size": 9.5
            },
            `${br.abs_current_ma.toFixed(1)}mA`
          )
        );
      }
    }

    // Invisible wide hit target for easy clicking
    g.appendChild(
      svgEl("line", {
        x1: ca.sx,
        y1: ca.sy,
        x2: cb.sx,
        y2: cb.sy,
        stroke: "transparent",
        "stroke-width": 14
      })
    );

    g.addEventListener("click", () => {
      state.selection = { kind: "branch", index: br.index };
      renderPdnSvg(state.lastResponse);
      renderTopBranchTable(state.lastResponse);
      renderTopDropTable(state.lastResponse);
      updateInspectorText();
    });

    svg.appendChild(g);
  }

  // 3. Draw nodes (M5 straps + M4 cell rails), current-tap callouts, and worst-drop reticle.
  for (const node of nodes) {
    const c = coords[node.index];
    const vis = layerVisible(node.layer);
    const opacity = vis ? 1.0 : 0.16;

    let fill;
    if (node.is_island) {
      fill = "#ff4d4d";
    } else if (!pdn.solved) {
      fill = node.layer === "M5" ? "#3ee0e8" : "#8d97a5";
    } else if (state.heatmapMetric === "current") {
      fill = colorForCurrent(node.tap_ma, Math.max(1.0, maxBrCurr * 0.6));
    } else {
      fill = colorForDrop(node.drop_mv, op.ir_drop_warn_mv, op.ir_drop_limit_mv);
    }

    const isWorst = pdn.solved && pdn.worst_node === node.name && (pdn.worst_drop_mv || 0) > 0.05;
    const isSelected =
      state.selection && state.selection.kind === "node" && state.selection.index === node.index;

    const g = svgEl("g", {
      class: "svg-clickable",
      opacity
    });

    if (isWorst) {
      const worstCol =
        resp.status === "HOTSPOT"
          ? "#ff4d4d"
          : resp.status === "WARN"
            ? "#ffa028"
            : "#3ee0e8";
      g.appendChild(
        svgEl("circle", {
          cx: c.sx,
          cy: c.sy,
          r: 15,
          fill: "none",
          stroke: worstCol,
          "stroke-width": 1.6,
          "stroke-dasharray": "4 2"
        })
      );
    }

    if (isSelected) {
      g.appendChild(
        svgEl("circle", {
          cx: c.sx,
          cy: c.sy,
          r: 12,
          fill: "none",
          stroke: "#ffa028",
          "stroke-width": 2.2
        })
      );
    }

    const r = node.layer === "M5" ? 5.8 : 6.5;
    g.appendChild(
      svgEl("circle", {
        cx: c.sx,
        cy: c.sy,
        r,
        fill: node.is_island ? "#0b0e13" : fill,
        stroke: node.is_island ? "#ff4d4d" : "#0b0e13",
        "stroke-width": node.is_island ? 2.2 : 1.5
      })
    );

    // Current-tap downward indicator & label on M4 nodes that draw gate current
    if (node.tap_ma > 0.01 && vis) {
      g.appendChild(
        svgEl(
          "text",
          {
            x: c.sx + 9,
            y: c.sy + 14,
            fill: node.is_island ? "#ff4d4d" : "#ffa028",
            "font-family": "ui-monospace, Menlo, monospace",
            "font-size": 9.5,
            "font-weight": "700"
          },
          `↓${node.tap_ma.toFixed(1)}mA`
        )
      );
    }

    // Voltage drop readout on M4 nodes (or M5 when M5 filter active)
    if (
      pdn.solved &&
      vis &&
      (node.layer === "M4" || state.layerFilter === "M5")
    ) {
      g.appendChild(
        svgEl(
          "text",
          {
            x: c.sx + 9,
            y: c.sy + 3,
            fill: isWorst ? "#ffffff" : "#c6cdd6",
            "font-family": "ui-monospace, Menlo, monospace",
            "font-size": isWorst ? 10.5 : 9.5,
            "font-weight": isWorst ? "700" : "400"
          },
          `-${node.drop_mv.toFixed(1)}mV`
        )
      );
    }

    g.addEventListener("click", () => {
      state.selection = { kind: "node", index: node.index };
      renderPdnSvg(state.lastResponse);
      renderTopDropTable(state.lastResponse);
      renderPowerSection(state.lastResponse);
      updateInspectorText();
    });

    svg.appendChild(g);
  }

  // 4. Draw C4 Supply Pads (rotated diamonds on M5 corners/edges with delivered current!)
  for (const pad of pads) {
    const c = coords[pad.node_index];
    if (!c) continue;
    const g = svgEl("g", { class: "svg-clickable" });
    const padColor = pad.kind === "ideal" ? "#3ee0e8" : "#ffa028";
    g.appendChild(
      svgEl("rect", {
        x: c.sx - 8,
        y: c.sy - 8,
        width: 16,
        height: 16,
        fill: "#0b0e13",
        stroke: padColor,
        "stroke-width": 2.2,
        transform: `rotate(45 ${c.sx} ${c.sy})`
      })
    );
    g.appendChild(
      svgEl("circle", {
        cx: c.sx,
        cy: c.sy,
        r: 3,
        fill: padColor
      })
    );

    const tag = pad.label || (pad.kind === "ideal" ? "PAD" : "THV");
    const currStr =
      pdn.solved && pad.current_ma !== null
        ? ` +${pad.current_ma.toFixed(1)}mA`
        : "";
    const labelY = c.sy < 120 ? c.sy - 14 : c.sy - 13;
    g.appendChild(
      svgEl(
        "text",
        {
          x: c.sx,
          y: labelY,
          "text-anchor": "middle",
          fill: padColor,
          "font-family": "ui-monospace, Menlo, monospace",
          "font-size": 10,
          "font-weight": "700"
        },
        `${tag}${currStr}`
      )
    );

    g.addEventListener("click", () => {
      state.selection = { kind: "node", index: pad.node_index };
      renderPdnSvg(state.lastResponse);
      updateInspectorText();
    });
    svg.appendChild(g);
  }

  // 5. Right-side Stack Cross-Section & KCL Power Conservation Blueprint Card
  renderSvgLedgerSidebar(svg, resp);
}

function renderSvgLedgerSidebar(svg, resp) {
  const pdn = resp.pdn;
  const pwr = resp.power.report_summary.design;
  const x0 = 848;
  const w = 310;

  svg.appendChild(
    svgEl("rect", {
      x: x0,
      y: 16,
      width: w,
      height: 448,
      fill: "#10141b",
      stroke: "#232a36",
      "stroke-width": 1
    })
  );

  svg.appendChild(
    svgEl(
      "text",
      {
        x: x0 + 14,
        y: 38,
        fill: "#ffa028",
        "font-family": "ui-monospace, Menlo, monospace",
        "font-size": 11,
        "font-weight": "700",
        "letter-spacing": "0.07em"
      },
      "PDN STACK & KCL POWER LEDGER"
    )
  );

  // Stack diagram tiers
  const tiers = [
    {
      y: 54,
      title: "C4 BUMP PADS",
      color: "#3ee0e8",
      meta: `${pdn.pad_count} pad(s) @ ${pdn.reference_v.toFixed(2)} V`
    },
    {
      y: 102,
      title: "M5 GLOBAL STRAPS",
      color: "#2aa8b0",
      meta: "vertical thick metal distribution"
    },
    {
      y: 150,
      title: "VIA45 ARRAY",
      color: "#ffa028",
      meta: `${pdn.via_count} inter-layer via(s)`
    },
    {
      y: 198,
      title: "M4 STD-CELL RAILS",
      color: "#cc7d1a",
      meta: `${pdn.segment_count} total metal segments`
    },
    {
      y: 246,
      title: "LIBERTY GATE TAPS",
      color: "#c6cdd6",
      meta: `I_tap = ${(pwr.total_w * 1e3).toFixed(2)} mW / V_dd`
    }
  ];

  for (let i = 0; i < tiers.length; i++) {
    const t = tiers[i];
    svg.appendChild(
      svgEl("rect", {
        x: x0 + 14,
        y: t.y,
        width: w - 28,
        height: 36,
        fill: "#161b24",
        stroke: t.color,
        "stroke-width": 1
      })
    );
    svg.appendChild(
      svgEl(
        "text",
        {
          x: x0 + 24,
          y: t.y + 15,
          fill: t.color,
          "font-family": "ui-monospace, Menlo, monospace",
          "font-size": 10.5,
          "font-weight": "700"
        },
        t.title
      )
    );
    svg.appendChild(
      svgEl(
        "text",
        {
          x: x0 + 24,
          y: t.y + 29,
          fill: "#8d97a5",
          "font-family": "ui-monospace, Menlo, monospace",
          "font-size": 10
        },
        t.meta
      )
    );
    if (i < tiers.length - 1) {
      svg.appendChild(
        svgEl("line", {
          x1: x0 + w / 2,
          y1: t.y + 36,
          x2: x0 + w / 2,
          y2: tiers[i + 1].y,
          stroke: "#8d97a5",
          "stroke-width": 1.2
        })
      );
    }
  }

  // Conservation ledger box
  const ly = 298;
  svg.appendChild(
    svgEl("rect", {
      x: x0 + 14,
      y: ly,
      width: w - 28,
      height: 152,
      fill: "#0b0e13",
      stroke: pdn.solved ? "#2aa8b0" : "#ff4d4d",
      "stroke-width": 1
    })
  );

  if (pdn.solved && pdn.balance) {
    const b = pdn.balance;
    const rows = [
      ["I_pads delivered", `${b.pad_current_ma.toFixed(3)} mA`, "#3ee0e8"],
      ["I_taps drawn", `${b.tap_current_ma.toFixed(3)} mA`, "#c6cdd6"],
      ["P_pads supplied", `${b.pad_power_mw.toFixed(3)} mW`, "#3ee0e8"],
      ["P_taps at V_node", `${b.tap_power_mw.toFixed(3)} mW`, "#c6cdd6"],
      ["Mesh I²R loss", `${b.branch_loss_mw.toFixed(4)} mW`, "#ffa028"],
      ["Pkg Thevenin I²R", `${b.thevenin_loss_mw.toFixed(4)} mW`, "#ffa028"]
    ];
    svg.appendChild(
      svgEl(
        "text",
        {
          x: x0 + 24,
          y: ly + 19,
          fill: "#3ee0e8",
          "font-family": "ui-monospace, Menlo, monospace",
          "font-size": 10,
          "font-weight": "700"
        },
        b.conserves_current && b.balances_power
          ? "✓ KCL & TELLEGEN POWER CONSERVED"
          : "! CONSERVATION DRIFT"
      )
    );
    rows.forEach(([label, val, col], idx) => {
      const ry = ly + 39 + idx * 18;
      svg.appendChild(
        svgEl(
          "text",
          {
            x: x0 + 24,
            y: ry,
            fill: "#8d97a5",
            "font-family": "ui-monospace, Menlo, monospace",
            "font-size": 10
          },
          label
        )
      );
      svg.appendChild(
        svgEl(
          "text",
          {
            x: x0 + w - 24,
            y: ry,
            "text-anchor": "end",
            fill: col,
            "font-family": "ui-monospace, Menlo, monospace",
            "font-size": 10,
            "font-weight": "700"
          },
          val
        )
      );
    });
  } else {
    svg.appendChild(
      svgEl(
        "text",
        {
          x: x0 + 24,
          y: ly + 24,
          fill: "#ff4d4d",
          "font-family": "ui-monospace, Menlo, monospace",
          "font-size": 10.5,
          "font-weight": "700"
        },
        "✕ DC SOLVE REFUSED (UNPOWERED)"
      )
    );
    const lines = [
      "power_ir::pdn runs BFS reachability",
      "from supply pads prior to matrix",
      "assembly so singular conductance",
      "sub-blocks are caught deterministically.",
      "",
      "Click 'Stitch Missing Vias (ECO)'",
      "above to connect VIA45 and solve."
    ];
    lines.forEach((ln, idx) => {
      svg.appendChild(
        svgEl(
          "text",
          {
            x: x0 + 24,
            y: ly + 46 + idx * 15,
            fill: idx >= 5 ? "#ffa028" : "#c6cdd6",
            "font-family": "ui-monospace, Menlo, monospace",
            "font-size": 9.8
          },
          ln
        )
      );
    });
  }
}

function updateInspectorText() {
  const resp = state.lastResponse;
  if (!resp || !state.selection) {
    dom.inspectorText.textContent =
      "Click any PDN rail node, metal strap, inter-layer via, or C4 supply pad to inspect solved voltages, KCL residuals, branch currents, and mapped gate instances.";
    dom.inspectorRight.textContent = "";
    return;
  }

  const pdn = resp.pdn;
  if (state.selection.kind === "node") {
    const n = pdn.nodes[state.selection.index];
    if (!n) return;
    const instInfo =
      n.instances && n.instances.length > 0
        ? `instances: [${n.instances.join(", ")}]`
        : "no direct gate taps";
    if (n.is_island) {
      dom.inspectorText.textContent = `NODE ${n.name} (${n.layer}) · UNPOWERED ISLAND #${(n.island_index || 0) + 1} · stranded I_tap = ${fmtNum(n.tap_ma, 3)} mA · ${instInfo}`;
      dom.inspectorRight.textContent = `pos (${n.x}, ${n.y}) µm`;
    } else if (pdn.solved) {
      const padTag = n.is_pad
        ? ` · ${n.pad_kind.toUpperCase()} PAD (+${fmtNum(n.pad_amps_ma, 2)} mA)`
        : "";
      dom.inspectorText.textContent = `NODE ${n.name} (${n.layer}) · V = ${fmtNum(n.volts, 5)} V · drop = ${fmtNum(n.drop_mv, 2)} mV (${fmtNum(n.drop_pct, 2)}%) · I_tap = ${fmtNum(n.tap_ma, 3)} mA${padTag} · ${instInfo}`;
      dom.inspectorRight.textContent = `KCL residual ${fmtSci(n.residual_a)} A`;
    } else {
      dom.inspectorText.textContent = `NODE ${n.name} (${n.layer}) · reachable from pad · I_tap = ${fmtNum(n.tap_ma, 3)} mA · ${instInfo}`;
      dom.inspectorRight.textContent = `pos (${n.x}, ${n.y}) µm`;
    }
  } else if (state.selection.kind === "branch") {
    const br = pdn.branches[state.selection.index];
    if (!br) return;
    if (pdn.solved) {
      const flow = (br.current_ma || 0) >= 0 ? `${br.a} → ${br.b}` : `${br.b} → ${br.a}`;
      dom.inspectorText.textContent = `${br.kind.toUpperCase()} #${br.index} (${br.layer}) · ${flow} · R = ${fmtNum(br.resistance_ohm, 3)} Ω · |I| = ${fmtNum(br.abs_current_ma, 3)} mA · ΔV = ${fmtNum(br.drop_mv, 2)} mV · I²R = ${fmtNum(br.loss_uw, 2)} µW`;
      dom.inspectorRight.textContent = `conductance ${(1.0 / br.resistance_ohm).toFixed(2)} S`;
    } else {
      dom.inspectorText.textContent = `${br.kind.toUpperCase()} #${br.index} (${br.layer}) · ${br.a} ↔ ${br.b} · R = ${fmtNum(br.resistance_ohm, 3)} Ω${br.is_island ? " · ON UNPOWERED ISLAND" : ""}`;
      dom.inspectorRight.textContent = "";
    }
  }
}

function renderTopDropTable(resp) {
  const pdn = resp.pdn;
  const op = resp.operating_point;
  const tbody = dom.topDropsTbody;
  while (tbody.firstChild) tbody.removeChild(tbody.firstChild);

  if (!pdn.solved) {
    dom.dropTableMeta.textContent = "solve halted by unpowered island";
    const tr = document.createElement("tr");
    const td = document.createElement("td");
    td.colSpan = 7;
    td.style.color = "var(--neon-red)";
    td.textContent =
      "Unpowered island detected before CG solve — repair missing VIA45 connection to rank node IR drops.";
    tr.appendChild(td);
    tbody.appendChild(tr);
    return;
  }

  dom.dropTableMeta.textContent = `top ${pdn.top_drop_nodes.length} of ${pdn.node_count} nodes`;
  for (const row of pdn.top_drop_nodes) {
    const tr = document.createElement("tr");
    const isSel =
      state.selection &&
      state.selection.kind === "node" &&
      state.selection.index === row.node_index;
    if (isSel) tr.classList.add("row-selected");
    else if (row.drop_mv > op.ir_drop_limit_mv) tr.classList.add("row-hotspot");

    const dropClass =
      row.drop_mv > op.ir_drop_limit_mv
        ? "val-red"
        : row.drop_mv > op.ir_drop_warn_mv
          ? "val-orange"
          : "val-cyan";

    const cells = [
      { text: String(row.rank) },
      { text: row.node },
      { text: row.layer },
      { text: fmtNum(row.volts, 4), cls: "num" },
      { text: fmtNum(row.drop_mv, 2), cls: `num ${dropClass}` },
      { text: `${fmtNum(row.drop_pct, 2)}%`, cls: "num" },
      { text: fmtNum(row.tap_ma, 2), cls: "num" }
    ];
    for (const c of cells) {
      const td = document.createElement("td");
      if (c.cls) td.className = c.cls;
      td.textContent = c.text;
      tr.appendChild(td);
    }
    tr.addEventListener("click", () => {
      state.selection = { kind: "node", index: row.node_index };
      renderPdnSvg(state.lastResponse);
      renderTopDropTable(state.lastResponse);
      updateInspectorText();
    });
    tbody.appendChild(tr);
  }
}

function renderTopBranchTable(resp) {
  const pdn = resp.pdn;
  const tbody = dom.topBranchesTbody;
  while (tbody.firstChild) tbody.removeChild(tbody.firstChild);

  if (!pdn.solved) {
    dom.branchTableMeta.textContent = "solve halted by unpowered island";
    const tr = document.createElement("tr");
    const td = document.createElement("td");
    td.colSpan = 7;
    td.style.color = "var(--fog-400)";
    td.textContent = "No branch currents recovered while unpowered island exists.";
    tr.appendChild(td);
    tbody.appendChild(tr);
    return;
  }

  dom.branchTableMeta.textContent = `top ${pdn.top_branches.length} of ${pdn.branch_count} branches`;
  for (const row of pdn.top_branches) {
    const tr = document.createElement("tr");
    const isSel =
      state.selection &&
      state.selection.kind === "branch" &&
      state.selection.index === row.branch_index;
    if (isSel) tr.classList.add("row-selected");

    const cells = [
      { text: String(row.rank) },
      { text: `${row.from} → ${row.to}` },
      { text: `${row.layer} (${row.kind})` },
      { text: fmtNum(row.resistance_ohm, 2), cls: "num" },
      { text: fmtNum(row.abs_current_ma, 2), cls: "num val-orange" },
      { text: fmtNum(row.drop_mv, 2), cls: "num" },
      { text: fmtNum(row.loss_uw, 1), cls: "num" }
    ];
    for (const c of cells) {
      const td = document.createElement("td");
      if (c.cls) td.className = c.cls;
      td.textContent = c.text;
      tr.appendChild(td);
    }
    tr.addEventListener("click", () => {
      state.selection = { kind: "branch", index: row.branch_index };
      renderPdnSvg(state.lastResponse);
      renderTopBranchTable(state.lastResponse);
      updateInspectorText();
    });
    tbody.appendChild(tr);
  }
}

function renderPowerSection(resp) {
  const summary = resp.power.report_summary;
  dom.powerSchemaBadge.textContent = `schema: ${summary.schema} · library: ${resp.library} (${resp.liberty_info.cell_count} cells)`;

  // Hierarchy rollup cards
  const strip = dom.hierarchyStrip;
  while (strip.firstChild) strip.removeChild(strip.firstChild);

  const groups =
    summary.hierarchy && summary.hierarchy.length > 0
      ? summary.hierarchy
      : [{ path: "(design total)", instance_count: summary.total_count, ...summary.design }];

  for (const g of groups) {
    const totMw = g.total_w * 1e3;
    const swMw = g.switching_w * 1e3;
    const intMw = g.internal_w * 1e3;
    const leakMw = g.leakage_w * 1e3;
    const denom = totMw > 0 ? totMw : 1;

    const card = document.createElement("div");
    card.className = "hier-card";

    const head = document.createElement("div");
    head.className = "hier-head";
    const pathSpan = document.createElement("span");
    pathSpan.className = "hier-path";
    pathSpan.textContent = `${g.path}/ (${g.instance_count})`;
    const totSpan = document.createElement("span");
    totSpan.className = "hier-total";
    totSpan.textContent = `${fmtNum(totMw, 2)} mW`;
    head.appendChild(pathSpan);
    head.appendChild(totSpan);

    const bar = document.createElement("div");
    bar.className = "hier-bar";
    const segSw = document.createElement("span");
    segSw.className = "bar-seg-sw";
    segSw.style.width = `${((swMw / denom) * 100).toFixed(1)}%`;
    const segInt = document.createElement("span");
    segInt.className = "bar-seg-int";
    segInt.style.width = `${((intMw / denom) * 100).toFixed(1)}%`;
    const segLeak = document.createElement("span");
    segLeak.className = "bar-seg-leak";
    segLeak.style.width = `${((leakMw / denom) * 100).toFixed(1)}%`;
    bar.appendChild(segSw);
    bar.appendChild(segInt);
    bar.appendChild(segLeak);

    const sub = document.createElement("div");
    sub.className = "hier-sub";
    const s1 = document.createElement("span");
    s1.textContent = `sw ${fmtNum(swMw, 2)} · int ${fmtNum(intMw, 2)}`;
    const s2 = document.createElement("span");
    s2.textContent = `leak ${fmtNum(leakMw, 2)} mW`;
    sub.appendChild(s1);
    sub.appendChild(s2);

    card.appendChild(head);
    card.appendChild(bar);
    card.appendChild(sub);
    strip.appendChild(card);
  }

  // Per-instance table
  const tbody = dom.powerInstancesTbody;
  while (tbody.firstChild) tbody.removeChild(tbody.firstChild);

  const nodeIndexByName = new Map();
  for (const n of resp.pdn.nodes) {
    nodeIndexByName.set(n.name, n.index);
  }

  for (const inst of resp.power.instances) {
    const tr = document.createElement("tr");
    const mappedIdx = nodeIndexByName.get(inst.pdn_node);
    const isSel =
      state.selection &&
      state.selection.kind === "node" &&
      state.selection.index === mappedIdx;
    if (isSel) tr.classList.add("row-selected");

    const plainCells = [
      { text: String(inst.rank) },
      { text: inst.instance },
      { text: inst.cell, cls: "val-cyan" },
      { text: inst.pdn_node },
      { text: inst.driven_net || "--" },
      { text: fmtNum(inst.driven_load_pf, 2), cls: "num" },
      { text: fmtNum(inst.leakage_uw, 1), cls: "num" },
      { text: fmtNum(inst.internal_uw, 1), cls: "num" },
      { text: fmtNum(inst.switching_uw, 1), cls: "num" },
      { text: fmtNum(inst.total_mw, 3), cls: "num val-orange" },
      { text: fmtNum(inst.tap_ma, 3), cls: "num" }
    ];
    for (const c of plainCells) {
      const td = document.createElement("td");
      if (c.cls) td.className = c.cls;
      td.textContent = c.text;
      tr.appendChild(td);
    }

    // Share bar column
    const shareTd = document.createElement("td");
    shareTd.className = "num";
    const wrap = document.createElement("span");
    wrap.className = "share-bar-wrap";
    const pctSpan = document.createElement("span");
    pctSpan.textContent = `${fmtNum(inst.share_pct, 1)}%`;
    const track = document.createElement("span");
    track.className = "share-mini-track";
    const fill = document.createElement("span");
    fill.className = "share-mini-fill";
    fill.style.width = `${Math.min(100, Math.max(0, inst.share_pct)).toFixed(1)}%`;
    track.appendChild(fill);
    wrap.appendChild(pctSpan);
    wrap.appendChild(track);
    shareTd.appendChild(wrap);
    tr.appendChild(shareTd);

    tr.addEventListener("click", () => {
      if (mappedIdx !== undefined) {
        state.selection = { kind: "node", index: mappedIdx };
        renderPdnSvg(state.lastResponse);
        renderTopDropTable(state.lastResponse);
        renderPowerSection(state.lastResponse);
        updateInspectorText();
      }
    });
    tbody.appendChild(tr);
  }
}

function attachEvents() {
  for (const btn of dom.presetBtns) {
    btn.addEventListener("click", () => {
      loadPreset(btn.dataset.preset);
    });
  }

  const onVddInput = (rawVal) => {
    const v = parseFloat(rawVal);
    if (!Number.isFinite(v) || v <= 0) return;
    state.supplyV = v;
    dom.vddSlider.value = String(Math.max(0.65, Math.min(1.20, v)));
    dom.vddNumber.value = v.toFixed(2);
    updateCornerReadout();
    flushEditorToState();
    requestAnalysis();
  };

  dom.vddSlider.addEventListener("input", () => onVddInput(dom.vddSlider.value));
  dom.vddNumber.addEventListener("change", () => onVddInput(dom.vddNumber.value));

  const onToggleInput = (rawVal) => {
    const s = parseFloat(rawVal);
    if (!Number.isFinite(s) || s < 0) return;
    state.toggleScale = s;
    dom.toggleSlider.value = String(Math.max(0.05, Math.min(3.0, s)));
    dom.toggleNumber.value = s.toFixed(2);
    updateCornerReadout();
    flushEditorToState();
    requestAnalysis();
  };

  dom.toggleSlider.addEventListener("input", () => onToggleInput(dom.toggleSlider.value));
  dom.toggleNumber.addEventListener("change", () => onToggleInput(dom.toggleNumber.value));

  const setBoundary = (b) => {
    state.boundary = b;
    dom.boundaryClampBtn.classList.toggle("active", b === "clamp");
    dom.boundaryExtrapBtn.classList.toggle("active", b === "extrapolate");
    flushEditorToState();
    requestAnalysis();
  };
  dom.boundaryClampBtn.addEventListener("click", () => setBoundary("clamp"));
  dom.boundaryExtrapBtn.addEventListener("click", () => setBoundary("extrapolate"));

  dom.resetPresetBtn.addEventListener("click", () => {
    loadPreset(state.presetKey);
  });

  dom.stitchViaBtn.addEventListener("click", () => {
    stitchMissingVias();
  });

  for (const btn of dom.metricBtns) {
    btn.addEventListener("click", () => {
      state.heatmapMetric = btn.dataset.metric;
      for (const b of dom.metricBtns) {
        b.classList.toggle("active", b.dataset.metric === state.heatmapMetric);
      }
      if (state.lastResponse) renderPdnSvg(state.lastResponse);
    });
  }

  for (const btn of dom.layerBtns) {
    btn.addEventListener("click", () => {
      state.layerFilter = btn.dataset.layer;
      for (const b of dom.layerBtns) {
        b.classList.toggle("active", b.dataset.layer === state.layerFilter);
      }
      if (state.lastResponse) renderPdnSvg(state.lastResponse);
    });
  }

  for (const btn of dom.tabBtns) {
    btn.addEventListener("click", () => {
      flushEditorToState();
      state.activeTab = btn.dataset.tab;
      for (const t of dom.tabBtns) {
        const active = t.dataset.tab === state.activeTab;
        t.classList.toggle("active", active);
        t.setAttribute("aria-selected", active ? "true" : "false");
      }
      syncEditorFromState();
    });
  }

  dom.reanalyzeBtn.addEventListener("click", () => {
    flushEditorToState();
    requestAnalysis();
  });

  dom.sourceEditor.addEventListener("keydown", (ev) => {
    if ((ev.metaKey || ev.ctrlKey) && ev.key === "Enter") {
      ev.preventDefault();
      flushEditorToState();
      requestAnalysis();
    }
  });

  dom.copyReportBtn.addEventListener("click", async () => {
    if (!state.lastResponse) return;
    const text = JSON.stringify(state.lastResponse.power.report_summary, null, 2);
    try {
      await navigator.clipboard.writeText(text);
      const prev = dom.copyReportBtn.textContent;
      dom.copyReportBtn.textContent = "Copied power-report/1!";
      setTimeout(() => {
        dom.copyReportBtn.textContent = prev;
      }, 1400);
    } catch (_e) {
      // Clipboard blocked in non-secure context; ignore silently.
    }
  });
}

function initWorker() {
  const workerUrl = new URL("./assets/workbench-worker.js", window.location.href);
  const wasmUrl = new URL("./assets/wasm/power_ir_wasm.wasm", window.location.href).href;
  const worker = new Worker(workerUrl);
  state.worker = worker;

  worker.onmessage = (ev) => {
    const msg = ev.data || {};
    if (msg.type === "ready") {
      state.wasmBytes = msg.wasmBytes || 0;
      return;
    }
    if (msg.id === state.inFlightId) {
      state.inFlightId = null;
      if (msg.type === "result") {
        if (msg.wasmBytes) state.wasmBytes = msg.wasmBytes;
        renderResponse(msg.response, msg.wallMs || 0);
      } else if (msg.type === "error") {
        showError(msg.error || "Unknown WASM execution failure");
      }
      if (state.queuedPayload !== null) {
        const next = state.queuedPayload;
        state.queuedPayload = null;
        dispatchPayload(next);
      }
    }
  };

  worker.onerror = (err) => {
    state.inFlightId = null;
    showError(`Worker error: ${err.message || "failed to start Web Worker"}`);
  };

  worker.postMessage({ id: 0, type: "init", wasmUrl });
}

document.addEventListener("DOMContentLoaded", () => {
  bindDom();
  attachEvents();
  initWorker();
  loadPreset("corner_pad_asic");
});
