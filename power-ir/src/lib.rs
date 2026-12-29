//! `power-ir` — clean-room MIT Rust static/dynamic power analyzer,
//! resistive/transient PDN IR-drop solver, and electromigration margin checker.
//!
//! Modules:
//! - [`liberty`]: reader for the power-related subset of Liberty cell libraries.
//! - [`pdn`]: resistive PDN model, its DC IR-drop solve and its transient
//!   solve with capacitance, supply inductance and load waveforms.
//! - [`power`]: gate-level leakage, internal and switching power of a mapped
//!   netlist.
//! - [`spef`]: reader for the net parasitics of IEEE 1481 SPEF and their
//!   annotation of a `power` netlist.
//! - [`verilog`]: reader of a mapped structural Verilog module into a `power`
//!   netlist.
//! - [`wavequery`]: annotate netlist activity from VCD and FST summaries.

pub mod liberty;
pub mod pdn;
pub mod power;
pub mod spef;
pub mod verilog;
pub mod wavequery;
