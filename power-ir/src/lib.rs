//! `power-ir` — clean-room MIT Rust static/dynamic power analyzer,
//! resistive/transient PDN IR-drop solver, and electromigration margin checker.
//!
//! Modules:
//! - [`em`]: temperature-adjusted wire and via checks and a combined IR/EM report.
//! - [`liberty`]: reader for the power-related subset of Liberty cell libraries.
//! - [`pdn`]: resistive PDN model, its DC IR-drop solve and its transient
//!   solve with capacitance, supply inductance and load waveforms.
//! - [`power`]: gate-level leakage, internal and switching power of a mapped
//!   netlist.

pub mod em;
pub mod liberty;
pub mod pdn;
pub mod power;
