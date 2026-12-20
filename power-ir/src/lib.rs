//! `power-ir` — clean-room MIT Rust static/dynamic power analyzer,
//! resistive/transient PDN IR-drop solver, and electromigration margin checker.
//!
//! Modules:
//! - [`liberty`]: reader for the power-related subset of Liberty cell libraries.
//! - [`pdn`]: resistive PDN model and its DC IR-drop solve.

pub mod liberty;
pub mod pdn;
