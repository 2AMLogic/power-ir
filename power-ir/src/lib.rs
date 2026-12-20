//! `power-ir` — clean-room mit rust static/dynamic power analyzer, resistive/transient pdn ir-drop solver, and electromigration margin checker.
//!
//! - [`liberty`]: reader for the power-related subset of Liberty cell libraries.

pub mod liberty;

#[cfg(test)]
mod tests {
    #[test]
    fn skeleton_builds() {
        assert_eq!(2 + 2, 4);
    }
}
