//! The DC solve on a generated grid of about ten thousand nodes. Larger sizes
//! and the `psm` comparison are recorded in `docs/pdn-scaling.md`.

use std::time::{Duration, Instant};

use power_ir::pdn::SolveOptions;

#[path = "common/grid.rs"]
mod grid;

use grid::Grid;

/// Far above the few seconds a debug build needs on a loaded shared runner.
const TIME_BUDGET: Duration = Duration::from_secs(300);

/// 71 rails and straps, with sixteen pads and with one.
const GRIDS: [Grid; 2] = [
    Grid {
        straps: 71,
        pad_pitch: 16,
        pad_offset: 8,
        mean_load_amps: 20e-6,
    },
    Grid {
        straps: 71,
        pad_pitch: 71,
        pad_offset: 35,
        mean_load_amps: 2e-6,
    },
];

#[test]
fn a_generated_grid_converges_and_repeats_bit_for_bit() {
    let start = Instant::now();
    let options = SolveOptions::default();
    for grid in GRIDS {
        let (model, _) = grid.network(None);
        assert!(model.node_count() >= 10_000, "{}", model.node_count());
        assert_eq!(model.pads().len(), grid.pad_count());
        let solution = model.solve(&options).expect("the grid solves");
        assert!(solution.residual_norm() <= options.tolerance * solution.rhs_norm());
        assert!(solution.iterations() < options.max_iterations);

        // Kirchhoff's current law, evaluated here from the model: what flows
        // out of every node without a pad is what its load leaves over.
        let volts: Vec<f64> = solution.voltages().map(|(_, v)| v).collect();
        let mut residual = vec![0.0; model.node_count()];
        for branch in model.branches() {
            let (a, b) = (branch.a.index(), branch.b.index());
            let amps = (volts[a] - volts[b]) / branch.resistance;
            residual[a] += amps;
            residual[b] -= amps;
        }
        for tap in model.current_taps() {
            residual[tap.node.index()] += tap.current;
        }
        for pad in model.pads() {
            residual[pad.node().index()] = 0.0;
        }
        let norm = residual.iter().map(|r| r * r).sum::<f64>().sqrt();
        // Twice the tolerance, for the rounding of this second evaluation.
        assert!(
            norm <= 2.0 * options.tolerance * solution.rhs_norm(),
            "{norm} A"
        );

        // A fresh build and solve of the same grid.
        let (again, _) = grid.network(None);
        let repeat = again.solve(&options).expect("the grid solves again");
        assert_eq!(repeat.iterations(), solution.iterations());
        let bits = |v: f64| v.to_bits();
        assert!(repeat
            .voltages()
            .map(|(_, v)| bits(v))
            .eq(volts.iter().copied().map(bits)));
    }
    assert!(start.elapsed() < TIME_BUDGET, "{:?}", start.elapsed());
}
