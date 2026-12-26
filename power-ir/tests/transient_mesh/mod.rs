//! The transient fixture shared by the PDN transient integration tests.

use power_ir::pdn::transient::Dynamics;
use power_ir::pdn::{Model, NodeId};

/// Step of the grid the transient fixture is written for, in seconds.
pub const MESH_STEP: f64 = 0.05e-9;
/// Steps the transient fixture is run for.
pub const MESH_STEPS: usize = 24;

/// A transient fixture: two 4x3 layers of segments tied by five vias, with
/// three ideal capacitances and one behind a series resistance, an RLC supply
/// on `M9[3,0]`, a Thevenin pad on `M5[0,2]`, an ideal pad on `M9[0,0]`, two
/// constant taps and two piecewise-linear ramps whose breakpoints lie on the
/// grid of `step`.
pub fn transient_mesh(step: f64) -> (Model, Dynamics, Vec<NodeId>) {
    let mut model = Model::new();
    let mut nodes = Vec::new();
    for layer in ["M9", "M5"] {
        for r in 0..4 {
            for c in 0..3 {
                nodes.push(model.add_node(format!("{layer}[{r},{c}]")));
            }
        }
    }
    let at = |r: usize, c: usize, layer: usize| nodes[layer * 12 + r * 3 + c];
    let mut ohms = 0x5eed_u64;
    let mut next_ohms = || {
        ohms = ohms
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        0.005 + 0.015 * ((ohms >> 11) as f64 / (1u64 << 53) as f64)
    };
    for layer in 0..2 {
        for r in 0..4 {
            for c in 0..3 {
                if c + 1 < 3 {
                    model.add_segment(at(r, c, layer), at(r, c + 1, layer), next_ohms());
                }
                if r + 1 < 4 {
                    model.add_segment(at(r, c, layer), at(r + 1, c, layer), next_ohms());
                }
            }
        }
    }
    for (r, c) in [(0, 0), (1, 2), (2, 1), (3, 0), (3, 2)] {
        model.add_via(at(r, c, 0), at(r, c, 1), 0.002);
    }
    model.add_ideal_pad(at(0, 0, 0), 1.0);
    model.add_thevenin_pad(at(0, 2, 1), 1.0, 0.02);
    model.add_current_sink(at(2, 0, 1), 0.3);
    model.add_current_sink(at(1, 1, 0), 0.2);
    let mut dynamics = Dynamics::new();
    dynamics.add_supply(at(3, 0, 0), 0.98, 0.01, 1e-8);
    dynamics.add_capacitor(at(1, 1, 1), 5e-8, 0.0);
    dynamics.add_capacitor(at(2, 2, 1), 5e-8, 0.0);
    dynamics.add_capacitor(at(0, 1, 1), 5e-8, 0.0);
    dynamics.add_capacitor(at(2, 0, 0), 2.5e-8, 0.003);
    dynamics.add_waveform(
        at(3, 2, 1),
        vec![
            (0.0, 0.0),
            (4.0 * step, 0.0),
            (9.0 * step, 0.6),
            (14.0 * step, 0.6),
            (19.0 * step, 0.1),
            (24.0 * step, 0.3),
        ],
    );
    dynamics.add_waveform(
        at(2, 2, 0),
        vec![
            (0.0, 0.1),
            (7.0 * step, 0.1),
            (12.0 * step, -0.2),
            (17.0 * step, 0.4),
            (24.0 * step, 0.2),
        ],
    );
    (model, dynamics, nodes)
}
