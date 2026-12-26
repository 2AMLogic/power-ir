//! Analytical checks for the transient PDN solver.
//!
//! Every expected voltage is a closed form derived by hand, and every bound
//! is evaluated from the method's own amplification factor, so the solver is
//! never compared against its own arithmetic.

mod transient_mesh;

use power_ir::pdn::transient::{
    DynamicKind, DynamicRef, Dynamics, Method, TransientError, TransientField, TransientOptions,
    TransientResult, Waveform, MAX_STEPS,
};
use power_ir::pdn::{Field, Model, NodeId, SolveError, SolveOptions};
use transient_mesh::{transient_mesh, MESH_STEP, MESH_STEPS};

/// Stage split of TR-BDF2 and its BDF2 coefficients, as the module documents
/// them.
const GAMMA: f64 = 2.0 - std::f64::consts::SQRT_2;
const D0: f64 = (2.0 - GAMMA) / (1.0 - GAMMA);
const D1: f64 = -1.0 / (GAMMA * (1.0 - GAMMA));
const D2: f64 = (1.0 - GAMMA) / GAMMA;
const METHODS: [Method; 2] = [Method::BackwardEuler, Method::TrBdf2];

fn options(method: Method, step: f64, stop: f64) -> TransientOptions {
    TransientOptions {
        method,
        step,
        stop,
        solve: SolveOptions::default(),
        max_items: usize::MAX,
    }
}

/// A minimal complex number, for the amplification factors at complex decay
/// rates.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Complex {
    re: f64,
    im: f64,
}

impl Complex {
    fn new(re: f64, im: f64) -> Self {
        Self { re, im }
    }

    fn abs(self) -> f64 {
        self.re.hypot(self.im)
    }

    fn exp(self) -> Self {
        let scale = self.re.exp();
        Self::new(scale * self.im.cos(), scale * self.im.sin())
    }

    fn scale(self, k: f64) -> Self {
        Self::new(self.re * k, self.im * k)
    }

    fn add(self, other: Self) -> Self {
        Self::new(self.re + other.re, self.im + other.im)
    }

    fn sub(self, other: Self) -> Self {
        Self::new(self.re - other.re, self.im - other.im)
    }

    fn div(self, other: Self) -> Self {
        let denominator = other.re * other.re + other.im * other.im;
        Self::new(
            (self.re * other.re + self.im * other.im) / denominator,
            (self.im * other.re - self.re * other.im) / denominator,
        )
    }
}

impl std::ops::Neg for Complex {
    type Output = Self;

    fn neg(self) -> Self {
        Self::new(-self.re, -self.im)
    }
}

/// The amplification factor `x_new / x_old` of a method for `x' = -lambda x`
/// with `z = lambda h`.
fn amplification(method: Method, z: Complex) -> Complex {
    let one = Complex::new(1.0, 0.0);
    match method {
        Method::BackwardEuler => one.div(one.add(z)),
        Method::TrBdf2 => {
            let stage = one
                .sub(z.scale(GAMMA / 2.0))
                .div(one.add(z.scale(GAMMA / 2.0)));
            stage
                .scale(-D1)
                .sub(Complex::new(D2, 0.0))
                .div(Complex::new(D0, 0.0).add(z))
        }
    }
}

/// The error bound of the module documentation for a run of `euler` steps of
/// backward Euler and `trbdf2` steps of TR-BDF2. From
/// `|a^n - b^n| <= |a - b| (1 - m^n) / (1 - m)` with `m = max(|a|, |b|)`, a
/// mode contributes
/// `|c_k| [ |r_BE - e^{-z}| (1 - m_BE^euler) / (1 - m_BE) + |r_TR - e^{-z}| (1 - m_TR^trbdf2) / (1 - m_TR) ]`.
fn bound(modes: &[Mode], step: f64, euler: f64, trbdf2: f64) -> f64 {
    modes
        .iter()
        .map(|&(amplitude, rate)| {
            let z = rate.scale(step);
            let exact = (-z).exp();
            let series = |m: Method, n: f64| {
                let factor = amplification(m, z);
                let ratio = factor.abs().max(exact.abs());
                factor.sub(exact).abs() * (1.0 - ratio.powf(n)) / (1.0 - ratio)
            };
            amplitude * (series(Method::BackwardEuler, euler) + series(Method::TrBdf2, trbdf2))
        })
        .sum()
}

/// The bound for `steps` steps of `method` that start with a step at time
/// zero, which TR-BDF2 takes with backward Euler.
fn bound_from_a_step_at_zero(modes: &[Mode], method: Method, step: f64, steps: usize) -> f64 {
    match method {
        Method::BackwardEuler => bound(modes, step, steps as f64, 0.0),
        Method::TrBdf2 => bound(modes, step, 1.0, (steps - 1) as f64),
    }
}

/// The bound for `euler` backward-Euler steps followed by `trbdf2` TR-BDF2
/// steps of `method`.
fn bound_of(method: Method, modes: &[Mode], step: f64, euler: f64, trbdf2: f64) -> f64 {
    match method {
        Method::BackwardEuler => bound(modes, step, euler, 0.0),
        Method::TrBdf2 => bound(modes, step, 1.0, trbdf2),
    }
}

/// Runs `model` with `dynamics` and returns every sample of `node`.
fn samples(
    model: &Model,
    dynamics: &Dynamics,
    options: &TransientOptions,
    node: NodeId,
) -> Vec<(f64, f64)> {
    let result = model
        .transient(dynamics, options, &[node])
        .expect("the run solves");
    assert!(result.charge.conserves_charge(), "{:?}", result.charge);
    result
        .waveform_by_index(node.index())
        .expect("the node was named")
        .iter()
        .map(|s| (s.time, s.voltage))
        .collect()
}

/// Largest difference from `exact` over the samples after time zero, which
/// is the operating point and precedes a step at time zero.
fn worst(samples: &[(f64, f64)], exact: impl Fn(f64) -> f64) -> f64 {
    samples
        .iter()
        .skip(1)
        .map(|&(t, v)| (v - exact(t)).abs())
        .fold(0.0, f64::max)
}

/// A 1 V pad through `r0` to one node with a capacitance `c` to ground,
/// behind `series`, and a current step of `amps` at time zero.
fn rc_step(r0: f64, c: f64, amps: f64, series: f64) -> (Model, Dynamics, NodeId) {
    let mut model = Model::new();
    let pad = model.add_node("pad");
    let rail = model.add_node("rail");
    model.add_ideal_pad(pad, 1.0).add_segment(pad, rail, r0);
    let mut dynamics = Dynamics::new();
    dynamics.add_capacitor(rail, c, series);
    dynamics.add_waveform(rail, [(0.0, 0.0), (0.0, amps)]);
    (model, dynamics, rail)
}

#[test]
fn tap_step_on_one_rc_node_matches_closed_form() {
    // v(t) = 1 - I R (1 - e^{-t / RC}) settles at the IR drop with time
    // constant R C; the mode has amplitude I R and decay rate 1 / (R C).
    let (r0, c, amps) = (0.1_f64, 1e-9_f64, 0.5_f64);
    let (tau, amplitude) = (r0 * c, amps * r0);
    let exact = |t: f64| 1.0 - amplitude * (1.0 - (-t / tau).exp());
    let modes = [(amplitude, Complex::new(1.0 / tau, 0.0))];
    for method in METHODS {
        for factor in [16.0, 32.0, 64.0, 128.0] {
            let (model, dynamics, rail) = rc_step(r0, c, amps, 0.0);
            let step = tau / factor;
            let steps = 16;
            let options = options(method, step, steps as f64 * step);
            let error = worst(&samples(&model, &dynamics, &options, rail), exact);
            let allowed = bound_from_a_step_at_zero(&modes, method, step, steps);
            assert!(
                error <= allowed,
                "{method} at h = RC/{factor}: error {error:.3e} V above bound {allowed:.3e} V"
            );
        }
    }
}

#[test]
fn series_rc_capacitor_matches_closed_form() {
    // The capacitance discharges through R_s + R_0 with time constant
    // (R_0 + R_s) C. Right after the step the rail drops by the tap current
    // over the parallel resistance of R_0 and R_s, and then settles at the IR
    // drop. The first sample is the operating point, before that drop.
    let (r0, rs, c, amps) = (0.1_f64, 0.05_f64, 1e-9_f64, 0.5_f64);
    let tau = (r0 + rs) * c;
    let jump = amps * rs * r0 / (r0 + rs);
    let rail = |t: f64| 1.0 - amps * r0 * (1.0 - (-t / tau).exp()) - jump * (-t / tau).exp();
    let modes = [(amps * r0 - jump, Complex::new(1.0 / tau, 0.0))];
    for method in METHODS {
        for factor in [8.0, 16.0, 32.0] {
            let (model, dynamics, rail_node) = rc_step(r0, c, amps, rs);
            let step = tau / factor;
            let steps = 12;
            let options = options(method, step, steps as f64 * step);
            let samples = samples(&model, &dynamics, &options, rail_node);
            assert_eq!(samples[0].1, 1.0);
            let error = worst(&samples, rail);
            let allowed = bound_from_a_step_at_zero(&modes, method, step, steps);
            assert!(
                error <= allowed,
                "{method} at h = RC/{factor}: error {error:.3e} V above bound {allowed:.3e} V"
            );
        }
    }
}

/// A decaying mode: the amplitude of `e^(-lambda t)` in a quantity and its
/// decay rate `lambda`, complex for an oscillating one.
type Mode = (f64, Complex);
/// The closed form of a voltage and the modes it is made of.
type Response = (Box<dyn Fn(f64) -> f64>, Vec<Mode>);

/// An RLC supply: a 1 V source behind `r` and `l` feeding a node with `c` to
/// ground and a current step of `amps` at time zero. Returns the model, its
/// dynamics, the node, the closed form of the node voltage and the modes of
/// the response with their amplitudes.
fn rlc(r: f64, l: f64, c: f64, amps: f64) -> (Model, Dynamics, NodeId, Response) {
    let mut model = Model::new();
    let rail = model.add_node("rail");
    let mut dynamics = Dynamics::new();
    dynamics.add_supply(rail, 1.0, r, l);
    dynamics.add_capacitor(rail, c, 0.0);
    dynamics.add_waveform(rail, [(0.0, 0.0), (0.0, amps)]);
    // u = v - (V - I R) obeys L C u'' + R C u' + u = 0 with u(0) = I R and
    // C u'(0) = -I, since the inductance carries no current at time zero.
    let (alpha, w0) = (r / (2.0 * l), 1.0 / (l * c).sqrt());
    let (u0, du0) = (amps * r, -amps / c);
    let (exact, modes): (Box<dyn Fn(f64) -> f64>, Vec<Mode>) = if alpha < w0 {
        let wd = (w0 * w0 - alpha * alpha).sqrt();
        let (a, b) = (u0, (du0 + alpha * u0) / wd);
        (
            Box::new(move |t: f64| {
                1.0 - amps * r + (-alpha * t).exp() * (a * (wd * t).cos() + b * (wd * t).sin())
            }),
            vec![(a.hypot(b), Complex::new(alpha, wd))],
        )
    } else {
        let beta = (alpha * alpha - w0 * w0).sqrt();
        let (r1, r2) = (-alpha + beta, -alpha - beta);
        let a = (du0 - r2 * u0) / (r1 - r2);
        let b = u0 - a;
        (
            Box::new(move |t: f64| 1.0 - amps * r + a * (r1 * t).exp() + b * (r2 * t).exp()),
            vec![
                (a.abs(), Complex::new(-r1, 0.0)),
                (b.abs(), Complex::new(-r2, 0.0)),
            ],
        )
    };
    (model, dynamics, rail, (exact, modes))
}

/// Damping ratio `alpha / omega_0 = R sqrt(C / L) / 2` of 0.1 and of 1.25,
/// with steps of 0.5 and 0.4 times `sqrt(L C)`.
const RLC_CASES: [(&str, f64, f64, f64, f64, f64); 2] = [
    ("underdamped", 0.2, 1e-9, 1e-9, 0.1, 0.5e-9),
    ("overdamped", 2.5, 1e-9, 1e-9, 0.1, 0.4e-9),
];

#[test]
fn rlc_supply_matches_closed_form_in_both_damping_regimes() {
    for &(name, r, l, c, amps, coarse) in &RLC_CASES {
        let ratio = 0.5 * r * (c / l).sqrt();
        match name {
            "underdamped" => assert!((ratio - 0.1).abs() < 1e-12, "{name}: {ratio}"),
            "overdamped" => assert!((ratio - 1.25).abs() < 1e-12, "{name}: {ratio}"),
            _ => panic!("unknown damping regime: {name}"),
        }
        let (model, dynamics, rail, (exact, modes)) = rlc(r, l, c, amps);
        for method in METHODS {
            for factor in [1.0, 2.0, 4.0] {
                let step = coarse / factor;
                let steps = 20;
                let options = options(method, step, steps as f64 * step);
                let error = worst(&samples(&model, &dynamics, &options, rail), &exact);
                let allowed = bound_from_a_step_at_zero(&modes, method, step, steps);
                assert!(
                    error <= allowed,
                    "{name} {method} at step {step:.2e}: error {error:.3e} V above bound {allowed:.3e} V"
                );
            }
        }
    }
}

#[test]
fn closed_form_checks_fail_if_the_inductance_is_ignored() {
    // With the inductance left out the supply is a Thevenin pad and the
    // response is the RC step, which neither regime resembles within the
    // bound that the true closed form satisfies.
    for &(name, r, l, c, amps, coarse) in &RLC_CASES {
        let (model, dynamics, rail, (_, modes)) = rlc(r, l, c, amps);
        let without_l = move |t: f64| 1.0 - amps * r * (1.0 - (-t / (r * c)).exp());
        for method in METHODS {
            // This resolution separates the overdamped backward-Euler
            // error bound from the error of the missing-inductance control.
            let step = coarse / 8.0;
            let steps = 20;
            let options = options(method, step, steps as f64 * step);
            let error = worst(&samples(&model, &dynamics, &options, rail), without_l);
            let allowed = bound_from_a_step_at_zero(&modes, method, step, steps);
            assert!(
                error > allowed,
                "{name} {method}: the RC closed form passed the bound of the RLC one"
            );
        }
    }
}

#[test]
fn convergence_order() {
    // One RC node at rest driven by a sinusoidal current:
    //   V - v(t) = I [G sin(w t) - w C cos(w t) + w C e^{-G t / C}] / (G^2 + w^2 C^2)
    // The waveform samples the sine at 1/128 of the time constant, so every
    // stage of every run below sees a smooth input.
    let (r0, c, amps) = (0.1_f64, 1e-9_f64, 0.1_f64);
    let (g, tau) = (1.0 / r0, r0 * c);
    let period = 20.0 * tau;
    let omega = 2.0 * std::f64::consts::PI / period;
    let stop = 2.0 * period;
    let exact = |t: f64| {
        1.0 - amps
            * (g * (omega * t).sin() - omega * c * (omega * t).cos() + omega * c * (-t / tau).exp())
            / (g * g + omega * omega * c * c)
    };
    let mut model = Model::new();
    let pad = model.add_node("pad");
    let rail = model.add_node("rail");
    model.add_ideal_pad(pad, 1.0).add_segment(pad, rail, r0);
    let mut dynamics = Dynamics::new();
    dynamics.add_capacitor(rail, c, 0.0);
    let fine = tau / 128.0;
    let points = (0..=5120)
        .map(|k| {
            let t = k as f64 * fine;
            (t, amps * (omega * t).sin())
        })
        .collect::<Vec<_>>();
    dynamics.add_waveform(rail, points);

    println!("largest error at the grid points of a run to two periods");
    println!(
        "{:>10} {:>14} {:>14}",
        "h / RC", "backward Euler", "TR-BDF2"
    );
    let mut errors = Vec::new();
    for factor in [4.0, 8.0, 16.0, 32.0] {
        let row: Vec<f64> = METHODS
            .iter()
            .map(|&method| {
                let options = options(method, tau / factor, stop);
                worst(&samples(&model, &dynamics, &options, rail), exact)
            })
            .collect();
        println!(
            "{:>10} {:>14.3e} {:>14.3e}",
            format!("1/{factor}"),
            row[0],
            row[1]
        );
        errors.push(row);
    }
    for pair in errors.windows(2) {
        let (coarse, fine) = (&pair[0], &pair[1]);
        let (euler, trbdf2) = (coarse[0] / fine[0], coarse[1] / fine[1]);
        assert!(
            (1.7..=2.3).contains(&euler),
            "backward Euler error ratio {euler}"
        );
        assert!(
            (3.4..=4.6).contains(&trbdf2),
            "TR-BDF2 error ratio {trbdf2}"
        );
    }
}

/// Smallest eigenvalue of the symmetric 2 by 2 matrix `[[a, b], [b, d]]`.
fn smallest_eigenvalue(a: f64, d: f64, b: f64) -> f64 {
    ((a + d) - ((a - d) * (a - d) + 4.0 * b * b).sqrt()) / 2.0
}

#[test]
fn constant_loads_stay_at_the_operating_point() {
    // The transient solution of a network at rest is its operating point. A
    // sample departs from it by at most the largest stage residual over the
    // smallest eigenvalue of a stage matrix, plus rounding.
    let (r0, c, amps) = (0.1_f64, 1e-9_f64, 0.5_f64);
    let rounding = 64.0 * f64::EPSILON * (1.0 + amps * r0);
    for method in METHODS {
        let k0 = match method {
            Method::BackwardEuler => [1.0, 0.0],
            Method::TrBdf2 => [D0, 2.0 / GAMMA],
        };

        // One node: the matrix is `1 / R + C k0`.
        let (model, dynamics, rail) = rc_step(r0, c, amps, 0.0);
        let mut dynamics = dynamics.clone();
        dynamics.waveforms.clear();
        dynamics.add_waveform(rail, [(0.0, amps)]);
        let step = 0.05 * r0 * c;
        let result = model
            .transient(&dynamics, &options(method, step, 40.0 * step), &[rail])
            .expect("the run solves");
        let lambda = k0
            .iter()
            .fold(f64::INFINITY, |m, &k| m.min(1.0 / r0 + c * k / step));
        let allowed = result.solver.max_residual_norm / lambda + rounding;
        let dc = 1.0 - amps * r0;
        for sample in result.waveform_by_index(rail.index()).unwrap() {
            assert!(
                (sample.voltage - dc).abs() <= allowed,
                "{method}: {} V at {} s departs from {dc} V by more than {allowed} V",
                sample.voltage,
                sample.time
            );
        }
        assert!(
            result.nodes[0].droop.abs() <= rounding,
            "{method}: {}",
            result.nodes[0].droop
        );
        let branch = &result.branches[0];
        assert!((branch.average_current - amps).abs() <= allowed / r0);
        assert!((branch.rms_current - amps).abs() <= allowed / r0);
        assert!((branch.max_current - branch.min_current).abs() <= 2.0 * allowed / r0);
        assert!(result.charge.tap_charge >= amps * 40.0 * step * (1.0 - 1e-12));
        assert!(
            (result.charge.tap_charge - result.charge.pad_charge).abs() <= result.charge.tolerance
        );

        // An RLC supply at rest carries its direct current, and so does a
        // capacitance behind a series resistance. The two unknowns are the
        // rail, joined by the supply and the series resistance, and the
        // capacitance node, joined by the series resistance and the companion.
        let mut model = Model::new();
        let rail = model.add_node("rail");
        let mut dynamics = Dynamics::new();
        dynamics.add_supply(rail, 1.0, 0.1, 1e-9);
        dynamics.add_capacitor(rail, 1e-9, 0.05);
        dynamics.add_waveform(rail, [(0.0, 0.5)]);
        let step = 1e-10;
        let result = model
            .transient(&dynamics, &options(method, step, 4.0 * step), &[rail])
            .expect("the run solves");
        let lambda = k0
            .iter()
            .map(|&k| {
                let (g, gs) = (1.0 / (0.1 + 1e-9 * k / step), 20.0);
                smallest_eigenvalue(g + gs, gs + 1e-9 * k / step, -gs)
            })
            .fold(f64::INFINITY, f64::min);
        let allowed = result.solver.max_residual_norm / lambda + rounding;
        let dc = 1.0 - 0.5 * 0.1;
        for sample in result.waveform_by_index(rail.index()).unwrap() {
            assert!(
                (sample.voltage - dc).abs() <= allowed,
                "{method}: {}",
                sample.voltage
            );
        }
        assert!(result.charge.conserves_charge());
        assert!(
            (result.charge.pad_charge - result.charge.tap_charge).abs() <= result.charge.tolerance
        );
    }
}

#[test]
fn stiff_capacitor_does_not_disturb_an_unloaded_rail() {
    let mut model = Model::new();
    let pad = model.add_node("pad");
    let decoupled = model.add_node("decoupled");
    let midpoint = model.add_node("midpoint");
    let endpoint = model.add_node("endpoint");
    model
        .add_ideal_pad(pad, 1.0)
        .add_segment(pad, decoupled, 1.0)
        .add_segment(pad, midpoint, 100_000.0)
        .add_segment(midpoint, endpoint, 100_000.0);
    let mut dynamics = Dynamics::new();
    dynamics.add_capacitor(decoupled, 10e-6, 0.0);
    let mut switching = dynamics.clone();
    switching.add_waveform(endpoint, [(0.0, 0.0), (0.0, 1e-6)]);
    for method in METHODS {
        let opts = options(method, 1e-12, 1e-12);
        let result = model
            .transient(&dynamics, &opts, &[decoupled, midpoint, endpoint])
            .unwrap();
        for waveform in &result.waveforms {
            for sample in &waveform.samples {
                assert!(
                    (sample.voltage - 1.0).abs() < 1e-12,
                    "{method} {}: {sample:?}",
                    waveform.name
                );
            }
        }
        assert!(result.charge.conserves_charge());

        let response = model.transient(&switching, &opts, &[endpoint]).unwrap();
        let endpoint_voltage = response.waveforms[0].samples.last().unwrap().voltage;
        assert!(
            (endpoint_voltage - 0.8).abs() < 1e-12,
            "{method}: {endpoint_voltage}"
        );
        assert!(response.charge.conserves_charge());
    }
}

#[test]
fn charge_balance_closes_and_notices_a_missing_capacitance() {
    // Every pad, tap and capacitance of the mesh enters the balance. Leaving
    // the change of charge of one capacitance, or of all of them, out of the
    // sum breaks it by far more than the tolerance allows.
    let (model, dynamics, nodes) = transient_mesh(MESH_STEP);
    let probed = [nodes[16], nodes[20], nodes[13]];
    for method in METHODS {
        let options = TransientOptions {
            max_items: 4,
            ..options(method, MESH_STEP, MESH_STEPS as f64 * MESH_STEP)
        };
        let result = model
            .transient(&dynamics, &options, &probed)
            .expect("the run solves");
        let balance = result.charge;
        assert!(balance.conserves_charge(), "{method}: {balance:?}");
        let imbalance =
            (balance.pad_charge - balance.tap_charge - balance.capacitor_charge_change).abs();
        assert!(
            imbalance <= 1e-9 * balance.tap_charge.abs(),
            "{method}: {imbalance:e}"
        );
        assert!(balance.tap_charge > 0.0 && balance.capacitor_charge_change < 0.0);

        let waveform = |node: NodeId| result.waveform_by_index(node.index()).unwrap();
        let change = |farads: f64, node: NodeId| {
            farads * (waveform(node).last().unwrap().voltage - waveform(node)[0].voltage)
        };
        let mut missing_one = balance;
        missing_one.capacitor_charge_change -= change(5e-8, nodes[20]);
        assert!(
            !missing_one.conserves_charge(),
            "{method}: a dropped capacitance passed"
        );

        let mut missing_all = balance;
        missing_all.capacitor_charge_change = 0.0;
        assert!(
            !missing_all.conserves_charge(),
            "{method}: dropped capacitances passed"
        );

        let mut no_taps = balance;
        no_taps.tap_charge = 0.0;
        assert!(!no_taps.conserves_charge(), "{method}: dropped taps passed");
    }
}

#[test]
fn shared_ideal_pads_contribute_once_per_node() {
    let mut model = Model::new();
    let rail = model.add_node("rail");
    model
        .add_ideal_pad(rail, 1.0)
        .add_thevenin_pad(rail, 1.1, 1.0)
        .add_ideal_pad(rail, 1.0)
        .add_current_sink(rail, 1.0);
    for method in METHODS {
        let result = model
            .transient(&Dynamics::new(), &options(method, 1e-9, 1e-9), &[])
            .unwrap();
        assert!((result.charge.pad_charge - 1e-9).abs() < 1e-24);
        assert!(
            result.charge.conserves_charge(),
            "{method}: {:?}",
            result.charge
        );
    }
}

#[test]
fn charge_tolerance_accounts_for_small_resistive_voltage_drops() {
    for via_dynamic_supply in [false, true] {
        let mut model = Model::new();
        let rail = model.add_node("rail");
        let mut dynamics = Dynamics::new();
        if via_dynamic_supply {
            dynamics.add_supply(rail, 1.0, 0.1, 0.0);
        } else {
            model.add_thevenin_pad(rail, 1.0, 0.1);
        }
        model.add_current_sink(rail, 1e-3);
        for method in METHODS {
            let result = model
                .transient(&dynamics, &options(method, 1e-9, 1e-9), &[])
                .unwrap();
            assert!(
                result.charge.conserves_charge(),
                "{method}: {:?}",
                result.charge
            );
            assert!(result.charge.tolerance < 1e-15);
        }
    }
}

#[test]
fn decimal_grid_jump_matches_the_computed_grid_time() {
    let mut model = Model::new();
    let rail = model.add_node("rail");
    model.add_thevenin_pad(rail, 1.0, 0.1);
    let step = 1e-9_f64;
    let at = 3e-9;
    let grid_time = 3.0 * step;
    assert_ne!(at, grid_time);
    let dynamics_at = |time| {
        let mut dynamics = Dynamics::new();
        dynamics
            .add_capacitor(rail, 1e-9, 0.0)
            .add_waveform(rail, [(0.0, 0.0), (time, 0.0), (time, 1.0)]);
        dynamics
    };
    for method in METHODS {
        let run = |jump, stop| {
            model
                .transient(&dynamics_at(jump), &options(method, step, stop), &[rail])
                .unwrap()
        };
        let before = run(at, at);
        assert_eq!(before.steps, 3);
        assert_eq!(before.charge.tap_charge, 0.0);
        assert!(before.waveforms[0]
            .samples
            .iter()
            .all(|sample| (sample.voltage - 1.0).abs() < 1e-14));

        let through = run(at, 4.0 * step);
        assert_eq!(through, run(grid_time, 4.0 * step));
        assert_eq!(through, run(grid_time.next_up(), 4.0 * step));
        assert_eq!(through.charge.tap_charge, step);
        assert!(
            (through.waveforms[0].samples.last().unwrap().voltage - (1.0 - 1.0 / 11.0)).abs()
                < 1e-14
        );
        assert_eq!(
            through.waveforms[0].samples.len(),
            if method == Method::TrBdf2 { 8 } else { 5 }
        );

        let off_grid = run(at - 0.1 * step, at);
        assert!(off_grid.charge.tap_charge > 0.0);
    }
}

#[test]
fn inductive_rail_tracks_both_sides_of_a_current_ramp() {
    let mut model = Model::new();
    let rail = model.add_node("rail");
    let (r, l, peak) = (0.1, 1e-9, 0.1);
    for step in [1e-10, 1e-12] {
        let stop = 2e-9;
        let corner = 1e-9;
        let mut dynamics = Dynamics::new();
        dynamics.add_supply(rail, 1.0, r, l);
        dynamics.add_waveform(rail, [(0.0, 0.0), (corner, peak), (stop, peak)]);
        for method in METHODS {
            let result = model
                .transient(&dynamics, &options(method, step, stop), &[rail])
                .unwrap();
            let waveform = result.waveform_by_index(rail.index()).unwrap();
            for s in waveform {
                let expected = if s.time == 0.0 {
                    1.0
                } else if s.time <= (corner / step).round() * step {
                    1.0 - r * peak * s.time / corner - l * peak / corner
                } else {
                    1.0 - r * peak
                };
                assert!(
                    (s.voltage - expected).abs() < 1e-10,
                    "{method} at {s:?}, expected {expected}"
                );
            }
            assert!((result.nodes[0].min_voltage - 0.890).abs() < 1e-10);
            assert!((result.nodes[0].max_voltage - 1.0).abs() < 1e-10);
        }
    }
}

#[test]
fn parallel_inductors_follow_the_total_load_slope_across_a_resistive_rail() {
    // Two paths from 1 V to the junction have equal L/R. The first carries
    // 3/4 of the load, so their parallel equivalent is 0.1125 ohm and 0.75 nH.
    let mut model = Model::new();
    let source = model.add_node("first supply");
    let junction = model.add_node("second supply");
    let tail = model.add_node("tail");
    model
        .add_segment(source, junction, 0.05)
        .add_segment(junction, tail, 0.2);
    let mut dynamics = Dynamics::new();
    dynamics
        .add_supply(source, 1.0, 0.1, 1e-9)
        .add_supply(junction, 1.0, 0.45, 3e-9);
    let step = 1e-10;
    let start = 1.3 * step;
    let stop_ramp = (3.0 + GAMMA) * step;
    for (node, peak) in [(junction, 0.025), (tail, 0.075)] {
        dynamics.add_waveform(node, [(0.0, 0.0), (start, 0.0), (stop_ramp, peak)]);
    }
    for method in METHODS {
        let result = model
            .transient(
                &dynamics,
                &options(method, step, 8.0 * step),
                &[source, junction, tail],
            )
            .unwrap();
        assert!(result.charge.conserves_charge());
        for trace in result.waveforms {
            for sample in trace.samples {
                let t = sample.time;
                let current = 0.1 * ((t - start) / (stop_ramp - start)).clamp(0.0, 1.0);
                let slope = if t > start && t <= stop_ramp {
                    0.1 / (stop_ramp - start)
                } else {
                    0.0
                };
                let at_junction = 1.0 - 0.1125 * current - 0.75e-9 * slope;
                let expected = if trace.index == source.index() {
                    at_junction + 0.05 * 0.75 * current
                } else if trace.index == tail.index() {
                    at_junction - 0.2 * 0.75 * current
                } else {
                    at_junction
                };
                assert!(
                    (sample.voltage - expected).abs() < 1e-10,
                    "{method}, {}: {sample:?} expected {expected}",
                    trace.name
                );
            }
        }
    }
}

#[test]
fn an_inductive_load_jump_retains_its_step_voltage_impulse() {
    let mut model = Model::new();
    let node = model.add_node("inductive load");
    let mut dynamics = Dynamics::new();
    dynamics
        .add_supply(node, 1.0, 0.1, 1e-9)
        .add_waveform(node, [(0.0, 0.0), (0.0, 1.0)]);
    let step = 1e-9;
    for method in METHODS {
        let trace = samples(&model, &dynamics, &options(method, step, 3.0 * step), node);
        // Backward Euler across the jump gives L delta-I / h = 1 V.
        assert!((trace[1].1 - (1.0 - 0.1 - 1.0)).abs() < 1e-14);
        for &(_, v) in &trace[2..] {
            assert!((v - 0.9).abs() < 1e-14);
        }
    }
}

#[test]
fn decaying_correction_reaches_the_next_pulse() {
    let mut model = Model::new();
    let rail = model.add_node("rail");
    model.add_thevenin_pad(rail, 0.0, 0.1);
    let step = 1e-10;
    let mut dynamics = Dynamics::new();
    dynamics.add_capacitor(rail, 1e-9, 0.0);
    dynamics.add_waveform(rail, [(0.0, -0.1), (0.0, 0.0), (80e-9, 0.0), (80e-9, -0.1)]);
    for method in METHODS {
        let trace = samples(&model, &dynamics, &options(method, step, 100e-9), rail);
        assert!((trace[0].1 - 0.01).abs() < 1e-14);
        // The jump uses one backward-Euler step at h = RC. Each subsequent
        // step multiplies that 5 mV by the method's amplification factor.
        let at_step = |n| trace.iter().find(|s| s.0 == f64::from(n) * step).unwrap().1;
        let decay = amplification(method, Complex::new(1.0, 0.0)).re;
        let expected = 0.005 * decay.powi(599);
        assert!((at_step(600) / expected - 1.0).abs() < 1e-12);
        assert!(at_step(800).abs() < 1e-200);
        assert!((at_step(801) - 0.005).abs() < 1e-14);
        assert!((at_step(1000) - 0.01).abs() < 1e-14);
    }
}

#[test]
fn stage_ending_at_an_intermediate_jump_uses_the_left_limit() {
    let mut model = Model::new();
    let rail = model.add_node("rail");
    model.add_thevenin_pad(rail, 1.0, 0.1);
    let step = 1e-9;
    let middle = GAMMA * step;
    for at in [middle, middle.next_up()] {
        let mut dynamics = Dynamics::new();
        dynamics.add_capacitor(rail, 1e-9, 0.0);
        dynamics.add_waveform(rail, [(0.0, 0.0), (at, 0.0), (at, 1.0)]);
        let trace = samples(
            &model,
            &dynamics,
            &options(Method::TrBdf2, step, step),
            rail,
        );
        assert_eq!(trace[1], (middle, 1.0));
        assert!(trace[2].1 < 1.0);
    }
}

#[test]
fn jump_on_the_grid_acts_from_the_step_that_starts_at_it() {
    // A step at 3 h leaves the run at the operating point up to and at 3 h,
    // then follows the RC response shifted to that time. The step that
    // starts at the jump is taken with backward Euler and has no
    // intermediate sample.
    let (r0, c, amps) = (0.1_f64, 1e-9_f64, 0.5_f64);
    let (tau, amplitude) = (r0 * c, amps * r0);
    let mut model = Model::new();
    let pad = model.add_node("pad");
    let rail = model.add_node("rail");
    model.add_ideal_pad(pad, 1.0).add_segment(pad, rail, r0);
    let mut dynamics = Dynamics::new();
    dynamics.add_capacitor(rail, c, 0.0);
    let step = tau / 16.0;
    let at = 3.0 * step;
    dynamics.add_waveform(rail, [(0.0, 0.0), (at, 0.0), (at, amps)]);
    let exact = move |t: f64| 1.0 - amplitude * (1.0 - (-(t - at) / tau).exp());
    let modes = [(amplitude, Complex::new(1.0 / tau, 0.0))];
    for method in METHODS {
        let result = model
            .transient(&dynamics, &options(method, step, 15.0 * step), &[rail])
            .expect("the run solves");
        let waveform = result.waveform_by_index(rail.index()).unwrap();
        assert_eq!(waveform[0].voltage, 1.0);
        let settled = waveform.iter().filter(|s| s.time <= at).count();
        assert_eq!(settled, if method == Method::TrBdf2 { 7 } else { 4 });
        for sample in waveform.iter().take(settled) {
            assert!(
                (sample.voltage - 1.0).abs() <= 1e-14,
                "{method} at {}",
                sample.time
            );
        }
        let after: Vec<(f64, f64)> = waveform[settled..]
            .iter()
            .map(|s| (s.time, s.voltage))
            .collect();
        let error = worst(&after, exact);
        let allowed = bound_of(method, &modes, step, 12.0, 11.0);
        assert!(
            error <= allowed,
            "{method}: {error:.3e} V above {allowed:.3e} V"
        );
        assert_eq!(
            waveform.len(),
            if method == Method::TrBdf2 { 30 } else { 16 }
        );
        assert_eq!(result.nodes[0].min_time, 15.0 * step);
        assert_eq!(
            result.nodes[0].min_voltage,
            waveform.last().unwrap().voltage
        );
        assert_eq!(result.nodes[0].max_time, 0.0);
    }
}

#[test]
fn lists_are_ranked_and_bounded() {
    // Three rails in a row, each drawing a step: the far one droops most and
    // the pad branch carries the most current.
    let mut model = Model::new();
    let pad = model.add_node("pad");
    let rails: Vec<NodeId> = (0..3).map(|k| model.add_node(format!("rail{k}"))).collect();
    model.add_ideal_pad(pad, 1.0);
    model.add_segment(pad, rails[0], 0.02);
    model.add_segment(rails[0], rails[1], 0.02);
    model.add_segment(rails[1], rails[2], 0.02);
    let mut dynamics = Dynamics::new();
    for &rail in &rails {
        dynamics.add_capacitor(rail, 1e-9, 0.0);
        dynamics.add_waveform(rail, [(0.0, 0.0), (0.0, 0.1)]);
    }
    for method in METHODS {
        let result = model
            .transient(&dynamics, &options(method, 5e-11, 1e-9), &[])
            .expect("the run solves");
        assert_eq!((result.node_count, result.branch_count), (4, 3));
        assert!(!result.nodes_truncated && !result.branches_truncated);
        let order: Vec<&str> = result.nodes.iter().map(|n| n.name.as_str()).collect();
        assert_eq!(order, ["rail2", "rail1", "rail0", "pad"]);
        let order: Vec<usize> = result.branches.iter().map(|b| b.index).collect();
        assert_eq!(order, [0, 1, 2]);
        assert_eq!(result.worst_droop, Some(result.nodes[0].clone()));
        assert_eq!(result.lowest_voltage, Some(result.nodes[0].clone()));
        assert!(result.nodes[0].droop > result.nodes[1].droop);
        assert!(result.nodes[..3]
            .iter()
            .all(|n| n.min_time > 0.0 && n.max_time == 0.0));
        assert_eq!(result.nodes[3].droop, 0.0);
        assert_eq!(
            (result.nodes[3].min_time, result.nodes[3].max_time),
            (0.0, 0.0)
        );
        assert!(result.branches.iter().all(|b| b.min_current.abs() <= 1e-9
            && b.max_current > b.rms_current
            && b.rms_current >= b.average_current
            && b.average_current > 0.0));
        assert!(result.branches[0].rms_current > result.branches[2].rms_current);

        let limited = TransientOptions {
            max_items: 1,
            ..options(method, 5e-11, 1e-9)
        };
        let result = model
            .transient(&dynamics, &limited, &[])
            .expect("the run solves");
        assert!(result.nodes_truncated && result.branches_truncated);
        assert_eq!(result.nodes.len(), 1);
        assert_eq!(result.branches.len(), 1);
        assert_eq!(result.nodes[0].name, "rail2");
        assert_eq!(result.branches[0].index, 0);
        assert_eq!(result.node_count, 4);
        assert!(result.worst_droop.is_some() && result.lowest_voltage.is_some());

        let empty = TransientOptions {
            max_items: 0,
            ..options(method, 5e-11, 1e-9)
        };
        let result = model
            .transient(&dynamics, &empty, &[])
            .expect("the run solves");
        assert!(result.nodes.is_empty() && result.branches.is_empty());
        assert_eq!(
            (result.nodes.capacity(), result.branches.capacity()),
            (0, 0)
        );
        assert!(result.nodes_truncated && result.branches_truncated);
    }

    // At rest every node droops equally, so the order falls back to the index.
    let mut model = Model::new();
    let a = model.add_node("a");
    let b = model.add_node("b");
    model.add_ideal_pad(a, 1.0).add_segment(a, b, 1.0);
    let dynamics = Dynamics::new();
    let result = model
        .transient(&dynamics, &options(Method::TrBdf2, 1e-9, 3e-9), &[])
        .expect("the run solves");
    let order: Vec<usize> = result.nodes.iter().map(|n| n.index).collect();
    assert_eq!(order, [0, 1]);
    assert_eq!(result.nodes[0].droop, 0.0);
    // `3e-9 / 1e-9` falls a rounding error short of 3 in floating point; the
    // quotient still counts as three steps, and the grid time is their product.
    assert_eq!(result.steps, 3);
    assert_eq!(result.final_time, 3.0 * 1e-9);
    assert!((result.final_time - 3e-9).abs() <= 1e-21);
    assert_eq!(result.solver.max_residual_norm, 0.0);
}

#[test]
fn statistics_weight_every_sample_in_time() {
    // A ramp that reaches I over the run on a node whose large capacitance
    // keeps the voltage nearly still: the pad branch carries the ramp itself,
    // with average I / 2 and RMS I / sqrt(3), from zero to I. TR-BDF2
    // integrates a linear current exactly; backward Euler's right-rectangle
    // rule is off by at most one step's worth.
    let (r0, c, amps, stop) = (0.1_f64, 1e-8_f64, 0.1_f64, 1e-9);
    let mut model = Model::new();
    let pad = model.add_node("pad");
    let rail = model.add_node("rail");
    model.add_ideal_pad(pad, 1.0).add_segment(pad, rail, r0);
    let mut dynamics = Dynamics::new();
    dynamics.add_capacitor(rail, c, 0.0);
    for method in METHODS {
        let step = stop / 50.0;
        let points: Vec<(f64, f64)> = (0..=50)
            .map(|k| (k as f64 * step, amps * k as f64 / 50.0))
            .collect();
        let mut dynamics = dynamics.clone();
        dynamics.add_waveform(rail, points);
        let result = model
            .transient(&dynamics, &options(method, step, stop), &[rail])
            .expect("the run solves");
        // The capacitance supplies at most I R C / stop of the current.
        let slack = 4.0 * amps * r0 * c / stop;
        let branch = &result.branches[0];
        assert!(
            (branch.average_current - amps / 2.0).abs() <= slack,
            "{method}: average {}",
            branch.average_current
        );
        assert!(
            (branch.rms_current - amps / 3.0_f64.sqrt()).abs() <= slack,
            "{method}: rms {}",
            branch.rms_current
        );
        assert_eq!(branch.min_current, 0.0);
        assert!((branch.max_current - amps).abs() <= slack);
        let quadrature = if method == Method::TrBdf2 { 1e-12 } else { 1.0 };
        assert!(
            (result.charge.tap_charge - amps / 2.0 * stop).abs() <= quadrature * amps * step,
            "{method}: {}",
            result.charge.tap_charge
        );
        assert!(result.charge.conserves_charge());
    }
}

#[test]
fn waveforms_come_only_for_named_nodes_in_caller_order() {
    let (model, dynamics, nodes) = transient_mesh(MESH_STEP);
    let named = [nodes[20], nodes[4], nodes[20]];
    let result = model
        .transient(
            &dynamics,
            &options(Method::TrBdf2, MESH_STEP, MESH_STEPS as f64 * MESH_STEP),
            &named,
        )
        .expect("the run solves");
    let order: Vec<usize> = result.waveforms.iter().map(|w| w.index).collect();
    assert_eq!(order, [20, 4, 20]);
    assert_eq!(result.waveforms[0].name, "M5[2,2]");
    assert_eq!(
        result.waveform_by_index(nodes[20].index()).unwrap().len(),
        2 * MESH_STEPS + 1
    );
    assert_eq!(result.waveform_by_index(nodes[7].index()), None);
    assert_eq!(result.waveforms[0].samples, result.waveforms[2].samples);
    let waveform = &result.waveforms[0].samples;
    assert_eq!(waveform[0].time, 0.0);
    assert_eq!(waveform.last().unwrap().time, MESH_STEPS as f64 * MESH_STEP);
    assert!(waveform.windows(2).all(|pair| pair[0].time < pair[1].time));
    // The intermediate sample sits between its step's ends.
    assert!(waveform[1].time > 0.0 && waveform[1].time < waveform[2].time);
    let decoded: TransientResult = serde_json::from_str(&result.to_json()).unwrap();
    assert_eq!(
        decoded.waveform_by_index(20),
        Some(decoded.waveforms[0].samples.as_slice())
    );
    assert_eq!(decoded.waveform_by_index(7), None);
    let with_euler = model
        .transient(
            &dynamics,
            &options(
                Method::BackwardEuler,
                MESH_STEP,
                MESH_STEPS as f64 * MESH_STEP,
            ),
            &named,
        )
        .expect("the run solves");
    assert_eq!(
        with_euler
            .waveform_by_index(nodes[20].index())
            .unwrap()
            .len(),
        MESH_STEPS + 1
    );
}

#[test]
fn two_runs_are_bit_identical() {
    let (model, dynamics, nodes) = transient_mesh(MESH_STEP);
    let named = [nodes[16], nodes[20]];
    for method in METHODS {
        let options = TransientOptions {
            max_items: 6,
            ..options(method, MESH_STEP, MESH_STEPS as f64 * MESH_STEP)
        };
        let first = model.transient(&dynamics, &options, &named).unwrap();
        let second = model.transient(&dynamics, &options, &named).unwrap();
        assert_eq!(first, second);
        assert_eq!(first.to_json(), second.to_json());
        for (a, b) in first.waveforms[0]
            .samples
            .iter()
            .zip(&second.waveforms[0].samples)
        {
            assert_eq!(a.voltage.to_bits(), b.voltage.to_bits());
            assert_eq!(a.time.to_bits(), b.time.to_bits());
        }
        for (a, b) in first.branches.iter().zip(&second.branches) {
            assert_eq!(a.rms_current.to_bits(), b.rms_current.to_bits());
        }
    }
}

#[test]
fn inputs_are_validated_before_any_solve() {
    let mut model = Model::new();
    let pad = model.add_node("pad");
    let rail = model.add_node("rail");
    model.add_ideal_pad(pad, 1.0).add_segment(pad, rail, 0.1);
    let mut elsewhere = Model::new();
    let foreign = elsewhere.add_node("elsewhere");
    let dynamics = Dynamics::new();
    let valid = options(Method::TrBdf2, 1e-10, 1e-9);
    let run = |dynamics: &Dynamics, options: &TransientOptions, probes: &[NodeId]| {
        model.transient(dynamics, options, probes)
    };

    for step in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        assert_error(
            run(&dynamics, &options(Method::BackwardEuler, step, 1e-9), &[]),
            TransientError::InvalidStep { step },
        );
    }
    for stop in [0.0, f64::NAN, f64::NEG_INFINITY] {
        assert_error(
            run(&dynamics, &options(Method::TrBdf2, 1e-10, stop), &[]),
            TransientError::InvalidStop { stop },
        );
    }
    assert_error(
        run(&dynamics, &options(Method::TrBdf2, 1e-300, 1.0), &[]),
        TransientError::TooManySteps {
            steps: 1.0 / 1e-300,
            max_steps: MAX_STEPS,
        },
    );
    assert_error(
        run(
            &dynamics,
            &options(Method::TrBdf2, 1.0, 2.0 * MAX_STEPS as f64),
            &[],
        ),
        TransientError::TooManySteps {
            steps: 2.0 * MAX_STEPS as f64,
            max_steps: MAX_STEPS,
        },
    );
    let many = run(&dynamics, &options(Method::BackwardEuler, 1e-7, 1e-3), &[]).unwrap();
    assert_eq!(many.steps, 10_000);

    let capacitor = |index| DynamicRef {
        kind: DynamicKind::Capacitor,
        index,
    };
    let mut d = Dynamics::new();
    d.add_capacitor(foreign, 1e-9, 0.0);
    assert_error(
        run(&d, &valid, &[]),
        TransientError::UnknownNode {
            element: capacitor(0),
            node: foreign,
            node_count: 2,
        },
    );
    for (farads, series, field, value) in [
        (-1e-9, 0.0, TransientField::Capacitance, -1e-9),
        (0.0, 0.0, TransientField::Capacitance, 0.0),
        (f64::NAN, 0.0, TransientField::Capacitance, f64::NAN),
        (1e-9, -0.1, TransientField::SeriesResistance, -0.1),
        (
            1e-9,
            f64::INFINITY,
            TransientField::SeriesResistance,
            f64::INFINITY,
        ),
    ] {
        let mut d = Dynamics::new();
        d.add_capacitor(rail, farads, series);
        assert_error(
            run(&d, &valid, &[]),
            TransientError::InvalidValue {
                element: capacitor(0),
                field,
                value,
            },
        );
    }
    for (volts, resistance, inductance, field, value) in [
        (f64::NAN, 0.1, 0.0, TransientField::Voltage, f64::NAN),
        (1.0, 0.0, 1e-9, TransientField::Resistance, 0.0),
        (1.0, -0.1, 0.0, TransientField::Resistance, -0.1),
        (1.0, 0.1, -1e-12, TransientField::Inductance, -1e-12),
        (
            1.0,
            0.1,
            f64::INFINITY,
            TransientField::Inductance,
            f64::INFINITY,
        ),
    ] {
        let mut d = Dynamics::new();
        d.add_supply(rail, volts, resistance, inductance);
        assert_error(
            run(&d, &valid, &[]),
            TransientError::InvalidValue {
                element: DynamicRef {
                    kind: DynamicKind::Supply,
                    index: 0,
                },
                field,
                value,
            },
        );
    }
    let mut d = Dynamics::new();
    d.add_supply(foreign, 1.0, 0.1, 0.0);
    assert_error(
        run(&d, &valid, &[]),
        TransientError::UnknownNode {
            element: DynamicRef {
                kind: DynamicKind::Supply,
                index: 0,
            },
            node: foreign,
            node_count: 2,
        },
    );

    let mut d = Dynamics::new();
    d.add_waveform(rail, Vec::new());
    assert_error(
        run(&d, &valid, &[]),
        TransientError::EmptyWaveform { waveform: 0 },
    );
    let mut d = Dynamics::new();
    d.add_waveform(rail, [(1e-12, 0.0)]);
    assert_error(
        run(&d, &valid, &[]),
        TransientError::WaveformStartsAfterZero {
            waveform: 0,
            time: 1e-12,
        },
    );
    let mut d = Dynamics::new();
    d.add_waveform(rail, [(0.0, 0.0), (2e-10, 0.1), (1e-10, 0.2), (5e-10, 0.1)]);
    assert_error(
        run(&d, &valid, &[]),
        TransientError::UnsortedWaveform {
            waveform: 0,
            point: 2,
        },
    );
    for (points, field, value) in [
        (
            vec![(0.0, f64::NAN), (1e-9, 0.1)],
            TransientField::Current,
            f64::NAN,
        ),
        (
            vec![(0.0, 0.0), (f64::INFINITY, 0.1)],
            TransientField::Time,
            f64::INFINITY,
        ),
    ] {
        let mut d = Dynamics::new();
        d.add_waveform(rail, points);
        assert_error(
            run(&d, &valid, &[]),
            TransientError::InvalidValue {
                element: DynamicRef {
                    kind: DynamicKind::Waveform,
                    index: 0,
                },
                field,
                value,
            },
        );
    }
    let mut d = Dynamics::new();
    d.add_waveform(foreign, [(0.0, 0.0)]);
    assert_error(
        run(&d, &valid, &[]),
        TransientError::UnknownNode {
            element: DynamicRef {
                kind: DynamicKind::Waveform,
                index: 0,
            },
            node: foreign,
            node_count: 2,
        },
    );
    assert_error(
        run(&dynamics, &valid, &[rail, foreign]),
        TransientError::UnknownNode {
            element: DynamicRef {
                kind: DynamicKind::Probe,
                index: 1,
            },
            node: foreign,
            node_count: 2,
        },
    );

    // A jump is accepted, a stop time off the grid ends before it, and a stop
    // time below the step leaves the operating point alone.
    let mut d = Dynamics::new();
    d.add_waveform(rail, [(0.0, 0.0), (0.0, 0.1), (5e-10, 0.1), (5e-10, 0.0)]);
    assert!(run(&d, &valid, &[]).is_ok());
    let short = run(&dynamics, &options(Method::TrBdf2, 1e-10, 3.5e-10), &[]).unwrap();
    assert_eq!((short.steps, short.final_time), (3, 3e-10));
    let none = run(&dynamics, &options(Method::BackwardEuler, 1e-9, 1e-10), &[]).unwrap();
    assert_eq!((none.steps, none.final_time), (0, 0.0));
    assert!(none
        .nodes
        .iter()
        .all(|n| n.min_time == 0.0 && n.max_time == 0.0));
    assert_eq!(none.charge.tap_charge, 0.0);
    assert!(none.charge.conserves_charge());
    assert!(none.nodes.iter().all(|n| n.droop == 0.0));
}

#[test]
fn operating_point_failures_are_reported_with_their_cause() {
    // An island with a capacitance but no pad is refused as by the DC solve.
    let mut model = Model::new();
    let pad = model.add_node("pad");
    let rail = model.add_node("rail");
    let lone = model.add_node("lone");
    model.add_ideal_pad(pad, 1.0).add_segment(pad, rail, 0.1);
    let mut dynamics = Dynamics::new();
    dynamics.add_capacitor(rail, 1e-9, 0.0);
    dynamics.add_capacitor(lone, 1e-9, 0.0);
    let opts = options(Method::TrBdf2, 1e-10, 1e-9);
    match model.transient(&dynamics, &opts, &[]).unwrap_err() {
        TransientError::OperatingPoint { source } => assert!(matches!(
            source,
            SolveError::Unpowered { islands } if islands.len() == 1
        )),
        other => panic!("expected an operating-point error, got {other:?}"),
    }
    // A supply powers its island.
    dynamics.add_supply(lone, 1.0, 0.1, 0.0);
    assert!(model.transient(&dynamics, &opts, &[]).is_ok());

    let invalid = TransientOptions {
        solve: SolveOptions {
            tolerance: 0.0,
            max_iterations: 10,
        },
        ..opts
    };
    assert_error(
        model.transient(&dynamics, &invalid, &[]),
        TransientError::OperatingPoint {
            source: SolveError::InvalidTolerance { tolerance: 0.0 },
        },
    );

    // A stage that cannot meet its budget ends the run with its step. The
    // operating point of the unloaded chain is zero and converges at once.
    let mut chain_model = Model::new();
    let ground = chain_model.add_node("gnd");
    chain_model.add_ideal_pad(ground, 0.0);
    let mut previous = ground;
    let mut chain = Dynamics::new();
    for k in 0..200 {
        let node = chain_model.add_node(format!("n{k}"));
        chain_model.add_segment(previous, node, 1.0);
        previous = node;
    }
    chain.add_capacitor(previous, 1e-9, 0.0);
    chain.add_waveform(previous, [(0.0, 0.0), (0.0, 1.0)]);
    let starved = TransientOptions {
        solve: SolveOptions {
            tolerance: 1e-12,
            max_iterations: 1,
        },
        ..options(Method::BackwardEuler, 1e-10, 1e-9)
    };
    match chain_model.transient(&chain, &starved, &[]).unwrap_err() {
        TransientError::StepFailed { step: 0, source } => {
            assert!(matches!(source, SolveError::NotConverged { .. }))
        }
        other => panic!("expected a step failure, got {other:?}"),
    }

    // Individually finite companion conductances can overflow the diagonal.
    let mut model = Model::new();
    let rail = model.add_node("rail");
    model.add_thevenin_pad(rail, 1.0, 0.1);
    let mut huge = Dynamics::new();
    huge.add_capacitor(rail, f64::MAX * 0.75, 0.0)
        .add_capacitor(rail, f64::MAX * 0.75, 0.0);
    match model
        .transient(&huge, &options(Method::BackwardEuler, 1.0, 1.0), &[])
        .unwrap_err()
    {
        TransientError::CompanionSystem { source } => {
            assert!(matches!(source, SolveError::DegenerateSystem { row: 0 }))
        }
        other => panic!("expected a degenerate companion system, got {other:?}"),
    }
}

#[test]
fn waveform_evaluation_is_right_continuous() {
    let mut model = Model::new();
    let node = model.add_node("n");
    let empty = Waveform {
        node,
        points: vec![],
    };
    assert_eq!(empty.at(1.0), None);
    assert_eq!(empty.before(1.0), None);
    let waveform = Waveform {
        node,
        points: vec![(0.0, 0.0), (1.0, 1.0), (1.0, 3.0), (3.0, 1.0)],
    };
    assert_eq!(waveform.at(-1.0), Some(0.0));
    assert_eq!(waveform.at(0.0), Some(0.0));
    assert_eq!(waveform.at(0.5), Some(0.5));
    assert_eq!(waveform.at(1.0), Some(3.0));
    assert_eq!(waveform.at(2.0), Some(2.0));
    assert_eq!(waveform.at(3.0), Some(1.0));
    assert_eq!(waveform.at(10.0), Some(1.0));
    assert_eq!(waveform.before(1.0), Some(1.0));
    assert_eq!(waveform.before(0.5), Some(0.5));
    assert_eq!(waveform.before(2.0), Some(2.0));
    assert_eq!(waveform.before(3.0), Some(1.0));
    let triple = Waveform {
        node,
        points: vec![(0.0, 0.0), (4.0, 4.0), (4.0, 5.0), (4.0, 6.0), (8.0, 0.0)],
    };
    assert_eq!(triple.at(4.0), Some(6.0));
    assert_eq!(triple.before(4.0), Some(4.0));
    let jump = Waveform {
        node,
        points: vec![(0.0, 0.0), (0.0, 2.0)],
    };
    assert_eq!(jump.at(0.0), Some(2.0));
    assert_eq!(jump.before(0.0), Some(0.0));
}

#[test]
fn a_model_without_nodes_or_dynamics_runs() {
    let result = Model::new()
        .transient(
            &Dynamics::new(),
            &TransientOptions {
                max_items: 8,
                ..options(Method::TrBdf2, 1e-9, 1e-9)
            },
            &[],
        )
        .expect("an empty model runs");
    assert_eq!((result.node_count, result.steps), (0, 1));
    assert!(result.lowest_voltage.is_none() && result.worst_droop.is_none());
    assert!(result.charge.conserves_charge());
    assert_eq!(
        result.to_json(),
        r#"{"method":"TrBdf2","step":1e-9,"stop":1e-9,"final_time":1e-9,"steps":1,"node_count":0,"branch_count":0,"max_items":8,"lowest_voltage":null,"worst_droop":null,"nodes_truncated":false,"nodes":[],"branches_truncated":false,"branches":[],"waveforms":[],"charge":{"pad_charge":0.0,"tap_charge":0.0,"capacitor_charge_change":0.0,"tolerance":0.0},"solver":{"tolerance":1e-12,"max_residual_norm":0.0,"max_rhs_norm":0.0,"total_iterations":0,"max_iterations":0}}"#
    );
}

#[test]
fn solver_statistics_include_the_dc_operating_point() {
    let mut model = Model::new();
    let rail = model.add_node("rail");
    // The DC solution rounds to 1 V. The single sub-ulp correction
    // resolves the load current without changing the reported voltage.
    model
        .add_thevenin_pad(rail, 1.0, 1.0)
        .add_current_sink(rail, 2.0_f64.powi(-54));
    for method in METHODS {
        let options = options(method, 1e-9, 0.5e-9);
        let dc = model.solve(&options.solve).unwrap();
        let result = model.transient(&Dynamics::new(), &options, &[]).unwrap();
        assert_eq!(result.steps, 0);
        assert_eq!(result.solver.max_rhs_norm, dc.rhs_norm());
        assert_eq!(result.solver.max_residual_norm, dc.residual_norm());
        assert_eq!(result.solver.total_iterations, dc.iterations() + 1);
        assert_eq!(result.solver.max_iterations, dc.iterations());
    }
}

#[test]
fn non_finite_derived_quantities_return_errors() {
    let mut model = Model::new();
    let rail = model.add_node("rail");
    model.add_ideal_pad(rail, 1.0);
    let mut dynamics = Dynamics::new();
    dynamics.add_capacitor(rail, f64::MAX, 0.0);
    for method in METHODS {
        let mut options = options(method, 1e-9, 1e-9);
        options.max_items = 0;
        assert!(matches!(
            model.transient(&dynamics, &options, &[]),
            Err(TransientError::NonFiniteQuantity {
                quantity: "capacitor companion conductance"
            })
        ));
    }

    // Both endpoints are held, so the overflow is in current recovery.
    let mut model = Model::new();
    let rail = model.add_node("rail");
    let far = model.add_node("far");
    model
        .add_ideal_pad(rail, 1e308)
        .add_ideal_pad(far, -1e308)
        .add_segment(rail, far, 1.0);
    let mut options = options(Method::BackwardEuler, 1e-9, 0.5e-9);
    options.max_items = 0;
    assert!(matches!(
        model.transient(&Dynamics::new(), &options, &[]),
        Err(TransientError::NonFiniteQuantity {
            quantity: "branch current"
        })
    ));

    // Finite current samples can overflow their time integral.
    let mut model = Model::new();
    let rail = model.add_node("rail");
    model.add_ideal_pad(rail, 1.0).add_current_sink(rail, 1e100);
    options.step = 1e250;
    options.stop = 1e250;
    assert!(matches!(
        model.transient(&Dynamics::new(), &options, &[]),
        Err(TransientError::NonFiniteQuantity {
            quantity: "charge balance"
        })
    ));
}

#[test]
fn downstream_dc_field_matches_remain_exhaustive() {
    let units = |field| match field {
        Field::Resistance => "ohms",
        Field::Voltage => "volts",
        Field::Current => "amperes",
    };
    let mut model = Model::new();
    let rail = model.add_node("rail");
    model.add_thevenin_pad(rail, 1.0, 0.0);
    let Err(SolveError::InvalidValue { field, .. }) = model.solve(&SolveOptions::default()) else {
        panic!("expected DC resistance validation to fail");
    };
    assert_eq!(units(field), "ohms");
}

#[test]
fn the_reported_operating_point_is_the_dc_solution() {
    // `dc_voltage` of every node is the DC solve of the model with the
    // supplies as Thevenin pads and the waveforms drawing their first value.
    let (model, dynamics, _) = transient_mesh(MESH_STEP);
    let mut augmented = model.clone();
    for supply in &dynamics.supplies {
        augmented.add_thevenin_pad(supply.node, supply.volts, supply.resistance);
    }
    for waveform in &dynamics.waveforms {
        augmented.add_current_sink(waveform.node, waveform.points[0].1);
    }
    let dc = augmented.solve(&SolveOptions::default()).unwrap();
    let result = model
        .transient(
            &dynamics,
            &TransientOptions {
                max_items: 8,
                ..options(Method::TrBdf2, MESH_STEP, MESH_STEPS as f64 * MESH_STEP)
            },
            &[],
        )
        .unwrap();
    let voltages: Vec<(power_ir::pdn::NodeId, f64)> = dc.voltages().collect();
    for node in &result.nodes {
        assert!(
            (node.dc_voltage - voltages[node.index].1).abs() <= 1e-12,
            "{}: {} vs {}",
            node.name,
            node.dc_voltage,
            voltages[node.index].1
        );
    }
    // The json has its fields in declaration order.
    let json = result.to_json();
    let start = json.find(r#""lowest_voltage""#).unwrap();
    let end = json.find(r#""nodes_truncated""#).unwrap();
    assert!(start < end);
    assert!(json.contains(r#""worst_droop":{"index"#));
}

/// `assert_eq!` for a rejected run: NaN never equals itself, so compare the
/// Debug rendering too.
fn assert_error(actual: Result<TransientResult, TransientError>, expected: TransientError) {
    let rendered = format!("{:?}", actual.as_ref().err());
    assert!(
        actual == Err(expected.clone()) || rendered == format!("{:?}", Some(&expected)),
        "got {actual:?}, expected {expected:?}"
    );
}

#[test]
fn stiff_pads_do_not_leave_droop_on_an_unloaded_weak_node() {
    let mut model = Model::new();
    let a = model.add_node("a");
    let b = model.add_node("b");
    let w = model.add_node("w");
    model
        .add_thevenin_pad(a, 1.0, 1e-6)
        .add_thevenin_pad(b, 1.0, 1e-6)
        .add_segment(a, b, 1e-6)
        .add_thevenin_pad(w, 1.0, 2e6)
        .add_segment(a, w, 6e6);
    let mut with_capacitor = Dynamics::new();
    with_capacitor.add_capacitor(w, 1e-15, 0.0);
    for dynamics in [Dynamics::new(), with_capacitor] {
        for method in METHODS {
            let trace = samples(&model, &dynamics, &options(method, 1e-10, 1e-8), w);
            for (time, volts) in trace {
                assert!((volts - 1.0).abs() < 1e-12, "{method} {time}: {volts}");
            }
        }
    }
}

#[test]
fn a_milliohm_segment_on_an_inductive_rail_matches_the_folded_supply() {
    let ramp = [(0.0, 0.0), (1e-9, 0.1)];
    let mut model = Model::new();
    let bump = model.add_node("bump");
    let load = model.add_node("load");
    model.add_segment(bump, load, 1e-3);
    let mut dynamics = Dynamics::new();
    dynamics
        .add_supply(bump, 1.0, 0.1, 1e-9)
        .add_waveform(load, ramp);
    let mut folded = Model::new();
    let only = folded.add_node("load");
    let mut folded_dynamics = Dynamics::new();
    folded_dynamics
        .add_supply(only, 1.0, 0.101, 1e-9)
        .add_waveform(only, ramp);
    for method in METHODS {
        let options = options(method, 1e-10, 3e-9);
        let trace = samples(&model, &dynamics, &options, load);
        let expected = samples(&folded, &folded_dynamics, &options, only);
        assert_eq!(trace.len(), expected.len());
        for (&(time, volts), &(_, reference)) in trace.iter().zip(&expected) {
            assert!((volts - reference).abs() < 1e-9, "{method} {time}: {volts}");
        }
        let minimum = trace.iter().map(|s| s.1).fold(f64::INFINITY, f64::min);
        assert!((minimum - 0.8899).abs() < 1e-9, "{method}: {minimum}");
    }
}

#[test]
fn splitting_a_load_between_taps_does_not_change_the_rail() {
    let mut model = Model::new();
    let rail = model.add_node("rail");
    let a = 1e-9 / 3.0;
    let b = a + 1e-9;
    let rail_with = |waveforms: &[Vec<(f64, f64)>]| {
        let mut dynamics = Dynamics::new();
        dynamics.add_supply(rail, 1.0, 0.1, 1e-9);
        for points in waveforms {
            dynamics.add_waveform(rail, points.clone());
        }
        dynamics
    };
    let single = rail_with(&[vec![(0.0, 0.1), (a, 0.1), (b, 0.2)]]);
    // The second switch time also written one rounding error later.
    for switched_on in [a, a.next_up()] {
        let split = rail_with(&[
            vec![(0.0, 0.1), (a, 0.1), (a, 0.0)],
            vec![(0.0, 0.0), (switched_on, 0.0), (switched_on, 0.1), (b, 0.2)],
        ]);
        // 1 ps leaves `a` off the grid; `a / 4` puts it on the grid.
        for step in [1e-12, a / 4.0] {
            for method in METHODS {
                let options = options(method, step, 2e-9);
                let expected = samples(&model, &single, &options, rail);
                let trace = samples(&model, &split, &options, rail);
                assert_eq!(trace.len(), expected.len());
                for (&(time, volts), &(_, reference)) in trace.iter().zip(&expected) {
                    assert!(
                        (volts - reference).abs() < 1e-12,
                        "{method} {step} {time}: {volts} vs {reference}"
                    );
                }
            }
        }
    }
}

#[test]
fn intermediate_stage_jumps_align_however_the_time_is_written() {
    let h = 1e-10;
    let trace_with_jump_at = |at: f64| {
        let (model, mut dynamics, rail) = rc_step(0.1, 1e-9, 0.0, 0.0);
        dynamics.waveforms.clear();
        dynamics.add_waveform(rail, [(0.0, 0.0), (at, 0.0), (at, 1.0)]);
        samples(
            &model,
            &dynamics,
            &options(Method::TrBdf2, h, 4.0 * h),
            rail,
        )
    };
    let expected = trace_with_jump_at((2.0 + GAMMA) * h);
    let trace = trace_with_jump_at(2.0 * h + GAMMA * h);
    assert_eq!(trace, expected);
    let at_jump = trace
        .iter()
        .find(|s| s.0 == (2.0 + GAMMA) * h)
        .expect("intermediate sample");
    assert_eq!(at_jump.1, 1.0);
}

#[test]
fn an_unrelated_breakpoint_preserves_the_canonical_stage_time() {
    let h = 1e-10;
    let mut model = Model::new();
    let rail = model.add_node("rail");
    let other = model.add_node("other");
    model
        .add_thevenin_pad(rail, 1.0, 0.1)
        .add_ideal_pad(other, 1.0);
    for method in METHODS {
        let mut stages = vec![3.0 * h];
        if method == Method::TrBdf2 {
            stages.push((2.0 + GAMMA) * h);
        }
        for time in stages {
            let mut dynamics = Dynamics::new();
            dynamics
                .add_capacitor(rail, 1e-9, 0.0)
                .add_waveform(rail, [(0.0, 0.0), (time, 0.0), (time, 1.0)]);
            let options = options(method, h, 5.0 * h);
            let expected = samples(&model, &dynamics, &options, rail);
            assert!(expected.contains(&(time, 1.0)));
            // Include neighbors on both sides of the event-alignment threshold.
            for ulps in 1..=8 {
                let mut with_other = dynamics.clone();
                let nearby = f64::from_bits(time.to_bits() - ulps);
                with_other.add_waveform(other, [(0.0, 0.0), (nearby, 0.0)]);
                assert_eq!(samples(&model, &with_other, &options, rail), expected);
            }
        }
    }
}

#[test]
fn either_sign_of_zero_restarts_tr_bdf2_at_a_load_jump() {
    let h = 1e-10;
    let (model, mut dynamics, rail) = rc_step(0.1, 1e-9, 1.0, 0.0);
    let options = options(Method::TrBdf2, h, 2.0 * h);
    let expected = samples(&model, &dynamics, &options, rail);
    assert_eq!(expected[1].0, h);
    for point in &mut dynamics.waveforms[0].points {
        point.0 = -0.0;
    }
    assert_eq!(samples(&model, &dynamics, &options, rail), expected);
}

#[test]
fn an_inductive_supply_stays_at_rest_under_either_constant_load_representation() {
    let (r, l, amps, h) = (1e-12, 1e-9, 0.1, 1e-12);
    for method in METHODS {
        for capacitance in [0.0, 1e-15] {
            for waveform in [false, true] {
                let mut model = Model::new();
                let rail = model.add_node("rail");
                let mut dynamics = Dynamics::new();
                dynamics.add_supply(rail, 1.0, r, l);
                if waveform {
                    dynamics.add_waveform(rail, [(0.0, amps)]);
                } else {
                    model.add_current_sink(rail, amps);
                }
                if capacitance > 0.0 {
                    dynamics.add_capacitor(rail, capacitance, 0.0);
                }
                let options = options(method, h, 5.0 * h);
                let result = model.transient(&dynamics, &options, &[rail]).unwrap();
                for sample in &result.waveforms[0].samples {
                    assert!(
                        (sample.voltage - (1.0 - r * amps)).abs() <= 4.0 * f64::EPSILON,
                        "{method}, C={capacitance}, waveform={waveform}: {sample:?}"
                    );
                }
                assert!((result.charge.pad_charge / result.final_time - amps).abs() < 1e-14);
            }
        }
    }
}

#[test]
fn dc_refinements_count_as_individual_solves() {
    let mut model = Model::new();
    let rail = model.add_node("rail");
    model
        .add_thevenin_pad(rail, 1.0, 0.3)
        .add_current_sink(rail, 1.0);
    let mut options = options(Method::BackwardEuler, 1e-10, 0.5e-10);
    options.solve.max_iterations = 1;
    let result = model.transient(&Dynamics::new(), &options, &[]).unwrap();
    assert_eq!(result.steps, 0);
    assert_eq!(result.solver.max_iterations, 1);
    assert!(result.solver.total_iterations > result.solver.max_iterations);
}

#[test]
fn steady_rail_current_survives_a_sub_ulp_segment_drop() {
    // A 0.125 A load causes a 2^-56 V drop along this segment. The
    // rounded terminal voltages coincide, but the segment carries the load.
    let mut model = Model::new();
    let bump = model.add_node("bump");
    let rail = model.add_node("rail");
    let amps = 0.125;
    let segment = 2.0_f64.powi(-53);
    let resistance = 2.0_f64.powi(-42);
    model
        .add_segment(bump, rail, segment)
        .add_current_sink(rail, amps);
    let mut dynamics = Dynamics::new();
    dynamics
        .add_supply(bump, 1.0, resistance, 1e-12)
        .add_capacitor(rail, 1e-9, 0.0);
    for method in METHODS {
        let result = model
            .transient(&dynamics, &options(method, 1e-9, 5e-9), &[rail])
            .unwrap();
        for sample in &result.waveforms[0].samples {
            assert!((sample.voltage - (1.0 - (resistance + segment) * amps)).abs() <= f64::EPSILON);
        }
        let branch = &result.branches[0];
        for current in [
            branch.min_current,
            branch.max_current,
            branch.average_current,
            branch.rms_current,
        ] {
            assert!((current - amps).abs() < 1e-14, "{method}: {branch:?}");
        }
    }
}
