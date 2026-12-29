//! Single-bit storage models for vectorless propagation.

use super::*;
use crate::liberty::{Pin, Sequential, Storage};

/// Estimates combinational and single-bit sequential activity. Pass the
/// resulting netlist to [`crate::power::analyze`]. Each name in `clocks`
/// identifies a net with explicit activity at **two transitions per cycle**.
/// A buffer, inverter or clock gate propagates the annotated clock through its
/// Boolean function. For example, a clock AND a stable independent enable of
/// duty `p` has `2 p` transitions per source cycle. Sampling counts only
/// transitions originating at a clock root. The net activity also includes
/// transitions caused by other inputs to the gate. An unannotated root
/// cannot supply a clock rate. An annotation cuts propagation at its net.
///
/// # Edge-triggered model
///
/// Use the stationary flow of a two-state Markov chain (Bertsekas and
/// Tsitsiklis, *Introduction to Probability*, 2nd ed., §7.3, balance
/// equations). Najm, Goel and Hajj describe the Markov model of sequential
/// switching in [DAC 1995](https://doi.org/10.1145/217474.217602). At a
/// sampling edge let `a = P(F(inputs, 0) = 1)` and
/// `b = P(F(inputs, 1) = 0)` for the Liberty next-state function `F`.
/// The long-run high probability is `q = a/(a+b)`. The mean number of
/// transitions per second is `clock_hz * ((1-q)*a + q*b)`.
/// A hold-only or stopped register retains the default prior and is quiet.
/// Ordinary inputs are independent of the stored bit and sampled afresh at
/// each clock edge. Their annotated toggle rates do not enter this formula.
/// Both state variable names refer to the same stored bit. Output pin
/// functions may use either or both names. Banks, state tables, and
/// `state_function` outputs keep the default and produce a diagnostic.
///
/// # Level-sensitive and asynchronous estimates
///
/// A Liberty `latch` follows its data while its enable is high and holds
/// while low (Liberty Reference Manual 2017.06, ch. 2, `latch` group).
/// With independent enable and data of duty `e` and `d`, estimate the
/// transparent transitions as `e * D(data)` using Najm's zero-delay
/// transition density (IEEE TCAD 12(2), 1993). Add one possible change at
/// each opening, with independent-sample mismatch probability `2*d*(1-d)`.
/// Bound their sum by `D(data)` since passing samples of a signal can only
/// discard transitions. The high probability is `d` for an enabled latch.
/// A permanently closed latch retains the default prior. A latch enable
/// sourced from the flat default is diagnosed. Data-dependent
/// feedback inside the transparent latch function is unsupported.
///
/// Clear and preset act as asynchronous overrides on this stationary bit.
/// Their Boolean functions select the forced state for the output function.
/// The same transition-density rule accounts for assertion and release.
/// This approximates the state immediately after release by its unforced
/// distribution. Simultaneous assertion uses the Liberty H/L collision
/// values. An attainable unspecified or nonstatic collision is diagnosed.
/// This local model omits correlations between nets, data, sampling events
/// and stored state, including reconvergent feedback through external gates.
///
/// Inter-register loops use synchronous fixed-point iteration from the
/// netlist default for up to 128 passes. Both probability and rate must
/// settle (absolute probability and relative rate tolerance `1e-12`, with
/// an absolute rate floor of `1e-12` transitions/s). Unsettled components
/// revert to the default before their fanout is evaluated.
pub fn propagate_sequential_activity(
    library: &Library,
    netlist: &Netlist,
    clocks: &[&str],
) -> Propagation {
    propagate(library, netlist, Some(clocks))
}

pub(super) const MAX_ITERATIONS: usize = 128;

pub(super) fn settled(old: Option<Signal>, new: Option<Signal>) -> bool {
    let (Some(old), Some(new)) = (old, new) else {
        return old == new;
    };
    let r = old.activity.toggles_per_s();
    let s = new.activity.toggles_per_s();
    let rates_close = |a: f64, b: f64| (a - b).abs() <= 1e-12 * a.max(b).max(1.0);
    let clocks_settled = match (old.clock_toggles, new.clock_toggles) {
        (Some(a), Some(b)) => rates_close(a, b),
        (a, b) => a == b,
    };
    clocks_settled
        && old.uses_default == new.uses_default
        && (old.activity.static_probability() - new.activity.static_probability()).abs() <= 1e-12
        && rates_close(r, s)
}

pub(super) struct Register {
    latch: bool,
    control: Expression,
    data: Expression,
    output: Output,
}

impl Register {
    pub(super) fn bind<'a>(
        pins: &Pins<'a>,
        pin: &Pin,
        parsed: &mut HashMap<&'a str, Parsed>,
    ) -> Result<Self, Reason> {
        let model = pins
            .cell
            .sequential_model
            .as_ref()
            .ok_or(Reason::UnsupportedSequential)?;
        let (latch, control, data) = match &model.storage {
            Storage::FlipFlop {
                clocked_on,
                next_state,
            } => (false, clocked_on, next_state),
            Storage::Latch { enable, data_in } => (true, enable, data_in),
        };
        let control = Expression::bind(control, pins, None, parsed)?;
        let data = Expression::bind(data, pins, Some(&model.variables), parsed)?;
        if latch
            && data
                .bindings
                .inputs
                .iter()
                .any(|i| matches!(i, Input::State(_)))
        {
            return Err(Reason::UnsupportedSequential);
        }
        Ok(Self {
            latch,
            control,
            data,
            output: Output::bind(model, pins, pin)?,
        })
    }

    pub(super) fn nets(&self) -> Vec<usize> {
        let mut nets = self.control.bindings.nets.clone();
        nets.extend(&self.data.bindings.nets);
        nets.extend(&self.output.bindings.nets);
        nets.sort_unstable();
        nets.dedup();
        nets
    }

    pub(super) fn evaluate(
        &self,
        values: &[Option<Signal>],
        default: Activity,
    ) -> Result<Signal, Reason> {
        let control = self.control.evaluate(values, default)?;
        let prior = default.static_probability();
        let (q, toggles_per_s) = if self.latch {
            if control.uses_default {
                return Err(Reason::UnknownClock);
            }
            let data = self.data.evaluate(values, default)?.activity;
            let a = data.static_probability();
            let rate = control.activity.toggles_per_s() / 2.0;
            let e = control.activity.static_probability();
            if e == 0.0 && rate == 0.0 {
                (prior, 0.0)
            } else {
                let passed = e * data.toggles_per_s();
                let openings = rate * (2.0 * a * (1.0 - a));
                (a, (passed + openings).min(data.toggles_per_s()))
            }
        } else {
            let rate = control.clock_toggles.ok_or(Reason::UnknownClock)? / 2.0;
            let inputs = self.data.bindings.signals(values, default);
            if !inputs.iter().all(|s| s.activity.is_valid()) {
                return Err(Reason::InvalidActivity);
            }
            let a = probability(&self.data.table(false), &inputs, true);
            let b = probability(&self.data.table(true), &inputs, false);
            if a + b == 0.0 || rate == 0.0 {
                (prior, 0.0)
            } else {
                let q = a / (a + b);
                (q, rate * ((b / (a + b)) * a + q * b).min(1.0))
            }
        };
        self.output.evaluate(
            values,
            default,
            Activity::Aggregate {
                static_probability: q,
                toggles_per_s,
            },
        )
    }
}

/// Evaluate the pin's function on both state variables. Clear and preset are
/// tested in the same input assignment, so tied and mutually exclusive
/// controls keep their local relationship. Both collision bits can be high
/// (or low) even though the ordinary state variables are complements.
struct Output {
    bindings: Bindings,
    clear: Condition,
    preset: Condition,
    // Output value as a function of the ordinary bit (also clear/preset).
    normal: [bool; 2],
    collision: Option<bool>,
}

impl Output {
    fn bind(model: &Sequential, pins: &Pins, pin: &Pin) -> Result<Self, Reason> {
        let mut names = Vec::new();
        let clear = condition(model.clear.as_deref().unwrap_or("0"), &mut names)?;
        let preset = condition(model.preset.as_deref().unwrap_or("0"), &mut names)?;
        let bindings = Bindings::new(&names, pins, None)?;

        // The output may be any Boolean function of the state pair. In a
        // collision the two variables need not be complements.
        let mut variables = model.variables.to_vec();
        let output = condition(
            pin.function.as_deref().ok_or(Reason::MissingFunction)?,
            &mut variables,
        )?;
        if variables.len() != 2 {
            return Err(Reason::UnsupportedSequential);
        }
        let normal = [
            output.evaluate(&[false, true]),
            output.evaluate(&[true, false]),
        ];
        let mut possible = [false; 2];
        for first in [false, true] {
            for second in [false, true] {
                let state = [first, second];
                if model
                    .clear_preset
                    .iter()
                    .zip(state)
                    .all(|(v, bit)| match v.as_deref() {
                        Some("H") => bit,
                        Some("L") => !bit,
                        _ => true,
                    })
                {
                    possible[usize::from(output.evaluate(&state))] = true;
                }
            }
        }
        let collision = (possible[0] != possible[1]).then_some(possible[1]);
        Ok(Self {
            bindings,
            clear,
            preset,
            normal,
            collision,
        })
    }

    fn evaluate(
        &self,
        values: &[Option<Signal>],
        default: Activity,
        stored: Activity,
    ) -> Result<Signal, Reason> {
        let mut inputs = self.bindings.signals(values, default);
        let state_bit = 1usize << inputs.len();
        inputs.push(Signal::data(stored));
        let mut high = vec![false; self.bindings.inputs.len()];
        let mut table = Vec::with_capacity(2 * state_bit);
        for word in 0..2 * state_bit {
            let q = word & state_bit != 0;
            self.bindings.assign(&mut high, word, [q, !q]);
            table.push(
                match (self.clear.evaluate(&high), self.preset.evaluate(&high)) {
                    (false, false) => self.normal[usize::from(q)],
                    (true, false) => self.normal[0],
                    (false, true) => self.normal[1],
                    (true, true) => match self.collision {
                        Some(value) => value,
                        None if !attainable(word, &inputs[..inputs.len() - 1]) => false,
                        None => return Err(Reason::UnsupportedSequential),
                    },
                },
            );
        }
        let mut output = evaluate(&table, &inputs)?;
        output.clock_toggles = None;
        Ok(output)
    }
}

/// Ignore an unspecified collision excluded by a stable control.
fn attainable(word: usize, inputs: &[Signal]) -> bool {
    inputs.iter().enumerate().all(|(bit, signal)| {
        let a = signal.activity;
        a.toggles_per_s() > 0.0
            || if word & (1 << bit) == 0 {
                a.static_probability() < 1.0
            } else {
                a.static_probability() > 0.0
            }
    })
}
