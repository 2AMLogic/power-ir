//! The probability that an output is sensitised to one of its related pins,
//! which weighs the `internal_power` arcs of the output. The rule is
//! documented on the parent module.

use super::{Condition, MAX_FUNCTION_BYTES, MAX_FUNCTION_PINS};
use crate::liberty::Pin;

/// Duty of a related pin that the output function does not name.
const OUTSIDE_FUNCTION: f64 = 0.5;

/// The parsed `function` of an output pin.
pub(super) struct OutputFunction {
    condition: Condition,
    /// The names the function reads.
    names: Vec<String>,
}

impl OutputFunction {
    /// `None` when `pin` is `three_state` or has no function that the parser
    /// accepts.
    pub(super) fn parse(pin: &Pin) -> Option<Self> {
        let source = pin.function.as_deref()?;
        if pin.three_state || source.len() > MAX_FUNCTION_BYTES {
            return None;
        }
        let mut names = Vec::new();
        let condition = Condition::parse(source, &mut names).ok()?;
        Some(Self { condition, names })
    }

    /// The probability that a change of the pin `related` changes the
    /// function, over independent nets; pins on one net change together.
    ///
    /// `None` when the function names `related` but its Boolean difference
    /// cannot be taken: a name has no net, as an internal state variable, or
    /// there are more than [`MAX_FUNCTION_PINS`] nets.
    pub(super) fn duty(
        &self,
        related: &str,
        net_of: impl Fn(&str) -> Option<usize>,
        static_probability: impl Fn(usize) -> f64,
    ) -> Option<f64> {
        let Some(related) = self.names.iter().position(|name| name == related) else {
            return Some(OUTSIDE_FUNCTION);
        };
        let nets = self
            .names
            .iter()
            .map(|name| net_of(name))
            .collect::<Option<Vec<_>>>()?;
        let toggled = nets[related];
        let mut others: Vec<_> = nets.iter().copied().filter(|&n| n != toggled).collect();
        others.sort_unstable();
        others.dedup();
        if others.len() >= MAX_FUNCTION_PINS {
            return None;
        }
        let probabilities: Vec<_> = others.iter().map(|&n| static_probability(n)).collect();
        // The signal of each name; `None` is the toggled net.
        let signals: Vec<_> = nets.iter().map(|n| others.binary_search(n).ok()).collect();
        let mut high = vec![false; signals.len()];
        let mut duty = 0.0;
        for state in 0..1usize << others.len() {
            let [low_value, high_value] = [false, true].map(|level| {
                for (value, signal) in high.iter_mut().zip(&signals) {
                    *value = signal.map_or(level, |signal| state & (1 << signal) != 0);
                }
                self.condition.evaluate(&high)
            });
            if low_value != high_value {
                duty += probabilities
                    .iter()
                    .enumerate()
                    .map(|(signal, &p)| {
                        if state & (1 << signal) == 0 {
                            1.0 - p
                        } else {
                            p
                        }
                    })
                    .product::<f64>();
            }
        }
        // Round-off can carry the sum of the state probabilities past one.
        Some(duty.min(1.0))
    }
}
