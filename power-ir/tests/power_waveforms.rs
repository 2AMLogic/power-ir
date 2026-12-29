//! Analytic checks for the switching-current waveforms of a power report.
//!
//! Every expected point, cycle mean and charge is a hand calculation with
//! the rules documented on `power::waveforms`. The transient runs are
//! compared with the closed form of an RC node under a triangle, within a
//! bound evaluated from the method's own amplification factor.

use power_ir::pdn::transient::{Dynamics, Method, TransientOptions, Waveform};
use power_ir::pdn::{Model, NodeId, SolveOptions};
use power_ir::power::{
    current_taps, current_waveforms, InstancePower, Power, Report, SwitchingTiming,
    SwitchingWindow, TapMapping, Untimed, WaveformError,
};

/// Seconds per nanosecond.
const NS: f64 = 1e-9;
/// Seconds per picosecond.
const PS: f64 = 1e-12;
/// Stage split of TR-BDF2 and its BDF2 coefficients, as the module documents
/// them.
const GAMMA: f64 = 2.0 - std::f64::consts::SQRT_2;
const D0: f64 = (2.0 - GAMMA) / (1.0 - GAMMA);
const D1: f64 = -1.0 / (GAMMA * (1.0 - GAMMA));
const D2: f64 = (1.0 - GAMMA) / GAMMA;
const METHODS: [Method; 2] = [Method::BackwardEuler, Method::TrBdf2];

fn watts(leakage_w: f64, internal_w: f64, switching_w: f64) -> Power {
    Power {
        leakage_w,
        internal_w,
        switching_w,
    }
}

fn entry(name: &str, power: Power) -> InstancePower {
    InstancePower {
        instance: name.into(),
        power,
    }
}

fn report_of(entries: &[InstancePower]) -> Report {
    Report {
        instances: entries.to_vec(),
        total: Power::default(),
    }
}

fn mapping(instance: &str, node: NodeId) -> TapMapping {
    TapMapping {
        instance: instance.into(),
        node,
    }
}

fn window(instance: &str, start_s: f64, duration_s: f64) -> SwitchingWindow {
    SwitchingWindow {
        instance: instance.into(),
        start_s,
        duration_s,
    }
}

fn timing(
    period_s: f64,
    cycles: usize,
    untimed: Untimed,
    windows: Vec<SwitchingWindow>,
) -> SwitchingTiming {
    SwitchingTiming {
        period_s,
        cycles,
        untimed,
        windows,
    }
}

/// A 1 V ideal pad on `pad` behind `r` ohm to `load`.
fn rc_pdn(r: f64) -> (Model, NodeId, NodeId) {
    let mut pdn = Model::new();
    let pad = pdn.add_node("pad");
    let load = pdn.add_node("load");
    pdn.add_segment(pad, load, r);
    pdn.add_ideal_pad(pad, 1.0);
    (pdn, pad, load)
}

fn options(method: Method, step: f64, stop: f64) -> TransientOptions {
    TransientOptions {
        method,
        step,
        stop,
        solve: SolveOptions::default(),
        max_items: usize::MAX,
    }
}

fn times(waveform: &Waveform) -> Vec<f64> {
    waveform.points.iter().map(|&(at, _)| at).collect()
}

fn currents(waveform: &Waveform) -> Vec<f64> {
    waveform.points.iter().map(|&(_, amps)| amps).collect()
}

/// The charge a piecewise-linear waveform draws over its span, in
/// ampere-seconds: the trapezoid rule between its points, which is exact
/// for the waveform.
fn charge(points: &[(f64, f64)]) -> f64 {
    points
        .windows(2)
        .map(|pair| (pair[1].0 - pair[0].0) * (pair[0].1 + pair[1].1) / 2.0)
        .sum()
}

fn assert_near(actual: f64, expected: f64, tolerance: f64) {
    assert!(
        (actual - expected).abs() <= tolerance,
        "{actual} is not within {tolerance} of {expected}"
    );
}

fn assert_close(actual: f64, expected: f64) {
    assert!(
        (actual - expected).abs() <= 1e-12 * expected.abs().max(actual.abs()),
        "{actual} is not close to {expected}"
    );
}

/// `assert_eq!` for errors: NaN never equals itself, so compare the Debug
/// rendering too.
fn assert_error<T: PartialEq + std::fmt::Debug>(actual: T, expected: T) {
    let rendered = format!("{actual:?}");
    assert!(
        actual == expected || rendered == format!("{expected:?}"),
        "got {actual:?}, expected {expected:?}"
    );
}

#[test]
fn one_triangle_sits_on_the_leakage_between_its_knots() {
    // 2 mW of leakage and 18 mW of switching over a 1 ns cycle at 1 V: a
    // constant 2 mA and a triangle of area 18 pC, so of peak 180 mA when it
    // lasts 200 ps, opening at 200 ps. Zero at both ends of the window, on
    // the leakage at time zero and at the period.
    let (pdn, _, load) = rc_pdn(2.0);
    let report = report_of(&[entry("u1", watts(0.002, 0.0, 0.018))]);
    let (start, duration) = (200.0 * PS, 200.0 * PS);
    let (mid, end) = (start + duration / 2.0, start + duration);
    let timing = timing(NS, 1, Untimed::Reject, vec![window("u1", start, duration)]);

    let waveforms = current_waveforms(&report, &pdn, 1.0, &timing, &[mapping("u1", load)]).unwrap();
    assert_eq!(waveforms.len(), 1);
    assert_eq!(waveforms[0].node, load);
    assert_eq!(times(&waveforms[0]), [0.0, start, mid, end, NS]);
    for (amps, expected) in currents(&waveforms[0])
        .into_iter()
        .zip([0.002, 0.002, 0.182, 0.002, 0.002])
    {
        assert_near(amps, expected, 1e-14);
    }
    assert_eq!(waveforms[0].points[0].1, 0.002);
    assert_eq!(waveforms[0].points[1].1, 0.002);
    // Between the knots the waveform is linear: a quarter into the rise,
    // the current is the leakage and half the peak.
    let quarter = start + duration / 4.0;
    assert_near(waveforms[0].at(quarter).unwrap(), 0.002 + 0.09, 1e-14);
    assert_eq!(waveforms[0].at(NS / 2.0), Some(0.002));

    // The mean over the cycle is the tap current of the instance.
    let taps = current_taps(&report, &pdn, 1.0, &[mapping("u1", load)]).unwrap();
    let points = &waveforms[0].points;
    assert_near(charge(points) / NS, taps[0].current, 1e-12 * 0.2);
    assert_near(taps[0].current, 0.020, 1e-15);
}

#[test]
fn instances_sharing_a_node_sum_pointwise_where_windows_overlap() {
    // On one node, over a 1 ns cycle at 1 V: u1 of 1 mW leakage and 4 mW
    // dynamic (a signed -0.5 mW of internal power and 4.5 mW of switching),
    // a triangle from 100 ps for 200 ps with a 40 mA peak; u2 of 6 mW from
    // 200 ps for 200 ps, a 60 mA peak, over the fall of u1; and u3 of 2 mW
    // of leakage alone, which adds no knot.
    //
    //   t (ps)     0     100           200                  300        400    1000
    //   I (A)    0.003  0.003   0.003 + 0.040      0.003 + 0.060    0.003   0.003
    let (pdn, _, load) = rc_pdn(2.0);
    let report = report_of(&[
        entry("u1", watts(0.001, -0.0005, 0.0045)),
        entry("u2", watts(0.0, 0.006, 0.0)),
        entry("u3", watts(0.002, 0.0, 0.0)),
    ]);
    let mappings = [
        mapping("u1", load),
        mapping("u2", load),
        mapping("u3", load),
    ];
    let windows = vec![
        window("u1", 100.0 * PS, 200.0 * PS),
        window("u2", 200.0 * PS, 200.0 * PS),
        window("u3", 700.0 * PS, 100.0 * PS),
    ];
    let plan = timing(NS, 1, Untimed::Reject, windows.clone());

    let waveforms = current_waveforms(&report, &pdn, 1.0, &plan, &mappings).unwrap();
    assert_eq!(waveforms.len(), 1);
    assert_eq!(
        times(&waveforms[0]),
        [0.0, 100.0 * PS, 200.0 * PS, 300.0 * PS, 400.0 * PS, NS]
    );
    let expected = [0.003, 0.003, 0.043, 0.063, 0.003, 0.003];
    for (amps, expected) in currents(&waveforms[0]).into_iter().zip(expected) {
        assert_near(amps, expected, 1e-14);
    }
    // Halfway down the fall of u1, at 20 mA, and up the rise of u2, at 30 mA.
    assert_near(
        waveforms[0].at(250.0 * PS).unwrap(),
        0.003 + 0.020 + 0.030,
        1e-14,
    );

    // The order of the mapping and of the windows does not matter.
    let mut shuffled_windows = windows.clone();
    shuffled_windows.swap(0, 2);
    let shuffled = timing(NS, 1, Untimed::Reject, shuffled_windows);
    let reversed = [
        mapping("u3", load),
        mapping("u1", load),
        mapping("u2", load),
    ];
    assert_eq!(
        current_waveforms(&report, &pdn, 1.0, &shuffled, &reversed).unwrap(),
        waveforms
    );
}

#[test]
fn the_cycle_mean_matches_the_dc_taps_over_one_and_many_cycles() {
    // Three nodes at 1.2 V over 1 ns. Node `a` shares two overlapping
    // triangles and a leakage-only instance; node `b` carries two staggered
    // triangles, one opening at time zero and one ending at the period;
    // node `c` a negative triangle that cancels a positive one, plus a
    // leakage. The mean of every waveform over its span, one cycle or many,
    // is its node's tap current to within 1e-12 of the largest current of
    // the node: the rounding of the two sums.
    let mut pdn = Model::new();
    let pad = pdn.add_node("pad");
    let a = pdn.add_node("a");
    let b = pdn.add_node("b");
    let c = pdn.add_node("c");
    pdn.add_ideal_pad(pad, 1.2);
    for node in [a, b, c] {
        pdn.add_segment(pad, node, 1.0);
    }
    let report = report_of(&[
        entry("u1", watts(0.001, -0.0005, 0.0045)),
        entry("u2", watts(0.0, 0.006, 0.0)),
        entry("u3", watts(0.002, 0.0, 0.0)),
        entry("u4", watts(0.0, 0.0, 0.003)),
        entry("u5", watts(0.0, 0.001, 0.002)),
        entry("u6", watts(0.0, -0.002, 0.0)),
        entry("u7", watts(0.001, 0.0, 0.002)),
    ]);
    let mappings = [
        mapping("u1", a),
        mapping("u2", a),
        mapping("u3", a),
        mapping("u4", b),
        mapping("u5", b),
        mapping("u6", c),
        mapping("u7", c),
    ];
    let windows = vec![
        window("u1", 100.0 * PS, 200.0 * PS),
        window("u2", 200.0 * PS, 200.0 * PS),
        window("u3", 700.0 * PS, 100.0 * PS),
        window("u4", 0.0, 200.0 * PS),
        window("u5", 800.0 * PS, 200.0 * PS),
        window("u6", 500.0 * PS, 400.0 * PS),
        window("u7", 300.0 * PS, 400.0 * PS),
    ];
    assert_eq!(800.0 * PS + 200.0 * PS, NS);
    let supply_v = 1.2;
    let taps = current_taps(&report, &pdn, supply_v, &mappings).unwrap();
    assert_eq!(
        taps.iter().map(|tap| tap.node).collect::<Vec<_>>(),
        [a, b, c]
    );
    // The dynamic parts cancel on `c` against the internal power of u6.
    assert_near(taps[2].current, 0.001 / supply_v, 1e-18);

    for cycles in [1, 2, 3, 8] {
        let timing = timing(NS, cycles, Untimed::Reject, windows.clone());
        let waveforms = current_waveforms(&report, &pdn, supply_v, &timing, &mappings).unwrap();
        assert_eq!(
            waveforms
                .iter()
                .map(|waveform| waveform.node)
                .collect::<Vec<_>>(),
            [a, b, c],
            "{cycles} cycles"
        );
        for (waveform, tap) in waveforms.iter().zip(&taps) {
            let points = &waveform.points;
            let span = points[points.len() - 1].0 - points[0].0;
            assert_near(span, cycles as f64 * NS, 8.0 * f64::EPSILON * NS);
            let scale = tap.current.abs().max(
                points
                    .iter()
                    .map(|&(_, amps)| amps.abs())
                    .fold(0.0, f64::max),
            );
            let mean = charge(points) / span;
            assert!(
                (mean - tap.current).abs() <= 1e-12 * scale,
                "{cycles} cycles, node {}: mean {mean}, tap {}",
                tap.node.index(),
                tap.current
            );
        }
    }
}

#[test]
fn cycles_join_on_the_leakage_without_a_jump() {
    // Two triangles that touch the ends of the cycle, over three cycles:
    // u1 of 1 mW leakage and 3 mW over the whole cycle, peaking at 6 mA at
    // half the period; u2 of 2 mW over the first half, peaking at 8 mA at a
    // quarter. Every cycle boundary carries the leakage alone.
    let (pdn, _, load) = rc_pdn(2.0);
    let report = report_of(&[
        entry("u1", watts(0.001, 0.0, 0.003)),
        entry("u2", watts(0.0, 0.0, 0.002)),
    ]);
    let mappings = [mapping("u1", load), mapping("u2", load)];
    let windows = vec![window("u1", 0.0, NS), window("u2", 0.0, NS / 2.0)];
    let plan = timing(NS, 3, Untimed::Reject, windows);

    let waveforms = current_waveforms(&report, &pdn, 1.0, &plan, &mappings).unwrap();
    let waveform = &waveforms[0];
    let (quarter, half) = (NS / 4.0, NS / 2.0);
    // Each cycle opens on the leakage and writes the peak of u2, where u1
    // is halfway up, and the peak of u1; only the last one closes the period.
    let mut expected_times = Vec::new();
    for cycle in 0..3 {
        expected_times.extend([0.0, quarter, half].map(|at| (cycle as f64).mul_add(NS, at)));
    }
    expected_times.push(3.0 * NS);
    assert_eq!(times(waveform), expected_times);
    let one_cycle = [0.001, 0.001 + 0.003 + 0.008, 0.001 + 0.006];
    for cycle in 0..3 {
        for (amps, expected) in currents(waveform)[3 * cycle..3 * cycle + 3]
            .iter()
            .zip(one_cycle)
        {
            assert_near(*amps, expected, 1e-15);
        }
    }
    assert_eq!(waveform.points[waveform.points.len() - 1].1, 0.001);
    // No two points share a time, and the cycle boundaries are continuous.
    assert!(waveform.points.windows(2).all(|pair| pair[0].0 < pair[1].0));
    for cycle in 0..=3 {
        let at = cycle as f64 * NS;
        assert_eq!(waveform.at(at), Some(0.001));
        assert_eq!(waveform.before(at), Some(0.001));
    }
    // One cycle alone ends one period in, on the same current.
    let single = timing(NS, 1, Untimed::Reject, plan.windows.clone());
    let one = current_waveforms(&report, &pdn, 1.0, &single, &mappings).unwrap();
    assert_eq!(times(&one[0]), [0.0, quarter, half, NS]);
    assert_eq!(waveform.points[..3], one[0].points[..3]);
    assert_eq!(waveform.points[3], one[0].points[3]);

    let taps = current_taps(&report, &pdn, 1.0, &mappings).unwrap();
    assert_near(
        charge(&waveform.points) / (3.0 * NS),
        taps[0].current,
        1e-12 * 0.012,
    );
}

#[test]
fn untimed_instances_are_refused_or_spread_over_the_whole_cycle() {
    let (pdn, _, load) = rc_pdn(2.0);
    let report = report_of(&[
        entry("u1", watts(0.001, 0.0, 0.003)),
        entry("u2", watts(0.0, 0.0, 0.002)),
    ]);
    let mappings = [mapping("u1", load), mapping("u2", load)];
    let u2 = window("u2", 400.0 * PS, 200.0 * PS);

    // u1 has no window: refused, and the default is to refuse.
    assert_eq!(Untimed::default(), Untimed::Reject);
    let strict = timing(NS, 1, Untimed::Reject, vec![u2.clone()]);
    assert_eq!(
        current_waveforms(&report, &pdn, 1.0, &strict, &mappings),
        Err(WaveformError::MissingWindow {
            instance: "u1".into()
        })
    );

    // Spread over the whole cycle, u1 draws a triangle from time zero to the
    // period with twice its mean, 6 mA, at half the period; u2 one of 20 mA
    // peaking at 500 ps. At 400 ps and 600 ps, u1 is at 4.8 mA.
    let spread = timing(NS, 1, Untimed::WholeCycle, vec![u2.clone()]);
    let waveforms = current_waveforms(&report, &pdn, 1.0, &spread, &mappings).unwrap();
    let waveform = &waveforms[0];
    assert_eq!(
        times(waveform),
        [0.0, 400.0 * PS, 500.0 * PS, 600.0 * PS, NS]
    );
    let expected = [
        0.001,
        0.001 + 0.0048,
        0.001 + 0.006 + 0.020,
        0.001 + 0.0048,
        0.001,
    ];
    for (amps, expected) in currents(waveform).into_iter().zip(expected) {
        assert_near(amps, expected, 1e-15);
    }
    let taps = current_taps(&report, &pdn, 1.0, &mappings).unwrap();
    assert_near(
        charge(&waveform.points) / NS,
        taps[0].current,
        1e-12 * 0.027,
    );

    // A window that names no instance of the report is not used, even when
    // it would be refused on a real instance.
    let stray = timing(
        NS,
        1,
        Untimed::Reject,
        vec![u2.clone(), window("u9", -1.0, 0.0)],
    );
    assert_eq!(
        current_waveforms(&report, &pdn, 1.0, &stray, &mappings),
        Err(WaveformError::MissingWindow {
            instance: "u1".into()
        })
    );
    let spread_stray = timing(
        NS,
        1,
        Untimed::WholeCycle,
        vec![u2, window("u9", -1.0, 0.0)],
    );
    assert_eq!(
        current_waveforms(&report, &pdn, 1.0, &spread_stray, &mappings),
        Ok(waveforms.clone())
    );
}

#[test]
fn rejects_a_bad_voltage_period_mapping_and_window() {
    let (pdn, _, load) = rc_pdn(2.0);
    let report = report_of(&[
        entry("u1", watts(0.0, 0.0, 0.002)),
        entry("u2", watts(0.0, 0.0, 0.003)),
    ]);
    let mappings = [mapping("u1", load), mapping("u2", load)];
    // One window on each end of the cycle: u2 closes exactly at the period.
    let half = NS / 2.0;
    assert_eq!(half + half, NS);
    let good = vec![window("u1", 0.0, half), window("u2", half, half)];
    let valid = timing(NS, 1, Untimed::Reject, good.clone());
    let waveforms = current_waveforms(&report, &pdn, 1.0, &valid, &mappings).unwrap();
    assert_eq!(
        times(&waveforms[0]),
        [0.0, NS / 4.0, half, 3.0 * NS / 4.0, NS]
    );
    // A negative zero opens at time zero too.
    let at_zero = timing(
        NS,
        1,
        Untimed::Reject,
        vec![window("u1", -0.0, half), good[1].clone()],
    );
    assert_eq!(
        current_waveforms(&report, &pdn, 1.0, &at_zero, &mappings),
        Ok(waveforms.clone())
    );

    for supply_v in [0.0, -1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert_error(
            current_waveforms(&report, &pdn, supply_v, &valid, &mappings),
            Err(WaveformError::InvalidSupplyVoltage { supply_v }),
        );
    }
    for period_s in [0.0, -1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let bad = timing(period_s, 1, Untimed::Reject, good.clone());
        assert_error(
            current_waveforms(&report, &pdn, 1.0, &bad, &mappings),
            Err(WaveformError::InvalidPeriod { period_s }),
        );
    }
    assert_eq!(
        current_waveforms(
            &report,
            &pdn,
            1.0,
            &timing(NS, 0, Untimed::Reject, good.clone()),
            &mappings
        ),
        Err(WaveformError::NoCycles { cycles: 0 })
    );
    // The voltage, the period and the cycle count come before the mapping.
    assert_eq!(
        current_waveforms(&report_of(&[]), &pdn, 0.0, &valid, &[]),
        Err(WaveformError::InvalidSupplyVoltage { supply_v: 0.0 })
    );
    assert_eq!(
        current_waveforms(
            &report_of(&[]),
            &pdn,
            1.0,
            &timing(0.0, 0, Untimed::Reject, vec![]),
            &[]
        ),
        Err(WaveformError::InvalidPeriod { period_s: 0.0 })
    );

    // Mappings, as for the taps.
    assert_eq!(
        current_waveforms(&report, &pdn, 1.0, &valid, &[mapping("u1", load)]),
        Err(WaveformError::MissingMapping {
            instance: "u2".into()
        })
    );
    assert_eq!(
        current_waveforms(&report, &pdn, 1.0, &valid, &[]),
        Err(WaveformError::MissingMapping {
            instance: "u1".into()
        })
    );
    assert_eq!(
        current_waveforms(
            &report,
            &pdn,
            1.0,
            &valid,
            &[
                mapping("u1", load),
                mapping("u1", load),
                mapping("u2", load)
            ]
        ),
        Err(WaveformError::DuplicateMapping {
            instance: "u1".into()
        })
    );
    let (other, _, other_load) = rc_pdn(2.0);
    assert_eq!(other_load.index(), load.index());
    assert_ne!(other_load, load);
    assert_eq!(
        current_waveforms(
            &report,
            &pdn,
            1.0,
            &valid,
            &[mapping("u1", load), mapping("u2", other_load)]
        ),
        Err(WaveformError::UnknownNode {
            instance: "u2".into(),
            node: other_load
        })
    );
    assert_eq!(
        current_waveforms(&report, &other, 1.0, &valid, &mappings),
        Err(WaveformError::UnknownNode {
            instance: "u1".into(),
            node: load
        })
    );
    // A clone keeps the identifiers of its model, and an unused mapping is fine.
    assert!(current_waveforms(&report, &pdn.clone(), 1.0, &valid, &mappings).is_ok());
    assert_eq!(
        current_waveforms(
            &report,
            &pdn,
            1.0,
            &valid,
            &[
                mapping("u2", load),
                mapping("u9", load),
                mapping("u1", load)
            ]
        ),
        Ok(waveforms.clone())
    );

    // Windows: an instance has at most one, whether or not the report has it.
    let with = |windows: Vec<SwitchingWindow>| timing(NS, 1, Untimed::Reject, windows);
    assert_eq!(
        current_waveforms(
            &report,
            &pdn,
            1.0,
            &with(vec![good[0].clone(), good[0].clone(), good[1].clone()]),
            &mappings
        ),
        Err(WaveformError::DuplicateWindow {
            instance: "u1".into()
        })
    );
    assert_eq!(
        current_waveforms(
            &report,
            &pdn,
            1.0,
            &with(vec![
                good[0].clone(),
                good[1].clone(),
                window("u9", 0.0, NS),
                window("u9", 0.0, NS)
            ]),
            &mappings
        ),
        Err(WaveformError::DuplicateWindow {
            instance: "u9".into()
        })
    );
    // The first instance of the report with a defect is the one named.
    assert_eq!(
        current_waveforms(
            &report,
            &pdn,
            1.0,
            &with(vec![good[1].clone(), window("u1", 0.0, 0.0)]),
            &mappings
        ),
        Err(WaveformError::InvalidDuration {
            instance: "u1".into(),
            start_s: 0.0,
            duration_s: 0.0
        })
    );
    assert_eq!(
        current_waveforms(
            &report,
            &pdn,
            1.0,
            &with(vec![window("u1", 0.0, 0.0), window("u2", 0.0, 0.0)]),
            &mappings
        ),
        Err(WaveformError::InvalidDuration {
            instance: "u1".into(),
            start_s: 0.0,
            duration_s: 0.0
        })
    );

    let at = |start_s: f64, duration_s: f64, defect: fn(&str, f64, f64) -> WaveformError| {
        let windows = vec![window("u1", start_s, duration_s), good[1].clone()];
        assert_error(
            current_waveforms(&report, &pdn, 1.0, &with(windows), &mappings),
            Err(defect("u1", start_s, duration_s)),
        );
    };
    let non_finite =
        |instance: &str, start_s: f64, duration_s: f64| WaveformError::NonFiniteWindow {
            instance: instance.into(),
            start_s,
            duration_s,
        };
    for (start_s, duration_s) in [
        (f64::NAN, half),
        (0.0, f64::NAN),
        (f64::INFINITY, half),
        (0.0, f64::INFINITY),
        (0.0, f64::NEG_INFINITY),
    ] {
        at(start_s, duration_s, non_finite);
    }
    let invalid = |instance: &str, start_s: f64, duration_s: f64| WaveformError::InvalidDuration {
        instance: instance.into(),
        start_s,
        duration_s,
    };
    // Zero, negative, and too short to open a window at its start: 1e-30 s
    // leaves the end on the start, and 8e-26 s the midpoint on it.
    assert_eq!(half + 1e-30, half);
    assert!(half + 8e-26 > half);
    assert_eq!(half + 4e-26, half);
    for duration_s in [0.0, -half, 1e-30, 8e-26] {
        at(half, duration_s, invalid);
    }
    // Outside the cycle: before time zero, at or past the period, or closing after it.
    let outside =
        |instance: &str, start_s: f64, duration_s: f64| WaveformError::WindowOutsideCycle {
            instance: instance.into(),
            start_s,
            duration_s,
            period_s: NS,
        };
    for (start_s, duration_s) in [
        (-PS, half),
        (NS, half),
        (2.0 * NS, half),
        (half, NS),
        (0.0, 1.5 * NS),
        (NS - PS, 2.0 * PS),
        (NS / 4.0, NS),
    ] {
        at(start_s, duration_s, outside);
    }
    // A negative zero is inside the cycle, and a window closing exactly on
    // the period is the last one allowed.
    assert!(current_waveforms(&report, &pdn, 1.0, &at_zero, &mappings).is_ok());
    assert!(current_waveforms(&report, &pdn, 1.0, &valid, &mappings).is_ok());

    // An empty report has no waveforms, and an unused window is not used.
    assert_eq!(
        current_waveforms(&report_of(&[]), &pdn, 1.0, &valid, &[]),
        Ok(vec![])
    );
}

#[test]
fn non_finite_points_are_refused() {
    // A 1 V pad behind 2 ohm to two load nodes.
    let mut pdn = Model::new();
    let pad = pdn.add_node("pad");
    let load = pdn.add_node("load");
    let spare = pdn.add_node("spare");
    pdn.add_ideal_pad(pad, 1.0);
    pdn.add_segment(pad, load, 2.0).add_segment(pad, spare, 2.0);
    let half = NS / 2.0;
    let windows = |names: &[&str]| names.iter().map(|name| window(name, 0.0, half)).collect();
    let one = |power: Power, supply_v: f64, duration_s: f64| {
        let report = report_of(&[entry("u1", power)]);
        let timing = timing(NS, 1, Untimed::Reject, vec![window("u1", 0.0, duration_s)]);
        current_waveforms(&report, &pdn, supply_v, &timing, &[mapping("u1", load)])
    };
    let non_finite = |current: f64| WaveformError::NonFiniteCurrent {
        instance: "u1".into(),
        current,
    };

    // The leakage current: not finite itself, or overflowing the voltage.
    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert_error(one(watts(bad, 0.0, 0.0), 1.0, half), Err(non_finite(bad)));
    }
    assert_eq!(
        one(watts(f64::MAX, 0.0, 0.0), 1e-300, half),
        Err(non_finite(f64::INFINITY))
    );
    // The peak: a dynamic power that overflows, or a charge too large for
    // the window that carries it. A finite signed internal power is kept.
    assert_eq!(
        one(watts(0.0, f64::MAX, f64::MAX), 1.0, half),
        Err(non_finite(f64::INFINITY))
    );
    assert_eq!(
        one(watts(0.0, 0.0, 1e-3), 1.0, 1e-320),
        Err(non_finite(f64::INFINITY))
    );
    let signed = one(watts(0.0, -0.5, 0.75), 1.0, half).unwrap();
    assert_near(signed[0].points[1].1, 2.0 * 0.25 * NS / half, 1e-12);

    // Each leakage current is finite; their sum at the node is not.
    let three_quarters = f64::MAX * 0.75;
    let leaky = report_of(&[
        entry("u1", watts(three_quarters, 0.0, 0.0)),
        entry("u2", watts(three_quarters, 0.0, 0.0)),
    ]);
    let shared = [mapping("u1", load), mapping("u2", load)];
    let timing = timing(NS, 1, Untimed::Reject, windows(&["u1", "u2"]));
    assert_eq!(
        current_waveforms(&leaky, &pdn, 1.0, &timing, &shared),
        Err(WaveformError::NonFiniteNodeCurrent {
            node: load,
            time: 0.0,
            current: f64::INFINITY
        })
    );
    // Two finite triangles over the first half of the cycle peaking together
    // at a quarter of the period: each of peak 0.6 f64::MAX, which together
    // overflow. On separate nodes they do not meet.
    let fifteenth = f64::MAX * 0.15;
    let pulsing = report_of(&[
        entry("u1", watts(0.0, 0.0, fifteenth)),
        entry("u2", watts(0.0, 0.0, fifteenth)),
    ]);
    let apart = [mapping("u1", load), mapping("u2", spare)];
    for waveform in current_waveforms(&pulsing, &pdn, 1.0, &timing, &apart).unwrap() {
        assert!(waveform.points.iter().all(|&(_, amps)| amps.is_finite()));
        assert!(waveform.points[1].1 > f64::MAX * 0.5);
    }
    assert_eq!(
        current_waveforms(&pulsing, &pdn, 1.0, &timing, &shared),
        Err(WaveformError::NonFiniteNodeCurrent {
            node: load,
            time: half / 2.0,
            current: f64::INFINITY
        })
    );
}

/// The droop of an RC node at rest under a triangle of peak `amps` that
/// opens at `start` for `duration`: superposition of the ramp of slope
/// `2 amps / duration` at `start`, minus twice it at the midpoint, plus it
/// at the end, each ramp of slope `g` leaving
/// `R g [(t - t0) - RC (1 - e^{-(t - t0) / RC})]` after it opens.
fn triangle_droop(r: f64, tau: f64, amps: f64, start: f64, duration: f64) -> impl Fn(f64) -> f64 {
    let slope = 2.0 * amps / duration;
    let ramps = [
        (start, slope),
        (start + duration / 2.0, -2.0 * slope),
        (start + duration, slope),
    ];
    move |t: f64| {
        ramps
            .iter()
            .map(|&(from, gain)| {
                if t <= from {
                    return 0.0;
                }
                r * gain * ((t - from) - tau * (1.0 - (-(t - from) / tau).exp()))
            })
            .sum()
    }
}

/// The amplification factor `x_new / x_old` of a method for `x' = -lambda x`
/// with `z = lambda h`.
fn amplification(method: Method, z: f64) -> f64 {
    match method {
        Method::BackwardEuler => 1.0 / (1.0 + z),
        Method::TrBdf2 => {
            let stage = (1.0 - GAMMA * z / 2.0) / (1.0 + GAMMA * z / 2.0);
            (-D1 * stage - D2) / (D0 + z)
        }
    }
}

/// `1 + m + ... + m^(n - 1)`.
fn geometric(m: f64, n: usize) -> f64 {
    if n == 0 {
        0.0
    } else {
        (1.0 - m.powi(n as i32)) / (1.0 - m)
    }
}

/// Which step a sample ends and whether it is the intermediate stage of
/// TR-BDF2, from its position in the probe of a run without a jump.
fn sample_step(method: Method, index: usize) -> (usize, bool) {
    match method {
        Method::BackwardEuler => (index, false),
        Method::TrBdf2 => (index / 2, index % 2 == 1),
    }
}

/// Bound on the error of the sample of step `n` for one ramp of unit mode
/// amplitude that opens on the grid at `from`. The method reproduces the
/// ramp's affine particular solution exactly and carries its mode with the
/// amplification factor `r`, against `e^{-z}`, so after `k` steps the error
/// is at most `|r - e^{-z}| (1 - m^k) / (1 - m)` from
/// `|r^k - e^{-kz}| = |r - e^{-z}| |sum_j r^j e^{-(k-1-j)z}|`.
fn ramp_error(method: Method, step: f64, tau: f64, n: usize, intermediate: bool, from: f64) -> f64 {
    let z = step / tau;
    let opened = (from / step).round() as usize;
    let whole = n.saturating_sub(opened);
    if whole == 0 && !(intermediate && n >= opened) {
        return 0.0;
    }
    let factor = amplification(method, z);
    let m = factor.abs().max((-z).exp());
    let mut error = (factor - (-z).exp()).abs() * geometric(m, whole);
    if intermediate {
        // The trapezoidal stage the sample ends with takes the mode to
        // `e^{-gamma z}` with its own factor.
        let stage = (1.0 - GAMMA * z / 2.0) / (1.0 + GAMMA * z / 2.0);
        error += (stage - (-GAMMA * z).exp()).abs();
    }
    error
}

/// The bound for the sample of step `n` under the ramps of the triangle,
/// each of mode amplitude `R g RC`.
fn sample_bound(
    method: Method,
    step: f64,
    tau: f64,
    n: usize,
    intermediate: bool,
    r: f64,
    ramps: &[(f64, f64)],
) -> f64 {
    ramps
        .iter()
        .map(|&(from, gain)| {
            r * gain.abs() * tau * ramp_error(method, step, tau, n, intermediate, from)
        })
        .sum()
}

#[test]
fn triangle_pulse_droop_on_an_rc_node_matches_the_closed_form() {
    // 1 V through 0.05 ohm to one node decoupled by 1 nF, a time constant
    // of 50 ps. The node draws 1 mW of leakage, 1 mA, and a triangle of
    // 20 mW over a fifth of a 1 ns cycle, opening at 200 ps: a mean of
    // 20 mA and a peak of 0.4 A. At steps of RC/32 and RC/128, with both
    // methods, every sample is within the ramp bound of the closed form and
    // the peak droop from the operating point is within that bound and the
    // sampling allowance of the closed form's peak.
    let (r, c) = (0.05, 1e-9);
    let tau = r * c;
    let (leakage_w, internal_w, switching_w) = (0.001, 0.004, 0.016);
    let (start, duration) = (200.0 * PS, 100.0 * PS);
    let (mid, end) = (start + duration / 2.0, start + duration);
    let report = report_of(&[entry("u1", watts(leakage_w, internal_w, switching_w))]);
    let mut pdn = Model::new();
    let pad = pdn.add_node("pad");
    let load = pdn.add_node("load");
    pdn.add_ideal_pad(pad, 1.0).add_segment(pad, load, r);
    let plan = timing(NS, 1, Untimed::Reject, vec![window("u1", start, duration)]);
    let mut dynamics = Dynamics::new();
    dynamics.add_capacitor(load, c, 0.0);
    dynamics.waveforms =
        current_waveforms(&report, &pdn, 1.0, &plan, &[mapping("u1", load)]).unwrap();
    assert_eq!(times(&dynamics.waveforms[0]), [0.0, start, mid, end, NS]);
    let amps = 0.4;
    let peak = currents(&dynamics.waveforms[0])
        .into_iter()
        .fold(0.0, f64::max);
    assert_near(peak, leakage_w + amps, 1e-14);

    let slope = 2.0 * amps / duration;
    let ramps = [(start, slope), (mid, -2.0 * slope), (end, slope)];
    let exact = triangle_droop(r, tau, amps, start, duration);
    // The closed form peaks `RC ln(2 - e^{-d / (2RC)})` after the midpoint,
    // where its derivative is zero.
    let tau_star = tau * (2.0 - (-(duration / 2.0) / tau).exp()).ln();
    let peak_droop = exact(mid + tau_star);
    assert!(peak_droop > exact(mid));
    assert!(peak_droop > exact(mid + 2.0 * tau_star));
    assert!(peak_droop > exact(end));
    // Where the derivative vanishes the droop is the IR drop of the current
    // there: below that of the peak, and above a quarter of it, since the
    // peak time is under `RC ln 2` past the midpoint.
    assert!(peak_droop < r * amps && peak_droop > r * amps / 4.0);

    let operating = 1.0 - r * leakage_w;
    let rounding = 64.0 * f64::EPSILON * (1.0 + r * peak);
    // `|u''| <= (R s + |u'|) / RC` with `|u'| <= (R I + u_peak) / RC <= 2 R I / RC`.
    let curvature = r * (slope + 2.0 * amps / tau) / tau;
    for method in METHODS {
        for factor in [32.0, 128.0] {
            let step = tau / factor;
            // Every knot of the waveform falls on the grid, within rounding.
            for from in [start, mid, end] {
                let grid = from / step;
                assert!(
                    (grid - grid.round()).abs() < 1e-9,
                    "{from} / {step} = {grid}"
                );
            }
            let result = pdn
                .transient(&dynamics, &options(method, step, NS), &[load])
                .unwrap();
            assert!(
                result.charge.conserves_charge(),
                "{method}: {:?}",
                result.charge
            );
            let samples = result.waveform_by_index(load.index()).unwrap();
            let two_stages = method == Method::TrBdf2;
            // The stop is a whole number of steps, within rounding.
            assert_eq!(result.steps, (NS / step).round() as usize);
            assert_eq!(
                samples.len(),
                if two_stages {
                    2 * result.steps + 1
                } else {
                    result.steps + 1
                }
            );
            for (index, sample) in samples.iter().enumerate() {
                let (n, mid_stage) = sample_step(method, index);
                let at = if mid_stage {
                    (n as f64 + GAMMA) * step
                } else {
                    n as f64 * step
                };
                assert!((sample.time - at).abs() <= 4.0 * f64::EPSILON * at.max(step));
                let allowed = sample_bound(method, step, tau, n, mid_stage, r, &ramps) + rounding;
                let error = (sample.voltage - (operating - exact(sample.time))).abs();
                assert!(
                    error <= allowed,
                    "{method} at h = RC/{factor}, {sample:?}: \
                     error {error:e} V above bound {allowed:e} V"
                );
            }
            let extrema = &result.nodes[0];
            assert_eq!(extrema.name, "load");
            assert_near(extrema.dc_voltage, operating, rounding);
            assert!(extrema.max_voltage - extrema.dc_voltage <= rounding);
            let index = samples
                .iter()
                .position(|sample| sample.time == extrema.min_time)
                .unwrap();
            let (n, mid_stage) = sample_step(method, index);
            // The lowest sample lies within half the largest sample gap of
            // the closed form's peak, where `u` is flat: at most `|u''| gap^2 / 8`.
            let gap = if two_stages {
                (1.0 - GAMMA) * step
            } else {
                step
            };
            let allowed = sample_bound(method, step, tau, n, mid_stage, r, &ramps)
                + curvature * gap * gap / 8.0
                + rounding;
            assert!(
                (extrema.droop - peak_droop).abs() <= allowed,
                "{method} at h = RC/{factor}: peak droop {} against the closed form \
                 {peak_droop}, allowed {allowed:e}",
                extrema.droop
            );
        }
    }
}

#[test]
fn spreading_two_coincident_windows_lowers_the_peak_droop() {
    // Two instances of 20 mW each, the same report and so the same charge of
    // 40 pC per cycle, on one RC node. Switching in the same window, from
    // 200 ps for 100 ps, they peak at 0.8 A; staggered by 400 ps, at 0.4 A.
    let (r, c) = (0.05, 1e-9);
    let report = report_of(&[
        entry("u1", watts(0.0, 0.004, 0.016)),
        entry("u2", watts(0.0, 0.016, 0.004)),
    ]);
    let mut pdn = Model::new();
    let pad = pdn.add_node("pad");
    let load = pdn.add_node("load");
    pdn.add_ideal_pad(pad, 1.0).add_segment(pad, load, r);
    let mappings = [mapping("u1", load), mapping("u2", load)];
    let coincident = timing(
        NS,
        1,
        Untimed::Reject,
        vec![
            window("u1", 200.0 * PS, 100.0 * PS),
            window("u2", 200.0 * PS, 100.0 * PS),
        ],
    );
    let spread = timing(
        NS,
        1,
        Untimed::Reject,
        vec![
            window("u1", 200.0 * PS, 100.0 * PS),
            window("u2", 600.0 * PS, 100.0 * PS),
        ],
    );
    let run = |timing: &SwitchingTiming, method: Method| {
        let mut dynamics = Dynamics::new();
        dynamics.add_capacitor(load, c, 0.0);
        dynamics.waveforms = current_waveforms(&report, &pdn, 1.0, timing, &mappings).unwrap();
        assert_eq!(dynamics.waveforms.len(), 1);
        let waveform = &dynamics.waveforms[0];
        let peak = currents(waveform).into_iter().fold(0.0, f64::max);
        let result = pdn
            .transient(&dynamics, &options(method, r * c / 64.0, NS), &[load])
            .unwrap();
        assert!(result.charge.conserves_charge());
        (charge(&waveform.points), peak, result)
    };
    for method in METHODS {
        let (together, peak_together, together_result) = run(&coincident, method);
        let (apart, peak_apart, apart_result) = run(&spread, method);
        assert_close(together, apart);
        assert_near(together, 0.040 * NS, 1e-12 * NS);
        assert_near(peak_together, 0.8, 1e-12);
        assert_near(peak_apart, 0.4, 1e-12);
        // The same charge, spread over the cycle: a lower peak current, and
        // a lower peak droop from the operating point.
        let (droop_together, droop_apart) =
            (together_result.nodes[0].droop, apart_result.nodes[0].droop);
        assert!(droop_apart > 0.0, "{method}: {droop_apart}");
        assert!(
            droop_together > droop_apart,
            "{method}: coincident {droop_together}, spread {droop_apart}"
        );
        assert!(
            droop_together < r * 0.8 && droop_apart < r * 0.4,
            "{method}"
        );
    }
}
