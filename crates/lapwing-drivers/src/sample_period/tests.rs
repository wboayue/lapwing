use approx::assert_relative_eq;
use assert2::check;

use super::*;

const NOMINAL_S: f32 = 0.004;

#[test]
fn starts_at_the_nominal_period() {
    check!(SamplePeriod::new(NOMINAL_S, 0.05, 250.0).period_s() == NOMINAL_S);
}

#[test]
fn moves_a_smoothing_fraction_toward_each_interval_in_band() {
    // (interval s, estimate after one update from 4 ms, smoothing 4)
    let rows = [
        // On nominal: stays.
        (0.004, 0.004),
        // 0.6% fast, the bench IMU: a quarter of the 24 µs.
        (0.003_976, 0.003_994),
        // Just inside ±5% each way.
        (0.004_19, 0.004_047_5),
        (0.003_81, 0.003_952_5),
    ];
    for (interval_s, expected_s) in rows {
        let mut period = SamplePeriod::new(NOMINAL_S, 0.05, 4.0);
        assert_relative_eq!(period.update(interval_s), expected_s, max_relative = 1e-6);
        assert_relative_eq!(period.period_s(), expected_s, max_relative = 1e-6);
    }
}

#[test]
fn skips_intervals_that_arent_the_sensors_period() {
    // Robustness rows: past the band each way, a dropped tick, zero, negative, NaN, ±inf.
    let rows = [
        0.004_21,
        0.003_79,
        0.008,
        0.0,
        -0.004,
        f32::NAN,
        f32::INFINITY,
        f32::NEG_INFINITY,
    ];
    for interval_s in rows {
        let mut period = SamplePeriod::new(NOMINAL_S, 0.05, 4.0);
        period.update(0.003_976);
        let before_s = period.period_s();
        check!(period.update(interval_s) == before_s, "{interval_s}");
        check!(period.period_s() == before_s, "{interval_s}");
    }
}

#[test]
fn converges_on_a_steady_offset_through_jitter() {
    // 0.6% fast with ±5 µs of interrupt latency, alternating: settles within 0.01%.
    let mut period = SamplePeriod::new(NOMINAL_S, 0.05, 250.0);
    for i in 0..5_000 {
        let jitter_s = if i % 2 == 0 { 5e-6 } else { -5e-6 };
        period.update(0.003_976 + jitter_s);
    }
    assert_relative_eq!(period.period_s(), 0.003_976, max_relative = 1e-4);
}

#[test]
fn smoothing_of_one_takes_each_interval_whole() {
    let mut period = SamplePeriod::new(NOMINAL_S, 0.05, 1.0);
    check!(period.update(0.0039) == 0.0039);
    check!(period.update(0.0041) == 0.0041);
}

#[test]
#[should_panic(expected = "nominal period")]
fn refuses_a_nonpositive_nominal() {
    let _ = SamplePeriod::new(0.0, 0.05, 250.0);
}

#[test]
fn refuses_invalid_config() {
    // (nominal s, tolerance, smoothing ticks)
    let rows = [
        (f32::INFINITY, 0.05, 250.0),
        (f32::NAN, 0.05, 250.0),
        (-0.004, 0.05, 250.0),
        (NOMINAL_S, 0.0, 250.0),
        (NOMINAL_S, 1.0, 250.0),
        (NOMINAL_S, f32::NAN, 250.0),
        (NOMINAL_S, 0.05, 0.99),
        (NOMINAL_S, 0.05, f32::INFINITY),
        (NOMINAL_S, 0.05, f32::NAN),
    ];
    for (nominal_s, tolerance, smoothing_ticks) in rows {
        let result =
            std::panic::catch_unwind(|| SamplePeriod::new(nominal_s, tolerance, smoothing_ticks));
        check!(result.is_err(), "{nominal_s} {tolerance} {smoothing_ticks}");
    }
}
