use assert2::{assert, check};

use core::num::NonZeroUsize;

use super::*;
use crate::tuning::plant::{Plant, PlantParams, gyro_noise};
use crate::tuning::probe::test_buffer;
use crate::tuning::{LoopSignals, Measurement, Probe, ProbeConfig, ProbeStatus};

/// The flight loop's tick: 250 Hz.
const DT: f32 = 0.004;

/// A 0.07 square wave for 3 s, washed out as the copter's, and not extended.
const CONFIG: IdentifyConfig = IdentifyConfig {
    amplitude: 0.07,
    duration_s: 3.0,
    washout_tc_s: 0.2,
    noisy: None,
    fit_rows_per_tick: None,
};

/// [`CONFIG`], a noisy window extended to 8 s at twice the amplitude, as the copter's.
const EXTENDED: IdentifyConfig = IdentifyConfig {
    noisy: Some(IdentifyExtension {
        amplitude: 0.14,
        duration_s: 8.0,
    }),
    ..CONFIG
};

/// Angle P (rate per angle) and rate P (moment per rate) of the loops the tests close around
/// the plant: stable on every row's plant.
const ANGLE_P: f32 = 4.0;
const RATE_P: f32 = 0.3;

/// Runs `probe` on `params`'s axis inside an angle loop and a rate loop, as a copter host
/// flies it: the probe's offset on the angle setpoint, the axis's rate (through `corrupt`,
/// given the tick) and last moment back. Returns the finished probe.
fn identify_with(
    params: PlantParams,
    mut probe: IdentifyProbe,
    corrupt: impl Fn(usize, f32) -> f32,
) -> IdentifyProbe {
    let mut plant = Plant::new(params, DT);
    let (mut angle_rad, mut last_moment) = (0.0f32, 0.0f32);
    let mut tick = 0;
    while matches!(probe.status(), IdentifyStatus::Running { .. }) {
        let rate_radps = plant.measure();
        let offset_rad = probe.step(DT, corrupt(tick, rate_radps), last_moment);
        let rate_setpoint_radps = ANGLE_P * (offset_rad - angle_rad);
        last_moment = (RATE_P * (rate_setpoint_radps - rate_radps)).clamp(-1.0, 1.0);
        plant.step(last_moment);
        angle_rad += plant.output() * DT;
        tick += 1;
    }
    probe
}

/// [`identify_with`] on clean signals: the probe's final status.
fn identify(params: PlantParams, probe: IdentifyProbe) -> IdentifyStatus {
    identify_with(params, probe, |_, rate_radps| rate_radps).status()
}

fn model(status: IdentifyStatus) -> RateModel {
    match status {
        IdentifyStatus::Done(model) => model,
        other => panic!("expected Done, got {other:?}"),
    }
}

/// A plant with one lag: the second sits at 1 ms, under a tick.
fn single_lag(gain: f32, lag_s: f32, delay_s: f32) -> PlantParams {
    PlantParams {
        gain,
        lag1_s: lag_s,
        lag2_s: 0.001,
        delay_s,
        ..PlantParams::rate_axis()
    }
}

/// The fit recovers each plant's lag and delay, and its gain, from 3 s of excitation in closed
/// loop: (gain rad/s² per unit moment, lag s, dead time s) → delay ticks. The plant's moment
/// takes effect the dead time plus 1½ ticks on (the probe's one tick and half of the
/// zero-order hold's), and the fit trades delay against lag between near-tied fits, so it holds
/// what the design's phase reads: the fitted lag plus delay within 10% of the plant's two lags
/// plus that time (measured within 1.8%), the delay within a tick of it, and the gain within
/// 10%.
#[test]
fn recovers_lag_delay_and_gain() {
    let rows = [
        ((20.0, 0.02, 0.0), 1.5),
        ((40.0, 0.03, 0.0), 1.5),
        ((10.0, 0.05, 0.0), 1.5),
        ((5.0, 0.2, 0.0), 1.5),
        ((20.0, 0.03, 0.008), 3.5),
        ((20.0, 0.03, 0.02), 6.5),
    ];
    for ((gain, lag_s, delay_s), delay_ticks) in rows {
        let row = format!("gain {gain}, lag {lag_s} s, delay {delay_s} s");
        let fitted = model(identify(
            single_lag(gain, lag_s, delay_s),
            IdentifyProbe::new(CONFIG, test_buffer()),
        ));
        let [now, next, _] = fitted.moment_weights.map(f32::abs);
        let fitted_ticks = fitted.delay_ticks as f32 + next / (now + next);
        check!(
            (fitted_ticks - delay_ticks).abs() <= 1.0,
            "{row}: {fitted:?}"
        );
        let fitted_s = fitted.lag_s().unwrap_or(f32::NAN) + fitted_ticks * DT;
        let plant_s = lag_s + 0.001 + delay_ticks * DT;
        check!(
            (fitted_s - plant_s).abs() <= 0.1 * plant_s,
            "{row}: lag and delay {fitted_s} s against {plant_s} s"
        );
        let accel = fitted.accel_radps2().unwrap_or(f32::NAN);
        check!((accel - gain).abs() <= 0.1 * gain, "{row}: accel {accel}");
        check!((fitted.dt_s - DT).abs() < 1e-6);
    }
}

/// The delay a fit reads in ticks, its half tick included.
fn fitted_ticks(fitted: &RateModel) -> f32 {
    let [now, next, _] = fitted.moment_weights.map(f32::abs);
    fitted.delay_ticks as f32 + next / (now + next)
}

/// Through white gyro noise of about the sim's (0.035 rad/s uniform, 0.02 RMS), the extended
/// window's integrated fit reads each plant's delay within a tick and its lag plus delay within
/// 20%, where the least squares, with the noisy rate among its terms, reads the lag as nothing
/// (#551), and the per-tick fit took the shortest delay (#603): (lag s, dead time s) → delay
/// ticks, as in [`recovers_lag_delay_and_gain`].
#[test]
fn the_integrated_fit_reads_the_delay_through_gyro_noise() {
    let rows = [
        ((0.03, 0.0), 1.5),
        ((0.03, 0.008), 3.5),
        ((0.05, 0.008), 3.5),
        ((0.03, 0.02), 6.5),
    ];
    for ((lag_s, delay_s), delay_ticks) in rows {
        let row = format!("lag {lag_s} s, delay {delay_s} s");
        let params = single_lag(20.0, lag_s, delay_s);
        let mut probe = identify_with(
            params,
            IdentifyProbe::new(EXTENDED, test_buffer()),
            |tick, rate| rate + gyro_noise(tick, 0.035),
        );
        check!(probe.window.len > 1900, "{row}: not extended");
        let fitted = model(probe.status());
        let ticks = fitted_ticks(&fitted);
        check!((ticks - delay_ticks).abs() <= 1.0, "{row}: {fitted:?}");
        let fitted_s = fitted.lag_s().unwrap_or(f32::NAN) + ticks * DT;
        let plant_s = lag_s + 0.001 + delay_ticks * DT;
        check!(
            (fitted_s - plant_s).abs() <= 0.2 * plant_s,
            "{row}: lag and delay {fitted_s} s against {plant_s} s: {fitted:?}"
        );
        let recorded = fit_recorded(&probe.window.split().0)
            .expect("recorded fit")
            .model;
        check!(recorded.lag_s() < Some(0.01), "{row}: {recorded:?}");
    }
}

/// A window that reads noisy at `duration_s` goes on to the extension's length at its
/// amplitude; a quiet one, or a config without one, stops: (case, config, gyro noise in rad/s,
/// ticks recorded, largest offset from 0.1 s past `duration_s`).
#[test]
fn a_noisy_window_is_extended() {
    let params = single_lag(20.0, 0.03, 0.0);
    let rows = [
        ("noisy", EXTENDED, 0.06, 2000, 0.14),
        ("quiet", EXTENDED, 0.0, 750, 0.0),
        ("noisy, no extension", CONFIG, 0.06, 750, 0.0),
    ];
    for (case, config, noise, ticks, peak) in rows {
        let mut probe = identify_with(
            params,
            IdentifyProbe::new(config, test_buffer()),
            |tick, rate| rate + gyro_noise(tick, noise),
        );
        let (window, _, _) = probe.window.split();
        let after = window.offsets[..window.len].iter().skip(775);
        let largest = after.map(|offset| offset.abs()).fold(0.0f32, f32::max);
        check!(
            probe.window.len.abs_diff(ticks) <= 1,
            "{case}: {} ticks",
            probe.window.len
        );
        check!(
            (largest - peak).abs() <= 0.01,
            "{case}: largest offset {largest}"
        );
    }
}

/// The fit a window takes: by least squares when quiet (stiff and ringing, or saturated,
/// included), integrated when noisy, and none when noisy and saturated, which no fit reads
/// (#551).
#[derive(Clone, Copy, Debug)]
enum Taken {
    LeastSquares,
    Integrated,
    Saturated,
}

/// (case, rate P of the closed loop, the square wave's amplitude in rad, gyro noise: the
/// repeating sequence's amplitude and white noise's RMS, both in rad/s, the fit taken). The
/// repeating noise's rows leave over 0.017 rad/s but under half the rate's change
/// unexplained, so the absolute gate alone calls them noisy. Under 0.01 rad/s of white noise
/// at the small amplitude the least squares leaves 0.012 rad/s, under the absolute gate, but
/// 0.85 of the rate's change, as the HIL windows at rate P 0.15 did (0.82–0.87, #306); ten
/// times the amplitude leaves 0.61, quiet, but the 30 ms lag is past what the least squares
/// reads through that noise ([`TRUSTED_LAG_S`]): it reads 5 ticks of delay instead, where the
/// integrated fit reads the lag. A 3 ms lag it keeps.
#[test]
fn a_window_takes_the_fit_its_noise_and_saturation_call_for() {
    let (lagged, prompt) = (single_lag(20.0, 0.03, 0.0), single_lag(20.0, 0.003, 0.0));
    let small = CONFIG.amplitude;
    let rows = [
        ("quiet", RATE_P, small, 0.0, 0.0, Taken::LeastSquares),
        (
            "quiet and stiff",
            4.0 * RATE_P,
            small,
            0.0,
            0.0,
            Taken::LeastSquares,
        ),
        (
            "quiet and saturated",
            40.0,
            small,
            0.0,
            0.0,
            Taken::LeastSquares,
        ),
        ("noisy", RATE_P, small, 0.06, 0.0, Taken::Integrated),
        (
            "noisy and saturated",
            40.0,
            small,
            0.06,
            0.0,
            Taken::Saturated,
        ),
        (
            "moved less than the noise",
            RATE_P,
            small,
            0.0,
            0.01,
            Taken::Integrated,
        ),
        (
            "moved past the noise",
            RATE_P,
            10.0 * small,
            0.0,
            0.01,
            Taken::Integrated,
        ),
    ]
    .map(|row| (lagged, row));
    let short_lag = [(
        prompt,
        (
            "moved past the noise, a short lag",
            RATE_P,
            10.0 * small,
            0.0,
            0.01,
            Taken::LeastSquares,
        ),
    )];
    for (params, (case, rate_p, amplitude, repeating, white_rms, taken)) in
        rows.into_iter().chain(short_lag)
    {
        let config = IdentifyConfig {
            amplitude,
            ..CONFIG
        };
        let mut probe = identify_through_noise(params, config, rate_p, repeating, white_rms);
        let window = &mut probe.window;
        let (samples, scratch, _) = window.split();
        let expected = match taken {
            Taken::LeastSquares => fit_recorded(&samples)
                .map(|fit| fit.model)
                .ok_or(IdentifyAbort::Unexcited),
            Taken::Integrated => fit_integrated(&samples, scratch).ok_or(IdentifyAbort::Unexcited),
            Taken::Saturated => Err(IdentifyAbort::Saturated),
        };
        check!(fit_window(window) == expected, "{case}");
    }
}

/// A quiet window whose lag its moment weights cancel takes the integrated fit, unless its
/// moments clip, when it keeps the least squares; a quiet window whose lag they don't cancel
/// keeps it either way.
#[test]
fn a_quiet_window_with_a_cancelled_lag_takes_the_integrated_fit() {
    // The sim QuadCopterX's first roll window at a 3 ms lag and no gyro noise (#1039).
    let cancelled = RateModel {
        rate_weights: [1.912, -0.912],
        moment_weights: [0.068, -0.022, -0.037],
        delay_ticks: 3,
        dt_s: DT,
    };
    let measured = RateModel::lagged_integrator(31.0, 0.003, 3, DT);
    let rows = [
        ("cancelled", cancelled, 0.0, Ok(Fit::Integrated)),
        (
            "cancelled and clipped",
            cancelled,
            1.0,
            Ok(Fit::Recorded(quietly(cancelled))),
        ),
        (
            "measured",
            measured,
            0.0,
            Ok(Fit::Recorded(quietly(measured))),
        ),
        (
            "measured and clipped",
            measured,
            1.0,
            Ok(Fit::Recorded(quietly(measured))),
        ),
    ];
    for (case, model, moment, taken) in rows {
        let zeros = [0.0; WINDOW_CAPACITY];
        let moments = [moment; WINDOW_CAPACITY];
        let held = [false; WINDOW_CAPACITY];
        let window = Samples {
            rates_radps: &zeros,
            moments: &moments,
            offsets: &zeros,
            held: &held,
            len: 750,
            duration_s: 3.0,
        };
        check!(classify(&window, Some(quietly(model))) == taken, "{case}");
    }
}

/// `model` as a least squares that left almost nothing unexplained.
fn quietly(model: RateModel) -> RecordedFit {
    RecordedFit {
        model,
        residual_radps: 0.0001,
        rate_change_radps: 0.003,
    }
}

/// A quiet window whose lag its weights cancel and whose moments clip only once the extension
/// doubles its excitation keeps the least squares over the extended window, as one clipped
/// from the start does. A 55 ms delay, past the fit's reach, before a 50 ms lag reads as a
/// cancelled lag, which extends the 3 s window; over the 8 s the lag check keeps it, a tenth of
/// the way to its limit.
#[test]
fn a_cancelled_window_that_clips_once_extended_keeps_the_least_squares() {
    let rate_p = 0.8;
    let mut plant = Plant::new(single_lag(20.0, 0.05, 0.055), DT);
    let (mut angle_rad, mut last_moment) = (0.0f32, 0.0f32);
    let mut probe = IdentifyProbe::new(EXTENDED, test_buffer());
    while matches!(probe.status(), IdentifyStatus::Running { .. }) {
        let rate_radps = plant.measure();
        let offset_rad = probe.step(DT, rate_radps, last_moment);
        let rate_setpoint_radps = ANGLE_P * (offset_rad - angle_rad);
        last_moment = (rate_p * (rate_setpoint_radps - rate_radps)).clamp(-1.0, 1.0);
        plant.step(last_moment);
        angle_rad += plant.output() * DT;
    }
    let status = probe.status();
    let (samples, _, _) = probe.window.split();
    let clipped = |moments: &[f32]| {
        let at_limit = moments
            .iter()
            .filter(|m| m.abs() >= SATURATED_MOMENT)
            .count();
        at_limit as f32 > SATURATED_SHARE * moments.len() as f32
    };
    check!(samples.len.abs_diff(2000) <= 1, "{} ticks", samples.len);
    check!(!clipped(&samples.moments[..750]));
    let first = fit_recorded(&Samples {
        len: 751,
        ..samples
    })
    .expect("recorded fit");
    check!(first.model.lag_is_cancelled(), "{first:?}");
    check!(clipped(&samples.moments[..samples.len]));
    let recorded = fit_recorded(&samples).expect("recorded fit");
    check!(!recorded.is_noisy(), "{recorded:?}");
    check!(recorded.model.lag_is_cancelled(), "{recorded:?}");
    check!(status == IdentifyStatus::Done(recorded.model));
}

/// Runs a probe on `config` around `params`'s axis as [`identify_with`] does, at rate P
/// `rate_p`, with gyro noise of the repeating sequence's amplitude and white noise's RMS (both
/// rad/s, the white noise seeded 7). Returns the finished probe.
fn identify_through_noise(
    params: PlantParams,
    config: IdentifyConfig,
    rate_p: f32,
    repeating: f32,
    white_rms: f32,
) -> IdentifyProbe {
    let mut plant = Plant::new(params, DT);
    let (mut angle_rad, mut last_moment) = (0.0f32, 0.0f32);
    let mut probe = IdentifyProbe::new(config, test_buffer());
    let mut white = crate::SplitMix64::new(7);
    let mut tick = 0;
    while matches!(probe.status(), IdentifyStatus::Running { .. }) {
        let noise_radps = gyro_noise(tick, repeating) + white_rms * white.normal();
        let rate_radps = plant.measure() + noise_radps;
        tick += 1;
        let offset_rad = probe.step(DT, rate_radps, last_moment);
        let rate_setpoint_radps = ANGLE_P * (offset_rad - angle_rad);
        last_moment = (rate_p * (rate_setpoint_radps - rate_radps)).clamp(-1.0, 1.0);
        plant.step(last_moment);
        angle_rad += plant.output() * DT;
    }
    probe
}

/// The fit [`classify`] takes for what the least squares leaves unexplained: (case, residual
/// RMS in rad/s, the rate change's RMS in rad/s, the fit taken). Each share sits at least 0.03
/// from a gate: under [`EXTEND_UNEXPLAINED_SHARE`] the least squares stands, between it and
/// [`NOISY_UNEXPLAINED_SHARE`] the window is marginal, past it or the absolute gate noisy (at
/// the absolute gate exactly, not).
#[test]
fn a_window_is_marginal_between_the_extension_and_noise_gates() {
    #[derive(Debug, PartialEq)]
    enum Kind {
        Recorded,
        Marginal,
        Integrated,
    }
    let rows = [
        ("motionless", 0.0, 0.0, Kind::Recorded),
        ("half unexplained", 0.005, 0.01, Kind::Recorded),
        ("0.61 unexplained", 0.0061, 0.01, Kind::Marginal),
        ("0.65 unexplained", 0.0065, 0.01, Kind::Marginal),
        ("0.72 unexplained", 0.0072, 0.01, Kind::Integrated),
        ("0.80 unexplained", 0.008, 0.01, Kind::Integrated),
        (
            "at the absolute gate",
            NOISY_RESIDUAL_RADPS,
            1.0,
            Kind::Recorded,
        ),
        ("past the absolute gate", 0.02, 0.1, Kind::Integrated),
    ];
    let mut window = Window::new(test_buffer());
    let (samples, _, _) = window.split();
    for (case, residual_radps, rate_change_radps, kind) in rows {
        let recorded = RecordedFit {
            model: RateModel::lagged_integrator(27.0, 0.03, 1, DT),
            residual_radps,
            rate_change_radps,
        };
        let taken = match classify(&samples, Some(recorded)) {
            Ok(Fit::Recorded(_)) => Kind::Recorded,
            Ok(Fit::Marginal(_)) => Kind::Marginal,
            Ok(Fit::Integrated) => Kind::Integrated,
            Err(abort) => panic!("{case}: {abort:?}"),
        };
        check!(taken == kind, "{case}");
    }
}

/// A window the least squares leaves marginal at `duration_s` (the white-noise row moved past
/// the noise in [`a_window_takes_the_fit_its_noise_and_saturation_call_for`], 0.61
/// unexplained) goes on to the extension's length at its amplitude and is fitted over the
/// whole window as it reads there: by least squares when the extension lifts it clear of the
/// noise and the lag is short, integrated when the lag is 30 ms, past what the least squares
/// reads through that noise ([`TRUSTED_LAG_S`]), or when an extension a tenth as high leaves the
/// noise to fill it; without an extension it ends at `duration_s` on the fit that reads the lag
/// there: (case, motor lag in s, config, ticks recorded, largest offset from 0.5 s past `duration_s`, once the first amplitude's washout
/// has decayed, the fit taken).
#[test]
fn a_marginal_window_is_extended_then_fitted_as_it_reads() {
    let amplitude = 10.0 * CONFIG.amplitude;
    let rows = [
        (
            "extended",
            0.03,
            IdentifyConfig {
                amplitude,
                ..extended(2.0 * amplitude, 8.0)
            },
            2000,
            2.0 * amplitude,
            Taken::Integrated,
        ),
        (
            "extended, a short lag",
            0.003,
            IdentifyConfig {
                amplitude,
                ..extended(2.0 * amplitude, 8.0)
            },
            2000,
            2.0 * amplitude,
            Taken::LeastSquares,
        ),
        (
            "extended, then noisy",
            0.03,
            IdentifyConfig {
                amplitude,
                ..extended(0.1 * amplitude, 8.0)
            },
            2000,
            0.1 * amplitude,
            Taken::Integrated,
        ),
        (
            "no extension",
            0.03,
            IdentifyConfig {
                amplitude,
                ..CONFIG
            },
            750,
            0.0,
            Taken::Integrated,
        ),
        (
            "no extension, a short lag",
            0.003,
            IdentifyConfig {
                amplitude,
                ..CONFIG
            },
            750,
            0.0,
            Taken::LeastSquares,
        ),
    ];
    for (case, lag_s, config, ticks, peak, taken) in rows {
        let params = single_lag(20.0, lag_s, 0.0);
        let mut probe = identify_through_noise(params, config, RATE_P, 0.0, 0.01);
        let status = probe.status();
        let (window, scratch, _) = probe.window.split();
        let largest = window.offsets[..window.len]
            .iter()
            .skip(875)
            .map(|offset| offset.abs())
            .fold(0.0f32, f32::max);
        check!(
            window.len.abs_diff(ticks) <= 1,
            "{case}: {} ticks",
            window.len
        );
        check!(
            (largest - peak).abs() <= 0.1 * peak,
            "{case}: largest offset {largest}"
        );
        let expected = match taken {
            Taken::LeastSquares => fit_recorded(&window).map(|fit| fit.model),
            Taken::Integrated => fit_integrated(&window, scratch),
            Taken::Saturated => None,
        };
        check!(expected.map(IdentifyStatus::Done) == Some(status), "{case}");
    }
}

/// A window longer than [`WINDOW_CAPACITY`] ticks records its first ones and still fits them.
#[test]
fn a_long_window_fits_its_first_ticks() {
    let config = IdentifyConfig {
        duration_s: 10.0,
        ..CONFIG
    };
    let probe = identify_with(
        single_lag(20.0, 0.03, 0.0),
        IdentifyProbe::new(config, test_buffer()),
        |_, rate| rate,
    );
    check!(probe.window.len == WINDOW_CAPACITY);
    check!(
        matches!(probe.status(), IdentifyStatus::Done(_)),
        "{:?}",
        probe.status()
    );
}

/// The least squares' sums, fed as each tick records, equal the sums of the whole window fed
/// at its end: on a clean window, a noisy one (extended), one with a held tick, and one past
/// [`WINDOW_CAPACITY`] (case, config, gyro noise in rad/s, the tick whose rate is NaN).
#[test]
fn the_streamed_least_squares_equals_the_batch_fit() {
    let long = IdentifyConfig {
        duration_s: 10.0,
        ..CONFIG
    };
    let rows = [
        ("clean", CONFIG, 0.0, None),
        ("noisy", EXTENDED, 0.035, None),
        ("held tick", CONFIG, 0.0, Some(300)),
        ("past capacity", long, 0.0, None),
    ];
    for (case, config, noise, dropped) in rows {
        let mut probe = identify_with(
            single_lag(20.0, 0.03, 0.008),
            IdentifyProbe::new(config, test_buffer()),
            |tick, rate| {
                if Some(tick) == dropped {
                    f32::NAN
                } else {
                    rate + gyro_noise(tick, noise)
                }
            },
        );
        let (samples, _, fit) = probe.window.split();
        let batch = batch_delay_fits(&samples);
        check!(fit.recorded.rows > 0, "{case}");
        check!(fit.recorded == batch, "{case}");
        check!(
            fit.recorded.solve(samples.dt_s()) == fit_recorded(&samples),
            "{case}"
        );
    }
}

/// The rate's change the share gate measures against is its RMS about its mean: a rate that
/// climbs 0.01 rad/s a tick, ±0.001 rad/s from tick to tick, changes by 0.01 ± 0.002, so
/// 0.002 about the mean (a climb alone would read 0).
#[test]
fn the_rate_change_is_measured_about_its_mean() {
    let mut fits = DelayFits::new();
    for tick in 0..400 {
        let wobble_radps = if tick % 2 == 0 { 0.001 } else { -0.001 };
        let rate_radps = 0.01 * tick as f32 + wobble_radps;
        fits.record(rate_radps, 0.1);
    }
    let change_radps = fits.rate_change_radps(fits.rows as f32);
    approx::assert_relative_eq!(change_radps, 0.002, max_relative = 0.01);
}

/// The recorded fit's tick is the window's mean tick summed over its rows and divided back,
/// as a sum of each row's tick, rounding and all: its model is the one at that tick, not at
/// the mean tick itself.
#[test]
fn the_recorded_fit_reads_its_tick_summed_over_its_rows() {
    let mut probe = identify_with(
        single_lag(20.0, 0.03, 0.008),
        IdentifyProbe::new(CONFIG, test_buffer()),
        |_, rate_radps| rate_radps,
    );
    let (samples, _, fit) = probe.window.split();
    let window_dt_s = samples.dt_s();
    let rows_dt_s = (0..fit.recorded.rows).fold(0.0f32, |sum, _| sum + window_dt_s);
    let summed_dt_s = rows_dt_s / fit.recorded.rows as f32;
    // The sum rounds, so the two ticks differ and the check below tells them apart.
    assert!(summed_dt_s != window_dt_s);
    let solved = fit
        .recorded
        .solve(window_dt_s)
        .expect("a recorded fit")
        .model;
    let fits_at = |dt_s| {
        (1..=MAX_DELAY_TICKS).any(|delay_ticks| {
            fit.recorded.sums[delay_ticks - 1]
                .solve()
                .is_some_and(|(solution, _)| model_at(delay_ticks, &solution, dt_s) == solved)
        })
    };
    check!(fits_at(summed_dt_s));
    check!(!fits_at(window_dt_s));
}

/// A probe that fitted a 30 ms lag and 8 ms delay through 0.035 rad/s of gyro noise on
/// [`EXTENDED`], its integrated fit taking `fit_rows_per_tick` rows a tick.
fn noisy_probe(fit_rows_per_tick: Option<NonZeroUsize>) -> IdentifyProbe {
    let config = IdentifyConfig {
        fit_rows_per_tick,
        ..EXTENDED
    };
    identify_with(
        single_lag(20.0, 0.03, 0.008),
        IdentifyProbe::new(config, test_buffer()),
        |tick, rate| rate + gyro_noise(tick, 0.035),
    )
}

/// The integrated fit worked through a budget of rows per call fits the batch fit's model
/// bit for bit, at any budget, in as many calls as its rows take: (window s, dead time s,
/// budget in rows). A row budget of 1 runs on a short window, which takes its 1.2 million rows
/// in as many calls. With no dead time the fit reads a half-tick delay (1½ ticks), its moment
/// on two ticks, and with 8 ms a whole one.
#[test]
fn a_budgeted_integrated_fit_equals_the_batch_fit() {
    let rows = [
        (1.2, 0.008, 1),
        (1.2, 0.008, usize::MAX),
        (8.0, 0.008, 100),
        (8.0, 0.008, 2_000),
        (8.0, 0.008, usize::MAX),
        (8.0, 0.0, 2_000),
        (8.0, 0.0, usize::MAX),
    ];
    for (window_s, delay_s, budget) in rows {
        let config = IdentifyConfig {
            duration_s: window_s,
            noisy: None,
            ..CONFIG
        };
        let mut probe = identify_with(
            single_lag(20.0, 0.03, delay_s),
            IdentifyProbe::new(config, test_buffer()),
            |tick, rate| rate + gyro_noise(tick, 0.06),
        );
        let (samples, scratch, _) = probe.window.split();
        let mut accel = Box::new([0.0; WINDOW_CAPACITY]);
        let batch = fit_integrated(&samples, &mut accel);
        check!(batch.is_some(), "{window_s} s: the batch fit");
        let mut fit = IntegratedFit::start(&samples, FINE_LAGS);
        let mut calls = 1;
        let model = loop {
            if let Some(model) = fit.advance(&samples, scratch, budget) {
                break model;
            }
            calls += 1;
        };
        check!(model == batch, "{window_s} s at {budget} rows");
        let half_tick = model.is_some_and(|model| model.moment_weights[1] != 0.0);
        check!(
            half_tick == (delay_s == 0.0),
            "{window_s} s, {delay_s} s: {model:?}"
        );
        // Each lag's pass and each delay's gain is a row per tick past the first few.
        let len = samples.len;
        let refine_passes = 2 * REFINE_STEPS;
        let grid_points = lag_poles(samples.dt_s()).count();
        let total = (grid_points + refine_passes) * len
            + (grid_points * DELAY_STEPS + refine_passes) * (len - FIRST_ROW);
        check!(
            calls == total.div_ceil(budget).max(1),
            "{window_s} s at {budget} rows: {calls} calls for {total} rows"
        );
    }
}

/// A probe whose integrated fit takes a budget of rows a tick stays running while it fits,
/// offsetting nothing, and fits the model the whole fit does.
#[test]
fn a_probe_fits_over_ticks_and_matches_the_whole_fit() {
    let whole = noisy_probe(None);
    let spread = noisy_probe(NonZeroUsize::new(20_000));
    check!(matches!(whole.status(), IdentifyStatus::Done(_)));
    check!(spread.status() == whole.status());
    check!(spread.window.len == whole.window.len);
    // Done: a further step offsets nothing and changes nothing.
    let mut spread = spread;
    check!(spread.step(DT, 1.0, 1.0) == 0.0);
    check!(spread.status() == whole.status());
}

/// Steps `probe` on a noisy axis until its excitation ends and its integrated fit runs, then
/// `fitting_ticks` more, each offsetting nothing.
fn step_into_fit(probe: &mut IdentifyProbe, fitting_ticks: usize) {
    let mut plant = Plant::new(single_lag(20.0, 0.03, 0.008), DT);
    let (mut angle_rad, mut last_moment) = (0.0f32, 0.0f32);
    let mut tick = 0;
    while matches!(
        probe.status(),
        IdentifyStatus::Running { fitting: false, .. }
    ) {
        let rate_radps = plant.measure();
        let offset_rad = probe.step(DT, rate_radps + gyro_noise(tick, 0.035), last_moment);
        let rate_setpoint_radps = ANGLE_P * (offset_rad - angle_rad);
        last_moment = (RATE_P * (rate_setpoint_radps - rate_radps)).clamp(-1.0, 1.0);
        plant.step(last_moment);
        angle_rad += plant.output() * DT;
        tick += 1;
    }
    assert!(
        matches!(
            probe.status(),
            IdentifyStatus::Running { fitting: true, .. }
        ),
        "{:?}",
        probe.status()
    );
    for _ in 0..fitting_ticks {
        check!(probe.step(DT, 0.0, 0.0) == 0.0);
    }
}

/// While its fit runs over ticks the probe reports running, offsets nothing, and its time
/// goes on; stopped mid-fit it hands back its buffer, which the next probe starts afresh on:
/// a quiet window on another axis fits that axis's model, as on a fresh buffer, with none of
/// the noisy window's sums.
#[test]
fn a_probe_stopped_mid_fit_hands_back_its_buffer() {
    let config = IdentifyConfig {
        fit_rows_per_tick: NonZeroUsize::new(1_000),
        ..EXTENDED
    };
    let mut probe = IdentifyProbe::new(config, test_buffer());
    step_into_fit(&mut probe, 10);
    let IdentifyStatus::Running { elapsed_s, .. } = probe.status() else {
        panic!("not running: {:?}", probe.status());
    };
    check!(elapsed_s > EXTENDED.noisy.map_or(0.0, |noisy| noisy.duration_s));
    let other_axis = || single_lag(35.0, 0.05, 0.004);
    let reused = identify_with(
        other_axis(),
        IdentifyProbe::new(CONFIG, probe.into_buffer()),
        |_, rate| rate,
    );
    let fresh = identify_with(
        other_axis(),
        IdentifyProbe::new(CONFIG, test_buffer()),
        |_, rate| rate,
    );
    check!(matches!(fresh.status(), IdentifyStatus::Done(_)));
    check!(reused.status() == fresh.status());
}

/// The square wave's edges fall at PX4's half-periods (1.0, 0.9, 0.8 s, …), and each edge
/// washes out over the time constant: one time constant after the first rising edge, the
/// offset is about `amplitude·e⁻¹`.
#[test]
fn excites_with_a_washed_out_shrinking_square_wave() {
    let config = IdentifyConfig {
        duration_s: 10.0,
        ..CONFIG
    };
    let mut probe = IdentifyProbe::new(config, test_buffer());
    let offsets: Vec<f32> = (0..2500).map(|_| probe.step(DT, 0.0, 0.0)).collect();
    // Edges: where the offset jumps by most of the amplitude in one tick.
    let edges_s: Vec<f32> = offsets
        .windows(2)
        .enumerate()
        .filter(|(_, pair)| (pair[1] - pair[0]).abs() > 0.5 * config.amplitude)
        .map(|(tick, _)| (tick + 1) as f32 * DT)
        .collect();
    for (edge_s, expected_s) in edges_s.iter().zip([1.0, 1.9, 2.7, 3.4, 4.0]) {
        check!((edge_s - expected_s).abs() <= 1.5 * DT, "{edges_s:?}");
    }
    let one_tc = offsets[(config.washout_tc_s / DT) as usize - 1];
    let expected = config.amplitude * (-1.0f32).exp();
    check!(
        (one_tc - expected).abs() <= 0.05 * config.amplitude,
        "{one_tc}"
    );
}

/// A non-finite rate or moment is recorded as the last finite one, and the recorded-moment fit
/// skips it: the fit still finishes and reads the clean fit's delay, and its lag within 1%.
#[test]
fn holds_a_non_finite_tick_at_the_last_value() {
    let params = single_lag(20.0, 0.02, 0.0);
    let clean = model(identify(params, IdentifyProbe::new(CONFIG, test_buffer())));
    let dropped = model(
        identify_with(
            params,
            IdentifyProbe::new(CONFIG, test_buffer()),
            |tick, rate| {
                if tick == 300 { f32::NAN } else { rate }
            },
        )
        .status(),
    );
    check!(dropped.delay_ticks == clean.delay_ticks, "{dropped:?}");
    let [dropped_s, clean_s] = [dropped, clean].map(|model| model.lag_s().unwrap_or(f32::NAN));
    check!(
        (dropped_s - clean_s).abs() <= 0.01 * clean_s,
        "{dropped:?} against {clean:?}"
    );
}

/// The delay is the shortest whose residual is within the tie share of the least, so rounding
/// doesn't pick between near-equal delays, and the least alone at a share of 0: (residuals per
/// delay from 1, tie share, delay picked).
#[test]
fn picks_the_shortest_of_near_tied_delays() {
    type Row<'a> = (&'a [Option<f32>], f32, Option<usize>);
    let rows: [Row; 8] = [
        (&[Some(3.0), Some(1.0), Some(2.0)], TIE_SHARE, Some(2)),
        (&[Some(1.005), Some(1.0)], TIE_SHARE, Some(1)),
        (&[Some(1.02), Some(1.0)], TIE_SHARE, Some(2)),
        (&[Some(1.0005), Some(1.0)], 0.0, Some(2)),
        (&[Some(1.0), Some(1.0)], 0.0, Some(1)),
        (&[None, Some(0.0), Some(0.0)], TIE_SHARE, Some(2)),
        (&[None, None], TIE_SHARE, None),
        (&[], TIE_SHARE, None),
    ];
    for (residuals, tie_share, delay) in rows {
        check!(
            shortest_tied(residuals, tie_share) == delay,
            "{residuals:?} at {tie_share}"
        );
    }
}

/// A delay's moment effect and residual, as `delay_to_fit` takes them.
type DelayFit = Option<(f32, f32)>;

/// The fit takes the best of the delays whose moment pushes the axis the way it was pushed, and
/// the best of all only when none does: (each delay's moment effect and residual from 1, delay
/// picked).
#[test]
fn fits_a_delay_whose_moment_pushes_the_right_way() {
    let rows: [(&str, &[DelayFit], Option<usize>); 4] = [
        (
            "all push: least residual",
            &[Some((1.0, 2.0)), Some((1.0, 1.0))],
            Some(2),
        ),
        (
            "the least pushes back: the next",
            &[Some((1.0, 1.5)), Some((-1.0, 1.0))],
            Some(1),
        ),
        (
            "none pushes: least of all",
            &[Some((-1.0, 2.0)), Some((-1.0, 1.0))],
            Some(2),
        ),
        ("none solved", &[None, None], None),
    ];
    for (row, fits, delay) in rows {
        check!(delay_to_fit(fits, TIE_SHARE) == delay, "{row}");
    }
}

/// A fit on recorded flight data skips the delays whose model pushes the axis the wrong way:
/// QuadCopterX's first roll fit in RealFlight run 33 (#518) fitted best at 5 ticks with a
/// negative moment effect (−1 rad/s², #529). Which pushing delay wins isn't pinned: the best
/// is 6 ticks (11 rad/s²), and 4 (40 rad/s²) ties with it at 1% by 0.03%, under `f32`
/// summation order.
#[test]
fn a_recorded_fit_reads_a_positive_acceleration() {
    let mut probe = IdentifyProbe::new(CONFIG, test_buffer());
    for line in include_str!("realflight_roll_fit.csv").lines() {
        if line.starts_with('#') {
            continue;
        }
        let (rate, moment) = line.split_once(',').expect("rate,moment");
        let rate_radps = rate.parse().expect("rate");
        let last_moment = moment.parse().expect("moment");
        probe.step(DT, rate_radps, last_moment);
    }
    let model = model(probe.status());
    check!(model.moment_effect() > 0.0, "{model:?}");
    let accel_radps2 = model.accel_radps2().unwrap_or(f32::NAN);
    check!(accel_radps2 > 0.0, "{model:?}: {accel_radps2} rad/s²");
}

/// The windows of a recorded fixture: per line `window,rate,last moment`, `#` lines skipped.
fn realflight_windows<const N: usize>(fixture: &str) -> [Vec<(f32, f32)>; N] {
    let mut windows: [Vec<(f32, f32)>; N] = core::array::from_fn(|_| Vec::new());
    for line in fixture.lines().filter(|line| !line.starts_with('#')) {
        let fields: Vec<&str> = line.split(',').collect();
        let window: usize = fields[0].parse().expect("window");
        let rate_radps = fields[1].parse().expect("rate");
        let last_moment = fields[2].parse().expect("moment");
        windows[window].push((rate_radps, last_moment));
    }
    windows
}

/// The probe's fit to the whole of a recorded window at `dt_s` a tick, with no extension, and
/// the least squares' fit to it.
fn fit_recorded_window(window: &[(f32, f32)], dt_s: f32) -> (RateModel, RecordedFit) {
    let config = IdentifyConfig {
        // Ends on the window's last tick, half a tick clear of rounding.
        duration_s: (window.len() as f32 - 0.5) * dt_s,
        noisy: None,
        ..crate::tuning::autotune::COPTER_IDENTIFY
    };
    let mut probe = identify_recorded(config, window, dt_s);
    let recorded = fit_recorded(&probe.window.split().0).expect("recorded fit");
    (model(probe.status()), recorded)
}

/// A probe on `config` fed a recorded window at `dt_s` a tick, until it stops running.
fn identify_recorded(config: IdentifyConfig, window: &[(f32, f32)], dt_s: f32) -> IdentifyProbe {
    let mut probe = IdentifyProbe::new(config, test_buffer());
    for &(rate_radps, last_moment) in window {
        if !matches!(probe.status(), IdentifyStatus::Running { .. }) {
            break;
        }
        probe.step(dt_s, rate_radps, last_moment);
    }
    probe
}

/// Rate P designed from `fitted` at the copter's loop shaping and the 40 Hz gyro filter.
fn designed_p(fitted: &RateModel, start: crate::controllers::Gains) -> Option<f32> {
    use crate::tuning::autotune::COPTER_LOOP_SHAPING;
    crate::tuning::design_rate(
        fitted,
        start,
        crate::controllers::GyroFilters::low_pass(40.0),
        &COPTER_LOOP_SHAPING,
    )
    .ok()
    .map(|gains| gains.p)
}

/// RealFlight's QuadCopterX identify windows (PR #585's flight check) are quiet, so they take
/// the recorded-moment fit, stop at 3 s on the copter's config (0.35–0.43 unexplained, under
/// [`EXTEND_UNEXPLAINED_SHARE`]), and each designs rate P within the 0.5–1.0 that fit designs
/// on that airframe (#551).
#[test]
fn realflight_quadcopterx_windows_design_rate_p_in_range() {
    let start = crate::controllers::Gains {
        p: 0.5,
        i: 0.1,
        d: 0.004,
    };
    let windows = realflight_windows::<4>(include_str!("realflight_quadcopterx_windows.csv"));
    for (index, window) in windows.iter().enumerate() {
        let (fitted, recorded) = fit_recorded_window(window, DT);
        check!(!recorded.is_noisy(), "window {index}: {recorded:?}");
        check!(
            !recorded.model.lag_is_cancelled(),
            "window {index}: {recorded:?}"
        );
        check!(fitted == recorded.model, "window {index}: {fitted:?}");
        let probe = identify_recorded(crate::tuning::autotune::COPTER_IDENTIFY, window, DT);
        check!(
            probe.status() == IdentifyStatus::Done(fitted),
            "window {index}: {:?}",
            probe.status()
        );
        let p = designed_p(&fitted, start);
        check!(
            p.is_some_and(|p| (0.5..=1.0).contains(&p)),
            "window {index}: P {p:?} from {fitted:?}"
        );
    }
}

/// RealFlight's eXplora roll and pitch rate windows (#539's run 3) are quiet. Pitch keeps the
/// least squares and designs the rate P RealFlight's autotune designed from it, within 5% (the
/// replay reproduced it to two places, #551). Roll's least squares lost its 110 ms motor lag
/// (`docs/findings/explora-roll-lag.md`; RealFlight designed P 0.94 from it): the integrated
/// fit reads the lag, and the design, cancelling 60 ms of it, comes out softer.
#[test]
fn realflight_explora_windows_keep_pitch_and_find_rolls_lag() {
    let start = crate::controllers::Gains {
        p: 0.4,
        i: 0.2,
        d: 0.03,
    };
    // The fixture records a little past the 3 s fitted.
    let windows = realflight_windows::<2>(include_str!("realflight_explora_windows.csv"));
    let [(roll, roll_recorded), (pitch, pitch_recorded)] =
        [0, 1].map(|index| fit_recorded_window(&windows[index][..750], DT));
    for recorded in [roll_recorded, pitch_recorded] {
        check!(!recorded.is_noisy(), "{recorded:?}");
        check!(!recorded.model.lag_is_cancelled(), "{recorded:?}");
    }
    check!(pitch == pitch_recorded.model);
    let pitch_p = designed_p(&pitch, start).unwrap_or(f32::NAN);
    check!((pitch_p - 1.69).abs() <= 0.05 * 1.69, "P {pitch_p}");
    let lag_s = |model: &RateModel| model.lag_s().unwrap_or(f32::NAN);
    check!(lag_s(&roll_recorded.model) < 0.01, "{roll_recorded:?}");
    check!((0.08..=0.13).contains(&lag_s(&roll)), "{roll:?}");
    let roll_p = designed_p(&roll, start).unwrap_or(f32::NAN);
    check!((0.80..0.94).contains(&roll_p), "P {roll_p}");
}

/// RealFlight's Quail X4 windows (#959) are quiet, but gyro noise under the gates cost their
/// least squares the 60 ms motor lag: 9 or 10 ticks and under 5 ms, at 9–17 rad/s². Windows
/// 0, 3, and 4 designed P 1.04–1.15 there, which rang. Window 4 is the closest call: the best
/// lag and delay leave 56% of its rate change too, and explain only 0.050 more of its variance. On the copter's
/// config each window asks for its extension, and the integrated fit reads the lag and
/// more acceleration. (window, the least squares' delay in ticks)
#[test]
fn realflight_quail_x4_windows_that_lost_the_lag_are_excited_longer() {
    let windows = realflight_windows::<5>(include_str!("realflight_quail_x4_windows.csv"));
    for (index, delay_ticks) in [(0, 10), (1, 10), (2, 10), (3, 9), (4, 9)] {
        let window = &windows[index];
        let (fitted, recorded) = fit_recorded_window(window, DT);
        check!(!recorded.is_noisy(), "window {index}: {recorded:?}");
        check!(!recorded.model.lag_is_cancelled(), "window {index}");
        check!(recorded.model.delay_ticks == delay_ticks, "window {index}");
        let [lost_s, read_s] = [&recorded.model, &fitted].map(|m| m.lag_s().unwrap_or(f32::NAN));
        check!(lost_s < 0.005, "window {index}: {recorded:?}");
        check!(
            (0.02..=0.07).contains(&read_s),
            "window {index}: {fitted:?}"
        );
        let [lost, read] = [&recorded.model, &fitted].map(|m| m.accel_radps2());
        check!(read > lost, "window {index}: {read:?} against {lost:?}");
        check!(asks_for_its_extension(window, DT), "window {index}");
    }
}

/// RealFlight's Titan Cobra windows (#781) keep the least squares: its motors are nearly all
/// delay (9–10 ticks and under 2 ms), which the fit reads right.
#[test]
fn realflight_titan_cobra_windows_keep_the_least_squares() {
    let windows = realflight_windows::<3>(include_str!("realflight_titan_cobra_windows.csv"));
    for (index, window) in windows.iter().enumerate() {
        let (fitted, recorded) = fit_recorded_window(window, DT);
        check!(fitted == recorded.model, "window {index}: {fitted:?}");
        check!(!asks_for_its_extension(window, DT), "window {index}");
        check!((9..=10).contains(&fitted.delay_ticks), "window {index}");
        check!(fitted.lag_s().is_some_and(|lag_s| lag_s < 0.002));
    }
}

/// Whether the copter's probe, its first look at the end of `window`, takes its extension and
/// goes on exciting the axis.
fn asks_for_its_extension(window: &[(f32, f32)], dt_s: f32) -> bool {
    let config = IdentifyConfig {
        duration_s: (window.len() as f32 - 0.5) * dt_s,
        noisy: Some(extension_to(10.0)),
        ..crate::tuning::autotune::COPTER_IDENTIFY
    };
    let probe = identify_recorded(config, window, dt_s);
    let running = matches!(
        probe.status(),
        IdentifyStatus::Running { fitting: false, .. }
    );
    running && probe.noisy.is_none()
}

/// The copter's extension, to `duration_s`.
fn extension_to(duration_s: f32) -> IdentifyExtension {
    IdentifyExtension {
        amplitude: 1.4,
        duration_s,
    }
}

/// The lag check of `fitted` over `window`, `rows` rows a call: its outcome and the calls taken.
fn check_lag(window: &mut Window, fitted: RecordedFit, rows: usize) -> (Checked, usize) {
    window.start_check(fitted);
    let mut calls = 1;
    loop {
        if let Some(checked) = window.advance_check(rows) {
            check!(!window.is_checking());
            return (checked, calls);
        }
        calls += 1;
    }
}

/// The lag check reads the same at any budget of rows, in as many calls as its rows take, and
/// ticks recorded once it has started don't change it: on a Quail X4 window that lost its lag
/// and a Titan Cobra one that didn't.
#[test]
fn a_budgeted_lag_check_equals_the_whole_check() {
    let quail = realflight_windows::<5>(include_str!("realflight_quail_x4_windows.csv"));
    let cobra = realflight_windows::<3>(include_str!("realflight_titan_cobra_windows.csv"));
    for (case, ticks, lost) in [("Quail X4", &quail[0], true), ("Cobra", &cobra[0], false)] {
        let mut window = Window::new(test_buffer());
        for &(rate_radps, last_moment) in ticks {
            window.record(DT, rate_radps, last_moment, 0.0);
        }
        let fitted = fit_recorded(&window.split().0).expect("recorded fit");
        let len = window.len;
        let expected = if lost {
            Checked::LagLost
        } else {
            Checked::Kept(fitted.model)
        };
        // 10 lags, each a pass and a gain at every delay, and the free run's one of each.
        let total = 11 * len + (10 * DELAY_STEPS + 1) * (len - FIRST_ROW);
        for rows in [100, 1_400, usize::MAX] {
            let (checked, calls) = check_lag(&mut window, fitted, rows);
            check!(checked == expected, "{case} at {rows} rows");
            check!(calls == total.div_ceil(rows), "{case} at {rows} rows");
            // The next check's window has grown by one tick of rubbish past this one's end.
            window.start_check(fitted);
            window.record(DT, 100.0, -1.0, 0.0);
            check!(window.advance_check(usize::MAX) == Some(expected), "{case}");
            window.len = len;
        }
    }
}

/// What a lag leaves unexplained is measured against the rate change's sum of squares about its
/// own constant, so a steady acceleration, which the constant takes up, counts on neither side.
/// By hand: four rows of a target of mean 1.5 (sum 6, squares 10) leave 10 − 6²/4 = 1 about it,
/// and a moment of squares 2 with no mean, gain 1/2, explains half of that.
#[test]
fn unexplained_change_is_counted_about_its_constant() {
    let mut pass = GainPass::new(Delay {
        ticks: 1,
        half: false,
    });
    pass.sums = GainSums {
        smm: 2.0,
        smc: 0.0,
        scc: 4.0,
        smt: 1.0,
        sct: 6.0,
        stt: 10.0,
        ..GainSums::default()
    };
    let left = pass.unexplained().expect("the moment varies");
    approx::assert_relative_eq!(left.change, 1.0, epsilon = 1e-12);
    approx::assert_relative_eq!(left.residual, 0.5, epsilon = 1e-12);
}

/// A window whose least squares lost the lag aborts as saturated when over a fifth of its
/// moments sit at the limit, so the autotune lowers the gains rather than flying the misread.
#[test]
fn a_window_that_lost_the_lag_and_clips_aborts() {
    let quail = realflight_windows::<5>(include_str!("realflight_quail_x4_windows.csv"));
    // (share of the window's quietest ticks set to the limit, the outcome)
    for (clipped_ticks, expected) in [(0, Checked::LagLost), (200, Checked::Clipped)] {
        let mut window = Window::new(test_buffer());
        for &(rate_radps, last_moment) in &quail[0] {
            window.record(DT, rate_radps, last_moment, 0.0);
        }
        let fitted = fit_recorded(&window.split().0).expect("recorded fit");
        // Scaled so the largest moments reach the limit: the shapes, and so the shares, hold.
        let mut sizes: Vec<f32> = quail[0].iter().map(|(_, moment)| moment.abs()).collect();
        sizes.sort_by(|a, b| b.total_cmp(a));
        let scale = if clipped_ticks == 0 {
            1.0
        } else {
            SATURATED_MOMENT / sizes[clipped_ticks]
        };
        for moment in &mut window.buffer.rows[1][..quail[0].len()] {
            *moment *= scale;
        }
        let (checked, _) = check_lag(&mut window, fitted, usize::MAX);
        check!(checked == expected, "{clipped_ticks} ticks clipped");
        // The probe, its extension still to come.
        let ticks: Vec<(f32, f32)> = quail[0].iter().map(|&(r, m)| (r, m * scale)).collect();
        let config = IdentifyConfig {
            duration_s: (ticks.len() as f32 - 0.5) * DT,
            noisy: Some(extension_to(10.0)),
            ..crate::tuning::autotune::COPTER_IDENTIFY
        };
        let status = identify_recorded(config, &ticks, DT).status();
        let aborted = status == IdentifyStatus::Aborted(IdentifyAbort::Saturated);
        check!(aborted == (expected == Checked::Clipped), "{status:?}");
    }
}

/// A least squares that reproduces its window as well as the grid does still lost the lag when
/// the grid's best lag is past [`TRUSTED_LAG_S`] and it isn't exact; if the window clips too, the
/// check aborts. The model is the one that made the window, so the grid explains no more of it;
/// the residual is what the least squares would have left under gyro noise: (lag in s, on the
/// coarse grid; the moment's height; residual in rad/s; the outcome). The residuals sit either
/// side of [`EXACT_RESIDUAL_RADPS`], the lags are the grid's either side of [`TRUSTED_LAG_S`].
#[test]
fn a_long_lag_is_trusted_only_to_an_exact_least_squares() {
    #[derive(Debug, PartialEq)]
    enum Outcome {
        Kept,
        Lost,
        Clipped,
    }
    let rows = [
        (0.0, 0.3, 0.002, Outcome::Kept),
        (0.0075, 0.3, 0.002, Outcome::Kept),
        (0.01125, 0.3, 0.002, Outcome::Lost),
        (0.01125, 0.3, 0.001, Outcome::Lost),
        (0.01125, 0.3, 0.00025, Outcome::Kept),
        (0.057, 0.3, 0.001, Outcome::Lost),
        (0.057, 0.3, 0.00025, Outcome::Kept),
        (0.0075, 1.0, 0.002, Outcome::Kept),
        (0.01125, 1.0, 0.001, Outcome::Clipped),
        (0.01125, 1.0, 0.00025, Outcome::Kept),
    ];
    for (lag_s, height, residual_radps, expected) in rows {
        let case = format!("{lag_s} s, moment ±{height}, {residual_radps} rad/s");
        let model = RateModel::lagged_integrator(27.0, lag_s, 2, DT);
        let mut window = Window::new(test_buffer());
        fill_with_square_wave(&mut window, &model, height);
        let (samples, scratch, _) = window.split();
        let grid = IntegratedFit::start(&samples, COARSE_LAGS)
            .advance(&samples, scratch, usize::MAX)
            .flatten()
            .and_then(|best| best.lag_s())
            .expect("a lag on the grid");
        check!((grid - lag_s).abs() <= 0.0005, "{case}: grid {grid} s");
        let fitted = RecordedFit {
            model,
            residual_radps,
            rate_change_radps: 0.02,
        };
        let (checked, _) = check_lag(&mut window, fitted, usize::MAX);
        let outcome = match checked {
            Checked::Kept(kept) => {
                check!(kept == model, "{case}");
                Outcome::Kept
            }
            Checked::LagLost => Outcome::Lost,
            Checked::Clipped => Outcome::Clipped,
        };
        check!(outcome == expected, "{case}");
    }
}

/// Records 3 s of `model`'s rate under a 2.5 Hz square wave of moment, `height` high.
fn fill_with_square_wave(window: &mut Window, model: &RateModel, height: f32) {
    let moment = |tick: usize| {
        if (tick / 50).is_multiple_of(2) {
            height
        } else {
            -height
        }
    };
    let (mut last_radps, mut before_radps) = (0.0f32, 0.0f32);
    for tick in 0..750usize {
        let [now, next, _] = model.moment_weights;
        // The model's `u[k − delay]` and `u[k − delay − 1]`, zero before the wave starts.
        let felt = |ticks_ago: usize| tick.checked_sub(ticks_ago).map_or(0.0, moment);
        let rate_radps = model.rate_weights[0] * last_radps
            + model.rate_weights[1] * before_radps
            + now * felt(model.delay_ticks)
            + next * felt(model.delay_ticks + 1);
        window.record(DT, rate_radps, tick.checked_sub(1).map_or(0.0, moment), 0.0);
        (before_radps, last_radps) = (last_radps, rate_radps);
    }
}

/// The free run settles whatever pole was fitted: one under 0, no lag, runs as 0 and one at or
/// past 1, which never settles, just under it.
#[test]
fn a_free_run_holds_the_pole_to_a_lag() {
    let fitted = RateModel::lagged_integrator(27.0, 0.05, 6, DT);
    for (pole, least, most) in [(-0.3, 0.0, 0.0), (0.5, 0.5, 0.5), (1.01, 0.999, 0.99999)] {
        let model = RateModel {
            rate_weights: [1.0 + pole, -pole],
            ..fitted
        };
        let run = Pass::free_run(&model).pole();
        check!((least..=most).contains(&run), "pole {pole}: {run}");
    }
}

/// A window no lag solves on keeps the least squares: too short for any delay, motionless, or
/// under a constant moment, whatever the model, a pole past 1 or NaN weights included.
#[test]
fn a_lag_check_with_nothing_to_compare_keeps_the_least_squares() {
    let healthy = RateModel::lagged_integrator(27.0, 0.03, 3, DT);
    let growing = RateModel {
        rate_weights: [2.01, -1.01],
        ..healthy
    };
    let unsolved = RateModel {
        moment_weights: [f32::NAN; 3],
        ..healthy
    };
    let rows = [
        ("empty", 0, 0.0),
        ("too short", FIRST_ROW + 1, 0.3),
        ("motionless", 750, 0.0),
        ("constant moment", 750, 0.3),
    ];
    for (case, len, moment) in rows {
        for model in [healthy, growing, unsolved] {
            // Over EXACT_RESIDUAL_RADPS, so a lag on the grid would send it on.
            let inexact = RecordedFit {
                residual_radps: 0.002,
                ..quietly(model)
            };
            let mut window = Window::new(test_buffer());
            for _ in 0..len {
                window.record(DT, 0.0, moment, 0.0);
            }
            let (checked, _) = check_lag(&mut window, inexact, usize::MAX);
            let kept = match checked {
                Checked::Kept(kept) => kept.delay_ticks == model.delay_ticks,
                _ => false,
            };
            check!(kept, "{case}: {checked:?}");
            // Known from its length alone, so it takes one call at one row.
            if len <= FIRST_ROW + 1 {
                let (_, calls) = check_lag(&mut window, inexact, 1);
                check!(calls == 1, "{case}: {calls} calls");
            }
        }
    }
}

/// While the check of a 3 s window runs over ticks the probe goes on exciting the axis, as the
/// window may yet be extended: a window that kept its lag ends there, with the 3 s fit, and one
/// that lost it goes on to 8 s with no gap. With no extension left the excitation ends first.
#[test]
fn a_probe_excites_the_axis_while_it_checks_the_lag() {
    let lagged = single_lag(27.0, 0.06, 0.016);
    let rows = NonZeroUsize::new(1_400);
    let spread = |config| IdentifyConfig {
        fit_rows_per_tick: rows,
        ..config
    };
    let mut probe = IdentifyProbe::new(spread(EXTENDED), test_buffer());
    let mut plant = Plant::new(lagged, DT);
    let (mut angle_rad, mut last_moment, mut checking) = (0.0f32, 0.0f32, 0);
    while matches!(probe.status(), IdentifyStatus::Running { .. }) {
        let rate_radps = plant.measure();
        let offset_rad = probe.step(DT, rate_radps, last_moment);
        if probe.window.is_checking() {
            checking += 1;
            check!(offset_rad != 0.0, "tick {checking} of the check");
        }
        let rate_setpoint_radps = ANGLE_P * (offset_rad - angle_rad);
        last_moment = (RATE_P * (rate_setpoint_radps - rate_radps)).clamp(-1.0, 1.0);
        plant.step(last_moment);
        angle_rad += plant.output() * DT;
    }
    // 212 rows a tick of a 751-tick window, less the first few of each delay, at 1,400 a tick.
    check!((100..=115).contains(&checking), "{checking} ticks");
    check!(probe.window.len.abs_diff(751 + checking) <= 1);
    let whole = identify(lagged, IdentifyProbe::new(EXTENDED, test_buffer()));
    check!(probe.status() == whole);

    // Out of extensions: the excitation ends, then the check runs.
    let mut probe = IdentifyProbe::new(spread(CONFIG), test_buffer());
    step_quietly_into_fit(&mut probe, lagged);
    check!(probe.window.is_checking());
    check!(probe.step(DT, 0.0, 0.0) == 0.0);
}

/// Steps `probe` around `params`'s axis with no noise until its excitation ends.
fn step_quietly_into_fit(probe: &mut IdentifyProbe, params: PlantParams) {
    let mut plant = Plant::new(params, DT);
    let (mut angle_rad, mut last_moment) = (0.0f32, 0.0f32);
    while matches!(
        probe.status(),
        IdentifyStatus::Running { fitting: false, .. }
    ) {
        let rate_radps = plant.measure();
        let offset_rad = probe.step(DT, rate_radps, last_moment);
        let rate_setpoint_radps = ANGLE_P * (offset_rad - angle_rad);
        last_moment = (RATE_P * (rate_setpoint_radps - rate_radps)).clamp(-1.0, 1.0);
        plant.step(last_moment);
        angle_rad += plant.output() * DT;
    }
}

/// RealFlight's eXplora roll rate windows of PR #1051's flight check, on the copter's config at
/// each window's mean tick (`docs/findings/explora-roll-lag.md`): main's 3 s window reads its
/// delay at the fit's ceiling, [`MAX_DELAY_TICKS`], with no lag to speak of, so it's excited
/// longer; the window read noisy at 3 s and excited to 8 s reads 5 ticks and a 113 ms motor lag, past the
/// cancelled-lag cap, so the design cancels 60 ms of it and P comes out 0.550 (1.19 cancelled
/// whole).
#[test]
fn realflight_explora_roll_windows_read_the_lag_once_extended() {
    use crate::tuning::autotune::{COPTER_IDENTIFY, COPTER_MAX_CANCELLED_LAG_S};
    // The autotune's starting rate gains on that flight.
    let start = crate::controllers::Gains {
        p: 0.6504,
        i: 0.1301,
        d: 0.0017,
    };
    let filters = crate::controllers::GyroFilters::low_pass(40.0);
    let windows = realflight_windows::<2>(include_str!("realflight_explora_roll_windows.csv"));
    let [three_seconds, eight_seconds] = &windows;
    let (_, recorded) = fit_recorded_window(three_seconds, 0.003999);
    check!(recorded.model.delay_ticks == MAX_DELAY_TICKS);
    check!(recorded.model.lag_s().is_some_and(|lag_s| lag_s < 0.01));
    check!(asks_for_its_extension(three_seconds, 0.003999));

    let fitted = model(identify_recorded(COPTER_IDENTIFY, eight_seconds, 0.004108).status());
    let gains = crate::tuning::design_rate(
        &fitted,
        start,
        filters,
        &crate::tuning::autotune::COPTER_LOOP_SHAPING,
    )
    .expect("a design");
    let lag_s = fitted.lag_s().unwrap_or(f32::NAN);
    check!((4..=6).contains(&fitted.delay_ticks), "{fitted:?}");
    check!((0.09..=0.13).contains(&lag_s), "{fitted:?}: lag {lag_s} s");
    let d_per_p = gains.d / gains.p;
    check!(
        (d_per_p - COPTER_MAX_CANCELLED_LAG_S).abs() < 1e-4,
        "{gains:?}"
    );
    check!((0.50..=0.60).contains(&gains.p), "{gains:?}");
}

/// A tick of [`HIL_WINDOWS`]: the board's tick in s, its estimated rate and RealFlight's true
/// rate in rad/s, and the moment commanded on the tick before.
#[derive(Clone, Copy, Debug)]
struct HilTick {
    dt_s: f32,
    estimate_radps: f32,
    truth_radps: f32,
    last_moment: f32,
}

/// The HIL fixture: QuadCopterX in RealFlight flown by the ARK FPV's `hil` firmware on core's
/// defaults (#306).
const HIL_WINDOWS: &str = include_str!("hil_quadcopterx_windows.csv");

/// The fixture's windows at the start's rate P 0.15.
const HIL_START_WINDOWS: core::ops::Range<usize> = 0..8;

/// The fixture's window that designed the pitch rate P run 1 flew, on a ringing pitch with
/// 5.5 ms ticks: its true rate leaves 0.85 unexplained too, so only its estimate is checked.
const HIL_RINGING_WINDOW: usize = 11;

fn hil_windows() -> [Vec<HilTick>; 12] {
    let mut windows: [Vec<HilTick>; 12] = core::array::from_fn(|_| Vec::new());
    for line in HIL_WINDOWS.lines().filter(|line| !line.starts_with('#')) {
        let fields: Vec<f32> = line
            .split(',')
            .map(|field| field.parse().expect("number"))
            .collect();
        windows[fields[0] as usize].push(HilTick {
            dt_s: fields[1],
            estimate_radps: fields[2],
            truth_radps: fields[3],
            last_moment: fields[4],
        });
    }
    windows
}

/// A recorded HIL window through the copter's probe, unextended (a recording can't be excited
/// further), on the estimated or the true rate: the least squares' fit, and the probe's.
fn fit_hil_window(window: &[HilTick], truth: bool) -> (RecordedFit, IdentifyStatus) {
    let config = IdentifyConfig {
        noisy: None,
        ..crate::tuning::autotune::COPTER_IDENTIFY
    };
    let mut probe = IdentifyProbe::new(config, test_buffer());
    for tick in window {
        let rate_radps = if truth {
            tick.truth_radps
        } else {
            tick.estimate_radps
        };
        probe.step(tick.dt_s, rate_radps, tick.last_moment);
    }
    let recorded = fit_recorded(&probe.window.split().0).expect("recorded fit");
    (recorded, probe.status())
}

/// The HIL windows at rate P 0.15 through the board's estimate move the axis less than its
/// 0.01 rad/s of gyro noise: the least squares leaves 0.012–0.013 rad/s, under the absolute
/// gate, but 0.82–0.87 of the rate's change unexplained, and read 1–2 ticks for a true 3–4,
/// designing rate P 0.87–2.95. They read noisy, as does the ringing window run 1 flew its
/// pitch rate P 1.23 from (0.90), and the integrated fit designs within their true rates'
/// least-squares designs (0.60–0.87) and the 35% over them it runs on RealFlight's windows
/// (`docs/architecture/autotune-design-search.md`). Their true rates leave at most 0.66
/// and stay on the least squares. So do the estimate's windows at rate P 0.94, but the lag check
/// sends window 10 on (it leaves 0.061, its least squares reading the acceleration 1.5× high)
/// and keeps 9 (0.007); 8, at 0.033, is too near the limit to hold to either
/// (`docs/findings/hil-noise-dominated-windows.md`).
#[test]
fn hil_windows_under_the_gyro_noise_read_noisy() {
    let start = crate::controllers::BodyRateControllerConfig::default().roll_gains;
    let (low_p, high_p) = (0.60, 0.87 * 1.35);
    for (index, window) in hil_windows().iter().enumerate() {
        let (truth, _) = fit_hil_window(window, true);
        if index != HIL_RINGING_WINDOW {
            check!(!truth.is_noisy(), "window {index}, truth: {truth:?}");
        }
        check!(
            !truth.model.lag_is_cancelled(),
            "window {index}, truth: {truth:?}"
        );
        let (estimate, status) = fit_hil_window(window, false);
        let noisy = HIL_START_WINDOWS.contains(&index) || index == HIL_RINGING_WINDOW;
        if !noisy {
            check!(!estimate.is_noisy(), "window {index}: {estimate:?}");
            let kept = status == IdentifyStatus::Done(estimate.model);
            check!(
                index == 8 || kept == (index == 9),
                "window {index}: {status:?}"
            );
            continue;
        }
        check!(
            estimate.residual_radps < NOISY_RESIDUAL_RADPS,
            "window {index}: {estimate:?}"
        );
        check!(estimate.is_noisy(), "window {index}: {estimate:?}");
        let IdentifyStatus::Done(fitted) = status else {
            panic!("window {index}: {status:?}");
        };
        check!(
            fitted != estimate.model,
            "window {index}: the least squares' fit"
        );
        let p = designed_p(&fitted, start);
        check!(
            p.is_some_and(|p| (low_p..=high_p).contains(&p)),
            "window {index}: P {p:?} from {fitted:?}"
        );
    }
}

/// An axis that never moves can't be fitted: no delay's sums solve.
#[test]
fn a_motionless_axis_is_unexcited() {
    let mut probe = IdentifyProbe::new(CONFIG, test_buffer());
    while matches!(probe.status(), IdentifyStatus::Running { .. }) {
        probe.step(DT, 0.0, 0.0);
    }
    check!(probe.status() == IdentifyStatus::Aborted(IdentifyAbort::Unexcited));
}

/// Once finished, the probe offsets nothing and keeps its result.
#[test]
fn a_finished_probe_offsets_nothing() {
    let mut probe = IdentifyProbe::new(CONFIG, test_buffer());
    while matches!(probe.status(), IdentifyStatus::Running { .. }) {
        probe.step(DT, 0.0, 0.0);
    }
    let status = probe.status();
    check!(probe.step(DT, 1.0, 1.0) == 0.0);
    check!(probe.status() == status);
}

/// Through [`Probe`], identification adds its offset to the loop's setpoint and reports a
/// [`Measurement::Identify`] once done.
#[test]
fn probe_injects_the_offset_on_the_setpoint() {
    let mut probe = Probe::new(ProbeConfig::Identify(CONFIG), test_buffer());
    let signals = LoopSignals {
        setpoint: 0.1,
        ..LoopSignals::default()
    };
    let setpoint = probe.step(DT, &signals);
    check!(setpoint > 0.1 && setpoint <= 0.1 + CONFIG.amplitude);

    let fitted = identify(
        single_lag(20.0, 0.02, 0.0),
        IdentifyProbe::new(CONFIG, test_buffer()),
    );
    let status = ProbeStatus::from(fitted);
    assert!(matches!(
        status,
        ProbeStatus::Done(Measurement::Identify(_))
    ));
}

/// Each field's requirement: (field changed, valid).
#[test]
fn validate_checks_each_field() {
    let rows = [
        (CONFIG, true),
        (
            IdentifyConfig {
                amplitude: 0.0,
                ..CONFIG
            },
            false,
        ),
        (
            IdentifyConfig {
                amplitude: -0.07,
                ..CONFIG
            },
            true,
        ),
        (
            IdentifyConfig {
                amplitude: f32::NAN,
                ..CONFIG
            },
            false,
        ),
        (
            IdentifyConfig {
                duration_s: 0.0,
                ..CONFIG
            },
            false,
        ),
        (
            IdentifyConfig {
                duration_s: f32::INFINITY,
                ..CONFIG
            },
            false,
        ),
        (
            IdentifyConfig {
                washout_tc_s: 0.0,
                ..CONFIG
            },
            false,
        ),
        (EXTENDED, true),
        (extended(-0.14, 8.0), true),
        (extended(0.0, 8.0), false),
        (extended(f32::NAN, 8.0), false),
        (extended(0.14, 3.0), true),
        (extended(0.14, 2.9), false),
        (extended(0.14, f32::INFINITY), false),
    ];
    for (config, valid) in rows {
        check!(config.validate().is_ok() == valid, "{config:?}");
    }
}

/// [`CONFIG`] extended to `duration_s` at `amplitude`.
fn extended(amplitude: f32, duration_s: f32) -> IdentifyConfig {
    IdentifyConfig {
        noisy: Some(IdentifyExtension {
            amplitude,
            duration_s,
        }),
        ..CONFIG
    }
}

/// A pole in (0, 1) is a lag; one at or below 0 a lag under a tick, so 0 (#563); one at or
/// past 1 none: (pole, lag).
#[test]
fn lag_needs_a_pole_below_one() {
    let rows = [
        (0.9, Some(-DT / 0.9f32.ln())),
        (0.0, Some(0.0)),
        (-0.2, Some(0.0)),
        (1.0, None),
        (1.2, None),
    ];
    for (pole, lag_s) in rows {
        let model = RateModel {
            rate_weights: [1.0 + pole, -pole],
            moment_weights: [0.1, 0.0, 0.0],
            delay_ticks: 1,
            dt_s: DT,
        };
        check!(model.lag_s() == lag_s, "pole {pole}");
        // 0.1 of moment per tick, over (1 − p)·dt with a pole at or below 0 taken as 0.
        let accel = lag_s.map(|_| 0.1 / ((1.0 - pole.max(0.0)) * DT));
        check!(model.accel_radps2() == accel, "pole {pole}");
    }
}

/// The moment weights cancel the lag when under half their weight is left at its pole: the
/// sim QuadCopterX's misread 3 ms lags (#1039) do, a single moment weight never does, and
/// neither does a model with no lag pole or a weight that isn't a number.
#[test]
fn a_lag_is_cancelled_when_its_weights_vanish_at_its_pole() {
    // (case, pole, moment weights, cancelled)
    let rows = [
        (
            "sim 3 ms lag read 51 ms",
            0.912,
            [0.068, -0.022, -0.037],
            true,
        ),
        (
            "sim 3 ms lag read growing",
            1.02,
            [0.068, -0.022, -0.046],
            true,
        ),
        ("a fifth left", 1.0, [1.0, -0.7, 0.0], true),
        (
            "a quarter left of small weights",
            1.0,
            [0.1, -0.06, 0.0],
            true,
        ),
        ("cancelled a tick back", 0.5, [1.0, -0.5, 0.0], true),
        ("cancelled two ticks back", 0.5, [1.0, 0.0, -0.25], true),
        (
            "a fifth left beside two ticks back",
            1.0,
            [0.3, 0.0, -0.2],
            true,
        ),
        (
            "two fifths left beside two ticks back",
            1.0,
            [0.45, 0.0, -0.2],
            true,
        ),
        ("two thirds left", 1.0, [1.0, -0.2, 0.0], false),
        ("one weight", 0.9, [0.1, 0.0, 0.0], false),
        ("no lag pole", 0.0, [0.1, -0.05, 0.0], false),
        // Cancelled at the pole, were it a lag: m₀ + m₁/p = 0.
        ("a pole under 0", -0.5, [0.068, 0.034, 0.0], false),
        ("a NaN pole", f32::NAN, [0.068, -0.022, -0.037], false),
        ("a NaN weight", 0.912, [0.068, f32::NAN, -0.037], false),
        (
            "an infinite weight",
            0.912,
            [f32::INFINITY, -0.022, -0.037],
            false,
        ),
        ("no weight", 0.912, [0.0, 0.0, 0.0], false),
    ];
    for (case, pole, moment_weights, cancelled) in rows {
        let model = RateModel {
            rate_weights: [1.0 + pole, -pole],
            moment_weights,
            delay_ticks: 3,
            dt_s: DT,
        };
        check!(model.lag_is_cancelled() == cancelled, "{case}");
    }
}

// The batch fits the streamed and budgeted ones must equal.

/// The least squares over a recorded window in one pass, as [`Window::record`] streams it:
/// each tick in turn, a held one as not finite.
fn fit_recorded(window: &Samples) -> Option<RecordedFit> {
    batch_delay_fits(window).solve(window.dt_s())
}

/// The least squares' sums over a recorded window fed at once, each tick in turn.
fn batch_delay_fits(window: &Samples) -> DelayFits {
    let mut fits = DelayFits::new();
    for tick in 0..window.len {
        let rate_radps = if window.held[tick] {
            f32::NAN
        } else {
            window.rates_radps[tick]
        };
        fits.record(rate_radps, window.moments[tick]);
    }
    fits
}

/// The integrated fit in one call, as one loop over the grid ([`IntegratedFit`] in a single
/// [`advance`](IntegratedFit::advance) must match it bit for bit): the model, `None` when the
/// window is too short to fit any delay or no delay solves. `accel` is scratch for each lag's
/// moment.
fn fit_integrated(window: &Samples, accel: &mut [f32; WINDOW_CAPACITY]) -> Option<RateModel> {
    let len = window.len;
    let dt_s = window.duration_s / len.max(1) as f32;
    // The first tick every delay's two moment terms and the rate's last tick reach.
    let first = MAX_DELAY_TICKS + 1;
    if len <= first + 1 {
        return None;
    }
    let integrator = Integrator::new(dt_s);
    let mut best: [Option<LagFit>; DELAY_STEPS] = [None; DELAY_STEPS];
    let mut previous_pole = 0.0;
    let mut poles = lag_poles(dt_s).peekable();
    while let Some(pole) = poles.next() {
        lag_through(window.moments, pole, len, accel);
        let next_pole = poles.peek().copied().unwrap_or(pole);
        for (step, best) in best.iter_mut().enumerate() {
            let fit = fit_gain(window, accel, Delay::at(step), first, integrator);
            if fit.is_some_and(|fit| best.is_none_or(|kept| fit.residual < kept.residual)) {
                *best = fit.map(|fit| LagFit {
                    pole,
                    bracket: [previous_pole, next_pole],
                    ..fit
                });
            }
        }
        previous_pole = pole;
    }
    let effects = best.map(|fit| fit.map(|fit| (fit.gain, fit.residual)));
    let step = delay_to_fit(&effects, 0.0)? - 1;
    let delay = Delay::at(step);
    let grid_fit = best[step]?;
    let LagFit { pole, gain, .. } = refine(window, delay, grid_fit, first, integrator, accel);
    let [now, next] = delay.split().map(|share| share * gain * (1.0 - pole));
    Some(RateModel {
        rate_weights: [1.0 + pole, -pole],
        moment_weights: [now, next, 0.0],
        delay_ticks: delay.ticks,
        dt_s,
    })
}

/// `moments` through a lag of pole `pole` into `accel`, over the first `len` ticks:
/// `a[k] = p·a[k−1] + (1 − p)·u[k]`.
fn lag_through(
    moments: &[f32; WINDOW_CAPACITY],
    pole: f32,
    len: usize,
    accel: &mut [f32; WINDOW_CAPACITY],
) {
    let mut lagged = 0.0;
    for (accel, moment) in accel.iter_mut().zip(moments).take(len) {
        lagged = pole * lagged + (1.0 - pole) * moment;
        *accel = lagged;
    }
}

/// `grid_fit` at `delay`, its pole refined by golden section within its bracket on the
/// residual; the grid's own fit if no refined pole beats it. `accel` is scratch for each
/// pole's lagged moment.
fn refine(
    window: &Samples,
    delay: Delay,
    grid_fit: LagFit,
    first: usize,
    integrator: Integrator,
    accel: &mut [f32; WINDOW_CAPACITY],
) -> LagFit {
    let mut fit_at = |pole: f32| {
        lag_through(window.moments, pole, window.len, accel);
        fit_gain(window, accel, delay, first, integrator).map(|fit| LagFit { pole, ..fit })
    };
    let [mut low, mut high] = grid_fit.bracket;
    let mut best = grid_fit;
    for _ in 0..REFINE_STEPS {
        let left = high - GOLDEN * (high - low);
        let right = low + GOLDEN * (high - low);
        let (Some(left_fit), Some(right_fit)) = (fit_at(left), fit_at(right)) else {
            break;
        };
        let kept = if left_fit.residual < right_fit.residual {
            high = right;
            left_fit
        } else {
            low = left;
            right_fit
        };
        if kept.residual < best.residual {
            best = kept;
        }
    }
    best
}

/// The lag grid's poles at ticks of `dt_s`: a lag of 0 (pole 0), then `e^(−dt/τ)` for each
/// lag `τ` on [`FINE_LAGS`].
fn lag_poles(dt_s: f32) -> impl Iterator<Item = f32> {
    let lags_s =
        core::iter::successors(Some(FINE_LAGS.min_s), |lag_s| Some(lag_s * FINE_LAGS.ratio))
            .take_while(|lag_s| *lag_s <= FINE_LAGS.max_s);
    core::iter::once(0.0).chain(lags_s.map(move |lag_s| libm::expf(-dt_s / lag_s)))
}
/// Fits `y[k] − y[k−1] ≈ gain·x[k] + constant`, both sides through `integrator`, over ticks
/// `first..` of the window by least squares, `x` the lagged moment at `delay` (`a[k − d + 1]`,
/// or its mean with `a[k − d]` at a half tick); `None` when it doesn't vary. Integrated, the
/// constant is a ramp, so it's a regressor like the moment. Sums in `f64`: the residual cancels
/// to a small share of the target's, and delays differ by a smaller one still.
fn fit_gain(
    window: &Samples,
    accel: &[f32; WINDOW_CAPACITY],
    delay: Delay,
    first: usize,
    integrator: Integrator,
) -> Option<LagFit> {
    let [now, next] = delay.split().map(f64::from);
    let carry = integrator.carry;
    let (mut moment, mut constant, mut target) = (0.0f64, 0.0f64, 0.0f64);
    let (mut smm, mut smc, mut scc, mut smt, mut sct, mut stt) = (0.0f64, 0.0, 0.0, 0.0, 0.0, 0.0);
    for tick in first..window.len {
        let felt = tick + 1 - delay.ticks;
        let x = now * f64::from(accel[felt]) + next * f64::from(accel[felt - 1]);
        let change = f64::from(window.rates_radps[tick] - window.rates_radps[tick - 1]);
        moment = carry * moment + x;
        constant = carry * constant + 1.0;
        target = carry * target + change;
        smm += moment * moment;
        smc += moment * constant;
        scc += constant * constant;
        smt += moment * target;
        sct += constant * target;
        stt += target * target;
    }
    let det = smm * scc - smc * smc;
    // A lagged moment that doesn't vary apart from the constant (or a NaN) leaves the gain
    // and the constant unsolved.
    let varies = det > f64::EPSILON * smm * scc;
    if !varies {
        return None;
    }
    let gain = (smt * scc - smc * sct) / det;
    let trim = (smm * sct - smc * smt) / det;
    let residual = (stt - gain * smt - trim * sct).max(0.0);
    Some(LagFit {
        pole: 0.0,
        bracket: [0.0; 2],
        gain: gain as f32,
        residual: residual as f32,
    })
}
