use assert2::check;

use super::*;

/// `seconds` of 0.1 s ticks at `speed`.
fn ticks(speed: f32, seconds: f32) -> impl Iterator<Item = Tick> + Clone {
    let n = (seconds / 0.1).round() as usize;
    core::iter::repeat_n((0.1, speed), n)
}

/// One tick of `dt` at `speed`.
fn short(dt: f32, speed: f32) -> impl Iterator<Item = Tick> + Clone {
    core::iter::once((dt, speed))
}

/// (dt, vertical speed)
type Tick = (f32, f32);

/// One row per scenario: a sequence of (dt, vertical speed) ticks and whether the last one
/// reads touched down. Holds are 0.1 s ticks to 1.05 s or 0.95 s, clear of `f32` rounding at
/// the 1 s threshold.
#[test]
fn detects_touchdown_only_after_a_descent_then_a_held_stop() {
    // (name, ticks, touched down)
    let cases: [(_, Vec<Tick>, _); 9] = [
        ("hover before descending", ticks(0.0, 5.0).collect(), false),
        (
            "descend then stop past the hold",
            ticks(-0.7, 2.0)
                .chain(ticks(0.0, 1.0))
                .chain(short(0.05, 0.0))
                .collect(),
            true,
        ),
        (
            "descend then stop short of the hold",
            ticks(-0.7, 2.0)
                .chain(ticks(0.0, 0.9))
                .chain(short(0.05, 0.0))
                .collect(),
            false,
        ),
        ("still descending", ticks(-0.7, 5.0).collect(), false),
        (
            "slow sink stays below the stop band",
            ticks(-0.7, 1.0).chain(ticks(-0.15, 3.0)).collect(),
            false,
        ),
        (
            "a bounce restarts the hold",
            ticks(-0.7, 1.0)
                .chain(ticks(0.0, 0.8))
                .chain(ticks(0.3, 0.1))
                .chain(ticks(0.0, 0.8))
                .collect(),
            false,
        ),
        (
            "jitter inside the stop band counts as stopped",
            ticks(-0.7, 1.0)
                .chain(ticks(0.05, 0.5))
                .chain(ticks(-0.05, 0.5))
                .chain(short(0.05, 0.0))
                .collect(),
            true,
        ),
        (
            "NaN restarts the hold",
            ticks(-0.7, 1.0)
                .chain(ticks(0.0, 0.8))
                .chain(ticks(f32::NAN, 0.1))
                .chain(ticks(0.0, 0.8))
                .collect(),
            false,
        ),
        (
            "NaN keeps the descent",
            ticks(-0.7, 1.0)
                .chain(ticks(f32::NAN, 0.5))
                .chain(ticks(0.0, 1.0))
                .chain(short(0.05, 0.0))
                .collect(),
            true,
        ),
    ];
    run(&cases, TouchdownDetector::default);
}

/// Feeds each row's ticks to a fresh detector and checks the last tick's verdict.
fn run(cases: &[(&str, Vec<Tick>, bool)], detector: impl Fn() -> TouchdownDetector) {
    for (name, ticks, expected) in cases {
        let (name, expected) = (*name, *expected);
        let mut detector = detector();
        let mut down = false;
        for &(dt, speed) in ticks {
            down = detector.update(dt, speed);
        }
        check!(down == expected, "{name}");
        check!(detector.touched_down() == expected, "{name}");
    }
}

#[test]
fn touchdown_latches_until_reset() {
    let mut detector = TouchdownDetector::default();
    detector.update(0.1, -0.7);
    detector.update(1.05, 0.0);
    check!(detector.touched_down());
    check!(detector.update(0.1, -3.0), "latched through later motion");

    detector.reset();
    check!(!detector.touched_down());
    check!(!detector.update(2.0, 0.0), "reset forgets the descent too");
}

/// A 0.15 m/s band and a 2 s hold: jitter the default band rejects counts as stopped, and the
/// default hold no longer touches down.
#[test]
fn reads_touchdown_per_the_configured_band_and_hold() {
    let config = TouchdownConfig {
        stopped_mps: 0.15,
        hold_s: 2.0,
    };
    let jitter = |seconds: f32| ticks(0.12, seconds / 2.0).chain(ticks(-0.12, seconds / 2.0));
    // (name, ticks, touched down)
    let cases: [(_, Vec<Tick>, _); 3] = [
        (
            "jitter in the wider band past the hold",
            ticks(-0.7, 1.0)
                .chain(jitter(2.0))
                .chain(short(0.05, 0.0))
                .collect(),
            true,
        ),
        (
            "stopped past the default hold, short of the configured one",
            ticks(-0.7, 1.0).chain(ticks(0.0, 1.9)).collect(),
            false,
        ),
        (
            "moving past the wider band restarts the hold",
            ticks(-0.7, 1.0)
                .chain(ticks(0.0, 1.5))
                .chain(ticks(0.16, 0.1))
                .chain(ticks(0.0, 1.5))
                .collect(),
            false,
        ),
    ];
    run(&cases, || TouchdownDetector::new(config).expect("valid"));
}

#[test]
fn reset_keeps_the_config() {
    let mut detector = TouchdownDetector::new(TouchdownConfig {
        hold_s: 2.0,
        ..TouchdownConfig::default()
    })
    .expect("valid");
    detector.reset();
    detector.update(0.1, -0.7);
    check!(
        !detector.update(1.5, 0.0),
        "the configured 2 s hold, not the default 1 s"
    );
}

#[test]
fn rejects_each_field_out_of_range() {
    let with = |stopped_mps, hold_s| TouchdownConfig {
        stopped_mps,
        hold_s,
    };
    // (case, config, the field named, or None for valid)
    let cases = [
        ("default", TouchdownConfig::default(), None),
        ("band just below the descent", with(0.19, 1.0), None),
        ("zero band", with(0.0, 1.0), Some("stopped_mps")),
        (
            "band at the descent",
            with(DESCENDING_MPS, 1.0),
            Some("stopped_mps"),
        ),
        ("NaN band", with(f32::NAN, 1.0), Some("stopped_mps")),
        ("zero hold", with(0.1, 0.0), Some("hold_s")),
        ("infinite hold", with(0.1, f32::INFINITY), Some("hold_s")),
    ];
    for (case, config, field) in cases {
        let error = config.validate().err().map(|e| e.to_string());
        let named = match field {
            None => error.is_none(),
            Some(field) => error.as_deref().is_some_and(|e| e.starts_with(field)),
        };
        check!(named, "{case}: {error:?}");
        check!(
            TouchdownDetector::new(config).is_ok() == field.is_none(),
            "{case}"
        );
    }
}

/// What a descending vehicle reads for one tick: (dt, vertical acceleration up, roll and pitch
/// rate norm).
type Reading = (f32, f32, f32);

/// `seconds` of 0.01 s ticks reading `accel_mps2` up and `rotation_radps`.
fn readings(accel_mps2: f32, rotation_radps: f32, seconds: f32) -> Vec<Reading> {
    let n = (seconds / 0.01).round() as usize;
    vec![(0.01, accel_mps2, rotation_radps); n]
}

fn reading_state(accel_mps2: f32, rotation_radps: f32) -> VehicleState {
    VehicleState {
        acceleration_mps2: crate::Vec3::new(0.0, 0.0, accel_mps2),
        angular_velocity_radps: crate::Vec3::new(rotation_radps, 0.0, 0.0),
        ..Default::default()
    }
}

/// One row per scenario at the defaults (the acceleration through a 0.25 s low-pass still
/// under 0.75 m/s² and the rates under 20°/s for 1 s, then a 0.2 s cut whose mean acceleration
/// past −1 m/s² is a fall): the readings, and whether the last tick cuts the thrust and reads
/// touched down. Holds run to 1.05 s or 0.95 s, clear of `f32` rounding.
#[test]
fn cuts_the_thrust_once_still_and_reads_down_when_the_cut_moves_nothing() {
    let still = |seconds| readings(0.0, 0.0, seconds);
    let short = |accel_mps2, rotation_radps| readings(accel_mps2, rotation_radps, 0.05);
    // One 250 Hz tick: a jolt on the ground. RealFlight's read up to 97 m/s² at impact and
    // 5.9 m/s² from 1 s after, and averaged no lower than −0.43 m/s² over any 0.06 s (#736).
    let jolt = |accel_mps2| vec![(0.004, accel_mps2, 0.0)];
    let join = |parts: &[Vec<Reading>]| parts.concat();
    let slow_roll = 10.0_f32.to_radians();
    let fast_roll = 30.0_f32.to_radians();
    // (name, readings, cutting, touched down)
    let cases = [
        (
            "still short of the hold",
            join(&[still(0.9), short(0.0, 0.0)]),
            false,
            false,
        ),
        (
            "still past the hold: cut",
            join(&[still(1.0), short(0.0, 0.0)]),
            true,
            false,
        ),
        (
            "noise within the band counts as still",
            join(&[readings(0.7, slow_roll, 1.0), short(-0.7, slow_roll)]),
            true,
            false,
        ),
        (
            "accelerating restarts the hold",
            join(&[still(0.6), readings(2.0, 0.0, 0.3), still(0.6)]),
            false,
            false,
        ),
        (
            "a one-tick jolt doesn't restart the hold",
            join(&[still(0.6), jolt(22.0), still(0.45)]),
            true,
            false,
        ),
        (
            "rolling restarts the hold",
            join(&[still(0.6), short(0.0, fast_roll), still(0.6)]),
            false,
            false,
        ),
        (
            "an unknown acceleration isn't still",
            join(&[still(0.6), short(f32::NAN, 0.0), still(0.6)]),
            false,
            false,
        ),
        (
            "still through the cut: down",
            join(&[still(1.05), readings(-0.5, 0.0, 0.25)]),
            false,
            true,
        ),
        (
            "a jolt in the cut: still down",
            // Past the 0.06 s fall window, so one tick could end the cut.
            join(&[still(1.05), still(0.1), jolt(-7.0), still(0.15)]),
            false,
            true,
        ),
        (
            "a hard jolt early in the cut: still down",
            // 0.04–0.05 s into the cut: read on its own tick the mean is past the fall (−1.04
            // to −1.27 m/s²), but by the 0.06 s fall window it's −0.82 to −0.88 m/s².
            join(&[still(1.05), jolt(-14.0), still(0.2)]),
            false,
            true,
        ),
        (
            "falls in the cut: flies on",
            join(&[still(1.05), readings(-1.5, 0.0, 0.1)]),
            false,
            false,
        ),
        (
            "an unknown acceleration ends the cut",
            join(&[still(1.05), short(f32::NAN, 0.0)]),
            false,
            false,
        ),
        (
            "after a fall, still again: cuts again",
            // The fall ends the cut at 0.06 s, leaving the low-pass under 0.75 m/s².
            join(&[still(1.05), readings(-1.5, 0.0, 0.1), still(1.15)]),
            true,
            false,
        ),
    ];
    for (name, ticks, cutting, down) in cases {
        let mut detector = DescendTouchdown::default();
        let mut step = DescendStep::default();
        for (dt, accel_mps2, rotation_radps) in ticks {
            step = detector.update(dt, &reading_state(accel_mps2, rotation_radps));
        }
        check!(step.cut_thrust == cutting, "{name}");
        check!(step.touched_down == down, "{name}");
        check!(detector.touched_down() == down, "{name}");
    }
}

/// A vehicle still on the accelerometer and gyros but moving on its ground speed or airspeed
/// (on wings, or through a back transition) isn't still, and its speed ends a cut; an unknown
/// speed doesn't count. One row per reading, at the defaults (1.5 m/s ground speed, 6 m/s
/// airspeed): whether it's cutting after 1.05 s, and down after a further 0.3 s.
#[test]
fn a_known_speed_is_not_still() {
    let moving_state = |ground_speed_mps: f32, airspeed_mps: Option<f32>| VehicleState {
        velocity_mps: crate::Vec3::new(ground_speed_mps, 0.0, f32::NAN),
        airspeed_mps,
        ..Default::default()
    };
    // (name, ground speed m/s, airspeed m/s, cutting after the hold, down after the cut)
    let cases = [
        ("slow over the ground", 1.0, None, true, true),
        ("fast over the ground", 2.0, None, false, false),
        ("unknown ground speed", f32::NAN, None, true, true),
        ("slow through the air", 0.0, Some(4.0), true, true),
        ("fast through the air", 0.0, Some(8.0), false, false),
        ("unusable airspeed", 0.0, Some(f32::NAN), true, true),
    ];
    for (name, ground_speed_mps, airspeed_mps, cutting, down) in cases {
        let state = moving_state(ground_speed_mps, airspeed_mps);
        let mut detector = DescendTouchdown::default();
        check!(
            detector.update(1.05, &state).cut_thrust == cutting,
            "{name}"
        );
        check!(detector.update(0.3, &state).touched_down == down, "{name}");
    }
    // Speed during the cut ends it as a fall does.
    let mut detector = DescendTouchdown::default();
    check!(detector.update(1.05, &moving_state(0.0, None)).cut_thrust);
    let step = detector.update(0.3, &moving_state(5.0, None));
    check!(!step.cut_thrust && !step.touched_down, "speed in the cut");
}

#[test]
fn descend_touchdown_latches_until_reset() {
    let config = DescendTouchdownConfig {
        still_s: 2.0,
        ..Default::default()
    };
    let mut detector = DescendTouchdown::new(config).expect("valid config");
    let still = reading_state(0.0, 0.0);
    detector.update(2.05, &still);
    check!(detector.update(0.25, &still).touched_down);
    let falling = reading_state(-5.0, 1.0);
    check!(detector.update(0.1, &falling).touched_down, "latched");
    detector.reset();
    check!(!detector.touched_down());
    check!(
        !detector.update(1.5, &still).cut_thrust,
        "the configured 2 s hold, not the default 1 s"
    );
}

#[test]
fn rejects_each_descend_touchdown_field_out_of_range() {
    let base = DescendTouchdownConfig::default();
    // (field, config)
    let cases = [
        (
            "still_accel_mps2",
            DescendTouchdownConfig {
                still_accel_mps2: 0.0,
                ..base
            },
        ),
        (
            "accel_filter_s",
            DescendTouchdownConfig {
                accel_filter_s: 0.0,
                ..base
            },
        ),
        (
            "fall_window_s",
            DescendTouchdownConfig {
                fall_window_s: 0.3,
                ..base
            },
        ),
        (
            "max_rotation_radps",
            DescendTouchdownConfig {
                max_rotation_radps: f32::NAN,
                ..base
            },
        ),
        (
            "max_ground_speed_mps",
            DescendTouchdownConfig {
                max_ground_speed_mps: 0.0,
                ..base
            },
        ),
        (
            "max_airspeed_mps",
            DescendTouchdownConfig {
                max_airspeed_mps: f32::NAN,
                ..base
            },
        ),
        (
            "still_s",
            DescendTouchdownConfig {
                still_s: 0.0,
                ..base
            },
        ),
        (
            "cut_s",
            DescendTouchdownConfig {
                cut_s: f32::INFINITY,
                ..base
            },
        ),
        (
            "fall_accel_mps2",
            DescendTouchdownConfig {
                fall_accel_mps2: -1.0,
                ..base
            },
        ),
        (
            "fall_accel_mps2",
            DescendTouchdownConfig {
                fall_accel_mps2: 0.75,
                ..base
            },
        ),
    ];
    for (field, config) in cases {
        let error = config.validate().expect_err(field).to_string();
        check!(error.starts_with(field), "{error}");
        check!(DescendTouchdown::new(config).is_err(), "{field}");
    }
    check!(base.validate().is_ok());
}
