use assert2::check;

use super::*;
use crate::Vec3;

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
    let cases: [(_, Vec<Tick>, _); 10] = [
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
            "a sink at the band's edge isn't stopped",
            ticks(-0.7, 1.0)
                .chain(ticks(-DEFAULT_STOPPED_MPS, 3.0))
                .collect(),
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

/// A tick of a land: `dt` in s, guidance's ground reading, and the velocity (NED axes but up
/// positive, as [`VehicleState::velocity_mps`]).
#[derive(Clone, Copy)]
struct LandTick {
    dt: f32,
    landed: Option<bool>,
    touched_down: Option<bool>,
    wing_may_carry: bool,
    velocity_mps: Vec3,
}

/// Half a second at rest on the ground: binary-exact, so two reach the 1 s hold exactly.
const RESTS: LandTick = LandTick {
    dt: 0.5,
    landed: Some(true),
    touched_down: None,
    wing_may_carry: false,
    velocity_mps: Vec3::new(0.0, 0.0, 0.0),
};

/// [`RESTS`] at `(x, y, z)` m/s.
const fn at_mps(x: f32, y: f32, z: f32) -> LandTick {
    LandTick {
        velocity_mps: Vec3::new(x, y, z),
        ..RESTS
    }
}

/// Guidance reading the ground as `landed`, and no wing.
fn reads(landed: Option<bool>) -> GuidanceReading {
    GuidanceReading {
        landed,
        ..Default::default()
    }
}

/// The first of `ticks` that a fresh [`LandTouchdown`] reads as down.
fn down_at(ticks: &[LandTick]) -> Option<usize> {
    let mut land = LandTouchdown::default();
    ticks.iter().position(|tick| {
        let state = VehicleState {
            velocity_mps: tick.velocity_mps,
            ..Default::default()
        };
        let guidance = GuidanceReading {
            landed: tick.landed,
            touched_down: tick.touched_down,
            wing_may_carry: tick.wing_may_carry,
        };
        land.update(tick.dt, guidance, &state)
    })
}

/// A land that starts on the ground is down after the 1 s hold (two ticks), with no descent,
/// while guidance reads the vehicle landed and it is still (#1066).
#[test]
fn a_land_on_the_ground_is_down_after_a_rest() {
    let read = |landed| LandTick { landed, ..RESTS };
    check!(down_at(&[RESTS; 4]) == Some(1), "at rest");
    check!(down_at(&[read(None); 120]) == None, "not read");
    check!(
        down_at(&[read(Some(false)); 120]) == None,
        "read in the air"
    );

    // A tick at rest, then this one, then rest: (case, tick, whether it breaks the rest).
    let nan = f32::NAN;
    let inf = f32::INFINITY;
    let no_time = |dt| LandTick { dt, ..RESTS };
    let breaks = [
        ("read in the air", read(Some(false)), true),
        ("not read", read(None), true),
        ("just under stopped", at_mps(0.0, 0.0, 0.09), false),
        (
            "just under stopped, sinking",
            at_mps(0.0, 0.0, -0.09),
            false,
        ),
        ("at stopped", at_mps(0.0, 0.0, DEFAULT_STOPPED_MPS), true),
        (
            "sinking at it",
            at_mps(0.0, 0.0, -DEFAULT_STOPPED_MPS),
            true,
        ),
        ("unknown vertical", at_mps(0.0, 0.0, nan), true),
        ("infinite climb", at_mps(0.0, 0.0, inf), true),
        ("infinite sink", at_mps(0.0, 0.0, -inf), true),
        ("slow across", at_mps(0.0, -1.4, 0.0), false),
        ("fast across", at_mps(1.6, 0.0, 0.0), true),
        ("fast across, diagonally", at_mps(1.2, 1.2, 0.0), true),
        (
            "at the most across",
            at_mps(DEFAULT_MAX_HORIZONTAL_MPS, 0.0, 0.0),
            true,
        ),
        ("unknown across", at_mps(nan, nan, 0.0), false),
        ("infinite across", at_mps(inf, 0.0, 0.0), true),
    ];
    for (case, tick, broken) in breaks {
        // At rest it is the hold's second tick; broken, two more after it.
        let expected = if broken { 3 } else { 1 };
        let down = down_at(&[RESTS, tick, RESTS, RESTS]);
        check!(down == Some(expected), "{case}");
    }

    // A tick of no time neither counts nor breaks the rest.
    for dt in [0.0, -0.5, nan, inf, -inf] {
        let ticks = [RESTS, no_time(dt), RESTS];
        check!(down_at(&ticks) == Some(2), "dt {dt}");
    }
}

/// A descent that stops reads as down without guidance's reading, and at once with it: whichever
/// comes first.
#[test]
fn a_land_that_descended_is_down_by_the_detector_too() {
    let sinks = at_mps(0.0, 0.0, -0.7);
    // Stopped, sliding at 3 m/s: guidance doesn't read it landed, and it isn't at rest.
    let slides = LandTick {
        landed: Some(false),
        ..at_mps(3.0, 0.0, 0.0)
    };
    check!(
        down_at(&[sinks, slides, slides, slides]) == Some(2),
        "slides"
    );
    let unread = LandTick {
        landed: None,
        ..RESTS
    };
    check!(down_at(&[sinks, unread, unread]) == Some(2), "not read");
    check!(down_at(&[sinks, RESTS, RESTS]) == Some(2), "read");
}

/// While a wing may carry the vehicle a stop isn't the ground, however long it lasts; the descent
/// counts meanwhile, so the vehicle is down the 1 s hold (two ticks) after the wing lets go. The
/// rest goes by guidance's ground reading alone (#1068).
#[test]
fn a_stop_the_wing_may_hold_is_not_the_ground() {
    let sinks = at_mps(0.0, 0.0, -0.7);
    let stopped = LandTick {
        landed: Some(false),
        ..RESTS
    };
    let on_wing = |tick| LandTick {
        wing_may_carry: true,
        ..tick
    };
    // (case, ticks, the one that is down)
    let mut held = vec![sinks];
    held.extend([on_wing(stopped); 60]);
    let mut lets_go = held.clone();
    lets_go.extend([stopped; 2]);
    let rows = [
        ("held level for 30 s", held, None),
        ("let go", lets_go, Some(62)),
        (
            "a moment on the wing starts the stop over",
            vec![sinks, stopped, on_wing(stopped), stopped, stopped],
            Some(4),
        ),
        (
            "sank on the wing",
            vec![on_wing(sinks), stopped, stopped],
            Some(2),
        ),
        (
            "never sank",
            vec![on_wing(stopped), stopped, stopped, stopped],
            None,
        ),
        ("read landed", vec![on_wing(RESTS), on_wing(RESTS)], Some(1)),
    ];
    for (case, ticks, expected) in rows {
        check!(down_at(&ticks) == expected, "{case}");
    }
}

/// Guidance's own check of the ground takes the detector's place: a stop after a descent isn't the
/// ground while it says so, and its word is enough at once, at any climb rate. It doesn't count on a
/// land's first tick, nor while a wing may carry the vehicle; the rest counts all the same (#1125).
#[test]
fn guidances_own_check_decides_in_the_detectors_place() {
    let sinks = at_mps(0.0, 0.0, -0.7);
    let checked = |touched_down, tick| LandTick {
        landed: Some(false),
        touched_down: Some(touched_down),
        ..tick
    };
    let (up, down) = (checked(false, RESTS), checked(true, RESTS));
    let unchecked = LandTick {
        touched_down: None,
        ..up
    };
    let rested = LandTick {
        landed: Some(true),
        ..up
    };
    // (case, ticks, the one that is down)
    let rows = [
        ("a stop", vec![sinks, up, up, up, up, up], None),
        ("its word", vec![sinks, up, down], Some(2)),
        ("misread climb", vec![sinks, checked(true, sinks)], Some(1)),
        (
            "unknown climb",
            vec![sinks, checked(true, at_mps(0.0, 0.0, f32::NAN))],
            Some(1),
        ),
        ("left from a land before", vec![down, up, up], None),
        ("on the first tick and after", vec![down, down], Some(1)),
        (
            "on a wing",
            vec![
                sinks,
                LandTick {
                    wing_may_carry: true,
                    ..down
                },
                down,
            ],
            Some(2),
        ),
        ("rested", vec![sinks, rested, rested], Some(2)),
        // The detector starts over from the check's last word, its descent forgotten.
        (
            "lost",
            vec![sinks, up, unchecked, unchecked, unchecked],
            None,
        ),
        (
            "lost, sinks on",
            vec![up, sinks, unchecked, unchecked],
            Some(3),
        ),
    ];
    for (case, ticks, expected) in rows {
        check!(down_at(&ticks) == expected, "{case}");
    }
}

/// After a reset the check's word may be left from the land before, as on any first tick.
#[test]
fn a_reset_drops_the_checks_last_word() {
    let down = GuidanceReading {
        touched_down: Some(true),
        ..Default::default()
    };
    let mut land = LandTouchdown::default();
    let still = VehicleState::default();
    check!(!land.update(0.5, down, &still));
    check!(land.update(0.5, down, &still));
    land.reset();
    check!(!land.update(0.5, down, &still));
    check!(land.update(0.5, down, &still));
}

/// [`LandTouchdown::reset`] forgets both the descent and the rest.
#[test]
fn a_reset_starts_a_land_over() {
    let still = VehicleState::default();
    let sinking = VehicleState {
        velocity_mps: Vec3::new(0.0, 0.0, -0.7),
        ..Default::default()
    };
    let mut land = LandTouchdown::default();
    check!(!land.update(0.5, reads(Some(true)), &still));
    land.reset();
    check!(
        !land.update(0.5, reads(Some(true)), &still),
        "the rest starts over"
    );
    check!(land.update(0.5, reads(Some(true)), &still));

    land.reset();
    check!(!land.update(0.5, reads(None), &sinking));
    land.reset();
    check!(
        !land.update(2.0, reads(None), &still),
        "the descent is forgotten"
    );
}

/// Both readings follow the config: a 2 s hold and a 0.15 m/s band.
#[test]
fn a_land_is_down_per_the_configured_band_and_hold() {
    let config = TouchdownConfig {
        stopped_mps: 0.15,
        hold_s: 2.0,
    };
    let jitter = VehicleState {
        velocity_mps: Vec3::new(0.0, 0.0, 0.12),
        ..Default::default()
    };
    let mut land = LandTouchdown::new(config).expect("valid");
    let armed = [(); 4].map(|()| land.update(0.5, reads(Some(true)), &jitter));
    check!(armed == [false, false, false, true]);
    let invalid = TouchdownConfig {
        hold_s: 0.0,
        ..config
    };
    check!(LandTouchdown::new(invalid).is_err());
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
