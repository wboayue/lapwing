use approx::assert_relative_eq;
use assert2::{assert, check};

use super::*;
use crate::estimation::synthetic::{
    GnssFault, GnssFaultKind, GnssFaults, GnssModelConfig, SensorModel, SensorModelConfig,
};
use crate::estimation::test_support::gnss_fix;
use crate::estimation::test_support::{
    DT, TICK, heading_error_deg, held, hold, moved_into, noise_free_without_gnss, ticks,
    tilt_error_deg, with_horizontal_of,
};
use crate::estimation::wind::specific_force_ned;
use crate::estimation::{GnssFix, MagSample};
use crate::testing::conformance::{
    BANKED_CLIMB_EAST, CLIMBING, COMBINED_RATES, HEADING_EAST, LEVEL, MOVING_NORTHEAST,
    PITCH_UP_15, ROLL_RIGHT_30, SCENARIOS, YAW_RIGHT_RATE,
};
use crate::testing::ideal_sensors;
use crate::wrap_angle;

/// Long enough at rest for the default window (2 s), with a second to spare.
const ALIGN_S: f32 = 3.0;

/// Everything but horizontal: what IMU, barometer, and magnetometer give.
const NO_HORIZONTAL: EstimatorHealth = EstimatorHealth {
    tilt: true,
    heading: true,
    vertical: true,
    horizontal: false,
};

fn level_imu_only() -> SensorFrame {
    SensorFrame {
        imu: ideal_sensors(&VehicleState::default()).imu,
        ..Default::default()
    }
}

/// Carries on from where `filter` is for `seconds` of `frame`.
fn hold_on(filter: &mut FusionNav, frame: &SensorFrame, seconds: f32) -> VehicleState {
    let mut state = VehicleState::default();
    for _ in 0..ticks(seconds) {
        state = filter.estimate(TICK, frame);
    }
    state
}

#[test]
fn holds_every_scenario_at_rest_once_aligned() {
    for scenario in [
        LEVEL,
        ROLL_RIGHT_30,
        PITCH_UP_15,
        HEADING_EAST,
        BANKED_CLIMB_EAST,
    ] {
        let truth = scenario.expected_state();
        for seconds in [ALIGN_S, 30.0] {
            let mut filter = FusionNav::default();
            let mut sensors = SensorModel::new(noise_free_without_gnss());
            let state = held(&mut filter, &mut sensors, &truth, seconds);
            let result = scenario.check(&with_horizontal_of(&scenario, state));
            check!(result.is_ok(), "{} {seconds} s: {result:?}", scenario.name);
            check!(
                filter.health() == NO_HORIZONTAL,
                "{} {seconds} s",
                scenario.name
            );
        }
    }
}

#[test]
fn follows_the_motion_into_every_moving_scenario() {
    for scenario in [CLIMBING, YAW_RIGHT_RATE, COMBINED_RATES] {
        let result = scenario.check(&moved_into(FusionNav::default(), &scenario));
        check!(result.is_ok(), "{}: {result:?}", scenario.name);
    }
}

/// A push the accelerometer alone can't tell from tilt: the filter reads most of it as the
/// change in velocity it is, where the complementary filter reads 3–6° of tilt.
#[test]
fn a_sustained_horizontal_acceleration_reads_as_little_tilt() {
    let state = moved_into(FusionNav::default(), &MOVING_NORTHEAST);
    let error_deg = tilt_error_deg(&state, &MOVING_NORTHEAST.expected_state());
    // All of it would be atan(1.58 / 9.81) = 9.2°; measured 0.57°, under twice that.
    check!(error_deg < 1.0, "{error_deg}°");
}

#[test]
fn the_scenario_tests_cover_every_scenario() {
    check!(SCENARIOS.len() == 9, "add the new scenario to a test above");
}

#[test]
fn is_level_and_not_ready_while_aligning() {
    let truth = ROLL_RIGHT_30.expected_state();
    let frame = ideal_sensors(&VehicleState {
        angular_velocity_radps: Vec3::new(0.0, 0.0, 0.1),
        ..truth.clone()
    });
    let mut filter = FusionNav::default();
    let state = hold(&mut filter, &frame, 1.0);

    check!(!filter.is_aligned());
    check!(filter.health() == EstimatorHealth::default());
    check!(state.attitude == UnitQuaternion::identity());
    check!(state.angular_velocity_radps == Vec3::new(0.0, 0.0, 0.1)); // the raw gyro
    check!(state.position_m.z == truth.position_m.z); // the barometer's
    check!(state.position_m.x.is_nan() && state.position_m.y.is_nan());
    check!(state.velocity_mps.iter().all(|v| v.is_nan()));
}

#[test]
fn becomes_ready_once_the_window_is_long_enough() {
    let mut filter = FusionNav::default();
    let frame = ideal_sensors(&VehicleState::default());
    let window_s = Config::default().init.min_duration.as_secs();
    hold(&mut filter, &frame, window_s - 0.1);
    check!(!filter.is_aligned());
    hold_on(&mut filter, &frame, 0.2);
    check!(filter.is_aligned());
    check!(!filter.health().tilt); // not yet held for tilt_hold_s
    hold_on(&mut filter, &frame, DEFAULT_TILT_HOLD_S);
    check!(filter.health() == NO_HORIZONTAL);
}

#[test]
fn starts_from_a_window_that_moved_and_converges() {
    // Turning at 20°/s about down through the whole window.
    let turning = |t_s: f32| VehicleState {
        attitude: UnitQuaternion::from_euler_angles(0.0, 0.0, 0.35 * t_s),
        angular_velocity_radps: Vec3::new(0.0, 0.0, 0.35),
        heading_rad: wrap_angle(0.35 * t_s),
        ..Default::default()
    };
    let mut filter = FusionNav::default();
    let mut sensors = SensorModel::new(noise_free_without_gnss());
    filter.estimate(
        Duration::ZERO,
        &sensors.sample(Duration::ZERO, &turning(0.0)),
    );
    let mut t_s = 0.0;
    while !filter.is_aligned() && t_s < 10.0 {
        t_s += TICK.as_secs_f32();
        filter.estimate(TICK, &sensors.sample(TICK, &turning(t_s)));
    }
    assert!(filter.is_aligned(), "never started");

    // Then still, pointing wherever it stopped.
    let still = VehicleState {
        angular_velocity_radps: Vec3::zeros(),
        ..turning(t_s)
    };
    let state = held(&mut filter, &mut sensors, &still, 30.0);
    check!(filter.health() == NO_HORIZONTAL);
    check!(tilt_error_deg(&state, &still) < 1.0);
    check!(heading_error_deg(&state, &still) < 2.0);
}

/// A takeoff, true state at `t_s`: up at 7 m/s² for 1.3 s, 9.1 m/s to 4 s, then slowing to a
/// stop at 44 m by 7 s; what RealFlight's QuadCopterX flies at the start of a figure-eight.
fn takeoff(t_s: f32) -> VehicleState {
    let (altitude_m, climb_mps, up_mps2) = if t_s < 1.3 {
        (0.5 * 7.0 * t_s * t_s, 7.0 * t_s, 7.0)
    } else if t_s < 4.0 {
        (5.9 + 9.1 * (t_s - 1.3), 9.1, 0.0)
    } else if t_s < 7.0 {
        let u_s = t_s - 4.0;
        (
            30.5 + 9.1 * u_s - 0.5 * 3.03 * u_s * u_s,
            9.1 - 3.03 * u_s,
            -3.03,
        )
    } else {
        (44.1, 0.0, 0.0)
    };
    VehicleState {
        position_m: Vec3::new(0.0, 0.0, altitude_m),
        velocity_mps: Vec3::new(0.0, 0.0, climb_mps),
        acceleration_mps2: Vec3::new(0.0, 0.0, up_mps2),
        ..Default::default()
    }
}

/// Flies `filter` through [`takeoff`] for `seconds`, calling `each` with the time, the
/// filter, the estimate, and the truth every tick.
fn fly_takeoff(
    filter: &mut FusionNav,
    seconds: f32,
    mut each: impl FnMut(f32, &FusionNav, &VehicleState, &VehicleState),
) {
    let mut sensors = SensorModel::new(noise_free_without_gnss());
    filter.estimate(
        Duration::ZERO,
        &sensors.sample(Duration::ZERO, &takeoff(0.0)),
    );
    for i in 1..ticks(seconds) {
        let t_s = i as f32 * TICK.as_secs_f32();
        let truth = takeoff(t_s);
        let state = filter.estimate(TICK, &sensors.sample(TICK, &truth));
        each(t_s, filter, &state, &truth);
    }
}

#[test]
fn waits_out_a_steady_climb_before_starting() {
    // The IMU reads a steady 9.1 m/s climb as rest. Started from it, the filter took the climb
    // as zero, rejected the barometer for 20 s, and called the height healthy 16.8 m off (#92).
    let mut filter = FusionNav::default();
    let mut worst_healthy_m: f32 = 0.0;
    let mut aligned_in_climb = false;
    fly_takeoff(&mut filter, 30.0, |t_s, filter, state, truth| {
        aligned_in_climb |= filter.is_aligned() && t_s < 4.0;
        if filter.health().vertical {
            let error_m = (state.position_m.z - truth.position_m.z).abs();
            worst_healthy_m = worst_healthy_m.max(error_m);
        }
    });
    check!(!aligned_in_climb);
    check!(filter.is_aligned());
    check!(filter.health().vertical);
    // Measured 0.00 m.
    check!(worst_healthy_m < 0.5, "healthy {worst_healthy_m} m off");
}

#[test]
fn distrusts_the_height_once_the_barometer_is_rejected() {
    // Started in the climb, which no spread limit stops here.
    let mut filter = FusionNav::new(FusionNavConfig {
        window_baro_spread_m: 1e3,
        ..Default::default()
    });
    let mut first_rejected_s = None;
    let mut healthy_until_s: f32 = 0.0;
    fly_takeoff(&mut filter, 10.0, |t_s, filter, _, _| {
        if filter
            .filter()
            .diagnostics()
            .baro_altitude
            .consecutive_rejections
            > 0
        {
            first_rejected_s.get_or_insert(t_s);
        }
        if filter.health().vertical {
            healthy_until_s = t_s;
        }
    });
    let first_rejected_s = first_rejected_s.unwrap_or(f32::INFINITY);
    // Measured: rejected from 4.2 s on; healthy to 4.7 s, where the 5 s timeout alone kept it
    // healthy to 9.2 s.
    check!(first_rejected_s < 5.0);
    let limit_s = first_rejected_s + DEFAULT_BARO_REJECTION_TIMEOUT_S + 0.1;
    check!(healthy_until_s < limit_s, "healthy to {healthy_until_s} s");
}

#[test]
fn measures_the_gyro_bias_at_rest() {
    let mut filter = FusionNav::default();
    let mut sensors = SensorModel::new(SensorModelConfig {
        gyro_bias_radps: Vec3::new(0.01, -0.02, 0.015),
        ..noise_free_without_gnss()
    });
    let state = held(&mut filter, &mut sensors, &VehicleState::default(), ALIGN_S);
    assert!(filter.is_aligned());
    let rate_error_radps = state.angular_velocity_radps.norm();
    check!(rate_error_radps < 1e-3, "{rate_error_radps} rad/s");
}

#[test]
fn adds_the_declination_to_the_magnetic_heading() {
    let declination_rad = 0.2;
    let mut filter = FusionNav::new(FusionNavConfig {
        declination_rad,
        ..Default::default()
    });
    // The nose on magnetic north.
    let state = hold(
        &mut filter,
        &ideal_sensors(&VehicleState::default()),
        ALIGN_S,
    );
    check!((state.heading_rad - declination_rad).abs() < 1e-3);
}

#[test]
fn an_unusable_reading_counts_as_a_missing_one() {
    let good = ideal_sensors(&VehicleState::default());
    let nan = Vec3::repeat(f32::NAN);
    let bad = [
        SensorFrame {
            imu: Some(ImuSample {
                gyro_radps: nan,
                ..good.imu.unwrap_or_default()
            }),
            ..good
        },
        SensorFrame {
            baro: Some(BaroSample {
                altitude_m: f32::INFINITY,
            }),
            ..good
        },
        SensorFrame {
            mag: Some(MagSample { field_ut: nan }),
            ..good
        },
    ];
    let missing = [
        SensorFrame { imu: None, ..good },
        SensorFrame { baro: None, ..good },
        SensorFrame { mag: None, ..good },
    ];
    // (good seconds before, bad or missing seconds): from the start through alignment, and
    // once running for longer than the IMU timeout.
    for (before_s, during_s) in [(0.0, ALIGN_S), (ALIGN_S, 3.0 * DEFAULT_IMU_TIMEOUT_S)] {
        for (bad, missing) in bad.iter().zip(&missing) {
            let row = format!("{before_s} s, then {bad:?}");
            let (mut on_bad, mut on_missing) = (FusionNav::default(), FusionNav::default());
            hold(&mut on_bad, &good, before_s);
            hold(&mut on_missing, &good, before_s);
            let on_bad_state = hold_on(&mut on_bad, bad, during_s);
            let on_missing_state = hold_on(&mut on_missing, missing, during_s);
            check!(on_bad.is_aligned() == on_missing.is_aligned(), "{row}");
            check!(on_bad.health() == on_missing.health(), "{row}");
            check!(on_bad_state.attitude == on_missing_state.attitude, "{row}");
            check!(
                on_bad_state.position_m.z == on_missing_state.position_m.z,
                "{row}"
            );
            let rates_nan = |s: &VehicleState| s.angular_velocity_radps.map(f32::is_nan);
            check!(
                rates_nan(&on_bad_state) == rates_nan(&on_missing_state),
                "{row}"
            );
            let state = on_bad.estimate(TICK, &good);
            check!(state.attitude.coords.iter().all(|c| c.is_finite()), "{row}");
        }
    }
}

#[test]
fn keeps_the_turn_of_a_dropped_imu_reading() {
    // Aligned level on the IMU alone, then yawing at 1 rad/s for 1 s.
    let mut filter = FusionNav::default();
    hold(&mut filter, &level_imu_only(), ALIGN_S);
    let rate_radps = 1.0;
    let mut state = VehicleState::default();
    for i in 1..=ticks(1.0) {
        let frame = SensorFrame {
            imu: ideal_sensors(&VehicleState {
                angular_velocity_radps: Vec3::new(0.0, 0.0, rate_radps),
                ..Default::default()
            })
            .imu
            .filter(|_| i % 2 == 0), // every other reading dropped
            ..Default::default()
        };
        state = filter.estimate(TICK, &frame);
    }
    let error_deg = (state.heading_rad - rate_radps).abs().to_degrees();
    check!(error_deg < 0.5, "{error_deg}°");
}

#[test]
fn starts_over_on_an_imu_back_from_a_timeout() {
    // Rolled 30° and turned 90° east.
    let rolled = VehicleState {
        attitude: UnitQuaternion::from_euler_angles(30_f32.to_radians(), 0.0, 90_f32.to_radians()),
        heading_rad: 90_f32.to_radians(),
        ..ROLL_RIGHT_30.expected_state()
    };
    for gap_s in [2.0 * DEFAULT_IMU_TIMEOUT_S, 5.0 * DEFAULT_IMU_TIMEOUT_S] {
        let mut filter = FusionNav::default();
        hold(
            &mut filter,
            &ideal_sensors(&VehicleState::default()),
            ALIGN_S,
        );
        // Turned while the IMU was silent; the barometer and magnetometer read on.
        let unseen = SensorFrame {
            imu: None,
            ..ideal_sensors(&rolled)
        };
        hold_on(&mut filter, &unseen, gap_s);
        check!(filter.health() == EstimatorHealth::default(), "{gap_s} s");

        let state = hold_on(&mut filter, &ideal_sensors(&rolled), 0.1);
        let tilt_deg = tilt_error_deg(&state, &rolled);
        check!(tilt_deg < 1.0, "{gap_s} s: {tilt_deg}° off");
        let heading_deg = heading_error_deg(&state, &rolled);
        check!(heading_deg < 1.0, "{gap_s} s: heading {heading_deg}° off");
        let state = hold_on(&mut filter, &ideal_sensors(&rolled), 30.0);
        check!(filter.health() == NO_HORIZONTAL, "{gap_s} s");
        check!(tilt_error_deg(&state, &rolled) < 1.0, "{gap_s} s");
        check!(heading_error_deg(&state, &rolled) < 1.0, "{gap_s} s");
    }
}

#[test]
fn distrusts_a_tilt_restarted_under_a_push() {
    let still = VehicleState::default();
    // 3 m/s² north, which the accelerometer alone reads as 17° of tilt.
    let pushed = VehicleState {
        acceleration_mps2: Vec3::new(3.0, 0.0, 0.0),
        ..Default::default()
    };
    // (push after the restart in s, most the tilt may be off while trusted in °). Measured
    // 2.1°, 5.7° and 9.6°, first trusted at 20.5 s, 20.5 s and 21.1 s; with fusion-nav's own
    // coarse σ a 17° error was trusted from the first tick, and with a 0.1 m/s velocity σ a 5 s
    // push 15.4° off from 8.5 s (#92). The bands leave 25% over the measured, and 5 s under the
    // first trusted tick.
    for (push_s, band_deg) in [(0.5, 2.6), (2.0, 7.2), (5.0, 12.0)] {
        let mut filter = FusionNav::default();
        hold(&mut filter, &ideal_sensors(&still), ALIGN_S);
        let silent = SensorFrame {
            imu: None,
            ..ideal_sensors(&pushed)
        };
        hold_on(&mut filter, &silent, 2.0 * DEFAULT_IMU_TIMEOUT_S);
        let mut worst_trusted_deg: f32 = 0.0;
        let mut first_trusted_s = None;
        for i in 0..ticks(40.0) {
            let truth = if i < ticks(push_s) { &pushed } else { &still };
            let state = filter.estimate(TICK, &ideal_sensors(truth));
            if filter.health().tilt {
                worst_trusted_deg = worst_trusted_deg.max(tilt_error_deg(&state, truth));
                first_trusted_s.get_or_insert(i as f32 * TICK.as_secs_f32());
            }
        }
        check!(
            worst_trusted_deg < band_deg,
            "{push_s} s push: trusted {worst_trusted_deg}° off"
        );
        // Once, after the σ has settled: not on an early dip under the bar.
        let first_trusted_s = first_trusted_s.unwrap_or(f32::INFINITY);
        check!(
            first_trusted_s > 15.0,
            "{push_s} s push: {first_trusted_s} s"
        );
        check!(filter.health().tilt, "{push_s} s push");
    }
}

#[test]
fn trusts_the_tilt_once_its_validity_holds() {
    // Back from a timeout at rest: the tilt σ crosses the 5° bar about 20 s on, where
    // fusion-nav's validity switches 5 times in 0.4 s (#92).
    let still = ideal_sensors(&VehicleState::default());
    let mut filter = FusionNav::default();
    hold(&mut filter, &still, ALIGN_S);
    let silent = SensorFrame { imu: None, ..still };
    hold_on(&mut filter, &silent, 2.0 * DEFAULT_IMU_TIMEOUT_S);
    let mut switches = 0;
    let mut trusted = filter.health().tilt;
    for _ in 0..ticks(40.0) {
        filter.estimate(TICK, &still);
        if filter.health().tilt != trusted {
            switches += 1;
            trusted = !trusted;
        }
    }
    check!(switches == 1);
    check!(trusted);
}

#[test]
fn knows_no_heading_after_a_restart_without_a_magnetometer() {
    let mut filter = FusionNav::default();
    hold(&mut filter, &level_imu_only(), ALIGN_S);
    hold_on(
        &mut filter,
        &SensorFrame::default(),
        2.0 * DEFAULT_IMU_TIMEOUT_S,
    );
    hold_on(&mut filter, &level_imu_only(), 30.0);
    check!(filter.health().tilt);
    check!(!filter.health().heading);
}

#[test]
fn keeps_the_height_through_a_restart() {
    let mut filter = FusionNav::default();
    hold(
        &mut filter,
        &ideal_sensors(&VehicleState::default()),
        ALIGN_S,
    );
    // 50 m up when the IMU comes back from a timeout.
    let up = VehicleState {
        position_m: Vec3::new(0.0, 0.0, 50.0),
        ..Default::default()
    };
    let silent = SensorFrame {
        imu: None,
        ..ideal_sensors(&up)
    };
    hold_on(&mut filter, &silent, 2.0 * DEFAULT_IMU_TIMEOUT_S);
    let state = filter.estimate(TICK, &ideal_sensors(&up));
    check!(
        (state.position_m.z - 50.0).abs() < 0.1,
        "{} m",
        state.position_m.z
    );
    let state = hold_on(&mut filter, &ideal_sensors(&up), 10.0);
    check!(
        (state.position_m.z - 50.0).abs() < 0.1,
        "{} m",
        state.position_m.z
    );
    check!(filter.health().vertical);
}

#[test]
fn trusts_nothing_once_the_imu_stops() {
    let mut filter = FusionNav::default();
    hold(&mut filter, &level_imu_only(), ALIGN_S);
    assert!(filter.health().tilt);
    hold_on(
        &mut filter,
        &SensorFrame::default(),
        DEFAULT_IMU_TIMEOUT_S - 0.02,
    );
    check!(filter.health().tilt);
    let state = hold_on(&mut filter, &SensorFrame::default(), 0.04);
    check!(filter.health() == EstimatorHealth::default());
    check!(state.angular_velocity_radps.iter().all(|r| r.is_nan()));
    check!(state.acceleration_mps2.iter().all(|a| a.is_nan()));
}

#[test]
fn trusts_the_height_while_the_barometer_reports() {
    let mut filter = FusionNav::default();
    let frame = ideal_sensors(&VehicleState::default());
    hold(&mut filter, &frame, ALIGN_S);
    assert!(filter.health().vertical);
    let no_baro = SensorFrame {
        baro: None,
        ..frame
    };
    hold_on(&mut filter, &no_baro, DEFAULT_AIDING_TIMEOUT_S - 0.1);
    check!(filter.health().vertical);
    hold_on(&mut filter, &no_baro, 0.2);
    check!(!filter.health().vertical);
    hold_on(&mut filter, &frame, 0.1);
    check!(filter.health().vertical);
}

#[test]
fn without_a_magnetometer_or_barometer_has_tilt_alone() {
    let mut filter = FusionNav::default();
    let state = hold(&mut filter, &level_imu_only(), ALIGN_S);
    let tilt_only = EstimatorHealth {
        tilt: true,
        ..Default::default()
    };
    check!(filter.health() == tilt_only);
    check!(state.position_m.z.is_nan()); // no barometer to measure altitude from
}

/// The true state of a copter flying a figure-eight, `t_s` after it starts at rest over the
/// crossing, where it waits [`ALIGN_S`] for the filter to align: a Gerono lemniscate 60 m by
/// 30 m, climbing and descending between 15 m and 40 m, once round every 30 s after a 5 s
/// run-up from rest, nose along the track (yaw rate up to 37°/s, tilt up to 16°). Rates and
/// accelerations are differenced from the path; the arithmetic is in `f64` so they are exact
/// to `f32`.
fn figure_eight(t_s: f32) -> VehicleState {
    use core::f64::consts::{FRAC_PI_2, TAU};
    use nalgebra::{Matrix3, Rotation3, UnitQuaternion as Quat64, Vector3};

    const HALF_LENGTH_M: f64 = 30.0;
    const HALF_WIDTH_M: f64 = 30.0;
    const LAP_S: f64 = 30.0;
    const RUN_UP_S: f64 = 5.0;
    const STEP_S: f64 = 1e-3;
    // Where along the path, as the lemniscate's angle: π/2 at the crossing.
    let along = |t_s: f64| {
        let t_s = (t_s - f64::from(ALIGN_S)).max(0.0);
        let run_up = (t_s / RUN_UP_S).clamp(0.0, 1.0);
        // The integral of a smoothstep speed: from rest to full speed over the run-up.
        let full_speed_s = if t_s < RUN_UP_S {
            RUN_UP_S * (run_up.powi(3) - run_up.powi(4) / 2.0)
        } else {
            t_s - RUN_UP_S / 2.0
        };
        FRAC_PI_2 + TAU / LAP_S * full_speed_s
    };
    // North, east, up.
    let position_m = |t_s: f64| {
        let angle = along(t_s);
        Vector3::new(
            HALF_LENGTH_M * angle.cos(),
            HALF_WIDTH_M * angle.sin() * angle.cos(),
            27.5 + 12.5 * angle.sin(),
        )
    };
    let acceleration_mps2 = |t_s: f64| {
        (position_m(t_s + STEP_S) - 2.0 * position_m(t_s) + position_m(t_s - STEP_S))
            / (STEP_S * STEP_S)
    };
    // Body to NED: body down against the specific force, the nose along the track.
    let attitude = |t_s: f64| {
        let a = acceleration_mps2(t_s);
        let specific_force_ned = Vector3::new(a.x, a.y, -a.z - f64::from(GRAVITY));
        let down = -specific_force_ned.normalize();
        let angle = along(t_s);
        let track = f64::atan2(
            HALF_WIDTH_M * (2.0 * angle).cos(),
            -HALF_LENGTH_M * angle.sin(),
        );
        let nose = Vector3::new(track.cos(), track.sin(), 0.0);
        let right = down.cross(&nose).normalize();
        let forward = right.cross(&down);
        let axes = Matrix3::from_columns(&[forward, right, down]);
        Quat64::from_rotation_matrix(&Rotation3::from_matrix_unchecked(axes))
    };

    let t_s = f64::from(t_s);
    let body_to_ned = attitude(t_s);
    let turn = attitude(t_s - STEP_S).inverse() * attitude(t_s + STEP_S);
    let rates_radps = turn.scaled_axis() / (2.0 * STEP_S);
    let velocity_mps = (position_m(t_s + STEP_S) - position_m(t_s - STEP_S)) / (2.0 * STEP_S);
    let (roll_rad, pitch_rad, heading_rad) = body_to_ned.euler_angles();
    let to_f32 = |v: Vector3<f64>| v.cast::<f32>();
    VehicleState {
        position_m: to_f32(position_m(t_s)),
        velocity_mps: to_f32(velocity_mps),
        acceleration_mps2: to_f32(acceleration_mps2(t_s)),
        attitude: body_to_ned.cast::<f32>(),
        angular_velocity_radps: to_f32(rates_radps),
        roll_rad: roll_rad as f32,
        pitch_rad: pitch_rad as f32,
        heading_rad: heading_rad as f32,
        airspeed_mps: None,
    }
}

/// A gyro bias of `step_radps` about body z (nose right) from `at_s` on.
#[derive(Clone, Copy)]
struct BiasStep {
    at_s: f32,
    step_radps: f32,
}

const NO_BIAS_STEP: BiasStep = BiasStep {
    at_s: f32::INFINITY,
    step_radps: 0.0,
};

/// Each second of a figure-eight flown for `seconds` on the default synthesized sensors with
/// `bias` added, and a motor field that grows with thrust to `motor_field` of the Earth's at
/// 2 g, across the nose: the heading error in degrees (estimate less truth) averaged over the
/// second, and the heading health at its end.
fn fly_figure_eight(
    filter: &mut FusionNav,
    bias: BiasStep,
    motor_field: f32,
    seconds: f32,
) -> Vec<(f32, bool)> {
    let sensor_config = SensorModelConfig {
        gnss: None,
        ..Default::default()
    };
    let full_thrust_field_ut =
        Vec3::new(1.0, 1.0, 0.0).normalize() * motor_field * sensor_config.field_ned_ut.norm();
    let mut sensors = SensorModel::new(sensor_config);
    let mut seconds_out = Vec::new();
    let mut error_sum_deg = 0.0;
    let ticks_per_s = ticks(1.0);
    for tick in 0..=ticks(seconds) {
        let t_s = tick as f32 * DT;
        let truth = figure_eight(t_s);
        let dt = if tick == 0 { Duration::ZERO } else { TICK };
        let mut frame = sensors.sample(dt, &truth);
        if let Some(imu) = frame.imu.as_mut().filter(|_| t_s >= bias.at_s) {
            imu.gyro_radps.z += bias.step_radps;
        }
        if let Some(mag) = frame.mag.as_mut() {
            let thrust_g = specific_force_ned(&truth).norm() / GRAVITY;
            mag.field_ut += full_thrust_field_ut * (thrust_g / 2.0);
        }
        let state = filter.estimate(dt, &frame);
        error_sum_deg += wrap_angle(state.heading_rad - truth.heading_rad).to_degrees();
        if tick > 0 && tick % ticks_per_s == 0 {
            seconds_out.push((error_sum_deg / ticks_per_s as f32, filter.health().heading));
            error_sum_deg = 0.0;
        }
    }
    seconds_out
}

/// How many seconds after `from_s` the heading error last averaged at least `bar_deg`; 0 if
/// it never did.
fn last_second_over(seconds: &[(f32, bool)], from_s: usize, bar_deg: f32) -> usize {
    (from_s..seconds.len())
        .rev()
        .find(|&s| seconds[s].0.abs() >= bar_deg)
        .map_or(0, |s| s + 1 - from_s)
}

/// A gyro bias the filter didn't measure at alignment, as a temperature shift or a stalled
/// host leaves it: the heading drifts off until the magnetometer's pull balances the drift,
/// then comes back as the filter learns the bias.
#[test]
fn holds_the_heading_near_through_a_gyro_bias_step_and_recovers() {
    const STEP_AT_S: usize = 20;
    let bias = BiasStep {
        at_s: STEP_AT_S as f32,
        step_radps: 0.5_f32.to_radians(),
    };
    let mut filter = FusionNav::default();
    let seconds = fly_figure_eight(&mut filter, bias, 0.0, STEP_AT_S as f32 + 160.0);
    let after_step = &seconds[STEP_AT_S..];

    // Measured 8.2° (14.7° at PX4's 0.3 rad).
    let worst_deg = after_step.iter().map(|(e, _)| e.abs()).fold(0.0, f32::max);
    check!(worst_deg < 10.0, "worst {worst_deg}°");
    // Measured back within 5° for good 132 s after the step (279 s at 0.3 rad).
    let recovered_s = last_second_over(&seconds, STEP_AT_S, 5.0);
    check!(recovered_s < 150, "within 5° after {recovered_s} s");
    // Never past the innovation limit, so never distrusted.
    check!(after_step.iter().all(|&(_, healthy)| healthy));
}

/// A bias that drives the heading past the innovation limit: the heading is distrusted once
/// the error has stood past the limit for two of the low-pass's time constants (it is trusted
/// while the low-pass catches up: up to 17° off on this 1.5°/s bias).
#[test]
fn distrusts_a_heading_the_magnetometer_disagrees_with() {
    const STEP_AT_S: usize = 20;
    let bias = BiasStep {
        at_s: STEP_AT_S as f32,
        step_radps: 1.5_f32.to_radians(),
    };
    let mut filter = FusionNav::default();
    let seconds = fly_figure_eight(&mut filter, bias, 0.0, 90.0);
    let limit_deg = DEFAULT_HEADING_INNOVATION_LIMIT_RAD.to_degrees();
    let settle_s = (2.0 * DEFAULT_HEADING_INNOVATION_TIME_CONSTANT_S) as usize;

    let mut distrusted_s = 0;
    for second in settle_s..seconds.len() {
        let window = &seconds[second - settle_s..=second];
        let stood_past = window.iter().all(|(e, _)| e.abs() > limit_deg);
        let (error_deg, healthy) = seconds[second];
        check!(
            !(stood_past && healthy),
            "trusted {error_deg}° off at {second} s"
        );
        distrusted_s += usize::from(!healthy);
    }
    // Measured distrusted from 37 s on, 17–23° off.
    check!(distrusted_s > 40);
}

#[test]
fn trusts_the_heading_through_a_figure_eight() {
    // (motor field at 2 g, as a fraction of the Earth's; worst heading error once aligned:
    // measured 3.3° and 5.4°)
    for (motor_field, worst_bar_deg) in [(0.0, 5.0), (0.1, 8.0)] {
        let mut filter = FusionNav::default();
        let seconds = fly_figure_eight(&mut filter, NO_BIAS_STEP, motor_field, 120.0);
        let aligned = &seconds[ALIGN_S as usize..];
        check!(aligned.iter().all(|&(_, healthy)| healthy), "{motor_field}");
        let worst_deg = aligned.iter().map(|(e, _)| e.abs()).fold(0.0, f32::max);
        check!(worst_deg < worst_bar_deg, "{motor_field}: {worst_deg}° off");
    }
}

/// The magnetometer's heading `innovation_deg` off the filter's for `seconds`, one reading
/// every 10 ms, then whether the heading is trusted and the filtered innovation in degrees.
fn innovation_after(
    tracker: &mut HeadingInnovation,
    innovation_deg: f32,
    seconds: f32,
) -> (bool, f32) {
    let config = FusionNavConfig::default();
    for _ in 0..(seconds * 100.0).round() as usize {
        tracker.age_s += 0.01;
        tracker.update(innovation_deg.to_radians(), &config);
    }
    (tracker.consistent, tracker.filtered_rad.to_degrees())
}

#[test]
fn distrusts_the_heading_past_the_limit_and_trusts_it_under_half() {
    // (innovation held, seconds, trusted after, filtered innovation after: within 0.5°)
    let rows = [
        (8.0, 30.0, true, 8.0),      // under the limit
        (12.0, 30.0, false, 12.0),   // past it
        (7.0, 30.0, false, 7.0),     // back under it but not under half: still distrusted
        (4.0, 30.0, true, 4.0),      // under half: trusted again
        (-12.0, 30.0, false, -12.0), // past it the other way
        (0.0, 30.0, true, 0.0),
        (f32::NAN, 1.0, true, 0.0), // not a number: ignored
        (f32::INFINITY, 1.0, true, 0.0),
        (f32::NEG_INFINITY, 1.0, true, 0.0),
        (179.0, 30.0, false, 179.0),
        (-179.0, 30.0, false, -179.0), // across 180°, the short way round: stays off
    ];
    let mut tracker = HeadingInnovation::default();
    for (innovation_deg, seconds, trusted, filtered_deg) in rows {
        let (consistent, after_deg) = innovation_after(&mut tracker, innovation_deg, seconds);
        check!(consistent == trusted, "{innovation_deg}° for {seconds} s");
        let off_deg = wrap_angle((after_deg - filtered_deg).to_radians()).to_degrees();
        check!(off_deg.abs() < 0.5, "{innovation_deg}°: {after_deg}°");
    }
}

/// Exactly on a bar is not past it: the verdict holds.
#[test]
fn keeps_its_verdict_exactly_on_either_bar() {
    // A limit the low-pass's wrap to ±π leaves exact, as it does half of it.
    let limit_rad = 0.25;
    let config = FusionNavConfig {
        heading_innovation_limit_rad: limit_rad,
        ..Default::default()
    };
    // (filtered innovation, trusted before and after)
    for (innovation_rad, trusted) in [
        (limit_rad, true),
        (-limit_rad, true),
        (limit_rad * HEADING_RECOVERY_FRACTION, false),
        (-limit_rad * HEADING_RECOVERY_FRACTION, false),
    ] {
        let mut tracker = HeadingInnovation {
            filtered_rad: innovation_rad,
            age_s: 0.01,
            consistent: trusted,
        };
        tracker.update(innovation_rad, &config);
        check!(tracker.filtered_rad == innovation_rad);
        check!(tracker.consistent == trusted, "{innovation_rad} rad");
    }
}

#[test]
fn moves_halfway_on_the_first_reading_after_a_gap() {
    let config = FusionNavConfig::default();
    for gap_s in [5.0, 60.0, f32::INFINITY] {
        let mut tracker = HeadingInnovation {
            age_s: gap_s,
            ..Default::default()
        };
        tracker.update(8_f32.to_radians(), &config);
        let after_deg = tracker.filtered_rad.to_degrees();
        check!((after_deg - 4.0).abs() < 0.01, "{gap_s} s: {after_deg}°");
    }
}

#[test]
fn averages_the_innovation_over_its_time_constant() {
    let mut tracker = HeadingInnovation::default();
    // A first-order low-pass reaches 1 − 1/e of a step in one time constant.
    let (_, after_deg) = innovation_after(
        &mut tracker,
        10.0,
        DEFAULT_HEADING_INNOVATION_TIME_CONSTANT_S,
    );
    check!((after_deg - 6.32).abs() < 0.1, "{after_deg}°");
}

#[test]
fn trusts_the_heading_again_after_a_restart() {
    let mut filter = FusionNav::default();
    let level = ideal_sensors(&VehicleState::default());
    hold(&mut filter, &level, ALIGN_S);
    // The magnetometer turns 40° away from a heading the gyro says hasn't moved.
    let turned = VehicleState {
        attitude: UnitQuaternion::from_euler_angles(0.0, 0.0, 40_f32.to_radians()),
        heading_rad: 40_f32.to_radians(),
        ..Default::default()
    };
    let disagreeing = SensorFrame {
        mag: ideal_sensors(&turned).mag,
        ..level
    };
    hold_on(&mut filter, &disagreeing, 3.0);
    check!(!filter.health().heading);
    check!(filter.heading_innovation_rad().abs() > DEFAULT_HEADING_INNOVATION_LIMIT_RAD);

    // A restart takes its heading from the magnetometer: nothing left to disagree with.
    let silent = SensorFrame {
        imu: None,
        ..disagreeing
    };
    hold_on(&mut filter, &silent, 2.0 * DEFAULT_IMU_TIMEOUT_S);
    hold_on(&mut filter, &disagreeing, 0.1);
    check!(filter.heading_innovation_rad().abs() < 1_f32.to_radians());
    hold_on(&mut filter, &disagreeing, 30.0);
    check!(filter.health() == NO_HORIZONTAL);
}

/// A magnetometer the gate keeps rejecting is adopted after fusion-nav's recovery timeout: the
/// heading is then the magnetometer's, with nothing left to disagree with.
#[test]
fn trusts_the_heading_again_once_the_magnetometer_is_adopted() {
    let mut filter = FusionNav::default();
    let level = ideal_sensors(&VehicleState::default());
    hold(&mut filter, &level, ALIGN_S);
    let turned = VehicleState {
        attitude: UnitQuaternion::from_euler_angles(0.0, 0.0, 90_f32.to_radians()),
        heading_rad: 90_f32.to_radians(),
        ..Default::default()
    };
    let disagreeing = SensorFrame {
        mag: ideal_sensors(&turned).mag,
        ..level
    };
    let mut seconds = 0;
    while filter.filter().diagnostics().mag_heading.recovered == 0 {
        hold_on(&mut filter, &disagreeing, 1.0);
        seconds += 1;
        check!(seconds < 20, "never adopted");
        if seconds == 3 {
            check!(!filter.health().heading);
        }
    }
    let state = hold_on(&mut filter, &disagreeing, 0.5);
    check!(heading_error_deg(&state, &turned) < 1.0);
    check!(filter.heading_innovation_rad().abs() < 1_f32.to_radians());
    check!(filter.health().heading);
}

#[test]
fn starts_with_the_heading_noise_as_its_heading_uncertainty() {
    for heading_noise_rad in [DEFAULT_HEADING_NOISE_RAD, 0.3] {
        let filter = FusionNav::new(FusionNavConfig {
            heading_noise_rad,
            ..Default::default()
        });
        let sigma_rad = filter.filter().config().init.sigma_yaw.as_radians();
        check!(sigma_rad == heading_noise_rad);
        check!(filter.config().filter.init.sigma_yaw.as_radians() == heading_noise_rad);
    }
}

/// A tick of level, still sensors, with `gnss` on it.
fn still_with(gnss: Option<GnssSample>) -> SensorFrame {
    SensorFrame {
        gnss,
        ..ideal_sensors(&VehicleState::default())
    }
}

/// Aligned at rest, then `seconds` more with `gnss` every 50 ticks (5 Hz): the health and the
/// estimate at the end.
fn still_on(gnss: GnssSample, seconds: f32) -> (EstimatorHealth, VehicleState) {
    let mut filter = FusionNav::default();
    hold(&mut filter, &still_with(None), ALIGN_S);
    let mut state = VehicleState::default();
    for tick in 0..ticks(seconds) {
        let sample = (tick % 50 == 0).then_some(gnss);
        state = filter.estimate(TICK, &still_with(sample));
    }
    (filter.health(), state)
}

#[test]
fn fuses_a_fix_only_through_the_gate() {
    let good = gnss_fix();
    let config = FusionNavConfig::default();
    // (what, the sample, fused): each gate on and just past its limit, and every field
    // non-finite or out of range.
    let rows = [
        ("a good fix", good, true),
        (
            "no fix",
            GnssSample {
                fix: GnssFix::NoFix,
                ..good
            },
            false,
        ),
        (
            "a 2D fix",
            GnssSample {
                fix: GnssFix::Fix2d,
                ..good
            },
            false,
        ),
        (
            "horizontal accuracy on the limit",
            GnssSample {
                horizontal_accuracy_m: config.gnss_max_horizontal_accuracy_m,
                ..good
            },
            true,
        ),
        (
            "horizontal accuracy past it",
            GnssSample {
                horizontal_accuracy_m: config.gnss_max_horizontal_accuracy_m + 0.1,
                ..good
            },
            false,
        ),
        (
            "vertical accuracy on the limit",
            GnssSample {
                vertical_accuracy_m: config.gnss_max_vertical_accuracy_m,
                ..good
            },
            true,
        ),
        (
            "vertical accuracy past it",
            GnssSample {
                vertical_accuracy_m: config.gnss_max_vertical_accuracy_m + 0.1,
                ..good
            },
            false,
        ),
        (
            "speed accuracy on the limit",
            GnssSample {
                speed_accuracy_mps: config.gnss_max_speed_accuracy_mps,
                ..good
            },
            true,
        ),
        (
            "speed accuracy past it",
            GnssSample {
                speed_accuracy_mps: config.gnss_max_speed_accuracy_mps + 0.05,
                ..good
            },
            false,
        ),
        (
            "the fewest satellites",
            GnssSample {
                satellites: config.gnss_min_satellites,
                ..good
            },
            true,
        ),
        (
            "one satellite fewer",
            GnssSample {
                satellites: config.gnss_min_satellites - 1,
                ..good
            },
            false,
        ),
        (
            "an accuracy of zero, floored",
            GnssSample {
                horizontal_accuracy_m: 0.0,
                vertical_accuracy_m: 0.0,
                speed_accuracy_mps: 0.0,
                ..good
            },
            true,
        ),
        (
            "measured 250 ms ago",
            GnssSample {
                age: Duration::from_millis(250),
                ..good
            },
            true,
        ),
        (
            "measured past the filter's history, 350 ms ago",
            GnssSample {
                age: Duration::from_millis(350),
                ..good
            },
            false,
        ),
        (
            "an age past any clock",
            GnssSample {
                age: Duration::MAX,
                ..good
            },
            false,
        ),
        (
            "NaN latitude",
            GnssSample {
                latitude_deg: f64::NAN,
                ..good
            },
            false,
        ),
        (
            "+inf longitude",
            GnssSample {
                longitude_deg: f64::INFINITY,
                ..good
            },
            false,
        ),
        (
            "latitude past 90°",
            GnssSample {
                latitude_deg: 90.5,
                ..good
            },
            false,
        ),
        (
            "NaN height",
            GnssSample {
                height_m: f32::NAN,
                ..good
            },
            false,
        ),
        (
            "-inf height",
            GnssSample {
                height_m: f32::NEG_INFINITY,
                ..good
            },
            false,
        ),
        (
            "NaN velocity",
            GnssSample {
                velocity_ned_mps: Vec3::new(f32::NAN, 0.0, 0.0),
                ..good
            },
            false,
        ),
        (
            "+inf velocity",
            GnssSample {
                velocity_ned_mps: Vec3::new(0.0, 0.0, f32::INFINITY),
                ..good
            },
            false,
        ),
        (
            "NaN accuracy",
            GnssSample {
                horizontal_accuracy_m: f32::NAN,
                ..good
            },
            false,
        ),
        (
            "+inf accuracy",
            GnssSample {
                speed_accuracy_mps: f32::INFINITY,
                ..good
            },
            false,
        ),
        (
            "negative accuracy",
            GnssSample {
                vertical_accuracy_m: -1.0,
                ..good
            },
            false,
        ),
    ];
    for (what, sample, fused) in rows {
        let (health, state) = still_on(sample, 3.0);
        let diagnostics_accepted = {
            let mut filter = FusionNav::default();
            hold(&mut filter, &still_with(None), ALIGN_S);
            filter.estimate(TICK, &still_with(Some(sample)));
            filter.filter().diagnostics().gnss_position.accepted > 0
        };
        check!(diagnostics_accepted == fused, "{what}");
        check!(health.horizontal == fused, "{what}: {health:?}");
        check!(health.tilt && health.vertical, "{what}: {health:?}");
        // Where it holds the start, the origin under the estimate; NaN where it can't.
        let horizontal_m = state.position_m.xy();
        if fused {
            check!(horizontal_m.norm() < 0.1, "{what}: {horizontal_m:?}");
            check!(state.velocity_mps.xy().norm() < 0.05, "{what}");
        } else {
            check!(
                horizontal_m.iter().all(|m| m.is_nan()),
                "{what}: {horizontal_m:?}"
            );
        }
    }
}

/// The GNSS height's and velocity's innovation variances (down; north, east, down) for a second
/// fix `sample`, after a first good one, on an aligned filter that fuses every measurement as
/// white: what is left of them past the filter's own uncertainty is the fix's noise.
fn gnss_innovation_variances(sample: GnssSample) -> (f32, [f32; 3]) {
    let mut config = FusionNavConfig::default();
    config.filter.correlation = ::fusion_nav::prelude::Correlation::WHITE;
    let mut filter = FusionNav::new(config);
    hold(&mut filter, &still_with(None), ALIGN_S);
    filter.estimate(TICK, &still_with(Some(gnss_fix())));
    for _ in 0..49 {
        filter.estimate(TICK, &still_with(None));
    }
    filter.estimate(TICK, &still_with(Some(sample)));
    let diagnostics = filter.filter().diagnostics();
    let variances = |source: &::fusion_nav::prelude::SourceHealth| {
        source
            .innovation
            .map(|innovation| innovation.variances().to_vec())
            .expect("an innovation")
    };
    let height = variances(&diagnostics.gnss_height);
    let velocity = variances(&diagnostics.gnss_velocity);
    (height[0], [velocity[0], velocity[1], velocity[2]])
}

#[test]
fn floors_and_scales_the_vertical_noise_as_px4_does() {
    // Two fixes the same but for one reported accuracy: the innovation variances part by the
    // difference of their noises' squares. Vertical is floored at 1.5 times the horizontal
    // floor (2.55 m, 0.45 m/s), and the vertical velocity's σ is 1.5 times the speed accuracy.
    let floored = GnssSample {
        horizontal_accuracy_m: 0.0,
        vertical_accuracy_m: 0.0,
        speed_accuracy_mps: 0.0,
        ..gnss_fix()
    };
    let (height_floored, velocity_floored) = gnss_innovation_variances(floored);

    let (height, _) = gnss_innovation_variances(GnssSample {
        vertical_accuracy_m: 4.0,
        ..floored
    });
    assert_relative_eq!(
        height - height_floored,
        4.0 * 4.0 - 2.55 * 2.55,
        max_relative = 1e-3
    );

    let (_, velocity) = gnss_innovation_variances(GnssSample {
        speed_accuracy_mps: 0.4,
        ..floored
    });
    let horizontal = 0.4 * 0.4 - 0.3 * 0.3;
    let vertical = 0.6 * 0.6 - 0.45 * 0.45;
    for (axis, expected) in [horizontal, horizontal, vertical].into_iter().enumerate() {
        let difference = velocity[axis] - velocity_floored[axis];
        assert_relative_eq!(difference, expected, max_relative = 1e-3);
    }
}

/// Every tick of a figure-eight flown for `seconds` on `sensors`' readings: the time, the
/// filter, the estimate, and the truth.
fn fly_figure_eight_on(
    sensors: SensorModelConfig,
    seconds: f32,
    mut each: impl FnMut(f32, &FusionNav, &VehicleState, &VehicleState),
) {
    let mut filter = FusionNav::default();
    let mut sensors = SensorModel::new(sensors);
    for tick in 0..=ticks(seconds) {
        let t_s = tick as f32 * DT;
        let truth = figure_eight(t_s);
        let dt = if tick == 0 { Duration::ZERO } else { TICK };
        let state = filter.estimate(dt, &sensors.sample(dt, &truth));
        each(t_s, &filter, &state, &truth);
    }
}

/// When a figure-eight's horizontal error is judged: from the run-up's end, past which the
/// estimate has had 5 s of fixes in motion.
const FIGURE_EIGHT_SETTLED_S: f32 = ALIGN_S + 10.0;

/// Worst horizontal position and velocity error, in m and m/s, over two laps of a figure-eight
/// from [`FIGURE_EIGHT_SETTLED_S`], and whether the horizontal health held throughout.
fn figure_eight_errors(sensors: SensorModelConfig) -> (f32, f32, bool) {
    let mut position_m: f32 = 0.0;
    let mut velocity_mps: f32 = 0.0;
    let mut healthy = true;
    fly_figure_eight_on(
        sensors,
        FIGURE_EIGHT_SETTLED_S + 60.0,
        |t_s, filter, state, truth| {
            if t_s < FIGURE_EIGHT_SETTLED_S {
                return;
            }
            healthy &= filter.health().horizontal;
            position_m = position_m.max((state.position_m.xy() - truth.position_m.xy()).norm());
            velocity_mps =
                velocity_mps.max((state.velocity_mps.xy() - truth.velocity_mps.xy()).norm());
        },
    );
    (position_m, velocity_mps, healthy)
}

#[test]
fn tracks_a_figure_eight_on_gnss() {
    /// Noise-free, what is left is the filter's own error, the receiver's lag included: measured
    /// 0.3 mm and 0.9 mm/s; a fix fused at its arrival rather than its measurement is up to
    /// 0.9 m off at the lap's speed.
    const NOISE_FREE_M: f32 = 0.01;
    const NOISE_FREE_MPS: f32 = 0.01;
    /// On the default receiver: the worst over seeds 0–19, a third over (#809): 5.53 m (seed
    /// 16) and 1.17 m/s (seed 6). The position is relative to the start, which the first fix
    /// placed, so it carries the receiver's error now less its error then: 1.3 m σ on each axis.
    const NOISY_M: f32 = 7.4;
    const NOISY_MPS: f32 = 1.56;

    let noisy = |seed| SensorModelConfig {
        seed,
        ..Default::default()
    };
    // The worst seeds for position (16, 7) and for velocity (6).
    let rows = [
        (
            "noise-free",
            SensorModelConfig::noise_free(),
            NOISE_FREE_M,
            NOISE_FREE_MPS,
        ),
        ("seed 16", noisy(16), NOISY_M, NOISY_MPS),
        ("seed 7", noisy(7), NOISY_M, NOISY_MPS),
        ("seed 6", noisy(6), NOISY_M, NOISY_MPS),
    ];
    for (what, sensors, position_band_m, velocity_band_mps) in rows {
        let (position_m, velocity_mps, healthy) = figure_eight_errors(sensors);
        check!(healthy, "{what}");
        check!(position_m < position_band_m, "{what}: {position_m} m");
        check!(
            velocity_mps < velocity_band_mps,
            "{what}: {velocity_mps} m/s"
        );
    }
}

/// How far a figure-eight's horizontal estimate, from [`FIGURE_EIGHT_SETTLED_S`] for `seconds`
/// on each of `seeds`, sits from the truth against the filter's own σ: the mean of each axis's
/// squared error over its variance (the normalized estimation error squared, NEES, per
/// axis), and the share of axis readings within 2σ. The error is from the true position on the
/// Earth, where a geodetic waypoint is: the estimate's origin is the first fix, whose error the
/// filter can't observe, so its error from the start carries that fix's too.
fn horizontal_consistency(seeds: core::ops::Range<u64>, seconds: f32) -> (f32, f32) {
    let truth_origin = {
        let origin = GnssModelConfig::default().origin;
        ::fusion_nav::prelude::Geodetic::from_degrees(
            origin.latitude_deg,
            origin.longitude_deg,
            f64::from(origin.height_m),
        )
    };
    let mut readings = 0_u32;
    let mut nees_sum = 0.0_f64;
    let mut within_2_sigma = 0_u32;
    for seed in seeds {
        let sensors = SensorModelConfig {
            seed,
            ..Default::default()
        };
        fly_figure_eight_on(
            sensors,
            FIGURE_EIGHT_SETTLED_S + seconds,
            |t_s, filter, state, truth| {
                if t_s < FIGURE_EIGHT_SETTLED_S {
                    return;
                }
                let eskf = filter.filter();
                let origin = eskf.origin().expect("an origin once fixes are fused");
                // Where the truth's frame sits in the estimate's: north, east.
                let [north_m, east_m, _] = origin.to_ned(truth_origin).to_array();
                let errors_m = [
                    state.position_m.x - (truth.position_m.x + north_m),
                    state.position_m.y - (truth.position_m.y + east_m),
                ];
                let covariance = eskf.covariance();
                let variances_m2 = [
                    covariance.variance(::fusion_nav::prelude::ErrorState::PositionNorth),
                    covariance.variance(::fusion_nav::prelude::ErrorState::PositionEast),
                ];
                for (error_m, variance_m2) in errors_m.into_iter().zip(variances_m2) {
                    readings += 1;
                    nees_sum += f64::from(error_m * error_m / variance_m2);
                    within_2_sigma += u32::from(error_m.abs() < 2.0 * variance_m2.sqrt());
                }
            },
        );
    }
    let readings_f = f64::from(readings);
    (
        (nees_sum / readings_f) as f32,
        (f64::from(within_2_sigma) / readings_f) as f32,
    )
}

#[test]
fn horizontal_sigma_covers_the_error_on_the_noisy_receiver() {
    // The test of a filter's consistency: averaged over independent readings, NEES per axis
    // is 1, within the two-sided 95% χ² band of their count (Bar-Shalom, Li and Kirubarajan,
    // *Estimation with Applications to Tracking and Navigation*, 2001, §5.4.2). The error
    // persists about 50 s, so a run gives one independent reading per axis each 2τ = 100 s
    // (an AR(1) series' effective sample size): 10 runs of 300 s, 2 axes, about 60.
    // χ²(60) at 2.5% and 97.5% is 40.5 and 83.3.
    const NEES_LOW: f32 = 40.5 / 60.0;
    const NEES_HIGH: f32 = 83.3 / 60.0;
    /// A Gaussian's share within 2σ is 95.4%; a band as wide as NEES's (an σ off by its
    /// square root, 0.82 to 1.18 of the truth) gives 92% to 98%.
    const WITHIN_2_SIGMA_LOW: f32 = 0.92;
    const WITHIN_2_SIGMA_HIGH: f32 = 0.98;

    let (nees, within_2_sigma) = horizontal_consistency(0..10, 300.0);
    check!((NEES_LOW..=NEES_HIGH).contains(&nees), "NEES {nees}");
    check!(
        (WITHIN_2_SIGMA_LOW..=WITHIN_2_SIGMA_HIGH).contains(&within_2_sigma),
        "within 2σ {within_2_sigma}"
    );
}

/// When [`figure_eight_through`]'s fault starts and ends, in s.
const FAULT_START_S: f32 = 30.0;
const FAULT_END_S: f32 = 45.0;

/// A figure-eight on noise-free IMU, barometer, and magnetometer, and `gnss` with `fault` from
/// `FAULT_START_S` until `end_s`: when the horizontal health first went and came back, and the
/// worst horizontal error while it was healthy.
fn figure_eight_through(
    gnss: GnssModelConfig,
    fault: GnssFaultKind,
    end_s: f32,
) -> (Option<f32>, Option<f32>, f32) {
    let gnss = GnssModelConfig {
        faults: GnssFaults::NONE.with(GnssFault {
            start: Duration::from_secs_f32(FAULT_START_S),
            end: Duration::from_secs_f32(end_s),
            kind: fault,
        }),
        ..gnss
    };
    let sensors = SensorModelConfig {
        gnss: Some(gnss),
        ..SensorModelConfig::noise_free()
    };
    let mut lost_s = None;
    let mut back_s = None;
    let mut worst_healthy_m: f32 = 0.0;
    fly_figure_eight_on(sensors, FAULT_END_S + 5.0, |t_s, filter, state, truth| {
        if t_s < FIGURE_EIGHT_SETTLED_S {
            return;
        }
        let healthy = filter.health().horizontal;
        if healthy {
            let error_m = (state.position_m.xy() - truth.position_m.xy()).norm();
            worst_healthy_m = worst_healthy_m.max(error_m);
        } else {
            // Health needs both; whichever went reads NaN.
            check!(state.position_m.x.is_nan() || state.velocity_mps.x.is_nan());
            lost_s.get_or_insert(t_s);
        }
        if lost_s.is_some() && back_s.is_none() && healthy {
            back_s = Some(t_s);
        }
    });
    (lost_s, back_s, worst_healthy_m)
}

#[test]
fn flags_the_position_a_lost_or_poor_fix_leaves_unmeasured() {
    /// Latest the health may go after the last good fix, in s: fusion-nav's dead-reckoning
    /// timeout (PX4's `EKF2_NOAID_TOUT`), past which nothing may call the position measured;
    /// measured 1.74 s, as the velocity's uncertainty passes its bar first on a figure-eight.
    const LOST_WITHIN_S: f32 = 5.0;
    /// Latest it may come back after the first good fix, in s: the fix's lag and a tick.
    const BACK_WITHIN_S: f32 = 0.2;
    /// Worst horizontal error while healthy through a jump the gate rejects, in m: the
    /// receiver's error is zero, so what is left is the filter's (measured 0.00).
    const THROUGH_A_JUMP_M: f32 = 0.1;

    let noise_free = GnssModelConfig::noise_free();
    let noisy = GnssModelConfig::default();
    let jump = GnssFaultKind::Jump {
        offset_ned_m: Vec3::new(50.0, 0.0, 0.0),
    };
    // (what, receiver, fault, its end, flagged): a fix lost, or reporting past the gate
    // (0.12 m/s by 5 is 0.6 m/s, past the 0.5 m/s), is flagged; one within the gate (by 1.2:
    // 0.32 m, 0.56 m, 0.14 m/s against 3 m, 5 m, 0.5 m/s) and a jump the innovation gate
    // rejects for 1 s aren't.
    let rows = [
        (
            "silent",
            noise_free,
            GnssFaultKind::Silent,
            FAULT_END_S,
            true,
        ),
        (
            "no fix",
            noise_free,
            GnssFaultKind::NoFix,
            FAULT_END_S,
            true,
        ),
        (
            "degraded past the gate",
            noisy,
            GnssFaultKind::Degraded { scale: 5.0 },
            FAULT_END_S,
            true,
        ),
        (
            "degraded within it",
            noisy,
            GnssFaultKind::Degraded { scale: 1.2 },
            FAULT_END_S,
            false,
        ),
        (
            "a 50 m jump for 1 s",
            noise_free,
            jump,
            FAULT_START_S + 1.0,
            false,
        ),
    ];
    for (what, gnss, fault, end_s, flagged) in rows {
        let (lost_s, back_s, worst_m) = figure_eight_through(gnss, fault, end_s);
        let row = format!("{what}: lost {lost_s:?}, back {back_s:?}, worst {worst_m:.2} m");
        if !flagged {
            check!(lost_s.is_none(), "{row}");
            if gnss == noise_free {
                check!(worst_m < THROUGH_A_JUMP_M, "{row}");
            }
            continue;
        }
        check!(
            lost_s.is_some_and(|s| s > FAULT_START_S && s <= FAULT_START_S + LOST_WITHIN_S),
            "{row}"
        );
        check!(
            back_s.is_some_and(|s| s >= end_s && s <= end_s + BACK_WITHIN_S),
            "{row}"
        );
    }
}

#[test]
fn rejects_an_invalid_config() {
    let default = FusionNavConfig::default();
    let bad_filter = Config {
        max_predict_dt: Seconds::from_secs(-1.0),
        ..Default::default()
    };
    for (config, field) in [
        (
            FusionNavConfig {
                filter: bad_filter,
                ..default
            },
            "filter",
        ),
        (
            FusionNavConfig {
                baro_noise_m: 0.0,
                ..default
            },
            "baro_noise_m",
        ),
        (
            FusionNavConfig {
                heading_noise_rad: f32::NAN,
                ..default
            },
            "heading_noise_rad",
        ),
        (
            FusionNavConfig {
                heading_innovation_limit_rad: 0.0,
                ..default
            },
            "heading_innovation_limit_rad",
        ),
        (
            FusionNavConfig {
                heading_innovation_time_constant_s: f32::INFINITY,
                ..default
            },
            "heading_innovation_time_constant_s",
        ),
        (
            FusionNavConfig {
                declination_rad: f32::INFINITY,
                ..default
            },
            "declination_rad",
        ),
        (
            FusionNavConfig {
                imu_timeout_s: 0.0,
                ..default
            },
            "imu_timeout_s",
        ),
        (
            FusionNavConfig {
                imu_timeout_s: 0.2, // past the filter's max_predict_dt, 0.1 s
                ..default
            },
            "imu_timeout_s",
        ),
        (
            FusionNavConfig {
                baro_timeout_s: -1.0,
                ..default
            },
            "baro_timeout_s",
        ),
        (
            FusionNavConfig {
                restart_tilt_sigma_rad: 0.0,
                ..default
            },
            "restart_tilt_sigma_rad",
        ),
        (
            FusionNavConfig {
                restart_velocity_sigma_mps: f32::NAN,
                ..default
            },
            "restart_velocity_sigma_mps",
        ),
        (
            FusionNavConfig {
                tilt_hold_s: 0.0,
                ..default
            },
            "tilt_hold_s",
        ),
        (
            FusionNavConfig {
                window_baro_spread_m: 0.0,
                ..default
            },
            "window_baro_spread_m",
        ),
        (
            FusionNavConfig {
                baro_rejection_timeout_s: -1.0,
                ..default
            },
            "baro_rejection_timeout_s",
        ),
    ] {
        check!(config.validate().map_err(|e| e.field) == Err(field));
    }
    check!(default.validate().is_ok());
}

#[test]
#[should_panic(expected = "invalid FusionNavConfig")]
fn panics_on_an_invalid_config() {
    FusionNav::new(FusionNavConfig {
        baro_noise_m: -1.0,
        ..Default::default()
    });
}
