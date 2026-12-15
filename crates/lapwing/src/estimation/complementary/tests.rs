use std::f32::consts::{FRAC_PI_2, PI};

use approx::assert_relative_eq;
use assert2::{assert, check};

use super::*;
use crate::estimation::synthetic::{SensorModel, SensorModelConfig};
use crate::estimation::test_support::{
    DT, TICK, heading_error_deg, held, hold, moved_into, ticks, tilt_error_deg, with_horizontal_of,
};
use crate::testing::conformance::{
    BANKED_CLIMB_EAST, CLIMBING, COMBINED_RATES, HEADING_EAST, LEVEL, MOVING_NORTHEAST,
    PITCH_UP_15, ROLL_RIGHT_30, SCENARIOS, YAW_RIGHT_RATE,
};
use crate::testing::{IDEAL_FIELD_NED_UT, ideal_sensors};

/// A filter that has aligned level at rest, all sensors reading, then sat there `seconds` more.
fn rested(seconds: f32) -> ComplementaryFilter {
    let mut filter = ComplementaryFilter::default();
    hold(
        &mut filter,
        &ideal_sensors(&VehicleState::default()),
        ALIGNED_S + seconds,
    );
    filter
}

/// Long enough at rest to align, clear of rounding in the ticks' sum.
const ALIGNED_S: f32 = DEFAULT_ALIGN_S + 0.1;

/// A filter that starts from its first reading, without aligning: for what follows the start.
fn unaligned() -> ComplementaryFilter {
    ComplementaryFilter::new(ComplementaryConfig {
        align_s: 0.0,
        ..Default::default()
    })
}

#[test]
fn holds_every_scenario_at_rest() {
    for scenario in [
        LEVEL,
        ROLL_RIGHT_30,
        PITCH_UP_15,
        HEADING_EAST,
        BANKED_CLIMB_EAST,
    ] {
        let truth = scenario.expected_state();
        for seconds in [ALIGNED_S, 30.0] {
            let mut filter = ComplementaryFilter::default();
            let mut sensors = SensorModel::new(SensorModelConfig::noise_free());
            let state = held(&mut filter, &mut sensors, &truth, seconds);
            let result = scenario.check(&with_horizontal_of(&scenario, state));
            check!(result.is_ok(), "{seconds} s: {result:?}");
        }
    }
}

#[test]
fn follows_the_motion_into_every_moving_scenario() {
    for scenario in [CLIMBING, YAW_RIGHT_RATE, COMBINED_RATES] {
        let result = scenario.check(&moved_into(ComplementaryFilter::default(), &scenario));
        check!(result.is_ok(), "{result:?}");
    }
}

/// The documented limit: a push the accelerometer can't tell from tilt.
#[test]
fn a_sustained_horizontal_acceleration_reads_as_a_few_degrees_of_tilt() {
    let state = moved_into(ComplementaryFilter::default(), &MOVING_NORTHEAST);
    let error_deg = tilt_error_deg(&state, &MOVING_NORTHEAST.expected_state());
    // All of it would be atan(1.58 / 9.81) = 9.2°.
    check!((3.0..6.0).contains(&error_deg), "{error_deg}°");
}

#[test]
fn the_scenario_tests_cover_every_scenario() {
    check!(SCENARIOS.len() == 9, "add the new scenario to a test above");
}

#[test]
fn aligns_at_rest_on_the_average_readings() {
    let truth = ROLL_RIGHT_30.expected_state();
    let bias_radps = Vec3::new(0.04, -0.03, 0.04);
    let mut filter = ComplementaryFilter::default();
    let mut sensors = SensorModel::new(SensorModelConfig {
        gyro_bias_radps: bias_radps,
        ..Default::default()
    });
    let state = held(&mut filter, &mut sensors, &truth, DEFAULT_ALIGN_S - 0.1);
    check!(filter.health() == EstimatorHealth::default());
    check!(state.angular_velocity_radps.iter().all(|r| r.is_nan()));

    let state = held(&mut filter, &mut sensors, &truth, 0.2);
    check!(filter.health().tilt && filter.health().heading && filter.health().vertical);
    // The averages of 500 noisy readings: the accelerometer's offset leaves 0.4° of tilt, and
    // 50 magnetometer readings of 2 µT noise on a 20 µT field about 1° of heading.
    let tilt_deg = tilt_error_deg(&state, &truth);
    let heading_deg = heading_error_deg(&state, &truth);
    check!(tilt_deg < 0.6, "{tilt_deg}°");
    check!(heading_deg < 2.0, "{heading_deg}°");
    let bias_error_radps = (filter.gyro_bias_radps() - bias_radps).amax();
    check!(bias_error_radps < 2e-3, "{bias_error_radps} rad/s");
}

#[test]
fn motion_while_aligning_starts_the_wait_over() {
    let still = ideal_sensors(&VehicleState::default());
    let with_imu = |gyro_radps: Vec3, specific_force_mps2: Vec3| SensorFrame {
        imu: Some(ImuSample {
            gyro_radps,
            specific_force_mps2,
        }),
        ..still
    };
    let at_rest = Vec3::new(0.0, 0.0, -GRAVITY);
    let rows = [
        (
            "a turn",
            with_imu(Vec3::new(DEFAULT_BIAS_MAX_RATE_RADPS, 0.0, 0.0), at_rest),
        ),
        ("a dropout", SensorFrame { imu: None, ..still }),
    ];
    for (what, motion) in rows {
        let mut filter = ComplementaryFilter::default();
        hold(&mut filter, &still, DEFAULT_ALIGN_S - 0.5);
        for _ in 0..ticks(0.2) {
            filter.estimate(TICK, &motion);
        }
        for _ in 0..ticks(DEFAULT_ALIGN_S - 0.1) {
            filter.estimate(TICK, &still);
        }
        check!(!filter.health().tilt, "{what}");
        for _ in 0..ticks(0.2) {
            filter.estimate(TICK, &still);
        }
        check!(filter.health().tilt, "{what}");
    }
}

/// Which ticks, counted from 0, read a jolt.
type Jolts = fn(usize) -> bool;

#[test]
fn a_jolt_while_aligning_is_left_out_of_the_tilt() {
    let truth = ROLL_RIGHT_30.expected_state();
    let still = ideal_sensors(&truth);
    let still_imu = still.imu.expect("ideal sensors read the IMU");
    // Twice the specific force straight down the body: well outside the gate.
    let jolt = SensorFrame {
        imu: Some(ImuSample {
            specific_force_mps2: still_imu.specific_force_mps2 * 2.0,
            ..still_imu
        }),
        ..still
    };
    // (what, which ticks jolt)
    let rows: [(&str, Jolts); 2] = [
        // RealFlight on the ground: one tick in five.
        ("every fifth tick", |tick| tick % 5 == 4),
        ("every tick but the last", |tick| {
            tick + 1 < ticks(ALIGNED_S)
        }),
    ];
    for (what, jolts) in rows {
        let mut filter = ComplementaryFilter::default();
        let mut state = VehicleState::default();
        for tick in 0..ticks(ALIGNED_S) {
            state = filter.estimate(TICK, if jolts(tick) { &jolt } else { &still });
        }
        check!(filter.health().tilt, "{what}");
        let tilt_deg = tilt_error_deg(&state, &truth);
        check!(tilt_deg < 0.01, "{what}: {tilt_deg}°");
    }
    // Nothing but jolts: no tilt to start from.
    let mut filter = ComplementaryFilter::default();
    hold(&mut filter, &jolt, ALIGNED_S);
    check!(!filter.health().tilt);
}

#[test]
fn aligns_without_a_magnetometer_and_adopts_its_first_reading() {
    let east = HEADING_EAST.expected_state();
    let sensed = ideal_sensors(&east);
    let mut filter = ComplementaryFilter::default();
    let state = hold(
        &mut filter,
        &SensorFrame {
            mag: None,
            ..sensed
        },
        ALIGNED_S,
    );
    check!(filter.health().tilt && !filter.health().heading);
    check!(state.heading_rad.abs() < 1e-4);

    let state = filter.estimate(TICK, &sensed);
    check!(heading_error_deg(&state, &east) < 0.01);
}

#[test]
fn an_alignment_restarted_without_the_magnetometer_adopts_its_next_reading() {
    let east = HEADING_EAST.expected_state();
    let sensed = ideal_sensors(&east);
    let mut filter = ComplementaryFilter::default();
    // Readings from the magnetometer, then a turn starts the wait over and it goes quiet.
    hold(&mut filter, &sensed, 1.0);
    let turn = SensorFrame {
        imu: Some(ImuSample {
            gyro_radps: Vec3::new(DEFAULT_BIAS_MAX_RATE_RADPS, 0.0, 0.0),
            ..sensed.imu.expect("ideal sensors read the IMU")
        }),
        ..sensed
    };
    filter.estimate(TICK, &turn);
    let no_mag = SensorFrame {
        mag: None,
        ..sensed
    };
    hold(&mut filter, &no_mag, ALIGNED_S);
    check!(filter.health().tilt && !filter.health().heading);

    let state = filter.estimate(TICK, &sensed);
    check!(heading_error_deg(&state, &east) < 0.01);
}

#[test]
fn aligns_on_a_gyro_bias_no_larger_than_configured() {
    // No magnetometer: its correction on the tick the filter aligns would cut the bias too.
    let mut frame = SensorFrame {
        mag: None,
        ..ideal_sensors(&VehicleState::default())
    };
    if let Some(imu) = &mut frame.imu {
        imu.gyro_radps = Vec3::new(0.1, -0.1, 0.0); // a turn of 8°/s, short of the limit
    }
    let mut filter = ComplementaryFilter::default();
    filter.estimate(Duration::ZERO, &frame);
    // On the tick it aligns, before any correction moves the bias.
    while !filter.health().tilt {
        filter.estimate(TICK, &frame);
    }
    let limit = DEFAULT_MAX_GYRO_BIAS_RADPS;
    check!(filter.gyro_bias_radps() == Vec3::new(limit, -limit, 0.0));
}

#[test]
fn learns_a_gyro_bias_and_holds_attitude_under_it() {
    let bias_radps = Vec3::new(0.02, -0.02, 0.02);
    let truth = VehicleState::default();
    let mut frame = ideal_sensors(&truth);
    if let Some(imu) = &mut frame.imu {
        imu.gyro_radps += bias_radps;
    }
    let mut filter = unaligned();
    filter.estimate(Duration::ZERO, &frame);

    let mut worst_tilt_deg = 0.0_f32;
    let mut state = truth.clone();
    for _ in 0..ticks(60.0) {
        state = filter.estimate(TICK, &frame);
        worst_tilt_deg = worst_tilt_deg.max(tilt_error_deg(&state, &truth));
    }

    // Measured 5.2° (#241).
    check!(worst_tilt_deg < 6.0, "{worst_tilt_deg}°");
    check!(tilt_error_deg(&state, &truth) < 0.1);
    check!(heading_error_deg(&state, &truth) < 0.5);
    check!((filter.gyro_bias_radps() - bias_radps).amax() < 1e-3);
    check!(state.angular_velocity_radps.amax() < 1e-3);
}

#[test]
fn takes_out_no_more_gyro_bias_than_configured() {
    let mut frame = ideal_sensors(&VehicleState::default());
    if let Some(imu) = &mut frame.imu {
        imu.gyro_radps = Vec3::new(0.15, 0.0, 0.0);
    }
    let mut filter = unaligned();
    hold(&mut filter, &frame, 60.0);
    check!(filter.gyro_bias_radps().x == DEFAULT_MAX_GYRO_BIAS_RADPS);
}

#[test]
fn learns_no_gyro_bias_in_a_turn() {
    // Turning past the limit by the gyro, still by the other sensor: corrections all one way.
    let level = ideal_sensors(&VehicleState::default());
    let rate_radps = DEFAULT_BIAS_MAX_RATE_RADPS + 0.01;
    for (corrected_by, gyro_radps, mag) in [
        ("accelerometer", Vec3::new(rate_radps, 0.0, 0.0), None),
        ("magnetometer", Vec3::new(0.0, 0.0, rate_radps), level.mag),
    ] {
        let mut frame = SensorFrame { mag, ..level };
        if let Some(imu) = &mut frame.imu {
            imu.gyro_radps = gyro_radps;
        }
        let mut filter = unaligned();
        hold(&mut filter, &frame, 5.0);
        check!(filter.gyro_bias_radps() == Vec3::zeros(), "{corrected_by}");
    }
}

#[test]
fn takes_no_motion_during_an_imu_dropout_for_gyro_bias() {
    /// What the 0.1 s before the dropout counts as one teaches, 5e-5 rad/s, doubled.
    const LEARNED_RADPS: f32 = 1e-4;

    let mut filter = rested(10.0);
    let learned_before = filter.gyro_bias_radps();
    // Yaws at 0.5 rad/s for 3 s, seen by the magnetometer alone.
    for i in 1..=ticks(3.0) {
        let yawed = VehicleState {
            attitude: UnitQuaternion::from_euler_angles(0.0, 0.0, 0.5 * i as f32 * DT),
            ..Default::default()
        };
        let frame = SensorFrame {
            imu: None,
            ..ideal_sensors(&yawed)
        };
        filter.estimate(TICK, &frame);
    }
    check!((filter.gyro_bias_radps() - learned_before).amax() < LEARNED_RADPS);
}

#[test]
fn recovers_from_an_imu_dropout_before_the_gyro_bias_is_learned() {
    // The low gains hold the tilt off by more than it may be while settling, until the bias is
    // learned.
    for (accel_gain_per_s, bias_radps) in [(0.2, 0.05), (0.1, 0.05), (0.05, 0.03)] {
        let truth = VehicleState::default();
        let mut frame = ideal_sensors(&truth);
        if let Some(imu) = &mut frame.imu {
            imu.gyro_radps += Vec3::repeat(bias_radps);
        }
        let mut filter = ComplementaryFilter::new(ComplementaryConfig {
            accel_gain_per_s,
            ..Default::default()
        });
        hold(&mut filter, &frame, 1.0);
        for _ in 0..ticks(0.5) {
            filter.estimate(TICK, &SensorFrame::default());
        }
        let (mut worst_trusted_deg, mut state) = (0.0_f32, truth.clone());
        for _ in 0..ticks(300.0) {
            state = filter.estimate(TICK, &frame);
            if filter.health().tilt {
                worst_trusted_deg = worst_trusted_deg.max(tilt_error_deg(&state, &truth));
            }
        }
        let row = format!("gain {accel_gain_per_s}, bias {bias_radps}");
        check!(filter.health().tilt, "{row}");
        check!(tilt_error_deg(&state, &truth) < 0.5, "{row}");
        // Measured 8.1° at most (#241), a third over.
        check!(worst_trusted_deg < 11.0, "{row}: {worst_trusted_deg}°");
    }
}

#[test]
fn starts_at_any_attitude() {
    // (roll, pitch, heading), in degrees.
    for (roll, pitch, heading) in [
        (0.0, 89.0, 0.0), // a tailsitter standing on its tail
        (180.0, 0.0, 0.0),
        (170.0, -20.0, -135.0),
        (-60.0, 45.0, 200.0),
    ] {
        let [roll_rad, pitch_rad, heading_rad] =
            [roll, pitch, heading].map(|deg: f32| deg.to_radians());
        let truth = VehicleState {
            attitude: UnitQuaternion::from_euler_angles(roll_rad, pitch_rad, heading_rad),
            ..Default::default()
        };
        let mut filter = unaligned();
        let state = filter.estimate(Duration::ZERO, &ideal_sensors(&truth));
        let error_deg = state.attitude.angle_to(&truth.attitude).to_degrees();
        check!(error_deg < 0.1, "{roll}/{pitch}/{heading}: {error_deg}°");

        let mut filter = ComplementaryFilter::default();
        let state = hold(&mut filter, &ideal_sensors(&truth), ALIGNED_S);
        let error_deg = state.attitude.angle_to(&truth.attitude).to_degrees();
        check!(
            error_deg < 0.1,
            "aligned {roll}/{pitch}/{heading}: {error_deg}°"
        );
    }
}

#[test]
fn ignores_the_accelerometer_away_from_1g() {
    for magnitude_g in [0.0, 0.5, 0.89, 1.11, 2.0] {
        let mut filter = rested(1.0);
        // Pushed along the right wing, as if rolled 90°.
        let frame = SensorFrame {
            imu: Some(ImuSample {
                gyro_radps: Vec3::zeros(),
                specific_force_mps2: Vec3::new(0.0, -magnitude_g * GRAVITY, 0.0),
            }),
            ..Default::default()
        };
        for _ in 0..ticks(1.0) {
            filter.estimate(TICK, &frame);
        }
        let state = filter.estimate(TICK, &frame);
        check!(state.roll_rad.abs() < 1e-4, "{magnitude_g} g");
    }
}

#[test]
fn adds_the_declination_to_the_magnetic_heading() {
    let declination_rad = 0.2;
    let mut filter = ComplementaryFilter::new(ComplementaryConfig {
        declination_rad,
        ..Default::default()
    });
    // The nose on magnetic north.
    let state = hold(
        &mut filter,
        &ideal_sensors(&VehicleState::default()),
        ALIGNED_S + 1.0,
    );
    assert_relative_eq!(state.heading_rad, declination_rad, epsilon = 1e-4);
}

#[test]
fn a_field_with_no_horizontal_part_gives_no_heading() {
    let mut frame = ideal_sensors(&VehicleState::default());
    frame.mag = Some(MagSample {
        field_ut: Vec3::new(0.1, 0.1, 50.0),
    });
    let mut filter = ComplementaryFilter::default();
    let state = hold(&mut filter, &frame, 1.0);
    check!(state.heading_rad.abs() < 1e-4);
    check!(!filter.health().heading);
}

#[test]
fn reports_unknown_until_each_sensor_has_read() {
    let full = ideal_sensors(&VehicleState {
        position_m: Vec3::new(0.0, 0.0, 50.0),
        ..Default::default()
    });
    let mut filter = unaligned();

    let state = filter.estimate(Duration::ZERO, &SensorFrame::default());
    check!(filter.health() == EstimatorHealth::default());
    check!(state.angular_velocity_radps.iter().all(|r| r.is_nan()));
    check!(state.acceleration_mps2.iter().all(|a| a.is_nan()));
    check!(state.position_m.z.is_nan() && state.velocity_mps.z.is_nan());
    check!(state.attitude == UnitQuaternion::identity());

    let mut expected = EstimatorHealth::default();
    let mut frame = SensorFrame {
        imu: full.imu,
        ..Default::default()
    };
    let state = filter.estimate(TICK, &frame);
    expected.tilt = true;
    check!(filter.health() == expected);
    check!(state.angular_velocity_radps == Vec3::zeros());
    check!(state.position_m.z.is_nan());

    frame.mag = full.mag;
    filter.estimate(TICK, &frame);
    expected.heading = true;
    check!(filter.health() == expected);

    frame.baro = full.baro;
    let state = filter.estimate(TICK, &frame);
    expected.vertical = true;
    check!(filter.health() == expected);
    check!((state.position_m.z, state.velocity_mps.z) == (50.0, 0.0));
}

#[test]
fn an_unusable_reading_counts_as_a_missing_one() {
    let good = ideal_sensors(&ROLL_RIGHT_30.expected_state());
    let imu = good.imu.expect("reads");
    let bad_imu = |gyro_radps, specific_force_mps2| SensorFrame {
        imu: Some(ImuSample {
            gyro_radps,
            specific_force_mps2,
        }),
        ..good
    };
    for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY, f32::MAX] {
        let one_bad = Vec3::new(0.0, bad, 0.0);
        let rows = [
            (
                "gyro",
                bad_imu(one_bad, imu.specific_force_mps2),
                SensorFrame { imu: None, ..good },
            ),
            (
                "accelerometer",
                bad_imu(imu.gyro_radps, one_bad),
                SensorFrame { imu: None, ..good },
            ),
            (
                "barometer",
                SensorFrame {
                    baro: Some(BaroSample { altitude_m: bad }),
                    ..good
                },
                SensorFrame { baro: None, ..good },
            ),
            (
                "magnetometer",
                SensorFrame {
                    mag: Some(MagSample { field_ut: one_bad }),
                    ..good
                },
                SensorFrame { mag: None, ..good },
            ),
        ];
        for (sensor, bad_frame, missing) in rows {
            let mut on_bad = ComplementaryFilter::default();
            let mut on_missing = ComplementaryFilter::default();
            // Bad from the very first reading, then good, then bad again past every timeout,
            // then good: the same health and the same estimate (NaN where unknown) throughout.
            for (phase, seconds, is_good) in [
                (0, 0.5, false),
                (1, ALIGNED_S + 1.0, true),
                (2, 6.0, false),
                (3, 30.0, true),
            ] {
                let mut states = (VehicleState::default(), VehicleState::default());
                for _ in 0..ticks(seconds) {
                    let (a, b) = if is_good {
                        (&good, &good)
                    } else {
                        (&bad_frame, &missing)
                    };
                    states = (on_bad.estimate(TICK, a), on_missing.estimate(TICK, b));
                }
                let name = format!("{sensor} {bad}, phase {phase}");
                check!(
                    format!("{:?}", states.0) == format!("{:?}", states.1),
                    "{name}"
                );
                check!(on_bad.health() == on_missing.health(), "{name}");
            }
            let state = on_bad.estimate(TICK, &good);
            let result = ROLL_RIGHT_30.check(&with_horizontal_of(&ROLL_RIGHT_30, state));
            check!(result.is_ok(), "{sensor} {bad}: {result:?}");
        }
    }
}

#[test]
fn turns_on_through_a_short_imu_dropout_and_stops_at_a_long_one() {
    let rate_radps = 0.5;
    let turning = SensorFrame {
        imu: Some(ImuSample {
            gyro_radps: Vec3::new(0.0, 0.0, rate_radps),
            specific_force_mps2: Vec3::new(0.0, 0.0, -GRAVITY),
        }),
        ..Default::default()
    };
    let mut filter = unaligned();
    filter.estimate(Duration::ZERO, &turning);
    let missing = SensorFrame::default();

    let mut state = VehicleState::default();
    for _ in 0..20 {
        state = filter.estimate(TICK, &missing);
    }
    assert_relative_eq!(state.heading_rad, rate_radps * 0.08, epsilon = 1e-4);
    check!(state.angular_velocity_radps.z == rate_radps);
    check!(filter.health().tilt);

    for _ in 0..ticks(1.0) {
        state = filter.estimate(TICK, &missing);
    }
    // Stopped at the timeout, give or take the tick it falls on.
    assert_relative_eq!(
        state.heading_rad,
        rate_radps * DEFAULT_IMU_TIMEOUT_S,
        epsilon = 1.1 * rate_radps * DT
    );
    check!(state.angular_velocity_radps.iter().all(|r| r.is_nan()));
    check!(filter.health() == EstimatorHealth::default());
}

#[test]
fn trusts_the_tilt_after_a_long_imu_dropout_only_once_it_has_settled() {
    let good = ideal_sensors(&VehicleState::default());
    let rolled = VehicleState {
        attitude: UnitQuaternion::from_euler_angles(0.3, 0.0, 0.0),
        ..Default::default()
    };
    let mut filter = ComplementaryFilter::default();
    hold(&mut filter, &good, ALIGNED_S + 1.0);
    // Rolls 17° while the IMU is out; the barometer and magnetometer carry on.
    let out = SensorFrame {
        imu: None,
        ..ideal_sensors(&rolled)
    };
    for _ in 0..ticks(0.5) {
        filter.estimate(TICK, &out);
    }

    let back = ideal_sensors(&rolled);
    let state = filter.estimate(TICK, &back);
    check!(tilt_error_deg(&state, &rolled) > 15.0);
    check!(!filter.health().tilt && !filter.health().vertical);

    let settle_s = RESETTLE_TIME_CONSTANTS / DEFAULT_ACCEL_GAIN_PER_S;
    for _ in 0..ticks(settle_s - 0.5) {
        filter.estimate(TICK, &back);
    }
    check!(!filter.health().tilt);
    let mut state = state;
    for _ in 0..ticks(1.0) {
        state = filter.estimate(TICK, &back);
    }
    check!(filter.health().tilt && filter.health().vertical);
    let error_deg = tilt_error_deg(&state, &rolled);
    check!(error_deg < 5.0, "{error_deg}°");
}

#[test]
fn never_trusts_a_tilt_far_from_the_accelerometers_after_a_dropout() {
    for roll_deg in [60.0_f32, 120.0, 170.0, 179.0, 180.0] {
        let rolled = VehicleState {
            attitude: UnitQuaternion::from_euler_angles(roll_deg.to_radians(), 0.0, 0.0),
            ..Default::default()
        };
        let mut filter = rested(1.0);
        for _ in 0..ticks(0.5) {
            filter.estimate(TICK, &SensorFrame::default());
        }
        let mut worst_trusted_deg = 0.0_f32;
        for _ in 0..ticks(60.0) {
            let state = filter.estimate(TICK, &ideal_sensors(&rolled));
            if filter.health().tilt {
                worst_trusted_deg = worst_trusted_deg.max(tilt_error_deg(&state, &rolled));
            }
        }
        // Measured 9.1° at most (#241), a third over: what it took for gyro bias on the way.
        check!(
            worst_trusted_deg < 12.0,
            "{roll_deg}°: {worst_trusted_deg}°"
        );
        // Exactly upside down has no side to turn back by, so it stays untrusted.
        check!(filter.health().tilt == (roll_deg < 180.0), "{roll_deg}°");
    }
}

#[test]
fn settles_only_on_usable_accelerometer_readings() {
    let good = ideal_sensors(&VehicleState::default());
    let mut hard_climb = good;
    if let Some(imu) = &mut hard_climb.imu {
        imu.specific_force_mps2 *= 1.5;
    }
    let mut filter = rested(1.0);
    for (frame, seconds, trusted) in [
        (SensorFrame::default(), 0.5, false),
        (hard_climb, 20.0, false),
        (good, 16.0, true),
    ] {
        for _ in 0..ticks(seconds) {
            filter.estimate(TICK, &frame);
        }
        check!(filter.health().tilt == trusted, "after {seconds} s");
    }
}

#[test]
fn adopts_the_first_reading_after_a_long_dropout() {
    let mut filter = rested(1.0);
    let start = ideal_sensors(&VehicleState::default());
    let imu_only = SensorFrame {
        imu: start.imu,
        ..Default::default()
    };
    for _ in 0..ticks(DEFAULT_AIDING_TIMEOUT_S - 0.1) {
        filter.estimate(TICK, &imu_only);
    }
    check!(filter.health().heading && filter.health().vertical);
    for _ in 0..ticks(0.2) {
        filter.estimate(TICK, &imu_only);
    }
    check!(!filter.health().heading && !filter.health().vertical);
    check!(filter.health().tilt);

    let moved = VehicleState {
        position_m: Vec3::new(0.0, 0.0, 30.0),
        attitude: UnitQuaternion::from_euler_angles(0.0, 0.0, 1.0),
        ..Default::default()
    };
    let state = filter.estimate(TICK, &ideal_sensors(&moved));
    check!((state.position_m.z, state.velocity_mps.z) == (30.0, 0.0));
    assert_relative_eq!(state.heading_rad, 1.0, epsilon = 1e-3);
    check!(filter.health().heading && filter.health().vertical);
}

#[test]
fn a_barometer_back_after_a_long_dropout_restarts_the_climb_rate() {
    let climbing_at = |altitude_m| {
        ideal_sensors(&VehicleState {
            position_m: Vec3::new(0.0, 0.0, altitude_m),
            ..Default::default()
        })
    };
    let mut filter = rested(1.0);
    let mut state = VehicleState::default();
    for i in 1..=ticks(10.0) {
        state = filter.estimate(TICK, &climbing_at(2.0 * i as f32 * DT));
    }
    check!(state.velocity_mps.z > 1.0);
    for _ in 0..ticks(DEFAULT_AIDING_TIMEOUT_S + 0.1) {
        filter.estimate(
            TICK,
            &SensorFrame {
                baro: None,
                ..climbing_at(0.0)
            },
        );
    }
    let state = filter.estimate(TICK, &climbing_at(50.0));
    check!((state.position_m.z, state.velocity_mps.z) == (50.0, 0.0));
}

#[test]
fn a_reading_after_a_short_dropout_moves_the_estimate_no_further_than_itself() {
    let start = ideal_sensors(&VehicleState::default());
    let imu_only = SensorFrame {
        imu: start.imu,
        ..Default::default()
    };
    let moved = VehicleState {
        position_m: Vec3::new(0.0, 0.0, 1.0),
        attitude: UnitQuaternion::from_euler_angles(0.0, 0.0, 0.5),
        ..Default::default()
    };
    // Over the 4 s gap the gains ask for 0.8 and 2 times the heading error.
    for mag_gain_per_s in [0.2, 0.5] {
        let mut filter = ComplementaryFilter::new(ComplementaryConfig {
            mag_gain_per_s,
            ..Default::default()
        });
        hold(&mut filter, &start, 1.0);
        for _ in 0..ticks(4.0) {
            filter.estimate(TICK, &imu_only);
        }
        let state = filter.estimate(TICK, &ideal_sensors(&moved));
        check!((0.0..=1.0001).contains(&state.position_m.z));
        check!(
            (0.3..=0.5001).contains(&state.heading_rad),
            "{mag_gain_per_s}: {}",
            state.heading_rad
        );
    }
}

#[test]
fn slow_sensors_correct_as_fast_as_ones_read_every_tick() {
    // Level at 10 m after starting at 0 m, the heading off by 0.5 rad.
    let after = |every: usize| {
        let mut filter = rested(0.1);
        let full = ideal_sensors(&VehicleState {
            position_m: Vec3::new(0.0, 0.0, 10.0),
            attitude: UnitQuaternion::from_euler_angles(0.0, 0.0, 0.5),
            ..Default::default()
        });
        let imu_only = SensorFrame {
            imu: full.imu,
            ..Default::default()
        };
        let mut state = VehicleState::default();
        for i in 1..=ticks(0.4) {
            let frame = if i % every == 0 { &full } else { &imu_only };
            state = filter.estimate(TICK, frame);
        }
        state
    };
    let (every_tick, at_50_hz) = (after(1), after(5));
    check!((1.0..9.0).contains(&every_tick.position_m.z)); // still correcting
    assert_relative_eq!(
        every_tick.position_m.z,
        at_50_hz.position_m.z,
        max_relative = 0.02
    );
    assert_relative_eq!(
        every_tick.heading_rad,
        at_50_hz.heading_rad,
        max_relative = 0.02
    );
}

#[test]
fn an_imu_slower_than_the_loop_corrects_as_fast_as_one_read_every_tick() {
    let rolled = VehicleState {
        attitude: UnitQuaternion::from_euler_angles(0.3, 0.0, 0.0),
        ..Default::default()
    };
    // Tilt error after 5 s, and seconds until trusted, from 17° off after a dropout.
    let settling = |every: usize| {
        let mut filter = rested(1.0);
        for _ in 0..ticks(0.5) {
            filter.estimate(TICK, &SensorFrame::default());
        }
        let (mut error_deg, mut trusted_s) = (0.0, f32::INFINITY);
        for i in 1..=ticks(20.0) {
            let frame = if i % every == 0 {
                ideal_sensors(&rolled)
            } else {
                SensorFrame::default()
            };
            let state = filter.estimate(TICK, &frame);
            if i == ticks(5.0) {
                error_deg = tilt_error_deg(&state, &rolled);
            }
            if filter.health().tilt {
                trusted_s = trusted_s.min(i as f32 * DT);
            }
        }
        (error_deg, trusted_s)
    };
    let (error_deg, trusted_s) = settling(1);
    for every in [2, 5, 10] {
        let slow = settling(every);
        assert_relative_eq!(slow.0, error_deg, max_relative = 0.05);
        assert_relative_eq!(slow.1, trusted_s, max_relative = 0.05);
    }
}

#[test]
fn learns_an_accelerometer_offset_and_holds_height_under_it() {
    let truth = VehicleState::default();
    let mut frame = ideal_sensors(&truth);
    if let Some(imu) = &mut frame.imu {
        // Reads 0.2 m/s² too much upward.
        imu.specific_force_mps2.z -= 0.2;
    }
    let state = hold(&mut ComplementaryFilter::default(), &frame, 120.0);
    check!(state.position_m.z.abs() < 0.01);
    check!(state.velocity_mps.z.abs() < 0.01);
    check!(state.acceleration_mps2.z.abs() < 0.01);
}

#[test]
fn takes_out_no_more_accelerometer_offset_than_configured() {
    let mut frame = ideal_sensors(&VehicleState::default());
    if let Some(imu) = &mut frame.imu {
        imu.specific_force_mps2.z -= 0.9;
    }
    let state = hold(&mut ComplementaryFilter::default(), &frame, 120.0);
    let left_mps2 = 0.9 - DEFAULT_MAX_ACCEL_BIAS_MPS2;
    assert_relative_eq!(state.acceleration_mps2.z, left_mps2, epsilon = 1e-3);
}

#[test]
fn a_lowered_limit_cuts_what_was_learned_at_once() {
    let mut frame = ideal_sensors(&VehicleState::default());
    if let Some(imu) = &mut frame.imu {
        imu.gyro_radps.x = 0.02;
        imu.specific_force_mps2.z -= 0.2;
    }
    let mut filter = ComplementaryFilter::default();
    hold(&mut filter, &frame, 60.0);
    check!(filter.gyro_bias_radps().x > 0.015);
    let lowered = ComplementaryConfig {
        max_gyro_bias_radps: 0.0,
        max_accel_bias_mps2: 0.0,
        ..Default::default()
    };
    check!(filter.set_config(lowered).is_ok());
    check!(filter.gyro_bias_radps() == Vec3::zeros());
    check!(filter.height.accel_bias_mps2 == 0.0);
}

#[test]
fn rejects_a_config_out_of_range_and_keeps_the_last() {
    type Set = fn(&mut ComplementaryConfig);
    let rows: [(&str, Set); 15] = [
        ("accel_gain_per_s", |c| c.accel_gain_per_s = 0.0),
        ("mag_gain_per_s", |c| c.mag_gain_per_s = f32::NAN),
        ("gyro_bias_gain_per_s", |c| c.gyro_bias_gain_per_s = -0.1),
        ("max_gyro_bias_radps", |c| c.max_gyro_bias_radps = -0.1),
        ("bias_max_rate_radps", |c| c.bias_max_rate_radps = 0.0),
        ("accel_gate", |c| c.accel_gate = 1.5),
        ("declination_rad", |c| c.declination_rad = f32::INFINITY),
        ("altitude_gain_per_s", |c| c.altitude_gain_per_s = 0.0),
        ("climb_gain_per_s2", |c| c.climb_gain_per_s2 = 0.0),
        ("accel_bias_gain_per_s3", |c| {
            c.accel_bias_gain_per_s3 = -1.0
        }),
        // 2 · 1: at the edge of growing oscillation.
        ("accel_bias_gain_per_s3", |c| c.accel_bias_gain_per_s3 = 2.0),
        ("max_accel_bias_mps2", |c| c.max_accel_bias_mps2 = f32::NAN),
        ("imu_timeout_s", |c| c.imu_timeout_s = 0.0),
        ("aiding_timeout_s", |c| c.aiding_timeout_s = f32::INFINITY),
        ("accel_gate", |c| c.accel_gate = 0.0),
    ];
    let mut filter = ComplementaryFilter::default();
    for (field, set) in rows {
        let mut config = ComplementaryConfig::default();
        set(&mut config);
        let error = filter.set_config(config);
        assert!(let Err(error) = error, "{field}");
        check!(error.field == field);
        check!(*filter.config() == ComplementaryConfig::default());
    }

    let retuned = ComplementaryConfig {
        mag_gain_per_s: 0.5,
        ..Default::default()
    };
    check!(filter.set_config(retuned).is_ok());
    check!(*filter.config() == retuned);
}

#[test]
#[should_panic(expected = "invalid ComplementaryConfig: accel_gate must be in (0, 1]")]
fn construction_panics_on_an_invalid_config() {
    ComplementaryFilter::new(ComplementaryConfig {
        accel_gate: 0.0,
        ..Default::default()
    });
}

/// The helper the tests above stand on, against readings worked out by hand.
#[test]
fn ideal_sensors_read_gravity_and_the_field_in_the_body_frame() {
    let east = ideal_sensors(&VehicleState {
        attitude: UnitQuaternion::from_euler_angles(0.0, 0.0, FRAC_PI_2),
        ..Default::default()
    });
    // Nose east: north is off the left wing.
    let field_ut = east.mag.expect("reads").field_ut;
    let expected = Vec3::new(0.0, -IDEAL_FIELD_NED_UT.x, IDEAL_FIELD_NED_UT.z);
    assert_relative_eq!(field_ut, expected, epsilon = 1e-4);

    let inverted = ideal_sensors(&VehicleState {
        attitude: UnitQuaternion::from_euler_angles(PI, 0.0, 0.0),
        acceleration_mps2: Vec3::new(0.0, 0.0, 1.0),
        ..Default::default()
    });
    // Accelerating up, upside down: pushed along its own down axis.
    let force = inverted.imu.expect("reads").specific_force_mps2;
    assert_relative_eq!(force, Vec3::new(0.0, 0.0, GRAVITY + 1.0), epsilon = 1e-4);
}
