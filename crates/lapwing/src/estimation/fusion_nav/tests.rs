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
use crate::{Vec2, wrap_angle};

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

/// A barometer the gate keeps rejecting is adopted after fusion-nav's height recovery (5 s): the
/// adoption measures the height, so it is trusted again from that tick.
#[test]
fn trusts_the_height_from_the_tick_a_rejected_barometer_is_adopted() {
    let mut filter = FusionNav::default();
    let level = still_with(None);
    hold(&mut filter, &level, ALIGN_S);
    let mut jumped = level;
    if let Some(baro) = jumped.baro.as_mut() {
        baro.altitude_m += 50.0;
    }
    let mut seconds = 0.0;
    while filter.filter().diagnostics().baro_altitude.recovered == 0 {
        filter.estimate(TICK, &jumped);
        seconds += DT;
        assert!(seconds < 10.0, "never adopted");
        if (seconds - 2.0).abs() < DT / 2.0 {
            check!(!filter.health().vertical);
        }
    }
    check!(filter.health().vertical);
}

/// Without GNSS fusion-nav fuses a held position inside the predict every 0.2 s, at the cost of a
/// fuse: that tick fuses nothing more, and a fix arriving on it waits for the next.
#[test]
fn a_predict_that_held_the_position_takes_the_ticks_fuse() {
    use EstimatePart::{GnssPosition, Output, Predict};
    let held = |filter: &FusionNav| filter.filter().diagnostics().position_hold.accepted;
    let mut filter = aligned_with_nothing_waiting(1);
    let imu = level_imu_only();
    let first = held(&filter);
    let mut seconds = 0.0;
    while held(&filter) == first {
        filter.estimate(TICK, &imu);
        seconds += DT;
        assert!(seconds < 60.0, "never held");
    }
    // The next hold 0.2 s on.
    hold_on(&mut filter, &imu, 0.2 - 1.5 * DT);
    let before = held(&filter);
    let fix = SensorFrame {
        gnss: Some(gnss_fix()),
        ..imu
    };
    check!(parts_of(&mut filter, &fix) == [Predict, Output]);
    check!(held(&filter) == before + 1);
    check!(parts_of(&mut filter, &imu) == [Predict, GnssPosition, Output]);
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

/// Checks that fusion-nav's own estimate, before [`FusionNav`] withholds anything, and its
/// covariance are finite.
fn assert_own_state_finite(filter: &FusionNav, when: &str) {
    let own = filter.filter().state();
    let q = own.attitude.body_to_ned();
    let state = [q.w, q.x, q.y, q.z].into_iter();
    let mut state = state
        .chain(own.position.to_array())
        .chain(own.velocity.to_array());
    assert!(state.all(f32::is_finite), "{when}: {own:?}");
    let covariance = filter.filter().covariance().to_rows();
    let finite = covariance.as_flattened().iter().all(|p| p.is_finite());
    assert!(finite, "{when}: covariance");
}

/// Readings that contradict the estimate, at the ends of what counts as usable and past them,
/// leave fusion-nav's own state finite: a horizontal position or velocity that reads NaN is one
/// [`FusionNav`] withholds, reported unhealthy on the same tick (#1114).
#[test]
fn a_nan_position_is_a_withheld_one_reported_on_the_same_tick() {
    const CONTRADICTED_S: f32 = 10.0;
    /// The largest reading that is usable (`ImuSample::is_usable`), and one past it.
    const MOST_IMU: f32 = 1e4;
    const PAST_IMU: f32 = 1.001 * MOST_IMU;

    /// A row: what is wrong, the readings each tick, and whether the position must be lost.
    type Row = (&'static str, fn(usize, &mut SensorFrame), bool);

    /// Swings between `value` and its negative every 50 ticks: a push that never averages out
    /// one way.
    fn swing(tick: usize, value: f32) -> f32 {
        if (tick / 50).is_multiple_of(2) {
            value
        } else {
            -value
        }
    }
    fn gyro(frame: &mut SensorFrame, radps: f32) {
        if let Some(imu) = &mut frame.imu {
            imu.gyro_radps = Vec3::repeat(radps);
        }
    }
    fn force(frame: &mut SensorFrame, mps2: f32) {
        if let Some(imu) = &mut frame.imu {
            imu.specific_force_mps2 = Vec3::repeat(mps2);
        }
    }
    fn gnss(frame: &mut SensorFrame, change: impl FnOnce(&mut GnssSample)) {
        if let Some(gnss) = &mut frame.gnss {
            change(gnss);
        }
    }
    let rows: [Row; 20] = [
        // The estimate pitched 0.3 rad where the vehicle is level and still, as ground that
        // levels it in a tick leaves it. At rest the receiver sheds it, and the position holds.
        (
            "tilt the estimate alone has",
            |t, f| {
                if t < ticks(5.0) + 25
                    && let Some(imu) = &mut f.imu
                {
                    imu.gyro_radps.y = -3.0;
                }
            },
            false,
        ),
        ("most gyro", |_, f| gyro(f, MOST_IMU), true),
        ("least gyro", |_, f| gyro(f, -MOST_IMU), true),
        ("swinging gyro", |t, f| gyro(f, swing(t, MOST_IMU)), true),
        ("most force", |_, f| force(f, MOST_IMU), true),
        ("least force", |_, f| force(f, -MOST_IMU), true),
        ("swinging force", |t, f| force(f, swing(t, MOST_IMU)), true),
        ("no force", |_, f| force(f, 0.0), true),
        ("force past usable", |_, f| force(f, PAST_IMU), true),
        ("infinite force", |_, f| force(f, f32::INFINITY), true),
        ("NaN gyro", |_, f| gyro(f, f32::NAN), true),
        (
            "fastest receiver",
            |t, f| gnss(f, |g| g.velocity_ned_mps = Vec3::repeat(swing(t, 500.0))),
            true,
        ),
        (
            "receiver at the pole",
            |_, f| gnss(f, |g| g.latitude_deg = 90.0),
            true,
        ),
        (
            "receiver at the antimeridian, highest",
            |_, f| {
                gnss(f, |g| {
                    g.longitude_deg = -180.0;
                    g.height_m = 1e5;
                });
            },
            true,
        ),
        (
            "accuracies of zero",
            |_, f| {
                gnss(f, |g| {
                    g.horizontal_accuracy_m = 0.0;
                    g.vertical_accuracy_m = 0.0;
                    g.speed_accuracy_mps = 0.0;
                });
            },
            false,
        ),
        (
            "NaN receiver velocity",
            |_, f| gnss(f, |g| g.velocity_ned_mps.x = f32::NAN),
            true,
        ),
        (
            "swinging barometer",
            |t, f| {
                f.baro = Some(BaroSample {
                    altitude_m: swing(t, 1e5),
                });
            },
            false,
        ),
        (
            "strongest field",
            |t, f| {
                f.mag = Some(MagSample {
                    field_ut: Vec3::repeat(swing(t, 1e4)),
                });
            },
            false,
        ),
        (
            "no field",
            |_, f| {
                f.mag = Some(MagSample {
                    field_ut: Vec3::zeros(),
                });
            },
            false,
        ),
        (
            "everything at once",
            |t, f| {
                gyro(f, swing(t, MOST_IMU));
                force(f, swing(t, -MOST_IMU));
                gnss(f, |g| g.velocity_ned_mps = Vec3::repeat(swing(t, 500.0)));
                f.baro = Some(BaroSample {
                    altitude_m: swing(t, -1e5),
                });
            },
            true,
        ),
    ];
    let mut wrong = Vec::new();
    for (row, contradict, loses_position) in rows {
        let mut filter = FusionNav::default();
        hold(&mut filter, &still_with(None), ALIGN_S);
        let mut lost = false;
        // 5 s of good fixes, then the contradiction, then good readings again.
        let (from, until) = (ticks(5.0), ticks(5.0 + CONTRADICTED_S));
        for tick in 0..until + ticks(5.0) {
            // 5 Hz, each fix a new one.
            let fix = (tick % 50 == 0).then(|| GnssSample {
                latitude_deg: gnss_fix().latitude_deg + (tick / 50) as f64 * NOT_A_REPEAT_DEG,
                ..gnss_fix()
            });
            let mut frame = still_with(fix);
            if (from..until).contains(&tick) {
                contradict(tick, &mut frame);
            }
            let state = filter.estimate(TICK, &frame);
            let health = filter.health();
            if tick + 1 == from {
                check!(health.horizontal, "{row}: positioned before it");
            }
            lost |= !health.horizontal;

            assert_own_state_finite(&filter, &format!("{row}, tick {tick}"));

            let finite = |v: Vec2| v.iter().all(|c| c.is_finite());
            let horizontal = finite(state.position_m.xy()) && finite(state.velocity_mps.xy());
            assert!(
                horizontal || !health.horizontal,
                "{row}, tick {tick}: NaN while healthy: {state:?}"
            );
            let vertical = state.position_m.z.is_finite() && state.velocity_mps.z.is_finite();
            assert!(
                vertical || !health.vertical,
                "{row}, tick {tick}: NaN while healthy: {state:?}"
            );
        }
        if lost != loses_position {
            wrong.push(format!("{row}: lost {lost}"));
        }
    }
    check!(wrong.is_empty(), "{wrong:#?}");
}

/// A push no sensor could read, held for minutes at slow ticks, overflows fusion-nav's covariance
/// from usable readings. It refuses each step and fuse that isn't finite, so its own estimate
/// stays finite and nothing healthy reads NaN. Which push overflows turns on rounding, so the
/// test asks it of some of them, not of a given one (#1114).
#[test]
fn an_overflow_in_fusion_nav_never_reaches_the_estimate() {
    /// Just under the longest gap the filter turns through (`max_predict_dt`, 0.1 s).
    const SLOW_TICK: Duration = Duration::from_millis(90);

    let directions = [
        Vec3::new(1.0, 1.0, 1.0),
        Vec3::new(1.0, 0.4, -1.0),
        Vec3::new(1.0, 0.0, -1.0),
        Vec3::new(0.0, 0.0, 1.0),
    ];
    // In m/s², up to the largest that is usable (`ImuSample::is_usable`).
    let pushes_mps2 = [
        300.0, 1000.0, 2000.0, 3000.0, 4000.0, 5000.0, 7000.0, 9000.0, 1e4,
    ];
    let mut overflowed = 0;
    for direction in directions {
        for push_mps2 in pushes_mps2 {
            let specific_force_mps2 = direction * push_mps2;
            let mut frame = still_with(None);
            let mut filter = FusionNav::default();
            hold(&mut filter, &frame, ALIGN_S);
            filter.estimate(TICK, &still_with(Some(gnss_fix())));
            frame.imu = Some(ImuSample {
                specific_force_mps2,
                ..Default::default()
            });
            assert!(frame.imu.is_some_and(|imu| imu.is_usable()));
            for tick in 0..2500 {
                let state = filter.estimate(SLOW_TICK, &frame);
                let when = format!("{specific_force_mps2:?} m/s², tick {tick}");
                assert_own_state_finite(&filter, &when);
                let health = filter.health();
                let finite = |v: Vec2| v.iter().all(|c| c.is_finite());
                let horizontal = finite(state.position_m.xy()) && finite(state.velocity_mps.xy());
                let vertical = state.position_m.z.is_finite() && state.velocity_mps.z.is_finite();
                assert!(
                    horizontal || !health.horizontal,
                    "{when}: NaN while healthy"
                );
                assert!(vertical || !health.vertical, "{when}: NaN while healthy");
            }
            let refused = &filter.filter().diagnostics().propagation;
            overflowed += usize::from(refused.refused_state_not_finite > 0);
        }
    }
    check!(overflowed > 0, "no push overflowed: nothing was tested");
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

/// The barometer's first reading this long after the filter starts.
const BARO_LATE_S: f32 = 1.0;

/// How soon, in s, the height is trusted once the barometer reports: its first reading names
/// the reference and the next, 20 ms later, is fused; 0.5 s clears that by far.
const BARO_TRUSTED_WITHIN_S: f32 = 0.5;

#[test]
fn trusts_the_height_from_a_barometer_that_reports_after_the_start() {
    // 30 m up, turning about down at `rate_radps` until the filter starts, then still. No GNSS.
    struct Row {
        name: &'static str,
        rate_radps: f32,
    }
    let rows = [
        Row {
            name: "settled start",
            rate_radps: 0.0,
        },
        // The start reads as in motion and leaves the position unestablished, so fusion-nav
        // can't read the reference from its estimate (the board's case, #947).
        Row {
            name: "start in motion",
            rate_radps: 0.35,
        },
    ];
    for row in rows {
        let at = |heading_rad: f32, rate_radps: f32| VehicleState {
            position_m: Vec3::new(0.0, 0.0, 30.0),
            attitude: UnitQuaternion::from_euler_angles(0.0, 0.0, heading_rad),
            angular_velocity_radps: Vec3::new(0.0, 0.0, rate_radps),
            heading_rad: wrap_angle(heading_rad),
            ..Default::default()
        };
        let without_baro = |frame: SensorFrame| SensorFrame {
            baro: None,
            ..frame
        };
        let mut filter = FusionNav::default();
        let mut sensors = SensorModel::new(noise_free_without_gnss());
        let start = sensors.sample(Duration::ZERO, &at(0.0, row.rate_radps));
        filter.estimate(Duration::ZERO, &without_baro(start));
        let mut t_s = 0.0;
        while !filter.is_aligned() && t_s < 10.0 {
            t_s += DT;
            let truth = at(row.rate_radps * t_s, row.rate_radps);
            filter.estimate(TICK, &without_baro(sensors.sample(TICK, &truth)));
        }
        assert!(filter.is_aligned(), "{}: never started", row.name);
        let moved = !filter.filter().validity().vertical_position;
        check!(
            moved == (row.rate_radps > 0.0),
            "{}: start judged",
            row.name
        );

        let still = at(row.rate_radps * t_s, 0.0);
        for _ in 0..ticks(BARO_LATE_S) {
            filter.estimate(TICK, &without_baro(sensors.sample(TICK, &still)));
        }
        check!(!filter.health().vertical, "{}: no barometer yet", row.name);
        for _ in 0..ticks(BARO_TRUSTED_WITHIN_S) {
            filter.estimate(TICK, &sensors.sample(TICK, &still));
        }
        check!(
            filter.health().vertical,
            "{}: barometer reporting",
            row.name
        );
        let state = held_on(&mut filter, &mut sensors, &still, 10.0);
        check!(filter.health().vertical, "{}: 10 s on", row.name);
        check!(
            (state.position_m.z - 30.0).abs() < 0.1,
            "{}: {} m",
            row.name,
            state.position_m.z
        );
    }
}

/// Carries on from where `filter` is for `seconds` of what `sensors` read in `truth`.
fn held_on(
    filter: &mut FusionNav,
    sensors: &mut SensorModel,
    truth: &VehicleState,
    seconds: f32,
) -> VehicleState {
    let mut state = VehicleState::default();
    for _ in 0..ticks(seconds) {
        state = filter.estimate(TICK, &sensors.sample(TICK, truth));
    }
    state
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
/// estimate at the end. Each fix sits [`NOT_A_REPEAT_DEG`] north of the last, so none is a repeat.
fn still_on(gnss: GnssSample, seconds: f32) -> (EstimatorHealth, VehicleState) {
    let mut filter = FusionNav::default();
    hold(&mut filter, &still_with(None), ALIGN_S);
    let mut state = VehicleState::default();
    for tick in 0..ticks(seconds) {
        let sample = (tick % 50 == 0).then_some(GnssSample {
            latitude_deg: gnss.latitude_deg + (tick / 50) as f64 * NOT_A_REPEAT_DEG,
            ..gnss
        });
        state = filter.estimate(TICK, &still_with(sample));
    }
    (filter.health(), state)
}

/// A step in latitude, in degrees (about 0.1 mm), that keeps a fix from repeating the last one:
/// [`FusionNav`] drops an exact repeat as a stuck receiver's.
const NOT_A_REPEAT_DEG: f64 = 1e-9;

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
    let sample = GnssSample {
        latitude_deg: sample.latitude_deg + NOT_A_REPEAT_DEG,
        ..sample
    };
    filter.estimate(TICK, &still_with(Some(sample)));
    // One fuse a tick: the position on the fix's, the velocity on the next.
    filter.estimate(TICK, &still_with(None));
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
    /// 0.5 mm and 1.0 mm/s; a fix fused at its arrival rather than its measurement is up to
    /// 0.9 m off at the lap's speed.
    const NOISE_FREE_M: f32 = 0.01;
    const NOISE_FREE_MPS: f32 = 0.01;
    /// On the default receiver: the worst over seeds 0–19, a third over (#862): 6.46 m (seed
    /// 15) and 1.26 m/s (seed 7). The position is relative to the start, which the first fix
    /// placed, so it carries the receiver's error now less its error then.
    const NOISY_M: f32 = 8.6;
    const NOISY_MPS: f32 = 1.68;

    let noisy = |seed| SensorModelConfig {
        seed,
        ..Default::default()
    };
    // The worst seeds for position (15, 3) and for velocity (7).
    let rows = [
        (
            "noise-free",
            SensorModelConfig::noise_free(),
            NOISE_FREE_M,
            NOISE_FREE_MPS,
        ),
        ("seed 15", noisy(15), NOISY_M, NOISY_MPS),
        ("seed 3", noisy(3), NOISY_M, NOISY_MPS),
        ("seed 7", noisy(7), NOISY_M, NOISY_MPS),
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
///
/// The receiver is the default but for its velocity error, `velocity_error_mps`.
fn horizontal_consistency(
    seeds: core::ops::Range<u64>,
    seconds: f32,
    velocity_error_mps: f32,
) -> (f32, f32) {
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
            gnss: Some(GnssModelConfig {
                velocity_error_mps,
                ..Default::default()
            }),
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
    /// A Gaussian's share within 2σ is 95.4%. A σ off by the NEES band's square root, 0.85 to
    /// 1.22 of the error's, puts 91.0% to 98.5% within 2σ.
    const WITHIN_2_SIGMA_LOW: f32 = 0.91;
    const WITHIN_2_SIGMA_HIGH: f32 = 0.985;

    /// The receiver's velocity error `DEFAULT_GNSS_POSITION_NOISE_M` was fit on. At the
    /// default's 0.06 m/s the σ covers the error about 1.7 times over (NEES 0.36).
    // TODO(#938): re-fit the σ on the default receiver and drop this.
    const FIT_VELOCITY_ERROR_MPS: f32 = 0.4;

    let (nees, within_2_sigma) = horizontal_consistency(0..10, 300.0, FIT_VELOCITY_ERROR_MPS);
    check!((NEES_LOW..=NEES_HIGH).contains(&nees), "NEES {nees}");
    check!(
        (WITHIN_2_SIGMA_LOW..=WITHIN_2_SIGMA_HIGH).contains(&within_2_sigma),
        "within 2σ {within_2_sigma}"
    );
}

/// When [`figure_eight_through`]'s fault starts and ends, in s.
const FAULT_START_S: f32 = 30.0;
const FAULT_END_S: f32 = 45.0;

/// ArduPilot's waypoint radius (`AC_WPNav`, `WPNAV_RADIUS_M`, 2 m): a position further off
/// than it while healthy flies the copter off its waypoint unflagged.
const WPNAV_RADIUS_M: f32 = 2.0;

/// A figure-eight on noise-free IMU, barometer, and magnetometer, and `gnss` with `fault` from
/// `FAULT_START_S` until `end_s`, flown 5 s past it: when the horizontal health first went and
/// came back, and the worst horizontal error while it was healthy.
fn figure_eight_through(
    gnss: GnssModelConfig,
    fault: GnssFaultKind,
    end_s: f32,
) -> (Option<f32>, Option<f32>, f32) {
    figure_eight_through_until(gnss, fault, end_s, end_s + 5.0)
}

/// [`figure_eight_through`], flown until `seconds`.
fn figure_eight_through_until(
    gnss: GnssModelConfig,
    fault: GnssFaultKind,
    end_s: f32,
    seconds: f32,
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
    fly_figure_eight_on(sensors, seconds, |t_s, filter, state, truth| {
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
    /// measured 1.55 s, as the velocity's uncertainty passes its bar first on a figure-eight.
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
    // (what, receiver, fault, its end, flagged): a fix lost, stuck on one solution (dropped as
    // a repeat, so lost), or reporting past the gate (0.12 m/s by 5 is 0.6 m/s, past the
    // 0.5 m/s), is flagged; one within the gate (by 1.2: 0.32 m, 0.56 m, 0.14 m/s against 3 m,
    // 5 m, 0.5 m/s), a jump the innovation gate rejects for 1 s, and a receiver stuck for 1 s
    // aren't.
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
            "stuck (#812)",
            noise_free,
            GnssFaultKind::Stuck,
            FAULT_END_S,
            true,
        ),
        (
            "a 50 m jump for 1 s",
            noise_free,
            jump,
            FAULT_START_S + 1.0,
            false,
        ),
        (
            "stuck for 1 s",
            noise_free,
            GnssFaultKind::Stuck,
            FAULT_START_S + 1.0,
            false,
        ),
    ];
    for (what, gnss, fault, end_s, flagged) in rows {
        let (lost_s, back_s, worst_m) = figure_eight_through(gnss, fault, end_s);
        let row = format!("{what}: lost {lost_s:?}, back {back_s:?}, worst {worst_m:.2} m");
        if gnss == noise_free {
            // The receiver is right but for the fault, so what is left is the filter's error:
            // a stuck receiver dragged it 74 m before it was dropped as a repeat (#812).
            check!(worst_m < THROUGH_A_JUMP_M, "{row}");
        }
        if !flagged {
            check!(lost_s.is_none(), "{row}");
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
fn distrusts_a_fix_the_gate_keeps_rejecting_before_it_moves_the_estimate() {
    /// Latest the health may go after the fault starts, in s: the rejection timeout, counted
    /// from the last fix accepted, so at most it; and the fix's lag and a tick.
    const LOST_WITHIN_S: f32 = DEFAULT_GNSS_REJECTION_TIMEOUT_S + 0.2;

    let jump = |north_m| GnssFaultKind::Jump {
        offset_ned_m: Vec3::new(north_m, 0.0, 0.0),
    };
    let retrust_s = DEFAULT_GNSS_RETRUST_S;
    let recovery_s = FusionNavConfig::default()
        .filter
        .recovery
        .gnss_position
        .map_or(f32::NAN, |after| after.as_secs());
    // (what, fault, its end, when the health may come back). A 3 s jump is rejected throughout,
    // so the health is back once the retrust time has passed without a rejection. A 15 s jump
    // is adopted 7 s after the last fix accepted, so the estimate then sits on the jumped
    // receiver; when the jump ends the receiver is rejected again, and adopted again, and the
    // health is back the retrust time after that, with the estimate on the truth.
    let rows = [
        ("a 50 m jump for 15 s", jump(50.0), FAULT_END_S, recovery_s),
        ("a 12 m jump for 15 s", jump(12.0), FAULT_END_S, recovery_s),
        ("a 50 m jump for 3 s", jump(50.0), FAULT_START_S + 3.0, 0.0),
    ];
    for (what, fault, end_s, readopted_within_s) in rows {
        let (lost_s, back_s, worst_m) = figure_eight_through_until(
            GnssModelConfig::noise_free(),
            fault,
            end_s,
            end_s + readopted_within_s + retrust_s + 2.0,
        );
        let row = format!("{what}: lost {lost_s:?}, back {back_s:?}, worst {worst_m:.2} m");
        check!(
            lost_s.is_some_and(|s| s > FAULT_START_S && s <= FAULT_START_S + LOST_WITHIN_S),
            "{row}"
        );
        // Measured 0.00 m: the flag comes before any adoption moves the estimate.
        check!(worst_m < WPNAV_RADIUS_M, "{row}");
        check!(
            back_s.is_some_and(
                |s| s >= end_s + retrust_s && s <= end_s + readopted_within_s + retrust_s + 0.2
            ),
            "{row}"
        );
    }
}

/// Aligned at rest, then each of `fixes` 50 ticks (0.2 s) apart: whether the gate judged the
/// last, accepted or rejected.
fn judges_the_last_of(fixes: &[Option<GnssSample>]) -> bool {
    let mut filter = FusionNav::default();
    hold(&mut filter, &still_with(None), ALIGN_S);
    let judged = |filter: &FusionNav| {
        let position = &filter.filter().diagnostics().gnss_position;
        position.accepted + position.rejected
    };
    let mut before = 0;
    for &fix in fixes {
        before = judged(&filter);
        filter.estimate(TICK, &still_with(fix));
        hold_on(&mut filter, &still_with(None), 0.2 - DT);
    }
    judged(&filter) > before
}

#[test]
fn drops_a_solution_that_repeats_the_last() {
    let first = gnss_fix();
    let moving = GnssSample {
        velocity_ned_mps: Vec3::new(3.0, -1.0, 0.5),
        ..first
    };
    let unusable = GnssSample {
        latitude_deg: f64::NAN,
        ..first
    };
    let poor = GnssSample {
        horizontal_accuracy_m: 10.0,
        latitude_deg: first.latitude_deg + 1e-5,
        ..first
    };
    let negative_zero = GnssSample {
        velocity_ned_mps: Vec3::new(-0.0, -0.0, -0.0),
        ..first
    };
    let changed = |change: fn(&mut GnssSample)| {
        let mut fix = first;
        change(&mut fix);
        fix
    };
    // (what, the fixes, the last fused): an exact repeat is a stuck receiver's, whatever came
    // between; a change in any one field, however small, is a new solution.
    let rows = [
        ("the first", vec![Some(first)], true),
        ("an exact repeat", vec![Some(first), Some(first)], false),
        ("a repeat at speed", vec![Some(moving), Some(moving)], false),
        (
            "-0 velocity after 0",
            vec![Some(first), Some(negative_zero)],
            false,
        ),
        (
            "a repeat after a gap",
            vec![Some(first), None, None, None, Some(first)],
            false,
        ),
        (
            "a repeat after a fix the quality gate refused",
            vec![Some(first), Some(poor), Some(first)],
            false,
        ),
        (
            "a repeat after an unusable fix",
            vec![Some(first), Some(unusable), Some(first)],
            false,
        ),
        (
            "latitude a bit apart",
            vec![
                Some(first),
                Some(changed(|fix| fix.latitude_deg = fix.latitude_deg.next_up())),
            ],
            true,
        ),
        (
            "longitude a bit apart",
            vec![
                Some(first),
                Some(changed(|fix| {
                    fix.longitude_deg = fix.longitude_deg.next_down()
                })),
            ],
            true,
        ),
        (
            "height a bit apart",
            vec![
                Some(first),
                Some(changed(|fix| fix.height_m = fix.height_m.next_up())),
            ],
            true,
        ),
        (
            "east velocity apart",
            vec![
                Some(first),
                Some(changed(|fix| fix.velocity_ned_mps.y = 0.001)),
            ],
            true,
        ),
        (
            "only the accuracy apart",
            vec![
                Some(first),
                Some(changed(|fix| fix.horizontal_accuracy_m = 0.5)),
            ],
            false,
        ),
        (
            "the one before last again",
            vec![Some(first), Some(moving), Some(first)],
            true,
        ),
    ];
    for (what, fixes, fused) in rows {
        check!(judges_the_last_of(&fixes) == fused, "{what}");
    }
}

/// Aligned at rest on fixes 0.2 s apart, then `seconds` of `fix` (the n-th
/// [`NOT_A_REPEAT_DEG`] north of the start, so none repeats) and then good fixes again, each
/// tick's time from the fault's start and horizontal health.
fn still_through(fault: GnssSample, fault_s: f32, after_s: f32) -> Vec<(f32, bool)> {
    still_on_script(fault_s + after_s, |t_s| {
        let fix = if t_s < fault_s { fault } else { gnss_fix() };
        (true, fix, false)
    })
}

/// What one tick of [`still_on_script`] gives: whether the IMU reports, the fix to send (each
/// 0.2 s), and whether to send it unchanged rather than [`NOT_A_REPEAT_DEG`] on from the last.
type ScriptTick = (bool, GnssSample, bool);

/// Aligned at rest on good fixes 0.2 s apart for 5 s, then `seconds` of what `script` says at
/// each time from then: each tick's time and horizontal health.
fn still_on_script(seconds: f32, script: impl Fn(f32) -> ScriptTick) -> Vec<(f32, bool)> {
    let mut filter = FusionNav::default();
    hold(&mut filter, &still_with(None), ALIGN_S);
    let before_s = 5.0;
    let mut health = Vec::new();
    for tick in 0..ticks(before_s + seconds) {
        let t_s = tick as f32 * DT - before_s;
        let (imu, base, repeat) = if t_s < 0.0 {
            (true, gnss_fix(), false)
        } else {
            script(t_s)
        };
        let step = if repeat { 0 } else { tick / 50 };
        let fix = (tick % 50 == 0).then_some(GnssSample {
            latitude_deg: base.latitude_deg + step as f64 * NOT_A_REPEAT_DEG,
            ..base
        });
        let frame = SensorFrame {
            imu: still_with(None).imu.filter(|_| imu),
            ..still_with(fix)
        };
        filter.estimate(TICK, &frame);
        health.push((t_s, filter.health().horizontal));
    }
    health
}

/// When the health first went at or after 0 s, and when it came back after that.
fn lost_and_back(health: &[(f32, bool)]) -> (Option<f32>, Option<f32>) {
    let lost_s = health
        .iter()
        .find(|(t_s, healthy)| *t_s >= 0.0 && !healthy)
        .map(|(t_s, _)| *t_s);
    let back_s = lost_s.and_then(|lost_s| {
        health
            .iter()
            .find(|(t_s, healthy)| *t_s > lost_s && *healthy)
            .map(|(t_s, _)| *t_s)
    });
    (lost_s, back_s)
}

#[test]
fn distrusts_gnss_once_rejected_past_the_timeout_and_trusts_it_after_the_retrust_time() {
    let timeout_s = DEFAULT_GNSS_REJECTION_TIMEOUT_S;
    let retrust_s = DEFAULT_GNSS_RETRUST_S;
    let good = gnss_fix();
    // 50 m/s north while still: the velocity alone is rejected, the position agrees.
    let fast = GnssSample {
        velocity_ned_mps: Vec3::new(50.0, 0.0, 0.0),
        ..good
    };
    // 0.001° north, 111 m: the position alone is rejected.
    let jumped = GnssSample {
        latitude_deg: good.latitude_deg + 0.001,
        ..good
    };
    // A velocity left unfused goes invalid once its uncertainty passes its bar (1 m/s), 1.35 s
    // after the fault starts here, ahead of the timeout; a position rejected keeps its
    // validity, and the timeout flags it.
    let velocity_lost_from_s = 1.0;
    let position_lost_from_s = timeout_s - 0.2;
    // (what, fault, how long, flagged from, re-adopted after the fault ends): rejected for
    // under the timeout and under the velocity's bar keeps the health; past it the health goes,
    // and is back the retrust time after the last rejection, where the filter's validity alone
    // would be back at the first fix accepted. A jump lasting past fusion-nav's 7 s recovery is
    // adopted, and when it ends the true fix is adopted 7 s later: back the retrust time after
    // that.
    let rows = [
        ("velocity for 1 s", fast, 1.0, None, 0.0),
        ("position for 1.5 s", jumped, 1.5, None, 0.0),
        (
            "velocity for 3 s",
            fast,
            3.0,
            Some(velocity_lost_from_s),
            0.0,
        ),
        (
            "position for 3 s",
            jumped,
            3.0,
            Some(position_lost_from_s),
            0.0,
        ),
        (
            "position for 12 s",
            jumped,
            12.0,
            Some(position_lost_from_s),
            7.0,
        ),
    ];
    for (what, fault, fault_s, lost_from_s, readopted_s) in rows {
        let health = still_through(fault, fault_s, readopted_s + retrust_s + 1.0);
        let (lost_s, back_s) = lost_and_back(&health);
        let row = format!("{what}: lost {lost_s:?}, back {back_s:?}");
        let Some(lost_from_s) = lost_from_s else {
            check!(lost_s.is_none(), "{row}");
            continue;
        };
        // The timeout counts from the last fix accepted, up to 0.2 s before the fault.
        check!(
            lost_s.is_some_and(|s| s > lost_from_s && s <= timeout_s + 0.01),
            "{row}"
        );
        // Within a fix's interval (0.2 s) and a tick either side: the last rejection comes at
        // the fault's end, or the re-adoption 7 s after the last fix accepted before it.
        let back_from_s = fault_s + readopted_s + retrust_s;
        check!(
            back_s.is_some_and(|s| s >= back_from_s - 0.21 && s <= back_from_s + 0.21),
            "{row}"
        );
    }
}

#[test]
fn distrusts_on_whichever_of_position_and_velocity_has_been_rejected_longer() {
    let good = gnss_fix();
    let jumped = GnssSample {
        latitude_deg: good.latitude_deg + 0.001,
        ..good
    };
    let jumped_and_fast = GnssSample {
        velocity_ned_mps: Vec3::new(50.0, 0.0, 0.0),
        ..jumped
    };
    // The position rejected from 0 s, the velocity too from 1.6 s: the position's 2 s runs out
    // first, while the velocity has been rejected 0.4 s and is still valid (its bar is 1.35 s
    // out).
    let health = still_on_script(4.0, |t_s| {
        let fix = if t_s < 1.6 { jumped } else { jumped_and_fast };
        (true, fix, false)
    });
    let (lost_s, _) = lost_and_back(&health);
    check!(
        lost_s.is_some_and(|s| s <= DEFAULT_GNSS_REJECTION_TIMEOUT_S + 0.01),
        "lost {lost_s:?}"
    );
}

#[test]
fn distrusts_gnss_whose_velocity_was_never_accepted() {
    // The first fix after a static start places the origin, and its velocity, 50 m/s while
    // still, is rejected: never accepted, so rejected for as long as the filter has run.
    let mut filter = FusionNav::default();
    hold(&mut filter, &still_with(None), ALIGN_S);
    let fast = GnssSample {
        velocity_ned_mps: Vec3::new(50.0, 0.0, 0.0),
        ..gnss_fix()
    };
    filter.estimate(TICK, &still_with(Some(fast)));
    // One fuse a tick: the position on the fix's, the velocity on the next.
    filter.estimate(TICK, &still_with(None));
    let velocity = &filter.filter().diagnostics().gnss_velocity;
    check!(velocity.accepted == 0 && velocity.consecutive_rejections == 1);
    check!(filter.gnss_rejecting_for_s() == Some(f32::INFINITY));
    check!(!filter.health().horizontal);
}

#[test]
fn keeps_its_gnss_verdicts_through_an_imu_restart() {
    let good = gnss_fix();
    let jumped = GnssSample {
        latitude_deg: good.latitude_deg + 0.001,
        ..good
    };
    let imu_back_s = 3.0;
    let imu_silent = |t_s: f32| (2.5..imu_back_s).contains(&t_s);
    let retrust_s = DEFAULT_GNSS_RETRUST_S;
    // (what, the receiver's fixes, sent unchanged): a jump the gate has flagged (by 2 s), and a
    // receiver stuck on one solution (its repeats dropped). The restart adopts the next fix
    // fused: the jumped one, which is trusted only once the retrust time has passed since;
    // a stuck receiver's next solution is a repeat, and is dropped.
    for (what, fix, repeat) in [("a jump", jumped, false), ("a stuck receiver", good, true)] {
        let health = still_on_script(imu_back_s + retrust_s + 1.0, |t_s| {
            (!imu_silent(t_s), fix, repeat)
        });
        let healthy_after_restart = health
            .iter()
            .find(|(t_s, healthy)| *t_s >= imu_back_s && *healthy)
            .map(|(t_s, _)| *t_s - imu_back_s);
        let row = format!("{what}: healthy {healthy_after_restart:?} s after the IMU came back");
        let flagged = health.iter().any(|(t_s, healthy)| *t_s < 2.5 && !healthy);
        check!(flagged, "{row}");
        if repeat {
            check!(healthy_after_restart.is_none(), "{row}");
            check!(!repeat_judged_after_restart(), "{row}");
        } else {
            check!(
                healthy_after_restart.is_some_and(|s| s > retrust_s - 0.5 && s < retrust_s + 0.5),
                "{row}"
            );
        }
    }
}

/// Aligned at rest on a fix, the IMU silent past its timeout, then the same fix again 0.5 s
/// after the IMU is back: whether the filter judged it, accepted or rejected.
fn repeat_judged_after_restart() -> bool {
    let mut filter = FusionNav::default();
    hold(&mut filter, &still_with(None), ALIGN_S);
    filter.estimate(TICK, &still_with(Some(gnss_fix())));
    let silent = SensorFrame {
        imu: None,
        ..still_with(None)
    };
    hold_on(&mut filter, &silent, 2.0 * DEFAULT_IMU_TIMEOUT_S);
    // Past the fix's 0.1 s age: one measured before the restart is outside the filter's history.
    hold_on(&mut filter, &still_with(None), 0.5);
    let judged = |filter: &FusionNav| {
        let position = &filter.filter().diagnostics().gnss_position;
        position.accepted + position.rejected
    };
    let before = judged(&filter);
    filter.estimate(TICK, &still_with(Some(gnss_fix())));
    judged(&filter) > before
}

/// A GNSS height adoption's scene: [`altitude_carries_on_through_a_gnss_height_adoption`]'s
/// rows and [`names_the_reference_from_the_barometer_on_a_restart_between_references`].
#[derive(Clone, Copy)]
struct AdoptionScene {
    seed: u64,
    hz: u32,
    seconds: f32,
    /// The receiver's height 10 m low from 30 s to 50 s: the gate rejects it, and fusion-nav
    /// adopts it about 5 s later (34.82 s on seed 16 at 250 Hz).
    height_jump: bool,
    /// Climbing at 3 m/s from 7 s on (ramped in over 2 s from 5 s).
    climb: bool,
    /// When the barometer is silent, in s.
    baro_silent_s: Option<(f32, f32)>,
    /// When the IMU is silent, in s.
    imu_silent_s: Option<(f32, f32)>,
}

/// The height jump's first adoption, 34.82 s on seed 16 at 250 Hz, inside this silence: the
/// next barometer reading, which reads a new reference, comes 0.78 s after it.
const BARO_SILENT_ACROSS_ADOPTION_S: (f32, f32) = (34.4, 35.6);

impl AdoptionScene {
    fn truth(&self, t_s: f32) -> VehicleState {
        const CLIMB_MPS: f32 = 3.0;
        const RAMP_START_S: f32 = 5.0;
        const RAMP_S: f32 = 2.0;
        let mut truth = figure_eight(t_s);
        if !self.climb {
            return truth;
        }
        let ramping_s = (t_s - RAMP_START_S).clamp(0.0, RAMP_S);
        let ramp_accel_mps2 = CLIMB_MPS / RAMP_S;
        let ramped_m = 0.5 * ramp_accel_mps2 * ramping_s * ramping_s;
        let climbed_m = ramped_m + CLIMB_MPS * (t_s - RAMP_START_S - RAMP_S).max(0.0);
        let ramping = (RAMP_START_S..RAMP_START_S + RAMP_S).contains(&t_s);
        truth.position_m.z += climbed_m;
        truth.velocity_mps.z += ramp_accel_mps2 * ramping_s;
        truth.acceleration_mps2.z += if ramping { ramp_accel_mps2 } else { 0.0 };
        truth
    }

    fn sensors(&self) -> SensorModelConfig {
        let faults = if self.height_jump {
            GnssFaults::NONE.with(GnssFault {
                start: Duration::from_secs_f32(30.0),
                end: Duration::from_secs_f32(50.0),
                kind: GnssFaultKind::Jump {
                    offset_ned_m: Vec3::new(0.0, 0.0, 10.0),
                },
            })
        } else {
            GnssFaults::NONE
        };
        SensorModelConfig {
            seed: self.seed,
            gnss: Some(GnssModelConfig {
                faults,
                ..Default::default()
            }),
            ..Default::default()
        }
    }

    /// Every tick: the time, the filter, the estimate, the truth, and the frame read.
    fn fly(
        &self,
        mut each: impl FnMut(f32, &FusionNav, &VehicleState, &VehicleState, &SensorFrame),
    ) {
        let within = |span: Option<(f32, f32)>, t_s: f32| {
            span.is_some_and(|(from, to)| (from..to).contains(&t_s))
        };
        let tick = Duration::from_micros(1_000_000 / u64::from(self.hz));
        let mut filter = FusionNav::default();
        let mut sensors = SensorModel::new(self.sensors());
        let n_ticks = (self.seconds * self.hz as f32).round() as u32;
        for n in 0..=n_ticks {
            let t_s = n as f32 / self.hz as f32;
            let truth = self.truth(t_s);
            let dt = if n == 0 { Duration::ZERO } else { tick };
            let mut frame = sensors.sample(dt, &truth);
            if within(self.baro_silent_s, t_s) {
                frame.baro = None;
            }
            if within(self.imu_silent_s, t_s) {
                frame.imu = None;
            }
            let state = filter.estimate(dt, &frame);
            each(t_s, &filter, &state, &truth, &frame);
        }
    }
}

#[test]
fn altitude_carries_on_through_a_gnss_height_adoption() {
    /// Worst altitude error from a GNSS height adoption until 0.1 s after the barometer reads
    /// the new reference, in m: measured 0.17 m on these rows, and 0.29 m over seeds 0–19 at
    /// 250 and 500 Hz (#951), so half again over that. On the silent climb an altitude held at
    /// its last value instead is 2.7 m off, and the barometer's latest reading 4.2 m (#951).
    const THROUGH_ADOPTION_M: f32 = 0.45;
    /// How long past the last tick without a reference the error still counts as the
    /// adoption's, in s.
    const AFTER_S: f32 = 0.1;

    let figure_eight = AdoptionScene {
        seed: 16,
        hz: 250,
        seconds: FIGURE_EIGHT_SETTLED_S + 60.0,
        height_jump: false,
        climb: false,
        baro_silent_s: None,
        imu_silent_s: None,
    };
    let height_jump = AdoptionScene {
        seconds: 60.0,
        height_jump: true,
        ..figure_eight
    };
    let rows = [
        // The default sensors' own adoption, at 69.62 s.
        ("figure-eight, 250 Hz", figure_eight),
        (
            "figure-eight, 500 Hz",
            AdoptionScene {
                hz: 500,
                ..figure_eight
            },
        ),
        ("height jump", height_jump),
        // The reference goes 0.78 s unread, and the height moves 2.3 m meanwhile.
        (
            "climbing, height jump, barometer silent",
            AdoptionScene {
                climb: true,
                baro_silent_s: Some(BARO_SILENT_ACROSS_ADOPTION_S),
                ..height_jump
            },
        ),
    ];
    for (name, scene) in rows {
        let mut nan_while_healthy = 0;
        let mut unreferenced_ticks = 0;
        let mut adoption_until_s = f32::NEG_INFINITY;
        let mut worst_m: f32 = 0.0;
        let mut adoptions = 0;
        scene.fly(|t_s, filter, state, truth, _| {
            adoptions = filter.filter().diagnostics().gnss_height.recovered;
            if t_s < FIGURE_EIGHT_SETTLED_S {
                return;
            }
            if !state.position_m.z.is_finite() && filter.health().vertical {
                nan_while_healthy += 1;
            }
            if filter.filter().baro_reference().is_none() {
                unreferenced_ticks += 1;
                adoption_until_s = t_s + AFTER_S;
            }
            if t_s <= adoption_until_s {
                worst_m = worst_m.max((state.position_m.z - truth.position_m.z).abs());
            }
        });
        check!(adoptions > 0, "{name}: no height adopted");
        check!(
            unreferenced_ticks > 0,
            "{name}: the reference never dropped"
        );
        check!(nan_while_healthy == 0, "{name}");
        check!(worst_m < THROUGH_ADOPTION_M, "{name}: {worst_m} m");
    }
}

#[test]
fn names_the_reference_from_the_barometer_on_a_restart_between_references() {
    // The IMU silent past its timeout after the adoption (34.82 s), while the barometer is too:
    // the restart zeroes the position, so the height carried over the adoption is gone, and
    // the altitude is the barometer's latest reading, about 0.8 s old.
    const IMU_SILENT_S: (f32, f32) = (35.0, 35.0 + 2.0 * DEFAULT_IMU_TIMEOUT_S);
    let scene = AdoptionScene {
        seed: 16,
        hz: 250,
        seconds: IMU_SILENT_S.1 + 0.1,
        height_jump: true,
        climb: true,
        baro_silent_s: Some(BARO_SILENT_ACROSS_ADOPTION_S),
        imu_silent_s: Some(IMU_SILENT_S),
    };
    let mut latest_baro_m = f32::NAN;
    let mut unreferenced_at_cut = false;
    let mut restarted_m = None;
    scene.fly(|t_s, filter, state, _, frame| {
        if let Some(baro) = frame.baro {
            latest_baro_m = baro.altitude_m;
        }
        if t_s < IMU_SILENT_S.0 {
            unreferenced_at_cut = filter.filter().baro_reference().is_none();
        }
        if t_s >= IMU_SILENT_S.1 && restarted_m.is_none() {
            restarted_m = Some(state.position_m.z);
        }
    });
    assert!(
        unreferenced_at_cut,
        "the reference was read before the IMU stopped"
    );
    let restarted_m = restarted_m.unwrap_or(f32::NAN);
    check!(
        (restarted_m - latest_baro_m).abs() < 0.01,
        "{restarted_m} m, the barometer read {latest_baro_m} m"
    );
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
        (
            FusionNavConfig {
                gnss_rejection_timeout_s: 0.0,
                ..default
            },
            "gnss_rejection_timeout_s",
        ),
        (
            FusionNavConfig {
                gnss_rejection_timeout_s: f32::NAN,
                ..default
            },
            "gnss_rejection_timeout_s",
        ),
        (
            FusionNavConfig {
                gnss_rejection_timeout_s: f32::INFINITY,
                ..default
            },
            "gnss_rejection_timeout_s",
        ),
        (
            FusionNavConfig {
                gnss_rejection_timeout_s: 7.0, // the filter's GNSS recovery: adopted before it flags
                ..default
            },
            "gnss_rejection_timeout_s",
        ),
        (
            FusionNavConfig {
                gnss_rejection_timeout_s: 7.0,
                filter: without_gnss_recovery(true, false),
                ..default
            },
            "gnss_rejection_timeout_s",
        ),
        (
            FusionNavConfig {
                gnss_rejection_timeout_s: 7.0,
                filter: without_gnss_recovery(false, true),
                ..default
            },
            "gnss_rejection_timeout_s",
        ),
        (
            FusionNavConfig {
                gnss_retrust_s: -0.1,
                ..default
            },
            "gnss_retrust_s",
        ),
        (
            FusionNavConfig {
                gnss_retrust_s: f32::NAN,
                ..default
            },
            "gnss_retrust_s",
        ),
        (
            FusionNavConfig {
                gnss_retrust_s: f32::INFINITY,
                ..default
            },
            "gnss_retrust_s",
        ),
        (
            FusionNavConfig {
                max_fuses_per_tick: 0,
                ..default
            },
            "max_fuses_per_tick",
        ),
    ] {
        check!(config.validate().map_err(|e| e.field) == Err(field));
    }
    check!(default.validate().is_ok());
    // On the limits: the timeout just under the recovery, past it with recovery off, no
    // retrust wait, one fuse a tick.
    for config in [
        FusionNavConfig {
            gnss_rejection_timeout_s: 6.9,
            ..default
        },
        FusionNavConfig {
            gnss_rejection_timeout_s: 100.0,
            filter: without_gnss_recovery(true, true),
            ..default
        },
        FusionNavConfig {
            gnss_retrust_s: 0.0,
            ..default
        },
        FusionNavConfig {
            max_fuses_per_tick: 1,
            ..default
        },
    ] {
        check!(config.validate().is_ok(), "{config:?}");
    }
}

/// The default filter, its GNSS position's or velocity's recovery turned off.
fn without_gnss_recovery(position: bool, velocity: bool) -> Config {
    let mut filter = FusionNavConfig::default().filter;
    if position {
        filter.recovery.gnss_position = None;
    }
    if velocity {
        filter.recovery.gnss_velocity = None;
    }
    filter
}

#[test]
#[should_panic(expected = "invalid FusionNavConfig")]
fn panics_on_an_invalid_config() {
    FusionNav::new(FusionNavConfig {
        baro_noise_m: -1.0,
        ..Default::default()
    });
}

#[test]
fn gnss_trust_follows_the_rejections_with_hysteresis() {
    let config = FusionNavConfig::default();
    let timeout_s = config.gnss_rejection_timeout_s;
    let retrust_s = config.gnss_retrust_s;
    let tick_s = DT;
    // (what, trusted, clean s, retrust s, dt, rejecting for s; trusted after, clean s after).
    let rows = [
        (
            "never rejected",
            true,
            0.0,
            retrust_s,
            tick_s,
            None,
            true,
            tick_s,
        ),
        (
            "rejecting under the timeout",
            true,
            5.0,
            retrust_s,
            tick_s,
            Some(timeout_s - 0.05),
            true,
            0.0,
        ),
        (
            "rejecting for exactly the timeout",
            true,
            5.0,
            retrust_s,
            tick_s,
            Some(timeout_s),
            true,
            0.0,
        ),
        (
            "rejecting past it",
            true,
            5.0,
            retrust_s,
            tick_s,
            Some(timeout_s + 0.05),
            false,
            0.0,
        ),
        (
            "rejecting from the start",
            true,
            0.0,
            retrust_s,
            tick_s,
            Some(0.0),
            true,
            0.0,
        ),
        (
            "never accepted",
            true,
            5.0,
            retrust_s,
            tick_s,
            Some(f32::INFINITY),
            false,
            0.0,
        ),
        (
            "a rejection of unknown length, trusted",
            true,
            5.0,
            retrust_s,
            tick_s,
            Some(f32::NAN),
            true,
            0.0,
        ),
        (
            "a rejection of unknown length, distrusted",
            false,
            9.0,
            retrust_s,
            tick_s,
            Some(f32::NAN),
            false,
            0.0,
        ),
        (
            "clean, short of the retrust time",
            false,
            retrust_s - 0.15,
            retrust_s,
            0.1,
            None,
            false,
            retrust_s - 0.05,
        ),
        (
            "clean, past it",
            false,
            retrust_s - 0.05,
            retrust_s,
            0.1,
            None,
            true,
            retrust_s + 0.05,
        ),
        (
            "exactly the retrust time",
            false,
            retrust_s,
            retrust_s,
            0.0,
            None,
            true,
            retrust_s,
        ),
        (
            "a rejection restarts the clock",
            false,
            retrust_s - 0.05,
            retrust_s,
            0.1,
            Some(0.5),
            false,
            0.0,
        ),
        (
            "still rejected",
            false,
            0.0,
            retrust_s,
            tick_s,
            Some(timeout_s + 3.0),
            false,
            0.0,
        ),
        (
            "a dt of 0",
            false,
            retrust_s - 0.05,
            retrust_s,
            0.0,
            None,
            false,
            retrust_s - 0.05,
        ),
        (
            "a long dt",
            false,
            0.0,
            retrust_s,
            1000.0,
            None,
            true,
            1000.0,
        ),
        (
            "no retrust wait",
            false,
            0.0,
            0.0,
            tick_s,
            None,
            true,
            tick_s,
        ),
    ];
    for (what, trusted, clean_s, retrust_s, dt_s, rejecting_for_s, trusted_after, clean_after_s) in
        rows
    {
        let config = FusionNavConfig {
            gnss_retrust_s: retrust_s,
            ..config
        };
        let mut trust = GnssTrust { trusted, clean_s };
        trust.update(dt_s, rejecting_for_s, &config);
        check!(trust.trusted == trusted_after, "{what}");
        assert_relative_eq!(trust.clean_s, clean_after_s, max_relative = 1e-5);
    }
}

/// The parts `filter` reports for one tick of `frame`.
fn parts_of(filter: &mut FusionNav, frame: &SensorFrame) -> Vec<EstimatePart> {
    let mut parts = Vec::new();
    filter.estimate_with(TICK, frame, &mut |part| parts.push(part));
    parts
}

/// A filter aligned at rest on `max_fuses_per_tick`, with no reading left waiting.
fn aligned_with_nothing_waiting(max_fuses_per_tick: u8) -> FusionNav {
    let mut filter = FusionNav::new(FusionNavConfig {
        max_fuses_per_tick,
        ..Default::default()
    });
    hold(&mut filter, &still_with(None), ALIGN_S);
    hold_on(&mut filter, &level_imu_only(), 4.0 * DT);
    assert!(filter.pending.slots.iter().all(Option::is_none));
    filter
}

#[test]
fn laps_each_part_that_runs_in_update_order() {
    use EstimatePart::{Baro, GnssPosition, GnssVelocity, Mag, Output, Predict};
    let all = still_with(Some(gnss_fix()));
    let failing_gate = GnssSample {
        satellites: 0,
        ..gnss_fix()
    };
    const ROOM_FOR_ALL: u8 = 4;
    // (what, fuses a tick, the tick's readings, the parts reported), on a filter aligned at
    // rest. The fix was measured its age ago, before the barometer and magnetometer.
    let rows = [
        (
            "every sensor, one fuse a tick",
            DEFAULT_MAX_FUSES_PER_TICK,
            all,
            vec![Predict, GnssPosition, Output],
        ),
        (
            "every sensor, room for all",
            ROOM_FOR_ALL,
            all,
            vec![Predict, GnssPosition, GnssVelocity, Baro, Mag, Output],
        ),
        (
            "IMU alone",
            ROOM_FOR_ALL,
            level_imu_only(),
            vec![Predict, Output],
        ),
        (
            "IMU and barometer",
            ROOM_FOR_ALL,
            SensorFrame {
                mag: None,
                ..still_with(None)
            },
            vec![Predict, Baro, Output],
        ),
        (
            "IMU and magnetometer",
            ROOM_FOR_ALL,
            SensorFrame {
                baro: None,
                ..still_with(None)
            },
            vec![Predict, Mag, Output],
        ),
        (
            "GNSS alone",
            ROOM_FOR_ALL,
            SensorFrame {
                gnss: Some(gnss_fix()),
                ..SensorFrame::default()
            },
            vec![GnssPosition, GnssVelocity, Output],
        ),
        (
            "a fix the gate refuses",
            ROOM_FOR_ALL,
            SensorFrame {
                gnss: Some(failing_gate),
                ..all
            },
            vec![Predict, Baro, Mag, Output],
        ),
        (
            "nothing",
            ROOM_FOR_ALL,
            SensorFrame::default(),
            vec![Output],
        ),
    ];
    for (what, max_fuses_per_tick, frame, expected) in rows {
        let mut filter = aligned_with_nothing_waiting(max_fuses_per_tick);
        check!(parts_of(&mut filter, &frame) == expected, "{what}");
    }
}

#[test]
fn fuses_the_longest_waiting_readings_up_to_the_limit_each_tick() {
    use EstimatePart::{Baro, GnssPosition, GnssVelocity, Mag, Output, Predict};
    let all = still_with(Some(gnss_fix()));
    let imu = level_imu_only();
    let baro_and_mag = still_with(None);
    // (what, fuses a tick, each tick's readings, the parts each reports), on a filter aligned at
    // rest with nothing waiting.
    let rows = [
        (
            "one a tick: the fix's position, its velocity, then the rest",
            1,
            vec![all, imu, imu, imu, imu],
            vec![
                vec![Predict, GnssPosition, Output],
                vec![Predict, GnssVelocity, Output],
                vec![Predict, Baro, Output],
                vec![Predict, Mag, Output],
                vec![Predict, Output],
            ],
        ),
        (
            "two a tick",
            2,
            vec![all, imu, imu],
            vec![
                vec![Predict, GnssPosition, GnssVelocity, Output],
                vec![Predict, Baro, Mag, Output],
                vec![Predict, Output],
            ],
        ),
        (
            "the most a tick takes",
            u8::MAX,
            vec![all, imu],
            vec![
                vec![Predict, GnssPosition, GnssVelocity, Baro, Mag, Output],
                vec![Predict, Output],
            ],
        ),
        (
            "a newer reading replaces the waiting one: one barometer fuse for two readings",
            1,
            vec![all, baro_and_mag, imu, imu, imu],
            vec![
                vec![Predict, GnssPosition, Output],
                vec![Predict, GnssVelocity, Output],
                vec![Predict, Baro, Output],
                vec![Predict, Mag, Output],
                vec![Predict, Output],
            ],
        ),
        (
            "more readings than fuses: each source in turn",
            1,
            vec![baro_and_mag; 4],
            vec![
                vec![Predict, Baro, Output],
                vec![Predict, Mag, Output],
                vec![Predict, Baro, Output],
                vec![Predict, Mag, Output],
            ],
        ),
    ];
    for (what, max_fuses_per_tick, frames, expected) in rows {
        let mut filter = aligned_with_nothing_waiting(max_fuses_per_tick);
        let parts: Vec<_> = frames
            .iter()
            .map(|frame| parts_of(&mut filter, frame))
            .collect();
        check!(parts == expected, "{what}");
    }
}

/// A GNSS solution's place in line is when it was measured, its age before it arrived, so it
/// goes ahead of a barometer and magnetometer read every tick: at a receiver's rate they share
/// the ticks between, but solutions every other tick leave them little.
#[test]
fn shares_the_ticks_between_gnss_solutions() {
    const TICKS: usize = 1000;
    // (a solution every so many ticks, barometer, magnetometer, and GNSS fuses over the ticks).
    let rows = [(50, 480, 480, 40), (10, 400, 400, 200), (2, 38, 38, 924)];
    for (every, baro, mag, gnss) in rows {
        let mut filter = aligned_with_nothing_waiting(1);
        let mut fused = (0, 0, 0);
        for tick in 0..TICKS {
            let fix = (tick % every == 0).then_some(GnssSample {
                latitude_deg: gnss_fix().latitude_deg + (tick + 1) as f64 * NOT_A_REPEAT_DEG,
                ..gnss_fix()
            });
            for part in parts_of(&mut filter, &still_with(fix)) {
                match part {
                    EstimatePart::Baro => fused.0 += 1,
                    EstimatePart::Mag => fused.1 += 1,
                    EstimatePart::GnssPosition | EstimatePart::GnssVelocity => fused.2 += 1,
                    _ => {}
                }
            }
        }
        check!(fused == (baro, mag, gnss), "a solution every {every} ticks");
    }
}

/// A reading that waited is judged against the state when it was measured: with GNSS solutions
/// every other tick the barometer and magnetometer wait several ticks, through a climb at up to
/// 15 m/s and a turn at 1 rad/s.
#[test]
fn fuses_a_waiting_reading_at_the_time_it_was_measured() {
    let climbing = |t_s: f32| {
        let climb_s = (t_s - ALIGN_S).max(0.0);
        let up_mps2 = if t_s > ALIGN_S { 5.0 } else { 0.0 };
        VehicleState {
            position_m: Vec3::new(0.0, 0.0, 0.5 * up_mps2 * climb_s * climb_s),
            velocity_mps: Vec3::new(0.0, 0.0, up_mps2 * climb_s),
            acceleration_mps2: Vec3::new(0.0, 0.0, up_mps2),
            ..Default::default()
        }
    };
    let turning = |t_s: f32| {
        let turn_s = (t_s - ALIGN_S).max(0.0);
        let rate_radps = if t_s > ALIGN_S { 1.0 } else { 0.0 };
        VehicleState {
            attitude: UnitQuaternion::from_euler_angles(0.0, 0.0, turn_s),
            angular_velocity_radps: Vec3::new(0.0, 0.0, rate_radps),
            heading_rad: wrap_angle(turn_s),
            ..Default::default()
        }
    };
    let innovation = |source: &::fusion_nav::prelude::SourceHealth| {
        source
            .innovation
            .and_then(|innovation| innovation.values().first().copied())
            .map_or(0.0, f32::abs)
    };
    // Measured: 2 mm and 0.21°; fused at the tick they're fused on, 93 mm and 0.43°.
    type Truth = fn(f32) -> VehicleState;
    let rows: [(&str, Truth, f32, f32); 2] = [
        ("climbing", climbing, 0.01, 0.01_f32.to_radians()),
        ("turning", turning, 0.01, 0.3_f32.to_radians()),
    ];
    for (what, truth, baro_band_m, mag_band_rad) in rows {
        let mut sensors = SensorModel::new(SensorModelConfig {
            gnss: Some(GnssModelConfig {
                interval: Duration::from_millis(8),
                lag: Duration::from_millis(20),
                ..GnssModelConfig::noise_free()
            }),
            ..SensorModelConfig::noise_free()
        });
        let mut filter = FusionNav::default();
        let (mut baro_m, mut mag_rad) = (0.0_f32, 0.0_f32);
        for tick in 0..=ticks(ALIGN_S + 3.0) {
            let t_s = tick as f32 * DT;
            let dt = if tick == 0 { Duration::ZERO } else { TICK };
            filter.estimate(dt, &sensors.sample(dt, &truth(t_s)));
            if t_s > ALIGN_S + 0.5 {
                let diagnostics = filter.filter().diagnostics();
                baro_m = baro_m.max(innovation(&diagnostics.baro_altitude));
                mag_rad = mag_rad.max(innovation(&diagnostics.mag_heading));
            }
        }
        check!(baro_m < baro_band_m, "{what}: {baro_m} m");
        check!(mag_rad < mag_band_rad, "{what}: {}°", mag_rad.to_degrees());
    }
}

/// A newer reading replaces a waiting one: the newer value is the one fused.
#[test]
fn fuses_the_newest_of_a_sources_waiting_readings() {
    let mut filter = aligned_with_nothing_waiting(1);
    let fix = SensorFrame {
        mag: None,
        ..still_with(Some(gnss_fix()))
    };
    // The fix takes this tick's fuse, its velocity the next: the barometer waits two ticks.
    filter.estimate(TICK, &fix);
    let mut higher = still_with(None);
    higher.mag = None;
    if let Some(baro) = higher.baro.as_mut() {
        baro.altitude_m += 1.0;
    }
    filter.estimate(TICK, &higher);
    let accepted = filter.filter().diagnostics().baro_altitude.accepted;
    filter.estimate(TICK, &level_imu_only());
    let baro = &filter.filter().diagnostics().baro_altitude;
    check!(baro.accepted == accepted + 1);
    let innovation_m = baro
        .innovation
        .and_then(|innovation| innovation.values().first().copied())
        .expect("an innovation");
    // The older reading agreed with the estimate; the newer reads 1 m higher.
    check!((innovation_m.abs() - 1.0).abs() < 0.1, "{innovation_m} m");
}

/// The window already holds the readings of the tick the filter starts on: fused as well they
/// would count twice.
#[test]
fn fuses_nothing_on_the_tick_it_starts() {
    let mut filter = FusionNav::default();
    filter.estimate(Duration::ZERO, &still_with(None));
    let mut parts = Vec::new();
    while !filter.is_aligned() {
        parts = parts_of(&mut filter, &still_with(None));
        check!(filter.is_aligned() || parts == [EstimatePart::Start, EstimatePart::Output]);
    }
    check!(parts == [EstimatePart::Start, EstimatePart::Output]);
    check!(filter.pending.slots.iter().all(Option::is_none));
}

/// The fix is the antenna's: the first places the origin under the IMU, 1 m behind an antenna
/// 1 m forward of it on a vehicle facing north.
#[test]
fn places_the_origin_under_the_imu_from_the_antennas_fix() {
    let origin_to_fix_north_m = |antenna_m: Vec3| {
        let mut filter = FusionNav::new(FusionNavConfig {
            gnss_antenna_m: antenna_m,
            ..Default::default()
        });
        hold(&mut filter, &still_with(None), ALIGN_S);
        filter.estimate(TICK, &still_with(Some(gnss_fix())));
        let fix = gnss_fix();
        let origin = filter.filter().origin().expect("an origin");
        let fix =
            Geodetic::from_degrees(fix.latitude_deg, fix.longitude_deg, f64::from(fix.height_m));
        origin.to_ned(fix).to_array()[0]
    };
    let at_imu_m = origin_to_fix_north_m(Vec3::zeros());
    let forward_m = origin_to_fix_north_m(Vec3::new(1.0, 0.0, 0.0));
    check!(
        (forward_m - at_imu_m - 1.0).abs() < 0.05,
        "{at_imu_m} m, {forward_m} m"
    );
}

#[test]
fn laps_no_gnss_part_for_a_repeated_fix() {
    let mut filter = aligned_with_nothing_waiting(4);
    let frame = still_with(Some(gnss_fix()));
    parts_of(&mut filter, &frame);
    let parts = parts_of(&mut filter, &frame);
    check!(
        parts
            == [
                EstimatePart::Predict,
                EstimatePart::Baro,
                EstimatePart::Mag,
                EstimatePart::Output
            ]
    );
}

#[test]
fn laps_the_start_while_aligning_and_on_a_restart() {
    use EstimatePart::{Baro, Output, Predict, Start};
    let mut filter = FusionNav::default();
    // The prime integrates nothing, and a tick without an IMU reading adds nothing to the window.
    let mut primed = Vec::new();
    filter.estimate_with(Duration::ZERO, &still_with(None), &mut |part| {
        primed.push(part)
    });
    check!(primed == [Output]);
    check!(parts_of(&mut filter, &SensorFrame::default()) == [Output]);
    // While aligning the barometer and magnetometer go into the window, not the filter.
    check!(parts_of(&mut filter, &still_with(Some(gnss_fix()))) == [Start, Output]);

    hold_on(&mut filter, &still_with(None), ALIGN_S);
    assert!(filter.is_aligned());
    // Through the silence the barometer and magnetometer outrun the one fuse a tick, so one is
    // always waiting; leave the magnetometer, which would go before the barometer.
    let silent = SensorFrame {
        imu: None,
        ..still_with(None)
    };
    hold_on(&mut filter, &silent, 2.0 * DEFAULT_IMU_TIMEOUT_S);
    if filter.pending.slots[0].is_some() {
        filter.estimate(TICK, &silent);
    }
    assert!(filter.pending.slots[1].is_some() && filter.pending.slots[0].is_none());
    // The IMU back from a timeout starts the filter over in place of a predict, which takes the
    // one fuse, and drops what waited from before the start. The restart's tilt is uncertain
    // past the position hold's bar, so the next predict holds, which takes that tick's fuse.
    check!(parts_of(&mut filter, &still_with(None)) == [Start, Output]);
    let holds = filter.filter().diagnostics().position_hold.accepted;
    check!(parts_of(&mut filter, &still_with(None)) == [Predict, Output]);
    check!(filter.filter().diagnostics().position_hold.accepted == holds + 1);
    check!(parts_of(&mut filter, &still_with(None)) == [Predict, Baro, Output]);
}

#[test]
fn estimates_the_same_whether_timed_or_not() {
    let mut timed = FusionNav::default();
    let mut untimed = FusionNav::default();
    for tick in 0..ticks(ALIGN_S + 2.0) {
        let gnss = (tick % 50 == 0).then_some(GnssSample {
            latitude_deg: gnss_fix().latitude_deg + (tick / 50) as f64 * NOT_A_REPEAT_DEG,
            ..gnss_fix()
        });
        let frame = still_with(gnss);
        let dt = if tick == 0 { Duration::ZERO } else { TICK };
        let mut laps = 0;
        let a = timed.estimate_with(dt, &frame, &mut |_| laps += 1);
        let b = untimed.estimate(dt, &frame);
        check!(format!("{a:?}") == format!("{b:?}"), "tick {tick}");
        check!(laps > 0);
    }
    check!(timed.health() == untimed.health());
}
