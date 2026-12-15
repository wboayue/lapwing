use approx::assert_relative_eq;
use assert2::{assert, check};
use nalgebra::UnitQuaternion;

use super::*;
use crate::GRAVITY;

const TICK: Duration = Duration::from_millis(4);

/// Banked, turning, climbing, and speeding up, so every reading has something in it.
fn maneuvering() -> VehicleState {
    VehicleState {
        position_m: Vec3::new(3.0, -2.0, 12.0),
        acceleration_mps2: Vec3::new(1.0, 0.5, -0.5),
        attitude: UnitQuaternion::from_euler_angles(0.3, -0.2, 1.0),
        angular_velocity_radps: Vec3::new(0.4, -0.3, 0.2),
        ..Default::default()
    }
}

#[test]
fn each_sensor_reads_its_part_of_the_state() {
    /// 30° roll, pitch, or heading, as the one axis it turns about.
    fn turned(roll: f32, pitch: f32, heading: f32) -> VehicleState {
        let [r, p, h] = [roll, pitch, heading].map(f32::to_radians);
        VehicleState {
            attitude: UnitQuaternion::from_euler_angles(r, p, h),
            ..Default::default()
        }
    }
    let level = VehicleState::default();
    let pushed_forward_and_up = VehicleState {
        acceleration_mps2: Vec3::new(2.0, 0.0, 3.0),
        ..Default::default()
    };
    let g = GRAVITY;
    // (name, state, specific force, field with 20 µT north and 45 µT down)
    let rows = [
        ("level", level, [0.0, 0.0, -g], [20.0, 0.0, 45.0]),
        (
            "rolled 30° right",
            turned(30.0, 0.0, 0.0),
            [0.0, -0.5 * g, -0.866_025 * g],
            [20.0, 22.5, 38.971],
        ),
        (
            "nose up 30°",
            turned(0.0, 30.0, 0.0),
            [0.5 * g, 0.0, -0.866_025 * g],
            [-5.179_5, 0.0, 48.971],
        ),
        (
            "nose east",
            turned(0.0, 0.0, 90.0),
            [0.0, 0.0, -g],
            [0.0, -20.0, 45.0],
        ),
        (
            "pushed forward and up",
            pushed_forward_and_up,
            [2.0, 0.0, -g - 3.0],
            [20.0, 0.0, 45.0],
        ),
    ];
    for (name, state, force, field) in rows {
        let mut sensors = SensorModel::new(SensorModelConfig::noise_free());
        let frame = sensors.sample(Duration::ZERO, &state);
        let imu = frame.imu.expect("reads every tick");
        let mag = frame.mag.expect("due at first");
        check!(
            (imu.specific_force_mps2 - Vec3::from(force)).amax() < 1e-3,
            "{name}"
        );
        check!((mag.field_ut - Vec3::from(field)).amax() < 1e-3, "{name}");
    }

    let state = maneuvering();
    let frame = SensorModel::new(SensorModelConfig::noise_free()).sample(Duration::ZERO, &state);
    check!(frame.imu.map(|i| i.gyro_radps) == Some(state.angular_velocity_radps));
    check!(frame.baro.map(|b| b.altitude_m) == Some(12.0));
}

#[test]
fn errors_have_the_configured_bias_and_noise() {
    const SAMPLES: usize = 50_000;
    let config = SensorModelConfig {
        gyro_noise_radps: 0.02,
        gyro_bias_radps: Vec3::new(0.01, -0.02, 0.03),
        accel_noise_mps2: 0.3,
        accel_bias_mps2: Vec3::new(-0.1, 0.2, 0.1),
        baro_noise_m: 0.5,
        baro_interval: Duration::ZERO,
        mag_noise_ut: 1.5,
        mag_interval: Duration::ZERO,
        ..Default::default()
    };
    let truth = maneuvering();
    let exact = exact_readings(&truth, &config.field_ned_ut);
    let mut sensors = SensorModel::new(config);

    // Each reading's errors, one list per channel.
    let mut errors: [Vec<f32>; 10] = Default::default();
    for _ in 0..SAMPLES {
        let frame = sensors.sample(TICK, &truth);
        let (Some(imu), Some(baro), Some(mag)) = (frame.imu, frame.baro, frame.mag) else {
            panic!("every sensor reads every tick");
        };
        let (Some(exact_imu), Some(exact_baro), Some(exact_mag)) =
            (exact.imu, exact.baro, exact.mag)
        else {
            unreachable!("exact readings have every sensor");
        };
        let gyro = imu.gyro_radps - exact_imu.gyro_radps;
        let force = imu.specific_force_mps2 - exact_imu.specific_force_mps2;
        let field = mag.field_ut - exact_mag.field_ut;
        let channels = gyro.iter().chain(&force).chain(&field).copied();
        for (list, error) in errors
            .iter_mut()
            .zip(channels.chain([baro.altitude_m - exact_baro.altitude_m]))
        {
            list.push(error);
        }
    }

    // (channel, mean, standard deviation)
    let expected = [
        ("gyro x", 0.01, 0.02),
        ("gyro y", -0.02, 0.02),
        ("gyro z", 0.03, 0.02),
        ("force x", -0.1, 0.3),
        ("force y", 0.2, 0.3),
        ("force z", 0.1, 0.3),
        ("field x", 0.0, 1.5),
        ("field y", 0.0, 1.5),
        ("field z", 0.0, 1.5),
        ("altitude", 0.0, 0.5),
    ];
    let n = SAMPLES as f32;
    for ((name, mean, sd), list) in expected.into_iter().zip(&errors) {
        let measured_mean = list.iter().sum::<f32>() / n;
        let variance = list
            .iter()
            .map(|e| (e - measured_mean).powi(2))
            .sum::<f32>()
            / n;
        // Standard errors: of the mean sd/√N = 0.0045 sd, of the deviation 0.0032 sd. Five of
        // each, and a little for rounding.
        check!((measured_mean - mean).abs() < 0.025 * sd, "{name} mean");
        assert_relative_eq!(variance.sqrt(), sd, max_relative = 0.02);
    }
}

#[test]
fn slow_sensors_read_at_their_own_interval() {
    // (tick in µs, interval in ms, ticks, readings): the first tick reads, then one per interval.
    for (tick_us, interval_ms, ticks, readings) in [
        (4_000, 20, 1_000, 200), // every fifth tick
        (4_000, 10, 1_000, 400), // every second or third
        (2_500, 20, 800, 100),
        (30_000, 20, 10, 10), // slower than the sensor: one a tick
        (4_000, 0, 10, 10),
    ] {
        let mut sensors = SensorModel::new(SensorModelConfig {
            baro_interval: Duration::from_millis(interval_ms),
            mag_interval: Duration::from_millis(interval_ms),
            ..Default::default()
        });
        let truth = VehicleState::default();
        let (mut baro, mut mag) = (0, 0);
        let mut dt = Duration::ZERO;
        for _ in 0..ticks {
            let frame = sensors.sample(dt, &truth);
            baro += usize::from(frame.baro.is_some());
            mag += usize::from(frame.mag.is_some());
            check!(frame.imu.is_some());
            dt = Duration::from_micros(tick_us);
        }
        check!(
            (baro, mag) == (readings, readings),
            "{tick_us} µs, {interval_ms} ms"
        );
    }
}

#[test]
fn each_slow_sensor_has_its_own_interval() {
    let mut sensors = SensorModel::new(SensorModelConfig {
        baro_interval: Duration::from_millis(40),
        mag_interval: Duration::from_millis(8),
        ..Default::default()
    });
    let frames: Vec<_> = (0..100)
        .map(|_| sensors.sample(TICK, &VehicleState::default()))
        .collect();
    // The one due at first, then one for each interval in 400 ms.
    check!(frames.iter().filter(|f| f.baro.is_some()).count() == 11);
    check!(frames.iter().filter(|f| f.mag.is_some()).count() == 51);
}

#[test]
fn noise_is_independent_on_every_axis() {
    const SAMPLES: usize = 20_000;
    let config = SensorModelConfig {
        gyro_noise_radps: 1.0,
        accel_noise_mps2: 1.0,
        mag_noise_ut: 1.0,
        mag_interval: Duration::ZERO,
        ..SensorModelConfig::noise_free()
    };
    let truth = VehicleState::default();
    let exact = exact_readings(&truth, &config.field_ned_ut);
    let mut sensors = SensorModel::new(config);
    // Sums of the products of every two of the nine errors, each of variance 1.
    let mut products = [[0.0_f32; 9]; 9];
    for _ in 0..SAMPLES {
        let frame = sensors.sample(TICK, &truth);
        let (Some(imu), Some(mag)) = (frame.imu, frame.mag) else {
            panic!("both read every tick");
        };
        let (Some(exact_imu), Some(exact_mag)) = (exact.imu, exact.mag) else {
            unreachable!("exact readings have every sensor");
        };
        let gyro = imu.gyro_radps - exact_imu.gyro_radps;
        let force = imu.specific_force_mps2 - exact_imu.specific_force_mps2;
        let field = mag.field_ut - exact_mag.field_ut;
        let errors: Vec<f32> = gyro.iter().chain(&force).chain(&field).copied().collect();
        for (i, row) in products.iter_mut().enumerate() {
            for (j, sum) in row.iter_mut().enumerate() {
                *sum += errors[i] * errors[j];
            }
        }
    }
    for (i, row) in products.iter().enumerate() {
        for (j, sum) in row.iter().enumerate().filter(|(j, _)| *j != i) {
            // Independent errors correlate by 1/√N = 0.007 at one standard deviation.
            let correlation = sum / SAMPLES as f32;
            check!(correlation.abs() < 0.035, "{i} and {j}: {correlation}");
        }
    }
}

#[test]
fn readings_missed_in_a_gap_are_not_made_up() {
    let mut sensors = SensorModel::default();
    let truth = VehicleState::default();
    sensors.sample(Duration::ZERO, &truth);
    check!(
        sensors
            .sample(Duration::from_millis(90), &truth)
            .baro
            .is_some()
    );
    for _ in 0..4 {
        check!(sensors.sample(TICK, &truth).baro.is_none());
    }
    check!(sensors.sample(TICK, &truth).baro.is_some());
}

#[test]
fn one_seed_repeats_and_another_differs() {
    let run = |seed| {
        let mut sensors = SensorModel::new(SensorModelConfig {
            seed,
            ..Default::default()
        });
        (0..50)
            .map(|_| sensors.sample(TICK, &maneuvering()))
            .collect::<Vec<_>>()
    };
    check!(run(1) == run(1));
    check!(run(1) != run(2));
}

#[test]
fn an_unknown_part_of_the_state_spoils_only_its_own_reading() {
    let mut sensors = SensorModel::default();
    let no_position = VehicleState {
        position_m: Vec3::repeat(f32::NAN),
        ..Default::default()
    };
    let frame = sensors.sample(Duration::ZERO, &no_position);
    assert!(let Some(imu) = frame.imu);
    check!(all_finite(&imu.gyro_radps) && all_finite(&imu.specific_force_mps2));
    check!(frame.baro.is_some_and(|b| b.altitude_m.is_nan()));
    // The state coming back brings the readings back.
    let frame = sensors.sample(DEFAULT_BARO_INTERVAL, &VehicleState::default());
    check!(frame.baro.is_some_and(|b| b.altitude_m.is_finite()));
}

#[test]
fn rejects_out_of_range_config() {
    type Change = fn(&mut SensorModelConfig);
    let rows: [(&str, Change); 8] = [
        ("gyro_noise_radps", |c| c.gyro_noise_radps = -0.1),
        ("gyro_bias_radps", |c| c.gyro_bias_radps.y = f32::NAN),
        ("accel_noise_mps2", |c| c.accel_noise_mps2 = f32::NAN),
        ("accel_bias_mps2", |c| c.accel_bias_mps2.z = f32::INFINITY),
        ("baro_noise_m", |c| c.baro_noise_m = -1.0),
        ("mag_noise_ut", |c| c.mag_noise_ut = f32::INFINITY),
        ("field_ned_ut", |c| c.field_ned_ut.x = f32::NAN),
        ("field_ned_ut", |c| c.field_ned_ut.z = f32::INFINITY),
    ];
    for (field, change) in rows {
        let mut config = SensorModelConfig::default();
        change(&mut config);
        check!(config.validate().map_err(|e| e.field) == Err(field));
    }
    check!(SensorModelConfig::noise_free().validate() == Ok(()));
}

#[test]
#[should_panic(expected = "invalid SensorModelConfig")]
fn new_panics_on_an_invalid_config() {
    SensorModel::new(SensorModelConfig {
        baro_noise_m: -1.0,
        ..Default::default()
    });
}
