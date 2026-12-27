use crate::{BodyRateSetpoint, RateSetpoint, Vec2, Vec3};
use assert2::check;
use nalgebra::UnitQuaternion;

use super::*;
use std::f32::consts::PI;

// Builds a CopterStabilizer with non-default gains on every loop.
fn setup_controller() -> CopterStabilizer {
    let rate_gains = Gains {
        p: 1.0,
        i: 0.1,
        d: 0.05,
    };
    let attitude_gains = Gains {
        p: 2.0,
        i: 0.2,
        d: 0.1,
    };
    let config = CopterStabilizerConfig {
        body_rate: BodyRateControllerConfig {
            roll_gains: rate_gains,
            pitch_gains: rate_gains,
            yaw_gains: Gains {
                p: 1.0,
                i: 0.1,
                d: 0.05,
            },
            // Full scale: no limit short of the output's clip.
            max_integral: 1.0,
            yaw_max_integral: 1.0,
            yaw_trim: 0.0,
        },
        attitude: AttitudeControllerConfig {
            roll_gains: attitude_gains,
            pitch_gains: attitude_gains,
            max_integral: 100.0,
            max_angles_rad: Vec2::new(PI / 4.0, PI / 4.0), // 45° for roll and pitch
            max_rate_radps: Vec2::new(3.0, 3.0),           // Max roll, pitch rates in rad/s
            ..AttitudeControllerConfig::default()
        },
        yaw: YawControllerConfig {
            gains: Gains {
                p: 1.2,
                i: 0.12,
                d: 0.06,
            },
            ..CopterStabilizerConfig::default().yaw
        },
        ..Default::default()
    };
    CopterStabilizer::new(config)
}

#[test]
fn test_rate_controller_zero_error() {
    let mut controller = setup_controller();
    let dt = 0.01;
    let desired_rates = Vec3::zeros();
    let current_rates = Vec3::zeros();

    let config = controller.config.body_rate;
    let output = controller
        .body_rate
        .control(&config, dt, desired_rates, current_rates);

    // With zero error (desired and current rates are the same), PID terms should be 0
    assert_eq!(
        output,
        Vec3::zeros(),
        "Output should be zero when error is zero"
    );
}

#[test]
fn test_rate_controller_positive_error() {
    let mut controller = setup_controller();
    let dt = 0.01;
    let desired_rates = Vec3::new(1.0, 1.0, 1.0);
    let current_rates = Vec3::zeros();

    let config = controller.config.body_rate;
    let output = controller
        .body_rate
        .control(&config, dt, desired_rates, current_rates);

    // Check that the output is positive for all axes when there is a positive error
    assert!(output.x > 0.0, "Roll moment should be positive");
    assert!(output.y > 0.0, "Pitch moment should be positive");
    assert!(output.z > 0.0, "Yaw moment should be positive");
}

#[test]
fn test_yaw_controller_zero_error() {
    let mut controller = setup_controller();
    let dt = 0.01;
    let desired_yaw = 0.0;
    let current_yaw = 0.0;

    let config = controller.config.yaw;
    let output = controller
        .yaw
        .control(&config, dt, desired_yaw, current_yaw);
    assert_eq!(output, 0.0, "Yaw rate should be zero when error is zero");
}

#[test]
fn test_yaw_controller_angle_wrapping() {
    let mut controller = setup_controller();
    let dt = 0.01;
    let desired_yaw = PI + 0.1;
    let current_yaw = -PI + 0.1;

    let config = controller.config.yaw;
    let output = controller
        .yaw
        .control(&config, dt, desired_yaw, current_yaw);
    assert!(
        output < 0.0,
        "Yaw rate should be negative for shortest path"
    );
}

#[test]
fn zero_rate_setpoint_at_rest_yields_no_output() {
    let mut controller = setup_controller();
    let dt = 0.01;
    let manual_setpoint = Setpoint::Rate(RateSetpoint {
        roll_rate: 0.0,
        pitch_rate: 0.0,
        yaw_rate: 0.0,
        thrust: 0.0,
        idle: false,
    });
    let state = VehicleState::default();

    let output = controller.stabilize(dt, &manual_setpoint, &state);
    assert_eq!(
        output,
        ControlOutput::default(),
        "Output should be default for zero inputs"
    );
}

/// Out-of-range or NaN setpoint components stabilize exactly like their saturated
/// equivalents (the input policy), so a misbehaving guidance can't panic the loop.
#[test]
fn out_of_range_or_nan_setpoints_saturate_instead_of_panicking() {
    let nan = f32::NAN;
    let max = PI / 4.0; // the config's max_angles_rad
    // (thrust, roll_rad, pitch_rad, equivalent in range)
    let attitude_cases = [
        (1.2, 0.0, 0.0, (1.0, 0.0, 0.0)),
        (-0.1, 0.0, 0.0, (0.0, 0.0, 0.0)),
        (0.5, 1.21, -1.3, (0.5, max, -max)),
        (nan, nan, 0.2, (0.0, 0.0, 0.2)),
    ];
    let state = VehicleState::default();
    for (thrust, roll, pitch, (t, r, p)) in attitude_cases {
        let setpoint = |thrust, roll, pitch| {
            Setpoint::Attitude(AttitudeSetpoint {
                roll_rad: roll,
                pitch_rad: pitch,
                thrust,
                ..Default::default()
            })
        };
        let mut raw = CopterStabilizer::new(CopterStabilizerConfig::default());
        let mut saturated = CopterStabilizer::new(CopterStabilizerConfig::default());
        for _ in 0..5 {
            let a = raw.stabilize(0.004, &setpoint(thrust, roll, pitch), &state);
            let b = saturated.stabilize(0.004, &setpoint(t, r, p), &state);
            assert!(
                a == b,
                "({thrust}, {roll}, {pitch}) gave {a:?}, expected {b:?}"
            );
        }
    }

    for thrust in [1.5, -0.3, nan] {
        let mut stabilizer = CopterStabilizer::new(CopterStabilizerConfig::default());
        let output = stabilizer.stabilize(
            0.004,
            &Setpoint::Rate(RateSetpoint {
                thrust,
                ..Default::default()
            }),
            &state,
        );
        assert!(
            (0.0..=1.0).contains(&output.thrust),
            "rate thrust {thrust} gave {output:?}"
        );
    }
}

/// The stabilizer tracks the attitude quaternion; the Euler fields are not read.
#[test]
fn attitude_is_tracked_from_the_quaternion() {
    let (roll, pitch, heading) = (0.2, -0.1, 0.3);
    let consistent = VehicleState {
        attitude: UnitQuaternion::from_euler_angles(roll, pitch, heading),
        roll_rad: roll,
        pitch_rad: pitch,
        heading_rad: heading,
        ..Default::default()
    };
    // Euler fields level and north; quaternion as above.
    let quaternion_only = VehicleState {
        roll_rad: 0.0,
        pitch_rad: 0.0,
        heading_rad: 0.0,
        ..consistent.clone()
    };
    let setpoint = Setpoint::Attitude(AttitudeSetpoint {
        thrust: 0.5,
        ..Default::default()
    });
    let run = |state: &VehicleState| {
        CopterStabilizer::new(CopterStabilizerConfig::default()).stabilize(0.004, &setpoint, state)
    };

    let expected = run(&consistent);
    assert!(
        expected.moments != Vec3::zeros(),
        "tilted state must be corrected"
    );
    let tilted = run(&quaternion_only);
    assert!(tilted == expected, "gave {tilted:?}, expected {expected:?}");
}

/// The heading setpoint is absolute and unbounded: a NaN target holds no yaw correction, and
/// a target outside [-π, π) acts like its wrapped equivalent.
#[test]
fn heading_setpoint_is_wrapped_and_nan_is_neutral() {
    let state = VehicleState::default();
    let yaw_moment = |heading: f32| {
        let mut stabilizer = CopterStabilizer::new(CopterStabilizerConfig::default());
        let setpoint = Setpoint::Attitude(AttitudeSetpoint {
            heading_rad: heading,
            thrust: 0.5,
            ..Default::default()
        });
        (0..5)
            .map(|_| stabilizer.stabilize(0.004, &setpoint, &state).moments.z)
            .collect::<Vec<f32>>()
    };

    assert!(yaw_moment(f32::NAN) == [0.0; 5]);
    // (heading, wrapped equivalent)
    for (heading, wrapped) in [
        (5.0, 5.0 - 2.0 * PI),
        (-4.0, -4.0 + 2.0 * PI),
        (7.0, 7.0 - 2.0 * PI),
    ] {
        for (a, b) in yaw_moment(heading).into_iter().zip(yaw_moment(wrapped)) {
            approx::assert_relative_eq!(a, b, epsilon = 1e-3);
        }
    }
}

/// A NaN on one gyro axis zeroes that axis's moment only; the others keep tracking.
#[test]
fn nan_rate_estimate_zeroes_only_its_axis() {
    let mut stabilizer = CopterStabilizer::new(CopterStabilizerConfig::default());
    let state = VehicleState {
        angular_velocity_radps: Vec3::new(f32::NAN, 0.0, 0.0),
        ..Default::default()
    };
    let output = stabilizer.stabilize(
        0.004,
        &Setpoint::Rate(RateSetpoint {
            roll_rate: 0.5,
            pitch_rate: 0.5,
            yaw_rate: 0.5,
            thrust: 0.5,
            idle: false,
        }),
        &state,
    );
    assert!(output.moments.x == 0.0, "gave {output:?}");
    assert!(
        output.moments.y > 0.0 && output.moments.z > 0.0,
        "gave {output:?}"
    );
}

/// A corrupted attitude quaternion is "no estimate": zero moments. nalgebra's own `euler_angles` reads its yaw as a finite 0, which
/// commanded a full yaw moment toward the heading setpoint.
#[test]
fn non_finite_attitude_quaternion_yields_zero_moments() {
    use nalgebra::Quaternion;

    let nan = f32::NAN;
    // (w, x, y, z)
    let cases = [
        [nan, nan, nan, nan],
        [1.0, nan, 0.0, 0.0],
        [f32::INFINITY, 0.0, 0.0, 0.0],
    ];
    let setpoint = Setpoint::Attitude(AttitudeSetpoint {
        thrust: 0.5,
        roll_rad: 0.3,
        pitch_rad: -0.2,
        heading_rad: 1.0,
        transition: false,
        idle: false,
        lifting_off: false,
    });
    for [w, x, y, z] in cases {
        let state = VehicleState {
            attitude: UnitQuaternion::new_unchecked(Quaternion::new(w, x, y, z)),
            ..Default::default()
        };
        let output = CopterStabilizer::new(CopterStabilizerConfig::default())
            .stabilize(0.004, &setpoint, &state);
        assert!(
            output.moments == Vec3::zeros(),
            "({w}, {x}, {y}, {z}) gave {output:?}"
        );
    }
}

/// A NaN rate setpoint means "hold zero rate" (damping), not "no moments".
#[test]
fn nan_rate_setpoint_holds_zero_rate() {
    let state = VehicleState {
        angular_velocity_radps: Vec3::new(0.5, -0.2, 0.1), // spinning: zero-rate hold must push back
        ..Default::default()
    };
    let rate = |roll_rate| {
        Setpoint::Rate(RateSetpoint {
            thrust: 0.5,
            roll_rate,
            ..Default::default()
        })
    };
    let mut with_nan = CopterStabilizer::new(CopterStabilizerConfig::default());
    let mut with_zero = CopterStabilizer::new(CopterStabilizerConfig::default());
    let a = with_nan.stabilize(0.004, &rate(f32::NAN), &state);
    let b = with_zero.stabilize(0.004, &rate(0.0), &state);
    assert!(
        a == b,
        "NaN rate setpoint gave {a:?}, zero-rate hold gives {b:?}"
    );
    assert!(a.moments != Vec3::zeros());
}

#[test]
fn thrust_curve_raises_linear_thrust_to_the_configured_exponent() {
    // (linear thrust, exponent, expected)
    let cases = [
        (0.0, 2.0, 0.0),
        (1.0, 2.0, 1.0),
        (0.5, 2.0, 0.25),
        (0.5, 1.5, 0.353_553_4),
        (0.5, 1.0, 0.5),
        (0.25, 0.5, 0.5),
    ];
    for (linear_thrust, exponent, expected) in cases {
        let mut stabilizer = CopterStabilizer::new(CopterStabilizerConfig {
            thrust_curve_exponent: exponent,
            ..Default::default()
        });
        approx::assert_relative_eq!(
            stabilizer.fit_to_thrust_curve(linear_thrust),
            expected,
            epsilon = 1e-6
        );
    }
    // Out of range saturates; NaN means motors off (input policy).
    let mut stabilizer = CopterStabilizer::new(CopterStabilizerConfig::default());
    for (linear_thrust, expected) in [(f32::NAN, 0.0), (-0.5, 0.0), (1.5, 1.0)] {
        assert_eq!(stabilizer.fit_to_thrust_curve(linear_thrust), expected);
    }
}

#[test]
fn validate_rejects_negative_or_non_finite_full_scale_rates() {
    // (scales, offending field)
    let cases = [
        (
            Vec3::new(f32::INFINITY, 3.0, 3.0),
            "full_scale_rates_radps.x",
        ),
        (Vec3::new(3.0, f32::NAN, 3.0), "full_scale_rates_radps.y"),
        (Vec3::new(3.0, 3.0, -1.0), "full_scale_rates_radps.z"),
        (
            Vec3::new(3.0, 3.0, f32::NEG_INFINITY),
            "full_scale_rates_radps.z",
        ),
    ];
    for (scales, field) in cases {
        let config = CopterStabilizerConfig {
            full_scale_rates_radps: scales,
            ..Default::default()
        };
        assert_eq!(
            config.validate().map_err(|e| e.field),
            Err(field),
            "{scales:?}"
        );
    }
    // Boundary: zero (axis disabled) and large finite scales are valid.
    for scales in [Vec3::zeros(), Vec3::new(0.0, 3.0, 100.0)] {
        let config = CopterStabilizerConfig {
            full_scale_rates_radps: scales,
            ..Default::default()
        };
        assert!(config.validate().is_ok(), "{scales:?}");
    }
}

#[test]
#[should_panic(expected = "full_scale_rates_radps.x")]
fn new_rejects_an_infinite_full_scale_rate() {
    CopterStabilizer::new(CopterStabilizerConfig {
        full_scale_rates_radps: Vec3::new(f32::INFINITY, 3.0, 3.0),
        ..Default::default()
    });
}

/// Each axis scales by its own full-scale rate: full stick on every axis at rest gives the
/// body-rate loop desired rates equal to the per-axis scales.
#[test]
fn rate_setpoint_scales_each_axis_by_its_full_scale_rate() {
    // Small enough that no moment saturates, so a mis-scaled axis would show.
    let scales = Vec3::new(0.1, 0.2, 0.4);
    let config = CopterStabilizerConfig {
        full_scale_rates_radps: scales,
        ..Default::default()
    };
    let setpoint = Setpoint::Rate(RateSetpoint {
        roll_rate: 1.0,
        pitch_rate: 1.0,
        yaw_rate: 1.0,
        thrust: 0.5,
        idle: false,
    });

    let output =
        CopterStabilizer::new(config).stabilize(0.004, &setpoint, &VehicleState::default());
    let expected =
        BodyRateController::default().control(&config.body_rate, 0.004, scales, Vec3::zeros());

    assert_eq!(output.moments, expected);
    assert!(expected.amax() < 1.0, "saturated: {expected:?}");
}

#[test]
fn validate_rejects_a_non_positive_or_non_finite_thrust_curve_exponent() {
    for exponent in [0.0, -2.0, f32::NAN, f32::INFINITY] {
        let config = CopterStabilizerConfig {
            thrust_curve_exponent: exponent,
            ..Default::default()
        };
        assert_eq!(
            config.validate().map_err(|e| e.field),
            Err("thrust_curve_exponent"),
            "exponent {exponent}"
        );
    }
}

/// A controller config error names the loop it came from.
#[test]
fn validate_reports_the_loop_of_a_controller_error() {
    for section in ["body_rate", "attitude", "yaw"] {
        let mut config = CopterStabilizerConfig::default();
        match section {
            "body_rate" => config.body_rate.max_integral = -1.0,
            "attitude" => config.attitude.max_integral = -1.0,
            _ => config.yaw.max_integral = -1.0,
        }
        let error = config.validate().unwrap_err();
        assert_eq!(
            (error.section, error.field),
            (Some(section), "max_integral")
        );
    }
}

/// An invalid config is rejected and the current one kept.
#[test]
fn set_config_rejects_an_invalid_config_and_keeps_the_current_one() {
    let mut stabilizer = CopterStabilizer::new(CopterStabilizerConfig::default());
    let current = *stabilizer.config();
    let mut bad = [current; 3];
    bad[0].body_rate.max_integral = -1.0;
    bad[1].full_scale_rates_radps.x = f32::NAN;
    bad[2].thrust_curve_exponent = 0.0;
    for config in bad {
        assert!(stabilizer.set_config(config).is_err(), "{config:?}");
        assert_eq!(*stabilizer.config(), current);
    }
}

/// A new config applies on the next tick and keeps controller state: the output matches a
/// body-rate controller that saw the old config, then the new one.
#[test]
fn set_config_applies_next_tick_and_keeps_controller_state() {
    let setpoint = Setpoint::Rate(RateSetpoint {
        roll_rate: 0.1,
        ..Default::default()
    });
    let state = VehicleState::default();
    let old = CopterStabilizerConfig::default();
    let desired = Vec3::new(0.1 * old.full_scale_rates_radps.x, 0.0, 0.0);
    let mut stabilizer = CopterStabilizer::new(old);
    let mut reference = BodyRateController::default();

    stabilizer.stabilize(0.004, &setpoint, &state);
    reference.control(&old.body_rate, 0.004, desired, Vec3::zeros());

    let mut new = old;
    new.body_rate.roll_gains.i = 5.0;
    stabilizer.set_config(new).expect("valid config");
    let output = stabilizer.stabilize(0.004, &setpoint, &state);

    let expected = reference.control(&new.body_rate, 0.004, desired, Vec3::zeros());
    assert_eq!(output.moments, expected);
}

/// Retuning an integral gain rescales the integral so the I term carries over (bumpless),
/// except across a zero gain, where it restarts from zero.
#[test]
fn retuning_an_integral_gain_carries_the_i_term_over() {
    const DT: f32 = 0.004;
    const TICKS: usize = 10;
    // In flight: at zero thrust the integrals are cleared every tick.
    let setpoint = Setpoint::Rate(RateSetpoint {
        roll_rate: 0.1,
        thrust: 0.5,
        ..Default::default()
    });
    let state = VehicleState::default();
    // (old_i, new_i)
    let cases = [(0.1, 0.2), (0.2, 0.05), (0.1, 0.0), (0.0, 0.1)];
    for (old_i, new_i) in cases {
        let mut old = CopterStabilizerConfig::default();
        old.body_rate.roll_gains = Gains {
            p: 0.1,
            i: old_i,
            d: 0.0,
        };
        let error = 0.1 * old.full_scale_rates_radps.x;
        let mut stabilizer = CopterStabilizer::new(old);
        for _ in 0..TICKS {
            stabilizer.stabilize(DT, &setpoint, &state);
        }

        let mut new = old;
        new.body_rate.roll_gains.i = new_i;
        stabilizer.set_config(new).expect("valid config");
        let output = stabilizer.stabilize(DT, &setpoint, &state);

        let carried = if old_i == 0.0 || new_i == 0.0 {
            0.0
        } else {
            old_i * TICKS as f32 * DT * error
        };
        let expected = 0.1 * error + carried + new_i * DT * error;
        approx::assert_relative_eq!(output.moments.x, expected, max_relative = 1e-5);
    }
}

/// After priming (as `FlightLoop` does on arming), the stabilizer flies exactly like a fresh
/// one: integrals and derivative history from before are gone.
#[test]
fn prime_clears_integrals_and_derivative_history() {
    let tilted = VehicleState {
        attitude: UnitQuaternion::from_euler_angles(0.3, -0.2, 0.0),
        angular_velocity_radps: Vec3::new(0.5, -0.4, 0.3),
        ..Default::default()
    };
    // one row per setpoint kind; each tick has a non-zero error on every axis
    let setpoints = [
        Setpoint::Attitude(AttitudeSetpoint {
            heading_rad: 1.0,
            thrust: 0.5,
            ..Default::default()
        }),
        Setpoint::Rate(RateSetpoint {
            roll_rate: 0.5,
            pitch_rate: -0.5,
            yaw_rate: 0.5,
            thrust: 0.5,
            idle: false,
        }),
    ];
    for setpoint in setpoints {
        let mut wound = setup_controller();
        for _ in 0..50 {
            wound.stabilize(0.004, &setpoint, &tilted);
        }
        wound.prime(&tilted);

        let mut fresh = setup_controller();
        fresh.prime(&tilted);

        let rearmed = wound.stabilize(0.004, &setpoint, &tilted);
        let expected = fresh.stabilize(0.004, &setpoint, &tilted);
        assert_eq!(rearmed.moments, expected.moments, "{setpoint:?}");
    }
}

/// The yaw trim is config, not loop state: priming (arming) zeroes the I terms and keeps it,
/// so the first tick after arming already holds it (#712). At rest on every setpoint kind with
/// nothing to correct, the yaw moment is the trim in flight and lifting off (hover thrust, #985)
/// and 0 at ground idle, with the roll and pitch moments those of an untrimmed stabilizer.
#[test]
fn the_yaw_trim_holds_from_arming_and_is_off_at_idle() {
    const TRIM: f32 = 0.43;
    let resting = VehicleState::default();
    let attitude = |idle| {
        Setpoint::Attitude(AttitudeSetpoint {
            thrust: 0.5,
            idle,
            ..Default::default()
        })
    };
    let rate = |idle| {
        Setpoint::Rate(RateSetpoint {
            thrust: 0.5,
            idle,
            ..Default::default()
        })
    };
    let body_rate = |idle| {
        Setpoint::BodyRate(BodyRateSetpoint {
            thrust: 0.5,
            idle,
            ..Default::default()
        })
    };
    let trimmed = |trim| {
        let mut config = setup_controller().config;
        config.body_rate.yaw_trim = trim;
        CopterStabilizer::new(config)
    };
    // (case, setpoint, expected yaw moment)
    let cases = [
        ("attitude", attitude(false), TRIM),
        ("attitude idle", attitude(true), 0.0),
        (
            "attitude lifting off",
            Setpoint::Attitude(AttitudeSetpoint {
                thrust: 0.5,
                lifting_off: true,
                ..Default::default()
            }),
            TRIM,
        ),
        ("rate", rate(false), TRIM),
        ("rate idle", rate(true), 0.0),
        ("body rate", body_rate(false), TRIM),
        ("body rate idle", body_rate(true), 0.0),
    ];
    for (case, setpoint, expected) in cases {
        let mut stabilizer = trimmed(TRIM);
        // A flight that built I terms, then a re-arm.
        let yawing = Setpoint::Rate(RateSetpoint {
            yaw_rate: 0.5,
            thrust: 0.5,
            ..Default::default()
        });
        for _ in 0..100 {
            stabilizer.stabilize(0.004, &yawing, &resting);
        }
        stabilizer.prime(&resting);
        let mut untrimmed = trimmed(0.0);
        untrimmed.prime(&resting);

        let moments = stabilizer.stabilize(0.004, &setpoint, &resting).moments;
        let without = untrimmed.stabilize(0.004, &setpoint, &resting).moments;
        check!(
            (moments.z - expected).abs() < 1e-6,
            "{case}: yaw moment {}",
            moments.z
        );
        check!(
            moments.xy() == without.xy(),
            "{case}: {moments} vs {without}"
        );
    }
}

/// Rate flight clears the idle attitude and heading loops, so attitude flight after it starts
/// from fresh state, not from integrals wound up before the switch.
#[test]
fn rate_flight_clears_the_attitude_and_heading_loops() {
    let tilted = VehicleState {
        attitude: UnitQuaternion::from_euler_angles(0.3, -0.2, 0.0),
        ..Default::default()
    };
    let attitude = Setpoint::Attitude(AttitudeSetpoint {
        heading_rad: 1.0,
        thrust: 0.5,
        ..Default::default()
    });
    let rate = Setpoint::Rate(RateSetpoint::default());

    let mut stabilizer = setup_controller();
    stabilizer.prime(&tilted);
    for _ in 0..50 {
        stabilizer.stabilize(0.004, &attitude, &tilted);
    }
    stabilizer.stabilize(0.004, &rate, &tilted);

    assert!(stabilizer.attitude == AttitudeController::default());
    assert!(stabilizer.yaw == YawController::default());
}

#[test]
#[should_panic(expected = "dt must be positive and finite")]
fn zero_dt_panics() {
    setup_controller().stabilize(
        0.0,
        &Setpoint::Attitude(AttitudeSetpoint::default()),
        &VehicleState::default(),
    );
}

/// The stabilizer reports what its last call clipped: an attitude setpoint beyond
/// `max_angles_rad` (tilt), thrust outside [0, 1], and each rate-loop moment at ±1.
#[test]
fn reports_what_the_last_stabilize_clipped() {
    let level = VehicleState::default();
    let spinning = VehicleState {
        angular_velocity_radps: Vec3::new(-20.0, 0.0, 20.0),
        ..Default::default()
    };
    let attitude = |roll_rad, pitch_rad, thrust| {
        Setpoint::Attitude(AttitudeSetpoint {
            roll_rad,
            pitch_rad,
            thrust,
            ..Default::default()
        })
    };
    let rate = |thrust| {
        Setpoint::Rate(RateSetpoint {
            thrust,
            ..Default::default()
        })
    };
    let flags = |tilt, thrust, moments| Saturation {
        tilt,
        thrust,
        moments,
        ..Default::default()
    };
    // (setpoint, state, expected) with the default 45° max angles
    let cases = [
        (
            attitude(0.1, 0.0, 0.5),
            &level,
            flags(false, false, [false; 3]),
        ),
        (
            attitude(1.0, 0.0, 0.5),
            &level,
            flags(true, false, [false; 3]),
        ),
        (
            attitude(0.0, -1.0, 0.5),
            &level,
            flags(true, false, [false; 3]),
        ),
        (
            attitude(f32::NAN, 0.0, 0.5),
            &level,
            flags(false, false, [false; 3]),
        ),
        (
            attitude(0.0, 0.0, 1.5),
            &level,
            flags(false, true, [false; 3]),
        ),
        (rate(-0.2), &level, flags(false, true, [false; 3])),
        (
            rate(0.5),
            &spinning,
            flags(false, false, [true, false, true]),
        ),
    ];
    for (setpoint, state, expected) in cases {
        let mut stabilizer = CopterStabilizer::new(CopterStabilizerConfig::default());
        stabilizer.prime(state);
        stabilizer.stabilize(0.004, &setpoint, state);
        assert_eq!(stabilizer.saturation(), expected, "{setpoint:?}");
    }
}

/// The angle loop's rate output counts as clipped at the cap in force: `max_rate_radps`
/// (2 rad/s by default) unless both the error and the tilt are past the 60° righting angle,
/// then the 220°/s (3.84 rad/s) righting rate; a stick reversal (a 90° error at a 45° tilt)
/// keeps the everyday cap. The roll angle loop is P only, so its output is P × the roll error.
#[test]
fn reports_the_angle_loop_clipped_at_the_cap_in_force() {
    let rolled = |roll_deg: f32| VehicleState {
        attitude: UnitQuaternion::from_euler_angles(roll_deg.to_radians(), 0.0, 0.0),
        ..Default::default()
    };
    let nan = VehicleState {
        attitude: UnitQuaternion::new_unchecked(nalgebra::Quaternion::new(f32::NAN, 0.0, 0.0, 0.0)),
        ..Default::default()
    };
    // (state, roll setpoint in degrees, roll P, roll rate clipped): the output, P × error, in
    // a comment
    let cases = [
        (rolled(45.0), 0.0_f32, 2.0, false), // 1.57 rad/s, under 2
        (rolled(45.0), 0.0, 4.0, true),      // 3.14, over 2
        (rolled(120.0), 0.0, 1.5, false),    // 3.14, under the righting rate
        (rolled(120.0), 0.0, 3.0, true),     // 6.28, over it
        (rolled(-170.0), 0.0, 3.0, true),    // 8.9, over it
        (rolled(-45.0), 45.0, 1.5, true),    // a reversal: 2.36, over 2
        (nan, 0.0, 3.0, false),              // no output
    ];
    for (state, roll_deg, p, clipped) in cases {
        let mut config = CopterStabilizerConfig::default();
        config.attitude.roll_gains = Gains { p, i: 0.0, d: 0.0 };
        let mut stabilizer = CopterStabilizer::new(config);
        stabilizer.prime(&state);
        let setpoint = Setpoint::Attitude(AttitudeSetpoint {
            roll_rad: roll_deg.to_radians(),
            thrust: 0.5,
            ..Default::default()
        });
        stabilizer.stabilize(0.004, &setpoint, &state);
        check!(
            stabilizer.clipped.rates[0] == clipped,
            "{state:?}, {roll_deg}°, P {p}"
        );
    }
}

/// Resting 3° off level (the yaw rate loop on a steady 0.1 rad/s too), a flying setpoint lets
/// the I terms build the moments up over time, even at zero thrust (the altitude loop shedding a
/// climb, #326); an idle or lifting-off one (whatever its thrust) keeps them out, so the moments
/// stay at what P alone gives (#985).
#[test]
fn idle_setpoint_keeps_the_integrals_from_winding_up() {
    let resting = VehicleState {
        attitude: UnitQuaternion::from_euler_angles(0.0, 3.0_f32.to_radians(), 0.0),
        ..Default::default()
    };
    let attitude = |thrust, idle| {
        Setpoint::Attitude(AttitudeSetpoint {
            thrust,
            idle,
            ..Default::default()
        })
    };
    let rate = |thrust, idle| {
        Setpoint::Rate(RateSetpoint {
            yaw_rate: 0.1,
            thrust,
            idle,
            ..Default::default()
        })
    };
    let body_rate = |thrust, idle| {
        Setpoint::BodyRate(BodyRateSetpoint {
            yaw_radps: 0.1,
            thrust,
            idle,
            ..Default::default()
        })
    };
    let lifting_off = |thrust| {
        Setpoint::Attitude(AttitudeSetpoint {
            thrust,
            lifting_off: true,
            ..Default::default()
        })
    };
    // (setpoint, moment axis, integrals build)
    let cases = [
        (lifting_off(0.5), 1, false),
        (lifting_off(0.0), 1, false),
        (lifting_off(1.0), 1, false),
        (lifting_off(f32::NAN), 1, false),
        (lifting_off(f32::INFINITY), 1, false),
        (lifting_off(f32::NEG_INFINITY), 1, false),
        (attitude(0.5, false), 1, true),
        (attitude(0.0, false), 1, true),
        (attitude(f32::NAN, false), 1, true),
        (attitude(0.03, true), 1, false),
        (attitude(0.0, true), 1, false),
        (attitude(f32::NAN, true), 1, false),
        (rate(0.5, false), 2, true),
        (rate(0.0, false), 2, true),
        (rate(0.03, true), 2, false),
        (body_rate(0.0, false), 2, true),
        (body_rate(0.03, true), 2, false),
    ];
    for (setpoint, axis, builds) in cases {
        let mut stabilizer = setup_controller();
        stabilizer.prime(&resting);
        let first = stabilizer.stabilize(0.004, &setpoint, &resting).moments[axis];
        let mut last = first;
        for _ in 0..500 {
            last = stabilizer.stabilize(0.004, &setpoint, &resting).moments[axis];
        }
        let grew = (last - first).abs() > 0.01;
        assert!(grew == builds, "{setpoint:?}: {first} → {last}");
    }
}

/// Ground idle holds the integrals a flight built and keeps them out of the moments: the
/// moments are what a stabilizer with no integrals gives, the integrals come back unchanged
/// however long the idle lasts, and the next flying tick picks the trim up where it left off
/// (#397, #443). Resting 3° nose up with the yaw rate loop asked for 0.1 rad/s, a flight builds
/// a pitch trim in the attitude and rate loops and a yaw trim in the rate loop.
#[test]
fn idle_holds_the_integrals_out_of_the_moments() {
    let resting = VehicleState {
        attitude: UnitQuaternion::from_euler_angles(0.0, 3.0_f32.to_radians(), 0.0),
        ..Default::default()
    };
    let attitude = |idle| {
        Setpoint::Attitude(AttitudeSetpoint {
            thrust: 0.5,
            idle,
            ..Default::default()
        })
    };
    let rate = |idle| {
        Setpoint::Rate(RateSetpoint {
            yaw_rate: 0.1,
            thrust: 0.5,
            idle,
            ..Default::default()
        })
    };
    let body_rate = |idle| {
        Setpoint::BodyRate(BodyRateSetpoint {
            yaw_radps: 0.1,
            thrust: 0.5,
            idle,
            ..Default::default()
        })
    };
    // (case, flying setpoint, idle setpoint, moment axis the trim shows on)
    let cases = [
        ("attitude", attitude(false), attitude(true), 1),
        ("rate", rate(false), rate(true), 2),
        ("body rate", body_rate(false), body_rate(true), 2),
    ];
    let integrals = |stabilizer: &CopterStabilizer| {
        let attitude = stabilizer.attitude.integral();
        [
            stabilizer.body_rate.integral_term(0),
            stabilizer.body_rate.integral_term(1),
            stabilizer.body_rate.integral_term(2),
            attitude.x,
            attitude.y,
            stabilizer.yaw.integral(),
        ]
    };
    for (case, flying, idle, axis) in cases {
        let mut stabilizer = setup_controller();
        stabilizer.prime(&resting);
        for _ in 0..500 {
            stabilizer.stabilize(0.004, &flying, &resting);
        }
        let flying_moment = stabilizer.stabilize(0.004, &flying, &resting).moments[axis];
        let built = integrals(&stabilizer);
        check!(
            built.iter().any(|i| i.abs() > 0.01),
            "{case}: built {built:?}"
        );

        let mut fresh = setup_controller();
        fresh.prime(&resting);
        for _ in 0..500 {
            let held = stabilizer.stabilize(0.004, &idle, &resting).moments;
            let without = fresh.stabilize(0.004, &idle, &resting).moments;
            assert!(
                (held - without).amax() < 1e-6,
                "{case}: {held} vs {without}"
            );
        }
        check!(integrals(&stabilizer) == built, "{case}");

        let resumed = stabilizer.stabilize(0.004, &flying, &resting).moments[axis];
        check!(
            (resumed - flying_moment).abs() < 0.01,
            "{case}: {resumed} after the idle, {flying_moment} before"
        );
    }
}

/// A setpoint reads lifting off from a copter attitude's mark or a blend's hover; no other
/// setpoint carries one.
#[test]
fn a_setpoint_is_lifting_off_from_its_attitude_or_a_blends_hover() {
    let lifting = AttitudeSetpoint {
        lifting_off: true,
        ..Default::default()
    };
    // (case, setpoint, lifting off)
    let rows = [
        ("attitude", Setpoint::Attitude(lifting), true),
        (
            "attitude unmarked",
            Setpoint::Attitude(AttitudeSetpoint::default()),
            false,
        ),
        (
            "blend hover",
            Setpoint::Blend(crate::BlendSetpoint {
                hover: lifting,
                ..Default::default()
            }),
            true,
        ),
        ("blend unmarked", Setpoint::Blend(Default::default()), false),
        ("rate", Setpoint::Rate(RateSetpoint::default()), false),
        (
            "body rate",
            Setpoint::BodyRate(BodyRateSetpoint::default()),
            false,
        ),
        ("plane", Setpoint::Plane(Default::default()), false),
        (
            "plane rate",
            Setpoint::PlaneRate(BodyRateSetpoint::default()),
            false,
        ),
    ];
    for (case, setpoint, expected) in rows {
        check!(setpoint.lifting_off() == expected, "{case}");
    }
}

/// Lifting off holds the integrals a flight built still but flies on them: resting 3° nose up,
/// where integrating would wind the pitch trim further, every lifting-off tick gives the same
/// moments, carrying the trim (unlike a stabilizer with no integrals), the integrals come back
/// unchanged, and the next flying tick picks the trim up where it left off (#397, #985).
#[test]
fn lifting_off_holds_the_integrals_still_in_the_moments() {
    let resting = VehicleState {
        attitude: UnitQuaternion::from_euler_angles(0.0, 3.0_f32.to_radians(), 0.0),
        ..Default::default()
    };
    let setpoint = |lifting_off| {
        Setpoint::Attitude(AttitudeSetpoint {
            thrust: 0.5,
            lifting_off,
            ..Default::default()
        })
    };
    let (flying, lifting_off) = (setpoint(false), setpoint(true));
    let integrals = |stabilizer: &CopterStabilizer| {
        let attitude = stabilizer.attitude.integral();
        [
            stabilizer.body_rate.integral_term(0),
            stabilizer.body_rate.integral_term(1),
            stabilizer.body_rate.integral_term(2),
            attitude.x,
            attitude.y,
            stabilizer.yaw.integral(),
        ]
    };
    let mut stabilizer = setup_controller();
    stabilizer.prime(&resting);
    for _ in 0..500 {
        stabilizer.stabilize(0.004, &flying, &resting);
    }
    let flying_moment = stabilizer.stabilize(0.004, &flying, &resting).moments.y;
    let built = integrals(&stabilizer);
    check!(built[1].abs() > 0.01, "built {built:?}");

    let mut fresh = setup_controller();
    fresh.prime(&resting);
    let first = stabilizer.stabilize(0.004, &lifting_off, &resting).moments;
    let untrimmed = fresh.stabilize(0.004, &lifting_off, &resting).moments;
    check!(
        (first.y - untrimmed.y).abs() > 0.01,
        "{first} vs {untrimmed}"
    );
    for _ in 0..500 {
        let held = stabilizer.stabilize(0.004, &lifting_off, &resting).moments;
        assert!((held - first).amax() < 1e-6, "{held} vs {first}");
    }
    check!(integrals(&stabilizer) == built);

    let resumed = stabilizer.stabilize(0.004, &flying, &resting).moments.y;
    check!(
        (resumed - flying_moment).abs() < 0.01,
        "{resumed} after the liftoff, {flying_moment} before"
    );
}

/// Lifting off, the yaw rate loop moves the yaw moment at most `liftoff_yaw_limit` off its trim
/// (the yaw trim plus the held yaw I term), whatever the vehicle's yaw rate or heading error: a
/// foot the ground holds is a pivot, and the loop's answer to the turn it makes takes lift from
/// the motor that must raise that foot (#985). A limit of 0 flies the trim alone. Roll and pitch
/// fly as on any attitude tick, and an idle mark wins over a lifting-off one.
#[test]
fn a_liftoff_caps_the_yaw_moment_off_its_trim() {
    const TRIM: f32 = 0.2;
    const LIMIT: f32 = 0.1;
    let setpoint = |lifting_off, idle| {
        Setpoint::Attitude(AttitudeSetpoint {
            roll_rad: 0.1,
            heading_rad: 1.0,
            thrust: 0.5,
            lifting_off,
            idle,
            ..Default::default()
        })
    };
    // A flight that built a yaw I term, the trim the next liftoff holds.
    let flown = |limit| {
        let mut config = setup_controller().config;
        config.body_rate.yaw_trim = TRIM;
        config.liftoff_yaw_limit = limit;
        let mut stabilizer = CopterStabilizer::new(config);
        // Slow enough that the moment stays clear of its clip, where the I term stops growing.
        let yawing = Setpoint::Rate(RateSetpoint {
            yaw_rate: 0.02,
            thrust: 0.5,
            ..Default::default()
        });
        for _ in 0..1000 {
            stabilizer.stabilize(0.004, &yawing, &VehicleState::default());
        }
        stabilizer
    };
    let yaw_integral = flown(LIMIT).body_rate.integral_term(2);
    check!(yaw_integral.abs() > 0.01, "built {yaw_integral}");
    let held_trim = TRIM + yaw_integral;
    // Capped above and below the held trim.
    let (above, below) = (Some(held_trim + LIMIT), Some(held_trim - LIMIT));
    // A NaN or infinite yaw rate gives the rate loop no yaw moment, 0: capped, below the trim.
    // (case, yaw rate rad/s, lifting off, idle, limit, yaw moment; None: the flying tick's)
    let cases = [
        ("still", 0.0, true, false, LIMIT, above),
        // Past the heading loop's rate toward its target, so the loop answers left.
        ("turning right", 5.0, true, false, LIMIT, below),
        ("turning left", -0.5, true, false, LIMIT, above),
        ("spinning", 100.0, true, false, LIMIT, below),
        ("NaN rate", f32::NAN, true, false, LIMIT, below),
        ("+inf rate", f32::INFINITY, true, false, LIMIT, below),
        ("-inf rate", f32::NEG_INFINITY, true, false, LIMIT, below),
        ("limit 0", 0.5, true, false, 0.0, Some(held_trim)),
        ("limit 1", 0.5, true, false, 1.0, None),
        ("flying", 0.5, false, false, LIMIT, None),
        ("idle and lifting off", 0.5, true, true, LIMIT, None),
    ];
    for (case, yaw_radps, lifting_off, idle, limit, expected) in cases {
        let state = VehicleState {
            angular_velocity_radps: Vec3::new(0.0, 0.0, yaw_radps),
            ..Default::default()
        };
        let mut stabilizer = flown(limit);
        let mut twin = flown(limit);
        let moments = stabilizer
            .stabilize(0.004, &setpoint(lifting_off, idle), &state)
            .moments;
        let flying = twin
            .stabilize(0.004, &setpoint(false, idle), &state)
            .moments;
        let expected = expected.unwrap_or(flying.z);
        check!(
            (moments.z - expected).abs() < 1e-6,
            "{case}: yaw moment {} against {expected}",
            moments.z
        );
        check!(moments.xy() == flying.xy(), "{case}: {moments} vs {flying}");
        // Lifting off or idle, the I term holds still.
        let yaw_i_now = stabilizer.body_rate.integral_term(2);
        check!(
            (yaw_i_now == yaw_integral) == (lifting_off || idle),
            "{case}: yaw I {yaw_i_now}"
        );
    }
}

/// Going idle snaps the heading target onto the vehicle's heading (guidance's ground idle), so
/// a landing that touched down short of its heading target drops the heading error to zero in
/// one tick. That drop isn't a yaw rate: the first idle tick's yaw moment is that of a
/// stabilizer with no history (#443).
#[test]
fn going_idle_onto_the_vehicles_heading_kicks_no_yaw() {
    let resting = VehicleState::default(); // heading 0
    let turning = Setpoint::Attitude(AttitudeSetpoint {
        heading_rad: 1.0,
        thrust: 0.5,
        ..Default::default()
    });
    let idle = Setpoint::Attitude(AttitudeSetpoint {
        heading_rad: 0.0,
        thrust: 0.5,
        idle: true,
        ..Default::default()
    });
    let mut stabilizer = setup_controller();
    stabilizer.prime(&resting);
    for _ in 0..10 {
        stabilizer.stabilize(0.004, &turning, &resting);
    }
    let mut fresh = setup_controller();
    fresh.prime(&resting);

    let kicked = stabilizer.stabilize(0.004, &idle, &resting).moments.z;
    let without = fresh.stabilize(0.004, &idle, &resting).moments.z;
    assert!((kicked - without).abs() < 1e-6, "{kicked} vs {without}");
}

/// Shooting up past a waypoint, guidance's altitude loop asks for zero thrust in the air; the
/// setpoint isn't idle, so the yaw trim the rate loop's I term holds survives it (#326).
#[test]
fn zero_thrust_in_flight_keeps_the_yaw_trim() {
    use crate::guidance::copter::{CopterGuidance, CopterGuidanceConfig};
    use crate::{ControlInput, FlightRegime, Guidance, WaypointCommand};

    let shooting_up = VehicleState {
        velocity_mps: Vec3::new(0.0, 0.0, 30.0),
        ..Default::default()
    };
    let mut stabilizer = setup_controller();
    stabilizer.prime(&shooting_up);
    // A yaw rate the vehicle doesn't reach builds a yaw trim in the rate loop's I term.
    let yawing = Setpoint::Rate(RateSetpoint {
        yaw_rate: 0.1,
        thrust: 0.5,
        ..Default::default()
    });
    for _ in 0..500 {
        stabilizer.stabilize(0.004, &yawing, &shooting_up);
    }
    let trim = stabilizer.body_rate.integral_term(2);
    assert!(trim > 0.01, "trim {trim}");

    let mut guidance = CopterGuidance::new(CopterGuidanceConfig::default());
    // Primed on the ground 10 m below: in flight.
    guidance.prime(&VehicleState {
        position_m: Vec3::new(0.0, 0.0, -10.0),
        ..shooting_up.clone()
    });
    let level_off = ControlInput::Waypoint(WaypointCommand::default());
    // Latched at rest, so the climb overtakes the target.
    guidance.guide(
        0.004,
        FlightRegime::Copter,
        &level_off,
        &VehicleState::default(),
    );
    let setpoint = guidance.guide(0.004, FlightRegime::Copter, &level_off, &shooting_up);
    assert!(setpoint.thrust() == 0.0 && !setpoint.idle(), "{setpoint:?}");

    stabilizer.stabilize(0.004, &setpoint, &shooting_up);
    let held = stabilizer.body_rate.integral_term(2);
    // One tick's integration (the heading-hold rate replaces the 0.1 yaw rate) moves it a little.
    approx::assert_relative_eq!(held, trim, max_relative = 0.01);
}

/// Far over in pitch (a tailsitter's hover view mid-transition, Euler roll and heading nearly
/// degenerate), holding the setpoint gives no moments, and a pitch-only error gives a
/// pitch-only moment: no roll or yaw leaks in.
#[test]
fn holds_and_corrects_pitch_far_over_without_cross_coupling() {
    let mut config = CopterStabilizerConfig::default();
    config.attitude.max_angles_rad = Vec2::new(PI / 4.0, 85f32.to_radians());
    // At least the 86.5° those caps combine to.
    config.attitude.righting_error_rad = 87f32.to_radians();
    let heading = 0.7;
    let at = |pitch_deg: f32| VehicleState {
        attitude: UnitQuaternion::from_euler_angles(0.0, pitch_deg.to_radians(), heading),
        ..Default::default()
    };
    let setpoint = |pitch_deg: f32| {
        Setpoint::Attitude(AttitudeSetpoint {
            pitch_rad: pitch_deg.to_radians(),
            heading_rad: heading,
            thrust: 0.5,
            ..Default::default()
        })
    };

    let held = CopterStabilizer::new(config).stabilize(0.004, &setpoint(-80.0), &at(-80.0));
    assert!(held.moments.norm() < 1e-4, "{held:?}");

    let corrected = CopterStabilizer::new(config).stabilize(0.004, &setpoint(-80.0), &at(-75.0));
    assert!(corrected.moments.y < -1e-3, "{corrected:?}");
    assert!(
        corrected.moments.x.abs() < 1e-4 && corrected.moments.z.abs() < 1e-4,
        "{corrected:?}"
    );
}

/// Absolute body rates fly as given, saturated to the full-scale rates, the same as the
/// matching stick fractions; a plane's setpoints are neutral.
#[test]
fn body_rates_match_stick_rates_and_plane_setpoints_are_neutral() {
    use crate::{BodyRateSetpoint, PlaneSetpoint};

    let config = CopterStabilizerConfig::default(); // full scale 3 rad/s
    let state = VehicleState::default();
    // (absolute rad/s, matching stick fraction)
    for (radps, fraction) in [(1.5, 0.5), (-3.0, -1.0), (6.0, 1.0), (f32::NAN, 0.0)] {
        let absolute = CopterStabilizer::new(config).stabilize(
            0.004,
            &Setpoint::BodyRate(BodyRateSetpoint {
                roll_radps: radps,
                yaw_radps: radps,
                thrust: 0.5,
                ..Default::default()
            }),
            &state,
        );
        let sticks = CopterStabilizer::new(config).stabilize(
            0.004,
            &Setpoint::Rate(RateSetpoint {
                roll_rate: fraction,
                yaw_rate: fraction,
                thrust: 0.5,
                ..Default::default()
            }),
            &state,
        );
        assert_eq!(absolute, sticks, "{radps}");
    }

    for setpoint in [
        Setpoint::Plane(PlaneSetpoint {
            roll_rad: 0.3,
            thrust: 0.6,
            ..Default::default()
        }),
        Setpoint::PlaneRate(BodyRateSetpoint {
            roll_radps: 1.0,
            thrust: 0.6,
            ..Default::default()
        }),
    ] {
        let out = CopterStabilizer::new(config).stabilize(0.004, &setpoint, &state);
        assert_eq!(out, ControlOutput::default(), "{setpoint:?}");
    }
}

/// A transition ramp's pitch saturates at ±90°, not `max_angles_rad` (#388); roll keeps its
/// limit. From 60° nose down with 45° limits: (roll°, pitch°, transition, sign of the pitch
/// moment if read, tilt flagged)
#[test]
fn transition_ramps_fly_pitch_past_the_tilt_limit() {
    let heading = 0.7;
    let state = VehicleState {
        attitude: UnitQuaternion::from_euler_angles(0.0, -60f32.to_radians(), heading),
        ..Default::default()
    };
    let cases = [
        (0.0, -70.0, true, Some(-1.0), false),
        (0.0, -70.0, false, Some(1.0), true),
        (0.0, -100.0, true, Some(-1.0), true),
        (0.0, f32::NAN, true, Some(1.0), false),
        (60.0, -60.0, true, None, true),
    ];
    for (roll_deg, pitch_deg, transition, pitch_sign, tilt) in cases {
        let setpoint = Setpoint::Attitude(AttitudeSetpoint {
            roll_rad: f32::to_radians(roll_deg),
            pitch_rad: f32::to_radians(pitch_deg),
            heading_rad: heading,
            thrust: 0.5,
            transition,
            idle: false,
            lifting_off: false,
        });
        let mut stabilizer = setup_controller();
        let output = stabilizer.stabilize(0.004, &setpoint, &state);
        let case = (roll_deg, pitch_deg, transition);
        if let Some(sign) = pitch_sign {
            check!(output.moments.y.signum() == sign, "{case:?}: {output:?}");
        }
        check!(stabilizer.saturation().tilt == tilt, "{case:?}");
    }
}

/// `limit_setpoint` gives the attitude the stabilizer flies: roll and pitch at the 45° limits,
/// pitch to ±90° through a transition ramp, NaN as level, the rest of the setpoint kept; other
/// setpoints as given. Rows: (roll°, pitch°, transition, expected roll°, pitch°).
#[test]
fn limit_setpoint_gives_the_attitude_it_flies() {
    let inf = f32::INFINITY;
    let cases = [
        (10.0, -20.0, false, 10.0, -20.0),
        (80.0, 0.0, false, 45.0, 0.0),
        (-80.0, -60.0, false, -45.0, -45.0),
        (45.0, 45.0, false, 45.0, 45.0),
        (0.0, -100.0, true, 0.0, -90.0),
        (60.0, -70.0, true, 45.0, -70.0),
        (f32::NAN, f32::NAN, false, 0.0, 0.0),
        (inf, -inf, false, 45.0, -45.0),
    ];
    let stabilizer = setup_controller();
    for (roll_deg, pitch_deg, transition, want_roll_deg, want_pitch_deg) in cases {
        let asked = AttitudeSetpoint {
            roll_rad: f32::to_radians(roll_deg),
            pitch_rad: f32::to_radians(pitch_deg),
            heading_rad: 0.7,
            thrust: 0.6,
            transition,
            idle: true,
            lifting_off: false,
        };
        let Setpoint::Attitude(flown) = stabilizer.limit_setpoint(&Setpoint::Attitude(asked))
        else {
            panic!("an attitude setpoint");
        };
        let case = (roll_deg, pitch_deg, transition);
        check!(
            (flown.roll_rad.to_degrees() - want_roll_deg).abs() < 1e-4,
            "{case:?}: {flown:?}"
        );
        check!(
            (flown.pitch_rad.to_degrees() - want_pitch_deg).abs() < 1e-4,
            "{case:?}: {flown:?}"
        );
        check!(
            flown
                == AttitudeSetpoint {
                    roll_rad: flown.roll_rad,
                    pitch_rad: flown.pitch_rad,
                    ..asked
                },
            "{case:?}: the rest kept"
        );
    }
    let rate = Setpoint::Rate(RateSetpoint {
        roll_rate: 9.0,
        ..Default::default()
    });
    check!(stabilizer.limit_setpoint(&rate) == rate);
}

/// The rate loop flies the body rates through the gyro filters: a 90 Hz vibration on the gyro
/// (the sim's robustness tone) moves the moments by 0.08 of the unfiltered P·amplitude through
/// the 40 Hz low-pass, on every axis, and a notch at the tone cuts roll and pitch by its 40 dB
/// and leaves yaw. Rows: (cutoff Hz, notch, largest moment over the last second per axis, as a
/// share of the unfiltered P·amplitude).
#[test]
fn the_rate_loop_flies_gyro_filtered_rates() {
    const DT: f32 = 0.004;
    const AMPLITUDE_RADPS: f32 = 0.1;
    let notch = NotchConfig {
        center_hz: 90.0,
        bandwidth_hz: 45.0,
        attenuation_db: 40.0,
    };
    let largest_moments = |cutoff_hz: f32, gyro_notch: NotchConfig| {
        let mut stabilizer = CopterStabilizer::new(CopterStabilizerConfig {
            body_rate: BodyRateControllerConfig {
                roll_gains: Gains {
                    p: 1.0,
                    i: 0.0,
                    d: 0.0,
                },
                pitch_gains: Gains {
                    p: 1.0,
                    i: 0.0,
                    d: 0.0,
                },
                yaw_gains: Gains {
                    p: 1.0,
                    i: 0.0,
                    d: 0.0,
                },
                max_integral: 1.0,
                yaw_max_integral: 1.0,
                yaw_trim: 0.0,
            },
            gyro_cutoff_hz: cutoff_hz,
            gyro_notch,
            ..Default::default()
        });
        let setpoint = Setpoint::BodyRate(BodyRateSetpoint::default());
        (0..500)
            .map(|tick| {
                let tone = AMPLITUDE_RADPS * (2.0 * PI * 90.0 * tick as f32 * DT).sin();
                let state = VehicleState {
                    angular_velocity_radps: Vec3::repeat(tone),
                    ..Default::default()
                };
                (tick, stabilizer.stabilize(DT, &setpoint, &state).moments)
            })
            .filter(|(tick, _)| *tick >= 250)
            .map(|(_, moments)| moments.abs())
            .fold(Vec3::zeros(), |most, moments| most.sup(&moments))
    };
    // (cutoff Hz, notch, share of P·amplitude per axis): a cutoff of 0 is off.
    let off = NotchConfig::default();
    let rows = [
        (0.0, off, Vec3::repeat(1.0)),
        (40.0, off, Vec3::repeat(0.08)),
        (0.0, notch, Vec3::new(0.01, 0.01, 1.0)),
    ];
    for (cutoff_hz, gyro_notch, shares) in rows {
        let moments = largest_moments(cutoff_hz, gyro_notch);
        check!(
            (moments / AMPLITUDE_RADPS - shares).amax() < 0.02,
            "{cutoff_hz} Hz, {gyro_notch:?}: {moments:?}"
        );
    }
}

/// `gyro_cutoff_hz` must be non-negative and finite; 0 turns the filter off.
#[test]
fn validate_checks_the_gyro_cutoff() {
    // (cutoff Hz, valid)
    for (cutoff_hz, valid) in [
        (0.0, true),
        (40.0, true),
        (-1.0, false),
        (f32::NAN, false),
        (f32::INFINITY, false),
    ] {
        let config = CopterStabilizerConfig {
            gyro_cutoff_hz: cutoff_hz,
            ..Default::default()
        };
        check!(config.validate().is_ok() == valid, "{cutoff_hz}");
    }
}

/// `liftoff_yaw_limit` must be in `[0, 1]` of normalized moment: 0 flies a liftoff's trim alone,
/// 1 leaves its yaw rate loop uncapped.
#[test]
fn validate_checks_the_liftoff_yaw_limit() {
    // (limit, valid)
    for (limit, valid) in [
        (0.0, true),
        (0.2, true),
        (1.0, true),
        (-0.01, false),
        (1.01, false),
        (f32::NAN, false),
        (f32::INFINITY, false),
        (f32::NEG_INFINITY, false),
    ] {
        let config = CopterStabilizerConfig {
            liftoff_yaw_limit: limit,
            ..Default::default()
        };
        check!(config.validate().is_ok() == valid, "{limit}");
    }
}
