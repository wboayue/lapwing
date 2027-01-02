use assert2::check;

use super::*;
use crate::airframes;

fn model() -> QuadPlaneModel {
    airframes::quadplane().model
}

fn lift(lift: LiftRotors) -> QuadPlaneModel {
    QuadPlaneModel { lift, ..model() }
}

#[test]
fn accepts_the_airframe() {
    check!(model().validate() == Ok(()));
}

#[test]
fn rejects_out_of_range_parameters() {
    let rotors = model().lift;
    // (case, model, error)
    let cases = [
        (
            "wing",
            QuadPlaneModel {
                wing: FixedWingModel {
                    span_m: 0.0,
                    ..model().wing
                },
                ..model()
            },
            ModelError::NotPositive("span_m"),
        ),
        (
            "moment arm",
            lift(LiftRotors {
                moment_arm_m: 0.0,
                ..rotors
            }),
            ModelError::NotPositive("lift.moment_arm_m"),
        ),
        (
            "max thrust",
            lift(LiftRotors {
                max_thrust_n: f32::NAN,
                ..rotors
            }),
            ModelError::NotPositive("lift.max_thrust_n"),
        ),
        (
            "time constant",
            lift(LiftRotors {
                motor_time_constant_s: -0.05,
                ..rotors
            }),
            ModelError::NotPositive("lift.motor_time_constant_s"),
        ),
        (
            "yaw torque",
            lift(LiftRotors {
                yaw_torque_per_thrust_m: -0.01,
                ..rotors
            }),
            ModelError::Negative("lift.yaw_torque_per_thrust_m"),
        ),
        (
            "drag",
            lift(LiftRotors {
                drag_n_per_mps: f32::INFINITY,
                ..rotors
            }),
            ModelError::Negative("lift.drag_n_per_mps"),
        ),
        (
            "disc area",
            lift(LiftRotors {
                disc_area_m2: -1.0,
                ..rotors
            }),
            ModelError::Negative("lift.disc_area_m2"),
        ),
        (
            "slow lag's command",
            lift(LiftRotors {
                slow_lag: Some(SlowLag {
                    below_command: 0.0,
                    longest_s: 1.5,
                }),
                ..rotors
            }),
            ModelError::NotPositive("lift.slow_lag.below_command"),
        ),
        (
            "slow lag's longest",
            lift(LiftRotors {
                slow_lag: Some(SlowLag {
                    below_command: 0.6,
                    longest_s: f32::NAN,
                }),
                ..rotors
            }),
            ModelError::NotPositive("lift.slow_lag.longest_s"),
        ),
        (
            "edgewise arm",
            lift(LiftRotors {
                edgewise_pitch: Some(EdgewisePitch {
                    arm_m: f32::NAN,
                    half_mps: 10.0,
                }),
                ..rotors
            }),
            ModelError::NotFinite("lift.edgewise_pitch.arm_m"),
        ),
        (
            "edgewise airspeed",
            lift(LiftRotors {
                edgewise_pitch: Some(EdgewisePitch {
                    arm_m: 0.2,
                    half_mps: 0.0,
                }),
                ..rotors
            }),
            ModelError::NotPositive("lift.edgewise_pitch.half_mps"),
        ),
    ];
    for (case, model, error) in cases {
        check!(model.validate() == Err(error), "{case}");
    }
}

#[test]
fn accepts_zero_yaw_torque_and_drag() {
    let model = lift(LiftRotors {
        yaw_torque_per_thrust_m: 0.0,
        drag_n_per_mps: 0.0,
        ..model().lift
    });
    check!(model.validate() == Ok(()));
}

/// The lag grows as the rotor slows, between the rotor's own and the longest.
#[test]
fn a_slow_rotor_lags_longer() {
    let slow = SlowLag {
        below_command: 0.6,
        longest_s: 1.5,
    };
    // (running command, lag in s) for a rotor whose own lag is 0.2 s
    for (running, expected_s) in [(1.0, 0.2), (0.7, 0.2), (0.3, 0.4), (0.15, 0.8), (0.0, 1.5)] {
        let lag_s = slow.time_constant_s(0.2, running);
        check!((lag_s - expected_s).abs() < 1e-5, "at {running}: {lag_s}");
    }
    // A longest under the rotor's own lag adds none.
    let short = SlowLag {
        longest_s: 0.1,
        ..slow
    };
    check!(short.time_constant_s(0.2, 0.0) == 0.2);
}
