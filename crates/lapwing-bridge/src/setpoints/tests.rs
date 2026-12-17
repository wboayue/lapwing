use assert2::check;

use lapwing_link::lapwing::wrap_angle;

use super::*;

fn sent(out: &Outbox) -> Vec<ControlInput> {
    out.to_fc
        .iter()
        .map(|u| match u {
            Uplink::Control(Control::Command(command)) => {
                check!(!command.arm, "arming is `Control::Arm`'s");
                command.input
            }
            other => panic!("expected a command, got {other:?}"),
        })
        .collect()
}

fn manual(x: i16, y: i16, z: i16, r: i16) -> MANUAL_CONTROL_DATA {
    MANUAL_CONTROL_DATA {
        target: 1,
        x,
        y,
        z,
        r,
        ..Default::default()
    }
}

/// In thrust mode, the throttle is collective thrust, bottom to top.
#[test]
fn maps_joystick_axes_to_attitude_sticks() {
    // (case, x, y, z, r, expected (throttle, roll, pitch, yaw))
    let cases = [
        ("centered, idle", 0, 0, 0, 0, (0.0, 0.0, 0.0, 0.0)),
        (
            "stick forward is nose down",
            1000,
            0,
            500,
            0,
            (0.5, 0.0, -1.0, 0.0),
        ),
        (
            "stick back is nose up",
            -500,
            0,
            500,
            0,
            (0.5, 0.0, 0.5, 0.0),
        ),
        (
            "right roll, right yaw",
            0,
            250,
            1000,
            -1000,
            (1.0, 0.25, 0.0, -1.0),
        ),
    ];
    for (case, x, y, z, r, (throttle, roll, pitch, yaw)) in cases {
        let mut out = Outbox::default();
        SetpointService::new(5.0, ThrottleMode::Thrust)
            .on_manual_control(&manual(x, y, z, r), &mut out);
        check!(
            sent(&out)
                == [ControlInput::Attitude(AttitudeCommand {
                    throttle,
                    roll,
                    pitch,
                    yaw,
                })],
            "{case}"
        );
    }
}

/// In climb mode (the default), the throttle is a climb rate: centered (z 500, the virtual
/// joystick released) holds, full up climbs, bottom sinks.
#[test]
fn maps_the_throttle_to_a_climb_rate() {
    // (case, x, y, z, r, expected (climb, roll, pitch, yaw))
    let cases = [
        ("centered holds", 0, 0, 500, 0, (0.0, 0.0, 0.0, 0.0)),
        ("full up climbs", 0, 0, 1000, 0, (1.0, 0.0, 0.0, 0.0)),
        ("bottom sinks", 0, 0, 0, 0, (-1.0, 0.0, 0.0, 0.0)),
        ("a quarter up", 0, 0, 625, 0, (0.25, 0.0, 0.0, 0.0)),
        (
            "attitude sticks as in thrust mode",
            1000,
            250,
            500,
            -1000,
            (0.0, 0.25, -1.0, -1.0),
        ),
    ];
    for (case, x, y, z, r, (climb, roll, pitch, yaw)) in cases {
        let mut out = Outbox::default();
        let service = SetpointService::new(5.0, ThrottleMode::default());
        service.on_manual_control(&manual(x, y, z, r), &mut out);
        check!(
            sent(&out)
                == [ControlInput::AltitudeHold(AltitudeHoldCommand {
                    climb,
                    roll,
                    pitch,
                    yaw,
                })],
            "{case}"
        );
    }
}

/// An axis marked invalid is NaN, which the flight controller centers: in climb mode an invalid
/// throttle holds the height.
#[test]
fn an_invalid_axis_is_nan() {
    let mut out = Outbox::default();
    let thrust = SetpointService::new(5.0, ThrottleMode::Thrust);
    thrust.on_manual_control(&manual(0, i16::MAX, 500, 0), &mut out);
    let [ControlInput::Attitude(sticks)] = sent(&out)[..] else {
        panic!("expected one attitude command");
    };
    check!(sticks.roll.is_nan());
    check!(sticks.throttle == 0.5);

    let mut out = Outbox::default();
    let climb = SetpointService::new(5.0, ThrottleMode::Climb);
    climb.on_manual_control(&manual(0, 0, i16::MAX, 0), &mut out);
    let [ControlInput::AltitudeHold(sticks)] = sent(&out)[..] else {
        panic!("expected one altitude hold");
    };
    check!(sticks.climb.is_nan());
}

fn target(frame: MavFrame, ignore: PositionTargetTypemask) -> SET_POSITION_TARGET_LOCAL_NED_DATA {
    SET_POSITION_TARGET_LOCAL_NED_DATA {
        target_system: 1,
        target_component: 1,
        coordinate_frame: frame,
        type_mask: ignore,
        x: 10.0,
        y: -4.0,
        z: -5.0, // NED: 5 m up
        vx: 1.0,
        vy: 2.0,
        vz: 3.0,
        yaw: 0.6,
        ..Default::default()
    }
}

#[test]
fn flies_local_ned_position_targets_as_waypoints() {
    use MavFrame::{MAV_FRAME_BODY_FRD, MAV_FRAME_GLOBAL, MAV_FRAME_LOCAL_NED as LOCAL};
    use PositionTargetTypemask as M;
    let accel_yaw = M::POSITION_TARGET_TYPEMASK_AX_IGNORE
        | M::POSITION_TARGET_TYPEMASK_AY_IGNORE
        | M::POSITION_TARGET_TYPEMASK_AZ_IGNORE
        | M::POSITION_TARGET_TYPEMASK_YAW_IGNORE
        | M::POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE;
    // (case, frame, ignored, expected (velocity, heading); None: dropped entirely)
    let cases = [
        (
            "position only",
            LOCAL,
            accel_yaw | VELOCITY_IGNORE,
            Some((None, None)),
        ),
        (
            "position and velocity",
            LOCAL,
            accel_yaw,
            Some((Some(Vec2::new(1.0, 2.0)), None)),
        ),
        (
            "acceleration, yaw, and yaw rate requested: yaw flown",
            LOCAL,
            VELOCITY_IGNORE,
            Some((None, Some(0.6))),
        ),
        (
            "acceleration and yaw rate requested: ignored",
            LOCAL,
            VELOCITY_IGNORE | M::POSITION_TARGET_TYPEMASK_YAW_IGNORE,
            Some((None, None)),
        ),
        ("no position", LOCAL, POSITION_IGNORE, None),
        (
            "no altitude",
            LOCAL,
            M::POSITION_TARGET_TYPEMASK_Z_IGNORE,
            None,
        ),
        ("body frame", MAV_FRAME_BODY_FRD, accel_yaw, None),
        ("global frame", MAV_FRAME_GLOBAL, accel_yaw, None),
    ];
    for (case, frame, ignore, expected) in cases {
        let mut out = Outbox::default();
        SetpointService::new(3.0, ThrottleMode::default())
            .on_position_target(&target(frame, ignore), &mut out);
        let inputs = sent(&out);
        match expected {
            None => {
                check!(inputs.is_empty(), "{case}: dropped");
            }
            Some((velocity_mps, heading_rad)) => {
                let [ControlInput::Waypoint(waypoint)] = inputs[..] else {
                    panic!("{case}: expected one waypoint, got {inputs:?}");
                };
                check!(waypoint.position_m == Vec2::new(10.0, -4.0), "{case}");
                check!(waypoint.altitude_m == 5.0, "{case}: altitude is up");
                check!(waypoint.velocity_mps == velocity_mps, "{case}");
                check!(waypoint.cruise_speed_mps == 3.0, "{case}");
                check!(waypoint.heading_rad == heading_rad, "{case}");
            }
        }
    }
}

fn attitude_target(q: [f32; 4], type_mask: AttitudeTargetTypemask) -> SET_ATTITUDE_TARGET_DATA {
    SET_ATTITUDE_TARGET_DATA {
        target_system: 1,
        target_component: 1,
        q,
        body_roll_rate: 0.5,
        body_pitch_rate: -0.5,
        body_yaw_rate: 1.0,
        thrust: 0.45,
        type_mask,
        ..Default::default()
    }
}

/// What `data` sends, or `None` if it was dropped.
fn attitude_target_sent(data: &SET_ATTITUDE_TARGET_DATA) -> Option<ControlInput> {
    let mut out = Outbox::default();
    SetpointService::new(5.0, ThrottleMode::default()).on_attitude_target(data, &mut out);
    match sent(&out)[..] {
        [] => None,
        [input] => Some(input),
        ref other => panic!("expected at most one command, got {other:?}"),
    }
}

/// The absolute attitude sent for `data`, or `None` if it was dropped.
fn sent_attitude(data: &SET_ATTITUDE_TARGET_DATA) -> Option<AbsoluteAttitudeCommand> {
    match attitude_target_sent(data)? {
        ControlInput::AbsoluteAttitude(command) => Some(command),
        other => panic!("expected an absolute attitude, got {other:?}"),
    }
}

#[test]
fn converts_attitude_target_quaternions_to_angles() {
    use std::f32::consts::{FRAC_1_SQRT_2, FRAC_PI_2, PI};
    let (s, c) = (0.15_f32.sin(), 0.15_f32.cos()); // half of 0.3 rad
    let combined = UnitQuaternion::from_euler_angles(0.2, -0.1, 2.5);
    let rates = AttitudeTargetTypemask::empty(); // rates "included": still ignored
    // (case, q [w, x, y, z], expected (roll, pitch, heading))
    let cases = [
        (
            "identity: level, north",
            [1.0, 0.0, 0.0, 0.0],
            (0.0, 0.0, 0.0),
        ),
        ("roll right", [c, s, 0.0, 0.0], (0.3, 0.0, 0.0)),
        ("nose up", [c, 0.0, s, 0.0], (0.0, 0.3, 0.0)),
        (
            "heading east",
            [FRAC_1_SQRT_2, 0.0, 0.0, FRAC_1_SQRT_2],
            (0.0, 0.0, FRAC_PI_2),
        ),
        ("heading south", [0.0, 0.0, 0.0, 1.0], (0.0, 0.0, PI)),
        (
            "combined",
            [combined.w, combined.i, combined.j, combined.k],
            (0.2, -0.1, 2.5),
        ),
        (
            "not unit: normalized",
            [2.0 * c, 2.0 * s, 0.0, 0.0],
            (0.3, 0.0, 0.0),
        ),
    ];
    for (case, q, (roll, pitch, heading)) in cases {
        let Some(command) = sent_attitude(&attitude_target(q, rates)) else {
            panic!("{case}: dropped");
        };
        check!(
            (command.roll_rad - roll).abs() < 1e-5,
            "{case}: {command:?}"
        );
        check!(
            (command.pitch_rad - pitch).abs() < 1e-5,
            "{case}: {command:?}"
        );
        check!(
            wrap_angle(command.heading_rad - heading).abs() < 1e-5,
            "{case}: {command:?}"
        );
        check!(command.thrust == 0.45, "{case}");
    }
}

#[test]
fn drops_attitude_targets_it_cant_fly() {
    use AttitudeTargetTypemask as M;
    let level = [1.0, 0.0, 0.0, 0.0];
    let rates = M::ATTITUDE_TARGET_TYPEMASK_BODY_ROLL_RATE_IGNORE
        | M::ATTITUDE_TARGET_TYPEMASK_BODY_PITCH_RATE_IGNORE
        | M::ATTITUDE_TARGET_TYPEMASK_BODY_YAW_RATE_IGNORE;
    // (case, q, mask, flown)
    let cases = [
        ("attitude and thrust, rates ignored", level, rates, true),
        ("rates requested: flown as angles", level, M::empty(), true),
        (
            "no attitude, no rates",
            level,
            rates | M::ATTITUDE_TARGET_TYPEMASK_ATTITUDE_IGNORE,
            false,
        ),
        (
            "no throttle",
            level,
            rates | M::ATTITUDE_TARGET_TYPEMASK_THROTTLE_IGNORE,
            false,
        ),
        (
            "thrust as a body vector",
            level,
            rates | M::ATTITUDE_TARGET_TYPEMASK_THRUST_BODY_SET,
            false,
        ),
        ("zero quaternion", [0.0; 4], rates, false),
        ("NaN quaternion", [f32::NAN, 0.0, 0.0, 0.0], rates, false),
        (
            "infinite quaternion",
            [f32::INFINITY, 0.0, 0.0, 0.0],
            rates,
            false,
        ),
    ];
    for (case, q, mask, flown) in cases {
        let command = sent_attitude(&attitude_target(q, mask));
        check!(command.is_some() == flown, "{case}: {command:?}");
    }
}

/// With the attitude ignored, the body rates are flown as given (body FRD, rad/s) with the
/// thrust, and the quaternion isn't read: MAVSDK's `set_attitude_rate` sends it zeroed.
#[test]
fn flies_attitude_ignored_targets_as_body_rates() {
    let ignore_attitude = AttitudeTargetTypemask::ATTITUDE_TARGET_TYPEMASK_ATTITUDE_IGNORE;
    // (case, q)
    let cases = [
        ("zero quaternion, as MAVSDK sends", [0.0; 4]),
        ("NaN quaternion", [f32::NAN, 0.0, 0.0, 0.0]),
        ("level quaternion", [1.0, 0.0, 0.0, 0.0]),
    ];
    for (case, q) in cases {
        let sent = attitude_target_sent(&attitude_target(q, ignore_attitude));
        check!(
            sent == Some(ControlInput::AbsoluteRate(AbsoluteRateCommand {
                roll_radps: 0.5,
                pitch_radps: -0.5,
                yaw_radps: 1.0,
                thrust: 0.45,
            })),
            "{case}"
        );
    }
}

/// Rates and a finite thrust pass through unsaturated, NaN rates included: the flight
/// controller saturates them and treats a NaN rate as zero (its input policy).
#[test]
fn passes_body_rates_through_as_given() {
    let data = SET_ATTITUDE_TARGET_DATA {
        body_roll_rate: f32::NAN,
        body_pitch_rate: f32::INFINITY,
        body_yaw_rate: -100.0,
        thrust: 1.5,
        ..attitude_target(
            [0.0; 4],
            AttitudeTargetTypemask::ATTITUDE_TARGET_TYPEMASK_ATTITUDE_IGNORE,
        )
    };
    let Some(ControlInput::AbsoluteRate(rates)) = attitude_target_sent(&data) else {
        panic!("expected absolute rates");
    };
    check!(rates.roll_radps.is_nan());
    check!(rates.pitch_radps == f32::INFINITY);
    check!(rates.yaw_radps == -100.0);
    check!(rates.thrust == 1.5);
}

/// A non-finite thrust is dropped on both paths: the flight controller would read a NaN as
/// idle.
#[test]
fn drops_targets_with_non_finite_thrust() {
    let ignore_attitude = AttitudeTargetTypemask::ATTITUDE_TARGET_TYPEMASK_ATTITUDE_IGNORE;
    let rates_ignored = AttitudeTargetTypemask::ATTITUDE_TARGET_TYPEMASK_BODY_ROLL_RATE_IGNORE
        | AttitudeTargetTypemask::ATTITUDE_TARGET_TYPEMASK_BODY_PITCH_RATE_IGNORE
        | AttitudeTargetTypemask::ATTITUDE_TARGET_TYPEMASK_BODY_YAW_RATE_IGNORE;
    // (case, mask, thrust)
    let cases = [
        ("attitude, NaN thrust", rates_ignored, f32::NAN),
        ("attitude, infinite thrust", rates_ignored, f32::INFINITY),
        ("rates, NaN thrust", ignore_attitude, f32::NAN),
        (
            "rates, -infinite thrust",
            ignore_attitude,
            f32::NEG_INFINITY,
        ),
    ];
    for (case, mask, thrust) in cases {
        let data = SET_ATTITUDE_TARGET_DATA {
            thrust,
            ..attitude_target([1.0, 0.0, 0.0, 0.0], mask)
        };
        let sent = attitude_target_sent(&data);
        check!(sent.is_none(), "{case}: {sent:?}");
    }
}

/// A rate target needs all three rates (as ArduPilot's
/// `GCS_MAVLINK_Copter::handle_message_set_attitude_target` does) and the scalar thrust.
#[test]
fn drops_rate_targets_it_cant_fly() {
    use AttitudeTargetTypemask as M;
    let ignore_attitude = M::ATTITUDE_TARGET_TYPEMASK_ATTITUDE_IGNORE;
    // (case, mask)
    let cases = [
        (
            "no roll rate",
            M::ATTITUDE_TARGET_TYPEMASK_BODY_ROLL_RATE_IGNORE,
        ),
        (
            "no pitch rate",
            M::ATTITUDE_TARGET_TYPEMASK_BODY_PITCH_RATE_IGNORE,
        ),
        (
            "no yaw rate",
            M::ATTITUDE_TARGET_TYPEMASK_BODY_YAW_RATE_IGNORE,
        ),
        ("no throttle", M::ATTITUDE_TARGET_TYPEMASK_THROTTLE_IGNORE),
        (
            "thrust as a body vector",
            M::ATTITUDE_TARGET_TYPEMASK_THRUST_BODY_SET,
        ),
    ];
    for (case, mask) in cases {
        let sent = attitude_target_sent(&attitude_target([0.0; 4], ignore_attitude | mask));
        check!(sent.is_none(), "{case}: {sent:?}");
    }
}
