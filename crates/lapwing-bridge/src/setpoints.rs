//! What to fly, from the ground station or an offboard app: see [`SetpointService`].

use lapwing_link::lapwing::nalgebra::{Quaternion, UnitQuaternion};
use lapwing_link::lapwing::{
    AbsoluteAttitudeCommand, AbsoluteRateCommand, AltitudeHoldCommand, AttitudeCommand, Command,
    ControlInput, Vec2, WaypointCommand, euler_angles,
};
use lapwing_link::{Control, Uplink};
use log::debug;
use mavlink::common::*;

use crate::outbox::Outbox;

#[cfg(test)]
mod tests;

/// `MANUAL_CONTROL`'s full-scale axis value.
const AXIS_FULL_SCALE: f32 = 1000.0;

/// `SET_POSITION_TARGET_*`'s ignore bits for the position, all of which must be clear.
const POSITION_IGNORE: PositionTargetTypemask =
    PositionTargetTypemask::POSITION_TARGET_TYPEMASK_X_IGNORE
        .union(PositionTargetTypemask::POSITION_TARGET_TYPEMASK_Y_IGNORE)
        .union(PositionTargetTypemask::POSITION_TARGET_TYPEMASK_Z_IGNORE);
/// The ignore bits for the horizontal velocity, used when both are clear.
const VELOCITY_IGNORE: PositionTargetTypemask =
    PositionTargetTypemask::POSITION_TARGET_TYPEMASK_VX_IGNORE
        .union(PositionTargetTypemask::POSITION_TARGET_TYPEMASK_VY_IGNORE);

/// The ignore bit for the yaw, which is used when clear.
const YAW_IGNORE: PositionTargetTypemask =
    PositionTargetTypemask::POSITION_TARGET_TYPEMASK_YAW_IGNORE;

/// `SET_ATTITUDE_TARGET` type-mask bits the flight controller can't fly with: the throttle
/// must be included, and thrust must be the scalar `thrust`, not a vector.
const THRUST_UNSUPPORTED: AttitudeTargetTypemask =
    AttitudeTargetTypemask::ATTITUDE_TARGET_TYPEMASK_THROTTLE_IGNORE
        .union(AttitudeTargetTypemask::ATTITUDE_TARGET_TYPEMASK_THRUST_BODY_SET);

/// The ignore bit for the attitude: set, the target is body rates.
const ATTITUDE_IGNORE: AttitudeTargetTypemask =
    AttitudeTargetTypemask::ATTITUDE_TARGET_TYPEMASK_ATTITUDE_IGNORE;

/// The ignore bits for the body rates, all of which must be clear for a rate target.
const BODY_RATES_IGNORE: AttitudeTargetTypemask =
    AttitudeTargetTypemask::ATTITUDE_TARGET_TYPEMASK_BODY_ROLL_RATE_IGNORE
        .union(AttitudeTargetTypemask::ATTITUDE_TARGET_TYPEMASK_BODY_PITCH_RATE_IGNORE)
        .union(AttitudeTargetTypemask::ATTITUDE_TARGET_TYPEMASK_BODY_YAW_RATE_IGNORE);

/// Smallest `SET_ATTITUDE_TARGET` quaternion norm accepted; below it the rotation is
/// undefined.
const MIN_QUATERNION_NORM: f32 = 1e-6;

/// Translates setpoints into `Control::Command`s for the flight controller. It only
/// translates: arming is [`CommandService`](crate::commands::CommandService)'s, and the flight
/// controller decides when a stream has gone stale.
///
/// - `MANUAL_CONTROL` (QGC's joystick or virtual joystick, 25 Hz) → sticks: roll = y, pitch =
///   −x (stick forward, x > 0, is nose down), yaw = r, each divided by 1000. The throttle z
///   (0 to 1000, QGC `JoystickThumbPad.qml`'s `calculateYAxis`) is read per [`ThrottleMode`]:
///   as climb rate, an altitude hold with climb = (z − 500) / 500, so the virtual joystick's
///   centered stick holds the height (`Copter::get_pilot_desired_climb_rate_ms` reads mid
///   stick the same way); as thrust, an attitude command with throttle = z / 1000. An axis
///   marked invalid (`INT16_MAX`) is NaN, which the flight controller treats as neutral (its
///   input policy): a held height, or no thrust. Buttons are ignored.
/// - `SET_POSITION_TARGET_LOCAL_NED` in `MAV_FRAME_LOCAL_NED` → a waypoint: north and east from
///   x and y, altitude from −z, and the horizontal velocity as its fly-through velocity when
///   the type mask includes it, and `yaw` (radians from north) as its heading when the mask
///   includes it. The position must be included; acceleration and yaw rate are ignored. The
///   message has no speed, so the waypoint's cruise speed is
///   `offboard_speed_mps`. Any other frame, or a mask without the position, is dropped (the
///   message has no ack) and logged at debug level.
/// - `SET_ATTITUDE_TARGET` (offboard apps), with `thrust` as collective thrust (0 to 1, as
///   PX4's `MavlinkReceiver::handle_message_set_attitude_target` reads it):
///   - attitude included → an absolute attitude: roll, pitch, and heading from the quaternion
///     `q` (`[w, x, y, z]`, body FRD from local NED, normalized here). Body rates are ignored
///     whatever the mask says (the flight controller has no rate feedforward). A non-finite
///     or zero quaternion is dropped.
///   - attitude ignored → absolute body rates: `body_roll_rate`, `body_pitch_rate`, and
///     `body_yaw_rate` in rad/s about body FRD (roll right, nose up, nose right positive), as
///     MAVSDK's `Offboard::set_attitude_rate` sends them; `q` is not read. All three must be
///     included, as ArduPilot's `GCS_MAVLINK_Copter::handle_message_set_attitude_target`
///     requires: a mask that ignores any is dropped. Rates pass through as given; the flight
///     controller saturates them (NaN as zero).
///
///   A mask that ignores the throttle or sets `THRUST_BODY_SET`, or a non-finite `thrust`, is
///   dropped. Every drop is logged at debug level.
///
/// A joystick and an offboard app sending at once both go through; the last message wins.
#[derive(Debug)]
pub(crate) struct SetpointService {
    offboard_speed_mps: f32,
    throttle: ThrottleMode,
}

/// What a ground station's `MANUAL_CONTROL` throttle (z) means; `--throttle`.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, clap::ValueEnum)]
pub enum ThrottleMode {
    /// A climb rate: centered holds the height (`ControlInput::AltitudeHold`). For a sprung
    /// stick, as QGC's virtual joystick's is by default (`virtualJoystickAutoCenterThrottle`).
    #[default]
    Climb,
    /// Collective thrust, bottom to top (`ControlInput::Attitude`). For a stick that stays
    /// where it's left.
    Thrust,
}

impl SetpointService {
    /// Flies position targets at most `offboard_speed_mps`, and reads the joystick's throttle
    /// as `throttle`.
    pub(crate) fn new(offboard_speed_mps: f32, throttle: ThrottleMode) -> Self {
        Self {
            offboard_speed_mps,
            throttle,
        }
    }

    /// `MANUAL_CONTROL`: sticks for an attitude command.
    pub(crate) fn on_manual_control(&self, data: &MANUAL_CONTROL_DATA, out: &mut Outbox) {
        let (roll, pitch, yaw) = (axis(data.y), -axis(data.x), axis(data.r));
        let input = match self.throttle {
            ThrottleMode::Climb => ControlInput::AltitudeHold(AltitudeHoldCommand {
                climb: 2.0 * axis(data.z) - 1.0,
                roll,
                pitch,
                yaw,
            }),
            ThrottleMode::Thrust => ControlInput::Attitude(AttitudeCommand {
                throttle: axis(data.z),
                roll,
                pitch,
                yaw,
            }),
        };
        send(input, out);
    }

    /// `SET_ATTITUDE_TARGET`: an absolute attitude, or absolute body rates when the attitude
    /// is ignored, if the mask (and the quaternion, for an attitude) is supported.
    pub(crate) fn on_attitude_target(&self, data: &SET_ATTITUDE_TARGET_DATA, out: &mut Outbox) {
        // A NaN thrust reads as idle on the flight controller (its input policy), which an app
        // never means mid-flight.
        let input = if data.type_mask.intersects(THRUST_UNSUPPORTED) || !data.thrust.is_finite() {
            None
        } else if data.type_mask.contains(ATTITUDE_IGNORE) {
            absolute_rate(data)
        } else {
            absolute_attitude(data)
        };
        match input {
            Some(input) => send(input, out),
            None => debug!(
                "dropped attitude target with mask {:?}, quaternion {:?}, thrust {}",
                data.type_mask, data.q, data.thrust
            ),
        }
    }

    /// `SET_POSITION_TARGET_LOCAL_NED`: a waypoint, if the frame and mask are supported.
    pub(crate) fn on_position_target(
        &self,
        data: &SET_POSITION_TARGET_LOCAL_NED_DATA,
        out: &mut Outbox,
    ) {
        if data.coordinate_frame != MavFrame::MAV_FRAME_LOCAL_NED {
            debug!("dropped position target in {:?}", data.coordinate_frame);
            return;
        }
        if data.type_mask.intersects(POSITION_IGNORE) {
            debug!(
                "dropped position target without a position: {:?}",
                data.type_mask
            );
            return;
        }
        let velocity_mps =
            (!data.type_mask.intersects(VELOCITY_IGNORE)).then(|| Vec2::new(data.vx, data.vy));
        let heading_rad = (!data.type_mask.intersects(YAW_IGNORE)).then_some(data.yaw);
        send(
            ControlInput::Waypoint(WaypointCommand {
                position_m: Vec2::new(data.x, data.y),
                velocity_mps,
                altitude_m: -data.z,
                cruise_speed_mps: self.offboard_speed_mps,
                heading_rad,
                next_position_m: None,
            }),
            out,
        );
    }
}

/// A `MANUAL_CONTROL` axis normalized to [-1, 1] (not clamped: the flight controller
/// saturates); NaN when marked invalid.
fn axis(value: i16) -> f32 {
    if value == i16::MAX {
        return f32::NAN;
    }
    f32::from(value) / AXIS_FULL_SCALE
}

/// `data`'s body rates and thrust; `None` unless the mask includes all three rates.
fn absolute_rate(data: &SET_ATTITUDE_TARGET_DATA) -> Option<ControlInput> {
    if data.type_mask.intersects(BODY_RATES_IGNORE) {
        return None;
    }
    Some(ControlInput::AbsoluteRate(AbsoluteRateCommand {
        roll_radps: data.body_roll_rate,
        pitch_radps: data.body_pitch_rate,
        yaw_radps: data.body_yaw_rate,
        thrust: data.thrust,
    }))
}

/// `data`'s attitude as angles, and its thrust; `None` when the quaternion has no rotation.
fn absolute_attitude(data: &SET_ATTITUDE_TARGET_DATA) -> Option<ControlInput> {
    let attitude = unit_quaternion(data.q)?;
    let (roll_rad, pitch_rad, heading_rad) = euler_angles(&attitude);
    Some(ControlInput::AbsoluteAttitude(AbsoluteAttitudeCommand {
        roll_rad,
        pitch_rad,
        heading_rad,
        thrust: data.thrust,
    }))
}

/// MAVLink's `[w, x, y, z]` quaternion, normalized; `None` when it has no rotation (a
/// non-finite or zero component set).
fn unit_quaternion([w, x, y, z]: [f32; 4]) -> Option<UnitQuaternion<f32>> {
    let q = Quaternion::new(w, x, y, z);
    if !q.coords.iter().all(|c| c.is_finite()) {
        return None;
    }
    UnitQuaternion::try_new(q, MIN_QUATERNION_NORM)
}

/// Queues `input` for the flight controller.
fn send(input: ControlInput, out: &mut Outbox) {
    out.to_fc.push(uplink(input));
}

/// `input` as a command for the flight controller. The command's `arm` is ignored there
/// (arming is `Control::Arm`'s), so it is left `false`.
pub(crate) fn uplink(input: ControlInput) -> Uplink {
    Uplink::Control(Control::Command(Command::new(false, input)))
}
