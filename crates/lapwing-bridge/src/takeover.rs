//! When a ground station takes control back from a mission: see [`Takeover`].

use std::time::{Duration, Instant};

use mavlink::common::*;

#[cfg(test)]
mod tests;

/// Stick speed, in normalized travel per second (a full axis is 2: −1 to 1), above which a stick
/// counts as moved on purpose. PX4's `MAN_OVERRIDE_SPD` default (`ManualControl`): moving a stick
/// half its range in about half a second.
const OVERRIDE_SPEED_PER_S: f32 = 1.0;

/// Samples in a row a stick must move past [`OVERRIDE_SPEED_PER_S`] the same way: PX4's
/// `MIN_SIGN_CONSECUTIVE`. A single jump (a dropped sample, noise) doesn't take over.
const MIN_SAMPLES_SAME_WAY: u8 = 3;

/// A gap between `MANUAL_CONTROL` samples past which the next starts over: no speed is read
/// across it. QGC sends at 25 Hz (`Joystick`'s update rate).
const MAX_SAMPLE_GAP: Duration = Duration::from_millis(500);

/// `MANUAL_CONTROL`'s full-scale axis value.
const AXIS_FULL_SCALE: f32 = 1000.0;

/// Decides whether a ground station's message is a deliberate act that takes control back from a
/// mission, as PX4 hands an auto mode back to the pilot on a moved stick:
///
/// - `MANUAL_CONTROL`: a stick (roll, pitch, yaw, or throttle) moving faster than
///   [`OVERRIDE_SPEED_PER_S`] for [`MIN_SAMPLES_SAME_WAY`] samples in a row. A stick held still,
///   centered or not (QGC's virtual joystick sends centered sticks the whole flight), never does.
///   Each axis is read from −1 to 1: x, y, and r over 1000, the throttle z (0 to 1000) about its
///   middle. An axis marked invalid (`INT16_MAX`) starts over.
/// - `SET_POSITION_TARGET_LOCAL_NED` and `SET_ATTITUDE_TARGET`: an offboard app commanding.
/// - `COMMAND_LONG` arm or disarm, land, or VTOL transition.
///
/// Every `MANUAL_CONTROL` is watched, mission or not, so a stick already moving when one starts
/// is read at once.
#[derive(Debug, Default)]
pub(crate) struct Takeover {
    /// The last `MANUAL_CONTROL`'s axes (x, y, z, r) and when it came.
    last: Option<(Instant, [Option<f32>; 4])>,
    /// Per axis, samples in a row moving fast: positive one way, negative the other.
    runs: [i8; 4],
}

impl Takeover {
    /// Whether `msg`, received at `now`, takes control back.
    pub(crate) fn takes_over(&mut self, msg: &MavMessage, now: Instant) -> bool {
        match msg {
            MavMessage::MANUAL_CONTROL(data) => self.sticks_moved(data, now),
            MavMessage::SET_POSITION_TARGET_LOCAL_NED(_) | MavMessage::SET_ATTITUDE_TARGET(_) => {
                true
            }
            MavMessage::COMMAND_LONG(data) => matches!(
                data.command,
                MavCmd::MAV_CMD_COMPONENT_ARM_DISARM
                    | MavCmd::MAV_CMD_NAV_LAND
                    | MavCmd::MAV_CMD_DO_VTOL_TRANSITION
            ),
            _ => false,
        }
    }

    /// Reads one `MANUAL_CONTROL` sample at `now`: whether a stick has moved fast long enough.
    fn sticks_moved(&mut self, data: &MANUAL_CONTROL_DATA, now: Instant) -> bool {
        let axes = [axis(data.x), axis(data.y), throttle(data.z), axis(data.r)];
        let previous = self.last.replace((now, axes));
        let Some((then, before)) = previous else {
            return false;
        };
        let dt_s = now.saturating_duration_since(then);
        if dt_s.is_zero() || dt_s > MAX_SAMPLE_GAP {
            self.runs = [0; 4];
            return false;
        }
        let dt_s = dt_s.as_secs_f32();
        let mut moved = false;
        for ((run, now_value), before_value) in self.runs.iter_mut().zip(axes).zip(before) {
            let speed_per_s = match (now_value, before_value) {
                (Some(now_value), Some(before_value)) => (now_value - before_value) / dt_s,
                _ => 0.0,
            };
            *run = match speed_per_s {
                s if s > OVERRIDE_SPEED_PER_S => (*run).max(0).saturating_add(1),
                s if s < -OVERRIDE_SPEED_PER_S => (*run).min(0).saturating_sub(1),
                _ => 0,
            };
            moved |= run.unsigned_abs() >= MIN_SAMPLES_SAME_WAY;
        }
        moved
    }
}

/// A stick axis from −1000 to 1000, as −1 to 1; `None` when marked invalid.
fn axis(value: i16) -> Option<f32> {
    (value != i16::MAX).then(|| f32::from(value) / AXIS_FULL_SCALE)
}

/// The throttle, 0 to 1000 with 500 centered, as −1 to 1; `None` when marked invalid.
fn throttle(value: i16) -> Option<f32> {
    let half_scale = AXIS_FULL_SCALE / 2.0;
    (value != i16::MAX).then(|| (f32::from(value) - half_scale) / half_scale)
}
