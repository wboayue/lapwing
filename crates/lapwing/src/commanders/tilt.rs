//! How far a copter is tilted, off its setpoint and off level: what the crash check
//! ([`super::crash`]) and the liftoff guard judge a copter by.

use core::f32::consts::PI;

use crate::controllers::{InvalidConfig, check};
use crate::math::{attitude_error, tilt_cosine};
use crate::{Setpoint, VehicleState};

/// The angle, in rad from 0 to π, between the body's thrust axis and the one `setpoint` asks
/// for, heading left out; `None` for a setpoint that isn't a copter attitude. A NaN roll or
/// pitch target is level, as the stabilizer reads it; a non-finite attitude gives NaN.
pub(super) fn tilt_error_rad(setpoint: &Setpoint, state: &VehicleState) -> Option<f32> {
    let Setpoint::Attitude(target) = setpoint else {
        return None;
    };
    let level_if_nan = |rad: f32| if rad.is_nan() { 0.0 } else { rad };
    let error = attitude_error(
        &state.attitude,
        level_if_nan(target.roll_rad),
        level_if_nan(target.pitch_rad),
        0.0,
    );
    Some(error.xy().norm())
}

/// The lean from level, in rad from 0 to π: the angle between the body's thrust axis and
/// straight up. NaN for a non-finite attitude.
pub(super) fn lean_rad(state: &VehicleState) -> f32 {
    libm::acosf(tilt_cosine(&state.attitude).clamp(-1.0, 1.0))
}

/// `Ok` when `value` is an angle in [0, π] rad.
pub(super) fn check_angle(field: &'static str, value: f32) -> Result<(), InvalidConfig> {
    check(field, (0.0..=PI).contains(&value), "in [0, π] rad")
}
