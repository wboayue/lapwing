//! The ground plane at `z = 0`: see [`contact`].

use core::f32::consts::PI;

use lapwing::nalgebra::UnitQuaternion;
use lapwing::{GRAVITY, Vec3, euler_angles};

use crate::body::Body;

#[cfg(test)]
mod tests;

/// What the ground needs to know about a body resting on it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Ground {
    /// The body's mass, in kg.
    pub mass_kg: f32,
    /// Friction coefficient against the ground (Coulomb, unitless).
    pub friction: f32,
    /// The body's attitude resting on the ground, relative to level with its heading kept:
    /// identity on landing gear, nose up for a tailsitter on its tail.
    pub rest: UnitQuaternion<f32>,
}

/// Keeps `body` from sinking below the ground after a step, and returns whether it rests on
/// it.
///
/// Touching the ground stops any sinking. While `lift_n`, the upward force from thrust and
/// lift, is less than the weight, the body rests: its landing gear (or tail) holds it at
/// `ground.rest` (heading kept, as ArduPilot's tailsitter ground model does,
/// `Aircraft::update_dynamics`), it stops turning, and Coulomb friction (`ground.friction`
/// times the weight the ground carries) slows its sliding over the step `h`. Once the lift
/// carries the weight it lifts off.
///
/// A body that comes down more than 90° from its rest attitude lies on its back instead:
/// `ground.rest` rolled 180°, heading kept, as RealFlight's Quail X4 lay at roll 178° after
/// a crash (#986). Pushing down on the ground, its thrust then presses it there.
///
/// The leveling (or the turn onto its back) is instant, not a modeled tip-over: the simulator
/// aims at plausible landings, takeoffs, and the rest after a crash, not at gear dynamics.
pub(crate) fn contact(body: &mut Body, ground: &Ground, lift_n: f32, h: f32) -> bool {
    // NED: above the ground is z < 0.
    if body.position_ned_m.z < 0.0 {
        return false;
    }
    body.position_ned_m.z = 0.0;
    body.velocity_ned_mps.z = body.velocity_ned_mps.z.min(0.0);

    let normal_n = ground.mass_kg * GRAVITY - lift_n;
    if normal_n <= 0.0 {
        return false;
    }

    // The heading of the rest frame: a tailsitter's nose-up body has none.
    let from_rest = body.attitude * ground.rest.inverse();
    let (_, _, heading_rad) = euler_angles(&from_rest);
    // Past 90° from the rest attitude, its thrust axis points below the horizon.
    let on_its_back = tilt_cosine(&from_rest) < 0.0;
    let roll_rad = if on_its_back { PI } else { 0.0 };
    body.attitude = UnitQuaternion::from_euler_angles(roll_rad, 0.0, heading_rad) * ground.rest;
    body.angular_velocity_radps = Vec3::zeros();
    body.velocity_ned_mps.z = 0.0;

    let sliding = body.velocity_ned_mps;
    let speed_mps = sliding.norm();
    if speed_mps > 0.0 {
        let slowdown_mps = ground.friction * normal_n / ground.mass_kg * h;
        body.velocity_ned_mps = sliding * ((speed_mps - slowdown_mps).max(0.0) / speed_mps);
    }
    true
}

/// The cosine of `attitude`'s tilt from level: `1` upright, `0` on its side, `−1` upside down.
fn tilt_cosine(attitude: &UnitQuaternion<f32>) -> f32 {
    let (x, y) = (attitude.i, attitude.j);
    1.0 - 2.0 * (x * x + y * y)
}
