//! [`BackDeceleration`]: the nose-up that slows a quadplane's back transition.

use crate::VehicleState;

#[cfg(test)]
mod tests;

/// Slows a quadplane's back transition by pitching the nose up: the less it slows than the
/// target deceleration, the further the nose comes up, from the pitch it
/// began at to at most `pitch_max_rad`. With the pusher off only drag slows it, which a clean wing has too
/// little of: the Alia glided from 50 to 31 m/s in 28 s at pitch 0 (#496).
///
/// The pitch is an integral of the shortfall, as PX4's back transition flies it
/// (`FlightTaskTransition::computeBackTransitionTiltSetpoint`):
///
/// `pitch += gain · (target − deceleration) · dt`, clamped to `[0, pitch_max_rad]`,
///
/// with the deceleration measured along the ground velocity (positive slowing). A NaN
/// velocity or acceleration holds the pitch. Allocation-free, one square root per tick.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub(super) struct BackDeceleration {
    /// The nose-up flown, in radians, nose up positive.
    pitch_rad: f32,
}

impl BackDeceleration {
    /// From the pitch flown, `pitch_rad`, nose up positive: call as a back transition begins, so
    /// the nose doesn't drop to level first and swing back up. Nose down or NaN starts level;
    /// the first tick holds it to the limit.
    pub(super) fn start_from(&mut self, pitch_rad: f32) {
        // `max` takes the 0 for a NaN.
        self.pitch_rad = pitch_rad.max(0.0);
    }

    /// The pitch to fly this tick, in radians nose up: grown by `gain` (rad/s per m/s²) times
    /// how far the deceleration falls short of `target_mps2`, at most `pitch_max_rad`.
    pub(super) fn pitch_rad(
        &mut self,
        dt: f32,
        state: &VehicleState,
        target_mps2: f32,
        gain: f32,
        pitch_max_rad: f32,
    ) -> f32 {
        let deceleration_mps2 = ground_deceleration_mps2(state);
        if deceleration_mps2.is_finite() {
            let shortfall_mps2 = target_mps2 - deceleration_mps2;
            self.pitch_rad = (self.pitch_rad + gain * shortfall_mps2 * dt).max(0.0);
        }
        self.pitch_rad = self.pitch_rad.min(pitch_max_rad);
        self.pitch_rad
    }
}

/// The horizontal acceleration against the ground velocity, in m/s², positive slowing: 0 when
/// standing still (no direction to slow along), NaN when the velocity or acceleration is.
fn ground_deceleration_mps2(state: &VehicleState) -> f32 {
    let velocity_mps = state.velocity_mps.xy();
    let speed_mps = velocity_mps.norm();
    if speed_mps == 0.0 {
        return 0.0;
    }
    -state.acceleration_mps2.xy().dot(&velocity_mps) / speed_mps
}
