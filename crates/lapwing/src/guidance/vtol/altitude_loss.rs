//! [`AltitudeLoss`]: whether a forward transition loses too much height.

use super::TransitionConfig;
use crate::{ControlInput, FlightMode, VehicleState};

#[cfg(test)]
mod tests;

/// Default [`TransitionConfig::altitude_loss_limit_m`], in m: 1.7 m past the most an ordinary
/// transition counted in moderate turbulence on the sim (13.3 m in a 6 m/s tailwind, 11.7 m in no
/// mean wind, at the default deceleration), so it ends none, and under PX4's 20 m
/// (`VT_QC_T_ALT_LOSS`). 12 m shortened hardly more dives (#1121).
pub const DEFAULT_ALTITUDE_LOSS_LIMIT_M: f32 = 15.0;

/// Default [`TransitionConfig::altitude_loss_decel_mps2`], in m/s², fit to the sim tailsitters'
/// dives (#1121): at 2 a gust in moderate turbulence counts 14 m, near the default limit, and
/// from 5 up the dives it shortens get fewer.
pub const DEFAULT_ALTITUDE_LOSS_DECEL_MPS2: f32 = 3.0;

/// How long plane flight is still watched after a forward transition completes, in seconds:
/// PX4's (`VtolType::isFrontTransitionAltitudeLoss`). A vehicle handed over diving goes on losing
/// height past the handover.
const WATCH_AFTER_S: f32 = 5.0;

/// Watches the height a forward transition loses, below the altitude it began at, while it runs
/// and for [`WATCH_AFTER_S`] of the plane flight after it. The guidance flying the transition asks
/// it every tick, and falls back to copter flight once the loss passes the limit.
///
/// A dive is still losing height when copter flight takes over, so the height lost so far says too
/// little too late: a limit on it alone hardly shortens one (#1121). The loss counted is the one
/// copter flight would end with, adding the height it takes to stop the sink.
///
/// Once in plane flight, a waypoint below the start is a descent to fly, not a loss, so the height
/// is measured from the waypoint instead. Only the current waypoint counts: one back at the start's
/// altitude inside the 5 s makes a loss of a descent flown to a lower one. And sticks or an
/// offboard attitude or rate choose their own height, so nothing is watched there (PX4 watches only
/// where it controls the altitude). The transition itself flies the same ramp whatever the input,
/// and is always watched.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct AltitudeLoss {
    /// The altitude the vehicle last had in copter flight, where a transition begins, in m.
    start_altitude_m: f32,
    /// Seconds of watching left once in plane flight.
    left_s: f32,
}

impl AltitudeLoss {
    /// Nothing to watch until a forward transition begins.
    pub(super) fn new() -> Self {
        AltitudeLoss {
            start_altitude_m: f32::NAN,
            left_s: 0.0,
        }
    }

    /// Whether the vehicle, flying `input` in `mode` (the last tick's), loses more height than
    /// [`altitude_loss_limit_m`](TransitionConfig::altitude_loss_limit_m). Call it every tick: it
    /// notes the altitude each transition begins at. An altitude that isn't finite loses nothing,
    /// and an unknown climb rate counts as none.
    pub(super) fn exceeds(
        &mut self,
        dt: f32,
        config: &TransitionConfig,
        mode: FlightMode,
        input: &ControlInput,
        state: &VehicleState,
    ) -> bool {
        let altitude_m = state.position_m.z;
        let reference_m = match mode {
            FlightMode::Copter => {
                self.start_altitude_m = altitude_m;
                self.left_s = WATCH_AFTER_S;
                return false;
            }
            FlightMode::ToPlane => self.start_altitude_m,
            FlightMode::Plane => {
                self.left_s -= dt;
                let ControlInput::Waypoint(waypoint) = input else {
                    return false;
                };
                // `min` passes over a NaN waypoint altitude.
                self.start_altitude_m.min(waypoint.altitude_m)
            }
            // Back in plane flight from here, it isn't the forward transition's height.
            FlightMode::ToCopter => {
                self.left_s = 0.0;
                return false;
            }
        };
        // Down is positive; `max` takes a NaN climb rate as 0.
        let sink_mps = (-state.velocity_mps.z).max(0.0);
        let to_stop_m = sink_mps * sink_mps / (2.0 * config.altitude_loss_decel_mps2);
        let lost_m = reference_m - altitude_m + to_stop_m;
        let limit_m = config.altitude_loss_limit_m;
        limit_m > 0.0 && self.left_s > 0.0 && lost_m.is_finite() && lost_m > limit_m
    }
}
