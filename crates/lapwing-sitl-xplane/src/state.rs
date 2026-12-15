//! [`vehicle_state`]: one [`XPlaneSample`] in the `VehicleState` frame contract.

use lapwing::nalgebra::{Quaternion, UnitQuaternion};
use lapwing::{Vec2, Vec3, VehicleState, euler_angles};

use crate::XPlaneSample;

#[cfg(test)]
mod tests;

/// Converts one X-Plane sample to the `VehicleState` frame contract (north/east/up, FRD body,
/// radians).
///
/// - **Attitude:** X-Plane's quaternion `q` as is: it rotates north-east-down to the body
///   frame with the same yaw-pitch-roll as `psi`/`theta`/`phi`, which is the contract's
///   attitude (xplane-bridge `design.md`, Spike findings: Quaternion). The Euler fields come
///   from it, so they always agree.
/// - **Body rates:** `P`, `Q`, `R` are already FRD (roll right, nose up, nose right); deg/s to
///   rad/s.
/// - **Position:** north and east from the OpenGL local frame (x east, z south) plus
///   `offset_m` (north, east), which [`LocalOrigin`](crate::LocalOrigin) keeps so position
///   stays continuous when X-Plane moves its local origin. Up is the elevation above mean sea
///   level, not `local_y`: the local frame is flat, its up straight up only at local (0, 0),
///   so the earth's surface falls d²/2R below it at horizontal distance d from there (R the
///   earth's radius; 30 m over 6 km of flight 56 km out, at Oceano).
/// - **Velocity, acceleration:** the local frame's (east, up, south) as north/east/up, with
///   the curvature's rate added to up: elevation's rate is `local_vy` + (r · v)/R, r the
///   horizontal local position and v the horizontal local velocity (0.4 m/s at 50 m/s,
///   56 km out, flying away from local (0, 0)). With it, up integrated over X-Plane's
///   simulator time follows elevation (#701). Acceleration's matching term, (|v|² + r · a)/R,
///   is left out: about 0.03 m/s² in a 20° bank 56 km out.
/// - **Airspeed:** true airspeed.
///
/// # Examples
///
/// ```
/// use lapwing::Vec2;
/// use lapwing_sitl_xplane::{XPlaneSample, vehicle_state};
///
/// // 3 m east and 4 m south of the local origin, 120 m above sea level.
/// let sample = XPlaneSample {
///     quaternion: [1.0, 0.0, 0.0, 0.0],
///     local_position_m: [3.0, 50.0, 4.0],
///     elevation_m: 120.0,
///     ..Default::default()
/// };
/// let state = vehicle_state(&sample, Vec2::zeros());
/// assert_eq!(state.position_m.x, -4.0);
/// assert_eq!(state.position_m.y, 3.0);
/// assert_eq!(state.position_m.z, 120.0);
/// ```
pub fn vehicle_state(sample: &XPlaneSample, offset_m: Vec2) -> VehicleState {
    let [w, x, y, z] = sample.quaternion;
    let attitude = UnitQuaternion::from_quaternion(Quaternion::new(w, x, y, z));
    let (roll_rad, pitch_rad, heading_rad) = euler_angles(&attitude);
    let north_east_m = local_north_east(sample.local_position_m) + offset_m;
    VehicleState {
        position_m: Vec3::new(north_east_m.x, north_east_m.y, sample.elevation_m),
        velocity_mps: north_east_up(sample.local_velocity_mps)
            + Vec3::new(0.0, 0.0, curvature_climb_mps(sample)),
        acceleration_mps2: north_east_up(sample.local_acceleration_mps2),
        attitude,
        angular_velocity_radps: Vec3::from(sample.body_rates_degps.map(f32::to_radians)),
        roll_rad,
        pitch_rad,
        heading_rad,
        airspeed_mps: Some(sample.true_airspeed_mps),
    }
}

/// The earth's mean radius, m.
const EARTH_RADIUS_M: f32 = 6_371_000.0;

/// How fast the earth's surface falls away below X-Plane's flat local frame under the
/// aircraft, m/s: the rate of d²/2R, d the horizontal distance from local (0, 0). Positive
/// flying away from it, where `local_vy` reads a climb short by this.
fn curvature_climb_mps(sample: &XPlaneSample) -> f32 {
    let [east_m, _, south_m] = sample.local_position_m;
    let [east_mps, _, south_mps] = sample.local_velocity_mps;
    // d·ḋ = r · v, horizontal.
    let distance_rate_m2ps = east_m * east_mps + south_m * south_mps;
    distance_rate_m2ps / EARTH_RADIUS_M
}

/// North and east of an OpenGL local vector (x east, y up, z south).
pub(crate) fn local_north_east([east, _, south]: [f32; 3]) -> Vec2 {
    Vec2::new(-south, east)
}

/// An OpenGL local vector (x east, y up, z south) as north/east/up.
fn north_east_up([east, up, south]: [f32; 3]) -> Vec3 {
    Vec3::new(-south, east, up)
}
