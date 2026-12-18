//! Fixed-wing waypoint navigation for [`PlaneGuidance`](super::PlaneGuidance): L1 path
//! following and loiter (lateral acceleration → bank), and the altitude (→ pitch) and airspeed
//! (→ throttle) loops.
//!
//! The lateral guidance follows ArduPilot's L1 controller (`libraries/AP_L1_Control`,
//! `AP_L1_Control.cpp`), described, not copied: a reference point L1 ahead on the path, at
//! `L1 = damping · period · V / π`; the lateral acceleration toward it `4ζ²·V²/L1 · sin η`, η
//! the angle from the ground velocity to the line to that point; and the bank that holds it in
//! a level turn, `atan(a / g)`. Working from the ground velocity, a crosswind crab is flown, not
//! fought.

use core::f32::consts::FRAC_PI_2;

use crate::math::clamp_symmetric;
use crate::{GRAVITY, Vec2};

#[cfg(test)]
mod tests;

/// Below this ground speed the path has no course to compare against: wings level.
const MIN_GROUND_SPEED_MPS: f32 = 1.0;

/// The largest capture angle onto the path: the vehicle heads back at no more than 45°. Part
/// of the L1 law, not a tuning knob: ArduPilot fixes the same cap in code
/// (`AP_L1_Control::update_waypoint`, no `NAVL1_*` param); toward 90° the capture turns into
/// heading straight at the line, which overshoots it.
const MAX_CAPTURE_RAD: f32 = core::f32::consts::FRAC_PI_4;

/// The L1 distance and gain for a ground speed: `(L1, 4ζ²)`.
fn l1(ground_speed_mps: f32, period_s: f32, damping: f32) -> (f32, f32) {
    let distance_m = damping * period_s * ground_speed_mps / core::f32::consts::PI;
    (distance_m, 4.0 * damping * damping)
}

/// 2-D cross product (`a × b`, the z part): positive when `b` points right of `a` in
/// north/east coordinates.
fn cross(a: Vec2, b: Vec2) -> f32 {
    a.x * b.y - a.y * b.x
}

/// The lateral acceleration (m/s², right positive) that follows the line through `point_m`
/// along `direction` (north/east, any length), from `position_m` moving at `velocity_mps`
/// (ground). Zero below [`MIN_GROUND_SPEED_MPS`] or for a degenerate or non-finite input.
pub(crate) fn track_accel_mps2(
    position_m: Vec2,
    velocity_mps: Vec2,
    point_m: Vec2,
    direction: Vec2,
    period_s: f32,
    damping: f32,
) -> f32 {
    let Some(direction) = direction.try_normalize(1e-6) else {
        return 0.0;
    };
    let speed_mps = velocity_mps.norm();
    // NaN fails the comparison: no course.
    if speed_mps.is_nan() || speed_mps < MIN_GROUND_SPEED_MPS {
        return 0.0;
    }
    let (distance_m, gain) = l1(speed_mps, period_s, damping);
    // Right of the line is positive.
    let cross_track_m = cross(direction, position_m - point_m);
    // Head back toward the line, at most 45°, more the farther off it is.
    let capture_rad = libm::asinf((cross_track_m / distance_m).clamp(-1.0, 1.0))
        .clamp(-MAX_CAPTURE_RAD, MAX_CAPTURE_RAD);
    // The course relative to the line, right positive.
    let course_rad = libm::atan2f(cross(direction, velocity_mps), direction.dot(&velocity_mps));
    let eta_rad = clamp_symmetric(-capture_rad - course_rad, FRAC_PI_2);
    let accel = gain * speed_mps * speed_mps / distance_m * libm::sinf(eta_rad);
    if accel.is_finite() { accel } else { 0.0 }
}

/// How far before a waypoint, in meters, to turn onto the next leg, so the turn ends on it
/// rather than swinging past: the larger of two leads, capped at `max_distance_m`.
///
/// - **L1's lead:** the L1 distance at `ground_speed_mps`, scaled by the turn's angle over a
///   quarter turn (a 45° turn starts at half of it, 90° or more at all of it), as ArduPilot's
///   `AP_L1_Control::turn_distance` does, though ArduPilot caps the L1 distance before the
///   scaling and here the cap bounds the turn distance. About as far out as L1 needs to roll
///   onto the new line; it governs a plane that turns tighter than L1 converges.
/// - **The arc's lead:** where a circle flown at the bank cap leaves the incoming line to
///   meet the outgoing one tangentially, `R · tan(θ/2)`, with the turn radius
///   `R = V² / (g · tan(max_bank))` and θ the turn's angle, up to 90° (a sharper turn leads
///   by one radius, as L1's lead stops at a quarter turn: a sharp corner swings past the
///   next leg rather than pass its waypoint far wide). It governs a plane that turns wider
///   than L1: the Alia's 20° bank at 48 m/s turns on about 650 m, where L1's lead capped at
///   ArduPlane's 90 m `WP_RADIUS` swung it 650 m past the next leg (#899).
///
/// A straight leg isn't cut short (both leads are 0 straight on). `incoming` and `outgoing`
/// are the legs' unit directions (north, east); `max_bank_rad` is guidance's bank cap. Zero
/// for a NaN or negative ground speed, or a non-finite direction; a bank cap of 0 (no turn
/// radius) leaves L1's lead alone.
pub(crate) fn turn_distance_m(
    ground_speed_mps: f32,
    period_s: f32,
    damping: f32,
    max_bank_rad: f32,
    max_distance_m: f32,
    incoming: Vec2,
    outgoing: Vec2,
) -> f32 {
    let (l1_distance_m, _) = l1(ground_speed_mps, period_s, damping);
    let turn_rad = libm::atan2f(cross(incoming, outgoing), incoming.dot(&outgoing)).abs();
    // `clamp` keeps a NaN, which `min` would turn into a full quarter turn.
    let quarter_turns = (turn_rad / FRAC_PI_2).clamp(0.0, 1.0);
    let l1_lead_m = l1_distance_m * quarter_turns;
    let turn_radius_m = ground_speed_mps * ground_speed_mps / (GRAVITY * libm::tanf(max_bank_rad));
    // A turn past 90° leads by a quarter turn's arc, one radius: the full angle's lead grows
    // without bound toward a reversal, and would pass a sharp corner's waypoint hundreds of
    // meters wide (490 m at 175° on a 23 m radius). `clamp` keeps a NaN.
    let arc_turn_rad = turn_rad.clamp(0.0, FRAC_PI_2);
    let arc_lead_m = turn_radius_m * libm::tanf(arc_turn_rad / 2.0);
    // No bank (an infinite radius) gives no arc.
    let arc_lead_m = if arc_lead_m.is_finite() {
        arc_lead_m
    } else {
        0.0
    };
    // `max` takes the arc over a NaN L1 lead (a NaN direction leaves both 0 or NaN).
    let distance_m = l1_lead_m.max(arc_lead_m).min(max_distance_m);
    // NaN fails the comparisons: no turn ahead.
    if l1_distance_m >= 0.0 && distance_m >= 0.0 {
        distance_m
    } else {
        0.0
    }
}

/// The fastest ground speed, in m/s, a turn from here can reach: the airspeed plus the wind's
/// speed, the most a heading downwind adds. The wind is the ground velocity (north, east) less
/// the air velocity along `heading_rad` (from north, east positive), sideslip read as none. A
/// turn onto a downwind leg widens as it goes, so [`turn_distance_m`] sizes its arc for this:
/// a 10 m/s crosswind turned downwind swung the Alia 217 m past the next leg at its ground
/// speed, 26 m at this (#899). Without a valid airspeed, or for a non-finite heading or
/// velocity, the ground speed.
pub(crate) fn turn_ground_speed_mps(
    ground_velocity_mps: Vec2,
    airspeed_mps: Option<f32>,
    heading_rad: f32,
) -> f32 {
    let ground_speed_mps = ground_velocity_mps.norm();
    let Some(airspeed_mps) = airspeed_mps else {
        return ground_speed_mps;
    };
    let air_velocity_mps =
        Vec2::new(libm::cosf(heading_rad), libm::sinf(heading_rad)) * airspeed_mps;
    let wind_speed_mps = (ground_velocity_mps - air_velocity_mps).norm();
    let fastest_mps = airspeed_mps + wind_speed_mps;
    // Never below the ground speed (the triangle inequality); NaN fails: the ground speed.
    if fastest_mps >= ground_speed_mps {
        fastest_mps
    } else {
        ground_speed_mps
    }
}

/// The lateral acceleration (m/s², right positive) that holds a clockwise circle of
/// `radius_m` around `center_m`: the centripetal `V²/r` of the circle, plus L1 toward the
/// tangent at the nearest point of it (ArduPilot's loiter, `AP_L1_Control.cpp`, combines a
/// radial correction with the centripetal term). At the center there is no nearest point:
/// the centripetal term alone starts the turn.
pub(crate) fn loiter_accel_mps2(
    position_m: Vec2,
    velocity_mps: Vec2,
    center_m: Vec2,
    radius_m: f32,
    period_s: f32,
    damping: f32,
) -> f32 {
    let speed_mps = velocity_mps.norm();
    let slow = speed_mps.is_nan() || speed_mps < MIN_GROUND_SPEED_MPS;
    if slow || radius_m.is_nan() || radius_m <= 0.0 {
        return 0.0;
    }
    let centripetal = speed_mps * speed_mps / radius_m;
    let Some(outward) = (position_m - center_m).try_normalize(1e-3) else {
        return centripetal;
    };
    // Clockwise seen from above, north/east: from north, toward east.
    let tangent = Vec2::new(-outward.y, outward.x);
    let nearest_m = center_m + outward * radius_m;
    centripetal
        + track_accel_mps2(
            position_m,
            velocity_mps,
            nearest_m,
            tangent,
            period_s,
            damping,
        )
}

/// The bank that turns at `accel_mps2` in level flight, `atan(a / g)`, right positive; NaN
/// gives level.
pub(crate) fn bank_for_accel_rad(accel_mps2: f32) -> f32 {
    let bank = libm::atanf(accel_mps2 / GRAVITY);
    if bank.is_finite() { bank } else { 0.0 }
}

/// A PI loop with a clamped output and an integral that stops growing while the output is
/// pinned against a limit in the direction the error pushes (anti-windup). Holds only its
/// integral.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct PiLoop {
    integral: f32,
}

impl PiLoop {
    /// `p · error + i · ∫error`, clamped to `[low, high]` (a `high` below `low` reads as
    /// `low`); the integral is clamped to `max_integral`. A non-finite error gives `fallback`
    /// and leaves the integral alone.
    #[allow(
        clippy::too_many_arguments,
        reason = "a PI loop's gains and limits, inline"
    )]
    pub(crate) fn step(
        &mut self,
        dt: f32,
        error: f32,
        p: f32,
        i: f32,
        max_integral: f32,
        (low, high): (f32, f32),
        fallback: f32,
    ) -> f32 {
        if !error.is_finite() {
            return fallback;
        }
        let high = high.max(low);
        let unclamped = p * error + i * self.integral;
        let pinned = (unclamped >= high && error > 0.0) || (unclamped <= low && error < 0.0);
        if !pinned {
            self.integral = clamp_symmetric(self.integral + error * dt, max_integral);
        }
        (p * error + i * self.integral).clamp(low, high)
    }
}
