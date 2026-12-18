//! The target horizon's geometry: where a route streamed one target at a time turns, and when
//! its commander has passed a target.
//!
//! A commander that streams a route (the companion's mission, a
//! [`WaypointFollower`](crate::commanders::WaypointFollower)) sends the current target, the
//! leg into it as [`WaypointCommand::velocity_mps`](crate::WaypointCommand::velocity_mps), and
//! the target after it as [`next_position_m`](crate::WaypointCommand::next_position_m). Plane
//! guidance turns onto the next leg before reaching the target; the commander advances once
//! the vehicle crosses the corner's [`passed_waypoint`] line. Both lean on [`outgoing_leg`], so
//! they agree on which corners have a turn: whichever acts first, the next leg flown is the
//! line from this target to the next, so advancing steps nothing.

use crate::Vec2;
use crate::math::all_finite;

#[cfg(test)]
mod tests;

/// The farthest out from a waypoint, in meters, a turn onto the next leg may start: plane
/// guidance's [`max_turn_distance_m`](crate::guidance::plane::PlaneGuidanceConfig::max_turn_distance_m)
/// is validated against it, and a commander's corner range ([`passed_waypoint`]) set to it
/// covers every turn. A turn's arc crosses the bisector nearer the corner than it started, so
/// within the range; past the range, a turn over 90° would never cross the line square to the
/// leg either, and the commander would never advance. It holds a 90° turn's lead at a 20° bank
/// up to about 60 m/s of ground speed (the Alia's turn radius at 48 m/s is about 650 m, #899);
/// a sharper corner's lead past it is cut to it, and the turn swings past the next leg.
pub const MAX_TURN_DISTANCE_M: f32 = 1000.0;

/// Below this squared length, the sum of the incoming and outgoing leg directions (unit
/// vectors) reads as zero: a hairpin, within about 0.1° of a full reversal, has no corner to
/// cut. A numeric guard, not a tuning knob.
const HAIRPIN_NORM_SQUARED: f32 = 1e-6;

/// The unit direction of the leg from `waypoint_m` on to `next_m`, when the corner at
/// `waypoint_m`, arrived at along `leg_direction` (any length), has a turn to anticipate.
///
/// `None` without a leg into the waypoint, without a next target, for a non-finite input, a
/// zero-length leg either side, or a hairpin (the next leg reverses the incoming one).
pub fn outgoing_leg(
    waypoint_m: Vec2,
    leg_direction: Option<Vec2>,
    next_m: Option<Vec2>,
) -> Option<Vec2> {
    let incoming = unit(leg_direction?)?;
    let outgoing = unit(next_m? - waypoint_m)?;
    if (incoming + outgoing).norm_squared() < HAIRPIN_NORM_SQUARED {
        return None;
    }
    Some(outgoing)
}

/// Whether a vehicle at `position_m` has passed the target at `waypoint_m`, arrived at along
/// `leg_direction` (north, east, any length), with `next_m` the target after it.
///
/// Within `corner_range_m` of the waypoint, the finish line runs through it along the
/// bisector of the corner: passed once the vehicle is on the far side of it,
/// `(position − waypoint) · (incoming + outgoing) ≥ 0` with both directions unit. A turn
/// begun early, within that range, ends on the outgoing leg beyond that line, so it is always
/// crossed. Farther out, and without a turn ([`outgoing_leg`] gives `None`: no next target, a
/// hairpin), the line is square to the incoming leg: past the end of the leg, as PX4's
/// `MissionBlock::is_mission_item_reached_or_completed` judges a missed waypoint. The range
/// keeps a sharp corner's bisector, which runs back nearly along the incoming leg, from
/// passing a vehicle still far short of it. Within the range, a vehicle short of a sharp
/// corner but off to the outgoing leg's side still passes: at 170°, 900 m short and about
/// 80 m off; set it to [`MAX_TURN_DISTANCE_M`], the farthest a
/// turn starts, or 0 for a vehicle that doesn't turn early. A NaN or negative range reads as 0.
///
/// `false` without a leg into the waypoint, or for a non-finite position.
///
/// # Examples
///
/// ```
/// use lapwing::Vec2;
/// use lapwing::guidance::horizon::passed_waypoint;
///
/// // Flying north to (100, 0), then east to (100, 100): the finish line runs north-east
/// // to south-west through the corner.
/// let (corner, north, next) = (Vec2::new(100.0, 0.0), Vec2::new(1.0, 0.0), Vec2::new(100.0, 100.0));
/// let range_m = 90.0;
/// // Short of the corner but already turned onto the next leg's side.
/// assert!(passed_waypoint(Vec2::new(95.0, 10.0), corner, Some(north), Some(next), range_m));
/// // Short of the corner on the incoming leg.
/// assert!(!passed_waypoint(Vec2::new(95.0, 0.0), corner, Some(north), Some(next), range_m));
/// // Without a next target, or a range: only past the end of the leg.
/// assert!(!passed_waypoint(Vec2::new(95.0, 10.0), corner, Some(north), None, range_m));
/// assert!(!passed_waypoint(Vec2::new(95.0, 10.0), corner, Some(north), Some(next), 0.0));
/// ```
pub fn passed_waypoint(
    position_m: Vec2,
    waypoint_m: Vec2,
    leg_direction: Option<Vec2>,
    next_m: Option<Vec2>,
    corner_range_m: f32,
) -> bool {
    let Some(incoming) = leg_direction.and_then(unit) else {
        return false;
    };
    if !all_finite(&position_m) {
        return false;
    }
    let from_waypoint_m = position_m - waypoint_m;
    // `max` takes 0 over NaN: a NaN or negative range is no range.
    let range_m = corner_range_m.max(0.0);
    let near_corner = from_waypoint_m.norm_squared() <= range_m * range_m;
    let turn = outgoing_leg(waypoint_m, Some(incoming), next_m).filter(|_| near_corner);
    let finish_normal = match turn {
        Some(outgoing) => incoming + outgoing,
        None => incoming,
    };
    from_waypoint_m.dot(&finish_normal) >= 0.0
}

/// `direction` scaled to unit length; `None` for a zero-length or non-finite one.
fn unit(direction: Vec2) -> Option<Vec2> {
    direction.try_normalize(0.0).filter(all_finite)
}
