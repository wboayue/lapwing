//! The heading along a waypoint leg, to a waypoint's heading, or with a wingtip into the wind
//! on station, and its yield when the heading is stuck.

use super::CopterGuidanceConfig;
use super::wind_heading::WindHeading;
use crate::estimation::wind::WindEstimate;
use crate::math::{all_finite, clamp_symmetric};
use crate::{Vec2, VehicleState, WaypointCommand, wrap_angle};

/// Turns the heading-hold target to a waypoint's heading, to a wingtip into the wind on
/// station, or along its leg, and yields a leg's to the vehicle's heading once the heading is
/// stuck off it. Allocation-free.
///
/// The config is passed to each call rather than stored, so the owner's config stays the
/// single source of truth.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub(crate) struct LegHeading {
    /// The leg being flown; `None` outside waypoint flight, until a finite position starts one.
    leg: Option<Leg>,
    /// Seconds this leg's heading has been stuck off the heading-hold target.
    stuck_s: f32,
    /// This leg's heading-hold target follows the vehicle's heading.
    yielding: bool,
    /// How fast the turn (along the leg, to a commanded heading, or to the wingtip heading)
    /// turns the heading-hold target, in rad/s, positive turning right (clockwise from above);
    /// kept from one turn to the next, so a turn under way carries on into the next.
    turn_radps: f32,
    /// The wingtip heading, kept across legs and lands until [`reset`](Self::reset).
    wind: WindHeading,
}

/// A waypoint leg, from where the vehicle was when it began to its waypoint.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Leg {
    /// The leg's waypoint, in meters (north, east).
    to_m: Vec2,
    /// The leg's direction, in radians from north, set when the leg begins; `None` on a leg no
    /// longer than [`waypoint_yaw_min_leg_m`](CopterGuidanceConfig::waypoint_yaw_min_leg_m) at
    /// that time, which keeps the heading.
    bearing_rad: Option<f32>,
}

impl LegHeading {
    /// The heading-hold target for this tick of the leg to `waypoint`, from the current
    /// `target_rad`: turned toward the waypoint's finite
    /// [`heading_rad`](WaypointCommand::heading_rad) at up to `heading_rate_radps`, never
    /// yielded, with no leg kept (dropping the heading starts a fresh one); without one and on
    /// station (a leg no longer than
    /// [`waypoint_yaw_min_leg_m`](CopterGuidanceConfig::waypoint_yaw_min_leg_m), or the
    /// vehicle within it of the waypoint), toward the `wind`'s wingtip heading at the same
    /// rate when [`wind_heading_min_mps`](CopterGuidanceConfig::wind_heading_min_mps) allows
    /// one ([`WindHeading`]); otherwise turned toward the leg's direction at up to
    /// `waypoint_yaw_radps`, or the vehicle's heading once the leg has yielded
    /// ([`yielded`](Self::yielded)); otherwise `target_rad`. Each turn's rate changes at up to
    /// `waypoint_yaw_accel_radps2` when that is set, carrying from one turn into the next
    /// ([`turn_rad`](Self::turn_rad)). Turns go the shorter way round, unwrapped.
    ///
    /// A new waypoint starts a leg from the vehicle's position, with nothing stuck; a
    /// non-finite position starts none, so the next tick retries. A waypoint that moves every
    /// tick (one held on the vehicle, a streamed offboard target) starts a leg every tick:
    /// held when the vehicle is within `waypoint_yaw_min_leg_m` of it, turned toward it from
    /// the vehicle otherwise, and never yielded.
    pub(crate) fn target_rad(
        &mut self,
        dt: f32,
        config: &CopterGuidanceConfig,
        target_rad: f32,
        waypoint: &WaypointCommand,
        wind: Option<&WindEstimate>,
        estimated_state: &VehicleState,
    ) -> f32 {
        if let Some(heading_rad) = waypoint.heading_rad.filter(|h| h.is_finite()) {
            *self = Self {
                turn_radps: self.turn_radps,
                ..Self::default()
            };
            return self.turn_rad(
                dt,
                config,
                config.heading_rate_radps,
                target_rad,
                heading_rad,
            );
        }
        let bearing_rad = self.bearing_rad(config, waypoint.position_m, estimated_state);
        let to_m = waypoint.position_m - estimated_state.position_m.xy();
        // `<=` is false for NaN: a vehicle lost off its position is on station only on a short
        // leg.
        let on_station = bearing_rad.is_none() || to_m.norm() <= config.waypoint_yaw_min_leg_m;
        if on_station && let Some(heading_rad) = self.wind_rad(config, wind, estimated_state) {
            return self.turn_rad(
                dt,
                config,
                config.heading_rate_radps,
                target_rad,
                heading_rad,
            );
        }
        if self.yielded(dt, config, target_rad, estimated_state) {
            self.turn_radps = 0.0;
            return estimated_state.heading_rad;
        }
        let rate_radps = config.waypoint_yaw_radps;
        let Some(bearing_rad) = bearing_rad.filter(|_| rate_radps > 0.0) else {
            self.turn_radps = 0.0;
            return target_rad;
        };
        self.turn_rad(dt, config, rate_radps, target_rad, bearing_rad)
    }

    /// `from_rad` turned toward `to_rad` at up to `max_radps` ([`shaped_turn_rad`]), its rate
    /// kept for the next turn.
    fn turn_rad(
        &mut self,
        dt: f32,
        config: &CopterGuidanceConfig,
        max_radps: f32,
        from_rad: f32,
        to_rad: f32,
    ) -> f32 {
        shaped_turn_rad(
            &mut self.turn_radps,
            dt,
            config.waypoint_yaw_accel_radps2,
            max_radps,
            from_rad,
            to_rad,
        )
    }

    /// The heading-hold target for this tick of a land, from the current `target_rad`: turned
    /// toward the `wind`'s wingtip heading as on station, otherwise `target_rad`. Drops the
    /// leg, keeping the wingtip heading, and the turn under way unless it carries on toward
    /// the wingtip heading.
    pub(crate) fn land_target_rad(
        &mut self,
        dt: f32,
        config: &CopterGuidanceConfig,
        target_rad: f32,
        wind: Option<&WindEstimate>,
        estimated_state: &VehicleState,
    ) -> f32 {
        self.clear();
        let Some(heading_rad) = self.wind_rad(config, wind, estimated_state) else {
            self.turn_radps = 0.0;
            return target_rad;
        };
        self.turn_rad(
            dt,
            config,
            config.heading_rate_radps,
            target_rad,
            heading_rad,
        )
    }

    /// Whether this leg has yielded its heading: the heading-hold target follows the vehicle.
    pub(crate) fn yielding(&self) -> bool {
        self.yielding
    }

    /// Stops the turn under way: the next one starts from rest.
    pub(crate) fn stop_turn(&mut self) {
        self.turn_radps = 0.0;
    }

    /// Forgets the leg and its yield, keeping the wingtip heading and the turn under way.
    pub(crate) fn clear(&mut self) {
        *self = Self {
            wind: self.wind,
            turn_radps: self.turn_radps,
            ..Self::default()
        };
    }

    /// Forgets the leg, its yield, the turn, and the wingtip heading.
    pub(crate) fn reset(&mut self) {
        *self = Self::default();
    }

    /// The wingtip heading, when the wind allows one.
    fn wind_rad(
        &mut self,
        config: &CopterGuidanceConfig,
        wind: Option<&WindEstimate>,
        estimated_state: &VehicleState,
    ) -> Option<f32> {
        self.wind
            .target_rad(config, wind, estimated_state.heading_rad)
    }

    /// The direction of the leg to `waypoint_m`, starting a leg when the waypoint is new.
    fn bearing_rad(
        &mut self,
        config: &CopterGuidanceConfig,
        waypoint_m: Vec2,
        estimated_state: &VehicleState,
    ) -> Option<f32> {
        if let Some(leg) = self.leg
            && leg.to_m == waypoint_m
        {
            return leg.bearing_rad;
        }
        self.clear();
        let here_m = estimated_state.position_m.xy();
        if !all_finite(&here_m) {
            return None;
        }
        let leg_m = waypoint_m - here_m;
        // `>` is false for NaN: a non-finite leg holds.
        let bearing_rad =
            (leg_m.norm() > config.waypoint_yaw_min_leg_m).then(|| libm::atan2f(leg_m.y, leg_m.x));
        self.leg = Some(Leg {
            to_m: waypoint_m,
            bearing_rad,
        });
        bearing_rad
    }

    /// Whether this leg has yielded its heading, after the heading has been stuck (more than
    /// `heading_yield_rad` off `target_rad`, yawing toward it at under
    /// `heading_yield_rate_radps`) for `heading_yield_s`. The body yaw rate stands in for the
    /// heading's rate, as it does near level. Never with `heading_yield_s` at 0 or a
    /// non-finite heading.
    fn yielded(
        &mut self,
        dt: f32,
        config: &CopterGuidanceConfig,
        target_rad: f32,
        estimated_state: &VehicleState,
    ) -> bool {
        let heading_rad = estimated_state.heading_rad;
        if !(config.heading_yield_s > 0.0 && heading_rad.is_finite()) {
            return false;
        }
        if self.yielding {
            return true;
        }
        let error_rad = wrap_angle(target_rad - heading_rad);
        let toward_radps = error_rad.signum() * estimated_state.angular_velocity_radps.z;
        // False for a NaN error or rate: not stuck.
        let stuck = error_rad.abs() > config.heading_yield_rad
            && toward_radps < config.heading_yield_rate_radps;
        self.stuck_s = if stuck { self.stuck_s + dt } else { 0.0 };
        self.yielding = self.stuck_s > config.heading_yield_s;
        self.yielding
    }
}

/// `from_rad` turned toward `to_rad`, the shorter way round: by `max_radps · dt` with
/// `accel_radps2` at 0; otherwise at a rate, `turn_radps` (positive turning right), that changes
/// by at most `accel_radps2 · dt` per tick, toward `max_radps` and slowing so that it stops on
/// `to_rad` (as PX4's `HeadingSmoothing` does). A non-finite heading passes through and leaves
/// the rate as it was.
pub(super) fn shaped_turn_rad(
    turn_radps: &mut f32,
    dt: f32,
    accel_radps2: f32,
    max_radps: f32,
    from_rad: f32,
    to_rad: f32,
) -> f32 {
    let remaining_rad = wrap_angle(to_rad - from_rad);
    // `>` is false for NaN: an invalid acceleration turns at the full rate.
    if !(accel_radps2 > 0.0 && remaining_rad.is_finite()) {
        return turned_toward(from_rad, to_rad, max_radps * dt);
    }
    // The fastest rate that still stops on the direction, decelerating at the limit.
    let stopping_radps = libm::sqrtf(2.0 * accel_radps2 * remaining_rad.abs());
    let wanted_radps = libm::copysignf(max_radps.min(stopping_radps), remaining_rad);
    *turn_radps += clamp_symmetric(wanted_radps - *turn_radps, accel_radps2 * dt);
    let step_rad = *turn_radps * dt;
    // Passing the direction lands on it instead, the turn done.
    if (remaining_rad - step_rad) * remaining_rad <= 0.0 {
        *turn_radps = 0.0;
        return from_rad + remaining_rad;
    }
    from_rad + step_rad
}

/// `from_rad` turned toward `to_rad` the shorter way round by at most `step_rad`, unwrapped.
fn turned_toward(from_rad: f32, to_rad: f32, step_rad: f32) -> f32 {
    from_rad + clamp_symmetric(wrap_angle(to_rad - from_rad), step_rad)
}
