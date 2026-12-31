//! Follows a fixed list of waypoints, looping, holding, or landing at the end.

use core::fmt;

use crate::commanders::{TouchdownConfig, TouchdownDetector};
use crate::controllers::InvalidConfig;
use crate::guidance::horizon::{MAX_TURN_DISTANCE_M, passed_waypoint};
use crate::math::all_finite;
use crate::{Command, Commander, ControlInput, LandCommand, Vec2, VehicleState, WaypointCommand};

#[cfg(test)]
mod tests;

/// Default horizontal distance (meters) within which the active waypoint is considered
/// reached and the follower advances to the next one.
pub const DEFAULT_ACCEPTANCE_RADIUS_M: f32 = 3.0;

/// Default altitude error (meters, either way) within which a waypoint can be reached: PX4's
/// multicopter `NAV_MC_ALT_RAD` (`src/modules/navigator/navigator_params.yaml`).
pub const DEFAULT_ALTITUDE_ACCEPTANCE_M: f32 = 0.8;

/// Default altitude acceptance (meters, either way) for a wing-borne leg, which holds altitude
/// loosely while it flies: PX4's fixed-wing `NAV_FW_ALT_RAD`
/// (`src/modules/navigator/navigator_params.yaml`).
pub const DEFAULT_PLANE_ALTITUDE_ACCEPTANCE_M: f32 = 10.0;

/// Default distance (meters) from a waypoint within which the follower takes it as passed on
/// the corner's bisector ([`passed_waypoint`]): [`MAX_TURN_DISTANCE_M`], the farthest out
/// plane guidance starts a turn, so every turn's crossing counts.
pub const DEFAULT_CORNER_RANGE_M: f32 = MAX_TURN_DISTANCE_M;

/// Returned by [`WaypointFollower::new`] when given no waypoints; there is nothing to fly.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EmptyWaypoints;

impl fmt::Display for EmptyWaypoints {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("waypoint list is empty")
    }
}

impl core::error::Error for EmptyWaypoints {}

/// What a [`WaypointFollower`] does after reaching the last waypoint.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub enum RouteEnd {
    /// Wrap to the first waypoint and fly the route again, forever.
    #[default]
    Loop,
    /// Stop on the last waypoint and hover there;
    /// [`is_complete`](WaypointFollower::is_complete) turns true on reaching it.
    Hold,
    /// Land on the last waypoint: on reaching it, descend there
    /// ([`ControlInput::Land`]) until a [`TouchdownDetector`] reports touchdown, then disarm
    /// for good. [`is_complete`](WaypointFollower::is_complete) turns true on touchdown. A vehicle
    /// that already rests on the ground when the land starts never descends, so it stays armed,
    /// idle: a [`FailsafeCommander`](super::FailsafeCommander)'s land disarms there, this one
    /// doesn't.
    Land,
}

/// A [`Commander`] that flies a sequence of waypoints.
///
/// Each tick it emits the active waypoint as an armed [`ControlInput::Waypoint`], with the
/// waypoint after it as its [`next_position_m`](WaypointCommand::next_position_m) when that is
/// `None`: the [target horizon](crate::guidance::horizon) plane guidance turns early on. When
/// the vehicle is within the acceptance radius of it (horizontal distance), or has passed it
/// ([`passed_waypoint`]: missed it wide, or turned onto the next leg early), *and* is within the altitude acceptance of its
/// altitude, it advances to the next: an acceptance cylinder, as in PX4
/// (`MissionBlock::is_mission_item_reached_or_completed`). So a waypoint straight above the
/// vehicle is reached at the end of the climb, not on the ground.
///
/// Nor does it reach a low copter waypoint guidance holds the vehicle over by more than the
/// acceptance, after a touch of ground higher than known
/// ([`max_ground_raise_m`](crate::guidance::copter::GroundConfig::max_ground_raise_m)): it waits
/// there, unless [`with_altitude_acceptance`](Self::with_altitude_acceptance) covers the raise.
///
/// With [`with_wait_for_altitude`](Self::with_wait_for_altitude) on, for wing-borne legs,
/// the follower waits on a waypoint it reaches or passes outside the altitude acceptance: it
/// emits the waypoint without a velocity until within the acceptance, wherever the vehicle
/// is by then, and only then advances. Plane guidance loiters around it, where a velocity
/// would fly the line through it on and away (#451). PX4's fixed-wing mode manager loiters
/// the same way (`FixedWingModeManager::handle_setpoint_type`). It is off
/// by default: copter guidance flies *to* the waypoint, so it can't run away, and waiting
/// would stop it on every waypoint of a descending route its altitude loop trails (the
/// figure eight slowed below 2 m/s on 6 of its legs).
///
/// After the last it follows its [`RouteEnd`]: wrap to the first ([`RouteEnd::Loop`], the
/// default), hold the last ([`RouteEnd::Hold`]), or land on the last and disarm
/// ([`RouteEnd::Land`]). It knows nothing about where the waypoints came from or what shape
/// they trace.
///
/// So the vehicle flies each leg at cruise speed instead of slowing at every waypoint, a
/// waypoint without its own `velocity_mps` is emitted with one along the leg that leads to it:
/// from the previous waypoint, at the waypoint's `cruise_speed_mps`. The first waypoint
/// flown, a waypoint with no positive cruise speed, and the waypoint held at the route's end
/// get none, so the vehicle stops on them.
///
/// Generic over the storage: anything that is `AsRef<[WaypointCommand]>`. Firmware can use a
/// `[WaypointCommand; N]` or `&'static [WaypointCommand]`; a host can use a `Vec`. It never
/// allocates.
///
/// # Examples
///
/// ```
/// use lapwing::{Vec2, Vec3};
/// use lapwing::commanders::{RouteEnd, WaypointFollower};
/// use lapwing::{Commander, ControlInput, VehicleState, WaypointCommand};
///
/// let square = [
///     WaypointCommand { position_m: Vec2::zeros(), altitude_m: 10.0, ..Default::default() },
///     WaypointCommand { position_m: Vec2::new(20.0, 0.0), altitude_m: 10.0, ..Default::default() },
///     WaypointCommand { position_m: Vec2::new(20.0, 20.0), altitude_m: 10.0, ..Default::default() },
///     WaypointCommand { position_m: Vec2::new(0.0, 20.0), altitude_m: 10.0, ..Default::default() },
/// ];
/// let mut follower = WaypointFollower::new(square)
///     .expect("non-empty")
///     .with_acceptance_radius(2.0)
///     .with_route_end(RouteEnd::Hold);
///
/// // Starting on the first waypoint, at its altitude, the follower advances to the second.
/// let on_first = VehicleState {
///     position_m: Vec3::new(0.0, 0.0, 10.0),
///     ..Default::default()
/// };
/// let command = follower.next_command(0.004, &on_first);
/// let ControlInput::Waypoint(target) = command.input else {
///     unreachable!("WaypointFollower only emits waypoint commands");
/// };
/// assert_eq!(target.position_m.x, 20.0);
/// assert!(!follower.is_complete());
/// ```
#[derive(Debug, Clone)]
pub struct WaypointFollower<W> {
    waypoints: W,
    current: usize,
    acceptance_radius_squared: f32,
    altitude_acceptance_m: f32,
    /// Distance (meters) from the active waypoint within which its bisector finish line counts.
    corner_range_m: f32,
    route_end: RouteEnd,
    /// Unit direction of the leg into the active waypoint, from the previous one; `None` for
    /// the first waypoint flown or a zero-length leg. Set on each advance, so the per-tick
    /// path does no sqrt.
    leg_direction: Option<Vec2>,
    /// Velocity emitted with the active waypoint when it has none of its own.
    leg_velocity_mps: Option<Vec2>,
    /// The last waypoint has been reached under [`RouteEnd::Hold`] or [`RouteEnd::Land`].
    reached_end: bool,
    /// Wait on a waypoint reached off its altitude, for wing-borne legs.
    wait_for_altitude: bool,
    /// The vehicle came near or past the active waypoint outside its altitude acceptance,
    /// with `wait_for_altitude` on: it is emitted without a velocity until within it.
    /// Latched, since circling the waypoint takes the vehicle back out of the radius and
    /// before it along the leg.
    waiting_for_altitude: bool,
    /// Watches the land under [`RouteEnd::Land`].
    touchdown: TouchdownDetector,
}

impl<W: AsRef<[WaypointCommand]>> WaypointFollower<W> {
    /// Starts at the first waypoint with [`DEFAULT_ACCEPTANCE_RADIUS_M`] and
    /// [`DEFAULT_ALTITUDE_ACCEPTANCE_M`].
    ///
    /// # Errors
    ///
    /// Returns [`EmptyWaypoints`] if `waypoints` is empty.
    pub fn new(waypoints: W) -> Result<Self, EmptyWaypoints> {
        if waypoints.as_ref().is_empty() {
            return Err(EmptyWaypoints);
        }
        Ok(WaypointFollower {
            waypoints,
            current: 0,
            acceptance_radius_squared: DEFAULT_ACCEPTANCE_RADIUS_M * DEFAULT_ACCEPTANCE_RADIUS_M,
            altitude_acceptance_m: DEFAULT_ALTITUDE_ACCEPTANCE_M,
            corner_range_m: DEFAULT_CORNER_RANGE_M,
            route_end: RouteEnd::default(),
            leg_direction: None,
            leg_velocity_mps: None,
            reached_end: false,
            wait_for_altitude: false,
            waiting_for_altitude: false,
            touchdown: TouchdownDetector::default(),
        })
    }

    /// Sets what happens after the last waypoint (default [`RouteEnd::Loop`]).
    pub fn with_route_end(mut self, route_end: RouteEnd) -> Self {
        self.route_end = route_end;
        self
    }

    /// Overrides the horizontal acceptance radius (meters). `radius_m` must be non-negative.
    pub fn with_acceptance_radius(mut self, radius_m: f32) -> Self {
        debug_assert!(
            radius_m >= 0.0,
            "acceptance radius must be non-negative, got {radius_m}"
        );
        self.acceptance_radius_squared = radius_m * radius_m;
        self
    }

    /// Overrides the altitude acceptance (meters, either way; default
    /// [`DEFAULT_ALTITUDE_ACCEPTANCE_M`]). A wing-borne leg wants a looser band
    /// ([`DEFAULT_PLANE_ALTITUDE_ACCEPTANCE_M`]). `altitude_m` must be non-negative.
    pub fn with_altitude_acceptance(mut self, altitude_m: f32) -> Self {
        self.set_altitude_acceptance(altitude_m);
        self
    }

    /// Sets the altitude acceptance (meters, either way) from the next tick, e.g. per leg as
    /// the regime flown changes. `altitude_m` must be non-negative.
    pub fn set_altitude_acceptance(&mut self, altitude_m: f32) {
        debug_assert!(
            altitude_m >= 0.0,
            "altitude acceptance must be non-negative, got {altitude_m}"
        );
        self.altitude_acceptance_m = altitude_m;
    }

    /// Overrides how far (meters) from a waypoint it is passed on the corner's bisector
    /// (default [`DEFAULT_CORNER_RANGE_M`]; [`passed_waypoint`]).
    pub fn with_corner_range(mut self, range_m: f32) -> Self {
        self.set_corner_range(range_m);
        self
    }

    /// Sets the corner range (meters) from the next tick, e.g. per leg as the regime flown
    /// changes: [`MAX_TURN_DISTANCE_M`] or more for a wing-borne leg, whose turn starts early
    /// (less can strand a plane that turned early past a sharp corner); 0 for a rotor-borne
    /// one, or a plane leg sent no next target, which
    /// flies to the waypoint, so only the line square to its leg passes it. A NaN or negative
    /// range reads as 0.
    pub fn set_corner_range(&mut self, range_m: f32) {
        self.corner_range_m = range_m;
    }

    /// Sets when a land under [`RouteEnd::Land`] has touched down (default
    /// [`TouchdownConfig::default`]).
    ///
    /// # Errors
    ///
    /// [`InvalidConfig`] if `config` fails [`TouchdownConfig::validate`].
    pub fn with_touchdown(mut self, config: TouchdownConfig) -> Result<Self, InvalidConfig> {
        self.touchdown = TouchdownDetector::new(config)?;
        Ok(self)
    }

    /// Turns on waiting on a waypoint reached or passed off its altitude, for wing-borne legs
    /// (default off): see [`WaypointFollower`].
    pub fn with_wait_for_altitude(mut self, wait: bool) -> Self {
        self.set_wait_for_altitude(wait);
        self
    }

    /// Turns waiting for a waypoint's altitude on or off from the next tick, e.g. per leg as
    /// the regime flown changes. Turning it off ends a wait.
    pub fn set_wait_for_altitude(&mut self, wait: bool) {
        self.wait_for_altitude = wait;
        self.waiting_for_altitude &= wait;
    }

    /// What the follower does after the last waypoint.
    pub fn route_end(&self) -> RouteEnd {
        self.route_end
    }

    /// The waypoints being followed.
    pub fn waypoints(&self) -> &[WaypointCommand] {
        self.waypoints.as_ref()
    }

    /// Index of the active waypoint.
    pub fn current_index(&self) -> usize {
        self.current
    }

    /// True once the last waypoint has been reached under [`RouteEnd::Hold`] (the follower
    /// keeps holding it), or once landed on it under [`RouteEnd::Land`] (the follower stays
    /// disarmed). Always false under [`RouteEnd::Loop`].
    pub fn is_complete(&self) -> bool {
        match self.route_end {
            RouteEnd::Loop => false,
            RouteEnd::Hold => self.reached_end,
            RouteEnd::Land => self.touchdown.touched_down(),
        }
    }

    /// `target`'s own next target, or else the waypoint the follower advances to after it;
    /// `None` for the last under [`RouteEnd::Hold`] or [`RouteEnd::Land`].
    fn next_position_m(&self, target: &WaypointCommand) -> Option<Vec2> {
        let waypoints = self.waypoints.as_ref();
        let next = match self.current + 1 {
            next if next < waypoints.len() => Some(next),
            _ if self.route_end == RouteEnd::Loop => Some(0),
            _ => None,
        };
        target
            .next_position_m
            .or_else(|| next.map(|next| waypoints[next].position_m))
    }

    /// Makes `next` the active waypoint, arriving from `previous`.
    fn advance(&mut self, previous: usize, next: usize) {
        self.current = next;
        self.waiting_for_altitude = false;
        let waypoints = self.waypoints.as_ref();
        let to = &waypoints[next];
        // A zero-length or non-finite leg has no direction.
        self.leg_direction = (to.position_m - waypoints[previous].position_m)
            .try_normalize(0.0)
            .filter(all_finite);
        let holds_here = self.route_end != RouteEnd::Loop && next == waypoints.len() - 1;
        // `>` is false for NaN: no positive cruise speed, no leg velocity.
        self.leg_velocity_mps = if !holds_here && to.cruise_speed_mps > 0.0 {
            self.leg_direction
                .map(|direction| direction * to.cruise_speed_mps)
                .filter(all_finite)
        } else {
            None
        };
    }
}

impl<W: AsRef<[WaypointCommand]>> Commander for WaypointFollower<W> {
    fn next_command(&mut self, dt: f32, current_state: &VehicleState) -> Command {
        let waypoints = self.waypoints.as_ref();

        // Compare squared horizontal distance to avoid a per-tick sqrt.
        let target = &waypoints[self.current];
        let next_m = self.next_position_m(target);
        let dx = target.position_m.x - current_state.position_m.x;
        let dy = target.position_m.y - current_state.position_m.y;
        let within_radius = dx * dx + dy * dy <= self.acceptance_radius_squared;
        // Past the waypoint's finish line: the vehicle missed it wide, or turned onto the next
        // leg early. Without this, the leg velocity fed forward would park it past the
        // waypoint, outside the radius, where the position loop's pull back balances it.
        let passed = passed_waypoint(
            current_state.position_m.xy(),
            target.position_m,
            self.leg_direction,
            next_m,
            self.corner_range_m,
        );
        // `<=` is false for NaN: a non-finite altitude never reaches a waypoint.
        let at_altitude =
            (target.altitude_m - current_state.position_m.z).abs() <= self.altitude_acceptance_m;
        if self.wait_for_altitude && (within_radius || passed) && !at_altitude {
            self.waiting_for_altitude = true;
        }
        let arrived = within_radius || passed || self.waiting_for_altitude;
        if !self.reached_end && arrived && at_altitude {
            let previous = self.current;
            let last = waypoints.len() - 1;
            match self.route_end {
                RouteEnd::Hold | RouteEnd::Land if previous == last => self.reached_end = true,
                _ => self.advance(previous, (previous + 1) % waypoints.len()),
            }
        }

        if self.route_end == RouteEnd::Land && self.reached_end {
            let land = ControlInput::Land(LandCommand {
                position_m: self.waypoints.as_ref()[self.current].position_m,
            });
            let down = self.touchdown.update(dt, current_state.velocity_mps.z);
            return Command::new(!down, land);
        }

        let mut target = self.waypoints.as_ref()[self.current];
        target.next_position_m = self.next_position_m(&target);
        if self.waiting_for_altitude {
            target.velocity_mps = None;
        } else if target.velocity_mps.is_none() {
            target.velocity_mps = self.leg_velocity_mps;
        }
        Command::armed(ControlInput::Waypoint(target))
    }
}
