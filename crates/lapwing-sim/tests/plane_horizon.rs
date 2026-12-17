//! A plane route streamed one target at a time, as the companion streams a mission: each
//! target goes out with the leg into it and the target after it (the target horizon), and
//! the stand-in companion replaces it at each waypoint (#658).

mod common;

use assert2::check;
use lapwing::commanders::waypoint::{
    DEFAULT_ACCEPTANCE_RADIUS_M, DEFAULT_CORNER_RANGE_M, DEFAULT_PLANE_ALTITUDE_ACCEPTANCE_M,
};
use lapwing::commanders::{RouteEnd, WaypointFollower};
use lapwing::guidance::horizon::passed_waypoint;
use lapwing::{Command, Commander, ControlInput, Setpoint, Vec2, VehicleState, WaypointCommand};
use lapwing_sim::airframes;

use common::fly;
use common::plane::{PlanePlant, plane_command, plane_loop};

/// The lap's corners (north, east), in m, flown clockwise from the start's line north.
const CORNERS: [(f32, f32); 4] = [(400.0, 0.0), (400.0, 400.0), (0.0, 400.0), (0.0, 0.0)];

/// Seconds flown: two laps of the 1600 m square at 15 m/s take about 215 s.
const FLIGHT_S: f32 = 230.0;

/// Bank, either way, past which a turn has begun, in rad.
const TURNING_RAD: f32 = 5.0 * core::f32::consts::PI / 180.0;

/// What a lap showed.
#[derive(Debug, Default)]
struct Lap {
    /// Per corner, on its first pass: how far before it (along the leg into it) the bank
    /// first turned toward the next leg, in m; negative past it.
    turn_start_m: [Option<f32>; 4],
    /// Farthest off the route (the square's sides), in m.
    off_route_m: f32,
}

fn corner(index: usize) -> Vec2 {
    let (north, east) = CORNERS[index % CORNERS.len()];
    Vec2::new(north, east)
}

/// Distance from `position` to the segment `from`–`to`.
fn off_segment_m(position: Vec2, from: Vec2, to: Vec2) -> f32 {
    let leg = to - from;
    let along = ((position - from).dot(&leg) / leg.norm_squared()).clamp(0.0, 1.0);
    (position - (from + leg * along)).norm()
}

/// Widens `lap` to cover a tick at `state`, banked `roll_rad`.
fn observe(lap: &mut Lap, state: &VehicleState, roll_rad: f32) {
    let position = state.position_m.xy();
    let off_m = (0..CORNERS.len())
        .map(|i| off_segment_m(position, corner(i + 3), corner(i)))
        .fold(f32::INFINITY, f32::min);
    lap.off_route_m = lap.off_route_m.max(off_m);
    for (i, turn_start_m) in lap.turn_start_m.iter_mut().enumerate() {
        let (from, at, next) = (corner(i + 3), corner(i), corner(i + 1));
        let incoming = (at - from).normalize();
        let outgoing = (next - at).normalize();
        let remaining_m = (at - position).dot(&incoming);
        let near_leg = off_segment_m(position, from, at) < 30.0;
        let turn_sign = (incoming.x * outgoing.y - incoming.y * outgoing.x).signum();
        let in_window = (-100.0..200.0).contains(&remaining_m) && near_leg;
        if in_window && turn_start_m.is_none() && roll_rad * turn_sign > TURNING_RAD {
            *turn_start_m = Some(remaining_m);
        }
    }
}

/// Flies `commander` round the lap from the plane's start, reporting what it showed.
fn fly_lap<C: Commander>(commander: C) -> Lap {
    let plant = PlanePlant::clean(airframes::plane());
    let mut flight_loop = plane_loop(&plant, commander);
    let mut lap = Lap::default();
    fly(&mut flight_loop, FLIGHT_S, |flight_loop, _| {
        if let Setpoint::Plane(setpoint) = flight_loop.setpoint() {
            observe(&mut lap, flight_loop.state(), setpoint.roll_rad);
        }
    });
    lap
}

/// The lap as a [`WaypointFollower`] flies it, the route whole on the flight controller.
fn follower_lap() -> Lap {
    let plant = PlanePlant::clean(airframes::plane());
    let (altitude_m, speed_mps) = (
        plant.altitude_m(),
        plant.airframe.stabilizer.trim_airspeed_mps,
    );
    let route: Vec<WaypointCommand> = (0..CORNERS.len())
        .map(|i| WaypointCommand {
            position_m: corner(i + 3),
            altitude_m,
            cruise_speed_mps: speed_mps,
            ..Default::default()
        })
        .collect();
    let follower = WaypointFollower::new(route)
        .expect("non-empty")
        .with_route_end(RouteEnd::Loop)
        .with_altitude_acceptance(DEFAULT_PLANE_ALTITUDE_ACCEPTANCE_M);
    fly_lap(Wing(follower))
}

/// A commander flown wing-borne.
struct Wing<C>(C);

impl<C: Commander> Commander for Wing<C> {
    fn next_command(&mut self, dt: f32, state: &VehicleState) -> Command {
        let command = self.0.next_command(dt, state);
        plane_command(command.input)
    }
}

/// Seconds between the stand-in companion's updates: the 10 Hz it streams at.
const STREAM_PERIOD_S: f32 = 0.1;

/// The companion's stand-in: streams the lap one target at a time, at [`STREAM_PERIOD_S`],
/// each with the leg into it and the corner after it, and advances once past it
/// ([`passed_waypoint`]) or within the follower's acceptance radius. A replan swaps a corner
/// for another at a given time, mid-leg.
struct Companion {
    corners: Vec<Vec2>,
    current: usize,
    altitude_m: f32,
    speed_mps: f32,
    replan: Option<Replan>,
    since_update_s: f32,
    elapsed_s: f32,
    command: Option<Command>,
}

/// At `at_s`, corner `index` moves to `to_m` and `altitude_m`.
#[derive(Clone, Copy, Debug)]
struct Replan {
    at_s: f32,
    index: usize,
    to_m: Vec2,
    altitude_m: f32,
}

impl Companion {
    fn new(plant: &PlanePlant, replan: Option<Replan>) -> Self {
        Companion {
            corners: (0..CORNERS.len()).map(corner).collect(),
            current: 0,
            altitude_m: plant.altitude_m(),
            speed_mps: plant.airframe.stabilizer.trim_airspeed_mps,
            replan,
            since_update_s: 0.0,
            elapsed_s: 0.0,
            command: None,
        }
    }

    fn at(&self, index: usize) -> Vec2 {
        self.corners[index % self.corners.len()]
    }

    /// The horizon for where the vehicle is: advanced past a corner passed, then the current
    /// target, the leg into it, and the next.
    fn horizon(&mut self, state: &VehicleState) -> Command {
        if let Some(replan) = self.replan.filter(|replan| self.elapsed_s >= replan.at_s) {
            self.corners[replan.index] = replan.to_m;
            self.altitude_m = replan.altitude_m;
            self.replan = None;
        }
        let position_m = state.position_m.xy();
        let len = self.corners.len();
        let leg = |companion: &Self| {
            companion.at(companion.current) - companion.at(companion.current + len - 1)
        };
        let (at, next) = (self.at(self.current), self.at(self.current + 1));
        let within = (at - position_m).norm() <= DEFAULT_ACCEPTANCE_RADIUS_M;
        if within
            || passed_waypoint(
                position_m,
                at,
                Some(leg(self)),
                Some(next),
                DEFAULT_CORNER_RANGE_M,
            )
        {
            self.current += 1;
        }
        let leg_mps = leg(self).normalize() * self.speed_mps;
        plane_command(ControlInput::Waypoint(WaypointCommand {
            position_m: self.at(self.current),
            velocity_mps: Some(leg_mps),
            altitude_m: self.altitude_m,
            cruise_speed_mps: self.speed_mps,
            heading_rad: None,
            next_position_m: Some(self.at(self.current + 1)),
        }))
    }
}

impl Commander for Companion {
    fn next_command(&mut self, dt: f32, state: &VehicleState) -> Command {
        self.elapsed_s += dt;
        self.since_update_s += dt;
        if self.command.is_none() || self.since_update_s >= STREAM_PERIOD_S {
            self.since_update_s = 0.0;
            self.command = Some(self.horizon(state));
        }
        self.command.unwrap_or_else(|| unreachable!("set above"))
    }
}

/// Least distance before each corner the streamed lap starts its turn, in m. ArduPilot's turn
/// distance for a right angle is the L1 distance (`AP_L1_Control::turn_distance`), 43 m at
/// 15 m/s and the airframe's L1 period; measured 42.9–43.0 m. 30 m leaves room for the
/// stream's 0.1 s period, and fails turning at the waypoint (the follower on `main`: 2.9 m,
/// its acceptance radius).
const TURN_START_MIN_M: f32 = 30.0;

/// Farthest off the route the streamed lap flies, in m: no external band applies. Measured
/// 10.3 m (the corners cut); 15 m leaves about 50% margin. The follower on `main`, turning
/// only at each waypoint, overshoots to 34.4 m.
const OFF_ROUTE_M: f32 = 15.0;

/// A lap streamed one target at a time turns before each corner and holds close to the
/// route, as the route flown whole does.
#[test]
fn a_streamed_lap_turns_before_each_waypoint() {
    let plant = PlanePlant::clean(airframes::plane());
    let lap = fly_lap(Companion::new(&plant, None));
    for (index, start_m) in lap.turn_start_m.iter().enumerate() {
        check!(
            start_m.is_some_and(|m| m >= TURN_START_MIN_M),
            "corner {index}: {lap:?}"
        );
    }
    check!(lap.off_route_m <= OFF_ROUTE_M, "{lap:?}");
}

/// The route flown whole by a `WaypointFollower` turns the same, from the same horizon.
#[test]
fn the_follower_lap_turns_before_each_waypoint() {
    let lap = follower_lap();
    for (index, start_m) in lap.turn_start_m.iter().enumerate() {
        check!(
            start_m.is_some_and(|m| m >= TURN_START_MIN_M),
            "corner {index}: {lap:?}"
        );
    }
    check!(lap.off_route_m <= OFF_ROUTE_M, "{lap:?}");
}

/// Seconds into the flight the replan comes: mid-leg, about 200 m along the second side.
const REPLAN_S: f32 = 40.0;

/// Seconds flown in all: the replanned corner is passed by about 60 s.
const REPLAN_FLIGHT_S: f32 = 90.0;

/// A horizon replaced mid-leg (the next corner moved 150 m and 30 m up) flies the new target:
/// the setpoint stays within the guidance's limits every tick, and the vehicle passes the new
/// corner.
#[test]
fn a_horizon_replaced_mid_leg_flies_the_new_target_within_the_limits() {
    let plant = PlanePlant::clean(airframes::plane());
    let replan = Replan {
        at_s: REPLAN_S,
        index: 1,
        to_m: Vec2::new(250.0, 400.0),
        altitude_m: plant.altitude_m() + 30.0,
    };
    let limits = plant.airframe.guidance;
    let mut flight_loop = plane_loop(&plant, Companion::new(&plant, Some(replan)));
    let mut outside = Vec::new();
    fly(&mut flight_loop, REPLAN_FLIGHT_S, |flight_loop, seconds| {
        let Setpoint::Plane(setpoint) = *flight_loop.setpoint() else {
            outside.push((seconds, format!("{:?}", flight_loop.setpoint())));
            return;
        };
        let within = setpoint.roll_rad.abs() <= limits.max_bank_rad
            && (-limits.max_pitch_down_rad..=limits.max_pitch_up_rad).contains(&setpoint.pitch_rad)
            && (limits.min_thrust..=limits.max_thrust).contains(&setpoint.thrust);
        if !within {
            outside.push((seconds, format!("{setpoint:?}")));
        }
    });
    check!(outside.is_empty(), "{:?}", &outside[..outside.len().min(5)]);
    check!(
        flight_loop.commander().current >= 2,
        "replanned corner not passed: {:?}",
        flight_loop.state().position_m
    );
}
