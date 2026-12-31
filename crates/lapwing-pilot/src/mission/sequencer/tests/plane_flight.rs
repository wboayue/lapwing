//! A QGC plan's plane legs flown by the [`Sequencer`] on `lapwing-sim`'s airplane, the
//! mission streamed to the flight loop at the companion's 10 Hz.

use std::time::{Duration, Instant};

use assert2::check;
use lapwing_link::lapwing::guidance::plane::PlaneGuidance;
use lapwing_link::lapwing::stabilizers::plane::PlaneStabilizer;
use lapwing_link::lapwing::{
    Command, Commander, FlightLoop, FlightMode, FlightRegime, Setpoint, Vec2, Vec3, VehicleState,
};
use lapwing_mavlink::{DEFAULT_ORIGIN, FlatEarth};
use lapwing_sim::SimPlane;
use lapwing_sim::airframes;

use super::super::{Order, Sequencer, Settings, Vehicle, place};
use crate::plan;

/// The plan's turns (north, east), in m, flown clockwise from the start's line north; the
/// last closes the square so the fourth corner has a waypoint after it.
const ROUTE: [(f32, f32); 5] = [
    (400.0, 0.0),
    (400.0, 400.0),
    (0.0, 400.0),
    (0.0, 0.0),
    (400.0, 0.0),
];

/// Corners measured: every waypoint with one after it.
const CORNERS: usize = ROUTE.len() - 1;

/// The flight loop's tick.
const TICK: Duration = Duration::from_millis(4);

/// Seconds between the sequencer's orders: the companion's 10 Hz.
const ORDER_PERIOD: Duration = Duration::from_millis(100);

/// Seconds flown: the 2000 m of legs at 15 m/s take about 135 s.
const FLIGHT_S: f32 = 150.0;

/// Bank, either way, past which a turn has begun, in rad.
const TURNING_RAD: f32 = 5.0 * core::f32::consts::PI / 180.0;

/// Least distance before each corner the mission starts its turn, in m. ArduPilot's turn
/// distance for a right angle is the L1 distance (`AP_L1_Control::turn_distance`), 43 m at
/// 15 m/s and the airframe's L1 period; measured 42.9–43.0 m. 30 m leaves room for the 0.1 s
/// order period, and fails waypoints sent without the horizon (the turn starts 14–16 m past
/// each).
const TURN_START_MIN_M: f32 = 30.0;

fn corner(index: usize) -> Vec2 {
    let (north_m, east_m) = ROUTE[index];
    Vec2::new(north_m, east_m)
}

/// A QGC plan of waypoints over `ROUTE`, `up_m` above home, at `earth`'s origin.
fn qgc_plan(earth: &FlatEarth, up_m: f32) -> String {
    let items: Vec<String> = ROUTE
        .iter()
        .enumerate()
        .map(|(index, &(north_m, east_m))| {
            let (latitude_deg, longitude_deg, _) = earth.project([north_m, east_m, up_m]);
            format!(
                r#"{{"AMSLAltAboveTerrain": null, "Altitude": {up_m}, "AltitudeMode": 1,
                    "autoContinue": true, "command": 16, "doJumpId": {id}, "frame": 3,
                    "params": [0, 0, 0, null, {latitude_deg}, {longitude_deg}, {up_m}],
                    "type": "SimpleItem"}}"#,
                id = index + 1,
            )
        })
        .collect();
    format!(
        r#"{{"fileType": "Plan", "mission": {{"version": 2, "cruiseSpeed": 15,
            "items": [{}]}}}}"#,
        items.join(",")
    )
}

/// The sequencer as the flight loop's commander: a new order every [`ORDER_PERIOD`], wing-borne.
struct Companion {
    sequencer: Sequencer,
    start: Instant,
    elapsed: Duration,
    since_order: Duration,
    command: Option<Command>,
}

impl Companion {
    fn order(&mut self, state: &VehicleState) -> Command {
        let vehicle = Vehicle {
            armed: true,
            position_m: state.position_m,
            climb_mps: state.velocity_mps.z,
            flight_mode: FlightMode::Plane,
        };
        let order = self.sequencer.step(&vehicle, self.start + self.elapsed);
        let Some(Order { input, regime }) = order else {
            panic!("the mission stopped commanding at {:?}", self.elapsed);
        };
        Command::new(true, input).with_regime(regime.unwrap_or(FlightRegime::Plane))
    }
}

impl Commander for Companion {
    fn next_command(&mut self, dt: f32, state: &VehicleState) -> Command {
        self.elapsed += Duration::from_secs_f32(dt);
        self.since_order += Duration::from_secs_f32(dt);
        if self.since_order >= ORDER_PERIOD {
            self.since_order = Duration::ZERO;
            self.command = None;
        }
        let command = match self.command {
            Some(command) => command,
            None => self.order(state),
        };
        self.command = Some(command);
        command
    }
}

/// How far before each corner (along the leg into it) the bank first turned toward the next
/// leg, in m, on its first pass.
fn turn_starts_m() -> [Option<f32>; CORNERS] {
    let airframe = airframes::plane();
    let earth = FlatEarth::new(DEFAULT_ORIGIN).expect("valid origin");
    let up_m = airframe.start.position_m.z;
    let items = plan::parse(qgc_plan(&earth, up_m).as_bytes()).expect("a plan");
    let placed = place(&items, &earth, Vec3::zeros()).expect("placed");
    let settings = Settings {
        cruise_speed_mps: airframe.stabilizer.trim_airspeed_mps,
        return_altitude_m: up_m,
    };
    let companion = Companion {
        sequencer: Sequencer::new(
            placed,
            0,
            settings,
            Vec3::zeros(),
            airframe.start.position_m,
        ),
        start: Instant::now(),
        elapsed: Duration::ZERO,
        since_order: Duration::ZERO,
        command: None,
    };
    let vehicle = SimPlane::new(airframe.model, &airframe.mixer)
        .expect("valid airframe")
        .with_start(airframe.start);
    let mut flight_loop = FlightLoop::new(
        companion,
        vehicle,
        PlaneGuidance::new(airframe.guidance),
        PlaneStabilizer::new(airframe.stabilizer),
        airframe.mixer,
        (),
    );
    flight_loop.prime();

    let mut starts_m = [None; CORNERS];
    let ticks = (FLIGHT_S / TICK.as_secs_f32()) as usize;
    for _ in 0..ticks {
        flight_loop.step(TICK);
        let Setpoint::Plane(setpoint) = *flight_loop.setpoint() else {
            continue;
        };
        let position_m = flight_loop.state().position_m.xy();
        for (index, start_m) in starts_m.iter_mut().enumerate() {
            let from = if index == 0 {
                Vec2::zeros()
            } else {
                corner(index - 1)
            };
            let (at, next) = (corner(index), corner(index + 1));
            let incoming = (at - from).normalize();
            let outgoing = (next - at).normalize();
            let remaining_m = (at - position_m).dot(&incoming);
            let along_leg = (position_m - from).dot(&incoming) >= 0.0;
            let off_leg_m = (position_m - from).perp(&incoming).abs();
            let turn_sign = incoming.perp(&outgoing).signum();
            let near = (-100.0..200.0).contains(&remaining_m) && along_leg && off_leg_m < 30.0;
            if near && start_m.is_none() && setpoint.roll_rad * turn_sign > TURNING_RAD {
                *start_m = Some(remaining_m);
            }
        }
    }
    starts_m
}

/// A QGC plan's plane legs turn before each waypoint, as plane guidance does with the target
/// horizon (#896).
#[test]
fn a_qgc_plans_plane_legs_turn_before_each_waypoint() {
    let starts_m = turn_starts_m();
    for (index, start_m) in starts_m.iter().enumerate() {
        check!(
            start_m.is_some_and(|m| m >= TURN_START_MIN_M),
            "corner {index}: {starts_m:?}"
        );
    }
}
