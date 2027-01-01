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

use super::super::{
    DEFAULT_ACCEPTANCE_RADIUS_M, Order, Placed, Sequencer, Settings, Vehicle, place,
};
use super::{held, waypoint};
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

/// Flies `placed` on the sim's airplane from its start for [`FLIGHT_S`], calling `each` after
/// every tick with the position (north, east) in m and the setpoint.
fn fly(placed: Vec<Placed>, mut each: impl FnMut(Vec2, &Setpoint)) {
    let airframe = airframes::plane();
    let start_m = airframe.start.position_m;
    let settings = Settings {
        cruise_speed_mps: airframe.stabilizer.trim_airspeed_mps,
        return_altitude_m: start_m.z,
    };
    let companion = Companion {
        sequencer: Sequencer::new(placed, 0, settings, Vec3::zeros(), start_m),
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
    for _ in 0..(FLIGHT_S / TICK.as_secs_f32()) as usize {
        flight_loop.step(TICK);
        each(flight_loop.state().position_m.xy(), flight_loop.setpoint());
    }
}

/// How far before each corner (along the leg into it) the bank first turned toward the next
/// leg, in m, on its first pass.
fn turn_starts_m() -> [Option<f32>; CORNERS] {
    let earth = FlatEarth::new(DEFAULT_ORIGIN).expect("valid origin");
    let up_m = airframes::plane().start.position_m.z;
    let items = plan::parse(qgc_plan(&earth, up_m).as_bytes()).expect("a plan");
    let placed = place(&items, &earth, Vec3::zeros()).expect("placed");

    let mut starts_m = [None; CORNERS];
    fly(placed, |position_m, setpoint| {
        let Setpoint::Plane(setpoint) = *setpoint else {
            return;
        };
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
    });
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

/// The last leg, 80 m east after a 90° corner from the leg north into it, as
/// `flights/explora_circuit.plan` has before its back transition (#1143).
const LAST_CORNER_M: [f32; 2] = [300.0, 0.0];
const LAST_LEG_M: f32 = 80.0;

/// How much further off the last leg than with a waypoint after it the plane may be, in m.
/// Measured 0: 4.7 m off either way. Without the leg it cuts onto the loiter circle, 36.9 m off
/// (36.5 m on the eXplora in RealFlight, #1143).
const LAST_LEG_MARGIN_M: f32 = 1.0;

/// How far from `PGUID_LOIT_RAD` the circle flown around the last waypoint may be, in m.
/// Measured 2.8 m outside.
const LOITER_MARGIN_M: f32 = 5.0;

/// How far off the last leg the plane is on reaching the waypoint at its end, held there
/// `hold_s` with `after` following it, and how far from that waypoint the flight ends, in m.
fn last_leg_m(hold_s: f32, after: Vec<Placed>) -> (f32, f32) {
    let up_m = airframes::plane().start.position_m.z;
    let [north_m, east_m] = LAST_CORNER_M;
    let end_m = Vec2::new(north_m, east_m + LAST_LEG_M);
    let first = [
        waypoint(north_m, east_m, up_m),
        held(end_m.x, end_m.y, up_m, hold_s),
    ];
    let mut off_leg_m = None;
    let mut from_end_m = f32::NAN;
    fly([first.to_vec(), after].concat(), |position_m, _| {
        from_end_m = (position_m - end_m).norm();
        if off_leg_m.is_none() && position_m.y >= end_m.y - DEFAULT_ACCEPTANCE_RADIUS_M {
            off_leg_m = Some((position_m.x - end_m.x).abs());
        }
    });
    (off_leg_m.expect("flew the last leg"), from_end_m)
}

/// A plane flies the line to a waypoint whatever follows it (#1143).
#[test]
fn a_plane_flies_the_leg_to_a_waypoint_no_waypoint_follows() {
    let up_m = airframes::plane().start.position_m.z;
    let [north_m, east_m] = LAST_CORNER_M;
    let straight_on = waypoint(north_m, east_m + 500.0, up_m);
    let (followed_m, _) = last_leg_m(0.0, vec![straight_on]);
    let land = |vtol| Placed::Land { at: None, vtol };
    for (name, after) in [
        (
            "a back transition",
            vec![Placed::Transition(FlightRegime::Copter)],
        ),
        ("a land", vec![land(false)]),
        ("a VTOL land", vec![land(true)]),
        ("a return", vec![Placed::Return]),
        ("the plan's end", vec![]),
    ] {
        let (off_leg_m, _) = last_leg_m(0.0, after);
        check!(
            off_leg_m <= followed_m + LAST_LEG_MARGIN_M,
            "{name}: {followed_m} m off with a waypoint next"
        );
    }
}

#[test]
fn a_plane_loiters_around_the_plans_last_waypoint_and_a_held_one() {
    let radius_m = airframes::plane().guidance.loiter_radius_m;
    // A held waypoint is circled from the start of its leg; the last one only once passed.
    for (name, hold_s, joins_circle_early) in [
        ("the plan's end", 0.0, false),
        ("a hold", 2.0 * FLIGHT_S, true),
    ] {
        let (off_leg_m, from_end_m) = last_leg_m(hold_s, vec![]);
        // Measured 4.7 m off the leg along it, 36.9 m on the circle.
        check!(
            (off_leg_m > radius_m / 2.0) == joins_circle_early,
            "{name}: {off_leg_m} m"
        );
        check!(
            (from_end_m - radius_m).abs() < LOITER_MARGIN_M,
            "{name}: {from_end_m} m"
        );
    }
}
