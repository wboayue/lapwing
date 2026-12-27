//! Waypoint following: a square route flown at cruise speed, each leg on its line and at its
//! altitude, ending in a hold on the last corner; a leg behind flown nose first.

mod common;

use std::cell::RefCell;
use std::rc::Rc;

use assert2::check;
use lapwing::commanders::{RouteEnd, WaypointFollower};
use lapwing::{
    AltitudeHoldCommand, Command, Commander, ControlInput, LandCommand, Setpoint,
    TelemetryPublisher, TelemetryRecord, Vec2, VehicleState, WaypointCommand,
};
use lapwing_sim::{Wind, airframes};

use common::{
    ARRIVAL_UNDERSHOOT_M, FACING_DEG, Plant, ThenFly, fly, heading_error_deg, hover_at, pipeline,
    sim_loop, ticks,
};

const ALTITUDE_M: f32 = 5.0;
const SIDE_M: f32 = 20.0;
const CRUISE_MPS: f32 = 3.0;

/// Largest distance off a leg's line on its middle half, in m. Copter guidance flies to the
/// waypoint (with the leg's velocity fed forward), not along the line, so the corner cut
/// fades over the leg rather than being held off: about 1.5 m on the takeoff leg, under 1 m
/// on the others, measured on `quad_x`.
const MAX_CROSS_TRACK_M: f32 = 2.0;

/// Largest altitude error along a leg, in m (under 0.2 measured).
const MAX_ALTITUDE_ERROR_M: f32 = 0.3;

/// A corner of the route.
fn corner(north_m: f32, east_m: f32) -> WaypointCommand {
    WaypointCommand {
        position_m: Vec2::new(north_m, east_m),
        altitude_m: ALTITUDE_M,
        cruise_speed_mps: CRUISE_MPS,
        ..Default::default()
    }
}

/// Where `point` is relative to the leg from `from` to `to`: the fraction of the leg flown
/// along it, and the distance off its line, in m.
fn leg_position(point: Vec2, from: Vec2, to: Vec2) -> (f32, f32) {
    let leg = to - from;
    let along = leg.normalize();
    let offset = point - from;
    let along_m = offset.dot(&along);
    (along_m / leg.norm(), (offset - along * along_m).norm())
}

/// The worst of one leg, from reaching its start corner to reaching its end corner.
#[derive(Debug, Default, Clone, Copy)]
struct Leg {
    /// Off the line on the middle half of the leg; the ends round the corners, which the
    /// follower switches 3 m short of (its acceptance radius).
    cross_track_m: f32,
    altitude_m: f32,
    duration_s: f32,
}

#[test]
fn flies_a_square_on_its_legs_and_holds_the_last_corner() {
    // Takes off toward the first corner (not over the start: #359), then flies the square.
    let route = [
        corner(SIDE_M, 0.0),
        corner(SIDE_M, SIDE_M),
        corner(0.0, SIDE_M),
        corner(0.0, 0.0),
    ];
    let follower = WaypointFollower::new(route)
        .expect("waypoints")
        .with_route_end(RouteEnd::Hold);
    let mut flight_loop = sim_loop(follower, Wind::default());

    let mut legs = [Leg::default(); 3];
    let mut completed_s = None;
    fly(&mut flight_loop, 60.0, |flight_loop, elapsed_s| {
        let follower = flight_loop.commander();
        if completed_s.is_none() && follower.is_complete() {
            completed_s = Some(elapsed_s);
        }
        // Legs between corners: from corner `index − 1` to `index`, while `index` is active.
        let index = follower.current_index();
        if index == 0 || follower.is_complete() {
            return;
        }
        let state = flight_loop.state();
        let position = Vec2::new(state.position_m.x, state.position_m.y);
        let leg = &mut legs[index - 1];
        let (from, to) = (route[index - 1].position_m, route[index].position_m);
        let (fraction, cross_track_m) = leg_position(position, from, to);
        if (0.25..=0.75).contains(&fraction) {
            leg.cross_track_m = leg.cross_track_m.max(cross_track_m);
        }
        leg.altitude_m = leg.altitude_m.max((state.position_m.z - ALTITUDE_M).abs());
        leg.duration_s += common::TICK.as_secs_f32();
    });

    check!(completed_s.is_some(), "never reached the last corner");
    let leg_s = SIDE_M / CRUISE_MPS;
    for (index, leg) in legs.iter().enumerate() {
        check!(
            leg.cross_track_m < MAX_CROSS_TRACK_M,
            "leg {index}: {leg:?}"
        );
        check!(
            leg.altitude_m < MAX_ALTITUDE_ERROR_M,
            "leg {index}: {leg:?}"
        );
        // At cruise speed, give or take the turn at each end.
        check!(
            (leg.duration_s - leg_s).abs() < 0.3 * leg_s,
            "leg {index}: {leg:?}"
        );
    }
    let state = flight_loop.state();
    let last = route[3].position_m;
    let held_m = (Vec2::new(state.position_m.x, state.position_m.y) - last).norm();
    check!(held_m < 0.1, "{held_m} m off the last corner");
}

/// A leg behind the vehicle turns the nose toward it and flies it nose first, from a quarter of
/// the way along to the hold on its end (#452), within the square's line and hold bands.
#[test]
fn turns_to_fly_a_leg_behind_nose_first() {
    let behind = corner(-2.0 * SIDE_M, 0.0);
    let follower = WaypointFollower::new([behind])
        .expect("one waypoint")
        .with_route_end(RouteEnd::Hold);
    let mut flight_loop = sim_loop(follower, Wind::default());
    let bearing_rad = core::f32::consts::PI;

    let mut worst_deg: f32 = 0.0;
    let mut cross_track_m: f32 = 0.0;
    fly(&mut flight_loop, 40.0, |flight_loop, _| {
        let state = flight_loop.state();
        let position = Vec2::new(state.position_m.x, state.position_m.y);
        let (fraction, off_m) = leg_position(position, Vec2::zeros(), behind.position_m);
        if fraction >= 0.25 {
            worst_deg = worst_deg.max(heading_error_deg(state.heading_rad, bearing_rad));
        }
        if (0.25..=0.75).contains(&fraction) {
            cross_track_m = cross_track_m.max(off_m);
        }
    });

    check!(worst_deg < FACING_DEG);
    check!(cross_track_m < MAX_CROSS_TRACK_M);
    let state = flight_loop.state();
    let held_m = (Vec2::new(state.position_m.x, state.position_m.y) - behind.position_m).norm();
    check!(held_m < 0.1, "{held_m} m off the waypoint");
}

/// A descent from 30 m to a waypoint at 10 m stops on it: the target brakes to the waypoint
/// instead of snapping onto it at full descent rate (#403).
#[test]
fn descends_onto_a_lower_waypoint_without_sinking_past_it() {
    let route = [
        WaypointCommand {
            altitude_m: 30.0,
            ..Default::default()
        },
        WaypointCommand {
            altitude_m: 10.0,
            ..Default::default()
        },
    ];
    let follower = WaypointFollower::new(route)
        .expect("two waypoints")
        .with_route_end(RouteEnd::Hold);
    let mut flight_loop = sim_loop(follower, Wind::default());
    let mut lowest_m = f32::INFINITY;
    let mut descending = false;
    fly(&mut flight_loop, 60.0, |flight_loop, _| {
        let altitude_m = flight_loop.state().position_m.z;
        descending |= altitude_m > 25.0 && flight_loop.state().velocity_mps.z < -1.0;
        if descending {
            lowest_m = lowest_m.min(altitude_m);
        }
    });
    check!(descending);
    check!(
        10.0 - lowest_m < ARRIVAL_UNDERSHOOT_M,
        "lowest {lowest_m} m"
    );
}

/// Records each tick's attitude setpoint thrust.
struct ThrustLog(Rc<RefCell<Vec<f32>>>);

impl TelemetryPublisher for ThrustLog {
    fn publish(&mut self, record: &TelemetryRecord) {
        if let Setpoint::Attitude(setpoint) = record.setpoint {
            self.0.borrow_mut().push(setpoint.thrust);
        }
    }
}

/// A descent or a land from a settled hover speeds up at `descent_accel_mps2` rather than
/// stepping to its speed, so thrust dips about as far as that acceleration asks: hover · a / g,
/// 0.051 at ArduPilot's `WP_ACC_Z` of 1 m/s² (`libraries/AC_WPNav/AC_WPNav.cpp`), within
/// [`DESCENT_START_OVERSHOOT`]. #417: on the RealFlight eXplora, a descent step took thrust to
/// its floor and dropped the nose 10°; #476: a land step set off a roll cycle.
/// How far past the asked acceleration a descent's start may dip the thrust: the altitude loop
/// chases the speeding-up target 1.32× past it on `quad_x`'s descent and 1.24× on its land, on
/// thrust linear in the setpoint (#360); 1.5 leaves margin. A step to the descent speed dips
/// 0.52 (to 3 m/s), 10× the asked 0.051.
const DESCENT_START_OVERSHOOT: f32 = 1.5;

#[test]
fn starts_a_descent_without_a_thrust_step() {
    const DESCEND_AT_S: f32 = 15.0;
    let airframe = airframes::quad_x();
    let cases = [
        (
            "waypoint",
            ControlInput::Waypoint(WaypointCommand {
                altitude_m: 5.0,
                ..Default::default()
            }),
        ),
        ("land", ControlInput::Land(LandCommand::default())),
    ];
    for (case, input) in cases {
        let log = Rc::new(RefCell::new(Vec::new()));
        let commander = ThenFly {
            hover: hover_at(20.0),
            elapsed_s: 0.0,
            after_s: DESCEND_AT_S,
            input: Some(input),
        };
        let mut flight_loop = pipeline(&Plant::clean(airframe), commander, ThrustLog(log.clone()));
        fly(&mut flight_loop, DESCEND_AT_S + 1.0, |_, _| {});

        let thrust = log.borrow();
        let start = ticks(DESCEND_AT_S);
        let hover = thrust[start - 2];
        let lowest = thrust[start..]
            .iter()
            .copied()
            .fold(f32::INFINITY, f32::min);
        let allowed = hover * airframe.guidance.descent_accel_mps2 / lapwing::GRAVITY
            * DESCENT_START_OVERSHOOT;
        check!(
            hover - lowest < allowed,
            "{case}: hover {hover}, lowest {lowest}"
        );
    }
}

/// Records each tick's climb rate and least motor command.
struct ClimbLog(Rc<RefCell<Vec<(f32, f32, f32)>>>);

impl TelemetryPublisher for ClimbLog {
    fn publish(&mut self, record: &TelemetryRecord) {
        let least_motor = record.actuators.motors[..4]
            .iter()
            .copied()
            .fold(f32::INFINITY, f32::min);
        self.0.borrow_mut().push((
            record.state.position_m.z,
            record.state.velocity_mps.z,
            least_motor,
        ));
    }
}

/// Height of the climb's waypoint over the start, in m: the figure-eight's first (#958).
const CLIMB_TO_M: f32 = 40.0;

/// Share of `max_climb_mps` the climb may stray from it once under way: measured 3.00–3.04 m/s
/// at 3 m/s, within 1.3%; 10% is the issue's band (#958).
const CLIMB_RATE_BAND: f32 = 0.1;

/// Most a climb at `max_climb_mps` may rise past its waypoint, in m: measured 0.19–0.27 m over
/// a 40 m climb (0.11–0.13 m unlimited, a climb too short for the altitude loop's I to gather
/// the drag's share), so 0.4 m leaves 1.5× margin. Past the waypoint is the safe side (#343).
const CLIMB_OVERSHOOT_M: f32 = 0.4;

/// A waypoint 40 m above the start is climbed to at `max_climb_mps` (ArduPilot's `WP_SPD_UP`,
/// PX4's `MPC_Z_V_AUTO_UP`), not at full thrust, and braked onto at `descent_accel_mps2`, so no
/// motor dips under its hover command by more than that braking asks: hover · a / g of thrust
/// (0.10 at `WP_ACC_Z`'s 1 m/s²), times [`DESCENT_START_OVERSHOOT`]; a motor command moves
/// less than its thrust share on a thrust curve of exponent 1 or more (measured 0.03 under
/// hover at most). Unlimited, the climb fails the check on `quad_x` (a motor at 0.39 against
/// its 0.64 hover) and `quail_x4` (0.35 against 0.49); `quadcopter_x`'s braking stays within
/// it (0.53 against 0.60), so it guards the climb rate there only (#958). The vehicle stops
/// within [`CLIMB_OVERSHOOT_M`] above the waypoint.
#[test]
fn climbs_to_a_high_waypoint_at_the_limit_and_brakes_without_a_motor_cut() {
    for (name, airframe) in [
        ("quad_x", airframes::quad_x()),
        ("quadcopter_x", airframes::quadcopter_x()),
        ("quail_x4", airframes::quail_x4()),
    ] {
        let log = Rc::new(RefCell::new(Vec::new()));
        let follower = WaypointFollower::new([WaypointCommand {
            altitude_m: CLIMB_TO_M,
            ..Default::default()
        }])
        .expect("one waypoint")
        .with_route_end(RouteEnd::Hold);
        let mut flight_loop = pipeline(&Plant::clean(airframe), follower, ClimbLog(log.clone()));
        fly(&mut flight_loop, 40.0, |_, _| {});

        let ticks_flown = log.borrow();
        let limit_mps = airframe.guidance.max_climb_mps;
        // Once under way: from a quarter of the way up, past the 1 m/s² start (4.5 m at 3 m/s).
        let under_way = ticks_flown
            .iter()
            .position(|&(z, ..)| z > CLIMB_TO_M / 4.0)
            .expect("climbed");
        let top = ticks_flown[under_way..]
            .iter()
            .position(|&(_, climb, _)| climb <= 0.0)
            .map_or(ticks_flown.len(), |i| under_way + i);
        // The brake starts 4.5 m short of the waypoint at 3 m/s: the rate is read short of it.
        let steady = ticks_flown[under_way..top]
            .iter()
            .filter(|&&(z, ..)| z < CLIMB_TO_M - 10.0);
        let (slowest_mps, fastest_mps) = steady.fold((f32::INFINITY, 0.0_f32), |(lo, hi), t| {
            (lo.min(t.1), hi.max(t.1))
        });
        check!(
            (fastest_mps - limit_mps).abs() <= CLIMB_RATE_BAND * limit_mps,
            "{name}: fastest {fastest_mps} m/s"
        );
        check!(
            (slowest_mps - limit_mps).abs() <= CLIMB_RATE_BAND * limit_mps,
            "{name}: slowest {slowest_mps} m/s"
        );

        // The hover command: the last second, settled on the waypoint.
        let held = &ticks_flown[ticks_flown.len() - ticks(1.0)..];
        let hover_motor = held.iter().map(|t| t.2).sum::<f32>() / held.len() as f32;
        let least_motor = ticks_flown[under_way..]
            .iter()
            .map(|t| t.2)
            .fold(f32::INFINITY, f32::min);
        let allowed = hover_motor * airframe.guidance.descent_accel_mps2 / lapwing::GRAVITY
            * DESCENT_START_OVERSHOOT;
        check!(
            hover_motor - least_motor < allowed,
            "{name}: hover {hover_motor}, least {least_motor}"
        );
        let highest_m = ticks_flown
            .iter()
            .map(|t| t.0)
            .fold(f32::NEG_INFINITY, f32::max);
        check!(
            highest_m - CLIMB_TO_M < CLIMB_OVERSHOOT_M,
            "{name}: highest {highest_m} m"
        );
    }
}

/// The figure-eight's second waypoint (`flights/figure_eight.csv`): north and east of the
/// first, in m, 0.43 m under it, flown at 7 m/s.
const SWITCH_TO: Vec2 = Vec2::new(-7.76, -7.5);
const SWITCH_TO_M: f32 = 39.57;
const SWITCH_CRUISE_MPS: f32 = 7.0;

/// Most the thrust setpoint may drop in one tick across the switch: measured 0.002 shedding the
/// climb on `quadcopter_x` and `quail_x4`, 0.12–0.14 braking onto the new waypoint at once;
/// 0.01 leaves 4× margin (#958).
const SWITCH_THRUST_STEP: f32 = 0.01;

/// A route that switches to a waypoint just under the climb's while the climb brakes onto it
/// sheds the climb at `descent_accel_mps2` instead of braking onto the new waypoint at once, as
/// the figure-eight's second leg does, so thrust moves without a step: braking at once cut
/// `quadcopter_x`'s thrust from 0.44 to 0.30 in one tick (#958).
#[test]
fn a_switch_to_a_lower_waypoint_mid_brake_sheds_the_climb_without_a_thrust_step() {
    for (name, airframe) in [
        ("quadcopter_x", airframes::quadcopter_x()),
        ("quail_x4", airframes::quail_x4()),
    ] {
        let log = Rc::new(RefCell::new(Vec::new()));
        let follower = WaypointFollower::new([
            WaypointCommand {
                altitude_m: CLIMB_TO_M,
                cruise_speed_mps: SWITCH_CRUISE_MPS,
                ..Default::default()
            },
            WaypointCommand {
                position_m: SWITCH_TO,
                altitude_m: SWITCH_TO_M,
                cruise_speed_mps: SWITCH_CRUISE_MPS,
                ..Default::default()
            },
        ])
        .expect("two waypoints")
        .with_route_end(RouteEnd::Hold);
        let mut flight_loop = pipeline(&Plant::clean(airframe), follower, ThrustLog(log.clone()));
        fly(&mut flight_loop, 30.0, |_, _| {});

        // From well into the climb, past the liftoff's spool-up.
        let largest_drop = log.borrow()[ticks(5.0)..]
            .windows(2)
            .map(|pair| pair[0] - pair[1])
            .fold(0.0_f32, f32::max);
        check!(
            largest_drop < SWITCH_THRUST_STEP,
            "{name}: largest one-tick drop {largest_drop}"
        );
    }
}

/// Each tick's attitude setpoint, least motor command, and whether the waypoint flown is past
/// the climb's.
struct LegStartLog(Rc<RefCell<Vec<LegStartTick>>>);

#[derive(Clone, Copy)]
struct LegStartTick {
    roll_rad: f32,
    pitch_rad: f32,
    least_motor: f32,
    lateral: bool,
}

impl TelemetryPublisher for LegStartLog {
    fn publish(&mut self, record: &TelemetryRecord) {
        let Setpoint::Attitude(setpoint) = record.setpoint else {
            return;
        };
        let lateral = matches!(
            record.command.input,
            lapwing::ControlInput::Waypoint(waypoint) if waypoint.position_m != Vec2::zeros()
        );
        self.0.borrow_mut().push(LegStartTick {
            roll_rad: setpoint.roll_rad,
            pitch_rad: setpoint.pitch_rad,
            least_motor: record.actuators.motors[..4]
                .iter()
                .copied()
                .fold(f32::INFINITY, f32::min),
            lateral,
        });
    }
}

/// The figure-eight's third waypoint (`flights/figure_eight.csv`), north and east in m, and
/// its height.
const SECOND_SWITCH_TO: Vec2 = Vec2::new(-15.0, -12.99);
const SECOND_SWITCH_TO_M: f32 = 38.33;

/// Most a motor may dip under its hover command across the figure-eight's first two lateral
/// switches on `quadcopter_x`: measured 0.109, 1.4× margin; 0.238 with the leg's start
/// unshaped (#970).
const QUADCOPTER_X_LEG_START_DIP: f32 = 0.15;

/// [`QUADCOPTER_X_LEG_START_DIP`] on `quail_x4`, which hovers with less of its motors' range
/// below it: measured 0.201, 1.2× margin; 0.347 unshaped (#970).
const QUAIL_X4_LEG_START_DIP: f32 = 0.24;

/// Most the roll or pitch setpoint may move in one tick at a leg's start, in radians: measured
/// 1.4–1.5° across the figure-eight's switches (a braking request passing the jerk limit at once,
/// ramped over the navigation period), 1.7× margin; unshaped, 19.4° (#970).
const LEG_START_TILT_STEP_RAD: f32 = 2.5_f32.to_radians();

/// The start of a lateral leg leans the vehicle over gradually and turns it with a rate that
/// builds, so neither the tilt nor the yaw moment steps and no motor dips far under hover: the
/// figure-eight's climb to 40 m and its first two lateral legs, at 7 m/s. Unshaped, the tilt
/// setpoint stepped 19.4° in a tick and quail_x4's least motor fell 0.35 under hover; on
/// RealFlight's Quail X4 a motor reached 0 (#970). With the jerk limit off, quadcopter_x dips
/// 0.207 and the tilt steps 3.9°; with the tilt ramp off, quail_x4 dips 0.305 and the tilt steps
/// 8.0°; turning at the full yaw rate at once, quadcopter_x dips 0.249 and the tilt steps 3.9°.
#[test]
fn a_lateral_leg_starts_without_a_tilt_step_or_a_motor_dip() {
    for (name, airframe, allowed_dip) in [
        (
            "quadcopter_x",
            airframes::quadcopter_x(),
            QUADCOPTER_X_LEG_START_DIP,
        ),
        ("quail_x4", airframes::quail_x4(), QUAIL_X4_LEG_START_DIP),
    ] {
        let log = Rc::new(RefCell::new(Vec::new()));
        let follower = WaypointFollower::new([
            WaypointCommand {
                altitude_m: CLIMB_TO_M,
                cruise_speed_mps: SWITCH_CRUISE_MPS,
                ..Default::default()
            },
            WaypointCommand {
                position_m: SWITCH_TO,
                altitude_m: SWITCH_TO_M,
                cruise_speed_mps: SWITCH_CRUISE_MPS,
                ..Default::default()
            },
            WaypointCommand {
                position_m: SECOND_SWITCH_TO,
                altitude_m: SECOND_SWITCH_TO_M,
                cruise_speed_mps: SWITCH_CRUISE_MPS,
                ..Default::default()
            },
        ])
        .expect("three waypoints")
        .with_route_end(RouteEnd::Hold);
        let mut flight_loop = pipeline(&Plant::clean(airframe), follower, LegStartLog(log.clone()));
        fly(&mut flight_loop, 30.0, |_, _| {});

        let ticks_flown = log.borrow();
        let first_lateral = ticks_flown
            .iter()
            .position(|tick| tick.lateral)
            .expect("switched to the first lateral leg");
        // From the tick before the switch, so its first step counts.
        let legs = &ticks_flown[first_lateral - 1..];
        let largest_step_rad = largest_tilt_step_rad(legs);
        check!(
            largest_step_rad < LEG_START_TILT_STEP_RAD,
            "{name}: largest one-tick tilt step {}°",
            largest_step_rad.to_degrees()
        );

        // The hover command: the last second, held on the last waypoint.
        let held = &ticks_flown[ticks_flown.len() - ticks(1.0)..];
        let hover_motor = held.iter().map(|tick| tick.least_motor).sum::<f32>() / held.len() as f32;
        let least_motor = legs
            .iter()
            .map(|tick| tick.least_motor)
            .fold(f32::INFINITY, f32::min);
        check!(
            hover_motor - least_motor < allowed_dip,
            "{name}: hover {hover_motor}, least {least_motor}"
        );
    }
}

/// Hovers on waypoint flight at the origin, holds altitude from [`HOLD_FROM_S`], then flies a
/// lateral leg from [`LEG_FROM_S`]: waypoint flight entered from another input.
struct HoldThenLeg {
    hover: common::Hover,
    elapsed_s: f32,
}

/// When [`HoldThenLeg`] switches to altitude hold, and then to the leg, in seconds: settled
/// from the climb, then held for 3 s.
const HOLD_FROM_S: f32 = 12.0;
const LEG_FROM_S: f32 = 15.0;
/// [`HoldThenLeg`]'s height, in m, clear of the ground for a 7 m/s leg.
const HOLD_ALTITUDE_M: f32 = 20.0;

impl Commander for HoldThenLeg {
    fn next_command(&mut self, dt: f32, state: &VehicleState) -> Command {
        self.elapsed_s += dt;
        if self.elapsed_s >= LEG_FROM_S {
            return Command::new(
                true,
                ControlInput::Waypoint(WaypointCommand {
                    position_m: Vec2::new(35.0, 35.0),
                    altitude_m: HOLD_ALTITUDE_M,
                    cruise_speed_mps: SWITCH_CRUISE_MPS,
                    ..Default::default()
                }),
            );
        }
        if self.elapsed_s >= HOLD_FROM_S {
            return Command::new(
                true,
                ControlInput::AltitudeHold(AltitudeHoldCommand::default()),
            );
        }
        self.hover.next_command(dt, state)
    }
}

/// Waypoint flight entered from altitude hold starts its leg from the tilt the vehicle flies,
/// as a leg started in waypoint flight does: 50 m north-east at 7 m/s. Starting the tilt ramp
/// and the jerk limit afresh instead, the tilt setpoint stepped 19.1° in a tick on both
/// airframes, and quail_x4's least motor fell 0.22 under hover (#970).
#[test]
fn a_leg_entered_from_altitude_hold_starts_without_a_tilt_step() {
    for (name, airframe, allowed_dip) in [
        (
            "quadcopter_x",
            airframes::quadcopter_x(),
            QUADCOPTER_X_LEG_START_DIP,
        ),
        ("quail_x4", airframes::quail_x4(), QUAIL_X4_LEG_START_DIP),
    ] {
        let log = Rc::new(RefCell::new(Vec::new()));
        let commander = HoldThenLeg {
            hover: hover_at(HOLD_ALTITUDE_M),
            elapsed_s: 0.0,
        };
        let mut flight_loop =
            pipeline(&Plant::clean(airframe), commander, LegStartLog(log.clone()));
        fly(&mut flight_loop, LEG_FROM_S + 6.0, |_, _| {});

        let ticks_flown = log.borrow();
        let first_lateral = ticks_flown
            .iter()
            .position(|tick| tick.lateral)
            .expect("switched to the leg");
        // The hover command: the last second of the altitude hold.
        let held = &ticks_flown[first_lateral - ticks(1.0)..first_lateral];
        let hover_motor = held.iter().map(|tick| tick.least_motor).sum::<f32>() / held.len() as f32;
        // From the tick before the switch, so its first step counts.
        let leg = &ticks_flown[first_lateral - 1..];
        check!(
            largest_tilt_step_rad(leg) < LEG_START_TILT_STEP_RAD,
            "{name}: largest one-tick tilt step {}°",
            largest_tilt_step_rad(leg).to_degrees()
        );
        let least_motor = leg
            .iter()
            .map(|tick| tick.least_motor)
            .fold(f32::INFINITY, f32::min);
        check!(
            hover_motor - least_motor < allowed_dip,
            "{name}: hover {hover_motor}, least {least_motor}"
        );
    }
}

/// The most the roll or pitch setpoint moves between two of `ticks_flown`, in radians.
fn largest_tilt_step_rad(ticks_flown: &[LegStartTick]) -> f32 {
    ticks_flown
        .windows(2)
        .map(|pair| {
            let roll_rad = (pair[1].roll_rad - pair[0].roll_rad).abs();
            roll_rad.max((pair[1].pitch_rad - pair[0].pitch_rad).abs())
        })
        .fold(0.0_f32, f32::max)
}

/// Hovers on waypoint flight at the origin, drifts north-east at `drift_mps` from
/// [`DRIFT_FROM_S`], then flies a 7 m/s leg south-west from [`DRIFT_LEG_FROM_S`]: a leg started
/// against the vehicle's velocity.
struct DriftThenLeg {
    hover: common::Hover,
    elapsed_s: f32,
    drift_mps: f32,
}

/// When [`DriftThenLeg`] starts drifting, and then the leg, in seconds: settled from the
/// climb, then drifting long enough to reach its speed.
const DRIFT_FROM_S: f32 = 12.0;
const DRIFT_LEG_FROM_S: f32 = 16.0;
/// [`DriftThenLeg`]'s height, in m.
const DRIFT_ALTITUDE_M: f32 = 20.0;

impl Commander for DriftThenLeg {
    fn next_command(&mut self, dt: f32, state: &VehicleState) -> Command {
        self.elapsed_s += dt;
        let leg = |position_m: Vec2, cruise_speed_mps: f32| {
            Command::new(
                true,
                ControlInput::Waypoint(WaypointCommand {
                    position_m,
                    altitude_m: DRIFT_ALTITUDE_M,
                    cruise_speed_mps,
                    ..Default::default()
                }),
            )
        };
        if self.elapsed_s >= DRIFT_LEG_FROM_S {
            return leg(Vec2::new(-35.0, -35.0), SWITCH_CRUISE_MPS);
        }
        if self.elapsed_s >= DRIFT_FROM_S {
            return leg(Vec2::new(35.0, 35.0), self.drift_mps);
        }
        self.hover.next_command(dt, state)
    }
}

/// Each tick of a [`DriftThenLeg`] flight: the time, the attitude setpoint's tilt from level,
/// the least motor command, and the position (north, east).
struct DriftLog(Rc<RefCell<Vec<DriftTick>>>);

#[derive(Clone, Copy)]
struct DriftTick {
    time_s: f32,
    setpoint_tilt_rad: f32,
    least_motor: f32,
    position_m: Vec2,
}

impl TelemetryPublisher for DriftLog {
    fn publish(&mut self, record: &TelemetryRecord) {
        let Setpoint::Attitude(setpoint) = record.setpoint else {
            return;
        };
        let tilt_cos = setpoint.roll_rad.cos() * setpoint.pitch_rad.cos();
        self.0.borrow_mut().push(DriftTick {
            time_s: record.time.as_secs_f32(),
            setpoint_tilt_rad: tilt_cos.clamp(-1.0, 1.0).acos(),
            least_motor: record.actuators.motors[..4]
                .iter()
                .copied()
                .fold(f32::INFINITY, f32::min),
            position_m: record.state.position_m.xy(),
        });
    }
}

/// How a [`DriftThenLeg`] leg started: the seconds until its tilt setpoint passed
/// [`LEG_START_TILT_RAD`] (`None` within the flight), the most the vehicle carried on
/// north-east past where it started the leg, in m, and the least motor's dip under the hover
/// command of the second before the drift.
fn fly_drift_then_leg(
    airframe: lapwing_sim::airframes::Airframe,
    drift_mps: f32,
) -> (Option<f32>, f32, f32) {
    let log = Rc::new(RefCell::new(Vec::new()));
    let commander = DriftThenLeg {
        hover: hover_at(DRIFT_ALTITUDE_M),
        elapsed_s: 0.0,
        drift_mps,
    };
    let mut flight_loop = pipeline(&Plant::clean(airframe), commander, DriftLog(log.clone()));
    fly(&mut flight_loop, DRIFT_LEG_FROM_S + 6.0, |_, _| {});

    let ticks_flown = log.borrow();
    let hovering = ticks_flown
        .iter()
        .filter(|tick| (DRIFT_FROM_S - 1.0..DRIFT_FROM_S).contains(&tick.time_s));
    let (sum, count) = hovering.fold((0.0, 0), |(sum, n), tick| (sum + tick.least_motor, n + 1));
    let hover_motor = sum / count as f32;
    let start = ticks_flown
        .iter()
        .position(|tick| tick.time_s >= DRIFT_LEG_FROM_S)
        .expect("flew the leg");
    let leg = &ticks_flown[start..];
    let to_tilt_s = leg
        .iter()
        .find(|tick| tick.setpoint_tilt_rad > LEG_START_TILT_RAD)
        .map(|tick| tick.time_s - leg[0].time_s);
    let north_east = Vec2::new(1.0, 1.0).normalize();
    let carry_m = leg
        .iter()
        .map(|tick| (tick.position_m - leg[0].position_m).dot(&north_east))
        .fold(0.0_f32, f32::max);
    let least_motor = leg
        .iter()
        .map(|tick| tick.least_motor)
        .fold(f32::INFINITY, f32::min);
    (to_tilt_s, carry_m, hover_motor - least_motor)
}

/// The tilt a leg's start is timed to, in radians: 20°, `g · tan 20°` = 3.57 m/s² of the
/// lateral acceleration.
const LEG_START_TILT_RAD: f32 = 20.0_f32.to_radians();

/// Least time a leg's start may take to lean to [`LEG_START_TILT_RAD`], in seconds: 3.57 m/s²
/// at ArduPilot's horizontal jerk (`PSC_NE_JERK`, 5 m/s³) takes 0.71 s, less about 10% for the
/// tilt ramped over the 20 ms navigation period. Measured 0.73–0.77 s; at the braking jerk,
/// 0.09–0.10 s (#970).
const LEG_START_MIN_TO_TILT_S: f32 = 0.65;

/// Drifts [`DriftThenLeg`] starts its leg against, in m/s, each slower than the least speed
/// that counts as braking (0.18–0.36 m/s against the leg at its start): 25 and 50 times the
/// 0.006–0.008 m/s RealFlight's Quail X4 hovered at against its figure-eight's first leg
/// (#970), the faster one past 0.25 m/s, which would brake.
const SLOW_DRIFTS_MPS: [f32; 2] = [0.2, 0.4];

/// A leg started against a slow drift leans over at the jerk limit, as from rest: a hover's
/// drift is no stop to brake from. Treating any speed against the leg as braking, both
/// airframes leaned 20° in 0.09–0.10 s, as RealFlight's Quail X4 did on every figure-eight
/// (#970).
#[test]
fn a_leg_started_against_a_slow_drift_leans_over_at_the_jerk_limit() {
    for (name, airframe, allowed_dip) in [
        (
            "quadcopter_x",
            airframes::quadcopter_x(),
            QUADCOPTER_X_LEG_START_DIP,
        ),
        ("quail_x4", airframes::quail_x4(), QUAIL_X4_LEG_START_DIP),
    ] {
        for drift_mps in SLOW_DRIFTS_MPS {
            let (to_tilt_s, _, dip) = fly_drift_then_leg(airframe, drift_mps);
            let to_tilt_s = to_tilt_s.expect("leaned to 20°");
            check!(
                to_tilt_s >= LEG_START_MIN_TO_TILT_S,
                "{name} at {drift_mps} m/s: 20° in {to_tilt_s} s"
            );
            check!(
                dip < allowed_dip,
                "{name} at {drift_mps} m/s: dipped {dip} under hover"
            );
        }
    }
}

/// Drifts [`DriftThenLeg`] starts its leg against, in m/s, each faster than the least speed
/// that counts as braking (0.65–0.68 and 1.29–1.34 m/s against the leg at its start), and the
/// most the vehicle may carry on past where it started, in m: measured 0.18–0.20 and
/// 0.48–0.53 m braking at the braking jerk, 1.2× margin. Leaning over at the jerk limit
/// instead, the slower drift carried 0.30–0.39 m (#970).
const FAST_DRIFTS: [(f32, f32); 2] = [(0.75, 0.25), (1.5, 0.65)];

/// A leg started against a faster drift brakes it promptly, at the braking jerk limit: the
/// least speed that counts as braking stays well under a real stop's.
#[test]
fn a_leg_started_against_a_fast_drift_brakes_promptly() {
    for (name, airframe) in [
        ("quadcopter_x", airframes::quadcopter_x()),
        ("quail_x4", airframes::quail_x4()),
    ] {
        for (drift_mps, max_carry_m) in FAST_DRIFTS {
            let (_, carry_m, _) = fly_drift_then_leg(airframe, drift_mps);
            check!(
                carry_m < max_carry_m,
                "{name} at {drift_mps} m/s: carried {carry_m} m"
            );
        }
    }
}

/// Hovers on waypoint flight at the origin until [`TURN_LEG_FROM_S`], flies north toward
/// [`TURN_LEG_END`] at [`SWITCH_CRUISE_MPS`], and once past [`TURN_SWITCH_AT_M`] north switches
/// to `next`: a turn commanded at speed.
struct TurnAtSpeed {
    hover: common::Hover,
    elapsed_s: f32,
    next: Vec2,
    switched: bool,
}

/// When [`TurnAtSpeed`] starts north: settled from the climb.
const TURN_LEG_FROM_S: f32 = 12.0;
/// [`TurnAtSpeed`]'s first waypoint, north and east in m: far enough to be at cruise speed by
/// [`TURN_SWITCH_AT_M`].
const TURN_LEG_END: Vec2 = Vec2::new(80.0, 0.0);
/// How far north [`TurnAtSpeed`] switches, in m: at cruise speed (6.6–6.7 m/s measured).
const TURN_SWITCH_AT_M: f32 = 40.0;

impl Commander for TurnAtSpeed {
    fn next_command(&mut self, dt: f32, state: &VehicleState) -> Command {
        self.elapsed_s += dt;
        if self.elapsed_s < TURN_LEG_FROM_S {
            return self.hover.next_command(dt, state);
        }
        self.switched |= state.position_m.x >= TURN_SWITCH_AT_M;
        Command::new(
            true,
            ControlInput::Waypoint(WaypointCommand {
                position_m: if self.switched {
                    self.next
                } else {
                    TURN_LEG_END
                },
                altitude_m: HOLD_ALTITUDE_M,
                cruise_speed_mps: SWITCH_CRUISE_MPS,
                ..Default::default()
            }),
        )
    }
}

/// Each tick's attitude setpoint and the waypoint flown.
struct TurnLog(Rc<RefCell<Vec<(LegStartTick, Vec2)>>>);

impl TelemetryPublisher for TurnLog {
    fn publish(&mut self, record: &TelemetryRecord) {
        let (Setpoint::Attitude(setpoint), ControlInput::Waypoint(waypoint)) =
            (record.setpoint, record.command.input)
        else {
            return;
        };
        let tick = LegStartTick {
            roll_rad: setpoint.roll_rad,
            pitch_rad: setpoint.pitch_rad,
            least_motor: record.actuators.motors[..4]
                .iter()
                .copied()
                .fold(f32::INFINITY, f32::min),
            lateral: true,
        };
        self.0.borrow_mut().push((tick, waypoint.position_m));
    }
}

/// A reversal and a 90° corner commanded at 7 m/s swing the tilt over a few navigation periods,
/// braking and turning under the braking jerk limit, rather than stepping it in one. With the
/// limit off, the tilt setpoint stepped 10.2° in a tick on the reversal and 7.3° on the corner
/// on quadcopter_x, 9.7° and 7.0° on quail_x4; at the default it steps 0.9° at most (#973).
#[test]
fn a_turn_commanded_at_speed_swings_the_tilt_without_a_step() {
    for (name, airframe) in [
        ("quadcopter_x", airframes::quadcopter_x()),
        ("quail_x4", airframes::quail_x4()),
    ] {
        for (turn, next) in [
            ("reversal", Vec2::zeros()),
            ("corner", Vec2::new(TURN_SWITCH_AT_M, 40.0)),
        ] {
            let log = Rc::new(RefCell::new(Vec::new()));
            let commander = TurnAtSpeed {
                hover: hover_at(HOLD_ALTITUDE_M),
                elapsed_s: 0.0,
                next,
                switched: false,
            };
            let mut flight_loop =
                pipeline(&Plant::clean(airframe), commander, TurnLog(log.clone()));
            fly(&mut flight_loop, TURN_LEG_FROM_S + 20.0, |_, _| {});

            let ticks_flown = log.borrow();
            let leg_start = ticks(TURN_LEG_FROM_S);
            let switched = leg_start
                + ticks_flown[leg_start..]
                    .iter()
                    .position(|(_, waypoint)| *waypoint == next)
                    .expect("switched at speed");
            // From the tick before the switch, so its first step counts.
            let turned: Vec<LegStartTick> = ticks_flown[switched - 1..]
                .iter()
                .map(|(tick, _)| *tick)
                .collect();
            let largest_step_rad = largest_tilt_step_rad(&turned);
            check!(
                largest_step_rad < LEG_START_TILT_STEP_RAD,
                "{name} {turn}: largest one-tick tilt step {}°",
                largest_step_rad.to_degrees()
            );
        }
    }
}
