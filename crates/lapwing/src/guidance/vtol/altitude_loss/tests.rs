use assert2::check;

use super::*;
use crate::{AbsoluteRateCommand, AttitudeCommand, Vec3, WaypointCommand};

const DT: f32 = 0.25;
/// Where the transition begins, in m: nonzero, so a flipped sign shows.
const START_M: f32 = 40.0;
const LIMIT_M: f32 = 10.0;
/// So a sink of 8 m/s counts 8 m.
const DECEL_MPS2: f32 = 4.0;

fn config() -> TransitionConfig {
    TransitionConfig {
        altitude_loss_limit_m: LIMIT_M,
        altitude_loss_decel_mps2: DECEL_MPS2,
        ..Default::default()
    }
}

fn at(altitude_m: f32) -> VehicleState {
    climbing(altitude_m, 0.0)
}

/// At `altitude_m`, climbing at `climb_mps` (sinking when negative).
fn climbing(altitude_m: f32, climb_mps: f32) -> VehicleState {
    VehicleState {
        position_m: Vec3::new(0.0, 0.0, altitude_m),
        velocity_mps: Vec3::new(0.0, 0.0, climb_mps),
        ..Default::default()
    }
}

fn waypoint_at(altitude_m: f32) -> ControlInput {
    ControlInput::Waypoint(WaypointCommand {
        altitude_m,
        ..Default::default()
    })
}

/// Whether the tick at `altitude_m`, level, exceeds [`LIMIT_M`], flying `input`.
fn exceeds(
    loss: &mut AltitudeLoss,
    mode: FlightMode,
    input: &ControlInput,
    altitude_m: f32,
) -> bool {
    loss.exceeds(DT, &config(), mode, input, &at(altitude_m))
}

/// A watch whose last copter tick was at `start_m`.
fn began_at(start_m: f32) -> AltitudeLoss {
    let mut loss = AltitudeLoss::new();
    check!(!exceeds(
        &mut loss,
        FlightMode::Copter,
        &waypoint_at(start_m),
        start_m
    ));
    loss
}

/// A tick of the transition or the plane flight after it exceeds the limit past it and not
/// before, below where the transition began or, in plane flight, below a lower waypoint. Sticks
/// and offboard rates are watched through the transition only.
#[test]
fn a_loss_past_the_limit_exceeds_it() {
    use FlightMode::{Plane, ToPlane};
    let level = waypoint_at(START_M);
    let lower = waypoint_at(START_M - 5.0);
    let higher = waypoint_at(START_M + 20.0);
    let unknown = waypoint_at(f32::NAN);
    let sticks = ControlInput::Attitude(AttitudeCommand::default());
    let rates = ControlInput::AbsoluteRate(AbsoluteRateCommand::default());
    // (what, mode, input, altitude, exceeds)
    let cases = [
        ("ramp, short of it", ToPlane, level, 30.5, false),
        ("ramp, at it", ToPlane, level, 30.0, false),
        ("ramp, past it", ToPlane, level, 29.5, true),
        ("ramp, climbed", ToPlane, level, 60.0, false),
        ("ramp to a lower waypoint", ToPlane, lower, 29.5, true),
        ("ramp on sticks", ToPlane, sticks, 29.5, true),
        ("ramp on rates", ToPlane, rates, 29.5, true),
        ("plane, short of it", Plane, level, 30.5, false),
        ("plane, past it", Plane, level, 29.5, true),
        ("plane, descending to it", Plane, lower, 25.5, false),
        ("plane, past a descent", Plane, lower, 24.5, true),
        ("plane, short of a climb", Plane, higher, 30.5, false),
        ("plane, sunk below a climb", Plane, higher, 29.5, true),
        ("plane, waypoint height NaN", Plane, unknown, 29.5, true),
        ("plane on sticks", Plane, sticks, 0.0, false),
        ("plane on rates", Plane, rates, 0.0, false),
    ];
    for (what, mode, input, altitude_m, expected) in cases {
        let mut loss = began_at(START_M);
        check!(
            exceeds(&mut loss, mode, &input, altitude_m) == expected,
            "{what}"
        );
    }
}

/// A sink counts the height it takes to stop, v² / (2 · decel); a climb counts nothing back, and a
/// climb rate that isn't known counts nothing.
#[test]
fn a_sink_counts_the_height_it_takes_to_stop() {
    let level = waypoint_at(START_M);
    // (altitude, climb rate, exceeds): 8 m/s of sink takes 8 m, 10 m/s 12.5 m.
    let cases = [
        (START_M - 1.5, -8.0, false),  // 9.5 m
        (START_M - 2.5, -8.0, true),   // 10.5 m
        (START_M, -10.0, true),        // 12.5 m, none of it lost yet
        (START_M + 3.0, -10.0, false), // 9.5 m
        (START_M - 9.5, 8.0, false),
        (START_M - 10.5, 8.0, true),
        (START_M - 9.5, f32::NAN, false),
        (START_M - 10.5, f32::NAN, true),
        (START_M - 9.5, f32::INFINITY, false),
        (START_M - 10.5, f32::INFINITY, true),
        (START_M, f32::NEG_INFINITY, false),
    ];
    for mode in [FlightMode::ToPlane, FlightMode::Plane] {
        for (altitude_m, climb_mps, expected) in cases {
            let mut loss = began_at(START_M);
            let state = climbing(altitude_m, climb_mps);
            check!(
                loss.exceeds(DT, &config(), mode, &level, &state) == expected,
                "{mode:?} at {altitude_m} m, {climb_mps} m/s"
            );
        }
    }
}

/// A height that isn't finite exceeds nothing, whichever side it is on, and neither does any
/// loss with the limit at 0.
#[test]
fn an_unknown_height_or_no_limit_exceeds_nothing() {
    for mode in [FlightMode::ToPlane, FlightMode::Plane] {
        for altitude_m in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            let mut loss = began_at(START_M);
            check!(
                !exceeds(&mut loss, mode, &waypoint_at(START_M), altitude_m),
                "{mode:?} at {altitude_m}"
            );
        }
        let mut loss = began_at(START_M);
        let input = waypoint_at(START_M);
        let off = TransitionConfig {
            altitude_loss_limit_m: 0.0,
            ..config()
        };
        check!(!loss.exceeds(DT, &off, mode, &input, &at(-1_000.0)));
        // No start to lose height from.
        check!(!exceeds(&mut AltitudeLoss::new(), mode, &input, 0.0));
    }
    let mut loss = began_at(START_M);
    let bottomless = waypoint_at(f32::NEG_INFINITY);
    check!(!exceeds(&mut loss, FlightMode::Plane, &bottomless, 0.0));
}

/// The watch runs through the whole transition, however long, and for 5 s of the plane flight
/// after it.
#[test]
fn the_watch_ends_5_s_into_plane_flight() {
    let level = waypoint_at(START_M);
    let mut loss = began_at(START_M);
    // 30 s of transition.
    for _ in 0..120 {
        check!(!exceeds(&mut loss, FlightMode::ToPlane, &level, START_M));
    }
    check!(exceeds(&mut loss, FlightMode::ToPlane, &level, 0.0));
    // Ticks of 0.25 s are exact: 19 of them are 4.75 s.
    for tick in 1..=19 {
        check!(
            exceeds(&mut loss, FlightMode::Plane, &level, 0.0),
            "tick {tick}"
        );
    }
    for tick in 20..=40 {
        check!(
            !exceeds(&mut loss, FlightMode::Plane, &level, 0.0),
            "tick {tick}"
        );
    }
}

/// The time runs in plane flight on any input, so a waypoint sent late isn't judged by a
/// transition long over.
#[test]
fn the_watch_runs_out_on_sticks_too() {
    let sticks = ControlInput::Attitude(AttitudeCommand::default());
    let mut loss = began_at(START_M);
    for _ in 0..20 {
        exceeds(&mut loss, FlightMode::Plane, &sticks, START_M);
    }
    let level = waypoint_at(START_M);
    check!(!exceeds(&mut loss, FlightMode::Plane, &level, 0.0));
}

/// A back transition ends the watch, given up or not, and each forward transition is watched
/// afresh from its own start.
#[test]
fn each_forward_transition_is_watched_from_its_own_start() {
    let level = waypoint_at(START_M);
    let mut loss = began_at(START_M);
    check!(!exceeds(&mut loss, FlightMode::Plane, &level, START_M));
    check!(!exceeds(&mut loss, FlightMode::ToCopter, &level, 0.0));
    check!(!exceeds(&mut loss, FlightMode::Plane, &level, 0.0));

    // Again from 20 m higher: 12 m under it is past the limit, though 8 m over the first start.
    let high_m = START_M + 20.0;
    check!(!exceeds(&mut loss, FlightMode::Copter, &level, high_m));
    check!(exceeds(
        &mut loss,
        FlightMode::ToPlane,
        &level,
        high_m - 12.0
    ));
}
