use assert2::{assert, check};

use super::*;
use crate::Vec3;

const DT: f32 = 0.5;
/// The sim Alia's position loop gain: with 5 m/s, a land further than 25 m off returns.
const POSITION_P: f32 = 0.2;
const HEIGHT_M: f32 = 40.0;
/// Clear of [`DESCENDING_MPS`].
const SINKING_MPS: f32 = -0.7;

/// At `north_m`, `height_m` up, level.
fn at(north_m: f32, height_m: f32) -> VehicleState {
    VehicleState {
        position_m: Vec3::new(north_m, 0.0, height_m),
        ..Default::default()
    }
}

fn climbing(state: VehicleState, climb_mps: f32) -> VehicleState {
    VehicleState {
        velocity_mps: Vec3::new(0.0, 0.0, climb_mps),
        ..state
    }
}

fn origin() -> LandCommand {
    LandCommand {
        position_m: Vec2::zeros(),
    }
}

/// One tick of a land at `point`, in the air by the ground reading.
fn tick(land_return: &mut LandReturn, point: &LandCommand, state: &VehicleState) -> ControlInput {
    land_return.input(DT, point, Some(false), POSITION_P, state)
}

/// Returning from 100 m off at [`HEIGHT_M`]: 70 s allowed (30 s and twice 20 s).
fn returning() -> LandReturn {
    let mut land_return = LandReturn::new(LandReturnConfig::default());
    let flown = tick(&mut land_return, &origin(), &at(100.0, HEIGHT_M));
    check!(waypoint(flown).altitude_m == HEIGHT_M);
    land_return
}

fn waypoint(input: ControlInput) -> WaypointCommand {
    let ControlInput::Waypoint(waypoint) = input else {
        panic!("not returning: {input:?}")
    };
    waypoint
}

fn land_point_m(input: ControlInput) -> Vec2 {
    let ControlInput::Land(land) = input else {
        panic!("not landing: {input:?}")
    };
    land.position_m
}

/// A land returns when the position loop would ask for more than the return's speed; one on its
/// point, near it, or an unknown way off lands as commanded.
#[test]
fn a_land_far_from_its_point_returns_first() {
    // (how far off, m; the return's speed, m/s; whether it returns)
    let rows = [
        (0.0, 5.0, false),
        (24.0, 5.0, false),
        (26.0, 5.0, true),
        (-24.0, 5.0, false),
        (-26.0, 5.0, true),
        (49.0, 10.0, false),
        (51.0, 10.0, true),
        (1e6, 5.0, true),
        (f32::MAX, 5.0, false), // its square overflows: an unknown distance
        (f32::NAN, 5.0, false),
        (f32::INFINITY, 5.0, false),
        (f32::NEG_INFINITY, 5.0, false),
    ];
    for (north_m, speed_mps, returns) in rows {
        let config = LandReturnConfig {
            speed_mps,
            ..Default::default()
        };
        let mut land_return = LandReturn::new(config);
        let flown = tick(&mut land_return, &origin(), &at(north_m, HEIGHT_M));
        if returns {
            let expected = WaypointCommand {
                position_m: Vec2::zeros(),
                altitude_m: HEIGHT_M,
                cruise_speed_mps: speed_mps,
                ..Default::default()
            };
            check!(flown == ControlInput::Waypoint(expected), "{north_m} m");
        } else {
            check!(flown == ControlInput::Land(origin()), "{north_m} m");
        }
        check!(land_return.holds_level() == returns, "{north_m} m");
    }
}

/// A point that isn't finite is landed at as commanded: level, as any land without a position.
#[test]
fn a_land_at_no_position_does_not_return() {
    for north_m in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        let point = LandCommand {
            position_m: Vec2::new(north_m, 0.0),
        };
        let mut land_return = LandReturn::new(LandReturnConfig::default());
        let flown = tick(&mut land_return, &point, &at(100.0, HEIGHT_M));
        check!(matches!(flown, ControlInput::Land(_)), "{north_m}");
        check!(!land_return.holds_level(), "{north_m}");
    }
}

/// Once near the point it lands there, though a wind carries it off again: a descent begun goes
/// on.
#[test]
fn a_return_lands_at_the_point_once_near_it() {
    let mut land_return = returning();
    check!(waypoint(tick(&mut land_return, &origin(), &at(26.0, 39.0))).altitude_m == HEIGHT_M);
    for north_m in [24.0, 26.0, 60.0] {
        let flown = tick(&mut land_return, &origin(), &at(north_m, HEIGHT_M));
        check!(flown == ControlInput::Land(origin()), "{north_m} m");
    }
}

/// Out of time, 30 s and twice the way at the return's speed, it lands where it is, and stays
/// with that as it drifts.
#[test]
fn a_return_out_of_time_lands_where_it_is() {
    for (margin_s, last_s) in [(30.0, 70.0), (0.0, 40.0)] {
        let mut land_return = LandReturn::new(LandReturnConfig {
            margin_s,
            ..Default::default()
        });
        tick(&mut land_return, &origin(), &at(100.0, HEIGHT_M));
        let mut elapsed_s = 0.0;
        while land_return.returning() {
            elapsed_s += DT;
            tick(
                &mut land_return,
                &origin(),
                &at(100.0 + elapsed_s, HEIGHT_M),
            );
            assert!(elapsed_s < 100.0, "never gives up");
        }
        check!(elapsed_s == last_s);
        for north_m in [80.0, 300.0, 10.0] {
            let flown = tick(&mut land_return, &origin(), &at(north_m, HEIGHT_M));
            check!(land_point_m(flown) == Vec2::new(100.0 + last_s, 0.0));
        }
    }
}

/// Met by the ground on the way, or on it from the start, it lands there.
#[test]
fn a_return_that_meets_the_ground_lands_there() {
    let mut on_the_way = returning();
    let mut from_the_start = LandReturn::new(LandReturnConfig::default());
    for land_return in [&mut on_the_way, &mut from_the_start] {
        let here = at(90.0, HEIGHT_M);
        let flown = land_return.input(DT, &origin(), Some(true), POSITION_P, &here);
        check!(land_point_m(flown) == Vec2::new(90.0, 0.0));
        check!(!land_return.holds_level());
        // A reading that was wrong (#1067) doesn't send it on, uncut, to a point still far.
        let flown = tick(land_return, &origin(), &at(95.0, HEIGHT_M));
        check!(land_point_m(flown) == Vec2::new(90.0, 0.0));
    }
    // No reading, as in flight on the wing, isn't the ground.
    let mut land_return = returning();
    let flown = land_return.input(DT, &origin(), None, POSITION_P, &at(90.0, HEIGHT_M));
    waypoint(flown);
}

/// Over its point but still fast, as told in a forward transition, a land slows down and comes back
/// before it descends. An unknown speed counts as slow.
#[test]
fn a_fast_land_over_its_point_returns_until_it_is_slow() {
    // (speed over the ground, m/s; whether it returns)
    let rows = [
        (0.0, false),
        (4.9, false),
        (5.1, true),
        (42.0, true),
        (f32::NAN, false),
        (f32::INFINITY, false),
    ];
    let moving = |north_m, north_mps| VehicleState {
        velocity_mps: Vec3::new(north_mps, 0.0, 0.0),
        ..at(north_m, HEIGHT_M)
    };
    for (north_mps, returns) in rows {
        let mut land_return = LandReturn::new(LandReturnConfig::default());
        tick(&mut land_return, &origin(), &moving(0.0, north_mps));
        check!(land_return.returning() == returns, "{north_mps} m/s");
    }
    let mut land_return = LandReturn::new(LandReturnConfig::default());
    tick(&mut land_return, &origin(), &moving(0.0, 42.0));
    check!(land_return.returning());
    tick(&mut land_return, &origin(), &moving(10.0, 4.0));
    check!(!land_return.returning(), "slow, and near");
}

/// The time allowed covers how far the vehicle coasts on at the speed it starts with: 10 s of it.
#[test]
fn a_return_begun_fast_has_time_for_what_it_coasts() {
    let mut land_return = LandReturn::new(LandReturnConfig::default());
    let fast = VehicleState {
        velocity_mps: Vec3::new(30.0, 40.0, 0.0),
        ..at(0.0, HEIGHT_M)
    };
    tick(&mut land_return, &origin(), &fast);
    // 30 s, and twice 500 m at 5 m/s.
    let mut flown_s = 0.0;
    while land_return.returning() && flown_s < 300.0 {
        flown_s += DT;
        tick(&mut land_return, &origin(), &at(300.0, HEIGHT_M));
    }
    check!(flown_s == 230.0);
}

/// Near its point, a land that starts on the ground is the land commanded.
#[test]
fn a_land_on_the_ground_near_its_point_is_flown_as_commanded() {
    let mut land_return = LandReturn::new(LandReturnConfig::default());
    let flown = land_return.input(DT, &origin(), Some(true), POSITION_P, &at(10.0, 0.0));
    check!(flown == ControlInput::Land(origin()));
}

/// While the position is unknown it lands as commanded, level. Once it is back, a land still far
/// from its point returns from the height it is at then, in what is left of its time.
#[test]
fn a_return_goes_on_once_the_position_is_back() {
    for lost_m in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        let mut land_return = returning();
        for _ in 0..20 {
            let flown = tick(&mut land_return, &origin(), &at(lost_m, 35.0));
            check!(flown == ControlInput::Land(origin()), "{lost_m}");
        }
        let mut left_s = 70.0 - 21.0 * DT;
        let flown = tick(&mut land_return, &origin(), &at(100.0, 30.0));
        check!(waypoint(flown).altitude_m == 30.0, "{lost_m}");
        while land_return.returning() {
            left_s -= DT;
            tick(&mut land_return, &origin(), &at(100.0, 30.0));
            assert!(left_s > -10.0, "never gives up");
        }
        check!(left_s == 0.0, "{lost_m}");
    }
}

/// A land that starts without a position returns once it has one.
#[test]
fn a_land_started_without_a_position_returns_once_it_has_one() {
    let mut land_return = LandReturn::new(LandReturnConfig::default());
    for _ in 0..200 {
        let flown = tick(&mut land_return, &origin(), &at(f32::NAN, HEIGHT_M));
        check!(flown == ControlInput::Land(origin()));
    }
    // The time runs from here.
    let flown = tick(&mut land_return, &origin(), &at(100.0, 12.0));
    check!(waypoint(flown).altitude_m == 12.0);
    tick(&mut land_return, &origin(), &at(100.0, 12.0));
    check!(land_return.returning());
}

/// A position back only after the time is up lands where it is.
#[test]
fn a_position_back_too_late_lands_where_it_is() {
    let mut land_return = returning();
    for _ in 0..150 {
        tick(&mut land_return, &origin(), &at(f32::NAN, 35.0));
    }
    let flown = tick(&mut land_return, &origin(), &at(100.0, 10.0));
    check!(land_point_m(flown) == Vec2::new(100.0, 0.0));
}

/// Without a height it holds none, and takes the first it reads.
#[test]
fn a_return_holds_the_first_height_it_reads() {
    let mut land_return = LandReturn::new(LandReturnConfig::default());
    for unknown_m in [f32::NAN, f32::INFINITY] {
        let flown = tick(&mut land_return, &origin(), &at(100.0, unknown_m));
        check!(!waypoint(flown).altitude_m.is_finite());
    }
    for height_m in [33.0, 31.0, f32::NAN] {
        let flown = tick(&mut land_return, &origin(), &at(100.0, height_m));
        check!(waypoint(flown).altitude_m == 33.0);
    }
}

/// A point moved on the way is flown to at the same height, in the same time.
#[test]
fn a_point_moved_on_the_way_adds_no_time() {
    let mut land_return = returning();
    let moved = LandCommand {
        position_m: Vec2::new(-400.0, 0.0),
    };
    let mut elapsed_s = 0.0;
    while land_return.returning() {
        elapsed_s += DT;
        if let ControlInput::Waypoint(flown) =
            tick(&mut land_return, &moved, &at(100.0, HEIGHT_M - 1.0))
        {
            check!(flown.position_m == moved.position_m);
            check!(flown.altitude_m == HEIGHT_M);
        }
        assert!(elapsed_s < 100.0, "never gives up");
    }
    check!(elapsed_s == 70.0);
}

/// A point moved far off once landing is a new way back, with its own time; one a land gave up on
/// stays given up.
#[test]
fn a_point_moved_far_off_while_landing_returns_again() {
    let moved = LandCommand {
        position_m: Vec2::new(200.0, 0.0),
    };
    let mut land_return = returning();
    for _ in 0..100 {
        tick(&mut land_return, &origin(), &at(26.0, HEIGHT_M));
    }
    tick(&mut land_return, &origin(), &at(0.0, HEIGHT_M));
    let flown = tick(&mut land_return, &moved, &at(0.0, 20.0));
    check!(waypoint(flown).altitude_m == 20.0);
    // 110 s allowed: more than the 20 s left of the first.
    for _ in 0..100 {
        tick(&mut land_return, &moved, &at(0.0, 20.0));
    }
    check!(land_return.returning());

    let mut gave_up = returning();
    gave_up.input(100.0, &origin(), Some(false), POSITION_P, &at(90.0, 20.0));
    let flown = tick(&mut gave_up, &moved, &at(0.0, 20.0));
    check!(land_point_m(flown) == Vec2::new(90.0, 0.0));
}

/// After a reset nothing of the last land is left: not its time, its height, or its hold.
#[test]
fn a_reset_forgets_the_land() {
    let mut land_return = returning();
    tick(&mut land_return, &origin(), &at(0.0, HEIGHT_M));
    check!(land_return.holds_level());
    land_return.reset();
    check!(land_return == LandReturn::new(LandReturnConfig::default()));

    let config = LandReturnConfig {
        speed_mps: 7.0,
        margin_s: 3.0,
    };
    let mut configured = LandReturn::new(config);
    configured.reset();
    check!(*configured.config() == config);
}

/// It holds level on the way back and after, until the vehicle sinks as a land does or is on the
/// ground: a failsafe that saw it sink before the return would read the stop as down.
#[test]
fn holds_level_until_the_land_sinks() {
    type End = fn(&mut LandReturn);
    let ends: [(&str, End); 3] = [
        ("near the point", |land_return| {
            tick(land_return, &origin(), &at(0.0, HEIGHT_M));
        }),
        ("out of time", |land_return| {
            land_return.input(
                100.0,
                &origin(),
                Some(false),
                POSITION_P,
                &at(90.0, HEIGHT_M),
            );
        }),
        ("position lost", |land_return| {
            tick(land_return, &origin(), &at(f32::NAN, HEIGHT_M));
        }),
    ];
    for (end, ends_the_return) in ends {
        let mut land_return = returning();
        check!(land_return.holds_level(), "{end}");
        ends_the_return(&mut land_return);
        check!(!land_return.returning(), "{end}");
        for climb_mps in [0.0, -0.1, -DESCENDING_MPS, 0.7, f32::NAN, f32::INFINITY] {
            let state = climbing(at(0.0, HEIGHT_M), climb_mps);
            tick(&mut land_return, &origin(), &state);
            check!(land_return.holds_level(), "{end}: {climb_mps} m/s");
        }
        let mut on_the_ground = land_return;
        on_the_ground.input(DT, &origin(), Some(true), POSITION_P, &at(0.0, 0.0));
        check!(!on_the_ground.holds_level(), "{end}");

        let sinking = climbing(at(0.0, HEIGHT_M), SINKING_MPS);
        tick(&mut land_return, &origin(), &sinking);
        check!(!land_return.holds_level(), "{end}");
        tick(&mut land_return, &origin(), &at(0.0, 0.0));
        check!(!land_return.holds_level(), "{end}: stays ended");
    }
}

/// A sink on the way back (a gust) doesn't end the hold.
#[test]
fn a_sink_on_the_way_back_holds_level() {
    let mut land_return = returning();
    let sinking = climbing(at(100.0, HEIGHT_M), SINKING_MPS);
    tick(&mut land_return, &origin(), &sinking);
    check!(land_return.holds_level());
}

/// A new speed is flown from the next tick; an invalid config changes nothing.
#[test]
fn takes_a_valid_config_on_the_way() {
    let mut land_return = returning();
    let faster = LandReturnConfig {
        speed_mps: 8.0,
        ..Default::default()
    };
    check!(land_return.set_config(faster).is_ok());
    let flown = tick(&mut land_return, &origin(), &at(100.0, HEIGHT_M));
    check!(waypoint(flown).cruise_speed_mps == 8.0);

    let rows = [
        ("speed_mps", 0.0, 30.0),
        ("speed_mps", 0.9, 30.0),
        ("speed_mps", -1.0, 30.0),
        ("speed_mps", f32::NAN, 30.0),
        ("speed_mps", f32::INFINITY, 30.0),
        ("margin_s", 5.0, -1.0),
        ("margin_s", 5.0, f32::NAN),
        ("margin_s", 5.0, f32::INFINITY),
    ];
    for (field, speed_mps, margin_s) in rows {
        let config = LandReturnConfig {
            speed_mps,
            margin_s,
        };
        let error = land_return.set_config(config).expect_err("invalid");
        check!(error.to_string().starts_with(field), "{config:?}: {error}");
        check!(*land_return.config() == faster);
    }
    let least = LandReturnConfig {
        speed_mps: 1.0,
        margin_s: 0.0,
    };
    check!(least.validate().is_ok());
}
