use crate::{Vec2, Vec3};
use approx::assert_relative_eq;
use assert2::check;

use super::*;

/// Builds a `VehicleState` positioned at the given horizontal coordinates (meters).
fn state_at(x: f32, y: f32) -> VehicleState {
    VehicleState {
        position_m: Vec3::new(x, y, 0.0),
        ..Default::default()
    }
}

/// Builds a waypoint at the given horizontal position, with defaults elsewhere.
fn wp(x: f32, y: f32) -> WaypointCommand {
    WaypointCommand {
        position_m: Vec2::new(x, y),
        ..Default::default()
    }
}

/// Steps the follower once from position `(x, y)` and returns the resulting target's x.
fn target_x_after_step<W: AsRef<[WaypointCommand]>>(
    follower: &mut WaypointFollower<W>,
    x: f32,
    y: f32,
) -> f32 {
    let command = follower.next_command(0.1, &state_at(x, y));
    assert2::assert!(command.arm);
    assert2::assert!(let ControlInput::Waypoint(target) = command.input);
    target.position_m.x
}

#[test]
fn rejects_an_empty_waypoint_list() {
    let empty: [WaypointCommand; 0] = [];
    assert2::assert!(let Err(EmptyWaypoints) = WaypointFollower::new(empty));
    assert2::assert!(let Err(EmptyWaypoints) = WaypointFollower::new(Vec::new()));
}

#[test]
fn advances_through_waypoints_and_loops() {
    let mut follower =
        WaypointFollower::new([wp(0.0, 0.0), wp(10.0, 0.0), wp(20.0, 0.0)]).expect("non-empty");

    // (vehicle x, expected target x after the step)
    let steps = [
        (0.0, 10.0),  // at waypoint 0 -> advance to 1
        (10.0, 20.0), // at waypoint 1 -> advance to 2
        (20.0, 0.0),  // at waypoint 2 (last) -> wrap to 0
    ];
    for (x, expected) in steps {
        assert_relative_eq!(target_x_after_step(&mut follower, x, 0.0), expected);
    }
}

#[test]
fn holds_waypoint_until_within_acceptance_radius() {
    let mut follower = WaypointFollower::new([wp(0.0, 0.0), wp(50.0, 0.0)]).expect("non-empty");
    let radius = DEFAULT_ACCEPTANCE_RADIUS_M;

    // (vehicle x, expected target x after the step)
    let steps = [
        (100.0, 0.0),         // far away: hold waypoint 0
        (radius + 1.0, 0.0),  // just outside the radius: hold
        (radius - 1.0, 50.0), // inside the radius: advance to waypoint 1
    ];
    for (x, expected) in steps {
        assert_relative_eq!(target_x_after_step(&mut follower, x, 0.0), expected);
    }
}

#[test]
fn custom_acceptance_radius_changes_advance_threshold() {
    let mut follower = WaypointFollower::new([wp(0.0, 0.0), wp(50.0, 0.0)])
        .expect("non-empty")
        .with_acceptance_radius(10.0);

    // Outside the default radius but inside the custom 10 m one.
    let distance = DEFAULT_ACCEPTANCE_RADIUS_M + 5.0;
    assert!(distance < 10.0);
    assert_relative_eq!(target_x_after_step(&mut follower, distance, 0.0), 50.0);
}

#[test]
fn works_with_static_slices_and_vecs() {
    static PATH: [WaypointCommand; 2] = [
        WaypointCommand {
            position_m: Vec2::new(0.0, 0.0),
            velocity_mps: None,
            altitude_m: 5.0,
            cruise_speed_mps: 2.0,
            heading_rad: None,
            next_position_m: None,
        },
        WaypointCommand {
            position_m: Vec2::new(30.0, 0.0),
            velocity_mps: None,
            altitude_m: 5.0,
            cruise_speed_mps: 2.0,
            heading_rad: None,
            next_position_m: None,
        },
    ];

    // Within the altitude acceptance of the 5 m waypoints.
    let mut from_static = WaypointFollower::new(&PATH[..])
        .expect("non-empty")
        .with_altitude_acceptance(5.0);
    let mut from_vec = WaypointFollower::new(PATH.to_vec())
        .expect("non-empty")
        .with_altitude_acceptance(5.0);

    assert_relative_eq!(target_x_after_step(&mut from_static, 0.0, 0.0), 30.0);
    assert_relative_eq!(target_x_after_step(&mut from_vec, 0.0, 0.0), 30.0);
    check!(from_static.current_index() == 1);
    check!(from_vec.waypoints().len() == 2);
}

/// Steps the follower once from position `(x, y)` and returns the emitted waypoint.
fn step_at<W: AsRef<[WaypointCommand]>>(
    follower: &mut WaypointFollower<W>,
    x: f32,
    y: f32,
) -> WaypointCommand {
    let command = follower.next_command(0.1, &state_at(x, y));
    assert2::assert!(command.arm);
    assert2::assert!(let ControlInput::Waypoint(target) = command.input);
    target
}

/// A waypoint at `(x, y)` flown at `cruise_speed_mps`.
fn cruise(x: f32, y: f32, cruise_speed_mps: f32) -> WaypointCommand {
    WaypointCommand {
        cruise_speed_mps,
        ..wp(x, y)
    }
}

#[test]
fn hold_stops_on_the_last_waypoint_and_completes() {
    let mut follower = WaypointFollower::new([wp(0.0, 0.0), wp(10.0, 0.0), wp(20.0, 0.0)])
        .expect("non-empty")
        .with_route_end(RouteEnd::Hold);

    // (vehicle x, expected target x after the step, complete after the step)
    let steps = [
        (0.0, 10.0, false),
        (10.0, 20.0, false),
        (5.0, 20.0, false), // short of the last: keep flying to it
        (20.0, 20.0, true), // at the last: hold it, done
        (0.0, 20.0, true),  // pushed off: still hold it, still done
    ];
    for (x, expected, complete) in steps {
        assert_relative_eq!(step_at(&mut follower, x, 0.0).position_m.x, expected);
        check!(follower.is_complete() == complete, "at x {x}");
    }
}

/// Under `Land`, reaching the last waypoint switches to an armed land there, and touchdown
/// (a descent, then stopped past the detector's hold) disarms for good. Ticks are 0.1 s;
/// the 1.05 s hold stays clear of `f32` rounding at the 1 s threshold.
#[test]
fn land_descends_on_the_last_waypoint_and_disarms_on_touchdown() {
    // Waypoints at 5 m, flown at 5 m: altitude is never what holds an advance here.
    let at_5m = |x| WaypointCommand {
        altitude_m: 5.0,
        ..wp(x, 0.0)
    };
    let mut follower = WaypointFollower::new([at_5m(0.0), at_5m(10.0)])
        .expect("non-empty")
        .with_route_end(RouteEnd::Land);
    let at = |x: f32, vertical_speed_mps: f32| VehicleState {
        position_m: Vec3::new(x, 0.0, 5.0),
        velocity_mps: Vec3::new(0.0, 0.0, vertical_speed_mps),
        ..Default::default()
    };
    let waypoint = |x| ControlInput::Waypoint(at_5m(x));
    let land = ControlInput::Land(LandCommand {
        position_m: Vec2::new(10.0, 0.0),
    });
    // (name, dt, vehicle x, vertical speed, expected command, complete after the step)
    let steps = [
        (
            "leaving the first",
            0.1,
            0.0,
            0.0,
            Command::armed(waypoint(10.0)),
            false,
        ),
        (
            "short of the last",
            0.1,
            5.0,
            -1.0,
            Command::armed(waypoint(10.0)),
            false,
        ),
        (
            "at the last: land",
            0.1,
            10.0,
            0.0,
            Command::armed(land),
            false,
        ),
        (
            "hovering before the descent",
            2.0,
            10.0,
            0.0,
            Command::armed(land),
            false,
        ),
        (
            "pushed off: still lands there",
            0.1,
            0.0,
            0.0,
            Command::armed(land),
            false,
        ),
        ("descending", 0.1, 10.0, -0.7, Command::armed(land), false),
        (
            "stopped, short of the hold",
            0.95,
            10.0,
            0.0,
            Command::armed(land),
            false,
        ),
        (
            "stopped past the hold",
            0.1,
            10.0,
            0.0,
            Command::disarmed(land),
            true,
        ),
        (
            "stays disarmed",
            0.1,
            10.0,
            2.0,
            Command::disarmed(land),
            true,
        ),
    ];
    for (name, dt, x, vertical_speed_mps, expected, complete) in steps {
        let command = follower.next_command(dt, &at(x, vertical_speed_mps));
        check!(command == expected, "{name}");
        check!(follower.is_complete() == complete, "{name}");
    }
}

/// A configured 2 s touchdown hold reaches the land's detector: 1.5 s stopped after the
/// descent stays armed, 2.1 s disarms.
#[test]
fn land_disarms_after_the_configured_touchdown_hold() {
    // (seconds stopped after the descent, armed)
    for (stopped_s, armed) in [(1.5, true), (2.1, false)] {
        let mut follower = WaypointFollower::new([wp(0.0, 0.0)])
            .expect("non-empty")
            .with_route_end(RouteEnd::Land)
            .with_touchdown(TouchdownConfig {
                hold_s: 2.0,
                ..TouchdownConfig::default()
            })
            .expect("valid");
        let sinking = |vertical_speed_mps| VehicleState {
            velocity_mps: Vec3::new(0.0, 0.0, vertical_speed_mps),
            ..Default::default()
        };
        follower.next_command(0.1, &sinking(0.0));
        follower.next_command(0.1, &sinking(-0.7));
        let command = follower.next_command(stopped_s, &sinking(0.0));
        check!(command.arm == armed, "stopped {stopped_s} s");
    }
}

#[test]
fn with_touchdown_rejects_an_invalid_config() {
    let follower = WaypointFollower::new([wp(0.0, 0.0)])
        .expect("non-empty")
        .with_touchdown(TouchdownConfig {
            hold_s: 0.0,
            ..TouchdownConfig::default()
        });
    check!(follower.is_err());
}

#[test]
fn loop_never_completes() {
    let mut follower = WaypointFollower::new([wp(0.0, 0.0), wp(10.0, 0.0)]).expect("non-empty");
    for x in [0.0, 10.0, 0.0, 10.0] {
        step_at(&mut follower, x, 0.0);
        check!(!follower.is_complete());
    }
    check!(follower.current_index() == 0);
}

#[test]
fn single_waypoint_route_holds_or_loops_in_place() {
    for route_end in [RouteEnd::Loop, RouteEnd::Hold] {
        let mut follower = WaypointFollower::new([cruise(5.0, 5.0, 3.0)])
            .expect("non-empty")
            .with_route_end(route_end);
        for _ in 0..3 {
            let target = step_at(&mut follower, 5.0, 5.0);
            check!(target.position_m == Vec2::new(5.0, 5.0));
            check!(target.velocity_mps == None, "{route_end:?}");
        }
        check!(follower.is_complete() == (route_end == RouteEnd::Hold));
    }
}

/// Each waypoint after the first carries a velocity along its leg at its cruise speed,
/// except the one held at the end; a looping route's wrap leg gets one too.
#[test]
fn feeds_cruise_velocity_along_each_leg() {
    let route = [
        cruise(0.0, 0.0, 5.0),
        cruise(10.0, 0.0, 7.0),
        cruise(10.0, 10.0, 7.0),
    ];
    // (route end, vehicle position, expected (target, velocity))
    let hold = [
        (
            (0.0, 0.0),
            (Vec2::new(10.0, 0.0), Some(Vec2::new(7.0, 0.0))),
        ),
        ((10.0, 0.0), (Vec2::new(10.0, 10.0), None)), // the last: stop there
    ];
    let looping = [
        (
            (0.0, 0.0),
            (Vec2::new(10.0, 0.0), Some(Vec2::new(7.0, 0.0))),
        ),
        (
            (10.0, 0.0),
            (Vec2::new(10.0, 10.0), Some(Vec2::new(0.0, 7.0))),
        ),
        // The wrap leg back to the first, at its 5 m/s.
        (
            (10.0, 10.0),
            (
                Vec2::zeros(),
                Some(Vec2::new(-1.0, -1.0) * (5.0 / 2.0_f32.sqrt())),
            ),
        ),
    ];
    for (route_end, steps) in [(RouteEnd::Hold, &hold[..]), (RouteEnd::Loop, &looping[..])] {
        let mut follower = WaypointFollower::new(route)
            .expect("non-empty")
            .with_route_end(route_end);
        // The first waypoint, flown to from wherever the vehicle is: none.
        check!(step_at(&mut follower, 50.0, 50.0).velocity_mps == None);
        for &((x, y), (position, velocity)) in steps {
            let target = step_at(&mut follower, x, y);
            check!(target.position_m == position, "{route_end:?} at ({x}, {y})");
            match (target.velocity_mps, velocity) {
                (Some(got), Some(want)) => {
                    assert!((got - want).amax() < 1e-5, "{got:?} vs {want:?}")
                }
                (got, want) => {
                    check!(got == want, "{route_end:?} at ({x}, {y})");
                }
            }
        }
    }
}

/// A waypoint's own velocity wins; no positive cruise speed or a zero-length leg gives none.
#[test]
fn leg_velocity_defers_to_the_waypoint_and_needs_a_direction_and_speed() {
    let own = WaypointCommand {
        velocity_mps: Some(Vec2::new(1.0, 2.0)),
        ..cruise(10.0, 0.0, 7.0)
    };
    // (second waypoint, expected velocity after advancing to it)
    let cases = [
        (own, Some(Vec2::new(1.0, 2.0))),
        (cruise(10.0, 0.0, 0.0), None),
        (cruise(10.0, 0.0, -2.0), None),
        (cruise(10.0, 0.0, f32::NAN), None),
        (cruise(0.0, 0.0, 7.0), None), // same place as the first: no direction
    ];
    for (second, expected) in cases {
        let mut follower =
            WaypointFollower::new([wp(0.0, 0.0), second, wp(50.0, 50.0)]).expect("non-empty");
        let target = step_at(&mut follower, 0.0, 0.0);
        check!(follower.current_index() == 1);
        check!(target.velocity_mps == expected, "{second:?}");
    }
}

/// Each target goes out with the waypoint after it as its next target: the route's next,
/// wrapping under `Loop`, none for the last under `Hold` or `Land`; a waypoint's own is kept.
/// (case, route end, last waypoint, positions stepped from, expected next target)
#[test]
fn emits_the_waypoint_after_the_target_as_its_next() {
    let own = Vec2::new(-7.0, 3.0);
    let with_own = WaypointCommand {
        next_position_m: Some(own),
        ..wp(20.0, 20.0)
    };
    let (start, first_reached) = ([(5.0, 5.0)].as_slice(), [(0.0, 0.0)].as_slice());
    let last_reached = [(0.0, 0.0), (20.0, 0.0)].as_slice();
    let cases = [
        (
            "first",
            RouteEnd::Hold,
            wp(20.0, 20.0),
            start,
            Some(Vec2::new(20.0, 0.0)),
        ),
        (
            "middle",
            RouteEnd::Hold,
            wp(20.0, 20.0),
            first_reached,
            Some(Vec2::new(20.0, 20.0)),
        ),
        (
            "last, held",
            RouteEnd::Hold,
            wp(20.0, 20.0),
            last_reached,
            None,
        ),
        (
            "last, looped",
            RouteEnd::Loop,
            wp(20.0, 20.0),
            last_reached,
            Some(Vec2::zeros()),
        ),
        ("its own", RouteEnd::Hold, with_own, last_reached, Some(own)),
    ];
    for (case, route_end, last, steps, expected) in cases {
        let route = [wp(0.0, 0.0), wp(20.0, 0.0), last];
        let mut follower = WaypointFollower::new(route)
            .expect("non-empty")
            .with_route_end(route_end);
        let mut target = WaypointCommand::default();
        for &(x, y) in steps {
            target = step_at(&mut follower, x, y);
        }
        check!(target.next_position_m == expected, "{case}");
    }
}

/// A waypoint missed wide, or cut by a turn begun early, still counts once the vehicle is
/// past its corner's bisector; the first waypoint, with no leg, needs the radius.
#[test]
fn advances_past_a_waypoint_missed_wide() {
    let route = [wp(0.0, 0.0), wp(20.0, 0.0), wp(20.0, 20.0), wp(40.0, 20.0)];
    let mut follower = WaypointFollower::new(route).expect("non-empty");

    // (vehicle position, expected active index after the step)
    let steps = [
        ((10.0, 5.0), 0),     // first waypoint: no leg, outside the radius
        ((0.0, 0.0), 1),      // on it: leg +x toward (20, 0), then +y: bisector along (1, 1)
        ((19.0, -5.0), 1),    // 5 m wide outside the corner, short of it
        ((21.0, -5.0), 1),    // past along +x, but outside the corner: short of the bisector
        ((26.0, -5.0), 2),    // past the bisector: advance; leg +y toward (20, 20), then +x
        ((15.0, 19.0), 2),    // wide, short of the bisector
        ((19.0, 22.0), 3),    // turned early onto the next leg's side: past it
        ((0.0, f32::NAN), 3), // NaN position: neither reached nor passed
    ];
    for ((x, y), expected) in steps {
        step_at(&mut follower, x, y);
        check!(follower.current_index() == expected, "at ({x}, {y})");
    }
}

/// The bisector passes a waypoint only within the corner range: at range 0, a vehicle
/// turned early onto the next leg's side, short of the corner, hasn't passed it, and the
/// sharp corner's bisector doesn't pass one far short of it (#658).
#[test]
fn the_corner_range_bounds_the_bisector() {
    // A 90° corner at (20, 0), then a 165° corner at (20, 20), turning back toward
    // (20, 20) + 100 m · (−sin 15°, −cos 15°).
    let route = [
        wp(0.0, 0.0),
        wp(20.0, 0.0),
        wp(20.0, 20.0),
        wp(-5.88, -76.59),
    ];
    // (name, corner range, positions stepped from the start, expected active index)
    type Case<'a> = (&'a str, f32, &'a [(f32, f32)], usize);
    let cases: [Case; 4] = [
        (
            "90°, turned early, in range",
            10.0,
            &[(0.0, 0.0), (17.0, 4.0)],
            2,
        ),
        (
            "90°, turned early, range 0",
            0.0,
            &[(0.0, 0.0), (17.0, 4.0)],
            1,
        ),
        // Past the first corner, then 60 m short of the sharp one along its leg (+y), 10 m
        // toward the next leg's side, outside the acceptance radius.
        (
            "165°, far short, in range",
            90.0,
            &[(0.0, 0.0), (26.0, 0.0), (10.0, -40.0)],
            3,
        ),
        (
            "165°, far short, out of range",
            10.0,
            &[(0.0, 0.0), (26.0, 0.0), (10.0, -40.0)],
            2,
        ),
    ];
    for (name, range_m, positions, expected) in cases {
        let mut follower = WaypointFollower::new(route)
            .expect("non-empty")
            .with_corner_range(range_m);
        for &(x, y) in positions {
            step_at(&mut follower, x, y);
        }
        check!(follower.current_index() == expected, "{name}");
    }
}

/// Passing the held last waypoint completes the route, like reaching it.
#[test]
fn hold_completes_when_the_last_waypoint_is_passed() {
    let mut follower = WaypointFollower::new([wp(0.0, 0.0), wp(20.0, 0.0)])
        .expect("non-empty")
        .with_route_end(RouteEnd::Hold);
    step_at(&mut follower, 0.0, 0.0);
    check!(!follower.is_complete());
    let target = step_at(&mut follower, 22.0, 8.0);
    check!(follower.is_complete());
    check!(target.position_m == Vec2::new(20.0, 0.0));
}

/// A waypoint at `(x, y)` and `altitude_m`.
fn wp_at(x: f32, y: f32, altitude_m: f32) -> WaypointCommand {
    WaypointCommand {
        altitude_m,
        ..wp(x, y)
    }
}

/// A waypoint is reached only within the altitude acceptance as well as the radius (or past
/// it): one overhead isn't reached on the ground, and one passed high or low isn't passed.
#[test]
fn reaching_a_waypoint_needs_its_altitude() {
    let route = [wp_at(0.0, 0.0, 5.0), wp_at(20.0, 0.0, 5.0)];
    // (name, vehicle (x, y, z), expected active index after one step from the start)
    let cases = [
        ("overhead, on the ground", (0.0, 0.0, 0.0), 0),
        ("overhead, mid-climb", (0.0, 0.0, 4.1), 0),
        ("overhead, at the band's edge", (0.0, 0.0, 4.25), 1),
        ("overhead, above the band", (0.0, 0.0, 5.9), 0),
        ("within the radius, at altitude", (2.0, 1.0, 5.0), 1),
        ("NaN altitude", (0.0, 0.0, f32::NAN), 0),
    ];
    for (name, (x, y, z), expected) in cases {
        let mut follower = WaypointFollower::new(route).expect("non-empty");
        let state = VehicleState {
            position_m: Vec3::new(x, y, z),
            ..Default::default()
        };
        follower.next_command(0.1, &state);
        check!(follower.current_index() == expected, "{name}");
    }

    // Past the second waypoint along its leg (5 m wide), but 2 m low: not passed until at
    // altitude.
    let route = [
        wp_at(0.0, 0.0, 5.0),
        wp_at(20.0, 0.0, 5.0),
        wp_at(40.0, 0.0, 5.0),
    ];
    let mut follower = WaypointFollower::new(route).expect("non-empty");
    let at = |x: f32, y: f32, z: f32| VehicleState {
        position_m: Vec3::new(x, y, z),
        ..Default::default()
    };
    // (vehicle (x, y, z), expected active index after the step)
    let steps = [
        ((0.0, 0.0, 5.0), 1),  // on the first: leg +x toward (20, 0)
        ((22.0, 5.0, 3.0), 1), // passed, low
        ((22.0, 5.0, 5.0), 2), // passed, at altitude
    ];
    for ((x, y, z), expected) in steps {
        follower.next_command(0.1, &at(x, y, z));
        check!(follower.current_index() == expected, "at ({x}, {y}, {z})");
    }
}

/// With waiting on, a waypoint reached or passed off its altitude keeps the follower on it
/// without a velocity until within the altitude acceptance, wherever the vehicle has gone by
/// then (a loiter takes it back before the waypoint and out of the radius), then advances
/// with the next leg's velocity (#451). Off (the default), the leg velocity stays and only
/// the radius or a pass at altitude advances.
#[test]
fn waits_on_a_waypoint_for_its_altitude() {
    let route = [cruise_at_5m(0.0), cruise_at_5m(20.0), cruise_at_5m(40.0)];
    // (name, vehicle (x, y, z), (index, velocity emitted) waiting, the same not waiting)
    let steps = [
        ("on the first", (0.0, 0.0, 5.0), (1, true), (1, true)),
        ("mid-leg, low", (10.0, 0.0, 2.0), (1, true), (1, true)),
        ("passed, low", (22.0, 0.0, 2.0), (1, false), (1, true)),
        (
            "circled back before it, low",
            (15.0, 8.0, 2.0),
            (1, false),
            (1, true),
        ),
        (
            "circled back, at altitude",
            (15.0, 8.0, 5.0),
            (2, true),
            (1, true),
        ),
        (
            "passed, at altitude",
            (30.0, 0.0, 5.0),
            (2, true),
            (2, true),
        ),
    ];
    for wait in [true, false] {
        let mut follower = WaypointFollower::new(route)
            .expect("non-empty")
            .with_wait_for_altitude(wait);
        for (name, (x, y, z), waiting, not_waiting) in steps {
            let (index, has_velocity) = if wait { waiting } else { not_waiting };
            let state = VehicleState {
                position_m: Vec3::new(x, y, z),
                ..Default::default()
            };
            let command = follower.next_command(0.1, &state);
            assert2::assert!(let ControlInput::Waypoint(target) = command.input);
            check!(follower.current_index() == index, "{name}, wait {wait}");
            check!(
                target.velocity_mps.is_some() == has_velocity,
                "{name}, wait {wait}"
            );
        }
    }
}

/// Within the radius off altitude waits the same way; a NaN altitude waits and never
/// advances.
#[test]
fn waits_within_the_radius_and_on_a_nan_altitude() {
    let route = [cruise_at_5m(0.0), cruise_at_5m(20.0), cruise_at_5m(40.0)];
    // (name, altitude within the radius, expected active index)
    let cases = [
        ("low", 2.0, 1),
        ("NaN", f32::NAN, 1),
        ("at altitude", 5.0, 2),
    ];
    for (name, z, index) in cases {
        let mut follower = WaypointFollower::new(route)
            .expect("non-empty")
            .with_wait_for_altitude(true);
        follower.next_command(0.1, &at_xyz(0.0, 0.0, 5.0));
        let command = follower.next_command(0.1, &at_xyz(19.0, 1.0, z));
        assert2::assert!(let ControlInput::Waypoint(target) = command.input);
        check!(follower.current_index() == index, "{name}");
        check!(target.velocity_mps.is_some() == (index == 2), "{name}");
    }
}

/// A wait drops a waypoint's own velocity too, and turning waiting off ends the wait: the
/// velocity comes back.
#[test]
fn a_wait_drops_the_waypoints_own_velocity_until_turned_off() {
    let own_mps = Vec2::new(10.0, 0.0);
    let through = WaypointCommand {
        velocity_mps: Some(own_mps),
        ..cruise_at_5m(20.0)
    };
    let route = [cruise_at_5m(0.0), through, cruise_at_5m(40.0)];
    let mut follower = WaypointFollower::new(route)
        .expect("non-empty")
        .with_wait_for_altitude(true);
    follower.next_command(0.1, &at_xyz(0.0, 0.0, 5.0));
    let velocity_at = |follower: &mut WaypointFollower<_>, x: f32| {
        let command = follower.next_command(0.1, &at_xyz(x, 8.0, 2.0));
        let ControlInput::Waypoint(target) = command.input else {
            unreachable!("the follower emits waypoints until the route ends");
        };
        target.velocity_mps
    };
    check!(velocity_at(&mut follower, 22.0) == None, "passed, low");
    check!(
        velocity_at(&mut follower, 15.0) == None,
        "circled back, low"
    );
    follower.set_wait_for_altitude(false);
    check!(
        velocity_at(&mut follower, 15.0) == Some(own_mps),
        "waiting off"
    );
    check!(follower.current_index() == 1);
}

/// A vehicle state at `(x, y, z)`.
fn at_xyz(x: f32, y: f32, z: f32) -> VehicleState {
    VehicleState {
        position_m: Vec3::new(x, y, z),
        ..Default::default()
    }
}

/// A waypoint at `x` north at 5 m, flown at 10 m/s.
fn cruise_at_5m(x: f32) -> WaypointCommand {
    WaypointCommand {
        altitude_m: 5.0,
        ..cruise(x, 0.0, 10.0)
    }
}

/// The altitude acceptance is configurable: a looser band reaches the waypoint lower.
#[test]
fn altitude_acceptance_is_configurable() {
    let route = [wp_at(0.0, 0.0, 30.0), wp_at(100.0, 0.0, 30.0)];
    let mid_climb = VehicleState {
        position_m: Vec3::new(0.0, 0.0, 22.0),
        ..Default::default()
    };
    let mut tight = WaypointFollower::new(route).expect("non-empty");
    let mut loose = WaypointFollower::new(route)
        .expect("non-empty")
        .with_altitude_acceptance(10.0);
    tight.next_command(0.1, &mid_climb);
    loose.next_command(0.1, &mid_climb);
    check!(tight.current_index() == 0);
    check!(loose.current_index() == 1);
}

/// One waypoint over the start: `Hold` completes only once climbed to it, and `Land` flies
/// the waypoint (the climb) until then rather than landing on the ground (#359).
#[test]
fn route_end_over_the_start_waits_for_the_climb() {
    let hover = [wp_at(0.0, 0.0, 5.0)];
    let at = |z: f32| VehicleState {
        position_m: Vec3::new(0.0, 0.0, z),
        ..Default::default()
    };
    // (route end, altitude, expected input is a waypoint (not a land), complete)
    let cases = [
        (RouteEnd::Hold, 0.0, true, false),
        (RouteEnd::Hold, 4.5, true, true),
        (RouteEnd::Land, 0.0, true, false),
        (RouteEnd::Land, 4.5, false, false),
    ];
    for (route_end, z, flies_waypoint, complete) in cases {
        let mut follower = WaypointFollower::new(hover)
            .expect("non-empty")
            .with_route_end(route_end);
        let command = follower.next_command(0.1, &at(z));
        check!(command.arm, "{route_end:?} at {z} m");
        check!(
            matches!(command.input, ControlInput::Waypoint(_)) == flies_waypoint,
            "{route_end:?} at {z} m"
        );
        check!(follower.is_complete() == complete, "{route_end:?} at {z} m");
    }
}
