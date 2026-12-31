use approx::assert_relative_eq;
use assert2::check;
use lapwing::{Vec2, Vec3};
use std::f32::consts::{FRAC_PI_2, FRAC_PI_4};

use super::actions::RowActions;
use super::{Leg, ScriptCommander, ScriptError, parse_route};
use lapwing::commanders::maneuver::{Axis, DEFAULT_DOUBLET_HALF_S, Maneuver};
use lapwing::commanders::{RouteEnd, TouchdownConfig};
use lapwing::{
    Command, Commander, ControlInput, FlightRegime, LandCommand, VehicleState, WaypointCommand,
};

/// The waypoints of a parsed script, without their regimes.
fn parse_waypoints(path: &str, contents: &str) -> Result<Vec<WaypointCommand>, ScriptError> {
    Ok(parse_route(path, contents)?
        .into_iter()
        .map(|leg| leg.waypoint)
        .collect())
}

/// Builds a `VehicleState` positioned at the given horizontal coordinates (meters).
fn state_at(x: f32, y: f32) -> VehicleState {
    VehicleState {
        position_m: Vec3::new(x, y, 0.0),
        ..Default::default()
    }
}

/// Extracts the waypoint from an armed `Command`, failing the test otherwise.
fn waypoint(command: Command) -> WaypointCommand {
    assert2::assert!(command.arm);
    assert2::assert!(let ControlInput::Waypoint(wp) = command.input);
    wp
}

/// Builds a waypoint at the given horizontal position, with defaults elsewhere.
fn wp(x: f32, y: f32) -> WaypointCommand {
    WaypointCommand {
        position_m: Vec2::new(x, y),
        ..Default::default()
    }
}

/// Steps the commander once from position `(x, y)` and returns the resulting target's x.
fn target_x_after_step(commander: &mut ScriptCommander, x: f32, y: f32) -> f32 {
    waypoint(commander.next_command(0.1, &state_at(x, y)))
        .position_m
        .x
}

#[test]
fn parses_valid_waypoints() {
    let csv = "\
x,y,altitude,cruise_speed
30.0,0.0,27.5,7.0
0.0,15.0,40.0,7.0
-30.0,-15.0,15.0,7.0
";
    assert2::assert!(let Ok(waypoints) = parse_waypoints("test.csv", csv));
    check!(waypoints.len() == 3);

    // (x, y, altitude, cruise_speed) expected per row.
    let expected = [
        (30.0, 0.0, 27.5, 7.0),
        (0.0, 15.0, 40.0, 7.0),
        (-30.0, -15.0, 15.0, 7.0),
    ];
    for (wp, (x, y, alt, speed)) in waypoints.iter().zip(expected) {
        assert_relative_eq!(wp.position_m.x, x);
        assert_relative_eq!(wp.position_m.y, y);
        assert_relative_eq!(wp.altitude_m, alt);
        assert_relative_eq!(wp.cruise_speed_mps, speed);
        check!(wp.velocity_mps.is_none());
    }
}

#[test]
fn skips_header_blank_and_comment_lines() {
    let csv = "\
# a figure-eight path
x,y,altitude,cruise_speed

10.0,20.0,15.0,5.0

# trailing comment
11.0,21.0,16.0,5.0
";
    assert2::assert!(let Ok(waypoints) = parse_waypoints("test.csv", csv));
    check!(waypoints.len() == 2);
    assert_relative_eq!(waypoints[0].position_m.x, 10.0);
    assert_relative_eq!(waypoints[1].altitude_m, 16.0);
}

#[test]
fn parses_headerless_file() {
    let csv = "5.0,6.0,7.0,8.0\n";
    assert2::assert!(let Ok(waypoints) = parse_waypoints("test.csv", csv));
    check!(waypoints.len() == 1);
    assert_relative_eq!(waypoints[0].cruise_speed_mps, 8.0);
}

#[test]
fn empty_or_comment_only_file_has_no_waypoints() {
    assert2::assert!(let Ok(waypoints) = parse_waypoints("test.csv", "# just a comment\n\n"));
    check!(waypoints.is_empty());
    // The commander rejects an empty waypoint list.
    assert2::assert!(let Err(ScriptError::Empty) = ScriptCommander::from_waypoints(waypoints));
}

#[test]
fn wrong_field_count_is_a_parse_error() {
    let csv = "\
x,y,altitude,cruise_speed
1.0,2.0,3.0
";
    assert2::assert!(
        let Err(ScriptError::Parse {
            path,
            line,
            message
        }) = parse_waypoints("test.csv", csv)
    );
    check!(path == "test.csv");
    check!(line == 2);
    check!(message.contains("expected 4 to 8 fields"));
}

#[test]
fn non_numeric_field_is_a_parse_error() {
    let csv = "\
x,y,altitude,cruise_speed
1.0,2.0,3.0,7.0
1.0,two,3.0,7.0
";
    assert2::assert!(let Err(ScriptError::Parse { line, message, .. }) = parse_waypoints("test.csv", csv));
    check!(line == 3);
    check!(message.contains("invalid y"));
}

#[test]
fn non_finite_field_is_a_parse_error() {
    for bad in ["nan", "inf", "-inf"] {
        let csv = format!("x,y,altitude,cruise_speed\n1.0,{bad},3.0,7.0\n");
        assert2::assert!(
            let Err(ScriptError::Parse { line, message, .. }) = parse_waypoints("test.csv", &csv)
        );
        check!(line == 2);
        check!(message.contains("non-finite y"));
    }
}

#[test]
fn new_reports_io_error_for_missing_file() {
    assert2::assert!(let Err(ScriptError::Io { path, .. }) = ScriptCommander::new("does/not/exist.csv"));
    check!(path == "does/not/exist.csv");
}

#[test]
fn follows_loaded_waypoints_via_core_follower() {
    // Following semantics are tested in core (`lapwing::commanders::waypoint`); this
    // only checks that ScriptCommander delegates to it, radius override included.
    let waypoints = vec![wp(0.0, 0.0), wp(50.0, 0.0)];
    assert2::assert!(let Ok(commander) = ScriptCommander::from_waypoints(waypoints));
    let mut commander = commander.with_acceptance_radius(10.0);

    assert_relative_eq!(target_x_after_step(&mut commander, 8.0, 0.0), 50.0);
    check!(commander.follower().current_index() == 1);
    assert_relative_eq!(target_x_after_step(&mut commander, 49.0, 0.0), 0.0);
    check!(commander.follower().waypoints().len() == 2);
}

/// The optional fifth field is the leg's regime, any case; absent or empty is copter; anything
/// else, or an eighth field, is a parse error.
#[test]
fn fifth_field_is_the_regime() {
    let csv = "\
x,y,altitude,cruise_speed,regime
0,0,20,3
200,0,30,14,plane
200,100,30,14, Plane
0,0,20,3,copter
0,0,20,3,,90
";
    assert2::assert!(let Ok(route) = parse_route("test.csv", csv));
    let regimes: Vec<_> = route.iter().map(|leg| leg.regime).collect();
    check!(
        regimes
            == [
                FlightRegime::Copter,
                FlightRegime::Plane,
                FlightRegime::Plane,
                FlightRegime::Copter,
                FlightRegime::Copter,
            ]
    );

    for bad in ["0,0,20,3,boat", "0,0,20,3,plane,0,0,extra"] {
        assert2::assert!(let Err(ScriptError::Parse { line, .. }) = parse_route("test.csv", bad));
        check!(line == 1, "{bad}");
    }
}

/// The commander asks for the regime of the leg to the current waypoint, changing as legs
/// advance.
#[test]
fn commander_requests_each_legs_regime() {
    // Through both builders, which rebuild the commander: the regimes carry over.
    let mut commander = ScriptCommander::from_route(vec![
        (wp(0.0, 0.0), FlightRegime::Copter),
        (wp(100.0, 0.0), FlightRegime::Plane),
        (wp(100.0, 100.0), FlightRegime::Copter),
    ])
    .expect("non-empty")
    .with_acceptance_radius(1.0)
    .with_route_end(lapwing::commanders::RouteEnd::Hold);
    // At the first waypoint: advances to the plane leg.
    check!(commander.next_command(0.01, &state_at(0.0, 0.0)).regime == FlightRegime::Plane);
    check!(commander.next_command(0.01, &state_at(50.0, 0.0)).regime == FlightRegime::Plane);
    // At the second: the copter leg.
    check!(commander.next_command(0.01, &state_at(100.0, 0.0)).regime == FlightRegime::Copter);

    let all_copter = ScriptCommander::from_waypoints(vec![wp(0.0, 0.0), wp(10.0, 0.0)])
        .expect("non-empty")
        .next_command(0.01, &state_at(0.0, 0.0));
    check!(all_copter.regime == FlightRegime::Copter);
}

/// Each leg's waypoint is reached within its regime's altitude acceptance: a plane leg's
/// loose band takes it 5 m off, a copter leg's tight band doesn't, and either band can be
/// overridden. The plane leg is followed by another, so no back transition waives its band.
#[test]
fn altitude_acceptance_follows_each_legs_regime() {
    let at = |x: f32, altitude_m: f32| WaypointCommand {
        altitude_m,
        ..wp(x, 0.0)
    };
    let route = || {
        vec![
            (at(0.0, 30.0), FlightRegime::Copter),
            (at(100.0, 30.0), FlightRegime::Plane),
            (at(200.0, 30.0), FlightRegime::Plane),
        ]
    };
    let state = |x: f32, z: f32| VehicleState {
        position_m: Vec3::new(x, 0.0, z),
        ..Default::default()
    };
    // (name, overrides (copter, plane), vehicle (x, z) on each waypoint, expected index after)
    let cases = [
        ("copter leg, 5 m low", (None, None), &[(0.0, 25.0)][..], 0),
        ("copter leg, at altitude", (None, None), &[(0.0, 30.0)], 1),
        (
            "plane leg, 5 m low",
            (None, None),
            &[(0.0, 30.0), (100.0, 25.0)],
            2,
        ),
        ("copter band widened", (Some(6.0), None), &[(0.0, 25.0)], 1),
        (
            "plane band tightened",
            (None, Some(1.0)),
            &[(0.0, 30.0), (100.0, 25.0)],
            1,
        ),
    ];
    for (name, (copter, plane), steps, expected) in cases {
        let mut commander = ScriptCommander::from_route(route()).expect("non-empty");
        if let Some(band) = copter {
            commander = commander.with_altitude_acceptance(FlightRegime::Copter, band);
        }
        if let Some(band) = plane {
            commander = commander.with_altitude_acceptance(FlightRegime::Plane, band);
        }
        for &(x, z) in steps {
            commander.next_command(0.01, &state(x, z));
        }
        check!(commander.follower().current_index() == expected, "{name}");
    }
}

/// A plane leg ending in a back transition (into a copter leg, or the route's land) takes
/// its waypoint however far off altitude, and so does the wrap of a looping route into a
/// copter leg; a plane leg into another plane leg, or held at the route's end, keeps its
/// band (#451).
#[test]
fn back_transition_waypoint_takes_any_altitude() {
    let at = |x: f32| WaypointCommand {
        altitude_m: 300.0,
        ..wp(x, 0.0)
    };
    let state = |x: f32, z: f32| VehicleState {
        position_m: Vec3::new(x, 0.0, z),
        ..Default::default()
    };
    // (name, regime of the leg after the plane leg (None: the plane leg is the last), route
    // end, expected to move on from the plane leg's waypoint)
    let cases = [
        (
            "into a copter leg",
            Some(FlightRegime::Copter),
            RouteEnd::Hold,
            true,
        ),
        (
            "into a plane leg",
            Some(FlightRegime::Plane),
            RouteEnd::Hold,
            false,
        ),
        ("last, landing", None, RouteEnd::Land, true),
        ("last, held", None, RouteEnd::Hold, false),
        ("last, wrapping to a copter leg", None, RouteEnd::Loop, true),
    ];
    for (name, after, route_end, advances) in cases {
        let mut route = vec![
            (at(0.0), FlightRegime::Copter),
            (at(1000.0), FlightRegime::Plane),
        ];
        if let Some(regime) = after {
            route.push((at(2000.0), regime));
        }
        let mut commander = ScriptCommander::from_route(route)
            .expect("non-empty")
            .with_route_end(route_end);
        commander.next_command(0.01, &state(0.0, 300.0));
        check!(commander.follower().current_index() == 1, "{name}");
        // Passed the plane leg's waypoint 95 m low.
        let command = commander.next_command(0.01, &state(1010.0, 205.0));
        let lands = matches!(command.input, ControlInput::Land(_));
        let moved_on = commander.follower().current_index() != 1 || lands;
        check!(moved_on == advances, "{name}");
    }
}

/// A plane leg into another plane leg waits on a waypoint passed low (no velocity: plane
/// guidance loiters); a copter leg keeps flying through it with the leg velocity, since copter
/// guidance flies back to it (#451).
#[test]
fn plane_legs_wait_on_a_waypoint_passed_low() {
    let at = |x: f32| WaypointCommand {
        altitude_m: 300.0,
        cruise_speed_mps: 20.0,
        ..wp(x, 0.0)
    };
    let state = |x: f32, z: f32| VehicleState {
        position_m: Vec3::new(x, 0.0, z),
        ..Default::default()
    };
    // (leg regime, expected velocity emitted once passed 95 m low)
    let cases = [(FlightRegime::Plane, false), (FlightRegime::Copter, true)];
    for (regime, has_velocity) in cases {
        let mut commander = ScriptCommander::from_route(vec![
            (at(0.0), FlightRegime::Copter),
            (at(1000.0), regime),
            (at(2000.0), regime),
        ])
        .expect("non-empty")
        .with_route_end(RouteEnd::Hold);
        commander.next_command(0.01, &state(0.0, 300.0));
        let command = commander.next_command(0.01, &state(1010.0, 205.0));
        assert2::assert!(let ControlInput::Waypoint(target) = command.input);
        check!(commander.follower().current_index() == 1, "{regime:?}");
        check!(target.velocity_mps.is_some() == has_velocity, "{regime:?}");
    }
}

/// The optional sixth field is the heading in degrees and the seventh the hold in seconds;
/// absent or empty is no heading and no hold. A non-numeric or non-finite heading or hold, or
/// a negative hold, is a parse error.
#[test]
fn sixth_and_seventh_fields_are_heading_and_hold() {
    // (row, expected (heading, hold_s))
    let cases = [
        ("0,0,20,3", (None, 0.0)),
        ("0,0,20,3,,90", (Some(FRAC_PI_2), 0.0)),
        ("0,0,20,3,plane,-45,20", (Some(-FRAC_PI_4), 20.0)),
        ("0,0,20,3,,,5", (None, 5.0)),
        ("0,0,20,3,copter,,", (None, 0.0)),
    ];
    for (row, (heading_rad, hold_s)) in cases {
        assert2::assert!(let Ok(route) = parse_route("test.csv", row));
        let [leg] = route[..] else {
            panic!("{row}: expected one row, got {route:?}");
        };
        check!(leg.waypoint.heading_rad == heading_rad, "{row}");
        check!(leg.actions.hold_s == hold_s, "{row}");
    }

    // (row, expected message)
    let errors = [
        ("0,0,20,3,,east", "invalid heading"),
        ("0,0,20,3,,nan", "non-finite heading"),
        ("0,0,20,3,,0,soon", "invalid hold_s"),
        ("0,0,20,3,,0,inf", "non-finite hold_s"),
        ("0,0,20,3,,0,-1", "negative hold_s"),
    ];
    for (row, expected) in errors {
        assert2::assert!(let Err(ScriptError::Parse { message, .. }) = parse_route("test.csv", row));
        check!(message.contains(expected), "{row}: {message}");
    }
}

/// A route of waypoints along x, each with the given hold and heading, and a 5 m/s cruise.
fn holding_route(holds: &[(f32, f32)]) -> Vec<Leg> {
    holds
        .iter()
        .enumerate()
        .map(|(index, &(hold_s, heading_rad))| Leg {
            waypoint: WaypointCommand {
                cruise_speed_mps: 5.0,
                heading_rad: Some(heading_rad),
                ..wp(50.0 * index as f32, 0.0)
            },
            regime: FlightRegime::Copter,
            actions: RowActions {
                maneuver: None,
                hold_s,
            },
        })
        .collect()
}

/// A copter leg to a waypoint with a hold stops on it (zero fly-through velocity); reached,
/// the waypoint keeps being commanded for its hold while the follower waits on the next
/// waypoint; then the next leg, without a hold ahead, flies through at cruise speed. 0.35 s
/// of 0.1 s ticks: the reaching tick and three more.
#[test]
fn holds_a_reached_waypoint_for_its_hold() {
    let mut commander = ScriptCommander::from_legs(holding_route(&[
        (0.0, 0.0),
        (0.35, 1.0),
        (0.0, 2.0),
        (0.0, 3.0),
    ]))
    .expect("non-empty");
    // Reaches the first, then flies the leg to the second, stopping on it.
    commander.next_command(0.1, &state_at(0.0, 0.0));
    let on_leg = waypoint(commander.next_command(0.1, &state_at(25.0, 0.0)));
    check!(on_leg.velocity_mps == Some(Vec2::zeros()));

    let mut targets = Vec::new();
    for _ in 0..5 {
        let target = waypoint(commander.next_command(0.1, &state_at(50.0, 0.0)));
        targets.push((target.position_m.x, target.velocity_mps, target.heading_rad));
    }
    let held = (50.0, Some(Vec2::zeros()), Some(1.0));
    let next = (100.0, Some(Vec2::new(5.0, 0.0)), Some(2.0));
    check!(targets == [held, held, held, held, next]);
    check!(commander.follower().current_index() == 2);
}

/// A copter leg to a held waypoint stops on it; a plane leg keeps its track, a row with its own
/// velocity keeps it, and a waypoint without a hold is left to the follower's leg velocity.
#[test]
fn a_held_copter_waypoint_is_flown_to_a_stop() {
    let own = Some(Vec2::new(1.0, 2.0));
    // (regime, hold_s, row's velocity, expected flown velocity)
    let cases = [
        (FlightRegime::Copter, 5.0, None, Some(Vec2::zeros())),
        (FlightRegime::Copter, 0.0, None, None),
        (FlightRegime::Copter, 5.0, own, own),
        (FlightRegime::Plane, 5.0, None, None),
    ];
    for (regime, hold_s, velocity_mps, expected) in cases {
        let leg = Leg {
            waypoint: WaypointCommand {
                velocity_mps,
                ..wp(10.0, 0.0)
            },
            regime,
            actions: RowActions {
                maneuver: None,
                hold_s,
            },
        };
        check!(
            leg.flown_waypoint().velocity_mps == expected,
            "{regime:?} {hold_s}"
        );
        check!(leg.flown_waypoint().position_m == leg.waypoint.position_m);
    }
}

/// A hold on the last waypoint of a route that lands is flown before the land.
#[test]
fn holds_the_last_waypoint_before_the_land() {
    let mut commander = ScriptCommander::from_legs(holding_route(&[(0.35, 1.0)]))
        .expect("non-empty")
        .with_route_end(RouteEnd::Land);
    let inputs: Vec<_> = (0..5)
        .map(|_| commander.next_command(0.1, &state_at(0.0, 0.0)).input)
        .collect();
    let held = ControlInput::Waypoint(holding_route(&[(0.35, 1.0)])[0].flown_waypoint());
    check!(inputs[..4] == [held; 4]);
    assert2::assert!(let ControlInput::Land(_) = inputs[4]);
}

/// A configured 2 s touchdown hold reaches the script's land: 1.5 s stopped after the descent
/// stays armed, 2.1 s disarms; an invalid config is refused.
#[test]
fn the_land_disarms_after_the_configured_touchdown_hold() {
    let script = || {
        ScriptCommander::from_waypoints(vec![WaypointCommand::default()])
            .expect("non-empty")
            .with_route_end(RouteEnd::Land)
    };
    let sinking = |vertical_speed_mps| VehicleState {
        velocity_mps: Vec3::new(0.0, 0.0, vertical_speed_mps),
        ..Default::default()
    };
    // (seconds stopped after the descent, armed)
    for (stopped_s, armed) in [(1.5, true), (2.1, false)] {
        let mut commander = script()
            .with_touchdown(TouchdownConfig {
                hold_s: 2.0,
                ..TouchdownConfig::default()
            })
            .expect("valid");
        commander.next_command(0.1, &sinking(0.0));
        commander.next_command(0.1, &sinking(-0.7));
        let command = commander.next_command(stopped_s, &sinking(0.0));
        check!(command.arm == armed, "stopped {stopped_s} s");
    }
    let invalid = script().with_touchdown(TouchdownConfig {
        hold_s: 0.0,
        ..TouchdownConfig::default()
    });
    check!(invalid.is_err());
}

/// The optional eighth field is the maneuver, `name:argument[:argument]`, on plane rows only;
/// absent or empty is none. An unknown name, a wrong argument count, a malformed number, a
/// maneuver that can't be flown, or a maneuver on a copter row is a parse error.
#[test]
fn eighth_field_is_the_maneuver() {
    let deg = f32::to_radians;
    // (row, expected maneuver)
    let cases = [
        ("0,0,50,14,plane", None),
        ("0,0,50,14,plane,,,", None),
        ("0,0,50,14,plane,,,roll:90", Some(Maneuver::roll(deg(90.0)))),
        (
            "0,0,50,14,plane,,,Roll:-180",
            Some(Maneuver::roll(deg(-180.0))),
        ),
        ("0,0,50,14,plane,,,loop:25", Some(Maneuver::loop_(25.0))),
        ("0,0,50,14,plane,,,loop:-25", Some(Maneuver::loop_(-25.0))),
        (
            "0,0,50,14,plane,,,doublet_roll:60",
            Some(Maneuver::doublet(
                Axis::Roll,
                deg(60.0),
                DEFAULT_DOUBLET_HALF_S,
            )),
        ),
        (
            "0,0,50,14,plane,,,doublet_pitch:60:0.4",
            Some(Maneuver::doublet(Axis::Pitch, deg(60.0), 0.4)),
        ),
        ("0,0,50,14,plane,,,pause:10", Some(Maneuver::pause(10.0))),
        (
            "0,0,50,14,plane,,2,doublet_yaw: 30",
            Some(Maneuver::doublet(
                Axis::Yaw,
                deg(30.0),
                DEFAULT_DOUBLET_HALF_S,
            )),
        ),
    ];
    for (row, expected) in cases {
        assert2::assert!(let Ok(route) = parse_route("test.csv", row));
        let expected = expected.map(|maneuver| maneuver.expect("a valid maneuver"));
        check!(route[0].actions.maneuver == expected, "{row}");
    }

    // (row, expected message)
    let errors = [
        ("0,0,50,14,plane,,,spin:90", "unknown maneuver \"spin\""),
        ("0,0,50,14,plane,,,roll", "maneuver roll takes a rate"),
        (
            "0,0,50,14,plane,,,loop:25:2",
            "maneuver loop takes a radius",
        ),
        (
            "0,0,50,14,plane,,,doublet_yaw:30:0.5:1",
            "maneuver doublet_yaw takes",
        ),
        ("0,0,50,14,plane,,,roll:fast", "invalid roll rate"),
        ("0,0,50,14,plane,,,loop:inf", "non-finite loop radius"),
        ("0,0,50,14,plane,,,roll:0", "rate not finite and nonzero"),
        ("0,0,50,14,plane,,,loop:0", "radius not finite and nonzero"),
        (
            "0,0,50,14,plane,,,doublet_spin:30",
            "unknown maneuver \"doublet_spin\"",
        ),
        (
            "0,0,50,14,plane,,,doublet_roll:0",
            "rate not finite and nonzero",
        ),
        (
            "0,0,50,14,plane,,,doublet_roll:60:0",
            "duration not positive",
        ),
        (
            "0,0,50,14,plane,,,doublet_pitch:60:x",
            "invalid doublet half width",
        ),
        ("0,0,50,14,plane,,,pause", "maneuver pause takes a time"),
        ("0,0,50,14,plane,,,pause:-1", "duration not positive"),
        ("0,0,50,14,,,,roll:90", "a maneuver needs a plane row"),
        ("0,0,50,14,copter,,,loop:25", "a maneuver needs a plane row"),
        ("0,0,50,14,plane,,,roll:90,extra", "expected 4 to 8 fields"),
    ];
    for (row, expected) in errors {
        assert2::assert!(let Err(ScriptError::Parse { message, line, .. }) = parse_route("test.csv", row));
        check!(message.contains(expected), "{row}: {message}");
        check!(line == 1, "{row}");
    }
}

/// On reaching a waypoint with a maneuver, the script flies it in the row's regime, recovers,
/// holds the waypoint for its hold, then flies on to the next, the follower paused meanwhile.
/// Quarter-second ticks: a doublet of 0.5 s halves is 2 + 2 ticks of rate and 4 of pause, a
/// still, level vehicle recovers in one, and a 0.5 s hold is the starting tick and one more.
#[test]
fn flies_a_rows_maneuver_then_its_hold_then_the_next_leg() {
    let doublet = Maneuver::doublet(Axis::Roll, 1.0, 0.5).expect("valid");
    let leg = |north: f32, maneuver, hold_s| Leg {
        waypoint: WaypointCommand {
            cruise_speed_mps: 14.0,
            ..wp(north, 0.0)
        },
        regime: FlightRegime::Plane,
        actions: RowActions { maneuver, hold_s },
    };
    let mut commander = ScriptCommander::from_legs(vec![
        leg(0.0, None, 0.0),
        leg(100.0, Some(doublet), 0.5),
        leg(200.0, None, 0.0),
    ])
    .expect("non-empty");
    commander.next_command(0.25, &state_at(0.0, 0.0));
    let commands: Vec<Command> = (0..12)
        .map(|_| commander.next_command(0.25, &state_at(100.0, 0.0)))
        .collect();
    let roll_rate = |command: &Command| match command.input {
        ControlInput::AbsoluteRate(rates) => Some(rates.roll_radps),
        _ => None,
    };
    let rates: Vec<_> = commands[..8].iter().map(roll_rate).collect();
    check!(
        rates
            == [
                Some(1.0),
                Some(1.0),
                Some(-1.0),
                Some(-1.0),
                Some(0.0),
                Some(0.0),
                Some(0.0),
                Some(0.0)
            ]
    );
    check!(
        commands[..9]
            .iter()
            .all(|c| c.arm && c.regime == FlightRegime::Plane)
    );
    assert2::assert!(let ControlInput::AbsoluteAttitude(_) = commands[8].input);
    let targets: Vec<_> = commands[9..]
        .iter()
        .map(|c| waypoint(*c).position_m.x)
        .collect();
    check!(targets == [100.0, 100.0, 200.0]);
    check!(commander.follower().current_index() == 2);
}

/// Builds a waypoint at the given position and altitude, with defaults elsewhere.
fn wp_at(x: f32, y: f32, altitude_m: f32) -> WaypointCommand {
    WaypointCommand {
        altitude_m,
        ..wp(x, y)
    }
}

/// A leg's waypoint carries the next one as its next target, except where the plane leg ends
/// in a back transition: the plane then flies level to the waypoint the transition starts at
/// instead of turning early toward a target it reaches rotor-borne (#658).
#[test]
fn next_target_stops_at_a_back_transition() {
    use FlightRegime::{Copter, Plane};
    // (name, regimes of the legs to waypoints 0, 1, 2, route end, expected next target of
    // the leg to waypoint 1)
    let cases = [
        (
            "plane into plane",
            [Copter, Plane, Plane],
            RouteEnd::Hold,
            Some(2000.0),
        ),
        (
            "plane into copter",
            [Copter, Plane, Copter],
            RouteEnd::Hold,
            None,
        ),
        (
            "copter into plane",
            [Copter, Copter, Plane],
            RouteEnd::Hold,
            Some(2000.0),
        ),
        (
            "copter into copter",
            [Copter, Copter, Copter],
            RouteEnd::Hold,
            Some(2000.0),
        ),
    ];
    for (name, regimes, route_end, expected) in cases {
        let route = (0..3)
            .map(|i| (wp(1000.0 * i as f32, 0.0), regimes[i]))
            .collect();
        let mut commander = ScriptCommander::from_route(route)
            .expect("non-empty")
            .with_route_end(route_end);
        commander.next_command(0.01, &state_at(0.0, 0.0));
        let leg = waypoint(commander.next_command(0.01, &state_at(10.0, 0.0)));
        check!(commander.follower().current_index() == 1, "{name}");
        check!(
            leg.next_position_m == expected.map(|x| Vec2::new(x, 0.0)),
            "{name}"
        );
    }
    // A looping route's wrap: the leg to the last waypoint's next is the first waypoint.
    // (name, regimes of the legs to waypoints 0, 1, expected next target of the leg to 1)
    let wraps = [
        ("wrap into a plane leg", [Plane, Plane], Some(0.0)),
        ("wrap into a copter leg", [Copter, Plane], None),
    ];
    for (name, regimes, expected) in wraps {
        let route = (0..2)
            .map(|i| (wp(1000.0 * i as f32, 0.0), regimes[i]))
            .collect();
        let mut commander = ScriptCommander::from_route(route)
            .expect("non-empty")
            .with_route_end(RouteEnd::Loop);
        commander.next_command(0.01, &state_at(0.0, 0.0));
        let leg = waypoint(commander.next_command(0.01, &state_at(10.0, 0.0)));
        check!(commander.follower().current_index() == 1, "{name}");
        check!(
            leg.next_position_m == expected.map(|x| Vec2::new(x, 0.0)),
            "{name}"
        );
    }
}

/// A plane leg passes its corner on the bisector, within the corner range, as its turn starts
/// early; a copter leg, or a plane leg ending in a back transition, flies to its waypoint, so
/// only the line square to its leg passes it.
#[test]
fn only_plane_legs_turning_early_pass_a_corner_on_its_bisector() {
    use FlightRegime::{Copter, Plane};
    // (name, regimes of the legs into and out of the corner at (1000, 0), expected active
    // index once turned early onto the next leg's side)
    let cases = [
        ("plane into plane", [Plane, Plane], 2),
        ("plane into copter: a back transition", [Plane, Copter], 1),
        ("copter into copter", [Copter, Copter], 1),
    ];
    for (name, [into, out], expected) in cases {
        let route = vec![
            (wp(0.0, 0.0), Copter),
            (wp(1000.0, 0.0), into),
            (wp(1000.0, 1000.0), out),
        ];
        let mut commander = ScriptCommander::from_route(route)
            .expect("non-empty")
            .with_route_end(RouteEnd::Hold);
        commander.next_command(0.01, &state_at(0.0, 0.0));
        commander.next_command(0.01, &state_at(980.0, 30.0));
        check!(commander.follower().current_index() == expected, "{name}");
    }
}

/// A plane leg ending in a maneuver flies straight to its waypoint, as one ending in a back
/// transition does: it carries no next target, and being off to the next leg's side short of the
/// corner doesn't pass it. A leg without a maneuver, the one before or after it, turns early.
#[test]
fn a_leg_ending_in_a_maneuver_flies_straight_in() {
    use FlightRegime::{Copter, Plane};
    let pause = Maneuver::pause(0.1).expect("valid");
    // A staircase of 90° corners: north to (1000, 0), east to (1000, 1000), north again.
    let corners = [
        (0.0, 0.0),
        (1000.0, 0.0),
        (1000.0, 1000.0),
        (2000.0, 1000.0),
    ];
    // (name, the row with the maneuver, regime of the last leg, whether the legs to waypoints
    // 1 and 2 turn early)
    let cases = [
        ("no maneuver", None, Plane, [true, true]),
        (
            "a maneuver, then a plain leg",
            Some(1),
            Plane,
            [false, true],
        ),
        (
            "a plain leg, then a maneuver",
            Some(2),
            Plane,
            [true, false],
        ),
        ("a back transition", None, Copter, [true, false]),
        (
            "a maneuver into a back transition",
            Some(2),
            Copter,
            [true, false],
        ),
    ];
    for (name, maneuver_row, last_regime, turns_early) in cases {
        let legs = corners
            .iter()
            .enumerate()
            .map(|(i, &(north, east))| Leg {
                waypoint: wp(north, east),
                regime: if i == 3 { last_regime } else { Plane },
                actions: RowActions {
                    maneuver: (maneuver_row == Some(i)).then_some(pause),
                    hold_s: 0.0,
                },
            })
            .collect();
        let mut commander = ScriptCommander::from_legs(legs)
            .expect("non-empty")
            .with_route_end(RouteEnd::Hold);
        commander.next_command(0.25, &state_at(0.0, 0.0));
        // Short of each corner: on the leg into it, then off to the next leg's side.
        let approaches = [
            (1, state_at(900.0, 0.0), state_at(980.0, 30.0)),
            (2, state_at(1000.0, 900.0), state_at(1030.0, 980.0)),
        ];
        for (index, on_leg, inside_corner) in approaches {
            let case = format!("{name}, leg to {index}");
            let early = turns_early[index - 1];
            let leg = waypoint(commander.next_command(0.25, &on_leg));
            check!(commander.follower().current_index() == index, "{case}");
            let (north, east) = corners[index + 1];
            let next = early.then_some(Vec2::new(north, east));
            check!(leg.next_position_m == next, "{case}");

            commander.next_command(0.25, &inside_corner);
            let passed = commander.follower().current_index() == index + 1;
            check!(passed == early, "{case}");

            // On the waypoint every leg passes it; then the pause and its recovery, if any, end.
            let (north, east) = corners[index];
            for _ in 0..4 {
                commander.next_command(0.25, &state_at(north, east));
            }
            check!(commander.follower().current_index() == index + 1, "{case}");
        }
    }
}

/// An anchored script flies relative to the first position it sees: waypoints and the land
/// move by it, and a waypoint is reached on the state seen from it.
#[test]
fn anchored_script_flies_relative_to_the_first_position() {
    let spawn = Vec3::new(100.0, 200.0, 1186.0);
    let at = |x: f32, y: f32, z: f32| VehicleState {
        position_m: spawn + Vec3::new(x, y, z),
        ..Default::default()
    };
    let mut commander =
        ScriptCommander::from_waypoints(vec![wp_at(0.0, 0.0, 5.0), wp_at(20.0, 0.0, 5.0)])
            .expect("non-empty")
            .with_route_end(RouteEnd::Land)
            .anchored();

    let climb = waypoint(commander.next_command(0.1, &at(0.0, 0.0, 0.0)));
    check!(commander.origin_m() == spawn);
    check!(climb.position_m == Vec2::new(100.0, 200.0));
    check!(climb.altitude_m == 1191.0);
    check!(climb.next_position_m == Some(Vec2::new(120.0, 200.0)));

    let leg = waypoint(commander.next_command(0.1, &at(0.0, 0.0, 5.0)));
    check!(leg.position_m == Vec2::new(120.0, 200.0));
    check!(leg.altitude_m == 1191.0);
    check!(leg.next_position_m == None);

    let land = commander.next_command(0.1, &at(20.0, 0.0, 5.0)).input;
    check!(
        land == ControlInput::Land(LandCommand {
            position_m: Vec2::new(120.0, 200.0)
        })
    );
}

/// An anchored script holds the motors off until a finite position anchors it; an unanchored
/// one flies the vehicle's frame, its origin zero.
#[test]
fn anchored_script_waits_for_a_finite_position() {
    let route = || vec![wp_at(10.0, 0.0, 5.0)];
    let mut anchored = ScriptCommander::from_waypoints(route())
        .expect("non-empty")
        .anchored();
    for unknown_m in [Vec3::new(f32::NAN, 0.0, 0.0), Vec3::new(0.0, 0.0, f32::NAN)] {
        let unknown = VehicleState {
            position_m: unknown_m,
            ..Default::default()
        };
        check!(!anchored.next_command(0.1, &unknown).arm, "{unknown_m:?}");
        check!(anchored.origin_m() == Vec3::zeros(), "{unknown_m:?}");
    }

    let target = waypoint(anchored.next_command(0.1, &state_at(50.0, 0.0)));
    check!(anchored.origin_m() == Vec3::new(50.0, 0.0, 0.0));
    check!(target.position_m == Vec2::new(60.0, 0.0));

    let mut absolute = ScriptCommander::from_waypoints(route()).expect("non-empty");
    let target = waypoint(absolute.next_command(0.1, &state_at(50.0, 0.0)));
    check!(absolute.origin_m() == Vec3::zeros());
    check!(target.position_m == Vec2::new(10.0, 0.0));
}

/// An anchored script's hold keeps commanding the reached waypoint moved by the start.
#[test]
fn anchored_script_holds_the_moved_waypoint() {
    let start = Vec3::new(-800.0, 1400.0, 1186.0);
    let mut commander = ScriptCommander::from_legs(holding_route(&[(0.35, 1.0), (0.0, 0.0)]))
        .expect("non-empty")
        .anchored();
    let on_start = VehicleState {
        position_m: start,
        ..Default::default()
    };
    let held = WaypointCommand {
        position_m: start.xy(),
        altitude_m: start.z,
        ..holding_route(&[(0.35, 1.0)])[0].flown_waypoint()
    };
    let inputs: Vec<_> = (0..3)
        .map(|_| commander.next_command(0.1, &on_start).input)
        .collect();
    check!(inputs == [ControlInput::Waypoint(held); 3]);
}
