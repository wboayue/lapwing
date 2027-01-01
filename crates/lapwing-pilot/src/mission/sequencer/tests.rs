use assert2::{assert, check};
use lapwing_mavlink::mission::GlobalPoint;
use lapwing_mavlink::{DEFAULT_ORIGIN, GeodeticOrigin};

use super::*;

mod plane_flight;
mod raised_hover;
mod vegas_circuit;

const SETTINGS: Settings = Settings {
    cruise_speed_mps: 5.0,
    return_altitude_m: 15.0,
};

fn earth() -> FlatEarth {
    FlatEarth::new(GeodeticOrigin {
        altitude_m: 100.0,
        ..DEFAULT_ORIGIN
    })
    .expect("valid origin")
}

/// The point `north_m`, `east_m` from the origin, found through the projection's own scale.
fn point(north_m: f32, east_m: f32) -> GlobalPoint {
    let earth = earth();
    let origin = GlobalPoint {
        latitude_deg: DEFAULT_ORIGIN.latitude_deg,
        longitude_deg: DEFAULT_ORIGIN.longitude_deg,
    };
    let step_deg = 1e-4;
    let north_m_per_deg = earth
        .local_m(GlobalPoint {
            latitude_deg: origin.latitude_deg + step_deg,
            ..origin
        })
        .x
        / step_deg as f32;
    let east_m_per_deg = earth
        .local_m(GlobalPoint {
            longitude_deg: origin.longitude_deg + step_deg,
            ..origin
        })
        .y
        / step_deg as f32;
    GlobalPoint {
        latitude_deg: origin.latitude_deg + f64::from(north_m / north_m_per_deg),
        longitude_deg: origin.longitude_deg + f64::from(east_m / east_m_per_deg),
    }
}

fn above_home(up_m: f32) -> Altitude {
    Altitude {
        up_m,
        frame: AltitudeFrame::AboveHome,
    }
}

fn vehicle(position_m: [f32; 3]) -> Vehicle {
    Vehicle {
        armed: true,
        position_m: Vec3::from(position_m),
        climb_mps: 0.0,
        flight_mode: FlightMode::Copter,
    }
}

fn waypoint(north_m: f32, east_m: f32, up_m: f32) -> Placed {
    Placed::Waypoint {
        at: Vec2::new(north_m, east_m),
        up_m,
        hold_s: 0.0,
        acceptance_radius_m: DEFAULT_ACCEPTANCE_RADIUS_M,
        heading_rad: None,
    }
}

/// A mission flying `items` from the first, home at the origin, the vehicle at `at`.
fn sequencer(items: Vec<Placed>, at: [f32; 3]) -> Sequencer {
    Sequencer::new(items, 0, SETTINGS, Vec3::zeros(), Vec3::from(at))
}

/// The waypoint `order` flies.
fn target(order: Option<Order>) -> WaypointCommand {
    match order.map(|o| o.input) {
        Some(ControlInput::Waypoint(target)) => target,
        other => panic!("not a waypoint: {other:?}"),
    }
}

/// Where `order` lands.
fn landing_at(order: Option<Order>) -> Vec2 {
    match order.map(|o| o.input) {
        Some(ControlInput::Land(land)) => land.position_m,
        other => panic!("not a land: {other:?}"),
    }
}

#[test]
fn places_items_in_the_local_frame() {
    let earth = earth();
    let home_m = Vec3::new(1.0, 2.0, 3.0);
    let items = [
        MissionItem::Takeoff {
            at: None,
            altitude: above_home(10.0),
            heading_deg: None,
        },
        MissionItem::Waypoint {
            at: point(100.0, -50.0),
            altitude: Altitude {
                up_m: 130.0,
                frame: AltitudeFrame::AboveMeanSeaLevel,
            },
            hold_s: 2.0,
            acceptance_radius_m: None,
            heading_deg: Some(90.0),
        },
        MissionItem::Waypoint {
            at: point(0.0, 0.0),
            altitude: above_home(5.0),
            hold_s: 0.0,
            acceptance_radius_m: Some(7.0),
            heading_deg: None,
        },
        MissionItem::Land {
            at: Some(point(10.0, 0.0)),
            altitude: above_home(0.0),
            heading_deg: None,
        },
        MissionItem::VtolLand {
            at: None,
            altitude: above_home(0.0),
            heading_deg: None,
        },
        MissionItem::VtolTakeoff {
            at: Some(point(0.0, 20.0)),
            altitude: above_home(1.0),
            heading_deg: None,
        },
        MissionItem::ReturnToLaunch,
        MissionItem::Transition(FlightRegime::Plane),
        MissionItem::LandStart,
    ];

    let placed = place(&items, &earth, home_m).expect("placeable");

    assert!(let Placed::Takeoff { at: None, up_m, vtol: false } = placed[0]);
    check!(up_m == 13.0, "above home");
    assert!(let Placed::Waypoint { at, up_m, hold_s, acceptance_radius_m, heading_rad } = placed[1]);
    check!((at - Vec2::new(100.0, -50.0)).norm() < 0.01);
    check!(
        (up_m - 30.0).abs() < 1e-3,
        "above sea level, less the origin's 100 m"
    );
    check!(hold_s == 2.0);
    check!(
        acceptance_radius_m == DEFAULT_ACCEPTANCE_RADIUS_M,
        "the default"
    );
    check!(heading_rad == Some(90.0_f32.to_radians()));
    assert!(let Placed::Waypoint { acceptance_radius_m: 7.0, heading_rad: None, .. } = placed[2]);
    assert!(let Placed::Land { at: Some(at), vtol: false } = placed[3]);
    check!((at - Vec2::new(10.0, 0.0)).norm() < 0.01);
    check!(
        placed[4]
            == Placed::Land {
                at: None,
                vtol: true
            }
    );
    assert!(let Placed::Takeoff { at: Some(_), vtol: true, .. } = placed[5]);
    check!(
        placed[6..]
            == [
                Placed::Return,
                Placed::Transition(FlightRegime::Plane),
                Placed::Skip
            ]
    );
}

#[test]
fn places_only_the_speeds_it_flies() {
    // (kind, speed, placed)
    let cases = [
        (SpeedKind::Ground, Some(8.0), Placed::Speed(8.0)),
        (SpeedKind::Air, Some(15.0), Placed::Speed(15.0)),
        (SpeedKind::Ground, None, Placed::Skip),
        (SpeedKind::Climb, Some(2.0), Placed::Skip),
        (SpeedKind::Descent, Some(1.0), Placed::Skip),
    ];
    for (kind, speed_mps, expected) in cases {
        let item = MissionItem::ChangeSpeed { kind, speed_mps };
        let placed = place(&[item], &earth(), Vec3::zeros()).expect("placeable");
        check!(placed == [expected], "{kind:?} {speed_mps:?}");
    }
}

#[test]
fn refuses_a_takeoff_that_does_not_climb() {
    // (altitude, placeable); the origin is 100 m above sea level, home at the origin.
    let cases = [
        (above_home(0.5), true),
        (above_home(0.0), false),
        (above_home(-3.0), false),
        (above_home(f32::NAN), false),
        (
            Altitude {
                up_m: 99.0,
                frame: AltitudeFrame::AboveMeanSeaLevel,
            },
            false,
        ),
    ];
    for (altitude, placeable) in cases {
        for item in [
            MissionItem::Takeoff {
                at: None,
                altitude,
                heading_deg: None,
            },
            MissionItem::VtolTakeoff {
                at: None,
                altitude,
                heading_deg: None,
            },
        ] {
            let placed = place(&[MissionItem::LandStart, item], &earth(), Vec3::zeros());
            let expected = if placeable {
                Ok(())
            } else {
                Err("item 1: takeoff at or below home".to_owned())
            };
            check!(placed.map(|_| ()) == expected, "{altitude:?}");
        }
    }
}

/// A copter waypoint at the ground's height would hover there and never land, so it is refused;
/// one over the clearance or down in a valley, and any in plane flight, is flown (#1104).
#[test]
fn refuses_a_copter_waypoint_at_the_ground() {
    let sea_level = |up_m| Altitude {
        up_m,
        frame: AltitudeFrame::AboveMeanSeaLevel,
    };
    let vtol_takeoff = MissionItem::VtolTakeoff {
        at: None,
        altitude: above_home(20.0),
        heading_deg: None,
    };
    let vtol_land = MissionItem::VtolLand {
        at: None,
        altitude: above_home(0.0),
        heading_deg: None,
    };
    let to_plane = MissionItem::Transition(FlightRegime::Plane);
    let to_copter = MissionItem::Transition(FlightRegime::Copter);
    // (case, items before the waypoint, its altitude, the height refused); home is 3.3 m above the
    // origin, which is 100 m above sea level.
    let cases: [(&str, Vec<MissionItem>, Altitude, Option<&str>); 14] = [
        ("at home", vec![], above_home(0.0), Some("0.0")),
        ("under the clearance", vec![], above_home(0.4), Some("0.4")),
        ("at the clearance", vec![], above_home(0.5), None),
        ("under home", vec![], above_home(-0.6), Some("-0.6")),
        ("the leash under", vec![], above_home(-1.0), Some("-1.0")),
        ("in a valley", vec![], above_home(-1.1), None),
        ("by sea level", vec![], sea_level(103.5), Some("0.2")),
        ("high by sea level", vec![], sea_level(104.0), None),
        ("NaN", vec![], above_home(f32::NAN), None),
        ("plane", vec![to_plane], above_home(0.0), None),
        (
            "back",
            vec![to_plane, to_copter],
            above_home(0.0),
            Some("0.0"),
        ),
        (
            "VTOL takeoff",
            vec![to_plane, vtol_takeoff],
            above_home(0.0),
            Some("0.0"),
        ),
        (
            "VTOL land",
            vec![to_plane, vtol_land],
            above_home(0.0),
            Some("0.0"),
        ),
        (
            "plane after",
            vec![vtol_takeoff, to_plane],
            above_home(0.0),
            None,
        ),
    ];
    for (case, mut items, altitude, refused_m) in cases {
        let seq = items.len();
        items.push(MissionItem::Waypoint {
            at: point(10.0, 0.0),
            altitude,
            hold_s: 0.0,
            acceptance_radius_m: None,
            heading_deg: None,
        });
        let placed = place(&items, &earth(), Vec3::new(0.0, 0.0, 3.3)).map(|_| ());
        let expected = refused_m.map_or(Ok(()), |m| {
            Err(format!(
                "item {seq}: waypoint {m} m above home, at the ground: end with a land"
            ))
        });
        check!(placed == expected, "{case}");
    }
}

#[test]
fn takes_off_over_where_it_starts_then_moves_on() {
    let takeoff = Placed::Takeoff {
        at: None,
        up_m: 10.0,
        vtol: false,
    };
    let mut run = sequencer(vec![takeoff, waypoint(50.0, 0.0, 10.0)], [3.0, 4.0, 0.0]);
    let now = Instant::now();

    let climb = target(run.step(&vehicle([3.2, 4.1, 0.0]), now));
    check!(climb.position_m == Vec2::new(3.0, 4.0), "over the start");
    check!(climb.altitude_m == 10.0);
    check!(climb.cruise_speed_mps == 5.0);
    check!(climb.velocity_mps.is_none(), "stops on it");
    check!(run.progress().current == 0);

    // Within 0.8 m of the altitude: on to the waypoint, in the same step.
    let next = target(run.step(&vehicle([3.0, 4.0, 9.3]), now));
    check!(next.position_m == Vec2::new(50.0, 0.0));
    check!(run.progress().current == 1);
    check!(run.progress().state == MissionState::Active);
}

#[test]
fn a_vtol_takes_off_in_copter_flight() {
    let takeoff = Placed::Takeoff {
        at: Some(Vec2::new(1.0, 1.0)),
        up_m: 10.0,
        vtol: true,
    };
    let mut run = sequencer(vec![takeoff], [0.0; 3]);
    let order = run.step(&vehicle([0.0; 3]), Instant::now());
    check!(order.and_then(|o| o.regime) == Some(FlightRegime::Copter));
    check!(
        target(order).position_m == Vec2::new(1.0, 1.0),
        "over its point"
    );
}

#[test]
fn reaches_a_waypoint_within_its_cylinder_or_past_it() {
    let wp = waypoint(100.0, 0.0, 10.0);
    // (position, flight mode, reached); the leg runs north from 100 m south of the origin.
    let cases = [
        ([50.0, 0.0, 10.0], FlightMode::Copter, false),
        ([97.5, 0.0, 10.0], FlightMode::Copter, true),
        ([97.5, 0.0, 11.0], FlightMode::Copter, false),
        ([97.5, 0.0, 11.0], FlightMode::Plane, true),
        ([97.5, 0.0, 25.0], FlightMode::Plane, false),
        ([105.0, 20.0, 10.0], FlightMode::Copter, true),
        ([95.0, 20.0, 10.0], FlightMode::Copter, false),
        ([f32::NAN, 0.0, 10.0], FlightMode::Copter, false),
    ];
    for (position, flight_mode, reached) in cases {
        let mut run = sequencer(vec![wp, waypoint(0.0, 0.0, 10.0)], [-100.0, 0.0, 10.0]);
        let at = Vehicle {
            flight_mode,
            ..vehicle(position)
        };
        run.step(&at, Instant::now());
        check!(
            (run.progress().current == 1) == reached,
            "{position:?} {flight_mode:?}"
        );
    }
}

/// The highest raised hover is what core's default guidance raises one to.
#[test]
fn the_highest_raised_hover_mirrors_guidances_defaults() {
    use lapwing_link::lapwing::guidance::copter::CopterGuidanceConfig;
    let ground = CopterGuidanceConfig::default().ground;
    check!(MAX_RAISED_HOVER_M == ground.waypoint_clearance_m + ground.max_ground_raise_m);
}

/// A copter hovering still over a low waypoint, too high to reach it, reaches it after
/// [`RAISED_HOVER_FOR`], noted once. Not short of that, off to the side, under it, on the way down,
/// over a waypoint under home, higher than guidance raises a hover, or with anything unknown.
#[test]
fn a_raised_hover_reaches_a_low_waypoint_in_time() {
    const HOME_UP_M: f32 = 40.0;
    // (case, waypoint over home m, vehicle north m, over home m, climb m/s, reached high)
    let cases = [
        ("raised", 0.5, 0.0, 1.4, 0.0, true),
        ("wandering up", 0.5, 0.0, 1.4, 0.29, true),
        ("wandering down", 0.5, 0.0, 1.4, -0.29, true),
        ("the highest hover", 2.4, 0.0, 3.25, 0.0, true),
        ("a hover over that", 2.4, 0.0, 3.35, 0.0, false),
        ("a waypoint over that", 2.6, 0.0, 3.41, 0.0, false),
        ("under home", -0.1, 0.0, 1.4, 0.0, false),
        ("under it", 2.0, 0.0, 1.1, 0.0, false),
        ("off to the side", 0.5, -3.1, 1.4, 0.0, false),
        ("coming down", 0.5, 0.0, 1.4, -0.31, false),
        ("climbing", 0.5, 0.0, 1.4, 0.31, false),
        ("climbing at the limit", 0.5, 0.0, 1.4, 0.3, false),
        ("NaN height", 0.5, 0.0, f32::NAN, 0.0, false),
        ("NaN position", 0.5, f32::NAN, 1.4, 0.0, false),
        ("NaN speed", 0.5, 0.0, 1.4, f32::NAN, false),
        ("infinite speed", 0.5, 0.0, 1.4, f32::INFINITY, false),
        ("infinite height", 0.5, 0.0, f32::INFINITY, 0.0, false),
    ];
    for (case, waypoint_m, north_m, over_home_m, climb_mps, expected) in cases {
        let items = vec![
            waypoint(0.0, 0.0, HOME_UP_M + waypoint_m),
            waypoint(50.0, 0.0, HOME_UP_M + 10.0),
        ];
        let home_m = Vec3::new(0.0, 0.0, HOME_UP_M);
        let mut run = Sequencer::new(items, 0, SETTINGS, home_m, Vec3::new(-20.0, 0.0, HOME_UP_M));
        let at = Vehicle {
            climb_mps,
            ..vehicle([north_m, 0.0, HOME_UP_M + over_home_m])
        };
        let t0 = Instant::now();
        run.step(&at, t0);
        run.step(&at, t0 + RAISED_HOVER_FOR - Duration::from_millis(100));
        check!(run.progress().current == 0, "{case}: early");
        check!(run.take_reached_high() == None, "{case}: early");
        run.step(&at, t0 + RAISED_HOVER_FOR);
        check!((run.progress().current == 1) == expected, "{case}");
        let high = run.take_reached_high();
        check!(high.is_some() == expected, "{case}: {high:?}");
        check!(high.is_none_or(|high| high.item == 0), "{case}");
        check!(
            high.is_none_or(|high| (high.over_m - (over_home_m - waypoint_m)).abs() < 1e-3),
            "{case}: {high:?}"
        );
        check!(run.take_reached_high() == None, "{case}: once");
    }
}

/// The time hovered over a low waypoint starts over with anything that ends the hover, a pause, and
/// the next item, and the waypoint's own hold time runs after it.
#[test]
fn a_raised_hover_has_to_last_and_then_holds_its_time() {
    let low = held(0.0, 0.0, 0.5, 2.0);
    let raised = vehicle([0.0, 0.0, 1.5]);
    let almost = RAISED_HOVER_FOR - Duration::from_millis(100);
    let t0 = Instant::now();
    type Breaks = fn(&mut Sequencer, Instant);
    let breaks: [(&str, Breaks); 2] = [
        ("moved", |run, now| {
            let sinking = Vehicle {
                climb_mps: -1.0,
                ..vehicle([0.0, 0.0, 1.5])
            };
            run.step(&sinking, now);
        }),
        ("paused", |run, now| {
            let at = vehicle([0.0, 0.0, 1.5]);
            run.pause(true, at.position_m);
            run.step(&at, now);
            run.pause(false, at.position_m);
        }),
    ];
    for (case, broken) in breaks {
        let mut run = sequencer(vec![low, waypoint(50.0, 0.0, 10.0)], [0.0, 0.0, 3.0]);
        run.step(&raised, t0);
        broken(&mut run, t0 + almost);
        let again = t0 + almost + Duration::from_millis(50);
        run.step(&raised, again);
        run.step(&raised, again + almost);
        check!(run.take_reached_high() == None, "{case}: started over");
        run.step(&raised, again + RAISED_HOVER_FOR);
        check!(run.take_reached_high().is_some(), "{case}");
        // Then its 2 s hold.
        run.step(
            &raised,
            again + RAISED_HOVER_FOR + Duration::from_millis(1900),
        );
        check!(run.progress().current == 0, "{case}: holds");
        run.step(&raised, again + RAISED_HOVER_FOR + Duration::from_secs(2));
        check!(run.progress().current == 1, "{case}: moves on");
    }

    // Two low waypoints in the same place each wait their own time.
    let twice = vec![waypoint(0.0, 0.0, 0.5), waypoint(0.0, 0.0, 0.6), low];
    let mut run = sequencer(twice, [0.0, 0.0, 3.0]);
    run.step(&raised, t0);
    run.step(&raised, t0 + RAISED_HOVER_FOR);
    check!(run.progress().current == 1);
    run.step(&raised, t0 + RAISED_HOVER_FOR + almost);
    check!(run.progress().current == 1, "the next waits its own time");
}

/// A plane vehicle at `position_m`.
fn plane(position_m: [f32; 3]) -> Vehicle {
    Vehicle {
        flight_mode: FlightMode::Plane,
        ..vehicle(position_m)
    }
}

/// `waypoint` held `hold_s` seconds.
fn held(north_m: f32, east_m: f32, up_m: f32, hold_s: f32) -> Placed {
    match waypoint(north_m, east_m, up_m) {
        Placed::Waypoint {
            at,
            up_m,
            acceptance_radius_m,
            heading_rad,
            ..
        } => Placed::Waypoint {
            at,
            up_m,
            hold_s,
            acceptance_radius_m,
            heading_rad,
        },
        other => other,
    }
}

/// What a waypoint's order carries besides the waypoint.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Carries {
    Neither,
    Leg,
    LegAndNext,
}
use Carries::{Leg, LegAndNext, Neither};

#[test]
fn streams_the_leg_to_a_plane_and_the_next_waypoint_when_one_follows() {
    struct Row {
        name: &'static str,
        first: Placed,
        then: Vec<Placed>,
        flight_mode: FlightMode,
        cruise_speed_mps: f32,
        start_m: [f32; 3],
        carries: Carries,
    }
    let corner = waypoint(100.0, 0.0, 30.0);
    let next = waypoint(100.0, 100.0, 30.0);
    let row = |name, then: Vec<Placed>, carries| Row {
        name,
        first: corner,
        then,
        flight_mode: FlightMode::Plane,
        cruise_speed_mps: SETTINGS.cruise_speed_mps,
        start_m: [-100.0, 0.0, 30.0],
        carries,
    };
    let land = Placed::Land {
        at: Some(Vec2::new(100.0, 100.0)),
        vtol: false,
    };
    let takeoff = Placed::Takeoff {
        at: None,
        up_m: 50.0,
        vtol: false,
    };
    let rows = [
        row("a waypoint next", vec![next], LegAndNext),
        row(
            "a waypoint past a speed and a marker",
            vec![Placed::Speed(9.0), Placed::Skip, next],
            LegAndNext,
        ),
        Row {
            flight_mode: FlightMode::Copter,
            ..row("copter flight", vec![next], Neither)
        },
        Row {
            flight_mode: FlightMode::ToPlane,
            ..row("a transition flying", vec![next], Neither)
        },
        Row {
            first: held(100.0, 0.0, 30.0, 2.0),
            ..row("a hold", vec![next], Neither)
        },
        Row {
            first: held(100.0, 0.0, 30.0, f32::NAN),
            ..row("a NaN hold, none", vec![next], LegAndNext)
        },
        row("a land next", vec![land, next], Leg),
        row("a return next", vec![Placed::Return, next], Leg),
        row("a takeoff next", vec![takeoff, next], Leg),
        row(
            "a back transition next",
            vec![Placed::Transition(FlightRegime::Copter), next],
            Leg,
        ),
        row(
            "a transition to plane next",
            vec![Placed::Transition(FlightRegime::Plane), next],
            Leg,
        ),
        row("the plan's end", vec![], Leg),
        row("only a speed after", vec![Placed::Speed(9.0)], Leg),
        Row {
            cruise_speed_mps: 0.0,
            ..row("no cruise speed", vec![next], Neither)
        },
        Row {
            cruise_speed_mps: -5.0,
            ..row("a negative cruise speed", vec![next], Neither)
        },
        Row {
            cruise_speed_mps: f32::NAN,
            ..row("a NaN cruise speed", vec![next], Neither)
        },
        Row {
            cruise_speed_mps: f32::INFINITY,
            ..row("an infinite cruise speed", vec![next], Neither)
        },
        Row {
            start_m: [100.0, 0.0, 30.0],
            ..row("a zero-length leg", vec![next], Neither)
        },
    ];
    for row in rows {
        let mut items = vec![row.first];
        items.extend(row.then);
        let settings = Settings {
            cruise_speed_mps: row.cruise_speed_mps,
            ..SETTINGS
        };
        let start_m = Vec3::from(row.start_m);
        let mut run = Sequencer::new(items, 0, settings, Vec3::zeros(), start_m);
        let at = Vehicle {
            flight_mode: row.flight_mode,
            ..vehicle([0.0, 0.0, 30.0])
        };
        let sent = target(run.step(&at, Instant::now()));
        let name = row.name;
        check!(sent.position_m == Vec2::new(100.0, 0.0), "{name}");
        let leg_mps = (row.carries != Neither).then_some(Vec2::new(5.0, 0.0));
        check!(sent.velocity_mps == leg_mps, "{name}");
        let next_m = (row.carries == LegAndNext).then_some(Vec2::new(100.0, 100.0));
        check!(sent.next_position_m == next_m, "{name}");
    }
}

#[test]
fn passes_a_plane_waypoint_on_the_corner_bisector() {
    // The leg runs north to (100, 0), then east to (100, 100): the bisector's far side is
    // north-east of the line through the corner.
    let rows = [
        // (name, position, flight mode, first held, passed)
        (
            "turned short of the corner",
            [95.0, 10.0],
            FlightMode::Plane,
            0.0,
            true,
        ),
        (
            "short of the corner on the leg",
            [95.0, 0.0],
            FlightMode::Plane,
            0.0,
            false,
        ),
        (
            "short of the corner, wide of the turn",
            [95.0, -10.0],
            FlightMode::Plane,
            0.0,
            false,
        ),
        (
            "on the bisector's far side past the corner range",
            // 1281 m out, past the 1000 m range.
            [-700.0, 1000.0],
            FlightMode::Plane,
            0.0,
            false,
        ),
        (
            "a copter turned short",
            [95.0, 10.0],
            FlightMode::Copter,
            0.0,
            false,
        ),
        (
            "a held waypoint turned short",
            [95.0, 10.0],
            FlightMode::Plane,
            2.0,
            false,
        ),
        (
            "a held waypoint past its line",
            [101.0, 10.0],
            FlightMode::Plane,
            2.0,
            true,
        ),
    ];
    for (name, [north_m, east_m], flight_mode, hold_s, passed) in rows {
        let items = vec![held(100.0, 0.0, 30.0, hold_s), waypoint(100.0, 100.0, 30.0)];
        let mut run = sequencer(items, [-100.0, 0.0, 30.0]);
        let at = Vehicle {
            flight_mode,
            ..vehicle([north_m, east_m, 30.0])
        };
        let now = Instant::now();
        run.step(&at, now);
        // A held waypoint, once reached, holds: passed when its hold began.
        let reached = run.progress().current == 1 || run.held_since.is_some();
        check!(reached == passed, "{name}");
    }
}

#[test]
fn a_plane_arriving_off_altitude_loiters_until_within_it() {
    let items = vec![waypoint(100.0, 0.0, 30.0), waypoint(100.0, 100.0, 30.0)];
    let mut run = sequencer(items, [-100.0, 0.0, 30.0]);
    let now = Instant::now();

    let flying = target(run.step(&plane([0.0, 0.0, 50.0]), now));
    check!(flying.next_position_m.is_some(), "the horizon on the way");

    let high = target(run.step(&plane([101.0, 0.0, 50.0]), now));
    check!(run.progress().current == 0, "past it 20 m high");
    check!(high.position_m == Vec2::new(100.0, 0.0));
    check!(high.velocity_mps.is_none() && high.next_position_m.is_none());

    let wandered = target(run.step(&plane([60.0, -40.0, 50.0]), now));
    check!(run.progress().current == 0, "waits wherever it loiters");
    check!(wandered.velocity_mps.is_none() && wandered.next_position_m.is_none());

    run.step(&plane([60.0, -40.0, 35.0]), now);
    check!(
        run.progress().current == 1,
        "reached once within the acceptance"
    );
}

#[test]
fn a_plane_leaving_plane_flight_stops_waiting_for_altitude() {
    let items = vec![waypoint(100.0, 0.0, 30.0), waypoint(100.0, 100.0, 30.0)];
    let mut run = sequencer(items, [-100.0, 0.0, 30.0]);
    let now = Instant::now();
    run.step(&plane([101.0, 0.0, 50.0]), now);
    check!(run.progress().current == 0, "waiting past it 20 m high");

    let hover = target(run.step(&vehicle([-400.0, 0.0, 30.0]), now));
    check!(
        run.progress().current == 0,
        "a copter 500 m short hasn't reached it"
    );
    check!(hover.position_m == Vec2::new(100.0, 0.0));
}

#[test]
fn a_plane_flies_the_last_leg_then_loiters_at_the_plans_end() {
    let items = vec![waypoint(100.0, 0.0, 30.0), waypoint(100.0, 100.0, 30.0)];
    let mut run = sequencer(items, [-100.0, 0.0, 30.0]);
    let now = Instant::now();
    run.step(&plane([0.0, 0.0, 30.0]), now);
    run.step(&plane([95.0, 10.0, 30.0]), now);
    check!(run.progress().current == 1, "passed the corner turning");
    let last = target(run.step(&plane([100.0, 50.0, 30.0]), now));
    check!(last.velocity_mps == Some(Vec2::new(0.0, 5.0)));
    check!(last.next_position_m.is_none());

    let hold = target(run.step(&plane([100.0, 101.0, 30.0]), now));
    check!(run.progress().state == MissionState::Complete);
    check!(hold.position_m == Vec2::new(100.0, 100.0));
    check!(hold.velocity_mps.is_none() && hold.next_position_m.is_none());
}

#[test]
fn holds_on_a_waypoint_for_its_hold_time() {
    let wp = Placed::Waypoint {
        at: Vec2::new(10.0, 0.0),
        up_m: 10.0,
        hold_s: 2.0,
        acceptance_radius_m: DEFAULT_ACCEPTANCE_RADIUS_M,
        heading_rad: None,
    };
    let mut run = sequencer(vec![wp, waypoint(0.0, 0.0, 10.0)], [0.0, 0.0, 10.0]);
    let t0 = Instant::now();
    let there = vehicle([10.0, 0.0, 10.0]);

    check!(target(run.step(&there, t0)).position_m == Vec2::new(10.0, 0.0));
    let wandered = vehicle([15.0, 0.0, 10.0]);
    check!(
        target(run.step(&wandered, t0 + Duration::from_millis(1900))).position_m
            == Vec2::new(10.0, 0.0),
        "the hold keeps counting once reached"
    );
    check!(run.progress().current == 0);
    run.step(&there, t0 + Duration::from_secs(2));
    check!(run.progress().current == 1);
}

#[test]
fn flies_to_a_waypoint_on_its_heading() {
    let wp = Placed::Waypoint {
        at: Vec2::new(10.0, 0.0),
        up_m: 10.0,
        hold_s: 0.0,
        acceptance_radius_m: DEFAULT_ACCEPTANCE_RADIUS_M,
        heading_rad: Some(1.0),
    };
    let mut run = sequencer(vec![wp], [0.0, 0.0, 10.0]);
    check!(target(run.step(&vehicle([0.0, 0.0, 10.0]), Instant::now())).heading_rad == Some(1.0));
}

#[test]
fn flies_at_the_speed_a_speed_item_sets() {
    let items = vec![Placed::Speed(9.0), waypoint(10.0, 0.0, 10.0)];
    let mut run = sequencer(items, [0.0, 0.0, 10.0]);
    let wp = target(run.step(&vehicle([0.0, 0.0, 10.0]), Instant::now()));
    check!(wp.cruise_speed_mps == 9.0);
    check!(run.progress().current == 1, "the speed item takes no time");
}

#[test]
fn lands_on_its_point_after_flying_there() {
    let land = Placed::Land {
        at: Some(Vec2::new(30.0, 0.0)),
        vtol: false,
    };
    let mut run = sequencer(vec![land], [0.0, 0.0, 12.0]);
    let now = Instant::now();

    let approach = target(run.step(&vehicle([0.0, 0.0, 12.0]), now));
    check!(approach.position_m == Vec2::new(30.0, 0.0));
    check!(approach.altitude_m == 12.0, "at the height flown");

    check!(landing_at(run.step(&vehicle([29.0, 0.0, 12.0]), now)) == Vec2::new(30.0, 0.0));
    check!(
        landing_at(run.step(&vehicle([35.0, 0.0, 5.0]), now)) == Vec2::new(30.0, 0.0),
        "keeps landing once begun"
    );
    let touched_down = Vehicle {
        armed: false,
        ..vehicle([30.0, 0.0, 0.0])
    };
    check!(run.step(&touched_down, now).is_none());
    check!(run.progress().state == MissionState::Complete);
}

#[test]
fn lands_where_it_is_without_a_point() {
    let land = Placed::Land {
        at: None,
        vtol: false,
    };
    let mut run = sequencer(vec![waypoint(20.0, 5.0, 10.0), land], [0.0, 0.0, 10.0]);
    let there = vehicle([20.0, 5.0, 10.0]);
    check!(landing_at(run.step(&there, Instant::now())) == Vec2::new(20.0, 5.0));
}

#[test]
fn a_vtol_lands_in_copter_flight() {
    let land = Placed::Land {
        at: None,
        vtol: true,
    };
    let mut run = sequencer(vec![land], [0.0, 0.0, 40.0]);
    let now = Instant::now();
    let to_copter = Vehicle {
        flight_mode: FlightMode::ToCopter,
        ..vehicle([0.0, 0.0, 40.0])
    };
    let order = run.step(&to_copter, now);
    check!(order.and_then(|o| o.regime) == Some(FlightRegime::Copter));
    check!(
        matches!(order.map(|o| o.input), Some(ControlInput::Waypoint(_))),
        "holds until a copter"
    );

    let order = run.step(&vehicle([0.0, 0.0, 40.0]), now);
    check!(order.and_then(|o| o.regime) == Some(FlightRegime::Copter));
    check!(landing_at(order) == Vec2::zeros());
}

#[test]
fn returns_at_the_return_altitude_or_higher_then_lands_home() {
    // (start, return altitude, climbs first)
    let cases = [
        ([40.0, 30.0, 10.0], 15.0, true),
        ([40.0, 30.0, 25.0], 25.0, false),
    ];
    for (start, up_m, climbs) in cases {
        let mut run = sequencer(vec![Placed::Return], start);
        let now = Instant::now();

        if climbs {
            let climb = target(run.step(&vehicle(start), now));
            check!(
                climb.position_m == Vec2::new(40.0, 30.0),
                "climbs where it is"
            );
            check!(climb.altitude_m == up_m);
        }

        let home = target(run.step(&vehicle([40.0, 30.0, up_m]), now));
        check!(home.position_m == Vec2::zeros(), "{start:?}");
        check!(home.altitude_m == up_m, "{start:?}: flies home no lower");

        check!(landing_at(run.step(&vehicle([1.0, 1.0, up_m]), now)) == Vec2::zeros());
        let down = Vehicle {
            armed: false,
            ..vehicle([0.0; 3])
        };
        check!(run.step(&down, now).is_none());
        check!(run.progress().state == MissionState::Complete, "{start:?}");
    }
}

#[test]
fn holds_over_the_last_target_after_a_plan_without_a_land() {
    let mut run = sequencer(vec![waypoint(10.0, 0.0, 10.0)], [0.0, 0.0, 10.0]);
    let now = Instant::now();
    run.step(&vehicle([0.0, 0.0, 10.0]), now);
    let hold = target(run.step(&vehicle([10.0, 0.0, 10.0]), now));
    check!(hold.position_m == Vec2::new(10.0, 0.0));
    check!(
        run.progress()
            == MissionProgress {
                current: 0,
                total: 1,
                state: MissionState::Complete
            }
    );
    check!(
        target(run.step(&vehicle([12.0, 0.0, 9.0]), now)) == hold,
        "keeps holding"
    );
    check!(run.commands(), "the hold commands the vehicle");

    run.stop();
    check!(!run.commands(), "taken over");
    check!(run.step(&vehicle([12.0, 0.0, 9.0]), now).is_none());
    check!(run.progress().state == MissionState::Complete);

    let mut run = sequencer(vec![waypoint(10.0, 0.0, 10.0)], [10.0, 0.0, 10.0]);
    run.step(&vehicle([10.0, 0.0, 10.0]), now);
    check!(run.commands());
    let disarmed = Vehicle {
        armed: false,
        ..vehicle([10.0, 0.0, 0.0])
    };
    run.step(&disarmed, now);
    check!(!run.commands(), "disarmed: the hold ends");
    check!(
        run.step(&vehicle([10.0, 0.0, 0.0]), now).is_none(),
        "armed again: still over"
    );
}

#[test]
fn a_plan_of_markers_holds_where_the_vehicle_is() {
    let mut run = sequencer(vec![Placed::Skip], [5.0, 6.0, 7.0]);
    let hold = target(run.step(&vehicle([5.0, 6.0, 7.0]), Instant::now()));
    check!(hold.position_m == Vec2::new(5.0, 6.0));
    check!(hold.altitude_m == 7.0);
    check!(run.progress().state == MissionState::Complete);
}

#[test]
fn transitions_holding_the_last_target_until_guidance_flies_the_regime() {
    let items = vec![
        waypoint(10.0, 0.0, 30.0),
        Placed::Transition(FlightRegime::Plane),
        waypoint(500.0, 0.0, 30.0),
    ];
    let mut run = sequencer(items, [0.0, 0.0, 30.0]);
    let now = Instant::now();
    run.step(&vehicle([0.0, 0.0, 30.0]), now);

    let order = run.step(&vehicle([10.0, 0.0, 30.0]), now);
    check!(order.and_then(|o| o.regime) == Some(FlightRegime::Plane));
    check!(
        target(order).position_m == Vec2::new(10.0, 0.0),
        "the last target held"
    );
    let transitioning = Vehicle {
        flight_mode: FlightMode::ToPlane,
        ..vehicle([12.0, 0.0, 30.0])
    };
    check!(run.step(&transitioning, now).and_then(|o| o.regime) == Some(FlightRegime::Plane));
    check!(run.progress().current == 1);

    let flying = Vehicle {
        flight_mode: FlightMode::Plane,
        ..vehicle([40.0, 0.0, 30.0])
    };
    let order = run.step(&flying, now);
    check!(order.and_then(|o| o.regime).is_none());
    check!(target(order).position_m == Vec2::new(500.0, 0.0));
}

/// A hover holding the last target with its leg would fly on through it (#1143).
#[test]
fn holds_the_last_plane_target_without_its_leg() {
    let last = waypoint(100.0, 0.0, 30.0);
    let back = Placed::Transition(FlightRegime::Copter);
    let vtol_land = Placed::Land {
        at: None,
        vtol: true,
    };
    let now = Instant::now();
    for (name, after) in [
        ("a back transition", vec![back]),
        ("a VTOL land", vec![vtol_land]),
        ("the plan's end", vec![]),
    ] {
        let mut run = sequencer([vec![last], after].concat(), [-100.0, 0.0, 30.0]);
        let flown = target(run.step(&plane([0.0, 0.0, 30.0]), now));
        check!(flown.velocity_mps.is_some(), "{name}: the leg on the way");
        let hold = target(run.step(&plane([99.0, 0.0, 30.0]), now));
        check!(hold.position_m == Vec2::new(100.0, 0.0), "{name}");
        check!(hold.velocity_mps.is_none(), "{name}");
        check!(hold.next_position_m.is_none(), "{name}");
    }
}

#[test]
fn a_transition_first_holds_where_the_vehicle_is() {
    let items = vec![Placed::Transition(FlightRegime::Plane)];
    let mut run = sequencer(items, [1.0, 2.0, 30.0]);
    let order = run.step(&vehicle([1.0, 2.0, 30.0]), Instant::now());
    check!(target(order).position_m == Vec2::new(1.0, 2.0));
}

#[test]
fn pauses_where_the_vehicle_is_and_continues() {
    let mut run = sequencer(vec![waypoint(100.0, 0.0, 10.0)], [0.0, 0.0, 10.0]);
    let now = Instant::now();
    let here = vehicle([22.0, 1.0, 10.0]);
    run.step(&vehicle([0.0, 0.0, 10.0]), now);

    check!(run.pause(true, Vec3::new(20.0, 1.0, 10.5)));
    check!(run.progress().state == MissionState::Paused);
    let hold = target(run.step(&here, now));
    check!(hold.position_m == Vec2::new(20.0, 1.0));
    check!(hold.altitude_m == 10.5);
    check!(run.pause(true, Vec3::zeros()), "paused again: still paused");
    check!(target(run.step(&here, now)).position_m == Vec2::new(20.0, 1.0));

    check!(run.pause(false, Vec3::zeros()));
    check!(run.progress().state == MissionState::Active);
    check!(target(run.step(&here, now)).position_m == Vec2::new(100.0, 0.0));

    check!(run.pause(true, Vec3::new(f32::NAN, 1.0, 10.0)));
    let hold = target(run.step(&here, now));
    check!(
        (hold.position_m, hold.altitude_m) == (Vec2::new(100.0, 0.0), 10.0),
        "no position: holds the last target"
    );
}

#[test]
fn a_stop_or_a_disarm_ends_the_mission() {
    let now = Instant::now();
    let mut run = sequencer(vec![waypoint(100.0, 0.0, 10.0)], [0.0, 0.0, 10.0]);
    run.stop();
    check!(run.progress().state == MissionState::Stopped);
    check!(!run.commands());
    check!(run.step(&vehicle([0.0, 0.0, 10.0]), now).is_none());
    check!(
        !run.pause(true, Vec3::zeros()),
        "a stopped mission doesn't pause"
    );
    check!(!run.pause(false, Vec3::zeros()));

    let mut run = sequencer(vec![waypoint(100.0, 0.0, 10.0)], [0.0, 0.0, 10.0]);
    let disarmed = Vehicle {
        armed: false,
        ..vehicle([0.0, 0.0, 10.0])
    };
    check!(run.step(&disarmed, now).is_none());
    check!(
        run.progress().state == MissionState::Stopped,
        "not landing: stopped"
    );

    let mut run = sequencer(vec![waypoint(1.0, 0.0, 10.0)], [0.0, 0.0, 10.0]);
    run.step(&vehicle([1.0, 0.0, 10.0]), now);
    run.stop();
    check!(
        run.progress().state == MissionState::Complete,
        "a complete mission stays complete"
    );
    run.step(&disarmed, now);
    check!(run.progress().state == MissionState::Complete);
}

#[test]
fn starts_from_the_item_asked() {
    let items = vec![waypoint(1.0, 0.0, 10.0), waypoint(2.0, 0.0, 10.0)];
    let mut run = Sequencer::new(items, 1, SETTINGS, Vec3::zeros(), Vec3::zeros());
    check!(run.progress().current == 1);
    let order = run.step(&vehicle([0.0; 3]), Instant::now());
    check!(target(order).position_m == Vec2::new(2.0, 0.0));
}
