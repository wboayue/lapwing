use approx::assert_relative_eq;
use assert2::check;

use super::*;
use crate::{
    AbsoluteAttitudeCommand, AbsoluteRateCommand, AltitudeHoldCommand, AttitudeCommand, FlightMode,
    LandCommand, ModeRefusal, RateCommand, Vec2, WaypointCommand,
};

fn guide(input: ControlInput) -> Setpoint {
    PlaneGuidance::new(PlaneGuidanceConfig::default()).guide(
        0.01,
        FlightRegime::Plane,
        &input,
        &VehicleState::default(),
    )
}

fn sticks(roll: f32, pitch: f32, throttle: f32) -> ControlInput {
    ControlInput::Attitude(AttitudeCommand {
        throttle,
        roll,
        pitch,
        yaw: 1.0, // unused: coordinated turns
    })
}

/// FBWA: (roll, pitch, throttle sticks) → (bank°, pitch°, thrust).
#[test]
fn sticks_map_to_bank_and_asymmetric_pitch() {
    let cases = [
        ((0.0, 0.0, 0.5), (0.0, 0.0, 0.5)),
        ((1.0, 0.0, 1.0), (45.0, 0.0, 1.0)),
        ((-0.5, 0.0, 0.2), (-22.5, 0.0, 0.2)),
        ((0.0, 1.0, 0.5), (0.0, 20.0, 0.5)),
        ((0.0, -1.0, 0.5), (0.0, -25.0, 0.5)),
        ((2.0, -3.0, 1.5), (45.0, -25.0, 1.0)), // saturated
        ((f32::NAN, f32::NAN, f32::NAN), (0.0, 0.0, 0.0)),
    ];
    for ((roll, pitch, throttle), (bank, pitch_deg, thrust)) in cases {
        let Setpoint::Plane(setpoint) = guide(sticks(roll, pitch, throttle)) else {
            panic!("sticks give a plane attitude");
        };
        assert_relative_eq!(setpoint.roll_rad.to_degrees(), bank, epsilon = 1e-4);
        assert_relative_eq!(setpoint.pitch_rad.to_degrees(), pitch_deg, epsilon = 1e-4);
        check!(setpoint.thrust == thrust);
    }
}

/// Altitude-hold sticks fly FBWA with the climb stick as throttle, `[-1, 1]` onto `[0, 1]`: the
/// thrust the same ground-station stick gives attitude flight.
#[test]
fn altitude_hold_sticks_fly_fbwa_on_the_climb_stick() {
    // (climb, expected thrust)
    let cases = [
        (0.0, 0.5),
        (1.0, 1.0),
        (-1.0, 0.0),
        (0.5, 0.75),
        (3.0, 1.0),
        (f32::NAN, 0.5),
    ];
    for (climb, thrust) in cases {
        let input = ControlInput::AltitudeHold(AltitudeHoldCommand {
            climb,
            roll: 1.0,
            pitch: 1.0,
            yaw: 0.0,
        });
        let Setpoint::Plane(setpoint) = guide(input) else {
            panic!("altitude hold gives a plane attitude");
        };
        let Setpoint::Plane(attitude) = guide(sticks(1.0, 1.0, thrust)) else {
            unreachable!("sticks give a plane attitude");
        };
        check!(setpoint == attitude, "climb {climb}");
    }
}

/// Rate sticks fly acro at stick × max rate; absolute rates pass through.
#[test]
fn rate_inputs_give_plane_rates() {
    let Setpoint::PlaneRate(acro) = guide(ControlInput::Rate(RateCommand {
        throttle: 0.6,
        roll_rate: 1.0,
        pitch_rate: -0.5,
        yaw_rate: 1.0,
    })) else {
        panic!("rate sticks give plane rates");
    };
    assert_relative_eq!(acro.roll_radps, 180f32.to_radians());
    assert_relative_eq!(acro.pitch_radps, -90f32.to_radians());
    check!(acro.yaw_radps == 0.0); // yaw rate 0 by default
    check!(acro.thrust == 0.6);

    let command = AbsoluteRateCommand {
        roll_radps: 7.0,
        pitch_radps: -1.0,
        yaw_radps: 0.2,
        thrust: 1.4,
    };
    let Setpoint::PlaneRate(rates) = guide(ControlInput::AbsoluteRate(command)) else {
        panic!("absolute rates give plane rates");
    };
    check!((rates.roll_radps, rates.pitch_radps, rates.yaw_radps) == (7.0, -1.0, 0.2));
    check!(rates.thrust == 1.0);
}

/// An absolute attitude passes through (heading unused); a waypoint at the vehicle (at rest,
/// on its altitude, no speed target) holds trim pitch and cruise thrust, wings level; a land
/// is neutral.
#[test]
fn offboard_waypoint_and_land_inputs() {
    let config = PlaneGuidanceConfig {
        trim_pitch_rad: 0.05,
        cruise_thrust: 0.55,
        ..Default::default()
    };
    let mut guidance = PlaneGuidance::new(config);
    let state = VehicleState::default();
    let mut fly = |input| guidance.guide(0.01, FlightRegime::Plane, &input, &state);

    let absolute = fly(ControlInput::AbsoluteAttitude(AbsoluteAttitudeCommand {
        roll_rad: 0.4,
        pitch_rad: 0.8,
        heading_rad: 2.0,
        thrust: 0.3,
    }));
    check!(
        absolute
            == Setpoint::Plane(PlaneSetpoint {
                roll_rad: 0.4,
                pitch_rad: 0.8,
                thrust: 0.3,
                transition: false,
            })
    );

    let cruise = fly(ControlInput::Waypoint(WaypointCommand::default()));
    check!(
        cruise
            == Setpoint::Plane(PlaneSetpoint {
                roll_rad: 0.0,
                pitch_rad: 0.05,
                thrust: 0.55,
                transition: false,
            })
    );

    let land = fly(ControlInput::Land(LandCommand::default()));
    check!(land == Setpoint::Plane(PlaneSetpoint::default()));
}

/// Plane only: a `Copter` request is reported unsupported.
#[test]
fn reports_plane_only() {
    let mut guidance = PlaneGuidance::new(PlaneGuidanceConfig::default());
    let state = VehicleState::default();
    for (regime, refusal) in [
        (FlightRegime::Plane, None),
        (FlightRegime::Copter, Some(ModeRefusal::Unsupported)),
    ] {
        guidance.guide(0.01, regime, &sticks(0.0, 0.0, 0.5), &state);
        check!(
            guidance.flight_mode()
                == Some(FlightModeReport {
                    mode: FlightMode::Plane,
                    refusal
                })
        );
    }
}

#[test]
fn validates_config() {
    type Break = fn(&mut PlaneGuidanceConfig);
    let cases: [(Break, &str); 9] = [
        (|c| c.max_bank_rad = 2.0, "max_bank_rad"),
        (|c| c.max_pitch_down_rad = -0.1, "max_pitch_down_rad"),
        (|c| c.max_rate_radps.y = f32::NAN, "max_rate_radps.y"),
        (|c| c.trim_pitch_rad = 2.0, "trim_pitch_rad"),
        (|c| c.cruise_thrust = 1.1, "cruise_thrust"),
        // Past the farthest a commander looks for the turn (#658).
        (|c| c.max_turn_distance_m = 1000.5, "max_turn_distance_m"),
        (|c| c.max_turn_distance_m = -0.5, "max_turn_distance_m"),
        (|c| c.max_turn_distance_m = f32::NAN, "max_turn_distance_m"),
        (
            |c| c.max_turn_distance_m = f32::INFINITY,
            "max_turn_distance_m",
        ),
    ];
    check!(PlaneGuidanceConfig::default().validate().is_ok());
    let at_the_ends = |value_m| PlaneGuidanceConfig {
        max_turn_distance_m: value_m,
        ..Default::default()
    };
    check!(at_the_ends(0.0).validate().is_ok());
    check!(at_the_ends(1000.0).validate().is_ok());
    for (corrupt, field) in cases {
        let mut config = PlaneGuidanceConfig::default();
        corrupt(&mut config);
        check!(config.validate().map_err(|e| e.field) == Err(field));
        let mut guidance = PlaneGuidance::new(PlaneGuidanceConfig::default());
        check!(guidance.set_config(config).is_err());
    }
}

/// Waypoint flight, from a vehicle flying north at 15 m/s airspeed at 30 m: the setpoint's
/// bank, pitch, and thrust against the waypoint (total energy control with an airspeed). (waypoint, airspeed, expected signs of
/// (bank, pitch − trim, thrust − cruise))
#[test]
fn waypoint_flight_steers_climbs_and_holds_speed() {
    let along_north = |east: f32, altitude: f32, speed: f32| WaypointCommand {
        position_m: Vec2::new(200.0, east),
        velocity_mps: Some(Vec2::new(14.0, 0.0)),
        altitude_m: altitude,
        cruise_speed_mps: speed,
        heading_rad: None,
        next_position_m: None,
    };
    let sign = |v: f32| if v.abs() < 1e-4 { 0 } else { v.signum() as i32 };
    let cases = [
        // On the line, at altitude, at speed: nothing to do.
        (along_north(0.0, 30.0, 15.0), Some(15.0), (0, 0, 0)),
        // The line is east (right): bank right.
        (along_north(20.0, 30.0, 15.0), Some(15.0), (1, 0, 0)),
        (along_north(-20.0, 30.0, 15.0), Some(15.0), (-1, 0, 0)),
        // Above the vehicle: more energy, pitched toward the height; below: less, down.
        (along_north(0.0, 40.0, 15.0), Some(15.0), (0, 1, 1)),
        (along_north(0.0, 20.0, 15.0), Some(15.0), (0, -1, -1)),
        // Slow: more energy, pitched down for speed; fast: less, up.
        (along_north(0.0, 30.0, 18.0), Some(15.0), (0, -1, 1)),
        (along_north(0.0, 30.0, 12.0), Some(15.0), (0, 1, -1)),
        // No airspeed: cruise, plus a climb's share when climbing.
        (along_north(0.0, 30.0, 15.0), None, (0, 0, 0)),
        (along_north(0.0, 40.0, 15.0), None, (0, 1, 1)),
    ];
    let config = PlaneGuidanceConfig::default();
    for (waypoint, airspeed_mps, (bank, pitch, thrust)) in cases {
        let state = VehicleState {
            position_m: crate::Vec3::new(0.0, 0.0, 30.0),
            velocity_mps: crate::Vec3::new(15.0, 0.0, 0.0),
            airspeed_mps,
            ..Default::default()
        };
        let mut guidance = PlaneGuidance::new(config);
        let Setpoint::Plane(setpoint) = guidance.guide(
            0.01,
            FlightRegime::Plane,
            &ControlInput::Waypoint(waypoint),
            &state,
        ) else {
            panic!("waypoints give plane attitudes");
        };
        check!(
            (
                sign(setpoint.roll_rad),
                sign(setpoint.pitch_rad - config.trim_pitch_rad),
                sign(setpoint.thrust - config.cruise_thrust),
            ) == (bank, pitch, thrust),
            "{waypoint:?} {airspeed_mps:?}: {setpoint:?}"
        );
        check!(setpoint.roll_rad.abs() <= config.max_bank_rad);
    }
}

/// A waypoint with no leg is a loiter: on its circle, flying the clockwise tangent, the bank
/// is the circle's (atan(V²/(r·g))).
#[test]
fn waypoint_without_a_leg_loiters() {
    let config = PlaneGuidanceConfig::default();
    let (radius, speed) = (config.loiter_radius_m, 15.0_f32);
    let state = VehicleState {
        // North of the center, flying east: clockwise.
        position_m: crate::Vec3::new(radius, 0.0, 30.0),
        velocity_mps: crate::Vec3::new(0.0, speed, 0.0),
        airspeed_mps: Some(speed),
        ..Default::default()
    };
    let point = WaypointCommand {
        position_m: Vec2::zeros(),
        altitude_m: 30.0,
        cruise_speed_mps: speed,
        ..Default::default()
    };
    let Setpoint::Plane(setpoint) = PlaneGuidance::new(config).guide(
        0.01,
        FlightRegime::Plane,
        &ControlInput::Waypoint(point),
        &state,
    ) else {
        panic!("waypoints give plane attitudes");
    };
    let expected = (speed * speed / (radius * crate::GRAVITY)).atan();
    assert_relative_eq!(setpoint.roll_rad, expected, epsilon = 1e-4);
}

/// A climb along the line north, at 15 m/s.
const CLIMB: ControlInput = ControlInput::Waypoint(WaypointCommand {
    position_m: Vec2::new(500.0, 0.0),
    velocity_mps: Some(Vec2::new(14.0, 0.0)),
    altitude_m: 21.0,
    cruise_speed_mps: 15.0,
    heading_rad: None,
    next_position_m: None,
});

/// The navigation state (total energy control's demands and integrals) builds in waypoint
/// flight and clears on `prime` or on any other input: the next step matches a fresh one.
#[test]
fn navigation_state_clears_on_prime_and_other_inputs() {
    let config = PlaneGuidanceConfig::default();
    let state = VehicleState {
        position_m: crate::Vec3::new(0.0, 0.0, 20.0),
        velocity_mps: crate::Vec3::new(15.0, 0.0, 0.0),
        airspeed_mps: Some(15.0),
        ..Default::default()
    };
    let pitch = |guidance: &mut PlaneGuidance| match guidance.guide(
        0.1,
        FlightRegime::Plane,
        &CLIMB,
        &state,
    ) {
        Setpoint::Plane(setpoint) => setpoint.pitch_rad,
        other => panic!("{other:?}"),
    };
    type Reset = fn(&mut PlaneGuidance, &VehicleState);
    let resets: [(&str, Reset); 3] = [
        ("prime", |g, s| g.prime(s)),
        ("sticks", |g, s| {
            g.guide(0.1, FlightRegime::Plane, &sticks(0.0, 0.0, 0.5), s);
        }),
        // A tick without an airspeed flies the altitude loop and drops the energy state.
        ("airspeed lost", |g, s| {
            let blind = VehicleState {
                airspeed_mps: None,
                ..*s
            };
            g.guide(0.1, FlightRegime::Plane, &CLIMB, &blind);
        }),
    ];
    for (name, reset) in resets {
        let mut guidance = PlaneGuidance::new(config);
        let first = pitch(&mut guidance);
        for _ in 0..50 {
            pitch(&mut guidance);
        }
        check!(pitch(&mut guidance) != first, "{name}: the state builds");
        reset(&mut guidance, &state);
        assert_relative_eq!(pitch(&mut guidance), first, epsilon = 1e-6);
    }
}

/// A corner at 100 m north, flown into northward, at 15 m/s: the L1 distance is 43 m.
const CORNER: Vec2 = Vec2::new(100.0, 0.0);

/// A waypoint at [`CORNER`], flown into northward, with `next` after it.
fn corner(next: Option<Vec2>) -> ControlInput {
    ControlInput::Waypoint(WaypointCommand {
        position_m: CORNER,
        velocity_mps: Some(Vec2::new(15.0, 0.0)),
        altitude_m: 30.0,
        cruise_speed_mps: 15.0,
        heading_rad: None,
        next_position_m: next,
    })
}

/// One tick's bank from `north_m` on the leg into the corner, flying north at 15 m/s.
fn bank_at(guidance: &mut PlaneGuidance, north_m: f32, input: &ControlInput) -> f32 {
    bank_from(guidance, crate::Vec3::new(north_m, 0.0, 30.0), input)
}

fn bank_from(guidance: &mut PlaneGuidance, position_m: crate::Vec3, input: &ControlInput) -> f32 {
    let state = VehicleState {
        position_m,
        velocity_mps: crate::Vec3::new(15.0, 0.0, 0.0),
        airspeed_mps: Some(15.0),
        ..Default::default()
    };
    match guidance.guide(0.01, FlightRegime::Plane, input, &state) {
        Setpoint::Plane(setpoint) => setpoint.roll_rad,
        other => panic!("{other:?}"),
    }
}

/// Turn anticipation: within the turn distance of a corner (the larger of the L1 distance
/// times the turn over 90° and the turn's own lead at the bank cap, capped), guidance banks
/// onto the next leg; short of it, it holds the line.
/// (case, cap m, next target, position north m, expected bank sign)
#[test]
fn turns_onto_the_next_leg_within_the_turn_distance() {
    // Marks the rows flown at a 20° bank cap (any cap past their 63 m works).
    const SHALLOW_CAP_M: f32 = 500.0;
    let sign = |v: f32| if v.abs() < 1e-4 { 0 } else { v.signum() as i32 };
    let (east, west) = (
        Some(Vec2::new(100.0, 100.0)),
        Some(Vec2::new(100.0, -100.0)),
    );
    let cases = [
        ("right angle, short of 43 m", 90.0, east, 50.0, 0),
        ("right angle, within 43 m", 90.0, east, 60.0, 1),
        ("left", 90.0, west, 60.0, -1),
        (
            "45°, short of 21 m",
            90.0,
            Some(Vec2::new(200.0, 100.0)),
            75.0,
            0,
        ),
        (
            "45°, within 21 m",
            90.0,
            Some(Vec2::new(200.0, 100.0)),
            80.0,
            1,
        ),
        ("capped at 30 m, short of it", 30.0, east, 65.0, 0),
        // A 20° bank at 15 m/s turns on 63 m, past L1's 43 m.
        (
            "shallow bank, within its 63 m",
            SHALLOW_CAP_M,
            east,
            40.0,
            1,
        ),
        (
            "shallow bank, short of its 63 m",
            SHALLOW_CAP_M,
            east,
            35.0,
            0,
        ),
        ("capped at 30 m, within it", 30.0, east, 72.0, 1),
        ("cap 0: no turn before the corner", 0.0, east, 99.5, 0),
        ("straight on", 90.0, Some(Vec2::new(300.0, 0.0)), 99.0, 0),
        ("hairpin: no turn", 90.0, Some(Vec2::zeros()), 60.0, 0),
        ("no next target, short of the corner", 90.0, None, 60.0, 0),
        (
            "NaN next target: as none",
            90.0,
            Some(Vec2::new(f32::NAN, 0.0)),
            60.0,
            0,
        ),
        (
            "next target on the corner: as none",
            90.0,
            Some(CORNER),
            60.0,
            0,
        ),
    ];
    for (case, cap_m, next, north_m, expected) in cases {
        let shallow = cap_m == SHALLOW_CAP_M;
        let config = PlaneGuidanceConfig {
            max_turn_distance_m: cap_m,
            max_bank_rad: if shallow { 20.0 * DEG } else { 45.0 * DEG },
            ..Default::default()
        };
        let roll_rad = bank_at(&mut PlaneGuidance::new(config), north_m, &corner(next));
        check!(sign(roll_rad) == expected, "{case}: {roll_rad}");
    }
}

/// A turn latches for its waypoint: the circle carries the vehicle back out of the turn
/// distance, and it keeps turning. A commander advancing to the next target sends the same
/// line, so the bank doesn't step; a different target drops the turn.
#[test]
fn a_turn_holds_until_the_target_changes_and_advancing_steps_nothing() {
    let next = Vec2::new(100.0, 100.0);
    let mut guidance = PlaneGuidance::new(PlaneGuidanceConfig::default());
    let turning = bank_at(&mut guidance, 60.0, &corner(Some(next)));
    check!(turning > 0.0);
    // Back out past 43 m: still turning, as freshly latched would at this point.
    let latched = bank_at(&mut guidance, 30.0, &corner(Some(next)));
    check!(latched > 0.0);

    // Advanced: the next leg's target, flown into eastward, the corner's line.
    let advanced = ControlInput::Waypoint(WaypointCommand {
        position_m: next,
        velocity_mps: Some(Vec2::new(0.0, 15.0)),
        altitude_m: 30.0,
        cruise_speed_mps: 15.0,
        heading_rad: None,
        next_position_m: Some(Vec2::new(0.0, 100.0)),
    });
    assert_relative_eq!(
        bank_at(&mut guidance, 30.0, &advanced),
        latched,
        epsilon = 1e-5
    );

    // Back to the corner: a new target, the turn dropped, short of 43 m: the line north.
    check!(bank_at(&mut guidance, 30.0, &corner(Some(next))).abs() < 1e-4);
}

/// Past a waypoint with a leg and no next target (the horizon ran out), guidance loiters
/// around it rather than fly the line on, and keeps loitering as the circle brings the
/// vehicle back before it, until the target changes or flight starts over.
#[test]
fn loiters_once_past_the_last_target() {
    let loiter = ControlInput::Waypoint(WaypointCommand {
        position_m: CORNER,
        altitude_m: 30.0,
        cruise_speed_mps: 15.0,
        ..Default::default()
    });
    let circle_at = |north_m: f32| {
        bank_at(
            &mut PlaneGuidance::new(PlaneGuidanceConfig::default()),
            north_m,
            &loiter,
        )
    };
    let mut guidance = PlaneGuidance::new(PlaneGuidanceConfig::default());
    check!(
        bank_at(&mut guidance, 90.0, &corner(None)).abs() < 1e-4,
        "short: the line"
    );
    let past = bank_at(&mut guidance, 110.0, &corner(None));
    assert_relative_eq!(past, circle_at(110.0), epsilon = 1e-5);
    check!(past.abs() > 1e-3, "the loiter turns");
    assert_relative_eq!(
        bank_at(&mut guidance, 90.0, &corner(None)),
        circle_at(90.0),
        epsilon = 1e-5
    );

    type Reset = fn(&mut PlaneGuidance);
    let resets: [(&str, Reset); 3] = [
        ("prime", |g| g.prime(&VehicleState::default())),
        ("sticks", |g| {
            g.guide(
                0.1,
                FlightRegime::Plane,
                &sticks(0.0, 0.0, 0.5),
                &VehicleState::default(),
            );
        }),
        ("new target", |g| {
            bank_at(g, 90.0, &corner(Some(Vec2::new(300.0, 0.0))));
        }),
    ];
    for (name, reset) in resets {
        let mut guidance = PlaneGuidance::new(PlaneGuidanceConfig::default());
        bank_at(&mut guidance, 110.0, &corner(None));
        reset(&mut guidance);
        check!(
            bank_at(&mut guidance, 90.0, &corner(None)).abs() < 1e-4,
            "{name}"
        );
    }
}

/// A turn or loiter never latches from a non-finite position or velocity, and the bank
/// stays within its limit (input policy).
#[test]
fn turns_stay_bounded_on_non_finite_state() {
    let config = PlaneGuidanceConfig::default();
    let next = Some(Vec2::new(100.0, 100.0));
    let positions = [
        crate::Vec3::new(f32::NAN, 0.0, 30.0),
        crate::Vec3::new(f32::INFINITY, 0.0, 30.0),
        crate::Vec3::new(f32::NEG_INFINITY, f32::NAN, 30.0),
    ];
    for position_m in positions {
        for input in [corner(next), corner(None)] {
            let mut guidance = PlaneGuidance::new(config);
            let roll_rad = bank_from(&mut guidance, position_m, &input);
            check!(
                roll_rad.abs() <= config.max_bank_rad,
                "{position_m:?}: {roll_rad}"
            );
            check!(guidance.turn.is_none(), "{position_m:?}");
        }
    }
    for velocity in [f32::NAN, f32::INFINITY] {
        let state = VehicleState {
            position_m: crate::Vec3::new(60.0, 0.0, 30.0),
            velocity_mps: crate::Vec3::new(velocity, 0.0, 0.0),
            airspeed_mps: Some(15.0),
            ..Default::default()
        };
        let mut guidance = PlaneGuidance::new(config);
        let Setpoint::Plane(setpoint) =
            guidance.guide(0.01, FlightRegime::Plane, &corner(next), &state)
        else {
            panic!("waypoints give plane attitudes");
        };
        check!(setpoint.roll_rad.abs() <= config.max_bank_rad, "{velocity}");
    }
}
