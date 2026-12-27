use assert2::check;

use super::*;
use crate::Configurable;
use crate::guidance::copter::CopterGuidanceConfig;
use crate::{
    AbsoluteAttitudeCommand, AltitudeHoldCommand, AttitudeCommand, ControlInput, FlightRegime,
    Guidance, LandCommand, RateCommand, Setpoint, Vec2, Vec3, WaypointCommand,
};

/// `validate` rejects an invalid touchdown, a grounded target share outside `(0, 1]`, and a
/// landing radius, most horizontal speed, or liftoff hold limit that isn't positive and finite.
#[test]
fn config_validation() {
    let good = GroundConfig::default();
    check!(good.validate() == Ok(()));
    let shortest_hold = GroundConfig {
        liftoff_hold_max_s: f32::MIN_POSITIVE,
        ..good
    };
    check!(shortest_hold.validate() == Ok(()));
    let rows = [
        (
            "hold_s",
            GroundConfig {
                touchdown: TouchdownConfig {
                    hold_s: 0.0,
                    ..good.touchdown
                },
                ..good
            },
        ),
        (
            "grounded_target_share",
            GroundConfig {
                grounded_target_share: 0.0,
                ..good
            },
        ),
        (
            "grounded_target_share",
            GroundConfig {
                grounded_target_share: 1.5,
                ..good
            },
        ),
        (
            "landing_radius_m",
            GroundConfig {
                landing_radius_m: 0.0,
                ..good
            },
        ),
        (
            "landing_radius_m",
            GroundConfig {
                landing_radius_m: f32::NAN,
                ..good
            },
        ),
        (
            "max_horizontal_mps",
            GroundConfig {
                max_horizontal_mps: 0.0,
                ..good
            },
        ),
        (
            "max_horizontal_mps",
            GroundConfig {
                max_horizontal_mps: f32::INFINITY,
                ..good
            },
        ),
        (
            "liftoff_hold_max_s",
            GroundConfig {
                liftoff_hold_max_s: 0.0,
                ..good
            },
        ),
        (
            "liftoff_hold_max_s",
            GroundConfig {
                liftoff_hold_max_s: -1.0,
                ..good
            },
        ),
        (
            "liftoff_hold_max_s",
            GroundConfig {
                liftoff_hold_max_s: f32::NAN,
                ..good
            },
        ),
        (
            "liftoff_hold_max_s",
            GroundConfig {
                liftoff_hold_max_s: f32::INFINITY,
                ..good
            },
        ),
    ];
    for (field, config) in rows {
        let error = config.validate().expect_err("invalid");
        check!(error.field == field, "{config:?}");
    }
    let mut guidance = CopterGuidanceConfig::default();
    guidance.ground.grounded_target_share = 0.0;
    let error = guidance.validate().expect_err("invalid");
    check!(error.section == Some("ground"));
}

const DT: f32 = 0.01;

/// Level at `altitude_m`, climbing at `climb_mps` (up positive), facing 0.7 rad.
fn at(altitude_m: f32, climb_mps: f32) -> VehicleState {
    VehicleState {
        position_m: Vec3::new(0.0, 0.0, altitude_m),
        velocity_mps: Vec3::new(0.0, 0.0, climb_mps),
        heading_rad: 0.7,
        ..Default::default()
    }
}

/// Attitude flight at a throttle above idle.
fn flying() -> ControlInput {
    ControlInput::Attitude(AttitudeCommand {
        throttle: 0.5,
        ..Default::default()
    })
}

/// Guidance armed on the ground at 0 m.
fn armed_on_ground() -> CopterGuidance {
    let mut guidance = CopterGuidance::new(CopterGuidanceConfig::default());
    guidance.prime(&at(0.0, 0.0));
    guidance
}

fn guide(guidance: &mut CopterGuidance, input: &ControlInput, state: &VehicleState) -> Setpoint {
    guidance.guide(DT, FlightRegime::Copter, input, state)
}

fn land() -> ControlInput {
    ControlInput::Land(LandCommand::default())
}

fn waypoint_at(altitude_m: f32) -> ControlInput {
    ControlInput::Waypoint(WaypointCommand {
        altitude_m,
        ..Default::default()
    })
}

/// Flies `input` with the vehicle held at `state` for up to `seconds`, returning how long it
/// took to idle, if it did.
fn seconds_to_idle(
    guidance: &mut CopterGuidance,
    input: &ControlInput,
    state: &VehicleState,
    seconds: f32,
) -> Option<f32> {
    (1..=(seconds / DT) as usize)
        .find(|_| guide(guidance, input, state).idle())
        .map(|tick| tick as f32 * DT)
}

/// A land, or a descent toward a waypoint below the ground, that the ground stops idles there
/// at zero thrust once the target has run a quarter of the leash below and the vehicle held
/// still for the touchdown hold, wherever the ground is: over where guidance was primed, or on
/// a roof 20 m above it. The altitude target and loop clear, and guidance reports landed.
#[test]
fn a_descent_the_ground_stops_lands_it() {
    // (case, input, ground altitude)
    let cases = [
        ("land", land(), 0.0),
        ("waypoint below the ground", waypoint_at(-5.0), 0.0),
        ("land on a roof", land(), 20.0),
    ];
    for (case, input, ground_m) in cases {
        let mut guidance = armed_on_ground();
        // Flying just over the ground: not landed on entry.
        guide(&mut guidance, &flying(), &at(ground_m, 0.0));
        guide(&mut guidance, &input, &at(ground_m, 0.0));
        check!(guidance.landed() == Some(false), "{case}");
        let idle_s = seconds_to_idle(&mut guidance, &input, &at(ground_m, 0.0), 5.0);
        // The target sinks to a quarter of the 1 m leash below, then the 1 s hold.
        check!(
            idle_s.is_some_and(|s| s > 1.0 && s < 2.5),
            "{case}: {idle_s:?}"
        );
        let setpoint = guide(&mut guidance, &input, &at(ground_m, 0.0));
        check!(setpoint.idle() && setpoint.thrust() == 0.0, "{case}");
        check!(guidance.landed() == Some(true), "{case}");
        check!(guidance.altitude == AltitudeController::default(), "{case}");
    }
}

/// A vehicle not following a descending target, but crossing at
/// [`max_horizontal_mps`](GroundConfig::max_horizontal_mps) (1.5 m/s) or faster, is flying,
/// not held up by the ground: at full tilt on a fast leg down to a low waypoint, it sinks
/// slower than `stopped_mps` with its target well below. Slower, or with the speed across
/// unknown (an estimator without GPS), it lands as before (#720).
#[test]
fn a_vehicle_crossing_fast_never_lands() {
    // (speed north m/s, idles)
    let rows = [
        (0.0, true),
        (1.4, true),
        (f32::NAN, true),
        (1.5, false),
        (12.5, false),
    ];
    for (north_mps, idles) in rows {
        let mut guidance = armed_on_ground();
        let input = waypoint_at(-5.0);
        let state = VehicleState {
            velocity_mps: Vec3::new(north_mps, 0.0, 0.0),
            ..at(0.66, 0.0)
        };
        // Flying low: not landed on entry.
        guide(&mut guidance, &flying(), &state);
        let idle_s = seconds_to_idle(&mut guidance, &input, &state, 5.0);
        check!(idle_s.is_some() == idles, "{north_mps} m/s: {idle_s:?}");
        check!(guidance.landed() == Some(idles), "{north_mps} m/s");
    }
}

/// The horizontal speed gates only the touchdown hold's start: a vehicle that began it slow,
/// then slides past [`max_horizontal_mps`](GroundConfig::max_horizontal_mps) along the ground
/// in wind, still idles once the hold runs out (#720).
#[test]
fn a_touchdown_begun_slow_idles_while_sliding() {
    let mut guidance = armed_on_ground();
    let input = waypoint_at(-5.0);
    guide(&mut guidance, &flying(), &at(0.0, 0.0));
    // Until the target runs a quarter of the leash below and the hold starts, at rest.
    let hold_started_s = (1..=(5.0 / DT) as usize)
        .find(|_| {
            guide(&mut guidance, &input, &at(0.0, 0.0));
            guidance.ground.grounded_s > 0.0
        })
        .map(|tick| tick as f32 * DT);
    check!(hold_started_s.is_some());
    let sliding = VehicleState {
        velocity_mps: Vec3::new(0.0, 3.5, 0.0),
        ..at(0.0, 0.0)
    };
    // The rest of the 1 s hold, sliding at 3.5 m/s.
    let idle_s = seconds_to_idle(&mut guidance, &input, &sliding, 2.0);
    check!(idle_s.is_some_and(|s| s < 1.1), "{idle_s:?}");
}

/// A level target below the vehicle (a waypoint it overshot, sinking back slower than
/// `stopped_mps` while something else holds it up) never reads a touchdown: only a descending
/// target does. Neither does any target while a VTOL flies outside hover, its wing able to
/// hold it up.
#[test]
fn a_level_target_or_flight_outside_hover_never_lands() {
    // (case, input, outside hover)
    let cases = [
        ("level target 0.5 m below", waypoint_at(2.5), false),
        ("land outside hover", land(), true),
    ];
    for (case, input, outside_hover) in cases {
        let mut guidance = armed_on_ground();
        guidance.set_outside_hover(outside_hover);
        // Arrived at 2.5 m, then held 0.5 m over it.
        guide(&mut guidance, &flying(), &at(2.5, 0.0));
        for _ in 0..(5.0 / DT) as usize {
            guide(&mut guidance, &input, &at(2.5, 0.0));
        }
        let idle_s = seconds_to_idle(&mut guidance, &input, &at(3.0, -0.05), 5.0);
        check!(idle_s.is_none(), "{case}: {idle_s:?}");
        check!(guidance.landed() == Some(false), "{case}");
    }
}

/// Armed on the ground, a waypoint below a quarter of the leash above it idles at zero thrust;
/// one higher lifts off, flying, and guidance reads landed until the vehicle climbs off.
#[test]
fn a_waypoint_from_the_ground_idles_or_lifts_off() {
    // (case, waypoint altitude, idle)
    let cases = [
        ("on the ground", 0.0, true),
        ("below", -1.0, true),
        ("just above", 0.005, true),
        ("within the margin", 0.24, true),
        ("on the margin: aimed at the ground", 0.25, true),
        ("past the margin", 0.26, false),
        ("above", 3.0, false),
    ];
    for (case, altitude_m, idle) in cases {
        let mut guidance = armed_on_ground();
        let setpoint = guide(&mut guidance, &waypoint_at(altitude_m), &at(0.0, 0.0));
        check!(setpoint.idle() == idle, "{case}");
        check!((setpoint.thrust() == 0.0) == idle, "{case}");
        check!(guidance.landed() == Some(true), "{case}");
    }
    // Read 0.125 m over the known ground, a waypoint just the margin above that: idles.
    let mut guidance = armed_on_ground();
    let setpoint = guide(&mut guidance, &waypoint_at(0.375), &at(0.125, 0.0));
    check!(setpoint.idle(), "the margin over the vehicle");

    let mut guidance = armed_on_ground();
    guide(&mut guidance, &waypoint_at(3.0), &at(0.0, 0.0));
    guide(&mut guidance, &waypoint_at(3.0), &at(0.01, 0.3));
    check!(guidance.landed() == Some(false), "climbed off");

    // A waypoint at the ground's height, the altitude estimate noisy by ±2 cm: idle every tick.
    let mut guidance = armed_on_ground();
    for tick in 0..500 {
        let noise_m = if tick % 2 == 0 { 0.02 } else { -0.02 };
        let setpoint = guide(&mut guidance, &waypoint_at(0.0), &at(noise_m, 0.0));
        check!(setpoint.idle() && setpoint.thrust() == 0.0, "tick {tick}");
    }
}

/// Where the ground was last known before a waypoint descent.
#[derive(Clone, Copy, Debug)]
enum Known {
    /// Where guidance was primed: 0 m.
    Primed,
    /// A roof at this altitude, landed on by a land.
    LandedRoof(f32),
    /// A platform at this altitude, within `airborne_height_m` of the primed ground, idled on
    /// in attitude flight and then entered landed.
    EnteredLanded(f32),
}

/// Flies guidance armed on the ground at 0 m to where `known` says, then over the waypoint.
fn known_ground(known: Known) -> CopterGuidance {
    let mut guidance = armed_on_ground();
    match known {
        Known::Primed => {}
        Known::LandedRoof(roof_m) => {
            guide(&mut guidance, &flying(), &at(roof_m, 0.0));
            seconds_to_idle(&mut guidance, &land(), &at(roof_m, 0.0), 5.0);
            check!(guidance.landed() == Some(true));
        }
        Known::EnteredLanded(platform_m) => {
            let idle_throttle = ControlInput::Attitude(AttitudeCommand::default());
            guide(&mut guidance, &idle_throttle, &at(platform_m, 0.0));
            guide(
                &mut guidance,
                &waypoint_at(platform_m),
                &at(platform_m, 0.0),
            );
            check!(guidance.landed() == Some(true));
        }
    }
    guidance
}

/// A waypoint descent from the air to within a quarter of the leash of the known ground (where
/// guidance was primed on the ground, or last read landed) lands on it once within the landing
/// radius across: the target aims half a leash below the ground, so the ground stops a
/// still-descending target and it idles. Further out it holds the margin over the ground. A
/// waypoint past the margin, or over ground lower than the known one, hovers and never idles,
/// its target no deeper than the aim; one further below the ground flies as given (#717).
#[test]
fn a_waypoint_at_the_known_grounds_height_lands_from_the_air() {
    // (case, known ground, waypoint altitude, m across, vehicle held at, idles, lowest target)
    let cases = [
        (
            "at the primed ground",
            Known::Primed,
            0.0,
            0.0,
            0.0,
            true,
            None,
        ),
        (
            "within the margin",
            Known::Primed,
            0.25,
            0.0,
            0.0,
            true,
            None,
        ),
        (
            "within the radius",
            Known::Primed,
            0.0,
            0.9,
            0.0,
            true,
            None,
        ),
        (
            "past the margin",
            Known::Primed,
            0.26,
            0.0,
            0.26,
            false,
            Some(0.26),
        ),
        (
            "past the radius",
            Known::Primed,
            0.0,
            1.1,
            0.25,
            false,
            Some(0.25),
        ),
        (
            "unknown distance",
            Known::Primed,
            0.0,
            f32::NAN,
            0.25,
            false,
            Some(0.25),
        ),
        (
            "over lower ground",
            Known::Primed,
            0.0,
            0.0,
            -0.5,
            false,
            Some(-0.5),
        ),
        (
            "further below the ground",
            Known::Primed,
            -3.0,
            0.0,
            -3.0,
            false,
            Some(-3.0),
        ),
        (
            "on a roof it landed on",
            Known::LandedRoof(20.0),
            20.0,
            0.0,
            20.0,
            true,
            None,
        ),
        (
            "on a platform it entered landed on",
            Known::EnteredLanded(0.8),
            0.8,
            0.0,
            0.8,
            true,
            None,
        ),
    ];
    for (case, known, waypoint_m, across_m, held_m, idles, lowest_m) in cases {
        let mut guidance = known_ground(known);
        // Lifted off and flown 3 m over the waypoint.
        guide(&mut guidance, &flying(), &at(held_m + 3.0, 0.0));
        let input = ControlInput::Waypoint(WaypointCommand {
            position_m: Vec2::new(across_m, 0.0),
            altitude_m: waypoint_m,
            ..Default::default()
        });
        for _ in 0..(3.0 / DT) as usize {
            guide(&mut guidance, &input, &at(held_m + 3.0, -1.0));
        }
        let idle_s = seconds_to_idle(&mut guidance, &input, &at(held_m, 0.0), 10.0);
        check!(idle_s.is_some() == idles, "{case}: {idle_s:?}");
        if let Some(lowest_m) = lowest_m {
            let target_m = guidance.altitude_target_m.unwrap_or(f32::NAN);
            check!(target_m >= lowest_m - 1e-4, "{case}: {target_m}");
        }
    }
    // A NaN waypoint passes through unaimed.
    let aim = armed_on_ground().aim_waypoint(f32::NAN, Vec2::zeros(), Vec3::zeros());
    check!(aim.altitude_m.is_nan());
}

/// A landing on a waypoint at the ground's height, once begun, keeps landing past the landing
/// radius: a descent that drifts out of it still idles, and a vehicle idling outside it stays
/// idle with its altitude reading under the ground, rather than reading the crossing height as
/// a climb, as it does for any waypoint at the ground's height once landed. A landing holds
/// only for its waypoint: switched to a distant one before touchdown, or with the target left
/// low by a waypoint below the ground, the vehicle crosses to the next one (#717).
#[test]
fn a_begun_landing_holds_past_the_landing_radius() {
    let waypoint = waypoint_at(0.0);
    // Descended over the waypoint until the target is below the crossing height, then drifted
    // 1.2 m across.
    let mut guidance = armed_on_ground();
    guide(&mut guidance, &flying(), &at(3.0, 0.0));
    for _ in 0..(5.0 / DT) as usize {
        guide(&mut guidance, &waypoint, &at(0.3, -0.5));
    }
    let drifted = VehicleState {
        position_m: Vec3::new(1.2, 0.0, 0.0),
        ..at(0.0, 0.0)
    };
    let idle_s = seconds_to_idle(&mut guidance, &waypoint, &drifted, 5.0);
    check!(idle_s.is_some(), "drifted descent: {idle_s:?}");

    // Idling 1.2 m across, the altitude reading noisy under and over the ground.
    let readings_m = [0.0, -0.005, -0.02, 0.02];
    for (tick, reading_m) in readings_m.iter().cycle().take(400).enumerate() {
        let state = VehicleState {
            position_m: Vec3::new(1.2, 0.0, *reading_m),
            ..at(0.0, 0.0)
        };
        let setpoint = guide(&mut guidance, &waypoint, &state);
        check!(setpoint.idle(), "tick {tick} at {reading_m} m");
    }
    // Landed, a waypoint at the ground's height 20 m away idles it too, its altitude low.
    let distant = ControlInput::Waypoint(WaypointCommand {
        position_m: Vec2::new(20.0, 0.0),
        ..Default::default()
    });
    let low = VehicleState {
        position_m: Vec3::new(1.2, 0.0, -0.005),
        ..at(0.0, 0.0)
    };
    for tick in 0..100 {
        check!(
            guide(&mut guidance, &distant, &low).idle(),
            "distant, tick {tick}"
        );
    }

    // Sinking toward a waypoint 3 m below the ground until the target is under the crossing
    // height, then on to one at the ground's height 20 m away.
    let mut guidance = armed_on_ground();
    guide(&mut guidance, &flying(), &at(3.0, 0.0));
    for _ in 0..(5.0 / DT) as usize {
        guide(&mut guidance, &waypoint_at(-3.0), &at(0.6, -0.5));
    }
    check!(guidance.altitude_target_m.is_some_and(|t| t < 0.25));
    let far = Vec2::new(20.0, 0.0);
    let aim = guidance.aim_waypoint(0.0, far, Vec3::zeros());
    check!(aim.altitude_m == 0.25 && aim.max_descent_mps == guidance.config.max_descent_mps);

    // A landing begun on one waypoint, still in the air, then another at the ground's height
    // 20 m away: it crosses to the new one.
    let mut guidance = armed_on_ground();
    guide(&mut guidance, &flying(), &at(3.0, 0.0));
    let here = guidance.aim_waypoint(0.0, Vec2::zeros(), Vec3::zeros());
    check!(here.max_descent_mps == guidance.config.land_speed_mps);
    let aim = guidance.aim_waypoint(0.0, far, Vec3::zeros());
    check!(aim.altitude_m == 0.25, "moved waypoint: {aim:?}");
}

/// Landing on a waypoint at the ground's height, the target descends no faster than the land
/// speed; crossing to it, or flying to any other waypoint (above or below the ground's
/// height), at the descent limit (#717).
#[test]
fn a_waypoint_landing_descends_at_the_land_speed() {
    let config = CopterGuidanceConfig::default();
    // (case, waypoint altitude, m across, fastest descent)
    let cases = [
        ("landing", 0.0, 0.0, config.land_speed_mps),
        ("crossing", 0.0, 5.0, config.max_descent_mps),
        ("past the margin", 0.26, 0.0, config.max_descent_mps),
        (
            "below the ground's height",
            -0.26,
            0.0,
            config.max_descent_mps,
        ),
    ];
    for (case, waypoint_m, across_m, max_mps) in cases {
        let aim =
            armed_on_ground().aim_waypoint(waypoint_m, Vec2::new(across_m, 0.0), Vec3::zeros());
        check!(aim.max_descent_mps == max_mps, "{case}");
    }
}

/// A crossing to a waypoint at the ground's height descends along the straight line from where
/// its leg began to the crossing height over the waypoint, by how far along the leg the vehicle
/// has come; never below the crossing height, and not with no position (#726).
#[test]
fn a_crossing_descends_along_its_leg() {
    let crossing_m = 0.25;
    // (case, leg start (north, up), vehicle north, expected aim)
    let cases = [
        ("at the start", (0.0, 3.0), 0.0, 3.0),
        (
            "halfway",
            (0.0, 3.0),
            10.0,
            crossing_m + (3.0 - crossing_m) * 0.5,
        ),
        ("behind the start", (0.0, 3.0), -5.0, 3.0),
        (
            "past the radius",
            (0.0, 3.0),
            18.9,
            crossing_m + (3.0 - crossing_m) * 0.055,
        ),
        ("started low", (0.0, 0.1), 10.0, crossing_m),
        ("no position", (0.0, 3.0), f32::NAN, crossing_m),
    ];
    let far = Vec2::new(20.0, 0.0);
    for (case, (from_north_m, from_up_m), north_m, aim_m) in cases {
        let mut guidance = armed_on_ground();
        guidance.aim_waypoint(0.0, far, Vec3::new(from_north_m, 0.0, from_up_m));
        let aim = guidance.aim_waypoint(0.0, far, Vec3::new(north_m, 0.0, 1.0));
        check!(
            (aim.altitude_m - aim_m).abs() < 1e-4,
            "{case}: {} m, expected {aim_m} m",
            aim.altitude_m
        );
        check!(
            aim.max_descent_mps == guidance.config.max_descent_mps,
            "{case}"
        );
    }

    // A non-finite position starts no leg; the first finite one does.
    let mut guidance = armed_on_ground();
    guidance.aim_waypoint(0.0, far, Vec3::new(f32::NAN, 0.0, 3.0));
    guidance.aim_waypoint(0.0, far, Vec3::new(0.0, 0.0, 2.0));
    let aim = guidance.aim_waypoint(0.0, far, Vec3::new(10.0, 0.0, 1.0));
    check!((aim.altitude_m - (crossing_m + (2.0 - crossing_m) * 0.5)).abs() < 1e-4);

    // A new waypoint starts a new leg from the vehicle, as does flying another flight between:
    // attitude flight, which reads no ground, or a land or altitude hold, which carry the ground
    // reading over.
    let state = |north_m: f32, up_m: f32| VehicleState {
        position_m: Vec3::new(north_m, 0.0, up_m),
        ..at(0.0, 0.0)
    };
    let to = |north_m: f32| {
        ControlInput::Waypoint(WaypointCommand {
            position_m: Vec2::new(north_m, 0.0),
            ..Default::default()
        })
    };
    let mut guidance = armed_on_ground();
    guide(&mut guidance, &flying(), &state(0.0, 3.0));
    guide(&mut guidance, &to(20.0), &state(0.0, 3.0));
    guide(&mut guidance, &to(40.0), &state(10.0, 2.0));
    let aim = guidance.aim_waypoint(0.0, Vec2::new(40.0, 0.0), Vec3::new(25.0, 0.0, 1.0));
    check!((aim.altitude_m - (crossing_m + (2.0 - crossing_m) * 0.5)).abs() < 1e-4);
    let land_there = ControlInput::Land(LandCommand {
        position_m: Vec2::new(40.0, 0.0),
    });
    let hold = ControlInput::AltitudeHold(AltitudeHoldCommand::default());
    for (case, between) in [
        ("attitude", flying()),
        ("land", land_there),
        ("altitude hold", hold),
    ] {
        let mut guidance = armed_on_ground();
        guide(&mut guidance, &flying(), &state(0.0, 3.0));
        guide(&mut guidance, &to(40.0), &state(10.0, 2.0));
        guide(&mut guidance, &between, &state(25.0, 1.0));
        guide(&mut guidance, &to(40.0), &state(30.0, 1.5));
        let aim = guidance.aim_waypoint(0.0, Vec2::new(40.0, 0.0), Vec3::new(30.0, 0.0, 1.0));
        check!((aim.altitude_m - 1.5).abs() < 1e-4, "{case}: {aim:?}");
    }
}

/// The ground reading carries among altitude-hold, waypoint, and land flight, as the altitude
/// target does: landed on the stick, a land idles at once. Attitude flight reads no ground, and
/// leaving for it forgets the reading.
#[test]
fn the_ground_reading_carries_among_flights_that_read_it() {
    let mut guidance = armed_on_ground();
    let stick_down = ControlInput::AltitudeHold(AltitudeHoldCommand {
        climb: -1.0,
        ..Default::default()
    });
    check!(guide(&mut guidance, &stick_down, &at(0.0, 0.0)).idle());
    check!(guidance.landed() == Some(true));
    check!(guide(&mut guidance, &land(), &at(0.0, 0.0)).idle());

    let attitude = ControlInput::Attitude(AttitudeCommand {
        throttle: 0.5,
        ..Default::default()
    });
    guide(&mut guidance, &attitude, &at(0.0, 0.0));
    check!(guidance.landed() == None);
}

/// An idle setpoint's heading follows the vehicle's, whatever the flight's heading target was:
/// a yaw stick, or a heading held through a land (#443).
#[test]
fn an_idle_heading_follows_the_vehicle() {
    let yawing_down = ControlInput::AltitudeHold(AltitudeHoldCommand {
        climb: -1.0,
        yaw: 1.0,
        ..Default::default()
    });
    let idle_stick = ControlInput::Attitude(AttitudeCommand {
        yaw: 1.0,
        ..Default::default()
    });
    for input in [yawing_down, idle_stick, land()] {
        let mut guidance = armed_on_ground();
        let turned = VehicleState {
            heading_rad: -2.0,
            ..at(0.0, 0.0)
        };
        let Setpoint::Attitude(setpoint) = guide(&mut guidance, &input, &turned) else {
            unreachable!("attitude setpoints");
        };
        check!(setpoint.idle, "{input:?}");
        check!(setpoint.heading_rad == -2.0, "{input:?}");
    }
}

/// How a climb from the ground marks its setpoints, tick by tick.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Liftoff {
    idle: bool,
    lifting_off: bool,
    /// The setpoint's heading, in rad.
    heading_rad: f32,
    /// Whether guidance still reads the vehicle landed.
    landed: Option<bool>,
}

/// Guidance armed on the ground at 0 m facing 0.7 rad, its liftoff hold `hold`, flying `input`
/// for a tick at rest there, turned to −2 rad, then a tick from the vehicle `state`.
fn liftoff_tick(hold: bool, input: &ControlInput, state: &VehicleState) -> Liftoff {
    let mut config = CopterGuidanceConfig::default();
    config.ground.liftoff_hold = hold;
    let mut guidance = CopterGuidance::new(config);
    guidance.prime(&at(0.0, 0.0));
    let resting = VehicleState {
        heading_rad: -2.0,
        ..at(0.0, 0.0)
    };
    guide(&mut guidance, input, &resting);
    let Setpoint::Attitude(setpoint) = guide(&mut guidance, input, state) else {
        unreachable!("attitude setpoints");
    };
    Liftoff {
        idle: setpoint.idle,
        lifting_off: setpoint.lifting_off,
        heading_rad: setpoint.heading_rad,
        landed: guidance.landed(),
    }
}

/// A climb asked of a landed vehicle marks its setpoint lifting off, not idle, with the hold on,
/// until the vehicle reads airborne (#985): the heading target follows the vehicle meanwhile, a
/// waypoint's or a yaw stick's alike, and on the target for an unknown heading. Off, the
/// setpoint flies the heading target. An unknown climb doesn't lift it off, so the mark stays; an unknown height idles, and idle and land
/// never carry the mark.
#[test]
fn a_liftoff_is_marked_until_airborne() {
    let climb_stick = ControlInput::AltitudeHold(AltitudeHoldCommand {
        climb: 1.0,
        yaw: 1.0,
        ..Default::default()
    });
    let turned = |altitude_m: f32, climb_mps: f32| VehicleState {
        heading_rad: -2.0,
        ..at(altitude_m, climb_mps)
    };
    let lifting = Liftoff {
        idle: false,
        lifting_off: true,
        heading_rad: -2.0,
        landed: Some(true),
    };
    let airborne = Liftoff {
        lifting_off: false,
        landed: Some(false),
        ..lifting
    };
    // (case, hold, input, state, expected; a heading of NaN: anything but the vehicle's)
    let rows = [
        (
            "waypoint",
            true,
            waypoint_at(3.0),
            turned(0.0, 0.0),
            lifting,
        ),
        ("climb stick", true, climb_stick, turned(0.0, 0.0), lifting),
        (
            "rising, under the airborne climb",
            true,
            waypoint_at(3.0),
            turned(0.1, 0.2),
            lifting,
        ),
        (
            "past the airborne climb",
            true,
            waypoint_at(3.0),
            turned(0.0, 0.21),
            airborne,
        ),
        (
            "past the ground margin",
            true,
            waypoint_at(3.0),
            turned(0.26, 0.0),
            airborne,
        ),
        (
            "NaN climb",
            true,
            waypoint_at(3.0),
            turned(0.0, f32::NAN),
            lifting,
        ),
        (
            "+inf climb",
            true,
            waypoint_at(3.0),
            turned(0.0, f32::INFINITY),
            airborne,
        ),
        (
            "-inf climb",
            true,
            waypoint_at(3.0),
            turned(0.0, f32::NEG_INFINITY),
            lifting,
        ),
        (
            "NaN height: idles",
            true,
            waypoint_at(3.0),
            turned(f32::NAN, 0.0),
            Liftoff {
                idle: true,
                lifting_off: false,
                ..lifting
            },
        ),
        (
            "+inf height",
            true,
            climb_stick,
            turned(f32::INFINITY, 0.0),
            airborne,
        ),
        (
            "NaN heading: flies the target",
            true,
            waypoint_at(3.0),
            VehicleState {
                heading_rad: f32::NAN,
                ..at(0.0, 0.0)
            },
            Liftoff {
                heading_rad: 0.7,
                ..lifting
            },
        ),
        (
            "+inf heading: flies the target",
            true,
            waypoint_at(3.0),
            VehicleState {
                heading_rad: f32::INFINITY,
                ..at(0.0, 0.0)
            },
            Liftoff {
                heading_rad: 0.7,
                ..lifting
            },
        ),
        (
            "hold off: flies the target",
            false,
            waypoint_at(3.0),
            turned(0.0, 0.0),
            Liftoff {
                lifting_off: false,
                heading_rad: f32::NAN,
                ..lifting
            },
        ),
        (
            "idle",
            true,
            waypoint_at(0.0),
            turned(0.0, 0.0),
            Liftoff {
                idle: true,
                lifting_off: false,
                ..lifting
            },
        ),
        (
            "land",
            true,
            land(),
            turned(0.0, 0.0),
            Liftoff {
                idle: true,
                lifting_off: false,
                ..lifting
            },
        ),
    ];
    for (case, hold, input, state, expected) in rows {
        let got = liftoff_tick(hold, &input, &state);
        check!(got.idle == expected.idle, "{case}: {got:?}");
        check!(got.lifting_off == expected.lifting_off, "{case}: {got:?}");
        check!(got.landed == expected.landed, "{case}: {got:?}");
        if expected.heading_rad.is_nan() {
            check!(got.heading_rad != state.heading_rad, "{case}: {got:?}");
        } else if expected.lifting_off || expected.idle {
            check!(
                (got.heading_rad - expected.heading_rad).abs() < 1e-6,
                "{case}: {got:?}"
            );
        }
    }
}

/// Lifting off holds the mark tick after tick, the setpoint's heading on the vehicle as it
/// turns, and drops it on the first tick airborne. The setpoint's heading then starts where the
/// vehicle is, not on the heading target it armed with (no step for the heading loop), and eases
/// back onto the target: no faster than
/// [`heading_rate_radps`](CopterGuidanceConfig::heading_rate_radps), its rate changing by no more
/// than [`waypoint_yaw_accel_radps2`](CopterGuidanceConfig::waypoint_yaw_accel_radps2) per
/// second, landing on it. A turn the ground let the vehicle make is turned back.
#[test]
fn a_liftoff_eases_its_heading_back_to_the_target_once_airborne() {
    // The vehicle here never turns: a yield would end the ease (see below).
    let config = CopterGuidanceConfig {
        heading_yield_s: 0.0,
        ..Default::default()
    };
    let mut guidance = CopterGuidance::new(config);
    guidance.prime(&at(0.0, 0.0));
    let climb = waypoint_at(3.0);
    for tick in 0..50 {
        // Turned from 0.7 rad to 1.5 rad by the last tick on the ground.
        let heading_rad = 0.7 + 0.8 * tick as f32 / 49.0;
        let state = VehicleState {
            heading_rad,
            ..at(0.0, 0.0)
        };
        let Setpoint::Attitude(setpoint) = guide(&mut guidance, &climb, &state) else {
            unreachable!("attitude setpoints");
        };
        check!(setpoint.lifting_off, "tick {tick}");
        check!(
            (setpoint.heading_rad - heading_rad).abs() < 1e-6,
            "tick {tick}: {setpoint:?}"
        );
    }
    let off = VehicleState {
        heading_rad: 1.5,
        ..at(0.3, 0.5)
    };
    // The most a tick's turn moves from rest, with a margin for rounding.
    let first_step_rad = config.waypoint_yaw_accel_radps2 * DT * DT + 1e-5;
    let mut last_rad = 1.5;
    let mut last_step_rad = 0.0;
    let mut on_target_s = None;
    for tick in 0..400 {
        let Setpoint::Attitude(setpoint) = guide(&mut guidance, &climb, &off) else {
            unreachable!("attitude setpoints");
        };
        check!(!setpoint.lifting_off, "tick {tick}");
        let step_rad = last_rad - setpoint.heading_rad;
        if tick == 0 {
            check!(step_rad.abs() <= first_step_rad, "a step: {setpoint:?}");
        }
        check!(step_rad >= 0.0, "tick {tick}: turns toward the target");
        check!(
            step_rad <= config.heading_rate_radps * DT + 1e-5,
            "tick {tick}"
        );
        // The last step lands on the target, a fraction of a tick's turn.
        let rate_change_rad = (step_rad - last_step_rad).abs();
        check!(
            (setpoint.heading_rad - 0.7).abs() < 1e-6
                || rate_change_rad <= config.waypoint_yaw_accel_radps2 * DT * DT + 1e-5,
            "tick {tick}"
        );
        if on_target_s.is_none() && (setpoint.heading_rad - 0.7).abs() < 1e-6 {
            on_target_s = Some(tick as f32 * DT);
        }
        (last_rad, last_step_rad) = (setpoint.heading_rad, step_rad);
    }
    check!(guidance.landed() == Some(false));
    // 0.8 rad, accelerating and braking at 40°/s² without reaching 60°/s: 2·√(0.8/0.698) s.
    let triangle_s = 2.0 * libm::sqrtf(0.8 / config.waypoint_yaw_accel_radps2);
    let on_target_s = on_target_s.expect("on the target");
    check!(on_target_s < triangle_s + 0.1);
    check!((last_rad - 0.7).abs() < 1e-6);
}

/// With no yaw acceleration set, the liftoff's heading offset closes at
/// [`heading_rate_radps`](CopterGuidanceConfig::heading_rate_radps) from the first tick
/// airborne. Rate sticks or an absolute attitude forget it, the heading theirs; a leg that
/// yields its heading forgets it too, the setpoint already on the vehicle, without a step.
#[test]
fn a_liftoffs_heading_offset_closes_at_the_heading_rate_or_is_forgotten() {
    let off = VehicleState {
        heading_rad: 1.5,
        ..at(0.3, 0.5)
    };
    let rising = VehicleState {
        heading_rad: 1.5,
        ..at(0.0, 0.0)
    };
    // Lifted off facing 1.5 rad, 0.8 rad right of the 0.7 rad target.
    let lift_off = |config: CopterGuidanceConfig| {
        let mut guidance = CopterGuidance::new(config);
        guidance.prime(&at(0.0, 0.0));
        guide(&mut guidance, &waypoint_at(3.0), &rising);
        guidance
    };
    let heading_of = |setpoint: Setpoint| match setpoint {
        Setpoint::Attitude(attitude) => attitude.heading_rad,
        _ => f32::NAN,
    };

    let config = CopterGuidanceConfig {
        waypoint_yaw_accel_radps2: 0.0,
        ..Default::default()
    };
    let mut guidance = lift_off(config);
    let first_rad = heading_of(guide(&mut guidance, &waypoint_at(3.0), &off));
    let step_rad = config.heading_rate_radps * DT;
    check!((first_rad - (1.5 - step_rad)).abs() < 1e-5, "{first_rad}");

    // (case, the input after the liftoff, the heading-hold target it leaves)
    let rows = [
        (
            "rate sticks",
            ControlInput::Rate(RateCommand {
                throttle: 0.5,
                ..Default::default()
            }),
            1.5,
        ),
        (
            "absolute attitude",
            ControlInput::AbsoluteAttitude(AbsoluteAttitudeCommand {
                heading_rad: 0.2,
                thrust: 0.5,
                ..Default::default()
            }),
            0.2,
        ),
    ];
    for (case, input, target_rad) in rows {
        let mut guidance = lift_off(CopterGuidanceConfig::default());
        let flown_rad = heading_of(guide(&mut guidance, &input, &off));
        if matches!(input, ControlInput::AbsoluteAttitude(_)) {
            check!((flown_rad - target_rad).abs() < 1e-6, "{case}");
        }
        let heading_rad = heading_of(guide(&mut guidance, &waypoint_at(3.0), &off));
        check!(
            (heading_rad - target_rad).abs() < 1e-5,
            "{case}: {heading_rad}"
        );
    }

    let config = CopterGuidanceConfig {
        heading_yield_s: 0.05,
        ..Default::default()
    };
    let mut guidance = lift_off(config);
    let mut last_rad = 1.5;
    for tick in 0..20 {
        let heading_rad = heading_of(guide(&mut guidance, &waypoint_at(3.0), &off));
        check!(
            (heading_rad - last_rad).abs() < 0.01,
            "tick {tick}: {heading_rad}"
        );
        last_rad = heading_rad;
    }
    check!((last_rad - 1.5).abs() < 1e-6, "yielded to the vehicle");
}

/// A liftoff holds for [`liftoff_hold_max_s`](GroundConfig::liftoff_hold_max_s) at most: a
/// vehicle still rising under the airborne climb after that flies on unmarked, guidance still
/// reading it lifting off (landed), the setpoint easing back to the heading target. An idle
/// starts the count again.
#[test]
fn a_liftoff_holds_for_at_most_its_time_limit() {
    // (case, limit s, ticks marked)
    let rows = [
        ("0.355 s", 0.355, 35),
        ("under a tick", 0.005, 0),
        ("1.005 s", 1.005, 100),
    ];
    let rising = VehicleState {
        heading_rad: 1.5,
        ..at(0.1, 0.1)
    };
    for (case, max_s, marked) in rows {
        let mut config = CopterGuidanceConfig::default();
        config.ground.liftoff_hold_max_s = max_s;
        let mut guidance = CopterGuidance::new(config);
        guidance.prime(&at(0.0, 0.0));
        let mut lifting = 0;
        for _ in 0..marked + 20 {
            let Setpoint::Attitude(setpoint) = guide(&mut guidance, &waypoint_at(3.0), &rising)
            else {
                unreachable!("attitude setpoints");
            };
            lifting += usize::from(setpoint.lifting_off);
            check!(guidance.landed() == Some(true), "{case}");
        }
        check!(lifting == marked, "{case}");

        check!(
            idles_within(&mut guidance, &waypoint_at(0.0), &at(0.0, 0.0)),
            "{case}: idles"
        );
        let Setpoint::Attitude(setpoint) = guide(&mut guidance, &waypoint_at(3.0), &rising) else {
            unreachable!("attitude setpoints");
        };
        check!(
            setpoint.lifting_off == (marked > 0),
            "{case}: counts again after an idle"
        );
    }
}

/// Whether guidance reaches ground idle on `input` from `state` within 10 s, so a mutant that
/// never idles fails the test instead of hanging it.
fn idles_within(guidance: &mut CopterGuidance, input: &ControlInput, state: &VehicleState) -> bool {
    const IDLE_TICKS: usize = (10.0 / DT) as usize;
    (0..IDLE_TICKS).any(|_| guide(guidance, input, state).idle())
}

/// A liftoff leaves nothing of its heading behind: the heading target doesn't move while the
/// liftoff flies the vehicle's heading (a yaw stick's turn waits), and an idle, a prime, or an
/// unknown heading mid-liftoff forgets the vehicle's offset off the target, so later flight
/// doesn't ease a stale one in.
#[test]
fn a_liftoff_leaves_no_heading_behind() {
    let facing = |heading_rad: f32, altitude_m: f32, climb_mps: f32| VehicleState {
        heading_rad,
        ..at(altitude_m, climb_mps)
    };
    let heading_of = |setpoint: Setpoint| match setpoint {
        Setpoint::Attitude(attitude) => attitude.heading_rad,
        _ => f32::NAN,
    };
    let sticks = ControlInput::Attitude(AttitudeCommand {
        throttle: 0.5,
        ..Default::default()
    });
    let climb = |yaw: f32| {
        ControlInput::AltitudeHold(AltitudeHoldCommand {
            climb: 1.0,
            yaw,
            ..Default::default()
        })
    };

    // A yaw stick held through the liftoff: the target stays at 0.7 rad, so once airborne,
    // the stick released and any ease done, the setpoint is back on it.
    let mut guidance = armed_on_ground();
    for _ in 0..20 {
        guide(&mut guidance, &climb(1.0), &facing(0.7, 0.0, 0.0));
    }
    let mut heading_rad = f32::NAN;
    for _ in 0..300 {
        heading_rad = heading_of(guide(&mut guidance, &climb(0.0), &facing(0.7, 0.3, 0.5)));
    }
    check!((heading_rad - 0.7).abs() < 1e-3, "yaw stick: {heading_rad}");

    // Lifted off facing 1.5 rad, 0.8 rad right of the 0.7 rad target, then idle: sticks
    // in the air fly the target the idle left, the vehicle's heading.
    let mut guidance = armed_on_ground();
    guide(&mut guidance, &waypoint_at(3.0), &facing(1.5, 0.0, 0.0));
    check!(idles_within(
        &mut guidance,
        &waypoint_at(0.0),
        &facing(1.5, 0.0, 0.0)
    ));
    let heading_rad = heading_of(guide(&mut guidance, &sticks, &facing(1.5, 3.0, 0.0)));
    check!((heading_rad - 1.5).abs() < 1e-3, "idle: {heading_rad}");

    // The same liftoff, then primed again facing 1.5 rad.
    let mut guidance = armed_on_ground();
    guide(&mut guidance, &waypoint_at(3.0), &facing(1.5, 0.0, 0.0));
    guidance.prime(&facing(1.5, 0.0, 0.0));
    let heading_rad = heading_of(guide(&mut guidance, &sticks, &facing(1.5, 3.0, 0.0)));
    check!((heading_rad - 1.5).abs() < 1e-3, "prime: {heading_rad}");

    // The same liftoff, then a tick with an unknown heading: airborne, the target alone.
    let mut guidance = armed_on_ground();
    guide(&mut guidance, &waypoint_at(3.0), &facing(1.5, 0.0, 0.0));
    guide(
        &mut guidance,
        &waypoint_at(3.0),
        &facing(f32::NAN, 0.0, 0.0),
    );
    let heading_rad = heading_of(guide(
        &mut guidance,
        &waypoint_at(3.0),
        &facing(1.5, 0.3, 0.5),
    ));
    check!(
        (heading_rad - 0.7).abs() < 1e-3,
        "unknown heading: {heading_rad}"
    );
}

/// A param write mid-liftoff can bring the mark back without an idle: the hold turned off,
/// then on again. The returning liftoff's ease starts from rest, not at the rate the earlier
/// ease had built (#985).
#[test]
fn a_liftoff_marked_again_by_a_param_write_eases_from_rest() {
    let config = CopterGuidanceConfig::default();
    let mut off = config;
    off.ground.liftoff_hold = false;
    let facing = |heading_rad: f32, altitude_m: f32, climb_mps: f32| VehicleState {
        heading_rad,
        ..at(altitude_m, climb_mps)
    };
    let heading_of = |setpoint: Setpoint| match setpoint {
        Setpoint::Attitude(attitude) => attitude.heading_rad,
        _ => f32::NAN,
    };
    let mut guidance = armed_on_ground();
    let rising = facing(1.5, 0.0, 0.0);
    for _ in 0..5 {
        check!(guide(&mut guidance, &waypoint_at(3.0), &rising).lifting_off());
    }
    // Hold off: still lifting off, the setpoint easing from 1.5 rad toward the target.
    guidance.set_config(off).expect("valid");
    for _ in 0..40 {
        check!(!guide(&mut guidance, &waypoint_at(3.0), &rising).lifting_off());
    }
    guidance.set_config(config).expect("valid");
    check!(guide(&mut guidance, &waypoint_at(3.0), &rising).lifting_off());
    let first_rad = heading_of(guide(
        &mut guidance,
        &waypoint_at(3.0),
        &facing(1.5, 0.3, 0.5),
    ));
    let step_rad = (1.5 - first_rad).abs();
    let from_rest_rad = config.waypoint_yaw_accel_radps2 * DT * DT + 1e-5;
    check!(step_rad <= from_rest_rad, "{step_rad}");
}
