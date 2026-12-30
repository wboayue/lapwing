use assert2::check;

use super::*;
use crate::controllers::AltitudeTarget;
use crate::guidance::copter::CopterGuidanceConfig;
use crate::{
    AltitudeHoldCommand, AttitudeCommand, ControlInput, FlightRegime, Guidance, LandCommand,
    Setpoint, Vec2, Vec3, WaypointCommand,
};

/// `validate` rejects an invalid touchdown, a grounded target share outside `(0, 1]`, and a
/// landing radius, most horizontal speed, or time to read a sink that isn't positive and finite,
/// and a sink that isn't finite and above the touchdown detector's descent.
#[test]
fn config_validation() {
    let good = GroundConfig::default();
    check!(good.validate() == Ok(()));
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
            "airborne_sink_mps",
            GroundConfig {
                airborne_sink_mps: DESCENDING_MPS,
                ..good
            },
        ),
        (
            "airborne_sink_mps",
            GroundConfig {
                airborne_sink_mps: f32::INFINITY,
                ..good
            },
        ),
        (
            "airborne_sink_mps",
            GroundConfig {
                airborne_sink_mps: f32::NAN,
                ..good
            },
        ),
        (
            "airborne_sink_s",
            GroundConfig {
                airborne_sink_s: 0.0,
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
    check!(error.sections().eq(["ground"]));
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

/// Held at a waypoint it came down to, a vehicle that lift floats half a meter over it never reads
/// a touchdown, though the target, easing onto the waypoint, still sinks a hair above it (#1088).
#[test]
fn a_vehicle_floated_over_a_held_waypoint_never_lands() {
    let mut guidance = armed_on_ground();
    let input = waypoint_at(60.0);
    guide(&mut guidance, &flying(), &at(65.0, 0.0));
    // Following its target down, and 30 s at the waypoint.
    let mut altitude_m = 65.0;
    for _ in 0..(40.0 / DT) as usize {
        guide(&mut guidance, &input, &at(altitude_m, 0.0));
        altitude_m = guidance.altitude_target_m.unwrap_or(altitude_m);
    }
    check!((altitude_m - 60.0).abs() < 0.01, "arrived: {altitude_m}");
    let idle_s = seconds_to_idle(&mut guidance, &input, &at(60.5, 0.0), 30.0);
    check!(guidance.descent_speed_mps > 0.0, "the target still sinks");
    check!(idle_s.is_none(), "{idle_s:?}");
    check!(guidance.landed() == Some(false));
}

/// Standing on unknown ground 0.3 m over a waypoint, where the target has stopped, a vehicle flies
/// on; a land counts toward the touchdown from its first tick, its target still slow (#1088).
#[test]
fn a_land_after_a_stopped_waypoint_counts_from_its_first_tick() {
    let mut guidance = armed_on_ground();
    let standing = at(5.0, 0.0);
    guide(&mut guidance, &flying(), &standing);
    let idle_s = seconds_to_idle(&mut guidance, &waypoint_at(4.7), &standing, 20.0);
    check!(idle_s.is_none(), "{idle_s:?}");
    check!(guidance.ground.grounded_s == 0.0);
    guide(&mut guidance, &land(), &standing);
    check!(guidance.ground.grounded_s > 0.0);
}

/// On a descent limited under the creep speed, the ground still reads as holding the vehicle up
/// (#1088).
#[test]
fn a_descent_slower_than_the_creep_lands() {
    let config = CopterGuidanceConfig {
        max_descent_mps: 0.015,
        ..Default::default()
    };
    let mut guidance = CopterGuidance::new(config);
    guidance.prime(&at(0.0, 0.0));
    guide(&mut guidance, &flying(), &at(3.0, 0.0));
    let idle_s = seconds_to_idle(&mut guidance, &waypoint_at(-3.0), &at(3.0, 0.0), 30.0);
    // A quarter of the 1 m leash at 0.015 m/s takes 16.7 s, then the 1 s hold.
    check!(idle_s.is_some_and(|s| s < 18.5), "{idle_s:?}");
}

/// A flight asks a vehicle down only with its target sinking faster than the creep (half the limit
/// on a slower descent), or landing with it not rising. An unknown target asks neither way.
#[test]
fn a_flight_asks_down_past_the_creep_or_landing() {
    const FROM_M: f32 = 10.0;
    // (target's climb m/s, landing, descent limit m/s, goal m, asks)
    let rows = [
        (-0.7, false, 3.0, 9.0, Climb::Down),
        (-0.021, false, 3.0, 9.0, Climb::Down),
        (-0.02, false, 3.0, 9.0, Climb::Hold),
        (-0.0005, false, 3.0, 9.0, Climb::Hold),
        (0.0, false, 3.0, 9.0, Climb::Hold),
        (f32::NEG_INFINITY, false, 3.0, 9.0, Climb::Down),
        (f32::INFINITY, false, 3.0, 9.0, Climb::Hold),
        (f32::NAN, false, 3.0, f32::NAN, Climb::Hold),
        // Half of a 0.015 m/s limit is 0.0075.
        (-0.008, false, 0.015, 9.0, Climb::Down),
        (-0.007, false, 0.015, 9.0, Climb::Hold),
        (-0.0005, true, 3.0, 9.0, Climb::Down),
        (0.0, true, 3.0, 9.0, Climb::Down),
        (0.01, true, 3.0, 9.0, Climb::Hold),
        (f32::NAN, true, 3.0, f32::NAN, Climb::Hold),
        // A goal past the ground margin (0.25 m) above asks up, whatever the target does.
        (-0.7, true, 3.0, 10.3, Climb::Up),
        (-0.7, false, 3.0, 10.2, Climb::Down),
        (0.0, false, 3.0, f32::INFINITY, Climb::Up),
    ];
    for (velocity_mps, landing, max_descent_mps, goal_m, asks) in rows {
        let config = CopterGuidanceConfig {
            max_descent_mps,
            ..Default::default()
        };
        let mut guidance = CopterGuidance::new(config);
        guidance.prime(&at(0.0, 0.0));
        let target = AltitudeTarget {
            altitude_m: goal_m,
            velocity_mps,
        };
        let climb = guidance.climb_asked(target, goal_m, landing, &at(FROM_M, 0.0));
        check!(
            climb == asks,
            "{velocity_mps} m/s, landing {landing}, limit {max_descent_mps}, to {goal_m} m"
        );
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

/// Altitude hold with the stick centered.
fn hold() -> ControlInput {
    ControlInput::AltitudeHold(AltitudeHoldCommand::default())
}

/// Guidance armed at 0 m, landed there under `input`.
fn landed_under(input: &ControlInput) -> CopterGuidance {
    let mut guidance = armed_on_ground();
    check!(
        guide(&mut guidance, input, &at(0.0, 0.0)).idle(),
        "{input:?}"
    );
    check!(guidance.landed() == Some(true), "{input:?}");
    guidance
}

/// A landed vehicle that sinks faster than `airborne_sink_mps` for `airborne_sink_s` is in the
/// air: whatever flight is asked for, it stops idling and thrust comes back (#718).
#[test]
fn a_landed_vehicle_that_sinks_flies() {
    for input in [hold(), land(), waypoint_at(0.0)] {
        let mut guidance = landed_under(&input);
        let ticks = (1..=100)
            .find(|_| !guide(&mut guidance, &input, &at(-0.1, -1.0)).idle())
            .expect("flies");
        // 0.1 s at 0.01 s a tick, or a tick more by rounding.
        check!((10..=11).contains(&ticks), "{input:?}: {ticks}");
        check!(guidance.landed() == Some(false), "{input:?}");
        let setpoint = guide(&mut guidance, &input, &at(-0.1, -1.0));
        check!(setpoint.thrust() > 0.0, "{input:?}: {setpoint:?}");
    }
}

/// The sink must last without a break, and pass the configured speed: a jolt, a slow sink, a
/// climb, and an unknown speed leave a landed vehicle idle.
#[test]
fn a_landed_vehicle_that_does_not_sink_idles_on() {
    type ClimbByTick = fn(usize) -> f32;
    // (case, vertical speed by tick in m/s)
    let cases: [(&str, ClimbByTick); 9] = [
        // Exactly representable, so no rounding decides the row.
        ("at the limit", |_| -DEFAULT_AIRBORNE_SINK_MPS),
        ("slower than the limit", |_| -0.45),
        ("jolts shorter than the hold", |tick| {
            if tick % 8 == 7 { 0.0 } else { -3.0 }
        }),
        ("a sink an unknown speed breaks", |tick| {
            if tick % 8 == 7 { f32::NAN } else { -3.0 }
        }),
        ("climbing", |_| 3.0),
        ("unknown", |_| f32::NAN),
        ("infinitely fast up", |_| f32::INFINITY),
        ("infinitely fast down", |_| f32::NEG_INFINITY),
        ("still", |_| 0.0),
    ];
    for (case, climb_mps) in cases {
        let mut guidance = landed_under(&hold());
        for tick in 0..300 {
            let state = at(0.0, climb_mps(tick));
            check!(guide(&mut guidance, &hold(), &state).idle(), "{case}");
        }
        check!(guidance.landed() == Some(true), "{case}");
    }
}

/// A vehicle read landed by a touchdown that then sinks isn't read landed again the moment it
/// slows: that takes a full touchdown again.
#[test]
fn a_landing_that_falls_through_takes_a_full_touchdown_again() {
    let mut guidance = armed_on_ground();
    guide(&mut guidance, &flying(), &at(5.0, 0.0));
    let first = seconds_to_idle(&mut guidance, &land(), &at(5.0, 0.0), 5.0).expect("lands");
    let falls = (0..20).any(|_| !guide(&mut guidance, &land(), &at(5.0, -1.0)).idle());
    check!(falls);
    check!(guidance.landed() == Some(false));
    let again = seconds_to_idle(&mut guidance, &land(), &at(4.9, 0.0), 5.0).expect("lands");
    let hold_s = CopterGuidanceConfig::default().ground.touchdown.hold_s;
    check!(first >= hold_s - DT);
    check!(again >= hold_s - DT);
    // Nor does the last fall count toward the next: a jolt of a tick doesn't read as flight.
    check!(guide(&mut guidance, &land(), &at(4.9, -1.0)).idle());
}

/// The limits come from the config.
#[test]
fn the_sink_that_reads_as_flight_is_configurable() {
    let mut config = CopterGuidanceConfig::default();
    config.ground.airborne_sink_mps = 2.0;
    config.ground.airborne_sink_s = 0.3;
    let mut guidance = CopterGuidance::new(config);
    guidance.prime(&at(0.0, 0.0));
    let mut idle_ticks = |sink_mps: f32| {
        (0..100)
            .take_while(|_| guide(&mut guidance, &hold(), &at(0.0, -sink_mps)).idle())
            .count()
    };
    check!(idle_ticks(1.9) == 100);
    check!((29..=30).contains(&idle_ticks(2.1)));
}

/// The sink reads as flight on the tick it has lasted `airborne_sink_s`, not one later: at a
/// quarter second a tick, which adds up exactly, on the second of 0.5 s.
#[test]
fn a_sink_reads_as_flight_once_it_has_lasted() {
    let mut config = CopterGuidanceConfig::default();
    config.ground.airborne_sink_s = 0.5;
    let mut guidance = CopterGuidance::new(config);
    guidance.prime(&at(0.0, 0.0));
    let mut idles = || {
        guidance
            .guide(0.25, FlightRegime::Copter, &hold(), &at(0.0, -1.0))
            .idle()
    };
    check!(idles());
    check!(!idles());
}

/// A vehicle taken for landed in the air doesn't leave that height behind as the known ground:
/// once it sinks, waypoints aim at the ground it stood on before.
#[test]
fn a_landed_reading_that_falls_restores_the_known_ground() {
    let idle_throttle = ControlInput::Attitude(AttitudeCommand::default());
    let mut guidance = armed_on_ground();
    guide(&mut guidance, &flying(), &at(5.0, 0.0));
    // Its throttle chopped over a valley, the vehicle reads landed 20 m under its arming.
    guide(&mut guidance, &idle_throttle, &at(-20.0, -1.0));
    guide(&mut guidance, &hold(), &at(-20.0, -1.0));
    check!(guidance.landed() == Some(true));
    check!(guidance.ground.known_ground_m == Some(-20.0));
    for _ in 0..12 {
        guide(&mut guidance, &hold(), &at(-20.0, -1.0));
    }
    check!(guidance.landed() == Some(false));
    check!(guidance.ground.known_ground_m == Some(0.0));
}

/// Armed again in the air, even more than once, and through a flight that doesn't read the
/// ground, a vehicle that falls knows the ground it stood on, not the height it armed at.
#[test]
fn arming_in_the_air_keeps_the_ground_from_before() {
    let idle_throttle = ControlInput::Attitude(AttitudeCommand::default());
    for armings in [1, 2] {
        let mut guidance = armed_on_ground();
        guide(&mut guidance, &flying(), &at(20.0, 0.0));
        for _ in 0..armings {
            guidance.prime(&at(20.0, -1.0));
            guide(&mut guidance, &idle_throttle, &at(20.0, -1.0));
        }
        let flies = (0..20).any(|_| !guide(&mut guidance, &hold(), &at(20.0, -1.0)).idle());
        check!(flies, "{armings}");
        check!(guidance.ground.known_ground_m == Some(0.0), "{armings}");
    }
}

/// Armed again anywhere, or entering a flight that reads the ground again from an idle throttle
/// where it last landed, a vehicle on the ground reads landed, however far above or below its
/// first arming it stands. Idle in the air above that ground, it doesn't (#1067).
#[test]
fn an_idle_vehicle_reads_landed_by_the_ground_it_last_stood_on() {
    let idle_throttle = ControlInput::Attitude(AttitudeCommand::default());
    for ground_m in [-50.0, 0.5, 5.0, 50.0] {
        let mut again = armed_on_ground();
        again.prime(&at(ground_m, 0.0));
        check!(
            guide(&mut again, &hold(), &at(ground_m, 0.0)).idle(),
            "{ground_m} m"
        );

        // (height over that ground, reads landed)
        for (over_m, reads) in [(0.0, true), (0.9, true), (1.1, false), (f32::NAN, false)] {
            let row = format!("{ground_m} m, {over_m} m over it");
            let mut guidance = armed_on_ground();
            guide(&mut guidance, &flying(), &at(ground_m, 0.0));
            let idled = seconds_to_idle(&mut guidance, &land(), &at(ground_m, 0.0), 5.0);
            check!(idled.is_some(), "{row}");
            let state = at(ground_m + over_m, 0.0);
            guide(&mut guidance, &idle_throttle, &state);
            guide(&mut guidance, &hold(), &state);
            check!(guidance.landed() == Some(reads), "{row}");
        }
    }
}

/// Primed with no height, guidance knows no ground, and reads no landing on entry.
#[test]
fn an_unknown_ground_reads_no_landing_on_entry() {
    let mut guidance = CopterGuidance::new(CopterGuidanceConfig::default());
    guidance.prime(&at(f32::NAN, 0.0));
    guide(&mut guidance, &hold(), &at(0.0, 0.0));
    check!(guidance.landed() == Some(false));
}

/// Taken over in flight, guidance reads airborne at any height, whatever it read or idled at
/// before, and keeps the known ground; the loops start over from the vehicle.
#[test]
fn a_take_over_in_flight_reads_airborne() {
    for height_m in [0.0, -20.0, 30.0] {
        let mut guidance = landed_under(&waypoint_at(0.0));
        guidance.take_over_in_flight(&at(height_m, 0.0));
        check!(guidance.heading == 0.7);
        check!(guidance.altitude_target_m == None);
        let setpoint = guide(&mut guidance, &hold(), &at(height_m, 0.0));
        check!(!setpoint.idle(), "{height_m} m");
        check!(guidance.landed() == Some(false), "{height_m} m");
        check!(guidance.ground.known_ground_m == Some(0.0), "{height_m} m");
    }
}
