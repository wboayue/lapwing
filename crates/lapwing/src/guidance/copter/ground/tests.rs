use assert2::check;

use super::*;
use crate::guidance::copter::CopterGuidanceConfig;
use crate::{
    AltitudeHoldCommand, AttitudeCommand, AttitudeSetpoint, ControlInput, FlightRegime, Guidance,
    LandCommand, Setpoint, Vec2, Vec3, WaypointCommand,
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
/// target does. Neither does any target while a VTOL flies outside hover, or hovers in a wind its
/// wing may carry it in (#1068).
#[test]
fn a_level_target_or_a_wing_that_may_carry_never_lands() {
    // (case, input, outside hover, the wing may carry it)
    let cases = [
        ("level target 0.5 m below", waypoint_at(2.5), false, false),
        ("land outside hover", land(), true, false),
        ("land on the wing in hover", land(), false, true),
    ];
    for (case, input, outside_hover, wing_may_carry) in cases {
        let mut guidance = armed_on_ground();
        guidance.set_outside_hover(outside_hover, wing_may_carry);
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

/// A vehicle a wing may carry rests once it has been asked down at no thrust, still, for the
/// touchdown hold, and not a tick before; a thrust, a motion, an unknown speed, another way asked,
/// or a landed reading keeps it from resting. So does no wing: a copter's setpoints never
/// change (#1068).
#[test]
fn rests_only_under_a_wing_still_at_no_thrust_and_asked_down() {
    let moving = |north_mps, climb_mps| VehicleState {
        velocity_mps: Vec3::new(north_mps, 0.0, climb_mps),
        ..at(3.0, 0.0)
    };
    let still = || at(3.0, 0.0);
    let (down, flying) = (Climb::Down, Ground::Airborne);
    // (case, wing blocks the touchdown, climb, ground, thrust, state, rests)
    let cases = [
        ("still", true, down, flying, 0.0, still(), true),
        ("no wing", false, down, flying, 0.0, still(), false),
        ("held", true, Climb::Hold, flying, 0.0, still(), false),
        ("asked up", true, Climb::Up, flying, 0.0, still(), false),
        ("landed", true, down, Ground::Idle, 0.0, still(), false),
        ("thrust", true, down, flying, 0.01, still(), false),
        ("NaN thrust", true, down, flying, f32::NAN, still(), false),
        ("slow", true, down, flying, 0.0, moving(1.4, -0.09), true),
        (
            "sinking",
            true,
            down,
            flying,
            0.0,
            moving(0.0, -0.11),
            false,
        ),
        ("rising", true, down, flying, 0.0, moving(0.0, 0.11), false),
        ("sliding", true, down, flying, 0.0, moving(1.6, 0.0), false),
        (
            "at climb limit",
            true,
            down,
            flying,
            0.0,
            moving(0.0, 0.1),
            false,
        ),
        (
            "at slide limit",
            true,
            down,
            flying,
            0.0,
            moving(1.5, 0.0),
            false,
        ),
        (
            "NaN climb",
            true,
            down,
            flying,
            0.0,
            moving(0.0, f32::NAN),
            false,
        ),
        (
            "infinite sink",
            true,
            down,
            flying,
            0.0,
            moving(0.0, f32::NEG_INFINITY),
            false,
        ),
        (
            "NaN speed across",
            true,
            down,
            flying,
            0.0,
            moving(f32::NAN, 0.0),
            false,
        ),
    ];
    for (case, wing, climb, ground, thrust, state, expected) in cases {
        let mut guidance = armed_on_ground();
        guidance.set_outside_hover(false, wing);
        // The hold is 1 s, 100 ticks; clear of rounding either side.
        for _ in 0..98 {
            let rests = guidance.rests_under_a_wing(DT, climb, ground, thrust, &state);
            check!(!rests, "{case}, early");
        }
        let rests = (0..4)
            .map(|_| guidance.rests_under_a_wing(DT, climb, ground, thrust, &state))
            .last();
        check!(rests == Some(expected), "{case}");
    }
}

/// Once begun a rest needs no wing to go on; anything that ends it makes the next one wait out
/// the hold again, wing or not (#1068).
#[test]
fn a_rest_holds_by_itself_until_something_ends_it() {
    let rest = |guidance: &mut CopterGuidance, ticks: usize| {
        (0..ticks)
            .map(|_| {
                let still = at(3.0, 0.0);
                guidance.rests_under_a_wing(DT, Climb::Down, Ground::Airborne, 0.0, &still)
            })
            .last()
            == Some(true)
    };
    let mut guidance = armed_on_ground();
    guidance.set_outside_hover(false, true);
    check!(rest(&mut guidance, 110));
    guidance.set_outside_hover(false, false);
    check!(rest(&mut guidance, 1), "the wing let go");

    // Moved, with no wing to start another.
    let sinking = at(3.0, -0.5);
    check!(!guidance.rests_under_a_wing(DT, Climb::Down, Ground::Airborne, 0.0, &sinking));
    check!(!rest(&mut guidance, 110), "no wing");
    guidance.set_outside_hover(false, true);
    check!(!rest(&mut guidance, 90), "waits again");

    type Interrupts = fn(&mut CopterGuidance);
    let ends: [(&str, Interrupts); 4] = [
        ("sticks", |guidance| {
            guide(guidance, &flying(), &at(3.0, 0.0));
        }),
        ("altitude hold", |guidance| {
            guide(guidance, &hold(), &at(3.0, 0.0));
        }),
        ("prime", |guidance| guidance.prime(&at(3.0, 0.0))),
        ("takeover", |guidance| {
            guidance.take_over_in_flight(&at(3.0, 0.0));
        }),
    ];
    for (case, end) in ends {
        let mut guidance = armed_on_ground();
        guidance.set_outside_hover(false, true);
        check!(rest(&mut guidance, 110), "{case}");
        end(&mut guidance);
        guidance.set_outside_hover(false, true);
        check!(!rest(&mut guidance, 90), "{case}: waits again");
        check!(rest(&mut guidance, 20), "{case}: rests again");
    }
}

/// Lands 5 m off to the north, held still at 3 m on altitude gains that leave no thrust there,
/// and returns the last setpoint and the guidance.
fn landed_off_target(wing: bool) -> (AttitudeSetpoint, CopterGuidance) {
    let (mut guidance, input, state) = landing_off_target(wing);
    let mut last = AttitudeSetpoint::default();
    for _ in 0..(10.0 / DT) as usize {
        if let Setpoint::Attitude(setpoint) = guide(&mut guidance, &input, &state) {
            last = setpoint;
        }
    }
    (last, guidance)
}

/// The start of [`landed_off_target`]: guidance, and the land and state to fly it on.
fn landing_off_target(wing: bool) -> (CopterGuidance, ControlInput, VehicleState) {
    let mut config = CopterGuidanceConfig::default();
    // Four times core's.
    config.altitude.gains = crate::controllers::Gains {
        p: 6.0,
        i: 0.8,
        d: 8.0,
    };
    // Under the tilt the lateral loop asks for, so it saturates.
    config.max_tilt_rad = 0.2;
    let mut guidance = CopterGuidance::new(config);
    guidance.prime(&at(0.0, 0.0));
    let input = ControlInput::Land(LandCommand {
        position_m: Vec2::new(5.0, 0.0),
    });
    let state = at(3.0, 0.0);
    guide(&mut guidance, &flying(), &state);
    guidance.set_outside_hover(false, wing);
    (guidance, input, state)
}

/// At rest under a wing, guidance asks for level at the present heading, idle, with its lateral
/// loop cleared, and still reads airborne. A copter there reads landed and goes on asking for the
/// tilt toward its target (#1068).
#[test]
fn a_rest_levels_and_clears_the_lateral_loop() {
    let (setpoint, mut guidance) = landed_off_target(true);
    check!(setpoint.idle);
    check!(setpoint.roll_rad == 0.0 && setpoint.pitch_rad == 0.0);
    approx::assert_relative_eq!(setpoint.heading_rad, 0.7, epsilon = 1e-6);
    check!(setpoint.thrust == 0.0);
    check!(guidance.landed() == Some(false));
    check!(!guidance.saturation().tilt);
    check!(guidance.requested_accel_mps2 == Vec2::zeros());
    check!(guidance.lateral.commanded_velocity_mps() == Vec2::zeros());
    check!(guidance.tilt_ramp.is_fresh());
    check!(guidance.lateral_rate.due(DT, 10.0).is_some());

    let (setpoint, guidance) = landed_off_target(false);
    check!(setpoint.idle);
    check!(guidance.landed() == Some(true));
    let tilt_rad = Vec2::new(setpoint.roll_rad, setpoint.pitch_rad).norm();
    check!(tilt_rad > 0.05, "{tilt_rad}");
}

/// A rest that starts with the tilt at its limit doesn't report it saturated, from its first tick:
/// the tilt flown is level (#1068).
#[test]
fn a_rest_starts_with_no_tilt_saturation() {
    let (mut guidance, input, state) = landing_off_target(true);
    let mut capped = false;
    for _ in 0..(10.0 / DT) as usize {
        let idle = guide(&mut guidance, &input, &state).idle();
        let now_capped = guidance.saturation().tilt;
        if idle {
            check!(capped, "at the limit the tick before");
            check!(!now_capped);
            return;
        }
        capped = now_capped;
    }
    panic!("never rested");
}

/// Flies `input` for `seconds` with the vehicle on its altitude target, from `altitude_m`, returning
/// where it ends.
fn follow_target(
    guidance: &mut CopterGuidance,
    input: &ControlInput,
    mut altitude_m: f32,
    seconds: f32,
) -> f32 {
    for _ in 0..(seconds / DT) as usize {
        guide(guidance, input, &at(altitude_m, 0.0));
        altitude_m = guidance.altitude_target_m.unwrap_or(altitude_m);
    }
    altitude_m
}

/// Held at a waypoint it came down to, a vehicle that lift floats over it, short of the altitude
/// leash (1 m) or past it, never reads a touchdown, though its target still moves down (#1088).
#[test]
fn a_vehicle_floated_over_a_held_waypoint_never_lands() {
    for floated_m in [0.3, 0.5, 1.0, 1.3, 5.0] {
        let mut guidance = armed_on_ground();
        guide(&mut guidance, &flying(), &at(65.0, 0.0));
        let input = waypoint_at(60.0);
        let altitude_m = follow_target(&mut guidance, &input, 65.0, 40.0);
        check!((altitude_m - 60.0).abs() < 0.01, "arrived: {altitude_m}");
        let floated = at(60.0 + floated_m, 0.0);
        let idle_s = seconds_to_idle(&mut guidance, &input, &floated, 30.0);
        check!(guidance.descent_speed_mps > 0.0, "{floated_m} m: descends");
        check!(idle_s.is_none(), "{floated_m} m: {idle_s:?}");
        check!(guidance.landed() == Some(false), "{floated_m} m");
    }
}

/// A vehicle that has arrived at a waypoint reads the ground again once asked down past it: by a
/// waypoint lower than the ground margin, a land, or the same waypoint after other flight.
#[test]
fn an_arrival_ends_with_a_lower_waypoint_or_another_flight() {
    // (case, flown in between, then flown, idles), standing 0.5 m over the waypoint at 10 m.
    let rows = [
        ("the same waypoint", None, waypoint_at(10.0), false),
        ("one within the margin", None, waypoint_at(9.8), false),
        ("one past the margin", None, waypoint_at(9.7), true),
        ("a land", None, land(), true),
        (
            "back from altitude hold",
            Some(hold()),
            waypoint_at(10.0),
            true,
        ),
        (
            "back from attitude flight",
            Some(flying()),
            waypoint_at(10.0),
            true,
        ),
    ];
    for (case, between, then, idles) in rows {
        let mut guidance = armed_on_ground();
        guide(&mut guidance, &flying(), &at(12.0, 0.0));
        follow_target(&mut guidance, &waypoint_at(10.0), 12.0, 20.0);
        let standing = at(10.5, 0.0);
        if let Some(between) = between {
            guide(&mut guidance, &between, &standing);
        }
        let idle_s = seconds_to_idle(&mut guidance, &then, &standing, 10.0);
        check!(idle_s.is_some() == idles, "{case}: {idle_s:?}");
    }
}

/// What [`CopterGuidance::settle_onto_ground`] flies for a waypoint at `waypoint_m`, `across_m`
/// away, with the vehicle at `altitude_m`; the ground known at 0 m unless none is.
fn settled(
    guidance: &mut CopterGuidance,
    waypoint_m: f32,
    across_m: f32,
    altitude_m: f32,
) -> WaypointAim {
    let vehicle_m = Vec3::new(0.0, 0.0, altitude_m);
    let aim = guidance.aim_waypoint(waypoint_m, Vec2::new(across_m, 0.0), vehicle_m);
    guidance.settle_onto_ground(waypoint_m, altitude_m, aim)
}

/// Near the known ground, a waypoint landing sinks without a stop, as a land does, and so does a
/// descent to a waypoint under that ground by more than the ground margin (0.25 m) and no more
/// than the leash (1 m). A crossing doesn't, nor one further off the ground (#1090).
#[test]
fn a_waypoint_landing_sinks_near_the_ground() {
    // (case, waypoint m, across m, vehicle m, sinks)
    let rows = [
        ("landing", 0.0, 0.0, 0.5, true),
        ("landing over the ground", 0.2, 0.0, 0.5, true),
        ("landing, as high as it sinks from", 0.0, 0.0, 1.0, true),
        ("landing, higher", 0.0, 0.0, 1.01, false),
        ("landing, on the ground", 0.0, 0.0, 0.0, true),
        ("landing, the ground reading low", 0.0, 0.0, -0.2, true),
        ("landing, past the margin under it", 0.0, 0.0, -0.26, false),
        ("crossing", 0.0, 5.0, 0.5, false),
        ("crossing, under the ground", -0.2, 5.0, 0.5, false),
        ("crossing, at the margin under it", -0.25, 5.0, 0.5, false),
        ("under the ground", -0.26, 0.0, 0.5, true),
        ("under the ground, across", -0.26, 5.0, 0.5, true),
        ("a leash under the ground", -1.0, 0.0, 0.5, true),
        ("further under it", -1.01, 0.0, 0.5, false),
        ("over the ground", 0.26, 0.0, 0.6, false),
        ("unknown waypoint", f32::NAN, 0.0, 0.5, false),
        ("waypoint past any height", f32::INFINITY, 0.0, 0.5, false),
        ("unknown distance", 0.0, f32::NAN, 0.5, false),
        ("unknown height", 0.0, 0.0, f32::NAN, false),
        ("height past any", 0.0, 0.0, f32::INFINITY, false),
        ("height under any", 0.0, 0.0, f32::NEG_INFINITY, false),
    ];
    let config = CopterGuidanceConfig::default();
    for (case, waypoint_m, across_m, altitude_m, sinks) in rows {
        // The same ground, 20 m up and 20 m down too.
        for ground_m in [0.0, 20.0, -20.0] {
            let mut guidance = CopterGuidance::new(config);
            guidance.prime(&at(ground_m, 0.0));
            let aim = settled(
                &mut guidance,
                waypoint_m + ground_m,
                across_m,
                // Clear of the row's bounds, which 20 m of `f32` rounds across.
                altitude_m + ground_m - if ground_m == 0.0 { 0.0 } else { 1e-3 },
            );
            let row = format!("{case}, ground {ground_m} m: {aim:?}");
            // Rounding moves the bounds off the ground at 0.
            if ground_m != 0.0 && [-0.25, -1.0].contains(&waypoint_m) {
                continue;
            }
            check!((aim.altitude_m == f32::NEG_INFINITY) == sinks, "{row}");
            if sinks {
                check!(aim.max_descent_mps == config.land_speed_mps, "{row}");
            }
        }
    }
    // With no known ground there is nothing to sink onto.
    let mut guidance = CopterGuidance::new(config);
    let aim = settled(&mut guidance, 0.0, 0.0, 0.5);
    check!(aim.altitude_m == 0.0, "{aim:?}");
}

/// The sink is no faster than the descent limit on the way to a waypoint under the ground; a
/// landing keeps the land speed, as a land does.
#[test]
fn a_sink_keeps_the_descent_limit() {
    let config = CopterGuidanceConfig {
        max_descent_mps: 0.3,
        ..Default::default()
    };
    for (waypoint_m, max_mps) in [(-0.5, 0.3), (0.0, config.land_speed_mps)] {
        let mut guidance = CopterGuidance::new(config);
        guidance.prime(&at(0.0, 0.0));
        let aim = settled(&mut guidance, waypoint_m, 0.0, 0.5);
        check!(aim.altitude_m == f32::NEG_INFINITY, "{waypoint_m} m");
        check!(aim.max_descent_mps == max_mps, "{waypoint_m} m: {aim:?}");
    }
}

/// Over ground lower than the known one, a vehicle landing on a waypoint, or flying to one under
/// the known ground, arrives and holds; back up at the known ground (half the margin, 0.125 m,
/// under it) it hasn't arrived after all, and sinks. A crossing's arrival stays (#1090).
#[test]
fn an_arrival_near_the_known_ground_ends_back_up_at_it() {
    // (waypoint m, across m, vehicle m down there, then back at, arrived down there, and after)
    let rows = [
        (0.0, 0.0, -0.24, -0.24, false, false),
        (0.0, 0.0, -0.26, -0.13, true, true),
        (0.0, 0.0, -0.26, -0.12, true, false),
        (0.0, 0.0, -0.26, 0.5, true, false),
        (-0.4, 0.0, -0.14, -0.14, false, false),
        (-0.4, 0.0, -0.16, -0.13, true, true),
        (-0.4, 0.0, -0.16, -0.12, true, false),
        // A crossing aims 0.25 m over the ground, and one further under it flies as given.
        (0.0, 5.0, 0.49, 0.6, true, true),
        (-1.5, 0.0, -1.3, 0.5, true, true),
    ];
    for (waypoint_m, across_m, down_m, back_m, arrives, after) in rows {
        let row = format!("{waypoint_m} m, {across_m} m across, {down_m} m, then {back_m} m");
        let mut guidance = armed_on_ground();
        settled(&mut guidance, waypoint_m, across_m, down_m);
        check!(guidance.ground.arrived() == arrives, "{row}");
        let aim = settled(&mut guidance, waypoint_m, across_m, back_m);
        check!(guidance.ground.arrived() == after, "{row}");
        let sinks = aim.altitude_m == f32::NEG_INFINITY;
        check!(!(sinks && after), "{row}: {aim:?}");
    }
}

/// A height reading that dips as the vehicle touches down doesn't leave it standing there, flying
/// (#1090).
#[test]
fn a_height_dip_at_touchdown_still_lands() {
    for (waypoint_m, dip_m) in [(0.0, 0.3), (0.0, 0.8), (-0.4, 0.3), (-0.4, 0.8)] {
        let mut guidance = armed_on_ground();
        guide(&mut guidance, &flying(), &at(3.0, 0.0));
        let input = waypoint_at(waypoint_m);
        let dipped = seconds_to_idle(&mut guidance, &input, &at(-dip_m, 0.0), 0.5);
        check!(dipped.is_none(), "{waypoint_m} m, dip {dip_m} m");
        check!(guidance.ground.arrived(), "{waypoint_m} m, dip {dip_m} m");
        let idle_s = seconds_to_idle(&mut guidance, &input, &at(0.0, 0.0), 5.0);
        check!(idle_s.is_some(), "{waypoint_m} m, dip {dip_m} m");
    }
}

/// Lift floats a vehicle over its altitude hold: a waypoint at the hold's own height, whose target
/// is there already and stopped, doesn't read as a touchdown.
#[test]
fn a_waypoint_at_the_held_altitude_never_lands_a_floated_vehicle() {
    let mut guidance = armed_on_ground();
    guide(&mut guidance, &hold(), &at(10.0, 0.0));
    let floated = at(10.5, 0.0);
    guide(&mut guidance, &hold(), &floated);
    check!(guidance.altitude_target_m == Some(10.0));
    let idle_s = seconds_to_idle(&mut guidance, &waypoint_at(10.0), &floated, 10.0);
    check!(!guidance.ground.arrived());
    check!(idle_s.is_none(), "{idle_s:?}");
}

/// An arrival ends with a waypoint more than the margin lower, and no other: a non-finite height or
/// waypoint neither ends one nor makes one, but for a waypoint past any height, which the vehicle
/// is under, and one under any, which asks it down.
#[test]
fn only_a_lower_waypoint_ends_an_arrival() {
    // (waypoint m, vehicle m, arrived after, from arrived at 10 m and from not)
    let rows = [
        (9.75, 10.5, true, false),
        (9.74, 10.5, false, false),
        (10.0, f32::NAN, true, false),
        (10.0, f32::INFINITY, true, false),
        (10.0, f32::NEG_INFINITY, true, true),
        (f32::NAN, 10.0, true, false),
        (f32::INFINITY, 10.0, true, true),
        (f32::NEG_INFINITY, 10.0, false, false),
    ];
    for (waypoint_m, altitude_m, from_arrived, from_not) in rows {
        for (arrived_m, after) in [(Some(10.0), from_arrived), (None, from_not)] {
            let mut guidance = armed_on_ground();
            guidance.ground.arrived_m = arrived_m;
            settled(&mut guidance, waypoint_m, 0.0, altitude_m);
            check!(
                guidance.ground.arrived() == after,
                "{waypoint_m} m, at {altitude_m} m, from {arrived_m:?}"
            );
        }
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
