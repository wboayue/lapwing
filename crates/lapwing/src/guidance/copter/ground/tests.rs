use assert2::check;

use super::*;
use crate::guidance::copter::CopterGuidanceConfig;
use crate::{
    AltitudeHoldCommand, AttitudeCommand, AttitudeSetpoint, ControlInput, FlightRegime, Guidance,
    LandCommand, Setpoint, Vec2, Vec3, WaypointCommand,
};

/// `validate` rejects an invalid touchdown, a grounded target share outside `(0, 1]`, a
/// clearance, most horizontal speed, or time to read a sink that isn't positive and finite, a most
/// raise that isn't finite and 0 or more, and a sink that isn't finite and above the touchdown detector's descent.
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
            "waypoint_clearance_m",
            GroundConfig {
                waypoint_clearance_m: 0.0,
                ..good
            },
        ),
        (
            "waypoint_clearance_m",
            GroundConfig {
                waypoint_clearance_m: f32::NAN,
                ..good
            },
        ),
        (
            "max_ground_raise_m",
            GroundConfig {
                max_ground_raise_m: -0.1,
                ..good
            },
        ),
        (
            "max_ground_raise_m",
            GroundConfig {
                max_ground_raise_m: f32::INFINITY,
                ..good
            },
        ),
        (
            "max_ground_raise_m",
            GroundConfig {
                max_ground_raise_m: f32::NAN,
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

/// As [`armed_on_ground`], a touch allowed to raise the known ground by `max_m` in all.
fn armed_raising(max_m: f32) -> CopterGuidance {
    let mut config = CopterGuidanceConfig::default();
    config.ground.max_ground_raise_m = max_m;
    let mut guidance = CopterGuidance::new(config);
    guidance.prime(&at(0.0, 0.0));
    guidance
}

/// The altitude of the ground `guidance` knows, in m.
fn known_ground_m(guidance: &CopterGuidance) -> Option<f32> {
    guidance.ground.known_ground.map(KnownGround::altitude_m)
}

/// Whether `actual` is `expected`, to a tenth of a millimeter.
fn is(actual: Option<f32>, expected: f32) -> bool {
    actual.is_some_and(|actual| (actual - expected).abs() < 1e-4)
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
        ("on the margin", 0.25, true),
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

/// In the air, a waypoint at the known ground (where guidance was primed on it, or last read
/// landed), or up to the leash under it, is held the clearance over it; one above the clearance or
/// further down is flown as given. Coming from higher, the target follows a 1:10 slope down to it,
/// and an unknown distance holds the height (#1104).
#[test]
fn a_waypoint_at_the_known_ground_is_held_over_it() {
    // (case, known ground, waypoint m, m across, vehicle m, expected aim)
    let cases = [
        ("at the ground", Known::Primed, 0.0, 0.0, 3.0, 0.5),
        ("from below", Known::Primed, 0.0, 0.0, -2.0, 0.5),
        ("just under the leash", Known::Primed, -0.99, 0.0, 3.0, 0.5),
        ("the leash under", Known::Primed, -1.0, 0.0, 3.0, 0.5),
        ("further under", Known::Primed, -1.1, 0.0, 3.0, -1.1),
        ("under the clearance", Known::Primed, 0.4, 0.0, 3.0, 0.5),
        ("over the clearance", Known::Primed, 0.6, 0.0, 3.0, 0.6),
        ("on the slope", Known::Primed, 0.0, 10.0, 3.0, 1.5),
        ("under the slope", Known::Primed, 0.0, 100.0, 3.0, 3.0),
        ("low and far", Known::Primed, 0.0, 100.0, 0.1, 0.5),
        ("unknown distance", Known::Primed, 0.0, f32::NAN, 3.0, 3.0),
        (
            "infinitely far",
            Known::Primed,
            0.0,
            f32::INFINITY,
            3.0,
            3.0,
        ),
        ("on a roof", Known::LandedRoof(20.0), 20.0, 0.0, 23.0, 20.5),
        ("on a pad", Known::EnteredLanded(0.8), 0.8, 0.0, 4.0, 1.3),
    ];
    for (case, known, waypoint_m, across_m, up_m, expected_m) in cases {
        let mut guidance = flying_over(known_ground(known), up_m);
        guidance.altitude_target_m = None;
        let there = Vec2::new(across_m, 0.0);
        let aim_m = guidance.aim_waypoint(waypoint_m, there, Vec3::new(0.0, 0.0, up_m));
        check!((aim_m - expected_m).abs() < 1e-4, "{case}: {aim_m}");
    }
}

/// The slope down to a low waypoint is a floor for a target coming down: it never raises one
/// already under it, wherever the vehicle is (#1104).
#[test]
fn the_slope_never_raises_the_target() {
    // (target m, m across, expected aim)
    for (target_m, across_m, expected_m) in [(1.0, 20.0, 1.0), (4.0, 20.0, 2.5), (1.0, 2.0, 0.7)] {
        let mut guidance = flying_over(armed_on_ground(), 3.0);
        guidance.altitude_target_m = Some(target_m);
        let there = Vec2::new(across_m, 0.0);
        let aim_m = guidance.aim_waypoint(0.0, there, Vec3::new(0.0, 0.0, 3.0));
        check!((aim_m - expected_m).abs() < 1e-4, "{target_m} m: {aim_m}");
    }
}

/// A waypoint flies as given where nothing says it is the ground: with no known ground, on the
/// ground, before the ground is read, and for a waypoint that isn't finite.
#[test]
fn a_waypoint_flies_as_given_off_the_known_ground() {
    let up = Vec3::new(0.0, 0.0, 3.0);
    let mut unknown = CopterGuidance::new(CopterGuidanceConfig::default());
    unknown.prime(&at(f32::NAN, 0.0));
    let unknown = flying_over(unknown, 3.0);
    let unread = armed_on_ground();
    let mut landed = armed_on_ground();
    guide(&mut landed, &waypoint_at(0.0), &at(0.0, 0.0));
    check!(landed.landed() == Some(true));
    for (case, guidance) in [("unknown", unknown), ("unread", unread), ("landed", landed)] {
        check!(
            guidance.aim_waypoint(0.0, Vec2::zeros(), up) == 0.0,
            "{case}"
        );
    }
    let flying = flying_over(armed_on_ground(), 3.0);
    check!(flying.aim_waypoint(f32::NAN, Vec2::zeros(), up).is_nan());
    for infinite_m in [f32::INFINITY, f32::NEG_INFINITY] {
        check!(flying.aim_waypoint(infinite_m, Vec2::zeros(), up) == infinite_m);
    }
}

/// A vehicle rests over its target once it has stood still well above it for the touchdown hold
/// near the known ground, its target down at the waypoint, and not a tick before. Moving, close to
/// its target, high up, or with anything unknown, it doesn't (#1104).
#[test]
fn rests_over_a_target_only_still_near_the_ground_and_well_above_it() {
    const NAN: f32 = f32::NAN;
    // (case, target m, height m, climb m/s, known ground m, rests), the waypoint held at 0.5 m
    let cases = [
        ("held up", Some(0.5), 0.7, 0.0, Some(0.0), true),
        (
            "climbing back to it",
            Some(0.44),
            0.7,
            0.0,
            Some(0.0),
            false,
        ),
        ("on the slope's end", Some(0.54), 0.7, 0.0, Some(0.0), true),
        ("still coming down", Some(0.6), 0.8, 0.0, Some(0.0), false),
        ("near its target", Some(0.5), 0.58, 0.0, Some(0.0), false),
        ("under its target", Some(0.5), 0.3, 0.0, Some(0.0), false),
        ("under two leashes up", Some(0.5), 1.9, 0.0, Some(0.0), true),
        ("two leashes up", Some(0.5), 2.0, 0.0, Some(0.0), true),
        ("over two leashes up", Some(0.5), 2.1, 0.0, Some(0.0), false),
        ("over a roof", Some(0.5), 0.7, 0.0, Some(-5.0), false),
        (
            "just below the ground",
            Some(0.5),
            0.7,
            0.0,
            Some(2.6),
            true,
        ),
        (
            "far below the ground",
            Some(0.5),
            0.7,
            0.0,
            Some(2.8),
            false,
        ),
        ("slow", Some(0.5), 0.7, -0.09, Some(0.0), true),
        ("sinking", Some(0.5), 0.7, -0.11, Some(0.0), false),
        ("rising", Some(0.5), 0.7, 0.11, Some(0.0), false),
        ("at the speed limit", Some(0.5), 0.7, 0.1, Some(0.0), false),
        ("no target", None, 0.7, 0.0, Some(0.0), false),
        ("no known ground", Some(0.5), 0.7, 0.0, None, false),
        ("NaN target", Some(NAN), 0.7, 0.0, Some(0.0), false),
        ("NaN height", Some(0.5), NAN, 0.0, Some(0.0), false),
        ("NaN climb", Some(0.5), 0.7, NAN, Some(0.0), false),
        (
            "infinite height",
            Some(0.5),
            f32::INFINITY,
            0.0,
            Some(0.0),
            false,
        ),
        (
            "infinite sink",
            Some(0.5),
            0.7,
            f32::NEG_INFINITY,
            Some(0.0),
            false,
        ),
    ];
    for (case, target_m, up_m, climb_mps, known_m, expected) in cases {
        let mut guidance = armed_on_ground();
        guidance.altitude_target_m = target_m;
        guidance.ground.known_ground = known_m.and_then(KnownGround::at);
        guidance.ground.held_s = 0.0; // settled
        let state = at(up_m, climb_mps);
        // The hold is 1 s, 100 ticks; clear of rounding either side.
        for _ in 0..98 {
            let rests = rests_tick(&mut guidance, 0.5, &state);
            check!(!rests, "{case}, early");
        }
        let rests = (0..4)
            .map(|_| rests_tick(&mut guidance, 0.5, &state))
            .last();
        check!(rests == Some(expected), "{case}");
    }
    let mut guidance = armed_on_ground();
    guidance.altitude_target_m = Some(0.5);
    for _ in 0..110 {
        check!(!rests_tick(&mut guidance, NAN, &at(0.7, 0.0)));
    }
}

/// How near the known ground a vehicle standing still may rest on something grows with the leash:
/// two of them, either side (#1104).
#[test]
fn a_rest_reads_within_two_leashes_of_the_ground() {
    // (leash m, height over the known ground m, read)
    let cases = [
        (1.0, 1.5, true),
        (1.0, 3.0, false),
        (2.0, 3.0, true),
        (2.0, -3.0, true),
        (2.0, 5.0, false),
        (0.5, 1.5, false),
    ];
    for (leash_m, up_m, read) in cases {
        let mut guidance = CopterGuidance::new(CopterGuidanceConfig {
            altitude_leash_m: leash_m,
            ..CopterGuidanceConfig::default()
        });
        guidance.prime(&at(0.0, 0.0));
        let target_m = up_m - 0.25;
        guidance.altitude_target_m = Some(target_m);
        let over_m = guidance.still_over_target_m(&at(up_m, 0.0));
        check!(
            over_m == read.then_some(0.25),
            "{leash_m} m leash, {up_m} m up"
        );
    }
}

/// A tick of the rest over a target that has come down to `aim_m`.
fn rests_tick(guidance: &mut CopterGuidance, aim_m: f32, state: &VehicleState) -> bool {
    let arrived = guidance.target_is_at(aim_m);
    let over_m = guidance.still_over_target_m(state).filter(|_| arrived);
    guidance.rests_over_its_target(DT, arrived, over_m)
}

/// A vehicle over its target rests only once that has stood at its aim for the settling time and
/// the touchdown hold, however still it is meanwhile; a target that moves starts both over (#1104).
#[test]
fn nothing_rests_while_the_target_settles() {
    /// Ticks to a rest, clear of rounding: 10 s of settling and the 1 s hold.
    const RESTS_BY: usize = 1105;
    let rests = |guidance: &mut CopterGuidance, up_m: f32, ticks: usize| {
        (0..ticks)
            .map(|_| rests_tick(guidance, 0.5, &at(up_m, 0.0)))
            .last()
            == Some(true)
    };
    let mut guidance = armed_on_ground();
    for moved_m in [Some(0.6), Some(0.4), Some(f32::NAN), None] {
        guidance.altitude_target_m = moved_m;
        check!(!rests(&mut guidance, 0.8, 200), "{moved_m:?}: on its way");
        guidance.altitude_target_m = Some(0.5);
        check!(!rests(&mut guidance, 0.7, RESTS_BY - 10), "{moved_m:?}");
        check!(rests(&mut guidance, 0.7, 10), "{moved_m:?}");
    }
    // Settled on its target, then stopped over it: only the hold is left.
    check!(!rests(&mut guidance, 0.5, RESTS_BY));
    check!(!rests(&mut guidance, 0.7, 95));
    check!(rests(&mut guidance, 0.7, 10));
}

/// Sinks at `sink_mps` for a tick, then stands still, all at `up_m`.
fn hits(guidance: &mut CopterGuidance, sink_mps: f32, up_m: f32) {
    guidance.read_jolt(DT, &at(up_m, -sink_mps));
    guidance.read_jolt(DT, &at(up_m, 0.0));
}

/// A sink that ends still within the jolt's time reads as a hit where it ends; a gentler sink, a
/// slower stop, a climb, or an unknown speed doesn't, however long the ticks are (#1104).
#[test]
fn a_fast_sink_that_stops_at_once_is_a_hit() {
    const INF: f32 = f32::INFINITY;
    const NAN: f32 = f32::NAN;
    // (case, tick s, climb m/s, then climb m/s, for ticks, then climb m/s for a tick, hit)
    let cases = [
        ("a touch", DT, -0.7, -0.2, 5, 0.0, true),
        ("just over the sink", DT, -0.41, -0.2, 0, 0.0, true),
        ("at the sink", DT, -JOLT_MPS, -0.2, 0, 0.0, false),
        ("just under the sink", DT, -0.39, -0.2, 0, 0.0, false),
        ("just inside the time", DT, -0.7, -0.2, 28, 0.0, true),
        ("just past the time", DT, -0.7, -0.2, 30, 0.0, false),
        ("ends slow", DT, -0.7, -0.2, 0, -0.09, true),
        ("ends at the still limit", DT, -0.7, -0.2, 0, -0.1, false),
        ("ends sinking", DT, -0.7, -0.2, 0, -0.11, false),
        ("bounces", DT, -0.7, -0.2, 0, 0.11, false),
        ("still throughout", DT, 0.0, 0.0, 5, 0.0, false),
        ("a climb that stops", DT, 0.7, 0.2, 5, 0.0, false),
        ("infinite sink", DT, -INF, -0.2, 5, 0.0, true),
        ("infinite climb", DT, INF, 0.2, 5, 0.0, false),
        ("NaN sink", DT, NAN, NAN, 5, 0.0, false),
        ("NaN on the way", DT, -0.7, NAN, 5, 0.0, true),
        ("ends NaN", DT, -0.7, -0.2, 5, NAN, false),
        ("ends in an infinite sink", DT, -0.7, -0.2, 5, -INF, false),
        ("ends in an infinite climb", DT, -0.7, -0.2, 5, INF, false),
        ("tiny ticks", 1e-6, -0.7, -0.2, 5, 0.0, true),
        ("a tick inside the time", 0.29, -0.7, -0.2, 0, 0.0, true),
        ("a tick past the time", 0.31, -0.7, -0.2, 0, 0.0, false),
        ("a huge tick", f32::MAX, -0.7, -0.2, 0, 0.0, false),
    ];
    for (case, dt, sinks, slows, ticks, ends, hit) in cases {
        let mut guidance = armed_on_ground();
        guidance.read_jolt(dt, &at(0.7, sinks));
        for _ in 0..ticks {
            guidance.read_jolt(dt, &at(0.7, slows));
        }
        guidance.read_jolt(dt, &at(0.7, ends));
        check!(guidance.ground.hit_at_m == hit.then_some(0.7), "{case}");
    }
}

/// A hit counts while the vehicle stays where it was, over ground below or above 0 m; once it moves
/// off, or its height is unknown, its target settles anew (#1104).
#[test]
fn a_hit_ends_where_the_vehicle_moves_off() {
    // (case, height after the hit less that at it m, stays)
    let cases = [
        ("there", 0.0, true),
        ("just inside, up", 0.09, true),
        ("just inside, down", -0.09, true),
        ("just off, up", 0.11, false),
        ("just off, down", -0.11, false),
        ("NaN", f32::NAN, false),
        ("infinitely high", f32::INFINITY, false),
        ("infinitely low", f32::NEG_INFINITY, false),
    ];
    for hit_m in [0.7, -3.0] {
        for (case, moves_m, stays) in cases {
            let mut guidance = armed_on_ground();
            hits(&mut guidance, 0.7, hit_m);
            // Past the jolt's time, so it can't read a new one.
            for _ in 0..40 {
                guidance.read_jolt(DT, &at(hit_m, 0.0));
            }
            guidance.ground.held_s = 0.5;
            guidance.read_jolt(DT, &at(hit_m + moves_m, 0.0));
            let state = &guidance.ground;
            check!(state.hit_at_m == stays.then_some(hit_m), "{case}, {hit_m}");
            let held_s = if stays { 0.5 } else { -TARGET_SETTLES_S };
            check!(state.held_s == held_s, "{case}, {hit_m}");
        }
    }

    // Exactly as far as it may move, over 0 m, where the difference doesn't round.
    let mut guidance = armed_on_ground();
    guidance.ground.hit_at_m = Some(0.0);
    guidance.read_jolt(DT, &at(RESTS_OVER_TARGET_M, 0.0));
    check!(guidance.ground.hit_at_m == None);
}

/// A vehicle that hit what it stands on rests there after the touchdown hold, with no settling:
/// from the hit, or from when its target is down at the waypoint if that is later (#1104).
#[test]
fn a_hit_rests_without_settling() {
    let ticks_to_rest = |guidance: &mut CopterGuidance| {
        (1..2000).find(|_| rests_tick(guidance, 0.5, &at(0.7, 0.0)))
    };
    let mut guidance = armed_on_ground();
    guidance.altitude_target_m = Some(0.5);
    hits(&mut guidance, 0.7, 0.7);
    let ticks = ticks_to_rest(&mut guidance);
    check!(
        ticks.is_some_and(|ticks| (98..=102).contains(&ticks)),
        "{ticks:?}"
    );

    let mut guidance = armed_on_ground();
    guidance.altitude_target_m = Some(0.6);
    hits(&mut guidance, 0.7, 0.7);
    for _ in 0..200 {
        check!(!rests_tick(&mut guidance, 0.5, &at(0.7, 0.0)));
    }
    guidance.altitude_target_m = Some(0.5);
    let ticks = ticks_to_rest(&mut guidance);
    check!(
        ticks.is_some_and(|ticks| (98..=102).contains(&ticks)),
        "{ticks:?}"
    );

    // Close over its target it doesn't rest, hit or not: the hold doesn't start.
    let mut guidance = armed_on_ground();
    guidance.altitude_target_m = Some(0.5);
    hits(&mut guidance, 0.7, 0.55);
    for _ in 0..3 {
        check!(!rests_tick(&mut guidance, 0.5, &at(0.55, 0.0)));
        check!(guidance.ground.held_s == 0.0);
    }

    // Without a hit, the target settles first.
    let mut guidance = armed_on_ground();
    guidance.altitude_target_m = Some(0.5);
    hits(&mut guidance, 0.3, 0.7);
    let ticks = ticks_to_rest(&mut guidance);
    check!(ticks.is_some_and(|ticks| ticks > 1000), "{ticks:?}");
}

/// Over a low waypoint, a vehicle that hits the ground 0.7 m up climbs off it within 2 s of its
/// target arriving, where one that eases down there waits for the target to settle (#1104).
#[test]
fn a_hit_climbs_off_without_settling() {
    for (sink_mps, by_s, raised) in [(0.7, 6.0, true), (0.3, 6.0, false), (0.3, 16.0, true)] {
        let mut guidance = flying_over(armed_on_ground(), 0.7);
        guide(&mut guidance, &waypoint_at(0.0), &at(0.7, -sink_mps));
        seconds_to_idle(&mut guidance, &waypoint_at(0.0), &at(0.7, 0.0), by_s);
        let known_m = known_ground_m(&guidance);
        let expected_m = if raised { 0.7 } else { 0.0 };
        check!(is(known_m, expected_m), "{sink_mps} m/s, {by_s} s");
    }
}

/// Another flight forgets a hit, and a sink that hasn't ended: a land after one goes down and idles
/// as it would without, and a sink that altitude hold stops in the air isn't a hit (#1104).
#[test]
fn another_flight_forgets_a_hit() {
    let land_idles_after_s = |sink_mps: f32| {
        let mut guidance = flying_over(armed_on_ground(), 0.7);
        guide(&mut guidance, &waypoint_at(0.0), &at(0.7, -sink_mps));
        guide(&mut guidance, &waypoint_at(0.0), &at(0.7, 0.0));
        check!(guidance.ground.hit_at_m.is_some() == (sink_mps > JOLT_MPS));
        guide(&mut guidance, &land(), &at(0.7, 0.0));
        check!(guidance.ground.hit_at_m == None);
        seconds_to_idle(&mut guidance, &land(), &at(0.7, 0.0), 10.0).expect("idles")
    };
    check!(land_idles_after_s(0.7) == land_idles_after_s(0.0));

    for (case, input) in [
        ("altitude hold", hold()),
        ("sticks", flying()),
        ("land", land()),
    ] {
        let mut guidance = flying_over(armed_on_ground(), 0.7);
        guide(&mut guidance, &waypoint_at(0.0), &at(0.7, -0.7));
        guide(&mut guidance, &input, &at(0.7, -0.2));
        guide(&mut guidance, &waypoint_at(0.0), &at(0.7, 0.0));
        check!(guidance.ground.hit_at_m == None, "{case}");
    }
}

/// Anything that moves the vehicle makes the next rest over a target wait out the hold again, and
/// another flight the settling time too (#1104).
#[test]
fn a_rest_over_a_target_starts_over_once_interrupted() {
    let rest = |guidance: &mut CopterGuidance, ticks: usize| {
        guidance.altitude_target_m = Some(0.5);
        guidance.ground.known_ground = KnownGround::at(0.0);
        (0..ticks)
            .map(|_| rests_tick(guidance, 0.5, &at(0.7, 0.0)))
            .last()
            == Some(true)
    };
    /// Ticks the target settles for.
    const SETTLES: usize = 1000;
    type Interrupts = fn(&mut CopterGuidance);
    let ends: [(&str, usize, Interrupts); 5] = [
        ("moved", 0, |guidance| {
            rests_tick(guidance, 0.5, &at(0.7, -0.5));
        }),
        ("sticks", SETTLES, |guidance| {
            guide(guidance, &flying(), &at(0.7, 0.0));
        }),
        ("altitude hold", SETTLES, |guidance| {
            guide(guidance, &hold(), &at(0.7, 0.0));
        }),
        ("land", SETTLES, |guidance| {
            guide(guidance, &land(), &at(0.7, 0.0));
        }),
        ("takeover", SETTLES, |guidance| {
            guidance.take_over_in_flight(&at(0.7, 0.0));
        }),
    ];
    for (case, settles, end) in ends {
        let mut guidance = armed_on_ground();
        check!(rest(&mut guidance, SETTLES + 110), "{case}");
        end(&mut guidance);
        check!(!rest(&mut guidance, settles + 90), "{case}: waits again");
        check!(rest(&mut guidance, 20), "{case}: rests again");
    }
}

/// Holding a waypoint at the ground's height, a vehicle the ground stops 0.2 m over the clearance
/// climbs off to hover the clearance over where it touched, without idling; one hovering at the
/// clearance stays there (#1104).
#[test]
fn an_accidental_touch_climbs_off_to_hover_over_it() {
    for (case, held_m, hover_m) in [("touched", 0.7, 1.2), ("hovering", 0.5, 0.5)] {
        let mut guidance = flying_over(armed_on_ground(), held_m);
        let idle_s = seconds_to_idle(&mut guidance, &waypoint_at(0.0), &at(held_m, 0.0), 20.0);
        check!(idle_s == None, "{case}");
        check!(guidance.landed() == Some(false), "{case}");
        let target_m = guidance.altitude_target_m;
        check!(is(target_m, hover_m), "{case}: {target_m:?}");
    }
}

/// Ground that stops the target's descent early, well over the clearance, reads as a touchdown: a
/// waypoint held off the ground climbs off it, while a land, an altitude-hold push right after such
/// a waypoint, and a waypoint far under the ground idle there (#1104).
#[test]
fn a_touchdown_read_over_a_low_waypoint_climbs_off() {
    let push = ControlInput::AltitudeHold(AltitudeHoldCommand {
        climb: -1.0,
        ..Default::default()
    });
    let cases = [
        ("low waypoint", waypoint_at(0.0), false),
        ("land", land(), true),
        ("push", push, true),
        ("into a valley", waypoint_at(-3.0), true),
    ];
    for (case, input, idles) in cases {
        let mut guidance = flying_over(armed_on_ground(), 1.5);
        guide(&mut guidance, &waypoint_at(0.0), &at(1.5, 0.0));
        let idled = seconds_to_idle(&mut guidance, &input, &at(1.5, 0.0), 10.0).is_some();
        check!(idled == idles, "{case}");
        check!(is(known_ground_m(&guidance), 1.5), "{case}");
        check!(guidance.altitude_target_m.is_none() == idles, "{case}");
    }
}

/// Dragged off a low waypoint along the ground, at the height it hovers at, for the touchdown hold
/// and not a tick before, a vehicle reads as touching. Near its waypoint, holding against the wind,
/// coming back, moving vertically, high up, under its target, over another waypoint, or with
/// anything unknown, it doesn't (#1104).
#[test]
fn a_vehicle_dragged_off_a_low_waypoint_touches_the_ground() {
    const NAN: f32 = f32::NAN;
    const INF: f32 = f32::INFINITY;
    const WAYPOINT_NORTH_M: f32 = 30.0;
    // (case, north of the waypoint m, north m/s, height m, climb m/s, waypoint m, dragged)
    let cases = [
        ("dragged", 2.0, 0.6, 0.5, 0.0, 0.0, true),
        ("dragged the other way", -2.0, -0.6, 0.5, 0.0, 0.0, true),
        ("just off it", 1.1, 0.6, 0.5, 0.0, 0.0, true),
        ("near it", 0.9, 0.6, 0.5, 0.0, 0.0, false),
        ("over it", 0.0, 0.6, 0.5, 0.0, 0.0, false),
        ("slowly", 2.0, 0.4, 0.5, 0.0, 0.0, false),
        ("coming back", 2.0, -0.6, 0.5, 0.0, 0.0, false),
        ("held up", 2.0, 0.6, 0.7, 0.0, 0.0, true),
        ("just under its target", 2.0, 0.6, 0.42, 0.0, 0.0, true),
        ("well under its target", 2.0, 0.6, 0.38, 0.0, 0.0, false),
        ("high up", 2.0, 0.6, 2.1, 0.0, 0.0, false),
        ("sinking", 2.0, 0.6, 0.5, -0.11, 0.0, false),
        ("rising", 2.0, 0.6, 0.5, 0.11, 0.0, false),
        (
            "a waypoint over the clearance",
            2.0,
            0.6,
            0.6,
            0.0,
            0.6,
            false,
        ),
        ("NaN position", NAN, 0.6, 0.5, 0.0, 0.0, false),
        ("NaN speed", 2.0, NAN, 0.5, 0.0, 0.0, false),
        ("NaN height", 2.0, 0.6, NAN, 0.0, 0.0, false),
        ("NaN climb", 2.0, 0.6, 0.5, NAN, 0.0, false),
        ("NaN waypoint", 2.0, 0.6, 0.5, 0.0, NAN, false),
        ("infinitely far", INF, 0.6, 0.5, 0.0, 0.0, false),
        ("infinitely fast", 2.0, INF, 0.5, 0.0, 0.0, false),
        ("infinitely high", 2.0, 0.6, INF, 0.0, 0.0, false),
    ];
    for (case, north_m, north_mps, up_m, climb_mps, waypoint_m, expected) in cases {
        let mut guidance = flying_over(armed_on_ground(), 0.5);
        let aim_m = if waypoint_m > 0.5 { waypoint_m } else { 0.5 };
        guidance.altitude_target_m = Some(aim_m);
        guidance.ground.over_low_waypoint = guidance.lowest_hover_m(waypoint_m).is_some();
        let waypoint = WaypointCommand {
            position_m: Vec2::new(WAYPOINT_NORTH_M, 0.0),
            altitude_m: waypoint_m,
            ..Default::default()
        };
        let mut state = at(up_m, climb_mps);
        state.position_m.x = WAYPOINT_NORTH_M + north_m;
        state.velocity_mps.x = north_mps;
        let mut dragged = |ticks: usize| {
            (0..ticks)
                .map(|_| {
                    let over_m = guidance
                        .still_over_target_m(&state)
                        .filter(|_| guidance.target_is_at(aim_m));
                    guidance.is_dragged_off(DT, over_m, &waypoint, &state)
                })
                .last()
        };
        // The hold is 1 s, 100 ticks; clear of rounding either side.
        check!(dragged(98) == Some(false), "{case}, early");
        check!(dragged(4) == Some(expected), "{case}");
    }
}

/// At exactly the drag's distance, or exactly as far under its target as a hover sags, a vehicle
/// isn't dragged; just past either, it is.
#[test]
fn a_drag_starts_past_its_limits() {
    // (case, north m, over its target m, dragged): heights and distances exact in f32.
    let cases = [
        ("at the distance", DRAGGED_OFF_M, 0.0, false),
        ("past the distance", DRAGGED_OFF_M + 0.01, 0.0, true),
        ("at the sag", 2.0, -RESTS_OVER_TARGET_M, false),
        ("over the sag", 2.0, -RESTS_OVER_TARGET_M + 0.01, true),
    ];
    for (case, north_m, over_m, expected) in cases {
        let mut guidance = flying_over(armed_on_ground(), 0.5);
        guidance.ground.over_low_waypoint = true;
        let mut state = at(0.5, 0.0);
        state.position_m.x = north_m;
        state.velocity_mps.x = 0.75;
        let low = WaypointCommand::default();
        let dragged = (0..102)
            .map(|_| guidance.is_dragged_off(DT, Some(over_m), &low, &state))
            .last();
        check!(dragged == Some(expected), "{case}");
    }
}

/// The drag has to last without a break, and answering it climbs off: the hover rises to the
/// clearance over where the vehicle brushes the ground (#1104).
#[test]
fn a_drag_climbs_off_once_it_has_lasted() {
    let dragged = VehicleState {
        position_m: Vec3::new(2.0, 0.0, 0.5),
        velocity_mps: Vec3::new(0.6, 0.0, 0.0),
        ..at(0.5, 0.0)
    };
    let fly = |guidance: &mut CopterGuidance, state: &VehicleState, ticks: usize| {
        guidance.altitude_target_m = Some(0.5);
        for _ in 0..ticks {
            guide(guidance, &waypoint_at(0.0), state);
        }
    };
    let mut guidance = flying_over(armed_on_ground(), 0.5);
    for _ in 0..3 {
        fly(&mut guidance, &dragged, 60);
        fly(&mut guidance, &at(0.5, 0.0), 1);
    }
    check!(is(known_ground_m(&guidance), 0.0), "broken off");
    // Nor does flight between two low waypoints, or a land, count toward it.
    for between in [hold(), land()] {
        fly(&mut guidance, &dragged, 60);
        guide(&mut guidance, &between, &dragged);
        fly(&mut guidance, &dragged, 60);
        check!(is(known_ground_m(&guidance), 0.0), "{between:?}");
        fly(&mut guidance, &at(0.5, 0.0), 1);
    }
    // Nor does the target's climb back to the hover, when the vehicle hasn't the lift to follow yet.
    for _ in 0..110 {
        guidance.altitude_target_m = Some(0.2);
        guide(&mut guidance, &waypoint_at(0.0), &dragged);
    }
    check!(is(known_ground_m(&guidance), 0.0), "target climbing");
    fly(&mut guidance, &at(0.5, 0.0), 1);
    fly(&mut guidance, &dragged, 110);
    check!(is(known_ground_m(&guidance), 0.5));
    check!(guidance.altitude_target_m > Some(0.5));
}

/// Touches raise the known ground by `max_ground_raise_m` in all: past that the vehicle idles where
/// it touched, so nothing that keeps looking like a touch takes a low hover up without end. At 0 the
/// first one idles (#1104).
#[test]
fn the_raises_end_at_their_most() {
    // (most raise m, where it touches in turn, m, how many climb off)
    let cases: [(f32, [f32; 3], usize); 4] = [
        (2.0, [0.7, 1.4, 2.1], 2),
        (2.0, [0.6, 1.25, 1.95], 3),
        (1.0, [0.7, 1.4, 2.1], 1),
        (0.0, [0.7, 1.4, 2.1], 0),
    ];
    for (max_m, touches_m, climbs) in cases {
        let mut guidance = flying_over(armed_raising(max_m), 0.7);
        let climbed_off = touches_m
            .iter()
            .take_while(|&&up_m| {
                // Held up over the hover it has settled at.
                guidance.altitude_target_m = known_ground_m(&guidance).map(|m| m + 0.5);
                seconds_to_idle(&mut guidance, &waypoint_at(0.0), &at(up_m, 0.0), 20.0).is_none()
            })
            .count();
        check!(climbed_off == climbs, "{max_m} m, {touches_m:?}");
        check!(
            guidance.landed() == Some(climbs < 3),
            "{max_m} m, {touches_m:?}"
        );
        let last_m = touches_m[climbs.min(2)];
        check!(
            is(known_ground_m(&guidance), last_m),
            "{max_m} m, {touches_m:?}"
        );
    }
}

/// The raises count up through any flight, and through a landing read in the air, until the vehicle
/// lands or is primed (#1104).
#[test]
fn the_raises_last_until_a_landing() {
    type Then = fn(&mut CopterGuidance);
    let cases: [(&str, Then, f32, f32); 5] = [
        (
            "sticks",
            |guidance| {
                guide(guidance, &flying(), &at(5.0, 0.0));
            },
            1.5,
            1.5,
        ),
        (
            "taken over",
            |guidance| guidance.take_over_in_flight(&at(5.0, 0.0)),
            1.5,
            1.5,
        ),
        (
            "read landed in the air",
            |guidance| {
                guide(guidance, &flying(), &at(5.0, 0.0));
                seconds_to_idle(guidance, &land(), &at(5.0, 0.0), 5.0);
                check!(guidance.landed() == Some(true));
                check!((0..20).any(|_| !guide(guidance, &land(), &at(5.0, -1.0)).idle()));
            },
            1.5,
            1.5,
        ),
        (
            "landed",
            |guidance| {
                check!(seconds_to_idle(guidance, &land(), &at(1.5, 0.0), 5.0).is_some());
            },
            1.5,
            0.0,
        ),
        ("primed", |guidance| guidance.prime(&at(3.0, 0.0)), 3.0, 0.0),
    ];
    for (case, then, ground_m, raised_m) in cases {
        let mut guidance = flying_over(armed_on_ground(), 1.5);
        seconds_to_idle(&mut guidance, &waypoint_at(0.0), &at(1.5, 0.0), 10.0);
        then(&mut guidance);
        check!(is(known_ground_m(&guidance), ground_m), "{case}");
        let ground = guidance.ground.known_ground;
        check!(is(ground.map(|g| g.raised_m), raised_m), "{case}");
    }
}

/// The ground rises only to a known height above it: not without a known ground, at or under it, or
/// to a height that isn't finite.
#[test]
fn the_ground_rises_only_to_a_known_height_above_it() {
    // (case, known ground m, touched at m, raised)
    let cases = [
        ("over it", Some(-5.0), -4.0, true),
        ("the most over it", Some(-5.0), -3.0, true),
        ("past the most", Some(-5.0), -2.9, false),
        ("on it", Some(-5.0), -5.0, false),
        ("under it", Some(-5.0), -5.5, false),
        ("no known ground", None, 1.0, false),
        ("NaN", Some(-5.0), f32::NAN, false),
        ("infinitely high", Some(-5.0), f32::INFINITY, false),
        ("infinitely low", Some(-5.0), f32::NEG_INFINITY, false),
    ];
    for (case, known_m, up_m, raised) in cases {
        let mut ground = GroundState {
            known_ground: known_m.and_then(KnownGround::at),
            ..Default::default()
        };
        check!(ground.raise_ground(up_m, 2.0) == raised, "{case}");
        let now_m = ground.known_ground.map(KnownGround::altitude_m);
        check!(now_m == if raised { Some(up_m) } else { known_m }, "{case}");
    }
}

/// Over raised ground, waypoints from the leash under where the ground was noted hold the clearance
/// over where the vehicle touched.
#[test]
fn a_low_waypoint_is_held_over_raised_ground() {
    let mut guidance = flying_over(armed_on_ground(), 1.5);
    seconds_to_idle(&mut guidance, &waypoint_at(0.0), &at(1.5, 0.0), 10.0);
    guidance.altitude_target_m = None;
    let rows = [(-1.1, -1.1), (-0.9, 2.0), (1.9, 2.0), (2.1, 2.1)];
    for (waypoint_m, expected_m) in rows {
        let aim_m = guidance.aim_waypoint(waypoint_m, Vec2::zeros(), Vec3::new(0.0, 0.0, 2.0));
        check!((aim_m - expected_m).abs() < 1e-4, "{waypoint_m} m: {aim_m}");
    }
}

/// With no raise left, a touch sinks on to idle though the vehicle shifts a little on the ground;
/// one that moves the ground margin up or down from there wasn't on it, and goes back to its
/// waypoint, as with an unknown height or after another flight (#1104).
#[test]
fn a_touch_with_no_raise_left_sinks_until_the_vehicle_leaves() {
    // (case, height m, climb m/s, sinks on)
    let cases = [
        ("still", 0.7, 0.0, true),
        ("shifting up", 0.9, 0.2, true),
        ("shifting down", 0.5, -0.2, true),
        ("climbing off", 1.0, 0.2, false),
        ("sinking away", 0.4, -0.2, false),
        ("unknown height", f32::NAN, 0.0, false),
        ("infinitely high", f32::INFINITY, 0.0, false),
    ];
    let touched = || {
        let mut guidance = flying_over(armed_raising(0.0), 0.7);
        guidance.altitude_target_m = Some(0.5);
        let low = WaypointCommand::default();
        // 10 s of settling and the 1 s hold.
        for _ in 0..1110 {
            guidance.waypoint_target_m(DT, &low, &at(0.7, 0.0));
        }
        check!(guidance.ground.sinks_from_m == Some(0.7));
        guidance
    };
    let low = WaypointCommand::default();
    for (case, up_m, climb_mps, sinks) in cases {
        let mut guidance = touched();
        let toward_m = guidance.waypoint_target_m(DT, &low, &at(up_m, climb_mps));
        check!(
            (toward_m == f32::NEG_INFINITY) == sinks,
            "{case}: {toward_m}"
        );
        check!(guidance.ground.sinks_from_m.is_some() == sinks, "{case}");
    }
    for input in [land(), hold(), flying()] {
        let mut guidance = touched();
        guide(&mut guidance, &input, &at(0.7, 0.0));
        check!(guidance.ground.sinks_from_m == None, "{input:?}");
    }
}

/// A vehicle that has moved exactly the ground margin from where it touched, up or down, has left
/// it; one a little less far sinks on.
#[test]
fn a_sinking_vehicle_leaves_its_touch_at_the_ground_margin() {
    // (height m, sinks on), touched at 1 m with a 0.25 m margin: exact in f32.
    for (up_m, sinks) in [(1.25, false), (0.75, false), (1.24, true), (0.76, true)] {
        let mut guidance = flying_over(armed_on_ground(), 1.0);
        check!(guidance.ground_margin_m() == 0.25);
        guidance.ground.sinks_from_m = Some(1.0);
        let low = WaypointCommand::default();
        let toward_m = guidance.waypoint_target_m(DT, &low, &at(up_m, 0.0));
        check!(
            (toward_m == f32::NEG_INFINITY) == sinks,
            "{up_m} m: {toward_m}"
        );
    }
}

/// A raise starts the touch cues over and ends a sink, so the vehicle climbs off it.
#[test]
fn a_raise_forgets_the_touch_it_answers() {
    let mut ground = GroundState {
        known_ground: KnownGround::at(0.0),
        grounded_s: 1.0,
        held_s: 1.0,
        dragged_s: 1.0,
        sinks_from_m: Some(0.8),
        ..Default::default()
    };
    check!(ground.raise_ground(0.7, 2.0));
    check!(ground.grounded_s == 0.0);
    check!(ground.held_s == -TARGET_SETTLES_S);
    check!(ground.dragged_s == 0.0);
    check!(ground.sinks_from_m == None);
}

/// Idled where a touch had no raise left, a vehicle sent well up keeps climbing once it is off the
/// ground, though it is still within the ground margin of the touch.
#[test]
fn a_climb_after_a_touch_with_no_raise_left_goes_on_up() {
    let mut guidance = flying_over(armed_raising(0.0), 0.7);
    let idle_s = seconds_to_idle(&mut guidance, &waypoint_at(0.0), &at(0.7, 0.0), 20.0);
    check!(idle_s.is_some());
    check!(guidance.ground.sinks_from_m == Some(0.7));
    guide(&mut guidance, &waypoint_at(3.0), &at(0.7, 0.0));
    guide(&mut guidance, &waypoint_at(3.0), &at(0.75, 0.3));
    check!(guidance.landed() == Some(false));
    let up = WaypointCommand {
        altitude_m: 3.0,
        ..Default::default()
    };
    check!(guidance.waypoint_target_m(DT, &up, &at(0.75, 0.3)) == 3.0);
}

/// An altitude-hold push right after a low waypoint idles on the ground as soon as one right after
/// a high waypoint: only waypoint flight climbs off a touch.
#[test]
fn a_push_after_a_low_waypoint_idles_at_once() {
    let push = ControlInput::AltitudeHold(AltitudeHoldCommand {
        climb: -1.0,
        ..Default::default()
    });
    let idle_after = |waypoint_m: f32| {
        let mut guidance = flying_over(armed_on_ground(), 1.5);
        guide(&mut guidance, &waypoint_at(waypoint_m), &at(1.5, 0.0));
        seconds_to_idle(&mut guidance, &push, &at(1.5, 0.0), 10.0).expect("idles")
    };
    // A climb off and a second touch would take the touchdown hold, 1 s, again.
    check!((idle_after(0.0) - idle_after(6.5)).abs() < 0.5);
}

/// A land from a hover raised by a touch goes down and idles, and the ground it finds is the known
/// ground from then on (#1104).
#[test]
fn a_land_from_a_raised_hover_idles() {
    let mut guidance = flying_over(armed_on_ground(), 0.7);
    seconds_to_idle(&mut guidance, &waypoint_at(0.0), &at(0.7, 0.0), 20.0);
    check!(is(known_ground_m(&guidance), 0.7));
    guide(&mut guidance, &land(), &at(1.2, -0.5));
    let idle_s = seconds_to_idle(&mut guidance, &land(), &at(0.68, 0.0), 5.0);
    check!(idle_s.is_some());
    check!(guidance.landed() == Some(true));
    check!(is(known_ground_m(&guidance), 0.68));
}

/// Down after an accidental touch at 0.7 m with no raise left, only a waypoint past the ground margin over both where
/// it landed and where it now reads lifts it off: a height drifting low doesn't (#1104).
#[test]
fn only_a_waypoint_well_over_where_it_landed_lifts_it_off() {
    // (case, waypoint m, height read m, stays down)
    let cases = [
        ("the held waypoint", 0.0, 0.7, true),
        ("reading low", 0.0, -5.0, true),
        ("reading low under a waypoint near it", 0.9, 0.0, true),
        ("a waypoint near it", 0.94, 0.7, true),
        ("reading high", 1.2, 1.0, true),
        ("a higher waypoint", 1.0, 0.7, false),
        ("a higher waypoint, reading low", 1.0, 0.0, false),
    ];
    for (case, waypoint_m, reads_m, stays) in cases {
        let mut guidance = flying_over(armed_raising(0.0), 0.7);
        seconds_to_idle(&mut guidance, &waypoint_at(0.0), &at(0.7, 0.0), 20.0);
        check!(guidance.landed() == Some(true), "{case}");
        let setpoint = guide(&mut guidance, &waypoint_at(waypoint_m), &at(reads_m, 0.0));
        check!(setpoint.idle() == stays, "{case}");
    }
}

/// `guidance` flying a waypoint, `up_m` high and reading airborne.
fn flying_over(mut guidance: CopterGuidance, up_m: f32) -> CopterGuidance {
    guide(&mut guidance, &flying(), &at(up_m, 0.0));
    guide(&mut guidance, &waypoint_at(up_m + 5.0), &at(up_m, 0.0));
    check!(guidance.landed() == Some(false));
    guidance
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
    check!(known_ground_m(&guidance) == Some(-20.0));
    for _ in 0..12 {
        guide(&mut guidance, &hold(), &at(-20.0, -1.0));
    }
    check!(guidance.landed() == Some(false));
    check!(known_ground_m(&guidance) == Some(0.0));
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
        check!(known_ground_m(&guidance) == Some(0.0), "{armings}");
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
        check!(known_ground_m(&guidance) == Some(0.0), "{height_m} m");
    }
}
