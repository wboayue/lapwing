use approx::assert_relative_eq;
use assert2::check;
use nalgebra::UnitQuaternion;

use super::*;
use crate::guidance::vtol::DEFAULT_FORWARD_PITCH_MAX_RAD;
use crate::{AltitudeHoldCommand, AttitudeCommand, LandCommand, Vec2, Vec3, WaypointCommand};

const DT: f32 = 0.01;
const HIGH_M: f32 = 20.0;
/// Past the default airspeed gate.
const FAST_MPS: f32 = 12.0;
const HEADING_RAD: f32 = 0.3;

/// Level, heading [`HEADING_RAD`], `height_m` above the arming point, flying along the nose at
/// `speed_mps` (ground and air).
fn at(height_m: f32, speed_mps: f32) -> VehicleState {
    banked(height_m, speed_mps, 0.0)
}

/// As [`at`], banked `roll_deg`.
fn banked(height_m: f32, speed_mps: f32, roll_deg: f32) -> VehicleState {
    let (sin, cos) = libm::sincosf(HEADING_RAD);
    VehicleState {
        position_m: Vec3::new(0.0, 0.0, height_m),
        velocity_mps: Vec3::new(cos, sin, 0.0) * speed_mps,
        attitude: UnitQuaternion::from_euler_angles(roll_deg.to_radians(), 0.0, HEADING_RAD),
        heading_rad: HEADING_RAD,
        airspeed_mps: Some(speed_mps),
        ..Default::default()
    }
}

fn hovering() -> VehicleState {
    at(HIGH_M, 0.0)
}

fn fast() -> VehicleState {
    at(HIGH_M, FAST_MPS)
}

/// As [`at`] at [`FAST_MPS`], slowing along its track at the default `back_decel_mps2`, so
/// the back transition keeps the nose level.
fn slowing(height_m: f32) -> VehicleState {
    let state = at(height_m, FAST_MPS);
    let decel_mps2 = LiftTransitionConfig::default().back_decel_mps2;
    VehicleState {
        acceleration_mps2: -state.velocity_mps.normalize() * decel_mps2,
        ..state
    }
}

fn sticks(throttle: f32) -> ControlInput {
    ControlInput::Attitude(AttitudeCommand {
        throttle,
        ..Default::default()
    })
}

/// Primed on the ground below `HIGH_M`.
fn primed() -> QuadPlaneGuidance {
    let mut guidance = QuadPlaneGuidance::new(QuadPlaneGuidanceConfig::default());
    guidance.prime(&at(0.0, 0.0));
    guidance
}

fn mode(guidance: &QuadPlaneGuidance) -> FlightMode {
    guidance
        .flight_mode()
        .map_or(FlightMode::Copter, |report| report.mode)
}

/// Flies `guidance` for `seconds` on `regime` and `input` in `state`, returning the last
/// setpoint.
fn fly(
    guidance: &mut QuadPlaneGuidance,
    seconds: f32,
    regime: FlightRegime,
    input: &ControlInput,
    state: &VehicleState,
) -> Setpoint {
    let ticks = libm::roundf(seconds / DT) as usize;
    (0..ticks)
        .map(|_| guidance.guide(DT, regime, input, state))
        .last()
        .expect("at least one tick")
}

/// `setpoint`'s blend, failing the check for any other.
fn blend_of(setpoint: Setpoint) -> BlendSetpoint {
    check!(matches!(setpoint, Setpoint::Blend(_)), "{setpoint:?}");
    match setpoint {
        Setpoint::Blend(blend) => blend,
        _ => BlendSetpoint::default(),
    }
}

/// Driven through the forward transition on `input`, up to its handoff into `Plane`.
fn in_plane_with(input: &ControlInput) -> QuadPlaneGuidance {
    in_plane_from(0.0, input)
}

/// As [`in_plane_with`], armed on ground at `ground_m`.
fn in_plane_from(ground_m: f32, input: &ControlInput) -> QuadPlaneGuidance {
    let mut guidance = primed();
    guidance.prime(&at(ground_m, 0.0));
    let entered = (0..1000).any(|_| {
        guidance.guide(
            DT,
            FlightRegime::Plane,
            input,
            &at(ground_m + HIGH_M, FAST_MPS),
        );
        mode(&guidance) == FlightMode::Plane
    });
    assert!(entered);
    guidance
}

/// `Copter` flies the hover guidance on the command's input; `Plane` the plane guidance, once
/// the handoff blend is done.
#[test]
fn routes_each_settled_mode_to_its_guidance() {
    let config = QuadPlaneGuidanceConfig::default();
    let input = sticks(0.9);
    let mut hover = CopterGuidance::new(config.hover);
    hover.prime(&at(0.0, 0.0));
    let ours = primed().guide(DT, FlightRegime::Copter, &input, &hovering());
    check!(ours == hover.guide(DT, FlightRegime::Copter, &input, &hovering()));

    let mut guidance = in_plane_with(&input);
    let ours = fly(
        &mut guidance,
        config.transition.handoff_s + 0.05,
        FlightRegime::Plane,
        &input,
        &fast(),
    );
    let alone = PlaneGuidance::new(config.plane).guide(DT, FlightRegime::Plane, &input, &fast());
    check!(ours == alone);
}

/// The forward transition flies a blend: wings level, heading held, the hover side's altitude
/// loop holding the height the transition began at; the pusher on the plane guidance's thrust,
/// rising at most `pusher_slew_per_s` and up to `forward_thrust`; the transition's lift share.
#[test]
fn forward_transition_flies_the_pusher_on_the_plane_thrust() {
    let config = QuadPlaneGuidanceConfig::default().transition;
    let mut guidance = primed();
    let input = sticks(0.6);
    let first = blend_of(guidance.guide(DT, FlightRegime::Plane, &input, &hovering()));
    check!(mode(&guidance) == FlightMode::ToPlane);
    assert_relative_eq!(first.plane.thrust, config.pusher_slew_per_s * DT);
    check!(first.lift_share == 1.0);

    let blend = blend_of(fly(
        &mut guidance,
        1.0,
        FlightRegime::Plane,
        &input,
        &hovering(),
    ));
    check!((blend.hover.roll_rad, blend.plane.roll_rad) == (0.0, 0.0));
    assert_relative_eq!(blend.hover.heading_rad, HEADING_RAD);
    assert_relative_eq!(
        blend.plane.thrust,
        config.pusher_slew_per_s * 1.01,
        epsilon = 1e-4
    );
    // Below the held height the altitude loop asks for more; the transition began at HIGH_M.
    let low = blend_of(guidance.guide(DT, FlightRegime::Plane, &input, &at(HIGH_M - 3.0, 0.0)));
    check!(low.hover.thrust > blend.hover.thrust);

    // The stick's throttle, once reached.
    let blend = blend_of(fly(
        &mut guidance,
        5.0,
        FlightRegime::Plane,
        &input,
        &hovering(),
    ));
    check!(blend.plane.thrust == 0.6);

    // Past the airspeed gate the lift share ramps down.
    let blend = blend_of(fly(
        &mut guidance,
        1.0,
        FlightRegime::Plane,
        &input,
        &fast(),
    ));
    assert_relative_eq!(
        blend.lift_share,
        1.0 - 1.0 / config.lift_ramp_s,
        epsilon = 0.01
    );

    // At most `forward_thrust`.
    let mut capped = QuadPlaneGuidanceConfig::default();
    capped.transition.forward_thrust = 0.4;
    let mut guidance = QuadPlaneGuidance::new(capped);
    guidance.prime(&at(0.0, 0.0));
    let blend = blend_of(fly(
        &mut guidance,
        5.0,
        FlightRegime::Plane,
        &sticks(1.0),
        &hovering(),
    ));
    check!(blend.plane.thrust == 0.4);
}

/// Both sides fly the plane guidance's pitch within ArduPilot's transition limits: 0 below
/// 3 m/s of ground speed, ±3° waiting on airspeed, ±8° on the lift ramp; 0 for rate input.
#[test]
fn forward_pitch_follows_the_plane_within_the_transition_limits() {
    let pitch_stick = |pitch: f32| {
        ControlInput::Attitude(AttitudeCommand {
            throttle: 0.6,
            pitch,
            ..Default::default()
        })
    };
    let rates = ControlInput::Rate(crate::RateCommand {
        throttle: 0.6,
        pitch_rate: 1.0,
        ..Default::default()
    });
    // (case, input, state, ramping, expected pitch in degrees)
    let cases = [
        ("still", pitch_stick(1.0), hovering(), false, 0.0),
        ("moving, up", pitch_stick(1.0), at(HIGH_M, 5.0), false, 3.0),
        (
            "moving, down",
            pitch_stick(-1.0),
            at(HIGH_M, 5.0),
            false,
            -3.0,
        ),
        ("ramping", pitch_stick(1.0), fast(), true, 8.0),
        ("rates", rates, fast(), true, 0.0),
    ];
    for (case, input, state, ramping, pitch_deg) in cases {
        let mut guidance = primed();
        guidance.guide(DT, FlightRegime::Plane, &input, &hovering());
        if ramping {
            guidance.guide(DT, FlightRegime::Plane, &input, &fast());
        }
        let blend = blend_of(guidance.guide(DT, FlightRegime::Plane, &input, &state));
        check!(mode(&guidance) == FlightMode::ToPlane, "{case}");
        check!((blend.lift_share < 1.0) == ramping, "{case}");
        assert_relative_eq!(
            blend.plane.pitch_rad.to_degrees(),
            pitch_deg,
            epsilon = 1e-4
        );
        check!(blend.hover.pitch_rad == blend.plane.pitch_rad, "{case}");
    }
}

/// The forward transition's pitch limits follow the configured
/// [`forward_pitch_max_rad`](LiftTransitionConfig::forward_pitch_max_rad): it waiting, twice it
/// plus 2° on the ramp, still 0 below 3 m/s. (case, limit, state, ramping, expected pitch) in
/// degrees, the pitch stick full up.
#[test]
fn forward_pitch_limits_follow_the_configured_max() {
    let stick = ControlInput::Attitude(AttitudeCommand {
        throttle: 0.6,
        pitch: 1.0,
        ..Default::default()
    });
    let cases = [
        ("still", 5.0, hovering(), false, 0.0),
        ("waiting", 5.0, at(HIGH_M, 5.0), false, 5.0),
        ("ramping", 5.0, fast(), true, 12.0),
        ("waiting, tighter", 1.5, at(HIGH_M, 5.0), false, 1.5),
        ("ramping, tighter", 1.5, fast(), true, 5.0),
    ];
    for (case, max_deg, state, ramping, pitch_deg) in cases {
        let config = QuadPlaneGuidanceConfig {
            transition: LiftTransitionConfig {
                forward_pitch_max_rad: f32::to_radians(max_deg),
                ..LiftTransitionConfig::default()
            },
            ..QuadPlaneGuidanceConfig::default()
        };
        let mut guidance = QuadPlaneGuidance::new(config);
        guidance.prime(&at(0.0, 0.0));
        guidance.guide(DT, FlightRegime::Plane, &stick, &hovering());
        if ramping {
            guidance.guide(DT, FlightRegime::Plane, &stick, &fast());
        }
        let blend = blend_of(guidance.guide(DT, FlightRegime::Plane, &stick, &state));
        check!((blend.lift_share < 1.0) == ramping, "{case}");
        check!(
            (blend.plane.pitch_rad.to_degrees() - pitch_deg).abs() < 1e-3,
            "{case}: {}°",
            blend.plane.pitch_rad.to_degrees()
        );
    }
}

/// The forward transition hands its pitch limits to the plane guidance's energy control:
/// waiting on airspeed pinned nose-down at the 3° limit, its pitch integral doesn't wind, so
/// the lift ramp's wider 8° limit isn't taken at once by the windup (#505).
#[test]
fn forward_transition_keeps_the_energy_control_within_its_limits() {
    let config = QuadPlaneGuidanceConfig {
        transition: LiftTransitionConfig {
            min_airspeed_mps: 6.0,
            ..LiftTransitionConfig::default()
        },
        ..QuadPlaneGuidanceConfig::default()
    };
    let toward = ControlInput::Waypoint(WaypointCommand {
        position_m: Vec2::new(1000.0, 0.0),
        altitude_m: HIGH_M,
        // The least airspeed: the ramp's own pitch for it stays inside 8°.
        cruise_speed_mps: PlaneGuidanceConfig::default().tecs.min_airspeed_mps,
        ..Default::default()
    });
    let mut guidance = QuadPlaneGuidance::new(config);
    guidance.prime(&at(0.0, 0.0));
    // Below the gate, underspeed: the energy control pitches nose-down for airspeed, pinned.
    let waiting = blend_of(fly(
        &mut guidance,
        10.0,
        FlightRegime::Plane,
        &toward,
        &at(HIGH_M, 5.0),
    ));
    assert_relative_eq!(
        waiting.plane.pitch_rad,
        -DEFAULT_FORWARD_PITCH_MAX_RAD,
        epsilon = 1e-6
    );
    // The gate starts the ramp a tick after it's reached.
    let ramping = blend_of(fly(
        &mut guidance,
        2.0 * DT,
        FlightRegime::Plane,
        &toward,
        &at(HIGH_M, 6.0),
    ));
    check!(ramping.lift_share < 1.0);
    // Measured −4.7°, 1.3° inside the band; the integral wound against the plane's own
    // limits takes all 8°.
    check!(ramping.plane.pitch_rad.to_degrees() > -6.0, "{ramping:?}");
}

/// On a waypoint, the forward transition flies the wing toward the altitude it holds, not the
/// waypoint's: a waypoint far below pitches and thrusts as a level one, waiting and on the
/// ramp (#491).
#[test]
fn forward_transition_flies_the_wing_level_toward_a_lower_waypoint() {
    let toward = |altitude_m: f32| {
        ControlInput::Waypoint(WaypointCommand {
            position_m: Vec2::new(1000.0, 0.0),
            altitude_m,
            cruise_speed_mps: FAST_MPS,
            ..Default::default()
        })
    };
    // (case, state the transition flies in, ramping)
    let cases = [
        ("waiting", at(HIGH_M, 5.0), false),
        ("ramping", fast(), true),
    ];
    for (case, state, ramping) in cases {
        let [level, below] = [HIGH_M, HIGH_M - 200.0].map(|altitude_m| {
            let input = toward(altitude_m);
            let mut guidance = primed();
            guidance.guide(DT, FlightRegime::Plane, &input, &hovering());
            let blend = blend_of(fly(&mut guidance, 1.0, FlightRegime::Plane, &input, &state));
            check!(mode(&guidance) == FlightMode::ToPlane, "{case}");
            check!((blend.lift_share < 1.0) == ramping, "{case}");
            blend.plane
        });
        check!(below.pitch_rad == level.pitch_rad, "{case}");
        check!(below.thrust == level.thrust, "{case}");
    }
}

/// The back transition flies a blend with the pusher stopped, both sides level while it slows
/// at `back_decel_mps2`, the hover side holding the height it began at as the lift share ramps
/// up; a `Land` input asks for it.
#[test]
fn back_transition_cuts_the_pusher_and_takes_the_lift_back() {
    let config = QuadPlaneGuidanceConfig::default().transition;
    let land = ControlInput::Land(LandCommand::default());
    let mut guidance = in_plane_with(&sticks(0.6));
    let first = blend_of(guidance.guide(DT, FlightRegime::Plane, &land, &slowing(HIGH_M)));
    check!(mode(&guidance) == FlightMode::ToCopter);
    check!(first.plane == PlaneSetpoint::default());

    let blend = blend_of(fly(
        &mut guidance,
        1.0,
        FlightRegime::Plane,
        &land,
        &slowing(HIGH_M),
    ));
    assert_relative_eq!(blend.lift_share, 1.0 / config.back_ramp_s, epsilon = 1e-3);
    check!((blend.hover.roll_rad, blend.hover.pitch_rad) == (0.0, 0.0));
    let low = blend_of(guidance.guide(DT, FlightRegime::Plane, &land, &slowing(HIGH_M - 3.0)));
    check!(low.hover.thrust > blend.hover.thrust);

    // Slowed below the back speed: copter.
    let slow = at(HIGH_M, config.back_speed_mps - 1.0);
    let setpoint = guidance.guide(DT, FlightRegime::Plane, &land, &slow);
    check!(mode(&guidance) == FlightMode::Copter);
    check!(matches!(setpoint, Setpoint::Attitude(_)));
}

/// A back transition that slows less than `back_decel_mps2` noses up on both sides by the
/// integral of the shortfall, up to `back_pitch_max_rad` (#496), and the next one starts from
/// the pitch flown, level here.
#[test]
fn back_transition_noses_up_while_it_glides() {
    let config = QuadPlaneGuidanceConfig::default().transition;
    let copter = sticks(0.6);
    let mut guidance = in_plane_with(&copter);
    // Not slowing at all: 2 m/s² short, 0.1 rad/s per m/s².
    for (seconds, pitch_rad) in [(0.5, 0.1), (0.5, 0.2), (2.0, 0.3)] {
        let blend = blend_of(fly(
            &mut guidance,
            seconds,
            FlightRegime::Copter,
            &copter,
            &fast(),
        ));
        check!(mode(&guidance) == FlightMode::ToCopter);
        assert_relative_eq!(blend.plane.pitch_rad, pitch_rad, epsilon = 2e-3);
        check!(blend.hover.pitch_rad == blend.plane.pitch_rad);
        check!(blend.hover.roll_rad == 0.0);
    }

    guidance.guide(DT, FlightRegime::Copter, &copter, &at(HIGH_M, 0.0));
    check!(mode(&guidance) == FlightMode::Copter);
    let entered = (0..1000).any(|_| {
        guidance.guide(DT, FlightRegime::Plane, &copter, &fast());
        mode(&guidance) == FlightMode::Plane
    });
    check!(entered);
    let first = blend_of(guidance.guide(DT, FlightRegime::Copter, &copter, &fast()));
    let one_tick_rad = config.back_decel_i * config.back_decel_mps2 * DT;
    assert_relative_eq!(first.plane.pitch_rad, one_tick_rad, epsilon = 1e-6);
}

/// The back transition goes on from the pitch the vehicle arrives at, up to the configured limit,
/// whether plane flight or a canceled forward transition begins it (#1152).
#[test]
fn back_transition_starts_from_the_pitch_flown() {
    let mut config = QuadPlaneGuidanceConfig::default();
    config.transition.back_pitch_max_rad = 0.15;
    config.transition.cancel_speed_mps = FAST_MPS - 1.0;
    let copter = sticks(0.6);
    // (pitch flown, pitch the back transition begins with), slowing at the target, in radians.
    for (flown_rad, begun_rad) in [(0.1, 0.1), (-0.1, 0.0), (0.25, 0.15)] {
        let pitched = VehicleState {
            attitude: UnitQuaternion::from_euler_angles(0.0, flown_rad, HEADING_RAD),
            ..slowing(HIGH_M)
        };
        for from in [FlightMode::Plane, FlightMode::ToPlane] {
            let mut guidance = QuadPlaneGuidance::new(config);
            guidance.prime(&at(0.0, 0.0));
            let entered = (0..1000).any(|_| {
                guidance.guide(DT, FlightRegime::Plane, &copter, &fast());
                mode(&guidance) == from
            });
            check!(entered);
            let blend = blend_of(guidance.guide(DT, FlightRegime::Copter, &copter, &pitched));
            check!(mode(&guidance) == FlightMode::ToCopter);
            assert_relative_eq!(blend.plane.pitch_rad, begun_rad, epsilon = 1e-4);
            check!(blend.hover.pitch_rad == blend.plane.pitch_rad);
            check!(blend.plane.thrust == 0.0);
        }
    }
}

/// Copter flight after a back transition starts its lateral loop from what the vehicle flies
/// then, so how fast the back transition was doesn't change what it asks for (#1152).
#[test]
fn copter_flight_starts_afresh_after_the_back_transition() {
    let target = far_ahead();
    let [from_slow, from_fast] = [FAST_MPS, 3.0 * FAST_MPS].map(|speed_mps| {
        let mut guidance = in_plane_with(&target);
        fly(
            &mut guidance,
            1.0,
            FlightRegime::Copter,
            &target,
            &at(HIGH_M, speed_mps),
        );
        check!(mode(&guidance) == FlightMode::ToCopter);
        let setpoint = guidance.guide(DT, FlightRegime::Copter, &target, &at(HIGH_M, 4.0));
        check!(mode(&guidance) == FlightMode::Copter);
        match setpoint {
            Setpoint::Attitude(attitude) => (attitude.roll_rad, attitude.pitch_rad),
            _ => (f32::NAN, f32::NAN),
        }
    });
    check!(from_fast == from_slow);
}

/// The same after a forward transition given up straight to copter flight: how the leg before it
/// flew doesn't change what the next one asks for (#1152).
#[test]
fn copter_flight_starts_afresh_after_a_forward_transition_given_up() {
    let target = far_ahead();
    let [from_still, from_leg] = [0.0, 3.0].map(|speed_mps| {
        let mut guidance = primed();
        let before = at(HIGH_M, speed_mps);
        fly(&mut guidance, 1.0, FlightRegime::Copter, &target, &before);
        let now = at(HIGH_M, 4.0);
        guidance.guide(DT, FlightRegime::Plane, &target, &now);
        check!(mode(&guidance) == FlightMode::ToPlane);
        let setpoint = guidance.guide(DT, FlightRegime::Copter, &target, &now);
        check!(mode(&guidance) == FlightMode::Copter);
        match setpoint {
            Setpoint::Attitude(attitude) => (attitude.roll_rad, attitude.pitch_rad),
            _ => (f32::NAN, f32::NAN),
        }
    });
    check!(from_leg == from_still);
}

/// A canceled forward transition slows down at the altitude the transition held, not at the one it
/// had sunk to: begun higher up, it asks for more lift (#1152).
#[test]
fn a_canceled_transition_keeps_the_altitude_it_held() {
    let mut config = QuadPlaneGuidanceConfig::default();
    config.transition.cancel_speed_mps = FAST_MPS - 1.0;
    let copter = sticks(0.6);
    let [level, sunk] = [HIGH_M, HIGH_M + 2.0].map(|held_m| {
        let mut guidance = QuadPlaneGuidance::new(config);
        guidance.prime(&at(0.0, 0.0));
        guidance.guide(DT, FlightRegime::Plane, &copter, &at(held_m, FAST_MPS));
        check!(mode(&guidance) == FlightMode::ToPlane);
        let blend = blend_of(guidance.guide(DT, FlightRegime::Copter, &copter, &fast()));
        check!(mode(&guidance) == FlightMode::ToCopter);
        blend.hover.thrust
    });
    check!(sunk > level + 0.01, "{sunk} {level}");
}

/// Plane flight holds the transition's altitude for `plane_hold_s`, then flies the waypoint's:
/// until then one far below flies as a level one (#1152). Off, it flies it at once.
#[test]
fn plane_flight_holds_the_transition_altitude_first() {
    let toward = |altitude_m: f32| {
        ControlInput::Waypoint(WaypointCommand {
            position_m: Vec2::new(1000.0, 0.0),
            altitude_m,
            cruise_speed_mps: FAST_MPS,
            ..Default::default()
        })
    };
    // (hold, seconds into plane flight, whether the waypoint below flies as the level one)
    for (plane_hold_s, seconds, level) in [(2.0, 1.9, true), (2.0, 2.5, false), (0.0, 0.1, false)] {
        let [at_height, below] = [HIGH_M, HIGH_M - 15.0].map(|altitude_m| {
            let input = toward(altitude_m);
            let mut guidance = primed();
            guidance
                .set_param("TRAN_FW_HOLD", plane_hold_s)
                .expect("a param");
            let entered = (0..1000).any(|_| {
                guidance.guide(DT, FlightRegime::Plane, &input, &fast());
                mode(&guidance) == FlightMode::Plane
            });
            check!(entered);
            fly(&mut guidance, seconds, FlightRegime::Plane, &input, &fast())
        });
        check!(
            (below == at_height) == level,
            "{plane_hold_s} s, {seconds} s in"
        );
    }
}

/// Plane flight brings its pitch in from the pitch flown over `plane_pitch_ease_s`, each time it is
/// entered (#1152).
#[test]
fn plane_flight_eases_its_pitch_in() {
    const FLOWN_RAD: f32 = -0.05;
    let climb = ControlInput::Waypoint(WaypointCommand {
        position_m: Vec2::new(1000.0, 0.0),
        altitude_m: HIGH_M + 50.0,
        cruise_speed_mps: FAST_MPS,
        ..Default::default()
    });
    let pitched = VehicleState {
        attitude: UnitQuaternion::from_euler_angles(0.0, FLOWN_RAD, HEADING_RAD),
        ..fast()
    };
    let plane_pitch_rad = |setpoint: Setpoint| match setpoint {
        Setpoint::Plane(plane) => plane.pitch_rad,
        _ => f32::NAN,
    };
    let [eased, at_once] = [1.0, 0.0].map(|ease_s| {
        let mut guidance = primed();
        guidance.set_param("TRAN_FW_EASE", ease_s).expect("a param");
        let first = (0..1000)
            .find_map(|_| {
                let setpoint = guidance.guide(DT, FlightRegime::Plane, &climb, &pitched);
                (mode(&guidance) == FlightMode::Plane).then(|| plane_pitch_rad(setpoint))
            })
            .expect("enters Plane");
        let later = fly(&mut guidance, 1.1, FlightRegime::Plane, &climb, &pitched);
        (first, plane_pitch_rad(later))
    });
    // The demand is far enough from the pitch flown to tell the two apart.
    check!(at_once.0 - FLOWN_RAD > 0.02);
    assert_relative_eq!(
        eased.0,
        FLOWN_RAD + (at_once.0 - FLOWN_RAD) * DT,
        epsilon = 1e-4
    );
    check!(eased.1 == at_once.1);

    // Rate sticks ask for no pitch to ease.
    let sticks = ControlInput::Rate(crate::RateCommand {
        throttle: 0.5,
        roll_rate: 0.0,
        pitch_rate: 0.5,
        yaw_rate: 0.0,
    });
    let setpoint = in_plane_with(&climb).guide(DT, FlightRegime::Plane, &sticks, &fast());
    check!(let Setpoint::PlaneRate(_) = setpoint);
}

/// Copter legs speed up and brake at the quadplane's own limits, not the copter's.
#[test]
fn copter_legs_default_to_the_quadplane_limits() {
    let lateral = QuadPlaneGuidanceConfig::default().hover.lateral;
    check!(lateral.max_accel_mps2 == DEFAULT_LEG_ACCEL_MPS2);
    check!(lateral.max_jerk_mps3 == DEFAULT_LEG_JERK_MPS3);
}

/// The back transition primes the hover guidance: it holds the heading the plane flew in on,
/// not the one it left the hover with.
#[test]
fn back_transition_holds_the_heading_it_arrives_on() {
    let mut guidance = in_plane_with(&sticks(0.6));
    let turned = VehicleState {
        heading_rad: 1.2,
        attitude: UnitQuaternion::from_euler_angles(0.0, 0.0, 1.2),
        ..fast()
    };
    let blend = blend_of(guidance.guide(DT, FlightRegime::Copter, &sticks(0.6), &turned));
    assert_relative_eq!(blend.hover.heading_rad, 1.2);
}

/// Taking `Plane` back from the back transition, the pusher's thrust blends from its stop to
/// the plane guidance's over `handoff_s`, then follows it.
#[test]
fn plane_handoff_blends_the_pusher_thrust() {
    let handoff_s = QuadPlaneGuidanceConfig::default().transition.handoff_s;
    let offboard = ControlInput::AbsoluteAttitude(crate::AbsoluteAttitudeCommand {
        thrust: 0.4,
        ..Default::default()
    });
    let mut guidance = in_plane_with(&offboard);
    let back = blend_of(guidance.guide(DT, FlightRegime::Copter, &offboard, &fast()));
    check!(back.plane.thrust == 0.0);
    let mid = fly(
        &mut guidance,
        handoff_s / 2.0,
        FlightRegime::Plane,
        &offboard,
        &fast(),
    );
    check!(mode(&guidance) == FlightMode::Plane);
    assert_relative_eq!(mid.thrust(), 0.2, epsilon = 0.01);
    let done = fly(
        &mut guidance,
        handoff_s,
        FlightRegime::Plane,
        &offboard,
        &fast(),
    );
    check!(done.thrust() == 0.4);
}

/// A bank past the limit cuts a transition short: forward aborts to copter and reports the
/// roll error; back completes to copter. Within the limit, or outside a transition, nothing.
#[test]
fn bank_past_the_limit_cuts_transitions_short() {
    let limit_deg = QuadPlaneGuidanceConfig::default()
        .transition
        .roll_limit_rad
        .to_degrees();
    let input = sticks(0.6);
    let over = banked(HIGH_M, FAST_MPS, limit_deg + 5.0);
    let within = banked(HIGH_M, FAST_MPS, limit_deg - 5.0);

    let mut guidance = primed();
    guidance.guide(DT, FlightRegime::Plane, &input, &hovering());
    guidance.guide(DT, FlightRegime::Plane, &input, &within);
    check!(mode(&guidance) == FlightMode::ToPlane);
    guidance.guide(DT, FlightRegime::Plane, &input, &over);
    check!(guidance.flight_mode().and_then(|r| r.refusal) == Some(ModeRefusal::RollError));
    check!(mode(&guidance) == FlightMode::Copter);

    let mut guidance = in_plane_with(&input);
    guidance.guide(DT, FlightRegime::Plane, &input, &over);
    check!(mode(&guidance) == FlightMode::Plane);
    guidance.guide(DT, FlightRegime::Copter, &input, &within);
    check!(mode(&guidance) == FlightMode::ToCopter);
    guidance.guide(DT, FlightRegime::Copter, &input, &over);
    check!(mode(&guidance) == FlightMode::Copter);
}

/// Saturation comes from the plane side in `Plane`, the hover side otherwise.
#[test]
fn saturation_from_the_side_that_flew() {
    let mut guidance = primed();
    let full = sticks(1.0);
    // A forward transition far below its held height: the altitude loop clips at full thrust.
    guidance.guide(DT, FlightRegime::Plane, &full, &hovering());
    guidance.guide(DT, FlightRegime::Plane, &full, &at(HIGH_M - 50.0, 0.0));
    check!(guidance.saturation().thrust);

    let mut guidance = in_plane_with(&full);
    guidance.guide(DT, FlightRegime::Plane, &full, &fast());
    check!(guidance.saturation() == Saturation::default());
}

/// `prime` returns to copter, its pusher stopped.
#[test]
fn prime_returns_to_copter() {
    let mut guidance = in_plane_with(&sticks(0.6));
    guidance.prime(&at(0.0, 0.0));
    check!(mode(&guidance) == FlightMode::Copter);
    let setpoint = guidance.guide(DT, FlightRegime::Plane, &sticks(0.6), &at(HIGH_M, 0.0));
    check!(blend_of(setpoint).plane.thrust < 0.01);
}

/// Forward thrust at `gain`, the default pitch limit.
fn with_forward(gain: f32) -> QuadPlaneGuidance {
    let mut config = QuadPlaneGuidanceConfig {
        forward: ForwardThrustConfig {
            gain,
            ..ForwardThrustConfig::default()
        },
        ..QuadPlaneGuidanceConfig::default()
    };
    // The hover's first lateral run flown at once, so one tick shows its nose-down pitch.
    config.hover.tilt_ramp_share = 0.0;
    config.hover.lateral.max_jerk_mps3 = 0.0;
    let mut guidance = QuadPlaneGuidance::new(config);
    guidance.prime(&at(0.0, 0.0));
    guidance
}

/// A waypoint 100 m ahead along the heading, at [`HIGH_M`]: the hover pitches nose down.
fn far_ahead() -> ControlInput {
    let (sin, cos) = libm::sincosf(HEADING_RAD);
    ControlInput::Waypoint(WaypointCommand {
        position_m: Vec2::new(cos, sin) * 100.0,
        altitude_m: HIGH_M,
        ..Default::default()
    })
}

/// In `Copter` with forward thrust on, a waypoint or land flies a blend at full lift share:
/// the hover's attitude with its nose-down pitch held to the limit, the plane side at that roll
/// and pitch, the pusher on the rest. Sticks, and forward thrust off, fly the hover alone.
#[test]
fn copter_flight_hands_nose_down_pitch_to_the_pusher() {
    let land = ControlInput::Land(LandCommand {
        position_m: Vec2::new(100.0, 0.0),
    });
    let limit_rad = ForwardThrustConfig::default().pitch_limit_rad;
    // (case, gain, input, blended)
    let cases = [
        ("waypoint", 1.2, far_ahead(), true),
        ("land", 1.2, land, true),
        ("sticks", 1.2, sticks(0.6), false),
        ("off", 0.0, far_ahead(), false),
    ];
    for (case, gain, input, blended) in cases {
        let mut guidance = with_forward(gain);
        let setpoint = guidance.guide(DT, FlightRegime::Copter, &input, &hovering());
        let alone = with_forward(0.0).guide(DT, FlightRegime::Copter, &input, &hovering());
        check!(mode(&guidance) == FlightMode::Copter, "{case}");
        if !blended {
            check!(setpoint == alone, "{case}");
            continue;
        }
        let Setpoint::Attitude(hover) = alone else {
            panic!("{case}: {alone:?}");
        };
        check!(hover.pitch_rad < -limit_rad, "{case}: {hover:?}");
        let split = ForwardThrust::new(guidance.config().forward).split(hover.pitch_rad);
        let blend = blend_of(setpoint);
        check!(blend.lift_share == 1.0, "{case}");
        check!(
            blend.hover
                == AttitudeSetpoint {
                    pitch_rad: -limit_rad,
                    ..hover
                },
            "{case}"
        );
        check!(blend.plane.roll_rad == hover.roll_rad, "{case}");
        check!(blend.plane.pitch_rad == -limit_rad, "{case}");
        check!(blend.plane.thrust == split.thrust, "{case}");
        check!(blend.plane.thrust > 0.0, "{case}");
    }
}

/// Params chain hover, plane, transition, forward thrust; a write lands in its part and in `config()`, and an
/// invalid config changes nothing.
#[test]
fn params_and_config_chain_the_parts() {
    let mut guidance = primed();
    check!(guidance.param_name(0) == Some("GUID_ALT_P"));
    check!(guidance.set_param("TRAN_PSH_SLEW", 0.5).is_ok());
    check!(guidance.config().transition.pusher_slew_per_s == 0.5);
    check!(guidance.set_param("PGUID_CRUISE", 0.4).is_ok());
    check!(guidance.config().plane.cruise_thrust == 0.4);
    check!(guidance.param_at(guidance.param_count()).is_none());
    check!(guidance.set_param("TRAN_FW_THR", 2.0).is_err());
    check!(guidance.set_param("FWD_THR_GAIN", 1.2).is_ok());
    check!(guidance.config().forward.gain == 1.2);
    check!(guidance.param("FWD_PIT_LIM").is_some());
    check!(guidance.set_param("FWD_PIT_LIM", 90.0).is_err());
    check!(guidance.set_param("LANDRET_SPD", 7.0).is_ok());
    check!(guidance.config().land_return.speed_mps == 7.0);
    check!(guidance.set_param("LANDRET_SPD", 0.0).is_err());
    check!(guidance.set_param("GNDCHK_PUSH", 0.4).is_ok());
    check!(guidance.config().ground_check.push_share == 0.4);
    check!(guidance.set_param("GNDCHK_PUSH", 1.0).is_err());

    let mut bad = *guidance.config();
    bad.transition.lift_ramp_s = 0.0;
    let error = guidance
        .set_config(bad)
        .map_err(|e| e.sections().collect::<Vec<_>>());
    check!(error == Err(vec!["transition"]));
    check!(guidance.config().transition.lift_ramp_s > 0.0);
    let mut bad = *guidance.config();
    bad.forward.gain = -1.0;
    let error = guidance
        .set_config(bad)
        .map_err(|e| e.sections().collect::<Vec<_>>());
    check!(error == Err(vec!["forward"]));
    let mut bad = *guidance.config();
    bad.off_nose.speed_mps = -1.0;
    let error = guidance
        .set_config(bad)
        .map_err(|e| e.sections().collect::<Vec<_>>());
    check!(error == Err(vec!["off_nose"]));
    let mut bad = *guidance.config();
    bad.land_return.margin_s = -1.0;
    let error = guidance
        .set_config(bad)
        .map_err(|e| e.sections().collect::<Vec<_>>());
    check!(error == Err(vec!["land_return"]));
    let mut bad = *guidance.config();
    bad.ground_check.still_s = 0.0;
    let error = guidance
        .set_config(bad)
        .map_err(|e| e.sections().collect::<Vec<_>>());
    check!(error == Err(vec!["ground_check"]));
    let mut good = *guidance.config();
    good.transition.handoff_s = 1.0;
    good.land_return.speed_mps = 6.0;
    good.ground_check.push_s = 0.4;
    check!(guidance.set_config(good).is_ok());
    check!(*guidance.config() == good);
    check!(guidance.param("LANDRET_SPD") == Some(6.0));
    check!(guidance.param("GNDCHK_PUSH_S") == Some(0.4));
}

#[test]
#[should_panic(expected = "invalid QuadPlaneGuidanceConfig")]
fn rejects_an_invalid_config() {
    let mut config = QuadPlaneGuidanceConfig::default();
    config.transition.forward_thrust = 2.0;
    QuadPlaneGuidance::new(config);
}

/// Entering `Plane` out of the forward transition, the plane guidance starts fresh: its first
/// setpoint's pitch is a newly primed plane guidance's on the same input and state, not what
/// its total energy control built flying the transition from no airspeed (#454: the X-Plane
/// Alia entered at full nose-down and dove 90 m).
#[test]
fn plane_guidance_starts_fresh_entering_plane() {
    let mut config = QuadPlaneGuidanceConfig::default();
    // The plane guidance's own pitch, not eased in.
    config.transition.plane_pitch_ease_s = 0.0;
    let climb = ControlInput::Waypoint(WaypointCommand {
        position_m: Vec2::new(500.0, 0.0),
        velocity_mps: Some(Vec2::new(FAST_MPS, 0.0)),
        altitude_m: HIGH_M + 10.0,
        cruise_speed_mps: FAST_MPS + 3.0,
        heading_rad: None,
        next_position_m: None,
    });
    let mut guidance = QuadPlaneGuidance::new(config);
    guidance.prime(&at(0.0, 0.0));
    // Slow first: the plane guidance flies the transition with no airspeed.
    fly(&mut guidance, 2.0, FlightRegime::Plane, &climb, &hovering());
    check!(mode(&guidance) == FlightMode::ToPlane);
    let entry = (0..1000)
        .find_map(|_| {
            let setpoint = guidance.guide(DT, FlightRegime::Plane, &climb, &fast());
            (mode(&guidance) == FlightMode::Plane).then_some(setpoint)
        })
        .expect("enters Plane");
    let Setpoint::Plane(entry) = entry else {
        panic!("plane flight gives a plane setpoint: {entry:?}");
    };

    let mut fresh = PlaneGuidance::new(config.plane);
    fresh.prime(&fast());
    let Setpoint::Plane(expected) = fresh.guide(DT, FlightRegime::Plane, &climb, &fast()) else {
        panic!("waypoints give plane attitudes");
    };
    assert_relative_eq!(entry.pitch_rad, expected.pitch_rad, epsilon = 1e-6);
}

/// No part's param is disarmed only, so the composite reports none, past its last included.
/// Which part answers is `params::requires_disarmed_in`'s, tested there.
#[test]
fn quadplane_guidance_reports_no_disarmed_only_params() {
    let composite = primed();
    let disarmed_only: Vec<usize> = (0..=composite.param_count())
        .filter(|&i| composite.requires_disarmed(i))
        .collect();
    check!(disarmed_only.is_empty());
}

/// A config error names every section it sits in: the hover's altitude and lateral loops and
/// the plane's TECS (#1015).
#[test]
fn validate_names_the_full_path_of_a_bad_value() {
    type Corrupt = fn(&mut QuadPlaneGuidanceConfig);
    // (corrupt, path)
    let cases: [(Corrupt, &str); 3] = [
        (
            |c| c.hover.altitude.gains.p = -1.0,
            "hover.altitude.gains.p must be non-negative and finite",
        ),
        (
            |c| c.hover.lateral.velocity.p = -1.0,
            "hover.lateral.velocity.p must be non-negative and finite",
        ),
        (
            |c| c.plane.tecs.time_constant_s = -1.0,
            "plane.tecs.time_constant_s must be positive and finite",
        ),
    ];
    for (corrupt, path) in cases {
        let mut config = QuadPlaneGuidanceConfig::default();
        corrupt(&mut config);
        let error = config.validate().expect_err(path);
        check!(error.to_string() == path);
    }
}

/// Handed back by the wing at the height it armed at, the hover side reads airborne and flies
/// its rotors, though nothing asks them up (#1067).
#[test]
fn the_wing_hands_over_to_a_hover_in_flight() {
    let hold = ControlInput::AltitudeHold(AltitudeHoldCommand::default());
    let mut guidance = in_plane_with(&sticks(0.6));
    fly(
        &mut guidance,
        60.0,
        FlightRegime::Copter,
        &hold,
        &at(0.0, 20.0),
    );
    check!(mode(&guidance) == FlightMode::Copter);
    check!(guidance.landed() == Some(false));
}

/// Handed back standing on the ground, as after a landing on the wing, the hover side reads
/// landed and idles. Moving, falling, wing-borne into a wind that stops it over the ground, or at
/// an unknown speed, it reads airborne.
#[test]
fn a_quadplane_standing_in_plane_flight_hands_over_to_an_idle_hover() {
    let hold = ControlInput::AltitudeHold(AltitudeHoldCommand::default());
    let gate_mps = QuadPlaneGuidanceConfig::default()
        .transition
        .min_airspeed_mps;
    let crossing_mps = QuadPlaneGuidanceConfig::default()
        .hover
        .ground
        .max_horizontal_mps;
    let still = Vec3::zeros();
    // (case, velocity in m/s, airspeed in m/s, stands)
    let rows = [
        ("still", still, Some(0.0), true),
        ("still in a breeze", still, Some(0.4 * gate_mps), true),
        ("held up in a wind", still, Some(0.6 * gate_mps), false),
        // Exactly at each limit: the products and the norm are exact.
        ("at the airspeed limit", still, Some(0.5 * gate_mps), false),
        (
            "at the speed limit",
            Vec3::new(crossing_mps, 0.0, 0.0),
            Some(0.0),
            false,
        ),
        ("crossing", Vec3::new(2.0, 0.0, 0.0), Some(2.0), false),
        ("falling", Vec3::new(0.0, 0.0, -2.0), Some(2.0), false),
        ("no airspeed", still, None, false),
        ("unknown airspeed", still, Some(f32::NAN), false),
        ("infinite airspeed", still, Some(f32::INFINITY), false),
        (
            "unknown speed",
            Vec3::new(f32::NAN, 0.0, 0.0),
            Some(0.0),
            false,
        ),
        (
            "infinite speed",
            Vec3::new(0.0, 0.0, f32::INFINITY),
            Some(0.0),
            false,
        ),
    ];
    for (case, velocity_mps, airspeed_mps, stands) in rows {
        let mut guidance = in_plane_with(&sticks(0.6));
        let state = VehicleState {
            velocity_mps,
            airspeed_mps,
            ..at(0.0, 0.0)
        };
        guidance.guide(DT, FlightRegime::Copter, &hold, &state);
        check!(mode(&guidance) == FlightMode::ToCopter, "{case}");
        check!(guidance.landed() == Some(stands), "{case}");
        if stands {
            let setpoint = fly(&mut guidance, 60.0, FlightRegime::Copter, &hold, &state);
            check!(mode(&guidance) == FlightMode::Copter, "{case}");
            check!(setpoint.idle(), "{case}: {setpoint:?}");
        }
    }
}

/// A quadplane still over the ground, its airspeed sensor reading 0, stands only near the height
/// it last stood at: a headwind can hold it still in the air.
#[test]
fn a_quadplane_stands_only_near_its_known_ground() {
    let hold = ControlInput::AltitudeHold(AltitudeHoldCommand::default());
    // (height over the ground it armed on in m, stands): `airborne_height_m` is 1 m
    let rows = [
        (0.9, true),
        (-0.9, true),
        (1.0, true),
        (1.1, false),
        (-1.1, false),
        (-20.0, false),
        (60.0, false),
        (f32::NAN, false),
        (f32::INFINITY, false),
    ];
    for ground_m in [0.0, 50.0, -50.0] {
        for (height_m, stands) in rows {
            let mut guidance = in_plane_from(ground_m, &sticks(0.6));
            let state = at(ground_m + height_m, 0.0);
            guidance.guide(DT, FlightRegime::Copter, &hold, &state);
            check!(
                mode(&guidance) == FlightMode::ToCopter,
                "{height_m} m over {ground_m} m"
            );
            check!(
                guidance.landed() == Some(stands),
                "{height_m} m over {ground_m} m"
            );
        }
    }
}

/// A land on a quadplane's rotors has no check of its own to end on, so it reports none: "not down"
/// would keep a landed one armed (#1125).
#[test]
fn a_land_leaves_the_touchdown_to_the_commander() {
    let mut guidance = primed();
    let land = ControlInput::Land(LandCommand::default());
    for _ in 0..1000 {
        guidance.guide(DT, FlightRegime::Copter, &land, &VehicleState::default());
    }
    check!(guidance.touched_down() == None);
}

/// The quadplane's wing may carry it outside `Copter`, and in it from half the transition's
/// least airspeed (4.5 m/s of 9). An unknown airspeed counts once it has left hover (#1068).
#[test]
fn the_wing_may_carry_from_half_its_least_airspeed() {
    let hold = ControlInput::AltitudeHold(AltitudeHoldCommand::default());
    let (nan, inf) = (f32::NAN, f32::INFINITY);
    // (case, airspeed in m/s, may carry having never left hover, and once back from the wing)
    let rows = [
        ("still", Some(0.0), false, false),
        ("just under", Some(4.4), false, false),
        ("at the limit", Some(4.5), true, true),
        ("just over", Some(4.6), true, true),
        ("infinite", Some(inf), true, true),
        ("negative infinity", Some(-inf), false, true),
        ("negative", Some(-1.0), false, true),
        ("NaN", Some(nan), false, true),
        ("none", None, false, true),
    ];
    for (case, airspeed_mps, hovering, back) in rows {
        let state = VehicleState {
            airspeed_mps,
            ..at(HIGH_M, 0.0)
        };
        let mut never_left = primed();
        fly(&mut never_left, 1.0, FlightRegime::Copter, &hold, &state);
        check!(never_left.wing_may_carry() == hovering, "{case}: hovering");

        let mut returned = in_plane_with(&sticks(0.6));
        check!(returned.wing_may_carry(), "{case}: in Plane");
        returned.guide(DT, FlightRegime::Copter, &hold, &state);
        check!(mode(&returned) == FlightMode::ToCopter, "{case}");
        check!(returned.wing_may_carry(), "{case}: in ToCopter");
        fly(&mut returned, 60.0, FlightRegime::Copter, &hold, &state);
        check!(mode(&returned) == FlightMode::Copter, "{case}");
        check!(returned.wing_may_carry() == back, "{case}: back in hover");

        // Armed again, it hasn't left hover; nor does the last flight's wing carry it.
        returned.prime(&at(0.0, 0.0));
        check!(!returned.wing_may_carry(), "{case}: primed");
        fly(&mut returned, 1.0, FlightRegime::Copter, &hold, &state);
        check!(returned.wing_may_carry() == hovering, "{case}: armed again");
    }
}

/// The limit follows the transition's least airspeed.
#[test]
fn the_wing_limit_follows_the_configured_airspeed() {
    let mut guidance = QuadPlaneGuidance::new(QuadPlaneGuidanceConfig {
        transition: LiftTransitionConfig {
            min_airspeed_mps: 20.0,
            ..Default::default()
        },
        ..Default::default()
    });
    guidance.prime(&at(0.0, 0.0));
    for (airspeed_mps, expected) in [(9.9, false), (10.0, true)] {
        let state = VehicleState {
            airspeed_mps: Some(airspeed_mps),
            ..hovering()
        };
        guidance.guide(DT, FlightRegime::Copter, &sticks(0.5), &state);
        check!(guidance.wing_may_carry() == expected, "{airspeed_mps} m/s");
    }
}

/// Through a gap in the airspeed readings the last one stands for the hold (0.25 s); past it the
/// airspeed is unknown (#1068).
#[test]
fn a_gap_in_the_airspeed_holds_the_last_reading() {
    let hover = ControlInput::AltitudeHold(AltitudeHoldCommand::default());
    let reading = |airspeed_mps| VehicleState {
        airspeed_mps,
        ..at(HIGH_M, 0.0)
    };
    // (last reading in m/s, gap in s, may carry once back from the wing, and having never left
    // hover)
    let rows = [
        (0.0, 0.2, false, false),
        (0.0, 0.3, true, false),
        (9.0, 0.2, true, true),
        (9.0, 0.3, true, false),
        (f32::INFINITY, 0.2, true, true),
    ];
    for missing in [None, Some(f32::NAN), Some(-1.0), Some(f32::NEG_INFINITY)] {
        for (last_mps, gap_s, returned, never_left) in rows {
            for (mut guidance, expected) in [
                (in_plane_with(&sticks(0.6)), returned),
                (primed(), never_left),
            ] {
                let last = reading(Some(last_mps));
                fly(&mut guidance, 60.0, FlightRegime::Copter, &hover, &last);
                check!(mode(&guidance) == FlightMode::Copter);
                fly(
                    &mut guidance,
                    gap_s,
                    FlightRegime::Copter,
                    &hover,
                    &reading(missing),
                );
                check!(
                    guidance.wing_may_carry() == expected,
                    "{last_mps} m/s, then {missing:?} for {gap_s} s"
                );
            }
        }
    }

    // Each reading starts the hold over, so short gaps never add up to a failed sensor.
    let mut guidance = in_plane_with(&sticks(0.6));
    fly(
        &mut guidance,
        60.0,
        FlightRegime::Copter,
        &hover,
        &at(HIGH_M, 0.0),
    );
    for gap in 0..10 {
        fly(
            &mut guidance,
            0.2,
            FlightRegime::Copter,
            &hover,
            &reading(None),
        );
        check!(!guidance.wing_may_carry(), "gap {gap}");
        guidance.guide(DT, FlightRegime::Copter, &hover, &reading(Some(0.0)));
    }

    // Armed again, the last flight's reading is gone.
    let mut guidance = primed();
    let windy = reading(Some(9.0));
    fly(&mut guidance, 1.0, FlightRegime::Copter, &hover, &windy);
    check!(guidance.wing_may_carry());
    guidance.prime(&at(0.0, 0.0));
    guidance.guide(DT, FlightRegime::Copter, &hover, &reading(None));
    check!(!guidance.wing_may_carry());
}

/// The hold follows its config: at 0 one tick without a reading is an unknown airspeed.
#[test]
fn the_airspeed_hold_follows_the_configured_time() {
    // (hold in s, ticks without a reading, may carry)
    for (airspeed_hold_s, ticks, expected) in [
        (0.0, 1, true),
        (DT, 1, false),
        (DT, 2, true),
        (1.0, 90, false),
    ] {
        let mut guidance = in_plane_with(&sticks(0.6));
        guidance
            .set_config(QuadPlaneGuidanceConfig {
                transition: LiftTransitionConfig {
                    airspeed_hold_s,
                    ..Default::default()
                },
                ..Default::default()
            })
            .expect("valid config");
        let hover = ControlInput::AltitudeHold(AltitudeHoldCommand::default());
        fly(
            &mut guidance,
            60.0,
            FlightRegime::Copter,
            &hover,
            &at(HIGH_M, 0.0),
        );
        let missing = VehicleState {
            airspeed_mps: None,
            ..at(HIGH_M, 0.0)
        };
        for _ in 0..ticks {
            guidance.guide(DT, FlightRegime::Copter, &hover, &missing);
        }
        check!(
            guidance.wing_may_carry() == expected,
            "{ticks} ticks, held {airspeed_hold_s} s"
        );
    }
}

/// A land the wing may hold level never reads landed, so the lift rotors fly on; with the wind
/// gone it does, and they idle (#1068).
#[test]
fn a_land_the_wing_may_hold_level_reads_airborne() {
    let land = ControlInput::Land(LandCommand {
        position_m: Vec2::zeros(),
    });
    let held_level = |airspeed_mps| VehicleState {
        airspeed_mps: Some(airspeed_mps),
        ..hovering()
    };
    let mut guidance = primed();
    // Climbed off the ground first.
    fly(
        &mut guidance,
        1.0,
        FlightRegime::Copter,
        &sticks(0.6),
        &hovering(),
    );
    let setpoint = fly(
        &mut guidance,
        30.0,
        FlightRegime::Copter,
        &land,
        &held_level(5.0),
    );
    check!(guidance.landed() == Some(false));
    check!(!setpoint.idle());
    let setpoint = fly(
        &mut guidance,
        5.0,
        FlightRegime::Copter,
        &land,
        &held_level(1.0),
    );
    check!(guidance.landed() == Some(true));
    check!(setpoint.idle());
}

/// A land at the origin.
fn land_at_the_origin() -> ControlInput {
    ControlInput::Land(LandCommand {
        position_m: Vec2::zeros(),
    })
}

/// Level and still over a point 500 m north of the origin, with no wind over the wing.
fn far_north() -> VehicleState {
    VehicleState {
        position_m: Vec3::new(500.0, 0.0, HIGH_M),
        airspeed_mps: Some(0.0),
        ..hovering()
    }
}

/// Hovering 500 m from where it is told to land, on its way back there.
fn flying_back() -> QuadPlaneGuidance {
    let mut guidance = primed();
    let hold = sticks(0.6);
    fly(
        &mut guidance,
        1.0,
        FlightRegime::Copter,
        &hold,
        &far_north(),
    );
    guidance.guide(
        DT,
        FlightRegime::Copter,
        &land_at_the_origin(),
        &far_north(),
    );
    check!(guidance.wing_may_carry());
    guidance
}

/// A land far from its point flies back to it as a waypoint at the height it is at, no faster than
/// the return's speed or the cut for its nose; near it, the land itself (#1087).
#[test]
fn a_land_far_from_its_point_flies_there_as_a_waypoint() {
    let facing_away = VehicleState {
        heading_rad: 0.0,
        attitude: UnitQuaternion::identity(),
        ..far_north()
    };
    // (the return's speed, m/s, and the speed flown: at most 5 m/s tail first)
    for (speed_mps, flown_mps) in [(4.0, 4.0), (20.0, 5.0)] {
        let mut config = QuadPlaneGuidanceConfig::default();
        config.land_return.speed_mps = speed_mps;
        let mut guidance = QuadPlaneGuidance::new(config);
        let mut hover = CopterGuidance::new(config.hover);
        guidance.prime(&at(0.0, 0.0));
        hover.prime(&at(0.0, 0.0));
        let back = ControlInput::Waypoint(WaypointCommand {
            altitude_m: HIGH_M,
            cruise_speed_mps: flown_mps,
            ..Default::default()
        });
        let input = land_at_the_origin();
        let flown = fly(
            &mut guidance,
            3.0,
            FlightRegime::Copter,
            &input,
            &facing_away,
        );
        let expected = (0..300)
            .map(|_| hover.guide(DT, FlightRegime::Copter, &back, &facing_away))
            .last();
        check!(Some(flown) == expected, "{speed_mps} m/s");
        check!(mode(&guidance) == FlightMode::Copter);
    }
}

/// Level on the way back, a land doesn't read as down, though the wing carries nothing: the wing
/// is said to hold it. The hover guidance still reads the ground for itself, and once it does the
/// return is over (#1087).
#[test]
fn a_land_on_its_way_back_is_held_level_until_the_ground() {
    let mut guidance = flying_back();
    let land = land_at_the_origin();
    let copter = FlightRegime::Copter;
    fly(&mut guidance, 20.0, copter, &land, &far_north());
    check!(guidance.wing_may_carry());
    check!(guidance.landed() == Some(false));

    // Rising ground under it: 5 m over the height it holds, and still.
    let mut on_a_hill = far_north();
    on_a_hill.position_m.z += 5.0;
    let setpoint = fly(&mut guidance, 2.0, copter, &land, &on_a_hill);
    check!(guidance.landed() == Some(true));
    check!(setpoint.idle());
    check!(!guidance.wing_may_carry());
}

/// Anything but a land in copter flight ends the way back: another input, plane flight, a prime.
#[test]
fn another_flight_ends_the_way_back() {
    type Ends = fn(&mut QuadPlaneGuidance);
    let ends: [(&str, Ends); 3] = [
        ("sticks", |guidance| {
            guidance.guide(DT, FlightRegime::Copter, &sticks(0.6), &far_north());
        }),
        ("a waypoint", |guidance| {
            guidance.guide(DT, FlightRegime::Copter, &far_ahead(), &far_north());
        }),
        ("a prime", |guidance| guidance.prime(&far_north())),
    ];
    for (name, end) in ends {
        let mut guidance = flying_back();
        end(&mut guidance);
        check!(!guidance.wing_may_carry(), "{name}");
        check!(
            guidance.land_return == LandReturn::new(LandReturnConfig::default()),
            "{name}"
        );
    }
    let mut guidance = flying_back();
    guidance.guide(DT, FlightRegime::Plane, &sticks(0.6), &far_north());
    check!(mode(&guidance) == FlightMode::ToPlane);
    check!(guidance.land_return == LandReturn::new(LandReturnConfig::default()));
}

/// The return is judged where copter flight begins, not where the land was told: a land told over
/// its point in plane flight, and carried past it, flies back.
#[test]
fn a_land_told_in_plane_flight_is_judged_after_the_back_transition() {
    let mut guidance = in_plane_with(&sticks(0.6));
    let land = land_at_the_origin();
    guidance.guide(DT, FlightRegime::Plane, &land, &at(HIGH_M, FAST_MPS));
    check!(mode(&guidance) == FlightMode::ToCopter);
    check!(!guidance.land_return.holds_level());
    let copter = (0..10_000).any(|_| {
        guidance.guide(DT, FlightRegime::Plane, &land, &far_north());
        mode(&guidance) == FlightMode::Copter
    });
    check!(copter);
    check!(guidance.land_return.holds_level());
}

/// Hovering over the origin, with no airspeed.
fn unknown_airspeed() -> VehicleState {
    VehicleState {
        airspeed_mps: None,
        ..hovering()
    }
}

/// Ticks of a land at the origin in `state`, up to `most`, until the ground check's push is under
/// way.
fn land_until_pushed(guidance: &mut QuadPlaneGuidance, state: &VehicleState, most: usize) -> bool {
    let idle = guidance.ground_check;
    (0..most).any(|_| {
        let before = guidance.guide(DT, FlightRegime::Copter, &land_at_the_origin(), state);
        let thrust = guidance.config().ground_check.push_share
            * guidance.config().hover.altitude.hover_thrust;
        guidance.ground_check != idle && before.thrust() >= thrust
    })
}

/// A land without an airspeed asks the ground by pushes: until two haven't moved the vehicle its
/// wing may carry it, then it lets the touchdown be read, and there are no more pushes (#1098).
#[test]
fn a_land_without_an_airspeed_is_down_once_its_pushes_move_nothing() {
    for back_from_the_wing in [false, true] {
        let mut guidance = if back_from_the_wing {
            let mut guidance = in_plane_with(&sticks(0.6));
            let hold = sticks(0.6);
            fly(
                &mut guidance,
                60.0,
                FlightRegime::Copter,
                &hold,
                &hovering(),
            );
            check!(mode(&guidance) == FlightMode::Copter);
            guidance
        } else {
            primed()
        };
        let land = land_at_the_origin();
        let still = unknown_airspeed();
        let copter = FlightRegime::Copter;
        // Past the hold of the last airspeed, and short of two pushes (1.4 s).
        fly(&mut guidance, 1.2, copter, &land, &still);
        check!(guidance.wing_may_carry(), "{back_from_the_wing}");
        check!(guidance.landed() != Some(true), "{back_from_the_wing}");
        fly(&mut guidance, 5.0, copter, &land, &still);
        check!(!guidance.wing_may_carry(), "{back_from_the_wing}");
        check!(guidance.landed() == Some(true), "{back_from_the_wing}");
        for _ in 0..300 {
            let setpoint = guidance.guide(DT, copter, &land, &still);
            check!(setpoint.idle() && setpoint.thrust() == 0.0);
        }

        // Once it reads as landed, a jolt too short to read as flight doesn't start over.
        let jolted = VehicleState {
            velocity_mps: Vec3::new(0.0, 0.0, 0.3),
            ..still
        };
        fly(&mut guidance, DT, copter, &land, &jolted);
        for _ in 0..200 {
            let setpoint = guidance.guide(DT, copter, &land, &still);
            check!(setpoint.idle() && setpoint.thrust() == 0.0);
            check!(!guidance.wing_may_carry(), "{back_from_the_wing}");
        }

        // It sinks: in the air after all.
        let sinking = VehicleState {
            velocity_mps: Vec3::new(0.0, 0.0, -0.7),
            ..still
        };
        fly(&mut guidance, 0.2, copter, &land, &sinking);
        check!(guidance.wing_may_carry(), "{back_from_the_wing}");
        check!(guidance.landed() == Some(false), "{back_from_the_wing}");
    }
}

/// Back at its point, but not sinking yet, a land isn't pushed: it is level because of the return,
/// so the wing is still said to carry it. Once it has sunk the pushes ask the ground (#1087, #1098).
#[test]
fn a_land_back_at_its_point_is_pushed_only_once_it_sinks() {
    let mut guidance = flying_back();
    let untouched = guidance.ground_check;
    let land = land_at_the_origin();
    let copter = FlightRegime::Copter;
    let arrived = unknown_airspeed();
    // Past the 0.5 s still a push waits for, and short of the time the hover guidance takes to read
    // the ground, which ends the level flight too.
    for _ in 0..70 {
        guidance.guide(DT, copter, &land, &arrived);
        check!(guidance.landed() == Some(false));
        check!(guidance.land_return.holds_level());
        check!(guidance.wing_may_carry());
        check!(guidance.ground_check == untouched);
    }

    let sinking = VehicleState {
        velocity_mps: Vec3::new(0.0, 0.0, -0.7),
        ..arrived
    };
    guidance.guide(DT, copter, &land, &sinking);
    check!(!guidance.land_return.holds_level());
    check!(land_until_pushed(&mut guidance, &arrived, 100));
}

/// The pusher holding a vehicle toward its point keeps guidance from reading it landed, whatever the
/// pushes say, as on any other land.
#[test]
fn a_land_with_the_pusher_on_does_not_read_landed() {
    // (forward thrust gain, landed)
    for (gain, landed) in [(1.2, false), (0.0, true)] {
        let mut guidance = with_forward(gain);
        // Held still 10 m short of its point, so the hover leans north toward it.
        let short = VehicleState {
            position_m: Vec3::new(-10.0, 0.0, HIGH_M),
            attitude: UnitQuaternion::identity(),
            heading_rad: 0.0,
            ..unknown_airspeed()
        };
        let land = land_at_the_origin();
        fly(&mut guidance, 5.0, FlightRegime::Copter, &land, &short);
        check!((guidance.pusher_thrust > 0.0) != landed, "gain {gain}");
        check!(guidance.ground_check.on_ground(), "gain {gain}");
        check!((guidance.landed() == Some(true)) == landed, "gain {gain}");
    }
}

/// Only a land over its point, without an airspeed, is pushed.
#[test]
fn nothing_else_is_pushed() {
    let known = hovering();
    let far = VehicleState {
        airspeed_mps: None,
        ..far_north()
    };
    let nowhere = Vec2::repeat(f32::NAN);
    let lost = VehicleState {
        position_m: Vec3::new(f32::NAN, f32::NAN, HIGH_M),
        velocity_mps: Vec3::new(f32::NAN, f32::NAN, 0.0),
        ..unknown_airspeed()
    };
    let land_nowhere = ControlInput::Land(LandCommand {
        position_m: nowhere,
    });
    let hold = ControlInput::AltitudeHold(AltitudeHoldCommand::default());
    // (case, input, state, pushed)
    let rows = [
        ("a land", land_at_the_origin(), unknown_airspeed(), true),
        ("a land with no position", land_nowhere, lost, true),
        ("with an airspeed", land_at_the_origin(), known, false),
        ("on its way back", land_at_the_origin(), far, false),
        ("altitude hold", hold, unknown_airspeed(), false),
        ("a waypoint", far_ahead(), unknown_airspeed(), false),
        ("sticks", sticks(0.0), unknown_airspeed(), false),
    ];
    for (case, input, state, expected) in rows {
        let mut guidance = primed();
        let untouched = guidance.ground_check;
        fly(&mut guidance, 0.6, FlightRegime::Copter, &input, &state);
        check!((guidance.ground_check != untouched) == expected, "{case}");
    }
}

/// Anything but the land ends a push at once, and starts the check over (#1098).
#[test]
fn another_flight_ends_a_push() {
    type Ends = fn(&mut QuadPlaneGuidance);
    let ends: [(&str, Ends); 4] = [
        ("sticks", |guidance| {
            let setpoint =
                guidance.guide(DT, FlightRegime::Copter, &sticks(0.0), &unknown_airspeed());
            check!(setpoint.thrust() == 0.0);
        }),
        ("an airspeed", |guidance| {
            guidance.guide(DT, FlightRegime::Copter, &land_at_the_origin(), &hovering());
        }),
        ("plane flight", |guidance| {
            guidance.guide(DT, FlightRegime::Plane, &sticks(0.6), &unknown_airspeed());
            check!(mode(guidance) == FlightMode::ToPlane);
        }),
        ("a prime", |guidance| guidance.prime(&at(0.0, 0.0))),
    ];
    for (name, end) in ends {
        let mut guidance = primed();
        let untouched = guidance.ground_check;
        check!(
            land_until_pushed(&mut guidance, &unknown_airspeed(), 100),
            "{name}"
        );
        end(&mut guidance);
        check!(guidance.ground_check == untouched, "{name}");
    }
}
