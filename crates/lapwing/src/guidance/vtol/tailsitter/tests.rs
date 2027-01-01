use core::f32::consts::FRAC_PI_2;

use approx::assert_relative_eq;
use assert2::check;
use nalgebra::UnitQuaternion;

use super::*;
use crate::{
    AltitudeHoldCommand, AttitudeCommand, LandCommand, PlaneSetpoint, Vec3, WaypointCommand,
};

const DT: f32 = 0.01;
const HIGH_M: f32 = 20.0;

/// The airframe with its nose `tilt_deg` from vertical (0: hovering nose up), `roll_deg` about
/// the nose, `HIGH_M` above the arming point.
fn at(tilt_deg: f32, roll_deg: f32) -> VehicleState {
    VehicleState {
        position_m: Vec3::new(0.0, 0.0, HIGH_M),
        attitude: UnitQuaternion::from_euler_angles(
            roll_deg.to_radians(),
            (90.0 - tilt_deg).to_radians(),
            0.3,
        ),
        ..Default::default()
    }
}

fn sticks(throttle: f32) -> ControlInput {
    ControlInput::Attitude(AttitudeCommand {
        throttle,
        ..Default::default()
    })
}

/// Primed on the ground below `HIGH_M`, so height above arming is `HIGH_M`.
fn primed() -> TailsitterGuidance {
    let mut guidance = TailsitterGuidance::new(TailsitterGuidanceConfig::default());
    guidance.prime(&VehicleState {
        position_m: Vec3::zeros(),
        ..at(0.0, 0.0)
    });
    guidance
}

fn mode(guidance: &TailsitterGuidance) -> FlightMode {
    guidance
        .flight_mode()
        .map(|r| r.mode)
        .unwrap_or(FlightMode::Copter)
}

/// Driven through the forward transition into `Plane`.
fn in_plane() -> TailsitterGuidance {
    let mut guidance = primed();
    guidance.guide(DT, FlightRegime::Plane, &sticks(0.6), &at(0.0, 0.0));
    guidance.guide(DT, FlightRegime::Plane, &sticks(0.6), &at(50.0, 0.0));
    assert!(mode(&guidance) == FlightMode::Plane);
    guidance
}

/// Copter flies the hover guidance on the command's input; plane flies the plane guidance.
#[test]
fn routes_each_settled_mode_to_its_guidance() {
    let mut copter = primed();
    let setpoint = copter.guide(DT, FlightRegime::Copter, &sticks(0.6), &at(0.0, 0.0));
    check!(matches!(setpoint, Setpoint::Attitude(a) if !a.transition));
    check!(mode(&copter) == FlightMode::Copter);

    let mut plane = in_plane();
    for _ in 0..100 {
        // Past the handoff blend.
        plane.guide(DT, FlightRegime::Plane, &sticks(0.7), &at(85.0, 0.0));
    }
    let setpoint = plane.guide(DT, FlightRegime::Plane, &sticks(0.7), &at(85.0, 0.0));
    check!(
        setpoint
            == Setpoint::Plane(PlaneSetpoint {
                roll_rad: 0.0,
                pitch_rad: 0.0,
                thrust: 0.7,
                transition: false,
            })
    );
}

/// The forward ramp flies the hover side wings level, nose down by the tilt target in the
/// view, at the larger of the configured thrust and the hover thrust when it began, marked a
/// transition so the hover tilt limit doesn't stop it (#388).
#[test]
fn forward_ramp_tilts_the_hover_view() {
    let mut guidance = primed();
    // Hovering at 0.8 thrust, above the default forward thrust (0.5).
    guidance.guide(DT, FlightRegime::Copter, &sticks(0.8), &at(0.0, 0.0));
    let first = guidance.guide(DT, FlightRegime::Plane, &sticks(0.0), &at(0.0, 0.0));
    let later = guidance.guide(0.2, FlightRegime::Plane, &sticks(0.0), &at(5.0, 0.0));
    let (Setpoint::Attitude(first), Setpoint::Attitude(later)) = (first, later) else {
        panic!("the hover side flies the forward ramp");
    };
    check!(mode(&guidance) == FlightMode::ToPlane);
    check!(first.roll_rad == 0.0 && later.roll_rad == 0.0);
    check!(first.transition && later.transition);
    // 50°/s for 0.2 s past the 0° start: 10° of tilt, view pitch −10°.
    assert_relative_eq!(later.pitch_rad, -10f32.to_radians(), epsilon = 1e-3);
    check!(later.pitch_rad < first.pitch_rad);
    check!(first.thrust >= 0.8 - 1e-6 && later.thrust >= 0.8 - 1e-6);
}

/// The back ramp flies the plane side wings level, nose up to π/2 − tilt, at the back thrust,
/// marked a transition so the plane pitch cap doesn't stop it (#388); a `Land` input asks for
/// it too.
#[test]
fn back_ramp_pitches_the_plane_up_and_land_asks_for_it() {
    for input in [sticks(0.6), ControlInput::Land(LandCommand::default())] {
        let mut guidance = in_plane();
        let regime = if matches!(input, ControlInput::Land(_)) {
            FlightRegime::Plane // overridden by the land
        } else {
            FlightRegime::Copter
        };
        guidance.guide(DT, regime, &input, &at(80.0, 0.0));
        let setpoint = guidance.guide(0.2, regime, &input, &at(80.0, 0.0));
        check!(mode(&guidance) == FlightMode::ToCopter, "{input:?}");
        let Setpoint::Plane(plane) = setpoint else {
            panic!("the plane side flies the back ramp");
        };
        // From 80° at 50°/s for 0.2 s: 70° of tilt, pitch 20°.
        assert_relative_eq!(
            plane.pitch_rad,
            FRAC_PI_2 - 70f32.to_radians(),
            epsilon = 1e-3
        );
        check!(plane.roll_rad == 0.0);
        check!(plane.transition, "{input:?}");
    }
}

/// The back ramp flies the back thrust, raised by the sink guard (0.4 per m/s past 1 m/s by
/// default) while sinking past its limit, which also flags thrust saturation.
#[test]
fn back_ramp_thrust_rises_while_sinking() {
    // (climb m/s, thrust, flagged)
    let cases = [
        (2.0, 0.5, false),
        (-1.0, 0.5, false),
        (-2.0, 0.9, true),
        (-5.0, 1.0, true),
    ];
    for (climb_mps, thrust, flagged) in cases {
        let mut guidance = in_plane();
        for _ in 0..100 {
            // Past the handoff blend into Plane.
            guidance.guide(DT, FlightRegime::Plane, &sticks(0.7), &at(85.0, 0.0));
        }
        let state = VehicleState {
            velocity_mps: Vec3::new(5.0, 0.0, climb_mps),
            ..at(80.0, 0.0)
        };
        let setpoint = guidance.guide(DT, FlightRegime::Copter, &sticks(0.7), &state);
        check!(mode(&guidance) == FlightMode::ToCopter);
        assert_relative_eq!(setpoint.thrust(), thrust, epsilon = 1e-6);
        check!(guidance.saturation().thrust == flagged, "{climb_mps} m/s");
    }
}

/// At a handoff the thrust blends from the outgoing side's last value to the incoming side's
/// demand over `handoff_s`, then follows the demand.
#[test]
fn handoff_blends_thrust() {
    let mut guidance = primed();
    guidance.guide(DT, FlightRegime::Copter, &sticks(0.8), &at(0.0, 0.0));
    guidance.guide(DT, FlightRegime::Plane, &sticks(0.7), &at(0.0, 0.0));
    let ramp_thrust = guidance.last_thrust;
    // Completes: the plane side takes over at the sticks' 0.7.
    let first = guidance.guide(0.1, FlightRegime::Plane, &sticks(0.7), &at(50.0, 0.0));
    check!(mode(&guidance) == FlightMode::Plane);
    // A fifth of the 0.5 s blend.
    assert_relative_eq!(
        first.thrust(),
        ramp_thrust + (0.7 - ramp_thrust) * 0.2,
        epsilon = 1e-4
    );
    for _ in 0..5 {
        guidance.guide(0.1, FlightRegime::Plane, &sticks(0.7), &at(80.0, 0.0));
    }
    let settled = guidance.guide(0.1, FlightRegime::Plane, &sticks(0.7), &at(80.0, 0.0));
    assert_relative_eq!(settled.thrust(), 0.7, epsilon = 1e-6);
}

/// A roll past the limit cuts a transition short: forward aborts to copter and reports the
/// roll error until copter is requested; back completes to copter. Within the limit, nothing.
#[test]
fn roll_error_cuts_transitions_short() {
    // Forward: rolled 50° in the hover view (about the airplane's yaw axis, nose up).
    let rolled_view = VehicleState {
        attitude: UnitQuaternion::from_euler_angles(0.0, FRAC_PI_2 - 0.2, 0.3)
            * UnitQuaternion::from_euler_angles(0.0, 0.0, 50f32.to_radians()),
        ..at(0.0, 0.0)
    };
    let mut guidance = primed();
    guidance.guide(DT, FlightRegime::Plane, &sticks(0.6), &at(0.0, 0.0));
    guidance.guide(DT, FlightRegime::Plane, &sticks(0.6), &rolled_view);
    check!(
        guidance.flight_mode()
            == Some(FlightModeReport {
                mode: FlightMode::Copter,
                refusal: Some(ModeRefusal::RollError),
            })
    );

    // Back: banked 60°.
    let mut guidance = in_plane();
    guidance.guide(DT, FlightRegime::Copter, &sticks(0.6), &at(80.0, 0.0));
    check!(mode(&guidance) == FlightMode::ToCopter);
    guidance.guide(DT, FlightRegime::Copter, &sticks(0.6), &at(80.0, 60.0));
    check!(guidance.flight_mode() == Some(FlightModeReport::default()));

    // Within the limit (30° < 45°): the ramp goes on.
    let mut guidance = in_plane();
    guidance.guide(DT, FlightRegime::Copter, &sticks(0.6), &at(80.0, 0.0));
    guidance.guide(DT, FlightRegime::Copter, &sticks(0.6), &at(80.0, 30.0));
    check!(mode(&guidance) == FlightMode::ToCopter);
}

/// The airframe with its nose `pitch_deg` above level, leaned `lean_deg` onto its right wingtip
/// about the horizontal line under its nose: in a hover the hover view's roll, in level flight
/// the bank.
fn leaned(pitch_deg: f32, lean_deg: f32) -> VehicleState {
    let turned = |roll_deg: f32, pitch_deg: f32, heading_rad: f32| {
        UnitQuaternion::from_euler_angles(
            roll_deg.to_radians(),
            pitch_deg.to_radians(),
            heading_rad,
        )
    };
    VehicleState {
        attitude: turned(lean_deg, 0.0, 0.3) * turned(0.0, pitch_deg, 0.0),
        // Short of `slow_to_complete`'s airspeed gate.
        airspeed_mps: Some(4.0),
        ..at(0.0, 0.0)
    }
}

/// In `mode`, a transition no attitude in these tests completes: forward waits on airspeed, and
/// back ends within 1° of vertical.
fn slow_to_complete(mode: FlightMode) -> TailsitterGuidance {
    let mut guidance = TailsitterGuidance::new(TailsitterGuidanceConfig::default());
    guidance.prime(&VehicleState::default());
    let config = TailsitterGuidanceConfig {
        transition: TransitionConfig {
            min_airspeed_mps: 10.0,
            back_done_rad: 1f32.to_radians(),
            ..TransitionConfig::default()
        },
        ..TailsitterGuidanceConfig::default()
    };
    guidance.set_config(config).expect("valid config");
    let fast = VehicleState {
        airspeed_mps: Some(12.0),
        ..leaned(0.0, 0.0)
    };
    guidance.guide(DT, FlightRegime::Plane, &sticks(0.6), &leaned(90.0, 0.0));
    if mode == FlightMode::ToCopter {
        guidance.guide(DT, FlightRegime::Plane, &sticks(0.6), &fast);
        guidance.guide(DT, FlightRegime::Copter, &sticks(0.6), &fast);
    }
    assert!(self::mode(&guidance) == mode);
    guidance
}

/// What a tick at `state` leaves a transition of `mode` reporting, with `roll_limit_deg`.
fn report_after(mode: FlightMode, roll_limit_deg: f32, state: &VehicleState) -> FlightModeReport {
    report_at_limit(mode, roll_limit_deg.to_radians(), state)
}

/// [`report_after`], the limit in rad.
fn report_at_limit(
    mode: FlightMode,
    roll_limit_rad: f32,
    state: &VehicleState,
) -> FlightModeReport {
    let mut guidance = slow_to_complete(mode);
    let mut config = *guidance.config();
    config.transition.roll_limit_rad = roll_limit_rad;
    guidance.set_config(config).expect("valid config");
    let regime = if mode == FlightMode::ToPlane {
        FlightRegime::Plane
    } else {
        FlightRegime::Copter
    };
    guidance.guide(DT, regime, &sticks(0.6), state);
    guidance.flight_mode().expect("a mode")
}

/// What `mode` reports once cut short: forward says why, back is just the hover it asked for.
fn cut_short(mode: FlightMode) -> FlightModeReport {
    FlightModeReport {
        mode: FlightMode::Copter,
        refusal: (mode == FlightMode::ToPlane).then_some(ModeRefusal::RollError),
    }
}

/// Still flying `mode`'s ramp.
fn ramping(mode: FlightMode) -> FlightModeReport {
    FlightModeReport {
        mode,
        refusal: None,
    }
}

/// With the wing within 5° of horizontal neither transition is cut short, though the nose passes
/// through level (#1111), dives, or nears vertical; leaned past the 45° limit, either is, at any
/// pitch.
#[test]
fn a_transition_is_cut_short_leaned_over_but_not_with_its_wing_level() {
    for mode in [FlightMode::ToPlane, FlightMode::ToCopter] {
        for pitch_deg in [
            90.0, 88.0, 70.0, 45.0, 20.0, 3.0, 0.04, 0.0, -0.04, -20.0, -60.0,
        ] {
            for (lean_deg, cut) in [(0.1, false), (3.9, false), (46.0, true), (80.0, true)] {
                // Straight up is where the back transition ends, cut short or not.
                if mode == FlightMode::ToCopter && !cut && pitch_deg > 89.0 {
                    continue;
                }
                for lean_deg in [lean_deg, -lean_deg] {
                    let state = leaned(pitch_deg, lean_deg);
                    let expected = if cut { cut_short(mode) } else { ramping(mode) };
                    check!(
                        report_after(mode, 45.0, &state) == expected,
                        "{mode:?}, nose {pitch_deg}°, leaned {lean_deg}°"
                    );
                }
            }
        }
    }
}

/// Past the 5° that counts as level, each transition's own roll decides: the hover view's going
/// forward, the bank coming back. So a vehicle leaning as its nose drops is caught early.
#[test]
fn past_a_level_wing_each_transition_reads_its_own_roll() {
    use FlightMode::{ToCopter, ToPlane};
    // (transition, limit °, nose above level °, lean °, cut short)
    let cases = [
        (ToPlane, 45.0, 3.0, 4.5, false),
        (ToPlane, 45.0, 3.0, 6.0, true),
        (ToPlane, 45.0, -3.0, 6.0, true),
        (ToPlane, 45.0, 30.0, 6.0, false),
        (ToCopter, 45.0, 3.0, 6.0, false),
        (ToCopter, 45.0, 87.0, 4.5, false),
        (ToCopter, 45.0, 87.0, 6.0, true),
        // A limit under 5° is its own.
        (ToPlane, 1.0, 20.0, 0.9, false),
        (ToPlane, 1.0, 20.0, 1.1, true),
        (ToCopter, 1.0, 20.0, 0.9, false),
        (ToCopter, 1.0, 20.0, 1.1, true),
    ];
    for (mode, limit_deg, pitch_deg, lean_deg, cut) in cases {
        for lean_deg in [lean_deg, -lean_deg] {
            let expected = if cut { cut_short(mode) } else { ramping(mode) };
            check!(
                report_after(mode, limit_deg, &leaned(pitch_deg, lean_deg)) == expected,
                "{mode:?}, limit {limit_deg}°, nose {pitch_deg}°, leaned {lean_deg}°"
            );
        }
    }
}

/// A roll of exactly the limit isn't past it.
#[test]
fn a_roll_at_the_limit_cuts_nothing_short() {
    let state = leaned(20.0, 30.0);
    let roll_rad = bank_rad(&state.attitude);
    let mode = FlightMode::ToCopter;
    check!(report_at_limit(mode, roll_rad, &state) == ramping(mode));
    check!(report_at_limit(mode, roll_rad.next_down(), &state) == cut_short(mode));
}

/// Upside down the wing can be horizontal too, and isn't level.
#[test]
fn a_transition_upside_down_is_cut_short() {
    for mode in [FlightMode::ToPlane, FlightMode::ToCopter] {
        for pitch_deg in [-1.0, -44.0, -85.0] {
            let state = VehicleState {
                airspeed_mps: Some(4.0),
                ..at(90.0 - pitch_deg, 180.0)
            };
            check!(
                report_after(mode, 45.0, &state) == cut_short(mode),
                "{mode:?}, nose {pitch_deg}°"
            );
        }
    }
}

/// The wing is level by its tilt, below the angle asked and right side up; an attitude that isn't
/// finite never is, nor one straight down, neither side up.
#[test]
fn wings_level_reads_the_wing_tilt_right_side_up() {
    let within_rad = 5.0 * DEG;
    // (nose above level °, lean °, level)
    let cases = [
        (85.0, 4.9, true),
        (85.0, -4.9, true),
        (85.0, 5.1, false),
        (0.0, 4.9, true),
        (0.0, -5.1, false),
        (-60.0, 4.9, true),
        (-60.0, 5.1, false),
        (0.0, 179.0, false),
    ];
    for (pitch_deg, lean_deg, level) in cases {
        check!(
            wings_level(&leaned(pitch_deg, lean_deg).attitude, within_rad) == level,
            "nose {pitch_deg}°, leaned {lean_deg}°"
        );
    }
    let bank_only = UnitQuaternion::from_euler_angles(0.05, 0.0, 0.0);
    let tilt_rad = libm::asinf(bank_only.to_rotation_matrix()[(2, 1)]);
    check!(!wings_level(&bank_only, tilt_rad));

    let quaternion =
        |w, x, y, z| UnitQuaternion::new_unchecked(nalgebra::Quaternion::new(w, x, y, z));
    let half = core::f32::consts::FRAC_1_SQRT_2;
    check!(!wings_level(&quaternion(half, 0.0, -half, 0.0), within_rad));
    // Rounding can take the wing's sine past 1, still a hair right side up.
    let long = quaternion(half + 1e-3, half, 0.0, 0.0);
    let body_to_ned = long.to_rotation_matrix();
    assert!(body_to_ned[(2, 1)] > 1.0 && body_to_ned[(2, 2)] > 0.0);
    check!(!wings_level(&long, within_rad));
    for bad in [f32::NAN, f32::INFINITY, -f32::INFINITY] {
        for attitude in [
            quaternion(bad, 0.5, 0.5, 0.5),
            quaternion(0.5, bad, 0.5, 0.5),
            quaternion(0.5, 0.5, bad, 0.5),
            quaternion(0.5, 0.5, 0.5, bad),
            quaternion(bad, bad, bad, bad),
        ] {
            check!(!wings_level(&attitude, within_rad), "{attitude:?}");
        }
    }
}

/// An unknown attitude leaves either transition to its timeout, even at a limit of 1°.
#[test]
fn a_nan_attitude_cuts_nothing_short() {
    let state = VehicleState {
        airspeed_mps: Some(4.0),
        ..at(f32::NAN, 0.0)
    };
    for mode in [FlightMode::ToPlane, FlightMode::ToCopter] {
        check!(report_after(mode, 1.0, &state) == ramping(mode), "{mode:?}");
    }
}

/// A height-holding waypoint `below_m` under `HIGH_M`, where the transitions here begin.
fn waypoint_below(below_m: f32) -> ControlInput {
    ControlInput::Waypoint(WaypointCommand {
        altitude_m: HIGH_M - below_m,
        ..Default::default()
    })
}

/// `state`, `lost_m` lower.
fn sunk(state: VehicleState, lost_m: f32) -> VehicleState {
    VehicleState {
        position_m: state.position_m - Vec3::new(0.0, 0.0, lost_m),
        ..state
    }
}

/// With an altitude loss limit of `limit_m`, what flying `input` in `mode` reports once `lost_m`
/// below where the forward transition began, still asked for `requested`.
fn report_after_losing(
    limit_m: f32,
    mode: FlightMode,
    requested: FlightRegime,
    input: &ControlInput,
    lost_m: f32,
) -> FlightModeReport {
    let mut guidance = primed();
    let mut config = *guidance.config();
    config.transition.altitude_loss_limit_m = limit_m;
    guidance.set_config(config).expect("valid config");
    guidance.guide(DT, FlightRegime::Plane, input, &at(0.0, 0.0));
    if mode == FlightMode::Plane {
        guidance.guide(DT, FlightRegime::Plane, input, &at(50.0, 0.0));
    }
    assert!(self::mode(&guidance) == mode);
    // Short of the 45° that completes the transition, or level.
    let tilt_deg = if mode == FlightMode::Plane {
        90.0
    } else {
        30.0
    };
    let state = sunk(at(tilt_deg, 0.0), lost_m);
    guidance.guide(DT, requested, input, &state);
    guidance.flight_mode().expect("a mode")
}

/// A forward transition past its altitude loss limit falls back to a hover, and so does plane
/// flight just after one, both saying why; short of the limit, at 0, or asked back to a hover
/// anyway, neither does.
#[test]
fn a_forward_transition_past_its_altitude_loss_falls_back() {
    use FlightMode::{Copter, Plane, ToCopter, ToPlane};
    let lost = Some(ModeRefusal::AltitudeLoss);
    let level = waypoint_below(0.0);
    let to_plane = FlightRegime::Plane;
    let to_copter = FlightRegime::Copter;
    // (limit in m, mode, request, input, lost in m, mode after, refusal)
    let cases = [
        (8.0, ToPlane, to_plane, level, 7.5, ToPlane, None),
        (8.0, ToPlane, to_plane, level, 8.5, Copter, lost),
        (8.0, ToPlane, to_plane, sticks(0.6), 8.5, Copter, lost),
        (8.0, ToPlane, to_copter, level, 8.5, Copter, None),
        (8.0, Plane, to_plane, level, 7.5, Plane, None),
        (8.0, Plane, to_plane, level, 8.5, Copter, lost),
        (8.0, Plane, to_plane, waypoint_below(5.0), 8.5, Plane, None),
        (8.0, Plane, to_plane, sticks(0.6), 8.5, Plane, None),
        (8.0, Plane, to_copter, level, 8.5, ToCopter, None),
        (0.0, ToPlane, to_plane, level, 500.0, ToPlane, None),
        (0.0, Plane, to_plane, level, 500.0, Plane, None),
    ];
    for (limit_m, mode, requested, input, lost_m, after, refusal) in cases {
        let report = report_after_losing(limit_m, mode, requested, &input, lost_m);
        check!(
            report
                == FlightModeReport {
                    mode: after,
                    refusal
                },
            "limit {limit_m} m, {mode:?} on {input:?}, {requested:?} asked, {lost_m} m lost"
        );
    }
}

/// The dive that loses the height also completes the transition, the nose far enough down and the
/// airspeed there: the loss counts first.
#[test]
fn a_transition_completing_past_its_altitude_loss_falls_back() {
    let mut guidance = primed();
    let limit_m = guidance.config().transition.altitude_loss_limit_m;
    let level = waypoint_below(0.0);
    guidance.guide(DT, FlightRegime::Plane, &level, &at(0.0, 0.0));
    let diving = sunk(at(100.0, 0.0), limit_m + 0.5);
    guidance.guide(DT, FlightRegime::Plane, &level, &diving);
    check!(
        guidance.flight_mode()
            == Some(FlightModeReport {
                mode: FlightMode::Copter,
                refusal: Some(ModeRefusal::AltitudeLoss),
            })
    );
}

/// The limit holds in the transitions only: a banked plane still starts its back transition, and
/// a leaning hover reports nothing.
#[test]
fn a_lean_outside_a_transition_changes_nothing() {
    let mut plane = in_plane();
    plane.guide(DT, FlightRegime::Plane, &sticks(0.6), &at(85.0, 60.0));
    check!(mode(&plane) == FlightMode::Plane);
    plane.guide(DT, FlightRegime::Copter, &sticks(0.6), &at(85.0, 60.0));
    check!(mode(&plane) == FlightMode::ToCopter);

    let mut hover = primed();
    hover.guide(DT, FlightRegime::Copter, &sticks(0.6), &leaned(90.0, 60.0));
    check!(hover.flight_mode() == Some(FlightModeReport::default()));
    hover.guide(DT, FlightRegime::Plane, &sticks(0.6), &leaned(90.0, 60.0));
    check!(mode(&hover) == FlightMode::ToPlane);
}

/// `prime` returns to copter and clears a blend.
#[test]
fn prime_returns_to_copter() {
    let mut guidance = in_plane();
    guidance.prime(&at(0.0, 0.0));
    check!(mode(&guidance) == FlightMode::Copter);
    check!(!guidance.handoff.active());
    let setpoint = guidance.guide(DT, FlightRegime::Copter, &sticks(0.5), &at(0.0, 0.0));
    check!(matches!(setpoint, Setpoint::Attitude(_)));
}

/// Params chain hover, plane, transition; a write lands in its part and in `config()`, and
/// an invalid one changes nothing.
#[test]
fn params_chain_the_parts() {
    let mut guidance = primed();
    let names: Vec<_> = (0..guidance.param_count())
        .filter_map(|i| guidance.param_name(i))
        .collect();
    check!(names.first() == Some(&"GUID_ALT_P"));
    check!(names.contains(&"PGUID_BANK_MAX") && names.contains(&"TRAN_FW_THR"));
    check!(names.len() == guidance.param_count());

    check!(guidance.set_param("PGUID_BANK_MAX", 30.0).is_ok());
    check!(guidance.set_param("TRAN_FW_THR", 0.9).is_ok());
    assert_relative_eq!(
        guidance.config().plane.max_bank_rad,
        30f32.to_radians(),
        epsilon = 1e-6
    );
    check!(guidance.config().transition.forward_thrust == 0.9);
    check!(guidance.param("TRAN_FW_THR") == Some(0.9));

    let before = *guidance.config();
    check!(guidance.set_param("TRAN_FW_THR", 1.5).is_err());
    check!(guidance.set_param("NOPE", 1.0) == Err(ParamError::Unknown));
    check!(*guidance.config() == before);
}

/// After the handoff into plane, a stick left below cruise is held at cruise until the stick
/// reaches it; from then the stick flies. Offboard thrust isn't floored.
#[test]
fn plane_handoff_holds_cruise_until_the_stick_reaches_it() {
    let cruise = PlaneGuidanceConfig::default().cruise_thrust;
    let settle = |guidance: &mut TailsitterGuidance, input: ControlInput| {
        for _ in 0..10 {
            guidance.guide(0.1, FlightRegime::Plane, &input, &at(85.0, 0.0));
        }
        guidance
            .guide(0.1, FlightRegime::Plane, &input, &at(85.0, 0.0))
            .thrust()
    };
    let mut guidance = in_plane_with(sticks(0.1));
    assert_relative_eq!(settle(&mut guidance, sticks(0.1)), cruise, epsilon = 1e-6);
    assert_relative_eq!(settle(&mut guidance, sticks(0.8)), 0.8, epsilon = 1e-6);
    // Released: the stick flies, even below cruise.
    assert_relative_eq!(settle(&mut guidance, sticks(0.1)), 0.1, epsilon = 1e-6);

    let mut offboard = in_plane_with(sticks(0.1));
    let absolute = ControlInput::AbsoluteAttitude(AbsoluteAttitudeCommand {
        thrust: 0.2,
        ..Default::default()
    });
    assert_relative_eq!(settle(&mut offboard, absolute), 0.2, epsilon = 1e-6);
}

/// Driven into `Plane` with `input` on the handoff tick.
fn in_plane_with(input: ControlInput) -> TailsitterGuidance {
    let mut guidance = primed();
    guidance.guide(DT, FlightRegime::Plane, &input, &at(0.0, 0.0));
    guidance.guide(DT, FlightRegime::Plane, &input, &at(50.0, 0.0));
    assert!(mode(&guidance) == FlightMode::Plane);
    guidance
}

/// No part's param is disarmed only, so the composite reports none, past its last included.
/// Which part answers is `params::requires_disarmed_in`'s, tested there.
#[test]
fn tailsitter_guidance_reports_no_disarmed_only_params() {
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
    type Corrupt = fn(&mut TailsitterGuidanceConfig);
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
        let mut config = TailsitterGuidanceConfig::default();
        corrupt(&mut config);
        let error = config.validate().expect_err(path);
        check!(error.to_string() == path);
    }
}

/// Handed back by the wing at the height it armed at, the hover side reads airborne and flies
/// its rotors, though nothing asks them up, on the heading its view of the vehicle has (#1067).
#[test]
fn the_wing_hands_over_to_a_hover_in_flight() {
    let hold = ControlInput::AltitudeHold(AltitudeHoldCommand::default());
    let low = |tilt_deg: f32| VehicleState {
        position_m: Vec3::zeros(),
        ..at(tilt_deg, 0.0)
    };
    let mut guidance = in_plane();
    let setpoint = (0..600)
        .map(|_| guidance.guide(DT, FlightRegime::Copter, &hold, &low(0.0)))
        .last();
    check!(mode(&guidance) == FlightMode::Copter);
    check!(guidance.landed() == Some(false));
    let Some(Setpoint::Attitude(setpoint)) = setpoint else {
        panic!("the hover side flies: {setpoint:?}");
    };
    // The view's heading: the belly's, where the nose points up.
    let viewed = guidance.hover.view_state(&low(0.0));
    assert_relative_eq!(setpoint.heading_rad, viewed.heading_rad, epsilon = 1e-4);
}

/// A land on a tailsitter's rotors has no check of its own to end on, so it reports none: "not down"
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

/// A tailsitter's wing may carry it outside `Copter` only, whatever the airspeed (#1068).
#[test]
fn the_wing_may_carry_outside_copter_only() {
    let windy = |tilt_deg: f32| VehicleState {
        airspeed_mps: Some(12.0),
        ..at(tilt_deg, 0.0)
    };
    let mut guidance = primed();
    check!(!guidance.wing_may_carry());
    // (regime, tilt in degrees, mode, may carry)
    let ticks = [
        (FlightRegime::Copter, 0.0, FlightMode::Copter, false),
        (FlightRegime::Plane, 0.0, FlightMode::ToPlane, true),
        (FlightRegime::Plane, 50.0, FlightMode::Plane, true),
        (FlightRegime::Copter, 90.0, FlightMode::ToCopter, true),
        (FlightRegime::Copter, 0.0, FlightMode::Copter, false),
    ];
    for (regime, tilt_deg, expected, carries) in ticks {
        guidance.guide(DT, regime, &sticks(0.6), &windy(tilt_deg));
        check!(mode(&guidance) == expected);
        check!(guidance.wing_may_carry() == carries, "{expected:?}");
    }
}
