//! Transitions on `airframes::quadplane()`: forward from a hover to plane flight, back to a
//! hover, and the ways a forward transition ends early, against PX4's VTOL transition limits
//! (PX4 `c4e4ef98e9`, `src/modules/vtol_att_control/vtol_att_control_params.yaml`); and on
//! `airframes::alia250()`, descents out of a transition and fallbacks; and a cruise that loses
//! its height.

mod common;

use assert2::check;
use lapwing::commanders::{
    EstimatorFailsafe, EstimatorFailsafeConfig, FailsafeCommander, FailsafeConfig, HoldCommander,
    LinkedCommander,
};
use lapwing::estimation::EstimatorHealth;
use lapwing::guidance::copter::DEFAULT_ALTITUDE_LEASH_M;
use lapwing::{
    Command, Commander, ControlInput, FlightMode, FlightRegime, Guidance, ModeRefusal, Setpoint,
    TelemetryPublisher, TelemetryRecord, Vec2, Vec3, VehicleState, WaypointCommand, euler_angles,
};
use lapwing_sim::airframes::QuadPlaneAirframe;
use lapwing_sim::{Wind, airframes};

use common::plane::{AIRSPEED_BAND_MPS, ALTITUDE_BAND_M, LineDeviation, SINK_MARGIN_MPS};
use common::quadplane::{
    QuadPlanePlant, forward, forward_and_back, quadplane_loop, quadplane_pipeline,
};
use common::transition::{
    BACK_DURATION_S, CROSS_TRACK_M, DIVE_AT_S, DIVE_WATCH_S, DivingLeg, FORWARD_AT_S,
    FORWARD_TIMEOUT_S, Forward, HOLD_S, PLANE_FLOOR_M, PLANE_HOLD_S, PLANE_SETTLE_S, SINK_AT_S,
    SINK_WATCH_S, TRANSITION_ALTITUDE_M, Trace, check_altitude_loss, check_falls_back,
    descending_leg, entered_s, forward_and_back_at, sinking_leg, trace, transition_heights,
    turning_descent_leg,
};
use common::{CALM_ALTITUDE_M, CALM_ANGLE_DEG, CALM_HORIZONTAL_M, HOVER_SETTLE_S, TICK, fly};

/// When the back transition is requested: 32 s into plane flight, settled on the line.
const BACK_AT_S: f32 = 60.0;

/// Where the back transition hands over, m north on the line: at 618 m, at 5.1 m/s (measured).
const HANDOVER_NORTH_M: f32 = 618.0;

/// How far the hover point after the back transition sits from the handover, ahead or
/// behind, in m: copter flight to it at speed, tail first behind (#427).
const BACK_HOVER_OFFSET_M: f32 = 120.0;

/// Seconds the hover settles after the back transition before the hold is judged: 120 m off
/// at 5 m/s and 1 m/s², measured 0.06 m off at most after 41 s.
const BACK_SETTLE_S: f32 = 45.0;

/// Seconds a hover begun at speed settles before the hold is judged, its stop at 1 m/s².
const STOP_SETTLE_S: f32 = 20.0;

/// As [`STOP_SETTLE_S`], after a link lost at 8 m/s in the forward transition: at 1 m/s² it stops
/// 32 m past the point held, and comes back at 2 m/s, 0.5 m off after 28 s (measured).
const LINK_LOSS_SETTLE_S: f32 = 36.0;

/// A pusher thrust too low to reach the airspeed gate: measured 2.3 m/s at most.
const WEAK_PUSHER_THRUST: f32 = 0.2;

/// Seconds into the forward transition that the link goes silent.
const SILENT_AFTER_S: f32 = 2.0;

/// Checks a hold over `point_m` against the copter's calm-air hover bands (`hover.rs`).
fn check_calm_hover(trace: &Trace, from_s: f32, point_m: Vec3, what: &str) {
    let worst = trace.level_hold(from_s, point_m);
    check!(worst.altitude_m < CALM_ALTITUDE_M, "{what}: {worst:?}");
    check!(worst.horizontal_m < CALM_HORIZONTAL_M, "{what}: {worst:?}");
    check!(worst.tilt_deg < CALM_ANGLE_DEG, "{what}: {worst:?}");
}

/// From a hover, `Plane` on the north line reaches plane flight within PX4's timeout and
/// altitude loss, then holds the line as the airplane does.
#[test]
fn transitions_forward_into_level_flight() {
    let airframe = airframes::quadplane();
    let plant = QuadPlanePlant::clean(airframe);
    let mut flight_loop = quadplane_loop(&plant, forward(&airframe));
    let flight = trace(
        &mut flight_loop,
        FORWARD_AT_S + FORWARD_TIMEOUT_S + PLANE_SETTLE_S + PLANE_HOLD_S,
    );

    let plane_s = entered_s(&flight, FlightMode::Plane, FORWARD_AT_S, "forward");
    // Measured 8.2 s, losing 0.3 m.
    check!(plane_s - FORWARD_AT_S <= FORWARD_TIMEOUT_S);
    check_altitude_loss(
        transition_heights(&flight, FORWARD_AT_S, plane_s),
        "forward",
    );

    let airspeed_mps = airframe.stabilizer.plane.trim_airspeed_mps;
    let hold_s = plane_s + PLANE_SETTLE_S;
    let mut worst = LineDeviation::default();
    for sample in flight.window(hold_s, hold_s + PLANE_HOLD_S) {
        worst.observe(&sample.state, TRANSITION_ALTITUDE_M, airspeed_mps);
    }
    check!(worst.altitude_m <= ALTITUDE_BAND_M, "{worst:?}");
    check!(worst.airspeed_mps <= AIRSPEED_BAND_MPS, "{worst:?}");
    check!(worst.cross_track_m <= CROSS_TRACK_M, "{worst:?}");
}

/// From plane flight, `Copter` on a hover point where it stops, ahead of it, or behind it
/// returns to a hover within PX4's back transition time and altitude loss, keeps within that
/// loss flying to the point, and holds it within the copter's calm-air bands.
#[test]
fn transitions_back_into_a_hover() {
    let airframe = airframes::quadplane();
    let rows = [
        ("where it stops", HANDOVER_NORTH_M),
        ("ahead", HANDOVER_NORTH_M + BACK_HOVER_OFFSET_M),
        ("behind", HANDOVER_NORTH_M - BACK_HOVER_OFFSET_M),
    ];
    for (case, north_m) in rows {
        let plant = QuadPlanePlant::clean(airframe);
        let commander = forward_and_back(&airframe, BACK_AT_S, north_m);
        let mut flight_loop = quadplane_loop(&plant, commander);
        let flight = trace(
            &mut flight_loop,
            BACK_AT_S + BACK_DURATION_S + BACK_SETTLE_S + HOLD_S,
        );

        // The commander's clock sums `f32` ticks, so its switch runs a little early.
        let back_s = entered_s(&flight, FlightMode::ToCopter, BACK_AT_S - 1.0, case);
        let copter_s = entered_s(&flight, FlightMode::Copter, back_s, case);
        // Measured 5.7 s.
        check!(copter_s - back_s <= BACK_DURATION_S, "{case}");
        // Measured 0.1–0.2 m.
        let hold_s = copter_s + BACK_SETTLE_S;
        check_altitude_loss(flight.heights(back_s, hold_s), case);

        let point_m = Vec3::new(north_m, 0.0, TRANSITION_ALTITUDE_M);
        check_calm_hover(&flight, hold_s, point_m, case);
    }
}

/// Seconds into its plane leg the Alia's back transition is asked for: settled on the line at
/// trim (plane flight from about 60 s).
const ALIA_BACK_AT_S: f32 = 120.0;

/// Most the Alia's back transition climbs, in m: the wing lifts as the nose comes up to slow
/// it; no external band applies (measured 5.1 m from 45 m/s).
const ALIA_BACK_CLIMB_M: f32 = 7.0;

/// Fastest horizontal speed a back transition that ends on speed hands over at, in m/s: it
/// ends below `back_speed_mps` (5 m/s) along the nose, which pitched up reads a little under
/// the horizontal speed; no external band applies (measured 5.1 m/s on the Alia, normal and
/// fallback).
const HANDOVER_SPEED_MPS: f32 = 5.2;

/// The Alia's back transition from trim airspeed slows to `back_speed_mps` and hands over
/// before its 45 s `back_timeout_s`, the nose up while drag alone slows it less than
/// `back_decel_mps2` (#496), within PX4's altitude loss and `ALIA_BACK_CLIMB_M`.
#[test]
fn alia_back_transition_ends_on_speed() {
    let mut airframe = airframes::alia250();
    // The leg flies at 30 m, and entering plane flight the sim Alia dives through its 20 m
    // floor (`docs/tuning/quadplane.md`).
    airframe.guidance.transition.plane_min_height_m = 0.0;
    let back_timeout_s = airframe.guidance.transition.back_timeout_s;
    let plant = QuadPlanePlant::clean(airframe);
    let commander = forward_and_back(&airframe, ALIA_BACK_AT_S, 100_000.0);
    let mut flight_loop = quadplane_loop(&plant, commander);
    let flight = trace(&mut flight_loop, ALIA_BACK_AT_S + back_timeout_s + 5.0);

    let back_s = entered_s(&flight, FlightMode::ToCopter, ALIA_BACK_AT_S - 1.0, "back");
    let handover = flight.entered(FlightMode::Copter, back_s);
    let handover_mps = handover.map_or(f32::INFINITY, |s| s.state.velocity_mps.xy().norm());
    let copter_s = handover.map_or(f32::INFINITY, |s| s.time_s);
    check!(copter_s - back_s < back_timeout_s, "{copter_s}");
    check!(handover_mps <= HANDOVER_SPEED_MPS);
    let heights = transition_heights(&flight, back_s, copter_s);
    check_altitude_loss(heights, "back");
    check!(
        heights.highest_m - heights.start_m <= ALIA_BACK_CLIMB_M,
        "{heights:?}"
    );
}

/// How far the fitted Alia's highest pitch may sit from X-Plane's, in degrees: the two X-Plane
/// flights from 50 m/s are 5.5° apart.
const PITCH_UP_BAND_DEG: f32 = 5.5;

/// The back transition's limits X-Plane's Alia flew when its nose swung up: PX4's nose-up limit, in
/// radians, and its timeout, in seconds.
const SWUNG_LIMITS: (f32, f32) = (0.3, 28.0);

/// Highest the Alia may pitch slowing down, in degrees: below the 17° its wing stalls at, and the
/// most its plane side asks for. Measured 11.1° at most.
const SLOWING_PITCH_DEG: f32 = 15.0;

/// The highest pitch, in degrees, of `airframe` slowing down to a hover from `airspeed_mps`, and
/// the mode it ends in.
fn slows_down_from(mut airframe: QuadPlaneAirframe, airspeed_mps: f32) -> (f32, FlightMode) {
    airframe.guidance.transition.plane_min_height_m = 0.0;
    let back_timeout_s = airframe.guidance.transition.back_timeout_s;
    let plant = QuadPlanePlant::clean(airframe);
    let commander = forward_and_back_at(airspeed_mps, ALIA_BACK_AT_S, 100_000.0);
    let mut flight_loop = quadplane_loop(&plant, commander);
    let flight = trace(&mut flight_loop, ALIA_BACK_AT_S + back_timeout_s + 5.0);

    let back_s = entered_s(&flight, FlightMode::ToCopter, ALIA_BACK_AT_S - 1.0, "back");
    let highest_deg = flight
        .window(back_s, f32::INFINITY)
        .map(|sample| euler_angles(&sample.state.attitude).1.to_degrees())
        .fold(f32::NEG_INFINITY, f32::max);
    (highest_deg, flight.samples.last().expect("a flight").mode)
}

/// On the limits X-Plane's Alia flew, the sim's nose swings up slowing down as its did: to 47.1°
/// and 48.7° from 45 m/s, which sized its stall moment, and to 39.7° and 45.2° from 50 m/s, which
/// didn't (#1152; X-Plane's were told to land, the same back transition). Measured
/// 44.7° and 45.0°.
#[test]
fn the_alia_swings_nose_up_slowing_down_on_the_old_limits() {
    // (airspeed in m/s, X-Plane's highest pitch in degrees, the mean of two flights)
    for (airspeed_mps, xplane_deg) in [(45.0, 47.9), (50.0, 42.5)] {
        let mut airframe = airframes::alia250();
        let transition = &mut airframe.guidance.transition;
        (transition.back_pitch_max_rad, transition.back_timeout_s) = SWUNG_LIMITS;
        let (highest_deg, _) = slows_down_from(airframe, airspeed_mps);
        check!(
            (highest_deg - xplane_deg).abs() < PITCH_UP_BAND_DEG,
            "from {airspeed_mps} m/s: {highest_deg}° against X-Plane's {xplane_deg}°"
        );
    }
}

/// On its own limits the Alia slows down to a hover without the swing (#1152).
#[test]
fn the_alia_slows_down_without_swinging_nose_up() {
    for airspeed_mps in [45.0, 50.0] {
        let (highest_deg, ended) = slows_down_from(airframes::alia250(), airspeed_mps);
        check!(
            highest_deg < SLOWING_PITCH_DEG,
            "from {airspeed_mps} m/s: {highest_deg}°"
        );
        check!(ended == FlightMode::Copter, "from {airspeed_mps} m/s");
    }
}

/// A copter leg north, plane flight, and a copter leg again, as a mission flies them: each leg goes
/// on past its end, so the modes change at speed.
struct LegPlaneLeg {
    time_s: f32,
    copter_mps: f32,
    plane_mps: f32,
    /// When plane flight is asked for, and copter flight again, in s.
    plane_at_s: f32,
    leg_again_at_s: f32,
}

/// Seconds into [`LegPlaneLeg`] its first leg, its plane flight, and its second leg begin, and its
/// length: the climb; the leg up to speed; the Alia's 32 s transition and the line settled; its
/// 30 s slowing down and a leg up to speed again.
const LEG_AT_S: f32 = 30.0;
const PLANE_AT_S: f32 = 55.0;
const LEG_AGAIN_AT_S: f32 = 150.0;
const LEG_PLANE_LEG_S: f32 = 220.0;

impl Commander for LegPlaneLeg {
    fn next_command(&mut self, dt: f32, _state: &VehicleState) -> Command {
        self.time_s += dt;
        let (regime, north_m, cruise_speed_mps) = match self.time_s {
            t if t < LEG_AT_S => (FlightRegime::Copter, 0.0, self.copter_mps),
            t if t < self.plane_at_s => (FlightRegime::Copter, 100_000.0, self.copter_mps),
            t if t < self.leg_again_at_s => (FlightRegime::Plane, 100_000.0, self.plane_mps),
            _ => (FlightRegime::Copter, 100_000.0, self.copter_mps),
        };
        Command {
            arm: true,
            regime,
            input: ControlInput::Waypoint(WaypointCommand {
                position_m: Vec2::new(north_m, 0.0),
                altitude_m: TRANSITION_ALTITUDE_M,
                cruise_speed_mps,
                ..Default::default()
            }),
        }
    }
}

/// How long after a mode change the pitch asked for is held to its band, in s: an eye sees a move
/// this quick as a jump.
const JUMP_S: f32 = 0.1;

/// Most the pitch the Alia is asked for may change in [`JUMP_S`] as the mode changes, in degrees: no
/// external band applies. Measured 4.1° at most, into plane flight at 50 m/s, and 3.8° into the
/// forward transition, which limits it to 3° from the 7° its leg leans. Without what eases each in:
/// 9–15° into plane flight, 6° slowing down, and 12° into the second leg.
const ALIA_JUMP_DEG: f32 = 4.5;

/// As [`ALIA_JUMP_DEG`], of the small quadplane: measured 7.3° into the second leg, 11.3° without its
/// lateral loop starting over there.
const QUADPLANE_JUMP_DEG: f32 = 8.0;

/// Most the Alia pitches, up or down, through its legs and transitions, in degrees: below the 17° its
/// wing stalls at. Measured 11.6°; 25° with no limit on its legs' acceleration.
const ALIA_PITCH_DEG: f32 = 15.0;

/// Fastest it pitches there, in deg/s: no external band applies. Measured 12.8°/s, entering plane
/// flight at 50 m/s; 17–20°/s with no limit on the legs' acceleration or the plane pitch not eased in.
const ALIA_PITCH_RATE_DEGPS: f32 = 14.0;

/// How a flight's pitch moved.
struct Jerks {
    /// Each mode entered, and the most the pitch asked for changed in the [`JUMP_S`] after, in
    /// degrees.
    jumps_deg: Vec<(FlightMode, f32)>,
    /// From the first leg on: the most pitch, up or down, in degrees, and the fastest pitching, in
    /// deg/s.
    most_pitch_deg: f32,
    most_rate_degps: f32,
}

/// Flies `airframe` on `commander` for `seconds`.
fn jerks(mut airframe: QuadPlaneAirframe, commander: LegPlaneLeg, seconds: f32) -> Jerks {
    airframe.guidance.transition.plane_min_height_m = 0.0;
    let mut flight_loop = quadplane_loop(&QuadPlanePlant::clean(airframe), commander);
    let mut mode = FlightMode::Copter;
    let mut asked_deg = 0.0;
    // Seconds the mode was entered, and the pitch asked for before.
    let (mut entered_s, mut before_deg) = (0.0, 0.0_f32);
    let mut jerks = Jerks {
        jumps_deg: Vec::new(),
        most_pitch_deg: 0.0,
        most_rate_degps: 0.0,
    };
    fly(&mut flight_loop, seconds, |flight_loop, time_s| {
        let flown = flight_loop.guidance().flight_mode().expect("a mode").mode;
        if flown != mode {
            jerks.jumps_deg.push((flown, 0.0));
            (mode, entered_s, before_deg) = (flown, time_s, asked_deg);
        }
        asked_deg = match flight_loop.setpoint() {
            Setpoint::Attitude(hover) => hover.pitch_rad,
            Setpoint::Blend(blend) if flown == FlightMode::Copter => blend.hover.pitch_rad,
            Setpoint::Blend(blend) => blend.plane.pitch_rad,
            Setpoint::Plane(plane) => plane.pitch_rad,
            other => panic!("{other:?}"),
        }
        .to_degrees();
        if let Some((_, most_deg)) = jerks.jumps_deg.last_mut()
            && time_s - entered_s < JUMP_S
        {
            *most_deg = most_deg.max((asked_deg - before_deg).abs());
        }
        if time_s > LEG_AT_S {
            let state = flight_loop.state();
            let (_, pitch_rad, _) = euler_angles(&state.attitude);
            jerks.most_pitch_deg = jerks.most_pitch_deg.max(pitch_rad.to_degrees().abs());
            let rate_radps = state.angular_velocity_radps.y.abs();
            jerks.most_rate_degps = jerks.most_rate_degps.max(rate_radps.to_degrees());
        }
    });
    jerks
}

/// From a copter leg to plane flight to a copter leg, the pitch asked for doesn't jump as the mode
/// changes, and the Alia pitches gently throughout (#1152).
#[test]
fn flies_from_leg_to_plane_to_leg_without_jerking_its_nose() {
    let (quadplane, alia) = (airframes::quadplane(), airframes::alia250());
    let any = f32::INFINITY;
    // (case, airframe, copter and plane speeds in m/s, most pitch jump in degrees, most pitch in
    // degrees, fastest pitching in deg/s)
    let rows = [
        (
            "quadplane",
            quadplane,
            8.0,
            18.0,
            QUADPLANE_JUMP_DEG,
            any,
            any,
        ),
        (
            "Alia",
            alia,
            15.0,
            45.0,
            ALIA_JUMP_DEG,
            ALIA_PITCH_DEG,
            ALIA_PITCH_RATE_DEGPS,
        ),
        (
            "Alia, fast",
            alia,
            15.0,
            50.0,
            ALIA_JUMP_DEG,
            ALIA_PITCH_DEG,
            ALIA_PITCH_RATE_DEGPS,
        ),
    ];
    for (case, airframe, copter_mps, plane_mps, jump_deg, pitch_deg, rate_degps) in rows {
        let commander = LegPlaneLeg {
            time_s: 0.0,
            copter_mps,
            plane_mps,
            plane_at_s: PLANE_AT_S,
            leg_again_at_s: LEG_AGAIN_AT_S,
        };
        let flown = jerks(airframe, commander, LEG_PLANE_LEG_S);
        let entered: Vec<FlightMode> = flown.jumps_deg.iter().map(|jump| jump.0).collect();
        let expected = [
            FlightMode::ToPlane,
            FlightMode::Plane,
            FlightMode::ToCopter,
            FlightMode::Copter,
        ];
        check!(entered == expected, "{case}");
        for (entered, most_deg) in flown.jumps_deg {
            check!(most_deg < jump_deg, "{case}: {most_deg}° into {entered:?}");
        }
        let (most_deg, most_degps) = (flown.most_pitch_deg, flown.most_rate_degps);
        check!(most_deg < pitch_deg, "{case}: {most_deg}°");
        check!(most_degps < rate_degps, "{case}: {most_degps}°/s");
    }
}

/// How long a canceled transition is flown on for, in s: the Alia's 25 s slowing down, and a leg up
/// to speed.
const AFTER_CANCEL_S: f32 = 45.0;

/// A forward transition canceled part way, on a leg or out of a hover, doesn't throw the nose about
/// either (#1152). No external band applies: each row's are its measured values and about a
/// fifth over.
#[test]
fn a_canceled_transition_does_not_jerk_the_nose() {
    use FlightMode::{Copter, ToCopter, ToPlane};
    let (quadplane, alia) = (airframes::quadplane(), airframes::alia250());
    let straight_back: &[FlightMode] = &[ToPlane, Copter];
    let slowed_first: &[FlightMode] = &[ToPlane, ToCopter, Copter];
    let (small, large) = ((8.0, 18.0), (15.0, 45.0));
    // (case, airframe, (copter, plane speeds in m/s), plane flight asked for at, canceled after, in
    // s, modes entered, most pitch jump in degrees, most pitch in degrees, fastest in deg/s)
    let rows = [
        (
            "quadplane, hover, 3 s",
            quadplane,
            small,
            LEG_AT_S,
            3.0,
            straight_back,
            12.5,
            7.5,
            48.0,
        ),
        (
            "quadplane, hover, 4 s",
            quadplane,
            small,
            LEG_AT_S,
            4.0,
            straight_back,
            16.5,
            7.5,
            57.0,
        ),
        (
            "quadplane, hover, 6 s",
            quadplane,
            small,
            LEG_AT_S,
            6.0,
            straight_back,
            10.0,
            7.5,
            31.0,
        ),
        (
            "quadplane, leg, 3 s",
            quadplane,
            small,
            PLANE_AT_S,
            3.0,
            straight_back,
            15.5,
            7.5,
            56.0,
        ),
        (
            "Alia, leg, 4 s",
            alia,
            large,
            PLANE_AT_S,
            4.0,
            straight_back,
            11.0,
            11.0,
            11.0,
        ),
        (
            "Alia, leg, 8 s",
            alia,
            large,
            PLANE_AT_S,
            8.0,
            slowed_first,
            5.5,
            15.0,
            14.0,
        ),
        (
            "Alia, leg, 28 s",
            alia,
            large,
            PLANE_AT_S,
            28.0,
            slowed_first,
            7.7,
            15.0,
            16.0,
        ),
    ];
    for (case, airframe, speeds, plane_at_s, after_s, modes, jump_deg, pitch_deg, rate_degps) in
        rows
    {
        let commander = LegPlaneLeg {
            time_s: 0.0,
            copter_mps: speeds.0,
            plane_mps: speeds.1,
            plane_at_s,
            leg_again_at_s: plane_at_s + after_s,
        };
        let flown = jerks(airframe, commander, plane_at_s + after_s + AFTER_CANCEL_S);
        let entered: Vec<FlightMode> = flown.jumps_deg.iter().map(|jump| jump.0).collect();
        check!(entered == modes, "{case}");
        let most_jump_deg = flown
            .jumps_deg
            .iter()
            .fold(0.0, |most, jump| jump.1.max(most));
        let (most_deg, most_degps) = (flown.most_pitch_deg, flown.most_rate_degps);
        check!(most_jump_deg < jump_deg, "{case}: {most_jump_deg}°");
        check!(most_deg < pitch_deg, "{case}: {most_deg}°");
        check!(most_degps < rate_degps, "{case}: {most_degps}°/s");
    }
}

/// With too little pusher thrust to reach the airspeed gate, the forward transition waits on
/// the lift rotors and times out to `Copter` within PX4's altitude loss, then hovers where it
/// timed out within the copter's calm-air bands, though `Plane` is still asked for toward a
/// waypoint 100 km north (#453).
#[test]
fn times_out_short_of_the_airspeed_gate() {
    let mut airframe = airframes::quadplane();
    airframe.guidance.transition.forward_thrust = WEAK_PUSHER_THRUST;
    let plant = QuadPlanePlant::clean(airframe);
    let mut flight_loop = quadplane_loop(&plant, forward(&airframe));
    let flight = trace(
        &mut flight_loop,
        FORWARD_AT_S + FORWARD_TIMEOUT_S + HOVER_SETTLE_S + HOLD_S,
    );

    let fastest_mps = flight
        .window(FORWARD_AT_S, FORWARD_AT_S + FORWARD_TIMEOUT_S)
        .filter_map(|sample| sample.state.airspeed_mps)
        .fold(0.0, f32::max);
    check!(fastest_mps < airframe.guidance.transition.min_airspeed_mps);
    let ramp_s = entered_s(&flight, FlightMode::ToPlane, FORWARD_AT_S, "forward");
    check!(flight.entered(FlightMode::Plane, ramp_s).is_none());
    let ended = flight.entered(FlightMode::Copter, ramp_s);
    check!(ended.map(|sample| sample.refusal) == Some(Some(ModeRefusal::TransitionTimeout)));
    let copter_s = ended.map_or(f32::INFINITY, |sample| sample.time_s);
    // The timeout trips on the tick after it runs out.
    let tolerance_s = 2.0 * TICK.as_secs_f32();
    check!((copter_s - ramp_s - FORWARD_TIMEOUT_S).abs() < tolerance_s);
    // Measured 0.01 m.
    check_altitude_loss(transition_heights(&flight, ramp_s, copter_s), "timeout");
    if let Some(ended) = ended {
        let hold_s = copter_s + HOVER_SETTLE_S;
        check_calm_hover(&flight, hold_s, ended.state.position_m, "timeout");
    }
}

/// Seconds after [`SINK_AT_S`] by which the Alia's fallback has handed the hover over: its
/// forward transition alone takes 44 s (measured 84.7 s in all).
const ALIA_SINK_WATCH_S: f32 = 95.0;

/// A plane leg sinking through the plane minimum height falls back to copter flight no
/// further than `FALLBACK_LOSS_M` below it, then hovers where the hover took over within the
/// copter's calm-air bands, `Plane` still refused (#450). The Alia falls back above the floor
/// because it enters plane flight level (#491); it hands over at speed, and its hover after is
/// the quadplane's to judge.
#[test]
fn falls_back_below_the_plane_minimum_height() {
    let cases = [
        ("quadplane", airframes::quadplane(), SINK_WATCH_S, true),
        ("alia250", airframes::alia250(), ALIA_SINK_WATCH_S, false),
    ];
    for (name, mut airframe, watch_s, judge_hover) in cases {
        airframe.guidance.transition.plane_min_height_m = PLANE_FLOOR_M;
        let plant = QuadPlanePlant::clean(airframe);
        let commander = sinking_leg(airframe.stabilizer.plane.trim_airspeed_mps);
        let mut flight_loop = quadplane_loop(&plant, commander);
        let flight = trace(
            &mut flight_loop,
            SINK_AT_S + watch_s + STOP_SETTLE_S + HOLD_S,
        );

        let hover = check_falls_back(&flight, SINK_AT_S + watch_s, name);
        if let Some(hover) = hover.filter(|_| judge_hover) {
            let hold_s = hover.time_s + STOP_SETTLE_S;
            check_calm_hover(&flight, hold_s, hover.state.position_m, name);
        }
    }
}

/// Seconds after [`SINK_AT_S`] a descent out of a transition is watched: the Alia reaches the
/// ground from 60 m at 60.4 s, and 70 m from 100 m at 68.7 s (measured).
const DESCENT_WATCH_S: f32 = 75.0;

/// The Alia transitioning into a descending plane leg sinks no faster than its
/// `PGUID_SINK_MAX` (plus [`SINK_MARGIN_MPS`]) all the way down: the forward transition
/// leaves the wing level, not pitched toward the lower altitude and unloaded (19–23 m/s, then
/// a stall, #491). (hover m, leg altitude m): toward the ground, and a 30 m step down.
#[test]
fn alia_descends_out_of_a_transition_within_its_sink_limit() {
    let airframe = airframes::alia250();
    let limit_mps = airframe.guidance.plane.tecs.max_sink_mps + SINK_MARGIN_MPS;
    let airspeed_mps = airframe.stabilizer.plane.trim_airspeed_mps;
    for (from_m, to_m) in [(60.0, -100.0), (100.0, 70.0)] {
        let sink_mps = alia_peak_descent_sink_mps(descending_leg(from_m, to_m, airspeed_mps));
        check!(sink_mps <= limit_mps, "{from_m} → {to_m} m: {sink_mps} m/s");
    }
}

/// The turn onto the Alia's descending leg on `flights/alia_descent_lap.csv`, in degrees right
/// of the heading it transitions on: it enters plane flight along runway 11 (122°), and the
/// leg runs west (#547).
const LAP_TURN_DEG: f32 = 151.0;

/// The lap's descending leg against the Alia's trim airspeed, in m/s: 50 m/s against 45.
const LAP_FASTER_MPS: f32 = 5.0;

/// The Alia descending 100 m out of a transition onto a leg that turns it 151°, at the lap's
/// 50 m/s, sinks no faster than its `PGUID_SINK_MAX` (plus [`SINK_MARGIN_MPS`]): banked at
/// its 20° cap through the turn, the wing's lift points 7% less up. Measured 5.205 m/s on
/// speed weight 0.8, 0.045 m/s inside the limit; 5.12 on 1, and 5.257 past it on 0.7 (#582).
/// On speed weight 1 and TECS's default 5 s time constant, 5.28 m/s here and 5.65 m/s in
/// X-Plane (#547).
#[test]
fn alia_descends_through_a_turn_within_its_sink_limit() {
    let airframe = airframes::alia250();
    let limit_mps = airframe.guidance.plane.tecs.max_sink_mps + SINK_MARGIN_MPS;
    let airspeed_mps = airframe.stabilizer.plane.trim_airspeed_mps + LAP_FASTER_MPS;
    let commander = turning_descent_leg(100.0, 0.0, airspeed_mps, LAP_TURN_DEG.to_radians());
    let sink_mps = alia_peak_descent_sink_mps(commander);
    check!(sink_mps <= limit_mps, "{sink_mps} m/s");
}

/// The Alia's fastest sink in plane flight on `commander`'s descent out of a transition, in
/// m/s. The sink limit, not the fallback, is under test: the leg may sink to the ground.
fn alia_peak_descent_sink_mps(commander: Forward) -> f32 {
    let mut airframe = airframes::alia250();
    airframe.guidance.transition.plane_min_height_m = 0.0;
    let plant = QuadPlanePlant::clean(airframe);
    let mut flight_loop = quadplane_loop(&plant, commander);
    let flight = trace(&mut flight_loop, SINK_AT_S + DESCENT_WATCH_S);

    let plane_s = entered_s(&flight, FlightMode::Plane, SINK_AT_S, "descent");
    flight
        .window(plane_s, f32::INFINITY)
        .filter(|sample| sample.mode == FlightMode::Plane)
        .map(|sample| -sample.state.velocity_mps.z)
        .fold(0.0, f32::max)
}

/// The Alia's dive pitch, nose up positive: with [`ALIA_DIVE_THRUST`], 6.2 m/s of sink at
/// 53 m/s by the floor (measured), past its 5 m/s `PGUID_SINK_MAX`.
const ALIA_DIVE_PITCH_DEG: f32 = -7.0;

/// The Alia's pusher thrust through the dive, `[0, 1]`.
const ALIA_DIVE_THRUST: f32 = 0.5;

/// The Alia diving through the plane minimum height at cruise speed falls back no further than
/// `FALLBACK_LOSS_M` below it: the lift rotors take all the lift at once (#493). It hands over
/// on speed (#496); the hover after is the quadplane's to judge.
#[test]
fn falls_back_at_cruise_speed_on_full_lift() {
    let mut airframe = airframes::alia250();
    airframe.guidance.transition.plane_min_height_m = PLANE_FLOOR_M;
    let plant = QuadPlanePlant::clean(airframe);
    let commander = DivingLeg::new(
        airframe.stabilizer.plane.trim_airspeed_mps,
        ALIA_DIVE_PITCH_DEG.to_radians(),
        ALIA_DIVE_THRUST,
        PLANE_FLOOR_M,
    );
    let mut flight_loop = quadplane_loop(&plant, commander);
    let flight = trace(&mut flight_loop, DIVE_AT_S + DIVE_WATCH_S);

    if let Some(hover) = check_falls_back(&flight, DIVE_AT_S + DIVE_WATCH_S, "fallback") {
        let handover_mps = hover.state.velocity_mps.xy().norm();
        check!(handover_mps <= HANDOVER_SPEED_MPS, "on speed (#496)");
    }
}

/// A link flying [`Forward`] that goes silent [`SILENT_AFTER_S`] into the forward transition.
struct SilentLink {
    commander: Forward,
    elapsed_s: f32,
}

impl Commander for SilentLink {
    fn next_command(&mut self, dt: f32, state: &VehicleState) -> Command {
        self.elapsed_s += dt;
        self.commander.next_command(dt, state)
    }
}

impl LinkedCommander for SilentLink {
    fn since_update_s(&self) -> Option<f32> {
        Some((self.elapsed_s - FORWARD_AT_S - SILENT_AFTER_S).max(0.0))
    }

    fn sync_arm(&mut self, _armed: bool) {}

    fn sync_regime(&mut self, _regime: FlightRegime) {}
}

/// The link going silent mid forward transition hands over to `HoldCommander`, which asks for
/// `Copter`: the transition ends back on the lift rotors within PX4's altitude loss, and the
/// hold stops it and keeps it there.
#[test]
fn link_loss_mid_transition_returns_to_a_hover() {
    let airframe = airframes::quadplane();
    let plant = QuadPlanePlant::clean(airframe);
    let link = SilentLink {
        commander: forward(&airframe),
        elapsed_s: 0.0,
    };
    // The hold alone, past the land a link lost for good ends in.
    let config = FailsafeConfig {
        land_after_s: 0.0,
        ..FailsafeConfig::default()
    };
    let commander = FailsafeCommander::new(link, HoldCommander::default(), config)
        .expect("valid failsafe config");
    let mut flight_loop = quadplane_loop(&plant, commander);
    let flight = trace(
        &mut flight_loop,
        FORWARD_AT_S + FORWARD_TIMEOUT_S + LINK_LOSS_SETTLE_S + HOLD_S,
    );

    let ramp_s = entered_s(&flight, FlightMode::ToPlane, FORWARD_AT_S, "forward");
    let ended = flight.entered(FlightMode::Copter, ramp_s);
    check!(ended.map(|sample| sample.refusal) == Some(None));
    let copter_s = ended.map_or(f32::INFINITY, |sample| sample.time_s);
    let silent_s = FORWARD_AT_S + SILENT_AFTER_S;
    // The failsafe trips on the tick after the timeout runs out.
    check!(copter_s - silent_s <= config.timeout_s + 2.0 * TICK.as_secs_f32());
    // Measured 0.1 m.
    check_altitude_loss(transition_heights(&flight, ramp_s, copter_s), "link loss");

    // The hold latches where the fallback engaged.
    let point_m = flight
        .at(copter_s)
        .map_or(Vec3::repeat(f32::NAN), |sample| sample.state.position_m);
    check_calm_hover(&flight, copter_s + LINK_LOSS_SETTLE_S, point_m, "link loss");
}

/// The forward transition's hover thrust tick to tick, and how far above the altitude it holds
/// the vehicle rose.
#[derive(Debug, Default)]
struct HoverThrust {
    hold_m: Option<f32>,
    previous: Option<f32>,
    largest_step: f32,
    above_hold_m: f32,
}

impl TelemetryPublisher for HoverThrust {
    fn publish(&mut self, record: &TelemetryRecord) {
        if record.flight_mode.mode != FlightMode::ToPlane {
            self.previous = None;
            return;
        }
        let altitude_m = record.state.position_m.z;
        let hold_m = *self.hold_m.get_or_insert(altitude_m);
        self.above_hold_m = self.above_hold_m.max(altitude_m - hold_m);
        let thrust = record.setpoint.thrust();
        if let Some(previous) = self.previous {
            self.largest_step = self.largest_step.max((thrust - previous).abs());
        }
        self.previous = Some(thrust);
    }
}

/// An updraft lifting a forward transition past the leash above the altitude it holds moves
/// the lift rotors' thrust smoothly: the descent feedforward stepped in there, half of full
/// thrust in one tick, and chattered the Alia's lift rotors in X-Plane (#445).
#[test]
fn updraft_in_a_transition_moves_the_hover_thrust_smoothly() {
    let airframe = airframes::quadplane();
    let updraft = Wind {
        // Strong enough to lift the transition past the leash under total energy control,
        // which holds the plane side's height against 1 m/s (0.4 m above; #454).
        steady_mps: Vec3::new(0.0, 0.0, 2.5),
        gust: None,
    };
    let plant = QuadPlanePlant::in_wind(airframe, updraft);
    let mut flight_loop = quadplane_pipeline(&plant, forward(&airframe), HoverThrust::default());
    fly(
        &mut flight_loop,
        FORWARD_AT_S + FORWARD_TIMEOUT_S,
        |_, _| {},
    );
    let (.., hover) = flight_loop.into_parts();

    // Measured 2.0 m: the transition crosses the leash.
    check!(hover.above_hold_m > DEFAULT_ALTITUDE_LEASH_M, "{hover:?}");
    // Measured 0.003 (0.544 with the step, in 1 m/s).
    check!(hover.largest_step < 0.05, "{hover:?}");
}

/// A quadplane cruising on its wings that loses its height estimate descends (the estimator
/// failsafe's reaction) and disarms on the ground, not in the back transition: there the wings
/// hold it up through a thrust cut, which reads as no fall, and only its ground speed shows it
/// is still flying. Measured: the descend starts 1 s after the loss, and the vehicle disarms
/// on the ground 41.5–41.7 s after it, never in the air (#736).
#[test]
fn a_cruise_that_loses_its_height_descends_and_disarms_on_the_ground() {
    /// Height under which the vehicle is on the ground, in m (as in the copter's descend test).
    const ON_GROUND_M: f32 = 0.03;
    /// How long after the loss, in s, the vehicle must be disarmed: 41.5–41.7 s measured, from
    /// 30 m at the descend's 1 m/s sink; the rest is margin.
    const DISARMED_WITHIN_S: f32 = 60.0;
    let trusted = EstimatorHealth {
        tilt: true,
        heading: true,
        vertical: true,
        horizontal: true,
    };
    // In plane flight, early and late in the cruise.
    for lost_at_s in [45.0_f32, 60.0] {
        let airframe = airframes::quadplane();
        let plant = QuadPlanePlant::clean(airframe);
        let failsafe =
            EstimatorFailsafe::new(forward(&airframe), EstimatorFailsafeConfig::default())
                .expect("valid estimator failsafe config");
        let mut flight_loop = quadplane_loop(&plant, failsafe);
        flight_loop.commander_mut().set_health(trusted);
        let mut descended = false;
        let mut disarmed_at = None;
        for tick in 1..=common::ticks(lost_at_s + DISARMED_WITHIN_S) {
            flight_loop.step(TICK);
            let t = common::seconds(tick);
            if t >= lost_at_s {
                flight_loop.commander_mut().set_health(EstimatorHealth {
                    vertical: false,
                    ..trusted
                });
            }
            descended |= flight_loop.commander().is_descending();
            if disarmed_at.is_none() && !flight_loop.armed() {
                disarmed_at = Some((t, flight_loop.state().position_m.z));
            }
        }
        check!(descended, "lost at {lost_at_s} s");
        let Some((t, height_m)) = disarmed_at else {
            panic!("lost at {lost_at_s} s: never disarmed");
        };
        check!(
            height_m < ON_GROUND_M,
            "lost at {lost_at_s} s: disarmed at {t} s, {height_m} m up"
        );
    }
}
