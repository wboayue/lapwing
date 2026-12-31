//! Transitions on `airframes::tailsitter()`: forward from a hover to plane flight, back to a
//! hover, and the ways a forward transition ends early (and `airframes::explora()`'s back ramp
//! against RealFlight's), against PX4's VTOL transition limits
//! (PX4 main `edeba2f`, `src/modules/vtol_att_control/vtol_att_control_params.yaml`).

mod common;

use core::f32::consts::FRAC_PI_2;
use std::cell::Cell;
use std::rc::Rc;

use assert2::check;
use lapwing::guidance::vtol::{TailsitterGuidance, TransitionConfig};
use lapwing::mixers::TableMixer;
use lapwing::stabilizers::vtol::TailsitterStabilizer;
use lapwing::{
    ActuatorCommand, Command, ControlInput, ControlOutput, FlightLoop, FlightMode,
    FlightModeReport, Guidance, Mixer, ModeRefusal, Saturation, TelemetryPublisher,
    TelemetryRecord, Vec3, VehicleState, WaypointCommand,
};
use lapwing_sim::airframes::TailsitterAirframe;
use lapwing_sim::{Gust, Wind, airframes};

use common::plane::{
    AIRSPEED_BAND_MPS, ALTITUDE_BAND_M, Interlude, LineDeviation, north_line_command,
};
use common::tailsitter::{
    TailsitterPlant, forward, forward_and_back, forward_and_back_onto, tailsitter_loop,
    tailsitter_pipeline, view_angles,
};
use common::transition::{
    ALTITUDE_LOSS_AFTER_S, BACK_DURATION_S, CROSS_TRACK_M, FORWARD_AT_S, FORWARD_TIMEOUT_S, HOLD_S,
    Heights, HoverDeviation, PLANE_FLOOR_M, PLANE_HOLD_S, PLANE_SETTLE_S, SINK_AT_S, SINK_WATCH_S,
    TRANSITION_ALTITUDE_M, check_altitude_loss, check_falls_back, entered_s, sinking_leg, trace,
    transition_heights,
};
use common::{
    ARRIVAL_UNDERSHOOT_M, CALM_ALTITUDE_M, CALM_ANGLE_DEG, CALM_HORIZONTAL_M, HOVER_SETTLE_S, TICK,
    fly, from_squared_curve, hover_at, to_squared_curve, waypoint,
};

/// When the back transition is requested: 23 s into plane flight, settled on the line.
const BACK_AT_S: f32 = 45.0;

/// Where the hover after the back transition holds, m north on the line: about where it comes
/// to a stop. The back transition begins at 340 m and hands over at 370.8 m, at 2.4 m/s, and
/// the hover, braking at its 1 m/s² velocity shaping, stops about 2.2 m on (measured); it
/// holds its heading belly north.
const BACK_HOVER_NORTH_M: f32 = 372.0;

/// Seconds the hover settles after the back transition before the hold is judged. It arrives
/// at 2.4 m/s and stops 1 m past the point: measured 0.06 m off after 12 s, 0.12 m after
/// 10 s.
const BACK_SETTLE_S: f32 = 12.0;

/// Most the back transition climbs above the height it began at, in m, until
/// [`ALTITUDE_LOSS_AFTER_S`] after it ends: no external band applies. Measured 9.5 m, under
/// the 10–12 m the eXplora climbed at hover thrust (#343), with 1 m of margin.
const BACK_CLIMB_M: f32 = 10.5;

/// The back transition's ramp thrusts, below the airframe's, that stall it nose-high: without
/// the sink guard both fall 30 m to the ground (measured, #343).
const STALLING_BACK_THRUSTS: [f32; 2] = [0.3, 0.5];

/// Most the hover sinks after the back handover, in m/s, over `max_descent_mps` (3): no
/// external band applies. A plain waypoint descent on `quad_x` peaks at 3.31 m/s (measured),
/// so 0.5 leaves about 0.2 of margin. Without the altitude leash the fast ramp sank 3.89, and
/// 4.31 with the thrust floor (#400).
const DESCENT_MARGIN_MPS: f32 = 0.5;

/// Seconds after the back handover that [`DESCENT_MARGIN_MPS`] is watched: the descent to the
/// hover point and its arrival (measured 4.2 s).
const DESCENT_WATCH_S: f32 = 20.0;

/// When `Plane` is requested on the way up, in s: below `min_height_m` (measured 1.6 m).
const LOW_REQUEST_S: f32 = 1.0;

/// Checks the highest of `heights` is within [`BACK_CLIMB_M`] above their start.
fn check_climb(heights: Heights, what: &str) {
    let climbed_m = heights.highest_m - heights.start_m;
    check!(
        climbed_m <= BACK_CLIMB_M,
        "{what}: climbed {climbed_m} m, {heights:?}"
    );
}

/// Where a tick falls around the first back transition: before it, on its ramp, or the given
/// seconds after the switch from `ToCopter` into `Copter`.
#[derive(Debug, Clone, Copy, PartialEq)]
enum BackPhase {
    Before,
    Ramp,
    HandedOver(f32),
}

/// Follows a flight's ticks into [`BackPhase`]s.
#[derive(Debug, Default)]
struct BackHandover {
    on_ramp: bool,
    handed_over_s: Option<f32>,
}

impl BackHandover {
    /// The phase of `record`, the flight's next tick.
    fn observe(&mut self, record: &TelemetryRecord) -> BackPhase {
        if let Some(handed_over_s) = self.handed_over_s.as_mut() {
            *handed_over_s += record.dt.as_secs_f32();
            return BackPhase::HandedOver(*handed_over_s);
        }
        match record.flight_mode.mode {
            FlightMode::ToCopter => {
                self.on_ramp = true;
                BackPhase::Ramp
            }
            FlightMode::Copter if self.on_ramp => {
                self.handed_over_s = Some(0.0);
                BackPhase::HandedOver(0.0)
            }
            _ => BackPhase::Before,
        }
    }

    /// Whether the flight has handed over from `ToCopter` to `Copter`.
    fn handed_over(&self) -> bool {
        self.handed_over_s.is_some()
    }
}

/// Checks a hold against the copter's calm-air hover bands (`hover.rs`).
fn check_calm_hover(worst: &HoverDeviation, what: &str) {
    check!(worst.altitude_m < CALM_ALTITUDE_M, "{what}: {worst:?}");
    check!(worst.horizontal_m < CALM_HORIZONTAL_M, "{what}: {worst:?}");
    check!(worst.tilt_deg < CALM_ANGLE_DEG, "{what}: {worst:?}");
    check!(worst.heading_deg < CALM_ANGLE_DEG, "{what}: {worst:?}");
}

/// The airframe's hover tilt and plane pitch caps sit short of where the ramps hand over, so
/// the transitions below complete only by flying past them (#388).
#[test]
fn ramps_hand_over_past_the_stabilizer_caps() {
    let airframe = airframes::tailsitter();
    let transition = airframe.guidance.transition;
    let stabilizer = airframe.stabilizer;
    check!(stabilizer.hover.attitude.max_angles_rad.y < transition.forward_done_rad);
    check!(stabilizer.plane.max_pitch_rad < FRAC_PI_2 - transition.back_done_rad);
}

/// From a hover, `Plane` on the north line reaches plane flight within PX4's timeout and
/// altitude loss, then holds the line as the airplane does.
#[test]
fn transitions_forward_into_level_flight() {
    let airframe = airframes::tailsitter();
    let plant = TailsitterPlant::clean(airframe);
    let mut flight_loop = tailsitter_loop(&plant, forward(&airframe));
    let flight = trace(
        &mut flight_loop,
        FORWARD_AT_S + FORWARD_TIMEOUT_S + PLANE_SETTLE_S + PLANE_HOLD_S,
    );

    let plane_s = entered_s(&flight, FlightMode::Plane, FORWARD_AT_S, "forward");
    // Measured 2.2 s, handing over at the 10 m/s airspeed gate.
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

/// From plane flight, `Copter` on a hover point ahead returns to a hover within PX4's back
/// transition time and altitude loss and within [`BACK_CLIMB_M`], handing over with the sink
/// guard idle (not sinking past its limit), then holds it within the copter's calm-air bands
/// (`hover.rs`).
#[test]
fn transitions_back_into_a_hover() {
    let airframe = airframes::tailsitter();
    let plant = TailsitterPlant::clean(airframe);
    let commander = forward_and_back(&airframe, BACK_AT_S, BACK_HOVER_NORTH_M);
    let mut flight_loop = tailsitter_loop(&plant, commander);
    let flight = trace(
        &mut flight_loop,
        BACK_AT_S + BACK_DURATION_S + BACK_SETTLE_S + HOLD_S,
    );

    check!(flight.entered(FlightMode::ToCopter, BACK_AT_S).is_some());
    let copter_s = entered_s(&flight, FlightMode::Copter, BACK_AT_S, "back");
    // Measured 1.3 s.
    check!(copter_s - BACK_AT_S <= BACK_DURATION_S);
    let heights = transition_heights(&flight, BACK_AT_S, copter_s);
    check_altitude_loss(heights, "back");
    check_climb(heights, "back");
    // Measured 0.8 m/s of sink.
    let sink_limit_mps = airframe.guidance.transition.back_sink_limit_mps;
    let handover_climb_mps = flight
        .at(copter_s)
        .map_or(f32::NAN, |sample| sample.state.velocity_mps.z);
    check!(
        handover_climb_mps >= -sink_limit_mps,
        "sinking {handover_climb_mps} m/s"
    );

    let point_m = Vec3::new(BACK_HOVER_NORTH_M, 0.0, TRANSITION_ALTITUDE_M);
    let hold_s = copter_s + BACK_SETTLE_S;
    let mut worst = HoverDeviation::default();
    for sample in flight.window(hold_s, hold_s + HOLD_S) {
        worst.observe(&sample.state, point_m);
    }
    check_calm_hover(&worst, "back");
}

/// The airframe on the core default back ramp (50°/s, done at 45°), which hands over to the
/// hover climbing about 6 m/s (#343).
fn on_fast_back_ramp(mut airframe: TailsitterAirframe) -> TailsitterAirframe {
    let fast = TransitionConfig::default();
    airframe.guidance.transition = TransitionConfig {
        back_rate_radps: fast.back_rate_radps,
        back_done_rad: fast.back_done_rad,
        back_thrust: fast.back_thrust,
        ..airframe.guidance.transition
    };
    airframe
}

/// A hover handed over still climbing, on the fast back ramp, descends to its point no faster
/// than `max_descent_mps` plus [`DESCENT_MARGIN_MPS`], with no thrust floor or one high enough
/// to hold it up through the climb after the handover and into the descent: its altitude
/// target doesn't run ahead of the climb (#400), nor does its descent speed up while the floor
/// holds the vehicle up (#814). A floor up to 0.86 of hover thrust binds only in the first 2 s
/// after the handover, while the altitude loop brakes the climb, and leaves this descent
/// unchanged; the eXplora's (0.65 of its 0.87 hover) is below that.
#[test]
fn hover_after_a_climbing_handover_descends_at_the_limit() {
    // Thrust floor as a share of hover thrust. A descent that speeds up while the floor holds
    // sinks 3.60, 3.69, and 3.65 m/s at these floors (#814).
    for floor_share in [0.0, 0.92, 0.95, 0.97] {
        let mut airframe = on_fast_back_ramp(airframes::tailsitter());
        let hover = &mut airframe.guidance.hover;
        hover.thrust.min_thrust = floor_share * hover.altitude.hover_thrust;
        let plant = TailsitterPlant::clean(airframe);
        let commander = forward_and_back(&airframe, BACK_AT_S, BACK_HOVER_NORTH_M);
        let mut flight_loop = tailsitter_loop(&plant, commander);
        let flight = trace(
            &mut flight_loop,
            BACK_AT_S + BACK_DURATION_S + DESCENT_WATCH_S,
        );

        let handover = flight.entered(FlightMode::Copter, BACK_AT_S);
        let climb_mps = handover.map_or(f32::NAN, |sample| sample.state.velocity_mps.z);
        // Measured 5.9 m/s.
        check!(
            climb_mps > 0.0,
            "floor {floor_share}: handed over at {climb_mps} m/s"
        );
        let copter_s = handover.map_or(f32::INFINITY, |sample| sample.time_s);
        let fastest_sink_mps = flight
            .window(copter_s, copter_s + DESCENT_WATCH_S)
            .map(|sample| -sample.state.velocity_mps.z)
            .fold(f32::NEG_INFINITY, f32::max);
        // Measured 3.38 m/s with no floor, 3.19, 3.12, and 3.10 with them.
        let limit_mps = airframe.guidance.hover.max_descent_mps + DESCENT_MARGIN_MPS;
        check!(
            fastest_sink_mps <= limit_mps,
            "floor {floor_share}: sank {fastest_sink_mps} m/s"
        );
    }
}

/// Descent limit, in m/s, the climbing handover is flown at: the eXplora's when its hover,
/// handed over climbing, sank 2.75 m/s in RealFlight (#462). At it a target starting at rest
/// sinks past [`HANDOVER_SINK_MARGIN_MPS`], so the test catches one.
const HANDOVER_DESCENT_MPS: f32 = 1.5;

/// A back ramp thrust that hands the sim tailsitter to the hover climbing (measured
/// +3.4 m/s), as the RealFlight eXplora's 0.75 hands over at about +1.9 m/s (#462).
const CLIMBING_BACK_THRUST: f32 = 0.7;

/// Seconds after the back handover the sink is watched: where the RealFlight eXplora sank
/// fastest (#462).
const HANDOVER_SINK_WATCH_S: f32 = 3.0;

/// Most the hover sinks in [`HANDOVER_SINK_WATCH_S`] after a climbing handover, in m/s, over
/// [`HANDOVER_DESCENT_MPS`]: no external band applies. Measured 1.61 m/s with the climb shed;
/// a target starting at rest sank 1.98 (#462).
const HANDOVER_SINK_MARGIN_MPS: f32 = 0.25;

/// Most the hover rises above its handover height, in m, beyond the v² / (2 · `climb_decel_mps2`)
/// that shedding the handover's climb takes. Measured 2.6 m against 2.4 m to shed +3.4 m/s at
/// 2.5 m/s² (#462).
const HANDOVER_RISE_MARGIN_M: f32 = 1.0;

/// A hover handed over climbing sheds the climb instead of cutting thrust to stop it: it sinks
/// no faster than [`HANDOVER_DESCENT_MPS`] plus [`HANDOVER_SINK_MARGIN_MPS`] in the first
/// [`HANDOVER_SINK_WATCH_S`], and rises no more than shedding the climb takes plus
/// [`HANDOVER_RISE_MARGIN_M`] (#462).
#[test]
fn climbing_handover_sinks_within_the_descent_limit() {
    let mut airframe = airframes::tailsitter();
    airframe.guidance.transition.back_thrust = CLIMBING_BACK_THRUST;
    let hover = &mut airframe.guidance.hover;
    hover.max_descent_mps = HANDOVER_DESCENT_MPS;
    let climb_decel_mps2 = hover.climb_decel_mps2;
    let plant = TailsitterPlant::clean(airframe);
    let commander = forward_and_back(&airframe, BACK_AT_S, BACK_HOVER_NORTH_M);
    let mut flight_loop = tailsitter_loop(&plant, commander);
    let flight = trace(
        &mut flight_loop,
        BACK_AT_S + BACK_DURATION_S + DESCENT_WATCH_S,
    );

    let copter_s = entered_s(&flight, FlightMode::Copter, BACK_AT_S, "back");
    let climb_mps = flight
        .at(copter_s)
        .map_or(f32::NAN, |sample| sample.state.velocity_mps.z);
    // Measured 3.44 m/s.
    check!(climb_mps > 0.0, "handed over at {climb_mps} m/s");
    let fastest_sink_mps = flight
        .window(copter_s, copter_s + HANDOVER_SINK_WATCH_S)
        .map(|sample| -sample.state.velocity_mps.z)
        .fold(f32::NEG_INFINITY, f32::max);
    check!(
        fastest_sink_mps <= HANDOVER_DESCENT_MPS + HANDOVER_SINK_MARGIN_MPS,
        "sank {fastest_sink_mps} m/s"
    );
    let heights = flight.heights(copter_s, copter_s + DESCENT_WATCH_S);
    let shed_m = climb_mps * climb_mps / (2.0 * climb_decel_mps2);
    let rise_m = heights.highest_m - heights.start_m;
    check!(
        rise_m <= shed_m + HANDOVER_RISE_MARGIN_M,
        "rose {rise_m} m, {shed_m} m to shed the climb"
    );
}

/// How far east of the line a hover leg after the back transition flies, in m: along the span, as `flights/explora_transition_lap.csv`'s
/// last leg runs along the eXplora's (#418).
const SPAN_LEG_EAST_M: f32 = 80.0;

/// That leg's speed, in m/s: the lap's hover legs'.
const SPAN_LEG_SPEED_MPS: f32 = 3.0;

/// Seconds after the back handover that the leg's roll is watched: it reaches its speed and
/// flies on along the span (measured 3 s to 3 m/s).
const SPAN_LEG_WATCH_S: f32 = 20.0;

/// The largest hover-view roll in the [`SPAN_LEG_WATCH_S`] after the first switch from
/// `ToCopter` into `Copter`, in rad.
#[derive(Debug, Default)]
struct PeakRoll {
    handover: BackHandover,
    roll_rad: f32,
}

impl TelemetryPublisher for PeakRoll {
    fn publish(&mut self, record: &TelemetryRecord) {
        let BackPhase::HandedOver(after_s) = self.handover.observe(record) else {
            return;
        };
        if after_s < SPAN_LEG_WATCH_S {
            let (roll_rad, _, _) = view_angles(record.state);
            self.roll_rad = self.roll_rad.max(roll_rad.abs());
        }
    }
}

/// A hover leg along the span from the back handover keeps the hover's roll within the
/// stabilizer's tilt cap: its velocity target starts at the vehicle's and gains speed at the
/// lateral loop's acceleration limit, rather than asking for the leg's whole speed at once.
/// The eXplora rolled to 35° on that step (#418).
#[test]
fn hover_leg_along_the_span_keeps_its_roll() {
    let airframe = airframes::tailsitter();
    let leg = WaypointCommand {
        cruise_speed_mps: SPAN_LEG_SPEED_MPS,
        ..waypoint(BACK_HOVER_NORTH_M, SPAN_LEG_EAST_M, TRANSITION_ALTITUDE_M)
    };
    let commander = forward_and_back_onto(&airframe, BACK_AT_S, leg);
    let plant = TailsitterPlant::clean(airframe);
    let mut flight_loop = tailsitter_pipeline(&plant, commander, PeakRoll::default());
    fly(
        &mut flight_loop,
        BACK_AT_S + BACK_DURATION_S + SPAN_LEG_WATCH_S,
        |_, _| {},
    );

    let peak = flight_loop.into_parts().5;
    check!(peak.handover.handed_over(), "never handed over: {peak:?}");
    // Measured 20.8°; unshaped, the leg overshoots its speed along the span and departs, past
    // 100° (#418).
    let cap_rad = airframe.stabilizer.hover.attitude.max_angles_rad.x;
    check!(
        peak.roll_rad <= cap_rad,
        "rolled {}°",
        peak.roll_rad.to_degrees()
    );
}

/// Thrust doesn't reach zero in the air from the back request until [`ALTITUDE_LOSS_AFTER_S`]
/// after the handover: a tailsitter's elevons fly in the propwash, and an altitude loop cutting
/// the motors to shed a climb leaves it without hover control (#343).
#[test]
fn back_transition_keeps_thrust_on() {
    let airframe = airframes::tailsitter();
    let plant = TailsitterPlant::clean(airframe);
    let commander = forward_and_back(&airframe, BACK_AT_S, BACK_HOVER_NORTH_M);
    let mut flight_loop = tailsitter_pipeline(&plant, commander, LeastThrust::default());
    fly(
        &mut flight_loop,
        BACK_AT_S + BACK_DURATION_S + ALTITUDE_LOSS_AFTER_S,
        |_, _| {},
    );

    let least = flight_loop.into_parts().5;
    check!(least.handover.handed_over(), "never handed over: {least:?}");
    // Measured 0.6, the ramp's thrust.
    check!(least.thrust > 0.0, "{least:?}");
}

/// The least setpoint thrust from the first `ToCopter` tick until [`ALTITUDE_LOSS_AFTER_S`]
/// after the switch into `Copter`.
#[derive(Debug)]
struct LeastThrust {
    handover: BackHandover,
    thrust: f32,
}

impl Default for LeastThrust {
    fn default() -> Self {
        LeastThrust {
            handover: BackHandover::default(),
            thrust: f32::INFINITY,
        }
    }
}

impl TelemetryPublisher for LeastThrust {
    fn publish(&mut self, record: &TelemetryRecord) {
        let watched = match self.handover.observe(record) {
            BackPhase::Before => false,
            BackPhase::Ramp => true,
            BackPhase::HandedOver(after_s) => after_s <= ALTITUDE_LOSS_AFTER_S,
        };
        if watched {
            self.thrust = self.thrust.min(record.setpoint.thrust());
        }
    }
}

/// A back ramp with too little thrust to hold the nose up stalls and sinks; the sink guard
/// raises its thrust, so it still hands over within PX4's back transition time and altitude
/// loss.
#[test]
fn sink_guard_catches_a_stalling_back_ramp() {
    for back_thrust in STALLING_BACK_THRUSTS {
        let mut airframe = airframes::tailsitter();
        airframe.guidance.transition.back_thrust = back_thrust;
        let plant = TailsitterPlant::clean(airframe);
        let commander = forward_and_back(&airframe, BACK_AT_S, BACK_HOVER_NORTH_M);
        let mut flight_loop = tailsitter_loop(&plant, commander);
        let flight = trace(
            &mut flight_loop,
            BACK_AT_S + BACK_DURATION_S + HOVER_SETTLE_S,
        );

        let what = format!("back thrust {back_thrust}");
        let copter_s = entered_s(&flight, FlightMode::Copter, BACK_AT_S, &what);
        // Measured 3.3 s.
        check!(copter_s - BACK_AT_S <= BACK_DURATION_S, "{what}");
        check_altitude_loss(transition_heights(&flight, BACK_AT_S, copter_s), &what);
    }
}

/// The RealFlight eXplora's thrust setpoints on #399's back-ramp runs, the median over each
/// steady leg: hovering near still, and level at 14 m/s, on the squared thrust curve
/// (`docs/findings/explora-thrust.md`).
const EXPLORA_HOVER_THRUST: f32 = 0.88;
const EXPLORA_CRUISE_THRUST: f32 = 0.863;

/// How far the sim's setpoints may stray from RealFlight's: the cruise setpoint's own drift over
/// a RealFlight leg, 0.875 to 0.859, about half of it either way.
const EXPLORA_THRUST_BAND: f32 = 0.01;

/// Seconds of each steady leg the setpoints are read over: the hover's last before the forward
/// transition, and the line's last before [`BACK_AT_S`].
const EXPLORA_LEG_S: f32 = 5.0;

/// The eXplora hovers and cruises on the thrust setpoints RealFlight's does: the median over its
/// hover at the transition height, and over its level line at trim airspeed, 14 m/s. Its hover
/// thrust is the model's (it carries the weight), and its cruise is its drag against its
/// prop's falloff with airspeed.
#[test]
fn explora_hovers_and_cruises_on_realflights_thrust() {
    let airframe = airframes::explora();
    let plant = TailsitterPlant::clean(airframe);
    let mut flight_loop = tailsitter_loop(&plant, forward(&airframe));
    let (mut hover, mut cruise) = (Vec::new(), Vec::new());
    // Read on the squared curve, where RealFlight's were.
    let (hover_exponent, plane_exponent) = (
        airframe.stabilizer.hover.thrust_curve_exponent,
        airframe.stabilizer.plane.thrust_curve_exponent,
    );
    fly(&mut flight_loop, BACK_AT_S, |flight_loop, t| {
        let setpoint = flight_loop.setpoint().thrust();
        if (FORWARD_AT_S - EXPLORA_LEG_S..FORWARD_AT_S).contains(&t) {
            let thrust = to_squared_curve(setpoint, hover_exponent);
            hover.push(thrust);
        } else if t >= BACK_AT_S - EXPLORA_LEG_S {
            cruise.push(to_squared_curve(setpoint, plane_exponent));
        }
    });

    // Measured 0.880 and 0.865.
    for (leg, thrusts, realflight) in [
        ("hover", hover, EXPLORA_HOVER_THRUST),
        ("cruise", cruise, EXPLORA_CRUISE_THRUST),
    ] {
        let median = median(thrusts);
        check!(
            (median - realflight).abs() <= EXPLORA_THRUST_BAND,
            "{leg}: {median} against RealFlight's {realflight}"
        );
    }
}

/// The middle value of `values` (the upper one of an even count).
fn median(mut values: Vec<f32>) -> f32 {
    values.sort_by(f32::total_cmp);
    values[values.len() / 2]
}

/// The speed the eXplora's fast leg asks for, in m/s: past its top speed, as RealFlight's did
/// (`flights/explora_top_speed.csv`, `docs/findings/explora-top-speed.md`).
const FAST_LEG_MPS: f32 = 24.0;

/// When the fast leg starts, in s: settled on the line at trim airspeed.
const FAST_LEG_AT_S: f32 = 60.0;

/// How long the fast leg flies, in s: RealFlight's, 26 s, and the speed settling.
const FAST_LEG_S: f32 = 60.0;

/// Most the eXplora may leave its altitude on a leg that asks for more than its top speed, in m:
/// #1110's 2 m, over the 1.4 m RealFlight's strayed under this limit. Measured 1.22 m here, as
/// it speeds up; 11.0 m under a 25 m/s limit, where RealFlight's sank 10.7 m.
const FAST_LEG_ALTITUDE_BAND_M: f32 = 2.0;

/// Asked for more speed than it has, the eXplora flies its airspeed limit and holds its height.
/// A limit past its top speed pins thrust at full, and total energy control gives up height for
/// the speed it can't reach: past 10 m, a waypoint never counts as reached (#1110).
#[test]
fn explora_holds_its_height_when_asked_for_more_than_its_top_speed() {
    let airframe = airframes::explora();
    let plant = TailsitterPlant::clean(airframe);
    let commander = Interlude::new(
        forward(&airframe),
        FAST_LEG_AT_S,
        f32::INFINITY,
        north_line_command(TRANSITION_ALTITUDE_M, FAST_LEG_MPS),
    );
    let mut flight_loop = tailsitter_loop(&plant, commander);
    let (mut worst_m, mut airspeed_mps) = (0.0f32, None);
    fly(
        &mut flight_loop,
        FAST_LEG_AT_S + FAST_LEG_S,
        |flight_loop, t| {
            let state = flight_loop.state();
            if t >= FAST_LEG_AT_S {
                worst_m = worst_m.max((state.position_m.z - TRANSITION_ALTITUDE_M).abs());
                airspeed_mps = state.airspeed_mps;
            }
        },
    );

    check!(worst_m <= FAST_LEG_ALTITUDE_BAND_M);
    let limit_mps = airframe.guidance.plane.tecs.max_airspeed_mps;
    check!(
        airspeed_mps.is_some_and(|mps| (mps - limit_mps).abs() <= AIRSPEED_BAND_MPS),
        "{airspeed_mps:?} against {limit_mps}"
    );
}

/// Sink past which a back ramp has stalled, in m/s: the eXplora's sink guard limit
/// (`TRAN_VT_SINK_LIM`, `explora_vtol`), which its stalling ramps tripped and its clean ones
/// didn't (#399).
const STALLED_SINK_MPS: f32 = 1.0;

/// Most elevon a clean back ramp takes: the RealFlight eXplora's 0.53 at 0.77 × hover, its
/// most on a clean ramp, with 0.1 of margin (#399).
const CLEAN_ELEVON: f32 = 0.63;

/// Least elevon a stalling back ramp reaches: full deflection, as the RealFlight eXplora's
/// stalling ramps (#399).
const STALLED_ELEVON: f32 = 0.99;

/// The RealFlight eXplora's back ramps (#399), each `TRAN_VT_THR` on the squared curve, and whether it stalled
/// nose-high with the elevons at full deflection. The sim hovers and cruises on RealFlight's
/// thrust ([`explora_hovers_and_cruises_on_realflights_thrust`]), so the setpoints carry over.
const EXPLORA_BACK_RAMPS: [(&str, f32, bool); 3] = [
    // Stuck at 54° for 9.4 s, the guard raising thrust to full.
    ("run 4", 0.60, true),
    // Handed over sinking 0.4 m/s, elevons at most 0.53.
    ("run 2", 0.70, false),
    // `explora_vtol`'s: handed over climbing 1.9 m/s, elevons at most 0.23.
    ("run 1", 0.75, false),
];

/// The most elevon and the fastest sink on the back ramp, from the first `ToCopter` tick to the
/// handover.
#[derive(Debug, Default)]
struct RampWorst {
    handover: BackHandover,
    elevon: f32,
    sink_mps: f32,
}

impl RampWorst {
    /// `Some(true)` stalled: sank past [`STALLED_SINK_MPS`] at full elevon. `Some(false)`
    /// clean: neither sank past it nor took more than [`CLEAN_ELEVON`]. `None` in between.
    fn stalled(&self) -> Option<bool> {
        let sank = self.sink_mps > STALLED_SINK_MPS;
        if sank && self.elevon >= STALLED_ELEVON {
            Some(true)
        } else if !sank && self.elevon <= CLEAN_ELEVON {
            Some(false)
        } else {
            None
        }
    }
}

impl TelemetryPublisher for RampWorst {
    fn publish(&mut self, record: &TelemetryRecord) {
        if !matches!(self.handover.observe(record), BackPhase::Ramp) {
            return;
        }
        let [left, right, ..] = record.actuators.servos;
        self.elevon = self.elevon.max(left.abs()).max(right.abs());
        self.sink_mps = self.sink_mps.max(-record.state.velocity_mps.z);
    }
}

/// `explora()`'s back ramp at `squared_back_thrust` (on the squared thrust curve, as RealFlight's
/// were flown), with the sink guard off.
fn fly_explora_back_ramp(squared_back_thrust: f32) -> RampWorst {
    let mut airframe = airframes::explora();
    let exponent = airframe.stabilizer.hover.thrust_curve_exponent;
    let transition = &mut airframe.guidance.transition;
    transition.back_thrust = from_squared_curve(squared_back_thrust, exponent);
    transition.back_sink_limit_mps = 0.0;
    let plant = TailsitterPlant::clean(airframe);
    let commander = forward_and_back(&airframe, BACK_AT_S, BACK_HOVER_NORTH_M);
    let mut flight_loop = tailsitter_pipeline(&plant, commander, RampWorst::default());
    fly(
        &mut flight_loop,
        BACK_AT_S + BACK_DURATION_S + ALTITUDE_LOSS_AFTER_S,
        |_, _| {},
    );
    flight_loop.into_parts().5
}

/// With the sink guard off, the eXplora's back ramp stalls at the thrust that stalled
/// RealFlight's, and flies cleanly where RealFlight's did (#399): past the stall its wing
/// pitches nose-down as a flat plate, and its elevons work in the wash alone. Its prop loses
/// thrust with airspeed as RealFlight's does at part throttle, so the ramp's zoom climb matches
/// (`docs/findings/explora-thrust.md`).
#[test]
fn explora_back_ramp_stalls_where_realflights_does() {
    for (run, back_thrust, stalls) in EXPLORA_BACK_RAMPS {
        let worst = fly_explora_back_ramp(back_thrust);
        check!(worst.stalled() == Some(stalls), "{run}: {worst:?}");
    }
}

/// RealFlight's eXplora also stalled at 0.65 (run 3): its nose stopped at 59° short of the
/// ramp's 70° and fell back to 45° with the elevons full. The sim's stalls with them full too:
/// past the stall the wash pitches its nose down harder than they can hold (#661).
#[test]
fn explora_back_ramp_stalls_at_realflights_run_3_thrust() {
    let worst = fly_explora_back_ramp(0.65);
    check!(worst.stalled() == Some(true), "{worst:?}");
}

/// Seconds the hover settles after a forward transition ends early before the hold is judged:
/// the roll error cuts the ramp short with the span gust still blowing, measured 0.11 m off
/// after 30 s and 0.013 m after 35 s, against the calm-air band's 0.1 m.
const REFUSED_SETTLE_S: f32 = 35.0;

/// A forward transition that ends in a hover instead: asked to, timed out, or rolled past its
/// limit. Each ends as the transition says, within PX4's altitude loss, and holds within the
/// copter's calm-air bands: asked back, over the origin; refused, where the hover took over,
/// though `Plane` is still asked for toward a waypoint 100 km north (#453).
#[test]
fn ends_a_forward_transition_early() {
    let airframe = airframes::tailsitter();
    // (case, plant, seconds after FORWARD_AT_S that Copter is requested, refusal, seconds
    // into the ramp that the hover takes over: none for the roll error, which the gust times)
    let mut tilted = airframe;
    // Short of the 45° that completes it: only the timeout ends it.
    tilted.guidance.transition.forward_max_tilt_rad = 40f32.to_radians();
    // A flying wing banks little in a gust along the span: with no limit, 8 m/s as the ramp
    // begins peaks the hover view's roll over the ramp at 10.2° on the hand tune and 2.4° on
    // the copter design search's gains, so the limit drops to 1° for it to trip on either
    // (#593).
    let mut low_roll_limit = airframe;
    low_roll_limit.guidance.transition.roll_limit_rad = 1f32.to_radians();
    let span_gust = Wind {
        steady_mps: Vec3::zeros(),
        gust: Some(Gust {
            start_s: FORWARD_AT_S,
            duration_s: 2.0,
            peak_mps: Vec3::new(0.0, 8.0, 0.0),
        }),
    };
    let cases = [
        (
            "Copter requested",
            TailsitterPlant::clean(airframe),
            0.5,
            None,
            Some(0.5),
        ),
        (
            "timed out",
            TailsitterPlant::clean(tilted),
            f32::INFINITY,
            Some(ModeRefusal::TransitionTimeout),
            Some(FORWARD_TIMEOUT_S),
        ),
        (
            "rolled past the limit",
            TailsitterPlant::in_wind(low_roll_limit, span_gust),
            f32::INFINITY,
            Some(ModeRefusal::RollError),
            None,
        ),
    ];
    // The timeout trips on the tick after it runs out.
    let tolerance_s = 2.0 * TICK.as_secs_f32();
    let origin_m = Vec3::new(0.0, 0.0, TRANSITION_ALTITUDE_M);
    for (case, plant, copter_after_s, refusal, hover_after_s) in cases {
        let hover = Command::new(
            true,
            ControlInput::Waypoint(waypoint(0.0, 0.0, TRANSITION_ALTITUDE_M)),
        );
        let commander = Interlude::new(
            forward(&plant.airframe),
            FORWARD_AT_S + copter_after_s,
            f32::INFINITY,
            hover,
        );
        let mut flight_loop = tailsitter_loop(&plant, commander);
        let flight = trace(
            &mut flight_loop,
            FORWARD_AT_S + FORWARD_TIMEOUT_S + REFUSED_SETTLE_S + HOLD_S,
        );

        let ramp_s = entered_s(&flight, FlightMode::ToPlane, FORWARD_AT_S, case);
        check!(
            flight.entered(FlightMode::Plane, ramp_s).is_none(),
            "{case}"
        );
        let ended = flight.entered(FlightMode::Copter, ramp_s);
        check!(
            ended.map(|sample| sample.refusal) == Some(refusal),
            "{case}"
        );
        let copter_s = ended.map_or(f32::INFINITY, |sample| sample.time_s);
        if let Some(after_s) = hover_after_s {
            check!(
                (copter_s - ramp_s - after_s).abs() < tolerance_s,
                "{case}: {copter_s} s"
            );
        }
        check_altitude_loss(transition_heights(&flight, ramp_s, copter_s), case);

        let point_m = match (refusal, ended) {
            (Some(_), Some(ended)) => ended.state.position_m,
            _ => origin_m,
        };
        let hold_s = copter_s + REFUSED_SETTLE_S;
        let mut worst = HoverDeviation::default();
        for sample in flight.window(hold_s, hold_s + HOLD_S) {
            worst.observe(&sample.state, point_m);
        }
        check_calm_hover(&worst, case);
    }
}

/// A failure of the motors or elevons: the first two roll the vehicle over, onto a wingtip nose up
/// or about its nose in flight, and the others leave its wings level.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Failure {
    /// The second motor stops, and the other's thrust swings the vehicle over its wingtip.
    MotorOut,
    /// The elevons go hard over, apart.
    ElevonsOver,
    /// Both elevons deflect together to push the nose down, by this share of their travel.
    ElevonsDown(f32),
    /// Both motors stop.
    MotorsOut,
}

/// The airframe's mixer, its outputs overridden by a failure once one is set.
struct Failing {
    inner: TableMixer<4>,
    failure: Rc<Cell<Option<Failure>>>,
}

impl Mixer for Failing {
    fn mix(&mut self, controls: &ControlOutput) -> ActuatorCommand {
        let mut command = self.inner.mix(controls);
        match self.failure.get() {
            Some(Failure::MotorOut) => command.motors[1] = 0.0,
            Some(Failure::ElevonsOver) => (command.servos[0], command.servos[1]) = (1.0, -1.0),
            Some(Failure::ElevonsDown(share)) => {
                (command.servos[0], command.servos[1]) = (-share, -share);
            }
            Some(Failure::MotorsOut) => (command.motors[0], command.motors[1]) = (0.0, 0.0),
            None => {}
        }
        command
    }

    fn saturation(&self) -> Saturation {
        self.inner.saturation()
    }
}

/// How far the wing is out of the horizontal, in deg: 0 with the wings level at any pitch.
fn wing_tilt_deg(state: &VehicleState) -> f32 {
    let wing = state.attitude * Vec3::y();
    wing.z.abs().min(1.0).asin().to_degrees()
}

/// How a transition a failure rolls over ended.
#[derive(Debug)]
struct RolledOver {
    /// The most its wing tilted on the ramp, in deg.
    ramp_tilt_deg: f32,
    /// What the guidance reported then.
    report: FlightModeReport,
}

/// Flies `airframes::tailsitter()` into the transition `ramp`, `failure` starting `after_s` into
/// it; `None` if the ramp never ended.
fn roll_over(ramp: FlightMode, failure: Failure, after_s: f32) -> Option<RolledOver> {
    let airframe = airframes::tailsitter();
    let failing = Rc::new(Cell::new(None));
    let mixer = Failing {
        inner: airframe.mixer,
        failure: failing.clone(),
    };
    let mut flight_loop = FlightLoop::new(
        forward_and_back(&airframe, BACK_AT_S, BACK_HOVER_NORTH_M),
        TailsitterPlant::clean(airframe).vehicle(),
        TailsitterGuidance::new(airframe.guidance),
        TailsitterStabilizer::new(airframe.stabilizer),
        mixer,
        (),
    );
    flight_loop.prime();
    let mut ramp_at_s = None;
    let mut ramp_tilt_deg = 0f32;
    let mut ended = None;
    fly(
        &mut flight_loop,
        BACK_AT_S + BACK_DURATION_S,
        |flight_loop, time_s| {
            let report = flight_loop.guidance().flight_mode().expect("a mode");
            let state = flight_loop.state();
            if ended.is_some() {
                return;
            }
            if report.mode == ramp {
                let began_s = *ramp_at_s.get_or_insert(time_s);
                if failing.get().is_none() && time_s - began_s >= after_s {
                    failing.set(Some(failure));
                }
                ramp_tilt_deg = ramp_tilt_deg.max(wing_tilt_deg(state));
            } else if ramp_at_s.is_some() {
                ended = Some(RolledOver {
                    ramp_tilt_deg,
                    report,
                });
            }
        },
    );
    ended
}

/// The least roll error ArduPilot ends a tailsitter's transition at, in deg
/// (`Tailsitter::transition_fw_complete`, `transition_vtol_complete`).
const ROLLED_OVER_DEG: f32 = 45.0;

/// A tailsitter rolling over in earnest is cut short, in either transition and from a hover to
/// level flight, before its wing tilts past 45°. Late in the forward ramp, with the airspeed
/// nearly there, that has to be well before: 2 s in, elevons hard over have the wing at 9° as the
/// cut comes, and flown on into plane flight it's 23° and diving (#1111).
#[test]
fn a_transition_rolling_over_is_cut_short() {
    use Failure::{ElevonsOver, MotorOut};
    use FlightMode::{ToCopter, ToPlane};
    // (ramp, failure, seconds into the ramp it begins); the nose above level then, in deg
    let cases = [
        (ToPlane, MotorOut, 0.1),     // 90
        (ToPlane, MotorOut, 0.8),     // 62
        (ToPlane, MotorOut, 1.6),     // 23
        (ToPlane, ElevonsOver, 1.2),  // 42
        (ToPlane, ElevonsOver, 1.6),  // 23
        (ToPlane, ElevonsOver, 2.0),  // 10
        (ToCopter, MotorOut, 0.1),    // -2
        (ToCopter, MotorOut, 1.2),    // 18
        (ToCopter, MotorOut, 2.0),    // 37
        (ToCopter, ElevonsOver, 0.1), // -2
        (ToCopter, ElevonsOver, 1.2), // 18
        (ToCopter, ElevonsOver, 2.0), // 37
    ];
    for (ramp, failure, after_s) in cases {
        let case = format!("{ramp:?}, {failure:?} after {after_s} s");
        let Some(ended) = roll_over(ramp, failure, after_s) else {
            panic!("{case}: never ended");
        };
        let cut_short = FlightModeReport {
            mode: FlightMode::Copter,
            refusal: (ramp == ToPlane).then_some(ModeRefusal::RollError),
        };
        check!(ended.report == cut_short, "{case}: {ended:?}");
        check!(ended.ramp_tilt_deg <= ROLLED_OVER_DEG, "{case}: {ended:?}");
    }
}

/// An updraft late in the eXplora's forward ramp drops its nose through level, with a little wind
/// along the span to lean it. The wing tilts under 4°, and the transition goes on into plane
/// flight: with the nose there, the hover view's roll reads such a lean as up to 173° (#1111).
///
/// The gusts sit in a narrow window: with each up to 20% stronger or weaker and 0.1 s earlier or
/// later, 22, 24, 24, and 42 of 49 variants still meet the row's conditions. So retuning the
/// eXplora may need new gusts here without anything being wrong.
#[test]
fn a_gust_through_level_doesnt_cut_a_transition_short() {
    let airframe = airframes::explora();
    // (seconds into the ramp it begins, peak in m/s north, east, up); the wing's tilt and the
    // nose's lowest pitch measured, in deg
    let gusts = [
        (1.4, Vec3::new(0.0, 1.0, 5.0)),  // 2.2, -3.5
        (1.6, Vec3::new(0.0, 1.0, 8.0)),  // 1.5, -5.2
        (1.6, Vec3::new(0.0, -1.0, 8.0)), // 1.5, -5.2
        (1.8, Vec3::new(4.0, 1.0, 8.0)),  // 1.6, -4.4
    ];
    for (after_s, peak_mps) in gusts {
        let wind = Wind {
            steady_mps: Vec3::zeros(),
            gust: Some(Gust {
                start_s: FORWARD_AT_S + after_s,
                duration_s: 1.0,
                peak_mps,
            }),
        };
        let plant = TailsitterPlant::in_wind(airframe, wind);
        let mut flight_loop = tailsitter_loop(&plant, forward(&airframe));
        let (mut tilt_deg, mut nose_deg) = (0f32, 90f32);
        let mut last = FlightModeReport::default();
        fly(
            &mut flight_loop,
            FORWARD_AT_S + FORWARD_TIMEOUT_S,
            |flight_loop, _| {
                last = flight_loop.guidance().flight_mode().expect("a mode");
                if last.mode == FlightMode::ToPlane {
                    let state = flight_loop.state();
                    tilt_deg = tilt_deg.max(wing_tilt_deg(state));
                    nose_deg = nose_deg.min(state.pitch_rad.to_degrees());
                }
            },
        );
        let case = format!("{peak_mps:?} from {after_s} s: wing {tilt_deg}°, nose {nose_deg}°");
        check!(
            last == FlightModeReport {
                mode: FlightMode::Plane,
                refusal: None,
            },
            "{case}"
        );
        // The gust did what the row is for.
        check!(tilt_deg < 4.0 && nose_deg < -1.0, "{case}");
    }
}

/// A forward transition that dived.
struct Dive {
    /// The modes flown from the transition's start, each once in a row.
    modes: Vec<FlightMode>,
    /// What the guidance reported at the end.
    report: FlightModeReport,
    /// The most height lost below the transition's start, in m.
    lost_m: f32,
}

/// Seconds a dive is flown from the transition's start: the failures here are over within 2.8 s of
/// it, and the lowest point comes within 8 s.
const DIVE_FLOWN_S: f32 = 20.0;

/// Flies `plant` into a forward transition, `failure` starting `after_s` into it and clearing
/// `lasts_s` later.
fn dive(plant: &TailsitterPlant, failure: Option<Failure>, after_s: f32, lasts_s: f32) -> Dive {
    let airframe = plant.airframe;
    let failing = Rc::new(Cell::new(None));
    let mixer = Failing {
        inner: airframe.mixer,
        failure: failing.clone(),
    };
    let mut flight_loop = FlightLoop::new(
        forward(&airframe),
        plant.vehicle(),
        TailsitterGuidance::new(airframe.guidance),
        TailsitterStabilizer::new(airframe.stabilizer),
        mixer,
        (),
    );
    flight_loop.prime();
    let mut began: Option<(f32, f32)> = None;
    let mut dive = Dive {
        modes: Vec::new(),
        report: FlightModeReport::default(),
        lost_m: 0.0,
    };
    fly(
        &mut flight_loop,
        FORWARD_AT_S + DIVE_FLOWN_S,
        |flight_loop, time_s| {
            let report = flight_loop.guidance().flight_mode().expect("a mode");
            let altitude_m = flight_loop.state().position_m.z;
            if began.is_none() && report.mode == FlightMode::ToPlane {
                began = Some((time_s, altitude_m));
            }
            let Some((began_s, began_m)) = began else {
                return;
            };
            let on = (after_s..after_s + lasts_s).contains(&(time_s - began_s));
            failing.set(failure.filter(|_| on));
            dive.lost_m = dive.lost_m.max(began_m - altitude_m);
            dive.report = report;
            if dive.modes.last() != Some(&report.mode) {
                dive.modes.push(report.mode);
            }
        },
    );
    dive
}

/// A forward transition that dives with its wings level, from a failure that clears, falls back to
/// copter flight for the height it loses, out of the transition or out of the plane flight just
/// after it, before it has lost what it loses without the limit (#1121).
#[test]
fn a_dive_out_of_a_forward_transition_falls_back() {
    use Failure::{ElevonsDown, MotorsOut};
    use FlightMode::{Copter, Plane, ToPlane};
    let tailsitter = TailsitterPlant::clean(airframes::tailsitter());
    let explora = TailsitterPlant::clean(airframes::explora());
    let in_ramp = [ToPlane, Copter].as_slice();
    let in_plane = [ToPlane, Plane, Copter].as_slice();
    // (plant, failure, seconds into the ramp it begins, seconds it lasts, modes flown, most height
    // lost in m: measured, with 2 m of margin)
    let cases = [
        // 20.0 m without the limit.
        (tailsitter, MotorsOut, 0.1, 0.8, in_ramp, 13.0),
        // 23.4 m without it.
        (tailsitter, ElevonsDown(1.0), 2.0, 0.8, in_plane, 16.4),
        // 18.2 m without it.
        (explora, ElevonsDown(0.5), 0.1, 0.6, in_ramp, 10.1),
        // 17.4 m without it.
        (explora, ElevonsDown(1.0), 0.1, 0.4, in_plane, 9.9),
    ];
    for (plant, failure, after_s, lasts_s, modes, most_m) in cases {
        let case = format!("{failure:?} at {after_s} s for {lasts_s} s");
        let dived = dive(&plant, Some(failure), after_s, lasts_s);
        check!(dived.modes == modes, "{case}");
        let fell_back = FlightModeReport {
            mode: Copter,
            refusal: Some(ModeRefusal::AltitudeLoss),
        };
        check!(dived.report == fell_back, "{case}");
        check!(dived.lost_m <= most_m, "{case}: lost {} m", dived.lost_m);
    }
}

/// An ordinary transition, and one on an elevon failure too brief to dive far, go on to plane
/// flight: the altitude loss limit ends neither.
#[test]
fn a_transition_that_keeps_its_height_isnt_cut_short() {
    let brief = Some(Failure::ElevonsDown(0.5));
    for airframe in [airframes::tailsitter(), airframes::explora()] {
        let plant = TailsitterPlant::clean(airframe);
        for failure in [None, brief] {
            let flown = dive(&plant, failure, 0.4, 0.2);
            check!(
                flown.modes == [FlightMode::ToPlane, FlightMode::Plane],
                "{failure:?}"
            );
            check!(flown.report.refusal == None, "{failure:?}");
        }
    }
}

/// A plane leg sinking through the plane minimum height falls back to copter flight no
/// further than `FALLBACK_LOSS_M` below it, then hovers where the hover took over within the
/// copter's calm-air bands, `Plane` still refused (#450).
#[test]
fn falls_back_below_the_plane_minimum_height() {
    let mut airframe = airframes::tailsitter();
    airframe.guidance.transition.plane_min_height_m = PLANE_FLOOR_M;
    let plant = TailsitterPlant::clean(airframe);
    let commander = sinking_leg(airframe.stabilizer.plane.trim_airspeed_mps);
    let mut flight_loop = tailsitter_loop(&plant, commander);
    let flight = trace(
        &mut flight_loop,
        SINK_AT_S + SINK_WATCH_S + HOVER_SETTLE_S + HOLD_S,
    );

    if let Some(hover) = check_falls_back(&flight, SINK_AT_S + SINK_WATCH_S, "fallback") {
        let hold_s = hover.time_s + HOVER_SETTLE_S;
        let mut worst = HoverDeviation::default();
        for sample in flight.window(hold_s, hold_s + HOLD_S) {
            worst.observe(&sample.state, hover.state.position_m);
        }
        check_calm_hover(&worst, "fallback");
    }
}

/// `Plane` requested on the way up waits, refused, until the transition's height, then
/// transitions.
#[test]
fn waits_for_the_transition_height() {
    let airframe = airframes::tailsitter();
    let plant = TailsitterPlant::clean(airframe);
    let airspeed_mps = airframe.stabilizer.plane.trim_airspeed_mps;
    let commander = Interlude::new(
        hover_at(TRANSITION_ALTITUDE_M),
        LOW_REQUEST_S,
        f32::INFINITY,
        north_line_command(TRANSITION_ALTITUDE_M, airspeed_mps),
    );
    let mut flight_loop = tailsitter_loop(&plant, commander);
    let flight = trace(&mut flight_loop, 10.0);

    let min_height_m = airframe.guidance.transition.min_height_m;
    let refused = flight.at(LOW_REQUEST_S);
    check!(
        refused.map(|sample| (sample.mode, sample.refusal))
            == Some((FlightMode::Copter, Some(ModeRefusal::BelowMinAltitude)))
    );
    let ramp = flight.entered(FlightMode::ToPlane, LOW_REQUEST_S);
    check!(ramp.is_some_and(|sample| sample.state.position_m.z >= min_height_m));
    let to_plane_s = ramp.map_or(f32::INFINITY, |sample| sample.time_s);
    let plane_s = entered_s(&flight, FlightMode::Plane, to_plane_s, "forward");
    check!(plane_s - to_plane_s <= FORWARD_TIMEOUT_S);
    check_altitude_loss(transition_heights(&flight, to_plane_s, plane_s), "forward");
}

/// The hover after a back transition descends to its point without sinking past it: the
/// deepest waypoint-descent dip measured (1.16 m) is this descent (#403).
#[test]
fn hover_after_a_back_transition_stops_on_its_point() {
    let airframe = airframes::tailsitter();
    let plant = TailsitterPlant::clean(airframe);
    let commander = forward_and_back(&airframe, BACK_AT_S, BACK_HOVER_NORTH_M);
    let mut flight_loop = tailsitter_loop(&plant, commander);
    let flight = trace(
        &mut flight_loop,
        BACK_AT_S + BACK_DURATION_S + DESCENT_WATCH_S,
    );

    let copter_s = entered_s(&flight, FlightMode::Copter, BACK_AT_S, "back");
    let highest_m = flight
        .window(copter_s, copter_s + DESCENT_WATCH_S)
        .map(|sample| sample.state.position_m.z)
        .fold(f32::NEG_INFINITY, f32::max);
    // Measured 9.5 m above the point: there is a descent to judge.
    check!(highest_m > TRANSITION_ALTITUDE_M + 5.0);
    let lowest_m = flight
        .window(copter_s, copter_s + DESCENT_WATCH_S)
        .map(|sample| sample.state.position_m.z)
        .fold(f32::INFINITY, f32::min);
    check!(
        TRANSITION_ALTITUDE_M - lowest_m < ARRIVAL_UNDERSHOOT_M,
        "lowest {lowest_m} m"
    );
}
