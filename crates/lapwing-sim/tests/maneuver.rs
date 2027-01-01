//! Scripted maneuvers on `airframes::plane()` and the plane sides of the sim tailsitter and the
//! eXplora: a roll, a loop, and roll and pitch doublets, each flown by a `ManeuverRunner` from
//! level flight up the north line, then the line again; and the eXplora's scripts whole, for the
//! bank their maneuvers start at, and the aerobatic demonstration's routine, floor, and landing.

mod common;

use assert2::check;
use lapwing::commanders::RouteEnd;
use lapwing::commanders::maneuver::{
    Axis, Maneuver, ManeuverConfig, ManeuverPhase, ManeuverRunner,
};
use lapwing::{
    AbsoluteRateCommand, Command, Commander, ControlInput, FlightLoop, Guidance, Mixer, Setpoint,
    Stabilizer, TelemetryPublisher, VehicleState,
};
use lapwing_sim::airframes;
use lapwing_sitl::commanders::ScriptCommander;

use common::plane::{ALTITUDE_BAND_M, Interlude, PlanePlant, plane_command, plane_loop};
use common::tailsitter::{TailsitterPlant, forward, tailsitter_loop};
use common::{fly, to_squared_curve};

/// Seconds of plane flight on the line before the maneuver: settled at trim airspeed. The
/// tailsitter reaches the line in plane flight about 22 s after its forward transition begins.
const PLANE_LEAD_S: f32 = 20.0;
const TAILSITTER_LEAD_S: f32 = 45.0;

/// How long before the lead ends its thrust setpoint is read, in s: clear of the tick the
/// commander may already switch on, its clock summing `f32` ticks past the lead's end.
const LEAD_THRUST_BEFORE_S: f32 = 0.1;

/// Seconds flown after the maneuver starts.
const WINDOW_S: f32 = 40.0;

/// Flies `lead`, then from `at_s` (simulated seconds from the first tick) `maneuver` until its
/// runner is done, then `lead` again.
struct ManeuverAt<C> {
    lead: C,
    at_s: f32,
    maneuver: Maneuver,
    runner: ManeuverRunner,
    elapsed_s: f32,
    started: bool,
}

impl<C> ManeuverAt<C> {
    /// Full thrust for aerobatics, `cruise_thrust` for doublets.
    fn new(lead: C, at_s: f32, maneuver: Maneuver, cruise_thrust: f32) -> Self {
        ManeuverAt {
            lead,
            at_s,
            maneuver,
            runner: ManeuverRunner::new(ManeuverConfig {
                cruise_thrust,
                ..ManeuverConfig::default()
            }),
            elapsed_s: 0.0,
            started: false,
        }
    }

    fn phase(&self) -> ManeuverPhase {
        self.runner.phase()
    }
}

impl<C: Commander> Commander for ManeuverAt<C> {
    fn next_command(&mut self, dt: f32, state: &VehicleState) -> Command {
        self.elapsed_s += dt;
        if !self.started && self.elapsed_s >= self.at_s {
            self.started = true;
            self.runner.start(self.maneuver, state);
        }
        match self.runner.next(dt, state) {
            Some(input) => plane_command(input),
            None => self.lead.next_command(dt, state),
        }
    }
}

/// What a maneuver did, from its start.
#[derive(Debug, Default)]
struct Flown {
    /// Seconds rotating, and recovering.
    rotation_s: f32,
    recovery_s: f32,
    /// The phase at the end of the window.
    done: bool,
    /// Highest and lowest altitude while rotating, in m.
    top_m: f32,
    bottom_m: f32,
    /// Altitude at the start, and lowest over the window, in m.
    entry_m: f32,
    lowest_m: f32,
    /// Peak body rate about the axis in each of the first two segments, each its own way.
    segment_peaks_radps: [f32; 2],
    /// Body rate magnitude on the last rotating tick, in rad/s.
    final_rate_radps: f32,
    /// Largest distance off the line (east) and off the entry altitude over the last 10 s, in m.
    cross_track_m: f32,
    altitude_error_m: f32,
}

/// Observes one tick of a maneuver flown about `axis` in `sign`'s direction.
fn observe(
    flown: &mut Flown,
    phase: ManeuverPhase,
    state: &VehicleState,
    t: f32,
    axis: Axis,
    sign: f32,
) {
    let z = state.position_m.z;
    flown.lowest_m = flown.lowest_m.min(z);
    let rate = state.angular_velocity_radps[axis as usize] * sign;
    match phase {
        ManeuverPhase::Rotation { segment } => {
            if segment < 2 {
                let way = if segment == 0 { 1.0 } else { -1.0 };
                flown.segment_peaks_radps[segment] =
                    flown.segment_peaks_radps[segment].max(rate * way);
            }
            flown.rotation_s += common::TICK.as_secs_f32();
            flown.top_m = flown.top_m.max(z);
            flown.bottom_m = flown.bottom_m.min(z);
            flown.final_rate_radps = state.angular_velocity_radps.norm();
        }
        ManeuverPhase::Recovery => flown.recovery_s += common::TICK.as_secs_f32(),
        _ => {}
    }
    flown.done = phase == ManeuverPhase::Done;
    if t > WINDOW_S - 10.0 {
        flown.cross_track_m = flown.cross_track_m.max(state.position_m.y.abs());
        flown.altitude_error_m = flown.altitude_error_m.max((z - flown.entry_m).abs());
    }
}

/// Starts `flown` at `state`.
fn begun(state: &VehicleState) -> Flown {
    let z = state.position_m.z;
    Flown {
        entry_m: z,
        lowest_m: z,
        top_m: z,
        bottom_m: z,
        ..Flown::default()
    }
}

/// A vehicle's lead commander, boxed so either vehicle's fits one commander type.
struct Lead(Box<dyn Commander>);

impl Commander for Lead {
    fn next_command(&mut self, dt: f32, state: &VehicleState) -> Command {
        self.0.next_command(dt, state)
    }
}

/// The vehicles flown.
#[derive(Clone, Copy, Debug)]
enum Vehicle {
    /// `airframes::plane()`.
    Plane,
    /// `airframes::tailsitter()`'s plane side.
    Tailsitter,
    /// `airframes::explora()`'s plane side.
    Explora,
}

impl Vehicle {
    /// Flies the commander `build` makes from the vehicle's lead (the line), the lead's seconds,
    /// and its cruise thrust: through the lead, then `window_s` more, passing `each` the
    /// commander, the state, and the seconds into the window each tick. Returns the lead's
    /// thrust setpoint [`LEAD_THRUST_BEFORE_S`] before it ends.
    fn run<C: Commander>(
        self,
        build: impl FnOnce(Lead, f32, f32) -> C,
        window_s: f32,
        mut each: impl FnMut(&C, &VehicleState, f32),
    ) -> f32 {
        match self {
            Vehicle::Plane => {
                let plant = PlanePlant::clean(airframes::plane());
                let lead = Lead(Box::new(plant.line()));
                let commander = build(lead, PLANE_LEAD_S, plant.airframe.guidance.cruise_thrust);
                let mut flight_loop = plane_loop(&plant, commander);
                let lead_thrust = fly_lead(&mut flight_loop, PLANE_LEAD_S);
                fly(&mut flight_loop, window_s, |flight_loop, t| {
                    each(flight_loop.commander(), flight_loop.state(), t);
                });
                lead_thrust
            }
            Vehicle::Tailsitter | Vehicle::Explora => {
                let airframe = match self {
                    Vehicle::Explora => airframes::explora(),
                    _ => airframes::tailsitter(),
                };
                let plant = TailsitterPlant::clean(airframe);
                let lead = Lead(Box::new(forward(&airframe)));
                let cruise_thrust = airframe.guidance.plane.cruise_thrust;
                let commander = build(lead, TAILSITTER_LEAD_S, cruise_thrust);
                let mut flight_loop = tailsitter_loop(&plant, commander);
                let lead_thrust = fly_lead(&mut flight_loop, TAILSITTER_LEAD_S);
                fly(&mut flight_loop, window_s, |flight_loop, t| {
                    each(flight_loop.commander(), flight_loop.state(), t);
                });
                lead_thrust
            }
        }
    }

    /// The thrust curve exponent the vehicle's plane side flies.
    fn plane_thrust_curve_exponent(self) -> f32 {
        match self {
            Vehicle::Plane => airframes::plane().stabilizer.thrust_curve_exponent,
            Vehicle::Tailsitter => {
                airframes::tailsitter()
                    .stabilizer
                    .plane
                    .thrust_curve_exponent
            }
            Vehicle::Explora => airframes::explora().stabilizer.plane.thrust_curve_exponent,
        }
    }

    /// `maneuver` flown from the line, observed about `axis` its `sign`'s way.
    fn fly(self, maneuver: Maneuver, axis: Axis, sign: f32) -> Flown {
        let mut flown: Option<Flown> = None;
        self.run(
            |lead, lead_s, cruise_thrust| ManeuverAt::new(lead, lead_s, maneuver, cruise_thrust),
            WINDOW_S,
            |commander, state, t| {
                let flown = flown.get_or_insert_with(|| begun(state));
                observe(flown, commander.phase(), state, t, axis, sign);
            },
        );
        flown.unwrap_or_default()
    }

    /// Peak rate about `axis` over a `radps` step held [`STEP_S`] at cruise thrust from the line.
    fn step_peak_radps(self, axis: Axis, radps: f32) -> f32 {
        let rate = |about| if axis == about { radps } else { 0.0 };
        let mut peak_radps = 0.0_f32;
        self.run(
            |lead, lead_s, cruise_thrust| {
                let step = AbsoluteRateCommand {
                    roll_radps: rate(Axis::Roll),
                    pitch_radps: rate(Axis::Pitch),
                    yaw_radps: rate(Axis::Yaw),
                    thrust: cruise_thrust,
                };
                let command = plane_command(ControlInput::AbsoluteRate(step));
                Interlude::new(lead, lead_s, lead_s + STEP_S, command)
            },
            STEP_S,
            |_, state, _| {
                peak_radps = peak_radps.max(state.angular_velocity_radps[axis as usize]);
            },
        );
        peak_radps
    }
}

/// Flies `flight_loop` through its lead of `lead_s` seconds, returning the thrust setpoint
/// [`LEAD_THRUST_BEFORE_S`] before the lead ends.
fn fly_lead<C, V, G, S, M, T>(flight_loop: &mut FlightLoop<C, V, G, S, M, T>, lead_s: f32) -> f32
where
    C: Commander,
    V: lapwing::Vehicle,
    G: Guidance,
    S: Stabilizer,
    M: Mixer,
    T: TelemetryPublisher,
{
    let mut lead_thrust = 0.0;
    fly(flight_loop, lead_s, |flight_loop, t| {
        if t <= lead_s - LEAD_THRUST_BEFORE_S {
            lead_thrust = flight_loop.setpoint().thrust();
        }
    });
    lead_thrust
}

/// Seconds a step, and a doublet's half, are held.
const STEP_S: f32 = 1.0;

/// Longest recovery to level, in s. Measured 1.39 s at most; 2 s leaves about 1.4× margin.
const RECOVERY_S: f32 = 2.0;

/// Off the line, sideways, over the window's last 10 s, in m. Measured 0.0 m (every maneuver
/// stays in the vertical plane of the line); 1 m leaves room for the line's capture.
const CROSS_TRACK_M: f32 = 1.0;

/// Checks what every maneuver must do: finish, recover in [`RECOVERY_S`], and fly the line
/// again within [`CROSS_TRACK_M`] and `ALTITUDE_BAND_M` of the entry altitude.
fn check_flies_on(case: &str, flown: &Flown) {
    check!(flown.done, "{case}: {flown:?}");
    check!(flown.recovery_s <= RECOVERY_S, "{case}: {flown:?}");
    check!(flown.cross_track_m <= CROSS_TRACK_M, "{case}: {flown:?}");
    check!(
        flown.altitude_error_m <= ALTITUDE_BAND_M,
        "{case}: {flown:?}"
    );
}

/// A roll turns a full turn before its timeout, both ways, holding its line's height: it loses
/// at most [`roll_loss_m`] and climbs at most [`roll_climb_m`] (vehicle, rate in deg/s, longest
/// rotation in s). Measured 3.99 and 3.25 s at 90 and 180°/s on the plane (whose ailerons reach
/// 2.8 rad/s at most), 2.34 and 1.94 s on the tailsitter, 3.37 and 1.80 s on the eXplora
/// (RealFlight's 4.04 and 2.17 s, #619); each band is 1.15–1.2× the longest.
#[test]
fn rolls_turn_a_full_turn_holding_height_and_fly_on() {
    let cases = [
        (Vehicle::Plane, 90.0, 4.8),
        (Vehicle::Plane, -90.0, 4.8),
        (Vehicle::Plane, 180.0, 3.9),
        (Vehicle::Plane, -180.0, 3.9),
        (Vehicle::Tailsitter, 90.0, 2.8),
        (Vehicle::Tailsitter, -90.0, 2.8),
        (Vehicle::Tailsitter, 180.0, 2.4),
        (Vehicle::Tailsitter, -180.0, 2.4),
        (Vehicle::Explora, 90.0, 4.6),
        (Vehicle::Explora, -90.0, 4.6),
        (Vehicle::Explora, 180.0, 2.4),
        (Vehicle::Explora, -180.0, 2.4),
    ];
    for (vehicle, rate_degps, rotation_s) in cases {
        let case = format!("{vehicle:?} at {rate_degps}°/s");
        let maneuver = Maneuver::roll(f32::to_radians(rate_degps)).expect("valid");
        let flown = vehicle.fly(maneuver, Axis::Roll, rate_degps.signum());
        check!(flown.rotation_s <= rotation_s, "{case}: {flown:?}");
        check!(
            flown.entry_m - flown.lowest_m <= roll_loss_m(vehicle),
            "{case}: {flown:?}"
        );
        check!(
            flown.top_m - flown.entry_m <= roll_climb_m(vehicle),
            "{case}: {flown:?}"
        );
        check_flies_on(&case, &flown);
    }
}

/// Most height `vehicle`'s rolls lose, in m. The plane and tailsitter: about 1.2× their worst
/// measured, 3.56 m at 90°/s (where rates alone lost 36.8 m) and 2.78 m at 180°/s. The eXplora:
/// RealFlight's worst, 5.22 m at 90°/s over three runs (#619), plus the sim's 0.40 m past it and
/// room.
fn roll_loss_m(vehicle: Vehicle) -> f32 {
    match vehicle {
        Vehicle::Plane => 4.3,
        Vehicle::Tailsitter => 3.4,
        Vehicle::Explora => 5.8,
    }
}

/// Most height `vehicle`'s rolls climb, in m: the line's gravity share pulls up through the
/// roll, a climb traded for a smaller sink (#343). The plane and tailsitter: about 1.2× the
/// plane's 2.09 m at 90°/s. The eXplora: 1.2× its 2.91 m at 90°/s, three times RealFlight's
/// 0.88–0.97 m (#619).
fn roll_climb_m(vehicle: Vehicle) -> f32 {
    match vehicle {
        Vehicle::Plane | Vehicle::Tailsitter => 2.5,
        Vehicle::Explora => 3.5,
    }
}

/// A loop flies a circle of its radius and ends where it began: half the height it spans is
/// within [`loop_radius_share`] of the radius, and it sinks below where it began by at most
/// [`loop_loss_m`]: (vehicle, radius in m). Flown on rates alone the eXplora's ran 8–12% wide
/// and lost 4.1 and 6.4 m; RealFlight's eXplora flew them 15% and 12% wide, losing 6 m and 16 m
/// (#342).
#[test]
fn loops_fly_their_radius_and_fly_on() {
    let cases = [
        (Vehicle::Plane, 10.0),
        (Vehicle::Plane, 25.0),
        (Vehicle::Tailsitter, 10.0),
        (Vehicle::Tailsitter, 25.0),
        (Vehicle::Explora, 10.0),
        (Vehicle::Explora, 25.0),
    ];
    for (vehicle, radius_m) in cases {
        let case = format!("{vehicle:?}, {radius_m} m");
        let flown = vehicle.fly(Maneuver::loop_(radius_m).expect("valid"), Axis::Pitch, 1.0);
        let flown_radius_m = (flown.top_m - flown.bottom_m) / 2.0;
        check!(
            (flown_radius_m - radius_m).abs() <= loop_radius_share(vehicle) * radius_m,
            "{case}: {flown_radius_m} m"
        );
        check!(
            flown.entry_m - flown.lowest_m <= loop_loss_m(vehicle),
            "{case}: {flown:?}"
        );
        check_flies_on(&case, &flown);
    }
}

/// How far `vehicle`'s loops may fly off their radius, as a share of it. The plane and
/// tailsitter: measured 3.0% at most (the tailsitter's 10 m loop), 5% leaving room. The
/// eXplora: RealFlight's 10 m loops flew 5.8% wide over five loops (#630), and 8% leaves room.
fn loop_radius_share(vehicle: Vehicle) -> f32 {
    match vehicle {
        Vehicle::Plane | Vehicle::Tailsitter => 0.05,
        Vehicle::Explora => 0.08,
    }
}

/// Most height `vehicle`'s loops lose, in m. The plane and tailsitter: measured 0.11 m at most
/// (the plane's 10 m loop), 0.5 m leaving room. The eXplora: RealFlight's worst, 2.20 m over
/// five 10 m loops (#630), plus about 35%.
fn loop_loss_m(vehicle: Vehicle) -> f32 {
    match vehicle {
        Vehicle::Plane | Vehicle::Tailsitter => 0.5,
        Vehicle::Explora => 3.0,
    }
}

/// A doublet's first half peaks as a held step of its rate does, at cruise thrust (measured
/// equal to 0.01 rad/s; 0.05 rad/s of margin), and by the end of its pause the body rate has
/// fallen under 0.7 rad/s (measured 0.48 at most, the plane's pitch): (vehicle, axis).
#[test]
fn doublets_measure_the_step_response() {
    let cases = [
        (Vehicle::Plane, Axis::Roll),
        (Vehicle::Plane, Axis::Pitch),
        (Vehicle::Tailsitter, Axis::Roll),
        (Vehicle::Tailsitter, Axis::Pitch),
        (Vehicle::Explora, Axis::Roll),
        (Vehicle::Explora, Axis::Pitch),
    ];
    let radps = 1.0;
    for (vehicle, axis) in cases {
        let case = format!("{vehicle:?} {axis:?}");
        let doublet = Maneuver::doublet(axis, radps, STEP_S).expect("valid");
        let flown = vehicle.fly(doublet, axis, 1.0);
        let step_peak_radps = vehicle.step_peak_radps(axis, radps);
        check!(
            (flown.segment_peaks_radps[0] - step_peak_radps).abs() <= 0.05,
            "{case}: doublet {} vs step {step_peak_radps}",
            flown.segment_peaks_radps[0]
        );
        check!(flown.final_rate_radps <= 0.7, "{case}: {flown:?}");
        check_flies_on(&case, &flown);
    }
}

/// The eXplora's doublets at 60°/s peak within 1.3× of the command in their first half
/// (measured 0.96 in roll, 1.25 in pitch), where PX4's default feedforward peaked at 3.2× and
/// 3.4× in RealFlight (#342).
#[test]
fn explora_doublets_track_their_command() {
    let radps = 60f32.to_radians();
    for axis in [Axis::Roll, Axis::Pitch] {
        let doublet = Maneuver::doublet(axis, radps, 0.5).expect("valid");
        let flown = Vehicle::Explora.fly(doublet, axis, 1.0);
        let peak = flown.segment_peaks_radps[0] / radps;
        check!((0.8..=1.3).contains(&peak), "{axis:?}: {peak}");
    }
}

/// Centered rate sticks at cruise thrust hold the pitch of level flight: over 10 s the pitch
/// stays within [`PITCH_DRIFT_RAD`] of where it began (measured 0.04° at most, the plane). The
/// rate loop's integral carries the level-flight moment into rate flight, so this holds without
/// trim too.
#[test]
fn centered_rate_sticks_hold_pitch() {
    for vehicle in [Vehicle::Plane, Vehicle::Tailsitter] {
        let drift_rad = centered_sticks(vehicle).drift_rad;
        check!(drift_rad <= PITCH_DRIFT_RAD, "{vehicle:?}: {drift_rad} rad");
    }
}

/// Most pitch centered rate sticks drift over [`HOLD_S`], in rad. RealFlight's eXplora drifts
/// 0.21° at most over four pauses (#630); 0.5° leaves about 2.4×.
const PITCH_DRIFT_RAD: f32 = 0.5 * core::f32::consts::PI / 180.0;

/// The eXplora's pitch holds on centered rate sticks as RealFlight's does for the same thrust
/// step. The drift comes from the step down to cruise thrust: the airspeed it loses needs a
/// little less elevon than the rate loop's airspeed scaling gives, and its integral pitches the
/// nose up while it unwinds the difference (`docs/findings/explora-trim-vs-airspeed.md`). So
/// from a step of at least [`MIN_THRUST_STEP`], the airspeed lost per unit of step stays within
/// [`EXPLORA_SPEED_BAND`] of RealFlight's [`EXPLORA_MPS_PER_THRUST`] (the thrust and drag,
/// `docs/findings/explora-thrust.md`), and the drift per m/s lost within
/// [`EXPLORA_DRIFT_PER_MPS_RAD`] (the trim against airspeed).
#[test]
fn explora_centered_rate_sticks_hold_pitch() {
    let flown = centered_sticks(Vehicle::Explora);
    check!(flown.thrust_step >= MIN_THRUST_STEP, "{flown:?}");
    let mps_per_thrust = flown.airspeed_lost_mps / flown.thrust_step;
    check!(
        (mps_per_thrust - EXPLORA_MPS_PER_THRUST).abs()
            <= EXPLORA_SPEED_BAND * EXPLORA_MPS_PER_THRUST,
        "{mps_per_thrust} m/s per unit: {flown:?}"
    );
    check!(
        flown.drift_rad <= EXPLORA_DRIFT_PER_MPS_RAD * flown.airspeed_lost_mps,
        "{flown:?}"
    );
}

/// Least thrust setpoint the eXplora's lead steps down into the hold: RealFlight's smaller
/// step (#642). Below it the drift is too small to measure per unit of step.
const MIN_THRUST_STEP: f32 = 0.01;

/// Airspeed the RealFlight eXplora's centered rate sticks lose over [`HOLD_S`] per unit of
/// thrust setpoint stepped down into them, in m/s: 0.30 m/s from 0.010 and 0.58 m/s from 0.018
/// in both runs' pauses (`docs/findings/explora-thrust.md`).
const EXPLORA_MPS_PER_THRUST: f32 = 31.0;

/// How far the sim's airspeed lost per unit of thrust step may stray from RealFlight's, as a
/// share of it: measured 39.6, 28% above; prop falloff and drag that keep the eXplora's hover,
/// cruise, and back ramps on RealFlight's move it only between 36 and 41 (#651).
const EXPLORA_SPEED_BAND: f32 = 0.35;

/// Most pitch the eXplora's centered rate sticks drift per m/s of airspeed they lose, in rad:
/// RealFlight's 0.36°, and 0.5° leaves about 1.4× (measured 0.38°). RealFlight's drifts 0.21°
/// over the 0.58 m/s its second pauses lose; its first pauses drift 0.18° over 0.30 m/s, mostly
/// late and nose down from the 2° bank they start in rather than from the step (#642).
const EXPLORA_DRIFT_PER_MPS_RAD: f32 = 0.5 * core::f32::consts::PI / 180.0;

/// What [`HOLD_S`] of centered rate sticks at cruise thrust did, from level flight.
#[derive(Debug)]
struct CenteredSticks {
    /// How far the pitch strayed from where it began, in rad.
    drift_rad: f32,
    /// Airspeed at the start less at the end, in m/s.
    airspeed_lost_mps: f32,
    /// The lead's thrust setpoint less cruise thrust, both on the squared thrust curve: the step
    /// down into the hold.
    thrust_step: f32,
}

/// `vehicle` flying [`HOLD_S`] of centered rate sticks at cruise thrust from the line.
fn centered_sticks(vehicle: Vehicle) -> CenteredSticks {
    let mut start_rad = None;
    let mut drift_rad = 0.0_f32;
    let mut airspeeds_mps = None;
    let mut cruise_thrust = 0.0;
    let lead_thrust = vehicle.run(
        |lead, lead_s, cruise| {
            cruise_thrust = cruise;
            let centered = AbsoluteRateCommand {
                roll_radps: 0.0,
                pitch_radps: 0.0,
                yaw_radps: 0.0,
                thrust: cruise,
            };
            let command = plane_command(ControlInput::AbsoluteRate(centered));
            Interlude::new(lead, lead_s, lead_s + HOLD_S, command)
        },
        HOLD_S,
        |_, state, _| {
            let pitch_rad = lapwing::euler_angles(&state.attitude).1;
            let start_rad = *start_rad.get_or_insert(pitch_rad);
            drift_rad = drift_rad.max((pitch_rad - start_rad).abs());
            let airspeed_mps = state.airspeed_mps.unwrap_or(f32::NAN);
            let (start_mps, _) = airspeeds_mps.unwrap_or((airspeed_mps, airspeed_mps));
            airspeeds_mps = Some((start_mps, airspeed_mps));
        },
    );
    let (start_mps, end_mps) = airspeeds_mps.unwrap_or((f32::NAN, f32::NAN));
    // On the squared curve, where RealFlight's steps were measured.
    let exponent = vehicle.plane_thrust_curve_exponent();
    CenteredSticks {
        drift_rad,
        airspeed_lost_mps: start_mps - end_mps,
        thrust_step: to_squared_curve(lead_thrust, exponent)
            - to_squared_curve(cruise_thrust, exponent),
    }
}

/// Seconds centered rate sticks are held.
const HOLD_S: f32 = 10.0;

/// A maneuver before a corner starts wings level (#1116): both pauses of `explora_loops.csv`, a
/// 45° turn after each, start within [`START_BANK_DEG`] of the bank `explora_acro.csv`'s
/// maneuvers start at on the same leg with their next waypoint straight ahead, and hold their
/// height within [`ALTITUDE_BAND_M`].
#[test]
fn a_pause_before_a_corner_starts_wings_level() {
    let straight_on = fly_script("explora_acro.csv").on_east_0_legs();
    let before_corner = fly_script("explora_loops.csv").on_east_0_legs();
    check!(straight_on.len() == 2, "{straight_on:?}");
    check!(before_corner.len() == 2, "{before_corner:?}");
    let straight_bank_deg = straight_on
        .iter()
        .fold(0.0_f32, |most, start| most.max(start.bank_deg.abs()));
    for pause in &before_corner {
        check!(
            pause.bank_deg.abs() <= straight_bank_deg + START_BANK_DEG,
            "{pause:?}, straight on {straight_bank_deg}°"
        );
        check!(pause.lost_m <= ALTITUDE_BAND_M, "{pause:?}");
    }
}

/// How much more bank than on a leg without a corner after it a maneuver may start with, in
/// degrees: measured 0.24° on both, where turning early started the pauses at 17.7° (RealFlight's
/// at 21°) and lost 19 m.
const START_BANK_DEG: f32 = 1.0;

/// The aerobatic demonstration flies its rolls both ways and its loops, stays above the floor
/// its header states from the first maneuver to the back transition, and lands on the start
/// (#1135).
#[test]
fn the_aerobatic_demonstration_flies_its_routine_above_its_floor_and_lands() {
    let flown = fly_script("explora_aerobatics.csv");
    // Full turns in each maneuver, about the roll axis and the pitch axis.
    let turns: Vec<[f32; 2]> = flown
        .maneuvers
        .iter()
        .map(|maneuver| {
            [maneuver.rolled_rad, maneuver.pitched_rad]
                .map(|turned_rad| (turned_rad / core::f32::consts::TAU).round())
        })
        .collect();
    let (right, left, inside_loop) = ([1.0, 0.0], [-1.0, 0.0], [0.0, 1.0]);
    let routine = [
        right,
        left,
        inside_loop,
        right,
        left,
        inside_loop,
        inside_loop,
    ];
    check!(turns == routine, "{flown:?}");
    check!(flown.lowest_m >= AEROBATICS_FLOOR_M, "{flown:?}");
    check!(flown.landed_off_m <= AEROBATICS_LANDING_M, "{flown:?}");
}

/// The floor in `flights/explora_aerobatics.csv`'s header, in m above the start: 5.5 m under the
/// lowest RealFlight flew it, 40.5 m over four calm runs (#1135). Measured 41.2 m here.
const AEROBATICS_FLOOR_M: f32 = 35.0;

/// Farthest from the start the demonstration lands, in m: measured 0.03 m.
const AEROBATICS_LANDING_M: f32 = 0.5;

/// Seconds that fly any of the eXplora's scripts to its landing: the longest,
/// `explora_loops.csv`, lands after 253 s.
const SCRIPT_S: f32 = 300.0;

/// What a script flew to its landing.
#[derive(Debug)]
struct ScriptFlown {
    /// Its maneuvers, in order.
    maneuvers: Vec<ScriptedManeuver>,
    /// Lowest altitude in plane flight from the first maneuver on, in m.
    lowest_m: f32,
    /// Distance from the start to the touchdown, in m.
    landed_off_m: f32,
}

impl ScriptFlown {
    /// The maneuvers of its east 0 legs (those along the north axis); the others fly the far leg.
    fn on_east_0_legs(self) -> Vec<ScriptedManeuver> {
        self.maneuvers
            .into_iter()
            .filter(|maneuver| maneuver.east_m.abs() < 60.0)
            .collect()
    }
}

/// How a script's maneuver began, and what it cost.
#[derive(Debug, Default)]
struct ScriptedManeuver {
    /// Distance east of the start on its first tick, in m.
    east_m: f32,
    /// Bank on its first tick, in degrees.
    bank_deg: f32,
    /// Altitude on its first tick, in m.
    entry_m: f32,
    /// Most height lost below the entry while it rotates, in m.
    lost_m: f32,
    /// Turned about the body's roll axis (positive right) and pitch axis (positive nose up)
    /// while it rotates, in rad.
    rolled_rad: f32,
    pitched_rad: f32,
}

/// Flies the eXplora through `flights/<script>` to its landing.
fn fly_script(script: &str) -> ScriptFlown {
    let airframe = airframes::explora();
    let path = format!("{}/../../flights/{script}", env!("CARGO_MANIFEST_DIR"));
    let commander = ScriptCommander::new(&path)
        .expect("a valid script")
        .with_route_end(RouteEnd::Land)
        .with_maneuver_config(ManeuverConfig {
            cruise_thrust: airframe.guidance.plane.cruise_thrust,
            ..ManeuverConfig::default()
        });
    let mut flight_loop = tailsitter_loop(&TailsitterPlant::clean(airframe), commander);
    let mut maneuvers: Vec<ScriptedManeuver> = Vec::new();
    let mut lowest_m = f32::INFINITY;
    let mut rotating = false;
    fly(&mut flight_loop, SCRIPT_S, |flight_loop, _| {
        let dt = common::TICK.as_secs_f32();
        let state = flight_loop.state();
        let altitude_m = state.position_m.z;
        let was_rotating = rotating;
        let setpoint = flight_loop.setpoint();
        rotating = matches!(setpoint, Setpoint::PlaneRate(_));
        if rotating && !was_rotating {
            maneuvers.push(ScriptedManeuver {
                east_m: state.position_m.y,
                bank_deg: lapwing::euler_angles(&state.attitude).0.to_degrees(),
                entry_m: altitude_m,
                ..ScriptedManeuver::default()
            });
        }
        let in_plane_flight = rotating || matches!(setpoint, Setpoint::Plane(_));
        if let Some(maneuver) = maneuvers.last_mut()
            && in_plane_flight
        {
            lowest_m = lowest_m.min(altitude_m);
            if rotating {
                maneuver.lost_m = maneuver.lost_m.max(maneuver.entry_m - altitude_m);
                maneuver.rolled_rad += state.angular_velocity_radps.x * dt;
                maneuver.pitched_rad += state.angular_velocity_radps.y * dt;
            }
        }
    });
    let landed = !flight_loop.armed();
    let position_m = flight_loop.state().position_m;
    check!(landed, "{script}: {position_m:?}");
    ScriptFlown {
        maneuvers,
        lowest_m,
        landed_off_m: position_m.xy().norm(),
    }
}
