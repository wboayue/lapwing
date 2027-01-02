//! The Alia 250's plane side on its sim model ([`airframes::alia250`], fitted to X-Plane, #392):
//! level flight and a pitch-limited climb, which separate altitude and airspeed loops failed in
//! X-Plane and total energy control flies (#454); PX4's attitude step spec; altitude steps,
//! turn entry, and entry into plane flight, with the pitch side's margin; held rudder's sideslip
//! and a turn's aileron against X-Plane's (#458).

mod common;

use std::cell::{Cell, RefCell};
use std::rc::Rc;

use assert2::check;
use lapwing::commanders::waypoint::DEFAULT_CORNER_RANGE_M;
use lapwing::guidance::horizon::passed_waypoint;
use lapwing::guidance::vtol::{LiftTransitionConfig, QuadPlaneGuidance, QuadPlaneGuidanceConfig};
use lapwing::mixers::TableMixer;
use lapwing::stabilizers::vtol::QuadPlaneStabilizer;
use lapwing::tuning::StepConfig;
use lapwing::{
    ActuatorCommand, Command, Commander, ControlInput, ControlOutput, FlightLoop, FlightMode,
    Mixer, Saturation, TelemetryPublisher, TelemetryRecord, Vec2, Vec3, VehicleState,
    WaypointCommand,
};
use lapwing_sim::airframes::QuadPlaneAirframe;
use lapwing_sim::{SimQuadPlane, Start, Wind, airframes};

use common::fly;
use common::plane::{Interlude, SINK_MARGIN_MPS, north_line, north_line_command, plane_command};
use common::plane_spec;
use common::quadplane::QuadPlanePlant;

/// Altitude, climb rate, and airspeed on each plane-flight tick.
#[derive(Clone, Default)]
struct Hold(Rc<RefCell<Vec<(f32, f32, f32)>>>);

impl TelemetryPublisher for Hold {
    fn publish(&mut self, record: &TelemetryRecord) {
        if record.flight_mode.mode == FlightMode::Plane {
            let state = &record.state;
            self.0.borrow_mut().push((
                state.position_m.z,
                state.velocity_mps.z,
                state.valid_airspeed_mps().unwrap_or(f32::NAN),
            ));
        }
    }
}

/// The Alia flying a line north at `altitude_m` and `airspeed_mps` from a level start at 300 m
/// and its trim airspeed, plane flight asked for at once (the transition's height floor off,
/// the airspeed already past its gate). Returns each plane tick's altitude, climb rate, and
/// airspeed.
fn line(altitude_m: f32, airspeed_mps: f32, seconds: f32) -> Vec<(f32, f32, f32)> {
    line_from(
        airframes::alia250().start,
        altitude_m,
        airspeed_mps,
        seconds,
    )
}

/// [`line`] from `start`.
fn line_from(
    start: Start,
    altitude_m: f32,
    airspeed_mps: f32,
    seconds: f32,
) -> Vec<(f32, f32, f32)> {
    let commander = north_line(altitude_m, airspeed_mps);
    let hold = Hold::default();
    flown(
        airframes::alia250(),
        start,
        commander,
        hold.clone(),
        seconds,
        |_, _| {},
    );
    hold.0.take()
}

/// `airframe` with the transition's height floors off: plane flight asked for, and flown, at
/// any height above where it was primed in the air.
fn floorless(airframe: QuadPlaneAirframe) -> QuadPlaneAirframe {
    QuadPlaneAirframe {
        guidance: QuadPlaneGuidanceConfig {
            transition: LiftTransitionConfig {
                min_height_m: 0.0,
                plane_min_height_m: 0.0,
                ..airframe.guidance.transition
            },
            ..airframe.guidance
        },
        ..airframe
    }
}

/// `airframe` ([`floorless`]) from `start`, flown by `commander` for `seconds`, publishing to
/// `telemetry` and calling `each` with each tick's altitude and airspeed and the seconds flown.
fn flown<C: Commander, T: TelemetryPublisher>(
    airframe: QuadPlaneAirframe,
    start: Start,
    commander: C,
    telemetry: T,
    seconds: f32,
    mut each: impl FnMut((f32, f32), f32),
) {
    let mixer = airframe.mixer;
    flown_mixed(
        airframe,
        start,
        commander,
        mixer,
        telemetry,
        seconds,
        |state, t| {
            each(
                (state.position_m.z, state.airspeed_mps.unwrap_or(f32::NAN)),
                t,
            )
        },
    );
}

/// [`flown`] through `mixer` in place of the airframe's, calling `each` with each tick's state
/// and the seconds flown.
fn flown_mixed<C: Commander, M: Mixer, T: TelemetryPublisher>(
    airframe: QuadPlaneAirframe,
    start: Start,
    commander: C,
    mixer: M,
    telemetry: T,
    seconds: f32,
    mut each: impl FnMut(&VehicleState, f32),
) {
    let airframe = floorless(airframe);
    let vehicle = SimQuadPlane::new(airframe.model, &airframe.mixer)
        .expect("valid airframe")
        .with_start(start);
    let mut flight_loop = FlightLoop::new(
        commander,
        vehicle,
        QuadPlaneGuidance::new(airframe.guidance),
        QuadPlaneStabilizer::new(airframe.stabilizer),
        mixer,
        telemetry,
    );
    flight_loop.prime();
    fly(&mut flight_loop, seconds, |flight_loop, t| {
        each(flight_loop.state(), t)
    });
}

/// Level flight holds without a limit cycle: within ±5 m and 1.5 m/s of climb rate over the
/// last two minutes (#454). Separate altitude and airspeed loops swung ±10–15 m and ±7–11 m/s at
/// about 8 s in X-Plane (#392), 290–305 m and 5.6 m/s here; total energy control holds
/// 299.7–300.1 m and 0.1 m/s.
#[test]
fn alia250_holds_level_flight() {
    let airframe = airframes::alia250();
    let speed = airframe.stabilizer.plane.trim_airspeed_mps;
    let ticks = line(airframe.start.position_m.z, speed, 180.0);
    // The last two minutes.
    let tail = &ticks[ticks.len().saturating_sub(common::ticks(120.0))..];
    // Plane flight reached: an empty tail would pass both checks.
    check!(!tail.is_empty());
    let (low, high) = tail
        .iter()
        .fold((f32::INFINITY, f32::NEG_INFINITY), |(lo, hi), t| {
            (lo.min(t.0), hi.max(t.0))
        });
    let climb = tail.iter().map(|t| t.1.abs()).fold(0.0, f32::max);
    println!(
        "altitude {low:.1}..{high:.1} m, |climb| max {climb:.1} m/s, ticks {}",
        ticks.len()
    );
    check!(high - low < 10.0);
    check!(climb < 1.5);
}

/// Asked to climb 150 m at 40 m/s, the pitch limit can't make the climb alone: thrust rises
/// to full and it climbs, at least 1 m/s over the last minute (#454). Separate loops sank
/// instead, the airspeed loop cutting the pusher (X-Plane 262 → 149 m; here into the ground);
/// total energy control climbs 1.7 m/s, near the model's full-power climb (1.9 m/s at
/// 40.8 m/s; X-Plane 2.4 m/s).
#[test]
fn alia250_climbs_at_the_pitch_limit() {
    let ticks = line(450.0, 40.0, 90.0);
    let tail = &ticks[ticks.len().saturating_sub(common::ticks(60.0))..];
    check!(!tail.is_empty());
    let mean_climb = tail.iter().map(|t| t.1).sum::<f32>() / tail.len() as f32;
    let end = tail.last().map_or(f32::NAN, |t| t.0);
    println!("mean climb {mean_climb:.2} m/s, ends at {end:.0} m");
    check!(mean_climb > 1.0);
}

/// Most altitude lost from entering plane flight, in m, out of a forward transition from near
/// a hover: PX4's transition altitude loss (`VT_QC_T_ALT_LOSS`, 20 m,
/// `vtol_att_control_params.yaml`). Measured 8.7 m. Handed over below
/// the wing's speed (37.5 m/s) it lost 37 m, and 296 m once the pitch loop tracked; its energy
/// control carried into plane flight from the transition lost 108 m (X-Plane: 90 m).
const ENTRY_LOSS_M: f32 = 20.0;

/// Entering plane flight out of the forward transition starts its energy control fresh: what
/// it built flying from no airspeed doesn't pitch the Alia down at entry (#454).
#[test]
fn alia250_enters_plane_flight_without_the_transitions_energy_state() {
    let loss_m = entry_loss_m(airframes::alia250());
    check!(loss_m <= ENTRY_LOSS_M, "{loss_m} m");
}

/// Altitude lost from entering plane flight on `airframe`, in m, out of a forward transition
/// from near a hover at 300 m.
fn entry_loss_m(airframe: QuadPlaneAirframe) -> f32 {
    let hold = Hold::default();
    let line = north_line(300.0, airframe.stabilizer.plane.trim_airspeed_mps);
    let start = Start::level(300.0, 5.0, 0.0);
    flown(airframe, start, line, hold.clone(), 150.0, |_, _| {});
    let ticks = hold.0.take();
    let entry_m = ticks.first().map_or(f32::NAN, |t| t.0);
    let lowest_m = ticks.iter().map(|t| t.0).fold(f32::INFINITY, f32::min);
    entry_m - lowest_m
}

/// Latest the forward transition from near a hover reaches its airspeed gate, in s: 5 s inside
/// the Alia's 45 s timeout. Measured 36.8 s; with the pitch side's airspeed rate held to half
/// the climb's energy rate, the pitch rode up against the rotors' and pusher's acceleration
/// and reached it at 41.7 s (#505).
const GATE_BY_S: f32 = 40.0;

/// The forward transition reaches its airspeed gate well inside its timeout: the energy
/// control pitches for airspeed at the transition's limit rather than against the
/// acceleration.
#[test]
fn alia250_reaches_the_transition_gate_inside_its_timeout() {
    let airframe = airframes::alia250();
    let ramp_s = airframe.guidance.transition.lift_ramp_s;
    let modes = Modes::default();
    let line = north_line(300.0, airframe.stabilizer.plane.trim_airspeed_mps);
    let start = Start::level(300.0, 5.0, 0.0);
    flown(airframe, start, line, modes.clone(), 150.0, |_, _| {});
    let modes = modes.0.take();
    let plane_s = modes
        .iter()
        .position(|mode| *mode == FlightMode::Plane)
        .map_or(f32::INFINITY, |tick| {
            tick as f32 * common::TICK.as_secs_f32()
        });
    // The lift ramp runs from the gate to plane flight.
    let gate_s = plane_s - ramp_s;
    check!(gate_s <= GATE_BY_S, "{gate_s} s");
}

/// Each tick's flight mode.
#[derive(Clone, Default)]
struct Modes(Rc<RefCell<Vec<FlightMode>>>);

impl TelemetryPublisher for Modes {
    fn publish(&mut self, record: &TelemetryRecord) {
        self.0.borrow_mut().push(record.flight_mode.mode);
    }
}

/// Most altitude lost entering plane flight with the pitch side's gains raised (pitch rate P
/// 1.5×, TECS pitch damping 2×), in m. Measured 21 m; 30 m leaves about 1.5× margin. With a
/// pitch-up limit past the stall (24°, px4xplane's), damping 0.8 at P 0.52 already fell into a
/// full-elevator stall cycle to the ground (298 m, #392).
const MARGIN_ENTRY_LOSS_M: f32 = 30.0;

/// The pitch side has margin: raised gains still enter plane flight without the stall cycle.
#[test]
fn alia250_pitch_side_has_margin() {
    let mut airframe = airframes::alia250();
    airframe.stabilizer.plane.rate.pitch.p *= 1.5;
    airframe.guidance.plane.tecs.pitch_damping *= 2.0;
    let loss_m = entry_loss_m(airframe);
    check!(loss_m <= MARGIN_ENTRY_LOSS_M, "{loss_m} m");
}

/// The Alia's attitude steps: a 20° bank (its bank limit) and 5° of pitch, both ways, from the
/// line at trim.
const STEPS: [StepConfig; 2] = [
    StepConfig {
        amplitude: 20.0 * core::f32::consts::PI / 180.0,
        ..plane_spec::ROLL_STEP
    },
    StepConfig {
        amplitude: 5.0 * core::f32::consts::PI / 180.0,
        ..plane_spec::PITCH_STEP
    },
];

/// The roll step's overshoot allowance, past the spec's 5%: X-Plane's Alia overshot its 20°
/// steps 4–10% at a 15°/s rate limit (rising in 1.21–1.54 s), and the sim's overshoot 13.7% at
/// 12°/s (in 1.46 s, #694), the borrowed dihedral and rudder roll not fitted; 15% holds the
/// sim's with a point to spare. It runs most through the roll into a turn: 6.7% at `c_roll_r`
/// 0.05, 18.5% at 0.3 (#458).
const ROLL_OVERSHOOT: f32 = 0.15;

/// Roll and pitch steps meet PX4's step spec (`common::plane_spec`), rise against each axis's
/// time constant; roll's overshoot within [`ROLL_OVERSHOOT`].
#[test]
fn alia250_meets_the_plane_step_spec() {
    let plant = QuadPlanePlant::clean(floorless(airframes::alia250()));
    let overshoot = [ROLL_OVERSHOOT, common::spec::MAX_OVERSHOOT];
    let misses = plane_spec::misses_on(&plant, STEPS, overshoot);
    check!(misses.is_empty(), "{misses:#?}");
}

/// A step's overshoot past the new altitude (m, its direction), the seconds until it stays
/// within [`STEP_BAND_M`], and its largest airspeed error (m/s).
fn altitude_step(step_m: f32) -> (f32, f32, f32) {
    const LEAD_S: f32 = 30.0;
    let airspeed_mps = airframes::alia250().stabilizer.plane.trim_airspeed_mps;
    let commander = Interlude::new(
        north_line(300.0, airspeed_mps),
        LEAD_S,
        f32::INFINITY,
        north_line_command(300.0 + step_m, airspeed_mps),
    );
    let target_m = 300.0 + step_m;
    let (mut overshoot_m, mut settled_s, mut airspeed_error) = (0f32, 0f32, 0f32);
    let start = airframes::alia250().start;
    flown(
        airframes::alia250(),
        start,
        commander,
        (),
        150.0,
        |(z, v), t| {
            if t < LEAD_S {
                return;
            }
            overshoot_m = overshoot_m.max((z - target_m) * step_m.signum());
            if (z - target_m).abs() > STEP_BAND_M {
                settled_s = t - LEAD_S;
            }
            airspeed_error = airspeed_error.max((v - airspeed_mps).abs());
        },
    );
    (overshoot_m, settled_s, airspeed_error)
}

/// The altitude band a step settles into, in m.
const STEP_BAND_M: f32 = 2.0;

/// ±30 m altitude steps: overshoot, settle into [`STEP_BAND_M`], and airspeed error, each
/// measured with margin (no external band applies): (step m, most overshoot m, settle s, most
/// airspeed error m/s). Measured up 0.06 m / 18.6 s (the 1.8 m/s climb limit alone takes
/// 16.7 s) / 0.21 m/s, down 2.3 m / 12.6 s / 0.78 m/s. The starting pitch-loop gains
/// overshot the descent 7.4 m and took 23 s (#392).
#[test]
fn alia250_steps_altitude() {
    for (step_m, overshoot_m, settle_s, airspeed_mps) in
        [(30.0, 1.0, 25.0, 1.0), (-30.0, 4.0, 18.0, 1.5)]
    {
        let (over, settled, error) = altitude_step(step_m);
        check!(over <= overshoot_m, "{step_m}: {over}");
        check!(settled <= settle_s, "{step_m}: {settled}");
        check!(error <= airspeed_mps, "{step_m}: {error}");
    }
}

/// How much faster than its entry the Alia flies the descending leg, in m/s:
/// `flights/alia_descent_lap.csv`'s 50 m/s legs against its 45 m/s trim
/// ([`alia250_catches_up_a_faster_descent_within_its_sink_limit`]).
const FASTER_LEG_MPS: f32 = 5.0;

/// A descending leg faster than the entry sinks no faster than `PGUID_SINK_MAX` (plus
/// [`SINK_MARGIN_MPS`]): catching up height and airspeed together, the pitch integral doesn't
/// wind the nose down past the limit. Measured 5.17 m/s, 5.08 with the plane
/// pitch not eased in (`TRAN_FW_EASE` 0); an integral of the energy error at
/// ArduPilot's gain sank 5.4 m/s here and 6 m/s in X-Plane (#503, #505).
#[test]
fn alia250_catches_up_a_faster_descent_within_its_sink_limit() {
    let airframe = airframes::alia250();
    let limit_mps = airframe.guidance.plane.tecs.max_sink_mps + SINK_MARGIN_MPS;
    let start_m = airframe.start.position_m.z;
    let airspeed_mps = airframe.stabilizer.plane.trim_airspeed_mps + FASTER_LEG_MPS;
    let ticks = line(start_m - 100.0, airspeed_mps, 60.0);
    check!(!ticks.is_empty());
    let sink_mps = ticks.iter().map(|t| -t.1).fold(0.0, f32::max);
    check!(sink_mps <= limit_mps, "{sink_mps} m/s");
}

/// Most altitude lost or gained entering a loiter's 20° bank from the line, in m. Measured
/// 0.22 m at worst; 1 m leaves about 4× margin. The starting pitch-loop gains
/// dipped 1.6 m (X-Plane, 2.6–4 m; #392).
const TURN_ALTITUDE_M: f32 = 1.0;

/// Entering a turn holds altitude: the line north, then a loiter to its right.
#[test]
fn alia250_enters_a_turn_holding_altitude() {
    const LEAD_S: f32 = 30.0;
    let airframe = airframes::alia250();
    let airspeed_mps = airframe.stabilizer.plane.trim_airspeed_mps;
    let loiter = plane_command(ControlInput::Waypoint(WaypointCommand {
        position_m: Vec2::new(2000.0, airframe.guidance.plane.loiter_radius_m),
        velocity_mps: None,
        altitude_m: 300.0,
        cruise_speed_mps: airspeed_mps,
        heading_rad: None,
        next_position_m: None,
    }));
    let commander = Interlude::new(
        north_line(300.0, airspeed_mps),
        LEAD_S,
        f32::INFINITY,
        loiter,
    );
    let mut worst_m = 0f32;
    flown(
        airframe,
        airframe.start,
        commander,
        (),
        200.0,
        |(z, _), t| {
            if t >= LEAD_S {
                worst_m = worst_m.max((z - 300.0).abs());
            }
        },
    );
    check!(worst_m <= TURN_ALTITUDE_M, "{worst_m} m");
}

/// The rudder command `plane-probe-xplane` holds open loop on each leg (normalized).
const RUDDER_HOLD: f32 = 0.15;
/// Its holds: sign and seconds, right, then left twice as long, then right.
const RUDDER_HOLDS: [(f32, f32); 3] = [(1.0, 4.0), (-1.0, 8.0), (1.0, 4.0)];
/// X-Plane's sideslip over the last second of a right rudder hold, in deg, nose left of the
/// airflow negative: the range over #458's eight legs at 40–48 m/s. The sim reads −1.29° and
/// −1.32°, 0.4° inside either end; on the yaw terms the fit replaced, −0.62°.
const XPLANE_RIGHT_RUDDER_SIDESLIP_DEG: (f32, f32) = (-1.74, -0.86);
/// The same for a left rudder hold; the sim reads 1.26°, 0.1° inside.
const XPLANE_LEFT_RUDDER_SIDESLIP_DEG: (f32, f32) = (1.16, 1.67);

/// The airframe's mixer with the cruise yaw moment replaced while a hold is on, as
/// `plane-probe-xplane` holds the rudders: the yaw loop's output gone, the roll loop still
/// flying the wings.
struct RudderHold {
    inner: TableMixer<8>,
    hold: Rc<Cell<Option<f32>>>,
}

impl Mixer for RudderHold {
    fn mix(&mut self, controls: &ControlOutput) -> ActuatorCommand {
        let mut controls = *controls;
        if let (Some(cruise), Some(rudder)) = (controls.cruise.as_mut(), self.hold.get()) {
            cruise.moments.z = rudder;
        }
        self.inner.mix(&controls)
    }

    fn saturation(&self) -> Saturation {
        self.inner.saturation()
    }
}

/// The sideslip, in rad: the angle of the velocity out of the plane of symmetry, positive with
/// the air coming from the right. Calm air, so the ground velocity is the air's.
fn sideslip_rad(state: &VehicleState) -> f32 {
    let body_mps = common::in_body_axes(state, state.velocity_mps);
    libm::asinf(body_mps.y / body_mps.norm().max(1.0))
}

/// Held rudder sideslips the Alia as far as X-Plane's: the probe's holds from the line at trim
/// airspeed end each within X-Plane's range over its legs, the fit of the weathercock, rudder,
/// and yaw damping (#458) read back.
#[test]
fn alia250_sideslips_under_a_held_rudder_as_in_x_plane() {
    const LEAD_S: f32 = 30.0;
    let airframe = airframes::alia250();
    let airspeed_mps = airframe.stabilizer.plane.trim_airspeed_mps;
    let hold = Rc::new(Cell::new(None));
    let mixer = RudderHold {
        inner: airframe.mixer,
        hold: hold.clone(),
    };
    let mut starts_s = [0.0; RUDDER_HOLDS.len()];
    let mut at_s = LEAD_S;
    for (start_s, (_, seconds)) in starts_s.iter_mut().zip(RUDDER_HOLDS) {
        *start_s = at_s;
        at_s += seconds;
    }
    // Each hold's sideslip summed over its last second, and the ticks summed.
    let mut sums = [(0f32, 0u32); RUDDER_HOLDS.len()];
    flown_mixed(
        airframe,
        airframe.start,
        north_line(300.0, airspeed_mps),
        mixer,
        (),
        at_s,
        |state, t| {
            let on = starts_s
                .iter()
                .zip(RUDDER_HOLDS)
                .position(|(start_s, (_, seconds))| t >= *start_s && t < start_s + seconds);
            hold.set(on.map(|n| RUDDER_HOLDS[n].0 * RUDDER_HOLD));
            if let Some(n) = on
                && t >= starts_s[n] + RUDDER_HOLDS[n].1 - 1.0
            {
                sums[n].0 += sideslip_rad(state);
                sums[n].1 += 1;
            }
        },
    );
    for ((sign, _), (sum_rad, ticks)) in RUDDER_HOLDS.into_iter().zip(sums) {
        let sideslip_deg = (sum_rad / ticks.max(1) as f32).to_degrees();
        let (low, high) = if sign > 0.0 {
            XPLANE_RIGHT_RUDDER_SIDESLIP_DEG
        } else {
            XPLANE_LEFT_RUDDER_SIDESLIP_DEG
        };
        check!(
            (low..=high).contains(&sideslip_deg),
            "rudder {sign:+}: {sideslip_deg}°"
        );
    }
}

/// The loiter radius that banks the Alia 20° at its trim airspeed, in m: tan 20° = V²/(g·R).
const BANK_20_DEG_RADIUS_M: f32 = 560.0;
/// The aileron X-Plane's Alia holds against a steady 20° bank (normalized): 0.17–0.18 over three
/// runs' turns, averaged both ways (#458). The band adds 0.01 each side for the reading's
/// scatter. The sim holds 0.176; at the `c_roll_r` the fit replaced (0.14), 0.130.
const XPLANE_TURN_AILERON: (f32, f32) = (0.16, 0.19);

/// Each tick's aileron and bank, summed over ticks steady within 1.5° of a 20° bank.
#[derive(Clone, Default)]
struct SteadyBank(Rc<Cell<(f32, f32, u32)>>);

impl TelemetryPublisher for SteadyBank {
    fn publish(&mut self, record: &TelemetryRecord) {
        let (roll_rad, _, _) = lapwing::euler_angles(&record.state.attitude);
        let steady = (roll_rad.abs().to_degrees() - 20.0).abs() < 1.5
            && record.state.angular_velocity_radps.x.abs() < 0.02;
        if steady {
            let (aileron, roll, ticks) = self.0.get();
            self.0.set((
                aileron + record.actuators.servos[0],
                roll + roll_rad,
                ticks + 1,
            ));
        }
    }
}

/// In a steady 20° bank the Alia holds as much aileron against the turn as X-Plane's: the roll
/// into the turn (`c_roll_r`, #458) read back. A loiter to the right from the line.
#[test]
fn alia250_holds_x_planes_aileron_in_a_turn() {
    const LEAD_S: f32 = 30.0;
    let mut airframe = airframes::alia250();
    airframe.guidance.plane.loiter_radius_m = BANK_20_DEG_RADIUS_M;
    let airspeed_mps = airframe.stabilizer.plane.trim_airspeed_mps;
    let loiter = plane_command(ControlInput::Waypoint(WaypointCommand {
        position_m: Vec2::new(2000.0, BANK_20_DEG_RADIUS_M),
        velocity_mps: None,
        altitude_m: 300.0,
        cruise_speed_mps: airspeed_mps,
        heading_rad: None,
        next_position_m: None,
    }));
    let commander = Interlude::new(
        north_line(300.0, airspeed_mps),
        LEAD_S,
        f32::INFINITY,
        loiter,
    );
    let bank = SteadyBank::default();
    flown(
        airframe,
        airframe.start,
        commander,
        bank.clone(),
        200.0,
        |_, _| {},
    );
    let (aileron_sum, roll_sum, ticks) = bank.0.get();
    check!(ticks > 0, "never steady in the bank");
    let ticks = ticks.max(1) as f32;
    // Positive against the turn: the aileron's sign opposite the bank's.
    let against = -aileron_sum / ticks * (roll_sum / ticks).signum();
    let (low, high) = XPLANE_TURN_AILERON;
    check!((low..=high).contains(&against), "{against}");
}

/// The airframe's mixer with `force` added to the pusher's thrust: an along-path push the
/// loops don't command, as X-Plane's airspeed moves on its own (#582).
struct PusherForcing {
    inner: TableMixer<8>,
    force: Rc<Cell<f32>>,
}

impl Mixer for PusherForcing {
    fn mix(&mut self, controls: &ControlOutput) -> ActuatorCommand {
        let mut controls = *controls;
        if let Some(cruise) = controls.cruise.as_mut() {
            cruise.thrust += self.force.get();
        }
        self.inner.mix(&controls)
    }

    fn saturation(&self) -> Saturation {
        self.inner.saturation()
    }
}

/// Pusher thrust forcing's amplitude: about 0.1 m/s² along the path, X-Plane's on the level
/// leg (#582).
const FORCING_THRUST: f32 = 0.05;

/// The Alia's pitch swing, in degrees of amplitude, at `airspeed_mps` under pusher forcing at
/// `period_s` from 30 s: the lock-in amplitude at that period over 40–90 s.
fn forced_pitch_amplitude_deg(
    airframe: QuadPlaneAirframe,
    airspeed_mps: f32,
    period_s: f32,
) -> f32 {
    const FROM_S: f32 = 30.0;
    const READ_FROM_S: f32 = 40.0;
    const UNTIL_S: f32 = 90.0;
    let force = Rc::new(Cell::new(0.0));
    let mixer = PusherForcing {
        inner: airframe.mixer,
        force: force.clone(),
    };
    let omega = core::f32::consts::TAU / period_s;
    let (mut sum_sin, mut sum_cos, mut sum, mut n) = (0.0f64, 0.0f64, 0.0f64, 0u32);
    let mut pitches = Vec::new();
    flown_mixed(
        airframe,
        Start::level(300.0, airspeed_mps, 0.0),
        north_line(300.0, airspeed_mps),
        mixer,
        (),
        UNTIL_S,
        |state, t| {
            force.set(if t >= FROM_S {
                FORCING_THRUST * libm::sinf(omega * t)
            } else {
                0.0
            });
            if t >= READ_FROM_S {
                pitches.push((t, state.pitch_rad.to_degrees()));
            }
        },
    );
    for (_, pitch) in &pitches {
        sum += f64::from(*pitch);
        n += 1;
    }
    let mean = sum / f64::from(n.max(1));
    for (t, pitch) in &pitches {
        let d = f64::from(*pitch) - mean;
        sum_sin += d * f64::from(libm::sinf(omega * t));
        sum_cos += d * f64::from(libm::cosf(omega * t));
    }
    (2.0 * libm::sqrt(sum_sin * sum_sin + sum_cos * sum_cos) / f64::from(n.max(1))) as f32
}

/// The Alia's pitch swing at 45 m/s under [`FORCING_THRUST`] at 2.5 s, its total energy and
/// pitch loops' peak there (X-Plane's slow leg moves at 2–2.5 s), in degrees of amplitude.
/// Measured 0.191° on its speed weight 0.8 and 0.247° on ArduPilot's 1; the bound sits about
/// 0.03° from each (#582).
const SLOW_LEG_FORCED_PITCH_DEG: f32 = 0.22;

/// Airspeed pushed back and forth at the slow leg's period swings the Alia's pitch less than on
/// ArduPilot's speed weight: pitch chases airspeed less, so the loop that rings there is damped.
#[test]
fn alia250_rides_out_airspeed_motion_at_its_slow_legs_period() {
    let amplitude_deg = forced_pitch_amplitude_deg(airframes::alia250(), 45.0, 2.5);
    check!(
        amplitude_deg <= SLOW_LEG_FORCED_PITCH_DEG,
        "{amplitude_deg}°"
    );
}

/// Airspeed the Alia flies a mission's plane legs at, in m/s: #896's X-Plane box.
const CORNER_AIRSPEED_MPS: f32 = 50.0;

/// Each leg of the corner flight, in m: long enough to settle on the line before the corner.
const CORNER_LEG_M: f32 = 3000.0;

/// How far the Alia may swing past the next leg after a corner, in m: the distance flown
/// while rolling into the turn, 50 m/s for the 1.46 s its roll loop takes to reach a 20°
/// bank (τ 0.7 s, #694): 73 m. A turn led by its radius ends tangent to the next leg but for
/// that roll-in; one led by L1's 90 m swung 650 m past it, in X-Plane and here (#899). The sim
/// swings 56 m at 90°, 17 m inside, 45 m at 45°, and 26 m and 11 m at 90° in a crosswind.
const CORNER_OVERSHOOT_M: f32 = CORNER_AIRSPEED_MPS * 1.46;

/// The companion's stand-in for a corner: streams the targets one at a time, each with the
/// leg into it and the target after it, and advances once past it ([`passed_waypoint`] at
/// the default corner range), as the mission sequencer does.
struct CornerCompanion {
    targets: [Vec2; 4],
    current: usize,
}

impl Commander for CornerCompanion {
    fn next_command(&mut self, _dt: f32, state: &VehicleState) -> Command {
        let at = self.targets[self.current];
        let leg = at - self.targets[self.current - 1];
        let next = self.targets.get(self.current + 1).copied();
        if next.is_some()
            && passed_waypoint(
                state.position_m.xy(),
                at,
                Some(leg),
                next,
                DEFAULT_CORNER_RANGE_M,
            )
        {
            self.current += 1;
        }
        let at = self.targets[self.current];
        let leg = at - self.targets[self.current - 1];
        plane_command(ControlInput::Waypoint(WaypointCommand {
            position_m: at,
            velocity_mps: Some(leg.normalize() * CORNER_AIRSPEED_MPS),
            altitude_m: 300.0,
            cruise_speed_mps: CORNER_AIRSPEED_MPS,
            heading_rad: None,
            next_position_m: self.targets.get(self.current + 1).copied(),
        }))
    }
}

/// The Alia flying north to a corner, then on turning right by `turn_deg`, in `wind_mps`
/// (north, east): how far it swung past the next leg, in m, once the companion passed the
/// corner (`None` if it never did).
fn corner_overshoot_m(turn_deg: f32, wind_mps: Vec2) -> Option<f32> {
    let airframe = floorless(airframes::alia250());
    let corner_m = Vec2::new(CORNER_LEG_M, 0.0);
    let turn_rad = turn_deg.to_radians();
    let outgoing = Vec2::new(turn_rad.cos(), turn_rad.sin());
    let next_m = corner_m + outgoing * CORNER_LEG_M;
    let commander = CornerCompanion {
        targets: [
            Vec2::zeros(),
            corner_m,
            next_m,
            next_m + outgoing * CORNER_LEG_M,
        ],
        current: 1,
    };
    let wind = Wind {
        steady_mps: Vec3::new(wind_mps.x, wind_mps.y, 0.0),
        ..Wind::default()
    };
    let vehicle = SimQuadPlane::new(airframe.model, &airframe.mixer)
        .expect("valid airframe")
        .with_start(airframe.start)
        .with_wind(wind);
    let mut flight_loop = FlightLoop::new(
        commander,
        vehicle,
        QuadPlaneGuidance::new(airframe.guidance),
        QuadPlaneStabilizer::new(airframe.stabilizer),
        airframe.mixer,
        (),
    );
    flight_loop.prime();
    let mut overshoot_m: Option<f32> = None;
    let seconds = 2.0 * CORNER_LEG_M / CORNER_AIRSPEED_MPS + 30.0;
    fly(&mut flight_loop, seconds, |flight_loop, _| {
        if flight_loop.commander().current != 2 {
            return;
        }
        // Left of the next leg (outside a right turn) positive.
        let from_corner_m = flight_loop.state().position_m.xy() - corner_m;
        let outside_m = outgoing.y * from_corner_m.x - outgoing.x * from_corner_m.y;
        overshoot_m = Some(overshoot_m.unwrap_or(0.0).max(outside_m));
    });
    overshoot_m
}

/// A mission's plane leg turns onto the next leg without swinging far past it: at #896's
/// 50 m/s, within [`CORNER_OVERSHOOT_M`] of the next leg at a right angle and at 45°, in calm
/// air and in a 10 m/s crosswind on the first leg (#899).
/// (case, turn °, wind north/east m/s)
#[test]
fn alia250_turns_a_corner_onto_the_next_leg() {
    let cases = [
        ("right angle", 90.0, Vec2::zeros()),
        ("45°", 45.0, Vec2::zeros()),
        (
            "right angle, crosswind from the west",
            90.0,
            Vec2::new(0.0, 10.0),
        ),
        (
            "right angle, crosswind from the east",
            90.0,
            Vec2::new(0.0, -10.0),
        ),
    ];
    for (case, turn_deg, wind_mps) in cases {
        let overshoot_m = corner_overshoot_m(turn_deg, wind_mps);
        println!("{case}: {overshoot_m:?} m");
        check!(
            overshoot_m.is_some_and(|m| m <= CORNER_OVERSHOOT_M),
            "{case}: {overshoot_m:?} m"
        );
    }
}
