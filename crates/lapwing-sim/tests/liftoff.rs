//! Liftoff with the liftoff hold on the sim's copters (#985): from a landed vehicle asked up
//! until it reads airborne, for at most 1 s, guidance marks the setpoint lifting off, so the
//! stabilizer holds its integrals still and the setpoint's heading stays on the vehicle's; then
//! the setpoint eases back to the heading target and the vehicle flies as before.
//!
//! The sim's ground holds a resting copter level and has no feet, so it can't tip one onto a
//! corner the way RealFlight's Quail X4 tipped with its integrators running (the sim README's
//! **Limits**, `docs/findings/quail-x4-liftoff-corner.md`). These flights hold the hold to what
//! the sim does show: a center of mass off the thrust center (a trim moment the integrators
//! build only once airborne), a slope (the ground holding the vehicle off its setpoint), a
//! vehicle too heavy to lift (the ground holding it there for good), and a leg's turn the
//! heading loop would push against the ground.

mod common;

use std::cell::Cell;
use std::rc::Rc;

use assert2::check;
use lapwing::commanders::{RouteEnd, WaypointFollower};
use lapwing::guidance::copter::{CopterGuidance, DEFAULT_LIFTOFF_HOLD_MAX_S};
use lapwing::stabilizers::copter::CopterStabilizer;
use lapwing::{
    AltitudeHoldCommand, Command, Commander, ControlInput, FlightLoop, GRAVITY, Setpoint,
    TelemetryPublisher, TelemetryRecord, Vec2, Vec3, VehicleState, wrap_angle,
};
use lapwing_sim::airframes::{self, Airframe};
use lapwing_sim::{Perturbations, SimCopter};

use common::roll::tilt_deg;
use common::{FACING_DEG, heading_error_deg, waypoint};

/// Height, in m, past which the vehicle has left the ground (the sim's ground is at 0).
const OFF_THE_GROUND_M: f32 = 0.02;

/// Most a liftoff may tilt from leaving the ground to 2 s after it reads airborne, in degrees: the
/// worst of RealFlight's clean Quail X4 liftoffs, 5.2°, the basis of #985's 10° upset line. The
/// sim's worst row measured 4.02° (QuadCopterX's slowest climb with its center of mass 6 mm aft;
/// 3.35° with the hold off), leaving 1.18°.
const LIFTOFF_TILT_DEG: f32 = 5.2;

/// Most a waypoint liftoff may take to reach 1 m, in s: measured 1.50–1.53 s, and 1.79 s on the
/// Alia 250 (the same with the hold off); 2 s leaves 0.21 s.
const ONE_METER_S: f32 = 2.0;

/// Most the yaw moment may differ from the airframe's `yaw_trim` while guidance reads the
/// vehicle landed and climbing: measured 0 with the hold, against 0.017–0.58 with the heading
/// loop pushing a leg's turn into the ground (racer to Alia 250).
const LANDED_YAW_MOMENT: f32 = 0.005;

/// Most the yaw moment off `yaw_trim` in the 0.5 s after the vehicle reads airborne, as a share
/// of the same flight's with the hold off: the heading loop taking over without a step does no
/// worse than one that flew the target all along. Measured 0.31–0.84 of it (Alia 250 to
/// `quad_x`), against 2.0–6.7 with the setpoint stepping back to the target on the first tick
/// airborne (the Alia 250's saturated either way, 1.0).
const AIRBORNE_YAW_SHARE: f32 = 1.0;

/// Most a slow liftoff, its hold ended on time, may drift as a share of the same flight's with
/// the hold off, the integrators then trimming the center of mass's moment from the first tick:
/// measured 1.16–1.34 by 10 s, against 1.9–2.4 held until airborne (8 s at this stick).
const SLOW_LIFTOFF_DRIFT_SHARE: f32 = 1.5;

/// Most a pitch moment may move while the ground pins a vehicle held lifting off: measured 0
/// (to 5 decimals), against 0.008–0.08 in the first second with the integrators running.
const HELD_MOMENT_CHANGE: f32 = 0.001;

/// Least a pitch moment moves in the 0.4 s after the liftoff hold's time limit, the integrators
/// winding against a vehicle still pinned: measured 0.0042–0.034 (QuadCopterX to `quad_x`).
const WOUND_MOMENT_CHANGE: f32 = 0.002;

/// The last tick's ground reading and moments.
#[derive(Clone, Default)]
struct Watch {
    landed: Rc<Cell<Option<bool>>>,
    moments: Rc<Cell<Vec3>>,
}

impl TelemetryPublisher for Watch {
    fn publish(&mut self, record: &TelemetryRecord) {
        self.landed.set(record.landed);
        self.moments.set(record.control.moments);
    }
}

/// What the vehicle is asked to fly from the ground.
#[derive(Clone, Copy, Debug)]
enum Takeoff {
    /// A waypoint 5 m up, `east_m` east of the start.
    Waypoint { east_m: f32 },
    /// Altitude hold on a steady climb stick.
    ClimbStick(f32),
}

/// Altitude hold on a steady climb stick.
struct ClimbStick(f32);

impl Commander for ClimbStick {
    fn next_command(&mut self, _dt: f32, _state: &VehicleState) -> Command {
        Command::armed(ControlInput::AltitudeHold(AltitudeHoldCommand {
            climb: self.0,
            ..Default::default()
        }))
    }
}

/// How the ground holds the vehicle before liftoff.
#[derive(Clone, Copy, Debug)]
struct Rest {
    /// The center of mass off the thrust center, in mm (forward, right): its weight's moment
    /// about the thrust center tips the vehicle toward it once the ground lets go.
    cg_mm: Vec2,
    /// The ground's slope under the vehicle, in degrees (roll right down, pitch nose up).
    slope_deg: Vec2,
}

const LEVEL: Rest = Rest {
    cg_mm: Vec2::new(0.0, 0.0),
    slope_deg: Vec2::new(0.0, 0.0),
};

/// What a liftoff flew.
#[derive(Debug, Default)]
struct Liftoff {
    /// Ticks marked lifting off.
    lifting_ticks: usize,
    /// Ticks marked lifting off once guidance read the vehicle airborne.
    lifting_airborne_ticks: usize,
    /// Largest tilt from leaving the ground to 2 s after guidance read it airborne, in degrees.
    peak_tilt_deg: f32,
    /// Seconds from arming to 1 m up.
    one_meter_s: Option<f32>,
    /// Largest yaw moment off the airframe's yaw trim while guidance read the vehicle landed,
    /// asked up (not idle), marked or not.
    landed_yaw_moment: f32,
    /// Largest heading setpoint off the vehicle's heading on those ticks, in degrees.
    landed_heading_off_deg: f32,
    /// Largest yaw moment off the yaw trim in the 0.5 s after the vehicle read airborne.
    airborne_yaw_moment: f32,
    /// How far the heading is off the leg's bearing at the end, in degrees.
    final_heading_off_deg: f32,
    /// How far across the vehicle is from its start at the end, in m.
    final_drift_m: f32,
}

/// Flies `airframe` from `rest` on `takeoff` for `seconds`.
fn lift_off(airframe: Airframe, rest: Rest, takeoff: Takeoff, seconds: f32) -> Liftoff {
    lift_off_with(airframe, Perturbations::default(), rest, takeoff, seconds)
}

/// Flies `airframe`, its sim perturbed by `perturbations` and the center of mass and slope of
/// `rest`, on `takeoff` for `seconds`.
fn lift_off_with(
    airframe: Airframe,
    perturbations: Perturbations,
    rest: Rest,
    takeoff: Takeoff,
    seconds: f32,
) -> Liftoff {
    let weight_n = airframe.model.mass_kg * GRAVITY;
    // A center of mass forward of the thrust center pitches the nose down (FRD pitch moment
    // negative), one to the right rolls right (positive).
    let moment_nm = Vec3::new(rest.cg_mm.y, -rest.cg_mm.x, 0.0) * 1e-3 * weight_n;
    let vehicle = SimCopter::new(airframe.model, &airframe.mixer)
        .expect("valid airframe")
        .with_perturbations(Perturbations {
            disturbance_moment_nm: moment_nm,
            ..perturbations
        })
        .expect("valid perturbations")
        .with_ground_slope(rest.slope_deg.x.to_radians(), rest.slope_deg.y.to_radians());
    let watch = Watch::default();
    match takeoff {
        Takeoff::Waypoint { east_m } => {
            let follower = WaypointFollower::new([waypoint(0.0, east_m, 5.0)])
                .expect("one waypoint")
                .with_route_end(RouteEnd::Hold);
            let bearing_rad = if east_m > 0.0 {
                core::f32::consts::FRAC_PI_2
            } else {
                0.0
            };
            fly(airframe, vehicle, follower, watch, seconds, bearing_rad)
        }
        Takeoff::ClimbStick(climb) => {
            fly(airframe, vehicle, ClimbStick(climb), watch, seconds, 0.0)
        }
    }
}

fn fly<C: Commander>(
    airframe: Airframe,
    vehicle: SimCopter,
    commander: C,
    watch: Watch,
    seconds: f32,
    bearing_rad: f32,
) -> Liftoff {
    let mut flight_loop = FlightLoop::new(
        commander,
        vehicle,
        CopterGuidance::new(airframe.guidance),
        CopterStabilizer::new(airframe.stabilizer),
        airframe.mixer,
        watch.clone(),
    );
    flight_loop.prime();
    let yaw_trim = airframe.stabilizer.body_rate.yaw_trim;
    let mut liftoff = Liftoff::default();
    let mut airborne_s: Option<f32> = None;
    common::fly(&mut flight_loop, seconds, |flight_loop, t| {
        let state = flight_loop.state();
        if airborne_s.is_none() && watch.landed.get() == Some(false) {
            airborne_s = Some(t);
        }
        let airborne = airborne_s.is_some();
        let setpoint = flight_loop.setpoint();
        if setpoint.lifting_off() {
            liftoff.lifting_ticks += 1;
            if airborne {
                liftoff.lifting_airborne_ticks += 1;
            }
        }
        let yaw_off = (watch.moments.get().z - yaw_trim).abs();
        if watch.landed.get() == Some(true)
            && !setpoint.idle()
            && let Setpoint::Attitude(attitude) = setpoint
        {
            let off_deg = wrap_angle(attitude.heading_rad - state.heading_rad)
                .abs()
                .to_degrees();
            liftoff.landed_heading_off_deg = liftoff.landed_heading_off_deg.max(off_deg);
            liftoff.landed_yaw_moment = liftoff.landed_yaw_moment.max(yaw_off);
        }
        if airborne_s.is_some_and(|airborne_s| t < airborne_s + 0.5) {
            liftoff.airborne_yaw_moment = liftoff.airborne_yaw_moment.max(yaw_off);
        }
        let off_the_ground = state.position_m.z > OFF_THE_GROUND_M;
        if off_the_ground && airborne_s.is_none_or(|airborne_s| t <= airborne_s + 2.0) {
            liftoff.peak_tilt_deg = liftoff.peak_tilt_deg.max(tilt_deg(state));
        }
        if liftoff.one_meter_s.is_none() && state.position_m.z > 1.0 {
            liftoff.one_meter_s = Some(t);
        }
        liftoff.final_heading_off_deg = heading_error_deg(state.heading_rad, bearing_rad);
        liftoff.final_drift_m = state.position_m.xy().norm();
    });
    liftoff
}

/// Each copter, from rest with its center of mass off the thrust center or on a slope, lifts off
/// marked lifting off and never once airborne, then flies within [`LIFTOFF_TILT_DEG`] of level,
/// and 1 m up within [`ONE_METER_S`] on a waypoint (#985). The rows' offsets: the Quail X4's
/// from 1.4 mm (its measured aft center of mass) to 20 mm (RealFlight's hover trims about 8 mm's
/// moment, its rear motors 0.032 above the front), the QuadCopterX's to 6 mm (at 12 mm it tilts
/// past the band with the hold on or off), the other copters' at 12 mm; a slow climb holds the
/// mark at most [`DEFAULT_LIFTOFF_HOLD_MAX_S`].
#[test]
fn a_liftoff_off_balance_is_held_until_airborne_and_flies_level() {
    let cg = |forward_mm: f32, right_mm: f32| Rest {
        cg_mm: Vec2::new(forward_mm, right_mm),
        ..LEVEL
    };
    let slope = |pitch_deg: f32| Rest {
        slope_deg: Vec2::new(0.0, pitch_deg),
        ..LEVEL
    };
    let up = Takeoff::Waypoint { east_m: 0.0 };
    // (case, airframe, rest, takeoff)
    let rows = [
        ("quail_x4 level", airframes::quail_x4(), LEVEL, up),
        (
            "quail_x4 1.4 mm aft",
            airframes::quail_x4(),
            cg(-1.4, 0.0),
            up,
        ),
        (
            "quail_x4 8 mm aft",
            airframes::quail_x4(),
            cg(-8.0, 0.0),
            up,
        ),
        (
            "quail_x4 20 mm aft",
            airframes::quail_x4(),
            cg(-20.0, 0.0),
            up,
        ),
        (
            "quail_x4 12 mm aft, 12 mm right",
            airframes::quail_x4(),
            cg(-12.0, 12.0),
            up,
        ),
        (
            "quail_x4 6 mm forward",
            airframes::quail_x4(),
            cg(6.0, 0.0),
            up,
        ),
        ("quail_x4 5° slope", airframes::quail_x4(), slope(5.0), up),
        (
            "quadcopter_x 6 mm aft",
            airframes::quadcopter_x(),
            cg(-6.0, 0.0),
            up,
        ),
        (
            "quadcopter_x 5° slope",
            airframes::quadcopter_x(),
            slope(5.0),
            up,
        ),
        ("quad_x 12 mm aft", airframes::quad_x(), cg(-12.0, 0.0), up),
        ("quad_x 8° slope", airframes::quad_x(), slope(8.0), up),
        (
            "heavy_quad 12 mm aft",
            airframes::heavy_quad(),
            cg(-12.0, 0.0),
            up,
        ),
        ("racer 12 mm aft", airframes::racer(), cg(-12.0, 0.0), up),
        (
            "alia250_hover 12 mm aft",
            airframes::alia250_hover(),
            cg(-12.0, 0.0),
            up,
        ),
        (
            "quadcopter_x 6 mm aft, slow climb",
            airframes::quadcopter_x(),
            cg(-6.0, 0.0),
            Takeoff::ClimbStick(0.25),
        ),
        (
            "quadcopter_x 6 mm aft, slowest climb",
            airframes::quadcopter_x(),
            cg(-6.0, 0.0),
            Takeoff::ClimbStick(0.21),
        ),
        (
            "quail_x4 12 mm aft, slowest climb",
            airframes::quail_x4(),
            cg(-12.0, 0.0),
            Takeoff::ClimbStick(0.21),
        ),
    ];
    for (case, airframe, rest, takeoff) in rows {
        let liftoff = lift_off(airframe, rest, takeoff, 6.0);
        check!(liftoff.lifting_ticks > 0, "{case}: {liftoff:?}");
        check!(
            common::seconds(liftoff.lifting_ticks)
                <= DEFAULT_LIFTOFF_HOLD_MAX_S + common::TICK.as_secs_f32(),
            "{case}: {liftoff:?}"
        );
        check!(liftoff.lifting_airborne_ticks == 0, "{case}: {liftoff:?}");
        check!(
            liftoff.peak_tilt_deg < LIFTOFF_TILT_DEG,
            "{case}: {liftoff:?}"
        );
        if let Takeoff::Waypoint { .. } = takeoff {
            check!(
                liftoff.one_meter_s.is_some_and(|s| s < ONE_METER_S),
                "{case}: {liftoff:?}"
            );
        }
    }
}

/// Lifting off toward a waypoint across, whose leg turns the heading, every copter's setpoint
/// keeps to its own heading while guidance reads it landed, so the heading loop pushes no yaw
/// against the ground (within [`LANDED_YAW_MOMENT`] of the yaw trim), as ArduCopter's takeoff
/// commands no heading rate while landed (`_AutoTakeoff::run`, #985). Once airborne the
/// setpoint eases onto the leg's heading: the yaw moment in the next 0.5 s is no larger than
/// with the hold off ([`AIRBORNE_YAW_SHARE`]), and the vehicle faces the leg by the end.
#[test]
fn a_liftoff_turns_to_its_leg_only_once_airborne() {
    let rows = [
        ("quail_x4", airframes::quail_x4()),
        ("quadcopter_x", airframes::quadcopter_x()),
        ("quad_x", airframes::quad_x()),
        ("heavy_quad", airframes::heavy_quad()),
        ("racer", airframes::racer()),
        ("alia250_hover", airframes::alia250_hover()),
    ];
    let across = Takeoff::Waypoint { east_m: 30.0 };
    for (case, airframe) in rows {
        let liftoff = lift_off(airframe, LEVEL, across, 8.0);
        let unheld = lift_off(hold_off(airframe), LEVEL, across, 8.0);
        check!(liftoff.lifting_ticks > 0, "{case}: {liftoff:?}");
        check!(liftoff.landed_heading_off_deg < 1e-3, "{case}: {liftoff:?}");
        check!(
            liftoff.landed_yaw_moment < LANDED_YAW_MOMENT,
            "{case}: {liftoff:?}"
        );
        check!(
            liftoff.airborne_yaw_moment <= AIRBORNE_YAW_SHARE * unheld.airborne_yaw_moment,
            "{case}: {liftoff:?} against {unheld:?}"
        );
        check!(
            liftoff.final_heading_off_deg < FACING_DEG,
            "{case}: {liftoff:?}"
        );
    }
}

/// `airframe` with the liftoff hold off.
fn hold_off(mut airframe: Airframe) -> Airframe {
    airframe.guidance.ground.liftoff_hold = false;
    airframe
}

/// A slow altitude-hold climb, whose vehicle stays under the airborne climb rate for seconds,
/// ends its hold after [`DEFAULT_LIFTOFF_HOLD_MAX_S`], the integrators then trimming the
/// center of mass's moment: by 10 s it has drifted at most [`SLOW_LIFTOFF_DRIFT_SHARE`] of the
/// same climb's with the hold off (#985).
#[test]
fn a_slow_liftoff_ends_its_hold_on_time() {
    let rows = [
        ("quail_x4 12 mm aft", airframes::quail_x4(), -12.0),
        ("quadcopter_x 6 mm aft", airframes::quadcopter_x(), -6.0),
        ("quadcopter_x 12 mm aft", airframes::quadcopter_x(), -12.0),
        ("quad_x 12 mm aft", airframes::quad_x(), -12.0),
    ];
    let slowest = Takeoff::ClimbStick(0.21);
    for (case, airframe, forward_mm) in rows {
        let rest = Rest {
            cg_mm: Vec2::new(forward_mm, 0.0),
            ..LEVEL
        };
        let liftoff = lift_off(airframe, rest, slowest, 10.0);
        let unheld = lift_off(hold_off(airframe), rest, slowest, 10.0);
        check!(
            common::seconds(liftoff.lifting_ticks)
                <= DEFAULT_LIFTOFF_HOLD_MAX_S + common::TICK.as_secs_f32(),
            "{case}: {liftoff:?}"
        );
        check!(
            liftoff.final_drift_m <= SLOW_LIFTOFF_DRIFT_SHARE * unheld.final_drift_m,
            "{case}: {liftoff:?} against {unheld:?}"
        );
    }
}

/// A vehicle the ground holds down (its motors too weak to lift it, on a 1° slope that holds it
/// off level) and asked up holds its integrators still for [`DEFAULT_LIFTOFF_HOLD_MAX_S`]: the
/// pitch moment stays within [`HELD_MOMENT_CHANGE`] of its first climbing tick's, where the
/// integrators running wind it against the ground. Past the limit they run: the moment moves
/// [`WOUND_MOMENT_CHANGE`] or more in the next 0.4 s (#985).
#[test]
fn a_pinned_liftoff_holds_its_integrators_until_the_time_limit() {
    let rows = [
        ("quail_x4", airframes::quail_x4()),
        ("quadcopter_x", airframes::quadcopter_x()),
        ("quad_x", airframes::quad_x()),
        ("heavy_quad", airframes::heavy_quad()),
        ("racer", airframes::racer()),
        // Not the Alia 250: no rate I terms to hold (its plan keeps them out, #374).
    ];
    let limit_s = DEFAULT_LIFTOFF_HOLD_MAX_S;
    /// Seconds flown: the limit and the 0.4 s after it.
    const PINNED_S: f32 = 1.4;
    for (case, airframe) in rows {
        let vehicle = SimCopter::new(airframe.model, &airframe.mixer)
            .expect("valid airframe")
            .with_perturbations(Perturbations {
                motor_thrust_scale: [0.2; 8],
                ..Default::default()
            })
            .expect("valid perturbations")
            .with_ground_slope(0.0, 1.0_f32.to_radians());
        let watch = Watch::default();
        let mut flight_loop = FlightLoop::new(
            ClimbStick(1.0),
            vehicle,
            CopterGuidance::new(airframe.guidance),
            CopterStabilizer::new(airframe.stabilizer),
            airframe.mixer,
            watch.clone(),
        );
        flight_loop.prime();
        let mut first: Option<(f32, f32)> = None;
        let mut held_change = 0.0_f32;
        let mut wound_change = 0.0_f32;
        let mut held_moment = f32::NAN;
        // A fixed flight, so a hold that never ends fails in time.
        common::fly(&mut flight_loop, PINNED_S, |flight_loop, t| {
            check!(watch.landed.get() == Some(true), "{case}: pinned");
            let setpoint = flight_loop.setpoint();
            if setpoint.idle() || setpoint.thrust() <= 0.0 {
                return;
            }
            let pitch_moment = watch.moments.get().y;
            let (start_s, start_moment) = *first.get_or_insert((t, pitch_moment));
            if t - start_s < limit_s - common::TICK.as_secs_f32() {
                held_change = held_change.max((pitch_moment - start_moment).abs());
                held_moment = pitch_moment;
            } else {
                wound_change = wound_change.max((pitch_moment - held_moment).abs());
            }
        });
        check!(first.is_some(), "{case}: asked up");
        check!(held_change < HELD_MOMENT_CHANGE, "{case}: {held_change}");
        check!(
            wound_change >= WOUND_MOMENT_CHANGE,
            "{case}: {wound_change}"
        );
    }
}
