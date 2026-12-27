//! Liftoff with the liftoff hold on the sim's copters (#985): from a landed vehicle asked up
//! until it reads airborne, guidance marks the setpoint lifting off, so the stabilizer holds
//! its integrals still and the setpoint's heading stays on the vehicle's; then the vehicle flies
//! as before.
//!
//! The sim's ground holds a resting copter level and has no feet, so it can't tip one onto a
//! corner the way RealFlight's Quail X4 tipped with its integrators running (the sim README's
//! **Limits**, `docs/findings/quail-x4-liftoff-corner.md`). These flights hold the hold to what
//! the sim does show: a center of mass off the thrust center (a trim moment the integrators
//! build only once airborne), a slope (the ground holding the vehicle off its setpoint), and a
//! leg's turn the heading loop would push against the ground.

mod common;

use std::cell::Cell;
use std::rc::Rc;

use assert2::check;
use lapwing::commanders::{RouteEnd, WaypointFollower};
use lapwing::guidance::copter::CopterGuidance;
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
/// sim's worst row measured 4.0° (QuadCopterX's slow climb with its center of mass 6 mm aft),
/// leaving 1.2°.
const LIFTOFF_TILT_DEG: f32 = 5.2;

/// Most a waypoint liftoff may take to reach 1 m, in s: measured 1.50–1.53 s, and 1.79 s on the
/// Alia 250 (the same with the hold off); 2 s leaves 0.21 s.
const ONE_METER_S: f32 = 2.0;

/// Most the yaw moment may differ from the airframe's `yaw_trim` while the vehicle is lifting
/// off, the ground still holding it: measured 0 with the hold, against 0.017–0.58 with the
/// heading loop pushing a leg's turn into the ground (racer to Alia 250).
const LIFTING_YAW_MOMENT: f32 = 0.005;

/// The last tick's ground reading and yaw moment.
#[derive(Clone, Default)]
struct Watch {
    landed: Rc<Cell<Option<bool>>>,
    yaw_moment: Rc<Cell<f32>>,
}

impl TelemetryPublisher for Watch {
    fn publish(&mut self, record: &TelemetryRecord) {
        self.landed.set(record.landed);
        self.yaw_moment.set(record.control.moments.z);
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
    /// Largest yaw moment off the airframe's yaw trim while lifting off.
    lifting_yaw_moment: f32,
    /// Largest heading setpoint off the vehicle's heading while lifting off, in degrees.
    lifting_heading_off_deg: f32,
    /// How far the heading is off the leg's bearing at the end, in degrees.
    final_heading_off_deg: f32,
}

/// Flies `airframe` from `rest` on `takeoff` for `seconds`.
fn lift_off(airframe: Airframe, rest: Rest, takeoff: Takeoff, seconds: f32) -> Liftoff {
    let weight_n = airframe.model.mass_kg * GRAVITY;
    // A center of mass forward of the thrust center pitches the nose down (FRD pitch moment
    // negative), one to the right rolls right (positive).
    let moment_nm = Vec3::new(rest.cg_mm.y, -rest.cg_mm.x, 0.0) * 1e-3 * weight_n;
    let vehicle = SimCopter::new(airframe.model, &airframe.mixer)
        .expect("valid airframe")
        .with_perturbations(Perturbations {
            disturbance_moment_nm: moment_nm,
            ..Default::default()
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
        if let Setpoint::Attitude(setpoint) = flight_loop.setpoint()
            && setpoint.lifting_off
        {
            liftoff.lifting_ticks += 1;
            if airborne {
                liftoff.lifting_airborne_ticks += 1;
            }
            let off_deg = wrap_angle(setpoint.heading_rad - state.heading_rad)
                .abs()
                .to_degrees();
            liftoff.lifting_heading_off_deg = liftoff.lifting_heading_off_deg.max(off_deg);
            let yaw_off = (watch.yaw_moment.get() - yaw_trim).abs();
            liftoff.lifting_yaw_moment = liftoff.lifting_yaw_moment.max(yaw_off);
        }
        let off_the_ground = state.position_m.z > OFF_THE_GROUND_M;
        if off_the_ground && airborne_s.is_none_or(|airborne_s| t <= airborne_s + 2.0) {
            liftoff.peak_tilt_deg = liftoff.peak_tilt_deg.max(tilt_deg(state));
        }
        if liftoff.one_meter_s.is_none() && state.position_m.z > 1.0 {
            liftoff.one_meter_s = Some(t);
        }
        liftoff.final_heading_off_deg = heading_error_deg(state.heading_rad, bearing_rad);
    });
    liftoff
}

/// Every copter, from rest with its center of mass off the thrust center (up to 20 mm; the
/// RealFlight Quail X4's hover trims about 8 mm's moment, its rear motors 0.032 above the front)
/// or on a slope, lifts off marked
/// lifting off until it reads airborne and never after, then flies: within
/// [`LIFTOFF_TILT_DEG`] of level, and 1 m up within [`ONE_METER_S`] on a waypoint
/// (#985). A slow climb holds the mark until the vehicle rises the ground margin.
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
    ];
    for (case, airframe, rest, takeoff) in rows {
        let liftoff = lift_off(airframe, rest, takeoff, 6.0);
        check!(liftoff.lifting_ticks > 0, "{case}: {liftoff:?}");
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
/// keeps to its own heading, so the heading loop pushes no yaw against the ground
/// (within [`LIFTING_YAW_MOMENT`] of the yaw trim), and turns to the leg once airborne, as
/// ArduCopter's takeoff commands no heading rate while landed (`_AutoTakeoff::run`, #985).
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
    for (case, airframe) in rows {
        let liftoff = lift_off(airframe, LEVEL, Takeoff::Waypoint { east_m: 30.0 }, 8.0);
        check!(liftoff.lifting_ticks > 0, "{case}: {liftoff:?}");
        check!(
            liftoff.lifting_heading_off_deg < 1e-3,
            "{case}: {liftoff:?}"
        );
        check!(
            liftoff.lifting_yaw_moment < LIFTING_YAW_MOMENT,
            "{case}: {liftoff:?}"
        );
        check!(
            liftoff.final_heading_off_deg < FACING_DEG,
            "{case}: {liftoff:?}"
        );
    }
}
