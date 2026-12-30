//! Guidance reads a vehicle landed on the ground and not in the air, whatever its height
//! against the height it armed at: a wrong reading in the air idles the motors (#1067, #718), and
//! a missed one on the ground holds it there at hover thrust.

mod common;

use std::time::Duration;

use assert2::check;
use lapwing::commanders::{FailsafeCommander, FailsafeConfig, HoldCommander};
use lapwing::estimation::Estimator;
use lapwing::estimation::complementary::ComplementaryFilter;
use lapwing::estimation::fusion_nav::FusionNav;
use lapwing::estimation::synthetic::{SensorModel, SensorModelConfig};
use lapwing::guidance::copter::{CopterGuidance, CopterGuidanceConfig};
use lapwing::guidance::vtol::{QuadPlaneGuidance, TailsitterGuidance};
use lapwing::mixers::TableMixer;
use lapwing::stabilizers::copter::CopterStabilizer;
use lapwing::stabilizers::vtol::{QuadPlaneStabilizer, TailsitterStabilizer};
use lapwing::{
    Actuator, ActuatorCommand, AltitudeHoldCommand, AttitudeCommand, Command, Commander,
    ControlInput, FlightLoop, FlyOn, Guidance, LandCommand, Mixer, Sensed, Stabilizer, StateSource,
    Vec2, Vec3, VehicleState, WaypointCommand,
};
use lapwing_sim::airframes::{self, Airframe, QuadPlaneAirframe, TailsitterAirframe};
use lapwing_sim::{Gust, SimQuadPlane, SimTailsitter, Start, Wind};

use common::transition::{Forward, SINK_AT_S, descending_leg};
use common::valley::{ChopsThrottle, HeardUntil, OverValley};
use common::{Plant, TICK};

/// Longest a vehicle in the air may idle on a wrong ground reading, in s: how long PX4's land
/// detector takes to read a free fall (`MulticopterLandDetector`'s free-fall hysteresis).
/// Measured 0.12 s at most with the link lost, and 0.14 s off a ledge.
const IDLE_IN_THE_AIR_S: f32 = 0.3;

/// The copters flown.
fn copters() -> [(&'static str, Airframe); 4] {
    [
        ("quad_x", airframes::quad_x()),
        ("heavy_quad", airframes::heavy_quad()),
        ("quail_x4", airframes::quail_x4()),
        ("quadcopter_x", airframes::quadcopter_x()),
    ]
}

fn waypoint(altitude_m: f32) -> ControlInput {
    ControlInput::Waypoint(WaypointCommand {
        altitude_m,
        ..Default::default()
    })
}

fn hold() -> ControlInput {
    ControlInput::AltitudeHold(AltitudeHoldCommand::default())
}

fn land() -> ControlInput {
    ControlInput::Land(LandCommand {
        position_m: Vec2::zeros(),
    })
}

/// Air rising at up to `up_mps` for 20 s from `start_s`, over `headwind_mps` from the north.
fn rising_air(headwind_mps: f32, start_s: f32, up_mps: f32) -> Wind {
    Wind {
        steady_mps: Vec3::new(-headwind_mps, 0.0, 0.0),
        gust: Some(Gust {
            start_s,
            duration_s: 20.0,
            peak_mps: Vec3::new(0.0, 0.0, up_mps),
        }),
    }
}

/// What a vehicle whose link was lost in the air flew after the hold took over.
#[derive(Debug)]
struct Held {
    /// Longest unbroken time the setpoint idled, in s.
    idle_s: f32,
    /// Longest unbroken time guidance read it landed, in s.
    landed_s: f32,
    stayed_armed: bool,
    /// The lowest true height, in m.
    lowest_m: f32,
}

/// Flies `commander`, last heard at `lost_s`, over a valley, and for `fly_s` after the hold takes
/// over.
fn lose_the_link<C: Commander, V, G: Guidance, S: Stabilizer, M: Mixer>(
    commander: C,
    lost_s: f32,
    fly_s: f32,
    vehicle: OverValley<V>,
    guidance: G,
    stabilizer: S,
    mixer: M,
) -> Held
where
    V: StateSource + Actuator,
{
    let failsafe = FailsafeConfig::default();
    let link = HeardUntil::new(commander, lost_s);
    let commander =
        FailsafeCommander::new(link, HoldCommander::default(), failsafe).expect("valid config");
    let mut flight_loop = FlightLoop::new(commander, vehicle, guidance, stabilizer, mixer, ());
    flight_loop.prime();
    let held_s = lost_s + failsafe.timeout_s;
    let (mut idle_s, mut landed_s) = (0.0, 0.0);
    let mut held = Held {
        idle_s: 0.0,
        landed_s: 0.0,
        stayed_armed: true,
        lowest_m: f32::INFINITY,
    };
    for tick in 1..=common::ticks(held_s + fly_s) {
        flight_loop.step(TICK);
        if common::seconds(tick) <= held_s {
            continue;
        }
        idle_s = if flight_loop.setpoint().idle() {
            idle_s + TICK.as_secs_f32()
        } else {
            0.0
        };
        landed_s = if flight_loop.guidance().landed() == Some(true) {
            landed_s + TICK.as_secs_f32()
        } else {
            0.0
        };
        held.idle_s = held.idle_s.max(idle_s);
        held.landed_s = held.landed_s.max(landed_s);
        held.stayed_armed &= flight_loop.armed();
        held.lowest_m = held.lowest_m.min(flight_loop.vehicle().truth_m());
    }
    held
}

/// A copter whose throttle was chopped in the air, at the height it armed at and 20 m below,
/// flies again as soon as the hold takes over, however it falls: it idles, and guidance reads it
/// landed, no longer than [`IDLE_IN_THE_AIR_S`] (#1067).
#[test]
fn a_copter_below_its_arming_height_flies_when_the_hold_takes_over() {
    const LOST_S: f32 = 50.0;
    for (name, airframe) in copters() {
        for reported_m in [0.0, -20.0] {
            for chop_s in [0.5, 3.0] {
                for up_mps in [0.0, 6.0] {
                    let row = format!(
                        "{name}, {reported_m} m, chopped {chop_s} s before, updraft {up_mps} m/s"
                    );
                    let mut plant =
                        Plant::in_wind(airframe, rising_air(0.0, LOST_S - 10.0, up_mps));
                    plant.perturbations.motor_thrust_scale = [0.8; 8];
                    // Half a meter over the height it falls through, a lifted-off hover.
                    let hover = waypoint(reported_m + 0.5);
                    let held = lose_the_link(
                        ChopsThrottle::new(hover, LOST_S - chop_s),
                        LOST_S,
                        9.0,
                        OverValley::new(plant.vehicle(), 150.0 - reported_m, 5.0, 35.0),
                        CopterGuidance::new(airframe.guidance),
                        CopterStabilizer::new(airframe.stabilizer),
                        airframe.mixer,
                    );
                    check!(held.idle_s <= IDLE_IN_THE_AIR_S, "{row}: {held:?}");
                    check!(held.landed_s <= IDLE_IN_THE_AIR_S, "{row}: {held:?}");
                    check!(held.stayed_armed, "{row}: {held:?}");
                    check!(held.lowest_m > 10.0, "{row}: in the air: {held:?}");
                }
            }
        }
    }
}

/// When a VTOL's link is lost in cruise, in s.
const VTOL_LOST_S: f32 = 60.0;

/// A VTOL's vehicle over a valley 100 m deep that it meets once it cruises.
fn over_a_deep_valley<V>(vehicle: V) -> OverValley<V> {
    OverValley::new(vehicle, 100.0, SINK_AT_S + 5.0, 20.0)
}

fn lose_a_quadplane(airframe: QuadPlaneAirframe, cruise: Forward, wind: Wind) -> Held {
    let vehicle = SimQuadPlane::new(airframe.model, &airframe.mixer).expect("valid airframe");
    lose_the_link(
        cruise,
        VTOL_LOST_S,
        25.0,
        over_a_deep_valley(vehicle.with_wind(wind)),
        QuadPlaneGuidance::new(airframe.guidance),
        QuadPlaneStabilizer::new(airframe.stabilizer),
        airframe.mixer,
    )
}

fn lose_a_tailsitter(airframe: TailsitterAirframe, cruise: Forward, wind: Wind) -> Held {
    let vehicle = SimTailsitter::new(airframe.model, &airframe.mixer).expect("valid airframe");
    lose_the_link(
        cruise,
        VTOL_LOST_S,
        25.0,
        over_a_deep_valley(vehicle.with_wind(wind)),
        TailsitterGuidance::new(airframe.guidance),
        TailsitterStabilizer::new(airframe.stabilizer),
        airframe.mixer,
    )
}

/// A VTOL whose link is lost in cruise, at the height it armed at and 20 m below, hands over to
/// its rotors flying: they never idle, in calm and in rising air, where its wing holds it level
/// and no sink would show it in the air (#1067).
#[test]
fn a_vtol_below_its_arming_height_hands_over_to_flying_rotors() {
    for to_m in [0.0, -20.0] {
        for (headwind_mps, up_mps) in [(0.0, 0.0), (0.0, 2.0), (5.0, 2.0)] {
            let wind = rising_air(headwind_mps, VTOL_LOST_S - 4.0, up_mps);
            let cruise = |trim_mps: f32| descending_leg(60.0, to_m, trim_mps);
            let (quadplane, tailsitter, explora) = (
                airframes::quadplane(),
                airframes::tailsitter(),
                airframes::explora(),
            );
            let plane = |airframe: &TailsitterAirframe| airframe.stabilizer.plane.trim_airspeed_mps;
            let flown = [
                (
                    "quadplane",
                    lose_a_quadplane(
                        quadplane,
                        cruise(quadplane.stabilizer.plane.trim_airspeed_mps),
                        wind,
                    ),
                ),
                (
                    "tailsitter",
                    lose_a_tailsitter(tailsitter, cruise(plane(&tailsitter)), wind),
                ),
                (
                    "explora",
                    lose_a_tailsitter(explora, cruise(plane(&explora)), wind),
                ),
            ];
            for (name, held) in flown {
                let row = format!("{name}, {to_m} m, {headwind_mps} m/s ahead, {up_mps} m/s up");
                check!(held.idle_s == 0.0, "{row}: {held:?}");
                check!(held.landed_s == 0.0, "{row}: {held:?}");
                check!(held.stayed_armed, "{row}: {held:?}");
                check!(held.lowest_m > 10.0, "{row}: in the air: {held:?}");
            }
        }
    }
}

/// Arms at `arm_s` and flies `input`.
struct Flies {
    arm_s: f32,
    input: ControlInput,
    elapsed_s: f32,
}

impl Flies {
    fn from(arm_s: f32, input: ControlInput) -> Self {
        Self {
            arm_s,
            input,
            elapsed_s: 0.0,
        }
    }
}

impl Commander for Flies {
    fn next_command(&mut self, dt: f32, _state: &VehicleState) -> Command {
        self.elapsed_s += dt;
        Command::new(self.elapsed_s >= self.arm_s, self.input)
    }
}

/// `inner` held still where it starts until `until_s`, as by a ledge it then slides off.
struct OnALedge<V> {
    inner: V,
    until_s: f32,
    elapsed_s: f32,
}

impl<V: StateSource> StateSource for OnALedge<V> {
    fn state(&mut self, dt: Duration) -> VehicleState {
        self.elapsed_s += dt.as_secs_f32();
        let held = self.elapsed_s < self.until_s;
        self.inner.state(if held { Duration::ZERO } else { dt })
    }
}

impl<V: Actuator> Actuator for OnALedge<V> {
    fn actuate(&mut self, command: &ActuatorCommand) {
        self.inner.actuate(command);
    }
}

/// A landed copter that falls off a 3 m ledge spools its motors up within
/// [`IDLE_IN_THE_AIR_S`], and holds or lands from there, though nothing asks it up (#718).
#[test]
fn a_landed_copter_that_falls_off_a_ledge_flies() {
    const LEDGE_M: f32 = 3.0;
    const FALLS_S: f32 = 5.0;
    for (name, airframe) in copters() {
        // (flight, input, the lowest it may be 3 s later in m, its slowest vertical speed then):
        // measured 2.4 m at lowest holding, and landing 1.1 m at 0.7 m/s, the land speed.
        let flights = [
            ("altitude hold", hold(), 2.0, -0.1),
            ("waypoint", waypoint(LEDGE_M), 2.0, -0.1),
            ("land", land(), 0.5, -1.0),
        ];
        for (flight, input, lowest_m, slowest_mps) in flights {
            let row = format!("{name}, {flight}");
            let ledge = OnALedge {
                inner: Plant::clean(airframe)
                    .vehicle()
                    .with_start(Start::level(LEDGE_M, 0.0, 0.0)),
                until_s: FALLS_S,
                elapsed_s: 0.0,
            };
            let mut flight_loop = FlightLoop::new(
                Flies::from(1.0, input),
                ledge,
                CopterGuidance::new(airframe.guidance),
                CopterStabilizer::new(airframe.stabilizer),
                airframe.mixer,
                (),
            );
            flight_loop.prime();
            for _ in 1..common::ticks(FALLS_S) {
                flight_loop.step(TICK);
            }
            check!(flight_loop.setpoint().idle(), "{row}: idles on the ledge");
            let mut idle_s = 0.0;
            for _ in 0..common::ticks(3.0) {
                flight_loop.step(TICK);
                if flight_loop.setpoint().idle() {
                    idle_s += TICK.as_secs_f32();
                }
            }
            let state = flight_loop.state();
            check!(
                idle_s > 0.0 && idle_s <= IDLE_IN_THE_AIR_S,
                "{row}: {idle_s} s"
            );
            check!(state.position_m.z > lowest_m, "{row}: {state:?}");
            check!(state.velocity_mps.z > slowest_mps, "{row}: {state:?}");
        }
    }
}

/// Climbs, lands at `LAND_S` and stays armed, then from `AGAIN_S` idles the throttle for 2 s,
/// disarmed or not, and holds altitude.
struct LandsAndHolds {
    disarms: bool,
    elapsed_s: f32,
}

impl LandsAndHolds {
    const LAND_S: f32 = 25.0;
    const AGAIN_S: f32 = 50.0;
    const HOLD_S: f32 = Self::AGAIN_S + 2.0;
}

impl Commander for LandsAndHolds {
    fn next_command(&mut self, dt: f32, state: &VehicleState) -> Command {
        self.elapsed_s += dt;
        let t = self.elapsed_s;
        let between = (Self::AGAIN_S..Self::HOLD_S).contains(&t);
        let input = if t < Self::LAND_S {
            // Over the ground rising or falling under it.
            waypoint(5.0_f32.max(state.position_m.z.min(25.0)))
        } else if t < Self::AGAIN_S {
            land()
        } else if between {
            ControlInput::Attitude(AttitudeCommand::default())
        } else {
            hold()
        };
        Command::new(t >= 1.0 && !(between && self.disarms), input)
    }
}

/// A copter landed above or below where it armed reads landed there and idles; so it does
/// entering altitude hold again from an idle throttle, and armed again after a disarm (#1067).
#[test]
fn a_copter_landed_off_its_arming_height_idles_there() {
    let airframe = airframes::quad_x();
    for ground_m in [-5.0, 0.0, 2.0, 5.0, 20.0] {
        for disarms in [false, true] {
            let row = format!("landed at {ground_m} m, disarmed between: {disarms}");
            let commander = LandsAndHolds {
                disarms,
                elapsed_s: 0.0,
            };
            // The ground rises under the vehicle as it hovers.
            let vehicle = OverValley::new(Plant::clean(airframe).vehicle(), -ground_m, 8.0, 12.0);
            let mut flight_loop = FlightLoop::new(
                commander,
                vehicle,
                CopterGuidance::new(airframe.guidance),
                CopterStabilizer::new(airframe.stabilizer),
                airframe.mixer,
                (),
            );
            flight_loop.prime();
            let mut landed_first = false;
            let mut idled = true;
            for tick in 1..=common::ticks(LandsAndHolds::HOLD_S + 5.0) {
                flight_loop.step(TICK);
                let t = common::seconds(tick);
                if t < LandsAndHolds::AGAIN_S - 0.1 {
                    landed_first = flight_loop.guidance().landed() == Some(true);
                }
                if t > LandsAndHolds::HOLD_S + 0.1 {
                    idled &= flight_loop.guidance().landed() == Some(true)
                        && flight_loop.setpoint().idle();
                }
            }
            check!(landed_first, "{row}");
            check!(idled, "{row}: holding on the ground");
            check!(flight_loop.vehicle().truth_m() < 0.05, "{row}");
        }
    }
}

/// Arms at 1.5 s and flies `program`'s input for the time since the start, in s.
struct Flown<F> {
    program: F,
    elapsed_s: f32,
}

impl<F: FnMut(f32) -> ControlInput> Commander for Flown<F> {
    fn next_command(&mut self, dt: f32, _state: &VehicleState) -> Command {
        self.elapsed_s += dt;
        Command::new(self.elapsed_s >= 1.5, (self.program)(self.elapsed_s))
    }
}

/// Flies `program` for `fly_s`, calling `each` after every tick with the time in s, the true
/// height in m, and whether the setpoint idles.
fn fly<V, G: Guidance, S: Stabilizer, M: Mixer>(
    program: impl FnMut(f32) -> ControlInput,
    vehicle: OverValley<V>,
    (guidance, stabilizer, mixer): (G, S, M),
    fly_s: f32,
    mut each: impl FnMut(f32, f32, bool),
) where
    V: StateSource + Actuator,
{
    let commander = Flown {
        program,
        elapsed_s: 0.0,
    };
    let mut flight_loop = FlightLoop::new(commander, vehicle, guidance, stabilizer, mixer, ());
    flight_loop.prime();
    for tick in 1..=common::ticks(fly_s) {
        flight_loop.step(TICK);
        let height_m = flight_loop.vehicle().truth_m();
        each(
            common::seconds(tick),
            height_m,
            flight_loop.setpoint().idle(),
        );
    }
}

/// `airframe`'s guidance, stabilizer, and mixer.
fn copter_parts(airframe: &Airframe) -> (CopterGuidance, CopterStabilizer, TableMixer<4>) {
    (
        CopterGuidance::new(airframe.guidance),
        CopterStabilizer::new(airframe.stabilizer),
        airframe.mixer,
    )
}

/// Holds 60 m, steps up 5 m at 60 s, and back down at 80 s.
fn steps_down_to_60_m(t_s: f32) -> ControlInput {
    let up = (60.0..80.0).contains(&t_s);
    waypoint(if up { 65.0 } else { 60.0 })
}

/// A wind that builds from 40 s to `peak_mps` (north, east, up) at 95 s and is gone at 150 s.
fn slow_gust(peak_mps: Vec3) -> Wind {
    Wind {
        steady_mps: Vec3::zeros(),
        gust: Some(Gust {
            start_s: 40.0,
            duration_s: 110.0,
            peak_mps,
        }),
    }
}

/// Flies the step down to 60 m, returning how long the setpoint idled once up there, in s, and
/// the highest the vehicle floated over the waypoint once back at it, in m.
fn hold_in_lift<V, G: Guidance, S: Stabilizer, M: Mixer>(vehicle: V, parts: (G, S, M)) -> (f32, f32)
where
    V: StateSource + Actuator,
{
    let (mut idle_s, mut highest_m) = (0.0, 0.0_f32);
    let vehicle = OverValley::new(vehicle, 0.0, 0.0, 1.0);
    fly(
        steps_down_to_60_m,
        vehicle,
        parts,
        160.0,
        |t_s, height_m, idle| {
            if t_s > 30.0 && idle {
                idle_s += TICK.as_secs_f32();
            }
            if t_s > 90.0 {
                highest_m = highest_m.max(height_m - 60.0);
            }
        },
    );
    (idle_s, highest_m)
}

/// Holding a waypoint it stepped down to, a vehicle that lift floats past the ground margin over
/// it never idles: X-Plane's Alia did, 23 times in one flight, and fell 0.65 to 1.4 m each time
/// (#1088).
#[test]
fn a_waypoint_hold_in_lift_never_idles_in_the_air() {
    // The Alia on core's altitude gains, whose hold gives way to the lift of its wing.
    let mut alia = airframes::alia250();
    alia.guidance.hover.altitude.gains = CopterGuidanceConfig::default().altitude.gains;
    let vehicle = SimQuadPlane::new(alia.model, &alia.mixer)
        .expect("valid airframe")
        .with_wind(slow_gust(Vec3::new(-25.0, 0.0, 0.0)));
    let parts = (
        QuadPlaneGuidance::new(alia.guidance),
        QuadPlaneStabilizer::new(alia.stabilizer),
        alia.mixer,
    );
    let alia_held = hold_in_lift(vehicle, parts);

    // A copter with three times its drag, in air rising at 8 m/s.
    let mut quad_x = airframes::quad_x();
    quad_x.model.drag_n_per_mps *= 3.0;
    let plant = Plant::in_wind(quad_x, slow_gust(Vec3::new(0.0, 0.0, 8.0)));
    let quad_x_held = hold_in_lift(plant.vehicle(), copter_parts(&quad_x));

    for (name, (idle_s, highest_m)) in [("alia250", alia_held), ("quad_x", quad_x_held)] {
        check!(idle_s == 0.0, "{name}");
        // Past the ground margin, 0.25 m, or the hold couldn't have read a touchdown.
        check!(highest_m > 0.25, "{name}: {highest_m} m");
    }
}

/// A waypoint at the height it took off from, over ground lower than that, doesn't idle a vehicle
/// that rising air holds up there.
#[test]
#[ignore = "guidance lands on a waypoint at the known ground's height, and lift reads as that ground (#1091)"]
fn a_waypoint_at_takeoff_height_over_lower_ground_never_idles_in_the_air() {
    let mut airframe = airframes::quad_x();
    airframe.model.drag_n_per_mps *= 3.0;
    for lower_m in [1.0, 30.0] {
        for up_mps in [5.0, 8.0, 11.0] {
            let wind = Wind {
                steady_mps: Vec3::zeros(),
                gust: Some(Gust {
                    start_s: 60.0,
                    duration_s: 60.0,
                    peak_mps: Vec3::new(0.0, 0.0, up_mps),
                }),
            };
            let vehicle = Plant::in_wind(airframe, wind).vehicle();
            let mut idle_s = 0.0;
            fly(
                |t_s| waypoint(if t_s < 25.0 { 5.0 } else { 0.0 }),
                OverValley::new(vehicle, lower_m, 12.0, 8.0),
                copter_parts(&airframe),
                160.0,
                |t_s, height_m, idle| {
                    if t_s > 25.0 && height_m > 0.05 && idle {
                        idle_s += TICK.as_secs_f32();
                    }
                },
            );
            check!(idle_s == 0.0, "{lower_m} m lower, {up_mps} m/s up");
        }
    }
}

/// Seconds from first touching the ground to idling there, if it does.
#[derive(Debug, Default)]
struct Touchdown {
    touched_s: Option<f32>,
    idle_s: Option<f32>,
}

impl Touchdown {
    fn see(&mut self, t_s: f32, height_m: f32, idle: bool) {
        if height_m < 0.005 {
            self.touched_s.get_or_insert(t_s);
        }
        if idle {
            self.idle_s.get_or_insert(t_s);
        }
    }

    fn idles_after_s(&self) -> Option<f32> {
        Some(self.idle_s? - self.touched_s?)
    }
}

/// Landing on a waypoint at its takeoff height, a copter idles once the target has run the ground
/// margin (0.25 m) below it at the land speed and the 1 s hold is up, though a fast land has the
/// target at its aim by then (#1088).
#[test]
fn a_waypoint_landing_idles_whether_or_not_its_target_has_arrived() {
    // Past the run and the hold, in s: the vehicle settling still. Measured 0.02 s at most.
    const SETTLES_WITHIN_S: f32 = 0.2;
    for land_speed_mps in [0.21, 0.3, 0.7] {
        for gain in [1.0, 4.0] {
            let mut airframe = airframes::quad_x();
            airframe.guidance.land_speed_mps = land_speed_mps;
            let gains = &mut airframe.guidance.altitude.gains;
            (gains.p, gains.i, gains.d) = (gains.p * gain, gains.i * gain, gains.d * gain);
            let vehicle = OverValley::new(Plant::clean(airframe).vehicle(), 0.0, 0.0, 1.0);
            let mut touchdown = Touchdown::default();
            fly(
                |t_s| waypoint(if t_s < 25.0 { 3.0 } else { 0.0 }),
                vehicle,
                copter_parts(&airframe),
                70.0,
                |t_s, height_m, idle| {
                    if t_s > 26.0 {
                        touchdown.see(t_s, height_m, idle);
                    }
                },
            );
            let row = format!("{land_speed_mps} m/s, gains x{gain}: {touchdown:?}");
            let within_s = 0.25 / land_speed_mps + 1.0 + SETTLES_WITHIN_S;
            check!(
                touchdown.idles_after_s().is_some_and(|s| s < within_s),
                "{row}"
            );
        }
    }
}

/// A limit of telling a floated hold from the ground by its target's descent (#1088): a waypoint
/// lowered 0.1 m once a second onto ground the vehicle hasn't stood on stops its target between
/// steps, before the 1 s hold is up, so the vehicle stands there flying until the waypoint is
/// further under it than the altitude leash (1 m), and the target sinks without a stop. A land
/// idles it.
#[test]
fn a_waypoint_stepped_down_onto_unknown_ground_flies_on_until_past_the_leash_or_a_land() {
    const GROUND_M: f32 = 5.0;
    const LANDS_S: f32 = 80.0;
    let airframe = airframes::quad_x();
    // (how far under the ground the waypoint ends, m; idles there)
    for (deep_m, idles) in [(0.3, false), (1.0, false), (2.0, true)] {
        // The ground rises 5 m under the vehicle, and the waypoint starts 0.5 m over it.
        let program = |t_s: f32| {
            let lowered_m = (0.1 * (t_s - 25.0).floor()).clamp(0.0, 0.5 + deep_m);
            if t_s < LANDS_S {
                waypoint(GROUND_M + 0.5 - lowered_m)
            } else {
                land()
            }
        };
        let mut touchdown = Touchdown::default();
        let mut landed_s = None;
        fly(
            program,
            OverValley::new(Plant::clean(airframe).vehicle(), -GROUND_M, 12.0, 8.0),
            copter_parts(&airframe),
            LANDS_S + 5.0,
            |t_s, height_m, idle| {
                if t_s > 25.0 && t_s < LANDS_S {
                    touchdown.see(t_s, height_m, idle);
                } else if t_s > LANDS_S && idle {
                    landed_s.get_or_insert(t_s - LANDS_S);
                }
            },
        );
        let row = format!("{deep_m} m under: {touchdown:?}, a land after {landed_s:?}");
        check!(touchdown.touched_s.is_some(), "{row}");
        check!(touchdown.idle_s.is_some() == idles, "{row}");
        // The 1 s hold and a margin. Measured 1.03 s at most.
        check!(landed_s.is_some_and(|s| s < 1.5), "{row}");
    }
}

/// Whether `quad_x`, armed at 20 s under a waypoint below the ground, idles without a break to
/// 50 s on `estimator`'s estimate from default sensors, its barometer stepping `step_m` down at
/// 30 s.
fn idles_at_rest<E: Estimator>(estimator: E, seed: u64, step_m: f32) -> bool {
    let airframe = airframes::quad_x();
    let sensors = SensorModelConfig {
        seed,
        ..Default::default()
    };
    // The estimator's barometer reads the reported height; its accelerometer feels no step.
    let vehicle = OverValley::new(Plant::clean(airframe).vehicle(), step_m, 30.0, 0.02);
    let mut flight_loop = FlightLoop::new(
        Flies::from(20.0, waypoint(-5.0)),
        Sensed::new(
            vehicle,
            SensorModel::new(sensors),
            estimator,
            FlyOn::Estimate,
        ),
        CopterGuidance::new(airframe.guidance),
        CopterStabilizer::new(airframe.stabilizer),
        airframe.mixer,
        (),
    );
    flight_loop.prime();
    let mut idled = true;
    for tick in 1..=common::ticks(50.0) {
        flight_loop.step(TICK);
        idled &= common::seconds(tick) < 20.5 || flight_loop.setpoint().idle();
    }
    idled
}

/// The estimate's noise at rest, and a barometer that steps 1 m down, don't read as a sink: the
/// copter stays idle on the ground.
#[test]
fn an_estimates_noise_keeps_a_copter_idle_on_the_ground() {
    for seed in 0..5 {
        for step_m in [0.0, 1.0] {
            let row = format!("seed {seed}, step {step_m} m");
            check!(idles_at_rest(FusionNav::default(), seed, step_m), "{row}");
            check!(
                idles_at_rest(ComplementaryFilter::default(), seed, step_m),
                "{row}"
            );
        }
    }
}

/// Disarmed for a moment in the air and armed again, a copter flying to a waypoint goes back to
/// its height: it doesn't take the height it armed at for ground to land on.
#[test]
fn a_copter_armed_again_in_the_air_goes_back_to_its_waypoint() {
    const WAYPOINT_M: f32 = 20.0;
    const OFF_AT_S: f32 = 30.0;
    /// `quad_x` flying to the waypoint, disarmed for `off_s` at [`OFF_AT_S`].
    struct DisarmsInTheAir {
        off_s: f32,
        elapsed_s: f32,
    }
    impl Commander for DisarmsInTheAir {
        fn next_command(&mut self, dt: f32, _state: &VehicleState) -> Command {
            self.elapsed_s += dt;
            let off = (OFF_AT_S..OFF_AT_S + self.off_s).contains(&self.elapsed_s);
            Command::new(self.elapsed_s >= 1.0 && !off, waypoint(WAYPOINT_M))
        }
    }
    let airframe = airframes::quad_x();
    for off_s in [0.02, 0.1, 0.3] {
        let mut flight_loop = FlightLoop::new(
            DisarmsInTheAir {
                off_s,
                elapsed_s: 0.0,
            },
            Plant::clean(airframe).vehicle(),
            CopterGuidance::new(airframe.guidance),
            CopterStabilizer::new(airframe.stabilizer),
            airframe.mixer,
            (),
        );
        flight_loop.prime();
        for _ in 0..common::ticks(60.0) {
            flight_loop.step(TICK);
        }
        let off_m = flight_loop.state().position_m.z - WAYPOINT_M;
        check!(
            off_m.abs() < common::CALM_ALTITUDE_M,
            "off {off_s} s: {off_m} m"
        );
    }
}
