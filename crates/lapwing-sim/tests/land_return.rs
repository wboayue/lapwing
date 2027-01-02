//! A quadplane told to land in cruise, or that loses its link there, comes back to the land point
//! at a limited speed and lands upright (#1087). Its back transition carries it hundreds of meters
//! past the point, and a land's own way back has no speed limit: tail first, that flipped it.

mod common;

use std::cell::Cell;
use std::rc::Rc;
use std::time::Duration;

use assert2::check;
use lapwing::commanders::{
    CrashCheckConfig, CrashDisarm, EstimatorFailsafe, EstimatorFailsafeConfig, FailsafeCommander,
    FailsafeConfig, HoldCommander, LinkedCommander,
};
use lapwing::estimation::fusion_nav::FusionNav;
use lapwing::estimation::synthetic::{
    GnssFault, GnssFaultKind, GnssFaults, GnssModelConfig, SensorModel, SensorModelConfig,
};
use lapwing::guidance::vtol::QuadPlaneGuidance;
use lapwing::mixers::TableMixer;
use lapwing::stabilizers::vtol::QuadPlaneStabilizer;
use lapwing::{
    Actuator, ActuatorCommand, Command, Commander, ControlInput, FailsafeState, FlightLoop,
    FlightMode, FlightRegime, FlyOn, Guidance, LandCommand, Sensed, StateSource, Vec2, Vec3,
    VehicleState, WaypointCommand,
};
use lapwing_sim::airframes::{self, QuadPlaneAirframe};
use lapwing_sim::{Gust, SimQuadPlane, Wind};

use common::transition::{Forward, descending_leg};
use common::valley::OverValley;
use common::{ARM_AFTER_POSITION_S, PositionedClock, TICK};

/// How long after arming the land is told, or the link lost, in s: in cruise at the asked speed.
/// The sim's Alia enters plane flight about 72 s after arming.
const TOLD_S: f32 = 150.0;

/// The true height under which a vehicle is on the ground, in m.
const DOWN_M: f32 = 0.05;

/// Most tilt of the body's up axis, in degrees: a flip passes 90. A round number over the
/// 28.1 measured, a little past the small quadplane's 27° cap.
const UPRIGHT_DEG: f32 = 35.0;

/// Further than this from its point a land is still on its way back, in m: the way back ends 25 m
/// out (`LANDRET_SPD / GUID_LAT_POS_P`) by the estimate, which was up to 5 m off the truth there.
const ON_ITS_WAY_M: f32 = 35.0;

/// Fastest flown back in still air, in m/s, over the return's 5: measured 6.7.
const BACK_MPS: f32 = 8.0;

/// Fastest sink at touchdown, in m/s: a land's 0.7, measured 0.9 at most on the estimate.
const TOUCHDOWN_MPS: f32 = 1.2;

/// Furthest from its point a land comes down, in m: measured 1 on the true state, and 6.4 on the
/// estimate, whose fixes wander.
const AT_POINT_M: f32 = 10.0;

/// Longest from touchdown to disarming, in s: PX4's `LNDMC_TRIG_TIME` (1 s) and a margin, as
/// `vtol_land` holds a land to. Measured 1.1.
const DISARMED_AFTER_S: f32 = 1.5;

/// The same without an airspeed, where pushes of the lift rotors tell the ground first, as
/// `ground_check` holds a land to.
const PUSHED_DISARMED_AFTER_S: f32 = 5.0;

/// What the estimate is flown on.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Flown {
    /// The simulator's true state.
    Truth,
    /// [`FusionNav`] on sensors with their default noise from this seed, and the airspeed a
    /// sensor would add, noisy ([`PITOT_NOISE_MPS`]) from the land on. With that noise from the
    /// start the sim's Alia sinks to 3 m as it enters plane flight, before any land (#1103).
    Estimate(u64),
    /// The same with no airspeed sensor, which `FusionNav` has none of.
    NoAirspeed(u64),
}

const FLOWN: [Flown; 3] = [Flown::Truth, Flown::Estimate(0), Flown::Estimate(10)];

/// The airspeed sensor's errors, in turn, in m/s: a stress level, not a sensor's own noise. Their
/// 0.40 m/s RMS is about 24 Pa at 50 m/s, where PX4's simulated pitot has 1 Pa
/// (`SensorAirspeedSim`, #1103).
const PITOT_NOISE_MPS: [f32; 4] = [0.5, -0.5, 0.2, -0.3];

/// What the horizontal position reads for a while, in place of what is flown.
#[derive(Clone, Copy, Debug)]
struct BadPosition {
    reads_m: f32,
    /// From and until, in s after [`TOLD_S`].
    from_s: f32,
    until_s: f32,
}

/// The sim vehicle as the loop sees it: over a valley, through the sensors, with the faults of a
/// row.
struct Vehicle {
    inner: Sensed<OverValley<SimQuadPlane>, FusionNav>,
    flown: Flown,
    bad_position: Option<BadPosition>,
    /// Seconds since [`TOLD_S`], below 0 before it, as the [`Link`] counts them.
    told_s: Rc<Cell<f32>>,
    ticks: usize,
}

impl Vehicle {
    fn truth(&self) -> &VehicleState {
        self.inner.truth()
    }

    fn height_m(&self) -> f32 {
        self.inner.vehicle().truth_m()
    }
}

impl StateSource for Vehicle {
    fn state(&mut self, dt: Duration) -> VehicleState {
        let mut state = self.inner.state(dt);
        self.ticks += 1;
        let told = self.told_s.get() >= 0.0;
        let error_mps = match told {
            true => PITOT_NOISE_MPS[self.ticks % PITOT_NOISE_MPS.len()],
            false => 0.0,
        };
        state.airspeed_mps = match self.flown {
            Flown::Truth => state.airspeed_mps,
            Flown::NoAirspeed(_) if told => None,
            _ => self.truth().airspeed_mps.map(|mps| mps + error_mps),
        };
        if let Some(bad) = self.bad_position
            && (bad.from_s..bad.until_s).contains(&self.told_s.get())
        {
            for i in 0..2 {
                state.position_m[i] = bad.reads_m;
            }
        }
        state
    }
}

impl Actuator for Vehicle {
    fn actuate(&mut self, command: &ActuatorCommand) {
        self.inner.actuate(command);
    }
}

/// What the link says at each second after [`TOLD_S`]: `None` for nothing (a lost link).
type Says = fn(told_s: f32, state: &VehicleState, point_m: Vec2) -> Option<Command>;

/// A companion that arms once there is a position, takes off, cruises north, and from
/// [`TOLD_S`] says what `says` does.
struct Link {
    leg: Forward,
    says: Says,
    positioned: PositionedClock,
    /// Seconds since [`TOLD_S`].
    told_s: Rc<Cell<f32>>,
    since_s: f32,
    point_off_m: f32,
    /// `point_off_m` north of where the vehicle was at [`TOLD_S`].
    point_m: Option<Vec2>,
    last: Command,
}

impl Commander for Link {
    fn next_command(&mut self, dt: f32, state: &VehicleState) -> Command {
        if self.positioned.tick(dt, state) < ARM_AFTER_POSITION_S {
            return self.last;
        }
        let told_s = self.told_s.get() + dt;
        self.told_s.set(told_s);
        if told_s < 0.0 {
            self.last = self.leg.next_command(dt, state);
            return self.last;
        }
        let point_m = *self
            .point_m
            .get_or_insert(state.position_m.xy() + Vec2::new(self.point_off_m, 0.0));
        match (self.says)(told_s, state, point_m) {
            Some(command) => {
                self.last = command;
                self.since_s = 0.0;
            }
            None => self.since_s += dt,
        }
        self.last
    }
}

impl LinkedCommander for Link {
    fn since_update_s(&self) -> Option<f32> {
        Some(self.since_s)
    }

    fn sync_arm(&mut self, armed: bool) {
        self.last.arm = armed;
    }

    fn sync_regime(&mut self, _regime: FlightRegime) {}
}

/// The link is lost for good.
fn lost(_: f32, _: &VehicleState, _: Vec2) -> Option<Command> {
    None
}

fn land_at(position_m: Vec2) -> Option<Command> {
    Some(Command::new(
        true,
        ControlInput::Land(LandCommand { position_m }),
    ))
}

/// A land is commanded where the vehicle is.
fn told_to_land(_: f32, _: &VehicleState, point_m: Vec2) -> Option<Command> {
    land_at(point_m)
}

/// The two ways a land starts in cruise.
const BOTH: [(&str, Says); 2] = [("link lost", lost), ("told to land", told_to_land)];

#[derive(Clone, Copy, Debug)]
struct Row {
    flown: Flown,
    mps: f32,
    height_m: f32,
    wind: Wind,
    /// How far the ground falls away (rises, below 0) under it, in m, and from when to when,
    /// in s after arming.
    valley: (f32, f32, f32),
    bad_position: Option<BadPosition>,
    gnss_faults: GnssFaults,
    /// Seconds flown after [`TOLD_S`].
    fly_s: f32,
    /// When the land is told, or the link lost, in s after arming.
    told_at_s: f32,
    /// How far north of the vehicle a commanded land's point is, in m.
    point_off_m: f32,
}

impl Default for Row {
    fn default() -> Self {
        Row {
            flown: Flown::Truth,
            mps: 50.0,
            height_m: 100.0,
            wind: Wind::default(),
            valley: (0.0, 0.0, 1.0),
            bad_position: None,
            gnss_faults: GnssFaults::NONE,
            fly_s: 450.0,
            told_at_s: TOLD_S,
            point_off_m: 0.0,
        }
    }
}

/// How the flight went from [`TOLD_S`] on, by the true state, times counted from there.
#[derive(Clone, Copy, Debug)]
struct Ended {
    /// Speed over the ground when told, in m/s.
    told_mps: f32,
    most_tilt_deg: f32,
    /// Fastest over the ground in copter flight, once under 5 m/s after the back transition.
    fastest_back_mps: f32,
    /// Furthest from the point where it was told, in m.
    furthest_m: f32,
    lowest_first_60_m: f32,
    touched_s: Option<f32>,
    /// Sinking at touchdown, in m/s, and how far from the point, in m.
    touched_mps: f32,
    touched_off_m: f32,
    /// When disarmed, in s, and how high, in m.
    disarm: Option<(f32, f32)>,
    /// How long guidance didn't say that a wing may carry it, under a land in copter flight over
    /// [`ON_ITS_WAY_M`]
    /// from its point and off the ground, in s: a failsafe would read its level flight there as down.
    unflagged_s: f32,
}

type Stack = CrashDisarm<EstimatorFailsafe<FailsafeCommander<Link, HoldCommander>>>;
type Loop = FlightLoop<Stack, Vehicle, QuadPlaneGuidance, QuadPlaneStabilizer, TableMixer<8>, ()>;

/// Flies `row` on `airframe` as a companion example wires it, until it disarms or `row.fly_s` is
/// up, calling `each` with every tick's seconds since [`TOLD_S`].
fn fly(
    airframe: QuadPlaneAirframe,
    row: &Row,
    says: Says,
    mut each: impl FnMut(&mut Loop, f32),
) -> Ended {
    let sim = SimQuadPlane::new(airframe.model, &airframe.mixer)
        .expect("valid airframe")
        .with_wind(row.wind);
    let (depth_m, from_s, to_s) = row.valley;
    let (seed, fly_on) = match row.flown {
        Flown::Truth => (0, FlyOn::Truth),
        Flown::Estimate(seed) | Flown::NoAirspeed(seed) => (seed, FlyOn::Estimate),
    };
    let sensors = SensorModel::new(SensorModelConfig {
        seed,
        gnss: Some(GnssModelConfig {
            faults: row.gnss_faults,
            ..GnssModelConfig::default()
        }),
        ..SensorModelConfig::default()
    });
    let over = OverValley::new(sim, depth_m, from_s, to_s - from_s);
    let told_s = Rc::new(Cell::new(-row.told_at_s));
    let vehicle = Vehicle {
        inner: Sensed::new(over, sensors, FusionNav::default(), fly_on),
        flown: row.flown,
        bad_position: row.bad_position,
        told_s: Rc::clone(&told_s),
        ticks: 0,
    };
    let link = Link {
        leg: descending_leg(row.height_m, row.height_m, row.mps),
        says,
        positioned: PositionedClock::default(),
        told_s: Rc::clone(&told_s),
        since_s: 0.0,
        point_off_m: row.point_off_m,
        point_m: None,
        last: Command::new(false, ControlInput::Waypoint(WaypointCommand::default())),
    };
    let failsafe =
        FailsafeCommander::new(link, HoldCommander::default(), FailsafeConfig::default())
            .expect("valid config");
    let failsafe =
        EstimatorFailsafe::new(failsafe, EstimatorFailsafeConfig::default()).expect("valid config");
    let commander = CrashDisarm::new(failsafe, CrashCheckConfig::default()).expect("valid config");
    let mut flight_loop = FlightLoop::new(
        commander,
        vehicle,
        QuadPlaneGuidance::new(airframe.guidance),
        QuadPlaneStabilizer::new(airframe.stabilizer),
        airframe.mixer,
        (),
    );
    flight_loop.prime();

    let mut ended = Ended {
        told_mps: 0.0,
        most_tilt_deg: 0.0,
        fastest_back_mps: 0.0,
        furthest_m: 0.0,
        lowest_first_60_m: f32::INFINITY,
        touched_s: None,
        touched_mps: 0.0,
        touched_off_m: 0.0,
        disarm: None,
        unflagged_s: 0.0,
    };
    let mut point_m = None;
    let mut slowed = false;
    // A minute for the estimator to settle before the arming.
    for _ in 1..=common::ticks(row.told_at_s + row.fly_s + 60.0) {
        let setpoint = flight_loop.limited_setpoint();
        let wing_may_carry = flight_loop.guidance().wing_may_carry();
        let health = flight_loop.vehicle().inner.health();
        flight_loop
            .commander_mut()
            // A winged vehicle hands over no ground reading (#1069).
            .update(setpoint, None, None, wing_may_carry, health);
        let link = flight_loop.commander_mut().inner().inner().primary();
        let silent = link.since_s > 0.0;
        let landing = !silent
            || flight_loop
                .commander()
                .inner()
                .inner()
                .fallback()
                .is_landing();
        let sinking_mps = -flight_loop.vehicle().truth().velocity_mps.z;
        flight_loop.step(TICK);
        let told_s = told_s.get();
        if told_s < 0.0 {
            continue;
        }
        if told_s > row.fly_s {
            break;
        }
        let height_m = flight_loop.vehicle().height_m();
        let truth = flight_loop.vehicle().truth();
        let mps = truth.velocity_mps.xy().norm();
        let here_m = truth.position_m.xy();
        // A lost link's point is where the hold took over, a timeout after the loss.
        if point_m.is_none() || (silent && told_s <= FailsafeConfig::default().timeout_s) {
            point_m = Some(here_m + Vec2::new(row.point_off_m, 0.0));
        }
        let off_m = (here_m - point_m.unwrap_or(here_m)).norm();
        if ended.told_mps == 0.0 {
            ended.told_mps = mps;
        }
        // From the body's up axis, so an inverted vehicle reads 180.
        let up = truth.attitude * Vec3::z();
        let tilt_deg = up.z.clamp(-1.0, 1.0).acos().to_degrees();
        ended.most_tilt_deg = ended.most_tilt_deg.max(tilt_deg);
        let mode = flight_loop.guidance().flight_mode().expect("reports").mode;
        slowed |= mode == FlightMode::Copter && mps < 5.0;
        if slowed && mode == FlightMode::Copter {
            ended.fastest_back_mps = ended.fastest_back_mps.max(mps);
        }
        ended.furthest_m = ended.furthest_m.max(off_m);
        let on_its_way =
            landing && mode == FlightMode::Copter && off_m > ON_ITS_WAY_M && height_m > 1.0;
        if on_its_way && !flight_loop.guidance().wing_may_carry() {
            ended.unflagged_s += TICK.as_secs_f32();
        }
        if told_s < 60.0 {
            ended.lowest_first_60_m = ended.lowest_first_60_m.min(height_m);
        }
        if height_m < DOWN_M && ended.touched_s.is_none() {
            ended.touched_s = Some(told_s);
            ended.touched_mps = sinking_mps;
            ended.touched_off_m = off_m;
        }
        each(&mut flight_loop, told_s);
        if !flight_loop.armed() {
            ended.disarm = Some((told_s, height_m));
            break;
        }
    }
    ended
}

/// `wind_mps` (north, east), steady.
fn steady(north_mps: f32, east_mps: f32) -> Wind {
    Wind {
        steady_mps: Vec3::new(north_mps, east_mps, 0.0),
        gust: None,
    }
}

/// Wind along the way there (north), holding the vehicle off its way back, that peaks at
/// `peak_mps` and is gone `for_s` after the land is told, or the link lost.
fn holding_off(peak_mps: f32, for_s: f32) -> Wind {
    Wind {
        steady_mps: Vec3::zeros(),
        gust: Some(Gust {
            start_s: TOLD_S,
            duration_s: for_s,
            peak_mps: Vec3::new(peak_mps, 0.0, 0.0),
        }),
    }
}

/// Checks that a flight came down upright, sinking as a land does, and disarmed there and not in
/// the air.
fn check_landed(row: &str, ended: &Ended) {
    check!(ended.most_tilt_deg < UPRIGHT_DEG, "{row}: {ended:?}");
    check!(ended.touched_s.is_some(), "{row}: {ended:?}");
    check!(ended.touched_mps < TOUCHDOWN_MPS, "{row}: {ended:?}");
    check!(
        ended
            .disarm
            .is_some_and(|(_, height_m)| height_m.abs() < DOWN_M),
        "{row}: {ended:?}"
    );
}

/// Checks that a flight [landed](check_landed) at its point and disarmed soon after.
fn check_landed_at_its_point(row: &str, ended: &Ended) {
    check_disarmed_at_its_point(row, ended, DISARMED_AFTER_S);
}

/// Checks that a flight [landed](check_landed) at its point and disarmed within `most_s`.
fn check_disarmed_at_its_point(row: &str, ended: &Ended, most_s: f32) {
    check_landed(row, ended);
    check!(ended.touched_off_m < AT_POINT_M, "{row}: {ended:?}");
    let disarmed_after_s = ended.disarm.zip(ended.touched_s).map(|((s, _), t)| s - t);
    check!(
        disarmed_after_s.is_some_and(|s| s < most_s),
        "{row}: {ended:?}"
    );
}

/// In still air from 45 and 50 m/s. Without the return, the Alia rolls inverted on its way back
/// and hits the ground.
#[test]
fn a_land_begun_in_cruise_comes_back_upright() {
    for flown in FLOWN {
        for mps in [45.0, 50.0] {
            for (how, says) in BOTH {
                let row = Row {
                    flown,
                    mps,
                    ..Row::default()
                };
                let ended = fly(airframes::alia250(), &row, says, |_, _| {});
                let row = format!("{how} at {mps} m/s, {flown:?}");
                // It was carried far past, and came back at its height and slowly.
                check!(ended.furthest_m > 400.0, "{row}: {ended:?}");
                check!(ended.unflagged_s == 0.0, "{row}: {ended:?}");
                check!(ended.lowest_first_60_m > 90.0, "{row}: {ended:?}");
                check!(ended.fastest_back_mps < BACK_MPS, "{row}: {ended:?}");
                check_landed_at_its_point(&row, &ended);
            }
        }
    }
}

/// The small quadplane, at its trim airspeed and the fastest it flies. It comes back upright
/// without the return too.
#[test]
fn a_small_quadplane_told_to_land_in_cruise_comes_back() {
    let airframe = airframes::quadplane();
    let plane = airframe.stabilizer.plane;
    for flown in FLOWN {
        for mps in [plane.trim_airspeed_mps, plane.max_airspeed_mps] {
            for (how, says) in BOTH {
                let row = Row {
                    flown,
                    mps,
                    ..Row::default()
                };
                let ended = fly(airframe, &row, says, |_, _| {});
                let row = format!("{how} at {mps} m/s, {flown:?}");
                check!(ended.fastest_back_mps < BACK_MPS, "{row}: {ended:?}");
                check_landed_at_its_point(&row, &ended);
            }
        }
    }
}

/// In 14 m/s from ahead, behind, and across.
#[test]
fn a_land_begun_in_cruise_comes_back_in_wind() {
    for flown in FLOWN {
        for (north_mps, east_mps) in [(-14.0, 0.0), (14.0, 0.0), (0.0, 14.0)] {
            for (how, says) in BOTH {
                let row = Row {
                    flown,
                    wind: steady(north_mps, east_mps),
                    fly_s: 600.0,
                    ..Row::default()
                };
                let ended = fly(airframes::alia250(), &row, says, |_, _| {});
                let row = format!("{how}, wind {north_mps} north {east_mps} east, {flown:?}");
                check_landed_at_its_point(&row, &ended);
            }
        }
    }
}

/// Told to land in the forward transition, the Alia slows down over the point, through the back
/// transition if it's fast, and is far from it once it has stopped.
#[test]
fn a_land_told_in_the_forward_transition_comes_back_upright() {
    for flown in FLOWN {
        for told_at_s in [55.0, 65.0, 72.0] {
            for (how, says) in BOTH {
                let row = Row {
                    flown,
                    told_at_s,
                    ..Row::default()
                };
                let ended = fly(airframes::alia250(), &row, says, |_, _| {});
                let row = format!("{how} {told_at_s} s after arming, {flown:?}");
                check!(ended.furthest_m > 100.0, "{row}: {ended:?}");
                check!(ended.unflagged_s == 0.0, "{row}: {ended:?}");
                check!(ended.fastest_back_mps < BACK_MPS, "{row}: {ended:?}");
                check_landed_at_its_point(&row, &ended);
            }
        }
    }
}

/// A wind it can't beat carries it off: it gives up, comes down where it is, and disarms.
#[test]
fn a_return_the_wind_holds_off_lands_short_of_the_point() {
    for flown in FLOWN {
        for (how, says) in BOTH {
            let row = Row {
                flown,
                wind: holding_off(60.0, 500.0),
                fly_s: 900.0,
                ..Row::default()
            };
            let ended = fly(airframes::alia250(), &row, says, |_, _| {});
            let row = format!("{how}, {flown:?}");
            // Measured 727 m at least, 1,301 m having been the furthest.
            check!(ended.touched_off_m > 500.0, "{row}: {ended:?}");
            check_landed(&row, &ended);
        }
    }
}

/// Ground that rises to meet it on the way back ends the return: it rests there, well short of
/// the point, and disarms once the ground has stopped rising under it.
#[test]
fn a_return_that_meets_the_ground_ends_there() {
    const RISEN_S: f32 = 140.0;
    for flown in FLOWN {
        let row = Row {
            flown,
            valley: (-110.0, TOLD_S + 80.0, TOLD_S + RISEN_S),
            ..Row::default()
        };
        let ended = fly(airframes::alia250(), &row, lost, |_, _| {});
        check!(ended.most_tilt_deg < UPRIGHT_DEG, "{flown:?}: {ended:?}");
        check!(ended.touched_off_m > 100.0, "{flown:?}: {ended:?}");
        // Measured 8.5 s at most.
        check!(
            ended
                .disarm
                .is_some_and(|(s, height_m)| { s < RISEN_S + 15.0 && height_m.abs() < DOWN_M }),
            "{flown:?}: {ended:?}"
        );
    }
}

/// Over a valley, at the height it armed at, it reads no ground on the way back.
#[test]
fn a_return_at_the_arming_height_over_a_valley_stays_up() {
    for flown in FLOWN {
        let row = Row {
            flown,
            valley: (100.0, TOLD_S + 15.0, TOLD_S + 60.0),
            fly_s: 700.0,
            ..Row::default()
        };
        let ended = fly(airframes::alia250(), &row, lost, |_, _| {});
        check_landed_at_its_point(&format!("{flown:?}"), &ended);
    }
}

/// When a script changes its mind, in s after the land: partway back, about 400 m off.
const PARTWAY_S: f32 = 80.0;

/// A hover 500 m past the point.
fn hover_past(point_m: Vec2) -> Command {
    let waypoint = WaypointCommand {
        position_m: point_m + Vec2::new(500.0, 0.0),
        altitude_m: 100.0,
        ..Default::default()
    };
    Command::new(true, ControlInput::Waypoint(waypoint))
}

/// The land is taken back for 30 s partway, then told again.
fn told_twice(told_s: f32, state: &VehicleState, point_m: Vec2) -> Option<Command> {
    if (PARTWAY_S..PARTWAY_S + 30.0).contains(&told_s) {
        Some(hover_past(point_m))
    } else {
        told_to_land(told_s, state, point_m)
    }
}

/// The link is back for 30 s partway, asking for a hover, then lost for good.
fn regained(told_s: f32, _: &VehicleState, point_m: Vec2) -> Option<Command> {
    (PARTWAY_S..PARTWAY_S + 30.0)
        .contains(&told_s)
        .then(|| hover_past(point_m))
}

/// The land is taken back partway for plane flight.
fn flies_on(told_s: f32, state: &VehicleState, point_m: Vec2) -> Option<Command> {
    if told_s < PARTWAY_S {
        told_to_land(told_s, state, point_m)
    } else {
        Some(common::plane::north_line_command(100.0, 45.0))
    }
}

#[test]
fn a_land_taken_back_partway_and_told_again_comes_back() {
    for flown in FLOWN {
        let row = Row {
            flown,
            ..Row::default()
        };
        let ended = fly(airframes::alia250(), &row, told_twice, |_, _| {});
        check_landed_at_its_point(&format!("{flown:?}"), &ended);
    }
}

/// The link comes back partway: the hover it asks for is flown, and the second loss lands from
/// there, on its own point.
#[test]
fn a_link_regained_partway_back_takes_over() {
    for flown in FLOWN {
        let row = Row {
            flown,
            ..Row::default()
        };
        let mut hovered = false;
        let ended = fly(
            airframes::alia250(),
            &row,
            regained,
            |flight_loop, told_s| {
                let flown = flight_loop.commander().failsafe();
                hovered |= told_s > PARTWAY_S && flown == Some(FailsafeState::Primary);
            },
        );
        check!(hovered, "{flown:?}");
        check!(
            (ended.touched_off_m - 500.0).abs() < 60.0,
            "{flown:?}: {ended:?}"
        );
        check_landed(&format!("{flown:?}"), &ended);
    }
}

/// Plane flight asked for partway is flown: the return doesn't hold it back, nor disarm it.
#[test]
fn plane_flight_asked_for_partway_back_is_flown() {
    for flown in FLOWN {
        let row = Row {
            flown,
            fly_s: 200.0,
            ..Row::default()
        };
        let mut left_hover = false;
        let ended = fly(
            airframes::alia250(),
            &row,
            flies_on,
            |flight_loop, told_s| {
                let mode = flight_loop.guidance().flight_mode().expect("reports").mode;
                left_hover |= told_s > PARTWAY_S && mode == FlightMode::ToPlane;
            },
        );
        check!(left_hover, "{flown:?}");
        check!(ended.furthest_m > 1000.0, "{flown:?}: {ended:?}");
        check!(ended.most_tilt_deg < UPRIGHT_DEG, "{flown:?}: {ended:?}");
        check!(ended.disarm.is_none(), "{flown:?}: {ended:?}");
    }
}

/// A position that isn't finite from the start of the land, or for a while partway back: it comes
/// back once it knows where it is. Without one again, it comes down where it is.
#[test]
fn a_return_without_a_position_lands_or_goes_on_once_it_is_back() {
    // (from, s; until, s; whether it gets back to the point)
    let gaps = [
        (0.5, 60.0, true),
        (PARTWAY_S, PARTWAY_S + 15.0, true),
        (PARTWAY_S, 1000.0, false),
    ];
    for flown in FLOWN {
        for reads_m in [f32::NAN, f32::INFINITY] {
            for (from_s, until_s, gets_back) in gaps {
                let row = Row {
                    flown,
                    bad_position: Some(BadPosition {
                        reads_m,
                        from_s,
                        until_s,
                    }),
                    ..Row::default()
                };
                let ended = fly(airframes::alia250(), &row, told_to_land, |_, _| {});
                let row = format!("{reads_m} from {from_s} to {until_s} s, {flown:?}");
                if gets_back {
                    check_landed_at_its_point(&row, &ended);
                } else {
                    check!(ended.touched_off_m > 100.0, "{row}: {ended:?}");
                    check_landed(&row, &ended);
                }
            }
        }
    }
}

/// A receiver that stops partway back: the estimator failsafe lands it without a position, for
/// good, also when the fix is back 5 s later.
#[test]
fn a_return_that_loses_its_fix_lands_where_it_is() {
    for seed in [0, 10] {
        for kind in [GnssFaultKind::Silent, GnssFaultKind::NoFix] {
            for lasts_s in [5.0, 2000.0] {
                let start = Duration::from_secs_f32(TOLD_S + 100.0);
                let fault = GnssFault {
                    start,
                    end: start + Duration::from_secs_f32(lasts_s),
                    kind,
                };
                let row = Row {
                    flown: Flown::Estimate(seed),
                    gnss_faults: GnssFaults::NONE.with(fault),
                    ..Row::default()
                };
                let ended = fly(airframes::alia250(), &row, lost, |_, _| {});
                let row = format!("{kind:?} for {lasts_s} s, seed {seed}");
                check!(ended.touched_off_m > 50.0, "{row}: {ended:?}");
                check_landed(&row, &ended);
            }
        }
    }
}

/// The land's sink at the point takes 10 s to pass the touchdown detector's 0.2 m/s
/// (`GUID_DESC_ACC` at 0.02 m/s² from the start of the land): the sink from before the return
/// doesn't make that hover read as the ground.
#[test]
fn a_gentle_descent_after_the_return_is_not_a_touchdown() {
    let mut gentle = airframes::alia250().guidance;
    gentle.hover.descent_accel_mps2 = 0.02;
    for flown in FLOWN {
        let row = Row {
            flown,
            ..Row::default()
        };
        let mut set = false;
        let ended = fly(
            airframes::alia250(),
            &row,
            told_to_land,
            |flight_loop, _| {
                if !set {
                    flight_loop
                        .set_guidance_config(gentle)
                        .expect("valid config");
                    set = true;
                }
            },
        );
        check!(ended.furthest_m > 400.0, "{flown:?}: {ended:?}");
        check_landed_at_its_point(&format!("{flown:?}"), &ended);
    }
}

/// Without an airspeed reading, as `FusionNav` alone reports none, it comes back, touches down, and
/// disarms, the `quadplane` too, which a land without the return also brings back (#1098).
#[test]
fn a_return_without_airspeed_disarms_at_the_point() {
    let frames = [
        ("alia250", airframes::alia250(), 50.0),
        ("quadplane", airframes::quadplane(), 25.0),
    ];
    for (name, airframe, mps) in frames {
        for seed in [0, 10] {
            for (how, says) in BOTH {
                let row = Row {
                    flown: Flown::NoAirspeed(seed),
                    mps,
                    ..Row::default()
                };
                let ended = fly(airframe, &row, says, |_, _| {});
                let row = format!("{name}, {how}, seed {seed}");
                check!(ended.unflagged_s == 0.0, "{row}: {ended:?}");
                check!(ended.most_tilt_deg < UPRIGHT_DEG, "{row}: {ended:?}");
                check_disarmed_at_its_point(&row, &ended, PUSHED_DISARMED_AFTER_S);
            }
        }
    }
}

/// Told in the climb, before it has ever left copter flight, to land 300 m away: nothing but the
/// return says a wing may carry it, with an airspeed reading or without, and it disarms there.
#[test]
fn a_land_told_in_a_hover_far_from_its_point_comes_back() {
    for flown in [
        Flown::Truth,
        Flown::Estimate(0),
        Flown::NoAirspeed(0),
        Flown::NoAirspeed(10),
    ] {
        let row = Row {
            flown,
            told_at_s: 20.0,
            point_off_m: 300.0,
            ..Row::default()
        };
        let ended = fly(airframes::alia250(), &row, told_to_land, |_, _| {});
        let most_s = match flown {
            Flown::NoAirspeed(_) => PUSHED_DISARMED_AFTER_S,
            _ => DISARMED_AFTER_S,
        };
        let row = format!("{flown:?}");
        check!(ended.furthest_m > 290.0, "{row}: {ended:?}");
        check!(ended.unflagged_s == 0.0, "{row}: {ended:?}");
        check_disarmed_at_its_point(&row, &ended, most_s);
    }
}
