//! A VTOL's land disarms on the ground and not in the air, where its wing can stop the descent
//! with the rotors landing it (#1068): in rising air, through the back transition, and with a
//! failed airspeed sensor.

mod common;

use std::time::Duration;

use assert2::{assert, check};
use lapwing::commanders::{FailsafeCommander, FailsafeConfig, HoldCommander, TouchdownConfig};
use lapwing::guidance::copter::CopterGuidance;
use lapwing::guidance::vtol::{QuadPlaneGuidance, TailsitterGuidance};
use lapwing::stabilizers::copter::CopterStabilizer;
use lapwing::stabilizers::vtol::{QuadPlaneStabilizer, TailsitterStabilizer};
use lapwing::{
    Actuator, ActuatorCommand, Command, Commander, ControlInput, FlightLoop, Guidance, Mixer,
    Stabilizer, StateSource, Vec3, VehicleState, WaypointCommand, euler_angles,
};
use lapwing_sim::airframes::{self, QuadPlaneAirframe, TailsitterAirframe};
use lapwing_sim::{Gust, SimCopter, SimQuadPlane, SimTailsitter, Wind};

use common::TICK;
use common::transition::{SINK_AT_S, descending_leg};
use common::valley::{HeardUntil, OverValley};

/// When the link is lost: in cruise, for one that cruises.
const LOST_S: f32 = 60.0;

/// The true height under which a vehicle is on the ground, in m.
const DOWN_M: f32 = 0.05;

/// Longest from touchdown to disarm on a calm land, in s: PX4's land detector waits 1 s
/// (`LNDMC_TRIG_TIME`), and the estimator tests' lands are held to the same. Measured 1.07 s at
/// most.
const DISARM_WITHIN_S: f32 = 1.5;

/// Longest a land rests in the air in [`rising_air_does_not_disarm_a_quadplanes_land`]'s winds, in
/// s: past the 0.3 s a false touchdown reading may last (#1067), since the vehicle's own sink ends
/// it. Measured 0.54 s over 1,728 lands (#1068), and a fifth of margin. A wind that holds the
/// vehicle still at no thrust rests it for longer ([`a_rest_in_rising_air_costs_little`]).
const MOST_REST_IN_AIR_S: f32 = 0.65;

/// How long after a vehicle first idles in the air its height and tilt are watched, in s.
const AFTER_IDLE_S: f32 = 3.0;

/// Half the 1 s touchdown hold: a land that stays armed in the air on it has half the hold to
/// spare on the default.
const SHORT_HOLD_S: f32 = 0.5;

/// What the airspeed sensor reads from [`LOST_S`] on.
#[derive(Clone, Copy, Debug)]
enum Airspeed {
    Works,
    None,
    Nan,
    Zero,
    /// The last reading before.
    Frozen,
    /// Nothing for 0.1 s in every 0.6 s, ArduPilot's limit for an I2C sensor's sample
    /// (`AP_Airspeed_MS4525::get_differential_pressure`).
    Gaps,
    /// The true airspeed give or take up to 0.5 m/s, so under 0 half the time in still air.
    Noisy,
    /// Works until the airspeed, once under half the least one, rises back through it; nothing
    /// from then on.
    DiesAsItRises,
}

/// `inner`, its airspeed sensor failing at [`LOST_S`].
struct Senses<V> {
    inner: V,
    airspeed: Airspeed,
    elapsed_s: f32,
    last_mps: Option<f32>,
    ticks: usize,
    /// [`Airspeed::DiesAsItRises`] has read an airspeed the wing can't fly at.
    was_low: bool,
    dead: bool,
}

/// Half the sim quadplane's least airspeed: its wing may carry it from here, in m/s.
const WING_CARRIES_FROM_MPS: f32 = 4.5;

/// [`Airspeed::Noisy`]'s errors, in turn, in m/s.
const AIRSPEED_NOISE_MPS: [f32; 4] = [0.5, -0.5, 0.2, -0.3];

impl<V: StateSource> StateSource for Senses<V> {
    fn state(&mut self, dt: Duration) -> VehicleState {
        let mut state = self.inner.state(dt);
        self.elapsed_s += dt.as_secs_f32();
        if self.elapsed_s < LOST_S {
            self.last_mps = state.airspeed_mps;
            return state;
        }
        state.airspeed_mps = match self.airspeed {
            Airspeed::Works => state.airspeed_mps,
            Airspeed::None => None,
            Airspeed::Nan => Some(f32::NAN),
            Airspeed::Zero => Some(0.0),
            Airspeed::Frozen => self.last_mps,
            Airspeed::Gaps => state
                .airspeed_mps
                .filter(|_| (self.elapsed_s - LOST_S) % 0.6 >= 0.1),
            Airspeed::Noisy => {
                self.ticks += 1;
                let error_mps = AIRSPEED_NOISE_MPS[self.ticks % AIRSPEED_NOISE_MPS.len()];
                state.airspeed_mps.map(|mps| mps + error_mps)
            }
            Airspeed::DiesAsItRises => {
                let low = state
                    .airspeed_mps
                    .is_some_and(|mps| mps < WING_CARRIES_FROM_MPS);
                self.dead |= self.was_low && !low;
                self.was_low |= low;
                state.airspeed_mps.filter(|_| !self.dead)
            }
        };
        state
    }
}

impl<V: Actuator> Actuator for Senses<V> {
    fn actuate(&mut self, command: &ActuatorCommand) {
        self.inner.actuate(command);
    }
}

/// A link lost at [`LOST_S`], and the land it ends in.
#[derive(Clone, Copy, Debug)]
struct Row {
    wind: Wind,
    /// The height the link flies to before the loss, in m.
    to_m: f32,
    /// How far the ground falls away under it, in m.
    valley_m: f32,
    ground_speed_known: bool,
    airspeed: Airspeed,
    failsafe: FailsafeConfig,
    /// Seconds flown after the loss.
    fly_s: f32,
}

impl Default for Row {
    fn default() -> Self {
        Self {
            wind: Wind::default(),
            to_m: 30.0,
            valley_m: 0.0,
            ground_speed_known: true,
            airspeed: Airspeed::Works,
            failsafe: FailsafeConfig::default(),
            fly_s: 120.0,
        }
    }
}

/// How a land ended.
#[derive(Clone, Copy, Debug, Default)]
struct Landing {
    /// First on the ground, in s.
    touched_s: Option<f32>,
    /// The disarm, in s, and the true height then, in m.
    disarm: Option<(f32, f32)>,
    /// Longest the setpoint idled in the air, in s.
    idle_in_air_s: f32,
    /// From its first idle in the air, for [`AFTER_IDLE_S`]: the height lost, in m, and the most
    /// roll or pitch, in rad.
    lost_m: f32,
    most_tilt_rad: f32,
}

impl Landing {
    fn disarmed_in_the_air(&self) -> bool {
        self.disarm.is_some_and(|(_, height_m)| height_m > DOWN_M)
    }

    /// Seconds from touchdown to the disarm.
    fn disarmed_after_s(&self) -> Option<f32> {
        Some(self.disarm?.0 - self.touched_s?)
    }
}

/// Flies `commander` until its link is lost, and the failsafe's hold and land after, wired as the
/// companion examples wire a winged vehicle.
fn lose_the_link<C: Commander, V, G: Guidance, S: Stabilizer, M: Mixer>(
    row: &Row,
    commander: C,
    vehicle: V,
    (guidance, stabilizer, mixer): (G, S, M),
) -> Landing
where
    V: StateSource + Actuator,
{
    let senses = Senses {
        inner: vehicle,
        airspeed: row.airspeed,
        elapsed_s: 0.0,
        last_mps: None,
        ticks: 0,
        was_low: false,
        dead: false,
    };
    let vehicle = OverValley::new(senses, row.valley_m, SINK_AT_S + 5.0, 20.0)
        .with_ground_speed_known(row.ground_speed_known);
    let commander = FailsafeCommander::new(
        HeardUntil::new(commander, LOST_S),
        HoldCommander::default(),
        row.failsafe,
    )
    .expect("valid config");
    let mut flight_loop = FlightLoop::new(commander, vehicle, guidance, stabilizer, mixer, ());
    flight_loop.prime();
    let mut landing = Landing::default();
    let mut idle_s = 0.0;
    // When it first idled in the air, in s, and how high, in m.
    let mut first_idle = None;
    for tick in 1..=common::ticks(LOST_S + row.fly_s) {
        let wing_may_carry = flight_loop.guidance().wing_may_carry();
        flight_loop
            .commander_mut()
            .set_wing_may_carry(wing_may_carry);
        flight_loop.step(TICK);
        let now_s = common::seconds(tick);
        if now_s < LOST_S {
            continue;
        }
        let height_m = flight_loop.vehicle().truth_m();
        let in_air = height_m > DOWN_M;
        if !in_air {
            landing.touched_s.get_or_insert(now_s);
        }
        if !flight_loop.armed() {
            landing.disarm = Some((now_s, height_m));
            break;
        }
        idle_s = if in_air && flight_loop.setpoint().idle() {
            idle_s + TICK.as_secs_f32()
        } else {
            0.0
        };
        landing.idle_in_air_s = landing.idle_in_air_s.max(idle_s);
        if idle_s > 0.0 {
            first_idle.get_or_insert((now_s, height_m));
        }
        if let Some((from_s, from_m)) = first_idle
            && now_s < from_s + AFTER_IDLE_S
        {
            let (roll_rad, pitch_rad, _) = euler_angles(&flight_loop.state().attitude);
            landing.lost_m = landing.lost_m.max(from_m - height_m);
            landing.most_tilt_rad = landing
                .most_tilt_rad
                .max(roll_rad.abs())
                .max(pitch_rad.abs());
        }
    }
    landing
}

fn quadplane_parts(
    airframe: QuadPlaneAirframe,
    wind: Wind,
) -> (
    SimQuadPlane,
    (QuadPlaneGuidance, QuadPlaneStabilizer, impl Mixer),
) {
    let vehicle = SimQuadPlane::new(airframe.model, &airframe.mixer).expect("valid airframe");
    (
        vehicle.with_wind(wind),
        (
            QuadPlaneGuidance::new(airframe.guidance),
            QuadPlaneStabilizer::new(airframe.stabilizer),
            airframe.mixer,
        ),
    )
}

/// A quadplane that loses its link in cruise.
fn quadplane(airframe: QuadPlaneAirframe, row: &Row) -> Landing {
    let trim_mps = airframe.stabilizer.plane.trim_airspeed_mps;
    let (vehicle, parts) = quadplane_parts(airframe, row.wind);
    lose_the_link(
        row,
        descending_leg(60.0, row.to_m, trim_mps),
        vehicle,
        parts,
    )
}

/// A quadplane that loses its link in a hover, never having left it.
fn hovering_quadplane(airframe: QuadPlaneAirframe, row: &Row) -> Landing {
    let (vehicle, parts) = quadplane_parts(airframe, row.wind);
    lose_the_link(row, Hovers::at(row.to_m), vehicle, parts)
}

/// A tailsitter that loses its link in cruise.
fn tailsitter(airframe: TailsitterAirframe, row: &Row) -> Landing {
    let trim_mps = airframe.stabilizer.plane.trim_airspeed_mps;
    let vehicle = SimTailsitter::new(airframe.model, &airframe.mixer)
        .expect("valid airframe")
        .with_wind(row.wind);
    let parts = (
        TailsitterGuidance::new(airframe.guidance),
        TailsitterStabilizer::new(airframe.stabilizer),
        airframe.mixer,
    );
    lose_the_link(
        row,
        descending_leg(60.0, row.to_m, trim_mps),
        vehicle,
        parts,
    )
}

/// Arms after 1.5 s and hovers over the origin.
struct Hovers {
    input: ControlInput,
    elapsed_s: f32,
}

impl Hovers {
    fn at(altitude_m: f32) -> Self {
        Self {
            input: ControlInput::Waypoint(WaypointCommand {
                altitude_m,
                ..Default::default()
            }),
            elapsed_s: 0.0,
        }
    }
}

impl Commander for Hovers {
    fn next_command(&mut self, dt: f32, _state: &VehicleState) -> Command {
        self.elapsed_s += dt;
        Command::new(self.elapsed_s >= 1.5, self.input)
    }
}

/// A headwind, steady.
fn headwind(mps: f32) -> Wind {
    Wind {
        steady_mps: Vec3::new(-mps, 0.0, 0.0),
        gust: None,
    }
}

/// Air rising at up to `up_mps`, from `start_s` after the loss for `duration_s`, over a headwind.
fn rising(headwind_mps: f32, up_mps: f32, (start_s, duration_s): (f32, f32)) -> Wind {
    Wind {
        gust: Some(Gust {
            start_s: LOST_S + start_s,
            duration_s,
            peak_mps: Vec3::new(0.0, 0.0, up_mps),
        }),
        ..headwind(headwind_mps)
    }
}

/// A headwind that peaks at `peak_mps` 60 s after the loss, and is gone 60 s later.
fn passing_headwind(peak_mps: f32) -> Wind {
    Wind {
        steady_mps: Vec3::zeros(),
        gust: Some(Gust {
            start_s: LOST_S,
            duration_s: 120.0,
            peak_mps: Vec3::new(-peak_mps, 0.0, 0.0),
        }),
    }
}

/// The failsafe on half the touchdown hold, landing at once if `at_once`.
fn short_hold(at_once: bool) -> FailsafeConfig {
    let failsafe = FailsafeConfig {
        touchdown: TouchdownConfig {
            hold_s: SHORT_HOLD_S,
            ..TouchdownConfig::default()
        },
        ..FailsafeConfig::default()
    };
    FailsafeConfig {
        land_after_s: if at_once { 0.01 } else { failsafe.land_after_s },
        ..failsafe
    }
}

/// Rising air that holds a quadplane level on its wing, against the land's descent, doesn't
/// disarm it: at its true height and 20 m under it, on half the touchdown hold. It rests there
/// for a moment at most (#1068).
#[test]
fn rising_air_does_not_disarm_a_quadplanes_land() {
    for (headwind_mps, up_mps) in [(0.0, 0.5), (0.0, 2.5), (8.0, 1.5), (12.0, 1.5), (16.0, 1.0)] {
        for (to_m, valley_m) in [(30.0, 0.0), (60.0, 0.0), (-20.0, 120.0)] {
            for gust in [
                (-10.0, 40.0),
                (-4.0, 20.0),
                (0.0, 30.0),
                (5.0, 20.0),
                (8.0, 12.0),
            ] {
                let row = Row {
                    wind: rising(headwind_mps, up_mps, gust),
                    to_m,
                    valley_m,
                    failsafe: short_hold(false),
                    fly_s: 50.0,
                    ..Row::default()
                };
                let landing = quadplane(airframes::quadplane(), &row);
                check!(!landing.disarmed_in_the_air(), "{row:?}: {landing:?}");
                check!(
                    landing.idle_in_air_s < MOST_REST_IN_AIR_S,
                    "{row:?}: {landing:?}"
                );
            }
        }
    }
}

/// A rest in the air lasts as long as the wing holds the vehicle still at no thrust, and costs it
/// little: once it sinks it flies on, and its land comes down. The rows are the longest rests
/// measured over 0–22 m/s of headwind and 0.5–3 m/s of updraft: in 10 m/s of headwind, and in the
/// rest of them (#1068).
#[test]
fn a_rest_in_rising_air_costs_little() {
    // The most height lost, in m, and tilt, in degrees, within 3 s of the rest's start. Measured
    // 0.8 m and 2.9° at most; the margins are 0.2 m and 2.1°.
    const LOST_M: f32 = 1.0;
    const TILT_DEG: f32 = 5.0;
    // (headwind and updraft, m/s; gust start and length, s; to and valley, m; the land's wait after
    // the loss, s; most rest, s). The most rest is the measured one, 8.30 s and 2.57 s, and a fifth
    // of margin.
    for (headwind_mps, up_mps, gust, (to_m, valley_m), land_after_s, most_rest_s) in [
        (10.0, 1.5, (-10.0, 80.0), (-20.0, 120.0), 5.0, 10.0),
        (11.0, 1.5, (-10.0, 80.0), (0.0, 100.0), 10.0, 3.1),
    ] {
        let row = Row {
            wind: rising(headwind_mps, up_mps, gust),
            to_m,
            valley_m,
            failsafe: FailsafeConfig {
                land_after_s,
                ..FailsafeConfig::default()
            },
            fly_s: 220.0,
            ..Row::default()
        };
        let landing = quadplane(airframes::quadplane(), &row);
        check!(landing.idle_in_air_s > 0.3, "rests: {row:?}: {landing:?}");
        check!(landing.idle_in_air_s < most_rest_s, "{row:?}: {landing:?}");
        check!(landing.lost_m < LOST_M, "{row:?}: {landing:?}");
        check!(
            landing.most_tilt_rad < TILT_DEG.to_radians(),
            "{row:?}: {landing:?}"
        );
        check!(
            landing.touched_s.is_some(),
            "comes down: {row:?}: {landing:?}"
        );
        check!(!landing.disarmed_in_the_air(), "{row:?}: {landing:?}");
    }
}

/// The failsafe's hold, at its waypoint for 10 s before the land, never idles in the air where the
/// wing carries the vehicle still, whatever its thrust does: held there it asks the vehicle down no
/// more (#1088). The gust is over before the land starts.
#[test]
fn a_failsafe_hold_in_rising_air_never_idles() {
    let row = Row {
        wind: rising(12.0, 2.0, (-4.0, 20.0)),
        to_m: -20.0,
        valley_m: 120.0,
        failsafe: FailsafeConfig {
            land_after_s: 10.0,
            ..FailsafeConfig::default()
        },
        fly_s: 220.0,
        ..Row::default()
    };
    let landing = quadplane(airframes::quadplane(), &row);
    check!(landing.idle_in_air_s == 0.0, "{landing:?}");
    check!(landing.touched_s.is_some(), "comes down: {landing:?}");
    check!(!landing.disarmed_in_the_air(), "{landing:?}");
}

/// A land that starts in cruise, and so flies the back transition, doesn't disarm in it: the
/// wing carries the vehicle level through it in calm air, longest with no ground speed to brake
/// on (#1068).
#[test]
fn a_land_from_cruise_does_not_disarm_in_the_back_transition() {
    for ground_speed_known in [true, false] {
        for headwind_mps in [0.0, 4.0] {
            let row = Row {
                wind: headwind(headwind_mps),
                ground_speed_known,
                failsafe: short_hold(true),
                fly_s: 40.0,
                ..Row::default()
            };
            for (name, airframe) in [
                ("quadplane", airframes::quadplane()),
                ("alia250", airframes::alia250()),
            ] {
                let landing = quadplane(airframe, &row);
                check!(
                    !landing.disarmed_in_the_air(),
                    "{name}, {row:?}: {landing:?}"
                );
            }
            for (name, airframe) in [
                ("tailsitter", airframes::tailsitter()),
                ("explora", airframes::explora()),
            ] {
                let landing = tailsitter(airframe, &row);
                check!(
                    !landing.disarmed_in_the_air(),
                    "{name}, {row:?}: {landing:?}"
                );
            }
        }
    }
}

/// The winds and updrafts a failed airspeed sensor is flown in: (headwind, updraft) in m/s.
const FAILED_SENSOR_WINDS: [(f32, f32); 4] = [(0.0, 0.0), (0.0, 2.5), (8.0, 1.5), (16.0, 1.0)];

/// Lands from cruise, and after the hold, on an airspeed sensor that fails as the link does.
fn lands_on_a_failed_sensor(airspeed: Airspeed) {
    for (headwind_mps, up_mps) in FAILED_SENSOR_WINDS {
        for at_once in [true, false] {
            for ground_speed_known in [true, false] {
                let row = Row {
                    wind: rising(headwind_mps, up_mps, (-4.0, 20.0)),
                    ground_speed_known,
                    airspeed,
                    failsafe: FailsafeConfig {
                        land_after_s: if at_once { 0.01 } else { 10.0 },
                        ..FailsafeConfig::default()
                    },
                    fly_s: 40.0,
                    ..Row::default()
                };
                let landing = quadplane(airframes::quadplane(), &row);
                check!(!landing.disarmed_in_the_air(), "{row:?}: {landing:?}");
            }
        }
    }
}

/// An airspeed sensor that stops reading, with the link or on a low reading as the wind rises, or
/// sticks at the cruise airspeed, doesn't let a land disarm in the air: a vehicle that flew on its
/// wing may still be on it (#1068).
#[test]
fn a_dead_airspeed_sensor_does_not_disarm_in_the_air() {
    for airspeed in [
        Airspeed::None,
        Airspeed::Nan,
        Airspeed::Frozen,
        Airspeed::DiesAsItRises,
    ] {
        lands_on_a_failed_sensor(airspeed);
    }
}

/// A sensor that dies on a low reading reads as calm only for the airspeed hold (0.25 s), not for
/// the rest of the land: in rising air that starts 6 s after the loss, and stops the descent,
/// the last reading kept for good disarms it 28 m up (#1068).
#[test]
fn a_low_airspeed_reading_expires_before_it_disarms_in_the_air() {
    let row = Row {
        wind: rising(0.0, 2.5, (6.0, 14.0)),
        airspeed: Airspeed::DiesAsItRises,
        ..Row::default()
    };
    let landing = quadplane(airframes::quadplane(), &row);
    check!(!landing.disarmed_in_the_air(), "{landing:?}");
}

/// Nor does one that misses readings, or reads noise: the last reading is held through a gap no
/// longer than it stays true (#1068).
#[test]
fn an_intermittent_airspeed_sensor_does_not_disarm_in_the_air() {
    for airspeed in [Airspeed::Gaps, Airspeed::Noisy] {
        lands_on_a_failed_sensor(airspeed);
    }
}

/// Such a sensor doesn't keep a landed quadplane armed, though it flew on its wing: a gap isn't
/// a failure (#1068).
#[test]
fn an_intermittent_airspeed_sensor_disarms_on_touchdown() {
    for airspeed in [Airspeed::Gaps, Airspeed::Noisy] {
        let row = Row {
            airspeed,
            ..Row::default()
        };
        let landing = quadplane(airframes::quadplane(), &row);
        check!(!landing.disarmed_in_the_air(), "{row:?}: {landing:?}");
        check!(
            landing
                .disarmed_after_s()
                .is_some_and(|s| s < DISARM_WITHIN_S),
            "{row:?}: {landing:?}"
        );
    }
}

/// One that sticks at 0 reads as no wind over the wing.
#[test]
#[ignore = "a sensor stuck at 0 disarms in the air (#1081)"]
fn an_airspeed_sensor_stuck_at_0_does_not_disarm_in_the_air() {
    lands_on_a_failed_sensor(Airspeed::Zero);
}

/// The Alia with the lift X-Plane's gained hovering in a wind: its rotors', on their 11.4 m² discs,
/// in place of its wing's, which on top of it carries more than was measured (#1083).
fn alia_lifted_by_the_wind() -> QuadPlaneAirframe {
    let mut airframe = airframes::alia250();
    airframe.model.lift.disc_area_m2 = 11.4;
    airframe.model.wing.aero.c_lift_0 = 0.0;
    airframe.model.wing.aero.c_lift_alpha = 0.0;
    airframe
}

/// The Alia comes down through the lift of a 25 m/s wind, and stays armed there. On core's altitude
/// gains it doesn't come down in the two minutes flown; X-Plane's hung 23 m up until the wind fell,
/// then disarmed there (#1083).
#[test]
fn an_alia_lands_through_the_lift_of_a_strong_wind() {
    let row = Row {
        wind: headwind(25.0),
        ..Row::default()
    };
    let landing = hovering_quadplane(alia_lifted_by_the_wind(), &row);
    check!(landing.touched_s.is_some(), "{row:?}: {landing:?}");
    check!(landing.disarm.is_none(), "{row:?}: {landing:?}");
}

/// A quadplane landed in a wind above half its least airspeed (4.5 m/s) stays armed, its rotors
/// turning, as long as the wind blows: its wing could be what stopped it. It disarms once the
/// wind drops (#1068).
#[test]
fn a_quadplane_landed_in_wind_disarms_when_the_wind_drops() {
    let blowing = Row {
        wind: headwind(8.0),
        fly_s: 160.0,
        ..Row::default()
    };
    let landing = quadplane(airframes::quadplane(), &blowing);
    check!(landing.disarm.is_none(), "{landing:?}");
    let touched_s = landing.touched_s.expect("landed");
    check!(
        LOST_S + blowing.fly_s - touched_s > 60.0,
        "a minute on the ground"
    );

    let passing = Row {
        wind: passing_headwind(12.0),
        ..blowing
    };
    let landing = quadplane(airframes::quadplane(), &passing);
    check!(!landing.disarmed_in_the_air(), "{landing:?}");
    let (disarm_s, _) = landing.disarm.expect("disarms");
    let touched_s = landing.touched_s.expect("landed");
    // When the headwind, 6·(1 − cos) m/s, falls through 4.5 m/s, 95.4 s after the loss.
    let calmed_s = LOST_S + 120.0 * (1.0 - (1.0 - 4.5 / 6.0_f32).acos() / std::f32::consts::TAU);
    assert!(touched_s < calmed_s - 10.0, "down in the wind: {landing:?}");
    check!(
        (calmed_s..calmed_s + DISARM_WITHIN_S).contains(&disarm_s),
        "{landing:?}, calm at {calmed_s} s"
    );
}

/// A quadplane whose airspeed sensor died after it flew on its wing stays armed on the ground:
/// nothing tells it the wing let go. One that never left its hover disarms on touchdown, as one
/// built without a sensor does (#1068).
#[test]
fn a_dead_airspeed_sensor_keeps_a_landed_quadplane_armed_once_it_flew_on_its_wing() {
    for airspeed in [Airspeed::None, Airspeed::Nan] {
        let row = Row {
            airspeed,
            ..Row::default()
        };
        let landing = quadplane(airframes::quadplane(), &row);
        check!(landing.touched_s.is_some(), "{row:?}: {landing:?}");
        check!(landing.disarm.is_none(), "{row:?}: {landing:?}");

        let landing = hovering_quadplane(airframes::quadplane(), &row);
        check!(
            landing
                .disarmed_after_s()
                .is_some_and(|s| s < DISARM_WITHIN_S),
            "{row:?}: {landing:?}"
        );
        check!(!landing.disarmed_in_the_air(), "{row:?}: {landing:?}");
    }
}

/// A quadplane, a tailsitter, and a copter disarm on touchdown in calm air, and in a wind under
/// half the quadplane's least airspeed (#1068).
#[test]
fn a_land_disarms_on_touchdown() {
    for headwind_mps in [0.0, 3.0] {
        let row = Row {
            wind: headwind(headwind_mps),
            fly_s: 200.0,
            ..Row::default()
        };
        let copter = airframes::quad_x();
        let landings = [
            ("quadplane", quadplane(airframes::quadplane(), &row)),
            ("alia250", quadplane(airframes::alia250(), &row)),
            ("tailsitter", tailsitter(airframes::tailsitter(), &row)),
            ("explora", tailsitter(airframes::explora(), &row)),
            (
                "quad_x",
                lose_the_link(
                    &row,
                    Hovers::at(row.to_m),
                    SimCopter::new(copter.model, &copter.mixer)
                        .expect("valid airframe")
                        .with_wind(row.wind),
                    (
                        CopterGuidance::new(copter.guidance),
                        CopterStabilizer::new(copter.stabilizer),
                        copter.mixer,
                    ),
                ),
            ),
        ];
        for (name, landing) in landings {
            let after_s = landing.disarmed_after_s();
            check!(
                !landing.disarmed_in_the_air(),
                "{name}, {headwind_mps}: {landing:?}"
            );
            check!(
                after_s.is_some_and(|s| s < DISARM_WITHIN_S),
                "{name}, {headwind_mps} m/s: {landing:?}"
            );
        }
    }
}
