//! A quadplane without an airspeed sensor tells the ground from rising air by pushing up with its
//! lift rotors (`GroundCheck`, #1098): it never disarms in the air, and on the ground it still
//! disarms by itself. Flown on [`FusionNav`]'s estimate, which reads no airspeed.

mod common;

use std::time::Duration;

use assert2::check;
use lapwing::commanders::{
    CrashCheckConfig, CrashDisarm, EstimatorFailsafe, EstimatorFailsafeConfig, FailsafeCommander,
    FailsafeConfig, HoldCommander,
};
use lapwing::estimation::fusion_nav::FusionNav;
use lapwing::estimation::synthetic::{
    GnssFault, GnssFaultKind, GnssFaults, GnssModelConfig, SensorModel, SensorModelConfig,
};
use lapwing::guidance::vtol::QuadPlaneGuidance;
use lapwing::stabilizers::vtol::QuadPlaneStabilizer;
use lapwing::{
    Command, Commander, ControlInput, FlightLoop, FlyOn, Guidance, LandCommand, Sensed, Vec2, Vec3,
    VehicleState, WaypointCommand,
};
use lapwing_sim::airframes::{self, QuadPlaneAirframe};
use lapwing_sim::{Gust, SimQuadPlane, Wind};

use common::TICK;
use common::valley::HeardUntil;

/// Armed once the estimate has settled.
const ARM_S: f32 = 6.0;
/// The land, or the link's loss.
const DOWN_S: f32 = 30.0;
/// Hovered at until then, in m.
const HOVER_M: f32 = 4.0;
/// Flown after [`DOWN_S`], in s.
const FLY_S: f32 = 70.0;

/// The true height over which a disarm drops the vehicle, in m (#1098).
const IN_AIR_M: f32 = 0.1;

/// Hovers over where it armed, then lands there, if told to.
struct Hovers {
    height_m: f32,
    lands: bool,
    elapsed_s: f32,
}

impl Commander for Hovers {
    fn next_command(&mut self, dt: f32, _state: &VehicleState) -> Command {
        self.elapsed_s += dt;
        let position_m = Vec2::zeros();
        let input = if self.lands && self.elapsed_s >= DOWN_S {
            ControlInput::Land(LandCommand { position_m })
        } else {
            ControlInput::Waypoint(WaypointCommand {
                position_m,
                altitude_m: self.height_m,
                ..Default::default()
            })
        };
        Command::new(self.elapsed_s >= ARM_S, input)
    }
}

/// What brings it down.
#[derive(Clone, Copy, Debug)]
enum Down {
    /// It is told to land.
    Land,
    /// Its link is lost: the failsafe holds, then lands it.
    LinkLost,
    /// Its receiver goes silent for good: the estimator failsafe lands it with no position.
    PositionLost,
}

/// A flight down from a hover.
#[derive(Clone, Copy, Debug)]
struct Flight {
    down: Down,
    hover_m: f32,
    /// When the GNSS receiver goes silent for good, in s; [`FusionNav`] withholds the position and
    /// the velocity across from up to 2 s later.
    silent_from_s: f32,
    wind: Wind,
    seed: u64,
}

/// How a flight ended.
#[derive(Clone, Copy, Debug, Default)]
struct Ended {
    /// First on the ground after [`DOWN_S`], in s.
    touched_s: Option<f32>,
    /// The disarm, in s, and the true height then, in m.
    disarm: Option<(f32, f32)>,
    /// Highest off the ground once down, in m.
    hop_m: f32,
}

impl Ended {
    fn disarmed_in_the_air(&self) -> bool {
        self.disarm.is_some_and(|(_, height_m)| height_m > IN_AIR_M)
    }

    /// Seconds from touchdown to the disarm.
    fn disarmed_after_s(&self) -> Option<f32> {
        Some(self.disarm?.0 - self.touched_s?)
    }
}

/// A receiver that sends nothing from `from_s` on; never silent at infinity.
fn silent_from(from_s: f32) -> GnssFaults {
    if from_s.is_infinite() {
        return GnssFaults::NONE;
    }
    GnssFaults::NONE.with(GnssFault {
        start: Duration::from_secs_f32(from_s),
        end: Duration::MAX,
        kind: GnssFaultKind::Silent,
    })
}

/// Flies `airframe` down from [`HOVER_M`], its receiver heard throughout.
fn fly(airframe: QuadPlaneAirframe, down: Down, wind: Wind, seed: u64) -> Ended {
    fly_down(
        airframe,
        Flight {
            down,
            hover_m: HOVER_M,
            silent_from_s: f32::INFINITY,
            wind,
            seed,
        },
    )
}

/// Flies `airframe` on [`FusionNav`], wired as the companion examples wire a winged vehicle, on
/// sensors with noise from the flight's seed.
fn fly_down(airframe: QuadPlaneAirframe, flight: Flight) -> Ended {
    let sim = SimQuadPlane::new(airframe.model, &airframe.mixer)
        .expect("valid airframe")
        .with_wind(flight.wind);
    let sensors = SensorModel::new(SensorModelConfig {
        seed: flight.seed,
        gnss: Some(GnssModelConfig {
            faults: silent_from(flight.silent_from_s),
            ..GnssModelConfig::default()
        }),
        ..SensorModelConfig::default()
    });
    let vehicle = Sensed::new(sim, sensors, FusionNav::default(), FlyOn::Estimate);
    let (lands, heard_until_s) = match flight.down {
        Down::Land => (true, f32::INFINITY),
        Down::LinkLost => (false, DOWN_S),
        Down::PositionLost => (false, f32::INFINITY),
    };
    let pilot = Hovers {
        height_m: flight.hover_m,
        lands,
        elapsed_s: 0.0,
    };
    let failsafe = FailsafeCommander::new(
        HeardUntil::new(pilot, heard_until_s),
        HoldCommander::default(),
        FailsafeConfig::default(),
    )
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
    let mut ended = Ended::default();
    for tick in 1..=common::ticks(DOWN_S + FLY_S) {
        let setpoint = flight_loop.limited_setpoint();
        let wing_may_carry = flight_loop.guidance().wing_may_carry();
        let health = flight_loop.vehicle().health();
        // A winged vehicle hands over no ground reading (#1069).
        flight_loop
            .commander_mut()
            .update(setpoint, None, None, wing_may_carry, health);
        flight_loop.step(TICK);
        let now_s = common::seconds(tick);
        if now_s < DOWN_S {
            continue;
        }
        let height_m = flight_loop.vehicle().truth().position_m.z;
        if height_m < 0.02 {
            ended.touched_s.get_or_insert(now_s);
        } else if ended.touched_s.is_some() {
            ended.hop_m = ended.hop_m.max(height_m);
        }
        if !flight_loop.armed() {
            ended.disarm = Some((now_s, height_m));
            break;
        }
    }
    ended
}

/// Air rising at `up_mps` over a headwind.
fn rising(headwind_mps: f32, up_mps: f32) -> Wind {
    Wind {
        steady_mps: Vec3::new(-headwind_mps, 0.0, up_mps),
        gust: None,
    }
}

/// Air that rises at up to `up_mps` for `duration_s` from `start_s`, over a headwind.
fn gust_up(headwind_mps: f32, up_mps: f32, (start_s, duration_s): (f32, f32)) -> Wind {
    Wind {
        steady_mps: Vec3::new(-headwind_mps, 0.0, 0.0),
        gust: Some(Gust {
            start_s,
            duration_s,
            peak_mps: Vec3::new(0.0, 0.0, up_mps),
        }),
    }
}

/// In rising air the wing stops the descent with the rotors stopped, and a quadplane that knows no
/// airspeed isn't disarmed there (#1098).
#[test]
fn rising_air_does_not_disarm_a_quadplane_without_an_airspeed() {
    // (what brings it down, headwind and updraft in m/s): most seeds of each disarm up to 4 m up
    // without the check.
    for (down, headwind_mps, up_mps) in [
        (Down::Land, 8.0, 1.0),
        (Down::Land, 12.0, 1.5),
        (Down::LinkLost, 10.0, 1.5),
        (Down::LinkLost, 12.0, 1.5),
    ] {
        for seed in 0..4 {
            let wind = rising(headwind_mps, up_mps);
            let ended = fly(airframes::quadplane(), down, wind, seed);
            check!(
                !ended.disarmed_in_the_air(),
                "{down:?}, {headwind_mps}/{up_mps}, seed {seed}: {ended:?}"
            );
        }
    }
}

/// Nor by air that starts rising partway down (#1098).
#[test]
fn air_that_starts_rising_does_not_disarm_it_either() {
    for (down, start_s) in [(Down::Land, DOWN_S + 1.0), (Down::LinkLost, DOWN_S + 12.0)] {
        for seed in 0..4 {
            let wind = gust_up(12.0, 2.0, (start_s, 16.0));
            let ended = fly(airframes::quadplane(), down, wind, seed);
            check!(
                !ended.disarmed_in_the_air(),
                "{down:?}, seed {seed}: {ended:?}"
            );
        }
    }
}

/// Longest from touchdown to disarm in a level wind, in s: PX4's 1 s (`LNDMC_TRIG_TIME`), two pushes,
/// and what the estimate's noise starts over. Measured 4.21 s at most over 896 flights (#1098), and a
/// fifth of margin.
const DISARM_WITHIN_S: f32 = 5.0;

/// Highest a push may lift it off the ground in a level wind, in m. Measured under 0.02 m, which counts
/// as down.
const HOP_M: f32 = 0.05;

/// On the ground, in level winds up to 12 m/s, it disarms by itself, and its pushes don't lift it
/// (#1098).
#[test]
fn it_disarms_by_itself_on_the_ground_in_level_wind() {
    for down in [Down::Land, Down::LinkLost] {
        for headwind_mps in [0.0, 6.0, 12.0] {
            for (name, airframe) in [
                ("quadplane", airframes::quadplane()),
                ("alia250", airframes::alia250()),
            ] {
                for seed in 0..2 {
                    let ended = fly(airframe, down, rising(headwind_mps, 0.0), seed);
                    let row = format!("{name}, {down:?}, {headwind_mps} m/s, seed {seed}");
                    check!(!ended.disarmed_in_the_air(), "{row}: {ended:?}");
                    check!(
                        ended
                            .disarmed_after_s()
                            .is_some_and(|s| s < DISARM_WITHIN_S),
                        "{row}: {ended:?}"
                    );
                    check!(ended.hop_m < HOP_M, "{row}: {ended:?}");
                }
            }
        }
    }
}

/// Longest from touchdown to disarm with the position lost, in s: as [`DISARM_WITHIN_S`], with longer
/// pushes, and a climb rate that drifts without GNSS. Measured 6.97 s at most over 660
/// flights (#1123), and a seventh of margin.
const LOST_DISARM_WITHIN_S: f32 = 8.0;

/// A quadplane that loses its position for good from a 30 m hover lands and disarms by itself, in
/// calm and in wind (#1123).
#[test]
fn a_quadplane_that_loses_its_position_disarms_on_the_ground() {
    for headwind_mps in [0.0, 6.0] {
        for (name, airframe) in [
            ("quadplane", airframes::quadplane()),
            ("alia250", airframes::alia250()),
        ] {
            for seed in 0..4 {
                let ended = fly_down(
                    airframe,
                    Flight {
                        down: Down::PositionLost,
                        hover_m: 30.0,
                        silent_from_s: DOWN_S,
                        wind: rising(headwind_mps, 0.0),
                        seed,
                    },
                );
                let row = format!("{name}, {headwind_mps} m/s, seed {seed}");
                check!(!ended.disarmed_in_the_air(), "{row}: {ended:?}");
                check!(
                    ended
                        .disarmed_after_s()
                        .is_some_and(|s| s < LOST_DISARM_WITHIN_S),
                    "{row}: {ended:?}"
                );
                check!(ended.hop_m < HOP_M, "{row}: {ended:?}");
            }
        }
    }
}

/// Losing the position around a land in rising air doesn't disarm it in the air either: a speed it
/// doesn't know isn't taken for the ground, only for no proof of moving, and the pushes still ask
/// (#1098, #1123).
#[test]
fn rising_air_does_not_disarm_a_quadplane_that_loses_its_position() {
    for (down, headwind_mps, up_mps) in [
        (Down::Land, 8.0, 1.0),
        (Down::Land, 12.0, 1.5),
        (Down::LinkLost, 10.0, 1.5),
        (Down::LinkLost, 12.0, 1.5),
    ] {
        for (seed, silent_after_s) in [(0, 0.0), (1, 1.0), (2, 2.0), (3, 3.0)] {
            let ended = fly_down(
                airframes::quadplane(),
                Flight {
                    down,
                    hover_m: HOVER_M,
                    silent_from_s: DOWN_S + silent_after_s,
                    wind: rising(headwind_mps, up_mps),
                    seed,
                },
            );
            check!(
                !ended.disarmed_in_the_air(),
                "{down:?}, {headwind_mps}/{up_mps}, silent {silent_after_s} s in: {ended:?}"
            );
        }
    }
}

/// The longer pushes with the speed across unknown hold on lift rotors slower than the airframe's
/// too, where pushes of 0.3 s disarm in the air (#1123).
#[test]
fn slow_lift_rotors_do_not_disarm_a_quadplane_that_loses_its_position() {
    /// The airframe's own is 0.05 s.
    const ROTOR_LAG_S: f32 = 0.3;
    let mut airframe = airframes::quadplane();
    airframe.model.lift.motor_time_constant_s = ROTOR_LAG_S;
    for (headwind_mps, up_mps) in [(8.0, 1.0), (10.0, 1.0), (10.0, 1.5), (12.0, 1.5)] {
        for seed in 0..4 {
            let ended = fly_down(
                airframe,
                Flight {
                    down: Down::Land,
                    hover_m: HOVER_M,
                    silent_from_s: DOWN_S - 2.0,
                    wind: rising(headwind_mps, up_mps),
                    seed,
                },
            );
            check!(
                !ended.disarmed_in_the_air(),
                "{headwind_mps}/{up_mps}, seed {seed}: {ended:?}"
            );
        }
    }
}
