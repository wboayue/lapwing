//! The noise of a real airspeed sensor doesn't sink the Alia as it enters cruise (#1103).
//!
//! Plane guidance's total energy control reads the airspeed's rate from the airspeed itself, so
//! noise there swings thrust and pitch. Far past a sensor's level the swings clip at their limits
//! and the wing stalls
//! ([finding](../../../docs/findings/airspeed-noise-entering-cruise.md)).

mod common;

use std::time::Duration;

use assert2::check;
use lapwing::estimation::fusion_nav::FusionNav;
use lapwing::estimation::synthetic::{GnssModelConfig, SensorModel, SensorModelConfig};
use lapwing::guidance::vtol::QuadPlaneGuidance;
use lapwing::stabilizers::vtol::QuadPlaneStabilizer;
use lapwing::{
    Actuator, ActuatorCommand, Command, Commander, FlightLoop, FlightMode, FlyOn, Guidance, Sensed,
    SplitMix64, StateSource, VehicleState,
};
use lapwing_sim::{SimQuadPlane, airframes};

use common::quadplane::QuadPlanePlant;
use common::transition::{Forward, descending_leg};
use common::{TICK, fly, ticks};

/// A sensor's noise, in Pa RMS: what PX4's simulated pitot adds (`SensorAirspeedSim`), and about
/// one count of an MS4525DO (1.05 Pa on the 1 psi part). Not measured on a pitot.
const SENSOR_NOISE_PA: f32 = 1.0;

/// Four times [`SENSOR_NOISE_PA`], for what its sources leave out. Some flights fall from 10 Pa.
const NOISE_WITH_MARGIN_PA: f32 = 4.0;

/// How often the sensor is read, in Hz: the fastest of ArduPilot's and PX4's pitot drivers, with
/// neither's filtering.
const SENSOR_HZ: f32 = 100.0;

/// Most height the noise may cost against the same flight without it, in m: the bound #1103 set.
/// Measured 0.1 at a sensor's level and 1.4 at four times it.
const MOST_LOST_M: f32 = 5.0;

/// Air density at sea level, in kg/m³, as the sim flies.
const AIR_DENSITY_KGPM3: f32 = 1.225;

/// The height the plane leg is flown at, in m. Its climb is at 85 when the transition begins.
const CRUISE_M: f32 = 100.0;

/// Seconds flown, in the air to the end: the sim's Alia enters plane flight about 72 s after
/// arming, and noise that sinks it has it lowest at about 79 s.
const FLOWN_S: f32 = 120.0;

/// Keeps a [`Pitot`]'s draws apart from the other sensors', which run on the seed itself.
const PITOT_SEED_OFFSET: u64 = 1_000;

/// A pitot whose pressure reads with white noise, each reading held until the next.
struct Pitot {
    noise_pa: f32,
    rng: SplitMix64,
    held_mps: f32,
    until_next_s: f32,
}

impl Pitot {
    fn new(noise_pa: f32, seed: u64) -> Self {
        Pitot {
            noise_pa,
            rng: SplitMix64::new(seed),
            held_mps: 0.0,
            until_next_s: 0.0,
        }
    }

    /// What it reads `dt` seconds on, in m/s, at a true airspeed of `true_mps`.
    fn read(&mut self, dt: f32, true_mps: f32) -> f32 {
        self.until_next_s -= dt;
        // Half a tick of slack, so rounding can't put a reading off to the next tick.
        if self.until_next_s < 0.5 * dt {
            self.until_next_s += 1.0 / SENSOR_HZ;
            let true_pa = 0.5 * AIR_DENSITY_KGPM3 * true_mps * true_mps;
            let read_pa = true_pa + self.noise_pa * self.rng.normal();
            self.held_mps = (2.0 * read_pa.max(0.0) / AIR_DENSITY_KGPM3).sqrt();
        }
        self.held_mps
    }
}

/// The sim Alia flown on [`FusionNav`]'s estimate, which has no airspeed, and a [`Pitot`]'s.
struct Vehicle {
    inner: Sensed<SimQuadPlane, FusionNav>,
    pitot: Pitot,
}

impl StateSource for Vehicle {
    fn state(&mut self, dt: Duration) -> VehicleState {
        let mut state = self.inner.state(dt);
        let true_mps = self.inner.truth().airspeed_mps;
        state.airspeed_mps = true_mps.map(|mps| self.pitot.read(dt.as_secs_f32(), mps));
        state
    }
}

impl Actuator for Vehicle {
    fn actuate(&mut self, command: &ActuatorCommand) {
        self.inner.actuate(command);
    }
}

/// Flies `leg` from a second after the estimate first has a position, disarmed until then.
struct OncePositioned {
    leg: Forward,
    positioned_s: Option<f32>,
}

impl Commander for OncePositioned {
    fn next_command(&mut self, dt: f32, state: &VehicleState) -> Command {
        if let Some(seconds) = self.positioned_s.as_mut() {
            *seconds += dt;
        } else if state.position_m.iter().all(|m| m.is_finite()) {
            self.positioned_s = Some(0.0);
        }
        if self.positioned_s.is_some_and(|s| s >= 1.0) {
            self.leg.next_command(dt, state)
        } else {
            Command::default()
        }
    }
}

/// The lowest `alia250()` flies, in m, from the start of its forward transition into a leg north
/// at `airspeed_mps`, on a pitot with `noise_pa` of noise, everything random from `seed`.
fn lowest_m(airspeed_mps: f32, noise_pa: f32, seed: u64) -> f32 {
    let airframe = airframes::alia250();
    let sensors = SensorModel::new(SensorModelConfig {
        seed,
        gnss: Some(GnssModelConfig::default()),
        ..SensorModelConfig::default()
    });
    let sim = QuadPlanePlant::clean(airframe).vehicle();
    let mut flight_loop = FlightLoop::new(
        OncePositioned {
            leg: descending_leg(CRUISE_M, CRUISE_M, airspeed_mps),
            positioned_s: None,
        },
        Vehicle {
            inner: Sensed::new(sim, sensors, FusionNav::default(), FlyOn::Estimate),
            pitot: Pitot::new(noise_pa, seed + PITOT_SEED_OFFSET),
        },
        QuadPlaneGuidance::new(airframe.guidance),
        QuadPlaneStabilizer::new(airframe.stabilizer),
        airframe.mixer,
        (),
    );
    flight_loop.prime();

    let mut lowest_m = f32::INFINITY;
    let mut began = false;
    let mut plane = false;
    fly(&mut flight_loop, FLOWN_S, |flight_loop, _| {
        let mode = flight_loop.guidance().flight_mode().expect("reports").mode;
        let height_m = flight_loop.vehicle().inner.truth().position_m.z;
        began |= mode == FlightMode::ToPlane;
        plane |= mode == FlightMode::Plane;
        if began {
            lowest_m = lowest_m.min(height_m);
        }
    });
    check!(plane, "never entered plane flight");
    lowest_m
}

fn check_noise_costs_no_height(airspeed_mps: f32) {
    for seed in [0, 3, 10] {
        let without_m = lowest_m(airspeed_mps, 0.0, seed);
        for noise_pa in [SENSOR_NOISE_PA, NOISE_WITH_MARGIN_PA] {
            let lost_m = without_m - lowest_m(airspeed_mps, noise_pa, seed);
            check!(
                lost_m <= MOST_LOST_M,
                "{airspeed_mps} m/s, {noise_pa} Pa, seed {seed}"
            );
        }
    }
}

#[test]
fn sensor_noise_costs_the_alia_no_height_entering_cruise_at_45_mps() {
    check_noise_costs_no_height(45.0);
}

#[test]
fn sensor_noise_costs_the_alia_no_height_entering_cruise_at_50_mps() {
    check_noise_costs_no_height(50.0);
}

/// The noise flown is the level named: in Pa RMS, in readings [`SENSOR_HZ`] apart.
#[test]
fn the_pitot_reads_with_the_noise_it_is_given() {
    const SECONDS: f32 = 60.0;
    let true_mps = 50.0;
    let true_pa = 0.5 * AIR_DENSITY_KGPM3 * true_mps * true_mps;
    for noise_pa in [0.0, SENSOR_NOISE_PA, NOISE_WITH_MARGIN_PA] {
        let mut pitot = Pitot::new(noise_pa, 0);
        let mut squares_pa2 = 0.0;
        let mut changes = 0;
        for _ in 0..ticks(SECONDS) {
            let before_mps = pitot.held_mps;
            let read_mps = pitot.read(TICK.as_secs_f32(), true_mps);
            changes += u32::from(read_mps != before_mps);
            let error_pa = 0.5 * AIR_DENSITY_KGPM3 * read_mps * read_mps - true_pa;
            squares_pa2 += error_pa * error_pa;
        }
        let rms_pa = (squares_pa2 / ticks(SECONDS) as f32).sqrt();
        // Over 6,000 readings an RMS spreads 1%.
        check!((rms_pa - noise_pa).abs() <= 0.05 * noise_pa + 0.001);
        if noise_pa > 0.0 {
            let read_hz = changes as f32 / SECONDS;
            check!((read_hz - SENSOR_HZ).abs() < 0.05 * SENSOR_HZ);
        }
    }
}
