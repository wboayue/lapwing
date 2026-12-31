//! Airspeed noise at the levels sensors and simulators cite doesn't sink the Alia as it enters
//! cruise in still air (#1103). In gusts and turbulence the harshest of them does
//! ([finding](../../../docs/findings/airspeed-noise-entering-cruise.md)).
//!
//! Plane guidance's total energy control reads the airspeed's rate from the airspeed itself, so
//! noise there swings thrust and pitch. Past these levels the swings clip at their limits and the
//! wing stalls.

mod common;

use std::time::Duration;

use assert2::check;
use lapwing::estimation::fusion_nav::FusionNav;
use lapwing::estimation::synthetic::{GnssModelConfig, SensorModel, SensorModelConfig};
use lapwing::guidance::vtol::QuadPlaneGuidance;
use lapwing::stabilizers::vtol::QuadPlaneStabilizer;
use lapwing::{
    Actuator, ActuatorCommand, FlightLoop, FlightMode, FlyOn, Guidance, Sensed, SplitMix64,
    StateSource, VehicleState,
};
use lapwing_sim::{SimQuadPlane, airframes};

use common::quadplane::QuadPlanePlant;
use common::transition::descending_leg;
use common::{OncePositioned, TICK, fly, ticks};

/// White noise on a pitot's pressure, one standard deviation.
#[derive(Clone, Copy, Debug)]
struct Noise {
    pa: f32,
    /// A share of the pressure read, added to `pa`.
    of_reading: f32,
}

impl Noise {
    const NONE: Noise = Noise::pa(0.0);

    /// What PX4's simulated pitot adds (`SensorAirspeedSim`), and about one count of an MS4525DO
    /// (1.05 Pa on the 1 psi part). Not measured on a pitot.
    const SIMULATED_PITOT: Noise = Noise::pa(1.0);

    /// Four times [`Self::SIMULATED_PITOT`], for what its sources leave out.
    const WITH_MARGIN: Noise = Noise::pa(4.0);

    /// The harshest level cited: the repeatabilities of Sensirion's SDP31 (SDP3x-Digital
    /// datasheet, version 1.1: 0.03 Pa, and 0.5% of the reading), taken as one standard
    /// deviation of every reading. 7.7 Pa at 50 m/s, 1,531 Pa, which is past the SDP31's 500.
    const SDP31_REPEATABILITY: Noise = Noise {
        pa: 0.03,
        of_reading: 0.005,
    };

    const fn pa(pa: f32) -> Noise {
        Noise {
            pa,
            of_reading: 0.0,
        }
    }

    /// One standard deviation at a pressure of `true_pa`, in Pa.
    fn at_pa(self, true_pa: f32) -> f32 {
        self.pa + self.of_reading * true_pa
    }
}

/// The levels flown.
const LEVELS: [Noise; 3] = [
    Noise::SIMULATED_PITOT,
    Noise::WITH_MARGIN,
    Noise::SDP31_REPEATABILITY,
];

/// How often the sensor is read, in Hz: the fastest of ArduPilot's and PX4's pitot drivers, with
/// neither's filtering.
const SENSOR_HZ: f32 = 100.0;

/// Most height the noise may cost against the same flight without it, in m: the bound #1103 set.
/// Measured 0.1 at 1 Pa, 1.4 at 4 Pa, and 2.9 at 0.5% of the reading.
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
    noise: Noise,
    rng: SplitMix64,
    held_mps: f32,
    until_next_s: f32,
}

impl Pitot {
    fn new(noise: Noise, seed: u64) -> Self {
        Pitot {
            noise,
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
            let true_pa = pressure_pa(true_mps);
            let read_pa = true_pa + self.noise.at_pa(true_pa) * self.rng.normal();
            self.held_mps = (2.0 * read_pa.max(0.0) / AIR_DENSITY_KGPM3).sqrt();
        }
        self.held_mps
    }
}

/// A pitot's pressure at `airspeed_mps`, in Pa.
fn pressure_pa(airspeed_mps: f32) -> f32 {
    0.5 * AIR_DENSITY_KGPM3 * airspeed_mps * airspeed_mps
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

/// The lowest `alia250()` flies, in m, from the start of its forward transition into a leg north
/// at `airspeed_mps` in still air, on a pitot with `noise`, everything random from `seed`.
fn lowest_m(airspeed_mps: f32, noise: Noise, seed: u64) -> f32 {
    let airframe = airframes::alia250();
    let sensors = SensorModel::new(SensorModelConfig {
        seed,
        gnss: Some(GnssModelConfig::default()),
        ..SensorModelConfig::default()
    });
    let sim = QuadPlanePlant::clean(airframe).vehicle();
    let mut flight_loop = FlightLoop::new(
        OncePositioned::new(descending_leg(CRUISE_M, CRUISE_M, airspeed_mps)),
        Vehicle {
            inner: Sensed::new(sim, sensors, FusionNav::default(), FlyOn::Estimate),
            pitot: Pitot::new(noise, seed + PITOT_SEED_OFFSET),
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

fn check_noise_costs_little_height(airspeed_mps: f32) {
    for seed in [0, 3, 10] {
        let without_m = lowest_m(airspeed_mps, Noise::NONE, seed);
        for noise in LEVELS {
            let lost_m = without_m - lowest_m(airspeed_mps, noise, seed);
            check!(
                lost_m <= MOST_LOST_M,
                "{airspeed_mps} m/s, {noise:?}, seed {seed}"
            );
        }
    }
}

#[test]
fn cited_noise_costs_the_alia_little_height_entering_cruise_in_still_air_at_45_mps() {
    check_noise_costs_little_height(45.0);
}

#[test]
fn cited_noise_costs_the_alia_little_height_entering_cruise_in_still_air_at_50_mps() {
    check_noise_costs_little_height(50.0);
}

/// The noise flown is the level named, in Pa RMS, in readings [`SENSOR_HZ`] apart.
#[test]
fn the_pitot_reads_with_the_noise_it_is_given() {
    const SECONDS: f32 = 60.0;
    let true_mps = 50.0;
    let true_pa = pressure_pa(true_mps);
    // 0.03 Pa and 0.5% of 1,531 Pa.
    let levels = [
        (Noise::NONE, 0.0),
        (Noise::SIMULATED_PITOT, 1.0),
        (Noise::WITH_MARGIN, 4.0),
        (Noise::SDP31_REPEATABILITY, 7.69),
    ];
    for (noise, noise_pa) in levels {
        let mut pitot = Pitot::new(noise, 0);
        let mut squares_pa2 = 0.0;
        let mut changes = 0;
        for _ in 0..ticks(SECONDS) {
            let before_mps = pitot.held_mps;
            let read_mps = pitot.read(TICK.as_secs_f32(), true_mps);
            changes += u32::from(read_mps != before_mps);
            let error_pa = pressure_pa(read_mps) - true_pa;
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
