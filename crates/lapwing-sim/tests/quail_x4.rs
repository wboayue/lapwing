//! Quail X4 ([`airframes::quail_x4`]), the maiden-hover quad: the design search tunes it from
//! core's defaults to the airframe's gains, and on them every loop meets the copter step spec
//! (`common::spec`) and it holds a hover on the motor command RealFlight hovers at (#956).

mod common;

use assert2::check;
use lapwing::Vec3;
use lapwing::controllers::Gains;
use lapwing::stabilizers::copter::CopterStabilizerConfig;
use lapwing::tuning::autotune::StagePlan;
use lapwing_sim::airframes::{self, Airframe};
use lapwing_sim::{GyroNoise, Perturbations};

use common::spec::{self, ALL, TUNED};
use common::{AUTOTUNE_TIMEOUT_S, HOVER_ALTITUDE_M, Plant};

/// How far apart, as a fraction of the larger, a tuned gain may be from the airframe's (as
/// `autotune.rs`).
const AGREEMENT: f32 = 0.25;

/// Quail X4 with core's default roll and pitch rate and angle gains.
fn from_core_defaults() -> Airframe {
    let defaults = CopterStabilizerConfig::default();
    common::retuned(airframes::quail_x4(), |target, _| target.gains(&defaults))
}

fn tuned_p(config: &CopterStabilizerConfig) -> [f32; 4] {
    TUNED.map(|target| target.gains(config).p)
}

/// From core's defaults, the design search designs then searches every loop, to within
/// [`AGREEMENT`] of the airframe's P.
#[test]
fn design_search_tunes_core_defaults_to_the_airframes_gains() {
    let run = common::autotune(
        &Plant::clean(from_core_defaults()),
        &StagePlan::copter_design_search(),
        AUTOTUNE_TIMEOUT_S,
    );
    check!(run.all_designed_and_searched(), "{:?}", run.stages);
    let (tuned, reference) = (
        tuned_p(&run.config),
        tuned_p(&airframes::quail_x4().stabilizer),
    );
    for (index, target) in TUNED.iter().enumerate() {
        let (a, b) = (tuned[index], reference[index]);
        check!(
            (a - b).abs() <= AGREEMENT * a.max(b),
            "{target:?}: {tuned:?} vs {reference:?}"
        );
    }
}

/// [`from_core_defaults`] with `inertia_scale` times the roll and pitch inertia, under white gyro
/// noise: an axis weak for its motor lag. At twice the inertia its designed rate P is above the
/// search's maximum, from 1.4 to 1.7 times mostly just under it, where the steps clip.
fn weak_axis(inertia_scale: f32, noise_radps: f32, seed: u64) -> Plant {
    let mut airframe = from_core_defaults();
    airframe.model.inertia_kgm2.x *= inertia_scale;
    airframe.model.inertia_kgm2.y *= inertia_scale;
    let mut plant = Plant::clean(airframe);
    plant.perturbations.gyro = GyroNoise {
        rms_radps: Vec3::repeat(noise_radps),
        vibration: None,
        seed,
    };
    plant
}

/// On a [`weak_axis`], with no noise and with a little, the design search from core's defaults
/// completes and every loop it tuned meets the step spec (#1084, #1100).
#[test]
fn design_search_tunes_a_weak_axis_to_the_step_spec() {
    let noises = [(0.0, 1), (0.001, 1), (0.001, 2)];
    let rows = [1.4, 1.6, 1.7, 2.0].map(|scale| noises.map(|noise| (scale, noise)));
    for (inertia_scale, (noise_radps, seed)) in rows.into_iter().flatten() {
        let plant = weak_axis(inertia_scale, noise_radps, seed);
        let run = common::autotune(
            &plant,
            &StagePlan::copter_design_search(),
            AUTOTUNE_TIMEOUT_S,
        );
        let row = format!("inertia x{inertia_scale}, {noise_radps} rad/s, seed {seed}");
        check!(run.all_designed_and_searched(), "{row}: {:?}", run.stages);
        let misses = spec::misses(&plant.with_config(run.config), &TUNED);
        check!(misses.is_empty(), "{row}: {misses:#?}");
    }
}

/// On a [`weak_axis`] of twice the inertia with 10 ms of delay, where a design can sit under the search's maximum and
/// its rate search keep nothing, every stage still completes: the angle design goes back with the
/// rate design, instead of ringing the next stage past its settle (#1084). The tune is slow, so
/// its steps aren't checked.
#[test]
fn design_search_completes_on_a_weak_late_axis() {
    let mut plant = weak_axis(2.0, 0.001, 2);
    plant.perturbations.actuator_delay_s = 0.010;
    let run = common::autotune(
        &plant,
        &StagePlan::copter_design_search(),
        AUTOTUNE_TIMEOUT_S,
    );
    check!(run.all_designed_and_searched_or_kept(), "{:?}", run.stages);
}

/// Every loop's steps, both ways, meet the spec's rise, overshoot, bounce-back and settling
/// targets.
#[test]
fn every_loop_meets_the_step_spec() {
    let misses = spec::misses(&Plant::clean(airframes::quail_x4()), &ALL);
    check!(misses.is_empty(), "{misses:#?}");
}

/// Mean motor command of 56 s of steady hover in RealFlight on the airframe's flown gains
/// (#956): what the model's thrust-to-weight and exponent must reproduce.
const REALFLIGHT_HOVER_MOTOR: f32 = 0.485;

/// How far the sim's hover motor may sit from [`REALFLIGHT_HOVER_MOTOR`]: the RealFlight hover's
/// 10th to 90th percentile spans 0.476–0.498, so ±0.01 is its spread. The exponent at 2.0 puts
/// the sim's at 0.581, a thrust-to-weight of 3.39 at 0.443.
const HOVER_MOTOR_TOLERANCE: f32 = 0.01;

/// Within 0.1 m of [`HOVER_ALTITUDE_M`] after taking off and settling, on the motor command
/// RealFlight hovers at: the hover thrust worked out from the model carries it, and the model's
/// thrust matches RealFlight's at hover. Measured 4.6 cm over the 10 s; 0.1 m leaves twice that.
#[test]
fn holds_a_hover_on_realflights_hover_motor() {
    let mut flight_loop = common::hover(&Plant::clean(airframes::quail_x4()));
    let mut worst_m = 0f32;
    common::fly(&mut flight_loop, 10.0, |flight_loop, _| {
        let altitude_m = flight_loop.state().position_m.z;
        worst_m = worst_m.max((altitude_m - HOVER_ALTITUDE_M).abs());
    });
    check!(worst_m < 0.1, "worst altitude error {worst_m} m");
    let (.., telemetry) = flight_loop.into_parts();
    let (sum, count) = telemetry.iter().fold((0f32, 0u32), |(sum, count), tick| {
        let motors = &tick.actuators.motors[..4];
        (sum + motors.iter().sum::<f32>() / 4.0, count + 1)
    });
    let hover_motor = sum / count as f32;
    check!(
        (hover_motor - REALFLIGHT_HOVER_MOTOR).abs() < HOVER_MOTOR_TOLERANCE,
        "mean motor {hover_motor} over the last {count} ticks"
    );
}

/// The Quail X4's 34-part inertia on roll, pitch, and yaw, in kg·m², where
/// [`airframes::quail_x4`]'s is scaled from `quadcopter_x()`'s
/// (`docs/findings/quail-x4-parts-inertia.md`).
const PARTS_INERTIA_KGM2: Vec3 = Vec3::new(0.0175, 0.0187, 0.0315);

/// A start of the design search as RealFlight's Quail X4 flew it.
#[derive(Clone, Copy, Debug)]
struct Start {
    inertia_kgm2: Vec3,
    /// Scale on the hand tune's rate P.
    p_scale: f32,
    /// Delay before the motors' 60 ms lag.
    delay_s: f32,
    /// White gyro noise, RMS.
    noise_radps: f32,
    seed: u64,
}

/// RealFlight's Quail X4 as the autotunes that lost its lag met it (#959): on a hand tune (rate
/// P 0.756, I 0.54, D 0.0981, angle D 1), with a delay before the motors' lag and gyro noise
/// well under what makes a window read noisy. RealFlight's own windows fit 5.5–8.5 ticks of
/// delay, a tick of it the hold's (`docs/findings/least-squares-loses-long-lag.md`).
fn as_realflight(start: Start) -> Plant {
    let gains = Gains {
        p: 0.756 * start.p_scale,
        i: 0.54,
        d: 0.0981,
    };
    let mut airframe = airframes::quail_x4();
    airframe.model.inertia_kgm2 = start.inertia_kgm2;
    airframe.stabilizer.body_rate.roll_gains = gains;
    airframe.stabilizer.body_rate.pitch_gains = gains;
    airframe.stabilizer.attitude.roll_gains.d = 1.0;
    airframe.stabilizer.attitude.pitch_gains.d = 1.0;
    let mut plant = Plant::clean(airframe);
    plant.perturbations = Perturbations {
        actuator_delay_s: start.delay_s,
        gyro: GyroNoise {
            rms_radps: Vec3::repeat(start.noise_radps),
            vibration: None,
            seed: start.seed,
        },
        ..Default::default()
    };
    plant
}

/// Under a little gyro noise and RealFlight's delay, where the least squares reads part or all
/// of the motors' 60 ms lag as delay, and its design rings at the moment's limit until the stage
/// fails `NotSettled` (#959) or leaves the angle stage a rate loop it finds unstable (#1061),
/// every rate fit reads the lag within a quarter (measured 50.2–55.3 ms), every design holds, and
/// the design search completes. On the model's own inertia and the 34 parts': (rate P scale,
/// delay in s, gyro noise in rad/s, seeds).
#[test]
fn design_search_reads_the_motor_lag_through_a_little_gyro_noise() {
    let modeled = airframes::quail_x4().model.inertia_kgm2;
    let rows = [
        (PARTS_INERTIA_KGM2, 1.0, 0.016, 0.001, &[1, 2][..]),
        (PARTS_INERTIA_KGM2, 1.08 / 0.756, 0.020, 0.002, &[1, 2]),
        (modeled, 1.0, 0.016, 0.002, &[1]),
        (modeled, 1.0, 0.020, 0.002, &[1, 2]),
        (modeled, 1.0, 0.024, 0.002, &[1]),
        (modeled, 1.43, 0.016, 0.002, &[1]),
        (modeled, 1.43, 0.020, 0.002, &[1, 2]),
    ];
    for (inertia_kgm2, p_scale, delay_s, noise_radps, seeds) in rows {
        for &seed in seeds {
            let start = Start {
                inertia_kgm2,
                p_scale,
                delay_s,
                noise_radps,
                seed,
            };
            let run = common::autotune(
                &as_realflight(start),
                &StagePlan::copter_design_search(),
                AUTOTUNE_TIMEOUT_S,
            );
            let lags_ms = run.rate_lags_ms();
            check!(run.unsettled.is_empty(), "{start:?}: lags {lags_ms:?} ms");
            check!(
                run.all_designed_and_searched_or_kept(),
                "{start:?}: {:?}",
                run.stages
            );
            check!(!lags_ms.is_empty(), "{start:?}");
            for lag_ms in lags_ms {
                check!((45.0..=75.0).contains(&lag_ms), "{start:?}: {lag_ms} ms");
            }
        }
    }
}
