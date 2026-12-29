//! Quail X4 ([`airframes::quail_x4`]), the maiden-hover quad: the design search tunes it from
//! core's defaults to the airframe's gains, and on them every loop meets the copter step spec
//! (`common::spec`) and it holds a hover on the motor command RealFlight hovers at (#956).

mod common;

use assert2::check;
use lapwing::Vec3;
use lapwing::controllers::Gains;
use lapwing::stabilizers::copter::{CopterStabilizerConfig, TunedLoop};
use lapwing::tuning::Measurement;
use lapwing::tuning::autotune::{Autotune, AutotuneEvent, Envelope, StagePlan};
use lapwing_sim::airframes::{self, Airframe};
use lapwing_sim::{GyroNoise, Perturbations};

use common::spec::{self, ALL, TUNED};
use common::{AUTOTUNE_TIMEOUT_S, HOVER_ALTITUDE_M, Plant, TICK};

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

/// RealFlight's Quail X4 as the autotunes that lost its lag met it (#959): on a hand tune (P 0.756,
/// I 0.54, D 0.0981), times `p_scale` on P, `delay_s` of delay before the motors' 60 ms lag, and 0.002 rad/s of
/// gyro noise, well under what makes a window read noisy. RealFlight's own windows fit 5.5–8.5
/// ticks of delay, a tick of it the hold's
/// (`docs/findings/least-squares-loses-long-lag.md`).
fn as_realflight(p_scale: f32, delay_s: f32, seed: u64) -> Plant {
    let gains = Gains {
        p: 0.756 * p_scale,
        i: 0.54,
        d: 0.0981,
    };
    let mut airframe = airframes::quail_x4();
    airframe.stabilizer.body_rate.roll_gains = gains;
    airframe.stabilizer.body_rate.pitch_gains = gains;
    airframe.stabilizer.attitude.roll_gains.d = 1.0;
    airframe.stabilizer.attitude.pitch_gains.d = 1.0;
    let mut plant = Plant::clean(airframe);
    plant.perturbations = Perturbations {
        actuator_delay_s: delay_s,
        gyro: GyroNoise {
            rms_radps: Vec3::repeat(0.002),
            vibration: None,
            seed,
        },
        ..Default::default()
    };
    plant
}

/// Under a little gyro noise and RealFlight's delay, where the least squares reads the motors'
/// 60 ms lag as delay and its design rings at the moment's limit until the stage fails
/// `NotSettled` (#959), every rate fit reads the lag within a quarter (the integrated fit reads
/// 54–57 ms here), every design holds, and the design search completes: (rate P scale, delay
/// in s, seed).
#[test]
fn design_search_reads_the_motor_lag_through_a_little_gyro_noise() {
    let rows = [
        (1.0, 0.016, 1),
        (1.0, 0.020, 1),
        (1.0, 0.020, 2),
        (1.0, 0.024, 1),
        (1.43, 0.016, 1),
        (1.43, 0.020, 1),
        (1.43, 0.020, 2),
    ];
    for (p_scale, delay_s, seed) in rows {
        let case = format!("P ×{p_scale}, {delay_s} s, seed {seed}");
        let mut flight_loop = common::hover(&as_realflight(p_scale, delay_s, seed));
        flight_loop.lend_probe_buffer(Box::leak(Box::default()));
        let plan = StagePlan::copter_design_search();
        let mut autotune = Autotune::new(&plan, Envelope::default()).expect("valid plan");
        autotune.start(&flight_loop).expect("armed, idle");
        let mut lags_ms = Vec::new();
        let mut stages = 0;
        for _ in 0..common::ticks(AUTOTUNE_TIMEOUT_S) {
            flight_loop.step(TICK);
            match autotune.update(&mut flight_loop, TICK.as_secs_f32()) {
                Some(AutotuneEvent::Measured {
                    target: TunedLoop::RollRate | TunedLoop::PitchRate,
                    measurement: Measurement::Identify(model),
                }) => lags_ms.push(1000.0 * model.lag_s().unwrap_or(f32::NAN)),
                Some(AutotuneEvent::StageDone { .. }) => stages += 1,
                Some(
                    event @ (AutotuneEvent::Unsettled { .. } | AutotuneEvent::StageFailed { .. }),
                ) => {
                    check!(false, "{case}: {event:?}, lags {lags_ms:?} ms");
                }
                _ => {}
            }
            if !autotune.is_running() {
                break;
            }
        }
        check!(stages == plan.len(), "{case}: {stages} stages");
        check!(!lags_ms.is_empty(), "{case}");
        for lag_ms in lags_ms {
            check!((45.0..=75.0).contains(&lag_ms), "{case}: {lag_ms} ms");
        }
    }
}
