//! The copter autotune as a board runs it: core's default configs, on `FusionNav`'s estimate of
//! synthesized readings, the fits spread as the ARK FPV spreads them and the autotune stepped
//! between ticks.

mod common;

use std::num::NonZeroUsize;

use assert2::check;
use lapwing::commanders::{AutotuneHold, AutotuneHoldConfig};
use lapwing::estimation::synthetic::{SensorModel, SensorModelConfig};
use lapwing::guidance::copter::{CopterGuidance, CopterGuidanceConfig};
use lapwing::stabilizers::copter::{CopterStabilizer, CopterStabilizerConfig};
use lapwing::tuning::autotune::{Autotune, AutotuneEvent, Envelope, StagePlan, held};
use lapwing::{FlightLoop, FlyOn, Sensed};
use lapwing_sim::airframes;

use common::board;
use common::{ArmThenHover, Plant, TICK};

/// Gyro noise, in rad/s rms: twice the synthesized sensors' default, where core's former angle
/// D of 1.0 left these seeds' angle stages unsettled (#1004).
const GYRO_NOISE_RADPS: f32 = 0.02;

/// Seeds the noise-free board flies: at a motor lag its fits misread, every one failed
/// (`Design(NotALag)`, `Tilt` to 48°, or `YawRate NotSettled`, #1039).
const NOISE_FREE_SEEDS: core::ops::Range<u64> = 0..10;

/// Armed hover before the autotune starts, in s: the HIL runs started 9 s after arming (#306).
const HOVER_BEFORE_S: f32 = 12.0;

/// Longest the hover may take to come armed, in s.
const ARM_LIMIT_S: f32 = 60.0;

/// Longest a run may take, in s: the completed runs finish in under 600 s (#1004).
const RUN_LIMIT_S: f32 = 900.0;

/// Integrated fit rows per tick and angle-design walks per update, as the ARK FPV spreads them.
const BOARD_FIT_ROWS: usize = 1_400;
const BOARD_DESIGN_WALKS: usize = 1;

/// A board on core's defaults (rate P 0.15, angle D [`DEFAULT_ANGLE_D`]) completes the copter
/// autotune on the sim's QuadCopterX through 0.02 rad/s of gyro noise. Seeds 0, 2, and 8 end
/// in `Pitch NotSettled` at an angle D of 1.0 (#1004).
///
/// [`DEFAULT_ANGLE_D`]: lapwing::controllers::attitude::DEFAULT_ANGLE_D
#[test]
fn the_board_at_its_defaults_completes_the_autotune_through_gyro_noise() {
    let plant = common::yaw::yaw_trimmed(airframes::quadcopter_x());
    let failures = fly_board_autotunes(&plant, GYRO_NOISE_RADPS, [0, 2, 8]);
    check!(failures.is_empty(), "{failures:#?}");
}

/// A board on core's defaults completes the copter autotune with no gyro noise, as RealFlight's
/// SITL flies the true state, on QuadCopterX shaped as RealFlight's fits read it (3 ms motor
/// lag, 8 ms actuator delay), within the envelope's tilt on every seed: that lag beside the
/// drag above the CG reads as a long lag its moment weights cancel, which designs a loop that
/// rings or diverges unless the window takes the integrated fit (#1039).
#[test]
fn the_board_at_its_defaults_completes_the_autotune_with_no_gyro_noise() {
    let plant = board::realflight_quadcopter_x();
    let failures = fly_board_autotunes(&plant, 0.0, NOISE_FREE_SEEDS);
    check!(failures.is_empty(), "{failures:#?}");
}

/// Flies the copter autotune as a board on core's defaults, on `plant` through
/// `gyro_noise_radps` of gyro noise, once a seed: each seed's failures, a stage that failed, a
/// run that didn't end on `Complete`, or a tilt past the envelope's, collected across seeds so
/// each reports.
fn fly_board_autotunes(
    plant: &Plant,
    gyro_noise_radps: f32,
    seeds: impl IntoIterator<Item = u64>,
) -> Vec<String> {
    let envelope = Envelope::default();
    let mut failures = Vec::new();
    for seed in seeds {
        let sensors = SensorModel::new(SensorModelConfig {
            seed,
            gyro_noise_radps,
            ..SensorModelConfig::default()
        });
        let commander = AutotuneHold::new(ArmThenHover::default(), AutotuneHoldConfig::default())
            .expect("valid hold");
        let mut flight_loop = FlightLoop::new(
            commander,
            Sensed::new(
                plant.vehicle(),
                sensors,
                board::estimator(),
                FlyOn::Estimate,
            ),
            CopterGuidance::new(CopterGuidanceConfig::default()),
            CopterStabilizer::new(CopterStabilizerConfig::default()),
            plant.airframe.mixer,
            (),
        );
        flight_loop.prime();
        flight_loop.lend_probe_buffer(Box::leak(Box::default()));
        let plan = StagePlan::copter_design_search().map(|stage| {
            stage.spread(
                NonZeroUsize::new(BOARD_FIT_ROWS),
                NonZeroUsize::new(BOARD_DESIGN_WALKS),
            )
        });
        let mut autotune = Autotune::new(&plan, envelope).expect("valid plan");

        let (mut flown_s, mut armed_s) = (0.0, 0.0);
        while armed_s < HOVER_BEFORE_S && flown_s < ARM_LIMIT_S {
            flight_loop.step(TICK);
            flown_s += TICK.as_secs_f32();
            if flight_loop.armed() {
                armed_s += TICK.as_secs_f32();
            }
        }
        if let Err(error) = held::start(&mut autotune, &mut flight_loop) {
            failures.push(format!("seed {seed}: can't start: {error:?}"));
            continue;
        }
        let mut run_s = 0.0;
        let mut last_event = None;
        let mut max_tilt_rad = 0.0f32;
        while autotune.is_running() && run_s < RUN_LIMIT_S {
            // As the board's flight step: the autotune between ticks, then the tick.
            let event = held::step(&mut autotune, &mut flight_loop, TICK.as_secs_f32()).event;
            flight_loop.step(TICK);
            run_s += TICK.as_secs_f32();
            let (roll_rad, pitch_rad, _) =
                lapwing::euler_angles(&flight_loop.vehicle().truth().attitude);
            max_tilt_rad = max_tilt_rad.max(roll_rad.abs()).max(pitch_rad.abs());
            if let Some(AutotuneEvent::StageFailed { target, reason }) = event {
                failures.push(format!(
                    "seed {seed}: {target:?} {reason:?} at {run_s:.0} s"
                ));
            }
            last_event = event.or(last_event);
        }
        if autotune.is_running() {
            failures.push(format!("seed {seed}: running after {RUN_LIMIT_S} s"));
        } else if last_event != Some(AutotuneEvent::Complete) {
            failures.push(format!("seed {seed}: ended on {last_event:?}"));
        }
        if max_tilt_rad > envelope.max_tilt_rad {
            failures.push(format!(
                "seed {seed}: tilted {:.0}°, past the envelope's {:.0}°",
                max_tilt_rad.to_degrees(),
                envelope.max_tilt_rad.to_degrees()
            ));
        }
    }
    failures
}
