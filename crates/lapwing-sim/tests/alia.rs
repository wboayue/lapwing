//! The Alia 250's hover ([`airframes::alia250_hover`]), a full-size multirotor: its autotune converges on
//! core's large-copter search (`StagePlan::large_copter_search`) and design search
//! (`StagePlan::large_copter_design_search`), the second through gyro noise too, every loop meets
//! the autotune's overshoot and bounce-back bands on that plan's steps, its large rate step tests
//! settle on its X-Plane angle I, and it holds a hover through a gust.

mod common;

use assert2::check;
use lapwing::Vec3;
use lapwing::controllers::Gains;
use lapwing::stabilizers::copter::{CopterStabilizerConfig, TunedLoop};
use lapwing::tuning::autotune::{Envelope, Outcome, StagePlan};
use lapwing_sim::airframes::{self, Airframe};
use lapwing_sim::{Gust, GyroNoise, Wind};

use common::spec::{self, ALL, TUNED};
use common::{AUTOTUNE_TIMEOUT_S, AutotuneRun, HOVER_ALTITUDE_M, HOVER_SETTLE_S, Plant, large};

/// How far apart, as a fraction of the larger, a converged gain may be from the airframe's
/// (as `autotune.rs`).
const AGREEMENT: f32 = 0.25;

/// The Alia with every rate P at `rate_p`, every angle P at `angle_p`, and no rate D.
fn started_from(rate_p: f32, angle_p: f32) -> Airframe {
    common::retuned(airframes::alia250_hover(), |target, gains| Gains {
        p: if target.is_rate() { rate_p } else { angle_p },
        d: 0.0,
        ..gains
    })
}

fn tuned_p(config: &CopterStabilizerConfig) -> [f32; 4] {
    TUNED.map(|target| target.gains(config).p)
}

/// From rate P 1 and 3 with angle P 1, the large-copter search tunes every stage to the
/// airframe's gains. A higher angle P on untuned rate loops (2–3), or rate P 0.5, tilts past
/// the envelope's 35° before the search ends.
#[test]
fn autotune_converges_on_the_large_copter_search() {
    converges_on(&StagePlan::large_copter_search(), AutotuneRun::all_tuned);
}

/// From rate P 1 and 3 with angle P 1, the large-copter design search designs every loop, then
/// tunes or keeps each, to the airframe's gains: designed without rate D, rate P 1.65 and 2.75,
/// and searched to 1.49 and 2.48 (#572).
#[test]
fn autotune_converges_on_the_large_copter_design_search() {
    converges_on(
        &StagePlan::large_copter_design_search(),
        AutotuneRun::all_designed_then_searched,
    );
}

/// Through 0.0005 and 0.005 rad/s of gyro noise, two seeds each, the large-copter design search
/// still designs and searches every loop to the airframe's gains: its excitation doesn't clip
/// the slow motors past what a fit allows, and its rate steps' filter keeps the noise from
/// lowering P too far (#1078). Over 20 seeds at 0.005 rad/s the farthest P was 21% off, within
/// [`AGREEMENT`].
#[test]
fn design_search_converges_through_gyro_noise() {
    let noises =
        [(0.0005, 1), (0.0005, 2), (0.005, 1), (0.005, 2)].map(|(rms_radps, seed)| GyroNoise {
            rms_radps: Vec3::repeat(rms_radps),
            vibration: None,
            seed,
        });
    converges_through(
        &noises,
        &StagePlan::large_copter_design_search(),
        AutotuneRun::all_designed_then_searched,
    );
}

/// [`converges_through`] a noiseless gyro.
fn converges_on(plan: &[StagePlan], complete: impl Fn(&AutotuneRun) -> bool) {
    converges_through(&[GyroNoise::default()], plan, complete);
}

/// Runs `plan` through each of `noises` from rate P 1 and 3 with angle P 1, and checks that every
/// run's outcomes are `complete` and every tuned P is within [`AGREEMENT`] of the airframe's.
/// Reports every run that misses.
fn converges_through(
    noises: &[GyroNoise],
    plan: &[StagePlan],
    complete: impl Fn(&AutotuneRun) -> bool,
) {
    let reference = tuned_p(&airframes::alia250_hover().stabilizer);
    let mut misses = Vec::new();
    for noise in noises {
        for rate_p in [1.0, 3.0] {
            let mut plant = Plant::clean(started_from(rate_p, 1.0));
            plant.perturbations.gyro = *noise;
            let run = common::autotune_within(
                &plant,
                plan,
                Envelope::large_copter(),
                4.0 * AUTOTUNE_TIMEOUT_S,
            );
            let row = format!(
                "{} rad/s, seed {}, rate P {rate_p}",
                noise.rms_radps.x, noise.seed
            );
            if !complete(&run) {
                misses.push(format!("{row}: {:?}", run.outcomes()));
                continue;
            }
            let tuned = tuned_p(&run.config);
            for ((target, a), b) in TUNED.into_iter().zip(tuned).zip(reference) {
                let agrees = (a - b).abs() <= AGREEMENT * a.max(b);
                if !agrees {
                    misses.push(format!("{row}, {target:?}: P {a} vs {b}"));
                }
            }
        }
    }
    check!(misses.is_empty(), "{misses:#?}");
}

/// Each loop's steps, both ways, meet ArduPilot's overshoot and bounce-back bands and settle
/// (`spec`). PX4's 0.14 s rate rise isn't held: the motors alone lag 0.17 s.
#[test]
fn every_loop_meets_the_overshoot_bands() {
    let plant = Plant::clean(airframes::alia250_hover());
    let mut misses = Vec::new();
    for target in ALL {
        let (step, max_saturated_s) = large::step(target);
        for step in [step, step.reversed()] {
            // The step, and as long again to settle before it.
            match spec::respond_within(&plant, target, step, 2.0 * step.duration_s + 5.0) {
                None => misses.push(format!("{target:?} {}: no measurement", step.amplitude)),
                Some(m) => {
                    let missed = spec::missed_bands(target, &m, max_saturated_s, None);
                    if !missed.is_empty() {
                        misses.push(format!("{target:?} {}: {missed:?} {m:?}", step.amplitude));
                    }
                }
            }
        }
    }
    check!(misses.is_empty(), "{misses:#?}");
}

/// The angle I the Alia flies in X-Plane, roll and pitch (#576).
const XPLANE_ANGLE_I: [f32; 2] = [0.25, 0.15];

/// On the angle I it flies in X-Plane, the Alia settles after each large roll and pitch rate
/// step and measures both step tests: its lateral loop, slowed for its slow tilt, brakes the
/// step's drift without swinging against the angle loop (#588).
#[test]
fn large_rate_step_tests_settle_on_the_xplane_angle_i() {
    let mut airframe = airframes::alia250_hover();
    for (target, i) in [TunedLoop::Roll, TunedLoop::Pitch]
        .into_iter()
        .zip(XPLANE_ANGLE_I)
    {
        target.gains_mut(&mut airframe.stabilizer).i = i;
    }
    for target in [TunedLoop::RollRate, TunedLoop::PitchRate] {
        let run = common::autotune_within(
            &Plant::clean(airframe),
            &[StagePlan::large_copter_step_test(target)],
            Envelope::large_copter(),
            AUTOTUNE_TIMEOUT_S,
        );
        check!(
            run.outcomes() == [(target, Ok(Outcome::Measured))],
            "{:?}",
            run.stages
        );
    }
}

/// Takes off to the hover point in `wind`, settles, and holds for `hold_s`: the largest
/// altitude error and distance from the point, and the distance at the end.
fn hold(wind: Wind, hold_s: f32) -> (f32, f32, f32) {
    let mut flight_loop = common::hover(&Plant::in_wind(airframes::alia250_hover(), wind));
    let (mut altitude_m, mut horizontal_m, mut final_m) = (0f32, 0f32, 0f32);
    common::fly(&mut flight_loop, hold_s, |flight_loop, _| {
        let position = flight_loop.state().position_m;
        altitude_m = altitude_m.max((position.z - HOVER_ALTITUDE_M).abs());
        horizontal_m = horizontal_m.max(position.xy().norm());
        final_m = position.xy().norm();
    });
    (altitude_m, horizontal_m, final_m)
}

#[test]
fn holds_the_hover_in_calm_air() {
    let (altitude_m, horizontal_m, _) = hold(Wind::default(), 10.0);
    check!(altitude_m < common::CALM_ALTITUDE_M);
    check!(horizontal_m < common::CALM_HORIZONTAL_M);
}

/// `hover.rs`'s gust (5 m/s across for 2 s), held 30 s: measured 0.02 m of altitude, 0.33 m
/// away at most, 0.03 m away at the end; bands at about twice that.
#[test]
fn rides_out_a_gust_and_returns() {
    let wind = Wind {
        steady_mps: Vec3::zeros(),
        gust: Some(Gust {
            start_s: HOVER_SETTLE_S + 1.0,
            duration_s: 2.0,
            peak_mps: Vec3::new(0.0, 5.0, 0.0),
        }),
    };
    let (altitude_m, horizontal_m, final_m) = hold(wind, 30.0);
    check!(altitude_m < 0.05);
    check!(horizontal_m < 0.7);
    check!(final_m < 0.1);
}
