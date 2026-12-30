//! Autotune converges: `StagePlan::copter_design_search` from detuned starts, rate P too low,
//! a little too high, and far too high, tunes every stage to gains that agree with each other.
//! Its rate loops rise close to the fastest P/D pair that meets the spec.

mod common;

use common::robustness::Start;
use common::spec::{self, TUNED};
use common::yaw::{QUADCOPTER_X_YAW_RATE, YawWatch, quadcopter_x_yaw, watched_hover, yaw_trimmed};
use common::{AUTOTUNE_TIMEOUT_S, AutotuneRun, Plant};

use assert2::check;
use lapwing::controllers::Gains;
use lapwing::stabilizers::copter::CopterStabilizerConfig;
use lapwing::stabilizers::copter::TunedLoop;
use lapwing::tuning::autotune::{
    AutotuneAbort, AutotuneEvent, COPTER_LOOP_SHAPING, DesignPlan, Envelope, Method, Outcome,
    SearchPlan, StagePlan, StepTestPlan,
};
use lapwing::tuning::{LoopShapingConfig, StepMetrics};
use lapwing_sim::airframes::{self, Airframe};

/// Rate P multiplier for the low start (the RealFlight example's `--rate-p-scale`).
const LOW_RATE_P_SCALE: f32 = 0.3;

/// Rate P multiplier for a start a little too high: its steps overshoot past the criterion
/// but don't clip.
const MODERATE_RATE_P_SCALE: f32 = 1.5;

/// Rate P multiplier for the high start: its steps clip.
const HIGH_RATE_P_SCALE: f32 = 3.0;

/// How far apart, as a fraction of the larger, two converged gains may be.
const AGREEMENT: f32 = 0.25;

/// `quad_x` with rate P scaled by `rate_p_scale` and angle P at core's default (a third of
/// `quad_x`'s).
fn detuned(rate_p_scale: f32) -> Airframe {
    let defaults = CopterStabilizerConfig::default();
    common::retuned(airframes::quad_x(), |target, gains| Gains {
        p: if target.is_rate() {
            gains.p * rate_p_scale
        } else {
            target.gains(&defaults).p
        },
        ..gains
    })
}

/// Whether `a` and `b` are within [`AGREEMENT`] of the larger.
fn agree(a: f32, b: f32) -> bool {
    (a - b).abs() <= AGREEMENT * a.max(b)
}

/// Each tuned loop's P in `config`.
fn tuned_p(config: &CopterStabilizerConfig) -> [f32; 4] {
    TUNED.map(|target| target.gains(config).p)
}

/// Autotunes `quad_x` from rate P × `rate_p_scale`, checks every loop is designed then
/// searched, and returns each tuned loop's P.
fn autotune_from(rate_p_scale: f32) -> [f32; 4] {
    let run = common::autotune(
        &Plant::clean(detuned(rate_p_scale)),
        &StagePlan::copter_design_search(),
        AUTOTUNE_TIMEOUT_S,
    );
    check!(
        run.all_designed_and_searched(),
        "rate P × {rate_p_scale}: {:?}",
        run.stages
    );
    tuned_p(&run.config)
}

/// From rate P too low, a little too high (its steps overshoot past the criterion), and far
/// too high (its steps clip), the tuned P agree: the fit reads the plant, not the gains it
/// flies on, and each search keeps a result judged by the criterion (#361).
#[test]
fn converges_from_any_start() {
    let low = autotune_from(LOW_RATE_P_SCALE);
    for scale in [MODERATE_RATE_P_SCALE, HIGH_RATE_P_SCALE] {
        let tuned = autotune_from(scale);
        for (index, target) in TUNED.iter().enumerate() {
            check!(
                agree(tuned[index], low[index]),
                "{target:?} from × {scale}: {tuned:?} vs {low:?}"
            );
        }
    }
}

/// Actuator delay past what the fit models (`MAX_DELAY_TICKS`, 40 ms), so its fit misreads
/// the axis and the design rings.
const MISREAD_DELAY_S: f32 = 0.05;

/// The rate margin the misread is designed to, in degrees: with the gyro low-pass modeled and
/// D on the measured rate, the copter's 65° holds even on the misread; 30° is the widest that
/// rings (#373), at [`MISREAD_ANGLE_D`].
const MISREAD_MARGIN_DEG: f32 = 30.0;

/// Angle D of the loop the misread rate loop rides in: its damping makes the 30° design ring.
/// At core's default 0.1 the 30° design holds, and 5° is the widest that rings (#1004).
const MISREAD_ANGLE_D: f32 = 1.0;

/// Times [`misread_design`]'s stage lowers `quad_x`'s own roll rate gains: under
/// [`MISREAD_DELAY_S`] they ring at the moment's limit, and their windows clip and lose the
/// motor lag until the fourth cut.
const MISREAD_LOWERED: i32 = 4;

/// The roll rate design stage on [`MISREAD_DELAY_S`] of delay, from `quad_x`'s roll rate gains
/// lowered `times` times: the plant and the run. The delay, which the fit can't model, stands
/// in for RealFlight's fits that misread the axis (#518).
fn misread_design(times: i32) -> (Plant, AutotuneRun) {
    let mut airframe = airframes::quad_x();
    let roll_rate = &mut airframe.stabilizer.body_rate.roll_gains;
    *roll_rate = common::lowered(*roll_rate, times);
    airframe.stabilizer.attitude.roll_gains.d = MISREAD_ANGLE_D;
    airframe.stabilizer.attitude.pitch_gains.d = MISREAD_ANGLE_D;
    let plant = Plant {
        perturbations: common::robustness::delay(MISREAD_DELAY_S),
        ..Plant::clean(airframe)
    };
    let plan = [StagePlan {
        target: TunedLoop::RollRate,
        method: Method::Design(DesignPlan {
            design: LoopShapingConfig {
                rate_margin_deg: MISREAD_MARGIN_DEG,
                ..COPTER_LOOP_SHAPING
            },
            ..DesignPlan::copter()
        }),
    }];

    let run = common::autotune(&plant, &plan, AUTOTUNE_TIMEOUT_S);
    (plant, run)
}

/// A rate design that rings doesn't hold the settle, goes back, and its loop is fitted again;
/// the third fails the stage and the loop flies its start: here one low enough that its windows
/// don't clip.
#[test]
fn a_design_that_rings_goes_back_to_its_start() {
    let (plant, run) = misread_design(MISREAD_LOWERED);

    check!(run.outcomes() == [(TunedLoop::RollRate, Err(AutotuneAbort::NotSettled))]);
    check!(run.unsettled == [TunedLoop::RollRate; 3]);
    check!(run.lowered.is_empty());
    check!(run.config == plant.airframe.stabilizer);
}

/// From a start whose windows clip, the stage lowers the start before a design rings; once the
/// designs fail it, the loop flies the lowered start, not the one that rang at the limit.
#[test]
fn a_design_that_rings_goes_back_to_its_lowered_start() {
    let (plant, run) = misread_design(0);

    check!(run.outcomes() == [(TunedLoop::RollRate, Err(AutotuneAbort::NotSettled))]);
    check!(run.unsettled == [TunedLoop::RollRate; 3]);
    let start = plant.airframe.stabilizer.body_rate.roll_gains;
    check!(run.lowered.len() == MISREAD_LOWERED as usize);
    for (times, (target, gains)) in (1..).zip(&run.lowered) {
        check!(*target == TunedLoop::RollRate);
        let expected = common::lowered(start, times);
        approx::assert_relative_eq!(gains.p, expected.p, max_relative = 1e-4);
        approx::assert_relative_eq!(gains.i, expected.i, max_relative = 1e-4);
        approx::assert_relative_eq!(gains.d, expected.d, max_relative = 1e-4);
    }
    let last = run.lowered.last().map(|(_, gains)| *gains);
    check!(Some(run.config.body_rate.roll_gains) == last);
}

/// How much slower than the fastest pair the design search's rate loop may rise, as a
/// fraction of the fastest pair's rise: the search's target (#531). Measured: +8% on
/// `quad_x`, +9% on `heavy_quad`, +25% on `racer` (#552), each one 4 ms tick of rise.
const MAX_RISE_EXCESS: f32 = 0.25;

/// Slack on the rise band, in s: half a tick. Rises are whole ticks, so one tick past
/// `racer`'s 16 ms is exactly [`MAX_RISE_EXCESS`], and the slack keeps it clear of `f32`
/// rounding at the threshold.
const RISE_SLACK_S: f32 = 0.5 * common::TICK.as_secs_f32();

/// Multipliers on the tuned rate P and D, each, for the pairs the tuned loop is raced
/// against: 0.5 to 2, 22% apart. They span the fastest pairs that a sweep of P 0.2–6 by D
/// 0.001–0.4 finds (P × 0.92–1.47, D × 0.69–1.62 of the tuned, #531).
fn pair_scales() -> impl Iterator<Item = f32> + Clone {
    (0..8).map(|index| 0.5 * 1.219_f32.powi(index))
}

/// Autotunes `airframe` from core's default gains on the clean plant and checks its roll
/// rate loop rises within [`MAX_RISE_EXCESS`] of the fastest pair whose steps meet the spec.
/// Pitch rate isn't checked: it shares the fit and the design, and tunes to the same gains.
fn rises_near_the_fastest_rate_pair(airframe: Airframe) {
    let clean = Plant::clean(common::robustness::starting(airframe, Start::Low));
    let run = common::autotune(
        &clean,
        &StagePlan::copter_design_search(),
        AUTOTUNE_TIMEOUT_S,
    );
    let tuned = clean.with_config(run.config);
    let target = TunedLoop::RollRate;
    let tuned_gains = target.gains(&run.config);
    let pairs = pair_scales().flat_map(|p_scale| {
        pair_scales().map(move |d_scale| Gains {
            p: tuned_gains.p * p_scale,
            d: tuned_gains.d * d_scale,
            ..tuned_gains
        })
    });

    let tuned_rise_s = spec::rise_s(&tuned, target);
    let fastest = spec::fastest(&tuned, target, pairs);

    let Some((fastest_s, fastest_gains)) = fastest else {
        panic!("no pair meets the spec around {tuned_gains:?}");
    };
    check!(
        tuned_rise_s
            .is_some_and(|rise_s| rise_s <= (1.0 + MAX_RISE_EXCESS) * fastest_s + RISE_SLACK_S),
        "tuned {tuned_gains:?} rises in {tuned_rise_s:?} s; {fastest_gains:?} in {fastest_s} s"
    );
}

/// On `quad_x`, the design search's rate loop rises within a quarter of the fastest pair
/// that meets the spec: the design's D at the fitted lag doesn't hold P back (#531).
#[test]
fn quad_x_design_search_rises_near_the_fastest_rate_pair() {
    rises_near_the_fastest_rate_pair(airframes::quad_x());
}

/// As [`quad_x_design_search_rises_near_the_fastest_rate_pair`], on `heavy_quad`.
#[test]
fn heavy_quad_design_search_rises_near_the_fastest_rate_pair() {
    rises_near_the_fastest_rate_pair(airframes::heavy_quad());
}

/// As [`quad_x_design_search_rises_near_the_fastest_rate_pair`], on `racer` with its gyro
/// low-pass at `RACER_GYRO_CUTOFF_HZ` (#552).
#[test]
fn racer_design_search_rises_near_the_fastest_rate_pair() {
    rises_near_the_fastest_rate_pair(airframes::racer());
}

/// The copter angle step test measures the tuned angle loops of `quad_x` and `heavy_quad`
/// (angle P 9 and 8.54): its 5° steps clip for 5 ticks. At 10° they clip for 13 and 15, past
/// the allowance, so every step runs again until the stage fails `Invalid`, as after every
/// RealFlight QuadCopterX autotune (#310).
#[test]
fn angle_step_test_measures_the_tuned_angle_loops() {
    let plan = [TunedLoop::Roll, TunedLoop::Pitch].map(StagePlan::copter_step_test);
    for (name, airframe) in [
        ("quad_x", airframes::quad_x()),
        ("heavy_quad", airframes::heavy_quad()),
    ] {
        let run = common::autotune(&Plant::clean(airframe), &plan, AUTOTUNE_TIMEOUT_S);
        let measured =
            [TunedLoop::Roll, TunedLoop::Pitch].map(|target| (target, Ok(Outcome::Measured)));
        check!(run.outcomes() == measured, "{name}");
    }
}

/// Angle P for a slow angle loop: the Alia flies 1.03 in X-Plane (#576), where `quad_x`'s
/// position hold doesn't settle after a large rate step even without angle I; at 2 it does.
const SLOW_ANGLE_P: f32 = 2.0;

/// Angle I against [`SLOW_ANGLE_P`] that, integrating the tilt a rate step leaves, kept
/// `quad_x` from settling within 10 s after its first large pitch rate step (#579).
const WINDING_ANGLE_I: f32 = 0.25;

/// How far apart the mean overshoots of the two step tests may be: measured 0.001 apart
/// (0.002 at I 0, 0.001 at [`WINDING_ANGLE_I`]), well inside the spec's 0.1.
const OVERSHOOT_AGREEMENT: f32 = 0.005;

/// On a slow angle loop, angle I doesn't change the large pitch rate step test: the angle loop
/// holds its integral while a step flies its rate setpoint, so with I it settles after each
/// step and measures the overshoot it measures without.
#[test]
fn rate_step_test_is_unchanged_by_angle_i() {
    let target = TunedLoop::PitchRate;
    let overshoot = |angle_i: f32| {
        let mut airframe = airframes::quad_x();
        for angle in [TunedLoop::Roll, TunedLoop::Pitch] {
            let gains = angle.gains_mut(&mut airframe.stabilizer);
            gains.p = SLOW_ANGLE_P;
            gains.i = angle_i;
        }
        let plan = [StagePlan::large_copter_step_test(target)];
        let run = common::autotune(&Plant::clean(airframe), &plan, AUTOTUNE_TIMEOUT_S);
        check!(
            run.outcomes() == [(target, Ok(Outcome::Measured))],
            "I {angle_i}"
        );
        run.stages.iter().find_map(|event| match event {
            AutotuneEvent::StageDone { steps, .. } => steps.and_then(|s| s.overshoot.mean()),
            _ => None,
        })
    };

    let (Some(without), Some(with)) = (overshoot(0.0), overshoot(WINDING_ANGLE_I)) else {
        panic!("a step test measured nothing");
    };

    check!(
        (with - without).abs() < OVERSHOOT_AGREEMENT,
        "{without} vs {with}"
    );
}

/// A yaw rate start with I as high as P, the start QuadCopterX's yaw search met in RealFlight
/// (#296).
const HIGH_I_YAW: Gains = Gains {
    p: 0.6,
    i: 0.6,
    d: 0.0,
};

/// Under a yaw trim as large as QuadCopterX's, the yaw rate search tunes from core's default
/// yaw gains and from [`HIGH_I_YAW`] to gains that agree, and the mixer never clips the
/// moments meanwhile; on QuadCopterX's yaw (`quadcopter_x_yaw`, half `quad_x`'s authority),
/// from its own gains too. Watched over the yaw step test's 1 s, the tuned loop's steps clip
/// within the allowance, rise, and settle, and judged as the search judges a pair, on the two
/// steps' means, overshoot and bounce back within the spec. One at a time they don't: the
/// trim spends 0.40 of the yaw moment in one direction, so the step against it rises slower
/// and the step with it overshoots more (#296, #558).
///
/// A start whose I builds the trim slowly can keep the search from passing anything:
/// `racer`'s own yaw gains (P 1.5, I 0.1) settle with part of the trim on P, and each lower
/// candidate drifts with the trim, overshooting by 0.14–0.28; from I 0.3 they tune to the
/// same P 0.91 as from 0.5 (#296).
#[test]
fn yaw_rate_search_tunes_against_a_yaw_trim() {
    let target = TunedLoop::YawRate;
    let plan = [StagePlan {
        target,
        method: Method::Search(SearchPlan::copter_yaw_rate()),
    }];
    let test = StepTestPlan::copter(target);
    let default_yaw = target.gains(&CopterStabilizerConfig::default());
    let mut rows: Vec<(&str, Airframe, Vec<Gains>)> = airframes::all()
        .into_iter()
        .map(|(name, airframe)| (name, airframe, vec![default_yaw, HIGH_I_YAW]))
        .collect();
    rows.push((
        "QuadCopterX's yaw",
        quadcopter_x_yaw(QUADCOPTER_X_YAW_RATE),
        vec![default_yaw, HIGH_I_YAW, QUADCOPTER_X_YAW_RATE],
    ));
    for (name, airframe, starts) in rows {
        let trimmed = yaw_trimmed(airframe);
        let tuned: Vec<f32> = starts
            .into_iter()
            .map(|start| {
                let plant = trimmed.flying(target, start);
                let watch = YawWatch::default();
                let mut flight_loop = watched_hover(&plant, &watch);
                let clipped_before = watch.mixer_clipped_ticks.get();
                let run = common::autotune_on(
                    &mut flight_loop,
                    &plan,
                    Envelope::default(),
                    AUTOTUNE_TIMEOUT_S,
                );
                let row = format!("{name} from {start:?}");
                check!(run.outcomes() == [(target, Ok(Outcome::Tuned))], "{row}");
                check!(watch.mixer_clipped_ticks.get() == clipped_before, "{row}");
                let tuned = trimmed.with_config(run.config);
                let [up, down] = [test.step, test.step.reversed()]
                    .map(|step| spec::respond(&tuned, target, step).expect("measured"));
                for m in [&up, &down] {
                    check!(m.saturated_s <= test.max_saturated_s, "{row}: {m:?}");
                    check!(m.rise_time_s.is_some(), "{row}: {m:?}");
                    check!(m.settling_time_s.is_some(), "{row}: {m:?}");
                }
                let mean = |of: fn(&StepMetrics) -> f32| (of(&up) + of(&down)) / 2.0;
                check!(
                    mean(|m| m.overshoot) <= spec::MAX_OVERSHOOT,
                    "{row}: {up:?} {down:?}"
                );
                check!(
                    mean(|m| m.bounce_back) <= spec::MAX_RATE_BOUNCE_BACK,
                    "{row}: {up:?} {down:?}"
                );
                target.gains(&run.config).p
            })
            .collect();
        let least = tuned.iter().copied().fold(f32::INFINITY, f32::min);
        let most = tuned.iter().copied().fold(f32::NEG_INFINITY, f32::max);
        check!(agree(least, most), "{name}: {tuned:?}");
    }
}
