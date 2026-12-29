//! The eXplora's hover ([`airframes::explora`]) in its nose-up view, calibrated to RealFlight's
//! autotunes of it (#539, #1053): RealFlight's gains step here as they did there, and the design search
//! designs the gains RealFlight's did; its hover descents hold or swing the nose as RealFlight's
//! do (#647); its faded yaw gains keep the elevons quiet through a forward ramp (#1064). Flown as RealFlight flew it: its exchange delay and gyro noise, and the gyro
//! low-pass at its 40 Hz default.

mod common;

use std::cell::RefCell;
use std::rc::Rc;

use assert2::check;
use lapwing::Vec3;
use lapwing::commanders::{RouteEnd, WaypointFollower};
use lapwing::controllers::Gains;
use lapwing::nalgebra::UnitQuaternion;
use lapwing::stabilizers::copter::{CopterStabilizerConfig, DEFAULT_GYRO_CUTOFF_HZ, TunedLoop};
use lapwing::stabilizers::vtol::YawFadeConfig;
use lapwing::tuning::autotune::{
    AutotuneEvent, COPTER_TILT_STEP, Envelope, KeepReason, Method, Outcome, StagePlan,
};
use lapwing::tuning::{Measurement, ProbeConfig, ProbeStatus, StepConfig, StepSummary};
use lapwing::{FlightMode, TelemetryPublisher, TelemetryRecord};
use lapwing_sim::airframes;
use lapwing_sim::{GyroNoise, Perturbations, Wind};

use common::tailsitter::{
    TailsitterPlant, forward, hover_view_loop, tailsitter_pipeline, view_angles,
};
use common::transition::{FORWARD_AT_S, FORWARD_TIMEOUT_S};
use common::{AUTOTUNE_TIMEOUT_S, AutotuneRun, HOVER_SETTLE_S, spec};

/// RealFlight as the autotune met it: the elevons' rates fit 2–3 ticks of delay, one of them
/// the loop's hold, and the gyro reads about 0.01 rad/s of noise hovering (#539).
fn realflight() -> TailsitterPlant {
    realflight_on(airframes::explora())
}

/// [`realflight`]'s exchange delay and gyro noise on `airframe`.
fn realflight_on(airframe: airframes::TailsitterAirframe) -> TailsitterPlant {
    TailsitterPlant {
        perturbations: Perturbations {
            actuator_delay_s: 0.006,
            gyro: GyroNoise {
                rms_radps: Vec3::repeat(0.01),
                vibration: None,
                seed: 7,
            },
            ..Perturbations::default()
        },
        ..TailsitterPlant::clean(airframe)
    }
}

/// The hover's hand tune on the default gyro low-pass, as RealFlight run 2 flew it (#539).
fn hand_tune() -> CopterStabilizerConfig {
    let gains = |p, i, d| Gains { p, i, d };
    let mut config = CopterStabilizerConfig {
        gyro_cutoff_hz: DEFAULT_GYRO_CUTOFF_HZ,
        ..airframes::explora().stabilizer.hover
    };
    config.body_rate.roll_gains = gains(0.4, 0.2, 0.03);
    config.body_rate.pitch_gains = gains(0.3, 0.5, 0.0);
    config.body_rate.yaw_gains = gains(0.1, 0.05, 0.0);
    config.attitude.roll_gains = gains(4.0, 0.0, 0.0);
    config.attitude.pitch_gains = gains(4.0, 0.0, 0.0);
    config
}

/// RealFlight's autotuned gains, which `explora()` flies (#1053).
fn realflight_tune() -> CopterStabilizerConfig {
    airframes::explora().stabilizer.hover
}

/// Runs `plan` on the [`realflight`] eXplora settled in a hover on `hover`.
fn autotune(hover: CopterStabilizerConfig, plan: &[StagePlan]) -> AutotuneRun {
    autotune_from(realflight(), hover, plan)
}

/// Runs `plan` on `plant` settled in a hover on `hover`.
fn autotune_from(
    plant: TailsitterPlant,
    hover: CopterStabilizerConfig,
    plan: &[StagePlan],
) -> AutotuneRun {
    let mut flight_loop = hover_view_loop(&plant, hover, common::hover_follower());
    common::fly(&mut flight_loop, HOVER_SETTLE_S, |_, _| {});
    common::autotune_on(
        &mut flight_loop,
        plan,
        Envelope::default(),
        AUTOTUNE_TIMEOUT_S,
    )
}

/// `target`'s step test on `plant` flying `hover`.
fn steps(plant: TailsitterPlant, hover: CopterStabilizerConfig, target: TunedLoop) -> StepSummary {
    let run = autotune_from(plant, hover, &[StagePlan::copter_step_test(target)]);
    match run.stages.as_slice() {
        [
            AutotuneEvent::StageDone {
                steps: Some(steps), ..
            },
        ] => *steps,
        other => panic!("{target:?}: {other:?}"),
    }
}

/// How a step test went in RealFlight (the hand tune's #539, the tuned gains' two runs #1053),
/// and how far the sim's may stray:
/// the final value within [`FINAL_BAND`] of RealFlight's range, and its rise as [`Rise`] says.
struct RealFlightSteps {
    final_min: f32,
    final_max: f32,
    rise: Rise,
}

/// What a row holds the sim's rise time to.
enum Rise {
    /// No step rose in RealFlight's window, nor may one here.
    Never,
    /// Not judged: no step rose in RealFlight's window, but the sim's may (the tuned yaw rate).
    Unjudged,
    /// Every step rose, in this many s; the sim's within a factor of [`RISE_FACTOR`].
    Within(f32),
}

/// Most a final value may stray outside RealFlight's range: 0.1 of the step, about the spread of
/// RealFlight's own finals across a test's steps (0.13 on the tuned pitch rate, 0.93–1.06).
const FINAL_BAND: f32 = 0.1;

/// Most a rise time may stray from RealFlight's, as a factor either way: RealFlight's ticks run
/// unevenly (it skipped 50 over run 3), and its 2–3 tick elevon delay against the sim's 2 moves
/// a 64 ms rise by a third.
const RISE_FACTOR: f32 = 2.0;

/// The hand tune's and RealFlight's tuned gains' step tests fly as they did in RealFlight: the
/// hand tune's rate steps never rise and end short, and the tuned ones rise in about RealFlight's
/// time (yaw excepted: it didn't rise in RealFlight's window). The tuned roll rate flies
/// [`realflight_lagged`]: its D cancels RealFlight's motor lag, which `explora()`'s motors don't
/// have, so there it only slows the steps (four of six not risen; #1057).
#[test]
fn realflights_gains_step_as_in_realflight() {
    let steps_were = |final_min, final_max, rise| RealFlightSteps {
        final_min,
        final_max,
        rise,
    };
    // (gains, loop, RealFlight's steps)
    let cases = [
        (
            "hand",
            hand_tune(),
            TunedLoop::RollRate,
            steps_were(0.54, 0.56, Rise::Never),
        ),
        (
            "hand",
            hand_tune(),
            TunedLoop::PitchRate,
            steps_were(0.80, 0.80, Rise::Never),
        ),
        (
            "hand",
            hand_tune(),
            TunedLoop::YawRate,
            steps_were(0.24, 0.36, Rise::Never),
        ),
        (
            "tuned",
            realflight_tune(),
            TunedLoop::RollRate,
            steps_were(0.97, 1.02, Rise::Within(0.151)),
        ),
        (
            "tuned",
            realflight_tune(),
            TunedLoop::PitchRate,
            steps_were(0.93, 1.06, Rise::Within(0.064)),
        ),
        (
            "tuned",
            realflight_tune(),
            TunedLoop::YawRate,
            steps_were(0.88, 0.88, Rise::Unjudged),
        ),
        (
            "tuned",
            realflight_tune(),
            TunedLoop::Roll,
            steps_were(0.97, 0.99, Rise::Within(0.411)),
        ),
        (
            "tuned",
            realflight_tune(),
            TunedLoop::Pitch,
            steps_were(0.99, 1.04, Rise::Within(0.169)),
        ),
    ];
    for (gains, hover, target, flown) in cases {
        let row = format!("{gains} {target:?}");
        let plant = match (gains, target) {
            ("tuned", TunedLoop::RollRate) => realflight_lagged(),
            _ => realflight(),
        };
        let steps = steps(plant, hover, target);
        let (final_min, final_max) = (steps.final_value.min, steps.final_value.max);
        check!(
            final_min >= flown.final_min - FINAL_BAND && final_max <= flown.final_max + FINAL_BAND,
            "{row}: final {final_min}–{final_max}"
        );
        match flown.rise {
            Rise::Never => {
                check!(
                    steps.not_risen == steps.final_value.count,
                    "{row}: {steps:?}"
                );
            }
            Rise::Unjudged => {}
            Rise::Within(rise_s) => {
                let sim_s = steps.rise_time_s.max;
                check!(
                    steps.not_risen == 0
                        && sim_s <= RISE_FACTOR * rise_s
                        && sim_s >= rise_s / RISE_FACTOR,
                    "{row}: rise {sim_s} s against {rise_s} s, {steps:?}"
                );
            }
        }
    }
}

/// The elevons, nose up, that RealFlight's eXplora held settled in a hover on its autotuned
/// gains: the middle half of #399's five runs' hover ticks (below 1.5 m/s of airspeed and
/// 0.3 m/s of climb, 0.1 rad/s of pitch rate, at 0.83–0.95 thrust, above 20 m; median 0.14),
/// about #539's calm hover's 0.11 (#661).
const REALFLIGHT_HOVER_ELEVON: (f32, f32) = (0.04, 0.26);

/// The hover holds the elevons nose up as RealFlight's does: the wash pitches the wing nose down
/// on its own, and the elevons trim it out.
#[test]
fn hovers_on_realflights_elevon_trim() {
    let plant = realflight();
    let mut flight_loop = hover_view_loop(&plant, realflight_tune(), common::hover_follower());
    common::fly(&mut flight_loop, HOVER_SETTLE_S, |_, _| {});
    let telemetry = flight_loop.into_parts().5;
    let elevons: Vec<f32> = telemetry
        .iter()
        .map(|tick| {
            let [left, right, ..] = tick.actuators.servos;
            0.5 * (left + right)
        })
        .collect();
    let mean = elevons.iter().sum::<f32>() / elevons.len() as f32;
    let (low, high) = REALFLIGHT_HOVER_ELEVON;
    check!((low..=high).contains(&mean), "elevons {mean}");
}

/// How far apart, as a fraction of the larger, a design may be from RealFlight's (as
/// `alia.rs`'s agreement).
const AGREEMENT: f32 = 0.25;

/// RealFlight's pitch designs, rate P and angle P: the medians of three runs that kept their tick
/// rate, whose rate designs were 1.64, 1.79, and 1.81 (#1053).
const REALFLIGHT_DESIGNS: [(TunedLoop, f32); 2] =
    [(TunedLoop::PitchRate, 1.7911), (TunedLoop::Pitch, 9.0)];

/// RealFlight's roll designs, rate P and angle P, the same runs' medians: 0.67–0.69 and
/// 2.42–2.46 (#1053). They're designed on the 110 ms motor lag, which only
/// [`realflight_lagged`] flies.
const REALFLIGHT_LAGGED_DESIGNS: [(TunedLoop, f32); 2] =
    [(TunedLoop::RollRate, 0.6753), (TunedLoop::Roll, 2.4552)];

/// Checks that each of `designs` is within [`AGREEMENT`] of what `run` designed.
fn check_designs(run: &AutotuneRun, designs: &[(TunedLoop, f32)]) {
    for &(target, realflight_p) in designs {
        let designed_p = run.stages.iter().find_map(|event| match event {
            AutotuneEvent::StageDone {
                target: done,
                gains,
                outcome: Outcome::Designed,
                ..
            } if *done == target => Some(gains.p),
            _ => None,
        });
        let Some(designed_p) = designed_p else {
            check!(false, "{target:?}: no design in {:?}", run.stages);
            continue;
        };
        check!(
            (designed_p - realflight_p).abs() <= AGREEMENT * designed_p.max(realflight_p),
            "{target:?}: designed {designed_p} against RealFlight's {realflight_p}"
        );
    }
}

/// The loops the searched gains meet [`spec`] on: every loop the autotune tunes but yaw rate
/// (view yaw, the elevons apart), whose searched gains settle short at 0.87 on one step, as
/// RealFlight's tuned yaw rate ends short at 0.84 ([`realflights_gains_step_as_in_realflight`],
/// #539): the wash damps the elevons' roll.
const SPEC_HELD: [TunedLoop; 4] = [
    TunedLoop::RollRate,
    TunedLoop::PitchRate,
    TunedLoop::Roll,
    TunedLoop::Pitch,
];

/// From the hand tune, the design search runs every stage as planned, each pitch design lands
/// within [`AGREEMENT`] of RealFlight's, and the gains it ends on meet ArduPilot's and PX4's
/// step bands ([`spec`]) both ways on [`SPEC_HELD`].
#[test]
fn design_search_designs_realflights_gains() {
    let run = autotune(hand_tune(), &StagePlan::copter_design_search());
    check!(run.all_designed_and_searched(), "{:?}", run.stages);
    let misses = spec_misses(run.config, &SPEC_HELD);
    check!(misses.is_empty(), "{misses:#?}");
    check_designs(&run, &REALFLIGHT_DESIGNS);
}

/// RealFlight's eXplora roll as one of its extended identify windows fit it: differential thrust
/// through a 110 ms motor lag after 8 ms, where `explora()`'s motors reach the 10-tick delay
/// its 3 s window fits (`docs/findings/explora-roll-lag.md`; the sim's motor model, #1057).
fn realflight_lagged() -> TailsitterPlant {
    let mut airframe = airframes::explora();
    airframe.model.wing.motor_time_constant_s = 0.11;
    airframe.model.wing.motor_delay_s = 0.008;
    realflight_on(airframe)
}

/// RealFlight's autotuned roll rate steps, three runs' means (#1053): final 0.94–0.98, risen in
/// 154–162 ms.
const REALFLIGHT_TUNED_ROLL_RATE: RealFlightSteps = RealFlightSteps {
    final_min: 0.94,
    final_max: 0.98,
    rise: Rise::Within(0.158),
};

/// On the lagged eXplora the design search's roll rate steps rise and end near their target, as
/// RealFlight's tuned roll rate's do: the design's D cancels at most
/// [`COPTER_MAX_CANCELLED_LAG_S`](lapwing::tuning::autotune::COPTER_MAX_CANCELLED_LAG_S) of the
/// lag. Cancelling all 110 ms, D acts as the same lag on the setpoint and every step ends near
/// 0.7, none risen. Its roll designs land within [`AGREEMENT`] of RealFlight's.
#[test]
fn design_search_on_the_lagged_roll_steps_up_to_its_target() {
    let plant = realflight_lagged();
    let mut flight_loop = hover_view_loop(&plant, realflight_tune(), common::hover_follower());
    common::fly(&mut flight_loop, HOVER_SETTLE_S, |_, _| {});
    let run = common::autotune_on(
        &mut flight_loop,
        &StagePlan::copter_design_search(),
        Envelope::default(),
        AUTOTUNE_TIMEOUT_S,
    );
    check_designs(&run, &REALFLIGHT_LAGGED_DESIGNS);
    let tuned = run.stages.iter().find_map(|event| match event {
        AutotuneEvent::StageDone {
            target: TunedLoop::RollRate,
            outcome: Outcome::Tuned,
            steps: Some(steps),
            ..
        } => Some(*steps),
        _ => None,
    });
    let Some(steps) = tuned else {
        panic!("no tuned roll rate in {:?}", run.stages);
    };
    let realflight = REALFLIGHT_TUNED_ROLL_RATE;
    let Rise::Within(rise_s) = realflight.rise else {
        unreachable!("RealFlight's tuned roll rate rose");
    };
    let (final_min, final_max) = (steps.final_value.min, steps.final_value.max);
    check!(
        final_min >= realflight.final_min - FINAL_BAND
            && final_max <= realflight.final_max + FINAL_BAND,
        "final {final_min}–{final_max}, {steps:?}"
    );
    let sim_s = steps.rise_time_s.max;
    check!(
        steps.not_risen == 0 && sim_s <= RISE_FACTOR * rise_s && sim_s >= rise_s / RISE_FACTOR,
        "rise {sim_s} s against {rise_s} s, {steps:?}"
    );
}

/// Gyro noise seeds the overdamped start flies.
const OVERDAMPED_SEEDS: [u64; 3] = [7, 8, 9];

/// From a design whose D overdamps the lagged roll, cancelling all 110 ms of the lag, the roll
/// rate search goes back to the run's start rather than tune on steps that never rise: at every
/// P within the overshoot limit they end near 0.7 (#1056).
#[test]
fn an_overdamped_roll_design_is_not_tuned_on_unrisen_steps() {
    let mut plan = StagePlan::copter_design_search();
    for stage in &mut plan {
        if let Method::Design(design) = &mut stage.method {
            design.design.max_cancelled_lag_s = 1.0;
        }
    }
    let start = realflight_tune();
    for seed in OVERDAMPED_SEEDS {
        let mut plant = realflight_lagged();
        plant.perturbations.gyro.seed = seed;
        let run = autotune_from(plant, start, &plan);
        let searched = run.stages.iter().find_map(|event| match event {
            AutotuneEvent::StageDone {
                target: TunedLoop::RollRate,
                outcome: outcome @ (Outcome::Tuned | Outcome::Kept(_)),
                gains,
                steps: Some(steps),
                ..
            } => Some((*outcome, *gains, *steps)),
            _ => None,
        });
        let Some((outcome, gains, steps)) = searched else {
            panic!("seed {seed}: no roll rate search in {:?}", run.stages);
        };
        // The premise: the best P's steps stop short.
        check!(steps.not_risen == steps.count(), "seed {seed}: {steps:?}");
        check!(outcome == Outcome::Kept(KeepReason::Worse), "seed {seed}");
        check!(gains == start.body_rate.roll_gains, "seed {seed}");
    }
}

/// Steps each of `loops`, both ways, on the [`realflight`] eXplora hovering on `hover`, and
/// returns a line for each step that misses the spec (empty when all meet it).
fn spec_misses(hover: CopterStabilizerConfig, loops: &[TunedLoop]) -> Vec<String> {
    let mut misses = Vec::new();
    for &target in loops {
        let step = spec::plan(target).step;
        for step in [step, step.reversed()] {
            let row = format!("{target:?} step {}", step.amplitude);
            let plant = realflight();
            let mut flight_loop = hover_view_loop(&plant, hover, common::hover_follower());
            common::fly(&mut flight_loop, HOVER_SETTLE_S, |_, _| {});
            let status = common::probe_on(
                &mut flight_loop,
                target,
                ProbeConfig::Step(step),
                PROBE_TIMEOUT_S,
            );
            match status {
                Some(ProbeStatus::Done(Measurement::Step(m))) => {
                    let missed = spec::missed_targets(target, &m);
                    if !missed.is_empty() {
                        misses.push(format!("{row}: {} in {m:?}", missed.join(", ")));
                    }
                }
                other => misses.push(format!("{row}: {other:?}")),
            }
        }
    }
    misses
}

/// Simulated seconds a spec step may run: the step's window plus margin (as `spec`'s).
const PROBE_TIMEOUT_S: f32 = 5.0;

/// Hover descents as RealFlight's eXplora flies them, 60 → 20 m over the start
/// (`flights/explora_descent.csv` at `GUID_DESC_MAX`): the autotuned hover holds its nose at
/// 1.5 and 3 m/s of sink, and a soft pitch tune holds it at 1.5 m/s and swings it at 2.5 and
/// 3 m/s, the elevons losing the wash as it sinks (`docs/findings/explora-descent-swing.md`,
/// `docs/findings/explora-belly-forces.md`).
#[test]
fn hover_descents_swing_as_in_realflight() {
    check_descents(&[
        ("tune, 1.5 m/s", realflight_tune(), 1.5, None),
        ("tune, 3 m/s", realflight_tune(), 3.0, None),
        ("soft pitch, 1.5 m/s", soft_pitch_tune(), 1.5, None),
        ("soft pitch, 2.25 m/s", soft_pitch_tune(), 2.25, Some(5.22)),
        ("soft pitch, 2.5 m/s", soft_pitch_tune(), 2.5, Some(6.63)),
        ("soft pitch, 3 m/s", soft_pitch_tune(), 3.0, Some(9.05)),
    ]);
}

/// The soft pitch tune's swing setting in at 2 m/s as RealFlight's does, 3.09°: the row moves
/// with the push and with the zero-α pitch moment tail first, which together set where the
/// elevons trim in a sink, and with the belly drag and the wash's loss in a sink, which damp
/// and undamp it: 3.75° here, 8.66° with no belly drag, 4.67° at a sink loss of 3.3
/// (`docs/findings/explora-belly-forces.md`).
#[test]
fn soft_pitch_descent_swings_as_realflights_at_2_mps() {
    check_descents(&[("soft pitch, 2 m/s", soft_pitch_tune(), 2.0, Some(3.09))]);
}

/// The soft tune's swing at 3 m/s shrinks as its pitch rate P grows, as RealFlight's does: 5.40°
/// at 0.45 and 3.12° at 0.6 (#966). The sim's onset damps faster, 3.55° and 1.71°, 34% and 45%
/// under (`docs/findings/explora-belly-forces.md`).
#[test]
fn soft_pitch_swing_shrinks_with_rate_p_as_realflights() {
    check_descents(&[
        (
            "soft pitch, P 0.45, 3 m/s",
            soft_pitch_tune_at(0.45),
            3.0,
            Some(5.40),
        ),
        (
            "soft pitch, P 0.6, 3 m/s",
            soft_pitch_tune_at(0.6),
            3.0,
            Some(3.12),
        ),
    ]);
}

/// Flies each descent row and checks its view pitch's standard deviation: within
/// [`HOLD_SD_DEG`] where RealFlight held (`None`), within [`SWING_AGREEMENT`] of RealFlight's
/// where it swung. Rows: (case, hover, sink limit m/s, RealFlight's view pitch sd in °).
fn check_descents(cases: &[(&str, CopterStabilizerConfig, f32, Option<f32>)]) {
    for &(case, hover, sink_mps, realflight_sd_deg) in cases {
        let sd_deg = fly_descent(hover, sink_mps).pitch_sd_deg;
        match realflight_sd_deg {
            None => {
                check!(sd_deg <= HOLD_SD_DEG, "{case}: view pitch sd {sd_deg}°");
            }
            Some(expected_deg) => {
                check!(
                    (sd_deg - expected_deg).abs() <= SWING_AGREEMENT * expected_deg,
                    "{case}: view pitch sd {sd_deg}° against RealFlight's {expected_deg}°"
                );
            }
        }
    }
}

/// The elevons trim each descent near RealFlight's: their mean through it sits within
/// [`TRIM_AGREEMENT`] of RealFlight's at each sink, 0.146 at 1.5 m/s to 0.198 at 3. Tail first,
/// the free stream meets the wing's zero-α pitch moment back to front, so the sim keeps three
/// tenths of it there; whole, the trim at 2.5 m/s ran 0.250. The sim's trim still grows faster
/// with the sink, 0.108 from 1.5 to 3 m/s against RealFlight's 0.052, which this doesn't hold
/// it to (`docs/findings/explora-belly-forces.md`).
#[test]
fn hover_descents_trim_their_elevons_as_in_realflight() {
    // (case, hover, sink limit m/s, RealFlight's mean elevon through the descent)
    let cases = [
        ("tune, 1.5 m/s", realflight_tune(), 1.5, 0.146),
        ("soft pitch, 2 m/s", soft_pitch_tune(), 2.0, 0.155),
        ("soft pitch, 2.5 m/s", soft_pitch_tune(), 2.5, 0.169),
        ("tune, 3 m/s", realflight_tune(), 3.0, 0.198),
    ];
    for (case, hover, sink_mps, realflight_elevon) in cases {
        let elevon = fly_descent(hover, sink_mps).mean_elevon;
        check!(
            (elevon - realflight_elevon).abs() <= TRIM_AGREEMENT,
            "{case}: mean elevon {elevon} against RealFlight's {realflight_elevon}"
        );
    }
}

/// Most a descent's mean elevon may sit off RealFlight's, in elevon command: measured 0.034 off
/// at worst (1.5 m/s), where RealFlight's two tunes' means at 3 m/s sit 0.027 apart (0.198,
/// 0.225).
const TRIM_AGREEMENT: f32 = 0.05;

/// Most a held descent's view pitch spreads, standard deviation in °: RealFlight's autotuned
/// hover spread 0.04–0.9° at 1.5–3 m/s (`docs/findings/explora-descent-swing.md`,
/// `docs/findings/explora-belly-forces.md`).
const HOLD_SD_DEG: f32 = 1.0;

/// Share of RealFlight's swing a swinging descent's spread is held to. The descent spans about
/// two of the 3 m/s swings, so its spread moves with their phase: a start 0.7 s earlier in it,
/// with the same peaks, read 10.9° against 12.0° (#958). Two flights of the soft tune at
/// 2.5 m/s spread 6.2° and 6.63°, at 3 m/s 8.4° and 9.05° (`docs/findings/explora-belly-forces.md`).
const SWING_AGREEMENT: f32 = 1.0 / 2.0;

/// The autotuned hover with the [`hand_tune`]'s pitch loops (rate P 0.3, I 0.5, angle P 4), as
/// RealFlight flew it with `--param` on the same descents.
fn soft_pitch_tune() -> CopterStabilizerConfig {
    let hand = hand_tune();
    let mut config = realflight_tune();
    config.body_rate.pitch_gains = hand.body_rate.pitch_gains;
    config.attitude.pitch_gains = hand.attitude.pitch_gains;
    config
}

/// The [`soft_pitch_tune`] with its pitch rate P at `rate_p`, as RealFlight flew it with
/// `--param STAB_RATE_PIT_P`.
fn soft_pitch_tune_at(rate_p: f32) -> CopterStabilizerConfig {
    let mut config = soft_pitch_tune();
    config.body_rate.pitch_gains.p = rate_p;
    config
}

/// Height of the descent's top, in m.
const DESCENT_TOP_M: f32 = 60.0;
/// Height the descent ends at, in m.
const DESCENT_BOTTOM_M: f32 = 20.0;
/// Height clear of each end, in m, where the descent is read: past the start's push over and
/// before the bottom's flare.
const DESCENT_END_CLEAR_M: f32 = 2.5;
/// Simulated seconds the climb and descent take, at 1.5 m/s and margin.
const DESCENT_FLIGHT_S: f32 = 70.0;

/// What a hover descent shows through its read: the view pitch's standard deviation, in °, and
/// the elevons' mean command (nose up positive).
struct Descent {
    pitch_sd_deg: f32,
    mean_elevon: f32,
}

/// The [`realflight`] eXplora on `hover` climbs over the start and descends from
/// [`DESCENT_TOP_M`] to [`DESCENT_BOTTOM_M`] sinking at most `sink_mps`, read
/// [`DESCENT_END_CLEAR_M`] clear of each end.
fn fly_descent(hover: CopterStabilizerConfig, sink_mps: f32) -> Descent {
    let mut plant = realflight();
    plant.airframe.guidance.hover.max_descent_mps = sink_mps;
    let follower = WaypointFollower::new([
        common::waypoint(0.0, 0.0, DESCENT_TOP_M),
        common::waypoint(0.0, 0.0, DESCENT_BOTTOM_M),
    ])
    .expect("two waypoints")
    .with_route_end(RouteEnd::Hold);
    let mut flight_loop = hover_view_loop(&plant, hover, follower);
    let mut reached_top = false;
    let mut lowest_m = f32::INFINITY;
    let mut pitches_deg = Vec::new();
    let mut elevons = Vec::new();
    common::fly(&mut flight_loop, DESCENT_FLIGHT_S, |flight_loop, _| {
        let state = flight_loop.state();
        let height_m = state.position_m.z;
        reached_top |= height_m >= DESCENT_TOP_M - DESCENT_END_CLEAR_M;
        if reached_top {
            lowest_m = lowest_m.min(height_m);
        }
        let descending = height_m < DESCENT_TOP_M - DESCENT_END_CLEAR_M
            && height_m > DESCENT_BOTTOM_M + DESCENT_END_CLEAR_M;
        if reached_top && descending {
            let (_, pitch_rad, _) = view_angles(state);
            pitches_deg.push(pitch_rad.to_degrees());
            let servos = flight_loop
                .telemetry()
                .last()
                .expect("a tick")
                .actuators
                .servos;
            // The two elevons: their mean pitches the wing.
            elevons.push((servos[0] + servos[1]) / 2.0);
        }
    });
    // The whole descent was read, not one cut short by the flight's time.
    assert!(
        lowest_m <= DESCENT_BOTTOM_M + DESCENT_END_CLEAR_M,
        "descended only to {lowest_m} m"
    );
    Descent {
        pitch_sd_deg: sd(&pitches_deg),
        mean_elevon: mean(&elevons),
    }
}

/// The mean of `values`.
fn mean(values: &[f32]) -> f32 {
    values.iter().sum::<f32>() / values.len() as f32
}

/// The standard deviation of `values`.
fn sd(values: &[f32]) -> f32 {
    let mean_value = mean(values);
    mean(
        &values
            .iter()
            .map(|value| (value - mean_value).powi(2))
            .collect::<Vec<_>>(),
    )
    .sqrt()
}

/// One direction of a RealFlight diagonal descent: (horizontal air along the belly m/s,
/// positive belly first; mean elevon command, nose up positive).
type RealFlightDiagonal = (f32, f32);

/// RealFlight's diagonal descents on the autotuned hover (#966, build `46b1cd67`): sink limit
/// m/s, then belly first and back first.
const REALFLIGHT_DIAGONALS: [(f32, RealFlightDiagonal, RealFlightDiagonal); 3] = [
    (1.5, (0.55, 0.370), (-0.61, -0.119)),
    (2.0, (0.46, 0.477), (-0.46, -0.197)),
    (2.5, (0.44, 0.643), (-0.34, -0.306)),
];

/// Share the belly air may stray from RealFlight's, held on the pair's mean (belly first's and
/// back first's sizes averaged): the sim reads 0.57, 0.52, and 0.475 m/s at 1.5, 2, and 2.5 m/s
/// against 0.58, 0.46, and 0.39, 22% over at 2.5 (#966). Each direction alone isn't held: back
/// first at 2.5 m/s reads 0.48 against RealFlight's 0.34, 41% over, where RealFlight's pair
/// splits 0.44 and 0.34 and the sim's sits even.
const DIAGONAL_AIR_AGREEMENT: f32 = 0.25;

/// Most the elevons' halves may stray from RealFlight's, in elevon command: the half that
/// flips with direction (the drag's moment) and the half that doesn't (the sink's trim).
/// Measured 0.032 off at worst on the first, 0.041 on the second (2.5 m/s, #966); RealFlight's
/// even half sits up to 0.02 under its straight descents' trims.
const DIAGONAL_ELEVON_BAND: f32 = 0.05;

/// Least share of a diagonal descent's read spent on the tilt cap: RealFlight's rode it the
/// whole steady sink, the sim's too (#966).
const DIAGONAL_MIN_ON_CAP: f32 = 0.95;

/// Diagonal descents, `flights/explora_descent_diagonal.csv` and `_back.csv`: from 60 m over the
/// start to 20 m 25 m north, belly first, or south, back first, at 3 m/s cruise, on the tilt
/// cap through the steady sink. They drag and trim as RealFlight's: the belly's air (which the
/// cap's fixed lean makes the drag's measure), the pair's mean within [`DIAGONAL_AIR_AGREEMENT`]
/// (back first at 2.5 m/s alone runs 41% over RealFlight's), each half of the
/// elevons within [`DIAGONAL_ELEVON_BAND`], and the nose held within [`HOLD_SD_DEG`]. With no
/// belly drag the sim's diagonals run 0.76–1.17 m/s of belly air and swing the nose at 1.5 and
/// 2 m/s (`docs/findings/explora-belly-forces.md`).
#[test]
fn diagonal_descents_drag_and_trim_as_realflights() {
    for (sink_mps, realflight_belly, realflight_back) in REALFLIGHT_DIAGONALS {
        let belly = fly_diagonal(realflight_tune(), sink_mps, DIAGONAL_NORTH_M);
        let back = fly_diagonal(realflight_tune(), sink_mps, -DIAGONAL_NORTH_M);
        for (case, diagonal) in [("belly first", &belly), ("back first", &back)] {
            let row = format!("{case}, {sink_mps} m/s: {diagonal:?}");
            check!(diagonal.pitch_sd_deg <= HOLD_SD_DEG, "{row}");
            check!(diagonal.on_cap >= DIAGONAL_MIN_ON_CAP, "{row}");
        }
        let air_mps = (belly.belly_air_mps - back.belly_air_mps) / 2.0;
        let realflight_air_mps = (realflight_belly.0 - realflight_back.0) / 2.0;
        check!(
            (air_mps - realflight_air_mps).abs() <= DIAGONAL_AIR_AGREEMENT * realflight_air_mps,
            "{sink_mps} m/s: belly air {air_mps} against RealFlight's {realflight_air_mps}, {belly:?}, {back:?}"
        );
        let halves = |belly_elevon: f32, back_elevon: f32| {
            (
                (belly_elevon - back_elevon) / 2.0,
                (belly_elevon + back_elevon) / 2.0,
            )
        };
        let (odd, even) = halves(belly.mean_elevon, back.mean_elevon);
        let (realflight_odd, realflight_even) = halves(realflight_belly.1, realflight_back.1);
        check!(
            (odd - realflight_odd).abs() <= DIAGONAL_ELEVON_BAND
                && (even - realflight_even).abs() <= DIAGONAL_ELEVON_BAND,
            "{sink_mps} m/s: elevon halves {odd}, {even} against RealFlight's {realflight_odd}, {realflight_even}"
        );
    }
}

/// How far north the diagonal descents fly, in m.
const DIAGONAL_NORTH_M: f32 = 25.0;
/// Heights the diagonal descent is read between, in m: its steady sink, as RealFlight's was.
const DIAGONAL_READ_M: (f32, f32) = (25.0, 52.0);
/// Least sink a tick of the diagonal's read sinks at, in m/s: as RealFlight's was read.
const DIAGONAL_MIN_SINK_MPS: f32 = 0.5;
/// Simulated seconds the climb and diagonal descent take, at 1.5 m/s and margin.
const DIAGONAL_FLIGHT_S: f32 = 80.0;

/// What a diagonal descent shows through its read.
#[derive(Debug)]
struct Diagonal {
    /// Mean horizontal air along the belly axis, in m/s, positive belly first.
    belly_air_mps: f32,
    /// Mean elevon command, nose up positive.
    mean_elevon: f32,
    /// View pitch standard deviation, in °.
    pitch_sd_deg: f32,
    /// Share of the read's ticks on the tilt cap.
    on_cap: f32,
}

/// The [`realflight`] eXplora on `hover` climbs over the start and descends from
/// [`DESCENT_TOP_M`] to [`DESCENT_BOTTOM_M`] `north_m` north (belly north) at 3 m/s cruise,
/// sinking at most `sink_mps`, read through [`DIAGONAL_READ_M`] while sinking.
fn fly_diagonal(hover: CopterStabilizerConfig, sink_mps: f32, north_m: f32) -> Diagonal {
    let mut plant = realflight();
    plant.airframe.guidance.hover.max_descent_mps = sink_mps;
    let leg = |north_m: f32, altitude_m: f32| lapwing::WaypointCommand {
        cruise_speed_mps: 3.0,
        ..common::waypoint(north_m, 0.0, altitude_m)
    };
    let follower = WaypointFollower::new([leg(0.0, DESCENT_TOP_M), leg(north_m, DESCENT_BOTTOM_M)])
        .expect("two waypoints")
        .with_route_end(RouteEnd::Hold);
    let mut flight_loop = hover_view_loop(&plant, hover, follower);
    let mut reached_top = false;
    let (mut belly_air_mps, mut elevons, mut pitches_deg, mut on_cap) =
        (Vec::new(), Vec::new(), Vec::new(), Vec::new());
    common::fly(&mut flight_loop, DIAGONAL_FLIGHT_S, |flight_loop, _| {
        let state = flight_loop.state();
        let height_m = state.position_m.z;
        reached_top |= height_m >= DESCENT_TOP_M - DESCENT_END_CLEAR_M;
        let (low_m, high_m) = DIAGONAL_READ_M;
        let sinking = state.velocity_mps.z < -DIAGONAL_MIN_SINK_MPS;
        if !(reached_top && (low_m..=high_m).contains(&height_m) && sinking) {
            return;
        }
        let (_, pitch_rad, heading_rad) = view_angles(state);
        // Calm air: the ground velocity is the air's. Along the view heading (the belly's
        // horizontal direction), times the view pitch's cosine onto the tilted belly axis.
        let along_heading_mps =
            state.velocity_mps.x * heading_rad.cos() + state.velocity_mps.y * heading_rad.sin();
        belly_air_mps.push(along_heading_mps * pitch_rad.cos());
        let tick = flight_loop.telemetry().last().expect("a tick");
        elevons.push((tick.actuators.servos[0] + tick.actuators.servos[1]) / 2.0);
        pitches_deg.push(pitch_rad.to_degrees());
        on_cap.push(if tick.saturation.tilt { 1.0 } else { 0.0 });
    });
    assert!(!pitches_deg.is_empty(), "no steady sink read");
    Diagonal {
        belly_air_mps: mean(&belly_air_mps),
        mean_elevon: mean(&elevons),
        pitch_sd_deg: sd(&pitches_deg),
        on_cap: mean(&on_cap),
    }
}

/// Kicked 5° nose up for 0.5 s, `explora()`'s hover moves along its belly with its pitch
/// acceleration as RealFlight's does: the specific force out the belly, fitted by least squares
/// against the pitch acceleration and the belly's speed through the kick, runs as RealFlight's
/// fits from its hovers and swinging descents
/// (`docs/findings/explora-belly-forces.md`).
#[test]
fn the_hover_moves_along_its_belly_with_its_pitch_acceleration() {
    let rows = kicked_hover_rows();
    // Force = push·accel + drag·speed + offset: the push.
    let [push_m, ..] = least_squares(&rows, |row| [row.pitch_accel_radps2, row.belly_mps, 1.0]);
    check!(
        (REALFLIGHT_PUSH_LOW_M..=REALFLIGHT_PUSH_HIGH_M).contains(&push_m),
        "{push_m} m/s² per rad/s²"
    );
}

/// Kicked as above, the hover's belly force follows its pitch rate as RealFlight's calm hovers'
/// does: with the pitch rate added to the fit, its term runs within [`PITCH_RATE_TERM_BAND`]
/// of RealFlight's. The belly drag acts behind the center of mass, where a nose-up rate swings
/// the belly out into the air; through the center of mass the term is about zero (−0.05) (#966).
#[test]
fn the_hovers_belly_force_follows_its_pitch_rate_as_realflights() {
    let rows = kicked_hover_rows();
    // Force = push·accel + drag·speed + rate term·rate + offset: the rate term.
    let [_, _, rate_term_mps2_per_radps, _] = least_squares(&rows, |row| {
        [
            row.pitch_accel_radps2,
            row.belly_mps,
            row.pitch_rate_radps,
            1.0,
        ]
    });
    let (low, high) = PITCH_RATE_TERM_BAND;
    check!(
        (low..=high).contains(&rate_term_mps2_per_radps),
        "{rate_term_mps2_per_radps} m/s² per rad/s"
    );
}

/// The pitch-rate term RealFlight's calm hovers leave in the belly force, m/s² per rad/s:
/// −0.9 to −1.4 (#962's fits, `docs/findings/explora-belly-forces.md`), widened by 0.4 either
/// way, under the 0.5 its hovers spread across. The sim's kick fits −0.70, 0.2 short of
/// RealFlight's range.
const PITCH_RATE_TERM_BAND: (f32, f32) = (-1.8, -0.5);

/// One tick of a kicked hover, as the belly fits read it.
struct KickRow {
    /// Pitch acceleration, rad/s², nose up positive.
    pitch_accel_radps2: f32,
    /// Pitch rate, rad/s, nose up positive.
    pitch_rate_radps: f32,
    /// Speed along body `z`, m/s, positive out the belly.
    belly_mps: f32,
    /// Specific force along body `z`, m/s², positive out the belly.
    belly_force_mps2: f32,
}

/// The [`TailsitterPlant::clean`] eXplora settled in a hover on [`realflight_tune`], kicked 5°
/// nose up for 0.5 s, a row each tick through the kick and its recovery.
fn kicked_hover_rows() -> Vec<KickRow> {
    let plant = TailsitterPlant::clean(airframes::explora());
    let mut flight_loop = hover_view_loop(&plant, realflight_tune(), common::hover_follower());
    common::fly(&mut flight_loop, HOVER_SETTLE_S, |_, _| {});
    let kick = StepConfig {
        amplitude: 5.0_f32.to_radians(),
        duration_s: 0.5,
        ..COPTER_TILT_STEP
    };
    flight_loop.lend_probe_buffer(Box::leak(Box::default()));
    flight_loop
        .start_probe(TunedLoop::Pitch, ProbeConfig::Step(kick))
        .expect("a probe buffer is free");
    let mut rows = Vec::new();
    let mut last_rate_radps = flight_loop.state().angular_velocity_radps.y;
    for _ in 0..common::ticks(PROBE_TIMEOUT_S + KICK_CLEAR_S) {
        flight_loop.step(common::TICK);
        let state = flight_loop.state();
        let rate_radps = state.angular_velocity_radps.y;
        let pitch_accel_radps2 = (rate_radps - last_rate_radps) / common::TICK.as_secs_f32();
        last_rate_radps = rate_radps;
        // Out the belly is body `z`; the specific force is what the accelerometer reads, the
        // acceleration less gravity's (up, `z` up).
        let specific_force_mps2 = state.acceleration_mps2 + Vec3::new(0.0, 0.0, GRAVITY_MPS2);
        rows.push(KickRow {
            pitch_accel_radps2,
            pitch_rate_radps: rate_radps,
            belly_mps: common::in_body_axes(state, state.velocity_mps).z,
            belly_force_mps2: common::in_body_axes(state, specific_force_mps2).z,
        });
    }
    rows
}

/// A north-east-up vector lands on the body axes the frame contract puts it on: a climb is out
/// the nose hovering nose up and out the back (body `−z`) flying level, and north is to the
/// left (body `−y`) heading east. The belly push above reads through this.
#[test]
fn body_axes_read_the_world_up_as_up() {
    let state_at = |roll_rad: f32, pitch_rad: f32, heading_rad: f32| lapwing::VehicleState {
        attitude: UnitQuaternion::from_euler_angles(roll_rad, pitch_rad, heading_rad),
        ..lapwing::VehicleState::default()
    };
    let climb = Vec3::new(0.0, 0.0, 1.0);
    let north = Vec3::new(1.0, 0.0, 0.0);
    // (case, state, world vector north-east-up, body vector forward-right-down)
    let cases = [
        (
            "climbing, level",
            state_at(0.0, 0.0, 0.0),
            climb,
            Vec3::new(0.0, 0.0, -1.0),
        ),
        (
            "climbing, nose up",
            state_at(0.0, core::f32::consts::FRAC_PI_2, 0.0),
            climb,
            Vec3::new(1.0, 0.0, 0.0),
        ),
        (
            "north, heading east",
            state_at(0.0, 0.0, core::f32::consts::FRAC_PI_2),
            north,
            Vec3::new(0.0, -1.0, 0.0),
        ),
    ];
    for (case, state, world_neu, body) in cases {
        let got = common::in_body_axes(&state, world_neu);
        check!((got - body).norm() < 1e-5, "{case}: {got:?}");
    }
}

/// Fewest and most m/s² out the belly per rad/s² of pitch acceleration RealFlight's eXplora
/// shows: 0.39–0.42 over its calm hovers, legs, and the soft tune's swinging descents on this
/// fit, 0.37–0.47 with the pitch rate, elevon command, or pitch angle added to it
/// (`docs/findings/explora-belly-forces.md`).
const REALFLIGHT_PUSH_LOW_M: f32 = 0.37;
const REALFLIGHT_PUSH_HIGH_M: f32 = 0.47;

/// Gravity, in m/s².
const GRAVITY_MPS2: f32 = 9.81;

/// The least-squares coefficients fitting each row's belly force on the `N` regressors
/// `regressors` takes from it, in f64 (normal equations, Gaussian elimination with partial
/// pivoting).
fn least_squares<const N: usize>(
    rows: &[KickRow],
    regressors: impl Fn(&KickRow) -> [f32; N],
) -> [f32; N] {
    let mut normal = [[0.0_f64; N]; N];
    let mut rhs = [0.0_f64; N];
    for row in rows {
        let x = regressors(row).map(f64::from);
        for i in 0..N {
            rhs[i] += x[i] * f64::from(row.belly_force_mps2);
            for j in 0..N {
                normal[i][j] += x[i] * x[j];
            }
        }
    }
    for col in 0..N {
        let pivot = (col..N)
            .max_by(|&a, &b| normal[a][col].abs().total_cmp(&normal[b][col].abs()))
            .expect("a row");
        normal.swap(col, pivot);
        rhs.swap(col, pivot);
        for row in col + 1..N {
            let factor = normal[row][col] / normal[col][col];
            for k in col..N {
                normal[row][k] -= factor * normal[col][k];
            }
            rhs[row] -= factor * rhs[col];
        }
    }
    let mut solution = [0.0_f64; N];
    for row in (0..N).rev() {
        let known: f64 = (row + 1..N).map(|k| normal[row][k] * solution[k]).sum();
        solution[row] = (rhs[row] - known) / normal[row][row];
    }
    solution.map(|value| value as f32)
}

/// The push along the belly that RealFlight's hovering eXplora shows, as a force arm on the
/// sim: over its 2.45–2.49 Hz pitch cycle the belly speed runs 0.41–0.43 m/s per rad/s of pitch
/// rate, which through RealFlight's 4.76/s belly drag in a hover (#473) is 0.43 m/s² per rad/s²
/// of pitch acceleration (`docs/findings/explora-hover-pitch-cycle.md`); on the sim the push is the
/// arm's alone ([`the_hover_moves_along_its_belly_with_its_pitch_acceleration`]).
const REALFLIGHT_PITCH_FORCE_ARM_M: f32 = 0.43;

/// [`REALFLIGHT_PITCH_FORCE_ARM_M`] and 16% more. The hover settles to a 0.53 m arm and cycles
/// from 0.55 (0.13 rad/s rms, #966); leaning the drag feedforward on the wind estimate, it
/// cycled at RealFlight's push (`docs/findings/explora-hover-pitch-cycle.md`).
const PITCH_FORCE_ARM_MARGIN_M: f32 = 0.50;

/// [`realflight`] with the hover pushed along its belly with its pitch at `pitch_force_arm_m`,
/// on `explora()`'s belly drag and the wind model fitted to RealFlight's (#473, #966).
fn realflight_with_belly(pitch_force_arm_m: f32) -> TailsitterPlant {
    let mut plant = realflight();
    plant.airframe.model.belly.pitch_force_arm_m = pitch_force_arm_m;
    plant
}

/// Most a settled hover's pitch rate may run, rms in rad/s: 5°/s, the roll and pitch rate
/// ArduPilot's copter autotune counts as level before a test (`AC_AutoTune::currently_level`,
/// `AUTOTUNE_LEVEL_RATE_RP_CD`). Measured 0.011–0.013 here; leaning the drag feedforward on
/// the wind estimate, 0.86 (`docs/findings/explora-hover-pitch-cycle.md`).
const LEVEL_PITCH_RATE_RADPS: f32 = 5.0 * core::f32::consts::PI / 180.0;

/// Kicked 5° nose up for 0.5 s, the eXplora pushed along its belly as it pitches settles back
/// to a still hover on the committed gains, at RealFlight's push and 16% more: the drag
/// feedforward doesn't lean on the wind estimate, which reads the push as wind and, leaned on,
/// held a 2.5 Hz pitch cycle (#949).
#[test]
fn a_kicked_hover_settles_pushed_along_the_belly() {
    for pitch_force_arm_m in [REALFLIGHT_PITCH_FORCE_ARM_M, PITCH_FORCE_ARM_MARGIN_M] {
        let plant = realflight_with_belly(pitch_force_arm_m);
        let mut flight_loop = hover_view_loop(&plant, realflight_tune(), common::hover_follower());
        common::fly(&mut flight_loop, HOVER_SETTLE_S, |_, _| {});
        let kick = StepConfig {
            amplitude: 5.0_f32.to_radians(),
            duration_s: 0.5,
            ..COPTER_TILT_STEP
        };
        let status = common::probe_on(
            &mut flight_loop,
            TunedLoop::Pitch,
            ProbeConfig::Step(kick),
            PROBE_TIMEOUT_S,
        );
        check!(status.is_some(), "{pitch_force_arm_m} m: the kick ran out");
        common::fly(&mut flight_loop, KICK_CLEAR_S, |_, _| {});
        let mut squares = Vec::new();
        common::fly(&mut flight_loop, KICK_READ_S, |flight_loop, _| {
            squares.push(flight_loop.state().angular_velocity_radps.y.powi(2));
        });
        let rms_radps = (squares.iter().sum::<f32>() / squares.len() as f32).sqrt();
        check!(
            rms_radps <= LEVEL_PITCH_RATE_RADPS,
            "{pitch_force_arm_m} m: pitch rate rms {rms_radps} rad/s"
        );
    }
}

/// Seconds after the kick's probe ends before the hover is read: the kick's own recovery.
const KICK_CLEAR_S: f32 = 5.0;
/// Seconds the kicked hover is read over.
const KICK_READ_S: f32 = 10.0;

/// From the committed gains, the design search runs every stage as planned on the eXplora
/// pushed along its belly as it pitches, 16% past RealFlight's push: its holds settle on
/// ground speed, which the 2.5 Hz pitch cycle kept them from (`main` failed the first, roll
/// rate, unsettled; #949).
#[test]
fn design_search_settles_pushed_along_the_belly() {
    let plant = realflight_with_belly(PITCH_FORCE_ARM_MARGIN_M);
    let mut flight_loop = hover_view_loop(&plant, realflight_tune(), common::hover_follower());
    common::fly(&mut flight_loop, HOVER_SETTLE_S, |_, _| {});
    let run = common::autotune_on(
        &mut flight_loop,
        &StagePlan::copter_design_search(),
        Envelope::default(),
        AUTOTUNE_TIMEOUT_S,
    );
    check!(run.all_designed_and_searched(), "{:?}", run.stages);
}

/// Most the elevons may sit apart through the forward ramp, as half of left less right: twice
/// `main`'s worst RealFlight ramp on yaw rate P 1.02, [`QUIET_APART`] (#1064).
const MAX_APART: f32 = 2.0 * QUIET_APART;

/// The elevons' peak on that worst ramp: RealFlight's `flights/explora_transition.csv` in calm air
/// peaked at 0.053, 0.024, and 0.021 (#1064). Late in the ramp a peak growing below this is noise:
/// `main`'s quiet calm ramp itself grows from 0.010 to 0.022 here.
const QUIET_APART: f32 = 0.053;

/// The end of the ramp, in s, whose two halves show whether the elevons are still ringing up.
const RAMP_END_S: f32 = 0.3;

/// The elevons apart on each tick of a forward ramp, left less right over two.
#[derive(Clone, Default)]
struct RampWatch(Rc<RefCell<Vec<f32>>>);

impl TelemetryPublisher for RampWatch {
    fn publish(&mut self, record: &TelemetryRecord) {
        if record.flight_mode.mode == FlightMode::ToPlane {
            let [left, right, ..] = record.actuators.servos;
            self.0.borrow_mut().push((left - right) / 2.0);
        }
    }
}

/// The elevons apart through a forward ramp: the peak over it, and over each half of its last
/// [`RAMP_END_S`].
#[derive(Debug)]
struct RampApart {
    peak: f32,
    late: [f32; 2],
}

/// `airframe` flown from a hover through a forward ramp in `wind_mps` (blowing toward, NEU).
fn fly_ramp(airframe: airframes::TailsitterAirframe, wind_mps: Vec3) -> RampApart {
    let plant = TailsitterPlant {
        wind: Wind {
            steady_mps: wind_mps,
            ..Wind::default()
        },
        ..realflight_on(airframe)
    };
    let watch = RampWatch::default();
    let mut flight_loop = tailsitter_pipeline(&plant, forward(&airframe), watch.clone());
    common::fly(
        &mut flight_loop,
        FORWARD_AT_S + FORWARD_TIMEOUT_S,
        |_, _| {},
    );
    let apart = watch.0.borrow();
    let peak = |ticks: &[f32]| ticks.iter().fold(0.0, |peak: f32, a| peak.max(a.abs()));
    let half = common::ticks(RAMP_END_S / 2.0);
    assert!(
        apart.len() > 4 * half,
        "the ramp flew: {} ticks",
        apart.len()
    );
    let (early, last) = apart.split_at(apart.len() - half);
    RampApart {
        peak: peak(&apart),
        late: [peak(&early[early.len() - half..]), peak(last)],
    }
}

/// On the autotuned yaw gains the elevons stay quiet through the forward ramp, in calm air and
/// a crosswind; the same gains unfaded ring them, so the fade is what holds them.
#[test]
fn faded_yaw_gains_keep_the_elevons_quiet_through_the_forward_ramp() {
    for (row, wind_mps) in [
        ("calm", Vec3::zeros()),
        ("1.4 m/s crosswind", Vec3::new(0.0, 1.4, 0.0)),
    ] {
        let faded = fly_ramp(airframes::explora(), wind_mps);
        check!(faded.peak < MAX_APART, "{row}: {faded:?}");
        let [early, last] = faded.late;
        check!(last <= early.max(QUIET_APART), "{row}: {faded:?}");

        let mut unfaded = airframes::explora();
        unfaded.stabilizer.yaw_fade = YawFadeConfig::default();
        let unfaded = fly_ramp(unfaded, wind_mps);
        check!(
            unfaded.peak > 5.0 * MAX_APART,
            "{row}, unfaded: {unfaded:?}"
        );
    }
}
