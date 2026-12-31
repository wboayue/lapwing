use crate::controllers::GyroFilters;
use std::cell::{Cell, RefCell};

use approx::relative_eq;
use assert2::check;

use super::*;
use crate::controllers::RATE_I_PER_P;
use crate::tuning::autotune::procedure::Procedure;
use crate::tuning::autotune::{Criterion, Method, Term};
use crate::tuning::{Measurement, ProbeAbort, ProbeConfig, StepAbort, StepMetrics};

/// A hand-tune-like rate loop.
const START: Gains = Gains {
    p: 0.5,
    i: 0.2,
    d: 0.004,
};

/// The most probes a test lets a search ask for.
const MAX_PROBES: usize = 200;

/// A step's metrics; risen in 0.05 s, settling at 0.1 s.
fn metrics(overshoot: f32, bounce_back: f32) -> StepMetrics {
    StepMetrics {
        overshoot,
        bounce_back,
        rise_time_s: Some(0.05),
        settling_time_s: Some(0.1),
        ..Default::default()
    }
}

/// A step that never overshot nor reached 90%.
fn unrisen() -> StepMetrics {
    StepMetrics {
        rise_time_s: None,
        settling_time_s: None,
        ..metrics(0.0, 0.0)
    }
}

/// A probe a slow host stopped, unmeasured.
fn stopped() -> Input {
    Input::Stalled { gains: START }
}

/// What a scripted search did.
#[derive(Debug)]
struct Run {
    /// The gains each step flew, in order.
    flown: Vec<Gains>,
    /// The verdicts, in order.
    verdicts: Vec<Verdict>,
    /// The gains each commit set, in order.
    committed: Vec<Gains>,
    /// How it ended.
    end: Action,
}

impl Run {
    /// The searched term's gain on each judged bracket point (the baseline first).
    fn tried(&self, term: Term) -> Vec<f32> {
        self.verdicts.iter().map(|v| term.get(v.gains)).collect()
    }
}

/// Runs `plan` from [`START`], also the run's start: steps get `step(gains flown)` (`None`:
/// the step aborts).
fn drive(plan: SearchPlan, step: impl Fn(Gains) -> Option<StepMetrics>) -> Run {
    drive_from(plan, START, step)
}

/// As [`drive`], with the loop's gains at the run's start `run_start`.
fn drive_from(
    plan: SearchPlan,
    run_start: Gains,
    step: impl Fn(Gains) -> Option<StepMetrics>,
) -> Run {
    drive_unsettled(plan, run_start, 0, step)
}

/// As [`drive_from`], the first `unsettled` probes timing out in the settle before them.
fn drive_unsettled(
    plan: SearchPlan,
    run_start: Gains,
    mut unsettled: usize,
    step: impl Fn(Gains) -> Option<StepMetrics>,
) -> Run {
    let mut procedure = Procedure::new(Method::Search(plan));
    let mut flown = Vec::new();
    let mut verdicts = Vec::new();
    let mut committed = Vec::new();
    let mut action = procedure.next(Input::Start {
        gains: START,
        inner: None,
        run_start,
        gyro: GyroFilters::low_pass(0.0),
    });
    for _ in 0..MAX_PROBES {
        verdicts.extend(procedure.take_verdict());
        if let Action::Probe {
            commit: Some(gains),
            ..
        } = action
        {
            committed.push(gains);
        }
        let current = committed.last().copied().unwrap_or(START);
        let input = match action {
            Action::Probe { .. } if unsettled > 0 => {
                unsettled -= 1;
                Input::Unsettled { gains: current }
            }
            Action::Probe {
                probe: ProbeConfig::Step(_),
                gains,
                ..
            } => {
                let gains = gains.unwrap_or(current);
                flown.push(gains);
                match step(gains) {
                    Some(metrics) => Input::Measured {
                        measurement: Measurement::Step(metrics),
                        gains: current,
                        stalled: false,
                    },
                    None => Input::Aborted {
                        abort: ProbeAbort::Step(StepAbort::Runaway),
                        gains: current,
                    },
                }
            }
            end => {
                return Run {
                    flown,
                    verdicts,
                    committed,
                    end,
                };
            }
        };
        action = procedure.next(input);
    }
    panic!("no end after {MAX_PROBES} probes");
}

/// A D search judged on bounce-back alone: it starts from [`START`].
fn d_plan() -> SearchPlan {
    SearchPlan {
        term: Term::D,
        criterion: Criterion::Overshoot {
            max_overshoot: 1.0,
            max_bounce_back: 0.1,
            settled_past: None,
        },
        min: 0.001,
        max: 0.03,
        i_per_p: None,
        must_rise: false,
        ..SearchPlan::copter_rate()
    }
}

/// Bounce-back grows with D past `threshold` (0.1 at it).
fn damping(threshold: f32) -> impl Fn(Gains) -> Option<StepMetrics> {
    move |gains| Some(metrics(0.0, 0.1 * gains.d / threshold))
}

/// The gains a run finished with, and how.
fn finished(run: &Run) -> (Gains, Outcome) {
    let Action::Finish { gains, outcome, .. } = run.end else {
        panic!("not finished: {:?}", run.end);
    };
    (gains, outcome)
}

/// From a passing or failing start, the search brackets and bisects to within `resolution` of
/// the threshold, then verifies `margin ×` its largest pass and keeps it.
#[test]
fn search_converges_below_the_threshold() {
    let plan = d_plan();
    // (threshold, start passes)
    let cases = [(0.01, true), (0.02, true), (0.003, false), (0.0015, false)];
    for (threshold, start_passes) in cases {
        let run = drive(plan, damping(threshold));

        let (gains, outcome) = finished(&run);
        check!(outcome == Outcome::Tuned, "{threshold}");
        let lowest = plan.margin * threshold / plan.resolution;
        let highest = plan.margin * threshold;
        check!(
            (lowest..=highest).contains(&gains.d),
            "{threshold}: {}",
            gains.d
        );
        check!(
            gains
                == Gains {
                    d: gains.d,
                    ..START
                },
            "{threshold}: other terms kept"
        );
        check!(run.verdicts[0].passed == start_passes, "{threshold}");
        check!(
            run.verdicts.len() <= 20,
            "{threshold}: {:?}",
            run.tried(Term::D)
        );
    }
}

/// The baseline flies the committed gains; bracket points and the verify fly the candidate,
/// one pair each for the bracket, `test.pairs` for the baseline and verify.
#[test]
fn only_candidates_fly_new_gains() {
    let plan = d_plan();
    let run = drive(plan, damping(0.01));

    let baseline = 2 * plan.test.pairs;
    check!(run.flown[..baseline].iter().all(|gains| *gains == START));
    // Each bracket point is one pair on one gain.
    let tried = run.tried(Term::D);
    for (index, gain) in tried.iter().enumerate().skip(1) {
        let first = baseline + 2 * (index - 1);
        check!(run.flown[first].d == *gain);
        check!(run.flown[first + 1].d == *gain);
    }
    let (gains, _) = finished(&run);
    let verify = &run.flown[run.flown.len() - baseline..];
    check!(verify.iter().all(|flown| *flown == gains));
    check!(run.flown.len() == baseline + 2 * (tried.len() - 1) + baseline);
}

/// Nothing passes down to `min`: the start gains stay.
#[test]
fn no_pass_keeps_the_start() {
    let plan = d_plan();
    let run = drive(plan, |_| Some(metrics(0.0, 1.0)));

    check!(finished(&run) == (START, Outcome::Kept(KeepReason::NoPass)));
    let tried = run.tried(Term::D);
    check!(tried.last() == Some(&plan.min));
    check!(
        tried.windows(2).all(|pair| pair[1] < pair[0]),
        "down only: {tried:?}"
    );
}

/// A step that aborts fails its pair, like a bad response.
#[test]
fn an_aborted_step_fails_its_pair() {
    let threshold = 0.01;
    let run = drive(d_plan(), |gains| {
        (gains.d <= threshold).then(|| metrics(0.0, 0.0))
    });

    let (gains, outcome) = finished(&run);
    check!(outcome == Outcome::Tuned);
    check!(gains.d <= d_plan().margin * threshold);
    check!(
        run.verdicts
            .iter()
            .all(|v| v.passed == (v.gains.d <= threshold))
    );
}

/// A result that flies worse than the baseline (here: slower to settle) leaves the start.
#[test]
fn a_worse_result_keeps_the_start() {
    let run = drive(d_plan(), |gains| {
        Some(StepMetrics {
            settling_time_s: Some(if gains == START { 0.1 } else { 0.2 }),
            ..metrics(0.0, 0.0)
        })
    });

    check!(finished(&run) == (START, Outcome::Kept(KeepReason::Worse)));
    let Action::Finish {
        steps: Some(verify),
        baseline: Some(baseline),
        ..
    } = run.end
    else {
        panic!("no summaries: {:?}", run.end);
    };
    check!(verify.settling_time_s.mean() == Some(0.2));
    check!(baseline.settling_time_s.mean() == Some(0.1));
}

/// A P search whose steps pass the criterion up to `largest_pass` and overshoot past it
/// above.
fn p_plan_reply(
    largest_pass: f32,
    settling_s: impl Fn(Gains) -> f32,
) -> impl Fn(Gains) -> Option<StepMetrics> {
    move |gains| {
        let overshoot = if gains.p <= largest_pass { 0.0 } else { 1.0 };
        Some(StepMetrics {
            settling_time_s: Some(settling_s(gains)),
            ..metrics(overshoot, 0.0)
        })
    }
}

/// A result below its start, the start backed off by `margin`, may settle slower than the
/// start by start ÷ result times the settling ratio (1.2 ÷ 0.9 = 1.33); a result above its
/// start, only by the ratio (#761).
#[test]
fn a_backed_off_start_may_settle_slower_by_its_back_off() {
    let plan = SearchPlan::copter_rate();
    // (case, largest pass, result's settling time, outcome); the start settles at 0.1 s.
    let rows = [
        (
            "the start backed off, 1.25×",
            START.p,
            0.125,
            Outcome::Tuned,
        ),
        (
            "the start backed off, 1.4×",
            START.p,
            0.14,
            Outcome::Kept(KeepReason::Worse),
        ),
        (
            "above the start, 1.25×",
            1.5 * START.p,
            0.125,
            Outcome::Kept(KeepReason::Worse),
        ),
        (
            "above the start, 1.15×",
            1.5 * START.p,
            0.115,
            Outcome::Tuned,
        ),
    ];
    for (case, largest_pass, settling_s, outcome) in rows {
        let reply = p_plan_reply(
            largest_pass,
            |gains| {
                if gains == START { 0.1 } else { settling_s }
            },
        );
        let run = drive(plan, reply);
        let (gains, ended) = finished(&run);
        check!(ended == outcome, "{case}");
        let result = run
            .flown
            .iter()
            .rev()
            .find(|flown| **flown != START)
            .expect("a verify")
            .p;
        check!(
            (result < START.p) == (largest_pass == START.p),
            "{case}: result P {result}"
        );
        if outcome == Outcome::Tuned {
            check!(gains.p == result, "{case}");
        }
    }
}

/// A verify that flies worse than the baseline is judged again against the start gains
/// flown right after it (committed, `test.pairs` pairs), and kept if it flies no worse than
/// them: under a trim the steps before a step change how it flies (#761). The baseline
/// reported is the one that decided.
#[test]
fn a_verify_worse_than_its_baseline_is_judged_against_a_recheck() {
    let plan = SearchPlan::copter_rate();
    let baseline_steps = 2 * plan.test.pairs;
    // (case, the start's settling time once the result has flown, outcome)
    let rows = [
        ("the start settles as slowly", 0.14, Outcome::Tuned),
        (
            "the start settles as before",
            0.1,
            Outcome::Kept(KeepReason::Worse),
        ),
    ];
    for (case, recheck_s, outcome) in rows {
        // The result (above the start) settles at 0.15 s, 1.5× the baseline's 0.1 s.
        // Any gain but the start's flown marks the baseline done.
        let searched = RefCell::new(false);
        let reply = p_plan_reply(1.5 * START.p, |gains| {
            if gains != START {
                *searched.borrow_mut() = true;
                return 0.15;
            }
            if *searched.borrow() { recheck_s } else { 0.1 }
        });
        let run = drive(plan, reply);

        let (_, ended) = finished(&run);
        check!(ended == outcome, "{case}");
        let recheck = &run.flown[run.flown.len() - baseline_steps..];
        check!(recheck.iter().all(|gains| *gains == START), "{case}");
        let Action::Finish {
            steps: Some(verify),
            baseline: Some(baseline),
            ..
        } = run.end
        else {
            panic!("no summaries: {:?}", run.end);
        };
        check!(verify.settling_time_s.mean() == Some(0.15), "{case}");
        check!(baseline.settling_time_s.mean() == Some(recheck_s), "{case}");
    }
}

/// A recheck that misses the criterion doesn't loosen the verify's standard: the verify must
/// then meet the criterion or miss it by no more than the recheck, as against a failing
/// baseline. The baseline passes (overshoot 0, settling 0.1 s); the verify flies worse.
#[test]
fn a_recheck_that_misses_the_criterion_holds_the_verify_to_it() {
    let plan = SearchPlan::copter_rate();
    let passing = |gains: Gains| {
        Some(metrics(
            if gains.p <= 1.5 * START.p { 0.0 } else { 1.0 },
            0.0,
        ))
    };
    let (verified, _) = finished(&drive(plan, passing));
    // (case, recheck's overshoot, verify's overshoot, outcome); the verify settles at 0.2 s.
    let rows = [
        (
            "overshoots past the limit, more than the recheck",
            0.12,
            0.15,
            Outcome::Kept(KeepReason::Worse),
        ),
        (
            "far past the limit, more than the recheck",
            0.3,
            0.33,
            Outcome::Kept(KeepReason::Worse),
        ),
        (
            "past the limit, less than the recheck",
            0.12,
            0.1,
            Outcome::Tuned,
        ),
        ("within the limit, only slower", 0.12, 0.04, Outcome::Tuned),
    ];
    for (case, recheck_overshoot, verify_overshoot, outcome) in rows {
        let searched = RefCell::new(false);
        let reply = |gains: Gains| {
            if gains == verified {
                *searched.borrow_mut() = true;
                return Some(StepMetrics {
                    settling_time_s: Some(0.2),
                    ..metrics(verify_overshoot, 0.0)
                });
            }
            if gains == START {
                let overshoot = if *searched.borrow() {
                    recheck_overshoot
                } else {
                    0.0
                };
                return Some(metrics(overshoot, 0.0));
            }
            passing(gains)
        };
        let run = drive(plan, reply);
        check!(run.flown.last() == Some(&START), "{case}: rechecked");
        let (gains, ended) = finished(&run);
        check!(ended == outcome, "{case}");
        let kept = if outcome == Outcome::Tuned {
            verified
        } else {
            START
        };
        check!(gains == kept, "{case}");
    }
}

/// Only a verify judged against a passing baseline that it completed gets a recheck: one whose
/// steps abort, or whose baseline failed the criterion, ends the search on its own steps.
#[test]
fn a_recheck_follows_only_a_complete_verify_against_a_passing_baseline() {
    let plan = SearchPlan {
        criterion: Criterion::Overshoot {
            max_overshoot: 0.05,
            max_bounce_back: 0.1,
            settled_past: None,
        },
        ..d_plan()
    };
    // The start replies `start`'s overshoot, the verify gains `verify` (`None`: abort), every
    // other candidate passes.
    let respond = |start: f32, verify: Option<(Option<f32>, Gains)>| {
        move |gains: Gains| match verify {
            _ if gains == START => Some(metrics(start, 0.0)),
            Some((replied, verify_gains)) if gains == verify_gains => {
                replied.map(|overshoot| metrics(overshoot, 0.0))
            }
            _ => Some(metrics(0.0, 0.0)),
        }
    };
    // (case, start's overshoot, verify's, kept)
    let rows = [
        ("the verify aborts", 0.0, None, START),
        ("the baseline failed the criterion", 0.15, Some(0.2), START),
    ];
    for (case, start, verify, kept) in rows {
        let (verified, _) = finished(&drive(plan, respond(start, None)));
        let run = drive(plan, respond(start, Some((verify, verified))));
        check!(
            finished(&run) == (kept, Outcome::Kept(KeepReason::Worse)),
            "{case}"
        );
        check!(run.flown.last() == Some(&verified), "{case}: no recheck");
    }
}

/// A recheck flies the committed gains: a vehicle that won't settle before its step fails the
/// stage, as before a verify step, a breach during it fails the stage, as on the baseline,
/// and a step that aborts keeps the start.
#[test]
fn a_recheck_unsettled_or_breached_fails_the_stage_and_an_abort_keeps_the_start() {
    let plan = SearchPlan::copter_rate();
    // The start passes and settles at 0.1 s; above it, steps overshoot; the result, the
    // start backed off, settles at 0.2 s, worse even after the back-off.
    let mut search = Procedure::new(Method::Search(plan));
    let mut action = search.next(Input::start(START));
    let mut rechecking = false;
    for _ in 0..MAX_PROBES {
        let Action::Probe { gains, .. } = action else {
            panic!("ended before the recheck: {action:?}");
        };
        let flown = gains.unwrap_or(START);
        if rechecking {
            break;
        }
        let m = if flown == START {
            metrics(0.0, 0.0)
        } else if flown.p < START.p {
            StepMetrics {
                settling_time_s: Some(0.2),
                ..metrics(0.0, 0.0)
            }
        } else {
            metrics(1.0, 0.0)
        };
        let verifying = flown.p < START.p;
        action = search.next(Input::Measured {
            measurement: Measurement::Step(m),
            gains: START,
            stalled: false,
        });
        rechecking = verifying && matches!(action, Action::Probe { gains: None, .. });
    }
    check!(rechecking);
    let mut aborted = search;
    let mut unsettled = search;
    check!(
        unsettled.next(Input::Unsettled { gains: START })
            == Action::Fail(AutotuneAbort::NotSettled)
    );
    check!(
        search.next(Input::Breached {
            reason: AutotuneAbort::Rate,
            gains: START,
        }) == Action::Fail(AutotuneAbort::Rate)
    );
    let end = aborted.next(Input::Aborted {
        abort: ProbeAbort::Step(StepAbort::Runaway),
        gains: START,
    });
    let Action::Finish { gains, outcome, .. } = end else {
        panic!("not finished: {end:?}");
    };
    check!((gains, outcome) == (START, Outcome::Kept(KeepReason::Worse)));
}

/// A scripted step reply per gains flown (`None`: the step aborts).
type StepReply = fn(Gains) -> Option<StepMetrics>;

/// A search that keeps no result keeps its start only if the start's steps met the criterion;
/// a start that missed it, or whose steps aborted (a design the search was seeded with), gives
/// way to the loop's gains at the run's start.
#[test]
fn a_start_that_never_passed_gives_way_to_the_run_start() {
    let run_start = Gains { d: 0.002, ..START };
    // (case, step reply per gains flown, kept, outcome)
    let rows: [(&str, StepReply, Gains, Outcome); 3] = [
        (
            "nothing passes",
            |_| Some(metrics(0.0, 1.0)),
            run_start,
            Outcome::Kept(KeepReason::NoPass),
        ),
        (
            "the start aborts, nothing else passes",
            |gains| (gains != START).then(|| metrics(0.0, 1.0)),
            run_start,
            Outcome::Kept(KeepReason::NoPass),
        ),
        (
            "the start passes, the result flies worse",
            |gains| {
                Some(StepMetrics {
                    settling_time_s: Some(if gains == START { 0.1 } else { 0.2 }),
                    ..metrics(0.0, 0.0)
                })
            },
            START,
            Outcome::Kept(KeepReason::Worse),
        ),
    ];
    for (case, step, kept, outcome) in rows {
        let run = drive_from(d_plan(), run_start, step);
        check!(finished(&run) == (kept, outcome), "{case}");
    }
}

/// The rate search's step reply on a loop that rises from `rises_from` of P up and overshoots
/// past `largest_pass`.
fn slow_below(rises_from: f32, largest_pass: f32) -> impl Fn(Gains) -> Option<StepMetrics> + Copy {
    move |gains| {
        Some(if gains.p > largest_pass {
            metrics(1.0, 0.0)
        } else if gains.p < rises_from {
            unrisen()
        } else {
            metrics(0.0, 0.0)
        })
    }
}

/// Steps that stop short of 90% send a rate search's P up, not down, and report as not passed;
/// the result is the P whose steps rise.
#[test]
fn unrisen_steps_raise_p_until_they_rise() {
    let (rises_from, largest_pass) = (0.7, 1.2);
    let run = drive(
        SearchPlan::copter_rate(),
        slow_below(rises_from, largest_pass),
    );
    let (kept, outcome) = finished(&run);
    check!(outcome == Outcome::Tuned);
    check!(kept.p > rises_from && kept.p <= largest_pass, "{kept:?}");
    let tried = run.tried(Term::P);
    check!(tried[0] == START.p && tried[1] > START.p, "{tried:?}");
    for verdict in &run.verdicts {
        let p = verdict.gains.p;
        let good = p >= rises_from && p <= largest_pass;
        check!(verdict.passed == good, "P {p}");
    }
}

/// A plan that doesn't ask its steps to rise (yaw rate) keeps gains whose steps never do.
#[test]
fn unrisen_steps_pass_a_search_that_does_not_ask_a_rise() {
    let run = drive(SearchPlan::copter_yaw_rate(), slow_below(f32::MAX, 1.2));
    let (kept, outcome) = finished(&run);
    check!(outcome == Outcome::Tuned);
    check!(kept.p > START.p, "{kept:?}");
    check!(run.verdicts.iter().any(|verdict| verdict.passed));
}

/// A result whose steps don't rise is never kept, whatever the baseline did, and flies no
/// recheck: the start stays if its own steps were good, else the run's start.
#[test]
fn a_result_that_does_not_rise_is_not_kept() {
    let run_start = Gains { d: 0.002, ..START };
    // (case, the start's steps, every gain's within the limits but the start's, kept)
    let rows: [(&str, Option<StepMetrics>, Gains); 4] = [
        ("the start rises", Some(metrics(0.0, 0.0)), START),
        ("the start doesn't rise", Some(unrisen()), run_start),
        ("the start overshoots", Some(metrics(0.2, 0.0)), run_start),
        ("the start aborts", None, run_start),
    ];
    for (case, start, kept) in rows {
        let run = drive_from(SearchPlan::copter_rate(), run_start, |gains| {
            if gains == START {
                start
            } else {
                slow_below(f32::MAX, 1.2)(gains)
            }
        });
        check!(
            finished(&run) == (kept, Outcome::Kept(KeepReason::Worse)),
            "{case}"
        );
        check!(run.flown.last() != Some(&START), "{case}: a recheck flew");
    }
}

/// A trim offset that holds one way's steps short of 90% while the other way's rise doesn't make
/// a gain too slow: its pairs pass, and the result is kept.
#[test]
fn steps_held_short_one_way_by_a_trim_pass() {
    let steps = Cell::new(0);
    let run = drive(SearchPlan::copter_rate(), |gains| {
        steps.set(steps.get() + 1);
        if gains.p <= 1.2 && steps.get() % 2 == 0 {
            return Some(unrisen());
        }
        slow_below(0.0, 1.2)(gains)
    });
    let (kept, outcome) = finished(&run);
    check!(outcome == Outcome::Tuned);
    check!(kept.p > START.p, "{kept:?}");
    for verdict in &run.verdicts {
        let p = verdict.gains.p;
        check!(verdict.passed == (p <= 1.2), "P {p}");
    }
}

/// A verify is refused once more than half its four steps stop short.
#[test]
fn a_result_is_refused_past_half_its_steps_unrisen() {
    for (unrisen_steps, refused) in [(2, false), (3, true)] {
        let (kept, outcome) = verify_with_unrisen(unrisen_steps);
        check!(
            (outcome == Outcome::Kept(KeepReason::Worse)) == refused,
            "{unrisen_steps} unrisen: {outcome:?}"
        );
        check!((kept == START) == refused, "{unrisen_steps} unrisen");
    }
}

/// How a rate search from a start that rises ends when its verify's first `unrisen_steps` steps
/// don't. They settle, so only the rise can refuse them.
fn verify_with_unrisen(unrisen_steps: usize) -> (Gains, Outcome) {
    let plan = SearchPlan::copter_rate();
    let (verified, outcome) = finished(&drive(plan, slow_below(0.0, 1.2)));
    check!(outcome == Outcome::Tuned);
    let verify_steps = Cell::new(0);
    let run = drive(plan, |gains| {
        if gains == verified {
            verify_steps.set(verify_steps.get() + 1);
            if verify_steps.get() <= unrisen_steps {
                return Some(StepMetrics {
                    rise_time_s: None,
                    ..metrics(0.0, 0.0)
                });
            }
        }
        slow_below(0.0, 1.2)(gains)
    });
    finished(&run)
}

/// A search whose steps are too slow at every P goes up to `max`, then keeps the run's start.
#[test]
fn too_slow_up_to_the_largest_gain_keeps_the_run_start() {
    let plan = SearchPlan::copter_rate();
    let run_start = Gains { d: 0.002, ..START };
    let run = drive_from(plan, run_start, |_| Some(unrisen()));
    check!(run.tried(Term::P).last() == Some(&plan.max));
    check!(run.verdicts.iter().all(|verdict| !verdict.passed));
    check!(finished(&run) == (run_start, Outcome::Kept(KeepReason::Worse)));
}

/// Start gains whose steps don't rise are no standard, as the baseline or as the recheck: a
/// verify that rose is kept, though it settles slower than they do.
#[test]
fn unrisen_start_steps_are_no_standard_for_the_result() {
    // They settle, sooner than the verify's 0.2 s, so only the rise can rule them out.
    let short = StepMetrics {
        rise_time_s: None,
        ..metrics(0.0, 0.0)
    };
    let risen = metrics(0.0, 0.0);
    let baseline_steps = 2 * SearchPlan::copter_rate().test.pairs;
    // (case, the baseline's steps, the recheck's, the start's steps flown)
    let rows = [
        ("baseline", short, risen, baseline_steps),
        ("recheck", risen, short, 2 * baseline_steps),
    ];
    for (case, baseline, recheck, expected_steps) in rows {
        let start_steps = Cell::new(0);
        let run = drive(SearchPlan::copter_rate(), |gains| {
            if gains == START {
                start_steps.set(start_steps.get() + 1);
                return Some(if start_steps.get() > baseline_steps {
                    recheck
                } else {
                    baseline
                });
            }
            p_plan_reply(1.2, |_| 0.2)(gains)
        });
        check!(start_steps.get() == expected_steps, "{case}");
        check!(finished(&run).1 == Outcome::Tuned, "{case}");
    }
}

/// A P search with `i_per_p` flies each candidate P with I at that share of it, and the
/// result keeps it; without, every candidate keeps the start's I. The start flies as it is.
#[test]
fn candidates_carry_i_at_the_plans_share_of_p() {
    // Overshoot grows with P, past the criterion's 0.05 above P 1.
    let overshoot = |gains: Gains| Some(metrics(0.05 * gains.p, 0.0));
    for i_per_p in [Some(0.2), None] {
        let candidate_i = |p: f32| i_per_p.map_or(START.i, |ratio| ratio * p);
        let plan = SearchPlan {
            i_per_p,
            ..SearchPlan::copter_rate()
        };
        let run = drive(plan, overshoot);
        for gains in &run.flown {
            let expected = if *gains == START {
                START.i
            } else {
                candidate_i(gains.p)
            };
            check!(gains.i == expected, "{i_per_p:?}: {gains:?}");
        }
        let (kept, outcome) = finished(&run);
        check!(outcome == Outcome::Tuned, "{i_per_p:?}");
        check!(kept.i == candidate_i(kept.p), "{i_per_p:?}: {kept:?}");
    }
}

/// The D of [`START`] on a weak axis with its P lowered to `p`: `D × (p ÷ P)^1.5`.
fn weak_axis_d(p: f32) -> f32 {
    START.d * (p / START.p).powf(1.5)
}

/// D falls with P only from a design whose P is above `max` (a weak axis): on the lowered
/// start, every gain flown, and the result. The run's own start, and a design at `max` or under
/// it, keep their D (#1084).
#[test]
fn d_falls_with_p_only_from_a_design_above_max() {
    let run_start = Gains {
        p: 0.15,
        i: 0.03,
        d: 0.003,
    };
    // (case, max, run's start, D at P)
    type DAtP = fn(f32) -> f32;
    let rows: [(&str, f32, Gains, DAtP); 4] = [
        ("a design above max", 0.4, run_start, weak_axis_d),
        ("the run's own start above max", 0.4, START, |_| START.d),
        ("a design at max", START.p, run_start, |_| START.d),
        ("a design under max", 3.0, run_start, |_| START.d),
    ];
    for (case, max, run_start, d_at) in rows {
        let plan = SearchPlan {
            max,
            ..SearchPlan::copter_rate()
        };
        let run = drive_from(plan, run_start, slow_below(0.0, 0.25));

        let (gains, outcome) = finished(&run);
        check!(outcome == Outcome::Tuned, "{case}");
        check!(gains.p < 0.25, "{case}");
        let lowered = usize::from(START.p > max);
        check!(run.committed.len() == lowered, "{case}");
        for gains in run.flown.iter().chain(&run.committed).chain([&gains]) {
            let expected = d_at(gains.p);
            check!(
                relative_eq!(gains.d, expected, max_relative = 1e-5),
                "{case}: {gains:?}, D {expected} expected"
            );
        }
    }
}

/// A weak axis's search that passes nothing puts back the run's start, its D with it (#1084).
#[test]
fn a_weak_axis_with_no_pass_keeps_the_run_start_whole() {
    let run_start = Gains { d: 0.003, ..START };
    let plan = SearchPlan {
        max: 0.4,
        ..SearchPlan::copter_rate()
    };
    let run = drive_from(plan, run_start, |_| Some(metrics(1.0, 0.0)));
    check!(finished(&run) == (run_start, Outcome::Kept(KeepReason::NoPass)));
}

/// Where the weak axis's steps clip in the tests below: under [`START`]'s P.
const CLIPS_ABOVE_P: f32 = 0.45;

/// A step that clips past the allowance above [`CLIPS_ABOVE_P`], and else rises in
/// `rise_s(gains flown)`, within the limits.
fn moment_limited(rise_s: impl Fn(Gains) -> f32) -> impl Fn(Gains) -> Option<StepMetrics> {
    move |gains| {
        Some(StepMetrics {
            saturated_s: if gains.p > CLIPS_ABOVE_P { 0.1 } else { 0.0 },
            rise_time_s: Some(rise_s(gains)),
            ..metrics(0.0, 0.0)
        })
    }
}

/// A rise that D slows, as it does on a weak axis: 0.2 s at [`START`]'s D/P, late in the 0.25 s
/// window.
fn braked_rise_s(gains: Gains) -> f32 {
    0.2 * (gains.d / gains.p) / (START.d / START.p)
}

/// The run's start under a design ([`START`]).
const DESIGNED_FROM: Gains = Gains {
    p: 0.15,
    i: 0.03,
    d: 0.003,
};

/// A design under `max` whose P the clipping holds down, and whose steps then rise late, is
/// searched again with D falling with P, and that result is kept: it rises faster (#1100).
#[test]
fn a_late_result_on_a_moment_limited_axis_is_searched_again_with_less_d() {
    let run = drive_from(
        SearchPlan::copter_rate(),
        DESIGNED_FROM,
        moment_limited(braked_rise_s),
    );

    let (gains, outcome) = finished(&run);
    check!(outcome == Outcome::Tuned);
    check!(gains.p < CLIPS_ABOVE_P && gains.p > 0.8 * CLIPS_ABOVE_P);
    check!(
        relative_eq!(gains.d, weak_axis_d(gains.p), max_relative = 1e-5),
        "{gains:?}"
    );
    check!(run.committed.is_empty());
    // One bracket on the design's D, then one on D falling with P below the design's.
    let second = run.flown.iter().position(|gains| gains.d != START.d);
    assert2::assert!(let Some(second) = second);
    check!(
        run.flown[second].p == run.flown[second - 1].p,
        "starts at the first result's P"
    );
    for gains in &run.flown[second..] {
        let expected = weak_axis_d(gains.p.min(START.p));
        check!(
            relative_eq!(gains.d, expected, max_relative = 1e-5),
            "{gains:?}, D {expected} expected"
        );
    }
}

/// A search runs once, on the design's D, unless its axis is moment limited, its result rises
/// late, and it started from a design with a D whose steps must rise.
#[test]
fn only_a_late_moment_limited_design_is_searched_again() {
    let plan = SearchPlan::copter_rate();
    let any_rise = SearchPlan {
        must_rise: false,
        ..plan
    };
    let late = |_: Gains| 0.2;
    // Half the 0.25 s window, exactly: both are binary fractions.
    let in_time = |_: Gains| 0.125;
    // (case, plan, run's start, rise, clips)
    type Rise = fn(Gains) -> f32;
    let rows: [(&str, SearchPlan, Gains, Rise, bool); 4] = [
        ("rises in time", plan, DESIGNED_FROM, in_time, true),
        ("overshoot bounds P", plan, DESIGNED_FROM, late, false),
        ("the run's own start", plan, START, late, true),
        ("steps needn't rise", any_rise, DESIGNED_FROM, late, true),
    ];
    for (case, plan, run_start, rise_s, clips) in rows {
        let run = drive_from(plan, run_start, |gains| {
            let clipping = moment_limited(rise_s)(gains)?;
            Some(StepMetrics {
                saturated_s: if clips { clipping.saturated_s } else { 0.0 },
                overshoot: if gains.p > CLIPS_ABOVE_P { 1.0 } else { 0.0 },
                ..clipping
            })
        });
        let (gains, outcome) = finished(&run);
        check!(outcome == Outcome::Tuned, "{case}");
        check!(gains.d == START.d, "{case}");
        check!(run.flown.iter().all(|gains| gains.d == START.d), "{case}");
        // Searched again, it would verify twice: the last four steps are the only verify.
        let verified = run.flown.iter().filter(|flown| **flown == gains).count();
        check!(verified == 2 * plan.test.pairs, "{case}");
    }
}

/// A late, moment-limited result is searched again only below the design's P, the one place where D
/// falls. At the design's P or above, the second search would repeat the first on the same D
/// (#1100).
#[test]
fn only_a_result_below_the_design_is_searched_again() {
    let plan = SearchPlan::copter_rate();
    // The result is the bracket's largest pass itself: here the design, the start's gain.
    let no_margin = SearchPlan {
        margin: 1.0,
        ..plan
    };
    // (case, plan, the P above which steps clip, whether it's searched again)
    let rows = [
        ("above the design", plan, 1.2 * START.p, false),
        ("at the design", no_margin, START.p, false),
        ("below the design", plan, 1.08 * START.p, true),
    ];
    for (case, plan, clips_above_p, again) in rows {
        let fly = |plan| {
            drive_from(plan, DESIGNED_FROM, |gains| {
                Some(StepMetrics {
                    saturated_s: if gains.p > clips_above_p { 0.1 } else { 0.0 },
                    rise_time_s: Some(0.2),
                    ..metrics(0.0, 0.0)
                })
            })
        };
        let run = fly(plan);
        // Every step rises, so without `must_rise` the same search runs, but never twice.
        let once = fly(SearchPlan {
            must_rise: false,
            ..plan
        });

        let (gains, outcome) = finished(&run);
        check!(outcome == Outcome::Tuned, "{case}");
        // The second search's steps rise no faster, so the first result stays.
        check!(gains == finished(&once).0, "{case}");
        check!((gains.p < START.p) == again, "{case}: {gains:?}");
        check!((run.flown.len() > once.flown.len()) == again, "{case}");
        check!(
            run.flown.iter().any(|flown| flown.d < START.d) == again,
            "{case}"
        );
    }
}

/// Without a D to lower, a late result is kept as it is, not searched again.
#[test]
fn a_design_without_d_is_not_searched_again() {
    let no_d = Gains { d: 0.0, ..START };
    let mut procedure = Procedure::new(Method::Search(SearchPlan::copter_rate()));
    let mut action = procedure.next(Input::Start {
        gains: no_d,
        inner: None,
        run_start: DESIGNED_FROM,
        gyro: GyroFilters::low_pass(0.0),
    });
    let mut flown = Vec::new();
    while let Action::Probe { gains, .. } = action {
        let gains = gains.unwrap_or(no_d);
        flown.push(gains);
        assert2::assert!(flown.len() < MAX_PROBES);
        assert2::assert!(let Some(metrics) = moment_limited(|_| 0.2)(gains));
        action = procedure.next(Input::Measured {
            measurement: Measurement::Step(metrics),
            gains: no_d,
            stalled: false,
        });
    }
    assert2::assert!(let Action::Finish { gains, outcome, .. } = action);
    check!(outcome == Outcome::Tuned);
    let verified = flown.iter().filter(|flown| **flown == gains).count();
    check!(verified == 2 * SearchPlan::copter_rate().test.pairs);
}

/// The second search's result is kept only if every step of it rises, on average faster than the
/// first's: else the first result stays, `Tuned`, with the steps that verified it. Here steps
/// with less D than the design's fly as each row says.
#[test]
fn a_second_search_that_is_no_faster_keeps_the_first_result() {
    let with_less_d = |overshoot: f32, rise_time_s: Option<f32>| StepMetrics {
        rise_time_s,
        ..metrics(overshoot, 0.0)
    };
    // (case, the steps' overshoot, the up steps' rise in s, the down steps')
    let rows = [
        ("overshoots at every P", 1.0, Some(0.1), Some(0.1)),
        ("as slow", 0.0, Some(0.2), Some(0.2)),
        ("slower", 0.0, Some(0.22), Some(0.22)),
        ("one way stops short", 0.0, Some(0.1), None),
    ];
    for (case, overshoot, up_s, down_s) in rows {
        let steps = Cell::new(0);
        let run = drive_from(SearchPlan::copter_rate(), DESIGNED_FROM, |gains| {
            if gains.d == START.d {
                return moment_limited(|_| 0.2)(gains);
            }
            steps.set(steps.get() + 1);
            let rise_s = if steps.get() % 2 == 1 { up_s } else { down_s };
            Some(with_less_d(overshoot, rise_s))
        });
        let (gains, outcome) = finished(&run);
        check!(steps.get() > 0, "{case}: not searched again");
        check!(outcome == Outcome::Tuned, "{case}");
        check!(gains.d == START.d, "{case}");
        check!(gains.p < CLIPS_ABOVE_P, "{case}");
        assert2::assert!(let
            Action::Finish {
                steps: Some(steps),
                ..
            } = run.end
        );
        check!(steps.rise_time_s.mean() == Some(0.2), "{case}");
        check!(
            steps.count() == 2 * SearchPlan::copter_rate().test.pairs,
            "{case}"
        );
    }
}

/// A start above `max` is lowered and committed either way, but only the run's own start stays
/// lowered when nothing passes; a seeded start (a design) gives way to the run's start.
#[test]
fn only_the_runs_own_start_stays_lowered() {
    let plan = SearchPlan {
        max: START.d / 2.0,
        ..d_plan()
    };
    let lowered = Gains {
        d: plan.max,
        ..START
    };
    let run_start = Gains { d: 0.0015, ..START };
    // (case, run's start, kept)
    let rows = [
        ("the run's own start", START, lowered),
        ("a seeded start", run_start, run_start),
    ];
    for (case, run_start, kept) in rows {
        let run = drive_from(plan, run_start, |_| Some(metrics(0.0, 1.0)));
        check!(run.committed == [lowered], "{case}");
        check!(
            finished(&run) == (kept, Outcome::Kept(KeepReason::NoPass)),
            "{case}"
        );
    }
}

/// A start the vehicle won't settle on is lowered by `factor` each time, with I at the plan's
/// share of the lowered P, committed, and its baseline stepped on it; below `min`, or past
/// `MAX_START_LOWERINGS`, the search fails `NotSettled` (#552).
#[test]
fn an_unsettled_start_is_lowered_until_it_settles() {
    let plan = SearchPlan {
        min: 0.2,
        ..SearchPlan::copter_rate()
    };
    // Divided once per lowering, as the search does.
    let lowered = |times: usize| {
        let p = (0..times).fold(START.p, |p, _| p / plan.factor);
        Gains {
            p,
            i: RATE_I_PER_P * p,
            ..START
        }
    };
    let passing = |_| Some(metrics(0.0, 0.0));
    // (unsettled settles, commits)
    let rows = [
        (1, vec![lowered(1)]),
        (3, vec![lowered(1), lowered(2), lowered(3)]),
    ];
    for (unsettled, commits) in rows {
        let run = drive_unsettled(plan, START, unsettled, passing);
        check!(run.committed == commits, "{unsettled}");
        check!(
            run.flown.first() == commits.last(),
            "{unsettled}: baseline on the lowered start"
        );
        check!(finished(&run).1 == Outcome::Tuned, "{unsettled}");
    }
    // (min, unsettled settles, commits before the failure): a fourth lowering takes 0.5 below
    // `min` 0.2 (0.5 / 1.3⁴); at `min` 0.01 the cap ends it.
    let failing = [
        (0.2, 4, 3),
        (0.01, MAX_START_LOWERINGS + 1, MAX_START_LOWERINGS),
    ];
    for (min, unsettled, commits) in failing {
        let run = drive_unsettled(SearchPlan { min, ..plan }, START, unsettled, passing);
        check!(run.committed.len() == commits, "min {min}");
        check!(
            run.end == Action::Fail(AutotuneAbort::NotSettled),
            "min {min}"
        );
    }
}

/// Past the baseline, committed gains that won't settle fail the search: only the baseline
/// lowers its start.
#[test]
fn an_unsettled_bracket_fails() {
    let plan = d_plan();
    let mut search = Procedure::new(Method::Search(plan));
    let mut action = search.next(Input::start(START));
    for _ in 0..2 * plan.test.pairs {
        check!(matches!(action, Action::Probe { gains: None, .. }));
        action = search.next(Input::Measured {
            measurement: Measurement::Step(metrics(0.0, 0.0)),
            gains: START,
            stalled: false,
        });
    }
    check!(matches!(action, Action::Probe { gains: Some(_), .. }));
    let failed = search.next(Input::Unsettled { gains: START });
    check!(failed == Action::Fail(AutotuneAbort::NotSettled));
}

/// A gain that passes above one that failed (noise) can't widen the bracket: the search still
/// ends, within the first bracket.
#[test]
fn a_non_monotone_response_stays_bounded() {
    // Fails only in a narrow band below a higher passing region.
    let run = drive(d_plan(), |gains| {
        let bad = (0.0065..0.007).contains(&gains.d) || gains.d > 0.02;
        Some(metrics(0.0, if bad { 1.0 } else { 0.0 }))
    });

    let (gains, outcome) = finished(&run);
    check!(outcome == Outcome::Tuned);
    check!(gains.d < 0.0065);
}

/// Invalid steps in a row fail a bracket point (it clips: it can't be shown to pass). On the
/// baseline they leave no baseline but don't end the stage: the search goes on below (#361).
#[test]
fn invalid_steps_fail_a_point_not_the_stage() {
    let plan = d_plan();
    let clipped = |clips: bool| {
        Some(StepMetrics {
            saturated_s: if clips { 1.0 } else { 0.0 },
            ..metrics(0.0, 0.0)
        })
    };
    let baseline_count = |run: &Run| {
        let Action::Finish {
            baseline: Some(baseline),
            ..
        } = run.end
        else {
            panic!("no baseline: {:?}", run.end);
        };
        baseline.count()
    };

    let above_start = drive(plan, |gains| clipped(gains.d > START.d));
    let (gains, outcome) = finished(&above_start);
    check!(outcome == Outcome::Tuned);
    check!(gains.d == plan.margin * START.d);
    check!(
        above_start
            .verdicts
            .iter()
            .all(|v| v.passed == (v.gains.d <= START.d))
    );

    // Clipping from the start gains up: the start fails, the search finds a gain below.
    let from_start = drive(plan, |gains| clipped(gains.d >= START.d));
    let (gains, outcome) = finished(&from_start);
    check!(outcome == Outcome::Tuned, "clipped from the start up");
    check!(gains.d < START.d);
    check!(baseline_count(&from_start) == 0);
    check!(!from_start.verdicts[0].passed);

    let everywhere = drive(plan, |_| clipped(true));
    check!(finished(&everywhere) == (START, Outcome::Kept(KeepReason::NoPass)));
    check!(baseline_count(&everywhere) == 0);
}

/// A start the search would never pick (its term above `max`) flies no baseline: it's lowered
/// to `max` and committed, the search goes straight to its bracket, and the verify meets the
/// criterion itself (#361).
#[test]
fn a_start_above_max_flies_no_baseline() {
    let plan = SearchPlan {
        max: 0.5 * START.d,
        ..d_plan()
    };
    let run = drive(plan, damping(0.001));

    check!(
        run.committed
            == [Gains {
                d: plan.max,
                ..START
            }]
    );
    check!(run.flown.iter().all(|gains| *gains != START));
    let (gains, outcome) = finished(&run);
    check!(outcome == Outcome::Tuned);
    check!(gains.d < plan.max);
}

/// A start at or below `max` commits nothing.
#[test]
fn a_start_within_max_commits_nothing() {
    let run = drive(d_plan(), damping(0.01));
    check!(run.committed.is_empty());
}

/// A baseline that fails the criterion isn't a standard: a result that meets the criterion
/// is kept though it settles slower (a too-high rate P settles fast by overshooting within
/// the settle band, #361). A passing baseline still holds the result to no worse.
#[test]
fn a_failing_baseline_judges_by_the_criterion() {
    // The start overshoots past the criterion but settles at 0.1 s; below it, clean steps
    // that settle at 0.2 s.
    let respond = |start_overshoot: f32| {
        move |gains: Gains| {
            Some(if gains == START {
                metrics(start_overshoot, 0.0)
            } else {
                StepMetrics {
                    settling_time_s: Some(0.2),
                    ..metrics(0.0, 0.0)
                }
            })
        }
    };
    let plan = SearchPlan {
        criterion: Criterion::Overshoot {
            max_overshoot: 0.05,
            max_bounce_back: 0.1,
            settled_past: None,
        },
        ..d_plan()
    };
    // (start overshoot, outcome)
    let cases = [
        (0.08, Outcome::Tuned),
        (0.0, Outcome::Kept(KeepReason::Worse)),
    ];
    for (start_overshoot, expected) in cases {
        let run = drive(plan, respond(start_overshoot));
        let (_, outcome) = finished(&run);
        check!(outcome == expected, "start overshoot {start_overshoot}");
    }
}

/// A verify that misses the criterion is kept over a start that missed it too, if its steps
/// overshoot and bounce back no more than the start's; else the fallback stays (#680). A
/// start that met the criterion still holds the result to no worse
/// (`a_worse_result_keeps_the_start`).
#[test]
fn a_verify_closer_than_a_failing_start_is_kept() {
    let run_start = Gains { d: 0.002, ..START };
    let plan = SearchPlan {
        criterion: Criterion::Overshoot {
            max_overshoot: 0.05,
            max_bounce_back: 0.1,
            settled_past: None,
        },
        ..d_plan()
    };
    // The start replies `start`, the verify gains `verify`'s metrics, every other candidate
    // passes.
    let respond = |start: (f32, f32), verify: Option<((f32, f32), Gains)>| {
        move |gains: Gains| {
            let (overshoot, bounce_back) = match verify {
                _ if gains == START => start,
                Some((replied, verify_gains)) if gains == verify_gains => replied,
                _ => (0.0, 0.0),
            };
            Some(metrics(overshoot, bounce_back))
        }
    };
    let failing = (0.15, 0.23);
    let (verified, outcome) = finished(&drive_from(plan, run_start, respond(failing, None)));
    check!(outcome == Outcome::Tuned);
    // (case, start's overshoot and bounce-back, verify's, kept, outcome)
    let rows = [
        (
            "closer: bounces back past the limit, less than the start",
            failing,
            (0.04, 0.114),
            verified,
            Outcome::Tuned,
        ),
        (
            "bounces back more than the start",
            failing,
            (0.04, 0.3),
            run_start,
            Outcome::Kept(KeepReason::Worse),
        ),
        (
            "overshoots more than the start",
            failing,
            (0.2, 0.114),
            run_start,
            Outcome::Kept(KeepReason::Worse),
        ),
    ];
    for (case, start, verify, kept, expected) in rows {
        let run = drive_from(plan, run_start, respond(start, Some((verify, verified))));
        check!(finished(&run) == (kept, expected), "{case}");
    }
}

/// An angle search judges its verify's distance from the criterion as the criterion reads it,
/// from where steps end and how far past the step they end: a verify that overshoots less from
/// the step but ends further past than a start that ended past the settle band isn't closer
/// (#680).
#[test]
fn an_angle_verify_is_closer_only_if_it_ends_no_further_past() {
    let run_start = Gains { d: 0.002, ..START };
    let plan = SearchPlan {
        criterion: Criterion::Overshoot {
            max_overshoot: 0.05,
            max_bounce_back: 0.05,
            settled_past: Some(0.1),
        },
        ..d_plan()
    };
    // A step that rises to `final_value` and stays there, overshooting `overshoot` from the
    // step.
    let ending = |final_value: f32, overshoot: f32| StepMetrics {
        peak: final_value,
        final_value,
        ..metrics(overshoot, 0.0)
    };
    let respond = |verify: Option<(StepMetrics, Gains)>| {
        move |gains: Gains| {
            Some(match verify {
                _ if gains == START => ending(1.2, 0.2),
                Some((replied, verify_gains)) if gains == verify_gains => replied,
                _ => ending(1.0, 0.0),
            })
        }
    };
    let (verified, outcome) = finished(&drive_from(plan, run_start, respond(None)));
    check!(outcome == Outcome::Tuned);
    // (case, verify's steps, kept, outcome)
    let rows = [
        (
            "ends past the band, less far than the start",
            ending(1.15, 0.15),
            verified,
            Outcome::Tuned,
        ),
        (
            "overshoots less from the step, ends further past",
            ending(1.3, 0.0),
            run_start,
            Outcome::Kept(KeepReason::Worse),
        ),
    ];
    for (case, verify, kept, expected) in rows {
        let run = drive_from(plan, run_start, respond(Some((verify, verified))));
        check!(finished(&run) == (kept, expected), "{case}");
    }
}

/// An input the search didn't ask for fails it.
#[test]
fn a_mismatched_input_fails() {
    let mut search = Procedure::new(Method::Search(d_plan()));
    search.next(Input::start(START));
    let held = Input::Held {
        settled: true,
        gains: START,
    };
    check!(search.next(held) == Action::Fail(AutotuneAbort::Interrupted));
}

/// With no baseline to compare (the start's steps abort), the verify must meet the criterion
/// itself: a result that bounces back too far leaves the start.
#[test]
fn without_a_baseline_the_verify_meets_the_criterion() {
    let plan = d_plan();
    // The start aborts; below it everything passes, except a bouncing `verify` gain.
    let respond = |verify: Option<f32>| {
        move |gains: Gains| {
            let bounce = if Some(gains.d) == verify { 1.0 } else { 0.0 };
            (gains != START).then(|| metrics(0.0, bounce))
        }
    };
    let clean = drive(plan, respond(None));
    let (tuned, outcome) = finished(&clean);
    check!(outcome == Outcome::Tuned);
    let Action::Finish {
        baseline: Some(baseline),
        ..
    } = clean.end
    else {
        panic!("no baseline: {:?}", clean.end);
    };
    check!(baseline.count() == 0);

    let bouncing = drive(plan, respond(Some(tuned.d)));
    check!(finished(&bouncing) == (START, Outcome::Kept(KeepReason::Worse)));
}

/// A bracket point passes only on `confirm` passing pairs in a row: a gain that passes one
/// pair and fails the next (a lucky pair near a sharp limit) fails.
#[test]
fn a_point_needs_confirming_pairs() {
    let plan = d_plan();
    check!(plan.confirm == 2);
    // Above 0.0045, pairs alternate pass and fail on each gain.
    let steps_at = RefCell::new(Vec::<(f32, usize)>::new());
    let run = drive(plan, |gains| {
        let mut steps_at = steps_at.borrow_mut();
        let count = match steps_at.iter_mut().find(|(gain, _)| *gain == gains.d) {
            Some((_, count)) => count,
            None => {
                steps_at.push((gains.d, 0));
                &mut steps_at.last_mut().expect("just pushed").1
            }
        };
        let pair = *count / 2;
        *count += 1;
        let flaky = gains.d > 0.0045 && pair % 2 == 1;
        Some(metrics(0.0, if flaky { 1.0 } else { 0.0 }))
    });

    let (gains, outcome) = finished(&run);
    check!(outcome == Outcome::Tuned);
    check!(gains.d < plan.margin * 0.0045, "{}", gains.d);
    // Each flaky gain flew a passing pair, then a failing one.
    let flaky: Vec<_> = run
        .verdicts
        .iter()
        .filter(|v| v.gains.d > 0.0045)
        .map(|v| v.passed)
        .collect();
    check!(!flaky.is_empty());
    check!(
        flaky.chunks(2).all(|pair| pair == [true, false]),
        "{flaky:?}"
    );
}

/// A breach while a candidate flies fails that candidate, and the search goes on; one
/// reported on the baseline (committed gains) fails the stage.
#[test]
fn a_breach_fails_the_candidate_only() {
    let breached = |gains| Input::Breached {
        reason: AutotuneAbort::Rate,
        gains,
    };
    let mut search = Procedure::new(Method::Search(d_plan()));
    let Action::Probe { gains: None, .. } = search.next(Input::start(START)) else {
        panic!("the baseline flies the committed gains");
    };
    check!(search.next(breached(START)) == Action::Fail(AutotuneAbort::Rate));

    let mut search = Procedure::new(Method::Search(d_plan()));
    let mut action = search.next(Input::start(START));
    // The baseline passes; then the first bracket point breaches.
    for _ in 0..2 * d_plan().test.pairs {
        action = search.next(Input::Measured {
            measurement: Measurement::Step(metrics(0.0, 0.0)),
            gains: START,
            stalled: false,
        });
    }
    let Action::Probe {
        gains: Some(candidate),
        ..
    } = action
    else {
        panic!("a bracket point: {action:?}");
    };
    let next = search.next(breached(START));
    let verdict = search.take_verdict().expect("judged");
    check!(verdict.gains == candidate);
    check!(!verdict.passed);
    let Action::Probe {
        gains: Some(lower), ..
    } = next
    else {
        panic!("searches on: {next:?}");
    };
    check!(lower.d < candidate.d);
}

/// Stalled steps never fail a candidate: they run again until `max_stalled` in a row, which
/// fails the stage (the host can't keep time).
#[test]
fn stalls_rerun_and_never_fail_a_candidate() {
    let plan = d_plan();
    let stalled_step = |stalled| Input::Measured {
        measurement: Measurement::Step(metrics(0.0, 0.0)),
        gains: START,
        stalled,
    };
    let mut search = Procedure::new(Method::Search(plan));
    search.next(Input::start(START));
    for _ in 0..2 * plan.test.pairs {
        search.next(stalled_step(false));
    }
    // On the first bracket point: stalls below the budget, then a valid pair passes it.
    for _ in 1..plan.test.max_stalled {
        let Action::Probe { gains: Some(_), .. } = search.next(stalled_step(true)) else {
            panic!("reruns the candidate");
        };
    }
    search.next(stalled_step(false));
    search.next(stalled_step(false));
    check!(search.take_verdict().map(|v| v.passed) == Some(true));
    for _ in 1..plan.test.max_stalled {
        search.next(stalled_step(true));
    }
    check!(search.next(stalled_step(true)) == Action::Fail(AutotuneAbort::Stalled));
}

/// A step a slow host stopped runs again on the same gains, and stops share the stall budget
/// with stalled steps: `max_stalled` in a row fail the stage.
#[test]
fn a_stopped_step_runs_again_and_counts_as_stalled() {
    let plan = d_plan();
    let mut procedure = Procedure::new(Method::Search(plan));
    let first = procedure.next(Input::start(START));
    check!(matches!(
        first,
        Action::Probe {
            probe: ProbeConfig::Step(_),
            ..
        }
    ));
    let stalled = Input::Measured {
        measurement: Measurement::Step(metrics(0.0, 0.0)),
        gains: START,
        stalled: true,
    };
    for index in 1..plan.test.max_stalled {
        let input = if index % 2 == 0 { stalled } else { stopped() };
        check!(procedure.next(input) == first, "stall {index}");
    }
    check!(procedure.next(stopped()) == Action::Fail(AutotuneAbort::Stalled));
}
