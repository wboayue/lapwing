use assert2::{assert, check};

use super::*;
use crate::controllers::RateGains;
use crate::stabilizers::plane::{PlaneLoop, PlaneStabilizerConfig};
use crate::tuning::{IdentifyAbort, StepAbort, WingModel};

/// A roll axis like the test plant's wing.
const ROLL: WingModel = WingModel {
    stiffness_per_s2: 0.0,
    roll_in_per_s2: 0.0,
    roll_in_lag_s: 0.0,
    damping_per_s: 8.0,
    control_radps2: 40.0,
    lag_s: 0.0,
    delay_s: 0.0,
    path_turn_per_s: 0.0,
    trim_moment: 0.0,
};

/// The roll defaults, the design run in one update.
fn plan() -> PlaneDesignPlan {
    PlaneDesignPlan {
        candidates_per_update: usize::MAX,
        ..PlaneDesignPlan::for_plane(PlaneLoop::Roll, &PlaneStabilizerConfig::default())
    }
}

fn fitted(model: WingModel) -> Decide {
    Decide::Measured {
        measurement: Measurement::Wing(model),
        stalled: false,
    }
}

fn stepped(metrics: StepMetrics) -> Decide {
    Decide::Measured {
        measurement: Measurement::Step(metrics),
        stalled: false,
    }
}

/// A step that meets every target at a time constant of `tau_s`.
fn good_step(tau_s: f32) -> StepMetrics {
    StepMetrics {
        overshoot: 0.02,
        rise_time_s: Some(2.0 * tau_s),
        settling_time_s: Some(3.0 * tau_s),
        final_value: 1.0,
        ..StepMetrics::default()
    }
}

/// A design fitted on `ROLL` and designed: the candidate it holds first.
fn designed(design: &mut PlaneDesign) -> PlaneAxisGains {
    check!(design.next(Decide::Start) == Action::probe(ProbeConfig::IdentifyWing(plan().identify)));
    check!(design.next(fitted(ROLL)) == Action::Compute);
    match design.next(Decide::Computing) {
        Action::Hold { gains } => gains,
        other => panic!("expected a hold on the candidate, got {other:?}"),
    }
}

/// The fit, the design, then each step of a pair held and flown on the candidate; a passing
/// pair finishes on it, tuned.
#[test]
fn fits_designs_and_verifies_a_pair() {
    let mut design = PlaneDesign::new(plan());
    let candidate = designed(&mut design);
    check!(candidate.rate.ff == ROLL.feedforward());
    let step = plan().verify;
    let tau_s = candidate.time_constant_s;

    let probe = |step| Action::Probe {
        probe: ProbeConfig::Step(step),
        gains: Some(candidate),
        commit: None,
        wait_for_settle: true,
    };
    check!(design.next(Decide::Held { settled: true }) == probe(step));
    check!(design.next(stepped(good_step(tau_s))) == Action::Hold { gains: candidate });
    check!(design.next(Decide::Held { settled: true }) == probe(step.reversed()));
    let Action::Finish {
        gains,
        outcome: Outcome::Tuned,
        steps: Some(steps),
        baseline: None,
    } = design.next(stepped(good_step(tau_s)))
    else {
        panic!("no finish");
    };
    check!(gains == candidate);
    check!(steps.count() == 2);
}

/// Verify steps a slow host stops, or measures across a freeze, hold the candidate again,
/// each run of them one short of the plan's `max_stalled` (the step tests' budget, 10) and
/// started over by a measured step, so RealFlight's dips every 2–5 s, which stopped three
/// Titan Cobra pitch steps in a row (#777), don't fail the stage; the next stop past the
/// budget does.
#[test]
fn verify_steps_stopped_by_a_slow_host_run_again_up_to_the_budget() {
    let plan = plan();
    check!(plan.max_stalled == 10);
    let mut design = PlaneDesign::new(plan);
    let candidate = designed(&mut design);
    let tau_s = candidate.time_constant_s;
    let hold = Action::Hold { gains: candidate };
    let stalled_step = Decide::Measured {
        measurement: Measurement::Step(good_step(tau_s)),
        stalled: true,
    };
    for _ in 1..plan.max_stalled {
        check!(design.next(Decide::Held { settled: true }) != hold);
        check!(design.next(Decide::Stalled) == hold);
    }
    // A measured step starts the count over.
    design.next(Decide::Held { settled: true });
    check!(design.next(stepped(good_step(tau_s))) == hold);
    for stop in 1..plan.max_stalled {
        design.next(Decide::Held { settled: true });
        let on = if stop % 2 == 0 {
            Decide::Stalled
        } else {
            stalled_step
        };
        check!(design.next(on) == hold);
    }
    design.next(Decide::Held { settled: true });
    check!(design.next(Decide::Stalled) == Action::Fail(AutotuneAbort::Stalled));
}

/// A pair finishes on a rise past the design's limit but within the verify's margin of it,
/// where a rate loop's lag puts a first order's rise in flight, and raises P past that
/// margin (#694).
#[test]
fn a_pair_rises_within_the_verify_margin() {
    let limit = plan().design.rise_per_time_constant;
    let margin = plan().verify_rise_margin;
    // (row, rise in time constants, finishes)
    let rows = [
        ("within the design's limit", limit, true),
        (
            "past the limit, within the margin",
            0.99 * limit * margin,
            true,
        ),
        ("past the margin", 1.01 * limit * margin, false),
    ];
    for (row, rise, finishes) in rows {
        let mut design = PlaneDesign::new(plan());
        let candidate = designed(&mut design);
        let tau_s = candidate.time_constant_s;
        let step = StepMetrics {
            rise_time_s: Some(rise * tau_s),
            ..good_step(tau_s)
        };
        design.next(Decide::Held { settled: true });
        design.next(stepped(step));
        design.next(Decide::Held { settled: true });
        let next = design.next(stepped(step));
        check!(
            matches!(next, Action::Finish { .. }) == finishes,
            "{row}: {next:?}"
        );
    }
}

/// A design spread over updates computes until it has a candidate.
#[test]
fn computes_over_updates() {
    let mut design = PlaneDesign::new(PlaneDesignPlan {
        candidates_per_update: 1,
        ..plan()
    });
    design.next(Decide::Start);
    check!(design.next(fitted(ROLL)) == Action::Compute);
    let mut updates = 0;
    while design.next(Decide::Computing) == Action::Compute {
        updates += 1;
    }
    check!(updates > 1);
}

/// A pair's second step at a time constant, in s.
type SecondStep = fn(f32) -> StepMetrics;

/// How a miss changes the candidate.
type Nudge = fn(PlaneAxisGains) -> PlaneAxisGains;

/// A pair that misses nudges the candidate for the next: a sag (a step that doesn't settle)
/// raises I by half, a step that holds past its target (keeps over half its overshoot)
/// doubles it, a settled step that rises slowly raises P a grid step, an overshoot that swings
/// back or a clip raises the time constant by 15%, one that swings back but ends past the
/// target doubles I and raises the time constant, and a pair that ends apart raises I by half,
/// even when a step also rises slowly or overshoots.
#[test]
fn a_missed_pair_nudges_the_candidate() {
    // (row, the second step, the candidate change)
    let rows: [(&str, SecondStep, Nudge); 10] = [
        (
            "sags",
            |tau_s| StepMetrics {
                settling_time_s: None,
                ..good_step(tau_s)
            },
            |gains| PlaneAxisGains {
                rate: RateGains {
                    i: (gains.rate.i * SAG_I_FACTOR).max(MIN_SAG_I),
                    ..gains.rate
                },
                ..gains
            },
        ),
        (
            "rises slowly",
            |tau_s| StepMetrics {
                rise_time_s: Some(3.0 * tau_s),
                ..good_step(tau_s)
            },
            |gains| PlaneAxisGains {
                rate: RateGains {
                    p: gains.rate.p * SLOW_P_FACTOR,
                    ..gains.rate
                },
                ..gains
            },
        ),
        (
            "rises slowly, ends close",
            |tau_s| StepMetrics {
                rise_time_s: Some(3.0 * tau_s),
                final_value: 0.942,
                ..good_step(tau_s)
            },
            |gains| PlaneAxisGains {
                rate: RateGains {
                    p: gains.rate.p * SLOW_P_FACTOR,
                    ..gains.rate
                },
                ..gains
            },
        ),
        (
            "rises slowly, ends apart",
            |tau_s| StepMetrics {
                rise_time_s: Some(3.0 * tau_s),
                final_value: 0.90,
                ..good_step(tau_s)
            },
            |gains| PlaneAxisGains {
                rate: RateGains {
                    i: (gains.rate.i * SAG_I_FACTOR).max(MIN_SAG_I),
                    ..gains.rate
                },
                ..gains
            },
        ),
        (
            "overshoots, ends apart",
            |tau_s| StepMetrics {
                overshoot: 0.08,
                bounce_back: 0.18,
                final_value: 0.90,
                ..good_step(tau_s)
            },
            |gains| PlaneAxisGains {
                rate: RateGains {
                    i: (gains.rate.i * SAG_I_FACTOR).max(MIN_SAG_I),
                    ..gains.rate
                },
                ..gains
            },
        ),
        (
            "overshoots",
            |tau_s| StepMetrics {
                overshoot: 0.2,
                bounce_back: 0.15,
                ..good_step(tau_s)
            },
            |gains| PlaneAxisGains {
                time_constant_s: gains.time_constant_s * OVERSHOOT_TAU_FACTOR,
                ..gains
            },
        ),
        (
            "holds past",
            |tau_s| StepMetrics {
                overshoot: 0.12,
                bounce_back: 0.02,
                ..good_step(tau_s)
            },
            |gains| PlaneAxisGains {
                rate: RateGains {
                    i: (gains.rate.i * HOLD_PAST_I_FACTOR).max(MIN_SAG_I),
                    ..gains.rate
                },
                ..gains
            },
        ),
        (
            "swings back, ends past",
            |tau_s| StepMetrics {
                overshoot: 0.06,
                bounce_back: 0.03,
                final_value: 1.03,
                ..good_step(tau_s)
            },
            |gains| PlaneAxisGains {
                rate: RateGains {
                    i: (gains.rate.i * HOLD_PAST_I_FACTOR).max(MIN_SAG_I),
                    ..gains.rate
                },
                time_constant_s: gains.time_constant_s * OVERSHOOT_TAU_FACTOR,
            },
        ),
        (
            "gives back half",
            |tau_s| StepMetrics {
                overshoot: 0.12,
                bounce_back: 0.06,
                ..good_step(tau_s)
            },
            |gains| PlaneAxisGains {
                time_constant_s: gains.time_constant_s * OVERSHOOT_TAU_FACTOR,
                ..gains
            },
        ),
        (
            "clips",
            |tau_s| StepMetrics {
                saturated_s: 0.5,
                ..good_step(tau_s)
            },
            |gains| PlaneAxisGains {
                time_constant_s: gains.time_constant_s * OVERSHOOT_TAU_FACTOR,
                ..gains
            },
        ),
    ];
    for (row, second, nudged) in rows {
        let mut design = PlaneDesign::new(plan());
        let candidate = designed(&mut design);
        let tau_s = candidate.time_constant_s;
        design.next(Decide::Held { settled: true });
        design.next(stepped(good_step(tau_s)));
        design.next(Decide::Held { settled: true });
        let next = design.next(stepped(second(tau_s)));
        check!(
            next == Action::Hold {
                gains: nudged(candidate)
            },
            "{row}"
        );
    }
}

/// A roll axis that rolls into its turns, as the sim quadplane at 4 times its yaw rate's roll
/// moment fits (#640).
const ROLLING_IN: WingModel = WingModel {
    roll_in_per_s2: 1.2,
    damping_per_s: 7.7,
    control_radps2: 10.6,
    lag_s: 0.02,
    ..ROLL
};

/// On a wing that rolls into its turns, the designed candidate's feedforward is below the
/// model's, and a pair that raises I hands the next candidate the feedforward that ends the
/// model's rate step at the raised I: lower again, as a higher I speeds the step. A pair that
/// only slows the time constant keeps it.
#[test]
fn a_nudged_candidate_takes_the_feedforward_for_its_rate_step() {
    let design_config = plan().design;
    // (row, the second step, raises I)
    let rows: [(&str, SecondStep, bool); 2] = [
        (
            "holds past",
            |tau_s| StepMetrics {
                overshoot: 0.12,
                bounce_back: 0.02,
                ..good_step(tau_s)
            },
            true,
        ),
        (
            "overshoots",
            |tau_s| StepMetrics {
                overshoot: 0.2,
                bounce_back: 0.15,
                ..good_step(tau_s)
            },
            false,
        ),
    ];
    for (row, second, raises_i) in rows {
        let mut design = PlaneDesign::new(plan());
        design.next(Decide::Start);
        design.next(fitted(ROLLING_IN));
        let Action::Hold { gains: candidate } = design.next(Decide::Computing) else {
            panic!("{row}: no candidate");
        };
        check!(
            candidate.rate.ff < ROLLING_IN.feedforward(),
            "{row}: {candidate:?}"
        );
        let tau_s = candidate.time_constant_s;
        design.next(Decide::Held { settled: true });
        design.next(stepped(good_step(tau_s)));
        design.next(Decide::Held { settled: true });
        let Action::Hold { gains: next } = design.next(stepped(second(tau_s))) else {
            panic!("{row}: no next candidate");
        };
        check!(
            (next.rate.i > candidate.rate.i) == raises_i,
            "{row}: {next:?}"
        );
        let trimmed = rate_step_feedforward(&ROLLING_IN, next.rate.p, next.rate.i, &design_config);
        check!(next.rate.ff == trimmed, "{row}: {next:?}");
        check!(
            (next.rate.ff < candidate.rate.ff) == raises_i,
            "{row}: {candidate:?} then {next:?}"
        );
    }
}

/// A step at `final_value` of its target that otherwise meets every target at `tau_s`.
fn ending_at(final_value: f32, tau_s: f32) -> StepMetrics {
    StepMetrics {
        final_value,
        ..good_step(tau_s)
    }
}

/// A pair whose steps end close together but either short of the target by more than
/// `ENDS_SHORT_SHARE` of the settle band raises I by half, ahead of a clip's time constant
/// and a slow rise's P: the sim Alia 250's ×3 pitch pairs ended 0.982 and 0.917 with a clip,
/// then 0.895–0.943 both ways while P and the time constant rose (#698). A pair short by less
/// is judged as before.
#[test]
fn a_pair_that_ends_short_raises_i() {
    let raised_i: Nudge = |gains| PlaneAxisGains {
        rate: RateGains {
            i: (gains.rate.i * SAG_I_FACTOR).max(MIN_SAG_I),
            ..gains.rate
        },
        ..gains
    };
    let raised_p: Nudge = |gains| PlaneAxisGains {
        rate: RateGains {
            p: gains.rate.p * SLOW_P_FACTOR,
            ..gains.rate
        },
        ..gains
    };
    let slower: Nudge = |gains| PlaneAxisGains {
        time_constant_s: gains.time_constant_s * OVERSHOOT_TAU_FACTOR,
        ..gains
    };
    // (row, the first step, the second, the candidate change). The settle band is 0.1, so a
    // step is short below 0.925 and a pair apart past 0.075.
    let rows: [(&str, SecondStep, SecondStep, Nudge); 6] = [
        (
            "both short, one clips",
            |tau_s| StepMetrics {
                saturated_s: 0.08,
                ..ending_at(0.91, tau_s)
            },
            |tau_s| ending_at(0.90, tau_s),
            raised_i,
        ),
        (
            "both short, rising slowly",
            |tau_s| StepMetrics {
                rise_time_s: Some(3.0 * tau_s),
                ..ending_at(0.91, tau_s)
            },
            |tau_s| StepMetrics {
                rise_time_s: Some(3.0 * tau_s),
                ..ending_at(0.90, tau_s)
            },
            raised_i,
        ),
        (
            "the second short, the first clipping",
            |tau_s| StepMetrics {
                saturated_s: 0.08,
                ..ending_at(0.96, tau_s)
            },
            |tau_s| ending_at(0.90, tau_s),
            raised_i,
        ),
        (
            "the first short, the second rising slowly",
            |tau_s| ending_at(0.90, tau_s),
            |tau_s| StepMetrics {
                rise_time_s: Some(3.0 * tau_s),
                ..ending_at(0.96, tau_s)
            },
            raised_i,
        ),
        (
            "both close, one clips",
            |tau_s| StepMetrics {
                saturated_s: 0.08,
                ..ending_at(0.95, tau_s)
            },
            |tau_s| ending_at(0.94, tau_s),
            slower,
        ),
        (
            "both close, rising slowly",
            |tau_s| StepMetrics {
                rise_time_s: Some(3.0 * tau_s),
                ..ending_at(0.95, tau_s)
            },
            |tau_s| StepMetrics {
                rise_time_s: Some(3.0 * tau_s),
                ..ending_at(0.94, tau_s)
            },
            raised_p,
        ),
    ];
    for (row, first, second, nudged) in rows {
        let mut design = PlaneDesign::new(plan());
        let candidate = designed(&mut design);
        let tau_s = candidate.time_constant_s;
        design.next(Decide::Held { settled: true });
        design.next(stepped(first(tau_s)));
        design.next(Decide::Held { settled: true });
        let next = design.next(stepped(second(tau_s)));
        check!(
            next == Action::Hold {
                gains: nudged(candidate)
            },
            "{row}"
        );
    }
}

/// A candidate that won't settle on its hold, runs away, or leaves the envelope flies its
/// next pair slower.
#[test]
fn a_candidate_that_asks_too_much_slows() {
    let rows = [
        ("unsettled on its hold", Decide::Held { settled: false }),
        (
            "ran away",
            Decide::Aborted {
                abort: ProbeAbort::Step(StepAbort::Runaway),
            },
        ),
        (
            "breached",
            Decide::Breached {
                reason: AutotuneAbort::Tilt,
            },
        ),
    ];
    for (row, on) in rows {
        let mut design = PlaneDesign::new(plan());
        let candidate = designed(&mut design);
        let slower = PlaneAxisGains {
            time_constant_s: candidate.time_constant_s * OVERSHOOT_TAU_FACTOR,
            ..candidate
        };
        check!(design.next(on) == Action::Hold { gains: slower }, "{row}");
    }
}

/// Past the plan's pairs the stage fails unverified.
#[test]
fn fails_after_its_pairs() {
    let mut design = PlaneDesign::new(PlaneDesignPlan {
        max_verify_pairs: 2,
        ..plan()
    });
    designed(&mut design);
    let mut last = Action::Compute;
    for _ in 0..2 {
        last = design.next(Decide::Held { settled: false });
    }
    check!(last == Action::Fail(AutotuneAbort::Unverified));
}

/// Past the plan's pairs the stage fails unverified when each pair flies and misses.
#[test]
fn fails_after_its_pairs_miss() {
    let mut design = PlaneDesign::new(PlaneDesignPlan {
        max_verify_pairs: 2,
        ..plan()
    });
    let tau_s = designed(&mut design).time_constant_s;
    let rising_slowly = StepMetrics {
        rise_time_s: Some(3.0 * tau_s),
        ..good_step(tau_s)
    };
    let mut last = Action::Compute;
    for _ in 0..2 {
        design.next(Decide::Held { settled: true });
        design.next(stepped(rising_slowly));
        design.next(Decide::Held { settled: true });
        last = design.next(stepped(rising_slowly));
    }
    check!(last == Action::Fail(AutotuneAbort::Unverified));
}

/// Three fits the design can't use fail the stage: an unexcited fit, or a model no gains fly.
#[test]
fn fails_on_unusable_fits() {
    let unexcited = Decide::Aborted {
        abort: ProbeAbort::Identify(IdentifyAbort::Unexcited),
    };
    let mut design = PlaneDesign::new(plan());
    design.next(Decide::Start);
    let refit = Action::probe(ProbeConfig::IdentifyWing(plan().identify));
    check!(design.next(unexcited) == refit);
    check!(design.next(unexcited) == refit);
    check!(
        design.next(unexcited)
            == Action::Fail(AutotuneAbort::Probe(ProbeAbort::Identify(
                IdentifyAbort::Unexcited
            )))
    );

    let reversed = WingModel {
        control_radps2: -40.0,
        ..ROLL
    };
    let mut design = PlaneDesign::new(plan());
    design.next(Decide::Start);
    for _ in 0..2 {
        design.next(fitted(reversed));
        check!(design.next(Decide::Computing) == refit);
    }
    design.next(fitted(reversed));
    check!(
        design.next(Decide::Computing)
            == Action::Fail(AutotuneAbort::Design(DesignError::NoWingDesign))
    );
}

/// A slow host's stops repeat the fit, the plan's `max_stalled` in a row fail the stage; a
/// breach or an unsettled vehicle while fitting fails it.
#[test]
fn fails_on_stalls_breaches_and_no_settle() {
    let budget = PlaneDesignPlan {
        max_stalled: 4,
        ..plan()
    };
    let mut design = PlaneDesign::new(budget);
    design.next(Decide::Start);
    let refit = Action::probe(ProbeConfig::IdentifyWing(budget.identify));
    for _ in 1..budget.max_stalled {
        check!(design.next(Decide::Stalled) == refit);
    }
    check!(design.next(Decide::Stalled) == Action::Fail(AutotuneAbort::Stalled));

    let rows = [
        (
            Decide::Breached {
                reason: AutotuneAbort::AirspeedLow,
            },
            AutotuneAbort::AirspeedLow,
        ),
        (Decide::Unsettled, AutotuneAbort::NotSettled),
    ];
    for (on, reason) in rows {
        let mut design = PlaneDesign::new(plan());
        design.next(Decide::Start);
        assert!(design.next(on) == Action::Fail(reason));
    }
}
