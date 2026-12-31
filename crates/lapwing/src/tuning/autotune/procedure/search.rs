//! The gain search: see [`Search`].

use super::{Action, Batch, Input, MAX_START_LOWERINGS, Pairs, Verdict};
use crate::controllers::Gains;
use crate::tuning::StepSummary;
use crate::tuning::autotune::{
    Acceptance, AutotuneAbort, KeepReason, Outcome, SearchPlan, Term, with_i_per_p,
};

#[cfg(test)]
mod tests;

/// The share of its window a step may take to rise before it's late: the window should hold a few
/// rise times ([`StepConfig::duration_s`](crate::tuning::StepConfig::duration_s)).
const LATE_RISE_SHARE: f32 = 0.5;

/// A [`SearchPlan`] as a pure state machine: baseline, bracket and bisect, verify, and on a weak
/// axis the bracket and verify once more, with less D ([`accept`](Search::accept)).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(in crate::tuning::autotune) struct Search {
    plan: SearchPlan,
    leg: Leg,
    /// The loop's gains at the stage's start.
    start: Gains,
    /// What stays when the search keeps no result and the start's steps missed the criterion:
    /// the loop's gains at the run's start, lowered to `max` when the stage starts from them.
    fallback: Gains,
    /// The largest gain whose steps met the criterion, risen or not.
    pass: Option<f32>,
    /// The smallest gain that failed.
    fail: Option<f32>,
    /// The steps on the gain under test.
    pairs: Pairs,
    /// The steps on the start gains: empty when they weren't flown (the start is above `max`)
    /// or couldn't be measured (a step aborted or kept clipping).
    baseline: StepSummary,
    /// The last judgment, until taken.
    verdict: Option<Verdict>,
    /// Times the start was lowered for not settling.
    lowerings: usize,
    /// The design a search of P started from, once it proves more than an axis this weak can use:
    /// its P is above `max`, or its search ended on late steps ([`accept`](Self::accept)). Its D
    /// then falls with P ([`with`](Self::with)). `None` otherwise.
    weak_design: Option<Gains>,
    /// Whether steps on some gain kept clipping.
    clipped: bool,
    /// Whether the search is on its second bracket, with less D: `start` is then the first
    /// one's result and `baseline` the steps that verified it.
    retrying: bool,
}

/// Where a search is.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Leg {
    /// Stepping on the start gains.
    Baseline,
    /// Stepping on a bracket point that has passed `passes` pairs in a row.
    Try { gain: f32, passes: usize },
    /// Stepping on the result.
    Verify(f32),
    /// Stepping on the start gains again, after the result `gain`'s steps (`verify`) flew
    /// worse than the baseline.
    Recheck { gain: f32, verify: StepSummary },
}

impl Search {
    pub(super) fn new(plan: SearchPlan) -> Self {
        Self {
            plan,
            leg: Leg::Baseline,
            start: Gains::default(),
            fallback: Gains::default(),
            pass: None,
            fail: None,
            pairs: Pairs::new(plan.test, plan.test.pairs),
            baseline: StepSummary::default(),
            verdict: None,
            lowerings: 0,
            weak_design: None,
            clipped: false,
            retrying: false,
        }
    }

    pub(super) fn next(&mut self, input: Input) -> Action {
        if let Some(batch) = self.pairs.take(&input) {
            return match batch {
                Batch::Next => self.step(),
                Batch::Ended { complete } => self.judge(complete),
                Batch::Fail(abort) => Action::Fail(abort),
            };
        }
        match input {
            Input::Start {
                gains, run_start, ..
            } => {
                self.start = gains;
                self.fallback = run_start;
                self.baseline()
            }
            // A candidate that took the vehicle past the envelope fails.
            Input::Breached { .. } if matches!(self.leg, Leg::Try { .. } | Leg::Verify(_)) => {
                self.judge(false)
            }
            Input::Breached { reason, .. } => Action::Fail(reason),
            Input::Unsettled { .. } if self.leg == Leg::Baseline => self.lower_unsettled(),
            Input::Unsettled { .. } => Action::Fail(AutotuneAbort::NotSettled),
            _ => Action::Fail(AutotuneAbort::Interrupted),
        }
    }

    pub(super) fn take_verdict(&mut self) -> Option<Verdict> {
        self.verdict.take()
    }

    /// Steps on the start gains, or, when the searched term starts above `max` (a gain the
    /// search would never pick), goes on without a baseline rather than fly it (#361) and
    /// commits the start with its term at `max` in its place: a start that high can ring once
    /// disturbed and never settle (#375). Those gains are what stays if nothing better passes.
    fn baseline(&mut self) -> Action {
        if self.plan.term.get(self.start) > self.plan.max {
            if self.plan.term == Term::P && self.fallback != self.start {
                self.weak_design = Some(self.start);
            }
            let lowered = self.lower_start(self.plan.max);
            return match self.advance() {
                Action::Probe { probe, gains, .. } => Action::Probe {
                    probe,
                    gains,
                    commit: Some(lowered),
                    wait_for_settle: true,
                },
                end => end,
            };
        }
        self.leg = Leg::Baseline;
        self.step()
    }

    /// Lowers a start the vehicle won't settle on by the bracket's `factor`, commits it, and
    /// steps the baseline again on it; fails `NotSettled` once the term would fall below
    /// `min` or after [`MAX_START_LOWERINGS`]. A start that rings keeps every stage after
    /// it from settling, or, on an axis another stage's settle leaves out, spoils its steps.
    fn lower_unsettled(&mut self) -> Action {
        let gain = self.plan.term.get(self.start) / self.plan.factor;
        if gain < self.plan.min || self.lowerings >= MAX_START_LOWERINGS {
            return Action::Fail(AutotuneAbort::NotSettled);
        }
        self.lowerings += 1;
        let lowered = self.lower_start(gain);
        self.pairs.restart(self.plan.test.pairs);
        Action::Probe {
            probe: self.pairs.probe(),
            gains: None,
            commit: Some(lowered),
            wait_for_settle: true,
        }
    }

    /// Replaces the start with its searched term at `gain`, returning it for the caller to
    /// commit. The run's own start lowered stays lowered if nothing better passes; a seeded
    /// start (a design) goes back to the run's start.
    fn lower_start(&mut self, gain: f32) -> Gains {
        let lowered = self.with(gain);
        if self.fallback == self.start {
            self.fallback = lowered;
        }
        self.start = lowered;
        lowered
    }

    /// The next step on the gain under test.
    fn step(&self) -> Action {
        let gains = match self.leg {
            Leg::Try { gain, .. } | Leg::Verify(gain) => Some(self.with(gain)),
            Leg::Baseline | Leg::Recheck { .. } => None,
        };
        Action::Probe {
            probe: self.pairs.probe(),
            gains,
            commit: None,
            wait_for_settle: true,
        }
    }

    /// The start gains with the searched term at `gain`, and I at the plan's
    /// [`i_per_p`](crate::tuning::autotune::SearchPlan::i_per_p) of P if it sets one. The other
    /// terms stay the start's: a rate search from a design keeps its D, since a D that grows
    /// with P lets the search climb past where overshoot would stop it
    /// (`docs/architecture/autotune-design-search.md#search`, #683).
    ///
    /// The exception is a [weak axis's design](Self::weak_design). Below the design's P, D
    /// brakes on the measured rate, so held while P falls it slows the loop until no P the
    /// motors can follow rises in time. There D falls with P, and a little faster, since in
    /// proportion the loop still rises late at twice the inertia (#1084):
    /// `D = design D × (P ÷ design P)^1.5`. Above it, D stays the design's.
    fn with(&self, gain: f32) -> Gains {
        let gains = with_i_per_p(self.plan.term.with(self.start, gain), self.plan.i_per_p);
        let Some(design) = self.weak_design else {
            return gains;
        };
        if gain >= design.p {
            return gains;
        }
        // `design.p` is above `gain`, so positive.
        let p_share = gain / design.p;
        Gains {
            d: design.d * p_share * libm::sqrtf(p_share),
            ..gains
        }
    }

    /// Judges the batch on the gain under test (`complete`: every step ran; else one
    /// aborted, too many were invalid, or the vehicle breached the envelope, which fails it)
    /// and moves on. A bracket point needs `confirm` passing pairs in a row.
    ///
    /// Steps that meet the criterion but don't rise as the plan asks
    /// ([`must_rise`](SearchPlan::must_rise)) are too slow: they report as not passed, but
    /// move the bracket up as passing ones do, since a higher P is what speeds them up.
    fn judge(&mut self, complete: bool) -> Action {
        let steps = self.pairs.summary;
        self.clipped |= self.pairs.clipped();
        let within_limits = complete && self.plan.criterion.passes(&steps);
        let (gains, bracketed) = match self.leg {
            // The baseline is the first bracket point. Incomplete, it's no baseline: the start
            // gains aborted or clipped.
            Leg::Baseline => {
                self.baseline = if complete {
                    steps
                } else {
                    StepSummary::default()
                };
                (self.start, true)
            }
            Leg::Try { gain, .. } => (self.with(gain), true),
            Leg::Verify(gain) => return self.verified(gain, complete, steps),
            Leg::Recheck { gain, verify } => {
                return self.rechecked(gain, verify, complete, steps);
            }
        };
        self.verdict = Some(Verdict {
            gains,
            passed: within_limits && self.plan.rises(&steps),
            steps,
        });
        // A pair within the limits short of `confirm` in a row: another pair on the same gain.
        if let Leg::Try { gain, passes } = self.leg
            && within_limits
            && passes + 1 < self.plan.confirm
        {
            self.leg = Leg::Try {
                gain,
                passes: passes + 1,
            };
            self.pairs.restart(1);
            return self.step();
        }
        if bracketed {
            let gain = self.plan.term.get(gains);
            if within_limits {
                self.pass = Some(self.pass.map_or(gain, |pass| pass.max(gain)));
            } else {
                self.fail = Some(self.fail.map_or(gain, |fail| fail.min(gain)));
            }
        }
        self.advance()
    }

    /// Keeps the verified `gain` if its steps (`complete`: none aborted or kept clipping):
    /// - fly no worse than a baseline that met the criterion ([`Acceptance`], as
    ///   [`acceptance_at`](Self::acceptance_at) `gain`), or, if they fly worse, than the start
    ///   gains' steps flown again right after them ([`rechecked`](Self::rechecked));
    /// - with a baseline that failed it, meet the criterion, or else miss it by no more than
    ///   the baseline did (`Criterion::no_further_than`);
    /// - with no baseline (the start's steps weren't flown, aborted, or kept clipping), meet
    ///   the criterion.
    ///
    /// Steps that don't rise as the plan asks ([`must_rise`](SearchPlan::must_rise)) are never
    /// kept, and need no recheck; a baseline whose steps don't is one that failed.
    ///
    /// A [retry](Self::accept) must also rise faster than the result it started from, every step
    /// of it, and gets no recheck: the vehicle flies the design between steps, not that result.
    ///
    /// Else the [`kept`](Self::kept) gains stay. A start that fails the criterion isn't a
    /// standard to hold the result's settling to: a too-high rate P settles fast because it
    /// overshoots within the settle band (#361). Nor is it a gain to go back to over a result
    /// that flew closer to the criterion: under gyro noise, `racer`'s yaw kept a start
    /// overshooting 15% over a verify that bounced back 11% against the 10% limit (#680).
    ///
    /// [`Acceptance`]: crate::tuning::autotune::Acceptance
    fn verified(&mut self, gain: f32, complete: bool, steps: StepSummary) -> Action {
        let criterion = self.plan.criterion;
        // An empty baseline doesn't pass the criterion, nor is a verify closer than it.
        let baseline_passed = self.plan.meets(&self.baseline);
        let usable = complete && self.plan.rises(&steps);
        let accepted = usable
            && (!self.retrying || self.rises_faster(&steps))
            && if baseline_passed {
                self.acceptance_at(gain)
                    .accepts(&criterion, &self.baseline, &steps)
            } else {
                criterion.passes(&steps) || criterion.no_further_than(&self.baseline, &steps)
            };
        if accepted {
            return self.accept(gain, steps, self.baseline);
        }
        if usable && baseline_passed && !self.retrying {
            self.leg = Leg::Recheck {
                gain,
                verify: steps,
            };
            self.pairs.restart(self.plan.test.pairs);
            return self.step();
        }
        self.finish(
            self.kept(),
            Outcome::Kept(KeepReason::Worse),
            Some(steps),
            self.baseline,
        )
    }

    /// Keeps the verified `gain` if its steps (`verify`) fly no worse than the start gains'
    /// steps flown right after them (`recheck`, `complete`: none aborted or kept clipping).
    /// Under a trim, how a gain's steps fly depends on the steps before them: each step
    /// leaves the rate I short of the trim, and the angle loop's share of it drops out of the
    /// next rate step. The baseline flies before the bracket's steps and the verify after
    /// them, so the same gains can verify 1.24 times slower than their baseline and overshoot
    /// 10% one way against its 6.5% (`quad_x`, combined perturbations, #761). The recheck
    /// flies in the verify's context.
    ///
    /// A recheck that misses the criterion, or doesn't rise, is no standard to fly no worse
    /// than: the verify must then meet the criterion, or miss it by no more than the recheck
    /// does, as against a failing baseline ([`verified`](Self::verified)). The recheck flies
    /// the committed gains, so a vehicle that won't settle before one of its steps fails the stage
    /// ([`AutotuneAbort::NotSettled`]), as it does before a verify step, and a breach during
    /// one fails it as on the baseline.
    fn rechecked(
        &mut self,
        gain: f32,
        verify: StepSummary,
        complete: bool,
        recheck: StepSummary,
    ) -> Action {
        let criterion = self.plan.criterion;
        let accepted = complete
            && if self.plan.meets(&recheck) {
                self.acceptance_at(gain)
                    .accepts(&criterion, &recheck, &verify)
            } else {
                criterion.passes(&verify) || criterion.no_further_than(&recheck, &verify)
            };
        if accepted {
            self.accept(gain, verify, recheck)
        } else {
            self.finish(
                self.kept(),
                Outcome::Kept(KeepReason::Worse),
                Some(verify),
                recheck,
            )
        }
    }

    /// Finishes on `gain`, whose `steps` were judged against `baseline`, unless its axis is weak:
    /// then searches once more, with less D.
    ///
    /// A weak axis shows as steps that rise late on a P the moment limit held down (steps on some
    /// gain kept clipping), below the design's. The design's D is sized for the design's P, so on
    /// the lower P it brakes too hard. The second bracket starts at the first one's result, D
    /// falling with P below the design's ([`with`](Self::with)), and that result stays unless the
    /// second one's steps rise faster ([`finish`](Self::finish)). D falls only then, not from the
    /// first clipped step: under a trim, steps overshoot one way at any P with less D, and a
    /// bracket chasing that ends at a tenth of the design's P (#1100).
    ///
    /// A result at the design's P or above is late for another reason. D stays the design's there,
    /// so a second search would repeat the first, and could swap its result on noise alone.
    ///
    /// Only a design's D falls, not the run's own start's, and only where steps must rise
    /// ([`must_rise`](SearchPlan::must_rise)). Without a D there is nothing to lower.
    fn accept(&mut self, gain: f32, steps: StepSummary, baseline: StepSummary) -> Action {
        let result = self.with(gain);
        let has_design_d = self.fallback != self.start && self.start.d > 0.0;
        let retries = has_design_d
            && self.plan.must_rise
            && self.weak_design.is_none()
            && self.clipped
            && result.p < self.start.p
            && self.rises_late(&steps);
        if !retries {
            return self.finish(result, Outcome::Tuned, Some(steps), baseline);
        }
        self.weak_design = Some(self.start);
        self.start = result;
        self.baseline = steps;
        self.pass = None;
        self.fail = None;
        self.retrying = true;
        self.advance()
    }

    /// Whether `steps` rose late on average ([`LATE_RISE_SHARE`]), of those that rose.
    fn rises_late(&self, steps: &StepSummary) -> bool {
        let late_s = LATE_RISE_SHARE * self.plan.test.step.duration_s;
        steps
            .rise_time_s
            .mean()
            .is_some_and(|rise_s| rise_s > late_s)
    }

    /// Whether every one of `steps` rose, on average faster than the baseline's.
    fn rises_faster(&self, steps: &StepSummary) -> bool {
        steps.not_risen == 0 && steps.rise_time_s.mean() < self.baseline.rise_time_s.mean()
    }

    /// The plan's [`Acceptance`] for a result at `gain`: below the start's gain, its settling
    /// ratio grows by start ÷ `gain`. The search backs its largest pass off by `margin`, and a
    /// lower gain answers slower by design (a rate loop's bandwidth goes with its P), so a
    /// search whose largest pass is its start would otherwise judge the back-off against the
    /// start it came from. Backed off 0.9, `quad_x`'s pitch rate settles 1.10–1.15 times
    /// slower than at its start, with or without gyro noise and delay (#761).
    fn acceptance_at(&self, gain: f32) -> Acceptance {
        let start = self.plan.term.get(self.start);
        let acceptance = self.plan.acceptance;
        Acceptance {
            settling_ratio: acceptance.settling_ratio * (start / gain).max(1.0),
            ..acceptance
        }
    }

    /// Tries the next bracket point, or verifies the result once the bracket is narrow
    /// enough.
    fn advance(&mut self) -> Action {
        let SearchPlan {
            factor,
            resolution,
            margin,
            min,
            max,
            ..
        } = self.plan;
        let next = match (self.pass, self.fail) {
            (Some(pass), Some(fail)) => {
                (fail > pass * resolution).then(|| libm::sqrtf(pass * fail))
            }
            (Some(pass), None) => (pass < max).then(|| (pass * factor).min(max)),
            (None, Some(fail)) if fail > min => Some((fail / factor).max(min)),
            (None, Some(_)) => {
                return self.finish(
                    self.kept(),
                    Outcome::Kept(KeepReason::NoPass),
                    None,
                    self.baseline,
                );
            }
            // Nothing tried yet: the start's gain.
            (None, None) => Some(self.plan.term.get(self.start).clamp(min, max)),
        };
        let (leg, pairs) = match next {
            Some(gain) => (Leg::Try { gain, passes: 0 }, 1),
            None => {
                let pass = self.pass.unwrap_or(min);
                let result = (margin * pass).clamp(min, max);
                (Leg::Verify(result), self.plan.test.pairs)
            }
        };
        self.leg = leg;
        self.pairs.restart(pairs);
        self.step()
    }

    /// The gains that stay when the search keeps no result: the start, if its steps met the
    /// criterion and rose as the plan asks, else the fallback. A start the search was seeded
    /// with (a design) and never saw pass doesn't outlive the search.
    fn kept(&self) -> Gains {
        if self.plan.meets(&self.baseline) {
            self.start
        } else {
            self.fallback
        }
    }

    /// Ends the search on `gains`, reporting the verify's `steps` and the `baseline` they were
    /// last judged against. A retry that kept nothing better ends on the result it started from,
    /// which was accepted, with the steps that verified it.
    fn finish(
        &self,
        gains: Gains,
        outcome: Outcome,
        steps: Option<StepSummary>,
        baseline: StepSummary,
    ) -> Action {
        let (gains, outcome, steps) = if self.retrying && outcome != Outcome::Tuned {
            (self.start, Outcome::Tuned, Some(self.baseline))
        } else {
            (gains, outcome, steps)
        };
        Action::Finish {
            gains,
            outcome,
            steps,
            baseline: Some(baseline),
        }
    }
}
