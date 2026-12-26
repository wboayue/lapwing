//! A design stage: see [`Design`].

use super::{Action, Input, MAX_START_LOWERINGS, measure_again};
use core::num::NonZeroUsize;

use crate::controllers::{Gains, GyroFilters};
use crate::tuning::autotune::{AutotuneAbort, DesignPlan, Outcome};
use crate::tuning::design::AngleDesign;
use crate::tuning::{DesignError, IdentifyAbort, Measurement, ProbeAbort, ProbeConfig, RateModel};

/// Fits the design can't use a design stage may take before it fails: on QuadCopterX in
/// RealFlight a fit with a negative acceleration came up in 4 of 10 runs, never twice in a
/// stage (#518).
const MAX_UNUSABLE_FITS: usize = 3;

/// What a rate design stage divides its start's gains by when its fit saturates under noise.
/// Higher: fewer 3 s refits from a start that rings, but a coarser landing. Three times a
/// quad's rate gains under gyro noise stop saturating after 4 cuts (`quad_x`, `heavy_quad`) or
/// 5 (`racer`), against 6–8 at 1.3. Refitting at once on each cut, of the 15 ×3 starts under
/// noise over seeds 1–5, 1.3 and 2.0 left 4 and 3 missing the step spec, 1.6 none (#673).
pub(in crate::tuning::autotune) const SATURATED_FACTOR: f32 = 1.6;

/// A [`DesignPlan`] as a pure state machine: a fit, the gains designed from it (an angle
/// loop's over updates, [`DesignPlan::walks_per_update`] at a time), then a hold on them. A
/// fit the design can't use, or whose design doesn't hold, runs again, up to
/// [`MAX_UNUSABLE_FITS`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub(in crate::tuning::autotune) struct Design {
    plan: DesignPlan,
    /// The rate loop's gains under an angle loop (`None` for a rate loop).
    inner: Option<Gains>,
    /// The stabilizer's gyro filters, which the design models.
    gyro: GyroFilters,
    /// An angle design under way, and the loop's gains it started from.
    designing: Option<(AngleDesign, Gains)>,
    /// The design on hold.
    designed: Gains,
    /// Fits a slow host stopped in a row.
    stops: usize,
    /// Fits the design couldn't use, or whose design didn't hold.
    unusable: usize,
    /// Times the start was lowered for a fit that saturated.
    lowerings: usize,
}

impl Design {
    pub(super) fn new(plan: DesignPlan) -> Self {
        Self {
            plan,
            inner: None,
            gyro: GyroFilters::low_pass(0.0),
            designing: None,
            designed: Gains::default(),
            stops: 0,
            unusable: 0,
            lowerings: 0,
        }
    }

    pub(super) fn next(&mut self, input: Input) -> Action {
        let identify = ProbeConfig::Identify(self.plan.identify);
        match input {
            Input::Start { inner, gyro, .. } => {
                self.inner = inner;
                self.gyro = gyro;
                Action::probe(identify)
            }
            // A design stage commits nothing before it finishes: `gains` are its start.
            Input::Measured {
                measurement: Measurement::Identify(model),
                gains,
                stalled: false,
            } => {
                // A fit that ran clears the slow host's count: only stalls in a row fail.
                self.stops = 0;
                self.design(&model, gains)
            }
            Input::Computing { .. } => self.compute(),
            // The fit's timing can't be trusted, or nothing was fitted.
            Input::Measured {
                measurement: Measurement::Identify(_),
                stalled: true,
                ..
            }
            | Input::Stalled { .. } => measure_again(&mut self.stops, identify),
            Input::Held { settled: true, .. } => Action::Finish {
                gains: self.designed,
                outcome: Outcome::Designed,
                steps: None,
                baseline: None,
            },
            // A design that rings or breaches came from a fit that misread the axis: on
            // QuadCopterX in RealFlight, fits reading 8 and 19 rad/s² against 25–71 designed
            // pitch rate P 3.93 and 2.30, which rang at 0.6 rad/s and kept the stages after
            // them from settling (#518).
            Input::Held { settled: false, .. } => self.refit(AutotuneAbort::NotSettled),
            Input::Breached { reason, .. } => self.refit(reason),
            Input::Aborted {
                abort: ProbeAbort::Identify(IdentifyAbort::Saturated),
                gains,
            } => self.lower_saturated(gains),
            Input::Aborted { abort, .. } => Action::Fail(AutotuneAbort::Probe(abort)),
            Input::Unsettled { .. } => Action::Fail(AutotuneAbort::NotSettled),
            Input::Measured { .. } => Action::Fail(AutotuneAbort::Interrupted),
        }
    }

    /// The gains `model` designs from the loop's `start`: a rate loop's at once, an angle
    /// loop's over as many updates as its walks take.
    fn design(&mut self, model: &RateModel, start: Gains) -> Action {
        let Some(rate) = self.inner else {
            let designed = self.plan.gains(model, start, None, self.gyro);
            return self.designed(designed);
        };
        let design = AngleDesign::new(model, rate, start, self.gyro, &self.plan.design);
        self.designing = Some((design, start));
        self.compute()
    }

    /// Walks the angle design on: holds its gains once it's done, else computes on.
    fn compute(&mut self) -> Action {
        let Some((mut design, start)) = self.designing else {
            return Action::Fail(AutotuneAbort::Interrupted);
        };
        let walks = self
            .plan
            .walks_per_update
            .map_or(usize::MAX, NonZeroUsize::get);
        for _ in 0..walks {
            if let Some(angle_p) = design.advance() {
                self.designing = None;
                return self.designed(angle_p.map(|p| Gains { p, ..start }));
            }
        }
        self.designing = Some((design, start));
        Action::Compute
    }

    /// Holds a design's gains, or fits again on its error.
    fn designed(&mut self, designed: Result<Gains, DesignError>) -> Action {
        match designed {
            Ok(designed) => {
                self.designed = designed;
                Action::Hold { gains: designed }
            }
            Err(error) => self.refit(AutotuneAbort::Design(error)),
        }
    }

    /// Lowers a rate loop's start whose fit saturated under noise
    /// ([`IdentifyAbort::Saturated`]), every gain `÷ SATURATED_FACTOR`, commits it, and fits
    /// again on it at once; fails after [`MAX_START_LOWERINGS`]. Under gyro noise a start at
    /// three times a quad's rate gains rings at the rate loop's limit, and its fit designed rate
    /// P 8.1 against 1.9 (#551). The refit doesn't wait for the settle: an axis that rang at
    /// the last gains seldom settles on gains a cut below them. On the rows that ran over the
    /// sim's time budget (the trims, and `heavy_quad`), every wait ran to the 10 s timeout,
    /// where an identification starts anyway, so each 3 s fit cost 13 s (#673).
    /// An angle stage fails instead: the moment that clips is the rate loop's under it, which
    /// lowering the angle gains wouldn't unclip.
    fn lower_saturated(&mut self, gains: Gains) -> Action {
        let saturated = AutotuneAbort::Probe(ProbeAbort::Identify(IdentifyAbort::Saturated));
        if self.inner.is_some() || self.lowerings >= MAX_START_LOWERINGS {
            return Action::Fail(saturated);
        }
        self.lowerings += 1;
        let lowered = Gains {
            p: gains.p / SATURATED_FACTOR,
            i: gains.i / SATURATED_FACTOR,
            d: gains.d / SATURATED_FACTOR,
        };
        Action::Probe {
            probe: ProbeConfig::Identify(self.plan.identify),
            gains: None,
            commit: Some(lowered),
            wait_for_settle: false,
        }
    }

    /// Counts an unusable fit: fit again, or fail with `abort` at [`MAX_UNUSABLE_FITS`].
    fn refit(&mut self, abort: AutotuneAbort) -> Action {
        self.unusable += 1;
        if self.unusable >= MAX_UNUSABLE_FITS {
            Action::Fail(abort)
        } else {
            Action::probe(ProbeConfig::Identify(self.plan.identify))
        }
    }
}
