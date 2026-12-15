//! An autotune's results as data: the `autotune.jsonl` sidecar ([`sidecar`]),
//! one [`AutotuneRecord`] per [`AutotuneEvent`], for reading a run's fits, judged gains, and
//! tuned gains without scraping its log.

use std::fmt::Debug;
use std::fs::File;
use std::io::{BufWriter, Write};
use std::path::Path;

use log::{info, warn};
use serde::{Deserialize, Serialize};

use lapwing::controllers::Gains;
use lapwing::stabilizers::plane::PlaneAxisGains;
use lapwing::tuning::autotune::{AutotuneEvent, Outcome};
use lapwing::tuning::{Measurement, RateModel, Stat, StepMetrics, StepSummary, WingModel};

use super::TunedConfig;
use crate::sidecar::{self, JsonLines};

#[cfg(test)]
mod tests;

/// Writes an autotune's events beside the recording as `<stem>.autotune.jsonl`: a [`Run`]
/// header, then one [`AutotuneRecord`] line per event, each flushed as written, so a run that
/// is stopped or killed keeps what it measured. A run that completed ends in a [`Complete`]
/// line holding every tuned loop's gains; one without it failed or was stopped.
///
/// A failed write is logged once at `warn` and stops the file: it loses results, not flight.
///
/// [`Run`]: AutotuneRecord::Run
/// [`Complete`]: AutotuneRecord::Complete
///
/// # Examples
///
/// ```
/// use lapwing_sitl::autotune::results::{AutotuneLog, AutotuneRecord};
/// use lapwing_sitl::lapwing::stabilizers::copter::{CopterStabilizerConfig, TunedLoop};
/// use lapwing_sitl::lapwing::tuning::autotune::AutotuneEvent;
///
/// let config = CopterStabilizerConfig::default();
/// let mut log = AutotuneLog::new(Some(Vec::new()), "copter-autotune-doc");
/// log.write(&AutotuneEvent::<TunedLoop, _>::StageStarted(TunedLoop::RollRate), &config);
///
/// let out = String::from_utf8(log.into_writer().expect("a writer"))?;
/// let last = out.lines().last().expect("two lines");
/// let record: AutotuneRecord = serde_json::from_str(last)?;
/// assert_eq!(record, AutotuneRecord::StageStarted { target: "RollRate".into() });
/// # Ok::<(), Box<dyn std::error::Error>>(())
/// ```
#[derive(Debug)]
pub struct AutotuneLog<W: Write = BufWriter<File>> {
    lines: JsonLines<W>,
    failed: bool,
}

impl AutotuneLog {
    /// The sidecar kind the results are written as: `run.csv` gets `run.autotune.jsonl`.
    pub const KIND: &'static str = "autotune.jsonl";

    /// The results beside the recording at `record` (`--record`; `None` writes nothing), from
    /// the example `source`. A file that can't be created is logged at `warn` and writes
    /// nothing.
    pub fn beside(record: Option<impl AsRef<Path>>, source: &str) -> Self {
        let lines = match JsonLines::create(record, Self::KIND) {
            Ok(lines) => lines,
            Err(error) => {
                warn!("autotune results not written: {error}");
                JsonLines::new(None)
            }
        };
        if let Some(path) = lines.path() {
            info!("autotune results: {}", path.display());
        }
        Self::start(lines, source)
    }
}

impl<W: Write> AutotuneLog<W> {
    /// The results written to `out` (`None` writes nothing), from the example `source`.
    pub fn new(out: Option<W>, source: &str) -> Self {
        Self::start(JsonLines::new(out), source)
    }

    fn start(lines: JsonLines<W>, source: &str) -> Self {
        let mut log = Self {
            lines,
            failed: false,
        };
        log.append(&AutotuneRecord::Run {
            source: source.to_owned(),
            build: crate::BUILD.to_owned(),
        });
        log
    }

    /// Writes `event` as a line; a [`Complete`](AutotuneEvent::Complete) lists `config`'s
    /// tuned gains.
    pub fn write<T: Debug, C: TunedConfig>(
        &mut self,
        event: &AutotuneEvent<T, C::Gains>,
        config: &C,
    ) {
        self.append(&AutotuneRecord::from_event(event, config));
    }

    /// The writer, if any.
    pub fn into_writer(self) -> Option<W> {
        self.lines.into_writer()
    }

    fn append(&mut self, record: &AutotuneRecord) {
        if self.failed {
            return;
        }
        if let Err(error) = self.lines.write(record) {
            warn!("autotune results: write failed, stopped: {error}");
            self.failed = true;
        }
    }
}

/// One line of the `autotune.jsonl` sidecar, tagged by `event` (`{"event":"tried",...}`).
///
/// A loop (`target`) and a failure (`reason`) are named as the log names them (`RollRate`,
/// `NotSettled`). Measured times are in s, step responses in fractions of the step, all rounded
/// to 3 decimals, `null` where there is none; gains are written exactly
/// ([`sidecar`]).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "event", rename_all = "snake_case")]
#[expect(
    clippy::large_enum_variant,
    reason = "one per autotune event, written and dropped: boxing buys nothing"
)]
pub enum AutotuneRecord {
    /// The file's first line: what wrote it.
    Run {
        /// The example that flew the run.
        source: String,
        /// The build that flew it ([`BUILD`](crate::BUILD)).
        build: String,
    },
    /// A stage started on `target`.
    StageStarted {
        /// The loop.
        target: String,
    },
    /// A step probe's response; `stalled` when the host's timing spoiled it and it runs again.
    Step {
        /// The loop.
        target: String,
        /// Whether the step runs again.
        stalled: bool,
        /// The response.
        step: StepRecord,
    },
    /// A fit of the loop's axis; `stalled` when the host's timing spoiled it and it runs again.
    Fit {
        /// The loop.
        target: String,
        /// Whether the fit runs again.
        stalled: bool,
        /// The fitted model.
        fit: FitRecord,
    },
    /// A probe stopped as the host turned slow, with nothing measured; it runs again.
    Stalled {
        /// The loop.
        target: String,
    },
    /// A search judged a pair of steps (or its baseline) on `gains`.
    Tried {
        /// The loop.
        target: String,
        /// The gains the steps flew.
        gains: LoopGains,
        /// Whether they met the criterion.
        passed: bool,
        /// The valid steps.
        steps: StepStats,
    },
    /// A stage committed `gains` for its loop.
    StageDone {
        /// The loop.
        target: String,
        /// The gains committed.
        gains: LoopGains,
        /// What the stage did to them: `Tuned`, `Measured`, `Designed`, or `Kept`.
        outcome: String,
        /// Why a `Kept` stage kept them: `NoPass` or `Worse`.
        keep_reason: Option<String>,
        /// A step test's valid steps, or a search's verify.
        steps: Option<StepStats>,
        /// A search's baseline, when flown.
        baseline: Option<StepStats>,
    },
    /// A search lowered a start above its max, or one that wouldn't settle, to `gains`.
    Lowered {
        /// The loop.
        target: String,
        /// The gains committed.
        gains: LoopGains,
    },
    /// A design didn't settle on `gains`; the stage fits again.
    Unsettled {
        /// The loop.
        target: String,
        /// The gains that didn't hold.
        gains: LoopGains,
    },
    /// A stage failed and the run ended; the last kept gains fly.
    StageFailed {
        /// The loop.
        target: String,
        /// Why.
        reason: String,
    },
    /// Every stage committed: the gains every tunable loop flies now.
    Complete {
        /// Each loop's gains, in the order an airframe lists them.
        tuned: Vec<TunedGains>,
    },
    /// Disarmed before completion, or stopped: the start gains are back.
    Reverted,
    /// An event this version doesn't map, as the log prints it.
    Other {
        /// The event's `Debug`.
        debug: String,
    },
}

impl AutotuneRecord {
    /// The record of `event`; a [`Complete`](AutotuneEvent::Complete) lists `config`'s tuned
    /// gains.
    pub fn from_event<T: Debug, C: TunedConfig>(
        event: &AutotuneEvent<T, C::Gains>,
        config: &C,
    ) -> Self {
        let name = |target: &T| format!("{target:?}");
        let gains = |gains: &C::Gains| C::loop_gains(gains);
        match event {
            AutotuneEvent::StageStarted(target) => Self::StageStarted {
                target: name(target),
            },
            AutotuneEvent::Measured {
                target,
                measurement,
            } => Self::measured(name(target), measurement, false),
            AutotuneEvent::Stalled {
                target,
                measurement: Some(measurement),
            } => Self::measured(name(target), measurement, true),
            AutotuneEvent::Stalled {
                target,
                measurement: None,
            } => Self::Stalled {
                target: name(target),
            },
            AutotuneEvent::Tried {
                target,
                gains: tried,
                passed,
                steps,
            } => Self::Tried {
                target: name(target),
                gains: gains(tried),
                passed: *passed,
                steps: StepStats::from(steps),
            },
            AutotuneEvent::StageDone {
                target,
                gains: committed,
                outcome,
                steps,
                baseline,
            } => {
                let (outcome, keep_reason) = match outcome {
                    Outcome::Kept(reason) => ("Kept".to_owned(), Some(format!("{reason:?}"))),
                    outcome => (format!("{outcome:?}"), None),
                };
                Self::StageDone {
                    target: name(target),
                    gains: gains(committed),
                    outcome,
                    keep_reason,
                    steps: steps.as_ref().map(StepStats::from),
                    baseline: baseline.as_ref().map(StepStats::from),
                }
            }
            AutotuneEvent::Lowered {
                target,
                gains: lowered,
            } => Self::Lowered {
                target: name(target),
                gains: gains(lowered),
            },
            AutotuneEvent::Unsettled {
                target,
                gains: unsettled,
            } => Self::Unsettled {
                target: name(target),
                gains: gains(unsettled),
            },
            AutotuneEvent::StageFailed { target, reason } => Self::StageFailed {
                target: name(target),
                reason: format!("{reason:?}"),
            },
            AutotuneEvent::Complete => Self::Complete {
                tuned: config
                    .tuned_gains()
                    .into_iter()
                    .map(|(target, tuned)| TunedGains {
                        target,
                        gains: gains(&tuned),
                    })
                    .collect(),
            },
            AutotuneEvent::Reverted => Self::Reverted,
            event => Self::Other {
                debug: format!("{event:?}"),
            },
        }
    }

    /// A probe's measurement on `target`: a step or a fit.
    fn measured(target: String, measurement: &Measurement, stalled: bool) -> Self {
        match measurement {
            Measurement::Step(metrics) => Self::Step {
                target,
                stalled,
                step: StepRecord::from(metrics),
            },
            Measurement::Identify(model) => Self::Fit {
                target,
                stalled,
                fit: FitRecord::from(model),
            },
            Measurement::Wing(model) => Self::Fit {
                target,
                stalled,
                fit: FitRecord::from(model),
            },
        }
    }
}

/// One loop's gains, as its stabilizer config holds them. Written exactly, so the gains read
/// back are the ones flown; a gain that isn't finite is written `null` and reads back as NaN.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(untagged)]
pub enum LoopGains {
    /// A copter loop's PID gains ([`Gains`]).
    Pid {
        /// Proportional gain.
        #[serde(deserialize_with = "nan_if_null")]
        p: f32,
        /// Integral gain.
        #[serde(deserialize_with = "nan_if_null")]
        i: f32,
        /// Derivative gain.
        #[serde(deserialize_with = "nan_if_null")]
        d: f32,
    },
    /// A plane axis: its rate loop's gains and its attitude loop's time constant
    /// ([`PlaneAxisGains`]).
    Plane {
        /// Rate loop proportional gain.
        #[serde(deserialize_with = "nan_if_null")]
        p: f32,
        /// Rate loop integral gain.
        #[serde(deserialize_with = "nan_if_null")]
        i: f32,
        /// Rate loop feedforward gain.
        #[serde(deserialize_with = "nan_if_null")]
        ff: f32,
        /// The attitude loop's time constant, in s.
        #[serde(deserialize_with = "nan_if_null")]
        time_constant_s: f32,
    },
}

/// A gain read back: `null`, which serde_json writes for a NaN or infinite `f32`, as NaN. The
/// field must still be present, so a copter's gains never read as a plane's.
fn nan_if_null<'de, D: serde::Deserializer<'de>>(deserializer: D) -> Result<f32, D::Error> {
    Ok(Option::<f32>::deserialize(deserializer)?.unwrap_or(f32::NAN))
}

impl From<&Gains> for LoopGains {
    fn from(gains: &Gains) -> Self {
        Self::Pid {
            p: gains.p,
            i: gains.i,
            d: gains.d,
        }
    }
}

impl From<&PlaneAxisGains> for LoopGains {
    fn from(gains: &PlaneAxisGains) -> Self {
        Self::Plane {
            p: gains.rate.p,
            i: gains.rate.i,
            ff: gains.rate.ff,
            time_constant_s: gains.time_constant_s,
        }
    }
}

/// A tuned loop's gains in a [`Complete`](AutotuneRecord::Complete) line.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TunedGains {
    /// The loop.
    pub target: String,
    /// Its gains.
    pub gains: LoopGains,
}

/// One step's response, normalized to the step ([`StepMetrics`]).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct StepRecord {
    /// The step, in setpoint units (signed).
    pub amplitude: Option<f64>,
    /// The largest response.
    pub peak: Option<f64>,
    /// When it peaked, in s from the step.
    pub peak_time_s: Option<f64>,
    /// How far the peak went past the step.
    pub overshoot: Option<f64>,
    /// 10%–90% rise, in s; `null` if it never reached 90%.
    pub rise_time_s: Option<f64>,
    /// When it settled for good, in s; `null` if it didn't.
    pub settling_time_s: Option<f64>,
    /// How far it fell back after the peak.
    pub bounce_back: Option<f64>,
    /// The response at the end of the window.
    pub final_value: Option<f64>,
    /// How long the loop's output was clipped, in s.
    pub saturated_s: Option<f64>,
}

impl From<&StepMetrics> for StepRecord {
    fn from(metrics: &StepMetrics) -> Self {
        Self {
            amplitude: rounded(metrics.amplitude),
            peak: rounded(metrics.peak),
            peak_time_s: rounded(metrics.peak_time_s),
            overshoot: rounded(metrics.overshoot),
            rise_time_s: metrics.rise_time_s.and_then(rounded),
            settling_time_s: metrics.settling_time_s.and_then(rounded),
            bounce_back: rounded(metrics.bounce_back),
            final_value: rounded(metrics.final_value),
            saturated_s: rounded(metrics.saturated_s),
        }
    }
}

/// A fitted model, tagged by `model`: a copter rate loop's (`rate`) or a wing axis's (`wing`).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(tag = "model", rename_all = "snake_case")]
pub enum FitRecord {
    /// A rate loop's model ([`RateModel`]).
    Rate {
        /// Ticks from a moment command to its first effect.
        delay_ticks: usize,
        /// The axis's first-order lag, in s; `null` if the fit has none.
        lag_s: Option<f64>,
        /// The axis's angular acceleration per unit moment once the lag has settled, in
        /// rad/s²; `null` without a lag.
        accel_radps2: Option<f64>,
    },
    /// A wing axis's model ([`WingModel`]).
    Wing {
        /// Pitch acceleration per rad of angle of attack, nose down for a positive one, in
        /// 1/s²; 0 on a roll axis.
        stiffness_per_s2: Option<f64>,
        /// Roll acceleration per rad of bank, toward the bank, in 1/s²: positive on a wing
        /// that rolls into its turns; 0 on an axis fitted with angle of attack (pitch).
        roll_in_per_s2: Option<f64>,
        /// How long the roll-in takes to build after the bank, in s; 0 on an axis fitted with
        /// angle of attack (pitch).
        roll_in_lag_s: Option<f64>,
        /// Rate acceleration per rad/s of body rate, against the rate, in 1/s.
        damping_per_s: Option<f64>,
        /// Rate acceleration per unit moment at full surface, in rad/s².
        control_radps2: Option<f64>,
        /// The surfaces' first-order lag, in s.
        lag_s: Option<f64>,
        /// Time from a moment command to its first effect, in s.
        delay_s: Option<f64>,
        /// The flight path's turn per rad of angle of attack, in 1/s; 0 on a roll axis.
        path_turn_per_s: Option<f64>,
        /// The normalized moment that holds the axis in trim.
        trim_moment: Option<f64>,
    },
}

impl From<&RateModel> for FitRecord {
    fn from(model: &RateModel) -> Self {
        Self::Rate {
            delay_ticks: model.delay_ticks,
            lag_s: model.lag_s().and_then(rounded),
            accel_radps2: model.accel_radps2().and_then(rounded),
        }
    }
}

impl From<&WingModel> for FitRecord {
    fn from(model: &WingModel) -> Self {
        Self::Wing {
            stiffness_per_s2: rounded(model.stiffness_per_s2),
            roll_in_per_s2: rounded(model.roll_in_per_s2),
            roll_in_lag_s: rounded(model.roll_in_lag_s),
            damping_per_s: rounded(model.damping_per_s),
            control_radps2: rounded(model.control_radps2),
            lag_s: rounded(model.lag_s),
            delay_s: rounded(model.delay_s),
            path_turn_per_s: rounded(model.path_turn_per_s),
            trim_moment: rounded(model.trim_moment),
        }
    }
}

/// Statistics over a stage's steps ([`StepSummary`]): each metric's [`StatRecord`], and how
/// many steps never rose or settled.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct StepStats {
    /// Steps.
    pub count: usize,
    /// Steps that never reached 90%.
    pub not_risen: usize,
    /// Steps that ended outside the settle band.
    pub not_settled: usize,
    /// Overshoot over every step.
    pub overshoot: StatRecord,
    /// Overshoot of the positive steps.
    pub overshoot_positive: StatRecord,
    /// Overshoot of the negative steps.
    pub overshoot_negative: StatRecord,
    /// Rise time of the steps that rose, in s.
    pub rise_time_s: StatRecord,
    /// Settling time of the steps that settled, in s.
    pub settling_time_s: StatRecord,
    /// Bounce back.
    pub bounce_back: StatRecord,
    /// Final value.
    pub final_value: StatRecord,
    /// How far each peak went past where the step ended.
    pub overshoot_past_end: StatRecord,
}

impl From<&StepSummary> for StepStats {
    fn from(summary: &StepSummary) -> Self {
        Self {
            count: summary.count(),
            not_risen: summary.not_risen,
            not_settled: summary.not_settled,
            overshoot: StatRecord::from(&summary.overshoot),
            overshoot_positive: StatRecord::from(&summary.overshoot_positive),
            overshoot_negative: StatRecord::from(&summary.overshoot_negative),
            rise_time_s: StatRecord::from(&summary.rise_time_s),
            settling_time_s: StatRecord::from(&summary.settling_time_s),
            bounce_back: StatRecord::from(&summary.bounce_back),
            final_value: StatRecord::from(&summary.final_value),
            overshoot_past_end: StatRecord::from(&summary.overshoot_past_end),
        }
    }
}

/// One metric over a stage's steps: its samples' count, mean, and range; `null` with no
/// samples.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct StatRecord {
    /// Samples.
    pub count: usize,
    /// Their mean.
    pub mean: Option<f64>,
    /// The smallest.
    pub min: Option<f64>,
    /// The largest.
    pub max: Option<f64>,
}

impl From<&Stat> for StatRecord {
    fn from(stat: &Stat) -> Self {
        let sampled = |value: f32| if stat.count > 0 { rounded(value) } else { None };
        Self {
            count: stat.count,
            mean: stat.mean().and_then(rounded),
            min: sampled(stat.min),
            max: sampled(stat.max),
        }
    }
}

/// `value` rounded for the sidecar ([`sidecar::rounded`]).
fn rounded(value: f32) -> Option<f64> {
    sidecar::rounded(f64::from(value))
}
