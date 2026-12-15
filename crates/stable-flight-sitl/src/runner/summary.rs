//! A run's health as data: the `summary.json` sidecar.

use std::path::{Path, PathBuf};
use std::time::Duration;

use log::{info, warn};
use serde::{Deserialize, Serialize};

use super::RunStats;
use crate::sidecar;

#[cfg(test)]
mod tests;

/// How a [`RealTimeRunner`](super::RealTimeRunner) run kept time, for screening a run's tick rate
/// without reading its log: made by [`RealTimeRunner::summary`](super::RealTimeRunner::summary)
/// from the [`RunStats`] it returned, and written beside the recording as
/// `<stem>.summary.json` ([`sidecar`]).
///
/// Under [`run_with`](super::RealTimeRunner::run_with) the runner gives every tick the
/// nominal `dt`, so a run whose average rate falls short of nominal, that skipped ticks, or
/// that ran slow, ran its `dt`-based clocks slow. Under
/// [`run_on_sim_clock`](super::RealTimeRunner::run_on_sim_clock) each tick's `dt` follows the
/// simulator's clock instead, so `loop_s` keeps the simulator's time on a slow host; `loop_s`
/// against `elapsed_s` shows the scaling. Seconds and rates are rounded to 3 decimals.
///
/// # Examples
///
/// ```
/// use std::time::Duration;
/// use stable_flight_sitl::RealTimeRunner;
/// use stable_flight_sitl::runner::RunStats;
///
/// let stats = RunStats {
///     ticks: 500,
///     elapsed: Duration::from_secs(2),
///     ..Default::default()
/// };
/// let summary = RealTimeRunner::new(250.0).expect("valid").summary(&stats);
/// assert_eq!(
///     serde_json::to_string(&summary).expect("serializes"),
///     r#"{"ticks":500,"elapsed_s":2.0,"nominal_hz":250.0,"average_hz":250.0,"overruns":0,"skipped_ticks":0,"slow_stretches":0,"slow_s":0.0,"loop_s":0.0}"#
/// );
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct RunSummary {
    /// Ticks executed.
    pub ticks: u64,
    /// Wall-clock time from priming to shutdown, in s.
    pub elapsed_s: f64,
    /// The runner's rate, in Hz.
    pub nominal_hz: f64,
    /// The rate achieved, in Hz; `None` (`null`) if nothing ran.
    pub average_hz: Option<f64>,
    /// Stalls: times the loop fell more than 100 ms (or a period) behind and resynced.
    pub overruns: u64,
    /// Ticks those resyncs dropped rather than replayed.
    pub skipped_ticks: u64,
    /// Stretches the host ran slow ([`TickRate::standard`](super::TickRate::standard)).
    pub slow_stretches: u64,
    /// Time spent in those stretches, in s.
    pub slow_s: f64,
    /// The `dt`s the loop was given, summed, in s: the loop's own clock
    /// ([`RunStats::loop_time`]). 0 in a summary written before it existed.
    #[serde(default)]
    pub loop_s: f64,
}

impl RunSummary {
    /// The sidecar kind the summary is written as: `run.csv` gets `run.summary.json`.
    pub const KIND: &'static str = "summary.json";

    /// The summary of `stats` from a runner ticking every `period`.
    pub(super) fn new(stats: &RunStats, period: Duration) -> Self {
        Self {
            ticks: stats.ticks,
            elapsed_s: seconds(stats.elapsed),
            nominal_hz: sidecar::rounded(period.as_secs_f64().recip()).unwrap_or(0.0),
            average_hz: stats.average_hz().and_then(sidecar::rounded),
            overruns: stats.overruns,
            skipped_ticks: stats.skipped_ticks,
            slow_stretches: stats.slow_stretches,
            slow_s: seconds(stats.slow_time),
            loop_s: seconds(stats.loop_time),
        }
    }

    /// Writes the summary beside the recording at `record` (`--record`; `None` writes nothing)
    /// and returns the sidecar's path. A failed write is logged at `warn` and returns `None`:
    /// it loses diagnostics, not flight.
    ///
    /// # Examples
    ///
    /// ```no_run
    /// # use stable_flight_sitl::RealTimeRunner;
    /// # use stable_flight_sitl::runner::RunStats;
    /// # let runner = RealTimeRunner::new(250.0).expect("valid");
    /// # let stats = RunStats::default();
    /// let record: Option<&str> = Some("run.csv"); // `--record`
    /// runner.summary(&stats).write_beside(record); // run.summary.json
    /// ```
    pub fn write_beside(&self, record: Option<impl AsRef<Path>>) -> Option<PathBuf> {
        match sidecar::write_json(record, Self::KIND, self) {
            Ok(Some(path)) => {
                info!("run summary: {}", path.display());
                Some(path)
            }
            Ok(None) => None,
            Err(error) => {
                warn!("run summary not written: {error}");
                None
            }
        }
    }
}

/// `duration` in s, rounded for the sidecar.
fn seconds(duration: Duration) -> f64 {
    // A `Duration` in s is always finite.
    sidecar::rounded(duration.as_secs_f64()).unwrap_or(0.0)
}
