//! Answers the link's diagnostics requests from a SITL host: [`serve`] takes each request the
//! [`FcPoller`] received and replies, a health report from [`HostHealth`], no crash report
//! (a simulator keeps nothing across a restart), and a reboot, a param save, and a param
//! erase [`Unsupported`], with no param store.
//!
//! Call it from [`RealTimeRunner::run_with`](crate::RealTimeRunner::run_with)'s hook, after
//! [`FcPoller::poll`]: the report is built only when asked, on the stack, so a tick without a
//! request costs a queue check.
//!
//! [`Unsupported`]: RebootReply::Unsupported

use std::time::Duration;

use lapwing::commanders::ArmBlockers;
use lapwing::estimation::{EstimatorHealth, SensorReport};
use lapwing_link::LinkRx;
use lapwing_link::diagnostics::{
    DiagnosticsReply, DiagnosticsRequest, FirmwareVersion, FlightLogStatus, HealthReport,
    LinkHealth, RawSensors, RebootReply, StoreReply, TaskHealth, TaskId, firmware_version_from,
};
use lapwing_link::fc::FcPoller;
use log::{debug, info};

use crate::runner::RunStats;

#[cfg(test)]
mod tests;

/// What a SITL host knows of its own health between ticks: the parts of a [`HealthReport`]
/// it fills, read from the runner, the state source, the commander, and the link.
///
/// # Examples
///
/// ```
/// use std::time::Duration;
/// use lapwing_sitl::diagnostics::HostHealth;
/// use lapwing_sitl::runner::RunStats;
/// use lapwing_sitl::lapwing::estimation::SensorStats;
///
/// let stats = RunStats {
///     ticks: 2_500,
///     elapsed: Duration::from_secs(10),
///     max_step: Duration::from_micros(900),
///     ..RunStats::default()
/// };
/// let host = HostHealth {
///     stats,
///     period: Duration::from_millis(4),
///     sensors: SensorStats::default().report(),
///     estimator: Default::default(),
///     arm_blockers: Default::default(),
///     link: Default::default(),
/// };
/// let report = host.report();
/// assert_eq!(report.uptime_ms, 10_000);
/// assert_eq!(report.tasks[0].target_rate_hz, 250);
/// assert_eq!(report.tasks[0].rate_hz, 250.0);
/// assert_eq!(report.tasks[0].max_run_us, 900);
/// ```
#[derive(Debug, Clone, PartialEq)]
pub struct HostHealth {
    /// The runner's stats so far, as its hook gets them.
    pub stats: RunStats,
    /// The runner's period ([`RealTimeRunner::period`](crate::RealTimeRunner::period)).
    pub period: Duration,
    /// Each sensor's row: the state source's
    /// [`SensorStats::report`](lapwing::estimation::SensorStats::report).
    pub sensors: SensorReport,
    /// What the flown state can be trusted for: what the
    /// [`EstimatorFailsafe`](lapwing::commanders::EstimatorFailsafe) is handed.
    pub estimator: EstimatorHealth,
    /// What refuses an arm now
    /// ([`EstimatorFailsafe::arm_blockers`](lapwing::commanders::EstimatorFailsafe::arm_blockers)).
    pub arm_blockers: ArmBlockers,
    /// The link's counters ([`LinkHealth::new`]).
    pub link: LinkHealth,
}

impl HostHealth {
    /// The health report: uptime from priming, this build as the firmware version
    /// ([`firmware_version`]), one task row for the flight loop ([`flight_loop_task`]), no
    /// buses (a simulator has none), and the rest as given.
    pub fn report(&self) -> HealthReport {
        let mut tasks = lapwing_link::heapless::Vec::new();
        // One row into an empty list of `MAX_TASKS` (7) always fits.
        let _ = tasks.push(flight_loop_task(&self.stats, self.period));
        HealthReport {
            uptime_ms: saturate(self.stats.elapsed.as_millis()),
            firmware_version: firmware_version(),
            estimator: self.estimator,
            arm_blockers: self.arm_blockers,
            sensors: self.sensors,
            tasks,
            link: self.link,
            ..HealthReport::default()
        }
    }
}

/// The flight loop's [`TaskHealth`] from the runner's stats at `period`:
///
/// - `runs`: the ticks;
/// - `target_rate_hz`: the period's rate, rounded;
/// - `rate_hz`: the average since priming ([`RunStats::average_hz`]), 0 before the first tick;
/// - `max_run_us`: the longest step ([`RunStats::max_step`]);
/// - `overruns`: steps longer than the period ([`RunStats::long_steps`]);
/// - `slips`: stalls the runner resynced after ([`RunStats::overruns`]), each a tick started
///   more than 100 ms (or a period) late. A shorter lag is caught up, so it isn't counted.
///
/// Counts saturate.
pub fn flight_loop_task(stats: &RunStats, period: Duration) -> TaskHealth {
    let target_hz = period.as_secs_f64().recip().round();
    TaskHealth {
        task: TaskId::FlightLoop,
        runs: saturate(stats.ticks),
        // `as` saturates a float, and reads NaN as 0.
        target_rate_hz: target_hz as u16,
        rate_hz: stats.average_hz().unwrap_or(0.0) as f32,
        max_run_us: saturate(stats.max_step.as_micros()),
        overruns: saturate(stats.long_steps),
        slips: saturate(stats.overruns),
    }
}

/// This build ([`BUILD`](crate::BUILD)) cut to fit by
/// [`firmware_version_from`]: the commit, and `-dirty` when built with uncommitted changes.
pub fn firmware_version() -> FirmwareVersion {
    firmware_version_from(crate::BUILD)
}

/// The reply a SITL host gives `request`: `health()` for a health report, no crash report, no
/// raw sensor readings (a simulator's need no calibration), and
/// a reboot (to the firmware or the bootloader) [`Unsupported`](RebootReply::Unsupported), armed
/// or not: a simulator can't restart itself. It keeps no params across a run: no param store,
/// and a save or erase [`Unsupported`](StoreReply::Unsupported). It keeps no on-board flight log
/// ([`LogState::Unsupported`](lapwing_link::diagnostics::LogState::Unsupported)), and times no
/// stages of its tick (no stage timing, and nothing to reset).
pub fn answer(
    request: DiagnosticsRequest,
    health: impl FnOnce() -> HealthReport,
) -> DiagnosticsReply {
    match request {
        DiagnosticsRequest::Health => DiagnosticsReply::Health(health()),
        DiagnosticsRequest::CrashReport => DiagnosticsReply::CrashReport(None),
        DiagnosticsRequest::RawSensors => DiagnosticsReply::RawSensors(RawSensors::default()),
        DiagnosticsRequest::Reboot { .. } => DiagnosticsReply::Reboot(RebootReply::Unsupported),
        DiagnosticsRequest::ParamStore => DiagnosticsReply::ParamStore(None),
        DiagnosticsRequest::SaveParams => DiagnosticsReply::SaveParams(StoreReply::Unsupported),
        DiagnosticsRequest::EraseParams => DiagnosticsReply::EraseParams(StoreReply::Unsupported),
        DiagnosticsRequest::FlightLog => {
            DiagnosticsReply::FlightLog(FlightLogStatus::unsupported())
        }
        DiagnosticsRequest::StageTiming | DiagnosticsRequest::StageTimingReset => {
            DiagnosticsReply::StageTiming(None)
        }
    }
}

/// What one [`serve`] did.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Served {
    /// Requests answered.
    pub answered: usize,
    /// Replies dropped: the publisher's reply queue was full.
    pub dropped: usize,
}

/// Answers every diagnostics request `poller` received ([`answer`]), building a health report
/// with `health` only when one is asked for. The replies go down the link on the publisher's
/// next tick. Logs each request at `debug`, and a reboot request at `info`.
pub fn serve<R: LinkRx>(
    poller: &mut FcPoller<'_, R>,
    mut health: impl FnMut() -> HealthReport,
) -> Served {
    let mut served = Served::default();
    while let Some(request) = poller.diagnostics_request() {
        if let DiagnosticsRequest::Reboot { to_bootloader } = request {
            info!("diagnostics: reboot requested (to bootloader: {to_bootloader}): unsupported");
        } else {
            debug!("diagnostics: {request:?} requested");
        }
        if poller.reply_diagnostics(answer(request, &mut health)) {
            served.answered += 1;
        } else {
            served.dropped += 1;
        }
    }
    served
}

/// `count` as a `u32`, saturating.
fn saturate(count: impl TryInto<u32>) -> u32 {
    count.try_into().unwrap_or(u32::MAX)
}
