//! Diagnostics over the link: a companion asks how the flight controller is doing
//! ([`HealthReport`]), why it last reset ([`CrashReport`]), what its sensors read before
//! calibration ([`RawSensors`]), what its param store holds ([`ParamStoreStatus`]), what its
//! on-board flight log is doing ([`FlightLogStatus`]), where its flight loop's tick spends its
//! time ([`StageTiming`]), for a reboot, or to save or erase its params ([`DiagnosticsRequest`]),
//! and the flight controller answers each request once ([`DiagnosticsReply`]). Nothing is sent
//! unasked: a companion restarting mid-flight asks again.
//!
//! Core computes what it owns ([`EstimatorHealth`], each sensor's
//! [`SensorStatus`](lapwing::estimation::SensorStatus), the [`ArmBlockers`]); the report
//! adds what only the flight controller's host knows (task timing,
//! bus and link counters, versions, uptime). The host, a board or a SITL runner, takes the
//! requests from [`FcPoller::diagnostics_request`] between ticks and hands its answer to
//! [`FcPoller::reply_diagnostics`]; the [`LinkPublisher`](crate::publisher::LinkPublisher)
//! sends it on its next tick.
//!
//! [`FcPoller::diagnostics_request`]: crate::fc::FcPoller::diagnostics_request
//! [`FcPoller::reply_diagnostics`]: crate::fc::FcPoller::reply_diagnostics

use core::panic::Location;

use lapwing::Vec3;
use lapwing::commanders::ArmBlockers;
use lapwing::estimation::{EstimatorHealth, GnssSample, SensorReport};
use serde::{Deserialize, Serialize};

use crate::PROTOCOL_VERSION;
use crate::router::RouteStats;

#[cfg(test)]
mod tests;

/// What a companion asks of the flight controller's diagnostics:
/// [`Uplink::Diagnostics`](crate::Uplink::Diagnostics). Each is answered with one
/// [`DiagnosticsReply`] of the same kind.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum DiagnosticsRequest {
    /// How the flight controller is doing now: answered with [`DiagnosticsReply::Health`].
    Health,
    /// Why the flight controller last reset: answered with [`DiagnosticsReply::CrashReport`].
    CrashReport,
    /// The sensors' newest readings before calibration, for a calibration a companion fits
    /// (`fc_diag mag-cal`): answered with [`DiagnosticsReply::RawSensors`].
    RawSensors,
    /// Restart the flight controller, into its bootloader (to flash new firmware) when
    /// `to_bootloader`, as MAVLink's `MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN` does with
    /// `REBOOT_SHUTDOWN_ACTION_REBOOT_TO_BOOTLOADER`. Answered with
    /// [`DiagnosticsReply::Reboot`] before the restart.
    Reboot {
        /// Restart into the bootloader rather than the firmware.
        to_bootloader: bool,
    },
    /// What the param store loaded at boot and what its last save or erase came to: answered
    /// with [`DiagnosticsReply::ParamStore`].
    ParamStore,
    /// Keep the params' current values across a power cycle: answered at once with
    /// [`DiagnosticsReply::SaveParams`]; the save itself takes seconds, and
    /// [`ParamStore`](Self::ParamStore) says when it ends. Refused while armed.
    SaveParams,
    /// Forget the kept params, so the next boot flies the firmware's defaults (the params in
    /// use now are unchanged): answered at once with [`DiagnosticsReply::EraseParams`], the
    /// erase followed as a save is. Refused while armed.
    EraseParams,
    /// What the on-board flight log is doing: answered with [`DiagnosticsReply::FlightLog`].
    FlightLog,
    /// Where the flight loop's tick spends its time, stage by stage: answered with
    /// [`DiagnosticsReply::StageTiming`].
    StageTiming,
    /// The stage timing as it stands, then zeroed, so the next
    /// [`StageTiming`](Self::StageTiming) covers only the ticks since: answered with
    /// [`DiagnosticsReply::StageTiming`]. Allowed armed: a window over a flight starts here.
    StageTimingReset,
}

/// The answer to a [`DiagnosticsRequest`]:
/// [`Downlink::Diagnostics`](crate::Downlink::Diagnostics).
///
/// # Examples
///
/// ```
/// use lapwing_link::diagnostics::{DiagnosticsReply, RebootReply};
/// use lapwing_link::{Downlink, MAX_FRAME_LEN, Message};
///
/// let refused = Downlink::Diagnostics(DiagnosticsReply::Reboot(RebootReply::RefusedArmed));
/// let mut frame = [0u8; MAX_FRAME_LEN];
/// let len = refused.encode(&mut frame).unwrap();
/// assert_eq!(Downlink::decode(&mut frame[..len]), Ok(refused));
/// ```
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum DiagnosticsReply {
    /// The flight controller's health.
    Health(HealthReport),
    /// What the flight controller kept from before its last reset; `None` where it keeps
    /// nothing (a simulator).
    CrashReport(Option<CrashReport>),
    /// The sensors' newest readings before calibration.
    RawSensors(RawSensors),
    /// What became of a reboot request.
    Reboot(RebootReply),
    /// The param store's state; `None` where params aren't kept (a simulator, a hardware in
    /// the loop build).
    ParamStore(Option<ParamStoreStatus>),
    /// What became of a save request.
    SaveParams(StoreReply),
    /// What became of an erase request.
    EraseParams(StoreReply),
    /// The on-board flight log's state.
    FlightLog(FlightLogStatus),
    /// Each stage's timing in the flight loop's tick, for a stage timing request or its reset
    /// (as it stood before); `None` where the host doesn't time its stages (a simulator).
    StageTiming(Option<StageTiming>),
}

/// What the flight controller's on-board flight log is doing: the answer to
/// [`DiagnosticsRequest::FlightLog`]. A board writes one log file per arming, from arm to
/// disarm (as PX4's `SDLOG_MODE` 0 does), each a [`flight_log`](crate::flight_log) of the frames
/// its publisher sends, records at the loop's rate.
///
/// The counters run from boot. Every log since boot is whole when the state reads
/// [`LogState::Ready`] or [`LogState::Logging`], no frame was dropped, and no card write failed:
/// a log a failed write cut short leaves the state [`LogState::Ready`] again after the next
/// disarmed probe, with only [`write_errors`](Self::write_errors) to show it.
///
/// # Examples
///
/// ```
/// use lapwing_link::diagnostics::{DiagnosticsReply, FlightLogStatus, LogState};
/// use lapwing_link::{Downlink, MAX_FRAME_LEN, Message};
///
/// let status = FlightLogStatus {
///     state: LogState::Logging,
///     file_number: Some(42),
///     bytes_written: 1_200_000,
///     ..FlightLogStatus::unsupported()
/// };
/// let reply = Downlink::Diagnostics(DiagnosticsReply::FlightLog(status));
/// let mut frame = [0u8; MAX_FRAME_LEN];
/// let len = reply.encode(&mut frame).unwrap();
/// assert_eq!(Downlink::decode(&mut frame[..len]), Ok(reply));
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct FlightLogStatus {
    /// What the log is doing.
    pub state: LogState,
    /// The number of the log file being written, or else the last one written since boot
    /// (`/LOGS/L0000042.LOG` is 42); `None` before the first.
    pub file_number: Option<u32>,
    /// Bytes in that file so far, saturating.
    pub bytes_written: u32,
    /// Frames dropped because the writer fell behind (the ring between the flight loop and the
    /// card was full), saturating. Each shows in the log as a gap.
    pub frames_dropped: u32,
    /// Card operations that failed (creating, writing, syncing, or closing a file), saturating.
    pub write_errors: u32,
    /// The most bytes the ring ever held, against [`ring_capacity_bytes`](Self::ring_capacity_bytes):
    /// how near the card's slowest write came to dropping frames.
    pub ring_high_water_bytes: u32,
    /// The bytes the ring holds.
    pub ring_capacity_bytes: u32,
    /// The longest single write or sync to the card, in ms, saturating.
    pub longest_write_ms: u32,
    /// The longest start of a log file (failed ones included), in ms, saturating: the frames
    /// queued meanwhile wait in the ring, as through a write.
    pub longest_create_ms: u32,
}

impl FlightLogStatus {
    /// The status of a flight controller that keeps no log (a simulator, a hardware in the loop
    /// build): [`LogState::Unsupported`], every counter zero.
    pub const fn unsupported() -> Self {
        Self {
            state: LogState::Unsupported,
            file_number: None,
            bytes_written: 0,
            frames_dropped: 0,
            write_errors: 0,
            ring_high_water_bytes: 0,
            ring_capacity_bytes: 0,
            longest_write_ms: 0,
            longest_create_ms: 0,
        }
    }
}

/// What the on-board flight log is doing: [`FlightLogStatus::state`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[non_exhaustive]
pub enum LogState {
    /// The flight controller keeps no log (a simulator, a hardware in the loop build).
    Unsupported,
    /// No card answers. Looked for again every few seconds while disarmed.
    NoCard,
    /// A card is mounted: the next arming starts a log.
    Ready,
    /// Writing a log: armed, or disarmed and finishing the file.
    Logging,
    /// The card has no room for another byte or another log file. Nothing is logged until a
    /// disarmed look finds room.
    Full,
    /// A card operation failed. Nothing is logged until a disarmed look mounts the card again.
    Error(LogFault),
}

/// Which card operation failed: [`LogState::Error`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[non_exhaustive]
pub enum LogFault {
    /// Mounting the card's volume or reading its log directory (an unformatted card, or one not
    /// FAT).
    Mount,
    /// Creating the log file.
    Create,
    /// Writing to it.
    Write,
    /// Syncing it, so a power cut keeps what was written.
    Sync,
    /// Closing it.
    Close,
}

/// Most [`StageTiming::stages`] rows: the [`StageId`]s, with room for more.
pub const MAX_STAGES: usize = 8;

/// Most [`StageTiming::estimate_parts`] rows: the [`EstimatePartId`]s, with room for more.
pub const MAX_ESTIMATE_PARTS: usize = 10;

/// Where the flight loop's tick spends its time: the answer to
/// [`DiagnosticsRequest::StageTiming`]. [`TaskHealth`] times the tick whole; this splits it into
/// its stages ([`StageId`]), each with its mean and longest run since boot, and its share of the
/// longest tick, so a tick that runs long names the stage it went to.
/// [`estimate_parts`](Self::estimate_parts) splits the [`StageId::Estimate`] stage the same way,
/// by the estimator's parts.
///
/// The counts run from boot, or from the last [`DiagnosticsRequest::StageTimingReset`].
///
/// The worst tick's stage times add up to [`worst_tick_us`](Self::worst_tick_us) less the gaps
/// the host doesn't time (the host's docs name them). Two stages' [`StageHealth::max_run_us`] may
/// come from different ticks, so the longest runs can add up to more than any tick.
///
/// # Examples
///
/// ```
/// use lapwing_link::diagnostics::{
///     DiagnosticsReply, EstimatePartId, PartHealth, StageHealth, StageId, StageTiming,
/// };
/// use lapwing_link::{Downlink, MAX_FRAME_LEN, Message};
///
/// let mut timing = StageTiming { ticks: 15_000, worst_tick_us: 2_100, ..StageTiming::default() };
/// let estimate = StageHealth {
///     stage: StageId::Estimate,
///     mean_run_us: 420.5,
///     max_run_us: 1_300,
///     in_worst_tick_us: 1_250,
/// };
/// timing.stages.push(estimate).unwrap();
/// let predict = PartHealth {
///     part: EstimatePartId::Predict,
///     runs: 15_000,
///     mean_run_us: 250.0,
///     max_run_us: 580,
///     in_worst_tick_us: 260,
/// };
/// timing.estimate_parts.push(predict).unwrap();
///
/// let reply = Downlink::Diagnostics(DiagnosticsReply::StageTiming(Some(timing)));
/// let mut frame = [0u8; MAX_FRAME_LEN];
/// let len = reply.encode(&mut frame).unwrap();
/// assert_eq!(Downlink::decode(&mut frame[..len]), Ok(reply));
/// ```
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct StageTiming {
    /// Ticks timed since boot, saturating.
    pub ticks: u32,
    /// The longest tick since boot, in µs, saturating: the one
    /// [`StageHealth::in_worst_tick_us`] splits.
    pub worst_tick_us: u32,
    /// Each stage's timing, in tick order.
    pub stages: heapless::Vec<StageHealth, MAX_STAGES, u8>,
    /// Each of the estimator's parts' timing, in [`EstimatePartId`] order: what the
    /// [`StageId::Estimate`] stage spends in the estimator. The rest of the stage is the state
    /// source's own work (the sensor reads, and on a board the timing's bookkeeping), and any
    /// higher-priority work that preempts a part lands in it. Empty where the host doesn't time
    /// its estimator's parts.
    pub estimate_parts: heapless::Vec<PartHealth, MAX_ESTIMATE_PARTS, u8>,
}

/// A stage of one flight loop tick, in the order a tick runs them: [`StageHealth::stage`].
///
/// A stage's time includes any higher-priority work that preempted it: on the ARK FPV, the IMU's
/// reads land in whichever of [`Link`](Self::Link), [`Estimate`](Self::Estimate),
/// [`Control`](Self::Control), or [`Telemetry`](Self::Telemetry) they interrupt.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[non_exhaustive]
pub enum StageId {
    /// From the sensor read that completed the tick's sample to the tick's start: the read
    /// itself, waking the tick, and any higher-priority work that ran first.
    Wait,
    /// Serving the link: handing it the estimator's health and
    /// [`FcPoller::poll`](crate::fc::FcPoller::poll) (routing, params, diagnostics answers).
    Link,
    /// The state source's [`state`](lapwing::StateSource::state): the sensor reads and the
    /// estimator's update.
    Estimate,
    /// The rest of the [`FlightLoop`](lapwing::FlightLoop) step: commander, guidance,
    /// stabilizer, mixer, and actuate.
    Control,
    /// The step's [`publish`](lapwing::TelemetryPublisher::publish).
    Telemetry,
}

/// One stage's timing since boot (or the last reset): [`StageTiming::stages`].
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct StageHealth {
    /// The stage.
    pub stage: StageId,
    /// Its mean run since boot (or the last reset), in µs.
    pub mean_run_us: f32,
    /// Its longest run since boot (or the last reset), in µs, saturating.
    pub max_run_us: u32,
    /// Its run in the longest tick ([`StageTiming::worst_tick_us`]), in µs, saturating.
    pub in_worst_tick_us: u32,
}

/// A part of the estimator's update: [`PartHealth::part`]. An update starts or predicts first and
/// hands on its output last; the fuses between run in whatever order the estimator picks them
/// (`FusionNav` fuses the reading waiting longest, one a tick by default). Each runs only on
/// the ticks that need it (a fuse on a tick its estimator picks that sensor's reading, which can
/// be ticks after it arrived), and its time is from the end of the part before it, so a tick's
/// parts add up to the estimator's update.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[non_exhaustive]
pub enum EstimatePartId {
    /// Starting the filter: aligning from a window of readings, or starting over after the IMU
    /// went silent.
    Start,
    /// Propagating the state and its covariance over the IMU reading; without GNSS it includes
    /// the position hold that keeps the tilt bounded, which the estimator can't time apart
    /// (`FusionNav` counts a predict whose hold was accepted as one of its tick's fuses).
    Predict,
    /// Fusing the barometer.
    Baro,
    /// Fusing the magnetometer.
    Mag,
    /// Fusing a GNSS solution's position.
    GnssPosition,
    /// Fusing a GNSS solution's velocity.
    GnssVelocity,
    /// The rest of the update, every tick: health and the state handed on.
    Output,
}

/// One estimator part's timing since boot (or the last reset): [`StageTiming::estimate_parts`].
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct PartHealth {
    /// The part.
    pub part: EstimatePartId,
    /// Ticks it ran on, saturating.
    pub runs: u32,
    /// Its mean run, in µs, over the ticks it ran on (not over every tick).
    pub mean_run_us: f32,
    /// Its longest run, in µs, saturating.
    pub max_run_us: u32,
    /// Its run in the longest tick ([`StageTiming::worst_tick_us`]), in µs, saturating; 0 where
    /// it didn't run in that tick.
    pub in_worst_tick_us: u32,
}

/// The sensors' newest readings before calibration: what a calibration fits.
///
/// # Examples
///
/// ```
/// use lapwing_link::diagnostics::{DiagnosticsReply, RawSensors};
/// use lapwing_link::lapwing::Vec3;
/// use lapwing_link::{Downlink, MAX_FRAME_LEN, Message};
///
/// let raw = RawSensors {
///     mag_ut: Some(Vec3::new(21.0, -3.5, 44.0)),
///     specific_force_mps2: Some(Vec3::new(0.1, 0.0, -9.8)),
///     gyro_radps: Some(Vec3::new(0.001, -0.002, 0.0)),
///     baro_altitude_m: Some(0.4),
///     gnss: None,
/// };
/// let reply = Downlink::Diagnostics(DiagnosticsReply::RawSensors(raw));
/// let mut frame = [0u8; MAX_FRAME_LEN];
/// let len = reply.encode(&mut frame).unwrap();
/// assert_eq!(Downlink::decode(&mut frame[..len]), Ok(reply));
/// ```
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct RawSensors {
    /// The magnetometer's field, in µT along the board's axes (the chip's mounting on the board
    /// applied), before hard- and soft-iron calibration and the board's rotation in the airframe:
    /// the axes a fit of the `MAG_` params is in. `None` without a magnetometer.
    pub mag_ut: Option<Vec3>,
    /// What the accelerometer feels, in m/s² along the board's forward, right, and down, before
    /// its offset is taken off and the board's rotation in the airframe turns it; `None`
    /// without an IMU.
    pub specific_force_mps2: Option<Vec3>,
    /// The gyro's rate, in rad/s about the board's forward, right, and down (right-handed:
    /// positive rolls the right side down), before the estimator takes its bias off and the
    /// board's rotation in the airframe turns it; at rest, the gyro's bias. `None` without an
    /// IMU.
    pub gyro_radps: Option<Vec3>,
    /// The barometer's height above where the board booted, in meters (up positive), before
    /// the estimator blends it with the accelerometer; `None` without a barometer or before it
    /// has set where it booted.
    pub baro_altitude_m: Option<f32>,
    /// The GNSS receiver's newest solution as it sent it, its age zero (the receiver doesn't
    /// know its own lag); `None` without a receiver or before its first solution.
    pub gnss: Option<GnssSample>,
}

/// What became of a [`DiagnosticsRequest::Reboot`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[non_exhaustive]
pub enum RebootReply {
    /// The flight controller restarts once this reply is sent.
    Accepted,
    /// Refused: the motors are armed. There is no override, unlike ArduPilot's
    /// `GCS_MAVLINK::handle_preflight_reboot`, which reboots armed on a force value.
    RefusedArmed,
    /// The flight controller can't restart itself (a simulator).
    Unsupported,
}

/// What became of a [`DiagnosticsRequest::SaveParams`] or
/// [`DiagnosticsRequest::EraseParams`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[non_exhaustive]
pub enum StoreReply {
    /// Started: [`ParamStoreStatus::activity`] reads [`StoreActivity::Saving`] or
    /// [`StoreActivity::Erasing`] from this reply on, until it ends.
    Started,
    /// Refused: the motors are armed. The flight controller writes its flash only on the
    /// ground, as PX4's `ParamAutosave` waits for disarm.
    RefusedArmed,
    /// Refused: a save or erase is still running.
    Busy,
    /// The flight controller keeps no params (a simulator, a hardware in the loop build).
    Unsupported,
    /// Refused: the params can't be laid out as a record ([`StoreFailure::TooLarge`],
    /// [`StoreFailure::ParamCount`], [`StoreFailure::NameTooLong`]); the activity is
    /// unchanged. The same params fail again until they change.
    Failed(StoreFailure),
}

/// What the param store holds and is doing: the answer to [`DiagnosticsRequest::ParamStore`].
///
/// # Examples
///
/// ```
/// use lapwing_link::diagnostics::{
///     DiagnosticsReply, ParamStoreStatus, StoreActivity, StoreBoot, StoreSlot,
/// };
/// use lapwing_link::{Downlink, MAX_FRAME_LEN, Message};
///
/// let status = ParamStoreStatus {
///     boot: StoreBoot::Loaded {
///         slot: StoreSlot::B,
///         sequence: 7,
///         stored: 3,
///         applied: 3,
///         unknown: 0,
///         rejected: 0,
///     },
///     activity: StoreActivity::Saved { sequence: 8, stored: 4 },
/// };
/// let reply = Downlink::Diagnostics(DiagnosticsReply::ParamStore(Some(status)));
/// let mut frame = [0u8; MAX_FRAME_LEN];
/// let len = reply.encode(&mut frame).unwrap();
/// assert_eq!(Downlink::decode(&mut frame[..len]), Ok(reply));
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct ParamStoreStatus {
    /// What the boot found and applied.
    pub boot: StoreBoot,
    /// The last save or erase since boot.
    pub activity: StoreActivity,
}

/// One of the param store's two flash sectors.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum StoreSlot {
    A,
    B,
}

/// What the param store found at boot.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[non_exhaustive]
pub enum StoreBoot {
    /// Both sectors erased: the params are the firmware's defaults.
    Empty,
    /// Something in the sectors, but no valid record (corrupt, or another format version): the
    /// params are the firmware's defaults.
    Invalid,
    /// A record loaded from `slot` with `sequence`: of its `stored` params, `applied` were set,
    /// `unknown` name no param of this firmware, and `rejected` were refused by validation
    /// (those keep their defaults).
    Loaded {
        slot: StoreSlot,
        sequence: u32,
        stored: u16,
        applied: u16,
        unknown: u16,
        rejected: u16,
    },
}

/// The param store's last save or erase since boot.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[non_exhaustive]
pub enum StoreActivity {
    /// None since boot.
    Idle,
    /// A save is running: erasing a sector, then writing the record.
    Saving,
    /// A save wrote the record with `sequence`, `stored` params changed from their defaults.
    Saved { sequence: u32, stored: u16 },
    /// An erase is running.
    Erasing,
    /// An erase cleared both sectors.
    Erased,
    /// The last save or erase failed; the record before it, if any, still loads.
    Failed(StoreFailure),
}

/// Why a save or erase failed: laying the record out, answered at once in
/// [`StoreReply::Failed`], or the flash, in [`StoreActivity::Failed`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[non_exhaustive]
pub enum StoreFailure {
    /// More params changed from their defaults than one record holds.
    TooLarge,
    /// The firmware has more params than the store's snapshot of their defaults holds, so it
    /// can't tell which changed: a fault of the build, not of the params.
    ParamCount,
    /// A param's name is longer than a record's entry holds.
    NameTooLong,
    /// The flash refused an erase.
    Erase,
    /// The flash refused a write.
    Program,
    /// The record read back doesn't match what was written.
    Verify,
}

/// Longest [`HealthReport::firmware_version`] in bytes.
pub const MAX_FIRMWARE_VERSION_LEN: usize = 16;

/// [`HealthReport::firmware_version`] text, at most [`MAX_FIRMWARE_VERSION_LEN`] bytes, e.g.
/// `0.3.0` or a commit's short hash. `u8` length: smaller in memory, same on the wire.
pub type FirmwareVersion = heapless::String<MAX_FIRMWARE_VERSION_LEN, u8>;

/// `text`'s first [`MAX_FIRMWARE_VERSION_LEN`] bytes as a [`FirmwareVersion`], cut on a
/// character boundary: a build stamp longer than the field keeps its commit and `-dirty`.
///
/// # Examples
///
/// ```
/// use lapwing_link::diagnostics::firmware_version_from;
///
/// let version = firmware_version_from("0123456789-dirty.0a1b2c3d");
/// assert_eq!(version.as_str(), "0123456789-dirty");
/// ```
pub fn firmware_version_from(text: &str) -> FirmwareVersion {
    let mut end = text.len().min(MAX_FIRMWARE_VERSION_LEN);
    while !text.is_char_boundary(end) {
        end -= 1;
    }
    // At most `MAX_FIRMWARE_VERSION_LEN` bytes, so it fits.
    FirmwareVersion::try_from(&text[..end]).unwrap_or_default()
}

/// Most [`HealthReport::tasks`] rows.
pub const MAX_TASKS: usize = 7;

/// Most [`HealthReport::buses`] rows: a board's IMU, barometer, and magnetometer buses, and
/// UARTs for satellite navigation, the receiver, and telemetry.
pub const MAX_BUSES: usize = 6;

/// How the flight controller is doing: the answer to [`DiagnosticsRequest::Health`].
///
/// The host fills it when asked, between ticks: core's parts from the estimator, the
/// [`EstimatorFailsafe`](lapwing::commanders::EstimatorFailsafe), and the state source's
/// [`SensorStats`](lapwing::estimation::SensorStats); the rest from its own counters.
/// Every field is fixed-size, and the largest report fits one frame.
///
/// # Examples
///
/// ```
/// use lapwing_link::diagnostics::{
///     DiagnosticsReply, HealthReport, TaskHealth, TaskId,
/// };
/// use lapwing_link::lapwing::estimation::SensorStats;
/// use lapwing_link::{Downlink, MAX_FRAME_LEN, Message};
///
/// let mut report = HealthReport {
///     uptime_ms: 12_000,
///     firmware_version: "0.3.0".try_into().unwrap(),
///     sensors: SensorStats::default().report(),
///     ..HealthReport::default()
/// };
/// let flight_loop = TaskHealth {
///     task: TaskId::FlightLoop,
///     runs: 3_000,
///     target_rate_hz: 250,
///     rate_hz: 249.8,
///     max_run_us: 950,
///     overruns: 0,
///     slips: 1,
/// };
/// report.tasks.push(flight_loop).unwrap();
///
/// let reply = Downlink::Diagnostics(DiagnosticsReply::Health(report));
/// let mut frame = [0u8; MAX_FRAME_LEN];
/// let len = reply.encode(&mut frame).unwrap();
/// assert_eq!(Downlink::decode(&mut frame[..len]), Ok(reply));
/// ```
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct HealthReport {
    /// Time since the flight controller booted, in ms, saturating (49 days).
    pub uptime_ms: u32,
    /// The [`PROTOCOL_VERSION`] the flight controller speaks.
    pub protocol_version: u8,
    /// The firmware's version.
    pub firmware_version: FirmwareVersion,
    /// Which parts of the estimate can be flown on
    /// ([`Estimator::health`](lapwing::estimation::Estimator::health)).
    pub estimator: EstimatorHealth,
    /// What refuses an arm request now
    /// ([`EstimatorFailsafe::arm_blockers`](lapwing::commanders::EstimatorFailsafe::arm_blockers));
    /// empty when the vehicle may arm.
    pub arm_blockers: ArmBlockers,
    /// Each sensor's row ([`SensorStats::report`](lapwing::estimation::SensorStats::report)).
    pub sensors: SensorReport,
    /// Each task's timing, in the host's order.
    pub tasks: heapless::Vec<TaskHealth, MAX_TASKS, u8>,
    /// Each bus's counters, in the host's order.
    pub buses: heapless::Vec<BusHealth, MAX_BUSES, u8>,
    /// The link's counters.
    pub link: LinkHealth,
}

impl Default for HealthReport {
    /// Nothing known yet, at this crate's [`PROTOCOL_VERSION`]: no time, no version text, an
    /// estimate trusted for nothing, nothing blocking an arm, no sensor read, no tasks or buses.
    fn default() -> Self {
        Self {
            uptime_ms: 0,
            protocol_version: PROTOCOL_VERSION,
            firmware_version: FirmwareVersion::new(),
            estimator: EstimatorHealth::default(),
            arm_blockers: ArmBlockers::default(),
            sensors: SensorReport::default(),
            tasks: heapless::Vec::new(),
            buses: heapless::Vec::new(),
            link: LinkHealth::default(),
        }
    }
}

/// A task the flight controller schedules: [`TaskHealth::task`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[non_exhaustive]
pub enum TaskId {
    /// The flight loop: sensors, estimate, and one [`FlightLoop`](lapwing::FlightLoop)
    /// step.
    FlightLoop,
    /// Reading the IMU, where it runs apart from the flight loop.
    Imu,
    /// Reading the barometer.
    Baro,
    /// Reading the magnetometer.
    Mag,
    /// Reading satellite navigation.
    Gnss,
    /// Reading the radio receiver.
    Rc,
    /// Serving the link between ticks ([`FcPoller::poll`](crate::fc::FcPoller::poll)).
    Link,
    /// The USB stack.
    Usb,
    /// A once-a-second housekeeping task (status LEDs, per-second rates).
    Heartbeat,
}

/// One task's timing since boot, as ArduPilot's `AP_Scheduler` keeps per task
/// (`PerfInfo::TaskInfo`): how often it ran against how often it should, its longest run, and
/// how often it ran long or late.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct TaskHealth {
    /// The task.
    pub task: TaskId,
    /// Runs since boot, saturating.
    pub runs: u32,
    /// The rate it is scheduled at, in Hz; 0 for a task woken by events rather than a period
    /// (a USB stack).
    pub target_rate_hz: u16,
    /// The rate it ran at, measured over the host's last window, in Hz.
    pub rate_hz: f32,
    /// Its longest run since boot, in µs, saturating.
    pub max_run_us: u32,
    /// Runs since boot that took longer than its period, saturating.
    pub overruns: u32,
    /// Runs since boot that started a period or more late, saturating. A sensor task the host
    /// restarts when its sensor stops answering counts each restart here, as a run that came
    /// many periods late.
    pub slips: u32,
}

/// A bus the flight controller talks to its sensors on: [`BusHealth::bus`]. Each carries the
/// peripheral's number (`Spi(1)` for SPI1).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[non_exhaustive]
pub enum BusId {
    /// An SPI peripheral.
    Spi(u8),
    /// An I²C peripheral.
    I2c(u8),
    /// A UART.
    Uart(u8),
}

/// One bus's counters since boot, as ArduPilot's `PM` log message counts SPI and I²C
/// transactions.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct BusHealth {
    /// The bus.
    pub bus: BusId,
    /// Transfers started, saturating.
    pub transactions: u32,
    /// Transfers that failed (a timeout, a NACK, an overrun), saturating.
    pub errors: u32,
}

/// The link's counters since boot, on the flight controller's side.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct LinkHealth {
    /// Frames received, decoded or not ([`RouteStats::frames`]), saturating.
    pub frames_in: u32,
    /// Frames received that failed to decode ([`RouteStats::decode_errors`]), saturating.
    pub decode_errors: u32,
    /// Decoded messages dropped: their queue was full, or nothing consumes them
    /// ([`RouteStats::dropped`]), saturating.
    pub dropped_in: u32,
    /// Frames sent ([`LinkPublisher::frames_sent`](crate::publisher::LinkPublisher::frames_sent)),
    /// saturating.
    pub frames_out: u32,
    /// Sends that failed, the frame lost
    /// ([`LinkPublisher::send_errors`](crate::publisher::LinkPublisher::send_errors)),
    /// saturating.
    pub send_errors: u32,
}

impl LinkHealth {
    /// The counters from what the router received since boot
    /// ([`FcPoller::received`](crate::fc::FcPoller::received)) and what the publisher sent.
    ///
    /// # Examples
    ///
    /// ```
    /// use lapwing_link::diagnostics::LinkHealth;
    /// use lapwing_link::router::RouteStats;
    ///
    /// let received = RouteStats { frames: 10, decode_errors: 1, dropped: 2 };
    /// let link = LinkHealth::new(received, 500, 3);
    /// assert_eq!((link.frames_in, link.frames_out, link.send_errors), (10, 500, 3));
    /// ```
    pub fn new(received: RouteStats, frames_sent: u32, send_errors: u32) -> Self {
        Self {
            frames_in: saturate(received.frames),
            decode_errors: saturate(received.decode_errors),
            dropped_in: saturate(received.dropped),
            frames_out: frames_sent,
            send_errors,
        }
    }
}

fn saturate(count: usize) -> u32 {
    u32::try_from(count).unwrap_or(u32::MAX)
}

/// What the flight controller kept across its last reset: the answer to
/// [`DiagnosticsRequest::CrashReport`], as ArduPilot's `CrashDump` and PX4's `hardfault_log`
/// keep one, at this protocol's size.
///
/// A board keeps a panic's [`PanicLocation`] and a fault's [`FaultRecord`] as 32-bit words
/// ([`PanicLocation::to_words`], [`FaultRecord::to_words`]) in memory that survives a reset, each
/// marked valid by a magic word written last, and reads them back at the next boot
/// ([`PanicLocation::from_words`], [`FaultRecord::from_words`]).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct CrashReport {
    /// Where the firmware panicked before the reset; `None` when the reset wasn't a panic.
    pub panic: Option<PanicLocation>,
    /// The processor's fault before the reset; `None` when the reset wasn't a fault.
    pub fault: Option<FaultRecord>,
    /// What reset the flight controller.
    pub reset_cause: ResetCause,
}

/// Longest [`PanicLocation::file`] in bytes.
pub const MAX_PANIC_FILE_LEN: usize = 64;

/// [`PanicLocation::file`] text, at most [`MAX_PANIC_FILE_LEN`] bytes. `u8` length: smaller in
/// memory, same on the wire.
pub type PanicFile = heapless::String<MAX_PANIC_FILE_LEN, u8>;

/// Where a panic happened, from its [`Location`].
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PanicLocation {
    /// The source file's path, its last [`MAX_PANIC_FILE_LEN`] bytes where it is longer: the
    /// end names the file.
    pub file: PanicFile,
    /// The line, from 1.
    pub line: u32,
    /// The column, from 1.
    pub column: u32,
}

impl PanicLocation {
    /// `file`, `line`, and `column`, the path cut to its last [`MAX_PANIC_FILE_LEN`] bytes on a
    /// character boundary.
    ///
    /// # Examples
    ///
    /// ```
    /// use lapwing_link::diagnostics::{MAX_PANIC_FILE_LEN, PanicLocation};
    ///
    /// let long = format!("{}/src/main.rs", "deep/".repeat(20));
    /// let location = PanicLocation::new(&long, 42, 7);
    /// assert_eq!(location.file.len(), MAX_PANIC_FILE_LEN);
    /// assert!(location.file.ends_with("/src/main.rs"));
    /// ```
    pub fn new(file: &str, line: u32, column: u32) -> Self {
        let mut start = file.len().saturating_sub(MAX_PANIC_FILE_LEN);
        while !file.is_char_boundary(start) {
            start += 1;
        }
        // The tail is at most `MAX_PANIC_FILE_LEN` bytes, so it fits.
        let kept = PanicFile::try_from(&file[start..]).unwrap_or_default();
        Self {
            file: kept,
            line,
            column,
        }
    }
}

/// Words in a [`PanicLocation`] kept as words ([`PanicLocation::to_words`]): a magic word, the
/// line, the column, the file's length, and the file's [`MAX_PANIC_FILE_LEN`] bytes.
pub const PANIC_RECORD_WORDS: usize = 4 + MAX_PANIC_FILE_LEN / 4;

/// The first word of a kept [`PanicLocation`]: no value a power-on leaves (zero, all ones), nor
/// another record's magic.
const PANIC_MAGIC: u32 = 0x5041_4E43;

impl PanicLocation {
    /// The location as words, to keep across a reset: word 0 a magic value, 1 the line, 2 the
    /// column, 3 the file's length in bytes, then the file's bytes four to a word,
    /// little-endian, zero past its end. Write word 0 last: until it lands, what the words held
    /// before reads as no panic ([`from_words`](Self::from_words)).
    ///
    /// # Examples
    ///
    /// ```
    /// use lapwing_link::diagnostics::PanicLocation;
    ///
    /// let location = PanicLocation::new("src/main.rs", 42, 7);
    /// let words = location.to_words();
    /// assert_eq!(PanicLocation::from_words(&words), Some(location));
    /// assert_eq!(PanicLocation::from_words(&[0; 20]), None);
    /// ```
    pub fn to_words(&self) -> [u32; PANIC_RECORD_WORDS] {
        let mut words = [0; PANIC_RECORD_WORDS];
        words[1] = self.line;
        words[2] = self.column;
        let file = self.file.as_bytes();
        words[3] = file.len() as u32;
        for (word, chunk) in words[4..].iter_mut().zip(file.chunks(4)) {
            let mut bytes = [0; 4];
            bytes[..chunk.len()].copy_from_slice(chunk);
            *word = u32::from_le_bytes(bytes);
        }
        words[0] = PANIC_MAGIC;
        words
    }

    /// The location [`to_words`](Self::to_words) kept, or `None` when the words hold none: no
    /// magic word, a file longer than [`MAX_PANIC_FILE_LEN`], or a file that isn't UTF-8.
    pub fn from_words(words: &[u32; PANIC_RECORD_WORDS]) -> Option<Self> {
        if words[0] != PANIC_MAGIC {
            return None;
        }
        let len = usize::try_from(words[3]).ok()?;
        if len > MAX_PANIC_FILE_LEN {
            return None;
        }
        let mut bytes = [0u8; MAX_PANIC_FILE_LEN];
        for (chunk, word) in bytes.chunks_mut(4).zip(&words[4..]) {
            chunk.copy_from_slice(&word.to_le_bytes());
        }
        let file = core::str::from_utf8(&bytes[..len]).ok()?;
        Some(Self {
            file: PanicFile::try_from(file).ok()?,
            line: words[1],
            column: words[2],
        })
    }
}

impl From<&Location<'_>> for PanicLocation {
    fn from(location: &Location<'_>) -> Self {
        Self::new(location.file(), location.line(), location.column())
    }
}

/// A processor fault (a Cortex-M `HardFault`, which faults the firmware doesn't handle escalate
/// to), as the fault handler saw it: where it struck, and the fault status registers that say
/// why. `HardFault` is a different event from a panic: a bad memory access, an undefined
/// instruction, a stack that overflowed, none of which Rust's checks catch.
///
/// # Examples
///
/// ```
/// use lapwing_link::diagnostics::{FaultFrame, FaultRecord};
///
/// let fault = FaultRecord {
///     frame: Some(FaultFrame { pc: 0x0800_1234, lr: 0x0800_1201, xpsr: 0x0100_0000 }),
///     sp: 0x2001_FF00,
///     cfsr: 0x0000_8200, // a precise bus fault, BFAR valid
///     hfsr: 0x4000_0000, // escalated
///     mmfar: 0,
///     bfar: 0xFFFF_FFF0,
/// };
/// assert_eq!(FaultRecord::from_words(&fault.to_words()), Some(fault));
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct FaultRecord {
    /// The registers the processor pushed on the stack as it took the fault; `None` when the
    /// stack pointer was outside the stack (it overflowed), so no frame could be read.
    pub frame: Option<FaultFrame>,
    /// The stack pointer the fault left, the frame's address.
    pub sp: u32,
    /// Configurable Fault Status Register (`SCB->CFSR`): which memory-management, bus, or usage
    /// fault it was.
    pub cfsr: u32,
    /// HardFault Status Register (`SCB->HFSR`): bit 30 set when a fault escalated to it.
    pub hfsr: u32,
    /// MemManage Fault Address Register (`SCB->MMFAR`): valid when `cfsr`'s MMARVALID (bit 7)
    /// is set.
    pub mmfar: u32,
    /// BusFault Address Register (`SCB->BFAR`): valid when `cfsr`'s BFARVALID (bit 15) is set.
    pub bfar: u32,
}

/// Registers from a fault's stacked exception frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct FaultFrame {
    /// The instruction that faulted, or the next one for an imprecise bus fault.
    pub pc: u32,
    /// The link register: where the faulting function was called from.
    pub lr: u32,
    /// The program status register: its low 9 bits the exception the processor was handling, 0
    /// in thread mode.
    pub xpsr: u32,
}

/// Words in a [`FaultRecord`] kept as words ([`FaultRecord::to_words`]).
pub const FAULT_RECORD_WORDS: usize = 10;

/// The first word of a kept [`FaultRecord`]: no value a power-on leaves (zero, all ones), nor
/// another record's magic.
const FAULT_MAGIC: u32 = 0x4641_554C;

impl FaultRecord {
    /// The record as words, to keep across a reset: word 0 a magic value, 1 whether the frame
    /// was read (1) or not (0), 2–4 the frame's `pc`, `lr`, and `xpsr` (zero without one), 5
    /// `sp`, 6 `cfsr`, 7 `hfsr`, 8 `mmfar`, 9 `bfar`. Write word 0 last: until it lands, what the
    /// words held before reads as no fault ([`from_words`](Self::from_words)).
    pub fn to_words(&self) -> [u32; FAULT_RECORD_WORDS] {
        let frame = self.frame.unwrap_or(FaultFrame {
            pc: 0,
            lr: 0,
            xpsr: 0,
        });
        [
            FAULT_MAGIC,
            u32::from(self.frame.is_some()),
            frame.pc,
            frame.lr,
            frame.xpsr,
            self.sp,
            self.cfsr,
            self.hfsr,
            self.mmfar,
            self.bfar,
        ]
    }

    /// The record [`to_words`](Self::to_words) kept, or `None` when the words hold none: no
    /// magic word, or a frame flag other than 0 or 1.
    pub fn from_words(words: &[u32; FAULT_RECORD_WORDS]) -> Option<Self> {
        if words[0] != FAULT_MAGIC {
            return None;
        }
        let frame = match words[1] {
            0 => None,
            1 => Some(FaultFrame {
                pc: words[2],
                lr: words[3],
                xpsr: words[4],
            }),
            _ => return None,
        };
        Some(Self {
            frame,
            sp: words[5],
            cfsr: words[6],
            hfsr: words[7],
            mmfar: words[8],
            bfar: words[9],
        })
    }
}

/// What reset the flight controller, from the MCU's reset flags (the STM32's `RCC_RSR`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[non_exhaustive]
pub enum ResetCause {
    /// Power came on.
    PowerOn,
    /// The supply sagged below the brownout threshold.
    Brownout,
    /// The reset pin (a button, a debugger).
    Pin,
    /// The firmware asked for it: a reboot request, or a panic handler.
    Software,
    /// The independent watchdog: the firmware stopped feeding it.
    Watchdog,
    /// The window watchdog: fed too early or too late.
    WindowWatchdog,
    /// Entering a low-power mode reset it.
    LowPower,
    /// No flag the firmware knows.
    Unknown,
}

impl ResetCause {
    /// The cause the reset flags name. More than one flag is set after most resets, so the
    /// first that applies wins, in this order: [`PowerOn`](Self::PowerOn) and
    /// [`Brownout`](Self::Brownout), which set others beside them; [`Watchdog`](Self::Watchdog)
    /// and [`WindowWatchdog`](Self::WindowWatchdog) over [`Software`](Self::Software), since a
    /// software reset whose flags nothing cleared (a board that reset into its bootloader, whose
    /// watchdog then reset it) still shows it; [`LowPower`](Self::LowPower); and
    /// [`Pin`](Self::Pin) last, since every reset drives the reset pin and sets it.
    /// [`Unknown`](Self::Unknown) when none is set.
    ///
    /// # Examples
    ///
    /// ```
    /// use lapwing_link::diagnostics::{ResetCause, ResetFlags};
    ///
    /// // A software reset also pulls the reset pin.
    /// let flags = ResetFlags { software: true, pin: true, ..ResetFlags::default() };
    /// assert_eq!(ResetCause::from_flags(flags), ResetCause::Software);
    /// ```
    pub fn from_flags(flags: ResetFlags) -> Self {
        let causes = [
            (flags.power_on, Self::PowerOn),
            (flags.brownout, Self::Brownout),
            (flags.watchdog, Self::Watchdog),
            (flags.window_watchdog, Self::WindowWatchdog),
            (flags.software, Self::Software),
            (flags.low_power, Self::LowPower),
            (flags.pin, Self::Pin),
        ];
        causes
            .into_iter()
            .find_map(|(set, cause)| set.then_some(cause))
            .unwrap_or(Self::Unknown)
    }
}

/// The MCU's reset flags, each set by one kind of reset and kept until the firmware clears them
/// (the STM32's `RCC_RSR`, cleared by its `RMVF` bit): [`ResetCause::from_flags`] reads the
/// cause from them.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ResetFlags {
    /// Power came on (`PORRSTF`).
    pub power_on: bool,
    /// The supply sagged below the brownout threshold (`BORRSTF`).
    pub brownout: bool,
    /// The reset pin went low (`PINRSTF`).
    pub pin: bool,
    /// The firmware asked for a reset (`SFTRSTF`).
    pub software: bool,
    /// The independent watchdog ran out (`IWDG1RSTF`).
    pub watchdog: bool,
    /// The window watchdog (`WWDG1RSTF`).
    pub window_watchdog: bool,
    /// Entering a low-power mode reset it (`LPWRRSTF`).
    pub low_power: bool,
}
