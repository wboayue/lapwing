//! `board-check`: the board suite. Asks the flight controller for its health, crash record, raw
//! readings, params, and attitude, and checks each against a band from a datasheet, a spec sheet
//! in `docs/hardware/`, or a bench measurement; the firmware only answers. Guided steps prompt
//! the operator on stderr ("raise the right edge") and wait for the reading to follow; `--auto`
//! skips them, for a board left flat and still on the bench. `--pose` runs one guided step
//! alone, so an agent can tell whoever holds the board what to do, then run that step.
//!
//! The checks:
//!
//! - **alive**: the firmware is the commit checked out, the protocol matches, the flight loop runs
//!   at its rate with no overruns, the last reset was no panic or fault, and every sensor the
//!   board is built with is healthy;
//! - **link**: no frame failed to decode; with `--serial`, a frame larger than one 64-byte USB
//!   packet reaches the board and decodes, and the port closed and opened again finds the board
//!   still up (no reboot);
//! - **IMU**, **barometer**, **magnetometer**: each task's rate and its bus's errors, then at rest
//!   gravity's magnitude, the gyro's bias, the barometer's height and noise, and the calibrated
//!   field's strength;
//! - **GNSS**, whenever a receiver answers: its rate, and with a 3D fix its satellites and
//!   accuracy (`--gnss`, outdoors: a receiver and a 3D fix required);
//! - **estimator**: trusted for tilt, heading, and height with nothing blocking an arm; guided,
//!   level at rest, the right edge raised reads negative roll and the nose raised positive pitch
//!   (each matching the accelerometer's tilt), and a quarter turn clockwise moves the heading
//!   90°;
//! - RC, ESC output, and battery voltage wait on their drivers (#134, #135, #137).

use std::time::Duration;

use lapwing_link::PROTOCOL_VERSION;
use lapwing_link::diagnostics::{
    BusHealth, CrashReport, DiagnosticsReply, DiagnosticsRequest, HealthReport, RawSensors,
    TaskHealth, TaskId,
};
use lapwing_link::lapwing::estimation::mount::MountConfig;
use lapwing_link::lapwing::nalgebra::UnitQuaternion;
use lapwing_link::lapwing::params::ParamTable;
use lapwing_link::lapwing::{Vec3, euler_angles};
use lapwing_tools::mag_fit::{MAX_FIELD_UT, MIN_FIELD_UT};
use serde_json::{Value, json};

use super::{AskError, unhealthy_sensors};

#[cfg(test)]
mod tests;

/// What to check beyond the readings themselves.
#[derive(Debug, Clone)]
pub(crate) struct Options {
    /// Skip the guided steps: the board sits flat and still.
    pub(crate) auto: bool,
    /// The commit the firmware should carry (its first 10 hex digits); `None` skips the check.
    pub(crate) commit: Option<String>,
    /// A GNSS receiver must be attached and have a fix.
    pub(crate) gnss: bool,
    /// Run this one guided step and nothing else.
    pub(crate) pose: Option<PoseStep>,
    /// How long the operator gets to reach each pose, and the board to hold still at rest.
    pub(crate) pose_timeout: Duration,
}

/// A guided step run alone (`--pose`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, clap::ValueEnum)]
pub(crate) enum PoseStep {
    /// The board flat and still: the estimate level.
    Flat,
    /// The right edge raised: negative roll, matching the accelerometer.
    RightEdgeUp,
    /// The nose raised: positive pitch, matching the accelerometer.
    NoseUp,
    /// Flat, then a quarter turn clockwise: the heading moves 90°.
    Turn,
}

/// A check's outcome.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Verdict {
    /// Within its band.
    Pass,
    /// Outside its band, or not measured when it had to be.
    Fail,
    /// Not run: guided under `--auto`, a link check through the pilot, no receiver.
    Skip,
    /// Its driver hasn't landed; the source names the issue.
    Waits,
}

/// One check: what it measured against what it needs, and where the band comes from.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Row {
    pub(crate) check: String,
    pub(crate) verdict: Verdict,
    pub(crate) value: String,
    pub(crate) band: String,
    pub(crate) source: &'static str,
}

impl Verdict {
    /// Its name in the table and the JSON.
    fn name(self) -> &'static str {
        match self {
            Verdict::Pass => "pass",
            Verdict::Fail => "fail",
            Verdict::Skip => "skip",
            Verdict::Waits => "waits",
        }
    }
}

impl Row {
    /// The row as JSON: `check`, `verdict` (`pass`, `fail`, `skip`, `waits`), `value`, `band`,
    /// `source`.
    pub(crate) fn json(&self) -> Value {
        json!({
            "check": self.check,
            "verdict": self.verdict.name(),
            "value": self.value,
            "band": self.band,
            "source": self.source,
        })
    }

    fn new(
        check: impl Into<String>,
        pass: bool,
        value: impl Into<String>,
        band: impl Into<String>,
        source: &'static str,
    ) -> Self {
        Self {
            check: check.into(),
            verdict: if pass { Verdict::Pass } else { Verdict::Fail },
            value: value.into(),
            band: band.into(),
            source,
        }
    }

    fn skip(check: impl Into<String>, why: impl Into<String>) -> Self {
        Self {
            check: check.into(),
            verdict: Verdict::Skip,
            value: why.into(),
            band: String::new(),
            source: "",
        }
    }
}

/// How the vehicle is turned, in degrees: roll right side down positive, pitch nose up, heading
/// clockwise from north in [0, 360).
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Attitude {
    pub(crate) roll_deg: f32,
    pub(crate) pitch_deg: f32,
    pub(crate) heading_deg: f32,
}

impl Attitude {
    /// `attitude` (north-east-down to the body's forward, right, down) in degrees; `None`
    /// unless every angle is finite.
    pub(crate) fn from_quaternion(attitude: &UnitQuaternion<f32>) -> Option<Self> {
        let (roll_rad, pitch_rad, yaw_rad) = euler_angles(attitude);
        [roll_rad, pitch_rad, yaw_rad]
            .iter()
            .all(|a| a.is_finite())
            .then(|| Self {
                roll_deg: roll_rad.to_degrees(),
                pitch_deg: pitch_rad.to_degrees(),
                heading_deg: compass_deg(yaw_rad.to_degrees()),
            })
    }
}

/// `heading_deg` in [0, 360): `rem_euclid` rounds a heading just west of north to 360.0, so
/// that folds to 0.
fn compass_deg(heading_deg: f32) -> f32 {
    let wrapped_deg = heading_deg.rem_euclid(360.0);
    if wrapped_deg >= 360.0 {
        0.0
    } else {
        wrapped_deg
    }
}

/// The board, and the operator beside it.
pub(crate) trait Bench {
    /// Sends `request` and waits for its reply.
    fn ask(&mut self, request: DiagnosticsRequest) -> Result<DiagnosticsReply, AskError>;
    /// The flight controller's latest attitude; `None` while it isn't finite.
    fn attitude(&mut self) -> Result<Option<Attitude>, AskError>;
    /// The values of `names`; `None` when the flight controller lacks one.
    fn params(&mut self, names: &[&'static str]) -> Result<Option<Vec<f32>>, AskError>;
    /// Sends a frame larger than one USB packet that the board decodes and drops, and returns
    /// its length; `None` where frames can't be sent (through the pilot).
    fn send_large_frame(&mut self) -> Option<Result<usize, AskError>>;
    /// Closes the link and opens it again; `None` where it can't (through the pilot).
    fn reconnect(&mut self) -> Option<Result<(), AskError>>;
    /// Tells the operator what to do next.
    fn prompt(&mut self, text: &str);
    /// Waits `duration`.
    fn pause(&mut self, duration: Duration);
}

/// Runs every check in order. `Err` when the flight controller stops answering.
pub(crate) fn run(bench: &mut dyn Bench, options: &Options) -> Result<Vec<Row>, AskError> {
    let timeout = options.pose_timeout;
    let mut rows = Vec::new();
    let report = health(bench)?;
    if let Some(step) = options.pose {
        run_pose(bench, step, timeout, &mut rows)?;
        return Ok(rows);
    }
    let crash = crash(bench)?;
    alive_rows(
        &report,
        crash.as_ref(),
        options.commit.as_deref(),
        &mut rows,
    );
    link_rows(bench, &report, &mut rows)?;

    if options.auto {
        rows.push(Row::skip(LEVEL.check, "--auto"));
    } else {
        bench.prompt(LEVEL.prompt);
        rows.push(hold(bench, &LEVEL, timeout)?.0);
    }
    let rest = sample_at_rest(bench, timeout)?;
    let calibration = mag_calibration(bench)?;
    let report = health(bench)?;
    imu_rows(&report, &rest, &mut rows);
    baro_rows(&report, &rest, &mut rows);
    mag_rows(&report, &rest, calibration.as_ref(), &mut rows);
    gnss_rows(&report, &rest.last, options.gnss, &mut rows);
    estimator_rows(bench, &mut rows)?;

    if options.auto {
        for check in [
            RIGHT_EDGE_UP.pose.check,
            RIGHT_EDGE_UP.check,
            NOSE_UP.pose.check,
            NOSE_UP.check,
            QUARTER_TURN_CHECK,
        ] {
            rows.push(Row::skip(check, "--auto"));
        }
    } else {
        for step in [PoseStep::RightEdgeUp, PoseStep::NoseUp, PoseStep::Turn] {
            run_pose(bench, step, timeout, &mut rows)?;
        }
    }

    for (check, source) in WAITING {
        rows.push(Row {
            check: check.to_owned(),
            verdict: Verdict::Waits,
            value: "its driver hasn't landed".to_owned(),
            band: String::new(),
            source,
        });
    }
    Ok(rows)
}

/// One guided step's rows, the operator given `timeout` to reach each pose.
fn run_pose(
    bench: &mut dyn Bench,
    step: PoseStep,
    timeout: Duration,
    rows: &mut Vec<Row>,
) -> Result<(), AskError> {
    match step {
        PoseStep::Flat => {
            bench.prompt(LEVEL.prompt);
            rows.push(hold(bench, &LEVEL, timeout)?.0);
        }
        PoseStep::RightEdgeUp => tilt_rows(bench, &RIGHT_EDGE_UP, timeout, rows)?,
        PoseStep::NoseUp => tilt_rows(bench, &NOSE_UP, timeout, rows)?,
        PoseStep::Turn => rows.push(quarter_turn(bench, timeout)?),
    }
    Ok(())
}

/// The checks that wait on their drivers, and the issue each waits on.
const WAITING: [(&str, &str); 3] = [
    ("RC link and channel mapping", "#134"),
    ("ESC output, props off", "#135"),
    ("battery voltage", "#137"),
];

/// Whether `rows` pass: none failed (skipped and waiting rows don't fail the suite).
pub(crate) fn passed(rows: &[Row]) -> bool {
    rows.iter().all(|row| row.verdict != Verdict::Fail)
}

fn health(bench: &mut dyn Bench) -> Result<HealthReport, AskError> {
    match bench.ask(DiagnosticsRequest::Health)? {
        DiagnosticsReply::Health(report) => Ok(report),
        other => Err(unexpected(&other)),
    }
}

fn crash(bench: &mut dyn Bench) -> Result<Option<CrashReport>, AskError> {
    match bench.ask(DiagnosticsRequest::CrashReport)? {
        DiagnosticsReply::CrashReport(crash) => Ok(crash),
        other => Err(unexpected(&other)),
    }
}

fn raw(bench: &mut dyn Bench) -> Result<RawSensors, AskError> {
    match bench.ask(DiagnosticsRequest::RawSensors)? {
        DiagnosticsReply::RawSensors(raw) => Ok(raw),
        other => Err(unexpected(&other)),
    }
}

fn unexpected(reply: &DiagnosticsReply) -> AskError {
    AskError::BadResponse(format!("an answer of the wrong kind: {reply:?}"))
}

// --- alive ------------------------------------------------------------------------------------

/// How far the flight loop's measured rate may stray from its target: the blue LED's band
/// (ark-fpv README, LEDs), which the IMU's clock, 0.6% fast on the bench (#130), stays inside.
const LOOP_RATE_TOLERANCE: f32 = 0.02;

fn alive_rows(
    report: &HealthReport,
    crash: Option<&CrashReport>,
    commit: Option<&str>,
    rows: &mut Vec<Row>,
) {
    let version = report.firmware_version.as_str();
    rows.push(match commit {
        Some(commit) => Row::new(
            "firmware is the commit checked out",
            version.split('-').next() == Some(commit),
            version,
            commit,
            "ark-fpv README, bench check 2",
        ),
        None => Row::skip("firmware is the commit checked out", "no git commit"),
    });
    rows.push(Row::new(
        "protocol version",
        report.protocol_version == PROTOCOL_VERSION,
        report.protocol_version.to_string(),
        PROTOCOL_VERSION.to_string(),
        "lapwing-link PROTOCOL_VERSION",
    ));
    rows.push(rate_row(
        report,
        TaskId::FlightLoop,
        "flight loop rate",
        LOOP_RATE_TOLERANCE,
        "ark-fpv README, LEDs (blue)",
    ));
    let overruns = task(report, TaskId::FlightLoop).map(|t| t.overruns);
    rows.push(Row::new(
        "flight loop overruns",
        overruns == Some(0),
        overruns.map_or("no flight loop".to_owned(), |n| n.to_string()),
        "0",
        "ark-fpv README, bench check 2",
    ));
    let (clean, value) = match crash {
        Some(crash) => (
            crash.panic.is_none() && crash.fault.is_none(),
            format!(
                "{:?}{}{}",
                crash.reset_cause,
                if crash.panic.is_some() {
                    ", a panic"
                } else {
                    ""
                },
                if crash.fault.is_some() {
                    ", a fault"
                } else {
                    ""
                }
            ),
        ),
        None => (true, "no record kept".to_owned()),
    };
    rows.push(Row::new(
        "last reset: no panic or fault",
        clean,
        value,
        "no panic, no fault",
        "ark-fpv README, bench check 9",
    ));
    let unhealthy = unhealthy_sensors(report);
    rows.push(Row::new(
        "sensors healthy",
        unhealthy.is_empty(),
        if unhealthy.is_empty() {
            "all".to_owned()
        } else {
            format!("unhealthy: {}", unhealthy.join(", "))
        },
        "every sensor the board is built with",
        "ark-fpv README, bench check 2",
    ));
}

fn task(report: &HealthReport, id: TaskId) -> Option<&TaskHealth> {
    report.tasks.iter().find(|t| t.task == id)
}

fn bus(report: &HealthReport, id: lapwing_link::diagnostics::BusId) -> Option<&BusHealth> {
    report.buses.iter().find(|b| b.bus == id)
}

/// `id`'s measured rate within `tolerance` (a fraction) of its target.
fn rate_row(
    report: &HealthReport,
    id: TaskId,
    check: &str,
    tolerance: f32,
    source: &'static str,
) -> Row {
    let Some(t) = task(report, id) else {
        return Row::new(check, false, "no such task", "", source);
    };
    let target_hz = f32::from(t.target_rate_hz);
    let band = format!("{target_hz:.0} Hz ± {:.0}%", tolerance * 100.0);
    let within = (t.rate_hz - target_hz).abs() <= target_hz * tolerance;
    Row::new(check, within, format!("{:.1} Hz", t.rate_hz), band, source)
}

/// `id`'s transfers since boot, none failed.
fn bus_row(report: &HealthReport, id: lapwing_link::diagnostics::BusId, check: &str) -> Row {
    let source = "ark-fpv README, bench check 2";
    match bus(report, id) {
        Some(b) => Row::new(
            check,
            b.errors == 0 && b.transactions > 0,
            format!("{} errors in {} transfers", b.errors, b.transactions),
            "transfers, 0 errors",
            source,
        ),
        None => Row::new(check, false, "no such bus", "", source),
    }
}

// --- link -------------------------------------------------------------------------------------

/// How long the board gets to count a frame it was sent before it's asked: a link poll comes
/// between every 4 ms tick, so this is many polls.
const FRAME_SETTLE: Duration = Duration::from_millis(200);

fn link_rows(
    bench: &mut dyn Bench,
    report: &HealthReport,
    rows: &mut Vec<Row>,
) -> Result<(), AskError> {
    let source = "#155";
    rows.push(Row::new(
        "link: frames decode",
        report.link.decode_errors == 0,
        format!(
            "{} of {} failed",
            report.link.decode_errors, report.link.frames_in
        ),
        "0 failed",
        source,
    ));

    let check = "link: a frame over 64 B decodes";
    match bench.send_large_frame() {
        None => rows.push(Row::skip(check, "--serial only")),
        Some(sent) => {
            let len = sent?;
            bench.pause(FRAME_SETTLE);
            let after = health(bench)?;
            // The board decodes the frame and drops it (nothing outside hardware in the loop
            // consumes it): one more drop, no more decode errors.
            let decoded = after.link.dropped_in > report.link.dropped_in
                && after.link.decode_errors == report.link.decode_errors;
            rows.push(Row::new(
                check,
                decoded && len > USB_PACKET_BYTES,
                format!(
                    "{len} B: dropped {} → {}, decode errors {} → {}",
                    report.link.dropped_in,
                    after.link.dropped_in,
                    report.link.decode_errors,
                    after.link.decode_errors
                ),
                format!("> {USB_PACKET_BYTES} B, decoded and dropped"),
                source,
            ));
        }
    }

    let check = "link: reconnects with no reboot";
    match bench.reconnect() {
        None => rows.push(Row::skip(check, "--serial only")),
        Some(reconnected) => {
            reconnected?;
            let before_ms = health(bench)?.uptime_ms;
            rows.push(Row::new(
                check,
                before_ms > report.uptime_ms,
                format!("uptime {} ms → {before_ms} ms", report.uptime_ms),
                "uptime grows",
                source,
            ));
        }
    }
    Ok(())
}

/// A full-speed USB bulk packet, the most one transfer carries.
pub(crate) const USB_PACKET_BYTES: usize = 64;

// --- at rest ----------------------------------------------------------------------------------

/// The raw readings over [`REST_SAMPLES`] polls, a second, with the board still.
#[derive(Debug, Clone, Default)]
pub(crate) struct Rest {
    /// Whether the gyro held still over the polls ([`is_still`]); the board never did when
    /// false, and the readings are the last attempt's.
    pub(crate) still: bool,
    pub(crate) specific_force_mps2: Vec<Vec3>,
    pub(crate) gyro_radps: Vec<Vec3>,
    pub(crate) baro_altitude_m: Vec<f32>,
    pub(crate) mag_ut: Vec<Vec3>,
    /// The last poll's readings, for the GNSS solution.
    pub(crate) last: RawSensors,
}

/// Polls of the raw readings at rest.
const REST_SAMPLES: usize = 25;
/// Between them: 25 polls over a second, half the barometer's and magnetometer's 50 Hz.
const REST_POLL: Duration = Duration::from_millis(40);

/// The most the gyro's readings may spread, per axis, for the board to count as still, in °/s:
/// a hand on the board moves it by several °/s, and a board left on the bench reads a σ of
/// 0.07 to 0.08 °/s over 20 polls (ARK FPV, #820), so 0.5 leaves it six times its noise and
/// stays under the bias band.
const STILL_MAX_SPREAD_DEGPS: f32 = 0.5;

/// Samples the raw readings until the board holds still over a whole sample, for up to
/// `timeout`: an operator's hand still on the board reads as gyro bias.
fn sample_at_rest(bench: &mut dyn Bench, timeout: Duration) -> Result<Rest, AskError> {
    let sample_time = REST_POLL * REST_SAMPLES as u32;
    let attempts = (timeout.as_millis() / sample_time.as_millis()).max(1);
    let mut rest = Rest::default();
    for attempt in 0..attempts {
        if attempt == 1 {
            bench.prompt("hold still: hands off the board");
        }
        rest = sample_once(bench)?;
        if rest.still {
            break;
        }
    }
    Ok(rest)
}

fn sample_once(bench: &mut dyn Bench) -> Result<Rest, AskError> {
    let mut rest = Rest::default();
    for _ in 0..REST_SAMPLES {
        let raw = raw(bench)?;
        rest.specific_force_mps2.extend(raw.specific_force_mps2);
        rest.gyro_radps.extend(raw.gyro_radps);
        rest.baro_altitude_m.extend(raw.baro_altitude_m);
        rest.mag_ut.extend(raw.mag_ut);
        rest.last = raw;
        bench.pause(REST_POLL);
    }
    rest.still = is_still(&rest.gyro_radps);
    Ok(rest)
}

/// Whether gyro readings, in rad/s, spread no more than [`STILL_MAX_SPREAD_DEGPS`] (σ) on every
/// axis. No readings, or one not finite, count as still: waiting can't mend them, and the bias
/// row fails them.
pub(crate) fn is_still(gyro_radps: &[Vec3]) -> bool {
    let finite = gyro_radps
        .iter()
        .all(|rate| rate.iter().all(|a| a.is_finite()));
    let Some(mean_radps) = mean(gyro_radps).filter(|_| finite) else {
        return true;
    };
    let count = gyro_radps.len() as f32;
    (0..3).all(|axis| {
        let variance = gyro_radps
            .iter()
            .map(|rate| (rate[axis] - mean_radps[axis]).powi(2))
            .sum::<f32>()
            / count;
        variance.sqrt().to_degrees() <= STILL_MAX_SPREAD_DEGPS
    })
}

fn mean(vectors: &[Vec3]) -> Option<Vec3> {
    (!vectors.is_empty()).then(|| vectors.iter().sum::<Vec3>() / vectors.len() as f32)
}

/// The rate band for the sensor tasks: wider than the loop's, since each task's rate is
/// counted over the host's window, which a 50 Hz task straddles by a reading.
const SENSOR_RATE_TOLERANCE: f32 = 0.05;

/// Standard gravity, in m/s².
const STANDARD_GRAVITY_MPS2: f32 = 9.806_65;
/// How far the accelerometer's magnitude at rest may stray from [`STANDARD_GRAVITY_MPS2`]:
/// its sensitivity spread (±0.5%, 0.05 m/s²) plus its zero-g spread along the axis gravity
/// loads (±20 mg, 0.20 m/s²), plus local gravity's spread from 9.78 to 9.83 m/s² (0.03). The
/// datasheet gives those as typical figures from characterization, with no production limit
/// (IIM-42653 datasheet DS-000529, accelerometer specifications).
const GRAVITY_TOLERANCE_MPS2: f32 = 0.28;
/// The gyro's largest bias at rest, per axis, in °/s: its typical board-level zero-rate output
/// at 25 °C (±0.5 °/s) plus its typical drift (±0.04 °/s per °C) over a 20 °C allowance for a
/// board warmer than 25 °C, 0.8 (IIM-42653 datasheet DS-000529, gyroscope specifications; the
/// datasheet sets no production limit). The suite doesn't read the IMU's temperature, so the
/// allowance is an assumption; the bench board read up to 0.82 °/s (#820).
const GYRO_BIAS_MAX_DEGPS: f32 = 1.3;

fn imu_rows(report: &HealthReport, rest: &Rest, rows: &mut Vec<Row>) {
    use lapwing_link::diagnostics::BusId;
    rows.push(rate_row(
        report,
        TaskId::Imu,
        "IMU rate",
        LOOP_RATE_TOLERANCE,
        "ark-fpv README, LEDs (blue); docs/hardware/iim-42653.md",
    ));
    rows.push(bus_row(report, BusId::Spi(1), "IMU bus SPI1"));
    let source = "IIM-42653 datasheet DS-000529";
    rows.push(match mean(&rest.specific_force_mps2) {
        Some(force) => Row::new(
            "IMU: gravity at rest",
            (force.norm() - STANDARD_GRAVITY_MPS2).abs() <= GRAVITY_TOLERANCE_MPS2,
            format!("{:.3} m/s²", force.norm()),
            format!("{STANDARD_GRAVITY_MPS2:.2} ± {GRAVITY_TOLERANCE_MPS2} m/s²"),
            source,
        ),
        None => Row::new("IMU: gravity at rest", false, "no reading", "", source),
    });
    rows.push(match mean(&rest.gyro_radps) {
        Some(_) if !rest.still => Row::new(
            "IMU: gyro bias at rest",
            false,
            "the board never held still",
            format!("each axis within ± {GYRO_BIAS_MAX_DEGPS} °/s"),
            source,
        ),
        Some(rate) => {
            let bias_degps = rate.map(f32::to_degrees);
            Row::new(
                "IMU: gyro bias at rest",
                // Each axis compared on its own: a NaN axis fails, as a max would skip it.
                bias_degps
                    .iter()
                    .all(|axis| axis.abs() <= GYRO_BIAS_MAX_DEGPS),
                format!(
                    "{:.2}, {:.2}, {:.2} °/s",
                    bias_degps.x, bias_degps.y, bias_degps.z
                ),
                format!("each axis within ± {GYRO_BIAS_MAX_DEGPS} °/s"),
                source,
            )
        }
        None => Row::new("IMU: gyro bias at rest", false, "no reading", "", source),
    });
}

/// The barometer's height above boot at rest: the bench check's band.
const BARO_REST_MAX_M: f32 = 0.5;
/// The barometer's noise at rest, as a standard deviation over [`REST_SAMPLES`] readings. Four
/// runs on the bench read σ 0.096 to 0.157 m (#820), matching the spec sheet's about ±0.25 m
/// between readings (docs/hardware/bmp3xx.md, Observed); 0.25 leaves 1.6 times the worst.
const BARO_NOISE_MAX_M: f32 = 0.25;

fn baro_rows(report: &HealthReport, rest: &Rest, rows: &mut Vec<Row>) {
    use lapwing_link::diagnostics::BusId;
    rows.push(rate_row(
        report,
        TaskId::Baro,
        "barometer rate",
        SENSOR_RATE_TOLERANCE,
        "ark-fpv README, bench check 2",
    ));
    rows.push(bus_row(report, BusId::I2c(2), "barometer bus I2C2"));
    let heights = &rest.baro_altitude_m;
    if heights.is_empty() {
        let source = "ark-fpv README, bench check 4";
        rows.push(Row::new(
            "barometer: height at rest",
            false,
            "no reading",
            "",
            source,
        ));
        return;
    }
    let mean_m = heights.iter().sum::<f32>() / heights.len() as f32;
    let variance_m2 =
        heights.iter().map(|h| (h - mean_m).powi(2)).sum::<f32>() / heights.len() as f32;
    let noise_m = variance_m2.sqrt();
    rows.push(Row::new(
        "barometer: height at rest",
        mean_m.abs() <= BARO_REST_MAX_M,
        format!("{mean_m:.2} m above boot"),
        format!("within ± {BARO_REST_MAX_M} m"),
        "ark-fpv README, bench check 4",
    ));
    rows.push(Row::new(
        "barometer: noise at rest",
        noise_m <= BARO_NOISE_MAX_M,
        format!("σ {noise_m:.3} m over {} readings", heights.len()),
        format!("σ ≤ {BARO_NOISE_MAX_M} m"),
        "docs/hardware/bmp3xx.md, Observed",
    ));
}

/// The `MAG_` params' names, in [`MountConfig::PARAMS`]' order.
fn mag_param_names() -> Vec<&'static str> {
    MountConfig::PARAMS
        .iter()
        .map(|param| param.name())
        .filter(|name| name.starts_with("MAG_"))
        .collect()
}

/// The board's magnetometer calibration from its `MAG_` params; `None` when it has none.
fn mag_calibration(bench: &mut dyn Bench) -> Result<Option<MountConfig>, AskError> {
    let names = mag_param_names();
    let Some(values) = bench.params(&names)? else {
        return Ok(None);
    };
    let mut config = MountConfig::default();
    let mag = MountConfig::PARAMS
        .iter()
        .filter(|param| param.name().starts_with("MAG_"));
    for (param, value) in mag.zip(values) {
        param.set(&mut config, value);
    }
    Ok(Some(config))
}

fn mag_rows(
    report: &HealthReport,
    rest: &Rest,
    calibration: Option<&MountConfig>,
    rows: &mut Vec<Row>,
) {
    use lapwing_link::diagnostics::BusId;
    rows.push(rate_row(
        report,
        TaskId::Mag,
        "magnetometer rate",
        SENSOR_RATE_TOLERANCE,
        "ark-fpv README, bench check 2",
    ));
    rows.push(bus_row(report, BusId::I2c(4), "magnetometer bus I2C4"));
    let check = "magnetometer: field strength";
    let source = "PX4's bounds, as mag-cal checks (lapwing_tools::mag_fit)";
    let Some(calibration) = calibration else {
        rows.push(Row::skip(check, "no MAG_ params"));
        return;
    };
    let Some(raw_ut) = mean(&rest.mag_ut) else {
        rows.push(Row::new(check, false, "no reading", "", source));
        return;
    };
    let field_ut = calibration.mag_calibration.apply(&raw_ut).norm();
    rows.push(Row::new(
        check,
        (MIN_FIELD_UT as f32..=MAX_FIELD_UT as f32).contains(&field_ut),
        format!("{field_ut:.1} µT, calibrated"),
        format!("{MIN_FIELD_UT:.0} to {MAX_FIELD_UT:.0} µT"),
        source,
    ));
}

/// Satellites a fix needs under open sky, and the horizontal accuracy it reports: the bench
/// check's bands, which an ARK SAM GPS met within a minute (docs/hardware/ark-sam-gps.md).
const GNSS_MIN_SATELLITES: u8 = 8;
const GNSS_MAX_HORIZONTAL_ACCURACY_M: f32 = 3.0;

fn gnss_rows(report: &HealthReport, last: &RawSensors, required: bool, rows: &mut Vec<Row>) {
    use lapwing_link::lapwing::estimation::GnssFix;
    let check = "GNSS: fix";
    let source = "ark-fpv README, bench check 7";
    // Judged whenever the receiver answers: the ARK FPV isn't built with one (`enabled`), but
    // flies on it when one is plugged in.
    let Some(gnss) = last.gnss else {
        rows.push(if required {
            Row::new(check, false, "no receiver", "a 3D fix", source)
        } else {
            Row::skip(check, "no receiver (--gnss requires one)")
        });
        return;
    };
    rows.push(rate_row(
        report,
        TaskId::Gnss,
        "GNSS rate",
        SENSOR_RATE_TOLERANCE,
        source,
    ));
    // A receiver indoors answers with no 3D fix: only `--gnss` (outdoors) asks for one.
    if gnss.fix != GnssFix::Fix3d && !required {
        rows.push(Row::skip(
            check,
            format!("{:?}: no 3D fix (--gnss requires one)", gnss.fix),
        ));
        return;
    }
    rows.push(Row::new(
        check,
        gnss.fix == GnssFix::Fix3d
            && gnss.satellites >= GNSS_MIN_SATELLITES
            && gnss.horizontal_accuracy_m < GNSS_MAX_HORIZONTAL_ACCURACY_M,
        format!(
            "{:?}, {} sats, ± {:.1} m",
            gnss.fix, gnss.satellites, gnss.horizontal_accuracy_m
        ),
        format!(
            "3D, ≥ {GNSS_MIN_SATELLITES} sats, < {GNSS_MAX_HORIZONTAL_ACCURACY_M} m horizontal"
        ),
        source,
    ));
}

// --- estimator --------------------------------------------------------------------------------

/// How long the estimate gets to trust tilt, heading, and height at rest: heading clears about
/// 10 s after the board is set down (ark-fpv README, bench check 8); three times that.
const ESTIMATOR_WAIT: Duration = Duration::from_secs(30);
/// Between health polls while waiting.
const ESTIMATOR_POLL: Duration = Duration::from_millis(500);

fn estimator_rows(bench: &mut dyn Bench, rows: &mut Vec<Row>) -> Result<(), AskError> {
    let polls = ESTIMATOR_WAIT.as_millis() / ESTIMATOR_POLL.as_millis();
    let mut report = health(bench)?;
    for _ in 0..polls {
        if trusted(&report) && report.arm_blockers.is_empty() {
            break;
        }
        bench.pause(ESTIMATOR_POLL);
        report = health(bench)?;
    }
    let e = &report.estimator;
    let source = "ark-fpv README, bench check 8";
    rows.push(Row::new(
        "estimate trusted at rest",
        trusted(&report),
        format!(
            "tilt {}, heading {}, vertical {}",
            e.tilt, e.heading, e.vertical
        ),
        format!("all, within {} s", ESTIMATOR_WAIT.as_secs()),
        source,
    ));
    let blockers: Vec<String> = report
        .arm_blockers
        .iter()
        .map(|b| format!("{b:?}"))
        .collect();
    rows.push(Row::new(
        "arm blockers at rest",
        blockers.is_empty(),
        if blockers.is_empty() {
            "none".to_owned()
        } else {
            blockers.join(", ")
        },
        "none",
        source,
    ));
    Ok(())
}

fn trusted(report: &HealthReport) -> bool {
    let e = &report.estimator;
    e.tilt && e.heading && e.vertical
}

// --- guided -----------------------------------------------------------------------------------

/// How long a pose must hold before it counts: a board swung through it doesn't.
pub(crate) const STEADY: Duration = Duration::from_secs(1);
/// Between attitude polls.
const GUIDED_POLL: Duration = Duration::from_millis(100);

/// A pose the operator holds the board in, and whether an attitude reads it.
struct Pose {
    check: &'static str,
    prompt: &'static str,
    band: &'static str,
    source: &'static str,
    holds: fn(&Attitude) -> bool,
}

/// Level within the bench check's 2°.
const LEVEL_MAX_DEG: f32 = 2.0;
/// The least tilt a guided tilt must read. Asked for about 30°, a hand held 20.7° to 28.6° on
/// the bench (ARK FPV, #820), so 15° passes a short tilt with 5° to spare while staying clear
/// of [`CROSS_AXIS_MAX_DEG`]: a tilt about the wrong axis can't pass as this one.
const TILT_MIN_DEG: f32 = 15.0;
/// The most a guided tilt may read about the other axis: a hand's tilt isn't pure. The bench
/// read at most 0.9° (#820); 10° allows a careless hand and still fails a board rotated in
/// config, which moves the whole tilt to the other axis.
const CROSS_AXIS_MAX_DEG: f32 = 10.0;
/// How far the estimate's tilt may stray from the accelerometer's at a held pose. The bench
/// read them within 0.6° of each other (#820); 5° allows the estimator's seconds-long blend of
/// the accelerometer while a hand wavers.
const ACCEL_AGREEMENT_MAX_DEG: f32 = 5.0;

const LEVEL: Pose = Pose {
    check: "estimate level at rest",
    prompt: "set the board flat and still",
    band: "roll and pitch within ± 2°",
    source: "ark-fpv README, bench check 3",
    holds: |a| a.roll_deg.abs() <= LEVEL_MAX_DEG && a.pitch_deg.abs() <= LEVEL_MAX_DEG,
};

/// A guided tilt: the pose, and the accelerometer's tilt it must match.
struct Tilt {
    pose: Pose,
    check: &'static str,
    /// The estimate's angle that the pose tilts, and the accelerometer's.
    estimate_deg: fn(&Attitude) -> f32,
    accel_deg: fn(&Vec3) -> f32,
}

const RIGHT_EDGE_UP: Tilt = Tilt {
    pose: Pose {
        check: "right edge up reads negative roll",
        prompt: "raise the board's right edge (the USB side) about 30° and hold it",
        band: "roll ≤ -15°, pitch within ± 10°",
        source: "ark-fpv README, bench check 3",
        holds: |a| a.roll_deg <= -TILT_MIN_DEG && a.pitch_deg.abs() <= CROSS_AXIS_MAX_DEG,
    },
    check: "right edge up: estimate matches the accelerometer",
    estimate_deg: |a| a.roll_deg,
    accel_deg: accel_roll_deg,
};

const NOSE_UP: Tilt = Tilt {
    pose: Pose {
        check: "nose up reads positive pitch",
        prompt: "raise the board's nose (its arrow) about 30° and hold it",
        band: "pitch ≥ 15°, roll within ± 10°",
        source: "ark-fpv README, bench check 3",
        holds: |a| a.pitch_deg >= TILT_MIN_DEG && a.roll_deg.abs() <= CROSS_AXIS_MAX_DEG,
    },
    check: "nose up: estimate matches the accelerometer",
    estimate_deg: |a| a.pitch_deg,
    accel_deg: accel_pitch_deg,
};

/// The roll the accelerometer reads, in degrees, right side down positive. At rest it feels
/// the ground's push, `-g` along down turned into the body: forward `g sin θ`, right
/// `-g sin φ cos θ`, down `-g cos φ cos θ`.
pub(crate) fn accel_roll_deg(specific_force_mps2: &Vec3) -> f32 {
    f32::atan2(-specific_force_mps2.y, -specific_force_mps2.z).to_degrees()
}

/// The pitch the accelerometer reads, in degrees, nose up positive (as [`accel_roll_deg`]).
pub(crate) fn accel_pitch_deg(specific_force_mps2: &Vec3) -> f32 {
    let f = specific_force_mps2;
    f32::atan2(f.x, f.y.hypot(f.z)).to_degrees()
}

/// Waits up to `timeout` for `pose` to hold for [`STEADY`], and returns its row and the
/// attitude it held at (the last one read when it didn't).
fn hold(
    bench: &mut dyn Bench,
    pose: &Pose,
    timeout: Duration,
) -> Result<(Row, Option<Attitude>), AskError> {
    let polls = timeout.as_millis() / GUIDED_POLL.as_millis();
    let steady_polls = STEADY.as_millis() / GUIDED_POLL.as_millis();
    let mut held = 0;
    let mut last = None;
    for _ in 0..polls {
        last = bench.attitude()?;
        held = match last {
            Some(attitude) if (pose.holds)(&attitude) => held + 1,
            _ => 0,
        };
        if held >= steady_polls {
            break;
        }
        bench.pause(GUIDED_POLL);
    }
    let value = last.map_or("no attitude".to_owned(), |a| {
        format!("roll {:.1}°, pitch {:.1}°", a.roll_deg, a.pitch_deg)
    });
    let row = Row::new(
        pose.check,
        held >= steady_polls,
        value,
        pose.band,
        pose.source,
    );
    Ok((row, last))
}

fn tilt_rows(
    bench: &mut dyn Bench,
    tilt: &Tilt,
    timeout: Duration,
    rows: &mut Vec<Row>,
) -> Result<(), AskError> {
    bench.prompt(tilt.pose.prompt);
    let (row, attitude) = hold(bench, &tilt.pose, timeout)?;
    let held = row.verdict == Verdict::Pass;
    rows.push(row);
    let force = raw(bench)?.specific_force_mps2;
    let source = "the estimate's tilt is the accelerometer's at rest";
    rows.push(match (held, attitude, force) {
        (true, Some(attitude), Some(force)) => {
            let estimate_deg = (tilt.estimate_deg)(&attitude);
            let accel_deg = (tilt.accel_deg)(&force);
            Row::new(
                tilt.check,
                (estimate_deg - accel_deg).abs() <= ACCEL_AGREEMENT_MAX_DEG,
                format!("estimate {estimate_deg:.1}°, accelerometer {accel_deg:.1}°"),
                format!("within ± {ACCEL_AGREEMENT_MAX_DEG}°"),
                source,
            )
        }
        (true, _, None) => Row::new(tilt.check, false, "no accelerometer", "", source),
        _ => Row::skip(tilt.check, "the pose wasn't held"),
    });
    Ok(())
}

const QUARTER_TURN_CHECK: &str = "heading follows a quarter turn";
/// A quarter turn's heading change within the bench check's 15° of a compass.
const QUARTER_TURN_DEG: f32 = 90.0;
const HEADING_TOLERANCE_DEG: f32 = 15.0;

fn quarter_turn(bench: &mut dyn Bench, timeout: Duration) -> Result<Row, AskError> {
    bench.prompt("set the board flat, away from steel and the laptop");
    let (level, start) = hold(bench, &LEVEL, timeout)?;
    let source = "ark-fpv README, bench check 5";
    let band = format!("+{QUARTER_TURN_DEG}° ± {HEADING_TOLERANCE_DEG}°");
    let (Verdict::Pass, Some(start)) = (level.verdict, start) else {
        return Ok(Row::new(
            QUARTER_TURN_CHECK,
            false,
            "never held level",
            band,
            source,
        ));
    };
    bench.prompt("keeping it flat, turn the board a quarter turn clockwise (seen from above)");
    // A `Pose` can't hold the start heading, so the turn is judged here.
    let polls = timeout.as_millis() / GUIDED_POLL.as_millis();
    let steady_polls = STEADY.as_millis() / GUIDED_POLL.as_millis();
    let mut held = 0;
    let mut turn_deg = f32::NAN;
    for _ in 0..polls {
        if let Some(now) = bench.attitude()? {
            turn_deg = heading_change_deg(start.heading_deg, now.heading_deg);
            let flat = now.roll_deg.abs() <= CROSS_AXIS_MAX_DEG
                && now.pitch_deg.abs() <= CROSS_AXIS_MAX_DEG;
            held = if flat && (turn_deg - QUARTER_TURN_DEG).abs() <= HEADING_TOLERANCE_DEG {
                held + 1
            } else {
                0
            };
        }
        if held >= steady_polls {
            break;
        }
        bench.pause(GUIDED_POLL);
    }
    Ok(Row::new(
        QUARTER_TURN_CHECK,
        held >= steady_polls,
        format!("{turn_deg:+.1}° from {:.0}°", start.heading_deg),
        band,
        source,
    ))
}

/// The heading change from `from_deg` to `to_deg`, clockwise positive, in (-180, 180].
pub(crate) fn heading_change_deg(from_deg: f32, to_deg: f32) -> f32 {
    let change = (to_deg - from_deg).rem_euclid(360.0);
    if change > 180.0 {
        change - 360.0
    } else {
        change
    }
}

// --- report -----------------------------------------------------------------------------------

/// `rows` as a markdown table, then the verdict.
pub(crate) fn table(rows: &[Row]) -> String {
    use std::fmt::Write as _;
    let mut out =
        String::from("| check | result | value | band | source |\n|---|---|---|---|---|\n");
    for row in rows {
        let verdict = match row.verdict {
            Verdict::Fail => "FAIL",
            other => other.name(),
        };
        let _ = writeln!(
            out,
            "| {} | {verdict} | {} | {} | {} |",
            row.check, row.value, row.band, row.source
        );
    }
    let failed: Vec<&str> = rows
        .iter()
        .filter(|row| row.verdict == Verdict::Fail)
        .map(|row| row.check.as_str())
        .collect();
    if failed.is_empty() {
        out.push_str("\nboard check passed");
    } else {
        let _ = write!(out, "\nboard check FAILED: {}", failed.join("; "));
    }
    out
}
