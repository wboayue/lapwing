//! Watchdog for a simulator run: tails the example's recorder CSV (`--record`) and SIGTERMs it
//! when a limit trips, printing why.
//!
//! Heights and distances are from the first recorded row. The limits, each off unless given:
//!
//! - `--floor-m`: plane flight (`mode` 1) below this height; never without a `mode` column, or
//!   in a copter's recording (`mode` 0).
//! - `--radius-m`: horizontally further than this from the start, on the true position
//!   (`true_north_m`, `true_east_m`) when the recording has it, else on `north_m`/`east_m` (the
//!   flown state, NaN on an estimate without a horizontal position).
//! - `--timeout-s`: this long since `watch_run` started.
//!
//! Disarming (an armed row, then a disarmed one: the landing) always stops the run, after
//! `--disarm-grace-s` for the example to log its summary. SIGTERM, never a kill, lets the
//! example hand control back to the simulator. After signaling, `watch_run` waits up to
//! `--exit-wait-s` for the example to exit, so its run summary (`<stem>.summary.json`) is on disk
//! when `watch_run` ends.
//!
//! It prints how the run ended, how long it ran, and its highest point (`--json`: one JSON
//! object), and exits with a status per ending, so a script or agent can tell a landing from a
//! limit without reading the line:
//!
//! | Status | `outcome` | Ending | Extra JSON fields |
//! |---|---|---|---|
//! | 0 | `disarmed` | landed (armed, then disarmed) | `distance_m` |
//! | 1 | `error` | couldn't watch (no CSV before the example exited, unreadable CSV, signal failed) | `error` |
//! | 3 | `floor` | plane flight under `--floor-m` | `height_m`, `floor_m` |
//! | 4 | `radius` | past `--radius-m` | `distance_m`, `radius_m` |
//! | 5 | `timeout` | past `--timeout-s` | `timeout_s` |
//! | 6 | `exited` | the example exited on its own: a scripted end or a crash, its log says which | |
//!
//! Rows the example recorded before exiting are read first, so a landing (or a limit) it recorded
//! reports as one, unsignaled; so does a landing whose example exits by itself in the grace.
//! Every ending but `error` also has `after_s` (since `watch_run` started), `max_height_m` (above
//! the first row), and `signaled` (whether `watch_run` sent the example SIGTERM). Status 2 is a
//! usage error. A value that isn't a number is `null`.
//!
//! ```text
//! RUST_LOG=info ./target/release/examples/<example> ... --record run.csv > run.log 2>&1 &
//! cargo run --release --bin watch_run -- --pid $! --csv run.csv --floor-m 100 --radius-m 9000 --timeout-s 1800 --json > run.watch
//! ```

use std::fs::File;
use std::io::{self, Read};
use std::path::PathBuf;
use std::process::{self, Command, Stdio};
use std::thread;
use std::time::{Duration, Instant};

use clap::Parser;
use thiserror::Error;

use lapwing_tools::recording::{Header, PLANE_MODE, RecordingError};
use lapwing_tools::report::json_number;

#[cfg(test)]
mod tests;

/// How often the example and its CSV are checked.
const POLL: Duration = Duration::from_millis(500);

/// Stop a simulator run on a floor, radius, timeout, or disarm.
#[derive(Parser)]
struct Args {
    /// The example's process id (`$!` after launching it in the background).
    #[arg(long)]
    pid: u32,
    /// The example's recorder CSV (its `--record` path); it may not exist yet.
    #[arg(long)]
    csv: PathBuf,
    #[command(flatten)]
    limits: Limits,
    /// Wait after disarming before stopping, in s, for the example's exit summary.
    #[arg(long, default_value_t = 2.0, value_parser = wait_s)]
    disarm_grace_s: f32,
    /// Wait after SIGTERM, at most this long in s, for the example to exit and write its run
    /// summary.
    #[arg(long, default_value_t = 5.0, value_parser = wait_s)]
    exit_wait_s: f32,
    /// Print the ending as one JSON object rather than a sentence.
    #[arg(long)]
    json: bool,
}

/// The longest wait `watch_run` takes, in s: an hour, far past any example's shutdown, and a
/// `Duration` for sure.
const MAX_WAIT_S: f32 = 3600.0;

/// Parses a wait in s, from 0 to [`MAX_WAIT_S`]: rejected at parse time, a NaN, infinite, or
/// huge wait can't panic converting to a `Duration` once the run is under way.
fn wait_s(arg: &str) -> Result<f32, String> {
    let wait_s: f32 = arg.trim().parse().map_err(|e| format!("{e}"))?;
    if !(0.0..=MAX_WAIT_S).contains(&wait_s) {
        return Err(format!("must be from 0 to {MAX_WAIT_S} s"));
    }
    Ok(wait_s)
}

/// The limits that stop a run, each off when `None`.
#[derive(Debug, Clone, Copy, Default, clap::Args)]
struct Limits {
    /// Lowest height in plane flight, in m above the first row.
    #[arg(long)]
    floor_m: Option<f32>,
    /// Furthest horizontal distance from the first row, in m, on the true position when recorded
    /// (`true_north_m`, `true_east_m`), else on `north_m`/`east_m`.
    #[arg(long)]
    radius_m: Option<f32>,
    /// Longest run, in s from `watch_run`'s start.
    #[arg(long)]
    timeout_s: Option<f32>,
}

/// Why a run was stopped.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Stop {
    Floor { height_m: f32, floor_m: f32 },
    Radius { distance_m: f32, radius_m: f32 },
    Timeout { timeout_s: f32 },
    Disarmed { distance_m: f32 },
}

impl std::fmt::Display for Stop {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Floor { height_m, floor_m } => {
                write!(f, "plane at {height_m:.1} m, under the {floor_m} m floor")
            }
            Self::Radius {
                distance_m,
                radius_m,
            } => write!(f, "{distance_m:.0} m from the start, past {radius_m} m"),
            Self::Timeout { timeout_s } => write!(f, "timeout {timeout_s} s"),
            Self::Disarmed { distance_m } => {
                write!(f, "disarmed {distance_m:.2} m from the start")
            }
        }
    }
}

impl Stop {
    /// The exit status for this stop (module docs).
    fn status(&self) -> i32 {
        match self {
            Self::Disarmed { .. } => 0,
            Self::Floor { .. } => 3,
            Self::Radius { .. } => 4,
            Self::Timeout { .. } => 5,
        }
    }

    /// The `outcome` name and this stop's own fields, for the JSON report.
    fn json_fields(&self) -> (&'static str, Vec<(&'static str, f32)>) {
        match *self {
            Self::Floor { height_m, floor_m } => {
                ("floor", vec![("height_m", height_m), ("floor_m", floor_m)])
            }
            Self::Radius {
                distance_m,
                radius_m,
            } => (
                "radius",
                vec![("distance_m", distance_m), ("radius_m", radius_m)],
            ),
            Self::Timeout { timeout_s } => ("timeout", vec![("timeout_s", timeout_s)]),
            Self::Disarmed { distance_m } => ("disarmed", vec![("distance_m", distance_m)]),
        }
    }
}

/// How a watched run ended, how long it ran, and its highest point.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Outcome {
    ending: Ending,
    /// Since `watch_run` started, in s.
    after_s: f32,
    /// Above the first recorded row, in m; 0 before any row.
    max_height_m: f32,
}

/// The way a watched run ended.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Ending {
    /// Stopped with SIGTERM.
    Stopped(Stop),
    /// The example exited on its own after recording a row that trips `Stop`, before `watch_run`
    /// could signal it: read only after it exited, or gone by the end of the disarm grace.
    /// Reported as that stop, unsignaled; a process found gone isn't waited for or signaled
    /// again (its pid may be reused).
    Recorded(Stop),
    /// The example exited on its own.
    Exited,
}

/// Exit status for an example that exited on its own: neither a landing nor a limit, since a
/// crash exits the same way.
const EXITED_STATUS: i32 = 6;
/// Exit status when the run couldn't be watched.
const ERROR_STATUS: i32 = 1;

/// Why a run couldn't be watched.
#[derive(Debug, Error)]
enum WatchError {
    #[error("{0}")]
    Io(#[from] io::Error),
    #[error(transparent)]
    Recording(#[from] RecordingError),
    #[error("the example exited before recording")]
    ExitedBeforeRecording,
    #[error("`kill` failed to signal pid {0}")]
    Signal(u32),
}

fn main() {
    let args = Args::parse();
    let result = watch(&args, POLL);
    let report = Report::new(&result);
    let line = if args.json {
        report.json
    } else {
        report.sentence
    };
    if result.is_err() && !args.json {
        eprintln!("{line}");
    } else {
        println!("{line}");
    }
    process::exit(report.status);
}

/// What `main` prints and exits with for a watch's result.
#[derive(Debug, PartialEq)]
struct Report {
    status: i32,
    sentence: String,
    json: String,
}

impl Report {
    fn new(result: &Result<Outcome, WatchError>) -> Self {
        let outcome = match result {
            Ok(outcome) => outcome,
            Err(error) => {
                return Self {
                    status: ERROR_STATUS,
                    sentence: format!("watch_run: {error}"),
                    json: serde_json::json!({"outcome": "error", "error": error.to_string()})
                        .to_string(),
                };
            }
        };
        let Outcome {
            ending,
            after_s,
            max_height_m,
        } = *outcome;
        let signaled = matches!(ending, Ending::Stopped(_));
        let (status, sentence, (name, mut fields)) = match ending {
            Ending::Stopped(stop) => (
                stop.status(),
                format!("watch_run: {stop}: SIGTERM"),
                stop.json_fields(),
            ),
            Ending::Recorded(stop) => (
                stop.status(),
                format!("watch_run: {stop} (the example had exited)"),
                stop.json_fields(),
            ),
            Ending::Exited => (
                EXITED_STATUS,
                format!(
                    "watch_run: example exited after {after_s:.0} s (max height {max_height_m:.1} m)"
                ),
                ("exited", Vec::new()),
            ),
        };
        fields.extend([("after_s", after_s), ("max_height_m", max_height_m)]);
        let mut json = serde_json::Map::new();
        json.insert("outcome".into(), name.into());
        json.insert("signaled".into(), signaled.into());
        for (key, value) in fields {
            json.insert(key.into(), json_number(value));
        }
        Self {
            status,
            sentence,
            json: serde_json::Value::Object(json).to_string(),
        }
    }
}

/// Watches `args.pid`'s CSV every `poll` until a limit trips (then SIGTERMs it) or it exits.
fn watch(args: &Args, poll: Duration) -> Result<Outcome, WatchError> {
    let start = Instant::now();
    let elapsed_s = || start.elapsed().as_secs_f32();
    let outcome = |ending, max_height_m| Outcome {
        ending,
        after_s: elapsed_s(),
        max_height_m,
    };
    // The time is taken when the limit trips, before the disarm grace. An example that has
    // exited isn't signaled.
    let stopped = |stop, max_height_m, exited: bool| {
        let mut outcome = outcome(Ending::Recorded(stop), max_height_m);
        if !exited {
            outcome.ending = stop_run(args, stop)?;
        }
        Ok(outcome)
    };
    while !args.csv.exists() {
        if !alive(args.pid) {
            return Err(WatchError::ExitedBeforeRecording);
        }
        if let Some(stop) = args.limits.timed_out(elapsed_s()) {
            return stopped(stop, 0.0, false);
        }
        thread::sleep(poll);
    }
    let mut file = File::open(&args.csv)?;
    let mut lines = PartialLines::default();
    let mut reader: Option<(Header, Watchdog)> = None;
    let mut chunk = Vec::new();
    loop {
        // Checked before reading, so an example that exits has its last rows read: a landing
        // it recorded before exiting reports as one.
        let exited = !alive(args.pid);
        chunk.clear();
        file.read_to_end(&mut chunk)?;
        for line in lines.feed(&chunk) {
            let Some((header, watchdog)) = &mut reader else {
                let header = Header::parse(&line)?;
                let watchdog = Watchdog::new(args.limits, &header)?;
                reader = Some((header, watchdog));
                continue;
            };
            // A short row is the last of a stopped recorder: nothing to check.
            let Some(row) = header.row(&line) else {
                continue;
            };
            if let Some(stop) = watchdog.observe(&row) {
                return stopped(stop, watchdog.max_height_m, exited);
            }
        }
        let max_height_m = reader
            .as_ref()
            .map_or(0.0, |(_, watchdog)| watchdog.max_height_m);
        if exited {
            return Ok(outcome(Ending::Exited, max_height_m));
        }
        if let Some(stop) = args.limits.timed_out(elapsed_s()) {
            return stopped(stop, max_height_m, false);
        }
        thread::sleep(poll);
    }
}

/// SIGTERMs the example for `stop`, after the disarm grace when it landed, then waits up to
/// `--exit-wait-s` for it to exit: [`Ending::Stopped`]. An example gone before the signal (it
/// exited by itself in the grace) is [`Ending::Recorded`], unsignaled.
fn stop_run(args: &Args, stop: Stop) -> Result<Ending, WatchError> {
    if let Stop::Disarmed { .. } = stop {
        thread::sleep(Duration::from_secs_f32(args.disarm_grace_s));
    }
    if !kill(&["-TERM", &args.pid.to_string()]) {
        if alive(args.pid) {
            return Err(WatchError::Signal(args.pid));
        }
        return Ok(Ending::Recorded(stop));
    }
    let deadline = Instant::now() + Duration::from_secs_f32(args.exit_wait_s);
    while alive(args.pid) && Instant::now() < deadline {
        thread::sleep(EXIT_POLL);
    }
    Ok(Ending::Stopped(stop))
}

/// How often a signaled example is checked for having exited: the examples exit within a few
/// ticks of SIGTERM.
const EXIT_POLL: Duration = Duration::from_millis(20);

/// Whether `pid` is a running process (`kill -0`).
fn alive(pid: u32) -> bool {
    kill(&["-0", &pid.to_string()])
}

/// Runs `kill` with `args`; whether it succeeded. The shell's `kill` needs no `unsafe` and no
/// platform crate, and every simulator run is on Unix.
fn kill(args: &[&str]) -> bool {
    Command::new("kill")
        .args(args)
        .stderr(Stdio::null())
        .status()
        .is_ok_and(|status| status.success())
}

impl Limits {
    /// [`Stop::Timeout`] once `elapsed_s` passes the timeout.
    fn timed_out(&self, elapsed_s: f32) -> Option<Stop> {
        self.timeout_s
            .filter(|&timeout_s| elapsed_s > timeout_s)
            .map(|timeout_s| Stop::Timeout { timeout_s })
    }
}

/// Splits a growing file's chunks into whole lines, holding a partial last line (the recorder
/// flushes mid-row) until the rest arrives.
#[derive(Debug, Default)]
struct PartialLines {
    pending: Vec<u8>,
}

impl PartialLines {
    /// The lines `chunk` completes, without their line ends.
    fn feed(&mut self, chunk: &[u8]) -> Vec<String> {
        self.pending.extend_from_slice(chunk);
        let Some(last_end) = self.pending.iter().rposition(|&b| b == b'\n') else {
            return Vec::new();
        };
        let rest = self.pending.split_off(last_end + 1);
        let complete = std::mem::replace(&mut self.pending, rest);
        String::from_utf8_lossy(&complete)
            .lines()
            .map(str::to_owned)
            .collect()
    }
}

/// Checks each recorded row against the row limits: floor, radius, and disarm.
#[derive(Debug, Clone)]
struct Watchdog {
    limits: Limits,
    columns: ColumnIndices,
    /// The first row's north, east, and altitude, in m (north and east from the position
    /// columns [`ColumnIndices`] picks).
    origin: Option<(f32, f32, f32)>,
    was_armed: bool,
    max_height_m: f32,
}

/// The column indices a [`Watchdog`] reads.
#[derive(Debug, Clone, Copy)]
struct ColumnIndices {
    armed: usize,
    mode: Option<usize>,
    altitude: usize,
    /// The true position's north (`true_north_m`) when recorded, else the flown state's.
    north: usize,
    /// East, from the same source as `north`.
    east: usize,
}

impl Watchdog {
    fn new(limits: Limits, header: &Header) -> Result<Self, WatchError> {
        let column = |name| header.require(name);
        let (north, east) = position_columns(header)?;
        let columns = ColumnIndices {
            armed: column("armed")?,
            mode: header.column("mode"),
            altitude: column("altitude")?,
            north,
            east,
        };
        Ok(Self {
            limits,
            columns,
            origin: None,
            was_armed: false,
            max_height_m: 0.0,
        })
    }

    /// The limit `row` (a data row under the header given to [`new`](Self::new)) trips, if any.
    fn observe(&mut self, row: &[f32]) -> Option<Stop> {
        let c = self.columns;
        let (north_m, east_m, altitude_m) = (row[c.north], row[c.east], row[c.altitude]);
        let (origin_north_m, origin_east_m, origin_altitude_m) =
            *self.origin.get_or_insert((north_m, east_m, altitude_m));
        let height_m = altitude_m - origin_altitude_m;
        let distance_m = (north_m - origin_north_m).hypot(east_m - origin_east_m);
        self.max_height_m = self.max_height_m.max(height_m);

        let plane = c.mode.is_some_and(|mode| row[mode] == PLANE_MODE);
        if let Some(floor_m) = self.limits.floor_m.filter(|&f| plane && height_m < f) {
            return Some(Stop::Floor { height_m, floor_m });
        }
        if let Some(radius_m) = self.limits.radius_m.filter(|&r| distance_m > r) {
            return Some(Stop::Radius {
                distance_m,
                radius_m,
            });
        }
        let armed = row[c.armed] == 1.0;
        if self.was_armed && !armed {
            return Some(Stop::Disarmed { distance_m });
        }
        self.was_armed |= armed;
        None
    }
}

/// The north and east columns distances are measured on: the truth a run flown on an estimate
/// records beside it (`true_north_m`, `true_east_m`), whose flown `north_m`/`east_m` are NaN
/// without a horizontal position; otherwise `north_m`/`east_m`.
fn position_columns(header: &Header) -> Result<(usize, usize), RecordingError> {
    if let (Some(north), Some(east)) = (header.column("true_north_m"), header.column("true_east_m"))
    {
        return Ok((north, east));
    }
    Ok((header.require("north_m")?, header.require("east_m")?))
}
