//! How a copter recovers from a body-rate stream cut mid-maneuver (`link_pilot --flip-degps`),
//! from recorder CSVs, as a markdown table to paste on an issue, or (`--format csv|json`) as
//! data.
//!
//! Per CSV, the stream is the run of rows with a body-rate setpoint (`sp_p` finite; it is NaN
//! under waypoint flight) that ends on the row before the failsafe hands over to its fallback
//! (`failsafe` from 0, the primary, to 1 or 2): the **hold** row. Times are `wall_s`, the
//! recorder's wall clock, which RealFlight's flights tick in step with; X-Plane's faster
//! simulator clock (`docs/findings/xplane-sim-clock-runs-fast.md`) isn't handled.
//!
//! - **Rate:** the body-rate setpoint on the stream's first row, about the axis with the larger
//!   one, in deg/s (roll right, pitch nose up positive).
//! - **Stream to hold:** the hold's time minus the stream's first row's, in s: the stream's
//!   length plus the failsafe's rate-stream timeout (`FS_RATE_TIMEOUT`).
//! - **Tilt at hold:** how far the body's up axis is from vertical on the hold row,
//!   `acos(cos roll · cos pitch)`, in degrees: 180° is upside down.
//! - **Lost:** the altitude on the stream's first row minus the lowest altitude from it to 15 s
//!   after the hold, in m (a NaN altitude cell is skipped).
//! - **Level:** the time from the hold to the last row in that window tilted past 10°, in s: 0
//!   when the hold row is already within 10°, none ("—") when the window's last row is still
//!   past it (a crash, or the recording ended). A row with a NaN attitude counts as tilted.
//! - **Peak roll and pitch rate:** the largest |`roll_rate`| and |`pitch_rate`| in the 3 s
//!   from the hold, in deg/s: how hard the hold fights the flip's momentum. The table shows the
//!   flip's axis (the rate's); CSV and JSON carry both.
//! - **Slowest second:** the fewest rows in any 1 s span that starts on a row from the stream's
//!   first to the hold and ends within the recording: the tick-rate screen
//!   (`.claude/skills/flight-check`; a run under ~245 isn't comparable). None ("—") when no
//!   span fits.
//!
//! CSV and JSON (`lapwing_tools::report`) name them `run` (the file stem),
//! `stream_roll_degps`, `stream_pitch_degps`, `stream_to_hold_s`, `tilt_at_hold_deg`,
//! `height_lost_m`, `level_s` (empty or `null` for none), `peak_roll_rate_degps`,
//! `peak_pitch_rate_degps`, and `slowest_second_rows` (empty or `null` for none).
//!
//! It exits 1 when any CSV has no metrics (unreadable, a column missing, or no stream handed to
//! a hold), after the others' rows.
//!
//! ```text
//! cargo run --release --bin flip_stats -- flip-1.csv flip-2.csv
//! cargo run --release --bin flip_stats -- --format json flip-*.csv
//! ```

use std::path::{Path, PathBuf};
use std::process;

use clap::Parser;
use serde_json::Value;
use thiserror::Error;

use lapwing_tools::recording::{Recording, RecordingError};
use lapwing_tools::report::{Fields, Format, Output, json_number, run_name};

#[cfg(test)]
mod tests;

/// How a copter recovers from a body-rate stream cut mid-maneuver, from recorder CSVs.
#[derive(Parser)]
struct Args {
    /// Recorder CSVs, one table row each.
    #[arg(required = true)]
    csvs: Vec<PathBuf>,
    /// Output: a markdown table, CSV, or JSON lines.
    #[arg(long, value_enum, default_value_t)]
    format: Format,
}

/// Why a CSV has no flip metrics.
#[derive(Debug, Error)]
enum FlipError {
    #[error("{0}")]
    Read(#[from] std::io::Error),
    #[error(transparent)]
    Recording(#[from] RecordingError),
    #[error("no rate stream handed to a hold")]
    NoStream,
}

/// One flip's metrics; see the module docs.
#[derive(Debug, Clone, Copy, PartialEq)]
struct FlipStats {
    stream_roll_degps: f32,
    stream_pitch_degps: f32,
    stream_to_hold_s: f32,
    tilt_at_hold_deg: f32,
    height_lost_m: f32,
    level_s: Option<f32>,
    peak_roll_rate_degps: f32,
    peak_pitch_rate_degps: f32,
    slowest_second_rows: Option<usize>,
}

fn main() {
    let args = Args::parse();
    let mut output = Output::new(args.format, TABLE_HEADER);
    if let Some(header) = output.header() {
        println!("{header}");
    }
    let mut failed = false;
    for path in &args.csvs {
        match read(path) {
            Ok(stats) => {
                let name = run_name(path);
                println!(
                    "{}",
                    output.row(&name, &table_row(&name, &stats), &stats.fields())
                );
            }
            Err(error) => {
                eprintln!("{}: {error}", path.display());
                failed = true;
            }
        }
    }
    if failed {
        process::exit(1);
    }
}

fn read(path: &Path) -> Result<FlipStats, FlipError> {
    let recording = Recording::parse(&std::fs::read_to_string(path)?)?;
    FlipStats::from_recording(&recording)
}

/// The markdown table's header and separator, one column per [`table_row`] cell.
const TABLE_HEADER: &str = "| Run | Rate | Stream to hold | Tilt at hold | Lost | Level < 10° after hold | Peak rate after hold | Slowest second |
|---|---|---|---|---|---|---|---|";

/// One markdown table row, in [`TABLE_HEADER`]'s order.
fn table_row(name: &str, stats: &FlipStats) -> String {
    // The flip's axis: its rate and the peak on it after the hold.
    let (rate, peak_degps) = if stats.stream_pitch_degps.abs() > stats.stream_roll_degps.abs() {
        let rate = format!("pitch {:.0}°/s", stats.stream_pitch_degps);
        (rate, stats.peak_pitch_rate_degps)
    } else {
        let rate = format!("roll {:.0}°/s", stats.stream_roll_degps);
        (rate, stats.peak_roll_rate_degps)
    };
    let level = stats
        .level_s
        .map_or_else(|| "—".to_owned(), |level_s| format!("{level_s:.2} s"));
    let slowest = stats
        .slowest_second_rows
        .map_or_else(|| "—".to_owned(), |rows| rows.to_string());
    format!(
        "| {name} | {rate} | {:.2} s | {:.0}° | {:.1} m | {level} | {peak_degps:.0}°/s | {slowest} |",
        stats.stream_to_hold_s, stats.tilt_at_hold_deg, stats.height_lost_m,
    )
}

/// How far past level a row counts as tilted, in degrees.
const LEVEL_TILT_DEG: f32 = 10.0;
/// How long after the hold the recovery is judged, in s: well past any flip #892 flew (the
/// slowest was level 3.1 s after its hold, m360d).
const RECOVERY_WINDOW_S: f32 = 15.0;
/// How long after the hold the peak rates are taken, in s.
const PEAK_WINDOW_S: f32 = 3.0;
/// The tick-rate screen's span, in s.
const SCREEN_SPAN_S: f32 = 1.0;

impl FlipStats {
    fn from_recording(recording: &Recording) -> Result<Self, FlipError> {
        let samples = samples(recording)?;
        let (start, hold) = stream(&samples).ok_or(FlipError::NoStream)?;
        let (first, held) = (&samples[start], &samples[hold]);
        let hold_s = held.time_s;
        let window = &samples[start..];
        let recovery: Vec<&Sample> = window
            .iter()
            .take_while(|s| s.time_s < hold_s + RECOVERY_WINDOW_S)
            .collect();
        let peak = |rate: fn(&Sample) -> f32| {
            samples[hold..]
                .iter()
                .take_while(|s| s.time_s < hold_s + PEAK_WINDOW_S)
                .map(|s| rate(s).abs())
                .fold(0.0, f32::max)
                .to_degrees()
        };
        Ok(Self {
            stream_roll_degps: first.sp_roll_rate_radps.to_degrees(),
            stream_pitch_degps: first.sp_pitch_rate_radps.to_degrees(),
            stream_to_hold_s: hold_s - first.time_s,
            tilt_at_hold_deg: held.tilt_deg(),
            height_lost_m: first.altitude_m - lowest_altitude_m(&recovery),
            level_s: level_s(&recovery, hold_s),
            peak_roll_rate_degps: peak(|s| s.roll_rate_radps),
            peak_pitch_rate_degps: peak(|s| s.pitch_rate_radps),
            slowest_second_rows: slowest_second_rows(&samples, start, hold),
        })
    }

    /// The metrics as CSV and JSON columns, in the table's order.
    fn fields(&self) -> Fields {
        let field = |name: &str, value: f32| (name.to_owned(), json_number(value));
        vec![
            field("stream_roll_degps", self.stream_roll_degps),
            field("stream_pitch_degps", self.stream_pitch_degps),
            field("stream_to_hold_s", self.stream_to_hold_s),
            field("tilt_at_hold_deg", self.tilt_at_hold_deg),
            field("height_lost_m", self.height_lost_m),
            (
                "level_s".to_owned(),
                self.level_s.map_or(Value::Null, json_number),
            ),
            field("peak_roll_rate_degps", self.peak_roll_rate_degps),
            field("peak_pitch_rate_degps", self.peak_pitch_rate_degps),
            (
                "slowest_second_rows".to_owned(),
                self.slowest_second_rows.map_or(Value::Null, Value::from),
            ),
        ]
    }
}

/// The columns the metrics read, one row's worth.
#[derive(Debug, Clone, Copy)]
struct Sample {
    /// The recorder's wall clock, in s.
    time_s: f32,
    /// Which commander the failsafe let fly: 0 the primary, 1 or 2 the fallback.
    failsafe: f32,
    /// Body rates flown, in rad/s (roll right, nose up positive).
    roll_rate_radps: f32,
    pitch_rate_radps: f32,
    roll_rad: f32,
    pitch_rad: f32,
    altitude_m: f32,
    /// The body-rate setpoint, in rad/s; NaN without one.
    sp_roll_rate_radps: f32,
    sp_pitch_rate_radps: f32,
}

impl Sample {
    /// How far the body's up axis is from vertical, in degrees.
    fn tilt_deg(&self) -> f32 {
        let cos_tilt = self.roll_rad.cos() * self.pitch_rad.cos();
        cos_tilt.clamp(-1.0, 1.0).acos().to_degrees()
    }
}

/// Each row's metric columns, in time order.
fn samples(recording: &Recording) -> Result<Vec<Sample>, FlipError> {
    let column = |name| recording.require(name);
    let failsafe = column("failsafe")?;
    let roll_rate = column("roll_rate")?;
    let pitch_rate = column("pitch_rate")?;
    let roll = column("roll")?;
    let pitch = column("pitch")?;
    let altitude = column("altitude")?;
    let sp_p = column("sp_p")?;
    let sp_q = column("sp_q")?;
    Ok(recording
        .rows()
        .iter()
        .map(|row| Sample {
            time_s: row[0],
            failsafe: row[failsafe],
            roll_rate_radps: row[roll_rate],
            pitch_rate_radps: row[pitch_rate],
            roll_rad: row[roll],
            pitch_rad: row[pitch],
            altitude_m: row[altitude],
            sp_roll_rate_radps: row[sp_p],
            sp_pitch_rate_radps: row[sp_q],
        })
        .collect())
}

/// The stream's first row and the hold's, as indexes: the first handover from the primary to
/// the fallback whose row before carries a body-rate setpoint, and the start of that setpoint's
/// run. A handover without one (a link lost under waypoint flight) isn't a flip's.
fn stream(samples: &[Sample]) -> Option<(usize, usize)> {
    let has_rate = |s: &Sample| s.sp_roll_rate_radps.is_finite();
    let hold = samples.windows(2).position(|pair| {
        let (before, now) = (&pair[0], &pair[1]);
        before.failsafe == 0.0 && (now.failsafe == 1.0 || now.failsafe == 2.0) && has_rate(before)
    })? + 1;
    let start = samples[..hold]
        .iter()
        .rposition(|s| !has_rate(s))
        .map_or(0, |last_without| last_without + 1);
    Some((start, hold))
}

/// The lowest altitude among `rows`, in m, NaN cells skipped (`f32::min` keeps the number).
fn lowest_altitude_m(rows: &[&Sample]) -> f32 {
    rows.iter()
        .map(|s| s.altitude_m)
        .fold(f32::INFINITY, f32::min)
}

/// From the hold at `hold_s` to the last of `rows` tilted past [`LEVEL_TILT_DEG`], in s: 0 when
/// none after the hold is, `None` when the last row still is. A row with no attitude (NaN)
/// counts as tilted: it doesn't show level.
fn level_s(rows: &[&Sample], hold_s: f32) -> Option<f32> {
    let tilted = |s: &Sample| {
        let tilt_deg = s.tilt_deg();
        tilt_deg.is_nan() || tilt_deg > LEVEL_TILT_DEG
    };
    if rows.last().is_none_or(|last| tilted(last)) {
        return None;
    }
    let last_tilted_s = rows.iter().rev().find(|s| tilted(s)).map(|s| s.time_s);
    Some(last_tilted_s.map_or(0.0, |time_s| (time_s - hold_s).max(0.0)))
}

/// The fewest rows in any [`SCREEN_SPAN_S`] span starting on a row from `start` to `hold` and
/// ending within the recording; `None` when none fits.
fn slowest_second_rows(samples: &[Sample], start: usize, hold: usize) -> Option<usize> {
    let end_s = samples.last()?.time_s;
    (start..=hold)
        .filter(|&i| samples[i].time_s + SCREEN_SPAN_S <= end_s)
        .map(|i| {
            let span_end_s = samples[i].time_s + SCREEN_SPAN_S;
            samples[i..]
                .iter()
                .take_while(|s| s.time_s < span_end_s)
                .count()
        })
        .min()
}
