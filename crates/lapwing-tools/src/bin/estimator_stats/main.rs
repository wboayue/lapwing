//! An estimator's error against the truth, from recorder CSVs (`--record` with sitl's
//! `EstimationColumns`), as a markdown table to paste on an issue or PR, or
//! (`--format csv|json`) as data.
//!
//! Per CSV, over the airborne rows (armed, and more than 0.5 m above the first row's true
//! altitude; in a recording with no truth, such as a flight log through `log_to_csv`, above the
//! first estimated altitude, and every error reads NaN: only the health figures read):
//!
//! - **Airborne:** time spent airborne, in s.
//! - **Worst second:** the fewest rows in a wall-clock second (from the first row) that holds
//!   an airborne row ("—" when the only one is the cut-short last second): the tick-rate
//!   screen for an estimator run (the flight-check skill's `comparable-runs.md`). A second
//!   near 200 rows or below, in a turn, skews the estimate.
//! - **Tilt:** `tilt_error_deg` (the angle between the true and estimated down axes), RMS and
//!   worst, in degrees.
//! - **Heading:** estimated minus true heading, wrapped to ±180°, RMS and worst |error|, in
//!   degrees.
//! - **Height / climb:** estimated minus true altitude (m) and vertical speed (m/s), RMS and
//!   worst |error|.
//! - **Horizontal:** the distance between the estimated and true horizontal positions, RMS and
//!   worst, in m, each taken relative to its own value on the first row the estimate has one
//!   (`est_north_m`, `est_east_m` finite): an estimate is placed relative to where its estimator
//!   started (`FusionNav`: under itself at the first GNSS fix), the truth to the simulator's
//!   origin. So it reads the error's change since then, as the route flown on the estimate
//!   does. NaN without an estimated position (the reference filter, or a recording without the
//!   columns).
//! - **Health:** each `est_*_ok` flag's share of the airborne rows, and in brackets how many
//!   times it switched over the whole run. A flag that reads NaN (not recorded: a
//!   hardware-in-the-loop host doesn't know the board's health) is left out of both, so a
//!   column that's all NaN reads NaN with no switches.
//!
//! An error cell that reads NaN (an estimate not yet made) is skipped.
//!
//! CSV and JSON (`lapwing_tools::report`) name them `run` (the file stem), `airborne_s`,
//! `worst_second_ticks` (empty or `null` for none), `tilt_rms_deg`, `tilt_worst_deg`,
//! `heading_rms_deg`, `heading_worst_deg`, `height_rms_m`, `height_worst_m`, `climb_rms_mps`,
//! `climb_worst_mps`, `horizontal_rms_m`, `horizontal_worst_m`, then per health flag
//! `<flag>_share` (0 to 1) and `<flag>_switches` (`est_tilt_ok_share`, `est_tilt_ok_switches`,
//! ...). A non-finite figure (markdown's `NaN`)
//! is also empty or `null`.
//!
//! ```text
//! cargo run --release --bin estimator_stats -- run-4.csv run-5.csv
//! cargo run --release --bin estimator_stats -- --format json run-*.csv
//! ```

use std::path::{Path, PathBuf};
use std::process;

use clap::Parser;
use thiserror::Error;

use lapwing::wrap_angle;
use lapwing_tools::recording::{Recording, RecordingError};
use lapwing_tools::report::{Fields, Format, Output, json_number, run_name};
use lapwing_tools::stats::rms;

#[cfg(test)]
mod tests;

/// How far above the ground a row counts as airborne, in m: clear of the ground contact's
/// settling.
const AIRBORNE_HEIGHT_M: f32 = 0.5;

/// The health flags, in table order: (column, table heading).
const HEALTH: [(&str, &str); 4] = [
    ("est_tilt_ok", "Tilt ok"),
    ("est_heading_ok", "Heading ok"),
    ("est_vertical_ok", "Height ok"),
    ("est_horizontal_ok", "Horizontal ok"),
];

/// An estimator's error against the truth, from recorder CSVs.
#[derive(Parser)]
struct Args {
    /// Recorder CSVs with `EstimationColumns`, one table row each.
    #[arg(required = true)]
    csvs: Vec<PathBuf>,
    /// Output: a markdown table, CSV, or JSON lines.
    #[arg(long, value_enum, default_value_t)]
    format: Format,
}

/// Why a CSV has no estimator figures.
#[derive(Debug, Error)]
enum StatsError {
    #[error("{0}")]
    Read(#[from] std::io::Error),
    #[error(transparent)]
    Recording(#[from] RecordingError),
    #[error("never airborne")]
    NeverAirborne,
}

fn main() {
    let args = Args::parse();
    let mut output = Output::new(args.format, table_header());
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

fn read(path: &Path) -> Result<EstimatorStats, StatsError> {
    let recording = Recording::parse(&std::fs::read_to_string(path)?)?;
    EstimatorStats::from_recording(&recording)
}

/// The markdown table's header and separator, one column per [`table_row`] cell.
fn table_header() -> String {
    let health: String = HEALTH
        .iter()
        .map(|(_, title)| format!(" {title} |"))
        .collect();
    let separator = "---|".repeat(8 + HEALTH.len());
    format!(
        "| Run | Airborne | Worst second | Tilt RMS / worst | Heading RMS / worst | \
         Height RMS / worst | Climb RMS / worst | Horizontal RMS / worst |{health}\n|{separator}"
    )
}

/// One markdown table row, in [`table_header`]'s order.
fn table_row(name: &str, stats: &EstimatorStats) -> String {
    let health: String = stats
        .health
        .iter()
        .map(|flag| format!(" {:.0}% ({}) |", flag.airborne_share * 100.0, flag.switches))
        .collect();
    let worst_second = stats
        .worst_second_ticks
        .map_or_else(|| "—".to_owned(), |ticks| format!("{ticks} ticks"));
    format!(
        "| {name} | {:.1} s | {worst_second} | {:.2}° / {:.2}° | {:.2}° / {:.2}° | \
         {:.2} / {:.2} m | {:.2} / {:.2} m/s | {:.2} / {:.2} m |{health}",
        stats.airborne_s,
        stats.tilt_deg.rms,
        stats.tilt_deg.worst,
        stats.heading_deg.rms,
        stats.heading_deg.worst,
        stats.height_m.rms,
        stats.height_m.worst,
        stats.climb_mps.rms,
        stats.climb_mps.worst,
        stats.horizontal_m.rms,
        stats.horizontal_m.worst,
    )
}

/// One run's figures; see the module docs.
#[derive(Debug, Clone, PartialEq)]
struct EstimatorStats {
    airborne_s: f32,
    worst_second_ticks: Option<usize>,
    tilt_deg: ErrorStats,
    heading_deg: ErrorStats,
    height_m: ErrorStats,
    climb_mps: ErrorStats,
    horizontal_m: ErrorStats,
    health: [HealthStats; HEALTH.len()],
}

/// An error's RMS and largest magnitude, NaN skipped; both 0 without any.
#[derive(Debug, Clone, Copy, PartialEq)]
struct ErrorStats {
    rms: f32,
    worst: f32,
}

impl ErrorStats {
    /// No error measured: NaN for both.
    const NONE: Self = Self {
        rms: f32::NAN,
        worst: f32::NAN,
    };

    fn of(errors: impl Iterator<Item = f32> + Clone) -> Self {
        let finite = errors.filter(|error| error.is_finite());
        Self {
            rms: rms(finite.clone()),
            worst: finite.map(f32::abs).fold(0.0, f32::max),
        }
    }
}

/// A health flag's share of the airborne rows (0 to 1), and its switches over the whole run.
#[derive(Debug, Clone, Copy, PartialEq)]
struct HealthStats {
    airborne_share: f32,
    switches: usize,
}

impl HealthStats {
    /// Column `flag`'s figures, its NaN rows (not recorded) skipped: share NaN without any
    /// airborne row recorded.
    fn of(rows: &[Vec<f32>], airborne: &[&Vec<f32>], flag: usize) -> Self {
        let recorded = |row: &Vec<f32>| !row[flag].is_nan();
        let airborne_recorded = airborne.iter().filter(|row| recorded(row)).count();
        let trusted = airborne.iter().filter(|row| row[flag] == 1.0).count();
        let airborne_share = if airborne_recorded == 0 {
            f32::NAN
        } else {
            trusted as f32 / airborne_recorded as f32
        };
        let values: Vec<f32> = rows
            .iter()
            .filter(|row| recorded(row))
            .map(|row| row[flag])
            .collect();
        let switches = values.windows(2).filter(|pair| pair[0] != pair[1]).count();
        Self {
            airborne_share,
            switches,
        }
    }
}

impl EstimatorStats {
    fn from_recording(recording: &Recording) -> Result<Self, StatsError> {
        let columns = Columns::of(recording)?;
        let rows = recording.rows();
        let has_truth = rows.iter().any(|row| !row[columns.true_altitude].is_nan());
        let height = if has_truth {
            columns.true_altitude
        } else {
            columns.est_altitude
        };
        // The first height read: an estimate may have none on its first rows.
        let ground_m = rows
            .iter()
            .map(|row| row[height])
            .find(|altitude_m| altitude_m.is_finite())
            .ok_or(StatsError::NeverAirborne)?;
        let floor_m = ground_m + AIRBORNE_HEIGHT_M;
        let is_airborne = |row: &Vec<f32>| row[columns.armed] == 1.0 && row[height] > floor_m;
        let airborne: Vec<&Vec<f32>> = rows.iter().filter(|row| is_airborne(row)).collect();
        if airborne.is_empty() {
            return Err(StatsError::NeverAirborne);
        }
        let difference =
            |est: usize, truth: usize| airborne.iter().map(move |row| row[est] - row[truth]);
        let heading_errors_deg = difference(columns.est_heading, columns.true_heading)
            .map(|error_rad| wrap_angle(error_rad).to_degrees());
        // Without a truth there's no error to measure, not an error of 0.
        let measured = |stats: ErrorStats| if has_truth { stats } else { ErrorStats::NONE };
        Ok(Self {
            airborne_s: airborne_s(rows, is_airborne),
            worst_second_ticks: worst_second_ticks(rows, is_airborne),
            tilt_deg: measured(ErrorStats::of(
                airborne.iter().map(|row| row[columns.tilt_error]),
            )),
            heading_deg: measured(ErrorStats::of(heading_errors_deg)),
            height_m: measured(ErrorStats::of(difference(
                columns.est_altitude,
                columns.true_altitude,
            ))),
            climb_mps: measured(ErrorStats::of(difference(
                columns.est_climb,
                columns.true_climb,
            ))),
            horizontal_m: measured(columns.horizontal.map_or(ErrorStats::NONE, |horizontal| {
                horizontal_error_stats(rows, &airborne, horizontal)
            })),
            health: columns
                .health
                .map(|flag| HealthStats::of(rows, &airborne, flag)),
        })
    }
}

impl EstimatorStats {
    /// The figures as CSV and JSON columns, in the table's order.
    fn fields(&self) -> Fields {
        let field = |name: String, value: f32| (name, json_number(value));
        let mut fields = vec![
            field("airborne_s".into(), self.airborne_s),
            (
                "worst_second_ticks".into(),
                self.worst_second_ticks
                    .map_or(serde_json::Value::Null, Into::into),
            ),
        ];
        for (name, error) in [("tilt", self.tilt_deg), ("heading", self.heading_deg)] {
            fields.push(field(format!("{name}_rms_deg"), error.rms));
            fields.push(field(format!("{name}_worst_deg"), error.worst));
        }
        fields.push(field("height_rms_m".into(), self.height_m.rms));
        fields.push(field("height_worst_m".into(), self.height_m.worst));
        fields.push(field("climb_rms_mps".into(), self.climb_mps.rms));
        fields.push(field("climb_worst_mps".into(), self.climb_mps.worst));
        fields.push(field("horizontal_rms_m".into(), self.horizontal_m.rms));
        fields.push(field("horizontal_worst_m".into(), self.horizontal_m.worst));
        for ((column, _), flag) in HEALTH.iter().zip(&self.health) {
            fields.push(field(format!("{column}_share"), flag.airborne_share));
            fields.push((format!("{column}_switches"), flag.switches.into()));
        }
        fields
    }
}

/// The columns the figures read, as row indices.
struct Columns {
    armed: usize,
    true_altitude: usize,
    est_altitude: usize,
    true_climb: usize,
    est_climb: usize,
    true_heading: usize,
    est_heading: usize,
    tilt_error: usize,
    /// `None` for a recording without both positions.
    horizontal: Option<HorizontalColumns>,
    health: [usize; HEALTH.len()],
}

/// The true and estimated horizontal positions' columns.
#[derive(Clone, Copy)]
struct HorizontalColumns {
    true_north: usize,
    true_east: usize,
    est_north: usize,
    est_east: usize,
}

impl Columns {
    fn of(recording: &Recording) -> Result<Self, RecordingError> {
        let column = |name| recording.require(name);
        let mut health = [0; HEALTH.len()];
        for (index, (name, _)) in health.iter_mut().zip(HEALTH) {
            *index = column(name)?;
        }
        Ok(Self {
            armed: column("armed")?,
            true_altitude: column("true_altitude")?,
            est_altitude: column("est_altitude")?,
            true_climb: column("true_climb_mps")?,
            est_climb: column("est_climb_mps")?,
            true_heading: column("true_heading")?,
            est_heading: column("est_heading")?,
            tilt_error: column("tilt_error_deg")?,
            horizontal: HorizontalColumns::of(recording),
            health,
        })
    }
}

impl HorizontalColumns {
    fn of(recording: &Recording) -> Option<Self> {
        let column = |name| recording.column(name);
        Some(Self {
            true_north: column("true_north_m")?,
            true_east: column("true_east_m")?,
            est_north: column("est_north_m")?,
            est_east: column("est_east_m")?,
        })
    }
}

/// The horizontal error over the `airborne` rows: the estimate's and the truth's positions each
/// relative to their own on the first of `rows` with an estimated position, then the distance
/// between them, in m. [`ErrorStats::NONE`] without an estimated position.
fn horizontal_error_stats(
    rows: &[Vec<f32>],
    airborne: &[&Vec<f32>],
    columns: HorizontalColumns,
) -> ErrorStats {
    let position = |row: &Vec<f32>, north: usize, east: usize| (row[north], row[east]);
    let estimate = |row: &Vec<f32>| position(row, columns.est_north, columns.est_east);
    let truth = |row: &Vec<f32>| position(row, columns.true_north, columns.true_east);
    let Some(start) = rows.iter().find(|row| {
        let (north_m, east_m) = estimate(row);
        north_m.is_finite() && east_m.is_finite()
    }) else {
        return ErrorStats::NONE;
    };
    let (estimate_start, truth_start) = (estimate(start), truth(start));
    let errors_m = airborne.iter().map(|row| {
        let (est_north_m, est_east_m) = estimate(row);
        let (true_north_m, true_east_m) = truth(row);
        let north_error_m = (est_north_m - estimate_start.0) - (true_north_m - truth_start.0);
        let east_error_m = (est_east_m - estimate_start.1) - (true_east_m - truth_start.1);
        north_error_m.hypot(east_error_m)
    });
    ErrorStats::of(errors_m)
}

/// Time between consecutive rows that are both airborne, summed, in s: a landing and a second
/// takeoff add only their flights.
fn airborne_s(rows: &[Vec<f32>], airborne: impl Fn(&Vec<f32>) -> bool) -> f32 {
    rows.windows(2)
        .filter(|pair| airborne(&pair[0]) && airborne(&pair[1]))
        .map(|pair| pair[1][0] - pair[0][0])
        .sum()
}

/// The fewest rows in any whole wall-clock second, counted from the first row, among the
/// seconds holding an airborne row. The recording's last second, cut short by the stop, is
/// left out: `None` when no other second holds an airborne row.
fn worst_second_ticks(rows: &[Vec<f32>], airborne: impl Fn(&Vec<f32>) -> bool) -> Option<usize> {
    let start_s = rows.first()?[0];
    let second_of = |row: &Vec<f32>| (row[0] - start_s).floor() as usize;
    let last_second = rows.last().map_or(0, second_of);
    let mut ticks = vec![0_usize; last_second + 1];
    let mut flown = vec![false; last_second + 1];
    for row in rows {
        let second = second_of(row);
        ticks[second] += 1;
        flown[second] |= airborne(row);
    }
    ticks
        .iter()
        .zip(&flown)
        .take(last_second)
        .filter(|(_, flown)| **flown)
        .map(|(ticks, _)| *ticks)
        .min()
}
