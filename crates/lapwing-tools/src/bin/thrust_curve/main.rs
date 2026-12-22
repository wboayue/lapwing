//! A RealFlight model's thrust against motor command, from open-loop liftoff captures
//! (`channel-sweep-realflight --script`), as markdown tables to paste on an issue, or
//! (`--format csv|json`) as data: the method of `docs/findings/quadcopterx-thrust.md`.
//!
//! Each capture spins the motors (`--motors`, RealFlight channels 0–11) on the ground, then
//! steps them together to a command c and lifts off. The **step** is the last rise of the
//! motors' mean command before the model first leaves the ground (after RealFlight's reset,
//! which reads airborne for a row or two before the model settles). In the air, the body-z
//! specific force (`-acceleration_body_mps2.z`, RealFlight's body frame, z down) over g is the
//! thrust-to-weight ratio whatever the tilt, so a model whose RealFlight frame is hover-level
//! (the eXplora's is) reads its thrust axis. Open loop, the model tips within a few tenths of a
//! second, so only the liftoff **window** counts: airborne rows from `--skip-s` after the step
//! (past the motors' spin-up: 0.04 s on the QuadCopterX, 0.4 s on the eXplora) up to the first
//! row tilted `--max-tilt-deg` or moving `--max-axial-mps` up the thrust axis. Thrust falls
//! with that axial speed (the prop's inflow), so a straight line fitted to the window's T/W
//! against it is read at zero.
//!
//! - **Runs:** per capture, the step's command, the window's rows, its span after the step, its
//!   axial speed range, the T/W at zero axial speed, and the fit's slope (T/W per m/s).
//! - **Fits** over the runs, of T/W = (c / c_hover)^n: the free log-log fit, and with n fixed
//!   at 1 (linear) and 2 (quadratic). Each gives n, `c_hover` (the command whose thrust is the
//!   weight), the rms of its log residuals, and `1/n`, the `thrust_curve_exponent` that
//!   linearizes thrust in the setpoint. Two runs at different commands at least.
//!
//! CSV and JSON (`lapwing_tools::report`) name the run columns `run` (the file stem),
//! `command`, `rows`, `window_start_s`, `window_end_s`, `axial_min_mps`, `axial_max_mps`,
//! `thrust_to_weight`, and `slope_per_mps`, and the fit columns `run` (`free`, `linear`,
//! `quadratic`), `exponent`, `hover_command`, `rms_log_residual`, and
//! `thrust_curve_exponent`. CSV prints the fit table under the run table, after a blank line.
//!
//! It exits 1 when any capture has no window (unreadable, never airborne, no step, or under
//! [`MIN_ROWS`] clean rows) or the runs can't be fitted, after the other rows.
//!
//! ```text
//! cargo run --release --bin thrust_curve -- --motors 0,1,2,3 tc-*.capture.csv
//! cargo run --release --bin thrust_curve -- --motors 4,5 --format json explora-*.csv
//! ```

use std::fs::File;
use std::io::BufReader;
use std::path::{Path, PathBuf};
use std::process;

use clap::Parser;
use thiserror::Error;

use lapwing::GRAVITY;
use lapwing_sitl_realflight::CHANNEL_COUNT;
use lapwing_sitl_realflight::capture::{CaptureError, CapturedExchange, read_capture};
use lapwing_tools::report::{Fields, Format, Output, json_number, run_name};

#[cfg(test)]
mod tests;

/// A RealFlight model's thrust against motor command, from open-loop liftoff captures.
#[derive(Parser)]
struct Args {
    /// Captures, one liftoff step each.
    #[arg(required = true)]
    captures: Vec<PathBuf>,
    /// The motor channels stepped together (0–11), e.g. `0,1,2,3`.
    #[arg(long, required = true, value_delimiter = ',', value_parser = parse_channel)]
    motors: Vec<usize>,
    /// Seconds after the step before the window opens: the motors' spin-up.
    #[arg(long, default_value_t = 0.04)]
    skip_s: f32,
    /// The tilt that closes the window, in degrees.
    #[arg(long, default_value_t = 3.0)]
    max_tilt_deg: f32,
    /// The speed up the thrust axis (body z) that closes the window, in m/s.
    #[arg(long, default_value_t = 2.0)]
    max_axial_mps: f32,
    /// Output: markdown tables, CSV, or JSON lines.
    #[arg(long, value_enum, default_value_t)]
    format: Format,
}

/// A channel number in `0..CHANNEL_COUNT`.
fn parse_channel(text: &str) -> Result<usize, String> {
    let channel: usize = text
        .parse()
        .map_err(|_| format!("`{text}` isn't a channel"))?;
    if channel >= CHANNEL_COUNT {
        return Err(format!("channel {channel} is past {}", CHANNEL_COUNT - 1));
    }
    Ok(channel)
}

/// How the liftoff window is cut from a capture.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Window {
    skip_s: f32,
    max_tilt_deg: f32,
    max_axial_mps: f32,
}

/// The fewest clean rows a window fits a line through.
const MIN_ROWS: usize = 5;

/// Why a capture has no thrust reading.
#[derive(Debug, Error)]
enum RunError {
    #[error("{0}")]
    Open(#[from] std::io::Error),
    #[error(transparent)]
    Capture(#[from] CaptureError),
    #[error("never leaves the ground")]
    NeverAirborne,
    #[error("no rise of the motor command before liftoff")]
    NoStep,
    #[error("only {rows} clean rows after the step to {command:.3} (at least {MIN_ROWS})")]
    ShortWindow { command: f32, rows: usize },
}

/// One capture's liftoff; see the module docs.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Run {
    command: f32,
    rows: usize,
    window_start_s: f32,
    window_end_s: f32,
    axial_min_mps: f32,
    axial_max_mps: f32,
    thrust_to_weight: f32,
    slope_per_mps: f32,
}

fn main() {
    let args = Args::parse();
    let window = Window {
        skip_s: args.skip_s,
        max_tilt_deg: args.max_tilt_deg,
        max_axial_mps: args.max_axial_mps,
    };
    let mut runs_out = Output::new(args.format, RUN_HEADER);
    if let Some(header) = runs_out.header() {
        println!("{header}");
    }
    let mut failed = false;
    let mut runs = Vec::new();
    for path in &args.captures {
        match read(path, &args.motors, &window) {
            Ok(run) => {
                let name = run_name(path);
                println!(
                    "{}",
                    runs_out.row(&name, &run_row(&name, &run), &run.fields())
                );
                runs.push(run);
            }
            Err(error) => {
                eprintln!("{}: {error}", path.display());
                failed = true;
            }
        }
    }
    match fits(&runs) {
        Some(fits) => print_fits(args.format, &fits),
        None => {
            eprintln!("no fit: needs two runs at different commands");
            failed = true;
        }
    }
    if failed {
        process::exit(1);
    }
}

fn read(path: &Path, motors: &[usize], window: &Window) -> Result<Run, RunError> {
    let capture = read_capture(BufReader::new(File::open(path)?))?;
    Run::from_capture(&capture, motors, window)
}

impl Run {
    /// The liftoff in `capture` of the `motors` stepped together, read in `window`.
    fn from_capture(
        capture: &[CapturedExchange],
        motors: &[usize],
        window: &Window,
    ) -> Result<Self, RunError> {
        let command = |row: &CapturedExchange| {
            motors.iter().map(|&m| row.channels[m]).sum::<f32>() / motors.len() as f32
        };
        // The first row off the ground after one on it: RealFlight's reset reads airborne for
        // a row or two before the model settles on the ground.
        let liftoff = capture
            .windows(2)
            .position(|pair| pair[0].state.is_touching_ground && !pair[1].state.is_touching_ground)
            .map(|before| before + 1)
            .ok_or(RunError::NeverAirborne)?;
        let step = (1..=liftoff)
            .rev()
            .find(|&i| command(&capture[i]) > command(&capture[i - 1]))
            .ok_or(RunError::NoStep)?;
        let level = command(&capture[step]);
        let step_s = capture[step].state.current_physics_time_s;
        let mut points = Vec::new();
        for row in capture[step..]
            .iter()
            .take_while(|row| command(row) == level)
        {
            let after_s = row.state.current_physics_time_s - step_s;
            if after_s < window.skip_s {
                continue;
            }
            // Up the thrust axis (RealFlight's body z, down): the prop's inflow at any tilt.
            let axial_mps = -row.state.velocity_body_mps.z;
            if tilt_deg(row) >= window.max_tilt_deg || axial_mps >= window.max_axial_mps {
                break;
            }
            if row.state.is_touching_ground {
                continue;
            }
            let thrust_to_weight = -row.state.acceleration_body_mps2.z / GRAVITY;
            points.push((after_s, axial_mps, thrust_to_weight));
        }
        if points.len() < MIN_ROWS {
            return Err(RunError::ShortWindow {
                command: level,
                rows: points.len(),
            });
        }
        let axials = || points.iter().map(|&(_, axial_mps, _)| axial_mps);
        let (slope_per_mps, thrust_to_weight) =
            line_fit(points.iter().map(|&(_, axial_mps, ttw)| (axial_mps, ttw)));
        Ok(Self {
            command: level,
            rows: points.len(),
            window_start_s: points[0].0,
            window_end_s: points[points.len() - 1].0,
            axial_min_mps: axials().fold(f32::INFINITY, f32::min),
            axial_max_mps: axials().fold(f32::NEG_INFINITY, f32::max),
            thrust_to_weight,
            slope_per_mps,
        })
    }

    /// The run's figures for CSV and JSON.
    fn fields(&self) -> Fields {
        vec![
            ("command".to_owned(), json_number(self.command)),
            ("rows".to_owned(), self.rows.into()),
            (
                "window_start_s".to_owned(),
                json_number(self.window_start_s),
            ),
            ("window_end_s".to_owned(), json_number(self.window_end_s)),
            ("axial_min_mps".to_owned(), json_number(self.axial_min_mps)),
            ("axial_max_mps".to_owned(), json_number(self.axial_max_mps)),
            (
                "thrust_to_weight".to_owned(),
                json_number(self.thrust_to_weight),
            ),
            ("slope_per_mps".to_owned(), json_number(self.slope_per_mps)),
        ]
    }
}

/// How far the body's up axis is from vertical, `acos(cos roll · cos pitch)`, in degrees, from
/// RealFlight's own angles.
fn tilt_deg(row: &CapturedExchange) -> f32 {
    let cos_tilt =
        row.state.roll_deg.to_radians().cos() * row.state.inclination_deg.to_radians().cos();
    cos_tilt.clamp(-1.0, 1.0).acos().to_degrees()
}

/// The least-squares line through `points` (x, y), as (slope, intercept); slope 0 through
/// their mean when every x is the same.
fn line_fit(points: impl Iterator<Item = (f32, f32)> + Clone) -> (f32, f32) {
    let count = points.clone().count() as f64;
    let mean = |pick: fn((f32, f32)) -> f32| {
        points.clone().map(|p| f64::from(pick(p))).sum::<f64>() / count
    };
    let (mean_x, mean_y) = (mean(|(x, _)| x), mean(|(_, y)| y));
    let (sxy, sxx) = points.fold((0.0, 0.0), |(sxy, sxx), (x, y)| {
        let dx = f64::from(x) - mean_x;
        (sxy + dx * (f64::from(y) - mean_y), sxx + dx * dx)
    });
    if sxx == 0.0 {
        return (0.0, mean_y as f32);
    }
    let slope = sxy / sxx;
    (slope as f32, (mean_y - slope * mean_x) as f32)
}

/// A fit of T/W = (c / `hover_command`)^`exponent` over the runs.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Fit {
    exponent: f32,
    hover_command: f32,
    rms_log_residual: f32,
}

impl Fit {
    /// The `thrust_curve_exponent` that makes thrust linear in the setpoint: 1/n.
    fn thrust_curve_exponent(&self) -> f32 {
        1.0 / self.exponent
    }

    fn fields(&self) -> Fields {
        vec![
            ("exponent".to_owned(), json_number(self.exponent)),
            ("hover_command".to_owned(), json_number(self.hover_command)),
            (
                "rms_log_residual".to_owned(),
                json_number(self.rms_log_residual),
            ),
            (
                "thrust_curve_exponent".to_owned(),
                json_number(self.thrust_curve_exponent()),
            ),
        ]
    }
}

/// The free, linear, and quadratic fits over `runs`; none without two distinct commands.
fn fits(runs: &[Run]) -> Option<[(&'static str, Fit); 3]> {
    // ln T/W = n·ln c − n·ln c_hover.
    let logs: Vec<(f32, f32)> = runs
        .iter()
        .map(|run| (run.command.ln(), run.thrust_to_weight.ln()))
        .collect();
    let distinct = logs.iter().any(|&(ln_c, _)| ln_c != logs[0].0);
    if logs.is_empty() || !distinct || logs.iter().any(|&(c, f)| !c.is_finite() || !f.is_finite()) {
        return None;
    }
    let (exponent, intercept) = line_fit(logs.iter().copied());
    let free = fit_with(&logs, exponent, (-intercept / exponent).exp());
    Some([
        ("free", free),
        ("linear", fixed_fit(&logs, 1.0)),
        ("quadratic", fixed_fit(&logs, 2.0)),
    ])
}

/// The fit through `logs` with its exponent fixed: `ln c_hover` is the mean of
/// `ln c − ln T/W / n`.
fn fixed_fit(logs: &[(f32, f32)], exponent: f32) -> Fit {
    let ln_hover = logs
        .iter()
        .map(|&(ln_c, ln_f)| ln_c - ln_f / exponent)
        .sum::<f32>()
        / logs.len() as f32;
    fit_with(logs, exponent, ln_hover.exp())
}

/// A [`Fit`] of `exponent` and `hover_command`, with its rms log residual over `logs`.
fn fit_with(logs: &[(f32, f32)], exponent: f32, hover_command: f32) -> Fit {
    let ln_hover = hover_command.ln();
    let residuals = logs
        .iter()
        .map(|&(ln_c, ln_f)| ln_f - exponent * (ln_c - ln_hover));
    Fit {
        exponent,
        hover_command,
        rms_log_residual: lapwing_tools::stats::rms(residuals),
    }
}

/// The run table's header and separator, one column per [`run_row`] cell.
const RUN_HEADER: &str =
    "| Run | Command | Rows | Window after step | Axial speed | T/W at zero axial speed | Slope |
|---|---|---|---|---|---|---|";

/// One run table row, in [`RUN_HEADER`]'s order.
fn run_row(name: &str, run: &Run) -> String {
    format!(
        "| {name} | {:.3} | {} | {:.3}–{:.3} s | {:+.2}..{:+.2} m/s | {:.3} | {:+.3} per m/s |",
        run.command,
        run.rows,
        run.window_start_s,
        run.window_end_s,
        run.axial_min_mps,
        run.axial_max_mps,
        run.thrust_to_weight,
        run.slope_per_mps,
    )
}

/// The fit table's header and separator, one column per [`fit_row`] cell.
const FIT_HEADER: &str = "| Fit | n | Hover command | RMS log residual | Linearizing exponent |
|---|---|---|---|---|";

/// One fit table row, in [`FIT_HEADER`]'s order.
fn fit_row(name: &str, fit: &Fit) -> String {
    format!(
        "| {name} | {:.3} | {:.3} | {:.3} | {:.3} |",
        fit.exponent,
        fit.hover_command,
        fit.rms_log_residual,
        fit.thrust_curve_exponent(),
    )
}

/// The fit table in `format`, below the run table.
fn print_fits(format: Format, fits: &[(&'static str, Fit)]) {
    let mut out = Output::new(format, FIT_HEADER);
    if format != Format::Json {
        println!();
    }
    if let Some(header) = out.header() {
        println!("{header}");
    }
    for (name, fit) in fits {
        println!("{}", out.row(name, &fit_row(name, fit), &fit.fields()));
    }
}
