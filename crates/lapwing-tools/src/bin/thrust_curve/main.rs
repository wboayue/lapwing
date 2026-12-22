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
//! (the eXplora's is) reads its thrust axis. Open loop, the model tips within a second, so only
//! the liftoff **window** counts: airborne rows from liftoff up to the first row tilted
//! `--max-tilt-deg` (from RealFlight's level, so a model resting nose up on its gear starts
//! tilted) or moving `--max-axial-mps` up the thrust axis.
//!
//! In that window two things move the thrust at once: the motors still spinning up (0.03 s to
//! 0.14 s to 63% on RealFlight's models), and the prop's inflow, which takes thrust away the
//! faster the model climbs along its thrust axis. A model that climbs hard in the spin-up (a
//! light quadplane at full command) confounds the two when either is read alone, so the window
//! is fitted to both: T/W(t) = T − B·e^(−t/τ) − k·v, where t is the time after the step and v
//! the axial speed. τ is searched over [`SPIN_UP_GRID_S`], and T, B, and k fitted by least
//! squares at each; the τ with the smallest residual wins. T is the static thrust-to-weight
//! once spun up, at zero inflow.
//!
//! - **Runs:** per capture, the step's command, the window's rows, its span after the step, its
//!   axial speed range, the spin-up time constant τ, the static T/W, the inflow loss k (T/W per
//!   m/s), and the fit's rms residual (T/W).
//! - **Fits** over the runs, of T/W = (c / c_hover)^n: the free log-log fit, and with n fixed
//!   at 1 (linear) and 2 (quadratic). Each gives n, `c_hover` (the command whose thrust is the
//!   weight), the rms of its log residuals, and `1/n`, the `thrust_curve_exponent` that
//!   linearizes thrust in the setpoint. Two runs at different commands at least.
//!
//! CSV and JSON (`lapwing_tools::report`) name the run columns `run` (the file stem),
//! `command`, `rows`, `window_start_s`, `window_end_s`, `axial_min_mps`, `axial_max_mps`,
//! `spin_up_s`, `thrust_to_weight`, `inflow_per_mps`, and `rms_residual`, and the fit columns `run` (`free`, `linear`,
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
    /// The tilt from RealFlight's level that closes the window, in degrees.
    #[arg(long, default_value_t = 15.0)]
    max_tilt_deg: f32,
    /// The speed up the thrust axis (body z) that closes the window, in m/s.
    #[arg(long, default_value_t = 3.0)]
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
    max_tilt_deg: f32,
    max_axial_mps: f32,
}

/// The fewest clean rows a window fits its three terms through.
const MIN_ROWS: usize = 8;

/// The spin-up time constants searched, in s: first, step, and last.
const SPIN_UP_GRID_S: (f32, f32, f32) = (0.005, 0.0025, 0.4);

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
    spin_up_s: f32,
    thrust_to_weight: f32,
    inflow_per_mps: f32,
    rms_residual: f32,
}

fn main() {
    let args = Args::parse();
    let window = Window {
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
        // The first row off the ground after one on it with the motors running: RealFlight's
        // reset reads airborne for a row or two, and can bounce, before the model settles.
        let liftoff = capture
            .windows(2)
            .position(|pair| {
                pair[0].state.is_touching_ground
                    && !pair[1].state.is_touching_ground
                    && command(&pair[1]) > 0.0
            })
            .map(|before| before + 1)
            .ok_or(RunError::NeverAirborne)?;
        let step = (1..=liftoff)
            .rev()
            .find(|&i| command(&capture[i]) > command(&capture[i - 1]))
            .ok_or(RunError::NoStep)?;
        let level = command(&capture[step]);
        let step_s = capture[step].state.current_physics_time_s;
        let mut points = Vec::new();
        for row in capture[liftoff..]
            .iter()
            .take_while(|row| command(row) == level)
        {
            // Up the thrust axis (RealFlight's body z, down): the prop's inflow at any tilt.
            let axial_mps = -row.state.velocity_body_mps.z;
            if tilt_deg(row) >= window.max_tilt_deg || axial_mps >= window.max_axial_mps {
                break;
            }
            if row.state.is_touching_ground {
                continue;
            }
            points.push(Point {
                after_s: row.state.current_physics_time_s - step_s,
                axial_mps,
                thrust_to_weight: -row.state.acceleration_body_mps2.z / GRAVITY,
            });
        }
        if points.len() < MIN_ROWS {
            return Err(RunError::ShortWindow {
                command: level,
                rows: points.len(),
            });
        }
        let spin_up = spin_up_fit(&points);
        let axials = || points.iter().map(|point| point.axial_mps);
        Ok(Self {
            command: level,
            rows: points.len(),
            window_start_s: points[0].after_s,
            window_end_s: points[points.len() - 1].after_s,
            axial_min_mps: axials().fold(f32::INFINITY, f32::min),
            axial_max_mps: axials().fold(f32::NEG_INFINITY, f32::max),
            spin_up_s: spin_up.time_constant_s,
            thrust_to_weight: spin_up.thrust_to_weight,
            inflow_per_mps: spin_up.inflow_per_mps,
            rms_residual: spin_up.rms_residual,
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
            ("spin_up_s".to_owned(), json_number(self.spin_up_s)),
            (
                "thrust_to_weight".to_owned(),
                json_number(self.thrust_to_weight),
            ),
            (
                "inflow_per_mps".to_owned(),
                json_number(self.inflow_per_mps),
            ),
            ("rms_residual".to_owned(), json_number(self.rms_residual)),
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

/// One airborne row of a liftoff window.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Point {
    /// Seconds after the step.
    after_s: f32,
    /// Speed up the thrust axis, in m/s.
    axial_mps: f32,
    /// Body-z specific force over g.
    thrust_to_weight: f32,
}

/// A window's fit of T/W(t) = T − B·e^(−t/τ) − k·v (module docs).
#[derive(Debug, Clone, Copy, PartialEq)]
struct SpinUpFit {
    /// τ, in s.
    time_constant_s: f32,
    /// T: spun up, at zero inflow.
    thrust_to_weight: f32,
    /// k, T/W lost per m/s up the thrust axis.
    inflow_per_mps: f32,
    /// The rms of the fit's residuals, in T/W.
    rms_residual: f32,
}

/// The [`SpinUpFit`] over `points` whose τ on [`SPIN_UP_GRID_S`] leaves the smallest residual.
fn spin_up_fit(points: &[Point]) -> SpinUpFit {
    let (first_s, step_s, last_s) = SPIN_UP_GRID_S;
    let steps = ((last_s - first_s) / step_s).round() as usize;
    let mut best: Option<SpinUpFit> = None;
    for i in 0..=steps {
        let time_constant_s = first_s + step_s * i as f32;
        let Some(fit) = fit_at(points, time_constant_s) else {
            continue;
        };
        if best.is_none_or(|best| fit.rms_residual < best.rms_residual) {
            best = Some(fit);
        }
    }
    // A window too uniform to separate the terms at any τ reads as its mean, with no inflow.
    best.unwrap_or_else(|| {
        let (_, mean) = line_fit(points.iter().map(|p| (0.0, p.thrust_to_weight)));
        SpinUpFit {
            time_constant_s: f32::NAN,
            thrust_to_weight: mean,
            inflow_per_mps: 0.0,
            rms_residual: lapwing_tools::stats::rms(
                points.iter().map(|p| p.thrust_to_weight - mean),
            ),
        }
    })
}

/// The least-squares T, B, and k over `points` at spin-up `time_constant_s`: the regressors
/// 1, −e^(−t/τ), and −v. None when they're degenerate (a window with no spread in one).
fn fit_at(points: &[Point], time_constant_s: f32) -> Option<SpinUpFit> {
    let regressors = |p: &Point| {
        let decay = (-f64::from(p.after_s) / f64::from(time_constant_s)).exp();
        [1.0, -decay, -f64::from(p.axial_mps)]
    };
    // The normal equations, AᵀA·x = Aᵀy.
    let mut normal = [[0.0_f64; 3]; 3];
    let mut target = [0.0_f64; 3];
    for point in points {
        let row = regressors(point);
        for (i, &ri) in row.iter().enumerate() {
            target[i] += ri * f64::from(point.thrust_to_weight);
            for (j, &rj) in row.iter().enumerate() {
                normal[i][j] += ri * rj;
            }
        }
    }
    let solution = solve3(normal, target)?;
    let [thrust, _, inflow] = solution;
    let residuals = points.iter().map(|point| {
        let fitted: f64 = regressors(point)
            .iter()
            .zip(solution)
            .map(|(r, x)| r * x)
            .sum();
        (f64::from(point.thrust_to_weight) - fitted) as f32
    });
    Some(SpinUpFit {
        time_constant_s,
        thrust_to_weight: thrust as f32,
        inflow_per_mps: inflow as f32,
        rms_residual: lapwing_tools::stats::rms(residuals),
    })
}

/// `x` with `a·x = b`, by Gaussian elimination with partial pivoting; None when `a` is
/// singular (a pivot under 1e-12 of its column's scale).
fn solve3(mut a: [[f64; 3]; 3], mut b: [f64; 3]) -> Option<[f64; 3]> {
    let scale = a
        .iter()
        .flatten()
        .fold(0.0_f64, |most, v| most.max(v.abs()));
    for col in 0..3 {
        let pivot = (col..3).max_by(|&i, &j| a[i][col].abs().total_cmp(&a[j][col].abs()))?;
        if a[pivot][col].abs() <= 1e-12 * scale {
            return None;
        }
        a.swap(col, pivot);
        b.swap(col, pivot);
        for row in col + 1..3 {
            let factor = a[row][col] / a[col][col];
            for k in col..3 {
                a[row][k] -= factor * a[col][k];
            }
            b[row] -= factor * b[col];
        }
    }
    let mut x = [0.0; 3];
    for row in (0..3).rev() {
        let known: f64 = (row + 1..3).map(|k| a[row][k] * x[k]).sum();
        x[row] = (b[row] - known) / a[row][row];
    }
    Some(x)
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
    "| Run | Command | Rows | Window after step | Axial speed | Spin-up τ | Static T/W | Inflow loss | Fit rms |
|---|---|---|---|---|---|---|---|---|";

/// One run table row, in [`RUN_HEADER`]'s order.
fn run_row(name: &str, run: &Run) -> String {
    format!(
        "| {name} | {:.3} | {} | {:.3}–{:.3} s | {:+.2}..{:+.2} m/s | {:.3} s | {:.3} | {:.3} per m/s | {:.4} |",
        run.command,
        run.rows,
        run.window_start_s,
        run.window_end_s,
        run.axial_min_mps,
        run.axial_max_mps,
        run.spin_up_s,
        run.thrust_to_weight,
        run.inflow_per_mps,
        run.rms_residual,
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
