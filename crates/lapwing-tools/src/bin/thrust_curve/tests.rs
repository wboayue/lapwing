use approx::assert_relative_eq;
use assert2::{assert, check};

use lapwing_sitl_realflight::realflight_bridge::SimulatorState;

use super::*;

/// The synthetic model's hover command and inflow loss (T/W per m/s up the thrust axis).
const HOVER_COMMAND: f32 = 0.6;
const INFLOW_PER_MPS: f32 = 0.08;
/// Exchange period, in s.
const DT_S: f32 = 0.004;
/// The ground spin before the step.
const GROUND_COMMAND: f32 = 0.5;
/// When the synthetic model starts to tip after the step, and how fast, in s and deg/s.
const TIP_AFTER_S: f32 = 0.3;
const TIP_DEGPS: f32 = 40.0;

const WINDOW: Window = Window {
    max_tilt_deg: 15.0,
    max_axial_mps: 3.0,
};

/// A liftoff capture: motors 0 and 1 at [`GROUND_COMMAND`] on the ground for 1 s, then at
/// `command` for 1 s. Static thrust goes as (command / [`HOVER_COMMAND`])^`exponent`, reached
/// through a first-order spin-up of `spin_up_s`, less the inflow loss.
fn liftoff(command: f32, exponent: f32, spin_up_s: f32) -> Vec<CapturedExchange> {
    let static_at = |motor: f32| (motor / HOVER_COMMAND).powf(exponent);
    let mut rows = Vec::new();
    let mut climb_mps = 0.0;
    let mut on_ground = true;
    for i in 0..500 {
        let t_s = i as f32 * DT_S;
        let after_s = t_s - 1.0;
        let motor = if after_s < 0.0 {
            GROUND_COMMAND
        } else {
            command
        };
        let spun_ttw = if after_s < 0.0 {
            static_at(GROUND_COMMAND)
        } else {
            let start = static_at(GROUND_COMMAND);
            let end = static_at(command);
            end - (end - start) * (-after_s / spin_up_s).exp()
        };
        let ttw = spun_ttw - INFLOW_PER_MPS * climb_mps;
        if on_ground && ttw > 1.0 {
            on_ground = false;
        }
        let accel_mps2 = if on_ground {
            0.0
        } else {
            (ttw - 1.0) * GRAVITY
        };
        let tilt_deg = (after_s - TIP_AFTER_S).max(0.0) * TIP_DEGPS;
        let mut state = SimulatorState {
            current_physics_time_s: t_s,
            is_touching_ground: on_ground,
            roll_deg: tilt_deg,
            ..Default::default()
        };
        state.velocity_body_mps.z = -climb_mps;
        state.acceleration_body_mps2.z = if on_ground { -GRAVITY } else { -ttw * GRAVITY };
        let mut channels = [0.0; CHANNEL_COUNT];
        channels[0] = motor;
        channels[1] = motor;
        rows.push(CapturedExchange { state, channels });
        climb_mps += accel_mps2 * DT_S;
    }
    rows
}

/// Writes `rows` as a capture CSV named `name` in the temp directory, as
/// `channel-sweep-realflight` records one, and returns its path.
fn capture_file(name: &str, rows: &[CapturedExchange]) -> PathBuf {
    use lapwing_sitl_realflight::capture::{write_header, write_row};
    use lapwing_sitl_realflight::realflight_bridge::ControlInputs;
    let path = std::env::temp_dir().join(format!("thrust_curve-{}-{name}.csv", process::id()));
    let mut out = Vec::new();
    write_header(&mut out).expect("header");
    for row in rows {
        let control = ControlInputs {
            channels: row.channels,
        };
        write_row(&mut out, &row.state, &control).expect("row");
    }
    std::fs::write(&path, out).expect("capture written");
    path
}

#[test]
fn reads_a_capture_file_as_its_rows() {
    let capture = liftoff(0.9, 2.0, 0.05);
    let path = capture_file("liftoff", &capture);
    let read_run = read(&path, &[0, 1], &WINDOW);
    std::fs::remove_file(&path).expect("capture removed");
    assert!(let Ok(run) = read_run);
    assert!(let Ok(expected) = Run::from_capture(&capture, &[0, 1], &WINDOW));
    assert_relative_eq!(
        run.thrust_to_weight,
        expected.thrust_to_weight,
        max_relative = 1e-4
    );
    check!(run.rows == expected.rows);
}

#[test]
fn rejects_a_missing_capture_file() {
    let path = std::env::temp_dir().join(format!("thrust_curve-{}-missing.csv", process::id()));
    check!(matches!(
        read(&path, &[0, 1], &WINDOW),
        Err(RunError::Open(_))
    ));
}

#[test]
fn reads_static_thrust_through_the_spin_up_and_the_inflow_loss() {
    // (command, exponent, spin-up time constant in s): a slow spin-up on a slow liftoff, a
    // fast one on a hard climb.
    for (command, exponent, spin_up_s) in [
        (0.7, 2.0, 0.12),
        (0.9, 2.0, 0.03),
        (1.0, 1.8, 0.12),
        (0.8, 1.0, 0.05),
    ] {
        let capture = liftoff(command, exponent, spin_up_s);
        assert!(let Ok(run) = Run::from_capture(&capture, &[0, 1], &WINDOW));
        check!(run.command == command);
        assert_relative_eq!(
            run.thrust_to_weight,
            (command / HOVER_COMMAND).powf(exponent),
            max_relative = 2e-3
        );
        assert_relative_eq!(run.inflow_per_mps, INFLOW_PER_MPS, max_relative = 2e-2);
        assert_relative_eq!(run.spin_up_s, spin_up_s, epsilon = SPIN_UP_GRID_S.1);
        check!(run.rms_residual < 1e-3);
        // The window closes before the tip passes the limit or the climb its.
        check!(run.window_end_s < TIP_AFTER_S + WINDOW.max_tilt_deg / TIP_DEGPS);
        check!(run.axial_max_mps < WINDOW.max_axial_mps);
        check!(run.axial_min_mps >= 0.0);
    }
}

#[test]
fn window_closes_on_axial_speed() {
    let capture = liftoff(0.8, 2.0, 0.05);
    let window = Window {
        max_axial_mps: 1.0,
        ..WINDOW
    };
    assert!(let Ok(run) = Run::from_capture(&capture, &[0, 1], &window));
    check!(run.axial_max_mps < 1.0);
    check!(run.window_end_s < TIP_AFTER_S);
}

#[test]
fn skips_the_resets_airborne_rows() {
    let mut capture = liftoff(0.8, 2.0, 0.05);
    // Airborne, then a bounce off the ground with the motors still off.
    for row in &mut capture[..2] {
        row.state.is_touching_ground = false;
    }
    capture[4].state.is_touching_ground = false;
    for row in &mut capture[..10] {
        row.channels = [0.0; CHANNEL_COUNT];
    }
    assert!(let Ok(run) = Run::from_capture(&capture, &[0, 1], &WINDOW));
    check!(run.command == 0.8);
}

#[test]
fn skips_a_bounce_in_the_window() {
    let mut capture = liftoff(0.9, 2.0, 0.05);
    assert!(let Ok(clean) = Run::from_capture(&capture, &[0, 1], &WINDOW));
    // A row inside the window back on the ground, past the first rows the window starts on.
    let liftoff_row = capture
        .iter()
        .position(|row| !row.state.is_touching_ground)
        .expect("lifts off");
    capture[liftoff_row + 5].state.is_touching_ground = true;
    assert!(let Ok(bounced) = Run::from_capture(&capture, &[0, 1], &WINDOW));
    check!(bounced.rows == clean.rows - 1);
}

#[test]
fn rejects_a_capture_that_never_lifts_off() {
    // Below hover: thrust never carries the weight.
    let capture = liftoff(0.55, 2.0, 0.05);
    assert!(let Err(RunError::NeverAirborne) = Run::from_capture(&capture, &[0, 1], &WINDOW));
}

#[test]
fn rejects_a_liftoff_with_no_step() {
    let mut capture = liftoff(0.8, 2.0, 0.05);
    for row in &mut capture {
        row.channels[0] = 0.8;
        row.channels[1] = 0.8;
    }
    assert!(let Err(RunError::NoStep) = Run::from_capture(&capture, &[0, 1], &WINDOW));
}

#[test]
fn rejects_a_window_too_short_to_fit() {
    let capture = liftoff(0.8, 2.0, 0.05);
    let window = Window {
        max_axial_mps: 0.01,
        ..WINDOW
    };
    assert!(
        let Err(RunError::ShortWindow { rows, .. }) = Run::from_capture(&capture, &[0, 1], &window)
    );
    check!(rows < MIN_ROWS);
}

/// A window point at `after_s` with thrust `thrust_to_weight` and no axial speed.
fn still_point(after_s: f32, thrust_to_weight: f32) -> Point {
    Point {
        after_s,
        axial_mps: 0.0,
        thrust_to_weight,
    }
}

#[test]
fn a_window_too_uniform_to_separate_reads_its_mean() {
    // No axial speed and the spin-up long done: the inflow and decay terms can't be told apart
    // from the constant at any τ.
    let points: Vec<Point> = (0..10)
        .map(|i| {
            let wobble = if i % 2 == 0 { 0.01 } else { -0.01 };
            still_point(10.0 + i as f32 * 0.004, 1.2 + wobble)
        })
        .collect();
    let fit = spin_up_fit(&points);
    assert_relative_eq!(fit.thrust_to_weight, 1.2, max_relative = 1e-5);
    check!(fit.inflow_per_mps == 0.0);
    check!(fit.time_constant_s.is_nan());
    assert_relative_eq!(fit.rms_residual, 0.01, max_relative = 1e-3);
}

#[test]
fn solves_a_system_and_refuses_a_singular_one() {
    let a = [[2.0, 1.0, 0.0], [1.0, 3.0, 1.0], [0.0, 1.0, 4.0]];
    assert!(let Some(x) = solve3(a, [3.0, 5.0, 5.0]));
    for (got, want) in x.iter().zip([1.0, 1.0, 1.0]) {
        assert_relative_eq!(*got, want, epsilon = 1e-12);
    }
    // A zero first pivot is swapped for the row below it.
    let swapped = [[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]];
    check!(solve3(swapped, [2.0, 3.0, 4.0]) == Some([3.0, 2.0, 4.0]));
    let singular = [[1.0, 2.0, 3.0], [2.0, 4.0, 6.0], [0.0, 1.0, 1.0]];
    check!(solve3(singular, [1.0, 2.0, 3.0]).is_none());
}

#[test]
fn line_fit_recovers_a_line_and_flattens_a_single_x() {
    let (slope, intercept) = line_fit([(0.0, 1.0), (1.0, 3.0), (2.0, 5.0)].into_iter());
    assert_relative_eq!(slope, 2.0);
    assert_relative_eq!(intercept, 1.0);
    check!(line_fit([(1.0, 2.0), (1.0, 4.0)].into_iter()) == (0.0, 3.0));
}

/// A run at `command` reading T/W `thrust_to_weight`; the rest is unused by the fits.
fn run_at(command: f32, thrust_to_weight: f32) -> Run {
    Run {
        command,
        rows: MIN_ROWS,
        window_start_s: 0.04,
        window_end_s: 0.1,
        axial_min_mps: 0.0,
        axial_max_mps: 0.5,
        spin_up_s: 0.05,
        thrust_to_weight,
        inflow_per_mps: 0.0,
        rms_residual: 0.0,
    }
}

#[test]
fn fits_the_exponent_and_hover_command() {
    // (exponent the runs follow, the fixed fit expected to match exactly)
    for (exponent, exact) in [(2.0, "quadratic"), (1.0, "linear")] {
        let runs: Vec<Run> = [0.65, 0.75, 0.9, 1.0]
            .into_iter()
            .map(|c| run_at(c, (c / HOVER_COMMAND).powf(exponent)))
            .collect();
        assert!(let Some(fits) = fits(&runs));
        let (_, free) = fits[0];
        assert_relative_eq!(free.exponent, exponent, max_relative = 1e-4);
        assert_relative_eq!(free.hover_command, HOVER_COMMAND, max_relative = 1e-4);
        check!(free.rms_log_residual < 1e-5);
        assert_relative_eq!(
            free.thrust_curve_exponent(),
            1.0 / exponent,
            max_relative = 1e-4
        );
        assert!(let Some(&(_, fixed)) = fits.iter().find(|(name, _)| *name == exact));
        assert_relative_eq!(fixed.hover_command, HOVER_COMMAND, max_relative = 1e-4);
        check!(fixed.rms_log_residual < 1e-5);
        assert!(
            let Some(&(_, other)) = fits.iter().find(|(name, _)| *name != exact && *name != "free")
        );
        check!(other.rms_log_residual > 0.01);
    }
}

#[test]
fn no_fit_without_two_distinct_commands() {
    check!(fits(&[]).is_none());
    check!(fits(&[run_at(0.8, 1.7), run_at(0.8, 1.8)]).is_none());
    check!(fits(&[run_at(0.8, 1.7), run_at(0.9, -1.0)]).is_none());
}

#[test]
fn parses_only_real_channels() {
    check!(parse_channel("11") == Ok(11));
    check!(parse_channel("12").is_err());
    check!(parse_channel("x").is_err());
}

/// Each table row has a cell per header column, and CSV and JSON a field per figure.
#[test]
fn rows_fill_their_tables() {
    let columns = |table: &str| table.lines().next().expect("header").matches('|').count();
    let run = run_at(0.9, 2.25);
    check!(run_row("run", &run).matches('|').count() == columns(RUN_HEADER));
    check!(run.fields().len() == 10);
    let runs = [run_at(0.7, 1.36), run];
    assert!(let Some(fits) = fits(&runs));
    for (name, fit) in fits {
        check!(fit_row(name, &fit).matches('|').count() == columns(FIT_HEADER));
        check!(fit.fields().len() == 4);
    }
}
