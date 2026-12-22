use approx::assert_relative_eq;
use assert2::{assert, check};

use lapwing_sitl_realflight::realflight_bridge::SimulatorState;

use super::*;

/// The synthetic model's hover command and inflow loss (T/W per m/s of climb).
const HOVER_COMMAND: f32 = 0.6;
const INFLOW_PER_MPS: f32 = 0.08;
/// Exchange period, in s.
const DT_S: f32 = 0.004;
/// When the synthetic model starts to tip after the step, and how fast, in s and deg/s.
const TIP_AFTER_S: f32 = 0.15;
const TIP_DEGPS: f32 = 40.0;

const WINDOW: Window = Window {
    skip_s: 0.04,
    max_tilt_deg: 3.0,
    max_axial_mps: 2.0,
};

/// A liftoff capture: motors 0 and 1 at 0.5 on the ground for 1 s, then at `command`, thrust
/// going as (command / [`HOVER_COMMAND`])^`exponent` less the inflow loss, for 1 s.
fn liftoff(command: f32, exponent: f32) -> Vec<CapturedExchange> {
    let mut rows = Vec::new();
    let mut climb_mps = 0.0;
    let mut on_ground = true;
    for i in 0..500 {
        let t_s = i as f32 * DT_S;
        let after_s = t_s - 1.0;
        let motor = if after_s < 0.0 { 0.5 } else { command };
        let static_ttw = (motor / HOVER_COMMAND).powf(exponent);
        let ttw = static_ttw - INFLOW_PER_MPS * climb_mps;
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

#[test]
fn reads_thrust_at_zero_climb_through_the_inflow_loss() {
    for (command, exponent) in [(0.7, 2.0), (0.9, 2.0), (0.8, 1.0)] {
        let capture = liftoff(command, exponent);
        assert!(let Ok(run) = Run::from_capture(&capture, &[0, 1], &WINDOW));
        check!(run.command == command);
        assert_relative_eq!(
            run.thrust_to_weight,
            (command / HOVER_COMMAND).powf(exponent),
            max_relative = 1e-3
        );
        assert_relative_eq!(run.slope_per_mps, -INFLOW_PER_MPS, max_relative = 1e-2);
        // The window opens past the spin-up and closes before the tip passes 3°.
        check!(run.window_start_s >= WINDOW.skip_s);
        check!(run.window_end_s < TIP_AFTER_S + 3.0 / TIP_DEGPS);
        check!(run.axial_min_mps >= 0.0);
    }
}

#[test]
fn skips_the_resets_airborne_rows() {
    let mut capture = liftoff(0.8, 2.0);
    for row in &mut capture[..2] {
        row.state.is_touching_ground = false;
    }
    assert!(let Ok(run) = Run::from_capture(&capture, &[0, 1], &WINDOW));
    check!(run.command == 0.8);
}

#[test]
fn window_closes_on_climb() {
    let capture = liftoff(0.8, 2.0);
    let window = Window {
        max_axial_mps: 1.0,
        ..WINDOW
    };
    assert!(let Ok(run) = Run::from_capture(&capture, &[0, 1], &window));
    check!(run.axial_max_mps < 1.0);
    check!(run.window_end_s < TIP_AFTER_S);
}

#[test]
fn rejects_a_capture_that_never_lifts_off() {
    // Below hover: thrust never carries the weight.
    let capture = liftoff(0.55, 2.0);
    assert!(let Err(RunError::NeverAirborne) = Run::from_capture(&capture, &[0, 1], &WINDOW));
}

#[test]
fn rejects_a_liftoff_with_no_step() {
    let mut capture = liftoff(0.8, 2.0);
    for row in &mut capture {
        row.channels[0] = 0.8;
        row.channels[1] = 0.8;
    }
    assert!(let Err(RunError::NoStep) = Run::from_capture(&capture, &[0, 1], &WINDOW));
}

#[test]
fn rejects_a_window_too_short_to_fit() {
    let capture = liftoff(0.8, 2.0);
    let window = Window {
        skip_s: TIP_AFTER_S + 0.07,
        ..WINDOW
    };
    assert!(let Err(RunError::ShortWindow { rows, .. }) = Run::from_capture(&capture, &[0, 1], &window)
    );
    check!(rows < MIN_ROWS);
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
        thrust_to_weight,
        slope_per_mps: 0.0,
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
        assert!(let Some(&(_, other)) = fits
                .iter()
                .find(|(name, _)| *name != exact && *name != "free")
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
