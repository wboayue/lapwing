use approx::assert_relative_eq;
use assert2::check;

use super::*;
use crate::guidance::copter::{CopterGuidanceConfig, DEFAULT_RIGHTING_THRUST};
use crate::nalgebra::UnitQuaternion;
use crate::{AltitudeHoldCommand, ControlInput, FlightRegime, Guidance, Setpoint, Vec3};

/// Long enough that the first tick's sink rate reaches `speed_mps` at the default
/// `descent_accel_mps2` (1 m/s²).
const DT: f32 = 1.0;

fn descend(cut_thrust: bool) -> ControlInput {
    ControlInput::Descend(DescendCommand { cut_thrust })
}

/// A vehicle 10 m up, level, climbing at `climb_mps` (up positive).
fn climbing(climb_mps: f32) -> VehicleState {
    VehicleState {
        position_m: Vec3::new(0.0, 0.0, 10.0),
        velocity_mps: Vec3::new(0.0, 0.0, climb_mps),
        ..Default::default()
    }
}

fn attitude(setpoint: Setpoint) -> AttitudeSetpoint {
    match setpoint {
        Setpoint::Attitude(attitude) => attitude,
        other => panic!("expected an attitude setpoint, got {other:?}"),
    }
}

/// The linear thrust asking for `accel_mps2` (up positive) on `hover_thrust`, level.
fn thrust_for(hover_thrust: f32, accel_mps2: f32) -> f32 {
    hover_thrust * (GRAVITY + accel_mps2) / GRAVITY
}

/// One row per climb rate: the climb-rate loop's acceleration (its D gain times the error to
/// the default 1 m/s sink), held to ±`max_accel_mps2` (2 m/s²) about hover, and the thrust
/// flagged when held.
#[test]
fn flies_the_sink_rate_on_the_climb_rate_within_the_band() {
    let config = CopterGuidanceConfig::default();
    let hover = config.altitude.hover_thrust;
    let d = config.altitude.gains.d;
    // (what, climb m/s, cut, acceleration asked m/s², held)
    let rows = [
        ("on the sink rate", -1.0, false, 0.0, false),
        ("sinking a little slow", -0.8, false, -0.2 * d, false),
        ("level", 0.0, false, -2.0, true),
        ("sinking far too fast", -3.0, false, 2.0, true),
        ("no climb rate", f32::NAN, false, 0.0, false),
        ("a cut on the sink rate", -1.0, true, -2.0, true),
        ("a cut sinking far too fast", -3.0, true, -2.0, true),
    ];
    for (what, climb_mps, cut, accel_mps2, held) in rows {
        let mut guidance = CopterGuidance::new(config);
        let state = climbing(climb_mps);
        let setpoint = attitude(guidance.guide(DT, FlightRegime::Copter, &descend(cut), &state));
        check!(
            (setpoint.thrust - thrust_for(hover, accel_mps2)).abs() < 1e-5,
            "{what}: thrust {}",
            setpoint.thrust
        );
        check!(guidance.saturation().thrust == held, "{what}");
        check!(
            setpoint.roll_rad == 0.0 && setpoint.pitch_rad == 0.0,
            "{what}"
        );
        check!(!setpoint.idle, "{what}");
    }
}

#[test]
fn speeds_up_to_the_sink_rate_at_the_descent_acceleration() {
    let config = CopterGuidanceConfig::default();
    let mut guidance = CopterGuidance::new(config);
    let dt = 0.1;
    // Level: the error to the sink rate asked is the rate itself, 0.1 m/s on the first tick.
    let level = climbing(0.0);
    let setpoint = attitude(guidance.guide(dt, FlightRegime::Copter, &descend(false), &level));
    let asked_mps2 = -config.altitude.gains.d * config.descent_accel_mps2 * dt;
    assert_relative_eq!(
        setpoint.thrust,
        thrust_for(config.altitude.hover_thrust, asked_mps2),
        epsilon = 1e-5
    );
}

#[test]
fn descends_about_the_hover_the_altitude_loop_trimmed() {
    let config = CopterGuidanceConfig::default();
    let mut guidance = CopterGuidance::new(config);
    let hold = ControlInput::AltitudeHold(AltitudeHoldCommand::default());
    // Held below its target, the altitude loop's integral builds a trim above `hover_thrust`.
    let mut state = climbing(0.0);
    guidance.guide(0.01, FlightRegime::Copter, &hold, &state);
    state.position_m.z -= 0.5;
    for _ in 0..200 {
        guidance.guide(0.01, FlightRegime::Copter, &hold, &state);
    }
    let trimmed = guidance.altitude.hover_thrust(&config.altitude);
    check!(trimmed > config.altitude.hover_thrust);
    let on_rate = climbing(-1.0);
    let setpoint = attitude(guidance.guide(DT, FlightRegime::Copter, &descend(false), &on_rate));
    assert_relative_eq!(setpoint.thrust, trimmed, epsilon = 1e-5);
    // Leaving the descend forgets it: the next starts from the hover of its time.
    guidance.guide(DT, FlightRegime::Copter, &hold, &on_rate);
    check!(guidance.descend == DescendState::default());
}

#[test]
fn holds_the_heading_it_starts_with() {
    let mut guidance = CopterGuidance::new(CopterGuidanceConfig::default());
    let mut state = climbing(-1.0);
    state.heading_rad = 1.0;
    state.attitude = UnitQuaternion::from_euler_angles(0.0, 0.0, 1.0);
    guidance.prime(&state);
    let setpoint = attitude(guidance.guide(DT, FlightRegime::Copter, &descend(false), &state));
    assert_relative_eq!(setpoint.heading_rad, 1.0, epsilon = 1e-5);
}

/// The tilt boost stops at `max_tilt_boost` (a 30° tilt's): past 30° the thrust is a 30°
/// tilt's, so a vehicle tipping on the ground isn't pushed over.
#[test]
fn boosts_the_thrust_for_tilt_up_to_30_degrees() {
    let config = CopterGuidanceConfig::default();
    let on_rate_thrust = |roll_deg: f32| {
        let mut guidance = CopterGuidance::new(config);
        let state = VehicleState {
            attitude: UnitQuaternion::from_euler_angles(roll_deg.to_radians(), 0.0, 0.0),
            ..climbing(-1.0)
        };
        attitude(guidance.guide(DT, FlightRegime::Copter, &descend(false), &state)).thrust
    };
    let level = on_rate_thrust(0.0);
    // (roll in degrees, boost expected)
    let rows = [
        (0.0_f32, 1.0),
        (20.0, 1.0 / 20.0_f32.to_radians().cos()),
        (45.0, DEFAULT_DESCEND_MAX_TILT_BOOST),
        (60.0, DEFAULT_DESCEND_MAX_TILT_BOOST),
    ];
    for (roll_deg, boost) in rows {
        assert_relative_eq!(on_rate_thrust(roll_deg), level * boost, epsilon = 1e-5);
    }
}

/// Tipped past the tilt boost's fade, a descend on its sink rate holds the righting thrust
/// (0.12 by default), and a thrust cut doesn't: a vehicle tipped over on the ground stops its
/// motors.
#[test]
fn rights_past_the_fade_except_on_a_thrust_cut() {
    let thrust = |roll_deg: f32, cut_thrust| {
        let mut guidance = CopterGuidance::new(CopterGuidanceConfig::default());
        let state = VehicleState {
            attitude: UnitQuaternion::from_euler_angles(roll_deg.to_radians(), 0.0, 0.0),
            ..climbing(-1.0)
        };
        attitude(guidance.guide(DT, FlightRegime::Copter, &descend(cut_thrust), &state)).thrust
    };
    // (roll in degrees, cutting thrust, expected thrust)
    let rows = [
        (150.0_f32, false, DEFAULT_RIGHTING_THRUST),
        (90.0, false, DEFAULT_RIGHTING_THRUST),
        (150.0, true, 0.0),
        (90.0, true, 0.0), // the fade's last sliver: about 5e-7
    ];
    for (roll_deg, cut_thrust, expected) in rows {
        let thrust = thrust(roll_deg, cut_thrust);
        check!(
            (thrust - expected).abs() < 1e-5,
            "{roll_deg}° cut {cut_thrust}: {thrust}"
        );
    }
}

#[test]
fn rejects_each_field_out_of_range() {
    let speed = |speed_mps| DescendConfig {
        speed_mps,
        ..Default::default()
    };
    let accel = |max_accel_mps2| DescendConfig {
        max_accel_mps2,
        ..Default::default()
    };
    // (field, config)
    let boost = |max_tilt_boost| DescendConfig {
        max_tilt_boost,
        ..Default::default()
    };
    let rows = [
        ("max_tilt_boost", boost(0.99)),
        ("max_tilt_boost", boost(f32::INFINITY)),
        ("speed_mps", speed(0.0)),
        ("speed_mps", speed(f32::NAN)),
        ("max_accel_mps2", accel(0.0)),
        ("max_accel_mps2", accel(GRAVITY)),
        ("max_accel_mps2", accel(f32::NAN)),
    ];
    for (field, config) in rows {
        let error = config.validate().expect_err(field).to_string();
        check!(error.starts_with(field), "{error}");
    }
    check!(DescendConfig::default().validate().is_ok());
}
