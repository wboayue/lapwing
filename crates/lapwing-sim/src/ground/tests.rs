use approx::assert_relative_eq;
use assert2::check;

use super::*;

const H: f32 = 0.001;

const GROUND: Ground = Ground {
    mass_kg: 1.0,
    friction: 0.5,
    rest: UnitQuaternion::new_unchecked(lapwing::nalgebra::Quaternion::new(1.0, 0.0, 0.0, 0.0)),
};

fn weight_n() -> f32 {
    GROUND.mass_kg * GRAVITY
}

#[test]
fn airborne_body_is_untouched() {
    let airborne = Body {
        position_ned_m: Vec3::new(0.0, 0.0, -0.01),
        velocity_ned_mps: Vec3::new(1.0, 0.0, 2.0),
        ..Body::default()
    };
    let mut body = airborne.clone();
    check!(!contact(&mut body, &GROUND, 0.0, H));
    check!(body == airborne);
}

#[test]
fn touching_down_stops_the_sink_and_levels() {
    let mut body = Body {
        position_ned_m: Vec3::new(3.0, 4.0, 0.02),
        velocity_ned_mps: Vec3::new(0.0, 0.0, 1.5),
        attitude: UnitQuaternion::from_euler_angles(0.1, -0.05, 1.0),
        angular_velocity_radps: Vec3::new(0.3, 0.2, 0.1),
        ..Body::default()
    };
    check!(contact(&mut body, &GROUND, 0.5 * weight_n(), H));
    check!(body.position_ned_m == Vec3::new(3.0, 4.0, 0.0));
    check!(body.velocity_ned_mps == Vec3::zeros());
    check!(body.angular_velocity_radps == Vec3::zeros());
    let (roll_rad, pitch_rad, heading_rad) = euler_angles(&body.attitude);
    check!(roll_rad.abs() < 1e-6);
    check!(pitch_rad.abs() < 1e-6);
    assert_relative_eq!(heading_rad, 1.0, epsilon = 1e-5);
}

#[test]
fn lift_above_weight_lifts_off() {
    let mut body = Body {
        position_ned_m: Vec3::new(0.0, 0.0, 0.001),
        velocity_ned_mps: Vec3::new(0.0, 0.0, -0.2),
        ..Body::default()
    };
    check!(!contact(&mut body, &GROUND, 1.1 * weight_n(), H));
    check!(body.position_ned_m.z == 0.0);
    // Climbing (NED −z) is kept.
    check!(body.velocity_ned_mps.z == -0.2);
}

#[test]
fn friction_slows_and_stops_a_slide() {
    // (lift as a fraction of weight, initial speed m/s, speed after one step)
    let slowdown = GROUND.friction * GRAVITY * H;
    let cases = [
        (0.0, 1.0, 1.0 - slowdown),
        (0.5, 1.0, 1.0 - 0.5 * slowdown),
        (0.0, 0.5 * slowdown, 0.0),
    ];
    for (lift, speed_mps, expected_mps) in cases {
        let mut body = Body {
            velocity_ned_mps: Vec3::new(0.6, 0.8, 0.0) * speed_mps,
            ..Body::default()
        };
        check!(contact(&mut body, &GROUND, lift * weight_n(), H));
        assert_relative_eq!(body.velocity_ned_mps.norm(), expected_mps, epsilon = 1e-6);
    }
}

/// A body resting within 90° of its rest attitude is leveled; past 90° it lies on its back,
/// rolled 180° from the rest attitude; either way its heading is kept (#986).
#[test]
fn a_body_past_90_degrees_rests_on_its_back() {
    let nose_up = UnitQuaternion::from_euler_angles(0.0, core::f32::consts::FRAC_PI_2, 0.0);
    let tailsitter = Ground {
        rest: nose_up,
        ..GROUND
    };
    // (ground, attitude as roll, pitch, heading in degrees from the rest, on its back)
    let cases = [
        (GROUND, (178.0, 0.0, 30.0), true),
        (GROUND, (-178.0, 3.0, -60.0), true),
        (GROUND, (89.0, 0.0, 30.0), false),
        (GROUND, (91.0, 0.0, 30.0), true),
        (GROUND, (0.0, 89.0, 30.0), false),
        (GROUND, (0.0, -91.0, 30.0), true),
        (GROUND, (20.0, -10.0, 30.0), false),
        (tailsitter, (5.0, 0.0, 30.0), false),
        (tailsitter, (95.0, 0.0, 30.0), true),
    ];
    for (ground, (roll_deg, pitch_deg, heading_deg), on_its_back) in cases {
        let from_rest = UnitQuaternion::from_euler_angles(
            f32::to_radians(roll_deg),
            f32::to_radians(pitch_deg),
            f32::to_radians(heading_deg),
        );
        let mut body = Body {
            attitude: from_rest * ground.rest,
            angular_velocity_radps: Vec3::new(1.0, -2.0, 0.5),
            ..Body::default()
        };
        check!(contact(&mut body, &ground, 0.0, H));
        let rested = body.attitude * ground.rest.inverse();
        let (roll_rad, pitch_rad, heading_rad) = euler_angles(&rested);
        let expected_roll_rad = if on_its_back {
            core::f32::consts::PI
        } else {
            0.0
        };
        let case = (roll_deg, pitch_deg, heading_deg);
        check!(
            (roll_rad.abs() - expected_roll_rad).abs() < 1e-4,
            "{case:?}: roll {roll_rad}"
        );
        check!(pitch_rad.abs() < 1e-4, "{case:?}: pitch {pitch_rad}");
        check!((tilt_cosine(&rested) < 0.0) == on_its_back, "{case:?}");
        check!(body.angular_velocity_radps == Vec3::zeros(), "{case:?}");
        if !on_its_back || pitch_deg.abs() < 90.0 {
            // Rolled over (not pitched past vertical), the heading is the one it came down on.
            let heading_error_rad = lapwing::wrap_angle(heading_rad - heading_deg.to_radians());
            check!(
                heading_error_rad.abs() < 1e-4,
                "{case:?}: heading {heading_rad}"
            );
        }
    }
}
