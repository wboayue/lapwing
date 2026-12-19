use core::f32::consts::PI;

use approx::assert_relative_eq;

use super::*;
use crate::Vec3;

#[test]
fn saturation_clamps_to_range_and_maps_nan_to_neutral() {
    // (input, saturate_unit, saturate_throttle)
    let cases = [
        (0.0, 0.0, 0.0),
        (0.4, 0.4, 0.4),
        (-0.4, -0.4, 0.0),
        (1.7, 1.0, 1.0),
        (-4.6, -1.0, 0.0),
        (f32::INFINITY, 1.0, 1.0),
        (f32::NEG_INFINITY, -1.0, 0.0),
        (f32::NAN, 0.0, 0.0),
    ];
    for (input, unit, throttle) in cases {
        assert!(saturate_unit(input) == unit, "saturate_unit({input})");
        assert!(
            saturate_throttle(input) == throttle,
            "saturate_throttle({input})"
        );
    }
}

#[test]
fn saturate_symmetric_bounds_value_and_maps_nan_to_neutral() {
    // (value, limit, expected); a negative or NaN limit acts as 0.
    let cases = [
        (0.3, 0.5, 0.3),
        (0.9, 0.5, 0.5),
        (-0.9, 0.5, -0.5),
        (f32::INFINITY, 0.5, 0.5),
        (f32::NEG_INFINITY, 0.5, -0.5),
        (f32::NAN, 0.5, 0.0),
        (0.3, -1.0, 0.0),
        (0.3, f32::NAN, 0.0),
    ];
    for (value, limit, expected) in cases {
        assert!(
            saturate_symmetric(value, limit) == expected,
            "saturate_symmetric({value}, {limit})"
        );
    }
}

#[test]
fn clamp_symmetric_bounds_value_and_never_panics_on_a_bad_limit() {
    // (value, limit, expected); a negative or NaN limit acts as 0.
    let cases = [
        (0.5, 1.0, 0.5),
        (3.0, 2.0, 2.0),
        (-4.0, 2.0, -2.0),
        (f32::INFINITY, 2.0, 2.0),
        (f32::NEG_INFINITY, 2.0, -2.0),
        (5.0, f32::INFINITY, 5.0),
        (5.0, 0.0, 0.0),
        (5.0, -1.0, 0.0),
        (5.0, f32::NAN, 0.0),
    ];
    for (value, limit, expected) in cases {
        assert!(
            clamp_symmetric(value, limit) == expected,
            "clamp_symmetric({value}, {limit})"
        );
    }
    assert!(clamp_symmetric(f32::NAN, 1.0).is_nan());

    let each = clamp_symmetric_each(Vec3::new(f32::NAN, 5.0, -5.0), 2.0);
    assert!(each.x.is_nan() && each.y == 2.0 && each.z == -2.0);
}

#[test]
fn euler_angles_match_nalgebra_and_are_nan_for_a_non_finite_attitude() {
    use nalgebra::{Quaternion, UnitQuaternion};

    // (roll, pitch, yaw): round-trips through nalgebra's constructor
    let cases = [
        (0.0, 0.0, 0.0),
        (0.3, -0.2, 1.1),
        (-1.2, 0.8, -2.9),
        (PI / 2.0, -1.4, PI - 0.01),
    ];
    for (roll, pitch, yaw) in cases {
        let attitude = UnitQuaternion::from_euler_angles(roll, pitch, yaw);
        let (r, p, y) = euler_angles(&attitude);
        assert_relative_eq!(r, roll, epsilon = 1e-5);
        assert_relative_eq!(p, pitch, epsilon = 1e-5);
        assert_relative_eq!(y, yaw, epsilon = 1e-5);
    }

    // (w, x, y, z) of a corrupted estimate
    let cases = [
        [f32::NAN, f32::NAN, f32::NAN, f32::NAN],
        [1.0, f32::NAN, 0.0, 0.0],
        [f32::INFINITY, 0.0, 0.0, 0.0],
    ];
    for [w, i, j, k] in cases {
        let attitude = UnitQuaternion::new_unchecked(Quaternion::new(w, i, j, k));
        let (r, p, y) = euler_angles(&attitude);
        assert!(
            r.is_nan() && p.is_nan() && y.is_nan(),
            "({w}, {i}, {j}, {k}) gave ({r}, {p}, {y})"
        );
    }
}

/// Float rounding pushes the `asin` argument just past ±1 near vertical; a valid attitude must
/// still give a finite pitch, not NaN (which the controllers would treat as "no estimate").
#[test]
fn euler_angles_pitch_stays_finite_at_vertical() {
    use nalgebra::{Quaternion, UnitQuaternion};

    // (roll, yaw) paired with pitches swept up to ±π/2
    let cases = [(0.0, 0.0), (0.3, 1.0), (-2.0, -2.5)];
    for (roll, yaw) in cases {
        for step in 0..2000 {
            for sign in [1.0, -1.0] {
                let pitch = sign * (PI / 2.0 - step as f32 * 1e-7);
                let attitude = UnitQuaternion::from_euler_angles(roll, pitch, yaw);
                let (_, p, _) = euler_angles(&attitude);
                assert!(
                    (p - pitch).abs() < 1e-3,
                    "pitch {pitch} (roll {roll}, yaw {yaw}) gave {p}"
                );
            }
        }
    }

    // Slightly non-unit, as a backend reporting unnormalized quaternions may send.
    let over_unit = UnitQuaternion::new_unchecked(Quaternion::new(0.7072, 0.0, 0.7072, 0.0));
    assert_relative_eq!(euler_angles(&over_unit).1, PI / 2.0);
}

#[test]
fn all_finite_rejects_any_nan_or_infinite_component() {
    // (input, all finite)
    let cases = [
        ([0.0, 1.0, -1.0], true),
        ([f32::NAN, 0.0, 0.0], false),
        ([0.0, f32::INFINITY, 0.0], false),
        ([0.0, 0.0, f32::NEG_INFINITY], false),
    ];
    for (input, expected) in cases {
        assert!(
            all_finite(&Vec3::from(input)) == expected,
            "all_finite({input:?})"
        );
    }
}

#[test]
fn neu_to_ned_flips_only_up() {
    assert_eq!(
        neu_to_ned(Vec3::new(1.0, -2.0, 3.0)),
        Vec3::new(1.0, -2.0, -3.0)
    );
}

#[test]
fn wrap_angle_maps_into_minus_pi_to_pi() {
    // (angle, wrapped)
    let cases = [
        (0.0, 0.0),
        (PI / 2.0, PI / 2.0),
        (-0.0, 0.0),
        // Half-open: +π maps to -π, and -π stays.
        (PI, -PI),
        (-PI, -PI),
        (3.0 * PI / 2.0, -PI / 2.0),
        (-3.0 * PI / 2.0, PI / 2.0),
        (4.0 * PI + 0.25, 0.25),
        // Negative inputs: `%` alone would leave these below -π.
        (-PI - 0.25, PI - 0.25),
        (-2.0 * PI, 0.0),
        (-4.0 * PI - 0.25, -0.25),
        (-7.0 * PI / 2.0, PI / 2.0),
    ];
    for (angle, wrapped) in cases {
        assert_relative_eq!(wrap_angle(angle), wrapped, epsilon = 1e-5);
    }
    assert!(wrap_angle(f32::NAN).is_nan());
    assert!(wrap_angle(f32::INFINITY).is_nan());
    assert!(wrap_angle(f32::NEG_INFINITY).is_nan());
}

/// Outputs shift together into [0, 1], keeping their differences: down from above 1, up from
/// below 0 by at most twice the collective (none at zero). Spreads over 1 scale about the
/// collective first.
#[test]
fn desaturate_keeps_moments_by_giving_up_collective() {
    // (input, collective, expected, (lowered, moments_lost))
    type Row = ([f32; 4], f32, [f32; 4], (bool, bool));
    let cases: [Row; 11] = [
        (
            [0.5, 0.5, 0.5, 0.5],
            0.5,
            [0.5, 0.5, 0.5, 0.5],
            (false, false),
        ),
        (
            [1.0, 0.2, 0.0, 0.7],
            0.5,
            [1.0, 0.2, 0.0, 0.7],
            (false, false),
        ), // already fits
        // Too high: down, collective gives way.
        (
            [1.15, 0.85, 1.15, 0.45],
            0.9,
            [1.0, 0.7, 1.0, 0.3],
            (true, false),
        ),
        // Too low: up, nothing lost.
        (
            [0.25, -0.15, 0.35, -0.05],
            0.1,
            [0.4, 0.0, 0.5, 0.1],
            (false, false),
        ),
        // Zero collective: clipped, moments lost.
        (
            [0.2, -0.2, 0.2, -0.2],
            0.0,
            [0.2, 0.0, 0.2, 0.0],
            (false, true),
        ),
        (
            [0.2, -0.2, 0.2, -0.2],
            -0.1,
            [0.2, 0.0, 0.2, 0.0],
            (false, true),
        ), // below zero
        // Near idle the raise is capped at 2 × collective: up 0.02, not the 0.03 needed.
        (
            [0.07, -0.03, 0.07, -0.03],
            0.01,
            [0.09, 0.0, 0.09, 0.0],
            (false, true),
        ),
        // Spread 2 about 0.5: shares halve, fitting exactly.
        (
            [1.5, -0.5, 0.5, 0.5],
            0.5,
            [1.0, 0.0, 0.5, 0.5],
            (false, true),
        ),
        // Spread 2 about 0.8: halved to [1.2, 0.2], then down 0.2.
        (
            [1.6, -0.4, 0.8, 0.8],
            0.8,
            [1.0, 0.0, 0.6, 0.6],
            (true, true),
        ),
        // Spread 1.25 about 0.1: scaled by 0.8 to [0.9, -0.1], then up 0.1.
        (
            [1.1, -0.15, 0.1, 0.1],
            0.1,
            [1.0, 0.0, 0.2, 0.2],
            (false, true),
        ),
        // Spread 2 at zero collective: halved to [0.5, -0.5], not raised, clipped.
        (
            [1.0, -1.0, 0.0, 0.0],
            0.0,
            [0.5, 0.0, 0.0, 0.0],
            (false, true),
        ),
    ];
    for (input, collective, expected, (lowered, moments_lost)) in cases {
        let mut outputs = input;
        let desaturation = desaturate(&mut outputs, collective);
        for (o, e) in outputs.iter().zip(expected) {
            assert_relative_eq!(*o, e, epsilon = 1e-6);
        }
        assert!(
            desaturation
                == Desaturation {
                    lowered,
                    moments_lost
                },
            "{input:?} at {collective}: {desaturation:?}"
        );
    }
}

/// Long vectors shrink to `max` along their direction; short ones pass; non-finite ones have
/// no direction and become zero.
#[test]
fn cap_magnitude_keeps_direction_and_neutralizes_non_finite() {
    let nan = f32::NAN;
    let inf = f32::INFINITY;
    // (input, max, expected)
    let cases = [
        (Vec2::new(0.3, -0.4), 1.0, Vec2::new(0.3, -0.4)),
        (Vec2::new(3.0, 4.0), 1.0, Vec2::new(0.6, 0.8)),
        (Vec2::new(-30.0, 40.0), 0.5, Vec2::new(-0.3, 0.4)),
        (Vec2::new(nan, 1.0), 1.0, Vec2::zeros()),
        (Vec2::new(inf, 0.0), 1.0, Vec2::zeros()),
        (Vec2::new(-inf, inf), 0.6, Vec2::zeros()),
    ];
    for (input, max, expected) in cases {
        let capped = cap_magnitude(input, max);
        assert_relative_eq!(capped.x, expected.x, epsilon = 1e-6);
        assert_relative_eq!(capped.y, expected.y, epsilon = 1e-6);
    }
}

#[test]
fn assert_dt_accepts_only_positive_finite_steps() {
    // (dt, ok)
    let cases = [
        (0.004, true),
        (1.0, true),
        (0.0, false),
        (-0.01, false),
        (f32::NAN, false),
        (f32::INFINITY, false),
    ];
    for (dt, ok) in cases {
        assert_eq!(
            std::panic::catch_unwind(|| assert_dt(dt)).is_ok(),
            ok,
            "{dt}"
        );
    }
}

/// `tilt_boost` is `1 / cos(tilt)` from the rotation matrix's `(2, 2)` entry, at most 2× past
/// 60°, fading linearly to 0 as the cosine falls from 0.1 to 0 (about 84°–90°) and 0 when
/// inverted; a non-finite attitude counts as level.
#[test]
fn tilt_boost_compensates_tilt_and_cuts_out_inverted() {
    let euler = |roll: f32, pitch: f32, yaw: f32| {
        UnitQuaternion::from_euler_angles(
            f32::to_radians(roll),
            f32::to_radians(pitch),
            f32::to_radians(yaw),
        )
    };
    // Below 60°: exactly 1 / cos(tilt).
    for (roll, pitch, yaw) in [
        (0.0, 0.0, 0.0),
        (30.0, 0.0, 1.0),
        (0.0, -30.0, -2.0),
        (20.0, 20.0, 0.5),
        (-45.0, 10.0, 3.0),
    ] {
        let attitude = euler(roll, pitch, yaw);
        let expected = 1.0 / attitude.to_rotation_matrix()[(2, 2)];
        assert_relative_eq!(tilt_boost(&attitude), expected, epsilon = 1e-5);
    }
    let roll_for_cosine = |cosine: f32| euler(cosine.acos().to_degrees(), 0.0, 0.0);
    let nan = UnitQuaternion::new_unchecked(nalgebra::Quaternion::new(f32::NAN, 0.0, 0.0, 0.0));
    // (attitude, expected boost)
    let cases = [
        (euler(70.0, 0.0, 0.0), 2.0),  // floored
        (roll_for_cosine(0.1), 2.0),   // start of the fade: no jump
        (roll_for_cosine(0.05), 1.0),  // halfway
        (euler(90.0, 0.0, 0.0), 0.0),  // on its side
        (euler(120.0, 0.0, 0.0), 0.0), // past it
        (euler(180.0, 0.0, 0.0), 0.0), // upside down
        (
            euler(0.0, 89.0, 0.0),
            2.0 * (89.0_f32.to_radians().cos() / 0.1),
        ),
        (nan, 1.0),
    ];
    for (attitude, expected) in cases {
        assert_relative_eq!(tilt_boost(&attitude), expected, epsilon = 1e-4);
    }
}

/// `tilt_cosine` is `cos(roll) · cos(pitch)` whatever the heading, NaN for a non-finite
/// attitude; `past_boost_fade` is true only under a cosine of 0.1 (about 84°), through upside
/// down, and false for a non-finite attitude.
#[test]
fn tilt_cosine_and_the_boost_fade() {
    let euler = |roll: f32, pitch: f32, yaw: f32| {
        UnitQuaternion::from_euler_angles(roll.to_radians(), pitch.to_radians(), yaw.to_radians())
    };
    let cos = |deg: f32| deg.to_radians().cos();
    // (attitude, expected cosine, past the fade)
    let cases = [
        (euler(0.0, 0.0, 0.0), 1.0, false),
        (euler(60.0, 0.0, 2.0), 0.5, false),
        (euler(0.0, -60.0, -1.0), 0.5, false),
        (euler(40.0, 40.0, 0.0), cos(40.0) * cos(40.0), false),
        (euler(83.0, 0.0, 0.0), cos(83.0), false),
        (euler(-87.0, 0.0, 1.0), cos(87.0), true),
        (euler(0.0, 87.0, 0.0), cos(87.0), true),
        (euler(90.0, 0.0, 0.0), 0.0, true),
        (euler(120.0, 0.0, 3.0), -0.5, true),
        (euler(180.0, 0.0, 0.0), -1.0, true),
    ];
    for (attitude, cosine, past) in cases {
        assert_relative_eq!(tilt_cosine(&attitude), cosine, epsilon = 1e-5);
        assert_eq!(past_boost_fade(&attitude), past, "{attitude:?}");
    }
    let quaternion =
        |w, x, y| UnitQuaternion::new_unchecked(nalgebra::Quaternion::new(w, x, y, 0.0));
    let (nan, inf) = (f32::NAN, f32::INFINITY);
    let non_finite = [
        quaternion(nan, 0.0, 0.0),
        quaternion(0.0, nan, 0.0),
        quaternion(0.0, 0.0, inf),
        quaternion(0.0, -inf, 0.0),
    ];
    for attitude in non_finite {
        assert!(!past_boost_fade(&attitude), "{attitude:?}");
    }
    assert!(tilt_cosine(&quaternion(0.0, nan, 0.0)).is_nan());
}

/// `nose_up_cosine` is the sine of the pitch, whatever the roll and heading, and stays defined
/// nose up (pitch 90°), where the Euler angles are degenerate.
#[test]
fn nose_up_cosine_is_the_sine_of_the_pitch() {
    // (roll°, pitch°, heading°, expected)
    let cases = [
        (0.0, 0.0, 0.0, 0.0),
        (0.0, 90.0, 0.0, 1.0),
        (0.0, -90.0, 0.0, -1.0),
        (0.0, 45.0, 120.0, core::f32::consts::FRAC_1_SQRT_2),
        (30.0, 30.0, -60.0, 0.5),
        (170.0, 90.0, 33.0, 1.0), // nose up, any roll/heading split
        (180.0, 0.0, 0.0, 0.0),   // inverted, level nose
    ];
    for (roll, pitch, heading, expected) in cases {
        let attitude = UnitQuaternion::from_euler_angles(
            f32::to_radians(roll),
            f32::to_radians(pitch),
            f32::to_radians(heading),
        );
        assert_relative_eq!(nose_up_cosine(&attitude), expected, epsilon = 1e-5);
    }
    let nan = UnitQuaternion::new_unchecked(nalgebra::Quaternion::new(f32::NAN, 0.0, 0.0, 0.0));
    assert!(nose_up_cosine(&nan).is_nan());
}

/// The attitude error is the tilt (at the current heading) and the wrapped heading error
/// weighted by the tilt's cosine, as body-frame rotations: per-axis Euler differences near
/// level, zero when the setpoint is the current attitude, a heading error that never leaks into
/// roll or pitch, and clean pitch errors far over.
#[test]
fn attitude_error_is_tilt_then_heading_in_body_axes() {
    let deg = f32::to_radians;
    let at = |roll: f32, pitch: f32, heading: f32| {
        UnitQuaternion::from_euler_angles(deg(roll), deg(pitch), deg(heading))
    };
    // (current, setpoint roll°, pitch°, heading°, expected (x, y, z)°, tolerance°)
    let cases = [
        (at(0.0, 0.0, 0.0), 0.0, 0.0, 0.0, [0.0, 0.0, 0.0], 1e-4),
        (at(0.0, 0.0, 0.0), 10.0, 0.0, 0.0, [10.0, 0.0, 0.0], 1e-3),
        (at(0.0, 0.0, 0.0), 0.0, -8.0, 0.0, [0.0, -8.0, 0.0], 1e-3),
        (at(0.0, 0.0, 0.0), 0.0, 0.0, 30.0, [0.0, 0.0, 30.0], 1e-3),
        // The heading error fades with tilt: cos 60° halves it, and far over it's nearly gone.
        (at(0.0, 60.0, 0.0), 0.0, 60.0, 10.0, [0.0, 0.0, 5.0], 1e-3),
        (
            at(0.0, -80.0, 30.0),
            0.0,
            -80.0,
            40.0,
            [0.0, 0.0, 1.736],
            1e-2,
        ),
        // Tilt is relative to the current heading, whatever the heading setpoint.
        (at(0.0, 0.0, 120.0), 0.0, 6.0, 120.0, [0.0, 6.0, 0.0], 1e-3),
        (
            at(0.0, 0.0, 120.0),
            6.0,
            0.0,
            -50.0,
            [6.0, 0.0, -170.0],
            1e-3,
        ),
        // Near level: the Euler differences, as body rates.
        (at(3.0, -2.0, 45.0), 5.0, 1.0, 50.0, [2.0, 3.0, 5.0], 0.2),
        // Holding a two-axis tilt (current Euler angles as the setpoint): no error at all.
        (
            at(20.0, 20.0, 70.0),
            20.0,
            20.0,
            70.0,
            [0.0, 0.0, 0.0],
            1e-3,
        ),
        (
            at(-15.0, 30.0, -100.0),
            -15.0,
            30.0,
            -100.0,
            [0.0, 0.0, 0.0],
            1e-3,
        ),
        // Exactly upside down from the setpoint: roll back over (not a zero error).
        (at(180.0, 0.0, 0.0), 0.0, 0.0, 0.0, [180.0, 0.0, 0.0], 1e-3),
        // Upside down: no heading correction.
        (at(180.0, 0.0, 0.0), 180.0, 0.0, 20.0, [0.0, 0.0, 0.0], 1e-3),
        // Heading wraps the short way.
        (at(0.0, 0.0, 178.0), 0.0, 0.0, -178.0, [0.0, 0.0, 4.0], 1e-3),
        // Far over, where Euler roll and heading degenerate: still a clean pitch error.
        (
            at(0.0, -80.0, 30.0),
            0.0,
            -85.0,
            30.0,
            [0.0, -5.0, 0.0],
            1e-2,
        ),
        (at(0.0, 89.0, 0.0), 0.0, 80.0, 0.0, [0.0, -9.0, 0.0], 1e-2),
    ];
    for (current, roll, pitch, heading, expected, tolerance) in cases {
        let error = attitude_error(&current, deg(roll), deg(pitch), deg(heading));
        for axis in 0..3 {
            assert!(
                (error[axis].to_degrees() - expected[axis]).abs() <= tolerance,
                "{roll}/{pitch}/{heading}: axis {axis} gave {}°, expected {}°",
                error[axis].to_degrees(),
                expected[axis]
            );
        }
    }

    let nan = UnitQuaternion::new_unchecked(nalgebra::Quaternion::new(1.0, f32::NAN, 0.0, 0.0));
    assert!(
        attitude_error(&nan, 0.0, 0.0, 0.0)
            .iter()
            .all(|e| e.is_nan())
    );
    let error = attitude_error(&at(0.0, 0.0, 0.0), deg(5.0), 0.0, f32::NAN);
    assert!(error.x > 0.0 && error.y == 0.0 && error.z.is_nan());
}

/// `bank_rad` is the roll about the nose, through inverted, at any heading and moderate pitch.
#[test]
fn bank_is_roll_about_the_nose() {
    // (roll°, pitch°, heading°, expected°)
    let cases = [
        (0.0, 0.0, 0.0, 0.0),
        (30.0, 0.0, 70.0, 30.0),
        (-45.0, 20.0, -120.0, -45.0),
        (120.0, 10.0, 0.0, 120.0),
        (180.0, 0.0, 0.0, 180.0),
    ];
    for (roll, pitch, heading, expected) in cases {
        let attitude = UnitQuaternion::from_euler_angles(
            f32::to_radians(roll),
            f32::to_radians(pitch),
            f32::to_radians(heading),
        );
        let bank = bank_rad(&attitude).to_degrees();
        assert!(
            crate::wrap_angle((bank - expected).to_radians()).abs() < 1e-3,
            "{roll}/{pitch}/{heading}: {bank}"
        );
    }
    let nan = UnitQuaternion::new_unchecked(nalgebra::Quaternion::new(f32::NAN, 0.0, 0.0, 0.0));
    assert!(bank_rad(&nan).is_nan());
}

#[test]
fn guard_sink_adds_thrust_past_the_sink_limit() {
    // (thrust, climb m/s, limit m/s, gain, expected)
    let cases = [
        (0.5, 2.0, 1.0, 0.4, None),            // climbing
        (0.5, -1.0, 1.0, 0.4, None),           // at the limit
        (0.5, -2.0, 1.0, 0.4, Some(0.9)),      // 1 m/s past it
        (0.5, -5.0, 1.0, 0.4, Some(1.0)),      // saturated
        (0.5, -2.0, 1.0, 0.0, Some(0.5)),      // acting, adding nothing
        (0.5, -3.0, 0.0, 0.4, None),           // disabled
        (0.5, f32::NAN, 1.0, 0.4, None),       // unknown climb
        (f32::NAN, -2.0, 1.0, 0.4, Some(0.0)), // NaN thrust saturates to 0
    ];
    for (thrust, climb_mps, limit_mps, gain, expected) in cases {
        let guarded = guard_sink(thrust, climb_mps, limit_mps, gain);
        match (guarded, expected) {
            (Some(guarded), Some(expected)) => {
                assert_relative_eq!(guarded, expected, epsilon = 1e-6)
            }
            _ => assert!(
                guarded == expected,
                "{thrust}, {climb_mps}, {limit_mps}, {gain}"
            ),
        }
    }
}

#[test]
fn shaped_closing_speed_brakes_to_zero_at_the_target() {
    // p 1.5, accel 1: the linear part ends at 1 / 2.25 = 0.444 m, at 0.667 m/s.
    // (distance m, p, accel m/s², expected m/s)
    let cases = [
        (0.0, 1.5, 1.0, 0.0),
        (-1.0, 1.5, 1.0, 0.0),
        (f32::NAN, 1.5, 1.0, 0.0),
        (0.2, 1.5, 1.0, 0.3),                                  // linear
        (1.0 / 2.25, 1.5, 1.0, 1.0 / 1.5),                     // the joint
        (2.0, 1.5, 1.0, libm::sqrtf(2.0 * (2.0 - 1.0 / 4.5))), // square root
        (10.0, 1.5, 1.0, libm::sqrtf(2.0 * (10.0 - 1.0 / 4.5))),
        (10.0, 1.5, 0.0, 15.0), // no deceleration limit: linear
        (10.0, 1.5, f32::NAN, 15.0),
        (2.0, 0.0, 1.0, 2.0), // no P: square root alone
        (2.0, 0.0, -1.0, 0.0),
    ];
    for (distance_m, p, accel, expected) in cases {
        assert_relative_eq!(
            shaped_closing_speed(distance_m, p, accel),
            expected,
            epsilon = 1e-5
        );
    }
}

/// The speed is continuous where the linear part meets the square root.
#[test]
fn shaped_closing_speed_is_continuous_at_the_joint() {
    let joint_m = 1.0 / 2.25;
    let below = shaped_closing_speed(joint_m - 1e-4, 1.5, 1.0);
    let above = shaped_closing_speed(joint_m + 1e-4, 1.5, 1.0);
    assert!((above - below).abs() < 1e-3, "{below} → {above}");
}

/// The twist reads the turn about its axis, ignores turns about axes square to it, and a
/// quaternion's negation reads 2π away, which `wrap_angle` folds back:
/// (case, rotation, axis, twist in rad).
#[test]
fn twist_reads_the_turn_about_an_axis() {
    let about = |axis: Vec3, angle: f32| UnitQuaternion::from_scaled_axis(axis * angle);
    let cases = [
        (
            "a quarter roll",
            about(Vec3::x(), PI / 2.0),
            Vec3::x(),
            PI / 2.0,
        ),
        ("a back roll", about(Vec3::x(), -2.0), Vec3::x(), -2.0),
        (
            "three quarters",
            about(Vec3::y(), 1.5 * PI),
            Vec3::y(),
            -PI / 2.0,
        ),
        (
            "a pitch, read about roll",
            about(Vec3::y(), 1.0),
            Vec3::x(),
            0.0,
        ),
        (
            "a roll after a pitch",
            about(Vec3::y(), 0.3) * about(Vec3::x(), 0.8),
            Vec3::x(),
            0.8,
        ),
    ];
    for (case, rotation, axis, expected) in cases {
        let twist = twist_angle_rad(&rotation, &axis);
        assert_relative_eq!(wrap_angle(twist - expected), 0.0, epsilon = 0.06);
        let negated = UnitQuaternion::new_unchecked(-rotation.into_inner());
        let twist_negated = twist_angle_rad(&negated, &axis);
        assert!(
            wrap_angle(twist_negated - twist).abs() < 1e-5,
            "{case}: the negation reads the same turn"
        );
    }
    let nan = UnitQuaternion::new_unchecked(nalgebra::Quaternion::new(f32::NAN, 0.0, 0.0, 0.0));
    assert!(twist_angle_rad(&nan, &Vec3::x()).is_nan());
}
