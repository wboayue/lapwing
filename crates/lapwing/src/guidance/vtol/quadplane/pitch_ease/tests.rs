use approx::assert_relative_eq;
use assert2::check;

use super::*;

/// From the pitch flown to the demanded one in equal steps, then the demand itself, at once with no
/// time to ease over. (case, duration in s, pitch flown, demanded pitch, pitches of four 0.5 s
/// ticks), in radians.
#[test]
fn eases_from_the_pitch_flown() {
    let rows = [
        ("up", 1.5, -0.1, 0.2, [0.0, 0.1, 0.2, 0.2]),
        ("down", 1.5, 0.2, -0.1, [0.1, 0.0, -0.1, -0.1]),
        (
            "a tick past the end",
            0.7,
            0.0,
            0.14,
            [0.1, 0.14, 0.14, 0.14],
        ),
        ("at once", 0.0, -0.1, 0.2, [0.2; 4]),
        ("from NaN", 1.0, f32::NAN, 0.2, [0.1, 0.2, 0.2, 0.2]),
        (
            "from infinity",
            1.0,
            f32::INFINITY,
            0.2,
            [0.1, 0.2, 0.2, 0.2],
        ),
    ];
    for (case, duration_s, from_rad, demanded_rad, expected_rad) in rows {
        let mut ease = PitchEase::new(duration_s, from_rad);
        for pitch_rad in expected_rad {
            let eased_rad = ease.apply(0.5, demanded_rad);
            check!(eased_rad.is_finite(), "{case}");
            assert_relative_eq!(eased_rad, pitch_rad, epsilon = 1e-6);
        }
    }
}

/// An unusable demand passes through while it eases, and doesn't stay: the next good one is eased as
/// if it had always been asked for.
#[test]
fn recovers_from_an_unusable_demand() {
    for demanded_rad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        let mut ease = PitchEase::new(1.0, 0.1);
        let eased_rad = ease.apply(0.25, demanded_rad);
        check!(!eased_rad.is_finite(), "{demanded_rad}");
        assert_relative_eq!(ease.apply(0.25, 0.3), 0.2, epsilon = 1e-6);
    }
}

/// None running, it changes nothing, a NaN demand included.
#[test]
fn passes_the_demand_through_when_done() {
    let mut ease = PitchEase::default();
    check!(ease.apply(0.01, 0.3) == 0.3);
    check!(ease.apply(0.01, f32::NAN).is_nan());
}
