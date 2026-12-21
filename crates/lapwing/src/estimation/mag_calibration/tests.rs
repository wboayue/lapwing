use approx::assert_relative_eq;
use assert2::check;

use super::*;

#[test]
fn default_leaves_readings_alone() {
    let raw = Vec3::new(20.0, -5.0, 43.0);
    check!(MagCalibration::default().apply(&raw) == raw);
}

#[test]
fn subtracts_the_hard_iron_then_applies_the_soft_iron() {
    let stretch_x = Matrix3::from_diagonal(&Vec3::new(0.5, 1.0, 1.0));
    // Mixes Y into X: a skewed ellipsoid.
    let skew = Matrix3::new(1.0, 0.25, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0);
    let rows = [
        // (hard iron µT, soft iron, raw µT, corrected µT)
        (
            Vec3::new(10.0, 0.0, 0.0),
            Matrix3::identity(),
            Vec3::new(30.0, 5.0, 40.0),
            Vec3::new(20.0, 5.0, 40.0),
        ),
        (
            Vec3::new(0.0, -8.0, 2.0),
            Matrix3::identity(),
            Vec3::zeros(),
            Vec3::new(0.0, 8.0, -2.0),
        ),
        // Offset first, then the stretch: (60 − 20) · 0.5.
        (
            Vec3::new(20.0, 0.0, 0.0),
            stretch_x,
            Vec3::new(60.0, 3.0, 0.0),
            Vec3::new(20.0, 3.0, 0.0),
        ),
        (
            Vec3::new(0.0, 4.0, 0.0),
            skew,
            Vec3::new(10.0, 12.0, 1.0),
            Vec3::new(12.0, 8.0, 1.0),
        ),
    ];
    for (hard_iron_ut, soft_iron, raw, corrected) in rows {
        let calibration = MagCalibration {
            hard_iron_ut,
            soft_iron,
        };
        assert_relative_eq!(calibration.apply(&raw), corrected, epsilon = 1e-5);
    }
}

#[test]
fn keeps_a_non_finite_reading_non_finite() {
    let calibration = MagCalibration {
        hard_iron_ut: Vec3::new(-27.0, -56.0, -12.0),
        soft_iron: Matrix3::new(1.0, 0.04, 0.0, 0.04, 0.98, 0.04, 0.0, 0.04, 1.02),
    };
    let rows = [
        Vec3::new(f32::NAN, 5.0, 40.0),
        Vec3::new(20.0, f32::INFINITY, 40.0),
        Vec3::new(20.0, 5.0, f32::NEG_INFINITY),
    ];
    for raw in rows {
        let corrected = calibration.apply(&raw);
        check!(
            !corrected.iter().all(|axis| axis.is_finite()),
            "{raw:?} gave {corrected:?}"
        );
    }
}
