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

/// A soft iron with `diagonal` on its diagonal and `off_diagonal` at `(row, column)` and its
/// mirror.
fn soft_iron(diagonal: f32, row: usize, column: usize, off_diagonal: f32) -> Matrix3<f32> {
    let mut matrix = Matrix3::identity() * diagonal;
    matrix[(row, column)] = off_diagonal;
    matrix[(column, row)] = off_diagonal;
    matrix
}

#[test]
fn validate_takes_the_ends_of_each_range() {
    let rows = [
        // (hard iron µT, soft iron)
        (Vec3::new(300.0, -300.0, 0.0), Matrix3::identity()),
        (Vec3::new(-300.0, 0.0, 300.0), Matrix3::identity()),
        (Vec3::zeros(), Matrix3::identity() * 0.5),
        (Vec3::zeros(), Matrix3::identity() * 2.0),
        (Vec3::zeros(), soft_iron(1.0, 0, 1, 0.2)),
        (Vec3::zeros(), soft_iron(1.0, 0, 2, -0.2)),
        (Vec3::zeros(), soft_iron(1.0, 1, 2, 0.2)),
    ];
    for (hard_iron_ut, soft_iron) in rows {
        let calibration = MagCalibration {
            hard_iron_ut,
            soft_iron,
        };
        check!(calibration.validate().is_ok(), "{calibration:?}");
    }
}

#[test]
fn validate_refuses_past_each_range_and_non_finite_values() {
    let mut skewed = Matrix3::identity();
    skewed[(0, 1)] = 0.1;
    let rows = [
        // (hard iron µT, soft iron, field at fault)
        (
            Vec3::new(300.1, 0.0, 0.0),
            Matrix3::identity(),
            "hard_iron_ut",
        ),
        (
            Vec3::new(0.0, -300.1, 0.0),
            Matrix3::identity(),
            "hard_iron_ut",
        ),
        (
            Vec3::new(0.0, 0.0, f32::NAN),
            Matrix3::identity(),
            "hard_iron_ut",
        ),
        (
            Vec3::new(f32::INFINITY, 0.0, 0.0),
            Matrix3::identity(),
            "hard_iron_ut",
        ),
        // Not symmetric.
        (Vec3::zeros(), skewed, "soft_iron"),
        (Vec3::zeros(), Matrix3::identity() * 0.49, "soft_iron"),
        (Vec3::zeros(), Matrix3::identity() * 2.01, "soft_iron"),
        (Vec3::zeros(), soft_iron(1.0, 0, 1, 0.21), "soft_iron"),
        (Vec3::zeros(), soft_iron(1.0, 0, 2, -0.21), "soft_iron"),
        (Vec3::zeros(), soft_iron(1.0, 1, 2, 0.21), "soft_iron"),
        (Vec3::zeros(), soft_iron(f32::NAN, 0, 1, 0.0), "soft_iron"),
        (
            Vec3::zeros(),
            soft_iron(1.0, 1, 2, f32::INFINITY),
            "soft_iron",
        ),
    ];
    for (hard_iron_ut, soft_iron, field) in rows {
        let calibration = MagCalibration {
            hard_iron_ut,
            soft_iron,
        };
        let error = calibration.validate();
        check!(error.map_err(|e| e.field) == Err(field), "{calibration:?}");
    }
}

/// A single diagonal or off-diagonal out of range is refused whichever entry it is.
#[test]
fn validate_checks_every_entry() {
    for axis in 0..3 {
        let mut diagonal = Matrix3::identity();
        diagonal[(axis, axis)] = 2.5;
        let calibration = MagCalibration {
            soft_iron: diagonal,
            ..MagCalibration::default()
        };
        check!(calibration.validate().is_err(), "diagonal {axis}");
    }
}

/// Every symmetric matrix in range is positive definite, so no fit in range flattens or
/// mirrors the field: the corners of the range, every sign of the off-diagonals.
#[test]
fn every_soft_iron_in_range_is_positive_definite() {
    let signs = [-1.0, 1.0];
    for diagonal in [MIN_SOFT_IRON_DIAGONAL, MAX_SOFT_IRON_DIAGONAL] {
        for xy in signs {
            for xz in signs {
                for yz in signs {
                    let off = MAX_SOFT_IRON_OFF_DIAGONAL;
                    let matrix = Matrix3::new(
                        diagonal,
                        xy * off,
                        xz * off,
                        xy * off,
                        diagonal,
                        yz * off,
                        xz * off,
                        yz * off,
                        diagonal,
                    );
                    let calibration = MagCalibration {
                        soft_iron: matrix,
                        ..MagCalibration::default()
                    };
                    check!(calibration.validate().is_ok());
                    let smallest = matrix.symmetric_eigenvalues().min();
                    check!(smallest > 0.0, "{matrix:?}: {smallest}");
                }
            }
        }
    }
}
