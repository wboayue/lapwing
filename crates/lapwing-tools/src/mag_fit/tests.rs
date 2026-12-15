use approx::assert_relative_eq;
use assert2::check;
use lapwing::SplitMix64;

use super::*;

/// `count` directions spread evenly over the sphere (a Fibonacci lattice).
fn sphere(count: usize) -> Vec<Vector3<f64>> {
    (0..count)
        .map(|i| {
            let z = 1.0 - 2.0 * (i as f64 + 0.5) / count as f64;
            let angle = i as f64 * 2.399_963_229_728_653;
            let r = (1.0 - z * z).sqrt();
            Vector3::new(r * angle.cos(), r * angle.sin(), z)
        })
        .collect()
}

/// What a sensor reads in a `field_ut` field, through hard and soft iron: the inverse of the
/// calibration, `raw = soft_iron⁻¹ · field + hard_iron`.
fn distort(
    directions: &[Vector3<f64>],
    field_ut: f64,
    hard_iron_ut: Vector3<f64>,
    soft_iron: Matrix3<f64>,
) -> Vec<Vector3<f64>> {
    let distortion = soft_iron.try_inverse().expect("invertible");
    directions
        .iter()
        .map(|d| distortion * (d * field_ut) + hard_iron_ut)
        .collect()
}

#[test]
fn recovers_the_hard_and_soft_iron_it_was_given() {
    // Soft iron with determinant 1, as the fit returns it.
    let stretch = Matrix3::from_diagonal(&Vector3::new(1.25, 0.8, 1.0));
    let skew = {
        let raw = Matrix3::new(1.0, 0.15, -0.05, 0.15, 0.9, 0.1, -0.05, 0.1, 1.1);
        raw / f64::cbrt(raw.determinant())
    };
    let rows = [
        ("clean", Vector3::zeros(), Matrix3::identity(), 50.0),
        (
            "hard iron",
            Vector3::new(12.0, -30.0, 7.5),
            Matrix3::identity(),
            48.0,
        ),
        ("stretched", Vector3::new(-4.0, 2.0, 60.0), stretch, 45.0),
        ("skewed", Vector3::new(25.0, 25.0, -25.0), skew, 52.0),
    ];
    for (name, hard_iron_ut, soft_iron, field_ut) in rows {
        let readings = distort(&sphere(500), field_ut, hard_iron_ut, soft_iron);
        let Ok(fitted) = fit(&readings) else {
            panic!("{name}: no fit");
        };
        assert_relative_eq!(fitted.hard_iron_ut, hard_iron_ut, epsilon = 1e-6);
        assert_relative_eq!(fitted.soft_iron, soft_iron, epsilon = 1e-6);
        assert_relative_eq!(fitted.field_ut, field_ut, epsilon = 1e-6);
        check!(fitted.residual_ut < 1e-6, "{name}");
        check!(fitted.samples == 500);
    }
}

#[test]
fn fits_through_sensor_noise() {
    // The LIS2MDL's noise is about 0.3 µT RMS at 50 Hz with its filter off; 0.5 µT here.
    let hard_iron_ut = Vector3::new(15.0, -8.0, 22.0);
    let soft_iron = Matrix3::from_diagonal(&Vector3::new(1.1, 0.95, 1.0 / (1.1 * 0.95)));
    let mut rng = SplitMix64::new(7);
    let mut noise = || f64::from(rng.normal()) * 0.5;
    let readings: Vec<_> = distort(&sphere(1_200), 50.0, hard_iron_ut, soft_iron)
        .into_iter()
        .map(|r| r + Vector3::new(noise(), noise(), noise()))
        .collect();
    let Ok(fitted) = fit(&readings) else {
        panic!("no fit");
    };
    check!((fitted.hard_iron_ut - hard_iron_ut).norm() < 0.2);
    check!((fitted.soft_iron - soft_iron).norm() < 0.01);
    check!((fitted.field_ut - 50.0).abs() < 0.2);
    // About the noise along the radius.
    check!(
        fitted.residual_ut > 0.3 && fitted.residual_ut < 0.7,
        "{}",
        fitted.residual_ut
    );
}

/// Which directions a set of turns reached.
type Keep = fn(&Vector3<f64>) -> bool;

#[test]
fn refuses_turns_about_too_few_axes() {
    let directions = sphere(2_000);
    // (case, which directions the turns reached)
    let rows: [(&str, Keep); 2] = [
        // Yawed through a full turn, level: a ring.
        ("one axis", |d| d.z.abs() < 0.1),
        // Only the upper half's top cap.
        ("one cap", |d| d.z > 0.8),
    ];
    for (name, keep) in rows {
        let readings: Vec<_> = directions
            .iter()
            .filter(|d| keep(d))
            .map(|d| d * 50.0 + Vector3::new(5.0, 5.0, 5.0))
            .collect();
        check!(readings.len() >= MIN_SAMPLES, "{name}");
        let result = fit(&readings);
        check!(
            matches!(
                result,
                Err(FitError::PoorCoverage(_) | FitError::NotAnEllipsoid)
            ),
            "{name}: {result:?}"
        );
    }
}

#[test]
fn accepts_half_the_sphere() {
    // A hemisphere still turns through every axis.
    let readings: Vec<_> = sphere(800)
        .into_iter()
        .filter(|d| d.z > 0.0)
        .map(|d| d * 50.0)
        .collect();
    let Ok(fitted) = fit(&readings) else {
        panic!("no fit");
    };
    check!(fitted.coverage >= MIN_COVERAGE);
    assert_relative_eq!(fitted.field_ut, 50.0, epsilon = 1e-6);
}

#[test]
fn refuses_too_few_readings() {
    let readings: Vec<_> = sphere(MIN_SAMPLES - 1)
        .into_iter()
        .map(|d| d * 50.0)
        .collect();
    check!(fit(&readings) == Err(FitError::TooFewSamples(MIN_SAMPLES - 1)));
    let enough: Vec<_> = sphere(MIN_SAMPLES).into_iter().map(|d| d * 50.0).collect();
    check!(fit(&enough).is_ok());
}

#[test]
fn refuses_a_stuck_sensor() {
    let readings = vec![Vector3::new(20.0, 0.0, 45.0); 200];
    check!(fit(&readings) == Err(FitError::NotAnEllipsoid));
}

#[test]
fn coverage_is_a_third_over_the_whole_sphere() {
    let directions = sphere(2_000);
    assert_relative_eq!(
        coverage(&directions, &Vector3::zeros()),
        1.0 / 3.0,
        epsilon = 1e-3
    );
}
