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

/// A fit with `field_ut` and `residual_ut`, the given hard and soft iron.
fn fit_of(
    hard_iron_ut: Vector3<f64>,
    soft_iron: Matrix3<f64>,
    field_ut: f64,
    residual_ut: f64,
) -> MagFit {
    MagFit {
        hard_iron_ut,
        soft_iron,
        field_ut,
        residual_ut,
        samples: 1200,
        coverage: 0.2,
    }
}

/// The ARK FPV's bench fit (#837's run 2).
fn bench_fit() -> MagFit {
    fit_of(
        Vector3::new(-27.365, -55.823, -11.705),
        Matrix3::new(
            0.99701, 0.04216, 0.00001, 0.04216, 0.98261, 0.04486, 0.00001, 0.04486, 1.02466,
        ),
        45.2,
        2.67,
    )
}

#[test]
fn params_name_each_entry_in_the_flight_controllers_order() {
    let params = bench_fit().params();
    let expected = [
        ("MAG_HARD_X", -27.365),
        ("MAG_HARD_Y", -55.823),
        ("MAG_HARD_Z", -11.705),
        ("MAG_SOFT_XX", 0.99701),
        ("MAG_SOFT_YY", 0.98261),
        ("MAG_SOFT_ZZ", 1.02466),
        ("MAG_SOFT_XY", 0.04216),
        ("MAG_SOFT_XZ", 0.00001),
        ("MAG_SOFT_YZ", 0.04486),
    ];
    check!(params == expected);
}

/// The params carry the upper triangle; the calibration mirrors it, as the flight controller's
/// `MAG_SOFT_` params do, so a fit asymmetric in its last bits still flies symmetric.
#[test]
fn the_calibration_mirrors_the_upper_triangle() {
    let mut soft_iron = Matrix3::identity();
    soft_iron[(0, 1)] = 0.05;
    soft_iron[(1, 0)] = 0.050_000_1;
    soft_iron[(1, 2)] = -0.03;
    soft_iron[(2, 1)] = -0.030_000_1;
    let calibration = fit_of(Vector3::new(1.0, 2.0, 3.0), soft_iron, 45.0, 1.0).calibration();
    check!(calibration.soft_iron == calibration.soft_iron.transpose());
    check!(calibration.soft_iron[(1, 0)] == 0.05);
    check!(calibration.soft_iron[(2, 1)] == -0.03);
    check!(calibration.hard_iron_ut == lapwing::Vec3::new(1.0, 2.0, 3.0));
}

#[test]
fn check_passes_a_fit_fit_to_fly() {
    let rows = [
        // (field µT, residual µT)
        (45.2, 2.67),
        (MIN_FIELD_UT, 0.0),
        (MAX_FIELD_UT, MAX_RESIDUAL_UT),
    ];
    for (field_ut, residual_ut) in rows {
        let fit = MagFit {
            field_ut,
            residual_ut,
            ..bench_fit()
        };
        check!(fit.check() == Ok(()), "{field_ut} {residual_ut}");
    }
}

#[test]
fn check_refuses_a_fit_unfit_to_fly() {
    let mut skewed = bench_fit();
    skewed.soft_iron[(0, 2)] = 0.25;
    let far = MagFit {
        hard_iron_ut: Vector3::new(0.0, 0.0, 320.0),
        ..bench_fit()
    };
    let with = |field_ut: f64, residual_ut: f64| MagFit {
        field_ut,
        residual_ut,
        ..bench_fit()
    };
    let rows = [
        // (fit, what it fails)
        (with(19.9, 1.0), "field"),
        (with(70.1, 1.0), "field"),
        (with(f64::NAN, 1.0), "field"),
        (with(45.0, 3.21), "residual"),
        (with(45.0, f64::NAN), "residual"),
        (skewed, "range"),
        (far, "range"),
    ];
    for (fit, fails) in rows {
        let failed = match fit.check() {
            Err(RejectedFit::Field(_)) => "field",
            Err(RejectedFit::Residual(_)) => "residual",
            Err(RejectedFit::OutOfRange(_)) => "range",
            Ok(()) => "nothing",
        };
        check!(failed == fails, "{fit:?}");
    }
}
