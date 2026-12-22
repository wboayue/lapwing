//! Fits a magnetometer's hard- and soft-iron calibration to readings taken while the vehicle
//! turns through every orientation: [`fit`].
//!
//! Turned through every orientation in a steady field, a clean magnetometer's readings cover a
//! sphere centered on zero. The vehicle's own magnetized parts shift that sphere (hard iron);
//! steel near the sensor stretches and skews it into an ellipsoid (soft iron). The fit finds
//! the ellipsoid, then the offset and the matrix that map it back onto a sphere, as ArduPilot's
//! `CompassCalibrator` does (a sphere, then an ellipsoid), here in one linear least-squares
//! step.
//!
//! A fit flies as the flight controller's nine `MAG_` params ([`MagFit::params`]) once it passes
//! [`MagFit::check`]: a field as strong as the Earth's, a small residual, and values the params
//! take.

use lapwing::Vec3;
use lapwing::controllers::InvalidConfig;
use lapwing::estimation::mag_calibration::MagCalibration;
use lapwing::estimation::mount::MountConfig;
use lapwing::nalgebra::{Matrix3, SMatrix, SVector, Vector3};
use lapwing::params::ParamTable;
use thiserror::Error;

#[cfg(test)]
mod tests;

/// Fewest readings a fit takes.
pub const MIN_SAMPLES: usize = 100;
/// Smallest spread of the readings' directions a fit takes: the smallest eigenvalue of their
/// unit vectors' second moment, which is 1/3 for directions spread over the whole sphere and 0
/// for turns about one axis only. A third of the full spread still pins all three axes.
pub const MIN_COVERAGE: f64 = 1.0 / 9.0;

/// Weakest field a fit flies at, in µT, itself accepted: PX4's `mag_calibrate_all` refuses a
/// sphere radius under 0.2 G (`math::isInRange`, both ends inclusive). The Earth's field is 25
/// to 65 µT at the surface; a weaker one is a fit gone wrong.
pub const MIN_FIELD_UT: f64 = 20.0;
/// Strongest field a fit flies at, in µT, itself accepted: PX4's `mag_calibrate_all` refuses
/// over 0.7 G, as for [`MIN_FIELD_UT`]. A stronger one is a magnet or steel close by (a desk
/// reads 67 µT, #837).
pub const MAX_FIELD_UT: f64 = 70.0;
/// Largest residual a fit flies at, in µT: ArduPilot's "Relaxed" `COMPASS_CAL_FIT` (32 mGauss),
/// which `CompassCalibrator::fit_acceptable_status` compares with the same RMS distance from
/// the sphere. Its default, 16 (1.6 µT), refuses the bare ARK FPV's own hand-turned fit
/// (2.67 µT, beside a 0.75 µT run over less of the sphere, #837).
pub const MAX_RESIDUAL_UT: f64 = 3.2;

/// A fitted calibration: `corrected = soft_iron · (raw − hard_iron_ut)`, as
/// `lapwing::estimation::mag_calibration::MagCalibration` applies it.
#[derive(Debug, Clone, PartialEq)]
pub struct MagFit {
    /// The vehicle's own field, in µT along the readings' axes (the board's).
    pub hard_iron_ut: Vector3<f64>,
    /// Maps the ellipsoid onto a sphere of the field's strength; determinant 1, so it reshapes
    /// without scaling the field overall.
    pub soft_iron: Matrix3<f64>,
    /// The field's strength after calibration, in µT: the sphere's radius.
    pub field_ut: f64,
    /// RMS of the corrected readings' distance from that sphere, in µT: noise and fit error.
    pub residual_ut: f64,
    /// Readings fitted.
    pub samples: usize,
    /// How well the readings' directions cover the sphere ([`MIN_COVERAGE`]).
    pub coverage: f64,
}

/// Why a fit failed.
#[derive(Debug, Clone, PartialEq, Error)]
pub enum FitError {
    /// Too few readings.
    #[error("{0} readings; a fit takes {MIN_SAMPLES}")]
    TooFewSamples(usize),
    /// The readings don't cover enough orientations: keep turning, through every axis.
    #[error(
        "the readings cover too few orientations ({0:.2} of {MIN_COVERAGE:.2} needed): turn the vehicle through every axis"
    )]
    PoorCoverage(f64),
    /// The readings fit no ellipsoid: a field that changed while turning, or a stuck sensor.
    #[error("the readings fit no ellipsoid")]
    NotAnEllipsoid,
}

/// Why a fit isn't flown ([`MagFit::check`]).
#[derive(Debug, Clone, PartialEq, Error)]
pub enum RejectedFit {
    /// The field is outside what the Earth's can be.
    #[error(
        "field {0:.1} µT, outside {MIN_FIELD_UT}–{MAX_FIELD_UT} µT: a magnet or steel nearby, or a bad fit"
    )]
    Field(f64),
    /// The readings sit too far from the fitted sphere.
    #[error(
        "residual {0:.2} µT, over {MAX_RESIDUAL_UT} µT: the field changed while turning, or the turn was too fast"
    )]
    Residual(f64),
    /// A value the `MAG_` params don't take.
    #[error("the fit is outside the params' ranges: {0}")]
    OutOfRange(InvalidConfig),
}

impl MagFit {
    /// The fit as the flight controller applies it, in `f32`: the soft iron's upper triangle,
    /// mirrored, as the `MAG_SOFT_` params set it.
    pub fn calibration(&self) -> MagCalibration {
        let soft = |row: usize, column: usize| self.soft_iron[(row.min(column), row.max(column))];
        MagCalibration {
            hard_iron_ut: Vec3::new(
                self.hard_iron_ut.x as f32,
                self.hard_iron_ut.y as f32,
                self.hard_iron_ut.z as f32,
            ),
            soft_iron: Matrix3::from_fn(|row, column| soft(row, column) as f32),
        }
    }

    /// The fit as the nine `MAG_` params, by name, in the flight controller's table order.
    ///
    /// ```
    /// # use lapwing::nalgebra::{Matrix3, Vector3};
    /// # use lapwing_tools::mag_fit::MagFit;
    /// let fit = MagFit {
    ///     hard_iron_ut: Vector3::new(-27.4, -55.8, -11.7),
    ///     soft_iron: Matrix3::identity(),
    ///     field_ut: 45.2,
    ///     residual_ut: 0.8,
    ///     samples: 1200,
    ///     coverage: 0.23,
    /// };
    /// let params = fit.params();
    /// assert_eq!(params[0], ("MAG_HARD_X", -27.4));
    /// assert_eq!(params[3], ("MAG_SOFT_XX", 1.0));
    /// assert!(fit.check().is_ok());
    /// ```
    pub fn params(&self) -> [(&'static str, f32); MAG_PARAMS] {
        let config = MountConfig {
            mag_calibration: self.calibration(),
            ..MountConfig::default()
        };
        let mut params = [("", 0.0); MAG_PARAMS];
        let mag = MountConfig::PARAMS
            .iter()
            .filter(|param| param.name().starts_with("MAG_"));
        for (slot, param) in params.iter_mut().zip(mag) {
            *slot = (param.name(), param.get(&config));
        }
        params
    }

    /// Whether the fit is fit to fly: its field within [`MIN_FIELD_UT`] to [`MAX_FIELD_UT`]
    /// (PX4's bounds), its residual at most [`MAX_RESIDUAL_UT`], and every value in the `MAG_`
    /// params' ranges ([`MagCalibration::validate`]).
    ///
    /// # Errors
    ///
    /// The first of those it fails, as a [`RejectedFit`].
    pub fn check(&self) -> Result<(), RejectedFit> {
        if !(MIN_FIELD_UT..=MAX_FIELD_UT).contains(&self.field_ut) {
            return Err(RejectedFit::Field(self.field_ut));
        }
        if !(0.0..=MAX_RESIDUAL_UT).contains(&self.residual_ut) {
            return Err(RejectedFit::Residual(self.residual_ut));
        }
        self.calibration()
            .validate()
            .map_err(RejectedFit::OutOfRange)
    }
}

/// How many `MAG_` params a fit sets: three hard iron, six soft iron.
pub const MAG_PARAMS: usize = 9;

/// The calibration that maps `readings` (µT, in the board's axes as `fc_diag raw` reports them)
/// onto a sphere.
///
/// # Errors
///
/// [`FitError::TooFewSamples`] under [`MIN_SAMPLES`]; [`FitError::PoorCoverage`] when the
/// readings turned about too few axes; [`FitError::NotAnEllipsoid`] when they fit none.
///
/// # Examples
///
/// ```
/// use lapwing::nalgebra::Vector3;
/// use lapwing_tools::mag_fit::fit;
///
/// // A 50 µT field turned through many orientations, shifted by 10 µT of hard iron.
/// let readings: Vec<_> = (0..400)
///     .map(|i| {
///         let z = 1.0 - 2.0 * (f64::from(i) + 0.5) / 400.0;
///         let angle = f64::from(i) * 2.399_963;
///         let r = (1.0 - z * z).sqrt();
///         Vector3::new(r * angle.cos(), r * angle.sin(), z) * 50.0 + Vector3::new(10.0, 0.0, -5.0)
///     })
///     .collect();
/// let fitted = fit(&readings).unwrap();
/// assert!((fitted.hard_iron_ut - Vector3::new(10.0, 0.0, -5.0)).norm() < 1e-6);
/// assert!((fitted.field_ut - 50.0).abs() < 1e-6);
/// ```
pub fn fit(readings: &[Vector3<f64>]) -> Result<MagFit, FitError> {
    if readings.len() < MIN_SAMPLES {
        return Err(FitError::TooFewSamples(readings.len()));
    }
    let quadric = fit_quadric(readings).ok_or(FitError::NotAnEllipsoid)?;
    let (hard_iron_ut, shape) = ellipsoid(&quadric).ok_or(FitError::NotAnEllipsoid)?;
    let coverage = coverage(readings, &hard_iron_ut);
    if coverage < MIN_COVERAGE {
        return Err(FitError::PoorCoverage(coverage));
    }
    // `shape` is the ellipsoid's (m − c)ᵀ·shape·(m − c) = 1. Its square root maps the ellipsoid
    // onto the unit sphere; scaled to determinant 1, onto a sphere of the field's strength.
    let eigen = shape.symmetric_eigen();
    if eigen.eigenvalues.iter().any(|&value| value <= 0.0) {
        return Err(FitError::NotAnEllipsoid);
    }
    let root = eigen.eigenvectors
        * Matrix3::from_diagonal(&eigen.eigenvalues.map(f64::sqrt))
        * eigen.eigenvectors.transpose();
    let field_ut = shape.determinant().powf(-1.0 / 6.0);
    let soft_iron = root * field_ut;
    let distances: Vec<f64> = readings
        .iter()
        .map(|reading| (soft_iron * (reading - hard_iron_ut)).norm() - field_ut)
        .collect();
    let residual_ut =
        (distances.iter().map(|d| d * d).sum::<f64>() / distances.len() as f64).sqrt();
    Ok(MagFit {
        hard_iron_ut,
        soft_iron,
        field_ut,
        residual_ut,
        samples: readings.len(),
        coverage,
    })
}

/// The quadric `a·x² + b·y² + c·z² + 2d·xy + 2e·xz + 2f·yz + 2g·x + 2h·y + 2i·z = 1` nearest
/// the readings in least squares, as `[a, b, c, d, e, f, g, h, i]`. The readings are centered
/// and scaled first, so the normal equations stay well conditioned for any field strength.
fn fit_quadric(readings: &[Vector3<f64>]) -> Option<Quadric> {
    let n = readings.len() as f64;
    let mean = readings.iter().sum::<Vector3<f64>>() / n;
    let scale = readings.iter().map(|r| (r - mean).norm()).sum::<f64>() / n;
    if scale <= 0.0 || !scale.is_finite() {
        return None;
    }
    let mut normal = SMatrix::<f64, 9, 9>::zeros();
    let mut rhs = SVector::<f64, 9>::zeros();
    for reading in readings {
        let p = (reading - mean) / scale;
        let (x, y, z) = (p.x, p.y, p.z);
        let row = SVector::<f64, 9>::from_column_slice(&[
            x * x,
            y * y,
            z * z,
            2.0 * x * y,
            2.0 * x * z,
            2.0 * y * z,
            2.0 * x,
            2.0 * y,
            2.0 * z,
        ]);
        normal += row * row.transpose();
        rhs += row;
    }
    let solution = normal.lu().solve(&rhs)?;
    Some(Quadric {
        solution,
        mean,
        scale,
    })
}

/// A quadric fitted in centered, scaled coordinates `p = (m − mean) / scale`.
struct Quadric {
    solution: SVector<f64, 9>,
    mean: Vector3<f64>,
    scale: f64,
}

/// The quadric's center (µT) and shape: `(m − center)ᵀ·shape·(m − center) = 1` in µT.
fn ellipsoid(quadric: &Quadric) -> Option<(Vector3<f64>, Matrix3<f64>)> {
    let s = &quadric.solution;
    let q = Matrix3::new(s[0], s[3], s[4], s[3], s[1], s[5], s[4], s[5], s[2]);
    let v = Vector3::new(s[6], s[7], s[8]);
    // pᵀQp + 2vᵀp = 1 is (p − p₀)ᵀQ(p − p₀) = 1 + p₀ᵀQp₀ with p₀ = −Q⁻¹v.
    let center_p = -q.try_inverse()? * v;
    let level = 1.0 + (center_p.transpose() * q * center_p)[0];
    if level <= 0.0 || !level.is_finite() {
        return None;
    }
    let shape_p = q / level;
    let center_ut = quadric.mean + center_p * quadric.scale;
    let shape_ut = shape_p / (quadric.scale * quadric.scale);
    Some((center_ut, shape_ut))
}

/// The smallest eigenvalue of the readings' directions' second moment, about `center`.
fn coverage(readings: &[Vector3<f64>], center: &Vector3<f64>) -> f64 {
    let moment = readings
        .iter()
        .filter_map(|reading| (reading - center).try_normalize(0.0))
        .fold(Matrix3::zeros(), |sum, unit| sum + unit * unit.transpose())
        / readings.len() as f64;
    moment.symmetric_eigenvalues().min()
}
