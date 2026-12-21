//! Takes the vehicle's own magnetic field out of a magnetometer's readings.

use nalgebra::Matrix3;

use crate::Vec3;
use crate::controllers::{InvalidConfig, check};

#[cfg(test)]
mod tests;

/// Hard- and soft-iron calibration, in the board's axes: the magnetometer's readings after its
/// mounting on the board ([`AxisMap`](super::mount::AxisMap)), before the board's rotation in
/// the airframe ([`Mounted`](super::mount::Mounted) applies both in that order).
///
/// The vehicle carries magnetized parts (motors, screws, battery leads) whose field turns
/// with it: a constant offset added to every reading, the **hard iron**. Soft iron (steel
/// that bends the Earth's field) stretches and skews the readings instead, so a full turn
/// traces an ellipsoid rather than a sphere. Calibration subtracts the offset, then maps the
/// ellipsoid back onto a sphere: `corrected = soft_iron · (raw − hard_iron)`.
///
/// ```
/// use lapwing::Vec3;
/// use lapwing::estimation::mag_calibration::MagCalibration;
///
/// let calibration = MagCalibration {
///     hard_iron_ut: Vec3::new(12.0, -4.0, 30.0),
///     ..MagCalibration::default()
/// };
/// assert_eq!(calibration.apply(&Vec3::new(32.0, -4.0, 70.0)), Vec3::new(20.0, 0.0, 40.0));
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MagCalibration {
    /// The vehicle's own field, in µT, along the board's forward, right, and down: subtracted
    /// from each reading, as PX4's `CAL_MAG0_XOFF` is (ArduPilot's `COMPASS_OFS_X` holds the
    /// negative, added).
    pub hard_iron_ut: Vec3,
    /// Maps the offset-free readings from an ellipsoid onto a sphere; the identity when the
    /// vehicle bends the field nowhere. Dimensionless and symmetric, as a fit gives it.
    pub soft_iron: Matrix3<f32>,
}

impl Default for MagCalibration {
    /// No correction: zero offset, identity soft iron.
    fn default() -> Self {
        Self {
            hard_iron_ut: Vec3::zeros(),
            soft_iron: Matrix3::identity(),
        }
    }
}

impl MagCalibration {
    /// A raw reading, in µT in the sensor's axes, with the vehicle's field taken out. A reading
    /// with a NaN or infinite axis comes out non-finite, never as a finite field, so the
    /// estimator, which drops non-finite fields, never takes it for one.
    pub fn apply(&self, raw_ut: &Vec3) -> Vec3 {
        self.soft_iron * (raw_ut - self.hard_iron_ut)
    }
}

/// Largest hard iron [`MagCalibration::validate`] accepts on each axis, in µT. ArduPilot refuses
/// a fit's offsets past `COMPASS_OFFS_MAX` (1800 mGauss, 180 µT, by default); this leaves room
/// for a board close to a magnetized mount, and is far inside the IIS2MDC's ±4900 µT range.
pub const MAX_HARD_IRON_UT: f32 = 300.0;
/// Smallest soft-iron diagonal [`MagCalibration::validate`] accepts: halving an axis.
pub const MIN_SOFT_IRON_DIAGONAL: f32 = 0.5;
/// Largest soft-iron diagonal [`MagCalibration::validate`] accepts: doubling an axis.
/// ArduPilot's `CompassCalibrator` accepts 0.2 to 5; fits on the ARK FPV are within 3% of 1.
pub const MAX_SOFT_IRON_DIAGONAL: f32 = 2.0;
/// Largest soft-iron off-diagonal [`MagCalibration::validate`] accepts, either sign. ArduPilot's
/// `CompassCalibrator` accepts under 1; fits on the ARK FPV are under 0.05. With every diagonal
/// at least [`MIN_SOFT_IRON_DIAGONAL`] and each row's two off-diagonals at most this, each row's
/// diagonal outweighs the rest of its row, so every symmetric matrix in range is positive
/// definite: no mix of values in range, set in any order, turns or flattens the field.
pub const MAX_SOFT_IRON_OFF_DIAGONAL: f32 = 0.2;

impl MagCalibration {
    /// Checks the calibration is one a fit could give: each hard-iron axis within
    /// ±[`MAX_HARD_IRON_UT`], the soft iron symmetric, its diagonal from
    /// [`MIN_SOFT_IRON_DIAGONAL`] to [`MAX_SOFT_IRON_DIAGONAL`] and the rest within
    /// ±[`MAX_SOFT_IRON_OFF_DIAGONAL`], all inclusive. NaN and infinities fail.
    ///
    /// ```
    /// use lapwing::Vec3;
    /// use lapwing::estimation::mag_calibration::MagCalibration;
    ///
    /// assert!(MagCalibration::default().validate().is_ok());
    /// let far = MagCalibration { hard_iron_ut: Vec3::new(0.0, 400.0, 0.0), ..Default::default() };
    /// assert!(far.validate().is_err());
    /// ```
    ///
    /// # Errors
    ///
    /// [`InvalidConfig`] naming `hard_iron_ut` or `soft_iron`.
    pub fn validate(&self) -> Result<(), InvalidConfig> {
        let hard_iron_in_range = self
            .hard_iron_ut
            .iter()
            .all(|axis_ut| (-MAX_HARD_IRON_UT..=MAX_HARD_IRON_UT).contains(axis_ut));
        check(
            "hard_iron_ut",
            hard_iron_in_range,
            "within ±300 µT on each axis",
        )?;
        check(
            "soft_iron",
            self.soft_iron == self.soft_iron.transpose(),
            "symmetric",
        )?;
        let diagonal_in_range = self
            .soft_iron
            .diagonal()
            .iter()
            .all(|scale| (MIN_SOFT_IRON_DIAGONAL..=MAX_SOFT_IRON_DIAGONAL).contains(scale));
        check("soft_iron", diagonal_in_range, "a diagonal from 0.5 to 2")?;
        let off_diagonal_in_range = [(0, 1), (0, 2), (1, 2)].into_iter().all(|(row, column)| {
            (-MAX_SOFT_IRON_OFF_DIAGONAL..=MAX_SOFT_IRON_OFF_DIAGONAL)
                .contains(&self.soft_iron[(row, column)])
        });
        check(
            "soft_iron",
            off_diagonal_in_range,
            "off-diagonals within ±0.2",
        )
    }
}
