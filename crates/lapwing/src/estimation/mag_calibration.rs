//! Takes the vehicle's own magnetic field out of a magnetometer's readings.

use nalgebra::Matrix3;

use crate::Vec3;

#[cfg(test)]
mod tests;

/// Hard- and soft-iron calibration, in the magnetometer's own axes.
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
    /// The vehicle's own field, in µT, along the sensor's X, Y, and Z.
    pub hard_iron_ut: Vec3,
    /// Maps the offset-free readings from an ellipsoid onto a sphere; the identity when the
    /// vehicle bends the field nowhere. Dimensionless.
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
