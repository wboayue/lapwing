//! The ARK FPV's magnetometer: how its IIS2MDC sits on the board, and the calibration the board
//! flies until a fit of its own is applied (the `MAG_` params, `fc_diag mag-cal --apply`).

use lapwing::Vec3;
use lapwing::estimation::mag_calibration::MagCalibration;
use lapwing::estimation::mount::{AxisMap, MountConfig};
use lapwing::nalgebra::Matrix3;

#[cfg(test)]
mod tests;

/// Which of the driver's axes (the chip's, Z negated) points forward, right, and down on the
/// board: all of them, as PX4's `boards/ark/fpv` starts the IIS2MDC with no rotation after its
/// driver negates Z. Turning the board on the bench reads north X+, east Y−, and down Z+ (#132).
pub const MAG_MOUNT: AxisMap = AxisMap::IDENTITY;

/// The bare board's hard and soft iron, in the board's axes, fitted by `fc_diag mag-cal` on the
/// bench: two runs put the hard iron within 1.1 µT of each other on every axis (#132). The
/// default the `MAG_` params report and a ground station's reset restores; a board mounted in a
/// vehicle, near its motors and battery leads, needs its own fit, applied as params.
pub const MAG_CALIBRATION: MagCalibration = MagCalibration {
    hard_iron_ut: Vec3::new(-27.365, -55.823, -11.705),
    soft_iron: Matrix3::new(
        0.99701, 0.04216, 0.00001, //
        0.04216, 0.98261, 0.04486, //
        0.00001, 0.04486, 1.02466,
    ),
};

/// The mount config the board flies before its saved params load: no rotation in the airframe,
/// and [`MAG_CALIBRATION`].
///
/// ```
/// use lapwing::estimation::mount::BoardRotation;
/// use lapwing_drivers::boards::ark_fpv;
///
/// let config = ark_fpv::mount_config();
/// assert_eq!(config.rotation(), Some(BoardRotation::None));
/// assert_eq!(config.mag_calibration, ark_fpv::MAG_CALIBRATION);
/// ```
pub fn mount_config() -> MountConfig {
    MountConfig {
        mag_calibration: MAG_CALIBRATION,
        ..MountConfig::default()
    }
}
