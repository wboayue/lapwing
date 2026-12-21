//! From sensor readings to the vehicle state, and estimates built beyond it.
//!
//! On hardware the state is worked out from sensors in two steps, each behind a trait:
//!
//! - [`Sensors`] reads the hardware (or a simulator's synthesized readings) into a
//!   [`SensorFrame`];
//! - an [`Estimator`] fuses each frame into a [`VehicleState`](crate::VehicleState) and says
//!   which parts of it can be trusted ([`EstimatorHealth`]).
//!
//! [`Fused`] joins the two into the [`StateSource`](crate::StateSource) the flight loop reads,
//! so neither the loop nor a simulator backend that reports the true state knows about sensors.
//! Both it and [`Sensed`](crate::Sensed) count each sensor's readings in [`SensorStats`], for a
//! health report.
//!
//! [`complementary`] is the reference estimator: attitude and height from an IMU, a
//! magnetometer, and a barometer.
//!
//! [`synthetic`] makes up the readings from a simulator's true state, so an estimator flies
//! there too.
//!
//! [`mag_calibration`] takes the vehicle's own field out of a magnetometer's readings.
//!
//! [`mount`] turns the board's readings into the airframe's axes: each sensor's mounting on the
//! board, and the board's rotation in the airframe ([`Mounted`](mount::Mounted)).
//!
//! [`wind`] estimates the wind from the state.

pub mod complementary;
mod fused;
#[cfg(feature = "fusion-nav")]
pub mod fusion_nav;
pub mod mag_calibration;
pub mod mount;
mod sensor_stats;
mod sensors;
pub mod synthetic;
#[cfg(test)]
mod test_support;
pub mod wind;

pub use fused::{Estimator, EstimatorHealth, Fused};
pub use sensor_stats::{
    DEFAULT_BARO_STALE_AFTER_S, DEFAULT_GNSS_STALE_AFTER_S, DEFAULT_IMU_STALE_AFTER_S,
    DEFAULT_MAG_STALE_AFTER_S, DEFAULT_RC_STALE_AFTER_S, SENSOR_KINDS, SensorConfig, SensorKind,
    SensorReport, SensorStats, SensorStatsConfig, SensorStatus,
};
pub use sensors::{BaroSample, GnssFix, GnssSample, ImuSample, MagSample, SensorFrame, Sensors};
