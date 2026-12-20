//! Joins sensors and an estimator into the flight loop's state source: see [`Fused`].

use core::time::Duration;

use super::{SensorFrame, SensorStats, Sensors};
use crate::params::Params;
use crate::{StateSource, VehicleState};

#[cfg(test)]
mod tests;

/// Fuses sensor readings into the vehicle state.
///
/// An implementor follows the [input policy](https://github.com/wboayue/lapwing/blob/main/architecture.md#input-policy-no-panics-in-the-tick):
/// a non-finite reading counts as a missing one, and neither panics nor stays in the estimate.
///
/// What it has never had a measurement for, it reports as NaN, not 0: the controllers fly
/// level on an unknown position, while a 0 reads as a measured one that never changes. Sent to
/// a waypoint 10 m off on such a 0, a sim copter was 489 m away 30 s later (#241).
pub trait Estimator {
    /// Advances by `dt` with the tick's readings and returns the state, in the
    /// [`VehicleState` frame contract](VehicleState#frame-contract).
    ///
    /// The first call, made once before the control loop starts, passes `Duration::ZERO`:
    /// start from `frame` without integrating.
    fn estimate(&mut self, dt: Duration, frame: &SensorFrame) -> VehicleState;

    /// Which parts of the last estimate can be trusted. Required, with no healthy default:
    /// failsafes and arming checks act on it.
    fn health(&self) -> EstimatorHealth;
}

/// Which parts of an estimate can be flown on. The default trusts nothing.
///
/// Separate flags because the sensors are: without a position source a copter still has a tilt,
/// heading, and height to hold, and can land on them.
///
/// # Examples
///
/// ```
/// use lapwing::estimation::EstimatorHealth;
///
/// // IMU, barometer, and magnetometer working; nothing measures horizontal position.
/// let health = EstimatorHealth { tilt: true, heading: true, vertical: true, horizontal: false };
/// assert_ne!(health, EstimatorHealth::default());
/// ```
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct EstimatorHealth {
    /// Roll, pitch, and the body rates: the least a vehicle needs to stay upright.
    pub tilt: bool,
    /// Heading.
    pub heading: bool,
    /// Altitude and climb rate.
    pub vertical: bool,
    /// Position and velocity, north and east.
    pub horizontal: bool,
}

/// A [`StateSource`] made of [`Sensors`] and an [`Estimator`]: each tick reads the sensors,
/// counts the readings ([`sensor_stats`](Self::sensor_stats)), then fuses them.
///
/// The shape on hardware, beside an actuator in a [`ComposedVehicle`](crate::ComposedVehicle).
/// From a running [`FlightLoop`](crate::FlightLoop) the estimator's health is
/// `flight_loop.vehicle().source().estimator().health()`; each tick's
/// [`TelemetryRecord`](crate::TelemetryRecord) carries it too.
///
/// # Examples
///
/// ```
/// use std::time::Duration;
/// use lapwing::estimation::{Estimator, EstimatorHealth, Fused, SensorFrame, Sensors};
/// use lapwing::testing::NullVehicle;
/// use lapwing::{ComposedVehicle, StateSource, Vec3, VehicleState};
///
/// struct Board;
/// impl Sensors for Board {
///     fn sample(&mut self, _dt: Duration) -> SensorFrame {
///         SensorFrame::default()
///     }
/// }
///
/// /// Reports the barometer's altitude, and nothing else.
/// struct AltitudeOnly {
///     altitude_m: f32,
/// }
/// impl Estimator for AltitudeOnly {
///     fn estimate(&mut self, _dt: Duration, frame: &SensorFrame) -> VehicleState {
///         if let Some(baro) = frame.baro {
///             self.altitude_m = baro.altitude_m;
///         }
///         VehicleState {
///             position_m: Vec3::new(f32::NAN, f32::NAN, self.altitude_m),
///             ..Default::default()
///         }
///     }
///     fn health(&self) -> EstimatorHealth {
///         EstimatorHealth { vertical: self.altitude_m.is_finite(), ..Default::default() }
///     }
/// }
///
/// let source = Fused::new(Board, AltitudeOnly { altitude_m: f32::NAN });
/// let mut vehicle = ComposedVehicle::new(source, NullVehicle::new());
/// vehicle.state(Duration::ZERO);
/// assert!(!vehicle.source().estimator().health().vertical); // no reading yet
/// ```
#[derive(Debug, Clone, Default)]
pub struct Fused<S, E> {
    sensors: S,
    estimator: E,
    stats: SensorStats,
}

impl<S, E> Fused<S, E> {
    /// Feeds `sensors`' readings to `estimator`, counting them on the default
    /// [`SensorStatsConfig`](super::SensorStatsConfig).
    pub fn new(sensors: S, estimator: E) -> Self {
        Fused {
            sensors,
            estimator,
            stats: SensorStats::default(),
        }
    }

    /// Counts the readings in `stats` instead, e.g. one on the vehicle's own
    /// [`SensorStatsConfig`](super::SensorStatsConfig).
    pub fn with_sensor_stats(mut self, stats: SensorStats) -> Self {
        self.stats = stats;
        self
    }

    /// The sensors.
    pub fn sensors(&self) -> &S {
        &self.sensors
    }

    /// The estimator.
    pub fn estimator(&self) -> &E {
        &self.estimator
    }

    /// Each sensor's counts, for a health report.
    pub fn sensor_stats(&self) -> &SensorStats {
        &self.stats
    }

    /// Splits back into `(sensors, estimator)`.
    pub fn into_parts(self) -> (S, E) {
        (self.sensors, self.estimator)
    }
}

impl<S: Sensors, E: Estimator> StateSource for Fused<S, E> {
    fn state(&mut self, dt: Duration) -> VehicleState {
        let frame = self.sensors.sample(dt);
        self.stats.update(dt, &frame);
        self.estimator.estimate(dt, &frame)
    }

    fn estimator_health(&self) -> Option<EstimatorHealth> {
        Some(self.estimator.health())
    }

    /// The sensors' params ([`Sensors::params`]).
    fn params(&self) -> Option<&dyn Params> {
        self.sensors.params()
    }

    fn params_mut(&mut self) -> Option<&mut dyn Params> {
        self.sensors.params_mut()
    }
}
