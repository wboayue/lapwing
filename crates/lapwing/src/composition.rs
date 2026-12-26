//! Combinators that build one pipeline component out of several.
//!
//! - [`ComposedVehicle`] joins an independent [`StateSource`] and [`Actuator`] into a
//!   [`Vehicle`], e.g. an IMU/estimator and an ESC driver on hardware. The two halves don't see
//!   each other, so it doesn't fit a state source that needs the actuator's data (such as a
//!   simulator bridge's truth state); that case is [`Sensed`].
//! - [`Sensed`] flies a simulator backend on an estimate: it makes sensor readings up from the
//!   backend's true state, and fuses them.
//! - `(A, B)` is a [`TelemetryPublisher`] that fans each record out to both sinks; nest tuples
//!   for more. `()` is the no-op sink.
//!
//! All are allocation-free and add no dynamic dispatch.
//!
//! ```
//! # use std::time::Duration;
//! # use lapwing::{ActuatorCommand, Command, ControlOutput, Saturation, Setpoint, VehicleState};
//! use lapwing::{TelemetryPublisher, TelemetryRecord};
//!
//! #[derive(Default)]
//! struct Counter(u32);
//! impl TelemetryPublisher for Counter {
//!     fn publish(&mut self, _record: &TelemetryRecord) {
//!         self.0 += 1;
//!     }
//! }
//!
//! // A ground-station sink, a log sink, and `()` where a slot needs no sink.
//! let mut sinks = (Counter::default(), (Counter::default(), ()));
//! # let (command, setpoint, state, control, actuators) = (Command::default(), Setpoint::Attitude(Default::default()), VehicleState::default(), ControlOutput::default(), ActuatorCommand::default());
//! # let record = TelemetryRecord { tick: 0, time: Duration::ZERO, dt: Duration::from_millis(4), elapsed: Duration::from_millis(4), armed: false, command: &command, setpoint: &setpoint, state: &state, control: &control, actuators: &actuators, saturation: Saturation::default(), failsafe: None, flight_mode: Default::default(), wind: None, landed: None, estimator_health: None, crashed: false };
//! sinks.publish(&record);
//! assert_eq!((sinks.0.0, sinks.1.0.0), (1, 1));
//! ```
//!
//! [`Vehicle`]: crate::Vehicle

use core::time::Duration;

use crate::estimation::synthetic::SensorModel;
use crate::estimation::{Estimator, EstimatorHealth, SensorStats};
use crate::params::Params;
use crate::{
    Actuator, ActuatorCommand, StateSource, TelemetryPublisher, TelemetryRecord, VehicleState,
};

#[cfg(test)]
mod tests;

/// A [`Vehicle`](crate::Vehicle) made of a separate state source and actuator.
///
/// `state` goes to `S`, `actuate` to `A`; `Vehicle` itself comes from the blanket
/// impl. Use it when sensing and actuation are different components, which is the normal
/// case on hardware.
///
/// # Examples
///
/// ```
/// use std::time::Duration;
/// use lapwing::{
///     Actuator, ActuatorCommand, ComposedVehicle, StateSource, Vehicle, VehicleState,
/// };
///
/// struct Imu;
/// impl StateSource for Imu {
///     fn state(&mut self, _dt: Duration) -> VehicleState {
///         VehicleState::default()
///     }
/// }
///
/// struct Escs {
///     last: ActuatorCommand,
/// }
/// impl Actuator for Escs {
///     fn actuate(&mut self, command: &ActuatorCommand) {
///         self.last = *command;
///     }
/// }
///
/// fn fly(vehicle: &mut impl Vehicle) {
///     let _state = vehicle.state(Duration::from_millis(4));
///     vehicle.actuate(&ActuatorCommand { motors: [0.5; 8], ..Default::default() });
/// }
///
/// let mut vehicle = ComposedVehicle::new(Imu, Escs { last: ActuatorCommand::default() });
/// fly(&mut vehicle);
/// assert_eq!(vehicle.actuator().last.motors[0], 0.5);
/// ```
#[derive(Debug, Clone, Default)]
pub struct ComposedVehicle<S, A> {
    source: S,
    actuator: A,
}

impl<S, A> ComposedVehicle<S, A> {
    /// Pairs a state source with an actuator.
    pub fn new(source: S, actuator: A) -> Self {
        ComposedVehicle { source, actuator }
    }

    /// The state-source half.
    pub fn source(&self) -> &S {
        &self.source
    }

    /// The actuator half.
    pub fn actuator(&self) -> &A {
        &self.actuator
    }

    /// Splits back into `(source, actuator)`.
    pub fn into_parts(self) -> (S, A) {
        (self.source, self.actuator)
    }
}

impl<S: StateSource, A> StateSource for ComposedVehicle<S, A> {
    fn state(&mut self, dt: Duration) -> VehicleState {
        self.source.state(dt)
    }

    fn estimator_health(&self) -> Option<EstimatorHealth> {
        self.source.estimator_health()
    }

    fn params(&self) -> Option<&dyn Params> {
        self.source.params()
    }

    fn params_mut(&mut self) -> Option<&mut dyn Params> {
        self.source.params_mut()
    }
}

impl<S, A: Actuator> Actuator for ComposedVehicle<S, A> {
    fn actuate(&mut self, actuator_command: &ActuatorCommand) {
        self.actuator.actuate(actuator_command);
    }
}

/// Which state a [`Sensed`] vehicle hands the flight loop. The estimator runs either way.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum FlyOn {
    /// The simulator's true state: what goes wrong in flight is the controllers', and the
    /// estimate can be compared on a flight that doesn't depend on it.
    #[default]
    Truth,
    /// The estimate, as on hardware.
    Estimate,
}

/// A simulated [`Vehicle`](crate::Vehicle) `V` flown as if it had sensors: each tick a
/// [`SensorModel`] reads the true state `V` reports, and the estimator `E` works the state out
/// again from the readings.
///
/// Both states are kept ([`truth`](Self::truth), [`estimate`](Self::estimate)), so the
/// estimator's error can be recorded; [`FlyOn`] picks the one the loop flies on. The readings
/// are counted as on a board ([`sensor_stats`](Self::sensor_stats)). Actuator commands go
/// straight to `V`.
///
/// # Examples
///
/// ```
/// use std::time::Duration;
/// use lapwing::estimation::complementary::ComplementaryFilter;
/// use lapwing::estimation::synthetic::SensorModel;
/// use lapwing::testing::NullVehicle;
/// use lapwing::{FlyOn, Sensed, StateSource, VehicleState};
///
/// let simulator = NullVehicle::with_state(VehicleState {
///     position_m: [4.0, 0.0, 10.0].into(),
///     ..Default::default()
/// });
/// let mut vehicle = Sensed::new(
///     simulator,
///     SensorModel::default(),
///     ComplementaryFilter::default(),
///     FlyOn::Estimate,
/// );
///
/// let flown = vehicle.state(Duration::ZERO);
/// assert!((flown.position_m.z - 10.0).abs() < 1.0); // the barometer's, noise and all
/// assert!(flown.position_m.x.is_nan()); // this filter has no position sensor
/// assert_eq!(vehicle.truth().position_m.x, 4.0);
/// ```
#[derive(Debug, Clone)]
pub struct Sensed<V, E> {
    vehicle: V,
    sensors: SensorModel,
    estimator: E,
    fly_on: FlyOn,
    truth: VehicleState,
    estimate: VehicleState,
    stats: SensorStats,
}

impl<V, E> Sensed<V, E> {
    /// Reads `vehicle`'s true state through `sensors` into `estimator`, and flies on what
    /// `fly_on` says.
    pub fn new(vehicle: V, sensors: SensorModel, estimator: E, fly_on: FlyOn) -> Self {
        Sensed {
            vehicle,
            sensors,
            estimator,
            fly_on,
            truth: VehicleState::default(),
            estimate: VehicleState::default(),
            stats: SensorStats::default(),
        }
    }

    /// Counts the readings in `stats` instead, e.g. one on the vehicle's own
    /// [`SensorStatsConfig`](crate::estimation::SensorStatsConfig).
    pub fn with_sensor_stats(mut self, stats: SensorStats) -> Self {
        self.stats = stats;
        self
    }

    /// The simulated vehicle.
    pub fn vehicle(&self) -> &V {
        &self.vehicle
    }

    /// The estimator, e.g. for its [`health`](Estimator::health).
    pub fn estimator(&self) -> &E {
        &self.estimator
    }

    /// Each sensor's counts, for a health report.
    pub fn sensor_stats(&self) -> &SensorStats {
        &self.stats
    }

    /// The last tick's true state; the default one before the first
    /// [`state`](StateSource::state).
    pub fn truth(&self) -> &VehicleState {
        &self.truth
    }

    /// The last tick's estimate; the default state before the first
    /// [`state`](StateSource::state).
    pub fn estimate(&self) -> &VehicleState {
        &self.estimate
    }
}

impl<V, E: Estimator> Sensed<V, E> {
    /// What the state the loop flies on can be trusted for: everything on the truth, the
    /// estimator's [`health`](Estimator::health) on the estimate. What an
    /// [`EstimatorFailsafe`](crate::commanders::EstimatorFailsafe) is handed.
    ///
    /// # Examples
    ///
    /// ```
    /// use lapwing::estimation::complementary::ComplementaryFilter;
    /// use lapwing::estimation::synthetic::SensorModel;
    /// use lapwing::testing::NullVehicle;
    /// use lapwing::{FlyOn, Sensed};
    ///
    /// let sensed = |fly_on| {
    ///     let filter = ComplementaryFilter::default();
    ///     Sensed::new(NullVehicle::new(), SensorModel::default(), filter, fly_on)
    /// };
    /// assert!(sensed(FlyOn::Truth).health().horizontal);
    /// assert!(!sensed(FlyOn::Estimate).health().tilt); // nothing read yet
    /// ```
    pub fn health(&self) -> EstimatorHealth {
        match self.fly_on {
            FlyOn::Truth => EstimatorHealth {
                tilt: true,
                heading: true,
                vertical: true,
                horizontal: true,
            },
            FlyOn::Estimate => self.estimator.health(),
        }
    }
}

impl<V: StateSource, E: Estimator> StateSource for Sensed<V, E> {
    fn state(&mut self, dt: Duration) -> VehicleState {
        self.truth = self.vehicle.state(dt);
        let frame = self.sensors.sample(dt, &self.truth);
        self.stats.update(dt, &frame);
        self.estimate = self.estimator.estimate(dt, &frame);
        match self.fly_on {
            FlyOn::Truth => self.truth.clone(),
            FlyOn::Estimate => self.estimate.clone(),
        }
    }

    /// The estimator's own [`health`](Estimator::health), on either [`FlyOn`]: flown on the
    /// truth, it says how the estimate running beside it would fare. What the flown state can
    /// be trusted for is [`Sensed::health`].
    fn estimator_health(&self) -> Option<EstimatorHealth> {
        Some(self.estimator.health())
    }
}

impl<V: Actuator, E> Actuator for Sensed<V, E> {
    fn actuate(&mut self, actuator_command: &ActuatorCommand) {
        self.vehicle.actuate(actuator_command);
    }
}

/// The no-op sink: discards every record. Use it where a loop needs a publisher but nothing
/// should be published, or as a placeholder slot in a tuple fan-out.
impl TelemetryPublisher for () {
    fn publish(&mut self, _record: &TelemetryRecord) {}
}

/// Fans each record out to both publishers, first `A` then `B`.
impl<A: TelemetryPublisher, B: TelemetryPublisher> TelemetryPublisher for (A, B) {
    fn publish(&mut self, record: &TelemetryRecord) {
        self.0.publish(record);
        self.1.publish(record);
    }
}
