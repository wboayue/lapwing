//! Recording an estimator against the truth, in a simulator that reports the true state.
//!
//! [`RecordedSensed`] wraps a [`Sensed`] vehicle and shares each tick's true state and estimate
//! with [`EstimationColumns`], which adds them to a recorder's columns ([`crate::recorder`]),
//! with the estimator's health from the record. A [`TelemetryRecord`] holds only the state
//! flown on.
//!
//! [`EstimationFeed`] fills the same columns from outside a vehicle: a host that gets the
//! estimate elsewhere, such as a board flying over a hardware-in-the-loop link, or a flight log
//! replayed with no truth beside it.
//!
//! [`EstimatorChoice`] is either core estimator, so one pipeline type runs the one a command
//! line picks.
//!
//! # Examples
//!
//! ```
//! use lapwing::estimation::complementary::ComplementaryFilter;
//! use lapwing::estimation::synthetic::SensorModel;
//! use lapwing::testing::NullVehicle;
//! use lapwing::{FlyOn, Sensed};
//! use lapwing_sitl::estimation::RecordedSensed;
//! use lapwing_sitl::recorder::{CopterColumns, CsvRecorder};
//!
//! let simulator = NullVehicle::new(); // a simulator backend
//! let vehicle = RecordedSensed::new(Sensed::new(
//!     simulator,
//!     SensorModel::default(),
//!     ComplementaryFilter::default(),
//!     FlyOn::Truth,
//! ));
//! // `None` records nothing; both go to the flight loop.
//! let recorder = CsvRecorder::create(None::<&str>, vehicle.columns(CopterColumns));
//! # assert!(recorder.is_ok());
//! ```

use std::borrow::Cow;
use std::io::{self, Write};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::time::Duration;

use lapwing::estimation::complementary::ComplementaryFilter;
use lapwing::estimation::fusion_nav::{FusionNav, FusionNavConfig};
use lapwing::estimation::synthetic::SensorModelConfig;
use lapwing::estimation::{Estimator, EstimatorHealth, SensorFrame};
use lapwing::{
    Actuator, ActuatorCommand, ControlInput, Sensed, StateSource, TelemetryRecord, Vec3,
    VehicleState, euler_angles,
};

use crate::recorder::Columns;

#[cfg(test)]
mod tests;

/// A [`Sensed`] vehicle that flies as it would alone, and shares what its
/// [`columns`](Self::columns) record.
#[derive(Debug)]
pub struct RecordedSensed<V, E> {
    sensed: Sensed<V, E>,
    latest: Latest,
}

impl<V, E> RecordedSensed<V, E> {
    /// Wraps `sensed`.
    pub fn new(sensed: Sensed<V, E>) -> Self {
        RecordedSensed {
            sensed,
            latest: Latest::default(),
        }
    }

    /// The vehicle inside.
    pub fn sensed(&self) -> &Sensed<V, E> {
        &self.sensed
    }

    /// `columns`, followed by this vehicle's [`EstimationColumns`].
    pub fn columns<C: Columns>(&self, columns: C) -> EstimationColumns<C> {
        EstimationColumns {
            columns,
            latest: self.latest.clone(),
        }
    }
}

impl<V: StateSource, E: Estimator> StateSource for RecordedSensed<V, E> {
    fn state(&mut self, dt: Duration) -> VehicleState {
        let state = self.sensed.state(dt);
        *self.latest.lock() = Tick {
            truth: Some(self.sensed.truth().clone()),
            estimate: self.sensed.estimate().clone(),
        };
        state
    }

    fn estimator_health(&self) -> Option<EstimatorHealth> {
        self.sensed.estimator_health()
    }
}

impl<V: Actuator, E> Actuator for RecordedSensed<V, E> {
    fn actuate(&mut self, actuator_command: &ActuatorCommand) {
        self.sensed.actuate(actuator_command);
    }
}

/// The reference filter or the board's, picked at run time.
///
/// # Examples
///
/// ```
/// use std::time::Duration;
/// use lapwing::estimation::{Estimator, SensorFrame};
/// use lapwing_sitl::estimation::EstimatorChoice;
///
/// let mut estimator = EstimatorChoice::FusionNav(Default::default());
/// estimator.estimate(Duration::ZERO, &SensorFrame::default());
/// assert!(!estimator.health().tilt); // aligning
/// ```
#[derive(Debug, Clone)]
pub enum EstimatorChoice {
    /// [`ComplementaryFilter`], the reference.
    Complementary(ComplementaryFilter),
    /// [`FusionNav`], the board's; boxed, since its filter is 6 KB.
    FusionNav(Box<FusionNav>),
}

impl EstimatorChoice {
    /// [`FusionNav`] told the barometer noise `sensors` synthesize. Its default noise is a real
    /// barometer's (PX4's 3.5 m); against the far quieter synthesized one, that leaves the height
    /// leaning on the accelerometer (0.34 m RMS height error on a RealFlight figure-eight, 0.02 m
    /// when told; #92).
    ///
    /// # Examples
    ///
    /// ```
    /// use lapwing::estimation::synthetic::{SensorModel, SensorModelConfig};
    /// use lapwing_sitl::estimation::EstimatorChoice;
    ///
    /// let sensors = SensorModelConfig::default();
    /// // The readings and the estimator agree on the barometer's noise.
    /// let (model, estimator) = (SensorModel::new(sensors), EstimatorChoice::fusion_nav_for(&sensors));
    /// # let _ = (model, estimator);
    /// ```
    pub fn fusion_nav_for(sensors: &SensorModelConfig) -> Self {
        EstimatorChoice::FusionNav(Box::new(FusionNav::new(FusionNavConfig {
            baro_noise_m: sensors.baro_noise_m,
            ..FusionNavConfig::default()
        })))
    }
}

impl Estimator for EstimatorChoice {
    fn estimate(&mut self, dt: Duration, frame: &SensorFrame) -> VehicleState {
        match self {
            EstimatorChoice::Complementary(filter) => filter.estimate(dt, frame),
            EstimatorChoice::FusionNav(filter) => filter.estimate(dt, frame),
        }
    }

    fn health(&self) -> EstimatorHealth {
        match self {
            EstimatorChoice::Complementary(filter) => filter.health(),
            EstimatorChoice::FusionNav(filter) => filter.health(),
        }
    }
}

/// One tick's true state and estimate.
#[derive(Debug, Default)]
struct Tick {
    /// `None` where the host has no truth ([`EstimationFeed::set_estimate`]).
    truth: Option<VehicleState>,
    estimate: VehicleState,
}

/// Feeds [`EstimationColumns`] each tick's true state and estimate from outside a vehicle: a
/// hardware-in-the-loop host gets the estimate from the board's telemetry and the truth from its
/// simulator, then publishes the board's record to the columns. A flight log's replay has the
/// estimate alone ([`set_estimate`](Self::set_estimate)).
///
/// # Examples
///
/// ```
/// use lapwing::VehicleState;
/// use lapwing_sitl::estimation::EstimationFeed;
/// use lapwing_sitl::recorder::{CopterColumns, CsvRecorder};
///
/// let feed = EstimationFeed::new();
/// let recorder = CsvRecorder::create(None::<&str>, feed.columns(CopterColumns));
/// // Before each record is published: its truth and estimate.
/// feed.set(&VehicleState::default(), &VehicleState::default());
/// # assert!(recorder.is_ok());
/// ```
#[derive(Debug, Clone, Default)]
pub struct EstimationFeed {
    latest: Latest,
}

impl EstimationFeed {
    /// A feed with nothing set: the columns read the default estimate, and no truth.
    pub fn new() -> Self {
        Self::default()
    }

    /// `columns`, followed by the [`EstimationColumns`] this feeds.
    pub fn columns<C: Columns>(&self, columns: C) -> EstimationColumns<C> {
        EstimationColumns {
            columns,
            latest: self.latest.clone(),
        }
    }

    /// The tick about to be recorded: its true state and the estimate.
    pub fn set(&self, truth: &VehicleState, estimate: &VehicleState) {
        *self.latest.lock() = Tick {
            truth: Some(truth.clone()),
            estimate: estimate.clone(),
        };
    }

    /// The tick about to be recorded, with no truth to compare it to: the `true_*` columns
    /// and `tilt_error_deg` read NaN.
    ///
    /// # Examples
    ///
    /// ```
    /// use lapwing::VehicleState;
    /// use lapwing_sitl::estimation::EstimationFeed;
    /// use lapwing_sitl::recorder::{CopterColumns, CsvRecorder};
    ///
    /// let feed = EstimationFeed::new();
    /// let recorder = CsvRecorder::create(None::<&str>, feed.columns(CopterColumns));
    /// // A logged record's state, before it is published.
    /// feed.set_estimate(&VehicleState::default());
    /// # assert!(recorder.is_ok());
    /// ```
    pub fn set_estimate(&self, estimate: &VehicleState) {
        *self.latest.lock() = Tick {
            truth: None,
            estimate: estimate.clone(),
        };
    }
}

/// The last tick, shared between the vehicle and its columns. Both run on the flight loop's
/// thread, one after the other, so the lock never waits; it keeps the loop `Send`.
#[derive(Debug, Clone, Default)]
struct Latest(Arc<Mutex<Tick>>);

impl Latest {
    fn lock(&self) -> MutexGuard<'_, Tick> {
        // A panic elsewhere can't leave a tick worse than half written: record it.
        self.0.lock().unwrap_or_else(PoisonError::into_inner)
    }
}

/// Another set's columns, then the true state and the estimate beside each other, whichever was
/// flown on.
///
/// `true_*` and `est_*` are, for each: body rates (`roll_rate`, `pitch_rate`, `yaw_rate`,
/// rad/s), Euler angles (`roll`, `pitch`, `heading`, rad), `altitude` (m), `climb_mps`, and
/// `climb_accel_mps2` (the world vertical acceleration, up positive), then the horizontal
/// position and velocity (`north_m`, `east_m`, `vel_north_mps`, `vel_east_mps`). An estimate's
/// horizontal position is relative to where its estimator placed its origin (`FusionNav`: under
/// its estimate at the first GNSS fix), not the simulator's, and reads NaN where it has none
/// (the reference filter, or a lost fix). The `true_*` columns read NaN without a truth
/// ([`EstimationFeed::set_estimate`]). `tilt_error_deg` is the
/// angle between the two states' down axes; unlike a difference of Euler angles it holds at any
/// attitude. `est_tilt_ok`, `est_heading_ok`, `est_vertical_ok`, and `est_horizontal_ok` are the
/// record's [`estimator_health`](TelemetryRecord::estimator_health), 1 for trusted, NaN for a
/// record without one. `descend_cut` is 1 while the command flown is a descend
/// cutting the thrust ([`DescendCommand::cut_thrust`](lapwing::DescendCommand::cut_thrust)),
/// for reading its touchdown. What the estimator hasn't measured reads NaN.
#[derive(Debug, Clone)]
pub struct EstimationColumns<C> {
    columns: C,
    latest: Latest,
}

impl<C: Columns> Columns for EstimationColumns<C> {
    const HEADER: &'static str = "true_roll_rate,true_pitch_rate,true_yaw_rate,true_roll,true_pitch,true_heading,true_altitude,true_climb_mps,true_climb_accel_mps2,true_north_m,true_east_m,true_vel_north_mps,true_vel_east_mps,est_roll_rate,est_pitch_rate,est_yaw_rate,est_roll,est_pitch,est_heading,est_altitude,est_climb_mps,est_climb_accel_mps2,est_north_m,est_east_m,est_vel_north_mps,est_vel_east_mps,tilt_error_deg,est_tilt_ok,est_heading_ok,est_vertical_ok,est_horizontal_ok,descend_cut";

    fn header(&self) -> Cow<'static, str> {
        Cow::Owned(format!("{},{}", self.columns.header(), Self::HEADER))
    }

    fn write_row(&mut self, out: &mut impl Write, record: &TelemetryRecord) -> io::Result<()> {
        self.columns.write_row(out, record)?;
        let tick = self.latest.lock();
        let (truth, estimate) = (tick.truth.as_ref(), &tick.estimate);
        match truth {
            Some(truth) => {
                write_state(out, truth)?;
                write_horizontal(out, truth)?;
            }
            None => write!(out, "{}", ",NaN".repeat(TRUE_COLUMNS))?,
        }
        write_state(out, estimate)?;
        write_horizontal(out, estimate)?;
        let descend_cut = matches!(
            record.command.input,
            ControlInput::Descend(command) if command.cut_thrust
        );
        let tilt_error_deg = truth.map_or(f32::NAN, |truth| tilt_error_deg(truth, estimate));
        write!(out, ",{tilt_error_deg:.3}")?;
        match record.estimator_health {
            Some(health) => write!(
                out,
                ",{},{},{},{}",
                u8::from(health.tilt),
                u8::from(health.heading),
                u8::from(health.vertical),
                u8::from(health.horizontal),
            )?,
            None => write!(out, ",NaN,NaN,NaN,NaN")?,
        }
        write!(out, ",{}", u8::from(descend_cut))
    }
}

/// How many `true_*` columns [`write_state`] and [`write_horizontal`] write together.
const TRUE_COLUMNS: usize = 13;

/// The fields `true_*` and `est_*` share, each after a comma.
fn write_state(out: &mut impl Write, state: &VehicleState) -> io::Result<()> {
    let rates = state.angular_velocity_radps;
    let (roll, pitch, heading) = euler_angles(&state.attitude);
    write!(
        out,
        ",{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.3},{:.3},{:.3}",
        rates.x,
        rates.y,
        rates.z,
        roll,
        pitch,
        heading,
        state.position_m.z,
        state.velocity_mps.z,
        state.acceleration_mps2.z,
    )
}

/// The horizontal position (m) and velocity (m/s), north then east, each after a comma.
fn write_horizontal(out: &mut impl Write, state: &VehicleState) -> io::Result<()> {
    write!(
        out,
        ",{:.3},{:.3},{:.3},{:.3}",
        state.position_m.x, state.position_m.y, state.velocity_mps.x, state.velocity_mps.y,
    )
}

/// The angle between the down axes of two states, in degrees: how far apart their roll and pitch
/// are, whatever the headings.
fn tilt_error_deg(a: &VehicleState, b: &VehicleState) -> f32 {
    let down_in_body = |state: &VehicleState| state.attitude.inverse() * Vec3::z();
    down_in_body(a).angle(&down_in_body(b)).to_degrees()
}
