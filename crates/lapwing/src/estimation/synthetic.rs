//! Sensor readings made up from a simulator's true state: see [`SensorModel`].

use core::time::Duration;

use super::wind::specific_force_ned;
use super::{BaroSample, ImuSample, MagSample, SensorFrame};
use crate::controllers::{InvalidConfig, Section, check, check_limit};
use crate::math::all_finite;
use crate::{SplitMix64, Vec3, VehicleState};

mod gnss;
#[cfg(test)]
mod tests;

pub use gnss::{
    DEFAULT_GNSS_HEIGHT_CORRELATION_S, DEFAULT_GNSS_HORIZONTAL_ERROR_M, DEFAULT_GNSS_INTERVAL,
    DEFAULT_GNSS_LAG, DEFAULT_GNSS_ORIGIN, DEFAULT_GNSS_POSITION_CORRELATION_S,
    DEFAULT_GNSS_REPORTED_HORIZONTAL_ACCURACY_M, DEFAULT_GNSS_REPORTED_SPEED_ACCURACY_MPS,
    DEFAULT_GNSS_REPORTED_VERTICAL_ACCURACY_M, DEFAULT_GNSS_SATELLITES,
    DEFAULT_GNSS_VELOCITY_CORRELATION_S, DEFAULT_GNSS_VELOCITY_ERROR_MPS,
    DEFAULT_GNSS_VERTICAL_ERROR_M, GnssFault, GnssFaultKind, GnssFaults, GnssModel,
    GnssModelConfig, GnssOrigin, MAX_GNSS_FAULTS,
};

/// Default [`SensorModelConfig::gyro_noise_radps`]: PX4's simulator (`simulator_sih`,
/// `Sih::reconstruct_sensors_signals`).
pub const DEFAULT_GYRO_NOISE_RADPS: f32 = 0.01;

/// Default [`SensorModelConfig::accel_noise_mps2`]: PX4's simulator (`simulator_sih`,
/// `Sih::reconstruct_sensors_signals`).
pub const DEFAULT_ACCEL_NOISE_MPS2: f32 = 0.1;

/// Default [`SensorModelConfig::baro_noise_m`]: the 1 Pa of PX4's `SensorBaroSim`, in air of
/// 1.2 kg/m³.
pub const DEFAULT_BARO_NOISE_M: f32 = 0.085;

/// Default [`SensorModelConfig::mag_noise_ut`]: the 0.02 G PX4's `SensorMagSim` has along the
/// body's forward and right (0.03 G along its down).
pub const DEFAULT_MAG_NOISE_UT: f32 = 2.0;

/// Default [`SensorModelConfig::gyro_bias_radps`] on each axis: 0.3°/s, a tenth of the most the
/// reference filter takes out.
pub const DEFAULT_GYRO_BIAS_RADPS: f32 = 0.005;

/// Default [`SensorModelConfig::accel_bias_mps2`] on each axis: 5 mg, which tips the measured
/// down by 0.4°.
pub const DEFAULT_ACCEL_BIAS_MPS2: f32 = 0.05;

/// Default [`SensorModelConfig::baro_interval`]: 50 Hz.
pub const DEFAULT_BARO_INTERVAL: Duration = Duration::from_millis(20);

/// Default [`SensorModelConfig::mag_interval`]: 100 Hz.
pub const DEFAULT_MAG_INTERVAL: Duration = Duration::from_millis(10);

/// Default [`SensorModelConfig::field_ned_ut`]: a mid-latitude field, steeply down, with no
/// declination.
pub const DEFAULT_FIELD_NED_UT: Vec3 = Vec3::new(20.0, 0.0, 45.0);

/// How far a [`SensorModel`]'s readings are from the truth, and how often each sensor reads.
///
/// Noise is white and Gaussian, given as its standard deviation per axis and reading. The
/// vibration of a flying airframe isn't modeled.
///
/// # Examples
///
/// ```
/// use lapwing::estimation::synthetic::SensorModelConfig;
///
/// // The default sensors, with twice the gyro noise.
/// let config = SensorModelConfig { gyro_noise_radps: 0.02, ..Default::default() };
/// assert!(config.validate().is_ok());
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SensorModelConfig {
    /// Gyro noise, in rad/s. Must be non-negative and finite. Defaults to
    /// [`DEFAULT_GYRO_NOISE_RADPS`].
    pub gyro_noise_radps: f32,
    /// What the gyro reads at rest about forward, right, and down, in rad/s. Must be finite.
    /// Defaults to [`DEFAULT_GYRO_BIAS_RADPS`] on each.
    pub gyro_bias_radps: Vec3,
    /// Accelerometer noise, in m/s². Must be non-negative and finite. Defaults to
    /// [`DEFAULT_ACCEL_NOISE_MPS2`].
    pub accel_noise_mps2: f32,
    /// The accelerometer's constant error along forward, right, and down, in m/s². Must be
    /// finite. Defaults to [`DEFAULT_ACCEL_BIAS_MPS2`] on each.
    pub accel_bias_mps2: Vec3,
    /// Barometer noise, in m of altitude. Must be non-negative and finite. Defaults to
    /// [`DEFAULT_BARO_NOISE_M`].
    pub baro_noise_m: f32,
    /// Time between barometer readings; zero reads every tick. Defaults to
    /// [`DEFAULT_BARO_INTERVAL`].
    pub baro_interval: Duration,
    /// Magnetometer noise, in µT. Must be non-negative and finite. Defaults to
    /// [`DEFAULT_MAG_NOISE_UT`].
    pub mag_noise_ut: f32,
    /// Time between magnetometer readings; zero reads every tick. Defaults to
    /// [`DEFAULT_MAG_INTERVAL`].
    pub mag_interval: Duration,
    /// The Earth's magnetic field where the vehicle flies, in µT (north, east, down). Must be
    /// finite. Defaults to [`DEFAULT_FIELD_NED_UT`].
    pub field_ned_ut: Vec3,
    /// The GNSS receiver; `None` for a vehicle without one. Must pass
    /// [`GnssModelConfig::validate`]. Defaults to [`GnssModelConfig::default`].
    pub gnss: Option<GnssModelConfig>,
    /// Seed of the noise: one seed gives the same noise, bit for bit. The receiver draws its own
    /// sequence from it, so the other sensors' noise is the same with or without one.
    pub seed: u64,
}

impl Default for SensorModelConfig {
    fn default() -> Self {
        SensorModelConfig {
            gyro_noise_radps: DEFAULT_GYRO_NOISE_RADPS,
            gyro_bias_radps: Vec3::repeat(DEFAULT_GYRO_BIAS_RADPS),
            accel_noise_mps2: DEFAULT_ACCEL_NOISE_MPS2,
            accel_bias_mps2: Vec3::repeat(DEFAULT_ACCEL_BIAS_MPS2),
            baro_noise_m: DEFAULT_BARO_NOISE_M,
            baro_interval: DEFAULT_BARO_INTERVAL,
            mag_noise_ut: DEFAULT_MAG_NOISE_UT,
            mag_interval: DEFAULT_MAG_INTERVAL,
            field_ned_ut: DEFAULT_FIELD_NED_UT,
            gnss: Some(GnssModelConfig::default()),
            seed: 0,
        }
    }
}

impl SensorModelConfig {
    /// Sensors without noise or bias, read as often as the default ones: what is left of an
    /// estimate's error is the estimator's own.
    pub fn noise_free() -> Self {
        SensorModelConfig {
            gyro_noise_radps: 0.0,
            gyro_bias_radps: Vec3::zeros(),
            accel_noise_mps2: 0.0,
            accel_bias_mps2: Vec3::zeros(),
            baro_noise_m: 0.0,
            mag_noise_ut: 0.0,
            gnss: Some(GnssModelConfig::noise_free()),
            ..Default::default()
        }
    }

    /// Checks every field against the range its docs give.
    ///
    /// # Errors
    ///
    /// [`InvalidConfig`] naming the first field out of range.
    pub fn validate(&self) -> Result<(), InvalidConfig> {
        check_limit("gyro_noise_radps", self.gyro_noise_radps)?;
        check_finite("gyro_bias_radps", &self.gyro_bias_radps)?;
        check_limit("accel_noise_mps2", self.accel_noise_mps2)?;
        check_finite("accel_bias_mps2", &self.accel_bias_mps2)?;
        check_limit("baro_noise_m", self.baro_noise_m)?;
        check_limit("mag_noise_ut", self.mag_noise_ut)?;
        check_finite("field_ned_ut", &self.field_ned_ut)?;
        match &self.gnss {
            Some(gnss) => gnss
                .validate()
                .map_err(|error| error.in_section(Section::Gnss)),
            None => Ok(()),
        }
    }
}

fn check_finite(field: &'static str, value: &Vec3) -> Result<(), InvalidConfig> {
    check(field, all_finite(value), "finite")
}

/// Reads an IMU, a barometer, a magnetometer, and a GNSS receiver ([`GnssModel`]) off a
/// simulator's true state, with the noise, bias, lag, and reading rates of real ones, so an [`Estimator`](super::Estimator) flies in a
/// simulator as it would on a board. [`Sensed`](crate::Sensed) puts it between the two.
///
/// The IMU reads every tick; the barometer and magnetometer on the first tick and then each at
/// its own interval; the receiver measures on the first tick and at its interval, each solution
/// arriving its lag later.
///
/// # Limits
///
/// - The gyro reads the state's own body rates, at the end of the tick. A simulator running
///   ahead of the ticks (RealFlight on a slow host) therefore turns further than the readings
///   say: physics 12% fast adds 2.6° to the reference filter's worst tilt error on the sim's
///   `quad_x` (#79). Rates taken from the change in attitude would follow it, but a 60 ms gap in
///   the ticks makes them up to 1.8 rad/s wrong (#79), straight into the rate loop.
/// - A state that stops updating (a lost simulator link) gives readings that go on as they were,
///   so the estimator keeps turning at the last rates, and nothing tells it not to trust the
///   result: rolling at 30°/s through a 2 s loss, the reference filter's tilt is 50° off with
///   its health still good, and within 1° again 40 s after the state is back (#79).
///
/// # Examples
///
/// ```
/// use std::time::Duration;
/// use lapwing::VehicleState;
/// use lapwing::estimation::synthetic::{SensorModel, SensorModelConfig};
///
/// let mut sensors = SensorModel::new(SensorModelConfig::default());
/// let truth = VehicleState::default();
/// let tick = Duration::from_millis(4);
/// assert!(sensors.sample(Duration::ZERO, &truth).baro.is_some()); // every sensor at first
/// assert!(sensors.sample(tick, &truth).baro.is_none()); // the next in 20 ms
/// ```
#[derive(Debug, Clone)]
pub struct SensorModel {
    config: SensorModelConfig,
    rng: SplitMix64,
    baro: Schedule,
    mag: Schedule,
    gnss: Option<GnssModel>,
}

impl Default for SensorModel {
    /// With [`SensorModelConfig::default`].
    fn default() -> Self {
        Self::new(SensorModelConfig::default())
    }
}

impl SensorModel {
    /// Sensors that haven't read yet.
    ///
    /// # Panics
    ///
    /// If `config` is invalid ([`SensorModelConfig::validate`]).
    pub fn new(config: SensorModelConfig) -> Self {
        if let Err(error) = config.validate() {
            panic!("invalid SensorModelConfig: {error}");
        }
        SensorModel {
            rng: SplitMix64::new(config.seed),
            baro: Schedule::new(config.baro_interval),
            mag: Schedule::new(config.mag_interval),
            gnss: config.gnss.map(|gnss| GnssModel::new(gnss, config.seed)),
            config,
        }
    }

    /// The readings new in the `dt` up to `truth`, in the
    /// [`SensorFrame` frame contract](SensorFrame#frame-contract). A non-finite part of `truth`
    /// gives a non-finite reading, which an estimator counts as missing.
    pub fn sample(&mut self, dt: Duration, truth: &VehicleState) -> SensorFrame {
        let config = self.config;
        let exact = exact_readings(truth, &config.field_ned_ut);
        SensorFrame {
            imu: exact.imu.map(|imu| ImuSample {
                gyro_radps: imu.gyro_radps
                    + config.gyro_bias_radps
                    + self.noise(config.gyro_noise_radps),
                specific_force_mps2: imu.specific_force_mps2
                    + config.accel_bias_mps2
                    + self.noise(config.accel_noise_mps2),
            }),
            baro: exact
                .baro
                .filter(|_| self.baro.due(dt))
                .map(|baro| BaroSample {
                    altitude_m: baro.altitude_m + config.baro_noise_m * self.rng.normal(),
                }),
            mag: exact.mag.filter(|_| self.mag.due(dt)).map(|mag| MagSample {
                field_ut: mag.field_ut + self.noise(config.mag_noise_ut),
            }),
            gnss: self.gnss.as_mut().and_then(|gnss| gnss.sample(dt, truth)),
        }
    }

    /// Independent noise on each axis, of standard deviation `sd`.
    fn noise(&mut self, sd: f32) -> Vec3 {
        Vec3::new(self.rng.normal(), self.rng.normal(), self.rng.normal()) * sd
    }
}

/// What the IMU, barometer, and magnetometer would read on a vehicle in `truth` with no error, in
/// the Earth's field `field_ned_ut` (µT; north, east, down). No GNSS: a receiver's solution
/// needs a place on the Earth and arrives late ([`GnssModel`]).
pub(crate) fn exact_readings(truth: &VehicleState, field_ned_ut: &Vec3) -> SensorFrame {
    let ned_to_body = truth.attitude.inverse();
    SensorFrame {
        imu: Some(ImuSample {
            gyro_radps: truth.angular_velocity_radps,
            specific_force_mps2: ned_to_body * specific_force_ned(truth),
        }),
        baro: Some(BaroSample {
            altitude_m: truth.position_m.z,
        }),
        mag: Some(MagSample {
            field_ut: ned_to_body * field_ned_ut,
        }),
        gnss: None,
    }
}

/// When a sensor slower than the loop reads. Counted in whole nanoseconds: five 4 ms ticks
/// summed in `f32` seconds can fall short of 20 ms.
#[derive(Debug, Clone)]
struct Schedule {
    interval: Duration,
    /// Time since the last reading was due.
    since: Duration,
}

impl Schedule {
    /// Due at once.
    fn new(interval: Duration) -> Self {
        Schedule {
            interval,
            since: interval,
        }
    }

    /// Whether a reading falls in the next `dt`. The time past it counts toward the next one, so
    /// the rate holds on average; readings missed in a longer gap are lost.
    fn due(&mut self, dt: Duration) -> bool {
        self.since = self.since.saturating_add(dt);
        if self.since < self.interval {
            return false;
        }
        self.since -= self.interval;
        if self.since >= self.interval {
            self.since = Duration::ZERO;
        }
        true
    }
}
