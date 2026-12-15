//! A small estimator for tests and first flights: attitude from the IMU and magnetometer,
//! height from the barometer. See [`ComplementaryFilter`].

use core::time::Duration;

use nalgebra::UnitQuaternion;

use super::{BaroSample, Estimator, EstimatorHealth, ImuSample, MagSample, SensorFrame};
use crate::controllers::{InvalidConfig, check, check_limit, check_positive, check_unit_interval};
use crate::math::{clamp_symmetric, clamp_symmetric_each};
use crate::{Configurable, GRAVITY, Vec2, Vec3, VehicleState, euler_angles, wrap_angle};

#[cfg(test)]
mod tests;

/// Default [`ComplementaryConfig::accel_gain_per_s`]: PX4's `ATT_W_ACC`. On the sim's `quad_x`
/// flown on the filter through half-stick pushes, 0.2 read the tilt 7° off at worst, 0.5 15°,
/// and 0.05 2°, but 11° with a 0.01 rad/s gyro bias to hold off (#241).
pub const DEFAULT_ACCEL_GAIN_PER_S: f32 = 0.2;

/// Default [`ComplementaryConfig::mag_gain_per_s`]: twice PX4's `ATT_W_MAG`. Started on a
/// 0.02 rad/s gyro bias, the heading is 0.6° off after 30 s, against 4.6° at PX4's 0.1 (#241).
pub const DEFAULT_MAG_GAIN_PER_S: f32 = 0.2;

/// Default [`ComplementaryConfig::gyro_bias_gain_per_s`]: PX4's `ATT_W_GYRO_BIAS`.
pub const DEFAULT_GYRO_BIAS_GAIN_PER_S: f32 = 0.1;

/// Default [`ComplementaryConfig::max_gyro_bias_radps`]: PX4's `ATT_BIAS_MAX`.
pub const DEFAULT_MAX_GYRO_BIAS_RADPS: f32 = 0.05;

/// Default [`ComplementaryConfig::bias_max_rate_radps`]: 10°/s, the rate PX4's
/// `AttitudeEstimatorQ::update` stops learning the bias at.
pub const DEFAULT_BIAS_MAX_RATE_RADPS: f32 = 0.175;

/// Default [`ComplementaryConfig::accel_gate`]: PX4's `AttitudeEstimatorQ::update` uses the
/// accelerometer within 10% of 1 g.
pub const DEFAULT_ACCEL_GATE: f32 = 0.1;

/// Default [`ComplementaryConfig::altitude_gain_per_s`].
pub const DEFAULT_ALTITUDE_GAIN_PER_S: f32 = 2.0;

/// Default [`ComplementaryConfig::climb_gain_per_s2`]: with
/// [`DEFAULT_ALTITUDE_GAIN_PER_S`], both roots of the height error's `s² + 2s + 1` sit at 1/s.
/// An altitude error halves in 0.3 s, swings about 14% the other way, and is gone in a few
/// seconds.
pub const DEFAULT_CLIMB_GAIN_PER_S2: f32 = 1.0;

/// Default [`ComplementaryConfig::accel_bias_gain_per_s3`]: learns an offset over about 10 s,
/// slow beside the 1 s altitude correction, so a barometer error isn't taken for one.
pub const DEFAULT_ACCEL_BIAS_GAIN_PER_S3: f32 = 0.1;

/// Default [`ComplementaryConfig::max_accel_bias_mps2`]: PX4's `EKF2_ABL_LIM`.
pub const DEFAULT_MAX_ACCEL_BIAS_MPS2: f32 = 0.4;

/// Default [`ComplementaryConfig::imu_timeout_s`]: 25 ticks at 250 Hz. Turning at 100°/s on a
/// rate that has since stopped, the attitude is 10° off by then.
pub const DEFAULT_IMU_TIMEOUT_S: f32 = 0.1;

/// Default [`ComplementaryConfig::aiding_timeout_s`]: PX4 gives up on a height source after
/// 5 s (`hgt_fusion_timeout_max`).
pub const DEFAULT_AIDING_TIMEOUT_S: f32 = 5.0;

/// Default [`ComplementaryConfig::align_s`]. On the sim's `quad_x` with the default synthesized
/// sensors, armed once aligned and climbed for 4 s, the tilt was at most 0.65° off and the
/// heading 1.3°, with the gyro bias up to 8 times the default too; armed 5 s after an unaligned
/// start, 2.4° and 5.8°, and 16° and 44° at 8 times the bias (#728).
pub const DEFAULT_ALIGN_S: f32 = 2.0;

/// Accelerometer aiding the tilt needs after an IMU dropout before it is trusted, in time
/// constants (1 / `accel_gain_per_s`) spent within [`SETTLING_TILT_RAD`]: 3 leave 5% of the error
/// it came within that with.
const RESETTLE_TIME_CONSTANTS: f32 = 3.0;

/// Furthest the tilt may be from the accelerometer's, in rad, and count as settling: 30°. The
/// correction goes with the sine of the error, so a larger one closes slower than the time
/// constant says, and one near 180° hardly at all. A gyro bias can hold the tilt further off than
/// this at a low `accel_gain_per_s`, so the bias is learned while settling too: otherwise neither
/// would ever end (#241).
const SETTLING_TILT_RAD: f32 = 0.52;

/// Least horizontal field, in µT, a heading is read from. The Earth's is 15 µT or more away
/// from the magnetic poles; near zero its direction is noise.
const MIN_HORIZONTAL_FIELD_UT: f32 = 1.0;

/// How hard each slow sensor pulls on what the IMU says, and how long each may be missing.
///
/// # Examples
///
/// ```
/// use lapwing::estimation::complementary::ComplementaryConfig;
///
/// // Magnetic north is 13° east of true north here.
/// let config = ComplementaryConfig {
///     declination_rad: 13_f32.to_radians(),
///     ..Default::default()
/// };
/// assert!(config.validate().is_ok());
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ComplementaryConfig {
    /// How fast the tilt moves to the accelerometer's, in 1/s: the share of the error taken out
    /// per second. Higher: recovers sooner from a bad start or a gyro bias, but leans on an
    /// accelerometer that a moving vehicle tips. Must be positive and finite. Defaults to
    /// [`DEFAULT_ACCEL_GAIN_PER_S`].
    pub accel_gain_per_s: f32,
    /// How fast the heading moves to the magnetometer's, in 1/s. Higher: less heading drift,
    /// more of the motors' magnetic field. Must be positive and finite. Defaults to
    /// [`DEFAULT_MAG_GAIN_PER_S`].
    pub mag_gain_per_s: f32,
    /// How fast steady corrections are taken for gyro bias, in 1/s. Higher: learns a bias
    /// sooner, swings past it further. 0 never learns one. Must be non-negative and finite.
    /// Defaults to [`DEFAULT_GYRO_BIAS_GAIN_PER_S`].
    pub gyro_bias_gain_per_s: f32,
    /// Most gyro bias taken out of each axis, in rad/s. Must be non-negative and finite.
    /// Defaults to [`DEFAULT_MAX_GYRO_BIAS_RADPS`].
    pub max_gyro_bias_radps: f32,
    /// Body rate, in rad/s, past which the bias isn't learned: in a turn, corrections come from
    /// the maneuver. Must be positive and finite. Defaults to [`DEFAULT_BIAS_MAX_RATE_RADPS`].
    pub bias_max_rate_radps: f32,
    /// How far from 1 g, as a fraction of it, the accelerometer may read and still show which
    /// way is down. Wider: uses more of a maneuver, and its error. Must be in (0, 1]. Defaults
    /// to [`DEFAULT_ACCEL_GATE`].
    pub accel_gate: f32,
    /// Magnetic declination where the vehicle flies, in rad: how far magnetic north is east of
    /// true north. Must be finite. Defaults to 0 (headings from magnetic north).
    pub declination_rad: f32,
    /// How fast the altitude moves to the barometer's, in 1/s. Higher: follows the barometer
    /// and its noise. Must be positive and finite. Defaults to
    /// [`DEFAULT_ALTITUDE_GAIN_PER_S`].
    pub altitude_gain_per_s: f32,
    /// How fast an altitude error corrects the climb rate, in m/s² per m. Higher: less climb
    /// drift, more barometer noise. Must be positive and finite. Defaults to
    /// [`DEFAULT_CLIMB_GAIN_PER_S2`].
    pub climb_gain_per_s2: f32,
    /// How fast an altitude error is taken for an accelerometer offset, in m/s³ per m. 0 never
    /// learns one. Must be non-negative, and below `altitude_gain_per_s · climb_gain_per_s2`,
    /// past which the height oscillates and grows. Defaults to
    /// [`DEFAULT_ACCEL_BIAS_GAIN_PER_S3`].
    pub accel_bias_gain_per_s3: f32,
    /// Most accelerometer offset taken out of the vertical, in m/s². Must be non-negative and
    /// finite. Defaults to [`DEFAULT_MAX_ACCEL_BIAS_MPS2`].
    pub max_accel_bias_mps2: f32,
    /// How long, in s, the attitude keeps turning at the last body rates while the IMU reports
    /// nothing. Past it the attitude stops, the rates read NaN (which the rate loop gives no
    /// moment), and nothing is healthy. Must be positive and finite. Defaults to
    /// [`DEFAULT_IMU_TIMEOUT_S`].
    pub imu_timeout_s: f32,
    /// How long, in s, the heading stays healthy without a magnetometer reading, and the height
    /// without a barometer's. The next reading after that is adopted outright. Must be positive
    /// and finite. Defaults to [`DEFAULT_AIDING_TIMEOUT_S`].
    pub aiding_timeout_s: f32,
    /// How long, in s, the vehicle must sit still before the attitude starts: the tilt, heading,
    /// and gyro bias start from the average accelerometer, magnetometer, and gyro readings over
    /// it. Longer: averages out more noise, arms later. 0 starts from the first reading, for a
    /// filter started in motion. Must be non-negative and finite. Defaults to
    /// [`DEFAULT_ALIGN_S`].
    pub align_s: f32,
}

impl Default for ComplementaryConfig {
    fn default() -> Self {
        ComplementaryConfig {
            accel_gain_per_s: DEFAULT_ACCEL_GAIN_PER_S,
            mag_gain_per_s: DEFAULT_MAG_GAIN_PER_S,
            gyro_bias_gain_per_s: DEFAULT_GYRO_BIAS_GAIN_PER_S,
            max_gyro_bias_radps: DEFAULT_MAX_GYRO_BIAS_RADPS,
            bias_max_rate_radps: DEFAULT_BIAS_MAX_RATE_RADPS,
            accel_gate: DEFAULT_ACCEL_GATE,
            declination_rad: 0.0,
            altitude_gain_per_s: DEFAULT_ALTITUDE_GAIN_PER_S,
            climb_gain_per_s2: DEFAULT_CLIMB_GAIN_PER_S2,
            accel_bias_gain_per_s3: DEFAULT_ACCEL_BIAS_GAIN_PER_S3,
            max_accel_bias_mps2: DEFAULT_MAX_ACCEL_BIAS_MPS2,
            imu_timeout_s: DEFAULT_IMU_TIMEOUT_S,
            aiding_timeout_s: DEFAULT_AIDING_TIMEOUT_S,
            align_s: DEFAULT_ALIGN_S,
        }
    }
}

impl ComplementaryConfig {
    /// Checks every field against the range its docs give.
    ///
    /// # Errors
    ///
    /// [`InvalidConfig`] naming the first field out of range.
    pub fn validate(&self) -> Result<(), InvalidConfig> {
        check_positive("accel_gain_per_s", self.accel_gain_per_s)?;
        check_positive("mag_gain_per_s", self.mag_gain_per_s)?;
        check_limit("gyro_bias_gain_per_s", self.gyro_bias_gain_per_s)?;
        check_limit("max_gyro_bias_radps", self.max_gyro_bias_radps)?;
        check_positive("bias_max_rate_radps", self.bias_max_rate_radps)?;
        check_unit_interval("accel_gate", self.accel_gate)?;
        check(
            "declination_rad",
            self.declination_rad.is_finite(),
            "finite",
        )?;
        check_positive("altitude_gain_per_s", self.altitude_gain_per_s)?;
        check_positive("climb_gain_per_s2", self.climb_gain_per_s2)?;
        // Routh's condition for s³ + altitude·s² + climb·s + bias, the height error's dynamics.
        check(
            "accel_bias_gain_per_s3",
            self.accel_bias_gain_per_s3 >= 0.0
                && self.accel_bias_gain_per_s3 < self.altitude_gain_per_s * self.climb_gain_per_s2,
            "non-negative and below altitude_gain_per_s · climb_gain_per_s2",
        )?;
        check_limit("max_accel_bias_mps2", self.max_accel_bias_mps2)?;
        check_positive("imu_timeout_s", self.imu_timeout_s)?;
        check_positive("aiding_timeout_s", self.aiding_timeout_s)?;
        check_limit("align_s", self.align_s)
    }
}

/// Estimates attitude, altitude, and climb rate from an IMU, a magnetometer, and a barometer.
///
/// Each quantity has a fast sensor that drifts and a slow one that doesn't, and the
/// [complementary filter](https://github.com/wboayue/lapwing/blob/main/docs/glossary.md)
/// takes the best of both:
///
/// - **Attitude** turns with the gyro every tick, and is pulled slowly to where gravity
///   (the accelerometer) says down is and the magnetometer says north is. A pull that keeps
///   going the same way is gyro bias, which it learns and takes out.
/// - **Altitude and climb rate** follow the vertical acceleration every tick, and are pulled to
///   the barometer's altitude. A steady pull there is accelerometer offset.
///
/// The attitude half has the structure of PX4's `AttitudeEstimatorQ` (`attitude_estimator_q`).
/// It is the reference estimator, small enough to read and test whole; a board flies a filter
/// that also weighs how good each sensor is.
///
/// # Limits
///
/// An accelerometer can't tell tilt from a sustained push: accelerating at 1.6 m/s² for 3 s the
/// tilt reads 5° off. Nothing measures horizontal position or velocity, so those read NaN and
/// [`EstimatorHealth::horizontal`] is never set; the controllers hold level on them. Airspeed
/// is `None`.
///
/// # Starting, and missing readings
///
/// - The attitude **aligns** at rest: once the vehicle has sat still for
///   [`align_s`](ComplementaryConfig::align_s) (2 s by default), roll and pitch start from the
///   average accelerometer reading, the heading from the average magnetometer reading, and the
///   gyro bias from the average gyro reading. A turn past
///   [`bias_max_rate_radps`](ComplementaryConfig::bias_max_rate_radps), or an IMU dropout,
///   starts the wait over; an accelerometer reading outside
///   [`accel_gate`](ComplementaryConfig::accel_gate) is left out of the tilt.
///   Until it starts nothing is healthy, and the body rates read NaN. Without a magnetometer
///   the heading counts from wherever the nose pointed. A turn slower than that limit while
///   aligning is taken for gyro bias, which the corrections then take out.
/// - The altitude starts from the first barometer reading, and reads NaN until then.
/// - A non-finite reading counts as missing. A missing IMU reading turns the attitude at the
///   last rates for [`imu_timeout_s`](ComplementaryConfig::imu_timeout_s). Back after a longer
///   gap, the tilt is healthy again only once it is near the accelerometer's and has had time to
///   correct what went unseen (15 s by default). Part of that correction is taken for gyro bias,
///   so it can be healthy and still off: after a 60° roll went unseen, the tilt by 9° and the
///   heading by 26° (#241). More missed motion, or a bias not learned yet, adds to that. At the
///   default gains it is gone in 2 min.
/// - Health says the estimate has aligned or settled and its sensors are there. Unaligned
///   (`align_s` 0), the gyro bias is learned in flight: started on 0.02 rad/s of it, a healthy
///   tilt drifts 5° first.
///
/// # Examples
///
/// ```
/// use std::time::Duration;
/// use lapwing::estimation::complementary::ComplementaryFilter;
/// use lapwing::estimation::{Estimator, ImuSample, SensorFrame};
/// use lapwing::{GRAVITY, Vec3};
///
/// // Banked 30° right and still: the push that holds it up leans toward the left wing.
/// let frame = SensorFrame {
///     imu: Some(ImuSample {
///         gyro_radps: Vec3::zeros(),
///         specific_force_mps2: Vec3::new(0.0, -0.5, -0.866_025) * GRAVITY,
///     }),
///     ..Default::default()
/// };
/// let mut filter = ComplementaryFilter::default();
/// let tick = Duration::from_millis(4);
/// filter.estimate(Duration::ZERO, &frame);
/// assert!(!filter.health().tilt); // aligning
/// let mut state = filter.estimate(tick, &frame);
/// for _ in 0..550 {
///     state = filter.estimate(tick, &frame); // 2.2 s still
/// }
/// assert!((state.roll_rad.to_degrees() - 30.0).abs() < 0.01);
/// assert!(filter.health().tilt && !filter.health().heading); // no magnetometer
/// ```
#[derive(Debug, Clone)]
pub struct ComplementaryFilter {
    config: ComplementaryConfig,
    /// `None` until the vehicle has sat still for [`align_s`](ComplementaryConfig::align_s).
    attitude: Option<Attitude>,
    /// The readings averaged while the attitude waits to start.
    alignment: Alignment,
    height: Height,
    /// The last usable IMU reading; `imu_age_s` says how old.
    imu: ImuSample,
    /// Seconds since each sensor's last usable reading; infinite before the first.
    imu_age_s: f32,
    mag_age_s: f32,
    baro_age_s: f32,
    /// Seconds of accelerometer aiding left before the tilt is trusted after an IMU dropout.
    unsettled_s: f32,
}

impl Default for ComplementaryFilter {
    /// With [`ComplementaryConfig::default`].
    fn default() -> Self {
        Self::new(ComplementaryConfig::default())
    }
}

impl ComplementaryFilter {
    /// A filter that hasn't had a reading yet.
    ///
    /// # Panics
    ///
    /// If `config` is invalid ([`ComplementaryConfig::validate`]).
    pub fn new(config: ComplementaryConfig) -> Self {
        if let Err(error) = config.validate() {
            panic!("invalid ComplementaryConfig: {error}");
        }
        ComplementaryFilter {
            config,
            attitude: None,
            alignment: Alignment::EMPTY,
            height: Height::UNKNOWN,
            imu: ImuSample::default(),
            imu_age_s: f32::INFINITY,
            mag_age_s: f32::INFINITY,
            baro_age_s: f32::INFINITY,
            unsettled_s: 0.0,
        }
    }

    /// The gyro bias taken out of the rates about forward, right, and down, in rad/s; zero
    /// before the filter starts.
    pub fn gyro_bias_radps(&self) -> Vec3 {
        self.attitude.map_or(Vec3::zeros(), |a| a.gyro_bias_radps)
    }

    /// Takes in the tick's IMU reading, if any, and turns the attitude through the tick.
    fn update_attitude(&mut self, dt: f32, imu: Option<ImuSample>) {
        // What a reading speaks for: the time since the last one, short of a dropout.
        let elapsed_s = self.imu_age_s.min(self.config.imu_timeout_s);
        if let Some(imu) = imu {
            if self.attitude.is_some() && !self.imu_is_fresh() {
                self.unsettled_s = RESETTLE_TIME_CONSTANTS / self.config.accel_gain_per_s;
            }
            self.imu = imu;
            self.imu_age_s = 0.0;
        }
        let learn = self.may_learn_gyro_bias();
        let config = &self.config;
        let down = imu.and_then(|imu| measured_down(&imu, config.accel_gate));
        let Some(attitude) = &mut self.attitude else {
            self.align(elapsed_s, imu, down);
            return;
        };
        if self.imu_age_s <= config.imu_timeout_s {
            attitude.turn(dt, &self.imu.gyro_radps);
        }
        if let Some(down) = down {
            if self.unsettled_s > 0.0 && attitude.down().angle(&down) < SETTLING_TILT_RAD {
                self.unsettled_s = (self.unsettled_s - elapsed_s).max(0.0);
            }
            attitude.pull_down_to(elapsed_s, config, &down, learn);
        }
    }

    /// Adds the tick's IMU reading to the alignment, and starts the attitude once the vehicle
    /// has sat still long enough. A reading that turns, or a dropout, starts the wait over. A
    /// reading that pushes (no measured `down`: the accelerometer away from 1 g) is left out of
    /// the tilt but not the wait: a lone jolt isn't motion, and RealFlight's accelerometer on
    /// the ground leaves the gate on about one tick in five
    /// (`docs/findings/realflight-ground-acceleration.md`). Without an alignment time,
    /// the first `down` starts the tilt, with no gyro bias.
    fn align(&mut self, elapsed_s: f32, imu: Option<ImuSample>, down: Option<Vec3>) {
        if self.config.align_s <= 0.0 {
            self.attitude = down.map(Attitude::from_down);
            return;
        }
        let Some(imu) = imu else {
            if !self.imu_is_fresh() {
                self.alignment = Alignment::EMPTY;
            }
            return;
        };
        if imu.gyro_radps.norm() >= self.config.bias_max_rate_radps {
            self.alignment = Alignment::EMPTY;
            return;
        }
        self.alignment.add_imu(elapsed_s, &imu, down.is_some());
        if self.alignment.still_s >= self.config.align_s {
            self.attitude = self.alignment.attitude(&self.config);
            if self.attitude.is_some() && self.alignment.mag_count == 0 {
                // The heading came from the nose: the first reading is adopted outright.
                self.mag_age_s = f32::INFINITY;
            }
        }
    }

    /// Whether to take corrections for gyro bias: not in a turn, where they come from the
    /// maneuver, nor during an IMU dropout, where they come from motion the gyro isn't seeing.
    fn may_learn_gyro_bias(&self) -> bool {
        self.imu_is_fresh() && self.imu.gyro_radps.norm() < self.config.bias_max_rate_radps
    }

    /// Pulls the heading to the magnetometer's, or adopts it when there was none to go by.
    fn correct_heading(&mut self, mag: &MagSample) {
        let learn = self.may_learn_gyro_bias();
        let config = &self.config;
        let Some(attitude) = &mut self.attitude else {
            if self.alignment.add_mag(mag) {
                // So the first correction once aligned pulls on the average rather than adopting
                // the reading outright.
                self.mag_age_s = 0.0;
            }
            return;
        };
        let Some(error_rad) = attitude.heading_error_rad(mag, config.declination_rad) else {
            return;
        };
        if self.mag_age_s > config.aiding_timeout_s {
            attitude.turn_heading(-error_rad);
        } else {
            // Over the time this reading speaks for; never past it.
            let share = (config.mag_gain_per_s * self.mag_age_s).min(1.0);
            attitude.pull_heading(config, -error_rad * share, learn);
        }
        self.mag_age_s = 0.0;
    }

    /// Pulls the height to the barometer's, or adopts it when there was none to go by.
    fn correct_height(&mut self, baro: &BaroSample) {
        if self.baro_age_s > self.config.aiding_timeout_s {
            self.height.restart(baro.altitude_m);
        } else {
            self.height
                .pull_to(self.baro_age_s, &self.config, baro.altitude_m);
        }
        self.baro_age_s = 0.0;
    }

    /// World acceleration (north, east, up), in m/s², from the last IMU reading; `None` without
    /// an attitude or a recent reading.
    fn acceleration_mps2(&self) -> Option<Vec3> {
        let attitude = self.attitude.filter(|_| self.imu_is_fresh())?;
        let specific_force_ned = attitude.body_to_ned * self.imu.specific_force_mps2;
        Some(Vec3::new(
            specific_force_ned.x,
            specific_force_ned.y,
            -specific_force_ned.z - GRAVITY - self.height.accel_bias_mps2,
        ))
    }

    fn imu_is_fresh(&self) -> bool {
        self.imu_age_s <= self.config.imu_timeout_s
    }

    /// The estimate in the state's frames.
    fn state(&self) -> VehicleState {
        let unknown = f32::NAN;
        let body_to_ned = self
            .attitude
            .map_or_else(UnitQuaternion::identity, |a| a.body_to_ned);
        let (roll_rad, pitch_rad, heading_rad) = euler_angles(&body_to_ned);
        let rates_known = self.attitude.is_some() && self.imu_is_fresh();
        VehicleState {
            position_m: Vec3::new(unknown, unknown, self.height.altitude_m),
            velocity_mps: Vec3::new(unknown, unknown, self.height.climb_mps),
            acceleration_mps2: self.acceleration_mps2().unwrap_or(Vec3::repeat(unknown)),
            attitude: body_to_ned,
            angular_velocity_radps: if rates_known {
                self.imu.gyro_radps - self.gyro_bias_radps()
            } else {
                Vec3::repeat(unknown)
            },
            roll_rad,
            pitch_rad,
            heading_rad,
            airspeed_mps: None,
        }
    }
}

impl Estimator for ComplementaryFilter {
    fn estimate(&mut self, dt: Duration, frame: &SensorFrame) -> VehicleState {
        let dt = dt.as_secs_f32();
        self.imu_age_s += dt;
        self.mag_age_s += dt;
        self.baro_age_s += dt;

        self.update_attitude(dt, frame.imu.filter(ImuSample::is_usable));
        if let Some(mag) = frame.mag.filter(MagSample::is_usable) {
            self.correct_heading(&mag);
        }
        // With no acceleration to go by, the climb rate holds and the barometer corrects it.
        let climb_accel_mps2 = self.acceleration_mps2().map_or(0.0, |a| a.z);
        self.height.climb(dt, climb_accel_mps2);
        if let Some(baro) = frame.baro.filter(BaroSample::is_usable) {
            self.correct_height(&baro);
        }
        self.state()
    }

    /// `tilt` once aligned, while the IMU reports (and, after it dropped out, once the tilt has
    /// settled);
    /// `heading` and `vertical` while that holds and their sensor has reported within
    /// [`aiding_timeout_s`](ComplementaryConfig::aiding_timeout_s); never `horizontal`.
    fn health(&self) -> EstimatorHealth {
        let tilt = self.attitude.is_some() && self.imu_is_fresh() && self.unsettled_s <= 0.0;
        let aided = |age_s: f32| tilt && age_s <= self.config.aiding_timeout_s;
        EstimatorHealth {
            tilt,
            heading: aided(self.mag_age_s),
            vertical: aided(self.baro_age_s),
            horizontal: false,
        }
    }
}

impl Configurable for ComplementaryFilter {
    type Config = ComplementaryConfig;

    fn config(&self) -> &ComplementaryConfig {
        &self.config
    }

    /// The estimate carries on from where it is under the new gains, with what it has learned of
    /// the gyro bias and accelerometer offset cut to the new limits.
    fn set_config(&mut self, config: ComplementaryConfig) -> Result<(), InvalidConfig> {
        config.validate()?;
        if let Some(attitude) = &mut self.attitude {
            attitude.gyro_bias_radps =
                clamp_symmetric_each(attitude.gyro_bias_radps, config.max_gyro_bias_radps);
        }
        self.height.accel_bias_mps2 =
            clamp_symmetric(self.height.accel_bias_mps2, config.max_accel_bias_mps2);
        self.config = config;
        Ok(())
    }
}

/// The direction of down in the body frame, as a unit vector, by the accelerometer: opposite
/// the push that holds the vehicle up. `None` when it reads more than `gate` of 1 g away from
/// 1 g, so something besides gravity is in it.
fn measured_down(imu: &ImuSample, gate: f32) -> Option<Vec3> {
    let magnitude_mps2 = imu.specific_force_mps2.norm();
    let off_1g = (magnitude_mps2 / GRAVITY - 1.0).abs();
    // The magnitude is checked too: a gate of 1 would let a zero through to the division.
    (off_1g < gate && magnitude_mps2 > 0.0).then(|| -imu.specific_force_mps2 / magnitude_mps2)
}

/// Sums of the readings taken while the vehicle sits still, before the attitude starts.
#[derive(Debug, Clone, Copy)]
struct Alignment {
    /// How long the vehicle has sat still, in s.
    still_s: f32,
    imu_count: u32,
    gyro_sum_radps: Vec3,
    /// Readings within the accelerometer gate, which the tilt averages.
    down_count: u32,
    specific_force_sum_mps2: Vec3,
    mag_count: u32,
    field_sum_ut: Vec3,
}

impl Alignment {
    const EMPTY: Alignment = Alignment {
        still_s: 0.0,
        imu_count: 0,
        gyro_sum_radps: Vec3::new(0.0, 0.0, 0.0),
        down_count: 0,
        specific_force_sum_mps2: Vec3::new(0.0, 0.0, 0.0),
        mag_count: 0,
        field_sum_ut: Vec3::new(0.0, 0.0, 0.0),
    };

    /// Adds a still IMU reading, `elapsed_s` after the last; its accelerometer reading only if
    /// it `shows_down` (within the gate).
    fn add_imu(&mut self, elapsed_s: f32, imu: &ImuSample, shows_down: bool) {
        // The first reading speaks for no time before it.
        if self.imu_count > 0 {
            self.still_s += elapsed_s;
        }
        self.imu_count += 1;
        self.gyro_sum_radps += imu.gyro_radps;
        if shows_down {
            self.down_count += 1;
            self.specific_force_sum_mps2 += imu.specific_force_mps2;
        }
    }

    /// Adds a magnetometer reading while IMU readings are being averaged; returns whether it
    /// did. One before the IMU's first is left out.
    fn add_mag(&mut self, mag: &MagSample) -> bool {
        let added = self.imu_count > 0;
        if added {
            self.mag_count += 1;
            self.field_sum_ut += mag.field_ut;
        }
        added
    }

    /// The attitude the averages give: tilt from the accelerometer, heading from the
    /// magnetometer (the nose's direction without one), and the gyro bias, cut to
    /// [`max_gyro_bias_radps`](ComplementaryConfig::max_gyro_bias_radps). `None` before an IMU
    /// reading within the gate.
    fn attitude(&self, config: &ComplementaryConfig) -> Option<Attitude> {
        if self.down_count == 0 {
            return None;
        }
        let mean = ImuSample {
            gyro_radps: self.gyro_sum_radps / self.imu_count as f32,
            specific_force_mps2: self.specific_force_sum_mps2 / self.down_count as f32,
        };
        // Every reading averaged was within the gate, so their average is too, short of
        // rounding.
        let down = measured_down(&mean, 1.0)?;
        let mut attitude = Attitude::from_down(down);
        attitude.gyro_bias_radps =
            clamp_symmetric_each(mean.gyro_radps, config.max_gyro_bias_radps);
        if self.mag_count > 0 {
            let field = MagSample {
                field_ut: self.field_sum_ut / self.mag_count as f32,
            };
            if let Some(error_rad) = attitude.heading_error_rad(&field, config.declination_rad) {
                attitude.turn_heading(-error_rad);
            }
        }
        Some(attitude)
    }
}

/// Down in NED.
const DOWN_NED: Vec3 = Vec3::new(0.0, 0.0, 1.0);

/// The attitude and the gyro bias, which the same corrections drive.
#[derive(Debug, Clone, Copy)]
struct Attitude {
    body_to_ned: UnitQuaternion<f32>,
    /// What the gyro reads at rest, in rad/s about the body axes.
    gyro_bias_radps: Vec3,
}

impl Attitude {
    /// The smallest tilt from level that puts down along `down` (a body-frame unit vector).
    fn from_down(down: Vec3) -> Self {
        // `None` is exactly upside down, where any half roll will do.
        let body_to_ned = UnitQuaternion::rotation_between(&down, &DOWN_NED)
            .unwrap_or_else(|| UnitQuaternion::from_euler_angles(core::f32::consts::PI, 0.0, 0.0));
        Attitude {
            body_to_ned,
            gyro_bias_radps: Vec3::zeros(),
        }
    }

    /// Turns through `dt` at the gyro's rates less the bias.
    fn turn(&mut self, dt: f32, gyro_radps: &Vec3) {
        self.turn_body((gyro_radps - self.gyro_bias_radps) * dt);
    }

    /// Turns by `rotation_rad`, a rotation vector in the body frame.
    fn turn_body(&mut self, rotation_rad: Vec3) {
        self.body_to_ned *= UnitQuaternion::from_scaled_axis(rotation_rad);
        // Rounding would let the length drift over a long flight.
        self.body_to_ned.renormalize();
    }

    /// The estimated direction of down in the body frame, as a unit vector.
    fn down(&self) -> Vec3 {
        self.body_to_ned.inverse() * DOWN_NED
    }

    /// Pulls the tilt toward the measured `down` (a body-frame unit vector), `elapsed_s` after
    /// the last reading.
    ///
    /// The cross product of two directions is the rotation from one to the other: its length
    /// the sine of the angle between them, its axis the one to turn about. Turning the body by
    /// `measured × estimated` brings the estimated down onto the measured one.
    fn pull_down_to(
        &mut self,
        elapsed_s: f32,
        config: &ComplementaryConfig,
        down: &Vec3,
        learn: bool,
    ) {
        let share = (config.accel_gain_per_s * elapsed_s).min(1.0);
        let correction_rad = down.cross(&self.down()) * share;
        self.correct(config, correction_rad, learn);
    }

    /// How far the estimated heading is clockwise of the magnetometer's, in rad; `None` when
    /// the field has no horizontal part to read one from, or isn't finite.
    ///
    /// Turned into NED by a right attitude, the field points `declination_rad` east of north;
    /// a heading too far clockwise turns it clockwise by as much.
    fn heading_error_rad(&self, mag: &MagSample, declination_rad: f32) -> Option<f32> {
        let field_ned = self.body_to_ned * mag.field_ut;
        let horizontal = Vec2::new(field_ned.x, field_ned.y);
        // Not finite if any part of the reading isn't: the rotation mixes all three.
        let horizontal_ut = horizontal.norm();
        (horizontal_ut >= MIN_HORIZONTAL_FIELD_UT && horizontal_ut.is_finite())
            .then(|| wrap_angle(libm::atan2f(horizontal.y, horizontal.x) - declination_rad))
    }

    /// Turns the heading by `turn_rad`, clockwise positive, the tilt unchanged.
    fn turn_heading(&mut self, turn_rad: f32) {
        self.turn_body(self.body_to_ned.inverse() * (DOWN_NED * turn_rad));
    }

    /// As [`turn_heading`](Self::turn_heading), a correction the bias may be learned from.
    fn pull_heading(&mut self, config: &ComplementaryConfig, turn_rad: f32, learn: bool) {
        let correction_rad = self.body_to_ned.inverse() * (DOWN_NED * turn_rad);
        self.correct(config, correction_rad, learn);
    }

    /// Turns by `correction_rad` (body frame), and with `learn` takes part of it for bias: a
    /// gyro that reads high turns the estimate too far, so corrections keep coming the other
    /// way and the bias rises.
    fn correct(&mut self, config: &ComplementaryConfig, correction_rad: Vec3, learn: bool) {
        if learn {
            self.gyro_bias_radps = clamp_symmetric_each(
                self.gyro_bias_radps - correction_rad * config.gyro_bias_gain_per_s,
                config.max_gyro_bias_radps,
            );
        }
        self.turn_body(correction_rad);
    }
}

/// Altitude and climb rate, and the accelerometer offset their corrections drive. Up positive.
#[derive(Debug, Clone, Copy)]
struct Height {
    /// NaN until the first barometer reading, as is `climb_mps`.
    altitude_m: f32,
    climb_mps: f32,
    /// How much more the accelerometer reads upward than is there, in m/s².
    accel_bias_mps2: f32,
}

impl Height {
    const UNKNOWN: Height = Height {
        altitude_m: f32::NAN,
        climb_mps: f32::NAN,
        accel_bias_mps2: 0.0,
    };

    /// Climbs through `dt` at an acceleration of `accel_mps2` up.
    fn climb(&mut self, dt: f32, accel_mps2: f32) {
        self.altitude_m += (self.climb_mps + 0.5 * accel_mps2 * dt) * dt;
        self.climb_mps += accel_mps2 * dt;
    }

    /// Adopts `altitude_m`, at rest: after this long without a barometer, or with none yet,
    /// the climb rate is a guess. The next readings correct it.
    fn restart(&mut self, altitude_m: f32) {
        self.altitude_m = altitude_m;
        self.climb_mps = 0.0;
    }

    /// Pulls the height toward the barometer's `altitude_m`, `elapsed_s` after its last
    /// reading.
    fn pull_to(&mut self, elapsed_s: f32, config: &ComplementaryConfig, altitude_m: f32) {
        // A reading after a gap speaks for no longer than takes the altitude onto it.
        let elapsed_s = elapsed_s.min(1.0 / config.altitude_gain_per_s);
        let error_m = altitude_m - self.altitude_m;
        self.altitude_m += config.altitude_gain_per_s * error_m * elapsed_s;
        self.climb_mps += config.climb_gain_per_s2 * error_m * elapsed_s;
        // Reading low against the barometer means the acceleration was taken too low: less
        // offset to remove.
        self.accel_bias_mps2 = clamp_symmetric(
            self.accel_bias_mps2 - config.accel_bias_gain_per_s3 * error_m * elapsed_s,
            config.max_accel_bias_mps2,
        );
    }
}
