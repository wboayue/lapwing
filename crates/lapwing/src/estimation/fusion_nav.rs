//! The board estimator: [`FusionNav`], an [`Estimator`] over
//! [fusion-nav](https://docs.rs/fusion-nav)'s error-state Kalman filter.

use core::time::Duration;

use ::fusion_nav::prelude::{
    Acceleration, Altitude, AltitudeNoise, AngularRate, Body, Config, Covariance, Eskf, Fusion,
    Geodetic, HeadingNoise, ImuSample as NavImuSample, MagField, Position, PositionNoise, Radians,
    Seconds, SigmaBounds, StaticSample, StaticWindow, Status, Timestamp, Validity, Velocity,
    VelocityNoise,
};
use nalgebra::{Quaternion, UnitQuaternion};

use super::complementary::{DEFAULT_AIDING_TIMEOUT_S, DEFAULT_IMU_TIMEOUT_S};
use super::{BaroSample, Estimator, EstimatorHealth, GnssSample, ImuSample, SensorFrame};
use crate::controllers::{InvalidConfig, check, check_limit, check_positive};
use crate::math::all_finite;
use crate::{GRAVITY, Vec3, VehicleState, euler_angles, wrap_angle};

#[cfg(test)]
mod tests;

/// Default [`FusionNavConfig::baro_noise_m`]: PX4's `EKF2_BARO_NOISE`.
pub const DEFAULT_BARO_NOISE_M: f32 = 3.5;

/// Default [`FusionNavConfig::heading_noise_rad`]: 0.1 rad (5.7°). The magnetometer's pull on
/// the heading is what holds it against a gyro bias the filter hasn't learned, and fusion-nav
/// discounts each reading for the error it shares with the last (its `Correlation::mag_heading`,
/// 1.3 s): at 100 Hz, PX4's `EKF2_HEAD_NOISE` of 0.3 rad pulls about 3% of the heading error back
/// each second. On a figure-eight after a 0.5°/s gyro bias step the heading then stands up to
/// 15.6° off, and is back within 5° for good only after 279 s; at 0.1 rad, 8.2° and 132 s. Lower
/// gains little (7.0° at 0.05 rad): the tilt's uncertainty, carried into the magnetic heading,
/// sets a floor. Lower: a stronger pull, and a motor field moves the heading more (heading RMS
/// on the figure-eight with a motor field of 10% of the Earth's at 2 g: 1.98° against 1.77° at
/// 0.3 rad; at 30%, 5.4° against 4.4°) (#729).
pub const DEFAULT_HEADING_NOISE_RAD: f32 = 0.1;

/// Default [`FusionNavConfig::heading_innovation_limit_rad`]: 10°. On figure-eights the
/// filtered innovation peaked at 2.7° on the synthesized magnetometer alone, and at 8.5° with a
/// motor field of 10% of the Earth's at 2 g; one of 20% held it past 10° for 6% of the flight
/// (#729).
pub const DEFAULT_HEADING_INNOVATION_LIMIT_RAD: f32 = 10.0 * core::f32::consts::PI / 180.0;

/// Default [`FusionNavConfig::heading_innovation_time_constant_s`]: 5 s. Each reading's
/// innovation is 5.8° RMS on the synthesized magnetometer; filtered at 2 s it passed the limit
/// on a figure-eight with a 10% motor field (11.3°), at 5 s it peaked at 8.5° (#729).
pub const DEFAULT_HEADING_INNOVATION_TIME_CONSTANT_S: f32 = 5.0;

/// The fraction of [`FusionNavConfig::heading_innovation_limit_rad`] the filtered innovation
/// must fall back under before the heading is trusted again. With one bar both ways, a gyro bias
/// step that took the heading past the limit and back switched the health 4–20 times; with
/// this, twice (#729).
const HEADING_RECOVERY_FRACTION: f32 = 0.5;

/// Default tilt accuracy, in rad, for the filter's validity (fusion-nav's `Accuracy::tilt`):
/// 5°. Without GNSS the tilt σ of a copter at rest after a static start peaks at 4.2° 11 s after
/// alignment and settles at 3.2°, held there by fusion-nav's position hold, so fusion-nav's own
/// 3° would call the tilt invalid 5 s after alignment for good. After a start that turned at
/// 0.35–0.7 rad/s through its window it peaks at 5.0° and stays valid; at 1.5 rad/s it peaks
/// at 5.1° and is invalid for 2.7 s, at 3 rad/s 5.4° and 8.7 s (#92). Higher: tilt health
/// survives a less certain estimate.
pub const DEFAULT_TILT_ACCURACY_RAD: f32 = 5.0 * core::f32::consts::PI / 180.0;

/// Default [`FusionNavConfig::restart_tilt_sigma_rad`]: 20°, about the tilt error of an
/// accelerometer reading taken under 3 m/s² (atan(3 / 9.81) = 17°). After a restart under that
/// push for 0.5 s, the filter calls the tilt valid from 19.6 s on, 2.1° off at worst; for 2 s,
/// from 19.8 s, 5.7° off (tilt health follows [`DEFAULT_TILT_HOLD_S`] later). Seeded at
/// fusion-nav's own coarse σ (2.9°) it calls a 17° error valid at once and is still 10° off at
/// 18 s (#92). A push that outlasts the wait is read as tilt:
/// without GNSS nothing tells the two apart.
pub const DEFAULT_RESTART_TILT_SIGMA_RAD: f32 = 20.0 * core::f32::consts::PI / 180.0;

/// Default [`FusionNavConfig::restart_velocity_sigma_mps`]: 1 m/s. At fusion-nav's start σ,
/// 0.1 m/s, the tilt σ dips under the 5° bar about 8 s after a restart before settling over
/// it, and a 2 s push is trusted 9.2° off from there (#92).
pub const DEFAULT_RESTART_VELOCITY_SIGMA_MPS: f32 = 1.0;

/// Default [`FusionNavConfig::tilt_hold_s`]: 0.5 s. Where the tilt σ crosses the 5° bar, after
/// a start that moved or a restart, fusion-nav's tilt validity switches up to 19 times, each
/// valid stretch at most 0.18 s long; held 0.25–1 s, each crossing switches it once (#92).
pub const DEFAULT_TILT_HOLD_S: f32 = 0.5;

/// Default [`FusionNavConfig::window_baro_spread_m`]: 1.5 m. At rest, with the barometer noise
/// of PX4's `SensorBaroSim`, the widest spread of 2000 two-second windows was 0.68 m; a 1 m/s
/// climb spreads that far in 1.5 s. A steady 9 m/s climb through the window starts the filter at
/// rest; from 4.2 s it rejects every barometer reading, and the height runs up to 160 m off
/// until a reset at 23.2 s (#92).
pub const DEFAULT_WINDOW_BARO_SPREAD_M: f32 = 1.5;

/// Default [`FusionNavConfig::baro_rejection_timeout_s`]: 0.5 s. Replaying two RealFlight
/// figure-eights through the sensor model, the filter rejected none of 11,319 barometer readings;
/// after a start that took a climb for rest, it rejected them from 4.2 s on, the height already
/// 12 m off (#92).
pub const DEFAULT_BARO_REJECTION_TIMEOUT_S: f32 = 0.5;

/// Default [`FusionNavConfig::gnss_max_horizontal_accuracy_m`]: PX4's `GNSS_REQ_EPH`
/// (`GnssChecks`).
pub const DEFAULT_GNSS_MAX_HORIZONTAL_ACCURACY_M: f32 = 3.0;

/// Default [`FusionNavConfig::gnss_max_vertical_accuracy_m`]: PX4's `GNSS_REQ_EPV`
/// (`GnssChecks`).
pub const DEFAULT_GNSS_MAX_VERTICAL_ACCURACY_M: f32 = 5.0;

/// Default [`FusionNavConfig::gnss_max_speed_accuracy_mps`]: PX4's `GNSS_REQ_SACC`
/// (`GnssChecks`).
pub const DEFAULT_GNSS_MAX_SPEED_ACCURACY_MPS: f32 = 0.5;

/// Default [`FusionNavConfig::gnss_min_satellites`]: PX4's `GNSS_REQ_NSATS` (`GnssChecks`), and
/// ArduPilot EKF3's satellite check (`NavEKF3_core::calcGpsGoodToAlign`).
pub const DEFAULT_GNSS_MIN_SATELLITES: u8 = 6;

/// Default [`FusionNavConfig::gnss_rejection_timeout_s`]: 2 s. A 1 s glitch on a 5 Hz receiver
/// leaves 1.2 s between the last fix accepted before it and the first after, so 2 s rides it out
/// by four fixes, and on a figure-eight flags a 50 m jump that lasts 1.82 s after it starts, the
/// estimate still on the truth. It must also flag a lasting jump before fusion-nav adopts it
/// (`recovery.gnss_position`, 7 s), with the failsafe's 1 s to spare (#812). Lower: an earlier
/// flag, and a shorter glitch is flagged (at 1 s, a 1 s jump is), landing a waypoint flight.
pub const DEFAULT_GNSS_REJECTION_TIMEOUT_S: f32 = 2.0;

/// Default [`FusionNavConfig::gnss_retrust_s`]: 10 s, ArduPilot EKF3's wait before it calls GNSS
/// good for flight again (`NavEKF3_core::calcGpsGoodForFlight`). Lower: the position is trusted
/// sooner after the gate rejected the receiver; at 0 a lasting jump reads healthy at the
/// receiver's new position as soon as fusion-nav adopts it, 5 s after the flag (#812).
pub const DEFAULT_GNSS_RETRUST_S: f32 = 10.0;

/// Default [`FusionNavConfig::gnss_position_noise_m`]: the horizontal spread of an ARK SAM GPS
/// (u-blox M10) held still under open sky, 1.56 m north and 1.87 m east, while it reported
/// 0.27 m (`docs/hardware/ark-sam-gps.md`). A receiver reports its precision, not its accuracy,
/// so the floor is what the position is fused at. With the correlation times
/// [`DEFAULT_GNSS_POSITION_CORRELATION_S`] and [`DEFAULT_GNSS_HEIGHT_CORRELATION_S`], the
/// filter's horizontal σ covers its error on a receiver modeled on this one, with a 0.4 m/s
/// velocity error: over 20 figure-eights of 600 s, the mean squared error per axis over its
/// variance is 1.01 (0.36 on the synthetic receiver's default 0.06 m/s, #938). At PX4's
/// `EKF2_GPS_P_NOISE` and ArduPilot's `EK3_POSNE_M_NSE` (0.5 m) and fusion-nav's correlation
/// times it is 4.4: the σ is half the error, and the gate rejects good solutions (#862).
pub const DEFAULT_GNSS_POSITION_NOISE_M: f32 = 1.7;

/// Default [`FusionNavConfig::gnss_velocity_noise_mps`]: PX4's `EKF2_GPS_V_NOISE`.
pub const DEFAULT_GNSS_VELOCITY_NOISE_MPS: f32 = 0.3;

/// Default `correlation.gnss_position` of [`FusionNavConfig::filter`], in s: how long the ARK
/// SAM GPS's horizontal error persists, 50 s east and 54 s north (`docs/hardware/ark-sam-gps.md`).
/// fusion-nav discounts each solution for the error it shares with the last; at its corpus
/// default (8.5 s) a 5 Hz receiver counts six times too many solutions as independent, and the
/// filter claims to have averaged away an error that doesn't average. Higher: each solution
/// moves the position less, and the σ reported covers a slower wander.
pub const DEFAULT_GNSS_POSITION_CORRELATION_S: f32 = 50.0;

/// Default `correlation.gnss_height` of [`FusionNavConfig::filter`], in s: the ARK SAM GPS's
/// height error, measured 59 s from about 20 independent stretches, so rounded down
/// (`docs/hardware/ark-sam-gps.md`); fusion-nav's corpus default is 37 s.
pub const DEFAULT_GNSS_HEIGHT_CORRELATION_S: f32 = 55.0;

/// The floor on a GNSS height's and vertical velocity's σ, as a multiple of the horizontal
/// one's: a receiver's vertical error typically runs 1.5 times its horizontal, the ratio PX4
/// floors both by (EKF2's `gnss_height_control` and `gps_control`).
const GNSS_VERTICAL_NOISE_RATIO: f32 = 1.5;

/// Heading σ a restart seeds without a magnetometer reading, in rad: any heading at all.
const UNKNOWN_HEADING_SIGMA_RAD: f32 = core::f32::consts::PI;

/// Default [`FusionNavConfig::max_fuses_per_tick`]: 1. Each fuse costs about one predict on the
/// ARK FPV (GNSS position 772 µs, velocity 619 µs, barometer 313 µs, magnetometer 321 µs at
/// worst, against a predict's 267 µs), and all of a tick's fuses together made the estimate's
/// longest run 2,001 µs, past a 2 ms tick; one a tick bounds it near predict plus GNSS
/// position (#942).
pub const DEFAULT_MAX_FUSES_PER_TICK: u8 = 1;

/// How [`FusionNav`] runs the filter, and how far it trusts each sensor.
///
/// # Examples
///
/// ```
/// use lapwing::estimation::fusion_nav::FusionNavConfig;
///
/// // Magnetic north is 13° east of true north here.
/// let config = FusionNavConfig {
///     declination_rad: 13_f32.to_radians(),
///     ..Default::default()
/// };
/// assert!(config.validate().is_ok());
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FusionNavConfig {
    /// The filter's own configuration: IMU noise, gates, timeouts, the accuracy each validity
    /// flag asks for, and the position hold that keeps the tilt bounded without GNSS. Must pass
    /// [`Config::validate`]. Defaults to [`Config::default`] with its tilt accuracy at
    /// [`DEFAULT_TILT_ACCURACY_RAD`] and its GNSS correlation times at
    /// [`DEFAULT_GNSS_POSITION_CORRELATION_S`] and [`DEFAULT_GNSS_HEIGHT_CORRELATION_S`].
    /// [`FusionNav::new`] replaces its heading uncertainty at the
    /// start (`init.sigma_yaw`) with [`heading_noise_rad`](Self::heading_noise_rad).
    pub filter: Config,
    /// Standard deviation of a barometer altitude, in m. Higher: the height leans on the
    /// accelerometer, and barometer noise moves it less. Must be positive and finite. Defaults
    /// to [`DEFAULT_BARO_NOISE_M`].
    pub baro_noise_m: f32,
    /// Standard deviation of the heading read from the magnetometer, in rad. Higher: the
    /// heading leans on the gyro, and the motors' field moves it less, but a gyro bias the filter
    /// hasn't learned turns it further off. Also the heading's standard deviation when the
    /// filter starts, from the magnetometer readings averaged across its window. Must be
    /// positive and finite. Defaults to [`DEFAULT_HEADING_NOISE_RAD`].
    pub heading_noise_rad: f32,
    /// How far, in rad, the magnetometer's heading may disagree with the filter's, on average,
    /// before the heading counts as untrusted: the filter's heading has gone wrong in a way its
    /// own uncertainty doesn't show (a gyro bias it hasn't learned), or the magnetometer has
    /// (a motor's field). Trusted again once the disagreement falls under half of it. Higher:
    /// a larger heading error is trusted. Must be positive and finite. Defaults to
    /// [`DEFAULT_HEADING_INNOVATION_LIMIT_RAD`].
    pub heading_innovation_limit_rad: f32,
    /// Time constant, in s, of the low-pass that averages the disagreement
    /// [`heading_innovation_limit_rad`](Self::heading_innovation_limit_rad) bounds. Higher:
    /// less magnetometer noise in it, and a later warning. Must be positive and finite.
    /// Defaults to [`DEFAULT_HEADING_INNOVATION_TIME_CONSTANT_S`].
    pub heading_innovation_time_constant_s: f32,
    /// Magnetic declination where the vehicle flies, in rad: how far magnetic north is east of
    /// true north. Must be finite. Defaults to 0 (headings from magnetic north).
    pub declination_rad: f32,
    /// How long, in s, the body rates and acceleration hold the last IMU reading while the IMU
    /// reports nothing. Past it they read NaN (which the rate loop gives no moment), and nothing
    /// is healthy. Must be positive and at most the filter's
    /// [`max_predict_dt`](Config::max_predict_dt) (0.1 s by default), the longest gap it turns
    /// through. Defaults to [`DEFAULT_IMU_TIMEOUT_S`].
    pub imu_timeout_s: f32,
    /// How long, in s, the height stays healthy without a barometer reading the filter
    /// accepted. Must be positive and finite. Defaults to [`DEFAULT_AIDING_TIMEOUT_S`].
    pub baro_timeout_s: f32,
    /// Tilt standard deviation, in rad, the filter restarts with after an IMU timeout. The
    /// restart takes its tilt from one accelerometer reading, which reads any push as tilt, so
    /// the tilt counts as untrusted until the filter has shrunk this below
    /// [`Accuracy::tilt`](::fusion_nav::prelude::Accuracy::tilt). Higher: a longer wait after
    /// a restart (about 20 s at the default), and a larger push it can be wrong by without
    /// being trusted. Must be positive and finite. Defaults to [`DEFAULT_RESTART_TILT_SIGMA_RAD`].
    pub restart_tilt_sigma_rad: f32,
    /// Velocity standard deviation, in m/s, the filter restarts with after an IMU timeout: the
    /// velocity restarts at zero, and the vehicle may have been moving. Higher: the filter
    /// reads more of a push as the velocity it is and less as tilt, and the tilt σ falls under
    /// the bar once, not dipping under it early. Must be positive and finite. Defaults to
    /// [`DEFAULT_RESTART_VELOCITY_SIGMA_MPS`].
    pub restart_velocity_sigma_mps: f32,
    /// How long, in s, the filter must hold the tilt valid before tilt health is true. The
    /// filter's validity compares the tilt σ against a bar, and where the σ hovers at it the
    /// validity switches every tick or so; losing it is reported at once. Higher: steadier
    /// health, later trust after a start. Must be positive and finite. Defaults to
    /// [`DEFAULT_TILT_HOLD_S`].
    pub tilt_hold_s: f32,
    /// Most the barometer may spread, in m, across the readings the filter starts from. The IMU
    /// can't tell a steady climb from rest, and a start at rest takes the climb rate as zero;
    /// a wider spread starts the window over. Higher: starts in a slower climb. Must be positive
    /// and finite. Defaults to [`DEFAULT_WINDOW_BARO_SPREAD_M`].
    pub window_baro_spread_m: f32,
    /// How long, in s, the height stays healthy while the filter rejects every barometer
    /// reading: its height and the barometer's disagree. Shorter than
    /// [`baro_timeout_s`](Self::baro_timeout_s), which covers a barometer that stopped
    /// reporting. Must be positive and finite. Defaults to [`DEFAULT_BARO_REJECTION_TIMEOUT_S`].
    pub baro_rejection_timeout_s: f32,
    /// Worst horizontal accuracy, in m, a GNSS solution may report and be fused. Higher: a
    /// poorer fix still holds the position, and moves it further off. Must be positive and
    /// finite. Defaults to [`DEFAULT_GNSS_MAX_HORIZONTAL_ACCURACY_M`].
    pub gnss_max_horizontal_accuracy_m: f32,
    /// Worst vertical accuracy, in m, a GNSS solution may report and be fused. Must be positive
    /// and finite. Defaults to [`DEFAULT_GNSS_MAX_VERTICAL_ACCURACY_M`].
    pub gnss_max_vertical_accuracy_m: f32,
    /// Worst speed accuracy, in m/s, a GNSS solution may report and be fused. Must be positive
    /// and finite. Defaults to [`DEFAULT_GNSS_MAX_SPEED_ACCURACY_MPS`].
    pub gnss_max_speed_accuracy_mps: f32,
    /// Fewest satellites a GNSS solution may use and be fused. Higher: a fix in a poorer sky is
    /// refused. Defaults to [`DEFAULT_GNSS_MIN_SATELLITES`].
    pub gnss_min_satellites: u8,
    /// Least σ, in m, a GNSS horizontal position is fused at, however accurate the receiver
    /// says it is; 1.5 times it for the height. A receiver reports its precision, a fraction of
    /// its error, and under multipath a small accuracy for a fix meters off. Lower: the
    /// position follows the receiver more closely, and the filter's σ understates its error;
    /// an RTK receiver, whose reported accuracy is its error, wants it lowered. Must be positive
    /// and finite. Defaults to [`DEFAULT_GNSS_POSITION_NOISE_M`].
    pub gnss_position_noise_m: f32,
    /// Least σ, in m/s, a GNSS horizontal velocity is fused at; 1.5 times it for the vertical.
    /// Must be positive and finite. Defaults to [`DEFAULT_GNSS_VELOCITY_NOISE_MPS`].
    pub gnss_velocity_noise_mps: f32,
    /// Where the GNSS antenna sits from the IMU, in m, along forward, right, down. Must be
    /// finite. Defaults to zero (on the IMU).
    pub gnss_antenna_m: Vec3,
    /// How long, in s, the horizontal position and velocity stay healthy while the filter's
    /// innovation gate rejects the GNSS position or velocity: the receiver and the estimate
    /// disagree, and one of them is wrong. Counted from the last fix the gate accepted. Must be
    /// positive, finite, and less than the filter's `recovery.gnss_position` and
    /// `recovery.gnss_velocity` where set: once a rejection has lasted those the filter adopts
    /// the receiver's fix, and the adoption ends the rejection before a timeout as long would
    /// pass. Defaults to [`DEFAULT_GNSS_REJECTION_TIMEOUT_S`].
    pub gnss_rejection_timeout_s: f32,
    /// How long, in s, the gate must go without rejecting a GNSS fix before a position it
    /// rejected past [`gnss_rejection_timeout_s`](Self::gnss_rejection_timeout_s) is healthy
    /// again. A fix adopted after a rejection is the receiver's word against the estimate's,
    /// right or not; only fixes that agree with the estimate since show the two together. Must
    /// be non-negative and finite. Defaults to [`DEFAULT_GNSS_RETRUST_S`].
    pub gnss_retrust_s: f32,
    /// Most readings fused on one tick: a barometer altitude, a magnetometer heading, and a
    /// GNSS solution's position and its velocity count one each, as do fusion-nav's position
    /// hold inside a predict (an accepted one) and a restart's magnetometer heading. The rest
    /// wait for a later tick, the longest waiting first, and each is fused at the time it was
    /// measured. Higher: readings wait less, and a tick that fuses several runs longer (each
    /// fuse costs about as much as the predict). Must be at least 1. Defaults to
    /// [`DEFAULT_MAX_FUSES_PER_TICK`].
    pub max_fuses_per_tick: u8,
}

impl Default for FusionNavConfig {
    fn default() -> Self {
        FusionNavConfig {
            filter: default_filter_config(),
            baro_noise_m: DEFAULT_BARO_NOISE_M,
            heading_noise_rad: DEFAULT_HEADING_NOISE_RAD,
            heading_innovation_limit_rad: DEFAULT_HEADING_INNOVATION_LIMIT_RAD,
            heading_innovation_time_constant_s: DEFAULT_HEADING_INNOVATION_TIME_CONSTANT_S,
            declination_rad: 0.0,
            imu_timeout_s: DEFAULT_IMU_TIMEOUT_S,
            baro_timeout_s: DEFAULT_AIDING_TIMEOUT_S,
            restart_tilt_sigma_rad: DEFAULT_RESTART_TILT_SIGMA_RAD,
            restart_velocity_sigma_mps: DEFAULT_RESTART_VELOCITY_SIGMA_MPS,
            tilt_hold_s: DEFAULT_TILT_HOLD_S,
            window_baro_spread_m: DEFAULT_WINDOW_BARO_SPREAD_M,
            baro_rejection_timeout_s: DEFAULT_BARO_REJECTION_TIMEOUT_S,
            gnss_max_horizontal_accuracy_m: DEFAULT_GNSS_MAX_HORIZONTAL_ACCURACY_M,
            gnss_max_vertical_accuracy_m: DEFAULT_GNSS_MAX_VERTICAL_ACCURACY_M,
            gnss_max_speed_accuracy_mps: DEFAULT_GNSS_MAX_SPEED_ACCURACY_MPS,
            gnss_min_satellites: DEFAULT_GNSS_MIN_SATELLITES,
            gnss_position_noise_m: DEFAULT_GNSS_POSITION_NOISE_M,
            gnss_velocity_noise_mps: DEFAULT_GNSS_VELOCITY_NOISE_MPS,
            gnss_antenna_m: Vec3::zeros(),
            gnss_rejection_timeout_s: DEFAULT_GNSS_REJECTION_TIMEOUT_S,
            gnss_retrust_s: DEFAULT_GNSS_RETRUST_S,
            max_fuses_per_tick: DEFAULT_MAX_FUSES_PER_TICK,
        }
    }
}

/// fusion-nav's defaults, with the tilt accuracy a copter without GNSS keeps and the GNSS
/// correlation times the ARK SAM GPS measured.
fn default_filter_config() -> Config {
    let mut config = Config::default();
    config.accuracy.tilt = Radians::from_radians(DEFAULT_TILT_ACCURACY_RAD);
    config.correlation.gnss_position =
        Some(Seconds::from_secs(DEFAULT_GNSS_POSITION_CORRELATION_S));
    config.correlation.gnss_height = Some(Seconds::from_secs(DEFAULT_GNSS_HEIGHT_CORRELATION_S));
    config
}

impl FusionNavConfig {
    /// Checks every field against its documented range.
    ///
    /// # Errors
    ///
    /// [`InvalidConfig`] naming the first field out of range.
    pub fn validate(&self) -> Result<(), InvalidConfig> {
        check(
            "filter",
            self.filter.validate().is_ok(),
            "valid (fusion_nav::Config::validate)",
        )?;
        check_positive("baro_noise_m", self.baro_noise_m)?;
        check_positive("heading_noise_rad", self.heading_noise_rad)?;
        check_positive(
            "heading_innovation_limit_rad",
            self.heading_innovation_limit_rad,
        )?;
        check_positive(
            "heading_innovation_time_constant_s",
            self.heading_innovation_time_constant_s,
        )?;
        check(
            "declination_rad",
            self.declination_rad.is_finite(),
            "finite",
        )?;
        check_positive("imu_timeout_s", self.imu_timeout_s)?;
        // A longer gap than the filter integrates in one step is coasted without its turn; past
        // the timeout the filter starts over instead, so the turn is never lost unseen.
        check(
            "imu_timeout_s",
            self.imu_timeout_s <= self.filter.max_predict_dt.as_secs(),
            "at most filter.max_predict_dt",
        )?;
        check_positive("baro_timeout_s", self.baro_timeout_s)?;
        check_positive("restart_tilt_sigma_rad", self.restart_tilt_sigma_rad)?;
        check_positive(
            "restart_velocity_sigma_mps",
            self.restart_velocity_sigma_mps,
        )?;
        check_positive("tilt_hold_s", self.tilt_hold_s)?;
        check_positive("window_baro_spread_m", self.window_baro_spread_m)?;
        check_positive("baro_rejection_timeout_s", self.baro_rejection_timeout_s)?;
        check_positive(
            "gnss_max_horizontal_accuracy_m",
            self.gnss_max_horizontal_accuracy_m,
        )?;
        check_positive(
            "gnss_max_vertical_accuracy_m",
            self.gnss_max_vertical_accuracy_m,
        )?;
        check_positive(
            "gnss_max_speed_accuracy_mps",
            self.gnss_max_speed_accuracy_mps,
        )?;
        check_positive("gnss_position_noise_m", self.gnss_position_noise_m)?;
        check_positive("gnss_velocity_noise_mps", self.gnss_velocity_noise_mps)?;
        check("gnss_antenna_m", all_finite(&self.gnss_antenna_m), "finite")?;
        check_positive("gnss_rejection_timeout_s", self.gnss_rejection_timeout_s)?;
        // The filter adopts the fix once a rejection has lasted the recovery (at or past it), an
        // acceptance that ends the rejection the timeout waits to pass: one as long or longer
        // would never flag.
        let recovery = &self.filter.recovery;
        check(
            "gnss_rejection_timeout_s",
            [recovery.gnss_position, recovery.gnss_velocity]
                .into_iter()
                .flatten()
                .all(|after| self.gnss_rejection_timeout_s < after.as_secs()),
            "less than filter.recovery.gnss_position and gnss_velocity",
        )?;
        check_limit("gnss_retrust_s", self.gnss_retrust_s)?;
        check(
            "max_fuses_per_tick",
            self.max_fuses_per_tick >= 1,
            "at least 1",
        )
    }
}

/// A part of one [`FusionNav`] update: what [`FusionNav::estimate_with`] reports as each ends,
/// for a host to time. An update runs the start or the predict first and the output last;
/// between them, the fuses its tick has room for
/// ([`max_fuses_per_tick`](FusionNavConfig::max_fuses_per_tick)), the reading waiting longest
/// first.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EstimatePart {
    /// Starting the filter: adding a reading to the window it aligns from (and aligning once
    /// the window is long enough), or starting over after the IMU went silent past
    /// [`imu_timeout_s`](FusionNavConfig::imu_timeout_s). A restart takes the place of
    /// [`Predict`](Self::Predict) on its tick, and counts as one of its fuses.
    Start,
    /// Propagating the state and its covariance over the IMU reading's interval. Without GNSS
    /// it includes the position hold that keeps the tilt bounded (a fuse of the held position
    /// every 0.2 s): fusion-nav runs it inside its predict, so it can't be timed apart.
    Predict,
    /// Fusing the barometer's altitude.
    Baro,
    /// Fusing the magnetometer's heading.
    Mag,
    /// Fusing a GNSS solution's position (horizontal and height), at the time it was measured.
    /// The first after the filter starts also places the navigation origin.
    GnssPosition,
    /// Fusing the same solution's velocity.
    GnssVelocity,
    /// The rest of the update, run every tick: the GNSS trust, the validity, and the state in
    /// the [frame contract](VehicleState#frame-contract).
    Output,
}

/// Attitude, height, and climb rate from the IMU, barometer, and magnetometer, and horizontal
/// position and velocity from a GNSS receiver, through fusion-nav's 15-state error-state Kalman
/// filter: the estimator the board flies on.
///
/// - **Alignment.** The filter starts from a window of IMU readings, with the barometer's and
///   magnetometer's beside them: [`Initialization::min_duration`] of them (2 s by default). At
///   rest the window gives the tilt, the gyro bias, the heading, and the altitude zero is
///   measured from. A window that turned or accelerated still starts the filter, coarsely:
///   health then waits for the filter to converge. One the barometer spread across by more
///   than [`window_baro_spread_m`](FusionNavConfig::window_baro_spread_m) starts over: the IMU
///   reads a steady climb as rest. Until it starts, the estimate is level, with the raw gyro's
///   rates and the barometer's altitude, and nothing is healthy, so an arming check refuses. A
///   barometer that first reports after the start measures that zero from its first reading,
///   and is fused from then on.
/// - **Time** is the sum of the `dt`s it is given, in µs. Each IMU reading stands for the `dt`
///   before it; a barometer or magnetometer reading was measured at the tick it arrives on.
/// - **Fuses.** Each reading is fused at the time it was measured, at most
///   [`max_fuses_per_tick`](FusionNavConfig::max_fuses_per_tick) a tick (one by default): a
///   fuse costs about as much as the predict, and all of a tick's together outran a 2 ms tick
///   on the board. The rest wait for later ticks, the longest waiting first, and a source's
///   newer reading replaces its older one still waiting, in its place in line. A GNSS
///   solution's place is when it was measured, so it goes first: at a receiver's rate the
///   barometer and magnetometer take the ticks between. fusion-nav
///   judges a waiting reading against the state when it was measured (its history reaches back
///   `LATENCY_HORIZON`, 0.3 s): with the synthesized sensors at 250 Hz a barometer or
///   magnetometer reading waits up to 16 ms, a GNSS solution 8 ms (#942).
/// - **Horizontal position and velocity** come from GNSS, and read NaN while the filter doesn't
///   hold them as valid: the controllers fly level on them. Without GNSS the filter holds its
///   own position to keep the tilt bounded; that position stays invalid. A NaN here is always a
///   position or velocity withheld, with [`health`](Estimator::health)'s `horizontal` false on
///   the same tick, and never the filter's arithmetic: fusion-nav refuses a step or a fuse whose
///   result isn't finite, and its own state ([`filter`](Self::filter)) stays finite (#1114).
/// - **GNSS.** A solution is fused if it is [usable](GnssSample::is_usable) (a 3D fix, PX4's
///   `GNSS_REQ_FIX`) and passes the fix-quality gate: its reported accuracies within
///   [`gnss_max_horizontal_accuracy_m`](FusionNavConfig::gnss_max_horizontal_accuracy_m),
///   [`gnss_max_vertical_accuracy_m`](FusionNavConfig::gnss_max_vertical_accuracy_m), and
///   [`gnss_max_speed_accuracy_mps`](FusionNavConfig::gnss_max_speed_accuracy_mps), at least
///   [`gnss_min_satellites`](FusionNavConfig::gnss_min_satellites). Its position and velocity
///   are fused at the time it was measured, its [age](GnssSample::age) before the tick it came
///   on (up to fusion-nav's `LATENCY_HORIZON`, 0.3 s), each at the receiver's accuracy floored
///   at [`gnss_position_noise_m`](FusionNavConfig::gnss_position_noise_m) and
///   [`gnss_velocity_noise_mps`](FusionNavConfig::gnss_velocity_noise_mps). The first one
///   places the navigation origin under the estimate, so the position stays relative to where
///   the filter started. Without accepted solutions the position and velocity go invalid once
///   their uncertainty passes the filter's `accuracy` bars (5 m, 1 m/s: under 2 s on a
///   figure-eight), and at the latest after its `timeouts.dead_reckoning_after` (5 s, PX4's
///   `EKF2_NOAID_TOUT`).
/// - **GNSS faults.** A solution that exactly repeats the last one, position and velocity, is a
///   receiver stuck on an old solution, and isn't fused: the receiver counts as silent, and the
///   position goes invalid as above. A receiver's noise moves some digit of each new solution;
///   one held still may still repeat one, which then costs that fix (how often the ARK SAM GPS
///   does is open, `docs/hardware/ark-sam-gps.md`). A fix the filter's innovation gate rejects
///   disagrees with the estimate: once the gate has rejected the GNSS position or velocity for
///   [`gnss_rejection_timeout_s`](FusionNavConfig::gnss_rejection_timeout_s), the horizontal
///   position and velocity are untrusted (read NaN), until the gate has gone
///   [`gnss_retrust_s`](FusionNavConfig::gnss_retrust_s) without a rejection. fusion-nav adopts
///   a fix the gate keeps rejecting after its `recovery.gnss_position` (7 s, PX4's
///   `reset_timeout_max`), right or not, so a lasting jump becomes the position: the
///   estimator failsafe is landing by then, and the position is trusted again only once the
///   receiver has agreed with it for the retrust time. An IMU restart keeps both verdicts: a
///   stuck receiver stays stuck.
/// - **Altitude** is the barometer's (the filter's estimate of the barometer's reading at the
///   start, less the height gained since), so it matches [`ComplementaryFilter`]'s. fusion-nav
///   drops that reference when it adopts a GNSS height its gate kept rejecting, and reads a new
///   one from the estimate at the next barometer reading; in between, the altitude carries on
///   from where it was, moving with the estimated height, rather than reading NaN while the
///   barometer still counts as measuring it (#951).
/// - A reading that isn't finite counts as missing. An IMU reading stands for the time since the
///   last one used, so a dropped reading's turn isn't lost. Past
///   [`imu_timeout_s`](FusionNavConfig::imu_timeout_s) with no IMU reading, the rates and
///   acceleration read NaN and nothing is healthy, and the next reading starts the filter over
///   from the accelerometer: the attitude it held is stale. The tilt is then untrusted until the
///   filter converges again, about 20 s without GNSS.
///
/// [`Initialization::min_duration`]: ::fusion_nav::prelude::Initialization::min_duration
/// [`ComplementaryFilter`]: super::complementary::ComplementaryFilter
///
/// # Examples
///
/// ```
/// use std::time::Duration;
/// use lapwing::estimation::fusion_nav::FusionNav;
/// use lapwing::estimation::{Estimator, ImuSample, SensorFrame};
/// use lapwing::{GRAVITY, Vec3};
///
/// // Level and still.
/// let frame = SensorFrame {
///     imu: Some(ImuSample {
///         gyro_radps: Vec3::zeros(),
///         specific_force_mps2: Vec3::new(0.0, 0.0, -GRAVITY),
///     }),
///     ..Default::default()
/// };
/// let tick = Duration::from_millis(4);
/// let mut filter = FusionNav::default();
/// filter.estimate(Duration::ZERO, &frame);
/// assert!(!filter.health().tilt); // aligning
/// for _ in 0..750 {
///     filter.estimate(tick, &frame); // 3 s at rest
/// }
/// assert!(filter.health().tilt && !filter.health().heading); // no magnetometer
/// ```
#[derive(Debug, Clone)]
pub struct FusionNav {
    config: FusionNavConfig,
    filter: Eskf,
    /// The readings the filter starts from; `None` once it has.
    window: Option<StaticWindow>,
    /// Sum of the `dt`s so far, in µs: the clock every reading is timed on.
    time_us: u64,
    /// The last usable IMU reading; `imu_age_s` says how old.
    imu: ImuSample,
    /// Seconds since the last usable IMU reading; infinite before the first.
    imu_age_s: f32,
    /// Seconds since the filter last accepted a barometer reading; infinite before the first.
    baro_age_s: f32,
    /// The last usable barometer and magnetometer readings, held for the window between theirs.
    baro_m: Option<f32>,
    mag_ut: Option<Vec3>,
    /// The filter's validity after the last tick.
    validity: Validity,
    /// Seconds the filter has held the tilt valid without a break.
    tilt_valid_s: f32,
    /// Lowest and highest barometer readings in the window, in m.
    window_baro_m: Option<(f32, f32)>,
    /// Whether the filter rejected the last barometer reading.
    baro_rejected: bool,
    /// How far the magnetometer's heading disagrees with the filter's, on average.
    heading_innovation: HeadingInnovation,
    /// The last GNSS solution that passed the fix-quality gate, to tell a repeat by.
    last_gnss: Option<GnssSolution>,
    /// Whether the gate's rejections leave the GNSS trusted.
    gnss_trust: GnssTrust,
    /// The readings waiting for a tick with a fuse to spare.
    pending: PendingReadings,
    /// The barometer's reading at the origin, in m, carried over a GNSS height adoption that
    /// dropped the filter's: what the altitude reads against until the filter reads a new one.
    carried_reference_m: Option<f32>,
}

impl Default for FusionNav {
    /// With [`FusionNavConfig::default`].
    fn default() -> Self {
        Self::new(FusionNavConfig::default())
    }
}

impl FusionNav {
    /// A filter that hasn't had a reading yet.
    ///
    /// # Panics
    ///
    /// If `config` is invalid ([`FusionNavConfig::validate`]).
    pub fn new(mut config: FusionNavConfig) -> Self {
        if let Err(error) = config.validate() {
            panic!("invalid FusionNavConfig: {error}");
        }
        // The start takes its heading from the magnetometer readings averaged across its
        // window, whose errors fusion-nav takes as correlated over 1.3 s against the window's
        // 2 s: worth about one reading, so seeded as uncertain as one. At fusion-nav's own 20°
        // the first reading after the start is fused at full weight and sets the heading alone:
        // at 0.1 rad heading noise, 4.8° RMS (11.4° worst) off just after starting at rest in 20
        // headings, against 2.7° (6.2°) seeded; 3.2° (7.7°) at PX4's 0.3 rad and 20° (#729).
        config.filter.init.sigma_yaw = Radians::from_radians(config.heading_noise_rad);
        let Ok(mut filter) = Eskf::new(config.filter) else {
            unreachable!("validate checked the filter's config");
        };
        // Refused only for a value that isn't finite, which validate rules out.
        let _ = filter.set_magnetic_declination(Radians::from_radians(config.declination_rad));
        FusionNav {
            config,
            filter,
            window: Some(StaticWindow::new()),
            time_us: 0,
            imu: ImuSample::default(),
            imu_age_s: f32::INFINITY,
            baro_age_s: f32::INFINITY,
            baro_m: None,
            mag_ut: None,
            validity: Validity::NONE,
            tilt_valid_s: 0.0,
            window_baro_m: None,
            baro_rejected: false,
            heading_innovation: HeadingInnovation::default(),
            last_gnss: None,
            gnss_trust: GnssTrust::default(),
            pending: PendingReadings::default(),
            carried_reference_m: None,
        }
    }

    /// The configuration it runs on.
    pub fn config(&self) -> &FusionNavConfig {
        &self.config
    }

    /// Whether the filter has started from its window.
    pub fn is_aligned(&self) -> bool {
        self.window.is_none()
    }

    /// The fusion-nav filter, for its diagnostics and covariance.
    pub fn filter(&self) -> &Eskf {
        &self.filter
    }

    /// How far, in rad, the magnetometer's heading disagrees with the filter's: the heading
    /// innovation (the magnetometer's heading less the filter's: positive where the magnetometer
    /// reads clockwise of the filter, seen from above) through a low-pass of
    /// [`heading_innovation_time_constant_s`](FusionNavConfig::heading_innovation_time_constant_s).
    /// 0 until the filter has fused a magnetometer reading since it started.
    pub fn heading_innovation_rad(&self) -> f32 {
        self.heading_innovation.filtered_rad
    }

    /// [`Estimator::estimate`], calling `lap` with each part of the update as that part ends:
    /// a caller that reads a clock at each call gets every part's duration as the time since
    /// the previous call, or since this call began for the first. A part that doesn't run this
    /// tick isn't called, so the sequence shows what ran, in the order [`EstimatePart`] gives.
    /// Each part includes the bookkeeping leading up to it since the previous one: the first,
    /// the readings' checks; the first fuse, the GNSS fix-quality gate.
    /// The update is the same whatever `lap` does.
    ///
    /// # Examples
    ///
    /// ```
    /// use std::time::Duration;
    /// use lapwing::estimation::fusion_nav::{EstimatePart, FusionNav};
    /// use lapwing::estimation::{ImuSample, SensorFrame};
    /// use lapwing::{GRAVITY, Vec3};
    ///
    /// let frame = SensorFrame {
    ///     imu: Some(ImuSample {
    ///         gyro_radps: Vec3::zeros(),
    ///         specific_force_mps2: Vec3::new(0.0, 0.0, -GRAVITY),
    ///     }),
    ///     ..Default::default()
    /// };
    /// let mut filter = FusionNav::default();
    /// let mut parts = Vec::new();
    /// filter.estimate_with(Duration::from_millis(4), &frame, &mut |part| parts.push(part));
    /// // Still aligning: the reading goes into the start's window.
    /// assert_eq!(parts, [EstimatePart::Start, EstimatePart::Output]);
    /// ```
    pub fn estimate_with(
        &mut self,
        dt: Duration,
        frame: &SensorFrame,
        lap: &mut impl FnMut(EstimatePart),
    ) -> VehicleState {
        let dt_s = dt.as_secs_f32();
        self.time_us = self.time_us.saturating_add(dt.as_micros() as u64);
        let time = Timestamp::from_micros(self.time_us);
        self.imu_age_s += dt_s;
        self.baro_age_s += dt_s;
        self.heading_innovation.age_s += dt_s;

        let imu = frame.imu.filter(ImuSample::is_usable);
        // A reading stands for the time since the last one used, so the turn of a dropped one
        // is in it; the prime's stands for nothing, and has nothing to integrate.
        let since_last_s = if self.imu_age_s.is_finite() {
            self.imu_age_s
        } else {
            dt_s
        };
        let nav_imu = imu
            .filter(|_| dt_s > 0.0)
            .map(|imu| nav_imu_sample(time, &imu, since_last_s));
        let resumed = self.is_aligned() && !self.imu_is_fresh() && nav_imu.is_some();
        if let Some(imu) = imu {
            self.imu = imu;
            self.imu_age_s = 0.0;
        }
        let baro_m = frame
            .baro
            .filter(BaroSample::is_usable)
            .map(|baro| baro.altitude_m);
        let mag_ut = frame
            .mag
            .map(|mag| mag.field_ut)
            .filter(|field| field.iter().all(|c| c.is_finite()));
        self.baro_m = baro_m.or(self.baro_m);
        self.mag_ut = mag_ut.or(self.mag_ut);

        // The window takes the barometer and magnetometer of the tick the filter starts on.
        let was_aligned = self.is_aligned();
        let mut fuses = self.config.max_fuses_per_tick;
        if resumed {
            // Past the timeout the turn that went unseen is unknown: start over from this
            // reading. The start fuses the magnetometer for its heading, one of the tick's fuses.
            self.restart(nav_imu_sample(time, &self.imu, dt_s));
            lap(EstimatePart::Start);
            fuses = fuses.saturating_sub(1);
        } else if was_aligned {
            if let Some(imu) = nav_imu {
                if self.predict_held(imu) {
                    fuses = fuses.saturating_sub(1);
                }
                lap(EstimatePart::Predict);
            }
        } else if let Some(nav_imu) = nav_imu {
            self.align(nav_imu);
            lap(EstimatePart::Start);
        }
        if was_aligned && self.is_aligned() {
            if let Some(altitude_m) = baro_m {
                self.pending.hold(time, Reading::Baro(altitude_m));
            }
            if let Some(field_ut) = mag_ut {
                self.pending.hold(time, Reading::Mag(field_ut));
            }
        }
        if self.is_aligned()
            && let Some(gnss) = frame.gnss.filter(|gnss| self.passes_gnss_gate(gnss))
        {
            // A repeat is stale: fused, its velocity passes the gate and pulls the estimate back
            // toward where the receiver was (74 m on a figure-eight, #812).
            let solution = GnssSolution::of(&gnss);
            if self.last_gnss != Some(solution) {
                let age_us = u64::try_from(gnss.age.as_micros()).unwrap_or(u64::MAX);
                let measured = Timestamp::from_micros(self.time_us.saturating_sub(age_us));
                self.pending.hold(measured, Reading::GnssPosition(gnss));
                self.pending.hold(measured, Reading::GnssVelocity(gnss));
            }
            self.last_gnss = Some(solution);
        }
        self.fuse_pending(fuses, lap);
        // Before the filter starts nothing has been judged, so nothing is being rejected.
        let rejecting_for_s = self.gnss_rejecting_for_s();
        self.gnss_trust.update(dt_s, rejecting_for_s, &self.config);
        self.validity = self.usable_validity();
        self.tilt_valid_s = if self.validity.tilt {
            self.tilt_valid_s + dt_s
        } else {
            0.0
        };
        let state = self.state();
        lap(EstimatePart::Output);
        state
    }

    /// Adds the tick's readings to the window, and starts the filter once it is long enough.
    fn align(&mut self, imu: NavImuSample) {
        let Some(window) = &mut self.window else {
            return;
        };
        let sample = StaticSample {
            imu,
            mag: self.mag_ut.map(|f| MagField::body(f.x, f.y, f.z)),
            baro: self.baro_m.map(Altitude::from_meters),
            ..Default::default()
        };
        // A refused sample (one not after the last) is left out; the window carries on.
        let _ = window.push(sample);
        // The IMU reads a steady climb as rest: the barometer's spread is what shows it.
        if let Some(altitude_m) = self.baro_m {
            let (low_m, high_m) = self
                .window_baro_m
                .map_or((altitude_m, altitude_m), |(low_m, high_m)| {
                    (low_m.min(altitude_m), high_m.max(altitude_m))
                });
            if high_m - low_m > self.config.window_baro_spread_m {
                self.start_a_window();
                self.window_baro_m = Some((altitude_m, altitude_m));
                return;
            }
            self.window_baro_m = Some((low_m, high_m));
        }
        if !window.is_long_enough(self.filter.config()) {
            return;
        }
        // A window that moved starts the filter coarsely, which `validity` reports; only an
        // unusable window is refused, and then a new one begins.
        match self.filter.initialize(window) {
            Ok(_) => self.window = None,
            Err(_) => self.start_a_window(),
        }
        if self.is_aligned() && self.filter.baro_reference().is_none() {
            self.reference_the_barometer();
        }
    }

    /// Begins a new window, with no barometer readings in it.
    fn start_a_window(&mut self) {
        self.window = Some(StaticWindow::new());
        self.window_baro_m = None;
    }

    /// Starts the filter over from one IMU reading, after the IMU was silent past
    /// [`imu_timeout_s`](FusionNavConfig::imu_timeout_s). Without GNSS the filter corrects a
    /// tilt it missed only slowly, through its position hold, and would call it trusted all the
    /// while: a 30° roll unseen through a 0.5 s gap was still 25° off 5 s later (#92).
    ///
    /// The tilt comes from the accelerometer, which reads a push as tilt, so it is seeded as
    /// [`restart_tilt_sigma_rad`](FusionNavConfig::restart_tilt_sigma_rad) uncertain and stays
    /// untrusted until the filter shrinks that. The heading comes from the latest magnetometer
    /// reading, or is seeded as unknown without one; the gyro bias is learned anew. Should the
    /// reading be refused, it aligns from a new window instead.
    fn restart(&mut self, imu: NavImuSample) {
        // The disagreement was with the heading the filter is about to drop, and a reading
        // still waiting was measured before the start, where fusion-nav can't place it.
        self.heading_innovation = HeadingInnovation::default();
        self.pending = PendingReadings::default();
        // It described a height the start is about to zero.
        self.carried_reference_m = None;
        if self.filter.initialize_coarse(imu).is_err() {
            self.start_a_window();
            return;
        }
        // The coarse start leaves the heading unestablished, so one magnetometer reading sets it.
        let heading_sigma_rad = match self.mag_ut {
            Some(field) => {
                let noise = HeadingNoise::from_sigma(self.config.heading_noise_rad);
                let field = MagField::body(field.x, field.y, field.z);
                let _ = self.filter.fuse_mag_heading(imu.time, field, noise);
                self.config.heading_noise_rad
            }
            None => UNKNOWN_HEADING_SIGMA_RAD,
        };
        // Its tilt σ is that of a reading at rest; seed the same state as uncertain as a push
        // makes it. Refused only for a σ that isn't finite or positive, which validate rules out.
        let init = &self.config.filter.init;
        let position_m = init.sigma_position.as_meters();
        let velocity_mps = self.config.restart_velocity_sigma_mps;
        let tilt_rad = self.config.restart_tilt_sigma_rad;
        let accel_bias_mps2 = init.sigma_accel_bias.as_m_per_s2();
        let gyro_bias_radps = init.sigma_gyro_bias.as_rad_per_s();
        let covariance = Covariance::from_sigmas([
            position_m,
            position_m,
            position_m,
            velocity_mps,
            velocity_mps,
            velocity_mps,
            tilt_rad,
            tilt_rad,
            heading_sigma_rad,
            accel_bias_mps2,
            accel_bias_mps2,
            accel_bias_mps2,
            gyro_bias_radps,
            gyro_bias_radps,
            gyro_bias_radps,
        ]);
        let state = self.filter.state();
        let _ = self.filter.initialize_from(state, covariance, imu.time);
        // The start zeroes the position but keeps the reference the flight began with, so the
        // altitude would read the height of that start: name it again from the latest
        // barometer reading.
        self.reference_the_barometer();
    }

    /// Names the barometer's reading at the origin from its latest one, if one is held. A
    /// window that moved sets no reference, and without GNSS the filter never reads one from its
    /// position, so the barometer would go unfused all flight; a restart keeps the old one,
    /// against a position it zeroed. Called as the filter starts and restarts, and on the first
    /// reading the filter refuses for want of one: a start before the barometer's first reading.
    fn reference_the_barometer(&mut self) {
        let Some(altitude_m) = self.baro_m else {
            return;
        };
        // Altitude is the reference less the down position, so the reference is the altitude
        // plus it.
        let [_, _, down_m] = self.filter.state().position.to_array();
        let reference = Altitude::from_meters(altitude_m + down_m);
        // Refused only for a reading or noise that isn't finite, which neither can be here.
        let _ = self.filter.set_baro_reference(
            reference,
            AltitudeNoise::from_sigma(self.config.baro_noise_m),
        );
    }

    /// Predicts over `imu`, and says whether fusion-nav's position hold fused inside the predict:
    /// while nothing aids the filter it fuses a held position every 0.2 s (`Eskf::predict`'s
    /// `hold_if_unaided`), an update as costly as a fuse of ours, so the tick has one fuse fewer
    /// to spare. On the ARK FPV a predict that held ran 565–579 µs against 267 µs (#942).
    ///
    /// Only an accepted hold counts. fusion-nav gates before it forms the gain (its `update`), so
    /// a rejected hold costs one 2 × 2 factorization and solve, not the gain and Joseph-form
    /// covariance that make a fuse cost what it does; a refused one is a numerical failure.
    fn predict_held(&mut self, imu: NavImuSample) -> bool {
        let accepted = |filter: &Eskf| filter.diagnostics().position_hold.accepted;
        let before = accepted(&self.filter);
        let _ = self.filter.predict(imu);
        accepted(&self.filter) != before
    }

    /// Fuses up to `fuses` of the waiting readings, the longest waiting first, each at the time
    /// it was measured: fusion-nav keeps the state of the last [`LATENCY_HORIZON`] (its
    /// `History`, 32 entries 10 ms apart), so a reading a few ticks old is judged against where
    /// the vehicle was when it was taken. Each outcome is in the filter's diagnostics.
    ///
    /// [`LATENCY_HORIZON`]: ::fusion_nav::prelude::LATENCY_HORIZON
    fn fuse_pending(&mut self, fuses: u8, lap: &mut impl FnMut(EstimatePart)) {
        for _ in 0..fuses {
            let Some((measured, reading)) = self.pending.take_longest_waiting() else {
                return;
            };
            match reading {
                Reading::Baro(altitude_m) => {
                    self.fuse_baro(measured, altitude_m);
                    lap(EstimatePart::Baro);
                }
                Reading::Mag(field_ut) => {
                    self.fuse_mag(measured, field_ut);
                    lap(EstimatePart::Mag);
                }
                Reading::GnssPosition(gnss) => {
                    self.fuse_gnss_position(measured, &gnss);
                    lap(EstimatePart::GnssPosition);
                }
                Reading::GnssVelocity(gnss) => {
                    self.fuse_gnss_velocity(measured, &gnss);
                    lap(EstimatePart::GnssVelocity);
                }
            }
        }
    }

    fn fuse_baro(&mut self, measured: Timestamp, altitude_m: f32) {
        let noise = AltitudeNoise::from_sigma(self.config.baro_noise_m);
        let fusion =
            self.filter
                .fuse_baro_altitude(measured, Altitude::from_meters(altitude_m), noise);
        // `is_accepted` counts an adoption past the recovery timeout too: it measured the height.
        if fusion.is_accepted() {
            self.baro_age_s = 0.0;
        }
        // Refused for want of a reference only while the position is unestablished (a start
        // that moved, no GNSS fix since), where fusion-nav can't read one from its estimate:
        // name it from this reading, and the next is fused against it. A start before the
        // barometer's first reading named none (#947).
        if fusion == Fusion::NoReference {
            self.reference_the_barometer();
        }
        self.baro_rejected = matches!(fusion, Fusion::Rejected { .. });
    }

    fn fuse_mag(&mut self, measured: Timestamp, field_ut: Vec3) {
        let noise = HeadingNoise::from_sigma(self.config.heading_noise_rad);
        let field = MagField::body(field_ut.x, field_ut.y, field_ut.z);
        let fusion = self.filter.fuse_mag_heading(measured, field, noise);
        // An adopted reading (one taken after a run of rejections) replaces the heading
        // with the magnetometer's: the disagreement was with the heading just dropped.
        if fusion.is_reset() {
            self.heading_innovation = HeadingInnovation::default();
        }
        // Only a reading the gate judged has an innovation.
        let gated = fusion.test_ratio().is_some();
        let innovation = self.filter.diagnostics().mag_heading.innovation;
        if let Some(innovation_rad) = innovation
            .and_then(|innovation| innovation.values().first().copied())
            .filter(|_| gated)
        {
            self.heading_innovation.update(innovation_rad, &self.config);
        }
    }

    /// The filter's validity, narrowed to what the state can carry. A static start establishes
    /// position (the vehicle is where it started), and the filter holds it valid until its
    /// covariance grows; but without GNSS the filter is dead reckoning, and a position it
    /// reckons is no position to fly to, nor is one held by GNSS it distrusts. The height is the
    /// barometer's, so it is valid while the filter accepts barometer readings, and briefly
    /// while it rejects them: after a start that moved, the filter counts its position, height
    /// included, as unestablished until GNSS, though the barometer measures the height all
    /// along.
    fn usable_validity(&self) -> Validity {
        if !self.is_aligned() {
            return Validity::NONE;
        }
        let state = self.filter.state();
        let validity = state.validity;
        let aided = state.status != Status::DeadReckoning;
        // Rejected readings say the height is off; missing ones only that it is unmeasured.
        let timeout_s = if self.baro_rejected {
            self.config.baro_rejection_timeout_s
        } else {
            self.config.baro_timeout_s
        };
        let measured_height = self.baro_age_s <= timeout_s;
        let aided = aided && self.gnss_trust.trusted;
        Validity {
            horizontal_position: validity.horizontal_position && aided,
            horizontal_velocity: validity.horizontal_velocity && aided,
            vertical_position: measured_height,
            vertical_velocity: measured_height,
            ..validity
        }
    }

    /// Whether `gnss` is usable and its fix good enough to fuse: the gate PX4's `GnssChecks`
    /// runs before EKF2 takes a receiver, on the accuracies and satellites alone.
    fn passes_gnss_gate(&self, gnss: &GnssSample) -> bool {
        let config = &self.config;
        // `<=` is false for NaN; `is_usable` has ruled it out already.
        gnss.is_usable()
            && gnss.horizontal_accuracy_m <= config.gnss_max_horizontal_accuracy_m
            && gnss.vertical_accuracy_m <= config.gnss_max_vertical_accuracy_m
            && gnss.speed_accuracy_mps <= config.gnss_max_speed_accuracy_mps
            && gnss.satellites >= config.gnss_min_satellites
    }

    /// How long, in s, the innovation gate has been rejecting the GNSS position or velocity:
    /// since the last fix it accepted, of whichever has been rejected longer, and infinite for
    /// one never accepted. `None` while neither is being rejected.
    fn gnss_rejecting_for_s(&self) -> Option<f32> {
        let diagnostics = self.filter.diagnostics();
        [&diagnostics.gnss_position, &diagnostics.gnss_velocity]
            .into_iter()
            .filter(|source| source.consecutive_rejections > 0)
            .map(|source| {
                source
                    .time_since_accepted
                    .map_or(f32::INFINITY, |since| since.as_secs())
            })
            .reduce(f32::max)
    }

    /// Fuses a gated GNSS solution's position, measured at `measured`, at the receiver's
    /// accuracy floored at [`gnss_position_noise_m`](FusionNavConfig::gnss_position_noise_m).
    /// A solution older than the filter's history reaches, or inconsistent with the estimate,
    /// changes nothing but the diagnostics.
    ///
    /// One the gate kept rejecting is adopted, height included, and fusion-nav then drops the
    /// barometer's reference with the height it described; the altitude carries on from the
    /// one before the fuse, against `carried_reference_m`, until the next barometer reading
    /// reads a new reference from the estimate.
    fn fuse_gnss_position(&mut self, measured: Timestamp, gnss: &GnssSample) {
        let floor_m = self.config.gnss_position_noise_m;
        let noise = PositionNoise::clamped(
            gnss.horizontal_accuracy_m,
            gnss.vertical_accuracy_m,
            SigmaBounds::at_least(floor_m),
            SigmaBounds::at_least(GNSS_VERTICAL_NOISE_RATIO * floor_m),
        );
        let fix = Geodetic::from_degrees(
            gnss.latitude_deg,
            gnss.longitude_deg,
            f64::from(gnss.height_m),
        );
        let antenna = self.gnss_antenna();
        let altitude_before_m = self.altitude_m();
        let _ = self
            .filter
            .fuse_gnss_geodetic(measured, fix, noise, antenna);
        if self.filter.baro_reference().is_none() {
            // Altitude is the reference less the down position (NED, positive down), so the
            // reference that keeps it is the altitude plus the down position the fuse left.
            let [_, _, down_m] = self.filter.state().position.to_array();
            self.carried_reference_m = altitude_before_m.map(|altitude_m| altitude_m + down_m);
        }
    }

    /// The altitude, in m (up): the barometer's reading at the origin less the down position,
    /// against the filter's reference or else the one carried over a height adoption. `None`
    /// with neither: before the barometer's first reading.
    fn altitude_m(&self) -> Option<f32> {
        let reference_m = self
            .filter
            .baro_reference()
            .map(|reference| reference.as_meters())
            .or(self.carried_reference_m)?;
        let [_, _, down_m] = self.filter.state().position.to_array();
        Some(reference_m - down_m)
    }

    /// Fuses the same solution's velocity, as
    /// [`fuse_gnss_position`](Self::fuse_gnss_position) its position, floored at
    /// [`gnss_velocity_noise_mps`](FusionNavConfig::gnss_velocity_noise_mps).
    fn fuse_gnss_velocity(&mut self, measured: Timestamp, gnss: &GnssSample) {
        let floor_mps = self.config.gnss_velocity_noise_mps;
        let noise = VelocityNoise::clamped(
            gnss.speed_accuracy_mps,
            GNSS_VERTICAL_NOISE_RATIO * gnss.speed_accuracy_mps,
            SigmaBounds::at_least(floor_mps),
            SigmaBounds::at_least(GNSS_VERTICAL_NOISE_RATIO * floor_mps),
        );
        let [north_mps, east_mps, down_mps] = gnss.velocity_ned_mps.into();
        let velocity = Velocity::ned(north_mps, east_mps, down_mps);
        let antenna = self.gnss_antenna();
        let _ = self
            .filter
            .fuse_gnss_velocity(measured, velocity, noise, antenna);
    }

    /// Where the antenna sits from the IMU, as fusion-nav takes it.
    fn gnss_antenna(&self) -> Position<Body> {
        let antenna = self.config.gnss_antenna_m;
        Position::body(antenna.x, antenna.y, antenna.z)
    }

    fn imu_is_fresh(&self) -> bool {
        self.imu_age_s <= self.config.imu_timeout_s
    }

    /// The estimate in the state's frames.
    fn state(&self) -> VehicleState {
        let unknown = f32::NAN;
        let fresh = self.imu_is_fresh();
        if !self.is_aligned() {
            return VehicleState {
                position_m: Vec3::new(unknown, unknown, self.baro_m.unwrap_or(unknown)),
                velocity_mps: Vec3::repeat(unknown),
                acceleration_mps2: Vec3::repeat(unknown),
                attitude: UnitQuaternion::identity(),
                angular_velocity_radps: if fresh {
                    self.imu.gyro_radps
                } else {
                    Vec3::repeat(unknown)
                },
                ..Default::default()
            };
        }

        let state = self.filter.state();
        let q = state.attitude.body_to_ned();
        let body_to_ned = UnitQuaternion::new_unchecked(Quaternion::new(q.w, q.x, q.y, q.z));
        let (roll_rad, pitch_rad, heading_rad) = euler_angles(&body_to_ned);

        // NED from the filter; the state's z is up.
        let [north_m, east_m, _] = state.position.to_array();
        let [north_mps, east_mps, down_mps] = state.velocity.to_array();
        let altitude_m = self.altitude_m().unwrap_or(unknown);
        let horizontal_m = if self.validity.horizontal_position {
            (north_m, east_m)
        } else {
            (unknown, unknown)
        };
        let horizontal_mps = if self.validity.horizontal_velocity {
            (north_mps, east_mps)
        } else {
            (unknown, unknown)
        };

        let (angular_velocity_radps, acceleration_mps2) = if fresh {
            let gyro_bias_radps = Vec3::from(state.gyro_bias.to_array());
            let accel_bias_mps2 = Vec3::from(state.accel_bias.to_array());
            // Specific force turned to NED, plus gravity (down): the acceleration, then z up.
            let specific_force_ned = body_to_ned * (self.imu.specific_force_mps2 - accel_bias_mps2);
            let acceleration_mps2 = Vec3::new(
                specific_force_ned.x,
                specific_force_ned.y,
                -(specific_force_ned.z + GRAVITY),
            );
            (self.imu.gyro_radps - gyro_bias_radps, acceleration_mps2)
        } else {
            (Vec3::repeat(unknown), Vec3::repeat(unknown))
        };

        VehicleState {
            position_m: Vec3::new(horizontal_m.0, horizontal_m.1, altitude_m),
            velocity_mps: Vec3::new(horizontal_mps.0, horizontal_mps.1, -down_mps),
            acceleration_mps2,
            attitude: body_to_ned,
            angular_velocity_radps,
            roll_rad,
            pitch_rad,
            heading_rad,
            airspeed_mps: None,
        }
    }
}

impl Estimator for FusionNav {
    fn estimate(&mut self, dt: Duration, frame: &SensorFrame) -> VehicleState {
        self.estimate_with(dt, frame, &mut |_| {})
    }

    /// While the IMU reports: `tilt` once the filter has held it valid for
    /// [`tilt_hold_s`](FusionNavConfig::tilt_hold_s), and `heading` from the filter's validity
    /// while the magnetometer agrees with it: not from when the
    /// [filtered innovation](FusionNav::heading_innovation_rad) passes
    /// [`heading_innovation_limit_rad`](FusionNavConfig::heading_innovation_limit_rad) until it
    /// is back under half of that;
    /// `vertical` (height and climb rate) while the filter accepts barometer readings, within
    /// [`baro_timeout_s`](FusionNavConfig::baro_timeout_s) of the last when they stop and
    /// [`baro_rejection_timeout_s`](FusionNavConfig::baro_rejection_timeout_s) when it rejects
    /// them, so also while the filter is between barometer references after a GNSS height
    /// adoption, when the altitude carries on from where it was; `horizontal` (position and
    /// velocity) from its validity when it isn't dead reckoning, so never without GNSS, nor on a
    /// receiver stuck on one solution, nor once the gate has rejected GNSS for
    /// [`gnss_rejection_timeout_s`](FusionNavConfig::gnss_rejection_timeout_s) until it has
    /// accepted it for [`gnss_retrust_s`](FusionNavConfig::gnss_retrust_s).
    /// Nothing before the filter starts.
    fn health(&self) -> EstimatorHealth {
        if !self.imu_is_fresh() {
            return EstimatorHealth::default();
        }
        let v = self.validity;
        EstimatorHealth {
            tilt: v.tilt && self.tilt_valid_s >= self.config.tilt_hold_s,
            heading: v.heading && self.heading_innovation.consistent,
            vertical: v.vertical_position && v.vertical_velocity,
            horizontal: v.horizontal_position && v.horizontal_velocity,
        }
    }
}

/// The heading innovation averaged over time, and whether it is small enough to trust the
/// heading by. Each magnetometer reading's innovation is noisy (5.8° RMS on the synthesized
/// sensors); what it shows on average is a heading the filter holds away from the
/// magnetometer's.
#[derive(Debug, Clone, Copy)]
struct HeadingInnovation {
    /// The low-passed innovation, in rad, wrapped to ±π.
    filtered_rad: f32,
    /// Seconds since the last innovation went in.
    age_s: f32,
    /// Whether the heading agrees with the magnetometer's, with hysteresis.
    consistent: bool,
}

impl Default for HeadingInnovation {
    fn default() -> Self {
        HeadingInnovation {
            filtered_rad: 0.0,
            age_s: 0.0,
            consistent: true,
        }
    }
}

impl HeadingInnovation {
    /// Takes in one reading's innovation, in rad.
    fn update(&mut self, innovation_rad: f32, config: &FusionNavConfig) {
        if !innovation_rad.is_finite() {
            return;
        }
        // First-order low-pass over the time since the last innovation, stepped along the short
        // way round the circle, so an error near 180° whose readings land either side of it
        // averages to 180° rather than to 0. After a gap longer than the time constant the first
        // reading moves it halfway, not all the way: one reading is as noisy as ever.
        let time_constant_s = config.heading_innovation_time_constant_s;
        let interval_s = self.age_s.min(time_constant_s);
        let blend = interval_s / (time_constant_s + interval_s);
        let step_rad = wrap_angle(innovation_rad - self.filtered_rad);
        self.filtered_rad = wrap_angle(self.filtered_rad + blend * step_rad);
        self.age_s = 0.0;

        let disagreement_rad = self.filtered_rad.abs();
        let limit_rad = config.heading_innovation_limit_rad;
        if disagreement_rad > limit_rad {
            self.consistent = false;
        } else if disagreement_rad < limit_rad * HEADING_RECOVERY_FRACTION {
            self.consistent = true;
        }
    }
}

/// What a receiver solved for in one GNSS solution, compared whole: a receiver's noise moves
/// some digit of each new solution, so an exact repeat is an old one sent again.
#[derive(Debug, Clone, Copy, PartialEq)]
struct GnssSolution {
    latitude_deg: f64,
    longitude_deg: f64,
    height_m: f32,
    velocity_ned_mps: Vec3,
}

impl GnssSolution {
    fn of(gnss: &GnssSample) -> Self {
        GnssSolution {
            latitude_deg: gnss.latitude_deg,
            longitude_deg: gnss.longitude_deg,
            height_m: gnss.height_m,
            velocity_ned_mps: gnss.velocity_ned_mps,
        }
    }
}

/// Whether GNSS is trusted, from how long the innovation gate has been rejecting it. Lost once
/// the gate has rejected it past
/// [`gnss_rejection_timeout_s`](FusionNavConfig::gnss_rejection_timeout_s); back once it has
/// gone [`gnss_retrust_s`](FusionNavConfig::gnss_retrust_s) without a rejection, as ArduPilot
/// EKF3 holds GNSS bad for flight (`NavEKF3_core::calcGpsGoodForFlight`).
#[derive(Debug, Clone, Copy)]
struct GnssTrust {
    trusted: bool,
    /// Seconds since the gate was last rejecting GNSS.
    clean_s: f32,
}

impl Default for GnssTrust {
    fn default() -> Self {
        GnssTrust {
            trusted: true,
            clean_s: 0.0,
        }
    }
}

impl GnssTrust {
    /// Steps it by `dt_s`, with how long the gate has been rejecting GNSS (`None` while it
    /// isn't). A rejection of unknown length (NaN) holds the trust as it is and restarts the
    /// clean clock.
    fn update(&mut self, dt_s: f32, rejecting_for_s: Option<f32>, config: &FusionNavConfig) {
        match rejecting_for_s {
            None => {
                self.clean_s += dt_s;
                if self.clean_s >= config.gnss_retrust_s {
                    self.trusted = true;
                }
            }
            Some(rejecting_for_s) => {
                self.clean_s = 0.0;
                if rejecting_for_s > config.gnss_rejection_timeout_s {
                    self.trusted = false;
                }
            }
        }
    }
}

/// A reading waiting for its fuse.
#[derive(Debug, Clone, Copy)]
enum Reading {
    /// A barometer altitude, in m.
    Baro(f32),
    /// A magnetometer field, in µT, along forward, right, down.
    Mag(Vec3),
    /// A gated GNSS solution's position.
    GnssPosition(GnssSample),
    /// The same solution's velocity.
    GnssVelocity(GnssSample),
}

impl Reading {
    /// Its source's place in [`PendingReadings`]: barometer, magnetometer, GNSS position, GNSS
    /// velocity, [`EstimatePart`]'s order.
    fn source(&self) -> usize {
        match self {
            Reading::Baro(_) => 0,
            Reading::Mag(_) => 1,
            Reading::GnssPosition(_) => 2,
            Reading::GnssVelocity(_) => 3,
        }
    }
}

/// Sources a reading waits from: [`Reading`]'s variants.
const SOURCES: usize = 4;

/// The readings waiting for a fuse, at most one per source, each with the time it was measured.
/// A source's newer reading replaces one still waiting: it measures the same thing later, so
/// the older one adds nothing the newer doesn't, and the wait stays bounded however far the
/// readings outrun the fuses. The newer reading keeps the older one's place in line, so a
/// barometer and a magnetometer both read every tick take turns: with each new reading sent to
/// the back, the magnetometer was never fused. A GNSS solution's place is when it was measured,
/// its age before it arrived, so it goes ahead of both; they take the ticks between solutions,
/// which at a receiver's rate (every 20 ticks or more at 250 Hz) is nearly all of them, and with
/// a solution every 2 ticks only 38 in 1,000 each.
#[derive(Debug, Clone, Copy, Default)]
struct PendingReadings {
    slots: [Option<Waiting>; SOURCES],
}

/// A reading in [`PendingReadings`].
#[derive(Debug, Clone, Copy)]
struct Waiting {
    /// When the source's first reading still unfused was measured: its place in line.
    since: Timestamp,
    /// When this reading was measured.
    measured: Timestamp,
    reading: Reading,
}

impl PendingReadings {
    /// Holds `reading`, measured at `measured`, in place of its source's waiting one.
    fn hold(&mut self, measured: Timestamp, reading: Reading) {
        let Some(slot) = self.slots.get_mut(reading.source()) else {
            return;
        };
        let since = slot.map_or(measured, |waiting| waiting.since);
        *slot = Some(Waiting {
            since,
            measured,
            reading,
        });
    }

    /// Takes out the reading of the source waiting longest, and when it was measured; of two
    /// waiting since the same time, the source first in [`Reading::source`]'s order.
    fn take_longest_waiting(&mut self) -> Option<(Timestamp, Reading)> {
        // `min_by_key` returns the first of equal keys, so a tie goes to the earlier slot.
        let slot = self
            .slots
            .iter_mut()
            .filter(|slot| slot.is_some())
            .min_by_key(|slot| slot.map(|waiting| waiting.since))?;
        slot.take()
            .map(|waiting| (waiting.measured, waiting.reading))
    }
}

/// `imu` as fusion-nav takes it: rates and specific force over the `dt_s` ending at `time`.
fn nav_imu_sample(time: Timestamp, imu: &ImuSample, dt_s: f32) -> NavImuSample {
    let gyro = imu.gyro_radps;
    let force = imu.specific_force_mps2;
    NavImuSample::from_rates(
        time,
        AngularRate::body(gyro.x, gyro.y, gyro.z),
        Acceleration::body(force.x, force.y, force.z),
        Seconds::from_secs(dt_s),
    )
}
