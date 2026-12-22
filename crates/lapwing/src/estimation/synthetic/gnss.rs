//! A GNSS receiver made up from a simulator's true state: see [`GnssModel`].

use core::time::Duration;

use super::Schedule;
use crate::controllers::{InvalidConfig, check, check_limit, check_positive};
use crate::estimation::{GnssFix, GnssSample};
use crate::math::all_finite;
use crate::{SplitMix64, Vec3, VehicleState};

#[cfg(test)]
mod tests;

/// Default [`GnssModelConfig::interval`]: 5 Hz, ArduPilot's simulated receiver (`SIM_GPS1_HZ`,
/// `SITL::GPSParms`).
pub const DEFAULT_GNSS_INTERVAL: Duration = Duration::from_millis(200);

/// Default [`GnssModelConfig::lag`]: the ARK FPV's u-blox M10, as its firmware ages its
/// solutions: the receiver's 120 ms, as ArduPilot gives it (`AP_GPS_UBLOX::get_lag`), plus 104 ms
/// for a NAV-PVT frame on the wire at 9600 baud, rounded (`docs/hardware/ark-sam-gps.md`).
pub const DEFAULT_GNSS_LAG: Duration = Duration::from_millis(220);

/// Default [`GnssModelConfig::horizontal_error_m`]: the spread of an ARK SAM GPS (u-blox M10)
/// held still under open sky, 1.56 m north and 1.87 m east over 20 minutes
/// (`docs/hardware/ark-sam-gps.md`).
pub const DEFAULT_GNSS_HORIZONTAL_ERROR_M: f32 = 1.7;

/// Default [`GnssModelConfig::vertical_error_m`]: the ARK SAM GPS's measured height spread
/// (`docs/hardware/ark-sam-gps.md`).
pub const DEFAULT_GNSS_VERTICAL_ERROR_M: f32 = 3.9;

/// Default [`GnssModelConfig::velocity_error_mps`]: the ARK SAM GPS's (u-blox M10) down velocity
/// spread held still, 0.057 m/s, its largest axis (north 0.030, east 0.033;
/// `docs/hardware/ark-sam-gps.md`), on all three. PX4's simulated receiver errs less, about
/// 0.02 m/s (`SensorGpsSim`'s `_vel_noise_density`, `_vel_noise_amplitude`, `_vel_markov_time`),
/// while the 0.4 m/s it sets in `speed_accuracy` (`SensorGpsSim::Run`) is a reported accuracy,
/// not an error. The error in flight is unmeasured (#856). Higher: the velocity, and through it
/// the climb rate `FusionNav` estimates, is noisier: from about 0.07 m/s, a landed copter's
/// climb rate wanders out of `TouchdownConfig::stopped_mps` and its disarm can wait seconds; at
/// 0.06 m/s, 2 lands in 100 wait past 1.5 s (#923).
pub const DEFAULT_GNSS_VELOCITY_ERROR_MPS: f32 = 0.06;

/// Default [`GnssModelConfig::reported_horizontal_accuracy_m`]: the median the ARK SAM GPS
/// reports held still, a sixth of its actual spread (`docs/hardware/ark-sam-gps.md`).
pub const DEFAULT_GNSS_REPORTED_HORIZONTAL_ACCURACY_M: f32 = 0.27;

/// Default [`GnssModelConfig::reported_vertical_accuracy_m`]: the ARK SAM GPS's median, an
/// eighth of its actual spread (`docs/hardware/ark-sam-gps.md`).
pub const DEFAULT_GNSS_REPORTED_VERTICAL_ACCURACY_M: f32 = 0.47;

/// Default [`GnssModelConfig::reported_speed_accuracy_mps`]: the ARK SAM GPS's median
/// (`docs/hardware/ark-sam-gps.md`).
pub const DEFAULT_GNSS_REPORTED_SPEED_ACCURACY_MPS: f32 = 0.12;

/// Default [`GnssModelConfig::position_correlation_s`]: how long the ARK SAM GPS's horizontal
/// error persists held still, 50 s east and 54 s north (`docs/hardware/ark-sam-gps.md`).
pub const DEFAULT_GNSS_POSITION_CORRELATION_S: f32 = 50.0;

/// Default [`GnssModelConfig::height_correlation_s`]: the ARK SAM GPS's, measured 59 s from
/// about 20 independent stretches, so rounded down (`docs/hardware/ark-sam-gps.md`).
pub const DEFAULT_GNSS_HEIGHT_CORRELATION_S: f32 = 55.0;

/// Default [`GnssModelConfig::velocity_correlation_s`]: fusion-nav's corpus median for the
/// velocity (`Correlation::default`, `gnss_velocity`).
pub const DEFAULT_GNSS_VELOCITY_CORRELATION_S: f32 = 0.5;

/// Default [`GnssModelConfig::satellites`]: the ARK SAM GPS's median on GPS, Galileo, and
/// BeiDou under open sky (`docs/hardware/ark-sam-gps.md`).
pub const DEFAULT_GNSS_SATELLITES: u8 = 19;

/// Default [`GnssModelConfig::origin`]: the bridge's default origin
/// (`lapwing_mavlink::DEFAULT_ORIGIN`), so a ground station maps the vehicle where its
/// receiver says it is.
pub const DEFAULT_GNSS_ORIGIN: GnssOrigin = GnssOrigin {
    latitude_deg: 34.884389,
    longitude_deg: -120.4035,
    height_m: 0.0,
};

/// Most solutions in flight between measurement and arrival: a lag up to three intervals.
const PENDING: usize = 4;

/// Faults a [`GnssFaults`] schedule holds at most.
pub const MAX_GNSS_FAULTS: usize = 4;

/// Accuracy, in m and m/s, a receiver without a fix reports: PX4's simulated receiver below
/// four satellites (`SensorGpsSim::Run`).
const NO_FIX_ACCURACY: f32 = 100.0;

/// Offset of the GNSS noise's seed from [`SensorModelConfig::seed`](super::SensorModelConfig::seed),
/// so the receiver draws its own sequence and the other sensors' noise is the same with or
/// without it.
const GNSS_SEED_OFFSET: u64 = 0x6e55;

/// The point a simulator's local position (0, 0, 0) is on the Earth.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GnssOrigin {
    /// Latitude, in degrees, north positive; strictly within ±90 (the projection degenerates at
    /// the poles).
    pub latitude_deg: f64,
    /// Longitude, in degrees, east positive; within ±180.
    pub longitude_deg: f64,
    /// Height above the WGS84 ellipsoid of the simulator's altitude datum, in m.
    pub height_m: f32,
}

/// WGS84 semi-major axis, in m (NGA.STND.0036, Table 3.1).
const WGS84_A_M: f64 = 6_378_137.0;
/// WGS84 first eccentricity squared (NGA.STND.0036, Table 3.5).
const WGS84_E2: f64 = 6.694_379_990_141e-3;

impl GnssOrigin {
    fn is_valid(&self) -> bool {
        self.latitude_deg.abs() < 90.0
            && self.longitude_deg.abs() <= 180.0
            && self.height_m.is_finite()
    }

    /// Meters per degree of latitude and of longitude at the origin, on the WGS84 ellipsoid: its
    /// meridian and prime-vertical radii of curvature. The tangent plane leaves the ellipsoid by
    /// d²/2R, under a centimeter within a few hundred meters.
    fn meters_per_degree(&self) -> (f64, f64) {
        let latitude_rad = self.latitude_deg.to_radians();
        let sin_latitude = libm::sin(latitude_rad);
        let curvature = 1.0 - WGS84_E2 * sin_latitude * sin_latitude;
        let prime_vertical_m = WGS84_A_M / libm::sqrt(curvature);
        let meridian_m = prime_vertical_m * (1.0 - WGS84_E2) / curvature;
        let per_rad_to_per_deg = core::f64::consts::PI / 180.0;
        (
            meridian_m * per_rad_to_per_deg,
            prime_vertical_m * libm::cos(latitude_rad) * per_rad_to_per_deg,
        )
    }
}

/// How a [`GnssModel`] reads: where, how often, how late, and how far off.
///
/// Each error is a first-order Gauss-Markov process per axis, as PX4's simulated receiver's is
/// (`SensorGpsSim::Run`): a wander that keeps most of itself from one solution to the next and
/// settles about its standard deviation, not white noise the estimator could average away. The
/// accuracies it reports are their own fields, apart from the errors: a real receiver's are
/// well below its actual spread, and an estimator has to cope with that.
///
/// # Examples
///
/// ```
/// use lapwing::estimation::synthetic::GnssModelConfig;
///
/// // A receiver twice as noisy as the default, and saying so.
/// let config = GnssModelConfig {
///     horizontal_error_m: 3.4,
///     reported_horizontal_accuracy_m: 0.54,
///     ..Default::default()
/// };
/// assert!(config.validate().is_ok());
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GnssModelConfig {
    /// Where the simulator's origin is on the Earth. Latitude within ±90° (not at a pole),
    /// longitude within ±180°, height finite. Defaults to [`DEFAULT_GNSS_ORIGIN`].
    pub origin: GnssOrigin,
    /// Time between solutions. Must be positive. Defaults to [`DEFAULT_GNSS_INTERVAL`].
    pub interval: Duration,
    /// Time from a solution's measurement to its arrival, reported as its
    /// [`age`](GnssSample::age). At most three intervals. Defaults to [`DEFAULT_GNSS_LAG`].
    pub lag: Duration,
    /// Standard deviation of the horizontal position error, north and east each, in m. Must be
    /// non-negative and finite. Defaults to [`DEFAULT_GNSS_HORIZONTAL_ERROR_M`].
    pub horizontal_error_m: f32,
    /// Standard deviation of the height error, in m. Must be non-negative and finite. Defaults
    /// to [`DEFAULT_GNSS_VERTICAL_ERROR_M`].
    pub vertical_error_m: f32,
    /// Standard deviation of the velocity error on each axis, in m/s. Must be non-negative and
    /// finite. Defaults to [`DEFAULT_GNSS_VELOCITY_ERROR_MPS`].
    pub velocity_error_mps: f32,
    /// Horizontal accuracy each solution reports, in m. Lower than
    /// [`horizontal_error_m`](Self::horizontal_error_m): a receiver that overstates its
    /// precision, as real ones do. Must be non-negative and finite. Defaults to
    /// [`DEFAULT_GNSS_REPORTED_HORIZONTAL_ACCURACY_M`].
    pub reported_horizontal_accuracy_m: f32,
    /// Vertical accuracy each solution reports, in m. Must be non-negative and finite. Defaults
    /// to [`DEFAULT_GNSS_REPORTED_VERTICAL_ACCURACY_M`].
    pub reported_vertical_accuracy_m: f32,
    /// Speed accuracy each solution reports, in m/s. Must be non-negative and finite. Defaults
    /// to [`DEFAULT_GNSS_REPORTED_SPEED_ACCURACY_MPS`].
    pub reported_speed_accuracy_mps: f32,
    /// Correlation time of the horizontal position error, in s. Higher: a slower wander, which
    /// an estimator averages away less. Must be positive and finite. Defaults to
    /// [`DEFAULT_GNSS_POSITION_CORRELATION_S`].
    pub position_correlation_s: f32,
    /// Correlation time of the height error, in s. Must be positive and finite. Defaults to
    /// [`DEFAULT_GNSS_HEIGHT_CORRELATION_S`].
    pub height_correlation_s: f32,
    /// Correlation time of the velocity error, in s. Must be positive and finite. Defaults to
    /// [`DEFAULT_GNSS_VELOCITY_CORRELATION_S`].
    pub velocity_correlation_s: f32,
    /// Satellites the solution reports using. Defaults to [`DEFAULT_GNSS_SATELLITES`].
    pub satellites: u8,
    /// Faults injected on a schedule. Defaults to none.
    pub faults: GnssFaults,
}

impl Default for GnssModelConfig {
    fn default() -> Self {
        GnssModelConfig {
            origin: DEFAULT_GNSS_ORIGIN,
            interval: DEFAULT_GNSS_INTERVAL,
            lag: DEFAULT_GNSS_LAG,
            horizontal_error_m: DEFAULT_GNSS_HORIZONTAL_ERROR_M,
            vertical_error_m: DEFAULT_GNSS_VERTICAL_ERROR_M,
            velocity_error_mps: DEFAULT_GNSS_VELOCITY_ERROR_MPS,
            reported_horizontal_accuracy_m: DEFAULT_GNSS_REPORTED_HORIZONTAL_ACCURACY_M,
            reported_vertical_accuracy_m: DEFAULT_GNSS_REPORTED_VERTICAL_ACCURACY_M,
            reported_speed_accuracy_mps: DEFAULT_GNSS_REPORTED_SPEED_ACCURACY_MPS,
            position_correlation_s: DEFAULT_GNSS_POSITION_CORRELATION_S,
            height_correlation_s: DEFAULT_GNSS_HEIGHT_CORRELATION_S,
            velocity_correlation_s: DEFAULT_GNSS_VELOCITY_CORRELATION_S,
            satellites: DEFAULT_GNSS_SATELLITES,
            faults: GnssFaults::NONE,
        }
    }
}

impl GnssModelConfig {
    /// The default receiver without error: it reports an accuracy of 0, which an estimator
    /// floors at its own.
    pub fn noise_free() -> Self {
        GnssModelConfig {
            horizontal_error_m: 0.0,
            vertical_error_m: 0.0,
            velocity_error_mps: 0.0,
            reported_horizontal_accuracy_m: 0.0,
            reported_vertical_accuracy_m: 0.0,
            reported_speed_accuracy_mps: 0.0,
            ..Default::default()
        }
    }

    /// Checks every field against the range its docs give.
    ///
    /// # Errors
    ///
    /// [`InvalidConfig`] naming the first field out of range.
    pub fn validate(&self) -> Result<(), InvalidConfig> {
        check(
            "origin",
            self.origin.is_valid(),
            "a latitude within ±90° (not a pole), a longitude within ±180°, a finite height",
        )?;
        check("interval", !self.interval.is_zero(), "positive")?;
        check(
            "lag",
            self.lag <= self.interval.saturating_mul(PENDING as u32 - 1),
            "at most three intervals",
        )?;
        check_limit("horizontal_error_m", self.horizontal_error_m)?;
        check_limit("vertical_error_m", self.vertical_error_m)?;
        check_limit("velocity_error_mps", self.velocity_error_mps)?;
        check_limit(
            "reported_horizontal_accuracy_m",
            self.reported_horizontal_accuracy_m,
        )?;
        check_limit(
            "reported_vertical_accuracy_m",
            self.reported_vertical_accuracy_m,
        )?;
        check_limit(
            "reported_speed_accuracy_mps",
            self.reported_speed_accuracy_mps,
        )?;
        check_positive("position_correlation_s", self.position_correlation_s)?;
        check_positive("height_correlation_s", self.height_correlation_s)?;
        check_positive("velocity_correlation_s", self.velocity_correlation_s)?;
        self.faults.validate()
    }
}

/// What a [`GnssFault`] does to the receiver's solutions while it lasts.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum GnssFaultKind {
    /// The receiver sends nothing: unplugged, or its link lost.
    Silent,
    /// The receiver has lost its fix: it reports [`GnssFix::NoFix`], no satellites, zeros for
    /// position and velocity (as many receivers do), and an accuracy of 100 m and 100 m/s.
    NoFix,
    /// The errors, and the accuracies reported with them, grow by `scale` (at least 1): fewer
    /// satellites, or multipath the receiver sees.
    Degraded {
        /// Factor on the errors and accuracies.
        scale: f32,
    },
    /// The position jumps by `offset_ned_m` (north, east, down, in m) with the accuracy
    /// unchanged: a glitch the receiver doesn't see, as ArduPilot's `SIM_GPS1_GLTCH` makes.
    Jump {
        /// The jump, in m, north, east, down.
        offset_ned_m: Vec3,
    },
    /// The receiver repeats its last solution from before the fault, as if new: PX4's `stuck`
    /// GPS failure injection.
    Stuck,
}

/// One fault, from `start` until `end`, both counted from the model's first sample.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GnssFault {
    /// When it begins.
    pub start: Duration,
    /// When it ends; after `start`.
    pub end: Duration,
    /// What it does.
    pub kind: GnssFaultKind,
}

impl GnssFault {
    fn is_active(&self, elapsed: Duration) -> bool {
        (self.start..self.end).contains(&elapsed)
    }
}

/// Faults a [`GnssModel`] injects, each over its own time range; where two overlap, both apply,
/// in the order added.
///
/// # Examples
///
/// ```
/// use std::time::Duration;
/// use lapwing::estimation::synthetic::{GnssFault, GnssFaultKind, GnssFaults};
///
/// // No fix from 30 s to 40 s.
/// let faults = GnssFaults::NONE.with(GnssFault {
///     start: Duration::from_secs(30),
///     end: Duration::from_secs(40),
///     kind: GnssFaultKind::NoFix,
/// });
/// assert!(faults.validate().is_ok());
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct GnssFaults {
    faults: [Option<GnssFault>; MAX_GNSS_FAULTS],
}

impl GnssFaults {
    /// No faults.
    pub const NONE: GnssFaults = GnssFaults {
        faults: [None; MAX_GNSS_FAULTS],
    };

    /// These faults and `fault`.
    ///
    /// # Panics
    ///
    /// If it already holds [`MAX_GNSS_FAULTS`].
    pub fn with(mut self, fault: GnssFault) -> Self {
        let Some(slot) = self.faults.iter_mut().find(|slot| slot.is_none()) else {
            panic!("a GnssFaults holds at most {MAX_GNSS_FAULTS} faults");
        };
        *slot = Some(fault);
        self
    }

    /// Checks each fault: an `end` after its `start`, a finite scale of at least 1, a finite jump.
    ///
    /// # Errors
    ///
    /// [`InvalidConfig`] naming the first fault field out of range.
    pub fn validate(&self) -> Result<(), InvalidConfig> {
        for fault in self.faults.iter().flatten() {
            check("faults.end", fault.end > fault.start, "after its start")?;
            match fault.kind {
                GnssFaultKind::Degraded { scale } => check(
                    "faults.scale",
                    scale >= 1.0 && scale.is_finite(),
                    "at least 1 and finite",
                )?,
                GnssFaultKind::Jump { offset_ned_m } => {
                    check("faults.offset_ned_m", all_finite(&offset_ned_m), "finite")?
                }
                GnssFaultKind::Silent | GnssFaultKind::NoFix | GnssFaultKind::Stuck => {}
            }
        }
        Ok(())
    }

    fn active(&self, elapsed: Duration) -> impl Iterator<Item = GnssFaultKind> + '_ {
        self.faults
            .iter()
            .flatten()
            .filter(move |fault| fault.is_active(elapsed))
            .map(|fault| fault.kind)
    }
}

/// A GNSS receiver read off a simulator's true state: solutions at its rate, each arriving its
/// lag after it was measured, with a correlated error and the accuracies a receiver reports,
/// and the faults its config schedules. [`SensorModel`](super::SensorModel) runs one.
///
/// The truth's local north and east go onto the Earth about the configured
/// [origin](GnssModelConfig::origin) on its tangent plane; its altitude above the simulator's
/// datum is the height above the origin's.
///
/// # Examples
///
/// ```
/// use std::time::Duration;
/// use lapwing::VehicleState;
/// use lapwing::estimation::synthetic::{GnssModel, GnssModelConfig};
///
/// let mut receiver = GnssModel::new(GnssModelConfig::default(), 0);
/// let truth = VehicleState::default();
/// let tick = Duration::from_millis(4);
/// assert!(receiver.sample(Duration::ZERO, &truth).is_none()); // measured, not yet arrived
/// let arrived = (0..60).find_map(|_| receiver.sample(tick, &truth)).expect("within 220 ms");
/// assert_eq!(arrived.age, Duration::from_millis(220));
/// ```
#[derive(Debug, Clone)]
pub struct GnssModel {
    config: GnssModelConfig,
    meters_per_degree: (f64, f64),
    rng: SplitMix64,
    /// Time since the first sample.
    elapsed: Duration,
    /// When it measures: at once, then each interval.
    schedule: Schedule,
    /// The error's state, in units of its standard deviation.
    position_error: Vec3,
    velocity_error: Vec3,
    /// Whether the error has been drawn yet.
    started: bool,
    /// Solutions measured and not yet arrived, oldest first.
    pending: [Option<Measured>; PENDING],
    /// The last solution delivered before a stuck fault, which it repeats.
    last_delivered: Option<GnssSample>,
}

impl GnssModel {
    /// A receiver that hasn't measured yet, drawing its noise from `seed` (offset from the
    /// other sensors').
    ///
    /// # Panics
    ///
    /// If `config` is invalid ([`GnssModelConfig::validate`]).
    pub fn new(config: GnssModelConfig, seed: u64) -> Self {
        if let Err(error) = config.validate() {
            panic!("invalid GnssModelConfig: {error}");
        }
        GnssModel {
            meters_per_degree: config.origin.meters_per_degree(),
            rng: SplitMix64::new(seed.wrapping_add(GNSS_SEED_OFFSET)),
            elapsed: Duration::ZERO,
            schedule: Schedule::new(config.interval),
            position_error: Vec3::zeros(),
            velocity_error: Vec3::zeros(),
            started: false,
            pending: [None; PENDING],
            last_delivered: None,
            config,
        }
    }

    /// The solution arriving in the `dt` up to `truth`, if one does. A non-finite part of
    /// `truth` gives a non-finite solution, which an estimator counts as unusable.
    pub fn sample(&mut self, dt: Duration, truth: &VehicleState) -> Option<GnssSample> {
        self.elapsed = self.elapsed.saturating_add(dt);
        for measured in self.pending.iter_mut().flatten() {
            measured.sample.age = measured.sample.age.saturating_add(dt);
        }
        if self.schedule.due(dt) {
            let measured = self.measure(truth);
            self.enqueue(measured);
        }
        let arrived = self.arrive()?;
        self.inject_faults(arrived)
    }

    /// A solution of `truth` now, with this measurement's error.
    fn measure(&mut self, truth: &VehicleState) -> Measured {
        self.step_errors();
        let config = self.config;
        let horizontal_m = config.horizontal_error_m;
        let position_error_ned_m = Vec3::new(
            self.position_error.x * horizontal_m,
            self.position_error.y * horizontal_m,
            self.position_error.z * config.vertical_error_m,
        );
        // The truth's z is up; NED's is down.
        let truth_ned_m = Vec3::new(truth.position_m.x, truth.position_m.y, -truth.position_m.z);
        let truth_ned_mps = Vec3::new(
            truth.velocity_mps.x,
            truth.velocity_mps.y,
            -truth.velocity_mps.z,
        );
        let velocity_error_ned_mps = self.velocity_error * config.velocity_error_mps;
        let mut sample = GnssSample {
            fix: GnssFix::Fix3d,
            latitude_deg: 0.0,
            longitude_deg: 0.0,
            height_m: 0.0,
            velocity_ned_mps: truth_ned_mps + velocity_error_ned_mps,
            horizontal_accuracy_m: config.reported_horizontal_accuracy_m,
            vertical_accuracy_m: config.reported_vertical_accuracy_m,
            speed_accuracy_mps: config.reported_speed_accuracy_mps,
            satellites: config.satellites,
            age: Duration::ZERO,
        };
        self.place(&mut sample, &(truth_ned_m + position_error_ned_m));
        Measured {
            sample,
            position_error_ned_m,
            velocity_error_ned_mps,
        }
    }

    /// Sets `sample`'s latitude, longitude, and height to local `ned_m` (north, east, down, m).
    fn place(&self, sample: &mut GnssSample, ned_m: &Vec3) {
        let origin = self.config.origin;
        let (m_per_deg_latitude, m_per_deg_longitude) = self.meters_per_degree;
        sample.latitude_deg = origin.latitude_deg + f64::from(ned_m.x) / m_per_deg_latitude;
        sample.longitude_deg = origin.longitude_deg + f64::from(ned_m.y) / m_per_deg_longitude;
        sample.height_m = origin.height_m - ned_m.z;
    }

    /// Steps each axis's error over one interval: it keeps `e^(−interval/τ)` of itself and gains
    /// as much fresh noise as keeps its standard deviation 1. The first measurement draws it from
    /// that spread.
    fn step_errors(&mut self) {
        let interval_s = self.config.interval.as_secs_f32();
        if !self.started {
            self.started = true;
            self.position_error = self.normal3();
            self.velocity_error = self.normal3();
            return;
        }
        let horizontal_kept = libm::expf(-interval_s / self.config.position_correlation_s);
        let height_kept = libm::expf(-interval_s / self.config.height_correlation_s);
        let velocity_kept = libm::expf(-interval_s / self.config.velocity_correlation_s);
        let position_kept = Vec3::new(horizontal_kept, horizontal_kept, height_kept);
        let position_fresh = position_kept.map(|kept| libm::sqrtf(1.0 - kept * kept));
        let velocity_fresh = libm::sqrtf(1.0 - velocity_kept * velocity_kept);
        let position_noise = self.normal3();
        let velocity_noise = self.normal3();
        self.position_error = self.position_error.component_mul(&position_kept)
            + position_noise.component_mul(&position_fresh);
        self.velocity_error = self.velocity_error * velocity_kept + velocity_noise * velocity_fresh;
    }

    fn normal3(&mut self) -> Vec3 {
        Vec3::new(self.rng.normal(), self.rng.normal(), self.rng.normal())
    }

    /// Adds `sample` behind the others; the oldest is dropped should they all be waiting, which
    /// the lag's limit rules out.
    fn enqueue(&mut self, measured: Measured) {
        if self.pending[PENDING - 1].is_some() {
            self.pending.rotate_left(1);
            self.pending[PENDING - 1] = None;
        }
        if let Some(slot) = self.pending.iter_mut().find(|slot| slot.is_none()) {
            *slot = Some(measured);
        }
    }

    /// The newest solution old enough to have arrived, with the older ones that have: a tick
    /// longer than the interval brings only the latest.
    fn arrive(&mut self) -> Option<Measured> {
        let lag = self.config.lag;
        let ripe = self
            .pending
            .iter()
            .take_while(|slot| slot.is_some_and(|measured| measured.sample.age >= lag))
            .count();
        let newest = self.pending.get(ripe.checked_sub(1)?).copied().flatten();
        self.pending.rotate_left(ripe);
        for slot in &mut self.pending[PENDING - ripe..] {
            *slot = None;
        }
        newest
    }

    /// `measured`'s solution as the faults active now leave it; `None` if they silence it.
    fn inject_faults(&mut self, measured: Measured) -> Option<GnssSample> {
        let mut sample = measured.sample;
        let faults = self.config.faults;
        let mut stuck = false;
        for kind in faults.active(self.elapsed) {
            match kind {
                GnssFaultKind::Silent => return None,
                GnssFaultKind::NoFix => {
                    sample = GnssSample {
                        fix: GnssFix::NoFix,
                        latitude_deg: 0.0,
                        longitude_deg: 0.0,
                        height_m: 0.0,
                        velocity_ned_mps: Vec3::zeros(),
                        horizontal_accuracy_m: NO_FIX_ACCURACY,
                        vertical_accuracy_m: NO_FIX_ACCURACY,
                        speed_accuracy_mps: NO_FIX_ACCURACY,
                        satellites: 0,
                        age: sample.age,
                    }
                }
                GnssFaultKind::Degraded { scale } => self.degrade(&mut sample, &measured, scale),
                GnssFaultKind::Jump { offset_ned_m } => self.jump(&mut sample, &offset_ned_m),
                GnssFaultKind::Stuck => stuck = true,
            }
        }
        if stuck {
            // Repeated as if new: the age is the fresh one's.
            return self.last_delivered.map(|last| GnssSample {
                age: sample.age,
                ..last
            });
        }
        self.last_delivered = Some(sample);
        Some(sample)
    }

    /// Grows `sample`'s error and accuracies by `scale`: the error drawn for it when it was
    /// `measured` is added `scale − 1` times more. That error, not the model's newest: with a
    /// lag past one interval, a newer measurement has stepped the model's on.
    fn degrade(&self, sample: &mut GnssSample, measured: &Measured, scale: f32) {
        let extra = scale - 1.0;
        self.jump(sample, &(measured.position_error_ned_m * extra));
        sample.velocity_ned_mps += measured.velocity_error_ned_mps * extra;
        sample.horizontal_accuracy_m *= scale;
        sample.vertical_accuracy_m *= scale;
        sample.speed_accuracy_mps *= scale;
    }

    /// Moves `sample`'s position by `offset_ned_m` (north, east, down, m).
    fn jump(&self, sample: &mut GnssSample, offset_ned_m: &Vec3) {
        let (m_per_deg_latitude, m_per_deg_longitude) = self.meters_per_degree;
        sample.latitude_deg += f64::from(offset_ned_m.x) / m_per_deg_latitude;
        sample.longitude_deg += f64::from(offset_ned_m.y) / m_per_deg_longitude;
        sample.height_m -= offset_ned_m.z;
    }
}

/// A solution waiting to arrive, with the error drawn for it, which a degraded fault scales.
#[derive(Debug, Clone, Copy)]
struct Measured {
    sample: GnssSample,
    /// Its position error, in m, north, east, down.
    position_error_ned_m: Vec3,
    /// Its velocity error, in m/s, north, east, down.
    velocity_error_ned_mps: Vec3,
}
