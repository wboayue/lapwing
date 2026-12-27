//! How each sensor is doing: see [`SensorStats`].

use core::time::Duration;

use super::SensorFrame;
use crate::controllers::{InvalidConfig, Section};
use crate::timing::Every;

#[cfg(test)]
mod tests;

/// A kind of sensor [`SensorStats`] keeps a row for.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum SensorKind {
    /// Gyro and accelerometer ([`SensorFrame::imu`]).
    Imu,
    /// Barometer ([`SensorFrame::baro`]).
    Baro,
    /// Magnetometer ([`SensorFrame::mag`]).
    Mag,
    /// Satellite navigation ([`SensorFrame::gnss`]). A solution without a 3D fix counts as
    /// unusable ([`GnssSample::is_usable`](super::GnssSample::is_usable)).
    Gnss,
    /// The pilot's radio receiver. No [`SensorFrame`] carries it yet, so its row reads not
    /// present.
    Rc,
}

impl SensorKind {
    /// Every kind, in row order.
    pub const ALL: [SensorKind; SENSOR_KINDS] = [
        SensorKind::Imu,
        SensorKind::Baro,
        SensorKind::Mag,
        SensorKind::Gnss,
        SensorKind::Rc,
    ];

    /// This kind's row in [`ALL`](Self::ALL).
    fn index(self) -> usize {
        self as usize
    }
}

/// The number of [`SensorKind`]s.
pub const SENSOR_KINDS: usize = 5;

/// Default [`SensorConfig::stale_after_s`] for the IMU: ten ticks of a 100 Hz loop, so one late
/// read doesn't flag it and a lost IMU reads unhealthy within 0.1 s. ArduPilot's
/// `AP_InertialSensor_Backend::update_gyro` flags a gyro on the first loop without a new sample;
/// a host loop's jitter would flicker that.
pub const DEFAULT_IMU_STALE_AFTER_S: f32 = 0.1;

/// Default [`SensorConfig::stale_after_s`] for the barometer: ArduPilot's `BARO_TIMEOUT_MS`
/// (`AP_Baro_Backend::update_healthy_flag`).
pub const DEFAULT_BARO_STALE_AFTER_S: f32 = 0.5;

/// Default [`SensorConfig::stale_after_s`] for the magnetometer: ArduPilot's
/// `AP_Compass::read`, which flags a compass not updated within 500 ms.
pub const DEFAULT_MAG_STALE_AFTER_S: f32 = 0.5;

/// Default [`SensorConfig::stale_after_s`] for satellite navigation: ArduPilot's
/// `GPS_TIMEOUT_MS` (`AP_GPS::update_instance`).
pub const DEFAULT_GNSS_STALE_AFTER_S: f32 = 4.0;

/// Default [`SensorConfig::stale_after_s`] for the radio receiver: ArduPilot's `RC_FS_TIMEOUT`
/// default.
pub const DEFAULT_RC_STALE_AFTER_S: f32 = 1.0;

/// What [`SensorStats`] expects of one sensor.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SensorConfig {
    /// Whether the vehicle is built with this sensor: reported as
    /// [`SensorStatus::enabled`], so a missing sensor the vehicle needs stands out from one it
    /// doesn't have.
    pub enabled: bool,
    /// Longest time, in s, since the last reading for the sensor to count as healthy. Higher:
    /// a lost sensor is flagged later; lower than the sensor's own period flags it between
    /// readings. Must be positive and finite.
    pub stale_after_s: f32,
}

/// What [`SensorStats`] expects of each sensor.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SensorStatsConfig {
    /// The IMU. Defaults to enabled, stale after [`DEFAULT_IMU_STALE_AFTER_S`].
    pub imu: SensorConfig,
    /// The barometer. Defaults to enabled, stale after [`DEFAULT_BARO_STALE_AFTER_S`].
    pub baro: SensorConfig,
    /// The magnetometer. Defaults to enabled, stale after [`DEFAULT_MAG_STALE_AFTER_S`].
    pub mag: SensorConfig,
    /// Satellite navigation. Defaults to not enabled, stale after
    /// [`DEFAULT_GNSS_STALE_AFTER_S`].
    pub gnss: SensorConfig,
    /// The radio receiver. Defaults to not enabled, stale after [`DEFAULT_RC_STALE_AFTER_S`].
    pub rc: SensorConfig,
}

impl Default for SensorStatsConfig {
    /// The sensors the reference estimator flies on (IMU, barometer, magnetometer) enabled.
    fn default() -> Self {
        let sensor = |enabled, stale_after_s| SensorConfig {
            enabled,
            stale_after_s,
        };
        Self {
            imu: sensor(true, DEFAULT_IMU_STALE_AFTER_S),
            baro: sensor(true, DEFAULT_BARO_STALE_AFTER_S),
            mag: sensor(true, DEFAULT_MAG_STALE_AFTER_S),
            gnss: sensor(false, DEFAULT_GNSS_STALE_AFTER_S),
            rc: sensor(false, DEFAULT_RC_STALE_AFTER_S),
        }
    }
}

impl SensorStatsConfig {
    /// Checks every sensor's `stale_after_s`, each in a section named for its field (`imu`,
    /// `baro`, ...).
    ///
    /// # Errors
    ///
    /// [`InvalidConfig`] naming the first sensor out of range.
    pub fn validate(&self) -> Result<(), InvalidConfig> {
        self.stale_after().map(|_| ())
    }

    /// Each sensor's config, in [`SensorKind::ALL`] order.
    fn sensors(&self) -> [SensorConfig; SENSOR_KINDS] {
        [self.imu, self.baro, self.mag, self.gnss, self.rc]
    }

    /// Each sensor's `stale_after_s` as a [`Duration`], in [`SensorKind::ALL`] order.
    fn stale_after(&self) -> Result<[Duration; SENSOR_KINDS], InvalidConfig> {
        const SECTIONS: [Section; SENSOR_KINDS] = [
            Section::Imu,
            Section::Baro,
            Section::Mag,
            Section::Gnss,
            Section::Rc,
        ];
        let mut stale_after = [Duration::ZERO; SENSOR_KINDS];
        for ((limit, sensor), section) in stale_after.iter_mut().zip(self.sensors()).zip(SECTIONS) {
            let duration = Duration::try_from_secs_f32(sensor.stale_after_s)
                .ok()
                .filter(|duration| !duration.is_zero());
            *limit = duration.ok_or_else(|| {
                InvalidConfig::new("stale_after_s", "positive and finite").in_section(section)
            })?;
        }
        Ok(stale_after)
    }
}

/// Counts each sensor's readings, for a health report: how many, how many unusable, how long
/// since the last, and how many in the last second.
///
/// Fed every tick's [`SensorFrame`] by [`Fused`](super::Fused) and [`Sensed`](crate::Sensed),
/// so a board and a simulator both get it. A reading is unusable when it isn't finite or
/// physically possible, the test an [`Estimator`](super::Estimator) drops it on. A tick costs a
/// few integer adds and compares per sensor.
///
/// A sensor is healthy while its last reading was usable and came within its
/// [`stale_after_s`](SensorConfig::stale_after_s), that limit included. The rate counts the
/// readings in the last closed window, a second of the `dt`s it was handed. A stalled tick
/// closes the window it lands in, stretched by the stall, so that window still reads the
/// readings before it; the stall shows as a low rate in the window after.
///
/// # Examples
///
/// ```
/// use std::time::Duration;
/// use lapwing::estimation::{
///     BaroSample, SensorFrame, SensorKind, SensorStats, SensorStatsConfig,
/// };
///
/// let mut stats = SensorStats::new(SensorStatsConfig::default())?;
/// let baro = SensorFrame { baro: Some(BaroSample { altitude_m: 12.0 }), ..Default::default() };
/// stats.update(Duration::ZERO, &baro);
/// assert!(stats.status(SensorKind::Baro).healthy);
/// assert!(!stats.status(SensorKind::Imu).present); // never read
///
/// // 0.6 s without a barometer reading: past its 0.5 s.
/// stats.update(Duration::from_millis(600), &SensorFrame::default());
/// assert!(!stats.status(SensorKind::Baro).healthy);
/// # Ok::<(), lapwing::controllers::InvalidConfig>(())
/// ```
#[derive(Debug, Clone)]
pub struct SensorStats {
    config: SensorStatsConfig,
    /// Each sensor's [`SensorConfig::stale_after_s`], in [`SensorKind::ALL`] order.
    stale_after: [Duration; SENSOR_KINDS],
    /// Each sensor's counts, in [`SensorKind::ALL`] order.
    counters: [Counter; SENSOR_KINDS],
    /// Closes the rate window once a second.
    window: Every,
}

/// Length of the window [`SensorStatus::rate_hz`] counts readings over.
const RATE_WINDOW: Duration = Duration::from_secs(1);

impl Default for SensorStats {
    /// Counts on [`SensorStatsConfig::default`].
    fn default() -> Self {
        Self::new(SensorStatsConfig::default())
            .unwrap_or_else(|_| unreachable!("the default config is valid"))
    }
}

impl SensorStats {
    /// Counts on `config`, with nothing read yet.
    ///
    /// # Errors
    ///
    /// [`InvalidConfig`] if `config` fails [`SensorStatsConfig::validate`].
    pub fn new(config: SensorStatsConfig) -> Result<Self, InvalidConfig> {
        let stale_after = config.stale_after()?;
        let mut window = Every::new(RATE_WINDOW);
        // `Every` fires on its first call: spend it, so the first window is a whole second.
        window.ready(Duration::ZERO);
        Ok(Self {
            config,
            stale_after,
            counters: [Counter::default(); SENSOR_KINDS],
            window,
        })
    }

    /// The config it counts on.
    pub fn config(&self) -> &SensorStatsConfig {
        &self.config
    }

    /// Counts `frame`, the readings at the end of a tick `dt` long; the first call, before the
    /// control loop starts, passes `Duration::ZERO`.
    pub fn update(&mut self, dt: Duration, frame: &SensorFrame) {
        // The window closes before this tick's readings count: they open the next one.
        if self.window.ready(dt) {
            for counter in &mut self.counters {
                counter.close_window();
            }
        }
        let readings = [
            frame.imu.map(|imu| imu.is_usable()),
            frame.baro.map(|baro| baro.is_usable()),
            frame.mag.map(|mag| mag.is_usable()),
            frame.gnss.map(|gnss| gnss.is_usable()),
            None,
        ];
        for (counter, reading) in self.counters.iter_mut().zip(readings) {
            counter.update(dt, reading);
        }
    }

    /// How the `kind` sensor is doing.
    pub fn status(&self, kind: SensorKind) -> SensorStatus {
        let index = kind.index();
        let counter = &self.counters[index];
        let fresh = counter
            .since_last
            .is_some_and(|since_last| since_last <= self.stale_after[index]);
        SensorStatus {
            present: counter.since_last.is_some(),
            enabled: self.config.sensors()[index].enabled,
            healthy: fresh && counter.last_usable,
            samples: counter.samples,
            unusable: counter.unusable,
            since_last_ms: counter.since_last.map(saturating_ms),
            rate_hz: counter.rate_hz,
        }
    }

    /// How every sensor is doing.
    pub fn report(&self) -> SensorReport {
        SensorReport {
            imu: self.status(SensorKind::Imu),
            baro: self.status(SensorKind::Baro),
            mag: self.status(SensorKind::Mag),
            gnss: self.status(SensorKind::Gnss),
            rc: self.status(SensorKind::Rc),
        }
    }
}

/// One sensor's counts.
#[derive(Debug, Clone, Copy, Default)]
struct Counter {
    samples: u32,
    unusable: u32,
    /// Readings in the open rate window.
    in_window: u16,
    /// Readings in the last closed window.
    rate_hz: u16,
    /// Time since the last reading; `None` before the first.
    since_last: Option<Duration>,
    /// Whether the last reading was usable.
    last_usable: bool,
}

impl Counter {
    /// Advances by `dt`, then counts `reading`: `Some(usable)` when the tick read the sensor.
    fn update(&mut self, dt: Duration, reading: Option<bool>) {
        if let Some(since_last) = &mut self.since_last {
            *since_last = since_last.saturating_add(dt);
        }
        let Some(usable) = reading else {
            return;
        };
        self.samples = self.samples.saturating_add(1);
        if !usable {
            self.unusable = self.unusable.saturating_add(1);
        }
        self.in_window = self.in_window.saturating_add(1);
        self.since_last = Some(Duration::ZERO);
        self.last_usable = usable;
    }

    fn close_window(&mut self) {
        self.rate_hz = self.in_window;
        self.in_window = 0;
    }
}

/// `duration` in whole ms, saturating at `u32::MAX` (49 days).
fn saturating_ms(duration: Duration) -> u32 {
    u32::try_from(duration.as_millis()).unwrap_or(u32::MAX)
}

/// How one sensor is doing: [`SensorStats::status`]. The present, enabled, and healthy flags
/// are MAVLink's `SYS_STATUS` triple (`onboard_control_sensors_present`, `_enabled`,
/// `_health`).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct SensorStatus {
    /// It has given a reading since boot.
    pub present: bool,
    /// The vehicle is built with it ([`SensorConfig::enabled`]).
    pub enabled: bool,
    /// Its last reading was usable and came within its
    /// [`stale_after_s`](SensorConfig::stale_after_s).
    pub healthy: bool,
    /// Readings since boot, saturating.
    pub samples: u32,
    /// Readings since boot that weren't finite or physically possible, saturating.
    pub unusable: u32,
    /// Time since the last reading, in ms, saturating; `None` before the first.
    pub since_last_ms: Option<u32>,
    /// Readings in the last whole second of loop time, in Hz; 0 in the first second.
    pub rate_hz: u16,
}

/// How every sensor is doing, a [`SensorStatus`] for each [`SensorKind`]:
/// [`SensorStats::report`].
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct SensorReport {
    /// The IMU.
    pub imu: SensorStatus,
    /// The barometer.
    pub baro: SensorStatus,
    /// The magnetometer.
    pub mag: SensorStatus,
    /// Satellite navigation.
    pub gnss: SensorStatus,
    /// The radio receiver.
    pub rc: SensorStatus,
}

impl SensorReport {
    /// The `kind` sensor's row, to walk every row in [`SensorKind::ALL`] order.
    ///
    /// # Examples
    ///
    /// ```
    /// use lapwing::estimation::{SensorKind, SensorStats};
    ///
    /// let report = SensorStats::default().report();
    /// let enabled: Vec<_> = SensorKind::ALL
    ///     .into_iter()
    ///     .filter(|kind| report.status(*kind).enabled)
    ///     .collect();
    /// assert_eq!(enabled, [SensorKind::Imu, SensorKind::Baro, SensorKind::Mag]);
    /// ```
    pub fn status(&self, kind: SensorKind) -> SensorStatus {
        match kind {
            SensorKind::Imu => self.imu,
            SensorKind::Baro => self.baro,
            SensorKind::Mag => self.mag,
            SensorKind::Gnss => self.gnss,
            SensorKind::Rc => self.rc,
        }
    }
}
