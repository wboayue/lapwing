//! What the sensors measured this tick: see [`SensorFrame`].

use core::time::Duration;

use crate::Vec3;
use crate::params::Params;

/// One tick's sensor readings. A field is `None` when its sensor has nothing new: a sensor
/// slower than the loop (a barometer at 50 Hz under a 250 Hz loop) reports on the ticks it
/// sampled, so an [`Estimator`](super::Estimator) never counts one reading twice.
///
/// # Frame contract
///
/// Readings are in SI units and the FRD body frame (`x` forward, `y` right, `z` down) of the
/// airframe, the one [`VehicleState`](crate::VehicleState#frame-contract) uses. [`Sensors`]
/// has already applied how the board is mounted and each sensor's calibration, so an estimator
/// works on any board.
///
/// | Reading | Level, at rest, nose north | Positive |
/// |---|---|---|
/// | [`gyro_radps`](ImuSample::gyro_radps) | `(0, 0, 0)` | roll right, nose up, nose right |
/// | [`specific_force_mps2`](ImuSample::specific_force_mps2) | `(0, 0, −g)` | pushed forward, right, down |
/// | [`altitude_m`](BaroSample::altitude_m) | the ground's altitude | up |
/// | [`field_ut`](MagSample::field_ut) | `(north, east, down)` parts of the Earth's field | forward, right, down |
///
/// A [`GnssSample`] is the exception: a receiver measures where the vehicle is on the Earth, not
/// along the body, so its position is geodetic and its velocity north, east, down (its own
/// contract).
///
/// # Examples
///
/// ```
/// use lapwing::estimation::{ImuSample, SensorFrame};
/// use lapwing::{GRAVITY, Vec3};
///
/// // A tick on which only the IMU had a reading: level and still.
/// let frame = SensorFrame {
///     imu: Some(ImuSample {
///         gyro_radps: Vec3::zeros(),
///         specific_force_mps2: Vec3::new(0.0, 0.0, -GRAVITY),
///     }),
///     ..Default::default()
/// };
/// assert!(frame.baro.is_none());
/// ```
#[derive(Debug, Clone, Copy, Default, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct SensorFrame {
    /// Gyro and accelerometer, normally new every tick.
    pub imu: Option<ImuSample>,
    /// Barometer.
    pub baro: Option<BaroSample>,
    /// Magnetometer.
    pub mag: Option<MagSample>,
    /// Satellite navigation (GNSS): a receiver's latest solution, on the tick it arrived.
    pub gnss: Option<GnssSample>,
}

/// The gyro and accelerometer, each averaged over the tick.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ImuSample {
    /// Body rates about forward, right, and down, in rad/s, with the gyro's bias still in
    /// them: the [`Estimator`](super::Estimator) estimates and removes it.
    pub gyro_radps: Vec3,
    /// What the accelerometer feels along forward, right, and down, in m/s²: the vehicle's
    /// acceleration less gravity. Resting on the ground it feels the ground pushing up, which
    /// is `−g` along down.
    pub specific_force_mps2: Vec3,
}

/// The barometer's altitude.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct BaroSample {
    /// Altitude above the driver's datum (e.g. where it booted), in m, up positive. The driver
    /// converts from pressure.
    pub altitude_m: f32,
}

/// The magnetometer's field.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct MagSample {
    /// The Earth's magnetic field along forward, right, and down, in µT, with the vehicle's own
    /// field calibrated out.
    pub field_ut: Vec3,
}

/// One solution from a satellite navigation (GNSS) receiver: where the vehicle was and how fast
/// it moved when the receiver measured it, how sure the receiver is of both, and how long ago that
/// was.
///
/// # Frame contract
///
/// Position is geodetic, in the receiver's own units: latitude and longitude in degrees, `f64`
/// (an `f32` degree resolves only about 0.5 m), and height in m above the WGS84 ellipsoid, up
/// positive, as receivers compute it (u-blox `height`). Velocity is NED: north, east, down, in
/// m/s, so a climb reads negative `z`. Each accuracy is one standard deviation, as the receiver
/// reports it (u-blox `hAcc`, `vAcc`, `sAcc`).
///
/// A receiver reports at its own rate (5–10 Hz), and its solution is already old when it
/// arrives: [`age`](Self::age) says by how much, so an estimator fuses it against the state at
/// the time it was measured.
///
/// # Examples
///
/// ```
/// use std::time::Duration;
/// use lapwing::Vec3;
/// use lapwing::estimation::{GnssFix, GnssSample};
///
/// // Hovering, measured 100 ms before it arrived.
/// let sample = GnssSample {
///     fix: GnssFix::Fix3d,
///     latitude_deg: 47.397742,
///     longitude_deg: 8.545594,
///     height_m: 488.0,
///     velocity_ned_mps: Vec3::zeros(),
///     horizontal_accuracy_m: 0.9,
///     vertical_accuracy_m: 1.8,
///     speed_accuracy_mps: 0.4,
///     satellites: 12,
///     age: Duration::from_millis(100),
/// };
/// assert!(sample.is_usable());
/// assert!(!GnssSample { fix: GnssFix::Fix2d, ..sample }.is_usable());
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct GnssSample {
    /// What kind of solution the receiver has.
    pub fix: GnssFix,
    /// Latitude, in degrees, north positive.
    pub latitude_deg: f64,
    /// Longitude, in degrees, east positive.
    pub longitude_deg: f64,
    /// Height above the WGS84 ellipsoid, in m, up positive.
    pub height_m: f32,
    /// Velocity north, east, and down, in m/s.
    pub velocity_ned_mps: Vec3,
    /// Horizontal position accuracy, one standard deviation, in m.
    pub horizontal_accuracy_m: f32,
    /// Vertical position accuracy, one standard deviation, in m.
    pub vertical_accuracy_m: f32,
    /// Speed accuracy, one standard deviation on each axis, in m/s.
    pub speed_accuracy_mps: f32,
    /// Satellites used in the solution.
    pub satellites: u8,
    /// Time from the measurement to the tick it arrived on: the receiver's and the link's lag.
    pub age: Duration,
}

/// The kind of solution a GNSS receiver has: a position needs four satellites for a 3D fix,
/// three for a 2D one that assumes a height.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum GnssFix {
    /// No position: the numbers beside it mean nothing (many receivers report zeros).
    #[default]
    NoFix,
    /// Latitude and longitude, on an assumed height.
    Fix2d,
    /// Latitude, longitude, and height.
    Fix3d,
}

/// Fastest a GNSS velocity may be and be used, in m/s: past any vehicle here, under the
/// 500 m/s receivers are export-limited to, and small enough that nothing computed from it
/// overflows.
const MAX_GNSS_SPEED_MPS: f32 = 500.0;

/// Furthest from the ellipsoid a GNSS height may be and be used, in m: as for the barometer.
const MAX_GNSS_HEIGHT_M: f32 = MAX_BARO_ALTITUDE_M;

/// Largest accuracy, in m or m/s, a GNSS sample may report and be used: no fix is that poor,
/// and an estimator's variance of its square stays finite.
const MAX_GNSS_ACCURACY: f32 = 1e4;

impl GnssSample {
    /// Whether the sample can be fused: a 3D fix; a latitude within ±90° and a longitude within
    /// ±180°; a height, velocity, and accuracies that are finite and physically possible, the
    /// accuracies not negative. NaN fails every comparison. Says nothing of how accurate the
    /// fix is: an estimator gates on the reported accuracies itself.
    pub fn is_usable(&self) -> bool {
        let accuracies = [
            self.horizontal_accuracy_m,
            self.vertical_accuracy_m,
            self.speed_accuracy_mps,
        ];
        self.fix == GnssFix::Fix3d
            && self.latitude_deg.abs() <= 90.0
            && self.longitude_deg.abs() <= 180.0
            && self.height_m.abs() <= MAX_GNSS_HEIGHT_M
            && self
                .velocity_ned_mps
                .iter()
                .all(|mps| mps.abs() <= MAX_GNSS_SPEED_MPS)
            && accuracies
                .iter()
                .all(|accuracy| (0.0..=MAX_GNSS_ACCURACY).contains(accuracy))
    }
}

/// Most body rate, in rad/s, and specific force, in m/s², a reading may hold and be used: far
/// past any sensor's range (a 2000°/s gyro reads 35 rad/s, a 32 g accelerometer 314 m/s²), and
/// small enough that nothing computed from it overflows.
const MAX_IMU_READING: f32 = 1e4;

impl ImuSample {
    /// Whether every component is finite and physically possible. NaN fails the comparison.
    pub(crate) fn is_usable(&self) -> bool {
        self.gyro_radps
            .iter()
            .chain(&self.specific_force_mps2)
            .all(|reading| reading.abs() <= MAX_IMU_READING)
    }
}

/// Furthest from the datum, in m, a barometer reading may be and be used: above any altitude a
/// barometer works at, and small enough that nothing computed from it overflows.
const MAX_BARO_ALTITUDE_M: f32 = 1e5;

/// Strongest field, in µT, a magnetometer reading may hold and be used: the Earth's is under
/// 70 µT, a magnetometer saturates in the thousands, and a sum of readings this size can't
/// overflow.
const MAX_FIELD_UT: f32 = 1e4;

impl MagSample {
    /// Whether every component is finite and physically possible. NaN fails the comparison.
    pub(crate) fn is_usable(&self) -> bool {
        self.field_ut.iter().all(|ut| ut.abs() <= MAX_FIELD_UT)
    }
}

impl BaroSample {
    /// Whether the altitude is finite and physically possible. NaN fails the comparison.
    pub(crate) fn is_usable(&self) -> bool {
        self.altitude_m.abs() <= MAX_BARO_ALTITUDE_M
    }
}

/// Reads the sensors: a board's drivers, or readings synthesized from a simulator's true state.
///
/// # Examples
///
/// ```
/// use std::time::Duration;
/// use lapwing::Vec3;
/// use lapwing::estimation::{BaroSample, ImuSample, SensorFrame, Sensors};
///
/// /// An IMU read every tick and a barometer read every fifth.
/// struct Board {
///     ticks: u32,
/// }
///
/// impl Sensors for Board {
///     fn sample(&mut self, _dt: Duration) -> SensorFrame {
///         let baro_due = self.ticks % 5 == 0;
///         self.ticks += 1;
///         SensorFrame {
///             imu: Some(ImuSample::default()),
///             baro: baro_due.then_some(BaroSample { altitude_m: 12.0 }),
///             mag: None,
///             gnss: None,
///         }
///     }
/// }
///
/// let mut board = Board { ticks: 0 };
/// assert!(board.sample(Duration::ZERO).baro.is_some());
/// assert!(board.sample(Duration::from_millis(4)).baro.is_none());
/// ```
pub trait Sensors {
    /// The readings new since the last call, in the
    /// [`SensorFrame` frame contract](SensorFrame#frame-contract).
    ///
    /// `dt` is the time since that call; the first, made once before the control loop starts,
    /// passes `Duration::ZERO` (as [`StateSource::state`](crate::StateSource::state) does).
    /// Called once a tick, it must not block for longer than one.
    fn sample(&mut self, dt: Duration) -> SensorFrame;

    /// The sensors' tunable params, for sensors that have them
    /// ([`Mounted`](super::mount::Mounted)'s board rotation). [`Fused`](super::Fused) serves
    /// them as its [`StateSource::params`](crate::StateSource::params). The default has none,
    /// so sensors that wrap others forward this, and [`params_mut`](Self::params_mut), to serve
    /// the inner ones'.
    fn params(&self) -> Option<&dyn Params> {
        None
    }

    /// [`params`](Self::params), to write.
    fn params_mut(&mut self) -> Option<&mut dyn Params> {
        None
    }
}
