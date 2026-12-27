//! How the sensors are mounted: each sensor on the board ([`AxisMap`], fixed when the board is
//! built), and the board in the airframe ([`BoardRotation`], a param, applied by [`Mounted`]),
//! with the magnetometer's calibration between the two ([`MagCalibration`], params, applied by
//! [`Mounted`]).
//!
//! A reading turns into the airframe's body frame in three steps, in this order:
//!
//! 1. the sensor's mounting on the board ([`AxisMap`]), in the board's [`Sensors`];
//! 2. its calibration: a magnetometer's hard and soft iron in [`Mounted`] (the `MAG_` params),
//!    an accelerometer's offset in the board's [`Sensors`]; then
//! 3. the board's rotation in the airframe ([`Mounted`]).
//!
//! A calibration is fitted in the board's axes, so turning the board in a new airframe doesn't
//! spoil it. PX4 orders it the same way: its driver rotates the chip onto the board, then
//! `calibration::Magnetometer::Correct` takes the offset and scale off, then rotates by
//! `SENS_BOARD_ROT` for a sensor on the board.

use core::time::Duration;

use super::mag_calibration::MagCalibration;
#[cfg(feature = "param-metadata")]
use super::mag_calibration::{
    MAX_HARD_IRON_UT, MAX_SOFT_IRON_DIAGONAL, MAX_SOFT_IRON_OFF_DIAGONAL, MIN_SOFT_IRON_DIAGONAL,
};
use super::{SensorFrame, Sensors};
use crate::Configurable;
use crate::Vec3;
use crate::controllers::{InvalidConfig, Section};
#[cfg(feature = "param-metadata")]
use crate::params::metadata::{ParamMeta, ParamMetadata};
use crate::params::{Param, ParamTable, Params, param};

#[cfg(test)]
mod tests;

/// One of a sensor's own axes, pointing either way.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SignedAxis {
    /// The sensor's +X.
    PosX,
    /// The sensor's −X.
    NegX,
    /// The sensor's +Y.
    PosY,
    /// The sensor's −Y.
    NegY,
    /// The sensor's +Z.
    PosZ,
    /// The sensor's −Z.
    NegZ,
}

impl SignedAxis {
    /// The sensor axis's index (X 0, Y 1, Z 2).
    const fn index(self) -> usize {
        match self {
            Self::PosX | Self::NegX => 0,
            Self::PosY | Self::NegY => 1,
            Self::PosZ | Self::NegZ => 2,
        }
    }

    /// +1 along the axis, −1 against it.
    const fn sign(self) -> i8 {
        match self {
            Self::PosX | Self::PosY | Self::PosZ => 1,
            Self::NegX | Self::NegY | Self::NegZ => -1,
        }
    }

    /// The reading along this axis.
    fn of(self, sensor: &Vec3) -> f32 {
        match self {
            Self::PosX => sensor.x,
            Self::NegX => -sensor.x,
            Self::PosY => sensor.y,
            Self::NegY => -sensor.y,
            Self::PosZ => sensor.z,
            Self::NegZ => -sensor.z,
        }
    }
}

/// A sensor's mounting as the sensor axis that points along each body axis: forward, right,
/// and down (FRD, the [`SensorFrame`] frame).
///
/// Covers any mounting square to the board (multiples of 90° about each axis), which is how
/// boards place their sensors. It's a rotation, so a mirror image is refused: a sensor's axes
/// are right-handed, and so is FRD.
///
/// ```
/// use lapwing::Vec3;
/// use lapwing::estimation::mount::{AxisMap, SignedAxis};
///
/// // A sensor with +X right, +Y forward, +Z up.
/// const MOUNT: AxisMap = AxisMap::new(SignedAxis::PosY, SignedAxis::PosX, SignedAxis::NegZ);
/// let sensor = Vec3::new(1.0, 2.0, 3.0);
/// assert_eq!(MOUNT.to_body(&sensor), Vec3::new(2.0, 1.0, -3.0));
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AxisMap {
    forward: SignedAxis,
    right: SignedAxis,
    down: SignedAxis,
}

impl AxisMap {
    /// A sensor whose axes are already forward, right, and down.
    pub const IDENTITY: Self = Self::new(SignedAxis::PosX, SignedAxis::PosY, SignedAxis::PosZ);

    /// The sensor axes that point forward, right, and down.
    ///
    /// # Panics
    ///
    /// If a sensor axis appears twice, or the three make a mirror image rather than a
    /// rotation. In a `const`, that fails the build.
    pub const fn new(forward: SignedAxis, right: SignedAxis, down: SignedAxis) -> Self {
        let (f, r, d) = (forward.index(), right.index(), down.index());
        assert!(
            f != r && r != d && f != d,
            "each sensor axis must appear once"
        );
        // The determinant of a signed permutation: the permutation's parity times the signs.
        // An even permutation (X, Y, Z in cyclic order) keeps handedness.
        let is_cyclic = (f + 1) % 3 == r;
        let parity = if is_cyclic { 1 } else { -1 };
        let determinant = parity * forward.sign() * right.sign() * down.sign();
        assert!(
            determinant == 1,
            "an axis map must be a rotation, not a mirror image"
        );
        Self {
            forward,
            right,
            down,
        }
    }

    /// A vector in the sensor's axes, in the body frame (forward, right, down).
    pub fn to_body(&self, sensor: &Vec3) -> Vec3 {
        Vec3::new(
            self.forward.of(sensor),
            self.right.of(sensor),
            self.down.of(sensor),
        )
    }
}

/// How the board sits in the airframe, as one of the right-angle rotations PX4 and ArduPilot
/// number alike: PX4's `SENS_BOARD_ROT` and ArduPilot's `AHRS_ORIENTATION` (both from the
/// `Rotation` enum, PX4's `rotation.h`, ArduPilot's `AP_Math/rotations.h`). Each is a roll, then
/// a pitch, then a yaw of the board's axes into the airframe's (PX4's `rot_lookup`), so a vector
/// along the board's axes, rotated, lies along the airframe's: [`Yaw90`](Self::Yaw90) is a board
/// whose arrow points to the airframe's right.
///
/// The 45° steps and PX4's 38–40 (68°, 315°) are left out: every rotation here is a signed
/// permutation of the axes ([`AxisMap`]), applied with no trig. Codes 26 and 27 repeat 14 and 10,
/// as both stacks list them.
///
/// ```
/// use lapwing::Vec3;
/// use lapwing::estimation::mount::BoardRotation;
///
/// let rotation = BoardRotation::from_code(2.0).expect("yaw 90");
/// assert_eq!(rotation, BoardRotation::Yaw90);
/// // The board's forward (its arrow) is the airframe's right.
/// let board_forward = Vec3::new(1.0, 0.0, 0.0);
/// assert_eq!(rotation.axis_map().to_body(&board_forward), Vec3::new(0.0, 1.0, 0.0));
/// assert_eq!(BoardRotation::from_code(1.0), None); // yaw 45: not a right angle
/// ```
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
#[repr(u8)]
pub enum BoardRotation {
    /// Arrow forward, component side up.
    #[default]
    None = 0,
    /// Yaw 90°: arrow to the right.
    Yaw90 = 2,
    /// Yaw 180°: arrow back.
    Yaw180 = 4,
    /// Yaw 270°: arrow to the left.
    Yaw270 = 6,
    /// Roll 180°: upside down, arrow forward.
    Roll180 = 8,
    /// Roll 180°, yaw 90°.
    Roll180Yaw90 = 10,
    /// Pitch 180°: upside down, arrow back.
    Pitch180 = 12,
    /// Roll 180°, yaw 270°.
    Roll180Yaw270 = 14,
    /// Roll 90°.
    Roll90 = 16,
    /// Roll 90°, yaw 90°.
    Roll90Yaw90 = 18,
    /// Roll 270°.
    Roll270 = 20,
    /// Roll 270°, yaw 90°.
    Roll270Yaw90 = 22,
    /// Pitch 90°.
    Pitch90 = 24,
    /// Pitch 270°.
    Pitch270 = 25,
    /// Pitch 180°, yaw 90°: the same as [`Roll180Yaw270`](Self::Roll180Yaw270).
    Pitch180Yaw90 = 26,
    /// Pitch 180°, yaw 270°: the same as [`Roll180Yaw90`](Self::Roll180Yaw90).
    Pitch180Yaw270 = 27,
    /// Roll 90°, pitch 90°.
    Roll90Pitch90 = 28,
    /// Roll 180°, pitch 90°.
    Roll180Pitch90 = 29,
    /// Roll 270°, pitch 90°.
    Roll270Pitch90 = 30,
    /// Roll 90°, pitch 180°.
    Roll90Pitch180 = 31,
    /// Roll 270°, pitch 180°.
    Roll270Pitch180 = 32,
    /// Roll 90°, pitch 270°.
    Roll90Pitch270 = 33,
    /// Roll 180°, pitch 270°.
    Roll180Pitch270 = 34,
    /// Roll 270°, pitch 270°.
    Roll270Pitch270 = 35,
    /// Roll 90°, pitch 180°, yaw 90°.
    Roll90Pitch180Yaw90 = 36,
    /// Roll 90°, yaw 270°.
    Roll90Yaw270 = 37,
}

impl BoardRotation {
    /// Every rotation, in code order.
    pub const ALL: [Self; 26] = [
        Self::None,
        Self::Yaw90,
        Self::Yaw180,
        Self::Yaw270,
        Self::Roll180,
        Self::Roll180Yaw90,
        Self::Pitch180,
        Self::Roll180Yaw270,
        Self::Roll90,
        Self::Roll90Yaw90,
        Self::Roll270,
        Self::Roll270Yaw90,
        Self::Pitch90,
        Self::Pitch270,
        Self::Pitch180Yaw90,
        Self::Pitch180Yaw270,
        Self::Roll90Pitch90,
        Self::Roll180Pitch90,
        Self::Roll270Pitch90,
        Self::Roll90Pitch180,
        Self::Roll270Pitch180,
        Self::Roll90Pitch270,
        Self::Roll180Pitch270,
        Self::Roll270Pitch270,
        Self::Roll90Pitch180Yaw90,
        Self::Roll90Yaw270,
    ];

    /// The rotation PX4 and ArduPilot number `code`, if it is one of these; `None` for any other
    /// value, a fraction, NaN, or an infinity.
    pub fn from_code(code: f32) -> Option<Self> {
        Self::ALL
            .into_iter()
            .find(|rotation| f32::from(rotation.code()) == code)
    }

    /// Its number in PX4's and ArduPilot's `Rotation` enum.
    pub const fn code(self) -> u8 {
        self as u8
    }

    /// What a ground station lists it as.
    pub const fn label(self) -> &'static str {
        match self {
            Self::None => "No rotation",
            Self::Yaw90 => "Yaw 90°",
            Self::Yaw180 => "Yaw 180°",
            Self::Yaw270 => "Yaw 270°",
            Self::Roll180 => "Roll 180°",
            Self::Roll180Yaw90 => "Roll 180°, Yaw 90°",
            Self::Pitch180 => "Pitch 180°",
            Self::Roll180Yaw270 => "Roll 180°, Yaw 270°",
            Self::Roll90 => "Roll 90°",
            Self::Roll90Yaw90 => "Roll 90°, Yaw 90°",
            Self::Roll270 => "Roll 270°",
            Self::Roll270Yaw90 => "Roll 270°, Yaw 90°",
            Self::Pitch90 => "Pitch 90°",
            Self::Pitch270 => "Pitch 270°",
            Self::Pitch180Yaw90 => "Pitch 180°, Yaw 90°",
            Self::Pitch180Yaw270 => "Pitch 180°, Yaw 270°",
            Self::Roll90Pitch90 => "Roll 90°, Pitch 90°",
            Self::Roll180Pitch90 => "Roll 180°, Pitch 90°",
            Self::Roll270Pitch90 => "Roll 270°, Pitch 90°",
            Self::Roll90Pitch180 => "Roll 90°, Pitch 180°",
            Self::Roll270Pitch180 => "Roll 270°, Pitch 180°",
            Self::Roll90Pitch270 => "Roll 90°, Pitch 270°",
            Self::Roll180Pitch270 => "Roll 180°, Pitch 270°",
            Self::Roll270Pitch270 => "Roll 270°, Pitch 270°",
            Self::Roll90Pitch180Yaw90 => "Roll 90°, Pitch 180°, Yaw 90°",
            Self::Roll90Yaw270 => "Roll 90°, Yaw 270°",
        }
    }

    /// The rotation as the board axis along each airframe axis: forward, right, and down.
    pub const fn axis_map(self) -> AxisMap {
        use SignedAxis::{NegX, NegY, NegZ, PosX, PosY, PosZ};
        let (forward, right, down) = match self {
            Self::None => (PosX, PosY, PosZ),
            Self::Yaw90 => (NegY, PosX, PosZ),
            Self::Yaw180 => (NegX, NegY, PosZ),
            Self::Yaw270 => (PosY, NegX, PosZ),
            Self::Roll180 => (PosX, NegY, NegZ),
            Self::Roll180Yaw90 | Self::Pitch180Yaw270 => (PosY, PosX, NegZ),
            Self::Pitch180 => (NegX, PosY, NegZ),
            Self::Roll180Yaw270 | Self::Pitch180Yaw90 => (NegY, NegX, NegZ),
            Self::Roll90 => (PosX, NegZ, PosY),
            Self::Roll90Yaw90 => (PosZ, PosX, PosY),
            Self::Roll270 => (PosX, PosZ, NegY),
            Self::Roll270Yaw90 => (NegZ, PosX, NegY),
            Self::Pitch90 => (PosZ, PosY, NegX),
            Self::Pitch270 => (NegZ, PosY, PosX),
            Self::Roll90Pitch90 => (PosY, NegZ, NegX),
            Self::Roll180Pitch90 => (NegZ, NegY, NegX),
            Self::Roll270Pitch90 => (NegY, PosZ, NegX),
            Self::Roll90Pitch180 => (NegX, NegZ, NegY),
            Self::Roll270Pitch180 => (NegX, PosZ, PosY),
            Self::Roll90Pitch270 => (NegY, NegZ, PosX),
            Self::Roll180Pitch270 => (PosZ, NegY, PosX),
            Self::Roll270Pitch270 => (PosY, PosZ, PosX),
            Self::Roll90Pitch180Yaw90 => (PosZ, NegX, NegY),
            Self::Roll90Yaw270 => (NegZ, NegX, PosY),
        };
        AxisMap::new(forward, right, down)
    }
}

/// The board's rotation in the airframe when none is set: arrow forward, component side up.
pub const DEFAULT_BOARD_ROTATION: BoardRotation = BoardRotation::None;

/// [`Mounted`]'s config: the board's rotation in the airframe, and its magnetometer's
/// calibration in the board's axes.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MountConfig {
    /// The board's rotation as its [`BoardRotation`] code (PX4's `SENS_BOARD_ROT`). Kept as the
    /// param's `f32`, so [`validate`](Self::validate) can refuse a value that names no rotation
    /// (1, 2.5) rather than round it to one.
    pub board_rotation: f32,
    /// The magnetometer's hard and soft iron, in the board's axes: the `MAG_HARD_` and
    /// `MAG_SOFT_` params. The default corrects nothing; a board's firmware sets its own fit.
    pub mag_calibration: MagCalibration,
}

impl Default for MountConfig {
    /// No rotation, no magnetometer correction.
    fn default() -> Self {
        Self {
            board_rotation: f32::from(DEFAULT_BOARD_ROTATION.code()),
            mag_calibration: MagCalibration::default(),
        }
    }
}

impl MountConfig {
    /// The rotation [`board_rotation`](Self::board_rotation) names; `None` if it names none.
    pub fn rotation(&self) -> Option<BoardRotation> {
        BoardRotation::from_code(self.board_rotation)
    }

    /// Checks that [`board_rotation`](Self::board_rotation) is one of [`BoardRotation`]'s codes
    /// and the [`mag_calibration`](Self::mag_calibration) is in range
    /// ([`MagCalibration::validate`]).
    ///
    /// # Errors
    ///
    /// [`InvalidConfig`] when either isn't; a calibration's in the `mag_calibration` section.
    pub fn validate(&self) -> Result<(), InvalidConfig> {
        self.checked().map(|_| ())
    }

    /// The rotation [`board_rotation`](Self::board_rotation) names, once the whole config is
    /// valid; or why it isn't.
    fn checked(&self) -> Result<BoardRotation, InvalidConfig> {
        let rotation = self
            .rotation()
            .ok_or_else(|| InvalidConfig::new("board_rotation", "one of BoardRotation's codes"))?;
        self.mag_calibration
            .validate()
            .map_err(|e| e.in_section(Section::MagCalibration))?;
        Ok(rotation)
    }
}

/// A hard-iron axis's param, in µT; disarmed only.
macro_rules! hard_iron_param {
    ($name:literal, $axis:ident) => {
        Param::new(
            $name,
            |c: &MountConfig| c.mag_calibration.hard_iron_ut.$axis,
            |c: &mut MountConfig, v| c.mag_calibration.hard_iron_ut.$axis = v,
        )
        .disarmed_only()
    };
}

/// A soft-iron entry's param: `(row, column)` and its mirror `(column, row)` are one value, so
/// the matrix stays symmetric whatever is written. Disarmed only, as the hard iron's.
macro_rules! soft_iron_param {
    ($name:literal, $row:literal, $column:literal) => {
        Param::new(
            $name,
            |c: &MountConfig| c.mag_calibration.soft_iron[($row, $column)],
            |c: &mut MountConfig, v| {
                c.mag_calibration.soft_iron[($row, $column)] = v;
                c.mag_calibration.soft_iron[($column, $row)] = v;
            },
        )
        .disarmed_only()
    };
}

impl ParamTable for MountConfig {
    const PARAMS: &'static [Param<Self>] = &[
        param!("SENS_BOARD_ROT", board_rotation),
        hard_iron_param!("MAG_HARD_X", x),
        hard_iron_param!("MAG_HARD_Y", y),
        hard_iron_param!("MAG_HARD_Z", z),
        soft_iron_param!("MAG_SOFT_XX", 0, 0),
        soft_iron_param!("MAG_SOFT_YY", 1, 1),
        soft_iron_param!("MAG_SOFT_ZZ", 2, 2),
        soft_iron_param!("MAG_SOFT_XY", 0, 1),
        soft_iron_param!("MAG_SOFT_XZ", 0, 2),
        soft_iron_param!("MAG_SOFT_YZ", 1, 2),
    ];
}

/// Each rotation's code and label, for a ground station's list.
#[cfg(feature = "param-metadata")]
const BOARD_ROTATION_VALUES: [(f32, &str); BoardRotation::ALL.len()] = {
    let mut values = [(0.0, ""); BoardRotation::ALL.len()];
    let mut i = 0;
    while i < values.len() {
        let rotation = BoardRotation::ALL[i];
        values[i] = (rotation.code() as f32, rotation.label());
        i += 1;
    }
    values
};

#[cfg(feature = "param-metadata")]
const MAG_CALIBRATION: ParamMeta = ParamMeta::in_group("Sensors", "Magnetometer calibration");

#[cfg(feature = "param-metadata")]
const fn hard_iron(name: &'static str, description: &'static str) -> ParamMeta {
    MAG_CALIBRATION
        .param(name, description)
        .with_units("µT")
        .at_least(-MAX_HARD_IRON_UT)
        .at_most(MAX_HARD_IRON_UT)
}

#[cfg(feature = "param-metadata")]
const fn soft_iron_diagonal(name: &'static str, description: &'static str) -> ParamMeta {
    MAG_CALIBRATION
        .param(name, description)
        .at_least(MIN_SOFT_IRON_DIAGONAL)
        .at_most(MAX_SOFT_IRON_DIAGONAL)
}

#[cfg(feature = "param-metadata")]
const fn soft_iron_off_diagonal(name: &'static str, description: &'static str) -> ParamMeta {
    MAG_CALIBRATION
        .param(name, description)
        .at_least(-MAX_SOFT_IRON_OFF_DIAGONAL)
        .at_most(MAX_SOFT_IRON_OFF_DIAGONAL)
}

#[cfg(feature = "param-metadata")]
impl ParamMetadata for MountConfig {
    const METADATA: &'static [ParamMeta] = &[
        ParamMeta::in_group("Sensors", "Mounting")
            .param(
                "SENS_BOARD_ROT",
                "The board's rotation in the airframe (PX4's numbers); flies from the next boot",
            )
            .with_values(&BOARD_ROTATION_VALUES)
            .reboot_required(),
        hard_iron(
            "MAG_HARD_X",
            "The vehicle's own field along the board's forward, subtracted from the magnetometer's",
        ),
        hard_iron(
            "MAG_HARD_Y",
            "The vehicle's own field along the board's right, subtracted from the magnetometer's",
        ),
        hard_iron(
            "MAG_HARD_Z",
            "The vehicle's own field along the board's down, subtracted from the magnetometer's",
        ),
        soft_iron_diagonal("MAG_SOFT_XX", "Soft-iron scale of the board's forward axis"),
        soft_iron_diagonal("MAG_SOFT_YY", "Soft-iron scale of the board's right axis"),
        soft_iron_diagonal("MAG_SOFT_ZZ", "Soft-iron scale of the board's down axis"),
        soft_iron_off_diagonal("MAG_SOFT_XY", "Soft-iron skew between forward and right"),
        soft_iron_off_diagonal("MAG_SOFT_XZ", "Soft-iron skew between forward and down"),
        soft_iron_off_diagonal("MAG_SOFT_YZ", "Soft-iron skew between right and down"),
    ];
}

/// The board's [`Sensors`], their readings turned from the board's axes into the airframe's by
/// the board's rotation ([`MountConfig`], the `SENS_BOARD_ROT` param), the magnetometer's
/// calibrated first (the `MAG_` params).
///
/// Rotates the gyro's rates, the accelerometer's specific force, and the magnetometer's field;
/// before rotating the field, takes the vehicle's own out of it
/// ([`MagCalibration::apply`]). The barometer's altitude and a GNSS fix don't lie along the
/// board, so they pass through. The inner sensors have already applied each sensor's own
/// mounting and the accelerometer's offset, and deliver the field uncalibrated in the board's
/// axes (the [module](self)'s order). A NaN reading stays NaN on its new axis and an infinity
/// stays non-finite, for the estimator to refuse.
///
/// **The calibration flies from the next sample** after it is set: a ground station can fit and
/// apply it on the bench without a restart. Its params are
/// [disarmed only](crate::params::Param::disarmed_only): a [`FlightLoop`](crate::FlightLoop)
/// refuses them while armed, since a new fit turns the heading the estimator holds the moment it
/// lands. ArduPilot's `CompassCalibrator` likewise runs and accepts a fit only while disarmed.
///
/// **The rotation is read once, at the first [`sample`](Sensors::sample)** (the flight loop's
/// `prime`, after a board has loaded its saved params). A rotation set later is kept and
/// served, so it can be saved, but the board flies on the first one until it restarts: turning
/// every reading in flight would read as the vehicle itself turning. PX4 marks its
/// `SENS_BOARD_ROT` as needing a reboot too.
///
/// Serves its [`MountConfig`] as its [`params`](Sensors::params) (`SENS_BOARD_ROT`, then the
/// nine `MAG_` params), and only those: the inner sensors' own params, if any, aren't forwarded.
///
/// ```
/// use std::time::Duration;
/// use lapwing::Vec3;
/// use lapwing::estimation::mount::{BoardRotation, MountConfig, Mounted};
/// use lapwing::estimation::{ImuSample, SensorFrame, Sensors};
///
/// /// A board at rest, level, arrow forward.
/// struct Board;
/// impl Sensors for Board {
///     fn sample(&mut self, _dt: Duration) -> SensorFrame {
///         SensorFrame {
///             imu: Some(ImuSample {
///                 gyro_radps: Vec3::new(0.1, 0.0, 0.0), // rolling about its arrow
///                 specific_force_mps2: Vec3::new(0.0, 0.0, -9.8),
///             }),
///             ..Default::default()
///         }
///     }
/// }
///
/// // The board mounted with its arrow to the airframe's right.
/// let config = MountConfig {
///     board_rotation: f32::from(BoardRotation::Yaw90.code()),
///     ..MountConfig::default()
/// };
/// let mut mounted = Mounted::new(Board, config).expect("a rotation's code");
/// let imu = mounted.sample(Duration::ZERO).imu.expect("read");
/// assert_eq!(imu.gyro_radps, Vec3::new(0.0, 0.1, 0.0)); // the airframe pitching
/// assert_eq!(mounted.rotation(), Some(BoardRotation::Yaw90));
/// ```
#[derive(Debug, Clone)]
pub struct Mounted<S> {
    sensors: S,
    config: MountConfig,
    /// What `config` names: validated, so always a rotation.
    configured: BoardRotation,
    /// The rotation flown and its axis map, from the first sample on: the map is worked out once,
    /// not each tick.
    flown: Option<(BoardRotation, AxisMap)>,
}

impl<S> Mounted<S> {
    /// `sensors`, turned by `config`'s rotation from the first sample.
    ///
    /// # Errors
    ///
    /// [`InvalidConfig`] when `config` names no rotation or its magnetometer calibration is out
    /// of range ([`MountConfig::validate`]).
    pub fn new(sensors: S, config: MountConfig) -> Result<Self, InvalidConfig> {
        let configured = config.checked()?;
        Ok(Self {
            sensors,
            config,
            configured,
            flown: None,
        })
    }

    /// The rotation the readings are turned by, latched at the first sample; `None` before it.
    pub fn rotation(&self) -> Option<BoardRotation> {
        self.flown.map(|(rotation, _)| rotation)
    }

    /// The inner sensors.
    pub fn sensors(&self) -> &S {
        &self.sensors
    }
}

impl<S: Sensors> Sensors for Mounted<S> {
    fn sample(&mut self, dt: Duration) -> SensorFrame {
        let (_, to_airframe) = *self
            .flown
            .get_or_insert_with(|| (self.configured, self.configured.axis_map()));
        let mut frame = self.sensors.sample(dt);
        if let Some(imu) = frame.imu.as_mut() {
            imu.gyro_radps = to_airframe.to_body(&imu.gyro_radps);
            imu.specific_force_mps2 = to_airframe.to_body(&imu.specific_force_mps2);
        }
        if let Some(mag) = frame.mag.as_mut() {
            let calibrated_ut = self.config.mag_calibration.apply(&mag.field_ut);
            mag.field_ut = to_airframe.to_body(&calibrated_ut);
        }
        frame
    }

    fn params(&self) -> Option<&dyn Params> {
        Some(self)
    }

    fn params_mut(&mut self) -> Option<&mut dyn Params> {
        Some(self)
    }
}

impl<S> Configurable for Mounted<S> {
    type Config = MountConfig;

    fn config(&self) -> &MountConfig {
        &self.config
    }

    /// Keeps a valid config. Its magnetometer calibration flies from the next sample; its
    /// rotation from the next [`Mounted`] built with it (the next boot), since the rotation
    /// flown doesn't change once sampling has started.
    fn set_config(&mut self, config: MountConfig) -> Result<(), InvalidConfig> {
        self.configured = config.checked()?;
        self.config = config;
        Ok(())
    }
}
