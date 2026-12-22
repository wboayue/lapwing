use std::panic::catch_unwind;
use std::vec::Vec;

use assert2::check;

use crate::Vec3;

use super::*;

const AXES: [SignedAxis; 6] = [
    SignedAxis::PosX,
    SignedAxis::NegX,
    SignedAxis::PosY,
    SignedAxis::NegY,
    SignedAxis::PosZ,
    SignedAxis::NegZ,
];

/// Every (forward, right, down) triple of sensor axes.
fn all_triples() -> impl Iterator<Item = (SignedAxis, SignedAxis, SignedAxis)> {
    AXES.into_iter().flat_map(|f| {
        AXES.into_iter()
            .flat_map(move |r| AXES.into_iter().map(move |d| (f, r, d)))
    })
}

#[test]
fn maps_each_body_axis_from_its_sensor_axis() {
    let sensor = Vec3::new(1.0, 2.0, 3.0);
    let rows = [
        // (forward, right, down, body)
        (
            SignedAxis::PosX,
            SignedAxis::PosY,
            SignedAxis::PosZ,
            Vec3::new(1.0, 2.0, 3.0),
        ),
        // +X right, +Y forward, +Z up.
        (
            SignedAxis::PosY,
            SignedAxis::PosX,
            SignedAxis::NegZ,
            Vec3::new(2.0, 1.0, -3.0),
        ),
        // Yawed 90° right: the sensor's +X points right, its −Y forward.
        (
            SignedAxis::NegY,
            SignedAxis::PosX,
            SignedAxis::PosZ,
            Vec3::new(-2.0, 1.0, 3.0),
        ),
        // Upside down about forward.
        (
            SignedAxis::PosX,
            SignedAxis::NegY,
            SignedAxis::NegZ,
            Vec3::new(1.0, -2.0, -3.0),
        ),
        // Each body axis from the next sensor axis.
        (
            SignedAxis::PosZ,
            SignedAxis::PosX,
            SignedAxis::PosY,
            Vec3::new(3.0, 1.0, 2.0),
        ),
    ];
    for (forward, right, down, body) in rows {
        check!(AxisMap::new(forward, right, down).to_body(&sensor) == body);
    }
}

#[test]
fn identity_leaves_a_vector_alone() {
    let sensor = Vec3::new(-0.5, 7.0, 9.81);
    check!(AxisMap::IDENTITY.to_body(&sensor) == sensor);
}

#[test]
fn accepts_exactly_the_24_rotations() {
    let accepted: Vec<AxisMap> = all_triples()
        .filter_map(|(f, r, d)| catch_unwind(|| AxisMap::new(f, r, d)).ok())
        .collect();
    check!(accepted.len() == 24);
    // A rotation keeps handedness: x × y = z still holds after mapping.
    for map in accepted {
        let x = map.to_body(&Vec3::x());
        let y = map.to_body(&Vec3::y());
        check!(x.cross(&y) == map.to_body(&Vec3::z()), "{map:?}");
    }
}

#[test]
fn refuses_a_repeated_axis() {
    let rows = [
        (SignedAxis::PosX, SignedAxis::PosX, SignedAxis::PosZ),
        (SignedAxis::PosX, SignedAxis::NegX, SignedAxis::PosZ),
        (SignedAxis::PosY, SignedAxis::PosX, SignedAxis::NegY),
        (SignedAxis::PosZ, SignedAxis::PosY, SignedAxis::PosZ),
    ];
    for (f, r, d) in rows {
        check!(
            catch_unwind(|| AxisMap::new(f, r, d)).is_err(),
            "{f:?} {r:?} {d:?}"
        );
    }
}

#[test]
fn refuses_a_mirror_image() {
    let rows = [
        // One axis flipped.
        (SignedAxis::PosX, SignedAxis::PosY, SignedAxis::NegZ),
        (SignedAxis::NegX, SignedAxis::PosY, SignedAxis::PosZ),
        // Two axes swapped.
        (SignedAxis::PosY, SignedAxis::PosX, SignedAxis::PosZ),
        // All three flipped.
        (SignedAxis::NegX, SignedAxis::NegY, SignedAxis::NegZ),
    ];
    for (f, r, d) in rows {
        check!(
            catch_unwind(|| AxisMap::new(f, r, d)).is_err(),
            "{f:?} {r:?} {d:?}"
        );
    }
}

// Board rotation.

use std::time::Duration;

use approx::assert_relative_eq;
use nalgebra::{Matrix3, Rotation3};

use crate::estimation::complementary::ComplementaryFilter;
use crate::estimation::mag_calibration::MagCalibration;
use crate::estimation::synthetic::SensorModel;
use crate::estimation::{
    BaroSample, Fused, GnssFix, GnssSample, ImuSample, MagSample, SensorFrame, Sensors,
};
use crate::guidance::copter::{CopterGuidance, CopterGuidanceConfig};
use crate::mixers::TableMixer;
use crate::params::{ParamError, Params};
use crate::stabilizers::copter::{CopterStabilizer, CopterStabilizerConfig};
use crate::testing::{ConstantCommander, NullVehicle};
use crate::{Command, ComposedVehicle, Configurable, FlightLoop, FlyOn, Sensed, StateSource};

/// PX4's `rot_lookup` (`rotation.h`): each code's roll, pitch, and yaw in degrees, for the
/// codes [`BoardRotation`] covers.
const PX4_ROT_LOOKUP: [(u8, f32, f32, f32); 26] = [
    (0, 0.0, 0.0, 0.0),
    (2, 0.0, 0.0, 90.0),
    (4, 0.0, 0.0, 180.0),
    (6, 0.0, 0.0, 270.0),
    (8, 180.0, 0.0, 0.0),
    (10, 180.0, 0.0, 90.0),
    (12, 0.0, 180.0, 0.0),
    (14, 180.0, 0.0, 270.0),
    (16, 90.0, 0.0, 0.0),
    (18, 90.0, 0.0, 90.0),
    (20, 270.0, 0.0, 0.0),
    (22, 270.0, 0.0, 90.0),
    (24, 0.0, 90.0, 0.0),
    (25, 0.0, 270.0, 0.0),
    (26, 0.0, 180.0, 90.0),
    (27, 0.0, 180.0, 270.0),
    (28, 90.0, 90.0, 0.0),
    (29, 180.0, 90.0, 0.0),
    (30, 270.0, 90.0, 0.0),
    (31, 90.0, 180.0, 0.0),
    (32, 270.0, 180.0, 0.0),
    (33, 90.0, 270.0, 0.0),
    (34, 180.0, 270.0, 0.0),
    (35, 270.0, 270.0, 0.0),
    (36, 90.0, 180.0, 90.0),
    (37, 90.0, 0.0, 270.0),
];

/// PX4 builds each rotation's matrix from its roll, pitch, and yaw as a 3-2-1 Euler rotation
/// (`get_rot_matrix`: `Dcmf(Eulerf(roll, pitch, yaw))`, yaw·pitch·roll); nalgebra's
/// `from_euler_angles` composes the same order. Rotating a vector with distinct components
/// shows where each axis goes and with which sign.
#[test]
fn each_rotation_turns_axes_as_px4s_table_says() {
    check!(PX4_ROT_LOOKUP.len() == BoardRotation::ALL.len());
    let board = Vec3::new(1.0, 2.0, 3.0);
    for (code, roll_deg, pitch_deg, yaw_deg) in PX4_ROT_LOOKUP {
        let rotation = BoardRotation::from_code(f32::from(code));
        check!(rotation.map(BoardRotation::code) == Some(code));
        let Some(rotation) = rotation else { continue };
        let matrix = Rotation3::from_euler_angles(
            roll_deg.to_radians(),
            pitch_deg.to_radians(),
            yaw_deg.to_radians(),
        );
        let expected = matrix * board;
        let airframe = rotation.axis_map().to_body(&board);
        for axis in 0..3 {
            check!(
                (airframe[axis] - expected[axis]).abs() < 1e-5,
                "code {code}: {airframe:?} against {expected:?}"
            );
        }
    }
}

/// The convention check on the table above, written out by hand from PX4's `rotate_3`: a
/// vector (x, y, z) along the board becomes these along the airframe.
#[test]
fn right_angles_match_px4s_rotate_3() {
    let (x, y, z) = (1.0, 2.0, 3.0);
    let rows = [
        (BoardRotation::Yaw90, Vec3::new(-y, x, z)),
        (BoardRotation::Roll90, Vec3::new(x, -z, y)),
        (BoardRotation::Pitch90, Vec3::new(z, y, -x)),
        (BoardRotation::Roll180, Vec3::new(x, -y, -z)),
        (BoardRotation::Roll180Yaw90, Vec3::new(y, x, -z)),
        (BoardRotation::Roll90Yaw270, Vec3::new(-z, -x, y)),
    ];
    for (rotation, expected) in rows {
        check!(
            rotation.axis_map().to_body(&Vec3::new(x, y, z)) == expected,
            "{rotation:?}"
        );
    }
}

#[test]
fn codes_are_distinct_ascending_and_labeled() {
    let codes: Vec<u8> = BoardRotation::ALL.iter().map(|r| r.code()).collect();
    check!(codes.windows(2).all(|pair| pair[0] < pair[1]));
    let labels: std::collections::HashSet<_> =
        BoardRotation::ALL.iter().map(|r| r.label()).collect();
    check!(labels.len() == BoardRotation::ALL.len());
}

#[test]
fn refuses_codes_that_name_no_right_angle() {
    let rows = [
        1.0,
        3.0,
        23.0,
        38.0,
        41.0,
        100.0,
        -1.0,
        2.5,
        0.5,
        f32::NAN,
        f32::INFINITY,
        f32::NEG_INFINITY,
    ];
    for code in rows {
        check!(BoardRotation::from_code(code) == None, "{code}");
        let config = MountConfig {
            board_rotation: code,
            ..MountConfig::default()
        };
        check!(config.validate().is_err(), "{code}");
        check!(Mounted::new(Quiet, config).is_err(), "{code}");
    }
}

#[test]
fn defaults_to_no_rotation() {
    check!(MountConfig::default().rotation() == Some(BoardRotation::None));
    check!(BoardRotation::default() == DEFAULT_BOARD_ROTATION);
    check!(DEFAULT_BOARD_ROTATION == BoardRotation::None);
}

/// Sensors with nothing to report.
struct Quiet;

impl Sensors for Quiet {
    fn sample(&mut self, _dt: Duration) -> SensorFrame {
        SensorFrame::default()
    }
}

/// Sensors that report the same frame every tick.
struct Fixed(SensorFrame);

impl Sensors for Fixed {
    fn sample(&mut self, _dt: Duration) -> SensorFrame {
        self.0
    }
}

fn gnss(velocity_ned_mps: Vec3, height_m: f32) -> GnssSample {
    GnssSample {
        fix: GnssFix::Fix3d,
        latitude_deg: 47.4,
        longitude_deg: 8.5,
        height_m,
        velocity_ned_mps,
        horizontal_accuracy_m: 0.9,
        vertical_accuracy_m: 1.8,
        speed_accuracy_mps: 0.4,
        satellites: 12,
        age: Duration::from_millis(100),
    }
}

/// A frame whose every reading holds `value` with distinct companions, so a moved axis shows.
fn frame_of(value: f32) -> SensorFrame {
    SensorFrame {
        imu: Some(ImuSample {
            gyro_radps: Vec3::new(value, 0.2, -0.3),
            specific_force_mps2: Vec3::new(0.1, value, -9.8),
        }),
        baro: Some(BaroSample { altitude_m: value }),
        mag: Some(MagSample {
            field_ut: Vec3::new(21.0, -3.5, value),
        }),
        gnss: Some(gnss(Vec3::new(1.0, value, -0.5), value)),
    }
}

/// `frame` with no magnetometer reading.
fn without_mag(frame: SensorFrame) -> SensorFrame {
    SensorFrame { mag: None, ..frame }
}

fn bits(v: Vec3) -> [u32; 3] {
    [v.x.to_bits(), v.y.to_bits(), v.z.to_bits()]
}

/// Every reading of every sensor, as bits.
fn frame_bits(frame: &SensorFrame) -> Vec<u64> {
    let mut out = Vec::new();
    if let Some(imu) = frame.imu {
        out.extend(bits(imu.gyro_radps).map(u64::from));
        out.extend(bits(imu.specific_force_mps2).map(u64::from));
    }
    if let Some(baro) = frame.baro {
        out.push(u64::from(baro.altitude_m.to_bits()));
    }
    if let Some(mag) = frame.mag {
        out.extend(bits(mag.field_ut).map(u64::from));
    }
    if let Some(gnss) = frame.gnss {
        out.push(gnss.latitude_deg.to_bits());
        out.push(gnss.longitude_deg.to_bits());
        out.push(u64::from(gnss.height_m.to_bits()));
        out.extend(bits(gnss.velocity_ned_mps).map(u64::from));
    }
    out
}

/// The default leaves the IMU, barometer, and GNSS readings as they were, bit for bit, NaN and
/// infinities included, and the field at its value: the identity calibration's zeros multiply
/// every axis, so a non-finite one makes the whole field non-finite, which the estimator drops
/// whole anyway.
#[test]
fn the_default_passes_every_reading_through_unchanged() {
    let rows = [
        frame_of(0.7),
        frame_of(-0.0),
        frame_of(f32::NAN),
        frame_of(-f32::NAN),
        frame_of(f32::INFINITY),
        frame_of(f32::NEG_INFINITY),
        frame_of(f32::MAX),
        SensorFrame::default(),
    ];
    for frame in rows {
        let mut mounted = Mounted::new(Fixed(frame), MountConfig::default()).expect("default");
        let out = mounted.sample(Duration::ZERO);
        check!(
            frame_bits(&without_mag(out)) == frame_bits(&without_mag(frame)),
            "{frame:?}"
        );
        if let (Some(sent), Some(got)) = (frame.mag, out.mag) {
            let finite = |v: Vec3| v.iter().all(|axis| axis.is_finite());
            if finite(sent.field_ut) {
                check!(got.field_ut == sent.field_ut, "{frame:?}");
            } else {
                check!(
                    !got.field_ut.iter().any(|axis| axis.is_finite()),
                    "{frame:?}"
                );
            }
        }
        check!(out.imu.is_some() == frame.imu.is_some());
        check!(out.baro.is_some() == frame.baro.is_some());
        check!(out.mag.is_some() == frame.mag.is_some());
        check!(out.gnss.is_some() == frame.gnss.is_some());
    }
}

/// Under a rotation, a NaN reading stays NaN on its new axis, and an infinity stays infinite,
/// its sign flipped where the axis is negated; finite companions land where the rotation puts
/// them, and the barometer and GNSS pass through bit for bit. The field's non-finite axis stays
/// non-finite on its new axis; the calibration spreads it to the rest
/// (`the_default_passes_every_reading_through_unchanged`).
#[test]
fn non_finite_readings_move_with_the_rotation() {
    // (rotation, value, expected gyro, specific force, mag): `frame_of(value)`'s gyro
    // (value, 0.2, -0.3), specific force (0.1, value, -9.8), and mag (21, -3.5, value).
    let rows = |v: f32| {
        [
            (
                BoardRotation::Yaw90, // (−y, x, z)
                [-0.2, v, -0.3],
                [-v, 0.1, -9.8],
                [3.5, 21.0, v],
            ),
            (
                BoardRotation::Roll180, // (x, −y, −z)
                [v, -0.2, 0.3],
                [0.1, -v, 9.8],
                [21.0, 3.5, -v],
            ),
            (
                BoardRotation::Roll90Yaw270, // (−z, −x, y)
                [0.3, -v, 0.2],
                [9.8, -0.1, v],
                [-v, -21.0, -3.5],
            ),
        ]
    };
    // Same value, NaN or not, with the same sign of infinity.
    let same =
        |actual: f32, expected: f32| (actual.is_nan() && expected.is_nan()) || actual == expected;
    for value in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        for (rotation, gyro, force, field) in rows(value) {
            let frame = frame_of(value);
            let mut mounted = Mounted::new(Fixed(frame), mount(rotation)).expect("valid");
            let out = mounted.sample(Duration::ZERO);
            let imu = out.imu.expect("imu");
            let mag = out.mag.expect("mag").field_ut;
            for axis in 0..3 {
                check!(
                    same(imu.gyro_radps[axis], gyro[axis]),
                    "{rotation:?} {value} gyro {axis}"
                );
                check!(
                    same(imu.specific_force_mps2[axis], force[axis]),
                    "{rotation:?} {value} force {axis}"
                );
                if !field[axis].is_finite() {
                    check!(!mag[axis].is_finite(), "{rotation:?} {value} mag {axis}");
                    check!(
                        mag[axis].is_nan() || mag[axis] == field[axis],
                        "{rotation:?} {value} mag {axis}"
                    );
                }
            }
            let passed = SensorFrame {
                imu: None,
                mag: None,
                ..out
            };
            let sent = SensorFrame {
                imu: None,
                mag: None,
                ..frame
            };
            check!(
                frame_bits(&passed) == frame_bits(&sent),
                "{rotation:?} {value}"
            );
        }
    }
}

fn mount(rotation: BoardRotation) -> MountConfig {
    MountConfig {
        board_rotation: f32::from(rotation.code()),
        ..MountConfig::default()
    }
}

/// Yawed 90°, the board's forward is the airframe's right: the gyro, the accelerometer, and the
/// magnetometer turn with it; the barometer and GNSS, which don't lie along the board, don't.
#[test]
fn rotates_the_imu_and_mag_but_not_baro_or_gnss() {
    let frame = frame_of(0.7);
    let mut mounted = Mounted::new(Fixed(frame), mount(BoardRotation::Yaw90)).expect("valid");
    let out = mounted.sample(Duration::ZERO);
    let imu = out.imu.expect("imu");
    check!(imu.gyro_radps == Vec3::new(-0.2, 0.7, -0.3));
    check!(imu.specific_force_mps2 == Vec3::new(-0.7, 0.1, -9.8));
    check!(out.mag.expect("mag").field_ut == Vec3::new(3.5, 21.0, 0.7));
    check!(out.baro == frame.baro);
    check!(out.gnss == frame.gnss);
}

/// Upside down (roll 180), a board at rest reads gravity up its own Z, which is the airframe's
/// down: level.
#[test]
fn an_upside_down_board_reads_level() {
    let at_rest = SensorFrame {
        imu: Some(ImuSample {
            gyro_radps: Vec3::zeros(),
            specific_force_mps2: Vec3::new(0.0, 0.0, 9.8),
        }),
        ..Default::default()
    };
    let mut mounted = Mounted::new(Fixed(at_rest), mount(BoardRotation::Roll180)).expect("valid");
    let imu = mounted.sample(Duration::ZERO).imu.expect("imu");
    assert_relative_eq!(imu.specific_force_mps2, Vec3::new(0.0, 0.0, -9.8));
}

/// A rotation set after the first sample is kept, but the readings turn by the first one
/// until a new `Mounted` (the next boot) starts with it.
#[test]
fn a_rotation_set_after_the_first_sample_waits_for_a_restart() {
    let frame = frame_of(0.7);
    let mut mounted = Mounted::new(Fixed(frame), MountConfig::default()).expect("default");
    check!(mounted.rotation() == None);
    let before = mounted.sample(Duration::ZERO);
    check!(mounted.rotation() == Some(BoardRotation::None));

    mounted
        .set_param("SENS_BOARD_ROT", 2.0)
        .expect("yaw 90 is a code");
    check!(mounted.param("SENS_BOARD_ROT") == Some(2.0));
    check!(mounted.config().rotation() == Some(BoardRotation::Yaw90));
    let after = mounted.sample(Duration::from_millis(4));
    check!(frame_bits(&after) == frame_bits(&before));
    check!(mounted.rotation() == Some(BoardRotation::None));

    let mut restarted = Mounted::new(Fixed(frame), *mounted.config()).expect("valid");
    let turned = restarted.sample(Duration::ZERO);
    check!(turned.imu.expect("imu").gyro_radps == Vec3::new(-0.2, 0.7, -0.3));
    check!(restarted.rotation() == Some(BoardRotation::Yaw90));
}

/// A rotation set before the first sample (the saved params, loaded at boot) is the one flown.
#[test]
fn a_rotation_set_before_the_first_sample_flies() {
    let mut mounted = Mounted::new(Fixed(frame_of(0.7)), MountConfig::default()).expect("valid");
    mounted.set_param("SENS_BOARD_ROT", 2.0).expect("a code");
    let imu = mounted.sample(Duration::ZERO).imu.expect("imu");
    check!(imu.gyro_radps == Vec3::new(-0.2, 0.7, -0.3));
}

#[test]
fn the_param_refuses_values_that_name_no_rotation() {
    let mut mounted = Mounted::new(Quiet, mount(BoardRotation::Roll180)).expect("valid");
    for value in [1.0, 2.5, 38.0, -1.0] {
        check!(
            matches!(
                mounted.set_param("SENS_BOARD_ROT", value),
                Err(ParamError::Invalid(_))
            ),
            "{value}"
        );
    }
    for value in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        check!(mounted.set_param("SENS_BOARD_ROT", value) == Err(ParamError::NotFinite));
    }
    check!(mounted.param("SENS_BOARD_ROT") == Some(8.0));
    check!(mounted.config().rotation() == Some(BoardRotation::Roll180));
    check!(mounted.params().map(|p| p.param_count()) == Some(10));
    check!(Sensors::params_mut(&mut mounted).is_some());
}

// Magnetometer calibration.

/// A frame with only a field, `field_ut` in the board's axes.
fn field_frame(field_ut: Vec3) -> SensorFrame {
    SensorFrame {
        mag: Some(MagSample { field_ut }),
        ..Default::default()
    }
}

fn calibration(hard_iron_ut: Vec3, soft_iron: Matrix3<f32>) -> MagCalibration {
    MagCalibration {
        hard_iron_ut,
        soft_iron,
    }
}

/// The field is calibrated in the board's axes, then turned into the airframe's: rotating first
/// would take each axis's hard iron off the wrong axis.
#[test]
fn calibrates_the_field_in_the_boards_axes_before_rotating() {
    let stretch = Matrix3::from_diagonal(&Vec3::new(0.5, 1.0, 2.0));
    let skew = Matrix3::new(1.0, 0.1, 0.0, 0.1, 1.0, 0.0, 0.0, 0.0, 1.0);
    let rows = [
        // (rotation, hard iron µT, soft iron, raw µT, airframe µT)
        // Offset off, then each axis scaled: (30 − 10)·0.5, (−20 + 20)·1, (10 − 5)·2.
        (
            BoardRotation::None,
            Vec3::new(10.0, -20.0, 5.0),
            stretch,
            Vec3::new(30.0, -20.0, 10.0),
            Vec3::new(10.0, 0.0, 10.0),
        ),
        // The same, then (−y, x, z): the board's forward is the airframe's right.
        (
            BoardRotation::Yaw90,
            Vec3::new(10.0, -20.0, 5.0),
            stretch,
            Vec3::new(30.0, -20.0, 10.0),
            Vec3::new(0.0, 10.0, 10.0),
        ),
        // Skewed: (10 + 0.1·20, 0.1·10 + 20, 0), then (x, −y, −z).
        (
            BoardRotation::Roll180,
            Vec3::zeros(),
            skew,
            Vec3::new(10.0, 20.0, 0.0),
            Vec3::new(12.0, -21.0, 0.0),
        ),
    ];
    for (rotation, hard_iron_ut, soft_iron, raw_ut, airframe_ut) in rows {
        let config = MountConfig {
            mag_calibration: calibration(hard_iron_ut, soft_iron),
            ..mount(rotation)
        };
        let mut mounted = Mounted::new(Fixed(field_frame(raw_ut)), config).expect("valid");
        let field_ut = mounted.sample(Duration::ZERO).mag.expect("mag").field_ut;
        assert_relative_eq!(field_ut, airframe_ut, epsilon = 1e-5);
    }
}

/// A calibration set after the first sample, unlike a rotation, flies from the next one.
#[test]
fn a_calibration_set_flies_from_the_next_sample() {
    let raw_ut = Vec3::new(21.0, -3.5, 40.0);
    let mut mounted =
        Mounted::new(Fixed(field_frame(raw_ut)), mount(BoardRotation::Yaw90)).expect("valid");
    let before = mounted.sample(Duration::ZERO).mag.expect("mag").field_ut;
    check!(before == Vec3::new(3.5, 21.0, 40.0));

    mounted.set_param("MAG_HARD_X", 11.0).expect("in range");
    mounted.set_param("MAG_SOFT_ZZ", 0.5).expect("in range");
    let after = mounted
        .sample(Duration::from_millis(4))
        .mag
        .expect("mag")
        .field_ut;
    check!(after == Vec3::new(3.5, 10.0, 20.0));
}

/// The calibration entries a param sets: one, twice, or an off-diagonal and its mirror.
type Entries = fn(&MagCalibration) -> [f32; 2];

/// Each param reads and writes its own entry; a soft-iron off-diagonal writes its mirror too,
/// so the matrix stays symmetric.
#[test]
fn each_mag_param_sets_its_entry() {
    let rows: [(&str, f32, Entries); 9] = [
        // (param, value, the entries it sets)
        ("MAG_HARD_X", -27.5, |c| [c.hard_iron_ut.x; 2]),
        ("MAG_HARD_Y", 55.0, |c| [c.hard_iron_ut.y; 2]),
        ("MAG_HARD_Z", -11.0, |c| [c.hard_iron_ut.z; 2]),
        ("MAG_SOFT_XX", 0.75, |c| [c.soft_iron[(0, 0)]; 2]),
        ("MAG_SOFT_YY", 1.25, |c| [c.soft_iron[(1, 1)]; 2]),
        ("MAG_SOFT_ZZ", 1.5, |c| [c.soft_iron[(2, 2)]; 2]),
        ("MAG_SOFT_XY", 0.125, |c| {
            [c.soft_iron[(0, 1)], c.soft_iron[(1, 0)]]
        }),
        ("MAG_SOFT_XZ", -0.0625, |c| {
            [c.soft_iron[(0, 2)], c.soft_iron[(2, 0)]]
        }),
        ("MAG_SOFT_YZ", 0.03125, |c| {
            [c.soft_iron[(1, 2)], c.soft_iron[(2, 1)]]
        }),
    ];
    for (name, value, entries) in rows {
        let mut mounted = Mounted::new(Quiet, MountConfig::default()).expect("default");
        mounted.set_param(name, value).expect(name);
        check!(mounted.param(name) == Some(value), "{name}");
        let set = mounted.config().mag_calibration;
        check!(entries(&set) == [value; 2], "{name}");
        // Nothing else moved.
        let mut expected = MountConfig::default();
        MountConfig::PARAMS
            .iter()
            .find(|param| param.name() == name)
            .expect("listed")
            .set(&mut expected, value);
        check!(*mounted.config() == expected, "{name}");
        check!(set.soft_iron == set.soft_iron.transpose(), "{name}");
    }
}

/// Each param takes the ends of its range and refuses just past them, NaN, and infinities,
/// keeping the calibration it had.
#[test]
fn the_mag_params_refuse_values_out_of_range() {
    let rows = [
        // (param, lowest, highest, just below, just above)
        ("MAG_HARD_X", -300.0, 300.0, -300.1, 300.1),
        ("MAG_HARD_Y", -300.0, 300.0, -300.1, 300.1),
        ("MAG_HARD_Z", -300.0, 300.0, -300.1, 300.1),
        ("MAG_SOFT_XX", 0.5, 2.0, 0.49, 2.01),
        ("MAG_SOFT_YY", 0.5, 2.0, 0.49, 2.01),
        ("MAG_SOFT_ZZ", 0.5, 2.0, 0.49, 2.01),
        ("MAG_SOFT_XY", -0.2, 0.2, -0.21, 0.21),
        ("MAG_SOFT_XZ", -0.2, 0.2, -0.21, 0.21),
        ("MAG_SOFT_YZ", -0.2, 0.2, -0.21, 0.21),
    ];
    for (name, lowest, highest, below, above) in rows {
        let mut mounted = Mounted::new(Quiet, MountConfig::default()).expect("default");
        for value in [lowest, highest] {
            check!(mounted.set_param(name, value).is_ok(), "{name} {value}");
        }
        let kept = *mounted.config();
        for value in [below, above] {
            check!(
                matches!(mounted.set_param(name, value), Err(ParamError::Invalid(_))),
                "{name} {value}"
            );
        }
        for value in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            check!(
                mounted.set_param(name, value) == Err(ParamError::NotFinite),
                "{name} {value}"
            );
        }
        check!(*mounted.config() == kept, "{name}");
    }
}

/// Every value in range is valid beside every other, so a fit's nine writes are each accepted
/// in any order: the most skewed fit in range, written forward and back from the identity.
#[test]
fn a_fit_in_range_is_accepted_in_any_write_order() {
    let corners = [
        // (hard iron, diagonal, off-diagonal)
        (300.0, 0.5, 0.2),
        (-300.0, 0.5, -0.2),
        (-300.0, 2.0, 0.2),
    ];
    for (hard_ut, diagonal, off_diagonal) in corners {
        let fit = [
            ("MAG_HARD_X", hard_ut),
            ("MAG_HARD_Y", -hard_ut),
            ("MAG_HARD_Z", hard_ut),
            ("MAG_SOFT_XX", diagonal),
            ("MAG_SOFT_YY", diagonal),
            ("MAG_SOFT_ZZ", diagonal),
            ("MAG_SOFT_XY", off_diagonal),
            ("MAG_SOFT_XZ", -off_diagonal),
            ("MAG_SOFT_YZ", off_diagonal),
        ];
        let forward: Vec<_> = fit.iter().collect();
        let back: Vec<_> = fit.iter().rev().collect();
        for order in [forward, back] {
            let mut mounted = Mounted::new(Quiet, MountConfig::default()).expect("default");
            for &&(name, value) in &order {
                check!(mounted.set_param(name, value).is_ok(), "{name} {value}");
            }
            for &(name, value) in &fit {
                check!(mounted.param(name) == Some(value), "{name}");
            }
        }
    }
}

/// A calibration out of range fails the config, in its own section, and a `Mounted` built with
/// it.
#[test]
fn an_invalid_calibration_fails_the_config() {
    let config = MountConfig {
        mag_calibration: calibration(Vec3::new(0.0, 0.0, 301.0), Matrix3::identity()),
        ..MountConfig::default()
    };
    let error = config.validate().expect_err("out of range");
    check!(error.section == Some("mag_calibration"));
    check!(error.field == "hard_iron_ut");
    check!(Mounted::new(Quiet, config).is_err());
    // A rotation that names none is reported first.
    let both = MountConfig {
        board_rotation: 1.0,
        ..config
    };
    check!(both.validate().expect_err("no rotation").field == "board_rotation");
}

/// The vehicle a board builds: its sensors mounted, fused, beside an actuator.
type BoardVehicle = ComposedVehicle<Fused<Mounted<Quiet>, ComplementaryFilter>, NullVehicle>;

/// The flight loop a board builds.
fn board_loop()
-> FlightLoop<ConstantCommander, BoardVehicle, CopterGuidance, CopterStabilizer, TableMixer<4>, ()>
{
    let sensors = Mounted::new(Quiet, MountConfig::default()).expect("default");
    loop_on(ComposedVehicle::new(
        Fused::new(sensors, ComplementaryFilter::default()),
        NullVehicle::new(),
    ))
}

fn loop_on<V: crate::Vehicle>(
    vehicle: V,
) -> FlightLoop<ConstantCommander, V, CopterGuidance, CopterStabilizer, TableMixer<4>, ()> {
    FlightLoop::new(
        ConstantCommander::new(Command::default()),
        vehicle,
        CopterGuidance::new(CopterGuidanceConfig::default()),
        CopterStabilizer::new(CopterStabilizerConfig::default()),
        TableMixer::quad_x(),
        (),
    )
}

/// A board gains exactly its ten params, last (the rotation, then the magnetometer's
/// calibration); a simulator's loop, on the truth or on synthesized readings, gains none.
#[test]
fn only_a_mounted_board_serves_the_board_rotation() {
    let own = loop_on(NullVehicle::new()).param_count();
    let sensed = Sensed::new(
        NullVehicle::new(),
        SensorModel::default(),
        ComplementaryFilter::default(),
        FlyOn::Estimate,
    );
    check!(loop_on(sensed).param_count() == own);
    check!(loop_on(NullVehicle::new()).param("SENS_BOARD_ROT") == None);

    let mut board = board_loop();
    check!(board.param_count() == own + 10);
    check!(board.param_name(own) == Some("SENS_BOARD_ROT"));
    check!(board.param_name(own + 1) == Some("MAG_HARD_X"));
    check!(board.param_name(own + 9) == Some("MAG_SOFT_YZ"));
    check!(loop_on(NullVehicle::new()).param("MAG_HARD_X") == None);
    board.set_param("SENS_BOARD_ROT", 24.0).expect("pitch 90");
    let mounted = board.vehicle().source().sensors();
    check!(mounted.config().rotation() == Some(BoardRotation::Pitch90));
    let _inner: &Quiet = mounted.sensors();
    check!(board.set_param("SENS_BOARD_ROT", 3.0).is_err());
    check!(StateSource::params(board.vehicle()).is_some());
}

/// A commander whose arm switch a test flips between ticks.
struct ArmSwitch {
    arm: bool,
}

impl crate::Commander for ArmSwitch {
    fn next_command(&mut self, _dt: f32, _state: &crate::VehicleState) -> Command {
        let input = crate::ControlInput::Attitude(Default::default());
        if self.arm {
            Command::armed(input)
        } else {
            Command::disarmed(input)
        }
    }
}

/// A board's flight loop with an arm switch.
fn switched_board_loop()
-> FlightLoop<ArmSwitch, BoardVehicle, CopterGuidance, CopterStabilizer, TableMixer<4>, ()> {
    let sensors = Mounted::new(Quiet, MountConfig::default()).expect("default");
    FlightLoop::new(
        ArmSwitch { arm: true },
        ComposedVehicle::new(
            Fused::new(sensors, ComplementaryFilter::default()),
            NullVehicle::new(),
        ),
        CopterGuidance::new(CopterGuidanceConfig::default()),
        CopterStabilizer::new(CopterStabilizerConfig::default()),
        TableMixer::quad_x(),
        (),
    )
}

/// Armed, the flight loop refuses every `MAG_` write and keeps the calibration, while other
/// params (a gain, the latched rotation) still take theirs; once a tick has flown disarmed, the
/// same write lands.
#[test]
fn the_flight_loop_refuses_a_calibration_while_armed() {
    let mut board = switched_board_loop();
    board.prime();
    board.step(Duration::from_millis(4));
    check!(board.armed());
    let names: Vec<&str> = MountConfig::PARAMS
        .iter()
        .map(|param| param.name())
        .filter(|name| name.starts_with("MAG_"))
        .collect();
    check!(names.len() == 9);
    for &name in &names {
        let before = board.param(name);
        check!(
            board.set_param(name, 0.1) == Err(ParamError::Armed),
            "{name}"
        );
        check!(board.param(name) == before, "{name}");
        let index = board.param_index(name).expect("served");
        check!(board.requires_disarmed(index), "{name}");
    }
    check!(
        board.vehicle().source().sensors().config().mag_calibration == MagCalibration::default()
    );
    check!(board.set_param("SENS_BOARD_ROT", 2.0).is_ok());
    check!(board.set_param("STAB_RATE_RLL_P", 0.2).is_ok());
    let gain = board.param_index("STAB_RATE_RLL_P").expect("served");
    check!(!board.requires_disarmed(gain));
    check!(!board.requires_disarmed(board.param_count()));

    board.commander_mut().arm = false;
    board.step(Duration::from_millis(4));
    check!(!board.armed());
    check!(board.set_param("MAG_HARD_X", 12.5).is_ok());
    check!(board.set_param("MAG_SOFT_XY", 0.1).is_ok());
    let calibration = board.vehicle().source().sensors().config().mag_calibration;
    check!(calibration.hard_iron_ut.x == 12.5);
    check!(calibration.soft_iron[(1, 0)] == 0.1);
}

/// Before the first tick (the saved params loading at boot), the loop reads disarmed: a saved
/// calibration loads.
#[test]
fn a_saved_calibration_loads_before_the_first_tick() {
    let mut board = switched_board_loop();
    check!(!board.armed());
    check!(board.set_param("MAG_HARD_Y", -55.0).is_ok());
    check!(board.param("MAG_HARD_Y") == Some(-55.0));
}
