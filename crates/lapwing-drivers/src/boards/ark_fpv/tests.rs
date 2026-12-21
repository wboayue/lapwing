use core::time::Duration;
use std::vec::Vec;

use approx::assert_relative_eq;
use assert2::check;
use lapwing::estimation::mount::Mounted;
use lapwing::estimation::{MagSample, SensorFrame, Sensors};
use lapwing::params::Params;

use super::*;

/// The fit as `firmware/ark-fpv/src/mag.rs` compiled it in before it became params.
const FIRMWARE_FIT: MagCalibration = MagCalibration {
    hard_iron_ut: Vec3::new(-27.365, -55.823, -11.705),
    soft_iron: Matrix3::new(
        0.99701, 0.04216, 0.00001, //
        0.04216, 0.98261, 0.04486, //
        0.00001, 0.04486, 1.02466,
    ),
};

/// Sensors that report one field, in the board's axes, every tick.
struct Field(Vec3);

impl Sensors for Field {
    fn sample(&mut self, _dt: Duration) -> SensorFrame {
        SensorFrame {
            mag: Some(MagSample { field_ut: self.0 }),
            ..Default::default()
        }
    }
}

/// The field the board flies from a raw reading in the driver's axes: mounted onto the board,
/// then calibrated and turned into the airframe by its default mount config.
fn flown_ut(raw_ut: Vec3) -> Vec3 {
    let mut mounted = Mounted::new(Field(MAG_MOUNT.to_body(&raw_ut)), mount_config())
        .expect("the default mount config is valid");
    mounted.sample(Duration::ZERO).mag.expect("mag").field_ut
}

/// Readings over the bench's sphere (about 45 µT about the hard iron) and past it.
fn readings() -> Vec<Vec3> {
    let mut readings = Vec::new();
    for i in 0..64 {
        let z = 1.0 - 2.0 * (i as f32 + 0.5) / 64.0;
        let angle = i as f32 * 2.399_963;
        let r = libm::sqrtf(1.0 - z * z);
        let direction = Vec3::new(r * libm::cosf(angle), r * libm::sinf(angle), z);
        readings.push(FIRMWARE_FIT.hard_iron_ut + direction * 45.0);
    }
    readings.extend([
        Vec3::zeros(),
        Vec3::new(-0.0, 0.0, -0.0),
        Vec3::new(4900.0, -4900.0, 4900.0),
        Vec3::new(0.15, -0.15, 0.0),
    ]);
    readings
}

#[test]
fn the_default_fit_is_the_bench_fit() {
    check!(MAG_CALIBRATION == FIRMWARE_FIT);
    check!(MAG_CALIBRATION.hard_iron_ut == Vec3::new(-27.365, -55.823, -11.705));
    check!(MAG_CALIBRATION.soft_iron.row(0).transpose() == Vec3::new(0.99701, 0.04216, 0.00001));
    check!(MAG_CALIBRATION.soft_iron.row(1).transpose() == Vec3::new(0.04216, 0.98261, 0.04486));
    check!(MAG_CALIBRATION.soft_iron.row(2).transpose() == Vec3::new(0.00001, 0.04486, 1.02466));
    check!(MAG_MOUNT == AxisMap::IDENTITY);
    check!(mount_config().validate().is_ok());
}

/// The board flies the default fit bit for bit as the firmware did when the fit was compiled in:
/// calibrated in the mag task, then mounted, then turned by the default rotation.
#[test]
fn the_default_flies_the_compiled_in_fit_bit_for_bit() {
    for raw_ut in readings() {
        let compiled_ut = MAG_MOUNT.to_body(&FIRMWARE_FIT.apply(&raw_ut));
        let bits = |v: Vec3| v.map(f32::to_bits);
        check!(bits(flown_ut(raw_ut)) == bits(compiled_ut), "{raw_ut:?}");
    }
}

/// The fit's corrections, worked by hand: the hard iron alone reads zero, and 10 µT more along
/// each axis reads that axis's soft-iron column times 10.
#[test]
fn the_default_fit_corrects_the_bench_field() {
    let hard_iron_ut = Vec3::new(-27.365, -55.823, -11.705);
    let rows = [
        // (raw µT, corrected µT)
        (hard_iron_ut, Vec3::zeros()),
        (
            hard_iron_ut + Vec3::new(10.0, 0.0, 0.0),
            Vec3::new(9.9701, 0.4216, 0.0001),
        ),
        (
            hard_iron_ut + Vec3::new(0.0, 10.0, 0.0),
            Vec3::new(0.4216, 9.8261, 0.4486),
        ),
        (
            hard_iron_ut + Vec3::new(0.0, 0.0, 10.0),
            Vec3::new(0.0001, 0.4486, 10.2466),
        ),
        // 20 µT north (X+) and 40 µT down (Z+) on the hard iron: a field like the bench's (#132).
        (
            Vec3::new(-7.365, -55.823, 28.295),
            Vec3::new(19.9406, 2.6376, 40.9866),
        ),
    ];
    for (raw_ut, corrected_ut) in rows {
        assert_relative_eq!(flown_ut(raw_ut), corrected_ut, epsilon = 1e-3);
    }
}

/// The params report the fit, so a ground station shows it and the board keeps only a fit
/// that differs from it.
#[test]
fn the_params_report_the_default_fit() {
    let mounted = Mounted::new(Field(Vec3::zeros()), mount_config()).expect("valid");
    let rows = [
        ("MAG_HARD_X", -27.365),
        ("MAG_HARD_Y", -55.823),
        ("MAG_HARD_Z", -11.705),
        ("MAG_SOFT_XX", 0.99701),
        ("MAG_SOFT_YY", 0.98261),
        ("MAG_SOFT_ZZ", 1.02466),
        ("MAG_SOFT_XY", 0.04216),
        ("MAG_SOFT_XZ", 0.00001),
        ("MAG_SOFT_YZ", 0.04486),
    ];
    for (name, value) in rows {
        check!(mounted.param(name) == Some(value), "{name}");
    }
    check!(mounted.param("SENS_BOARD_ROT") == Some(0.0));
}
