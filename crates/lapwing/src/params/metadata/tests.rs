use assert2::check;

use super::*;
use crate::Command;
use crate::commanders::{
    CrashCheckConfig, CrashDisarm, FailsafeCommander, FailsafeConfig, HoldCommander,
    LiftoffGuardConfig,
};
use crate::estimation::mount::{MountConfig, Mounted};
use crate::estimation::{SensorFrame, Sensors};
use crate::guidance::copter::{CopterGuidance, CopterGuidanceConfig};
use crate::guidance::plane::{PlaneGuidance, PlaneGuidanceConfig};
use crate::guidance::vtol::{
    ForwardThrust, ForwardThrustConfig, GroundCheck, GroundCheckConfig, LandReturn,
    LandReturnConfig, LiftTransition, LiftTransitionConfig, OffNoseSpeed, OffNoseSpeedConfig,
    Transition, TransitionConfig,
};
use crate::params::Params;
use crate::stabilizers::copter::{CopterStabilizer, CopterStabilizerConfig};
use crate::stabilizers::plane::{PlaneStabilizer, PlaneStabilizerConfig};
use crate::stabilizers::vtol::{YawFade, YawFadeConfig};
use crate::testing::ConstantCommander;

/// Names in `T::METADATA`, then in `T::PARAMS`.
fn names<T: ParamMetadata>() -> (Vec<&'static str>, Vec<&'static str>) {
    (
        T::METADATA.iter().map(ParamMeta::name).collect(),
        T::PARAMS.iter().map(|p| p.name()).collect(),
    )
}

#[test]
fn describes_every_param_in_table_order() {
    // (table, (metadata names, param names), metadata). Every `ParamMetadata` impl gets a row
    // here and in `ranges_match_what_validation_accepts`.
    let cases: [(&str, _, &[ParamMeta]); 15] = [
        (
            "stabilizer",
            names::<CopterStabilizerConfig>(),
            CopterStabilizerConfig::METADATA,
        ),
        (
            "guidance",
            names::<CopterGuidanceConfig>(),
            CopterGuidanceConfig::METADATA,
        ),
        (
            "yaw fade",
            names::<YawFadeConfig>(),
            YawFadeConfig::METADATA,
        ),
        (
            "plane stabilizer",
            names::<PlaneStabilizerConfig>(),
            PlaneStabilizerConfig::METADATA,
        ),
        (
            "plane guidance",
            names::<PlaneGuidanceConfig>(),
            PlaneGuidanceConfig::METADATA,
        ),
        (
            "transition",
            names::<TransitionConfig>(),
            TransitionConfig::METADATA,
        ),
        (
            "lift transition",
            names::<LiftTransitionConfig>(),
            LiftTransitionConfig::METADATA,
        ),
        (
            "forward thrust",
            names::<ForwardThrustConfig>(),
            ForwardThrustConfig::METADATA,
        ),
        (
            "off-nose speed",
            names::<OffNoseSpeedConfig>(),
            OffNoseSpeedConfig::METADATA,
        ),
        (
            "land return",
            names::<LandReturnConfig>(),
            LandReturnConfig::METADATA,
        ),
        (
            "ground check",
            names::<GroundCheckConfig>(),
            GroundCheckConfig::METADATA,
        ),
        (
            "failsafe",
            names::<FailsafeConfig>(),
            FailsafeConfig::METADATA,
        ),
        ("mount", names::<MountConfig>(), MountConfig::METADATA),
        (
            "crash check",
            names::<CrashCheckConfig>(),
            CrashCheckConfig::METADATA,
        ),
        (
            "liftoff guard",
            names::<LiftoffGuardConfig>(),
            LiftoffGuardConfig::METADATA,
        ),
    ];
    for (table, (described, params), metadata) in cases {
        check!(described == params, "{table}");
        for meta in metadata {
            check!(!meta.description().is_empty(), "{}", meta.name());
            check!(!meta.category().is_empty(), "{}", meta.name());
            check!(!meta.group().is_empty(), "{}", meta.name());
        }
    }
}

/// A step just past a bound at `value`: small, but well clear of `f32` and degree-conversion
/// rounding.
fn step(value: f32) -> f32 {
    (value.abs() * 1e-3).max(1e-3)
}

/// Far beyond any physical setting, to show a side really is unbounded.
const FAR: f32 = 1e6;

/// Checks each param's range against what `fresh()`'s `set_param` (that is, `validate`)
/// accepts, from a fresh component per write: a bound is accepted when inclusive and rejected
/// when not, just past it is rejected, just inside it is accepted, and an unbounded side
/// accepts [`FAR`].
fn check_ranges<P: Params>(metadata: &[ParamMeta], fresh: impl Fn() -> P) {
    let accepts = |name: &str, value: f32| fresh().set_param(name, value).is_ok();
    for meta in metadata {
        let name = meta.name();
        if !meta.values().is_empty() {
            check_values(meta, accepts);
            continue;
        }
        match meta.min() {
            Some(min) => {
                let v = min.value();
                check!(accepts(name, v) == min.inclusive(), "{name} at min {v}");
                check!(!accepts(name, v - step(v)), "{name} below min {v}");
                check!(accepts(name, v + step(v)), "{name} just above min {v}");
            }
            None => {
                check!(accepts(name, -FAR), "{name} unbounded below");
            }
        }
        match meta.max() {
            Some(max) => {
                let v = max.value();
                check!(accepts(name, v) == max.inclusive(), "{name} at max {v}");
                check!(!accepts(name, v + step(v)), "{name} above max {v}");
                check!(accepts(name, v - step(v)), "{name} just below max {v}");
            }
            None => {
                check!(accepts(name, FAR), "{name} unbounded above");
            }
        }
    }
}

/// Checks a param valid only at listed values: each listed value is accepted, and every other
/// whole number from two below the lowest to two above the highest, and each listed value plus
/// a half, is rejected.
fn check_values(meta: &ParamMeta, accepts: impl Fn(&str, f32) -> bool) {
    let name = meta.name();
    let listed: Vec<f32> = meta.values().iter().map(|&(value, _)| value).collect();
    let lowest = listed.iter().copied().fold(f32::INFINITY, f32::min);
    let highest = listed.iter().copied().fold(f32::NEG_INFINITY, f32::max);
    let mut whole = lowest - 2.0;
    while whole <= highest + 2.0 {
        check!(
            accepts(name, whole) == listed.contains(&whole),
            "{name} at {whole}"
        );
        whole += 1.0;
    }
    for value in &listed {
        check!(!accepts(name, value + 0.5), "{name} at {value} + 0.5");
    }
    for (_, label) in meta.values() {
        check!(!label.is_empty(), "{name}");
    }
}

#[test]
fn ranges_match_what_validation_accepts() {
    // The righting angle must be at least the tilt the angle caps combine to
    // (`AttitudeControllerConfig::validate`'s own rows): with no caps and the righting angle at
    // π, neither bounds the other, so each param's own range shows.
    check_ranges(CopterStabilizerConfig::METADATA, || {
        let mut config = CopterStabilizerConfig::default();
        config.attitude.max_angles_rad = crate::Vec2::zeros();
        config.attitude.righting_error_rad = core::f32::consts::PI;
        CopterStabilizer::new(config)
    });
    check_ranges(CopterGuidanceConfig::METADATA, || {
        CopterGuidance::new(CopterGuidanceConfig::default())
    });
    check_ranges(PlaneStabilizerConfig::METADATA, || {
        PlaneStabilizer::new(PlaneStabilizerConfig::default())
    });
    check_ranges(YawFadeConfig::METADATA, || {
        YawFade::new(YawFadeConfig::default())
    });
    check_ranges(PlaneGuidanceConfig::METADATA, || {
        PlaneGuidance::new(PlaneGuidanceConfig::default())
    });
    check_ranges(TransitionConfig::METADATA, || {
        Transition::new(TransitionConfig::default())
    });
    check_ranges(LiftTransitionConfig::METADATA, || {
        LiftTransition::new(LiftTransitionConfig::default())
    });
    check_ranges(ForwardThrustConfig::METADATA, || {
        ForwardThrust::new(ForwardThrustConfig::default())
    });
    check_ranges(OffNoseSpeedConfig::METADATA, || {
        OffNoseSpeed::new(OffNoseSpeedConfig::default())
    });
    check_ranges(LandReturnConfig::METADATA, || {
        LandReturn::new(LandReturnConfig::default())
    });
    check_ranges(GroundCheckConfig::METADATA, || {
        GroundCheck::new(GroundCheckConfig::default())
    });
    check_ranges(MountConfig::METADATA, || {
        Mounted::new(Quiet, MountConfig::default()).expect("default")
    });
    let crash_disarm = || {
        CrashDisarm::new(
            ConstantCommander::new(Command::default()),
            CrashCheckConfig::default(),
        )
        .expect("valid")
    };
    check_ranges(CrashCheckConfig::METADATA, crash_disarm);
    check_ranges(LiftoffGuardConfig::METADATA, crash_disarm);
    check_ranges(FailsafeConfig::METADATA, || {
        FailsafeCommander::new(
            ConstantCommander::new(Command::default()),
            HoldCommander::default(),
            FailsafeConfig::default(),
        )
        .expect("valid")
    });
}

/// Sensors with nothing to report, to mount.
struct Quiet;

impl Sensors for Quiet {
    fn sample(&mut self, _dt: core::time::Duration) -> SensorFrame {
        SensorFrame::default()
    }
}

/// The board rotation lists its rotations for a ground station, and needs a reboot; a ranged
/// param, such as the magnetometer calibration's, lists none and flies at once.
#[test]
fn the_board_rotation_lists_its_values_and_needs_a_reboot() {
    let [rotation, calibration @ ..] = MountConfig::METADATA else {
        panic!("the rotation first")
    };
    check!(calibration.len() == 9);
    for meta in calibration {
        check!(!meta.is_reboot_required(), "{}", meta.name());
        check!(meta.values().is_empty(), "{}", meta.name());
        check!(
            meta.min().is_some() && meta.max().is_some(),
            "{}",
            meta.name()
        );
    }
    check!(rotation.values().len() == 26);
    check!(rotation.values()[1] == (2.0, "Yaw 90°"));
    check!(rotation.is_reboot_required());
    check!(rotation.min().is_none() && rotation.max().is_none());
    let gain = &CopterStabilizerConfig::METADATA[0];
    check!(gain.values().is_empty());
    check!(!gain.is_reboot_required());

    // Built at run time, not in a const.
    let built = ParamMeta::in_group("Sensors", "Mounting")
        .param("TEST_MODE", "a mode")
        .with_values(&[(0.0, "Off"), (1.0, "On")])
        .reboot_required();
    check!(built.values() == &[(0.0, "Off"), (1.0, "On")]);
    check!(built.is_reboot_required());
    check!(built.min().is_none());
}
