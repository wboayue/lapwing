//! [`CrashCheckConfig`]'s params; the names and units are tabled in [`crate::params`].

use super::CrashCheckConfig;
use crate::params::{Param, ParamTable, param};

impl ParamTable for CrashCheckConfig {
    const PARAMS: &'static [Param<Self>] = &[
        // Switches the check on (1) or off (0), ArduCopter's name.
        param!(switch "FS_CRASH_CHECK", enabled),
        param!(deg "FS_CRASH_ANGLE", max_tilt_error_rad),
        param!(deg "FS_CRASH_LEAN", min_lean_rad),
        param!("FS_CRASH_ACCEL", max_accel_mps2),
        param!("FS_CRASH_FILT", accel_filter_s),
        param!("FS_CRASH_SPD", max_speed_mps),
        param!("FS_CRASH_TIME", trigger_s),
        param!("FS_CRASH_QUIET", rearm_quiet_s),
        param!(deg "FS_ARM_LEAN", max_arm_lean_rad),
    ];
}

#[cfg(feature = "param-metadata")]
mod metadata {
    use super::CrashCheckConfig;
    use crate::params::metadata::{ParamMeta, ParamMetadata};

    const CRASH: ParamMeta = ParamMeta::in_group("Failsafe", "Crash check");

    impl ParamMetadata for CrashCheckConfig {
        const METADATA: &'static [ParamMeta] = &[
            CRASH
                .param(
                    "FS_CRASH_CHECK",
                    "Disarm a copter that stays far off its attitude, leaning and still",
                )
                .with_values(&[(0.0, "Off"), (1.0, "On")]),
            CRASH
                .param(
                    "FS_CRASH_ANGLE",
                    "Tilt error from the attitude setpoint that counts toward a crash",
                )
                .with_units("deg")
                .at_least(0.0)
                .at_most(180.0),
            CRASH
                .param(
                    "FS_CRASH_LEAN",
                    "Lean from level that counts toward a crash",
                )
                .with_units("deg")
                .at_least(0.0)
                .at_most(180.0),
            CRASH
                .param(
                    "FS_CRASH_ACCEL",
                    "Filtered acceleration below which a crashed copter counts as still",
                )
                .with_units("m/s/s")
                .above(0.0),
            CRASH
                .param("FS_CRASH_FILT", "Time constant of the acceleration filter")
                .with_units("s")
                .above(0.0),
            CRASH
                .param(
                    "FS_CRASH_SPD",
                    "Speed below which a crashed copter counts as still",
                )
                .with_units("m/s")
                .above(0.0),
            CRASH
                .param(
                    "FS_CRASH_TIME",
                    "Time every crash condition must hold before it disarms",
                )
                .with_units("s")
                .above(0.0),
            CRASH
                .param(
                    "FS_CRASH_QUIET",
                    "Time without an arm request after a crash disarm before one arms again",
                )
                .with_units("s")
                .at_least(0.0),
            CRASH
                .param(
                    "FS_ARM_LEAN",
                    "Lean from level past which an arm is refused",
                )
                .with_units("deg")
                .at_least(0.0)
                .at_most(180.0),
        ];
    }
}
