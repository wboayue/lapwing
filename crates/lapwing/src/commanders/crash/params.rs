//! [`CrashCheckConfig`]'s params; the names and units are tabled in [`crate::params`].

use super::CrashCheckConfig;
use crate::controllers::{InvalidConfig, check};
use crate::params::{Param, ParamTable, param};

/// The param switching the check on (1) or off (0), ArduCopter's name.
const SWITCH: &str = "FS_CRASH_CHECK";

impl ParamTable for CrashCheckConfig {
    const PARAMS: &'static [Param<Self>] = &[
        Param::new(
            SWITCH,
            |c| if c.enabled { 1.0 } else { 0.0 },
            |c, v| c.enabled = v != 0.0,
        ),
        param!(deg "FS_CRASH_ANGLE", max_tilt_error_rad),
        param!(deg "FS_CRASH_LEAN", min_lean_rad),
        param!("FS_CRASH_ACCEL", max_accel_mps2),
        param!("FS_CRASH_FILT", accel_filter_s),
        param!("FS_CRASH_SPD", max_speed_mps),
        param!("FS_CRASH_TIME", trigger_s),
        param!("FS_CRASH_QUIET", rearm_quiet_s),
    ];
}

/// `Ok` unless `name` is the switch and `value` isn't 0 or 1: a bool field can't store any
/// other value as given, which the params contract requires.
pub(super) fn check_switch(name: &str, value: f32) -> Result<(), InvalidConfig> {
    if name != SWITCH {
        return Ok(());
    }
    check("enabled", value == 0.0 || value == 1.0, "0 or 1")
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
        ];
    }
}
