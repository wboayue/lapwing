//! [`LiftoffGuardConfig`]'s params; the names and units are tabled in [`crate::params`].

use super::LiftoffGuardConfig;
use crate::params::{Param, ParamTable, param};

impl ParamTable for LiftoffGuardConfig {
    const PARAMS: &'static [Param<Self>] = &[
        // Switches the guard on (1) or off (0).
        param!(switch "FS_TKO_CHECK", enabled),
        param!(deg "FS_TKO_ANGLE", max_tilt_error_rad),
        param!(deg "FS_TKO_LEAN", min_lean_rad),
        param!("FS_TKO_TIME", trigger_s),
        param!("FS_TKO_ALT", max_height_m),
    ];
}

#[cfg(feature = "param-metadata")]
mod metadata {
    use super::LiftoffGuardConfig;
    use crate::params::metadata::{ParamMeta, ParamMetadata};

    const LIFTOFF: ParamMeta = ParamMeta::in_group("Failsafe", "Liftoff guard");

    impl ParamMetadata for LiftoffGuardConfig {
        const METADATA: &'static [ParamMeta] = &[
            LIFTOFF
                .param(
                    "FS_TKO_CHECK",
                    "Disarm a copter that tips over while lifting off",
                )
                .with_values(&[(0.0, "Off"), (1.0, "On")]),
            LIFTOFF
                .param(
                    "FS_TKO_ANGLE",
                    "Tilt error from the attitude setpoint that counts as tipping",
                )
                .with_units("deg")
                .at_least(0.0)
                .at_most(180.0),
            LIFTOFF
                .param("FS_TKO_LEAN", "Lean from level that counts as tipping")
                .with_units("deg")
                .at_least(0.0)
                .at_most(180.0),
            LIFTOFF
                .param("FS_TKO_TIME", "Time it must keep tipping before it disarms")
                .with_units("s")
                .above(0.0),
            LIFTOFF
                .param(
                    "FS_TKO_ALT",
                    "Height above the liftoff point past which the guard ends until the next arming",
                )
                .with_units("m")
                .above(0.0),
        ];
    }
}
