//! [`YawFadeConfig`]'s params; the names and units are tabled in [`crate::params`].

use super::YawFadeConfig;
use crate::params::{Param, ParamTable, param};

impl ParamTable for YawFadeConfig {
    const PARAMS: &'static [Param<Self>] = &[
        param!("STAB_FADE_ASPD", start_mps),
        param!("STAB_FADE_MIN", floor),
    ];
}

#[cfg(feature = "param-metadata")]
mod metadata {
    use super::YawFadeConfig;
    use crate::params::metadata::{ParamMeta, ParamMetadata};

    const YAW_FADE: ParamMeta = ParamMeta::in_group("Stabilizer", "Yaw fade");

    impl ParamMetadata for YawFadeConfig {
        const METADATA: &'static [ParamMeta] = &[
            YAW_FADE
                .param(
                    "STAB_FADE_ASPD",
                    "Airspeed up to which hover yaw rate gains fly in full",
                )
                .with_units("m/s")
                .above(0.0),
            YAW_FADE
                .param(
                    "STAB_FADE_MIN",
                    "Smallest share of hover yaw rate gains, and without airspeed (1: no fade)",
                )
                .above(0.0)
                .at_most(1.0),
        ];
    }
}
