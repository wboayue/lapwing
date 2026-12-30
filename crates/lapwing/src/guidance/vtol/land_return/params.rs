//! [`LandReturnConfig`]'s params; the names and units are tabled in [`crate::params`].

use super::LandReturnConfig;
use crate::params::{Param, ParamTable, param};

impl ParamTable for LandReturnConfig {
    const PARAMS: &'static [Param<Self>] = &[
        param!("LANDRET_SPD", speed_mps),
        param!("LANDRET_TIME", margin_s),
    ];
}

#[cfg(feature = "param-metadata")]
mod metadata {
    use super::LandReturnConfig;
    use crate::params::metadata::{ParamMeta, ParamMetadata};

    const LAND_RETURN: ParamMeta = ParamMeta::in_group("Guidance", "Land return");

    impl ParamMetadata for LandReturnConfig {
        const METADATA: &'static [ParamMeta] = &[
            LAND_RETURN
                .param(
                    "LANDRET_SPD",
                    "Fastest a land started far from its point flies back to it",
                )
                .with_units("m/s")
                .at_least(1.0),
            LAND_RETURN
                .param(
                    "LANDRET_TIME",
                    "Time to fly back on top of twice the way at LANDRET_SPD, then land short",
                )
                .with_units("s")
                .at_least(0.0),
        ];
    }
}
