//! [`GroundCheckConfig`]'s params; the names and units are tabled in [`crate::params`].

use super::GroundCheckConfig;
use crate::params::{Param, ParamTable, param};

impl ParamTable for GroundCheckConfig {
    const PARAMS: &'static [Param<Self>] = &[
        param!("GNDCHK_PUSH", push_share),
        param!("GNDCHK_PUSH_S", push_s),
        param!("GNDCHK_LOST_S", lost_push_s),
        param!("GNDCHK_STILL_S", still_s),
        param!("GNDCHK_RESP", max_response),
    ];
}

#[cfg(feature = "param-metadata")]
mod metadata {
    use super::GroundCheckConfig;
    use crate::params::metadata::{ParamMeta, ParamMetadata};

    const GROUND_CHECK: ParamMeta = ParamMeta::in_group("Guidance", "Ground check");

    impl ParamMetadata for GroundCheckConfig {
        const METADATA: &'static [ParamMeta] = &[
            GROUND_CHECK
                .param(
                    "GNDCHK_PUSH",
                    "Thrust a landed vehicle pushes up with to tell the ground, share of hover",
                )
                .above(0.0)
                .below(1.0),
            GROUND_CHECK
                .param("GNDCHK_PUSH_S", "How long each push lasts")
                .with_units("s")
                .above(0.0),
            GROUND_CHECK
                .param(
                    "GNDCHK_LOST_S",
                    "How long each push lasts with the speed across unknown",
                )
                .with_units("s")
                .above(0.0),
            GROUND_CHECK
                .param("GNDCHK_STILL_S", "How long it is still before each push")
                .with_units("s")
                .above(0.0),
            GROUND_CHECK
                .param(
                    "GNDCHK_RESP",
                    "Most a push may move it on the ground, share of its climb when free",
                )
                .above(0.0)
                .below(1.0),
        ];
    }
}
