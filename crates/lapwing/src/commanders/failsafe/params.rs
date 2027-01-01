//! [`FailsafeConfig`]'s params; the names and units are tabled in [`crate::params`].

use super::FailsafeConfig;
use crate::params::{Param, ParamTable, param};

impl ParamTable for FailsafeConfig {
    const PARAMS: &'static [Param<Self>] = &[
        param!("FS_TIMEOUT", timeout_s),
        param!("FS_RATE_TIMEOUT", rate_stream_timeout_s),
        param!("FS_RECOVER", recover_after_s),
        param!("FS_STICK_DELTA", takeover_stick_delta),
        param!("FS_TD_SPD", touchdown.stopped_mps),
        param!("FS_TD_HOLD", touchdown.hold_s),
        param!("FS_REARM_QUIET", rearm_quiet_s),
        param!("FS_LAND_AFTER", land_after_s),
        param!("FS_GND_DISARM", ground_disarm_after_s),
    ];
}

#[cfg(feature = "param-metadata")]
mod metadata {
    use super::FailsafeConfig;
    use crate::commanders::touchdown::DESCENDING_MPS;
    use crate::params::metadata::{ParamMeta, ParamMetadata};

    const LINK: ParamMeta = ParamMeta::in_group("Failsafe", "Link loss");
    const TOUCHDOWN: ParamMeta = ParamMeta::in_group("Failsafe", "Touchdown");

    impl ParamMetadata for FailsafeConfig {
        const METADATA: &'static [ParamMeta] = &[
            LINK.param(
                "FS_TIMEOUT",
                "Time without a link message before the hold flies",
            )
            .with_units("s")
            .above(0.0),
            LINK.param(
                "FS_RATE_TIMEOUT",
                "FS_TIMEOUT for a body-rate stream, which keeps turning until the hold flies",
            )
            .with_units("s")
            .above(0.0),
            LINK.param(
                "FS_RECOVER",
                "Time the link must be heard without a break before it flies again",
            )
            .with_units("s")
            .at_least(0.0),
            LINK.param(
                "FS_STICK_DELTA",
                "Stick travel before sticks take an armed vehicle back from the hold",
            )
            .above(0.0),
            TOUCHDOWN
                .param(
                    "FS_TD_SPD",
                    "Vertical speed that counts as at rest on the ground, or a winged vehicle's land as stopped",
                )
                .with_units("m/s")
                .above(0.0)
                .below(DESCENDING_MPS),
            TOUCHDOWN
                .param(
                    "FS_TD_HOLD",
                    "Time at rest on the ground, or a winged vehicle's land stopped, before it disarms",
                )
                .with_units("s")
                .above(0.0),
            TOUCHDOWN
                .param(
                    "FS_REARM_QUIET",
                    "Time without an arm request after touchdown before one arms again",
                )
                .with_units("s")
                .at_least(0.0),
            LINK.param(
                "FS_LAND_AFTER",
                "Time the hold flies armed before it lands; 0 never lands",
            )
            .with_units("s")
            .at_least(0.0),
            LINK.param(
                "FS_GND_DISARM",
                "Time the hold flies a landed, armed vehicle before it disarms",
            )
            .with_units("s")
            .at_least(0.0),
        ];
    }
}
