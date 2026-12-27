use assert2::check;
use lapwing::guidance::copter::CopterGuidanceConfig;
use lapwing::stabilizers::copter::CopterStabilizerConfig;

use super::copter_params;
use crate::recorder::ParamChange;

fn change(name: &str, default: f32, value: f32) -> ParamChange {
    ParamChange {
        name: name.to_owned(),
        default,
        value,
    }
}

#[test]
fn copter_params_name_only_what_the_airframe_changes() {
    struct Row {
        name: &'static str,
        guidance: CopterGuidanceConfig,
        stabilizer: CopterStabilizerConfig,
        expected: Vec<ParamChange>,
    }
    let guidance = CopterGuidanceConfig::default();
    let stabilizer = CopterStabilizerConfig::default();
    let rows = [
        Row {
            name: "core's defaults: nothing to send",
            guidance,
            stabilizer,
            expected: vec![],
        },
        Row {
            name: "a stabilizer gain",
            guidance,
            stabilizer: {
                let mut config = stabilizer;
                config.body_rate.roll_gains.p = 0.5;
                config
            },
            expected: vec![change(
                "STAB_RATE_RLL_P",
                stabilizer.body_rate.roll_gains.p,
                0.5,
            )],
        },
        Row {
            name: "a guidance value",
            guidance: {
                let mut config = guidance;
                config.altitude.hover_thrust = 0.453;
                config
            },
            stabilizer,
            expected: vec![change(
                "GUID_ALT_HOVER",
                guidance.altitude.hover_thrust,
                0.453,
            )],
        },
        Row {
            name: "both parts: guidance's first, each in index order",
            guidance: {
                let mut config = guidance;
                config.altitude.hover_thrust = 0.453;
                config
            },
            stabilizer: {
                let mut config = stabilizer;
                config.attitude.roll_gains.d = 0.1;
                config.body_rate.yaw_trim = 0.43;
                config
            },
            expected: vec![
                change("GUID_ALT_HOVER", guidance.altitude.hover_thrust, 0.453),
                change("STAB_RATE_TRIM_Z", stabilizer.body_rate.yaw_trim, 0.43),
                change("STAB_ATT_RLL_D", stabilizer.attitude.roll_gains.d, 0.1),
            ],
        },
    ];
    for row in rows {
        let changes = copter_params(row.guidance, row.stabilizer);
        check!(changes == row.expected, "{}", row.name);
    }
}
