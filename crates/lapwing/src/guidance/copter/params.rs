//! [`CopterGuidanceConfig`]'s params; the names and units are tabled in [`crate::params`].

use super::CopterGuidanceConfig;
use crate::params::{Param, ParamTable, param};

impl ParamTable for CopterGuidanceConfig {
    const PARAMS: &'static [Param<Self>] = &[
        param!("GUID_ALT_P", altitude.gains.p),
        param!("GUID_ALT_I", altitude.gains.i),
        param!("GUID_ALT_D", altitude.gains.d),
        param!("GUID_ALT_IMAX", altitude.max_integral),
        param!("GUID_ALT_HOVER", altitude.hover_thrust),
        param!("GUID_LAT_POS_P", lateral.position_p),
        param!("GUID_LAT_VEL_P", lateral.velocity.p),
        param!("GUID_LAT_VEL_I", lateral.velocity.i),
        param!("GUID_LAT_VEL_D", lateral.velocity.d),
        param!("GUID_LAT_IMAX", lateral.max_integral),
        param!("GUID_LAT_ACC", lateral.max_accel_mps2),
        param!("GUID_LAT_BRK", lateral.brake_mps2),
        param!("GUID_NAV_PERIOD", navigation_period_s),
        param!(deg "GUID_TILT_MAX", max_tilt_rad),
        param!("GUID_DESC_MAX", max_descent_mps),
        param!("GUID_CLIMB_MAX", max_climb_mps),
        param!("GUID_DESC_ACC", descent_accel_mps2),
        param!("GUID_CLIMB_DEC", climb_decel_mps2),
        param!("GUID_LAND_SPD", land_speed_mps),
        param!(deg "GUID_YAW_SLEW", waypoint_yaw_radps),
        param!(deg "GUID_HDG_RATE", heading_rate_radps),
        param!("GUID_YAW_MIN_LEG", waypoint_yaw_min_leg_m),
        param!(deg "GUID_YAW_YLD_ERR", heading_yield_rad),
        param!(deg "GUID_YAW_YLD_RT", heading_yield_rate_radps),
        param!("GUID_YAW_YLD_S", heading_yield_s),
        param!("GUID_WND_HDG_SPD", wind_heading_min_mps),
        param!("GUID_THR_MIN", thrust.min_thrust),
        param!("GUID_SINK_LIM", thrust.sink_limit_mps),
        param!("GUID_SINK_GAIN", thrust.sink_gain),
        param!("GUID_BOOST_MAX", thrust.max_boost_thrust),
        param!(deg "GUID_STICK_X", max_stick_angles_rad.x),
        param!(deg "GUID_STICK_Y", max_stick_angles_rad.y),
        param!(deg "GUID_STICK_YAW", stick_yaw_rate_radps),
        param!("GUID_THR_IDLE", idle_throttle),
        param!("GUID_ALT_LEASH", altitude_leash_m),
        param!(deg "GUID_WND_HDG_OFF", wind_heading_from_wind_rad),
        param!(deg "GUID_WND_HDG_SD", wind_heading_max_sd_rad),
        param!(deg "GUID_WND_HDG_DB", wind_heading_deadband_rad),
        param!("GUID_WND_AIR_HT", airborne_height_m),
        param!("GUID_WND_FF_BAND", feedforward_hold_band_mps),
        param!("GUID_WND_BCOEF_X", wind.ballistic_kgpm2.x),
        param!("GUID_WND_BCOEF_Y", wind.ballistic_kgpm2.y),
        param!("GUID_WND_MCOEF_X", wind.momentum_per_s.x),
        param!("GUID_WND_MCOEF_Y", wind.momentum_per_s.y),
        param!("GUID_WND_F_NSE", wind.force_noise_mps2),
        param!("GUID_WND_P_NSE", wind.process_noise_mps_per_rt_s),
        param!("GUID_WND_INIT_SD", wind.initial_sd_mps),
        param!("GUID_WND_GATE", wind.gate_sigma),
        param!("GUID_WND_AX_SPD", wind.max_axial_speed_mps),
        param!("GUID_ALT_IBAND", altitude.integration_band_m),
        param!("GUID_LAT_BRK_SHR", lateral.braking_share),
        param!("GUID_HOLD_DZ", altitude_hold.deadzone),
        param!("GUID_HOLD_CLMB", altitude_hold.max_climb_mps),
        param!("GUID_HOLD_SINK", altitude_hold.max_sink_mps),
        param!("GUID_HOLD_ACC", altitude_hold.accel_mps2),
        param!("GUID_HOLD_LOCK", altitude_hold.lock_speed_mps),
        param!("GUID_GND_STOP", ground.touchdown.stopped_mps),
        param!("GUID_GND_DOWN_S", ground.touchdown.hold_s),
        param!("GUID_GND_SHARE", ground.grounded_target_share),
        param!("GUID_GND_CLR", ground.waypoint_clearance_m),
        param!("GUID_GND_RAISE", ground.max_ground_raise_m),
        param!("GUID_GND_XY_SPD", ground.max_horizontal_mps),
        param!("GUID_GND_EXIT_V", ground.airborne_sink_mps),
        param!("GUID_GND_EXIT_T", ground.airborne_sink_s),
        param!("GUID_DSC_SPD", descend.speed_mps),
        param!("GUID_DSC_ACC_MAX", descend.max_accel_mps2),
        param!("GUID_DSC_BOOST", descend.max_tilt_boost),
        param!("GUID_LAT_JERK", lateral.max_jerk_mps3),
        param!("GUID_LAT_BJERK", lateral.max_brake_jerk_mps3),
        param!("GUID_LAT_BSPD", lateral.brake_min_speed_mps),
        param!(deg "GUID_YAW_ACC", waypoint_yaw_accel_radps2),
        param!("GUID_TILT_RAMP", tilt_ramp_share),
        param!("GUID_PUSH", land_push.push_share),
        param!("GUID_PUSH_S", land_push.push_s),
        param!("GUID_PUSH_STILL", land_push.still_s),
        param!("GUID_PUSH_RESP", land_push.max_response),
        param!("GUID_PUSH_THR", land_push.low_thrust_share),
        param!("GUID_PUSH_SPD", land_push.still_climb_mps),
        param!("GUID_PUSH_ACC", land_push.still_accel_mps2),
        param!("GUID_PUSH_FLT", land_push.accel_filter_s),
    ];
}

#[cfg(feature = "param-metadata")]
mod metadata {
    use super::CopterGuidanceConfig;
    use crate::GRAVITY;
    use crate::commanders::touchdown::DESCENDING_MPS;
    use crate::params::metadata::{ParamMeta, ParamMetadata};

    const ALTITUDE: ParamMeta = ParamMeta::in_group("Guidance", "Altitude");
    const LATERAL: ParamMeta = ParamMeta::in_group("Guidance", "Lateral");
    const NAVIGATION: ParamMeta = ParamMeta::in_group("Guidance", "Navigation");
    const LIMITS: ParamMeta = ParamMeta::in_group("Guidance", "Limits");
    const LANDING: ParamMeta = ParamMeta::in_group("Guidance", "Landing");
    const WIND: ParamMeta = ParamMeta::in_group("Guidance", "Wind");
    const STICKS: ParamMeta = ParamMeta::in_group("Guidance", "Sticks");

    impl ParamMetadata for CopterGuidanceConfig {
        const METADATA: &'static [ParamMeta] = &[
            ALTITUDE.param("GUID_ALT_P", "Altitude loop proportional gain").at_least(0.0),
            ALTITUDE.param("GUID_ALT_I", "Altitude loop integral gain").at_least(0.0),
            ALTITUDE.param("GUID_ALT_D", "Altitude loop derivative gain").at_least(0.0),
            ALTITUDE
                .param("GUID_ALT_IMAX", "Altitude loop integral limit")
                .with_units("m*s")
                .at_least(0.0),
            ALTITUDE
                .param("GUID_ALT_HOVER", "Linear thrust that holds a level hover")
                .above(0.0)
                .at_most(1.0),
            LATERAL
                .param("GUID_LAT_POS_P", "Position error to velocity gain")
                .with_units("1/s")
                .at_least(0.0),
            LATERAL.param("GUID_LAT_VEL_P", "Velocity loop proportional gain").at_least(0.0),
            LATERAL.param("GUID_LAT_VEL_I", "Velocity loop integral gain").at_least(0.0),
            LATERAL.param("GUID_LAT_VEL_D", "Velocity loop derivative gain").at_least(0.0),
            LATERAL
                .param("GUID_LAT_IMAX", "Velocity loop integral limit, per axis")
                .with_units("m")
                .at_least(0.0),
            LATERAL
                .param(
                    "GUID_LAT_ACC",
                    "Most the velocity target changes per second (0: off)",
                )
                .with_units("m/s/s")
                .at_least(0.0),
            LATERAL
                .param(
                    "GUID_LAT_BRK",
                    "Braking deceleration toward a waypoint with GUID_LAT_ACC 0 (0: linear)",
                )
                .with_units("m/s/s")
                .at_least(0.0),
            NAVIGATION
                .param(
                    "GUID_NAV_PERIOD",
                    "Time between lateral position loop runs (0: every tick)",
                )
                .with_units("s")
                .at_least(0.0),
            LIMITS
                .param("GUID_TILT_MAX", "Largest tilt waypoint flight requests")
                .with_units("deg")
                .above(0.0)
                .below(90.0),
            LIMITS
                .param("GUID_DESC_MAX", "Fastest descent waypoint flight requests")
                .with_units("m/s")
                .above(0.0),
            LIMITS
                .param("GUID_CLIMB_MAX", "Fastest climb waypoint flight requests")
                .with_units("m/s")
                .above(0.0),
            LIMITS
                .param(
                    "GUID_DESC_ACC",
                    "Acceleration a descent, climb, or land starts with, and a waypoint descent or climb stops with",
                )
                .with_units("m/s/s")
                .above(0.0),
            LIMITS
                .param(
                    "GUID_CLIMB_DEC",
                    "Deceleration a descent or land started while climbing sheds the climb at",
                )
                .with_units("m/s/s")
                .above(0.0),
            LANDING
                .param("GUID_LAND_SPD", "Descent rate while landing")
                .with_units("m/s")
                .above(DESCENDING_MPS),
            NAVIGATION
                .param(
                    "GUID_YAW_SLEW",
                    "Rate waypoint flight turns to face along the leg (0: holds heading)",
                )
                .with_units("deg/s")
                .at_least(0.0),
            NAVIGATION
                .param(
                    "GUID_HDG_RATE",
                    "Most rate waypoint flight turns to a waypoint's heading",
                )
                .with_units("deg/s")
                .above(0.0),
            NAVIGATION
                .param(
                    "GUID_YAW_MIN_LEG",
                    "Shortest waypoint leg the heading turns along",
                )
                .with_units("m")
                .at_least(0.0),
            NAVIGATION
                .param(
                    "GUID_YAW_YLD_ERR",
                    "Heading error past which a heading not turning is stuck",
                )
                .with_units("deg")
                .at_least(0.0),
            NAVIGATION
                .param(
                    "GUID_YAW_YLD_RT",
                    "Yaw rate toward the target under which a heading off it is stuck",
                )
                .with_units("deg/s")
                .at_least(0.0),
            NAVIGATION
                .param(
                    "GUID_YAW_YLD_S",
                    "Time stuck before waypoint flight yields the heading (0: never)",
                )
                .with_units("s")
                .at_least(0.0),
            NAVIGATION
                .param(
                    "GUID_WND_HDG_SPD",
                    "Least wind that turns a wingtip into it while holding or landing (0: off)",
                )
                .with_units("m/s")
                .at_least(0.0),
            LIMITS
                .param("GUID_THR_MIN", "Least thrust while flying (0: none)")
                .at_least(0.0)
                .below(1.0),
            LIMITS
                .param(
                    "GUID_SINK_LIM",
                    "Sink rate past which piloted flight gets more thrust (0: off)",
                )
                .with_units("m/s")
                .at_least(0.0),
            LIMITS
                .param(
                    "GUID_SINK_GAIN",
                    "Thrust added per m/s of sink past the limit",
                )
                .with_units("s/m")
                .at_least(0.0),
            STICKS
                .param(
                    "GUID_BOOST_MAX",
                    "Most thrust the attitude-mode tilt boost gives",
                )
                .above(0.0)
                .at_most(1.0),
            STICKS
                .param("GUID_STICK_X", "Roll angle at full stick in attitude mode")
                .with_units("deg")
                .at_least(0.0),
            STICKS
                .param("GUID_STICK_Y", "Pitch angle at full stick in attitude mode")
                .with_units("deg")
                .at_least(0.0),
            STICKS
                .param(
                    "GUID_STICK_YAW",
                    "Heading slew rate at full yaw stick in attitude mode",
                )
                .with_units("deg/s")
                .at_least(0.0),
            STICKS
                .param(
                    "GUID_THR_IDLE",
                    "Piloted throttle at or below which the motors idle, unfloored",
                )
                .at_least(0.0)
                .below(1.0),
            LIMITS
                .param(
                    "GUID_ALT_LEASH",
                    "Furthest a descending altitude target runs below the vehicle",
                )
                .with_units("m")
                .above(0.0),
            NAVIGATION
                .param(
                    "GUID_WND_HDG_OFF",
                    "Angle between the wind heading and where the wind comes from",
                )
                .with_units("deg")
                .at_least(0.0)
                .at_most(180.0),
            NAVIGATION
                .param(
                    "GUID_WND_HDG_SD",
                    "Most wind direction uncertainty that turns the heading",
                )
                .with_units("deg")
                .at_least(0.0),
            NAVIGATION
                .param(
                    "GUID_WND_HDG_DB",
                    "Least wind heading change that moves a latched one",
                )
                .with_units("deg")
                .at_least(0.0),
            WIND.param(
                "GUID_WND_AIR_HT",
                "Height above the ground past which the wind estimate updates",
            )
            .with_units("m")
            .at_least(0.0),
            WIND.param(
                "GUID_WND_FF_BAND",
                "Commanded speed under which the drag feedforward leaves a hold to the loop",
            )
            .with_units("m/s")
            .at_least(0.0),
            WIND.param(
                "GUID_WND_BCOEF_X",
                "Ballistic coefficient along x (belly on a tailsitter) for the wind estimate (0: off)",
            )
            .with_units("kg/m/m")
            .at_least(0.0),
            WIND.param(
                "GUID_WND_BCOEF_Y",
                "Ballistic coefficient along y for the wind estimate (0: off)",
            )
            .with_units("kg/m/m")
            .at_least(0.0),
            WIND.param(
                "GUID_WND_MCOEF_X",
                "Momentum drag along x for the wind estimate (0: off)",
            )
            .with_units("1/s")
            .at_least(0.0),
            WIND.param(
                "GUID_WND_MCOEF_Y",
                "Momentum drag along y for the wind estimate (0: off)",
            )
            .with_units("1/s")
            .at_least(0.0),
            WIND.param("GUID_WND_F_NSE", "Specific-force noise of the wind estimate")
                .with_units("m/s/s")
                .above(0.0),
            WIND.param("GUID_WND_P_NSE", "How fast the estimated wind may change")
                .with_units("m/s/s^0.5")
                .at_least(0.0),
            WIND.param(
                "GUID_WND_INIT_SD",
                "Wind estimate's uncertainty before its first measurement; from next arming",
            )
            .with_units("m/s")
            .above(0.0),
            WIND.param(
                "GUID_WND_GATE",
                "Standard deviations past which a wind measurement is rejected",
            )
            .above(0.0),
            WIND.param(
                "GUID_WND_AX_SPD",
                "Most climb or sink the wind estimate measures at",
            )
            .with_units("m/s")
            .above(0.0),
            ALTITUDE
                .param(
                    "GUID_ALT_IBAND",
                    "Altitude error within which the altitude integral runs",
                )
                .with_units("m")
                .above(0.0),
            LATERAL
                .param(
                    "GUID_LAT_BRK_SHR",
                    "Share of GUID_LAT_ACC the braking curve slows at",
                )
                .above(0.0)
                .at_most(1.0),
            STICKS
                .param(
                    "GUID_HOLD_DZ",
                    "Climb stick travel from center that holds the height in altitude hold",
                )
                .at_least(0.0)
                .below(1.0),
            STICKS
                .param("GUID_HOLD_CLMB", "Climb rate at full up stick in altitude hold")
                .with_units("m/s")
                .above(0.0),
            STICKS
                .param("GUID_HOLD_SINK", "Sink rate at full down stick in altitude hold")
                .with_units("m/s")
                .above(0.0),
            STICKS
                .param(
                    "GUID_HOLD_ACC",
                    "Acceleration the climb rate follows the stick at in altitude hold",
                )
                .with_units("m/s/s")
                .above(0.0),
            STICKS
                .param(
                    "GUID_HOLD_LOCK",
                    "Vertical speed under which a centered climb stick locks the height",
                )
                .with_units("m/s")
                .above(0.0),
            LANDING
                .param(
                    "GUID_GND_STOP",
                    "Vertical speed under which the vehicle reads as still on the ground",
                )
                .with_units("m/s")
                .above(0.0)
                .below(DESCENDING_MPS),
            LANDING
                .param(
                    "GUID_GND_DOWN_S",
                    "How long the vehicle must read still against a target below to idle",
                )
                .with_units("s")
                .above(0.0),
            LANDING
                .param(
                    "GUID_GND_SHARE",
                    "Share of GUID_ALT_LEASH: target below to read grounded, above to lift off, rise to read airborne",
                )
                .above(0.0)
                .at_most(1.0),
            LANDING
                .param(
                    "GUID_GND_CLR",
                    "Lowest a waypoint at the ground is held over it; a land goes down",
                )
                .with_units("m")
                .above(0.0),
            LANDING
                .param(
                    "GUID_GND_RAISE",
                    "Most that touches under a low waypoint raise the hover before it idles",
                )
                .with_units("m")
                .at_least(0.0),
            LANDING
                .param(
                    "GUID_GND_XY_SPD",
                    "Fastest the vehicle may move across and still read as held by the ground",
                )
                .with_units("m/s")
                .above(0.0),
            LANDING
                .param(
                    "GUID_GND_EXIT_V",
                    "Sink past which a vehicle read as landed is in the air",
                )
                .with_units("m/s")
                .above(DESCENDING_MPS),
            LANDING
                .param(
                    "GUID_GND_EXIT_T",
                    "How long that sink must last to read as in the air",
                )
                .with_units("s")
                .above(0.0),
            LANDING
                .param("GUID_DSC_SPD", "Sink rate of a descend without a height")
                .with_units("m/s")
                .above(0.0),
            LANDING
                .param(
                    "GUID_DSC_ACC_MAX",
                    "Most downward acceleration a descend's thrust asks for, and a thrust cut's",
                )
                .with_units("m/s/s")
                .above(0.0)
                .below(GRAVITY),
            LANDING
                .param(
                    "GUID_DSC_BOOST",
                    "Most a descend raises its thrust for tilt, as a multiplier",
                )
                .at_least(1.0),
            LATERAL
                .param(
                    "GUID_LAT_JERK",
                    "Most the acceleration request grows per second, speeding up (0: off)",
                )
                .with_units("m/s/s/s")
                .at_least(0.0),
            LATERAL
                .param(
                    "GUID_LAT_BJERK",
                    "Most the acceleration request changes per second braking or turning (0: off)",
                )
                .with_units("m/s/s/s")
                .at_least(0.0),
            LATERAL
                .param(
                    "GUID_LAT_BSPD",
                    "Least speed against a growing request that counts as braking",
                )
                .with_units("m/s")
                .at_least(0.0),
            NAVIGATION
                .param(
                    "GUID_YAW_ACC",
                    "Most a waypoint turn's rate changes per second (0: the full rate at once)",
                )
                .with_units("deg/s/s")
                .at_least(0.0),
            NAVIGATION
                .param(
                    "GUID_TILT_RAMP",
                    "Share of GUID_NAV_PERIOD the tilt ramps over between runs (0: steps)",
                )
                .at_least(0.0)
                .at_most(1.0),
            LANDING
                .param(
                    "GUID_PUSH",
                    "Thrust a copter's land pushes up with to tell the ground, share of hover",
                )
                .above(0.0)
                .below(1.0),
            LANDING
                .param("GUID_PUSH_S", "How long each of a land's pushes lasts")
                .with_units("s")
                .above(0.0),
            LANDING
                .param("GUID_PUSH_STILL", "How long a land is still before each push")
                .with_units("s")
                .above(0.0),
            LANDING
                .param(
                    "GUID_PUSH_RESP",
                    "Most a push may move it on the ground, share of its climb when free",
                )
                .above(0.0)
                .below(1.0),
            LANDING
                .param(
                    "GUID_PUSH_THR",
                    "Thrust a land must fly less than to push, share of hover",
                )
                .above(0.0)
                .below(1.0),
            LANDING
                .param("GUID_PUSH_SPD", "Vertical speed a land must be under to push")
                .with_units("m/s")
                .above(0.0),
            LANDING
                .param(
                    "GUID_PUSH_ACC",
                    "Filtered vertical acceleration a land must be under to push",
                )
                .with_units("m/s/s")
                .above(0.0),
            LANDING
                .param("GUID_PUSH_FLT", "Time constant of that acceleration's low-pass")
                .with_units("s")
                .above(0.0),
        ];
    }
}
