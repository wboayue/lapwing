//! A flat name → `f32` view over the config tree, for live tuning from a ground station.
//!
//! The config is the only store: [`Params::param`] reads a field of the component's config,
//! and [`Params::set_param`] writes a copy and commits it through
//! [`Configurable::set_config`], which validates it (an invalid value is rejected and the
//! config unchanged) and applies the integrator policy. Any [`Configurable`] whose config
//! implements [`ParamTable`] gets [`Params`]; [`FlightLoop`](crate::FlightLoop) combines its
//! guidance's and stabilizer's, then its commander's
//! ([`Commander::params`](crate::Commander::params)), then its vehicle's
//! ([`StateSource::params`](crate::StateSource::params)).
//!
//! Names are uppercase ASCII of at most [`MAX_NAME_LEN`] bytes (MAVLink's `param_id`),
//! prefixed by component (`STAB_`, `GUID_`, `PSTAB_`, `PGUID_`, `TRAN_`, `FS_`, `SENS_`, `MAG_`) and loop. Vector components end in `_X`/`_Y`/`_Z`
//! (roll/pitch/yaw for angles and rates). Angles and angular rates are in degrees and deg/s,
//! as ground stations show them, and convert to the config's radians at this boundary;
//! everything else is in the config field's own unit.
//!
//! Params are addressed by index, `0..param_count()`, in a stable table order; name lookup
//! scans the names. Index access is what paced output uses (a cursor that sends a few params
//! per tick).
//!
//! Units, descriptions, groups, and valid ranges are in the `metadata` module (feature
//! `param-metadata`), one table per config next to its [`ParamTable`]. The tables below map
//! names to config fields.
//!
//! # Copter stabilizer ([`CopterStabilizerConfig`](crate::stabilizers::copter::CopterStabilizerConfig))
//!
//! | Name | Field |
//! |---|---|
//! | `STAB_RATE_RLL_P`, `_I`, `_D` | `body_rate.roll_gains` |
//! | `STAB_RATE_PIT_P`, `_I`, `_D` | `body_rate.pitch_gains` |
//! | `STAB_RATE_YAW_P`, `_I`, `_D` | `body_rate.yaw_gains` |
//! | `STAB_RATE_IMAX` | `body_rate.max_integral` |
//! | `STAB_RATE_IMAX_Z` | `body_rate.yaw_max_integral` |
//! | `STAB_RATE_TRIM_Z` | `body_rate.yaw_trim` |
//! | `STAB_ATT_RLL_P`, `_I`, `_D` | `attitude.roll_gains` |
//! | `STAB_ATT_PIT_P`, `_I`, `_D` | `attitude.pitch_gains` |
//! | `STAB_ATT_AMAX_X`, `_Y` | `attitude.max_angles_rad` |
//! | `STAB_ATT_IMAX` | `attitude.max_integral` |
//! | `STAB_ATT_RMAX_X`, `_Y` | `attitude.max_rate_radps` |
//! | `STAB_ATT_RRATE` | `attitude.righting_rate_radps` |
//! | `STAB_ATT_RERR` | `attitude.righting_error_rad` |
//! | `STAB_YAW_P`, `_I`, `_D` | `yaw.gains` |
//! | `STAB_YAW_IMAX` | `yaw.max_integral` |
//! | `STAB_YAW_RMAX` | `yaw.max_rate_radps` |
//! | `STAB_FS_RATE_X`, `_Y`, `_Z` | `full_scale_rates_radps` |
//! | `STAB_THR_EXPO` | `thrust_curve_exponent` |
//! | `STAB_GYRO_FLT` | `gyro_cutoff_hz` |
//! | `STAB_NTCH_HZ` | `gyro_notch.center_hz` |
//! | `STAB_NTCH_BW` | `gyro_notch.bandwidth_hz` |
//! | `STAB_NTCH_ATT` | `gyro_notch.attenuation_db` |
//!
//! # Yaw fade ([`YawFadeConfig`](crate::stabilizers::vtol::YawFadeConfig))
//!
//! A tailsitter's, between its hover and plane stabilizers' params.
//!
//! | Name | Field |
//! |---|---|
//! | `STAB_FADE_ASPD` | `start_mps` |
//! | `STAB_FADE_MIN` | `floor` |
//!
//! # Copter guidance ([`CopterGuidanceConfig`](crate::guidance::copter::CopterGuidanceConfig))
//!
//! | Name | Field |
//! |---|---|
//! | `GUID_ALT_P`, `_I`, `_D` | `altitude.gains` |
//! | `GUID_ALT_IMAX` | `altitude.max_integral` |
//! | `GUID_ALT_HOVER` | `altitude.hover_thrust` |
//! | `GUID_ALT_IBAND` | `altitude.integration_band_m` |
//! | `GUID_LAT_POS_P` | `lateral.position_p` |
//! | `GUID_LAT_VEL_P`, `_I`, `_D` | `lateral.velocity` |
//! | `GUID_LAT_IMAX` | `lateral.max_integral` |
//! | `GUID_LAT_ACC` | `lateral.max_accel_mps2` |
//! | `GUID_LAT_BRK` | `lateral.brake_mps2` |
//! | `GUID_LAT_BRK_SHR` | `lateral.braking_share` |
//! | `GUID_LAT_JERK` | `lateral.max_jerk_mps3` |
//! | `GUID_LAT_BJERK` | `lateral.max_brake_jerk_mps3` |
//! | `GUID_LAT_BSPD` | `lateral.brake_min_speed_mps` |
//! | `GUID_NAV_PERIOD` | `navigation_period_s` |
//! | `GUID_TILT_RAMP` | `tilt_ramp_share` |
//! | `GUID_TILT_MAX` | `max_tilt_rad` |
//! | `GUID_PUSH`, `_S`, `_STILL`, `_RESP` | `land_push.push_share`, `.push_s` (s), `.still_s` (s), `.max_response`; a copter's |
//! | `GUID_PUSH_THR`, `_SPD`, `_ACC`, `_FLT` | `land_push.low_thrust_share`, `.still_climb_mps` (m/s), `.still_accel_mps2` (m/s²), `.accel_filter_s` (s); a copter's |
//! | `GUID_DESC_MAX` | `max_descent_mps` |
//! | `GUID_CLIMB_MAX` | `max_climb_mps` |
//! | `GUID_DESC_ACC` | `descent_accel_mps2` |
//! | `GUID_CLIMB_DEC` | `climb_decel_mps2` |
//! | `GUID_LAND_SPD` | `land_speed_mps` |
//! | `GUID_YAW_SLEW` | `waypoint_yaw_radps` |
//! | `GUID_YAW_ACC` | `waypoint_yaw_accel_radps2` |
//! | `GUID_HDG_RATE` | `heading_rate_radps` |
//! | `GUID_YAW_MIN_LEG` | `waypoint_yaw_min_leg_m` |
//! | `GUID_YAW_YLD_ERR` | `heading_yield_rad` |
//! | `GUID_YAW_YLD_RT` | `heading_yield_rate_radps` |
//! | `GUID_YAW_YLD_S` | `heading_yield_s` |
//! | `GUID_WND_HDG_SPD` | `wind_heading_min_mps` |
//! | `GUID_THR_MIN` | `thrust.min_thrust` |
//! | `GUID_SINK_LIM` | `thrust.sink_limit_mps` |
//! | `GUID_SINK_GAIN` | `thrust.sink_gain` |
//! | `GUID_BOOST_MAX` | `thrust.max_boost_thrust` |
//! | `GUID_STICK_X`, `_Y` | `max_stick_angles_rad` |
//! | `GUID_STICK_YAW` | `stick_yaw_rate_radps` |
//! | `GUID_THR_IDLE` | `idle_throttle` |
//! | `GUID_ALT_LEASH` | `altitude_leash_m` |
//! | `GUID_HOLD_DZ` | `altitude_hold.deadzone` |
//! | `GUID_HOLD_CLMB`, `_SINK` | `altitude_hold.max_climb_mps`, `.max_sink_mps` (m/s) |
//! | `GUID_HOLD_ACC` | `altitude_hold.accel_mps2` (m/s²) |
//! | `GUID_HOLD_LOCK` | `altitude_hold.lock_speed_mps` (m/s) |
//! | `GUID_GND_EXIT_V`, `_T` | `ground.airborne_sink_mps` (m/s), `ground.airborne_sink_s` (s) |
//! | `GUID_WND_HDG_OFF` | `wind_heading_from_wind_rad` |
//! | `GUID_WND_HDG_SD` | `wind_heading_max_sd_rad` |
//! | `GUID_WND_HDG_DB` | `wind_heading_deadband_rad` |
//! | `GUID_WND_AIR_HT` | `airborne_height_m` |
//! | `GUID_WND_FF_BAND` | `feedforward_hold_band_mps` |
//! | `GUID_WND_BCOEF_X`, `_Y` | `wind.ballistic_kgpm2` |
//! | `GUID_WND_MCOEF_X`, `_Y` | `wind.momentum_per_s` |
//! | `GUID_WND_F_NSE` | `wind.force_noise_mps2` |
//! | `GUID_WND_P_NSE` | `wind.process_noise_mps_per_rt_s` |
//! | `GUID_WND_INIT_SD`, `GUID_WND_GATE`, `GUID_WND_AX_SPD` | `wind.initial_sd_mps`, `wind.gate_sigma`, `wind.max_axial_speed_mps` |
//!
//! # Plane stabilizer ([`PlaneStabilizerConfig`](crate::stabilizers::plane::PlaneStabilizerConfig))
//!
//! | Name | Field |
//! |---|---|
//! | `PSTAB_RLL_P`, `_I`, `_FF` | `rate.roll` |
//! | `PSTAB_PIT_P`, `_I`, `_FF` | `rate.pitch` |
//! | `PSTAB_YAW_P`, `_I`, `_FF` | `rate.yaw` |
//! | `PSTAB_IMAX` | `rate.max_integral` |
//! | `PSTAB_RLL_TRIM`, `PSTAB_PIT_TRIM`, `PSTAB_YAW_TRIM` | `rate.trim` |
//! | `PSTAB_TC_X`, `_Y` | `time_constant_s` |
//! | `PSTAB_RMAX_X`, `_Y` | `max_attitude_rate_radps` |
//! | `PSTAB_BRATE_X`, `_Y`, `_Z` | `max_body_rate_radps` |
//! | `PSTAB_BANK_MAX` | `max_bank_rad` |
//! | `PSTAB_PIT_MAX` | `max_pitch_rad` |
//! | `PSTAB_ASPD_TRIM`, `_MIN`, `_MAX` | `trim_airspeed_mps`, `min_airspeed_mps`, `max_airspeed_mps` |
//! | `PSTAB_THR_EXPO` | `thrust_curve_exponent` |
//!
//! # Plane guidance ([`PlaneGuidanceConfig`](crate::guidance::plane::PlaneGuidanceConfig))
//!
//! | Name | Field |
//! |---|---|
//! | `PGUID_BANK_MAX` | `max_bank_rad` |
//! | `PGUID_PIT_UP`, `PGUID_PIT_DN` | `max_pitch_up_rad`, `max_pitch_down_rad` |
//! | `PGUID_ACRO_X`, `_Y`, `_Z` | `max_rate_radps` |
//! | `PGUID_TRIM_PIT` | `trim_pitch_rad` |
//! | `PGUID_CRUISE` | `cruise_thrust` |
//! | `PGUID_L1_PERIOD`, `PGUID_L1_DAMP` | `l1_period_s`, `l1_damping` |
//! | `PGUID_LOIT_RAD` | `loiter_radius_m` |
//! | `PGUID_TURN_MAX` | `max_turn_distance_m` |
//! | `PGUID_ALT_P`, `_I`, `_IMAX` | `altitude_p`, `altitude_i`, `altitude_max_integral` |
//! | `PGUID_TCONST` | `tecs.time_constant_s` |
//! | `PGUID_CLMB_MAX`, `PGUID_SINK_MIN`, `PGUID_SINK_MAX` | `tecs.max_climb_mps`, `tecs.min_sink_mps`, `tecs.max_sink_mps` |
//! | `PGUID_THR_DAMP`, `PGUID_INTEG`, `PGUID_PTCH_DAMP`, `PGUID_PTCH_INTEG` | `tecs.thrust_damping`, `tecs.integrator_gain`, `tecs.pitch_damping`, `tecs.pitch_integrator_gain` |
//! | `PGUID_SPDWEIGHT` | `tecs.speed_weight` |
//! | `PGUID_RLL2THR` | `tecs.roll_compensation` |
//! | `PGUID_ASPD_MIN`, `PGUID_ASPD_MAX` | `tecs.min_airspeed_mps`, `tecs.max_airspeed_mps` |
//! | `PGUID_USPD_SHARE` | `tecs.underspeed_share` |
//! | `PGUID_HDEM_TC`, `PGUID_ASPD_RT_TC`, `PGUID_KE_HPF_TC` | `tecs.height_demand_time_constant_s`, `tecs.airspeed_rate_time_constant_s`, `tecs.kinetic_rate_high_pass_s` |
//! | `PGUID_THR_MIN`, `PGUID_THR_MAX` | `min_thrust`, `max_thrust` |
//! | `PGUID_CLMB_THR` | `climb_thrust_per_rad` |
//!
//! # Transition ([`TransitionConfig`](crate::guidance::vtol::TransitionConfig))
//!
//! | Name | Field |
//! |---|---|
//! | `TRAN_FW_RATE`, `TRAN_FW_DONE`, `TRAN_FW_MAX` | `forward_rate_radps`, `forward_done_rad`, `forward_max_tilt_rad` |
//! | `TRAN_ASPD_MIN` | `min_airspeed_mps` |
//! | `TRAN_VT_RATE`, `TRAN_VT_DONE` | `back_rate_radps`, `back_done_rad` |
//! | `TRAN_TIMEOUT` | `timeout_s` |
//! | `TRAN_MIN_HGT`, `TRAN_FW_MIN_HGT` | `min_height_m`, `plane_min_height_m` |
//! | `TRAN_ALT_LOSS`, `TRAN_ALT_DEC` | `altitude_loss_limit_m`, `altitude_loss_decel_mps2` |
//! | `TRAN_FW_THR`, `TRAN_VT_THR` | `forward_thrust`, `back_thrust` |
//! | `TRAN_VT_SINK_LIM`, `TRAN_VT_SINK_GN` | `back_sink_limit_mps`, `back_sink_gain` |
//! | `TRAN_HANDOFF` | `handoff_s` |
//! | `TRAN_ROLL_MAX` | `roll_limit_rad` |
//!
//! # Lift transition ([`LiftTransitionConfig`](crate::guidance::vtol::LiftTransitionConfig))
//!
//! A lift+cruise VTOL's; names shared with the tailsitter's table mean the same.
//!
//! | Name | Field |
//! |---|---|
//! | `TRAN_ASPD_MIN` | `min_airspeed_mps` |
//! | `TRAN_ASPD_HOLD` | `airspeed_hold_s` |
//! | `TRAN_FW_RAMP` | `lift_ramp_s` |
//! | `TRAN_TIMEOUT` | `timeout_s` |
//! | `TRAN_MIN_HGT`, `TRAN_FW_MIN_HGT` | `min_height_m`, `plane_min_height_m` |
//! | `TRAN_VT_RAMP`, `TRAN_VT_SPD`, `TRAN_VT_TIMEOUT` | `back_ramp_s`, `back_speed_mps`, `back_timeout_s` |
//! | `TRAN_VT_DEC`, `TRAN_VT_DEC_I`, `TRAN_VT_PIT_MAX` | `back_decel_mps2`, `back_decel_i`, `back_pitch_max_rad` |
//! | `TRAN_CANCEL_SPD` | `cancel_speed_mps` |
//! | `TRAN_FW_THR`, `TRAN_PSH_SLEW` | `forward_thrust`, `pusher_slew_per_s` |
//! | `TRAN_FW_PIT_MAX` | `forward_pitch_max_rad` |
//! | `TRAN_HANDOFF`, `TRAN_FW_EASE`, `TRAN_FW_HOLD` | `handoff_s`, `plane_pitch_ease_s`, `plane_hold_s` |
//! | `TRAN_ROLL_MAX` | `roll_limit_rad` |
//!
//! # Land return ([`LandReturnConfig`](crate::guidance::vtol::LandReturnConfig))
//!
//! A quadplane's.
//!
//! | Name | Field |
//! |---|---|
//! | `LANDRET_SPD` | `speed_mps` |
//! | `LANDRET_TIME` | `margin_s` |
//!
//! # Ground check ([`GroundCheckConfig`](crate::guidance::vtol::GroundCheckConfig))
//!
//! A quadplane's.
//!
//! | Name | Field |
//! |---|---|
//! | `GNDCHK_PUSH` | `push_share` |
//! | `GNDCHK_PUSH_S` | `push_s` |
//! | `GNDCHK_LOST_S` | `lost_push_s` |
//! | `GNDCHK_STILL_S` | `still_s` |
//! | `GNDCHK_RESP` | `max_response` |
//!
//! # Link failsafe ([`FailsafeConfig`](crate::commanders::FailsafeConfig))
//!
//! Served by a [`FailsafeCommander`](crate::commanders::FailsafeCommander) flying a
//! [`FlightLoop`](crate::FlightLoop), after the stabilizer's.
//!
//! | Name | Field |
//! |---|---|
//! | `FS_TIMEOUT` | `timeout_s` (s) |
//! | `FS_RATE_TIMEOUT` | `rate_stream_timeout_s` (s) |
//! | `FS_RECOVER` | `recover_after_s` (s) |
//! | `FS_STICK_DELTA` | `takeover_stick_delta` |
//! | `FS_TD_SPD` | `touchdown.stopped_mps` (m/s) |
//! | `FS_TD_HOLD` | `touchdown.hold_s` (s) |
//! | `FS_REARM_QUIET` | `rearm_quiet_s` (s) |
//! | `FS_LAND_AFTER` | `land_after_s` (s) |
//! | `FS_GND_DISARM` | `ground_disarm_after_s` (s) |
//!
//! # Crash check ([`CrashCheckConfig`](crate::commanders::CrashCheckConfig))
//!
//! Served by a [`CrashDisarm`](crate::commanders::CrashDisarm) after the params of the
//! commander it wraps.
//!
//! | Name | Field |
//! |---|---|
//! | `FS_CRASH_CHECK` | `enabled` (0 off, 1 on; no other value) |
//! | `FS_CRASH_ANGLE` | `max_tilt_error_rad` |
//! | `FS_CRASH_LEAN` | `min_lean_rad` |
//! | `FS_CRASH_ACCEL` | `max_accel_mps2` (m/s²) |
//! | `FS_CRASH_FILT` | `accel_filter_s` (s) |
//! | `FS_CRASH_SPD` | `max_speed_mps` (m/s) |
//! | `FS_CRASH_TIME` | `trigger_s` (s) |
//! | `FS_CRASH_QUIET` | `rearm_quiet_s` (s) |
//! | `FS_ARM_LEAN` | `max_arm_lean_rad` |
//!
//! # Liftoff guard ([`LiftoffGuardConfig`](crate::commanders::LiftoffGuardConfig))
//!
//! Served by a [`CrashDisarm`](crate::commanders::CrashDisarm) after the crash check's, whose
//! `FS_CRASH_QUIET` also times the re-arm after a tip.
//!
//! | Name | Field |
//! |---|---|
//! | `FS_TKO_CHECK` | `enabled` (0 off, 1 on; no other value) |
//! | `FS_TKO_ANGLE` | `max_tilt_error_rad` |
//! | `FS_TKO_LEAN` | `min_lean_rad` |
//! | `FS_TKO_TIME` | `trigger_s` (s) |
//! | `FS_TKO_ALT` | `max_height_m` (m) |
//!
//! # Board rotation and magnetometer calibration ([`MountConfig`](crate::estimation::mount::MountConfig))
//!
//! Served by [`Mounted`](crate::estimation::mount::Mounted) sensors, a board's, after the
//! commander's. The rotation is read once, at the first sample, so a new value flies from the
//! next boot; the calibration flies from the next sample, and its params are refused while
//! armed ([`Param::disarmed_only`]).
//!
//! | Name | Field |
//! |---|---|
//! | `SENS_BOARD_ROT` | `board_rotation` (a [`BoardRotation`](crate::estimation::mount::BoardRotation) code, PX4's numbers) |
//! | `MAG_HARD_X`, `_Y`, `_Z` | `mag_calibration.hard_iron_ut` (µT, the board's axes) |
//! | `MAG_SOFT_XX`, `_YY`, `_ZZ` | `mag_calibration.soft_iron`'s diagonal |
//! | `MAG_SOFT_XY`, `_XZ`, `_YZ` | `mag_calibration.soft_iron`'s off-diagonals, each setting its mirror too |
//!
//! # Examples
//!
//! ```
//! use lapwing::params::Params;
//! use lapwing::stabilizers::copter::{CopterStabilizer, CopterStabilizerConfig};
//! use lapwing::Configurable;
//!
//! let mut stabilizer = CopterStabilizer::new(CopterStabilizerConfig::default());
//!
//! stabilizer.set_param("STAB_RATE_RLL_P", 0.2).expect("valid value");
//! assert_eq!(stabilizer.param("STAB_RATE_RLL_P"), Some(0.2));
//! assert_eq!(stabilizer.config().body_rate.roll_gains.p, 0.2);
//!
//! stabilizer.set_param("STAB_ATT_AMAX_X", 30.0).expect("valid value"); // degrees
//! assert!((stabilizer.config().attitude.max_angles_rad.x - 30f32.to_radians()).abs() < 1e-6);
//!
//! assert!(stabilizer.set_param("STAB_RATE_IMAX", -1.0).is_err()); // fails validation
//! assert!(stabilizer.set_param("NO_SUCH_PARAM", 1.0).is_err());
//!
//! let mut count = 0;
//! stabilizer.visit_params(&mut |_name, _value| count += 1);
//! assert_eq!(count, 38);
//! ```

use core::fmt;

use crate::Configurable;
use crate::controllers::InvalidConfig;

#[cfg(feature = "param-metadata")]
pub mod metadata;
#[cfg(test)]
mod tests;

/// Longest param name in bytes: MAVLink's `param_id` field.
pub const MAX_NAME_LEN: usize = 16;

/// One named `f32` field of a config `C`: how to read it and how to write it, unvalidated,
/// whether it may change only while the vehicle is disarmed, and whether it is a switch (0 or 1).
pub struct Param<C> {
    name: &'static str,
    get: fn(&C) -> f32,
    set: fn(&mut C, f32),
    disarmed_only: bool,
    switch: bool,
}

impl<C> Param<C> {
    /// A param named `name`, read by `get` and written (unvalidated) by `set`, in the param's
    /// unit. `get` must read back what `set` wrote, up to unit-conversion rounding: no
    /// clamping or quantizing (the [`Params`] stores-or-rejects contract). Use it to give your
    /// own config a [`ParamTable`]:
    ///
    /// ```
    /// use lapwing::params::{Param, ParamTable};
    ///
    /// #[derive(Clone, Copy)]
    /// struct TrimConfig {
    ///     roll_trim_rad: f32,
    /// }
    ///
    /// impl ParamTable for TrimConfig {
    ///     const PARAMS: &'static [Param<Self>] = &[Param::new(
    ///         "TRIM_ROLL",
    ///         |c| c.roll_trim_rad.to_degrees(),
    ///         |c, v| c.roll_trim_rad = v.to_radians(),
    ///     )];
    /// }
    ///
    /// let mut config = TrimConfig { roll_trim_rad: 0.0 };
    /// TrimConfig::PARAMS[0].set(&mut config, 90.0);
    /// assert!((config.roll_trim_rad - core::f32::consts::FRAC_PI_2).abs() < 1e-6);
    /// ```
    pub const fn new(name: &'static str, get: fn(&C) -> f32, set: fn(&mut C, f32)) -> Self {
        Self {
            name,
            get,
            set,
            disarmed_only: false,
            switch: false,
        }
    }

    /// The same param, settable only while the vehicle is disarmed: a
    /// [`FlightLoop`](crate::FlightLoop) refuses it armed with [`ParamError::Armed`], for a value
    /// that would upset a flight if it changed in one (a magnetometer calibration, which turns
    /// the heading the moment it lands).
    ///
    /// ```
    /// use lapwing::params::{Param, ParamTable};
    ///
    /// #[derive(Clone, Copy)]
    /// struct OffsetConfig {
    ///     offset: f32,
    /// }
    ///
    /// impl ParamTable for OffsetConfig {
    ///     const PARAMS: &'static [Param<Self>] = &[Param::new(
    ///         "OFFSET",
    ///         |c: &OffsetConfig| c.offset,
    ///         |c: &mut OffsetConfig, v| c.offset = v,
    ///     )
    ///     .disarmed_only()];
    /// }
    ///
    /// assert!(OffsetConfig::PARAMS[0].is_disarmed_only());
    /// ```
    pub const fn disarmed_only(self) -> Self {
        Self {
            disarmed_only: true,
            ..self
        }
    }

    /// Whether the param may change only while the vehicle is disarmed
    /// ([`disarmed_only`](Self::disarmed_only)).
    pub fn is_disarmed_only(&self) -> bool {
        self.disarmed_only
    }

    /// The same param as a switch over a `bool` field: 1 on, 0 off, and a write of any other
    /// value rejected ([`write`](Self::write)), since the field couldn't store it as given.
    ///
    /// ```
    /// use lapwing::params::{Param, ParamTable};
    ///
    /// #[derive(Clone, Copy)]
    /// struct HoldConfig {
    ///     enabled: bool,
    /// }
    ///
    /// impl ParamTable for HoldConfig {
    ///     const PARAMS: &'static [Param<Self>] = &[Param::new(
    ///         "HOLD",
    ///         |c: &HoldConfig| if c.enabled { 1.0 } else { 0.0 },
    ///         |c: &mut HoldConfig, v| c.enabled = v != 0.0,
    ///     )
    ///     .switch()];
    /// }
    ///
    /// let hold = &HoldConfig::PARAMS[0];
    /// let mut config = HoldConfig { enabled: false };
    /// assert!(hold.is_switch());
    /// assert!(hold.write(&mut config, 1.0).is_ok());
    /// assert!(config.enabled);
    /// assert!(hold.write(&mut config, 0.5).is_err());
    /// assert!(config.enabled);
    /// ```
    pub const fn switch(self) -> Self {
        Self {
            switch: true,
            ..self
        }
    }

    /// Whether the param is a switch ([`switch`](Self::switch)).
    pub fn is_switch(&self) -> bool {
        self.switch
    }

    /// The param's name, e.g. `"STAB_RATE_RLL_P"`.
    pub fn name(&self) -> &'static str {
        self.name
    }

    /// The param's value in `config`, in the param's unit.
    pub fn get(&self, config: &C) -> f32 {
        (self.get)(config)
    }

    /// Writes `value` (in the param's unit) into `config` without validating it. A [`Params`]
    /// implementor writes through [`write`](Self::write) instead.
    pub fn set(&self, config: &mut C, value: f32) {
        (self.set)(config, value)
    }

    /// Writes `value` (in the param's unit) into `config` if the param can take it: finite, and
    /// 0 or 1 for a switch. Only the value is checked; the caller validates the whole config
    /// after, as the blanket [`Params`] impl does through `set_config`.
    ///
    /// # Errors
    ///
    /// [`ParamError::NotFinite`] for NaN or ±inf, and [`ParamError::Invalid`] naming the param
    /// for a switch's value other than 0 or 1; `config` is left as it was.
    pub fn write(&self, config: &mut C, value: f32) -> Result<(), ParamError> {
        if !value.is_finite() {
            return Err(ParamError::NotFinite);
        }
        if self.switch && value != 0.0 && value != 1.0 {
            return Err(ParamError::Invalid(InvalidConfig::new(self.name, "0 or 1")));
        }
        self.set(config, value);
        Ok(())
    }
}

/// A config that exposes its fields as named params.
///
/// Names must be unique within a table and across the components combined into one view
/// (e.g. a [`FlightLoop`](crate::FlightLoop)'s guidance and stabilizer), and at most
/// [`MAX_NAME_LEN`] bytes.
pub trait ParamTable: Copy + 'static {
    /// Every param, in a stable order.
    const PARAMS: &'static [Param<Self>];
}

/// Read, write, and list a component's tunable values by index or by name.
///
/// Implementors provide the four index methods; name lookup, [`param`](Params::param),
/// [`set_param`](Params::set_param), and [`visit_params`](Params::visit_params) are built on
/// them.
///
/// **Contract: a successful write stores the value as given**, up to the rounding of a unit
/// conversion (degrees ↔ radians); an out-of-range value is rejected, never clamped or
/// adjusted. Implementors must uphold it (for the blanket impl: each [`Param`] reads back what
/// it wrote, and `set_config` commits the config unchanged or rejects it), because a link
/// confirms a write by echoing the value it was sent.
pub trait Params {
    /// Number of params; their indices are `0..param_count()`.
    fn param_count(&self) -> usize;

    /// The name of the param at `index`, or `None` if it is out of range.
    fn param_name(&self, index: usize) -> Option<&'static str>;

    /// The value of the param at `index`, or `None` if it is out of range.
    fn param_at(&self, index: usize) -> Option<f32>;

    /// Sets the param at `index` to `value`. Out of range is [`ParamError::Unknown`]. On error
    /// the config is unchanged.
    fn set_param_at(&mut self, index: usize, value: f32) -> Result<(), ParamError>;

    /// Whether the param at `index` may change only while the vehicle is disarmed
    /// ([`Param::disarmed_only`]); `false` out of range. The component doesn't know the arm
    /// state: a [`FlightLoop`](crate::FlightLoop) refuses such a write while armed.
    fn requires_disarmed(&self, _index: usize) -> bool {
        false
    }

    /// The index of the param called `name`, or `None` if there is no such param. On a
    /// duplicate name, the first index.
    fn param_index(&self, name: &str) -> Option<usize> {
        (0..self.param_count()).find(|&i| self.param_name(i) == Some(name))
    }

    /// The value of the param called `name`, or `None` if there is no such param.
    fn param(&self, name: &str) -> Option<f32> {
        self.param_at(self.param_index(name)?)
    }

    /// Sets the param called `name` to `value`. On error the config is unchanged.
    fn set_param(&mut self, name: &str, value: f32) -> Result<(), ParamError> {
        let index = self.param_index(name).ok_or(ParamError::Unknown)?;
        self.set_param_at(index, value)
    }

    /// Calls `f` with every param's name and value, in index order.
    fn visit_params(&self, f: &mut dyn FnMut(&'static str, f32)) {
        for i in 0..self.param_count() {
            if let (Some(name), Some(value)) = (self.param_name(i), self.param_at(i)) {
                f(name, value);
            }
        }
    }
}

impl<T> Params for T
where
    T: Configurable,
    T::Config: ParamTable,
{
    fn param_count(&self) -> usize {
        T::Config::PARAMS.len()
    }

    fn param_name(&self, index: usize) -> Option<&'static str> {
        T::Config::PARAMS.get(index).map(Param::name)
    }

    fn param_at(&self, index: usize) -> Option<f32> {
        T::Config::PARAMS.get(index).map(|p| p.get(self.config()))
    }

    fn requires_disarmed(&self, index: usize) -> bool {
        T::Config::PARAMS
            .get(index)
            .is_some_and(Param::is_disarmed_only)
    }

    fn set_param_at(&mut self, index: usize, value: f32) -> Result<(), ParamError> {
        let param = T::Config::PARAMS.get(index).ok_or(ParamError::Unknown)?;
        let mut config = *self.config();
        param.write(&mut config, value)?;
        self.set_config(config).map_err(ParamError::Invalid)
    }
}

/// Where a combined index falls when `parts`' params are chained in order: the part, and the
/// index within it. `None` past the last. How a composite (e.g.
/// [`FlightLoop`](crate::FlightLoop): guidance, then stabilizer) presents its parts' params as
/// one table.
pub(crate) fn locate(parts: &[&dyn Params], index: usize) -> Option<(usize, usize)> {
    let mut index = index;
    for (part, params) in parts.iter().enumerate() {
        let count = params.param_count();
        if index < count {
            return Some((part, index));
        }
        index -= count;
    }
    None
}

/// Whether the param at a combined index of `parts` (chained as [`locate`] chains them) may
/// change only while disarmed: the part's own [`Params::requires_disarmed`]; `false` past the
/// last. How a composite forwards the question to the part holding the param.
pub(crate) fn requires_disarmed_in(parts: &[&dyn Params], index: usize) -> bool {
    locate(parts, index).is_some_and(|(part, i)| parts[part].requires_disarmed(i))
}

/// Why a param write ([`Params::set_param`], [`Params::set_param_at`]) was rejected.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum ParamError {
    /// No param has that name or index.
    Unknown,
    /// The value is NaN or infinite.
    NotFinite,
    /// The new config failed validation.
    Invalid(InvalidConfig),
    /// The param may change only while disarmed ([`Param::disarmed_only`]), and the vehicle is
    /// armed.
    Armed,
}

impl fmt::Display for ParamError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            ParamError::Unknown => f.write_str("unknown param"),
            ParamError::NotFinite => f.write_str("param value must be finite"),
            ParamError::Invalid(e) => write!(f, "invalid param value: {e}"),
            ParamError::Armed => f.write_str("param can't change while armed"),
        }
    }
}

impl core::error::Error for ParamError {
    fn source(&self) -> Option<&(dyn core::error::Error + 'static)> {
        match self {
            ParamError::Invalid(e) => Some(e),
            _ => None,
        }
    }
}

/// A [`Param`] for a config field path: `param!("NAME", a.b)`, `param!(deg "NAME", a.b)` to
/// expose a radian field in degrees, or `param!(switch "NAME", a.b)` for a `bool` field
/// ([`Param::switch`]).
macro_rules! param {
    // Called as a function, not a method, so the table's type reaches the closures.
    (switch $name:literal, $($field:ident).+) => {
        $crate::params::Param::switch($crate::params::Param::new(
            $name,
            |c| if c.$($field).+ { 1.0 } else { 0.0 },
            |c, v| c.$($field).+ = v != 0.0,
        ))
    };
    (deg $name:literal, $($field:ident).+) => {
        $crate::params::Param::new(
            $name,
            |c| c.$($field).+.to_degrees(),
            |c, v| c.$($field).+ = v.to_radians(),
        )
    };
    ($name:literal, $($field:ident).+) => {
        $crate::params::Param::new($name, |c| c.$($field).+, |c, v| c.$($field).+ = v)
    };
}
pub(crate) use param;
