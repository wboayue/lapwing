use std::collections::HashSet;

use approx::assert_relative_eq;
use assert2::check;

use super::*;
use crate::commanders::{
    AutotuneHold, AutotuneHoldConfig, CrashCheckConfig, CrashDisarm, EstimatorFailsafe,
    EstimatorFailsafeConfig, FailsafeCommander, FailsafeConfig, HoldCommander, LiftoffGuardConfig,
    TouchdownConfig,
};
use crate::controllers::{
    AltitudeControllerConfig, AttitudeControllerConfig, BodyRateControllerConfig, Gains,
    LateralControllerConfig, NotchConfig, Section, YawControllerConfig,
};
use crate::estimation::complementary::ComplementaryFilter;
use crate::estimation::wind::WindConfig;
use crate::estimation::{Fused, SensorFrame, Sensors};
use crate::guidance::copter::{
    AltitudeHoldConfig, CopterGuidance, CopterGuidanceConfig, DescendConfig, GroundConfig,
    LandPushConfig, ThrustLimits,
};
use crate::guidance::plane::{PlaneGuidanceConfig, TecsConfig};
use crate::guidance::vtol::{LiftTransitionConfig, OffNoseSpeedConfig};
use crate::mixers::TableMixer;
use crate::stabilizers::copter::{CopterStabilizer, CopterStabilizerConfig};
use crate::testing::{ConstantCommander, NullVehicle};
use crate::{Command, ComposedVehicle, FlightLoop, StateSource};

fn names<C: ParamTable>() -> Vec<&'static str> {
    C::PARAMS.iter().map(Param::name).collect()
}

fn all_names() -> Vec<&'static str> {
    let mut all = names::<CopterGuidanceConfig>();
    all.extend(names::<CopterStabilizerConfig>());
    all
}

/// Fails to compile when a config gains a field, so its param table gets updated with it.
#[test]
fn tables_cover_every_config_field() {
    let CopterStabilizerConfig {
        body_rate:
            BodyRateControllerConfig {
                roll_gains: Gains { p: _, i: _, d: _ },
                pitch_gains: Gains { p: _, i: _, d: _ },
                yaw_gains: Gains { p: _, i: _, d: _ },
                max_integral: _,
                yaw_max_integral: _,
                yaw_trim: _,
            },
        attitude:
            AttitudeControllerConfig {
                roll_gains: Gains { p: _, i: _, d: _ },
                pitch_gains: Gains { p: _, i: _, d: _ },
                max_angles_rad: _,
                max_integral: _,
                max_rate_radps: _,
                righting_rate_radps: _,
                righting_error_rad: _,
            },
        yaw:
            YawControllerConfig {
                gains: Gains { p: _, i: _, d: _ },
                max_integral: _,
                max_rate_radps: _,
            },
        full_scale_rates_radps: _,
        thrust_curve_exponent: _,
        gyro_cutoff_hz: _,
        gyro_notch:
            NotchConfig {
                center_hz: _,
                bandwidth_hz: _,
                attenuation_db: _,
            },
    } = CopterStabilizerConfig::default();
    let CopterGuidanceConfig {
        altitude:
            AltitudeControllerConfig {
                gains: Gains { p: _, i: _, d: _ },
                max_integral: _,
                hover_thrust: _,
                integration_band_m: _,
            },
        lateral:
            LateralControllerConfig {
                position_p: _,
                velocity: Gains { p: _, i: _, d: _ },
                max_integral: _,
                max_accel_mps2: _,
                brake_mps2: _,
                max_jerk_mps3: _,
                max_brake_jerk_mps3: _,
                brake_min_speed_mps: _,
                braking_share: _,
            },
        navigation_period_s: _,
        tilt_ramp_share: _,
        max_tilt_rad: _,
        max_stick_angles_rad: _,
        stick_yaw_rate_radps: _,
        idle_throttle: _,
        max_descent_mps: _,
        max_climb_mps: _,
        descent_accel_mps2: _,
        climb_decel_mps2: _,
        altitude_leash_m: _,
        altitude_hold:
            AltitudeHoldConfig {
                deadzone: _,
                max_climb_mps: _,
                max_sink_mps: _,
                accel_mps2: _,
                lock_speed_mps: _,
            },
        ground:
            GroundConfig {
                touchdown:
                    TouchdownConfig {
                        stopped_mps: _,
                        hold_s: _,
                    },
                grounded_target_share: _,
                waypoint_clearance_m: _,
                max_ground_raise_m: _,
                max_horizontal_mps: _,
                airborne_sink_mps: _,
                airborne_sink_s: _,
            },
        descend:
            DescendConfig {
                speed_mps: _,
                max_accel_mps2: _,
                max_tilt_boost: _,
            },
        land_speed_mps: _,
        waypoint_yaw_radps: _,
        waypoint_yaw_accel_radps2: _,
        heading_rate_radps: _,
        waypoint_yaw_min_leg_m: _,
        heading_yield_rad: _,
        heading_yield_rate_radps: _,
        heading_yield_s: _,
        wind_heading_min_mps: _,
        wind_heading_from_wind_rad: _,
        wind_heading_max_sd_rad: _,
        wind_heading_deadband_rad: _,
        airborne_height_m: _,
        feedforward_hold_band_mps: _,
        thrust:
            ThrustLimits {
                min_thrust: _,
                sink_limit_mps: _,
                sink_gain: _,
                max_boost_thrust: _,
            },
        wind:
            WindConfig {
                ballistic_kgpm2: _,
                momentum_per_s: _,
                force_noise_mps2: _,
                process_noise_mps_per_rt_s: _,
                initial_sd_mps: _,
                gate_sigma: _,
                max_axial_speed_mps: _,
            },
        land_push:
            LandPushConfig {
                push_share: _,
                push_s: _,
                still_s: _,
                max_response: _,
                low_thrust_share: _,
                still_climb_mps: _,
                still_accel_mps2: _,
                accel_filter_s: _,
            },
    } = CopterGuidanceConfig::default();
    // one param per scalar, vector component, or gain term in the destructuring above
    check!(names::<CopterStabilizerConfig>().len() == 38);
    check!(names::<CopterGuidanceConfig>().len() == 80);
}

/// Fails to compile when the plane guidance config gains a field, so its param table gets
/// updated with it.
#[test]
fn plane_guidance_table_covers_every_config_field() {
    let PlaneGuidanceConfig {
        max_bank_rad: _,
        max_pitch_up_rad: _,
        max_pitch_down_rad: _,
        max_rate_radps: _,
        trim_pitch_rad: _,
        cruise_thrust: _,
        l1_period_s: _,
        l1_damping: _,
        loiter_radius_m: _,
        max_turn_distance_m: _,
        altitude_p: _,
        altitude_i: _,
        altitude_max_integral: _,
        tecs:
            TecsConfig {
                time_constant_s: _,
                max_climb_mps: _,
                min_sink_mps: _,
                max_sink_mps: _,
                thrust_damping: _,
                integrator_gain: _,
                pitch_damping: _,
                pitch_integrator_gain: _,
                speed_weight: _,
                roll_compensation: _,
                min_airspeed_mps: _,
                max_airspeed_mps: _,
                underspeed_share: _,
                height_demand_time_constant_s: _,
                airspeed_rate_time_constant_s: _,
                kinetic_rate_high_pass_s: _,
            },
        min_thrust: _,
        max_thrust: _,
        climb_thrust_per_rad: _,
    } = PlaneGuidanceConfig::default();
    // one param per scalar or vector component in the destructuring above
    check!(names::<PlaneGuidanceConfig>().len() == 34);
}

/// Fails to compile when the lift transition or off-nose config gains a field, so its param
/// table gets updated with it.
#[test]
fn quadplane_tables_cover_every_config_field() {
    let LiftTransitionConfig {
        min_airspeed_mps: _,
        airspeed_hold_s: _,
        lift_ramp_s: _,
        timeout_s: _,
        min_height_m: _,
        plane_min_height_m: _,
        back_ramp_s: _,
        back_speed_mps: _,
        back_timeout_s: _,
        back_decel_mps2: _,
        back_decel_i: _,
        back_pitch_max_rad: _,
        cancel_speed_mps: _,
        forward_thrust: _,
        pusher_slew_per_s: _,
        forward_pitch_max_rad: _,
        handoff_s: _,
        plane_pitch_ease_s: _,
        plane_hold_s: _,
        roll_limit_rad: _,
    } = LiftTransitionConfig::default();
    let OffNoseSpeedConfig {
        speed_mps: _,
        free_rad: _,
        full_rad: _,
        tail_first_divisor: _,
    } = OffNoseSpeedConfig::default();
    // one param per field above
    check!(names::<LiftTransitionConfig>().len() == 20);
    check!(names::<OffNoseSpeedConfig>().len() == 4);
}

/// Fails to compile when the yaw fade config gains a field, so its param table gets updated
/// with it.
#[test]
fn yaw_fade_table_covers_every_config_field() {
    use crate::stabilizers::vtol::YawFadeConfig;
    let YawFadeConfig {
        start_mps: _,
        floor: _,
    } = YawFadeConfig::default();
    check!(names::<YawFadeConfig>() == ["STAB_FADE_ASPD", "STAB_FADE_MIN"]);
}

/// Fails to compile when the failsafe config gains a field, so its param table gets updated
/// with it.
#[test]
fn failsafe_table_covers_every_config_field() {
    let FailsafeConfig {
        timeout_s: _,
        rate_stream_timeout_s: _,
        recover_after_s: _,
        takeover_stick_delta: _,
        touchdown: TouchdownConfig {
            stopped_mps: _,
            hold_s: _,
        },
        rearm_quiet_s: _,
        land_after_s: _,
        ground_disarm_after_s: _,
    } = FailsafeConfig::default();
    // one param per scalar in the destructuring above
    check!(names::<FailsafeConfig>().len() == 9);
}

/// Fails to compile when the crash check's config gains a field, so its param table gets
/// updated with it.
#[test]
fn crash_check_table_covers_every_config_field() {
    let CrashCheckConfig {
        enabled: _,
        max_tilt_error_rad: _,
        min_lean_rad: _,
        max_accel_mps2: _,
        accel_filter_s: _,
        max_speed_mps: _,
        trigger_s: _,
        rearm_quiet_s: _,
        max_arm_lean_rad: _,
    } = CrashCheckConfig::default();
    check!(names::<CrashCheckConfig>().len() == 9);
}

/// As [`crash_check_table_covers_every_config_field`], for the liftoff guard's.
#[test]
fn liftoff_guard_table_covers_every_config_field() {
    let LiftoffGuardConfig {
        enabled: _,
        max_tilt_error_rad: _,
        min_lean_rad: _,
        trigger_s: _,
        max_height_m: _,
    } = LiftoffGuardConfig::default();
    check!(names::<LiftoffGuardConfig>().len() == 5);
}

#[test]
fn names_fit_mavlink_and_are_unique() {
    let mut all = all_names();
    all.extend(names::<FailsafeConfig>());
    all.extend(names::<CrashCheckConfig>());
    all.extend(names::<LiftoffGuardConfig>());
    for name in &all {
        check!(name.len() <= MAX_NAME_LEN, "{name}");
        check!(
            name.bytes()
                .all(|b| b.is_ascii_uppercase() || b.is_ascii_digit() || b == b'_'),
            "{name}"
        );
    }
    let unique: HashSet<_> = all.iter().collect();
    check!(unique.len() == all.len());
    for name in names::<CopterStabilizerConfig>() {
        check!(name.starts_with("STAB_"), "{name}");
    }
    for name in names::<FailsafeConfig>()
        .into_iter()
        .chain(names::<CrashCheckConfig>())
        .chain(names::<LiftoffGuardConfig>())
    {
        check!(name.starts_with("FS_"), "{name}");
    }
    for name in names::<CopterGuidanceConfig>() {
        check!(name.starts_with("GUID_"), "{name}");
    }
}

/// Each param reads back what it wrote and touches no other param: a typo mapping two names
/// to one field would fail here.
fn check_isolated_round_trips<C: ParamTable + Default>() {
    for (k, param) in C::PARAMS.iter().enumerate() {
        let mut config = C::default();
        let before: Vec<f32> = C::PARAMS.iter().map(|p| p.get(&config)).collect();
        let sentinel = before[k] + 0.375;
        param.set(&mut config, sentinel);
        for (j, other) in C::PARAMS.iter().enumerate() {
            let expected = if j == k { sentinel } else { before[j] };
            assert_relative_eq!(other.get(&config), expected, max_relative = 1e-5);
        }
    }
}

#[test]
fn each_param_round_trips_without_touching_the_others() {
    check_isolated_round_trips::<CopterStabilizerConfig>();
    check_isolated_round_trips::<CopterGuidanceConfig>();
}

#[test]
fn angles_and_rates_are_degrees_stored_as_radians() {
    let mut stabilizer = CopterStabilizer::new(CopterStabilizerConfig::default());
    let mut guidance = CopterGuidance::new(CopterGuidanceConfig::default());

    stabilizer.set_param("STAB_ATT_AMAX_Y", 30.0).unwrap();
    stabilizer.set_param("STAB_FS_RATE_Z", 180.0).unwrap();
    guidance.set_param("GUID_TILT_MAX", 20.0).unwrap();

    let (s, g) = (stabilizer.config(), guidance.config());
    assert_relative_eq!(s.attitude.max_angles_rad.y, 30f32.to_radians());
    assert_relative_eq!(s.full_scale_rates_radps.z, core::f32::consts::PI);
    assert_relative_eq!(g.max_tilt_rad, 20f32.to_radians());
    assert_relative_eq!(
        stabilizer.param("STAB_ATT_AMAX_Y").unwrap(),
        30.0,
        max_relative = 1e-6
    );
}

#[test]
fn rejected_values_leave_the_config_unchanged() {
    // (name, value, error)
    let body_rate_max_integral = ParamError::Invalid(
        InvalidConfig::new("max_integral", "in [0, 1]").in_section(Section::BodyRate),
    );
    let body_rate_yaw_max_integral = ParamError::Invalid(
        InvalidConfig::new("yaw_max_integral", "in [0, 1]").in_section(Section::BodyRate),
    );
    let body_rate_yaw_trim = ParamError::Invalid(
        InvalidConfig::new("yaw_trim", "in [-1, 1]").in_section(Section::BodyRate),
    );
    let cases = [
        ("NO_SUCH_PARAM", 1.0, ParamError::Unknown),
        ("GUID_ALT_P", 1.0, ParamError::Unknown), // the guidance's, not the stabilizer's
        ("STAB_RATE_RLL_P", f32::NAN, ParamError::NotFinite),
        ("STAB_RATE_RLL_P", f32::INFINITY, ParamError::NotFinite),
        ("STAB_RATE_IMAX", -1.0, body_rate_max_integral),
        ("STAB_RATE_IMAX_Z", -1.0, body_rate_yaw_max_integral),
        // A value saved in the old unit, rad of error.
        ("STAB_RATE_IMAX_Z", 5.0, body_rate_yaw_max_integral),
        ("STAB_RATE_TRIM_Z", 1.5, body_rate_yaw_trim),
        ("STAB_RATE_TRIM_Z", -1.5, body_rate_yaw_trim),
        ("STAB_RATE_TRIM_Z", f32::NAN, ParamError::NotFinite),
    ];
    for (name, value, error) in cases {
        let mut stabilizer = CopterStabilizer::new(CopterStabilizerConfig::default());
        check!(
            stabilizer.set_param(name, value) == Err(error),
            "{name} = {value}"
        );
        check!(*stabilizer.config() == CopterStabilizerConfig::default());
    }
}

#[test]
fn visit_lists_every_param_in_table_order() {
    let guidance = CopterGuidance::new(CopterGuidanceConfig::default());
    let mut visited = Vec::new();
    guidance.visit_params(&mut |name, value| visited.push((name, value)));

    let config = CopterGuidanceConfig::default();
    let expected: Vec<_> = CopterGuidanceConfig::PARAMS
        .iter()
        .map(|p| (p.name(), p.get(&config)))
        .collect();
    check!(visited == expected);
}

#[test]
fn unknown_name_reads_as_none() {
    let guidance = CopterGuidance::new(CopterGuidanceConfig::default());
    check!(guidance.param("STAB_RATE_RLL_P") == None);
    check!(guidance.param("GUID_ALT_P") == Some(guidance.config().altitude.gains.p));
}

fn flight_loop()
-> FlightLoop<ConstantCommander, NullVehicle, CopterGuidance, CopterStabilizer, TableMixer<4>, ()> {
    FlightLoop::new(
        ConstantCommander::new(Command::default()),
        NullVehicle::new(),
        CopterGuidance::new(CopterGuidanceConfig::default()),
        CopterStabilizer::new(CopterStabilizerConfig::default()),
        TableMixer::quad_x(),
        (),
    )
}

#[test]
fn flight_loop_routes_each_name_to_its_component() {
    let mut flight_loop = flight_loop();

    flight_loop.set_param("GUID_LAT_POS_P", 0.7).unwrap();
    flight_loop.set_param("STAB_YAW_P", 3.5).unwrap();

    check!(flight_loop.guidance().config().lateral.position_p == 0.7);
    check!(flight_loop.stabilizer().config().yaw.gains.p == 3.5);
    check!(flight_loop.param("GUID_LAT_POS_P") == Some(0.7));
    check!(flight_loop.param("STAB_YAW_P") == Some(3.5));
    check!(flight_loop.param("NO_SUCH_PARAM") == None);
    check!(flight_loop.set_param("NO_SUCH_PARAM", 1.0) == Err(ParamError::Unknown));
}

#[test]
fn flight_loop_visits_guidance_then_stabilizer() {
    let flight_loop = flight_loop();
    let mut visited = Vec::new();
    flight_loop.visit_params(&mut |name, _| visited.push(name));
    check!(visited == all_names());
}

#[test]
fn errors_describe_the_rejection() {
    let invalid = ParamError::Invalid(
        InvalidConfig::new("max_rate_radps", "non-negative and finite").in_section(Section::Yaw),
    );
    check!(ParamError::Unknown.to_string() == "unknown param");
    check!(ParamError::NotFinite.to_string() == "param value must be finite");
    check!(
        invalid.to_string()
            == "invalid param value: yaw.max_rate_radps must be non-negative and finite"
    );
}

#[test]
fn indices_follow_table_order_and_reject_out_of_range() {
    let mut stabilizer = CopterStabilizer::new(CopterStabilizerConfig::default());
    let names = names::<CopterStabilizerConfig>();
    check!(stabilizer.param_count() == names.len());
    for (i, name) in names.iter().enumerate() {
        check!(stabilizer.param_name(i) == Some(*name));
        check!(stabilizer.param_index(name) == Some(i));
        check!(stabilizer.param_at(i) == stabilizer.param(name));
    }

    let end = names.len();
    check!(stabilizer.param_name(end) == None);
    check!(stabilizer.param_at(end) == None);
    check!(stabilizer.set_param_at(end, 1.0) == Err(ParamError::Unknown));
    check!(stabilizer.param_index("NO_SUCH_PARAM") == None);
}

#[test]
fn set_by_index_writes_the_indexed_param() {
    let mut stabilizer = CopterStabilizer::new(CopterStabilizerConfig::default());
    let i = stabilizer.param_index("STAB_YAW_D").unwrap();
    stabilizer.set_param_at(i, 0.25).unwrap();
    check!(stabilizer.config().yaw.gains.d == 0.25);
}

/// The `Params` contract: a successful write stores the value as given (up to deg ↔ rad
/// rounding), so a link can confirm it by echoing what it sent.
#[test]
fn successful_writes_read_back_the_value_given() {
    let mut flight_loop = flight_loop();
    for i in 0..flight_loop.param_count() {
        let name = flight_loop.param_name(i).unwrap();
        // 90% of each default is in range: no default sits at a lower bound but the righting
        // angle's, the tilt the angle caps combine to
        let scale = if name == "STAB_ATT_RERR" { 1.1 } else { 0.9 };
        let value = flight_loop.param_at(i).unwrap() * scale;
        flight_loop
            .set_param_at(i, value)
            .unwrap_or_else(|e| panic!("{name} = {value}: {e}"));
        assert_relative_eq!(flight_loop.param_at(i).unwrap(), value, max_relative = 1e-6);
        check!(flight_loop.param(name) == flight_loop.param_at(i));
    }
}

#[test]
fn flight_loop_indexes_guidance_then_stabilizer() {
    let mut flight_loop = flight_loop();
    let guidance_count = names::<CopterGuidanceConfig>().len();
    check!(flight_loop.param_count() == all_names().len());
    check!(flight_loop.param_name(guidance_count - 1) == Some("GUID_PUSH_FLT"));
    check!(flight_loop.param_name(guidance_count) == Some("STAB_RATE_RLL_P"));
    check!(flight_loop.param_index("STAB_RATE_RLL_P") == Some(guidance_count));
    check!(flight_loop.param_name(all_names().len()) == None);

    flight_loop.set_param_at(guidance_count, 0.3).unwrap();
    check!(flight_loop.stabilizer().config().body_rate.roll_gains.p == 0.3);
    check!(flight_loop.set_param_at(all_names().len(), 1.0) == Err(ParamError::Unknown));
}

/// The failsafe chain a companion build wires: an autotune hold over the crash check over the
/// estimator failsafe over the link failsafe.
type FailsafeChain = AutotuneHold<
    CrashDisarm<EstimatorFailsafe<FailsafeCommander<ConstantCommander, HoldCommander>>>,
>;

/// A flight loop flown by [`FailsafeChain`].
fn failsafe_flight_loop()
-> FlightLoop<FailsafeChain, NullVehicle, CopterGuidance, CopterStabilizer, TableMixer<4>, ()> {
    let failsafe = FailsafeCommander::new(
        ConstantCommander::new(Command::default()),
        HoldCommander::default(),
        FailsafeConfig::default(),
    )
    .expect("valid");
    let guarded =
        EstimatorFailsafe::new(failsafe, EstimatorFailsafeConfig::default()).expect("valid");
    let checked = CrashDisarm::new(guarded, CrashCheckConfig::default()).expect("valid");
    let commander = AutotuneHold::new(checked, AutotuneHoldConfig::default()).expect("valid");
    FlightLoop::new(
        commander,
        NullVehicle::new(),
        CopterGuidance::new(CopterGuidanceConfig::default()),
        CopterStabilizer::new(CopterStabilizerConfig::default()),
        TableMixer::quad_x(),
        (),
    )
}

/// The commander's params follow the stabilizer's, through any commanders wrapping the one
/// that has them; a commander without params adds none.
#[test]
fn flight_loop_serves_the_commanders_params_last() {
    let mut flight_loop = failsafe_flight_loop();
    let own = all_names().len();
    let failsafe = names::<FailsafeConfig>();
    let crash = names::<CrashCheckConfig>();
    let liftoff = names::<LiftoffGuardConfig>();
    let end = own + failsafe.len() + crash.len() + liftoff.len();
    check!(flight_loop.param_count() == end);
    check!(flight_loop.param_name(own) == Some("FS_TIMEOUT"));
    check!(flight_loop.param_name(own + failsafe.len()) == Some("FS_CRASH_CHECK"));
    check!(flight_loop.param_name(end - liftoff.len()) == Some("FS_TKO_CHECK"));
    check!(flight_loop.param_name(end) == None);
    check!(flight_loop.param_at(end) == None);
    check!(flight_loop.set_param_at(end, 1.0) == Err(ParamError::Unknown));
    flight_loop.set_param("FS_CRASH_TIME", 3.0).unwrap();
    check!(flight_loop.commander().inner().config().trigger_s == 3.0);

    flight_loop.set_param("FS_RATE_TIMEOUT", 0.3).unwrap();
    check!(flight_loop.param("FS_RATE_TIMEOUT") == Some(0.3));
    check!(flight_loop.set_param("FS_RATE_TIMEOUT", -1.0).is_err());
    check!(flight_loop.param("FS_RATE_TIMEOUT") == Some(0.3));
    // Guidance and stabilizer params still route to their components.
    flight_loop.set_param("STAB_YAW_P", 3.5).unwrap();
    check!(flight_loop.stabilizer().config().yaw.gains.p == 3.5);
}

/// A commander without params, the trait's default, serves none.
#[test]
fn a_commander_without_params_serves_none() {
    use crate::Commander;
    let mut commander = ConstantCommander::new(Command::default());
    check!(commander.params().is_none());
    check!(commander.params_mut().is_none());
}

/// A trim on the sensors: one param, `TEST_TRIM`, valid when not negative.
#[derive(Clone, Copy)]
struct TrimConfig {
    trim: f32,
}

impl ParamTable for TrimConfig {
    const PARAMS: &'static [Param<Self>] =
        &[Param::new("TEST_TRIM", |c| c.trim, |c, v| c.trim = v)];
}

/// Sensors with a param, as `Mounted` has.
struct TrimmedSensors {
    config: TrimConfig,
}

impl Configurable for TrimmedSensors {
    type Config = TrimConfig;

    fn config(&self) -> &TrimConfig {
        &self.config
    }

    fn set_config(&mut self, config: TrimConfig) -> Result<(), InvalidConfig> {
        if config.trim < 0.0 {
            return Err(InvalidConfig::new("trim", "not negative"));
        }
        self.config = config;
        Ok(())
    }
}

impl Sensors for TrimmedSensors {
    fn sample(&mut self, _dt: core::time::Duration) -> SensorFrame {
        SensorFrame::default()
    }

    fn params(&self) -> Option<&dyn Params> {
        Some(self)
    }

    fn params_mut(&mut self) -> Option<&mut dyn Params> {
        Some(self)
    }
}

/// The vehicle a board flies: trimmed sensors fused, beside an actuator.
type TrimmedVehicle = ComposedVehicle<Fused<TrimmedSensors, ComplementaryFilter>, NullVehicle>;

fn trimmed_vehicle() -> TrimmedVehicle {
    let sensors = TrimmedSensors {
        config: TrimConfig { trim: 1.0 },
    };
    ComposedVehicle::new(
        Fused::new(sensors, ComplementaryFilter::default()),
        NullVehicle::new(),
    )
}

/// The vehicle's params, through its source and sensors, come last: after the commander's,
/// whose indices don't move, or straight after the stabilizer's when the commander has none.
#[test]
fn flight_loop_serves_the_vehicles_params_after_the_commanders() {
    let (commander, _, guidance, stabilizer, mixer, telemetry) =
        failsafe_flight_loop().into_parts();
    let mut flight_loop = FlightLoop::new(
        commander,
        trimmed_vehicle(),
        guidance,
        stabilizer,
        mixer,
        telemetry,
    );
    let before = all_names().len()
        + names::<FailsafeConfig>().len()
        + names::<CrashCheckConfig>().len()
        + names::<LiftoffGuardConfig>().len();
    check!(flight_loop.param_count() == before + 1);
    check!(flight_loop.param_name(all_names().len()) == Some("FS_TIMEOUT"));
    check!(flight_loop.param_name(before) == Some("TEST_TRIM"));
    check!(flight_loop.param_at(before) == Some(1.0));
    check!(flight_loop.param_name(before + 1) == None);
    check!(flight_loop.set_param_at(before + 1, 1.0) == Err(ParamError::Unknown));

    flight_loop.set_param_at(before, 2.0).unwrap();
    check!(flight_loop.param("TEST_TRIM") == Some(2.0));
    check!(flight_loop.set_param("TEST_TRIM", -1.0).is_err());
    check!(flight_loop.vehicle().source().sensors().config.trim == 2.0);
    flight_loop.set_param("FS_RATE_TIMEOUT", 0.3).unwrap();
    check!(flight_loop.param("FS_RATE_TIMEOUT") == Some(0.3));

    let mut without_commander_params = FlightLoop::new(
        ConstantCommander::new(Command::default()),
        trimmed_vehicle(),
        CopterGuidance::new(CopterGuidanceConfig::default()),
        CopterStabilizer::new(CopterStabilizerConfig::default()),
        TableMixer::quad_x(),
        (),
    );
    let own = all_names().len();
    check!(without_commander_params.param_count() == own + 1);
    check!(without_commander_params.param_name(own) == Some("TEST_TRIM"));
    without_commander_params.set_param_at(own, 3.0).unwrap();
    check!(without_commander_params.param("TEST_TRIM") == Some(3.0));
}

/// Sensors and a state source without params, the traits' defaults, serve none.
#[test]
fn sensors_and_sources_without_params_serve_none() {
    struct Quiet;
    impl Sensors for Quiet {
        fn sample(&mut self, _dt: core::time::Duration) -> SensorFrame {
            SensorFrame::default()
        }
    }
    let mut sensors = Quiet;
    check!(sensors.sample(core::time::Duration::ZERO) == SensorFrame::default());
    let mut source = NullVehicle::new();
    check!(Sensors::params(&sensors).is_none());
    check!(Sensors::params_mut(&mut sensors).is_none());
    check!(StateSource::params(&source).is_none());
    check!(StateSource::params_mut(&mut source).is_none());
}

/// Each failsafe, crash check, and liftoff guard default sits inside its range: 90% of it
/// writes and reads back. The switches take only 0 or 1.
#[test]
fn failsafe_defaults_sit_inside_their_ranges() {
    let mut flight_loop = failsafe_flight_loop();
    let crash = names::<CrashCheckConfig>().into_iter().skip(1);
    let liftoff = names::<LiftoffGuardConfig>().into_iter().skip(1);
    for name in names::<FailsafeConfig>()
        .into_iter()
        .chain(crash)
        .chain(liftoff)
    {
        let value = flight_loop.param(name).unwrap() * 0.9;
        flight_loop
            .set_param(name, value)
            .unwrap_or_else(|e| panic!("{name} = {value}: {e}"));
        assert_relative_eq!(flight_loop.param(name).unwrap(), value, max_relative = 1e-6);
    }
}

/// A param marked disarmed only says so through its table; others, and an index past the
/// table, don't. The component itself still takes the write: only a flight loop knows the arm
/// state.
#[test]
fn a_disarmed_only_param_says_so() {
    let mut holder = Holder(Pair::default());
    check!(!Pair::PARAMS[0].is_disarmed_only());
    check!(Pair::PARAMS[1].is_disarmed_only());
    check!(!holder.requires_disarmed(0));
    check!(holder.requires_disarmed(1));
    check!(!holder.requires_disarmed(2));
    check!(holder.set_param("LOCKED", 1.5).is_ok());
    check!(holder.0.locked == 1.5);
    check!(!NoArm.requires_disarmed(0));
    check!(ParamError::Armed.to_string() == "param can't change while armed");
}

/// A composite's index reaches the part holding it: only the chained index of the second
/// part's `LOCKED` reads disarmed only, before, after, and past the end not.
#[test]
fn requires_disarmed_in_asks_the_part_holding_the_param() {
    let first = Holder(Pair::default());
    let second = Holder(Pair::default());
    let parts: [&dyn Params; 3] = [&NoArm, &first, &second];
    // (combined index, disarmed only): NoArm's X, then FREE, LOCKED twice.
    let rows = [
        (0, false),
        (1, false),
        (2, true),
        (3, false),
        (4, true),
        (5, false),
    ];
    for (index, expected) in rows {
        check!(requires_disarmed_in(&parts, index) == expected, "{index}");
    }
}

/// Two params, the second disarmed only.
#[derive(Clone, Copy, Default)]
struct Pair {
    free: f32,
    locked: f32,
}

impl ParamTable for Pair {
    const PARAMS: &'static [Param<Self>] = &[
        Param::new("FREE", |c| c.free, |c, v| c.free = v),
        Param::new(
            "LOCKED",
            |c: &Pair| c.locked,
            |c: &mut Pair, v| c.locked = v,
        )
        .disarmed_only(),
    ];
}

/// A component holding a [`Pair`], validating nothing.
struct Holder(Pair);

impl Configurable for Holder {
    type Config = Pair;
    fn config(&self) -> &Pair {
        &self.0
    }
    fn set_config(&mut self, config: Pair) -> Result<(), crate::controllers::InvalidConfig> {
        self.0 = config;
        Ok(())
    }
}

/// A `Params` written by hand, with the trait's defaults.
struct NoArm;

impl Params for NoArm {
    fn param_count(&self) -> usize {
        1
    }
    fn param_name(&self, _index: usize) -> Option<&'static str> {
        Some("X")
    }
    fn param_at(&self, _index: usize) -> Option<f32> {
        Some(0.0)
    }
    fn set_param_at(&mut self, _index: usize, _value: f32) -> Result<(), ParamError> {
        Ok(())
    }
}

/// The crash check's switch and the liftoff guard's are the only ones: no other param refuses
/// values other than 0 or 1.
#[test]
fn only_the_crash_check_and_liftoff_guard_switches_read_as_switches() {
    fn switches<C: ParamTable>() -> Vec<&'static str> {
        C::PARAMS
            .iter()
            .filter(|param| param.is_switch())
            .map(Param::name)
            .collect()
    }
    let all: Vec<_> = [
        switches::<CopterStabilizerConfig>(),
        switches::<CopterGuidanceConfig>(),
        switches::<FailsafeConfig>(),
        switches::<CrashCheckConfig>(),
        switches::<LiftoffGuardConfig>(),
        switches::<PlaneGuidanceConfig>(),
        switches::<crate::stabilizers::plane::PlaneStabilizerConfig>(),
        switches::<crate::guidance::vtol::TransitionConfig>(),
        switches::<LiftTransitionConfig>(),
        switches::<crate::stabilizers::vtol::YawFadeConfig>(),
        switches::<OffNoseSpeedConfig>(),
        switches::<crate::guidance::vtol::ForwardThrustConfig>(),
        switches::<crate::estimation::mount::MountConfig>(),
    ]
    .concat();
    check!(all == ["FS_CRASH_CHECK", "FS_TKO_CHECK"]);
}

/// A switch over a `bool` field, `TEST_SWITCH`.
#[derive(Clone, Copy, Default)]
struct SwitchConfig {
    on: bool,
}

impl ParamTable for SwitchConfig {
    const PARAMS: &'static [Param<Self>] = &[param!(switch "TEST_SWITCH", on)];
}

/// A component holding a [`SwitchConfig`], validating nothing: only the switch check refuses.
struct Switched(SwitchConfig);

impl Configurable for Switched {
    type Config = SwitchConfig;
    fn config(&self) -> &SwitchConfig {
        &self.0
    }
    fn set_config(&mut self, config: SwitchConfig) -> Result<(), InvalidConfig> {
        self.0 = config;
        Ok(())
    }
}

/// Through the blanket `Params` impl, a switch takes 0 or 1 and refuses any other value,
/// leaving the config unchanged: a `bool` can't store it as given.
#[test]
fn a_switch_takes_only_0_or_1() {
    // (value, accepted)
    let rows = [
        (0.0, true),
        (1.0, true),
        (0.5, false),
        (2.0, false),
        (-1.0, false),
        (1.0 + f32::EPSILON, false),
        (f32::NAN, false),
        (f32::INFINITY, false),
        (f32::NEG_INFINITY, false),
    ];
    for (value, accepted) in rows {
        let mut switched = Switched(SwitchConfig { on: false });
        let result = switched.set_param("TEST_SWITCH", value);
        check!(result.is_ok() == accepted, "{value}: {result:?}");
        let expected = accepted && value == 1.0;
        check!(switched.config().on == expected, "{value}");
        check!(switched.param("TEST_SWITCH") == Some(f32::from(u8::from(expected))));
    }
    let refused = Switched(SwitchConfig::default())
        .set_param("TEST_SWITCH", 0.5)
        .unwrap_err();
    check!(refused.to_string() == "invalid param value: TEST_SWITCH must be 0 or 1");
}

/// `Param::write` stores a value only if the param takes it: a switch refuses anything but 0 or
/// 1, any param refuses NaN and ±inf, and a refused write leaves the config as it was.
#[test]
fn write_stores_only_a_value_the_param_takes() {
    let switch = &SwitchConfig::PARAMS[0];
    let trim = &TrimConfig::PARAMS[0];
    // (value, switch's result, trim's result)
    let rows = [
        (0.0, Ok(()), Ok(())),
        (1.0, Ok(()), Ok(())),
        (
            0.5,
            Err(ParamError::Invalid(InvalidConfig::new(
                "TEST_SWITCH",
                "0 or 1",
            ))),
            Ok(()),
        ),
        (
            f32::NAN,
            Err(ParamError::NotFinite),
            Err(ParamError::NotFinite),
        ),
        (
            f32::INFINITY,
            Err(ParamError::NotFinite),
            Err(ParamError::NotFinite),
        ),
        (
            f32::NEG_INFINITY,
            Err(ParamError::NotFinite),
            Err(ParamError::NotFinite),
        ),
    ];
    for (value, switch_result, trim_result) in rows {
        let mut switched = SwitchConfig { on: false };
        check!(
            switch.write(&mut switched, value) == switch_result,
            "{value}"
        );
        check!(
            switched.on == (switch_result.is_ok() && value == 1.0),
            "{value}"
        );
        let mut trimmed = TrimConfig { trim: 2.0 };
        check!(trim.write(&mut trimmed, value) == trim_result, "{value}");
        let expected_trim = if trim_result.is_ok() { value } else { 2.0 };
        check!(trimmed.trim == expected_trim, "{value}");
    }
}
