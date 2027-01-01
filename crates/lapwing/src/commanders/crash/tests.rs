use std::cell::Cell;
use std::rc::Rc;

use assert2::check;

use super::*;
use crate::commanders::{
    DEFAULT_LIFTOFF_HEIGHT_M, DEFAULT_LIFTOFF_MIN_LEAN_RAD, DEFAULT_LIFTOFF_TILT_ERROR_RAD,
    DEFAULT_LIFTOFF_TRIGGER_S, EstimatorFailsafeConfig, FailsafeConfig, HoldCommander,
};
use crate::math::tilt_cosine;
use crate::nalgebra::UnitQuaternion;
use crate::params::Param;
use crate::{AttitudeSetpoint, BodyRateSetpoint, ControlInput, FlightRegime, RateSetpoint};

/// 250 Hz, the flight loop's rate.
const DT: f32 = 0.004;

/// Ticks short of the default 2 s trigger, and past it, clear of `f32` rounding: 1.9 s, 2.1 s.
const SHORT_TICKS: usize = 475;
const PAST_TICKS: usize = 525;

/// Ticks past the default 1 s re-arm quiet: 1.1 s.
const QUIET_TICKS: usize = 275;

fn level() -> Setpoint {
    Setpoint::Attitude(AttitudeSetpoint::default())
}

fn rolled(roll_deg: f32) -> UnitQuaternion<f32> {
    UnitQuaternion::from_euler_angles(roll_deg.to_radians(), 0.0, 0.0)
}

/// On its back after a crash, still: RealFlight's Quail X4 lay at roll 178° (#986).
fn upside_down() -> VehicleState {
    VehicleState {
        attitude: rolled(178.0),
        ..Default::default()
    }
}

fn fresh(config: CrashCheckConfig) -> CrashDetector {
    CrashDetector::new(config).expect("valid config")
}

/// Whether `ticks` updates of `DT` with these inputs end crashed.
fn crashed_after(
    ticks: usize,
    detector: &mut CrashDetector,
    armed: bool,
    setpoint: Option<&Setpoint>,
    state: &VehicleState,
) -> bool {
    let mut crashed = false;
    for _ in 0..ticks {
        crashed = detector.update(DT, armed, setpoint, state);
    }
    crashed
}

#[test]
fn counts_from_2_s_without_a_break() {
    let mut detector = fresh(CrashCheckConfig::default());
    check!(!crashed_after(
        SHORT_TICKS,
        &mut detector,
        true,
        Some(&level()),
        &upside_down()
    ));
    check!(crashed_after(
        PAST_TICKS - SHORT_TICKS,
        &mut detector,
        true,
        Some(&level()),
        &upside_down()
    ));
}

/// A state, a setpoint, and whether 2.1 s of it reads as a crash.
struct Row {
    case: &'static str,
    armed: bool,
    config: CrashCheckConfig,
    setpoint: Option<Setpoint>,
    state: VehicleState,
    crashed: bool,
}

impl Row {
    fn new(case: &'static str, crashed: bool) -> Self {
        Self {
            case,
            armed: true,
            config: CrashCheckConfig::default(),
            setpoint: Some(level()),
            state: upside_down(),
            crashed,
        }
    }

    fn state(self, state: VehicleState) -> Self {
        Self { state, ..self }
    }

    fn setpoint(self, setpoint: Option<Setpoint>) -> Self {
        Self { setpoint, ..self }
    }

    fn check(self) {
        let mut detector = fresh(self.config);
        let crashed = crashed_after(
            PAST_TICKS,
            &mut detector,
            self.armed,
            self.setpoint.as_ref(),
            &self.state,
        );
        check!(crashed == self.crashed, "{}", self.case);
    }
}

fn attitude_target(roll_deg: f32, pitch_deg: f32) -> Option<Setpoint> {
    Some(Setpoint::Attitude(AttitudeSetpoint {
        roll_rad: roll_deg.to_radians(),
        pitch_rad: pitch_deg.to_radians(),
        ..Default::default()
    }))
}

fn moving(velocity_mps: Vec3) -> VehicleState {
    VehicleState {
        velocity_mps,
        ..upside_down()
    }
}

fn accelerating(acceleration_mps2: Vec3) -> VehicleState {
    VehicleState {
        acceleration_mps2,
        ..upside_down()
    }
}

fn at_attitude(attitude: UnitQuaternion<f32>) -> VehicleState {
    VehicleState {
        attitude,
        ..upside_down()
    }
}

/// Against the setpoint the stabilizer flies, a copter held still at its 45° tilt limit while
/// asked an absolute 80° roll isn't off its setpoint; against the 80° it would read a 35° error
/// and disarm in the air (#986).
#[test]
fn a_copter_held_at_the_tilt_limit_is_on_its_setpoint() {
    use crate::Stabilizer;
    use crate::stabilizers::copter::{CopterStabilizer, CopterStabilizerConfig};

    let asked = attitude_target(80.0, 0.0).expect("a target");
    let stabilizer = CopterStabilizer::new(CopterStabilizerConfig::default());
    let flown = stabilizer.limit_setpoint(&asked);
    let at_the_limit = VehicleState {
        attitude: rolled(45.0),
        ..Default::default()
    };
    let mut detector = fresh(CrashCheckConfig::default());
    check!(!crashed_after(
        PAST_TICKS,
        &mut detector,
        true,
        Some(&flown),
        &at_the_limit
    ));
    let mut detector = fresh(CrashCheckConfig::default());
    check!(
        crashed_after(PAST_TICKS, &mut detector, true, Some(&asked), &at_the_limit),
        "the unlimited target reads a crash"
    );
}

/// Each limit is exclusive: a tick exactly at one doesn't count, as ArduCopter's `crash_check`
/// counts only past each.
#[test]
fn a_reading_exactly_at_a_limit_doesnt_count() {
    let state = upside_down();
    let error_rad = tilt_error_rad(&level(), &state).expect("an attitude setpoint");
    let lean_rad = libm::acosf(tilt_cosine(&state.attitude).clamp(-1.0, 1.0));
    // A filter faster than a tick reads each sample as it is.
    let unfiltered = CrashCheckConfig {
        accel_filter_s: DT / 2.0,
        ..CrashCheckConfig::default()
    };
    let rows = [
        (
            "tilt error at the limit",
            CrashCheckConfig {
                max_tilt_error_rad: error_rad,
                ..CrashCheckConfig::default()
            },
            state.clone(),
        ),
        (
            "lean at the limit",
            CrashCheckConfig {
                min_lean_rad: lean_rad,
                ..CrashCheckConfig::default()
            },
            state.clone(),
        ),
        (
            "acceleration at the limit",
            unfiltered,
            accelerating(Vec3::new(DEFAULT_CRASH_MAX_ACCEL_MPS2, 0.0, 0.0)),
        ),
        (
            "speed at the limit",
            CrashCheckConfig::default(),
            moving(Vec3::new(DEFAULT_CRASH_MAX_SPEED_MPS, 0.0, 0.0)),
        ),
    ];
    for (case, config, state) in rows {
        let mut detector = fresh(config);
        check!(
            !crashed_after(PAST_TICKS, &mut detector, true, Some(&level()), &state),
            "{case}"
        );
    }
}

/// The default filter is ArduCopter's 1 Hz low-pass (`LAND_DETECTOR_ACCEL_LPF_CUTOFF`).
#[test]
fn the_default_acceleration_filter_cuts_off_at_1_hz() {
    let cutoff_hz = 1.0 / (2.0 * PI * DEFAULT_CRASH_ACCEL_FILTER_S);
    approx::assert_relative_eq!(cutoff_hz, 1.0, max_relative = 1e-6);
}

#[test]
fn each_condition_alone_keeps_it_from_counting() {
    let disabled = CrashCheckConfig {
        enabled: false,
        ..CrashCheckConfig::default()
    };
    let rows = [
        Row::new("upside down, still, asked to fly level", true),
        Row {
            armed: false,
            ..Row::new("disarmed", false)
        },
        Row {
            config: disabled,
            ..Row::new("check off", false)
        },
        Row::new("no setpoint observed", false).setpoint(None),
        Row::new("rate setpoint: acro", false)
            .setpoint(Some(Setpoint::Rate(RateSetpoint::default()))),
        Row::new("body-rate setpoint: a flip", false)
            .setpoint(Some(Setpoint::BodyRate(BodyRateSetpoint::default()))),
        // Tilt error alone: rolled past the 15° lean, the target level.
        Row::new("tilt error 29°", false).state(at_attitude(rolled(29.0))),
        Row::new("tilt error 31°", true).state(at_attitude(rolled(31.0))),
        // Lean alone: 34° and 36° off a target rolled -20°.
        Row::new("lean 14°", false)
            .state(at_attitude(rolled(14.0)))
            .setpoint(attitude_target(-20.0, 0.0)),
        Row::new("lean 16°", true)
            .state(at_attitude(rolled(16.0)))
            .setpoint(attitude_target(-20.0, 0.0)),
        Row::new("acceleration 2.5 m/s²", true).state(accelerating(Vec3::new(1.5, 2.0, 0.0))),
        Row::new("acceleration 3.5 m/s²", false).state(accelerating(Vec3::new(0.0, 2.1, 2.8))),
        Row::new("speed 9 m/s", true).state(moving(Vec3::new(0.0, 9.0, 0.0))),
        Row::new("speed 11 m/s", false).state(moving(Vec3::new(6.6, 0.0, -8.8))),
        // Heading is left out: rolled 20° facing east, the target level facing north.
        Row::new("heading off by 90°", false)
            .state(at_attitude(UnitQuaternion::from_euler_angles(
                20f32.to_radians(),
                0.0,
                core::f32::consts::FRAC_PI_2,
            )))
            .setpoint(Some(Setpoint::Attitude(AttitudeSetpoint {
                heading_rad: 0.0,
                ..Default::default()
            }))),
        Row::new("pitched over 90°", true).state(at_attitude(UnitQuaternion::from_euler_angles(
            0.0, 1.7, 0.0,
        ))),
    ];
    for row in rows {
        row.check();
    }
}

#[test]
fn reads_unreadable_inputs_as_no_crash() {
    let nan = f32::NAN;
    let inf = f32::INFINITY;
    let nan_attitude =
        UnitQuaternion::new_unchecked(crate::nalgebra::Quaternion::new(nan, 0.0, 0.0, 0.0));
    let inf_attitude =
        UnitQuaternion::new_unchecked(crate::nalgebra::Quaternion::new(0.0, inf, 0.0, 0.0));
    let mut rows = vec![
        Row::new("NaN attitude", false).state(at_attitude(nan_attitude)),
        Row::new("infinite attitude", false).state(at_attitude(inf_attitude)),
        // NaN targets are level, as the stabilizer reads them.
        Row::new("NaN roll and pitch targets: level", true).setpoint(attitude_target(nan, nan)),
        Row::new("infinite roll target", false).setpoint(attitude_target(inf, 0.0)),
        Row::new("-infinite pitch target", false).setpoint(attitude_target(0.0, -inf)),
        // An unknown speed passes, as ArduCopter's skips the test without a velocity.
        Row::new("NaN speed: unknown", true).state(moving(Vec3::new(nan, nan, 0.0))),
        Row::new("+inf speed", false).state(moving(Vec3::new(inf, 0.0, 0.0))),
        Row::new("-inf speed", false).state(moving(Vec3::new(0.0, 0.0, -inf))),
        Row::new("tilt error at 180°: exactly upside down", true).state(at_attitude(rolled(180.0))),
        Row::new("tilt error and lean at 0", false).state(at_attitude(rolled(0.0))),
    ];
    for axis in 0..3 {
        for value in [nan, inf, -inf] {
            let mut acceleration_mps2 = Vec3::zeros();
            acceleration_mps2[axis] = value;
            rows.push(
                Row::new("non-finite acceleration", false).state(accelerating(acceleration_mps2)),
            );
        }
    }
    for row in rows {
        row.check();
    }
}

#[test]
fn a_bad_dt_counts_no_time_and_leaves_the_filter() {
    for dt in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY, 0.0, -DT] {
        let mut detector = fresh(CrashCheckConfig::default());
        for _ in 0..PAST_TICKS {
            check!(
                !detector.update(dt, true, Some(&level()), &upside_down()),
                "{dt}"
            );
        }
        // A bad dt mid-count neither adds time nor starts it over.
        let mut detector = fresh(CrashCheckConfig::default());
        check!(!crashed_after(
            SHORT_TICKS,
            &mut detector,
            true,
            Some(&level()),
            &upside_down()
        ));
        let shaken = accelerating(Vec3::new(0.0, 0.0, 100.0));
        check!(!detector.update(dt, true, Some(&level()), &shaken), "{dt}");
        check!(detector.filtered_accel_mps2 == Vec3::zeros(), "{dt}");
        check!(crashed_after(
            PAST_TICKS - SHORT_TICKS,
            &mut detector,
            true,
            Some(&level()),
            &upside_down()
        ));
    }
}

#[test]
fn a_one_tick_break_starts_the_count_over() {
    let breaks = [
        ("disarmed", false, upside_down()),
        ("fast", true, moving(Vec3::new(20.0, 0.0, 0.0))),
        ("upright", true, at_attitude(rolled(0.0))),
    ];
    for (case, armed, state) in breaks {
        let mut detector = fresh(CrashCheckConfig::default());
        check!(!crashed_after(
            SHORT_TICKS,
            &mut detector,
            true,
            Some(&level()),
            &upside_down()
        ));
        check!(
            !detector.update(DT, armed, Some(&level()), &state),
            "{case}"
        );
        check!(
            !crashed_after(
                SHORT_TICKS,
                &mut detector,
                true,
                Some(&level()),
                &upside_down()
            ),
            "{case}"
        );
        check!(
            crashed_after(
                PAST_TICKS - SHORT_TICKS,
                &mut detector,
                true,
                Some(&level()),
                &upside_down()
            ),
            "{case}"
        );
    }
}

/// The filter keeps a wreck's jolt from breaking the count: RealFlight's worst on the ground
/// was 25 m/s² for a tick (#986); a steady 3.5 m/s² still does, once the filter reaches it.
#[test]
fn a_jolt_on_the_ground_doesnt_break_the_count_but_steady_shaking_does() {
    let mut detector = fresh(CrashCheckConfig::default());
    check!(!crashed_after(
        250,
        &mut detector,
        true,
        Some(&level()),
        &upside_down()
    ));
    let jolt = accelerating(Vec3::new(0.0, 0.0, 25.0));
    check!(!detector.update(DT, true, Some(&level()), &jolt));
    check!(crashed_after(
        260,
        &mut detector,
        true,
        Some(&level()),
        &upside_down()
    ));

    let mut detector = fresh(CrashCheckConfig::default());
    let shaking = accelerating(Vec3::new(0.0, 0.0, 3.5));
    check!(!crashed_after(
        2 * PAST_TICKS,
        &mut detector,
        true,
        Some(&level()),
        &shaking
    ));
}

/// The filter runs disarmed too, so a count starts from the acceleration as it is.
#[test]
fn the_filter_runs_while_disarmed() {
    let mut detector = fresh(CrashCheckConfig::default());
    let shaking = accelerating(Vec3::new(0.0, 0.0, 10.0));
    crashed_after(PAST_TICKS, &mut detector, false, Some(&level()), &shaking);
    check!(detector.filtered_accel_mps2.z > 9.9);
}

#[test]
fn validate_names_the_first_bad_field() {
    let pi = core::f32::consts::PI;
    type Set = fn(&mut CrashCheckConfig, f32);
    let angles: [(&str, Set); 3] = [
        ("max_tilt_error_rad", |c, v| c.max_tilt_error_rad = v),
        ("min_lean_rad", |c, v| c.min_lean_rad = v),
        ("max_arm_lean_rad", |c, v| c.max_arm_lean_rad = v),
    ];
    let positives: [(&str, Set); 4] = [
        ("max_accel_mps2", |c, v| c.max_accel_mps2 = v),
        ("accel_filter_s", |c, v| c.accel_filter_s = v),
        ("max_speed_mps", |c, v| c.max_speed_mps = v),
        ("trigger_s", |c, v| c.trigger_s = v),
    ];
    let valid = |set: Set, value: f32| {
        let mut config = CrashCheckConfig::default();
        set(&mut config, value);
        config.validate()
    };
    for (field, set) in angles {
        for value in [0.0, 1.0, pi] {
            check!(valid(set, value).is_ok(), "{field} = {value}");
        }
        for value in [-0.01, pi + 0.01, f32::NAN, f32::INFINITY] {
            check!(
                valid(set, value).map_err(|e| e.field) == Err(field),
                "{field} = {value}"
            );
        }
    }
    for (field, set) in positives {
        check!(valid(set, 0.01).is_ok(), "{field}");
        for value in [0.0, -1.0, f32::NAN, f32::INFINITY] {
            check!(
                valid(set, value).map_err(|e| e.field) == Err(field),
                "{field} = {value}"
            );
        }
    }
    let quiet: Set = |c, v| c.rearm_quiet_s = v;
    check!(valid(quiet, 0.0).is_ok());
    for value in [-0.01, f32::NAN, f32::INFINITY] {
        check!(valid(quiet, value).map_err(|e| e.field) == Err("rearm_quiet_s"));
    }
    check!(CrashCheckConfig::default().validate().is_ok());
    check!(
        CrashDetector::new(CrashCheckConfig {
            trigger_s: 0.0,
            ..Default::default()
        })
        .is_err()
    );
}

#[test]
fn set_config_keeps_the_old_one_when_invalid() {
    let mut detector = fresh(CrashCheckConfig::default());
    let longer = CrashCheckConfig {
        trigger_s: 3.0,
        ..CrashCheckConfig::default()
    };
    check!(detector.set_config(longer).is_ok());
    check!(*detector.config() == longer);
    let bad = CrashCheckConfig {
        trigger_s: -1.0,
        ..longer
    };
    check!(detector.set_config(bad).is_err());
    check!(*detector.config() == longer);
}

/// What the scripted inner commander asks for, shared with the test.
#[derive(Debug, Default)]
struct Script {
    arm: Cell<bool>,
    failsafe: Cell<Option<FailsafeState>>,
}

struct Scripted(Rc<Script>);

impl Commander for Scripted {
    fn next_command(&mut self, _dt: f32, _state: &VehicleState) -> Command {
        Command::new(self.0.arm.get(), ControlInput::default())
    }

    fn failsafe(&self) -> Option<FailsafeState> {
        self.0.failsafe.get()
    }
}

/// The liftoff guard off, so a copter upside down on the ground tests the crash check alone.
const UNGUARDED: LiftoffGuardConfig = LiftoffGuardConfig {
    enabled: false,
    max_tilt_error_rad: DEFAULT_LIFTOFF_TILT_ERROR_RAD,
    min_lean_rad: DEFAULT_LIFTOFF_MIN_LEAN_RAD,
    trigger_s: DEFAULT_LIFTOFF_TRIGGER_S,
    max_height_m: DEFAULT_LIFTOFF_HEIGHT_M,
};

fn scripted() -> (CrashDisarm<Scripted>, Rc<Script>) {
    let script = Rc::new(Script::default());
    let commander = CrashDisarm::new(Scripted(script.clone()), CrashCheckConfig::default())
        .and_then(|commander| commander.with_liftoff_guard(UNGUARDED))
        .expect("valid");
    (commander, script)
}

/// Flies `ticks` ticks of `state`, observing a level setpoint before each; whether the last
/// one armed.
fn fly<C: Commander>(commander: &mut CrashDisarm<C>, ticks: usize, state: &VehicleState) -> bool {
    let mut armed = false;
    for _ in 0..ticks {
        commander.observe(level());
        armed = commander.next_command(DT, state).arm;
    }
    armed
}

/// Asks to arm, level: a leaning copter is refused. The arming tick counts toward no crash.
fn arm_level(commander: &mut CrashDisarm<Scripted>, script: &Script) {
    script.arm.set(true);
    assert!(fly(commander, 1, &VehicleState::default()));
}

#[test]
fn disarms_on_a_crash_and_holds_through_a_held_arm_request() {
    let (mut commander, script) = scripted();
    arm_level(&mut commander, &script);
    check!(fly(&mut commander, SHORT_TICKS, &upside_down()));
    check!(!commander.crashed());
    check!(!fly(
        &mut commander,
        PAST_TICKS - SHORT_TICKS,
        &upside_down()
    ));
    check!(commander.crashed());
    check!(commander.holds_disarmed());
    // A request held at arm (a script's, a switch's) never re-arms it.
    check!(!fly(
        &mut commander,
        5 * PAST_TICKS,
        &VehicleState::default()
    ));
    check!(commander.crashed() && commander.holds_disarmed());
}

#[test]
fn a_fresh_arm_request_after_the_quiet_arms_and_clears_crashed() {
    let (mut commander, script) = scripted();
    arm_level(&mut commander, &script);
    fly(&mut commander, PAST_TICKS, &upside_down());
    check!(commander.crashed());

    // Dropped for less than the quiet, then back: still refused.
    script.arm.set(false);
    fly(&mut commander, QUIET_TICKS / 2, &VehicleState::default());
    script.arm.set(true);
    check!(!fly(&mut commander, 1, &VehicleState::default()));
    check!(commander.crashed());

    script.arm.set(false);
    fly(&mut commander, QUIET_TICKS, &VehicleState::default());
    check!(!commander.holds_disarmed());
    check!(commander.crashed(), "until it next arms");
    script.arm.set(true);
    check!(fly(&mut commander, 1, &VehicleState::default()));
    check!(!commander.crashed());
}

#[test]
fn a_disarm_from_the_inner_commander_passes_and_counts_nothing() {
    let (mut commander, script) = scripted();
    arm_level(&mut commander, &script);
    fly(&mut commander, SHORT_TICKS, &upside_down());
    script.arm.set(false);
    check!(!fly(&mut commander, 1, &upside_down()));
    arm_level(&mut commander, &script);
    // The count started over.
    check!(fly(&mut commander, SHORT_TICKS, &upside_down()));
    check!(!commander.crashed() && !commander.holds_disarmed());
}

#[test]
fn never_reads_a_crash_without_a_setpoint() {
    let (mut commander, script) = scripted();
    arm_level(&mut commander, &script);
    commander.setpoint = None;
    for _ in 0..2 * PAST_TICKS {
        check!(commander.next_command(DT, &upside_down()).arm);
    }
    check!(!commander.crashed());
}

#[test]
fn passes_the_inner_commanders_failsafe_and_crashed_reads_false_by_default() {
    let (mut commander, script) = scripted();
    check!(commander.failsafe().is_none());
    script.failsafe.set(Some(FailsafeState::Fallback));
    check!(commander.failsafe() == Some(FailsafeState::Fallback));
    check!(!commander.inner().crashed());
    check!(!commander.inner_mut().0.arm.get());
}

#[test]
fn set_config_takes_a_valid_config() {
    let (mut commander, _) = scripted();
    let off = CrashCheckConfig {
        enabled: false,
        ..CrashCheckConfig::default()
    };
    check!(commander.set_config(off).is_ok());
    check!(*commander.config() == off);
    check!(
        commander
            .set_config(CrashCheckConfig {
                max_speed_mps: f32::NAN,
                ..off
            })
            .is_err()
    );
    check!(*commander.config() == off);
    check!(
        CrashDisarm::new(
            Scripted(Rc::default()),
            CrashCheckConfig {
                rearm_quiet_s: -1.0,
                ..off
            }
        )
        .is_err()
    );
}

/// The crash check's names, then the liftoff guard's.
fn own_names() -> Vec<&'static str> {
    let crash = CrashCheckConfig::PARAMS.iter().map(Param::name);
    crash
        .chain(LiftoffGuardConfig::PARAMS.iter().map(Param::name))
        .collect()
}

#[test]
fn serves_its_params_after_none_from_an_inner_without_any() {
    let (commander, _) = scripted();
    let names: Vec<_> = (0..commander.param_count())
        .map(|i| commander.param_name(i).expect("in range"))
        .collect();
    check!(names == own_names());
    check!(
        names
            == [
                "FS_CRASH_CHECK",
                "FS_CRASH_ANGLE",
                "FS_CRASH_LEAN",
                "FS_CRASH_ACCEL",
                "FS_CRASH_FILT",
                "FS_CRASH_SPD",
                "FS_CRASH_TIME",
                "FS_CRASH_QUIET",
                "FS_ARM_LEAN",
                "FS_TKO_CHECK",
                "FS_TKO_ANGLE",
                "FS_TKO_LEAN",
                "FS_TKO_TIME",
                "FS_TKO_ALT"
            ]
    );
    let end = commander.param_count();
    check!(commander.param_name(end).is_none());
    check!(commander.param_at(end).is_none());
    check!(!commander.requires_disarmed(end));
}

#[test]
fn each_param_reads_and_writes_its_field() {
    // (name, value written, field read back from the config)
    type Read = fn(&CrashCheckConfig) -> f32;
    let cases: [(&str, f32, Read); 11] = [
        ("FS_CRASH_CHECK", 0.0, |c| f32::from(u8::from(c.enabled))),
        ("FS_CRASH_CHECK", 1.0, |c| f32::from(u8::from(c.enabled))),
        ("FS_CRASH_ANGLE", 45.0, |c| {
            c.max_tilt_error_rad.to_degrees()
        }),
        ("FS_CRASH_LEAN", 20.0, |c| c.min_lean_rad.to_degrees()),
        ("FS_CRASH_ACCEL", 4.0, |c| c.max_accel_mps2),
        ("FS_CRASH_FILT", 0.25, |c| c.accel_filter_s),
        ("FS_CRASH_SPD", 8.0, |c| c.max_speed_mps),
        ("FS_CRASH_TIME", 3.0, |c| c.trigger_s),
        ("FS_CRASH_QUIET", 2.5, |c| c.rearm_quiet_s),
        ("FS_CRASH_QUIET", 0.0, |c| c.rearm_quiet_s),
        ("FS_ARM_LEAN", 40.0, |c| c.max_arm_lean_rad.to_degrees()),
    ];
    for (name, value, read) in cases {
        let (mut commander, _) = scripted();
        if name == "FS_CRASH_CHECK" && value == 1.0 {
            commander.set_param(name, 0.0).expect("valid");
        }
        commander
            .set_param(name, value)
            .unwrap_or_else(|e| panic!("{name} = {value}: {e}"));
        approx::assert_relative_eq!(read(commander.config()), value, max_relative = 1e-5);
        approx::assert_relative_eq!(
            commander.param(name).expect("known"),
            value,
            max_relative = 1e-5
        );
        let index = commander.param_index(name).expect("known");
        check!(!commander.requires_disarmed(index), "{name}");
    }
}

#[test]
fn rejects_bad_writes_and_keeps_the_config() {
    let not_a_switch = ParamError::Invalid(InvalidConfig::new("FS_CRASH_CHECK", "0 or 1"));
    let bad_time = ParamError::Invalid(InvalidConfig::new("trigger_s", "positive and finite"));
    // (name, value, error)
    let cases = [
        ("FS_CRASH_CHECK", 0.5, not_a_switch),
        ("FS_CRASH_CHECK", 2.0, not_a_switch),
        ("FS_CRASH_CHECK", -1.0, not_a_switch),
        ("FS_CRASH_CHECK", f32::NAN, ParamError::NotFinite),
        ("FS_CRASH_TIME", 0.0, bad_time),
        ("FS_CRASH_TIME", f32::INFINITY, ParamError::NotFinite),
        (
            "FS_CRASH_QUIET",
            -1.0,
            ParamError::Invalid(InvalidConfig::new(
                "rearm_quiet_s",
                "non-negative and finite",
            )),
        ),
        (
            "FS_ARM_LEAN",
            181.0,
            ParamError::Invalid(InvalidConfig::new("max_arm_lean_rad", "in [0, π] rad")),
        ),
        ("FS_NO_SUCH", 1.0, ParamError::Unknown),
    ];
    for (name, value, error) in cases {
        let (mut commander, _) = scripted();
        check!(
            commander.set_param(name, value) == Err(error),
            "{name} = {value}"
        );
        check!(*commander.config() == CrashCheckConfig::default(), "{name}");
    }
    let (mut commander, _) = scripted();
    let end = commander.param_count();
    check!(commander.set_param_at(end, 1.0) == Err(ParamError::Unknown));
}

/// An inner commander with one param, changed only while disarmed.
struct WithParams {
    value: f32,
}

impl Commander for WithParams {
    fn next_command(&mut self, _dt: f32, _state: &VehicleState) -> Command {
        Command::default()
    }

    fn params(&self) -> Option<&dyn Params> {
        Some(self)
    }

    fn params_mut(&mut self) -> Option<&mut dyn Params> {
        Some(self)
    }
}

impl Params for WithParams {
    fn param_count(&self) -> usize {
        1
    }

    fn param_name(&self, index: usize) -> Option<&'static str> {
        (index == 0).then_some("INNER")
    }

    fn param_at(&self, index: usize) -> Option<f32> {
        (index == 0).then_some(self.value)
    }

    fn requires_disarmed(&self, index: usize) -> bool {
        index == 0
    }

    fn set_param_at(&mut self, index: usize, value: f32) -> Result<(), ParamError> {
        if index != 0 {
            return Err(ParamError::Unknown);
        }
        self.value = value;
        Ok(())
    }
}

#[test]
fn serves_the_inner_commanders_params_first() {
    let mut commander =
        CrashDisarm::new(WithParams { value: 1.0 }, CrashCheckConfig::default()).expect("valid");
    check!(commander.param_count() == 1 + own_names().len());
    check!(commander.param_name(0) == Some("INNER"));
    check!(commander.param_name(1) == Some("FS_CRASH_CHECK"));
    check!(commander.param_at(0) == Some(1.0));
    check!(commander.param_at(1) == Some(1.0));
    check!(commander.requires_disarmed(0));
    check!(!commander.requires_disarmed(1));
    commander.set_param_at(0, 4.0).expect("the inner's");
    check!(commander.inner().value == 4.0);
    commander.set_param_at(1, 0.0).expect("the switch");
    check!(!commander.config().enabled);
    check!(Commander::params(&commander).is_some());
    check!(Commander::params_mut(&mut commander).is_some());
}

/// A link that latches its last arm request.
struct Link(bool);

impl Commander for Link {
    fn next_command(&mut self, _dt: f32, _state: &VehicleState) -> Command {
        Command::new(self.0, ControlInput::default())
    }
}

impl LinkedCommander for Link {
    fn since_update_s(&self) -> Option<f32> {
        Some(0.0)
    }

    fn sync_arm(&mut self, armed: bool) {
        self.0 = armed;
    }

    fn sync_regime(&mut self, _regime: FlightRegime) {}
}

const TRUSTED: EstimatorHealth = EstimatorHealth {
    tilt: true,
    heading: true,
    vertical: true,
    horizontal: true,
};

/// The attitude pitched `pitch_deg` nose up.
fn pitched(pitch_deg: f32) -> UnitQuaternion<f32> {
    UnitQuaternion::from_euler_angles(0.0, pitch_deg.to_radians(), 0.0)
}

/// The level attitude with its quaternion's `part` (x, y, z, w) at `value`.
fn unreadable(part: usize, value: f32) -> UnitQuaternion<f32> {
    let mut quaternion = UnitQuaternion::identity().into_inner();
    quaternion.coords[part] = value;
    UnitQuaternion::new_unchecked(quaternion)
}

/// A copter refusing to arm past `limit_rad`.
fn arming_within(limit_rad: f32) -> CrashCheckConfig {
    CrashCheckConfig {
        max_arm_lean_rad: limit_rad,
        ..CrashCheckConfig::default()
    }
}

/// `scripted`, on `config`.
fn scripted_on(config: CrashCheckConfig) -> (CrashDisarm<Scripted>, Rc<Script>) {
    let (mut commander, script) = scripted();
    commander.set_config(config).expect("valid");
    (commander, script)
}

/// One row per attitude and limit, at rest: past the limit the arm is refused.
#[test]
fn refuses_to_arm_past_the_lean_limit() {
    let default = CrashCheckConfig::default();
    let any_lean = arming_within(PI);
    let off = CrashCheckConfig {
        enabled: false,
        ..default
    };
    let at_40 = at_attitude(rolled(40.0));
    // Each airframe's rest: a copter and a quadplane level, a tailsitter on its tail.
    let (level, on_its_tail) = (rolled(0.0), pitched(90.0));
    // (case, config, attitude, arms)
    let rows = [
        ("level", default, level, true),
        ("rolled 29°", default, rolled(29.0), true),
        ("rolled 31°", default, rolled(31.0), false),
        ("rolled -31°", default, rolled(-31.0), false),
        ("pitched 29°", default, pitched(29.0), true),
        ("pitched -31°", default, pitched(-31.0), false),
        (
            "rolled and pitched 25°: leaning 34.8°, as ArduCopter combines them",
            default,
            UnitQuaternion::from_euler_angles(25f32.to_radians(), 25f32.to_radians(), 0.0),
            false,
        ),
        (
            "level, heading south",
            default,
            UnitQuaternion::from_euler_angles(0.0, 0.0, 3.0),
            true,
        ),
        ("upside down", default, rolled(180.0), false),
        (
            "upside down, the crash check off",
            off,
            rolled(180.0),
            false,
        ),
        (
            "past a limit raised to 35°",
            arming_within(35f32.to_radians()),
            rolled(40.0),
            false,
        ),
        (
            "within a limit raised to 45°",
            arming_within(45f32.to_radians()),
            rolled(40.0),
            true,
        ),
        (
            "exactly at the limit",
            arming_within(lean_rad(&at_40)),
            rolled(40.0),
            true,
        ),
        ("level, at a limit of 0", arming_within(0.0), level, true),
        ("nose up on its tail", default, on_its_tail, false),
        (
            "nose up on its tail, any lean allowed",
            any_lean,
            on_its_tail,
            true,
        ),
        (
            "upside down, any lean allowed",
            any_lean,
            rolled(180.0),
            true,
        ),
    ];
    let mut rows = rows.to_vec();
    // An unreadable part alone, whatever the limit.
    for value in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        for part in 0..4 {
            rows.push(("unreadable", default, unreadable(part, value), false));
            rows.push((
                "unreadable, any lean",
                any_lean,
                unreadable(part, value),
                false,
            ));
        }
    }
    for (case, config, attitude, arms) in rows {
        let case = format!("{case}, {:?}", attitude.coords);
        let state = at_attitude(attitude);
        let (mut commander, script) = scripted_on(config);
        check!(!fly(&mut commander, 1, &state), "{case}: not asked");
        check!(commander.leans_too_far_to_arm() == !arms, "{case}");
        script.arm.set(true);
        check!(fly(&mut commander, 1, &state) == arms, "{case}");
        check!(commander.holds_disarmed() == !arms, "{case}");
        check!(!commander.crashed(), "{case}: refused, not crashed");
    }
}

/// A copter disarmed in the air may arm again there at any lean, as before the lean check: it
/// falls, so it accelerates, then moves fast.
#[test]
fn arms_at_any_lean_while_it_isnt_still() {
    let nan = f32::NAN;
    let inf = f32::INFINITY;
    // (case, state, arms)
    let rows = [
        ("at rest", upside_down(), false),
        ("free fall", accelerating(Vec3::new(0.0, 0.0, -9.8)), true),
        (
            "acceleration 2.5 m/s²",
            accelerating(Vec3::new(0.0, 0.0, 2.5)),
            false,
        ),
        (
            "acceleration 3.5 m/s²",
            accelerating(Vec3::new(0.0, 0.0, 3.5)),
            true,
        ),
        (
            "falling at 11 m/s",
            moving(Vec3::new(0.0, 0.0, -11.0)),
            true,
        ),
        ("9 m/s", moving(Vec3::new(0.0, 0.0, -9.0)), false),
        ("unknown speed", moving(Vec3::new(nan, nan, nan)), false),
        ("infinite speed", moving(Vec3::new(0.0, 0.0, -inf)), true),
        // The filter keeps what it last read: at rest here.
        (
            "NaN acceleration",
            accelerating(Vec3::new(nan, 0.0, 0.0)),
            false,
        ),
        (
            "infinite acceleration",
            accelerating(Vec3::new(0.0, inf, 0.0)),
            false,
        ),
    ];
    for (case, state, arms) in rows {
        let (mut commander, script) = scripted();
        // 1.1 s, for the acceleration filter to settle.
        fly(&mut commander, QUIET_TICKS, &state);
        check!(commander.leans_too_far_to_arm() == !arms, "{case}");
        script.arm.set(true);
        check!(fly(&mut commander, 1, &state) == arms, "{case}");
    }
}

/// Just disarmed, a copter may be falling and not show it yet: its lean is judged after three of
/// the acceleration filter's time constants (0.48 s by default), whatever the acceleration limit.
/// A tick without a valid `dt` or a finite acceleration counts no time.
#[test]
fn judges_the_lean_once_a_fall_would_show() {
    let nan_accel = VehicleState {
        acceleration_mps2: Vec3::new(f32::NAN, 0.0, 0.0),
        ..upside_down()
    };
    let default = CrashCheckConfig::default();
    let filter = |accel_filter_s| CrashCheckConfig {
        accel_filter_s,
        ..default
    };
    let limit = |max_accel_mps2| CrashCheckConfig {
        max_accel_mps2,
        ..default
    };
    // (case, config, seconds disarmed and leaning, dt and state of ten more ticks, judged)
    let rows = [
        ("0.1 s", default, 0.1, DT, upside_down(), false),
        ("0.4 s", default, 0.4, DT, upside_down(), false),
        ("0.6 s", default, 0.6, DT, upside_down(), true),
        (
            "0.05 s filter, 0.08 s",
            filter(0.05),
            0.08,
            DT,
            upside_down(),
            false,
        ),
        (
            "0.05 s filter, 0.2 s",
            filter(0.05),
            0.2,
            DT,
            upside_down(),
            true,
        ),
        (
            "0.5 s filter, 1.4 s",
            filter(0.5),
            1.4,
            DT,
            upside_down(),
            false,
        ),
        (
            "0.5 s filter, 1.6 s",
            filter(0.5),
            1.6,
            DT,
            upside_down(),
            true,
        ),
        (
            "limit 1 m/s², 0.6 s",
            limit(1.0),
            0.6,
            DT,
            upside_down(),
            true,
        ),
        (
            "limit 6 m/s², 0.4 s",
            limit(6.0),
            0.4,
            DT,
            upside_down(),
            false,
        ),
        ("NaN dt", default, 0.4, f32::NAN, upside_down(), false),
        (
            "infinite dt",
            default,
            0.4,
            f32::INFINITY,
            upside_down(),
            false,
        ),
        ("no dt", default, 0.4, 0.0, upside_down(), false),
        ("negative dt", default, 0.6, -0.03, upside_down(), true),
        ("NaN acceleration", default, 0.4, 0.1, nan_accel, false),
    ];
    for (case, config, leaning_s, dt, state, judged) in rows {
        let (mut commander, script) = scripted_on(config);
        // Twice: the time starts over on each disarm.
        for flight in 1..=2 {
            script.arm.set(false);
            fly(&mut commander, 6 * QUIET_TICKS, &VehicleState::default());
            arm_level(&mut commander, &script);
            script.arm.set(false);
            fly(&mut commander, (leaning_s / DT) as usize, &upside_down());
            for _ in 0..10 {
                commander.next_command(dt, &state);
            }
            let case = format!("{case}, flight {flight}");
            check!(commander.leans_too_far_to_arm() == judged, "{case}");
            script.arm.set(true);
            check!(fly(&mut commander, 1, &upside_down()) != judged, "{case}");
        }
    }
}

/// A copter the crash check disarmed on its back is refused there from the next tick, however
/// soon a fresh request comes: by the quiet while it holds, by the lean once it's over.
#[test]
fn a_crash_disarm_is_refused_without_waiting_for_a_fall() {
    for rearm_quiet_s in [0.0, 0.1, 1.0] {
        let (mut commander, script) = scripted_on(CrashCheckConfig {
            rearm_quiet_s,
            ..CrashCheckConfig::default()
        });
        arm_level(&mut commander, &script);
        fly(&mut commander, PAST_TICKS, &upside_down());
        check!(commander.crashed());
        script.arm.set(false);
        let mut ticks = 0;
        while commander.holds_disarmed() && ticks < 2 * QUIET_TICKS {
            fly(&mut commander, 1, &upside_down());
            check!(commander.leans_too_far_to_arm(), "quiet {rearm_quiet_s} s");
            ticks += 1;
        }
        script.arm.set(true);
        check!(
            !fly(&mut commander, 1, &upside_down()),
            "quiet {rearm_quiet_s} s"
        );
    }
}

/// The lean never disarms: an armed copter past it, still, flies on until the crash check's own
/// 2 s, and reports no lean meanwhile.
#[test]
fn a_lean_past_the_arming_limit_leaves_an_armed_copter_armed() {
    let (mut commander, script) = scripted();
    arm_level(&mut commander, &script);
    for _ in 0..SHORT_TICKS {
        check!(fly(&mut commander, 1, &upside_down()));
        check!(!commander.leans_too_far_to_arm());
    }
    let off = CrashCheckConfig {
        enabled: false,
        ..CrashCheckConfig::default()
    };
    commander.set_config(off).expect("valid");
    check!(fly(&mut commander, 2 * PAST_TICKS, &upside_down()));
}

/// Righting the copter doesn't arm it on a request made while it leaned, held or repeated every
/// 0.2 s; a fresh one after the quiet does.
#[test]
fn an_arm_refused_for_lean_needs_a_fresh_request_once_righted() {
    let level = VehicleState::default();
    let repeat_ticks = 50;
    for repeated in [false, true] {
        let (mut commander, script) = scripted();
        for state in [upside_down(), level.clone()] {
            for tick in 0..3 * QUIET_TICKS {
                script.arm.set(!repeated || tick % repeat_ticks == 0);
                check!(!fly(&mut commander, 1, &state), "repeated {repeated}");
            }
        }
        check!(!commander.leans_too_far_to_arm(), "righted");
        script.arm.set(false);
        fly(&mut commander, QUIET_TICKS, &level);
        script.arm.set(true);
        check!(fly(&mut commander, 1, &level), "repeated {repeated}");
    }
}

/// A crashed copter refused a fresh arm where it lies still reads crashed, and arms once righted.
#[test]
fn a_crashed_copter_is_refused_until_righted() {
    let (mut commander, script) = scripted();
    arm_level(&mut commander, &script);
    fly(&mut commander, PAST_TICKS, &upside_down());
    check!(commander.crashed());
    for (state, arms) in [(upside_down(), false), (VehicleState::default(), true)] {
        script.arm.set(false);
        fly(&mut commander, QUIET_TICKS, &state);
        check!(!commander.holds_disarmed());
        script.arm.set(true);
        check!(fly(&mut commander, 1, &state) == arms);
        check!(commander.crashed() == !arms);
    }
}

/// The lean joins the estimator failsafe's blockers, and leaves with it.
#[test]
fn names_the_lean_among_the_arm_blockers() {
    let untilted = EstimatorHealth {
        tilt: false,
        ..TRUSTED
    };
    // (case, health, state, blockers)
    let rows: [(&str, _, _, &[ArmBlocker]); 4] = [
        ("level", TRUSTED, VehicleState::default(), &[]),
        (
            "upside down",
            TRUSTED,
            upside_down(),
            &[ArmBlocker::Leaning],
        ),
        (
            "level, no tilt",
            untilted,
            VehicleState::default(),
            &[ArmBlocker::EstimatorTilt],
        ),
        (
            "upside down, no tilt",
            untilted,
            upside_down(),
            &[ArmBlocker::EstimatorTilt, ArmBlocker::Leaning],
        ),
    ];
    let guarded =
        EstimatorFailsafe::new(Scripted(Rc::default()), EstimatorFailsafeConfig::default());
    let mut commander =
        CrashDisarm::new(guarded.expect("valid"), CrashCheckConfig::default()).expect("valid");
    for (case, health, state, expected) in rows {
        commander.inner_mut().set_health(health);
        commander.next_command(DT, &state);
        let blockers: Vec<_> = commander.arm_blockers().iter().collect();
        check!(blockers == expected, "{case}");
    }
}

/// Over the board's stack, `update` drops the link's latched arm request while a crash holds
/// the vehicle disarmed, so the companion's next request is a fresh one.
#[test]
fn update_drops_a_latched_arm_request_after_a_crash() {
    let link = FailsafeCommander::new(
        Link(false),
        HoldCommander::default(),
        FailsafeConfig::default(),
    )
    .expect("valid");
    let guarded = EstimatorFailsafe::new(link, EstimatorFailsafeConfig::default()).expect("valid");
    let mut commander = CrashDisarm::new(guarded, CrashCheckConfig::default()).expect("valid");
    let tick = |commander: &mut CrashDisarm<_>, state: &VehicleState| {
        let held = commander.update(level(), None, None, false, TRUSTED);
        (held, commander.next_command(DT, state).arm)
    };
    // The link failsafe hands the fresh link control.
    for _ in 0..QUIET_TICKS {
        tick(&mut commander, &VehicleState::default());
    }
    commander.inner_mut().inner_mut().primary_mut().0 = true;
    check!(tick(&mut commander, &VehicleState::default()).1);
    let mut ticks = 0;
    while !commander.crashed() && ticks < 2 * PAST_TICKS {
        tick(&mut commander, &upside_down());
        ticks += 1;
    }
    check!(commander.crashed());
    check!(
        commander.inner().inner().primary().0,
        "latched until the next update"
    );
    check!(tick(&mut commander, &upside_down()) == (true, false));
    check!(!commander.inner().inner().primary().0, "dropped");

    // Quiet for the hold, then the companion asks again: armed.
    for _ in 0..QUIET_TICKS {
        tick(&mut commander, &VehicleState::default());
    }
    check!(!commander.holds_disarmed());
    commander.inner_mut().inner_mut().primary_mut().0 = true;
    check!(tick(&mut commander, &VehicleState::default()) == (false, true));
    check!(!commander.crashed());
}

/// The estimator failsafe's refusal holds through `update` too, with no crash.
#[test]
fn update_reports_the_estimator_failsafes_hold() {
    let link = FailsafeCommander::new(
        Link(false),
        HoldCommander::default(),
        FailsafeConfig::default(),
    )
    .expect("valid");
    let guarded = EstimatorFailsafe::new(link, EstimatorFailsafeConfig::default()).expect("valid");
    let mut commander = CrashDisarm::new(guarded, CrashCheckConfig::default()).expect("valid");
    for _ in 0..QUIET_TICKS {
        commander.update(level(), None, None, false, TRUSTED);
        commander.next_command(DT, &VehicleState::default());
    }
    // Asked to arm on an estimate it can't trust: refused, and held.
    commander.inner_mut().inner_mut().primary_mut().0 = true;
    commander.update(level(), None, None, false, EstimatorHealth::default());
    check!(!commander.next_command(DT, &VehicleState::default()).arm);
    check!(commander.update(level(), None, None, false, EstimatorHealth::default()));
    check!(!commander.holds_disarmed() && !commander.crashed());
}

/// `update` hands the link failsafe guidance's ground reading: a link lost for good on the ground
/// disarms with it, and stays armed without one (a winged vehicle) (#1047).
#[test]
fn update_hands_the_link_failsafe_the_ground_reading() {
    /// Asks to arm, last heard `.0` s ago.
    struct Quiet(f32);
    impl Commander for Quiet {
        fn next_command(&mut self, _dt: f32, _state: &VehicleState) -> Command {
            Command::new(true, ControlInput::Waypoint(Default::default()))
        }
    }
    impl LinkedCommander for Quiet {
        fn since_update_s(&self) -> Option<f32> {
            Some(self.0)
        }
        fn sync_arm(&mut self, _armed: bool) {}
        fn sync_regime(&mut self, _regime: FlightRegime) {}
    }
    const TICK_S: f32 = 0.1;
    // (guidance's reading, armed 7 s after the link was lost)
    for (landed, armed) in [(Some(true), false), (Some(false), true), (None, true)] {
        let config = FailsafeConfig::default();
        let link = FailsafeCommander::new(Quiet(0.0), HoldCommander::default(), config);
        let guard =
            EstimatorFailsafe::new(link.expect("valid"), EstimatorFailsafeConfig::default());
        let mut commander =
            CrashDisarm::new(guard.expect("valid"), CrashCheckConfig::default()).expect("valid");
        let mut fly = |since_s, ticks| {
            commander.inner_mut().inner_mut().primary_mut().0 = since_s;
            let mut armed = false;
            for _ in 0..ticks {
                commander.update(level(), landed, None, false, TRUSTED);
                armed = commander.next_command(TICK_S, &VehicleState::default()).arm;
            }
            armed
        };
        assert!(fly(0.0, 20), "{landed:?}: armed by the link");
        check!(fly(2.0, 70) == armed, "{landed:?}");
    }
}

/// `update` hands the estimator failsafe guidance's ground reading too: a waypoint without a
/// position, on the ground, lands and disarms there with it, and stays armed without (#1066).
#[test]
fn update_hands_the_estimator_failsafe_the_ground_reading() {
    const TICK_S: f32 = 0.1;
    let waypoint = Command::new(true, ControlInput::Waypoint(Default::default()));
    let lost = EstimatorHealth {
        horizontal: false,
        ..TRUSTED
    };
    // (guidance's reading, armed 4 s after the link flies)
    for (landed, armed) in [(Some(true), false), (Some(false), true), (None, true)] {
        let link = crate::testing::ConstantCommander::new(waypoint);
        let link =
            FailsafeCommander::new(link, HoldCommander::default(), FailsafeConfig::default());
        let guard =
            EstimatorFailsafe::new(link.expect("valid"), EstimatorFailsafeConfig::default());
        let mut commander =
            CrashDisarm::new(guard.expect("valid"), CrashCheckConfig::default()).expect("valid");
        let mut fly = |health, ticks| {
            let mut armed = false;
            for _ in 0..ticks {
                commander.update(level(), landed, None, false, health);
                armed = commander.next_command(TICK_S, &VehicleState::default()).arm;
            }
            armed
        };
        assert!(fly(TRUSTED, 20), "{landed:?}: armed by the link");
        check!(fly(lost, 40) == armed, "{landed:?}");
    }
}

/// `update` hands both failsafes whether a wing may carry the vehicle, and guidance's own check of
/// the ground: a land that stops descending stays armed while a wing may carry it (#1068) or the
/// check says it isn't down (#1125), and disarms without either.
#[test]
fn update_hands_both_failsafes_the_wing_and_the_ground_check() {
    const TICK_S: f32 = 0.1;
    let lost = EstimatorHealth {
        horizontal: false,
        ..TRUSTED
    };
    let land = ControlInput::Land(Default::default());
    let waypoint = ControlInput::Waypoint(Default::default());
    // (case, the link's input, the estimate): the link failsafe's land, then the estimator's.
    for (case, input, health) in [("link", land, TRUSTED), ("estimator", waypoint, lost)] {
        // (a wing may carry it, guidance's check, armed after the stop)
        for (wing_may_carry, touched_down, armed) in [
            (true, None, true),
            (false, None, false),
            (false, Some(false), true),
        ] {
            let link = crate::testing::ConstantCommander::new(Command::new(true, input));
            let link =
                FailsafeCommander::new(link, HoldCommander::default(), FailsafeConfig::default());
            let guard =
                EstimatorFailsafe::new(link.expect("valid"), EstimatorFailsafeConfig::default());
            let mut commander =
                CrashDisarm::new(guard.expect("valid"), CrashCheckConfig::default())
                    .expect("valid");
            let mut fly = |health, climb_mps, ticks| {
                let state = VehicleState {
                    velocity_mps: Vec3::new(0.0, 0.0, climb_mps),
                    ..Default::default()
                };
                let mut armed = false;
                for _ in 0..ticks {
                    commander.update(level(), None, touched_down, wing_may_carry, health);
                    armed = commander.next_command(TICK_S, &state).arm;
                }
                armed
            };
            let what = format!("{case}, wing {wing_may_carry}, check {touched_down:?}");
            assert!(fly(TRUSTED, -0.7, 20), "{what}: armed by the link");
            assert!(fly(health, -0.7, 20), "{what}: sinking");
            check!(fly(health, 0.0, 30) == armed, "{what}");
        }
    }
}
