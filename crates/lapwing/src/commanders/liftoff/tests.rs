use assert2::check;

use super::*;
use crate::commanders::{CrashCheckConfig, CrashDisarm};
use crate::nalgebra::UnitQuaternion;
use crate::params::{ParamError, Params};
use crate::testing::ConstantCommander;
use crate::{
    AttitudeSetpoint, BodyRateSetpoint, Command, Commander, ControlInput, RateSetpoint, Vec3,
};

/// 250 Hz, the flight loop's rate.
const DT: f32 = 0.004;

/// Ticks short of the default 0.1 s trigger, and past it, clear of `f32` rounding.
const SHORT_TICKS: usize = 23;
const PAST_TICKS: usize = 27;

/// A tip well past the tilt error, in degrees.
const TIPPED_DEG: f32 = 45.0;

fn target(roll_deg: f32) -> Setpoint {
    Setpoint::Attitude(AttitudeSetpoint {
        roll_rad: roll_deg.to_radians(),
        ..Default::default()
    })
}

fn idle() -> Setpoint {
    Setpoint::Attitude(AttitudeSetpoint {
        idle: true,
        ..Default::default()
    })
}

/// Rolled `roll_deg`, `height_m` up.
fn rolled_at(roll_deg: f32, height_m: f32) -> VehicleState {
    VehicleState {
        position_m: Vec3::new(0.0, 0.0, height_m),
        attitude: UnitQuaternion::from_euler_angles(roll_deg.to_radians(), 0.0, 0.0),
        ..Default::default()
    }
}

/// A guard whose copter stands level at `ground_m`, disarmed.
fn standing_at(config: LiftoffGuardConfig, ground_m: f32) -> LiftoffGuard {
    let mut guard = LiftoffGuard::new(config).expect("valid config");
    guard.update(DT, false, Some(&idle()), &rolled_at(0.0, ground_m));
    guard
}

fn standing() -> LiftoffGuard {
    standing_at(LiftoffGuardConfig::default(), 0.0)
}

/// Whether `ticks` armed ticks of these inputs end tripped.
fn tips(guard: &mut LiftoffGuard, ticks: usize, setpoint: &Setpoint, state: &VehicleState) -> bool {
    let mut tripped = false;
    for _ in 0..ticks {
        tripped = guard.update(DT, true, Some(setpoint), state);
    }
    tripped
}

#[test]
fn a_tip_trips_after_the_trigger_time() {
    let mut guard = standing();
    let tipped = rolled_at(TIPPED_DEG, 0.1);
    check!(!tips(&mut guard, SHORT_TICKS, &target(0.0), &tipped));
    check!(tips(
        &mut guard,
        PAST_TICKS - SHORT_TICKS,
        &target(0.0),
        &tipped
    ));
}

#[test]
fn each_condition_alone_keeps_it_from_tripping() {
    let on = LiftoffGuardConfig::default();
    let off = LiftoffGuardConfig {
        enabled: false,
        ..on
    };
    let rates = RateSetpoint::default();
    // (case, config, setpoint, roll in degrees, height in m, trips)
    let cases = [
        ("tipping", on, target(0.0), TIPPED_DEG, 0.1, true),
        ("either way", on, target(0.0), -TIPPED_DEG, 0.1, true),
        ("below where it stood", on, target(0.0), 45.0, -0.4, true),
        ("switched off", off, target(0.0), TIPPED_DEG, 0.1, false),
        ("under the tilt error", on, target(0.0), 29.0, 0.1, false),
        ("over the tilt error", on, target(0.0), 31.0, 0.1, true),
        ("level, asked 44°", on, target(44.0), 0.0, 0.1, false),
        ("under the lean", on, target(-44.0), 14.0, 0.1, false),
        ("over the lean", on, target(-44.0), 16.0, 0.1, true),
        ("on a leaning setpoint", on, target(45.0), 45.0, 0.1, false),
        ("clear of the ground", on, target(0.0), 45.0, 0.51, false),
        ("not yet clear of it", on, target(0.0), 45.0, 0.49, true),
        ("fallen off a ledge", on, target(0.0), 45.0, -0.51, false),
        ("rate sticks", on, Setpoint::Rate(rates), 45.0, 0.1, false),
        (
            "body rates",
            on,
            Setpoint::BodyRate(BodyRateSetpoint::default()),
            TIPPED_DEG,
            0.1,
            false,
        ),
    ];
    for (case, config, setpoint, roll_deg, height_m, trips) in cases {
        let mut guard = standing_at(config, 0.0);
        let state = rolled_at(roll_deg, height_m);
        check!(
            tips(&mut guard, PAST_TICKS, &setpoint, &state) == trips,
            "{case}"
        );
    }
}

/// The tilt limits are exclusive, as the crash check's; the height limit is the last height still
/// guarded.
#[test]
fn a_reading_exactly_at_a_limit() {
    let state = rolled_at(TIPPED_DEG, 0.5);
    let default = LiftoffGuardConfig::default();
    let error_rad = tilt_error_rad(&target(0.0), &state).expect("an attitude setpoint");
    let at_error = LiftoffGuardConfig {
        max_tilt_error_rad: error_rad,
        ..default
    };
    let at_lean = LiftoffGuardConfig {
        min_lean_rad: lean_rad(&state),
        ..default
    };
    for (case, config, trips) in [
        ("tilt error at the limit", at_error, false),
        ("lean at the limit", at_lean, false),
        ("height at the limit", default, true),
    ] {
        let mut guard = standing_at(config, 0.0);
        check!(
            tips(&mut guard, PAST_TICKS, &target(0.0), &state) == trips,
            "{case}"
        );
    }
}

#[test]
fn a_disarmed_copter_or_an_unknown_setpoint_never_trips() {
    let mut guard = standing();
    let tipped = rolled_at(TIPPED_DEG, 0.0);
    for _ in 0..PAST_TICKS {
        check!(!guard.update(DT, false, Some(&target(0.0)), &tipped));
    }
    for _ in 0..PAST_TICKS {
        check!(!guard.update(DT, true, None, &tipped));
    }
}

/// A tip reads one tick at a time as the error growing or holding; a copter closing on a new
/// setpoint, as after a stick release, never counts however far off it still is.
#[test]
fn a_copter_closing_on_its_setpoint_doesnt_trip() {
    // (roll rate in degrees per tick, trips)
    for (step_deg, trips) in [(0.5, true), (0.0, true), (-0.5, false)] {
        let mut guard = standing();
        let mut tripped = false;
        for tick in 0..PAST_TICKS {
            let state = rolled_at(60.0 + step_deg * tick as f32, 0.1);
            tripped = guard.update(DT, true, Some(&target(0.0)), &state);
        }
        check!(tripped == trips, "{step_deg}° a tick");
    }
}

#[test]
fn a_one_tick_break_starts_the_time_over() {
    let tipped = rolled_at(TIPPED_DEG, 0.1);
    let mut guard = standing();
    check!(!tips(&mut guard, SHORT_TICKS, &target(0.0), &tipped));
    check!(!tips(&mut guard, 1, &target(0.0), &rolled_at(0.0, 0.1)));
    check!(!tips(&mut guard, SHORT_TICKS, &target(0.0), &tipped));
}

#[test]
fn unreadable_inputs_never_trip() {
    let level = target(0.0);
    for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        // Height unknown while tipping, and never known at all.
        let mut guard = standing();
        check!(
            !tips(&mut guard, PAST_TICKS, &level, &rolled_at(45.0, bad)),
            "{bad}"
        );
        let mut guard = standing_at(LiftoffGuardConfig::default(), bad);
        check!(
            !tips(&mut guard, PAST_TICKS, &level, &rolled_at(45.0, bad)),
            "{bad} throughout"
        );
        let attitude =
            UnitQuaternion::new_unchecked(crate::nalgebra::Quaternion::new(bad, bad, bad, bad));
        let mut guard = standing();
        let state = VehicleState {
            attitude,
            ..Default::default()
        };
        check!(!tips(&mut guard, PAST_TICKS, &level, &state), "{bad}");
    }
    // A NaN target is level, as the stabilizer flies it.
    let mut guard = standing();
    check!(tips(
        &mut guard,
        PAST_TICKS,
        &target(f32::NAN),
        &rolled_at(45.0, 0.1)
    ));
}

/// A bad height neither ends the liftoff nor moves the ground: the guard still trips once the
/// height reads again.
#[test]
fn an_unknown_height_neither_moves_the_ground_nor_ends_the_liftoff() {
    let tipped = rolled_at(TIPPED_DEG, 10.1);
    for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        let mut guard = standing_at(LiftoffGuardConfig::default(), 10.0);
        tips(&mut guard, 1, &idle(), &rolled_at(0.0, bad));
        tips(&mut guard, 1, &target(0.0), &rolled_at(0.0, bad));
        check!(tips(&mut guard, PAST_TICKS, &target(0.0), &tipped), "{bad}");
    }
}

#[test]
fn a_bad_dt_counts_no_time() {
    let tipped = rolled_at(TIPPED_DEG, 0.1);
    for bad in [0.0, -1.0, f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        let mut guard = standing();
        for _ in 0..2 * PAST_TICKS {
            check!(
                !guard.update(bad, true, Some(&target(0.0)), &tipped),
                "{bad}"
            );
        }
        check!(!tips(&mut guard, SHORT_TICKS, &target(0.0), &tipped));
        check!(tips(
            &mut guard,
            PAST_TICKS - SHORT_TICKS,
            &target(0.0),
            &tipped
        ));
    }
}

/// The barometer drifts 3 m while the copter idles on the ground: its liftoff is still watched,
/// and the height limit counts from where the drift left it.
#[test]
fn drift_while_idling_doesnt_use_up_the_height() {
    let mut guard = standing();
    for step in 1..=30 {
        tips(&mut guard, 1, &idle(), &rolled_at(0.0, 0.1 * step as f32));
    }
    check!(tips(
        &mut guard.clone(),
        PAST_TICKS,
        &target(0.0),
        &rolled_at(TIPPED_DEG, 3.4)
    ));
    check!(!tips(
        &mut guard,
        PAST_TICKS,
        &target(0.0),
        &rolled_at(TIPPED_DEG, 3.6)
    ));
}

/// Once clear of the ground the guard is done until the next arming: not back low, and not
/// after idling there (a landing, or a throttle cut in the air).
#[test]
fn guards_one_liftoff_per_arming() {
    let tipped = rolled_at(TIPPED_DEG, 0.1);
    let mut guard = standing();
    tips(&mut guard, 1, &target(0.0), &rolled_at(0.0, 0.6));
    check!(!tips(&mut guard, PAST_TICKS, &target(0.0), &tipped));
    tips(&mut guard, 1, &idle(), &rolled_at(0.0, 0.0));
    check!(!tips(&mut guard, PAST_TICKS, &target(0.0), &tipped));

    guard.update(DT, false, Some(&idle()), &rolled_at(0.0, 0.0));
    check!(tips(&mut guard, PAST_TICKS, &target(0.0), &tipped));
}

/// A climb flown with the guard off, or on body rates, still ends the liftoff.
#[test]
fn a_climb_it_doesnt_judge_still_ends_the_liftoff() {
    let tipped = rolled_at(TIPPED_DEG, 0.1);
    let rates = Setpoint::BodyRate(BodyRateSetpoint::default());
    let mut guard = standing();
    tips(&mut guard, 1, &rates, &rolled_at(0.0, 0.6));
    check!(!tips(&mut guard, PAST_TICKS, &target(0.0), &tipped));

    let off = LiftoffGuardConfig {
        enabled: false,
        ..LiftoffGuardConfig::default()
    };
    let mut guard = standing_at(off, 0.0);
    tips(&mut guard, 1, &target(0.0), &rolled_at(0.0, 0.6));
    guard
        .set_config(LiftoffGuardConfig::default())
        .expect("valid");
    check!(!tips(&mut guard, PAST_TICKS, &target(0.0), &tipped));
}

#[test]
fn validate_names_the_first_bad_field() {
    type Set = fn(&mut LiftoffGuardConfig, f32);
    let angle = "in [0, π] rad";
    let positive = "positive and finite";
    // (field, setter, requirement, a value outside it, one inside it)
    let cases: [(&str, Set, &str, f32, f32); 6] = [
        (
            "max_tilt_error_rad",
            |c, v| c.max_tilt_error_rad = v,
            angle,
            3.2,
            3.1,
        ),
        (
            "max_tilt_error_rad",
            |c, v| c.max_tilt_error_rad = v,
            angle,
            -0.1,
            0.0,
        ),
        ("min_lean_rad", |c, v| c.min_lean_rad = v, angle, 3.2, 3.1),
        ("min_lean_rad", |c, v| c.min_lean_rad = v, angle, -0.1, 0.0),
        ("trigger_s", |c, v| c.trigger_s = v, positive, 0.0, 0.01),
        (
            "max_height_m",
            |c, v| c.max_height_m = v,
            positive,
            0.0,
            0.01,
        ),
    ];
    for (field, set, requirement, bad, good) in cases {
        for value in [bad, f32::NAN, f32::INFINITY] {
            let mut config = LiftoffGuardConfig::default();
            set(&mut config, value);
            check!(
                config.validate() == Err(InvalidConfig::new(field, requirement)),
                "{field} = {value}"
            );
            check!(LiftoffGuard::new(config).is_err(), "{field} = {value}");
            let mut guard = standing();
            check!(guard.set_config(config).is_err(), "{field} = {value}");
            check!(*guard.config() == LiftoffGuardConfig::default());
        }
        let mut config = LiftoffGuardConfig::default();
        set(&mut config, good);
        check!(config.validate() == Ok(()), "{field} = {good}");
        let mut guard = standing();
        check!(guard.set_config(config).is_ok());
        check!(*guard.config() == config, "{field} = {good}");
    }
}

/// Asks to arm while `.0`.
struct Asks(bool);

impl Commander for Asks {
    fn next_command(&mut self, _dt: f32, _state: &VehicleState) -> Command {
        Command::new(self.0, ControlInput::default())
    }
}

/// Flies `ticks` ticks of `state` toward level; whether the last one armed.
fn fly(commander: &mut CrashDisarm<Asks>, ticks: usize, state: &VehicleState) -> bool {
    let mut armed = false;
    for _ in 0..ticks {
        commander.observe(target(0.0));
        armed = commander.next_command(DT, state).arm;
    }
    armed
}

/// The commander acts on a tip as on a crash: disarmed through a held request, armed again by
/// a fresh one after `FS_CRASH_QUIET` (1 s).
#[test]
fn a_tip_disarms_until_a_fresh_arm_request() {
    let quiet_ticks = 275; // 1.1 s
    let mut commander = CrashDisarm::new(Asks(false), CrashCheckConfig::default()).expect("valid");
    fly(&mut commander, 1, &rolled_at(0.0, 0.0));
    commander.inner_mut().0 = true;
    check!(fly(&mut commander, 1, &rolled_at(0.0, 0.0)));
    check!(!commander.crashed());
    // The tick that reads the tip is the first disarmed.
    for _ in 0..PAST_TICKS {
        let armed = fly(&mut commander, 1, &rolled_at(45.0, 0.1));
        check!(armed != commander.crashed());
    }
    check!(commander.crashed() && commander.holds_disarmed());
    check!(!fly(&mut commander, 2 * quiet_ticks, &rolled_at(0.0, 0.0)));

    commander.inner_mut().0 = false;
    fly(&mut commander, quiet_ticks, &rolled_at(0.0, 0.0));
    commander.inner_mut().0 = true;
    check!(fly(&mut commander, 1, &rolled_at(0.0, 0.0)));
    check!(!commander.crashed());
}

/// Each param writes its field and reads back, through the commander that serves them; a bad
/// value is refused and changes nothing.
#[test]
fn its_params_read_and_write_through_the_crash_disarm() {
    type Read = fn(&LiftoffGuardConfig) -> f32;
    // (name, value written, field read back, a value refused)
    let cases: [(&str, f32, Read, f32); 5] = [
        ("FS_TKO_CHECK", 0.0, |c| f32::from(u8::from(c.enabled)), 0.5),
        (
            "FS_TKO_ANGLE",
            40.0,
            |c| c.max_tilt_error_rad.to_degrees(),
            181.0,
        ),
        ("FS_TKO_LEAN", 20.0, |c| c.min_lean_rad.to_degrees(), -1.0),
        ("FS_TKO_TIME", 0.2, |c| c.trigger_s, 0.0),
        ("FS_TKO_ALT", 1.0, |c| c.max_height_m, 0.0),
    ];
    let inner = || ConstantCommander::new(Command::default());
    for (name, value, read, bad) in cases {
        let mut commander = CrashDisarm::new(inner(), CrashCheckConfig::default()).expect("valid");
        let refused = commander.set_param(name, bad);
        check!(matches!(refused, Err(ParamError::Invalid(_))), "{name}");
        check!(*commander.liftoff_config() == LiftoffGuardConfig::default());
        commander.set_param(name, value).expect("valid");
        approx::assert_relative_eq!(read(commander.liftoff_config()), value, max_relative = 1e-5);
        approx::assert_relative_eq!(
            commander.param(name).expect("known"),
            value,
            max_relative = 1e-5
        );
        let index = commander.param_index(name).expect("known");
        check!(!commander.requires_disarmed(index), "{name}");
        check!(*commander.config() == CrashCheckConfig::default());
    }
}
