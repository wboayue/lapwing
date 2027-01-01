use std::cell::Cell;
use std::rc::Rc;

use assert2::{assert, check};

use super::*;
use crate::commanders::{
    CrashCheckConfig, CrashDisarm, EstimatorFailsafe, EstimatorFailsafeConfig, FailsafeCommander,
    FailsafeConfig, LinkedCommander,
};
use crate::estimation::EstimatorHealth;
use crate::{
    AttitudeCommand, AttitudeSetpoint, FlightRegime, LandCommand, RateCommand, Setpoint, Vec2,
    WaypointCommand,
};

const DT: f32 = 0.004;

/// Flies whatever its cell holds, counting its calls, reporting `flying` as its failsafe state,
/// and logging what it was told an outer commander flies before each call.
struct Scripted {
    command: Rc<Cell<Command>>,
    calls: Rc<Cell<u32>>,
    flying: Option<FailsafeState>,
    /// Told since the last call.
    pending: Option<ControlInput>,
    /// Per call, what it was told before it.
    told: Vec<Option<ControlInput>>,
}

impl Scripted {
    fn new(command: Rc<Cell<Command>>, calls: Rc<Cell<u32>>) -> Self {
        Self {
            command,
            calls,
            flying: None,
            pending: None,
            told: Vec::new(),
        }
    }
}

impl Commander for Scripted {
    fn next_command(&mut self, _dt: f32, _state: &VehicleState) -> Command {
        self.calls.set(self.calls.get() + 1);
        self.told.push(self.pending.take());
        self.command.get()
    }

    fn failsafe(&self) -> Option<FailsafeState> {
        self.flying
    }

    fn flown_instead(&mut self, input: ControlInput) {
        self.pending = Some(input);
    }
}

fn sticks(roll: f32, pitch: f32) -> Command {
    Command::armed(ControlInput::Attitude(AttitudeCommand {
        throttle: 0.4,
        roll,
        pitch,
        yaw: 0.0,
    }))
}

fn hold_sticks(roll: f32, pitch: f32) -> Command {
    Command::armed(ControlInput::AltitudeHold(crate::AltitudeHoldCommand {
        climb: 1.0,
        roll,
        pitch,
        yaw: 1.0,
    }))
}

fn state_at(x_m: f32, altitude_m: f32) -> VehicleState {
    VehicleState {
        position_m: [x_m, 2.0, altitude_m].into(),
        ..Default::default()
    }
}

/// A hold over a scripted inner commander flying `first`, engaged at `state_at(1, 10)`.
fn engaged(first: Command) -> (AutotuneHold<Scripted>, Rc<Cell<Command>>, Rc<Cell<u32>>) {
    let command = Rc::new(Cell::new(first));
    let calls = Rc::new(Cell::new(0));
    let inner = Scripted::new(Rc::clone(&command), Rc::clone(&calls));
    let mut hold = AutotuneHold::new(inner, AutotuneHoldConfig::default()).expect("valid");
    let state = state_at(1.0, 10.0);
    hold.next_command(DT, &state);
    hold.engage(&state);
    (hold, command, calls)
}

fn waypoint(command: &Command) -> WaypointCommand {
    let ControlInput::Waypoint(waypoint) = command.input else {
        panic!("not a hold: {command:?}");
    };
    waypoint
}

/// Engaged, it holds the position it was engaged at, armed, whatever the inner sticks' throttle,
/// and still runs the inner commander each tick.
#[test]
fn holds_where_it_was_engaged() {
    let (mut hold, _command, calls) = engaged(sticks(0.0, 0.03));
    let command = hold.next_command(DT, &state_at(4.0, 8.0));

    check!(command.arm);
    let waypoint = waypoint(&command);
    check!(waypoint.position_m == Vec2::new(1.0, 2.0));
    check!(waypoint.altitude_m == 10.0);
    check!(waypoint.cruise_speed_mps == DEFAULT_HOLD_SPEED_MPS);
    check!(calls.get() == 2);
    check!(!hold.take_override());
    check!(hold.is_engaged());
}

/// Before engaging and after releasing, the inner command flies untouched.
#[test]
fn flies_the_inner_commander_unless_engaged() {
    let command = sticks(0.2, 0.0);
    let inner = Scripted::new(Rc::new(Cell::new(command)), Rc::new(Cell::new(0)));
    let mut hold = AutotuneHold::new(inner, AutotuneHoldConfig::default()).expect("valid");
    check!(hold.next_command(DT, &state_at(0.0, 5.0)) == command);

    let (mut hold, inner_command, _) = engaged(sticks(0.0, 0.0));
    hold.release();
    inner_command.set(command);
    check!(hold.next_command(DT, &state_at(0.0, 5.0)) == command);
    check!(!hold.take_override());
}

/// The inner command takes over, once, on a disarm, a land, or a roll or pitch stick past the
/// threshold; yaw, throttle, a stick within the threshold, a NaN stick, and a waypoint don't.
#[test]
fn the_inner_commander_takes_over() {
    let land = Command::armed(ControlInput::Land(LandCommand {
        position_m: Vec2::new(5.0, 5.0),
    }));
    let rate = |roll_rate, pitch_rate| {
        Command::armed(ControlInput::Rate(RateCommand {
            throttle: 0.4,
            roll_rate,
            pitch_rate,
            yaw_rate: 0.9,
        }))
    };
    let yaw_and_throttle = Command::armed(ControlInput::Attitude(AttitudeCommand {
        throttle: 0.9,
        yaw: 1.0,
        ..Default::default()
    }));
    let rows = [
        ("disarm", Command::default(), true),
        ("land", land, true),
        ("roll stick", sticks(-0.06, 0.0), true),
        ("pitch stick", sticks(0.0, 0.06), true),
        ("roll rate stick", rate(0.06, 0.0), true),
        ("pitch rate stick", rate(0.0, -0.06), true),
        ("within the threshold", sticks(0.04, -0.04), false),
        (
            "at the threshold",
            sticks(DEFAULT_OVERRIDE_STICK, 0.0),
            false,
        ),
        ("altitude hold roll stick", hold_sticks(0.06, 0.0), true),
        ("altitude hold pitch stick", hold_sticks(0.0, -0.06), true),
        ("altitude hold climb stick", hold_sticks(0.0, 0.0), false),
        ("NaN sticks", sticks(f32::NAN, f32::NAN), false),
        ("yaw and throttle", yaw_and_throttle, false),
        ("rate yaw", rate(0.0, 0.0), false),
        (
            "waypoint",
            Command::armed(ControlInput::Waypoint(Default::default())),
            false,
        ),
    ];
    for (case, command, takes_over) in rows {
        let (mut hold, inner, _) = engaged(sticks(0.0, 0.0));
        inner.set(command);
        let flown = hold.next_command(DT, &state_at(0.0, 5.0));
        check!((flown == command) == takes_over, "{case}: {flown:?}");
        check!(hold.take_override() == takes_over, "{case}");
        check!(!hold.take_override(), "{case}: cleared");
        check!(hold.is_engaged() == !takes_over, "{case}");
    }
}

/// A lost link ends the hold: the link failsafe's fallback flies, and the run is reverted as on
/// a take-over. A link back but awaiting sticks, or none, doesn't (#1001).
#[test]
fn a_link_lost_ends_the_hold() {
    let fallback_hold = Command::armed(ControlInput::Waypoint(WaypointCommand {
        position_m: Vec2::new(7.0, 8.0),
        altitude_m: 9.0,
        ..Default::default()
    }));
    // (who flies the inner commander, ends the hold)
    let rows = [
        (Some(FailsafeState::Fallback), true),
        (Some(FailsafeState::AwaitingSticks), false),
        (Some(FailsafeState::Primary), false),
        (None, false),
    ];
    for (flying, ends) in rows {
        let (mut hold, inner, _) = engaged(sticks(0.0, 0.0));
        hold.inner_mut().flying = flying;
        inner.set(fallback_hold);
        let flown = hold.next_command(DT, &state_at(0.0, 5.0));
        check!((flown == fallback_hold) == ends, "{flying:?}: {flown:?}");
        check!(hold.take_override() == ends, "{flying:?}");
        check!(hold.is_engaged() == !ends, "{flying:?}");
    }
}

/// While engaged, the hold tells the inner commander what it flies before each of its calls, so
/// an estimator failsafe under it judges the hold (#1001); not before engaging, nor once let go.
#[test]
fn tells_the_inner_commander_what_it_flies_while_engaged() {
    let (mut hold, inner, _) = engaged(sticks(0.0, 0.0));
    let flown = hold.next_command(DT, &state_at(4.0, 8.0));
    inner.set(sticks(0.5, 0.0));
    hold.next_command(DT, &state_at(4.0, 8.0));
    hold.next_command(DT, &state_at(4.0, 8.0));
    let told = &hold.inner().told;
    check!(told.len() == 4);
    check!(told[0].is_none(), "before engaging");
    check!(told[1] == Some(flown.input));
    check!(
        told[2] == Some(flown.input),
        "the tick the pilot takes over"
    );
    check!(told[3].is_none(), "let go");
}

/// What an outer commander flies in place of the hold reaches the inner commander.
#[test]
fn forwards_what_an_outer_commander_flies() {
    let (mut hold, _inner, _) = engaged(sticks(0.0, 0.0));
    hold.release();
    hold.flown_instead(ControlInput::Land(LandCommand {
        position_m: Vec2::new(1.0, 1.0),
    }));
    hold.next_command(DT, &state_at(0.0, 5.0));
    check!(
        hold.inner().told.last()
            == Some(&Some(ControlInput::Land(LandCommand {
                position_m: Vec2::new(1.0, 1.0),
            })))
    );
}

/// The hold keeps the inner commander's regime request, so a ground station's transition isn't
/// dropped by the hold.
#[test]
fn keeps_the_inner_regime() {
    let mut command = sticks(0.0, 0.0);
    command.regime = FlightRegime::Plane;
    let (mut hold, _inner, _) = engaged(command);
    check!(hold.next_command(DT, &state_at(0.0, 5.0)).regime == FlightRegime::Plane);
}

/// A hold engaged while the inner commander was disarmed stays disarmed.
#[test]
fn never_arms_a_disarmed_vehicle() {
    let (mut hold, inner, _) = engaged(Command::default());
    inner.set(Command::armed(ControlInput::Waypoint(Default::default())));
    check!(!hold.next_command(DT, &state_at(0.0, 5.0)).arm);
}

/// `validate` rejects a non-positive or non-finite hold speed and an override stick outside
/// (0, 1].
#[test]
fn config_validation() {
    check!(AutotuneHoldConfig::default().validate() == Ok(()));
    let rows = [
        ("hold_speed_mps", 0.0, DEFAULT_OVERRIDE_STICK),
        ("hold_speed_mps", f32::NAN, DEFAULT_OVERRIDE_STICK),
        ("override_stick", 2.0, 0.0),
        ("override_stick", 2.0, 1.5),
        ("override_stick", 2.0, f32::NAN),
    ];
    for (field, hold_speed_mps, override_stick) in rows {
        let config = AutotuneHoldConfig {
            hold_speed_mps,
            override_stick,
        };
        let error = config.validate().expect_err("invalid");
        assert!(error.field == field, "{config:?}: {error:?}");
    }
    let edge = AutotuneHoldConfig {
        override_stick: 1.0,
        ..Default::default()
    };
    check!(edge.validate() == Ok(()));
}

/// The inner commander's failsafe state is the hold's, engaged or not, so the link still reports
/// who flies.
#[test]
fn reports_the_inner_failsafe_state() {
    struct Failsafe;
    impl Commander for Failsafe {
        fn next_command(&mut self, _dt: f32, _state: &VehicleState) -> Command {
            Command::default()
        }
        fn failsafe(&self) -> Option<FailsafeState> {
            Some(FailsafeState::Fallback)
        }
    }
    let mut hold = AutotuneHold::new(Failsafe, AutotuneHoldConfig::default()).expect("valid");
    check!(hold.failsafe() == Some(FailsafeState::Fallback));
    hold.engage(&state_at(0.0, 5.0));
    check!(hold.failsafe() == Some(FailsafeState::Fallback));
}

/// The inner commander's crash disarm is the hold's, either way, so the link still reports it.
#[test]
fn reports_the_inner_crash_disarm() {
    struct Crashed(bool);
    impl Commander for Crashed {
        fn next_command(&mut self, _dt: f32, _state: &VehicleState) -> Command {
            Command::default()
        }
        fn crashed(&self) -> bool {
            self.0
        }
    }
    for crashed in [false, true] {
        let hold =
            AutotuneHold::new(Crashed(crashed), AutotuneHoldConfig::default()).expect("valid");
        check!(hold.crashed() == crashed);
    }
}

/// A link whose age the test sets, flying resting sticks: centered, zero throttle.
struct Link(Rc<Cell<f32>>);

impl Commander for Link {
    fn next_command(&mut self, _dt: f32, _state: &VehicleState) -> Command {
        Command::armed(ControlInput::Attitude(AttitudeCommand::default()))
    }
}

impl LinkedCommander for Link {
    fn since_update_s(&self) -> Option<f32> {
        Some(self.0.get())
    }

    fn sync_arm(&mut self, _armed: bool) {}

    fn sync_regime(&mut self, _regime: FlightRegime) {}
}

type BoardStack =
    AutotuneHold<CrashDisarm<EstimatorFailsafe<FailsafeCommander<Link, HoldCommander>>>>;

/// The board's commander stack (the ARK FPV's and `copter-companion-realflight`'s), flying a
/// fresh link and engaged at (3, 4), 10 m, with the link's age to set.
fn board_stack() -> (BoardStack, Rc<Cell<f32>>) {
    let age_s = Rc::new(Cell::new(0.0));
    let failsafe = FailsafeCommander::new(
        Link(Rc::clone(&age_s)),
        HoldCommander::default(),
        FailsafeConfig::default(),
    )
    .expect("valid");
    let guarded =
        EstimatorFailsafe::new(failsafe, EstimatorFailsafeConfig::default()).expect("valid");
    let checked = CrashDisarm::new(guarded, CrashCheckConfig::default()).expect("valid");
    let mut hold = AutotuneHold::new(checked, AutotuneHoldConfig::default()).expect("valid");
    let state = state_at(3.0, 10.0);
    // Past the link failsafe's 1 s recovery, so the link flies.
    for _ in 0..300 {
        hold.inner_mut().update(level(), None, None, false, TRUSTED);
        hold.next_command(DT, &state);
    }
    assert!(hold.failsafe() == Some(FailsafeState::Primary));
    hold.engage(&state);
    (hold, age_s)
}

/// A level attitude setpoint at hover thrust: what the hold's tick asked for.
fn level() -> Setpoint {
    Setpoint::Attitude(AttitudeSetpoint {
        thrust: 0.5,
        ..Default::default()
    })
}

const TRUSTED: EstimatorHealth = EstimatorHealth {
    tilt: true,
    heading: true,
    vertical: true,
    horizontal: true,
};

/// On the board's stack, the estimator failsafe judges the hold: a lost position lands and a
/// lost height descends in place of the hold, and a lost link ends the hold for the link
/// failsafe's own; each lets go of the hold, so a run mid-way reverts (#1001).
#[test]
fn on_the_board_stack_a_lost_estimate_or_link_ends_the_hold() {
    let land = ControlInput::Land(LandCommand {
        position_m: Vec2::repeat(f32::NAN),
    });
    let descend = ControlInput::Descend(Default::default());
    // (what, health, link age in s, what flies once the hold lets go, latest tick it may)
    let rows = [
        (
            "position lost",
            EstimatorHealth {
                horizontal: false,
                ..TRUSTED
            },
            0.0,
            Some(land),
            // The failsafe's 1 s loss, plus a tick.
            251,
        ),
        (
            "height lost",
            EstimatorHealth {
                vertical: false,
                ..TRUSTED
            },
            0.0,
            Some(descend),
            251,
        ),
        // The link failsafe's own hold, latched where the vehicle is.
        ("link lost", TRUSTED, 2.0, None, 1),
        (
            "nothing lost",
            TRUSTED,
            0.0,
            Some(ControlInput::Waypoint(Default::default())),
            0,
        ),
    ];
    let state = state_at(3.0, 10.0);
    for (what, health, age_s, expected, latest) in rows {
        let (mut hold, age) = board_stack();
        age.set(age_s);
        let mut ticks = 0;
        let mut command = Command::default();
        while ticks < 400 && hold.is_engaged() {
            hold.inner_mut().update(level(), None, None, false, health);
            command = hold.next_command(DT, &state);
            ticks += 1;
        }
        if latest == 0 {
            check!(hold.is_engaged(), "{what}");
            check!(!hold.take_override(), "{what}");
            continue;
        }
        check!(!hold.is_engaged(), "{what}");
        check!(hold.take_override(), "{what}");
        check!(ticks <= latest, "{what}: {ticks} ticks");
        check!(command.arm, "{what}");
        match expected {
            Some(input) => {
                check!(
                    format!("{:?}", command.input) == format!("{input:?}"),
                    "{what}"
                );
            }
            None => {
                check!(hold.failsafe() == Some(FailsafeState::Fallback), "{what}");
                let waypoint = waypoint(&command);
                check!(waypoint.position_m == Vec2::new(3.0, 2.0), "{what}");
                check!(waypoint.altitude_m == 10.0, "{what}");
            }
        }
    }
}
