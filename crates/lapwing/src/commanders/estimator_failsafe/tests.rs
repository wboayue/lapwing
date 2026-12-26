use std::cell::Cell;
use std::rc::Rc;

use assert2::{assert, check};

use super::*;
use crate::commanders::{FailsafeConfig, HoldCommander};
use crate::{
    AltitudeHoldCommand, AttitudeCommand, ControlMode, FlightRegime, Vec3, WaypointCommand,
};

const DT: f32 = 0.1;

/// Ticks the default 1 s loss takes, clear of rounding.
const LOST_TICKS: usize = 11;

/// Ticks the default 1 s re-arm quiet takes, clear of rounding.
const QUIET_TICKS: usize = 11;

const TRUSTED: EstimatorHealth = EstimatorHealth {
    tilt: true,
    heading: true,
    vertical: true,
    horizontal: true,
};

/// What the scripted inner commander asks for, shared with the test.
#[derive(Debug)]
struct Script {
    arm: Cell<bool>,
    input: Cell<ControlInput>,
    /// Who flies the inner commander, as its `failsafe` reports.
    flying: Cell<Option<FailsafeState>>,
    ticks: Cell<u32>,
}

struct Scripted(Rc<Script>);

impl Commander for Scripted {
    fn next_command(&mut self, _dt: f32, _state: &VehicleState) -> Command {
        self.0.ticks.set(self.0.ticks.get() + 1);
        Command::new(self.0.arm.get(), self.0.input.get())
    }

    fn failsafe(&self) -> Option<FailsafeState> {
        self.0.flying.get()
    }
}

fn hover() -> ControlInput {
    ControlInput::AltitudeHold(AltitudeHoldCommand::default())
}

fn waypoint() -> ControlInput {
    ControlInput::Waypoint(WaypointCommand::default())
}

/// A waypoint at no position: hold the altitude, level.
fn hold_altitude() -> ControlInput {
    ControlInput::Waypoint(WaypointCommand {
        position_m: Vec2::repeat(f32::NAN),
        ..Default::default()
    })
}

/// A land at (3, 4).
fn land_at_a_position() -> ControlInput {
    ControlInput::Land(LandCommand {
        position_m: Vec2::new(3.0, 4.0),
    })
}

/// A land where the vehicle is, level.
fn land_level() -> ControlInput {
    ControlInput::Land(LandCommand {
        position_m: Vec2::repeat(f32::NAN),
    })
}

/// The failsafe's descend, no thrust cut.
fn descend() -> ControlInput {
    ControlInput::Descend(DescendCommand::default())
}

/// A failsafe over a commander asking to arm and fly `input`, and the script to change it.
fn failsafe_over(input: ControlInput) -> (EstimatorFailsafe<Scripted>, Rc<Script>) {
    let script = Rc::new(Script {
        arm: Cell::new(true),
        input: Cell::new(input),
        flying: Cell::new(Some(FailsafeState::Primary)),
        ticks: Cell::new(0),
    });
    let failsafe = EstimatorFailsafe::new(
        Scripted(Rc::clone(&script)),
        EstimatorFailsafeConfig::default(),
    )
    .expect("valid config");
    (failsafe, script)
}

/// A vehicle at 10 m over (3, 4), still.
fn hovering() -> VehicleState {
    VehicleState {
        position_m: Vec3::new(3.0, 4.0, 10.0),
        ..Default::default()
    }
}

/// Runs `ticks` ticks on `health` in `state`, returning the last command.
fn run(
    failsafe: &mut EstimatorFailsafe<Scripted>,
    health: EstimatorHealth,
    state: &VehicleState,
    ticks: usize,
) -> Command {
    failsafe.set_health(health);
    let mut command = Command::default();
    for _ in 0..ticks {
        command = failsafe.next_command(DT, state);
    }
    command
}

/// `TRUSTED` with the part `lose` clears untrusted.
fn losing(lose: fn(&mut EstimatorHealth)) -> EstimatorHealth {
    let mut health = TRUSTED;
    lose(&mut health);
    health
}

#[test]
fn arms_only_on_what_arming_requires() {
    let no_position = losing(|h| h.horizontal = false);
    // (what, health, arms)
    let rows = [
        ("nothing trusted", EstimatorHealth::default(), false),
        (
            "no tilt",
            losing(|h| (h.tilt, h.horizontal) = (false, false)),
            false,
        ),
        (
            "no heading",
            losing(|h| (h.heading, h.horizontal) = (false, false)),
            false,
        ),
        (
            "no height",
            losing(|h| (h.vertical, h.horizontal) = (false, false)),
            false,
        ),
        ("no position", no_position, true),
        ("everything", TRUSTED, true),
    ];
    for (what, health, arms) in rows {
        let (mut failsafe, _) = failsafe_over(hover());
        check!(
            run(&mut failsafe, health, &hovering(), 1).arm == arms,
            "{what}"
        );
    }
}

#[test]
fn reports_each_part_arming_requires_that_is_untrusted_as_a_blocker() {
    use ArmBlocker::{EstimatorHeading, EstimatorHorizontal, EstimatorTilt, EstimatorVertical};
    let all_required = EstimatorFailsafeConfig {
        arm_requires: TRUSTED,
        ..EstimatorFailsafeConfig::default()
    };
    let default = EstimatorFailsafeConfig::default();
    // (what, config, health, blockers)
    let rows: [(
        &str,
        EstimatorFailsafeConfig,
        EstimatorHealth,
        &[ArmBlocker],
    ); 9] = [
        ("ready", default, TRUSTED, &[]),
        (
            "ready without a position",
            default,
            losing(|h| h.horizontal = false),
            &[],
        ),
        (
            "no tilt",
            default,
            losing(|h| h.tilt = false),
            &[EstimatorTilt],
        ),
        (
            "no heading",
            default,
            losing(|h| h.heading = false),
            &[EstimatorHeading],
        ),
        (
            "no height",
            default,
            losing(|h| h.vertical = false),
            &[EstimatorVertical],
        ),
        (
            "nothing trusted",
            default,
            EstimatorHealth::default(),
            &[EstimatorTilt, EstimatorHeading, EstimatorVertical],
        ),
        (
            "no position, required",
            all_required,
            losing(|h| h.horizontal = false),
            &[EstimatorHorizontal],
        ),
        (
            "nothing trusted, all required",
            all_required,
            EstimatorHealth::default(),
            &[
                EstimatorTilt,
                EstimatorHeading,
                EstimatorVertical,
                EstimatorHorizontal,
            ],
        ),
        (
            "nothing required",
            EstimatorFailsafeConfig {
                arm_requires: EstimatorHealth::default(),
                ..default
            },
            EstimatorHealth::default(),
            &[],
        ),
    ];
    for (what, config, health, expected) in rows {
        let script = Rc::new(Script {
            arm: Cell::new(true),
            input: Cell::new(hover()),
            flying: Cell::new(None),
            ticks: Cell::new(0),
        });
        let mut failsafe =
            EstimatorFailsafe::new(Scripted(Rc::clone(&script)), config).expect("valid config");
        failsafe.set_health(health);
        let blockers: Vec<_> = failsafe.arm_blockers().iter().collect();
        check!(blockers == expected, "{what}");
        // What blocks is what refuses.
        let arms = failsafe.next_command(DT, &hovering()).arm;
        check!(arms == expected.is_empty(), "{what}");
    }
}

#[test]
fn an_arm_request_before_the_estimate_is_trusted_is_refused_until_asked_again() {
    let (mut failsafe, script) = failsafe_over(waypoint());
    check!(!run(&mut failsafe, EstimatorHealth::default(), &hovering(), 20).arm);
    check!(
        script.ticks.get() == 20,
        "the inner commander runs while held"
    );
    check!(failsafe.holds_disarmed());
    check!(
        !run(&mut failsafe, TRUSTED, &hovering(), 5).arm,
        "trusted, but the request came before"
    );
    script.arm.set(false);
    run(&mut failsafe, TRUSTED, &hovering(), 1);
    check!(!failsafe.holds_disarmed());
    script.arm.set(true);
    check!(run(&mut failsafe, TRUSTED, &hovering(), 1).arm);
    // Untrusted again: still armed, descending rather than disarming.
    check!(run(&mut failsafe, EstimatorHealth::default(), &hovering(), 20).arm);
    check!(failsafe.is_descending());
}

/// A link that latches its last arm request until a disarm or a sync, always fresh.
struct LatchingLink {
    arm: bool,
}

impl Commander for LatchingLink {
    fn next_command(&mut self, _dt: f32, _state: &VehicleState) -> Command {
        Command::new(self.arm, waypoint())
    }
}

impl LinkedCommander for LatchingLink {
    fn since_update_s(&self) -> Option<f32> {
        Some(0.0)
    }

    fn sync_arm(&mut self, armed: bool) {
        self.arm = armed;
    }

    fn sync_regime(&mut self, _regime: FlightRegime) {}
}

type LinkFailsafe = EstimatorFailsafe<FailsafeCommander<LatchingLink, HoldCommander>>;

/// Ticks for the link failsafe to hand a fresh link control, clear of rounding.
const TAKEOVER_TICKS: usize = 20;

/// A failsafe over a disarmed link that flies, the estimate trusted; the test then sets the
/// link's arm request.
fn failsafe_over_a_link() -> LinkFailsafe {
    let link = FailsafeCommander::new(
        LatchingLink { arm: false },
        HoldCommander::default(),
        FailsafeConfig::default(),
    )
    .expect("valid config");
    let mut failsafe =
        EstimatorFailsafe::new(link, EstimatorFailsafeConfig::default()).expect("valid config");
    run_link(&mut failsafe, TRUSTED, TAKEOVER_TICKS);
    assert!(failsafe.inner().failsafe() == Some(FailsafeState::Primary));
    failsafe.inner_mut().primary_mut().arm = true;
    failsafe
}

/// Runs `ticks` ticks on `health` as a host does, `update_health` first, returning the last
/// command and whether the last tick began held disarmed.
fn run_link(failsafe: &mut LinkFailsafe, health: EstimatorHealth, ticks: usize) -> (Command, bool) {
    let mut last = (Command::default(), false);
    for _ in 0..ticks {
        let held = failsafe.update_health(health);
        last = (failsafe.next_command(DT, &hovering()), held);
    }
    last
}

#[test]
fn update_health_drops_the_latched_arm_request_only_while_held_disarmed() {
    // (case, health, held, the link's request after the tick's update_health)
    let cases = [
        (
            "untrusted: refused, held, dropped",
            EstimatorHealth::default(),
            true,
            false,
        ),
        ("trusted: armed, kept", TRUSTED, false, true),
    ];
    for (case, health, held, latched) in cases {
        let mut failsafe = failsafe_over_a_link();
        let (command, _) = run_link(&mut failsafe, health, 1);
        check!(command.arm == !held, "{case}");
        check!(failsafe.update_health(health) == held, "{case}");
        check!(failsafe.inner().primary().arm == latched, "{case}");
    }
}

#[test]
fn update_health_sets_the_health_for_the_coming_tick() {
    let mut failsafe = failsafe_over_a_link();
    failsafe.update_health(TRUSTED);
    check!(failsafe.arm_blockers().is_empty());
    failsafe.update_health(EstimatorHealth::default());
    check!(!failsafe.arm_blockers().is_empty());
}

/// The drop ends the hold on the tick it's made, so the link's next request arms on a trusted
/// estimate, without the companion first sending a disarm.
#[test]
fn a_link_arm_request_after_a_refusal_arms_once_the_estimate_is_trusted() {
    let mut failsafe = failsafe_over_a_link();
    check!(!run_link(&mut failsafe, EstimatorHealth::default(), 1).0.arm);
    let (command, held) = run_link(&mut failsafe, TRUSTED, 1);
    check!(held, "began held: the request dropped");
    check!(!command.arm);
    check!(!failsafe.holds_disarmed(), "the hold ended on that tick");

    failsafe.inner_mut().primary_mut().arm = true;
    let (command, held) = run_link(&mut failsafe, TRUSTED, 1);
    check!(!held);
    check!(command.arm);
}

#[test]
fn reacts_to_a_lost_part_the_flight_needs() {
    let without_a_position = land_level();
    // (what, input, health, what it flies after the loss)
    let rows = [
        (
            "height, holding altitude",
            hover(),
            losing(|h| h.vertical = false),
            descend(),
        ),
        (
            "height, on a waypoint",
            waypoint(),
            losing(|h| h.vertical = false),
            descend(),
        ),
        (
            "height, on a land",
            land_level(),
            losing(|h| h.vertical = false),
            descend(),
        ),
        (
            "height and position, on a waypoint",
            waypoint(),
            losing(|h| (h.vertical, h.horizontal) = (false, false)),
            descend(),
        ),
        (
            "height, on attitude sticks",
            ControlInput::Attitude(AttitudeCommand::default()),
            losing(|h| h.vertical = false),
            ControlInput::Attitude(AttitudeCommand::default()),
        ),
        (
            "position, on a waypoint",
            waypoint(),
            losing(|h| h.horizontal = false),
            without_a_position,
        ),
        (
            "position, on a land at one",
            land_at_a_position(),
            losing(|h| h.horizontal = false),
            without_a_position,
        ),
        (
            "position, holding altitude",
            hover(),
            losing(|h| h.horizontal = false),
            hover(),
        ),
        (
            "position, on a waypoint without one",
            hold_altitude(),
            losing(|h| h.horizontal = false),
            hold_altitude(),
        ),
        ("tilt", hover(), losing(|h| h.tilt = false), hover()),
        (
            "heading",
            waypoint(),
            losing(|h| h.heading = false),
            waypoint(),
        ),
    ];
    for (what, input, health, expected) in rows {
        let (mut failsafe, _) = failsafe_over(input);
        run(&mut failsafe, TRUSTED, &hovering(), 1);
        let command = run(&mut failsafe, health, &hovering(), LOST_TICKS - 2);
        check!(
            format!("{:?}", command.input) == format!("{input:?}"),
            "{what}: before the loss has lasted"
        );
        let command = run(&mut failsafe, health, &hovering(), 2);
        check!(command.arm, "{what}");
        check!(
            format!("{:?}", command.input) == format!("{expected:?}"),
            "{what}"
        );
        let reacts = format!("{expected:?}") != format!("{input:?}");
        let descends = expected == descend();
        check!(failsafe.is_landing() == (reacts && !descends), "{what}");
        check!(failsafe.is_descending() == descends, "{what}");
    }
}

#[test]
fn a_loss_shorter_than_the_limit_lands_nothing() {
    let (mut failsafe, _) = failsafe_over(waypoint());
    run(&mut failsafe, TRUSTED, &hovering(), 1);
    let no_position = losing(|h| h.horizontal = false);
    for _ in 0..3 {
        run(&mut failsafe, no_position, &hovering(), LOST_TICKS - 3);
        run(&mut failsafe, TRUSTED, &hovering(), 1);
    }
    check!(!failsafe.is_landing());
}

#[test]
fn the_land_runs_to_touchdown_then_holds_disarmed_until_the_request_drops() {
    let (mut failsafe, script) = failsafe_over(waypoint());
    run(&mut failsafe, TRUSTED, &hovering(), 1);
    run(
        &mut failsafe,
        losing(|h| h.horizontal = false),
        &hovering(),
        LOST_TICKS,
    );
    assert!(failsafe.is_landing());
    // Trusted again: the land carries on.
    let descending = VehicleState {
        velocity_mps: Vec3::new(0.0, 0.0, -0.7),
        ..hovering()
    };
    let command = run(&mut failsafe, TRUSTED, &descending, 10);
    check!(command.arm && command.input.mode() == ControlMode::Land);
    let command = run(&mut failsafe, TRUSTED, &hovering(), 20);
    check!(!command.arm, "touched down");
    check!(!failsafe.is_landing());
    // The request still stands: held disarmed, until it stays dropped and comes back.
    check!(!run(&mut failsafe, TRUSTED, &hovering(), 5).arm);
    check!(failsafe.holds_disarmed());
    script.arm.set(false);
    run(&mut failsafe, TRUSTED, &hovering(), QUIET_TICKS);
    script.arm.set(true);
    let command = run(&mut failsafe, TRUSTED, &hovering(), 1);
    check!(command.arm && command.input == waypoint());
}

/// A failsafe whose land has just touched down and disarmed, the inner commander still asking
/// to arm and fly a waypoint.
fn touched_down() -> (EstimatorFailsafe<Scripted>, Rc<Script>) {
    let (mut failsafe, script) = failsafe_over(waypoint());
    run(&mut failsafe, TRUSTED, &hovering(), 1);
    run(
        &mut failsafe,
        losing(|h| h.horizontal = false),
        &hovering(),
        LOST_TICKS,
    );
    assert!(failsafe.is_landing());
    let descending = VehicleState {
        velocity_mps: Vec3::new(0.0, 0.0, -0.7),
        ..hovering()
    };
    run(&mut failsafe, TRUSTED, &descending, 10);
    let command = run(&mut failsafe, TRUSTED, &hovering(), 20);
    assert!(!command.arm && failsafe.holds_disarmed(), "touched down");
    (failsafe, script)
}

/// A health held for a number of ticks, with the inner commander's arm request.
type Step = (EstimatorHealth, usize, bool);

/// A companion that keeps repeating its arm request (#925) never re-arms the landed vehicle:
/// only a request after `rearm_quiet_s` without one does, as ArduPilot needs a mode change
/// out of land (`ModeLand::allows_arming`).
#[test]
fn re_arms_after_a_touchdown_only_on_a_request_after_the_quiet() {
    let heading_lost = losing(|h| h.heading = false);
    let every_other_tick = [(TRUSTED, 1, false), (TRUSTED, 1, true)].repeat(25);
    // (case, each step's health, ticks, and arm request; whether the last tick arms)
    let rows: [(&str, &[Step], bool); 6] = [
        ("requested throughout", &[(TRUSTED, 50, true)], false),
        ("requested every other tick", &every_other_tick, false),
        (
            "dropped 0.9 s",
            &[(TRUSTED, 9, false), (TRUSTED, 1, true)],
            false,
        ),
        (
            "dropped 0.9 s twice, a request between",
            &[
                (TRUSTED, 9, false),
                (TRUSTED, 1, true),
                (TRUSTED, 9, false),
                (TRUSTED, 1, true),
            ],
            false,
        ),
        (
            "requested on an estimate arming refuses, then dropped a tick",
            &[
                (heading_lost, 5, true),
                (TRUSTED, 1, false),
                (TRUSTED, 1, true),
            ],
            false,
        ),
        (
            "dropped 1.1 s",
            &[(TRUSTED, QUIET_TICKS, false), (TRUSTED, 1, true)],
            true,
        ),
    ];
    for (case, steps, arms) in rows {
        let (mut failsafe, script) = touched_down();
        let mut command = Command::default();
        for &(health, ticks, arm) in steps {
            script.arm.set(arm);
            command = run(&mut failsafe, health, &hovering(), ticks);
        }
        check!(command.arm == arms, "{case}");
        check!(failsafe.holds_disarmed() == !arms, "{case}");
    }
}

#[test]
fn the_pilot_ends_the_land_in_a_mode_that_needs_no_position() {
    let attitude = ControlInput::Attitude(AttitudeCommand::default());
    let primary = Some(FailsafeState::Primary);
    // (what, who flies, what they fly, ends the land)
    let rows = [
        ("an altitude hold", primary, hover(), true),
        ("a waypoint at no position", primary, hold_altitude(), true),
        ("attitude, no failsafe", None, attitude, true),
        ("a land at no position", primary, land_level(), true),
        ("a waypoint to a position", primary, waypoint(), false),
        ("a land at a position", primary, land_at_a_position(), false),
        (
            "the fallback's hold at no position",
            Some(FailsafeState::Fallback),
            hold_altitude(),
            false,
        ),
        (
            "the fallback, awaiting sticks",
            Some(FailsafeState::AwaitingSticks),
            hover(),
            false,
        ),
    ];
    let no_position = losing(|h| h.horizontal = false);
    for (what, flying, input, ends) in rows {
        let (mut failsafe, script) = failsafe_over(waypoint());
        run(&mut failsafe, TRUSTED, &hovering(), 1);
        run(&mut failsafe, no_position, &hovering(), LOST_TICKS);
        assert!(failsafe.is_landing(), "{what}");
        script.flying.set(flying);
        script.input.set(input);
        let command = run(&mut failsafe, no_position, &hovering(), 1);
        check!(command.arm, "{what}");
        check!(failsafe.is_landing() == !ends, "{what}");
        let flies = if ends { input } else { land_level() };
        // Debug, since NaN never equals itself.
        check!(
            format!("{:?}", command.input) == format!("{flies:?}"),
            "{what}"
        );
    }
}

#[test]
fn a_waypoint_after_the_pilot_ends_the_land_lands_again_on_a_lost_position() {
    let (mut failsafe, script) = failsafe_over(waypoint());
    run(&mut failsafe, TRUSTED, &hovering(), 1);
    let no_position = losing(|h| h.horizontal = false);
    run(&mut failsafe, no_position, &hovering(), LOST_TICKS);
    script.input.set(hover());
    run(&mut failsafe, no_position, &hovering(), 1);
    assert!(!failsafe.is_landing());
    script.input.set(waypoint());
    run(&mut failsafe, no_position, &hovering(), LOST_TICKS - 2);
    check!(!failsafe.is_landing(), "before the loss has lasted");
    run(&mut failsafe, no_position, &hovering(), 2);
    check!(failsafe.is_landing());
}

#[test]
fn a_disarm_is_honored_while_descending_and_ends_the_descend() {
    let (mut failsafe, script) = failsafe_over(waypoint());
    run(&mut failsafe, TRUSTED, &hovering(), 1);
    run(
        &mut failsafe,
        EstimatorHealth::default(),
        &hovering(),
        LOST_TICKS,
    );
    assert!(failsafe.is_descending());
    script.arm.set(false);
    check!(!run(&mut failsafe, EstimatorHealth::default(), &hovering(), 1).arm);
    check!(!failsafe.is_descending());
}

#[test]
fn passes_the_inner_failsafe_state_through() {
    let (mut failsafe, _) = failsafe_over(waypoint());
    run(&mut failsafe, TRUSTED, &hovering(), 1);
    run(
        &mut failsafe,
        EstimatorHealth::default(),
        &hovering(),
        LOST_TICKS,
    );
    assert!(failsafe.is_descending());
    check!(failsafe.failsafe() == Some(FailsafeState::Primary));
}

/// The inner commander's crash disarm passes through, so the link still reports it.
#[test]
fn passes_the_inner_crash_disarm_through() {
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
        let failsafe = EstimatorFailsafe::new(Crashed(crashed), EstimatorFailsafeConfig::default())
            .expect("valid");
        check!(failsafe.crashed() == crashed);
    }
}

#[test]
fn a_land_that_loses_the_height_too_descends() {
    let (mut failsafe, _) = failsafe_over(waypoint());
    run(&mut failsafe, TRUSTED, &hovering(), 1);
    run(
        &mut failsafe,
        losing(|h| h.horizontal = false),
        &hovering(),
        LOST_TICKS,
    );
    assert!(failsafe.is_landing());
    let neither = losing(|h| (h.vertical, h.horizontal) = (false, false));
    run(&mut failsafe, neither, &hovering(), LOST_TICKS - 2);
    check!(failsafe.is_landing(), "before the loss has lasted");
    let command = run(&mut failsafe, neither, &hovering(), 2);
    check!(failsafe.is_descending());
    check!(command.arm && command.input == descend());
}

/// A vehicle sinking steadily in the air: no vertical acceleration, as on the ground.
fn sinking() -> VehicleState {
    VehicleState {
        velocity_mps: Vec3::new(0.0, 0.0, -1.0),
        ..hovering()
    }
}

/// `sinking`, accelerating down as a vehicle in the air does once its thrust is cut.
fn falling() -> VehicleState {
    VehicleState {
        acceleration_mps2: Vec3::new(0.0, 0.0, -2.0),
        ..sinking()
    }
}

/// A failsafe that has just started descending on a lost height, over a commander that held
/// altitude: the vehicle falls through the loss, so it hasn't held still yet.
fn descending() -> (EstimatorFailsafe<Scripted>, Rc<Script>) {
    let (mut failsafe, script) = failsafe_over(hover());
    run(&mut failsafe, TRUSTED, &hovering(), 1);
    run(
        &mut failsafe,
        losing(|h| h.vertical = false),
        &falling(),
        LOST_TICKS,
    );
    assert!(failsafe.is_descending());
    // Falling on into the descend, so its touchdown's low-pass reads the fall: it takes two
    // ticks to shed it once the vehicle holds still.
    run(
        &mut failsafe,
        losing(|h| h.vertical = false),
        &falling(),
        FALL_TICKS,
    );
    (failsafe, script)
}

/// Ticks of `DT` a descend falls on for, past its start.
const FALL_TICKS: usize = 3;

/// Ticks of `DT` the default still time takes, clear of rounding.
const STILL_TICKS: usize = 11;

#[test]
fn the_descend_cuts_the_thrust_once_still_and_flies_on_when_the_vehicle_falls() {
    let (mut failsafe, _) = descending();
    let no_height = losing(|h| h.vertical = false);
    // The low-pass sheds the fall in a tick, then the 1 s hold runs.
    let command = run(&mut failsafe, no_height, &sinking(), STILL_TICKS - 1);
    check!(command.input == descend(), "still, but not for long enough");
    let command = run(&mut failsafe, no_height, &sinking(), 2);
    let cut = ControlInput::Descend(DescendCommand { cut_thrust: true });
    check!(command.arm && command.input == cut);
    // The cut's 0.2 s, falling: its mean reads the air.
    let command = run(&mut failsafe, no_height, &falling(), 2);
    check!(
        command.arm && command.input == descend(),
        "fell: in the air"
    );
    check!(failsafe.is_descending());
}

#[test]
fn the_descend_disarms_once_a_cut_leaves_the_vehicle_still_and_holds_disarmed() {
    let (mut failsafe, script) = descending();
    // Trusted again: the descend carries on.
    let command = run(&mut failsafe, TRUSTED, &hovering(), STILL_TICKS);
    check!(command.arm && command.input.mode() == ControlMode::Descend);
    let command = run(&mut failsafe, TRUSTED, &hovering(), 3);
    check!(!command.arm, "still through the cut: down");
    check!(!failsafe.is_descending());
    check!(!run(&mut failsafe, TRUSTED, &hovering(), 5).arm);
    check!(failsafe.holds_disarmed());
    script.arm.set(false);
    run(&mut failsafe, TRUSTED, &hovering(), QUIET_TICKS);
    script.arm.set(true);
    let command = run(&mut failsafe, TRUSTED, &hovering(), 1);
    check!(command.arm && command.input == hover());
}

#[test]
fn the_pilot_ends_the_descend_only_in_a_mode_that_needs_no_height() {
    let attitude = ControlInput::Attitude(AttitudeCommand::default());
    let rate = ControlInput::Rate(Default::default());
    let primary = Some(FailsafeState::Primary);
    // (what, who flies, what they fly, ends the descend)
    let rows = [
        ("attitude", primary, attitude, true),
        ("rates, no failsafe", None, rate, true),
        ("an altitude hold", primary, hover(), false),
        ("a waypoint at no position", primary, hold_altitude(), false),
        ("a land at no position", primary, land_level(), false),
        ("the pilot's own descend", primary, descend(), false),
        (
            "the fallback's attitude",
            Some(FailsafeState::Fallback),
            attitude,
            false,
        ),
    ];
    let no_height = losing(|h| h.vertical = false);
    for (what, flying, input, ends) in rows {
        let (mut failsafe, script) = descending();
        script.flying.set(flying);
        script.input.set(input);
        let command = run(&mut failsafe, no_height, &falling(), 1);
        check!(command.arm, "{what}");
        check!(failsafe.is_descending() == !ends, "{what}");
        let flies = if ends { input } else { descend() };
        check!(
            format!("{:?}", command.input) == format!("{flies:?}"),
            "{what}"
        );
    }
}

/// A descend the inner commander asks for, on a trusted estimate, gets the reaction's thrust
/// cuts and disarms on touchdown: nothing else would disarm it.
#[test]
fn a_descend_the_inner_commander_asks_for_disarms_on_touchdown() {
    let (mut failsafe, _) = failsafe_over(descend());
    run(&mut failsafe, TRUSTED, &hovering(), 1);
    check!(failsafe.is_descending());
    // Still since the first tick: the hold ends and the cut starts.
    let command = run(&mut failsafe, TRUSTED, &hovering(), STILL_TICKS - 1);
    check!(
        command.arm && command.input == ControlInput::Descend(DescendCommand { cut_thrust: true })
    );
    let command = run(&mut failsafe, TRUSTED, &hovering(), 3);
    check!(!command.arm, "still through the cut: down");
    check!(failsafe.holds_disarmed());
}

#[test]
fn rejects_an_invalid_config() {
    let lost_for = |lost_for_s| EstimatorFailsafeConfig {
        lost_for_s,
        ..Default::default()
    };
    let rearm_quiet = |rearm_quiet_s| EstimatorFailsafeConfig {
        rearm_quiet_s,
        ..Default::default()
    };
    for value in [-1.0, f32::NAN, f32::INFINITY] {
        for (field, config) in [
            ("lost_for_s", lost_for(value)),
            ("rearm_quiet_s", rearm_quiet(value)),
        ] {
            check!(config.validate().is_err(), "{field} {value}");
            let (failsafe, script) = failsafe_over(hover());
            drop(failsafe);
            check!(
                EstimatorFailsafe::new(Scripted(script), config).is_err(),
                "{field} {value}"
            );
        }
    }
}
