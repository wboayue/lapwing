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

/// The loss counts from the first tick flown armed, not the tick the vehicle arms on.
#[test]
fn the_loss_counts_from_the_first_tick_flown_armed() {
    let (mut failsafe, script) = failsafe_over(waypoint());
    let config = EstimatorFailsafeConfig {
        // Three 0.1 s ticks, clear of rounding.
        lost_for_s: 0.25,
        ..Default::default()
    };
    failsafe.config = config;
    script.arm.set(false);
    let no_position = losing(|h| h.horizontal = false);
    run(&mut failsafe, no_position, &hovering(), 1);
    script.arm.set(true);
    run(&mut failsafe, no_position, &hovering(), 3);
    check!(!failsafe.is_landing(), "the arming tick counted");
    run(&mut failsafe, no_position, &hovering(), 1);
    check!(failsafe.is_landing());
}

/// Runs `ticks` ticks on `health` in `state`, an outer hold flying `held` in place of the inner
/// commander's input on each, returning the last command.
fn run_held(
    failsafe: &mut EstimatorFailsafe<Scripted>,
    health: EstimatorHealth,
    state: &VehicleState,
    ticks: usize,
    held: ControlInput,
) -> Command {
    failsafe.set_health(health);
    let mut command = Command::default();
    for _ in 0..ticks {
        failsafe.flown_instead(held);
        command = failsafe.next_command(DT, state);
    }
    command
}

/// The pilot's sticks under an autotune's hold: centered, at zero throttle, as a companion's
/// arm service streams them.
fn resting_sticks() -> ControlInput {
    ControlInput::Attitude(AttitudeCommand::default())
}

/// An autotune hold's waypoint at (3, 4), 10 m.
fn position_hold() -> ControlInput {
    ControlInput::Waypoint(WaypointCommand {
        position_m: Vec2::new(3.0, 4.0),
        altitude_m: 10.0,
        ..Default::default()
    })
}

/// The hold's input is judged, not the inner commander's: a hold on a lost position lands, on
/// a lost height descends (#1001).
#[test]
fn judges_what_an_outer_hold_flies() {
    let hold_at_no_position = ControlInput::Waypoint(WaypointCommand {
        position_m: Vec2::repeat(f32::NAN),
        altitude_m: 10.0,
        ..Default::default()
    });
    // (what, what the hold flies, health, what flies after the loss)
    let rows = [
        (
            "position",
            position_hold(),
            losing(|h| h.horizontal = false),
            land_level(),
        ),
        (
            "height",
            position_hold(),
            losing(|h| h.vertical = false),
            descend(),
        ),
        (
            "height and position",
            position_hold(),
            losing(|h| (h.vertical, h.horizontal) = (false, false)),
            descend(),
        ),
        ("nothing", position_hold(), TRUSTED, resting_sticks()),
        (
            "tilt",
            position_hold(),
            losing(|h| h.tilt = false),
            resting_sticks(),
        ),
        (
            "heading",
            position_hold(),
            losing(|h| h.heading = false),
            resting_sticks(),
        ),
        (
            "position, a hold at none",
            hold_at_no_position,
            losing(|h| h.horizontal = false),
            resting_sticks(),
        ),
        (
            "height, a hold at no position",
            hold_at_no_position,
            losing(|h| h.vertical = false),
            descend(),
        ),
    ];
    for (what, held, health, expected) in rows {
        let (mut failsafe, _) = failsafe_over(resting_sticks());
        run_held(&mut failsafe, TRUSTED, &hovering(), 1, held);
        let command = run_held(&mut failsafe, health, &hovering(), LOST_TICKS - 2, held);
        check!(
            command.input == resting_sticks(),
            "{what}: before the loss has lasted"
        );
        let command = run_held(&mut failsafe, health, &hovering(), 2, held);
        check!(command.arm, "{what}");
        // Debug, since NaN never equals itself.
        check!(
            format!("{:?}", command.input) == format!("{expected:?}"),
            "{what}"
        );
    }
}

/// An outer hold's input counts for the tick it was told for only: once the hold stops
/// telling (it let go), the inner commander's input is judged again.
#[test]
fn the_held_input_counts_for_one_tick() {
    let (mut failsafe, _) = failsafe_over(resting_sticks());
    let no_position = losing(|h| h.horizontal = false);
    run_held(&mut failsafe, no_position, &hovering(), 1, position_hold());
    let command = run(&mut failsafe, no_position, &hovering(), LOST_TICKS);
    check!(!failsafe.is_landing());
    check!(command.input == resting_sticks());
}

/// A land or descend started under a hold, the pilot's sticks resting at zero throttle.
fn reacting_under_a_hold(descends: bool) -> (EstimatorFailsafe<Scripted>, Rc<Script>) {
    let (mut failsafe, script) = failsafe_over(resting_sticks());
    let (health, state) = if descends {
        (losing(|h| h.vertical = false), falling())
    } else {
        (losing(|h| h.horizontal = false), hovering())
    };
    run_held(&mut failsafe, TRUSTED, &hovering(), 1, position_hold());
    run_held(&mut failsafe, health, &state, LOST_TICKS, position_hold());
    assert!(failsafe.is_landing() != descends && failsafe.is_descending() == descends);
    (failsafe, script)
}

/// The sticks under a hold never flew, so handing the vehicle back to them as they rest would
/// drop it: a reaction under a hold ends only once they move, into a flight the estimate can
/// fly.
#[test]
fn a_reaction_under_a_hold_ends_only_on_moved_sticks() {
    let attitude = |throttle, roll| {
        ControlInput::Attitude(AttitudeCommand {
            throttle,
            roll,
            ..Default::default()
        })
    };
    let primary = Some(FailsafeState::Primary);
    // (what, descends, who flies, the pilot's input, ends the reaction)
    let rows = [
        (
            "land, sticks resting",
            false,
            primary,
            resting_sticks(),
            false,
        ),
        (
            "land, throttle up",
            false,
            primary,
            attitude(0.2, 0.0),
            true,
        ),
        (
            "land, roll under the delta",
            false,
            primary,
            attitude(0.0, 0.05),
            false,
        ),
        (
            "land, roll NaN",
            false,
            primary,
            attitude(0.0, f32::NAN),
            false,
        ),
        (
            "land, roll inf",
            false,
            primary,
            attitude(0.0, f32::INFINITY),
            true,
        ),
        (
            "land, roll -inf",
            false,
            primary,
            attitude(0.0, f32::NEG_INFINITY),
            true,
        ),
        ("land, an altitude hold", false, primary, hover(), true),
        (
            "land, a waypoint to a position",
            false,
            primary,
            waypoint(),
            false,
        ),
        (
            "land, the fallback flies",
            false,
            Some(FailsafeState::Fallback),
            attitude(0.2, 0.0),
            false,
        ),
        (
            "descend, sticks resting",
            true,
            primary,
            resting_sticks(),
            false,
        ),
        (
            "descend, throttle up",
            true,
            primary,
            attitude(0.2, 0.0),
            true,
        ),
        ("descend, an altitude hold", true, primary, hover(), false),
    ];
    for (what, descends, flying, input, ends) in rows {
        let (mut failsafe, script) = reacting_under_a_hold(descends);
        let (health, state) = if descends {
            (losing(|h| h.vertical = false), falling())
        } else {
            (losing(|h| h.horizontal = false), hovering())
        };
        script.flying.set(flying);
        script.input.set(input);
        let command = run(&mut failsafe, health, &state, 3);
        check!(command.arm, "{what}");
        let reacting = failsafe.is_landing() || failsafe.is_descending();
        check!(reacting == !ends, "{what}");
        let flies = match (ends, descends) {
            (true, _) => input,
            (false, false) => land_level(),
            (false, true) => descend(),
        };
        check!(
            format!("{:?}", command.input) == format!("{flies:?}"),
            "{what}"
        );
    }
}

/// A land under a hold that loses the height too turns into a descend that keeps the stick
/// reference it started with, so the resting sticks still don't end it.
#[test]
fn a_land_under_a_hold_that_turns_into_a_descend_stays_on_resting_sticks() {
    let (mut failsafe, _) = reacting_under_a_hold(false);
    let neither = losing(|h| (h.vertical, h.horizontal) = (false, false));
    run(&mut failsafe, neither, &falling(), LOST_TICKS + 1);
    assert!(failsafe.is_descending());
    let command = run(&mut failsafe, neither, &falling(), 5);
    check!(failsafe.is_descending());
    check!(command.arm);
    check!(matches!(command.input, ControlInput::Descend(_)));
}

/// However a reaction under a hold ends, its stick reference goes with it: a later reaction on
/// the pilot's own input ends on the input kind alone.
#[test]
fn a_reaction_under_a_hold_leaves_no_stick_reference_once_ended() {
    let end_by_disarm = |failsafe: &mut EstimatorFailsafe<Scripted>, script: &Script| {
        script.arm.set(false);
        run(failsafe, losing(|h| h.horizontal = false), &hovering(), 1);
        script.arm.set(true);
    };
    let end_by_touchdown = |failsafe: &mut EstimatorFailsafe<Scripted>, script: &Script| {
        let descending = VehicleState {
            velocity_mps: Vec3::new(0.0, 0.0, -0.7),
            ..hovering()
        };
        run(failsafe, TRUSTED, &descending, 10);
        assert!(!run(failsafe, TRUSTED, &hovering(), 20).arm, "touched down");
        script.arm.set(false);
        run(failsafe, TRUSTED, &hovering(), QUIET_TICKS);
        script.arm.set(true);
    };
    let end_by_take_over = |failsafe: &mut EstimatorFailsafe<Scripted>, script: &Script| {
        script.input.set(hover());
        run(failsafe, losing(|h| h.horizontal = false), &hovering(), 1);
    };
    type End = fn(&mut EstimatorFailsafe<Scripted>, &Script);
    let rows: [(&str, End); 3] = [
        ("a disarm", end_by_disarm),
        ("a touchdown", end_by_touchdown),
        ("a take-over", end_by_take_over),
    ];
    for (what, end) in rows {
        let (mut failsafe, script) = reacting_under_a_hold(false);
        end(&mut failsafe, &script);
        check!(!failsafe.is_landing(), "{what}");
        // The pilot's own descend, then the sticks as they rested under the hold.
        script.input.set(descend());
        run(&mut failsafe, TRUSTED, &falling(), 1);
        assert!(failsafe.is_descending(), "{what}");
        script.input.set(resting_sticks());
        let command = run(&mut failsafe, TRUSTED, &falling(), 1);
        check!(!failsafe.is_descending(), "{what}");
        check!(command.input == resting_sticks(), "{what}");
    }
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

/// A land on a lost position that starts on the ground never descends: with guidance's reading it
/// disarms after the 1 s touchdown hold, held for the re-arm quiet, and each reading counts for
/// one tick (#1066).
#[test]
fn a_land_on_the_ground_disarms_on_guidances_reading() {
    /// Half a second: two reach the 1 s loss, and two the 1 s hold, exactly.
    const HALF_S: f32 = 0.5;
    let (yes, no) = (Some(true), Some(false));
    // (case, the reading on each tick of the land, `None` for none handed over; the tick that
    // disarms)
    type Row = (&'static str, [Option<Option<bool>>; 5], Option<usize>);
    let rows: [Row; 5] = [
        ("read landed", [Some(yes); 5], Some(1)),
        (
            "a tick with none starts it over",
            [Some(yes), None, Some(yes), Some(yes), None],
            Some(3),
        ),
        (
            "handed over once",
            [Some(yes), None, None, None, None],
            None,
        ),
        ("read in the air", [Some(no); 5], None),
        ("a wing's", [Some(None); 5], None),
    ];
    for (case, readings, expected) in rows {
        let (mut failsafe, _) = failsafe_over(waypoint());
        let mut tick = |health, reading: Option<Option<bool>>| {
            failsafe.set_health(health);
            if let Some(landed) = reading {
                failsafe.set_landed(landed);
            }
            let armed = failsafe.next_command(HALF_S, &VehicleState::default()).arm;
            (armed, failsafe.is_landing(), failsafe.holds_disarmed())
        };
        let lost = losing(|h| h.horizontal = false);
        for _ in 0..4 {
            // At rest on the ground before the land: it doesn't count toward the land's hold.
            check!(tick(TRUSTED, Some(yes)) == (true, false, false), "{case}");
        }
        check!(tick(lost, Some(yes)) == (true, false, false), "{case}");
        let mut disarmed = None;
        for (i, reading) in readings.into_iter().enumerate() {
            let (armed, landing, held) = tick(lost, reading);
            if !armed && disarmed.is_none() {
                disarmed = Some(i);
            }
            let down = disarmed.is_some();
            check!(
                (armed, landing, held) == (!down, !down, down),
                "{case}: tick {i}"
            );
        }
        check!(disarmed == expected, "{case}");
    }
}

/// A land on a lost position doesn't disarm while a wing may hold the vehicle level, and does the
/// 1 s hold after; each hand-off counts for one tick (#1068).
#[test]
fn a_land_the_wing_may_hold_level_stays_armed() {
    let (yes, no) = (Some(true), Some(false));
    // (case, the hand-off on each tick after the descent, the one that disarms)
    type Row = (&'static str, [Option<bool>; 6], Option<usize>);
    let rows: [Row; 4] = [
        ("held level", [yes; 6], None),
        ("no wing", [no; 6], Some(1)),
        ("the wing lets go", [yes, yes, yes, no, no, no], Some(4)),
        (
            "handed over once",
            [yes, None, None, None, None, None],
            Some(2),
        ),
    ];
    for (case, readings, expected) in rows {
        let (mut failsafe, _) = failsafe_over(waypoint());
        run(&mut failsafe, TRUSTED, &hovering(), 1);
        let mut tick = |climb_mps, reading: Option<bool>| {
            failsafe.set_health(losing(|h| h.horizontal = false));
            if let Some(wing_may_carry) = reading {
                failsafe.set_wing_may_carry(wing_may_carry);
            }
            let state = VehicleState {
                velocity_mps: Vec3::new(0.0, 0.0, climb_mps),
                ..hovering()
            };
            failsafe.next_command(0.5, &state).arm
        };
        for _ in 0..3 {
            // The 1 s loss, then a tick of the land's descent.
            assert!(tick(-0.7, yes), "{case}");
        }
        let disarmed = readings.iter().position(|&reading| !tick(0.0, reading));
        check!(disarmed == expected, "{case}");
    }
}

/// A land the pilot ends on the ground leaves nothing of its rest to the next one.
#[test]
fn a_second_land_on_the_ground_starts_its_rest_over() {
    let (mut failsafe, script) = failsafe_over(waypoint());
    run(&mut failsafe, TRUSTED, &VehicleState::default(), 1);
    // Binary-exact ticks, the position lost throughout: two of a waypoint start a land, whose
    // rest counts from the second. (input, armed, landing)
    let ticks = [
        (waypoint(), true, false),
        (waypoint(), true, true), // rested 0.5 s
        (hover(), true, false),   // the pilot takes over
        (waypoint(), true, false),
        (waypoint(), true, true), // 0.5 s again
        (waypoint(), false, false),
    ];
    for (i, (input, armed, landing)) in ticks.into_iter().enumerate() {
        script.input.set(input);
        failsafe.set_health(losing(|h| h.horizontal = false));
        failsafe.set_landed(Some(true));
        let command = failsafe.next_command(0.5, &VehicleState::default());
        check!(
            (command.arm, failsafe.is_landing()) == (armed, landing),
            "tick {i}"
        );
    }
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
    let stick_delta = |takeover_stick_delta| EstimatorFailsafeConfig {
        takeover_stick_delta,
        ..Default::default()
    };
    check!(
        stick_delta(0.0).validate().is_err(),
        "takeover_stick_delta 0"
    );
    for value in [-1.0, f32::NAN, f32::INFINITY] {
        for (field, config) in [
            ("lost_for_s", lost_for(value)),
            ("rearm_quiet_s", rearm_quiet(value)),
            ("takeover_stick_delta", stick_delta(value)),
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
