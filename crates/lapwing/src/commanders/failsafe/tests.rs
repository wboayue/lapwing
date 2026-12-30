use std::cell::Cell;
use std::rc::Rc;

use assert2::{assert, check};

use super::*;
use crate::commanders::{DEFAULT_STOPPED_MPS, DEFAULT_TOUCHDOWN_HOLD_S};
use crate::guidance::copter::DEFAULT_MAX_HORIZONTAL_MPS;
use crate::{
    AbsoluteAttitudeCommand, AltitudeHoldCommand, AttitudeCommand, LandCommand, RateCommand, Vec3,
};

const DT: f32 = 0.1;

/// What the scripted link reports each tick, shared with the test.
#[derive(Debug, Default)]
struct LinkScript {
    since_s: Cell<Option<f32>>,
    /// The latched arm state: set by the test (an `Arm` message) or by `sync_arm`.
    arm: Cell<bool>,
    /// What it flies; `None` is a neutral rate command (sticks).
    input: Cell<Option<ControlInput>>,
    /// The last `sync_arm` call's argument.
    synced: Cell<Option<bool>>,
    /// The latched regime: set by the test (a `Regime` message) or by `sync_regime`.
    regime: Cell<FlightRegime>,
    ticks: Cell<u32>,
}

/// A [`LinkedCommander`] whose freshness, arm state, and input the test sets.
struct Link(Rc<LinkScript>);

impl Commander for Link {
    fn next_command(&mut self, _dt: f32, _state: &VehicleState) -> Command {
        self.0.ticks.set(self.0.ticks.get() + 1);
        let input = self
            .0
            .input
            .get()
            .unwrap_or(ControlInput::Rate(RateCommand::default()));
        Command::new(self.0.arm.get(), input).with_regime(self.0.regime.get())
    }
}

impl LinkedCommander for Link {
    fn since_update_s(&self) -> Option<f32> {
        self.0.since_s.get()
    }

    fn sync_arm(&mut self, armed: bool) {
        self.0.arm.set(armed);
        self.0.synced.set(Some(armed));
    }

    fn sync_regime(&mut self, regime: FlightRegime) {
        self.0.regime.set(regime);
    }
}

/// What the recording fallback saw, and whether it releases, shared with the test.
#[derive(Debug)]
struct FallbackScript {
    engaged: Cell<u32>,
    engaged_armed: Cell<Option<bool>>,
    can_release: Cell<bool>,
    /// [`Fallback::land`] calls so far.
    lands: Cell<u32>,
}

/// A [`Fallback`] that keeps the arm state it was engaged with; flies an attitude command.
struct Recorder {
    script: Rc<FallbackScript>,
    armed: bool,
}

impl Commander for Recorder {
    fn next_command(&mut self, _dt: f32, _state: &VehicleState) -> Command {
        Command::new(
            self.armed,
            ControlInput::Attitude(AttitudeCommand::default()),
        )
    }
}

impl Fallback for Recorder {
    fn engage(&mut self, _state: &VehicleState, last: &Command) {
        self.armed = last.arm;
        self.script.engaged.set(self.script.engaged.get() + 1);
        self.script.engaged_armed.set(Some(last.arm));
    }

    fn can_release(&self) -> bool {
        self.script.can_release.get()
    }

    fn land(&mut self) {
        self.script.lands.set(self.script.lands.get() + 1);
    }
}

/// A 0.5 s timeout (0.2 s for a rate stream), 0.3 s recovery, a 0.3 s re-arm quiet, a ground
/// disarm after 2 s, and no land: the tables that judge the hold alone run past any
/// `land_after_s`. None hands over a ground reading but the ground disarm's own.
const CONFIG: FailsafeConfig = FailsafeConfig {
    timeout_s: 0.5,
    rate_stream_timeout_s: 0.2,
    recover_after_s: 0.3,
    takeover_stick_delta: 0.1,
    touchdown: TouchdownConfig {
        stopped_mps: DEFAULT_STOPPED_MPS,
        hold_s: DEFAULT_TOUCHDOWN_HOLD_S,
    },
    rearm_quiet_s: 0.3,
    land_after_s: 0.0,
    ground_disarm_after_s: 2.0,
};

/// A failsafe over the scripted link and recorder, per [`CONFIG`].
fn failsafe() -> (
    FailsafeCommander<Link, Recorder>,
    Rc<LinkScript>,
    Rc<FallbackScript>,
) {
    failsafe_with(CONFIG)
}

/// A failsafe over the scripted link and recorder, per `config`.
fn failsafe_with(
    config: FailsafeConfig,
) -> (
    FailsafeCommander<Link, Recorder>,
    Rc<LinkScript>,
    Rc<FallbackScript>,
) {
    let link = Rc::new(LinkScript::default());
    let fallback = Rc::new(FallbackScript {
        engaged: Cell::new(0),
        engaged_armed: Cell::new(None),
        can_release: Cell::new(true),
        lands: Cell::new(0),
    });
    let commander = FailsafeCommander::new(
        Link(link.clone()),
        Recorder {
            script: fallback.clone(),
            armed: false,
        },
        config,
    )
    .expect("valid config");
    (commander, link, fallback)
}

/// One tick of a scenario: what the link reports, and what the failsafe should do.
struct Tick {
    since_s: Option<f32>,
    link_arm: bool,
    can_release: bool,
    state: FailsafeState,
    arm: bool,
    /// Fallback engagements so far.
    engaged: u32,
}

const fn tick(since_s: Option<f32>, link_arm: bool, state: FailsafeState, arm: bool) -> Tick {
    Tick {
        since_s,
        link_arm,
        can_release: true,
        state,
        arm,
        engaged: 1,
    }
}

/// Runs `ticks` through a fresh failsafe, checking each, `DT` apart. Returns what the fallback
/// saw, for checks beyond the table.
fn run(scenario: &str, ticks: &[Tick]) -> Rc<FallbackScript> {
    use FailsafeState::{Fallback as F, Primary as P};
    let (mut commander, link, fallback) = failsafe();
    for (i, t) in ticks.iter().enumerate() {
        link.since_s.set(t.since_s);
        link.arm.set(t.link_arm);
        fallback.can_release.set(t.can_release);
        let command = commander.next_command(DT, &VehicleState::default());

        check!(
            commander.failsafe() == Some(t.state),
            "{scenario}: tick {i}"
        );
        check!(command.arm == t.arm, "{scenario}: tick {i} arm");
        check!(
            fallback.engaged.get() == t.engaged,
            "{scenario}: tick {i} engaged"
        );
        let flew = match command.input {
            ControlInput::Rate(_) => P,
            _ => F,
        };
        check!(flew == t.state, "{scenario}: tick {i} input from");
    }
    check!(
        link.ticks.get() == ticks.len() as u32,
        "{scenario}: primary runs every tick"
    );
    fallback
}

#[test]
fn starts_in_the_fallback_and_hands_over_after_recovery() {
    use FailsafeState::{Fallback as F, Primary as P};
    let fresh = Some(0.0);
    run(
        "startup",
        &[
            tick(None, false, F, false), // never heard
            tick(fresh, true, F, false), // fresh 0.1 s; the fallback can't arm
            tick(fresh, true, F, false), // 0.2 s
            tick(fresh, true, P, false), // 0.3 s: the primary flies; the arm sent during the
            // fallback is dropped at the handover
            tick(fresh, true, P, true), // a new arm request arms
        ],
    );
}

#[test]
fn falls_back_on_timeout_keeping_the_arm_state() {
    use FailsafeState::{Fallback as F, Primary as P};
    let fresh = Some(0.0);
    let ticks = [
        tick(fresh, true, F, false),
        tick(fresh, true, F, false),
        tick(fresh, true, P, false), // handover drops the arm sent while recovering
        tick(fresh, true, P, true),  // the link re-sends it: armed
        tick(Some(0.5), true, P, true), // at the timeout: still fresh
        Tick {
            engaged: 2,
            ..tick(Some(0.6), true, F, true) // stale: falls back armed
        },
        Tick {
            engaged: 2,
            ..tick(None, false, F, true) // a stale primary's disarm is no one's
        },
    ];
    let fallback = run("timeout", &ticks);
    check!(
        fallback.engaged_armed.get() == Some(true),
        "engaged with the arm state"
    );
}

#[test]
fn a_dropout_restarts_the_recovery_wait() {
    use FailsafeState::{Fallback as F, Primary as P};
    let fresh = Some(0.0);
    run(
        "flapping link",
        &[
            tick(fresh, false, F, false),     // 0.1 s fresh
            tick(fresh, false, F, false),     // 0.2 s
            tick(Some(0.6), false, F, false), // stale: the wait restarts
            tick(fresh, false, F, false),     // 0.1 s
            tick(fresh, false, F, false),     // 0.2 s
            tick(fresh, false, P, false),     // 0.3 s
        ],
    );
}

#[test]
fn a_fallback_that_cant_release_keeps_flying() {
    use FailsafeState::{Fallback as F, Primary as P};
    let fresh = Some(0.0);
    let holding = |t: Tick| Tick {
        can_release: false,
        ..t
    };
    run(
        "landing",
        &[
            holding(tick(fresh, false, F, false)),
            holding(tick(fresh, false, F, false)),
            holding(tick(fresh, false, F, false)), // recovered, but mid-landing
            holding(tick(fresh, false, F, false)),
            tick(fresh, false, P, false), // released
        ],
    );
}

#[test]
fn honors_a_fresh_disarm_while_the_fallback_flies() {
    use FailsafeState::{Fallback as F, Primary as P};
    let fresh = Some(0.0);
    run(
        "disarm during recovery",
        &[
            tick(fresh, true, F, false),
            tick(fresh, true, F, false),
            tick(fresh, true, P, false), // handover drops the arm sent while recovering
            tick(fresh, true, P, true),  // the link re-sends it: armed
            Tick {
                engaged: 2,
                ..tick(Some(0.6), true, F, true) // lost: holds armed
            },
            Tick {
                engaged: 2,
                ..tick(fresh, false, F, false) // back and disarming: honored at once
            },
        ],
    );
}

/// A tick of a land-timer scenario: its `dt`, the link's freshness, and its input if changed.
type TimerTick = (f32, Option<f32>, Option<ControlInput>);

/// [`CONFIG`] landing after 1 s, which 0.5 s ticks reach exactly: the tick at 1.0 s lands.
const LAND_AFTER: FailsafeConfig = FailsafeConfig {
    land_after_s: 1.0,
    ..CONFIG
};

/// Half-second ticks, binary-exact, so a sum lands on `land_after_s` exactly.
const HALF_S: f32 = 0.5;

/// A failsafe per `config` whose link armed the vehicle flying `input` (two fresh `HALF_S`
/// ticks: recovered, then armed), followed by `ticks`. Returns the fallback's land calls after
/// each tick, and the failsafe.
fn lands_after(
    config: FailsafeConfig,
    input: ControlInput,
    ticks: &[TimerTick],
) -> (Vec<u32>, FailsafeCommander<Link, Recorder>) {
    let (mut commander, link, fallback) = failsafe_with(config);
    link.since_s.set(Some(0.0));
    link.input.set(Some(input));
    commander.next_command(HALF_S, &VehicleState::default());
    link.arm.set(true);
    let command = commander.next_command(HALF_S, &VehicleState::default());
    assert!(commander.failsafe() == Some(FailsafeState::Primary) && command.arm);
    let lands = ticks
        .iter()
        .map(|&(dt, since_s, input)| {
            link.since_s.set(since_s);
            if input.is_some() {
                link.input.set(input);
            }
            commander.next_command(dt, &VehicleState::default());
            fallback.lands.get()
        })
        .collect();
    (lands, commander)
}

/// A link lost for good ends in a land: once the fallback has flown the armed vehicle for
/// `land_after_s`, counted from when it took over, it is told to land every tick (#1034).
#[test]
fn tells_the_fallback_to_land_once_it_has_flown_armed_for_land_after() {
    let (stale, fresh) = (Some(0.6), Some(0.0));
    let lost = (HALF_S, stale, None);
    // (case, config, link's input, ticks, the fallback's land calls after each)
    type Case = (
        &'static str,
        FailsafeConfig,
        ControlInput,
        Vec<TimerTick>,
        Vec<u32>,
    );
    let cases: [Case; 10] = [
        (
            "lost for good: lands at 1.0 s, every tick after",
            LAND_AFTER,
            hover_at(5.0),
            vec![lost; 4],
            vec![0, 1, 2, 3],
        ),
        (
            "0 never lands",
            CONFIG,
            hover_at(5.0),
            vec![lost; 120],
            vec![0; 120],
        ),
        (
            "back with unmoved sticks: the hold still flies, and lands",
            LAND_AFTER,
            sticks(0.6, 0.0),
            vec![lost, (HALF_S, fresh, None), (HALF_S, fresh, None)],
            vec![0, 1, 2],
        ),
        (
            "back before the time: the link flies; lost again, a full time from then",
            LAND_AFTER,
            hover_at(5.0),
            vec![lost, (HALF_S, fresh, None), lost, lost, lost],
            vec![0, 0, 0, 1, 2],
        ),
        (
            "a NaN dt counts nothing",
            LAND_AFTER,
            hover_at(5.0),
            vec![(f32::NAN, stale, None), lost, lost],
            vec![0, 0, 1],
        ),
        (
            "an infinite dt counts nothing",
            LAND_AFTER,
            hover_at(5.0),
            vec![(f32::INFINITY, stale, None), lost, lost],
            vec![0, 0, 1],
        ),
        (
            "a negative infinite dt counts nothing",
            LAND_AFTER,
            hover_at(5.0),
            vec![(f32::NEG_INFINITY, stale, None), lost, lost],
            vec![0, 0, 1],
        ),
        (
            "a negative dt counts nothing",
            LAND_AFTER,
            hover_at(5.0),
            vec![(-HALF_S, stale, None), lost, lost],
            vec![0, 0, 1],
        ),
        (
            "a zero dt counts nothing",
            LAND_AFTER,
            hover_at(5.0),
            vec![(0.0, stale, None), lost, lost],
            vec![0, 0, 1],
        ),
        (
            "a tick short of the time doesn't land",
            FailsafeConfig {
                land_after_s: 1.25,
                ..CONFIG
            },
            hover_at(5.0),
            vec![lost, lost, lost],
            vec![0, 0, 1],
        ),
    ];
    for (case, config, input, ticks, expected) in cases {
        let (lands, _) = lands_after(config, input, &ticks);
        check!(lands == expected, "{case}");
    }
}

/// A disarmed vehicle never lands: a board that never heard its link sits in a disarmed hold.
#[test]
fn a_disarmed_fallback_never_lands() {
    let (mut commander, link, fallback) = failsafe_with(LAND_AFTER);
    for _ in 0..120 {
        link.since_s.set(None);
        let command = commander.next_command(HALF_S, &VehicleState::default());
        check!(!command.arm);
    }
    check!(fallback.lands.get() == 0);
}

/// A new `land_after_s` applies to the time already flown, from the next tick.
#[test]
fn a_new_land_after_applies_to_the_time_flown() {
    let stale = Some(0.6);
    let lost = (HALF_S, stale, None);
    let (lands, mut commander) = lands_after(LAND_AFTER, hover_at(5.0), &[lost]);
    check!(lands == [0]);
    // (case, land_after_s set before the tick, land calls after it)
    let rows = [
        ("raised to 2 s at 0.5 s: not at 1.0 s", 2.0, 0),
        ("nor at 1.5 s", 2.0, 0),
        ("lands at 2.0 s", 2.0, 1),
        ("lowered under the time flown: lands on", 0.5, 2),
        ("0: stops", 0.0, 2),
        ("0: still stopped", 0.0, 2),
    ];
    for (case, land_after_s, expected) in rows {
        commander
            .set_config(FailsafeConfig {
                land_after_s,
                ..LAND_AFTER
            })
            .expect("valid config");
        commander.primary_mut().0.since_s.set(stale);
        commander.next_command(HALF_S, &VehicleState::default());
        check!(
            commander.fallback().script.lands.get() == expected,
            "{case}"
        );
    }
}

/// A tick of a ground disarm scenario, flown armed.
#[derive(Clone, Copy)]
struct GroundTick {
    dt: f32,
    since_s: f32,
    /// Guidance's reading handed over before the tick.
    landed: Option<bool>,
    velocity_mps: Vec3,
}

/// Link lost, at rest on the ground.
const RESTS: GroundTick = GroundTick {
    dt: HALF_S,
    since_s: 0.6,
    landed: Some(true),
    velocity_mps: Vec3::new(0.0, 0.0, 0.0),
};

/// [`RESTS`] with the link back.
const HEARD: GroundTick = GroundTick {
    since_s: 0.0,
    ..RESTS
};

/// [`RESTS`] at `(x, y, z)` m/s.
const fn at_mps(x: f32, y: f32, z: f32) -> GroundTick {
    GroundTick {
        velocity_mps: Vec3::new(x, y, z),
        ..RESTS
    }
}

/// [`RESTS`], read `landed`.
const fn read(landed: Option<bool>) -> GroundTick {
    GroundTick { landed, ..RESTS }
}

fn ground_tick(commander: &mut FailsafeCommander<Link, Recorder>, tick: GroundTick) -> Command {
    commander.set_landed(tick.landed);
    let state = VehicleState {
        velocity_mps: tick.velocity_mps,
        ..Default::default()
    };
    commander.next_command(tick.dt, &state)
}

/// A failsafe per `config` whose link armed the vehicle on the ground flying `input`, followed by
/// `ticks`. Returns the first tick that disarmed it, if any, checking it stays disarmed after.
fn grounded(
    config: FailsafeConfig,
    input: ControlInput,
    ticks: &[GroundTick],
) -> (
    Option<usize>,
    FailsafeCommander<Link, Recorder>,
    Rc<LinkScript>,
) {
    let (mut commander, link, _) = failsafe_with(config);
    link.since_s.set(Some(0.0));
    link.input.set(Some(input));
    ground_tick(&mut commander, HEARD);
    link.arm.set(true);
    assert!(ground_tick(&mut commander, HEARD).arm);
    let mut disarmed = None;
    for (i, &tick) in ticks.iter().enumerate() {
        link.since_s.set(Some(tick.since_s));
        let armed = ground_tick(&mut commander, tick).arm;
        if !armed && disarmed.is_none() {
            disarmed = Some(i);
        }
        check!(armed == disarmed.is_none(), "tick {i}: stays disarmed");
    }
    (disarmed, commander, link)
}

/// `ticks`, then at rest for `rests` ticks.
fn then_rests(ticks: &[GroundTick], rests: usize) -> Vec<GroundTick> {
    ticks.iter().copied().chain([RESTS].repeat(rests)).collect()
}

/// A copter armed on the ground whose link is lost disarms once the fallback has flown it for
/// `ground_disarm_after_s` (2 s: the fourth 0.5 s tick) and it has rested for the touchdown hold
/// (1 s: two ticks) without a break (#1047).
#[test]
fn disarms_a_copter_at_rest_on_the_ground_once_the_link_stays_lost() {
    let at_once = FailsafeConfig {
        ground_disarm_after_s: 0.0,
        ..CONFIG
    };
    let lands = FailsafeConfig {
        land_after_s: 1.0,
        ..CONFIG
    };
    let dt = |dt| GroundTick { dt, ..RESTS };
    // Three ticks at rest, then `tick`: one that breaks the rest needs two more.
    let broken = |tick| then_rests(&[RESTS, RESTS, RESTS, tick], 4);
    let falling = at_mps(0.0, 0.0, -3.0);
    // (case, config, link's input, ticks after arming, the tick that disarms)
    type Case = (
        &'static str,
        FailsafeConfig,
        ControlInput,
        Vec<GroundTick>,
        Option<usize>,
    );
    let waypoint = hover_at(0.0);
    let mut cases: Vec<Case> = vec![
        ("a waypoint", CONFIG, waypoint, vec![RESTS; 6], Some(3)),
        ("sticks", CONFIG, sticks(0.0, 0.0), vec![RESTS; 6], Some(3)),
        ("landing", lands, waypoint, vec![RESTS; 6], Some(3)),
        (
            "read in the air",
            CONFIG,
            waypoint,
            vec![read(Some(false)); 120],
            None,
        ),
        ("not read", CONFIG, waypoint, vec![read(None); 120], None),
        (
            "falls, then rests",
            CONFIG,
            waypoint,
            then_rests(&[falling; 6], 4),
            Some(7),
        ),
        (
            "back before the time, waypoint: the wait starts over",
            CONFIG,
            waypoint,
            then_rests(&[RESTS, RESTS, RESTS, HEARD], 6),
            Some(7),
        ),
        (
            "back before the time: the rest starts over",
            at_once,
            waypoint,
            then_rests(&[RESTS, HEARD], 4),
            Some(3),
        ),
        (
            "back, waiting for sticks to move: counts on",
            CONFIG,
            sticks(0.0, 0.0),
            vec![RESTS, HEARD, HEARD, HEARD],
            Some(3),
        ),
        (
            "0 waits for the rest alone",
            at_once,
            waypoint,
            vec![RESTS; 4],
            Some(1),
        ),
    ];
    // At rest or not, on the fourth tick alone: (case, tick, still at rest).
    let edges = [
        ("read in the air", read(Some(false)), false),
        ("not read", read(None), false),
        ("just under stopped", at_mps(0.0, 0.0, 0.09), true),
        ("just under stopped, sinking", at_mps(0.0, 0.0, -0.09), true),
        ("at stopped", at_mps(0.0, 0.0, DEFAULT_STOPPED_MPS), false),
        (
            "sinking at it",
            at_mps(0.0, 0.0, -DEFAULT_STOPPED_MPS),
            false,
        ),
        ("unknown vertical", at_mps(0.0, 0.0, f32::NAN), false),
        ("infinite climb", at_mps(0.0, 0.0, f32::INFINITY), false),
        ("infinite sink", at_mps(0.0, 0.0, f32::NEG_INFINITY), false),
        ("just under across", at_mps(0.0, -1.49, 0.0), true),
        (
            "at the most across",
            at_mps(DEFAULT_MAX_HORIZONTAL_MPS, 0.0, 0.0),
            false,
        ),
        ("fast across", at_mps(0.0, -20.0, 0.0), false),
        ("unknown across", at_mps(f32::NAN, f32::NAN, 0.0), true),
        ("infinite across", at_mps(f32::INFINITY, 0.0, 0.0), false),
        ("infinite back", at_mps(0.0, f32::NEG_INFINITY, 0.0), false),
    ];
    for (case, tick, rests) in edges {
        let disarms = if rests { 3 } else { 5 };
        cases.push((case, CONFIG, waypoint, broken(tick), Some(disarms)));
    }
    // A tick of no time counts toward neither the wait nor the rest, and doesn't break it.
    let no_time = [
        ("a NaN dt", f32::NAN),
        ("an infinite dt", f32::INFINITY),
        ("a negative infinite dt", f32::NEG_INFINITY),
        ("a zero dt", 0.0),
        ("a negative dt", -HALF_S),
    ];
    for (case, dt_s) in no_time {
        let ticks = then_rests(&[RESTS, dt(dt_s)], 4);
        cases.push((case, CONFIG, waypoint, ticks.clone(), Some(4)));
        cases.push((case, at_once, waypoint, ticks, Some(2)));
    }
    for (case, config, input, ticks, expected) in cases {
        let (disarmed, _, link) = grounded(config, input, &ticks);
        check!(disarmed == expected, "{case}");
        if expected.is_some() {
            check!(
                link.synced.get() == Some(false),
                "{case}: the primary synced"
            );
        }
    }
}

/// A ground reading holds for one tick: an application that stops handing them over leaves the
/// copter armed.
#[test]
fn a_ground_reading_counts_for_one_tick() {
    let (_, mut commander, link) = grounded(CONFIG, hover_at(0.0), &[]);
    link.since_s.set(Some(0.6));
    commander.set_landed(Some(true));
    for i in 0..120 {
        let command = commander.next_command(HALF_S, &VehicleState::default());
        check!(command.arm, "tick {i}");
    }
}

/// Ground readings handed over while disarmed neither hold the vehicle disarmed nor shorten the
/// wait of a later loss, with a wait or none.
#[test]
fn ground_readings_while_disarmed_change_nothing() {
    // (ground_disarm_after_s, armed on each tick at rest after the link is lost)
    let rows = [
        (CONFIG.ground_disarm_after_s, [true, true, true, false]),
        (0.0, [true, false, false, false]), // the 1 s rest alone
    ];
    for (ground_disarm_after_s, expected) in rows {
        let row = format!("after {ground_disarm_after_s} s");
        let config = FailsafeConfig {
            rearm_quiet_s: 60.0, // a hold wrongly started would refuse the arm below
            ground_disarm_after_s,
            ..CONFIG
        };
        let (mut commander, link, _) = failsafe_with(config);
        link.since_s.set(None);
        for _ in 0..20 {
            check!(!ground_tick(&mut commander, RESTS).arm, "{row}");
        }
        check!(link.synced.get().is_none(), "{row}: nothing to disarm");
        link.since_s.set(Some(0.0));
        link.input.set(Some(hover_at(0.0)));
        ground_tick(&mut commander, HEARD);
        link.arm.set(true);
        check!(ground_tick(&mut commander, HEARD).arm, "{row}: arms");
        link.since_s.set(Some(0.6));
        let armed = [(); 4].map(|()| ground_tick(&mut commander, RESTS).arm);
        check!(armed == expected, "{row}");
    }
}

/// Disarmed on the ground, the vehicle is held as after a touchdown: a link back still asking to
/// arm is refused until its request has stayed dropped for `rearm_quiet_s` (#933).
#[test]
fn re_arms_after_a_ground_disarm_only_on_a_request_after_the_quiet() {
    let config = FailsafeConfig {
        rearm_quiet_s: 1.0,
        ..CONFIG
    };
    // (case, the arm message each 0.5 s tick once the link is back, whether the last arms)
    let rows: [(&str, &[Option<bool>], bool); 3] = [
        ("requested throughout", &[Some(true); 8], false),
        ("dropped 0.5 s", &[Some(true), None, Some(true)], false),
        ("dropped 1.5 s", &[None, None, None, Some(true)], true),
    ];
    for (case, messages, arms) in rows {
        let (disarmed, mut commander, link) = grounded(config, hover_at(0.0), &[RESTS; 4]);
        assert!(disarmed == Some(3) && !link.arm.get(), "{case}");
        link.since_s.set(Some(0.0));
        let mut armed = false;
        for &message in messages {
            if let Some(arm) = message {
                link.arm.set(arm);
            }
            armed = ground_tick(&mut commander, HEARD).arm;
        }
        check!(armed == arms, "{case}");
    }
}

#[test]
fn rejects_invalid_config() {
    // (config, valid)
    let cases = [
        (FailsafeConfig::default(), true),
        (
            FailsafeConfig {
                recover_after_s: 0.0,
                ..FailsafeConfig::default()
            },
            true,
        ),
        (
            FailsafeConfig {
                timeout_s: 0.0,
                ..FailsafeConfig::default()
            },
            false,
        ),
        (
            FailsafeConfig {
                land_after_s: 0.0, // never lands
                ..FailsafeConfig::default()
            },
            true,
        ),
        (
            FailsafeConfig {
                land_after_s: -1.0,
                ..FailsafeConfig::default()
            },
            false,
        ),
        (
            FailsafeConfig {
                land_after_s: f32::NAN,
                ..FailsafeConfig::default()
            },
            false,
        ),
        (
            FailsafeConfig {
                land_after_s: f32::INFINITY,
                ..FailsafeConfig::default()
            },
            false,
        ),
        (
            FailsafeConfig {
                timeout_s: f32::NAN,
                ..FailsafeConfig::default()
            },
            false,
        ),
        (
            FailsafeConfig {
                recover_after_s: -1.0,
                ..FailsafeConfig::default()
            },
            false,
        ),
        (
            FailsafeConfig {
                timeout_s: f32::INFINITY,
                ..FailsafeConfig::default()
            },
            false,
        ),
        (
            FailsafeConfig {
                rate_stream_timeout_s: 0.0,
                ..FailsafeConfig::default()
            },
            false,
        ),
        (
            FailsafeConfig {
                rate_stream_timeout_s: -1.0,
                ..FailsafeConfig::default()
            },
            false,
        ),
        (
            FailsafeConfig {
                rate_stream_timeout_s: f32::NAN,
                ..FailsafeConfig::default()
            },
            false,
        ),
        (
            FailsafeConfig {
                rate_stream_timeout_s: f32::INFINITY,
                ..FailsafeConfig::default()
            },
            false,
        ),
        (
            FailsafeConfig {
                rate_stream_timeout_s: f32::MIN_POSITIVE,
                ..FailsafeConfig::default()
            },
            true,
        ),
        (
            FailsafeConfig {
                rate_stream_timeout_s: 2.0,
                ..FailsafeConfig::default()
            },
            true,
        ),
        (
            FailsafeConfig {
                takeover_stick_delta: 0.0,
                ..FailsafeConfig::default()
            },
            false,
        ),
        (
            FailsafeConfig {
                touchdown: TouchdownConfig {
                    hold_s: 0.0,
                    ..TouchdownConfig::default()
                },
                ..FailsafeConfig::default()
            },
            false,
        ),
    ];
    let rearm_quiet = |rearm_quiet_s| FailsafeConfig {
        rearm_quiet_s,
        ..FailsafeConfig::default()
    };
    let ground_disarm = |ground_disarm_after_s| FailsafeConfig {
        ground_disarm_after_s,
        ..FailsafeConfig::default()
    };
    let cases = cases.into_iter().chain([
        (rearm_quiet(0.0), true),
        (rearm_quiet(-1.0), false),
        (rearm_quiet(f32::NAN), false),
        (rearm_quiet(f32::INFINITY), false),
        (ground_disarm(0.0), true),
        (ground_disarm(-1.0), false),
        (ground_disarm(f32::NAN), false),
        (ground_disarm(f32::INFINITY), false),
    ]);
    for (config, valid) in cases {
        check!(config.validate().is_ok() == valid, "{config:?}");
    }
    let (_, link, fallback) = failsafe();
    let result = FailsafeCommander::new(
        Link(link),
        Recorder {
            script: fallback,
            armed: false,
        },
        FailsafeConfig {
            timeout_s: -1.0,
            ..FailsafeConfig::default()
        },
    );
    assert!(let Err(_) = result);
}

fn at(x: f32, y: f32, z: f32) -> VehicleState {
    VehicleState {
        position_m: [x, y, z].into(),
        ..Default::default()
    }
}

/// The waypoint a hold flies, and its arm state.
fn hold_target(hold: &mut HoldCommander, state: &VehicleState) -> (WaypointCommand, bool) {
    let command = hold.next_command(DT, state);
    let ControlInput::Waypoint(waypoint) = command.input else {
        panic!("a hold flies a waypoint, got {:?}", command.input);
    };
    (waypoint, command.arm)
}

#[test]
fn hold_latches_where_it_was_engaged_and_never_arms() {
    // (case, engaged at, armed, then flown from, expected target (x, y, altitude))
    let cases = [
        (
            "armed hover",
            at(3.0, 4.0, 10.0),
            true,
            at(5.0, 5.0, 12.0),
            (3.0, 4.0, 10.0),
        ),
        (
            "disarmed on the ground",
            at(1.0, 2.0, 0.0),
            false,
            at(1.0, 2.0, 0.0),
            (1.0, 2.0, 0.0),
        ),
    ];
    for (case, engaged_at, armed, flown_from, (x, y, altitude)) in cases {
        let mut hold = HoldCommander::new(1.5).expect("valid speed");
        hold.engage(&engaged_at, &Command::new(armed, hover_at(20.0)));
        let (target, arm) = hold_target(&mut hold, &flown_from);
        check!(arm == armed, "{case}: keeps the arm state");
        check!(
            (target.position_m.x, target.position_m.y, target.altitude_m) == (x, y, altitude),
            "{case}: latched where engaged, not where it drifted"
        );
        check!(target.cruise_speed_mps == 1.5, "{case}");
        check!(target.velocity_mps.is_none(), "{case}: stops on the point");
    }
}

#[test]
fn hold_latches_altitude_and_position_apart_each_once_finite() {
    const NAN: f32 = f32::NAN;
    // (state, expected target (x, y, altitude)), the first engaged at, then flown in sequence.
    let ticks = [
        (at(NAN, 0.0, NAN), (NAN, NAN, NAN)), // nothing to hold: level, hover thrust
        (at(0.0, NAN, 5.0), (NAN, NAN, 5.0)), // half a position isn't one
        (at(NAN, NAN, 6.0), (NAN, NAN, 5.0)), // the altitude stays latched
        (at(7.0, 8.0, 9.0), (7.0, 8.0, 5.0)),
        (at(0.0, 0.0, 0.0), (7.0, 8.0, 5.0)),
        (at(NAN, NAN, NAN), (7.0, 8.0, 5.0)),
    ];
    let armed = Command::new(true, hover_at(20.0));
    let mut hold = HoldCommander::default();
    hold.engage(&ticks[0].0, &armed);
    for (i, (state, (x, y, altitude))) in ticks.iter().enumerate() {
        let (target, arm) = hold_target(&mut hold, state);
        check!(arm, "tick {i}");
        let held = [target.position_m.x, target.position_m.y, target.altitude_m];
        for (held, expected) in held.into_iter().zip([*x, *y, *altitude]) {
            check!(
                held == expected || (held.is_nan() && expected.is_nan()),
                "tick {i}: {target:?}"
            );
        }
    }

    hold.engage(&at(NAN, NAN, 3.0), &armed);
    let (target, _) = hold_target(&mut hold, &at(NAN, NAN, 4.0));
    check!(target.altitude_m == 3.0, "re-engaged: latched afresh");
    check!(
        target.position_m.x.is_nan(),
        "re-engaged: forgets the old point"
    );
}

#[test]
fn hold_finishes_an_armed_land_and_holds_otherwise() {
    let land_at = ControlInput::Land(LandCommand {
        position_m: Vec2::new(1.0, 2.0),
    });
    // (case, last command, lands)
    let cases = [
        ("armed land", Command::new(true, land_at), true),
        (
            "disarmed land: nothing to finish",
            Command::new(false, land_at),
            false,
        ),
        ("armed hover", Command::new(true, hover_at(20.0)), false),
    ];
    for (case, last, lands) in cases {
        let mut hold = HoldCommander::default();
        hold.engage(&at(0.0, 0.0, 0.0), &Command::new(true, land_at));
        hold.engage(&at(3.0, 4.0, 10.0), &last); // re-engaged: forgets the earlier land
        check!(hold.is_landing() == lands, "{case}");
        let command = hold.next_command(DT, &at(5.0, 5.0, 8.0));
        check!(command.arm == last.arm, "{case}: keeps the arm state");
        if lands {
            check!(command.input == land_at, "{case}: the same land");
        } else {
            let (target, _) = hold_target(&mut hold, &at(5.0, 5.0, 8.0));
            check!(
                (target.position_m.x, target.position_m.y, target.altitude_m) == (3.0, 4.0, 10.0),
                "{case}: holds where engaged"
            );
        }
    }
}

/// Told to land, the hold lands where it holds, keeping its arm state, and keeps that land when
/// told again; a land it finishes keeps its own position. Engaged again, it holds again.
#[test]
fn hold_lands_at_its_hold_point_when_told() {
    let land_at = |x, y| {
        ControlInput::Land(LandCommand {
            position_m: Vec2::new(x, y),
        })
    };
    let hovering = |armed| Command::new(armed, hover_at(20.0));
    // (case, engaged at, last command, expected land)
    let cases = [
        (
            "armed hover",
            at(3.0, 4.0, 10.0),
            hovering(true),
            land_at(3.0, 4.0),
        ),
        (
            "disarmed: a disarmed land",
            at(3.0, 4.0, 0.0),
            hovering(false),
            land_at(3.0, 4.0),
        ),
        (
            "finishing the primary's land: its position",
            at(3.0, 4.0, 10.0),
            Command::new(true, land_at(1.0, 2.0)),
            land_at(1.0, 2.0),
        ),
    ];
    for (case, engaged_at, last, expected) in cases {
        let mut hold = HoldCommander::default();
        hold.engage(&engaged_at, &last);
        hold.land();
        check!(hold.is_landing(), "{case}");
        let command = hold.next_command(DT, &at(5.0, 5.0, 8.0));
        check!(command.input == expected, "{case}");
        check!(command.arm == last.arm, "{case}: keeps the arm state");
        hold.land(); // told again after drifting: the same land
        check!(
            hold.next_command(DT, &at(6.0, 6.0, 6.0)).input == expected,
            "{case}: told again"
        );
        hold.engage(&at(7.0, 8.0, 9.0), &hovering(true));
        check!(!hold.is_landing(), "{case}: engaged again, holds");
        let (target, _) = hold_target(&mut hold, &at(7.0, 8.0, 9.0));
        check!(
            (target.position_m.x, target.position_m.y) == (7.0, 8.0),
            "{case}: engaged again, holds"
        );
    }
}

/// Without a horizontal position, the hold's land has none either: guidance comes down level.
#[test]
fn hold_lands_level_without_a_position() {
    let mut hold = HoldCommander::default();
    hold.engage(
        &at(f32::NAN, f32::NAN, 10.0),
        &Command::new(true, hover_at(20.0)),
    );
    hold.land();
    hold.next_command(DT, &at(3.0, 4.0, 10.0)); // a position after the land: not latched
    let ControlInput::Land(land) = hold.next_command(DT, &at(3.0, 4.0, 10.0)).input else {
        panic!("a land");
    };
    check!(land.position_m.x.is_nan() && land.position_m.y.is_nan());
}

#[test]
fn hold_rejects_a_speed_that_isnt_positive() {
    for speed in [0.0, -1.0, f32::NAN, f32::INFINITY] {
        check!(HoldCommander::new(speed).is_err(), "{speed}");
    }
    check!(HoldCommander::default().cruise_speed_mps == DEFAULT_HOLD_SPEED_MPS);
}

/// One tick of a handover scenario: the link's freshness, an `Arm` message if any (`None`
/// leaves the latched state), and its input if changed.
fn step(
    commander: &mut FailsafeCommander<Link, Recorder>,
    link: &LinkScript,
    since_s: Option<f32>,
    arm: Option<bool>,
    input: Option<ControlInput>,
) -> Command {
    link.since_s.set(since_s);
    if let Some(arm) = arm {
        link.arm.set(arm);
    }
    if input.is_some() {
        link.input.set(input);
    }
    commander.next_command(DT, &VehicleState::default())
}

fn hover_at(altitude_m: f32) -> ControlInput {
    ControlInput::Waypoint(WaypointCommand {
        altitude_m,
        ..Default::default()
    })
}

fn sticks(throttle: f32, roll: f32) -> ControlInput {
    ControlInput::Attitude(AttitudeCommand {
        throttle,
        roll,
        ..Default::default()
    })
}

#[test]
fn drops_an_arm_latched_while_the_fallback_flew() {
    use FailsafeState::{Fallback as F, Primary as P};
    let fresh = Some(0.0);
    let (mut commander, link, _) = failsafe();
    // (case, since, Arm message, expected state, expected arm)
    let ticks = [
        ("never heard", None, Some(false), F, false),
        ("arm sent while recovering", fresh, Some(true), F, false),
        ("still recovering", fresh, None, F, false),
        ("handover: the stale arm is dropped", fresh, None, P, false),
        ("stays disarmed", fresh, None, P, false),
        ("a new arm arms", fresh, Some(true), P, true),
    ];
    for (case, since_s, arm, state, armed) in ticks {
        let command = step(&mut commander, &link, since_s, arm, Some(hover_at(5.0)));
        check!(commander.failsafe() == Some(state), "{case}");
        check!(command.arm == armed, "{case}");
    }
    check!(link.synced.get() == Some(false), "synced to the vehicle");
}

#[test]
fn hands_back_in_the_regime_the_fallback_flew() {
    use FailsafeState::{Fallback as F, Primary as P};
    use FlightRegime::{Copter, Plane};
    let (mut commander, link) = armed_then_lost(hover_at(5.0));
    let fresh = Some(0.0);
    // (case, since, regime request, expected state, expected regime); the recorder flies copter.
    let ticks = [
        (
            "plane requested before the loss",
            fresh,
            Some(Plane),
            F,
            Copter,
        ),
        ("recovering", fresh, None, F, Copter),
        (
            "handover: the old plane request is dropped",
            fresh,
            None,
            P,
            Copter,
        ),
        ("stays copter", fresh, None, P, Copter),
        ("a new request flies plane", fresh, Some(Plane), P, Plane),
    ];
    for (case, since_s, request, state, regime) in ticks {
        if let Some(request) = request {
            link.regime.set(request);
        }
        let command = step(&mut commander, &link, since_s, None, None);
        check!(commander.failsafe() == Some(state), "{case}");
        check!(command.regime == regime, "{case}");
    }
}

/// A failsafe whose link armed the vehicle and flew `input`, then went stale: the fallback
/// holds, armed.
fn armed_then_lost(input: ControlInput) -> (FailsafeCommander<Link, Recorder>, Rc<LinkScript>) {
    let (mut commander, link, _) = failsafe();
    let fresh = Some(0.0);
    for _ in 0..4 {
        step(&mut commander, &link, fresh, Some(true), Some(input));
    }
    let command = step(&mut commander, &link, fresh, None, None);
    assert!(commander.failsafe() == Some(FailsafeState::Primary) && command.arm);
    let command = step(&mut commander, &link, Some(0.6), None, None);
    assert!(commander.failsafe() == Some(FailsafeState::Fallback) && command.arm);
    (commander, link)
}

/// Waypoints and offboard absolute attitudes aren't sticks: a recovered link flying one takes
/// back an armed vehicle at once, unchanged (an app streaming a constant hover never "moves").
#[test]
fn a_waypoint_or_absolute_attitude_takes_back_an_armed_vehicle_at_once_and_stays_armed() {
    let absolute = ControlInput::AbsoluteAttitude(AbsoluteAttitudeCommand {
        thrust: 0.45,
        ..Default::default()
    });
    for input in [hover_at(5.0), absolute] {
        let (mut commander, link) = armed_then_lost(input);
        let fresh = Some(0.0);
        for _ in 0..2 {
            step(&mut commander, &link, fresh, None, None);
        }
        let command = step(&mut commander, &link, fresh, None, None); // recovered: 0.3 s
        check!(
            commander.failsafe() == Some(FailsafeState::Primary),
            "{input:?}"
        );
        check!(command.arm, "{input:?}: armed through the hold");
        check!(command.input == input, "{input:?}");
        check!(link.synced.get() == Some(true), "{input:?}");
    }
}

#[test]
fn sticks_take_back_an_armed_vehicle_only_once_they_move() {
    use FailsafeState::{AwaitingSticks as A, Fallback as F, Primary as P};
    let (mut commander, link) = armed_then_lost(sticks(0.6, 0.0));
    let fresh = Some(0.0);
    // (case, sticks sent, expected state)
    let ticks = [
        ("recovering", sticks(0.2, 0.0), F), // the joystick comes back at low throttle
        ("still recovering", sticks(0.2, 0.0), F),
        ("recovered, sticks unchanged: holds", sticks(0.2, 0.0), A),
        ("still unchanged", sticks(0.2, 0.0), A),
        ("moved less than the delta", sticks(0.25, 0.05), A),
        ("moved past it: the pilot has them", sticks(0.5, 0.0), P),
    ];
    for (i, (case, input, state)) in ticks.into_iter().enumerate() {
        let command = step(&mut commander, &link, fresh, None, Some(input));
        check!(commander.failsafe() == Some(state), "tick {i}: {case}");
        check!(command.arm, "tick {i}: {case}: stays armed");
    }
}

#[test]
fn a_dropout_while_waiting_restarts_the_stick_reference() {
    use FailsafeState::{AwaitingSticks as A, Fallback as F, Primary as P};
    let (mut commander, link) = armed_then_lost(sticks(0.6, 0.0));
    let fresh = Some(0.0);
    // (case, since, sticks sent, expected state)
    let ticks = [
        ("recovering", fresh, sticks(0.2, 0.0), F),
        ("still recovering", fresh, sticks(0.2, 0.0), F),
        (
            "recovered at 0.2: the reference",
            fresh,
            sticks(0.2, 0.0),
            A,
        ),
        ("dropout", Some(0.6), sticks(0.2, 0.0), F),
        ("recovering again", fresh, sticks(0.5, 0.0), F),
        ("still recovering again", fresh, sticks(0.5, 0.0), F),
        (
            "recovered at 0.5: the new reference",
            fresh,
            sticks(0.5, 0.0),
            A,
        ),
        ("moved from 0.5", fresh, sticks(0.7, 0.0), P),
    ];
    for (i, (case, since_s, input, state)) in ticks.into_iter().enumerate() {
        step(&mut commander, &link, since_s, None, Some(input));
        check!(commander.failsafe() == Some(state), "tick {i}: {case}");
    }
}

#[test]
fn stick_movement_counts_any_axis_and_a_change_of_kind() {
    let centered = [0.5, 0.0, 0.0, 0.0];
    // (case, reference, now, moved)
    let mut cases = vec![
        (
            "attitude to rate".to_string(),
            attitude(centered),
            rate(centered),
            true,
        ),
        (
            "attitude to altitude hold".to_string(),
            attitude(centered),
            hold(centered),
            true,
        ),
        (
            "rate to attitude".to_string(),
            rate(centered),
            attitude(centered),
            true,
        ),
        (
            "NaN never moves".to_string(),
            attitude([f32::NAN, 0.0, 0.0, 0.0]),
            attitude([f32::NAN, 0.0, 0.0, 0.0]),
            false,
        ),
    ];
    // Each axis of each kind alone: unmoved, within the 0.1 delta, past it.
    type Sticks = fn([f32; 4]) -> ControlInput;
    let kinds: [(&str, Sticks); 3] = [
        ("attitude", attitude),
        ("altitude hold", hold),
        ("rate", rate),
    ];
    for (kind, input) in kinds {
        for axis in 0..4 {
            for (offset, moved) in [(0.0, false), (0.05, false), (0.3, true)] {
                let mut now = centered;
                now[axis] += offset;
                let case = format!("{kind} axis {axis} by {offset}");
                cases.push((case, input(centered), input(now), moved));
            }
        }
    }
    for (case, reference, now, moved) in cases {
        check!(sticks_moved(&reference, &now, 0.1) == moved, "{case}");
    }
}

#[test]
fn a_stick_move_of_exactly_the_delta_doesnt_count() {
    // 0.5 → 0.75 is exactly 0.25 in f32, so only the comparison decides.
    let reference = attitude([0.5, 0.0, 0.0, 0.0]);
    let now = attitude([0.75, 0.0, 0.0, 0.0]);
    assert!(!sticks_moved(&reference, &now, 0.25));
}

/// Attitude sticks: throttle, roll, pitch, yaw.
fn attitude([throttle, roll, pitch, yaw]: [f32; 4]) -> ControlInput {
    ControlInput::Attitude(AttitudeCommand {
        throttle,
        roll,
        pitch,
        yaw,
    })
}

/// Altitude-hold sticks: climb, roll, pitch, yaw.
fn hold([climb, roll, pitch, yaw]: [f32; 4]) -> ControlInput {
    ControlInput::AltitudeHold(AltitudeHoldCommand {
        climb,
        roll,
        pitch,
        yaw,
    })
}

/// Rate sticks: throttle, roll rate, pitch rate, yaw rate.
fn rate([throttle, roll_rate, pitch_rate, yaw_rate]: [f32; 4]) -> ControlInput {
    ControlInput::Rate(RateCommand {
        throttle,
        roll_rate,
        pitch_rate,
        yaw_rate,
    })
}

fn land() -> ControlInput {
    ControlInput::Land(LandCommand::default())
}

fn sinking(vertical_speed_mps: f32) -> VehicleState {
    VehicleState {
        velocity_mps: Vec3::new(0.0, 0.0, vertical_speed_mps),
        ..Default::default()
    }
}

#[test]
fn disarms_on_touchdown_only_while_the_primary_flies_the_land() {
    use FailsafeState::{Fallback as F, Primary as P};
    // 0.35 s ticks: the detector needs 1 s stopped after the descent, so three stopped ticks;
    // one fresh tick passes the 0.3 s recovery.
    const TICK_S: f32 = 0.35;
    let (fresh, stale) = (Some(0.0), Some(0.6));
    let (mut commander, link, _) = failsafe();
    // (case, since, Arm message, input if changed, vertical speed, expected state, arm)
    let ticks = [
        (
            "hears the link: hands over",
            fresh,
            None,
            Some(hover_at(5.0)),
            0.0,
            P,
            false,
        ),
        ("arms", fresh, Some(true), None, 0.0, P, true),
        ("land", fresh, None, Some(land()), 0.0, P, true),
        ("descending", fresh, None, None, -0.7, P, true),
        (
            "the link drops: the hold flies",
            stale,
            None,
            None,
            0.0,
            F,
            true,
        ),
        ("hovering in the hold", stale, None, None, 0.0, F, true),
        ("still hovering", stale, None, None, 0.0, F, true),
        ("still hovering", stale, None, None, 0.0, F, true),
        (
            "the link is back: no disarm at the handover",
            fresh,
            None,
            None,
            0.0,
            P,
            true,
        ),
        (
            "stopped, no descent since the land resumed",
            fresh,
            None,
            None,
            0.0,
            P,
            true,
        ),
        ("stopped", fresh, None, None, 0.0, P, true),
        ("stopped", fresh, None, None, 0.0, P, true),
        ("stopped", fresh, None, None, 0.0, P, true),
        ("descending", fresh, None, None, -0.7, P, true),
        ("stopped", fresh, None, None, 0.0, P, true),
        ("stopped 0.7 s", fresh, None, None, 0.0, P, true),
        (
            "stopped 1.05 s: down, disarmed",
            fresh,
            None,
            None,
            0.0,
            P,
            false,
        ),
        ("stays disarmed", fresh, None, None, 0.0, P, false),
        ("a new arm", fresh, Some(true), None, 0.0, P, true),
        (
            "re-armed on the ground: no new descent",
            fresh,
            None,
            None,
            0.0,
            P,
            true,
        ),
        ("still armed", fresh, None, None, 0.0, P, true),
        ("still armed", fresh, None, None, 0.0, P, true),
    ];
    for (i, (case, since_s, arm, input, vertical_speed_mps, state, armed)) in
        ticks.into_iter().enumerate()
    {
        link.since_s.set(since_s);
        if let Some(arm) = arm {
            link.arm.set(arm);
        }
        if input.is_some() {
            link.input.set(input);
        }
        let command = commander.next_command(TICK_S, &sinking(vertical_speed_mps));
        check!(commander.failsafe() == Some(state), "tick {i}: {case}");
        check!(command.arm == armed, "tick {i}: {case}");
        if case.ends_with("down, disarmed") {
            check!(link.synced.get() == Some(false), "the primary synced");
        }
    }
}

/// A touchdown config with a 3 s hold: 20 ticks (2 s) stopped after the descent stay armed,
/// 32 (3.2 s) disarm.
#[test]
fn disarms_after_the_configured_touchdown_hold() {
    // (0.1 s ticks stopped after the descent, armed)
    for (stopped_ticks, armed) in [(20, true), (32, false)] {
        let (mut commander, link, _) = failsafe_with(FailsafeConfig {
            touchdown: TouchdownConfig {
                hold_s: 3.0,
                ..TouchdownConfig::default()
            },
            ..CONFIG
        });
        link.since_s.set(Some(0.0));
        link.input.set(Some(hover_at(5.0)));
        // Past the 0.3 s recovery: the primary flies.
        commander.next_command(0.35, &sinking(0.0));
        link.arm.set(true);
        link.input.set(Some(land()));
        check!(commander.next_command(DT, &sinking(-0.7)).arm, "descending");
        let mut command = Command::default();
        for _ in 0..stopped_ticks {
            command = commander.next_command(DT, &sinking(0.0));
        }
        check!(command.arm == armed, "stopped {stopped_ticks} ticks");
    }
}

/// A failsafe per `config`, holding with a [`HoldCommander`], whose link armed the vehicle on the
/// ground under a waypoint and has rested there for 2 s.
fn armed_at_rest(
    config: FailsafeConfig,
) -> (FailsafeCommander<Link, HoldCommander>, Rc<LinkScript>) {
    let link = Rc::new(LinkScript::default());
    let hold = HoldCommander::default();
    let mut commander = FailsafeCommander::new(Link(link.clone()), hold, config).expect("valid");
    link.since_s.set(Some(0.0));
    link.input.set(Some(hover_at(0.0)));
    rest(&mut commander, Some(true));
    link.arm.set(true);
    for _ in 0..4 {
        assert!(rest(&mut commander, Some(true)).arm);
    }
    (commander, link)
}

/// Half a second at rest on the ground, read `landed`.
fn rest(commander: &mut FailsafeCommander<Link, HoldCommander>, landed: Option<bool>) -> Command {
    commander.set_landed(landed);
    commander.next_command(HALF_S, &VehicleState::default())
}

/// A land the link asks for on the ground, where no descent shows a touchdown, disarms after the
/// 1 s hold: two ticks from the land's start, however long the vehicle rested before (#1066).
#[test]
fn a_land_on_the_ground_disarms_after_the_touchdown_hold() {
    let (yes, no) = (Some(true), Some(false));
    // (case, the reading on each tick of the land, the tick that disarms)
    type Row = (&'static str, [Option<bool>; 5], Option<usize>);
    let rows: [Row; 4] = [
        ("read landed", [yes; 5], Some(1)),
        (
            "a tick without a reading starts it over",
            [yes, None, yes, yes, yes],
            Some(3),
        ),
        ("read in the air", [no; 5], None),
        ("not read", [None; 5], None),
    ];
    for (case, readings, expected) in rows {
        let (mut commander, link) = armed_at_rest(CONFIG);
        link.input.set(Some(land()));
        let disarmed = readings
            .iter()
            .position(|&landed| !rest(&mut commander, landed).arm);
        check!(disarmed == expected, "{case}");
        check!(
            link.arm.get() == expected.is_none(),
            "{case}: the primary synced"
        );
    }
}

/// A land's rest is its own: a hold between two lands starts it over.
#[test]
fn a_land_on_the_ground_after_another_starts_its_rest_over() {
    let (mut commander, link) = armed_at_rest(CONFIG);
    let armed = [land(), hover_at(0.0), land(), land()].map(|input| {
        link.input.set(Some(input));
        rest(&mut commander, Some(true)).arm
    });
    check!(armed == [true, true, true, false]);
}

/// A land on the ground disarms after the touchdown hold with the link lost too, before a longer
/// `ground_disarm_after_s` is up: one the link flew when it was lost keeps its rest, and one the
/// fallback starts at `land_after_s` rests from there (#1066).
#[test]
fn a_land_on_the_ground_waits_for_no_ground_disarm_once_the_link_is_lost() {
    let config = FailsafeConfig {
        ground_disarm_after_s: 60.0,
        ..CONFIG
    };
    let lands = FailsafeConfig {
        land_after_s: 1.0, // the second tick
        ..config
    };
    // (case, config, the link's land before the loss, the tick after it that disarms)
    let rows = [
        ("landing when lost", config, true, Some(0)),
        ("lands at FS_LAND_AFTER", lands, false, Some(2)),
        ("never lands", config, false, None),
    ];
    for (case, config, landing, expected) in rows {
        let (mut commander, link) = armed_at_rest(config);
        if landing {
            link.input.set(Some(land()));
            check!(rest(&mut commander, Some(true)).arm, "{case}");
        }
        link.since_s.set(Some(0.6));
        let disarmed = (0..20).position(|_| !rest(&mut commander, Some(true)).arm);
        check!(disarmed == expected, "{case}");
    }
}

/// `FS_TD_HOLD` changed during a land on the ground starts its rest over, on the new hold, and
/// the land still disarms.
#[test]
fn a_new_touchdown_hold_restarts_a_land_on_the_ground() {
    // (the new hold in s, the tick of the land after it that disarms)
    for (hold_s, expected) in [(0.9, 1), (1.5, 2)] {
        let (mut commander, link) = armed_at_rest(CONFIG);
        link.input.set(Some(land()));
        check!(rest(&mut commander, Some(true)).arm);
        let params = commander.params_mut().expect("params");
        assert!(params.set_param("FS_TD_HOLD", hold_s).is_ok());
        let disarmed = (0..10).position(|_| !rest(&mut commander, Some(true)).arm);
        check!(disarmed == Some(expected), "{hold_s} s");
    }
}

/// The link drops during an armed land: the hold finishes it, and the failsafe disarms on
/// touchdown, keeping the descent it saw before the drop.
#[test]
fn the_hold_finishes_a_land_the_link_dropped() {
    use FailsafeState::{Fallback as F, Primary as P};
    // As above: 0.35 s ticks, so three stopped ticks touch down and one fresh tick recovers.
    const TICK_S: f32 = 0.35;
    let (fresh, stale) = (Some(0.0), Some(0.6));
    // (case, since, Arm message, input if changed, vertical speed, expected state, arm)
    type Row = (
        &'static str,
        Option<f32>,
        Option<bool>,
        Option<ControlInput>,
        f32,
        FailsafeState,
        bool,
    );
    let armed_land: [Row; 4] = [
        (
            "hears the link",
            fresh,
            None,
            Some(hover_at(5.0)),
            0.0,
            P,
            false,
        ),
        ("arms", fresh, Some(true), None, 0.0, P, true),
        ("land", fresh, None, Some(land()), 0.0, P, true),
        ("descending", fresh, None, None, -0.7, P, true),
    ];
    let scenarios: [(&str, &[Row]); 2] = [
        (
            "dropped mid-descent",
            &[
                ("the link drops: lands on", stale, None, None, -0.7, F, true),
                ("stopped", stale, None, None, 0.0, F, true),
                ("stopped 0.7 s", stale, None, None, 0.0, F, true),
                (
                    "stopped 1.05 s: down, disarmed",
                    stale,
                    None,
                    None,
                    0.0,
                    F,
                    false,
                ),
                ("stays disarmed", stale, None, None, 0.0, F, false),
                (
                    "the link is back, disarmed",
                    fresh,
                    None,
                    None,
                    0.0,
                    P,
                    false,
                ),
            ],
        ),
        (
            "dropped on the ground before touchdown",
            &[
                ("stopped", fresh, None, None, 0.0, P, true),
                ("stopped 0.7 s", fresh, None, None, 0.0, P, true),
                (
                    "the link drops at 1.05 s: down, disarmed",
                    stale,
                    None,
                    None,
                    0.0,
                    F,
                    false,
                ),
                ("stays disarmed", stale, None, None, 0.0, F, false),
            ],
        ),
    ];
    for (scenario, rows) in scenarios {
        let link = Rc::new(LinkScript::default());
        let mut commander =
            FailsafeCommander::new(Link(link.clone()), HoldCommander::default(), CONFIG)
                .expect("valid config");
        for (i, (case, since_s, arm, input, vertical_speed_mps, state, armed)) in
            armed_land.iter().chain(rows).enumerate()
        {
            link.since_s.set(*since_s);
            if let Some(arm) = arm {
                link.arm.set(*arm);
            }
            if input.is_some() {
                link.input.set(*input);
            }
            let command = commander.next_command(TICK_S, &sinking(*vertical_speed_mps));
            check!(
                commander.failsafe() == Some(*state),
                "{scenario}: tick {i}: {case}"
            );
            check!(command.arm == *armed, "{scenario}: tick {i}: {case}");
            if i >= 2 {
                check!(
                    command.input == land(),
                    "{scenario}: tick {i}: {case}: lands"
                );
            }
        }
        check!(commander.fallback().is_landing(), "{scenario}");
        check!(
            link.synced.get() == Some(false),
            "{scenario}: the primary synced"
        );
    }
}

/// A link lost for good: the hold flies, lands at its hold point after `land_after_s`, and the
/// failsafe disarms on touchdown. A link back mid-land takes the vehicle back as from the hold:
/// a waypoint at once, sticks once they move (#1034).
#[test]
fn a_link_lost_for_good_lands_and_disarms_on_touchdown() {
    use FailsafeState::{AwaitingSticks as A, Fallback as F, Primary as P};
    // 0.35 s ticks: the third stale tick reaches the 1 s `land_after_s`, three stopped ticks
    // pass the 1 s touchdown hold, and one fresh tick the 0.3 s recovery.
    const TICK_S: f32 = 0.35;
    let (fresh, stale) = (Some(0.0), Some(0.6));
    let config = FailsafeConfig {
        land_after_s: 1.0,
        ..CONFIG
    };
    let hold_land = ControlInput::Land(LandCommand::default()); // held at the origin
    #[derive(Clone, Copy, Debug, PartialEq)]
    enum Flies {
        Hold,
        Land,
        Link,
    }
    use Flies::{Hold, Land, Link as L};
    // (case, since, input if changed, vertical speed, expected state, arm, what flies)
    type Row = (
        &'static str,
        Option<f32>,
        Option<ControlInput>,
        f32,
        FailsafeState,
        bool,
        Flies,
    );
    let lost: [Row; 6] = [
        (
            "hears the link",
            fresh,
            Some(hover_at(5.0)),
            0.0,
            P,
            false,
            L,
        ),
        ("arms", fresh, None, 0.0, P, true, L),
        ("the link drops: holds", stale, None, 0.0, F, true, Hold),
        ("holding 0.7 s", stale, None, 0.0, F, true, Hold),
        ("held 1.05 s: lands", stale, None, 0.0, F, true, Land),
        ("descending", stale, None, -0.7, F, true, Land),
    ];
    let scenarios: [(&str, &[Row]); 3] = [
        (
            "never back",
            &[
                ("stopped", stale, None, 0.0, F, true, Land),
                ("stopped 0.7 s", stale, None, 0.0, F, true, Land),
                (
                    "stopped 1.05 s: down, disarmed",
                    stale,
                    None,
                    0.0,
                    F,
                    false,
                    Land,
                ),
                ("stays disarmed", stale, None, 0.0, F, false, Land),
            ],
        ),
        (
            "back with a waypoint mid-land",
            &[("back: the link flies", fresh, None, -0.7, P, true, L)],
        ),
        (
            "back with sticks mid-land",
            &[
                (
                    "back, sticks unmoved",
                    fresh,
                    Some(sticks(0.2, 0.0)),
                    -0.7,
                    A,
                    true,
                    Land,
                ),
                ("still unmoved: lands on", fresh, None, -0.7, A, true, Land),
                (
                    "moved: the pilot has them",
                    fresh,
                    Some(sticks(0.5, 0.0)),
                    -0.7,
                    P,
                    true,
                    L,
                ),
            ],
        ),
    ];
    for (scenario, rows) in scenarios {
        let link = Rc::new(LinkScript::default());
        let mut commander =
            FailsafeCommander::new(Link(link.clone()), HoldCommander::default(), config)
                .expect("valid config");
        for (i, (case, since_s, input, vertical_speed_mps, state, armed, flies)) in
            lost.iter().chain(rows).enumerate()
        {
            link.since_s.set(*since_s);
            if input.is_some() {
                link.input.set(*input);
            }
            if i == 1 {
                link.arm.set(true); // after the handover, which drops an earlier request
            }
            let command = commander.next_command(TICK_S, &sinking(*vertical_speed_mps));
            check!(
                commander.failsafe() == Some(*state),
                "{scenario}: tick {i}: {case}"
            );
            check!(command.arm == *armed, "{scenario}: tick {i}: {case}");
            let flew = match command.input {
                ControlInput::Waypoint(_) if *state != P => Hold,
                input if input == hold_land => Land,
                _ => L,
            };
            check!(flew == *flies, "{scenario}: tick {i}: {case}: flies");
        }
        if scenario == "never back" {
            check!(link.synced.get() == Some(false), "the primary synced");
        }
    }
}

/// Ticks of [`DT`] the 1 s re-arm quiet takes, clear of rounding.
const QUIET_TICKS: usize = 11;

/// A failsafe per `config`, over the scripted link and a [`HoldCommander`], whose land has just
/// touched down and disarmed: flown by the primary, or by the hold after the link went stale
/// once the descent stopped, and stays stale. The link asked to arm throughout.
fn touched_down(
    config: FailsafeConfig,
    by_fallback: bool,
) -> (FailsafeCommander<Link, HoldCommander>, Rc<LinkScript>) {
    let link = Rc::new(LinkScript::default());
    let mut commander =
        FailsafeCommander::new(Link(link.clone()), HoldCommander::default(), config)
            .expect("valid config");
    let mut tick = |since_s, vertical_speed_mps| {
        link.since_s.set(Some(since_s));
        commander.next_command(DT, &sinking(vertical_speed_mps))
    };
    link.input.set(Some(hover_at(5.0)));
    for _ in 0..4 {
        tick(0.0, 0.0);
    }
    link.arm.set(true);
    link.input.set(Some(land()));
    for _ in 0..5 {
        assert!(tick(0.0, -0.7).arm, "descending");
    }
    // Stale past the 0.5 s timeout: the hold finishes the land.
    let since_s = if by_fallback { 0.6 } else { 0.0 };
    let landed = (0..30).any(|_| {
        link.arm.set(true);
        !tick(since_s, 0.0).arm
    });
    let flew = if by_fallback {
        FailsafeState::Fallback
    } else {
        FailsafeState::Primary
    };
    assert!(landed && commander.failsafe() == Some(flew));
    assert!(link.synced.get() == Some(false) && !link.arm.get());
    (commander, link)
}

/// Ticks with the link's arm message each tick, if any: `Some(true)` is a request.
type ArmSteps = (usize, Option<bool>);

/// A companion that keeps repeating its arm request (#933) never re-arms the landed vehicle:
/// only a request after `rearm_quiet_s` without one does, as ArduPilot needs a mode change out of
/// land (`ModeLand::allows_arming`). Whichever commander finished the land, and with a link back
/// inside the quiet still asking: handed over disarmed, refused.
#[test]
fn re_arms_after_a_touchdown_only_on_a_request_after_the_quiet() {
    let every_other_tick = [(1, None), (1, Some(true))].repeat(25);
    // (case, steps of ticks and the arm message each; whether the last tick arms)
    let rows: [(&str, &[ArmSteps], bool); 6] = [
        ("requested throughout", &[(50, Some(true))], false),
        ("requested every other tick", &every_other_tick, false),
        ("dropped 0.9 s", &[(9, None), (1, Some(true))], false),
        (
            "dropped 0.9 s twice, a request between",
            &[(9, None), (1, Some(true)), (9, None), (1, Some(true))],
            false,
        ),
        (
            "a disarm, then a request 0.5 s on",
            &[(5, Some(false)), (1, Some(true))],
            false,
        ),
        (
            "dropped 1.1 s",
            &[(QUIET_TICKS, None), (1, Some(true))],
            true,
        ),
    ];
    let config = FailsafeConfig {
        rearm_quiet_s: 1.0,
        ..CONFIG
    };
    for by_fallback in [false, true] {
        for (case, steps, arms) in rows {
            let row = format!("{case}, landed by the fallback: {by_fallback}");
            let (mut commander, link) = touched_down(config, by_fallback);
            let mut armed = false;
            for &(ticks, arm) in steps {
                for _ in 0..ticks {
                    link.synced.set(None);
                    // The link is back, fresh.
                    armed = refuse_or_arm(&mut commander, &link, arm, &row);
                }
            }
            check!(armed == arms, "{row}");
            check!(
                commander.failsafe() == Some(FailsafeState::Primary),
                "{row}"
            );
        }
    }
}

/// Ticks `commander` with the link fresh and `arm` as its arm message, if any, checking a
/// refused request is synced away. Returns whether the vehicle is armed.
fn refuse_or_arm(
    commander: &mut FailsafeCommander<Link, HoldCommander>,
    link: &LinkScript,
    arm: Option<bool>,
    row: &str,
) -> bool {
    link.since_s.set(Some(0.0));
    if let Some(arm) = arm {
        link.arm.set(arm);
    }
    let armed = commander.next_command(DT, &sinking(0.0)).arm;
    if arm == Some(true) && !armed {
        check!(link.synced.get() == Some(false), "{row}: synced");
        check!(!link.arm.get(), "{row}: the latch cleared");
    }
    armed
}

/// The re-arm quiet is taken at the touchdown and counts no time on a tick whose `dt` isn't
/// finite; with none, a request after a tick without one arms.
#[test]
fn the_rearm_quiet_set_at_touchdown_holds_through_a_change_or_a_nan_tick() {
    let one_s = FailsafeConfig {
        rearm_quiet_s: 1.0,
        ..CONFIG
    };
    // No quiet: a request after a tick without one arms.
    let (mut commander, link) = touched_down(
        FailsafeConfig {
            rearm_quiet_s: 0.0,
            ..CONFIG
        },
        false,
    );
    refuse_or_arm(&mut commander, &link, None, "no quiet");
    check!(refuse_or_arm(&mut commander, &link, Some(true), "no quiet"));

    // A quiet of 0 written mid-hold applies from the next touchdown.
    let (mut commander, link) = touched_down(one_s, false);
    for _ in 0..5 {
        refuse_or_arm(&mut commander, &link, None, "set mid-hold");
    }
    assert!(commander.set_config(CONFIG).is_ok());
    let row = "set mid-hold";
    check!(!refuse_or_arm(&mut commander, &link, Some(true), row));

    // A NaN tick counts no time, and doesn't stop the quiet ending.
    for (after_nan, arms) in [(4, false), (6, true)] {
        let row = format!("a NaN tick, then {after_nan}");
        let (mut commander, link) = touched_down(one_s, false);
        for _ in 0..5 {
            refuse_or_arm(&mut commander, &link, None, &row);
        }
        commander.next_command(f32::NAN, &sinking(0.0));
        for _ in 0..after_nan {
            refuse_or_arm(&mut commander, &link, None, &row);
        }
        check!(
            refuse_or_arm(&mut commander, &link, Some(true), &row) == arms,
            "{row}"
        );
    }
}

fn absolute_rate() -> ControlInput {
    ControlInput::AbsoluteRate(crate::AbsoluteRateCommand {
        roll_radps: 12.0,
        thrust: 0.5,
        ..Default::default()
    })
}

/// A failsafe per `config` whose link armed the vehicle and flies `input`, fresh.
fn flying(
    config: FailsafeConfig,
    input: ControlInput,
) -> (FailsafeCommander<Link, Recorder>, Rc<LinkScript>) {
    let (mut commander, link, _) = failsafe_with(config);
    for _ in 0..5 {
        step(&mut commander, &link, Some(0.0), Some(true), Some(input));
    }
    assert!(commander.failsafe() == Some(FailsafeState::Primary));
    (commander, link)
}

/// A body-rate stream keeps turning the vehicle until the fallback flies, so it goes stale at
/// `rate_stream_timeout_s` (0.2 s); every other input keeps `timeout_s` (0.5 s).
#[test]
fn a_body_rate_stream_goes_stale_sooner_than_other_inputs() {
    use FailsafeState::{Fallback as F, Primary as P};
    let rate_sticks = ControlInput::Rate(RateCommand {
        throttle: 0.5,
        roll_rate: 1.0,
        ..Default::default()
    });
    let absolute_attitude = ControlInput::AbsoluteAttitude(AbsoluteAttitudeCommand {
        thrust: 0.5,
        ..Default::default()
    });
    // (case, input, seconds since the last message, who flies)
    let cases = [
        ("body rates, fresh", absolute_rate(), 0.15, P),
        (
            "body rates, past the rate timeout",
            absolute_rate(),
            0.25,
            F,
        ),
        ("body rates, past the timeout", absolute_rate(), 0.55, F),
        (
            "absolute attitude, past the rate timeout",
            absolute_attitude,
            0.25,
            P,
        ),
        (
            "absolute attitude, past the timeout",
            absolute_attitude,
            0.55,
            F,
        ),
        ("rate sticks, past the rate timeout", rate_sticks, 0.25, P),
        ("rate sticks, past the timeout", rate_sticks, 0.55, F),
        ("waypoint, past the rate timeout", hover_at(5.0), 0.25, P),
        ("land, past the rate timeout", land(), 0.25, P),
    ];
    for (case, input, since_s, state) in cases {
        let (mut commander, link) = flying(CONFIG, input);
        let command = step(&mut commander, &link, Some(since_s), None, None);
        check!(commander.failsafe() == Some(state), "{case}");
        check!(command.arm, "{case}: armed either way");
    }
}

/// A rate-stream timeout above `timeout_s` acts as `timeout_s`: a rate stream never outlasts
/// the other inputs.
#[test]
fn the_rate_stream_timeout_never_outlasts_the_timeout() {
    use FailsafeState::{Fallback as F, Primary as P};
    let config = FailsafeConfig {
        rate_stream_timeout_s: 0.8,
        ..CONFIG
    };
    // (seconds since the last message, who flies)
    for (since_s, state) in [(0.45, P), (0.55, F)] {
        let (mut commander, link) = flying(config, absolute_rate());
        step(&mut commander, &link, Some(since_s), None, None);
        check!(commander.failsafe() == Some(state), "{since_s} s");
    }
}

/// `set_config` takes a valid config from the next tick and keeps the current one on an
/// invalid one.
#[test]
fn set_config_applies_from_the_next_tick_and_rejects_an_invalid_one() {
    let (mut commander, link) = flying(CONFIG, absolute_rate());
    let invalid = FailsafeConfig {
        rate_stream_timeout_s: 0.0,
        ..CONFIG
    };
    assert!(commander.set_config(invalid).is_err());
    check!(*commander.config() == CONFIG);

    let longer = FailsafeConfig {
        rate_stream_timeout_s: 0.3,
        ..CONFIG
    };
    assert!(commander.set_config(longer).is_ok());
    check!(*commander.config() == longer);
    step(&mut commander, &link, Some(0.25), None, None);
    check!(commander.failsafe() == Some(FailsafeState::Primary));
}

/// The config is served as `FS_` params, in its own units, validated on write.
#[test]
fn serves_its_config_as_params() {
    let (mut commander, _, _) = failsafe();
    // (name, value read from CONFIG)
    let reads = [
        ("FS_TIMEOUT", 0.5),
        ("FS_RATE_TIMEOUT", 0.2),
        ("FS_RECOVER", 0.3),
        ("FS_STICK_DELTA", 0.1),
        ("FS_TD_SPD", DEFAULT_STOPPED_MPS),
        ("FS_TD_HOLD", DEFAULT_TOUCHDOWN_HOLD_S),
        ("FS_REARM_QUIET", 0.3),
        ("FS_LAND_AFTER", 0.0),
        ("FS_GND_DISARM", 2.0),
    ];
    let params = commander.params().expect("has params");
    check!(params.param_count() == reads.len());
    for (name, value) in reads {
        check!(params.param(name) == Some(value), "{name}");
    }

    let params = commander.params_mut().expect("has params");
    check!(params.set_param("FS_RATE_TIMEOUT", 0.3).is_ok());
    check!(params.set_param("FS_RATE_TIMEOUT", 0.0).is_err());
    check!(params.set_param("FS_TD_SPD", 0.5).is_err());
    check!(params.set_param("FS_REARM_QUIET", 2.0).is_ok());
    check!(params.set_param("FS_REARM_QUIET", -1.0).is_err());
    check!(params.set_param("FS_LAND_AFTER", 30.0).is_ok());
    check!(params.set_param("FS_LAND_AFTER", -1.0).is_err());
    check!(params.set_param("FS_GND_DISARM", 6.0).is_ok());
    check!(params.set_param("FS_GND_DISARM", -1.0).is_err());
    check!(commander.config().rearm_quiet_s == 2.0);
    check!(commander.config().land_after_s == 30.0);
    check!(commander.config().ground_disarm_after_s == 6.0);
    check!(commander.config().rate_stream_timeout_s == 0.3);
    check!(commander.config().touchdown.stopped_mps == DEFAULT_STOPPED_MPS);
}

/// A touchdown config written mid-land restarts touchdown detection: the land must descend
/// again before it reads as down. Any other change keeps it.
#[test]
fn a_new_touchdown_config_restarts_touchdown_detection() {
    // (case, config written after the descent, disarmed after the hold)
    let cases = [
        (
            "timeout changed",
            FailsafeConfig {
                timeout_s: 0.6,
                ..CONFIG
            },
            true,
        ),
        (
            "touchdown changed",
            FailsafeConfig {
                touchdown: TouchdownConfig {
                    hold_s: 0.45,
                    ..CONFIG.touchdown
                },
                ..CONFIG
            },
            false,
        ),
    ];
    for (case, config, disarmed) in cases {
        let (mut commander, link) = flying(CONFIG, land());
        link.since_s.set(Some(0.0));
        commander.next_command(DT, &sinking(-0.7));
        assert!(commander.set_config(config).is_ok());
        let mut command = Command::default();
        for _ in 0..12 {
            command = commander.next_command(DT, &sinking(0.0));
        }
        check!(command.arm != disarmed, "{case}");
    }
}

/// `testing::ConstantCommander`, as a link, is always fresh: a failsafe over it flies it.
#[test]
fn a_constant_commander_link_is_always_fresh() {
    let link = crate::testing::ConstantCommander::new(Command::default());
    check!(link.since_update_s() == Some(0.0));
}

/// Half a second of a land at `climb_mps`, with whether the wing may carry the vehicle handed over
/// (`None`: no hand-off).
fn land_on_the_wing(
    commander: &mut FailsafeCommander<Link, HoldCommander>,
    climb_mps: f32,
    wing_may_carry: Option<bool>,
) -> Command {
    if let Some(wing_may_carry) = wing_may_carry {
        commander.set_wing_may_carry(wing_may_carry);
    }
    let state = VehicleState {
        velocity_mps: Vec3::new(0.0, 0.0, climb_mps),
        ..Default::default()
    };
    commander.next_command(HALF_S, &state)
}

/// A land whose descent stops doesn't disarm while a wing may carry the vehicle, whichever
/// commander flies it, and does the 1 s hold after; a tick takes the hand-off, so one without
/// reads no wing (#1068).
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
        for lost in [false, true] {
            let (mut commander, link) = armed_at_rest(CONFIG);
            link.input.set(Some(land()));
            check!(land_on_the_wing(&mut commander, -0.7, yes).arm, "{case}");
            if lost {
                link.since_s.set(Some(CONFIG.timeout_s + 1.0));
            }
            let disarmed = readings
                .iter()
                .position(|&reading| !land_on_the_wing(&mut commander, 0.0, reading).arm);
            check!(disarmed == expected, "{case}, link lost: {lost}");
        }
    }
}
