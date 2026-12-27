use std::cell::{Cell, RefCell};
use std::rc::Rc;
use std::time::Duration;

use assert2::{assert, check};

use super::*;
use crate::stabilizers::plane::PlaneStabilizer;
use crate::tuning::Tunable;
use crate::tuning::autotune::{AutotuneEvent, AutotuneStatus, Outcome};
use crate::tuning::plant::{
    CONTROL_RADPS2, DAMPING_PER_S, MomentMixer, Wing, wing_config as config,
};
use crate::tuning::probe::test_buffer;
use crate::tuning::{IdentifyConfig, StepConfig, WingDesignConfig};
use crate::{
    AbsoluteAttitudeCommand, Actuator, ActuatorCommand, AttitudeSetpoint, Command, Commander,
    Configurable, ControlInput, FlightLoop, FlightRegime, Guidance, PlaneSetpoint, StateSource,
    VehicleState,
};

/// The flight loop's tick: 250 Hz.
const DT: f32 = 0.004;
/// Where the wing flies, in m.
const ALTITUDE_M: f32 = 100.0;

/// Knobs the tests turn while the loop flies.
#[derive(Clone)]
struct Controls {
    wing: Rc<RefCell<Wing>>,
    airspeed_mps: Rc<Cell<Option<f32>>>,
    altitude_m: Rc<Cell<f32>>,
    /// Guidance flies a tailsitter transition ramp.
    transition: Rc<Cell<bool>>,
}

impl Default for Controls {
    fn default() -> Self {
        Self {
            wing: Rc::default(),
            airspeed_mps: Rc::new(Cell::new(Some(15.0))),
            altitude_m: Rc::new(Cell::new(ALTITUDE_M)),
            transition: Rc::default(),
        }
    }
}

/// Armed, wings level.
struct Hold;

impl Commander for Hold {
    fn next_command(&mut self, _dt: f32, _state: &VehicleState) -> Command {
        Command::new(
            true,
            ControlInput::AbsoluteAttitude(AbsoluteAttitudeCommand {
                thrust: 0.5,
                ..Default::default()
            }),
        )
    }
}

/// A level plane attitude at half thrust, or a transition ramp (`Controls::transition`).
struct LevelGuidance(Controls);

impl Guidance for LevelGuidance {
    fn guide(
        &mut self,
        _dt: f32,
        _regime: FlightRegime,
        _input: &ControlInput,
        _state: &VehicleState,
    ) -> Setpoint {
        Setpoint::Plane(PlaneSetpoint {
            thrust: 0.5,
            transition: self.0.transition.get(),
            ..Default::default()
        })
    }
}

/// The [`Wing`] as a vehicle: moments in through `servos[0..3]`.
struct WingVehicle(Controls);

impl StateSource for WingVehicle {
    fn state(&mut self, _dt: Duration) -> VehicleState {
        let mut state = self.0.wing.borrow().state();
        state.airspeed_mps = self.0.airspeed_mps.get();
        state.position_m.z = self.0.altitude_m.get();
        state
    }
}

impl Actuator for WingVehicle {
    fn actuate(&mut self, command: &ActuatorCommand) {
        let servos = command.servos;
        let moments = Vec3::new(servos[0], servos[1], servos[2]);
        self.0.wing.borrow_mut().step(DT, moments);
    }
}

type WingLoop = FlightLoop<Hold, WingVehicle, LevelGuidance, PlaneStabilizer, MomentMixer, ()>;

/// An armed loop flying the wing level for a second.
fn flying() -> (WingLoop, Controls) {
    flying_on(PlaneStabilizer::new(config()))
}

/// [`flying`] on `stabilizer`.
fn flying_on<S: crate::Stabilizer>(
    stabilizer: S,
) -> (
    FlightLoop<Hold, WingVehicle, LevelGuidance, S, MomentMixer, ()>,
    Controls,
) {
    let controls = Controls::default();
    let mut flight_loop = FlightLoop::new(
        Hold,
        WingVehicle(controls.clone()),
        LevelGuidance(controls.clone()),
        stabilizer,
        MomentMixer,
        (),
    );
    flight_loop.lend_probe_buffer(test_buffer());
    flight_loop.prime();
    for _ in 0..250 {
        flight_loop.step(Duration::from_secs_f32(DT));
    }
    (flight_loop, controls)
}

fn started(flight_loop: &WingLoop, plan: &[StagePlan<PlaneSide>]) -> PlaneAutotune {
    let mut autotune =
        PlaneAutotune::new(plan, PlaneEnvelope::for_plane(&config())).expect("valid plan");
    autotune.start(flight_loop).expect("armed and idle");
    autotune
}

type Event = AutotuneEvent<PlaneLoop, PlaneAxisGains>;

/// Steps the loop and the supervisor until the run ends or `max_s` passes, calling `poke`
/// before each tick; returns the events in order.
fn run(
    flight_loop: &mut WingLoop,
    autotune: &mut PlaneAutotune,
    max_s: f32,
    mut poke: impl FnMut(&PlaneAutotune),
) -> Vec<Event> {
    let mut events = Vec::new();
    for _ in 0..(max_s / DT) as usize {
        poke(autotune);
        flight_loop.step(Duration::from_secs_f32(DT));
        if let Some(event) = autotune.update(flight_loop, DT) {
            events.push(event);
        }
        if !autotune.is_running() {
            break;
        }
    }
    events
}

const LOOPS: [PlaneLoop; 4] = [
    PlaneLoop::RollRate,
    PlaneLoop::PitchRate,
    PlaneLoop::Roll,
    PlaneLoop::Pitch,
];

#[test]
fn a_step_test_measures_each_loop_and_keeps_its_gains() {
    let (mut flight_loop, _) = flying();
    let plan = LOOPS.map(|target| StagePlan::plane_step_test(target, &config()));
    let mut autotune = started(&flight_loop, &plan);
    let events = run(&mut flight_loop, &mut autotune, 200.0, |_| {});

    let done: Vec<_> = events
        .iter()
        .filter_map(|event| match event {
            AutotuneEvent::StageDone {
                target,
                gains,
                outcome,
                steps,
                ..
            } => Some((*target, *gains, *outcome, steps.map(|s| s.count()))),
            _ => None,
        })
        .collect();
    assert!(done.len() == LOOPS.len(), "{events:?}");
    for ((target, gains, outcome, steps), expected) in done.into_iter().zip(LOOPS) {
        check!(target == expected);
        check!(gains == expected.gains(&config()), "{target:?}");
        check!(outcome == Outcome::Measured, "{target:?}");
        check!(steps == Some(6), "{target:?}");
    }
    check!(events.last() == Some(&AutotuneEvent::Complete));
    check!(*flight_loop.stabilizer().config() == config());
}

/// Each limit fails the stage it breaks: the wing banked or pitched past the envelope, its
/// airspeed out of the band, or sunk past the altitude loss. A missing airspeed breaks
/// nothing.
#[test]
fn breaches_fail_the_stage() {
    type Poke = fn(&Controls);
    let rows: [(&str, Poke, Option<AutotuneAbort>); 6] = [
        (
            "bank",
            |c| c.wing.borrow_mut().angles_rad.x = 1.2,
            Some(AutotuneAbort::Tilt),
        ),
        (
            "pitch",
            |c| c.wing.borrow_mut().angles_rad.y = -0.6,
            Some(AutotuneAbort::Tilt),
        ),
        (
            "slow",
            |c| c.airspeed_mps.set(Some(8.0)),
            Some(AutotuneAbort::AirspeedLow),
        ),
        (
            "fast",
            |c| c.airspeed_mps.set(Some(30.0)),
            Some(AutotuneAbort::AirspeedHigh),
        ),
        (
            "sink",
            |c| c.altitude_m.set(ALTITUDE_M - 50.0),
            Some(AutotuneAbort::AltitudeLoss),
        ),
        ("no airspeed", |c| c.airspeed_mps.set(None), None),
    ];
    for (case, poke, reason) in rows {
        let (mut flight_loop, controls) = flying();
        let mut autotune = started(
            &flight_loop,
            &[StagePlan::plane_step_test(PlaneLoop::Roll, &config())],
        );
        poke(&controls);
        let events = run(&mut flight_loop, &mut autotune, 1.0, |_| {});
        let failed = events.iter().find_map(|event| match event {
            AutotuneEvent::StageFailed { reason, .. } => Some(*reason),
            _ => None,
        });
        check!(failed == reason, "{case}: {events:?}");
        check!(*flight_loop.stabilizer().config() == config(), "{case}");
    }
}

#[test]
fn a_transition_mid_stage_stops_it() {
    let (mut flight_loop, controls) = flying();
    let mut autotune = started(
        &flight_loop,
        &[StagePlan::plane_step_test(PlaneLoop::Roll, &config())],
    );
    let events = run(&mut flight_loop, &mut autotune, 30.0, |autotune| {
        if matches!(autotune.status(), AutotuneStatus::Running { .. }) {
            controls.transition.set(true);
        }
    });
    check!(
        events.last()
            == Some(&AutotuneEvent::StageFailed {
                target: PlaneLoop::Roll,
                reason: AutotuneAbort::Interrupted,
            }),
        "{events:?}"
    );
}

/// A VTOL's hover probe, started from outside mid-run, holds the one probe buffer: the run
/// refuses to start, then fails its stage as interrupted when the probe can't start.
#[test]
fn a_probe_on_the_other_side_holding_the_buffer_fails_the_stage() {
    use crate::stabilizers::copter::TunedLoop;
    use crate::stabilizers::vtol::{TailsitterStabilizer, TailsitterStabilizerConfig};
    use crate::tuning::ProbeConfig;
    use crate::tuning::autotune::COPTER_RATE_STEP;

    let (mut flight_loop, _) = flying_on(TailsitterStabilizer::new(TailsitterStabilizerConfig {
        plane: config(),
        ..Default::default()
    }));
    let hover_step = ProbeConfig::Step(COPTER_RATE_STEP);
    let plan = [StagePlan::plane_step_test(PlaneLoop::Roll, &config())];
    let mut autotune =
        PlaneAutotune::new(&plan, PlaneEnvelope::for_plane(&config())).expect("valid plan");

    check!(flight_loop.start_probe(TunedLoop::RollRate, hover_step) == Ok(()));
    check!(autotune.start(&flight_loop) == Err(crate::tuning::autotune::StartError::NoProbeBuffer));
    flight_loop.stop_probe::<TunedLoop>();

    check!(autotune.start(&flight_loop) == Ok(()));
    check!(flight_loop.start_probe(TunedLoop::RollRate, hover_step) == Ok(()));
    let mut events = Vec::new();
    for _ in 0..(30.0 / DT) as usize {
        flight_loop.step(Duration::from_secs_f32(DT));
        events.extend(autotune.update(&mut flight_loop, DT));
        if !autotune.is_running() {
            break;
        }
    }
    check!(
        events.last()
            == Some(&AutotuneEvent::StageFailed {
                target: PlaneLoop::Roll,
                reason: AutotuneAbort::Interrupted,
            }),
        "{events:?}"
    );
}

#[test]
fn the_settle_reads_the_held_attitude() {
    let target = PlaneSide::attitude_target(&Setpoint::Plane(PlaneSetpoint {
        roll_rad: 0.3,
        pitch_rad: f32::NAN,
        ..Default::default()
    }));
    check!(target == Vec2::new(0.3, 0.0));
    let hover = Setpoint::Attitude(AttitudeSetpoint {
        roll_rad: 0.3,
        ..Default::default()
    });
    check!(PlaneSide::attitude_target(&hover) == Vec2::zeros());
}

#[test]
fn rejects_an_invalid_envelope() {
    let good = PlaneEnvelope::for_plane(&config());
    let rows: [(&str, PlaneEnvelope); 7] = [
        (
            "max_airspeed_mps",
            PlaneEnvelope {
                max_airspeed_mps: good.min_airspeed_mps,
                ..good
            },
        ),
        (
            "max_airspeed_mps",
            PlaneEnvelope {
                max_airspeed_mps: good.settle_airspeed.trim_mps,
                ..good
            },
        ),
        (
            "max_bank_rad",
            PlaneEnvelope {
                max_bank_rad: 0.0,
                ..good
            },
        ),
        (
            "settle.tilt_rad",
            PlaneEnvelope {
                max_pitch_rad: good.settle.tilt_rad,
                ..good
            },
        ),
        (
            "recovery_s",
            PlaneEnvelope {
                recovery_s: -1.0,
                ..good
            },
        ),
        (
            "settle_airspeed.band_mps",
            PlaneEnvelope {
                settle_airspeed: AirspeedSettle {
                    band_mps: 0.0,
                    ..good.settle_airspeed
                },
                ..good
            },
        ),
        (
            "settle_airspeed.max_change_mps2",
            PlaneEnvelope {
                settle_airspeed: AirspeedSettle {
                    max_change_mps2: f32::NAN,
                    ..good.settle_airspeed
                },
                ..good
            },
        ),
    ];
    check!(good.validate().is_ok());
    for (field, envelope) in rows {
        let error = envelope.validate().map_err(|e| e.field);
        check!(error == Err(field));
    }
}

#[test]
fn vtol_configs_hold_their_plane_side() {
    let mut quadplane = QuadPlaneStabilizerConfig::default();
    SideConfig::<PlaneSide>::side_mut(&mut quadplane).trim_airspeed_mps = 21.0;
    check!(quadplane.plane.trim_airspeed_mps == 21.0);
    let mut tailsitter = TailsitterStabilizerConfig::default();
    SideConfig::<PlaneSide>::side_mut(&mut tailsitter).trim_airspeed_mps = 19.0;
    check!(SideConfig::<PlaneSide>::side(&tailsitter).trim_airspeed_mps == 19.0);
}

/// While the commander maneuvers no probe starts and the settle doesn't time out; once it
/// stops, the stage runs.
#[test]
fn maneuvering_holds_probes_off() {
    let (mut flight_loop, _) = flying();
    let mut autotune = started(
        &flight_loop,
        &[StagePlan::plane_step_test(PlaneLoop::Roll, &config())],
    );
    autotune.set_maneuvering(true);
    let timeout_s = PlaneEnvelope::for_plane(&config()).settle_timeout_s;
    let events = run(&mut flight_loop, &mut autotune, timeout_s + 5.0, |_| {});
    check!(
        matches!(autotune.status(), AutotuneStatus::Settling { .. }),
        "{events:?}"
    );
    check!(Tunable::<PlaneLoop>::probe(flight_loop.stabilizer()).is_none());

    autotune.set_maneuvering(false);
    let events = run(&mut flight_loop, &mut autotune, 60.0, |_| {});
    check!(
        events.last() == Some(&AutotuneEvent::Complete),
        "{events:?}"
    );
}

/// The design fits each axis of the wing, designs its gains on the fit over several updates,
/// and verifies them in flight: each stage tuned, its feedforward the wing's damping over its
/// control, committed.
#[test]
fn a_design_tunes_each_axis_of_the_wing() {
    let (mut flight_loop, _) = flying();
    let plan = [PlaneLoop::Roll, PlaneLoop::Pitch]
        .map(|target| StagePlan::plane_design(target, &config()));
    let mut autotune = started(&flight_loop, &plan);
    let mut computed = false;
    let events = run(&mut flight_loop, &mut autotune, 300.0, |autotune| {
        computed |= matches!(autotune.status(), AutotuneStatus::Running { .. });
    });
    assert!(
        events.last() == Some(&AutotuneEvent::Complete),
        "{events:?}"
    );
    check!(computed);
    let tuned: Vec<_> = events
        .iter()
        .filter_map(|event| match event {
            AutotuneEvent::StageDone {
                target,
                gains,
                outcome,
                ..
            } => Some((*target, *gains, *outcome)),
            _ => None,
        })
        .collect();
    check!(tuned.len() == 2);
    let flown = *flight_loop.stabilizer().config();
    for (target, gains, outcome) in tuned {
        check!(outcome == Outcome::Tuned, "{target:?}");
        let ff = DAMPING_PER_S / CONTROL_RADPS2;
        check!(
            (gains.rate.ff / ff - 1.0).abs() < 0.05,
            "{target:?}: {gains:?}"
        );
        check!(target.gains(&flown) == gains, "{target:?}");
    }
}

/// A pitch design flown until it holds its first candidate: the loop, its knobs, the
/// supervisor, the events so far, and the committed pitch gains.
fn holding_a_candidate() -> (
    WingLoop,
    Controls,
    PlaneAutotune,
    Vec<Event>,
    PlaneAxisGains,
) {
    let (mut flight_loop, controls) = flying();
    let committed = PlaneLoop::Pitch.gains(&config());
    let mut autotune = started(
        &flight_loop,
        &[StagePlan::plane_design(PlaneLoop::Pitch, &config())],
    );
    let mut events = Vec::new();
    for _ in 0..(60.0 / DT) as usize {
        tick(&mut flight_loop, &mut autotune, &mut events);
        if flown_pitch(&flight_loop) != committed {
            break;
        }
    }
    assert!(flown_pitch(&flight_loop) != committed, "{events:?}");
    (flight_loop, controls, autotune, events, committed)
}

/// One tick of the loop and the supervisor, its event kept.
fn tick(flight_loop: &mut WingLoop, autotune: &mut PlaneAutotune, events: &mut Vec<Event>) {
    flight_loop.step(Duration::from_secs_f32(DT));
    if let Some(event) = autotune.update(flight_loop, DT) {
        events.push(event);
    }
}

/// The pitch gains the loop flies.
fn flown_pitch(flight_loop: &WingLoop) -> PlaneAxisGains {
    PlaneLoop::Pitch.gains(flight_loop.stabilizer().config())
}

/// Whether the stage failed.
fn failed(events: &[Event]) -> bool {
    events
        .iter()
        .any(|event| matches!(event, AutotuneEvent::StageFailed { .. }))
}

/// A breach ends a held candidate's hold, and the committed gains get `recovery_s` to bring the
/// wing back; the next candidate, held while they still recover and the wing is still outside,
/// waits on them, then goes in once it's back inside. Ending each such hold judged every
/// candidate on the one breach, a pair a tick, and failed the stage `Unverified` (#799).
#[test]
fn a_held_candidate_waits_while_the_committed_gains_recover() {
    let (mut flight_loop, controls, mut autotune, mut events, committed) = holding_a_candidate();
    controls.airspeed_mps.set(Some(30.0));
    // Under the 2 s recovery.
    for _ in 0..(1.5 / DT) as usize {
        tick(&mut flight_loop, &mut autotune, &mut events);
    }
    check!(!failed(&events), "{events:?}");
    check!(flown_pitch(&flight_loop) == committed);
    controls.airspeed_mps.set(Some(15.0));
    tick(&mut flight_loop, &mut autotune, &mut events);
    check!(flown_pitch(&flight_loop) != committed);
}

/// A wing still outside on the committed gains when their recovery runs out fails the stage on
/// the breach, as any other phase does, so the host's breach recovery runs: holding each next
/// candidate back for another recovery instead kept it outside about 15 s, until the stage
/// failed `Unverified`, which isn't a breach. Under the 2 s recovery, nothing fails.
#[test]
fn a_wing_still_outside_after_its_recovery_fails_on_the_breach() {
    let (mut flight_loop, controls, mut autotune, mut events, _) = holding_a_candidate();
    controls.airspeed_mps.set(Some(30.0));
    let mut failed_after_s = None;
    for n in 1..=(4.0 / DT) as usize {
        tick(&mut flight_loop, &mut autotune, &mut events);
        if failed(&events) {
            failed_after_s = Some(n as f32 * DT);
            break;
        }
    }
    let reason = events.iter().find_map(|event| match event {
        AutotuneEvent::StageFailed { reason, .. } => Some(*reason),
        _ => None,
    });
    check!(reason == Some(AutotuneAbort::AirspeedHigh), "{events:?}");
    check!(reason.is_some_and(|r| r.is_breach()));
    check!(
        failed_after_s.is_some_and(|s| (1.9..2.5).contains(&s)),
        "{failed_after_s:?}"
    );
    check!(*flight_loop.stabilizer().config() == config());
}

/// A breach after a freeze still ends a held candidate as a stall, recovering or not: the
/// vehicle moved while the host saw nothing.
#[test]
fn a_frozen_breach_ends_a_held_candidate_as_a_stall() {
    let (mut flight_loop, controls, mut autotune, mut events, _) = holding_a_candidate();
    controls.airspeed_mps.set(Some(30.0));
    // The first breach ends the hold; the next candidate waits on the recovering gains.
    for _ in 0..(1.0 / DT) as usize {
        tick(&mut flight_loop, &mut autotune, &mut events);
    }
    let before = events.len();
    autotune.note_stall();
    tick(&mut flight_loop, &mut autotune, &mut events);
    check!(
        events[before..]
            == [AutotuneEvent::Stalled {
                target: PlaneLoop::Pitch,
                measurement: None,
            }],
        "{events:?}"
    );
}

/// The airspeed at trim, band, and time, in m/s, m/s, and s.
type Airspeed = fn(f32, f32, f32) -> Option<f32>;

/// A probe waits for the airspeed to hold steady near trim: off trim past the band, or
/// swinging, the settle times out and the stage fails; steady, or without air data, it runs.
#[test]
fn the_settle_waits_for_steady_airspeed_near_trim() {
    let trim_mps = config().trim_airspeed_mps;
    let band_mps = PlaneEnvelope::for_plane(&config()).settle_airspeed.band_mps;
    // (row, airspeed at time t in s, the last event)
    let rows: [(&str, Airspeed, Event); 4] = [
        (
            "steady at trim",
            |trim, _, _| Some(trim),
            AutotuneEvent::Complete,
        ),
        (
            "off trim past the band",
            |trim, band, _| Some(trim + 1.5 * band),
            AutotuneEvent::StageFailed {
                target: PlaneLoop::Roll,
                reason: AutotuneAbort::NotSettled,
            },
        ),
        (
            // Inside the band but changing by up to 1.3 m/s²: a phugoid's swing.
            "swinging inside the band",
            |trim, band, t| Some(trim + 0.9 * band * (core::f32::consts::TAU * t / 4.0).sin()),
            AutotuneEvent::StageFailed {
                target: PlaneLoop::Roll,
                reason: AutotuneAbort::NotSettled,
            },
        ),
        ("no air data", |_, _, _| None, AutotuneEvent::Complete),
    ];
    for (row, airspeed, last) in rows {
        let (mut flight_loop, controls) = flying();
        let mut autotune = started(
            &flight_loop,
            &[StagePlan::plane_step_test(PlaneLoop::Roll, &config())],
        );
        let mut t = 0.0;
        let events = run(&mut flight_loop, &mut autotune, 120.0, |_| {
            t += DT;
            controls.airspeed_mps.set(airspeed(trim_mps, band_mps, t));
        });
        check!(events.last() == Some(&last), "{row}: {events:?}");
    }
}

#[test]
fn rejects_an_invalid_design_plan() {
    let good = PlaneDesignPlan::for_plane(PlaneLoop::Roll, &config());
    let rows = [
        (
            "identify",
            PlaneDesignPlan {
                identify: IdentifyConfig {
                    duration_s: 0.0,
                    ..good.identify
                },
                ..good
            },
        ),
        (
            "design",
            PlaneDesignPlan {
                design: WingDesignConfig {
                    max_moment: 0.0,
                    ..good.design
                },
                ..good
            },
        ),
        (
            "verify",
            PlaneDesignPlan {
                verify: StepConfig {
                    duration_s: 0.0,
                    ..good.verify
                },
                ..good
            },
        ),
        (
            "verify_rise_margin",
            PlaneDesignPlan {
                verify_rise_margin: 0.9,
                ..good
            },
        ),
        (
            "max_verify_pairs",
            PlaneDesignPlan {
                max_verify_pairs: 0,
                ..good
            },
        ),
        (
            "max_stalled",
            PlaneDesignPlan {
                max_stalled: 0,
                ..good
            },
        ),
        (
            "candidates_per_update",
            PlaneDesignPlan {
                candidates_per_update: 0,
                ..good
            },
        ),
    ];
    check!(good.validate().is_ok());
    // A section's error names the section; a count's, the field.
    for (name, plan) in rows {
        let error = plan.validate().expect_err(name);
        check!(
            error.sections().eq([name]) || error.field == name,
            "{error:?}"
        );
    }
}

/// A supervisor's error on a step test names its method's section under the plan's.
#[test]
fn a_bad_step_test_plan_reads_its_full_path() {
    let mut plan = StepTestPlan::plane(PlaneLoop::Roll, &config());
    plan.pairs = 0;
    let stage = StagePlan {
        target: PlaneLoop::Roll,
        method: PlaneMethod::StepTest(plan),
    };
    let error =
        PlaneAutotune::new(&[stage], PlaneEnvelope::for_plane(&config())).expect_err("no pairs");
    check!(error.sections().eq(["plan", "step_test"]));
    check!(error.field == "pairs");
}

/// A supervisor's error names every section down to the design plan's part, the deepest
/// chain an `InvalidConfig` holds (#1015).
#[test]
fn a_bad_design_plan_reads_its_full_path() {
    let mut plan = PlaneDesignPlan::for_plane(PlaneLoop::Roll, &config());
    plan.identify.duration_s = 0.0;
    let stage = StagePlan {
        target: PlaneLoop::Roll,
        method: PlaneMethod::Design(plan),
    };
    let error = PlaneAutotune::new(&[stage], PlaneEnvelope::for_plane(&config()))
        .expect_err("a bad identification");
    check!(error.sections().eq(["plan", "design", "identify"]));
    check!(error.field == "duration_s");
}

/// A design plan's targets come from the airframe's config: the axis's rate limit for the
/// identification and the design, the throw left by its trim, its integral limit and trim.
#[test]
fn a_design_plan_reads_the_airframe() {
    let mut airframe = config();
    airframe.max_attitude_rate_radps = Vec2::new(1.0, 0.5);
    airframe.rate.trim = Vec3::new(0.0, 0.25, 0.0);
    let plan = PlaneDesignPlan::for_plane(PlaneLoop::Pitch, &airframe);
    check!(plan.identify.amplitude == PLANE_IDENTIFY_SHARE * 0.5);
    check!(plan.design.max_rate_radps == 0.5);
    check!(plan.design.max_moment == PLANE_MOMENT_SHARE * 0.75);
    check!(plan.design.static_trim == 0.25);
    check!(plan.design.max_integral == airframe.rate.max_integral);
    check!(plan.verify == StepTestPlan::plane(PlaneLoop::Pitch, &airframe).step);
    check!(PlaneDesignPlan::for_plane(PlaneLoop::PitchRate, &airframe) == plan);
}

/// The step test's pitch step is held 4 s unless a dive at its angle would gain, on gravity
/// alone, more airspeed than lies between trim and the maximum; the roll step keeps its 4 s.
#[test]
fn the_pitch_step_is_held_within_the_airspeed_room() {
    let dive_mps2 = |amplitude_rad: f32| GRAVITY * amplitude_rad.sin();
    // (name, trim, maximum, pitch limit, loop, held for)
    let rows = [
        (
            "room for 4 s",
            15.0,
            25.0,
            PLANE_PITCH_STEP.amplitude,
            PlaneLoop::Pitch,
            4.0,
        ),
        (
            "4 m/s of room",
            14.0,
            18.0,
            PLANE_PITCH_STEP.amplitude,
            PlaneLoop::Pitch,
            4.0 / dive_mps2(10.0 * DEG),
        ),
        (
            "a 5° pitch limit's gentler dive",
            14.0,
            18.0,
            5.0 * DEG,
            PlaneLoop::Pitch,
            4.0,
        ),
        (
            "1 m/s of room",
            14.0,
            15.0,
            PLANE_PITCH_STEP.amplitude,
            PlaneLoop::Pitch,
            1.0 / dive_mps2(10.0 * DEG),
        ),
        (
            "roll",
            14.0,
            15.0,
            PLANE_PITCH_STEP.amplitude,
            PlaneLoop::Roll,
            4.0,
        ),
    ];
    for (name, trim_mps, max_mps, max_pitch_rad, target, held_s) in rows {
        let config = PlaneStabilizerConfig {
            trim_airspeed_mps: trim_mps,
            max_airspeed_mps: max_mps,
            max_pitch_rad,
            ..config()
        };
        let plan = StepTestPlan::plane(target, &config);
        check!(
            (plan.step.duration_s - held_s).abs() < 1e-4,
            "{name}: {}",
            plan.step.duration_s
        );
        check!(plan.validate().is_ok(), "{name}");
    }
}

/// A maximum airspeed at or below trim leaves a pitch step no time: the plan fails validation,
/// and the autotune names the maximum airspeed.
#[test]
fn a_pitch_step_without_airspeed_room_is_invalid() {
    for max_mps in [14.0, 13.0] {
        let config = PlaneStabilizerConfig {
            trim_airspeed_mps: 14.0,
            max_airspeed_mps: max_mps,
            ..config()
        };
        let plan = StepTestPlan::plane(PlaneLoop::Pitch, &config);
        check!(plan.validate().is_err(), "maximum {max_mps}");
        let stages = [StagePlan::plane_step_test(PlaneLoop::Pitch, &config)];
        let error = PlaneAutotune::new(&stages, PlaneEnvelope::for_plane(&config)).err();
        check!(
            error.map(|e| e.field) == Some("max_airspeed_mps"),
            "maximum {max_mps}"
        );
    }
}

/// The design verifies on the step test's pitch step, cut to the airspeed room, while its
/// model steps the full 4 s: on a window cut to the room no model settles at the design's
/// slowest time constant (#799).
#[test]
fn a_design_verifies_within_the_airspeed_room_on_a_full_model_step() {
    // (name, trim, maximum, verify held for)
    let rows = [
        ("room for 4 s", 15.0, 25.0, PLANE_PITCH_STEP.duration_s),
        (
            "4 m/s of room",
            14.0,
            18.0,
            4.0 / (GRAVITY * (10.0 * DEG).sin()),
        ),
    ];
    for (name, trim_mps, max_mps, held_s) in rows {
        let config = PlaneStabilizerConfig {
            trim_airspeed_mps: trim_mps,
            max_airspeed_mps: max_mps,
            ..config()
        };
        let plan = PlaneDesignPlan::for_plane(PlaneLoop::Pitch, &config);
        check!(
            plan.verify == StepTestPlan::plane(PlaneLoop::Pitch, &config).step,
            "{name}"
        );
        check!(
            (plan.verify.duration_s - held_s).abs() < 1e-4,
            "{name}: {}",
            plan.verify.duration_s
        );
        check!(
            plan.design.step_duration_s == PLANE_PITCH_STEP.duration_s,
            "{name}"
        );
        check!(plan.validate().is_ok(), "{name}");
    }
}
