//! Plane-side autotune in closed loop: the plane supervisor ([`PlaneAutotune`]) running its
//! stages on the airplane, the eXplora's plane side, and the quadplanes' cruise sides, from
//! plane flight in the attitude hold it flies in ([`PlaneTuneHold`]).

mod common;

use std::cell::RefCell;
use std::rc::Rc;
use std::time::Duration;

use assert2::check;

use lapwing::commanders::{PlaneTuneHold, PlaneTuneHoldConfig};
use lapwing::controllers::RateGains;
use lapwing::stabilizers::plane::{PlaneLoop, PlaneStabilizerConfig};
use lapwing::tuning::StepConfig;
use lapwing::tuning::StepSummary;
use lapwing::tuning::autotune::{
    AutotuneAbort, AutotuneEvent, AutotuneStatus, Outcome, PLANE_PITCH_STEP, PLANE_RATE_STEP,
    PlaneAutotune, PlaneEnvelope, PlaneMethod, PlaneSide, SideConfig, SideTunable, StagePlan,
};
use lapwing::tuning::{Measurement, WingDesign, WingModel};
use lapwing::{
    Command, Commander, ControlInput, FlightLoop, FlightMode, FlightRegime, Guidance, Mixer,
    Setpoint, Stabilizer, TelemetryPublisher, Vec2, Vehicle, VehicleState,
};
use lapwing_sim::airframes;

use common::hover_at;
use common::plane::{Interlude, PlanePlant, north_line, north_line_command, plane_pipeline};
use common::quadplane::{QuadPlanePlant, quadplane_pipeline_at};
use common::tailsitter::{TailsitterPlant, tailsitter_pipeline};

const DT: f32 = 0.004;

/// Seconds of plane flight on the lead before the hold takes over: the transition's wake and
/// the line's pitch settle.
const PLANE_LEAD_S: f32 = 15.0;
/// Seconds on the hold before the run starts.
const HOLD_LEAD_S: f32 = 5.0;
/// The most a lead may take to reach plane flight, in s.
const MAX_LEAD_S: f32 = 200.0;
/// The eXplora climbs this high on its rotors before transitioning, in m.
const EXPLORA_ALTITUDE_M: f32 = 120.0;
/// Seconds the eXplora's hover lead flies before the plane line: the climb to
/// [`EXPLORA_ALTITUDE_M`] at the hover's 3 m/s climb limit (40 s), plus 10 s to settle there.
const EXPLORA_HOVER_S: f32 = 50.0;

/// Flies `lead` until handed to the hold, then the shared [`PlaneTuneHold`].
struct LeadThenHold {
    lead: Box<dyn Commander>,
    hold: Rc<RefCell<PlaneTuneHold>>,
    holding: Rc<RefCell<bool>>,
}

impl Commander for LeadThenHold {
    fn next_command(&mut self, dt: f32, state: &VehicleState) -> Command {
        if *self.holding.borrow() {
            return self.hold.borrow_mut().next_command(dt, state);
        }
        self.lead.next_command(dt, state)
    }
}

/// An airframe whose plane side the tests tune.
#[derive(Clone, Copy, Debug)]
enum Subject {
    Plane,
    Explora,
    /// The eXplora with its plane side trimmed at this airspeed, in m/s, under
    /// [`FAST_FIT_MAX_AIRSPEED_MPS`], as RealFlight's fit runs at 18 m/s flew it
    /// (`PSTAB_ASPD_TRIM`, #648).
    ExploraTrimmedAt(f32),
    Cobra,
    /// The quadplane with this many times its yaw-rate roll moment (`c_roll_r`): in a bank it
    /// rolls further in, so holding the bank takes a steady aileron the fit from level flight
    /// doesn't see, as RealFlight's Titan Cobra does (#635).
    CobraRollingIn(f32),
    /// The quadplane with RealFlight's Titan Cobra's airspeed room: its maximum airspeed at
    /// [`REALFLIGHT_COBRA_MAX_PER_TRIM`] times its trim.
    CobraAtRealFlightAirspeeds,
    Alia,
    /// The Alia 250 with this plane roll rate I.
    AliaWithRollI(f32),
}

/// [`Subject::CobraRollingIn`]'s holding past: designed without its roll-in (feedforward at
/// the fit's damping over control, the rest from a level fit), its first 30° roll pair ends
/// 1.09 past with 0.002 given back, as RealFlight's Cobra ended 1.09–1.13 at 12.4 m/s and gave
/// back 0.01–0.03 (#635).
const HOLDS_PAST_C_ROLL_R_SCALE: f32 = 4.0;

/// [`Subject::CobraRollingIn`]'s swinging back but ending past: designed without its roll-in,
/// its pairs give back half their overshoot and end 1.03 past, as RealFlight's Cobra's did at
/// 14 m/s (0.04–0.07 over, ending 1.02–1.04) (#635).
const ENDS_PAST_C_ROLL_R_SCALE: f32 = 6.0;

/// RealFlight's Titan Cobra's maximum airspeed over its trim: `ARSPD_FBW_MAX` 18 m/s over
/// `PSTAB_ASPD_TRIM` 14 (`lapwing-sitl-realflight`'s `airframes::titan_cobra`). At the
/// sim quadplane's 15 m/s trim, 19.3 m/s: on time, its step test's 4 s 10° nose-down steps
/// each peak at 18.67–18.99 and the whole run at 19.15, as RealFlight's steps each peaked
/// 0.1–0.5 m/s under the Cobra's 18 (#787).
const REALFLIGHT_COBRA_MAX_PER_TRIM: f32 = 18.0 / 14.0;

const SUBJECTS: [Subject; 4] = [
    Subject::Plane,
    Subject::Explora,
    Subject::Cobra,
    Subject::Alia,
];

impl Subject {
    fn plane_config(self) -> PlaneStabilizerConfig {
        match self {
            Subject::Plane => airframes::plane().stabilizer,
            Subject::Explora | Subject::ExploraTrimmedAt(_) => self.explora().stabilizer.plane,
            Subject::Cobra | Subject::CobraRollingIn(_) | Subject::CobraAtRealFlightAirspeeds => {
                in_flight_quadplane(self).stabilizer.plane
            }
            Subject::Alia | Subject::AliaWithRollI(_) => self.alia().stabilizer.plane,
        }
    }

    fn hold_config(self) -> PlaneTuneHoldConfig {
        let (thrust, recover_to) = match self {
            Subject::Plane => (
                airframes::plane().guidance.cruise_thrust,
                FlightRegime::Plane,
            ),
            Subject::Explora | Subject::ExploraTrimmedAt(_) => (
                airframes::explora().guidance.plane.cruise_thrust,
                FlightRegime::Copter,
            ),
            Subject::Cobra | Subject::CobraRollingIn(_) | Subject::CobraAtRealFlightAirspeeds => (
                airframes::quadplane().guidance.plane.cruise_thrust,
                FlightRegime::Copter,
            ),
            Subject::Alia | Subject::AliaWithRollI(_) => (
                airframes::alia250().guidance.plane.cruise_thrust,
                FlightRegime::Copter,
            ),
        };
        let core = PlaneTuneHoldConfig::new(thrust, self.plane_config().trim_airspeed_mps);
        // The eXplora's thrust trim as the squared thrust curve moved its motors near its cruise
        // (lapwing-sitl-realflight's `airframes::explora_tune_hold`, #759): 4s³ at 0.85. Plain
        // products, not `powi`: its last bit differs between opt-levels, and so would the flight.
        let trim_scale = match self {
            Subject::Explora | Subject::ExploraTrimmedAt(_) => 4.0 * (0.85_f32 * 0.85 * 0.85),
            _ => 1.0,
        };
        PlaneTuneHoldConfig {
            recover_to,
            thrust_per_m: core.thrust_per_m * trim_scale,
            max_thrust_trim: core.max_thrust_trim * trim_scale,
            ..core
        }
    }

    /// The Alia 250 as this subject flies it: at its roll rate I if it has one.
    fn alia(self) -> airframes::QuadPlaneAirframe {
        let mut airframe = airframes::alia250();
        if let Subject::AliaWithRollI(i) = self {
            airframe.stabilizer.plane.rate.roll.i = i;
        }
        airframe
    }

    /// The eXplora as this subject flies it: trimmed at its airspeed if it has one.
    fn explora(self) -> airframes::TailsitterAirframe {
        let mut airframe = airframes::explora();
        if let Subject::ExploraTrimmedAt(trim_mps) = self {
            airframe.stabilizer.plane.trim_airspeed_mps = trim_mps;
            airframe.stabilizer.plane.max_airspeed_mps = FAST_FIT_MAX_AIRSPEED_MPS;
        }
        airframe
    }
}

/// What a run did: its events, and how far it flew from where the hold started.
struct Run {
    events: Vec<AutotuneEvent<PlaneLoop, lapwing::stabilizers::plane::PlaneAxisGains>>,
    /// The flight mode at the end.
    mode: FlightMode,
    /// The lowest altitude below the run's start, in m.
    max_sink_m: f32,
    /// Whether the hold turned back at least once.
    turned: bool,
    /// The plane config at the end, and at the start.
    config: (PlaneStabilizerConfig, PlaneStabilizerConfig),
    /// The fastest airspeed, in m/s.
    max_airspeed_mps: f32,
}

/// Flies `subject` into plane flight on its lead, hands it to the hold, then runs `plan`
/// within `envelope` from its plane side's own gains, recovering per the hold's config on a
/// breach and flying `after_s` more.
fn tune(
    subject: Subject,
    hold_config: PlaneTuneHoldConfig,
    plan: &[StagePlan<PlaneSide>],
    envelope: PlaneEnvelope,
    after_s: f32,
) -> Run {
    tune_from(subject, hold_config, plan, envelope, (after_s, None, None))
}

/// A slow host replayed into a run: from the start of `from`'s stage, the host turns slow
/// ([`PlaneAutotune::set_host_slow`]) for each stretch, as (onset, length) in s.
#[derive(Clone, Copy, Debug)]
struct SlowHost {
    from: PlaneLoop,
    stretches_s: &'static [(f32, f32)],
}

impl SlowHost {
    /// Whether the host is slow `since_s` after the stage started.
    fn is_slow(&self, since_s: f32) -> bool {
        self.stretches_s
            .iter()
            .any(|&(onset_s, length_s)| since_s >= onset_s && since_s < onset_s + length_s)
    }
}

/// [`tune`], the run started on `start`'s plane gains when given, on `slow`'s host when given.
fn tune_from(
    subject: Subject,
    hold_config: PlaneTuneHoldConfig,
    plan: &[StagePlan<PlaneSide>],
    envelope: PlaneEnvelope,
    (after_s, start, slow): (f32, Option<PlaneStabilizerConfig>, Option<SlowHost>),
) -> Run {
    let hold = Rc::new(RefCell::new(PlaneTuneHold::new(hold_config)));
    let holding = Rc::new(RefCell::new(false));
    let commander = |lead: Box<dyn Commander>| LeadThenHold {
        lead,
        hold: hold.clone(),
        holding: holding.clone(),
    };
    match subject {
        Subject::Plane => {
            let plant = PlanePlant::clean(airframes::plane());
            let lead: Box<dyn Commander> = Box::new(plant.line());
            let mut flight_loop = plane_pipeline(&plant, commander(lead), ());
            run(
                &mut flight_loop,
                (&hold, hold_config),
                &holding,
                plan,
                envelope,
                (after_s, start, slow),
            )
        }
        Subject::Cobra
        | Subject::CobraRollingIn(_)
        | Subject::CobraAtRealFlightAirspeeds
        | Subject::Alia
        | Subject::AliaWithRollI(_) => {
            let airframe = in_flight_quadplane(subject);
            let plant = QuadPlanePlant::clean(airframe);
            let lead: Box<dyn Commander> = Box::new(north_line(
                airframe.start.position_m.z,
                airframe.stabilizer.plane.trim_airspeed_mps,
            ));
            let mut flight_loop =
                quadplane_pipeline_at(&plant, airframe.start, commander(lead), ());
            run(
                &mut flight_loop,
                (&hold, hold_config),
                &holding,
                plan,
                envelope,
                (after_s, start, slow),
            )
        }
        Subject::Explora | Subject::ExploraTrimmedAt(_) => {
            let airframe = subject.explora();
            let plant = TailsitterPlant::clean(airframe);
            let trim_mps = airframe.stabilizer.plane.trim_airspeed_mps;
            let lead: Box<dyn Commander> = Box::new(Interlude::new(
                hover_at(EXPLORA_ALTITUDE_M),
                EXPLORA_HOVER_S,
                f32::INFINITY,
                north_line_command(EXPLORA_ALTITUDE_M, trim_mps),
            ));
            let mut flight_loop = tailsitter_pipeline(&plant, commander(lead), ());
            run(
                &mut flight_loop,
                (&hold, hold_config),
                &holding,
                plan,
                envelope,
                (after_s, start, slow),
            )
        }
    }
}

fn mode<C, V, G: Guidance, S, M, T>(flight_loop: &FlightLoop<C, V, G, S, M, T>) -> FlightMode {
    flight_loop
        .guidance()
        .flight_mode()
        .map_or(FlightMode::Plane, |report| report.mode)
}

/// Flies the lead into plane flight, hands over to the hold at the thrust the line flew
/// level on (a pilot's throttle for level flight), then runs `plan`.
fn run<C, V, G, S, M, T>(
    flight_loop: &mut FlightLoop<C, V, G, S, M, T>,
    (hold, hold_config): (&Rc<RefCell<PlaneTuneHold>>, PlaneTuneHoldConfig),
    holding: &Rc<RefCell<bool>>,
    plan: &[StagePlan<PlaneSide>],
    envelope: PlaneEnvelope,
    (after_s, start, slow): (f32, Option<PlaneStabilizerConfig>, Option<SlowHost>),
) -> Run
where
    C: Commander,
    V: Vehicle,
    G: Guidance,
    S: Stabilizer + SideTunable<PlaneSide>,
    M: Mixer,
    T: TelemetryPublisher,
{
    let tick = Duration::from_secs_f32(DT);
    let side = |flight_loop: &FlightLoop<C, V, G, S, M, T>| {
        *SideConfig::<PlaneSide>::side(flight_loop.stabilizer().config())
    };
    let (mut elapsed_s, mut plane_s) = (0.0, 0.0);
    let mut line_thrust = 0.0;
    while plane_s < PLANE_LEAD_S {
        flight_loop.step(tick);
        elapsed_s += DT;
        if mode(flight_loop) == FlightMode::Plane {
            plane_s += DT;
        }
        if let Setpoint::Plane(setpoint) = flight_loop.setpoint() {
            // The last second's mean.
            line_thrust += (setpoint.thrust - line_thrust) * DT;
        }
        assert!(elapsed_s < MAX_LEAD_S, "no plane flight");
    }
    *hold.borrow_mut() = PlaneTuneHold::new(PlaneTuneHoldConfig {
        thrust: line_thrust,
        ..hold_config
    });
    *holding.borrow_mut() = true;
    for _ in 0..(HOLD_LEAD_S / DT) as usize {
        flight_loop.step(tick);
    }

    if let Some(start) = start {
        let mut config = *flight_loop.stabilizer().config();
        *config.side_mut() = start;
        flight_loop
            .set_stabilizer_config(config)
            .expect("valid start gains");
    }
    let start = side(flight_loop);
    let start_altitude_m = flight_loop.state().position_m.z;
    flight_loop.lend_probe_buffer(Box::leak(Box::default()));
    let mut autotune = PlaneAutotune::new(plan, envelope).expect("valid plan");
    autotune.start(flight_loop).expect("armed");
    let (mut events, mut max_sink_m, mut turned) = (Vec::new(), 0.0f32, false);
    let mut max_airspeed_mps = 0.0f32;
    let mut after_left_s = after_s;
    // Seconds since `slow`'s stage started, once it has.
    let mut slow_stage_s: Option<f32> = None;
    for _ in 0..(1500.0 / DT) as usize {
        if let (Some(slow), Some(since_s)) = (slow, slow_stage_s.as_mut()) {
            autotune.set_host_slow(slow.is_slow(*since_s));
            *since_s += DT;
        }
        {
            let mut hold = hold.borrow_mut();
            hold.allow_turn(matches!(autotune.status(), AutotuneStatus::Settling { .. }));
            autotune.set_maneuvering(hold.turning());
            turned |= hold.turning();
        }
        flight_loop.step(tick);
        max_sink_m = max_sink_m.max(start_altitude_m - flight_loop.state().position_m.z);
        if let Some(airspeed_mps) = flight_loop.state().airspeed_mps {
            max_airspeed_mps = max_airspeed_mps.max(airspeed_mps);
        }
        if let Some(event) = autotune.update(flight_loop, DT) {
            if let (Some(slow), AutotuneEvent::StageStarted(target)) = (slow, &event)
                && *target == slow.from
            {
                slow_stage_s = Some(0.0);
            }
            if let AutotuneEvent::StageFailed { reason, .. } = event
                && reason.is_breach()
            {
                hold.borrow_mut().recover();
            }
            events.push(event);
        }
        if !autotune.is_running() {
            after_left_s -= DT;
            if after_left_s <= 0.0 {
                break;
            }
        }
    }
    Run {
        events,
        mode: mode(flight_loop),
        max_sink_m,
        turned,
        config: (side(flight_loop), start),
        max_airspeed_mps,
    }
}

/// The Alia 250's pitch step, in rad: its plane spec's 5° (`alia_plane.rs`). A 10° step from
/// the hold aborts as reversed.
const ALIA_PITCH_STEP_RAD: f32 = 5.0 * std::f32::consts::PI / 180.0;

/// `subject`'s step test, rate loops first: the plane defaults, with the Alia's own steps.
fn step_test_plan(subject: Subject) -> [StagePlan<PlaneSide>; 4] {
    let config = subject.plane_config();
    [
        PlaneLoop::RollRate,
        PlaneLoop::PitchRate,
        PlaneLoop::Roll,
        PlaneLoop::Pitch,
    ]
    .map(|target| {
        let mut plan = StagePlan::plane_step_test(target, &config);
        let PlaneMethod::StepTest(step_test) = &mut plan.method else {
            unreachable!("a step test's plan");
        };
        if let (Subject::Alia | Subject::AliaWithRollI(_), PlaneLoop::Pitch) = (subject, target) {
            step_test.step.amplitude = ALIA_PITCH_STEP_RAD;
        }
        plan
    })
}

/// Each stage's steps, in order.
fn measured(run: &Run) -> Vec<(PlaneLoop, Outcome, Option<StepSummary>)> {
    run.events
        .iter()
        .filter_map(|event| match event {
            AutotuneEvent::StageDone {
                target,
                outcome,
                steps,
                ..
            } => Some((*target, *outcome, *steps)),
            _ => None,
        })
        .collect()
}

/// On every model the plane step test runs each stage to its six steps from the hold, inside
/// the envelope, turning back when it flies past the return radius, and leaves the gains as
/// they were.
#[test]
fn the_step_test_runs_on_every_plane_side() {
    for subject in SUBJECTS {
        let config = subject.plane_config();
        let hold = PlaneTuneHoldConfig {
            return_radius_m: 1000.0,
            ..subject.hold_config()
        };
        let run = tune(
            subject,
            hold,
            &step_test_plan(subject),
            PlaneEnvelope::for_plane(&config),
            0.0,
        );
        let stages = measured(&run);
        assert!(
            run.events.last() == Some(&AutotuneEvent::Complete),
            "{subject:?}: {:?}",
            run.events.last()
        );
        assert!(stages.len() == 4, "{subject:?}");
        for (target, outcome, steps) in stages {
            assert!(outcome == Outcome::Measured, "{subject:?} {target:?}");
            assert!(
                steps.map(|s| s.count()) == Some(6),
                "{subject:?} {target:?}"
            );
        }
        assert!(run.turned, "{subject:?} turned back");
        assert!(run.config.0 == run.config.1, "{subject:?}");
    }
}

/// A breach ends the run on the last kept gains, and the hold recovers: a VTOL hovers on its
/// rotors where it was, the airplane flies on wings level.
#[test]
fn a_breach_recovers_per_airframe() {
    for (subject, recovered) in [
        (Subject::Cobra, FlightMode::Copter),
        (Subject::Explora, FlightMode::Copter),
        (Subject::Plane, FlightMode::Plane),
    ] {
        // 15° of bank: the roll step (20° on the Alia, 30° on the others) breaks it.
        let envelope = PlaneEnvelope {
            max_bank_rad: 15f32.to_radians(),
            ..PlaneEnvelope::for_plane(&subject.plane_config())
        };
        let plan = [StagePlan::plane_step_test(
            PlaneLoop::Roll,
            &subject.plane_config(),
        )];
        let run = tune(subject, subject.hold_config(), &plan, envelope, 40.0);
        assert!(
            run.events.last()
                == Some(&AutotuneEvent::StageFailed {
                    target: PlaneLoop::Roll,
                    reason: AutotuneAbort::Tilt,
                }),
            "{subject:?}: {:?}",
            run.events.last()
        );
        assert!(run.mode == recovered, "{subject:?}: {:?}", run.mode);
        assert!(
            run.max_sink_m < 20.0,
            "{subject:?} sank {} m",
            run.max_sink_m
        );
    }
}

/// When the hold's dive starts, in s after it takes over: the dive ends as the run starts,
/// [`HOLD_LEAD_S`] after the takeover.
const DIVE_START_S: f32 = HOLD_LEAD_S - 4.0;

/// The hold with its nose put down by `dive_rad` from [`DIVE_START_S`] until the run starts:
/// the 4 s, 10° dive a pitch step flies, leaving the wing below the height its thrust trim
/// holds and fast.
struct DivingHold {
    inner: LeadThenHold,
    dive_rad: f32,
    held_s: f32,
}

impl Commander for DivingHold {
    fn next_command(&mut self, dt: f32, state: &VehicleState) -> Command {
        let mut command = self.inner.next_command(dt, state);
        if !*self.inner.holding.borrow() {
            return command;
        }
        let diving = (DIVE_START_S..HOLD_LEAD_S).contains(&self.held_s);
        self.held_s += dt;
        if let (true, ControlInput::AbsoluteAttitude(attitude)) = (diving, &mut command.input) {
            attitude.pitch_rad -= self.dive_rad;
        }
        command
    }
}

/// After a 10° pitch step's dive the step test still settles and runs: the hold's thrust trim
/// keeps the airspeed out of the settle band until it climbs back to about its start height,
/// 22 s on the sim's eXplora. RealFlight's eXplora failed `NotSettled` on its first stage
/// after every design (#945).
#[test]
fn the_step_test_settles_after_a_pitch_steps_dive() {
    let subject = Subject::Explora;
    let airframe = subject.explora();
    let config = airframe.stabilizer.plane;
    let hold_config = PlaneTuneHoldConfig {
        return_radius_m: 1000.0,
        ..subject.hold_config()
    };
    let hold = Rc::new(RefCell::new(PlaneTuneHold::new(hold_config)));
    let holding = Rc::new(RefCell::new(false));
    let lead: Box<dyn Commander> = Box::new(Interlude::new(
        hover_at(EXPLORA_ALTITUDE_M),
        EXPLORA_HOVER_S,
        f32::INFINITY,
        north_line_command(EXPLORA_ALTITUDE_M, config.trim_airspeed_mps),
    ));
    let commander = DivingHold {
        inner: LeadThenHold {
            lead,
            hold: hold.clone(),
            holding: holding.clone(),
        },
        // The hold's 1–2° of nose up less 11°: about the 10° nose down of a pitch step.
        dive_rad: 11f32.to_radians(),
        held_s: 0.0,
    };
    let plant = TailsitterPlant::clean(airframe);
    let mut flight_loop = tailsitter_pipeline(&plant, commander, ());
    let plan = [StagePlan::plane_step_test(PlaneLoop::RollRate, &config)];
    let run = run(
        &mut flight_loop,
        (&hold, hold_config),
        &holding,
        &plan,
        PlaneEnvelope::for_plane(&config),
        (0.0, None, None),
    );
    check!(
        run.events.last() == Some(&AutotuneEvent::Complete),
        "{:?}",
        run.events.last()
    );
}

/// The Alia 250's largest roll overshoot, as a fraction of the step: its plane spec's
/// (`alia_plane.rs`), where its 12°/s roll rate limit holds every roll step to a ramp.
const ALIA_MAX_ROLL_OVERSHOOT: f32 = 0.15;

/// The Alia's pitch steps may overshoot by this fraction, past ArduPilot's 0.05
/// ([`common::spec::MAX_OVERSHOOT`]), because they start 20 s from a hover, before the transition
/// has settled: the design from a third of its gains, on three times the roll I, measures 0.0514
/// nose down. Settled (40 s on), the same gains overshoot 0.039 nose down and 0.044 nose up. The
/// hover's altitude gains move the leftover, not the loop: core's measure 0.046 at 20 s and 0.051
/// at 22 s, and the same once settled (#1083). Starting later instead would trade this for the
/// clip band: settled, the nose-up step clips 0.052 to 0.056 s on either hover gains, against the
/// 0.022 s allowed.
const ALIA_MAX_PITCH_OVERSHOOT: f32 = 0.055;

/// `subject`'s design, roll then pitch: the plane defaults, with the Alia's own steps and roll
/// overshoot.
fn design_plan(subject: Subject, config: &PlaneStabilizerConfig) -> [StagePlan<PlaneSide>; 2] {
    [PlaneLoop::Roll, PlaneLoop::Pitch].map(|target| {
        let mut plan = StagePlan::plane_design(target, config);
        let PlaneMethod::Design(design) = &mut plan.method else {
            unreachable!("a design's plan");
        };
        match (subject, target) {
            (Subject::Alia | Subject::AliaWithRollI(_), PlaneLoop::Roll) => {
                design.design.max_overshoot = ALIA_MAX_ROLL_OVERSHOOT;
            }
            (Subject::Alia | Subject::AliaWithRollI(_), PlaneLoop::Pitch) => {
                design.verify.amplitude = ALIA_PITCH_STEP_RAD;
                design.design.amplitude_rad = ALIA_PITCH_STEP_RAD;
            }
            _ => {}
        }
        plan
    })
}

/// `config`'s rate gains (P, I, and feedforward, both axes) times `factor`.
fn scaled(config: PlaneStabilizerConfig, factor: f32) -> PlaneStabilizerConfig {
    let mut scaled = config;
    for gains in [&mut scaled.rate.roll, &mut scaled.rate.pitch] {
        gains.p *= factor;
        gains.i *= factor;
        gains.ff *= factor;
    }
    scaled
}

/// The plane spec's misses on `subject` flying `config` (`common::plane_spec`): the roll step
/// capped at its bank limit, the Alia's 5° pitch step and its own overshoots.
fn spec_misses(subject: Subject, config: PlaneStabilizerConfig) -> Vec<String> {
    use common::plane_spec::{PITCH_STEP, ROLL_STEP, misses_on};
    let roll = StepConfig {
        amplitude: ROLL_STEP.amplitude.min(config.max_bank_rad),
        ..ROLL_STEP
    };
    let (pitch, max_overshoot) = match subject {
        Subject::Alia | Subject::AliaWithRollI(_) => (
            StepConfig {
                amplitude: ALIA_PITCH_STEP_RAD,
                ..PITCH_STEP
            },
            [ALIA_MAX_ROLL_OVERSHOOT, ALIA_MAX_PITCH_OVERSHOOT],
        ),
        _ => (PITCH_STEP, [common::spec::MAX_OVERSHOOT; 2]),
    };
    let steps = [roll, pitch];
    match subject {
        Subject::Plane => {
            let mut airframe = airframes::plane();
            airframe.stabilizer = config;
            misses_on(&PlanePlant::clean(airframe), steps, max_overshoot)
        }
        Subject::Explora | Subject::ExploraTrimmedAt(_) => {
            let mut airframe = subject.explora();
            airframe.stabilizer.plane = config;
            misses_on(&TailsitterPlant::clean(airframe), steps, max_overshoot)
        }
        Subject::Cobra
        | Subject::CobraRollingIn(_)
        | Subject::CobraAtRealFlightAirspeeds
        | Subject::Alia
        | Subject::AliaWithRollI(_) => {
            let mut airframe = in_flight_quadplane(subject);
            airframe.stabilizer.plane = config;
            misses_on(&QuadPlanePlant::clean(airframe), steps, max_overshoot)
        }
    }
}

/// `subject`'s quadplane (the Cobra's, the Alia's), started in flight: height counts from
/// there, so the transition's floors are off; the envelope guards height instead.
fn in_flight_quadplane(subject: Subject) -> airframes::QuadPlaneAirframe {
    let mut airframe = match subject {
        Subject::Alia | Subject::AliaWithRollI(_) => subject.alia(),
        _ => airframes::quadplane(),
    };
    if let Subject::CobraRollingIn(scale) = subject {
        airframe.model.wing.aero.c_roll_r *= scale;
    }
    if let Subject::CobraAtRealFlightAirspeeds = subject {
        let plane = &mut airframe.stabilizer.plane;
        plane.max_airspeed_mps = REALFLIGHT_COBRA_MAX_PER_TRIM * plane.trim_airspeed_mps;
    }
    airframe.guidance.transition.min_height_m = 0.0;
    airframe.guidance.transition.plane_min_height_m = 0.0;
    airframe
}

/// From its own gains, a third of them, or three times them, the design tunes `subject`'s roll
/// and pitch to the plane spec.
fn design_converges(subject: Subject) {
    for (start_name, factor) in [("own", 1.0), ("x0.3", 0.3), ("x3", 3.0)] {
        let run = design_run(subject, scaled(subject.plane_config(), factor));
        let tuned = run.config.0;
        check!(
            run.events.last() == Some(&AutotuneEvent::Complete),
            "{subject:?} {start_name}: {:?}",
            run.events.last()
        );
        let misses = spec_misses(subject, tuned);
        check!(
            misses.is_empty(),
            "{subject:?} {start_name}: {misses:?} on roll {:?} τ {}, pitch {:?} τ {}",
            tuned.rate.roll,
            tuned.time_constant_s.x,
            tuned.rate.pitch,
            tuned.time_constant_s.y
        );
    }
}

/// The design of `subject`'s roll and pitch from `start`, its hold far from turning back.
fn design_run(subject: Subject, start: PlaneStabilizerConfig) -> Run {
    design_run_on(subject, start, &design_plan(subject, &start))
}

/// [`design_run`] on `plan`.
fn design_run_on(
    subject: Subject,
    start: PlaneStabilizerConfig,
    plan: &[StagePlan<PlaneSide>],
) -> Run {
    let hold = PlaneTuneHoldConfig {
        return_radius_m: 1000.0,
        ..subject.hold_config()
    };
    let envelope = PlaneEnvelope::for_plane(&start);
    tune_from(subject, hold, plan, envelope, (0.0, Some(start), None))
}

#[test]
fn the_design_tunes_the_airplane_to_the_spec() {
    design_converges(Subject::Plane);
}

#[test]
fn the_design_tunes_the_explora_to_the_spec() {
    design_converges(Subject::Explora);
}

#[test]
fn the_design_tunes_the_titan_cobra_to_the_spec() {
    design_converges(Subject::Cobra);
}

/// RealFlight's slow stretches through the Titan Cobra's pitch design stage on #768's d1 run,
/// as (onset, length) in s from the stage's start: its fit ended at 7.9 s and the stage failed
/// `Stalled` at 34.4 s, its verify steps each stopped by a dip; the rest is the same run's
/// pacing after, on its flight home (#777).
const D1_PITCH_SLOW_S: &[(f32, f32)] = &[
    (1.32, 0.47),
    (2.28, 0.51),
    (14.03, 0.55),
    (18.57, 0.56),
    (20.64, 0.67),
    (22.14, 0.62),
    (25.74, 0.56),
    (30.41, 0.43),
    (34.38, 0.6),
    (36.0, 1.08),
    (37.94, 0.61),
    (46.28, 0.39),
    (51.84, 0.57),
    (58.97, 0.55),
    (66.03, 0.56),
    (68.07, 0.55),
    (70.15, 0.58),
];

/// [`D1_PITCH_SLOW_S`] on #768's d4 run: its fit ended at 8.0 s and the stage failed `Stalled`
/// at 23.2 s (#777).
const D4_PITCH_SLOW_S: &[(f32, f32)] = &[
    (9.83, 1.22),
    (12.89, 0.68),
    (15.98, 1.13),
    (18.51, 0.6),
    (20.65, 0.4),
    (23.22, 0.62),
    (27.23, 0.95),
    (30.33, 0.6),
    (39.06, 0.56),
    (40.49, 0.72),
    (51.92, 0.97),
    (56.38, 0.39),
    (65.08, 0.32),
    (70.68, 0.58),
];

/// Stalled probes in a row on the pitch stage: the longest run of `Stalled` events between
/// measurements.
fn most_pitch_stalls_in_a_row(run: &Run) -> usize {
    let (mut pitch, mut in_row, mut most) = (false, 0, 0);
    for event in &run.events {
        match event {
            AutotuneEvent::StageStarted(target) => pitch = *target == PlaneLoop::Pitch,
            AutotuneEvent::Stalled { .. } if pitch => {
                in_row += 1;
                most = most.max(in_row);
            }
            AutotuneEvent::Measured { .. } => in_row = 0,
            _ => {}
        }
    }
    most
}

/// RealFlight's host-slow dips stop the Titan Cobra's pitch verify steps several in a row,
/// each run again, and the design completes on the gains it designs on a host that keeps time.
/// On #768's d1 and d4 the sim's stage sees 3 and 4 stalls in a row, which failed it on a
/// budget of 3 (#777).
#[test]
fn the_cobra_design_completes_through_realflights_slow_stretches() {
    let subject = Subject::Cobra;
    let start = subject.plane_config();
    let plan = design_plan(subject, &start);
    let hold = PlaneTuneHoldConfig {
        return_radius_m: 1000.0,
        ..subject.hold_config()
    };
    let envelope = PlaneEnvelope::for_plane(&start);
    let on_time = design_run_on(subject, start, &plan);
    check!(on_time.events.last() == Some(&AutotuneEvent::Complete));
    for (name, stretches_s) in [("d1", D1_PITCH_SLOW_S), ("d4", D4_PITCH_SLOW_S)] {
        let slow = SlowHost {
            from: PlaneLoop::Pitch,
            stretches_s,
        };
        let run = tune_from(
            subject,
            hold,
            &plan,
            envelope,
            (0.0, Some(start), Some(slow)),
        );
        check!(
            run.events.last() == Some(&AutotuneEvent::Complete),
            "{name}: {:?}",
            run.events.last()
        );
        check!(
            most_pitch_stalls_in_a_row(&run) >= 3,
            "{name}: {:?}",
            run.events
        );
        check!(run.config.0 == on_time.config.0, "{name}");
    }
}

/// RealFlight's slow stretches through the Titan Cobra's pitch step test on PR #784's three
/// runs, as (onset, length) in s from the stage's start. On run 2 its nose-down step stopped 6
/// times in a row and the step after passed the Cobra's 18 m/s at 109 s, failing the stage
/// `AirspeedHigh`; the rest is each run's pacing after (#787).
const STEP_TEST_RUN_1_PITCH_SLOW_S: &[(f32, f32)] = &[
    (7.56, 0.5),
    (13.13, 0.65),
    (18.24, 0.42),
    (21.42, 0.41),
    (23.83, 0.56),
    (26.37, 0.41),
    (32.61, 0.54),
    (33.98, 0.64),
    (38.14, 0.61),
    (44.33, 0.56),
    (51.58, 0.51),
    (55.66, 0.5),
    (57.1, 0.5),
    (68.71, 0.52),
    (71.53, 0.73),
    (78.02, 0.47),
    (81.1, 1.12),
    (86.63, 0.89),
    (89.77, 0.51),
    (93.96, 0.55),
    (97.0, 0.92),
    (99.49, 0.52),
    (107.08, 0.59),
    (114.47, 1.59),
    (116.91, 0.42),
    (120.38, 0.47),
];

/// [`STEP_TEST_RUN_1_PITCH_SLOW_S`] on run 2.
const STEP_TEST_RUN_2_PITCH_SLOW_S: &[(f32, f32)] = &[
    (0.8, 0.38),
    (10.92, 0.47),
    (12.03, 0.39),
    (13.33, 0.38),
    (14.03, 0.84),
    (20.01, 0.19),
    (23.77, 0.43),
    (37.13, 0.49),
    (51.35, 0.41),
    (66.63, 0.47),
    (69.79, 0.39),
    (76.05, 0.23),
    (78.88, 0.39),
    (79.96, 0.92),
    (87.58, 0.58),
    (91.09, 0.46),
    (97.29, 0.42),
    (101.32, 0.42),
    (103.95, 0.37),
    (121.29, 0.3),
    (123.83, 0.42),
    (128.09, 0.12),
];

/// [`STEP_TEST_RUN_1_PITCH_SLOW_S`] on run 3.
const STEP_TEST_RUN_3_PITCH_SLOW_S: &[(f32, f32)] = &[
    (20.85, 0.26),
    (21.75, 0.52),
    (27.33, 0.5),
    (28.45, 0.44),
    (29.38, 0.45),
    (31.44, 1.0),
    (41.09, 0.66),
    (43.31, 0.23),
    (46.18, 0.47),
    (49.81, 0.57),
    (68.11, 0.75),
    (72.62, 1.59),
    (78.48, 0.44),
    (93.29, 0.52),
    (104.53, 0.24),
    (109.1, 0.15),
    (127.87, 0.26),
    (128.93, 0.1),
];

/// How far under the maximum airspeed the Cobra's step test stays over the whole run, in m/s.
/// With its pitch steps cut to the airspeed room the run peaks 1.26–1.59 m/s under on time and
/// on runs 1–3; held 4 s, 0.14–0.30 under on time and on runs 1 and 3, and run 2's pass it.
/// 0.75 sits clear of both (#787).
const PITCH_STEP_TEST_AIRSPEED_MARGIN_MPS: f32 = 0.75;

/// On the Titan Cobra's airspeed room the pitch step test measures its six steps under the
/// maximum airspeed with a margin, on time and through each of RealFlight's slow stretches,
/// whose dips stop steps that then run again. Held the full 4 s, every row peaks within the
/// margin, and run 2's stretches end the stage `AirspeedHigh` as they did in RealFlight (#787).
#[test]
fn the_cobras_pitch_step_test_stays_under_its_maximum_airspeed_through_slow_stretches() {
    let subject = Subject::CobraAtRealFlightAirspeeds;
    let config = subject.plane_config();
    let hold = PlaneTuneHoldConfig {
        return_radius_m: 1000.0,
        ..subject.hold_config()
    };
    let envelope = PlaneEnvelope::for_plane(&config);
    for (name, stretches_s) in [
        ("on time", None),
        ("run 1", Some(STEP_TEST_RUN_1_PITCH_SLOW_S)),
        ("run 2", Some(STEP_TEST_RUN_2_PITCH_SLOW_S)),
        ("run 3", Some(STEP_TEST_RUN_3_PITCH_SLOW_S)),
    ] {
        let slow = stretches_s.map(|stretches_s| SlowHost {
            from: PlaneLoop::Pitch,
            stretches_s,
        });
        let run = tune_from(
            subject,
            hold,
            &step_test_plan(subject),
            envelope,
            (0.0, None, slow),
        );
        check!(
            run.events.last() == Some(&AutotuneEvent::Complete),
            "{name}: {:?}",
            run.events.last()
        );
        let pitch = measured(&run)
            .into_iter()
            .find(|(target, ..)| *target == PlaneLoop::Pitch);
        check!(
            pitch.and_then(|(_, _, steps)| steps).map(|s| s.count()) == Some(6),
            "{name}"
        );
        check!(
            run.max_airspeed_mps < config.max_airspeed_mps - PITCH_STEP_TEST_AIRSPEED_MARGIN_MPS,
            "{name}: {} m/s",
            run.max_airspeed_mps
        );
        let stalls = run
            .events
            .iter()
            .filter(|event| {
                matches!(
                    event,
                    AutotuneEvent::Stalled {
                        target: PlaneLoop::Pitch,
                        ..
                    }
                )
            })
            .count();
        check!(
            stretches_s.is_none() || stalls > 0,
            "{name}: no step stopped"
        );
    }
}

/// How far under the maximum airspeed the Cobra's design stays over the whole run, in m/s. With
/// its verify steps cut to the airspeed room, the runs from its own gains and from 0.3× and 3×
/// them peak 1.15–1.77 m/s under on time and on d1's and d4's stretches. Held 4 s, the same runs
/// peak 0.06–0.76 under, and on d1 from 0.3× and 3× pass it. 0.95 sits clear of both (#799).
const DESIGN_AIRSPEED_MARGIN_MPS: f32 = 0.95;

/// On the Titan Cobra's airspeed room the design completes under the maximum airspeed with a
/// margin, from its own gains and from 0.3× and 3× them, on time and through #768's d1 and d4
/// slow stretches, on the gains it designs with its verify steps held the full 4 s. Held 4 s,
/// every row peaks within the margin, and on d1 the runs from 0.3× and 3× pass the maximum, so
/// a candidate breaches and the stage fails `Unverified` (#799).
#[test]
fn the_cobras_design_stays_under_its_maximum_airspeed_through_slow_stretches() {
    let subject = Subject::CobraAtRealFlightAirspeeds;
    let hold = PlaneTuneHoldConfig {
        return_radius_m: 1000.0,
        ..subject.hold_config()
    };
    for (start_name, factor) in [("own", 1.0), ("x0.3", 0.3), ("x3", 3.0)] {
        let start = scaled(subject.plane_config(), factor);
        let envelope = PlaneEnvelope::for_plane(&start);
        let plan = design_plan(subject, &start);
        // Today's gains: the verify held the full 4 s, on time, where it stays under the
        // maximum.
        let mut full_plan = plan;
        let PlaneMethod::Design(pitch) = &mut full_plan[1].method else {
            unreachable!("a design's plan");
        };
        pitch.verify.duration_s = PLANE_PITCH_STEP.duration_s;
        let full = design_run_on(subject, start, &full_plan);
        check!(
            full.events.last() == Some(&AutotuneEvent::Complete),
            "{start_name}"
        );
        for (slow_name, stretches_s) in [
            ("on time", None),
            ("d1", Some(D1_PITCH_SLOW_S)),
            ("d4", Some(D4_PITCH_SLOW_S)),
        ] {
            let name = format!("{start_name} {slow_name}");
            let slow = stretches_s.map(|stretches_s| SlowHost {
                from: PlaneLoop::Pitch,
                stretches_s,
            });
            let run = tune_from(subject, hold, &plan, envelope, (0.0, Some(start), slow));
            check!(
                run.events.last() == Some(&AutotuneEvent::Complete),
                "{name}: {:?}",
                run.events.last()
            );
            check!(
                run.max_airspeed_mps < start.max_airspeed_mps - DESIGN_AIRSPEED_MARGIN_MPS,
                "{name}: {} m/s",
                run.max_airspeed_mps
            );
            check!(run.config.0 == full.config.0, "{name}");
            check!(
                stretches_s.is_none() || most_pitch_stalls_in_a_row(&run) > 0,
                "{name}: no step stopped"
            );
        }
    }
}

/// A candidate whose verify step carries the wing past the maximum airspeed fails, and the
/// committed gains bring it back before the next candidate goes in: the design flies on and
/// completes. With its verify held 4 s, the Cobra at its airspeed room passes the maximum on
/// d1's stretches from 0.3× and 3× its gains; when each held candidate went in while the wing
/// was still too fast, every one breached on its first tick, and the stage burned its eight
/// pairs in 8 ticks and failed `Unverified` (#799).
#[test]
fn the_design_flies_on_after_a_candidate_passes_the_maximum_airspeed() {
    let subject = Subject::CobraAtRealFlightAirspeeds;
    let hold = PlaneTuneHoldConfig {
        return_radius_m: 1000.0,
        ..subject.hold_config()
    };
    let slow = SlowHost {
        from: PlaneLoop::Pitch,
        stretches_s: D1_PITCH_SLOW_S,
    };
    for (start_name, factor) in [("x0.3", 0.3), ("x3", 3.0)] {
        let start = scaled(subject.plane_config(), factor);
        let mut plan = design_plan(subject, &start);
        let PlaneMethod::Design(pitch) = &mut plan[1].method else {
            unreachable!("a design's plan");
        };
        pitch.verify.duration_s = PLANE_PITCH_STEP.duration_s;
        let run = tune_from(
            subject,
            hold,
            &plan,
            PlaneEnvelope::for_plane(&start),
            (0.0, Some(start), Some(slow)),
        );
        check!(
            run.max_airspeed_mps > start.max_airspeed_mps,
            "{start_name}: no breach, {} m/s",
            run.max_airspeed_mps
        );
        check!(
            run.events.last() == Some(&AutotuneEvent::Complete),
            "{start_name}: {:?}",
            run.events.last()
        );
    }
}

/// A held bank that needs a steady aileron overshoots and stays past the target; the design
/// raises I rather than slowing the time constant, which only widens the offset (#635).
#[test]
fn the_design_tunes_a_cobra_that_holds_past_its_bank_to_the_spec() {
    design_converges(Subject::CobraRollingIn(HOLDS_PAST_C_ROLL_R_SCALE));
}

/// An overshoot part swing, part offset: the design raises I and slows the time constant
/// together, where a slower time constant alone left the offset. From a third of its gains it
/// lands 0.057 over on the spec's step, so only its own are held (#635).
#[test]
fn the_design_tunes_a_cobra_that_ends_past_its_bank_to_the_spec() {
    let subject = Subject::CobraRollingIn(ENDS_PAST_C_ROLL_R_SCALE);
    let run = design_run(subject, subject.plane_config());
    check!(
        run.events.last() == Some(&AutotuneEvent::Complete),
        "{:?}",
        run.events.last()
    );
    let misses = spec_misses(subject, run.config.0);
    check!(misses.is_empty(), "{misses:?}");
}

/// The quadplane's yaw-rate roll moments the rate step test is held on: from holding past its
/// bank to swinging back and ending past it, as #635's tests fly it.
const ROLLS_IN_C_ROLL_R_SCALES: [f32; 3] =
    [HOLDS_PAST_C_ROLL_R_SCALE, 5.0, ENDS_PAST_C_ROLL_R_SCALE];

/// The wings that roll into their turns the rate step is held on: the quadplane at
/// [`ROLLS_IN_C_ROLL_R_SCALES`], and the eXplora, whose turn's sideslip rolls it in over a few
/// tenths of a second (#769).
const ROLLS_IN: [Subject; 4] = [
    Subject::CobraRollingIn(ROLLS_IN_C_ROLL_R_SCALES[0]),
    Subject::CobraRollingIn(ROLLS_IN_C_ROLL_R_SCALES[1]),
    Subject::CobraRollingIn(ROLLS_IN_C_ROLL_R_SCALES[2]),
    Subject::Explora,
];

/// Most a flown rate step's end may differ from where the design's model ends it, as a share
/// of the step (#769). Measured: 0.015 on the eXplora, 0.008–0.015 on the quadplane.
const MAX_MODEL_END_ERROR: f32 = 0.03;

/// On a wing that rolls into its turns, the designed roll gains end the step test's 8°/s rate
/// steps within its settle band (10%) of the rate, and where the design's model ends them. On
/// the fitted damping over control alone the quadplane ended them 1.15–1.16, 1.23–1.24, and
/// 1.30–1.33 at 4, 5, and 6 times the yaw-rate roll moment, as RealFlight's Titan Cobra ended
/// 1.25–1.27 (#640). With the roll-in on the bank itself, the eXplora's model ended them at
/// 1.050 where it flew 1.105–1.147 (#769).
#[test]
fn the_designed_roll_gains_hold_a_rate_step_on_a_wing_that_rolls_in() {
    for subject in ROLLS_IN {
        let start = subject.plane_config();
        let plan = design_plan(subject, &start);
        let run = design_run_on(subject, start, &plan);
        check!(
            run.events.last() == Some(&AutotuneEvent::Complete),
            "{subject:?}: {:?}",
            run.events.last()
        );
        let tuned = run.config.0;
        let PlaneMethod::Design(roll) = &plan[0].method else {
            unreachable!("a design's plan");
        };
        let fit = wing_fit(&run, PlaneLoop::RollRate);
        let model_end = WingDesign::new(fit, roll.design).rate_step_end(tuned.rate.roll);
        let plan = [StagePlan::plane_step_test(PlaneLoop::RollRate, &tuned)];
        let hold = PlaneTuneHoldConfig {
            return_radius_m: 1000.0,
            ..subject.hold_config()
        };
        let steps = tune_from(
            subject,
            hold,
            &plan,
            PlaneEnvelope::for_plane(&tuned),
            (0.0, Some(tuned), None),
        );
        let Some((_, Outcome::Measured, Some(summary))) = measured(&steps).first().copied() else {
            panic!("{subject:?}: no rate steps in {:?}", steps.events);
        };
        let band = PLANE_RATE_STEP.settle_band;
        let ends = summary.final_value;
        check!(summary.count() == 6, "{subject:?}");
        check!(
            ends.min >= 1.0 - band && ends.max <= 1.0 + band,
            "{subject:?}: rate steps end {}–{} on roll {:?}",
            ends.min,
            ends.max,
            tuned.rate.roll
        );
        check!(
            (ends.min - model_end).abs() <= MAX_MODEL_END_ERROR
                && (ends.max - model_end).abs() <= MAX_MODEL_END_ERROR,
            "{subject:?}: rate steps end {}–{}, the model {model_end} on {fit:?}",
            ends.min,
            ends.max
        );
    }
}

/// The Alia 250 rolls into its banks as X-Plane's does (its yaw-rate roll moment fitted to
/// X-Plane's held aileron, #458), so its roll steps hold past the target until the rate loop's
/// I supplies the aileron; the design doubles I on each such pair and reaches it within its
/// eight (#537).
#[test]
fn the_design_tunes_the_alia_250_to_the_spec() {
    design_converges(Subject::Alia);
}

/// The Alia 250's roll design clip allowances its pitch design is held across: its step
/// tests' 0.25 s up to 0.5 s. From its own gains, roll designs P 0.0138 below 0.32 s and 0.0229
/// from there, and on the second, pitch's nose-down steps end 0.90 against the nose-up's
/// 1.005 until I supplies the moment (#688).
const ALIA_ROLL_CLIPS_S: [f32; 3] = [0.25, 0.35, 0.5];

/// The Alia's pitch design converges whatever roll gains it flies on: from its own gains, at
/// each of [`ALIA_ROLL_CLIPS_S`], both stages tune and meet the spec.
#[test]
fn the_alia_250s_pitch_design_converges_whatever_its_roll_design() {
    let subject = Subject::Alia;
    for clip_s in ALIA_ROLL_CLIPS_S {
        let start = subject.plane_config();
        let mut plan = design_plan(subject, &start);
        let PlaneMethod::Design(roll) = &mut plan[0].method else {
            unreachable!("a design's plan");
        };
        roll.design.max_saturated_s = clip_s;
        let run = design_run_on(subject, start, &plan);
        check!(
            run.events.last() == Some(&AutotuneEvent::Complete),
            "roll clip {clip_s} s: {:?}",
            run.events.last()
        );
        let misses = spec_misses(subject, run.config.0);
        check!(misses.is_empty(), "roll clip {clip_s} s: {misses:?}");
    }
}

/// The Alia 250's roll rate I the step spec allows (`alia250_meets_the_plane_step_spec` needs
/// 1.0 or more at its τ 0.7 s): its ends and middle. From 1.2 the ×3 pitch design's first
/// pair ends 0.982 and 0.917, close together but short, with a clip (#698).
const ALIA_ROLL_RATE_IS: [f32; 3] = [1.0, 2.0, 3.0];

/// The Alia's design tunes it to the spec from each start whatever its roll rate I, which
/// changes only the flight state its pitch stage starts from.
#[test]
fn the_design_tunes_the_alia_250_whatever_its_roll_rate_i() {
    for roll_i in ALIA_ROLL_RATE_IS {
        design_converges(Subject::AliaWithRollI(roll_i));
    }
}

/// A fit term the sim eXplora's cruise is held to: (loop, name, the term in a fit,
/// RealFlight's lowest and highest across its runs, most the sim's may fall outside them).
type FitRow = (
    PlaneLoop,
    &'static str,
    fn(&WingModel) -> f32,
    f32,
    f32,
    f32,
);

/// The eXplora's cruise fits as RealFlight's did (#587, #619; runs 1–3 at 13.8–13.9 m/s): its
/// pitch stiff in angle of attack and barely damped, a flying wing's, and its roll's damping
/// and control. Each margin is the sim's measured distance outside RealFlight's range, plus
/// room. Both fit from [`realflight_fit_start`]'s gains. RealFlight's runs predate the fit's
/// roll-in term, so the sim's roll damping and control, read with it, aren't quite the same
/// measurement (#640).
#[test]
fn explora_fits_as_in_realflight() {
    use PlaneLoop::{PitchRate, RollRate};
    let rows: [FitRow; 7] = [
        // Measured 23.4, inside.
        (RollRate, "damping", |m| m.damping_per_s, 22.9, 23.5, 2.0),
        // Measured 209, 25 above: the fit reads the sim eXplora rolling into its turns at
        // 9.3/s² over 0.3 s, and without that term its control at 194 (#640, #769).
        (
            RollRate,
            "control",
            |m| m.control_radps2,
            180.0,
            184.0,
            30.0,
        ),
        // Measured 60.5, 8.3 below: the stiffness barely follows `c_pitch_alpha` here.
        (
            PitchRate,
            "stiffness",
            |m| m.stiffness_per_s2,
            68.8,
            93.4,
            10.0,
        ),
        // Measured 0.85, inside.
        (PitchRate, "damping", |m| m.damping_per_s, 0.0, 1.3, 0.5),
        // Measured 86.3, 4.3 above: the cruise wash over the elevons. It moves with the roll
        // gains the pitch fit flies on: 86.8 on the roll fit's own feedforward, 88.8 on the
        // roll design's with the roll-in on the bank itself (#640), 86.3 lagged (#769).
        (PitchRate, "control", |m| m.control_radps2, 80.0, 82.0, 8.0),
        // Measured 18.7, 0.5 above.
        (
            PitchRate,
            "path turn",
            |m| m.path_turn_per_s,
            18.25,
            18.29,
            1.0,
        ),
        // Measured 0.091, 0.002 above.
        (
            PitchRate,
            "trim moment",
            |m| m.trim_moment,
            0.089,
            0.089,
            0.01,
        ),
    ];
    let run = design_run(Subject::Explora, realflight_fit_start());
    check_fits(&run, &rows);
}

/// Checks each of `rows` against `run`'s fit of its loop.
fn check_fits(run: &Run, rows: &[FitRow]) {
    for &(target, term, value, realflight_min, realflight_max, margin) in rows {
        let sim = value(&wing_fit(run, target));
        check!(
            sim >= realflight_min - margin && sim <= realflight_max + margin,
            "{target:?} {term}: {sim} against RealFlight's {realflight_min}–{realflight_max}"
        );
    }
}

/// `run`'s fit of `target`.
fn wing_fit(run: &Run, target: PlaneLoop) -> WingModel {
    let fit = run.events.iter().find_map(|event| match event {
        AutotuneEvent::Measured {
            target: measured,
            measurement: Measurement::Wing(model),
        } if *measured == target => Some(*model),
        _ => None,
    });
    fit.unwrap_or_else(|| panic!("no {target:?} fit in {:?}", run.events))
}

/// The eXplora's cruise at 18 m/s fits as RealFlight's did there (#648; runs 1–2 at 17.9 m/s,
/// trimmed at 18 and started on [`realflight_fast_fit_start`]'s gains): the elevons' pitch
/// authority and the flight path's turn grown with airspeed as RealFlight's, and the trim
/// command fallen. Margins as [`explora_fits_as_in_realflight`]'s. The pitch stiffness and
/// damping aren't held: they move with the start gains (#618), and RealFlight's two runs fit
/// 364 and 586/s².
#[test]
fn explora_fits_at_18_mps_as_in_realflight() {
    use PlaneLoop::{PitchRate, RollRate};
    let rows: [FitRow; 5] = [
        // Measured 28.5, 2.2 below.
        (RollRate, "damping", |m| m.damping_per_s, 30.7, 31.1, 5.0),
        // Measured 328, 9 above (305 without the fit's roll-in term, #640; 334 with it on the
        // bank itself, #769).
        (
            RollRate,
            "control",
            |m| m.control_radps2,
            316.0,
            319.0,
            20.0,
        ),
        // Measured 126, 3 above: the cruise wash over the elevons, which keeps their authority
        // growing slower than V² as RealFlight's does (V^1.65).
        (
            PitchRate,
            "control",
            |m| m.control_radps2,
            123.0,
            123.0,
            5.0,
        ),
        // Measured 23.10, 0.04 below.
        (
            PitchRate,
            "path turn",
            |m| m.path_turn_per_s,
            23.14,
            23.15,
            1.0,
        ),
        // Measured 0.0736, 0.0004 below.
        (
            PitchRate,
            "trim moment",
            |m| m.trim_moment,
            0.074,
            0.074,
            0.01,
        ),
    ];
    let run = design_run(
        Subject::ExploraTrimmedAt(FAST_FIT_MPS),
        realflight_fast_fit_start(),
    );
    check_fits(&run, &rows);
}

/// The eXplora's pitch trim command falls with airspeed as RealFlight's does: as V^-0.74 on
/// its level legs at 13.4–19 m/s, and V^-0.73 between its fits at 14 and 18 m/s
/// (`docs/findings/explora-trim-vs-airspeed.md`). The rate loop's airspeed scaling assumes
/// V^-2, so a trim that falls slower leaves its integral to unwind the difference.
#[test]
fn explora_trim_falls_with_airspeed_as_in_realflight() {
    let slow = design_run(Subject::Explora, realflight_fit_start());
    let fast = design_run(
        Subject::ExploraTrimmedAt(FAST_FIT_MPS),
        realflight_fast_fit_start(),
    );
    let trim = |run: &Run| wing_fit(run, PlaneLoop::PitchRate).trim_moment;
    let slow_mps = Subject::Explora.plane_config().trim_airspeed_mps;
    let exponent = (trim(&fast) / trim(&slow)).ln() / (FAST_FIT_MPS / slow_mps).ln();
    check!(
        (exponent - REALFLIGHT_TRIM_EXPONENT).abs() <= TRIM_EXPONENT_BAND,
        "V^{exponent}: {} at {slow_mps} m/s, {} at {FAST_FIT_MPS}",
        trim(&slow),
        trim(&fast)
    );
}

/// The airspeed RealFlight's second fit runs trimmed at, in m/s (#648).
const FAST_FIT_MPS: f32 = 18.0;

/// The maximum airspeed RealFlight's 18 m/s fit runs flew under, in m/s (#648): the
/// `PSTAB_ASPD_MAX` of `flights/explora_plane_tune_18.csv`'s command. An autotune needs one
/// above its trim.
const FAST_FIT_MAX_AIRSPEED_MPS: f32 = 25.0;

/// How the RealFlight eXplora's level trim command goes with airspeed: V^-0.74 over about 20k
/// steady rows at 13.4–19 m/s (`docs/findings/explora-trim-vs-airspeed.md`).
const REALFLIGHT_TRIM_EXPONENT: f32 = -0.74;

/// How far the sim's trim exponent may stray from RealFlight's: RealFlight's own pauses, at
/// constant thrust, fit V^-1.0, 0.26 off its level legs' (#648). Measured V^-0.77.
const TRIM_EXPONENT_BAND: f32 = 0.25;

/// The gains RealFlight's fit runs started from (#587): the eXplora's hand tune then, roll P
/// 0.05, I 0.1, FF 0.1, pitch P 0.08, I 0.8, FF 0.05, τ 0.4 s. The pitch fit's damping and
/// stiffness move with pitch P (#618), so the sim fits from the same gains.
fn realflight_fit_start() -> PlaneStabilizerConfig {
    let mut config = Subject::Explora.plane_config();
    config.rate.roll = RateGains {
        p: 0.05,
        i: 0.1,
        ff: 0.1,
    };
    config.rate.pitch = RateGains {
        p: 0.08,
        i: 0.8,
        ff: 0.05,
    };
    config.time_constant_s = Vec2::new(0.4, 0.4);
    config
}

/// The gains RealFlight's 18 m/s fit runs started from (#648): `explora_vtol`'s, scaled by
/// (14/18)² to fly at 18 m/s as they do trimmed at 14 (`--rate-scale 0.605`).
fn realflight_fast_fit_start() -> PlaneStabilizerConfig {
    scaled(
        Subject::ExploraTrimmedAt(FAST_FIT_MPS).plane_config(),
        REALFLIGHT_FAST_RATE_SCALE,
    )
}

/// `--rate-scale` on RealFlight's 18 m/s fit runs: (14/18)², rounded as flown (#648).
const REALFLIGHT_FAST_RATE_SCALE: f32 = 0.605;
