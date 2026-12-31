//! Wiring shared by the closed-loop tests: an airframe's pipeline on a `SimCopter` (a
//! [`Plant`]), flown in simulated time, and the step-response [`spec`].

// Each test binary compiles this module and uses only part of it.
#![allow(dead_code)]

pub mod board;
pub mod large;
pub mod plane;
pub mod plane_spec;
pub mod quadplane;
pub mod robustness;
pub mod roll;
pub mod spec;
pub mod tailsitter;
pub mod transition;
pub mod valley;
pub mod yaw;

use std::time::Duration;

use lapwing::commanders::{CrashDisarm, RouteEnd, WaypointFollower};
use lapwing::controllers::Gains;
use lapwing::guidance::copter::{
    CopterGuidance, DEFAULT_HEADING_RATE_RADPS, DEFAULT_WAYPOINT_YAW_ACCEL_RADPS2,
};
use lapwing::mixers::TableMixer;
use lapwing::stabilizers::copter::CopterStabilizerConfig;
use lapwing::stabilizers::copter::{CopterStabilizer, TunedLoop};
use lapwing::testing::RecordingTelemetry;
use lapwing::tuning::autotune::{
    Autotune, AutotuneAbort, AutotuneEvent, CopterTunable, Envelope, Outcome, StagePlan,
};
use lapwing::tuning::{Measurement, ProbeConfig, ProbeStatus, RateModel};
use lapwing::{
    Command, Commander, ControlInput, FlightLoop, Guidance, Mixer, Stabilizer, TelemetryPublisher,
    Vec2, Vec3, Vehicle, VehicleState, WaypointCommand,
};
use lapwing_sim::airframes::{self, Airframe};
use lapwing_sim::{Perturbations, SimCopter, Wind};

/// Loop rate of the RealFlight examples.
pub const TICK: Duration = Duration::from_millis(4);

/// Ticks of telemetry kept.
pub const RECORDED: usize = 64;

/// The copter pipeline on a [`SimCopter`], publishing to `T`.
pub type Pipeline<C, T> =
    FlightLoop<C, SimCopter, CopterGuidance, CopterStabilizer, TableMixer<4>, T>;

/// The pipeline recording its last [`RECORDED`] ticks.
pub type SimLoop<C> = Pipeline<C, RecordingTelemetry<RECORDED>>;

/// Most a waypoint descent may sink below its waypoint arriving, in m. The descent target
/// brakes at `descent_accel_mps2` to stop on the waypoint (ArduPilot's shaping, #445):
/// measured 0.11 m on `quad_x` from 30 to 10 m and 0.06 m on the tailsitter after a back
/// transition (0.52 m and 1.16 m when the target snapped onto the waypoint, #403), so 0.2 m
/// leaves about twice the larger.
pub const ARRIVAL_UNDERSHOOT_M: f32 = 0.2;

/// Altitude of the [`hover`] point over the origin, in m.
pub const HOVER_ALTITUDE_M: f32 = 5.0;

/// Seconds [`hover`] allows to take off and settle on its point.
pub const HOVER_SETTLE_S: f32 = 15.0;

/// Calm-air hover band: altitude off the point, in m, over a whole hold (`hover.rs`).
pub const CALM_ALTITUDE_M: f32 = 0.1;

/// Calm-air hover band: horizontal distance from the point (or wander from where the hold
/// began), in m, over a whole hold.
pub const CALM_HORIZONTAL_M: f32 = 0.1;

/// Calm-air hover band: heading off its hold (and a tailsitter's nose off vertical), in
/// degrees, over a whole hold.
pub const CALM_ANGLE_DEG: f32 = 1.0;

/// Most a waypoint leg's heading may be off the bearing to its waypoint once turned, in
/// degrees: PX4's heading acceptance at a waypoint (`MIS_YAW_ERR`,
/// `src/modules/navigator/mission_params.yaml`).
pub const FACING_DEG: f32 = 12.0;

/// `world_neu` (a velocity or acceleration on the frame contract's translation axes: north,
/// east, up) on `state`'s FRD body axes (forward, right, down). `attitude` takes FRD body
/// vectors into NED world axes (`z` down; `attitude * v_body` is `v_body` in NED), so this flips
/// the up axis into NED's down and applies the inverse rotation. Inverse-rotating
/// `velocity_mps` as it stands reads a climb as a sink.
pub fn in_body_axes(state: &VehicleState, world_neu: Vec3) -> Vec3 {
    let world_ned = Vec3::new(world_neu.x, world_neu.y, -world_neu.z);
    state.attitude.inverse_transform_vector(&world_ned)
}

/// How far `heading_rad` is off `bearing_rad` the shorter way round, in degrees.
pub fn heading_error_deg(heading_rad: f32, bearing_rad: f32) -> f32 {
    lapwing::wrap_angle(heading_rad - bearing_rad)
        .abs()
        .to_degrees()
}

/// A commander that holds one waypoint.
pub type Hover = WaypointFollower<[WaypointCommand; 1]>;

/// What a test flies: an airframe, the air it flies through, and how its plant departs from
/// the clean model.
#[derive(Debug, Clone, Copy)]
pub struct Plant {
    pub airframe: Airframe,
    pub wind: Wind,
    pub perturbations: Perturbations,
}

impl Plant {
    /// `airframe` in calm air, unperturbed.
    pub fn clean(airframe: Airframe) -> Self {
        Plant {
            airframe,
            wind: Wind::default(),
            perturbations: Perturbations::default(),
        }
    }

    /// `airframe` in `wind`, unperturbed.
    pub fn in_wind(airframe: Airframe, wind: Wind) -> Self {
        Plant {
            wind,
            ..Plant::clean(airframe)
        }
    }

    /// This plant with its airframe flying `config`.
    pub fn with_config(&self, config: CopterStabilizerConfig) -> Self {
        let mut plant = *self;
        plant.airframe.stabilizer = config;
        plant
    }

    /// This plant with `target` flying `gains`, the rest of its config unchanged.
    pub fn flying(&self, target: TunedLoop, gains: Gains) -> Self {
        let mut plant = *self;
        *target.gains_mut(&mut plant.airframe.stabilizer) = gains;
        plant
    }

    /// The vehicle, at rest on the ground at the origin.
    pub fn vehicle(&self) -> SimCopter {
        SimCopter::new(self.airframe.model, &self.airframe.mixer)
            .expect("valid airframe")
            .with_wind(self.wind)
            .with_perturbations(self.perturbations)
            .expect("valid perturbations")
    }
}

/// The `quad_x` airframe on the ground at the origin in `wind`, flown by `commander`, primed.
pub fn sim_loop<C: Commander>(commander: C, wind: Wind) -> SimLoop<C> {
    sim_loop_with(&Plant::in_wind(airframes::quad_x(), wind), commander)
}

/// As [`sim_loop`], for `plant`.
pub fn sim_loop_with<C: Commander>(plant: &Plant, commander: C) -> SimLoop<C> {
    pipeline(plant, commander, RecordingTelemetry::new())
}

/// `plant` on the ground at the origin, flown by `commander`, publishing to `telemetry`,
/// primed.
pub fn pipeline<C: Commander, T: TelemetryPublisher>(
    plant: &Plant,
    commander: C,
    telemetry: T,
) -> Pipeline<C, T> {
    let airframe = plant.airframe;
    let mut flight_loop = FlightLoop::new(
        commander,
        plant.vehicle(),
        CopterGuidance::new(airframe.guidance),
        CopterStabilizer::new(airframe.stabilizer),
        airframe.mixer,
        telemetry,
    );
    flight_loop.prime();
    flight_loop
}

/// Ticks in `seconds` of simulated time.
pub fn ticks(seconds: f32) -> usize {
    (seconds / TICK.as_secs_f32()).round() as usize
}

/// Simulated seconds after `ticks` ticks.
pub fn seconds(ticks: usize) -> f32 {
    ticks as f32 * TICK.as_secs_f32()
}

/// Steps `flight_loop` (copter or plane) for `seconds` of simulated time, calling `each` after
/// every tick with the seconds flown so far in this call.
pub fn fly<C, V, G, S, M, T>(
    flight_loop: &mut FlightLoop<C, V, G, S, M, T>,
    seconds: f32,
    mut each: impl FnMut(&FlightLoop<C, V, G, S, M, T>, f32),
) where
    C: Commander,
    V: Vehicle,
    G: Guidance,
    S: Stabilizer,
    M: Mixer,
    T: TelemetryPublisher,
{
    for tick in 1..=ticks(seconds) {
        flight_loop.step(TICK);
        each(flight_loop, self::seconds(tick));
    }
}

/// Steps `flight_loop` for `seconds`, handing the crash check the last tick's setpoint before
/// each tick, as an application does, then calling `each` with the seconds flown.
pub fn fly_checked<C: Commander, T: TelemetryPublisher>(
    flight_loop: &mut Pipeline<CrashDisarm<C>, T>,
    seconds: f32,
    mut each: impl FnMut(&Pipeline<CrashDisarm<C>, T>, f32),
) {
    for tick in 1..=ticks(seconds) {
        let setpoint = flight_loop.limited_setpoint();
        flight_loop.commander_mut().observe(setpoint);
        flight_loop.step(TICK);
        each(flight_loop, self::seconds(tick));
    }
}

/// Seconds the guidance takes to turn its heading target `turn_rad` (either way) to a
/// waypoint's heading at the default rate cap and rate acceleration: speeding up and slowing
/// to stop, at the cap in between if it gets there.
pub fn heading_slew_s(turn_rad: f32) -> f32 {
    let (rate_radps, accel_radps2) = (
        DEFAULT_HEADING_RATE_RADPS,
        DEFAULT_WAYPOINT_YAW_ACCEL_RADPS2,
    );
    let turn_rad = turn_rad.abs();
    // The turn speeding up then slowing reaches the cap at half way when it is this long.
    let reaches_cap_rad = rate_radps * rate_radps / accel_radps2;
    if turn_rad <= reaches_cap_rad {
        2.0 * (turn_rad / accel_radps2).sqrt()
    } else {
        turn_rad / rate_radps + rate_radps / accel_radps2
    }
}

/// A waypoint over `north_m`, `east_m` at `altitude_m`, stopping on it.
pub fn waypoint(north_m: f32, east_m: f32, altitude_m: f32) -> WaypointCommand {
    WaypointCommand {
        position_m: Vec2::new(north_m, east_m),
        altitude_m,
        ..Default::default()
    }
}

/// Holds a waypoint [`HOVER_ALTITUDE_M`] over the origin.
pub fn hover_follower() -> Hover {
    hover_at(HOVER_ALTITUDE_M)
}

/// Holds a waypoint `altitude_m` over the origin.
pub fn hover_at(altitude_m: f32) -> Hover {
    WaypointFollower::new([waypoint(0.0, 0.0, altitude_m)])
        .expect("one waypoint")
        .with_route_end(RouteEnd::Hold)
}

/// Hovers, then flies `input` (if any) from `after_s` on.
pub struct ThenFly {
    pub hover: Hover,
    pub elapsed_s: f32,
    pub after_s: f32,
    pub input: Option<ControlInput>,
}

impl Commander for ThenFly {
    fn next_command(&mut self, dt: f32, state: &VehicleState) -> Command {
        self.elapsed_s += dt;
        match self.input {
            Some(input) if self.elapsed_s >= self.after_s => Command::new(true, input),
            _ => self.hover.next_command(dt, state),
        }
    }
}

/// How long after the estimate first has a horizontal position a flight arms, in s: `FusionNav`
/// trusts its tilt only after holding it 0.5 s (`DEFAULT_TILT_HOLD_S`).
pub const ARM_AFTER_POSITION_S: f32 = 1.0;

/// Seconds since the estimate first had a horizontal position.
#[derive(Default)]
pub struct PositionedClock {
    since_s: Option<f32>,
}

impl PositionedClock {
    /// Counts `dt` on and returns the seconds since the first position in `state`: 0 on the
    /// tick it comes, and before it.
    pub fn tick(&mut self, dt: f32, state: &VehicleState) -> f32 {
        if let Some(seconds) = self.since_s.as_mut() {
            *seconds += dt;
        } else if state.position_m.xy().iter().all(|m| m.is_finite()) {
            self.since_s = Some(0.0);
        }
        self.since_s.unwrap_or(0.0)
    }
}

/// Disarmed until the estimate has had a horizontal position for [`ARM_AFTER_POSITION_S`], then
/// flies `flight`, whose clock starts there.
pub struct OncePositioned<C> {
    flight: C,
    positioned: PositionedClock,
}

impl<C> OncePositioned<C> {
    pub fn new(flight: C) -> Self {
        OncePositioned {
            flight,
            positioned: PositionedClock::default(),
        }
    }
}

impl<C: Commander> Commander for OncePositioned<C> {
    fn next_command(&mut self, dt: f32, state: &VehicleState) -> Command {
        if self.positioned.tick(dt, state) < ARM_AFTER_POSITION_S {
            return Command::default();
        }
        self.flight.next_command(dt, state)
    }
}

/// Disarmed until the estimate has had a horizontal position for [`ARM_AFTER_POSITION_S`], then
/// the hover point: the board's wiring, flown on `FusionNav`'s estimate.
pub struct ArmThenHover {
    hover: Hover,
    positioned: PositionedClock,
}

impl Default for ArmThenHover {
    /// On [`hover_follower`]'s point.
    fn default() -> Self {
        Self {
            hover: hover_follower(),
            positioned: PositionedClock::default(),
        }
    }
}

impl Commander for ArmThenHover {
    fn next_command(&mut self, dt: f32, state: &VehicleState) -> Command {
        let positioned_s = self.positioned.tick(dt, state);
        let mut command = self.hover.next_command(dt, state);
        command.arm = positioned_s >= ARM_AFTER_POSITION_S;
        command
    }
}

/// `plant` taken off and settled for [`HOVER_SETTLE_S`] on [`hover_follower`]'s point.
pub fn hover(plant: &Plant) -> SimLoop<Hover> {
    hover_for(plant, HOVER_SETTLE_S)
}

/// `plant` taken off and settled for `seconds` on [`hover_follower`]'s point.
pub fn hover_for(plant: &Plant, seconds: f32) -> SimLoop<Hover> {
    let mut flight_loop = sim_loop_with(plant, hover_follower());
    fly(&mut flight_loop, seconds, |_, _| {});
    flight_loop
}

/// Probes `target` with `config` on `plant` settled in a [`hover`], until the probe ends or
/// `timeout_s` passes; `None` on the timeout.
pub fn probe(
    plant: &Plant,
    target: TunedLoop,
    config: ProbeConfig,
    timeout_s: f32,
) -> Option<ProbeStatus> {
    probe_on(&mut hover(plant), target, config, timeout_s)
}

/// Probes `target` with `config` on `flight_loop`, armed and settled, until the probe ends or
/// `timeout_s` passes; `None` on the timeout.
pub fn probe_on<C, V, G, S, M, T>(
    flight_loop: &mut FlightLoop<C, V, G, S, M, T>,
    target: TunedLoop,
    config: ProbeConfig,
    timeout_s: f32,
) -> Option<ProbeStatus>
where
    C: Commander,
    V: Vehicle,
    G: Guidance,
    S: Stabilizer + CopterTunable,
    M: Mixer,
    T: TelemetryPublisher,
{
    if !flight_loop.probe_buffer_free() {
        flight_loop.lend_probe_buffer(Box::leak(Box::default()));
    }
    flight_loop
        .start_probe(target, config)
        .expect("a probe buffer is free");
    for _ in 0..ticks(timeout_s) {
        flight_loop.step(TICK);
        match flight_loop.probe() {
            Some((_, ProbeStatus::Running(_))) => {}
            Some((_, status)) => return Some(status),
            None => return None,
        }
    }
    None
}

/// `airframe` with each tuned loop's ([`spec::TUNED`]) gains replaced by `retune(target, gains)`.
pub fn retuned(mut airframe: Airframe, retune: impl Fn(TunedLoop, Gains) -> Gains) -> Airframe {
    for target in spec::TUNED {
        let gains = target.gains_mut(&mut airframe.stabilizer);
        *gains = retune(target, *gains);
    }
    airframe
}

/// What a design stage divides its loop's gains by when an identify window ends
/// `IdentifyAbort::Saturated`, before it fits again (`SATURATED_FACTOR` in core's
/// `tuning::autotune`).
pub const SATURATED_CUT: f32 = 1.6;

/// `gains` lowered `times` times as a design stage lowers them ([`SATURATED_CUT`]).
pub fn lowered(gains: Gains, times: i32) -> Gains {
    let share = SATURATED_CUT.powi(-times);
    Gains {
        p: gains.p * share,
        i: gains.i * share,
        d: gains.d * share,
    }
}

/// Simulated seconds an autotune may run (`copter_design_search` takes 202–280 s on the
/// passing robustness rows, #296).
pub const AUTOTUNE_TIMEOUT_S: f32 = 1200.0;

/// How an [`autotune`] run ended.
#[derive(Debug)]
pub struct AutotuneRun {
    /// Every `StageDone` and `StageFailed` event, in order.
    pub stages: Vec<AutotuneEvent>,
    /// Every identify window's fit, in order: the loop whose stage it was for, and the model.
    pub fits: Vec<(TunedLoop, RateModel)>,
    /// Every `Lowered` start, in order: the loop, and the gains it was lowered to.
    pub lowered: Vec<(TunedLoop, Gains)>,
    /// The loop of every design that didn't hold its settle (`Unsettled`), in order.
    pub unsettled: Vec<TunedLoop>,
    /// The stabilizer config at the end.
    pub config: CopterStabilizerConfig,
    /// Simulated seconds the autotune ran.
    pub duration_s: f32,
}

impl AutotuneRun {
    /// The motor lag of each roll and pitch rate stage's fit, in order, in ms (NaN for none).
    pub fn rate_lags_ms(&self) -> Vec<f32> {
        self.fits
            .iter()
            .filter(|(target, _)| target.is_rate())
            .map(|(_, model)| 1000.0 * model.lag_s().unwrap_or(f32::NAN))
            .collect()
    }

    /// The rate P `target`'s design stage committed, before the step search.
    pub fn designed_p(&self, target: TunedLoop) -> Option<f32> {
        self.stages.iter().find_map(|event| match event {
            AutotuneEvent::StageDone {
                target: done,
                gains,
                outcome: Outcome::Designed,
                ..
            } if *done == target => Some(gains.p),
            _ => None,
        })
    }

    /// Each stage's loop and outcome, in order, or why it failed.
    pub fn outcomes(&self) -> Vec<(TunedLoop, Result<Outcome, AutotuneAbort>)> {
        self.stages
            .iter()
            .map(|event| match event {
                AutotuneEvent::StageDone {
                    target, outcome, ..
                } => (*target, Ok(*outcome)),
                AutotuneEvent::StageFailed { target, reason } => (*target, Err(*reason)),
                _ => unreachable!("autotune() keeps stage ends only"),
            })
            .collect()
    }

    /// Whether every stage of a search plan over [`spec::TUNED`] ran and ended `Tuned`
    /// (`StagePlan::large_copter_search`).
    pub fn all_tuned(&self) -> bool {
        self.outcomes() == spec::TUNED.map(|target| (target, Ok(Outcome::Tuned)))
    }

    /// Whether every stage of `StagePlan::copter_design_search` ran and ended as planned:
    /// each roll and pitch loop designed, then yaw rate searched, then each roll and pitch
    /// loop searched from its design, every search `Tuned`.
    pub fn all_designed_and_searched(&self) -> bool {
        let designed = spec::TUNED.map(|target| (target, Ok(Outcome::Designed)));
        let yaw = [(TunedLoop::YawRate, Ok(Outcome::Tuned))];
        let tuned = spec::TUNED.map(|target| (target, Ok(Outcome::Tuned)));
        self.outcomes() == [&designed[..], &yaw, &tuned].concat()
    }

    /// As [`all_designed_and_searched`](Self::all_designed_and_searched), with each roll and
    /// pitch search `Tuned` or `Kept`.
    pub fn all_designed_and_searched_or_kept(&self) -> bool {
        let outcomes = self.outcomes();
        let designed = spec::TUNED.map(|target| (target, Ok(Outcome::Designed)));
        let yaw = [(TunedLoop::YawRate, Ok(Outcome::Tuned))];
        let head = [&designed[..], &yaw].concat();
        outcomes.len() == head.len() + spec::TUNED.len()
            && outcomes[..head.len()] == head[..]
            && outcomes[head.len()..]
                .iter()
                .zip(spec::TUNED)
                .all(|((target, outcome), planned)| {
                    *target == planned && matches!(outcome, Ok(Outcome::Tuned | Outcome::Kept(_)))
                })
    }

    /// Whether every stage of `StagePlan::large_copter_design_search` ran and ended as planned:
    /// each roll and pitch loop designed, then each searched from its design, every search
    /// `Tuned` or `Kept`.
    pub fn all_designed_then_searched(&self) -> bool {
        let outcomes = self.outcomes();
        let (designs, searches) = outcomes.split_at(outcomes.len().min(spec::TUNED.len()));
        let targets =
            |stages: &[(TunedLoop, _)]| stages.iter().map(|(target, _)| *target).eq(spec::TUNED);
        targets(designs)
            && targets(searches)
            && designs
                .iter()
                .all(|(_, outcome)| *outcome == Ok(Outcome::Designed))
            && searches
                .iter()
                .all(|(_, outcome)| matches!(outcome, Ok(Outcome::Tuned | Outcome::Kept(_))))
    }
}

/// Runs `plan` on `plant` settled in a [`hover`], until it ends or `timeout_s` passes.
pub fn autotune(plant: &Plant, plan: &[StagePlan], timeout_s: f32) -> AutotuneRun {
    autotune_within(plant, plan, Envelope::default(), timeout_s)
}

/// As [`autotune`], within `envelope`.
pub fn autotune_within(
    plant: &Plant,
    plan: &[StagePlan],
    envelope: Envelope,
    timeout_s: f32,
) -> AutotuneRun {
    autotune_on(&mut hover(plant), plan, envelope, timeout_s)
}

/// Runs `plan` within `envelope` on `flight_loop`, armed and settled, until it ends or
/// `timeout_s` passes.
pub fn autotune_on<C, V, G, S, M, T>(
    flight_loop: &mut FlightLoop<C, V, G, S, M, T>,
    plan: &[StagePlan],
    envelope: Envelope,
    timeout_s: f32,
) -> AutotuneRun
where
    C: Commander,
    V: Vehicle,
    G: Guidance,
    S: Stabilizer + CopterTunable,
    M: Mixer,
    T: TelemetryPublisher,
{
    flight_loop.lend_probe_buffer(Box::leak(Box::default()));
    let mut autotune = Autotune::new(plan, envelope).expect("valid plan");
    autotune.start(flight_loop).expect("armed, idle");
    let (mut stages, mut fits) = (Vec::new(), Vec::new());
    let (mut lowered, mut unsettled) = (Vec::new(), Vec::new());
    let mut duration_s = 0.0;
    for tick in 1..=ticks(timeout_s) {
        flight_loop.step(TICK);
        duration_s = seconds(tick);
        match autotune.update(flight_loop, TICK.as_secs_f32()) {
            Some(event @ (AutotuneEvent::StageDone { .. } | AutotuneEvent::StageFailed { .. })) => {
                stages.push(event);
            }
            Some(AutotuneEvent::Measured {
                target,
                measurement: Measurement::Identify(model),
            }) => fits.push((target, model)),
            Some(AutotuneEvent::Lowered { target, gains }) => lowered.push((target, gains)),
            Some(AutotuneEvent::Unsettled { target, .. }) => unsettled.push(target),
            _ => {}
        }
        if !autotune.is_running() {
            break;
        }
    }
    AutotuneRun {
        stages,
        fits,
        lowered,
        unsettled,
        config: *flight_loop.stabilizer().config(),
        duration_s,
    }
}

/// A thrust setpoint flown on the squared thrust curve (the RealFlight eXplora's, which its
/// measured setpoints are on), as the setpoint on a curve of `exponent` that runs the motors at
/// the same command: (s²)^(1/exponent) (#759).
pub fn from_squared_curve(squared_setpoint: f32, exponent: f32) -> f32 {
    libm::powf(squared_setpoint * squared_setpoint, 1.0 / exponent)
}

/// A thrust setpoint on a curve of `exponent`, as the squared curve's at the same motor command:
/// [`from_squared_curve`]'s inverse, so a sim setpoint compares with a measured one in the units
/// it was measured in.
pub fn to_squared_curve(setpoint: f32, exponent: f32) -> f32 {
    libm::sqrtf(libm::powf(setpoint, exponent))
}
