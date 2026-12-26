//! One control-loop tick, independent of how ticks are scheduled.
//!
//! [`FlightLoop`] owns the six pipeline components and runs them in order for a single tick.
//! It has no clock, threads, or signal handling: a runner decides when to call
//! [`FlightLoop::step`] and with what `dt` (a wall-clock runner in `lapwing-sitl` today;
//! a lockstep simulator runner or a hardware timer interrupt later).

use core::time::Duration;

use crate::controllers::InvalidConfig;
use crate::params::{ParamError, Params, locate, requires_disarmed_in};
use crate::tuning::{NoProbeBuffer, ProbeBuffer, ProbeConfig, ProbeStatus, Tunable};
use crate::{
    ActuatorCommand, AttitudeSetpoint, Commander, Configurable, ControlOutput, FlightModeReport,
    Guidance, Mixer, Saturation, Setpoint, Stabilizer, StateSource, TelemetryPublisher,
    TelemetryRecord, Vehicle, VehicleState,
};

#[cfg(test)]
mod tests;

/// Sequences one control tick: commander → estimate → guide → stabilize → mix → actuate →
/// telemetry.
///
/// Call [`prime`](FlightLoop::prime) once before the first [`step`](FlightLoop::step).
///
/// The [`Command`](crate::Command)'s `arm` gates the motors: a disarmed tick skips guidance,
/// the stabilizer, and the mixer and actuates [`ActuatorCommand::default`] (motors off). The
/// first armed tick after a disarmed one (including the first tick) re-primes guidance and
/// the stabilizer, so integrators start from zero.
///
/// # Examples
///
/// ```
/// use std::time::Duration;
/// use lapwing::guidance::copter::{CopterGuidance, CopterGuidanceConfig};
/// use lapwing::mixers::TableMixer;
/// use lapwing::stabilizers::copter::{CopterStabilizer, CopterStabilizerConfig};
/// use lapwing::{
///     Actuator, ActuatorCommand, AttitudeCommand, Command, Commander, ControlInput, FlightLoop,
///     StateSource, VehicleState,
/// };
///
/// struct Hover;
/// impl Commander for Hover {
///     fn next_command(&mut self, _dt: f32, _state: &VehicleState) -> Command {
///         Command::armed(ControlInput::Attitude(AttitudeCommand {
///             throttle: 0.5,
///             ..Default::default()
///         }))
///     }
/// }
///
/// struct StillAir;
/// impl StateSource for StillAir {
///     fn state(&mut self, _dt: Duration) -> VehicleState {
///         VehicleState::default()
///     }
/// }
/// impl Actuator for StillAir {
///     fn actuate(&mut self, _command: &ActuatorCommand) {}
/// }
///
/// let mut flight_loop = FlightLoop::new(
///     Hover,
///     StillAir,
///     CopterGuidance::new(CopterGuidanceConfig::default()),
///     CopterStabilizer::new(CopterStabilizerConfig::default()),
///     TableMixer::quad_x(),
///     (), // no telemetry
/// );
///
/// flight_loop.prime();
/// for _ in 0..3 {
///     flight_loop.step(Duration::from_millis(4)); // 250 Hz
/// }
/// ```
///
/// The struct itself is unbounded (bounds live on the `impl`), so types that hold a
/// `FlightLoop` — runners, firmware statics — needn't repeat the six trait bounds.
pub struct FlightLoop<C, V, G, S, M, T> {
    commander: C,
    vehicle: V,
    guidance: G,
    stabilizer: S,
    mixer: M,
    telemetry: T,
    /// Latest estimate; the commander sees the previous tick's state.
    state: VehicleState,
    /// Whether the previous tick was armed; a rising edge re-primes.
    armed: bool,
    /// The setpoint the last tick flew (or recorded, disarmed), for an autotune to settle to
    /// between ticks ([`FlightLoop::setpoint`]).
    setpoint: Setpoint,
    /// The next tick's [`TelemetryRecord::tick`].
    next_tick: u32,
    /// The previous tick's [`TelemetryRecord::time`]; `None` before the first tick.
    time: Option<Duration>,
    /// The buffer lent for the stabilizer's probes, while no probe holds it
    /// ([`lend_probe_buffer`](Self::lend_probe_buffer)).
    probe_buffer: Option<&'static mut ProbeBuffer>,
    /// Whether a probe holds the lent buffer, until [`stop_probe`](Self::stop_probe) takes it
    /// back.
    probe_holds_buffer: bool,
}

impl<C, V, G, S, M, T> FlightLoop<C, V, G, S, M, T>
where
    C: Commander,
    V: Vehicle,
    G: Guidance,
    S: Stabilizer,
    M: Mixer,
    T: TelemetryPublisher,
{
    /// Assembles a loop from its six components. Does not touch the vehicle.
    pub fn new(
        commander: C,
        vehicle: V,
        guidance: G,
        stabilizer: S,
        mixer: M,
        telemetry: T,
    ) -> Self {
        FlightLoop {
            commander,
            vehicle,
            guidance,
            stabilizer,
            mixer,
            telemetry,
            state: VehicleState::default(),
            armed: false,
            setpoint: Setpoint::Attitude(AttitudeSetpoint {
                idle: true,
                ..Default::default()
            }),
            next_tick: 0,
            time: None,
            probe_buffer: None,
            probe_holds_buffer: false,
        }
    }

    /// Takes the initial estimate (with `dt = Duration::ZERO`, per the [`StateSource`]
    /// convention) and primes guidance, then the stabilizer, from it. Call once before the
    /// first tick, so the commander's first call sees a real state. The first armed tick
    /// primes them again from its fresh estimate (see the arm gate on [`FlightLoop`]).
    ///
    /// [`StateSource`]: crate::StateSource
    pub fn prime(&mut self) {
        self.state = self.vehicle.state(Duration::ZERO);
        self.guidance.prime(&self.state);
        self.stabilizer.prime(&self.state);
    }

    /// Runs one tick with loop period `dt`.
    ///
    /// The commander sees the state from the previous tick; guidance and the stabilizer see
    /// the fresh estimate. Telemetry receives a [`TelemetryRecord`] after actuation, with the
    /// [`Saturation`] guidance, the stabilizer, and the mixer report, merged. A disarmed tick
    /// actuates [`ActuatorCommand::default`] and records a neutral setpoint, zero control, no
    /// saturation, and [`FlightModeReport::copter_only`] (guidance didn't fly); see
    /// [`FlightLoop`] for the arm gate. Allocation-free.
    ///
    /// # Panics
    ///
    /// If `dt` is zero on an armed tick: guidance and the stabilizer require a positive, finite step (a
    /// `Duration` is never negative or non-finite).
    pub fn step(&mut self, dt: Duration) {
        self.step_timed(dt, dt);
    }

    /// Runs one tick with loop period `dt`, as [`step`](Self::step) does, and records `elapsed`
    /// as [`TelemetryRecord::elapsed`]: the measured time since the previous tick started. A
    /// real-time caller passes it so publishers pacing their streams keep their rates when the
    /// loop overruns, and [`TelemetryRecord::time`] adds it up; the pipeline itself still steps
    /// by the nominal `dt`.
    ///
    /// # Examples
    ///
    /// ```
    /// use std::time::Duration;
    /// use lapwing::guidance::copter::{CopterGuidance, CopterGuidanceConfig};
    /// use lapwing::mixers::TableMixer;
    /// use lapwing::stabilizers::copter::{CopterStabilizer, CopterStabilizerConfig};
    /// use lapwing::testing::{ConstantCommander, NullVehicle, RecordingTelemetry};
    /// use lapwing::{Command, FlightLoop};
    ///
    /// let mut flight_loop = FlightLoop::new(
    ///     ConstantCommander::new(Command::default()),
    ///     NullVehicle::new(),
    ///     CopterGuidance::new(CopterGuidanceConfig::default()),
    ///     CopterStabilizer::new(CopterStabilizerConfig::default()),
    ///     TableMixer::quad_x(),
    ///     RecordingTelemetry::<1>::new(),
    /// );
    /// flight_loop.prime();
    ///
    /// // A 250 Hz tick that started 40 ms after the previous one: the loop overran.
    /// flight_loop.step_timed(Duration::from_millis(4), Duration::from_millis(40));
    ///
    /// let (.., telemetry) = flight_loop.into_parts();
    /// let tick = telemetry.last().expect("one tick");
    /// assert_eq!((tick.dt, tick.elapsed), (Duration::from_millis(4), Duration::from_millis(40)));
    /// ```
    ///
    /// # Panics
    ///
    /// As [`step`](Self::step).
    pub fn step_timed(&mut self, dt: Duration, elapsed: Duration) {
        let dt_secs = dt.as_secs_f32();
        let tick = self.next_tick;
        self.next_tick = tick.wrapping_add(1);
        let time = self
            .time
            .map_or(Duration::ZERO, |previous| previous.saturating_add(elapsed));
        self.time = Some(time);

        let command = self.commander.next_command(dt_secs, &self.state);
        self.state = self.vehicle.state(dt);

        let copter_only = FlightModeReport::copter_only(command.regime);
        let (setpoint, control, actuators, saturation, flight_mode) = if command.arm {
            if !self.armed {
                self.guidance.prime(&self.state);
                self.stabilizer.prime(&self.state);
            }
            let setpoint =
                self.guidance
                    .guide(dt_secs, command.regime, &command.input, &self.state);
            let control = self.stabilizer.stabilize(dt_secs, &setpoint, &self.state);
            let actuators = self.mixer.mix(&control);
            let saturation = self
                .guidance
                .saturation()
                .merge(self.stabilizer.saturation())
                .merge(self.mixer.saturation());
            let flight_mode = self.guidance.flight_mode().unwrap_or(copter_only);
            (setpoint, control, actuators, saturation, flight_mode)
        } else {
            let setpoint = Setpoint::Attitude(AttitudeSetpoint {
                heading_rad: self.state.heading_rad,
                idle: true,
                ..Default::default()
            });
            (
                setpoint,
                ControlOutput::default(),
                ActuatorCommand::default(),
                Saturation::default(),
                copter_only,
            )
        };
        self.armed = command.arm;
        self.setpoint = setpoint;
        self.vehicle.actuate(&actuators);

        self.telemetry.publish(&TelemetryRecord {
            tick,
            time,
            dt,
            elapsed,
            armed: self.armed,
            command: &command,
            setpoint: &setpoint,
            state: &self.state,
            control: &control,
            actuators: &actuators,
            saturation,
            failsafe: self.commander.failsafe(),
            flight_mode,
            wind: self.guidance.wind(),
            landed: if self.armed {
                self.guidance.landed()
            } else {
                None
            },
            estimator_health: self.vehicle.estimator_health(),
            crashed: self.commander.crashed(),
        });
    }
}

/// Accessors and between-ticks changes: they don't run the pipeline, so they need none of its
/// bounds.
impl<C, V, G, S, M, T> FlightLoop<C, V, G, S, M, T> {
    /// The most recent state estimate.
    pub fn state(&self) -> &VehicleState {
        &self.state
    }

    /// The setpoint guidance gave the stabilizer on the last tick, in the stabilizer's frame
    /// (a [`View`](crate::view::View)'s for a viewed stabilizer): the neutral one a disarmed
    /// tick records, and before the first tick a level, idle [`Setpoint::Attitude`]. An
    /// autotune settles to its attitude target.
    ///
    /// # Examples
    ///
    /// ```
    /// use std::time::Duration;
    /// use lapwing::guidance::copter::{CopterGuidance, CopterGuidanceConfig};
    /// use lapwing::mixers::TableMixer;
    /// use lapwing::stabilizers::copter::{CopterStabilizer, CopterStabilizerConfig};
    /// use lapwing::{
    ///     AbsoluteAttitudeCommand, Actuator, ActuatorCommand, Command, Commander, ControlInput,
    ///     FlightLoop, Setpoint, StateSource, VehicleState,
    /// };
    ///
    /// struct Lean;
    /// impl Commander for Lean {
    ///     fn next_command(&mut self, _dt: f32, _state: &VehicleState) -> Command {
    ///         Command::armed(ControlInput::AbsoluteAttitude(AbsoluteAttitudeCommand {
    ///             roll_rad: 0.1,
    ///             thrust: 0.5,
    ///             ..Default::default()
    ///         }))
    ///     }
    /// }
    ///
    /// struct StillAir;
    /// impl StateSource for StillAir {
    ///     fn state(&mut self, _dt: Duration) -> VehicleState {
    ///         VehicleState::default()
    ///     }
    /// }
    /// impl Actuator for StillAir {
    ///     fn actuate(&mut self, _command: &ActuatorCommand) {}
    /// }
    ///
    /// let mut flight_loop = FlightLoop::new(
    ///     Lean,
    ///     StillAir,
    ///     CopterGuidance::new(CopterGuidanceConfig::default()),
    ///     CopterStabilizer::new(CopterStabilizerConfig::default()),
    ///     TableMixer::quad_x(),
    ///     (),
    /// );
    /// flight_loop.prime();
    /// flight_loop.step(Duration::from_millis(4));
    /// assert!(matches!(flight_loop.setpoint(), Setpoint::Attitude(a) if a.roll_rad == 0.1));
    /// ```
    pub fn setpoint(&self) -> &Setpoint {
        &self.setpoint
    }

    /// The commander, e.g. to read its [`failsafe`](Commander::failsafe) state between ticks.
    pub fn commander(&self) -> &C {
        &self.commander
    }

    /// The commander, to change between ticks, e.g. to engage an
    /// [`AutotuneHold`](crate::commanders::AutotuneHold) when a run starts. Its next command
    /// flies on the next [`step`](Self::step).
    pub fn commander_mut(&mut self) -> &mut C {
        &mut self.commander
    }

    /// The vehicle, e.g. to read a simulator's internals between ticks.
    pub fn vehicle(&self) -> &V {
        &self.vehicle
    }

    /// The guidance, e.g. to read its config.
    pub fn guidance(&self) -> &G {
        &self.guidance
    }

    /// The stabilizer, e.g. to read its config.
    pub fn stabilizer(&self) -> &S {
        &self.stabilizer
    }

    /// The telemetry publisher, e.g. to read a link publisher's counters between ticks.
    pub fn telemetry(&self) -> &T {
        &self.telemetry
    }

    /// Whether the last tick was armed (false before the first tick). A disarm between ticks
    /// shows here after the next tick.
    pub fn armed(&self) -> bool {
        self.armed
    }

    /// Retunes the guidance between ticks ([`Configurable::set_config`]): an invalid config is
    /// rejected and the current one kept.
    pub fn set_guidance_config(&mut self, config: G::Config) -> Result<(), InvalidConfig>
    where
        G: Configurable,
    {
        self.guidance.set_config(config)
    }

    /// Retunes the stabilizer between ticks ([`Configurable::set_config`]): an invalid config
    /// is rejected and the current one kept.
    ///
    /// ```
    /// # use std::time::Duration;
    /// # use lapwing::guidance::copter::{CopterGuidance, CopterGuidanceConfig};
    /// # use lapwing::mixers::TableMixer;
    /// # use lapwing::stabilizers::copter::{CopterStabilizer, CopterStabilizerConfig};
    /// # use lapwing::{Actuator, ActuatorCommand, Command, Commander, StateSource, VehicleState};
    /// use lapwing::{Configurable, FlightLoop};
    /// # struct Hover;
    /// # impl Commander for Hover {
    /// #     fn next_command(&mut self, _: f32, _: &VehicleState) -> Command {
    /// #         Command::default()
    /// #     }
    /// # }
    /// # struct StillAir;
    /// # impl StateSource for StillAir {
    /// #     fn state(&mut self, _: Duration) -> VehicleState { VehicleState::default() }
    /// # }
    /// # impl Actuator for StillAir {
    /// #     fn actuate(&mut self, _: &ActuatorCommand) {}
    /// # }
    /// # let mut flight_loop = FlightLoop::new(
    /// #     Hover,
    /// #     StillAir,
    /// #     CopterGuidance::new(CopterGuidanceConfig::default()),
    /// #     CopterStabilizer::new(CopterStabilizerConfig::default()),
    /// #     TableMixer::quad_x(),
    /// #     (),
    /// # );
    /// # flight_loop.prime();
    /// flight_loop.step(Duration::from_millis(4));
    ///
    /// let mut retuned = *flight_loop.stabilizer().config();
    /// retuned.body_rate.roll_gains.p = 0.2;
    /// flight_loop.set_stabilizer_config(retuned).expect("valid config");
    /// flight_loop.step(Duration::from_millis(4)); // flies the new gains
    /// ```
    pub fn set_stabilizer_config(&mut self, config: S::Config) -> Result<(), InvalidConfig>
    where
        S: Configurable,
    {
        self.stabilizer.set_config(config)
    }

    /// Splits the loop back into `(commander, vehicle, guidance, stabilizer, mixer, telemetry)`,
    /// e.g. to inspect test doubles after a run or to hand the vehicle to another runner.
    ///
    /// ```
    /// # use std::time::Duration;
    /// # use lapwing::guidance::copter::{CopterGuidance, CopterGuidanceConfig};
    /// # use lapwing::mixers::TableMixer;
    /// # use lapwing::stabilizers::copter::{CopterStabilizer, CopterStabilizerConfig};
    /// # use lapwing::{Actuator, ActuatorCommand, Command, Commander, StateSource, VehicleState};
    /// use lapwing::FlightLoop;
    ///
    /// # struct Hover;
    /// # impl Commander for Hover {
    /// #     fn next_command(&mut self, _: f32, _: &VehicleState) -> Command {
    /// #         Command::default()
    /// #     }
    /// # }
    /// /// Counts actuations.
    /// #[derive(Default)]
    /// struct Bench {
    ///     actuations: u32,
    /// }
    /// # impl StateSource for Bench {
    /// #     fn state(&mut self, _: Duration) -> VehicleState { VehicleState::default() }
    /// # }
    /// impl Actuator for Bench {
    ///     fn actuate(&mut self, _: &ActuatorCommand) {
    ///         self.actuations += 1;
    ///     }
    /// }
    ///
    /// let mut flight_loop = FlightLoop::new(
    ///     Hover,
    ///     Bench::default(),
    ///     CopterGuidance::new(CopterGuidanceConfig::default()),
    ///     CopterStabilizer::new(CopterStabilizerConfig::default()),
    ///     TableMixer::quad_x(),
    ///     (),
    /// );
    /// flight_loop.prime();
    /// flight_loop.step(Duration::from_millis(4));
    ///
    /// let (_, bench, _, _, _, _) = flight_loop.into_parts();
    /// assert_eq!(bench.actuations, 1);
    /// ```
    pub fn into_parts(self) -> (C, V, G, S, M, T) {
        (
            self.commander,
            self.vehicle,
            self.guidance,
            self.stabilizer,
            self.mixer,
            self.telemetry,
        )
    }
}

/// Accessors that need the stabilizer's limits.
impl<C, V, G, S: Stabilizer, M, T> FlightLoop<C, V, G, S, M, T> {
    /// The last tick's [`setpoint`](Self::setpoint) as the stabilizer flew it, its limits
    /// applied ([`Stabilizer::limit_setpoint`]): a copter asked to roll 80° is held at its
    /// tilt limit, and this reads that limit. The crash check compares the attitude with it
    /// ([`CrashDisarm::observe`](crate::commanders::CrashDisarm::observe)).
    pub fn limited_setpoint(&self) -> Setpoint {
        self.stabilizer.limit_setpoint(&self.setpoint)
    }
}

/// The guidance's params, then the stabilizer's, the commander's ([`Commander::params`]), and
/// the vehicle's ([`StateSource::params`]) (see [`crate::params`]): combined indices run
/// through each in that order. Nothing checks that their names are disjoint: on a duplicate,
/// name lookup finds the first part's, and the later ones are reachable only by index, so table
/// authors keep names unique across components (prefixes: `GUID_`, `STAB_`, `FS_`, `SENS_`).
///
/// ```
/// # use std::time::Duration;
/// # use lapwing::guidance::copter::{CopterGuidance, CopterGuidanceConfig};
/// # use lapwing::mixers::TableMixer;
/// # use lapwing::stabilizers::copter::{CopterStabilizer, CopterStabilizerConfig};
/// # use lapwing::{Actuator, ActuatorCommand, Command, Commander, StateSource, VehicleState};
/// use lapwing::params::Params;
/// use lapwing::{Configurable, FlightLoop};
/// # struct Hover;
/// # impl Commander for Hover {
/// #     fn next_command(&mut self, _: f32, _: &VehicleState) -> Command {
/// #         Command::default()
/// #     }
/// # }
/// # struct StillAir;
/// # impl StateSource for StillAir {
/// #     fn state(&mut self, _: Duration) -> VehicleState { VehicleState::default() }
/// # }
/// # impl Actuator for StillAir {
/// #     fn actuate(&mut self, _: &ActuatorCommand) {}
/// # }
/// # let mut flight_loop = FlightLoop::new(
/// #     Hover,
/// #     StillAir,
/// #     CopterGuidance::new(CopterGuidanceConfig::default()),
/// #     CopterStabilizer::new(CopterStabilizerConfig::default()),
/// #     TableMixer::quad_x(),
/// #     (),
/// # );
///
/// flight_loop.set_param("GUID_ALT_P", 2.5).expect("valid value");
/// flight_loop.set_param("STAB_RATE_RLL_P", 0.2).expect("valid value");
/// assert_eq!(flight_loop.guidance().config().altitude.gains.p, 2.5);
/// assert_eq!(flight_loop.param("STAB_RATE_RLL_P"), Some(0.2));
/// ```
/// Autotune stages on a [`Tunable`] stabilizer, between ticks; forwarded so the loop hands out
/// no `&mut` to its components.
impl<C, V, G, S, M, T> FlightLoop<C, V, G, S, M, T> {
    /// Lends the loop the buffer its stabilizer's probes record into, held for as long as the
    /// loop runs: lend one where autotune is wired, and only there ([`ProbeBuffer`]). Each
    /// [`start_probe`](Self::start_probe) moves it into the probe, and
    /// [`stop_probe`](Self::stop_probe) takes it back. Returns the buffer not kept: the one
    /// lent before, if the loop held it, or `buffer` itself while a probe holds the lent one,
    /// so neither is lost when that probe hands its buffer back.
    ///
    /// # Examples
    ///
    /// ```
    /// # use lapwing::{FlightLoop, guidance::copter::{CopterGuidance, CopterGuidanceConfig}};
    /// # use lapwing::stabilizers::copter::{CopterStabilizer, CopterStabilizerConfig, TunedLoop};
    /// # use lapwing::mixers::TableMixer;
    /// # use lapwing::testing::{ConstantCommander, NullVehicle};
    /// use lapwing::tuning::{NoProbeBuffer, ProbeBuffer, ProbeConfig};
    /// use lapwing::tuning::autotune::COPTER_RATE_STEP;
    ///
    /// # let mut flight_loop = FlightLoop::new(
    /// #     ConstantCommander::default(),
    /// #     NullVehicle::default(),
    /// #     CopterGuidance::new(CopterGuidanceConfig::default()),
    /// #     CopterStabilizer::new(CopterStabilizerConfig::default()),
    /// #     TableMixer::quad_x(),
    /// #     (),
    /// # );
    /// let step = ProbeConfig::Step(COPTER_RATE_STEP);
    /// assert_eq!(flight_loop.start_probe(TunedLoop::RollRate, step), Err(NoProbeBuffer));
    ///
    /// flight_loop.lend_probe_buffer(Box::leak(Box::new(ProbeBuffer::new())));
    /// assert_eq!(flight_loop.start_probe(TunedLoop::RollRate, step), Ok(()));
    /// ```
    pub fn lend_probe_buffer(
        &mut self,
        buffer: &'static mut ProbeBuffer,
    ) -> Option<&'static mut ProbeBuffer> {
        if self.probe_holds_buffer {
            return Some(buffer);
        }
        self.probe_buffer.replace(buffer)
    }

    /// Whether a probe can start: a buffer is lent and no probe holds it.
    pub fn probe_buffer_free(&self) -> bool {
        self.probe_buffer.is_some()
    }

    /// Starts a probe on one of the stabilizer's loops, from the next tick, recording into the
    /// lent buffer ([`Tunable::start_probe`]). A probe on the same loops is stopped first.
    ///
    /// # Errors
    ///
    /// [`NoProbeBuffer`] when no buffer is free: none was lent, or a probe on the
    /// stabilizer's other loops holds it.
    ///
    /// # Panics
    ///
    /// If `config` is invalid ([`ProbeConfig::validate`]).
    pub fn start_probe<L: Copy>(
        &mut self,
        target: L,
        config: ProbeConfig,
    ) -> Result<(), NoProbeBuffer>
    where
        S: Tunable<L>,
    {
        // Stopped, a probe on these loops gives back the buffer it holds.
        self.stop_probe::<L>();
        let buffer = self.probe_buffer.take().ok_or(NoProbeBuffer)?;
        let replaced = self.stabilizer.start_probe(target, config, buffer);
        // The stop above left no probe on these loops to replace.
        debug_assert!(replaced.is_none(), "a stopped probe was replaced");
        self.probe_holds_buffer = true;
        Ok(())
    }

    /// The stabilizer's current probe on its `L` loops, if any ([`Tunable::probe`]).
    pub fn probe<L: Copy>(&self) -> Option<(L, ProbeStatus)>
    where
        S: Tunable<L>,
    {
        self.stabilizer.probe()
    }

    /// Ends the probe on the stabilizer's `L` loops, hands its loop back, and takes back its
    /// buffer ([`Tunable::stop_probe`]). Returns the loop and its last status.
    pub fn stop_probe<L: Copy>(&mut self) -> Option<(L, ProbeStatus)>
    where
        S: Tunable<L>,
    {
        let stopped = self.stabilizer.stop_probe()?;
        self.probe_buffer = Some(stopped.buffer);
        self.probe_holds_buffer = false;
        Some((stopped.target, stopped.status))
    }
}

impl<C, V, G, S, M, T> Params for FlightLoop<C, V, G, S, M, T>
where
    C: Commander,
    V: StateSource,
    G: Params,
    S: Params,
{
    fn param_count(&self) -> usize {
        self.param_parts()
            .iter()
            .map(|part| part.param_count())
            .sum()
    }

    fn param_name(&self, index: usize) -> Option<&'static str> {
        let (part, i) = self.locate_param(index)?;
        self.param_parts()[part].param_name(i)
    }

    fn param_at(&self, index: usize) -> Option<f32> {
        let (part, i) = self.locate_param(index)?;
        self.param_parts()[part].param_at(i)
    }

    /// Forwards to the part holding the param.
    fn requires_disarmed(&self, index: usize) -> bool {
        requires_disarmed_in(&self.param_parts(), index)
    }

    /// Sets the param in the part holding it; [`ParamError::Armed`] for one that
    /// [`requires_disarmed`](Params::requires_disarmed) while the last tick was armed.
    fn set_param_at(&mut self, index: usize, value: f32) -> Result<(), ParamError> {
        if self.armed && self.requires_disarmed(index) {
            return Err(ParamError::Armed);
        }
        match self.locate_param(index).ok_or(ParamError::Unknown)? {
            (GUIDANCE_PARAMS, i) => self.guidance.set_param_at(i, value),
            (STABILIZER_PARAMS, i) => self.stabilizer.set_param_at(i, value),
            (COMMANDER_PARAMS, i) => {
                let params = self.commander.params_mut().ok_or(ParamError::Unknown)?;
                params.set_param_at(i, value)
            }
            (_, i) => {
                let params = self.vehicle.params_mut().ok_or(ParamError::Unknown)?;
                params.set_param_at(i, value)
            }
        }
    }
}

// Each part's place in `FlightLoop::param_parts`; the vehicle's is the last.
const GUIDANCE_PARAMS: usize = 0;
const STABILIZER_PARAMS: usize = 1;
const COMMANDER_PARAMS: usize = 2;

impl<C, V, G, S, M, T> FlightLoop<C, V, G, S, M, T>
where
    C: Commander,
    V: StateSource,
    G: Params,
    S: Params,
{
    /// The parts whose params the loop serves, in order: guidance, stabilizer, commander, and
    /// vehicle ([`StateSource::params`]). A commander or vehicle without params is an empty
    /// table, so it takes no index.
    fn param_parts(&self) -> [&dyn Params; 4] {
        [
            &self.guidance,
            &self.stabilizer,
            self.commander.params().unwrap_or(&NoParams),
            self.vehicle.params().unwrap_or(&NoParams),
        ]
    }

    /// Where a combined param index falls: the part in [`param_parts`](Self::param_parts), and
    /// the index within it.
    fn locate_param(&self, index: usize) -> Option<(usize, usize)> {
        locate(&self.param_parts(), index)
    }
}

/// A part with no params: holds the place of a commander or vehicle that has none.
struct NoParams;

impl Params for NoParams {
    fn param_count(&self) -> usize {
        0
    }

    fn param_name(&self, _index: usize) -> Option<&'static str> {
        None
    }

    fn param_at(&self, _index: usize) -> Option<f32> {
        None
    }

    fn set_param_at(&mut self, _index: usize, _value: f32) -> Result<(), ParamError> {
        Err(ParamError::Unknown)
    }
}
