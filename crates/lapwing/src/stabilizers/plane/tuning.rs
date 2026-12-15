//! Autotune stages hosted by the [`PlaneStabilizer`]: one loop's setpoint replaced by a
//! [`Probe`]. See the "Tuning" section on the [module docs](super).

use crate::VehicleState;
use crate::controllers::RateGains;
use crate::tuning::{
    LoopSignals, Probe, ProbeBuffer, ProbeConfig, ProbeStatus, StoppedProbe, Tunable,
    WingIdentifyProbe,
};

use super::{PlaneStabilizer, PlaneStabilizerConfig};

#[cfg(test)]
mod tests;

/// A loop of the [`PlaneStabilizer`] that a tuning stage can replace.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PlaneLoop {
    /// Roll rate loop: a probe sets the roll rate setpoint, in rad/s.
    RollRate,
    /// Pitch rate loop: a probe sets the pitch rate setpoint, in rad/s.
    PitchRate,
    /// Roll angle loop: a probe sets the bank setpoint, in rad.
    Roll,
    /// Pitch angle loop: a probe sets the pitch setpoint, in rad.
    Pitch,
}

/// One axis's gains on the [`PlaneStabilizer`]: its rate loop's, and its attitude loop's time
/// constant. A loop's stage reads and sets its whole axis: on a plane the rate loop's
/// feedforward and the attitude loop's time constant are tuned together, against one attitude
/// step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlaneAxisGains {
    /// The rate loop's gains.
    pub rate: RateGains,
    /// The attitude loop's time constant, in s: the rate target is the error divided by it.
    pub time_constant_s: f32,
}

impl PlaneLoop {
    /// The body axis this loop flies: 0 roll, 1 pitch.
    ///
    /// # Examples
    ///
    /// ```
    /// use lapwing::stabilizers::plane::PlaneLoop;
    ///
    /// assert_eq!(PlaneLoop::Pitch.axis(), 1);
    /// ```
    pub fn axis(self) -> usize {
        match self {
            Self::RollRate | Self::Roll => 0,
            Self::PitchRate | Self::Pitch => 1,
        }
    }

    /// Whether this is a rate loop (the others are angle loops).
    pub fn is_rate(self) -> bool {
        matches!(self, Self::RollRate | Self::PitchRate)
    }

    /// The rate loop under this angle loop; `None` for a rate loop.
    ///
    /// # Examples
    ///
    /// ```
    /// use lapwing::stabilizers::plane::PlaneLoop;
    ///
    /// assert_eq!(PlaneLoop::Roll.inner(), Some(PlaneLoop::RollRate));
    /// assert_eq!(PlaneLoop::RollRate.inner(), None);
    /// ```
    pub fn inner(self) -> Option<Self> {
        match self {
            Self::Roll => Some(Self::RollRate),
            Self::Pitch => Some(Self::PitchRate),
            Self::RollRate | Self::PitchRate => None,
        }
    }

    /// The gains of this loop's axis in `config`.
    ///
    /// # Examples
    ///
    /// ```
    /// use lapwing::stabilizers::plane::{PlaneLoop, PlaneStabilizerConfig};
    ///
    /// let mut config = PlaneStabilizerConfig::default();
    /// let mut gains = PlaneLoop::Pitch.gains(&config);
    /// gains.time_constant_s = 0.6;
    /// PlaneLoop::PitchRate.set_gains(&mut config, gains);
    /// assert_eq!(config.time_constant_s.y, 0.6);
    /// ```
    pub fn gains(self, config: &PlaneStabilizerConfig) -> PlaneAxisGains {
        match self.axis() {
            0 => PlaneAxisGains {
                rate: config.rate.roll,
                time_constant_s: config.time_constant_s.x,
            },
            _ => PlaneAxisGains {
                rate: config.rate.pitch,
                time_constant_s: config.time_constant_s.y,
            },
        }
    }

    /// Sets the gains of this loop's axis in `config`.
    pub fn set_gains(self, config: &mut PlaneStabilizerConfig, gains: PlaneAxisGains) {
        match self.axis() {
            0 => {
                config.rate.roll = gains.rate;
                config.time_constant_s.x = gains.time_constant_s;
            }
            _ => {
                config.rate.pitch = gains.rate;
                config.time_constant_s.y = gains.time_constant_s;
            }
        }
    }
}

/// A tuning stage: the loop under test and its probe.
#[derive(Debug, PartialEq)]
pub(super) struct Stage {
    target: PlaneLoop,
    probe: StageProbe,
    /// The loop has been handed back (finished, interrupted, or stopped): no more override.
    handed_back: bool,
    interrupted: bool,
}

/// A stage's probe: a wing identification, which only a plane hosts, or any other.
#[derive(Debug, PartialEq)]
enum StageProbe {
    Wing(WingIdentifyProbe),
    Other(Probe),
}

impl StageProbe {
    fn new(config: ProbeConfig, buffer: &'static mut ProbeBuffer) -> Self {
        match config {
            ProbeConfig::IdentifyWing(config) => Self::Wing(WingIdentifyProbe::new(config, buffer)),
            config => Self::Other(Probe::new(config, buffer)),
        }
    }

    fn into_buffer(self) -> &'static mut ProbeBuffer {
        match self {
            Self::Wing(wing) => wing.into_buffer(),
            Self::Other(probe) => probe.into_buffer(),
        }
    }

    /// The setpoint the loop flies this tick, `dt` on ([`Probe::step`]).
    fn step(&mut self, dt: f32, signals: &LoopSignals) -> f32 {
        match self {
            Self::Wing(wing) => {
                let offset = wing.step(
                    dt,
                    signals.rate_radps,
                    signals.last_moment,
                    signals.alpha_rad,
                );
                signals.setpoint + offset
            }
            Self::Other(probe) => probe.step(dt, signals),
        }
    }

    fn status(&self) -> ProbeStatus {
        match self {
            Self::Wing(wing) => wing.status().into(),
            Self::Other(probe) => probe.status(),
        }
    }
}

impl Stage {
    fn status(&self) -> ProbeStatus {
        if self.interrupted {
            ProbeStatus::Interrupted
        } else {
            self.probe.status()
        }
    }

    /// Its loop, last status, and buffer.
    fn stop(self) -> StoppedProbe<PlaneLoop> {
        StoppedProbe {
            target: self.target,
            status: self.status(),
            buffer: self.probe.into_buffer(),
        }
    }
}

impl Tunable<PlaneLoop> for PlaneStabilizer {
    /// Starts a probe on `target`: from the next [`stabilize`](crate::Stabilizer::stabilize),
    /// a [`Probe`] with `config` sets that loop's setpoint (see the "Tuning" section on the
    /// [module docs](super)).
    ///
    /// # Examples
    ///
    /// ```
    /// use lapwing::stabilizers::plane::{PlaneLoop, PlaneStabilizer, PlaneStabilizerConfig};
    /// use lapwing::tuning::{ProbeBuffer, ProbeConfig, ProbeStatus, StepConfig, Tunable};
    /// use lapwing::{PlaneSetpoint, Setpoint, Stabilizer, VehicleState};
    ///
    /// let mut stabilizer = PlaneStabilizer::new(PlaneStabilizerConfig::default());
    /// let step = StepConfig { amplitude: 0.3, duration_s: 1.0, settle_band: 0.1, filter_hz: 0.0 };
    /// let buffer = Box::leak(Box::new(ProbeBuffer::new()));
    /// stabilizer.start_probe(PlaneLoop::Roll, ProbeConfig::Step(step), buffer);
    ///
    /// // Level, with a level setpoint: the step asks for 0.3 rad of bank, so the wing rolls right.
    /// let level = Setpoint::Plane(PlaneSetpoint { thrust: 0.6, ..Default::default() });
    /// let output = stabilizer.stabilize(0.004, &level, &VehicleState::default());
    /// assert!(output.moments.x > 0.0);
    ///
    /// assert!(matches!(stabilizer.probe(), Some((PlaneLoop::Roll, ProbeStatus::Running(_)))));
    /// // Hands the roll loop back, and the buffer for the next probe.
    /// let stopped = stabilizer.stop_probe().expect("a probe was running");
    /// assert!(Tunable::<PlaneLoop>::probe(&stabilizer).is_none());
    /// # let _ = stopped.buffer;
    /// ```
    fn start_probe(
        &mut self,
        target: PlaneLoop,
        config: ProbeConfig,
        buffer: &'static mut ProbeBuffer,
    ) -> Option<StoppedProbe<PlaneLoop>> {
        let stopped = self.stop_probe();
        self.stage = Some(Stage {
            target,
            probe: StageProbe::new(config, buffer),
            handed_back: false,
            interrupted: false,
        });
        stopped
    }

    fn probe(&self) -> Option<(PlaneLoop, ProbeStatus)> {
        self.stage
            .as_ref()
            .map(|stage| (stage.target, stage.status()))
    }

    fn stop_probe(&mut self) -> Option<StoppedProbe<PlaneLoop>> {
        self.stage.take().map(Stage::stop)
    }
}

impl PlaneStabilizer {
    /// Ends a running stage as interrupted: its loop is idle, or the setpoint stopped flying
    /// the plane side (another setpoint, a transition). The loops have no derivative to reset,
    /// so handing back only stops the override; the rate integral stays.
    pub(crate) fn interrupt_stage(&mut self) {
        if let Some(stage) = self.stage.as_mut().filter(|stage| !stage.handed_back) {
            stage.handed_back = true;
            stage.interrupted = true;
        }
    }

    /// Ends any stage as interrupted, finished or not: priming (re-arming) ends it. The stage
    /// stays, holding its buffer, until [`stop_probe`](Tunable::stop_probe).
    pub(super) fn end_stage(&mut self) {
        if let Some(stage) = &mut self.stage {
            stage.handed_back = true;
            stage.interrupted = true;
        }
    }

    /// Ends a running angle stage as interrupted: a rate setpoint idles the attitude loops.
    pub(super) fn interrupt_angle_stage(&mut self) {
        if self.running_stage().is_some_and(|target| !target.is_rate()) {
            self.interrupt_stage();
        }
    }

    /// The loop the running stage replaces a setpoint on, or `None` when no stage runs.
    fn running_stage(&self) -> Option<PlaneLoop> {
        self.stage
            .as_ref()
            .filter(|stage| !stage.handed_back)
            .map(|stage| stage.target)
    }

    /// Steps a probe on an angle loop before its rate target is computed. `angles_rad` are the
    /// saturated bank and pitch setpoints, `error_rad` the body-frame attitude error the loops
    /// act on, `rates_radps` the body rates: the probe replaces its axis's angle.
    pub(super) fn probe_angles(
        &mut self,
        dt: f32,
        angles_rad: &mut [f32; 2],
        error_rad: [f32; 2],
        rates_radps: &crate::Vec3,
    ) {
        let Some(target) = self.running_stage().filter(|target| !target.is_rate()) else {
            return;
        };
        let axis = target.axis();
        let signals = LoopSignals {
            setpoint: angles_rad[axis],
            error: error_rad[axis],
            saturated: self.moment_clipped(axis),
            rate_radps: rates_radps[axis],
            last_moment: self.last_moments[axis],
            alpha_rad: 0.0,
        };
        if let Some(angle_rad) = self.step_stage(dt, &signals) {
            angles_rad[axis] = angle_rad;
        }
    }

    /// Steps a probe on a rate loop before the rate controller runs: the probe replaces its
    /// axis's rate in `desired_radps`, read against `state`'s body rates; a pitch probe also
    /// reads the angle of attack.
    pub(super) fn probe_rates(
        &mut self,
        dt: f32,
        desired_radps: &mut crate::Vec3,
        state: &VehicleState,
    ) {
        let Some(target) = self.running_stage().filter(|target| target.is_rate()) else {
            return;
        };
        let axis = target.axis();
        let rates_radps = &state.angular_velocity_radps;
        let alpha_rad = match target {
            PlaneLoop::PitchRate => self.angle_of_attack_rad(state),
            _ => 0.0,
        };
        let signals = LoopSignals {
            setpoint: desired_radps[axis],
            error: desired_radps[axis] - rates_radps[axis],
            saturated: self.moment_clipped(axis),
            rate_radps: rates_radps[axis],
            last_moment: self.last_moments[axis],
            alpha_rad,
        };
        if let Some(rate_radps) = self.step_stage(dt, &signals) {
            desired_radps[axis] = rate_radps;
        }
    }

    /// Hands the loop back once its probe has finished; call it at the end of the tick, after
    /// the loop's controller ran on the probe's last setpoint.
    pub(super) fn finish_stage(&mut self) {
        if let Some(stage) = self.stage.as_mut()
            && !stage.handed_back
            && !stage.probe.status().is_running()
        {
            stage.handed_back = true;
        }
    }

    fn step_stage(&mut self, dt: f32, signals: &LoopSignals) -> Option<f32> {
        let stage = self.stage.as_mut().filter(|stage| !stage.handed_back)?;
        Some(stage.probe.step(dt, signals))
    }

    /// Whether `axis`'s moment was at full deflection on the last tick.
    fn moment_clipped(&self, axis: usize) -> bool {
        self.last_moments[axis].abs() >= 1.0
    }
}
