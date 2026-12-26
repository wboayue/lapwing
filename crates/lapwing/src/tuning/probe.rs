//! What an autotune stage runs inside the tick: see [`Probe`].

use super::identify::FitScratch;
use super::{
    IdentifyAbort, IdentifyConfig, IdentifyProbe, IdentifyStatus, RateModel, StepAbort, StepConfig,
    StepMetrics, StepProbe, StepStatus, WingModel, WingStatus,
};
use crate::controllers::InvalidConfig;

/// How to excite and measure one loop: what a [`Probe`] runs.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ProbeConfig {
    /// A step: the loop's setpoint is held at a step and its response measured.
    Step(StepConfig),
    /// Identification: a square wave added to the loop's setpoint while its axis's rate and
    /// moment are recorded and fitted. Its amplitude is in the target loop's setpoint units;
    /// [`COPTER_IDENTIFY`](crate::tuning::autotune::COPTER_IDENTIFY) is for the roll and pitch
    /// rate loops.
    Identify(IdentifyConfig),
    /// A wing's identification: the [`Identify`](Self::Identify) square wave on a plane's
    /// rate loop, its axis fitted to a [`WingModel`]
    /// ([`WingIdentifyProbe`](super::WingIdentifyProbe)). The
    /// [`PlaneStabilizer`](crate::stabilizers::plane::PlaneStabilizer) hosts it; a [`Probe`]
    /// flies it as an [`Identify`](Self::Identify), so a copter's firmware doesn't carry the
    /// wing fit.
    IdentifyWing(IdentifyConfig),
}

impl ProbeConfig {
    /// Checks the probe's config ([`StepConfig::validate`], [`IdentifyConfig::validate`]).
    ///
    /// # Examples
    ///
    /// ```
    /// use lapwing::tuning::autotune::COPTER_RATE_STEP;
    /// use lapwing::tuning::{ProbeConfig, StepConfig};
    ///
    /// assert!(ProbeConfig::Step(COPTER_RATE_STEP).validate().is_ok());
    /// let bad = StepConfig { duration_s: 0.0, ..COPTER_RATE_STEP };
    /// assert!(ProbeConfig::Step(bad).validate().is_err());
    /// ```
    pub fn validate(&self) -> Result<(), InvalidConfig> {
        match self {
            Self::Step(config) => config.validate(),
            Self::Identify(config) | Self::IdentifyWing(config) => config.validate(),
        }
    }

    /// Whether the probe is an identification (a copter's or a wing's).
    pub fn is_identify(&self) -> bool {
        matches!(self, Self::Identify(_) | Self::IdentifyWing(_))
    }
}

/// What the host tells a probe about its loop each tick, before the loop's controller runs.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LoopSignals {
    /// The loop's setpoint this tick, as its controller would see it (a saturated angle, a
    /// heading).
    pub setpoint: f32,
    /// The error the loop acts on: setpoint − measurement (wrapped for a heading).
    pub error: f32,
    /// Whether the loop's output, or the loop under it, was clipped on the last tick.
    pub saturated: bool,
    /// The loop's axis's body rate this tick, unfiltered, in rad/s: the identify probe fits the
    /// airframe from it. A copter's rate loop measures the rate through the gyro low-pass
    /// instead ([`measurement`](Self::measurement)).
    pub rate_radps: f32,
    /// The loop's axis's moment command on the last tick, normalized to `[-1, 1]`: as
    /// commanded, before the mixer; a clip shows in [`saturated`](Self::saturated).
    pub last_moment: f32,
    /// The angle of attack the axis's moment works against, in rad: a wing's pitch axis's,
    /// nose up from the flight path; 0 on every other axis. A wing identification fits the
    /// wing's stiffness on it ([`WingIdentifyProbe`](super::WingIdentifyProbe)).
    pub alpha_rad: f32,
}

impl LoopSignals {
    /// The measurement: `setpoint − error`, consistent with the setpoint even for a wrapped
    /// heading.
    pub fn measurement(&self) -> f32 {
        self.setpoint - self.error
    }
}

/// Where a running probe stands.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Progress {
    /// Time into the step.
    Step {
        /// Seconds since the step.
        elapsed_s: f32,
    },
    /// Time into the excitation.
    Identify {
        /// Seconds since the excitation began.
        elapsed_s: f32,
        /// Whether the excitation has ended and the probe fits what it recorded over ticks
        /// ([`IdentifyConfig::fit_rows_per_tick`]); it offsets nothing meanwhile.
        fitting: bool,
    },
}

/// What a finished probe measured.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Measurement {
    /// The step response.
    Step(StepMetrics),
    /// The axis's fitted model.
    Identify(RateModel),
    /// The wing axis's fitted model.
    Wing(WingModel),
}

/// Why a probe gave up.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum ProbeAbort {
    /// The step response ran the wrong way or away.
    Step(StepAbort),
    /// The fit couldn't be solved.
    Identify(IdentifyAbort),
}

/// Where a probe stands, as its host reports it ([`Tunable::probe`](super::Tunable::probe)).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ProbeStatus {
    /// The probe is flying the loop.
    Running(Progress),
    /// Measured; the loop is back with its controller.
    Done(Measurement),
    /// The probe gave up; the loop is back with its controller.
    Aborted(ProbeAbort),
    /// The host idled the loop under test, e.g. a
    /// [`CopterStabilizer`](crate::stabilizers::copter::CopterStabilizer) angle or heading loop
    /// on a [`Setpoint::Rate`](crate::Setpoint::Rate) tick (the pilot switched to acro). The
    /// loop is back with its controller, and the rate tick clears the idle angle loops' I terms.
    Interrupted,
}

impl ProbeStatus {
    /// Whether the probe still flies the loop.
    pub fn is_running(&self) -> bool {
        matches!(self, Self::Running(_))
    }
}

impl From<StepStatus> for ProbeStatus {
    fn from(status: StepStatus) -> Self {
        match status {
            StepStatus::Running { elapsed_s } => Self::Running(Progress::Step { elapsed_s }),
            StepStatus::Done(metrics) => Self::Done(Measurement::Step(metrics)),
            StepStatus::Aborted(abort) => Self::Aborted(ProbeAbort::Step(abort)),
        }
    }
}

impl From<WingStatus> for ProbeStatus {
    fn from(status: WingStatus) -> Self {
        match status {
            WingStatus::Running { elapsed_s } => Self::Running(Progress::Identify {
                elapsed_s,
                fitting: false,
            }),
            WingStatus::Done(model) => Self::Done(Measurement::Wing(model)),
            WingStatus::Aborted(abort) => Self::Aborted(ProbeAbort::Identify(abort)),
        }
    }
}

impl From<IdentifyStatus> for ProbeStatus {
    fn from(status: IdentifyStatus) -> Self {
        match status {
            IdentifyStatus::Running { elapsed_s, fitting } => {
                Self::Running(Progress::Identify { elapsed_s, fitting })
            }
            IdentifyStatus::Done(model) => Self::Done(Measurement::Identify(model)),
            IdentifyStatus::Aborted(abort) => Self::Aborted(ProbeAbort::Identify(abort)),
        }
    }
}

/// One loop's excitation and measurement, stepped by its host inside the tick: the host feeds
/// it the loop's [`LoopSignals`] before the loop's controller runs and runs the controller on
/// the setpoint it returns.
///
/// The host owns the loop and the handoff; the probe owns the signal and what it measures.
/// It records into a lent [`ProbeBuffer`], held until [`into_buffer`](Self::into_buffer)
/// hands it back. No allocation.
///
/// # Examples
///
/// ```
/// use lapwing::tuning::autotune::COPTER_RATE_STEP;
/// use lapwing::tuning::{LoopSignals, Probe, ProbeBuffer, ProbeConfig};
///
/// let buffer = Box::leak(Box::new(ProbeBuffer::new()));
/// let mut probe = Probe::new(ProbeConfig::Step(COPTER_RATE_STEP), buffer);
/// // Rolling right at 0.5 rad/s: the step is 1 rad/s above where it started.
/// let signals = LoopSignals { setpoint: 0.0, error: -0.5, ..LoopSignals::default() };
/// assert_eq!(probe.step(0.004, &signals), 0.5 + COPTER_RATE_STEP.amplitude);
/// assert!(probe.status().is_running());
/// let _buffer = probe.into_buffer(); // for the next probe
/// ```
#[derive(Debug, PartialEq)]
pub struct Probe {
    kind: Kind,
}

#[derive(Debug, PartialEq)]
enum Kind {
    /// A step records nothing: it only holds the buffer for the next probe.
    Step {
        probe: StepProbe,
        buffer: &'static mut ProbeBuffer,
    },
    Identify(IdentifyProbe),
}

impl Probe {
    /// A probe ready to run, recording into `buffer`.
    ///
    /// # Panics
    ///
    /// If `config` is invalid ([`ProbeConfig::validate`]).
    pub fn new(config: ProbeConfig, buffer: &'static mut ProbeBuffer) -> Self {
        let kind = match config {
            ProbeConfig::Step(config) => Kind::Step {
                probe: StepProbe::new(config),
                buffer,
            },
            ProbeConfig::Identify(config) | ProbeConfig::IdentifyWing(config) => {
                Kind::Identify(IdentifyProbe::new(config, buffer))
            }
        };
        Self { kind }
    }

    /// Whether the probe replaces the loop's setpoint outright (a step) rather than adding to
    /// it (an identification).
    pub(crate) fn replaces_setpoint(&self) -> bool {
        matches!(self.kind, Kind::Step { .. })
    }

    /// Advances the probe by `dt` seconds with the loop's `signals` and returns the setpoint
    /// the loop's controller runs on this tick, in place of its own.
    ///
    /// # Panics
    ///
    /// If `dt` is not positive and finite.
    pub fn step(&mut self, dt: f32, signals: &LoopSignals) -> f32 {
        match &mut self.kind {
            Kind::Step { probe, .. } => probe.step(dt, signals.measurement(), signals.saturated),
            Kind::Identify(identify) => {
                let offset = identify.step(dt, signals.rate_radps, signals.last_moment);
                signals.setpoint + offset
            }
        }
    }

    /// Where the probe stands; never [`ProbeStatus::Interrupted`], which only a host reports.
    pub fn status(&self) -> ProbeStatus {
        match &self.kind {
            Kind::Step { probe, .. } => probe.status().into(),
            Kind::Identify(identify) => identify.status().into(),
        }
    }

    /// Ends the probe and hands back its buffer.
    pub fn into_buffer(self) -> &'static mut ProbeBuffer {
        match self.kind {
            Kind::Step { buffer, .. } => buffer,
            Kind::Identify(identify) => identify.into_buffer(),
        }
    }
}

/// Samples a [`ProbeBuffer`] row holds: an [`IdentifyProbe`]'s window.
pub(super) const PROBE_BUFFER_ROW: usize = super::identify::WINDOW_CAPACITY;

/// Rows in a [`ProbeBuffer`]: an identification's rate, moment, and offset columns and its
/// integrated fit's scratch.
const PROBE_BUFFER_ROWS: usize = 4;

/// The memory a running probe records into and fits from: an identification's window, its
/// least squares' sums, and its integrated fit's scratch and progress, about 37 KB, lent to
/// the probe for as long as it runs.
///
/// The stabilizers autotune tunes hold none of it while no probe runs. Whoever wires autotune
/// lends one buffer to the [`FlightLoop`](crate::FlightLoop)
/// ([`lend_probe_buffer`](crate::FlightLoop::lend_probe_buffer)), which moves it into each
/// probe it starts and takes it back when the probe stops. It's `'static` because a probe
/// holds it across ticks inside a stabilizer, which has no lifetime to borrow it for: a board
/// keeps it in a `static`, a host can leak a boxed one.
///
/// # Examples
///
/// ```
/// use lapwing::tuning::ProbeBuffer;
///
/// // On a host; a board takes a `&'static mut` to a `static` instead.
/// let buffer: &'static mut ProbeBuffer = Box::leak(Box::new(ProbeBuffer::new()));
/// # let _ = buffer;
/// ```
#[derive(PartialEq)]
pub struct ProbeBuffer {
    /// Columns of samples or scratch; each probe says which row holds what.
    pub(super) rows: [[f32; PROBE_BUFFER_ROW]; PROBE_BUFFER_ROWS],
    /// One flag per sample.
    pub(super) flags: [bool; PROBE_BUFFER_ROW],
    /// An identification's fits, fed and advanced as it runs.
    pub(super) fit: FitScratch,
}

impl ProbeBuffer {
    /// A zeroed buffer; `const`, so a board can place one in a `static`.
    pub const fn new() -> Self {
        Self {
            rows: [[0.0; PROBE_BUFFER_ROW]; PROBE_BUFFER_ROWS],
            flags: [false; PROBE_BUFFER_ROW],
            fit: FitScratch::new(),
        }
    }

    /// Zeroes it in place, so a probe starts as on a fresh buffer.
    pub(super) fn clear(&mut self) {
        for row in &mut self.rows {
            row.fill(0.0);
        }
        self.flags.fill(false);
        self.fit = FitScratch::new();
    }
}

impl Default for ProbeBuffer {
    fn default() -> Self {
        Self::new()
    }
}

/// Without its 37 KB of samples and sums.
impl core::fmt::Debug for ProbeBuffer {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("ProbeBuffer").finish_non_exhaustive()
    }
}

/// A fresh buffer for a test, leaked.
#[cfg(test)]
pub(crate) fn test_buffer() -> &'static mut ProbeBuffer {
    Box::leak(Box::default())
}

#[cfg(test)]
mod tests;
