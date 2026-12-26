//! The protocol's messages.

use core::time::Duration;

use lapwing::{
    ActuatorCommand, Command, ControlMode, ControlOutput, FailsafeState, FlightModeReport,
    FlightRegime, Saturation, Setpoint, TelemetryRecord, VehicleState, WindEstimate,
    estimation::EstimatorHealth, home::Home, params,
};
use serde::{Deserialize, Serialize};

use crate::autotune::{AutotuneReport, AutotuneRequest};
use crate::diagnostics::{DiagnosticsReply, DiagnosticsRequest};
use crate::frame::{Message, sealed::Sealed};
use crate::hil::{HilActuators, HilSensors};

#[cfg(test)]
mod tests;

/// A parameter name, at most [`params::MAX_NAME_LEN`] bytes (see [`lapwing::params`]).
/// `u8` length: smaller in memory, same on the wire.
pub type ParamName = heapless::String<{ params::MAX_NAME_LEN }, u8>;

/// The uplinks that steer the vehicle, for a link-fed commander:
/// [`Uplink::Control`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum Control {
    /// Keeps the link alive; the flight controller tracks staleness from it.
    Heartbeat,
    /// What to fly, as a core [`Command`].
    Command(Command),
    /// Arm (`true`) or disarm request, subject to the flight controller's arm policy.
    Arm(bool),
    /// The regime to fly in, e.g. a ground station's VTOL transition; guidance decides whether
    /// and when it is flown ([`FlightModeReport`]).
    Regime(FlightRegime),
}

/// A parameter request from the companion: [`Uplink::Param`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum ParamRequest {
    /// Set one parameter by name, in its own units. Echoed with the **value sent** if accepted
    /// (exact under the core `Params` stores-or-rejects contract, where a degree param's
    /// read-back may differ in the last bit) and the current value if rejected; an unknown name
    /// gets no reply.
    Set {
        /// Parameter name.
        name: ParamName,
        /// New value.
        value: f32,
    },
    /// List every parameter, one [`ParamValue`] each, in index order. Restarts a listing
    /// already in progress.
    List,
}

/// One parameter's value: [`Downlink::Param`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ParamValue {
    /// Parameter name.
    pub name: ParamName,
    /// Value, in the parameter's own units.
    pub value: f32,
    /// The airframe's value, in the same units: what the parameter held when the flight loop
    /// was built, before any saved params loaded over it
    /// ([`ParamServer::snapshot_defaults`](crate::params::ParamServer::snapshot_defaults)).
    /// `None` when the flight controller took no snapshot. A ground station offers it as the
    /// value "reset to default" restores.
    pub default: Option<f32>,
    /// Index of this parameter, `0..count`, stable across the flight controller's lifetime.
    pub index: u16,
    /// Number of parameters.
    pub count: u16,
}

/// Longest [`Downlink::Status`] text in bytes.
pub const MAX_STATUS_LEN: usize = 64;

/// [`Downlink::Status`] text, at most [`MAX_STATUS_LEN`] bytes.
/// `u8` length: smaller in memory, same on the wire.
pub type StatusText = heapless::String<MAX_STATUS_LEN, u8>;

/// Companion/host → flight controller.
///
/// # Examples
///
/// ```
/// use lapwing_link::lapwing::{AttitudeCommand, Command, ControlInput};
/// use lapwing_link::{Control, MAX_FRAME_LEN, Message, Uplink};
///
/// let hover = Uplink::Control(Control::Command(Command::armed(ControlInput::Attitude(
///     AttitudeCommand {
///         throttle: 0.5,
///         ..Default::default()
///     },
/// ))));
/// let mut frame = [0u8; MAX_FRAME_LEN];
/// let len = hover.encode(&mut frame).unwrap();
/// assert_eq!(Uplink::decode(&mut frame[..len]), Ok(hover));
/// ```
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[non_exhaustive]
pub enum Uplink {
    /// Steers the vehicle; for a link-fed commander.
    Control(Control),
    /// Set a parameter or list them all; answered with [`Downlink::Param`]s. See
    /// [`ParamServer`](crate::params::ParamServer).
    Param(ParamRequest),
    /// Start or stop an autotune; answered with [`Downlink::Autotune`] reports.
    Autotune(AutotuneRequest),
    /// Ask for a health or crash report, or a reboot; answered with one
    /// [`Downlink::Diagnostics`]. See [`crate::diagnostics`].
    Diagnostics(DiagnosticsRequest),
    /// One tick's sensor readings, under hardware in the loop: the board steps on it and
    /// answers with one [`Downlink::Actuators`]. See [`crate::hil`].
    Sensors(HilSensors),
}

/// Flight controller → companion/host.
///
/// # Examples
///
/// ```
/// use lapwing_link::lapwing::{ControlMode, FlightModeReport};
/// use lapwing_link::{Downlink, MAX_FRAME_LEN, Message};
///
/// let heartbeat = Downlink::Heartbeat {
///     armed: false,
///     mode: ControlMode::Attitude,
///     flight_mode: FlightModeReport::default(),
///     link_ok: true,
///     landed: None,
///     crashed: false,
///     home: Default::default(),
/// };
/// let mut frame = [0u8; MAX_FRAME_LEN];
/// let len = heartbeat.encode(&mut frame).unwrap();
/// assert_eq!(Downlink::decode(&mut frame[..len]), Ok(heartbeat));
/// ```
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[non_exhaustive]
pub enum Downlink {
    /// Flight controller status.
    Heartbeat {
        /// Motors armed.
        armed: bool,
        /// Control mode: the kind of the commanded input (sticks, waypoint, land), not the
        /// regime; that is `flight_mode`.
        mode: ControlMode,
        /// The regime guidance flies, and why it isn't the requested one
        /// ([`TelemetryRecord::flight_mode`]).
        flight_mode: FlightModeReport,
        /// The flight controller is hearing the companion: `false` while a failsafe flies the
        /// fallback ([`FailsafeState::Fallback`]), `true` otherwise, including without a failsafe.
        link_ok: bool,
        /// Whether guidance reads the vehicle on the ground
        /// ([`TelemetryRecord::landed`]); `None` when it reads no ground, or disarmed.
        landed: Option<bool>,
        /// The flight controller disarmed the vehicle on a crash, and it hasn't armed since
        /// ([`TelemetryRecord::crashed`]): a level, so a lost frame can't hide it.
        crashed: bool,
        /// Home, kept by the flight controller from the latest arming
        /// ([`HomeTracker`](lapwing::home::HomeTracker)), so a companion that restarts
        /// in flight still has the takeoff point.
        home: Home,
    },
    /// Estimated vehicle state.
    State(VehicleState),
    /// Control output: commanded thrust and the limits hit, sent with each state.
    Output(Output),
    /// One tick's full telemetry, for debugging and tuning; opt-in, at a lower rate.
    Record(Record),
    /// One parameter's value: a listing entry or a write's echo.
    Param(ParamValue),
    /// Human-readable status text.
    Status(StatusText),
    /// An autotune's progress: one report per step of the run, and the answers to an
    /// [`Uplink::Autotune`].
    Autotune(AutotuneReport),
    /// The answer to an [`Uplink::Diagnostics`].
    Diagnostics(DiagnosticsReply),
    /// One tick's motor and servo commands, under hardware in the loop: the answer to an
    /// [`Uplink::Sensors`]. See [`crate::hil`].
    Actuators(HilActuators),
}

impl Sealed for Uplink {}
impl Message for Uplink {}
impl Sealed for Downlink {}
impl Message for Downlink {}

/// What the control loop is putting out: [`Downlink::Output`]. Small enough to stream with
/// every [`Downlink::State`], so a companion gets thrust and saturation without a [`Record`].
///
/// # Examples
///
/// ```
/// use lapwing_link::lapwing::Saturation;
/// use lapwing_link::{Downlink, MAX_FRAME_LEN, Message, Output};
///
/// let mut saturation = Saturation::default();
/// saturation.tilt = true;
/// let output = Downlink::Output(Output { thrust: 0.5, saturation });
/// let mut frame = [0u8; MAX_FRAME_LEN];
/// let len = output.encode(&mut frame).unwrap();
/// assert_eq!(Downlink::decode(&mut frame[..len]), Ok(output));
/// ```
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct Output {
    /// Normalized collective thrust the stabilizer commanded on the latest tick
    /// ([`ControlOutput::thrust`]).
    pub thrust: f32,
    /// Limits hit on any tick since the previous [`Downlink::Output`], so a saturation shorter
    /// than the send interval still shows.
    pub saturation: Saturation,
}

/// Owned copy of a core [`TelemetryRecord`], which borrows its parts and so can't be
/// deserialized. Same fields, same meaning.
///
/// # Examples
///
/// ```
/// use core::time::Duration;
/// use lapwing_link::Record;
/// use lapwing_link::lapwing::{
///     ActuatorCommand, Command, ControlOutput, FlightModeReport, Saturation, Setpoint,
///     TelemetryRecord, VehicleState,
/// };
///
/// let (command, state) = (Command::default(), VehicleState::default());
/// let setpoint = Setpoint::Attitude(Default::default());
/// let (control, actuators) = (ControlOutput::default(), ActuatorCommand::default());
/// let telemetry = TelemetryRecord {
///     tick: 0,
///     time: Duration::ZERO,
///     dt: Duration::from_millis(4),
///     elapsed: Duration::from_millis(4),
///     armed: false,
///     command: &command,
///     setpoint: &setpoint,
///     state: &state,
///     control: &control,
///     actuators: &actuators,
///     saturation: Saturation::default(),
///     failsafe: None,
///     flight_mode: FlightModeReport::default(),
///     wind: None,
///     landed: None,
///     estimator_health: None,
///     crashed: false,
/// };
///
/// let record = Record::from(&telemetry);
/// assert_eq!(record.telemetry().dt, telemetry.dt);
/// ```
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Record {
    /// This tick's number ([`TelemetryRecord::tick`]).
    pub tick: u32,
    /// When this tick started, from the first tick's start ([`TelemetryRecord::time`]).
    pub time: Duration,
    /// Nominal loop period.
    pub dt: Duration,
    /// Measured time since the previous tick started ([`TelemetryRecord::elapsed`]).
    pub elapsed: Duration,
    /// Whether the loop ran armed ([`TelemetryRecord::armed`]).
    pub armed: bool,
    /// Command the commander produced.
    pub command: Command,
    /// Setpoint guidance derived from `command`.
    pub setpoint: Setpoint,
    /// Estimated vehicle state the stabilizer acted on.
    pub state: VehicleState,
    /// Stabilizer output.
    pub control: ControlOutput,
    /// Mixer output sent to the actuators.
    pub actuators: ActuatorCommand,
    /// Limits hit this tick.
    pub saturation: Saturation,
    /// Which commander a failsafe let fly; `None` without a failsafe.
    pub failsafe: Option<FailsafeState>,
    /// The flight mode guidance flew, and why it isn't the requested regime.
    pub flight_mode: FlightModeReport,
    /// Guidance's wind estimate ([`TelemetryRecord::wind`]); `None` without one.
    pub wind: Option<WindEstimate>,
    /// Whether guidance reads the vehicle on the ground ([`TelemetryRecord::landed`]).
    pub landed: Option<bool>,
    /// Which parts of `state` the estimator trusts ([`TelemetryRecord::estimator_health`]);
    /// `None` without an estimator.
    pub estimator_health: Option<EstimatorHealth>,
    /// Disarmed by a crash and not armed since ([`TelemetryRecord::crashed`]).
    pub crashed: bool,
}

impl Record {
    /// Borrows this record as a core [`TelemetryRecord`], e.g. to feed a host-side
    /// `TelemetryPublisher`.
    pub fn telemetry(&self) -> TelemetryRecord<'_> {
        TelemetryRecord {
            tick: self.tick,
            time: self.time,
            dt: self.dt,
            elapsed: self.elapsed,
            armed: self.armed,
            command: &self.command,
            setpoint: &self.setpoint,
            state: &self.state,
            control: &self.control,
            actuators: &self.actuators,
            saturation: self.saturation,
            failsafe: self.failsafe,
            flight_mode: self.flight_mode,
            wind: self.wind,
            landed: self.landed,
            estimator_health: self.estimator_health,
            crashed: self.crashed,
        }
    }
}

impl From<&TelemetryRecord<'_>> for Record {
    fn from(record: &TelemetryRecord<'_>) -> Self {
        Self {
            tick: record.tick,
            time: record.time,
            dt: record.dt,
            elapsed: record.elapsed,
            armed: record.armed,
            command: *record.command,
            setpoint: *record.setpoint,
            state: record.state.clone(),
            control: *record.control,
            actuators: *record.actuators,
            saturation: record.saturation,
            failsafe: record.failsafe,
            flight_mode: record.flight_mode,
            wind: record.wind,
            landed: record.landed,
            estimator_health: record.estimator_health,
            crashed: record.crashed,
        }
    }
}
