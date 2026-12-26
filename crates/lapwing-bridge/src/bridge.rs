//! The translation between the native link and MAVLink, with no I/O: [`Bridge`] takes the
//! messages each side sent and queues what to send in an [`Outbox`]. The caller owns the
//! transports and the clock.

use std::time::{Duration, Instant};

use lapwing_link::autotune::AutotuneRequest;
use lapwing_link::diagnostics::DiagnosticsRequest;
use lapwing_link::lapwing::home::Home;
use lapwing_link::lapwing::{ControlMode, FlightModeReport};
use lapwing_link::{Control, Downlink, Uplink};
use lapwing_mavlink::FlatEarth;
use mavlink::MavHeader;
use mavlink::common::*;

use crate::autotune;
use crate::autotune_calls::{AutotuneCallError, AutotuneCalls};
use crate::commands::{CommandService, FcView};
use crate::connect::ConnectService;
use crate::diagnostics::{DiagnosticsError, DiagnosticsService, Origin};
use crate::encode;
use crate::interval::Interval;
use crate::metadata::MetadataService;
use crate::missions::{MissionList, MissionService, Missions};
use crate::outbox::Outbox;
use crate::param_calls::{ParamAnswer, ParamCall, ParamCallError, ParamCalls, ParamReply};
use crate::param_save::ParamSaver;
use crate::params::{DEFAULT_RESET_RESEND_AFTER, DEFAULT_RESET_RESENDS, ParamService};
use crate::setpoints::{SetpointService, ThrottleMode};
use crate::state::StateService;
use crate::takeover::Takeover;
use crate::vehicle::VehicleKind;

#[cfg(test)]
mod tests;

/// Identity and timing of the bridge a [`Pump`](crate::Pump) serves the ground station through.
///
/// # Examples
///
/// ```
/// use lapwing_bridge::{BridgeConfig, VehicleKind};
///
/// let config = BridgeConfig { vehicle: VehicleKind::Tailsitter, ..BridgeConfig::default() };
/// assert_eq!((config.system_id, config.component_id), (1, 1));
/// ```
#[derive(Debug, Clone, Copy)]
pub struct BridgeConfig {
    /// MAVLink system id the flight controller appears as.
    pub system_id: u8,
    /// MAVLink component id the flight controller appears as.
    pub component_id: u8,
    /// The vehicle the ground station sees: its heartbeat type, VTOL state and transitions,
    /// and the frame its attitude is shown in.
    pub vehicle: VehicleKind,
    /// How long after its last heartbeat the flight controller counts as gone.
    pub fc_timeout: Duration,
    /// Interval between `HEARTBEAT`s to the ground station.
    pub heartbeat_interval: Duration,
    /// Where local position sits on the earth; `None` sends no global position or home.
    pub earth: Option<FlatEarth>,
    /// Interval between attitude, position, and `VFR_HUD` messages.
    pub state_interval: Duration,
    /// Interval between `HOME_POSITION`s and `EXTENDED_SYS_STATE`s, which also go out on change.
    pub slow_interval: Duration,
    /// How long QGC's `COMPONENT_METADATA` request may go unanswered while the flight
    /// controller's first listing runs, so the param metadata it points to carries the
    /// listing's defaults. A listing of a copter's ~100 params takes under 1 s at two per tick;
    /// QGC resends the request after 1.2 s, three times.
    pub metadata_wait: Duration,
    /// How long after its last message the ground station counts as gone.
    pub gcs_timeout: Duration,
    /// Interval between `Control::Heartbeat`s to the flight controller, which keep its link
    /// fresh while the ground station is alive.
    pub link_heartbeat_interval: Duration,
    /// How long an arm or disarm may go unconfirmed by the flight controller's heartbeat before
    /// it is acked `FAILED`; under QGC's 1.2 s wait.
    pub arm_ack_timeout: Duration,
    /// Speed cap, in m/s, for position targets from offboard apps, which carry none.
    pub offboard_speed_mps: f32,
    /// What the joystick's throttle means.
    pub throttle: ThrottleMode,
    /// How long a diagnostics request, or an autotune start or stop from the HTTP server, may
    /// wait for the flight controller's reply.
    pub diagnostics_timeout: Duration,
    /// How long QGC's "Reset all to firmware's defaults" waits for a set's echo before sending
    /// its unanswered sets again. Shorter: a slow flight controller gets duplicate sets
    /// (harmless, each is idempotent).
    pub reset_resend_after: Duration,
    /// Times in a row a reset to defaults sends its unanswered sets again before giving up and
    /// warning the ground station.
    pub reset_resends: u32,
    /// How long a `POST /params` may wait for the flight controller's echoes; a call with a
    /// rejected value always takes this long. The HTTP server gives up on either after 3 s.
    pub param_set_timeout: Duration,
}

impl Default for BridgeConfig {
    /// System and component id 1 (the autopilot, which QGC requires), a quadrotor, a 3 s
    /// timeout, 1 Hz heartbeats, no origin, state at 10 Hz, home and landed state at 1 Hz, a
    /// 1 s wait for a listing's param defaults, a 3 s ground-station timeout, 5 Hz link
    /// heartbeats, a 1 s arm ack timeout, position targets flown at most 5 m/s, a 2 s wait
    /// for a diagnostics reply or a param's echo (a flight controller answers between ticks,
    /// within milliseconds), and a reset to defaults' unanswered sets sent again after 1 s, 3
    /// times.
    fn default() -> Self {
        Self {
            system_id: 1,
            component_id: 1,
            vehicle: VehicleKind::Copter,
            fc_timeout: Duration::from_secs(3),
            heartbeat_interval: Duration::from_secs(1),
            earth: None,
            state_interval: Duration::from_millis(100),
            slow_interval: Duration::from_secs(1),
            metadata_wait: DEFAULT_METADATA_WAIT,
            gcs_timeout: Duration::from_secs(3),
            link_heartbeat_interval: Duration::from_millis(200),
            arm_ack_timeout: Duration::from_secs(1),
            offboard_speed_mps: 5.0,
            throttle: ThrottleMode::default(),
            diagnostics_timeout: Duration::from_secs(2),
            reset_resend_after: DEFAULT_RESET_RESEND_AFTER,
            reset_resends: DEFAULT_RESET_RESENDS,
            param_set_timeout: Duration::from_secs(2),
        }
    }
}

/// [`BridgeConfig::metadata_wait`]'s default.
pub(crate) const DEFAULT_METADATA_WAIT: Duration = Duration::from_secs(1);

/// The flight controller's latest heartbeat.
#[derive(Debug, Clone, Copy)]
struct FcStatus {
    last_seen: Instant,
    armed: bool,
    mode: ControlMode,
    flight_mode: FlightModeReport,
    landed: Option<bool>,
    home: Home,
}

/// Presents a flight controller on the native link as a MAVLink autopilot. The message-by-message
/// mapping is in the crate README.
///
/// `Bridge` tracks whether the flight controller is alive (heard from within `fc_timeout`) and
/// whether the ground station is (any message within `gcs_timeout`), decides whether a MAVLink
/// message is for the flight controller (its system and component, or broadcast), and routes
/// each message to the service that handles it: [`ParamService`], [`ConnectService`],
/// [`MetadataService`], [`CommandService`], [`SetpointService`], [`StateService`], or
/// [`MissionService`]. A deliberate
/// act of the ground station ([`Takeover`]: a stick moved, an offboard setpoint, an arm, land, or
/// transition command) takes control back from a mission flying, before the act itself goes
/// on to its service. A `COMMAND_LONG` no service handles is acked
/// `UNSUPPORTED`, so the ground station moves on without retrying. Diagnostics requests come
/// from the HTTP server instead ([`request_diagnostics`](Self::request_diagnostics)), through
/// the [`DiagnosticsService`], as do param calls ([`request_params`](Self::request_params)),
/// through [`ParamCalls`], and autotune starts and stops
/// ([`request_autotune`](Self::request_autotune)), through [`AutotuneCalls`].
///
/// When the flight controller appears or comes back after a timeout, every service is told;
/// state is taken, and the heartbeat and state are sent, only while it is alive, so the ground
/// station sees link loss and never stale state. `Control::Heartbeat`s go to the flight
/// controller only while both are alive, so losing the ground station (or this bridge) lets
/// the flight controller's failsafe take over.
#[derive(Debug)]
pub(crate) struct Bridge {
    system_id: u8,
    component_id: u8,
    fc_timeout: Duration,
    fc: Option<FcStatus>,
    gcs_timeout: Duration,
    /// When the ground station was last heard from.
    gcs_last_seen: Option<Instant>,
    link_heartbeat: Interval,
    params: ParamService,
    connect: ConnectService,
    /// The param metadata QGC is pointed to, if served.
    metadata: Option<MetadataService>,
    commands: CommandService,
    setpoints: SetpointService,
    state: StateService,
    diagnostics: DiagnosticsService,
    autotune_calls: AutotuneCalls,
    param_calls: ParamCalls,
    param_save: ParamSaver,
    missions: MissionService,
    takeover: Takeover,
}

impl Bridge {
    pub(crate) fn new(config: BridgeConfig) -> Self {
        Self {
            system_id: config.system_id,
            component_id: config.component_id,
            fc_timeout: config.fc_timeout,
            fc: None,
            gcs_timeout: config.gcs_timeout,
            gcs_last_seen: None,
            link_heartbeat: Interval::new(config.link_heartbeat_interval),
            params: ParamService::new(config.reset_resend_after, config.reset_resends),
            connect: ConnectService::new(config.vehicle.mav_type(), config.heartbeat_interval),
            metadata: None,
            commands: CommandService::new(config.arm_ack_timeout, config.vehicle),
            setpoints: SetpointService::new(config.offboard_speed_mps, config.throttle),
            state: StateService::new(
                config.earth,
                config.vehicle,
                config.state_interval,
                config.slow_interval,
            ),
            diagnostics: DiagnosticsService::new(config.diagnostics_timeout),
            autotune_calls: AutotuneCalls::new(config.diagnostics_timeout),
            param_calls: ParamCalls::new(config.param_set_timeout),
            param_save: ParamSaver::default(),
            missions: MissionService::new(Box::new(MissionList::default())),
            takeover: Takeover::default(),
        }
    }

    /// Points QGC to `metadata` from now on, keeping it carrying the flight controller's
    /// defaults.
    pub(crate) fn set_metadata(&mut self, metadata: MetadataService) {
        self.metadata = Some(metadata);
    }

    /// Keeps the mission plan in `plan` from now on.
    pub(crate) fn set_missions(&mut self, plan: Box<dyn Missions>) {
        self.missions.set_plan(plan);
    }

    /// The header MAVLink goes out with: the flight controller's system and component. The
    /// sequence is the connection's to set.
    pub(crate) fn header(&self) -> MavHeader {
        MavHeader {
            system_id: self.system_id,
            component_id: self.component_id,
            sequence: 0,
        }
    }

    /// The flight controller's latest status, if it was heard from within `fc_timeout`.
    fn alive_fc(&self, now: Instant) -> Option<FcStatus> {
        self.fc
            .filter(|fc| heard_within(Some(fc.last_seen), now, self.fc_timeout))
    }

    /// Handles one message from the flight controller, received at `now`.
    pub(crate) fn on_downlink(&mut self, msg: &Downlink, now: Instant, out: &mut Outbox) {
        let alive = self.alive_fc(now);
        match msg {
            Downlink::Heartbeat {
                armed,
                mode,
                flight_mode,
                landed,
                home,
                ..
            } => {
                if alive.is_none() {
                    self.params.fc_appeared(now, out);
                    self.param_calls.fc_appeared(out);
                    self.param_save.fc_appeared();
                    self.connect.fc_appeared(now, out);
                    self.state.fc_appeared(now, out);
                    if let Some(metadata) = &mut self.metadata {
                        metadata.fc_appeared(now);
                    }
                }
                self.fc = Some(FcStatus {
                    last_seen: now,
                    armed: *armed,
                    mode: *mode,
                    flight_mode: *flight_mode,
                    landed: *landed,
                    home: *home,
                });
                self.state.on_flight_mode(flight_mode.mode);
                self.commands
                    .on_fc_heartbeat(*armed, *mode, *flight_mode, out);
            }
            Downlink::Param(param) => {
                self.param_calls.on_param(param, out);
                // Sampled before the param: the last echo of a reset ends it, and restarts the
                // save's wait as each echo before it did.
                let resetting = self.params.resetting();
                let listed = self.params.on_param(param, now, out);
                if resetting {
                    self.param_save.on_set(now);
                }
                if let (Some(defaults), Some(metadata)) = (listed, &mut self.metadata) {
                    metadata.on_listing(defaults, out);
                }
            }
            Downlink::State(state) => {
                if let Some(fc) = alive {
                    self.state
                        .on_state(state, fc.armed, fc.mode, fc.landed, fc.home);
                }
            }
            Downlink::Output(output) if alive.is_some() => {
                self.state.on_output(output);
            }
            Downlink::Status(text) => {
                out.to_gcs
                    .push(MavMessage::STATUSTEXT(encode::statustext(text.as_str())));
            }
            Downlink::Diagnostics(reply) => {
                if let Some(answer) = self.diagnostics.on_reply(reply, out) {
                    self.param_save.on_answer(answer, now, out);
                }
            }
            Downlink::Autotune(report) => {
                self.commands.on_autotune(report.progress, out);
                self.autotune_calls.on_report(report.progress, out);
                out.to_gcs
                    .extend(autotune::statustext(report).map(MavMessage::STATUSTEXT));
            }
            _ => {}
        }
    }

    /// Handles one MAVLink message from the ground station, sent by `header`'s system and
    /// component and received at `now`. Any message shows the ground station is alive; only one
    /// addressed to the flight controller reaches a service.
    pub(crate) fn on_mavlink(
        &mut self,
        header: &MavHeader,
        msg: &MavMessage,
        now: Instant,
        out: &mut Outbox,
    ) {
        if !self.gcs_alive(now) {
            self.link_heartbeat.start(now);
        }
        self.gcs_last_seen = Some(now);
        if !target(msg).is_some_and(|(system, component)| self.addressed(system, component)) {
            return;
        }
        // Watched on every message, mission or not: a stick's speed needs the samples before.
        if self.takeover.takes_over(msg, now) {
            self.missions.take_over(out);
        }
        match msg {
            MavMessage::PARAM_REQUEST_LIST(_) => self.params.on_request_list(out),
            MavMessage::PARAM_REQUEST_READ(data) => self.params.on_request_read(data, out),
            MavMessage::PARAM_SET(data) => {
                if self.params.on_set(data, out) {
                    self.param_save.on_set(now);
                }
            }
            MavMessage::MISSION_COUNT(data) => self.missions.on_count(header, data, now, out),
            MavMessage::MISSION_ITEM_INT(data) => self.missions.on_item(header, data, now, out),
            MavMessage::MISSION_REQUEST_LIST(data) => {
                self.missions.on_request_list(header, data, out);
            }
            MavMessage::MISSION_REQUEST_INT(data) => self.missions.on_request(header, data, out),
            MavMessage::MISSION_ACK(data) => self.missions.on_ack(data),
            MavMessage::MISSION_CLEAR_ALL(data) => self.missions.on_clear_all(header, data, out),
            MavMessage::MANUAL_CONTROL(data) => self.setpoints.on_manual_control(data, out),
            MavMessage::SET_POSITION_TARGET_LOCAL_NED(data) => {
                self.setpoints.on_position_target(data, out);
            }
            MavMessage::SET_ATTITUDE_TARGET(data) => self.setpoints.on_attitude_target(data, out),
            MavMessage::COMMAND_LONG(data) => {
                let fc = self.alive_fc(now).map(|fc| FcView {
                    armed: fc.armed,
                    mode: fc.mode,
                    flight_mode: fc.flight_mode,
                    position_m: self.state.position_m(),
                });
                let handled = self.connect.on_command_long(header, data, out)
                    || self
                        .metadata
                        .as_ref()
                        .is_some_and(|m| m.on_command_long(header, data, now, out))
                    || self.reset_params(header, data, fc.map(|fc| fc.armed), now, out)
                    || self.commands.on_command_long(header, data, fc, now, out)
                    || self
                        .missions
                        .on_command_long(header, data, fc.map(|fc| fc.armed), out);
                if !handled {
                    let ack = encode::command_ack(
                        header,
                        data.command,
                        MavResult::MAV_RESULT_UNSUPPORTED,
                    );
                    out.to_gcs.push(MavMessage::COMMAND_ACK(ack));
                }
            }
            _ => {}
        }
    }

    /// Sends what is due at `now`: while the flight controller is alive, the heartbeat and state,
    /// and while the ground station is too, the link heartbeat; and fails an arm request, or a
    /// diagnostics request, the flight controller never answered, asks again for a mission item
    /// a ground station's upload didn't send, moves a reset to defaults along (sending again its
    /// unanswered sets, stopping it on arming), sends and times out an HTTP client's param
    /// writes, and saves the params a ground station changed ([`ParamSaver`]).
    pub(crate) fn poll(&mut self, now: Instant, out: &mut Outbox) {
        self.commands.poll(now, out);
        self.autotune_calls.poll(now, out);
        if let Some(answer) = self.diagnostics.poll(now, out) {
            self.param_save.on_answer(answer, now, out);
        }
        self.missions.poll(now, out);
        self.param_calls.poll(now, out);
        let fc_armed = self.alive_fc(now).map(|fc| fc.armed);
        if self.params.poll(now, fc_armed, out) {
            self.param_save.on_set(now);
        }
        self.param_save
            .poll(now, fc_armed, &mut self.diagnostics, out);
        let Some(fc) = self.alive_fc(now) else {
            return;
        };
        self.connect.poll(now, fc.armed, fc.mode, out);
        self.state.poll(now, out);
        // `&&` short-circuits: the timer only advances while the ground station is alive, and
        // restarts when it comes back.
        if self.gcs_alive(now) && self.link_heartbeat.due(now) {
            out.to_fc.push(Uplink::Control(Control::Heartbeat));
        }
    }

    /// Resets every param to its default on the ground station's request, and saves them as it
    /// does a ground station's sets ([`ParamService::on_command_long`]), the save waiting while
    /// the sets' echoes come in. Returns whether the command was a reset.
    fn reset_params(
        &mut self,
        header: &MavHeader,
        data: &COMMAND_LONG_DATA,
        armed: Option<bool>,
        now: Instant,
        out: &mut Outbox,
    ) -> bool {
        let Some(sets) = self.params.on_command_long(header, data, armed, now, out) else {
            return false;
        };
        if sets > 0 {
            self.param_save.on_set(now);
        }
        true
    }

    /// Answers a param call from an HTTP client at `now`, or starts it and returns `None`: its
    /// answer comes in [`Outbox::params`] on a later call. What it sets isn't saved: the
    /// autosave follows only a ground station's writes.
    pub(crate) fn request_params(&mut self, call: ParamCall, now: Instant) -> Option<ParamAnswer> {
        let Some(fc) = self.alive_fc(now) else {
            return Some(Err(ParamCallError::NoFlightController));
        };
        match call {
            ParamCall::List => Some(Ok(ParamReply::Listing(self.params.listing()))),
            ParamCall::Set(call) => self.param_calls.start(call, fc.armed, now).err().map(Err),
        }
    }

    /// Sends a diagnostics request from an HTTP client at `now`; its answer comes in
    /// [`Outbox::diagnostics`] on a later call. Refused with no flight controller alive or a
    /// request already in flight.
    pub(crate) fn request_diagnostics(
        &mut self,
        request: DiagnosticsRequest,
        now: Instant,
        out: &mut Outbox,
    ) -> Result<(), DiagnosticsError> {
        let fc_alive = self.alive_fc(now).is_some();
        self.diagnostics
            .request(request, Origin::Http, fc_alive, now, out)
    }

    /// Sends an autotune start or stop from an HTTP client at `now`; its answer comes in
    /// [`Outbox::autotune`] on a later call. Refused with no flight controller alive or a
    /// request already in flight.
    pub(crate) fn request_autotune(
        &mut self,
        request: AutotuneRequest,
        now: Instant,
        out: &mut Outbox,
    ) -> Result<(), AutotuneCallError> {
        let fc_alive = self.alive_fc(now).is_some();
        self.autotune_calls.request(request, fc_alive, now, out)
    }

    /// Whether the ground station was heard from within `gcs_timeout` of `now`.
    pub(crate) fn gcs_alive(&self, now: Instant) -> bool {
        heard_within(self.gcs_last_seen, now, self.gcs_timeout)
    }

    /// `target_system` / `target_component` select the flight controller (0 is broadcast).
    fn addressed(&self, target_system: u8, target_component: u8) -> bool {
        (target_system == 0 || target_system == self.system_id)
            && (target_component == 0 || target_component == self.component_id)
    }
}

/// Whether a peer last heard at `last_seen` (`None`: never) counts as alive at `now`.
fn heard_within(last_seen: Option<Instant>, now: Instant, timeout: Duration) -> bool {
    last_seen.is_some_and(|seen| now.saturating_duration_since(seen) < timeout)
}

/// The system and component a message the bridge routes is addressed to; `None` for every
/// other message, so a newly routed message type is ignored until it is listed here.
fn target(msg: &MavMessage) -> Option<(u8, u8)> {
    match msg {
        MavMessage::PARAM_REQUEST_LIST(d) => Some((d.target_system, d.target_component)),
        MavMessage::PARAM_REQUEST_READ(d) => Some((d.target_system, d.target_component)),
        MavMessage::PARAM_SET(d) => Some((d.target_system, d.target_component)),
        MavMessage::MISSION_COUNT(d) => Some((d.target_system, d.target_component)),
        MavMessage::MISSION_ITEM_INT(d) => Some((d.target_system, d.target_component)),
        MavMessage::MISSION_REQUEST_LIST(d) => Some((d.target_system, d.target_component)),
        MavMessage::MISSION_REQUEST_INT(d) => Some((d.target_system, d.target_component)),
        MavMessage::MISSION_ACK(d) => Some((d.target_system, d.target_component)),
        MavMessage::MISSION_CLEAR_ALL(d) => Some((d.target_system, d.target_component)),
        MavMessage::COMMAND_LONG(d) => Some((d.target_system, d.target_component)),
        // `MANUAL_CONTROL` names only the system.
        MavMessage::MANUAL_CONTROL(d) => Some((d.target, 0)),
        MavMessage::SET_POSITION_TARGET_LOCAL_NED(d) => Some((d.target_system, d.target_component)),
        MavMessage::SET_ATTITUDE_TARGET(d) => Some((d.target_system, d.target_component)),
        _ => None,
    }
}
