//! The flight controller's link, shared by the pilot's services: see [`Hub`].

use std::fmt::Display;
use std::time::Instant;

use lapwing_bridge::ErrorReport;
use lapwing_link::flight_log::LogWriter;
use lapwing_link::lapwing::Vec3;
use lapwing_link::lapwing::nalgebra::UnitQuaternion;
use lapwing_link::{
    Downlink, LinkError, LinkRx, LinkTx, MAX_FRAME_LEN, RecvMessage, SendMessage, Uplink,
};
use lapwing_mavlink::FlatEarth;
use log::debug;
use thiserror::Error;

use crate::events::Event;
use crate::fc::{DEFAULT_FC_TIMEOUT, FcHeartbeat, FcTracker};
use crate::service::Service;
use crate::status::{Attitude, Position, ServiceStatus, Status};

#[cfg(test)]
mod tests;

/// Link frames read per pass, so a flood from the flight controller can't starve the services.
const MAX_READS_PER_PASS: usize = 64;

/// Where a flight log goes: a buffered file in the binary, a buffer in tests.
pub type FlightLog = LogWriter<Box<dyn std::io::Write>>;

/// What one [`Hub::step`] did.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Activity {
    /// Link messages received and handed to every service.
    pub downlinks: usize,
    /// Messages the services received from their own peers (the ground station's MAVLink).
    pub received: usize,
    /// Link frames that didn't decode, and service messages that didn't parse: skipped.
    pub dropped: usize,
    /// Link, flight log, and service failures.
    pub failures: usize,
}

impl Activity {
    /// Something arrived from the link or a service's peer.
    pub fn received(&self) -> bool {
        self.downlinks + self.received > 0
    }
}

/// [`Hub::set_active`] named no service the hub hosts.
#[derive(Debug, Clone, PartialEq, Eq, Error)]
#[error("no service named {0:?}")]
pub struct UnknownService(pub String);

/// Owns the flight controller's link and shares it among [`Service`]s, one of which, the
/// *active source*, commands the vehicle. Each [`step`](Self::step):
///
/// 1. reads up to 64 link frames: a frame that doesn't decode is skipped, a
///    transport error ends the reads for this pass. Each message is appended to the flight log
///    ([`with_log`](Self::with_log)) and handed to every service; a heartbeat also updates
///    what the hub knows of the flight controller ([`status`](Self::status));
/// 2. steps every service, in the order added, collecting its uplinks;
/// 3. sends each uplink the active source may: `Uplink::Control` (the link heartbeat, commands,
///    arm, regime) only from the active source (the first service that
///    [claims control](Service::claims_control), asked after each service steps, else the
///    [default](Self::set_active)), whose heartbeats keep the flight controller's
///    link fresh; params, autotune, and diagnostics from any service. With no active source,
///    no control reaches the flight controller and its link failsafe flies. A service that
///    stops being the active source is told ([`Service::control_lost`]);
/// 4. flushes the flight log after a pass that received link messages, so stopping loses at
///    most one pass.
///
/// Failures are logged at most once a second per kind, counting the ones skipped. What changed
/// (the flight controller connected or lost, armed, mode, landed, link failsafe, the active
/// source) waits in [`take_events`](Self::take_events).
///
/// # Examples
///
/// ```
/// use std::time::Instant;
///
/// use lapwing_link::loopback::Loopback;
/// use lapwing_pilot::Hub;
///
/// let loopback = Loopback::<8>::new();
/// let (pilot_end, _fc) = loopback.split();
/// let (rx, tx) = pilot_end.into_halves();
/// let mut hub = Hub::new(rx, tx);
/// let activity = hub.step(Instant::now());
/// assert!(!activity.received());
/// assert!(hub.status(Instant::now()).fc.is_none());
/// ```
pub struct Hub<R, T> {
    link_rx: R,
    link_tx: T,
    buf: [u8; MAX_FRAME_LEN],
    services: Vec<Box<dyn Service>>,
    /// Index in `services` of the source when none claims control.
    default_source: Option<usize>,
    /// Index in `services` of the active source.
    active: Option<usize>,
    fc: FcTracker,
    /// The flight controller's latest position, local north, east, up.
    position_m: Option<Vec3>,
    /// The vehicle's attitude from the flight controller's latest state.
    attitude: Option<UnitQuaternion<f32>>,
    /// Where the local frame sits on the earth, for [`Status`]'s position.
    earth: Option<FlatEarth>,
    events: Vec<Event>,
    /// Uplinks collected from one service in a pass; kept to reuse its allocation.
    uplinks: Vec<Uplink>,
    log: Option<FlightLog>,
    link_errors: ErrorReport,
    log_errors: ErrorReport,
}

impl<R, T> Hub<R, T>
where
    R: LinkRx<Error: Display>,
    T: LinkTx<Error: Display>,
{
    /// A hub on the link halves, with no services and no active source, counting the flight
    /// controller gone [`DEFAULT_FC_TIMEOUT`] after its last heartbeat.
    pub fn new(link_rx: R, link_tx: T) -> Self {
        Self {
            link_rx,
            link_tx,
            buf: [0; MAX_FRAME_LEN],
            services: Vec::new(),
            default_source: None,
            active: None,
            fc: FcTracker::new(DEFAULT_FC_TIMEOUT),
            position_m: None,
            attitude: None,
            earth: None,
            events: Vec::new(),
            uplinks: Vec::new(),
            log: None,
            link_errors: ErrorReport::default(),
            log_errors: ErrorReport::default(),
        }
    }

    /// The same hub, also appending each link message it receives to `log`.
    pub fn with_log(self, log: FlightLog) -> Self {
        Self {
            log: Some(log),
            ..self
        }
    }

    /// The same hub, reporting its [`status`](Self::status)'s position on the earth through
    /// `earth` as well as in the local frame.
    pub fn with_earth(self, earth: FlatEarth) -> Self {
        Self {
            earth: Some(earth),
            ..self
        }
    }

    /// Adds `service`, stepped after those already added.
    pub fn add_service(&mut self, service: Box<dyn Service>) {
        self.services.push(service);
    }

    /// Makes the service named `name` the default source: the active source whenever no service
    /// [claims control](Service::claims_control). Records an [`Event::Source`] if that changes
    /// the active source.
    ///
    /// # Errors
    ///
    /// [`UnknownService`] if no service has that name; the default source stays.
    pub fn set_active(&mut self, name: &str) -> Result<(), UnknownService> {
        let index = self
            .services
            .iter()
            .position(|s| s.name() == name)
            .ok_or_else(|| UnknownService(name.to_owned()))?;
        self.default_source = Some(index);
        self.update_active();
        Ok(())
    }

    /// One pass at `now`; see [`Hub`].
    pub fn step(&mut self, now: Instant) -> Activity {
        let mut activity = Activity::default();
        self.read_link(now, &mut activity);
        self.fc.poll(now, &mut self.events);
        for index in 0..self.services.len() {
            let service = &mut self.services[index];
            let done = service.step(now, &mut self.uplinks);
            activity.received += done.received;
            activity.dropped += done.dropped;
            activity.failures += done.failures;
            self.update_active();
            let service = &self.services[index];
            let from_active = self.active == Some(index);
            for uplink in self.uplinks.drain(..) {
                if !may_send(&uplink, from_active) {
                    debug!(
                        "dropped {uplink:?} from {}: not the active source",
                        service.name()
                    );
                    continue;
                }
                if let Err(e) = self.link_tx.send_message(&uplink, &mut self.buf) {
                    activity.failures += 1;
                    self.link_errors
                        .report(now, format_args!("link send failed: {e}"));
                }
            }
        }
        if activity.downlinks > 0
            && let Some(log) = &mut self.log
            && let Err(e) = log.flush()
        {
            activity.failures += 1;
            self.log_errors
                .report(now, format_args!("flight log flush failed: {e}"));
        }
        activity
    }

    /// Records `event`, from the host, among the hub's own.
    pub fn record(&mut self, event: Event) {
        self.events.push(event);
    }

    /// What changed since the last call, oldest first.
    pub fn take_events(&mut self) -> std::vec::Drain<'_, Event> {
        self.events.drain(..)
    }

    /// The flight controller and the vehicle's position and attitude (while connected) and the services, as
    /// of the last [`step`](Self::step); each service's liveness as of `now`. The mission is the
    /// host's to fill in.
    pub fn status(&self, now: Instant) -> Status {
        let fc = self.fc.heartbeat();
        Status {
            fc,
            position: fc
                .and(self.position_m)
                .and_then(|p| Position::new(p, self.earth.as_ref())),
            attitude: fc.and(self.attitude).and_then(|q| Attitude::new(&q)),
            active_source: self.active.map(|i| self.services[i].name()),
            services: self
                .services
                .iter()
                .map(|s| ServiceStatus {
                    name: s.name(),
                    alive: s.alive(now),
                })
                .collect(),
            mission: None,
        }
    }

    /// Makes the first service claiming control the active source, else the default, recording
    /// an [`Event::Source`] when that changes it and telling the service that stopped being
    /// active ([`Service::control_lost`]).
    fn update_active(&mut self) {
        let active = self
            .services
            .iter()
            .position(|s| s.claims_control())
            .or(self.default_source);
        if active == self.active {
            return;
        }
        if let Some(index) = active {
            self.events.push(Event::Source {
                from: self.active.map(|i| self.services[i].name()),
                to: self.services[index].name(),
            });
        }
        if let Some(previous) = self.active {
            self.services[previous].control_lost();
        }
        self.active = active;
    }

    /// Flushes the flight log, for a clean stop. Sends nothing: the flight controller hears no
    /// more heartbeats and its link failsafe takes over.
    ///
    /// # Errors
    ///
    /// The flight log's flush failed.
    pub fn close(&mut self) -> std::io::Result<()> {
        self.log.as_mut().map_or(Ok(()), LogWriter::flush)
    }

    fn read_link(&mut self, now: Instant, activity: &mut Activity) {
        for _ in 0..MAX_READS_PER_PASS {
            match self.link_rx.recv_message::<Downlink>(&mut self.buf) {
                Ok(Some(msg)) => {
                    activity.downlinks += 1;
                    self.on_downlink(&msg, now, activity);
                }
                Ok(None) => break,
                Err(LinkError::Decode(e)) => {
                    activity.dropped += 1;
                    debug!("dropped link frame: {e}");
                }
                Err(e) => {
                    activity.failures += 1;
                    self.link_errors
                        .report(now, format_args!("link receive failed: {e}"));
                    break;
                }
            }
        }
    }

    /// Logs `msg`, tracks the flight controller from it, and hands it to every service.
    fn on_downlink(&mut self, msg: &Downlink, now: Instant, activity: &mut Activity) {
        if let Some(log) = &mut self.log
            && let Err(e) = log.write(msg)
        {
            activity.failures += 1;
            self.log_errors
                .report(now, format_args!("flight log write failed: {e}"));
        }
        if let Some(heartbeat) = FcHeartbeat::from_downlink(msg) {
            self.fc.on_heartbeat(heartbeat, now, &mut self.events);
        }
        if let Downlink::State(state) = msg {
            self.position_m = Some(state.position_m);
            self.attitude = Some(state.attitude);
        }
        for service in &mut self.services {
            service.on_downlink(msg, now);
        }
    }
}

/// Whether `uplink` from a service goes to the flight controller: control (heartbeat, command,
/// arm, regime) only from the active source, so exactly one source flies the vehicle and only
/// its liveness keeps the link fresh; params, autotune, and diagnostics from any.
fn may_send(uplink: &Uplink, from_active: bool) -> bool {
    from_active || !matches!(uplink, Uplink::Control(_))
}
