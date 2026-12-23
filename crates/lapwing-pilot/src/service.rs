//! What the pilot hosts on the flight controller's link: see [`Service`].

use std::time::Instant;

use lapwing_bridge::Pump;
use lapwing_link::{Downlink, Uplink};

/// One job the pilot does on the flight controller's link: the ground-station bridge, the
/// mission service, and the arm service; planners later. The [`Hub`](crate::Hub) hands each service every message the
/// flight controller sends and steps it once a pass, on the hub's thread: a service does its own
/// I/O without blocking, and a slow job (vision) runs on its own thread behind a channel its
/// service polls.
///
/// A service may queue any uplink; the hub sends its control (heartbeats, commands, arm,
/// regime) only while it is the active source: the first service that
/// [claims control](Self::claims_control), else the default the host
/// [set](crate::Hub::set_active).
///
/// # Examples
///
/// ```
/// use std::time::Instant;
///
/// use lapwing_link::{Control, Downlink, Uplink};
/// use lapwing_pilot::{Service, ServiceActivity};
///
/// /// Heartbeats the flight controller every pass.
/// struct Keepalive;
///
/// impl Service for Keepalive {
///     fn name(&self) -> &'static str {
///         "keepalive"
///     }
///     fn on_downlink(&mut self, _msg: &Downlink, _now: Instant) {}
///     fn step(&mut self, _now: Instant, to_fc: &mut Vec<Uplink>) -> ServiceActivity {
///         to_fc.push(Uplink::Control(Control::Heartbeat));
///         ServiceActivity::default()
///     }
///     fn alive(&self, _now: Instant) -> bool {
///         true
///     }
/// }
/// ```
pub trait Service {
    /// The service's name, unique in the pilot: what `GET /status` and the source events show,
    /// and what [`Hub::set_active`](crate::Hub::set_active) takes.
    fn name(&self) -> &'static str;

    /// Handles one message from the flight controller, received at `now`.
    fn on_downlink(&mut self, msg: &Downlink, now: Instant);

    /// One pass at `now`: serves the service's own peers and appends what it has for the flight
    /// controller to `to_fc`.
    fn step(&mut self, now: Instant, to_fc: &mut Vec<Uplink>) -> ServiceActivity;

    /// Whether whatever drives the service (a ground station, a mission) is alive at `now`.
    fn alive(&self, now: Instant) -> bool;

    /// Whether the service takes control from the hub's default source: a mission while it
    /// flies. The hub asks before sending each service's uplinks in a pass, so a claim dropped
    /// while another service stepped (the ground station taking over) hands control back in
    /// that same pass. None by default.
    fn claims_control(&self) -> bool {
        false
    }

    /// Called when the service stops being the active source: another service claimed control,
    /// or the service's own claim dropped. A service that sends control only while it holds it
    /// (an arm held) stops here, so nothing it queues later reaches the flight controller on a
    /// later claim. Nothing by default.
    fn control_lost(&mut self) {}
}

/// What one [`Service::step`] did.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct ServiceActivity {
    /// Messages received from the service's own peers.
    pub received: usize,
    /// Messages from its peers that didn't parse: skipped.
    pub dropped: usize,
    /// Receive or send failures with its peers.
    pub failures: usize,
}

/// The ground-station bridge as the service named `"gcs"`: alive while the ground station is
/// heard from.
impl Service for Pump {
    fn name(&self) -> &'static str {
        GCS
    }

    fn on_downlink(&mut self, msg: &Downlink, now: Instant) {
        Pump::on_downlink(self, msg, now);
    }

    fn step(&mut self, now: Instant, to_fc: &mut Vec<Uplink>) -> ServiceActivity {
        let done = Pump::step(self, now, to_fc);
        ServiceActivity {
            received: done.mavlink,
            dropped: done.dropped,
            failures: done.failures,
        }
    }

    fn alive(&self, now: Instant) -> bool {
        self.gcs_connected(now)
    }
}

/// The ground-station bridge's service name.
pub const GCS: &str = "gcs";
