//! What the bridge's services queue to send: see [`Outbox`].

use mavlink::common::MavMessage;
use lapwing_link::Uplink;

use crate::diagnostics::DiagnosticsAnswer;

/// What to send after handling a message: uplinks to the flight controller, MAVLink to the
/// ground station, stamped with the flight controller's ids, and answers to the diagnostics
/// request an HTTP client is waiting on. The caller drains each after each call.
#[derive(Debug, Default)]
pub(crate) struct Outbox {
    pub(crate) to_fc: Vec<Uplink>,
    pub(crate) to_gcs: Vec<MavMessage>,
    pub(crate) diagnostics: Vec<DiagnosticsAnswer>,
}
