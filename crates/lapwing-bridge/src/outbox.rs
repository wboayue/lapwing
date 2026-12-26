//! What the bridge's services queue to send: see [`Outbox`].

use lapwing_link::Uplink;
use mavlink::common::MavMessage;

use crate::autotune_calls::AutotuneAnswer;
use crate::diagnostics::DiagnosticsAnswer;
use crate::metadata::MetadataFiles;
use crate::param_calls::ParamAnswer;

/// What to send after handling a message: uplinks to the flight controller, MAVLink to the
/// ground station, stamped with the flight controller's ids, answers to the diagnostics
/// request, the param call, and the autotune request an HTTP client is waiting on, and param
/// metadata for the HTTP server to serve from now on. The caller drains each after each call.
#[derive(Debug, Default)]
pub(crate) struct Outbox {
    pub(crate) to_fc: Vec<Uplink>,
    pub(crate) to_gcs: Vec<MavMessage>,
    pub(crate) diagnostics: Vec<DiagnosticsAnswer>,
    pub(crate) params: Vec<ParamAnswer>,
    pub(crate) autotune: Vec<AutotuneAnswer>,
    pub(crate) metadata: Vec<MetadataFiles>,
}
