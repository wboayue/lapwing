//! The ground-station half of the bridge's I/O: see [`Pump`].

use std::fmt;
use std::io::ErrorKind;
use std::sync::mpsc::Receiver;
use std::time::{Duration, Instant};

use lapwing_link::autotune::AutotuneRequest;
use lapwing_link::diagnostics::DiagnosticsRequest;
use lapwing_link::{Downlink, Uplink};
use log::{debug, warn};
use mavlink::common::MavMessage;
use mavlink::error::MessageReadError;
use mavlink::{MavConnection, MavHeader};

use crate::autotune_calls::{AutotuneAnswer, AutotuneCall};
use crate::bridge::{Bridge, BridgeConfig};
use crate::call::CallPort;
use crate::diagnostics::{DiagnosticsAnswer, DiagnosticsCall};
use crate::http::ServedFiles;
use crate::metadata::MetadataService;
use crate::outbox::Outbox;
use crate::param_calls::{ParamAnswer, ParamCall, QueuedParamCall};

#[cfg(test)]
mod tests;

/// MAVLink messages read per pass, so the ground station can't starve the flight controller's
/// link.
const MAX_READS_PER_PASS: usize = 64;
/// Shortest interval between reports of a repeating failure.
const ERROR_REPORT_INTERVAL: Duration = Duration::from_secs(1);

/// The ground station connection, as `mavlink::connect` returns it. `Send + Sync` though the
/// pump is single-threaded: an event-driven wait (TODO(#824)) would read it from its own thread.
pub type GcsConnection = Box<dyn MavConnection<MavMessage> + Send + Sync>;

/// What one [`Pump::step`] did.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Activity {
    /// MAVLink messages received and handled.
    pub mavlink: usize,
    /// MAVLink messages that didn't parse (another dialect, a bad CRC): skipped.
    pub dropped: usize,
    /// Receive or send failures on the ground station connection.
    pub failures: usize,
}

/// Serves a ground station for a flight controller whose link the host owns, translating
/// between the two (the message mapping is in the crate README). The host hands it each message
/// the flight controller sends ([`on_downlink`](Self::on_downlink)) and, once per pass,
/// [`step`](Self::step)s it, which:
///
/// 1. reads up to 64 MAVLink messages: `WouldBlock` ends them, a message
///    that doesn't parse is skipped, another error ends them;
/// 2. takes the diagnostics requests, param calls, and autotune requests waiting from the HTTP
///    server: each goes to the bridge, or is answered at once, with why when it can't;
/// 3. polls the bridge for what is due;
/// 4. sends the MAVLink queued, as the flight controller (its MAVLink system and component), a
///    failed send dropped; answers the HTTP calls waiting; and hands the host the
///    uplinks queued for the flight controller.
///
/// Failures are logged at most once a second, counting the ones skipped.
///
/// # Examples
///
/// ```
/// use std::time::Instant;
///
/// use lapwing_bridge::{BridgeConfig, Pump};
/// use lapwing_mavlink::testing::MockConnection;
///
/// let mut pump = Pump::new(Box::new(MockConnection::default()), BridgeConfig::default());
/// let mut to_fc = Vec::new();
/// let activity = pump.step(Instant::now(), &mut to_fc);
/// assert_eq!(activity.mavlink, 0);
/// assert!(to_fc.is_empty(), "nothing to say to a flight controller never heard from");
/// ```
pub struct Pump {
    gcs: GcsConnection,
    header: MavHeader,
    bridge: Bridge,
    out: Outbox,
    gcs_errors: ErrorReport,
    diagnostics: Option<CallPort<DiagnosticsRequest, DiagnosticsAnswer>>,
    params: Option<CallPort<ParamCall, ParamAnswer>>,
    autotune: Option<CallPort<AutotuneRequest, AutotuneAnswer>>,
    /// Where the param metadata is served from, when the bridge serves it.
    metadata: Option<ServedFiles>,
}

impl Pump {
    /// A pump serving `gcs` through a bridge configured by `config`.
    pub fn new(gcs: GcsConnection, config: BridgeConfig) -> Self {
        let bridge = Bridge::new(config);
        Self {
            gcs,
            header: bridge.header(),
            bridge,
            out: Outbox::default(),
            gcs_errors: ErrorReport::default(),
            diagnostics: None,
            params: None,
            autotune: None,
            metadata: None,
        }
    }

    /// The same pump, also taking diagnostics requests from `calls` (the HTTP server's
    /// [`DiagnosticsClient`](crate::diagnostics::DiagnosticsClient)).
    pub(crate) fn with_diagnostics(self, calls: Receiver<DiagnosticsCall>) -> Self {
        Self {
            diagnostics: Some(CallPort::new(calls)),
            ..self
        }
    }

    /// The same pump, also taking param calls from `calls` (the HTTP server's
    /// [`ParamClient`](crate::param_calls::ParamClient)).
    pub(crate) fn with_params(self, calls: Receiver<QueuedParamCall>) -> Self {
        Self {
            params: Some(CallPort::new(calls)),
            ..self
        }
    }

    /// The same pump, also taking autotune starts and stops from `calls` (the HTTP server's
    /// [`AutotuneClient`](crate::autotune_calls::AutotuneClient)).
    pub(crate) fn with_autotune(self, calls: Receiver<AutotuneCall>) -> Self {
        Self {
            autotune: Some(CallPort::new(calls)),
            ..self
        }
    }

    /// The same pump, pointing QGC to `metadata`'s param metadata, which `served` serves (the
    /// HTTP server's files): each time a listing brings other defaults, the new files go there.
    pub(crate) fn with_metadata(mut self, metadata: MetadataService, served: ServedFiles) -> Self {
        self.bridge.set_metadata(metadata);
        self.metadata = Some(served);
        self
    }

    /// The same pump, keeping the mission plan a ground station uploads in `plan` instead of the
    /// [`MissionList`](crate::MissionList) it starts with.
    pub fn with_missions(mut self, plan: Box<dyn crate::Missions>) -> Self {
        self.bridge.set_missions(plan);
        self
    }

    /// Handles one message from the flight controller, received at `now`; what it leads to goes
    /// out on the next [`step`](Self::step).
    pub fn on_downlink(&mut self, msg: &Downlink, now: Instant) {
        self.bridge.on_downlink(msg, now, &mut self.out);
    }

    /// One pass at `now`; see [`Pump`]. Appends the uplinks for the flight controller to
    /// `to_fc`, among them `Control::Heartbeat` at 5 Hz while the ground station and the flight
    /// controller are both alive.
    pub fn step(&mut self, now: Instant, to_fc: &mut Vec<Uplink>) -> Activity {
        let mut activity = Activity::default();
        self.read_gcs(now, &mut activity);
        self.take_calls(now);
        self.bridge.poll(now, &mut self.out);
        self.flush(now, &mut activity);
        to_fc.append(&mut self.out.to_fc);
        activity
    }

    /// Whether the ground station was heard from within the bridge's ground-station timeout.
    pub fn gcs_connected(&self, now: Instant) -> bool {
        self.bridge.gcs_alive(now)
    }

    fn read_gcs(&mut self, now: Instant, activity: &mut Activity) {
        for _ in 0..MAX_READS_PER_PASS {
            match self.gcs.try_recv() {
                Ok((sender, msg)) => {
                    activity.mavlink += 1;
                    self.bridge.on_mavlink(&sender, &msg, now, &mut self.out);
                }
                Err(MessageReadError::Io(e)) if e.kind() == ErrorKind::WouldBlock => break,
                Err(MessageReadError::Parse(e)) => {
                    activity.dropped += 1;
                    debug!("dropped MAVLink message: {e}");
                }
                Err(e) => {
                    activity.failures += 1;
                    self.gcs_errors
                        .report(now, format_args!("ground station receive failed: {e}"));
                    break;
                }
            }
        }
    }

    /// Starts the calls waiting from the HTTP server, once the last pass's answers are out.
    fn take_calls(&mut self, now: Instant) {
        self.answer_calls();
        if let Some(port) = &mut self.diagnostics {
            port.take(|request| {
                let started = self.bridge.request_diagnostics(request, now, &mut self.out);
                started.err().map(Err)
            });
        }
        if let Some(port) = &mut self.params {
            port.take(|call| self.bridge.request_params(call, now));
        }
        if let Some(port) = &mut self.autotune {
            port.take(|request| {
                let started = self.bridge.request_autotune(request, now, &mut self.out);
                started.err().map(Err)
            });
        }
    }

    /// Sends the HTTP server the answers that came.
    fn answer_calls(&mut self) {
        for answer in self.out.diagnostics.drain(..) {
            if let Some(port) = &mut self.diagnostics {
                port.answer(answer);
            }
        }
        for answer in self.out.params.drain(..) {
            if let Some(port) = &mut self.params {
                port.answer(answer);
            }
        }
        for answer in self.out.autotune.drain(..) {
            if let Some(port) = &mut self.autotune {
                port.answer(answer);
            }
        }
    }

    fn flush(&mut self, now: Instant, activity: &mut Activity) {
        self.answer_calls();
        for files in self.out.metadata.drain(..) {
            if let Some(served) = &self.metadata {
                served.publish(files.served());
            }
        }
        for msg in self.out.to_gcs.drain(..) {
            if let Err(e) = self.gcs.send(&self.header, &msg) {
                activity.failures += 1;
                self.gcs_errors
                    .report(now, format_args!("ground station send failed: {e}"));
            }
        }
    }
}

/// Logs a failure at most once a second, counting the ones it
/// skips, so a dead peer doesn't flood the log.
///
/// # Examples
///
/// ```
/// use std::time::Instant;
///
/// use lapwing_bridge::ErrorReport;
///
/// let mut sends = ErrorReport::default();
/// let now = Instant::now();
/// sends.report(now, format_args!("send failed"));
/// sends.report(now, format_args!("send failed")); // within the second: counted, not logged
/// ```
#[derive(Debug, Default)]
pub struct ErrorReport {
    last: Option<Instant>,
    suppressed: u32,
}

impl ErrorReport {
    /// Logs `message` unless a report went out within the interval; it is formatted only when
    /// logged.
    pub fn report(&mut self, now: Instant, message: fmt::Arguments<'_>) {
        if self
            .last
            .is_some_and(|last| now.saturating_duration_since(last) < ERROR_REPORT_INTERVAL)
        {
            self.suppressed = self.suppressed.saturating_add(1);
            return;
        }
        warn!(
            "{message} ({} earlier failures suppressed)",
            self.suppressed
        );
        self.last = Some(now);
        self.suppressed = 0;
    }
}
