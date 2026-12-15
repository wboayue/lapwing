//! Diagnostics requests from the HTTP server, answered by the flight controller over the link:
//! [`DiagnosticsService`] tracks the one request in flight with no I/O; a [`DiagnosticsCall`]
//! carries a request from the server's thread to the [`Pump`](crate::pump::Pump) and its
//! answer back.

use std::sync::mpsc::{self, Receiver, Sender, SyncSender};
use std::time::{Duration, Instant};

use lapwing_link::Uplink;
use lapwing_link::diagnostics::{DiagnosticsReply, DiagnosticsRequest};
use log::debug;
use thiserror::Error;

use crate::outbox::Outbox;

#[cfg(test)]
mod tests;

/// Why a diagnostics request got no reply from the flight controller.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Error)]
pub(crate) enum DiagnosticsError {
    /// The flight controller hasn't been heard from within the bridge's timeout.
    #[error("no flight controller on the link")]
    NoFlightController,
    /// Another request is waiting for its reply.
    #[error("another diagnostics request is in flight")]
    Busy,
    /// A request of the same kind timed out within the last timeout, and its reply may still
    /// come: taken now, it could answer this one.
    #[error("a request of this kind just timed out; its reply may still come, retry later")]
    RecentTimeout,
    /// The flight controller didn't reply in time.
    #[error("the flight controller didn't reply within {} ms", .0.as_millis())]
    Timeout(Duration),
    /// The pump stopped, or didn't take the request in time.
    #[error("the bridge didn't take the request")]
    BridgeStopped,
}

/// What a diagnostics request came to: the flight controller's reply, or why there is none.
pub(crate) type DiagnosticsAnswer = Result<DiagnosticsReply, DiagnosticsError>;

/// A request sent, and when.
#[derive(Debug, Clone, Copy)]
struct Sent {
    kind: Kind,
    at: Instant,
}

/// Sends one diagnostics request to the flight controller at a time and matches its reply.
///
/// A reply carries no request id, only its [`Kind`]: health, crash report, raw sensors, or
/// reboot, a
/// reboot and a reboot to the bootloader alike. So:
///
/// - [`request`](Self::request) queues the uplink, or refuses with no flight controller or a
///   request already in flight.
/// - The first reply of the pending request's kind settles it, queued in
///   [`Outbox::diagnostics`]. With none within `timeout`, [`poll`](Self::poll) settles it
///   [`Timeout`](DiagnosticsError::Timeout).
/// - After a timeout, a request of the same kind is refused
///   [`RecentTimeout`](DiagnosticsError::RecentTimeout) for another `timeout`, or until the late
///   reply comes (and is dropped), so a late reply can't answer it: a timed-out reboot's late
///   `Accepted` never reads as a later DFU's. A reply later still than that can.
/// - Any other reply (another kind, late, or for another companion) is ignored.
#[derive(Debug)]
pub(crate) struct DiagnosticsService {
    timeout: Duration,
    pending: Option<Sent>,
    timed_out: Option<Sent>,
}

impl DiagnosticsService {
    /// A service giving up on a reply after `timeout`.
    pub(crate) fn new(timeout: Duration) -> Self {
        Self {
            timeout,
            pending: None,
            timed_out: None,
        }
    }

    /// Sends `request` at `now` when the flight controller is alive (`fc_alive`), nothing
    /// else is in flight, and no request of its kind timed out within the last `timeout`
    /// with its reply still to come.
    pub(crate) fn request(
        &mut self,
        request: DiagnosticsRequest,
        fc_alive: bool,
        now: Instant,
        out: &mut Outbox,
    ) -> Result<(), DiagnosticsError> {
        if !fc_alive {
            return Err(DiagnosticsError::NoFlightController);
        }
        if self.pending.is_some() {
            return Err(DiagnosticsError::Busy);
        }
        let kind = Kind::of_request(request);
        if let Some(timed_out) = self.timed_out {
            if now.saturating_duration_since(timed_out.at) >= self.timeout {
                self.timed_out = None;
            } else if timed_out.kind == kind {
                return Err(DiagnosticsError::RecentTimeout);
            }
        }
        self.pending = Some(Sent { kind, at: now });
        out.to_fc.push(Uplink::Diagnostics(request));
        Ok(())
    }

    /// Settles the request in flight with `reply`, if it answers it; drops it as the late
    /// reply to a timed-out request of its kind.
    pub(crate) fn on_reply(&mut self, reply: &DiagnosticsReply, out: &mut Outbox) {
        let kind = Kind::of_reply(reply);
        if self.pending.is_some_and(|pending| pending.kind == kind) {
            self.pending = None;
            out.diagnostics.push(Ok(reply.clone()));
        } else if self
            .timed_out
            .is_some_and(|timed_out| timed_out.kind == kind)
        {
            self.timed_out = None;
            debug!("late diagnostics reply to a timed-out request: dropped");
        } else {
            debug!("diagnostics reply with no request waiting for it: ignored");
        }
    }

    /// Settles the request in flight [`Timeout`](DiagnosticsError::Timeout) once `timeout` has
    /// passed at `now`.
    pub(crate) fn poll(&mut self, now: Instant, out: &mut Outbox) {
        if let Some(pending) = self.pending
            && now.saturating_duration_since(pending.at) >= self.timeout
        {
            self.pending = None;
            self.timed_out = Some(Sent {
                kind: pending.kind,
                at: now,
            });
            out.diagnostics
                .push(Err(DiagnosticsError::Timeout(self.timeout)));
        }
    }
}

/// What a reply says it answers: its request's kind, the bootloader flag not included.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Kind {
    Health,
    CrashReport,
    RawSensors,
    Reboot,
}

impl Kind {
    fn of_request(request: DiagnosticsRequest) -> Self {
        match request {
            DiagnosticsRequest::Health => Kind::Health,
            DiagnosticsRequest::CrashReport => Kind::CrashReport,
            DiagnosticsRequest::RawSensors => Kind::RawSensors,
            DiagnosticsRequest::Reboot { .. } => Kind::Reboot,
        }
    }

    fn of_reply(reply: &DiagnosticsReply) -> Self {
        match reply {
            DiagnosticsReply::Health(_) => Kind::Health,
            DiagnosticsReply::CrashReport(_) => Kind::CrashReport,
            DiagnosticsReply::RawSensors(_) => Kind::RawSensors,
            DiagnosticsReply::Reboot(_) => Kind::Reboot,
        }
    }
}

/// A request from the HTTP server's thread, with where its answer goes.
#[derive(Debug)]
pub(crate) struct DiagnosticsCall {
    pub(crate) request: DiagnosticsRequest,
    pub(crate) answer: SyncSender<DiagnosticsAnswer>,
}

/// The HTTP server's end of the channel to the pump: [`ask`](Self::ask) sends a request and
/// waits for its answer.
#[derive(Debug, Clone)]
pub(crate) struct DiagnosticsClient {
    calls: Sender<DiagnosticsCall>,
    wait: Duration,
}

impl DiagnosticsClient {
    /// A client and the pump's end of its channel; [`ask`](Self::ask) waits at most `wait` for
    /// an answer, which should outlast the service's timeout so the pump's answer arrives first.
    pub(crate) fn new(wait: Duration) -> (Self, Receiver<DiagnosticsCall>) {
        let (calls, receiver) = mpsc::channel();
        (Self { calls, wait }, receiver)
    }

    /// Sends `request` to the pump and waits for its answer;
    /// [`BridgeStopped`](DiagnosticsError::BridgeStopped) when the pump is gone or doesn't
    /// answer within the wait.
    pub(crate) fn ask(&self, request: DiagnosticsRequest) -> DiagnosticsAnswer {
        let (answer, answered) = mpsc::sync_channel(1);
        self.calls
            .send(DiagnosticsCall { request, answer })
            .map_err(|_| DiagnosticsError::BridgeStopped)?;
        answered
            .recv_timeout(self.wait)
            .unwrap_or(Err(DiagnosticsError::BridgeStopped))
    }
}
