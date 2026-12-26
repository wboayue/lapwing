//! Autotune starts and stops from the HTTP server (`POST /autotune/start`,
//! `POST /autotune/stop`), answered by the flight controller's autotune reports:
//! [`AutotuneCalls`] tracks the one request in flight with no I/O; an [`AutotuneClient`] carries
//! a request from the server's thread to the [`Pump`](crate::pump::Pump) and its answer back.

use std::time::{Duration, Instant};

use lapwing_link::Uplink;
use lapwing_link::autotune::{AutotuneProgress, AutotuneRequest};
use thiserror::Error;

use crate::call::{Call, Client};
use crate::outbox::Outbox;

#[cfg(test)]
mod tests;

/// Why an autotune request got no answer from the flight controller.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Error)]
pub(crate) enum AutotuneCallError {
    /// The flight controller hasn't been heard from within the bridge's timeout.
    #[error("no flight controller on the link")]
    NoFlightController,
    /// Another autotune request from HTTP is waiting for its answer.
    #[error("another autotune request is in flight")]
    Busy,
    /// The flight controller didn't answer in time.
    #[error("the flight controller didn't answer within {} ms", .0.as_millis())]
    Timeout(Duration),
    /// The pump stopped, or didn't take the request in time.
    #[error("the bridge didn't take the request")]
    BridgeStopped,
}

/// What an autotune request came to: the flight controller's answer, or why there is none.
pub(crate) type AutotuneAnswer = Result<AutotuneProgress, AutotuneCallError>;

/// Sends one autotune request from an HTTP client at a time and matches its answer: the first
/// report that answers it ([`answers`]) settles it into [`Outbox::autotune`], and with none
/// within `timeout`, [`poll`](Self::poll) settles it
/// [`Timeout`](AutotuneCallError::Timeout). A report carries no request id, so a ground
/// station's `MAV_CMD_DO_AUTOTUNE_ENABLE` answered meanwhile can settle it too: both asked the
/// same of the same run.
#[derive(Debug)]
pub(crate) struct AutotuneCalls {
    timeout: Duration,
    pending: Option<(AutotuneRequest, Instant)>,
}

impl AutotuneCalls {
    /// Calls giving up on an answer after `timeout`.
    pub(crate) fn new(timeout: Duration) -> Self {
        Self {
            timeout,
            pending: None,
        }
    }

    /// Sends `request` at `now` when the flight controller is alive (`fc_alive`) and no other
    /// is in flight.
    pub(crate) fn request(
        &mut self,
        request: AutotuneRequest,
        fc_alive: bool,
        now: Instant,
        out: &mut Outbox,
    ) -> Result<(), AutotuneCallError> {
        if !fc_alive {
            return Err(AutotuneCallError::NoFlightController);
        }
        if self.pending.is_some() {
            return Err(AutotuneCallError::Busy);
        }
        self.pending = Some((request, now));
        out.to_fc.push(Uplink::Autotune(request));
        Ok(())
    }

    /// Settles the request in flight with `progress`, a report's, if it answers it.
    pub(crate) fn on_report(&mut self, progress: AutotuneProgress, out: &mut Outbox) {
        if let Some((request, _)) = self.pending
            && answers(request, progress)
        {
            self.pending = None;
            out.autotune.push(Ok(progress));
        }
    }

    /// Settles the request in flight [`Timeout`](AutotuneCallError::Timeout) once `timeout` has
    /// passed at `now`.
    pub(crate) fn poll(&mut self, now: Instant, out: &mut Outbox) {
        if self
            .pending
            .is_some_and(|(_, at)| now.saturating_duration_since(at) >= self.timeout)
        {
            self.pending = None;
            out.autotune
                .push(Err(AutotuneCallError::Timeout(self.timeout)));
        }
    }
}

/// Whether `progress` answers `request`: a start is answered by its start or refusal, a stop by
/// the revert or the word that there was no run.
fn answers(request: AutotuneRequest, progress: AutotuneProgress) -> bool {
    match request {
        AutotuneRequest::Start => matches!(
            progress,
            AutotuneProgress::Started | AutotuneProgress::Refused(_)
        ),
        AutotuneRequest::Stop => matches!(
            progress,
            AutotuneProgress::Reverted | AutotuneProgress::Idle
        ),
    }
}

/// The HTTP server's end of the autotune channel to the pump.
pub(crate) type AutotuneClient = Client<AutotuneRequest, AutotuneAnswer>;
/// An autotune request from the HTTP server's thread.
pub(crate) type AutotuneCall = Call<AutotuneRequest, AutotuneAnswer>;
