//! Saves the flight controller's params after a ground station changes them: see
//! [`ParamSaver`].

use std::time::{Duration, Instant};

use lapwing_link::diagnostics::{
    DiagnosticsReply, DiagnosticsRequest, StoreActivity, StoreFailure, StoreReply,
};
use log::{debug, info, warn};
use mavlink::common::{MavMessage, MavSeverity, STATUSTEXT_DATA};

use crate::diagnostics::{DiagnosticsAnswer, DiagnosticsService, Origin};
use crate::encode;
use crate::outbox::Outbox;

#[cfg(test)]
mod tests;

/// How long the params must go unchanged before a save: a ground station sets several in a
/// burst (QGC's param editor, a tuning page), and one save takes them all.
pub(crate) const QUIET: Duration = Duration::from_secs(1);
/// Shortest time between the starts of two saves: each erases a flash sector, which wears
/// (10,000 erases per sector), and takes about 2 s. PX4's `ParamAutosave` rate-limits its
/// saves the same way.
pub(crate) const MIN_INTERVAL: Duration = Duration::from_secs(2);
/// How often a running save's status is asked for.
pub(crate) const STATUS_INTERVAL: Duration = Duration::from_millis(250);

/// What the saver is waiting on.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Phase {
    /// Nothing: a save starts once the params have changed and gone quiet.
    Idle,
    /// The save request's answer.
    Starting,
    /// The time to ask a running save's status again.
    Saving { next_status: Instant },
    /// The status request's answer.
    AskingStatus,
}

/// Keeps a ground station's param changes across a power cycle, with no I/O: after each
/// `PARAM_SET` the bridge forwards ([`on_set`](Self::on_set)), it asks the flight controller to
/// save once the params have gone [`QUIET`] for a second, at most once per [`MIN_INTERVAL`],
/// and never while armed (the flight controller refuses then, and the save waits for disarm).
/// It then follows the save through the param store's status and tells the ground station
/// how it ended in a `STATUSTEXT`: "Params saved" or "Param save failed".
///
/// QGC has no save action: its param editor sends only `PARAM_SET`, so the bridge decides
/// when to save, as PX4's `ParamAutosave` does on the flight controller. Here the flight
/// controller holds only the mechanism (save, erase, refuse while armed) and the companion the
/// policy. A flight controller that keeps no params (a simulator) answers
/// [`Unsupported`](StoreReply::Unsupported), and the saver stops asking until it reappears.
///
/// Requests go through the bridge's [`DiagnosticsService`] as [`Origin::Autosave`], one at a
/// time with an HTTP client's: one refused [`Busy`](crate::diagnostics::DiagnosticsError::Busy)
/// is asked again on the next poll.
#[derive(Debug)]
pub(crate) struct ParamSaver {
    phase: Phase,
    /// When a change not yet in a save last came; `None` with none waiting.
    changed_at: Option<Instant>,
    /// When the last save was asked for.
    last_save: Option<Instant>,
    /// The flight controller answered that it keeps no params.
    unsupported: bool,
}

impl Default for ParamSaver {
    fn default() -> Self {
        Self {
            phase: Phase::Idle,
            changed_at: None,
            last_save: None,
            unsupported: false,
        }
    }
}

impl ParamSaver {
    /// A param write went to the flight controller at `now`: save once they go quiet.
    pub(crate) fn on_set(&mut self, now: Instant) {
        self.changed_at = Some(now);
    }

    /// The flight controller appeared (or came back): a change it lost by restarting isn't
    /// its to save, and it may keep params now where it didn't.
    pub(crate) fn fc_appeared(&mut self) {
        *self = Self::default();
    }

    /// Asks for what is due at `now`: a save once the params are quiet and the vehicle is
    /// disarmed (`fc_armed`, `None` with no flight controller alive), or a running save's
    /// status.
    pub(crate) fn poll(
        &mut self,
        now: Instant,
        fc_armed: Option<bool>,
        diagnostics: &mut DiagnosticsService,
        out: &mut Outbox,
    ) {
        let Some(armed) = fc_armed else {
            return;
        };
        match self.phase {
            Phase::Idle if self.save_due(now, armed) => {
                let save = DiagnosticsRequest::SaveParams;
                if diagnostics
                    .request(save, Origin::Autosave, true, now, out)
                    .is_ok()
                {
                    self.phase = Phase::Starting;
                    self.changed_at = None;
                    self.last_save = Some(now);
                }
            }
            Phase::Saving { next_status } if now >= next_status => {
                let status = DiagnosticsRequest::ParamStore;
                if diagnostics
                    .request(status, Origin::Autosave, true, now, out)
                    .is_ok()
                {
                    self.phase = Phase::AskingStatus;
                }
            }
            _ => {}
        }
    }

    /// Takes the answer to the saver's request at `now`.
    pub(crate) fn on_answer(&mut self, answer: DiagnosticsAnswer, now: Instant, out: &mut Outbox) {
        match (self.phase, answer) {
            (Phase::Starting, Ok(DiagnosticsReply::SaveParams(reply))) => {
                self.on_save_reply(reply, now, out);
            }
            (Phase::Starting, _) => {
                debug!("param save request unanswered: asking again");
                self.not_saved(now);
            }
            (Phase::AskingStatus, Ok(DiagnosticsReply::ParamStore(Some(status)))) => {
                self.on_activity(status.activity, now, out);
            }
            (Phase::AskingStatus, Ok(DiagnosticsReply::ParamStore(None))) => {
                self.phase = Phase::Idle;
            }
            (Phase::AskingStatus, _) => {
                self.phase = Phase::Saving {
                    next_status: now + STATUS_INTERVAL,
                };
            }
            (Phase::Idle | Phase::Saving { .. }, _) => {}
        }
    }

    /// Whether a save may start at `now`.
    fn save_due(&self, now: Instant, armed: bool) -> bool {
        let quiet = self
            .changed_at
            .is_some_and(|changed| now.saturating_duration_since(changed) >= QUIET);
        let spaced = self
            .last_save
            .is_none_or(|last| now.saturating_duration_since(last) >= MIN_INTERVAL);
        quiet && spaced && !armed && !self.unsupported
    }

    fn on_save_reply(&mut self, reply: StoreReply, now: Instant, out: &mut Outbox) {
        match reply {
            StoreReply::Started => {
                self.phase = Phase::Saving {
                    next_status: now + STATUS_INTERVAL,
                };
            }
            StoreReply::Unsupported => {
                debug!("the flight controller keeps no params: autosave off");
                self.unsupported = true;
                self.phase = Phase::Idle;
            }
            // The params can't be laid out as a record: the same params fail again, so the
            // saver waits for a change.
            StoreReply::Failed(failure) => {
                out.to_gcs
                    .push(MavMessage::STATUSTEXT(failed_text(failure)));
                self.phase = Phase::Idle;
            }
            // Armed, a save already running, or a reply this version doesn't know: the change
            // waits, and is saved once it can be.
            _ => self.not_saved(now),
        }
    }

    /// The save didn't start: the change still waits, from `now` if none came since.
    fn not_saved(&mut self, now: Instant) {
        self.changed_at.get_or_insert(now);
        self.phase = Phase::Idle;
    }

    fn on_activity(&mut self, activity: StoreActivity, now: Instant, out: &mut Outbox) {
        let text = match activity {
            StoreActivity::Saving | StoreActivity::Erasing => {
                self.phase = Phase::Saving {
                    next_status: now + STATUS_INTERVAL,
                };
                return;
            }
            StoreActivity::Saved { stored, .. } => {
                info!("params saved: {stored} changed from their defaults");
                encode::statustext_at("Params saved", MavSeverity::MAV_SEVERITY_INFO)
            }
            StoreActivity::Failed(failure) => failed_text(failure),
            // Ended in what no save ends in (an erase from an HTTP client ran instead):
            // nothing to say.
            _ => {
                self.phase = Phase::Idle;
                return;
            }
        };
        out.to_gcs.push(MavMessage::STATUSTEXT(text));
        self.phase = Phase::Idle;
    }
}

/// The ground station's word that a save failed: once, with no retry until the params change
/// again (a flash that failed one save is likely to fail the next).
fn failed_text(failure: StoreFailure) -> STATUSTEXT_DATA {
    warn!("param save failed: {failure:?}");
    encode::statustext_at(
        &format!("Param save failed: {failure:?}"),
        MavSeverity::MAV_SEVERITY_WARNING,
    )
}
