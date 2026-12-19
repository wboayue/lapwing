use assert2::check;
use lapwing_link::Uplink;
use lapwing_link::diagnostics::{ParamStoreStatus, StoreBoot, StoreFailure};

use super::*;
use crate::diagnostics::DiagnosticsError;

const TIMEOUT: Duration = Duration::from_secs(2);
const SAVE: Uplink = Uplink::Diagnostics(DiagnosticsRequest::SaveParams);
const STATUS: Uplink = Uplink::Diagnostics(DiagnosticsRequest::ParamStore);

/// A saver and the diagnostics service it asks through, the time of the first change, and
/// what each poll sent.
struct Rig {
    saver: ParamSaver,
    diagnostics: DiagnosticsService,
    start: Instant,
    out: Outbox,
}

impl Rig {
    fn new() -> Self {
        Self {
            saver: ParamSaver::default(),
            diagnostics: DiagnosticsService::new(TIMEOUT),
            start: Instant::now(),
            out: Outbox::default(),
        }
    }

    fn at(&self, ms: u64) -> Instant {
        self.start + Duration::from_millis(ms)
    }

    fn set(&mut self, ms: u64) {
        self.saver.on_set(self.at(ms));
    }

    /// Polls at `ms`, disarmed or `armed`, and returns the uplinks it sent.
    fn poll(&mut self, ms: u64, fc_armed: Option<bool>) -> Vec<Uplink> {
        let now = self.at(ms);
        self.saver
            .poll(now, fc_armed, &mut self.diagnostics, &mut self.out);
        std::mem::take(&mut self.out.to_fc)
    }

    /// The flight controller's `reply` at `ms`, through the diagnostics service as the bridge
    /// routes it.
    fn reply(&mut self, ms: u64, reply: DiagnosticsReply) {
        let answer = self.diagnostics.on_reply(&reply, &mut self.out);
        if let Some(answer) = answer {
            self.saver.on_answer(answer, self.at(ms), &mut self.out);
        }
    }

    fn texts(&mut self) -> Vec<(String, MavSeverity)> {
        self.out
            .to_gcs
            .drain(..)
            .filter_map(|msg| match msg {
                MavMessage::STATUSTEXT(data) => {
                    Some((data.text.to_str().expect("UTF-8").to_owned(), data.severity))
                }
                _ => None,
            })
            .collect()
    }
}

fn status(activity: StoreActivity) -> DiagnosticsReply {
    DiagnosticsReply::ParamStore(Some(ParamStoreStatus {
        boot: StoreBoot::Empty,
        activity,
    }))
}

fn save_reply(reply: StoreReply) -> DiagnosticsReply {
    DiagnosticsReply::SaveParams(reply)
}

const DISARMED: Option<bool> = Some(false);

#[test]
fn saves_once_the_params_go_quiet() {
    let mut rig = Rig::new();
    check!(rig.poll(0, DISARMED).is_empty(), "nothing changed");
    rig.set(0);
    check!(rig.poll(999, DISARMED).is_empty());
    check!(rig.poll(1_000, DISARMED) == [SAVE]);
    // Asked once.
    check!(rig.poll(1_100, DISARMED).is_empty());
}

#[test]
fn takes_a_burst_of_changes_in_one_save() {
    let mut rig = Rig::new();
    for ms in [0, 400, 800] {
        rig.set(ms);
        check!(rig.poll(ms + 300, DISARMED).is_empty());
    }
    check!(rig.poll(1_799, DISARMED).is_empty());
    check!(rig.poll(1_800, DISARMED) == [SAVE]);
}

#[test]
fn follows_a_started_save_to_its_end_and_says_so() {
    let mut rig = Rig::new();
    rig.set(0);
    rig.poll(1_000, DISARMED);
    rig.reply(1_010, save_reply(StoreReply::Started));
    check!(rig.poll(1_259, DISARMED).is_empty());
    check!(rig.poll(1_260, DISARMED) == [STATUS]);
    rig.reply(1_270, status(StoreActivity::Saving));
    check!(rig.texts().is_empty());
    check!(rig.poll(1_520, DISARMED) == [STATUS]);
    rig.reply(
        1_530,
        status(StoreActivity::Saved {
            sequence: 4,
            stored: 2,
        }),
    );
    check!(rig.texts() == [("Params saved".to_owned(), MavSeverity::MAV_SEVERITY_INFO)]);
    check!(
        rig.poll(5_000, DISARMED).is_empty(),
        "done: nothing left to save"
    );
}

#[test]
fn says_when_a_save_failed() {
    let mut rig = Rig::new();
    rig.set(0);
    rig.poll(1_000, DISARMED);
    rig.reply(1_000, save_reply(StoreReply::Started));
    rig.poll(1_250, DISARMED);
    rig.reply(1_260, status(StoreActivity::Failed(StoreFailure::Program)));
    check!(
        rig.texts()
            == [(
                "Param save failed: Program".to_owned(),
                MavSeverity::MAV_SEVERITY_WARNING
            )]
    );
    check!(
        rig.poll(5_000, DISARMED).is_empty(),
        "a failure isn't retried until the next change"
    );
}

#[test]
fn holds_a_save_while_armed_and_saves_on_disarm() {
    let mut rig = Rig::new();
    rig.set(0);
    check!(rig.poll(1_000, Some(true)).is_empty());
    check!(rig.poll(10_000, Some(true)).is_empty());
    check!(rig.poll(10_001, DISARMED) == [SAVE]);
}

#[test]
fn waits_for_the_flight_controller_and_asks_nothing_of_one_gone() {
    let mut rig = Rig::new();
    rig.set(0);
    check!(rig.poll(1_000, None).is_empty());
    check!(rig.poll(1_100, DISARMED) == [SAVE]);
}

#[test]
fn keeps_a_refused_or_unanswered_save_waiting() {
    // (the save's answer, when it comes, when the save is asked again): a refusal at 1.01 s
    // waits out the minimum interval from the ask at 1 s; a timeout at 3 s waits out the
    // diagnostics service's hold on a timed-out kind, another 2 s.
    let rows = [
        (Ok(save_reply(StoreReply::RefusedArmed)), 1_010, 3_000),
        (Ok(save_reply(StoreReply::Busy)), 1_010, 3_000),
        (Err(DiagnosticsError::Timeout(TIMEOUT)), 3_000, 5_000),
    ];
    for (answer, answered_ms, again_ms) in rows {
        let mut rig = Rig::new();
        rig.set(0);
        rig.poll(1_000, DISARMED);
        let label = format!("{answer:?}");
        match answer {
            Ok(reply) => rig.reply(answered_ms, reply),
            Err(_) => {
                let timed_out = rig.diagnostics.poll(rig.at(answered_ms), &mut rig.out);
                check!(timed_out.is_some(), "{label}");
                if let Some(answer) = timed_out {
                    rig.saver
                        .on_answer(answer, rig.at(answered_ms), &mut rig.out);
                }
            }
        }
        check!(rig.poll(again_ms - 1, DISARMED).is_empty(), "{label}");
        check!(rig.poll(again_ms, DISARMED) == [SAVE], "{label}");
    }
}

#[test]
fn a_refused_save_waits_for_quiet_from_the_refusal() {
    // Refused late (2.5 s after the ask): quiet runs from the refusal, past the interval.
    let mut rig = Rig::new();
    rig.set(0);
    rig.poll(1_000, DISARMED);
    rig.reply(3_500, save_reply(StoreReply::RefusedArmed));
    check!(rig.poll(4_499, DISARMED).is_empty());
    check!(rig.poll(4_500, DISARMED) == [SAVE]);
}

#[test]
fn spaces_saves_by_the_minimum_interval() {
    let mut rig = Rig::new();
    rig.set(0);
    rig.poll(1_000, DISARMED);
    rig.reply(1_000, save_reply(StoreReply::Started));
    rig.poll(1_250, DISARMED);
    rig.reply(
        1_250,
        status(StoreActivity::Saved {
            sequence: 1,
            stored: 1,
        }),
    );
    rig.set(1_300);
    // Quiet at 2.3 s, but the last save started at 1 s.
    check!(rig.poll(2_300, DISARMED).is_empty());
    check!(rig.poll(2_999, DISARMED).is_empty());
    check!(rig.poll(3_000, DISARMED) == [SAVE]);
}

#[test]
fn a_change_during_a_save_gets_a_save_of_its_own() {
    let mut rig = Rig::new();
    rig.set(0);
    rig.poll(1_000, DISARMED);
    rig.reply(1_000, save_reply(StoreReply::Started));
    rig.set(1_100);
    rig.poll(1_250, DISARMED);
    rig.reply(
        1_250,
        status(StoreActivity::Saved {
            sequence: 1,
            stored: 1,
        }),
    );
    rig.texts();
    check!(rig.poll(3_000, DISARMED) == [SAVE]);
}

#[test]
fn stops_asking_a_flight_controller_that_keeps_no_params_until_it_reappears() {
    let mut rig = Rig::new();
    rig.set(0);
    rig.poll(1_000, DISARMED);
    rig.reply(1_000, save_reply(StoreReply::Unsupported));
    rig.set(2_000);
    check!(rig.poll(10_000, DISARMED).is_empty());

    rig.saver.fc_appeared();
    rig.set(10_000);
    check!(rig.poll(11_000, DISARMED) == [SAVE]);
}

#[test]
fn forgets_a_waiting_change_when_the_flight_controller_reappears() {
    let mut rig = Rig::new();
    rig.set(0);
    rig.saver.fc_appeared();
    check!(rig.poll(5_000, DISARMED).is_empty());
}

#[test]
fn asks_again_when_an_http_request_holds_the_link() {
    let mut rig = Rig::new();
    let health = DiagnosticsRequest::Health;
    rig.diagnostics
        .request(health, Origin::Http, true, rig.at(0), &mut rig.out)
        .expect("sent");
    rig.out.to_fc.clear();
    rig.set(0);
    check!(rig.poll(1_000, DISARMED).is_empty(), "busy");
    rig.diagnostics
        .on_reply(&DiagnosticsReply::Health(Default::default()), &mut rig.out);
    check!(rig.poll(1_010, DISARMED) == [SAVE]);
}

#[test]
fn asks_the_status_again_after_a_lost_answer_or_an_unknown_reply() {
    let mut rig = Rig::new();
    rig.set(0);
    rig.poll(1_000, DISARMED);
    rig.reply(1_000, save_reply(StoreReply::Started));
    check!(rig.poll(1_250, DISARMED) == [STATUS]);
    let timed_out = rig
        .diagnostics
        .poll(rig.at(3_250), &mut rig.out)
        .expect("timed out");
    rig.saver.on_answer(timed_out, rig.at(3_250), &mut rig.out);
    // A timed-out kind waits one more timeout before it's asked again.
    check!(rig.poll(3_500, DISARMED).is_empty());
    check!(rig.poll(5_250, DISARMED) == [STATUS]);
    rig.reply(5_260, status(StoreActivity::Saving));
    check!(rig.poll(5_510, DISARMED) == [STATUS]);
}

#[test]
fn ends_quietly_on_an_activity_no_save_ends_in_or_no_store() {
    let rows = [
        status(StoreActivity::Erased),
        status(StoreActivity::Idle),
        DiagnosticsReply::ParamStore(None),
    ];
    for reply in rows {
        let mut rig = Rig::new();
        rig.set(0);
        rig.poll(1_000, DISARMED);
        rig.reply(1_000, save_reply(StoreReply::Started));
        rig.poll(1_250, DISARMED);
        let label = format!("{reply:?}");
        rig.reply(1_260, reply);
        check!(rig.texts().is_empty(), "{label}");
        check!(rig.poll(5_000, DISARMED).is_empty(), "{label}");
    }
}

#[test]
fn ignores_an_answer_it_didnt_ask_for() {
    let mut rig = Rig::new();
    rig.saver
        .on_answer(Ok(save_reply(StoreReply::Started)), rig.at(0), &mut rig.out);
    rig.saver.on_answer(
        Ok(status(StoreActivity::Saved {
            sequence: 1,
            stored: 1,
        })),
        rig.at(0),
        &mut rig.out,
    );
    check!(rig.texts().is_empty());
    check!(rig.poll(5_000, DISARMED).is_empty());
}

/// After an answer that ends no wait (lost, or not the status), and after a status that says
/// the save still runs, the saver waits one [`STATUS_INTERVAL`] before asking again.
#[test]
fn waits_a_status_interval_before_asking_again() {
    let unknown = Ok(save_reply(StoreReply::Started));
    let still_saving = Ok(status(StoreActivity::Saving));
    for (label, answer) in [("unknown", unknown), ("still saving", still_saving)] {
        let mut rig = Rig::new();
        rig.set(0);
        rig.poll(1_000, DISARMED);
        rig.reply(1_000, save_reply(StoreReply::Started));
        check!(rig.poll(1_250, DISARMED) == [STATUS], "{label}");
        rig.saver.on_answer(answer, rig.at(1_300), &mut rig.out);
        // A fresh service: nothing in flight holds the request back, only the saver's wait.
        rig.diagnostics = DiagnosticsService::new(TIMEOUT);
        check!(rig.poll(1_549, DISARMED).is_empty(), "{label}");
        check!(rig.poll(1_550, DISARMED) == [STATUS], "{label}");
    }
}

#[test]
fn reports_a_save_the_flight_controller_cant_lay_out_and_waits_for_a_change() {
    let mut rig = Rig::new();
    rig.set(0);
    rig.poll(1_000, DISARMED);
    rig.reply(
        1_000,
        save_reply(StoreReply::Failed(StoreFailure::NameTooLong)),
    );
    check!(
        rig.texts()
            == [(
                "Param save failed: NameTooLong".to_owned(),
                MavSeverity::MAV_SEVERITY_WARNING
            )]
    );
    // The same params fail again: no save until one changes.
    check!(rig.poll(10_000, DISARMED).is_empty());
    rig.set(10_000);
    check!(rig.poll(11_000, DISARMED) == [SAVE]);
}
