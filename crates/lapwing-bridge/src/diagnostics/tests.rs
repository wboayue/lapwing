use std::thread;

use assert2::check;
use lapwing_link::diagnostics::{FlightLogStatus, HealthReport, RebootReply, StoreReply};

use super::*;

const TIMEOUT: Duration = Duration::from_secs(2);
const HEALTH: DiagnosticsRequest = DiagnosticsRequest::Health;

fn health_reply() -> DiagnosticsReply {
    DiagnosticsReply::Health(HealthReport::default())
}

#[test]
fn sends_a_request_only_to_a_live_flight_controller_one_at_a_time() {
    let now = Instant::now();
    let mut service = DiagnosticsService::new(TIMEOUT);
    let mut out = Outbox::default();

    check!(
        service.request(HEALTH, Origin::Http, false, now, &mut out)
            == Err(DiagnosticsError::NoFlightController)
    );
    check!(out.to_fc.is_empty());

    check!(service.request(HEALTH, Origin::Http, true, now, &mut out) == Ok(()));
    check!(out.to_fc == [Uplink::Diagnostics(HEALTH)]);

    let crash = DiagnosticsRequest::CrashReport;
    check!(
        service.request(crash, Origin::Http, true, now, &mut out) == Err(DiagnosticsError::Busy)
    );
    check!(out.to_fc.len() == 1);
}

#[test]
fn settles_a_request_with_the_reply_of_its_kind_only() {
    let reboot = DiagnosticsRequest::Reboot {
        to_bootloader: true,
    };
    let unsupported = DiagnosticsReply::Reboot(RebootReply::Unsupported);
    let crash = DiagnosticsReply::CrashReport(None);
    // (request, replies that don't answer it, the one that does)
    let cases = [
        (
            HEALTH,
            vec![crash.clone(), unsupported.clone()],
            health_reply(),
        ),
        (
            DiagnosticsRequest::CrashReport,
            vec![health_reply(), unsupported.clone()],
            crash.clone(),
        ),
        (
            reboot,
            vec![health_reply(), crash.clone()],
            unsupported.clone(),
        ),
        (
            DiagnosticsRequest::ParamStore,
            vec![save_started(), erase_started()],
            DiagnosticsReply::ParamStore(None),
        ),
        (
            DiagnosticsRequest::SaveParams,
            vec![DiagnosticsReply::ParamStore(None), erase_started()],
            save_started(),
        ),
        (
            DiagnosticsRequest::EraseParams,
            vec![DiagnosticsReply::ParamStore(None), save_started()],
            erase_started(),
        ),
        (
            DiagnosticsRequest::FlightLog,
            vec![DiagnosticsReply::ParamStore(None), health_reply()],
            DiagnosticsReply::FlightLog(FlightLogStatus::unsupported()),
        ),
    ];
    for (request, others, reply) in cases {
        let now = Instant::now();
        let mut service = DiagnosticsService::new(TIMEOUT);
        let mut out = Outbox::default();
        service
            .request(request, Origin::Http, true, now, &mut out)
            .expect("sent");
        for other in &others {
            service.on_reply(other, &mut out);
        }
        check!(
            out.diagnostics.is_empty(),
            "{request:?}: another kind is ignored"
        );

        service.on_reply(&reply, &mut out);
        check!(out.diagnostics == [Ok(reply.clone())], "{request:?}");
        // Settled: a repeat is ignored, and the next request goes out.
        service.on_reply(&reply, &mut out);
        check!(out.diagnostics.len() == 1, "{request:?}");
        check!(
            service.request(request, Origin::Http, true, now, &mut out) == Ok(()),
            "{request:?}"
        );
    }
}

fn save_started() -> DiagnosticsReply {
    DiagnosticsReply::SaveParams(StoreReply::Started)
}

fn erase_started() -> DiagnosticsReply {
    DiagnosticsReply::EraseParams(StoreReply::Started)
}

#[test]
fn returns_the_autosaves_answers_and_never_queues_them_for_http() {
    let now = Instant::now();
    let mut service = DiagnosticsService::new(TIMEOUT);
    let mut out = Outbox::default();
    let save = DiagnosticsRequest::SaveParams;
    check!(service.request(save, Origin::Autosave, true, now, &mut out) == Ok(()));
    check!(out.to_fc == [Uplink::Diagnostics(save)]);
    // An HTTP request waits behind it.
    check!(
        service.request(HEALTH, Origin::Http, true, now, &mut out) == Err(DiagnosticsError::Busy)
    );
    check!(service.on_reply(&save_started(), &mut out) == Some(Ok(save_started())));
    check!(out.diagnostics.is_empty());

    service
        .request(save, Origin::Autosave, true, now, &mut out)
        .expect("sent");
    check!(service.poll(now + TIMEOUT, &mut out) == Some(Err(DiagnosticsError::Timeout(TIMEOUT))));
    check!(out.diagnostics.is_empty());
}

#[test]
fn returns_nothing_for_an_http_clients_answer() {
    let now = Instant::now();
    let mut service = DiagnosticsService::new(TIMEOUT);
    let mut out = Outbox::default();
    service
        .request(HEALTH, Origin::Http, true, now, &mut out)
        .expect("sent");
    check!(service.on_reply(&health_reply(), &mut out) == None);
    check!(out.diagnostics == [Ok(health_reply())]);
    service
        .request(HEALTH, Origin::Http, true, now, &mut out)
        .expect("sent");
    check!(service.poll(now + TIMEOUT, &mut out) == None);
    check!(out.diagnostics.len() == 2);
}

#[test]
fn ignores_a_reply_nothing_waits_for() {
    let mut service = DiagnosticsService::new(TIMEOUT);
    let mut out = Outbox::default();
    service.on_reply(&health_reply(), &mut out);
    check!(out.diagnostics.is_empty());
}

#[test]
fn times_out_a_request_unanswered_for_the_timeout() {
    let sent = Instant::now();
    let mut service = DiagnosticsService::new(TIMEOUT);
    let mut out = Outbox::default();
    service.poll(sent + TIMEOUT, &mut out);
    check!(out.diagnostics.is_empty(), "nothing in flight");

    service
        .request(HEALTH, Origin::Http, true, sent, &mut out)
        .expect("sent");
    service.poll(sent + TIMEOUT - Duration::from_millis(1), &mut out);
    check!(out.diagnostics.is_empty());
    service.poll(sent + TIMEOUT, &mut out);
    check!(out.diagnostics == [Err(DiagnosticsError::Timeout(TIMEOUT))]);

    // Settled: the late reply is dropped, and the next request goes out.
    service.on_reply(&health_reply(), &mut out);
    check!(out.diagnostics.len() == 1);
    check!(service.request(HEALTH, Origin::Http, true, sent + TIMEOUT, &mut out) == Ok(()));
}

/// The repro: a reboot times out, then a DFU is asked for. The reboot's late `Accepted` must not
/// read as the DFU's answer: the DFU is refused until that reply comes (and is dropped), and
/// only then goes out.
#[test]
fn a_late_reply_never_answers_a_later_request_of_its_kind() {
    let reboot = DiagnosticsRequest::Reboot {
        to_bootloader: false,
    };
    let dfu = DiagnosticsRequest::Reboot {
        to_bootloader: true,
    };
    let sent = Instant::now();
    let timed_out = sent + TIMEOUT;
    let mut service = DiagnosticsService::new(TIMEOUT);
    let mut out = Outbox::default();
    service
        .request(reboot, Origin::Http, true, sent, &mut out)
        .expect("sent");
    service.poll(timed_out, &mut out);
    check!(out.diagnostics == [Err(DiagnosticsError::Timeout(TIMEOUT))]);

    check!(
        service.request(dfu, Origin::Http, true, timed_out, &mut out)
            == Err(DiagnosticsError::RecentTimeout)
    );
    service.on_reply(&DiagnosticsReply::Reboot(RebootReply::Accepted), &mut out);
    check!(out.diagnostics.len() == 1, "the late reply is dropped");

    check!(service.request(dfu, Origin::Http, true, timed_out, &mut out) == Ok(()));
    let unsupported = DiagnosticsReply::Reboot(RebootReply::Unsupported);
    service.on_reply(&unsupported, &mut out);
    check!(out.diagnostics[1] == Ok(unsupported));
}

/// With no late reply, a request of the timed-out kind is refused for one more timeout; other
/// kinds go out meanwhile, and the late reply of the timed-out kind doesn't settle them.
#[test]
fn a_timed_out_kind_waits_one_more_timeout_and_others_go_on() {
    let sent = Instant::now();
    let timed_out = sent + TIMEOUT;
    let mut service = DiagnosticsService::new(TIMEOUT);
    let mut out = Outbox::default();
    service
        .request(HEALTH, Origin::Http, true, sent, &mut out)
        .expect("sent");
    service.poll(timed_out, &mut out);

    let crash = DiagnosticsRequest::CrashReport;
    check!(service.request(crash, Origin::Http, true, timed_out, &mut out) == Ok(()));
    service.on_reply(&health_reply(), &mut out);
    check!(
        out.diagnostics.len() == 1,
        "the late health reply settles nothing"
    );
    service.on_reply(&DiagnosticsReply::CrashReport(None), &mut out);
    check!(out.diagnostics.len() == 2);

    // A second service, its late reply never coming.
    let mut service = DiagnosticsService::new(TIMEOUT);
    service
        .request(HEALTH, Origin::Http, true, sent, &mut out)
        .expect("sent");
    service.poll(timed_out, &mut out);
    let just_before = timed_out + TIMEOUT - Duration::from_millis(1);
    check!(
        service.request(HEALTH, Origin::Http, true, just_before, &mut out)
            == Err(DiagnosticsError::RecentTimeout)
    );
    check!(service.request(HEALTH, Origin::Http, true, timed_out + TIMEOUT, &mut out) == Ok(()));
}

#[test]
fn a_client_gets_the_pumps_answer_or_learns_the_bridge_stopped() {
    // Answered.
    let (client, calls) = DiagnosticsClient::new(TIMEOUT);
    let pump = thread::spawn(move || {
        let call = calls.recv().expect("a call");
        check!(call.request == HEALTH);
        call.answer
            .send(Ok(health_reply()))
            .expect("the client waits");
    });
    check!(client.ask(HEALTH) == Ok(health_reply()));
    pump.join().expect("pump thread");

    // The pump is gone.
    let (client, calls) = DiagnosticsClient::new(TIMEOUT);
    drop(calls);
    check!(client.ask(HEALTH) == Err(DiagnosticsError::BridgeStopped));

    // The pump takes the call but never answers within the wait.
    let (client, _calls) = DiagnosticsClient::new(Duration::from_millis(10));
    check!(client.ask(HEALTH) == Err(DiagnosticsError::BridgeStopped));
}

#[test]
fn errors_say_why() {
    let cases = [
        (
            DiagnosticsError::NoFlightController,
            "no flight controller on the link",
        ),
        (
            DiagnosticsError::Busy,
            "another diagnostics request is in flight",
        ),
        (
            DiagnosticsError::RecentTimeout,
            "a request of this kind just timed out; its reply may still come, retry later",
        ),
        (
            DiagnosticsError::Timeout(TIMEOUT),
            "the flight controller didn't reply within 2000 ms",
        ),
        (
            DiagnosticsError::BridgeStopped,
            "the bridge didn't take the request",
        ),
    ];
    for (error, text) in cases {
        check!(error.to_string() == text);
    }
}
