use assert2::check;
use lapwing_link::lapwing::stabilizers::copter::TunedLoop;
use lapwing_link::lapwing::tuning::autotune::StartError;

use super::*;

const TIMEOUT: Duration = Duration::from_secs(2);

#[test]
fn sends_a_request_only_to_a_live_flight_controller_one_at_a_time() {
    let now = Instant::now();
    let mut calls = AutotuneCalls::new(TIMEOUT);
    let mut out = Outbox::default();

    check!(
        calls.request(AutotuneRequest::Start, false, now, &mut out)
            == Err(AutotuneCallError::NoFlightController)
    );
    check!(out.to_fc.is_empty());

    check!(calls.request(AutotuneRequest::Start, true, now, &mut out) == Ok(()));
    check!(out.to_fc == [Uplink::Autotune(AutotuneRequest::Start)]);

    check!(
        calls.request(AutotuneRequest::Stop, true, now, &mut out) == Err(AutotuneCallError::Busy)
    );
    check!(out.to_fc.len() == 1);
}

#[test]
fn settles_a_request_with_the_report_that_answers_it_only() {
    let stage = AutotuneProgress::StageStarted(TunedLoop::RollRate);
    let refused = AutotuneProgress::Refused(StartError::NotArmed);
    // (request, reports that don't answer it, the one that does)
    let cases = [
        (
            AutotuneRequest::Start,
            vec![stage, AutotuneProgress::Reverted, AutotuneProgress::Idle],
            AutotuneProgress::Started,
        ),
        (
            AutotuneRequest::Start,
            vec![AutotuneProgress::Complete],
            refused,
        ),
        (
            AutotuneRequest::Stop,
            vec![stage, AutotuneProgress::Started, refused],
            AutotuneProgress::Reverted,
        ),
        (
            AutotuneRequest::Stop,
            vec![AutotuneProgress::Complete],
            AutotuneProgress::Idle,
        ),
    ];
    for (request, others, answer) in cases {
        let now = Instant::now();
        let mut calls = AutotuneCalls::new(TIMEOUT);
        let mut out = Outbox::default();
        check!(calls.request(request, true, now, &mut out) == Ok(()));

        for other in others {
            calls.on_report(other, &mut out);
            check!(out.autotune.is_empty(), "{request:?} settled by {other:?}");
        }
        calls.on_report(answer, &mut out);
        check!(out.autotune == [Ok(answer)], "{request:?}");

        // Settled: the next request goes out, and a repeat of the answer settles nothing.
        out.autotune.clear();
        calls.on_report(answer, &mut out);
        check!(out.autotune.is_empty());
        check!(calls.request(request, true, now, &mut out) == Ok(()));
    }
}

#[test]
fn a_report_with_no_request_waiting_settles_nothing() {
    let mut calls = AutotuneCalls::new(TIMEOUT);
    let mut out = Outbox::default();
    calls.on_report(AutotuneProgress::Started, &mut out);
    check!(out.autotune.is_empty());
}

#[test]
fn times_out_a_request_the_flight_controller_never_answers() {
    let now = Instant::now();
    let mut calls = AutotuneCalls::new(TIMEOUT);
    let mut out = Outbox::default();
    check!(calls.request(AutotuneRequest::Start, true, now, &mut out) == Ok(()));

    calls.poll(now + TIMEOUT - Duration::from_millis(1), &mut out);
    check!(out.autotune.is_empty());
    calls.poll(now + TIMEOUT, &mut out);
    check!(out.autotune == [Err(AutotuneCallError::Timeout(TIMEOUT))]);

    // Free again, and the late answer settles nothing.
    out.autotune.clear();
    calls.on_report(AutotuneProgress::Started, &mut out);
    check!(out.autotune.is_empty());
    check!(calls.request(AutotuneRequest::Start, true, now + TIMEOUT, &mut out) == Ok(()));
}

/// The whole path: `POST /autotune/start` and `/autotune/stop` through the HTTP server and the
/// pump to a flight controller running `lapwing_link::autotune::serve` over a loopback, which
/// answers from its supervisor. Disarmed, a start is refused and a stop finds no run.
#[test]
fn starts_and_stops_the_flight_controllers_autotune_over_http() {
    use std::io::{Read, Write};
    use std::net::{TcpListener, TcpStream};
    use std::thread;

    use lapwing::commanders::{AutotuneHold, AutotuneHoldConfig};
    use lapwing::guidance::copter::{CopterGuidance, CopterGuidanceConfig};
    use lapwing::mixers::TableMixer;
    use lapwing::stabilizers::copter::{CopterStabilizer, CopterStabilizerConfig};
    use lapwing::testing::{ConstantCommander, NullVehicle};
    use lapwing::tuning::autotune::{Autotune, Envelope, StagePlan};
    use lapwing::{Command, FlightLoop};
    use lapwing_link::fc::{FcLink, FcLinkConfig};
    use lapwing_link::loopback::Loopback;
    use lapwing_link::{Downlink, MAX_FRAME_LEN, RecvMessage, SendMessage};
    use lapwing_mavlink::testing::MockConnection;

    use crate::BridgeConfig;
    use crate::diagnostics::DiagnosticsClient;
    use crate::http::{self, Clients, ServedFiles};
    use crate::param_calls::ParamClient;
    use crate::pump::Pump;

    const TICK: Duration = Duration::from_millis(4);
    let loopback = Loopback::<64>::new();
    let (mut companion, fc_end) = loopback.split();
    let (rx, tx) = fc_end.into_halves();
    let mut fc_link = FcLink::<32, 16>::new();
    let (mut poller, telemetry) = fc_link.wire_with(rx, tx, FcLinkConfig::default());
    let commander = AutotuneHold::new(
        ConstantCommander::new(Command::default()),
        AutotuneHoldConfig::default(),
    )
    .expect("valid hold config");
    let mut flight_loop = FlightLoop::new(
        commander,
        NullVehicle::new(),
        CopterGuidance::new(CopterGuidanceConfig::default()),
        CopterStabilizer::new(CopterStabilizerConfig::default()),
        TableMixer::<4>::quad_x(),
        telemetry,
    );
    flight_loop.lend_probe_buffer(Box::leak(Box::default()));
    flight_loop.prime();
    let mut autotune =
        Autotune::new(&StagePlan::copter_design_search(), Envelope::default()).expect("valid plan");

    let (diagnostics, _) = DiagnosticsClient::new(Duration::from_secs(5));
    let (params, _) = ParamClient::new(Duration::from_secs(5));
    let (autotune_client, autotune_calls) = AutotuneClient::new(Duration::from_secs(5));
    let clients = Clients {
        diagnostics,
        params,
        autotune: autotune_client,
    };
    let listener = TcpListener::bind("127.0.0.1:0").expect("binds");
    let addr = listener.local_addr().expect("bound").to_string();
    http::serve(listener, ServedFiles::default(), Some(clients), None).expect("spawns");
    let mut pump = Pump::new(Box::new(MockConnection::default()), BridgeConfig::default())
        .with_autotune(autotune_calls);

    let post = |path: &str| {
        let mut stream = TcpStream::connect(&addr).expect("connects");
        let request = format!("POST {path} HTTP/1.1\r\n\r\n");
        stream.write_all(request.as_bytes()).expect("sends");
        let mut response = String::new();
        stream.read_to_string(&mut response).expect("reads");
        let (head, body) = response.split_once("\r\n\r\n").expect("a head");
        let status = head.lines().next().unwrap_or_default().to_owned();
        (status, body.to_owned())
    };

    let mut buf = [0u8; MAX_FRAME_LEN];
    let mut to_fc = Vec::new();
    thread::scope(|scope| {
        let client = scope.spawn(|| (post("/autotune/start"), post("/autotune/stop")));
        while !client.is_finished() {
            poller.poll(&mut flight_loop).expect("link up");
            lapwing_link::autotune::serve(&mut poller, &mut autotune, &mut flight_loop, 0.004);
            flight_loop.step(TICK);
            while let Some(msg) = companion.recv_message::<Downlink>(&mut buf).expect("valid") {
                pump.on_downlink(&msg, Instant::now());
            }
            pump.step(Instant::now(), &mut to_fc);
            for msg in to_fc.drain(..) {
                companion.send_message(&msg, &mut buf).expect("room");
            }
            thread::sleep(Duration::from_micros(200));
        }
        let (start, stop) = client.join().expect("the client ran");
        check!(
            start
                == (
                    "HTTP/1.1 200 OK".to_owned(),
                    r#"{"Refused":"NotArmed"}"#.to_owned()
                )
        );
        check!(stop == ("HTTP/1.1 200 OK".to_owned(), r#""Idle""#.to_owned()));
    });
}
