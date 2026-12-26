use std::io::{Read, Write};
use std::net::{TcpListener, TcpStream};
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread;

use assert2::{assert, check};
use lapwing::guidance::copter::{CopterGuidance, CopterGuidanceConfig};
use lapwing::mixers::TableMixer;
use lapwing::params::Params;
use lapwing::stabilizers::copter::{CopterStabilizer, CopterStabilizerConfig};
use lapwing::testing::{ConstantCommander, NullVehicle};
use lapwing::{Command, FlightLoop};
use lapwing_link::diagnostics::DiagnosticsRequest;
use lapwing_link::fc::FcLink;
use lapwing_link::loopback::Loopback;
use lapwing_link::{Downlink, MAX_FRAME_LEN, RecvMessage, SendMessage};
use lapwing_mavlink::testing::MockConnection;
use mavlink::common::{MavMessage, MavParamType};
use serde_json::{Value, json};

use super::*;
use crate::BridgeConfig;
use crate::autotune_calls::AutotuneClient;
use crate::bridge::Bridge;
use crate::diagnostics::DiagnosticsClient;
use crate::http::{self, Clients, ServedFiles};
use crate::pump::Pump;
use crate::test_support::{GCS, heartbeat, param, param_value_of, request_list, set};

const TIMEOUT: Duration = Duration::from_secs(2);

/// The call setting `sets`, armed or not.
fn call(sets: &[(&str, f32)]) -> SetCall {
    SetCall {
        sets: sets
            .iter()
            .map(|&(name, value)| (name.try_into().expect("fits"), value))
            .collect(),
        require_disarmed: false,
    }
}

/// A service with `sets` started at `now`.
fn started(sets: &[(&str, f32)], now: Instant) -> ParamCalls {
    let mut calls = ParamCalls::new(TIMEOUT);
    calls.start(call(sets), false, now).expect("idle");
    calls
}

/// A service with `sets` started at `now` and every write sent.
fn written(sets: &[(&str, f32)], now: Instant) -> ParamCalls {
    let mut calls = started(sets, now);
    let mut out = Outbox::default();
    for (i, _) in (0u32..).zip(sets) {
        calls.poll(now + SEND_INTERVAL * i, &mut out);
    }
    check!(out.to_fc.len() == sets.len());
    calls
}

/// The flight controller reports `name` at `value`.
fn report(calls: &mut ParamCalls, name: &str, value: f32, out: &mut Outbox) {
    calls.on_param(&param(name, value, 0, 9), out);
}

fn outcomes(entries: &[(&str, f32, f32)]) -> Outcomes {
    entries
        .iter()
        .map(|&(name, sent, echo)| (name.to_owned(), Outcome { sent, echo }))
        .collect()
}

#[test]
fn reads_a_body_in_its_order() {
    let parsed = SetCall::parse("", br#"{"B": 1, "A": -2.5, "SIXTEEN_BYTES_OK": 1e-3}"#);
    check!(parsed == Ok(call(&[("B", 1.0), ("A", -2.5), ("SIXTEEN_BYTES_OK", 1e-3)])));
    let guarded = SetCall::parse("require=disarmed", br#"{"A": 1}"#).expect("valid");
    check!(guarded.require_disarmed);
}

#[test]
fn refuses_a_body_or_query_it_cant_take_saying_why() {
    let many: Vec<_> = (0..=MAX_SETS).map(|i| format!("\"P{i}\": 1")).collect();
    let many = format!("{{{}}}", many.join(","));
    // (case, query, body, part of the reason)
    let cases = [
        ("empty body", "", "", "JSON object"),
        ("no params", "", "{}", "names no param"),
        ("not an object", "", "[1]", r#"{"NAME": 1.5}"#),
        ("cut short", "", r#"{"A": 1"#, "JSON object"),
        ("trailing text", "", r#"{"A": 1} x"#, "JSON object"),
        ("twice", "", r#"{"A": 1, "B": 1, "A": 2}"#, "A is set twice"),
        (
            "twice, escaped",
            "",
            r#"{"A": 1, "\u0041": 2}"#,
            "A is set twice",
        ),
        ("no name", "", r#"{"": 1}"#, "1 to 16 bytes"),
        (
            "17 bytes",
            "",
            r#"{"SEVENTEEN_BYTES_X": 1}"#,
            "1 to 16 bytes",
        ),
        ("a string", "", r#"{"A": "1"}"#, "A: \"1\" isn't a number"),
        ("null", "", r#"{"A": null}"#, "A: null isn't a number"),
        ("NaN", "", r#"{"A": NaN}"#, "JSON object"),
        ("past f64", "", r#"{"A": 1e999}"#, "JSON object"),
        ("past f32", "", r#"{"A": 3.5e38}"#, "an f32 holds"),
        (
            "past f32, negative",
            "",
            r#"{"A": -3.5e38}"#,
            "an f32 holds",
        ),
        ("too many", "", &many, "at most 16"),
        (
            "mistyped condition",
            "require=disarm",
            r#"{"A": 1}"#,
            "only ?require=disarmed",
        ),
    ];
    for (case, query, body, why) in cases {
        let refused = SetCall::parse(query, body.as_bytes());
        check!(refused.is_err_and(|e| e.contains(why)), "{case}");
    }
    // The largest call is taken.
    let most: Vec<_> = (0..MAX_SETS).map(|i| format!("\"P{i}\": 1")).collect();
    check!(SetCall::parse("", format!("{{{}}}", most.join(",")).as_bytes()).is_ok());
}

/// Every `f32` survives both ways, printed as its shortest decimal or widened to `f64`.
#[test]
fn values_survive_json_bit_for_bit() {
    let sampled = (0..=u32::MAX).step_by(104_729).map(f32::from_bits);
    let edges = [
        0.1,
        -0.0,
        f32::MAX,
        f32::MIN,
        f32::MIN_POSITIVE,
        1e-45,
        16_777_216.0,
    ];
    for value in sampled.chain(edges).filter(|v| v.is_finite()) {
        for text in [json_text(&value), json_text(&f64::from(value))] {
            let parsed = SetCall::parse("", format!(r#"{{"A": {text}}}"#).as_bytes());
            let got = parsed.map(|call| call.sets[0].1.to_bits());
            assert!(got == Ok(value.to_bits()), "{text}");
        }
        // The reply's numbers, as a client reads them.
        let reply = json_text(&Outcome {
            sent: value,
            echo: value,
        });
        let reply: Value = serde_json::from_str(&reply).expect("JSON");
        let echo = reply["echo"].as_f64().map(|echo| (echo as f32).to_bits());
        assert!(echo == Some(value.to_bits()));
    }
}

fn json_text(value: &impl Serialize) -> String {
    serde_json::to_string(value).expect("serializes")
}

#[test]
fn answers_once_every_param_is_echoed_as_sent() {
    let now = Instant::now();
    let mut calls = written(&[("A", 1.0), ("B", 2.0)], now);
    let mut out = Outbox::default();

    report(&mut calls, "A", 1.0, &mut out);
    report(&mut calls, "OTHER", 2.0, &mut out);
    check!(out.params.is_empty(), "B still waits");
    // Another writer's later value doesn't undo A's acceptance.
    report(&mut calls, "A", 9.0, &mut out);
    report(&mut calls, "B", 2.0, &mut out);

    let expected = outcomes(&[("A", 1.0, 1.0), ("B", 2.0, 2.0)]);
    check!(out.params == [Ok(ParamReply::Set(expected))]);
    calls.poll(now + TIMEOUT, &mut out);
    check!(out.params.len() == 1, "answered once");
    check!(calls.start(call(&[("A", 1.0)]), false, now).is_ok());
}

/// A listing or a ground station's write reports another value before this call's echo.
#[test]
fn another_value_first_isnt_a_rejection() {
    let now = Instant::now();
    let mut calls = written(&[("A", 1.0)], now);
    let mut out = Outbox::default();

    report(&mut calls, "A", 0.5, &mut out);
    calls.poll(now + TIMEOUT - Duration::from_millis(1), &mut out);
    check!(out.params.is_empty());
    report(&mut calls, "A", 1.0, &mut out);
    check!(out.params == [Ok(ParamReply::Set(outcomes(&[("A", 1.0, 1.0)])))]);
}

/// A listing or a ground station's write may report the very value a call is about to send: the
/// write still goes out, and only a report after it counts.
#[test]
fn a_match_ahead_of_its_write_isnt_an_acceptance() {
    let now = Instant::now();
    let set = |name: &str, value| {
        let name = name.try_into().expect("fits");
        Uplink::Param(ParamRequest::Set { name, value })
    };

    // One param, reported before its write.
    let mut calls = started(&[("A", 1.0)], now);
    let mut out = Outbox::default();
    report(&mut calls, "A", 1.0, &mut out);
    check!(out.params.is_empty());
    calls.poll(now, &mut out);
    check!(out.to_fc == [set("A", 1.0)]);

    // Two, the second reported between their writes.
    let mut calls = started(&[("A", 1.0), ("B", 2.0)], now);
    let mut out = Outbox::default();
    calls.poll(now, &mut out);
    report(&mut calls, "B", 2.0, &mut out);
    report(&mut calls, "A", 1.0, &mut out);
    check!(out.params.is_empty(), "B isn't written yet");
    calls.poll(now + SEND_INTERVAL, &mut out);
    check!(out.to_fc == [set("A", 1.0), set("B", 2.0)]);
    check!(out.params.is_empty(), "B's echo is still to come");
    report(&mut calls, "B", 2.0, &mut out);
    let expected = outcomes(&[("A", 1.0, 1.0), ("B", 2.0, 2.0)]);
    check!(out.params == [Ok(ParamReply::Set(expected))]);
}

#[test]
fn at_the_timeout_other_values_are_rejections_and_silence_fails_the_call() {
    type Reports = &'static [(&'static str, f32)];
    // (case, the params reported, whether every param was answered)
    let cases: [(&str, Reports, bool); 3] = [
        ("one rejected", &[("A", 1.0), ("B", 0.5)], true),
        ("one silent", &[("A", 1.0)], false),
        ("both silent", &[], false),
    ];
    for (case, reports, answered) in cases {
        let now = Instant::now();
        let mut calls = written(&[("A", 1.0), ("B", 2.0)], now);
        let mut out = Outbox::default();
        for &(name, value) in reports {
            report(&mut calls, name, value, &mut out);
        }
        check!(out.params.is_empty(), "{case}");
        calls.poll(now + TIMEOUT, &mut out);

        let sent = |name: &str| if name == "A" { 1.0 } else { 2.0 };
        let reported: Vec<_> = reports.iter().map(|&(n, v)| (n, sent(n), v)).collect();
        let outcomes = outcomes(&reported);
        let expected = if answered {
            Ok(ParamReply::Set(outcomes))
        } else {
            let silent = ["A", "B"]
                .into_iter()
                .filter(|n| !outcomes.contains_key(*n));
            let unanswered = silent.map(str::to_owned).collect();
            Err(ParamCallError::Timeout(
                TIMEOUT,
                Partial {
                    outcomes,
                    unanswered,
                },
            ))
        };
        check!(out.params == [expected], "{case}");
    }
}

/// -0.0 equals 0.0, but a caller comparing bits must not be told it was taken.
#[test]
fn acceptance_compares_bits() {
    // (sent, echo, accepted)
    for (sent, echo, accepted) in [(0.0, -0.0, false), (-0.0, -0.0, true)] {
        let outcome = Outcome { sent, echo };
        check!(outcome.accepted() == accepted, "{outcome:?}");
    }
}

/// The ARK FPV drains its 7-frame queue every 4 ms tick; a burst of writes would overflow it.
#[test]
fn spaces_a_calls_writes_in_their_order() {
    let now = Instant::now();
    let sets: Vec<_> = (0..MAX_SETS).map(|i| (format!("P{i}"), i as f32)).collect();
    let sets: Vec<_> = sets.iter().map(|(n, v)| (n.as_str(), *v)).collect();
    let mut calls = started(&sets, now);
    let mut sent = Vec::new();
    for step in 0..1_000 {
        let at = Duration::from_micros(step * 100);
        let mut out = Outbox::default();
        calls.poll(now + at, &mut out);
        sent.extend(out.to_fc.into_iter().map(|uplink| (at, uplink)));
    }
    let expected: Vec<_> = (0u32..)
        .zip(&sets)
        .map(|(i, &(name, value))| {
            let name = name.try_into().expect("fits");
            let set = Uplink::Param(ParamRequest::Set { name, value });
            (SEND_INTERVAL * i, set)
        })
        .collect();
    check!(sent == expected);
}

/// A bridge whose flight controller is up, `armed` or not, with `A` = 1.0 cached.
fn bridge(armed: bool, now: Instant) -> Bridge {
    let mut bridge = Bridge::new(BridgeConfig::default());
    let mut out = Outbox::default();
    bridge.on_downlink(&heartbeat(armed), now, &mut out);
    bridge.on_downlink(&Downlink::Param(param("A", 1.0, 0, 2)), now, &mut out);
    bridge
}

#[test]
fn refuses_a_call_with_no_flight_controller_while_armed_or_beside_another() {
    let now = Instant::now();
    let set_a = ParamCall::Set(call(&[("A", 1.0)]));
    let guarded = ParamCall::Set(SetCall {
        require_disarmed: true,
        ..call(&[("A", 1.0)])
    });

    let mut silent = Bridge::new(BridgeConfig::default());
    for call in [ParamCall::List, set_a.clone()] {
        let answer = silent.request_params(call, now);
        check!(answer == Some(Err(ParamCallError::NoFlightController)));
    }

    let mut armed = bridge(true, now);
    check!(armed.request_params(guarded.clone(), now) == Some(Err(ParamCallError::Armed)));
    check!(armed.request_params(set_a.clone(), now).is_none());

    let mut disarmed = bridge(false, now);
    check!(disarmed.request_params(guarded, now).is_none());
    check!(disarmed.request_params(set_a, now) == Some(Err(ParamCallError::Busy)));
}

#[test]
fn lists_the_params_held_and_whether_thats_all() {
    let now = Instant::now();
    let mut bridge = bridge(false, now);
    let mut listing = || {
        let answer = bridge.request_params(ParamCall::List, now);
        let Some(Ok(reply)) = answer else {
            panic!("expected a listing, got {answer:?}");
        };
        let held: Value = serde_json::from_str(&json_text(&reply)).expect("JSON");
        bridge.on_downlink(
            &Downlink::Param(crate::test_support::param_with_default("B", 2.0, 0.5, 1, 2)),
            now,
            &mut Outbox::default(),
        );
        held
    };
    let a = json!({"value": 1.0, "default": null, "index": 0});
    let b = json!({"value": 2.0, "default": 0.5, "index": 1});
    check!(listing() == json!({"complete": false, "params": {"A": a}}));
    check!(listing() == json!({"complete": true, "params": {"A": a, "B": b}}));
}

/// A flight controller back after a silence may have restarted with the old values: what it lists
/// answers nothing sent before.
#[test]
fn a_flight_controller_back_mid_call_leaves_the_rest_unknown() {
    let start = Instant::now();
    let mut bridge = bridge(false, start);
    let mut out = Outbox::default();
    // Silent almost to its timeout when the call starts, gone and back before the call's.
    let called = start + Duration::from_millis(2_900);
    let sets = call(&[("A", 2.0), ("B", 3.0), ("C", 4.0)]);
    check!(
        bridge
            .request_params(ParamCall::Set(sets), called)
            .is_none()
    );
    for i in 0..3 {
        bridge.poll(called + SEND_INTERVAL * i, &mut out);
    }
    for (name, value) in [("A", 2.0), ("B", 0.5)] {
        bridge.on_downlink(&Downlink::Param(param(name, value, 0, 3)), called, &mut out);
    }
    let back = called + Duration::from_millis(500);
    bridge.on_downlink(&heartbeat(false), back, &mut out);

    let partial = Partial {
        outcomes: outcomes(&[("A", 2.0, 2.0)]),
        unanswered: vec!["B".to_owned(), "C".to_owned()],
    };
    check!(out.params == [Err(ParamCallError::FcReappeared(partial))]);
}

/// Saving is the caller's: a set call never starts the autosave.
#[test]
fn saves_nothing_it_set() {
    let start = Instant::now();
    let mut bridge = bridge(false, start);
    let mut out = Outbox::default();
    let sets = ParamCall::Set(call(&[("A", 2.0)]));
    check!(bridge.request_params(sets, start).is_none());
    for step in 0..50 {
        let now = start + Duration::from_millis(step * 100);
        bridge.on_downlink(&heartbeat(false), now, &mut out);
        bridge.on_downlink(&Downlink::Param(param("A", 2.0, 0, 2)), now, &mut out);
        bridge.poll(now, &mut out);
    }
    check!(out.params.len() == 1, "answered");
    let save = Uplink::Diagnostics(DiagnosticsRequest::SaveParams);
    check!(!out.to_fc.contains(&save));
}

/// Runs `client` against the whole path: the HTTP server, the pump serving `gcs`, and a
/// flight controller's link stack, flight loop, and param server over a loopback. `fc_up`
/// false silences the flight controller. Returns `STAB_ATT_AMAX_X` as the flight controller
/// ends up storing it.
fn end_to_end(gcs: &MockConnection, fc_up: &AtomicBool, client: impl FnOnce(&str) + Send) -> f32 {
    const TICK: Duration = Duration::from_millis(4);
    let loopback = Loopback::<64>::new();
    let (mut companion, fc_end) = loopback.split();
    let (rx, tx) = fc_end.into_halves();
    // Sized as the board's and the SITL examples' are.
    let mut fc_link = FcLink::<32, 16>::new();
    let (mut poller, telemetry) = fc_link.wire(rx, tx);
    let mut flight_loop = FlightLoop::new(
        ConstantCommander::new(Command::default()),
        NullVehicle::new(),
        CopterGuidance::new(CopterGuidanceConfig::default()),
        CopterStabilizer::new(CopterStabilizerConfig::default()),
        TableMixer::<4>::quad_x(),
        telemetry,
    );
    poller.snapshot_defaults(&flight_loop);
    flight_loop.prime();

    let (diagnostics, diagnostics_calls) = DiagnosticsClient::new(Duration::from_secs(5));
    let (params, param_calls) = ParamClient::new(Duration::from_secs(5));
    let clients = Clients {
        diagnostics,
        params,
        autotune: AutotuneClient::new(Duration::from_secs(2)).0,
    };
    let listener = TcpListener::bind("127.0.0.1:0").expect("binds");
    let addr = listener.local_addr().expect("bound").to_string();
    http::serve(listener, ServedFiles::default(), Some(clients), None).expect("spawns");
    let mut pump = Pump::new(Box::new(gcs.clone()), BridgeConfig::default())
        .with_diagnostics(diagnostics_calls)
        .with_params(param_calls);

    let mut buf = [0u8; MAX_FRAME_LEN];
    let mut to_fc = Vec::new();
    thread::scope(|scope| {
        let client = scope.spawn(|| client(&addr));
        while !client.is_finished() {
            if fc_up.load(Ordering::Relaxed) {
                poller.poll(&mut flight_loop).expect("link up");
                flight_loop.step(TICK);
            }
            while let Some(msg) = companion.recv_message::<Downlink>(&mut buf).expect("valid") {
                pump.on_downlink(&msg, Instant::now());
            }
            pump.step(Instant::now(), &mut to_fc);
            for msg in to_fc.drain(..) {
                // Full while the flight controller is silent: lost, as on a real link.
                let _ = companion.send_message(&msg, &mut buf);
            }
            thread::sleep(Duration::from_micros(200));
        }
    });
    flight_loop.param("STAB_ATT_AMAX_X").expect("exists")
}

/// The status line and JSON body of `method` on `target` with `body`.
fn request(addr: &str, method: &str, target: &str, body: &str) -> (String, Value) {
    let mut stream = TcpStream::connect(addr).expect("connects");
    let length = body.len();
    let request = format!("{method} {target} HTTP/1.1\r\nContent-Length: {length}\r\n\r\n{body}");
    stream.write_all(request.as_bytes()).expect("sends");
    let mut response = String::new();
    stream.read_to_string(&mut response).expect("reads");
    let (head, body) = response.split_once("\r\n\r\n").expect("a head");
    let status = head.lines().next().unwrap_or_default();
    let status = status.trim_start_matches("HTTP/1.1 ").to_owned();
    (status, serde_json::from_str(body).expect("JSON"))
}

/// `GET /params` once the listing is complete.
fn complete_listing(addr: &str) -> Value {
    for _ in 0..5_000 {
        let (status, listing) = request(addr, "GET", "/params", "");
        if status == "200 OK" && listing["complete"] == true {
            return listing;
        }
        thread::sleep(Duration::from_millis(1));
    }
    panic!("the listing never completed");
}

#[test]
fn sets_and_reads_flight_controller_params_over_http() {
    let gcs = MockConnection::default();
    let stored = end_to_end(&gcs, &AtomicBool::new(true), |addr| {
        let before = complete_listing(addr);
        let imax = before["params"]["STAB_RATE_IMAX"]["value"].clone();
        let default = before["params"]["STAB_ATT_AMAX_X"]["default"].clone();
        check!(default.is_number());

        // Stored in radians, so only the echo carries the degrees sent exactly; one rejected.
        let body = r#"{"STAB_ATT_AMAX_X": 30.1, "STAB_RATE_IMAX": -1}"#;
        let (status, reply) = request(addr, "POST", "/params?require=disarmed", body);
        check!(status == "200 OK");
        let expected = json!({
            "STAB_ATT_AMAX_X": {"sent": 30.1, "echo": 30.1, "accepted": true},
            "STAB_RATE_IMAX": {"sent": -1.0, "echo": imax, "accepted": false},
        });
        check!(reply == expected);

        let (_, after) = request(addr, "GET", "/params", "");
        let param = &after["params"]["STAB_ATT_AMAX_X"];
        check!(param["value"] == 30.1);
        check!(param["default"] == default);
    });
    check!((stored - 30.1).abs() < 1e-4);
    // QGC sees the change too.
    let sent = gcs.sent();
    let shown = |(_, msg): &(_, MavMessage)| param_value_of(msg);
    check!(
        sent.iter()
            .filter_map(shown)
            .any(|(name, value, ..)| name == "STAB_ATT_AMAX_X" && value == 30.1)
    );
}

#[test]
fn names_the_params_the_flight_controller_never_answered() {
    let stored = end_to_end(&MockConnection::default(), &AtomicBool::new(true), |addr| {
        complete_listing(addr);
        let body = r#"{"NO_SUCH_PARAM": 1, "STAB_ATT_AMAX_X": 30}"#;
        let (status, reply) = request(addr, "POST", "/params", body);
        check!(status == "504 Gateway Timeout");
        let expected = json!({
            "error": "no echo within 2000 ms for NO_SUCH_PARAM",
            "unanswered": ["NO_SUCH_PARAM"],
            "params": {"STAB_ATT_AMAX_X": {"sent": 30.0, "echo": 30.0, "accepted": true}},
        });
        check!(reply == expected);
    });
    check!((stored - 30.0).abs() < 1e-4, "the known param is set");
}

#[test]
fn a_flight_controller_gone_mid_call_leaves_every_param_unanswered() {
    let fc_up = AtomicBool::new(true);
    end_to_end(&MockConnection::default(), &fc_up, |addr| {
        complete_listing(addr);
        fc_up.store(false, Ordering::Relaxed);
        // Let a tick under way end, so nothing answers.
        thread::sleep(Duration::from_millis(50));
        let body = r#"{"STAB_ATT_AMAX_X": 30}"#;
        let (status, reply) = request(addr, "POST", "/params", body);
        check!(status == "504 Gateway Timeout");
        check!(reply["unanswered"] == json!(["STAB_ATT_AMAX_X"]));
        check!(reply["params"] == json!({}));
    });
}

/// The largest call goes through beside QGC listing every param and writing one of them, and
/// QGC gets its listing and its echo.
#[test]
fn a_full_call_and_qgcs_traffic_both_get_through() {
    let gcs = MockConnection::default();
    let qgc = gcs.clone();
    end_to_end(&gcs, &AtomicBool::new(true), move |addr| {
        let listing = complete_listing(addr);
        let params = listing["params"].as_object().expect("an object");
        // Each at its own value: taken, whatever its range.
        let sets: Vec<_> = params.iter().take(MAX_SETS).collect();
        let body: Vec<_> = sets
            .iter()
            .map(|(name, param)| format!("\"{name}\": {}", param["value"]))
            .collect();
        let body = format!("{{{}}}", body.join(", "));

        let contested = sets[0].0.as_str();
        let value = sets[0].1["value"].as_f64().expect("a number") as f32 * 1.01;
        let already = qgc.sent().len();
        let real32 = MavParamType::MAV_PARAM_TYPE_REAL32;
        qgc.push_received(GCS, request_list());
        qgc.push_received(GCS, MavMessage::PARAM_SET(set(contested, value, real32)));
        let (status, reply) = request(addr, "POST", "/params", &body);
        check!(status == "200 OK");
        let reply = reply.as_object().expect("an object");
        check!(reply.len() == MAX_SETS);
        check!(reply.values().all(|outcome| outcome["accepted"] == true));

        // Wait out the listing, then count what QGC got.
        let shown = || {
            let sent = qgc.sent();
            let values = sent[already..]
                .iter()
                .filter_map(|(_, m)| param_value_of(m));
            values.collect::<Vec<_>>()
        };
        let listed = || {
            let shown = shown();
            (0..params.len()).all(|i| shown.iter().any(|p| usize::from(p.2) == i))
        };
        for _ in 0..5_000 {
            if listed() {
                break;
            }
            thread::sleep(Duration::from_millis(1));
        }
        check!(listed(), "QGC's listing arrives whole");
        let echoed = shown().iter().any(|p| p.0 == contested && p.1 == value);
        check!(echoed, "QGC's write is echoed to it");
    });
}
