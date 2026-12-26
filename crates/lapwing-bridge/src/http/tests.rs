use assert2::check;

use super::*;
use crate::param_calls::{ParamReply, Partial};

/// A server on an ephemeral localhost port with one file at `/1/a.json`; returns its address.
fn server() -> String {
    let listener = TcpListener::bind("127.0.0.1:0").expect("binds");
    let addr = listener.local_addr().expect("bound").to_string();
    serve(
        listener,
        ServedFiles::new(vec![("/1/a.json".into(), br#"{"a":1}"#.to_vec())]),
        None,
        None,
    )
    .expect("spawns");
    addr
}

/// Sends `request` raw and returns the whole response.
fn exchange(addr: &str, request: &str) -> String {
    let mut stream = TcpStream::connect(addr).expect("connects");
    stream.write_all(request.as_bytes()).expect("sends");
    let mut response = String::new();
    stream
        .read_to_string(&mut response)
        .expect("reads to close");
    response
}

#[test]
fn serves_listed_paths_and_refuses_everything_else() {
    let addr = server();
    // (case, request, expected status line, expected body)
    let cases = [
        (
            "listed file",
            "GET /1/a.json HTTP/1.1\r\nHost: x\r\nAccept: */*\r\n\r\n",
            "HTTP/1.1 200 OK",
            r#"{"a":1}"#,
        ),
        (
            "another CRC's path",
            "GET /2/a.json HTTP/1.1\r\n\r\n",
            "HTTP/1.1 404 Not Found",
            r#"{"error":"no /2/a.json here"}"#,
        ),
        (
            "not GET",
            "POST /1/a.json HTTP/1.1\r\n\r\n",
            "HTTP/1.1 405 Method Not Allowed",
            r#"{"error":"this path takes GET"}"#,
        ),
        (
            "garbage",
            "\r\n\r\n",
            "HTTP/1.1 405 Method Not Allowed",
            r#"{"error":"this path takes GET"}"#,
        ),
    ];
    // One server for every row: it keeps answering after each response closes.
    for (case, request, status, body) in cases {
        let response = exchange(&addr, request);
        let (head, got_body) = response.split_once("\r\n\r\n").expect("a head");
        check!(head.lines().next() == Some(status), "{case}");
        check!(
            head.contains(&format!("Content-Length: {}", body.len())),
            "{case}"
        );
        check!(head.contains("Connection: close"), "{case}");
        check!(got_body == body, "{case}");
    }
}

/// A server with no files and a diagnostics client whose pump answers each request with
/// `answer`; returns its address.
fn diagnostics_server(
    answer: impl Fn(DiagnosticsRequest) -> DiagnosticsAnswer + Send + 'static,
) -> String {
    let (diagnostics, calls) = DiagnosticsClient::new(Duration::from_secs(2));
    let (params, _) = ParamClient::new(Duration::from_secs(2));
    let clients = Clients {
        diagnostics,
        params,
        autotune: AutotuneClient::new(Duration::from_secs(2)).0,
    };
    thread::spawn(move || {
        for call in calls {
            let _ = call.answer.send(answer(call.request));
        }
    });
    let listener = TcpListener::bind("127.0.0.1:0").expect("binds");
    let addr = listener.local_addr().expect("bound").to_string();
    serve(listener, ServedFiles::default(), Some(clients), None).expect("spawns");
    addr
}

/// The status line and body of `request`'s response.
fn status_and_body(addr: &str, request: &str) -> (String, String) {
    let response = exchange(addr, request);
    let (head, body) = response.split_once("\r\n\r\n").expect("a head");
    let status = head.lines().next().unwrap_or_default().to_owned();
    check!(head.contains("Content-Type: application/json"));
    (status, body.to_owned())
}

#[test]
fn serves_each_diagnostics_route_with_its_request_and_method() {
    use lapwing_link::diagnostics::{
        DiagnosticsReply, FlightLogStatus, RawSensors, RebootReply, StageTiming, StoreReply,
    };

    // The pump echoes the request it got, so each route shows which it sent.
    let addr = diagnostics_server(|request| {
        Ok(match request {
            DiagnosticsRequest::Health => DiagnosticsReply::CrashReport(None),
            DiagnosticsRequest::CrashReport => DiagnosticsReply::Reboot(RebootReply::Accepted),
            DiagnosticsRequest::RawSensors => DiagnosticsReply::RawSensors(RawSensors::default()),
            DiagnosticsRequest::Reboot { to_bootloader } => {
                DiagnosticsReply::Reboot(if to_bootloader {
                    RebootReply::Unsupported
                } else {
                    RebootReply::RefusedArmed
                })
            }
            DiagnosticsRequest::ParamStore => DiagnosticsReply::ParamStore(None),
            DiagnosticsRequest::SaveParams => DiagnosticsReply::SaveParams(StoreReply::Started),
            DiagnosticsRequest::EraseParams => DiagnosticsReply::EraseParams(StoreReply::Busy),
            DiagnosticsRequest::FlightLog => {
                DiagnosticsReply::FlightLog(FlightLogStatus::unsupported())
            }
            DiagnosticsRequest::StageTiming => DiagnosticsReply::StageTiming(None),
            DiagnosticsRequest::StageTimingReset => {
                DiagnosticsReply::StageTiming(Some(StageTiming {
                    ticks: 7,
                    ..StageTiming::default()
                }))
            }
        })
    });
    // (case, request, expected status line, expected body)
    let cases = [
        (
            "health",
            "GET /diagnostics/health HTTP/1.1\r\n\r\n",
            "HTTP/1.1 200 OK",
            r#"{"CrashReport":null}"#,
        ),
        (
            "crash",
            "GET /diagnostics/crash HTTP/1.1\r\n\r\n",
            "HTTP/1.1 200 OK",
            r#"{"Reboot":"Accepted"}"#,
        ),
        (
            "raw sensors",
            "GET /diagnostics/raw-sensors HTTP/1.1\r\n\r\n",
            "HTTP/1.1 200 OK",
            r#"{"RawSensors":{"mag_ut":null,"specific_force_mps2":null,"gyro_radps":null,"baro_altitude_m":null,"gnss":null}}"#,
        ),
        (
            "reboot",
            "POST /diagnostics/reboot HTTP/1.1\r\nContent-Length: 0\r\n\r\n",
            "HTTP/1.1 200 OK",
            r#"{"Reboot":"RefusedArmed"}"#,
        ),
        (
            "dfu",
            "POST /diagnostics/dfu HTTP/1.1\r\n\r\n",
            "HTTP/1.1 200 OK",
            r#"{"Reboot":"Unsupported"}"#,
        ),
        (
            "param store",
            "GET /diagnostics/params HTTP/1.1\r\n\r\n",
            "HTTP/1.1 200 OK",
            r#"{"ParamStore":null}"#,
        ),
        (
            "param save",
            "POST /diagnostics/params/save HTTP/1.1\r\n\r\n",
            "HTTP/1.1 200 OK",
            r#"{"SaveParams":"Started"}"#,
        ),
        (
            "param erase",
            "POST /diagnostics/params/erase HTTP/1.1\r\n\r\n",
            "HTTP/1.1 200 OK",
            r#"{"EraseParams":"Busy"}"#,
        ),
        (
            "flight log",
            "GET /diagnostics/log HTTP/1.1\r\n\r\n",
            "HTTP/1.1 200 OK",
            r#"{"FlightLog":{"state":"Unsupported","file_number":null,"bytes_written":0,"frames_dropped":0,"write_errors":0,"ring_high_water_bytes":0,"ring_capacity_bytes":0,"longest_write_ms":0,"longest_create_ms":0}}"#,
        ),
        (
            "stage timing",
            "GET /diagnostics/stages HTTP/1.1\r\n\r\n",
            "HTTP/1.1 200 OK",
            r#"{"StageTiming":null}"#,
        ),
        (
            "stage timing reset",
            "POST /diagnostics/stages/reset HTTP/1.1\r\n\r\n",
            "HTTP/1.1 200 OK",
            r#"{"StageTiming":{"ticks":7,"worst_tick_us":0,"stages":[],"estimate_parts":[]}}"#,
        ),
        (
            "stage timing reset fetched",
            "GET /diagnostics/stages/reset HTTP/1.1\r\n\r\n",
            "HTTP/1.1 405 Method Not Allowed",
            r#"{"error":"this path takes POST"}"#,
        ),
        (
            "param save fetched",
            "GET /diagnostics/params/save HTTP/1.1\r\n\r\n",
            "HTTP/1.1 405 Method Not Allowed",
            r#"{"error":"this path takes POST"}"#,
        ),
        (
            "health posted",
            "POST /diagnostics/health HTTP/1.1\r\n\r\n",
            "HTTP/1.1 405 Method Not Allowed",
            r#"{"error":"this path takes GET"}"#,
        ),
        (
            "reboot fetched",
            "GET /diagnostics/reboot HTTP/1.1\r\n\r\n",
            "HTTP/1.1 405 Method Not Allowed",
            r#"{"error":"this path takes POST"}"#,
        ),
        (
            "unknown diagnostics",
            "GET /diagnostics/other HTTP/1.1\r\n\r\n",
            "HTTP/1.1 404 Not Found",
            r#"{"error":"no /diagnostics/other here"}"#,
        ),
    ];
    for (case, request, status, body) in cases {
        let (got_status, got_body) = status_and_body(&addr, request);
        check!(got_status == status, "{case}");
        check!(got_body == body, "{case}");
    }
}

#[test]
fn diagnostics_errors_are_http_errors_with_why() {
    // (error, expected status line)
    let cases = [
        (
            DiagnosticsError::NoFlightController,
            "HTTP/1.1 503 Service Unavailable",
        ),
        (
            DiagnosticsError::BridgeStopped,
            "HTTP/1.1 503 Service Unavailable",
        ),
        (DiagnosticsError::Busy, "HTTP/1.1 409 Conflict"),
        (DiagnosticsError::RecentTimeout, "HTTP/1.1 409 Conflict"),
        (
            DiagnosticsError::Timeout(Duration::from_secs(2)),
            "HTTP/1.1 504 Gateway Timeout",
        ),
    ];
    for (error, status) in cases {
        let addr = diagnostics_server(move |_| Err(error));
        let (got_status, body) = status_and_body(&addr, "GET /diagnostics/health HTTP/1.1\r\n\r\n");
        check!(got_status == status, "{error:?}");
        let json: serde_json::Value = serde_json::from_str(&body).expect("JSON");
        check!(json["error"] == error.to_string(), "{error:?}");
    }
}

#[test]
fn without_clients_their_paths_are_not_found() {
    let addr = server();
    for path in ["/diagnostics/health", "/params"] {
        let (status, _) = status_and_body(&addr, &format!("GET {path} HTTP/1.1\r\n\r\n"));
        check!(status == "HTTP/1.1 404 Not Found", "{path}");
    }
}

/// A server whose pump answers each autotune request with `answer`; returns its address.
fn autotune_server(answer: impl Fn(AutotuneRequest) -> AutotuneAnswer + Send + 'static) -> String {
    let (diagnostics, _) = DiagnosticsClient::new(Duration::from_secs(2));
    let (params, _) = ParamClient::new(Duration::from_secs(2));
    let (autotune, calls) = AutotuneClient::new(Duration::from_secs(2));
    thread::spawn(move || {
        for call in calls {
            let _ = call.answer.send(answer(call.request));
        }
    });
    let listener = TcpListener::bind("127.0.0.1:0").expect("binds");
    let addr = listener.local_addr().expect("bound").to_string();
    let clients = Clients {
        diagnostics,
        params,
        autotune,
    };
    serve(listener, ServedFiles::default(), Some(clients), None).expect("spawns");
    addr
}

#[test]
fn serves_each_autotune_route_with_its_request_and_method() {
    use lapwing_link::autotune::AutotuneProgress;
    use lapwing_link::lapwing::tuning::autotune::StartError;

    // The pump answers each request differently, so each route shows which it sent.
    let addr = autotune_server(|request| match request {
        AutotuneRequest::Start => Ok(AutotuneProgress::Refused(StartError::NotArmed)),
        AutotuneRequest::Stop => Ok(AutotuneProgress::Reverted),
    });
    // (case, request, expected status line, expected body)
    let cases = [
        (
            "start",
            "POST /autotune/start HTTP/1.1\r\n\r\n",
            "HTTP/1.1 200 OK",
            r#"{"Refused":"NotArmed"}"#,
        ),
        (
            "stop",
            "POST /autotune/stop HTTP/1.1\r\n\r\n",
            "HTTP/1.1 200 OK",
            r#""Reverted""#,
        ),
        (
            "start by GET",
            "GET /autotune/start HTTP/1.1\r\n\r\n",
            "HTTP/1.1 405 Method Not Allowed",
            r#"{"error":"this path takes POST"}"#,
        ),
    ];
    for (case, request, status, body) in cases {
        check!(
            status_and_body(&addr, request) == (status.to_owned(), body.to_owned()),
            "{case}"
        );
    }
}

#[test]
fn answers_each_autotune_error_with_its_status() {
    let timeout = Duration::from_millis(1_500);
    // (error, expected status line)
    let cases = [
        (
            AutotuneCallError::NoFlightController,
            "HTTP/1.1 503 Service Unavailable",
        ),
        (
            AutotuneCallError::BridgeStopped,
            "HTTP/1.1 503 Service Unavailable",
        ),
        (AutotuneCallError::Busy, "HTTP/1.1 409 Conflict"),
        (
            AutotuneCallError::Timeout(timeout),
            "HTTP/1.1 504 Gateway Timeout",
        ),
    ];
    for (error, status) in cases {
        let addr = autotune_server(move |_| Err(error));
        let (got, body) = status_and_body(&addr, "POST /autotune/start HTTP/1.1\r\n\r\n");
        check!(got == status, "{error:?}");
        let json: serde_json::Value = serde_json::from_str(&body).expect("JSON");
        check!(json["error"] == error.to_string(), "{error:?}");
    }

    // The pump is gone.
    let (diagnostics, _) = DiagnosticsClient::new(timeout);
    let (params, _) = ParamClient::new(timeout);
    let (autotune, _) = AutotuneClient::new(timeout);
    let clients = Clients {
        diagnostics,
        params,
        autotune,
    };
    let listener = TcpListener::bind("127.0.0.1:0").expect("binds");
    let addr = listener.local_addr().expect("bound").to_string();
    serve(listener, ServedFiles::default(), Some(clients), None).expect("spawns");
    let (status, _) = status_and_body(&addr, "POST /autotune/stop HTTP/1.1\r\n\r\n");
    check!(status == "HTTP/1.1 503 Service Unavailable");
}

/// A server whose pump answers each param call with `answer`; returns its address.
fn params_server(answer: impl Fn(ParamCall) -> ParamAnswer + Send + 'static) -> String {
    let (diagnostics, _) = DiagnosticsClient::new(Duration::from_secs(2));
    let (params, calls) = ParamClient::new(Duration::from_secs(2));
    thread::spawn(move || {
        for call in calls {
            let _ = call.answer.send(answer(call.request));
        }
    });
    let listener = TcpListener::bind("127.0.0.1:0").expect("binds");
    let addr = listener.local_addr().expect("bound").to_string();
    let clients = Clients {
        diagnostics,
        params,
        autotune: AutotuneClient::new(Duration::from_secs(2)).0,
    };
    serve(listener, ServedFiles::default(), Some(clients), None).expect("spawns");
    addr
}

#[test]
fn param_routes_refuse_what_they_cant_take_before_asking() {
    let addr = params_server(|call| panic!("asked {call:?}"));
    let past_cap = MAX_REQUEST_BODY + 1;
    // (case, request, expected status line)
    let cases = [
        (
            "no body",
            "POST /params HTTP/1.1\r\n\r\n".to_owned(),
            "HTTP/1.1 400 Bad Request",
        ),
        (
            "a mistyped condition",
            "POST /params?require=disarm HTTP/1.1\r\nContent-Length: 7\r\n\r\n{\"A\":1}".to_owned(),
            "HTTP/1.1 400 Bad Request",
        ),
        (
            "an oversized body",
            format!("POST /params HTTP/1.1\r\nContent-Length: {past_cap}\r\n\r\n"),
            "HTTP/1.1 413 Content Too Large",
        ),
        (
            "a web page's",
            "POST /params HTTP/1.1\r\nOrigin: http://evil.example\r\nContent-Length: 7\r\n\r\n{\"A\":1}"
                .to_owned(),
            "HTTP/1.1 403 Forbidden",
        ),
        (
            "another method",
            "DELETE /params HTTP/1.1\r\n\r\n".to_owned(),
            "HTTP/1.1 405 Method Not Allowed",
        ),
    ];
    for (case, request, status) in cases {
        let response = exchange_half_closed(&addr, &request);
        check!(response.starts_with(status), "{case}: {response}");
    }
}

/// `initial_gains --format params`'s golden output for the test-only sim Quail X4
/// (`airframes/test/sim-quail-x4.params.json`, which the tool's test keeps current) is a call
/// the route takes: every param named once, each
/// a stabilizer param or the hover thrust, within [`MAX_SETS`](crate::param_calls).
#[test]
fn posts_the_initial_gains_params() {
    use lapwing::guidance::copter::CopterGuidanceConfig;
    use lapwing::params::ParamTable;
    use lapwing::stabilizers::copter::CopterStabilizerConfig;

    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../airframes/test/sim-quail-x4.params.json"
    );
    let body = std::fs::read(path).expect("the golden params");
    let names: serde_json::Map<String, serde_json::Value> =
        serde_json::from_slice(&body).expect("a JSON object");
    check!(names.len() <= crate::param_calls::MAX_SETS);
    for name in names.keys() {
        let stabilizer = CopterStabilizerConfig::PARAMS
            .iter()
            .any(|p| p.name() == name);
        let hover = name == "GUID_ALT_HOVER"
            && CopterGuidanceConfig::PARAMS
                .iter()
                .any(|p| p.name() == name);
        check!(stabilizer || hover, "{name}");
    }

    let (asked_tx, asked) = std::sync::mpsc::channel();
    let addr = params_server(move |call| {
        let _ = asked_tx.send(call);
        Ok(ParamReply::Set(Outcomes::new()))
    });
    let request = format!(
        "POST /params?require=disarmed HTTP/1.1\r\nContent-Length: {}\r\n\r\n{}",
        body.len(),
        String::from_utf8_lossy(&body)
    );
    let (status, _) = status_and_body(&addr, &request);
    check!(status == "HTTP/1.1 200 OK");
    let expected = SetCall::parse("require=disarmed", &body).expect("parses");
    check!(asked.recv().ok() == Some(ParamCall::Set(expected)));
}

#[test]
fn param_errors_are_http_errors_with_why() {
    let partial = || Partial {
        outcomes: Outcomes::new(),
        unanswered: vec!["A".into(), "B".into()],
    };
    let timeout = Duration::from_secs(2);
    // (error, expected status line, expected error)
    let cases = [
        (
            ParamCallError::NoFlightController,
            "HTTP/1.1 503 Service Unavailable",
            "no flight controller on the link",
        ),
        (
            ParamCallError::BridgeStopped,
            "HTTP/1.1 503 Service Unavailable",
            "the bridge didn't answer; GET /params shows what was set",
        ),
        (
            ParamCallError::Busy,
            "HTTP/1.1 409 Conflict",
            "another call is setting params",
        ),
        (
            ParamCallError::Armed,
            "HTTP/1.1 409 Conflict",
            "the vehicle is armed",
        ),
        (
            ParamCallError::Timeout(timeout, partial()),
            "HTTP/1.1 504 Gateway Timeout",
            "no echo within 2000 ms for A, B",
        ),
        (
            ParamCallError::FcReappeared(partial()),
            "HTTP/1.1 504 Gateway Timeout",
            "the flight controller came back mid-call; unknown: A, B",
        ),
    ];
    for (error, status, why) in cases {
        let is_partial = status.contains("504");
        let case = format!("{error:?}");
        let addr = params_server(move |_| Err(error.clone()));
        let (got_status, body) = status_and_body(&addr, "GET /params HTTP/1.1\r\n\r\n");
        check!(got_status == status, "{case}");
        let json: serde_json::Value = serde_json::from_str(&body).expect("JSON");
        check!(json["error"] == why, "{case}");
        check!(
            (json["unanswered"] == serde_json::json!(["A", "B"])) == is_partial,
            "{case}"
        );
        check!(
            (json["armed"] == true) == case.starts_with("Armed"),
            "{case}"
        );
    }

    // The pump is gone.
    let (diagnostics, _) = DiagnosticsClient::new(timeout);
    let (params, _) = ParamClient::new(timeout);
    let clients = Clients {
        diagnostics,
        params,
        autotune: AutotuneClient::new(Duration::from_secs(2)).0,
    };
    let listener = TcpListener::bind("127.0.0.1:0").expect("binds");
    let addr = listener.local_addr().expect("bound").to_string();
    serve(listener, ServedFiles::default(), Some(clients), None).expect("spawns");
    for path in ["/params", "/diagnostics/health"] {
        let (status, _) = status_and_body(&addr, &format!("GET {path} HTTP/1.1\r\n\r\n"));
        check!(status == "HTTP/1.1 503 Service Unavailable", "{path}");
    }
}

/// A host's routes: `/echo` answers with the query and body it got.
struct Echo;

impl Routes for Echo {
    fn route(&self, method: &str, path: &str, query: &str, body: &[u8]) -> Option<Response> {
        let body = String::from_utf8_lossy(body);
        (path == "/echo").then(|| ("200 OK", format!("{method} {query}{body}").into_bytes()))
    }
}

#[test]
fn hosts_routes_answer_first_with_the_query_apart() {
    let listener = TcpListener::bind("127.0.0.1:0").expect("binds");
    let addr = listener.local_addr().expect("bound").to_string();
    let files = ServedFiles::new(vec![("/1/a.json".into(), br#"{"a":1}"#.to_vec())]);
    serve(listener, files, None, Some(Box::new(Echo))).expect("spawns");
    // (case, request, expected status line, expected body)
    let cases = [
        (
            "host route, with a query",
            "GET /echo?since=3 HTTP/1.1\r\n\r\n",
            "HTTP/1.1 200 OK",
            "GET since=3",
        ),
        (
            "host route, no query",
            "POST /echo HTTP/1.1\r\n\r\n",
            "HTTP/1.1 200 OK",
            "POST ",
        ),
        (
            "a file's path, the query ignored",
            "GET /1/a.json?x=1 HTTP/1.1\r\n\r\n",
            "HTTP/1.1 200 OK",
            r#"{"a":1}"#,
        ),
        (
            "neither",
            "GET /nope HTTP/1.1\r\n\r\n",
            "HTTP/1.1 404 Not Found",
            r#"{"error":"no /nope here"}"#,
        ),
    ];
    for (case, request, status, body) in cases {
        let response = exchange(&addr, request);
        check!(response.starts_with(status), "{case}: {response}");
        check!(response.ends_with(body), "{case}: {response}");
    }
}

#[test]
fn hands_host_routes_the_body_its_content_length_says() {
    let listener = TcpListener::bind("127.0.0.1:0").expect("binds");
    let addr = listener.local_addr().expect("bound").to_string();
    serve(listener, ServedFiles::default(), None, Some(Box::new(Echo))).expect("spawns");
    let long = "x".repeat(20_000);
    let past_cap = MAX_REQUEST_BODY + 1;
    // (case, request, expected status line, expected body)
    let cases = [
        (
            "a body",
            "POST /echo HTTP/1.1\r\nContent-Length: 5\r\n\r\nhello".to_owned(),
            "HTTP/1.1 200 OK",
            "POST hello".to_owned(),
        ),
        (
            "the header in any case, the body cut at its length",
            "POST /echo HTTP/1.1\r\ncontent-LENGTH:3\r\n\r\nabcdef".to_owned(),
            "HTTP/1.1 200 OK",
            "POST abc".to_owned(),
        ),
        (
            "a body longer than one buffered read",
            format!("POST /echo HTTP/1.1\r\nContent-Length: 20000\r\n\r\n{long}"),
            "HTTP/1.1 200 OK",
            format!("POST {long}"),
        ),
        (
            "a length that isn't a number",
            "POST /echo HTTP/1.1\r\nContent-Length: ten\r\n\r\n".to_owned(),
            "HTTP/1.1 400 Bad Request",
            r#"{"error":"Content-Length ten is not a number"}"#.to_owned(),
        ),
        (
            "past the cap, refused before reading it",
            format!("POST /echo HTTP/1.1\r\nContent-Length: {past_cap}\r\n\r\n"),
            "HTTP/1.1 413 Content Too Large",
            format!(
                r#"{{"error":"a body of {past_cap} bytes is past the {MAX_REQUEST_BODY} this takes"}}"#
            ),
        ),
        (
            "the cap itself is read",
            format!(
                "POST /echo HTTP/1.1\r\nContent-Length: {MAX_REQUEST_BODY}\r\n\r\n{}",
                "y".repeat(MAX_REQUEST_BODY)
            ),
            "HTTP/1.1 200 OK",
            format!("POST {}", "y".repeat(MAX_REQUEST_BODY)),
        ),
    ];
    for (case, request, status, body) in cases {
        let response = exchange(&addr, &request);
        check!(
            response.starts_with(status),
            "{case}: {}",
            &response[..80.min(response.len())]
        );
        check!(response.ends_with(&body), "{case}");
    }
}

/// Sends `request`, then closes the sending half, and returns the whole response.
fn exchange_half_closed(addr: &str, request: &str) -> String {
    let mut stream = TcpStream::connect(addr).expect("connects");
    stream.write_all(request.as_bytes()).expect("sends");
    stream
        .shutdown(std::net::Shutdown::Write)
        .expect("half-closes");
    let mut response = String::new();
    stream
        .read_to_string(&mut response)
        .expect("reads to close");
    response
}

#[test]
fn refuses_web_pages_chunked_bodies_and_short_ones() {
    let listener = TcpListener::bind("127.0.0.1:0").expect("binds");
    let addr = listener.local_addr().expect("bound").to_string();
    serve(listener, ServedFiles::default(), None, Some(Box::new(Echo))).expect("spawns");
    // (case, request, expected status line, expected body)
    let cases = [
        (
            "a POST from a web page",
            "POST /echo HTTP/1.1\r\nOrigin: http://evil.example\r\nContent-Length: 2\r\n\r\nhi",
            "HTTP/1.1 403 Forbidden",
            r#"{"error":"a request from a web page (with an Origin header) isn't served"}"#,
        ),
        (
            "a GET from a web page, whose answer the browser keeps from the page",
            "GET /echo HTTP/1.1\r\norigin: http://evil.example\r\n\r\n",
            "HTTP/1.1 200 OK",
            "GET ",
        ),
        (
            "a chunked body",
            "POST /echo HTTP/1.1\r\nTransfer-Encoding: Chunked\r\n\r\n2\r\nhi\r\n0\r\n\r\n",
            "HTTP/1.1 411 Length Required",
            r#"{"error":"a body needs a Content-Length; chunked bodies aren't read"}"#,
        ),
        (
            "a body shorter than its length",
            "POST /echo HTTP/1.1\r\nContent-Length: 10\r\n\r\nhi",
            "HTTP/1.1 400 Bad Request",
            r#"{"error":"the body ended before its Content-Length of 10 bytes"}"#,
        ),
        (
            "a header line without a colon, ignored",
            "POST /echo HTTP/1.1\r\nnonsense\r\nContent-Length: 2\r\n\r\nhi",
            "HTTP/1.1 200 OK",
            "POST hi",
        ),
    ];
    for (case, request, status, body) in cases {
        let response = exchange_half_closed(&addr, request);
        check!(response.starts_with(status), "{case}: {response}");
        check!(response.ends_with(body), "{case}: {response}");
    }
}

#[test]
fn a_refused_body_still_arriving_gets_the_refusal_not_a_reset() {
    let listener = TcpListener::bind("127.0.0.1:0").expect("binds");
    let addr = listener.local_addr().expect("bound").to_string();
    serve(listener, ServedFiles::default(), None, Some(Box::new(Echo))).expect("spawns");
    let body = "z".repeat(300 * 1024);
    // (case, head, expected status line)
    let cases = [
        (
            "from a web page",
            format!(
                "POST /echo HTTP/1.1\r\nOrigin: http://evil.example\r\nContent-Length: {}\r\n\r\n",
                body.len()
            ),
            "HTTP/1.1 403 Forbidden",
        ),
        (
            "chunked",
            "POST /echo HTTP/1.1\r\nTransfer-Encoding: chunked\r\n\r\n".to_owned(),
            "HTTP/1.1 411 Length Required",
        ),
        (
            "past the cap",
            format!(
                "POST /echo HTTP/1.1\r\nContent-Length: {}\r\n\r\n",
                MAX_REQUEST_BODY + 1
            ),
            "HTTP/1.1 413 Content Too Large",
        ),
    ];
    for (case, head, status) in cases {
        let mut stream = TcpStream::connect(&addr).expect("connects");
        // Head and body together: the body sits unread when the server refuses on the head.
        stream
            .write_all(format!("{head}{body}").as_bytes())
            .expect("sends");
        // Long enough for the server to answer and close before the client reads.
        thread::sleep(Duration::from_millis(200));
        let _ = stream.shutdown(std::net::Shutdown::Write);
        let mut response = String::new();
        let read = stream.read_to_string(&mut response);
        check!(read.is_ok(), "{case}: the reply, not a reset: {read:?}");
        check!(response.starts_with(status), "{case}: {response}");
    }
}

#[test]
fn serves_the_latest_files_and_the_set_before_them() {
    let set = |n: u8| vec![(format!("/{n}/a.json"), vec![n])];
    let served = ServedFiles::new(set(1));
    served.publish(set(2));
    served.publish(set(3));

    // (path, body; None: not served)
    let cases = [
        ("/3/a.json", Some(vec![3])), // latest
        ("/2/a.json", Some(vec![2])), // the set before, for a URI read just before
        ("/1/a.json", None),          // older: gone
    ];
    for (path, body) in cases {
        check!(served.get(path) == body, "{path}");
    }
}

#[test]
fn a_published_file_is_served_over_http() {
    let listener = TcpListener::bind("127.0.0.1:0").expect("binds");
    let addr = listener.local_addr().expect("bound").to_string();
    let served = ServedFiles::new(vec![("/1/a.json".into(), br#"{"a":1}"#.to_vec())]);
    serve(listener, served.clone(), None, None).expect("spawns");

    served.publish(vec![("/2/a.json".into(), br#"{"a":2}"#.to_vec())]);
    let response = exchange(&addr, "GET /2/a.json HTTP/1.1\r\n\r\n");
    check!(response.starts_with("HTTP/1.1 200 OK"));
    check!(response.ends_with(r#"{"a":2}"#));
}
