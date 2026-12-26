use std::collections::VecDeque;
use std::io::{Read, Write};
use std::net::TcpListener;
use std::thread::JoinHandle;

use assert2::check;
use clap::Parser;
use lapwing_link::Message;
use lapwing_link::diagnostics::{DiagnosticsReply, ParamStoreStatus, StoreBoot};
use lapwing_link::lapwing::nalgebra::{Matrix3, Vector3};
use lapwing_link::lapwing::{ControlMode, FlightModeReport};

use super::*;

// The apply's steps, on a scripted link.

/// A link that answers each call from its script and records the calls.
#[derive(Default)]
struct Scripted {
    reads: VecDeque<Result<Vec<f32>, LinkFailure>>,
    /// Each set's echoes, or how to answer it: `None` echoes the values sent.
    sets: VecDeque<Option<Result<Vec<f32>, LinkFailure>>>,
    /// Each set call: its params and whether it required a disarmed vehicle.
    calls: Vec<(Vec<Set>, bool)>,
}

impl ParamLink for Scripted {
    fn read(&mut self, _names: &[&'static str]) -> Result<Vec<f32>, LinkFailure> {
        self.reads.pop_front().expect("a scripted read")
    }

    fn set(&mut self, sets: &[Set], require_disarmed: bool) -> Result<Vec<f32>, LinkFailure> {
        self.calls.push((sets.to_vec(), require_disarmed));
        match self.sets.pop_front().expect("a scripted set") {
            Some(answer) => answer,
            None => Ok(sets.iter().map(|&(_, value)| value).collect()),
        }
    }
}

const SETS: [Set; 3] = [
    ("MAG_HARD_X", -28.0),
    ("MAG_HARD_Y", 54.5),
    ("MAG_SOFT_XY", 0.04),
];
const OLD: [f32; 3] = [-27.365, -55.823, 0.04216];

fn scripted(
    read: Result<Vec<f32>, LinkFailure>,
    sets: Vec<Option<Result<Vec<f32>, LinkFailure>>>,
) -> Scripted {
    Scripted {
        reads: VecDeque::from([read]),
        sets: VecDeque::from(sets),
        calls: Vec::new(),
    }
}

#[test]
fn sets_every_param_once_and_returns_what_they_held() {
    let mut link = scripted(Ok(OLD.to_vec()), vec![None]);
    check!(apply(&mut link, &SETS) == Ok(OLD.to_vec()));
    check!(link.calls == vec![(SETS.to_vec(), true)]);
}

/// A param that echoes anything but the value sent, bit for bit (another value, −0 for 0, NaN,
/// or no echo at all), is rejected, and every param is set back, unguarded by the arm state.
#[test]
fn a_rejection_sets_every_param_back() {
    let rows = [
        // (echoes, rejected)
        (vec![-28.0, 1.0, 0.04], vec!["MAG_HARD_Y"]),
        (vec![-28.0, 54.5, f32::NAN], vec!["MAG_SOFT_XY"]),
        (vec![-28.0, 54.5], vec!["MAG_SOFT_XY"]),
        (
            vec![0.0, 0.0, 0.0],
            vec!["MAG_HARD_X", "MAG_HARD_Y", "MAG_SOFT_XY"],
        ),
    ];
    for (echoes, rejected) in rows {
        let mut link = scripted(Ok(OLD.to_vec()), vec![Some(Ok(echoes.clone())), None]);
        let applied = apply(&mut link, &SETS);
        check!(
            applied
                == Err(NotSet::RolledBack {
                    old: OLD.to_vec(),
                    rejected: rejected.clone(),
                    restored: true,
                }),
            "{echoes:?}"
        );
        let back: Vec<Set> = SETS
            .iter()
            .zip(OLD)
            .map(|(&(name, _), old)| (name, old))
            .collect();
        check!(link.calls == vec![(SETS.to_vec(), true), (back, false)]);
    }
    let zero = [("MAG_SOFT_XY", 0.0)];
    let mut link = scripted(Ok(vec![0.1]), vec![Some(Ok(vec![-0.0])), None]);
    check!(matches!(
        apply(&mut link, &zero),
        Err(NotSet::RolledBack { .. })
    ));
}

#[test]
fn a_rollback_that_doesnt_echo_the_old_values_says_so() {
    let mut link = scripted(
        Ok(OLD.to_vec()),
        vec![
            Some(Ok(vec![-28.0, 1.0, 0.04])),
            Some(Ok(vec![-27.365, -55.823, 0.5])),
        ],
    );
    check!(
        apply(&mut link, &SETS)
            == Err(NotSet::RolledBack {
                old: OLD.to_vec(),
                rejected: vec!["MAG_HARD_Y"],
                restored: false,
            })
    );
}

#[test]
fn no_answer_while_rolling_back_leaves_the_state_unknown() {
    let mut link = scripted(
        Ok(OLD.to_vec()),
        vec![
            Some(Ok(vec![-28.0, 1.0, 0.04])),
            Some(Err(LinkFailure::NoAnswer("silent".to_owned()))),
        ],
    );
    let Err(NotSet::NoAnswer { old, why }) = apply(&mut link, &SETS) else {
        panic!("no answer");
    };
    check!(old == Some(OLD.to_vec()));
    check!(why == "MAG_HARD_Y refused, and setting them all back failed: silent");
}

/// Refused or unanswered, an apply stops at the step that failed: nothing set after a failed
/// read, nothing set back after a refused or unanswered set.
#[test]
fn stops_at_a_refusal_or_no_answer() {
    let silent = || LinkFailure::NoAnswer("silent".to_owned());
    let missing = LinkFailure::Missing(vec!["MAG_HARD_X".to_owned()]);
    let rows = [
        // (read, set, outcome, set calls)
        (
            Err(silent()),
            vec![],
            NotSet::NoAnswer {
                old: None,
                why: "silent".to_owned(),
            },
            0,
        ),
        (Err(missing.clone()), vec![], NotSet::Refused(missing), 0),
        (
            Ok(OLD.to_vec()),
            vec![Some(Err(LinkFailure::Armed))],
            NotSet::Refused(LinkFailure::Armed),
            1,
        ),
        (
            Ok(OLD.to_vec()),
            vec![Some(Err(silent()))],
            NotSet::NoAnswer {
                old: Some(OLD.to_vec()),
                why: "silent".to_owned(),
            },
            1,
        ),
    ];
    for (read, sets, outcome, calls) in rows {
        let mut link = scripted(read, sets);
        check!(apply(&mut link, &SETS) == Err(outcome.clone()));
        check!(link.calls.len() == calls, "{outcome:?}");
    }
}

// Through the bridge.

/// A server answering each of `responses` in turn, one connection each; returns its address and
/// each request it got, head and body.
fn bridge(responses: Vec<String>) -> (String, JoinHandle<Vec<String>>) {
    let listener = TcpListener::bind("127.0.0.1:0").expect("binds");
    let addr = listener.local_addr().expect("bound").to_string();
    let served = thread::spawn(move || {
        let mut requests = Vec::new();
        for response in responses {
            let (mut stream, _) = listener.accept().expect("a client");
            let mut request = Vec::new();
            let mut byte = [0u8; 1];
            while !request.ends_with(b"\r\n\r\n") {
                stream.read_exact(&mut byte).expect("a head");
                request.push(byte[0]);
            }
            let head = String::from_utf8_lossy(&request).into_owned();
            let length: usize = head
                .lines()
                .find_map(|line| line.strip_prefix("Content-Length: "))
                .and_then(|length| length.trim().parse().ok())
                .unwrap_or(0);
            let mut body = vec![0u8; length];
            stream.read_exact(&mut body).expect("a body");
            requests.push(head + &String::from_utf8_lossy(&body));
            stream.write_all(response.as_bytes()).expect("answers");
        }
        requests
    });
    (addr, served)
}

fn ok(body: &str) -> String {
    format!("HTTP/1.1 200 OK\r\n\r\n{body}")
}

fn error(status: &str, why: &str) -> String {
    format!("HTTP/1.1 {status}\r\n\r\n{{\"error\":\"{why}\"}}")
}

/// The bridge refusing a call `?require=disarmed` while armed, as its `http` writes it.
fn armed() -> String {
    "HTTP/1.1 409 Conflict\r\n\r\n{\"error\":\"the vehicle is armed\",\"armed\":true}".to_owned()
}

/// The bridge's `GET /params` body: `params`, by name, and whether the listing is complete.
fn listing(params: &[(&str, f32)], complete: bool) -> String {
    let params: Map<String, Value> = params
        .iter()
        .enumerate()
        .map(|(index, &(name, value))| {
            (
                name.to_owned(),
                json!({ "value": value, "default": value, "index": index }),
            )
        })
        .collect();
    json!({ "complete": complete, "params": params }).to_string()
}

fn on(addr: &str) -> Bridge<'_> {
    Bridge {
        addr,
        timeout: Duration::from_secs(2),
    }
}

#[test]
fn the_bridge_reads_the_params_from_its_listing() {
    let held = [
        ("STAB_RATE_RLL_P", 0.15),
        ("MAG_HARD_X", -27.365),
        ("MAG_HARD_Y", -55.823),
    ];
    let (addr, served) = bridge(vec![ok(&listing(&held, true))]);
    let values = on(&addr).read(&["MAG_HARD_Y", "MAG_HARD_X"]);
    check!(values == Ok(vec![-55.823, -27.365]));
    let requests = served.join().expect("server");
    check!(requests[0].starts_with("GET /params HTTP/1.1"));
}

/// While the bridge's listing runs, a name it lacks may still come; once it's complete, the name
/// is missing: firmware without it.
#[test]
fn the_bridge_waits_out_a_listing_then_says_whats_missing() {
    let early = listing(&[("MAG_HARD_X", 1.0)], false);
    let (addr, served) = bridge(vec![
        ok(&early),
        ok(&listing(&[("MAG_HARD_X", 1.0), ("MAG_HARD_Y", 2.0)], true)),
    ]);
    check!(on(&addr).read(&["MAG_HARD_X", "MAG_HARD_Y"]) == Ok(vec![1.0, 2.0]));
    check!(served.join().expect("server").len() == 2);

    let (addr, _served) = bridge(vec![ok(&listing(&[("MAG_HARD_X", 1.0)], true))]);
    check!(
        on(&addr).read(&["MAG_HARD_X", "MAG_SOFT_YZ"])
            == Err(LinkFailure::Missing(vec!["MAG_SOFT_YZ".to_owned()]))
    );

    let (addr, _served) = bridge(vec![ok(&early); 20]);
    let bridge = Bridge {
        addr: &addr,
        timeout: Duration::from_millis(400),
    };
    check!(matches!(
        { bridge }.read(&["MAG_HARD_Y"]),
        Err(LinkFailure::NoAnswer(why)) if why.contains("didn't finish")
    ));
}

#[test]
fn a_bridge_read_that_fails_is_no_answer() {
    for response in [
        error(
            "503 Service Unavailable",
            "no flight controller on the link",
        ),
        ok("not json"),
    ] {
        let (addr, _served) = bridge(vec![response.clone()]);
        check!(
            matches!(
                on(&addr).read(&["MAG_HARD_X"]),
                Err(LinkFailure::NoAnswer(_))
            ),
            "{response}"
        );
    }
}

/// The values go out exactly: the bridge rounds each number to the nearest `f32`.
#[test]
fn the_bridge_sets_the_values_and_reads_their_echoes() {
    let reply = json!({
        "MAG_HARD_X": { "sent": -28.0, "echo": -28.0, "accepted": true },
        "MAG_HARD_Y": { "sent": 54.5, "echo": -55.823, "accepted": false },
        "MAG_SOFT_XY": { "sent": 0.04, "echo": null, "accepted": false },
    });
    let (addr, served) = bridge(vec![ok(&reply.to_string()), ok(&reply.to_string())]);
    let echoes = on(&addr).set(&SETS, true).expect("echoes");
    check!(echoes[..2] == [-28.0, -55.823]);
    check!(echoes[2].is_nan());
    check!(on(&addr).set(&SETS, false).is_ok());
    let requests = served.join().expect("server");
    check!(requests[0].starts_with("POST /params?require=disarmed HTTP/1.1"));
    check!(requests[1].starts_with("POST /params HTTP/1.1"));
    let body: Value =
        serde_json::from_str(requests[0].split("\r\n\r\n").nth(1).expect("a body")).expect("JSON");
    for (name, value) in SETS {
        let sent = body[name].as_f64().expect("a number") as f32;
        check!(sent.to_bits() == value.to_bits(), "{name}");
    }
}

#[test]
fn a_bridge_set_refused_armed_or_unanswered() {
    let partial = r#"{"MAG_HARD_X": {"sent": -28.0, "echo": -28.0, "accepted": true}}"#;
    let rows = [
        // (response, outcome)
        (armed(), Err(LinkFailure::Armed)),
        // The text alone isn't the signal.
        (
            error("409 Conflict", "the vehicle is armed"),
            Err(LinkFailure::NoAnswer(
                "HTTP 409: the vehicle is armed".to_owned(),
            )),
        ),
        (
            error("409 Conflict", "another call is setting params"),
            Err(LinkFailure::NoAnswer(
                "HTTP 409: another call is setting params".to_owned(),
            )),
        ),
        (
            error(
                "504 Gateway Timeout",
                "no echo within 2000 ms for MAG_HARD_Y",
            ),
            Err(LinkFailure::NoAnswer(
                "HTTP 504: no echo within 2000 ms for MAG_HARD_Y".to_owned(),
            )),
        ),
        (
            ok(partial),
            Err(LinkFailure::NoAnswer(
                "the bridge's reply leaves out MAG_HARD_Y".to_owned(),
            )),
        ),
    ];
    for (response, outcome) in rows {
        let (addr, _served) = bridge(vec![response.clone()]);
        check!(on(&addr).set(&SETS, true) == outcome, "{response}");
    }
    let (addr, _served) = bridge(vec![ok("[")]);
    check!(matches!(
        on(&addr).set(&SETS, true),
        Err(LinkFailure::NoAnswer(_))
    ));
}

// The whole of `mag-cal --apply`, through a bridge.

/// The bench fit, passing its check.
fn fit() -> MagFit {
    MagFit {
        hard_iron_ut: Vector3::new(-28.0, 54.5, -11.0),
        soft_iron: Matrix3::new(1.0, 0.04, 0.0, 0.04, 0.98, 0.045, 0.0, 0.045, 1.02),
        field_ut: 45.2,
        residual_ut: 0.8,
        samples: 1200,
        coverage: 0.23,
    }
}

fn args(addr: &str, json: bool) -> Args {
    let mut argv = vec!["fc_diag", "--bridge", addr, "--store-wait-s", "1"];
    if json {
        argv.push("--json");
    }
    argv.extend(["mag-cal", "--apply"]);
    Args::try_parse_from(argv).expect("parses")
}

/// Whether `name` is a soft-iron diagonal, 1 with no correction.
fn diagonal(name: &str) -> bool {
    ["MAG_SOFT_XX", "MAG_SOFT_YY", "MAG_SOFT_ZZ"].contains(&name)
}

/// The board's nine params correcting nothing, as `GET /params` lists them.
fn board_listing() -> String {
    let defaults: Vec<(&str, f32)> = fit()
        .params()
        .iter()
        .map(|&(name, _)| (name, if diagonal(name) { 1.0 } else { 0.0 }))
        .collect();
    listing(&defaults, true)
}

/// The bridge's answer to a set of `fit`'s params, each echoing `echo(name, sent)`.
fn echoes(echo: impl Fn(&str, f32) -> f32) -> String {
    let outcomes: Map<String, Value> = fit()
        .params()
        .iter()
        .map(|&(name, sent)| {
            let echo = echo(name, sent);
            (
                name.to_owned(),
                json!({ "sent": sent, "echo": echo, "accepted": echo == sent }),
            )
        })
        .collect();
    ok(&Value::Object(outcomes).to_string())
}

fn diagnostics(reply: &DiagnosticsReply) -> String {
    ok(&serde_json::to_string(reply).expect("JSON"))
}

fn saved() -> Vec<String> {
    vec![
        diagnostics(&DiagnosticsReply::SaveParams(StoreReply::Started)),
        diagnostics(&DiagnosticsReply::ParamStore(Some(ParamStoreStatus {
            boot: StoreBoot::Empty,
            activity: StoreActivity::Saved {
                sequence: 4,
                stored: 9,
            },
        }))),
    ]
}

#[test]
fn applies_a_fit_then_saves_it() {
    let mut responses = vec![ok(&board_listing()), echoes(|_, sent| sent)];
    responses.extend(saved());
    let (addr, served) = bridge(responses);
    let (text, status) = run(&args(&addr, true), &fit());
    check!(status == ANSWERED, "{text}");
    let json: Value = serde_json::from_str(&text).expect("JSON");
    let apply = &json["apply"];
    check!(apply["result"] == "saved");
    check!(apply["error"] == Value::Null);
    check!(apply["params"]["MAG_HARD_Y"] == json!({ "old": 0.0, "new": 54.5 }));
    check!(apply["save"]["done"] == true);
    check!(json["fit"]["check"] == Value::Null);
    let requests = served.join().expect("server");
    let lines: Vec<&str> = requests
        .iter()
        .map(|request| request.lines().next().unwrap_or_default())
        .collect();
    check!(
        lines
            == [
                "GET /params HTTP/1.1",
                "POST /params?require=disarmed HTTP/1.1",
                "POST /diagnostics/params/save HTTP/1.1",
                "GET /diagnostics/params HTTP/1.1",
            ]
    );
}

#[test]
fn prints_each_param_old_and_new_then_the_verdict() {
    let mut responses = vec![ok(&board_listing()), echoes(|_, sent| sent)];
    responses.extend(saved());
    let (addr, _served) = bridge(responses);
    let (text, status) = run(&args(&addr, false), &fit());
    check!(status == ANSWERED);
    check!(text.starts_with("mag-cal: 1200 readings, coverage 0.23, field 45.2 µT"));
    check!(text.contains("check: ok"));
    check!(text.contains("| MAG_HARD_Y | 0 | 54.5 |"));
    check!(text.ends_with(
        "saved: set and saved: Started: saved sequence 4, 9 params changed from their defaults"
    ));
}

/// Each way an apply ends short of saved: its result, exit status, and what the bridge was
/// asked, in requests.
#[test]
fn an_apply_short_of_saved_exits_non_zero() {
    let rejected = |name: &str, sent: f32| if name == "MAG_SOFT_YZ" { 0.0 } else { sent };
    let rows: Vec<(&str, Vec<String>, &str, i32)> = vec![
        (
            "armed",
            vec![ok(&board_listing()), armed()],
            "refused",
            ANSWERED_NO,
        ),
        (
            "rejected",
            vec![ok(&board_listing()), echoes(rejected), echoes(|_, _| 0.0)],
            "rolled_back",
            ANSWERED_NO,
        ),
        (
            "no echo",
            vec![
                ok(&board_listing()),
                error("504 Gateway Timeout", "no echo"),
            ],
            "no_answer",
            NO_ANSWER,
        ),
        (
            "save refused",
            vec![
                ok(&board_listing()),
                echoes(|_, sent| sent),
                diagnostics(&DiagnosticsReply::SaveParams(StoreReply::RefusedArmed)),
            ],
            "not_saved",
            ANSWERED_NO,
        ),
        (
            "save unanswered",
            vec![
                ok(&board_listing()),
                echoes(|_, sent| sent),
                error("504 Gateway Timeout", "silent"),
            ],
            "not_saved",
            NO_ANSWER,
        ),
    ];
    for (case, responses, result, status) in rows {
        let (addr, _served) = bridge(responses);
        let (text, got) = run(&args(&addr, true), &fit());
        let json: Value = serde_json::from_str(&text).expect("JSON");
        check!(json["apply"]["result"] == result, "{case}: {text}");
        check!(got == status, "{case}");
        check!(json["apply"]["error"].is_string(), "{case}");
    }
}

#[test]
fn a_rolled_back_apply_names_the_rejected_params() {
    let rejected = |name: &str, sent: f32| if name == "MAG_SOFT_YZ" { 0.0 } else { sent };
    let back = |name: &str, _: f32| if diagonal(name) { 1.0 } else { 0.0 };
    let (addr, _served) = bridge(vec![ok(&board_listing()), echoes(rejected), echoes(back)]);
    let (text, status) = run(&args(&addr, true), &fit());
    check!(status == ANSWERED_NO);
    let json: Value = serde_json::from_str(&text).expect("JSON");
    check!(json["apply"]["rejected"] == json!(["MAG_SOFT_YZ"]));
    check!(json["apply"]["restored"] == true);

    let (addr, _served) = bridge(vec![ok(&board_listing()), echoes(rejected), echoes(back)]);
    let (text, _) = run(&args(&addr, false), &fit());
    check!(
        text.ends_with("rolled_back: MAG_SOFT_YZ rejected; every param set back to its old value")
    );
}

/// A fit that fails its check is reported and nothing is sent.
#[test]
fn a_fit_that_fails_its_check_isnt_sent() {
    let unfit = MagFit {
        field_ut: 75.0,
        ..fit()
    };
    // Nothing listens: a request would fail as no answer.
    let (text, status) = run(&args("127.0.0.1:9", true), &unfit);
    check!(status == ANSWERED_NO);
    let json: Value = serde_json::from_str(&text).expect("JSON");
    check!(json["apply"]["result"] == "fit_refused");
    check!(json["apply"]["params"]["MAG_HARD_X"]["old"] == Value::Null);
    check!(
        json["fit"]["check"]
            .as_str()
            .unwrap_or_default()
            .starts_with("field 75.0 µT")
    );
    let (text, _) = run(&args("127.0.0.1:9", false), &unfit);
    check!(text.contains("check: FAILS: field 75.0 µT"));
    check!(text.contains("| MAG_HARD_X | — | -28 |"));
}

// Over the serial port.

/// The baud rate a pseudo-terminal opens at: macOS can't set one's speed (`ENOTTY`), and
/// `serialport` leaves it alone at 0.
#[cfg(unix)]
const PTY_BAUD: u32 = if cfg!(target_os = "macos") {
    0
} else {
    921_600
};

/// How long a board on a pseudo-terminal keeps running: past the serial calls' timeout.
#[cfg(unix)]
const BOARD_RUNS: Duration = Duration::from_millis(1200);

/// A board on a pseudo-terminal pair: it sends a heartbeat reading `armed` every 50 ms when one
/// is given, and answers each uplink it reads with `answer`'s downlinks, for [`BOARD_RUNS`];
/// returns the uplinks it got.
#[cfg(unix)]
fn serial_board(
    armed: Option<bool>,
    mut answer: impl FnMut(&Uplink) -> Vec<Downlink> + Send + 'static,
) -> (String, JoinHandle<Vec<Uplink>>) {
    use serialport::SerialPort;

    let (mut board, other) = serialport::TTYPort::pair().expect("pseudo-terminal pair");
    board
        .set_timeout(Duration::from_millis(10))
        .expect("timeout set");
    let path = other.name().expect("named end");
    let served = thread::spawn(move || {
        // Kept open while the board runs: closing it hangs up the board's end.
        let _other = other;
        let mut got = Vec::new();
        let mut pending = Vec::new();
        let mut chunk = [0u8; 256];
        let mut buf = [0u8; MAX_FRAME_LEN];
        let start = Instant::now();
        let mut last_beat: Option<Instant> = None;
        while start.elapsed() < BOARD_RUNS {
            if let Some(armed) = armed
                && last_beat.is_none_or(|beat| beat.elapsed() >= Duration::from_millis(50))
            {
                last_beat = Some(Instant::now());
                let len = heartbeat(armed).encode(&mut buf).expect("encoded");
                let _ = board.write_all(&buf[..len]);
            }
            if let Ok(n) = board.read(&mut chunk) {
                pending.extend_from_slice(&chunk[..n]);
            }
            while let Some(end) = pending.iter().position(|&byte| byte == 0) {
                let mut frame: Vec<u8> = pending.drain(..=end).collect();
                let Ok(uplink) = Uplink::decode(&mut frame) else {
                    continue;
                };
                for downlink in answer(&uplink) {
                    let len = downlink.encode(&mut buf).expect("encoded");
                    let _ = board.write_all(&buf[..len]);
                }
                got.push(uplink);
            }
        }
        got
    });
    (path, served)
}

#[cfg(unix)]
fn heartbeat(armed: bool) -> Downlink {
    Downlink::Heartbeat {
        armed,
        mode: ControlMode::Attitude,
        flight_mode: FlightModeReport::default(),
        link_ok: true,
        landed: None,
        crashed: false,
        home: Default::default(),
    }
}

#[cfg(unix)]
fn param(name: &str, value: f32, index: u16, count: u16) -> Downlink {
    Downlink::Param(ParamValue {
        name: name.try_into().expect("short name"),
        value,
        default: None,
        index,
        count,
    })
}

#[cfg(unix)]
fn serial(path: &str) -> Serial<'_> {
    Serial {
        path,
        baud: PTY_BAUD,
        timeout: Duration::from_millis(800),
    }
}

#[cfg(unix)]
#[test]
fn reads_the_params_from_the_boards_listing() {
    let (path, served) = serial_board(Some(false), |_| {
        vec![
            param("STAB_RATE_RLL_P", 0.15, 0, 3),
            param("MAG_HARD_Y", -55.823, 1, 3),
            param("MAG_HARD_X", -27.365, 2, 3),
        ]
    });
    check!(serial(&path).read(&["MAG_HARD_X", "MAG_HARD_Y"]) == Ok(vec![-27.365, -55.823]));
    check!(served.join().expect("board") == vec![Uplink::Param(ParamRequest::List)]);
}

#[cfg(unix)]
#[test]
fn a_listing_without_a_param_says_its_missing() {
    let (path, _served) = serial_board(None, |_| vec![param("MAG_HARD_X", 1.0, 0, 1)]);
    check!(
        serial(&path).read(&["MAG_HARD_X", "MAG_SOFT_YZ"])
            == Err(LinkFailure::Missing(vec!["MAG_SOFT_YZ".to_owned()]))
    );
}

#[cfg(unix)]
#[test]
fn a_board_that_doesnt_list_is_no_answer() {
    let (path, _served) = serial_board(Some(false), |_| vec![]);
    check!(matches!(
        serial(&path).read(&["MAG_HARD_X"]),
        Err(LinkFailure::NoAnswer(why)) if why.contains("no param listing")
    ));
}

/// Disarmed (by its heartbeat), each param is set in turn and its echo kept: the value sent, or
/// the one kept on a rejection.
#[cfg(unix)]
#[test]
fn sets_each_param_on_the_board_and_keeps_its_echo() {
    let (path, served) = serial_board(Some(false), |uplink| match uplink {
        Uplink::Param(ParamRequest::Set { name, value }) => {
            let echo = if name.as_str() == "MAG_HARD_Y" {
                -55.823
            } else {
                *value
            };
            vec![
                param("STAB_RATE_RLL_P", 0.15, 0, 9),
                param(name, echo, 1, 9),
            ]
        }
        _ => vec![],
    });
    check!(serial(&path).set(&SETS, true) == Ok(vec![-28.0, -55.823, 0.04]));
    let sent: Vec<Uplink> = SETS
        .iter()
        .map(|&(name, value)| {
            Uplink::Param(ParamRequest::Set {
                name: name.try_into().expect("short name"),
                value,
            })
        })
        .collect();
    check!(served.join().expect("board") == sent);
}

#[cfg(unix)]
#[test]
fn an_armed_or_silent_board_sets_nothing() {
    let (path, served) = serial_board(Some(true), |_| vec![]);
    check!(serial(&path).set(&SETS, true) == Err(LinkFailure::Armed));
    check!(served.join().expect("board").is_empty());

    let (path, served) = serial_board(None, |_| vec![]);
    check!(matches!(
        serial(&path).set(&SETS, true),
        Err(LinkFailure::NoAnswer(why)) if why.contains("no heartbeat")
    ));
    check!(served.join().expect("board").is_empty());
}

/// Unguarded (a rollback), no heartbeat is waited for; a param with no echo is no answer.
#[cfg(unix)]
#[test]
fn a_param_with_no_echo_is_no_answer() {
    let (path, _served) = serial_board(None, |_| vec![]);
    check!(matches!(
        serial(&path).set(&SETS, false),
        Err(LinkFailure::NoAnswer(why)) if why.contains("no echo for MAG_HARD_X")
    ));
}

#[test]
fn a_missing_port_is_no_answer() {
    let missing = Serial {
        path: "/dev/no-such-port",
        baud: 921_600,
        timeout: Duration::from_millis(100),
    };
    check!(matches!(
        { missing }.read(&["MAG_HARD_X"]),
        Err(LinkFailure::NoAnswer(why)) if why.starts_with("serial port /dev/no-such-port")
    ));
}
