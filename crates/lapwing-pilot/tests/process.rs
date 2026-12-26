//! The pilot binary as an agent runs it: started from the command line, judged by its JSON
//! events, `GET /status`, and exit status, and stopped by SIGTERM.

use std::io::{BufRead, BufReader, Read, Write};
use std::net::{TcpListener, TcpStream, UdpSocket};
use std::path::PathBuf;
use std::process::{Child, Command, Stdio};
use std::sync::{Arc, Mutex, PoisonError, mpsc};
use std::thread;
use std::time::{Duration, Instant};

use assert2::{assert, check};
use lapwing_link::flight_log::{self, LogEntry};
use lapwing_link::lapwing::home::Home;
use lapwing_link::lapwing::{ControlInput, ControlMode, FlightModeReport, Vec2, VehicleState};
use lapwing_link::udp::UdpLink;
use lapwing_link::{Control, Downlink, MAX_FRAME_LEN, RecvMessage, SendMessage, Uplink};
use lapwing_pilot::run::{EXIT_FORCED, EXIT_START_FAILED, EXIT_STOPPED};

const PILOT: &str = env!("CARGO_BIN_EXE_lapwing-pilot");
/// Longest wait for the pilot to do something it should do within milliseconds.
const WAIT: Duration = Duration::from_secs(10);

/// A localhost address no one listens on now (a port the OS just handed out and took back).
/// Another socket can take it before its user binds it: [`Pilot::start`] starts again when one
/// did.
fn free_tcp() -> String {
    let listener = TcpListener::bind("127.0.0.1:0").expect("binds");
    listener.local_addr().expect("bound").to_string()
}

/// A pilot serving HTTP at `http`, with the test as its flight controller (`fc`) and a ground
/// station that never answers. Killed when dropped, its log printed if the test is failing.
struct Pilot {
    child: Child,
    http: String,
    fc: UdpLink,
    log: Arc<Mutex<String>>,
    /// Holds the port the pilot sends its MAVLink to, so nothing else is sent it.
    _gcs: UdpSocket,
}

/// Most starts [`Pilot::start`] tries before giving up on finding free ports.
const START_TRIES: usize = 5;

impl Pilot {
    /// Starts a pilot with `args` after its link, ground station, and HTTP options, its stdout
    /// from `stdout`, and returns once it serves HTTP.
    fn start(args: &[&str], stdout: fn() -> Stdio) -> Self {
        Self::start_on(free_tcp, args, stdout)
    }

    /// [`start`](Self::start), with the HTTP address of each try from `http_addr`.
    ///
    /// The pilot binds two ports the test picked and released (its link's and its HTTP
    /// server's), and another socket can take either first (#976). A pilot that exits because
    /// one was in use is started again on fresh ones. It is up once its own log says it serves
    /// HTTP: a connection to the port would also be answered by whoever took it.
    fn start_on(
        mut http_addr: impl FnMut() -> String,
        args: &[&str],
        stdout: fn() -> Stdio,
    ) -> Self {
        let mut logs = Vec::new();
        for _ in 0..START_TRIES {
            // The link's port stays held until the test's own sockets are bound, so none of
            // them is handed it.
            let link_port = UdpSocket::bind("127.0.0.1:0").expect("binds");
            let pilot_addr = link_port.local_addr().expect("bound").to_string();
            let http = http_addr();
            let gcs = UdpSocket::bind("127.0.0.1:0").expect("binds");
            let gcs_addr = gcs.local_addr().expect("bound");
            // Bound before the pilot starts and kept: the flight controller's port is never
            // released.
            let fc = UdpLink::bind("127.0.0.1:0", &pilot_addr).expect("binds");
            let fc_addr = fc.local_addr().expect("bound");
            drop(link_port);
            let mut child = Command::new(PILOT)
                .args(["--link", &format!("udp:{pilot_addr},{fc_addr}")])
                .args(["--gcs", &format!("udpout:{gcs_addr}")])
                .args(["--http-bind", &http, "--no-metadata"])
                .args(args)
                .env("RUST_LOG", "info")
                .stdout(stdout())
                .stderr(Stdio::piped())
                .spawn()
                .expect("starts");

            // The log, kept for a failing test and read on a thread so the pilot never blocks
            // on a full pipe.
            let stderr = child.stderr.take().expect("piped");
            let log = Arc::new(Mutex::new(String::new()));
            let (lines_tx, lines) = mpsc::channel();
            let kept = Arc::clone(&log);
            thread::spawn(move || {
                for line in BufReader::new(stderr).lines().map_while(Result::ok) {
                    let mut kept = kept.lock().unwrap_or_else(PoisonError::into_inner);
                    kept.push_str(&line);
                    kept.push('\n');
                    drop(kept);
                    let _ = lines_tx.send(line);
                }
            });
            let mut pilot = Pilot {
                child,
                http,
                fc,
                log,
                _gcs: gcs,
            };

            let serving = format!("http://{}/diagnostics/", pilot.http);
            let deadline = Instant::now() + WAIT;
            loop {
                match lines.recv_timeout(deadline.saturating_duration_since(Instant::now())) {
                    Ok(line) if line.contains(&serving) => return pilot,
                    Ok(_) => {}
                    Err(mpsc::RecvTimeoutError::Timeout) => {
                        panic!("the HTTP server never came up")
                    }
                    // The log closed: the pilot exited.
                    Err(mpsc::RecvTimeoutError::Disconnected) => break,
                }
            }
            let exit = pilot.child.wait().expect("exits");
            let log = pilot.log();
            assert!(
                exit.code() == Some(i32::from(EXIT_START_FAILED))
                    && log.contains("Address already in use"),
                "the pilot exited {exit} while starting"
            );
            eprintln!("a port the pilot was given was taken; starting it again");
            logs.push(log);
        }
        panic!("no free ports in {START_TRIES} starts: {logs:#?}");
    }

    /// What the pilot logged so far.
    fn log(&self) -> String {
        self.log
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .clone()
    }
}

impl Drop for Pilot {
    fn drop(&mut self) {
        // A failing test leaves no pilot behind, holding its ports.
        let _ = self.child.kill();
        let _ = self.child.wait();
        if thread::panicking() {
            eprintln!("the pilot's log:\n{}", self.log());
        }
    }
}

/// A pilot told to serve HTTP on a port something else holds exits, and whatever holds the port
/// answers a connection to it: the start moves to a free port instead of taking that answer for
/// the pilot's (#976).
#[test]
fn a_pilot_whose_http_port_is_taken_starts_on_another() {
    let taken = TcpListener::bind("127.0.0.1:0").expect("binds");
    let taken_addr = taken.local_addr().expect("bound").to_string();
    let mut first = Some(taken_addr.clone());
    let pilot = Pilot::start_on(|| first.take().unwrap_or_else(free_tcp), &[], Stdio::null);
    // Fatal: a request to the taken port would never be answered.
    assert!(pilot.http != taken_addr);
    let status: serde_json::Value =
        serde_json::from_str(&get(&pilot.http, "/status")).expect("JSON status");
    check!(status["active_source"] == "gcs");
}

fn heartbeat() -> Downlink {
    Downlink::Heartbeat {
        armed: false,
        mode: ControlMode::Attitude,
        flight_mode: FlightModeReport::default(),
        link_ok: false,
        landed: None,
        crashed: false,
        home: Default::default(),
    }
}

/// Sends SIGTERM to `child`, as `kill` does.
fn terminate(child: &Child) {
    signal(child, "TERM");
}

/// Sends `child` the signal named `name` (`TERM`, `INT`, `STOP`, `CONT`).
fn signal(child: &Child, name: &str) {
    let status = Command::new("kill")
        .args([&format!("-{name}"), &child.id().to_string()])
        .status()
        .expect("kill runs");
    assert!(status.success());
}

/// The body of `GET <path>` from the server at `addr`.
fn get(addr: &str, path: &str) -> String {
    let mut stream = TcpStream::connect(addr).expect("connects");
    write!(stream, "GET {path} HTTP/1.1\r\n\r\n").expect("sends");
    let mut response = String::new();
    stream.read_to_string(&mut response).expect("reads");
    response
        .split_once("\r\n\r\n")
        .map(|(_, body)| body.to_owned())
        .unwrap_or_default()
}

/// The status line and JSON body of `POST <path>` with `body`, as curl's `--data-binary` sends
/// it, to the server at `addr`.
fn post(addr: &str, path: &str, body: &str) -> (String, serde_json::Value) {
    let mut stream = TcpStream::connect(addr).expect("connects");
    write!(
        stream,
        "POST {path} HTTP/1.1\r\nContent-Type: application/json\r\nContent-Length: {}\r\n\r\n{body}",
        body.len()
    )
    .expect("sends");
    let mut response = String::new();
    stream.read_to_string(&mut response).expect("reads");
    let (head, body) = response.split_once("\r\n\r\n").expect("a response");
    let status = head.lines().next().unwrap_or_default().to_owned();
    (status, serde_json::from_str(body).expect("a JSON body"))
}

#[test]
fn a_link_that_does_not_open_exits_start_failed() {
    let output = Command::new(PILOT)
        .args([
            "--link",
            "serial:/dev/no-such-port:921600",
            "--no-metadata",
            "--http-bind",
            &free_tcp(),
        ])
        .output()
        .expect("runs");
    check!(output.status.code() == Some(i32::from(EXIT_START_FAILED)));
    check!(String::from_utf8_lossy(&output.stderr).contains("failed to open link"));
}

#[test]
fn a_malformed_command_line_exits_two() {
    let output = Command::new(PILOT)
        .args(["--link", "tcp:1,2"])
        .output()
        .expect("runs");
    check!(output.status.code() == Some(2));
}

/// A flight controller on UDP heartbeats the pilot; the pilot reports it connected on stdout
/// and `/status`, then SIGTERM stops it: exit 0, the flight log flushed with what it received,
/// and nothing more sent to the flight controller.
#[test]
fn reports_the_flight_controller_and_stops_cleanly_on_sigterm() {
    let log = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("process-test.log");
    let log_arg = log.to_str().expect("a UTF-8 path");
    let mut pilot = Pilot::start(&["--json", "--log", log_arg], Stdio::piped);
    let http = pilot.http.clone();

    // Events, one JSON object a line, read on a thread so the test can time out.
    let stdout = pilot.child.stdout.take().expect("piped");
    let (lines_tx, lines) = mpsc::channel();
    thread::spawn(move || {
        for line in BufReader::new(stdout).lines().map_while(Result::ok) {
            let _ = lines_tx.send(line);
        }
    });

    let fc = &mut pilot.fc;
    let mut buf = [0u8; MAX_FRAME_LEN];
    let deadline = Instant::now() + WAIT;
    let mut events = Vec::new();
    while !events
        .iter()
        .any(|e: &serde_json::Value| e["event"] == "connected")
    {
        assert!(Instant::now() < deadline, "no connected event: {events:?}");
        fc.send_message(&heartbeat(), &mut buf).expect("sends");
        while let Ok(line) = lines.recv_timeout(Duration::from_millis(50)) {
            events.push(serde_json::from_str(&line).expect("one JSON object a line"));
        }
    }
    check!(events[0]["event"] == "source");
    check!(events[0]["to"] == "gcs");

    let status: serde_json::Value =
        serde_json::from_str(&get(&http, "/status")).expect("JSON status");
    check!(status["fc"]["link_ok"] == false);
    check!(status["active_source"] == "gcs");
    let page: serde_json::Value =
        serde_json::from_str(&get(&http, "/events?since=1")).expect("JSON events");
    check!(page["events"][0]["event"] == "connected");

    terminate(&pilot.child);
    let exit = pilot.child.wait().expect("exits");
    check!(exit.code() == Some(i32::from(EXIT_STOPPED)));

    // With no ground station alive, the pilot sent its param listing and no control.
    thread::sleep(Duration::from_millis(300));
    let mut after = Vec::new();
    while let Ok(Some(uplink)) = pilot.fc.recv_message::<Uplink>(&mut buf) {
        after.push(uplink);
    }
    check!(
        after.iter().all(|u| matches!(u, Uplink::Param(_))),
        "no control from a pilot with no ground station: {after:?}"
    );

    let mut bytes = std::fs::read(&log).expect("log written");
    let entries: Vec<_> = flight_log::frames(&mut bytes).collect();
    assert!(let Some(Ok(LogEntry::Header(header))) = entries.first());
    check!(header.writer.as_str().starts_with("lapwing-pilot "));
    check!(entries[1..].contains(&Ok(LogEntry::Downlink(heartbeat()))));
}

/// A second signal before the first one's stop finished exits at once. The pilot is stopped
/// while both arrive, so both are pending before either is taken; two different signals, since a
/// second SIGTERM pending would merge with the first. Repeated: on Linux the two can land on two
/// threads at once, and a single try caught a pilot that lost the second only some of the time.
#[test]
fn a_second_signal_exits_forced() {
    for attempt in 0..SIGNAL_TRIES {
        check!(
            stop_with_two_signals() == Some(i32::from(EXIT_FORCED)),
            "attempt {attempt}"
        );
    }
}

const SIGNAL_TRIES: usize = 10;

/// Starts a pilot, sends it SIGTERM and SIGINT together, and returns its exit status.
fn stop_with_two_signals() -> Option<i32> {
    // Serving HTTP means the signal handlers are in: they install first.
    let mut pilot = Pilot::start(&[], Stdio::inherit);

    signal(&pilot.child, "STOP");
    signal(&pilot.child, "TERM");
    signal(&pilot.child, "INT");
    signal(&pilot.child, "CONT");

    pilot.child.wait().expect("exits").code()
}

/// A flight controller sitting disarmed at the origin, home there, as its heartbeat says.
fn on_the_ground(armed: bool) -> Downlink {
    Downlink::Heartbeat {
        armed,
        mode: ControlMode::Waypoint,
        flight_mode: FlightModeReport::default(),
        link_ok: armed,
        landed: Some(true),
        crashed: false,
        home: Home {
            position_m: Some(Vec2::zeros()),
            altitude_m: Some(0.0),
        },
    }
}

/// A plan file, as QGC saves one: a takeoff to 10 m where the vehicle is.
const TAKEOFF_PLAN: &str = r#"{"fileType": "Plan", "version": 1, "groundStation": "QGroundControl",
    "mission": {"version": 2, "items": [{"type": "SimpleItem", "command": 22, "frame": 3,
        "autoContinue": true, "doJumpId": 1, "params": [0, 0, 0, null, 0, 0, 10]}]},
    "geoFence": {"circles": [], "polygons": [], "version": 2},
    "rallyPoints": {"points": [], "version": 2}}"#;

/// An agent with no ground station uploads a plan over HTTP and starts it: the pilot takes
/// control, arms the disarmed vehicle, and once armed flies the takeoff.
#[test]
fn an_agent_uploads_a_plan_and_starts_it_with_no_ground_station() {
    let mut pilot = Pilot::start(&[], Stdio::null);
    let http = pilot.http.clone();
    let fc = &mut pilot.fc;
    let mut buf = [0u8; MAX_FRAME_LEN];
    let mut tell = |fc: &mut UdpLink, armed: bool| {
        fc.send_message(&on_the_ground(armed), &mut buf)
            .expect("sends");
        fc.send_message(&Downlink::State(VehicleState::default()), &mut buf)
            .expect("sends");
    };

    // The pilot sees the vehicle, and where it is.
    let deadline = Instant::now() + WAIT;
    loop {
        assert!(Instant::now() < deadline, "no position on /status");
        tell(fc, false);
        thread::sleep(Duration::from_millis(50));
        let Ok(status) = serde_json::from_str::<serde_json::Value>(&get(&http, "/status")) else {
            continue;
        };
        if status["position"]["latitude_deg"].is_f64() {
            break;
        }
    }

    let (status, json) = post(&http, "/mission", TAKEOFF_PLAN);
    check!(status == "HTTP/1.1 200 OK");
    check!(json == serde_json::json!({"items": 1}));
    let (status, json) = post(&http, "/mission/start", "");
    check!(status == "HTTP/1.1 200 OK");
    check!(json == serde_json::json!({"item": 0, "total": 1, "state": "active"}));

    // Collects the pilot's uplinks until `done` finds what it waits for, heartbeating as `armed`.
    let mut recv = Vec::new();
    let mut wait_for = |fc: &mut UdpLink, armed: bool, done: &dyn Fn(&Uplink) -> bool| {
        let deadline = Instant::now() + WAIT;
        loop {
            assert!(Instant::now() < deadline, "not sent: {recv:?}");
            tell(fc, armed);
            thread::sleep(Duration::from_millis(20));
            let mut rx = [0u8; MAX_FRAME_LEN];
            while let Ok(Some(uplink)) = fc.recv_message::<Uplink>(&mut rx) {
                if done(&uplink) {
                    return;
                }
                recv.push(uplink);
            }
        }
    };
    wait_for(fc, false, &|u| {
        matches!(u, Uplink::Control(Control::Arm(true)))
    });
    wait_for(fc, true, &|u| {
        matches!(u, Uplink::Control(Control::Command(c))
            if matches!(c.input, ControlInput::Waypoint(w) if w.altitude_m == 10.0))
    });

    let status: serde_json::Value =
        serde_json::from_str(&get(&http, "/status")).expect("JSON status");
    check!(status["active_source"] == "mission");
    check!(status["mission"]["state"] == "active");

    terminate(&pilot.child);
    check!(pilot.child.wait().expect("exits").code() == Some(i32::from(EXIT_STOPPED)));
}
