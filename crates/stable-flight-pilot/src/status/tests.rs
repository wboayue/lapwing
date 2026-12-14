use std::time::Instant;

use assert2::check;
use stable_flight_link::Downlink;
use stable_flight_link::stable_flight::home::Home;
use stable_flight_link::stable_flight::{ControlMode, FlightModeReport, Vec2, VehicleState};
use stable_flight_mavlink::DEFAULT_ORIGIN;

use super::*;
use crate::events::{Event, MissionStatus};
use crate::mission::{MissionService, Settings};
use crate::service::Service;

const SETTINGS: Settings = Settings {
    cruise_speed_mps: 5.0,
    return_altitude_m: 15.0,
};

/// A mission service placing plans around the default origin, and its plan.
fn mission() -> (MissionService, MissionPlan) {
    let earth = FlatEarth::new(DEFAULT_ORIGIN).expect("valid origin");
    MissionService::new(Some(earth), SETTINGS)
}

fn api() -> Api {
    let mut shared = Shared {
        status: Status {
            fc: Some(FcHeartbeat {
                armed: true,
                mode: ControlMode::Attitude,
                flight_mode: Default::default(),
                link_ok: true,
                landed: Some(false),
                home: Default::default(),
            }),
            position: None,
            active_source: Some("gcs"),
            services: vec![ServiceStatus {
                name: "gcs",
                alive: true,
            }],
            mission: Some(MissionStatus {
                item: 2,
                total: 5,
                state: "active",
            }),
        },
        events: EventLog::default(),
    };
    shared.events.push(Event::Lost, 1.0);
    shared.events.push(Event::Armed { armed: true }, 2.0);
    Api::new(Arc::new(Mutex::new(shared)), mission().1)
}

fn json_of(response: Option<Response>) -> (&'static str, serde_json::Value) {
    let (status, body) = response.expect("a pilot route");
    let json = serde_json::from_slice(&body).expect("JSON body");
    (status, json)
}

#[test]
fn answers_status() {
    let (status, json) = json_of(api().route("GET", "/status", "", b""));
    check!(status == "200 OK");
    check!(json["active_source"] == "gcs");
    check!(json["fc"]["armed"] == true);
    check!(json["fc"]["landed"] == false);
    check!(json["services"][0] == serde_json::json!({"name": "gcs", "alive": true}));
    check!(json["mission"] == serde_json::json!({"item": 2, "total": 5, "state": "active"}));
}

#[test]
fn answers_events_after_since() {
    let api = api();
    // (query, expected sequence numbers)
    let cases = [
        ("", vec![1, 2]),
        ("since=0", vec![1, 2]),
        ("since=1", vec![2]),
        ("x=9&since=2", vec![]),
    ];
    for (query, seqs) in cases {
        let (status, json) = json_of(api.route("GET", "/events", query, b""));
        check!(status == "200 OK", "{query}");
        let got: Vec<_> = json["events"]
            .as_array()
            .expect("an events array")
            .iter()
            .filter_map(|e| e["seq"].as_u64())
            .collect();
        check!(got == seqs, "{query}");
        check!(json["next"] == 2, "{query}");
    }
}

#[test]
fn refuses_bad_requests_and_leaves_other_paths() {
    let api = api();
    // (method, path, query, expected status)
    let cases = [
        ("GET", "/events", "since=-1", "400 Bad Request"),
        ("GET", "/events", "since=abc", "400 Bad Request"),
        ("POST", "/status", "", "405 Method Not Allowed"),
        ("DELETE", "/events", "", "405 Method Not Allowed"),
        ("GET", "/mission", "", "405 Method Not Allowed"),
        ("GET", "/mission/start", "", "405 Method Not Allowed"),
        ("PUT", "/mission/pause", "", "405 Method Not Allowed"),
        ("GET", "/mission/continue", "", "405 Method Not Allowed"),
        ("DELETE", "/mission/clear", "", "405 Method Not Allowed"),
    ];
    for (method, path, query, expected) in cases {
        let (status, json) = json_of(api.route(method, path, query, b""));
        check!(status == expected, "{method} {path}?{query}");
        check!(json["error"].is_string(), "{method} {path}?{query}");
    }
    check!(api.route("GET", "/diagnostics/health", "", b"").is_none());
    check!(api.route("GET", "/", "", b"").is_none());
}

/// A plan file of `items`, as QGC saves one.
fn plan_file(items: &str) -> String {
    format!(
        r#"{{"fileType": "Plan", "version": 1, "mission": {{"version": 2, "items": [{items}]}}}}"#
    )
}

/// A takeoff to 10 m where the vehicle is, then a waypoint.
const ITEMS: &str = r#"
    {"type": "SimpleItem", "command": 22, "frame": 3, "params": [0, 0, 0, null, 0, 0, 10]},
    {"type": "SimpleItem", "command": 16, "frame": 3,
     "params": [0, 0, 0, null, 34.8846, -120.4033, 12]}"#;

/// `service` hearing a disarmed vehicle on the ground at the origin, home there.
fn on_the_ground(service: &mut MissionService) {
    let now = Instant::now();
    service.on_downlink(
        &Downlink::Heartbeat {
            armed: false,
            mode: ControlMode::Waypoint,
            flight_mode: FlightModeReport::default(),
            link_ok: true,
            landed: Some(true),
            home: Home {
                position_m: Some(Vec2::zeros()),
                altitude_m: Some(0.0),
            },
        },
        now,
    );
    service.on_downlink(&Downlink::State(VehicleState::default()), now);
}

fn post(api: &Api, path: &str, query: &str, body: &str) -> (&'static str, serde_json::Value) {
    json_of(api.route("POST", path, query, body.as_bytes()))
}

#[test]
fn an_uploaded_plan_starts_arming_pauses_continues_and_clears() {
    let (mut service, plan) = mission();
    let api = Api::new(Arc::new(Mutex::new(Shared::default())), plan.clone());

    let (status, json) = post(&api, "/mission/start", "", "");
    check!((status, json) == ("409 Conflict", serde_json::json!({"error": "no home yet"})));

    let (status, json) = post(&api, "/mission", "", &plan_file(ITEMS));
    check!((status, json) == ("200 OK", serde_json::json!({"items": 2})));
    check!(plan.items().len() == 2);

    on_the_ground(&mut service);
    let (status, json) = post(&api, "/mission/start", "item=5", "");
    check!(status == "409 Conflict");
    check!(json["error"] == "start past the plan's end");
    let (status, _) = post(&api, "/mission/start", "item=70000", "");
    check!(status == "409 Conflict", "past any plan's end");
    let (status, json) = post(&api, "/mission/start", "item=-1", "");
    check!(status == "400 Bad Request");
    check!(json["error"] == "item=-1 is not a whole number");
    check!(!service.claims_control(), "no start yet");

    let (status, json) = post(&api, "/mission/start", "", "");
    check!(
        (status, json)
            == (
                "200 OK",
                serde_json::json!({"item": 0, "total": 2, "state": "active"})
            )
    );
    check!(service.claims_control(), "arming the disarmed vehicle");

    let (status, json) = post(&api, "/mission", "", &plan_file(""));
    check!(status == "409 Conflict", "a mission commands the vehicle");
    check!(json["error"] == "the plan can't change while a mission commands the vehicle");
    let (status, _) = post(&api, "/mission/clear", "", "");
    check!(status == "409 Conflict");

    let (status, json) = post(&api, "/mission/pause", "", "");
    check!((status, json["state"].clone()) == ("200 OK", "paused".into()));
    let (status, json) = post(&api, "/mission/continue", "", "");
    check!((status, json["state"].clone()) == ("200 OK", "active".into()));

    let (status, json) = post(&api, "/mission/start", "item=1", "");
    check!(
        (status, json["item"].clone()) == ("200 OK", 1.into()),
        "a restart from item 1"
    );

    check!(plan.clone().take_over());
    let (status, json) = post(&api, "/mission/pause", "", "");
    check!(
        (status, json)
            == (
                "409 Conflict",
                serde_json::json!({"error": "no mission flying"})
            )
    );
    let (status, json) = post(&api, "/mission/clear", "", "");
    check!((status, json) == ("200 OK", serde_json::json!({"items": 0})));
    check!(plan.items().is_empty());
}

#[test]
fn refuses_a_plan_it_cannot_fly_and_keeps_the_last() {
    let (_service, plan) = mission();
    let api = Api::new(Arc::new(Mutex::new(Shared::default())), plan.clone());
    post(&api, "/mission", "", &plan_file(ITEMS));
    // (case, body, error)
    let cases = [
        (
            "no body",
            "",
            "not a plan file: EOF while parsing a value at line 1 column 0",
        ),
        (
            "a survey",
            &plan_file(r#"{"type": "ComplexItem", "complexItemType": "survey"}"#),
            "item 0: a survey complex item; this flies only simple items",
        ),
    ];
    for (case, body, error) in cases {
        let (status, json) = post(&api, "/mission", "", body);
        check!(status == "400 Bad Request", "{case}");
        check!(json["error"] == error, "{case}");
        check!(plan.items().len() == 2, "{case}: the last plan kept");
    }
}
