use assert2::check;
use stable_flight_link::stable_flight::ControlMode;

use super::*;
use crate::events::{Event, MissionStatus};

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
    Api(Arc::new(Mutex::new(shared)))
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
    ];
    for (method, path, query, expected) in cases {
        let (status, json) = json_of(api.route(method, path, query, b""));
        check!(status == expected, "{method} {path}?{query}");
        check!(json["error"].is_string(), "{method} {path}?{query}");
    }
    check!(api.route("GET", "/diagnostics/health", "", b"").is_none());
    check!(api.route("GET", "/", "", b"").is_none());
}
