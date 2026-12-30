use std::time::Instant;

use assert2::check;
use lapwing_link::Downlink;
use lapwing_link::lapwing::home::Home;
use lapwing_link::lapwing::{ControlMode, FlightModeReport, Vec2, VehicleState};
use lapwing_mavlink::DEFAULT_ORIGIN;

use super::*;
use crate::events::{Event, MissionStatus};
use crate::mission::{MissionService, Settings};
use crate::service::Service;

mod arm;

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
                crashed: true,
                home: Default::default(),
            }),
            position: None,
            attitude: Some(Attitude {
                roll_deg: 10.0,
                pitch_deg: -5.0,
                heading_deg: 270.0,
            }),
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
    Api::new(
        Arc::new(Mutex::new(shared)),
        mission().1,
        ArmSwitch::default(),
    )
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
    check!(json["fc"]["crashed"] == true);
    check!(json["services"][0] == serde_json::json!({"name": "gcs", "alive": true}));
    check!(json["mission"] == serde_json::json!({"item": 2, "total": 5, "state": "active"}));
    check!(
        json["attitude"]
            == serde_json::json!({"roll_deg": 10.0, "pitch_deg": -5.0, "heading_deg": 270.0})
    );
}

#[test]
fn attitude_reads_degrees_with_a_compass_heading() {
    use lapwing_link::lapwing::nalgebra::UnitQuaternion;
    // (roll, pitch, yaw in degrees as flown, expected heading in degrees)
    let cases = [
        (0.0, 0.0, 0.0, 0.0),
        (20.0, -10.0, 90.0, 90.0),
        (-20.0, 10.0, -90.0, 270.0),
        (0.0, 0.0, 180.0, 180.0),
        (0.0, 0.0, -0.000_01, 0.0),
    ];
    for (roll_deg, pitch_deg, yaw_deg, heading_deg) in cases {
        let q = UnitQuaternion::from_euler_angles(
            f32::to_radians(roll_deg),
            f32::to_radians(pitch_deg),
            f32::to_radians(yaw_deg),
        );
        let attitude = Attitude::new(&q).expect("finite");
        check!((attitude.roll_deg - roll_deg).abs() < 1e-3, "{yaw_deg}");
        check!((attitude.pitch_deg - pitch_deg).abs() < 1e-3, "{yaw_deg}");
        check!(
            (attitude.heading_deg - heading_deg).abs() < 1e-3,
            "{yaw_deg}: {}",
            attitude.heading_deg
        );
        check!((0.0..360.0).contains(&attitude.heading_deg));
    }
}

#[test]
fn attitude_is_none_unless_finite() {
    use lapwing_link::lapwing::nalgebra::{Quaternion, UnitQuaternion};
    for v in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        let q = UnitQuaternion::new_unchecked(Quaternion::new(v, 0.0, 0.0, 0.0));
        check!(Attitude::new(&q).is_none(), "{v}");
    }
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
        ("GET", "/arm", "", "405 Method Not Allowed"),
        ("PUT", "/disarm", "", "405 Method Not Allowed"),
        ("POST", "/arm", "hold_s=0", "400 Bad Request"),
        ("POST", "/arm", "hold_s=3601", "400 Bad Request"),
        ("POST", "/arm", "hold_s=1.5", "400 Bad Request"),
        ("POST", "/arm", "hold_s=-1", "400 Bad Request"),
        // Only the exact query forces a disarm.
        ("POST", "/disarm", "force", "400 Bad Request"),
        ("POST", "/disarm", "force=", "400 Bad Request"),
        ("POST", "/disarm", "force=1", "400 Bad Request"),
        ("POST", "/disarm", "force=true", "400 Bad Request"),
        ("POST", "/disarm", "force=dropped", "400 Bad Request"),
        ("POST", "/disarm", "force=drop&hold_s=1", "400 Bad Request"),
        ("POST", "/disarm", "hold_s=1", "400 Bad Request"),
    ];
    for (method, path, query, expected) in cases {
        let (status, json) = json_of(api.route(method, path, query, b""));
        check!(status == expected, "{method} {path}?{query}");
        check!(json["error"].is_string(), "{method} {path}?{query}");
    }
    check!(api.route("GET", "/diagnostics/health", "", b"").is_none());
    check!(api.route("GET", "/", "", b"").is_none());
}

#[test]
fn answers_each_arm_outcome_with_its_status() {
    use lapwing_link::lapwing::commanders::{ArmBlocker, ArmBlockers};
    let tilt: ArmBlockers = [ArmBlocker::EstimatorTilt].into_iter().collect();
    let hold = std::time::Duration::from_secs(120);
    // (outcome, status, body less any error)
    let cases = [
        (
            ArmOutcome::Armed { hold },
            "200 OK",
            serde_json::json!({"result": "armed", "armed": true, "hold_s": 120}),
        ),
        (
            ArmOutcome::AlreadyArmed { hold: Some(hold) },
            "200 OK",
            serde_json::json!({"result": "already_armed", "armed": true, "hold_s": 120}),
        ),
        (
            ArmOutcome::AlreadyArmed { hold: None },
            "200 OK",
            serde_json::json!({"result": "already_armed", "armed": true, "hold_s": null}),
        ),
        (
            ArmOutcome::Disarmed,
            "200 OK",
            serde_json::json!({"result": "disarmed", "armed": false}),
        ),
        (
            ArmOutcome::AlreadyDisarmed,
            "200 OK",
            serde_json::json!({"result": "already_disarmed", "armed": false}),
        ),
        (
            ArmOutcome::Refused(tilt),
            "409 Conflict",
            serde_json::json!({"result": "refused", "armed": false, "blockers": ["EstimatorTilt"]}),
        ),
        (
            ArmOutcome::Refused(ArmBlockers::default()),
            "409 Conflict",
            serde_json::json!({"result": "refused", "armed": false, "blockers": []}),
        ),
        (
            ArmOutcome::Flying,
            "409 Conflict",
            serde_json::json!({"result": "flying", "armed": true}),
        ),
        (
            ArmOutcome::Busy("why"),
            "409 Conflict",
            serde_json::json!({"result": "busy"}),
        ),
        (
            ArmOutcome::NoFlightController,
            "503 Service Unavailable",
            serde_json::json!({"result": "no_flight_controller"}),
        ),
        (
            ArmOutcome::NoAnswer("why"),
            "504 Gateway Timeout",
            serde_json::json!({"result": "no_answer"}),
        ),
    ];
    for (outcome, expected, body) in cases {
        let (status, mut json) = json_of(Some(arm_response(outcome)));
        check!(status == expected, "{outcome:?}");
        let error = json.as_object_mut().and_then(|json| json.remove("error"));
        check!(
            error.is_some() == !expected.starts_with("200"),
            "{outcome:?}"
        );
        check!(json == body, "{outcome:?}");
    }
    let (_, json) = json_of(Some(arm_response(ArmOutcome::Refused(tilt))));
    let (_, quiet) = json_of(Some(arm_response(ArmOutcome::Refused(
        ArmBlockers::default(),
    ))));
    check!(
        json["error"] != quiet["error"],
        "a refusal with no blocker says why"
    );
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
            crashed: false,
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
    let api = Api::new(
        Arc::new(Mutex::new(Shared::default())),
        plan.clone(),
        ArmSwitch::default(),
    );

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
    let api = Api::new(
        Arc::new(Mutex::new(Shared::default())),
        plan.clone(),
        ArmSwitch::default(),
    );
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
