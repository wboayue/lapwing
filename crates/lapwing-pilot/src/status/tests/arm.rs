//! `POST /arm` and `POST /disarm` end to end: the pilot's routes, its hub (the ground station,
//! the mission, and the arm service), and a flight controller on a loopback, whose stack is a
//! board's: `FcLink::wire_linked` feeding a `CrashDisarm` over an `EstimatorFailsafe` over a
//! `FailsafeCommander` (`LinkCommander`, `HoldCommander`) in a `FlightLoop`, answering health
//! requests with its arm blockers and flying `lapwing-sim`'s copter. A mission started over HTTP flies on the same rig.
//! Both sides step on one synthetic clock; each route runs on its own thread, as the
//! HTTP server's does.

use std::thread;
use std::time::Duration;

use lapwing::commanders::{
    CrashCheckConfig, CrashDisarm, EstimatorFailsafe, EstimatorFailsafeConfig, FailsafeCommander,
    FailsafeConfig, HoldCommander,
};
use lapwing::estimation::EstimatorHealth;
use lapwing::guidance::copter::CopterGuidance;
use lapwing::mixers::TableMixer;
use lapwing::stabilizers::copter::CopterStabilizer;
use lapwing::{FlightLoop, Guidance};
use lapwing_bridge::{BridgeConfig, MissionState, Missions, Pump};
use lapwing_link::commander::LinkCommander;
use lapwing_link::diagnostics::{DiagnosticsReply, DiagnosticsRequest, HealthReport};
use lapwing_link::fc::{FcLink, FcLinkConfig, FcPoller};
use lapwing_link::loopback::{Loopback, LoopbackLink, LoopbackRx, LoopbackTx};
use lapwing_link::publisher::LinkPublisher;
use lapwing_link::{MAX_FRAME_LEN, RecvMessage, SendMessage, Uplink};
use lapwing_mavlink::mavlink::MavHeader;
use lapwing_mavlink::mavlink::common::{COMMAND_LONG_DATA, MavCmd, MavMessage};
use lapwing_mavlink::testing::MockConnection;
use lapwing_sim::{SimCopter, Start, airframes};

use super::*;
use serde_json::Value;

use crate::arm::{ARM, ArmConfig, ArmService, YieldingMissions};
use crate::hub::Hub;
use crate::service::GCS;

const DEPTH: usize = 256;
/// One flight loop tick and one pilot pass.
const DT: Duration = Duration::from_millis(10);
/// Passes a route may take: 20 s, past the arm service's longest request (9 s).
const MAX_PASSES: usize = 2000;

const GROUND_STATION: MavHeader = MavHeader {
    system_id: 255,
    component_id: 190,
    sequence: 0,
};

type Commander<'a> =
    CrashDisarm<EstimatorFailsafe<FailsafeCommander<LinkCommander<'a>, HoldCommander>>>;
type Fc<'a> = FlightLoop<
    Commander<'a>,
    SimCopter,
    CopterGuidance,
    CopterStabilizer,
    TableMixer<4>,
    LinkPublisher<'a, LoopbackTx<'a, DEPTH>>,
>;

/// The flight controller's end of the link.
enum FcEnd<'a> {
    /// A board's stack, trusting `health`; answering health requests when `answers`.
    Stack {
        poller: Box<FcPoller<'a, LoopbackRx<'a, DEPTH>>>,
        flight_loop: Box<Fc<'a>>,
        health: EstimatorHealth,
        answers: bool,
    },
    /// Sends `heartbeat` each pass, if any, and nothing else.
    Scripted {
        link: Box<LoopbackLink<'a, DEPTH>>,
        heartbeat: Option<Box<lapwing_link::Downlink>>,
    },
}

/// The pilot and the flight controller on one clock.
struct Rig<'a> {
    hub: Hub<LoopbackRx<'a, DEPTH>, LoopbackTx<'a, DEPTH>>,
    fc: FcEnd<'a>,
    shared: Arc<Mutex<Shared>>,
    api: Api,
    plan: MissionPlan,
    switch: ArmSwitch,
    gcs: MockConnection,
    now: Instant,
}

/// Every part of the estimate trusted.
const TRUSTED: EstimatorHealth = EstimatorHealth {
    tilt: true,
    heading: true,
    vertical: true,
    horizontal: true,
};

impl<'a> Rig<'a> {
    /// The pilot as `run` composes it (the ground station on a mock connection, the mission,
    /// the arm service), on one end of `loopback`; `fc` the other end's.
    fn new(
        loopback: &'a Loopback<DEPTH>,
        fc: impl FnOnce(LoopbackLink<'a, DEPTH>) -> FcEnd<'a>,
    ) -> Self {
        let (pilot_end, fc_end) = loopback.split();
        let (rx, tx) = pilot_end.into_halves();
        let earth = FlatEarth::new(DEFAULT_ORIGIN).expect("valid origin");
        let settings = Settings {
            cruise_speed_mps: 5.0,
            return_altitude_m: 15.0,
        };
        let (mission, plan) = MissionService::new(Some(earth), settings);
        let (arm, switch) = ArmService::new(ArmConfig::default());
        let shared = Arc::new(Mutex::new(Shared::default()));
        let api = Api::new(Arc::clone(&shared), plan.clone(), switch.clone());
        let gcs = MockConnection::default();
        let pump = Pump::new(Box::new(gcs.clone()), BridgeConfig::default()).with_missions(
            Box::new(YieldingMissions {
                missions: plan.clone(),
                arm: switch.clone(),
            }),
        );
        let mut hub = Hub::new(rx, tx).with_earth(earth);
        hub.add_service(Box::new(pump));
        hub.add_service(Box::new(mission));
        hub.add_service(Box::new(arm));
        hub.set_active(GCS).expect("gcs is hosted");
        Self {
            hub,
            fc: fc(fc_end),
            shared,
            api,
            plan,
            switch,
            gcs,
            now: Instant::now(),
        }
    }

    /// A board's stack on `link` trusting `health`, answering health requests when `answers`,
    /// its copter starting at `start`.
    fn stack(
        fc_link: &'a mut FcLink<16, 8>,
        health: EstimatorHealth,
        answers: bool,
        start: Start,
    ) -> impl FnOnce(LoopbackLink<'a, DEPTH>) -> FcEnd<'a> {
        move |link| {
            let (rx, tx) = link.into_halves();
            let (poller, publisher, link_commander) =
                fc_link.wire_linked(rx, tx, FcLinkConfig::default());
            let failsafe = FailsafeCommander::new(
                link_commander,
                HoldCommander::default(),
                FailsafeConfig::default(),
            )
            .expect("valid config");
            let guarded = EstimatorFailsafe::new(failsafe, EstimatorFailsafeConfig::default())
                .expect("valid config");
            let commander =
                CrashDisarm::new(guarded, CrashCheckConfig::default()).expect("valid config");
            let airframe = airframes::quad_x();
            let mut flight_loop = FlightLoop::new(
                commander,
                SimCopter::new(airframe.model, &airframe.mixer)
                    .expect("valid airframe")
                    .with_start(start),
                CopterGuidance::new(airframe.guidance),
                CopterStabilizer::new(airframe.stabilizer),
                airframe.mixer,
                publisher,
            );
            flight_loop.prime();
            FcEnd::Stack {
                poller: Box::new(poller),
                flight_loop: Box::new(flight_loop),
                health,
                answers,
            }
        }
    }

    /// One flight loop tick, then one pilot pass, then the clock on by [`DT`].
    fn pass(&mut self) {
        match &mut self.fc {
            FcEnd::Stack {
                poller,
                flight_loop,
                health,
                answers,
            } => {
                let setpoint = flight_loop.limited_setpoint();
                let landed = flight_loop.guidance().landed();
                let touched_down = flight_loop.guidance().touched_down();
                flight_loop
                    .commander_mut()
                    .update(setpoint, landed, touched_down, false, *health);
                poller
                    .poll(flight_loop.as_mut())
                    .expect("loopback receives");
                while let Some(request) = poller.diagnostics_request() {
                    if *answers && request == DiagnosticsRequest::Health {
                        let report = HealthReport {
                            estimator: *health,
                            arm_blockers: flight_loop.commander().arm_blockers(),
                            ..HealthReport::default()
                        };
                        poller.reply_diagnostics(DiagnosticsReply::Health(report));
                    }
                }
                flight_loop.step(DT);
            }
            FcEnd::Scripted { link, heartbeat } => {
                if let Some(heartbeat) = heartbeat {
                    link.send_message(heartbeat.as_ref(), &mut [0u8; MAX_FRAME_LEN])
                        .expect("loopback has room");
                }
                while link
                    .recv_message::<Uplink>(&mut [0u8; MAX_FRAME_LEN])
                    .expect("valid uplink")
                    .is_some()
                {}
            }
        }
        self.hub.step(self.now);
        let status = self.hub.status(self.now);
        self.shared.lock().expect("not poisoned").status = status;
        self.now += DT;
    }

    fn passes(&mut self, duration: Duration) {
        for _ in 0..duration.as_millis() / DT.as_millis() {
            self.pass();
        }
    }

    /// `POST <path>?<query>` answered while both sides step: its status and JSON body.
    ///
    /// Deterministic in synthetic time: passes run only once the request reaches the arm
    /// service, and stop at the pass that sends its outcome, however the OS schedules the
    /// route's thread. A route that answers without the service (a mission commanding, a bad
    /// query, a request already pending) runs no pass.
    fn post(&mut self, path: &'static str, query: &'static str) -> (&'static str, Value) {
        let api = self.api.clone();
        let submitted = self.switch.submitted();
        let answered = self.switch.answered();
        let (status, body) = thread::scope(|scope| {
            let route = scope.spawn(move || api.route("POST", path, query, b""));
            let mut passes = 0;
            while self.switch.answered() == answered && !route.is_finished() {
                if self.switch.submitted() == submitted {
                    thread::yield_now();
                    continue;
                }
                assert!(
                    passes < MAX_PASSES,
                    "{path}: no answer in {MAX_PASSES} passes"
                );
                self.pass();
                passes += 1;
            }
            route.join().expect("route ran").expect("a pilot route")
        });
        (status, serde_json::from_slice(&body).expect("JSON body"))
    }

    /// Whether the flight controller's flight loop is armed.
    fn fc_armed(&self) -> bool {
        match &self.fc {
            FcEnd::Stack { flight_loop, .. } => flight_loop.armed(),
            FcEnd::Scripted { .. } => panic!("a scripted flight controller"),
        }
    }

    /// `GET /status` as JSON.
    fn status(&self) -> Value {
        let (status, body) = self
            .api
            .route("GET", "/status", "", b"")
            .expect("a pilot route");
        assert!(status == "200 OK");
        serde_json::from_slice(&body).expect("JSON body")
    }

    /// Whether the arm service is alive (arming, holding, or disarming) in `GET /status`.
    fn arm_alive(&self) -> bool {
        let status = self.status();
        let services = status["services"].as_array().expect("services");
        services
            .iter()
            .any(|s| s["name"] == ARM && s["alive"] == true)
    }

    /// Steps until the flight controller is on the link and the ground station has its
    /// heartbeat.
    fn connect(&mut self) {
        self.passes(Duration::from_millis(500));
    }
}

/// A rig whose flight controller runs a board's stack trusting `health`.
macro_rules! rig {
    ($rig:ident, $health:expr) => {
        rig!($rig, $health, true)
    };
    ($rig:ident, $health:expr, $answers:expr) => {
        rig!($rig, $health, $answers, Start::level(0.0, 0.0, 0.0))
    };
    ($rig:ident, $health:expr, $answers:expr, $start:expr) => {
        let loopback = Loopback::<DEPTH>::new();
        let mut fc_link = FcLink::<16, 8>::new();
        let mut $rig = Rig::new(
            &loopback,
            Rig::stack(&mut fc_link, $health, $answers, $start),
        );
        $rig.connect();
    };
}

/// No source heartbeats the flight controller before the arm: the arm service must heartbeat
/// it for the 1 s handover from its link failsafe first, or the arm is dropped.
#[test]
fn arms_holds_and_disarms_through_the_routes() {
    rig!(rig, TRUSTED);
    let status = rig.status();
    check!(status["fc"]["armed"] == false);
    check!(status["fc"]["link_ok"] == false, "no source heartbeats it");

    let (status, json) = rig.post("/arm", "");
    check!(status == "200 OK");
    check!(json == serde_json::json!({"result": "armed", "armed": true, "hold_s": 120}));
    rig.passes(Duration::from_secs(1));
    check!(rig.fc_armed());
    let status = rig.status();
    check!(status["fc"]["armed"] == true);
    check!(status["fc"]["link_ok"] == true, "the hold heartbeats it");
    check!(status["active_source"] == ARM);
    check!(rig.arm_alive());

    let (status, json) = rig.post("/arm", "hold_s=300");
    check!(status == "200 OK");
    check!(
        json == serde_json::json!({"result": "already_armed", "armed": true, "hold_s": 300}),
        "the hold restarted"
    );

    let (status, json) = rig.post("/disarm", "");
    check!(status == "200 OK");
    check!(json == serde_json::json!({"result": "disarmed", "armed": false}));
    check!(!rig.fc_armed());
    rig.passes(Duration::from_millis(500));
    check!(rig.status()["fc"]["armed"] == false);
    check!(rig.status()["active_source"] == GCS);
    check!(!rig.arm_alive());

    let (status, json) = rig.post("/disarm", "");
    check!(status == "200 OK");
    check!(json == serde_json::json!({"result": "already_disarmed", "armed": false}));
}

#[test]
fn refuses_an_arm_naming_the_blockers() {
    let aligning = EstimatorHealth {
        tilt: false,
        ..TRUSTED
    };
    rig!(rig, aligning);
    let (status, json) = rig.post("/arm", "");
    check!(status == "409 Conflict");
    check!(json["result"] == "refused");
    check!(json["armed"] == false);
    check!(json["blockers"] == serde_json::json!(["EstimatorTilt"]));
    check!(json["error"].is_string());
    rig.passes(Duration::from_secs(2));
    check!(!rig.fc_armed());
    check!(rig.status()["active_source"] == GCS, "nothing claimed");
}

/// A copter lying on its back, its estimate trusted, is refused by name and never armed.
#[test]
fn refuses_to_arm_a_copter_upside_down() {
    let upside_down = Start {
        attitude: lapwing::nalgebra::UnitQuaternion::from_euler_angles(
            178f32.to_radians(),
            0.0,
            0.0,
        ),
        ..Start::level(0.0, 0.0, 0.0)
    };
    rig!(rig, TRUSTED, true, upside_down);
    let (status, json) = rig.post("/arm", "");
    check!(status == "409 Conflict");
    check!(json["result"] == "refused");
    check!(json["armed"] == false);
    check!(json["blockers"] == serde_json::json!(["Leaning"]));
    rig.passes(Duration::from_secs(2));
    check!(!rig.fc_armed());
}

#[test]
fn a_silent_flight_controller_is_no_answer() {
    rig!(rig, TRUSTED, false);
    let (status, json) = rig.post("/arm", "");
    check!(status == "504 Gateway Timeout");
    check!(json["result"] == "no_answer");
    check!(!rig.fc_armed());
}

#[test]
fn no_flight_controller_or_one_flying() {
    // (case, the flight controller's heartbeat, path, status, result)
    let flying = lapwing_link::Downlink::Heartbeat {
        armed: true,
        mode: ControlMode::AltitudeHold,
        flight_mode: FlightModeReport::default(),
        link_ok: true,
        landed: Some(false),
        crashed: false,
        home: Home::default(),
    };
    let cases = [
        (
            "none, arm",
            None,
            "/arm",
            "503 Service Unavailable",
            "no_flight_controller",
        ),
        (
            "none, disarm",
            None,
            "/disarm",
            "503 Service Unavailable",
            "no_flight_controller",
        ),
        ("flying", Some(flying), "/disarm", "409 Conflict", "flying"),
    ];
    for (case, heartbeat, path, expected, result) in cases {
        let loopback = Loopback::<DEPTH>::new();
        let mut rig = Rig::new(&loopback, |link| FcEnd::Scripted {
            link: Box::new(link),
            heartbeat: heartbeat.map(Box::new),
        });
        rig.connect();
        let (status, json) = rig.post(path, "");
        check!(status == expected, "{case}");
        check!(json["result"] == result, "{case}");
        check!(json["error"].is_string(), "{case}");
    }
}

#[test]
fn busy_while_a_mission_commands_or_a_request_is_pending() {
    rig!(rig, TRUSTED);
    rig.shared
        .lock()
        .expect("not poisoned")
        .status
        .active_source = Some(MISSION);
    for path in ["/arm", "/disarm"] {
        let (status, json) = rig.post(path, "");
        check!(status == "409 Conflict", "{path}");
        check!(json["result"] == "busy", "{path}");
        check!(json["error"] == "a mission commands the vehicle", "{path}");
    }
    rig.shared
        .lock()
        .expect("not poisoned")
        .status
        .active_source = Some(GCS);

    let pending = rig.switch.arm(Duration::from_secs(60));
    let (status, json) = rig.post("/disarm", "");
    check!(status == "409 Conflict");
    check!(json["error"] == "another arm or disarm is pending");
    drop(pending);
}

/// `?force=drop` disarms a vehicle in the air, taking it from the mission that commands it, as a
/// ground station's disarm does: a mission's land that never reads the ground holds control
/// until the vehicle disarms (#1068). Unforced, it stays refused.
#[test]
fn a_forced_disarm_takes_a_flying_vehicle_from_its_mission() {
    /// `NAV_TAKEOFF` to 5 m, at no place.
    const TAKEOFF: &str = r#"{"type": "SimpleItem", "command": 22, "frame": 3,
        "params": [0, 0, 0, null, 0, 0, 5]}"#;
    rig!(rig, TRUSTED);
    rig.passes(Duration::from_secs(1));
    let (status, json) =
        json_of(
            rig.api
                .route("POST", "/mission", "", plan_file(TAKEOFF).as_bytes()),
        );
    check!(status == "200 OK", "{json}");
    let (status, json) = rig.post("/mission/start", "");
    check!(status == "200 OK", "{json}");
    rig.passes(Duration::from_secs(4));
    check!(height_m(&rig) > 1.0, "flying");
    check!(rig.status()["active_source"] == MISSION);

    let (status, json) = rig.post("/disarm", "");
    check!(status == "409 Conflict");
    check!(json["result"] == "busy");
    check!(rig.fc_armed());

    let (status, json) = rig.post("/disarm", "force=drop");
    check!(status == "200 OK", "{json}");
    check!(json["result"] == "disarmed");
    check!(!rig.fc_armed());
    check!(rig.status()["active_source"] != MISSION);
    rig.passes(Duration::from_secs(2));
    check!(!rig.fc_armed(), "nothing re-arms it");
}

#[test]
fn the_hold_runs_out_and_disarms() {
    rig!(rig, TRUSTED);
    let (status, _) = rig.post("/arm", "hold_s=2");
    check!(status == "200 OK");
    rig.passes(Duration::from_millis(1500));
    check!(rig.fc_armed(), "within the hold");
    rig.passes(Duration::from_secs(2));
    check!(!rig.fc_armed(), "the hold ran out");
    check!(!rig.arm_alive());
    check!(rig.status()["active_source"] == GCS);
}

/// QGC's disarm takes control from the hold: it goes out in that pass, and the hold sends
/// nothing more.
#[test]
fn a_ground_station_disarm_takes_the_hold_back() {
    rig!(rig, TRUSTED);
    rig.post("/arm", "");
    rig.passes(Duration::from_millis(500));
    check!(rig.fc_armed());

    let disarm = MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
        target_system: 1,
        target_component: 1,
        command: MavCmd::MAV_CMD_COMPONENT_ARM_DISARM,
        param1: 0.0,
        ..COMMAND_LONG_DATA::default()
    });
    rig.gcs.push_received(GROUND_STATION, disarm);
    rig.passes(Duration::from_millis(100));
    check!(!rig.fc_armed());
    check!(rig.status()["active_source"] == GCS);
    check!(!rig.arm_alive());
    rig.passes(Duration::from_secs(1));
    check!(!rig.fc_armed(), "nothing re-arms it");
}

/// A mission started over HTTP outranks the hold, which ends: no neutral command competes
/// with the mission's.
#[test]
fn a_mission_start_ends_the_hold() {
    rig!(rig, TRUSTED);
    rig.post("/arm", "");
    rig.passes(Duration::from_millis(500));
    check!(rig.fc_armed());

    let (status, json) =
        json_of(
            rig.api
                .route("POST", "/mission", "", plan_file(ITEMS).as_bytes()),
        );
    check!(status == "200 OK", "{json}");
    let (status, json) = rig.post("/mission/start", "");
    check!(status == "200 OK", "{json}");
    rig.passes(Duration::from_millis(500));
    check!(rig.status()["active_source"] == MISSION);
    check!(!rig.arm_alive());
    check!(rig.fc_armed(), "the mission flies it");
}

/// The height of the flight controller's vehicle over the ground, in m.
fn height_m(rig: &Rig) -> f32 {
    match &rig.fc {
        FcEnd::Stack { flight_loop, .. } => flight_loop.state().position_m.z,
        FcEnd::Scripted { .. } => panic!("a scripted flight controller"),
    }
}

/// A mission that lands, started over HTTP with the copter disarmed on the ground, ends disarmed
/// and complete, with no sticks: a lone `NAV_LAND`, which arms it and lands where it stands
/// without leaving the ground (#1066), and one after a takeoff.
#[test]
fn a_mission_that_lands_ends_disarmed_and_complete() {
    /// `NAV_LAND` at no place: where the vehicle is.
    const LAND: &str = r#"{"type": "SimpleItem", "command": 21, "frame": 3,
        "params": [0, 0, 0, null, 0, 0, 0]}"#;
    /// `NAV_TAKEOFF` to 5 m, at no place.
    const TAKEOFF: &str = r#"{"type": "SimpleItem", "command": 22, "frame": 3,
        "params": [0, 0, 0, null, 0, 0, 5]}"#;
    let hop = format!("{TAKEOFF},{LAND}");
    // (case, items, the longest from the arm to the disarm in s, whether it leaves the ground)
    //
    // On the ground: the hold flown until the mission hears of the arm (0.2 s), the land's 1 s
    // touchdown hold, and 0.1 s of margin (measured 1.20 s). The hop: measured 11.9 s.
    let cases = [
        ("a lone land", LAND, 1.3, false),
        ("a hop", &hop, 20.0, true),
    ];
    for (case, items, within_s, climbs) in cases {
        rig!(rig, TRUSTED);
        rig.passes(Duration::from_secs(1));
        let (status, json) =
            json_of(
                rig.api
                    .route("POST", "/mission", "", plan_file(items).as_bytes()),
            );
        check!(status == "200 OK", "{case}: {json}");
        let (status, json) = rig.post("/mission/start", "");
        check!(status == "200 OK", "{case}: {json}");
        let (mut armed_passes, mut highest_m) = (0_u32, 0.0_f32);
        for _ in 0..MAX_PASSES {
            rig.pass();
            armed_passes += u32::from(rig.fc_armed());
            highest_m = highest_m.max(height_m(&rig));
            if armed_passes > 0 && !rig.fc_armed() {
                break;
            }
        }
        let armed_s = armed_passes as f32 * DT.as_secs_f32();
        let row = format!("{case}: armed {armed_s} s, up to {highest_m} m");
        check!(armed_passes > 0 && !rig.fc_armed(), "{row}: disarms");
        check!(armed_s <= within_s, "{row}");
        check!((highest_m > 4.0) == climbs, "{row}");
        check!(height_m(&rig) < 0.05, "{row}: on the ground");
        rig.passes(Duration::from_secs(2));
        let mission = rig.plan.progress().expect("started");
        check!(mission.state == MissionState::Complete, "{row}");
        check!(!rig.fc_armed(), "{row}: stays disarmed");
    }
}
