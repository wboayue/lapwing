//! What `GET /status` answers: [`Status`], and the HTTP routes the pilot adds to the bridge's
//! server ([`Api`]): status, events, the mission, and arming.

use std::sync::mpsc::Receiver;
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::time::{Duration, Instant};

use lapwing_bridge::http::{Response, Routes, error_body, method_not_allowed};
use lapwing_bridge::{MissionRefused, Missions};
use lapwing_link::lapwing::nalgebra::UnitQuaternion;
use lapwing_link::lapwing::{Vec3, euler_angles};
use lapwing_mavlink::FlatEarth;
use lapwing_mavlink::mission::MissionItem;
use serde::Serialize;

use crate::arm::{ArmOutcome, ArmSwitch, DEFAULT_HOLD, MAX_HOLD, MIN_HOLD};
use crate::events::{EventLog, EventPage, MissionStatus};
use crate::fc::FcHeartbeat;
use crate::mission::{MISSION, MissionPlan};
use crate::plan;

#[cfg(test)]
mod tests;

/// The pilot at a moment: the body of `GET /status`.
#[derive(Debug, Clone, Default, PartialEq, Serialize)]
pub struct Status {
    /// The flight controller's latest heartbeat; `null` while it isn't on the link.
    pub fc: Option<FcHeartbeat>,
    /// Where the vehicle is, from the flight controller's latest state; `null` while it isn't
    /// on the link or has no position.
    pub position: Option<Position>,
    /// How the vehicle is turned, from the flight controller's latest state; `null` while it
    /// isn't on the link or its attitude isn't finite.
    pub attitude: Option<Attitude>,
    /// The service that commands the flight controller; `null`: none.
    pub active_source: Option<&'static str>,
    /// Each service the pilot hosts.
    pub services: Vec<ServiceStatus>,
    /// Where the mission is; `null` before one starts, or after the plan changed.
    pub mission: Option<MissionStatus>,
}

/// Where the vehicle is: [`Status`]'s `position`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct Position {
    /// Local north of the flight controller's origin, in meters.
    pub north_m: f32,
    /// Local east of the origin, in meters.
    pub east_m: f32,
    /// Local up from the origin, in meters.
    pub up_m: f32,
    /// Latitude, north positive, through `--origin`; `null` with `--no-origin`.
    pub latitude_deg: Option<f64>,
    /// Longitude, east positive, through `--origin`; `null` with `--no-origin`.
    pub longitude_deg: Option<f64>,
    /// Altitude above mean sea level, in meters, through `--origin`; `null` with `--no-origin`.
    pub altitude_m: Option<f64>,
}

impl Position {
    /// `position_m` (local north, east, up, in meters), and where it is on the earth through
    /// `earth`; `None` unless every coordinate is finite.
    pub fn new(position_m: Vec3, earth: Option<&FlatEarth>) -> Option<Self> {
        if !position_m.iter().all(|v| v.is_finite()) {
            return None;
        }
        let global = earth.map(|earth| earth.project(position_m.into()));
        Some(Self {
            north_m: position_m.x,
            east_m: position_m.y,
            up_m: position_m.z,
            latitude_deg: global.map(|g| g.0),
            longitude_deg: global.map(|g| g.1),
            altitude_m: global.map(|g| g.2),
        })
    }
}

/// How the vehicle is turned: [`Status`]'s `attitude`, the flight controller's estimate as
/// Euler angles (yaw, then pitch, then roll, from north-east-down to the body's forward, right,
/// and down; [`euler_angles`]).
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct Attitude {
    /// Roll in degrees, right side down positive, in [-180, 180].
    pub roll_deg: f32,
    /// Pitch in degrees, nose up positive, in [-90, 90].
    pub pitch_deg: f32,
    /// Heading in degrees, clockwise from north seen from above, in [0, 360).
    pub heading_deg: f32,
}

impl Attitude {
    /// `attitude` (north-east-down to the body) in degrees; `None` unless every angle is finite.
    pub fn new(attitude: &UnitQuaternion<f32>) -> Option<Self> {
        let (roll_rad, pitch_rad, yaw_rad) = euler_angles(attitude);
        if ![roll_rad, pitch_rad, yaw_rad].iter().all(|a| a.is_finite()) {
            return None;
        }
        // `rem_euclid` maps west's negative yaw to the compass's 180..360.
        let heading_deg = yaw_rad.to_degrees().rem_euclid(360.0);
        Some(Self {
            roll_deg: roll_rad.to_degrees(),
            pitch_deg: pitch_rad.to_degrees(),
            // -0.0001° rounds up to 360.0 in f32: fold it back to north.
            heading_deg: if heading_deg >= 360.0 {
                0.0
            } else {
                heading_deg
            },
        })
    }
}

/// One service in [`Status`].
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct ServiceStatus {
    /// Its name, e.g. `gcs`.
    pub name: &'static str,
    /// Whatever drives it (the ground station for `gcs`) is alive.
    pub alive: bool,
}

/// What the pilot's loop shares with the HTTP server's thread: the latest status and events.
#[derive(Debug, Default)]
pub struct Shared {
    /// As of the loop's last pass.
    pub status: Status,
    /// Every event so far, up to the log's capacity.
    pub events: EventLog,
}

/// The pilot's HTTP routes over [`Shared`] and the mission's [`MissionPlan`]:
///
/// - `GET /status`: [`Status`] as JSON;
/// - `GET /events?since=<seq>`: the events numbered after `seq` (default 0, every event kept)
///   as an [`EventPage`]; poll with the last page's `next`. `400` for a `since` that isn't a
///   whole number;
/// - `POST /mission`, a QGC plan file as the body ([`plan::parse`]): replaces the plan, as a
///   ground station's upload does; `{"items": <count>}`. `400` for a plan it can't fly, `409`
///   while a mission commands the vehicle;
/// - `POST /mission/start?item=<n>`: flies the plan from item `n` (default 0), arming a
///   disarmed vehicle first ([`MissionPlan::start_arming`]); the mission's [`MissionStatus`].
///   `400` for an `item` that isn't a whole number, `409` for a start refused, with why;
/// - `POST /mission/pause`, `POST /mission/continue`: pauses or continues the mission
///   flying; its [`MissionStatus`]. `409` with no mission flying;
/// - `POST /mission/clear`: empties the plan; `{"items": 0}`. `409` while a mission commands
///   the vehicle;
/// - `POST /arm?hold_s=<n>`: arms the vehicle and holds the arm for `n` seconds (1 to 3600,
///   default 120; `400` outside), then disarms it ([`ArmService`](crate::arm::ArmService));
///   `POST /disarm`: disarms it, `POST /disarm?force=drop` even while guidance reads it in the
///   air, stopping a mission that commands it first; any other query is `400`. Each waits for
///   the flight controller (about 1.5 s for an arm with nothing blocking it, 10 s at most; the
///   server answers no other request meanwhile) and answers `{"result", ...}`:
///
///   | Result | Status | Also |
///   |---|---|---|
///   | `armed`, `already_armed` | `200` | `"armed": true`, `hold_s` (`null`: armed by another source, which keeps it) |
///   | `disarmed`, `already_disarmed` | `200` | `"armed": false` |
///   | `refused`: the flight controller didn't arm | `409` | `"armed": false`, `blockers` by name (none: the re-arm quiet after a touchdown, a crash, or an arm refused for its lean, or its link not handed over), `error` |
///   | `flying`: an unforced disarm with the vehicle in the air | `409` | `"armed": true`, `error` |
///   | `busy`: another source commands, or a request is pending | `409` | `error` |
///   | `no_flight_controller` | `503` | `error` |
///   | `no_answer`: the flight controller or the pilot didn't answer in time | `504` | `error` |
///
///   `flying` goes by guidance's `landed` reading false, which only altitude-hold, waypoint, and
///   land flight report: in attitude or rate flight a disarm goes through. `busy` is a mission
///   commanding the vehicle (a forced disarm stops it instead), another request pending, or
///   control taken mid-request.
///
/// Another method on any of these paths is `405`.
///
/// # Examples
///
/// ```
/// use std::sync::{Arc, Mutex};
///
/// use lapwing_bridge::http::Routes;
/// use lapwing_pilot::arm::{ArmConfig, ArmService};
/// use lapwing_pilot::status::{Api, Shared};
/// use lapwing_pilot::{DEFAULT_CRUISE_SPEED_MPS, DEFAULT_RETURN_ALTITUDE_M, MissionService, Settings};
///
/// let settings = Settings {
///     cruise_speed_mps: DEFAULT_CRUISE_SPEED_MPS,
///     return_altitude_m: DEFAULT_RETURN_ALTITUDE_M,
/// };
/// let (_service, plan) = MissionService::new(None, settings);
/// let (_arm, switch) = ArmService::new(ArmConfig::default());
/// let api = Api::new(Arc::new(Mutex::new(Shared::default())), plan, switch);
/// let (status, body) = api.route("GET", "/status", "", b"").expect("a pilot route");
/// assert_eq!(status, "200 OK");
/// assert_eq!(body, br#"{"fc":null,"position":null,"attitude":null,"active_source":null,"services":[],"mission":null}"#);
/// let (status, _) = api.route("POST", "/mission/start", "", b"").expect("a pilot route");
/// assert_eq!(status, "409 Conflict");
/// ```
#[derive(Debug, Clone)]
pub struct Api {
    shared: Arc<Mutex<Shared>>,
    plan: MissionPlan,
    arm: ArmSwitch,
}

/// How long `POST /arm` and `POST /disarm` wait for the arm service: past its longest request
/// (a 2 s health report, a 5 s arm, a second 2 s report), so only a pilot not stepping runs it
/// out.
const ARM_WAIT: Duration = Duration::from_secs(10);

/// The query that forces `POST /disarm`. The value names what it does to a vehicle in the air, so
/// a script that means only "disarm, please" (`force=1`, `force=true`) is refused, not obeyed.
const FORCE_DISARM: &str = "force=drop";

impl Api {
    /// Routes over `shared`, which the pilot's loop updates, the mission's `plan`, and the arm
    /// service's `arm` switch.
    pub fn new(shared: Arc<Mutex<Shared>>, plan: MissionPlan, arm: ArmSwitch) -> Self {
        Self { shared, plan, arm }
    }

    fn shared(&self) -> MutexGuard<'_, Shared> {
        // The loop only copies plain data in, so a panic mid-update leaves nothing half-done
        // that matters more than the answer.
        self.shared.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// `POST /mission`: the plan in `body` replaces the plan.
    fn upload(&self, body: &[u8]) -> Response {
        match plan::parse(body) {
            Ok(items) => self.replace(items),
            Err(why) => ("400 Bad Request", error_body(&why.to_string())),
        }
    }

    /// Replaces the plan with `items`.
    fn replace(&self, items: Vec<MissionItem>) -> Response {
        let count = items.len();
        match self.plan.clone().replace(items) {
            Ok(()) => json(&serde_json::json!({ "items": count })),
            Err(busy) => ("409 Conflict", error_body(&busy.to_string())),
        }
    }

    /// `POST /mission/start?item=<n>`.
    fn start(&self, query: &str) -> Response {
        let first = match number(query, "item") {
            Ok(first) => first.unwrap_or(0),
            Err(why) => return ("400 Bad Request", error_body(&why)),
        };
        // A plan holds at most `u16::MAX` items, so a start past that is past its end, which the
        // plan refuses.
        let first = u16::try_from(first).unwrap_or(u16::MAX);
        let started = self.plan.clone().start_arming(first, Instant::now());
        self.mission(started)
    }

    /// `POST /arm?hold_s=<n>`.
    fn arm(&self, query: &str) -> Response {
        let hold = match number(query, "hold_s") {
            Ok(None) => DEFAULT_HOLD,
            Ok(Some(s)) if (MIN_HOLD.as_secs()..=MAX_HOLD.as_secs()).contains(&s) => {
                Duration::from_secs(s)
            }
            Ok(Some(s)) => {
                let why = format!(
                    "hold_s={s} is outside {}..={} s",
                    MIN_HOLD.as_secs(),
                    MAX_HOLD.as_secs()
                );
                return ("400 Bad Request", error_body(&why));
            }
            Err(why) => return ("400 Bad Request", error_body(&why)),
        };
        self.arm_request(|| self.arm.arm(hold))
    }

    /// `POST /disarm`, or `POST /disarm?force=drop`.
    fn disarm(&self, query: &str) -> Response {
        match query {
            "" => self.arm_request(|| self.arm.disarm()),
            FORCE_DISARM => {
                // As a ground station's disarm does: a land flown by a mission holds control until
                // the vehicle disarms, so it would refuse the way out of a land that never does.
                self.plan.clone().take_over();
                Self::outcome(self.arm.force_disarm())
            }
            _ => {
                let why = format!(
                    "?{query} is neither empty nor {FORCE_DISARM}, which disarms even in the air: \
                     the vehicle drops"
                );
                ("400 Bad Request", error_body(&why))
            }
        }
    }

    /// Sends an arm or disarm request unless a mission commands the vehicle, and answers its
    /// outcome.
    fn arm_request(&self, submit: impl FnOnce() -> Receiver<ArmOutcome>) -> Response {
        if self.shared().status.active_source == Some(MISSION) {
            return arm_response(ArmOutcome::Busy("a mission commands the vehicle"));
        }
        Self::outcome(submit())
    }

    /// Waits for a request's `outcome` and answers it.
    fn outcome(outcome: Receiver<ArmOutcome>) -> Response {
        let outcome = outcome
            .recv_timeout(ARM_WAIT)
            .unwrap_or(ArmOutcome::NoAnswer(
                "the pilot's arm service didn't answer",
            ));
        arm_response(outcome)
    }

    /// The mission's status after `done`, or why it was refused.
    fn mission(&self, done: Result<(), MissionRefused>) -> Response {
        match done {
            Ok(()) => json(&self.plan.progress().map(MissionStatus::from)),
            Err(why) => ("409 Conflict", error_body(&why.to_string())),
        }
    }
}

impl Routes for Api {
    fn route(&self, method: &str, path: &str, query: &str, body: &[u8]) -> Option<Response> {
        let response = match (method, path) {
            ("GET", "/status") => json(&self.shared().status),
            ("GET", "/events") => match number(query, "since") {
                Ok(seq) => json::<EventPage>(&self.shared().events.since(seq.unwrap_or(0))),
                Err(why) => ("400 Bad Request", error_body(&why)),
            },
            ("POST", "/mission") => self.upload(body),
            ("POST", "/mission/start") => self.start(query),
            ("POST", "/mission/pause") => self.mission(self.plan.clone().pause(true)),
            ("POST", "/mission/continue") => self.mission(self.plan.clone().pause(false)),
            ("POST", "/mission/clear") => self.replace(Vec::new()),
            ("POST", "/arm") => self.arm(query),
            ("POST", "/disarm") => self.disarm(query),
            (_, "/status" | "/events") => method_not_allowed("GET"),
            (
                _,
                "/mission" | "/mission/start" | "/mission/pause" | "/mission/continue"
                | "/mission/clear" | "/arm" | "/disarm",
            ) => method_not_allowed("POST"),
            _ => return None,
        };
        Some(response)
    }
}

/// The HTTP answer to an arm or disarm's `outcome`: see [`Api`].
fn arm_response(outcome: ArmOutcome) -> Response {
    let hold_s = |hold: Option<Duration>| hold.map(|hold| hold.as_secs());
    let (status, body) = match outcome {
        ArmOutcome::Armed { hold } => (
            "200 OK",
            serde_json::json!({"result": "armed", "armed": true, "hold_s": hold.as_secs()}),
        ),
        ArmOutcome::AlreadyArmed { hold } => (
            "200 OK",
            serde_json::json!({"result": "already_armed", "armed": true, "hold_s": hold_s(hold)}),
        ),
        ArmOutcome::Disarmed => (
            "200 OK",
            serde_json::json!({"result": "disarmed", "armed": false}),
        ),
        ArmOutcome::AlreadyDisarmed => (
            "200 OK",
            serde_json::json!({"result": "already_disarmed", "armed": false}),
        ),
        ArmOutcome::Refused(blockers) => {
            let error = if blockers.is_empty() {
                "the flight controller didn't arm and names no blocker: the re-arm quiet after \
                 a touchdown (FS_REARM_QUIET), or after a crash, a tipped liftoff, or an arm \
                 refused for its lean (FS_CRASH_QUIET), or its link not handed over yet"
            } else {
                "the flight controller refuses to arm: its arm blockers stand"
            };
            (
                "409 Conflict",
                serde_json::json!({
                    "result": "refused",
                    "armed": false,
                    "blockers": blockers,
                    "error": error,
                }),
            )
        }
        ArmOutcome::Flying => (
            "409 Conflict",
            serde_json::json!({
                "result": "flying",
                "armed": true,
                "error": "guidance reads the vehicle in the air: land it first; one seen standing \
                          on the ground disarms with ?force=drop, which drops one that isn't",
            }),
        ),
        ArmOutcome::Busy(why) => (
            "409 Conflict",
            serde_json::json!({"result": "busy", "error": why}),
        ),
        ArmOutcome::NoFlightController => (
            "503 Service Unavailable",
            serde_json::json!({
                "result": "no_flight_controller",
                "error": "no flight controller on the link",
            }),
        ),
        ArmOutcome::NoAnswer(why) => (
            "504 Gateway Timeout",
            serde_json::json!({"result": "no_answer", "error": why}),
        ),
    };
    // A JSON value always serializes.
    (status, serde_json::to_vec(&body).unwrap_or_default())
}

/// `200` with `value` as JSON.
fn json<V: Serialize>(value: &V) -> Response {
    // The pilot's types have no map keys or other shape JSON can't hold, so they always
    // serialize.
    ("200 OK", serde_json::to_vec(value).unwrap_or_default())
}

/// The whole number `query` (`a=1&since=3`) gives parameter `name`; `None` without one.
fn number(query: &str, name: &str) -> Result<Option<u64>, String> {
    let Some(value) = query.split('&').find_map(|pair| {
        pair.strip_prefix(name)
            .and_then(|rest| rest.strip_prefix('='))
    }) else {
        return Ok(None);
    };
    value
        .parse()
        .map(Some)
        .map_err(|_| format!("{name}={value} is not a whole number"))
}
