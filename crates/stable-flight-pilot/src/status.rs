//! What `GET /status` answers: [`Status`], and the HTTP routes the pilot adds to the bridge's
//! server ([`Api`]): status, events, and the mission.

use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::time::Instant;

use serde::Serialize;
use stable_flight_bridge::http::{Response, Routes, error_body, method_not_allowed};
use stable_flight_bridge::{MissionRefused, Missions};
use stable_flight_link::stable_flight::Vec3;
use stable_flight_mavlink::FlatEarth;
use stable_flight_mavlink::mission::MissionItem;

use crate::events::{EventLog, EventPage, MissionStatus};
use crate::fc::FcHeartbeat;
use crate::mission::MissionPlan;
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
///   the vehicle.
///
/// Another method on any of these paths is `405`.
///
/// # Examples
///
/// ```
/// use std::sync::{Arc, Mutex};
///
/// use stable_flight_bridge::http::Routes;
/// use stable_flight_pilot::status::{Api, Shared};
/// use stable_flight_pilot::{DEFAULT_CRUISE_SPEED_MPS, DEFAULT_RETURN_ALTITUDE_M, MissionService, Settings};
///
/// let settings = Settings {
///     cruise_speed_mps: DEFAULT_CRUISE_SPEED_MPS,
///     return_altitude_m: DEFAULT_RETURN_ALTITUDE_M,
/// };
/// let (_service, plan) = MissionService::new(None, settings);
/// let api = Api::new(Arc::new(Mutex::new(Shared::default())), plan);
/// let (status, body) = api.route("GET", "/status", "", b"").expect("a pilot route");
/// assert_eq!(status, "200 OK");
/// assert_eq!(body, br#"{"fc":null,"position":null,"active_source":null,"services":[],"mission":null}"#);
/// let (status, _) = api.route("POST", "/mission/start", "", b"").expect("a pilot route");
/// assert_eq!(status, "409 Conflict");
/// ```
#[derive(Debug, Clone)]
pub struct Api {
    shared: Arc<Mutex<Shared>>,
    plan: MissionPlan,
}

impl Api {
    /// Routes over `shared`, which the pilot's loop updates, and the mission's `plan`.
    pub fn new(shared: Arc<Mutex<Shared>>, plan: MissionPlan) -> Self {
        Self { shared, plan }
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
            (_, "/status" | "/events") => method_not_allowed("GET"),
            (
                _,
                "/mission" | "/mission/start" | "/mission/pause" | "/mission/continue"
                | "/mission/clear",
            ) => method_not_allowed("POST"),
            _ => return None,
        };
        Some(response)
    }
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
