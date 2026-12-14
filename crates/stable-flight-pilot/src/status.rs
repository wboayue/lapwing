//! What `GET /status` answers: [`Status`], and the HTTP routes the pilot adds to the bridge's
//! server ([`Api`]).

use std::sync::{Arc, Mutex, MutexGuard, PoisonError};

use serde::Serialize;
use stable_flight_bridge::http::{Response, Routes, error_body, method_not_allowed};
use stable_flight_link::stable_flight::Vec3;
use stable_flight_mavlink::FlatEarth;

use crate::events::{EventLog, EventPage, MissionStatus};
use crate::fc::FcHeartbeat;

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

/// The pilot's HTTP routes over [`Shared`]:
///
/// - `GET /status`: [`Status`] as JSON;
/// - `GET /events?since=<seq>`: the events numbered after `seq` (default 0, every event kept)
///   as an [`EventPage`]; poll with the last page's `next`. `400` for a `since` that isn't a
///   whole number.
///
/// Another method on either path is `405`.
///
/// # Examples
///
/// ```
/// use std::sync::{Arc, Mutex};
///
/// use stable_flight_bridge::http::Routes;
/// use stable_flight_pilot::status::{Api, Shared};
///
/// let api = Api(Arc::new(Mutex::new(Shared::default())));
/// let (status, body) = api.route("GET", "/status", "", b"").expect("a pilot route");
/// assert_eq!(status, "200 OK");
/// assert_eq!(body, br#"{"fc":null,"position":null,"active_source":null,"services":[],"mission":null}"#);
/// ```
#[derive(Debug, Clone)]
pub struct Api(pub Arc<Mutex<Shared>>);

impl Api {
    fn shared(&self) -> MutexGuard<'_, Shared> {
        // The loop only copies plain data in, so a panic mid-update leaves nothing half-done
        // that matters more than the answer.
        self.0.lock().unwrap_or_else(PoisonError::into_inner)
    }
}

impl Routes for Api {
    fn route(&self, method: &str, path: &str, query: &str, _body: &[u8]) -> Option<Response> {
        let response = match path {
            "/status" if method == "GET" => json(&self.shared().status),
            "/events" if method == "GET" => match since(query) {
                Ok(seq) => json::<EventPage>(&self.shared().events.since(seq)),
                Err(why) => ("400 Bad Request", error_body(&why)),
            },
            "/status" | "/events" => method_not_allowed("GET"),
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

/// The `since` parameter of `query` (`a=1&since=3`), 0 without one.
fn since(query: &str) -> Result<u64, String> {
    let Some(value) = query
        .split('&')
        .find_map(|pair| pair.strip_prefix("since="))
    else {
        return Ok(0);
    };
    value
        .parse()
        .map_err(|_| format!("since={value} is not a whole number"))
}
