//! `stable-flight-pilot`: the companion computer's one program for a Stable Flight flight
//! controller. It owns the flight controller's native link
//! ([`stable-flight-link`](stable_flight_link)) and shares it among [`Service`]s: today the
//! MAVLink ground-station bridge ([`stable-flight-bridge`](stable_flight_bridge)) and the
//! mission service; planners later. One service at a time, the active source, commands the vehicle.
//! Usage, the HTTP routes, events, and exit codes: the crate README.
//!
//! - [`Hub`]: the link, the flight log, and the services, one pass at a time.
//! - [`Service`]: what the hub hosts.
//! - [`MissionService`]: flies the plan a ground station uploads ([`MissionPlan`]).
//! - [`plan`]: a QGC plan file read into a mission, for `POST /mission`.
//! - [`fc`]: the flight controller as its heartbeat shows it; [`events`] and [`status`]: what
//!   an agent reads (`GET /status`, `GET /events`, `--json`).
//! - [`run`]: the program.

pub mod events;
pub mod fc;
mod hub;
mod idle;
mod link;
mod mission;
pub mod plan;
pub mod run;
mod service;
pub mod status;

pub use hub::{Activity, FlightLog, Hub, UnknownService};
pub use link::{LinkAddr, LinkAddrError, TransportRx, TransportTx};
pub use mission::{
    DEFAULT_CRUISE_SPEED_MPS, DEFAULT_RETURN_ALTITUDE_M, MISSION, MissionPlan, MissionService,
    Settings,
};
pub use service::{GCS, Service, ServiceActivity};
