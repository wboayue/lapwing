//! The ground-station side of a Lapwing companion: presents a flight controller on the
//! native link ([`lapwing-link`](lapwing_link)) to a MAVLink v2 ground station such
//! as QGroundControl, as MAVLink system 1, component 1. It translates and never decides:
//! arming, failsafe, and param validation stay on the flight controller. The message mapping
//! and the HTTP routes are in the crate README.
//!
//! The host binary, `lapwing-pilot`, owns the flight controller's link and runs the
//! bridge as one of its services: it [`start`](BridgeArgs::start)s a [`Pump`] from the
//! command line, hands it every message the flight controller sends, and sends the uplinks it
//! returns.
//!
//! - [`BridgeArgs`]: the command-line options, and startup (ground station connection, HTTP
//!   server, param metadata).
//! - [`Pump`]: the ground station's I/O around the pure translation.
//! - [`http`]: the HTTP server's extension point for the host's own routes.
//! - [`Missions`]: where the mission plan a ground station uploads is kept, the host's
//!   mission service or a [`MissionList`].

mod args;
mod autotune;
mod autotune_calls;
mod bridge;
mod call;
mod cli;
mod commands;
mod connect;
mod diagnostics;
mod encode;
pub mod http;
mod interval;
mod metadata;
mod missions;
mod outbox;
mod param_calls;
mod param_save;
mod params;
mod pump;
mod setpoints;
mod state;
mod takeover;
#[cfg(test)]
mod test_support;
mod vehicle;

pub use args::{BridgeArgs, StartError};
pub use bridge::BridgeConfig;
pub use metadata::{UnreachableUrl, UriTooLong};
pub use missions::{
    MissionBusy, MissionList, MissionProgress, MissionRefused, MissionState, Missions,
};
pub use pump::{Activity, ErrorReport, GcsConnection, Pump};
pub use setpoints::ThrottleMode;
pub use vehicle::VehicleKind;
