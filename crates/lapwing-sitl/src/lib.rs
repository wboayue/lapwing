//! [![github]](https://github.com/wboayue/lapwing)&ensp;[![crates-io]](https://crates.io/crates/lapwing-sitl)&ensp;[![license]](https://opensource.org/licenses/MIT)
//!
//! [github]: https://img.shields.io/badge/github-8da0cb?style=for-the-badge&labelColor=555555&logo=github
//! [crates-io]: https://img.shields.io/badge/crates.io-fc8d62?style=for-the-badge&labelColor=555555&logo=rust
//! [license]: https://img.shields.io/badge/License-MIT-blue.svg?style=for-the-badge&labelColor=555555
//!
//! <br>
//!
//! This library runs the [Lapwing](https://crates.io/crates/lapwing) flight controller
//! in simulation. Simulation allows safe refining of the flight control logic before real-world deployment.
//! The flight-control core (traits, guidance, stabilizers, mixers, [`lapwing::FlightLoop`]) lives in the
//! `lapwing` crate; this crate adds the simulator-independent software-in-the-loop harness
//! around it: joystick and scripted commanders, an autotune flight's commander and log
//! ([`autotune`]), and the real-time runner ([`RealTimeRunner`])
//! with graceful shutdown ([`ShutdownSignal`]), per-tick CSV recording ([`recorder`]), an
//! estimator recorded against the truth ([`estimation`]), and answers to the link's diagnostics
//! requests ([`diagnostics`]). Telemetry goes over the native link
//! (`lapwing-link`'s `LinkPublisher`), and `lapwing-bridge` speaks MAVLink for it. Each simulator backend is its own crate, e.g.
//! [`lapwing-sitl-realflight`](https://crates.io/crates/lapwing-sitl-realflight).
//! See the following document for an [architecture overview](https://github.com/wboayue/lapwing/blob/main/architecture.md).
//!
//! Checkout [README](https://github.com/wboayue/lapwing/blob/main/crates/lapwing-sitl/README.md) to get started.
//!
//! [![Watch the demo](https://img.youtube.com/vi/KsTX3pH_htg/0.jpg)](https://youtu.be/KsTX3pH_htg)
//!

/// The flight-control core this crate is built on, re-exported so users can reach the exact
/// version it uses (`lapwing_sitl::lapwing::FlightLoop`) without a second copy.
pub use lapwing;

/// The Lapwing commit this crate was built from: its first 10 hex digits, plus `-dirty.`
/// and 8 hex digits of a hash of the uncommitted changes to the crates, `Cargo.toml`, and
/// `Cargo.lock` when there are any;
/// `unknown` outside the repo (a crates.io build). [`RealTimeRunner`] logs it before the first
/// tick, so each run's log names the build that flew.
///
/// # Examples
///
/// ```
/// let build = lapwing_sitl::BUILD;
/// assert!(build == "unknown" || build.len() >= 10);
/// ```
pub const BUILD: &str = env!("LAPWING_BUILD");

pub mod autotune;
pub mod cli;
pub mod commanders;
pub mod diagnostics;
pub mod estimation;
pub mod hil;
pub mod recorder;
pub mod runner;
pub mod shutdown;
pub mod sidecar;

#[doc(inline)]
pub use runner::RealTimeRunner;
#[doc(inline)]
pub use shutdown::ShutdownSignal;
