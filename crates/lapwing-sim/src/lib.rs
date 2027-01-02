//! A deterministic rigid-body multirotor, airplane, tailsitter, and quadplane simulator for
//! Lapwing's closed-loop tests.
//!
//! [`SimCopter`], [`SimPlane`], [`SimTailsitter`], and [`SimQuadPlane`] are [`Vehicle`](lapwing::Vehicle)s a
//! [`FlightLoop`](lapwing::FlightLoop) flies in lockstep: each tick integrates the last
//! actuator command over the tick's `dt`, with no wall clock and only seeded noise, so the same
//! inputs give the same flight, bit for bit. They aim at plausible, repeatable dynamics for
//! `cargo test` and CI, not fidelity; RealFlight covers realism.
//!
//! - [`MultirotorModel`]: mass, inertia, motors, drag, ground friction. Motor geometry comes from
//!   the mixer's rows, so the simulated vehicle answers each moment the way the mixer expects.
//!   Optional [`ContactPoints`] rest it on points of its frame, where it can pivot and tip,
//!   instead of the level rest.
//! - [`FixedWingModel`]: mass, inertia, wing, [`AeroCoefficients`], surfaces, prop. The mixer's
//!   servo rows say which surfaces each servo moves. [`Start`] puts it in flight.
//! - [`TailsitterModel`]: the airplane's with its motors along the wing (differential thrust)
//!   and the surfaces in their [`PropWash`]; it rests on its tail and hovers nose up.
//! - [`QuadPlaneModel`]: the airplane's with [`LiftRotors`] along body `−z` and a pusher, a
//!   lift+cruise VTOL; it rests on its gear and hovers level.
//! - [`Wind`]: steady wind plus an optional deterministic [`Gust`].
//! - [`Perturbations`]: actuator delay, gyro noise and vibration, a disturbance moment, and
//!   motor mismatch, all off by default. Ranges to sweep, so a method that passes on them
//!   isn't fitted to one clean plant.
//! - [`airframes`]: physics paired with the configs that fly it ([`airframes::quad_x`],
//!   [`airframes::heavy_quad`], [`airframes::racer`], [`airframes::alia250`]
//!   (and [`airframes::alia250_back_transition`], which swings its nose up as X-Plane's does);
//!   [`airframes::plane`];
//!   [`airframes::tailsitter`]; [`airframes::quadplane`]).
//!
//! `no_std` with fixed-size math, so it can later drive hardware-in-the-loop runs.
//!
//! # Examples
//!
//! ```
//! use std::time::Duration;
//! use lapwing::guidance::copter::CopterGuidance;
//! use lapwing::stabilizers::copter::CopterStabilizer;
//! use lapwing::testing::{ConstantCommander, RecordingTelemetry};
//! use lapwing::{AttitudeCommand, Command, ControlInput, FlightLoop};
//! use lapwing_sim::{SimCopter, airframes};
//!
//! let airframe = airframes::quad_x();
//! let vehicle = SimCopter::new(airframe.model, &airframe.mixer).expect("valid airframe");
//! // Armed, level, full stick throttle.
//! let climb = Command::new(
//!     true,
//!     ControlInput::Attitude(AttitudeCommand { throttle: 1.0, ..Default::default() }),
//! );
//! let mut flight_loop = FlightLoop::new(
//!     ConstantCommander::new(climb),
//!     vehicle,
//!     CopterGuidance::new(airframe.guidance),
//!     CopterStabilizer::new(airframe.stabilizer),
//!     airframe.mixer,
//!     RecordingTelemetry::<16>::new(),
//! );
//! flight_loop.prime();
//! for _ in 0..500 {
//!     flight_loop.step(Duration::from_millis(4));
//! }
//! assert!(flight_loop.state().position_m.z > 2.0);
//! ```

#![cfg_attr(not(test), no_std)]

mod aero;
pub mod airframes;
mod body;
mod contact;
mod copter;
mod delay;
mod fixed_wing;
mod ground;
mod gyro;
mod lag;
mod lockstep;
mod model;
mod motors;
mod perturbations;
mod plane;
mod quadplane;
mod quadplane_model;
mod start;
mod surfaces;
mod tailsitter;
mod tailsitter_model;
mod wind;
mod wing;

pub use contact::{ContactPoints, MAX_CONTACT_POINTS};
pub use copter::SimCopter;
pub use fixed_wing::{
    AeroCoefficients, FixedWingModel, PitchTrimKnee, StallPitchUp, ThrustFalloff,
};
pub use model::{ModelError, MultirotorModel};
pub use perturbations::{GyroNoise, MAX_ACTUATOR_DELAY_S, Perturbations, Vibration};
pub use plane::SimPlane;
pub use quadplane::SimQuadPlane;
pub use quadplane_model::{EdgewisePitch, LiftRotors, QuadPlaneModel, SlowLag};
pub use start::Start;
pub use tailsitter::SimTailsitter;
pub use tailsitter_model::{
    BellyForces, DEFAULT_SINK_LOSS, PropWash, SinkLossCurve, TailsitterModel,
};
pub use wind::{Gust, Wind};
