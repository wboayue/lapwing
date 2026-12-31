//! Hardware-independent [`Commander`](crate::Commander) implementations.
//!
//! Commanders that need an OS, files, or input devices (joysticks, CSV scripts) live in
//! `lapwing-sitl`; they build on the ones here.

mod arm_hold;
pub mod arming;
pub mod autotune_hold;
pub mod crash;
pub mod estimator_failsafe;
pub mod failsafe;
pub mod liftoff;
pub mod maneuver;
mod tilt;
pub mod touchdown;
pub mod tune_hold;
pub mod waypoint;

pub(crate) use arm_hold::ArmHold;
#[doc(inline)]
pub use arm_hold::DEFAULT_REARM_QUIET_S;
#[doc(inline)]
pub use arming::{ArmBlocker, ArmBlockers};
#[doc(inline)]
pub use autotune_hold::{AutotuneHold, AutotuneHoldConfig, DEFAULT_OVERRIDE_STICK};
#[doc(inline)]
pub use crash::{
    CrashCheckConfig, CrashDetector, CrashDisarm, DEFAULT_CRASH_ACCEL_FILTER_S,
    DEFAULT_CRASH_MAX_ACCEL_MPS2, DEFAULT_CRASH_MAX_SPEED_MPS, DEFAULT_CRASH_MIN_LEAN_RAD,
    DEFAULT_CRASH_TILT_ERROR_RAD, DEFAULT_CRASH_TRIGGER_S, DEFAULT_MAX_ARM_LEAN_RAD,
};
#[doc(inline)]
pub use estimator_failsafe::{DEFAULT_LOST_FOR_S, EstimatorFailsafe, EstimatorFailsafeConfig};
#[doc(inline)]
pub use failsafe::{
    DEFAULT_FAILSAFE_TIMEOUT_S, DEFAULT_HOLD_SPEED_MPS, DEFAULT_RATE_STREAM_TIMEOUT_S,
    DEFAULT_TAKEOVER_STICK_DELTA, FailsafeCommander, FailsafeConfig, Fallback, HoldCommander,
    LinkedCommander,
};
#[doc(inline)]
pub use liftoff::{
    DEFAULT_LIFTOFF_HEIGHT_M, DEFAULT_LIFTOFF_MIN_LEAN_RAD, DEFAULT_LIFTOFF_TILT_ERROR_RAD,
    DEFAULT_LIFTOFF_TRIGGER_S, LiftoffGuard, LiftoffGuardConfig,
};
#[doc(inline)]
pub use maneuver::{Maneuver, ManeuverConfig, ManeuverRunner};
#[doc(inline)]
pub use touchdown::{
    DEFAULT_ACCEL_FILTER_S, DEFAULT_CUT_S, DEFAULT_FALL_ACCEL_MPS2, DEFAULT_FALL_WINDOW_S,
    DEFAULT_MAX_AIRSPEED_MPS, DEFAULT_MAX_GROUND_SPEED_MPS, DEFAULT_MAX_ROTATION_RADPS,
    DEFAULT_STILL_ACCEL_MPS2, DEFAULT_STOPPED_MPS, DEFAULT_TOUCHDOWN_HOLD_S, DescendStep,
    DescendTouchdown, DescendTouchdownConfig, TouchdownConfig, TouchdownDetector,
};
#[doc(inline)]
pub use tune_hold::{PlaneTuneHold, PlaneTuneHoldConfig};
#[doc(inline)]
pub use waypoint::{EmptyWaypoints, RouteEnd, WaypointFollower};
