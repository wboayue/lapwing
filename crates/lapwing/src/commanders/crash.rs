//! Disarming a copter that has crashed: see [`CrashDetector`] for the rule and [`CrashDisarm`]
//! for the commander that acts on it, and on a liftoff that tips ([`LiftoffGuard`]), and refuses
//! to arm a copter that leans.
//!
//! A copter that ends a crash upside down on the ground keeps its motors armed: guidance reads
//! it as landed and idles them, and nothing else notices (#986). ArduCopter disarms it from
//! `Copter::crash_check`, gated by `FS_CRASH_CHECK`; this is the same check.

use core::f32::consts::PI;

use crate::commanders::tilt::{check_angle, lean_rad, tilt_error_rad};
use crate::commanders::{
    ArmBlocker, ArmBlockers, ArmHold, DEFAULT_REARM_QUIET_S, EstimatorFailsafe, FailsafeCommander,
    Fallback, LiftoffGuard, LiftoffGuardConfig, LinkedCommander,
};
use crate::controllers::{InvalidConfig, check_limit, check_positive};
use crate::estimation::EstimatorHealth;
use crate::math::{DEG, lagged};
use crate::params::{ParamError, ParamTable, Params};
use crate::{Command, Commander, ControlInput, FailsafeState, Setpoint, Vec3, VehicleState};

mod params;
#[cfg(test)]
mod tests;

/// Default [`CrashCheckConfig::max_tilt_error_rad`], 30°: ArduCopter's
/// `CRASH_CHECK_ANGLE_DEVIATION_DEG`.
pub const DEFAULT_CRASH_TILT_ERROR_RAD: f32 = 30.0 * DEG;

/// Default [`CrashCheckConfig::min_lean_rad`], 15°: ArduCopter's `CRASH_CHECK_ANGLE_MIN_DEG`.
pub const DEFAULT_CRASH_MIN_LEAN_RAD: f32 = 15.0 * DEG;

/// Default [`CrashCheckConfig::max_accel_mps2`]: ArduCopter's `CRASH_CHECK_ACCEL_MAX`.
pub const DEFAULT_CRASH_MAX_ACCEL_MPS2: f32 = 3.0;

/// Default [`CrashCheckConfig::accel_filter_s`]: the time constant of ArduCopter's 1 Hz
/// acceleration filter (`LAND_DETECTOR_ACCEL_LPF_CUTOFF`), 1 / (2π · 1 Hz).
pub const DEFAULT_CRASH_ACCEL_FILTER_S: f32 = 1.0 / (2.0 * PI);

/// Default [`CrashCheckConfig::max_speed_mps`]: ArduCopter's `CRASH_CHECK_SPEED_MAX`.
pub const DEFAULT_CRASH_MAX_SPEED_MPS: f32 = 10.0;

/// Default [`CrashCheckConfig::trigger_s`]: ArduCopter's `CRASH_CHECK_TRIGGER_SEC`.
pub const DEFAULT_CRASH_TRIGGER_S: f32 = 2.0;

/// Default [`CrashCheckConfig::max_arm_lean_rad`], 30°: ArduCopter refuses to arm past its
/// `ATC_ANGLE_MAX` (the "Leaning" check in `AP_Arming_Copter::arm_checks`), 30° by default. PX4
/// refuses past 60°: up to 1.18, of roll or pitch (`FD_FAIL_R`, `FD_FAIL_P`); on its `main` since,
/// of tilt off the attitude setpoint, or off level without one (`FD_TILT_ERROR`).
pub const DEFAULT_MAX_ARM_LEAN_RAD: f32 = 30.0 * DEG;

/// How long after a disarm the lean is judged, in s: by then a vehicle falling through the air is
/// past the crash check's stillness limits. Its motors spin down first, and the acceleration
/// filter still holds what the vehicle flew. On `lapwing-sim` a disarmed copter read as still for
/// up to 0.21 s after a full-throttle pull-up (0.08 s from a steady lean into the wind), 0.29 s
/// with 0.17 s motors (#993). Longer: a copter disarmed leaning on the ground can be armed there
/// for longer.
const MIN_FALL_SHOWS_S: f32 = 0.5;

/// The same, in time constants of the acceleration filter
/// ([`CrashCheckConfig::accel_filter_s`]), for a filter slower than the default: at 0.5 s the sim's
/// copters read as still for up to 0.50 s (#993).
const FALL_SHOWS_FILTERS: f32 = 3.0;

/// When a [`CrashDetector`] reads a copter as crashed, how long a [`CrashDisarm`] holds it
/// disarmed after, and how far it may lean to arm.
///
/// Every default is ArduCopter's (`Copter::crash_check`). Against them, on `lapwing-sim` and
/// in RealFlight recordings of the Quail X4, the conditions held together for at most 0.15 s
/// in the air (a 51° liftoff upset that recovered, righting rolls from upside down, full stick
/// reversals), and from 2.15 s after the crashed Quail X4 came to rest on its back (#986).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CrashCheckConfig {
    /// Whether the check runs. Off, a crashed copter stays armed until something else disarms
    /// it. ArduCopter's `FS_CRASH_CHECK`. Defaults to `true`.
    pub enabled: bool,
    /// The tilt error, in rad, past which the copter counts as off its attitude setpoint: the
    /// angle between its thrust axis and the setpoint's, heading left out. Lower: a crash reads
    /// sooner, but a hard maneuver (a full stick reversal reaches 120° for a moment) comes
    /// closer to reading as one. Must be in [0, π]. Defaults to [`DEFAULT_CRASH_TILT_ERROR_RAD`].
    pub max_tilt_error_rad: f32,
    /// The lean from level, in rad, the copter must exceed: one sitting level on the ground,
    /// whatever its setpoint, never counts. Must be in [0, π]. Defaults to
    /// [`DEFAULT_CRASH_MIN_LEAN_RAD`].
    pub min_lean_rad: f32,
    /// The filtered acceleration, in m/s² (gravity out), below which the copter counts as not
    /// flying. Higher: a vibrating wreck still reads as still, but so may a slow tumble. While
    /// a righting roll ran past the tilt error it stayed above 4.7 m/s² (#986). Must be
    /// positive and finite. Defaults to [`DEFAULT_CRASH_MAX_ACCEL_MPS2`].
    pub max_accel_mps2: f32,
    /// The acceleration filter's time constant, in s. Longer: the jolts of a wreck on the
    /// ground (up to 25 m/s² for a tick in RealFlight) break the count less, but the impact
    /// takes longer to settle out. Must be positive and finite. Defaults to
    /// [`DEFAULT_CRASH_ACCEL_FILTER_S`].
    pub accel_filter_s: f32,
    /// The speed, in m/s, below which the copter counts as not flying; an unknown (NaN) speed
    /// passes, as ArduCopter's skips the test without a velocity. Must be positive and finite.
    /// Defaults to [`DEFAULT_CRASH_MAX_SPEED_MPS`].
    pub max_speed_mps: f32,
    /// How long, in s, every condition must hold without a break before the copter counts as
    /// crashed. Longer: a maneuver must stay off its setpoint, slow, longer to read as a crash,
    /// and a wreck spins its motors longer. Must be positive and finite. Defaults to
    /// [`DEFAULT_CRASH_TRIGGER_S`].
    pub trigger_s: f32,
    /// How long, in s, the inner commander's arm request must stay dropped after a crash disarm
    /// before a new one arms the vehicle: as [`EstimatorFailsafeConfig::rearm_quiet_s`] after a
    /// touchdown, set apart (`FS_CRASH_QUIET`). Must be non-negative and finite. Defaults to
    /// [`DEFAULT_REARM_QUIET_S`].
    ///
    /// [`EstimatorFailsafeConfig::rearm_quiet_s`]: crate::commanders::EstimatorFailsafeConfig::rearm_quiet_s
    pub rearm_quiet_s: f32,
    /// The most a copter at rest may lean from level, in rad, to arm: past it, on its side or
    /// back, an arm request is refused ([`ArmBlocker::Leaning`]). Lower: refuses on a gentler
    /// slope; higher: lets a copter arm that would tip rather than lift. π refuses no readable
    /// lean, for a vehicle that rests nose up. Not judged for the first 0.5 s after a disarm (or
    /// three [`accel_filter_s`](Self::accel_filter_s), if longer), when a falling copter may still
    /// read as at rest, unless a crash or a tip disarmed it. Apart from
    /// [`enabled`](Self::enabled). Must be in [0, π]. Defaults to [`DEFAULT_MAX_ARM_LEAN_RAD`].
    pub max_arm_lean_rad: f32,
}

impl Default for CrashCheckConfig {
    fn default() -> Self {
        Self {
            enabled: true,
            max_tilt_error_rad: DEFAULT_CRASH_TILT_ERROR_RAD,
            min_lean_rad: DEFAULT_CRASH_MIN_LEAN_RAD,
            max_accel_mps2: DEFAULT_CRASH_MAX_ACCEL_MPS2,
            accel_filter_s: DEFAULT_CRASH_ACCEL_FILTER_S,
            max_speed_mps: DEFAULT_CRASH_MAX_SPEED_MPS,
            trigger_s: DEFAULT_CRASH_TRIGGER_S,
            rearm_quiet_s: DEFAULT_REARM_QUIET_S,
            max_arm_lean_rad: DEFAULT_MAX_ARM_LEAN_RAD,
        }
    }
}

impl CrashCheckConfig {
    /// Checks the documented requirement of every field.
    ///
    /// # Errors
    ///
    /// [`InvalidConfig`] naming the first field out of range.
    ///
    /// # Examples
    ///
    /// ```
    /// use lapwing::commanders::CrashCheckConfig;
    ///
    /// let config = CrashCheckConfig { trigger_s: 0.0, ..CrashCheckConfig::default() };
    /// assert_eq!(config.validate().unwrap_err().to_string(), "trigger_s must be positive and finite");
    /// ```
    pub fn validate(&self) -> Result<(), InvalidConfig> {
        check_angle("max_tilt_error_rad", self.max_tilt_error_rad)?;
        check_angle("min_lean_rad", self.min_lean_rad)?;
        check_positive("max_accel_mps2", self.max_accel_mps2)?;
        check_positive("accel_filter_s", self.accel_filter_s)?;
        check_positive("max_speed_mps", self.max_speed_mps)?;
        check_positive("trigger_s", self.trigger_s)?;
        check_limit("rearm_quiet_s", self.rearm_quiet_s)?;
        check_angle("max_arm_lean_rad", self.max_arm_lean_rad)
    }
}

/// Reads a copter as crashed: far off its attitude setpoint, leaning, and neither accelerating
/// nor moving fast, all at once, for [`trigger_s`](CrashCheckConfig::trigger_s) without a break.
///
/// A copter flying a hard maneuver can be far off its setpoint, but it is then accelerating or
/// moving fast; one lying on its side or back after a crash is off its setpoint and still. So
/// each tick counts toward a crash when all of these hold, as in ArduCopter's
/// `Copter::crash_check`:
///
/// - the vehicle flew armed, with the check [`enabled`](CrashCheckConfig::enabled);
/// - the setpoint is a copter attitude ([`Setpoint::Attitude`]): body rates (acro, a flip)
///   are meant to leave the attitude, so they count nothing, as ArduCopter's ACRO and FLIP
///   modes opt out;
/// - the tilt error, the angle between the body's thrust axis and the setpoint's (heading left
///   out; a NaN roll or pitch target is level, as the stabilizer reads it), exceeds
///   [`max_tilt_error_rad`](CrashCheckConfig::max_tilt_error_rad);
/// - the lean from level exceeds [`min_lean_rad`](CrashCheckConfig::min_lean_rad);
/// - the world acceleration (gravity out), low-passed with
///   [`accel_filter_s`](CrashCheckConfig::accel_filter_s), is below
///   [`max_accel_mps2`](CrashCheckConfig::max_accel_mps2): the filter keeps a wreck's jolts on
///   the ground from breaking the count;
/// - the speed is below [`max_speed_mps`](CrashCheckConfig::max_speed_mps), or unknown (NaN).
///
/// Any tick that doesn't count starts the time over. It doesn't ask whether guidance reads
/// the vehicle landed, as ArduCopter's does: a copter on its back reads as landed (its thrust
/// pins it down), and the lean already leaves out one sitting level (#986).
///
/// The tilt error is taken against the setpoint as the stabilizer flies it, saturated to its
/// tilt limit ([`FlightLoop::limited_setpoint`](crate::FlightLoop::limited_setpoint)), as
/// ArduCopter measures against its own limited attitude target: a companion asking an absolute
/// roll of 80° gets a copter held at the 45° limit, and against the 80° that read as a 35° error
/// while it hung at the limit into a headwind, still enough for the other tests, disarming it in
/// the air (#986).
///
/// Input policy: a NaN or infinite attitude, tilt error, or acceleration makes the tick not
/// count, so unreadable data never disarms; a non-finite acceleration also leaves the filter as
/// it was. A `dt` that isn't positive and finite counts no time and doesn't move the filter.
///
/// # Examples
///
/// ```
/// use lapwing::commanders::{CrashCheckConfig, CrashDetector};
/// use lapwing::nalgebra::UnitQuaternion;
/// use lapwing::{AttitudeSetpoint, Setpoint, VehicleState};
///
/// let mut detector = CrashDetector::new(CrashCheckConfig::default())?;
/// let level = Setpoint::Attitude(AttitudeSetpoint::default());
/// // Upside down and still on the ground, asked to fly level.
/// let state = VehicleState {
///     attitude: UnitQuaternion::from_euler_angles(178f32.to_radians(), 0.0, 0.0),
///     ..Default::default()
/// };
/// for _ in 0..7 {
///     assert!(!detector.update(0.25, true, Some(&level), &state));
/// }
/// assert!(detector.update(0.25, true, Some(&level), &state)); // 2 s
/// # Ok::<(), lapwing::controllers::InvalidConfig>(())
/// ```
#[derive(Debug, Clone)]
pub struct CrashDetector {
    config: CrashCheckConfig,
    /// The world acceleration (gravity out), low-passed, in m/s².
    filtered_accel_mps2: Vec3,
    /// How long every condition has held without a break, in s.
    crashing_s: f32,
}

impl CrashDetector {
    /// A detector reading crashes per `config`, its filter starting at rest.
    ///
    /// # Errors
    ///
    /// [`InvalidConfig`] if `config` fails [`CrashCheckConfig::validate`].
    pub fn new(config: CrashCheckConfig) -> Result<Self, InvalidConfig> {
        config.validate()?;
        Ok(Self {
            config,
            filtered_accel_mps2: Vec3::zeros(),
            crashing_s: 0.0,
        })
    }

    /// The config it reads crashes by.
    pub fn config(&self) -> &CrashCheckConfig {
        &self.config
    }

    /// Replaces the config if valid, keeping the filter and the time counted.
    ///
    /// # Errors
    ///
    /// [`InvalidConfig`] if `config` fails [`CrashCheckConfig::validate`]; the config is then
    /// unchanged.
    pub fn set_config(&mut self, config: CrashCheckConfig) -> Result<(), InvalidConfig> {
        config.validate()?;
        self.config = config;
        Ok(())
    }

    /// Advances by `dt` s with what the vehicle flew: whether it was `armed`, the `setpoint`
    /// guidance gave (`None` when unknown), and the `state` that setpoint was given for.
    /// Returns whether the vehicle has now been crashed for
    /// [`trigger_s`](CrashCheckConfig::trigger_s).
    pub fn update(
        &mut self,
        dt: f32,
        armed: bool,
        setpoint: Option<&Setpoint>,
        state: &VehicleState,
    ) -> bool {
        let dt_valid = dt.is_finite() && dt > 0.0;
        let accel_mps2 = state.acceleration_mps2;
        let accel_known = accel_mps2.iter().all(|a| a.is_finite());
        if dt_valid && accel_known {
            let time_constant_s = self.config.accel_filter_s;
            self.filtered_accel_mps2 = self
                .filtered_accel_mps2
                .zip_map(&accel_mps2, |filtered, raw| {
                    lagged(filtered, raw, dt, time_constant_s)
                });
        }
        if !(accel_known && self.counts(armed, setpoint, state)) {
            self.crashing_s = 0.0;
            return false;
        }
        if dt_valid {
            self.crashing_s += dt;
        }
        self.crashing_s >= self.config.trigger_s
    }

    /// Whether this tick looks crashed, every condition but the acceleration sample's.
    fn counts(&self, armed: bool, setpoint: Option<&Setpoint>, state: &VehicleState) -> bool {
        let config = &self.config;
        if !(config.enabled && armed) {
            return false;
        }
        let Some(tilt_error_rad) = setpoint.and_then(|s| tilt_error_rad(s, state)) else {
            return false;
        };
        // NaN compares false: an unreadable error or lean never counts.
        tilt_error_rad > config.max_tilt_error_rad
            && lean_rad(state) > config.min_lean_rad
            && self.is_still(state)
    }

    /// Whether the vehicle neither accelerates nor moves as a flying or falling one does, by the
    /// filtered acceleration and `state`'s speed. An unknown (NaN) speed passes.
    fn is_still(&self, state: &VehicleState) -> bool {
        let speed_mps = state.velocity_mps.norm();
        self.filtered_accel_mps2.norm() < self.config.max_accel_mps2
            && (speed_mps.is_nan() || speed_mps < self.config.max_speed_mps)
    }

    /// How long after a disarm a vehicle that is falling surely reads so by
    /// [`is_still`](Self::is_still), in s.
    fn fall_shows_s(&self) -> f32 {
        MIN_FALL_SHOWS_S.max(FALL_SHOWS_FILTERS * self.config.accel_filter_s)
    }

    /// Whether a disarmed vehicle in `state` leans too far to arm: past
    /// [`max_arm_lean_rad`](CrashCheckConfig::max_arm_lean_rad), or with any part of its
    /// attitude not finite, and still. One falling through the air isn't, so it may arm again
    /// there.
    fn leans_too_far_to_arm(&self, state: &VehicleState) -> bool {
        // The lean reads only the quaternion's x and y: a bad w or z would pass for level.
        let readable = state.attitude.coords.norm_squared().is_finite();
        let may_arm = readable && lean_rad(state) <= self.config.max_arm_lean_rad;
        !may_arm && self.is_still(state)
    }
}

/// Flies `inner`, disarming the vehicle once a [`CrashDetector`] reads it as crashed or a
/// [`LiftoffGuard`] reads its liftoff as tipping, and holding it disarmed until a fresh arm
/// request.
///
/// The application hands it the setpoint the last tick flew, at the stabilizer's limits, before
/// each tick ([`observe`](Self::observe), from
/// [`FlightLoop::limited_setpoint`](crate::FlightLoop::limited_setpoint)):
/// the commander sees the state that setpoint was given for, but never the setpoint itself.
/// Without one, it never reads a crash or a tip. Wrap the whole commander stack, outermost,
/// so it acts whoever flies.
///
/// - **On a crash, or a liftoff that tips,** the vehicle disarms,
///   [`crashed`](Commander::crashed) reads `true` until it next arms, and it stays
///   disarmed until the inner commander's arm request has stayed dropped for
///   [`rearm_quiet_s`](CrashCheckConfig::rearm_quiet_s) and comes back: a script or a switch
///   held at arm, or a companion repeating its request, never re-arms the wreck. ArduCopter disarms the same way (`AP_Arming::Method::CRASH`) and needs a new arm.
/// - **An arm request while it leans** past
///   [`max_arm_lean_rad`](CrashCheckConfig::max_arm_lean_rad), or with an unreadable attitude, is
///   refused, as ArduCopter's "Leaning" check refuses one: a crashed copter stays disarmed where
///   it lies. The refusal holds as a crash does, so a companion repeating its request doesn't arm
///   the copter in the hands of whoever rights it. An armed copter is never judged. One disarmed
///   in the air arms again at any lean: the check waits 0.5 s from the disarm, and by then a
///   falling copter accelerates or moves too fast to read as at rest, by the crash check's own
///   limits ([`max_accel_mps2`](CrashCheckConfig::max_accel_mps2),
///   [`max_speed_mps`](CrashCheckConfig::max_speed_mps)). A long fall at a steady speed under
///   `max_speed_mps`, or an unknown one, does read as at rest, and is refused. A crash or a tip
///   puts the copter on the ground, so nothing waits after one.
///   [`leans_too_far_to_arm`](Self::leans_too_far_to_arm) says a request would be refused, and
///   [`arm_blockers`](CrashDisarm::arm_blockers) names it.
/// - **Otherwise** the inner commander's command passes through, and so do its
///   [`failsafe`](Commander::failsafe) state and params, followed by its own `FS_CRASH_` and
///   `FS_TKO_` params ([`params`](Commander::params)).
///
/// An inner commander that latches its arm request (a link's) only drops it on the next disarm
/// request: while [`holds_disarmed`](Self::holds_disarmed), the application syncs it to
/// disarmed, so the next request counts. Over the board's stack,
/// [`update`](CrashDisarm::update) does every hand-off and the sync.
///
/// # Examples
///
/// ```
/// use lapwing::commanders::{CrashCheckConfig, CrashDisarm};
/// use lapwing::nalgebra::UnitQuaternion;
/// use lapwing::testing::ConstantCommander;
/// use lapwing::{
///     AttitudeSetpoint, Command, Commander, ControlInput, Setpoint, VehicleState,
/// };
///
/// let arm = ConstantCommander::new(Command::new(true, ControlInput::default()));
/// let mut commander = CrashDisarm::new(arm, CrashCheckConfig::default())?;
/// let upside_down = VehicleState {
///     attitude: UnitQuaternion::from_euler_angles(178f32.to_radians(), 0.0, 0.0),
///     ..Default::default()
/// };
/// let mut armed = commander.next_command(0.004, &VehicleState::default()).arm;
/// assert!(armed, "level: armed");
/// for _ in 0..600 {
///     // Before each tick: the setpoint the flight loop's last tick flew.
///     commander.observe(Setpoint::Attitude(AttitudeSetpoint::default()));
///     armed = commander.next_command(0.004, &upside_down).arm;
/// }
/// assert!(!armed && commander.crashed());
/// assert!(commander.holds_disarmed(), "the request never dropped");
/// # Ok::<(), lapwing::controllers::InvalidConfig>(())
/// ```
#[derive(Debug)]
pub struct CrashDisarm<C> {
    inner: C,
    detector: CrashDetector,
    liftoff: LiftoffGuard,
    /// The setpoint the last tick flew, from [`observe`](Self::observe).
    setpoint: Option<Setpoint>,
    /// Holds the vehicle disarmed after a crash or a tip until the arm request has stayed dropped.
    hold: ArmHold,
    /// Whether the last command flown was armed.
    armed: bool,
    /// Disarmed by a crash or a tip, and not armed since.
    crashed: bool,
    /// How long, in s, until the lean is judged: whole while armed, run down while disarmed. None
    /// before the first arm: the vehicle hasn't flown, so it isn't falling.
    lean_wait_s: f32,
    /// Disarmed, and leaning too far to arm on the last tick.
    leaning: bool,
}

impl<C: Commander> CrashDisarm<C> {
    /// Flies `inner`, disarming it on a crash per `config`, and on a liftoff that tips per the
    /// default [`LiftoffGuardConfig`] ([`with_liftoff_guard`](Self::with_liftoff_guard) for
    /// another).
    ///
    /// # Errors
    ///
    /// [`InvalidConfig`] if `config` fails [`CrashCheckConfig::validate`].
    pub fn new(inner: C, config: CrashCheckConfig) -> Result<Self, InvalidConfig> {
        Ok(Self {
            inner,
            detector: CrashDetector::new(config)?,
            liftoff: LiftoffGuard::new(LiftoffGuardConfig::default())?,
            setpoint: None,
            hold: ArmHold::default(),
            armed: false,
            crashed: false,
            lean_wait_s: 0.0,
            leaning: false,
        })
    }

    /// This commander guarding liftoffs per `config`.
    ///
    /// # Errors
    ///
    /// [`InvalidConfig`] if `config` fails [`LiftoffGuardConfig::validate`].
    ///
    /// # Examples
    ///
    /// ```
    /// use lapwing::commanders::{CrashCheckConfig, CrashDisarm, LiftoffGuardConfig};
    /// use lapwing::testing::ConstantCommander;
    /// use lapwing::Command;
    ///
    /// let off = LiftoffGuardConfig { enabled: false, ..LiftoffGuardConfig::default() };
    /// let inner = ConstantCommander::new(Command::default());
    /// let commander =
    ///     CrashDisarm::new(inner, CrashCheckConfig::default())?.with_liftoff_guard(off)?;
    /// assert!(!commander.liftoff_config().enabled);
    /// # Ok::<(), lapwing::controllers::InvalidConfig>(())
    /// ```
    pub fn with_liftoff_guard(mut self, config: LiftoffGuardConfig) -> Result<Self, InvalidConfig> {
        self.set_liftoff_config(config)?;
        Ok(self)
    }

    /// Takes the setpoint the last tick flew, at the stabilizer's limits
    /// ([`FlightLoop::limited_setpoint`](crate::FlightLoop::limited_setpoint)), for the coming
    /// tick's check. Guidance's own ([`FlightLoop::setpoint`](crate::FlightLoop::setpoint)) can
    /// ask more tilt than the stabilizer flies, which would read as an error.
    pub fn observe(&mut self, setpoint: Setpoint) {
        self.setpoint = Some(setpoint);
    }

    /// The inner commander.
    pub fn inner(&self) -> &C {
        &self.inner
    }

    /// The inner commander, to change between ticks.
    pub fn inner_mut(&mut self) -> &mut C {
        &mut self.inner
    }

    /// The config it checks for a crash by.
    pub fn config(&self) -> &CrashCheckConfig {
        self.detector.config()
    }

    /// Replaces the config if valid, between ticks.
    ///
    /// # Errors
    ///
    /// [`InvalidConfig`] if `config` fails [`CrashCheckConfig::validate`]; the config is then
    /// unchanged.
    pub fn set_config(&mut self, config: CrashCheckConfig) -> Result<(), InvalidConfig> {
        self.detector.set_config(config)
    }

    /// The config it guards liftoffs by.
    pub fn liftoff_config(&self) -> &LiftoffGuardConfig {
        self.liftoff.config()
    }

    /// Replaces the liftoff guard's config if valid, between ticks.
    ///
    /// # Errors
    ///
    /// [`InvalidConfig`] if `config` fails [`LiftoffGuardConfig::validate`]; the config is then
    /// unchanged.
    pub fn set_liftoff_config(&mut self, config: LiftoffGuardConfig) -> Result<(), InvalidConfig> {
        self.liftoff.set_config(config)
    }

    /// Whether the vehicle is disarmed and leaned too far on the last tick to arm
    /// ([`max_arm_lean_rad`](CrashCheckConfig::max_arm_lean_rad), judged once a fall would show):
    /// an arm request now is refused.
    pub fn leans_too_far_to_arm(&self) -> bool {
        self.leaning
    }

    /// Whether the vehicle is held disarmed after a crash, a tip, or an arm refused, until the
    /// inner commander's arm request has stayed dropped for
    /// [`rearm_quiet_s`](CrashCheckConfig::rearm_quiet_s).
    pub fn holds_disarmed(&self) -> bool {
        self.hold.is_held()
    }
}

impl<C: Commander> CrashDisarm<EstimatorFailsafe<C>> {
    /// What refuses an arm request now: the inner failsafe's
    /// ([`EstimatorFailsafe::arm_blockers`]), and [`ArmBlocker::Leaning`] for a copter that
    /// [leans too far to arm](Self::leans_too_far_to_arm). Empty when the vehicle may arm.
    ///
    /// # Examples
    ///
    /// ```
    /// use lapwing::commanders::{
    ///     ArmBlocker, CrashCheckConfig, CrashDisarm, EstimatorFailsafe, EstimatorFailsafeConfig,
    /// };
    /// use lapwing::estimation::EstimatorHealth;
    /// use lapwing::nalgebra::UnitQuaternion;
    /// use lapwing::testing::ConstantCommander;
    /// use lapwing::{Command, Commander, ControlInput, VehicleState};
    ///
    /// let arm = ConstantCommander::new(Command::new(true, ControlInput::default()));
    /// let mut guarded = EstimatorFailsafe::new(arm, EstimatorFailsafeConfig::default())?;
    /// guarded.set_health(EstimatorHealth {
    ///     tilt: true,
    ///     heading: true,
    ///     vertical: true,
    ///     horizontal: true,
    /// });
    /// let mut commander = CrashDisarm::new(guarded, CrashCheckConfig::default())?;
    /// let upside_down = VehicleState {
    ///     attitude: UnitQuaternion::from_euler_angles(178f32.to_radians(), 0.0, 0.0),
    ///     ..Default::default()
    /// };
    /// assert!(!commander.next_command(0.004, &upside_down).arm);
    /// assert_eq!(commander.arm_blockers().iter().collect::<Vec<_>>(), [ArmBlocker::Leaning]);
    /// # Ok::<(), lapwing::controllers::InvalidConfig>(())
    /// ```
    pub fn arm_blockers(&self) -> ArmBlockers {
        let mut blockers = self.inner.arm_blockers();
        if self.leaning {
            blockers.insert(ArmBlocker::Leaning);
        }
        blockers
    }
}

impl<P: LinkedCommander, F: Fallback> CrashDisarm<EstimatorFailsafe<FailsafeCommander<P, F>>> {
    /// Before each tick, over the board's commander stack: takes the last tick's `setpoint`
    /// ([`observe`](Self::observe)), guidance's ground reading from it `landed`
    /// ([`Guidance::landed`](crate::Guidance::landed); `None` for a vehicle with a wing, which can
    /// hold it level in the air on a wrong reading, [`FailsafeCommander::set_landed`]) and whether
    /// a wing may carry the vehicle `wing_may_carry`
    /// ([`Guidance::wing_may_carry`](crate::Guidance::wing_may_carry); always `false` for a
    /// copter) for both failsafes, and the estimator's `health`
    /// ([`EstimatorFailsafe::update_health`]), and, while either holds the vehicle disarmed,
    /// drops the primary commander's latched arm request ([`LinkedCommander::sync_arm`]), so its
    /// next request is a fresh one. Returns whether the vehicle is held disarmed.
    ///
    /// Call it once per tick, before the primary's source is polled, as
    /// [`EstimatorFailsafe::update_health`] requires.
    pub fn update(
        &mut self,
        setpoint: Setpoint,
        landed: Option<bool>,
        wing_may_carry: bool,
        health: EstimatorHealth,
    ) -> bool {
        self.observe(setpoint);
        self.inner.set_landed(landed);
        self.inner.set_wing_may_carry(wing_may_carry);
        let link_failsafe = self.inner.inner_mut();
        link_failsafe.set_landed(landed);
        link_failsafe.set_wing_may_carry(wing_may_carry);
        let estimator_held = self.inner.update_health(health);
        let crash_held = self.holds_disarmed();
        if crash_held {
            self.inner.inner_mut().primary_mut().sync_arm(false);
        }
        estimator_held || crash_held
    }
}

impl<C: Commander> Commander for CrashDisarm<C> {
    fn next_command(&mut self, dt: f32, current_state: &VehicleState) -> Command {
        let command = self.inner.next_command(dt, current_state);
        let refused = self.hold.update(dt, command.arm);
        let mut arm = command.arm && !refused;
        // The setpoint and the state are the last tick's: they count only if it flew armed.
        let flew_armed = self.armed && arm;
        let setpoint = self.setpoint.as_ref();
        // Both run every tick: each follows the flight from one to the next.
        let crashed = self
            .detector
            .update(dt, flew_armed, setpoint, current_state);
        let tipped = self.liftoff.update(dt, flew_armed, setpoint, current_state);
        if self.armed {
            self.lean_wait_s = self.detector.fall_shows_s();
        } else if dt.is_finite() && dt > 0.0 {
            self.lean_wait_s -= dt;
        }
        // Never judged armed, when the wait is whole, so the lean disarms nothing; nor just after
        // a disarm, when a vehicle falling through the air may still read as at rest.
        self.leaning = self.lean_wait_s <= 0.0 && self.detector.leans_too_far_to_arm(current_state);
        if crashed || tipped {
            self.crashed = true;
            // On the ground: no fall to wait for.
            self.lean_wait_s = 0.0;
        }
        if crashed || tipped || (arm && self.leaning) {
            arm = false;
            self.hold.start(self.config().rearm_quiet_s);
        }
        if arm && !self.armed {
            self.crashed = false;
        }
        self.armed = arm;
        Command { arm, ..command }
    }

    fn failsafe(&self) -> Option<FailsafeState> {
        self.inner.failsafe()
    }

    fn crashed(&self) -> bool {
        self.crashed
    }

    fn params(&self) -> Option<&dyn Params> {
        Some(self)
    }

    fn params_mut(&mut self) -> Option<&mut dyn Params> {
        Some(self)
    }

    fn flown_instead(&mut self, input: ControlInput) {
        self.inner.flown_instead(input);
    }
}

/// The inner commander's params, then [`CrashCheckConfig`]'s (`FS_CRASH_`), then
/// [`LiftoffGuardConfig`]'s (`FS_TKO_`).
impl<C: Commander> Params for CrashDisarm<C> {
    fn param_count(&self) -> usize {
        self.inner_count() + CrashCheckConfig::PARAMS.len() + LiftoffGuardConfig::PARAMS.len()
    }

    fn param_name(&self, index: usize) -> Option<&'static str> {
        match self.split(index) {
            Part::Inner(i) => self.inner.params()?.param_name(i),
            Part::Crash(i) => CrashCheckConfig::PARAMS.get(i).map(|p| p.name()),
            Part::Liftoff(i) => LiftoffGuardConfig::PARAMS.get(i).map(|p| p.name()),
        }
    }

    fn param_at(&self, index: usize) -> Option<f32> {
        match self.split(index) {
            Part::Inner(i) => self.inner.params()?.param_at(i),
            Part::Crash(i) => CrashCheckConfig::PARAMS
                .get(i)
                .map(|p| p.get(self.config())),
            Part::Liftoff(i) => LiftoffGuardConfig::PARAMS
                .get(i)
                .map(|p| p.get(self.liftoff_config())),
        }
    }

    fn requires_disarmed(&self, index: usize) -> bool {
        match self.split(index) {
            Part::Inner(i) => self
                .inner
                .params()
                .is_some_and(|params| params.requires_disarmed(i)),
            Part::Crash(i) => CrashCheckConfig::PARAMS
                .get(i)
                .is_some_and(|p| p.is_disarmed_only()),
            Part::Liftoff(i) => LiftoffGuardConfig::PARAMS
                .get(i)
                .is_some_and(|p| p.is_disarmed_only()),
        }
    }

    fn set_param_at(&mut self, index: usize, value: f32) -> Result<(), ParamError> {
        match self.split(index) {
            Part::Inner(i) => self
                .inner
                .params_mut()
                .ok_or(ParamError::Unknown)?
                .set_param_at(i, value),
            Part::Crash(i) => {
                let param = CrashCheckConfig::PARAMS.get(i).ok_or(ParamError::Unknown)?;
                let mut config = *self.config();
                param.write(&mut config, value)?;
                self.set_config(config).map_err(ParamError::Invalid)
            }
            Part::Liftoff(i) => {
                let param = LiftoffGuardConfig::PARAMS
                    .get(i)
                    .ok_or(ParamError::Unknown)?;
                let mut config = *self.liftoff_config();
                param.write(&mut config, value)?;
                self.set_liftoff_config(config).map_err(ParamError::Invalid)
            }
        }
    }
}

/// Which part of a [`CrashDisarm`]'s params an index falls in, and the index within it.
enum Part {
    Inner(usize),
    Crash(usize),
    Liftoff(usize),
}

impl<C: Commander> CrashDisarm<C> {
    /// How many params the inner commander serves.
    fn inner_count(&self) -> usize {
        self.inner.params().map_or(0, |params| params.param_count())
    }

    /// Where `index` falls: the inner commander's params first, then the crash check's, then
    /// the liftoff guard's (an index past the end falls there too).
    fn split(&self, index: usize) -> Part {
        let inner = self.inner_count();
        let crash_end = inner + CrashCheckConfig::PARAMS.len();
        if index < inner {
            Part::Inner(index)
        } else if index < crash_end {
            Part::Crash(index - inner)
        } else {
            Part::Liftoff(index - crash_end)
        }
    }
}
