//! Reading a copter liftoff that tips: see [`LiftoffGuard`] for the rule.
//! [`CrashDisarm`](super::CrashDisarm) acts on it.
//!
//! A copter that lifts off with one corner held down pivots about it and can be on its back in
//! under a second (`docs/findings/quail-x4-corner-hold.md`, #985). The crash check acts 2 s
//! after the wreck lies still; this acts while the copter is still low.

use crate::commanders::tilt::{check_angle, lean_rad, tilt_error_rad};
use crate::controllers::{InvalidConfig, check_positive};
use crate::math::DEG;
use crate::{Setpoint, VehicleState};

mod params;
#[cfg(test)]
mod tests;

/// Default [`LiftoffGuardConfig::max_tilt_error_rad`], 30°: the crash check's, ArduCopter's
/// `CRASH_CHECK_ANGLE_DEVIATION_DEG`.
pub const DEFAULT_LIFTOFF_TILT_ERROR_RAD: f32 = 30.0 * DEG;

/// Default [`LiftoffGuardConfig::min_lean_rad`], 15°: the crash check's, ArduCopter's
/// `CRASH_CHECK_ANGLE_MIN_DEG`.
pub const DEFAULT_LIFTOFF_MIN_LEAN_RAD: f32 = 15.0 * DEG;

/// Default [`LiftoffGuardConfig::trigger_s`]. At 0.05 s, releasing a full stick within 0.5 m of
/// the ground trips it on the sim (10 of 42 liftoffs; none at 0.1 s) (#985).
pub const DEFAULT_LIFTOFF_TRIGGER_S: f32 = 0.1;

/// Default [`LiftoffGuardConfig::max_height_m`]: over twice the 0.22 m of the highest RealFlight
/// upset at the trip (#985).
pub const DEFAULT_LIFTOFF_HEIGHT_M: f32 = 0.5;

/// When a [`LiftoffGuard`] reads a liftoff as tipping.
///
/// The defaults come from RealFlight liftoffs of the Quail X4 (#985): they trip on 13 of 17
/// upsets (a peak tilt over 10°) at 0.22 m or lower, the other four recovering from 21° or less,
/// and on none of 264 clean liftoffs.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LiftoffGuardConfig {
    /// Whether the guard runs. Off, only the crash check disarms a copter that tips over, once
    /// it lies still. Defaults to `true`.
    pub enabled: bool,
    /// The tilt error, in rad, past which a copter lifting off counts as tipping: the angle
    /// between its thrust axis and the setpoint's, heading left out. Lower: a tip is cut sooner
    /// and lower, but so are more liftoffs that would have recovered. Must be in [0, π].
    /// Defaults to [`DEFAULT_LIFTOFF_TILT_ERROR_RAD`].
    pub max_tilt_error_rad: f32,
    /// The lean from level, in rad, the copter must exceed. One still level on the ground while
    /// its setpoint leans (into the wind, or by the sticks) isn't tipping, whatever its error.
    /// Lower: such a setpoint comes closer to tripping it. Must be in [0, π]. Defaults to
    /// [`DEFAULT_LIFTOFF_MIN_LEAN_RAD`].
    pub min_lean_rad: f32,
    /// How long, in s, every condition must hold without a break. Longer: a sudden change of
    /// setpoint has longer to be followed, but a tip gets further over and higher. Must be
    /// positive and finite. Defaults to [`DEFAULT_LIFTOFF_TRIGGER_S`].
    pub trigger_s: f32,
    /// How far, in m, the copter may move above (or below) where it lifted off before its
    /// liftoff counts as done, and the guard with it. Higher: a tip is still cut further up, to
    /// fall from there. Must be positive and finite. Defaults to [`DEFAULT_LIFTOFF_HEIGHT_M`].
    pub max_height_m: f32,
}

impl Default for LiftoffGuardConfig {
    fn default() -> Self {
        Self {
            enabled: true,
            max_tilt_error_rad: DEFAULT_LIFTOFF_TILT_ERROR_RAD,
            min_lean_rad: DEFAULT_LIFTOFF_MIN_LEAN_RAD,
            trigger_s: DEFAULT_LIFTOFF_TRIGGER_S,
            max_height_m: DEFAULT_LIFTOFF_HEIGHT_M,
        }
    }
}

impl LiftoffGuardConfig {
    /// Checks the documented requirement of every field.
    ///
    /// # Errors
    ///
    /// [`InvalidConfig`] naming the first field out of range.
    ///
    /// # Examples
    ///
    /// ```
    /// use lapwing::commanders::LiftoffGuardConfig;
    ///
    /// let config = LiftoffGuardConfig { max_height_m: 0.0, ..LiftoffGuardConfig::default() };
    /// assert_eq!(config.validate().unwrap_err().to_string(), "max_height_m must be positive and finite");
    /// ```
    pub fn validate(&self) -> Result<(), InvalidConfig> {
        check_angle("max_tilt_error_rad", self.max_tilt_error_rad)?;
        check_angle("min_lean_rad", self.min_lean_rad)?;
        check_positive("trigger_s", self.trigger_s)?;
        check_positive("max_height_m", self.max_height_m)
    }
}

/// Reads a copter's liftoff as tipping: near the ground, far off its attitude setpoint, and not
/// coming back to it, for [`trigger_s`](LiftoffGuardConfig::trigger_s) without a break.
///
/// It watches the first liftoff after each arming, from arming until the copter has moved
/// [`max_height_m`](LiftoffGuardConfig::max_height_m) up or down from where it stood. That
/// height is taken at arming, and again on every tick the setpoint idles until then, so a
/// barometer drifting while the copter waits on the ground doesn't use the limit up. A liftoff
/// after a landing that kept it armed isn't watched: guidance can read a copter falling through the
/// air as landed for a moment (0.10 s on the sim, #1067), so its reading alone doesn't say that a
/// new one began.
///
/// Meanwhile each tick counts when all of these hold:
///
/// - the vehicle flew armed, with the guard [`enabled`](LiftoffGuardConfig::enabled);
/// - the setpoint is a copter attitude ([`Setpoint::Attitude`]): body rates are meant to leave
///   the attitude, as for the [crash check](super::CrashDetector);
/// - the tilt error exceeds [`max_tilt_error_rad`](LiftoffGuardConfig::max_tilt_error_rad);
/// - the lean from level exceeds [`min_lean_rad`](LiftoffGuardConfig::min_lean_rad);
/// - the tilt error is no smaller than on the last tick. A copter whose stick was just released
///   is far off its new setpoint too, but closing on it; one that is tipping isn't.
///
/// Any tick that doesn't count starts the time over. The setpoint is the one the stabilizer
/// flew, saturated to its tilt limit, as the crash check takes it.
///
/// Input policy: a non-finite attitude or height makes the tick not count, so unreadable data
/// never disarms; a non-finite height moves neither the ground nor the end of the liftoff. A
/// `dt` that isn't positive and finite counts no time.
///
/// # Examples
///
/// ```
/// use lapwing::commanders::{LiftoffGuard, LiftoffGuardConfig};
/// use lapwing::nalgebra::UnitQuaternion;
/// use lapwing::{AttitudeSetpoint, Setpoint, VehicleState};
///
/// let mut guard = LiftoffGuard::new(LiftoffGuardConfig::default())?;
/// let level = Setpoint::Attitude(AttitudeSetpoint::default());
/// let rolled = |roll_deg: f32| VehicleState {
///     attitude: UnitQuaternion::from_euler_angles(roll_deg.to_radians(), 0.0, 0.0),
///     ..Default::default()
/// };
/// // On the ground, disarmed: where the liftoff starts from.
/// guard.update(0.05, false, Some(&level), &rolled(0.0));
/// // Rolling over on one corner, asked to fly level.
/// assert!(!guard.update(0.05, true, Some(&level), &rolled(35.0)));
/// assert!(guard.update(0.05, true, Some(&level), &rolled(45.0))); // 0.1 s
/// # Ok::<(), lapwing::controllers::InvalidConfig>(())
/// ```
#[derive(Debug, Clone)]
pub struct LiftoffGuard {
    config: LiftoffGuardConfig,
    /// The height the copter stood at, in m up; NaN until a finite one is seen.
    ground_m: f32,
    /// The copter has moved past the height limit since it armed: its liftoff is done.
    lifted_off: bool,
    /// The last tick's tilt error, in rad; NaN when it had none.
    last_error_rad: f32,
    /// How long every condition has held without a break, in s.
    tipping_s: f32,
}

impl LiftoffGuard {
    /// A guard reading liftoffs per `config`, its vehicle not yet armed.
    ///
    /// # Errors
    ///
    /// [`InvalidConfig`] if `config` fails [`LiftoffGuardConfig::validate`].
    pub fn new(config: LiftoffGuardConfig) -> Result<Self, InvalidConfig> {
        config.validate()?;
        Ok(Self {
            config,
            ground_m: f32::NAN,
            lifted_off: false,
            last_error_rad: f32::NAN,
            tipping_s: 0.0,
        })
    }

    /// The config it reads liftoffs by.
    pub fn config(&self) -> &LiftoffGuardConfig {
        &self.config
    }

    /// Replaces the config if valid, keeping the liftoff under way and the time counted.
    ///
    /// # Errors
    ///
    /// [`InvalidConfig`] if `config` fails [`LiftoffGuardConfig::validate`]; the config is then
    /// unchanged.
    pub fn set_config(&mut self, config: LiftoffGuardConfig) -> Result<(), InvalidConfig> {
        config.validate()?;
        self.config = config;
        Ok(())
    }

    /// Advances by `dt` s with what the vehicle flew: whether it was `armed`, the `setpoint`
    /// guidance gave (`None` when unknown), and the `state` that setpoint was given for.
    /// Returns whether the liftoff has now been tipping for
    /// [`trigger_s`](LiftoffGuardConfig::trigger_s).
    pub fn update(
        &mut self,
        dt: f32,
        armed: bool,
        setpoint: Option<&Setpoint>,
        state: &VehicleState,
    ) -> bool {
        let near_ground = self.near_ground(armed, setpoint, state.position_m.z);
        let error_rad = setpoint
            .and_then(|setpoint| tilt_error_rad(setpoint, state))
            .unwrap_or(f32::NAN);
        let closing = error_rad < self.last_error_rad;
        self.last_error_rad = error_rad;
        // NaN compares false: an unreadable error or lean never counts.
        let tipping = self.config.enabled
            && armed
            && near_ground
            && error_rad > self.config.max_tilt_error_rad
            && lean_rad(state) > self.config.min_lean_rad
            && !closing;
        if !tipping {
            self.tipping_s = 0.0;
            return false;
        }
        self.count_tipping(dt);
        self.tipping_s >= self.config.trigger_s
    }

    /// Adds `dt` s of tipping, if it is a time.
    fn count_tipping(&mut self, dt: f32) {
        if dt.is_finite() && dt > 0.0 {
            self.tipping_s += dt;
        }
    }

    /// Follows the liftoff at `height_m` up, and returns whether the copter is still near the
    /// ground it is lifting off from; `false` on an unknown height.
    fn near_ground(&mut self, armed: bool, setpoint: Option<&Setpoint>, height_m: f32) -> bool {
        if !armed {
            self.lifted_off = false;
        }
        let waiting = !armed || setpoint.is_some_and(Setpoint::idle);
        if waiting && !self.lifted_off && height_m.is_finite() {
            self.ground_m = height_m;
        }
        let moved_m = (height_m - self.ground_m).abs();
        if height_m.is_finite() && moved_m > self.config.max_height_m {
            self.lifted_off = true;
        }
        !self.lifted_off && moved_m <= self.config.max_height_m
    }
}
