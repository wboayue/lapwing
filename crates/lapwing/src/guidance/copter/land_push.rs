//! [`LandPush`]: tells whether a copter in a land stands on the ground, by pushing it up with a
//! little thrust.

use crate::controllers::{InvalidConfig, check_positive};
use crate::guidance::ground_push::{Footing, GroundPush, Push, check_share, free_rise_mps};
use crate::math::lagged;
use crate::{Setpoint, VehicleState};

#[cfg(test)]
mod tests;

/// Default [`LandPushConfig::push_share`], as a quadplane's
/// ([`DEFAULT_GROUND_CHECK_PUSH_SHARE`](crate::guidance::vtol::DEFAULT_GROUND_CHECK_PUSH_SHARE)).
/// On the sim 0.2 waits longer on a noisy climb rate, and 0.4 disarms no sooner (#1125).
pub const DEFAULT_LAND_PUSH_SHARE: f32 = 0.3;

/// Default [`LandPushConfig::push_s`], in s. On the sim 0.2 s disarms 0.2 s sooner, but 109 of 4,200
/// gusty lands in the air with motors of 0.1 s, where 0.3 s disarms none; 0.45 s covers motors of
/// 0.15 s, and disarms 0.3 s later (#1125).
pub const DEFAULT_LAND_PUSH_S: f32 = 0.3;

/// Default [`LandPushConfig::still_s`], in s, as a quadplane's
/// ([`DEFAULT_GROUND_CHECK_STILL_S`](crate::guidance::vtol::DEFAULT_GROUND_CHECK_STILL_S)). On the
/// sim 0.3 s disarms 0.4 s sooner, but 73 of 4,200 gusty lands in the air with motors of 0.1 s,
/// where 0.5 s disarms none (#1125).
pub const DEFAULT_LAND_PUSH_STILL_S: f32 = 0.5;

/// Default [`LandPushConfig::max_response`]: 0.18 m/s with the other defaults. On the sim, in air
/// rising at up to 15 m/s with gusts, 0.3 disarms 166 of 4,200 lands in the air with motors that
/// lag 0.1 s, and 54 with the hover thrust set to 0.7 of the true one; 0.2 disarms none with
/// either. At 0.1, 10 of 100 lands with a 0.2 m/s velocity error wait past 2.1 s on the ground, at
/// 0.2 none (#1125).
pub const DEFAULT_LAND_PUSH_MAX_RESPONSE: f32 = 0.2;

/// Default [`LandPushConfig::low_thrust_share`]. On the sim 0.45 pushes later after a touch (#1125).
pub const DEFAULT_LAND_PUSH_LOW_THRUST_SHARE: f32 = 0.6;

/// Default [`LandPushConfig::still_climb_mps`]: ArduCopter's `LAND_DETECTOR_VEL_Z_MAX`, 1 m/s. It
/// backs up the acceleration limit: on the sim, without that one, 2 m/s disarms 103 of 4,800 gentle
/// lands in the air, and 1 m/s none (#1125).
pub const DEFAULT_LAND_PUSH_STILL_CLIMB_MPS: f32 = 1.0;

/// Default [`LandPushConfig::still_accel_mps2`]: ArduCopter's `LAND_DETECTOR_ACCEL_MAX`, 1 m/s².
/// Without it the sim disarms 3 of 4,200 gusty lands in the air, with it none (#1125).
pub const DEFAULT_LAND_PUSH_STILL_ACCEL_MPS2: f32 = 1.0;

/// Default [`LandPushConfig::accel_filter_s`], in s: a 1 Hz low-pass, as ArduCopter's land
/// detector filters its acceleration (`LAND_DETECTOR_ACCEL_LPF_CUTOFF`).
pub const DEFAULT_LAND_PUSH_ACCEL_FILTER_S: f32 = 0.16;

/// Settings of the pushes a copter tells the ground by on a land ([`CopterGuidance`]).
///
/// A copter that flies little thrust without falling, for [`still_s`](Self::still_s), may stand on
/// the ground, or be carried by rising air. So it is pushed: in the air a push lifts it, on the
/// ground the rest of its weight holds it. Two pushes in a row that don't move it are the ground. A
/// push compares two climb rates a moment apart, so one that reads wrong by a steady amount
/// doesn't hide the ground.
///
/// It is made for motors that lag up to 0.1 s and a
/// [`hover_thrust`](crate::controllers::AltitudeControllerConfig::hover_thrust) near the true one.
/// Past that it can disarm in the air where the air rises at 15 m/s: on the sim, 172 of 4,200 lands
/// with motors of 0.15 s (none with [`push_s`](Self::push_s) at 0.45 s), and 55 and 107 with motors
/// of 0.1 s and the hover thrust set to 0.85 and 0.7 of the true one (#1125).
///
/// Every [`CopterGuidance`] made with [`new`](super::CopterGuidance::new) pushes on a land, a winged
/// vehicle's hover flown on it alone too; the one inside a VTOL's guidance doesn't.
///
/// [`CopterGuidance`]: super::CopterGuidance
///
/// # Examples
///
/// ```
/// use lapwing::guidance::copter::{CopterGuidanceConfig, LandPushConfig};
///
/// let slow_motors = CopterGuidanceConfig {
///     land_push: LandPushConfig { push_s: 0.45, ..Default::default() },
///     ..Default::default()
/// };
/// assert!(slow_motors.validate().is_ok());
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LandPushConfig {
    /// Thrust each push adds, as a share of
    /// [`hover_thrust`](crate::controllers::AltitudeControllerConfig::hover_thrust), in `(0, 1)`.
    /// Higher: a clearer answer, but a copter on the ground carries less of its weight and can hop
    /// or tip in a gust. No push goes past full thrust: one that would isn't made.
    pub push_share: f32,
    /// How long each push lasts, in s. Longer: slow motors have time to answer, but a push in the
    /// air throws the copter higher. Positive and finite.
    pub push_s: f32,
    /// How long the copter must be still before each push, in s. Longer: a later disarm. Positive
    /// and finite.
    pub still_s: f32,
    /// The most a push may change the climb rate for the copter to stand on the ground, as a share
    /// of what it gives a free copter with instant motors, in `(0, 1)`. Higher: a noisy climb rate or
    /// soft landing gear still reads as the ground, and so do motors too slow to lift the copter in
    /// [`push_s`](Self::push_s).
    pub max_response: f32,
    /// Share of hover thrust the land must fly less than for the copter to be still, in `(0, 1)`:
    /// below it something else carries the copter. Higher: pushes start sooner after the touch, but
    /// more of them are made in the air. With a thrust floor
    /// ([`ThrustLimits::min_thrust`](super::ThrustLimits::min_thrust)) at or above it, none are made.
    pub low_thrust_share: f32,
    /// Climb or sink rate, in m/s, the copter must be under to be still. Lower: a copter on the
    /// ground whose estimate reads past it is never pushed. Higher: one carried up or falling is.
    /// Positive and finite.
    pub still_climb_mps: f32,
    /// Vertical acceleration, in m/s² either way, the copter must be under to be still, after a
    /// low-pass ([`accel_filter_s`](Self::accel_filter_s)). Lower: vibration puts pushes off. Positive
    /// and finite.
    pub still_accel_mps2: f32,
    /// Time constant of that low-pass, in s. Longer: jolts on the ground count less, and a fall
    /// shows later. Positive and finite.
    pub accel_filter_s: f32,
}

impl Default for LandPushConfig {
    fn default() -> Self {
        LandPushConfig {
            push_share: DEFAULT_LAND_PUSH_SHARE,
            push_s: DEFAULT_LAND_PUSH_S,
            still_s: DEFAULT_LAND_PUSH_STILL_S,
            max_response: DEFAULT_LAND_PUSH_MAX_RESPONSE,
            low_thrust_share: DEFAULT_LAND_PUSH_LOW_THRUST_SHARE,
            still_climb_mps: DEFAULT_LAND_PUSH_STILL_CLIMB_MPS,
            still_accel_mps2: DEFAULT_LAND_PUSH_STILL_ACCEL_MPS2,
            accel_filter_s: DEFAULT_LAND_PUSH_ACCEL_FILTER_S,
        }
    }
}

impl LandPushConfig {
    /// `Ok` when the shares are in `(0, 1)` and the rest positive and finite.
    ///
    /// # Errors
    ///
    /// [`InvalidConfig`] naming the first field out of range.
    pub fn validate(&self) -> Result<(), InvalidConfig> {
        check_share("push_share", self.push_share)?;
        check_positive("push_s", self.push_s)?;
        check_positive("still_s", self.still_s)?;
        check_share("max_response", self.max_response)?;
        check_share("low_thrust_share", self.low_thrust_share)?;
        check_positive("still_climb_mps", self.still_climb_mps)?;
        check_positive("still_accel_mps2", self.still_accel_mps2)?;
        check_positive("accel_filter_s", self.accel_filter_s)
    }

    /// The pushes, for a vehicle that hovers at `hover_thrust`.
    fn push(&self, hover_thrust: f32) -> Push {
        Push {
            thrust: self.push_share * hover_thrust,
            still_s: self.still_s,
            push_s: self.push_s,
            lost_push_s: self.push_s,
            most_rise_mps: self.max_response * free_rise_mps(self.push_share, self.push_s),
        }
    }
}

/// Pushes a copter in a land and reads the ground from what the pushes do ([`LandPushConfig`]).
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub(super) struct LandPush {
    /// The vertical acceleration, low-passed, in m/s², up positive.
    accel_mps2: f32,
    pushes: GroundPush,
    /// The last tick flew a land.
    landing: bool,
}

impl LandPush {
    /// Whether the copter stands on the ground, by the pushes of the land the last tick flew;
    /// `None` when it flew something else.
    pub(super) fn touched_down(&self) -> Option<bool> {
        self.landing.then(|| self.pushes.on_ground())
    }

    /// One tick in `state`, flown at `setpoint`: on a land (`landing`), the setpoint with a push
    /// added, if there is one. Anything but a land forgets the pushes, and only follows the
    /// acceleration, so a land starts on a settled one. An acceleration that isn't finite leaves the
    /// filter where it is, and a climb rate that isn't is never still.
    pub(super) fn update(
        &mut self,
        dt: f32,
        landing: bool,
        setpoint: Setpoint,
        config: &LandPushConfig,
        hover_thrust: f32,
        state: &VehicleState,
    ) -> Setpoint {
        let accel_mps2 = state.acceleration_mps2.z;
        if accel_mps2.is_finite() {
            self.accel_mps2 = lagged(self.accel_mps2, accel_mps2, dt, config.accel_filter_s);
        }
        self.landing = landing;
        if !landing {
            self.pushes = GroundPush::default();
            return setpoint;
        }
        let climb_mps = state.velocity_mps.z;
        // Each `<` is false for NaN.
        let carried = setpoint.thrust() < config.low_thrust_share * hover_thrust;
        let slow = climb_mps.abs() < config.still_climb_mps;
        let steady = self.accel_mps2.abs() < config.still_accel_mps2;
        let still = carried && slow && steady;
        let footing = Footing {
            climb_mps,
            stands: still,
            still,
            // A copter has no wing to hold it level as it moves: a push lifts it all the same.
            moving_across: false,
            lost: false,
        };
        self.pushes
            .update(dt, setpoint, &config.push(hover_thrust), &footing)
    }
}
