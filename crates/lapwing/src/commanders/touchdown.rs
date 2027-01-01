//! Decides when a landing vehicle has touched down: see [`TouchdownDetector`], and
//! [`DescendTouchdown`] for a descend without a height. The failsafes also read a vehicle at rest
//! on the ground, which a land that starts there needs (`LandTouchdown`).

use crate::VehicleState;
use crate::controllers::{InvalidConfig, check, check_positive};
use crate::guidance::copter::DEFAULT_MAX_HORIZONTAL_MPS;

#[cfg(test)]
mod tests;

/// Sinking faster than this, in m/s, shows the descent has begun. A constant, not a
/// [`TouchdownConfig`] field: copter guidance's land speed
/// ([`land_speed_mps`](crate::guidance::copter::CopterGuidanceConfig::land_speed_mps)) is
/// validated above it, so every land is seen to descend. PX4 keeps the same coupling by capping
/// its threshold at the land speed (`MulticopterLandDetector`, `LNDMC_Z_VEL_MAX`).
pub const DESCENDING_MPS: f32 = 0.2;

/// Default [`TouchdownConfig::stopped_mps`]: tighter than PX4's multicopter `LNDMC_Z_VEL_MAX`
/// (0.25 m/s), whose land detector also checks thrust and motion, where this one has only the
/// vertical speed.
pub const DEFAULT_STOPPED_MPS: f32 = 0.1;

/// Default [`TouchdownConfig::hold_s`]: PX4's multicopter land detector and ArduCopter's
/// `LAND_DETECTOR_TRIGGER_SEC` both wait 1 s.
pub const DEFAULT_TOUCHDOWN_HOLD_S: f32 = 1.0;

/// What counts as stopped on the ground: for a [`TouchdownDetector`] after a descent (a vehicle with
/// a wing, or one whose guidance's own check isn't handed over), and for a
/// [`FailsafeCommander`](crate::commanders::FailsafeCommander) or an
/// [`EstimatorFailsafe`](crate::commanders::EstimatorFailsafe) disarming a copter that never left
/// the ground.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TouchdownConfig {
    /// Vertical speed below this, in m/s either way, counts as stopped. Wider: a landing gear
    /// that bounces, or a noisy vertical speed, still reads as stopped; too wide, and a slow
    /// final sink does too, disarming above the ground. The estimated vertical speed's error at
    /// rest must sit well inside it, or touchdown waits for a lull in the noise. On `FusionNav`
    /// at its defaults with a 0.06 m/s GNSS velocity error, a detector reads a landed copter down
    /// 1.05 s after touchdown on most seeds, but 2 lands from 5 m in 100 wait past 1.5 s (1.86 s at
    /// worst); waits grow from about 0.07 m/s (3.8 s at worst), to 12.6 s at 0.2 m/s (#923). A
    /// copter's pushes ([`LandPushConfig`](crate::guidance::copter::LandPushConfig)) don't wait so. The noise
    /// delays a disarm at rest on the ground the same way: once the estimate has settled, a land
    /// that starts there disarms within 1.1 s but for 1 seed in 100 (2.0 s). Soon after boot the
    /// climb rate is still settling, on `ComplementaryFilter` too: a land right after arming 3 to
    /// 6 s after boot waits past 1.1 s on up to 18 seeds in 100 (3.9 s at worst, 5.8 s on
    /// `FusionNav`, which has late seeds until past 12 s), and always disarms (#1066). For the
    /// link failsafe's hold, see
    /// [`DEFAULT_GROUND_DISARM_AFTER_S`](crate::commanders::failsafe::DEFAULT_GROUND_DISARM_AFTER_S).
    /// Must be positive and below [`DESCENDING_MPS`]. Defaults to [`DEFAULT_STOPPED_MPS`].
    pub stopped_mps: f32,
    /// How long, in seconds, the vehicle must stay stopped to count as down after descending, or
    /// as at rest on the ground, in a land that started there or under the link failsafe.
    /// Longer: a detector is less likely to read a bounce or a pause in the sink as the ground and
    /// disarm in the air, but the motors run longer on the ground. At 1 s one still does on a descent
    /// that starts down at 0.05 m/s² (#1079). Must be positive and finite. Defaults to
    /// [`DEFAULT_TOUCHDOWN_HOLD_S`].
    pub hold_s: f32,
}

impl Default for TouchdownConfig {
    fn default() -> Self {
        Self {
            stopped_mps: DEFAULT_STOPPED_MPS,
            hold_s: DEFAULT_TOUCHDOWN_HOLD_S,
        }
    }
}

impl TouchdownConfig {
    /// Checks that `stopped_mps` is in `(0, DESCENDING_MPS)` and `hold_s` is positive and
    /// finite.
    ///
    /// # Errors
    ///
    /// [`InvalidConfig`] naming the first field out of range.
    ///
    /// # Examples
    ///
    /// ```
    /// use lapwing::commanders::TouchdownConfig;
    ///
    /// let config = TouchdownConfig { hold_s: 0.0, ..TouchdownConfig::default() };
    /// assert_eq!(config.validate().unwrap_err().to_string(), "hold_s must be positive and finite");
    /// ```
    pub fn validate(&self) -> Result<(), InvalidConfig> {
        check(
            "stopped_mps",
            self.stopped_mps > 0.0 && self.stopped_mps < DESCENDING_MPS,
            "in (0, DESCENDING_MPS)",
        )?;
        check_positive("hold_s", self.hold_s)
    }
}

/// Detects touchdown during a land ([`ControlInput::Land`](crate::ControlInput::Land)) from
/// the vertical speed alone.
///
/// Landing guidance keeps lowering its altitude target, so a vehicle still in the air can't
/// hold a vertical speed near zero for long: its thrust falls until it sinks. Once the vehicle
/// has sunk faster than [`DESCENDING_MPS`], staying within
/// ±[`stopped_mps`](TouchdownConfig::stopped_mps) for [`hold_s`](TouchdownConfig::hold_s) means
/// the ground stopped it. Before the descent begins (the hover the land started from), nothing
/// counts. Touchdown latches until [`reset`](Self::reset).
///
/// It works only while a land is flown; hovering would read as touchdown. So would a wing holding
/// a vehicle level in rising air: the failsafes don't count a stop while guidance says a wing may
/// carry the vehicle
/// ([`FailsafeCommander::set_wing_may_carry`](crate::commanders::FailsafeCommander::set_wing_may_carry)),
/// and a caller of this alone has only the vertical speed (#1068). A non-finite speed
/// restarts the stopped timer without clearing the descent. A land that starts on the ground
/// never descends, so this never reads it as down: the failsafes also take guidance's ground
/// reading for that
/// ([`FailsafeCommander::set_landed`](crate::commanders::FailsafeCommander::set_landed)).
///
/// A pause in the sink reads as the ground too, as where a land starts to sink gently or meets
/// rising air, and disarms in the air; a climb rate that reads past
/// [`stopped_mps`](TouchdownConfig::stopped_mps) on the ground keeps it armed there. Copter guidance
/// tells the ground by pushing instead
/// ([`LandPushConfig`](crate::guidance::copter::LandPushConfig)), and the failsafes go by that where
/// it is handed to them
/// ([`FailsafeCommander::set_touched_down`](crate::commanders::FailsafeCommander::set_touched_down)).
/// This detector stays for what has no such check: a vehicle with a wing, and a commander that
/// gets nothing from guidance.
///
/// # Examples
///
/// ```
/// use lapwing::commanders::TouchdownDetector;
///
/// let mut detector = TouchdownDetector::default();
/// assert!(!detector.update(0.5, 0.0)); // hovering before the descent: not down
/// assert!(!detector.update(0.5, -0.7)); // descending
/// assert!(!detector.update(0.5, 0.0)); // stopped for 0.5 s
/// assert!(detector.update(0.6, 0.0)); // stopped for 1.1 s: down
/// ```
#[derive(Debug, Default, Clone)]
pub struct TouchdownDetector {
    config: TouchdownConfig,
    descended: bool,
    /// Seconds stopped since the descent; `None` while moving.
    stopped_s: Option<f32>,
    touched_down: bool,
}

impl TouchdownDetector {
    /// A detector that reads touchdown per `config`; [`Default`] uses
    /// [`TouchdownConfig::default`].
    ///
    /// # Errors
    ///
    /// [`InvalidConfig`] if `config` fails [`TouchdownConfig::validate`].
    pub fn new(config: TouchdownConfig) -> Result<Self, InvalidConfig> {
        config.validate()?;
        Ok(Self {
            config,
            ..Self::default()
        })
    }

    /// Advances by `dt` seconds with the vertical speed `vertical_speed_mps` (up positive) and
    /// returns whether the vehicle has touched down.
    pub fn update(&mut self, dt: f32, vertical_speed_mps: f32) -> bool {
        self.advance(dt, vertical_speed_mps, false)
    }

    /// [`update`](Self::update), with whether something other than the ground may be holding the
    /// vehicle up (`held_up`: a wing): that restarts the stopped timer, and a descent still
    /// counts, so a vehicle that landed meanwhile reads as down
    /// [`hold_s`](TouchdownConfig::hold_s) after it ends.
    fn advance(&mut self, dt: f32, vertical_speed_mps: f32, held_up: bool) -> bool {
        if self.touched_down {
            return true;
        }
        if vertical_speed_mps < -DESCENDING_MPS {
            self.descended = true;
        }
        let stopped = !held_up && vertical_speed_mps.abs() < self.config.stopped_mps;
        self.stopped_s = if self.descended && stopped {
            Some(self.stopped_s.unwrap_or(0.0) + dt)
        } else {
            None
        };
        self.touched_down = self.stopped_s.is_some_and(|s| s >= self.config.hold_s);
        self.touched_down
    }

    /// Whether touchdown has been detected.
    pub fn touched_down(&self) -> bool {
        self.touched_down
    }

    /// Forgets the descent and any touchdown, for a new land; keeps the config.
    pub fn reset(&mut self) {
        *self = Self {
            config: self.config,
            ..Self::default()
        };
    }
}

/// What guidance read on the last tick, handed to a failsafe for the coming one. A tick takes it,
/// leaving the default (no ground, no wing), so one without a hand-off reads neither.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub(super) struct GuidanceReading {
    /// [`Guidance::landed`](crate::Guidance::landed); `None` without one: only a descent then
    /// reads as down.
    pub(super) landed: Option<bool>,
    /// [`Guidance::touched_down`](crate::Guidance::touched_down); `None` without one: a descent that
    /// stops is then the ground.
    pub(super) touched_down: Option<bool>,
    /// [`Guidance::wing_may_carry`](crate::Guidance::wing_may_carry).
    pub(super) wing_may_carry: bool,
}

/// Decides when a vehicle in a land ([`ControlInput::Land`](crate::ControlInput::Land)) is down,
/// whether it came down or was on the ground when the land started.
///
/// Guidance's own check ([`Guidance::touched_down`](crate::Guidance::touched_down)) decides, where
/// it has one. The [`TouchdownDetector`] stands in where it has none: it goes by the climb rate
/// alone, so a slow start of a descent can read as the ground, and a climb rate that reads wrong
/// hides it. A [`GroundRest`] counts beside either: the detector waits for a sink, which a vehicle
/// already on the ground never shows.
#[derive(Debug, Default, Clone)]
pub(super) struct LandTouchdown {
    detector: TouchdownDetector,
    rest: GroundRest,
    /// The last tick flew this land, so what guidance read then is about it. On a land's first tick
    /// it may be about one that ended in a disarm.
    under_way: bool,
}

impl LandTouchdown {
    /// Reads both per `config`.
    ///
    /// # Errors
    ///
    /// [`InvalidConfig`] if `config` fails [`TouchdownConfig::validate`].
    pub(super) fn new(config: TouchdownConfig) -> Result<Self, InvalidConfig> {
        Ok(Self {
            detector: TouchdownDetector::new(config)?,
            rest: GroundRest::default(),
            under_way: false,
        })
    }

    /// Advances a land by `dt` seconds to `state`, with what guidance read, and returns whether
    /// the vehicle is down. While a wing may carry it, neither guidance's check nor a stop after a
    /// descent is the ground.
    /// The rest goes by the ground reading alone, which guidance itself keeps from a vehicle on
    /// its wing.
    pub(super) fn update(
        &mut self,
        dt: f32,
        guidance: GuidanceReading,
        state: &VehicleState,
    ) -> bool {
        let config = &self.detector.config;
        let rested = self.rest.update(dt, guidance.landed, state, config);
        let climb_mps = state.velocity_mps.z;
        let checked = guidance.touched_down.filter(|_| self.under_way);
        self.under_way = true;
        let touched_down = match checked {
            Some(down) => {
                self.detector.reset();
                down && !guidance.wing_may_carry
            }
            None => self
                .detector
                .advance(dt, climb_mps, guidance.wing_may_carry),
        };
        rested || touched_down
    }

    /// Forgets the land, for a new one; keeps the config.
    pub(super) fn reset(&mut self) {
        self.under_way = false;
        self.detector.reset();
        self.rest.reset();
    }
}

/// How long a vehicle has rested on the ground without a break: guidance reads it landed, and it
/// is still. Neither is enough alone: guidance can read a copter in the air as landed for a moment
/// (#1067), and a hover is as still as the ground.
#[derive(Debug, Default, Clone)]
pub(super) struct GroundRest {
    rested_s: f32,
}

impl GroundRest {
    /// Advances by `dt` seconds to `state`, with guidance's ground reading `landed`, and returns
    /// whether the vehicle has rested for [`hold_s`](TouchdownConfig::hold_s). Still means a
    /// vertical speed under [`stopped_mps`](TouchdownConfig::stopped_mps) (an unknown one isn't)
    /// and a speed across the ground not known to reach [`DEFAULT_MAX_HORIZONTAL_MPS`], the most
    /// guidance reads landed itself. A `dt` that isn't positive and finite counts no time.
    pub(super) fn update(
        &mut self,
        dt: f32,
        landed: Option<bool>,
        state: &VehicleState,
        config: &TouchdownConfig,
    ) -> bool {
        // `<` is false for NaN.
        let stopped = state.velocity_mps.z.abs() < config.stopped_mps;
        // `>=` is false for NaN: an estimate without a ground speed still rests on the ground.
        let moving_across = state.velocity_mps.xy().norm() >= DEFAULT_MAX_HORIZONTAL_MPS;
        if landed != Some(true) || !stopped || moving_across {
            self.reset();
        } else if dt.is_finite() && dt > 0.0 {
            self.rested_s += dt;
        }
        self.rested_s >= config.hold_s
    }

    /// Starts the rest over.
    pub(super) fn reset(&mut self) {
        self.rested_s = 0.0;
    }
}

/// Default [`DescendTouchdownConfig::max_rotation_radps`]: PX4's multicopter land detector's
/// `LNDMC_ROT_MAX`, 20°/s.
pub const DEFAULT_MAX_ROTATION_RADPS: f32 = 20.0 * core::f32::consts::PI / 180.0;

/// Default [`DescendTouchdownConfig::still_accel_mps2`]. On the sim quad a steady descend read
/// within ±0.43 m/s², and a vehicle on the ground within 0.4 m/s² of none through a thrust cut
/// (#736).
pub const DEFAULT_STILL_ACCEL_MPS2: f32 = 0.75;

/// Default [`DescendTouchdownConfig::accel_filter_s`]. On the ground in RealFlight, from 1 s
/// after touchdown, the vertical acceleration spiked past 0.75 m/s² in 36% of ticks (up to
/// 5.9 m/s²), never quiet for 1 s in 77 s; replayed through a 0.1–1 s filter, with the fall
/// read on the cut's mean, the same readings showed touchdown 2.2 s after it
/// (`docs/findings/realflight-ground-acceleration.md`).
pub const DEFAULT_ACCEL_FILTER_S: f32 = 0.25;

/// Default [`DescendTouchdownConfig::cut_s`]: several of the sim quad's 0.03 s motor time
/// constants, so a cut in the air has slowed the motors before it ends. At 0.1 s and 0.2 s the
/// sim quad disarmed on the ground alike, never in the air (#736).
pub const DEFAULT_CUT_S: f32 = 0.2;

/// Default [`DescendTouchdownConfig::fall_window_s`]. On the ground in RealFlight, from 1 s
/// after touchdown (a cut comes no sooner), the vertical acceleration's mean over any 0.06 s
/// read no lower than −0.43 m/s² (`docs/findings/realflight-ground-acceleration.md`); on the
/// sim quad, whose motors answer in 0.03 s, a cut in the air averages −1.14 m/s² by then. Over
/// 0.1 s, the sim quad touched down at up to 1.15 m/s against 0.85 m/s (#736).
pub const DEFAULT_FALL_WINDOW_S: f32 = 0.06;

/// Default [`DescendTouchdownConfig::max_ground_speed_mps`]: PX4's multicopter land detector
/// reads no ground contact past 1.5 m/s of horizontal velocity
/// (`MulticopterLandDetector::_get_ground_contact_state`, `LNDMC_XY_VEL_MAX`).
pub const DEFAULT_MAX_GROUND_SPEED_MPS: f32 = 1.5;

/// Default [`DescendTouchdownConfig::max_airspeed_mps`]: PX4's fixed-wing land detector reads
/// no landing past 6 m/s of airspeed (`FixedwingLandDetector::_get_landed_state`,
/// `LNDFW_AIRSPD_MAX`).
pub const DEFAULT_MAX_AIRSPEED_MPS: f32 = 6.0;

/// Default [`DescendTouchdownConfig::fall_accel_mps2`]: half the descend's default
/// [`max_accel_mps2`](crate::guidance::copter::DEFAULT_DESCEND_MAX_ACCEL_MPS2), past the
/// [`DEFAULT_STILL_ACCEL_MPS2`] a still vehicle reads. On the ground in RealFlight, from 1 s
/// after touchdown, the acceleration's mean over any 0.1–0.2 s read no lower than −0.25 m/s²
/// (`docs/findings/realflight-ground-acceleration.md`).
pub const DEFAULT_FALL_ACCEL_MPS2: f32 = 1.0;

/// What counts as resting on the ground for a [`DescendTouchdown`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DescendTouchdownConfig {
    /// Vertical acceleration below this, in m/s² either way, counts as still. Wider: a still
    /// vehicle with a noisy accelerometer still reads as still; too wide, and the thrust is cut
    /// more often in the air. Must be positive and finite. Defaults to
    /// [`DEFAULT_STILL_ACCEL_MPS2`].
    pub still_accel_mps2: f32,
    /// Time constant, in s, of the low-pass the vertical acceleration goes through before it's
    /// held to `still_accel_mps2`: a vehicle on the ground jolts and vibrates, which reads as
    /// one-tick spikes, not as an acceleration. Longer: spikes pass less, but the still hold
    /// starts later after a real change. Must be positive and finite. Defaults to
    /// [`DEFAULT_ACCEL_FILTER_S`].
    pub accel_filter_s: f32,
    /// Roll and pitch rate below this, in rad/s, counts as still: a vehicle tipping over on the
    /// ground isn't resting on it. Must be positive and finite. Defaults to
    /// [`DEFAULT_MAX_ROTATION_RADPS`].
    pub max_rotation_radps: f32,
    /// Horizontal ground speed above this, in m/s, isn't still: a vehicle on wings or carried
    /// by its speed through a back transition holds its height through a cut. An unknown
    /// (non-finite) ground speed doesn't count, as PX4's doesn't without a valid velocity. Must
    /// be positive and finite. Defaults to [`DEFAULT_MAX_GROUND_SPEED_MPS`].
    pub max_ground_speed_mps: f32,
    /// Airspeed above this, in m/s, isn't still, for the same reason; without air data
    /// ([`VehicleState::valid_airspeed_mps`] `None`) it doesn't count. A vehicle on the ground in
    /// a wind past it reads as moving and isn't disarmed. Must be positive and finite. Defaults
    /// to [`DEFAULT_MAX_AIRSPEED_MPS`].
    pub max_airspeed_mps: f32,
    /// How long, in s, the vehicle must stay still before the thrust is cut. Longer: fewer
    /// cuts in a steady descent, but a later disarm on the ground. Must be positive and finite.
    /// Defaults to [`DEFAULT_TOUCHDOWN_HOLD_S`].
    pub still_s: f32,
    /// Shortest stretch of the cut, in s, whose mean acceleration can read a fall and end it.
    /// Longer: a jolt on the ground is less likely to read as a fall, but a cut in the air
    /// sinks further before the thrust comes back. Must be positive and at most `cut_s`.
    /// Defaults to [`DEFAULT_FALL_WINDOW_S`].
    pub fall_window_s: f32,
    /// How long, in s, the thrust is cut: the vehicle is down if it hasn't fallen by then.
    /// Longer: a slow motor's cut is seen surely, but a cut in the air sinks further. Must be
    /// positive and finite. Defaults to [`DEFAULT_CUT_S`].
    pub cut_s: f32,
    /// Downward acceleration, in m/s², that shows a cut vehicle is in the air: the cut's mean,
    /// so a jolt on the ground doesn't. Below the descend's
    /// [`max_accel_mps2`](crate::guidance::copter::DescendConfig::max_accel_mps2), so a cut in
    /// the air reaches it, and past `still_accel_mps2`, so a vehicle on the ground doesn't. Must
    /// be positive and finite. Defaults to [`DEFAULT_FALL_ACCEL_MPS2`].
    pub fall_accel_mps2: f32,
}

impl Default for DescendTouchdownConfig {
    fn default() -> Self {
        Self {
            still_accel_mps2: DEFAULT_STILL_ACCEL_MPS2,
            accel_filter_s: DEFAULT_ACCEL_FILTER_S,
            max_rotation_radps: DEFAULT_MAX_ROTATION_RADPS,
            max_ground_speed_mps: DEFAULT_MAX_GROUND_SPEED_MPS,
            max_airspeed_mps: DEFAULT_MAX_AIRSPEED_MPS,
            still_s: DEFAULT_TOUCHDOWN_HOLD_S,
            cut_s: DEFAULT_CUT_S,
            fall_window_s: DEFAULT_FALL_WINDOW_S,
            fall_accel_mps2: DEFAULT_FALL_ACCEL_MPS2,
        }
    }
}

impl DescendTouchdownConfig {
    /// Checks that every field is positive and finite, `fall_window_s` is at most `cut_s`, and
    /// `fall_accel_mps2` is past `still_accel_mps2`.
    ///
    /// # Errors
    ///
    /// [`InvalidConfig`] naming the first field out of range.
    ///
    /// # Examples
    ///
    /// ```
    /// use lapwing::commanders::DescendTouchdownConfig;
    ///
    /// let config = DescendTouchdownConfig { fall_accel_mps2: 0.5, ..Default::default() };
    /// assert_eq!(
    ///     config.validate().unwrap_err().to_string(),
    ///     "fall_accel_mps2 must be above still_accel_mps2"
    /// );
    /// ```
    pub fn validate(&self) -> Result<(), InvalidConfig> {
        check_positive("still_accel_mps2", self.still_accel_mps2)?;
        check_positive("accel_filter_s", self.accel_filter_s)?;
        check_positive("max_rotation_radps", self.max_rotation_radps)?;
        check_positive("max_ground_speed_mps", self.max_ground_speed_mps)?;
        check_positive("max_airspeed_mps", self.max_airspeed_mps)?;
        check_positive("still_s", self.still_s)?;
        check_positive("cut_s", self.cut_s)?;
        check(
            "fall_window_s",
            self.fall_window_s > 0.0 && self.fall_window_s <= self.cut_s,
            "in (0, cut_s]",
        )?;
        check_positive("fall_accel_mps2", self.fall_accel_mps2)?;
        check(
            "fall_accel_mps2",
            self.fall_accel_mps2 > self.still_accel_mps2,
            "above still_accel_mps2",
        )
    }
}

/// Detects touchdown during a descend ([`ControlInput::Descend`](crate::ControlInput::Descend)),
/// which has no height and a drifting climb rate, from the accelerometer and gyros.
///
/// Neither a steady sink nor the ground shows on the accelerometer: drag holds a sinking
/// vehicle up as the ground does, so both read no vertical acceleration. What tells them apart
/// is cutting the thrust: in the air the vehicle accelerates down at once, on the ground it
/// doesn't move. So once the vehicle has held still (no vertical acceleration, no roll or pitch
/// rate, no ground speed or airspeed it knows of) for
/// [`still_s`](DescendTouchdownConfig::still_s), the detector asks for a thrust cut
/// ([`DescendCommand::cut_thrust`](crate::DescendCommand::cut_thrust)) for
/// [`cut_s`](DescendTouchdownConfig::cut_s). A mean downward acceleration over the cut past
/// [`fall_accel_mps2`](DescendTouchdownConfig::fall_accel_mps2), read once the cut is
/// [`fall_window_s`](DescendTouchdownConfig::fall_window_s) long, means it fell: the cut ends, and the detector waits for the vehicle to hold still again.
/// Less by the cut's end means touchdown.
///
/// The ground jolts and vibrates the accelerometer in one-tick spikes, so the still test reads
/// the acceleration through a low-pass
/// ([`accel_filter_s`](DescendTouchdownConfig::accel_filter_s)) and the fall test its mean over
/// the cut, never one tick. Speed ends a cut: a vehicle on its wings, or carried through a back
/// transition, doesn't fall when the thrust is cut; only a known speed counts, so a vehicle
/// with neither a trusted horizontal velocity nor airspeed reads still at any speed. In a steady descent the thrust is cut about
/// every `still_s + cut_s`. A non-finite acceleration or rate isn't still, and ends a cut as a
/// fall does. Touchdown latches until [`reset`](Self::reset).
///
/// PX4's land detector, with no vertical velocity, reads the ground from minimum thrust held 8 s
/// and no rotation (`MulticopterLandDetector::_get_maybe_landed_state`); the cut asks the
/// question in a fraction of a second.
///
/// # Examples
///
/// ```
/// use lapwing::VehicleState;
/// use lapwing::commanders::DescendTouchdown;
///
/// let mut detector = DescendTouchdown::default();
/// let still = VehicleState::default();
/// assert!(!detector.update(0.5, &still).cut_thrust);
/// assert!(detector.update(0.6, &still).cut_thrust); // still for 1.1 s: cut
/// let down = detector.update(0.25, &still); // still through the cut: down
/// assert!(down.touched_down);
/// ```
#[derive(Debug, Default, Clone)]
pub struct DescendTouchdown {
    config: DescendTouchdownConfig,
    /// Seconds held still since the last motion or cut.
    still_s: f32,
    /// The vertical acceleration through the low-pass, in m/s², up positive.
    filtered_accel_mps2: f32,
    /// The thrust cut under way; `None` while not cutting.
    cut: Option<Cut>,
    touched_down: bool,
}

/// A thrust cut's progress.
#[derive(Debug, Default, Clone, Copy)]
struct Cut {
    /// Seconds into it.
    elapsed_s: f32,
    /// The vertical acceleration integrated over it, in m/s (its mean times `elapsed_s`).
    accel_integral_mps: f32,
}

/// What a [`DescendTouchdown`] asks of the descend this tick.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct DescendStep {
    /// Cut the thrust ([`DescendCommand::cut_thrust`](crate::DescendCommand::cut_thrust)).
    pub cut_thrust: bool,
    /// The vehicle is on the ground.
    pub touched_down: bool,
}

impl DescendTouchdown {
    /// A detector that reads touchdown per `config`; [`Default`] uses
    /// [`DescendTouchdownConfig::default`].
    ///
    /// # Errors
    ///
    /// [`InvalidConfig`] if `config` fails [`DescendTouchdownConfig::validate`].
    pub fn new(config: DescendTouchdownConfig) -> Result<Self, InvalidConfig> {
        config.validate()?;
        Ok(Self {
            config,
            ..Self::default()
        })
    }

    /// Advances by `dt` seconds on `state` (its world acceleration, up positive, and body
    /// rates) and returns whether to cut the thrust and whether the vehicle is down.
    pub fn update(&mut self, dt: f32, state: &VehicleState) -> DescendStep {
        if self.touched_down {
            return self.step();
        }
        let climb_accel_mps2 = state.acceleration_mps2.z;
        let known_accel = climb_accel_mps2.is_finite();
        if known_accel {
            // First-order low-pass, discretized for any `dt`.
            let blend = dt / (self.config.accel_filter_s + dt);
            self.filtered_accel_mps2 += blend * (climb_accel_mps2 - self.filtered_accel_mps2);
        }
        let moving = self.moving(state);
        match self.cut {
            Some(cut) if known_accel && !moving => {
                let cut = Cut {
                    elapsed_s: cut.elapsed_s + dt,
                    accel_integral_mps: cut.accel_integral_mps + climb_accel_mps2 * dt,
                };
                self.cut = Some(cut);
                // A mean past the fall over the fall window ends the cut: a vehicle in the air
                // sinks less before the thrust comes back.
                let mean_accel_mps2 = cut.accel_integral_mps / cut.elapsed_s;
                let fell = mean_accel_mps2 < -self.config.fall_accel_mps2;
                if fell && cut.elapsed_s >= self.config.fall_window_s {
                    self.end_cut();
                } else if cut.elapsed_s >= self.config.cut_s {
                    self.touched_down = true;
                }
            }
            // An unknown acceleration or a speed ends the cut, as a fall does.
            Some(_) => self.end_cut(),
            None => {
                let rotation_radps = state.angular_velocity_radps.xy().norm();
                // `<` is false for NaN: an unknown reading isn't still.
                let still = known_accel
                    && self.filtered_accel_mps2.abs() < self.config.still_accel_mps2
                    && rotation_radps < self.config.max_rotation_radps
                    && !moving;
                self.still_s = if still { self.still_s + dt } else { 0.0 };
                if self.still_s >= self.config.still_s {
                    self.cut = Some(Cut::default());
                }
            }
        }
        self.step()
    }

    /// Whether touchdown has been detected.
    pub fn touched_down(&self) -> bool {
        self.touched_down
    }

    /// Forgets the descent and any touchdown, for a new descend; keeps the config.
    pub fn reset(&mut self) {
        *self = Self {
            config: self.config,
            ..Self::default()
        };
    }

    /// Ends the cut without touchdown: the vehicle must hold still again before the next.
    fn end_cut(&mut self) {
        self.cut = None;
        self.still_s = 0.0;
    }

    /// Whether a known ground speed or airspeed shows the vehicle moving; an unknown one
    /// doesn't (`>` is false for NaN).
    fn moving(&self, state: &VehicleState) -> bool {
        let ground_speed_mps = state.velocity_mps.xy().norm();
        let airspeed_mps = state.valid_airspeed_mps().unwrap_or(0.0);
        ground_speed_mps > self.config.max_ground_speed_mps
            || airspeed_mps > self.config.max_airspeed_mps
    }

    fn step(&self) -> DescendStep {
        DescendStep {
            cut_thrust: self.cut.is_some() && !self.touched_down,
            touched_down: self.touched_down,
        }
    }
}
