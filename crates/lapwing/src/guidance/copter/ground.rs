//! Whether a copter sits on the ground, for altitude-hold, waypoint, and land flight: read on
//! entering one from how the vehicle was flying and its height, in flight from the ground
//! holding it up against a target well below it, and left once a climb lifts it off or it sinks,
//! which nothing on the ground does. On the ground with nothing asking it up, the setpoint is
//! [idle](crate::AttitudeSetpoint::idle). A vehicle a wing may carry doesn't read landed; at rest
//! with no thrust it idles without it
//! ([`rests_under_a_wing`](CopterGuidance::rests_under_a_wing)).
//! Its settings: [`GroundConfig`].

use crate::commanders::TouchdownConfig;
use crate::commanders::touchdown::DESCENDING_MPS;
use crate::controllers::{
    AltitudeController, InvalidConfig, check, check_limit, check_positive, check_unit_interval,
};
use crate::{Vec2, Vec3, VehicleState, WaypointCommand};

use super::CopterGuidance;

#[cfg(test)]
mod tests;

/// Default [`GroundConfig::grounded_target_share`]. At a quarter, a full-down push on a
/// vehicle resting on the ground idles it in 1.45 s on the sim, against 1.63 s at a half; the
/// RealFlight QuadCopterX's pilot let go after about 1.4 s (#441).
pub const DEFAULT_GROUNDED_TARGET_SHARE: f32 = 0.25;

/// Slope of the way down to a waypoint held off the ground
/// ([`aim_waypoint`](CopterGuidance::aim_waypoint)): 1 m down for 10 m across. Dropped to its
/// height at once, the sim's Alia met the ground at 1.7 m/s on a 100 m leg from 3 m (#1104).
const LOW_WAYPOINT_SLOPE: f32 = 0.1;

/// How far above its target, in m, a vehicle standing still is held up by something
/// ([`rests_over_its_target`](CopterGuidance::rests_over_its_target)): the altitude loop would
/// have flown it down.
const RESTS_OVER_TARGET_M: f32 = 0.1;

/// How long, in s, the altitude target must have stood at its aim before a vehicle still over it
/// rests on something. Until then it may be settling, slow enough to look still: after a climb
/// overshoots, after a bounce, or as the altitude loop's integral from a fast leg unwinds.
/// RealFlight's QuadCopterX eased down at 0.06 m/s, 0.35 m over its target, and paused for 1 s
/// 0.3 m over it. Higher: a vehicle that did touch climbs off later; lower: at 5 s, 11 of 675
/// takeoffs to 0.3 to 0.6 m on the sim still read as a touch, and at 8 s none (#1104).
const TARGET_SETTLES_S: f32 = 10.0;

/// A vehicle that stops a sink faster than this, in m/s, within [`JOLT_S`] hit something. On
/// RealFlight 23 touches came in at 0.71 to 1.62 m/s, and hovers and arrivals at one sank no faster
/// than 0.16 m/s in the 0.3 s before they stood still. Higher: a soft touch waits out
/// [`TARGET_SETTLES_S`]; lower: a quick stop in the air reads as a hit (#1104).
const JOLT_MPS: f32 = 0.4;

/// How long, in s, a vehicle that hits something takes to stop at most: 22 of those 23 touches took
/// 0.20 s or less, the other 0.32 s. Longer: at 0.4 s an arrival at the hover reads as a hit
/// (#1104).
const JOLT_S: f32 = 0.3;

/// How far off its waypoint, in m, a vehicle the wind drags along the ground is
/// ([`is_dragged_off`](CopterGuidance::is_dragged_off)): clear of a hover's wander.
const DRAGGED_OFF_M: f32 = 1.0;

/// How fast, in m/s, such a vehicle moves away from its waypoint.
const DRAGGED_MPS: f32 = 0.5;

/// Default [`GroundConfig::max_horizontal_mps`]: PX4's `LNDMC_XY_VEL_MAX` default. On the
/// sim it leaves every landing's time from touchdown to idle unchanged, across quad_x,
/// heavy_quad, and alia250_hover, straight down, at the end of 20 m and 50 m legs, and in an
/// 8 m/s crosswind, while a 100 m leg to a waypoint at 0 m, which idled at 0.66 m crossing at
/// 12.5–15 m/s, no longer idles in the air (#720).
pub const DEFAULT_MAX_HORIZONTAL_MPS: f32 = 1.5;

/// Default [`GroundConfig::waypoint_clearance_m`]. On the sim, a waypoint at the ground's height
/// held on `FusionNav`'s estimate, in winds to 25 m/s, touches the ground in 14 of 224 flights at
/// 0.4 m, 4 at 0.5 m, and 2 at 0.6 m; at 0.25 m about half do (#1104).
pub const DEFAULT_WAYPOINT_CLEARANCE_M: f32 = 0.5;

/// Default [`GroundConfig::max_ground_raise_m`]: two touches on ground 1 m higher than known, and
/// the most a low hover in rising air climbs for touches that weren't (#1104).
pub const DEFAULT_MAX_GROUND_RAISE_M: f32 = 2.0;

/// Default [`GroundConfig::airborne_sink_mps`], between two bounds. At rest on the sim the
/// estimated vertical speed sinks no faster than 0.13 m/s on `FusionNav` and 0.04 m/s on
/// `ComplementaryFilter` (20 seeds each), and after the barometer steps down 1 m, 0.13 and
/// 0.41 m/s; a 3 m step passes this on `ComplementaryFilter` and reaches 0.17 m/s on `FusionNav`. PX4's
/// land detector leaves landed past 0.625 m/s (`MulticopterLandDetector`, 2.5 times
/// `LNDMC_Z_VEL_MAX`) (#1067).
pub const DEFAULT_AIRBORNE_SINK_MPS: f32 = 0.5;

/// Default [`GroundConfig::airborne_sink_s`]: a copter falling from rest flies again after
/// 0.14 s on the sim, inside the 0.3 s PX4's land detector takes to read a free fall
/// (`MulticopterLandDetector`'s free-fall hysteresis) (#718).
pub const DEFAULT_AIRBORNE_SINK_S: f32 = 0.1;

/// When a vehicle held up by the ground reads as on it, and when one it read so is flying.
///
/// # Examples
///
/// ```
/// use lapwing::guidance::copter::GroundConfig;
///
/// let config = GroundConfig::default();
/// assert_eq!(config.touchdown.hold_s, 1.0);
/// assert!(config.validate().is_ok());
/// ```
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GroundConfig {
    /// How long a vehicle must hold still against a target below it to read as on the ground,
    /// and the vertical speed that counts as still: the touchdown detector's settings. Defaults
    /// to [`TouchdownConfig::default`].
    pub touchdown: TouchdownConfig,
    /// How far below the vehicle its target must be, as a share of
    /// [`altitude_leash_m`](super::CopterGuidanceConfig::altitude_leash_m), for a vehicle held
    /// still to read as on the ground: a target that far below and a vehicle not following it
    /// means something holds it up. In the air the vehicle keeps up with a sinking target to
    /// within its tracking error, centimeters on the sim. Waypoint flight's target must be as
    /// far above a landed vehicle to lift it off, and a liftoff must rise as far to read as
    /// airborne: one margin sets all three. Higher: a slow push on the ground idles later, a
    /// low waypoint stays on the ground, and a liftoff reads airborne higher; lower: a lagging
    /// sink reads as grounded sooner. In `(0, 1]`. Defaults to [`DEFAULT_GROUNDED_TARGET_SHARE`].
    pub grounded_target_share: f32,
    /// Lowest, in meters over the known ground, that waypoint flight holds a waypoint at or a little
    /// under it: only a land goes down to the ground. Higher: clear of the ground on a worse height
    /// estimate; lower: a hover nearer the ground, which the estimate's error touches. Positive.
    /// Defaults to [`DEFAULT_WAYPOINT_CLEARANCE_M`].
    pub waypoint_clearance_m: f32,
    /// Most, in meters, that touches under a low waypoint may raise the known ground until the next
    /// landing or arming. A vehicle that touches there climbs off and hovers
    /// [`waypoint_clearance_m`](Self::waypoint_clearance_m) over where it touched; once the next
    /// raise would pass this, it sinks and idles instead. Higher: climbs off ground further above
    /// the known, but rising air, which can look like a touch, takes a low hover up as far; lower:
    /// idles on ground less far above it; 0 always idles. Not negative. Defaults to
    /// [`DEFAULT_MAX_GROUND_RAISE_M`].
    pub max_ground_raise_m: f32,
    /// Fastest, in m/s, the vehicle may move across and still start to read as held still by
    /// the ground: one crossing faster is flying, however little it sinks. At full tilt, a
    /// vehicle can't follow a target descending toward a low waypoint, so it sinks slower than
    /// `stopped_mps` with its target well below, as on the ground. Once the touchdown hold has
    /// started, speed no longer ends it, so wind that slides a landed vehicle along the ground
    /// doesn't keep it from idling. An unknown (NaN) speed, as from an estimator without GPS,
    /// doesn't block a touchdown, as PX4's land detector doesn't. Higher: a fast low crossing
    /// can idle in the air; lower: a vehicle sliding after touchdown idles later. Positive.
    /// Defaults to [`DEFAULT_MAX_HORIZONTAL_MPS`].
    pub max_horizontal_mps: f32,
    /// A vehicle read as landed that sinks faster than this, in m/s, for
    /// [`airborne_sink_s`](Self::airborne_sink_s) is in the air: the ground doesn't let one
    /// sink. Higher: a vehicle falls further before its motors spool up; lower: a noisy vertical
    /// speed at rest, or a barometer's jump, reads as flight, and the vehicle sits on the ground
    /// at hover thrust until a flight asks it down. An unknown (NaN or infinite) speed
    /// reads as on the ground. Finite, and above [`DESCENDING_MPS`], so clear of what
    /// [`touchdown`](Self::touchdown) counts as still. Defaults to
    /// [`DEFAULT_AIRBORNE_SINK_MPS`].
    pub airborne_sink_mps: f32,
    /// How long, in s, that sink must last without a break. Higher: a longer fall before the
    /// motors spool up; lower: a shorter jolt reads as flight. Positive. Defaults to
    /// [`DEFAULT_AIRBORNE_SINK_S`].
    pub airborne_sink_s: f32,
}

impl Default for GroundConfig {
    /// The touchdown detector's defaults, a quarter of the leash, 0.5 m of clearance,
    /// 2 m of raises, 1.5 m/s across, and airborne on a 0.5 m/s sink for 0.1 s.
    fn default() -> Self {
        Self {
            touchdown: TouchdownConfig::default(),
            grounded_target_share: DEFAULT_GROUNDED_TARGET_SHARE,
            waypoint_clearance_m: DEFAULT_WAYPOINT_CLEARANCE_M,
            max_ground_raise_m: DEFAULT_MAX_GROUND_RAISE_M,
            max_horizontal_mps: DEFAULT_MAX_HORIZONTAL_MPS,
            airborne_sink_mps: DEFAULT_AIRBORNE_SINK_MPS,
            airborne_sink_s: DEFAULT_AIRBORNE_SINK_S,
        }
    }
}

impl GroundConfig {
    /// Checks that `touchdown` is valid ([`TouchdownConfig::validate`]),
    /// `grounded_target_share` is in `(0, 1]`, `waypoint_clearance_m`, `max_horizontal_mps`, and
    /// `airborne_sink_s` are positive and finite, `max_ground_raise_m` is finite and not negative,
    /// and `airborne_sink_mps` is finite and above [`DESCENDING_MPS`].
    ///
    /// # Errors
    ///
    /// [`InvalidConfig`] naming the first field out of range.
    pub fn validate(&self) -> Result<(), InvalidConfig> {
        self.touchdown.validate()?;
        check_unit_interval("grounded_target_share", self.grounded_target_share)?;
        check_positive("waypoint_clearance_m", self.waypoint_clearance_m)?;
        check_limit("max_ground_raise_m", self.max_ground_raise_m)?;
        check_positive("max_horizontal_mps", self.max_horizontal_mps)?;
        check(
            "airborne_sink_mps",
            self.airborne_sink_mps > DESCENDING_MPS && self.airborne_sink_mps.is_finite(),
            "above DESCENDING_MPS and finite",
        )?;
        check_positive("airborne_sink_s", self.airborne_sink_s)
    }
}

/// Where the vehicle is against the ground this tick, as [`update_ground`] reads it.
///
/// [`update_ground`]: CopterGuidance::update_ground
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Ground {
    /// Flying: the altitude loop flies the target.
    Airborne,
    /// On the ground with nothing asking it up: the motors idle at zero thrust.
    Idle,
    /// On the ground with a climb asked for: the altitude loop spools the motors up, and the
    /// setpoint flies, so the yaw I term builds the trim the vehicle needs while the ground
    /// still holds its heading. Held idle instead, QuadCopterX's yaw on the sim swung 10.8° and
    /// 6.1° at two altitude-hold liftoffs, against 4.1° and 0.9° (#397).
    LiftingOff,
}

impl Ground {
    /// Whether the setpoint is idle: on the ground with nothing asking it up.
    pub(super) fn idle(self) -> bool {
        self == Ground::Idle
    }
}

/// Which way a flight asks the vehicle to go, for [`update_ground`].
///
/// [`update_ground`]: CopterGuidance::update_ground
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Climb {
    /// A climb: takes off from the ground.
    Up,
    /// Neither: holds, on the ground or off it.
    Hold,
    /// A sink: may read a touchdown.
    Down,
}

/// The ground the vehicle last stood on, as high as its touches since show it to be.
#[derive(Clone, Copy, Debug, PartialEq)]
struct KnownGround {
    /// The altitude, in meters, where guidance was primed on it, or where it last read landed.
    noted_m: f32,
    /// How far touches under a low waypoint have raised it since, in meters
    /// ([`GroundState::raise_ground`]).
    raised_m: f32,
}

impl KnownGround {
    /// Ground at `altitude_m`, unless that isn't finite.
    fn at(altitude_m: f32) -> Option<Self> {
        altitude_m.is_finite().then_some(Self {
            noted_m: altitude_m,
            raised_m: 0.0,
        })
    }

    /// Its altitude, in meters, touches included.
    fn altitude_m(self) -> f32 {
        self.noted_m + self.raised_m
    }
}

/// Whether the vehicle is on the ground, and what reads it. Altitude-hold, waypoint, and land
/// flight share it, as they share the altitude target.
#[derive(Debug, Clone)]
pub(super) struct GroundState {
    /// The last setpoint of any flight idled, or guidance was just primed: a flight that reads
    /// the ground, entered low, starts on it. Kept across [`reset`](Self::reset).
    last_idle: bool,
    /// `None` until a flight that reads the ground starts, which reads it from how the last
    /// setpoint flew and the height above the [known ground](Self::known_ground).
    landed: Option<bool>,
    /// The altitude, in meters, the vehicle landed at, or entered landed at: past the ground
    /// margin above it, a lifting-off vehicle is airborne.
    ground_altitude_m: f32,
    /// The last tick lifted off ([`Ground::LiftingOff`]): waypoint flight keeps climbing
    /// toward any target above the vehicle, not only one past the ground margin.
    lifting_off: bool,
    /// How long, in s, the vehicle has held still against a sink, its target well below it,
    /// and not moving across: the ground holding it up.
    grounded_s: f32,
    /// How long, in s, a vehicle read as landed has sunk faster than the ground lets it.
    sinking_s: f32,
    /// How long, in s, the vehicle has rested under a wing that may carry it
    /// ([`rests_under_a_wing`](CopterGuidance::rests_under_a_wing)).
    resting_s: f32,
    /// A wing may be holding a VTOL up, or its pusher pushing it, so nothing reads as a
    /// touchdown. Kept across [`reset`](Self::reset).
    touchdown_blocked: bool,
    /// The ground the vehicle last stood on: where guidance was primed on it, or where it last read
    /// landed, raised by touches since. `None` until either. Kept across
    /// [`reset`](Self::reset), so a waypoint flown after any flight is held off it
    /// ([`aim_waypoint`](CopterGuidance::aim_waypoint)). Each arming starts it over: armed in the
    /// air under a target above it, a vehicle climbs away as from the ground, and that height
    /// stays its known ground until it next lands.
    known_ground: Option<KnownGround>,
    /// [`known_ground`](Self::known_ground) from before the last landed reading, or from
    /// before the arming it began at, put back when that reading proves to be of a vehicle in
    /// the air. Kept across [`reset`](Self::reset).
    known_before: Option<KnownGround>,
    /// Nothing has flown since guidance was primed, so [`known_ground`](Self::known_ground)
    /// is only where it was primed: in the air, if the vehicle was armed there. Kept across
    /// [`reset`](Self::reset).
    just_primed: bool,
    /// How long, in s, the vehicle has rested over a waypoint target it can't sink to
    /// ([`rests_over_its_target`](CopterGuidance::rests_over_its_target)); below 0, how long until
    /// that counts.
    held_s: f32,
    /// How long ago, in s, the vehicle last sank faster than [`JOLT_MPS`].
    since_sink_s: f32,
    /// The height, in m, the vehicle last stopped at with a jolt, while it stays there.
    hit_at_m: Option<f32>,
    /// How long, in s, the vehicle has been dragged off a low waypoint
    /// ([`is_dragged_off`](CopterGuidance::is_dragged_off)).
    dragged_s: f32,
    /// The altitude, in meters, of a touch with no raise left, from which waypoint flight sinks
    /// until the vehicle idles ([`waypoint_target_m`](CopterGuidance::waypoint_target_m)).
    sinks_from_m: Option<f32>,
    /// This tick flies a waypoint held off the ground, so a touchdown read climbs off it.
    /// [`update_ground`](CopterGuidance::update_ground) takes it, so no other flight sees it.
    over_low_waypoint: bool,
}

impl Default for GroundState {
    /// Primed: on the ground.
    fn default() -> Self {
        Self {
            last_idle: true,
            landed: None,
            ground_altitude_m: f32::NAN,
            lifting_off: false,
            grounded_s: 0.0,
            sinking_s: 0.0,
            resting_s: 0.0,
            touchdown_blocked: false,
            known_ground: None,
            known_before: None,
            just_primed: true,
            held_s: -TARGET_SETTLES_S,
            since_sink_s: f32::INFINITY,
            hit_at_m: None,
            dragged_s: 0.0,
            sinks_from_m: None,
            over_low_waypoint: false,
        }
    }
}

impl GroundState {
    /// Primed again: on the ground, which is at `ground_m` when finite. The ground known until
    /// now stays behind it, in case the vehicle turns out to be in the air.
    pub(super) fn primed(&self, ground_m: f32) -> Self {
        let known_before = if self.just_primed {
            self.known_before
        } else {
            self.known_ground
        };
        Self {
            known_ground: KnownGround::at(ground_m),
            known_before,
            ..Self::default()
        }
    }

    /// Starts over in the air, keeping the ground the vehicle last stood on.
    pub(super) fn take_over_in_flight(&mut self) {
        self.reset();
        self.last_idle = false;
    }

    /// Forgets whether the vehicle is landed, for when flight that reads the ground ends; the
    /// last setpoint's idle stays.
    pub(super) fn reset(&mut self) {
        *self = Self {
            last_idle: self.last_idle,
            touchdown_blocked: self.touchdown_blocked,
            known_ground: self.known_ground,
            known_before: self.known_before,
            just_primed: self.just_primed,
            ..Self::default()
        };
    }

    /// Forgets how long the vehicle has rested, for when flight other than waypoint and land
    /// flight runs.
    pub(super) fn forget_rest(&mut self) {
        self.resting_s = 0.0;
        self.forget_touch();
    }

    /// Forgets a touch under a waypoint, for when flight other than waypoint flight runs: a land
    /// goes on down. The raises it made stay.
    pub(super) fn forget_touch(&mut self) {
        self.held_s = -TARGET_SETTLES_S;
        self.since_sink_s = f32::INFINITY;
        self.hit_at_m = None;
        self.dragged_s = 0.0;
        self.sinks_from_m = None;
    }

    /// The vehicle touched the ground at `altitude_m`, so the ground is that high: raises the known
    /// ground there, for waypoint flight to climb off it. Returns whether it did: not without a
    /// known ground, at or under it, or past `max_raise_m` in all.
    fn raise_ground(&mut self, altitude_m: f32, max_raise_m: f32) -> bool {
        let Some(ground) = &mut self.known_ground else {
            return false;
        };
        let up_m = altitude_m - ground.altitude_m();
        // Both are false for NaN.
        let raises = up_m > 0.0 && ground.raised_m + up_m <= max_raise_m;
        if !raises {
            return false;
        }
        ground.raised_m += up_m;
        self.grounded_s = 0.0;
        self.forget_touch();
        true
    }

    /// Keeps anything from reading as a touchdown while `blocked`: a VTOL flies outside hover,
    /// or its wing may carry it.
    pub(super) fn block_touchdown(&mut self, blocked: bool) {
        self.touchdown_blocked = blocked;
    }

    /// Notes whether this tick's setpoint, of any flight, idled.
    pub(super) fn note_idle(&mut self, idle: bool) {
        self.last_idle = idle;
        self.just_primed &= idle;
    }

    /// Reads the vehicle landed at `altitude_m`, and notes the ground there when it is finite.
    fn land(&mut self, altitude_m: f32) {
        self.landed = Some(true);
        self.ground_altitude_m = altitude_m;
        self.sinking_s = 0.0;
        if !self.just_primed {
            self.known_before = self.known_ground;
        }
        self.known_ground = KnownGround::at(altitude_m).or(self.known_ground);
    }

    /// Whether a vehicle read as landed, moving vertically at `climb_mps` (up positive), has
    /// sunk faster than [`airborne_sink_mps`](GroundConfig::airborne_sink_mps) for
    /// [`airborne_sink_s`](GroundConfig::airborne_sink_s): it is in the air, and the ground it
    /// was read on isn't there.
    fn falls(&mut self, dt: f32, climb_mps: f32, config: &GroundConfig) -> bool {
        // An unknown (non-finite) speed doesn't read as flight.
        self.sinking_s = if climb_mps.is_finite() && climb_mps < -config.airborne_sink_mps {
            self.sinking_s + dt
        } else {
            0.0
        };
        if self.sinking_s < config.airborne_sink_s {
            return false;
        }
        self.landed = Some(false);
        self.known_ground = self.known_before;
        true
    }

    /// How far `altitude_m` is above the known ground, in meters; `None` without one.
    pub(super) fn off_known_ground_m(&self, altitude_m: f32) -> Option<f32> {
        self.known_ground
            .map(|ground| altitude_m - ground.altitude_m())
    }

    /// Whether the last tick was lifting off: a climb already under way.
    pub(super) fn lifting_off(&self) -> bool {
        self.lifting_off
    }

    /// Whether the vehicle is on the ground, up to liftoff; `None` outside altitude-hold,
    /// waypoint, and land flight.
    pub(super) fn landed(&self) -> Option<bool> {
        self.landed
    }
}

impl CopterGuidance {
    /// Updates whether the vehicle is on the ground and returns where it is this tick, for a
    /// flight asking it to `climb`:
    ///
    /// - Landed, a climb lifts off: [`Ground::LiftingOff`] until the vehicle climbs faster than
    ///   the touchdown detector's [`DESCENDING_MPS`] or rises the ground margin
    ///   ([`ground_margin_m`](Self::ground_margin_m)) above where it landed, then
    ///   [`Ground::Airborne`]. Anything else idles there ([`Ground::Idle`]),
    ///   clearing the altitude target, its rate, and the altitude loop, so the next climb starts
    ///   from the vehicle and carries none of the integral the ground pushed against.
    ///   ArduPilot clears its landed state only once the throttle rises too
    ///   (`ModeStabilize::run`'s `set_land_complete`).
    /// - Landed, whatever the climb asked for, a vehicle that sinks faster than
    ///   [`airborne_sink_mps`](GroundConfig::airborne_sink_mps) for
    ///   [`airborne_sink_s`](GroundConfig::airborne_sink_s) is [`Ground::Airborne`]: it was read
    ///   landed in the air, or left the ground without a climb, as off a ledge. PX4's land
    ///   detector leaves landed on vertical speed too (`MulticopterLandDetector`).
    /// - In flight, a sink the ground holds up lands it ([`Ground::Idle`]), or, under a waypoint
    ///   held off the ground, raises the known ground there
    ///   ([`waypoint_target_m`](Self::waypoint_target_m)) and flies on; outside a VTOL's
    ///   hover, or while its wing may carry it ([`set_outside_hover`](Self::set_outside_hover)),
    ///   nothing does.
    ///
    /// Landed on entry means the last setpoint idled (or guidance was just primed, as at
    /// arming) no more than `airborne_height_m` above the ground it last stood on, where it was
    /// primed or last read landed. A hover that low isn't landed: its last setpoint flew. Nor is
    /// a VTOL its wing just handed over
    /// ([`take_over_in_flight`](Self::take_over_in_flight)). There is no lowest height: the
    /// ground may lie anywhere below, and a throttle chopped in the air down there reads landed
    /// until the sink shows it flies.
    ///
    /// The ground holds it up when, for [`touchdown`](GroundConfig::touchdown)'s `hold_s`, it stays
    /// slower than its `stopped_mps` while its target is at least
    /// [`grounded_target_share`](GroundConfig::grounded_target_share) of the leash below it, having
    /// started that hold moving across slower than
    /// [`max_horizontal_mps`](GroundConfig::max_horizontal_mps). It needs no descent first, so a
    /// stick pushed down on a vehicle already resting on the ground idles it: released less than a
    /// second after a touchdown, the RealFlight QuadCopterX locked its height there and sat at
    /// hover thrust, and a later push couldn't idle it (#441). The target condition keeps a slow
    /// sink in the air, which the vehicle follows, from reading as a touchdown. The horizontal
    /// speed condition keeps a fast leg down to a low waypoint, which the vehicle can't follow at
    /// full tilt, from reading as one: on the sim, a 100 m leg to 0 m otherwise idled at 0.66 m
    /// crossing at 12.5 m/s (#720). PX4's ground contact needs the same
    /// (`MulticopterLandDetector`'s horizontal movement, `LNDMC_XY_VEL_MAX`). It gates only the
    /// start of the hold: in a 12 m/s crosswind on the sim, quad_x slid past it within the hold
    /// after touching down, and gated throughout, it never idled and skated 48 m downwind at hover
    /// thrust (#720).
    ///
    /// It also stands in for the low-thrust check of ArduPilot's and PX4's land detectors
    /// (`Copter::update_land_detector`'s motors at their lower limit,
    /// `MulticopterLandDetector::_get_ground_contact_state`'s thrust under a share of hover):
    /// with the target that far below, the altitude loop pulls the thrust well under hover, so
    /// a vehicle that still doesn't sink is held up by something else. At the defaults, a
    /// resting vehicle's thrust falls to 0.27 of a 0.5 hover once the target reaches the leash;
    /// a thrust share like PX4's 0.3 would never idle it, since the leash caps the pull.
    pub(super) fn update_ground(
        &mut self,
        dt: f32,
        climb: Climb,
        estimated_state: &VehicleState,
    ) -> Ground {
        let over_low_waypoint = core::mem::take(&mut self.ground.over_low_waypoint);
        let ground = self.read_ground(dt, climb, over_low_waypoint, estimated_state);
        self.ground.lifting_off = ground == Ground::LiftingOff;
        ground
    }

    /// A quarter of the leash by default ([`grounded_target_share`](GroundConfig::grounded_target_share)
    /// of [`altitude_leash_m`](super::CopterGuidanceConfig::altitude_leash_m)), in m: how far
    /// below a still vehicle its target runs before the ground reads as holding it up, how far
    /// above a landed one a waypoint must be to lift it off, and how far it rises to read
    /// airborne.
    pub(super) fn ground_margin_m(&self) -> f32 {
        self.config.altitude_leash_m * self.config.ground.grounded_target_share
    }

    /// The altitude, in meters, waypoint flight brings its target toward for `waypoint`
    /// ([`aim_waypoint`](Self::aim_waypoint)), answering a touch of the ground by accident there.
    ///
    /// The ground is where the vehicle touched, so the known ground rises to it, and the vehicle
    /// climbs off and hovers [`waypoint_clearance_m`](GroundConfig::waypoint_clearance_m) over it:
    /// left on the ground it can't tilt into the wind, which drags it off, and its integrals build.
    /// Rising air can look like a touch, and then costs height, not lift. The raises add up to at
    /// most [`max_ground_raise_m`](GroundConfig::max_ground_raise_m) until the next landing or
    /// arming. Past that the target sinks on until the ground idles the vehicle
    /// ([`update_ground`](Self::update_ground)), unless it moves the ground margin up or down from
    /// there: then it wasn't on the ground, and goes back to its waypoint.
    pub(super) fn waypoint_target_m(
        &mut self,
        dt: f32,
        waypoint: &WaypointCommand,
        state: &VehicleState,
    ) -> f32 {
        let altitude_m = state.position_m.z;
        let aim_m = self.aim_waypoint(waypoint.altitude_m, waypoint.position_m, state.position_m);
        self.ground.over_low_waypoint = self.lowest_hover_m(waypoint.altitude_m).is_some();
        let arrived = self.target_is_at(aim_m);
        self.read_jolt(dt, state);
        let over_m = self.still_over_target_m(state).filter(|_| arrived);
        let rests = self.rests_over_its_target(dt, arrived, over_m);
        let dragged = self.is_dragged_off(dt, over_m, waypoint, state);
        if self.ground.landed != Some(false) {
            self.ground.forget_touch();
            return aim_m;
        }
        if self.ground.sinks_from_m.is_none() && (rests || dragged) {
            let max_raise_m = self.config.ground.max_ground_raise_m;
            if self.ground.raise_ground(altitude_m, max_raise_m) {
                // The next tick aims over the raised ground.
                return aim_m;
            }
            self.ground.sinks_from_m = Some(altitude_m);
        }
        let margin_m = self.ground_margin_m();
        // `<` is false for NaN: an unknown height goes back to the waypoint.
        self.ground.sinks_from_m = self
            .ground
            .sinks_from_m
            .filter(|from_m| (altitude_m - from_m).abs() < margin_m);
        if self.ground.sinks_from_m.is_some() {
            f32::NEG_INFINITY
        } else {
            aim_m
        }
    }

    /// The altitude, in meters, waypoint flight goes to for a waypoint at `waypoint_m`,
    /// `position_m` across, with the vehicle at `vehicle_m` (north, east, up).
    ///
    /// One at the ground is held over it ([`lowest_hover_m`](Self::lowest_hover_m)): only a land
    /// goes down to the ground. On the way there the target comes down no lower than
    /// [`LOW_WAYPOINT_SLOPE`] allows from the waypoint, and never climbs for it.
    ///
    /// A vehicle not known to fly gets the waypoint as given, so on the ground a low one keeps it
    /// idle. A NaN waypoint passes through; an unknown distance holds the height.
    pub(super) fn aim_waypoint(&self, waypoint_m: f32, position_m: Vec2, vehicle_m: Vec3) -> f32 {
        let (Some(lowest_m), Some(false)) = (self.lowest_hover_m(waypoint_m), self.ground.landed)
        else {
            return waypoint_m;
        };
        let slope_m = lowest_m + LOW_WAYPOINT_SLOPE * (position_m - vehicle_m.xy()).norm();
        let from_m = self.altitude_target_m.unwrap_or(vehicle_m.z);
        // `min` drops a NaN distance.
        slope_m.min(from_m).max(lowest_m)
    }

    /// The altitude, in meters, a waypoint at `waypoint_m` is held at instead, when it is at the
    /// known ground: [`waypoint_clearance_m`](GroundConfig::waypoint_clearance_m) over the ground,
    /// raises included, for one under that, down to the leash
    /// ([`altitude_leash_m`](super::CopterGuidanceConfig::altitude_leash_m)) under where the ground
    /// was noted. `None` for any other, flown as given: one further down goes into a valley below
    /// the takeoff.
    fn lowest_hover_m(&self, waypoint_m: f32) -> Option<f32> {
        let ground = self.ground.known_ground?;
        let lowest_m = ground.altitude_m() + self.config.ground.waypoint_clearance_m;
        // `contains` is false for NaN.
        (ground.noted_m - self.config.altitude_leash_m..lowest_m)
            .contains(&waypoint_m)
            .then_some(lowest_m)
    }

    /// Whether something near the ground holds the vehicle up over a waypoint: for the touchdown
    /// hold it has stood still [`RESTS_OVER_TARGET_M`] or more above a target that has stood at its
    /// aim (`arrived`) for [`TARGET_SETTLES_S`], `over_m` as
    /// [`still_over_target_m`](Self::still_over_target_m) reads it. One that came down on it with a
    /// jolt ([`read_jolt`](Self::read_jolt)) waits only for the target to arrive. A target stopped
    /// just under the vehicle never reads a touchdown ([`update_ground`](Self::update_ground)).
    ///
    /// One resting closer over its target, on ground about the clearance higher than known, isn't
    /// told from a hover, and flies on, until the wind drags it off
    /// ([`is_dragged_off`](Self::is_dragged_off)) (#1104). An unknown height, speed, or known
    /// ground doesn't rest.
    fn rests_over_its_target(&mut self, dt: f32, arrived: bool, over_m: Option<f32>) -> bool {
        // `>=` is false for NaN.
        let rests = over_m.is_some_and(|over_m| over_m >= RESTS_OVER_TARGET_M);
        // One that hit what it stands on isn't settling.
        let from_s = if self.ground.hit_at_m.is_some() {
            0.0
        } else {
            -TARGET_SETTLES_S
        };
        let held_s = self.ground.held_s.max(from_s);
        self.ground.held_s = if !arrived {
            from_s
        } else if rests || held_s < 0.0 {
            held_s + dt
        } else {
            0.0
        };
        self.ground.held_s >= self.config.ground.touchdown.hold_s
    }

    /// Notes where a sink ends in a jolt, faster than [`JOLT_MPS`] to still within [`JOLT_S`], until
    /// the vehicle moves [`RESTS_OVER_TARGET_M`] from there: then its target settles anew. A hover
    /// brakes more gently. An unknown speed is neither a sink nor still.
    fn read_jolt(&mut self, dt: f32, state: &VehicleState) {
        let climb_mps = state.velocity_mps.z;
        self.ground.since_sink_s = if climb_mps < -JOLT_MPS {
            0.0
        } else {
            self.ground.since_sink_s + dt
        };
        let altitude_m = state.position_m.z;
        if self.ground.since_sink_s <= JOLT_S
            && climb_mps.abs() < self.config.ground.touchdown.stopped_mps
        {
            self.ground.hit_at_m = Some(altitude_m);
        } else if self.ground.hit_at_m.is_some_and(|hit_m| {
            // `<` is false for NaN: an unknown height is somewhere else.
            let stays = (altitude_m - hit_m).abs() < RESTS_OVER_TARGET_M;
            !stays
        }) {
            self.ground.hit_at_m = None;
            self.ground.held_s = -TARGET_SETTLES_S;
        }
    }

    /// Whether the wind drags the vehicle along the ground, off a waypoint held over it: for the
    /// touchdown hold it has kept its height at the target's or above it, more than
    /// [`DRAGGED_OFF_M`] from `waypoint` and moving away from it faster than [`DRAGGED_MPS`]. In the
    /// air it would tilt into the wind and come back; brushing the ground at the height it hovers
    /// at, it can't, and slid up to 104 m in 6 m/s of wind on the sim (#1104). Blown off in the
    /// air by more wind than it can fly against, it reads the same, and the raise costs height.
    /// An unknown height, speed, or position isn't dragged.
    fn is_dragged_off(
        &mut self,
        dt: f32,
        over_m: Option<f32>,
        waypoint: &WaypointCommand,
        state: &VehicleState,
    ) -> bool {
        let off_m = state.position_m.xy() - waypoint.position_m;
        let distance_m = off_m.norm();
        // The speed away from the waypoint times the distance, which saves dividing by it.
        let away_m2ps = off_m.dot(&state.velocity_mps.xy());
        // `>` and `contains` are false for NaN.
        let leaves = distance_m > DRAGGED_OFF_M
            && (DRAGGED_MPS * distance_m..f32::INFINITY).contains(&away_m2ps);
        let dragged = leaves
            && self.ground.over_low_waypoint
            && over_m.is_some_and(|over_m| over_m > -RESTS_OVER_TARGET_M);
        self.ground.dragged_s = if dragged {
            self.ground.dragged_s + dt
        } else {
            0.0
        };
        self.ground.dragged_s >= self.config.ground.touchdown.hold_s
    }

    /// How far, in meters, a vehicle vertically still near the known ground is above its target;
    /// `None` when it isn't both, or any is unknown.
    fn still_over_target_m(&self, state: &VehicleState) -> Option<f32> {
        let altitude_m = state.position_m.z;
        // Within two leashes of the known ground, either side. Higher up, the leash keeps a low
        // waypoint's target sinking, so ground there reads without this, and rising air doesn't
        // pass for it; further down, a hover settling over its waypoint doesn't.
        let off_ground_m = self.ground.off_known_ground_m(altitude_m)?;
        let low = off_ground_m.abs() <= 2.0 * self.config.altitude_leash_m;
        let still = state.velocity_mps.z.abs() < self.config.ground.touchdown.stopped_mps;
        let target_m = self.altitude_target_m?;
        // `<=` and `<` are false for NaN.
        (low && still).then_some(altitude_m - target_m)
    }

    /// Whether the altitude target is at `aim_m`, within half the gap a rest leaves: the slope down
    /// to the waypoint leaves the target a little over it. A target well under it is on its way up,
    /// as after a climb off a touch, and the vehicle hasn't had the lift to follow yet.
    fn target_is_at(&self, aim_m: f32) -> bool {
        // `<=` is false for NaN.
        self.altitude_target_m
            .is_some_and(|target_m| (target_m - aim_m).abs() <= 0.5 * RESTS_OVER_TARGET_M)
    }

    /// The altitude, in meters, a target must pass by the ground margin to lift a landed vehicle
    /// off, at `altitude_m`: the higher of that and where it landed, so a height drifting low under
    /// a held waypoint doesn't.
    pub(super) fn liftoff_from_m(&self, altitude_m: f32) -> f32 {
        if self.ground.landed == Some(true) {
            altitude_m.max(self.ground.ground_altitude_m)
        } else {
            altitude_m
        }
    }

    /// [`update_ground`](Self::update_ground)'s reading, before it notes whether the vehicle
    /// is lifting off.
    fn read_ground(
        &mut self,
        dt: f32,
        climb: Climb,
        over_low_waypoint: bool,
        estimated_state: &VehicleState,
    ) -> Ground {
        let airborne_height_m = self.config.airborne_height_m;
        let altitude_m = estimated_state.position_m.z;
        let landed = match self.ground.landed {
            Some(landed) => landed,
            None => {
                // Entering a flight that reads the ground: landed if the last setpoint idled
                // and the vehicle is no more than `airborne_height_m` above the known ground.
                let landed = self.ground.last_idle
                    && self
                        .ground
                        .off_known_ground_m(altitude_m)
                        .is_some_and(|up_m| up_m <= airborne_height_m);
                if landed {
                    self.ground.land(altitude_m);
                } else {
                    self.ground.landed = Some(false);
                }
                landed
            }
        };
        if landed {
            let climb_mps = estimated_state.velocity_mps.z;
            if self.ground.falls(dt, climb_mps, &self.config.ground) {
                return Ground::Airborne;
            }
            return self.on_the_ground(climb, estimated_state);
        }
        if climb != Climb::Down || self.ground.touchdown_blocked {
            self.ground.grounded_s = 0.0;
            return Ground::Airborne;
        }
        let below_m = self.ground_margin_m();
        let config = &self.config.ground;
        let target_below = self
            .altitude_target_m
            .is_some_and(|target_m| target_m <= altitude_m - below_m);
        // `<` is false for a NaN speed: an unknown speed never reads as held still.
        let still = estimated_state.velocity_mps.z.abs() < config.touchdown.stopped_mps;
        // `>=` is false for a NaN speed: an unknown speed across doesn't keep it flying.
        let moving_across = estimated_state.velocity_mps.xy().norm() >= config.max_horizontal_mps;
        // Speed gates only the hold's start: a landed vehicle the wind slides along the
        // ground keeps counting toward idle.
        let holding = self.ground.grounded_s > 0.0;
        self.ground.grounded_s = if still && target_below && (holding || !moving_across) {
            self.ground.grounded_s + dt
        } else {
            0.0
        };
        if self.ground.grounded_s < config.touchdown.hold_s {
            return Ground::Airborne;
        }
        // Only a land comes down to stay: over a low waypoint the vehicle climbs off.
        let max_raise_m = config.max_ground_raise_m;
        if over_low_waypoint && self.ground.raise_ground(altitude_m, max_raise_m) {
            return Ground::Airborne;
        }
        self.ground.land(altitude_m);
        self.ground.grounded_s = 0.0;
        self.on_the_ground(climb, estimated_state)
    }

    /// Whether a vehicle that a wing may carry, so nothing reads it landed, is at rest all the
    /// same: asked to sink, it has for the touchdown hold flown no `thrust` at all, moved
    /// vertically slower than `stopped_mps`, and across slower than `max_horizontal_mps`.
    ///
    /// Left flying its waypoint, a quadplane landed in a wind wound its lateral, angle, and rate
    /// integrals up against the ground: X-Plane's Alia reared up on its gear, 10 times past 8° in
    /// 160 s (#1068). With no collective, tilting moves it nowhere, so guidance asks for level at
    /// the present heading and marks the setpoint idle, which holds the stabilizer's integrals.
    /// It isn't read landed: the altitude loop keeps flying, and any thrust, motion, or climb
    /// ends the rest. In the air a wing holding it still does the same, for as long as it does
    /// (8.1 s at most on the sim), and it flies on as soon as it sinks.
    ///
    /// The wing starts a rest, but the rest then holds by itself: ended by each gust that falls
    /// below the airspeed the wing may carry at, it let moments build to 1.00, their limit, on
    /// the sim. A thrust floor above 0, or altitude gains that leave some collective on the ground,
    /// keep it from starting. An unknown (NaN) speed isn't still.
    pub(super) fn rests_under_a_wing(
        &mut self,
        dt: f32,
        climb: Climb,
        ground: Ground,
        thrust: f32,
        estimated_state: &VehicleState,
    ) -> bool {
        let config = &self.config.ground;
        let velocity_mps = estimated_state.velocity_mps;
        let still = velocity_mps.z.abs() < config.touchdown.stopped_mps
            && velocity_mps.xy().norm() < config.max_horizontal_mps;
        let started = self.ground.touchdown_blocked || self.ground.resting_s > 0.0;
        self.ground.resting_s =
            if started && climb == Climb::Down && !ground.idle() && thrust <= 0.0 && still {
                self.ground.resting_s + dt
            } else {
                0.0
            };
        self.ground.resting_s >= config.touchdown.hold_s
    }

    /// A landed vehicle asked to `climb`: lifting off, airborne once it climbs off, or idle.
    fn on_the_ground(&mut self, climb: Climb, estimated_state: &VehicleState) -> Ground {
        if climb != Climb::Up {
            self.altitude_target_m = None;
            self.descent_speed_mps = 0.0;
            self.thrust_floored = false;
            self.altitude = AltitudeController::default();
            return Ground::Idle;
        }
        let liftoff_m = self.ground.ground_altitude_m + self.ground_margin_m();
        // `>` is false for NaN: an unknown climb or height doesn't lift off on its own.
        let lifted_off = estimated_state.velocity_mps.z > DESCENDING_MPS
            || estimated_state.position_m.z > liftoff_m;
        if !lifted_off {
            return Ground::LiftingOff;
        }
        self.ground.landed = Some(false);
        Ground::Airborne
    }
}
