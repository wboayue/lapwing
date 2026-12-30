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
    AltitudeController, InvalidConfig, check, check_positive, check_unit_interval,
};
use crate::math::all_finite;
use crate::{Vec2, Vec3, VehicleState};

use super::CopterGuidance;

#[cfg(test)]
mod tests;

/// Default [`GroundConfig::grounded_target_share`]. At a quarter, a full-down push on a
/// vehicle resting on the ground idles it in 1.45 s on the sim, against 1.63 s at a half; the
/// RealFlight QuadCopterX's pilot let go after about 1.4 s (#441).
pub const DEFAULT_GROUNDED_TARGET_SHARE: f32 = 0.25;

/// How many ground margins below the known ground a waypoint at its height aims
/// ([`aim_waypoint`](CopterGuidance::aim_waypoint)): 0.5 m at the defaults. From 3 m down to
/// a waypoint at the ground's height on the sim, with the descent capped at the land speed, it
/// idles 1.41–1.52 s after touching the ground (quad_x, heavy_quad, alia250_hover); at 1.2
/// margins it took 2.2–2.4 s (#717).
const AIM_BELOW_GROUND_MARGINS: f32 = 2.0;

/// Default [`GroundConfig::max_horizontal_mps`]: PX4's `LNDMC_XY_VEL_MAX` default. On the
/// sim it leaves every landing's time from touchdown to idle unchanged, across quad_x,
/// heavy_quad, and alia250_hover, straight down, at the end of 20 m and 50 m legs, and in an
/// 8 m/s crosswind, while a 100 m leg to a waypoint at 0 m, which idled at 0.66 m crossing at
/// 12.5–15 m/s, no longer idles in the air (#720).
pub const DEFAULT_MAX_HORIZONTAL_MPS: f32 = 1.5;

/// Default [`GroundConfig::landing_radius_m`]. On the sim, a waypoint at the ground's height
/// 20 m or 50 m away touches down 0.3–0.9 m short of it at 0.2–0.65 m/s across; at 3 m the
/// descent starts 3 m out and touches down 1.4 m short at 1.6 m/s across (#717).
pub const DEFAULT_LANDING_RADIUS_M: f32 = 1.0;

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
    /// How close across, in meters, the vehicle must be to a waypoint at the known ground's
    /// height before waypoint flight descends onto the ground; further out it descends along
    /// the leg, never below the ground margin over the ground, so a leg to the waypoint doesn't
    /// meet the ground on the way. Higher: the descent starts further out, so it touches down
    /// short of the waypoint and sliding; lower: a waypoint the lateral loop settles wide of
    /// hovers over it instead of landing. Positive. Defaults to [`DEFAULT_LANDING_RADIUS_M`].
    pub landing_radius_m: f32,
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
    /// The touchdown detector's defaults, a quarter of the leash, a 1 m landing radius,
    /// 1.5 m/s across, and airborne on a 0.5 m/s sink for 0.1 s.
    fn default() -> Self {
        Self {
            touchdown: TouchdownConfig::default(),
            grounded_target_share: DEFAULT_GROUNDED_TARGET_SHARE,
            landing_radius_m: DEFAULT_LANDING_RADIUS_M,
            max_horizontal_mps: DEFAULT_MAX_HORIZONTAL_MPS,
            airborne_sink_mps: DEFAULT_AIRBORNE_SINK_MPS,
            airborne_sink_s: DEFAULT_AIRBORNE_SINK_S,
        }
    }
}

impl GroundConfig {
    /// Checks that `touchdown` is valid ([`TouchdownConfig::validate`]),
    /// `grounded_target_share` is in `(0, 1]`, `landing_radius_m`, `max_horizontal_mps`, and
    /// `airborne_sink_s` are positive and finite, and `airborne_sink_mps` is finite and above
    /// [`DESCENDING_MPS`].
    ///
    /// # Errors
    ///
    /// [`InvalidConfig`] naming the first field out of range.
    pub fn validate(&self) -> Result<(), InvalidConfig> {
        self.touchdown.validate()?;
        check_unit_interval("grounded_target_share", self.grounded_target_share)?;
        check_positive("landing_radius_m", self.landing_radius_m)?;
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

/// Where waypoint flight's altitude target descends to, and how fast at most
/// ([`aim_waypoint`](CopterGuidance::aim_waypoint)).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct WaypointAim {
    /// The altitude, in meters, the target descends toward.
    pub(super) altitude_m: f32,
    /// The target's fastest descent, in m/s.
    pub(super) max_descent_mps: f32,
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

/// Whether the vehicle is on the ground, and what reads it. Altitude-hold, waypoint, and land
/// flight share it, as they share the altitude target.
#[derive(Debug, Clone)]
pub(super) struct GroundState {
    /// The last setpoint of any flight idled, or guidance was just primed: a flight that reads
    /// the ground, entered low, starts on it. Kept across [`reset`](Self::reset).
    last_idle: bool,
    /// `None` until a flight that reads the ground starts, which reads it from how the last
    /// setpoint flew and the height above the [known ground](Self::known_ground_m).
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
    /// The altitude, in meters, of the ground the vehicle last stood on: where guidance was
    /// primed on it, or where it last read landed. `None` until either. Kept across
    /// [`reset`](Self::reset), so a waypoint flown after any flight aims for it
    /// ([`aim_waypoint`](CopterGuidance::aim_waypoint)). Each arming starts it over: armed in the
    /// air under a target above it, a vehicle climbs away as from the ground, and that height
    /// stays its known ground until it next lands.
    known_ground_m: Option<f32>,
    /// [`known_ground_m`](Self::known_ground_m) from before the last landed reading, or from
    /// before the arming it began at, put back when that reading proves to be of a vehicle in
    /// the air. Kept across [`reset`](Self::reset).
    known_before_m: Option<f32>,
    /// Nothing has flown since guidance was primed, so [`known_ground_m`](Self::known_ground_m)
    /// is only where it was primed: in the air, if the vehicle was armed there. Kept across
    /// [`reset`](Self::reset).
    just_primed: bool,
    /// Where across, in meters, the waypoint is that waypoint flight began landing on
    /// ([`aim_waypoint`](CopterGuidance::aim_waypoint)): that landing holds past the landing
    /// radius until the waypoint moves or leaves the ground's height.
    landing_on_m: Option<Vec2>,
    /// The waypoint leg being flown, from where the vehicle was when it began
    /// ([`aim_waypoint`](CopterGuidance::aim_waypoint)): a crossing to a waypoint at the
    /// ground's height descends along it. `None` outside waypoint flight, and until a finite
    /// position starts one.
    leg: Option<Leg>,
    /// The altitude, in meters, waypoint flight aimed at when the vehicle last came down to it
    /// ([`settle_onto_ground`](CopterGuidance::settle_onto_ground)): that waypoint asks it down
    /// no more. `None` until one does, and outside waypoint flight.
    arrived_m: Option<f32>,
}

/// A waypoint leg, from where the vehicle was when it began to its waypoint.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Leg {
    /// The waypoint, in meters (north, east).
    to_m: Vec2,
    /// The waypoint's altitude, in meters.
    to_altitude_m: f32,
    /// Where the vehicle was when the leg began, in meters (north, east, up).
    from_m: Vec3,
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
            known_ground_m: None,
            known_before_m: None,
            just_primed: true,
            landing_on_m: None,
            leg: None,
            arrived_m: None,
        }
    }
}

impl GroundState {
    /// Primed again: on the ground, which is at `ground_m` when finite. The ground known until
    /// now stays behind it, in case the vehicle turns out to be in the air.
    pub(super) fn primed(&self, ground_m: f32) -> Self {
        let known_before_m = if self.just_primed {
            self.known_before_m
        } else {
            self.known_ground_m
        };
        Self {
            known_ground_m: Some(ground_m).filter(|g| g.is_finite()),
            known_before_m,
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
            known_ground_m: self.known_ground_m,
            known_before_m: self.known_before_m,
            just_primed: self.just_primed,
            ..Self::default()
        };
    }

    /// Forgets the waypoint leg, and the arrival at its waypoint, for when flight other than
    /// waypoint flight runs: the next waypoint starts a leg from where the vehicle is then, and
    /// a land reads the ground.
    pub(super) fn forget_waypoint(&mut self) {
        self.leg = None;
        self.arrived_m = None;
    }

    /// Whether the vehicle has come down to its waypoint, which asks it down no more.
    pub(super) fn arrived(&self) -> bool {
        self.arrived_m.is_some()
    }

    /// Forgets how long the vehicle has rested, for when flight other than waypoint and land
    /// flight runs.
    pub(super) fn forget_rest(&mut self) {
        self.resting_s = 0.0;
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
            self.known_before_m = self.known_ground_m;
        }
        if altitude_m.is_finite() {
            self.known_ground_m = Some(altitude_m);
        }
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
        self.known_ground_m = self.known_before_m;
        true
    }

    /// How far `altitude_m` is above the known ground, in meters; `None` without one.
    pub(super) fn off_known_ground_m(&self, altitude_m: f32) -> Option<f32> {
        self.known_ground_m.map(|ground_m| altitude_m - ground_m)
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
    /// - In flight, a sink the ground holds up lands it ([`Ground::Idle`]); outside a VTOL's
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
        let ground = self.read_ground(dt, climb, estimated_state);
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

    /// Where a waypoint descent to `waypoint_m`, at `position_m` across, aims with the vehicle
    /// at `vehicle_m` (north, east, up):
    /// `waypoint_m` as given, unless the waypoint is at the known ground's height, within the
    /// ground margin of it either way (the known ground: where guidance was primed on the
    /// ground, or last read landed). Then:
    ///
    /// - Within [`landing_radius_m`](GroundConfig::landing_radius_m) across, the target aims
    ///   [`AIM_BELOW_GROUND_MARGINS`] margins below that ground, descending no faster than
    ///   [`land_speed_mps`](super::CopterGuidanceConfig::land_speed_mps): a landing.
    /// - Further out, or with the distance unknown, it crosses, unless the vehicle is landed,
    ///   or began landing on this waypoint within the radius. A crossing descends along the
    ///   leg ([`along_the_leg_m`](Self::along_the_leg_m)), never below the ground margin over
    ///   the ground, so the vehicle doesn't meet the ground on the way.
    ///
    /// A target stopped at the ground's height never reads a touchdown: it isn't descending,
    /// and a vehicle resting under it holds about hover thrust, too much for the low-thrust
    /// checks of ArduPilot's and PX4's land detectors too (#717). Aimed below, the target is
    /// still descending when the ground stops the vehicle, so the touchdown reads and it
    /// idles, as a landed vehicle already does under a waypoint within the margin. Over ground
    /// lower than the known one, the vehicle stops that far below the waypoint rather than
    /// descending until it meets the ground. Aimed below while still crossing, a 50 m leg met
    /// the ground 28 m short at 11 m/s on the sim. A waypoint further below the known ground
    /// flies as given: its target is still descending where the ground stops the vehicle,
    /// and a descent into a valley below the takeoff keeps its full speed. A NaN waypoint
    /// passes through.
    pub(super) fn aim_waypoint(
        &mut self,
        waypoint_m: f32,
        position_m: Vec2,
        vehicle_m: Vec3,
    ) -> WaypointAim {
        self.follow_leg(waypoint_m, position_m, vehicle_m);
        let as_given = WaypointAim {
            altitude_m: waypoint_m,
            max_descent_mps: self.config.max_descent_mps,
        };
        let Some(ground_m) = self.ground.known_ground_m else {
            return as_given;
        };
        let margin_m = self.ground_margin_m();
        // `contains` is false for NaN: an unknown waypoint is flown as given.
        if !(ground_m - margin_m..=ground_m + margin_m).contains(&waypoint_m) {
            self.ground.landing_on_m = None;
            return as_given;
        }
        let distance_m = (position_m - vehicle_m.xy()).norm();
        // `contains` is false for an unknown distance: crossing, not landing.
        if (0.0..=self.config.ground.landing_radius_m).contains(&distance_m) {
            self.ground.landing_on_m = Some(position_m);
        }
        // A landing begun on this waypoint, or done, keeps landing past the radius, so a
        // descent that drifts out still lands, and a landed vehicle whose altitude reads a few
        // millimeters under the ground doesn't read the crossing height as a climb and spool
        // up (verifier's probe: −5 mm, 1.2 m across). Latched on the waypoint, not read from
        // the target's height: a target still low from a waypoint below the ground would
        // land the vehicle where it is, 20 m short of the next one.
        let landing =
            self.ground.landed == Some(true) || self.ground.landing_on_m == Some(position_m);
        if !landing {
            self.ground.landing_on_m = None;
            let crossing_m = ground_m + margin_m;
            // `max` drops a NaN: off the leg's line, the crossing height.
            let altitude_m = crossing_m.max(self.along_the_leg_m(crossing_m, vehicle_m.xy()));
            return WaypointAim {
                altitude_m,
                ..as_given
            };
        }
        WaypointAim {
            altitude_m: ground_m - AIM_BELOW_GROUND_MARGINS * margin_m,
            max_descent_mps: self.config.land_speed_mps,
        }
    }

    /// `aim`, for a waypoint at `waypoint_m`, or a sink onto the ground for a vehicle at
    /// `altitude_m` that is about to meet it; and notes whether the vehicle has arrived.
    ///
    /// **Arrival.** Once the vehicle is down to the ground margin above its aim, that aim asks
    /// it down no more, so nothing it does there reads as a touchdown, until one more than the
    /// margin lower does. A target eases onto its waypoint and never quite stops, and one leashed
    /// under a vehicle floating over it keeps a descent's speed, so without this a hold that lift
    /// floated 0.25 m up read as landed: X-Plane's Alia cut its lift rotors 23 times in one hover
    /// in wind, falling 0.65 to 1.4 m each time (#1088).
    ///
    /// **Sink.** Landing on the waypoint ([`aim_waypoint`](Self::aim_waypoint)), or flying to one
    /// under the known ground by more than the margin and no more than the leash, a vehicle from
    /// the margin under that ground to
    /// [`airborne_height_m`](super::CopterGuidanceConfig::airborne_height_m) over it sinks as a
    /// land does, its target never stopping. Stopped just under the ground instead, the target
    /// left a quadplane its wing may carry with some collective, so it never rested
    /// ([`rests_under_a_wing`](Self::rests_under_a_wing)) and its loops wound up (#1090). Over
    /// ground lower than the known one the vehicle arrives, and holds.
    ///
    /// Such a vehicle back up at the known ground (half the margin under it, or higher) hasn't
    /// arrived after all: a height reading that dips 0.3 m or more as it touches down would
    /// otherwise leave it standing there, flying.
    pub(super) fn settle_onto_ground(
        &mut self,
        waypoint_m: f32,
        altitude_m: f32,
        aim: WaypointAim,
    ) -> WaypointAim {
        let margin_m = self.ground_margin_m();
        // Comparisons are false for NaN: an unknown height or waypoint changes nothing.
        if altitude_m <= aim.altitude_m + margin_m {
            self.ground.arrived_m = Some(aim.altitude_m);
        } else if self
            .ground
            .arrived_m
            .is_some_and(|arrived_m| aim.altitude_m < arrived_m - margin_m)
        {
            self.ground.arrived_m = None;
        }

        let Some(ground_m) = self.ground.known_ground_m else {
            return aim;
        };
        let under_ground =
            (-self.config.altitude_leash_m..-margin_m).contains(&(waypoint_m - ground_m));
        let off_ground_m = altitude_m - ground_m;
        if !(under_ground || self.ground.landing_on_m.is_some()) {
            return aim;
        }
        if off_ground_m >= -0.5 * margin_m {
            self.ground.arrived_m = None;
        }
        if self.ground.arrived()
            || !(-margin_m..=self.config.airborne_height_m).contains(&off_ground_m)
        {
            return aim;
        }
        WaypointAim {
            altitude_m: f32::NEG_INFINITY,
            max_descent_mps: self.config.land_speed_mps.min(aim.max_descent_mps),
        }
    }

    /// Starts a leg from the vehicle at `vehicle_m` when the waypoint, `waypoint_m` high at
    /// `position_m` across, is new. A non-finite position starts none, so the next tick
    /// retries. A waypoint that moves every tick starts a leg every tick.
    fn follow_leg(&mut self, waypoint_m: f32, position_m: Vec2, vehicle_m: Vec3) {
        let same = self
            .ground
            .leg
            .is_some_and(|leg| leg.to_m == position_m && leg.to_altitude_m == waypoint_m);
        if same {
            return;
        }
        self.ground.leg = all_finite(&vehicle_m).then_some(Leg {
            to_m: position_m,
            to_altitude_m: waypoint_m,
            from_m: vehicle_m,
        });
    }

    /// The altitude, in meters, on the straight line from where the leg began to
    /// `crossing_m` over its waypoint, at how far along the leg the vehicle at `here_m`
    /// (north, east) has come: the vehicle's position projected onto the leg, from 0 at its
    /// start to 1 at the waypoint. NaN with no leg or a non-finite position.
    ///
    /// Aimed at the crossing height from the leg's start, the target dropped there at the
    /// descent limit and the vehicle crossed the leg a quarter meter up: on the sim, at full
    /// tilt alia250_hover met the ground 91 m short of a waypoint 100 m away and never idled,
    /// and quad_x skimmed it at 0.08 m (#726). Along the line, both cross clear of it.
    /// ArduPilot's and PX4's waypoint legs descend along the same line
    /// (`SCurve::calculate_track` under `AC_WPNav`; PX4's `PositionSmoothing`, which follows
    /// the line from the previous waypoint).
    fn along_the_leg_m(&self, crossing_m: f32, here_m: Vec2) -> f32 {
        let Some(leg) = self.ground.leg else {
            return f32::NAN;
        };
        let leg_m = leg.to_m - leg.from_m.xy();
        let length_m = leg_m.norm();
        // A leg begun within the landing radius lands rather than crossing, so a crossing's
        // leg is longer than the radius; this guards the division. A NaN length passes, and
        // its NaN progress gives NaN.
        if length_m <= 0.0 {
            return f32::NAN;
        }
        let progress =
            ((here_m - leg.from_m.xy()).dot(&leg_m) / (length_m * length_m)).clamp(0.0, 1.0);
        leg.from_m.z + (crossing_m - leg.from_m.z) * progress
    }

    /// [`update_ground`](Self::update_ground)'s reading, before it notes whether the vehicle
    /// is lifting off.
    fn read_ground(&mut self, dt: f32, climb: Climb, estimated_state: &VehicleState) -> Ground {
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
                        .known_ground_m
                        .is_some_and(|ground_m| altitude_m <= ground_m + airborne_height_m);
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
    /// (8.3 s at most on the sim), and it flies on as soon as it sinks.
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
