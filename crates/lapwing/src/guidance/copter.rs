//! Guidance for multirotors such as the QuadCopter X: waypoint navigation and pilot-stick
//! interpretation, feeding [`CopterStabilizer`](crate::stabilizers::copter::CopterStabilizer).
//!
//! | Control input | Setpoint |
//! |---|---|
//! | [`ControlInput::Rate`] | [`Setpoint::Rate`], sticks passed through; the heading-hold target follows the vehicle |
//! | [`ControlInput::AbsoluteRate`] | [`Setpoint::BodyRate`]: rates passed through (the stabilizer saturates them); the heading-hold target follows the vehicle; thrust saturated to `[0, 1]`, not boosted |
//! | [`ControlInput::Attitude`] | [`Setpoint::Attitude`]: roll/pitch sticks scaled to [`max_stick_angles_rad`](CopterGuidanceConfig::max_stick_angles_rad); yaw stick slews a heading-hold target at up to [`stick_yaw_rate_radps`](CopterGuidanceConfig::stick_yaw_rate_radps); throttle boosted by 1/cos(tilt) so tilting doesn't sink (none when inverted) |
//! | [`ControlInput::AbsoluteAttitude`] | [`Setpoint::Attitude`]: roll/pitch passed through (the stabilizer saturates them); the heading replaces the heading-hold target (NaN holds it); thrust saturated to `[0, 1]`, not boosted |
//! | [`ControlInput::Waypoint`] | [`Setpoint::Attitude`]: lateral position → velocity (shaped at [`max_accel_mps2`](crate::controllers::LateralControllerConfig::max_accel_mps2) when set, braking onto the waypoint along a braking curve) → acceleration (growing at most [`max_jerk_mps3`](crate::controllers::LateralControllerConfig::max_jerk_mps3) per second, braking and turning at most [`max_brake_jerk_mps3`](crate::controllers::LateralControllerConfig::max_brake_jerk_mps3)) → roll/pitch (every [`navigation_period_s`](CopterGuidanceConfig::navigation_period_s), ramped between runs over [`tilt_ramp_share`](CopterGuidanceConfig::tilt_ramp_share) of it), altitude loop → thrust (every tick), heading turned to the waypoint's [`heading_rad`](WaypointCommand::heading_rad) at up to [`heading_rate_radps`](CopterGuidanceConfig::heading_rate_radps) when set, otherwise along the leg at up to [`waypoint_yaw_radps`](CopterGuidanceConfig::waypoint_yaw_radps) (held on a leg shorter than [`waypoint_yaw_min_leg_m`](CopterGuidanceConfig::waypoint_yaw_min_leg_m)), or on station turned to put a wingtip into the wind when [`wind_heading_min_mps`](CopterGuidanceConfig::wind_heading_min_mps) is set, each turn's rate building and easing off at [`waypoint_yaw_accel_radps2`](CopterGuidanceConfig::waypoint_yaw_accel_radps2); descents slewed at up to [`max_descent_mps`](CopterGuidanceConfig::max_descent_mps), starting from the vehicle's climb (shed at [`climb_decel_mps2`](CopterGuidanceConfig::climb_decel_mps2)) or from hover, speeding up and braking to stop on the waypoint at [`descent_accel_mps2`](CopterGuidanceConfig::descent_accel_mps2), at most [`altitude_leash_m`](CopterGuidanceConfig::altitude_leash_m) below the vehicle; climbs slewed the same way at up to [`max_climb_mps`](CopterGuidanceConfig::max_climb_mps) (a faster climb under way shed to it), at most `altitude_leash_m` above the vehicle; a crossing to a waypoint at the ground's height descends along the leg ([`GroundConfig`]) |
//! | [`ControlInput::AltitudeHold`] | [`Setpoint::Attitude`]: roll, pitch, and yaw sticks as [`ControlInput::Attitude`]'s; the climb stick a climb rate ([`AltitudeHoldConfig`]) that moves an altitude target the altitude loop flies, leashed [`altitude_leash_m`](CopterGuidanceConfig::altitude_leash_m) from the vehicle; centered, it brakes and holds the height it stops at; idle on the ground until the stick climbs |
//! | [`ControlInput::Land`] | [`Setpoint::Attitude`]: as a waypoint at the land position, heading held (or turned to a wingtip into the wind, as on station), with an altitude target that keeps descending at [`land_speed_mps`](CopterGuidanceConfig::land_speed_mps), starting as a waypoint descent does and speeding up to it at [`descent_accel_mps2`](CopterGuidanceConfig::descent_accel_mps2), at most [`altitude_leash_m`](CopterGuidanceConfig::altitude_leash_m) below the vehicle; with a NaN land position or no horizontal position estimate, level where it is ([`LandCommand`]) |
//! | [`ControlInput::Descend`] | [`Setpoint::Attitude`]: level, heading held, sinking at a steady rate on the climb rate alone with the thrust held near hover, never reading the height ([`DescendConfig`]) |
//!
//! Piloted inputs mark their setpoint [`idle`](crate::AttitudeSetpoint::idle) while the
//! throttle is at or below [`idle_throttle`](CopterGuidanceConfig::idle_throttle) (or NaN), as ArduPilot spools to ground idle on
//! `throttle_zero` in its piloted modes (`ModeStabilize::run`). Altitude-hold, waypoint, and
//! land flight mark it while the vehicle sits on the ground with nothing asking it up
//! ([`GroundConfig`]).
//! An idle setpoint's heading follows the vehicle's.
//!
//! [`ThrustLimits`] bound the thrust while flying (all off by default): a floor, a sink guard
//! for piloted flight, and a ceiling on the tilt boost. A tailsitter's control surfaces need
//! the propwash, a sink turns the airflow against it, and differential thrust needs headroom.
//!
//! Switching modes doesn't jump the heading: attitude, absolute-attitude, waypoint, and land
//! flight share one heading-hold target, and rate flight keeps it on the vehicle's heading.
//! Waypoint flight slews that target along the leg, from where the leg began to its waypoint,
//! as ArduPilot's and PX4's defaults face the next waypoint (`WP_YAW_BEHAVIOR`,
//! `ArduCopter/config.h`; `MPC_YAW_MODE`, PX4 `FlightTaskAuto::_set_heading_from_mode`), so a
//! leg behind the vehicle isn't flown tail first. The leg's direction, not the bearing from the
//! vehicle, keeps a braking overshoot or a hold drifting in wind from turning the nose around.
//! The
//! altitude and lateral loops start fresh each time waypoint or land flight is entered, with
//! the altitude target starting from the vehicle's altitude, and the tilt and the lateral
//! acceleration growing from the tilt the vehicle flies.

use core::f32::consts::{FRAC_PI_2, FRAC_PI_4, PI};

use crate::estimation::wind::WindConfig;
use crate::nalgebra::UnitQuaternion;
use crate::{GRAVITY, Vec2, WindEstimate};

use crate::commanders::touchdown::DESCENDING_MPS;
use crate::commanders::waypoint::DEFAULT_ACCEPTANCE_RADIUS_M;
use crate::controllers::*;
use crate::controllers::{
    Section, check, check_limit, check_positive, check_tilt, check_unit_interval,
};
use crate::{
    AbsoluteAttitudeCommand, AbsoluteRateCommand, AttitudeCommand, AttitudeSetpoint,
    BodyRateSetpoint, Configurable, ControlInput, FlightRegime, Guidance, LandCommand,
    RateSetpoint, Saturation, Setpoint, VehicleState, WaypointCommand,
};

use super::rate_divider::RateDivider;
use crate::math::{
    all_finite, assert_dt, cap_magnitude, euler_angles, guard_sink, saturate_throttle,
    saturate_unit, shaped_closing_speed, tilt_boost, wrap_angle,
};
use altitude_hold::HoldState;
pub use altitude_hold::{
    AltitudeHoldConfig, DEFAULT_CLIMB_ACCEL_MPS2, DEFAULT_CLIMB_DEADZONE, DEFAULT_LOCK_SPEED_MPS,
    DEFAULT_MAX_CLIMB_MPS, DEFAULT_MAX_SINK_MPS,
};
use descend::DescendState;
pub use descend::{
    DEFAULT_DESCEND_MAX_ACCEL_MPS2, DEFAULT_DESCEND_MAX_TILT_BOOST, DEFAULT_DESCEND_SPEED_MPS,
    DescendConfig,
};
use ground::{Climb, Ground, GroundState};
pub use ground::{
    DEFAULT_AIRBORNE_SINK_MPS, DEFAULT_AIRBORNE_SINK_S, DEFAULT_GROUNDED_TARGET_SHARE,
    DEFAULT_MAX_GROUND_RAISE_M, DEFAULT_MAX_HORIZONTAL_MPS, DEFAULT_WAYPOINT_CLEARANCE_M,
    GroundConfig,
};
use hover_wind::HoverWind;
use land_push::LandPush;
pub use land_push::{
    DEFAULT_LAND_PUSH_ACCEL_FILTER_S, DEFAULT_LAND_PUSH_LOW_THRUST_SHARE,
    DEFAULT_LAND_PUSH_MAX_RESPONSE, DEFAULT_LAND_PUSH_S, DEFAULT_LAND_PUSH_SHARE,
    DEFAULT_LAND_PUSH_STILL_ACCEL_MPS2, DEFAULT_LAND_PUSH_STILL_CLIMB_MPS,
    DEFAULT_LAND_PUSH_STILL_S, LandPushConfig,
};
use leg_heading::LegHeading;
use tilt_ramp::TiltRamp;

mod altitude_hold;
mod descend;
mod ground;
mod hover_wind;
mod land_push;
mod leg_heading;
mod params;
#[cfg(test)]
mod tests;
mod tilt_ramp;
mod wind_heading;

/// Default [`CopterGuidanceConfig::stick_yaw_rate_radps`]: 1 rad/s (~57°/s).
pub const DEFAULT_STICK_YAW_RATE_RADPS: f32 = 1.0;

/// Default [`CopterGuidanceConfig::max_tilt_rad`]: 27°, leaving thrust headroom to climb while
/// translating (60% of the default 45° stabilizer limit).
pub const DEFAULT_MAX_TILT_RAD: f32 = 27.0_f32.to_radians();

/// Default [`CopterGuidanceConfig::max_stick_angles_rad`] per axis: 45°, the default stabilizer
/// limit, so full stick is full tilt.
pub const DEFAULT_MAX_STICK_ANGLE_RAD: f32 = FRAC_PI_4;

/// Default [`CopterGuidanceConfig::navigation_period_s`]: 50 Hz, a fifth of the usual 250 Hz
/// inner loop.
pub const DEFAULT_NAVIGATION_PERIOD_S: f32 = 0.02;

/// Default [`CopterGuidanceConfig::max_descent_mps`]: fast enough for the figure-eight's
/// descending half (up to about 3 m/s at 7 m/s cruise).
pub const DEFAULT_MAX_DESCENT_MPS: f32 = 3.0;

/// Default [`CopterGuidanceConfig::max_climb_mps`]: PX4's automatic climb limit,
/// `MPC_Z_V_AUTO_UP` (`mc_pos_control`), which also flies the figure-eight's climbing half (up
/// to about 3 m/s at 7 m/s cruise) unslowed. ArduPilot's `WP_SPD_UP` (`AC_WPNav`) is 2.5 m/s.
pub const DEFAULT_MAX_WAYPOINT_CLIMB_MPS: f32 = 3.0;

/// Default [`CopterGuidanceConfig::descent_accel_mps2`]: ArduPilot's waypoint vertical
/// acceleration limit, `WP_ACC_Z` (`libraries/AC_WPNav/AC_WPNav.cpp`).
pub const DEFAULT_DESCENT_ACCEL_MPS2: f32 = 1.0;

/// Default [`CopterGuidanceConfig::climb_decel_mps2`]: ArduPilot's quadplane vertical
/// acceleration limit, `Q_PILOT_ACCEL_Z`, which it sheds a tailsitter's climb at after a
/// handover (`QuadPlane::run_z_controller`). On the sim tailsitter handed over
/// at +3.4 m/s with a 1.5 m/s descent limit, it sank 1.61 m/s and rose 2.6 m; 1 m/s² rose
/// 6.1 m (33 m at +8.1 m/s), g sank 1.75 m/s, and a target starting at rest 1.98 m/s (#462).
pub const DEFAULT_CLIMB_DECEL_MPS2: f32 = 2.5;

/// Default [`CopterGuidanceConfig::waypoint_yaw_radps`]: 60°/s, ArduPilot's waypoint yaw slew
/// (`ATC_RATE_WPY_MAX`, `libraries/AC_AttitudeControl/AC_AttitudeControl.h`) and PX4's
/// (`MPC_YAWRAUTO_MAX`).
pub const DEFAULT_WAYPOINT_YAW_RADPS: f32 = 60.0_f32.to_radians();

/// Default [`CopterGuidanceConfig::waypoint_yaw_accel_radps2`]: 40°/s². PX4 accelerates its
/// waypoint yaw at 20°/s² (`MPC_YAWRAUTO_ACC`, `HeadingSmoothing`), but at 20 a leg behind the
/// vehicle is still 46° off its direction a quarter of the way along, past PX4's 12° heading
/// acceptance (`MIS_YAW_ERR`); at 40 it is within it. On the sim figure-eight's lateral
/// switches, quail_x4's least motor (on RealFlight's rate gains) is 0.35 at 40 and 0.39 at 20,
/// against 0.16 with the leg's start unshaped (#970).
pub const DEFAULT_WAYPOINT_YAW_ACCEL_RADPS2: f32 = 40.0_f32.to_radians();

/// Default [`CopterGuidanceConfig::tilt_ramp_share`]: the whole period, so the tilt never
/// steps between the lateral loop's runs. Half a period left quail_x4's roll and pitch moments
/// pinned on 10.8% of a sim figure-eight's airborne ticks, the whole period on 1.2% (#970).
pub const DEFAULT_TILT_RAMP_SHARE: f32 = 1.0;

/// Default [`CopterGuidanceConfig::heading_rate_radps`]: the waypoint yaw slew, 60°/s, which
/// ArduPilot also turns to a commanded yaw at (`ATC_RATE_WPY_MAX`).
pub const DEFAULT_HEADING_RATE_RADPS: f32 = DEFAULT_WAYPOINT_YAW_RADPS;

/// Default [`CopterGuidanceConfig::waypoint_yaw_min_leg_m`]: the waypoint follower's
/// [`DEFAULT_ACCEPTANCE_RADIUS_M`], since a shorter leg is reached as it begins; PX4 likewise
/// holds its yaw inside the acceptance radius (`FlightTaskAuto::_set_heading_from_mode`).
pub const DEFAULT_WAYPOINT_YAW_MIN_LEG_M: f32 = DEFAULT_ACCEPTANCE_RADIUS_M;

/// Default [`CopterGuidanceConfig::heading_yield_rad`]: 30°. On the sim quadplane, 20°–45°
/// all yield to the fin in 5 and 11 m/s winds and none yields in a calm 180° turn (#452).
pub const DEFAULT_HEADING_YIELD_RAD: f32 = 30.0_f32.to_radians();

/// Default [`CopterGuidanceConfig::heading_yield_rate_radps`]: 0.1 rad/s (about 6°/s), under
/// the turn rate toward the target and over a vehicle held off by its fin (#452).
pub const DEFAULT_HEADING_YIELD_RATE_RADPS: f32 = 0.1;

/// Default [`CopterGuidanceConfig::heading_yield_s`]: 1 s. On the sim quadplane taking off in
/// an 8 m/s crosswind it reaches 29 m in 15.2 s (14.9 s at 0.5 s, 21.9 s never yielding; 13.8 s
/// in a headwind) (#431).
pub const DEFAULT_HEADING_YIELD_S: f32 = 1.0;

/// Default [`CopterGuidanceConfig::airborne_height_m`]: 1 m.
pub const DEFAULT_AIRBORNE_HEIGHT_M: f32 = 1.0;

/// Default [`CopterGuidanceConfig::land_speed_mps`], as PX4's `MPC_LAND_SPEED`.
pub const DEFAULT_LAND_SPEED_MPS: f32 = 0.7;

/// Default [`CopterGuidanceConfig::idle_throttle`]: 0.05.
pub const DEFAULT_IDLE_THROTTLE: f32 = 0.05;

/// Default [`CopterGuidanceConfig::altitude_leash_m`]: 1 m, which keeps a tailsitter handed
/// over still climbing near `max_descent_mps` instead of sinking past it (#400).
pub const DEFAULT_ALTITUDE_LEASH_M: f32 = 1.0;

/// Default [`CopterGuidanceConfig::feedforward_hold_band_mps`]: 0.3 m/s. With no band, the sim
/// eXplora's autotune designed its pitch rate 31% under RealFlight's; at 0.5 m/s the sim
/// tailsitter's steady-wind hold left its band. The eXplora's worst 25 m leg at 1.5 or 3 m/s
/// overshoots 0.25 m at 0.3, 0.46 m at 0.5, and 0.87 m at 1 m/s, and 2.5 m with no
/// feedforward (#609).
pub const DEFAULT_FEEDFORWARD_HOLD_BAND_MPS: f32 = 0.3;

/// Default [`CopterGuidanceConfig::wind_heading_from_wind_rad`]: 80°, a wingtip into the wind
/// 10° short of square. Descending 60 → 20 m in RealFlight's 2 m/s wind, the eXplora's pitch
/// swung up to 9.3–12.7° off its setpoint square on, and 4.9–6.0° at 78–80°; at about 65° it
/// pinned its tilt cap (#470).
pub const DEFAULT_WIND_HEADING_FROM_WIND_RAD: f32 = 80.0_f32.to_radians();

/// Default [`CopterGuidanceConfig::wind_heading_max_sd_rad`]: 15°, which off the 80° target
/// reaches the 65° where the RealFlight eXplora pinned its tilt cap (#470).
pub const DEFAULT_WIND_HEADING_MAX_SD_RAD: f32 = 15.0_f32.to_radians();

/// Default [`CopterGuidanceConfig::wind_heading_deadband_rad`]: 10°; the estimate's direction
/// wanders within 3.3° of RealFlight's wind (#473).
pub const DEFAULT_WIND_HEADING_DEADBAND_RAD: f32 = 10.0_f32.to_radians();

/// Configuration for [CopterGuidance]: the altitude and lateral position loops and the
/// waypoint-flight limits.
///
/// Plain data: [`CopterGuidance::new`] validates it ([`validate`](Self::validate)), and the
/// guidance passes the loop configs to its controllers every tick.
///
/// # Examples
///
/// ```
/// use lapwing::controllers::Gains;
/// use lapwing::guidance::copter::{CopterGuidance, CopterGuidanceConfig};
///
/// let mut config = CopterGuidanceConfig::default();
/// config.altitude.gains = Gains { p: 2.0, i: 0.2, d: 0.1 };
/// config.altitude.hover_thrust = 0.45; // airframe-specific
/// let guidance = CopterGuidance::new(config);
/// ```
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CopterGuidanceConfig {
    /// Altitude loop: altitude error (m) → vertical acceleration (m/s²), fed to the thrust law
    /// with gravity and tilt compensation. Its `hover_thrust` defaults to
    /// [`DEFAULT_HOVER_THRUST`].
    pub altitude: AltitudeControllerConfig,
    /// Lateral loop: horizontal position error (m) → velocity (m/s, capped at the waypoint's
    /// `cruise_speed_mps`) → acceleration (m/s²), flown as a tilt of `atan(|a| / g)` toward it.
    pub lateral: LateralControllerConfig,
    /// Seconds between runs of the lateral position loop; its roll/pitch output is held in
    /// between. `0.0` runs it every tick. Rounded to the nearest tick (at a 4 ms loop, 20 ms
    /// is every 5th tick); each run steps over the actual elapsed time. The altitude loop runs
    /// every tick, since its tilt compensation needs the current attitude. Must be
    /// non-negative and finite. Defaults to [`DEFAULT_NAVIGATION_PERIOD_S`].
    pub navigation_period_s: f32,
    /// Share of [`navigation_period_s`](Self::navigation_period_s) over which the held tilt
    /// moves, a straight line from the last run's to the new one's, instead of stepping to it;
    /// 0 steps. A step reaches the attitude loop's angle D as a one-tick kick in the rate it
    /// asks for, pinning the moments at a new leg (#970). Higher: smoother, the tilt lagging
    /// the lateral loop by up to this share of a period more. Must be in `[0, 1]`. Defaults to
    /// [`DEFAULT_TILT_RAMP_SHARE`].
    pub tilt_ramp_share: f32,
    /// Largest waypoint-flight tilt in radians, in `(0, π/2)`. Caps the magnitude of the
    /// combined roll/pitch request, so a far waypoint can't ask for full tilt while the
    /// altitude loop also wants full climb. It limits the request, not the achieved tilt: the
    /// attitude loop can overshoot it briefly, and the stabilizer's own `max_angles_rad` still
    /// applies. Piloted attitude flight is not capped. Defaults to [`DEFAULT_MAX_TILT_RAD`].
    pub max_tilt_rad: f32,
    /// Roll and pitch in radians that full stick (±1) commands in piloted attitude flight;
    /// the stick scales linearly. The stabilizer saturates to its own `max_angles_rad`, so a
    /// larger value only reaches that limit sooner. Must be non-negative and finite. Defaults
    /// to [`DEFAULT_MAX_STICK_ANGLE_RAD`] on both axes.
    pub max_stick_angles_rad: Vec2,
    /// Rate, in rad/s, at which full yaw stick (±1) slews the heading-hold target in piloted
    /// attitude flight; the stick scales linearly. Higher: a quicker turn on the stick, the
    /// yaw loop lagging further behind the target. Must be non-negative and finite. Defaults to
    /// [`DEFAULT_STICK_YAW_RATE_RADPS`].
    pub stick_yaw_rate_radps: f32,
    /// A piloted throttle (stick, rate, or absolute-attitude thrust) at or below this is idle,
    /// as is NaN: [`ThrustLimits::min_thrust`] and the sink guard don't raise it, so the motors
    /// can idle on the ground and the pilot can still cut them, and the setpoint is marked
    /// [`idle`](crate::AttitudeSetpoint::idle), so the stabilizer holds its integrals. Higher:
    /// more of the stick's bottom left unfloored. In `[0, 1)`. Defaults to
    /// [`DEFAULT_IDLE_THROTTLE`].
    pub idle_throttle: f32,
    /// Fastest descent waypoint flight asks for, in m/s: a target below the vehicle is
    /// approached by an altitude target lowered at up to this rate, so a low waypoint descends
    /// instead of cutting thrust. It limits the target, not the achieved rate: the vehicle can
    /// exceed it briefly while catching up. Must be positive and finite. Defaults to
    /// [`DEFAULT_MAX_DESCENT_MPS`].
    pub max_descent_mps: f32,
    /// Fastest climb waypoint flight asks for, in m/s: a target above the vehicle is approached
    /// by an altitude target raised at up to this rate, speeding up and braking onto the
    /// waypoint at [`descent_accel_mps2`](Self::descent_accel_mps2), so a high waypoint climbs
    /// at a steady rate instead of at full thrust and then cutting the motors to stop. Higher:
    /// reaches a high waypoint sooner, brakes harder there. Like `max_descent_mps` it limits the
    /// target, not the achieved rate. Must be positive and finite. Defaults to
    /// [`DEFAULT_MAX_WAYPOINT_CLIMB_MPS`].
    pub max_climb_mps: f32,
    /// Acceleration a waypoint descent's or climb's target starts and ends with, in m/s², and a
    /// land's starts with: the target's descent or climb rate rises by at most this much per
    /// second, and a waypoint descent's or climb's shrinks toward the waypoint so this much
    /// deceleration stops it there, and is 0 on it. A low one leaves the climb rate near zero for
    /// longer as a land starts, which reads as a touchdown where the climb rate alone tells it
    /// ([`TouchdownConfig::hold_s`](crate::commanders::TouchdownConfig::hold_s)): on the sim
    /// 0.05 m/s² disarmed such lands in the air (#1079).
    /// Within `descent_accel_mps2 / P²` of the waypoint (P the altitude loop's, as ArduPilot
    /// shapes with its vertical position P) the rate is linear in the gap instead, so retuning
    /// that P moves where the braking changes shape. Must be positive and finite. Defaults to
    /// [`DEFAULT_DESCENT_ACCEL_MPS2`].
    pub descent_accel_mps2: f32,
    /// Descent rate of a land ([`ControlInput::Land`]), in m/s. Must be finite and above the
    /// touchdown detector's [`DESCENDING_MPS`] (0.2 m/s), so the detector sees the descent and
    /// the land ends in a disarm. Defaults to [`DEFAULT_LAND_SPEED_MPS`].
    pub land_speed_mps: f32,
    /// Deceleration, in m/s², at which a waypoint or land target latched while the vehicle climbs
    /// sheds that climb: all of it below the vehicle's waypoint or on a land, down to
    /// [`max_climb_mps`](Self::max_climb_mps) above it. The target starts moving up at the
    /// vehicle's climb rate (a sink starts it at rest, as ArduPilot's tailsitter does,
    /// `AC_PosControl::D_init_controller_no_descent`), so the altitude loop doesn't cut thrust to
    /// stop the climb at once: on a tailsitter handed over from a back transition, that cut let the
    /// climb die and the hover fall past the descent limit (#462). Higher: stops the climb lower,
    /// cuts more thrust doing it; a climb of v rises about v² / (2 · this) further. Must be
    /// positive and finite. Defaults to [`DEFAULT_CLIMB_DECEL_MPS2`].
    pub climb_decel_mps2: f32,
    /// How far, in meters, a descending altitude target (waypoint or land) may run below the
    /// vehicle. A vehicle still climbing when the descent begins, as a tailsitter handed over
    /// from a back transition, then gets at most `P · leash` of the altitude loop's downward
    /// pull, so it sinks near `max_descent_mps` instead of past it. Once the ground stops a
    /// landing vehicle, the altitude loop settles on a thrust below hover instead of winding
    /// down toward none. Higher: a harder pull down when the vehicle lags its target. Must be
    /// positive and finite. Defaults to [`DEFAULT_ALTITUDE_LEASH_M`]. Altitude-hold flight
    /// leashes its target this far above the vehicle too.
    pub altitude_leash_m: f32,
    /// How altitude-hold flight's climb stick maps to a climb rate
    /// ([`ControlInput::AltitudeHold`]).
    pub altitude_hold: AltitudeHoldConfig,
    /// When a vehicle held up by the ground reads as on it.
    pub ground: GroundConfig,
    /// How a descend without a height sinks ([`ControlInput::Descend`]).
    pub descend: DescendConfig,
    /// Rate, in rad/s, at which waypoint flight turns the heading-hold target to the leg's
    /// direction, the shorter way round; `0` holds the heading the leg began with, unless
    /// [yielded](Self::heading_yield_s). A leg runs
    /// from where the vehicle was when waypoint flight began or the waypoint changed, to the
    /// waypoint. The vehicle translates while it turns. Land flight holds the heading (or turns
    /// it with [`wind_heading_min_mps`](Self::wind_heading_min_mps)).
    /// Must be non-negative and finite. Defaults to [`DEFAULT_WAYPOINT_YAW_RADPS`].
    pub waypoint_yaw_radps: f32,
    /// Most the rate of that turn, and of a turn to a waypoint's heading or the wingtip
    /// heading at [`heading_rate_radps`](Self::heading_rate_radps), changes per second, in
    /// rad/s²; 0 turns at the full rate at once. The turn speeds up from the rate it had and
    /// slows to stop on its heading, so the yaw moment doesn't step at a new leg or a new
    /// heading. Higher: turns sooner, the yaw moment taking more of the motors' range as the
    /// leg's tilt builds (#970, #973). Must be non-negative and finite. Defaults to
    /// [`DEFAULT_WAYPOINT_YAW_ACCEL_RADPS2`].
    pub waypoint_yaw_accel_radps2: f32,
    /// Most rate, in rad/s, at which waypoint flight turns the heading-hold target to a
    /// waypoint's [`heading_rad`](WaypointCommand::heading_rad), the shorter way round, its rate
    /// building and easing off at [`waypoint_yaw_accel_radps2`](Self::waypoint_yaw_accel_radps2).
    /// Must be positive and finite. Defaults to [`DEFAULT_HEADING_RATE_RADPS`].
    pub heading_rate_radps: f32,
    /// Shortest leg, in meters horizontally when it begins, whose direction waypoint flight
    /// turns to; a shorter one (a hold, a waypoint that moves with the vehicle) keeps the
    /// heading. A change applies from the next leg. Must be
    /// non-negative and finite. Defaults to [`DEFAULT_WAYPOINT_YAW_MIN_LEG_M`].
    pub waypoint_yaw_min_leg_m: f32,
    /// Heading error, in radians, past which waypoint flight counts the heading as stuck while
    /// the vehicle yaws toward the heading-hold target at under
    /// [`heading_yield_rate_radps`](Self::heading_yield_rate_radps). Must be non-negative and
    /// finite. Defaults to [`DEFAULT_HEADING_YIELD_RAD`].
    pub heading_yield_rad: f32,
    /// Yaw rate toward the heading-hold target, in rad/s, below which a heading off it by more
    /// than [`heading_yield_rad`](Self::heading_yield_rad) is stuck. A vehicle turning to its
    /// target yaws toward it faster; one held off by its fin doesn't yaw, or yaws away.
    /// Higher: a slow turn can count as stuck and yield. Must be non-negative and finite.
    /// Defaults to [`DEFAULT_HEADING_YIELD_RATE_RADPS`].
    pub heading_yield_rate_radps: f32,
    /// Seconds the heading stays stuck before waypoint flight yields it: the heading-hold
    /// target then follows the vehicle's heading until the waypoint changes, so a quadplane's
    /// fin swinging the nose into the wind isn't fought for good (#431). `0` never yields.
    /// Must be non-negative and finite. Defaults to [`DEFAULT_HEADING_YIELD_S`].
    pub heading_yield_s: f32,
    /// Least wind, in m/s, that turns the heading-hold target to put a wingtip into the wind
    /// (the vehicle's `x` axis, a tailsitter's belly,
    /// [`wind_heading_from_wind_rad`](Self::wind_heading_from_wind_rad) off where it comes
    /// from) while holding a waypoint or landing, at `heading_rate_radps`. The side is the one
    /// nearer the heading when first picked; the wind estimate ([`wind`](Self::wind)) turns it
    /// only when its direction is known within
    /// [`wind_heading_max_sd_rad`](Self::wind_heading_max_sd_rad), and moves it only past
    /// [`wind_heading_deadband_rad`](Self::wind_heading_deadband_rad). A waypoint's
    /// [`heading_rad`](WaypointCommand::heading_rad) wins, and legs longer than
    /// `waypoint_yaw_min_leg_m` keep their own heading until within that of the waypoint.
    /// `0` turns nothing. Must be non-negative and finite. Defaults to `0`.
    pub wind_heading_min_mps: f32,
    /// Angle, in radians, between the heading [`wind_heading_min_mps`](Self::wind_heading_min_mps)
    /// turns to and where the wind comes from: `π/2` puts a wingtip square into it, less keeps
    /// some of the wind on the belly. In `[0, π]`. Defaults to
    /// [`DEFAULT_WIND_HEADING_FROM_WIND_RAD`].
    pub wind_heading_from_wind_rad: f32,
    /// Most uncertainty in the wind estimate's direction, in radians, that still turns the
    /// heading to it. Higher: turns on a less certain estimate, possibly to a heading off the
    /// wind by this much. Must be non-negative and finite. Defaults to
    /// [`DEFAULT_WIND_HEADING_MAX_SD_RAD`].
    pub wind_heading_max_sd_rad: f32,
    /// Least change, in radians, in the wind's wingtip heading that moves a latched one.
    /// Higher: fewer turns chasing the estimate's wander, a heading further off the wind
    /// before it moves. Must be non-negative and finite. Defaults to
    /// [`DEFAULT_WIND_HEADING_DEADBAND_RAD`].
    pub wind_heading_deadband_rad: f32,
    /// Thrust floor, sink guard, and tilt-boost ceiling; all off by default.
    pub thrust: ThrustLimits,
    /// Height, in meters, above the altitude primed on the ground past which the vehicle is
    /// airborne and the wind estimate updates: on the ground the air's push is lost in contact
    /// forces and would read as calm. Higher: the estimate starts later in the climb. Must be
    /// non-negative and finite. Defaults to [`DEFAULT_AIRBORNE_HEIGHT_M`].
    pub airborne_height_m: f32,
    /// Commanded speed, in m/s, under which a hold's corrections stay, left to the lateral loop
    /// by the drag feedforward: the feedforward models the drag of the commanded velocity past
    /// it. Fed forward, those corrections stiffen the hold. Higher: more of a leg's drag left
    /// to the loop's I term, which carries it past the waypoint when the vehicle stops. Must be
    /// non-negative and finite. Defaults to [`DEFAULT_FEEDFORWARD_HOLD_BAND_MPS`].
    pub feedforward_hold_band_mps: f32,
    /// The wind estimator's drag model and noises; off by default (no drag coefficients).
    pub wind: WindConfig,
    /// The pushes that tell the ground on a land. A copter's: a VTOL's hover side makes none.
    pub land_push: LandPushConfig,
}

/// Bounds on [`CopterGuidance`]'s thrust while flying, for an airframe whose control comes
/// from the propwash (a tailsitter). The defaults bound nothing.
///
/// # Examples
///
/// ```
/// use lapwing::guidance::copter::{CopterGuidanceConfig, ThrustLimits};
///
/// let config = CopterGuidanceConfig {
///     thrust: ThrustLimits { min_thrust: 0.65, sink_limit_mps: 1.0, sink_gain: 0.15, max_boost_thrust: 0.9 },
///     ..Default::default()
/// };
/// assert!(config.validate().is_ok());
/// ```
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ThrustLimits {
    /// Least linear thrust while flying, in `[0, 1)`; `0` (the default) is none. It keeps air
    /// over a tailsitter's control surfaces, whose authority comes from the propwash: at low
    /// throttle the elevons can't hold the nose up. ArduPilot's tailsitters floor the motors
    /// the same way (`Q_TAILSIT_MIN_VO`, `ArduPlane/tailsitter.cpp`, applied by
    /// `AP_MotorsTailsitter` only once spooled up). Every setpoint's thrust is raised to it,
    /// after the tilt boost (so even inverted), except a piloted throttle at or below
    /// [`idle_throttle`](CopterGuidanceConfig::idle_throttle), which passes through. Waypoint and land flight always get it. Set it
    /// below the altitude loop's `hover_thrust`, or waypoint flight can't descend and a land
    /// never touches down. While it holds the altitude loop's thrust up, a waypoint or land
    /// descent doesn't speed up, so a floor near hover slows the descent rather than letting
    /// it sink past [`max_descent_mps`](CopterGuidanceConfig::max_descent_mps). At or above
    /// [`low_thrust_share`](LandPushConfig::low_thrust_share) of hover thrust a copter's land makes
    /// no pushes, and its touchdown is told by the climb rate alone.
    pub min_thrust: f32,
    /// Sink rate, in m/s, beyond which piloted flight (attitude, rate, or absolute attitude,
    /// above [`idle_throttle`](CopterGuidanceConfig::idle_throttle)) gets more thrust: [`sink_gain`](Self::sink_gain) per m/s of
    /// sink past it, on top of the stick (and floor). Direct throttle can't hold a descent
    /// rate, and a tailsitter sinking a few m/s has air flowing up against its propwash, which
    /// takes the elevons' authority and drops the nose. Waypoint and land flight limit
    /// their own descents ([`CopterGuidanceConfig::max_descent_mps`]). Must be non-negative
    /// and finite; `0` (the default) disables it.
    pub sink_limit_mps: f32,
    /// Thrust added per m/s of sink past [`sink_limit_mps`](Self::sink_limit_mps), in s/m.
    /// Must be non-negative and finite. Defaults to 0.
    pub sink_gain: f32,
    /// Most thrust the attitude-mode tilt boost may raise the stick to, in `(0, 1]`. A stick
    /// above it passes through; the boost doesn't push past it, so a tilted vehicle keeps
    /// motor headroom for the moments (a tailsitter rolling on differential thrust).
    /// Defaults to 1 (no ceiling).
    pub max_boost_thrust: f32,
}

impl Default for ThrustLimits {
    /// No floor, no sink guard, and no boost ceiling.
    fn default() -> Self {
        ThrustLimits {
            min_thrust: 0.0,
            sink_limit_mps: 0.0,
            sink_gain: 0.0,
            max_boost_thrust: 1.0,
        }
    }
}

impl ThrustLimits {
    /// Checks that `min_thrust` is in `[0, 1)`, that `sink_limit_mps` and `sink_gain` are
    /// non-negative and finite, and that `max_boost_thrust` is in `(0, 1]`.
    pub fn validate(&self) -> Result<(), InvalidConfig> {
        check(
            "min_thrust",
            (0.0..1.0).contains(&self.min_thrust),
            "in [0, 1)",
        )?;
        check_limit("sink_limit_mps", self.sink_limit_mps)?;
        check_limit("sink_gain", self.sink_gain)?;
        check_unit_interval("max_boost_thrust", self.max_boost_thrust)
    }
}

impl Default for CopterGuidanceConfig {
    /// The controller defaults (flight-checked on RealFlight's QuadCopterX), a 50 Hz lateral loop,
    /// a 27° waypoint tilt cap, 45° at full stick, a 3 m/s descent and climb limit, a climb under
    /// way when a descent starts shed at 2.5 m/s², a 0.7 m/s land, waypoint legs over 3 m turned to
    /// face along them at 60°/s, a waypoint's heading turned to at 60°/s, the heading yielded after
    /// 1 s stuck over 30° off yawing toward it under 0.1 rad/s, full yaw stick at 1 rad/s, an idle
    /// throttle of 0.05, a 1 m altitude leash, the [`AltitudeHoldConfig`] and [`GroundConfig`]
    /// defaults, no wind heading (80° off the wind when on), the wind estimated from 1 m up, a 0.3
    /// m/s feedforward hold band, no thrust floor or sink guard, and no boost ceiling.
    fn default() -> Self {
        CopterGuidanceConfig {
            altitude: AltitudeControllerConfig::default(),
            lateral: LateralControllerConfig::default(),
            navigation_period_s: DEFAULT_NAVIGATION_PERIOD_S,
            tilt_ramp_share: DEFAULT_TILT_RAMP_SHARE,
            max_tilt_rad: DEFAULT_MAX_TILT_RAD,
            max_stick_angles_rad: Vec2::new(
                DEFAULT_MAX_STICK_ANGLE_RAD,
                DEFAULT_MAX_STICK_ANGLE_RAD,
            ),
            stick_yaw_rate_radps: DEFAULT_STICK_YAW_RATE_RADPS,
            idle_throttle: DEFAULT_IDLE_THROTTLE,
            max_descent_mps: DEFAULT_MAX_DESCENT_MPS,
            max_climb_mps: DEFAULT_MAX_WAYPOINT_CLIMB_MPS,
            descent_accel_mps2: DEFAULT_DESCENT_ACCEL_MPS2,
            land_speed_mps: DEFAULT_LAND_SPEED_MPS,
            climb_decel_mps2: DEFAULT_CLIMB_DECEL_MPS2,
            altitude_leash_m: DEFAULT_ALTITUDE_LEASH_M,
            altitude_hold: AltitudeHoldConfig::default(),
            ground: GroundConfig::default(),
            descend: DescendConfig::default(),
            waypoint_yaw_radps: DEFAULT_WAYPOINT_YAW_RADPS,
            waypoint_yaw_accel_radps2: DEFAULT_WAYPOINT_YAW_ACCEL_RADPS2,
            heading_rate_radps: DEFAULT_HEADING_RATE_RADPS,
            waypoint_yaw_min_leg_m: DEFAULT_WAYPOINT_YAW_MIN_LEG_M,
            heading_yield_rad: DEFAULT_HEADING_YIELD_RAD,
            heading_yield_rate_radps: DEFAULT_HEADING_YIELD_RATE_RADPS,
            heading_yield_s: DEFAULT_HEADING_YIELD_S,
            wind_heading_min_mps: 0.0,
            wind_heading_from_wind_rad: DEFAULT_WIND_HEADING_FROM_WIND_RAD,
            wind_heading_max_sd_rad: DEFAULT_WIND_HEADING_MAX_SD_RAD,
            wind_heading_deadband_rad: DEFAULT_WIND_HEADING_DEADBAND_RAD,
            thrust: ThrustLimits::default(),
            airborne_height_m: DEFAULT_AIRBORNE_HEIGHT_M,
            feedforward_hold_band_mps: DEFAULT_FEEDFORWARD_HOLD_BAND_MPS,
            wind: WindConfig::default(),
            land_push: LandPushConfig::default(),
        }
    }
}

impl CopterGuidanceConfig {
    /// Checks both loop configs ([`AltitudeControllerConfig::validate`],
    /// [`LateralControllerConfig::validate`]; errors carry the loop as their `section`), the thrust
    /// limits ([`ThrustLimits::validate`], section `thrust`), the climb stick
    /// ([`AltitudeHoldConfig::validate`], section `altitude_hold`), the ground reading
    /// ([`GroundConfig::validate`], section `ground`), that `navigation_period_s`,
    /// `max_stick_angles_rad`, and `stick_yaw_rate_radps` are non-negative and finite, that
    /// `idle_throttle` is in `[0, 1)`, that `tilt_ramp_share` is in `[0, 1]`, that
    /// `max_tilt_rad` is in `(0, π/2)`, that
    /// `max_descent_mps`, `max_climb_mps`, `descent_accel_mps2`, `climb_decel_mps2`,
    /// `altitude_leash_m`, and `heading_rate_radps` are positive and finite, that `land_speed_mps`
    /// is finite and above [`DESCENDING_MPS`], that `wind_heading_from_wind_rad` is in `[0, π]`,
    /// and that `waypoint_yaw_radps`, `waypoint_yaw_accel_radps2`, `waypoint_yaw_min_leg_m`,
    /// `heading_yield_rad`,
    /// `heading_yield_rate_radps`, `heading_yield_s`, `wind_heading_min_mps`,
    /// `wind_heading_max_sd_rad`, `wind_heading_deadband_rad`, `airborne_height_m`, and
    /// `feedforward_hold_band_mps` are non-negative and finite.
    ///
    /// # Examples
    ///
    /// ```
    /// use lapwing::guidance::copter::CopterGuidanceConfig;
    ///
    /// let mut config = CopterGuidanceConfig::default();
    /// assert!(config.validate().is_ok());
    /// config.altitude.hover_thrust = 1.5;
    /// assert_eq!(config.validate().unwrap_err().to_string(), "altitude.hover_thrust must be in (0, 1]");
    /// ```
    pub fn validate(&self) -> Result<(), InvalidConfig> {
        self.altitude
            .validate()
            .map_err(|e| e.in_section(Section::Altitude))?;
        self.lateral
            .validate()
            .map_err(|e| e.in_section(Section::Lateral))?;
        check_limit("navigation_period_s", self.navigation_period_s)?;
        check(
            "tilt_ramp_share",
            (0.0..=1.0).contains(&self.tilt_ramp_share),
            "in [0, 1]",
        )?;
        check_limit("max_stick_angles_rad.x", self.max_stick_angles_rad.x)?;
        check_limit("max_stick_angles_rad.y", self.max_stick_angles_rad.y)?;
        check_limit("stick_yaw_rate_radps", self.stick_yaw_rate_radps)?;
        check(
            "idle_throttle",
            (0.0..1.0).contains(&self.idle_throttle),
            "in [0, 1)",
        )?;
        check_tilt("max_tilt_rad", self.max_tilt_rad)?;
        check_positive("max_descent_mps", self.max_descent_mps)?;
        check_positive("max_climb_mps", self.max_climb_mps)?;
        check_positive("descent_accel_mps2", self.descent_accel_mps2)?;
        check_positive("climb_decel_mps2", self.climb_decel_mps2)?;
        check_positive("altitude_leash_m", self.altitude_leash_m)?;
        self.altitude_hold
            .validate()
            .map_err(|e| e.in_section(Section::AltitudeHold))?;
        self.ground
            .validate()
            .map_err(|e| e.in_section(Section::Ground))?;
        self.descend
            .validate()
            .map_err(|e| e.in_section(Section::Descend))?;
        check(
            "land_speed_mps",
            self.land_speed_mps > DESCENDING_MPS && self.land_speed_mps.is_finite(),
            "above the touchdown detector's DESCENDING_MPS and finite",
        )?;
        check_limit("waypoint_yaw_radps", self.waypoint_yaw_radps)?;
        check_limit("waypoint_yaw_accel_radps2", self.waypoint_yaw_accel_radps2)?;
        check_positive("heading_rate_radps", self.heading_rate_radps)?;
        check_limit("waypoint_yaw_min_leg_m", self.waypoint_yaw_min_leg_m)?;
        check_limit("heading_yield_rad", self.heading_yield_rad)?;
        check_limit("heading_yield_rate_radps", self.heading_yield_rate_radps)?;
        check_limit("heading_yield_s", self.heading_yield_s)?;
        check_limit("wind_heading_min_mps", self.wind_heading_min_mps)?;
        check(
            "wind_heading_from_wind_rad",
            (0.0..=PI).contains(&self.wind_heading_from_wind_rad),
            "in [0, π]",
        )?;
        check_limit("wind_heading_max_sd_rad", self.wind_heading_max_sd_rad)?;
        check_limit("wind_heading_deadband_rad", self.wind_heading_deadband_rad)?;
        check_limit("airborne_height_m", self.airborne_height_m)?;
        check_limit("feedforward_hold_band_mps", self.feedforward_hold_band_mps)?;
        self.thrust
            .validate()
            .map_err(|e| e.in_section(Section::Thrust))?;
        self.wind
            .validate()
            .map_err(|e| e.in_section(Section::Wind))?;
        self.land_push
            .validate()
            .map_err(|e| e.in_section(Section::LandPush))
    }
}

/// Copter guidance: altitude and lateral position loops for waypoints, heading along the leg,
/// and heading hold for piloted attitude flight.
///
/// # Examples
///
/// ```
/// use lapwing::guidance::copter::{CopterGuidance, CopterGuidanceConfig};
/// use lapwing::{
///     AttitudeCommand, ControlInput, FlightRegime, Guidance, Setpoint, VehicleState,
/// };
///
/// let mut guidance = CopterGuidance::new(CopterGuidanceConfig::default());
/// let state = VehicleState { heading_rad: 1.0, ..Default::default() };
/// guidance.prime(&state);
///
/// let input = ControlInput::Attitude(AttitudeCommand { throttle: 0.5, ..Default::default() });
/// let Setpoint::Attitude(setpoint) = guidance.guide(0.004, FlightRegime::Copter, &input, &state) else {
///     unreachable!("attitude commands yield attitude setpoints");
/// };
/// assert!((setpoint.heading_rad - 1.0).abs() < 1e-6); // holds the primed heading
/// assert_eq!(setpoint.thrust, 0.5);
/// ```
pub struct CopterGuidance {
    /// Loop configs and limits, passed into the controllers every tick.
    config: CopterGuidanceConfig,

    altitude: AltitudeController,
    lateral: LateralController,
    /// Where the altitude loop is steered, in meters: the waypoint's altitude, or on the way to it,
    /// slewed at the descent or climb limit and leashed `altitude_leash_m` below or above the
    /// vehicle; in altitude-hold flight, moved at the climb stick's rate and leashed above or below
    /// it. `None` until waypoint, land, or altitude-hold flight latches it from the vehicle's
    /// altitude; carried over among the three.
    altitude_target_m: Option<f32>,
    /// How fast the altitude target last descended, in m/s, negative while it climbs (0 when
    /// level). Latched from the vehicle's climb. Waypoint and land flight raise it toward the
    /// descent rate: at `climb_decel_mps2` while negative, at `descent_accel_mps2` from 0;
    /// waypoint flight toward a waypoint above lowers it toward minus the climb rate, at
    /// `descent_accel_mps2`, shedding a climb past `max_climb_mps` at `climb_decel_mps2`.
    /// Altitude-hold flight slews it toward the climb stick's rate, sign flipped, at
    /// [`AltitudeHoldConfig::accel_mps2`] either way.
    descent_speed_mps: f32,
    /// Whether the last tick's altitude loop asked for less than
    /// [`min_thrust`](ThrustLimits::min_thrust), so the floor held the vehicle up: a waypoint
    /// or land descent doesn't speed up meanwhile ([`ramped_descent_mps`](Self::ramped_descent_mps)).
    thrust_floored: bool,

    /// Heading-hold target for attitude, absolute-attitude, waypoint, and land commands.
    heading: f32,
    /// Turns the heading-hold target along the waypoint leg, or yields it.
    leg_heading: LegHeading,

    /// Paces the lateral loop.
    lateral_rate: RateDivider,
    /// The lateral loop's last roll/pitch in radians, ramped toward between its runs.
    tilt_rad: Vec2,
    /// Moves the flown tilt toward `tilt_rad` between the lateral loop's runs.
    tilt_ramp: TiltRamp,
    /// The held tilt was capped at `max_tilt_rad` when the lateral loop last ran.
    tilt_capped: bool,
    /// The lateral loop's last acceleration request in m/s², before the tilt cap. While
    /// `tilt_capped`, the loop's integral is held against it on the next run.
    requested_accel_mps2: Vec2,

    /// What the last `guide` call clipped.
    saturation: Saturation,

    /// Estimates the wind while airborne and not paused.
    wind: HoverWind,
    /// Altitude-hold flight's height lock.
    hold: HoldState,
    /// Whether the vehicle is on the ground, and whether the last setpoint idled.
    ground: GroundState,
    /// The descend under way, if any.
    descend: DescendState,
    /// Tells the ground on a land by pushing; `None` for a VTOL's hover side, whose wing can hold it
    /// against a push.
    land_push: Option<LandPush>,
}

impl CopterGuidance {
    /// Creates a new [CopterGuidance] with the specified configuration.
    ///
    /// # Panics
    ///
    /// If `config` is invalid ([`CopterGuidanceConfig::validate`]).
    pub fn new(config: CopterGuidanceConfig) -> Self {
        if let Err(error) = config.validate() {
            panic!("invalid CopterGuidanceConfig: {error}");
        }
        CopterGuidance {
            config,
            altitude: AltitudeController::default(),
            lateral: LateralController::default(),
            altitude_target_m: None,
            descent_speed_mps: 0.0,
            thrust_floored: false,

            heading: 0.0,
            leg_heading: LegHeading::default(),

            lateral_rate: RateDivider::default(),
            tilt_rad: Vec2::zeros(),
            tilt_ramp: TiltRamp::default(),
            tilt_capped: false,
            requested_accel_mps2: Vec2::zeros(),
            saturation: Saturation::default(),
            wind: HoverWind::default(),
            hold: HoldState::default(),
            ground: GroundState::default(),
            descend: DescendState::default(),
            land_push: Some(LandPush::default()),
        }
    }

    /// [`new`](Self::new) for the hover side of a VTOL, which doesn't push on a land: its guidance
    /// tells the ground its own way, or not at all.
    pub(crate) fn for_vtol(config: CopterGuidanceConfig) -> Self {
        CopterGuidance {
            land_push: None,
            ..Self::new(config)
        }
    }

    /// Marks a VTOL's guidance as flying outside hover (a transition, or pusher thrust along
    /// the body), or back in it. Outside hover the wind estimate's updates pause, keeping the
    /// estimate, since the drag model doesn't hold; and nothing reads as a touchdown, since the
    /// wing can hold the vehicle up against a target below it as the ground does. In hover the
    /// wing can too, in a wind: `wing_may_carry`
    /// ([`Guidance::wing_may_carry`]) alone keeps a touchdown from reading, and leaves the wind
    /// estimate running.
    pub(crate) fn set_outside_hover(&mut self, outside: bool, wing_may_carry: bool) {
        self.wind.set_paused(outside);
        self.ground.block_touchdown(outside || wing_may_carry);
    }

    /// Restarts a VTOL's hover guidance as its wing hands the vehicle over in flight: the loops
    /// start from `state`, as [`prime`](Guidance::prime) starts them, but the vehicle is in the
    /// air, whatever its height, so nothing reads it landed until a touchdown does. The wind and
    /// the known ground stay. Primed instead, near or below the height it took off at, it read
    /// landed and idled the lift rotors while the wing held it level, for up to 40 s on the sim
    /// (#1067).
    pub(crate) fn take_over_in_flight(&mut self, state: &VehicleState) {
        self.restart(state);
        self.ground.take_over_in_flight();
    }

    /// Whether `state` is within [`airborne_height_m`](CopterGuidanceConfig::airborne_height_m)
    /// of the ground the vehicle last stood on, above or below. An unknown height or ground isn't.
    pub(crate) fn near_known_ground(&self, state: &VehicleState) -> bool {
        self.ground
            .off_known_ground_m(state.position_m.z)
            .is_some_and(|off_m| off_m.abs() <= self.config.airborne_height_m)
    }

    /// Clears the lateral loop and what it asked for: its next run is due at once, and starts
    /// from what the vehicle flies then.
    pub(super) fn reset_lateral(&mut self) {
        self.lateral = LateralController::default();
        self.requested_accel_mps2 = Vec2::zeros();
        self.lateral_rate.reset();
        self.tilt_ramp.reset();
    }

    /// Clears the loops and what they hold, and latches the current heading as the yaw-hold
    /// target. The wind and the ground reading are the caller's.
    fn restart(&mut self, state: &VehicleState) {
        self.altitude = AltitudeController::default();
        self.reset_lateral();
        self.altitude_target_m = None;
        self.descent_speed_mps = 0.0;
        self.thrust_floored = false;
        self.heading = state.heading_rad;
        self.leg_heading.reset();
        self.tilt_rad = Vec2::zeros();
        self.tilt_capped = false;
        self.saturation = Saturation::default();
        self.hold = HoldState::default();
    }
}

impl Configurable for CopterGuidance {
    type Config = CopterGuidanceConfig;

    fn config(&self) -> &CopterGuidanceConfig {
        &self.config
    }

    /// Validates with [`CopterGuidanceConfig::validate`]. The heading-hold target and the
    /// lateral loop's timing are kept; a new `navigation_period_s` applies from the next tick,
    /// and the held waypoint tilt is re-capped to a lowered `max_tilt_rad` at once.
    fn set_config(&mut self, config: CopterGuidanceConfig) -> Result<(), InvalidConfig> {
        config.validate()?;
        let old = &self.config;
        self.altitude
            .rescale_integral(&old.altitude, &config.altitude);
        self.lateral.rescale_integral(&old.lateral, &config.lateral);
        self.config = config;
        if self.tilt_rad.norm() > config.max_tilt_rad {
            self.tilt_capped = true;
        }
        self.tilt_rad = cap_magnitude(self.tilt_rad, config.max_tilt_rad);
        Ok(())
    }
}

impl Guidance for CopterGuidance {
    fn guide(
        &mut self,
        dt: f32,
        _regime: FlightRegime,
        input: &ControlInput,
        estimated_state: &VehicleState,
    ) -> Setpoint {
        assert_dt(dt);
        self.saturation = Saturation::default();
        self.wind.update(
            dt,
            &self.config.wind,
            self.config.airborne_height_m,
            estimated_state,
        );

        if matches!(input, ControlInput::Descend(_)) {
            // Before the altitude loop resets below: the descend starts from its hover.
            self.start_descend();
        } else {
            self.descend.reset();
        }
        let navigating = matches!(input, ControlInput::Waypoint(_) | ControlInput::Land(_));
        let holding_altitude = matches!(input, ControlInput::AltitudeHold(_));
        if !navigating {
            // The lateral loop is idle: clear it so re-entering waypoint mode starts fresh,
            // runs the lateral loop at once instead of holding a stale tilt, and carries no
            // integral from an earlier leg.
            self.reset_lateral();
            self.leg_heading.reset();
            // Only waypoint and land flight rest: the next one counts its own.
            self.ground.forget_rest();
        }
        if !navigating && !holding_altitude {
            // The altitude loop is idle too: the next waypoint, land, or altitude hold starts
            // its altitude target from the vehicle. Between those three it carries over, so
            // switching among them doesn't step the target, nor does the ground reading.
            self.altitude = AltitudeController::default();
            self.altitude_target_m = None;
            self.descent_speed_mps = 0.0;
            self.thrust_floored = false;
            self.ground.reset();
        }
        if !holding_altitude {
            self.hold.reset();
        }

        let mut setpoint = match input {
            ControlInput::Attitude(attitude_command) => {
                Setpoint::Attitude(self.attitude_setpoint(dt, attitude_command, estimated_state))
            }
            ControlInput::AltitudeHold(command) => {
                Setpoint::Attitude(self.altitude_hold(dt, command, estimated_state))
            }
            ControlInput::Rate(rate_command) => {
                self.follow_heading(estimated_state);
                let mut setpoint: RateSetpoint = rate_command.into();
                (setpoint.thrust, setpoint.idle) = self.hold_piloted(
                    rate_command.throttle,
                    setpoint.thrust,
                    estimated_state.velocity_mps.z,
                );
                Setpoint::Rate(setpoint)
            }
            ControlInput::Waypoint(waypoint_command) => {
                Setpoint::Attitude(self.navigate(dt, waypoint_command, estimated_state))
            }
            ControlInput::AbsoluteAttitude(command) => {
                Setpoint::Attitude(self.absolute_attitude_setpoint(command, estimated_state))
            }
            ControlInput::Land(command) => {
                Setpoint::Attitude(self.land(dt, command, estimated_state))
            }
            ControlInput::AbsoluteRate(command) => {
                Setpoint::BodyRate(self.absolute_rate_setpoint(command, estimated_state))
            }
            ControlInput::Descend(command) => {
                Setpoint::Attitude(self.descend(dt, command, estimated_state))
            }
        };
        if setpoint.idle() {
            // On the ground the vehicle can't turn to a heading target, and the heading loop
            // would push a yaw moment against the ground until liftoff swung it there (#443).
            // The target follows the vehicle instead, as ArduPilot resets its yaw target at
            // ground idle (`reset_yaw_target_and_rate` in `ModeStabilize::run`) and PX4 gives
            // no yaw setpoint landed (`MulticopterPositionControl`).
            self.follow_heading(estimated_state);
            if let Setpoint::Attitude(attitude) = &mut setpoint {
                attitude.heading_rad = self.heading;
            }
        }
        self.ground.note_idle(setpoint.idle());
        let Some(land_push) = &mut self.land_push else {
            return setpoint;
        };
        // Last, so a push adds to the thrust the land flies. It spins up motors idled on the ground
        // too: the vehicle read landed may still not read at rest, and stay armed without the pushes.
        let hover_thrust = self.config.altitude.hover_thrust;
        // A floor this high never lets the thrust fall far enough to push, so the answer would be
        // no for good: such a land goes without, and its touchdown is told by the climb rate.
        let can_push =
            self.config.thrust.min_thrust < self.config.land_push.low_thrust_share * hover_thrust;
        land_push.update(
            dt,
            can_push && matches!(input, ControlInput::Land(_)),
            setpoint,
            &self.config.land_push,
            hover_thrust,
            estimated_state,
        )
    }

    /// Clears the altitude and lateral controller state, the altitude target and its descent,
    /// the leg, any held waypoint tilt, altitude-hold flight's height lock, and the ground
    /// reading (the vehicle starts on the ground), and latches the
    /// current heading as the yaw-hold target. It takes the vehicle to stand on the ground, at
    /// whatever height, so it latches the ground altitude and forgets the wind. Armed in the air
    /// instead, altitude-hold, waypoint, and land flight idle the motors until the sink shows it
    /// flies ([`GroundConfig::airborne_sink_mps`]): 0.10–0.14 s on the sim, for up to 1.4 m more
    /// height lost (#1067).
    fn prime(&mut self, state: &VehicleState) {
        self.restart(state);
        self.wind.prime(state);
        self.ground = self.ground.primed(state.position_m.z);
        self.land_push = self.land_push.map(|_| LandPush::default());
    }

    /// `tilt` when the waypoint tilt request was capped at
    /// [`max_tilt_rad`](CopterGuidanceConfig::max_tilt_rad) (held with the tilt between
    /// lateral-loop runs), and `thrust` when the altitude loop's thrust, attitude mode's
    /// boosted throttle, or an absolute attitude's thrust was clipped to `[0, 1]`, held at
    /// [`max_boost_thrust`](ThrustLimits::max_boost_thrust), raised to
    /// [`min_thrust`](ThrustLimits::min_thrust), or raised by the sink guard. A tilt
    /// beyond the stabilizer's limit in an absolute attitude is the stabilizer's to flag.
    fn saturation(&self) -> Saturation {
        self.saturation
    }

    /// The wind, estimated from the drag model in
    /// [`wind`](CopterGuidanceConfig::wind) on every tick more than
    /// [`airborne_height_m`](CopterGuidanceConfig::airborne_height_m)
    /// above the altitude primed on the ground, the vehicle's frame taken as the thrust frame
    /// (a tailsitter's hover view under [`View`](crate::View)), except while a VTOL's guidance
    /// flies outside hover; `None` before the first update, or without drag coefficients.
    fn wind(&self) -> Option<WindEstimate> {
        self.wind.estimate()
    }

    /// Whether the vehicle is on the ground, up to liftoff, as altitude-hold, waypoint, and
    /// land flight read it ([`GroundConfig`]); `None` in the other flights, which don't.
    fn landed(&self) -> Option<bool> {
        self.ground.landed()
    }

    /// Whether the pushes of a land say the vehicle stands on the ground ([`LandPushConfig`]);
    /// `None` in the other flights, on a VTOL's hover side, and with a
    /// [`min_thrust`](ThrustLimits::min_thrust) too high to push from.
    fn touched_down(&self) -> Option<bool> {
        self.land_push.as_ref()?.touched_down()
    }
}

impl CopterGuidance {
    /// Scales the roll/pitch sticks to radians, boosts throttle for the measured tilt, and
    /// slews the heading-hold target with the yaw stick.
    fn attitude_setpoint(
        &mut self,
        dt: f32,
        attitude_command: &AttitudeCommand,
        estimated_state: &VehicleState,
    ) -> AttitudeSetpoint {
        let tilt_rad = self.stick_attitude(
            dt,
            attitude_command.roll,
            attitude_command.pitch,
            attitude_command.yaw,
            estimated_state,
        );

        // Angle boost: hold the vertical thrust the stick asks for while tilted, as the
        // altitude loop does (at most 2× past 60°, none when inverted), up to
        // `max_boost_thrust`. Saturated to [0, 1]; NaN means none.
        let throttle = attitude_command.throttle;
        let boosted = self.boost(throttle, &estimated_state.attitude);
        let boosted = self.clip_thrust(boosted);
        let (thrust, idle) = self.hold_piloted(throttle, boosted, estimated_state.velocity_mps.z);

        AttitudeSetpoint {
            roll_rad: tilt_rad.x,
            pitch_rad: tilt_rad.y,
            heading_rad: self.heading,
            thrust,
            transition: false,
            idle,
        }
    }

    /// The roll and pitch, in radians, that the `roll` and `pitch` sticks ask for (scaled to
    /// [`max_stick_angles_rad`](CopterGuidanceConfig::max_stick_angles_rad)), slewing the
    /// heading-hold target with the `yaw` stick at up to
    /// [`stick_yaw_rate_radps`](CopterGuidanceConfig::stick_yaw_rate_radps). Sticks from input
    /// devices can be out of range or NaN: they saturate, NaN centered (see `crate::math`).
    fn stick_attitude(
        &mut self,
        dt: f32,
        roll: f32,
        pitch: f32,
        yaw: f32,
        estimated_state: &VehicleState,
    ) -> Vec2 {
        let yaw = saturate_unit(yaw);
        self.set_heading_target(
            self.heading + yaw * self.config.stick_yaw_rate_radps * dt,
            estimated_state,
        );
        let max_stick = self.config.max_stick_angles_rad;
        Vec2::new(
            saturate_unit(roll) * max_stick.x,
            saturate_unit(pitch) * max_stick.y,
        )
    }

    /// Rate flight: tracks the vehicle so attitude or waypoint flight holds the heading it has
    /// when rate flight ends, not the one it had when rate flight began.
    fn follow_heading(&mut self, estimated_state: &VehicleState) {
        if estimated_state.heading_rad.is_finite() {
            self.heading = wrap_angle(estimated_state.heading_rad);
        }
    }

    /// Flies absolute rates as given, with the thrust saturated (not boosted).
    fn absolute_rate_setpoint(
        &mut self,
        command: &AbsoluteRateCommand,
        estimated_state: &VehicleState,
    ) -> BodyRateSetpoint {
        self.follow_heading(estimated_state);
        let mut setpoint = BodyRateSetpoint::from(command);
        (setpoint.thrust, setpoint.idle) = self.hold_absolute(command.thrust, estimated_state);
        setpoint
    }

    /// Flies an absolute attitude: the heading becomes the heading-hold target, so stick
    /// flight afterward keeps it.
    fn absolute_attitude_setpoint(
        &mut self,
        command: &AbsoluteAttitudeCommand,
        estimated_state: &VehicleState,
    ) -> AttitudeSetpoint {
        // A non-finite heading holds the current target.
        let target_rad = if command.heading_rad.is_finite() {
            command.heading_rad
        } else {
            self.heading
        };
        self.set_heading_target(target_rad, estimated_state);
        let (thrust, idle) = self.hold_absolute(command.thrust, estimated_state);
        AttitudeSetpoint {
            roll_rad: command.roll_rad,
            pitch_rad: command.pitch_rad,
            heading_rad: self.heading,
            thrust,
            transition: false,
            idle,
        }
    }

    /// Sets the heading-hold target to `target_rad`, wrapped.
    fn set_heading_target(&mut self, target_rad: f32, estimated_state: &VehicleState) {
        // Wrapped so sustained yaw input can't grow the target without bound; the yaw
        // controller works on the wrapped error either way.
        let target = wrap_angle(target_rad);
        if target.is_finite() {
            self.heading = target;
        } else if estimated_state.heading_rad.is_finite() {
            // A NaN target (e.g. primed from a NaN estimate) would otherwise disable heading
            // hold for good; re-latch from the current estimate once it's valid.
            self.heading = wrap_angle(estimated_state.heading_rad);
        }
    }

    /// Flies toward the waypoint, turning the heading-hold target to the waypoint's heading
    /// (`heading_rate_radps`), along the leg (`waypoint_yaw_radps`), or yielding it
    /// (`heading_yield_s`): the lateral loop gives roll/pitch (once per navigation period, held
    /// in between) and the altitude loop gives thrust (every tick), toward an altitude target
    /// that descends no faster than `max_descent_mps`, speeding up and braking at
    /// `descent_accel_mps2`, and no further than `altitude_leash_m` below the vehicle.
    fn navigate(
        &mut self,
        dt: f32,
        waypoint_command: &WaypointCommand,
        estimated_state: &VehicleState,
    ) -> AttitudeSetpoint {
        let toward_m = self.waypoint_target_m(dt, waypoint_command, estimated_state);
        let target = self.descend_toward(
            dt,
            toward_m,
            estimated_state.position_m.z,
            estimated_state.velocity_mps.z,
        );
        let wind = self.wind.estimate();
        let heading_rad = self.leg_heading.target_rad(
            dt,
            &self.config,
            self.heading,
            waypoint_command,
            wind.as_ref(),
            estimated_state,
        );
        self.set_heading_target(heading_rad, estimated_state);
        // `max` drops a NaN: a NaN waypoint leaves a NaN target too, which neither climbs nor
        // descends.
        let goal_m = target.altitude_m.max(toward_m);
        self.fly_to(dt, waypoint_command, target, goal_m, estimated_state)
    }

    /// Lands at the command's position: flies there as to a waypoint, heading held or turned to
    /// a wingtip into the wind (`wind_heading_min_mps`), level with a NaN position or
    /// position estimate (the lateral loop's input policy), with an altitude target
    /// that keeps descending at `land_speed_mps`, leashed `altitude_leash_m` below the vehicle.
    /// The descent starts and speeds up to it as a waypoint descent does
    /// ([`descent_start_m`](Self::descent_start_m),
    /// [`ramped_descent_mps`](Self::ramped_descent_mps)): stepping to it cut the RealFlight
    /// eXplora's thrust from 0.89 to 0.76 in one tick (#476).
    fn land(
        &mut self,
        dt: f32,
        land_command: &LandCommand,
        estimated_state: &VehicleState,
    ) -> AttitudeSetpoint {
        self.ground.forget_touch();
        let altitude_m = estimated_state.position_m.z;
        let start_m = self.descent_start_m(altitude_m, estimated_state.velocity_mps.z);
        let speed_mps = self.ramped_descent_mps(dt, self.config.land_speed_mps);
        // With nothing latched, the NaN target holds hover.
        let target_m = start_m.map_or(f32::NAN, |start_m| {
            lowered(
                start_m,
                speed_mps * dt,
                altitude_m,
                self.config.altitude_leash_m,
            )
        });
        self.altitude_target_m = Some(target_m).filter(|t| t.is_finite());
        // With nothing latched nothing descends, so a waypoint descent next starts from rest.
        self.descent_speed_mps = if self.altitude_target_m.is_some() {
            speed_mps
        } else {
            0.0
        };
        let waypoint = WaypointCommand {
            position_m: land_command.position_m,
            ..Default::default()
        };
        let target = AltitudeTarget {
            altitude_m: target_m,
            velocity_mps: -speed_mps,
        };
        let wind = self.wind.estimate();
        let heading_rad = self.leg_heading.land_target_rad(
            dt,
            &self.config,
            self.heading,
            wind.as_ref(),
            estimated_state,
        );
        self.set_heading_target(heading_rad, estimated_state);
        self.fly_to(dt, &waypoint, target, target.altitude_m, estimated_state)
    }

    /// The altitude loop's target on the way to `waypoint_m`: the latched target moved toward the
    /// waypoint, with the new target's rate fed forward, or the waypoint itself once the target
    /// reaches it. Below the target it moves down by
    /// [`descent_rate_mps`](Self::descent_rate_mps) of its height above the waypoint, at most
    /// `max_descent_mps` (and leashed below the vehicle); above it, up by
    /// [`climb_toward`](Self::climb_toward)'s rate. The descent rate starts at the vehicle's
    /// climb ([`descent_start_m`](Self::descent_start_m)) and rises from the last tick's by at most
    /// [`ramped_descent_mps`](Self::ramped_descent_mps)'s step, so a descent starts without a
    /// thrust step: an instant 1.5 m/s cut the RealFlight eXplora's thrust from 0.85 to its
    /// 0.65 floor in 0.25 s and dropped its nose 10° (#417). It falls to 0 at the waypoint, so
    /// the target, its feedforward, and the thrust stay continuous where the waypoint takes
    /// over: arriving, and where the leash puts the target on the waypoint (#445).
    fn descend_toward(
        &mut self,
        dt: f32,
        waypoint_m: f32,
        altitude_m: f32,
        climb_mps: f32,
    ) -> AltitudeTarget {
        let max_mps = self.config.max_descent_mps;
        let level = AltitudeTarget {
            altitude_m: waypoint_m,
            velocity_mps: 0.0,
        };
        let Some(start_m) = self.descent_start_m(altitude_m, climb_mps) else {
            self.descent_speed_mps = 0.0;
            return level;
        };
        // `>` is false for NaN, and `is_finite` sends +inf here too: both take the descent
        // branch, which passes NaN and +inf through and descends toward -inf at the limit.
        let target = if waypoint_m > start_m && waypoint_m.is_finite() {
            self.climb_toward(dt, start_m, waypoint_m, altitude_m)
        } else {
            let rate_mps =
                self.ramped_descent_mps(dt, self.descent_rate_mps(start_m - waypoint_m, max_mps));
            let step_m = lowered(
                start_m,
                rate_mps * dt,
                altitude_m,
                self.config.altitude_leash_m,
            );
            // `<` is false for NaN and +inf: they pass through, and the altitude loop holds
            // hover on them; -inf descends at the limit.
            if waypoint_m < step_m {
                AltitudeTarget {
                    altitude_m: step_m,
                    velocity_mps: -self
                        .descent_rate_mps(step_m - waypoint_m, max_mps)
                        .min(rate_mps),
                }
            } else {
                level
            }
        };
        self.descent_speed_mps = -target.velocity_mps;
        self.altitude_target_m = Some(target.altitude_m).filter(|t| t.is_finite());
        target
    }

    /// The target on the way up from `start_m` to a waypoint at `waypoint_m` above it: raised by
    /// a climb rate that speeds up at `descent_accel_mps2` to `max_climb_mps`, as ArduPilot
    /// caps a waypoint climb at `WP_SPD_UP` and PX4 at `MPC_Z_V_AUTO_UP`, and slows onto the
    /// waypoint as [`descent_rate_mps`](Self::descent_rate_mps) does, leashed `altitude_leash_m`
    /// above the vehicle so a vehicle that can't keep up isn't pulled harder the longer it
    /// lags. A climb too fast to stop on the waypoint, as when the route switches to a lower
    /// one mid-brake, slows at `descent_accel_mps2` and carries the target past it, where
    /// [`descend_toward`](Self::descend_toward) brings it back; braking onto the new waypoint
    /// at once cut the sim QuadCopter X's thrust from 0.44 to 0.30 in one tick, and slowing at
    /// `climb_decel_mps2` (2.5 m/s²) put the sim Quail X4's least motor at 0.09 against 0.12
    /// (#958). Without
    /// the limit, a waypoint 40 m above climbed the sim QuadCopter X at 14 m/s and braking it
    /// drove a motor to 0.53 against its 0.60 hover (#958).
    fn climb_toward(
        &self,
        dt: f32,
        start_m: f32,
        waypoint_m: f32,
        altitude_m: f32,
    ) -> AltitudeTarget {
        let shed_mps = self.shed_climb_mps(dt);
        let rate_mps = self.ramped_climb_mps(dt, self.climb_braking_mps(waypoint_m - start_m));
        // `min` drops a NaN altitude: unleashed until the estimate returns.
        let step_m = (start_m + rate_mps * dt).min(altitude_m + self.config.altitude_leash_m);
        let velocity_mps = if waypoint_m > step_m {
            self.climb_braking_mps(waypoint_m - step_m)
                .max(shed_mps)
                .min(rate_mps)
        } else {
            rate_mps
        };
        AltitudeTarget {
            altitude_m: step_m,
            velocity_mps,
        }
    }

    /// The slowest braking may make the target's climb this tick, in m/s: the last tick's less
    /// `descent_accel_mps2 · dt` (negative once it is shed), the deceleration the braking curve
    /// stops on a waypoint with, so braking onto a nearer waypoint cuts thrust no faster.
    fn shed_climb_mps(&self, dt: f32) -> f32 {
        -self.descent_speed_mps - self.config.descent_accel_mps2 * dt
    }

    /// The fastest climb toward a waypoint `height_m` above the target that `descent_accel_mps2`
    /// can stop on it, in m/s ([`descent_rate_mps`](Self::descent_rate_mps)), uncapped: the
    /// climb limit is [`ramped_climb_mps`](Self::ramped_climb_mps)'s, which sheds a faster climb
    /// instead of cutting it.
    fn climb_braking_mps(&self, height_m: f32) -> f32 {
        self.descent_rate_mps(height_m, f32::INFINITY)
    }

    /// The target's climb this tick, in m/s: the last tick's plus `descent_accel_mps2 · dt`, at
    /// most `max_climb_mps`, a descent stopping at once (which only adds thrust). A latched
    /// climb past `max_climb_mps`, as a tailsitter handed over climbing, is shed at
    /// `climb_decel_mps2` instead of cut at once, which would cut thrust as #462's did. Either
    /// way at most `braking_mps`, or [`shed_climb_mps`](Self::shed_climb_mps) if that is faster.
    fn ramped_climb_mps(&self, dt: f32, braking_mps: f32) -> f32 {
        let config = &self.config;
        // `max` drops a descent: a climb starts from rest.
        let last_mps = (-self.descent_speed_mps).max(0.0);
        let ramped_mps = if last_mps > config.max_climb_mps {
            (last_mps - config.climb_decel_mps2 * dt).max(config.max_climb_mps)
        } else {
            (last_mps + config.descent_accel_mps2 * dt).min(config.max_climb_mps)
        };
        ramped_mps.min(braking_mps.max(self.shed_climb_mps(dt)))
    }

    /// Where a descent's target moves from: the latched altitude target, or with none latched
    /// the vehicle's `altitude_m`, the target's speed then started at the vehicle's
    /// `climb_mps` (up positive), so the target rises with the vehicle instead of holding below
    /// it; a sink, or an unknown climb, starts it at rest. `None` until there is a finite
    /// altitude to descend from; the altitude loop holds hover on a non-finite estimate
    /// meanwhile (input policy).
    fn descent_start_m(&mut self, altitude_m: f32, climb_mps: f32) -> Option<f32> {
        if self.altitude_target_m.is_some() {
            return self.altitude_target_m;
        }
        if !altitude_m.is_finite() {
            return None;
        }
        // `max` drops a NaN climb: the target starts at rest.
        self.descent_speed_mps = -climb_mps.max(0.0);
        Some(altitude_m)
    }

    /// `limit_mps`, or less while the target sheds a climb or speeds up to it: at most the
    /// last tick's speed plus `climb_decel_mps2 · dt` while climbing, `descent_accel_mps2 · dt`
    /// from level. A slower limit takes over at once, which only adds thrust.
    ///
    /// While the thrust floor holds the vehicle up ([`thrust_floored`](Self::thrust_floored)),
    /// the speed stays at the last tick's: the vehicle can't sink faster than the floor lets
    /// it, and a target speeding away from it would sit on the leash, whose downward pull the
    /// altitude loop then balances only by sinking past the target's speed. At a floor of 0.95
    /// of hover thrust the sim tailsitter sank 3.69 m/s against a 3 m/s limit (#814).
    /// ArduPilot's `AC_PosControl` likewise stops its target moving down while the motors'
    /// `limit.throttle_lower` is set.
    fn ramped_descent_mps(&self, dt: f32, limit_mps: f32) -> f32 {
        let accel_mps2 = if self.descent_speed_mps < 0.0 {
            self.config.climb_decel_mps2
        } else {
            self.config.descent_accel_mps2
        };
        let ramped_mps = limit_mps.min(self.descent_speed_mps + accel_mps2 * dt);
        if self.thrust_floored {
            ramped_mps.min(self.descent_speed_mps)
        } else {
            ramped_mps
        }
    }

    /// The descent rate toward a waypoint `height_m` below the target, in m/s: what
    /// `descent_accel_mps2` can stop on the waypoint, linear at the altitude loop's P near it
    /// ([`shaped_closing_speed`]), at most `max_mps`; 0 at or below it and for NaN.
    /// Near the waypoint the target closes the gap with time constant 1/P, so it eases onto
    /// the waypoint rather than reaching it in a step.
    fn descent_rate_mps(&self, height_m: f32, max_mps: f32) -> f32 {
        let config = &self.config;
        shaped_closing_speed(height_m, config.altitude.gains.p, config.descent_accel_mps2)
            .min(max_mps)
    }

    /// Flies toward the waypoint's position and the altitude `target`, holding the heading-hold
    /// target; `goal_m` is the highest altitude the flight is headed for (a climb's waypoint, above
    /// its slewed target), which reads whether a landed vehicle lifts off. A descending target that
    /// the vehicle doesn't follow reads a touchdown; a target stopped at a waypoint doesn't
    /// ([`waypoint_target_m`](Self::waypoint_target_m) answers a touch there). On the ground
    /// ([`update_ground`](Self::update_ground)), a goal within the ground margin above where the
    /// vehicle is or landed ([`liftoff_from_m`](Self::liftoff_from_m)) idles the motors, and one
    /// past it lifts the vehicle off. One that may be on the
    /// ground under a wing ([`rests_under_a_wing`](Self::rests_under_a_wing)) is asked to stay
    /// level, idle, while its altitude loop keeps flying the target.
    fn fly_to(
        &mut self,
        dt: f32,
        waypoint_command: &WaypointCommand,
        target: AltitudeTarget,
        goal_m: f32,
        estimated_state: &VehicleState,
    ) -> AttitudeSetpoint {
        self.set_heading_target(self.heading, estimated_state);
        let tilt_rad = self.tilt_toward(dt, waypoint_command, estimated_state);

        // A climb starts with the goal the ground margin above the vehicle (a quarter of the
        // leash): read from the goal, since a slewed climb's target starts on the vehicle and is
        // dropped each tick the vehicle idles. A landed vehicle under a waypoint within it idles on
        // the ground, where the target crossing the altitude estimate's noise would flip it between
        // idle and a spool-up. Once lifting off, any target above keeps the climb until the vehicle
        // rises the margin and reads airborne, so it doesn't idle short of a waypoint just past the
        // margin and fall back (verifier's probe: a 0.28 m waypoint flipped 59 times). Only a
        // descending target reads a touchdown: a level one below the vehicle is an overshoot it
        // sinks back from, slower than `stopped_mps` when something else holds it up (a
        // tailsitter's wing in wind on its belly). `>` and `<` are false for NaN: an unknown target
        // or altitude neither takes off nor touches down.
        let margin_m = if self.ground.lifting_off() {
            0.0
        } else {
            self.ground_margin_m()
        };
        let climb = if goal_m > self.liftoff_from_m(estimated_state.position_m.z) + margin_m {
            Climb::Up
        } else if target.velocity_mps < 0.0 {
            Climb::Down
        } else {
            Climb::Hold
        };
        let ground = self.update_ground(dt, climb, estimated_state);
        let thrust = if ground == Ground::Idle {
            0.0
        } else {
            self.altitude_thrust(dt, target, estimated_state)
        };
        let resting = self.rests_under_a_wing(dt, climb, ground, thrust, estimated_state);
        let tilt_rad = if resting {
            self.reset_lateral();
            Vec2::zeros()
        } else {
            tilt_rad
        };
        self.saturation.tilt = self.tilt_capped && !resting;

        AttitudeSetpoint {
            roll_rad: tilt_rad.x,
            pitch_rad: tilt_rad.y,
            heading_rad: self.heading,
            thrust,
            transition: false,
            idle: ground.idle() || resting,
        }
    }

    /// The altitude loop's thrust toward `target`, raised to
    /// [`min_thrust`](ThrustLimits::min_thrust), flagging `thrust` when the loop clipped or
    /// the floor raised it, and noting the floor's raise for the next tick's descent
    /// ([`thrust_floored`](Self::thrust_floored)).
    fn altitude_thrust(
        &mut self,
        dt: f32,
        target: AltitudeTarget,
        estimated_state: &VehicleState,
    ) -> f32 {
        let linear_thrust = self.altitude.control(
            &self.config.altitude,
            dt,
            target,
            AltitudeEstimate {
                altitude_m: estimated_state.position_m.z,
                velocity_mps: estimated_state.velocity_mps.z,
                attitude: estimated_state.attitude,
            },
        );
        // The altitude loop clamps its thrust to [0, 1]; landing on a bound means it clipped.
        self.saturation.thrust = linear_thrust <= 0.0 || linear_thrust >= 1.0;
        // `<` is false for NaN, and never true with no floor: then nothing changes.
        self.thrust_floored = linear_thrust < self.config.thrust.min_thrust;
        self.floor_thrust(linear_thrust)
    }

    /// Saturates a thrust request to `[0, 1]` (NaN means none), flagging `thrust` when it
    /// was outside.
    fn clip_thrust(&mut self, thrust: f32) -> f32 {
        // `|=`: the boost may have flagged it already this tick.
        self.saturation.thrust |= !(0.0..=1.0).contains(&thrust) && !thrust.is_nan();
        saturate_throttle(thrust)
    }

    /// The stick `throttle` boosted for the measured tilt, held at or below
    /// `max_boost_thrust` unless the stick itself is above it; flags `thrust` when held.
    fn boost(&mut self, throttle: f32, attitude: &UnitQuaternion<f32>) -> f32 {
        let boosted = throttle * tilt_boost(attitude);
        // `max` ignores a NaN throttle, and `>` is false for a NaN boost: NaN passes through.
        let ceiling = self.config.thrust.max_boost_thrust.max(throttle);
        if boosted > ceiling {
            self.saturation.thrust = true;
            ceiling
        } else {
            boosted
        }
    }

    /// An absolute command's `thrust`, saturated to `[0, 1]` (not boosted), then held as a
    /// piloted throttle ([`hold_piloted`](Self::hold_piloted)), and whether it is idle.
    fn hold_absolute(&mut self, thrust: f32, estimated_state: &VehicleState) -> (f32, bool) {
        let clipped = self.clip_thrust(thrust);
        self.hold_piloted(thrust, clipped, estimated_state.velocity_mps.z)
    }

    /// The piloted `thrust` and whether the pilot's `throttle` is idle (at or below
    /// `idle_throttle`, or NaN): an idle throttle passes `thrust` through; any other is
    /// raised to `min_thrust`, then gets the sink guard for the vertical speed `climb_mps` (up
    /// positive).
    fn hold_piloted(&mut self, throttle: f32, thrust: f32, climb_mps: f32) -> (f32, bool) {
        if throttle > self.config.idle_throttle {
            let floored = self.floor_thrust(thrust);
            (self.guard_sink(floored, climb_mps), false)
        } else {
            (thrust, true)
        }
    }

    /// [`guard_sink`] with the configured limit and gain, flagging `thrust` when it acts.
    fn guard_sink(&mut self, thrust: f32, climb_mps: f32) -> f32 {
        let limits = &self.config.thrust;
        let Some(raised) = guard_sink(thrust, climb_mps, limits.sink_limit_mps, limits.sink_gain)
        else {
            return thrust;
        };
        self.saturation.thrust = true;
        raised
    }

    /// Raises `thrust` to `min_thrust`, flagging `thrust` when it does.
    fn floor_thrust(&mut self, thrust: f32) -> f32 {
        let min_thrust = self.config.thrust.min_thrust;
        if thrust < min_thrust {
            self.saturation.thrust = true;
            min_thrust
        } else {
            thrust
        }
    }

    /// Roll/pitch in radians toward the waypoint from the lateral loop, run when
    /// [`lateral_rate`](Self::lateral_rate) is due and ramped toward otherwise
    /// ([`tilt_ramp_share`](CopterGuidanceConfig::tilt_ramp_share)), capped at `max_tilt_rad`.
    fn tilt_toward(
        &mut self,
        dt: f32,
        waypoint_command: &WaypointCommand,
        estimated_state: &VehicleState,
    ) -> Vec2 {
        let ramp_s = self.config.tilt_ramp_share * self.config.navigation_period_s;
        let Some(step) = self.lateral_rate.due(dt, self.config.navigation_period_s) else {
            return self.ramped_tilt_rad(dt, ramp_s);
        };

        let target = LateralTarget {
            position_m: waypoint_command.position_m,
            velocity_mps: waypoint_command.velocity_mps.unwrap_or_else(Vec2::zeros),
            max_speed_mps: waypoint_command.cruise_speed_mps,
        };
        let estimate = LateralEstimate {
            position_m: estimated_state.position_m.xy(),
            velocity_mps: estimated_state.velocity_mps.xy(),
        };
        let heading_rad = estimated_state.heading_rad;
        if self.tilt_ramp.is_fresh() {
            // Entering waypoint flight, the tilt ramps, and the acceleration grows, from what
            // the vehicle flies, rather than stepping to the lateral loop's first run (#970).
            // Both or neither: a non-finite attitude or heading leaves both fresh, to start
            // from the next run's vehicle.
            let (roll_rad, pitch_rad, _) = euler_angles(&estimated_state.attitude);
            let flown_rad = Vec2::new(roll_rad, pitch_rad);
            let flown_mps2 = acceleration_for_tilt(flown_rad, heading_rad);
            if all_finite(&flown_mps2) {
                self.tilt_ramp.start_from(flown_rad);
                // Tilted past the cap (upset, upside down) the tilt reads as an acceleration
                // the loop could never ask for, up to g · tan(90°); from it, the braking jerk
                // limit would take seconds to come back (#973).
                let max_mps2 = GRAVITY * libm::tanf(self.config.max_tilt_rad);
                self.lateral.start_from(cap_magnitude(flown_mps2, max_mps2));
            }
        }

        // A non-finite target or estimate gets level for this tick only (input policy). The
        // loop doesn't run, so the neutral output isn't held for a period and the next tick
        // retries over the combined time.
        let error = target.position_m - estimate.position_m;
        if !(all_finite(&error)
            && all_finite(&target.velocity_mps)
            && all_finite(&estimate.velocity_mps)
            && heading_rad.is_finite())
        {
            self.tilt_capped = false;
            return Vec2::zeros();
        }

        let limit_mps2 = if self.tilt_capped {
            self.requested_accel_mps2
        } else {
            Vec2::zeros()
        };
        let accel_mps2 =
            self.lateral
                .control(&self.config.lateral, step, target, estimate, limit_mps2)
                + drag_feedforward_mps2(
                    &self.config.wind,
                    self.config.feedforward_hold_band_mps,
                    self.lateral.commanded_velocity_mps(),
                    heading_rad,
                );
        self.requested_accel_mps2 = accel_mps2;
        let requested = tilt_for_acceleration(accel_mps2, heading_rad);
        self.tilt_capped = requested.norm() > self.config.max_tilt_rad;
        self.tilt_rad = cap_magnitude(requested, self.config.max_tilt_rad);
        self.lateral_rate.ran();
        self.tilt_ramp.start(self.tilt_rad);
        self.ramped_tilt_rad(dt, ramp_s)
    }

    /// The tilt ramp's next roll/pitch in radians, `dt` on, capped at `max_tilt_rad` (lowered
    /// mid-ramp, it re-caps at once).
    fn ramped_tilt_rad(&mut self, dt: f32, ramp_s: f32) -> Vec2 {
        cap_magnitude(self.tilt_ramp.step(dt, ramp_s), self.config.max_tilt_rad)
    }
}

/// The horizontal acceleration in m/s² (north, east) that roll/pitch `tilt_rad` gives at
/// `heading_rad` at constant altitude: [`tilt_for_acceleration`]'s inverse, `g · tan` of the
/// tilt toward where it leans. Zero when level; NaN for a non-finite tilt or heading.
fn acceleration_for_tilt(tilt_rad: Vec2, heading_rad: f32) -> Vec2 {
    let tilt_norm_rad = tilt_rad.norm();
    if tilt_norm_rad == 0.0 {
        return Vec2::zeros();
    }
    let accel_norm_mps2 = GRAVITY * libm::tanf(tilt_norm_rad.min(FRAC_PI_2 - 1e-3));
    // (right, -ahead) back into (north, east) of the heading.
    let (ahead, right) = (-tilt_rad.y, tilt_rad.x);
    let (sin, cos) = (libm::sinf(heading_rad), libm::cosf(heading_rad));
    let north = ahead * cos - right * sin;
    let east = ahead * sin + right * cos;
    Vec2::new(north, east) * (accel_norm_mps2 / tilt_norm_rad)
}

/// Roll/pitch in radians, at `heading_rad`, that points thrust to give horizontal
/// acceleration `accel_mps2` (north, east) at constant altitude: a tilt of `atan(|a| / g)`
/// toward it. Ahead is nose down (negative pitch), to the right is right roll. The tilt is a
/// vector of that length, split between the axes, exact for single-axis requests and close for
/// diagonal ones at waypoint tilts. A non-finite acceleration or heading gives level.
fn tilt_for_acceleration(accel_mps2: Vec2, heading_rad: f32) -> Vec2 {
    let accel_norm = accel_mps2.norm();
    if !accel_norm.is_finite() || accel_norm == 0.0 || !heading_rad.is_finite() {
        return Vec2::zeros();
    }
    let tilt_rad = libm::atanf(accel_norm / GRAVITY);
    // Rotate (north, east) into (ahead, right) of the heading.
    let (sin, cos) = (libm::sinf(heading_rad), libm::cosf(heading_rad));
    let ahead = accel_mps2.x * cos + accel_mps2.y * sin;
    let right = -accel_mps2.x * sin + accel_mps2.y * cos;
    Vec2::new(right, -ahead) * (tilt_rad / accel_norm)
}

/// The acceleration, in m/s² (north, east), that holds off the drag `wind`'s model puts on a
/// leg's speed: the lateral loop's commanded velocity `commanded_mps` past `hold_band_mps`
/// (north, east), as if through still air, facing `heading_rad`. Fed forward, so the lateral
/// loop's I term trims only what the model misses: learned by the I instead, a leg's drag stays
/// wound up when the vehicle stops and carries it past the waypoint (#609). Zero without a drag
/// model, within the hold band, and for a non-finite command.
///
/// The wind estimate stays out of it, leaving a hold in wind to the lateral loop's I term. The
/// estimate is built from the vehicle's own measured acceleration, so leaning on it closes a
/// second loop around the attitude, at the estimator's gain and update period, which the
/// lateral loop's gains weren't designed with: on RealFlight's eXplora, whose elevons push it
/// along its belly as they pitch it, each estimator update stepped the hover's pitch target up
/// to 4.7° and held a 2.5 Hz pitch cycle (`docs/findings/explora-hover-pitch-cycle.md`).
fn drag_feedforward_mps2(
    wind: &WindConfig,
    hold_band_mps: f32,
    commanded_mps: Vec2,
    heading_rad: f32,
) -> Vec2 {
    let speed_mps = commanded_mps.norm();
    let past_band = speed_mps.is_finite() && speed_mps > hold_band_mps;
    if !past_band {
        return Vec2::zeros();
    }
    let air_mps = commanded_mps * ((speed_mps - hold_band_mps) / speed_mps);
    // (north, east) into (ahead, right) of the heading, the thrust frame's `x` and `y` level,
    // and the push back out.
    let (sin, cos) = (libm::sinf(heading_rad), libm::cosf(heading_rad));
    let air_body_mps = Vec2::new(
        air_mps.x * cos + air_mps.y * sin,
        -air_mps.x * sin + air_mps.y * cos,
    );
    let push_body_mps2 = -wind.drag_mps2(air_body_mps);
    Vec2::new(
        push_body_mps2.x * cos - push_body_mps2.y * sin,
        push_body_mps2.x * sin + push_body_mps2.y * cos,
    )
}

/// A descent target `start_m` lowered by `step_m`, but no further than `leash_m` below the
/// vehicle's `altitude_m`. `f32::max` ignores a NaN side: a NaN altitude keeps
/// lowering a latched target.
fn lowered(start_m: f32, step_m: f32, altitude_m: f32, leash_m: f32) -> f32 {
    (start_m - step_m).max(altitude_m - leash_m)
}
