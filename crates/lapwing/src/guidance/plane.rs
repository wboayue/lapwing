//! Fixed-wing guidance: [`PlaneGuidance`] turns pilot sticks and offboard commands into
//! [`Setpoint::Plane`] and [`Setpoint::PlaneRate`] for a
//! [`PlaneStabilizer`](crate::stabilizers::plane::PlaneStabilizer).
//!
//! | Control input | Setpoint |
//! |---|---|
//! | [`ControlInput::Attitude`] | [`Setpoint::Plane`]: roll stick × [`max_bank_rad`](PlaneGuidanceConfig::max_bank_rad), pitch stick × [`max_pitch_up_rad`](PlaneGuidanceConfig::max_pitch_up_rad) or [`max_pitch_down_rad`](PlaneGuidanceConfig::max_pitch_down_rad), throttle as thrust (ArduPlane's FBWA); turns coordinated, yaw stick unused |
//! | [`ControlInput::Rate`] | [`Setpoint::PlaneRate`]: sticks × [`max_rate_radps`](PlaneGuidanceConfig::max_rate_radps) (acro: rolls, loops), throttle as thrust |
//! | [`ControlInput::AbsoluteAttitude`] | [`Setpoint::Plane`]: roll, pitch, and thrust as given (heading unused) |
//! | [`ControlInput::AbsoluteRate`] | [`Setpoint::PlaneRate`]: rates and thrust as given |
//! | [`ControlInput::Waypoint`] | [`Setpoint::Plane`]: with a leg velocity, L1 along the line through the waypoint in its direction, turning onto the next leg early (below); without one (a route's final hold, an offboard point), or once past a waypoint with no next target, a clockwise loiter of [`loiter_radius_m`](PlaneGuidanceConfig::loiter_radius_m) around it; bank `atan(a/g)` capped at [`max_bank_rad`](PlaneGuidanceConfig::max_bank_rad). Pitch and thrust hold the waypoint's altitude and its `cruise_speed_mps` as airspeed by total energy control ([`TecsConfig`]: thrust for the total energy, pitch for its balance); without an airspeed or a speed target, pitch holds the altitude (a PI loop) and thrust is [`cruise_thrust`](PlaneGuidanceConfig::cruise_thrust) plus a climb's share |
//! | [`ControlInput::Land`], [`ControlInput::Descend`] | Neutral (level, zero thrust): a plane doesn't land here; a VTOL lands as a copter |
//!
//! **Turn anticipation.** A waypoint with a leg velocity and a
//! [`next_position_m`](WaypointCommand::next_position_m) (the [target horizon](super::horizon))
//! is a corner: within the turn distance of it, guidance turns onto the line from it to the
//! next target, as ArduPlane does by reaching a waypoint at `AP_L1_Control::turn_distance`. The
//! turn distance is the larger of the L1 distance times the turn's angle over 90° and the
//! turn's own lead, `R · tan(θ/2)` for the turn radius `R` at
//! [`max_bank_rad`](PlaneGuidanceConfig::max_bank_rad) and θ up to 90°, capped at
//! [`max_turn_distance_m`](PlaneGuidanceConfig::max_turn_distance_m). The turn holds until
//! the waypoint or its next target changes; a commander advancing to the next target then
//! sends the same line, so the bank doesn't step. Once past a waypoint with a leg velocity and
//! no next target (the horizon ran out: the companion went quiet), guidance loiters around it
//! until a new target arrives, rather than fly the line on.
//!
//! Sticks and angles saturate (NaN as centered or level), throttle to `[0, 1]` (NaN as
//! none). It flies only [`FlightRegime::Plane`], and reports a `Copter` request as
//! [`ModeRefusal::Unsupported`](crate::ModeRefusal::Unsupported)
//! ([`FlightModeReport::plane_only`]).

use crate::controllers::{InvalidConfig, Section, check, check_limit, check_positive};
use crate::math::{
    DEG, all_finite, assert_dt, clamp_symmetric, euler_angles, saturate_throttle, saturate_unit,
};
use crate::{
    BodyRateSetpoint, Configurable, ControlInput, FlightModeReport, FlightRegime, Guidance,
    PlaneSetpoint, Setpoint, Vec2, Vec3, VehicleState, WaypointCommand,
};

mod navigation;
mod params;
mod tecs;
#[cfg(test)]
mod tests;

use super::horizon::{self, outgoing_leg, passed_waypoint};
use navigation::{
    PiLoop, bank_for_accel_rad, loiter_accel_mps2, track_accel_mps2, turn_distance_m,
    turn_ground_speed_mps,
};
pub use tecs::{
    DEFAULT_AIRSPEED_RATE_TIME_CONSTANT_S, DEFAULT_HEIGHT_DEMAND_TIME_CONSTANT_S,
    DEFAULT_KINETIC_RATE_HIGH_PASS_S, DEFAULT_UNDERSPEED_SHARE, TecsConfig,
};
use tecs::{Limits, Tecs};

/// Default [`PlaneGuidanceConfig::max_turn_distance_m`], in meters: the most it may be
/// ([`horizon::MAX_TURN_DISTANCE_M`]), so the turn's lead is limited only by the turn.
pub const DEFAULT_MAX_TURN_DISTANCE_M: f32 = horizon::MAX_TURN_DISTANCE_M;

/// [`PlaneGuidance`] settings.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlaneGuidanceConfig {
    /// Bank at full roll stick, in radians.
    pub max_bank_rad: f32,
    /// Pitch at full back stick, in radians.
    pub max_pitch_up_rad: f32,
    /// Pitch (down) at full forward stick, in radians, positive.
    pub max_pitch_down_rad: f32,
    /// Body rates at full stick in rate (acro) flight, roll/pitch/yaw, in rad/s.
    pub max_rate_radps: Vec3,
    /// Pitch for wings-level cruise, in radians.
    pub trim_pitch_rad: f32,
    /// Throttle for wings-level cruise at the trim airspeed, `[0, 1]`: total energy control's
    /// thrust at a steady energy.
    pub cruise_thrust: f32,
    /// L1 period, in seconds: how quickly the path is captured (shorter is tighter).
    pub l1_period_s: f32,
    /// L1 damping ratio.
    pub l1_damping: f32,
    /// Radius of the loiter around a waypoint with no leg, in meters.
    pub loiter_radius_m: f32,
    /// Most distance before a waypoint to turn onto the next leg, in meters: the turn
    /// distance (the larger of the L1 distance times the turn's angle over 90° and the turn's
    /// own lead at [`max_bank_rad`](Self::max_bank_rad)) up to this. Lower: a fast or
    /// shallow-banking plane starts its turns later and swings past the next leg; 0 turns
    /// only on reaching the waypoint. At most [`horizon::MAX_TURN_DISTANCE_M`] (1000 m), the
    /// farthest a commander advancing on [`passed_waypoint`] looks for the turn. ArduPilot's
    /// `WP_RADIUS`.
    pub max_turn_distance_m: f32,
    /// Without an airspeed: pitch per meter of altitude error, rad/m.
    pub altitude_p: f32,
    /// Without an airspeed: pitch per meter-second of accumulated altitude error.
    pub altitude_i: f32,
    /// Without an airspeed: the altitude loop's integral limit, in m·s.
    pub altitude_max_integral: f32,
    /// Total energy control of altitude and airspeed, with an airspeed and a speed target.
    pub tecs: TecsConfig,
    /// Least thrust waypoint flight commands, `[0, 1]`.
    pub min_thrust: f32,
    /// Most thrust waypoint flight commands, `[0, 1]`.
    pub max_thrust: f32,
    /// Without an airspeed: thrust added per radian of pitch up (a climb needs more).
    pub climb_thrust_per_rad: f32,
}

impl Default for PlaneGuidanceConfig {
    /// ArduPlane's FBWA limits (45° bank, +20°/−25° pitch, `mode_fbwa.cpp`), its acro rates
    /// (180°/s roll and pitch, yaw stick unused), level trim, and half throttle to cruise;
    /// for waypoints, ArduPilot's L1 damping (0.75) with a shorter period than its 17 s (12 s,
    /// for a small airframe), a 40 m loiter, ArduPilot's total energy control defaults
    /// ([`TecsConfig::default`]), the turn distance capped only at
    /// [`horizon::MAX_TURN_DISTANCE_M`], and
    /// starting gains for the altitude loop without an airspeed
    /// (an airframe tunes its own).
    fn default() -> Self {
        PlaneGuidanceConfig {
            max_bank_rad: 45.0 * DEG,
            max_pitch_up_rad: 20.0 * DEG,
            max_pitch_down_rad: 25.0 * DEG,
            max_rate_radps: Vec3::new(180.0 * DEG, 180.0 * DEG, 0.0),
            trim_pitch_rad: 0.0,
            cruise_thrust: 0.5,
            l1_period_s: 12.0,
            l1_damping: 0.75,
            loiter_radius_m: 40.0,
            max_turn_distance_m: DEFAULT_MAX_TURN_DISTANCE_M,
            altitude_p: 0.05,
            altitude_i: 0.01,
            altitude_max_integral: 20.0,
            tecs: TecsConfig::default(),
            min_thrust: 0.2,
            max_thrust: 1.0,
            climb_thrust_per_rad: 0.5,
        }
    }
}

impl PlaneGuidanceConfig {
    /// `Ok` when the angle limits are in `[0, π/2]`, the rates non-negative, the trim pitch in
    /// `[−π/2, π/2]`, the cruise thrust in `[0, 1]`, and [`TecsConfig::validate`] passes.
    ///
    /// # Errors
    ///
    /// [`InvalidConfig`] naming the first field out of range.
    pub fn validate(&self) -> Result<(), InvalidConfig> {
        let quarter_turn = |angle: f32| (0.0..=core::f32::consts::FRAC_PI_2).contains(&angle);
        let in_range = "in [0, π/2] rad";
        check("max_bank_rad", quarter_turn(self.max_bank_rad), in_range)?;
        check(
            "max_pitch_up_rad",
            quarter_turn(self.max_pitch_up_rad),
            in_range,
        )?;
        check(
            "max_pitch_down_rad",
            quarter_turn(self.max_pitch_down_rad),
            in_range,
        )?;
        check_limit("max_rate_radps.x", self.max_rate_radps.x)?;
        check_limit("max_rate_radps.y", self.max_rate_radps.y)?;
        check_limit("max_rate_radps.z", self.max_rate_radps.z)?;
        let half = core::f32::consts::FRAC_PI_2;
        check(
            "trim_pitch_rad",
            (-half..=half).contains(&self.trim_pitch_rad),
            "in [−π/2, π/2] rad",
        )?;
        let unit = |value: f32| (0.0..=1.0).contains(&value);
        check("cruise_thrust", unit(self.cruise_thrust), "in [0, 1]")?;
        check_positive("l1_period_s", self.l1_period_s)?;
        check_positive("l1_damping", self.l1_damping)?;
        check_positive("loiter_radius_m", self.loiter_radius_m)?;
        check(
            "max_turn_distance_m",
            (0.0..=horizon::MAX_TURN_DISTANCE_M).contains(&self.max_turn_distance_m),
            "in [0, 90] m",
        )?;
        check_limit("altitude_p", self.altitude_p)?;
        check_limit("altitude_i", self.altitude_i)?;
        check_limit("altitude_max_integral", self.altitude_max_integral)?;
        self.tecs
            .validate()
            .map_err(|e| e.in_section(Section::Tecs))?;
        check("min_thrust", unit(self.min_thrust), "in [0, 1]")?;
        check("max_thrust", unit(self.max_thrust), "in [0, 1]")?;
        check_limit("climb_thrust_per_rad", self.climb_thrust_per_rad)
    }
}

/// Fixed-wing guidance for piloted and offboard flight. See the [module docs](self).
///
/// # Examples
///
/// ```
/// use lapwing::guidance::plane::{PlaneGuidance, PlaneGuidanceConfig};
/// use lapwing::{AttitudeCommand, ControlInput, FlightRegime, Guidance, Setpoint, VehicleState};
///
/// let mut guidance = PlaneGuidance::new(PlaneGuidanceConfig::default());
/// let full_right = ControlInput::Attitude(AttitudeCommand {
///     throttle: 0.7,
///     roll: 1.0,
///     ..Default::default()
/// });
/// let state = VehicleState::default();
/// let Setpoint::Plane(setpoint) = guidance.guide(0.01, FlightRegime::Plane, &full_right, &state)
/// else {
///     unreachable!("sticks give a plane attitude");
/// };
/// assert_eq!(setpoint.roll_rad, 45f32.to_radians());
/// assert_eq!(setpoint.thrust, 0.7);
/// ```
#[derive(Clone, Debug, PartialEq)]
pub struct PlaneGuidance {
    config: PlaneGuidanceConfig,
    requested: FlightRegime,
    /// Waypoint flight without an airspeed: altitude (→ pitch).
    altitude: PiLoop,
    /// Waypoint flight with an airspeed: total energy control.
    tecs: Tecs,
    /// The leg flown in place of the waypoint's own, once turned or past it; `None` on the
    /// waypoint's leg.
    turn: Option<Turn>,
}

/// A leg [`PlaneGuidance`] flies in place of a waypoint's own, latched for that waypoint: a
/// turn's or a loiter's circle would carry the vehicle back out of where it began.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Turn {
    /// The waypoint's position and next target it was latched for.
    waypoint_m: Vec2,
    next_m: Option<Vec2>,
    leg: TurnLeg,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum TurnLeg {
    /// The line from the waypoint on along this unit direction (north, east): the next leg.
    Next(Vec2),
    /// A loiter around the waypoint: passed, with no next target.
    Loiter,
}

impl PlaneGuidance {
    /// Guidance with `config`.
    ///
    /// # Panics
    ///
    /// If `config` is invalid ([`PlaneGuidanceConfig::validate`]).
    pub fn new(config: PlaneGuidanceConfig) -> Self {
        if let Err(error) = config.validate() {
            panic!("invalid PlaneGuidanceConfig: {error}");
        }
        PlaneGuidance {
            config,
            requested: FlightRegime::Plane,
            altitude: PiLoop::default(),
            tecs: Tecs::default(),
            turn: None,
        }
    }

    /// [`Guidance::guide`], with waypoint flight's pitch held within `pitch_cap_rad` either
    /// way when given: the forward transition's limits, so the energy control's pitch integral
    /// stops where the transition stops the pitch (`SLT_Transition::set_FW_roll_pitch`).
    pub(crate) fn guide_capped(
        &mut self,
        dt: f32,
        regime: FlightRegime,
        input: &ControlInput,
        state: &VehicleState,
        pitch_cap_rad: Option<f32>,
    ) -> Setpoint {
        assert_dt(dt);
        self.requested = regime;
        if !matches!(input, ControlInput::Waypoint(_)) {
            // The navigation loops are idle: clear them so waypoint flight starts fresh.
            self.altitude = PiLoop::default();
            self.tecs.reset();
            self.turn = None;
        }
        let config = &self.config;
        match input {
            ControlInput::Attitude(sticks) => {
                Setpoint::Plane(self.sticks(sticks.roll, sticks.pitch, sticks.throttle))
            }
            // The plane flies on throttle: the climb stick's `[-1, 1]` as the throttle's
            // `[0, 1]`, the throttle the same ground-station stick gives attitude flight.
            ControlInput::AltitudeHold(sticks) => Setpoint::Plane(self.sticks(
                sticks.roll,
                sticks.pitch,
                (saturate_unit(sticks.climb) + 1.0) / 2.0,
            )),
            ControlInput::Rate(sticks) => Setpoint::PlaneRate(BodyRateSetpoint {
                roll_radps: saturate_unit(sticks.roll_rate) * config.max_rate_radps.x,
                pitch_radps: saturate_unit(sticks.pitch_rate) * config.max_rate_radps.y,
                yaw_radps: saturate_unit(sticks.yaw_rate) * config.max_rate_radps.z,
                thrust: saturate_throttle(sticks.throttle),
                idle: false,
            }),
            ControlInput::AbsoluteAttitude(command) => Setpoint::Plane(PlaneSetpoint {
                roll_rad: command.roll_rad,
                pitch_rad: command.pitch_rad,
                thrust: saturate_throttle(command.thrust),
                transition: false,
            }),
            ControlInput::AbsoluteRate(command) => {
                let mut rates = BodyRateSetpoint::from(command);
                rates.thrust = saturate_throttle(command.thrust);
                Setpoint::PlaneRate(rates)
            }
            ControlInput::Waypoint(waypoint) => {
                Setpoint::Plane(self.navigate(dt, waypoint, state, pitch_cap_rad))
            }
            ControlInput::Land(_) | ControlInput::Descend(_) => {
                Setpoint::Plane(PlaneSetpoint::default())
            }
        }
    }

    /// Waypoint flight: bank from L1 along the leg, the next one once turned (or a loiter
    /// without one, or once past the last target); pitch and thrust
    /// from total energy control, or without an airspeed or a speed target, pitch from the
    /// altitude loop and thrust from cruise and the pitch.
    fn navigate(
        &mut self,
        dt: f32,
        waypoint: &WaypointCommand,
        state: &VehicleState,
        pitch_cap_rad: Option<f32>,
    ) -> PlaneSetpoint {
        let config = &self.config;
        let cap = |limit_rad: f32| pitch_cap_rad.map_or(limit_rad, |cap| limit_rad.min(cap));
        let (pitch_up_rad, pitch_down_rad) =
            (cap(config.max_pitch_up_rad), cap(config.max_pitch_down_rad));
        let (position_m, velocity_mps) = (state.position_m.xy(), state.velocity_mps.xy());
        let (period_s, damping) = (config.l1_period_s, config.l1_damping);
        let leg = waypoint.velocity_mps.filter(all_finite);
        let turn = self.update_turn(waypoint, leg, state);
        let config = &self.config;
        let accel_mps2 = match (leg, turn) {
            (Some(_), Some(TurnLeg::Next(next_leg))) => track_accel_mps2(
                position_m,
                velocity_mps,
                waypoint.position_m,
                next_leg,
                period_s,
                damping,
            ),
            (Some(leg), None) => track_accel_mps2(
                position_m,
                velocity_mps,
                waypoint.position_m,
                leg,
                period_s,
                damping,
            ),
            (None, _) | (Some(_), Some(TurnLeg::Loiter)) => loiter_accel_mps2(
                position_m,
                velocity_mps,
                waypoint.position_m,
                config.loiter_radius_m,
                period_s,
                damping,
            ),
        };
        let roll_rad = clamp_symmetric(bank_for_accel_rad(accel_mps2), config.max_bank_rad);

        let (low, high) = (config.min_thrust, config.max_thrust.max(config.min_thrust));
        let trim = config.trim_pitch_rad;
        let target_mps = Some(waypoint.cruise_speed_mps).filter(|speed| *speed > 0.0);
        let (pitch_rad, thrust) = match (target_mps, state.valid_airspeed_mps()) {
            (Some(target_mps), Some(airspeed_mps)) => {
                self.altitude = PiLoop::default();
                let limits = Limits {
                    pitch_up_rad,
                    pitch_down_rad,
                    trim_pitch_rad: trim,
                    min_thrust: low,
                    max_thrust: high,
                    cruise_thrust: config.cruise_thrust,
                };
                self.tecs.step(
                    dt,
                    &config.tecs,
                    &limits,
                    (waypoint.altitude_m, target_mps),
                    airspeed_mps,
                    state,
                )
            }
            _ => {
                self.tecs.reset();
                // Pitch around trim, within the pitch limits; cruise thrust plus what a climb
                // needs.
                let pitch_rad = trim
                    + self.altitude.step(
                        dt,
                        waypoint.altitude_m - state.position_m.z,
                        config.altitude_p,
                        config.altitude_i,
                        config.altitude_max_integral,
                        (-pitch_down_rad - trim, pitch_up_rad - trim),
                        0.0,
                    );
                let thrust = (config.cruise_thrust
                    + config.climb_thrust_per_rad * (pitch_rad - trim))
                    .clamp(low, high);
                (pitch_rad, thrust)
            }
        };
        PlaneSetpoint {
            roll_rad,
            pitch_rad,
            thrust,
            transition: false,
        }
    }

    /// The leg to fly in place of `waypoint`'s own `leg`, latching a turn onto the next leg
    /// within the turn distance, or a loiter once past a waypoint with no next target. A turn
    /// latched for another waypoint or next target is dropped.
    fn update_turn(
        &mut self,
        waypoint: &WaypointCommand,
        leg: Option<Vec2>,
        state: &VehicleState,
    ) -> Option<TurnLeg> {
        let position_m = state.position_m.xy();
        let (waypoint_m, next_m) = (waypoint.position_m, waypoint.next_position_m);
        let latched = self
            .turn
            .filter(|turn| turn.waypoint_m == waypoint_m && turn.next_m == next_m);
        if let Some(turn) = latched {
            return Some(turn.leg);
        }
        self.turn = None;
        let leg = leg?;
        let latch = match outgoing_leg(waypoint_m, Some(leg), next_m) {
            Some(next_leg) => {
                let config = &self.config;
                let incoming = leg.normalize();
                let (_, _, heading_rad) = euler_angles(&state.attitude);
                let speed_mps = turn_ground_speed_mps(
                    state.velocity_mps.xy(),
                    state.valid_airspeed_mps(),
                    heading_rad,
                );
                let turn_m = turn_distance_m(
                    speed_mps,
                    config.l1_period_s,
                    config.l1_damping,
                    config.max_bank_rad,
                    config.max_turn_distance_m,
                    incoming,
                    next_leg,
                );
                // `<=` is false for NaN: no turn from a non-finite position.
                ((waypoint_m - position_m).norm() <= turn_m).then_some(TurnLeg::Next(next_leg))
            }
            None => passed_waypoint(position_m, waypoint_m, Some(leg), None, 0.0)
                .then_some(TurnLeg::Loiter),
        }?;
        self.turn = Some(Turn {
            waypoint_m,
            next_m,
            leg: latch,
        });
        Some(latch)
    }

    /// FBWA: sticks to bank and pitch, pitch asymmetric.
    fn sticks(&self, roll: f32, pitch: f32, throttle: f32) -> PlaneSetpoint {
        let config = &self.config;
        let pitch = saturate_unit(pitch);
        let pitch_limit = if pitch >= 0.0 {
            config.max_pitch_up_rad
        } else {
            config.max_pitch_down_rad
        };
        PlaneSetpoint {
            roll_rad: saturate_unit(roll) * config.max_bank_rad,
            pitch_rad: pitch * pitch_limit,
            thrust: saturate_throttle(throttle),
            transition: false,
        }
    }
}

impl Configurable for PlaneGuidance {
    type Config = PlaneGuidanceConfig;

    fn config(&self) -> &PlaneGuidanceConfig {
        &self.config
    }

    /// Validates with [`PlaneGuidanceConfig::validate`]; applies from the next tick.
    fn set_config(&mut self, config: PlaneGuidanceConfig) -> Result<(), InvalidConfig> {
        config.validate()?;
        self.config = config;
        Ok(())
    }
}

impl Guidance for PlaneGuidance {
    fn guide(
        &mut self,
        dt: f32,
        regime: FlightRegime,
        input: &ControlInput,
        state: &VehicleState,
    ) -> Setpoint {
        self.guide_capped(dt, regime, input, state, None)
    }

    /// Clears the navigation loops (integrals, demands, and underspeed) and the latched turn.
    fn prime(&mut self, _state: &VehicleState) {
        self.altitude = PiLoop::default();
        self.tecs.reset();
        self.turn = None;
    }

    /// Always plane; a `Copter` request is refused as unsupported.
    fn flight_mode(&self) -> Option<FlightModeReport> {
        Some(FlightModeReport::plane_only(self.requested))
    }
}
