//! [`QuadPlaneGuidance`]: hover and plane guidance under one [`LiftTransition`].

use super::{
    FallbackHold, ForwardThrust, ForwardThrustConfig, GroundCheck, GroundCheckConfig, LandReturn,
    LandReturnConfig, LiftTransition, LiftTransitionConfig, LiftTransitionStep, OffNoseSpeed,
    OffNoseSpeedConfig, ThrustHandoff,
};
use crate::controllers::{InvalidConfig, LateralControllerConfig, Section};
use crate::guidance::copter::{CopterGuidance, CopterGuidanceConfig};
use crate::guidance::plane::{PlaneGuidance, PlaneGuidanceConfig};
use crate::math::{DEG, bank_rad, saturate_symmetric, saturate_throttle};
use crate::params::{ParamError, Params, locate, requires_disarmed_in};
use crate::{
    AttitudeSetpoint, BlendSetpoint, Configurable, ControlInput, FlightMode, FlightModeReport,
    FlightRegime, Guidance, ModeRefusal, PlaneSetpoint, Saturation, Setpoint, VehicleState,
    WaypointCommand, WindEstimate, euler_angles,
};

mod deceleration;
mod pitch_ease;
#[cfg(test)]
mod tests;

use deceleration::BackDeceleration;
use pitch_ease::PitchEase;

/// [`QuadPlaneGuidance`] settings: its two guidances', the transition's, forward thrust's, the
/// off-nose speed cut's, the land return's, and the ground check's.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct QuadPlaneGuidanceConfig {
    /// Hover guidance, on the lift rotors.
    pub hover: CopterGuidanceConfig,
    /// Wing-borne guidance, on the surfaces and pusher.
    pub plane: PlaneGuidanceConfig,
    /// The transition between them, its pusher, handoff blend, and roll limit.
    pub transition: LiftTransitionConfig,
    /// The pusher in copter flight; off by default.
    pub forward: ForwardThrustConfig,
    /// The waypoint speed cut in copter flight while the nose is off the waypoint; on by
    /// default.
    pub off_nose: OffNoseSpeedConfig,
    /// The way back to a land point far off, flown before the land descends.
    pub land_return: LandReturnConfig,
    /// The pushes that tell the ground on a land without an airspeed.
    pub ground_check: GroundCheckConfig,
}

/// Default [`max_accel_mps2`](LateralControllerConfig::max_accel_mps2) of a quadplane's copter
/// legs, in m/s²: ArduPilot's quadplane waypoint acceleration (`Q_WP_ACC`, `QuadPlane`'s
/// `defaults_table`). Its wing catches the air as it tilts: a leg that starts and stops harder
/// swings the nose further.
pub const DEFAULT_LEG_ACCEL_MPS2: f32 = 1.0;

/// Default [`max_jerk_mps3`](LateralControllerConfig::max_jerk_mps3) of a quadplane's copter
/// legs, in m/s³.
pub const DEFAULT_LEG_JERK_MPS3: f32 = 2.0;

impl Default for QuadPlaneGuidanceConfig {
    /// Each part's defaults, but copter legs speed up and brake at [`DEFAULT_LEG_ACCEL_MPS2`],
    /// eased in at [`DEFAULT_LEG_JERK_MPS3`].
    fn default() -> Self {
        QuadPlaneGuidanceConfig {
            hover: CopterGuidanceConfig {
                lateral: LateralControllerConfig {
                    max_accel_mps2: DEFAULT_LEG_ACCEL_MPS2,
                    max_jerk_mps3: DEFAULT_LEG_JERK_MPS3,
                    ..LateralControllerConfig::default()
                },
                ..CopterGuidanceConfig::default()
            },
            plane: PlaneGuidanceConfig::default(),
            transition: LiftTransitionConfig::default(),
            forward: ForwardThrustConfig::default(),
            off_nose: OffNoseSpeedConfig::default(),
            land_return: LandReturnConfig::default(),
            ground_check: GroundCheckConfig::default(),
        }
    }
}

impl QuadPlaneGuidanceConfig {
    /// `Ok` when each part validates.
    ///
    /// # Errors
    ///
    /// The first part's [`InvalidConfig`], in its section (`hover`, `plane`, `transition`,
    /// `forward`, `off_nose`, `land_return`, `ground_check`).
    pub fn validate(&self) -> Result<(), InvalidConfig> {
        self.hover
            .validate()
            .map_err(|e| e.in_section(Section::Hover))?;
        self.plane
            .validate()
            .map_err(|e| e.in_section(Section::Plane))?;
        self.transition
            .validate()
            .map_err(|e| e.in_section(Section::Transition))?;
        self.forward
            .validate()
            .map_err(|e| e.in_section(Section::Forward))?;
        self.off_nose
            .validate()
            .map_err(|e| e.in_section(Section::OffNose))?;
        self.land_return
            .validate()
            .map_err(|e| e.in_section(Section::LandReturn))?;
        self.ground_check
            .validate()
            .map_err(|e| e.in_section(Section::GroundCheck))
    }
}

/// Guidance for a lift+cruise VTOL (quadplane): [`CopterGuidance`] on the lift rotors and
/// [`PlaneGuidance`] on the surfaces and pusher, with a [`LiftTransition`] choosing between
/// them and trading the lift across the transitions. The vehicle stays level throughout, so
/// there's no [`View`](crate::View).
///
/// Each tick:
///
/// 1. The requested regime is the command's, except that [`ControlInput::Land`] and
///    [`ControlInput::Descend`] ask for `Copter`: it lands as a copter, transitioning back first.
/// 2. The transition steps, unless the bank is past
///    [`roll_limit_rad`](LiftTransitionConfig::roll_limit_rad) in a transition: then it's cut
///    short ([`LiftTransition::cut_short`]).
/// 3. The mode picks the setpoint:
///
///    | Mode | Setpoint |
///    |---|---|
///    | `Copter` | hover guidance, on the command's input; after a fallback, until `Copter` is requested, a waypoint as a hover where copter flight took over; on a waypoint or land with [`ForwardThrust`] on, [`Setpoint::Blend`] at lift share 1: the hover's attitude with its nose-down pitch held to the limit, the plane side at that roll and pitch, the pusher on the rest |
///    | `ToPlane` | [`Setpoint::Blend`]: both sides wings level at the plane guidance's pitch for the command, within ArduPilot's transition limits; hover holding the altitude the transition began at, heading held; the pusher on the plane guidance's thrust, rising at most [`pusher_slew_per_s`](LiftTransitionConfig::pusher_slew_per_s), up to [`forward_thrust`](LiftTransitionConfig::forward_thrust); the step's lift share |
///    | `Plane` | plane guidance, on the command's input, a waypoint at the transition's altitude for the first [`plane_hold_s`](LiftTransitionConfig::plane_hold_s) |
///    | `ToCopter` | [`Setpoint::Blend`]: both sides wings level, the nose up to slow it ([`back_decel_mps2`](LiftTransitionConfig::back_decel_mps2)); hover holding the altitude the back transition began at, heading held; the pusher stopped; the step's lift share |
///
///    The hover side holds altitude with the copter's altitude loop (ArduPilot holds it through
///    its airspeed wait, `SLT_Transition::update`). Going forward the pusher and pitch are the
///    plane's, as ArduPilot flies its throttle and pitch from the plane controller with pitch
///    held to 0 below 3 m/s of ground speed,
///    ±[`forward_pitch_max_rad`](LiftTransitionConfig::forward_pitch_max_rad) while waiting,
///    and twice it plus 2° on the ramp (`SLT_Transition::set_FW_roll_pitch`): its airspeed
///    loop keeps the lift ramp from overspeeding, and its altitude loop trims the wing. Going
///    back the pusher stops (PX4's `Standard::update_transition_state`) and the nose comes up
///    while it slows less than `back_decel_mps2`, from the pitch it arrives at to at most
///    [`back_pitch_max_rad`](LiftTransitionConfig::back_pitch_max_rad) (PX4's back-transition
///    deceleration, `FlightTaskTransition::computeBackTransitionTiltSetpoint`; ArduPilot
///    decelerates at its `Q_TRANS_DECEL`): drag alone left the Alia at 31 m/s on its 28 s
///    timeout (#496).
///
/// 4. A side that starts flying is primed: the plane guidance as the forward transition
///    begins and again entering `Plane` (through the transition its total energy control flies
///    from no airspeed, and only its thrust is used). The hover guidance takes over in flight as
///    the back transition begins, keeping the wind and the known ground, or is primed if the
///    vehicle stands on the ground. Its lateral loop starts over as copter flight takes over, from
///    the tilt and speed flown. Entering `Plane`, the
///    pusher's thrust blends from where it was over
///    [`handoff_s`](LiftTransitionConfig::handoff_s) ([`ThrustHandoff`]), and its pitch from the pitch
///    flown over [`plane_pitch_ease_s`](LiftTransitionConfig::plane_pitch_ease_s).
///
///    Forward thrust flies only position-controlled input, as ArduPilot's `Q_FWD_THR_USE` 1
///    (`QuadPlane::get_vfwd_method`): sticks keep the pilot's tilt. A waypoint in
///    `Copter` reaches the hover guidance with its speed cut while the nose is off it
///    ([`OffNoseSpeed`]). A land that starts far from its point, as after a back transition
///    from cruise, or fast over it, first flies back to it as a waypoint, at the height it is at
///    and no faster than [`LandReturnConfig::speed_mps`]; within the distance where the position
///    loop asks for no more than that, it descends to the point uncut. On the way back `Copter`
///    is the mode reported, and [`wing_may_carry`](Guidance::wing_may_carry) is `true`. It lands
///    where it is if it meets the ground, or can't get back in time
///    ([`margin_s`](LandReturnConfig::margin_s)).
///
/// **The ground, without an airspeed.** While a land over its point has no airspeed to go by, a
/// still vehicle may stand on the ground, or its wing may hold it in rising air. So the lift rotors
/// push up for a moment, twice: in the air the vehicle rises, on the ground it doesn't
/// ([`GroundCheckConfig`]). Only then does the land read as down, about 1.6 s later than with an
/// airspeed.
///
/// **Hand [`wing_may_carry`](Guidance::wing_may_carry) to the failsafe before each tick**
/// ([`FailsafeCommander::set_wing_may_carry`](crate::commanders::FailsafeCommander::set_wing_may_carry)
/// and
/// [`EstimatorFailsafe`](crate::commanders::EstimatorFailsafe::set_wing_may_carry)'s, or
/// [`CrashDisarm::update`](crate::commanders::CrashDisarm::update) for both):
///
/// ```text
/// let wing_may_carry = flight_loop.guidance().wing_may_carry();
/// flight_loop.commander_mut().set_wing_may_carry(wing_may_carry);
/// flight_loop.step(dt);
/// ```
///
/// Without it a failsafe reads the level way back as a touchdown and disarms the vehicle **in the
/// air**, in calm too, and doesn't wait for the pushes' answer. A
/// [`TouchdownDetector`](crate::commanders::TouchdownDetector) used alone, as by a
/// [`WaypointFollower`](crate::commanders::WaypointFollower) that ends in a land, can't be told:
/// slow to a hover near the point before such a land.
///
/// Pair it with a [`QuadPlaneStabilizer`](crate::stabilizers::vtol::QuadPlaneStabilizer).
/// Params chain the parts' (`GUID_*`, `PGUID_*`, `TRAN_*`, `FWD_*`, `OFFNOSE_*`,
/// `LANDRET_*`, `GNDCHK_*`).
///
/// # Examples
///
/// ```
/// use lapwing::guidance::vtol::{QuadPlaneGuidance, QuadPlaneGuidanceConfig};
/// use lapwing::{
///     AttitudeCommand, ControlInput, FlightMode, FlightRegime, Guidance, Setpoint, Vec3,
///     VehicleState,
/// };
///
/// let mut guidance = QuadPlaneGuidance::new(QuadPlaneGuidanceConfig::default());
/// guidance.prime(&VehicleState::default());
///
/// let sticks = ControlInput::Attitude(AttitudeCommand { throttle: 0.6, ..Default::default() });
/// let high = VehicleState { position_m: Vec3::new(0.0, 0.0, 20.0), ..Default::default() };
/// let setpoint = guidance.guide(0.01, FlightRegime::Plane, &sticks, &high);
/// let Setpoint::Blend(blend) = setpoint else { panic!("{setpoint:?}") };
/// assert_eq!(blend.lift_share, 1.0); // the lift rotors hold it up while the pusher spins up
/// assert_eq!(guidance.flight_mode().unwrap().mode, FlightMode::ToPlane);
/// ```
pub struct QuadPlaneGuidance {
    config: QuadPlaneGuidanceConfig,
    hover: CopterGuidance,
    plane: PlaneGuidance,
    transition: LiftTransition,
    forward: ForwardThrust,
    off_nose: OffNoseSpeed,
    land_return: LandReturn,
    ground_check: GroundCheck,
    handoff: ThrustHandoff,
    fallback_hold: FallbackHold,
    deceleration: BackDeceleration,
    /// The mode the last tick flew.
    mode: FlightMode,
    /// The pusher's linear thrust on the last tick.
    pusher_thrust: f32,
    /// The altitude a transition holds, latched as it begins, in m.
    hold_altitude_m: f32,
    /// The vehicle has flown outside `Copter` since it was primed, so it may be in the air on
    /// its wing.
    left_hover: bool,
    /// Brings plane flight's pitch in from the pitch flown.
    pitch_ease: PitchEase,
    /// Seconds plane flight goes on holding [`hold_altitude_m`](Self::hold_altitude_m).
    plane_hold_left_s: f32,
    /// The last airspeed read, held through a gap in the readings.
    held_airspeed: HeldAirspeed,
    /// Whether the wing may carry the vehicle, as of the last tick
    /// ([`Guidance::wing_may_carry`]).
    wing_may_carry: bool,
}

/// The share of the transition's [`min_airspeed_mps`](LiftTransitionConfig::min_airspeed_mps)
/// from which the wing may carry the vehicle. Lift goes with airspeed squared, so below it the
/// wing carries under a quarter of what it does at the least airspeed it flies at. Over the sim's
/// lands from cruise in wind and rising air (2,016 flights) none disarms in the air at 0.6 or
/// under, on half the touchdown hold too; 17 do at 0.8 (#1068). Lower: a vehicle landed in a
/// lighter wind stays armed.
const WING_CARRIES_SHARE: f32 = 0.5;

/// The last airspeed read, kept through a gap in the readings: a sensor that misses a sample now
/// and then hasn't failed, and each miss read as an unknown airspeed would restart the touchdown
/// hold of a quadplane on the ground.
#[derive(Debug, Clone, Copy, Default)]
struct HeldAirspeed {
    last_mps: Option<f32>,
    /// Seconds since `last_mps` was read.
    age_s: f32,
}

impl HeldAirspeed {
    /// The airspeed to go by this tick: `reading_mps`, or without one the last for up to `hold_s`
    /// after it was read; `None` past that.
    fn update(&mut self, dt: f32, reading_mps: Option<f32>, hold_s: f32) -> Option<f32> {
        if reading_mps.is_some() {
            self.last_mps = reading_mps;
            self.age_s = 0.0;
        } else {
            self.age_s += dt;
        }
        self.last_mps.filter(|_| self.age_s <= hold_s)
    }
}

/// Added to the forward pitch limit before it doubles on the lift ramp, in rad: ArduPilot's
/// `2 (Q_TRAN_PIT_MAX + 1°)` (`SLT_Transition::set_FW_roll_pitch`).
const RAMP_PITCH_MARGIN_RAD: f32 = 1.0 * DEG;

/// Below this ground speed the forward transition holds pitch at 0, in m/s: until then the
/// ground speed is too small to fly from (ArduPilot's `SLT_Transition::set_FW_roll_pitch`).
const LEVEL_BELOW_MPS: f32 = 3.0;

impl QuadPlaneGuidance {
    /// Guidance with `config`, in `Copter`.
    ///
    /// # Panics
    ///
    /// If `config` is invalid ([`QuadPlaneGuidanceConfig::validate`]).
    pub fn new(config: QuadPlaneGuidanceConfig) -> Self {
        if let Err(error) = config.validate() {
            panic!("invalid QuadPlaneGuidanceConfig: {error}");
        }
        QuadPlaneGuidance {
            config,
            hover: CopterGuidance::for_vtol(config.hover),
            plane: PlaneGuidance::new(config.plane),
            transition: LiftTransition::new(config.transition),
            forward: ForwardThrust::new(config.forward),
            off_nose: OffNoseSpeed::new(config.off_nose),
            land_return: LandReturn::new(config.land_return),
            ground_check: GroundCheck::new(config.ground_check),
            handoff: ThrustHandoff::new(config.transition.handoff_s),
            fallback_hold: FallbackHold::default(),
            deceleration: BackDeceleration::default(),
            mode: FlightMode::Copter,
            pusher_thrust: 0.0,
            hold_altitude_m: f32::NAN,
            left_hover: false,
            pitch_ease: PitchEase::default(),
            plane_hold_left_s: 0.0,
            held_airspeed: HeldAirspeed::default(),
            wing_may_carry: false,
        }
    }

    /// The airspeed, in m/s, from which the wing may carry the vehicle.
    fn wing_carries_from_mps(&self) -> f32 {
        WING_CARRIES_SHARE * self.config.transition.min_airspeed_mps
    }

    /// Whether the wing may carry the vehicle flying `mode` at `airspeed_mps`: outside `Copter`, or
    /// in it at an airspeed of at least [`wing_carries_from_mps`](Self::wing_carries_from_mps). An
    /// unknown airspeed counts as one once the vehicle has [left hover](Self::left_hover): a
    /// sensor that failed in cruise says nothing about the wing. A vehicle that never left hover
    /// flies as a copter without one, but for its land, which asks the ground
    /// ([`land_by_pushes`](Self::land_by_pushes)).
    fn carries(&self, mode: FlightMode, airspeed_mps: Option<f32>) -> bool {
        let by_airspeed = airspeed_mps.map_or(self.left_hover, |airspeed_mps| {
            airspeed_mps >= self.wing_carries_from_mps()
        });
        mode != FlightMode::Copter || by_airspeed
    }

    /// This tick's step: the transition cut short if it has banked past the limit, else
    /// stepped.
    fn step(
        &mut self,
        dt: f32,
        requested: FlightRegime,
        state: &VehicleState,
    ) -> LiftTransitionStep {
        let transitioning = matches!(self.mode, FlightMode::ToPlane | FlightMode::ToCopter);
        // `>` is false for NaN: an unknown attitude leaves it to the timeouts.
        let rolled_over = transitioning
            && bank_rad(&state.attitude).abs() > self.config.transition.roll_limit_rad;
        if rolled_over {
            self.transition.cut_short(ModeRefusal::RollError)
        } else {
            self.transition.update(dt, requested, state)
        }
    }

    /// Readies the side that starts flying as the mode changes from the last tick's to `to`.
    fn enter(&mut self, to: FlightMode, state: &VehicleState) {
        match to {
            FlightMode::ToPlane => {
                self.plane.prime(state);
                self.hold_altitude_m = state.position_m.z;
                self.pusher_thrust = 0.0;
            }
            FlightMode::Plane => {
                // Fresh either way: out of the back transition it hasn't flown, and out of the
                // forward one its energy control flew from no airspeed, its demands and
                // integrals filled by a transition that only took its pusher thrust (the
                // X-Plane Alia dove 90 m at full nose-down on them, #454). The pusher's
                // thrust carries over in the handoff below.
                self.plane.prime(state);
                self.handoff = ThrustHandoff::new(self.config.transition.handoff_s);
                self.handoff.start(self.pusher_thrust);
                let (_, pitch_rad, _) = euler_angles(&state.attitude);
                let ease_s = self.config.transition.plane_pitch_ease_s;
                self.pitch_ease = PitchEase::new(ease_s, pitch_rad);
                self.plane_hold_left_s = self.config.transition.plane_hold_s;
            }
            FlightMode::ToCopter if self.mode == FlightMode::Plane => {
                if self.stands(state) {
                    self.hover.prime(state);
                } else {
                    self.hover.take_over_in_flight(state);
                }
                self.hold_altitude_m = state.position_m.z;
                self.start_deceleration(state);
            }
            // A canceled forward transition: the hover side flies already, at the altitude held.
            FlightMode::ToCopter => self.start_deceleration(state),
            FlightMode::Copter if self.mode == FlightMode::ToCopter => {
                // The lateral loop starts from the tilt and speed flown, not from what it asked
                // for while the transition flew the pitch.
                self.hover.reset_lateral();
            }
            _ => {}
        }
    }

    /// Readies the back transition's nose-up, from the pitch flown.
    fn start_deceleration(&mut self, state: &VehicleState) {
        let (_, pitch_rad, _) = euler_angles(&state.attitude);
        self.deceleration.start_from(pitch_rad);
    }

    /// Whether the vehicle leaving `Plane` stands on the ground, as after a landing on its wing:
    /// it is near the height of the ground it last stood on
    /// ([`near_known_ground`](CopterGuidance::near_known_ground)), slower than the hover side's
    /// [`max_horizontal_mps`](crate::guidance::copter::GroundConfig::max_horizontal_mps) in any
    /// direction, and its airspeed is known and below what the wing may carry it at
    /// ([`wing_carries_from_mps`](Self::wing_carries_from_mps)): in the air the vehicle
    /// would be falling, which the hover side reads as flight within
    /// [`airborne_sink_s`](crate::guidance::copter::GroundConfig::airborne_sink_s). The height
    /// covers an airspeed sensor that reads 0 in flight while a headwind stops the vehicle over
    /// the ground. An unknown height, speed, or airspeed, ground at another height, or a wind past
    /// that airspeed over a vehicle on the ground, reads as in the air.
    fn stands(&self, state: &VehicleState) -> bool {
        // `<` is false for a NaN speed.
        self.hover.near_known_ground(state)
            && state.velocity_mps.norm() < self.config.hover.ground.max_horizontal_mps
            && state
                .valid_airspeed_mps()
                .is_some_and(|airspeed_mps| airspeed_mps < self.wing_carries_from_mps())
    }

    /// The hover side through a transition: the hover guidance holding
    /// [`hold_altitude_m`](Self::hold_altitude_m) where the vehicle is, wings level at
    /// `pitch_rad`. The waypoint moves with the vehicle at its own velocity, so the lateral loop
    /// asks for nothing, and its tilt is replaced anyway. Flying it as a waypoint keeps the
    /// altitude loop's state continuous with waypoint flight on either side of a transition.
    fn hold_level(&mut self, dt: f32, pitch_rad: f32, state: &VehicleState) -> AttitudeSetpoint {
        let hold = ControlInput::Waypoint(WaypointCommand {
            position_m: state.position_m.xy(),
            velocity_mps: Some(state.velocity_mps.xy()),
            altitude_m: self.hold_altitude_m,
            cruise_speed_mps: 0.0,
            heading_rad: None,
            next_position_m: None,
        });
        match self.hover.guide(dt, FlightRegime::Copter, &hold, state) {
            Setpoint::Attitude(setpoint) => AttitudeSetpoint {
                roll_rad: 0.0,
                pitch_rad,
                ..setpoint
            },
            _ => unreachable!("copter guidance flies a waypoint as an attitude"),
        }
    }

    /// `input` for the wing through the forward transition: a waypoint's altitude replaced by
    /// [`hold_altitude_m`](Self::hold_altitude_m), the one the lift rotors hold, so the wing
    /// pitches for level flight and carries the weight as the lift ramps out. Toward a lower
    /// altitude the wing would pitch nose down while the lift rotors hold, enter plane flight
    /// sinking and unloaded, and stall pulling out: the sim Alia sank at 19 m/s (#491). A climb
    /// or descent starts once the wing is flying. PX4 raises the transition pitch toward
    /// `FW_PSP_OFF` as the blend proceeds, whatever the altitude
    /// (`Standard::update_transition_state`). Other inputs pass through.
    fn at_held_altitude(&self, input: &ControlInput) -> ControlInput {
        match input {
            ControlInput::Waypoint(waypoint) => ControlInput::Waypoint(WaypointCommand {
                altitude_m: self.hold_altitude_m,
                ..*waypoint
            }),
            _ => *input,
        }
    }

    /// The parts whose params chain, in order.
    fn parts(&self) -> [&dyn Params; 7] {
        [
            &self.hover,
            &self.plane,
            &self.transition,
            &self.forward,
            &self.off_nose,
            &self.land_return,
            &self.ground_check,
        ]
    }

    /// [`parts`](Self::parts), mutably, in the same order.
    fn parts_mut(&mut self) -> [&mut dyn Params; 7] {
        [
            &mut self.hover,
            &mut self.plane,
            &mut self.transition,
            &mut self.forward,
            &mut self.off_nose,
            &mut self.land_return,
            &mut self.ground_check,
        ]
    }

    /// Copter flight: the hover guidance on `input`, a waypoint's speed cut while the nose is
    /// off it ([`OffNoseSpeed`]), its nose-down pitch handed to the pusher on a waypoint or
    /// land while [`ForwardThrust`] is on.
    fn copter(&mut self, dt: f32, input: &ControlInput, state: &VehicleState) -> Setpoint {
        let cut;
        let flown = match input {
            ControlInput::Waypoint(waypoint) => {
                cut = ControlInput::Waypoint(self.off_nose.cap(waypoint, state));
                &cut
            }
            _ => input,
        };
        let setpoint = self.hover.guide(dt, FlightRegime::Copter, flown, state);
        let positioned = matches!(input, ControlInput::Waypoint(_) | ControlInput::Land(_));
        let (true, Setpoint::Attitude(hover)) = (positioned && self.forward.enabled(), setpoint)
        else {
            self.pusher_thrust = 0.0;
            return setpoint;
        };
        let split = self.forward.split(hover.pitch_rad);
        self.pusher_thrust = split.thrust;
        Setpoint::Blend(BlendSetpoint {
            hover: AttitudeSetpoint {
                pitch_rad: split.pitch_rad,
                ..hover
            },
            plane: PlaneSetpoint {
                roll_rad: hover.roll_rad,
                pitch_rad: split.pitch_rad,
                thrust: split.thrust,
                ..PlaneSetpoint::default()
            },
            lift_share: 1.0,
        })
    }

    /// `input` in copter flight, a land far from its point turned into the way back to it
    /// ([`LandReturn`]).
    fn returned(&mut self, dt: f32, input: ControlInput, state: &VehicleState) -> ControlInput {
        let ControlInput::Land(land) = input else {
            self.land_return.reset();
            return input;
        };
        let position_p = self.config.hover.lateral.position_p;
        self.land_return
            .input(dt, &land, self.hover.landed(), position_p, state)
    }

    /// Whether `flown`, as [`returned`](Self::returned), is the land itself: over its point, and
    /// done flying level there.
    fn lands(&self, flown: &ControlInput) -> bool {
        matches!(flown, ControlInput::Land(_)) && !self.land_return.holds_level()
    }

    /// [`copter`](Self::copter) flight on a `land` with an unknown airspeed: the wing may carry the
    /// vehicle until the [`GroundCheck`]'s pushes say it stands on the ground.
    fn land_by_pushes(&mut self, dt: f32, land: &ControlInput, state: &VehicleState) -> Setpoint {
        self.wing_may_carry = !self.ground_check.on_ground();
        self.hover
            .set_outside_hover(self.pusher_thrust > 0.0, self.wing_may_carry);
        let setpoint = self.copter(dt, land, state);
        if self.hover.landed() == Some(true) {
            return setpoint;
        }
        self.ground_check
            .update(dt, setpoint, &self.config.hover, state)
    }

    /// Copies the parts' configs back after a param write, so [`Configurable::config`] stays
    /// the one view of them.
    fn sync_config(&mut self) {
        self.config = QuadPlaneGuidanceConfig {
            hover: *self.hover.config(),
            plane: *self.plane.config(),
            transition: *self.transition.config(),
            forward: *self.forward.config(),
            off_nose: *self.off_nose.config(),
            land_return: *self.land_return.config(),
            ground_check: *self.ground_check.config(),
        };
    }
}

/// The forward transition's pitch limit, up or down: ArduPilot's transition limits, 0 below
/// [`LEVEL_BELOW_MPS`] of ground speed, then `max_rad` while the lift rotors carry it all,
/// `2 (max_rad + 1°)` on the ramp (`SLT_Transition::set_FW_roll_pitch`).
fn forward_pitch_limit_rad(max_rad: f32, lift_share: f32, state: &VehicleState) -> f32 {
    if lift_share < 1.0 {
        2.0 * (max_rad + RAMP_PITCH_MARGIN_RAD)
    } else if state.velocity_mps.xy().norm_squared() >= LEVEL_BELOW_MPS * LEVEL_BELOW_MPS {
        max_rad
    } else {
        0.0
    }
}

/// The forward transition's pitch: the plane guidance's for the command (its altitude loop on
/// a waypoint, toward the altitude the transition holds; the stick in stabilized flight; 0 for
/// rates), within `limit_rad` either way.
fn forward_pitch_rad(wing: &Setpoint, limit_rad: f32) -> f32 {
    let Setpoint::Plane(plane) = wing else {
        return 0.0;
    };
    saturate_symmetric(plane.pitch_rad, limit_rad)
}

impl Guidance for QuadPlaneGuidance {
    fn guide(
        &mut self,
        dt: f32,
        regime: FlightRegime,
        input: &ControlInput,
        state: &VehicleState,
    ) -> Setpoint {
        let requested = if matches!(input, ControlInput::Land(_) | ControlInput::Descend(_)) {
            FlightRegime::Copter
        } else {
            regime
        };
        let step = self.step(dt, requested, state);
        if step.mode != self.mode {
            self.enter(step.mode, state);
        }
        self.left_hover |= step.mode != FlightMode::Copter;
        let airspeed_mps = self.held_airspeed.update(
            dt,
            state.valid_airspeed_mps(),
            self.config.transition.airspeed_hold_s,
        );
        self.wing_may_carry = self.carries(step.mode, airspeed_mps);
        // The drag model needs all thrust along the lift rotors' axis: no transition, and no
        // pusher thrust on the last tick, which this tick's state still carries.
        self.hover.set_outside_hover(
            step.mode != FlightMode::Copter || self.pusher_thrust > 0.0,
            self.wing_may_carry,
        );
        let transition = self.config.transition;

        let setpoint = match step.mode {
            FlightMode::ToPlane => {
                let wing_input = self.at_held_altitude(input);
                // The plane guidance's energy control flies within the transition's limits, so
                // its pitch integral stops where the pitch does
                // (`SLT_Transition::set_FW_roll_pitch`).
                let limit_rad = forward_pitch_limit_rad(
                    transition.forward_pitch_max_rad,
                    step.lift_share,
                    state,
                );
                let wing = self.plane.guide_capped(
                    dt,
                    FlightRegime::Plane,
                    &wing_input,
                    state,
                    Some(limit_rad),
                );
                let rising = self.pusher_thrust + transition.pusher_slew_per_s * dt;
                self.pusher_thrust = saturate_throttle(wing.thrust())
                    .min(rising)
                    .min(transition.forward_thrust);
                let pitch_rad = forward_pitch_rad(&wing, limit_rad);
                Setpoint::Blend(BlendSetpoint {
                    hover: self.hold_level(dt, pitch_rad, state),
                    plane: PlaneSetpoint {
                        pitch_rad,
                        thrust: self.pusher_thrust,
                        ..PlaneSetpoint::default()
                    },
                    lift_share: step.lift_share,
                })
            }
            FlightMode::Plane => {
                let held;
                let flown = if self.plane_hold_left_s > 0.0 {
                    self.plane_hold_left_s -= dt;
                    held = self.at_held_altitude(input);
                    &held
                } else {
                    input
                };
                let mut setpoint = self.plane.guide(dt, FlightRegime::Plane, flown, state);
                if let Setpoint::Plane(plane) = &mut setpoint {
                    plane.pitch_rad = self.pitch_ease.apply(dt, plane.pitch_rad);
                }
                let setpoint = if self.handoff.active() {
                    setpoint.with_thrust(self.handoff.apply(dt, setpoint.thrust()))
                } else {
                    setpoint
                };
                self.pusher_thrust = setpoint.thrust();
                setpoint
            }
            FlightMode::ToCopter => {
                self.pusher_thrust = 0.0;
                let pitch_rad = self.deceleration.pitch_rad(
                    dt,
                    state,
                    transition.back_decel_mps2,
                    transition.back_decel_i,
                    transition.back_pitch_max_rad,
                );
                Setpoint::Blend(BlendSetpoint {
                    hover: self.hold_level(dt, pitch_rad, state),
                    plane: PlaneSetpoint {
                        pitch_rad,
                        ..PlaneSetpoint::default()
                    },
                    lift_share: step.lift_share,
                })
            }
            _ => {
                let fallen_back = self.transition.fallen_back();
                let held = self.fallback_hold.input(fallen_back, input, state);
                let flown = self.returned(dt, held, state);
                if airspeed_mps.is_none() && self.lands(&flown) {
                    self.land_by_pushes(dt, &flown, state)
                } else {
                    self.ground_check.reset();
                    self.copter(dt, &flown, state)
                }
            }
        };
        if step.mode != FlightMode::Copter {
            self.land_return.reset();
            self.ground_check.reset();
        }
        self.mode = step.mode;
        setpoint
    }

    /// Primes both guidances and the transition (back to `Copter`), and ends any blend.
    fn prime(&mut self, state: &VehicleState) {
        self.hover.prime(state);
        self.plane.prime(state);
        self.transition.prime(state);
        self.handoff = ThrustHandoff::new(self.config.transition.handoff_s);
        self.fallback_hold.clear();
        self.land_return.reset();
        self.ground_check.reset();
        self.mode = FlightMode::Copter;
        self.pusher_thrust = 0.0;
        self.hold_altitude_m = f32::NAN;
        self.left_hover = false;
        self.held_airspeed = HeldAirspeed::default();
        self.wing_may_carry = false;
    }

    /// The side that flew the last tick: plane in `Plane`, hover otherwise (its altitude loop
    /// flies the transitions).
    fn saturation(&self) -> Saturation {
        match self.mode {
            FlightMode::Plane => self.plane.saturation(),
            _ => self.hover.saturation(),
        }
    }

    /// The transition's report.
    fn flight_mode(&self) -> Option<FlightModeReport> {
        Some(self.transition.report())
    }

    /// The hover guidance's, updated while it flies.
    fn wind(&self) -> Option<WindEstimate> {
        self.hover.wind()
    }

    /// The hover guidance's, as it last read the ground.
    fn landed(&self) -> Option<bool> {
        self.hover.landed()
    }

    /// Outside `Copter`; in it, at an airspeed of at least half the transition's
    /// [`min_airspeed_mps`](LiftTransitionConfig::min_airspeed_mps), or at an unknown one once the
    /// vehicle has flown outside `Copter` since it was primed. Through a gap in the readings the
    /// last one stands for [`airspeed_hold_s`](LiftTransitionConfig::airspeed_hold_s). On the
    /// ground in a steady wind past that airspeed it stays `true`, so a land there disarms only
    /// once the wind drops. A sensor stuck at a low airspeed reads as a wing that carries nothing.
    ///
    /// On a land over its point at an unknown airspeed it is `true`, whatever flew before, until the
    /// ground check ([`GroundCheckConfig`]) says the vehicle stands on the ground: in rising air a
    /// wing that knows no airspeed can hold it still with the lift rotors stopped, and a failsafe
    /// would disarm it there (#1098).
    ///
    /// Also on a land's way back to its point, and from there until it sinks: the vehicle flies
    /// level under a land that sank before, which would read as down in the air (#1087). Not the
    /// hover guidance's own ground reading, which still ends the return on the ground.
    fn wing_may_carry(&self) -> bool {
        self.wing_may_carry || self.land_return.holds_level()
    }
}

impl Configurable for QuadPlaneGuidance {
    type Config = QuadPlaneGuidanceConfig;

    fn config(&self) -> &QuadPlaneGuidanceConfig {
        &self.config
    }

    /// Validates the whole config first, then hands each part its own.
    fn set_config(&mut self, config: QuadPlaneGuidanceConfig) -> Result<(), InvalidConfig> {
        config.validate()?;
        self.hover.set_config(config.hover)?;
        self.plane.set_config(config.plane)?;
        self.transition.set_config(config.transition)?;
        self.forward.set_config(config.forward)?;
        self.off_nose.set_config(config.off_nose)?;
        self.land_return.set_config(config.land_return)?;
        self.ground_check.set_config(config.ground_check)?;
        self.config = config;
        Ok(())
    }
}

/// The parts' params, chained: hover (`GUID_*`), plane (`PGUID_*`), transition (`TRAN_*`),
/// forward thrust (`FWD_*`), off-nose speed (`OFFNOSE_*`), land return (`LANDRET_*`), ground check
/// (`GNDCHK_*`).
impl Params for QuadPlaneGuidance {
    fn param_count(&self) -> usize {
        self.parts().iter().map(|part| part.param_count()).sum()
    }

    fn param_name(&self, index: usize) -> Option<&'static str> {
        let (part, i) = locate(&self.parts(), index)?;
        self.parts()[part].param_name(i)
    }

    fn param_at(&self, index: usize) -> Option<f32> {
        let (part, i) = locate(&self.parts(), index)?;
        self.parts()[part].param_at(i)
    }

    fn requires_disarmed(&self, index: usize) -> bool {
        requires_disarmed_in(&self.parts(), index)
    }

    fn set_param_at(&mut self, index: usize, value: f32) -> Result<(), ParamError> {
        let (part, i) = locate(&self.parts(), index).ok_or(ParamError::Unknown)?;
        let result = self.parts_mut()[part].set_param_at(i, value);
        self.sync_config();
        result
    }
}
