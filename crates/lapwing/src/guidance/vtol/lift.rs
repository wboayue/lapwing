//! [`LiftTransition`]: the copter ⇄ plane transition of a lift+cruise VTOL (quadplane), which
//! stays level and flies its lift rotors and its wing at once, trading lift between them.

use crate::controllers::{InvalidConfig, check, check_limit, check_positive};
use crate::math::{DEG, assert_dt};
use crate::{
    Configurable, FlightMode, FlightModeReport, FlightRegime, ModeRefusal, Vec3, VehicleState,
};
use core::f32::consts::FRAC_PI_2;

use super::ForwardGate;

mod params;
#[cfg(test)]
mod tests;

/// Default [`LiftTransitionConfig::forward_pitch_max_rad`], in rad: ArduPilot's
/// `Q_TRAN_PIT_MAX` default.
pub const DEFAULT_FORWARD_PITCH_MAX_RAD: f32 = 3.0 * DEG;

/// Default [`LiftTransitionConfig::back_pitch_max_rad`], in rad: PX4's
/// `FlightTaskTransition::kDecelerationIntegratorLimit`, about 17°.
pub const DEFAULT_BACK_PITCH_MAX_RAD: f32 = 0.3;

/// Default [`LiftTransitionConfig::airspeed_hold_s`], in s: how long ArduPilot goes on using the
/// last sample of a CAN airspeed sensor (`AP_Airspeed_DroneCAN::get_differential_pressure`; 0.1 s
/// for its I2C drivers), and a quarter of the 1 s touchdown hold
/// ([`TouchdownConfig::hold_s`](crate::commanders::TouchdownConfig::hold_s)).
pub const DEFAULT_AIRSPEED_HOLD_S: f32 = 0.25;

/// Longest [`LiftTransitionConfig::airspeed_hold_s`], in s: the default touchdown hold. On the
/// sim a sensor dying as the wind rises disarms no land in the air on holds up to 1.5 s, and 2 of
/// 2,016 on 3 s (#1068).
const MAX_AIRSPEED_HOLD_S: f32 = 1.0;

/// [`LiftTransition`] settings, and the pusher, handoff, pitch, and roll limits a quadplane
/// guidance flies the transitions with ([`QuadPlaneGuidance`](super::QuadPlaneGuidance)).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LiftTransitionConfig {
    /// The airspeed that starts the forward lift ramp, in m/s. Half of it is also where
    /// [`QuadPlaneGuidance`](super::QuadPlaneGuidance) reads the wing as possibly carrying the
    /// vehicle in copter flight ([`Guidance::wing_may_carry`](crate::Guidance::wing_may_carry)).
    /// Higher: the ramp waits longer; past the least airspeed the wing flies at, a land can
    /// disarm in the air on its wing. Lower: the wing sinks as the ramp begins, and a vehicle
    /// landed in a lighter wind stays armed until it drops; at 0 one whose airspeed is known never
    /// disarms on touchdown.
    pub min_airspeed_mps: f32,
    /// How long [`QuadPlaneGuidance`](super::QuadPlaneGuidance) goes on judging whether the wing
    /// may carry the vehicle by the last airspeed read, once readings stop, in seconds; past it
    /// the airspeed is unknown. Higher: rides out longer gaps, so a landed quadplane with an
    /// intermittent sensor disarms. Keep it well under the touchdown hold
    /// ([`TouchdownConfig::hold_s`](crate::commanders::TouchdownConfig::hold_s)): a sensor that
    /// dies on a low reading in the air reads as calm for this long. In `[0, 1]`; `0`: unknown
    /// from the first tick without a reading.
    pub airspeed_hold_s: f32,
    /// How long the forward ramp takes the lift share from 1 to 0, in seconds.
    pub lift_ramp_s: f32,
    /// The longest a forward transition waits on airspeed before it falls back to copter, in
    /// seconds. A started lift ramp always runs to its end.
    pub timeout_s: f32,
    /// The height above the arming altitude a forward transition needs to start, in meters.
    pub min_height_m: f32,
    /// The height above the arming altitude plane flight falls back to copter below, in
    /// meters; a forward transition also needs it to start. Higher: falls back sooner, with
    /// more height to lose in the back transition (0.7 m at a 3.5 m/s sink on the sim
    /// quadplane, 2.4 m at 6.2 m/s and 53 m/s on the sim Alia). `0` turns it off.
    pub plane_min_height_m: f32,
    /// How long the back ramp takes the lift share from 0 to 1, in seconds; a fallback skips it.
    pub back_ramp_s: f32,
    /// The forward speed below which the back transition completes, in m/s.
    pub back_speed_mps: f32,
    /// The longest a back transition runs before it completes, in seconds.
    pub back_timeout_s: f32,
    /// The deceleration along the ground track a quadplane's back transition pitches the nose
    /// up to hold, in m/s². Higher: slows sooner, the wing climbing more on the way. Finite,
    /// non-negative.
    pub back_decel_mps2: f32,
    /// How fast the back transition's nose-up grows while it slows short of
    /// `back_decel_mps2`, in rad/s per m/s² (rad·s/m); `0` turns the nose-up off, leaving
    /// drag alone to slow it. Higher: reaches the pitch sooner, overshoots it more. Finite,
    /// non-negative.
    pub back_decel_i: f32,
    /// The most nose-up the back transition flies to hold `back_decel_mps2`, in rad, in
    /// `(0, π/2)`. Higher: slows sooner, and a wing that pitches up as it stalls gets past what the
    /// elevator can hold (the X-Plane Alia swung to 40–49° from 17°, #1152). Lower: slows over
    /// more time and ground, so `back_timeout_s` must allow for it.
    pub back_pitch_max_rad: f32,
    /// The airspeed from which a forward transition given up (`Copter` requested, or out of time)
    /// slows down through the back transition, the lift rotors carrying all the lift, in m/s;
    /// `0`: never, straight to copter flight. Copter flight stops a fast vehicle by tilting the
    /// wing far nose up (the sim Alia to 38–47° at 30–35 m/s, 11° slowed down first, #1152).
    /// Lower: slower vehicles take longer to reach copter flight too. Finite, non-negative.
    pub cancel_speed_mps: f32,
    /// The most linear thrust the pusher gets through the forward transition, `[0, 1]`.
    pub forward_thrust: f32,
    /// How fast the pusher's thrust may rise through the forward transition, in thrust per
    /// second. Positive.
    pub pusher_slew_per_s: f32,
    /// Most pitch, up or down, in rad, in `(0, π/2)`, while the forward transition waits on
    /// airspeed at 3 m/s of ground speed or more (0 below); twice it plus 2° on the lift ramp,
    /// as ArduPilot's `Q_TRAN_PIT_MAX` (`SLT_Transition::set_FW_roll_pitch`); always within
    /// the plane guidance's own pitch limits. Higher: the wing's altitude and airspeed loops
    /// get more pitch to work with while the lift rotors still carry it.
    pub forward_pitch_max_rad: f32,
    /// How long the pusher's thrust blends to the plane guidance's at the handoff into plane
    /// flight, in seconds ([`ThrustHandoff`](super::ThrustHandoff)); 0 switches at once.
    pub handoff_s: f32,
    /// How long plane flight takes to bring its pitch in from the pitch flown as the wing takes over,
    /// in seconds; 0 asks for it at once. Higher: the nose comes up more gently, but a leg that
    /// descends sinks faster: the sim Alia past its limit at 1.5 s (#1152). Finite, non-negative.
    pub plane_pitch_ease_s: f32,
    /// How long plane flight goes on holding the transition's altitude before it flies a
    /// waypoint's, in seconds; 0 flies it at once. Large lift rotors go on lifting for seconds
    /// after they're stopped (the X-Plane Alia's lose half in 2 s), and a descent begun on that
    /// lift sinks too fast once it's gone (#1152). Higher: descents start later.
    /// Finite, non-negative.
    pub plane_hold_s: f32,
    /// Bank past which a transition is cut short, in radians, in `(0, π]`: forward aborts to
    /// copter, back completes ([`LiftTransition::cut_short`]).
    pub roll_limit_rad: f32,
}

impl LiftTransitionConfig {
    /// `Ok` when every field is in range: times, ramps, and the slew positive, airspeed, speed,
    /// height, deceleration and its gain, cancel speed, handoff, and plane hold non-negative, all
    /// finite; the airspeed hold and the thrust in `[0, 1]`, the pitch limits in `(0, π/2)`, and
    /// the roll limit in `(0, π]`.
    ///
    /// # Errors
    ///
    /// [`InvalidConfig`] naming the first field out of range.
    pub fn validate(&self) -> Result<(), InvalidConfig> {
        check_limit("min_airspeed_mps", self.min_airspeed_mps)?;
        check(
            "airspeed_hold_s",
            (0.0..=MAX_AIRSPEED_HOLD_S).contains(&self.airspeed_hold_s),
            "in [0, 1] s",
        )?;
        check_positive("lift_ramp_s", self.lift_ramp_s)?;
        check_positive("timeout_s", self.timeout_s)?;
        check_limit("min_height_m", self.min_height_m)?;
        check_limit("plane_min_height_m", self.plane_min_height_m)?;
        check_positive("back_ramp_s", self.back_ramp_s)?;
        check_limit("back_speed_mps", self.back_speed_mps)?;
        check_positive("back_timeout_s", self.back_timeout_s)?;
        check_limit("back_decel_mps2", self.back_decel_mps2)?;
        check_limit("back_decel_i", self.back_decel_i)?;
        check(
            "back_pitch_max_rad",
            self.back_pitch_max_rad > 0.0 && self.back_pitch_max_rad < FRAC_PI_2,
            "in (0, π/2) rad",
        )?;
        check_limit("cancel_speed_mps", self.cancel_speed_mps)?;
        check(
            "forward_thrust",
            (0.0..=1.0).contains(&self.forward_thrust),
            "in [0, 1]",
        )?;
        check_positive("pusher_slew_per_s", self.pusher_slew_per_s)?;
        check(
            "forward_pitch_max_rad",
            self.forward_pitch_max_rad > 0.0 && self.forward_pitch_max_rad < FRAC_PI_2,
            "in (0, π/2) rad",
        )?;
        check_limit("handoff_s", self.handoff_s)?;
        check_limit("plane_pitch_ease_s", self.plane_pitch_ease_s)?;
        check_limit("plane_hold_s", self.plane_hold_s)?;
        check(
            "roll_limit_rad",
            self.roll_limit_rad > 0.0 && self.roll_limit_rad <= core::f32::consts::PI,
            "in (0, π] rad",
        )
    }
}

impl Default for LiftTransitionConfig {
    /// ArduPilot's 9 m/s airspeed gate and 5 s lift ramp, PX4's 15 s forward timeout, 3 s back
    /// ramp, 5 m/s back speed, 10 s back timeout, 2 m/s² back deceleration at gain 0.1 and at
    /// most 17° nose up, and
    /// pusher thrust up to full rising at 0.33/s, and 5 m of height, no plane minimum height
    /// (PX4's `VT_FW_MIN_ALT`), a 0.5 s handoff, 1 s to ease the pitch in, ArduPilot's 0.25 s airspeed hold and
    /// 3° forward pitch limit, and a 45°
    /// roll limit (as
    /// [`TransitionConfig`](super::TransitionConfig)); see [`LiftTransition`]'s
    /// [sources](LiftTransition#sources). A forward transition given up goes straight to copter
    /// flight, and plane flight flies a waypoint's altitude at once.
    fn default() -> Self {
        LiftTransitionConfig {
            min_airspeed_mps: 9.0,
            airspeed_hold_s: DEFAULT_AIRSPEED_HOLD_S,
            lift_ramp_s: 5.0,
            timeout_s: 15.0,
            min_height_m: 5.0,
            plane_min_height_m: 0.0,
            back_ramp_s: 3.0,
            back_speed_mps: 5.0,
            back_timeout_s: 10.0,
            back_decel_mps2: 2.0,
            back_decel_i: 0.1,
            back_pitch_max_rad: DEFAULT_BACK_PITCH_MAX_RAD,
            cancel_speed_mps: 0.0,
            forward_thrust: 1.0,
            pusher_slew_per_s: 0.33,
            forward_pitch_max_rad: DEFAULT_FORWARD_PITCH_MAX_RAD,
            handoff_s: 0.5,
            plane_pitch_ease_s: 1.0,
            plane_hold_s: 0.0,
            roll_limit_rad: 45.0_f32.to_radians(),
        }
    }
}

/// What [`LiftTransition::update`] decided this tick.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LiftTransitionStep {
    /// The mode to fly this tick.
    pub mode: FlightMode,
    /// The share of hover lift the lift rotors carry, in `[0, 1]`: 1 in `Copter`, 0 in `Plane`,
    /// ramping between them in the transitions (see [`LiftTransition`]).
    pub lift_share: f32,
    /// Control passed between hover and plane flight this tick (`ToPlane` → `Plane`,
    /// `ToCopter` → `Copter`): prime the guidance taking over.
    pub handoff: bool,
}

/// The copter ⇄ plane transition state machine of a lift+cruise VTOL: owns the
/// [`FlightMode`] and the lift rotors' share of the lift, by the rows under [Modes](#modes).
///
/// Call [`prime`](Self::prime) when the vehicle arms, then [`update`](Self::update) every
/// armed tick. Allocation-free and trig-free per tick.
///
/// # Modes
///
/// The request is a level, as for [`Transition`](super::Transition). First matching row wins:
///
/// | Mode | Condition | Next | Lift share | Handoff | Refusal reported |
/// |---|---|---|---|---|---|
/// | `Copter` | `Copter` requested | `Copter` | 1 | | none; clears a timeout |
/// | `Copter` | `Plane` requested after a fallback | `Copter` | 1 | | why: `TransitionTimeout`, `RollError`, `BelowPlaneMinAltitude` |
/// | `Copter` | `Plane` requested below `min_height_m` or `plane_min_height_m` (or NaN altitude) | `Copter` | 1 | | `BelowMinAltitude` |
/// | `Copter` | `Plane` requested | `ToPlane`, waiting on airspeed | 1 | | |
/// | `ToPlane` | `Copter` requested at `cancel_speed_mps` or faster | `ToCopter`, a cancel | 1 | | |
/// | `ToPlane` | `Copter` requested | `Copter` | 1 | | |
/// | `ToPlane` | the lift ramp has run `lift_ramp_s` | `Plane` | 0 | yes | |
/// | `ToPlane` | waiting longer than `timeout_s`, at `cancel_speed_mps` or faster | `ToCopter`, a cancel | 1 | | `TransitionTimeout` |
/// | `ToPlane` | waiting longer than `timeout_s` | `Copter` | 1 | | `TransitionTimeout` |
/// | `ToPlane` | waiting, and a valid airspeed ≥ `min_airspeed_mps` | `ToPlane`, the lift ramp starts | 1 | | |
/// | `ToPlane` | otherwise | `ToPlane` | 1 waiting, then `1 − t / lift_ramp_s` | | |
/// | `Plane` | `Copter` requested | `ToCopter` | 0 | | |
/// | `Plane` | below `plane_min_height_m` | `ToCopter`, a fallback | 1 | | `BelowPlaneMinAltitude` |
/// | `ToCopter`, a cancel | `Plane` requested, no fallback, and high enough to start | `ToPlane`, waiting on airspeed | 1 | | |
/// | `ToCopter`, no cancel | `Plane` requested, and no fallback | `Plane` | 0 | | |
/// | `ToCopter` | forward speed below `back_speed_mps`, or longer than `back_timeout_s` | `Copter` | 1 | yes | |
/// | `ToCopter` | otherwise | `ToCopter` | 1 after a fallback or a cancel, else `t / back_ramp_s`, at most 1 | | |
///
/// The lift share is the share of hover lift the lift rotors carry: the guidance flying this
/// weights the lift rotors' thrust and moments by it. Without a valid airspeed the forward
/// transition never starts its lift ramp and times out to `Copter`: the wing's speed is unknown,
/// so handing it the weight could stall it. Once started, the ramp isn't timed out: the wing
/// has its speed, and abandoning mid-ramp would throw the weight back onto the rotors at once.
/// The forward speed is the ground velocity along the body `x` axis; when it isn't known (NaN
/// velocity or attitude), a valid airspeed stands in, and without either the back transition
/// completes on its timeout.
///
/// A cancel's speed is a valid airspeed or, without one, the forward speed; `cancel_speed_mps` 0,
/// or a speed not known at all, goes straight to `Copter`.
///
/// [`cut_short`](Self::cut_short) ends a transition early as
/// [`Transition::cut_short`](super::Transition::cut_short) does. Height and abandonment follow
/// [`Transition`](super::Transition): above the altitude at [`prime`](Self::prime),
/// refused until then, and after a fallback (a forward transition abandoned, or plane flight
/// below `plane_min_height_m`) `Plane` held refused until `Copter` is requested: `ToCopter`
/// completes as if `Copter` were requested, reporting the fallback. A fallback's back
/// transition gives the lift rotors all the lift from its first tick: the sink that set it off
/// keeps going while they ramp in (10 m below the floor at 50 m/s on the X-Plane Alia's 10 s
/// ramp, #493).
///
/// # Sources
///
/// ArduPilot (`368dc0c428`) and PX4 (`c4e4ef98e9`), described, not copied:
///
/// - Forward: ArduPilot holds hover on the lift rotors until airspeed passes `AIRSPEED_MIN`
///   (9 m/s, `config.h`'s `AIRSPEED_FBW_MIN`), then ramps their throttle down linearly over
///   `Q_TRANSITION_MS` (5 s, `SLT_Transition::update`); it needs an airspeed sensor
///   to leave the wait. Its optional timeout (`Q_TRANS_FAIL`, off by default) covers only the
///   wait (`SLT_Transition::update`); the 15 s is PX4's `VT_TRANS_TIMEOUT`
///   (`VtolType::isFrontTransitionTimeout`), which also covers the ramp.
/// - Back: PX4 ramps the lift rotors' weight up over `VT_B_TRANS_RAMP` (3 s,
///   `Standard::update_transition_state`) and completes once the body-`x` ground speed
///   is below `MPC_XY_CRUISE` (5 m/s; airspeed without a ground velocity) or after
///   `VT_B_TRANS_DUR` (10 s, `Standard::update_vtol_state`).
/// - Fallback: PX4's quad-chute switches to the lift rotors at once and cuts the pusher
///   (`Standard::update_vtol_state`); ArduPilot entering a VTOL mode from forward flight runs
///   its vertical controller with the throttle unlimited at once (`QuadPlane::hold_hover`,
///   `QuadPlane::run_z_controller`).
/// - Pusher: PX4 slews it to `VT_F_TRANS_THR` (1.0) at `VT_PSHER_SLEW` (0.33/s) going forward
///   and cuts it going back (`Standard::update_transition_state`); ArduPilot flies it on the
///   plane controller's throttle going forward, at least `TKOFF_THR_MIN` (cruise throttle when
///   0) and at most `TKOFF_THR_MAX` (`Plane::apply_throttle_limits`).
///
/// # Examples
///
/// ```
/// use lapwing::guidance::vtol::{LiftTransition, LiftTransitionConfig};
/// use lapwing::{FlightMode, FlightRegime, Vec3, VehicleState};
///
/// let mut transition = LiftTransition::new(LiftTransitionConfig::default());
/// transition.prime(&VehicleState::default());
///
/// // 10 m up and still slow: the lift rotors hold it while the pusher builds speed.
/// let slow = VehicleState { position_m: Vec3::new(0.0, 0.0, 10.0), airspeed_mps: Some(4.0), ..Default::default() };
/// let step = transition.update(0.01, FlightRegime::Plane, &slow);
/// assert_eq!((step.mode, step.lift_share), (FlightMode::ToPlane, 1.0));
///
/// // Past the airspeed gate the lift ramps down.
/// let fast = VehicleState { airspeed_mps: Some(10.0), ..slow };
/// transition.update(0.01, FlightRegime::Plane, &fast);
/// assert!(transition.update(0.01, FlightRegime::Plane, &fast).lift_share < 1.0);
/// ```
#[derive(Debug, Clone, PartialEq)]
pub struct LiftTransition {
    config: LiftTransitionConfig,
    gate: ForwardGate,
    mode: FlightMode,
    refusal: Option<ModeRefusal>,
    /// Time in the current transition, in seconds.
    elapsed_s: f32,
    /// When the forward lift ramp started, as `elapsed_s`; `None` while waiting on airspeed.
    ramp_start_s: Option<f32>,
    /// The back transition slows down a forward one given up, whose lift rotors still carry it.
    canceled: bool,
}

impl LiftTransition {
    /// A transition in `Copter` with `config`. Until [`prime`](Self::prime) sets the arming
    /// altitude it has no height reference, so it refuses `Plane` as `BelowMinAltitude`.
    ///
    /// # Panics
    ///
    /// If `config` is invalid ([`LiftTransitionConfig::validate`]).
    pub fn new(config: LiftTransitionConfig) -> Self {
        if let Err(error) = config.validate() {
            panic!("invalid LiftTransitionConfig: {error}");
        }
        LiftTransition {
            config,
            gate: ForwardGate::new(),
            mode: FlightMode::Copter,
            refusal: None,
            elapsed_s: 0.0,
            ramp_start_s: None,
            canceled: false,
        }
    }

    /// Back to `Copter` with no refusal or timeout, and `state`'s altitude as the height
    /// reference. Call when the vehicle arms.
    pub fn prime(&mut self, state: &VehicleState) {
        self.start(FlightMode::Copter);
        self.refusal = None;
        self.gate.prime(state);
    }

    /// Moves toward `requested` and returns this tick's mode and lift share.
    ///
    /// # Panics
    ///
    /// If `dt` isn't positive and finite.
    pub fn update(
        &mut self,
        dt: f32,
        requested: FlightRegime,
        state: &VehicleState,
    ) -> LiftTransitionStep {
        assert_dt(dt);
        self.refusal = None;
        let mut handoff = false;

        match self.mode {
            FlightMode::Copter => match requested {
                FlightRegime::Plane => {
                    if self.can_start_forward(state) {
                        self.start(FlightMode::ToPlane);
                    }
                }
                FlightRegime::Copter => self.gate.clear(),
            },
            FlightMode::ToPlane => {
                self.elapsed_s += dt;
                if requested != FlightRegime::Plane {
                    self.cancel(state);
                } else if self.lift_ramp_done() {
                    self.mode = FlightMode::Plane;
                    handoff = true;
                } else if self.ramp_start_s.is_none() {
                    if self.elapsed_s > self.config.timeout_s {
                        self.abandon(ModeRefusal::TransitionTimeout);
                        self.cancel(state);
                    } else if self.fast_enough(state) {
                        self.ramp_start_s = Some(self.elapsed_s);
                    }
                }
            }
            FlightMode::Plane => {
                if requested != FlightRegime::Plane {
                    self.start(FlightMode::ToCopter);
                } else if self.gate.below(state, self.config.plane_min_height_m) {
                    self.start(FlightMode::ToCopter);
                    self.gate.abandon(ModeRefusal::BelowPlaneMinAltitude);
                    self.refusal = Some(ModeRefusal::BelowPlaneMinAltitude);
                }
            }
            FlightMode::ToCopter => {
                self.elapsed_s += dt;
                let plane_requested = requested == FlightRegime::Plane;
                let back_to_plane = plane_requested && !self.gate.fallen_back();
                if back_to_plane && self.canceled && self.can_start_forward(state) {
                    self.start(FlightMode::ToPlane);
                } else if back_to_plane && !self.canceled {
                    self.mode = FlightMode::Plane;
                } else if self.slowed(state) || self.elapsed_s > self.config.back_timeout_s {
                    self.mode = FlightMode::Copter;
                    handoff = true;
                }
                if self.gate.fallen_back() && plane_requested {
                    self.refusal = self.gate.fallback();
                }
            }
        }

        LiftTransitionStep {
            mode: self.mode,
            lift_share: self.lift_share(),
            handoff,
        }
    }

    /// Cuts a transition short for `refusal` (e.g. [`ModeRefusal::RollError`], from a check the
    /// caller makes), returning the step to fly this tick instead of the one
    /// [`update`](Self::update) gave: a forward transition is abandoned to `Copter`, held
    /// refused until `Copter` is requested; a back transition completes to `Copter` with a
    /// handoff. Outside a transition it returns the current mode, unchanged.
    pub fn cut_short(&mut self, refusal: ModeRefusal) -> LiftTransitionStep {
        let handoff = match self.mode {
            FlightMode::ToPlane => {
                self.abandon(refusal);
                false
            }
            FlightMode::ToCopter => {
                self.mode = FlightMode::Copter;
                true
            }
            _ => false,
        };
        LiftTransitionStep {
            mode: self.mode,
            lift_share: self.lift_share(),
            handoff,
        }
    }

    /// The mode the last [`update`](Self::update) flew, and why it isn't the requested regime
    /// when it can't be: what a VTOL guidance reports as its
    /// [`flight_mode`](crate::Guidance::flight_mode).
    pub fn report(&self) -> FlightModeReport {
        FlightModeReport {
            mode: self.mode,
            refusal: self.refusal,
        }
    }

    /// Whether a fallback holds `Plane` refused until `Copter` is requested.
    pub(super) fn fallen_back(&self) -> bool {
        self.gate.fallen_back()
    }

    /// Enters a transition `mode` from its start.
    fn start(&mut self, mode: FlightMode) {
        self.mode = mode;
        self.elapsed_s = 0.0;
        self.ramp_start_s = None;
        self.canceled = false;
    }

    /// Whether a forward transition can start from `state`; if not, reports why.
    fn can_start_forward(&mut self, state: &VehicleState) -> bool {
        let needed_m = self.config.min_height_m.max(self.config.plane_min_height_m);
        self.refusal = self.gate.refusal(state, needed_m);
        self.refusal.is_none()
    }

    /// Leaves a forward transition for copter flight: through the back transition, its lift
    /// rotors on full, if the vehicle flies fast enough to need slowing down first.
    fn cancel(&mut self, state: &VehicleState) {
        let least_mps = self.config.cancel_speed_mps;
        let speed_mps = state
            .valid_airspeed_mps()
            .unwrap_or_else(|| forward_speed_mps(state));
        // `>=` is false for a speed not known.
        if least_mps > 0.0 && speed_mps >= least_mps {
            self.start(FlightMode::ToCopter);
            self.canceled = true;
        } else {
            self.mode = FlightMode::Copter;
        }
    }

    /// Gives up a forward transition: back to `Copter`, refused for `refusal` until `Copter`
    /// is requested.
    fn abandon(&mut self, refusal: ModeRefusal) {
        self.mode = FlightMode::Copter;
        self.gate.abandon(refusal);
        self.refusal = Some(refusal);
    }

    /// Whether the forward lift ramp has run its full time.
    fn lift_ramp_done(&self) -> bool {
        self.ramp_start_s
            .is_some_and(|start_s| self.elapsed_s - start_s >= self.config.lift_ramp_s)
    }

    /// Whether a valid airspeed has reached the forward gate.
    fn fast_enough(&self, state: &VehicleState) -> bool {
        state
            .valid_airspeed_mps()
            .is_some_and(|airspeed_mps| airspeed_mps >= self.config.min_airspeed_mps)
    }

    /// Whether the back transition has slowed below its speed, by forward ground speed or,
    /// without it, a valid airspeed. Unknown speed never has.
    fn slowed(&self, state: &VehicleState) -> bool {
        let speed_mps = Some(forward_speed_mps(state))
            .filter(|speed_mps| speed_mps.is_finite())
            .or_else(|| state.valid_airspeed_mps());
        speed_mps.is_some_and(|speed_mps| speed_mps < self.config.back_speed_mps)
    }

    /// The lift rotors' share of the lift this tick.
    fn lift_share(&self) -> f32 {
        match self.mode {
            FlightMode::Plane => 0.0,
            FlightMode::ToPlane => self.ramp_start_s.map_or(1.0, |start_s| {
                (1.0 - (self.elapsed_s - start_s) / self.config.lift_ramp_s).clamp(0.0, 1.0)
            }),
            FlightMode::ToCopter if self.gate.fallen_back() || self.canceled => 1.0,
            FlightMode::ToCopter => (self.elapsed_s / self.config.back_ramp_s).min(1.0),
            _ => 1.0,
        }
    }
}

impl Configurable for LiftTransition {
    type Config = LiftTransitionConfig;

    fn config(&self) -> &LiftTransitionConfig {
        &self.config
    }

    /// Validates with [`LiftTransitionConfig::validate`]. A running transition keeps its mode
    /// and times, and follows the new ramps, gates, and timeouts from the next tick.
    fn set_config(&mut self, config: LiftTransitionConfig) -> Result<(), InvalidConfig> {
        config.validate()?;
        self.config = config;
        Ok(())
    }
}

/// The ground velocity along the body `x` axis, in m/s; NaN when the velocity or attitude is.
fn forward_speed_mps(state: &VehicleState) -> f32 {
    let nose = state.attitude * Vec3::x();
    let velocity_mps = state.velocity_mps;
    // `nose` is NED, the velocity `z` up: the `z` term flips.
    nose.x * velocity_mps.x + nose.y * velocity_mps.y - nose.z * velocity_mps.z
}
