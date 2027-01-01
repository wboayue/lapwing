//! [`TailsitterGuidance`]: hover and plane guidance under one [`Transition`].

use core::f32::consts::FRAC_PI_2;

use nalgebra::UnitQuaternion;

use super::{
    AltitudeLoss, FallbackHold, ThrustHandoff, Transition, TransitionConfig, TransitionStep,
};
use crate::controllers::{InvalidConfig, Section};
use crate::guidance::copter::{CopterGuidance, CopterGuidanceConfig};
use crate::guidance::plane::{PlaneGuidance, PlaneGuidanceConfig};
use crate::math::{DEG, bank_rad, guard_sink};
use crate::params::{ParamError, Params, locate, requires_disarmed_in};
use crate::{
    AbsoluteAttitudeCommand, AttitudeSetpoint, Configurable, ControlInput, FlightMode,
    FlightModeReport, FlightRegime, Guidance, ModeRefusal, PlaneSetpoint, Saturation, Setpoint,
    VehicleState, View, WindEstimate,
};

#[cfg(test)]
mod tests;

/// How far from horizontal the wing may tilt and still be level, whatever roll a transition
/// reads, in rad. That roll is measured about an axis near vertical late in a transition, where
/// a lean of 0.1–3.2° read past 45° in turbulence on the sim (#1111). Higher: rides out more of a
/// gust with the nose near level, but at 8° it also flew on into dives the roll catches at 5°.
const WINGS_LEVEL_RAD: f32 = 5.0 * DEG;

/// [`TailsitterGuidance`] settings: its two guidances' and the transition's.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TailsitterGuidanceConfig {
    /// Hover guidance, flown in the tailsitter [`View`].
    pub hover: CopterGuidanceConfig,
    /// Wing-borne guidance, in the airplane frame.
    pub plane: PlaneGuidanceConfig,
    /// The transition between them, its thrusts, handoff blend, and roll limit.
    pub transition: TransitionConfig,
}

impl TailsitterGuidanceConfig {
    /// `Ok` when each part validates.
    ///
    /// # Errors
    ///
    /// The first part's [`InvalidConfig`], in its section (`hover`, `plane`, `transition`).
    pub fn validate(&self) -> Result<(), InvalidConfig> {
        self.hover
            .validate()
            .map_err(|e| e.in_section(Section::Hover))?;
        self.plane
            .validate()
            .map_err(|e| e.in_section(Section::Plane))?;
        self.transition
            .validate()
            .map_err(|e| e.in_section(Section::Transition))
    }
}

/// Guidance for a tailsitter: hover guidance (copter guidance in the tailsitter [`View`]) and
/// [`PlaneGuidance`], with a [`Transition`] choosing between them and flying the transitions.
///
/// Each tick:
///
/// 1. The requested regime is the command's, except that [`ControlInput::Land`] and
///    [`ControlInput::Descend`] ask for `Copter`: a tailsitter lands as a copter, transitioning back first.
/// 2. The transition steps, unless it has rolled past
///    [`roll_limit_rad`](TransitionConfig::roll_limit_rad): then it's cut short
///    ([`Transition::cut_short`]), checked first because a sideways lean also tilts the nose
///    from vertical, which would count as progress. The roll is the hover view's going
///    forward and the airplane's bank coming back (ArduPilot `tailsitter.cpp`,
///    `transition_fw_complete` and `transition_vtol_complete`). Each reads a tiny lean as a
///    large roll as its transition nears its end, so with the wing within 5° of horizontal and
///    the airplane right side up, nothing is cut short. A forward transition that loses more
///    height than [`altitude_loss_limit_m`](TransitionConfig::altitude_loss_limit_m), while it
///    runs or within 5 s of completing, falls back to `Copter` ([`Transition::fall_back`]).
/// 3. The mode picks the setpoint:
///
///    | Mode | Setpoint |
///    |---|---|
///    | `Copter` | hover guidance, on the command's input; after a fallback, until `Copter` is requested, a waypoint as a hover where copter flight took over |
///    | `ToPlane` | hover guidance on an absolute attitude: wings level, view pitch −tilt, heading held, thrust the larger of [`forward_thrust`](TransitionConfig::forward_thrust) and the hover thrust when it began; a [`transition`](AttitudeSetpoint::transition) ramp |
///    | `Plane` | plane guidance, on the command's input |
///    | `ToCopter` | plane guidance on an absolute attitude: wings level, pitch π/2 − tilt, [`back_thrust`](TransitionConfig::back_thrust) raised while sinking past [`back_sink_limit_mps`](TransitionConfig::back_sink_limit_mps); a [`transition`](PlaneSetpoint::transition) ramp |
///
///    A ramp's pitch isn't held to the stabilizer's limits (hover tilt, plane pitch), which
///    would stop it short of completing.
///
/// 4. On a handoff (`ToPlane` → `Plane`, `ToCopter` or `Plane` → `Copter`) the plane guidance is primed,
///    the hover guidance takes over in flight, keeping the wind and the known ground and
///    reading airborne even if the vehicle lies on its belly, and thrust blends from its last value over
///    [`handoff_s`](TransitionConfig::handoff_s) ([`ThrustHandoff`]).
/// 5. After the handoff into `Plane`, stick throttle (attitude or rate sticks) is held at
///    least at the plane's [`cruise_thrust`](PlaneGuidanceConfig::cruise_thrust) until the
///    stick reaches it: the forward ramp flies a fixed thrust and ignores the stick, so a stick
///    left low would otherwise cut thrust as the wing takes over. Offboard thrust is flown as
///    given.
///
/// Pair it with a [`TailsitterStabilizer`](crate::stabilizers::vtol::TailsitterStabilizer),
/// which flies each setpoint on the matching side. Params chain the parts' (`GUID_*`,
/// `PGUID_*`, `TRAN_*`).
///
/// # Examples
///
/// ```
/// use lapwing::guidance::vtol::{TailsitterGuidance, TailsitterGuidanceConfig};
/// use lapwing::nalgebra::UnitQuaternion;
/// use lapwing::{
///     AttitudeCommand, ControlInput, FlightMode, FlightRegime, Guidance, Setpoint, Vec3,
///     VehicleState,
/// };
///
/// let mut guidance = TailsitterGuidance::new(TailsitterGuidanceConfig::default());
/// let hover = VehicleState {
///     attitude: UnitQuaternion::from_euler_angles(0.0, core::f32::consts::FRAC_PI_2, 0.0),
///     ..Default::default()
/// };
/// guidance.prime(&hover);
///
/// let sticks = ControlInput::Attitude(AttitudeCommand { throttle: 0.6, ..Default::default() });
/// let high = VehicleState { position_m: Vec3::new(0.0, 0.0, 20.0), ..hover };
/// let setpoint = guidance.guide(0.01, FlightRegime::Plane, &sticks, &high);
/// assert!(matches!(setpoint, Setpoint::Attitude(_))); // the hover side flies the ramp
/// assert_eq!(guidance.flight_mode().unwrap().mode, FlightMode::ToPlane);
/// ```
pub struct TailsitterGuidance {
    config: TailsitterGuidanceConfig,
    hover: View<CopterGuidance>,
    plane: PlaneGuidance,
    transition: Transition,
    altitude_loss: AltitudeLoss,
    handoff: ThrustHandoff,
    fallback_hold: FallbackHold,
    /// The mode the last tick flew.
    mode: FlightMode,
    /// The last setpoint's thrust: where a handoff blend starts.
    last_thrust: f32,
    /// The forward ramp's thrust, set when it begins.
    forward_thrust: f32,
    /// Least stick thrust after a handoff into `Plane`, until the stick reaches it.
    throttle_floor: Option<f32>,
    /// The back ramp's sink guard raised its thrust on the last tick.
    sink_guarded: bool,
}

impl TailsitterGuidance {
    /// Guidance with `config`, in `Copter`.
    ///
    /// # Panics
    ///
    /// If `config` is invalid ([`TailsitterGuidanceConfig::validate`]).
    pub fn new(config: TailsitterGuidanceConfig) -> Self {
        if let Err(error) = config.validate() {
            panic!("invalid TailsitterGuidanceConfig: {error}");
        }
        TailsitterGuidance {
            config,
            hover: View::tailsitter(CopterGuidance::for_vtol(config.hover)),
            plane: PlaneGuidance::new(config.plane),
            transition: Transition::new(config.transition),
            altitude_loss: AltitudeLoss::new(),
            handoff: ThrustHandoff::new(config.transition.handoff_s),
            fallback_hold: FallbackHold::default(),
            mode: FlightMode::Copter,
            last_thrust: 0.0,
            forward_thrust: 0.0,
            throttle_floor: None,
            sink_guarded: false,
        }
    }

    /// This tick's step: the transition cut short if it has rolled past the limit, `Plane` given
    /// up if a forward transition has lost too much height ([`AltitudeLoss`]), else stepped. The
    /// checks come first: a sideways lean also tilts the nose from vertical, which the transition
    /// would otherwise count as progress, and a dive gains the airspeed that completes it.
    fn step(
        &mut self,
        dt: f32,
        requested: FlightRegime,
        input: &ControlInput,
        state: &VehicleState,
    ) -> TransitionStep {
        let config = &self.config.transition;
        let sank = self
            .altitude_loss
            .exceeds(dt, config, self.mode, input, state);
        let attitude = &state.attitude;
        let roll_rad = match self.mode {
            // The hover view's roll: the thrust axis leaning out of the ramp's plane.
            FlightMode::ToPlane => Some(bank_rad(&(attitude * self.hover.rotation()))),
            // The airplane's bank.
            FlightMode::ToCopter => Some(bank_rad(attitude)),
            _ => None,
        };
        let limit_rad = self.config.transition.roll_limit_rad;
        // `>` is false for NaN: an unknown attitude leaves it to the timeout.
        let rolled_over = roll_rad.is_some_and(|roll_rad| roll_rad.abs() > limit_rad)
            && !wings_level(attitude, WINGS_LEVEL_RAD.min(limit_rad));
        if rolled_over {
            self.transition.cut_short(ModeRefusal::RollError)
        } else if sank && requested == FlightRegime::Plane {
            self.transition.fall_back(ModeRefusal::AltitudeLoss)
        } else {
            self.transition.update(dt, requested, state)
        }
    }

    /// Starts the guidance taking over at a handoff, the plane's primed and the hover's in flight,
    /// and the thrust blend.
    fn hand_off(&mut self, to: FlightMode, state: &VehicleState) {
        match to {
            FlightMode::Plane => {
                self.plane.prime(state);
                self.throttle_floor = Some(self.config.plane.cruise_thrust);
            }
            _ => {
                let viewed = self.hover.view_state(state);
                self.hover.inner_mut().take_over_in_flight(&viewed);
            }
        }
        self.handoff = ThrustHandoff::new(self.config.transition.handoff_s);
        self.handoff.start(self.last_thrust);
    }

    /// `setpoint` with stick throttle held at the floor set by the handoff into `Plane`, until
    /// the stick reaches it; offboard thrust passes through.
    fn floor_stick_throttle(&mut self, setpoint: Setpoint, input: &ControlInput) -> Setpoint {
        let Some(floor) = self.throttle_floor else {
            return setpoint;
        };
        if !input.is_sticks() || setpoint.thrust() >= floor {
            self.throttle_floor = None;
            return setpoint;
        }
        setpoint.with_thrust(floor)
    }

    /// The back ramp's thrust: [`back_thrust`](TransitionConfig::back_thrust), raised by the
    /// sink guard while sinking past its limit.
    fn back_thrust(&mut self, state: &VehicleState) -> f32 {
        let transition = &self.config.transition;
        let guarded = guard_sink(
            transition.back_thrust,
            state.velocity_mps.z,
            transition.back_sink_limit_mps,
            transition.back_sink_gain,
        );
        self.sink_guarded = guarded.is_some();
        guarded.unwrap_or(transition.back_thrust)
    }

    /// Copies the parts' configs back after a param write, so [`Configurable::config`] stays
    /// the one view of them.
    fn sync_config(&mut self) {
        self.config = TailsitterGuidanceConfig {
            hover: *self.hover.config(),
            plane: *self.plane.config(),
            transition: *self.transition.config(),
        };
    }
}

/// Whether the wing is within `within_rad` of horizontal, right side up, whatever the nose's
/// pitch: so from a hover to level flight and on into a dive, where a roll about the nose or
/// about the hover's belly each has a pitch it's undefined at.
fn wings_level(attitude: &UnitQuaternion<f32>, within_rad: f32) -> bool {
    let body_to_ned = attitude.to_rotation_matrix();
    // The down shares of the body `y` and `z` axes: the sine of the wing's tilt, positive right
    // wing down, and positive with the belly below the top.
    let (right_wing_down, belly_down) = (body_to_ned[(2, 1)], body_to_ned[(2, 2)]);
    // NaN where rounding takes the sine past 1, the wing vertical: `<` is false, so not level.
    let wing_tilt_rad = libm::asinf(right_wing_down.abs());
    belly_down > 0.0 && wing_tilt_rad < within_rad
}

/// `setpoint` marked as a transition ramp, so the stabilizer flies its pitch past the side's
/// limit to the handover.
fn transition_ramp(setpoint: Setpoint) -> Setpoint {
    match setpoint {
        Setpoint::Attitude(attitude) => Setpoint::Attitude(AttitudeSetpoint {
            transition: true,
            ..attitude
        }),
        Setpoint::Plane(plane) => Setpoint::Plane(PlaneSetpoint {
            transition: true,
            ..plane
        }),
        other => other,
    }
}

impl Guidance for TailsitterGuidance {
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
        let step = self.step(dt, requested, input, state);
        if step.handoff {
            self.hand_off(step.mode, state);
        }
        // The drag model holds in hover only, not pitched over with the wing lifting.
        let outside_hover = step.mode != FlightMode::Copter;
        self.hover
            .inner_mut()
            .set_outside_hover(outside_hover, false);
        if step.mode == FlightMode::ToPlane && self.mode != FlightMode::ToPlane {
            self.forward_thrust = self.last_thrust.max(self.config.transition.forward_thrust);
        }
        self.sink_guarded = false;
        let tilt_rad = step.tilt_target_rad.unwrap_or(0.0);

        let setpoint = match step.mode {
            FlightMode::ToPlane => {
                let ramp = ControlInput::AbsoluteAttitude(AbsoluteAttitudeCommand {
                    roll_rad: 0.0,
                    pitch_rad: -tilt_rad,
                    heading_rad: f32::NAN,
                    thrust: self.forward_thrust,
                });
                transition_ramp(self.hover.guide(dt, FlightRegime::Copter, &ramp, state))
            }
            FlightMode::Plane => {
                let setpoint = self.plane.guide(dt, FlightRegime::Plane, input, state);
                self.floor_stick_throttle(setpoint, input)
            }
            FlightMode::ToCopter => {
                let ramp = ControlInput::AbsoluteAttitude(AbsoluteAttitudeCommand {
                    roll_rad: 0.0,
                    pitch_rad: FRAC_PI_2 - tilt_rad,
                    heading_rad: f32::NAN,
                    thrust: self.back_thrust(state),
                });
                transition_ramp(self.plane.guide(dt, FlightRegime::Plane, &ramp, state))
            }
            _ => {
                let fallen_back = self.transition.fallen_back();
                let flown = self.fallback_hold.input(fallen_back, input, state);
                self.hover.guide(dt, FlightRegime::Copter, &flown, state)
            }
        };
        let setpoint = if self.handoff.active() {
            setpoint.with_thrust(self.handoff.apply(dt, setpoint.thrust()))
        } else {
            setpoint
        };
        if step.mode != FlightMode::Plane {
            self.throttle_floor = None;
        }
        self.mode = step.mode;
        self.last_thrust = setpoint.thrust();
        setpoint
    }

    /// Primes both guidances and the transition (back to `Copter`), and ends any blend.
    fn prime(&mut self, state: &VehicleState) {
        self.hover.prime(state);
        self.plane.prime(state);
        self.transition.prime(state);
        self.handoff = ThrustHandoff::new(self.config.transition.handoff_s);
        self.fallback_hold.clear();
        self.mode = FlightMode::Copter;
        self.last_thrust = 0.0;
        self.throttle_floor = None;
        self.sink_guarded = false;
    }

    /// The side that flew the last tick: hover in `Copter` and `ToPlane`, plane otherwise.
    /// `thrust` is also set while the back ramp's sink guard raises its thrust.
    fn saturation(&self) -> Saturation {
        match self.mode {
            FlightMode::Plane => self.plane.saturation(),
            FlightMode::ToCopter => {
                let saturation = self.plane.saturation();
                Saturation {
                    thrust: saturation.thrust || self.sink_guarded,
                    ..saturation
                }
            }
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

    /// Outside `Copter`. In a hover, nose up, rising air meets the wing edge on, and lifts it
    /// little.
    fn wing_may_carry(&self) -> bool {
        self.mode != FlightMode::Copter
    }
}

impl Configurable for TailsitterGuidance {
    type Config = TailsitterGuidanceConfig;

    fn config(&self) -> &TailsitterGuidanceConfig {
        &self.config
    }

    /// Validates the whole config first, then hands each part its own.
    fn set_config(&mut self, config: TailsitterGuidanceConfig) -> Result<(), InvalidConfig> {
        config.validate()?;
        self.hover.set_config(config.hover)?;
        self.plane.set_config(config.plane)?;
        self.transition.set_config(config.transition)?;
        self.config = config;
        Ok(())
    }
}

/// The parts' params, chained: hover (`GUID_*`), plane (`PGUID_*`), transition (`TRAN_*`).
impl Params for TailsitterGuidance {
    fn param_count(&self) -> usize {
        self.hover.param_count() + self.plane.param_count() + self.transition.param_count()
    }

    fn param_name(&self, index: usize) -> Option<&'static str> {
        match locate(&[&self.hover, &self.plane, &self.transition], index)? {
            (0, i) => self.hover.param_name(i),
            (1, i) => self.plane.param_name(i),
            (_, i) => self.transition.param_name(i),
        }
    }

    fn param_at(&self, index: usize) -> Option<f32> {
        match locate(&[&self.hover, &self.plane, &self.transition], index)? {
            (0, i) => self.hover.param_at(i),
            (1, i) => self.plane.param_at(i),
            (_, i) => self.transition.param_at(i),
        }
    }

    fn requires_disarmed(&self, index: usize) -> bool {
        requires_disarmed_in(&[&self.hover, &self.plane, &self.transition], index)
    }

    fn set_param_at(&mut self, index: usize, value: f32) -> Result<(), ParamError> {
        let parts: [&dyn Params; 3] = [&self.hover, &self.plane, &self.transition];
        let result = match locate(&parts, index).ok_or(ParamError::Unknown)? {
            (0, i) => self.hover.set_param_at(i, value),
            (1, i) => self.plane.set_param_at(i, value),
            (_, i) => self.transition.set_param_at(i, value),
        };
        self.sync_config();
        result
    }
}
