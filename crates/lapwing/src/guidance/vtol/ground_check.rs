//! [`GroundCheck`]: asks whether a quadplane that stopped sinking stands on the ground, by a push
//! of the lift rotors.

use crate::commanders::touchdown::DESCENDING_MPS;
use crate::controllers::{InvalidConfig, check, check_positive};
use crate::guidance::copter::CopterGuidanceConfig;
use crate::{Configurable, GRAVITY, Setpoint, VehicleState};

mod params;
#[cfg(test)]
mod tests;

/// Default [`GroundCheckConfig::push_share`].
pub const DEFAULT_GROUND_CHECK_PUSH_SHARE: f32 = 0.3;

/// Default [`GroundCheckConfig::push_s`], in s: long enough for lift rotors with up to 0.2 s of lag,
/// and not for slower ones. With 0.2 s and twice [`DEFAULT_GROUND_CHECK_MAX_RESPONSE`], 0.15 s of lag
/// disarms 25 of the sim's 96 worst lands in rising air, and with these none; the Alia 250's rotors
/// have 0.17 s. At 0.2 s of lag 373 of some 13,200 pushes in the air still read as ground, and no
/// flight disarmed: that takes two in a row and a failsafe's 1 s hold after (#1098).
pub const DEFAULT_GROUND_CHECK_PUSH_S: f32 = 0.3;

/// Default [`GroundCheckConfig::lost_push_s`], in s. A vehicle that lost its position no longer
/// leans into the wind, and in rising air its wing takes back more of a push. On the sim's lift
/// rotors with 0.3 s of lag, pushes of 0.3 s disarmed 186 of 480 lands in the air, and these none.
/// With the thrust curve wrong too, these do from 0.1 s of lag (#1123).
pub const DEFAULT_GROUND_CHECK_LOST_PUSH_S: f32 = 0.45;

/// Default [`GroundCheckConfig::still_s`], in s.
pub const DEFAULT_GROUND_CHECK_STILL_S: f32 = 0.5;

/// Default [`GroundCheckConfig::max_response`]: 0.09 m/s with the other defaults. On the sim's level
/// ground a push reads at most 0.05 of free, by the estimate's noise; in rising air, on rotors with
/// 0.05 s of lag, at least 0.24 (#1098).
pub const DEFAULT_GROUND_CHECK_MAX_RESPONSE: f32 = 0.1;

/// How many pushes in a row must leave the vehicle where it is. Not a setting: one push can meet a
/// gust that cancels it, 13 of 107 in the sim's turbulence (#1098), so fewer isn't safe.
const PUSHES: u8 = 2;

/// Settings of the push a quadplane without an airspeed tells the ground by
/// ([`QuadPlaneGuidance`](super::QuadPlaneGuidance)).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GroundCheckConfig {
    /// Thrust each push adds, as a share of
    /// [`hover_thrust`](crate::controllers::AltitudeControllerConfig::hover_thrust), in `(0, 1)`.
    /// Higher: a clearer answer, but a vehicle on the ground carries less of its weight and hops
    /// in a gust.
    pub push_share: f32,
    /// How long each push lasts, in s. Longer: slow rotors have time to answer, but a push in the
    /// air throws the vehicle higher. Positive and finite.
    pub push_s: f32,
    /// How long each push lasts instead of [`push_s`](Self::push_s) once the speed across has been
    /// unknown (NaN) in it, in s, as after the position is lost. Longer: slower rotors have time to
    /// answer, but the vehicle hops higher in gusts and is left armed more often on the ground in
    /// rising air. Raise it with [`push_s`](Self::push_s), which raises the most a push may add
    /// ([`max_response`](Self::max_response)) for this one too. Positive and finite.
    pub lost_push_s: f32,
    /// How long the vehicle is still before each push, in s. Longer: a later disarm. Positive and
    /// finite.
    pub still_s: f32,
    /// The most a push may change the climb rate for the vehicle to stand on the ground, as a
    /// share of what a push of [`push_s`](Self::push_s) gives a free vehicle with instant rotors, in
    /// `(0, 1)`. The same limit holds for the longer pushes of [`lost_push_s`](Self::lost_push_s),
    /// which move a free vehicle further. Higher:
    /// softer landing gear still reads as ground, and so do rotors too slow to lift the vehicle
    /// in [`push_s`](Self::push_s).
    pub max_response: f32,
}

impl Default for GroundCheckConfig {
    fn default() -> Self {
        GroundCheckConfig {
            push_share: DEFAULT_GROUND_CHECK_PUSH_SHARE,
            push_s: DEFAULT_GROUND_CHECK_PUSH_S,
            lost_push_s: DEFAULT_GROUND_CHECK_LOST_PUSH_S,
            still_s: DEFAULT_GROUND_CHECK_STILL_S,
            max_response: DEFAULT_GROUND_CHECK_MAX_RESPONSE,
        }
    }
}

impl GroundCheckConfig {
    /// `Ok` when the shares are in `(0, 1)` and the times positive and finite.
    ///
    /// # Errors
    ///
    /// [`InvalidConfig`] naming the first field out of range.
    ///
    /// # Examples
    ///
    /// ```
    /// use lapwing::guidance::vtol::GroundCheckConfig;
    ///
    /// assert!(GroundCheckConfig::default().validate().is_ok());
    /// let lifts_off = GroundCheckConfig { push_share: 1.0, ..Default::default() };
    /// assert!(lifts_off.validate().is_err());
    /// ```
    pub fn validate(&self) -> Result<(), InvalidConfig> {
        check_share("push_share", self.push_share)?;
        check_positive("push_s", self.push_s)?;
        check_positive("lost_push_s", self.lost_push_s)?;
        check_positive("still_s", self.still_s)?;
        check_share("max_response", self.max_response)
    }

    /// The climb rate a push may add to a vehicle on the ground, in m/s: `max_response` of what one
    /// of `push_s` adds to a free one.
    fn most_rise_mps(&self) -> f32 {
        let free_rise_mps = self.push_share * GRAVITY * self.push_s;
        self.max_response * free_rise_mps
    }
}

/// `Ok` when `value` is in `(0, 1)`.
fn check_share(field: &'static str, value: f32) -> Result<(), InvalidConfig> {
    check(field, value > 0.0 && value < 1.0, "in (0, 1)")
}

/// What the check does this tick.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Phase {
    /// Waiting for the vehicle to be still, as it has been for `still_s`.
    Waiting { still_s: f32 },
    /// Pushing for `pushed_s` now, at `thrust`, from a climb rate of `from_mps`; `lost` once the
    /// speed across has been unknown in this push.
    Pushing {
        pushed_s: f32,
        thrust: f32,
        from_mps: f32,
        lost: bool,
    },
}

impl Default for Phase {
    fn default() -> Self {
        Phase::Waiting { still_s: 0.0 }
    }
}

/// Tells a quadplane that stopped sinking on a land whether it stands on the ground.
///
/// In rising air the wing can hold the vehicle still with its lift rotors stopped, which looks just
/// like standing on the ground. So the check pushes: each time the vehicle has been still for
/// [`still_s`](GroundCheckConfig::still_s), the rotors add
/// [`push_share`](GroundCheckConfig::push_share) of hover thrust for
/// [`push_s`](GroundCheckConfig::push_s). A vehicle held up by the air rises; one on the ground is
/// still held down by the rest of its weight. It stands on the ground once [`PUSHES`] in a row
/// haven't moved it, until it clearly moves.
///
/// A vehicle known to move across isn't standing. A speed across it doesn't know (NaN, as once the
/// position is lost) says neither, so the pushes alone answer, each lasting
/// [`lost_push_s`](GroundCheckConfig::lost_push_s): one held up by the air still rises, and one on
/// the ground can still disarm (#1123).
///
/// It answers "not on the ground" whenever it can't tell: an unknown climb rate, no thrust left to
/// push with.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct GroundCheck {
    config: GroundCheckConfig,
    phase: Phase,
    /// How many pushes in a row haven't moved the vehicle.
    unmoved: u8,
}

impl GroundCheck {
    /// Nothing checked yet, with `config` (validated by the caller).
    pub(crate) fn new(config: GroundCheckConfig) -> Self {
        GroundCheck {
            config,
            phase: Phase::default(),
            unmoved: 0,
        }
    }

    /// Forgets the answer, and any push under way: call whenever the vehicle isn't landing on an
    /// unknown airspeed.
    pub(super) fn reset(&mut self) {
        *self = Self::new(self.config);
    }

    /// Whether the pushes so far say the vehicle stands on the ground.
    pub(super) fn on_ground(&self) -> bool {
        self.unmoved >= PUSHES
    }

    /// One tick of a land: `setpoint` with the push added, if there is one. `hover` is the config
    /// of the guidance flying the land, for its hover thrust and what counts as still.
    pub(super) fn update(
        &mut self,
        dt: f32,
        setpoint: Setpoint,
        hover: &CopterGuidanceConfig,
        state: &VehicleState,
    ) -> Setpoint {
        let climb_mps = state.velocity_mps.z;
        let across_mps = state.velocity_mps.xy().norm();
        // `>=` is false for a NaN speed: an unknown speed across doesn't show it moving.
        let moving_across = across_mps >= hover.ground.max_horizontal_mps;
        // `<` is false for a NaN climb rate: nothing is known to stand still at one.
        let stands = !moving_across && climb_mps.abs() < DESCENDING_MPS;
        // Read only once it stands, so not moving across.
        let still = climb_mps.abs() < hover.ground.touchdown.stopped_mps;
        match self.phase {
            Phase::Waiting { .. } if !stands => self.reset(),
            Phase::Waiting { .. } if self.on_ground() => {}
            // A jolt, as from the gear a push let go of: wait again, but what the pushes said holds.
            Phase::Waiting { .. } if !still => self.phase = Phase::default(),
            Phase::Waiting { still_s } if still_s + dt < self.config.still_s => {
                self.phase = Phase::Waiting {
                    still_s: still_s + dt,
                };
            }
            Phase::Waiting { .. } => {
                let thrust =
                    setpoint.thrust() + self.config.push_share * hover.altitude.hover_thrust;
                // Cut short by full thrust, a push would hardly move a vehicle in the air either.
                if thrust <= 1.0 {
                    self.phase = Phase::Pushing {
                        pushed_s: 0.0,
                        thrust,
                        from_mps: climb_mps,
                        lost: across_mps.is_nan(),
                    };
                    return setpoint.with_thrust(thrust);
                }
            }
            Phase::Pushing {
                pushed_s,
                thrust,
                from_mps,
                lost,
            } => {
                let pushed_s = pushed_s + dt;
                let lost = lost || across_mps.is_nan();
                let push_s = if lost {
                    self.config.lost_push_s
                } else {
                    self.config.push_s
                };
                let rise_mps = climb_mps - from_mps;
                let unmoved = !moving_across && rise_mps.abs() <= self.config.most_rise_mps();
                if pushed_s < push_s {
                    self.phase = Phase::Pushing {
                        pushed_s,
                        thrust,
                        from_mps,
                        lost,
                    };
                    return setpoint.with_thrust(thrust);
                }
                self.unmoved = if unmoved { self.unmoved + 1 } else { 0 };
                self.phase = Phase::default();
            }
        }
        setpoint
    }
}

impl Configurable for GroundCheck {
    type Config = GroundCheckConfig;

    fn config(&self) -> &GroundCheckConfig {
        &self.config
    }

    /// Validates with [`GroundCheckConfig::validate`]. A push under way goes on at its thrust.
    fn set_config(&mut self, config: GroundCheckConfig) -> Result<(), InvalidConfig> {
        config.validate()?;
        self.config = config;
        Ok(())
    }
}
