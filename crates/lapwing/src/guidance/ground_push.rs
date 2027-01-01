//! [`GroundPush`]: asks whether a vehicle that stopped sinking stands on the ground, by pushing it
//! up with a little thrust. In the air it rises; on the ground the rest of its weight holds it.
//!
//! The cycle only: who uses it says what counts as standing and still
//! ([`GroundCheck`](super::vtol::GroundCheckConfig) for a quadplane without an airspeed).

use crate::controllers::{InvalidConfig, check};
use crate::{GRAVITY, Setpoint};

/// How many pushes in a row must leave the vehicle where it is. Not a setting: one push can meet a
/// gust that cancels it, 13 of 107 in the sim's turbulence (#1098), so fewer isn't safe.
const PUSHES: u8 = 2;

/// What a push does, from its user's config.
#[derive(Debug, Clone, Copy)]
pub(super) struct Push {
    /// Thrust it adds, normalized.
    pub(super) thrust: f32,
    /// How long the vehicle is still before it, in s.
    pub(super) still_s: f32,
    /// How long it lasts, in s.
    pub(super) push_s: f32,
    /// How long it lasts instead once the speed across has been unknown in it, in s.
    pub(super) lost_push_s: f32,
    /// The most it may change the climb rate of a vehicle on the ground, in m/s.
    pub(super) most_rise_mps: f32,
}

/// How the vehicle stands this tick, as its user reads it.
#[derive(Debug, Clone, Copy)]
pub(super) struct Footing {
    /// Climb rate, in m/s, up positive.
    pub(super) climb_mps: f32,
    /// It may be standing on the ground: once it isn't, what the pushes said is forgotten.
    pub(super) stands: bool,
    /// It is still enough to push. Read only while it stands.
    pub(super) still: bool,
    /// It is known to move across, so a push that doesn't lift it says nothing.
    pub(super) moving_across: bool,
    /// Its speed across is unknown.
    pub(super) lost: bool,
}

/// `Ok` when `value` is in `(0, 1)`.
pub(super) fn check_share(field: &'static str, value: f32) -> Result<(), InvalidConfig> {
    check(field, value > 0.0 && value < 1.0, "in (0, 1)")
}

/// The climb rate, in m/s, that a push of `share` of hover thrust for `push_s` gives a free vehicle
/// whose rotors answer at once.
pub(super) fn free_rise_mps(share: f32, push_s: f32) -> f32 {
    share * GRAVITY * push_s
}

/// What the cycle does this tick.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) enum Phase {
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

/// The push cycle: each time the vehicle has been still for a while, a push. It stands on the
/// ground once [`PUSHES`] in a row haven't moved it, until it clearly moves.
///
/// It answers "not on the ground" whenever it can't tell: an unknown climb rate, no thrust left to
/// push with.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub(super) struct GroundPush {
    pub(super) phase: Phase,
    /// How many pushes in a row haven't moved the vehicle.
    unmoved: u8,
}

impl GroundPush {
    /// Whether the pushes so far say the vehicle stands on the ground.
    pub(super) fn on_ground(&self) -> bool {
        self.unmoved >= PUSHES
    }

    /// One tick: `setpoint` with `push` added, if there is one.
    pub(super) fn update(
        &mut self,
        dt: f32,
        setpoint: Setpoint,
        push: &Push,
        footing: &Footing,
    ) -> Setpoint {
        let climb_mps = footing.climb_mps;
        match self.phase {
            Phase::Waiting { .. } if !footing.stands => *self = Self::default(),
            Phase::Waiting { .. } if self.on_ground() => {}
            // A jolt, as from the gear a push let go of: wait again, but what the pushes said holds.
            Phase::Waiting { .. } if !footing.still => self.phase = Phase::default(),
            Phase::Waiting { still_s } if still_s + dt < push.still_s => {
                self.phase = Phase::Waiting {
                    still_s: still_s + dt,
                };
            }
            Phase::Waiting { .. } => {
                let thrust = setpoint.thrust() + push.thrust;
                // Cut short by full thrust, a push would hardly move a vehicle in the air either.
                if thrust <= 1.0 {
                    self.phase = Phase::Pushing {
                        pushed_s: 0.0,
                        thrust,
                        from_mps: climb_mps,
                        lost: footing.lost,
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
                let lost = lost || footing.lost;
                let push_s = if lost { push.lost_push_s } else { push.push_s };
                let rise_mps = climb_mps - from_mps;
                // `<=` is false for a NaN climb rate.
                let unmoved = !footing.moving_across && rise_mps.abs() <= push.most_rise_mps;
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
