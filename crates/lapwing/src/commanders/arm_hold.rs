//! Holding a vehicle disarmed until arm requests stop for a while: see [`ArmHold`].

#[cfg(test)]
mod tests;

/// Default re-arm quiet after a touchdown, in s ([`EstimatorFailsafeConfig::rearm_quiet_s`],
/// [`FailsafeConfig::rearm_quiet_s`]): five passes of a companion repeating its arm request at
/// 5 Hz (`link_pilot`'s send rate), ten of the pilot's 0.1 s orders while a mission arms, so
/// neither counts as a fresh request, while an operator's arm a few seconds after the touchdown
/// does.
///
/// [`EstimatorFailsafeConfig::rearm_quiet_s`]: crate::commanders::EstimatorFailsafeConfig::rearm_quiet_s
/// [`FailsafeConfig::rearm_quiet_s`]: crate::commanders::FailsafeConfig::rearm_quiet_s
pub const DEFAULT_REARM_QUIET_S: f32 = 1.0;

/// Holds the vehicle disarmed, after a touchdown or a refused arm request, until the arm request
/// has stayed dropped for a quiet period; a request after that is a fresh one and arms.
///
/// A request while held starts the quiet over, so a companion repeating its arm request faster
/// than the quiet never re-arms the vehicle. A tick whose `dt` isn't positive and finite counts
/// no time toward the quiet.
#[derive(Debug, Clone, Default)]
pub(crate) struct ArmHold {
    held: bool,
    /// How long the request must stay dropped, in s.
    quiet_s: f32,
    /// How long the request has stayed dropped while held, in s.
    dropped_s: f32,
}

impl ArmHold {
    /// Holds the vehicle disarmed until the arm request has stayed dropped for `quiet_s`.
    pub(crate) fn start(&mut self, quiet_s: f32) {
        self.held = true;
        self.quiet_s = quiet_s;
        self.dropped_s = 0.0;
    }

    /// Whether the vehicle is held disarmed.
    pub(crate) fn is_held(&self) -> bool {
        self.held
    }

    /// Counts a tick of `dt` s with the arm request `requested` or not. Returns whether this
    /// tick's request is refused: it was made while held. A tick without one ends the hold once
    /// the request has stayed dropped for the quiet.
    pub(crate) fn update(&mut self, dt: f32, requested: bool) -> bool {
        if !self.held {
            return false;
        }
        if requested {
            self.dropped_s = 0.0;
            return true;
        }
        if dt.is_finite() && dt > 0.0 {
            self.dropped_s += dt;
        }
        if self.dropped_s >= self.quiet_s {
            self.held = false;
        }
        false
    }
}
