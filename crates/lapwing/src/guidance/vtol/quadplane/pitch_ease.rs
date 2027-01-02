//! Eases the plane side's pitch in as the wing takes over from the lift rotors.

#[cfg(test)]
mod tests;

/// Brings the pitch a quadplane's plane flight asks for in from the pitch flown, over a fixed time.
///
/// The forward transition holds the pitch near level while the lift rotors carry the vehicle; the
/// wing alone needs more. Asked for at once, that swings the nose: the sim Alia's at 17°/s from
/// 50 m/s, and 13°/s eased in over 1 s (#1152).
///
/// `pitch = from + (demanded − from) · elapsed / duration`, nose up positive, until `duration`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) struct PitchEase {
    duration_s: f32,
    from_rad: f32,
    elapsed_s: f32,
}

impl PitchEase {
    /// Starts easing from the pitch flown, `from_rad` (NaN counts as level), over `duration_s`;
    /// 0 passes the demanded pitch straight through.
    pub(super) fn new(duration_s: f32, from_rad: f32) -> Self {
        PitchEase {
            duration_s,
            from_rad: if from_rad.is_finite() { from_rad } else { 0.0 },
            elapsed_s: 0.0,
        }
    }

    /// This tick's pitch on the way to `demanded_rad`, both nose up.
    pub(super) fn apply(&mut self, dt: f32, demanded_rad: f32) -> f32 {
        if self.elapsed_s >= self.duration_s {
            return demanded_rad;
        }
        self.elapsed_s += dt;
        let share = (self.elapsed_s / self.duration_s).min(1.0);
        self.from_rad + (demanded_rad - self.from_rad) * share
    }
}
