//! The waypoint tilt moved, rather than stepped, from one lateral loop run's to the next.

use crate::Vec2;
use crate::math::all_finite;

/// Moves waypoint flight's roll/pitch in a straight line from the tilt it flew to each new
/// lateral loop run's, over a ramp time, instead of stepping to it. The lateral loop runs every
/// few ticks; a tilt that steps when it does reaches the attitude loop's angle D, which acts on
/// the angle error, as a one-tick kick in the rate it asks for, pinning the moments at a new
/// leg (#970).
///
/// The first run after a [`reset`](Self::reset) ramps from the tilt
/// [`start_from`](Self::start_from) gave, or passes at once without one.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct TiltRamp {
    /// Roll/pitch in radians the ramp started from.
    from_rad: Vec2,
    /// Roll/pitch in radians the ramp ends at: the lateral loop's last run's.
    to_rad: Vec2,
    /// Seconds since the ramp started.
    elapsed_s: f32,
    /// Roll/pitch in radians last flown; empty after a reset.
    flown_rad: Option<Vec2>,
}

impl TiltRamp {
    /// Whether no tilt has been flown, or given by [`start_from`](Self::start_from), since a
    /// reset.
    pub(crate) fn is_fresh(&self) -> bool {
        self.flown_rad.is_none()
    }

    /// Takes `flown_rad` as the roll/pitch in radians last flown, so the next ramp starts from
    /// it. A non-finite tilt is ignored.
    pub(crate) fn start_from(&mut self, flown_rad: Vec2) {
        if all_finite(&flown_rad) {
            self.flown_rad = Some(flown_rad);
        }
    }

    /// Starts a ramp to `to_rad` from the tilt last flown, or from `to_rad` itself when none
    /// has been since a reset.
    pub(crate) fn start(&mut self, to_rad: Vec2) {
        self.from_rad = self.flown_rad.unwrap_or(to_rad);
        self.to_rad = to_rad;
        self.elapsed_s = 0.0;
    }

    /// The roll/pitch in radians to fly `dt` seconds on: `ramp_s` seconds after the ramp
    /// started it reaches its end and holds there. A `ramp_s` of 0 (or less, or NaN) is at the
    /// end at once.
    pub(crate) fn step(&mut self, dt: f32, ramp_s: f32) -> Vec2 {
        self.elapsed_s += dt;
        // `>` is false for NaN: an invalid ramp time steps.
        let share = if ramp_s > 0.0 {
            (self.elapsed_s / ramp_s).min(1.0)
        } else {
            1.0
        };
        let flown_rad = self.from_rad + (self.to_rad - self.from_rad) * share;
        self.flown_rad = Some(flown_rad);
        flown_rad
    }

    /// Forgets the flown tilt: the next ramp starts at its end.
    pub(crate) fn reset(&mut self) {
        *self = Self::default();
    }
}

#[cfg(test)]
mod tests {
    use approx::assert_relative_eq;

    use super::*;

    const DT_S: f32 = 0.004;

    /// A ramp moves a straight-line share of the way each tick and holds at its end; a second
    /// ramp starts where the first left the tilt, partway or not.
    #[test]
    fn moves_in_a_straight_line_to_each_new_tilt() {
        let mut ramp = TiltRamp::default();
        ramp.start(Vec2::new(0.1, 0.0));
        // First run since the reset: at its end at once.
        assert_relative_eq!(ramp.step(DT_S, 0.02), Vec2::new(0.1, 0.0));

        ramp.start(Vec2::new(0.1, -0.2));
        // (tick, expected tilt): a fifth of the way per 4 ms tick of a 20 ms ramp, then held.
        let expected = [
            Vec2::new(0.1, -0.04),
            Vec2::new(0.1, -0.08),
            Vec2::new(0.1, -0.12),
            Vec2::new(0.1, -0.16),
            Vec2::new(0.1, -0.2),
            Vec2::new(0.1, -0.2),
        ];
        for tilt in expected {
            assert_relative_eq!(ramp.step(DT_S, 0.02), tilt, epsilon = 1e-6);
        }

        // Restarted two ticks into a ramp, the next starts from where it was.
        ramp.start(Vec2::new(0.3, -0.2));
        ramp.step(DT_S, 0.02);
        ramp.step(DT_S, 0.02);
        ramp.start(Vec2::zeros());
        assert_relative_eq!(
            ramp.step(DT_S, 0.02),
            Vec2::new(0.18, -0.2) * 0.8,
            epsilon = 1e-6
        );
    }

    /// A ramp time of 0, negative, or NaN is at the end at once.
    #[test]
    fn a_ramp_time_of_zero_or_invalid_steps() {
        for ramp_s in [0.0, -0.01, f32::NAN] {
            let mut ramp = TiltRamp::default();
            ramp.start(Vec2::zeros());
            ramp.step(DT_S, ramp_s);
            ramp.start(Vec2::new(0.2, 0.1));
            assert_relative_eq!(ramp.step(DT_S, ramp_s), Vec2::new(0.2, 0.1));
        }
    }

    /// After a reset there is no flown tilt to ramp from: the next run is at its end at once.
    #[test]
    fn a_reset_ramp_starts_at_its_end() {
        let mut ramp = TiltRamp::default();
        ramp.start(Vec2::new(0.3, 0.0));
        ramp.step(DT_S, 0.02);
        assert!(!ramp.is_fresh());
        ramp.reset();
        assert!(ramp.is_fresh());
        ramp.start(Vec2::new(-0.1, 0.0));
        assert_relative_eq!(ramp.step(DT_S, 0.02), Vec2::new(-0.1, 0.0));
    }

    /// A tilt given after a reset is ramped from like a flown one; a non-finite one is ignored,
    /// leaving the ramp fresh.
    #[test]
    fn ramps_from_a_given_tilt() {
        let mut ramp = TiltRamp::default();
        ramp.start_from(Vec2::new(0.1, 0.0));
        assert!(!ramp.is_fresh());
        ramp.start(Vec2::new(0.6, 0.0));
        assert_relative_eq!(ramp.step(DT_S, 0.02), Vec2::new(0.2, 0.0), epsilon = 1e-6);

        for invalid in [
            Vec2::new(f32::NAN, 0.0),
            Vec2::new(0.0, f32::INFINITY),
            Vec2::new(f32::NEG_INFINITY, 0.0),
        ] {
            let mut ramp = TiltRamp::default();
            ramp.start_from(invalid);
            assert!(ramp.is_fresh(), "{invalid:?}");
            ramp.start(Vec2::new(0.6, 0.0));
            assert_relative_eq!(ramp.step(DT_S, 0.02), Vec2::new(0.6, 0.0));
        }
    }
}
