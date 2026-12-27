//! [`SimClock`]: how many simulator seconds pass per second of the loop's own clock, so each
//! tick's `dt` can cover the physics it steers.

use std::collections::VecDeque;

#[cfg(test)]
mod tests;

/// The trailing span of loop time the ratio is measured over. Shorter follows a change in the
/// host's pace sooner but reads each uneven simulator step louder. At 1 s, X-Plane's loop
/// clock stayed within 1.1% of its simulator's over every 5 s of a descent lap (#789). On the
/// sim, a GNSS route held its horizontal estimate with RealFlight's measured step jitter at
/// 1.3 times the loop's pace, with windows from 0.5 to 2 s alike (#874).
const WINDOW_S: f64 = 1.0;

/// Below this share of the window spanned (after starting, a pause, or a jump), the ratio reads
/// 1: a few ticks with one long simulator step among them would read far off.
const MIN_SPAN_SHARE: f64 = 0.5;

/// A simulator-time step between two readings past this, or backward, is a reset, a
/// relocation, or a restart, not time passing: the window starts over.
const MAX_STEP_S: f32 = 1.0;

/// The ratio's bounds, past which a stray reading is taken for a fault rather than a host. They
/// clear the measured hosts: X-Plane 1.04–1.20 over 5 s windows (#789), a slow RealFlight host
/// up to 1.5 over 6 s, and RealFlight's display lock at 60 Hz under a 250 Hz loop, 4.2 (#438).
/// On the sim a GNSS route held its estimate at 4.2 (#874).
const MIN_RATIO: f32 = 0.5;
const MAX_RATIO: f32 = 5.0;

/// Simulator seconds per loop second over the last second of the loop's clock.
///
/// A simulator such as RealFlight or X-Plane runs its physics on its own clock, whatever pace
/// the flight loop keeps. When the loop falls behind (a slow host ticking at 190 Hz under a
/// 250 Hz loop) or the simulator runs ahead (X-Plane steps further than a long frame took),
/// each tick's nominal `dt` covers less physics than happened, and everything integrating
/// `dt` falls behind: an estimator undercounts every turn. Fed the simulator's time and the
/// loop's own time (its ticks times the nominal period) before each tick, `SimClock` reads how
/// far the simulator moved over the last second of loop time; the runner multiplies the
/// nominal `dt` by it ([`RealTimeRunner::run_on_sim_clock`](super::RealTimeRunner::run_on_sim_clock)).
///
/// It reads 1 (the nominal `dt`) until the window spans half its length (half a second): after
/// starting, after a reading with no simulator time (paused, silent: the clock stood still, so a
/// window across it would read near 0), and after a jump in simulator time (backward, or more
/// than 1 s forward). It stays within [0.5, 5]. [`with_window_s`](Self::with_window_s) measures
/// over a longer span, for a simulator clock too coarse for a second's.
///
/// Simulator times are `f32`, as both simulators report them: after 18 hours, a step of
/// 8 ms moves a 1 s window's ratio under 1%.
///
/// # Examples
///
/// ```
/// use lapwing_sitl::runner::SimClock;
///
/// // A host ticking a 250 Hz loop at 192 Hz: each tick, 4 ms of loop time and 5.2 ms of
/// // simulator time.
/// let mut clock = SimClock::new();
/// for tick in 0..300 {
///     clock.observe(Some(100.0 + 0.0052 * tick as f32), 0.004 * f64::from(tick));
/// }
/// assert!((clock.ratio() - 1.3).abs() < 0.01);
/// ```
#[derive(Debug, Clone)]
pub struct SimClock {
    /// (simulator time in s, loop time in s), oldest first.
    readings: VecDeque<(f32, f64)>,
    /// The trailing span of loop time measured over, in s.
    window_s: f64,
}

impl Default for SimClock {
    fn default() -> Self {
        Self::new()
    }
}

impl SimClock {
    /// A clock reading 1, measuring over the last second of loop time.
    pub fn new() -> Self {
        Self::with_window_s(WINDOW_S)
    }

    /// A clock reading 1, measuring over the last `window_s` of loop time, and reading 1 until
    /// its readings span half that. Longer reads a coarse simulator clock closer (an `f32` time
    /// steps 62.5 ms past 6 days) and follows a change of pace later.
    ///
    /// # Panics
    ///
    /// If `window_s` isn't positive and finite.
    ///
    /// # Examples
    ///
    /// ```
    /// use lapwing_sitl::runner::SimClock;
    ///
    /// // A simulator 6.8 days up, its `f32` time in 62.5 ms steps, at real time, read every
    /// // 4 ms for 20 s: a 10 s window reads it within 0.7%.
    /// let mut clock = SimClock::with_window_s(10.0);
    /// for tick in 0..5_000 {
    ///     let loop_s = 0.004 * f64::from(tick);
    ///     clock.observe(Some((590_000.0 + loop_s) as f32), loop_s);
    /// }
    /// assert!((clock.ratio() - 1.0).abs() < 0.007);
    /// ```
    pub fn with_window_s(window_s: f64) -> Self {
        assert!(
            window_s.is_finite() && window_s > 0.0,
            "SimClock window must be positive, got {window_s}"
        );
        SimClock {
            readings: VecDeque::new(),
            window_s,
        }
    }

    /// Adds a reading: the simulator's time, or `None` when it has none to give (paused, or no
    /// state yet), and the loop's own time at the same tick, both in s. `None`, a non-finite
    /// simulator time, or a jump in it starts the window over.
    pub fn observe(&mut self, sim_time_s: Option<f32>, loop_time_s: f64) {
        let Some(sim_time_s) = sim_time_s.filter(|s| s.is_finite()) else {
            self.restart();
            return;
        };
        if let Some(&(last_s, _)) = self.readings.back() {
            let step_s = sim_time_s - last_s;
            if !(0.0..=MAX_STEP_S).contains(&step_s) {
                self.restart();
            }
        }
        while self
            .readings
            .front()
            .is_some_and(|&(_, at_s)| loop_time_s - at_s > self.window_s)
        {
            self.readings.pop_front();
        }
        self.readings.push_back((sim_time_s, loop_time_s));
    }

    /// Starts the window over.
    fn restart(&mut self) {
        self.readings.clear();
    }

    /// Simulator seconds per loop second over the window, or 1 (see [`SimClock`]).
    pub fn ratio(&self) -> f32 {
        let (Some(&(first_s, first_at_s)), Some(&(last_s, last_at_s))) =
            (self.readings.front(), self.readings.back())
        else {
            return 1.0;
        };
        let loop_span_s = last_at_s - first_at_s;
        if loop_span_s < self.window_s * MIN_SPAN_SHARE {
            return 1.0;
        }
        let sim_span_s = f64::from(last_s - first_s);
        ((sim_span_s / loop_span_s) as f32).clamp(MIN_RATIO, MAX_RATIO)
    }
}
