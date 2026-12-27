//! Hardware in the loop, host side: what a host sends a board before it flies the board on a
//! simulated airframe, and the time each frame tells it ([`FrameClock`]).

use std::time::Duration;

use lapwing::guidance::copter::{CopterGuidance, CopterGuidanceConfig};
use lapwing::stabilizers::copter::{CopterStabilizer, CopterStabilizerConfig};
use lapwing_link::hil::{MAX_STEP_DT, MIN_STEP_DT};

use crate::recorder::{ParamChange, ParamSnapshot};
use crate::runner::SimClock;

#[cfg(test)]
mod tests;

/// The params that turn a copter board built on core's default guidance and stabilizer into
/// one flying `guidance` and `stabilizer`, the airframe the host simulates: each param whose
/// value differs, with core's default as [`ParamChange::default`] and the airframe's as
/// [`ParamChange::value`], guidance's first, each part in index order.
///
/// A HIL board (`hil` firmware) keeps no params and builds its pipeline on core's defaults, so
/// a host sends these over the link before the first frame of the simulated airframe. A config
/// field with no param can't reach the board this way: setting these on default-built parts
/// gives back `guidance` and `stabilizer` only when every field they change has one.
///
/// # Examples
///
/// ```
/// use lapwing::guidance::copter::CopterGuidanceConfig;
/// use lapwing::stabilizers::copter::CopterStabilizerConfig;
/// use lapwing_sitl::hil;
///
/// let mut stabilizer = CopterStabilizerConfig::default();
/// stabilizer.body_rate.roll_gains.p = 0.5;
///
/// let changes = hil::copter_params(CopterGuidanceConfig::default(), stabilizer);
/// assert_eq!(changes.len(), 1);
/// assert_eq!(changes[0].value, 0.5);
/// ```
pub fn copter_params(
    guidance: CopterGuidanceConfig,
    stabilizer: CopterStabilizerConfig,
) -> Vec<ParamChange> {
    let default_guidance = ParamSnapshot::of(&CopterGuidance::new(CopterGuidanceConfig::default()));
    let default_stabilizer =
        ParamSnapshot::of(&CopterStabilizer::new(CopterStabilizerConfig::default()));
    let mut changes = default_guidance.changes(&CopterGuidance::new(guidance));
    changes.extend(default_stabilizer.changes(&CopterStabilizer::new(stabilizer)));
    changes
}

/// The span RealFlight's speed against the host's clock is measured over, in s. Its clock is an
/// `f32` that steps 62.5 ms once RealFlight has been up 6 days (2^19 s). Over 10 s of even
/// frames that reads its speed within 0.7% there, 1.2% past 2^20 s (12 days), and 2.5% past
/// 2^21 s (24 days); replayed on #1009's recorded frames, late ones among them, it read
/// 0.994–1.009. Its speed held 1.000 over both of #1009's HIL runs (2 and 7 min): the
/// measure is for a RealFlight slowed by host load, where the host's clock alone would tell
/// each frame too much (25% at 0.8).
const SPEED_WINDOW_S: f64 = 10.0;

/// The `dt` each HIL frame tells the board: the simulator time between the state it carries and
/// the last frame's, so the board's estimator integrates its gyro over the time the simulator
/// flew.
///
/// A simulator that runs on its own clock (RealFlight) flies on between the host's reads: a
/// frame that comes 17 ms after the last covers 17 ms of rotation, whatever the host's grid
/// says. A board told 4 ms there misses the rest of the turn, and its estimate leans away from
/// the truth by the rate times the time it wasn't told (#1009). So a frame's time is the host's
/// clock between the two states' reads, scaled by the simulator's speed against that clock over
/// the last 10 s (a [`SimClock`] fed the host's clock, read over a long window since the
/// simulator's own clock is too coarse to time one frame). With no simulator time (`None`: a
/// vehicle at rest, paused), the speed reads 1.
///
/// The first frame tells `first_dt`. Each frame's `dt` is held within the board's
/// [`MIN_STEP_DT`] and [`MAX_STEP_DT`], so the board flies the `dt` told. A frame carrying the
/// same state as the last (no new read: a lost answer, a failed exchange) tells
/// [`MIN_STEP_DT`], not zero, which a host's `HilPlant::read` takes for a priming read, and
/// leaves the speed's measure as it was: the next new state's frame tells all the time since
/// the last.
///
/// # Examples
///
/// ```
/// use std::time::Duration;
/// use lapwing_sitl::hil::FrameClock;
///
/// let ms = Duration::from_millis;
/// let mut clock = FrameClock::new(ms(4));
/// assert_eq!(clock.dt(ms(0), Some(100.0)), ms(4)); // the first frame
/// assert_eq!(clock.dt(ms(4), Some(100.004)), ms(4));
/// // The simulator's state read 17 ms after the last: the frame tells 17 ms.
/// assert_eq!(clock.dt(ms(21), Some(100.021)), ms(17));
/// ```
#[derive(Debug, Clone)]
pub struct FrameClock {
    /// The simulator's speed against the host's clock.
    speed: SimClock,
    /// When the last frame's state was read, on the host's clock; `None` before the first.
    last_read: Option<Duration>,
    first_dt: Duration,
}

impl FrameClock {
    /// A clock whose first frame tells `first_dt`.
    pub fn new(first_dt: Duration) -> Self {
        Self {
            speed: SimClock::with_window_s(SPEED_WINDOW_S),
            last_read: None,
            first_dt,
        }
    }

    /// The `dt` of a frame carrying the state read at `read_at` on the host's clock (since any
    /// fixed start), the simulator's own time then `sim_time_s` (`None` without one).
    pub fn dt(&mut self, read_at: Duration, sim_time_s: Option<f32>) -> Duration {
        if self.last_read == Some(read_at) {
            return MIN_STEP_DT;
        }
        self.speed.observe(sim_time_s, read_at.as_secs_f64());
        let Some(last_read) = self.last_read.replace(read_at) else {
            return self.first_dt;
        };
        let host_time = read_at.saturating_sub(last_read);
        let simulator_time = host_time.mul_f64(f64::from(self.speed.ratio()));
        simulator_time.clamp(MIN_STEP_DT, MAX_STEP_DT)
    }
}
