//! Times the stages of each flight-loop tick (#322), for the link's stage timing request
//! (`lapwing_link::diagnostics::StageTiming`).
//!
//! A tick runs, in order:
//!
//! | Stage | From | To |
//! |---|---|---|
//! | `Wait` | the IMU read that completed the tick's sample | `flight_step`'s start |
//! | `Link` | `flight_step`'s start | the end of `guard_estimate` and `poll_link` |
//! | `Estimate` | inside the step: the state source's `state` ([`Timed`]) | |
//! | `Control` | the step's start | its end, less `Estimate` and `Telemetry` |
//! | `Telemetry` | inside the step: the publisher's `publish` ([`Timed`]) | |
//!
//! The tick is timed from the same read to after the step, as `MAX_TICK_CYCLES` is, so the
//! longest tick's stages add up to it less two untimed gaps: from the poll's end to the step's
//! start (`dt` from the IMU's period), and from the step's end to the tick's (`sd_log::set_armed`
//! and the tick count). Under `hil` the host's frames start the ticks, not an IMU read: `Wait` is
//! 0 and the tick runs from `flight_step`'s start; a poll with no frame waiting steps nothing and
//! isn't timed.

use core::ops::{Deref, DerefMut};
use core::time::Duration;

use cortex_m::peripheral::DWT;
use lapwing::estimation::EstimatorHealth;
use lapwing::{StateSource, TelemetryPublisher, TelemetryRecord, VehicleState, params::Params};

/// Stages a tick is split into, in tick order: wait, link, estimate, control, telemetry.
pub const STAGES: usize = 5;

/// A pipeline component whose calls the flight loop makes once a step, timed: a state source's
/// `state`, a publisher's `publish`. Derefs to the component, so its own methods stay in reach.
pub struct Timed<T> {
    inner: T,
    last_cycles: u32,
}

impl<T> Timed<T> {
    pub const fn new(inner: T) -> Self {
        Self {
            inner,
            last_cycles: 0,
        }
    }

    /// DWT cycles of the last timed call.
    pub fn last_cycles(&self) -> u32 {
        self.last_cycles
    }

    fn time<R>(&mut self, call: impl FnOnce(&mut T) -> R) -> R {
        let start = DWT::cycle_count();
        let out = call(&mut self.inner);
        self.last_cycles = DWT::cycle_count().wrapping_sub(start);
        out
    }
}

impl<T> Deref for Timed<T> {
    type Target = T;

    fn deref(&self) -> &T {
        &self.inner
    }
}

impl<T> DerefMut for Timed<T> {
    fn deref_mut(&mut self) -> &mut T {
        &mut self.inner
    }
}

impl<S: StateSource> StateSource for Timed<S> {
    fn state(&mut self, dt: Duration) -> VehicleState {
        self.time(|source| source.state(dt))
    }

    fn estimator_health(&self) -> Option<EstimatorHealth> {
        self.inner.estimator_health()
    }

    fn params(&self) -> Option<&dyn Params> {
        self.inner.params()
    }

    fn params_mut(&mut self) -> Option<&mut dyn Params> {
        self.inner.params_mut()
    }
}

impl<P: TelemetryPublisher> TelemetryPublisher for Timed<P> {
    fn publish(&mut self, record: &TelemetryRecord) {
        self.time(|publisher| publisher.publish(record));
    }
}

/// One stage's cycles since boot.
#[derive(Clone, Copy)]
struct StageStat {
    sum_cycles: u64,
    max_cycles: u32,
    in_worst_cycles: u32,
}

/// Each stage's cycles since boot, and their split of the longest tick. Kept by `flight_step`
/// and read by its own poll of the link, so it needs no atomics.
pub struct StageStats {
    ticks: u32,
    worst_tick_cycles: u32,
    stages: [StageStat; STAGES],
}

impl StageStats {
    pub const fn new() -> Self {
        Self {
            ticks: 0,
            worst_tick_cycles: 0,
            stages: [StageStat {
                sum_cycles: 0,
                max_cycles: 0,
                in_worst_cycles: 0,
            }; STAGES],
        }
    }

    /// Adds a tick of `tick_cycles` whose stages took `cycles`, in tick order.
    pub fn record(&mut self, tick_cycles: u32, cycles: [u32; STAGES]) {
        self.ticks = self.ticks.saturating_add(1);
        let worst = tick_cycles > self.worst_tick_cycles;
        if worst {
            self.worst_tick_cycles = tick_cycles;
        }
        for (stat, cycles) in self.stages.iter_mut().zip(cycles) {
            stat.sum_cycles = stat.sum_cycles.saturating_add(u64::from(cycles));
            stat.max_cycles = stat.max_cycles.max(cycles);
            if worst {
                stat.in_worst_cycles = cycles;
            }
        }
    }
}

#[cfg(feature = "link-native")]
impl StageStats {
    /// The link's reply: each stage's mean, longest, and its time in the longest tick, in µs.
    pub fn timing(&self) -> lapwing_link::diagnostics::StageTiming {
        use lapwing_link::diagnostics::{StageHealth, StageId, StageTiming};

        use crate::CYCLES_PER_US;

        const IDS: [StageId; STAGES] = [
            StageId::Wait,
            StageId::Link,
            StageId::Estimate,
            StageId::Control,
            StageId::Telemetry,
        ];
        let ticks = self.ticks.max(1) as f32;
        let row = |(stage, stat): (StageId, &StageStat)| StageHealth {
            stage,
            mean_run_us: stat.sum_cycles as f32 / ticks / CYCLES_PER_US as f32,
            max_run_us: stat.max_cycles / CYCLES_PER_US,
            in_worst_tick_us: stat.in_worst_cycles / CYCLES_PER_US,
        };
        let rows: [StageHealth; STAGES] = core::array::from_fn(|i| row((IDS[i], &self.stages[i])));
        StageTiming {
            ticks: self.ticks,
            worst_tick_us: self.worst_tick_cycles / CYCLES_PER_US,
            // `from_array` fails the build if the stages outnumber `MAX_STAGES`.
            stages: lapwing_link::heapless::Vec::from_array(rows),
        }
    }
}
