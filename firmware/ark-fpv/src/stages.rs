//! Times the stages of each flight-loop tick (#322), for the link's stage timing request
//! (`lapwing_link::diagnostics::StageTiming`).
//!
//! A tick runs, in order:
//!
//! | Stage | From | To |
//! |---|---|---|
//! | `Wait` | the IMU read that completed the tick's sample | `flight_step`'s start |
//! | `Link` | `flight_step`'s start | the end of `guard_estimate`, `poll_link`, the tick's `dt`, and the autotune's `serve` |
//! | `Estimate` | inside the step: the state source's `state` ([`Timed`]) | |
//! | ↳ parts | inside `Estimate`: each part of the estimator's update ([`PartTimed`]) | |
//! | `Control` | the step's start | its end, less `Estimate` and `Telemetry` |
//! | `Telemetry` | inside the step: the publisher's `publish` ([`Timed`]) | |
//!
//! The tick is timed from the same read to after the step, as `MAX_TICK_CYCLES` is, so the
//! longest tick's stages add up to it less two untimed gaps: from the autotune's end to the
//! step's start (`elapsed` since the last tick), and from the step's end to the tick's
//! (`sd_log::set_armed` and the tick count). An autotune's slices of work land in two stages: a
//! probe fitting its window runs in the stabilizer, so in `Control`
//! (`AUTOTUNE_FIT_ROWS_PER_TICK`), and the supervisor's design of an angle loop in `Link`
//! (`AUTOTUNE_WALKS_PER_UPDATE`). Under `hil` the host's frames start the ticks, not an IMU read: `Wait` is
//! 0 and the tick runs from `flight_step`'s start; a poll with no frame waiting steps nothing and
//! isn't timed.
//!
//! The estimator's parts ([`EstimatePart`]) split `Estimate`: each is the time from the end of
//! the part before it (or the update's start) to its own end, so the parts in a tick add up to
//! the update. `Estimate` less them (`Sensors`) is the rest of the state source's `state`: the
//! sensor reads, `Fused`'s sensor stats, and the [`Timed`] and [`PartTimed`] bookkeeping. A part
//! runs only on the ticks that need it (a GNSS fuse on a new solution), so its mean is per run,
//! not per tick. An IMU read that preempts the update lands in the part it interrupts, so a
//! part's longest run can include one.

use core::ops::{Deref, DerefMut};
use core::time::Duration;

use cortex_m::peripheral::DWT;
use lapwing::estimation::fusion_nav::{EstimatePart, FusionNav};
use lapwing::estimation::{Estimator, EstimatorHealth, SensorFrame};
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

/// Parts of an estimator update, one slot each: start, predict, baro, mag, GNSS position, GNSS
/// velocity, output. Each runs at most once an update; the fuses run in the order the estimator
/// picks them.
pub const PARTS: usize = 7;

/// Each part's cycles in one update, by slot; `None` for a part that didn't run.
pub type PartCycles = [Option<u32>; PARTS];

/// The board's estimator with its update timed part by part
/// ([`FusionNav::estimate_with`]). Derefs to the estimator.
pub struct PartTimed {
    inner: FusionNav,
    last: PartCycles,
}

impl PartTimed {
    pub const fn new(inner: FusionNav) -> Self {
        Self {
            inner,
            last: [None; PARTS],
        }
    }

    /// DWT cycles of each part in the last update.
    pub fn last_cycles(&self) -> &PartCycles {
        &self.last
    }
}

impl Deref for PartTimed {
    type Target = FusionNav;

    fn deref(&self) -> &FusionNav {
        &self.inner
    }
}

impl Estimator for PartTimed {
    fn estimate(&mut self, dt: Duration, frame: &SensorFrame) -> VehicleState {
        let mut last = [None; PARTS];
        let mut mark = DWT::cycle_count();
        let state = self.inner.estimate_with(dt, frame, &mut |part| {
            let now = DWT::cycle_count();
            last[part_index(part)] = Some(now.wrapping_sub(mark));
            mark = now;
        });
        self.last = last;
        state
    }

    fn health(&self) -> EstimatorHealth {
        self.inner.health()
    }
}

/// `part`'s slot in [`PartCycles`].
const fn part_index(part: EstimatePart) -> usize {
    match part {
        EstimatePart::Start => 0,
        EstimatePart::Predict => 1,
        EstimatePart::Baro => 2,
        EstimatePart::Mag => 3,
        EstimatePart::GnssPosition => 4,
        EstimatePart::GnssVelocity => 5,
        EstimatePart::Output => 6,
    }
}

/// One stage's cycles since boot or the last reset.
#[derive(Clone, Copy)]
struct StageStat {
    sum_cycles: u64,
    max_cycles: u32,
    in_worst_cycles: u32,
}

/// One estimator part's cycles since boot or the last reset, over the ticks it ran.
#[derive(Clone, Copy)]
struct PartStat {
    runs: u32,
    sum_cycles: u64,
    max_cycles: u32,
    in_worst_cycles: u32,
}

/// Each stage's and estimator part's cycles since boot or the last reset, and their split of
/// the longest tick. Kept by `flight_step` and read by its own poll of the link, so it needs no
/// atomics.
pub struct StageStats {
    ticks: u32,
    worst_tick_cycles: u32,
    stages: [StageStat; STAGES],
    parts: [PartStat; PARTS],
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
            parts: [PartStat {
                runs: 0,
                sum_cycles: 0,
                max_cycles: 0,
                in_worst_cycles: 0,
            }; PARTS],
        }
    }

    /// Adds a tick of `tick_cycles` whose stages took `cycles`, in tick order, and whose estimator
    /// update's parts took `parts`.
    pub fn record(&mut self, tick_cycles: u32, cycles: [u32; STAGES], parts: &PartCycles) {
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
        for (stat, cycles) in self.parts.iter_mut().zip(parts) {
            if let Some(cycles) = *cycles {
                stat.runs = stat.runs.saturating_add(1);
                stat.sum_cycles = stat.sum_cycles.saturating_add(u64::from(cycles));
                stat.max_cycles = stat.max_cycles.max(cycles);
            }
            if worst {
                stat.in_worst_cycles = cycles.unwrap_or(0);
            }
        }
    }
}

#[cfg(feature = "link-native")]
impl StageStats {
    /// Forgets every tick so far: the stages and the parts start over together.
    pub fn reset(&mut self) {
        *self = Self::new();
    }

    /// The link's reply: each stage's mean, longest, and its time in the longest tick, in µs, and
    /// the same for each estimator part, its mean over the ticks it ran.
    pub fn timing(&self) -> lapwing_link::diagnostics::StageTiming {
        use lapwing_link::diagnostics::{
            EstimatePartId, PartHealth, StageHealth, StageId, StageTiming,
        };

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
        const PART_IDS: [EstimatePartId; PARTS] = [
            EstimatePartId::Start,
            EstimatePartId::Predict,
            EstimatePartId::Baro,
            EstimatePartId::Mag,
            EstimatePartId::GnssPosition,
            EstimatePartId::GnssVelocity,
            EstimatePartId::Output,
        ];
        let part_row = |(part, stat): (EstimatePartId, &PartStat)| PartHealth {
            part,
            runs: stat.runs,
            mean_run_us: stat.sum_cycles as f32 / stat.runs.max(1) as f32 / CYCLES_PER_US as f32,
            max_run_us: stat.max_cycles / CYCLES_PER_US,
            in_worst_tick_us: stat.in_worst_cycles / CYCLES_PER_US,
        };
        let part_rows: [PartHealth; PARTS] =
            core::array::from_fn(|i| part_row((PART_IDS[i], &self.parts[i])));
        StageTiming {
            ticks: self.ticks,
            worst_tick_us: self.worst_tick_cycles / CYCLES_PER_US,
            // `from_array` fails the build if the stages outnumber `MAX_STAGES`, or the parts
            // `MAX_ESTIMATE_PARTS`.
            stages: lapwing_link::heapless::Vec::from_array(rows),
            estimate_parts: lapwing_link::heapless::Vec::from_array(part_rows),
        }
    }
}
