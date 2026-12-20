//! The board's sensors as the flight loop's [`Sensors`]: each reading queued by its task, the
//! newest taken each tick; plus the counters and raw readings the diagnostics report.

use core::cell::Cell;
use core::sync::atomic::{AtomicU32, Ordering};
use core::time::Duration;

use cortex_m::peripheral::DWT;
use critical_section::Mutex;
use heapless::spsc::Consumer;
use lapwing::estimation::{BaroSample, GnssSample, ImuSample, MagSample, SensorFrame, Sensors};
use rtic_monotonics::systick::prelude::*;

use crate::Mono;

/// Tick samples queued from the IMU's interrupt; holds one fewer than this.
pub const IMU_QUEUE: usize = 3;
/// Barometer and magnetometer readings queued from their tasks; each holds one fewer. They read
/// at 50 Hz against a 250 Hz tick, so one waits at most.
pub const BARO_QUEUE: usize = 3;
pub const MAG_QUEUE: usize = 3;
/// GNSS solutions queued from their task; holds one fewer. 5 Hz against a 250 Hz tick.
pub const GNSS_QUEUE: usize = 2;

/// A GNSS solution and when its last byte arrived, so the tick that takes it adds the wait to
/// its age.
#[derive(Clone, Copy)]
pub struct GnssArrival {
    /// The solution, its age the receiver's lag up to its last byte.
    pub sample: GnssSample,
    /// [`now_ms`] as the last byte arrived.
    pub arrived_at_ms: u32,
}

/// Milliseconds since boot, wrapping after 49 days: compare with `wrapping_sub`.
pub fn now_ms() -> u32 {
    // The 1 kHz monotonic counts in a `u32`, which wraps on its own.
    Mono::now().duration_since_epoch().as_millis()
}

/// The IMU's tick samples from its interrupt, and the barometer's, magnetometer's, and GNSS
/// receiver's readings from their tasks, on the tick after each arrives. The IMU and
/// magnetometer read in the board's axes (forward along its arrow, component side up);
/// `Mounted` turns them into the airframe's.
pub struct BoardSensors {
    imu: Consumer<'static, ImuSample>,
    baro: Consumer<'static, BaroSample>,
    mag: Consumer<'static, MagSample>,
    gnss: Consumer<'static, GnssArrival>,
}

impl BoardSensors {
    pub fn new(
        imu: Consumer<'static, ImuSample>,
        baro: Consumer<'static, BaroSample>,
        mag: Consumer<'static, MagSample>,
        gnss: Consumer<'static, GnssArrival>,
    ) -> Self {
        Self {
            imu,
            baro,
            mag,
            gnss,
        }
    }
}

impl Sensors for BoardSensors {
    /// Each sensor's newest reading since the last tick, or none if none arrived (the
    /// estimator counts the IMU's gaps; the barometer, magnetometer, and GNSS receiver read
    /// slower than the tick, so most ticks have none). Older ones still queued (a tick ran late)
    /// are dropped. A GNSS solution's age grows by its wait in the queue.
    fn sample(&mut self, _dt: Duration) -> SensorFrame {
        SensorFrame {
            imu: newest(&mut self.imu),
            baro: newest(&mut self.baro),
            mag: newest(&mut self.mag),
            gnss: newest(&mut self.gnss).map(|arrival| {
                let waited_ms = now_ms().wrapping_sub(arrival.arrived_at_ms);
                GnssSample {
                    age: arrival.sample.age + Duration::from_millis(u64::from(waited_ms)),
                    ..arrival.sample
                }
            }),
        }
    }
}

/// The last item queued, emptying the queue.
fn newest<T>(queue: &mut Consumer<'static, T>) -> Option<T> {
    let mut newest = None;
    while let Some(item) = queue.dequeue() {
        newest = Some(item);
    }
    newest
}

/// A task's counters since boot, for the diagnostics' task rows, and a sensor task's bus row: a
/// sensor task's run is a read, one transaction on the bus it has alone.
pub struct TaskStats {
    runs: AtomicU32,
    errors: AtomicU32,
    /// Runs that started a period or more late; a sensor task counts each bus restart after
    /// reads failed in a row, a run that came many periods late.
    slips: AtomicU32,
    /// The longest run, in DWT cycles: for a sensor task, the bus transfer, waits for the bus
    /// included.
    max_run_cycles: AtomicU32,
    runs_last_second: AtomicU32,
    runs_at_last_second: AtomicU32,
}

impl TaskStats {
    pub const fn new() -> Self {
        Self {
            runs: AtomicU32::new(0),
            errors: AtomicU32::new(0),
            slips: AtomicU32::new(0),
            max_run_cycles: AtomicU32::new(0),
            runs_last_second: AtomicU32::new(0),
            runs_at_last_second: AtomicU32::new(0),
        }
    }

    /// Counts a run begun at DWT cycle `start`, and whether it failed (the bus, for a sensor
    /// task).
    pub fn run(&self, start: u32, ok: bool) {
        self.max_run_cycles
            .fetch_max(DWT::cycle_count().wrapping_sub(start), Ordering::Relaxed);
        self.counted(ok);
    }

    /// Counts a run whose time isn't a bus transfer's (a UART task waiting on its sender), and
    /// whether it failed.
    pub fn counted(&self, ok: bool) {
        self.runs.fetch_add(1, Ordering::Relaxed);
        if !ok {
            self.errors.fetch_add(1, Ordering::Relaxed);
        }
    }

    /// Counts a failed start, which no run counts.
    pub fn start_failed(&self) {
        self.errors.fetch_add(1, Ordering::Relaxed);
    }

    /// Counts a slip: a run that started a period or more late. A sensor task counts each
    /// restart of its bus and chip after reads failed in a row as one.
    pub fn slipped(&self) {
        self.slips.fetch_add(1, Ordering::Relaxed);
    }

    /// Stores the runs since the last call; the heartbeat calls it once a second.
    pub fn mark_second(&self) {
        let runs = self.runs();
        let last = self.runs_at_last_second.swap(runs, Ordering::Relaxed);
        self.runs_last_second
            .store(runs.wrapping_sub(last), Ordering::Relaxed);
    }

    pub fn runs(&self) -> u32 {
        self.runs.load(Ordering::Relaxed)
    }

    #[cfg(feature = "link-native")]
    pub fn errors(&self) -> u32 {
        self.errors.load(Ordering::Relaxed)
    }

    #[cfg(any(feature = "link-native", feature = "bench-bus-stall"))]
    pub fn slips(&self) -> u32 {
        self.slips.load(Ordering::Relaxed)
    }

    #[cfg(feature = "link-native")]
    pub fn max_run_cycles(&self) -> u32 {
        self.max_run_cycles.load(Ordering::Relaxed)
    }

    #[cfg(feature = "link-native")]
    pub fn runs_last_second(&self) -> u32 {
        self.runs_last_second.load(Ordering::Relaxed)
    }
}

/// A sensor's newest reading before calibration, for the diagnostics' raw-sensors reply.
pub struct RawReading<T>(Mutex<Cell<Option<T>>>);

impl<T: Copy> RawReading<T> {
    pub const fn new() -> Self {
        Self(Mutex::new(Cell::new(None)))
    }

    pub fn set(&self, reading: T) {
        critical_section::with(|cs| self.0.borrow(cs).set(Some(reading)));
    }

    #[cfg(feature = "link-native")]
    pub fn get(&self) -> Option<T> {
        critical_section::with(|cs| self.0.borrow(cs).get())
    }
}
