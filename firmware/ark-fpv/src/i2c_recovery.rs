//! Recovering a sensor's I2C bus that stopped answering: a transfer timeout, the failures that
//! call for a restart, and a bus clear that frees a slave holding SDA low.
//!
//! A slave reset or glitched mid-byte waits for clocks that never come and keeps SDA low, so
//! every transfer after fails (a busy bus, a timeout). Clocking SCL lets it shift out the rest
//! of its byte and release SDA; a START, one clock, and a STOP then end its transaction. PX4's
//! NuttX `stm32_i2c_reset` (STM32H7) does the same: SDA released, SCL pulsed while SDA reads low,
//! then a START, an SCL pulse, and a STOP, at about 50 kHz. ArduPilot's `I2CBus::clear_bus`
//! pulses SCL alone.

use cortex_m::asm;
use embassy_stm32::Peri;
use embassy_stm32::gpio::{Level, OutputOpenDrain, Pin, Speed};
use embassy_stm32::time::Hertz;

use crate::CYCLES_PER_US;

/// Fast mode, the top rate of the barometer and magnetometer.
pub const FREQUENCY: Hertz = Hertz::khz(400);

/// How long one transfer may take before it fails with a timeout, in ms: a read of either chip
/// takes under 1 ms at 400 kHz, and PX4 gives the ARK FPV's I2C transfers 10 ms
/// (`CONFIG_STM32H7_I2C_DYNTIMEO_STARTSTOP`).
pub const TRANSFER_TIMEOUT_MS: u64 = 10;

/// Reads failed in a row that restart the bus and the chip: one failure (a NACK, a glitch) is
/// skipped, three at 50 Hz (60 ms) aren't a glitch. A timeout restarts at once (see
/// [`FailureCount::restart_after`]).
pub const FAILURES_BEFORE_RESTART: u8 = 3;

/// Most SCL pulses a clear sends: a slave mid-byte needs at most 8 to finish it and a 9th for
/// its acknowledge, and PX4 allows 11.
const MAX_CLEAR_PULSES: u8 = 10;
/// Half an SCL period while clearing, in µs: 100 kHz, slow enough for any I2C slave.
const HALF_PERIOD_US: u32 = 5;
/// Half periods a clear waits for a slave stretching SCL low before a pulse, as PX4 waits about
/// 100 µs; past them the clear gives up and leaves the bus to the restart.
const MAX_STRETCH_HALF_PERIODS: u8 = 20;

/// The I2C settings both sensor buses use: [`FREQUENCY`], and a failed transfer after
/// [`TRANSFER_TIMEOUT_MS`] instead of the driver's default second.
pub fn config() -> embassy_stm32::i2c::Config {
    let mut config = embassy_stm32::i2c::Config::default();
    config.frequency = FREQUENCY;
    config.timeout = embassy_time::Duration::from_millis(TRANSFER_TIMEOUT_MS);
    config
}

/// Why a sensor task's bus session ended.
pub enum Stopped {
    /// The chip didn't answer its start.
    StartFailed,
    /// [`FAILURES_BEFORE_RESTART`] reads failed in a row.
    ReadsFailed,
}

/// Counts reads failed in a row, to say when the bus needs a restart.
#[derive(Default)]
pub struct FailureCount(u8);

impl FailureCount {
    /// Counts a read; `true` once [`FAILURES_BEFORE_RESTART`] have failed in a row, or at once
    /// when it `timed_out`.
    ///
    /// A timeout restarts at once because a transfer dropped at its timeout leaves the
    /// peripheral holding the bus (no STOP sent, BUSY set), and embassy-stm32's next transfer
    /// spins on BUSY, blocking every priority-1 task, until its own timeout: waiting for three
    /// would block for two of those 10 ms spins.
    pub fn restart_after(&mut self, ok: bool, timed_out: bool) -> bool {
        self.0 = if ok { 0 } else { self.0.saturating_add(1) };
        timed_out || self.0 >= FAILURES_BEFORE_RESTART
    }
}

/// Frees a bus whose slave holds SDA low: pulses SCL until SDA reads high (at most
/// [`MAX_CLEAR_PULSES`]), then sends a START, one SCL pulse, and a STOP. Call it with the bus's
/// I2C peripheral dropped; the pins are left to the next `I2c::new`.
///
/// Blocks for at most about 130 µs, plus up to 100 µs a pulse for a slave stretching the clock:
/// it runs only on a bus that already failed, in the lowest priority task, and a timer per 5 µs
/// half period would cost more than it waits.
pub fn clear_bus(scl: Peri<'_, impl Pin>, sda: Peri<'_, impl Pin>) {
    // Open drain, released: the bus's pull-ups hold both lines high unless a slave pulls one.
    let mut scl = OutputOpenDrain::new(scl, Level::High, Speed::Low);
    let mut sda = OutputOpenDrain::new(sda, Level::High, Speed::Low);
    half_period();
    for _ in 0..MAX_CLEAR_PULSES {
        if sda.is_high() {
            break;
        }
        scl.set_low();
        half_period();
        scl.set_high();
        if !wait_for_release(&scl) {
            return;
        }
        half_period();
    }
    // A START, a clock, then a STOP ends whatever transaction a slave thinks is open. The clock
    // keeps it from being a START straight into a STOP, a message I2C forbids (NXP UM10204,
    // "START and STOP conditions"): the IIS2MDC NACKs the transfer after one, so its restart
    // failed (#849). The pulse doesn't wait out clock stretching, as PX4's `stm32_i2c_reset`
    // doesn't: a slave stretches only while it handles a byte, and a START with no address
    // gives it none.
    sda.set_low();
    half_period();
    scl.set_low();
    half_period();
    scl.set_high();
    half_period();
    sda.set_high();
    half_period();
}

/// Waits up to [`MAX_STRETCH_HALF_PERIODS`] for a slave stretching the clock to release SCL;
/// `false` if it never does.
fn wait_for_release(scl: &OutputOpenDrain<'_>) -> bool {
    for _ in 0..MAX_STRETCH_HALF_PERIODS {
        if scl.is_high() {
            return true;
        }
        half_period();
    }
    scl.is_high()
}

fn half_period() {
    asm::delay(HALF_PERIOD_US * CYCLES_PER_US);
}

/// Reads after which `bench-bus-stall` stalls a bus: 10 s at 50 Hz.
#[cfg(feature = "bench-bus-stall")]
const STALL_AT_READ: u32 = 500;

/// `bench-bus-stall`: before read [`STALL_AT_READ`] of a bus never restarted, masks its I2C
/// event `interrupt`, so the transfer never sees its completion and times out, as a lost DMA
/// completion would. Each read times out until the restart, whose `I2c::new` unmasks it.
#[cfg(feature = "bench-bus-stall")]
pub fn stall_for_bench(
    stats: &crate::sensors::TaskStats,
    interrupt: embassy_stm32::pac::Interrupt,
) {
    if stats.reads() == STALL_AT_READ && stats.restarts() == 0 {
        cortex_m::peripheral::NVIC::mask(interrupt);
    }
}
