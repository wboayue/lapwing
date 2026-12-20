//! The IIS2MDC magnetometer on I2C4 (SCL PF14, SDA PF15, address 0x1E), read by an async task
//! over the BDMA ([spec sheet](https://github.com/wboayue/lapwing/blob/main/docs/hardware/lis2mdl.md)).

use core::sync::atomic::{AtomicBool, Ordering};

use cortex_m::peripheral::DWT;
use embassy_stm32::i2c::{self, I2c};
use embassy_stm32::peripherals::{BDMA_CH0, BDMA_CH1, I2C4, PF14, PF15};
use embassy_stm32::{Peri, bind_interrupts, dma};
use heapless::spsc::Producer;
use lapwing::Vec3;
use lapwing::estimation::MagSample;
use lapwing::nalgebra::Matrix3;
use lapwing_drivers::lis2mdl::{self, Lis2mdl, Odr};
use lapwing_drivers::{AxisMap, MagCalibration};
use rtic_monotonics::fugit::ExtU32;
use rtic_monotonics::systick::prelude::*;

use crate::Mono;
use crate::i2c_recovery::{self, FailureCount, Stopped};
use crate::sensors::{RawReading, TaskStats};

bind_interrupts!(struct Irqs {
    I2C4_EV => i2c::EventInterruptHandler<I2C4>;
    I2C4_ER => i2c::ErrorInterruptHandler<I2C4>;
    BDMA_CHANNEL0 => dma::InterruptHandler<BDMA_CH0>;
    BDMA_CHANNEL1 => dma::InterruptHandler<BDMA_CH1>;
});

/// How often the magnetometer measures.
const ODR: Odr = Odr::Hz50;
/// Readings a second, for the diagnostics.
#[cfg(feature = "link-native")]
pub const RATE_HZ: u32 = ODR.hz();
/// Wait before trying again to start a chip that didn't answer, in ms.
const RETRY_MS: u32 = 1_000;
/// Wait between setting the bus up and its first transfer, in ms: without it the first
/// transfer is NACKed at every boot, cold or after a reset, and 20 ms clears it (#132).
const BUS_SETTLE_MS: u32 = 20;

/// Which of the driver's axes (the chip's, Z negated) points forward, right, and down on the
/// ARK FPV: all of them, as PX4's `boards/ark/fpv` starts the IIS2MDC with no rotation after its
/// driver negates Z. Turning the board on the bench reads north X+, east Y−, and down Z+ (#132).
const MOUNT: AxisMap = AxisMap::IDENTITY;

/// The bare board's hard and soft iron, in the driver's axes, fitted by `fc_diag mag-cal` on
/// the bench: two runs put the hard iron within 1.1 µT of each other on every axis (#132). A
/// board mounted in a vehicle, near its motors and battery leads, needs its own fit. Applied in
/// the driver's axes, before the board's rotation in the airframe (`SENS_BOARD_ROT`), so a new
/// rotation doesn't move it.
const CALIBRATION: MagCalibration = MagCalibration {
    hard_iron_ut: Vec3::new(-27.365, -55.823, -11.705),
    soft_iron: Matrix3::new(
        0.99701, 0.04216, 0.00001, //
        0.04216, 0.98261, 0.04486, //
        0.00001, 0.04486, 1.02466,
    ),
};

/// Reads, errors, and timing, for the diagnostics.
pub static STATS: TaskStats = TaskStats::new();
/// The newest field in the driver's axes, before calibration, for `fc_diag mag-cal`.
pub static RAW: RawReading<Vec3> = RawReading::new();

/// The bus buffer the driver reads through.
pub type BusBuffer = [u8; lis2mdl::BUS_BUFFER_BYTES];

/// In SRAM4: I2C4 is served only by the BDMA, which reaches SRAM4 and no other RAM (RM0433,
/// "Bus matrix"). The section is `NOLOAD` (`memory.x`), so the bytes start undefined, which a
/// `u8` buffer the driver writes before reading doesn't mind.
#[unsafe(link_section = ".sram4")]
static mut BUS_BUFFER: BusBuffer = [0; lis2mdl::BUS_BUFFER_BYTES];
static BUS_BUFFER_TAKEN: AtomicBool = AtomicBool::new(false);

/// The bus buffer, the first time; `None` after.
pub fn take_bus_buffer() -> Option<&'static mut BusBuffer> {
    if BUS_BUFFER_TAKEN.swap(true, Ordering::Relaxed) {
        return None;
    }
    // SAFETY: the flag above hands this reference out once, so it's the only one.
    Some(unsafe { &mut *core::ptr::addr_of_mut!(BUS_BUFFER) })
}

/// The magnetometer's peripheral, pins, and DMA channels.
pub struct MagPins {
    pub i2c: Peri<'static, I2C4>,
    pub scl: Peri<'static, PF14>,
    pub sda: Peri<'static, PF15>,
    pub tx_dma: Peri<'static, BDMA_CH0>,
    pub rx_dma: Peri<'static, BDMA_CH1>,
}

/// The magnetometer task's state.
pub struct Mag {
    pub pins: MagPins,
    pub buffer: &'static mut BusBuffer,
    /// Where fields go, for [`BoardSensors`](crate::sensors::BoardSensors).
    pub samples: Producer<'static, MagSample>,
}

impl Mag {
    /// Starts the magnetometer, then reads it at [`ODR`] for as long as the board runs: each
    /// reading is kept raw for the diagnostics, then calibrated, turned into the body frame, and
    /// queued. A failed read is counted and skipped;
    /// [`FAILURES_BEFORE_RESTART`](i2c_recovery::FAILURES_BEFORE_RESTART) in a row, a timeout, or a
    /// start the chip doesn't answer, clear the bus and start the chip again (a failed start after
    /// [`RETRY_MS`]). I2C4's interrupts run at whatever NVIC priority they were given before this.
    pub async fn run(&mut self) -> ! {
        loop {
            match self.serve().await {
                Stopped::StartFailed => {
                    STATS.start_failed();
                    Mono::delay(RETRY_MS.millis()).await;
                }
                // A restart: a read that came many periods late.
                Stopped::ReadsFailed => STATS.slipped(),
            }
            i2c_recovery::clear_bus(self.pins.scl.reborrow(), self.pins.sda.reborrow());
        }
    }

    /// Sets the bus up, waits [`BUS_SETTLE_MS`], starts the chip, and reads it until it stops
    /// answering.
    async fn serve(&mut self) -> Stopped {
        let pins = &mut self.pins;
        let bus = I2c::new(
            pins.i2c.reborrow(),
            pins.scl.reborrow(),
            pins.sda.reborrow(),
            pins.tx_dma.reborrow(),
            pins.rx_dma.reborrow(),
            Irqs,
            i2c_recovery::config(),
        );
        let mut mag = Lis2mdl::new(bus, &mut *self.buffer);
        Mono::delay(BUS_SETTLE_MS.millis()).await;
        if mag.init(ODR, &mut embassy_time::Delay).await.is_err() {
            return Stopped::StartFailed;
        }

        let period = (1_000 / ODR.hz()).millis();
        let mut next = Mono::now();
        let mut failures = FailureCount::default();
        loop {
            next += period;
            Mono::delay_until(next).await;
            #[cfg(feature = "bench-bus-stall")]
            i2c_recovery::stall_for_bench(&STATS, embassy_stm32::pac::Interrupt::I2C4_EV);
            let start = DWT::cycle_count();
            let reading = mag.read().await;
            STATS.run(start, reading.is_ok());
            let timed_out = matches!(reading, Err(lis2mdl::Error::I2c(i2c::Error::Timeout)));
            if failures.restart_after(reading.is_ok(), timed_out) {
                return Stopped::ReadsFailed;
            }
            let Ok(raw_ut) = reading else {
                continue;
            };
            RAW.set(raw_ut);
            let field_ut = MOUNT.to_body(&CALIBRATION.apply(&raw_ut));
            // A full queue means ticks aren't running: this reading is dropped, and the first tick
            // after takes the newest one queued, as old as the stall.
            let _ = self.samples.enqueue(MagSample { field_ut });
        }
    }
}
