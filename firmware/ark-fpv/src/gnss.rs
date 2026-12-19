//! The ARK SAM GPS's u-blox SAM-M10Q on the GPS port's USART1 (FC TX PB6, FC RX PB7), read by an
//! async task over DMA1 ([spec sheet](https://github.com/wboayue/lapwing/blob/main/docs/hardware/ark-sam-gps.md)).
//!
//! The receiver is set up at every boot, in its RAM, at the 9600 baud it powers up at: NAV-PVT
//! alone at 5 Hz is about half the link. Keeping its baud means a board reset, which doesn't
//! power the receiver off, finds it where it was.

use core::time::Duration;

use embassy_stm32::peripherals::{DMA1_CH2, DMA1_CH3, PB6, PB7, USART1};
use embassy_stm32::usart::{self, Uart};
use embassy_stm32::{Peri, bind_interrupts, dma};
use heapless::spsc::Producer;
use lapwing::estimation::GnssSample;
use lapwing_drivers::ublox_m10::{Config, UbloxM10};
use rtic_monotonics::fugit::ExtU32;
use rtic_monotonics::systick::prelude::*;

use crate::Mono;
use crate::i2c_recovery::{FailureCount, Stopped};
use crate::sensors::{GnssArrival, RawReading, TaskStats, now_ms};

bind_interrupts!(struct Irqs {
    USART1 => usart::InterruptHandler<USART1>;
    DMA1_STREAM2 => dma::InterruptHandler<DMA1_CH2>;
    DMA1_STREAM3 => dma::InterruptHandler<DMA1_CH3>;
});

/// The SAM-M10Q's UART1 at power-up (SAM-M10Q data sheet, "Default interface settings").
const BAUD: u32 = 9_600;
/// Solutions a second, for the diagnostics.
#[cfg(feature = "link-native")]
pub const RATE_HZ: u32 = 1_000 / lapwing_drivers::ublox_m10::DEFAULT_MEASUREMENT_INTERVAL_MS as u32;
/// Longest wait for the receiver to acknowledge its configuration, in ms. Its NMEA at 9600 baud
/// can hold an acknowledgement back over a second; PX4 waits 2 s (`GPSDriverUBX::configure`),
/// and the constellation change adds a 0.5 s restart.
const CONFIGURE_TIMEOUT_MS: u32 = 3_000;
/// Longest wait for a solution, in ms: ten periods. Past it the receiver is gone or power
/// cycled (back on NMEA), so it's set up again.
const FIX_TIMEOUT_MS: u32 = 2_000;
/// Wait before trying again to set up a receiver that didn't answer, in ms.
const RETRY_MS: u32 = 1_000;

/// From the navigation epoch to a NAV-PVT's last byte: the receiver's own lag, which u-blox
/// doesn't state, so ArduPilot's for the M10 (`AP_GPS_UBLOX::get_lag`, 0.12 s, which it marks
/// unverified by flight logs), plus the frame on the wire: 100 bytes of 10 bits at 9600 baud,
/// 104 ms; 224 ms, rounded since the 120 ms is itself unmeasured. The tick adds the wait from
/// the last byte to itself ([`BoardSensors`](crate::sensors::BoardSensors)).
const RECEIVER_LAG: Duration = Duration::from_millis(220);

/// Bytes of DMA ring the receive side fills: 4 NAV-PVT frames, 0.4 s at 9600 baud, so a
/// tick-length stall of this task loses nothing.
pub const RING_BYTES: usize = 400;

/// Solutions, UART faults, and setups, for the diagnostics.
pub static STATS: TaskStats = TaskStats::new();
/// The newest solution as the receiver sent it, for the diagnostics.
pub static RAW: RawReading<GnssSample> = RawReading::new();

/// The DMA ring buffer. In AXI SRAM with every static, which DMA1 reaches.
pub type RingBuffer = [u8; RING_BYTES];

/// The GPS port's UART, pins, and DMA channels.
pub struct GnssPins {
    pub usart: Peri<'static, USART1>,
    pub tx: Peri<'static, PB6>,
    pub rx: Peri<'static, PB7>,
    pub tx_dma: Peri<'static, DMA1_CH2>,
    pub rx_dma: Peri<'static, DMA1_CH3>,
}

/// The GNSS task's state.
pub struct Gnss {
    pub pins: GnssPins,
    pub ring: &'static mut RingBuffer,
    /// Where solutions go, for [`BoardSensors`](crate::sensors::BoardSensors).
    pub samples: Producer<'static, GnssArrival>,
}

impl Gnss {
    /// Sets the receiver up, then queues each solution for as long as the board runs. A setup
    /// the receiver doesn't acknowledge in [`CONFIGURE_TIMEOUT_MS`] is tried again after
    /// [`RETRY_MS`]; no solution for [`FIX_TIMEOUT_MS`], or
    /// [`FAILURES_BEFORE_RESTART`](crate::i2c_recovery::FAILURES_BEFORE_RESTART) UART faults in a
    /// row, sets it up again. USART1's interrupt runs at whatever NVIC priority it was given
    /// before this.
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
        }
    }

    async fn serve(&mut self) -> Stopped {
        let pins = &mut self.pins;
        let mut config = usart::Config::default();
        config.baudrate = BAUD;
        let Ok(uart) = Uart::new(
            pins.usart.reborrow(),
            pins.rx.reborrow(),
            pins.tx.reborrow(),
            pins.tx_dma.reborrow(),
            pins.rx_dma.reborrow(),
            Irqs,
            config,
        ) else {
            return Stopped::StartFailed;
        };
        let (tx, rx) = uart.split();
        let mut rx = rx.into_ring_buffered(&mut self.ring[..]);
        // Receive from now: left to the first read, DMA would start only after the setup's
        // 46 ms write, and a receiver still sending from before a board reset overruns the
        // UART meanwhile (bench, #129).
        rx.start_uart();
        let mut receiver = UbloxM10::new(rx, tx);

        let config = Config::default();
        let mut delay = embassy_time::Delay;
        let setup = receiver.configure(&config, &mut delay);
        if !matches!(
            Mono::timeout_after(CONFIGURE_TIMEOUT_MS.millis(), setup).await,
            Ok(Ok(()))
        ) {
            return Stopped::StartFailed;
        }

        let mut failures = FailureCount::default();
        loop {
            let fix = Mono::timeout_after(FIX_TIMEOUT_MS.millis(), receiver.next_fix()).await;
            let arrived_at_ms = now_ms();
            let timed_out = fix.is_err();
            let fix = fix.ok().and_then(Result::ok);
            STATS.counted(fix.is_some());
            if failures.restart_after(fix.is_some(), timed_out) {
                return Stopped::ReadsFailed;
            }
            let Some(pvt) = fix else {
                continue;
            };
            RAW.set(pvt.sample);
            // A full queue means ticks aren't running: this solution is dropped, and the first
            // tick after takes the newest one queued.
            let _ = self.samples.enqueue(GnssArrival {
                sample: pvt.with_age(RECEIVER_LAG),
                arrived_at_ms,
            });
        }
    }
}
