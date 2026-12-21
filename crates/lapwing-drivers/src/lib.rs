//! `no_std` sensor drivers for Lapwing boards.
//!
//! Each driver sets a part up and turns its registers into SI readings over an
//! [`embedded_hal`] bus, so it runs on any board's HAL and is tested on the host against a
//! mock bus. Readings come out in the part's own axes; an [`AxisMap`] (a board fact: how the
//! part is mounted) turns them into the body frame the
//! [`SensorFrame`](lapwing::estimation::SensorFrame) contract asks for, and
//! [`ImuAverage`] averages a fast IMU down to the loop rate, and [`SamplePeriod`] measures the
//! loop's real period when the IMU's clock paces it.
//!
//! Drivers:
//!
//! - [`iim42653`]: TDK InvenSense IIM-42653 gyro and accelerometer on SPI.
//! - [`bmp3xx`]: Bosch BMP388 and BMP390 barometers on I2C, with [`PressureAltitude`] for
//!   height above where the board booted.
//! - [`lis2mdl`]: ST LIS2MDL and IIS2MDC magnetometers on I2C, with [`MagCalibration`] for the
//!   vehicle's own field.
//! - [`ubx`]: u-blox's UBX protocol (NAV-PVT, ACK, CFG-VALSET), for GNSS receivers on a UART.
//! - [`ublox_m10`]: u-blox M10 GNSS receivers on a UART: configuration and navigation solutions.
//!
//! Param persistence, as pure logic over bytes (the board reads and programs the flash):
//!
//! - [`flash_store`]: a record in two flash sectors that a power cut can't lose.
//! - [`param_image`]: the params changed from their defaults, as a record's payload.
//! - [`param_store`]: loading, saving, and erasing them over a board's two flash sectors.
//!
//! Flight logging, as pure logic over a card the board reaches:
//!
//! - [`log_store`]: one log file per arming on a FAT card, written below the flight loop.
//! - [`fat_log`]: the log's files on a FAT32 card, each in a run of clusters reserved ahead and
//!   written in multi-block writes.
//! - [`card_layout`]: a card formatted with no partition table, shown to a FAT library as one
//!   with a partition table.
//!
//! Each board's own defaults, host-tested: [`boards`] (the ARK FPV's magnetometer mounting and
//! calibration).
//!
//! The I2C drivers are async (DMA on the board) and move every byte through one buffer the
//! caller hands in, so the board can place it where DMA reaches.

#![no_std]

#[cfg(test)]
extern crate std;

pub mod average;
pub mod bmp3xx;
pub mod boards;
pub mod card_layout;
pub mod fat_log;
pub mod flash_store;
mod i2c;
pub mod iim42653;
pub mod lis2mdl;
pub mod log_store;
pub mod param_image;
pub mod param_store;
pub mod pressure_altitude;
pub mod sample_period;
#[cfg(test)]
mod test_support;
pub mod ublox_m10;
pub mod ubx;

pub use average::ImuAverage;
pub use lapwing::estimation::mag_calibration::MagCalibration;
pub use lapwing::estimation::mount::{AxisMap, SignedAxis};
pub use pressure_altitude::PressureAltitude;
pub use sample_period::SamplePeriod;
