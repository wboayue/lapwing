//! TDK InvenSense IIM-42653: a 6-axis gyro and accelerometer on SPI (the ARK FPV's IMU).
//!
//! Register addresses and values follow the IIM-42653 datasheet, cross-checked against PX4's
//! `InvenSense_ICM42688P_registers.hpp` (the ICM-42688-P shares the register map). All the
//! registers used here are in bank 0.

use core::f32::consts::PI;

use embedded_hal::delay::DelayNs;
use embedded_hal::spi::SpiDevice;
use lapwing::estimation::ImuSample;
use lapwing::{GRAVITY, Vec3};

use crate::AxisMap;

#[cfg(test)]
mod tests;

const WHO_AM_I: u8 = 0x75;
const REG_BANK_SEL: u8 = 0x76;
const DEVICE_CONFIG: u8 = 0x11;
const INT_CONFIG: u8 = 0x14;
/// Reading it drops the latched data-ready line (INT1).
const INT_STATUS: u8 = 0x2D;
/// First of 14 data bytes: temperature, accel X/Y/Z, gyro X/Y/Z, each big-endian `i16`.
const TEMP_DATA1: u8 = 0x1D;
const PWR_MGMT0: u8 = 0x4E;
const GYRO_CONFIG0: u8 = 0x4F;
const ACCEL_CONFIG0: u8 = 0x50;
const GYRO_ACCEL_CONFIG0: u8 = 0x52;
const INT_CONFIG1: u8 = 0x64;
const INT_SOURCE0: u8 = 0x65;

/// Set in the address byte of a read.
const READ: u8 = 0x80;

/// The IIM-42653's WHO_AM_I (the ICM-42688-P reads 0x47), as Betaflight's `accgyro_mpu.h`
/// expects.
pub const EXPECTED_WHO_AM_I: u8 = 0x56;

/// DEVICE_CONFIG's SOFT_RESET_CONFIG bit.
const SOFT_RESET: u8 = 0x01;
/// The wait after a soft reset before the next register access. The datasheet asks for 1 ms;
/// 2 ms leaves margin.
const SOFT_RESET_WAIT_US: u32 = 2_000;
/// FS_SEL, bits 7:5 of GYRO_CONFIG0 and ACCEL_CONFIG0: 001 is ±2000 dps and ±16 g on the
/// IIM-42653, whose range table sits one step above the ICM-42688-P's.
const FULL_SCALE_2000DPS_16G: u8 = 0b001 << 5;
/// GYRO_ACCEL_CONFIG0: the accel (bits 7:4) and gyro (bits 3:0) UI filters' setting 1, a
/// bandwidth of max(400 Hz, ODR) / 4: 250 Hz at 1 kHz, 125 Hz at 500 Hz, 100 Hz at 200 Hz. The
/// anti-alias filter ahead of it stays at its enabled default.
const UI_FILTER_QUARTER_BANDWIDTH: u8 = 0x11;
/// INT_CONFIG: INT1 active high, push-pull, latched until INT_STATUS is read. Latched gives
/// one clean edge per sample and an explicit acknowledge; pulsed mode's short pulses rang into
/// interrupt storms on the ARK FPV (ark-fpv-discovery's IMU driver).
const INT1_LATCHED_PUSH_PULL_HIGH: u8 = 0x07;
/// INT_CONFIG1 with INT_ASYNC_RESET (bit 4, set by default) cleared, as the datasheet asks
/// for the interrupt pins to work.
const INT_CONFIG1_SYNC_RESET: u8 = 0x00;
/// INT_SOURCE0: UI data ready to INT1.
const DATA_READY_TO_INT1: u8 = 0x08;
/// PWR_MGMT0: gyro (bits 3:2) and accel (bits 1:0) in low-noise mode.
const GYRO_ACCEL_LOW_NOISE: u8 = 0x0F;

/// Accelerometer counts per g at ±16 g (32768 / 16).
const ACCEL_COUNTS_PER_G: f32 = 2048.0;
/// Gyro counts per °/s at ±2000 dps (32768 / 2000).
const GYRO_COUNTS_PER_DPS: f32 = 16.384;
/// Temperature counts per °C, about 25 °C at zero.
const TEMP_COUNTS_PER_C: f32 = 132.48;
const TEMP_OFFSET_C: f32 = 25.0;

/// How often the IIM-42653 samples (its output data rate, ODR), and so how often its
/// data-ready interrupt fires.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Odr {
    /// 200 Hz.
    Hz200,
    /// 500 Hz.
    Hz500,
    /// 1 kHz.
    Hz1000,
}

impl Odr {
    /// Samples per second.
    pub const fn hz(self) -> u32 {
        match self {
            Self::Hz200 => 200,
            Self::Hz500 => 500,
            Self::Hz1000 => 1_000,
        }
    }

    /// The ODR field, bits 3:0 of GYRO_CONFIG0 and ACCEL_CONFIG0.
    const fn register_bits(self) -> u8 {
        match self {
            Self::Hz200 => 0x07,
            Self::Hz500 => 0x0F,
            Self::Hz1000 => 0x06,
        }
    }
}

/// A driver fault.
#[derive(Debug, PartialEq, Eq, thiserror::Error)]
pub enum Error<E> {
    /// The SPI bus failed.
    #[error("SPI transfer failed")]
    Spi(E),
    /// WHO_AM_I read something other than [`EXPECTED_WHO_AM_I`]: another part, or none.
    #[error("WHO_AM_I read {0:#04x}, not the IIM-42653's 0x56")]
    WrongDevice(u8),
}

/// One sample in the IIM-42653's own axes.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Reading {
    /// Rotation rates about the chip's X, Y, and Z, in rad/s, right-handed.
    pub gyro_radps: Vec3,
    /// What the accelerometer feels along the chip's X, Y, and Z, in m/s²: acceleration less
    /// gravity, so `+g` along whichever axis points up when still.
    pub specific_force_mps2: Vec3,
    /// The die temperature, in °C.
    pub temperature_c: f32,
}

impl Reading {
    /// The gyro and accelerometer in the body frame, given how the chip is mounted.
    pub fn to_body(&self, mount: &AxisMap) -> ImuSample {
        ImuSample {
            gyro_radps: mount.to_body(&self.gyro_radps),
            specific_force_mps2: mount.to_body(&self.specific_force_mps2),
        }
    }
}

/// The IIM-42653 on an SPI bus, set to ±2000 °/s and ±16 g, with its data-ready interrupt
/// latched on INT1.
///
/// The bus calls block: a read is about 15 µs at 12.5 MHz, about what starting DMA and taking
/// its completion interrupt costs, and the IMU paces the flight loop, so nothing would run in
/// the wait anyway.
///
/// ```
/// # use embedded_hal::delay::DelayNs;
/// # use embedded_hal::spi::{ErrorType, Operation, SpiDevice};
/// use lapwing_drivers::AxisMap;
/// use lapwing_drivers::iim42653::{Iim42653, Odr};
/// # struct Spi;
/// # impl ErrorType for Spi { type Error = core::convert::Infallible; }
/// # impl SpiDevice for Spi {
/// #     fn transaction(&mut self, ops: &mut [Operation<'_, u8>]) -> Result<(), Self::Error> {
/// #         for op in ops {
/// #             if let Operation::TransferInPlace(buf) = op {
/// #                 if buf[0] == 0x75 | 0x80 { buf[1] = 0x56; }
/// #             }
/// #         }
/// #         Ok(())
/// #     }
/// # }
/// # struct Delay;
/// # impl DelayNs for Delay { fn delay_ns(&mut self, _: u32) {} }
/// # let (spi, mut delay) = (Spi, Delay);
///
/// let mut imu = Iim42653::new(spi);
/// imu.init(Odr::Hz1000, &mut delay)?;
/// // On each data-ready interrupt:
/// let sample = imu.read()?.to_body(&AxisMap::IDENTITY);
/// # Ok::<(), lapwing_drivers::iim42653::Error<core::convert::Infallible>>(())
/// ```
pub struct Iim42653<S> {
    spi: S,
}

impl<S: SpiDevice> Iim42653<S> {
    /// Takes the SPI device (bus and chip select). [`init`](Self::init) sets the chip up.
    pub fn new(spi: S) -> Self {
        Self { spi }
    }

    /// Resets the chip, checks it's an IIM-42653, and starts it sampling at `odr`.
    ///
    /// The data-ready interrupt fires from then on. The gyro settles over its first tens of
    /// milliseconds; the estimator's alignment window covers that.
    ///
    /// # Errors
    ///
    /// [`Error::WrongDevice`] if WHO_AM_I doesn't match (the chip is left unconfigured), or
    /// [`Error::Spi`] if the bus fails.
    pub fn init(&mut self, odr: Odr, delay: &mut impl DelayNs) -> Result<(), Error<S::Error>> {
        // Bank 0 first, where DEVICE_CONFIG is: firmware before a reflash may have left the
        // chip in another bank. Then reset: a reflash restarts the MCU but not the chip, and
        // the reset returns the bank to 0.
        self.write(REG_BANK_SEL, 0)?;
        self.write(DEVICE_CONFIG, SOFT_RESET)?;
        delay.delay_us(SOFT_RESET_WAIT_US);
        let who_am_i = self.read_register(WHO_AM_I)?;
        if who_am_i != EXPECTED_WHO_AM_I {
            return Err(Error::WrongDevice(who_am_i));
        }
        let range_and_rate = FULL_SCALE_2000DPS_16G | odr.register_bits();
        self.write(ACCEL_CONFIG0, range_and_rate)?;
        self.write(GYRO_CONFIG0, range_and_rate)?;
        self.write(GYRO_ACCEL_CONFIG0, UI_FILTER_QUARTER_BANDWIDTH)?;
        self.write(INT_CONFIG, INT1_LATCHED_PUSH_PULL_HIGH)?;
        self.write(INT_CONFIG1, INT_CONFIG1_SYNC_RESET)?;
        self.write(INT_SOURCE0, DATA_READY_TO_INT1)?;
        // Last, so the sensors start with the range, rate, and filters above already set.
        self.write(PWR_MGMT0, GYRO_ACCEL_LOW_NOISE)
    }

    /// Acknowledges the data-ready interrupt and reads the newest sample.
    ///
    /// Call it on every data-ready edge: INT1 stays latched until INT_STATUS is read, so a
    /// missed acknowledge means no edge, and no sample, ever again.
    ///
    /// # Errors
    ///
    /// [`Error::Spi`] if the bus fails.
    pub fn read(&mut self) -> Result<Reading, Error<S::Error>> {
        self.read_register(INT_STATUS)?;
        let mut burst = [0u8; 15];
        burst[0] = TEMP_DATA1 | READ;
        self.spi.transfer_in_place(&mut burst).map_err(Error::Spi)?;
        let count = |i: usize| f32::from(i16::from_be_bytes([burst[i], burst[i + 1]]));
        let accel_g = Vec3::new(count(3), count(5), count(7)) / ACCEL_COUNTS_PER_G;
        let gyro_dps = Vec3::new(count(9), count(11), count(13)) / GYRO_COUNTS_PER_DPS;
        Ok(Reading {
            gyro_radps: gyro_dps * (PI / 180.0),
            specific_force_mps2: accel_g * GRAVITY,
            temperature_c: count(1) / TEMP_COUNTS_PER_C + TEMP_OFFSET_C,
        })
    }

    /// Gives the SPI device back.
    pub fn release(self) -> S {
        self.spi
    }

    fn write(&mut self, register: u8, value: u8) -> Result<(), Error<S::Error>> {
        self.spi.write(&[register, value]).map_err(Error::Spi)
    }

    fn read_register(&mut self, register: u8) -> Result<u8, Error<S::Error>> {
        let mut transfer = [register | READ, 0];
        self.spi
            .transfer_in_place(&mut transfer)
            .map_err(Error::Spi)?;
        Ok(transfer[1])
    }
}
