//! Bosch BMP388 and BMP390 barometers on I2C (the ARK FPV's barometer).
//!
//! The two are register-compatible and differ only in their chip ID. Registers, the factory
//! calibration layout, and the floating-point compensation follow the Bosch BMP388 datasheet
//! (memory map; "Calibration coefficient"; the floating-point compensation in its appendix);
//! the BMP390 datasheet gives the same.

use embedded_hal_async::delay::DelayNs;
use embedded_hal_async::i2c::I2c;

use crate::i2c::Registers;

#[cfg(test)]
mod tests;

/// The I2C address with SDO tied low, as on the ARK FPV.
pub const ADDRESS_SDO_LOW: u8 = 0x76;
/// The I2C address with SDO tied high.
pub const ADDRESS_SDO_HIGH: u8 = 0x77;
/// The BMP388's CHIP_ID.
pub const CHIP_ID_BMP388: u8 = 0x50;
/// The BMP390's CHIP_ID.
pub const CHIP_ID_BMP390: u8 = 0x60;
/// Bytes of [bus buffer](Bmp3xx::new) the driver needs: a register address and the 21-byte
/// calibration block.
pub const BUS_BUFFER_BYTES: usize = 1 + CALIBRATION_BYTES;

const CHIP_ID: u8 = 0x00;
/// First of 6 data bytes: pressure, then temperature, each 24-bit little-endian.
const DATA_0: u8 = 0x04;
const PWR_CTRL: u8 = 0x1B;
const OSR: u8 = 0x1C;
const ODR: u8 = 0x1D;
/// First of the calibration block, NVM_PAR_T1 to NVM_PAR_P11.
const NVM_PAR_T1: u8 = 0x31;
const CALIBRATION_BYTES: usize = 21;
const CMD: u8 = 0x7E;

const SOFT_RESET: u8 = 0xB6;
/// The datasheet's 2 ms start-up after a soft reset, with margin.
const SOFT_RESET_WAIT_MS: u32 = 5;
/// PWR_CTRL: normal mode (bits 5:4 = 11), temperature (bit 1) and pressure (bit 0) on.
const NORMAL_MODE_BOTH_ON: u8 = 0x33;

/// How often the barometer measures in normal mode (its output data rate, ODR).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Odr {
    /// 200 Hz.
    Hz200,
    /// 100 Hz.
    Hz100,
    /// 50 Hz.
    Hz50,
    /// 25 Hz.
    Hz25,
    /// 12.5 Hz.
    Hz12p5,
}

impl Odr {
    /// The time between measurements, in µs.
    pub const fn period_us(self) -> u32 {
        5_000 << self.register_bits()
    }

    /// ODR's odr_sel: the 200 Hz rate halved this many times.
    const fn register_bits(self) -> u8 {
        match self {
            Self::Hz200 => 0,
            Self::Hz100 => 1,
            Self::Hz50 => 2,
            Self::Hz25 => 3,
            Self::Hz12p5 => 4,
        }
    }
}

/// How many conversions the barometer averages into one measurement: more is quieter and
/// slower.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Oversampling {
    /// One.
    X1,
    /// Two.
    X2,
    /// Four.
    X4,
    /// Eight.
    X8,
    /// Sixteen.
    X16,
    /// Thirty-two.
    X32,
}

impl Oversampling {
    /// OSR's field: log2 of the factor.
    const fn register_bits(self) -> u8 {
        match self {
            Self::X1 => 0,
            Self::X2 => 1,
            Self::X4 => 2,
            Self::X8 => 3,
            Self::X16 => 4,
            Self::X32 => 5,
        }
    }

    const fn factor(self) -> u32 {
        1 << self.register_bits()
    }
}

/// The barometer's measurement settings.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// How often it measures.
    pub odr: Odr,
    /// Pressure oversampling.
    pub pressure_oversampling: Oversampling,
    /// Temperature oversampling.
    pub temperature_oversampling: Oversampling,
}

impl Config {
    /// The time one measurement takes, in µs, per the datasheet's measurement-time formula:
    /// a fixed 234 µs, then each sensor's settling time plus 2 ms per conversion.
    pub const fn measurement_us(&self) -> u32 {
        let pressure_us = 392 + 2_020 * self.pressure_oversampling.factor();
        let temperature_us = 163 + 2_020 * self.temperature_oversampling.factor();
        234 + pressure_us + temperature_us
    }
}

impl Default for Config {
    /// 50 Hz, pressure ×8 and temperature ×1: the datasheet's recommended settings for a
    /// drone (standard resolution).
    fn default() -> Self {
        Self {
            odr: Odr::Hz50,
            pressure_oversampling: Oversampling::X8,
            temperature_oversampling: Oversampling::X1,
        }
    }
}

/// A driver fault.
#[derive(Debug, PartialEq, Eq, thiserror::Error)]
pub enum Error<E> {
    /// The I2C bus failed.
    #[error("I2C transfer failed")]
    I2c(E),
    /// CHIP_ID read neither the BMP388's nor the BMP390's: another part, or none.
    #[error("CHIP_ID read {0:#04x}, not a BMP388 or BMP390")]
    WrongDevice(u8),
    /// A measurement takes longer than the ODR period, so the chip would refuse the settings.
    #[error("a measurement takes longer than the ODR period")]
    OdrTooFast,
}

/// One compensated measurement.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Reading {
    /// Pressure, in Pa.
    pub pressure_pa: f32,
    /// The sensor's temperature, in °C.
    pub temperature_c: f32,
}

/// A BMP388 or BMP390 on an async I2C bus, measuring in normal mode.
///
/// ```
/// # use embedded_hal_async::delay::DelayNs;
/// # use embedded_hal_async::i2c::{ErrorType, I2c, Operation};
/// use lapwing_drivers::bmp3xx::{self, Bmp3xx, Config};
/// # struct Bus;
/// # impl ErrorType for Bus { type Error = core::convert::Infallible; }
/// # impl I2c for Bus {
/// #     async fn transaction(&mut self, _: u8, ops: &mut [Operation<'_>]) -> Result<(), Self::Error> {
/// #         if let [Operation::Write([0x00]), Operation::Read(id)] = ops { id[0] = 0x60; }
/// #         Ok(())
/// #     }
/// # }
/// # struct Delay;
/// # impl DelayNs for Delay { async fn delay_ns(&mut self, _: u32) {} }
/// # async fn run(i2c: Bus, mut delay: Delay) -> Result<(), bmp3xx::Error<core::convert::Infallible>> {
/// // On the board, a static in memory the bus's DMA reaches (the ARK FPV's AXI SRAM).
/// let buffer: &'static mut [u8; bmp3xx::BUS_BUFFER_BYTES] =
/// #   Box::leak(Box::new([0; bmp3xx::BUS_BUFFER_BYTES]));
/// let mut baro = Bmp3xx::new(i2c, bmp3xx::ADDRESS_SDO_LOW, buffer);
/// baro.init(Config::default(), &mut delay).await?;
/// // At the ODR:
/// let reading = baro.read().await?;
/// # Ok(())
/// # }
/// ```
pub struct Bmp3xx<'b, I> {
    registers: Registers<'b, I>,
    calibration: Calibration,
}

impl<'b, I: I2c> Bmp3xx<'b, I> {
    /// Takes the bus, the chip's address, and the buffer every transfer goes through (place
    /// it where the bus's DMA reaches). [`init`](Self::init) sets the chip up.
    pub fn new(i2c: I, address: u8, buffer: &'b mut [u8; BUS_BUFFER_BYTES]) -> Self {
        Self {
            registers: Registers::new(i2c, address, buffer),
            calibration: Calibration::default(),
        }
    }

    /// Resets the chip, checks it's a BMP388 or BMP390, reads its factory calibration, and
    /// starts it measuring, waiting out the first measurement.
    ///
    /// # Errors
    ///
    /// [`Error::OdrTooFast`] before touching the chip if a measurement outlasts the ODR period;
    /// [`Error::WrongDevice`] if CHIP_ID doesn't match (the chip is left unconfigured);
    /// [`Error::I2c`] if the bus fails.
    pub async fn init(
        &mut self,
        config: Config,
        delay: &mut impl DelayNs,
    ) -> Result<(), Error<I::Error>> {
        if config.measurement_us() >= config.odr.period_us() {
            return Err(Error::OdrTooFast);
        }
        self.registers
            .write(CMD, SOFT_RESET)
            .await
            .map_err(Error::I2c)?;
        delay.delay_ms(SOFT_RESET_WAIT_MS).await;
        let chip_id = self.registers.read_one(CHIP_ID).await.map_err(Error::I2c)?;
        if chip_id != CHIP_ID_BMP388 && chip_id != CHIP_ID_BMP390 {
            return Err(Error::WrongDevice(chip_id));
        }
        let block = self
            .registers
            .read(NVM_PAR_T1, CALIBRATION_BYTES)
            .await
            .map_err(Error::I2c)?;
        let mut nvm = [0; CALIBRATION_BYTES];
        nvm.copy_from_slice(block);
        self.calibration = Calibration::from_nvm(&nvm);
        let oversampling = (config.temperature_oversampling.register_bits() << 3)
            | config.pressure_oversampling.register_bits();
        self.registers
            .write(OSR, oversampling)
            .await
            .map_err(Error::I2c)?;
        self.registers
            .write(ODR, config.odr.register_bits())
            .await
            .map_err(Error::I2c)?;
        self.registers
            .write(PWR_CTRL, NORMAL_MODE_BOTH_ON)
            .await
            .map_err(Error::I2c)?;
        delay.delay_us(config.odr.period_us()).await;
        Ok(())
    }

    /// Reads the newest measurement and compensates it with the chip's calibration.
    ///
    /// # Errors
    ///
    /// [`Error::I2c`] if the bus fails.
    pub async fn read(&mut self) -> Result<Reading, Error<I::Error>> {
        let data = self.registers.read(DATA_0, 6).await.map_err(Error::I2c)?;
        let raw_pressure = u32::from_le_bytes([data[0], data[1], data[2], 0]);
        let raw_temperature = u32::from_le_bytes([data[3], data[4], data[5], 0]);
        Ok(self.calibration.compensate(raw_pressure, raw_temperature))
    }

    #[cfg(test)]
    fn release(self) -> I {
        self.registers.release()
    }
}

/// The chip's factory calibration, scaled to the units the compensation works in.
///
/// Each coefficient is its NVM register over a power of two, per the datasheet; `f64`
/// because the smallest is 2⁻⁶⁵ of its register (the H7's FPU does double precision).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
struct Calibration {
    t1: f64,
    t2: f64,
    t3: f64,
    p1: f64,
    p2: f64,
    p3: f64,
    p4: f64,
    p5: f64,
    p6: f64,
    p7: f64,
    p8: f64,
    p9: f64,
    p10: f64,
    p11: f64,
}

impl Calibration {
    /// Scales the NVM_PAR_T1..NVM_PAR_P11 block: little-endian, signed where the datasheet
    /// says so.
    fn from_nvm(nvm: &[u8; CALIBRATION_BYTES]) -> Self {
        let u16_at = |i: usize| f64::from(u16::from_le_bytes([nvm[i], nvm[i + 1]]));
        let i16_at = |i: usize| f64::from(i16::from_le_bytes([nvm[i], nvm[i + 1]]));
        let i8_at = |i: usize| f64::from(i8::from_le_bytes([nvm[i]]));
        let two_to = |exponent: i32| libm::exp2(f64::from(exponent));
        Self {
            t1: u16_at(0) / two_to(-8),
            t2: u16_at(2) / two_to(30),
            t3: i8_at(4) / two_to(48),
            p1: (i16_at(5) - two_to(14)) / two_to(20),
            p2: (i16_at(7) - two_to(14)) / two_to(29),
            p3: i8_at(9) / two_to(32),
            p4: i8_at(10) / two_to(37),
            p5: u16_at(11) / two_to(-3),
            p6: u16_at(13) / two_to(6),
            p7: i8_at(15) / two_to(8),
            p8: i8_at(16) / two_to(15),
            p9: i16_at(17) / two_to(48),
            p10: i8_at(19) / two_to(48),
            p11: i8_at(20) / two_to(65),
        }
    }

    /// Pressure and temperature from the raw 24-bit readings: temperature first, since the
    /// pressure's offset and sensitivity drift with it (polynomials in temperature), then a
    /// cubic in the raw pressure.
    fn compensate(&self, raw_pressure: u32, raw_temperature: u32) -> Reading {
        let raw_temperature = f64::from(raw_temperature);
        let above_t1 = raw_temperature - self.t1;
        let temperature_c = above_t1 * self.t2 + above_t1 * above_t1 * self.t3;

        let t = temperature_c;
        let (t2, t3) = (t * t, t * t * t);
        let raw_pressure = f64::from(raw_pressure);
        let offset_pa = self.p5 + self.p6 * t + self.p7 * t2 + self.p8 * t3;
        let sensitivity = self.p1 + self.p2 * t + self.p3 * t2 + self.p4 * t3;
        let square = raw_pressure * raw_pressure;
        let nonlinear_pa = square * (self.p9 + self.p10 * t) + square * raw_pressure * self.p11;
        let pressure_pa = offset_pa + raw_pressure * sensitivity + nonlinear_pa;
        Reading {
            pressure_pa: pressure_pa as f32,
            temperature_c: temperature_c as f32,
        }
    }
}
