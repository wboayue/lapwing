//! ST LIS2MDL and IIS2MDC magnetometers on I2C (the ARK FPV's magnetometer).
//!
//! The two share a die and register map, and both read WHO_AM_I 0x40, so the ID can't tell
//! them apart. Registers, bits, and scaling follow ST's LIS2MDL datasheet and its
//! `lis2mdl-pid` driver (`lis2mdl_reg.h`).

use embedded_hal_async::delay::DelayNs;
use embedded_hal_async::i2c::I2c;
use lapwing::Vec3;

use crate::i2c::Registers;

#[cfg(test)]
mod tests;

/// The part's fixed I2C address.
pub const ADDRESS: u8 = 0x1E;
/// WHO_AM_I for both the LIS2MDL and the IIS2MDC.
pub const EXPECTED_WHO_AM_I: u8 = 0x40;
/// Bytes of [bus buffer](Lis2mdl::new) the driver needs: a register address and 6 data bytes.
pub const BUS_BUFFER_BYTES: usize = 7;

const WHO_AM_I: u8 = 0x4F;
/// COMP_TEMP_EN (7), REBOOT (6), SOFT_RST (5), LP (4), ODR (3:2), MD (1:0).
const CFG_REG_A: u8 = 0x60;
/// OFF_CANC (1), LPF (0).
const CFG_REG_B: u8 = 0x61;
/// BDU (4).
const CFG_REG_C: u8 = 0x62;
/// First of 6 data bytes: X, Y, Z, each a little-endian `i16`.
const OUTX_L_REG: u8 = 0x68;

/// CFG_REG_A SOFT_RST: resets the configuration; the chip clears it when done.
const SOFT_RST: u8 = 1 << 5;
/// CFG_REG_A COMP_TEMP_EN: the chip corrects its readings for its own temperature.
const COMP_TEMP_EN: u8 = 1 << 7;
/// CFG_REG_A MD, bits 1:0: 00 is continuous conversion.
const MODE_MASK: u8 = 0b11;
const MODE_CONTINUOUS: u8 = 0b00;
/// CFG_REG_B OFF_CANC: the chip cancels its own offset each conversion.
const OFFSET_CANCELLATION: u8 = 1 << 1;
/// CFG_REG_C BDU: the outputs don't update between reading a value's two bytes.
const BLOCK_DATA_UPDATE: u8 = 1 << 4;

/// Field per count: 1.5 mG, which is 0.15 µT (1 G = 100 µT).
const UT_PER_COUNT: f32 = 0.15;

/// Checks for the soft reset to finish, and its spacing: the reset must finish before the
/// configuration is written, or it wipes the configuration back to idle.
const RESET_POLLS: u32 = 10;
const RESET_POLL_MS: u32 = 2;
/// Tries at continuous mode, and their spacing: the first mode write after a reset often
/// doesn't take, and the chip stays idle with frozen outputs (ark-fpv-discovery's driver).
const MODE_TRIES: u32 = 10;
const MODE_TRY_MS: u32 = 10;

/// How often the magnetometer measures (its output data rate, ODR).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Odr {
    /// 10 Hz.
    Hz10,
    /// 20 Hz.
    Hz20,
    /// 50 Hz.
    Hz50,
    /// 100 Hz.
    Hz100,
}

impl Odr {
    /// The rate, in Hz.
    pub const fn hz(self) -> u32 {
        match self {
            Self::Hz10 => 10,
            Self::Hz20 => 20,
            Self::Hz50 => 50,
            Self::Hz100 => 100,
        }
    }

    /// CFG_REG_A's ODR field, bits 3:2.
    const fn register_bits(self) -> u8 {
        let code = match self {
            Self::Hz10 => 0b00,
            Self::Hz20 => 0b01,
            Self::Hz50 => 0b10,
            Self::Hz100 => 0b11,
        };
        code << 2
    }
}

/// A driver fault.
#[derive(Debug, PartialEq, Eq, thiserror::Error)]
pub enum Error<E> {
    /// The I2C bus failed.
    #[error("I2C transfer failed")]
    I2c(E),
    /// WHO_AM_I read something other than [`EXPECTED_WHO_AM_I`]: another part, or none.
    #[error("WHO_AM_I read {0:#04x}, not the LIS2MDL's 0x40")]
    WrongDevice(u8),
    /// The soft reset never finished.
    #[error("the soft reset never finished")]
    ResetTimeout,
    /// The chip never entered continuous mode, so its outputs would stay frozen.
    #[error("continuous mode never took")]
    ModeNotLatched,
}

/// A LIS2MDL or IIS2MDC on an async I2C bus, converting continuously.
///
/// ```
/// # use embedded_hal_async::delay::DelayNs;
/// # use embedded_hal_async::i2c::{ErrorType, I2c, Operation};
/// use lapwing_drivers::lis2mdl::{self, Lis2mdl, Odr};
/// # struct Bus;
/// # impl ErrorType for Bus { type Error = core::convert::Infallible; }
/// # impl I2c for Bus {
/// #     async fn transaction(&mut self, _: u8, ops: &mut [Operation<'_>]) -> Result<(), Self::Error> {
/// #         if let [Operation::Write([0x4F]), Operation::Read(id)] = ops { id[0] = 0x40; }
/// #         Ok(())
/// #     }
/// # }
/// # struct Delay;
/// # impl DelayNs for Delay { async fn delay_ns(&mut self, _: u32) {} }
/// # async fn run(i2c: Bus, mut delay: Delay) -> Result<(), lis2mdl::Error<core::convert::Infallible>> {
/// // On the board, a static in memory the bus's DMA reaches (the ARK FPV's AXI SRAM).
/// let buffer: &'static mut [u8; lis2mdl::BUS_BUFFER_BYTES] =
/// #   Box::leak(Box::new([0; lis2mdl::BUS_BUFFER_BYTES]));
/// let mut mag = Lis2mdl::new(i2c, buffer);
/// mag.init(Odr::Hz50, &mut delay).await?;
/// // At the ODR:
/// let field_ut = mag.read().await?;
/// # Ok(())
/// # }
/// ```
pub struct Lis2mdl<'b, I> {
    registers: Registers<'b, I>,
}

impl<'b, I: I2c> Lis2mdl<'b, I> {
    /// Takes the bus and the buffer every transfer goes through (place it where the bus's
    /// DMA reaches). [`init`](Self::init) sets the chip up.
    pub fn new(i2c: I, buffer: &'b mut [u8; BUS_BUFFER_BYTES]) -> Self {
        Self {
            registers: Registers::new(i2c, ADDRESS, buffer),
        }
    }

    /// Checks it's a LIS2MDL or IIS2MDC, resets it, and starts it converting continuously at
    /// `odr`, with temperature compensation, offset cancellation, and block data update.
    ///
    /// # Errors
    ///
    /// [`Error::WrongDevice`] if WHO_AM_I doesn't match (the chip is left untouched);
    /// [`Error::ResetTimeout`] or [`Error::ModeNotLatched`] if the chip doesn't follow;
    /// [`Error::I2c`] if the bus fails.
    pub async fn init(
        &mut self,
        odr: Odr,
        delay: &mut impl DelayNs,
    ) -> Result<(), Error<I::Error>> {
        let who_am_i = self
            .registers
            .read_one(WHO_AM_I)
            .await
            .map_err(Error::I2c)?;
        if who_am_i != EXPECTED_WHO_AM_I {
            return Err(Error::WrongDevice(who_am_i));
        }
        self.registers
            .write(CFG_REG_A, SOFT_RST)
            .await
            .map_err(Error::I2c)?;
        self.await_reset(delay).await?;
        self.registers
            .write(CFG_REG_C, BLOCK_DATA_UPDATE)
            .await
            .map_err(Error::I2c)?;
        self.registers
            .write(CFG_REG_B, OFFSET_CANCELLATION)
            .await
            .map_err(Error::I2c)?;
        self.start_continuous(odr, delay).await
    }

    /// Reads the newest field, in µT along the chip's X and Y and against its Z.
    ///
    /// The chip's axes, as its datasheet draws them, are left-handed: negating Z makes them a
    /// right-handed frame that a rotation can map onto the body, as PX4's `iis2mdc` and
    /// ArduPilot's `AP_Compass_IIS2MDC` drivers do.
    ///
    /// # Errors
    ///
    /// [`Error::I2c`] if the bus fails.
    pub async fn read(&mut self) -> Result<Vec3, Error<I::Error>> {
        let data = self
            .registers
            .read(OUTX_L_REG, 6)
            .await
            .map_err(Error::I2c)?;
        let count = |i: usize| f32::from(i16::from_le_bytes([data[i], data[i + 1]]));
        Ok(Vec3::new(count(0), count(2), -count(4)) * UT_PER_COUNT)
    }

    async fn await_reset(&mut self, delay: &mut impl DelayNs) -> Result<(), Error<I::Error>> {
        for _ in 0..RESET_POLLS {
            delay.delay_ms(RESET_POLL_MS).await;
            let config = self
                .registers
                .read_one(CFG_REG_A)
                .await
                .map_err(Error::I2c)?;
            if config & SOFT_RST == 0 {
                return Ok(());
            }
        }
        Err(Error::ResetTimeout)
    }

    /// Writes the mode last, so conversions start with the rest set, then checks it took.
    async fn start_continuous(
        &mut self,
        odr: Odr,
        delay: &mut impl DelayNs,
    ) -> Result<(), Error<I::Error>> {
        let config = COMP_TEMP_EN | odr.register_bits() | MODE_CONTINUOUS;
        for _ in 0..MODE_TRIES {
            self.registers
                .write(CFG_REG_A, config)
                .await
                .map_err(Error::I2c)?;
            delay.delay_ms(MODE_TRY_MS).await;
            let mode = self
                .registers
                .read_one(CFG_REG_A)
                .await
                .map_err(Error::I2c)?
                & MODE_MASK;
            if mode == MODE_CONTINUOUS {
                return Ok(());
            }
        }
        Err(Error::ModeNotLatched)
    }

    #[cfg(test)]
    fn release(self) -> I {
        self.registers.release()
    }
}
