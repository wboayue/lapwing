//! The RTC backup registers: 32 words that a system reset keeps, where a boot leaves word to the
//! next (the DFU mark, [`reboot`](crate::reboot)).
//!
//! Backup registers, unlike RAM, carry no ECC: a never-written ECC word read at power-on can
//! raise an uncorrectable-error fault (AN5342), which a register can't, and AXI SRAM loses a
//! write narrower than its 64-bit ECC word across a reset (`docs/findings/ark-fpv-dfu.md`).
//! Reading one needs the RTC's bus clock on, writing one also the backup domain unlocked; each
//! access turns them on, and [`release`] turns the clock back off, as reset leaves it.
//!
//! | Register | Holds |
//! |---|---|
//! | [`DFU_MARK`] (0) | the request for the ROM DFU bootloader at the next boot |

use embassy_stm32::pac;

/// The register holding the DFU mark.
pub const DFU_MARK: usize = 0;

/// Reads `register`, leaving the RTC's bus clock on.
pub fn read(register: usize) -> u32 {
    pac::RCC.apb4enr().modify(|w| w.set_rtcapben(true));
    pac::RTC.bkpr(register).read().bkp()
}

/// Writes `value` to `register`, leaving the RTC's bus clock on.
pub fn write(register: usize, value: u32) {
    pac::RCC.apb4enr().modify(|w| w.set_rtcapben(true));
    // Backup registers ignore writes until the backup domain is unlocked.
    pac::PWR.cr1().modify(|w| w.set_dbp(true));
    pac::RTC.bkpr(register).write(|w| w.set_bkp(value));
    pac::PWR.cr1().modify(|w| w.set_dbp(false));
}

/// Turns the RTC's bus clock back off, as reset leaves it, for the ROM bootloader or
/// `embassy_stm32::init`.
pub fn release() {
    pac::RCC.apb4enr().modify(|w| w.set_rtcapben(false));
}
