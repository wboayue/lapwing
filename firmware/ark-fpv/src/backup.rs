//! The RTC backup registers: 32 words that a system reset keeps, where a boot leaves word to the
//! next (the DFU mark, [`reboot`](crate::reboot)).
//!
//! Backup registers, unlike RAM, carry no ECC: a never-written ECC word read at power-on can
//! raise an uncorrectable-error fault (AN5342), which a register can't, and AXI SRAM loses a
//! write narrower than its 64-bit ECC word across a reset (`docs/findings/ark-fpv-dfu.md`).
//! Reading one needs the RTC's bus clock on, writing one also the backup domain unlocked; each
//! access turns them on, and [`release`] turns the clock back off, as reset leaves it.
//!
//! | Registers | Holds |
//! |---|---|
//! | [`DFU_MARK`] (0) | the request for the ROM DFU bootloader at the next boot |
//! | [`PANIC_RECORD`] (1–20) | the last panic's location ([`crash`](crate::crash)) |
//! | [`FAULT_RECORD`] (21–30) | the last processor fault's registers ([`crash`](crate::crash)) |
//! | `BENCH_STEP` (31) | `bench-param-fault`: the next save's cut ([`param_store`](crate::param_store)) |

use embassy_stm32::pac;
use lapwing_link::diagnostics::{FAULT_RECORD_WORDS, PANIC_RECORD_WORDS};

/// The register holding the DFU mark.
pub const DFU_MARK: usize = 0;
/// The first of the registers holding a panic's location, `PanicLocation::to_words`.
pub const PANIC_RECORD: usize = 1;
/// The first of the registers holding a fault's record, `FaultRecord::to_words`.
pub const FAULT_RECORD: usize = PANIC_RECORD + PANIC_RECORD_WORDS;
/// `bench-param-fault`: where the next save is cut.
#[cfg(feature = "bench-param-fault")]
pub const BENCH_STEP: usize = FAULT_RECORD + FAULT_RECORD_WORDS;
/// The H743's RTC backup registers.
const REGISTERS: usize = 32;
const _: () = assert!(
    FAULT_RECORD + FAULT_RECORD_WORDS < REGISTERS,
    "the crash records must fit the backup registers, with the bench step after them"
);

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
