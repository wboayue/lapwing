//! Restarting the board on the link's request: a reset, or a reset into the STM32's ROM USB DFU
//! bootloader (`0483:df11`) to flash new firmware with no hands on BOOT0.
//!
//! An accepted request ([`request`]) waits [`RESTART_DELAY_MS`] for its reply to reach the
//! companion; the flight task then restarts the board on its next tick ([`restart_if_due`]),
//! unless it armed in the meantime. Only the link (`link-native`) makes requests. Each restart
//! first takes the board off the USB bus, so the host sees it unplug cleanly.
//!
//! A restart into DFU leaves a mark in an RTC backup register ([`backup`]), which a reset keeps,
//! then resets. The next boot sees the mark first thing in `init`, before any clock or peripheral
//! setup, so the chip is as it comes out of reset, the state the ROM bootloader expects. It
//! clears the mark, arms the independent watchdog, and jumps to the bootloader.
//!
//! The watchdog brings the board back. The ROM's DFU leave (`dfu-util :leave`) never runs the
//! firmware on this board, and the ROM doesn't feed the watchdog while DFU idles, but each
//! dfu-util download call restarts its countdown (bench, `docs/findings/ark-fpv-dfu.md`). So
//! `just fw-flash` writes one 128 KB sector per call, ends with the leave, and the watchdog
//! resets the chip into the new firmware about 35 s after the last call began. A DFU request
//! nobody flashes after boots the old firmware again the same way.

use core::ptr::read_volatile;
use core::sync::atomic::{AtomicBool, Ordering};

use cortex_m::peripheral::{NVIC, SCB, SYST};
use embassy_stm32::pac;
use embassy_stm32::pac::iwdg::vals::{Key, Pr};

use crate::backup;

/// Where the H743's ROM bootloader's vector table starts (AN2606, STM32H74xxx/75xxx system
/// memory): its initial stack pointer, then its reset handler.
const ROM_BOOTLOADER: u32 = 0x1FF0_9800;

/// The mark: no value a power-on leaves in the register (zero, or what a battery-backed
/// register held, which a boot clears) passes for it.
const DFU_MARK: u32 = 0xDF00_B007;

/// The watchdog's longest timeout: the 32 kHz LSI / 256 counting down from 4095, about 33 s
/// (35–36 s measured on the bench board). Each sector write must fit in it: 23–24 s for a full
/// 128 KB sector.
const WATCHDOG_PRESCALER: Pr = Pr::DIVIDE_BY256;
const WATCHDOG_RELOAD: u16 = 0x0FFF;

/// How long an accepted request waits before the restart, in ms: the reply goes out with the
/// next tick's telemetry (4 ms) and the USB task writes it within a few ms more; the rest is room
/// for a host slow to read.
pub const RESTART_DELAY_MS: u32 = 100;

/// Whether the pending restart goes into the ROM DFU bootloader: set by any accepted request
/// for it, so a plain reboot request right before doesn't swallow it.
#[cfg(feature = "link-native")]
static TO_BOOTLOADER: AtomicBool = AtomicBool::new(false);
/// Set once a pending restart's [`RESTART_DELAY_MS`] has passed ([`mark_due`]).
static DUE: AtomicBool = AtomicBool::new(false);

/// Records an accepted request; the caller then starts the delay that ends in [`mark_due`].
#[cfg(feature = "link-native")]
pub fn request(to_bootloader: bool) {
    TO_BOOTLOADER.fetch_or(to_bootloader, Ordering::Relaxed);
}

/// Ends a pending restart's delay: the flight task restarts on its next tick.
pub fn mark_due() {
    DUE.store(true, Ordering::Relaxed);
}

/// Restarts the board if a request's delay has passed, unless `armed`: a vehicle armed during
/// the delay keeps flying, and the request is dropped. Call every tick from the task that owns
/// the armed state.
#[cfg(feature = "link-native")]
pub fn restart_if_due(armed: bool) {
    if !DUE.swap(false, Ordering::Relaxed) {
        return;
    }
    let to_bootloader = TO_BOOTLOADER.swap(false, Ordering::Relaxed);
    if !armed {
        restart(to_bootloader);
    }
}

/// Resets the chip now; into the ROM DFU bootloader at the next boot when `to_bootloader`.
#[cfg(feature = "link-native")]
fn restart(to_bootloader: bool) -> ! {
    if to_bootloader {
        backup::write(backup::DFU_MARK, DFU_MARK);
    }
    reset_now()
}

/// Resets the chip now, off the USB bus first ([`detach_usb`]) with the link: a requested
/// restart, or a crash once the board has settled ([`crash`](crate::crash)).
pub fn reset_now() -> ! {
    #[cfg(feature = "link-native")]
    detach_usb();
    SCB::sys_reset()
}

/// How long the board stays off the bus before it resets, for the host to see it go.
#[cfg(feature = "link-native")]
const USB_DETACH_MS: u32 = 50;

/// Takes the board off the USB bus (soft disconnect: the D+ pull-up released) and waits
/// [`USB_DETACH_MS`], so the host sees a clean unplug rather than a device gone mid-transfer.
/// Reset mid-transfer, the board stayed off a macOS host's USB about once in 100 reboots under
/// a bridge until replugged; detached first, it came back after all 300 (#852).
#[cfg(feature = "link-native")]
fn detach_usb() {
    pac::USB_OTG_FS.dctl().modify(|w| w.set_sdis(true));
    cortex_m::asm::delay(USB_DETACH_MS * 1_000 * crate::CYCLES_PER_US);
}

/// Enters the ROM DFU bootloader if the last boot asked to, and returns otherwise. Call first
/// in `init`, before clocks or peripherals are set up: the bootloader expects the chip as reset
/// leaves it, and RTIC's `init` runs with interrupts masked, so none fires on the way.
pub fn enter_bootloader_if_requested(syst: &mut SYST, nvic: &mut NVIC, scb: &mut SCB) {
    let requested = backup::read(backup::DFU_MARK) == DFU_MARK;
    if requested {
        // Cleared first: the next reset, the watchdog's after flashing, must boot the firmware.
        backup::write(backup::DFU_MARK, 0);
    }
    backup::release();
    if !requested {
        return;
    }
    arm_watchdog();

    syst.disable_interrupt();
    syst.disable_counter();
    // RTIC's `main` enabled its dispatchers' interrupts; the bootloader sets up its own.
    for (enable, pending) in nvic.icer.iter().zip(nvic.icpr.iter()) {
        // SAFETY: writing all ones to ICER and ICPR disables and unpends every interrupt; the
        // firmware's handlers never run again before the jump.
        unsafe {
            enable.write(u32::MAX);
            pending.write(u32::MAX);
        }
    }
    // SAFETY: the ROM's vector table is valid for the life of the chip; the bootloader
    // starts with interrupts unmasked and its own vector table, as from a reset.
    unsafe {
        scb.vtor.write(ROM_BOOTLOADER);
        cortex_m::interrupt::enable();
        let rom = ROM_BOOTLOADER as *const u32;
        cortex_m::asm::bootstrap(
            read_volatile(rom) as *const u32,
            read_volatile(rom.add(1)) as *const u32,
        )
    }
}

/// Starts the independent watchdog at its longest timeout. Nothing can stop it short of a
/// reset, which also stops it, so a normal boot afterwards runs without it.
fn arm_watchdog() {
    let iwdg = pac::IWDG1;
    iwdg.kr().write(|w| w.set_key(Key::START));
    iwdg.kr().write(|w| w.set_key(Key::ENABLE));
    iwdg.pr().write(|w| w.set_pr(WATCHDOG_PRESCALER));
    iwdg.rlr().write(|w| w.set_rl(WATCHDOG_RELOAD));
    // The new prescaler and reload cross into the LSI's clock domain before they count.
    while iwdg.sr().read().pvu() || iwdg.sr().read().rvu() {}
    iwdg.kr().write(|w| w.set_key(Key::RESET));
}
