//! The crash record: why the board last reset, and where it panicked or faulted before, kept
//! across the reset in the RTC backup registers ([`backup`]) and read back at the next boot
//! ([`load`]), for the link's crash report ([`report`]).
//!
//! The panic handler ([`on_panic`]) and the `HardFault` handler ([`HardFault`]) each write
//! their record's words, the magic word last, so a reset landing mid-write leaves no record
//! rather than a torn one ([`PanicLocation::to_words`], [`FaultRecord::to_words`]). Then
//! [`after_crash`] restarts the board, unless it crashed within [`SETTLE_S`] of booting, when it
//! stops with red lit alone: a crash at every boot would otherwise reset forever, and the red LED
//! says why it stopped.
//!
//! The next boot reads the MCU's reset flags (`RCC_RSR`) and both records first thing in
//! `init`, before `embassy_stm32::init` could reset the backup domain, clears them, and keeps the
//! report for that boot: `just fc-diag crash` reads it until the next reset.

use core::cell::RefCell;
use core::panic::Location;
use core::sync::atomic::{AtomicBool, Ordering};

use cortex_m::peripheral::SCB;
use critical_section::Mutex;
use embassy_stm32::pac;
use lapwing_link::diagnostics::{
    CrashReport, FAULT_RECORD_WORDS, FaultFrame, FaultRecord, PANIC_RECORD_WORDS, PanicLocation,
    ResetCause, ResetFlags,
};

use crate::{backup, reboot};

/// How long after boot a crash restarts the board rather than stopping it, in s: past `init`
/// and the sensors' start, so a crash that repeats at every boot stops instead of looping.
pub const SETTLE_S: u32 = 10;

/// Set once the board has run [`SETTLE_S`]: a crash from then on restarts it.
static SETTLED: AtomicBool = AtomicBool::new(false);

/// Set by the first panic: a panic while recording one (a nested panic) stops without writing.
static PANICKING: AtomicBool = AtomicBool::new(false);

/// This boot's report, from [`load`].
static REPORT: Mutex<RefCell<Option<CrashReport>>> = Mutex::new(RefCell::new(None));

/// Reads why the board reset and what it kept from before, clears both for the next reset, and
/// keeps the report for [`report`]. Call once, first thing in `init` after the DFU check: the
/// DFU path jumps to the bootloader without clearing the flags, so the watchdog's reset after it
/// reads as one.
pub fn load() {
    let flags = read_reset_flags();
    let panic = PanicLocation::from_words(&read_words(backup::PANIC_RECORD));
    let fault = FaultRecord::from_words(&read_words(backup::FAULT_RECORD));
    // Only the magic words: without them the rest reads as nothing.
    backup::write(backup::PANIC_RECORD, 0);
    backup::write(backup::FAULT_RECORD, 0);
    backup::release();
    let report = CrashReport {
        panic,
        fault,
        reset_cause: ResetCause::from_flags(flags),
    };
    critical_section::with(|cs| REPORT.replace(cs, Some(report)));
}

/// This boot's crash report: the reset's cause, and the panic or fault before it.
#[cfg(feature = "link-native")]
pub fn report() -> Option<CrashReport> {
    critical_section::with(|cs| REPORT.borrow_ref(cs).clone())
}

/// Whether this boot's report holds a panic, or a fault with or without its frame: the bench
/// crash's next step ([`bench_crash`]).
#[cfg(feature = "bench-crash")]
fn kept() -> (bool, Option<bool>) {
    critical_section::with(|cs| {
        let report = REPORT.borrow_ref(cs);
        let report = report.as_ref();
        (
            report.is_some_and(|report| report.panic.is_some()),
            report.and_then(|report| report.fault.map(|fault| fault.frame.is_some())),
        )
    })
}

/// Lets a crash from now on restart the board; the heartbeat calls it at [`SETTLE_S`].
pub fn settle() {
    SETTLED.store(true, Ordering::Relaxed);
}

/// The reset flags, then cleared: they stay set across resets until cleared, several at once.
fn read_reset_flags() -> ResetFlags {
    let rsr = pac::RCC.rsr().read();
    // RMVF clears them; RM0433 has software set it and reset it, so the next reset's flags land.
    pac::RCC.rsr().modify(|w| w.set_rmvf(true));
    pac::RCC.rsr().modify(|w| w.set_rmvf(false));
    ResetFlags {
        power_on: rsr.porrstf(),
        brownout: rsr.borrstf(),
        pin: rsr.pinrstf(),
        software: rsr.sftrstf(),
        watchdog: rsr.iwdg1rstf(),
        window_watchdog: rsr.wwdg1rstf(),
        low_power: rsr.lpwrrstf(),
    }
}

fn read_words<const N: usize>(first: usize) -> [u32; N] {
    let mut words = [0; N];
    for (offset, word) in words.iter_mut().enumerate() {
        *word = backup::read(first + offset);
    }
    words
}

/// Writes `words` from register `first`, the first word (the magic) last.
fn write_words(first: usize, words: &[u32]) {
    for (offset, word) in words.iter().enumerate().skip(1) {
        backup::write(first + offset, *word);
    }
    if let Some(magic) = words.first() {
        backup::write(first, *magic);
    }
}

/// Ends a panic at `location`: records it (an unknown one as an empty file at line 0), then
/// [`after_crash`]. A nested panic records nothing.
#[inline(never)]
pub fn on_panic(location: Option<&Location<'_>>) -> ! {
    cortex_m::interrupt::disable();
    if !PANICKING.swap(true, Ordering::Relaxed) {
        let location = location.map_or_else(|| PanicLocation::new("", 0, 0), PanicLocation::from);
        let words: [u32; PANIC_RECORD_WORDS] = location.to_words();
        write_words(backup::PANIC_RECORD, &words);
    }
    after_crash()
}

/// Ends a crash: restarts the board once it has settled, off the USB bus first as a requested
/// restart is; before then lights red alone and stops. Interrupts must be off.
pub fn after_crash() -> ! {
    if SETTLED.load(Ordering::Relaxed) {
        reboot::reset_now();
    }
    // Red alone (PE3 low, green and blue high), so a crash can't leave a stale blue. Before
    // `init` configures the LEDs these writes have no visible effect. BSRR writes set or reset
    // the named pins only.
    pac::GPIOE.bsrr().write(|w| {
        w.set_br(3, true);
        w.set_bs(4, true);
        w.set_bs(5, true);
    });
    loop {
        cortex_m::asm::wfi();
    }
}

/// Words the fault handler's stack holds: what [`record_fault`] needs, with room to spare.
const FAULT_STACK_WORDS: usize = 256;

/// The stack [`HardFault`] runs [`record_fault`] on, apart from the one that faulted: a stack
/// that overflowed leaves the stack pointer outside any memory, where the handler's first push
/// would fault again and lock the core up (an ARMv7-M fault inside `HardFault`), and a frame near
/// the stack's top would be overwritten before it was read. In `u64`s for the 8-byte alignment
/// the ABI asks of a stack.
static mut FAULT_STACK: [u64; FAULT_STACK_WORDS / 2] = [0; FAULT_STACK_WORDS / 2];

// The `HardFault` vector, in place of cortex-m-rt's (which calls its handler on the stack that
// faulted). It touches no stack: it takes the stack pointer that was in use (bit 2 of the
// exception return value in LR says which), moves to `FAULT_STACK`, and branches to
// `record_fault` with that pointer.
core::arch::global_asm!(
    ".section .text.HardFault, \"ax\"",
    ".global HardFault",
    ".type HardFault, %function",
    ".thumb_func",
    "HardFault:",
    "    mrs r0, MSP",
    "    tst lr, #4",
    "    it ne",
    "    mrsne r0, PSP",
    "    movw r2, #:lower16:{stack}",
    "    movt r2, #:upper16:{stack}",
    "    add r2, r2, #{stack_bytes}",
    "    msr MSP, r2",
    "    b {record}",
    ".size HardFault, . - HardFault",
    stack = sym FAULT_STACK,
    stack_bytes = const FAULT_STACK_WORDS * 4,
    record = sym record_fault,
);

unsafe extern "C" {
    /// The stack's top and bottom, from `memory.x`.
    static _stack_start: u32;
    static _stack_end: u32;
}

/// Bytes the processor stacks on taking an exception: r0–r3, r12, LR, PC, xPSR.
const EXCEPTION_FRAME_BYTES: u32 = 32;

/// Records a processor fault and ends it ([`after_crash`]): entered from [`HardFault`] on its own
/// stack, with `sp` the stack pointer the fault left (its stacked frame's address).
///
/// The frame is read only when `sp` lies inside the stack with a whole frame above it: a stack
/// that overflowed leaves it below, where reading would fault again.
extern "C" fn record_fault(sp: u32) -> ! {
    cortex_m::interrupt::disable();
    // SAFETY: the SCB's fault registers are read-only status, read with interrupts off.
    let scb = unsafe { &*SCB::PTR };
    let stack_top = core::ptr::addr_of!(_stack_start) as u32;
    let stack_bottom = core::ptr::addr_of!(_stack_end) as u32;
    let frame_inside_stack =
        sp >= stack_bottom && sp <= stack_top.saturating_sub(EXCEPTION_FRAME_BYTES);
    let frame = (frame_inside_stack && sp.is_multiple_of(4)).then(|| {
        let frame = sp as *const u32;
        // SAFETY: the frame's 8 words lie inside the stack's RAM, checked above, and 4-byte
        // aligned; word 5 is the stacked LR, 6 the PC, 7 xPSR.
        unsafe {
            FaultFrame {
                lr: frame.add(5).read_volatile(),
                pc: frame.add(6).read_volatile(),
                xpsr: frame.add(7).read_volatile(),
            }
        }
    });
    let record = FaultRecord {
        frame,
        sp,
        cfsr: scb.cfsr.read(),
        hfsr: scb.hfsr.read(),
        mmfar: scb.mmfar.read(),
        bfar: scb.bfar.read(),
    };
    let words: [u32; FAULT_RECORD_WORDS] = record.to_words();
    write_words(backup::FAULT_RECORD, &words);
    after_crash()
}

/// `bench-crash`: walks one crash a boot, 15 s after boot (settled, so each restarts the
/// board): a panic; after a boot that read a panic, a read of unmapped memory (a fault with its
/// frame); after one that read that, a stack overflow (a fault without one); after that, none.
#[cfg(feature = "bench-crash")]
pub fn bench_crash() {
    match kept() {
        (false, None) => panic!("bench-crash"),
        (true, None) => {
            // Reserved space past DTCM's 128 KB, before AXI SRAM: a precise bus fault.
            const UNMAPPED: *const u32 = 0x2002_0000 as *const u32;
            // SAFETY: none: the read is meant to fault.
            let _ = unsafe { UNMAPPED.read_volatile() };
        }
        (_, Some(true)) => {
            overflow(0);
        }
        (_, Some(false)) => {}
    }
}

/// Recurses until the stack runs off DTCM's bottom.
#[cfg(feature = "bench-crash")]
#[allow(unconditional_recursion)]
#[inline(never)]
fn overflow(depth: u32) -> u32 {
    let frame = core::hint::black_box([depth; 64]);
    overflow(depth.wrapping_add(1)).wrapping_add(frame[0])
}
