//! The params kept across a power cycle, in two sectors of the internal flash's bank 2: the
//! board's side of [`lapwing_drivers::param_store`], which holds the logic (what loads, when a
//! job may start, the write order). Here: the flash ([`BoardFlash`], its reads guarded against
//! ECC faults), the `param_save` task's body ([`run`]), and the link's view of the store.
//!
//! | Sector | Address | Holds |
//! |---|---|---|
//! | bank 2, 5 | [`SLOT_A`] `0x081A_0000` | record A |
//! | bank 2, 6 | [`SLOT_B`] `0x081C_0000` | record B |
//! | bank 2, 7 | `0x081E_0000` | left free: the board-debug skill's fault-record scratch |
//!
//! The firmware runs from bank 1, which `memory.x` caps it to. The H743 reads one bank while it
//! erases or programs the other (RM0433 Rev 9, §4.3.7), so a save's erase, about 2 s, stalls
//! neither the code nor the loop (`docs/findings/ark-fpv-flash-store.md`).
//!
//! Every read of a sector goes through [`read_word`], which survives a word whose
//! error-correcting code fails (a write cut short by a power cut, or a word programmed twice):
//! such a read is a bus fault, which would otherwise restart the board on every boot. The word
//! then reads as unreadable, and its sector as holding no record.

use embassy_stm32::flash::{self, Flash};
use embassy_stm32::interrupt::{InterruptExt, Priority};
use embassy_stm32::peripherals::FLASH;
use embassy_stm32::{Peri, bind_interrupts, pac};
use lapwing_drivers::flash_store::{MAX_PAYLOAD_BYTES, MAX_RECORD_BYTES, Slot, WORD_BYTES};
use lapwing_drivers::param_store::{self, Job, ParamStore, RecordFlash, Unreadable};
#[cfg(feature = "link-native")]
use lapwing_drivers::param_store::{Activity, Boot, Failure, Refusal};
#[cfg(feature = "link-native")]
use lapwing_link::diagnostics::{
    ParamStoreStatus, StoreActivity, StoreBoot, StoreFailure, StoreReply, StoreSlot,
};

bind_interrupts!(struct Irqs {
    FLASH => flash::InterruptHandler;
});

/// Sector 5 of bank 2: record A.
pub const SLOT_A: u32 = 0x081A_0000;
/// Sector 6 of bank 2: record B.
pub const SLOT_B: u32 = 0x081C_0000;
/// A sector of the H743's flash (RM0433 Rev 9, §4.3.4).
const SECTOR_BYTES: u32 = 128 * 1024;
/// Where embassy's flash offsets count from.
const FLASH_BASE: u32 = 0x0800_0000;

/// The store, its payload buffer `'static` (in `init`'s locals).
pub type Store = ParamStore<'static>;
/// One record's bytes: a sector read at boot, or the record a save writes.
pub type Record = [u8; MAX_RECORD_BYTES];
/// A record's payload, as a save lays it out.
pub type Payload = [u8; MAX_PAYLOAD_BYTES];

/// Bank 2's sectors 5 and 6, through embassy's async flash driver.
pub struct BoardFlash {
    flash: Flash<'static>,
    #[cfg(feature = "bench-param-fault")]
    cut: bench::CutState,
}

impl BoardFlash {
    /// The flash driver, its interrupt at `priority` (the drivers' level, above the tasks).
    pub fn new(p: Peri<'static, FLASH>, priority: Priority) -> Self {
        pac::Interrupt::FLASH.set_priority(priority);
        Self {
            flash: Flash::new(p, Irqs),
            #[cfg(feature = "bench-param-fault")]
            cut: bench::CutState::default(),
        }
    }
}

impl RecordFlash for BoardFlash {
    type Error = flash::Error;

    fn read_word(
        &mut self,
        slot: Slot,
        offset: usize,
        out: &mut [u8; WORD_BYTES],
    ) -> Result<(), Unreadable> {
        read_word(slot_address(slot) + offset as u32, out)
    }

    async fn erase(&mut self, slot: Slot) -> Result<(), Self::Error> {
        let offset = slot_address(slot) - FLASH_BASE;
        #[cfg(feature = "bench-param-fault")]
        self.cut.before_erase(&mut self.flash, offset).await;
        self.flash.erase(offset, offset + SECTOR_BYTES).await
    }

    async fn program(
        &mut self,
        slot: Slot,
        offset: usize,
        bytes: &[u8],
    ) -> Result<(), Self::Error> {
        let offset = slot_address(slot) - FLASH_BASE + offset as u32;
        #[cfg(feature = "bench-param-fault")]
        self.cut
            .before_program(&mut self.flash, offset, bytes)
            .await;
        self.flash.write(offset, bytes).await
    }
}

/// Carries out `job`, from the `param_save` task: `store` locked only to copy the payload out
/// and to record the outcome, never across a flash operation. `record` and `scratch` are the
/// task's buffers: the record it writes, and the payload's copy.
pub async fn run(
    job: Job,
    flash: &mut BoardFlash,
    store: &mut impl rtic::Mutex<T = &'static mut Store>,
    record: &mut Record,
    scratch: &mut Record,
) {
    let outcome = match job {
        Job::Save => {
            let bytes = store.lock(|store| {
                let payload = store.payload();
                scratch[..payload.len()].copy_from_slice(payload);
                payload.len()
            });
            #[cfg(feature = "bench-param-fault")]
            flash.cut.arm();
            param_store::save(flash, &scratch[..bytes], record).await
        }
        Job::Erase => param_store::erase(flash).await,
    };
    store.lock(|store| store.finish(outcome));
}

/// The store's state as the link reports it.
#[cfg(feature = "link-native")]
pub fn status(store: &Store) -> ParamStoreStatus {
    let boot = match store.boot() {
        Boot::Empty => StoreBoot::Empty,
        Boot::Invalid => StoreBoot::Invalid,
        Boot::Loaded {
            slot,
            sequence,
            report,
        } => StoreBoot::Loaded {
            slot: match slot {
                Slot::A => StoreSlot::A,
                Slot::B => StoreSlot::B,
            },
            sequence,
            stored: report.stored,
            applied: report.applied,
            unknown: report.unknown,
            rejected: report.rejected,
        },
    };
    let activity = match store.activity() {
        Activity::Idle => StoreActivity::Idle,
        Activity::Saving => StoreActivity::Saving,
        Activity::Saved { sequence, stored } => StoreActivity::Saved { sequence, stored },
        Activity::Erasing => StoreActivity::Erasing,
        Activity::Erased => StoreActivity::Erased,
        Activity::Failed(failure) => StoreActivity::Failed(match failure {
            Failure::Erase => StoreFailure::Erase,
            Failure::Program => StoreFailure::Program,
            Failure::Verify => StoreFailure::Verify,
        }),
    };
    ParamStoreStatus { boot, activity }
}

/// The link's answer to a save or erase request [`ParamStore::start`] answered with `result`.
#[cfg(feature = "link-native")]
pub fn reply(result: Result<(), Refusal>) -> StoreReply {
    match result {
        Ok(()) => StoreReply::Started,
        Err(Refusal::Armed) => StoreReply::RefusedArmed,
        Err(Refusal::Busy) => StoreReply::Busy,
        Err(Refusal::TooLarge) => StoreReply::Failed(StoreFailure::TooLarge),
        Err(Refusal::ParamCount) => StoreReply::Failed(StoreFailure::ParamCount),
        Err(Refusal::NameTooLong) => StoreReply::Failed(StoreFailure::NameTooLong),
    }
}

fn slot_address(slot: Slot) -> u32 {
    match slot {
        Slot::A => SLOT_A,
        Slot::B => SLOT_B,
    }
}

/// Reads the flash word at `address` (in bank 2, 32-byte aligned) into `out`, surviving a word
/// whose error-correcting code fails.
///
/// Such a read sets DBECCERR2 and answers each beat with a bus error (RM0433 Rev 9, §4.7.7),
/// which the Cortex-M7 raises as a precise data bus fault. With FAULTMASK set the processor
/// runs at priority -1, and with SCB's CCR.BFHFNMIGN set it ignores a precise data bus fault
/// there, only recording it in the BFSR (ARMv7-M Architecture Reference Manual, B3.2.8). On
/// the bench a double-error word read this way set PRECISERR, BFARVALID with BFAR on the word,
/// and DBECCERR2, and the board ran on (`docs/findings/ark-fpv-flash-store.md`). A word with a
/// single wrong bit reads corrected, with SNECCERR2 set, and counts as read.
fn read_word(address: u32, out: &mut [u8; WORD_BYTES]) -> Result<(), Unreadable> {
    /// The Configurable Fault Status Register; its bits 8..16 are the BFSR.
    const CFSR: *mut u32 = 0xE000_ED28 as *mut u32;
    const BFSR_MASK: u32 = 0x0000_FF00;
    /// PRECISERR and IMPRECISERR in the CFSR.
    const BUS_ERRORS: u32 = (1 << 9) | (1 << 10);
    /// The Configuration and Control Register, and its BFHFNMIGN bit.
    const CCR: *mut u32 = 0xE000_ED14 as *mut u32;
    const BFHFNMIGN: u32 = 1 << 8;

    let bank = pac::FLASH.bank(1);
    let mut words = [0u32; WORD_BYTES / 4];
    // SAFETY: the System Control Block's CCR and CFSR are written only here and by the fault
    // handlers, which can't run inside the FAULTMASK window; the window holds plain loads from
    // bank 2, whose faults it masks, and restores CCR before it closes.
    let (bus_errors, double_error) = unsafe {
        CFSR.write_volatile(BFSR_MASK);
        bank.ccr().write(|w| {
            w.set_clr_dbeccerr(true);
            w.set_clr_sneccerr(true);
        });
        core::arch::asm!("cpsid f", options(nomem, nostack));
        let ccr = CCR.read_volatile();
        CCR.write_volatile(ccr | BFHFNMIGN);
        cortex_m::asm::dsb();
        cortex_m::asm::isb();
        for (index, word) in words.iter_mut().enumerate() {
            *word = core::ptr::read_volatile((address as *const u32).add(index));
        }
        cortex_m::asm::dsb();
        CCR.write_volatile(ccr);
        cortex_m::asm::dsb();
        cortex_m::asm::isb();
        let bus_errors = CFSR.read_volatile() & BUS_ERRORS;
        let double_error = bank.sr().read().dbeccerr();
        CFSR.write_volatile(BFSR_MASK);
        bank.ccr().write(|w| {
            w.set_clr_dbeccerr(true);
            w.set_clr_sneccerr(true);
        });
        core::arch::asm!("cpsie f", options(nomem, nostack));
        (bus_errors, double_error)
    };
    if bus_errors != 0 || double_error {
        return Err(Unreadable);
    }
    for (chunk, word) in out.as_chunks_mut::<4>().0.iter_mut().zip(words) {
        chunk.copy_from_slice(&word.to_le_bytes());
    }
    Ok(())
}

/// `bench-param-fault`: each save is cut by a reset at the next point of [`Cut`](bench::Cut),
/// walking them one save at a time; the next boot must load the record before. The step
/// survives the reset in an RTC backup register. The cuts assume a save of at least one
/// changed param: a payload program, then the header's.
#[cfg(feature = "bench-param-fault")]
mod bench {
    use embassy_futures::select::{Either, select};
    use embassy_stm32::flash::Flash;
    use rtic_monotonics::fugit::ExtU32;
    use rtic_monotonics::systick::prelude::*;

    use super::{SECTOR_BYTES, WORD_BYTES};
    use crate::{Mono, backup};

    /// Where a save is cut.
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub enum Cut {
        /// 0.5 s into the sector's erase (about 2 s).
        MidErase,
        /// Once erased, before any word is written.
        AfterErase,
        /// Half the payload's words written.
        MidPayload,
        /// The payload written, not the header.
        BeforeHeader,
        /// The header's word programmed twice, over two patterns whose error-correcting codes
        /// combine into a double error on the bench board: the boot's read of it faults.
        CorruptHeader,
        /// None: the save completes.
        None,
    }

    const CUTS: [Cut; 6] = [
        Cut::MidErase,
        Cut::AfterErase,
        Cut::MidPayload,
        Cut::BeforeHeader,
        Cut::CorruptHeader,
        Cut::None,
    ];

    /// The running save's cut and how many program calls it has made.
    #[derive(Default)]
    pub struct CutState {
        cut: Option<Cut>,
        programs: usize,
    }

    impl CutState {
        /// Takes this save's cut, moving the step on for the next.
        pub fn arm(&mut self) {
            let step = backup::read(backup::BENCH_STEP) as usize % CUTS.len();
            backup::write(backup::BENCH_STEP, (step + 1) as u32);
            self.cut = Some(CUTS[step]);
            self.programs = 0;
        }

        /// Starts the erase at `offset` and resets 0.5 s in, for [`Cut::MidErase`].
        pub async fn before_erase(&mut self, flash: &mut Flash<'static>, offset: u32) {
            if self.cut != Some(Cut::MidErase) {
                return;
            }
            let erase = flash.erase(offset, offset + SECTOR_BYTES);
            if let Either::Second(()) = select(erase, Mono::delay(500u32.millis())).await {
                cortex_m::peripheral::SCB::sys_reset();
            }
        }

        /// Cuts before or inside this save's program calls: the payload's (the first), then
        /// the header's.
        pub async fn before_program(
            &mut self,
            flash: &mut Flash<'static>,
            offset: u32,
            bytes: &[u8],
        ) {
            let call = self.programs;
            self.programs += 1;
            match (self.cut, call) {
                (Some(Cut::AfterErase), 0) | (Some(Cut::BeforeHeader), 1) => {
                    cortex_m::peripheral::SCB::sys_reset()
                }
                (Some(Cut::MidPayload), 0) => {
                    // Half the words, rounded down: a payload of two or more words cuts between them.
                    let half = bytes.len() / WORD_BYTES / 2 * WORD_BYTES;
                    let _ = flash.write(offset, &bytes[..half]).await;
                    cortex_m::peripheral::SCB::sys_reset()
                }
                (Some(Cut::CorruptHeader), 1) => {
                    // All ones but the first `u32` zeroed, then all ones but the second: a
                    // double error on the bench board's flash.
                    let mut first = [0xFF; WORD_BYTES];
                    first[..4].fill(0);
                    let mut second = [0xFF; WORD_BYTES];
                    second[4..8].fill(0);
                    let _ = flash.write(offset, &first).await;
                    let _ = flash.write(offset, &second).await;
                    cortex_m::peripheral::SCB::sys_reset()
                }
                _ => {}
            }
        }
    }
}
