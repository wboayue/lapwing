//! The params kept across a power cycle, in two sectors of the internal flash's bank 2.
//!
//! At boot, before the first tick, [`load`] takes a snapshot of the firmware's defaults, reads
//! both sectors, and applies the newest valid record's params
//! ([`flash_store`], [`param_image`]). On the link's request, between ticks, [`request`] lays out
//! the params that differ from those defaults, and the `param_save` task ([`run`]) erases the
//! sector not holding the newest record, writes the new one there (its payload, then its header
//! last), and reads it back. A power cut at any point leaves the newest record whole in the
//! other sector, which the next boot loads. The companion decides when to save (the bridge's
//! autosave); the board only refuses while armed.
//!
//! | Sector | Address | Holds |
//! |---|---|---|
//! | bank 2, 5 | [`SLOT_A`] `0x081A_0000` | record A |
//! | bank 2, 6 | [`SLOT_B`] `0x081C_0000` | record B |
//! | bank 2, 7 | `0x081E_0000` | left free: the board-debug skill's fault-record scratch |
//!
//! The firmware runs from bank 1, which `memory.x` caps it to. The H743 reads one bank while it
//! erases or programs the other (RM0433 Rev 9, §4.3.7), so a save's erase, about 2 s, stalls
//! neither the code nor the loop: on the bench, 17 erases ran with no overrun and the IMU read
//! on rate (`docs/findings/ark-fpv-flash-store.md`).
//!
//! Every read of a sector goes through [`read_word`], which survives a word whose error-correcting
//! code fails (a write cut short by a power cut, or a word programmed twice): such a read is a
//! bus fault, which would otherwise restart the board on every boot. The word then counts as
//! unreadable, and so does its sector.

use embassy_stm32::flash::{self, Flash};
use embassy_stm32::interrupt::{InterruptExt, Priority};
use embassy_stm32::peripherals::FLASH;
use embassy_stm32::{Peri, bind_interrupts, pac};
use lapwing::params::Params;
use lapwing_drivers::flash_store::{self, MAX_PAYLOAD_BYTES, MAX_RECORD_BYTES, Slot, WORD_BYTES};
use lapwing_drivers::param_image;
#[cfg(feature = "link-native")]
use lapwing_link::diagnostics::StoreReply;
use lapwing_link::diagnostics::{
    ParamStoreStatus, StoreActivity, StoreBoot, StoreFailure, StoreSlot,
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

/// The most params the board's flight loop may have: room for its defaults' snapshot. A build
/// with more loads nothing and fails every save (`TooLarge`), so the first bench check of such a
/// build shows it.
pub const MAX_BOARD_PARAMS: usize = 128;
const _: () = assert!(
    MAX_BOARD_PARAMS <= param_image::MAX_ENTRIES,
    "every param changed must fit one record"
);

/// One record's bytes: a sector read at boot, or the record a save writes.
pub type Record = [u8; MAX_RECORD_BYTES];
/// A record's payload, as a save lays it out.
pub type Payload = [u8; MAX_PAYLOAD_BYTES];

/// A request the `param_save` task carries out.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Job {
    /// Write [`Store`]'s payload as the next record.
    Save,
    /// Erase both sectors.
    Erase,
}

/// The store's state, shared by the flight task (status, starting a job) and the `param_save`
/// task (the job).
pub struct Store {
    /// The params' values when the flight loop was built: what a save compares against.
    defaults: [f32; MAX_BOARD_PARAMS],
    /// How many of `defaults` hold a param.
    params: usize,
    boot: StoreBoot,
    activity: StoreActivity,
    /// The newest valid record's sector and sequence; `None` with none.
    newest: Option<(Slot, u32)>,
    /// The payload a started save writes, laid out between ticks by [`request`]. A buffer of
    /// its own, zeroed (`.bss`): inside the store, its initializer would take 4 KB of flash.
    payload: &'static mut Payload,
    payload_bytes: usize,
}

impl Store {
    /// Empty, with `payload` its save buffer: nothing loaded, as under `hil`, which loads
    /// nothing.
    pub fn new(payload: &'static mut Payload) -> Self {
        Self {
            defaults: [0.0; MAX_BOARD_PARAMS],
            params: 0,
            boot: StoreBoot::Empty,
            activity: StoreActivity::Idle,
            newest: None,
            payload,
            payload_bytes: 0,
        }
    }

    /// What the boot loaded and the last job since.
    pub fn status(&self) -> ParamStoreStatus {
        ParamStoreStatus {
            boot: self.boot,
            activity: self.activity,
        }
    }
}

/// The flash driver, its interrupt at `priority` (the drivers' level, above the tasks).
pub fn flash(p: Peri<'static, FLASH>, priority: Priority) -> Flash<'static> {
    pac::Interrupt::FLASH.set_priority(priority);
    Flash::new(p, Irqs)
}

/// Takes the snapshot of `params`' defaults, then applies the newest valid record's, reading
/// each sector into its buffer. Runs in `init`, after the flight loop is built and before its
/// first tick. With more params than [`MAX_BOARD_PARAMS`] it loads nothing (the boot reads
/// `Invalid`), never stopping the boot over params.
pub fn load(
    params: &mut impl Params,
    store: &mut Store,
    sector_a: &mut Record,
    sector_b: &mut Record,
) {
    let Ok(count) = param_image::snapshot(params, &mut store.defaults) else {
        store.boot = StoreBoot::Invalid;
        return;
    };
    store.params = count;
    let a = read_record(SLOT_A, sector_a);
    let b = read_record(SLOT_B, sector_b);
    let Some(selected) = flash_store::select(a, b) else {
        let erased = |sector: &[u8]| {
            sector.len() >= WORD_BYTES && sector[..WORD_BYTES].iter().all(|&b| b == 0xFF)
        };
        store.boot = if erased(a) && erased(b) {
            StoreBoot::Empty
        } else {
            StoreBoot::Invalid
        };
        return;
    };
    store.newest = Some((selected.slot, selected.sequence));
    // A payload of a whole number of entries, which every save writes; anything else applies
    // nothing.
    let report = param_image::apply(params, selected.payload).unwrap_or_default();
    store.boot = StoreBoot::Loaded {
        slot: store_slot(selected.slot),
        sequence: selected.sequence,
        stored: report.stored,
        applied: report.applied,
        unknown: report.unknown,
        rejected: report.rejected,
    };
}

/// Starts `job` between ticks, refused while `armed` or while one runs: a save first lays out
/// the params that differ from their defaults, then `spawn` starts the `param_save` task with
/// the job. A task that won't spawn (the last job's still returning, though done) answers busy
/// and leaves the store as it was.
#[cfg(feature = "link-native")]
pub fn request(
    job: Job,
    armed: bool,
    params: &impl Params,
    store: &mut Store,
    spawn: impl FnOnce(Job) -> bool,
) -> StoreReply {
    if armed {
        return StoreReply::RefusedArmed;
    }
    if matches!(
        store.activity,
        StoreActivity::Saving | StoreActivity::Erasing
    ) {
        return StoreReply::Busy;
    }
    let started = match job {
        Job::Save => {
            let defaults = &store.defaults[..store.params];
            match param_image::encode_changed(params, defaults, store.payload) {
                Ok(bytes) => {
                    store.payload_bytes = bytes;
                    StoreActivity::Saving
                }
                // Every param changed fits a record (MAX_BOARD_PARAMS): reported, not panicked.
                Err(_) => {
                    store.activity = StoreActivity::Failed(StoreFailure::TooLarge);
                    return StoreReply::Started;
                }
            }
        }
        Job::Erase => StoreActivity::Erasing,
    };
    if !spawn(job) {
        return StoreReply::Busy;
    }
    store.activity = started;
    StoreReply::Started
}

/// Carries out `job`, from the `param_save` task: `store` locked only to copy the payload and
/// to record the outcome, never across a flash operation. `record` and `scratch` are the task's
/// buffers: the record it writes, and the payload's copy.
pub async fn run(
    job: Job,
    flash: &mut Flash<'static>,
    store: &mut impl rtic::Mutex<T = &'static mut Store>,
    record: &mut Record,
    scratch: &mut Record,
) {
    let outcome = match job {
        Job::Save => save(flash, store, record, scratch).await,
        Job::Erase => erase_both(flash)
            .await
            .map(|()| (StoreActivity::Erased, None)),
    };
    store.lock(|store| match outcome {
        Ok((activity, newest)) => {
            store.activity = activity;
            store.newest = newest;
        }
        Err(failure) => store.activity = StoreActivity::Failed(failure),
    });
}

/// A finished job's state and the newest record after it.
type Outcome = Result<(StoreActivity, Option<(Slot, u32)>), StoreFailure>;

/// Writes the payload [`request`] laid out as the record after the newest, in the other sector.
async fn save(
    flash: &mut Flash<'static>,
    store: &mut impl rtic::Mutex<T = &'static mut Store>,
    record: &mut Record,
    payload: &mut Record,
) -> Outcome {
    let (bytes, newest) = store.lock(|store| {
        payload[..store.payload_bytes].copy_from_slice(&store.payload[..store.payload_bytes]);
        (store.payload_bytes, store.newest)
    });
    let newest = newest.map(|(slot, sequence)| flash_store::Selection {
        slot,
        sequence,
        payload: &[],
    });
    let (slot, sequence) = flash_store::next_write(newest.as_ref());
    let image = flash_store::encode(sequence, &payload[..bytes], record)
        .map_err(|_| StoreFailure::TooLarge)?;
    let address = slot_address(slot);
    let offset = address - FLASH_BASE;

    #[cfg(feature = "bench-param-fault")]
    let cut = bench::next_cut();
    #[cfg(feature = "bench-param-fault")]
    if cut == bench::Cut::MidErase {
        bench::cut_mid_erase(flash, offset).await;
    }
    flash
        .erase(offset, offset + SECTOR_BYTES)
        .await
        .map_err(|_| StoreFailure::Erase)?;
    // Payload first, header last: the record is valid only once whole.
    let words = image.payload_words();
    let half = (words.len() / WORD_BYTES / 2) * WORD_BYTES;
    #[cfg(feature = "bench-param-fault")]
    bench::cut_if(cut, bench::Cut::AfterErase);
    program(flash, offset + WORD_BYTES as u32, &words[..half]).await?;
    #[cfg(feature = "bench-param-fault")]
    bench::cut_if(cut, bench::Cut::MidPayload);
    program(flash, offset + (WORD_BYTES + half) as u32, &words[half..]).await?;
    #[cfg(feature = "bench-param-fault")]
    bench::cut_if(cut, bench::Cut::BeforeHeader);
    #[cfg(feature = "bench-param-fault")]
    if cut == bench::Cut::CorruptHeader {
        bench::corrupt_header(flash, offset).await;
    }
    program(flash, offset, image.header()).await?;
    verify(address, image.bytes())?;
    let stored = (bytes / param_image::ENTRY_BYTES) as u16;
    Ok((
        StoreActivity::Saved { sequence, stored },
        Some((slot, sequence)),
    ))
}

/// Programs `bytes` (whole words) at `offset` from the flash's base.
async fn program(
    flash: &mut Flash<'static>,
    offset: u32,
    bytes: &[u8],
) -> Result<(), StoreFailure> {
    if bytes.is_empty() {
        return Ok(());
    }
    flash
        .write(offset, bytes)
        .await
        .map_err(|_| StoreFailure::Program)
}

/// Erases both sectors: the next boot finds none and flies the defaults.
async fn erase_both(flash: &mut Flash<'static>) -> Result<(), StoreFailure> {
    for address in [SLOT_A, SLOT_B] {
        let offset = address - FLASH_BASE;
        flash
            .erase(offset, offset + SECTOR_BYTES)
            .await
            .map_err(|_| StoreFailure::Erase)?;
    }
    Ok(())
}

/// Reads the record at `address` back and compares it with what was written.
fn verify(address: u32, written: &[u8]) -> Result<(), StoreFailure> {
    let mut word = [0u8; WORD_BYTES];
    for (index, expected) in written.as_chunks::<WORD_BYTES>().0.iter().enumerate() {
        read_word(address + (index * WORD_BYTES) as u32, &mut word)
            .map_err(|_| StoreFailure::Verify)?;
        if &word != expected {
            return Err(StoreFailure::Verify);
        }
    }
    Ok(())
}

fn slot_address(slot: Slot) -> u32 {
    match slot {
        Slot::A => SLOT_A,
        Slot::B => SLOT_B,
    }
}

fn store_slot(slot: Slot) -> StoreSlot {
    match slot {
        Slot::A => StoreSlot::A,
        Slot::B => StoreSlot::B,
    }
}

/// Reads the record at `address` into `buffer`: its header word, then the payload's words its
/// length names (bounded by the record's capacity). An unreadable word makes the whole sector
/// unreadable: an empty slice, which [`flash_store::select`] reads as no record.
fn read_record(address: u32, buffer: &mut Record) -> &[u8] {
    let (header, _) = buffer.split_at_mut(WORD_BYTES);
    if read_word(address, header).is_err() {
        return &[];
    }
    let length = u32::from_le_bytes([header[12], header[13], header[14], header[15]]) as usize;
    let length = WORD_BYTES + length.min(MAX_PAYLOAD_BYTES).next_multiple_of(WORD_BYTES);
    for offset in (WORD_BYTES..length).step_by(WORD_BYTES) {
        if read_word(
            address + offset as u32,
            &mut buffer[offset..offset + WORD_BYTES],
        )
        .is_err()
        {
            return &[];
        }
    }
    &buffer[..length]
}

/// A flash word whose error-correcting code failed: two or more bits wrong, which it can't
/// correct (RM0433 Rev 9, §4.7.7).
#[derive(Debug)]
struct EccError;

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
fn read_word(address: u32, out: &mut [u8]) -> Result<(), EccError> {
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
        return Err(EccError);
    }
    for (chunk, word) in out.as_chunks_mut::<4>().0.iter_mut().zip(words) {
        chunk.copy_from_slice(&word.to_le_bytes());
    }
    Ok(())
}

/// `bench-param-fault`: each save is cut at the next point of [`Cut`], by a reset, walking
/// them one save at a time; the next boot must load the record before. The step survives the
/// reset in an RTC backup register.
#[cfg(feature = "bench-param-fault")]
mod bench {
    use embassy_futures::select::{Either, select};
    use embassy_stm32::flash::Flash;
    use rtic_monotonics::fugit::ExtU32;
    use rtic_monotonics::systick::prelude::*;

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

    /// This save's cut, moving the step on for the next.
    pub fn next_cut() -> Cut {
        let step = backup::read(backup::BENCH_STEP) as usize % CUTS.len();
        backup::write(backup::BENCH_STEP, (step + 1) as u32);
        CUTS[step]
    }

    /// Resets the board if this save's cut is `at`.
    pub fn cut_if(cut: Cut, at: Cut) {
        if cut == at {
            cortex_m::peripheral::SCB::sys_reset();
        }
    }

    /// Starts the erase at `offset` and resets 0.5 s in.
    pub async fn cut_mid_erase(flash: &mut Flash<'static>, offset: u32) {
        let erase = flash.erase(offset, offset + super::SECTOR_BYTES);
        if let Either::Second(()) = select(erase, Mono::delay(500u32.millis())).await {
            cortex_m::peripheral::SCB::sys_reset();
        }
    }

    /// Programs the header's word twice: all ones but its first `u32` zeroed, then all ones but
    /// its second, which read back as a double error on the bench board's flash, then resets.
    pub async fn corrupt_header(flash: &mut Flash<'static>, offset: u32) {
        let mut first = [0xFF; super::WORD_BYTES];
        first[..4].fill(0);
        let mut second = [0xFF; super::WORD_BYTES];
        second[4..8].fill(0);
        let _ = flash.write(offset, &first).await;
        let _ = flash.write(offset, &second).await;
        cortex_m::peripheral::SCB::sys_reset();
    }
}
