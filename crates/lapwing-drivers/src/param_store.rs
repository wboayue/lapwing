//! A board's params kept across a power cycle: loading them at boot, and saving or erasing
//! them on request, over two flash sectors a board reaches through [`RecordFlash`].
//!
//! [`ParamStore`] holds the state the flight task reads and changes between ticks: what the
//! boot loaded ([`Boot`]), the last job ([`Activity`]), the defaults the params had when the
//! flight loop was built, and the payload a requested save writes. The jobs themselves,
//! [`save`] and [`erase`], are async functions of the flash alone, run by a task below the
//! flight loop's; they take the store's state only as arguments and hand back an [`Outcome`],
//! so a board holds no lock across a flash operation:
//!
//! 1. Between ticks, [`ParamStore::start`] refuses a job while armed or while one runs, lays out
//!    a save's payload (the params changed from their defaults, [`param_image`]), and spawns
//!    the job's task through a callback.
//! 2. The task copies [`ParamStore::payload`] out and runs [`save`] (or [`erase`]).
//! 3. It hands the outcome back with [`ParamStore::finish`].
//!
//! [`save`] finds where to write from the flash itself, not from state kept in RAM: it reads
//! both sectors, writes the sector not holding the newest valid record, payload first and
//! header last, then reads the record back. So a power cut, or a failed save or erase, at any
//! point leaves the newest record of the sectors whole or the one before it, which the next
//! boot's [`ParamStore::load`] picks ([`flash_store`]).
//!
//! ```
//! # use core::pin::pin;
//! # use core::task::{Context, Poll, Waker};
//! use lapwing::params::Params;
//! use lapwing::stabilizers::copter::{CopterStabilizer, CopterStabilizerConfig};
//! use lapwing_drivers::flash_store::{MAX_PAYLOAD_BYTES, MAX_RECORD_BYTES, Slot, WORD_BYTES};
//! use lapwing_drivers::param_store::{self, Activity, Boot, Job, ParamStore, RecordFlash, Unreadable};
//!
//! /// Two sectors in RAM: a test double for a board's flash.
//! struct RamFlash([[u8; 8192]; 2]);
//!
//! impl RecordFlash for RamFlash {
//!     type Error = ();
//!     fn read_word(&mut self, slot: Slot, offset: usize, out: &mut [u8; WORD_BYTES]) -> Result<(), Unreadable> {
//!         out.copy_from_slice(&self.0[slot as usize][offset..offset + WORD_BYTES]);
//!         Ok(())
//!     }
//!     async fn erase(&mut self, slot: Slot) -> Result<(), ()> {
//!         self.0[slot as usize].fill(0xFF);
//!         Ok(())
//!     }
//!     async fn program(&mut self, slot: Slot, offset: usize, bytes: &[u8]) -> Result<(), ()> {
//!         self.0[slot as usize][offset..offset + bytes.len()].copy_from_slice(bytes);
//!         Ok(())
//!     }
//! }
//!
//! # fn block_on<F: Future>(future: F) -> F::Output {
//! #     let mut future = pin!(future);
//! #     let mut context = Context::from_waker(Waker::noop());
//! #     loop {
//! #         if let Poll::Ready(output) = future.as_mut().poll(&mut context) { return output; }
//! #     }
//! # }
//! let mut flash = RamFlash([[0xFF; 8192]; 2]);
//! let (mut a, mut b) = ([0; MAX_RECORD_BYTES], [0; MAX_RECORD_BYTES]);
//! let mut payload = [0; MAX_PAYLOAD_BYTES];
//! let mut stabilizer = CopterStabilizer::new(CopterStabilizerConfig::default());
//!
//! let mut store = ParamStore::new(&mut payload);
//! store.load(&mut stabilizer, &mut flash, &mut a, &mut b);
//! assert_eq!(store.boot(), Boot::Empty);
//!
//! // A tuner changes a gain, then asks for a save; the board's task runs it.
//! stabilizer.set_param("STAB_RATE_RLL_P", 0.2).unwrap();
//! assert_eq!(store.start(Job::Save, false, &stabilizer, |_| true), Ok(()));
//! let job_payload = store.payload().to_vec();
//! let outcome = block_on(param_store::save(&mut flash, &job_payload, &mut a));
//! store.finish(outcome);
//! assert_eq!(store.activity(), Activity::Saved { sequence: 0, stored: 1 });
//!
//! // The next boot builds the defaults again and loads the gain over them.
//! let mut rebooted = CopterStabilizer::new(CopterStabilizerConfig::default());
//! let mut payload = [0; MAX_PAYLOAD_BYTES];
//! let mut store = ParamStore::new(&mut payload);
//! store.load(&mut rebooted, &mut flash, &mut a, &mut b);
//! assert_eq!(rebooted.param("STAB_RATE_RLL_P"), Some(0.2));
//! ```

use lapwing::params::Params;

use crate::flash_store::{self, MAX_PAYLOAD_BYTES, MAX_RECORD_BYTES, Slot, WORD_BYTES};
use crate::param_image::{self, ApplyReport, ENTRY_BYTES, ImageError, MAX_ENTRIES};

#[cfg(test)]
mod tests;

/// The two flash sectors a board keeps its records in, [`Slot::A`] and [`Slot::B`], each at
/// least [`MAX_RECORD_BYTES`] long; offsets count from a sector's start, in whole words.
// A board runs one executor on one core: no future is sent across threads, so the futures
// need no `Send` bound (as `embedded-hal-async` allows the same lint).
#[allow(async_fn_in_trait)]
pub trait RecordFlash {
    /// An erase's or program's failure.
    type Error;

    /// Reads the word at `offset` of `slot`'s sector into `out`. `Err` when the word can't be
    /// read: on the H743, its error-correcting code failed (a write cut short, or a word
    /// programmed twice). An unreadable word makes its sector hold no record.
    fn read_word(
        &mut self,
        slot: Slot,
        offset: usize,
        out: &mut [u8; WORD_BYTES],
    ) -> Result<(), Unreadable>;

    /// Erases `slot`'s sector, every byte to `0xFF`.
    async fn erase(&mut self, slot: Slot) -> Result<(), Self::Error>;

    /// Programs `bytes`, whole words, at `offset` of `slot`'s sector, each word once since its
    /// sector's erase.
    async fn program(&mut self, slot: Slot, offset: usize, bytes: &[u8])
    -> Result<(), Self::Error>;
}

/// A flash word [`RecordFlash::read_word`] couldn't read.
#[derive(Clone, Copy, Debug, PartialEq, Eq, thiserror::Error)]
#[error("flash word unreadable")]
pub struct Unreadable;

/// What the boot found in the sectors.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Boot {
    /// Both sectors' first words erased: no record, the params are the firmware's defaults.
    Empty,
    /// Something in the sectors but no valid record (corrupt, unreadable, or another format
    /// version): the params are the firmware's defaults.
    Invalid,
    /// The record in `slot` with `sequence`, applied over the defaults as `report` counts.
    Loaded {
        slot: Slot,
        sequence: u32,
        report: ApplyReport,
    },
}

/// The last job since boot.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Activity {
    /// None since boot.
    Idle,
    /// A save is running.
    Saving,
    /// A save wrote the record with `sequence`, holding `stored` params.
    Saved { sequence: u32, stored: u16 },
    /// An erase is running.
    Erasing,
    /// An erase cleared both sectors.
    Erased,
    /// The flash failed the last job; the newest record before it, if any, still loads.
    Failed(Failure),
}

/// How a job ended: what [`save`] and [`erase`] return, for [`ParamStore::finish`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Outcome {
    /// [`save`] wrote and read back the record with `sequence`, holding `stored` params.
    Saved { sequence: u32, stored: u16 },
    /// [`erase`] cleared both sectors.
    Erased,
    /// The flash failed the job.
    Failed(Failure),
}

/// Why the flash failed a job.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Failure {
    /// An erase failed.
    Erase,
    /// A program failed.
    Program,
    /// The record read back unreadable or not as written.
    Verify,
}

/// A job a board's task carries out.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Job {
    /// Write the params changed from their defaults as the next record ([`save`]).
    Save,
    /// Erase both sectors ([`erase`]): the next boot flies the defaults.
    Erase,
}

/// Why [`ParamStore::start`] didn't start a job. The store is as it was.
#[derive(Clone, Copy, Debug, PartialEq, Eq, thiserror::Error)]
pub enum Refusal {
    /// The motors are armed: the board writes its flash only on the ground.
    #[error("armed")]
    Armed,
    /// A job is still running, or its task couldn't be spawned.
    #[error("a save or erase is running")]
    Busy,
    /// More params changed from their defaults than one record holds.
    #[error("the changed params don't fit one record")]
    TooLarge,
    /// The board has more params than [`MAX_ENTRIES`], the defaults' snapshot: it can't tell
    /// which changed. A fault of the build.
    #[error("the params outnumber the defaults' snapshot")]
    ParamCount,
    /// A param's name is longer than an entry holds.
    #[error("a param's name doesn't fit an entry")]
    NameTooLong,
}

/// The param store's state: see the [module](self).
pub struct ParamStore<'a> {
    /// The params' values when the flight loop was built: what a save compares against.
    defaults: [f32; MAX_ENTRIES],
    /// How many of `defaults` hold a param; `None` when the params outnumber them.
    params: Option<usize>,
    boot: Boot,
    activity: Activity,
    /// The payload a started save writes, laid out by [`start`](Self::start).
    payload: &'a mut [u8; MAX_PAYLOAD_BYTES],
    payload_bytes: usize,
}

impl<'a> ParamStore<'a> {
    /// Nothing loaded yet, with `payload` the buffer a save's payload is laid out in.
    pub fn new(payload: &'a mut [u8; MAX_PAYLOAD_BYTES]) -> Self {
        Self {
            defaults: [0.0; MAX_ENTRIES],
            params: None,
            boot: Boot::Empty,
            activity: Activity::Idle,
            payload,
            payload_bytes: 0,
        }
    }

    /// Takes the snapshot of `params`' defaults, then applies the newest valid record of the
    /// sectors, reading each into its buffer. Call it once, after the flight loop is built and
    /// before its first tick. A board with more params than [`MAX_ENTRIES`] still loads, but
    /// refuses every save ([`Refusal::ParamCount`]).
    pub fn load(
        &mut self,
        params: &mut (impl Params + ?Sized),
        flash: &mut impl RecordFlash,
        sector_a: &mut [u8; MAX_RECORD_BYTES],
        sector_b: &mut [u8; MAX_RECORD_BYTES],
    ) {
        self.params = param_image::snapshot(params, &mut self.defaults).ok();
        let a = read_record(flash, Slot::A, sector_a);
        let b = read_record(flash, Slot::B, sector_b);
        self.boot = match flash_store::select(a, b) {
            Some(selected) => Boot::Loaded {
                slot: selected.slot,
                sequence: selected.sequence,
                // A payload not of whole entries, which no save writes, applies nothing.
                report: param_image::apply(params, selected.payload).unwrap_or_default(),
            },
            None if is_erased(a) && is_erased(b) => Boot::Empty,
            None => Boot::Invalid,
        };
    }

    /// What the boot loaded.
    pub fn boot(&self) -> Boot {
        self.boot
    }

    /// The last job since boot.
    pub fn activity(&self) -> Activity {
        self.activity
    }

    /// Starts `job` between ticks: refused while `armed` or while a job runs; a save first
    /// lays out the params that differ from their defaults. Then `spawn` starts the board's
    /// task with the job, returning whether it did; a task that won't spawn (the last job's
    /// still returning) refuses [`Refusal::Busy`]. On a refusal the activity and what
    /// [`payload`](Self::payload) returns are as they were; the buffer behind it may hold the
    /// refused layout, which no save reads.
    pub fn start(
        &mut self,
        job: Job,
        armed: bool,
        params: &(impl Params + ?Sized),
        spawn: impl FnOnce(Job) -> bool,
    ) -> Result<(), Refusal> {
        if armed {
            return Err(Refusal::Armed);
        }
        if matches!(self.activity, Activity::Saving | Activity::Erasing) {
            return Err(Refusal::Busy);
        }
        let (running, payload_bytes) = match job {
            Job::Save => {
                let count = self.params.ok_or(Refusal::ParamCount)?;
                let defaults = &self.defaults[..count];
                let bytes = param_image::encode_changed(params, defaults, self.payload).map_err(
                    |error| match error {
                        ImageError::NameTooLong => Refusal::NameTooLong,
                        // The params counted differently than at the snapshot.
                        ImageError::DefaultsMismatch { .. } => Refusal::ParamCount,
                        // Unreachable while the snapshot holds at most `MAX_ENTRIES` params,
                        // which fill the payload: a guard, not a path.
                        _ => Refusal::TooLarge,
                    },
                )?;
                (Activity::Saving, bytes)
            }
            Job::Erase => (Activity::Erasing, 0),
        };
        if !spawn(job) {
            return Err(Refusal::Busy);
        }
        self.activity = running;
        self.payload_bytes = payload_bytes;
        Ok(())
    }

    /// The payload the running save writes, for its task to copy out; empty when no save is
    /// running.
    pub fn payload(&self) -> &[u8] {
        if self.activity != Activity::Saving {
            return &[];
        }
        &self.payload[..self.payload_bytes]
    }

    /// Records how the running job ended.
    pub fn finish(&mut self, outcome: Outcome) {
        self.activity = match outcome {
            Outcome::Saved { sequence, stored } => Activity::Saved { sequence, stored },
            Outcome::Erased => Activity::Erased,
            Outcome::Failed(failure) => Activity::Failed(failure),
        };
    }
}

/// Writes `payload` as the next record: reads both sectors (into `record`) for the newest
/// valid record, erases the other sector, programs the payload's words, then the header's,
/// and reads the record back. `record` holds the record as written after.
pub async fn save(
    flash: &mut impl RecordFlash,
    payload: &[u8],
    record: &mut [u8; MAX_RECORD_BYTES],
) -> Outcome {
    let (slot, sequence) = next_write(flash, record);
    let Ok(image) = flash_store::encode(sequence, payload, record) else {
        // A payload longer than a record, which `start` never lays out.
        return Outcome::Failed(Failure::Program);
    };
    if flash.erase(slot).await.is_err() {
        return Outcome::Failed(Failure::Erase);
    }
    // Payload first, header last: the record is valid only once whole.
    let payload_words = image.payload_words();
    if !payload_words.is_empty()
        && flash
            .program(slot, WORD_BYTES, payload_words)
            .await
            .is_err()
    {
        return Outcome::Failed(Failure::Program);
    }
    if flash.program(slot, 0, image.header()).await.is_err() {
        return Outcome::Failed(Failure::Program);
    }
    if !reads_back(flash, slot, image.bytes()) {
        return Outcome::Failed(Failure::Verify);
    }
    Outcome::Saved {
        sequence,
        // At most MAX_ENTRIES entries in a record's payload.
        stored: (payload.len() / ENTRY_BYTES) as u16,
    }
}

/// Erases both sectors, A then B: the next boot flies the defaults. A failure leaves the other
/// sector as it was.
pub async fn erase(flash: &mut impl RecordFlash) -> Outcome {
    for slot in [Slot::A, Slot::B] {
        if flash.erase(slot).await.is_err() {
            return Outcome::Failed(Failure::Erase);
        }
    }
    Outcome::Erased
}

/// Where the next record goes and its sequence, from the sectors as they are now, read one at
/// a time into `buffer`.
fn next_write(flash: &mut impl RecordFlash, buffer: &mut [u8; MAX_RECORD_BYTES]) -> (Slot, u32) {
    let mut newest: Option<(Slot, u32)> = None;
    for slot in [Slot::A, Slot::B] {
        let sector = read_record(flash, slot, buffer);
        let Some(selected) = flash_store::select(sector, &[]) else {
            continue;
        };
        // Equal sequences, which no save writes, keep A's, as `select` does.
        if newest.is_none_or(|(_, sequence)| flash_store::is_newer(selected.sequence, sequence)) {
            newest = Some((slot, selected.sequence));
        }
    }
    match newest {
        Some((slot, sequence)) => (slot.other(), sequence.wrapping_add(1)),
        None => (Slot::A, 0),
    }
}

/// Reads the record at the start of `slot`'s sector into `buffer`: its header word, then the
/// payload's words the header names. An unreadable word makes the whole sector unreadable: an
/// empty slice, which [`flash_store::select`] reads as no record.
fn read_record<'b>(
    flash: &mut impl RecordFlash,
    slot: Slot,
    buffer: &'b mut [u8; MAX_RECORD_BYTES],
) -> &'b [u8] {
    let words = buffer.as_chunks_mut::<WORD_BYTES>().0;
    if flash.read_word(slot, 0, &mut words[0]).is_err() {
        return &[];
    }
    let length = flash_store::record_bytes(&words[0]);
    for (index, word) in words
        .iter_mut()
        .enumerate()
        .take(length / WORD_BYTES)
        .skip(1)
    {
        if flash.read_word(slot, index * WORD_BYTES, word).is_err() {
            return &[];
        }
    }
    &buffer[..length]
}

/// Whether a sector read by [`read_record`] starts with an erased word.
fn is_erased(sector: &[u8]) -> bool {
    sector.len() >= WORD_BYTES && sector[..WORD_BYTES].iter().all(|&byte| byte == 0xFF)
}

/// Whether `slot`'s sector reads back as `written` from its start.
fn reads_back(flash: &mut impl RecordFlash, slot: Slot, written: &[u8]) -> bool {
    let mut word = [0u8; WORD_BYTES];
    written
        .as_chunks::<WORD_BYTES>()
        .0
        .iter()
        .enumerate()
        .all(|(index, expected)| {
            flash.read_word(slot, index * WORD_BYTES, &mut word).is_ok() && word == *expected
        })
}
