use assert2::{assert, check};
use core::pin::pin;
use core::task::{Context, Poll, Waker};
use lapwing::commanders::{FailsafeCommander, FailsafeConfig, HoldCommander};
use lapwing::estimation::mount::MountConfig;
use lapwing::guidance::copter::{CopterGuidance, CopterGuidanceConfig};
use lapwing::params::{ParamError, ParamTable, Params};
use lapwing::stabilizers::copter::{CopterStabilizer, CopterStabilizerConfig};
use lapwing::testing::ConstantCommander;
use lapwing::{Command, Commander};
use std::boxed::Box;
use std::vec::Vec;

use super::*;

/// A sector of the double: room for the largest record and a few erased words after it.
const SECTOR_BYTES: usize = MAX_RECORD_BYTES + 4 * WORD_BYTES;
const SECTOR_WORDS: usize = SECTOR_BYTES / WORD_BYTES;

/// Runs a future that never waits, as every [`MockFlash`] operation is.
fn block_on<F: Future>(future: F) -> F::Output {
    let mut future = pin!(future);
    let mut context = Context::from_waker(Waker::noop());
    loop {
        if let Poll::Ready(output) = future.as_mut().poll(&mut context) {
            return output;
        }
    }
}

fn index(slot: Slot) -> usize {
    match slot {
        Slot::A => 0,
        Slot::B => 1,
    }
}

/// Two sectors in RAM that behave as the H743's flash does when a write is cut short: a word
/// torn by a power cut, or programmed twice, reads as unreadable (its error-correcting code
/// fails).
struct MockFlash {
    sectors: [Vec<u8>; 2],
    unreadable: [Vec<bool>; 2],
    /// Operations left before the power is cut, each erase and each programmed word one; `None`
    /// never cuts.
    budget: Option<usize>,
    /// The power is off: every operation fails until [`reboot`](Self::reboot).
    cut: bool,
    /// Operations run so far.
    operations: usize,
    /// A word was programmed while not erased.
    programmed_twice: bool,
    fail_erase: Option<Slot>,
    /// The first program call to fail, counted from 0.
    fail_program: Option<usize>,
    programs: usize,
    /// Each program call's sector and offset, in order.
    program_calls: Vec<(Slot, usize)>,
    /// Read every word of a sector with one byte flipped: a record that reads back wrong.
    flip_reads: Option<Slot>,
}

impl MockFlash {
    fn erased() -> Self {
        Self {
            sectors: [std::vec![0xFF; SECTOR_BYTES], std::vec![0xFF; SECTOR_BYTES]],
            unreadable: [
                std::vec![false; SECTOR_WORDS],
                std::vec![false; SECTOR_WORDS],
            ],
            budget: None,
            cut: false,
            operations: 0,
            programmed_twice: false,
            fail_erase: None,
            fail_program: None,
            programs: 0,
            program_calls: Vec::new(),
            flip_reads: None,
        }
    }

    /// A sector holding the record of `payload` with `sequence`.
    fn with_record(mut self, slot: Slot, sequence: u32, payload: &[u8]) -> Self {
        let mut image = [0; MAX_RECORD_BYTES];
        let encoded = flash_store::encode(sequence, payload, &mut image).unwrap();
        self.sectors[index(slot)][..encoded.bytes().len()].copy_from_slice(encoded.bytes());
        self
    }

    /// Power back on: the flash as the cut left it.
    fn reboot(&mut self) {
        self.cut = false;
        self.budget = None;
    }

    /// Spends one operation; false once the power is cut.
    fn spend(&mut self) -> bool {
        if self.cut {
            return false;
        }
        if self.budget == Some(0) {
            self.cut = true;
            return false;
        }
        if let Some(budget) = &mut self.budget {
            *budget -= 1;
        }
        self.operations += 1;
        true
    }
}

impl RecordFlash for MockFlash {
    type Error = ();

    fn read_word(
        &mut self,
        slot: Slot,
        offset: usize,
        out: &mut [u8; WORD_BYTES],
    ) -> Result<(), Unreadable> {
        let (sector, word) = (index(slot), offset / WORD_BYTES);
        if self.cut || self.unreadable[sector][word] {
            return Err(Unreadable);
        }
        out.copy_from_slice(&self.sectors[sector][offset..offset + WORD_BYTES]);
        if self.flip_reads == Some(slot) {
            out[0] ^= 1;
        }
        Ok(())
    }

    async fn erase(&mut self, slot: Slot) -> Result<(), ()> {
        if self.fail_erase == Some(slot) {
            return Err(());
        }
        let sector = index(slot);
        if !self.spend() {
            // Cut mid-erase: the first half erased, the word at the boundary torn, the rest
            // as it was.
            let half = SECTOR_WORDS / 2;
            self.sectors[sector][..half * WORD_BYTES].fill(0xFF);
            self.unreadable[sector][..half].fill(false);
            self.unreadable[sector][half] = true;
            return Err(());
        }
        self.sectors[sector].fill(0xFF);
        self.unreadable[sector].fill(false);
        Ok(())
    }

    async fn program(&mut self, slot: Slot, offset: usize, bytes: &[u8]) -> Result<(), ()> {
        let call = self.programs;
        self.programs += 1;
        self.program_calls.push((slot, offset));
        if self.fail_program == Some(call) {
            return Err(());
        }
        let sector = index(slot);
        for (number, word) in bytes.as_chunks::<WORD_BYTES>().0.iter().enumerate() {
            let at = offset + number * WORD_BYTES;
            let word_index = at / WORD_BYTES;
            if !self.spend() {
                // Cut mid-word: torn.
                self.unreadable[sector][word_index] = true;
                return Err(());
            }
            let target = &mut self.sectors[sector][at..at + WORD_BYTES];
            if target.iter().any(|&byte| byte != 0xFF) {
                self.programmed_twice = true;
                self.unreadable[sector][word_index] = true;
            }
            target.copy_from_slice(word);
        }
        Ok(())
    }
}

/// Params for the tests: `GAIN` and `TILT` (0 to 10), `LIM_LOW` < `LIM_HIGH`.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Double {
    values: [f32; 4],
    /// Names longer than an entry holds.
    long_names: bool,
    /// Params reported: fewer or more than four changes the count under the store.
    count: usize,
}

const NAMES: [&str; 4] = ["GAIN", "TILT", "LIM_LOW", "LIM_HIGH"];
const LONG_NAME: &str = "A_NAME_LONGER_THAN_16";

impl Double {
    fn new() -> Self {
        Self {
            values: [1.0, 2.0, 0.0, 5.0],
            long_names: false,
            count: 4,
        }
    }
}

impl Params for Double {
    fn param_count(&self) -> usize {
        self.count
    }

    fn param_name(&self, index: usize) -> Option<&'static str> {
        let name = NAMES.get(index % 4)?;
        Some(if self.long_names { LONG_NAME } else { name })
    }

    fn param_at(&self, index: usize) -> Option<f32> {
        (index < self.count).then(|| self.values[index % 4])
    }

    fn set_param_at(&mut self, index: usize, value: f32) -> Result<(), ParamError> {
        let ok = match index {
            0 | 1 => (0.0..=10.0).contains(&value),
            2 => value < self.values[3],
            3 => value > self.values[2],
            _ => return Err(ParamError::Unknown),
        };
        if !ok {
            return Err(refused());
        }
        self.values[index] = value;
        Ok(())
    }
}

/// A validation refusal, borrowed from a real controller: the error's config type is core's.
fn refused() -> ParamError {
    let mut stabilizer = CopterStabilizer::new(CopterStabilizerConfig::default());
    stabilizer.set_param("STAB_RATE_IMAX", -1.0).unwrap_err()
}

/// A store with a leaked payload buffer, enough for a test.
fn store() -> ParamStore<'static> {
    ParamStore::new(Box::leak(Box::new([0; MAX_PAYLOAD_BYTES])))
}

/// Boots `params` from `flash`, returning the store.
fn boot(params: &mut Double, flash: &mut MockFlash) -> ParamStore<'static> {
    let mut store = store();
    let (mut a, mut b) = ([0; MAX_RECORD_BYTES], [0; MAX_RECORD_BYTES]);
    store.load(params, flash, &mut a, &mut b);
    store
}

/// The payload of `entries` (name, value).
fn payload(entries: &[(&str, f32)]) -> Vec<u8> {
    let mut bytes = Vec::new();
    for (name, value) in entries {
        let mut entry = [0u8; ENTRY_BYTES];
        entry[..name.len()].copy_from_slice(name.as_bytes());
        entry[param_image::NAME_BYTES..].copy_from_slice(&value.to_le_bytes());
        bytes.extend_from_slice(&entry);
    }
    bytes
}

/// Saves `params`' changes from `store`'s defaults to `flash` as a board's task does.
fn save_now(store: &mut ParamStore<'_>, params: &Double, flash: &mut MockFlash) -> Outcome {
    assert!(store.start(Job::Save, false, params, |_| true) == Ok(()));
    let job_payload = store.payload().to_vec();
    let mut record = [0; MAX_RECORD_BYTES];
    let outcome = block_on(save(flash, &job_payload, &mut record));
    store.finish(outcome);
    outcome
}

#[test]
fn boots_empty_from_erased_sectors_and_keeps_the_defaults() {
    let mut params = Double::new();
    let store = boot(&mut params, &mut MockFlash::erased());
    check!(store.boot() == Boot::Empty);
    check!(store.activity() == Activity::Idle);
    check!(params == Double::new());
}

#[test]
fn boots_invalid_from_sectors_holding_no_valid_record() {
    let garbage = |mut flash: MockFlash, slot: Slot| {
        flash.sectors[index(slot)][..8].fill(0x5A);
        flash
    };
    let unreadable_header = |mut flash: MockFlash, slot: Slot| {
        flash.unreadable[index(slot)][0] = true;
        flash
    };
    let rows = [
        ("A garbage", garbage(MockFlash::erased(), Slot::A)),
        ("B garbage", garbage(MockFlash::erased(), Slot::B)),
        (
            "A header unreadable",
            unreadable_header(MockFlash::erased(), Slot::A),
        ),
        (
            "B header unreadable",
            unreadable_header(MockFlash::erased(), Slot::B),
        ),
    ];
    for (label, mut flash) in rows {
        let mut params = Double::new();
        let store = boot(&mut params, &mut flash);
        check!(store.boot() == Boot::Invalid, "{label}");
        check!(params == Double::new(), "{label}");
    }
}

#[test]
fn loads_the_newest_record_over_the_defaults() {
    let older = payload(&[("GAIN", 3.0)]);
    let newer = payload(&[("GAIN", 4.0), ("NOT_A_PARAM", 1.0), ("TILT", 99.0)]);
    let mut flash = MockFlash::erased()
        .with_record(Slot::A, 6, &older)
        .with_record(Slot::B, 7, &newer);
    let mut params = Double::new();
    let store = boot(&mut params, &mut flash);
    check!(
        store.boot()
            == Boot::Loaded {
                slot: Slot::B,
                sequence: 7,
                report: ApplyReport {
                    stored: 3,
                    applied: 1,
                    unknown: 1,
                    rejected: 1,
                },
            }
    );
    check!(params.values == [4.0, 2.0, 0.0, 5.0]);
}

#[test]
fn loads_the_older_record_when_a_word_of_the_newer_is_unreadable() {
    let mut flash = MockFlash::erased()
        .with_record(Slot::A, 6, &payload(&[("GAIN", 3.0)]))
        .with_record(Slot::B, 7, &payload(&[("GAIN", 4.0), ("TILT", 5.0)]));
    // The payload's second word: its entries straddle it.
    flash.unreadable[1][2] = true;
    let mut params = Double::new();
    let store = boot(&mut params, &mut flash);
    assert!(let Boot::Loaded { slot: Slot::A, sequence: 6, .. } = store.boot());
    check!(params.values[0] == 3.0);
}

#[test]
fn applies_nothing_from_a_payload_not_of_whole_entries() {
    let mut flash = MockFlash::erased().with_record(Slot::A, 0, &[0x41; ENTRY_BYTES + 1]);
    let mut params = Double::new();
    let store = boot(&mut params, &mut flash);
    check!(
        store.boot()
            == Boot::Loaded {
                slot: Slot::A,
                sequence: 0,
                report: ApplyReport::default(),
            }
    );
    check!(params == Double::new());
}

#[test]
fn start_refuses_while_armed_or_busy_and_changes_nothing() {
    // (label, armed, activity before)
    let rows = [
        ("armed", true, Activity::Idle, Refusal::Armed),
        ("saving", false, Activity::Saving, Refusal::Busy),
        ("erasing", false, Activity::Erasing, Refusal::Busy),
    ];
    for job in [Job::Save, Job::Erase] {
        for (label, armed, before, refusal) in rows {
            let mut params = Double::new();
            let mut store = boot(&mut params, &mut MockFlash::erased());
            store.activity = before;
            params.values[0] = 7.0;
            let mut spawned = false;
            let result = store.start(job, armed, &params, |_| {
                spawned = true;
                true
            });
            check!(result == Err(refusal), "{job:?} {label}");
            check!(!spawned, "{job:?} {label}");
            check!(store.activity() == before, "{job:?} {label}");
            check!(store.payload().is_empty(), "{job:?} {label}");
        }
    }
}

#[test]
fn start_starts_after_a_finished_or_failed_job() {
    for before in [
        Activity::Idle,
        Activity::Saved {
            sequence: 0,
            stored: 0,
        },
        Activity::Erased,
        Activity::Failed(Failure::Erase),
    ] {
        let mut params = Double::new();
        let mut store = boot(&mut params, &mut MockFlash::erased());
        store.activity = before;
        check!(
            store.start(Job::Erase, false, &params, |_| true) == Ok(()),
            "{before:?}"
        );
        check!(store.activity() == Activity::Erasing, "{before:?}");
    }
}

#[test]
fn start_lays_out_the_changed_params_and_spawns_the_job() {
    let mut params = Double::new();
    let mut store = boot(&mut params, &mut MockFlash::erased());
    params.values[1] = 9.0;
    let mut spawned = None;
    let result = store.start(Job::Save, false, &params, |job| {
        spawned = Some(job);
        true
    });
    check!(result == Ok(()));
    check!(spawned == Some(Job::Save));
    check!(store.activity() == Activity::Saving);
    check!(store.payload() == payload(&[("TILT", 9.0)]).as_slice());

    let mut store = boot(&mut params, &mut MockFlash::erased());
    let mut spawned = None;
    let result = store.start(Job::Erase, false, &params, |job| {
        spawned = Some(job);
        true
    });
    check!(result == Ok(()));
    check!(spawned == Some(Job::Erase));
    check!(store.activity() == Activity::Erasing);
}

/// A finished save's payload isn't offered again: only the running save reads it.
#[test]
fn payload_is_empty_once_the_save_finishes() {
    let mut params = Double::new();
    let mut flash = MockFlash::erased();
    let mut store = boot(&mut params, &mut flash);
    params.values[1] = 9.0;
    check!(store.start(Job::Save, false, &params, |_| true) == Ok(()));
    check!(!store.payload().is_empty());
    let outcome = block_on(save(
        &mut flash,
        store.payload(),
        &mut [0; MAX_RECORD_BYTES],
    ));
    store.finish(outcome);
    check!(matches!(store.activity(), Activity::Saved { .. }));
    check!(store.payload().is_empty());
}

#[test]
fn start_answers_busy_when_the_task_wont_spawn_and_changes_nothing() {
    for job in [Job::Save, Job::Erase] {
        let mut params = Double::new();
        let mut store = boot(&mut params, &mut MockFlash::erased());
        params.values[0] = 2.5;
        check!(
            store.start(job, false, &params, |_| false) == Err(Refusal::Busy),
            "{job:?}"
        );
        check!(store.activity() == Activity::Idle, "{job:?}");
        check!(store.payload().is_empty(), "{job:?}");
    }
}

#[test]
fn start_refuses_a_save_it_cant_lay_out() {
    // (label, the params at boot, the params at the save, refusal)
    let mut long = Double::new();
    long.long_names = true;
    let mut grown = Double::new();
    grown.count = 5;
    let mut too_many = Double::new();
    too_many.count = MAX_ENTRIES + 1;
    let rows = [
        ("a name too long", long, long, Refusal::NameTooLong),
        (
            "params counted apart from the snapshot",
            Double::new(),
            grown,
            Refusal::ParamCount,
        ),
        (
            "params past the snapshot",
            too_many,
            too_many,
            Refusal::ParamCount,
        ),
    ];
    for (label, mut at_boot, mut at_save, refusal) in rows {
        let mut store = boot(&mut at_boot, &mut MockFlash::erased());
        at_save.values[0] = 8.0;
        let mut spawned = false;
        let result = store.start(Job::Save, false, &at_save, |_| {
            spawned = true;
            true
        });
        check!(result == Err(refusal), "{label}");
        check!(!spawned, "{label}");
        check!(store.activity() == Activity::Idle, "{label}");
        // An erase needs no layout.
        check!(
            store.start(Job::Erase, false, &at_save, |_| true) == Ok(()),
            "{label}"
        );
    }
}

#[test]
fn loads_a_record_even_when_the_params_outnumber_the_snapshot() {
    let mut flash = MockFlash::erased().with_record(Slot::A, 0, &payload(&[("GAIN", 3.0)]));
    let mut params = Double::new();
    params.count = MAX_ENTRIES + 1;
    let store = boot(&mut params, &mut flash);
    assert!(let Boot::Loaded { .. } = store.boot());
    check!(params.values[0] == 3.0);
}

#[test]
fn finish_records_each_outcome() {
    let rows = [
        (
            Outcome::Saved {
                sequence: 4,
                stored: 2,
            },
            Activity::Saved {
                sequence: 4,
                stored: 2,
            },
        ),
        (Outcome::Erased, Activity::Erased),
        (
            Outcome::Failed(Failure::Verify),
            Activity::Failed(Failure::Verify),
        ),
    ];
    for (outcome, activity) in rows {
        let mut store = store();
        store.activity = Activity::Saving;
        store.finish(outcome);
        check!(store.activity() == activity, "{outcome:?}");
    }
}

#[test]
fn saves_alternate_sectors_and_load_at_the_next_boot() {
    let mut flash = MockFlash::erased();
    let mut params = Double::new();
    let mut store = boot(&mut params, &mut flash);
    // (GAIN set, sector written, sequence)
    let rows = [
        (3.0, Slot::A, 0),
        (4.0, Slot::B, 1),
        (5.0, Slot::A, 2),
        (6.0, Slot::B, 3),
    ];
    for (gain, slot, sequence) in rows {
        params.values[0] = gain;
        let outcome = save_now(&mut store, &params, &mut flash);
        check!(
            outcome
                == Outcome::Saved {
                    sequence,
                    stored: 1
                },
            "{gain}"
        );
        check!(
            store.activity()
                == Activity::Saved {
                    sequence,
                    stored: 1
                },
            "{gain}"
        );

        let mut rebooted = Double::new();
        let store = boot(&mut rebooted, &mut flash);
        assert!(let Boot::Loaded { slot: loaded, sequence: seq, .. } = store.boot());
        check!((loaded, seq) == (slot, sequence), "{gain}");
        check!(rebooted.values[0] == gain, "{gain}");
    }
    check!(!flash.programmed_twice);
}

#[test]
fn saves_after_the_newest_record_on_the_flash() {
    // (A's sequence, B's sequence, sector written, sequence written)
    let rows = [
        (Some(5), Some(3), Slot::B, 6),
        (Some(3), Some(5), Slot::A, 6),
        (Some(u32::MAX), Some(u32::MAX - 1), Slot::B, 0),
        (Some(0), Some(u32::MAX), Slot::B, 1),
        (None, Some(9), Slot::A, 10),
        (Some(9), None, Slot::B, 10),
        // Equal sequences, which no save writes: A's is taken as the newest.
        (Some(4), Some(4), Slot::B, 5),
    ];
    for (a, b, slot, sequence) in rows {
        let label = std::format!("A {a:?}, B {b:?}");
        let mut flash = MockFlash::erased();
        if let Some(a) = a {
            flash = flash.with_record(Slot::A, a, &payload(&[("GAIN", 3.0)]));
        }
        if let Some(b) = b {
            flash = flash.with_record(Slot::B, b, &payload(&[("GAIN", 4.0)]));
        }
        let mut record = [0; MAX_RECORD_BYTES];
        let outcome = block_on(save(&mut flash, &payload(&[("TILT", 1.0)]), &mut record));
        check!(
            outcome
                == Outcome::Saved {
                    sequence,
                    stored: 1
                },
            "{label}"
        );
        let mut params = Double::new();
        let store = boot(&mut params, &mut flash);
        assert!(let Boot::Loaded { slot: loaded, sequence: seq, .. } = store.boot());
        check!((loaded, seq) == (slot, sequence), "{label}");
    }
}

#[test]
fn programs_the_payload_then_the_header_last() {
    let mut flash = MockFlash::erased().with_record(Slot::A, 2, &payload(&[("GAIN", 3.0)]));
    let mut record = [0; MAX_RECORD_BYTES];
    let entries = payload(&[("GAIN", 4.0), ("TILT", 5.0)]);
    block_on(save(&mut flash, &entries, &mut record));
    check!(flash.program_calls == [(Slot::B, WORD_BYTES), (Slot::B, 0)]);
}

#[test]
fn saves_an_empty_payload_as_a_header_alone() {
    let mut flash = MockFlash::erased().with_record(Slot::A, 2, &payload(&[("GAIN", 3.0)]));
    let mut record = [0; MAX_RECORD_BYTES];
    let outcome = block_on(save(&mut flash, &[], &mut record));
    check!(
        outcome
            == Outcome::Saved {
                sequence: 3,
                stored: 0
            }
    );
    // One program call: the header.
    check!(flash.program_calls == [(Slot::B, 0)]);
    let mut params = Double::new();
    let store = boot(&mut params, &mut flash);
    assert!(let Boot::Loaded { slot: Slot::B, sequence: 3, report } = store.boot());
    check!(report == ApplyReport::default());
    check!(params == Double::new());
}

#[test]
fn reports_the_flash_failing_a_save_and_keeps_the_record_before() {
    let before = || MockFlash::erased().with_record(Slot::A, 2, &payload(&[("GAIN", 3.0)]));
    let entries = payload(&[("GAIN", 4.0)]);
    // (label, flash, outcome)
    let rows = [
        (
            "erase",
            MockFlash {
                fail_erase: Some(Slot::B),
                ..before()
            },
            Failure::Erase,
        ),
        (
            "payload program",
            MockFlash {
                fail_program: Some(0),
                ..before()
            },
            Failure::Program,
        ),
        (
            "header program",
            MockFlash {
                fail_program: Some(1),
                ..before()
            },
            Failure::Program,
        ),
        (
            "read back wrong",
            MockFlash {
                flip_reads: Some(Slot::B),
                ..before()
            },
            Failure::Verify,
        ),
    ];
    for (label, mut flash, failure) in rows {
        let mut record = [0; MAX_RECORD_BYTES];
        let outcome = block_on(save(&mut flash, &entries, &mut record));
        check!(outcome == Outcome::Failed(failure), "{label}");
        flash.flip_reads = None;
        let mut params = Double::new();
        let store = boot(&mut params, &mut flash);
        // The failed sector holds no newer valid record (a wrong read-back aside, which the
        // board sees only through its reads).
        if failure != Failure::Verify {
            assert!(let Boot::Loaded { slot: Slot::A, sequence: 2, .. } = store.boot(), "{label}");
        }
    }
}

#[test]
fn reports_a_record_read_back_unreadable() {
    struct TearsOnRead(MockFlash);
    impl RecordFlash for TearsOnRead {
        type Error = ();
        fn read_word(
            &mut self,
            slot: Slot,
            offset: usize,
            out: &mut [u8; WORD_BYTES],
        ) -> Result<(), Unreadable> {
            // The header reads before the save; once programmed, B's words read unreadable.
            if slot == Slot::B && self.0.programs > 0 {
                return Err(Unreadable);
            }
            self.0.read_word(slot, offset, out)
        }
        async fn erase(&mut self, slot: Slot) -> Result<(), ()> {
            self.0.erase(slot).await
        }
        async fn program(&mut self, slot: Slot, offset: usize, bytes: &[u8]) -> Result<(), ()> {
            self.0.program(slot, offset, bytes).await
        }
    }
    let mut flash = TearsOnRead(MockFlash::erased().with_record(Slot::A, 0, &[]));
    let mut record = [0; MAX_RECORD_BYTES];
    let outcome = block_on(save(&mut flash, &payload(&[("GAIN", 4.0)]), &mut record));
    check!(outcome == Outcome::Failed(Failure::Verify));
}

#[test]
fn refuses_a_payload_longer_than_a_record_before_touching_the_flash() {
    let mut flash = MockFlash::erased().with_record(Slot::A, 2, &payload(&[("GAIN", 3.0)]));
    let mut record = [0; MAX_RECORD_BYTES];
    let outcome = block_on(save(&mut flash, &[0; MAX_PAYLOAD_BYTES + 1], &mut record));
    check!(outcome == Outcome::Failed(Failure::Program));
    check!(flash.operations == 0);
}

/// A power cut at every operation of a save (the erase, then each word, header last) leaves
/// the record before it loading at the next boot, or the new one once its header landed; a
/// save after the cut writes past the record that loads.
#[test]
fn a_power_cut_at_any_point_of_a_save_loads_a_whole_record() {
    let old = payload(&[("GAIN", 3.0)]);
    let new = payload(&[("GAIN", 4.0), ("TILT", 5.0), ("LIM_LOW", 1.0)]);
    let fresh = || {
        MockFlash::erased()
            .with_record(Slot::A, 6, &old)
            .with_record(Slot::B, 5, &old)
    };
    let mut uncut = fresh();
    let mut record = [0; MAX_RECORD_BYTES];
    check!(
        block_on(save(&mut uncut, &new, &mut record))
            == Outcome::Saved {
                sequence: 7,
                stored: 3
            }
    );
    let operations = uncut.operations;
    // The erase, the payload's two words, the header.
    check!(operations == 4);

    for budget in 0..=operations {
        let mut flash = MockFlash {
            budget: Some(budget),
            ..fresh()
        };
        let outcome = block_on(save(&mut flash, &new, &mut record));
        let finished = budget == operations;
        check!(
            matches!(outcome, Outcome::Saved { .. }) == finished,
            "cut after {budget}"
        );

        flash.reboot();
        let mut params = Double::new();
        let store = boot(&mut params, &mut flash);
        assert!(let Boot::Loaded { sequence, .. } = store.boot(), "cut after {budget}");
        if finished {
            check!(
                (sequence, params.values[0]) == (7, 4.0),
                "cut after {budget}"
            );
        } else {
            check!(
                (sequence, params.values[0]) == (6, 3.0),
                "cut after {budget}"
            );
        }

        // The next save goes past whatever loaded, into the sector not holding it.
        let outcome = block_on(save(&mut flash, &new, &mut record));
        check!(
            outcome
                == Outcome::Saved {
                    sequence: sequence + 1,
                    stored: 3
                },
            "cut after {budget}"
        );
        let mut params = Double::new();
        let store = boot(&mut params, &mut flash);
        assert!(let Boot::Loaded { sequence: next, .. } = store.boot(), "cut after {budget}");
        check!(next == sequence + 1, "cut after {budget}");
        check!(params.values[0] == 4.0, "cut after {budget}");
    }
}

#[test]
fn erases_both_sectors_so_the_next_boot_flies_the_defaults() {
    let mut flash = MockFlash::erased()
        .with_record(Slot::A, 2, &payload(&[("GAIN", 3.0)]))
        .with_record(Slot::B, 3, &payload(&[("GAIN", 4.0)]));
    check!(block_on(erase(&mut flash)) == Outcome::Erased);
    let mut params = Double::new();
    let store = boot(&mut params, &mut flash);
    check!(store.boot() == Boot::Empty);
    check!(params == Double::new());
}

/// An erase that fails partway (A erased, B not, or neither) leaves a valid record behind; the
/// next save writes past it, never over it.
#[test]
fn a_failed_erase_keeps_the_remaining_record_newest() {
    for (failing, sequence_left) in [(Slot::A, 3), (Slot::B, 3)] {
        let mut flash = MockFlash {
            fail_erase: Some(failing),
            ..MockFlash::erased()
                .with_record(Slot::A, 2, &payload(&[("GAIN", 3.0)]))
                .with_record(Slot::B, 3, &payload(&[("GAIN", 4.0)]))
        };
        check!(
            block_on(erase(&mut flash)) == Outcome::Failed(Failure::Erase),
            "{failing:?}"
        );
        flash.fail_erase = None;
        let mut record = [0; MAX_RECORD_BYTES];
        let outcome = block_on(save(&mut flash, &payload(&[("GAIN", 5.0)]), &mut record));
        check!(
            outcome
                == Outcome::Saved {
                    sequence: sequence_left + 1,
                    stored: 1
                },
            "{failing:?}"
        );
        let mut params = Double::new();
        boot(&mut params, &mut flash);
        check!(params.values[0] == 5.0, "{failing:?}");
    }
}

#[test]
fn a_power_cut_mid_erase_boots_the_record_left_or_none() {
    for budget in 0..2 {
        let mut flash = MockFlash {
            budget: Some(budget),
            ..MockFlash::erased()
                .with_record(Slot::A, 2, &payload(&[("GAIN", 3.0)]))
                .with_record(Slot::B, 3, &payload(&[("GAIN", 4.0)]))
        };
        check!(
            block_on(erase(&mut flash)) == Outcome::Failed(Failure::Erase),
            "cut after {budget}"
        );
        flash.reboot();
        let mut params = Double::new();
        let store = boot(&mut params, &mut flash);
        // A's first half erased (its header with it), B whole; or A erased and B's first
        // half: both headers erased, nothing to load.
        let expected = if budget == 0 { 4.0 } else { 1.0 };
        check!(params.values[0] == expected, "cut after {budget}");
        if budget == 1 {
            check!(store.boot() == Boot::Empty);
        }
    }
}

/// The ARK FPV's params: copter guidance and stabilizer, the link failsafe, the board rotation,
/// and the magnetometer calibration, each param one entry of the defaults' snapshot. Past [`MAX_ENTRIES`] the board
/// would refuse every save.
#[test]
fn the_boards_params_fit_the_defaults_snapshot() {
    let guidance = CopterGuidance::new(CopterGuidanceConfig::default());
    let stabilizer = CopterStabilizer::new(CopterStabilizerConfig::default());
    let failsafe = FailsafeCommander::new(
        ConstantCommander::new(Command::default()),
        HoldCommander::default(),
        FailsafeConfig::default(),
    )
    .unwrap();
    let failsafe_params = failsafe.params().map_or(0, |params| params.param_count());
    let mount = MountConfig::PARAMS.len();
    let total = guidance.param_count() + stabilizer.param_count() + failsafe_params + mount;
    check!(failsafe_params > 0);
    check!(mount == 10);
    check!(total <= MAX_ENTRIES, "{total} params of {MAX_ENTRIES}");
}
