use assert2::check;
use core::cell::{Cell, RefCell};
use std::boxed::Box;
use std::collections::BTreeMap;
use std::rc::Rc;
use std::vec;
use std::vec::Vec;

use super::*;

const HEADER: &[u8] = b"\0header";

/// A card operation, as the double saw it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Call {
    Probe,
    Create(u32),
    Append(usize),
    Sync,
    Close,
}

/// Which operation the double fails: the `nth` (from 0) call of `call`'s kind.
#[derive(Clone, Copy, Debug)]
struct Failure {
    call: Call,
    nth: usize,
    error: MediaError,
}

/// The queued bytes, shared by the source and, for a probe that lets frames in, the card.
#[derive(Default)]
struct Queued {
    bytes: Vec<u8>,
    open: bool,
}

/// The flight loop's side: [`Queued`] as a [`LogSource`].
struct Source(Rc<RefCell<Queued>>);

impl LogSource for Source {
    fn read(&mut self, out: &mut [u8]) -> usize {
        let mut queued = self.0.borrow_mut();
        let len = out.len().min(queued.bytes.len());
        out[..len].copy_from_slice(&queued.bytes[..len]);
        queued.bytes.drain(..len);
        len
    }

    fn set_open(&mut self, open: bool) {
        let mut queued = self.0.borrow_mut();
        queued.open = open;
        if !open {
            queued.bytes.clear();
        }
    }
}

/// A card in RAM: its files by number, the one open, each call, and the failures to inject.
struct Card {
    present: bool,
    /// What a probe reports as the highest number; the files' highest when `None`.
    highest: Option<Option<u32>>,
    files: BTreeMap<u32, Vec<u8>>,
    open: Option<u32>,
    calls: Vec<Call>,
    failures: Vec<Failure>,
    /// The clock, advanced by `latency_ms` on each append and sync.
    clock: Rc<Cell<u32>>,
    latency_ms: Box<dyn FnMut(usize) -> u32>,
    /// The clock's advance on each create, by the file's number.
    create_ms: Box<dyn FnMut(u32) -> u32>,
    /// Bytes pushed into an open source while a probe runs: a vehicle armed meanwhile.
    during_probe: Option<(Rc<RefCell<Queued>>, Vec<u8>)>,
}

impl Card {
    fn new(clock: &Rc<Cell<u32>>) -> Self {
        Self {
            present: true,
            highest: None,
            files: BTreeMap::new(),
            open: None,
            calls: Vec::new(),
            failures: Vec::new(),
            clock: Rc::clone(clock),
            latency_ms: Box::new(|_| 0),
            create_ms: Box::new(|_| 0),
            during_probe: None,
        }
    }

    fn failing(mut self, call: Call, nth: usize, error: MediaError) -> Self {
        self.failures.push(Failure { call, nth, error });
        self
    }

    /// Records `call` and fails it when a failure names it.
    fn call(&mut self, call: Call) -> Result<(), MediaError> {
        let same = |a: &Call, b: &Call| core::mem::discriminant(a) == core::mem::discriminant(b);
        let nth = self.calls.iter().filter(|c| same(c, &call)).count();
        self.calls.push(call);
        if !self.present {
            return Err(MediaError::NoCard);
        }
        match self
            .failures
            .iter()
            .find(|failure| same(&failure.call, &call) && failure.nth == nth)
        {
            Some(failure) => Err(failure.error),
            None => Ok(()),
        }
    }

    fn file(&self, number: u32) -> &[u8] {
        self.files.get(&number).map_or(&[], Vec::as_slice)
    }

    fn count(&self, call: Call) -> usize {
        self.calls.iter().filter(|c| **c == call).count()
    }
}

impl LogMedia for Card {
    fn probe(&mut self) -> Result<Option<u32>, MediaError> {
        if let Some((queued, bytes)) = &self.during_probe {
            let mut queued = queued.borrow_mut();
            if queued.open {
                queued.bytes.extend_from_slice(bytes);
            }
        }
        self.call(Call::Probe)?;
        Ok(self
            .highest
            .unwrap_or_else(|| self.files.keys().next_back().copied()))
    }

    fn create(&mut self, number: u32) -> Result<(), MediaError> {
        let latency = (self.create_ms)(number);
        self.clock.set(self.clock.get() + latency);
        self.call(Call::Create(number))?;
        self.files.insert(number, Vec::new());
        self.open = Some(number);
        Ok(())
    }

    fn append(&mut self, bytes: &[u8]) -> Result<(), MediaError> {
        let latency = (self.latency_ms)(bytes.len());
        self.clock.set(self.clock.get() + latency);
        self.call(Call::Append(bytes.len()))?;
        let number = self.open.expect("a file open");
        self.files
            .entry(number)
            .or_default()
            .extend_from_slice(bytes);
        Ok(())
    }

    fn sync(&mut self) -> Result<(), MediaError> {
        let latency = (self.latency_ms)(0);
        self.clock.set(self.clock.get() + latency);
        self.call(Call::Sync)
    }

    fn close(&mut self) -> Result<(), MediaError> {
        self.call(Call::Close)?;
        self.open = None;
        Ok(())
    }
}

/// A store, its card, its source, and the clock they share.
struct Rig {
    card: Card,
    source: Source,
    queued: Rc<RefCell<Queued>>,
    clock: Rc<Cell<u32>>,
}

impl Rig {
    fn new() -> Self {
        let clock = Rc::new(Cell::new(0));
        let queued = Rc::new(RefCell::new(Queued::default()));
        Self {
            card: Card::new(&clock),
            source: Source(Rc::clone(&queued)),
            queued,
            clock,
        }
    }

    fn with_card(mut self, card: impl FnOnce(Card) -> Card) -> Self {
        let clock = Rc::clone(&self.clock);
        self.card = card(Card::new(&clock));
        self
    }

    fn poll(&mut self, store: &mut LogStore<'_>, armed: bool) -> Step {
        let clock = Rc::clone(&self.clock);
        store.poll(armed, &mut self.card, &mut self.source, move || clock.get())
    }

    /// Queues `bytes` as the flight loop would: only while the source is open.
    fn push(&self, bytes: &[u8]) {
        let mut queued = self.queued.borrow_mut();
        if queued.open {
            queued.bytes.extend_from_slice(bytes);
        }
    }

    fn is_open(&self) -> bool {
        self.queued.borrow().open
    }

    fn at(&self, ms: u32) {
        self.clock.set(ms);
    }

    /// Polls disarmed until the log is no longer open.
    fn finish(&mut self, store: &mut LogStore<'_>) {
        for _ in 0..16 {
            if store.status().state != LogState::Logging {
                return;
            }
            self.poll(store, false);
        }
        panic!("the log never finished");
    }
}

fn chunk() -> Box<[u8; CHUNK_BYTES]> {
    Box::new([0; CHUNK_BYTES])
}

/// A probe numbers the next log from the highest on the card; a card whose numbers have run out
/// reads as full from the probe on, and arming creates nothing.
#[test]
fn numbers_the_next_log_from_the_highest_on_the_card() {
    // (case, highest number the probe reports, the state after arming, the file created)
    let cases = [
        ("no logs", None, LogState::Logging, Some(1)),
        ("41 present", Some(41), LogState::Logging, Some(42)),
        (
            "the last number free",
            Some(MAX_FILE_NUMBER - 1),
            LogState::Logging,
            Some(MAX_FILE_NUMBER),
        ),
        (
            "every number taken",
            Some(MAX_FILE_NUMBER),
            LogState::Full,
            None,
        ),
        (
            "a number past the form",
            Some(u32::MAX),
            LogState::Full,
            None,
        ),
    ];
    for (case, highest, state, created) in cases {
        let mut rig = Rig::new().with_card(|mut card| {
            card.highest = Some(highest);
            card
        });
        let mut chunk = chunk();
        let mut store = LogStore::new(HEADER, &mut chunk);

        let ready = created.is_some();
        check!(rig.poll(&mut store, false) == Step::Worked, "{case}");
        let probed = if ready {
            LogState::Ready
        } else {
            LogState::Full
        };
        check!(store.status().state == probed, "{case}");
        check!(rig.is_open() == ready, "{case}: only ready takes frames");
        let armed = if ready { Step::Worked } else { Step::Idle };
        check!(rig.poll(&mut store, true) == armed, "{case}");

        check!(store.status().state == state, "{case}");
        check!(store.status().file == created, "{case}");
        check!(rig.card.files.keys().next().copied() == created, "{case}");
        check!(rig.is_open() == created.is_some(), "{case}");
        check!(store.status().write_errors == 0, "{case}: no write failed");
    }
}

/// A probe that fails names why, closes the source, and counts no write error.
#[test]
fn a_failed_probe_says_why_and_closes_the_source() {
    // (case, the probe's error, the state)
    let cases = [
        ("no card", MediaError::NoCard, LogState::NoCard),
        ("full", MediaError::Full, LogState::Full),
        ("not FAT", MediaError::Io, LogState::Error(Fault::Mount)),
    ];
    for (case, error, state) in cases {
        let mut rig = Rig::new().with_card(|card| card.failing(Call::Probe, 0, error));
        let mut chunk = chunk();
        let mut store = LogStore::new(HEADER, &mut chunk);

        check!(rig.poll(&mut store, false) == Step::Worked, "{case}");

        check!(store.status().state == state, "{case}");
        check!(!rig.is_open(), "{case}");
        check!(store.status().write_errors == 0, "{case}");
    }
}

/// Without a card the store looks again every probe period while disarmed, never armed.
#[test]
fn looks_for_a_card_every_probe_period_only_while_disarmed() {
    let mut rig = Rig::new();
    rig.card.present = false;
    let mut chunk = chunk();
    let mut store = LogStore::new(HEADER, &mut chunk);

    rig.at(10);
    rig.poll(&mut store, false);
    check!(store.status().state == LogState::NoCard);
    check!(rig.card.count(Call::Probe) == 1, "the first poll probes");

    rig.at(10 + PROBE_PERIOD_MS - 1);
    check!(rig.poll(&mut store, false) == Step::Idle);
    check!(rig.card.count(Call::Probe) == 1, "not due");

    rig.card.present = true;
    rig.at(10 + 3 * PROBE_PERIOD_MS);
    check!(rig.poll(&mut store, true) == Step::Idle);
    check!(rig.card.count(Call::Probe) == 1, "armed: never probes");
    rig.push(b"\0frame");
    check!(
        rig.queued.borrow().bytes.is_empty(),
        "closed: takes nothing"
    );

    rig.at(10 + PROBE_PERIOD_MS);
    check!(rig.poll(&mut store, false) == Step::Worked);
    check!(
        rig.card.count(Call::Probe) == 2,
        "due at exactly the period"
    );
    check!(store.status().state == LogState::Ready);
}

/// A ready card is probed again each period while disarmed, so a card pulled shows.
#[test]
fn a_ready_card_pulled_shows_at_the_next_probe() {
    let mut rig = Rig::new();
    let mut chunk = chunk();
    let mut store = LogStore::new(HEADER, &mut chunk);
    rig.poll(&mut store, false);
    check!(store.status().state == LogState::Ready);

    rig.card.present = false;
    rig.at(PROBE_PERIOD_MS - 1);
    rig.poll(&mut store, false);
    check!(store.status().state == LogState::Ready, "not due");
    rig.at(PROBE_PERIOD_MS);
    rig.poll(&mut store, false);

    check!(store.status().state == LogState::NoCard);
    check!(!rig.is_open());
}

/// An armed flight: the header, every queued byte in order, then at disarm the padding to a
/// block, a sync, and the close.
#[test]
fn logs_a_flight_from_arm_to_disarm() {
    let mut rig = Rig::new().with_card(|mut card| {
        card.highest = Some(Some(41));
        card
    });
    let mut chunk = chunk();
    let mut store = LogStore::new(HEADER, &mut chunk);
    rig.poll(&mut store, false);

    rig.push(b"\0first");
    rig.poll(&mut store, true);
    check!(store.status().state == LogState::Logging);
    check!(rig.card.file(42) == HEADER, "the header first");
    check!(rig.poll(&mut store, true) == Step::Worked);
    // More than a chunk: drained in two appends.
    let long = vec![7u8; CHUNK_BYTES + 100];
    rig.push(&long);
    rig.poll(&mut store, true);
    rig.poll(&mut store, true);
    check!(
        rig.poll(&mut store, true) == Step::Idle,
        "armed, nothing queued"
    );
    check!(rig.card.count(Call::Close) == 0);

    rig.finish(&mut store);

    let mut expected = HEADER.to_vec();
    expected.extend_from_slice(b"\0first");
    expected.extend_from_slice(&long);
    let data_len = expected.len();
    expected.resize(data_len.next_multiple_of(BLOCK_BYTES), 0);
    check!(rig.card.file(42) == expected);
    check!(
        rig.card.calls[rig.card.calls.len() - 3..]
            == [
                Call::Append(expected.len() - data_len),
                Call::Sync,
                Call::Close
            ]
    );
    check!(
        store.status()
            == LogStatus {
                state: LogState::Ready,
                file: Some(42),
                bytes_written: expected.len() as u32,
                write_errors: 0,
                longest_write_ms: 0,
                longest_create_ms: 0,
            }
    );
    check!(rig.is_open(), "ready for the next arming");
}

/// A log that ends on a block boundary gets no padding.
#[test]
fn a_log_ending_on_a_block_is_not_padded() {
    let mut rig = Rig::new();
    let mut chunk = chunk();
    let mut store = LogStore::new(HEADER, &mut chunk);
    rig.poll(&mut store, false);
    rig.poll(&mut store, true);
    rig.push(&vec![1u8; 2 * BLOCK_BYTES - HEADER.len()]);
    rig.poll(&mut store, true);

    rig.finish(&mut store);

    check!(
        rig.card.calls
            == [
                Call::Probe,
                Call::Create(1),
                Call::Append(HEADER.len()),
                Call::Append(2 * BLOCK_BYTES - HEADER.len()),
                Call::Sync,
                Call::Close
            ]
    );
    check!(store.status().bytes_written == 2 * BLOCK_BYTES as u32);
}

/// An open log syncs once a sync period after the last, only with bytes appended since.
#[test]
fn syncs_every_sync_period_while_bytes_arrive() {
    let mut rig = Rig::new();
    let mut chunk = chunk();
    let mut store = LogStore::new(HEADER, &mut chunk);
    rig.at(500);
    rig.poll(&mut store, false);
    rig.poll(&mut store, true); // opened at 500, the header unsynced

    rig.at(500 + SYNC_PERIOD_MS - 1);
    rig.push(b"\0a");
    rig.poll(&mut store, true);
    check!(rig.card.count(Call::Sync) == 0, "not due");

    rig.at(500 + SYNC_PERIOD_MS);
    rig.push(b"\0b");
    check!(rig.poll(&mut store, true) == Step::Worked);
    check!(
        rig.card.count(Call::Sync) == 1,
        "due: a sync before the next chunk"
    );
    rig.poll(&mut store, true);
    check!(rig.card.count(Call::Append(2)) == 2, "then the chunk");

    rig.at(500 + 2 * SYNC_PERIOD_MS - 1);
    rig.poll(&mut store, true);
    check!(
        rig.card.count(Call::Sync) == 1,
        "a period from the last sync"
    );

    rig.at(500 + 2 * SYNC_PERIOD_MS);
    rig.poll(&mut store, true);
    check!(rig.card.count(Call::Sync) == 2);

    rig.at(500 + 5 * SYNC_PERIOD_MS);
    check!(rig.poll(&mut store, true) == Step::Idle);
    check!(
        rig.card.count(Call::Sync) == 2,
        "nothing appended since: no sync"
    );
}

/// The clock reads a wrapping millisecond count: a sync and a probe come due across the wrap.
#[test]
fn periods_run_across_the_clock_wrapping() {
    let mut rig = Rig::new();
    let mut chunk = chunk();
    let mut store = LogStore::new(HEADER, &mut chunk);
    rig.at(u32::MAX - 10);
    rig.poll(&mut store, false);
    rig.poll(&mut store, true);

    rig.at(SYNC_PERIOD_MS - 11);
    rig.poll(&mut store, true);
    check!(rig.card.count(Call::Sync) == 1);
    rig.finish(&mut store);

    rig.card.present = false;
    rig.at(PROBE_PERIOD_MS - 12);
    rig.poll(&mut store, false);
    check!(store.status().state == LogState::Ready, "not due");
    rig.at(PROBE_PERIOD_MS - 11);
    rig.poll(&mut store, false);
    check!(store.status().state == LogState::NoCard);
}

/// A card operation that fails ends the log: the state its error names, the write counted, the
/// source closed, and the file closed where one was open.
#[test]
fn a_failed_write_ends_the_log() {
    // (case, the failing call and which of its kind, the error, the state, closes tried)
    let cases = [
        (
            "create",
            Call::Create(0),
            0,
            MediaError::Io,
            LogState::Error(Fault::Create),
            0,
        ),
        (
            "create, card full",
            Call::Create(0),
            0,
            MediaError::Full,
            LogState::Full,
            0,
        ),
        (
            "the header",
            Call::Append(0),
            0,
            MediaError::Io,
            LogState::Error(Fault::Write),
            1,
        ),
        (
            "a chunk, card full",
            Call::Append(0),
            1,
            MediaError::Full,
            LogState::Full,
            1,
        ),
        (
            "a chunk, card pulled",
            Call::Append(0),
            1,
            MediaError::NoCard,
            LogState::NoCard,
            1,
        ),
        (
            "the periodic sync",
            Call::Sync,
            0,
            MediaError::Io,
            LogState::Error(Fault::Sync),
            1,
        ),
        (
            "the padding",
            Call::Append(0),
            3,
            MediaError::Io,
            LogState::Error(Fault::Write),
            1,
        ),
        (
            "the last sync",
            Call::Sync,
            1,
            MediaError::Io,
            LogState::Error(Fault::Sync),
            1,
        ),
        (
            "the close",
            Call::Close,
            0,
            MediaError::Io,
            LogState::Error(Fault::Close),
            1,
        ),
    ];
    for (case, call, nth, error, state, closes) in cases {
        let mut rig = Rig::new().with_card(|card| card.failing(call, nth, error));
        let mut chunk = chunk();
        let mut store = LogStore::new(HEADER, &mut chunk);
        rig.poll(&mut store, false);
        // Arm, a chunk, a periodic sync, then disarm: padding, the last sync, the close.
        rig.poll(&mut store, true);
        rig.push(b"\0frame");
        rig.poll(&mut store, true);
        rig.at(SYNC_PERIOD_MS);
        rig.push(b"\0more");
        rig.poll(&mut store, true);
        rig.poll(&mut store, true);
        for _ in 0..4 {
            rig.poll(&mut store, false);
        }

        check!(store.status().state == state, "{case}");
        check!(store.status().write_errors == 1, "{case}");
        check!(!rig.is_open(), "{case}");
        check!(rig.card.count(Call::Close) == closes, "{case}");
    }
}

/// After a failure nothing is logged, armed or not, until a disarmed probe mounts the card;
/// then the next arming logs again.
#[test]
fn a_failure_closes_the_log_until_the_next_disarmed_probe() {
    let mut rig = Rig::new().with_card(|card| card.failing(Call::Append(0), 1, MediaError::Io));
    let mut chunk = chunk();
    let mut store = LogStore::new(HEADER, &mut chunk);
    rig.poll(&mut store, false);
    rig.poll(&mut store, true);
    rig.push(b"\0frame");
    rig.poll(&mut store, true);
    check!(store.status().state == LogState::Error(Fault::Write));

    rig.at(10 * PROBE_PERIOD_MS);
    rig.push(b"\0lost");
    check!(rig.poll(&mut store, true) == Step::Idle);
    check!(rig.card.count(Call::Probe) == 1, "armed: no probe");
    check!(rig.queued.borrow().bytes.is_empty());

    rig.poll(&mut store, false);
    check!(store.status().state == LogState::Ready);
    check!(rig.is_open());
    rig.poll(&mut store, true);
    check!(store.status().state == LogState::Logging);
    check!(
        store.status().file == Some(2),
        "the failed log's number taken"
    );
}

/// Frames queued while a probe runs (the vehicle armed meanwhile) are logged once it mounts.
#[test]
fn a_vehicle_armed_during_a_probe_keeps_its_first_frames() {
    let mut rig = Rig::new();
    rig.card.during_probe = Some((Rc::clone(&rig.queued), b"\0early".to_vec()));
    let mut chunk = chunk();
    let mut store = LogStore::new(HEADER, &mut chunk);

    rig.poll(&mut store, false);
    rig.poll(&mut store, true);
    rig.poll(&mut store, true);

    check!(rig.card.file(1) == b"\0header\0early");
}

/// Each arming opens the next file, its byte count from zero.
#[test]
fn each_arming_opens_the_next_file() {
    let mut rig = Rig::new();
    let mut chunk = chunk();
    let mut store = LogStore::new(HEADER, &mut chunk);
    rig.poll(&mut store, false);
    for flight in 1..=2 {
        rig.poll(&mut store, true);
        rig.push(b"\0frame");
        rig.poll(&mut store, true);
        check!(store.status().file == Some(flight));
        check!(store.status().bytes_written == 13, "flight {flight}");
        rig.finish(&mut store);
    }
    check!(
        rig.card.count(Call::Probe) == 1,
        "no probe between: numbered from the last"
    );
    check!(rig.card.files.keys().copied().collect::<Vec<_>>() == [1, 2]);
}

/// The last number taken by a log leaves none for the next arming: full, no file created.
#[test]
fn the_last_number_used_leaves_the_next_arming_full() {
    let mut rig = Rig::new().with_card(|mut card| {
        card.highest = Some(Some(MAX_FILE_NUMBER - 1));
        card
    });
    let mut chunk = chunk();
    let mut store = LogStore::new(HEADER, &mut chunk);
    rig.poll(&mut store, false);
    rig.poll(&mut store, true);
    rig.finish(&mut store);

    rig.poll(&mut store, true);

    check!(store.status().state == LogState::Full);
    check!(rig.card.count(Call::Create(MAX_FILE_NUMBER + 1)) == 0);
    check!(store.status().write_errors == 0);
}

/// The longest append or sync is kept.
#[test]
fn keeps_the_longest_write() {
    let mut rig = Rig::new();
    // A sync takes 30 ms, a 2-byte append 50, any other 5.
    rig.card.latency_ms = Box::new(|len| match len {
        0 => 30,
        2 => 50,
        _ => 5,
    });
    let mut chunk = chunk();
    let mut store = LogStore::new(HEADER, &mut chunk);
    rig.poll(&mut store, false);
    rig.poll(&mut store, true);
    check!(store.status().longest_write_ms == 5);
    rig.push(b"\0a");
    rig.poll(&mut store, true);
    check!(store.status().longest_write_ms == 50);
    rig.push(b"\0abc");
    rig.poll(&mut store, true);
    rig.finish(&mut store);

    check!(
        store.status().longest_write_ms == 50,
        "kept through shorter ones"
    );
}

/// The longest create is kept, a failed one included, apart from the writes.
#[test]
fn keeps_the_longest_create() {
    let mut rig = Rig::new().with_card(|card| card.failing(Call::Create(0), 2, MediaError::Io));
    // Log 1 takes 120 ms to create, log 2 40, log 3 (which fails) 200.
    rig.card.create_ms = Box::new(|number| [0, 120, 40, 200][number as usize]);
    let mut chunk = chunk();
    let mut store = LogStore::new(HEADER, &mut chunk);
    // (log, the longest create after it)
    for (number, longest_ms) in [(1, 120), (2, 120), (3, 200)] {
        rig.at(number * 10_000);
        rig.poll(&mut store, false);
        rig.poll(&mut store, true);
        rig.finish(&mut store);
        check!(
            store.status().longest_create_ms == longest_ms,
            "log {number}"
        );
    }
    check!(store.status().write_errors == 1);
    check!(store.status().longest_write_ms == 0);
}

/// A sync is timed too.
#[test]
fn times_a_sync() {
    let mut rig = Rig::new();
    rig.card.latency_ms = Box::new(|len| if len == 0 { 30 } else { 0 });
    let mut chunk = chunk();
    let mut store = LogStore::new(HEADER, &mut chunk);
    rig.poll(&mut store, false);
    rig.poll(&mut store, true);
    rig.finish(&mut store);

    check!(store.status().longest_write_ms == 30);
}

#[test]
fn names_each_log_file() {
    // (number, name)
    let cases: [(u32, &[u8; 12]); 4] = [
        (0, b"L0000000.LOG"),
        (42, b"L0000042.LOG"),
        (1_234_567, b"L1234567.LOG"),
        (MAX_FILE_NUMBER, b"L9999999.LOG"),
    ];
    for (number, name) in cases {
        check!(&file_name(number) == name, "{number}");
        check!(parse_file_name(name) == Some(number), "{number}");
    }
}

#[test]
fn reads_only_log_file_names() {
    // (case, name, number)
    let cases: [(&str, &[u8], Option<u32>); 9] = [
        ("a log", b"L0000042.LOG", Some(42)),
        ("lower case", b"l0000042.log", Some(42)),
        ("another prefix", b"X0000042.LOG", None),
        ("another extension", b"L0000042.TXT", None),
        ("no dot", b"L0000042_LOG", None),
        ("a letter in the number", b"L00000A2.LOG", None),
        ("short", b"L000042.LOG", None),
        ("long", b"L00000042.LOG", None),
        ("empty", b"", None),
    ];
    for (case, name, number) in cases {
        check!(parse_file_name(name) == number, "{case}");
    }
}

/// A source that reports more bytes than it was given room for: held to the chunk.
struct Overreporting;

impl LogSource for Overreporting {
    fn read(&mut self, out: &mut [u8]) -> usize {
        out.fill(9);
        out.len() + 10
    }

    fn set_open(&mut self, _open: bool) {}
}

/// A source that reports reading more than the chunk holds appends the chunk, not a panic.
#[test]
fn a_source_overreporting_its_read_is_held_to_the_chunk() {
    let clock = Rc::new(Cell::new(0));
    let mut card = Card::new(&clock);
    let mut source = Overreporting;
    let mut chunk = chunk();
    let mut store = LogStore::new(HEADER, &mut chunk);
    store.poll(false, &mut card, &mut source, || 0);
    store.poll(true, &mut card, &mut source, || 0);

    check!(store.poll(true, &mut card, &mut source, || 0) == Step::Worked);

    check!(card.count(Call::Append(CHUNK_BYTES)) == 1);
    check!(store.status().bytes_written as usize == HEADER.len() + CHUNK_BYTES);
}
