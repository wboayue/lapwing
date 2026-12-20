//! A board's on-board flight log: one file per arming on a card, written by a task below the
//! flight loop's from the bytes the flight loop queues.
//!
//! [`LogStore`] decides what the writer task does next; it does no I/O of its own. The board
//! reaches the card through [`LogMedia`] (a FAT volume's `/LOGS` directory) and the queued
//! bytes through [`LogSource`] (the link's log ring), and calls [`LogStore::poll`] in a loop:
//!
//! - **Disarmed, no log open:** every [`PROBE_PERIOD_MS`] it looks for the card
//!   ([`LogMedia::probe`]): mounted, the state reads [`LogState::Ready`] and the next file
//!   number is the highest present plus one; otherwise [`LogState::NoCard`],
//!   [`LogState::Full`], or [`LogState::Error`]. It never probes armed: a card's mount takes
//!   longer than the ring holds frames.
//! - **Armed and ready:** it creates `/LOGS/L<number>.LOG` ([`file_name`]), writes the log's
//!   header, then drains the source into the file, [`CHUNK_BYTES`] at a time, syncing every
//!   [`SYNC_PERIOD_MS`] so a power cut loses at most that much (as PX4's `LogWriterFile` syncs
//!   about once a second).
//! - **Disarmed while logging:** it drains what is left, pads the file with zeros to a whole
//!   [`BLOCK_BYTES`] block (zeros read as empty frames), syncs, and closes it.
//!
//! The source is opened before each probe, so a vehicle armed while a probe runs keeps its first
//! frames, and closed (its bytes discarded) whenever the card fails or fills: nothing is logged
//! until the next disarmed probe mounts it again.
//!
//! An arming is what the writer sees between its polls: the log ends only once a poll finds the
//! vehicle disarmed and the source drained. A vehicle disarmed and armed again before that (between
//! two polls, or while the writer drains a backlog) keeps writing the same file, the flights apart
//! only in their records' times. The publisher logs only armed ticks, so the disarming tick's own
//! frames aren't in the log.
//!
//! # Examples
//!
//! ```
//! use lapwing_drivers::log_store::{LogMedia, LogSource, LogState, LogStore, MediaError, CHUNK_BYTES};
//!
//! /// A card in RAM, holding one file at a time.
//! #[derive(Default)]
//! struct RamCard { file: Vec<u8>, number: u32 }
//!
//! impl LogMedia for RamCard {
//!     fn probe(&mut self) -> Result<Option<u32>, MediaError> { Ok(Some(41)) }
//!     fn create(&mut self, number: u32) -> Result<(), MediaError> {
//!         self.number = number;
//!         Ok(())
//!     }
//!     fn append(&mut self, bytes: &[u8]) -> Result<(), MediaError> {
//!         self.file.extend_from_slice(bytes);
//!         Ok(())
//!     }
//!     fn sync(&mut self) -> Result<(), MediaError> { Ok(()) }
//!     fn close(&mut self) -> Result<(), MediaError> { Ok(()) }
//! }
//!
//! /// Queued bytes.
//! #[derive(Default)]
//! struct Queue { bytes: Vec<u8>, open: bool }
//!
//! impl LogSource for Queue {
//!     fn read(&mut self, out: &mut [u8]) -> usize {
//!         let len = out.len().min(self.bytes.len());
//!         out[..len].copy_from_slice(&self.bytes[..len]);
//!         self.bytes.drain(..len);
//!         len
//!     }
//!     fn set_open(&mut self, open: bool) {
//!         self.open = open;
//!         if !open { self.bytes.clear(); }
//!     }
//! }
//!
//! let (mut card, mut queue) = (RamCard::default(), Queue::default());
//! let mut chunk = [0; CHUNK_BYTES];
//! let mut store = LogStore::new(b"\0header", &mut chunk);
//! let now = || 0;
//!
//! store.poll(false, &mut card, &mut queue, now);
//! assert_eq!(store.status().state, LogState::Ready);
//!
//! store.poll(true, &mut card, &mut queue, now); // arms: L0000042.LOG and its header
//! queue.bytes.extend_from_slice(b"\0frame");
//! store.poll(true, &mut card, &mut queue, now);
//! while store.status().state == LogState::Logging {
//!     store.poll(false, &mut card, &mut queue, now); // disarmed: finish the file
//! }
//! assert_eq!(card.number, 42);
//! assert_eq!(&card.file[..13], b"\0header\0frame");
//! assert_eq!(card.file.len(), 512, "padded to a block");
//! ```

#[cfg(test)]
mod tests;

/// Bytes drained from the source per append: a whole number of card blocks, so a FAT volume
/// writes them without reading a block first.
pub const CHUNK_BYTES: usize = 8 * BLOCK_BYTES;

/// A card's block: a closed log is padded to a whole number of them.
pub const BLOCK_BYTES: usize = 512;

/// How often a log is synced while it is written, in ms: what a power cut can lose.
pub const SYNC_PERIOD_MS: u32 = 1000;

/// How often a disarmed board looks for a card when no log is open, in ms.
pub const PROBE_PERIOD_MS: u32 = 2000;

/// The highest log file number: an 8.3 name holds `L` and seven digits.
pub const MAX_FILE_NUMBER: u32 = 9_999_999;

/// The directory the logs go in, at the volume's root.
pub const LOG_DIR: &str = "LOGS";

/// The card, as the writer task reaches it: a FAT volume's [`LOG_DIR`], one file open at a
/// time. Every call blocks until the card answers.
pub trait LogMedia {
    /// Powers and mounts the card, creating [`LOG_DIR`] if it is missing, and returns the
    /// highest log file number in it ([`parse_file_name`]), `None` when it holds no log.
    fn probe(&mut self) -> Result<Option<u32>, MediaError>;

    /// Creates the log file `number` ([`file_name`]) in [`LOG_DIR`], empty, and opens it.
    fn create(&mut self, number: u32) -> Result<(), MediaError>;

    /// Appends `bytes` to the open file.
    fn append(&mut self, bytes: &[u8]) -> Result<(), MediaError>;

    /// Writes the open file's data and its directory entry to the card, so a power cut keeps
    /// what was appended.
    fn sync(&mut self) -> Result<(), MediaError>;

    /// Closes the open file, syncing it.
    fn close(&mut self) -> Result<(), MediaError>;
}

/// Why a [`LogMedia`] call failed.
#[derive(Clone, Copy, Debug, PartialEq, Eq, thiserror::Error)]
pub enum MediaError {
    /// No card answers.
    #[error("no card")]
    NoCard,
    /// The card has no room left.
    #[error("card full")]
    Full,
    /// Anything else: the volume isn't FAT, a command failed, a CRC didn't match.
    #[error("card error")]
    Io,
}

/// The bytes the flight loop queued for the log: the link's log ring on a board.
pub trait LogSource {
    /// Moves up to `out.len()` queued bytes into `out`, oldest first, and returns how many.
    fn read(&mut self, out: &mut [u8]) -> usize;

    /// Opens the source (it takes frames) or closes it (it takes none, and discards those
    /// queued).
    fn set_open(&mut self, open: bool);
}

/// What the log is doing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LogState {
    /// No card answered the last probe.
    NoCard,
    /// A card is mounted: the next arming starts a log.
    Ready,
    /// A log file is open: armed, or disarmed and finishing it.
    Logging,
    /// The card has no room for another byte, or every file number is taken.
    Full,
    /// A card operation failed.
    Error(Fault),
}

/// Which card operation failed: [`LogState::Error`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Mounting the volume or reading [`LOG_DIR`].
    Mount,
    /// Creating the log file.
    Create,
    /// Appending to it.
    Write,
    /// Syncing it.
    Sync,
    /// Closing it.
    Close,
}

/// What [`LogStore::poll`] did.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Step {
    /// A card operation: poll again at once.
    Worked,
    /// Nothing to do now: the task may wait before polling again.
    Idle,
}

/// The log's state and counters since boot: what a board reports.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LogStatus {
    /// What the log is doing.
    pub state: LogState,
    /// The number of the file open, or else the last one opened since boot.
    pub file: Option<u32>,
    /// Bytes appended to that file, padding included, saturating.
    pub bytes_written: u32,
    /// Failed creates, appends, syncs, and closes, saturating.
    pub write_errors: u32,
    /// The longest append or sync, in ms.
    pub longest_write_ms: u32,
    /// The longest create, failed ones included, in ms: the start of a log, which the ring
    /// rides out as it does a write.
    pub longest_create_ms: u32,
}

/// The writer task's state: see the [module](self).
pub struct LogStore<'a> {
    /// The first frame of every log: the link's `LogHeader`, encoded once by the board.
    header: &'a [u8],
    /// Where drained bytes and padding go on their way to the card.
    chunk: &'a mut [u8; CHUNK_BYTES],
    state: LogState,
    /// The number the next log takes.
    next_number: u32,
    file: Option<u32>,
    bytes_written: u32,
    /// Bytes appended since the last sync.
    unsynced: bool,
    last_sync_ms: u32,
    /// When the last probe started; `None` before the first, which is due at once.
    last_probe_ms: Option<u32>,
    write_errors: u32,
    longest_write_ms: u32,
    longest_create_ms: u32,
}

impl<'a> LogStore<'a> {
    /// No card looked for yet, each log to start with `header`, draining through `chunk`.
    pub fn new(header: &'a [u8], chunk: &'a mut [u8; CHUNK_BYTES]) -> Self {
        Self {
            header,
            chunk,
            state: LogState::NoCard,
            next_number: 1,
            file: None,
            bytes_written: 0,
            unsynced: false,
            last_sync_ms: 0,
            last_probe_ms: None,
            write_errors: 0,
            longest_write_ms: 0,
            longest_create_ms: 0,
        }
    }

    /// The log's state and counters.
    pub fn status(&self) -> LogStatus {
        LogStatus {
            state: self.state,
            file: self.file,
            bytes_written: self.bytes_written,
            write_errors: self.write_errors,
            longest_write_ms: self.longest_write_ms,
            longest_create_ms: self.longest_create_ms,
        }
    }

    /// Takes the next step with the vehicle `armed`: at most one card operation, or the few of
    /// starting or finishing a log. `now_ms` reads a millisecond clock that may wrap; it times
    /// each write.
    pub fn poll(
        &mut self,
        armed: bool,
        media: &mut impl LogMedia,
        source: &mut impl LogSource,
        mut now_ms: impl FnMut() -> u32,
    ) -> Step {
        let now = now_ms();
        match self.state {
            LogState::Logging => self.log(armed, now, media, source, &mut now_ms),
            LogState::Ready if armed => self.start(now, media, source, &mut now_ms),
            // Not ready: nothing logs until a disarmed probe mounts the card.
            _ if armed => Step::Idle,
            _ if self
                .last_probe_ms
                .is_none_or(|last| now.wrapping_sub(last) >= PROBE_PERIOD_MS) =>
            {
                self.probe(now, media, source)
            }
            _ => Step::Idle,
        }
    }

    /// Looks for the card, the source open while it does.
    fn probe(&mut self, now: u32, media: &mut impl LogMedia, source: &mut impl LogSource) -> Step {
        self.last_probe_ms = Some(now);
        source.set_open(true);
        match media.probe() {
            Ok(highest) => {
                let next = highest.map_or(1, |number| number.saturating_add(1));
                if next > MAX_FILE_NUMBER {
                    // Every number taken: no room for another log, as for a card with no space.
                    self.fail(MediaError::Full, Fault::Mount, source);
                } else {
                    self.next_number = next;
                    self.state = LogState::Ready;
                }
            }
            Err(error) => self.fail(error, Fault::Mount, source),
        }
        Step::Worked
    }

    /// Creates the next log file and writes its header.
    fn start(
        &mut self,
        now: u32,
        media: &mut impl LogMedia,
        source: &mut impl LogSource,
        now_ms: &mut impl FnMut() -> u32,
    ) -> Step {
        let number = self.next_number;
        if number > MAX_FILE_NUMBER {
            self.fail(MediaError::Full, Fault::Create, source);
            return Step::Worked;
        }
        let started = now_ms();
        let created = media.create(number);
        let took = now_ms().wrapping_sub(started);
        self.longest_create_ms = self.longest_create_ms.max(took);
        if let Err(error) = created {
            self.fail_write(error, Fault::Create, source);
            return Step::Worked;
        }
        self.next_number = number + 1;
        self.file = Some(number);
        self.bytes_written = 0;
        self.last_sync_ms = now;
        self.state = LogState::Logging;
        let header = self.header;
        if let Err(error) = self.append(media, header, now_ms) {
            self.abandon(error, Fault::Write, media, source);
        }
        Step::Worked
    }

    /// One step of an open log: a sync when due, else a chunk of the source, else (disarmed,
    /// the source drained) the file's end.
    fn log(
        &mut self,
        armed: bool,
        now: u32,
        media: &mut impl LogMedia,
        source: &mut impl LogSource,
        now_ms: &mut impl FnMut() -> u32,
    ) -> Step {
        if self.unsynced && now.wrapping_sub(self.last_sync_ms) >= SYNC_PERIOD_MS {
            if let Err(error) = self.sync(now, media, now_ms) {
                self.abandon(error, Fault::Sync, media, source);
            }
            return Step::Worked;
        }
        // A source reporting more than it was given room for is held to the chunk.
        let read = source.read(&mut self.chunk[..]).min(CHUNK_BYTES);
        if read > 0 {
            if let Err(error) = self.append_chunk(media, read, now_ms) {
                self.abandon(error, Fault::Write, media, source);
            }
            return Step::Worked;
        }
        if armed {
            return Step::Idle;
        }
        self.finish(now, media, source, now_ms);
        Step::Worked
    }

    /// Pads the file to a whole block, syncs, and closes it.
    fn finish(
        &mut self,
        now: u32,
        media: &mut impl LogMedia,
        source: &mut impl LogSource,
        now_ms: &mut impl FnMut() -> u32,
    ) {
        let written = u64::from(self.bytes_written);
        // Under a block: fits the chunk.
        let padding = (written.next_multiple_of(BLOCK_BYTES as u64) - written) as usize;
        if padding > 0 {
            self.chunk[..padding].fill(0);
            if let Err(error) = self.append_chunk(media, padding, now_ms) {
                return self.abandon(error, Fault::Write, media, source);
            }
        }
        if let Err(error) = self.sync(now, media, now_ms) {
            return self.abandon(error, Fault::Sync, media, source);
        }
        if let Err(error) = media.close() {
            return self.fail_write(error, Fault::Close, source);
        }
        self.state = LogState::Ready;
    }

    /// Appends the chunk's first `len` bytes.
    fn append_chunk(
        &mut self,
        media: &mut impl LogMedia,
        len: usize,
        now_ms: &mut impl FnMut() -> u32,
    ) -> Result<(), MediaError> {
        let started = now_ms();
        let result = media.append(&self.chunk[..len]);
        self.appended(started, len, result, now_ms)
    }

    /// Appends `bytes`, outside the chunk.
    fn append(
        &mut self,
        media: &mut impl LogMedia,
        bytes: &[u8],
        now_ms: &mut impl FnMut() -> u32,
    ) -> Result<(), MediaError> {
        let started = now_ms();
        let result = media.append(bytes);
        self.appended(started, bytes.len(), result, now_ms)
    }

    /// Counts an append of `len` bytes started at `started`.
    fn appended(
        &mut self,
        started: u32,
        len: usize,
        result: Result<(), MediaError>,
        now_ms: &mut impl FnMut() -> u32,
    ) -> Result<(), MediaError> {
        self.timed(started, now_ms);
        result?;
        let len = u32::try_from(len).unwrap_or(u32::MAX);
        self.bytes_written = self.bytes_written.saturating_add(len);
        self.unsynced = true;
        Ok(())
    }

    /// Syncs the file, counting the sync's time.
    fn sync(
        &mut self,
        now: u32,
        media: &mut impl LogMedia,
        now_ms: &mut impl FnMut() -> u32,
    ) -> Result<(), MediaError> {
        let started = now_ms();
        let result = media.sync();
        self.timed(started, now_ms);
        result?;
        self.unsynced = false;
        self.last_sync_ms = now;
        Ok(())
    }

    /// Keeps the longest write, one that started at `started`.
    fn timed(&mut self, started: u32, now_ms: &mut impl FnMut() -> u32) {
        let took = now_ms().wrapping_sub(started);
        self.longest_write_ms = self.longest_write_ms.max(took);
    }

    /// A write to the open file failed: closes it, keeping what was synced, then fails.
    fn abandon(
        &mut self,
        error: MediaError,
        fault: Fault,
        media: &mut impl LogMedia,
        source: &mut impl LogSource,
    ) {
        // Whatever the close says, the log has ended.
        let _ = media.close();
        self.fail_write(error, fault, source);
    }

    /// A card write failed: counts it, then fails.
    fn fail_write(&mut self, error: MediaError, fault: Fault, source: &mut impl LogSource) {
        self.write_errors = self.write_errors.saturating_add(1);
        self.fail(error, fault, source);
    }

    /// The card failed in `fault`'s operation: the state `error` names, the source closed.
    fn fail(&mut self, error: MediaError, fault: Fault, source: &mut impl LogSource) {
        self.state = match error {
            MediaError::NoCard => LogState::NoCard,
            MediaError::Full => LogState::Full,
            MediaError::Io => LogState::Error(fault),
        };
        source.set_open(false);
    }
}

/// The 8.3 name of log file `number`, `L` and its last seven digits: `L0000042.LOG`. ASCII.
///
/// # Examples
///
/// ```
/// use lapwing_drivers::log_store::{file_name, parse_file_name};
///
/// assert_eq!(&file_name(42), b"L0000042.LOG");
/// assert_eq!(parse_file_name(&file_name(42)), Some(42));
/// ```
pub fn file_name(number: u32) -> [u8; 12] {
    let mut name = *b"L0000000.LOG";
    let mut rest = number;
    for digit in name[1..8].iter_mut().rev() {
        *digit = b'0' + (rest % 10) as u8;
        rest /= 10;
    }
    name
}

/// The number of the log file named `name` ([`file_name`]'s form, either case), or `None` for
/// any other name.
pub fn parse_file_name(name: &[u8]) -> Option<u32> {
    let name: &[u8; 12] = name.try_into().ok()?;
    let (stem, extension) = name.split_at(8);
    if !stem[0].eq_ignore_ascii_case(&b'L') || !extension.eq_ignore_ascii_case(b".LOG") {
        return None;
    }
    stem[1..].iter().try_fold(0u32, |number, &digit| {
        digit
            .is_ascii_digit()
            .then(|| number * 10 + u32::from(digit - b'0'))
    })
}
