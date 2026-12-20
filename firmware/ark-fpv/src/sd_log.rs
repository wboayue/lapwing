//! The on-board flight log on the microSD card (#408): one file per arming in `/LOGS`, every
//! frame the publisher sends while armed, a record every tick ([`lapwing_drivers::log_store`]).
//!
//! The flight task's publisher pushes each armed tick's frames into a [`RING_BYTES`] byte ring
//! ([`LogRing`]); the writer, [`SdLog::run`], drains it to the card from the lowest priority
//! (RTIC priority 0), where nothing else runs. The card is SDMMC2 in 4-bit mode on IDMA, its
//! power switched by PC13 ([spec sheet](https://github.com/wboayue/lapwing/blob/main/docs/hardware/ark-fpv.md#microsd-card)).
//!
//! The FAT library (`embedded-sdmmc`) is blocking and embassy's SDMMC driver async: the writer
//! runs each driver call to completion with `block_on`, spinning, and the driver's own command
//! and busy waits spin too. That is the one blocking bus I/O on the board, and why the writer
//! sits below every other task: it only ever takes time nobody else wants
//! ([board runtime](https://github.com/wboayue/lapwing/blob/main/docs/architecture/flight-loop.md#board-runtime)).
//!
//! A card formatted with no partition table (PX4's) is shown to the FAT library with one made
//! up ([`CardLayout`]). The log's state and counters are kept in [`STATUS`] for the link's
//! diagnostics ([`status`]).

use core::cell::{Cell, RefCell};
use core::sync::atomic::{AtomicBool, Ordering};

use critical_section::Mutex;
use embassy_stm32::gpio::{Level, Output, Speed};
use embassy_stm32::peripherals::{PB4, PB14, PB15, PC13, PD6, PD7, PG11, SDMMC2};
use embassy_stm32::sdmmc::sd::{Addressable, Card, CmdBlock, DataBlock, StorageDevice};
use embassy_stm32::sdmmc::{self, Sdmmc};
use embassy_stm32::time::Hertz;
use embassy_stm32::{Peri, bind_interrupts};
use embedded_sdmmc::{
    Block, BlockCount, BlockDevice, BlockIdx, Mode, RawDirectory, RawFile, RawVolume,
    ShortFileName, TimeSource, Timestamp, VolumeIdx, VolumeManager,
};
use lapwing_drivers::card_layout::{BLOCK_BYTES, CardLayout, Location};
use lapwing_drivers::log_store::{
    self, CHUNK_BYTES, LOG_DIR, LogMedia, LogSource, LogStore, MediaError, Step,
};
use lapwing_link::diagnostics::{FlightLogStatus, LogFault, LogState};
use lapwing_link::flight_log::{
    LogConsumer, LogHeader, LogProducer, LogRing, MAX_LOG_FRAME_LEN, encode_frame,
};
use rtic_monotonics::systick::prelude::*;

use crate::Mono;
use crate::sensors::now_ms;

bind_interrupts!(struct Irqs {
    SDMMC2 => sdmmc::InterruptHandler<SDMMC2>;
});

/// The ring between the publisher and the writer, in bytes: 1.4 s of the heaviest armed stream
/// (a 343 B record every 4 ms tick plus the link's other frames, about 92 KB/s), past the card's
/// slowest write measured, 78 ms
/// ([findings](https://github.com/wboayue/lapwing/blob/main/docs/findings/ark-fpv-sd-card.md)).
pub const RING_BYTES: usize = 128 * 1024;

/// How long the writer waits when it has nothing to do (a chunk not yet queued, or a probe not
/// yet due), in ms: the ring fills less than 1 KB meanwhile.
const IDLE_WAIT_MS: u32 = 10;
/// How long the card's supply settles after PC13 turns it on, in ms, before the first command.
const POWER_SETTLE_MS: u32 = 250;
/// The card's bus clocks, tried in order at each probe: 25 MHz, the default speed every SD card
/// supports (PX4 runs it at 24 MHz), then half that, for a card or a contact that gives CRC
/// errors at full speed.
const BUS_CLOCKS: [Hertz; 2] = [Hertz(25_000_000), Hertz(12_500_000)];

/// Whether the vehicle is armed: the flight task sets it after each tick ([`set_armed`]), the
/// writer reads it.
static ARMED: AtomicBool = AtomicBool::new(false);

/// The log's state and counters, as the writer last saw them: whole, under a critical section,
/// so a diagnostics reply never mixes two of the writer's polls. No card until the writer's
/// first probe.
static STATUS: Mutex<Cell<FlightLogStatus>> = Mutex::new(Cell::new(FlightLogStatus {
    state: LogState::NoCard,
    ring_capacity_bytes: (RING_BYTES - 1) as u32,
    ..FlightLogStatus::unsupported()
}));

/// Tells the writer whether the vehicle is armed: after each tick.
pub fn set_armed(armed: bool) {
    ARMED.store(armed, Ordering::Relaxed);
}

/// The log's state and counters, for the link's diagnostics.
pub fn status() -> FlightLogStatus {
    critical_section::with(|cs| STATUS.borrow(cs).get())
}

/// The card's pins and peripheral, and its power switch.
pub struct SdPins {
    pub sdmmc: Peri<'static, SDMMC2>,
    pub ck: Peri<'static, PD6>,
    pub cmd: Peri<'static, PD7>,
    pub d0: Peri<'static, PB14>,
    pub d1: Peri<'static, PB15>,
    pub d2: Peri<'static, PG11>,
    pub d3: Peri<'static, PB4>,
    pub power: Peri<'static, PC13>,
}

/// What the log keeps for as long as the board runs: the ring and the writer's buffers. A
/// `static` (an RTIC `init` local), so in AXI SRAM, which the SDMMC's IDMA reaches; the stack,
/// in DTCM, it doesn't.
pub struct Storage {
    ring: LogRing<RING_BYTES>,
    /// The block each card transfer goes through.
    data: DataBlock,
    /// The card's registers, read while it starts.
    cmd: CmdBlock,
    /// The bytes on their way from the ring to the card ([`LogStore`]'s).
    chunk: [u8; CHUNK_BYTES],
    /// Each log's first frame, encoded once.
    header: [u8; MAX_LOG_FRAME_LEN],
}

impl Storage {
    pub const fn new() -> Self {
        Self {
            ring: LogRing::new(),
            data: DataBlock::new(),
            cmd: CmdBlock::new(),
            chunk: [0; CHUNK_BYTES],
            header: [0; MAX_LOG_FRAME_LEN],
        }
    }

    /// The publisher's end of the ring, and the writer, which owns the rest and drives `pins`.
    pub fn split(&'static mut self, pins: SdPins) -> (LogProducer<'static>, SdLog) {
        let (producer, consumer) = self.ring.split();
        let writer = SdLog {
            pins,
            ring: consumer,
            data: &mut self.data,
            cmd: &mut self.cmd,
            chunk: &mut self.chunk,
            header: &mut self.header,
        };
        (producer, writer)
    }
}

/// The log's writer: see the [module](self).
pub struct SdLog {
    pins: SdPins,
    ring: LogConsumer<'static>,
    data: &'static mut DataBlock,
    cmd: &'static mut CmdBlock,
    chunk: &'static mut [u8; CHUNK_BYTES],
    header: &'static mut [u8; MAX_LOG_FRAME_LEN],
}

impl SdLog {
    /// Powers the card, then for as long as the board runs, polls the [`LogStore`] with the
    /// vehicle's armed state, publishing its status after each poll, and waits
    /// [`IDLE_WAIT_MS`] whenever it has nothing to do.
    pub async fn run(self) {
        let SdLog {
            pins,
            ring,
            data,
            cmd,
            chunk,
            header,
        } = self;
        let _power = Output::new(pins.power, Level::High, Speed::Low);
        Mono::delay(rtic_monotonics::fugit::ExtU32::millis(POWER_SETTLE_MS)).await;

        // `LAPWING_BUILD` names the commit; the board has no clock to date the log by.
        let writer = concat!("ark-fpv ", env!("LAPWING_BUILD"));
        // Fits: `MAX_LOG_FRAME_LEN` holds any frame.
        let header_len = encode_frame(&LogHeader::new(writer, 0), header).unwrap_or(0);
        let header = &header[..header_len];

        let mut sdmmc = Sdmmc::new_4bit(
            pins.sdmmc,
            Irqs,
            pins.ck,
            pins.cmd,
            pins.d0,
            pins.d1,
            pins.d2,
            pins.d3,
            sdmmc::Config::default(),
        );
        let blocks = Blocks {
            card: RefCell::new(CardIo {
                device: StorageDevice::new_uninit_sd_card(&mut sdmmc),
                data,
            }),
            layout: CardLayout::detect(&[0; BLOCK_BYTES], 0),
        };
        let mut card = SdCard {
            volumes: Some(VolumeManager::new_with_limits(blocks, NoClock, 0)),
            cmd,
            open: None,
            file: None,
        };
        let mut source = Source {
            ring,
            whole_chunks: false,
        };
        let mut store = LogStore::new(header, chunk);
        loop {
            let armed = ARMED.load(Ordering::Relaxed);
            source.whole_chunks = armed;
            let step = store.poll(armed, &mut card, &mut source, now_ms);
            publish(&store, &source.ring);
            if step == Step::Idle {
                Mono::delay(rtic_monotonics::fugit::ExtU32::millis(IDLE_WAIT_MS)).await;
            }
        }
    }
}

/// Keeps the store's status and the ring's counters in [`STATUS`].
fn publish(store: &LogStore<'_>, ring: &LogConsumer<'_>) {
    let log = store.status();
    let ring = ring.stats();
    let status = FlightLogStatus {
        state: link_state(log.state),
        file_number: log.file,
        bytes_written: log.bytes_written,
        frames_dropped: ring.dropped_frames,
        write_errors: log.write_errors,
        ring_high_water_bytes: ring.high_water_bytes,
        ring_capacity_bytes: ring.capacity_bytes,
        longest_write_ms: log.longest_write_ms,
    };
    critical_section::with(|cs| STATUS.borrow(cs).set(status));
}

/// The store's state as the link reports it.
fn link_state(state: log_store::LogState) -> LogState {
    use log_store::{Fault, LogState as Store};
    match state {
        Store::NoCard => LogState::NoCard,
        Store::Ready => LogState::Ready,
        Store::Logging => LogState::Logging,
        Store::Full => LogState::Full,
        Store::Error(fault) => LogState::Error(match fault {
            Fault::Mount => LogFault::Mount,
            Fault::Create => LogFault::Create,
            Fault::Write => LogFault::Write,
            Fault::Sync => LogFault::Sync,
            Fault::Close => LogFault::Close,
        }),
    }
}

/// The ring as the store's source. Armed, it hands over only whole chunks: an append of a
/// chunk rewrites each card block once, where appends of whatever a 10 ms wait queued would
/// rewrite the block they end in on the next. Disarmed, it hands over what is left.
struct Source {
    ring: LogConsumer<'static>,
    whole_chunks: bool,
}

impl LogSource for Source {
    fn read(&mut self, out: &mut [u8]) -> usize {
        if self.whole_chunks && self.ring.len() < out.len() {
            return 0;
        }
        self.ring.read(out)
    }

    fn set_open(&mut self, open: bool) {
        if open {
            self.ring.open();
        } else {
            self.ring.close();
        }
    }
}

/// The volume manager over the card: two directories (the root while `/LOGS` opens, then
/// `/LOGS`), one file, one volume.
type Volumes<'d> = VolumeManager<Blocks<'d>, NoClock, 2, 1, 1>;

/// The card's FAT volume, as the store reaches it: `/LOGS` open from a probe on, and the log
/// file while one is.
struct SdCard<'d> {
    /// Rebuilt by each probe, so no handle or cached block outlives a card swap; `None` only
    /// while a probe rebuilds it.
    volumes: Option<Volumes<'d>>,
    cmd: &'d mut CmdBlock,
    open: Option<(RawVolume, RawDirectory)>,
    file: Option<RawFile>,
}

impl<'d> SdCard<'d> {
    fn volumes(&self) -> Result<&Volumes<'d>, MediaError> {
        self.volumes.as_ref().ok_or(MediaError::Io)
    }

    fn file(&self) -> Result<RawFile, MediaError> {
        self.file.ok_or(MediaError::Io)
    }

    /// Starts the card (again) and opens `/LOGS`, making it if it's missing.
    fn mount(&mut self) -> Result<RawDirectory, MediaError> {
        let (mut blocks, clock) = self.volumes.take().ok_or(MediaError::Io)?.free();
        let started = blocks.start(self.cmd);
        let volumes = self
            .volumes
            .insert(VolumeManager::new_with_limits(blocks, clock, 0));
        started?;
        let volume = volumes.open_raw_volume(VolumeIdx(0)).map_err(media_error)?;
        let opened = open_log_dir(volumes, volume);
        if opened.is_err() {
            let _ = volumes.close_volume(volume);
        }
        let logs = opened?;
        self.open = Some((volume, logs));
        Ok(logs)
    }
}

/// Opens `/LOGS` on `volume`, making it first if it's missing.
fn open_log_dir(volumes: &Volumes<'_>, volume: RawVolume) -> Result<RawDirectory, MediaError> {
    let root = volumes.open_root_dir(volume).map_err(media_error)?;
    let made = match volumes.make_dir_in_dir(root, LOG_DIR) {
        Ok(()) | Err(embedded_sdmmc::Error::DirAlreadyExists) => Ok(()),
        Err(error) => Err(media_error(error)),
    };
    let logs = made.and_then(|()| volumes.open_dir(root, LOG_DIR).map_err(media_error));
    let _ = volumes.close_dir(root);
    logs
}

impl LogMedia for SdCard<'_> {
    fn probe(&mut self) -> Result<Option<u32>, MediaError> {
        // A rebuilt volume manager drops whatever was open.
        self.open = None;
        self.file = None;
        let logs = self.mount()?;
        let mut highest = None;
        self.volumes()?
            .iterate_dir(logs, |entry| {
                highest = highest.max(log_number(&entry.name));
                core::ops::ControlFlow::Continue(())
            })
            .map_err(media_error)?;
        Ok(highest)
    }

    fn create(&mut self, number: u32) -> Result<(), MediaError> {
        let (_, logs) = self.open.ok_or(MediaError::Io)?;
        let name = log_store::file_name(number);
        // ASCII: `file_name` writes only letters, digits, and a dot.
        let name = core::str::from_utf8(&name).map_err(|_| MediaError::Io)?;
        let file = self
            .volumes()?
            .open_file_in_dir(logs, name, Mode::ReadWriteCreate)
            .map_err(media_error)?;
        self.file = Some(file);
        Ok(())
    }

    fn append(&mut self, bytes: &[u8]) -> Result<(), MediaError> {
        let file = self.file()?;
        self.volumes()?.write(file, bytes).map_err(media_error)
    }

    fn sync(&mut self) -> Result<(), MediaError> {
        let file = self.file()?;
        self.volumes()?.flush_file(file).map_err(media_error)
    }

    fn close(&mut self) -> Result<(), MediaError> {
        let file = self.file.take().ok_or(MediaError::Io)?;
        self.volumes()?.close_file(file).map_err(media_error)
    }
}

/// The number of the log named `name`, if it is one (`L0000042.LOG`).
fn log_number(name: &ShortFileName) -> Option<u32> {
    let (base, extension) = (name.base_name(), name.extension());
    if base.len() != 8 || extension.len() != 3 {
        return None;
    }
    let mut full = [b'.'; 12];
    full[..8].copy_from_slice(base);
    full[9..].copy_from_slice(extension);
    log_store::parse_file_name(&full)
}

/// What a card failure means to the store: a card that stopped answering is gone, a volume
/// with no free cluster is full, anything else an I/O error.
fn media_error(error: embedded_sdmmc::Error<CardError>) -> MediaError {
    match error {
        embedded_sdmmc::Error::DeviceError(CardError::Sd(error)) => sd_error(error),
        embedded_sdmmc::Error::DiskFull | embedded_sdmmc::Error::NotEnoughSpace => MediaError::Full,
        _ => MediaError::Io,
    }
}

/// A command no card answered (the hardware's response timeout) is no card; anything else, a
/// card that answered wrong.
fn sd_error(error: sdmmc::Error) -> MediaError {
    match error {
        sdmmc::Error::Timeout | sdmmc::Error::NoCard => MediaError::NoCard,
        _ => MediaError::Io,
    }
}

/// The card's blocks, as the FAT library reads and writes them: through [`CardLayout`], one
/// block at a time through the IDMA's buffer.
struct Blocks<'d> {
    card: RefCell<CardIo<'d>>,
    layout: CardLayout,
}

/// The card's driver and the buffer its transfers go through.
struct CardIo<'d> {
    device: StorageDevice<'d, 'static, Card>,
    data: &'d mut DataBlock,
}

/// Why a block transfer failed.
#[derive(Debug)]
enum CardError {
    /// The card's driver failed.
    Sd(sdmmc::Error),
    /// A write to the made-up MBR of a card without one.
    MbrWrite,
    /// The card was already in use: a call from within another, which the FAT library never
    /// makes.
    Busy,
}

impl core::fmt::Display for CardError {
    /// Empty: nothing on the board formats errors (flash size).
    fn fmt(&self, _: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        Ok(())
    }
}

impl core::error::Error for CardError {}

impl Blocks<'_> {
    /// Starts the card at the first of [`BUS_CLOCKS`] that works and reads its layout from
    /// block 0.
    fn start(&mut self, cmd: &mut CmdBlock) -> Result<(), MediaError> {
        let card = self.card.get_mut();
        let mut started = Err(MediaError::NoCard);
        for clock in BUS_CLOCKS {
            // Blocking: see the module.
            started =
                embassy_futures::block_on(card.device.reacquire(cmd, clock)).map_err(sd_error);
            // Started, or no card to start; a card that answered wrong gets the slower clock.
            if started != Err(MediaError::Io) {
                break;
            }
        }
        started?;
        card.read(0).map_err(sd_error)?;
        let card_blocks =
            u32::try_from(card.device.card().size() / BLOCK_BYTES as u64).unwrap_or(u32::MAX);
        self.layout = CardLayout::detect(card.data, card_blocks);
        Ok(())
    }
}

impl CardIo<'_> {
    /// Reads card block `index` into the buffer. Blocking: see the module.
    fn read(&mut self, index: u32) -> Result<(), sdmmc::Error> {
        embassy_futures::block_on(self.device.read_block(index, self.data))
    }
}

impl BlockDevice for Blocks<'_> {
    type Error = CardError;

    fn read(&self, blocks: &mut [Block], start: BlockIdx) -> Result<(), CardError> {
        let mut card = self.card.try_borrow_mut().map_err(|_| CardError::Busy)?;
        for (offset, block) in (0..).zip(blocks.iter_mut()) {
            match self.layout.locate(start.0.wrapping_add(offset)) {
                Location::Mbr => self.layout.write_mbr(&mut block.contents),
                Location::Card(index) => {
                    card.read(index).map_err(CardError::Sd)?;
                    block.contents.copy_from_slice(&card.data[..]);
                }
            }
        }
        Ok(())
    }

    fn write(&self, blocks: &[Block], start: BlockIdx) -> Result<(), CardError> {
        let mut card = self.card.try_borrow_mut().map_err(|_| CardError::Busy)?;
        let CardIo { device, data } = &mut *card;
        for (offset, block) in (0..).zip(blocks) {
            let Location::Card(index) = self.layout.locate(start.0.wrapping_add(offset)) else {
                return Err(CardError::MbrWrite);
            };
            let data: &mut DataBlock = data;
            data.copy_from_slice(&block.contents);
            // Blocking: see the module.
            embassy_futures::block_on(device.write_block(index, data)).map_err(CardError::Sd)?;
        }
        Ok(())
    }

    fn num_blocks(&self) -> Result<BlockCount, CardError> {
        Ok(BlockCount(self.layout.num_blocks()))
    }
}

/// The board has no clock: every file is dated 1980-01-01, FAT's earliest date.
struct NoClock;

impl TimeSource for NoClock {
    fn get_timestamp(&self) -> Timestamp {
        Timestamp {
            year_since_1970: 10,
            zero_indexed_month: 0,
            zero_indexed_day: 0,
            hours: 0,
            minutes: 0,
            seconds: 0,
        }
    }
}
