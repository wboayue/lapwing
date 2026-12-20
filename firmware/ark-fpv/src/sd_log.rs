//! The on-board flight log on the microSD card (#408): one file per arming in `/LOGS`, every
//! frame the publisher sends while armed, a record every tick ([`lapwing_drivers::log_store`]).
//!
//! The flight task's publisher pushes each armed tick's frames into a [`RING_BYTES`] byte ring
//! ([`LogRing`]); the writer, [`SdLog::run`], drains it to the card from the lowest priority
//! (RTIC priority 0), where nothing else runs. The card is SDMMC2 in 4-bit mode on IDMA, its
//! power switched by PC13 ([spec sheet](https://github.com/wboayue/lapwing/blob/main/docs/hardware/ark-fpv.md#microsd-card)).
//!
//! Each log is a FAT32 file in a run of contiguous clusters reserved when it opens, written
//! 16 KB at a time in multi-block writes ([`FatLog`]); this module only moves blocks.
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
use lapwing_drivers::card_layout::{BLOCK_BYTES, CardLayout, Location};
use lapwing_drivers::fat_log::embedded_sdmmc::{
    Block, BlockCount, BlockDevice, BlockIdx, TimeSource, Timestamp,
};
use lapwing_drivers::fat_log::{self, FatLog, FatLogConfig, STAGE_BLOCKS};
use lapwing_drivers::log_store::{self, CHUNK_BYTES, LogSource, LogStore, MediaError, Step};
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
/// slowest write measured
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
    /// The blocks each card transfer goes through: word-aligned, as the IDMA needs.
    data: [DataBlock; STAGE_BLOCKS],
    /// The log's bytes on their way to the card ([`FatLog`]'s).
    stage: [Block; STAGE_BLOCKS],
    /// The card's registers, read while it starts.
    cmd: CmdBlock,
    /// The bytes on their way from the ring to the stage ([`LogStore`]'s).
    chunk: [u8; CHUNK_BYTES],
    /// Each log's first frame, encoded once.
    header: [u8; MAX_LOG_FRAME_LEN],
}

impl Storage {
    pub const fn new() -> Self {
        Self {
            ring: LogRing::new(),
            data: [const { DataBlock::new() }; STAGE_BLOCKS],
            stage: [const {
                Block {
                    contents: [0; BLOCK_BYTES],
                }
            }; STAGE_BLOCKS],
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
            stage: &mut self.stage,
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
    data: &'static mut [DataBlock; STAGE_BLOCKS],
    stage: &'static mut [Block; STAGE_BLOCKS],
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
            stage,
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
            cmd,
            layout: CardLayout::detect(&[0; BLOCK_BYTES], 0),
        };
        let mut card = FatLog::new(blocks, NoClock, stage, FatLogConfig::default());
        let mut source = Source(ring);
        let mut store = LogStore::new(header, chunk);
        loop {
            let armed = ARMED.load(Ordering::Relaxed);
            let step = store.poll(armed, &mut card, &mut source, now_ms);
            publish(&store, &source.0);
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
        longest_create_ms: log.longest_create_ms,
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

/// The ring as the store's source.
struct Source(LogConsumer<'static>);

impl LogSource for Source {
    fn read(&mut self, out: &mut [u8]) -> usize {
        self.0.read(out)
    }

    fn set_open(&mut self, open: bool) {
        if open {
            self.0.open();
        } else {
            self.0.close();
        }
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

/// The card's blocks, as [`FatLog`] and the FAT library read and write them: through
/// [`CardLayout`], up to [`STAGE_BLOCKS`] in one multi-block transfer through the IDMA's
/// buffers.
struct Blocks<'d> {
    card: RefCell<CardIo<'d>>,
    /// The card's registers, read while it starts.
    cmd: &'d mut CmdBlock,
    layout: CardLayout,
}

/// The card's driver and the buffers its transfers go through.
struct CardIo<'d> {
    device: StorageDevice<'d, 'static, Card>,
    data: &'d mut [DataBlock; STAGE_BLOCKS],
}

/// Why a block transfer failed.
#[derive(Debug)]
enum CardError {
    /// The card's driver failed.
    Sd(sdmmc::Error),
    /// A write to the made-up MBR of a card without one.
    MbrWrite,
    /// The card was already in use: a call from within another, which neither caller makes.
    Busy,
}

impl core::fmt::Display for CardError {
    /// Empty: nothing on the board formats errors (flash size).
    fn fmt(&self, _: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        Ok(())
    }
}

impl core::error::Error for CardError {}

impl fat_log::Card for Blocks<'_> {
    /// Starts the card at the first of [`BUS_CLOCKS`] that works and reads its layout from
    /// block 0.
    fn start(&mut self) -> Result<(), MediaError> {
        let card = self.card.get_mut();
        let mut started = Err(MediaError::NoCard);
        for clock in BUS_CLOCKS {
            // Blocking: see the module.
            started =
                embassy_futures::block_on(card.device.reacquire(self.cmd, clock)).map_err(sd_error);
            // Started, or no card to start; a card that answered wrong gets the slower clock.
            if started != Err(MediaError::Io) {
                break;
            }
        }
        started?;
        let first = &mut card.data[0];
        // Blocking: see the module.
        embassy_futures::block_on(card.device.read_block(0, first)).map_err(sd_error)?;
        let card_blocks =
            u32::try_from(card.device.card().size() / BLOCK_BYTES as u64).unwrap_or(u32::MAX);
        self.layout = CardLayout::detect(&card.data[0], card_blocks);
        Ok(())
    }

    fn media_error(error: &CardError) -> MediaError {
        match error {
            CardError::Sd(error) => sd_error(*error),
            CardError::MbrWrite | CardError::Busy => MediaError::Io,
        }
    }
}

impl BlockDevice for Blocks<'_> {
    type Error = CardError;

    fn read(&self, mut blocks: &mut [Block], start: BlockIdx) -> Result<(), CardError> {
        let mut card = self.card.try_borrow_mut().map_err(|_| CardError::Busy)?;
        let mut at = start.0;
        if self.layout.locate(at) == Location::Mbr
            && let Some((mbr, rest)) = core::mem::take(&mut blocks).split_first_mut()
        {
            self.layout.write_mbr(&mut mbr.contents);
            (blocks, at) = (rest, at + 1);
        }
        // Past the made-up MBR, every block maps to the card's in order.
        let Location::Card(first) = self.layout.locate(at) else {
            return Ok(());
        };
        let CardIo { device, data } = &mut *card;
        for (index, part) in (first..)
            .step_by(STAGE_BLOCKS)
            .zip(blocks.chunks_mut(STAGE_BLOCKS))
        {
            let data = &mut data[..part.len()];
            // Blocking: see the module.
            let read = match data {
                [one] => embassy_futures::block_on(device.read_block(index, one)),
                _ => embassy_futures::block_on(device.read_blocks(index, data)),
            };
            read.map_err(CardError::Sd)?;
            for (block, data) in part.iter_mut().zip(data.iter()) {
                block.contents.copy_from_slice(&data[..]);
            }
        }
        Ok(())
    }

    fn write(&self, blocks: &[Block], start: BlockIdx) -> Result<(), CardError> {
        let mut card = self.card.try_borrow_mut().map_err(|_| CardError::Busy)?;
        let Location::Card(first) = self.layout.locate(start.0) else {
            return Err(CardError::MbrWrite);
        };
        let CardIo { device, data } = &mut *card;
        for (index, part) in (first..)
            .step_by(STAGE_BLOCKS)
            .zip(blocks.chunks(STAGE_BLOCKS))
        {
            let data = &mut data[..part.len()];
            for (data, block) in data.iter_mut().zip(part) {
                data.copy_from_slice(&block.contents);
            }
            // Blocking: see the module. One block goes single (CMD24): a multi-block write
            // (CMD25) adds a stop command and a busy wait for nothing.
            let written = match data {
                [one] => embassy_futures::block_on(device.write_block(index, one)),
                _ => embassy_futures::block_on(device.write_blocks(index, data)),
            };
            written.map_err(CardError::Sd)?;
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
