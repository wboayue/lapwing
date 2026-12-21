use assert2::check;
use std::boxed::Box;
use std::cell::{Cell, RefCell};
use std::collections::BTreeMap;
use std::rc::Rc;
use std::vec;
use std::vec::Vec;

use embedded_sdmmc::{BlockCount, Timestamp};

use super::*;
use crate::card_layout::{CardLayout, Location};

/// Clusters in the test volume: past the 65,525 that make a volume FAT32, one block each.
const CLUSTERS: u32 = 70_000;
const RESERVED: u32 = 32;
/// A small run for each log, so a test card holds several: 1 MiB, at least 64 KiB.
const CONFIG: FatLogConfig = FatLogConfig {
    extent_bytes: 1024 * 1024,
    min_extent_bytes: 64 * 1024,
};
/// [`CONFIG`]'s run in the test volume's one-block clusters.
const RUN_CLUSTERS: u32 = 2048;
/// The root directory holds cluster 2 and `/LOGS` cluster 3, so the first log's run starts here.
const FIRST_RUN: u32 = 4;

/// The most writes one test card takes: far past any test's (a power-cut row's log is about
/// 200), so only a broken writer reaches it.
const MAX_WRITES: usize = 100_000;

type Blocks = Rc<RefCell<BTreeMap<u32, [u8; BLOCK_BYTES]>>>;

/// A card in RAM, its blocks shared so a test can mount it again; unwritten blocks read zero.
#[derive(Clone)]
struct RamCard {
    blocks: Blocks,
    card_blocks: u32,
    layout: CardLayout,
    /// What starting the card says.
    start: Result<(), MediaError>,
    /// Blocks it writes before its power is cut: a write past them fails, keeping the blocks
    /// before.
    budget: Rc<Cell<Option<usize>>>,
    /// Every read and write fails, as from a card pulled out.
    gone: Rc<Cell<bool>>,
    /// Transfers (reads and writes) left before the card is pulled out.
    pull_after: Rc<Cell<Option<usize>>>,
    /// Each write: its first block and how many.
    writes: Rc<RefCell<Vec<(u32, usize)>>>,
    /// Each read of more than one block: its first block and how many.
    multi_reads: Rc<RefCell<Vec<(u32, usize)>>>,
    /// Every read: its first block and how many.
    reads: Rc<RefCell<Vec<(u32, usize)>>>,
}

#[derive(Debug)]
enum RamError {
    Gone,
    Cut,
    Mbr,
}

impl core::fmt::Display for RamError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "{self:?}")
    }
}

impl core::error::Error for RamError {}

impl RamCard {
    fn new(blocks: Blocks, card_blocks: u32) -> Self {
        Self {
            blocks,
            card_blocks,
            layout: CardLayout::detect(&[0; BLOCK_BYTES], card_blocks),
            start: Ok(()),
            budget: Rc::default(),
            gone: Rc::default(),
            pull_after: Rc::default(),
            writes: Rc::default(),
            multi_reads: Rc::default(),
            reads: Rc::default(),
        }
    }

    fn block(&self, index: u32) -> [u8; BLOCK_BYTES] {
        self.blocks
            .borrow()
            .get(&index)
            .copied()
            .unwrap_or([0; BLOCK_BYTES])
    }

    /// Whether the card is out: pulled, or its transfers before the pull used up.
    fn out(&self) -> bool {
        if let Some(left) = self.pull_after.get() {
            self.gone.set(self.gone.get() || left == 0);
            self.pull_after.set(Some(left.saturating_sub(1)));
        }
        self.gone.get()
    }
}

impl BlockDevice for RamCard {
    type Error = RamError;

    fn read(&self, blocks: &mut [Block], start: BlockIdx) -> Result<(), RamError> {
        if self.out() {
            return Err(RamError::Gone);
        }
        if blocks.len() > 1 {
            self.multi_reads.borrow_mut().push((start.0, blocks.len()));
        }
        self.reads.borrow_mut().push((start.0, blocks.len()));
        for (index, block) in (start.0..).zip(blocks) {
            match self.layout.locate(index) {
                Location::Mbr => self.layout.write_mbr(&mut block.contents),
                Location::Card(index) => block.contents = self.block(index),
            }
        }
        Ok(())
    }

    fn write(&self, blocks: &[Block], start: BlockIdx) -> Result<(), RamError> {
        if self.out() {
            return Err(RamError::Gone);
        }
        // Bounded, so a broken writer fails fast instead of filling the host's memory.
        assert!(self.writes.borrow().len() < MAX_WRITES, "runaway writes");
        self.writes.borrow_mut().push((start.0, blocks.len()));
        for (index, block) in (start.0..).zip(blocks) {
            assert!(
                index < self.layout.num_blocks(),
                "a write past the card: {index}"
            );
            if let Some(left) = self.budget.get() {
                if left == 0 {
                    return Err(RamError::Cut);
                }
                self.budget.set(Some(left - 1));
            }
            let Location::Card(index) = self.layout.locate(index) else {
                return Err(RamError::Mbr);
            };
            self.blocks.borrow_mut().insert(index, block.contents);
        }
        Ok(())
    }

    fn num_blocks(&self) -> Result<BlockCount, RamError> {
        if self.gone.get() {
            return Err(RamError::Gone);
        }
        Ok(BlockCount(self.layout.num_blocks()))
    }
}

impl Card for RamCard {
    fn start(&mut self) -> Result<(), MediaError> {
        self.start?;
        self.layout = CardLayout::detect(&self.block(0), self.card_blocks);
        Ok(())
    }

    fn media_error(error: &RamError) -> MediaError {
        match error {
            RamError::Gone => MediaError::NoCard,
            RamError::Cut | RamError::Mbr => MediaError::Io,
        }
    }
}

struct Clock;

impl TimeSource for Clock {
    fn get_timestamp(&self) -> Timestamp {
        Timestamp::from_calendar(2026, 12, 20, 0, 0, 0).expect("a date")
    }
}

/// How a test card is formatted.
#[derive(Clone, Copy)]
struct Format {
    /// Where the volume starts: 0 for a card with no partition table, else an MBR names it.
    volume_start: u32,
    clusters: u32,
    blocks_per_cluster: u8,
    /// Clusters from `used_from` on marked used, by no file.
    used: u32,
    used_from: u32,
    bytes_per_block: u16,
    /// The fixed root directory's entries: FAT16's, 0 on FAT32.
    root_entries: u16,
}

const FORMAT: Format = Format {
    volume_start: 0,
    clusters: CLUSTERS,
    blocks_per_cluster: 1,
    used: 0,
    used_from: 3,
    bytes_per_block: 512,
    root_entries: 0,
};

fn put(blocks: &Blocks, index: u32, at: usize, bytes: &[u8]) {
    let mut map = blocks.borrow_mut();
    let block = map.entry(index).or_insert([0; BLOCK_BYTES]);
    block[at..at + bytes.len()].copy_from_slice(bytes);
}

fn fat_blocks(format: Format) -> u32 {
    (format.clusters + FIRST_CLUSTER).div_ceil(ENTRIES_PER_BLOCK)
}

/// A card formatted FAT32 as `format` says: two FATs, the root directory in cluster 2.
fn card(format: Format) -> RamCard {
    let blocks = Blocks::default();
    let start = format.volume_start;
    let fat_blocks = fat_blocks(format);
    let root_blocks = u32::from(format.root_entries) * 32 / BLOCK_BYTES as u32;
    let data_blocks = format.clusters * u32::from(format.blocks_per_cluster);
    let total = RESERVED + 2 * fat_blocks + root_blocks + data_blocks;
    put(&blocks, start, 0, &[0xEB, 0x58, 0x90]);
    put(&blocks, start, 11, &format.bytes_per_block.to_le_bytes());
    put(&blocks, start, 13, &[format.blocks_per_cluster]);
    put(&blocks, start, 14, &(RESERVED as u16).to_le_bytes());
    put(&blocks, start, 16, &[2]);
    put(&blocks, start, 17, &format.root_entries.to_le_bytes());
    put(&blocks, start, 21, &[0xF8]);
    put(&blocks, start, 32, &total.to_le_bytes());
    put(&blocks, start, 36, &fat_blocks.to_le_bytes());
    put(&blocks, start, 44, &2u32.to_le_bytes());
    put(&blocks, start, 48, &1u16.to_le_bytes());
    put(&blocks, start, 66, &[0x29]);
    put(&blocks, start, 82, b"FAT32   ");
    put(&blocks, start, 510, &[0x55, 0xAA]);
    put(&blocks, start + 1, 0, &0x4161_5252u32.to_le_bytes());
    put(&blocks, start + 1, 484, &0x6141_7272u32.to_le_bytes());
    put(&blocks, start + 1, 488, &1234u32.to_le_bytes());
    put(&blocks, start + 1, 510, &[0x55, 0xAA]);
    for copy in 0..2 {
        let fat = start + RESERVED + copy * fat_blocks;
        put(&blocks, fat, 0, &0x0FFF_FFF8u32.to_le_bytes());
        put(&blocks, fat, 4, &0x0FFF_FFFFu32.to_le_bytes());
        put(&blocks, fat, 8, &END_OF_CHAIN.to_le_bytes());
        for cluster in format.used_from..format.used_from + format.used {
            let (block, at) = (cluster / ENTRIES_PER_BLOCK, cluster % ENTRIES_PER_BLOCK);
            put(
                &blocks,
                fat + block,
                at as usize * 4,
                &END_OF_CHAIN.to_le_bytes(),
            );
        }
    }
    if start > 0 {
        put(&blocks, 0, 446 + 4, &[0x0C]);
        put(&blocks, 0, 446 + 8, &start.to_le_bytes());
        put(&blocks, 0, 446 + 12, &total.to_le_bytes());
        put(&blocks, 0, 510, &[0x55, 0xAA]);
    }
    RamCard::new(blocks, start.saturating_add(total))
}

fn stage() -> Box<[Block; STAGE_BLOCKS]> {
    Box::new(core::array::from_fn(|_| Block::new()))
}

fn media<'a>(card: &RamCard, stage: &'a mut [Block; STAGE_BLOCKS]) -> FatLog<'a, RamCard, Clock> {
    FatLog::new(card.clone(), Clock, stage, CONFIG)
}

/// `count` bytes, none zero: no run of zeros to hide a lost block.
fn stream(count: usize) -> Vec<u8> {
    (0..count).map(|index| (index % 251) as u8 + 1).collect()
}

/// Mounts `card` afresh, as a computer would, and reads `/LOGS/<name>`; `None` if it isn't
/// there.
fn read_back(card: &RamCard, name: &str) -> Option<Bytes> {
    let mut card = card.clone();
    card.budget.set(None);
    card.start().expect("starts");
    let volumes: VolumeManager<_, _, 4, 4, 1> = VolumeManager::new_with_limits(card, Clock, 0);
    let volume = volumes.open_raw_volume(VolumeIdx(0)).expect("mounts");
    let root = volumes.open_root_dir(volume).expect("root");
    let logs = volumes.open_dir(root, LOG_DIR).expect("/LOGS");
    let file = volumes.open_file_in_dir(logs, name, Mode::ReadOnly).ok()?;
    let length = volumes.file_length(file).expect("length") as usize;
    let mut bytes = vec![0; length];
    let mut read = 0;
    while read < length {
        let count = volumes.read(file, &mut bytes[read..]).expect("reads");
        assert!(count > 0, "a read stalled at {read} of {length} bytes");
        read += count;
    }
    Some(Bytes(bytes))
}

/// A file's bytes, compared whole but shown as their length and a checksum: `check!` diffs what
/// it shows, and a diff of two logs' bytes printed one per line takes gigabytes.
#[derive(PartialEq, Eq)]
struct Bytes(Vec<u8>);

impl Bytes {
    fn of(bytes: &[u8]) -> Self {
        Self(bytes.to_vec())
    }
}

impl core::fmt::Debug for Bytes {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        // FNV-1a.
        let sum = self.0.iter().fold(0xcbf2_9ce4_8422_2325_u64, |sum, &byte| {
            (sum ^ u64::from(byte)).wrapping_mul(0x0100_0000_01b3)
        });
        write!(f, "{} bytes, FNV-1a {sum:016x}", self.0.len())
    }
}

/// FAT entry `cluster` in FAT copy `copy`.
fn fat_entry(card: &RamCard, format: Format, copy: u32, cluster: u32) -> u32 {
    let fat = format.volume_start + RESERVED + copy * fat_blocks(format);
    let block = card.block(fat + cluster / ENTRIES_PER_BLOCK);
    le32(&block, (cluster % ENTRIES_PER_BLOCK) as usize * 4)
}

/// The log header's length in [`write_log`]: a `LogHeader` frame's, about.
const HEADER_BYTES: usize = 41;

/// Writes one log as `LogStore` does: a header, 4 KB chunks, a sync after every fourth, a close.
fn write_log(media: &mut impl LogMedia, number: u32, data: &[u8]) -> Result<(), MediaError> {
    media.create(number)?;
    // A header first, so the chunks after it cross the stage's ends.
    let (header, chunks) = data.split_at(data.len().min(HEADER_BYTES));
    media.append(header)?;
    for (index, chunk) in chunks.chunks(4096).enumerate() {
        media.append(chunk)?;
        if index % 4 == 3 {
            media.sync()?;
        }
    }
    media.close()
}

#[test]
fn a_log_reads_back_whole_from_a_card_with_or_without_a_partition_table() {
    for (volume_start, blocks_per_cluster) in [(0, 1), (2048, 1), (0, 8), (2048, 64)] {
        let format = Format {
            volume_start,
            blocks_per_cluster,
            ..FORMAT
        };
        let card = card(format);
        let mut stage = stage();
        let mut media = media(&card, &mut stage);
        check!(
            media.probe() == Ok(None),
            "{volume_start}, {blocks_per_cluster}"
        );
        // A header, then chunks: no sync lands on a block boundary.
        let data = stream(41 + 50 * 4096 + 300);
        write_log(&mut media, 1, &data).expect("logs");
        check!(
            read_back(&card, "L0000001.LOG") == Some(Bytes(data)),
            "{volume_start}, {blocks_per_cluster}"
        );
    }
}

#[test]
fn the_log_goes_to_the_card_in_whole_stages() {
    let card = card(FORMAT);
    let mut stage = stage();
    let mut media = media(&card, &mut stage);
    media.probe().expect("probes");
    media.create(1).expect("creates");
    card.writes.borrow_mut().clear();
    for chunk in stream(3 * STAGE_BYTES).chunks(4096) {
        media.append(chunk).expect("appends");
    }
    // A card with no partition table: the made-up MBR shifts the volume to block 1.
    let first = 1 + RESERVED + 2 * fat_blocks(FORMAT) + FIRST_RUN - 2;
    let stages = STAGE_BLOCKS as u32;
    let expected = [first, first + stages, first + 2 * stages].map(|at| (at, STAGE_BLOCKS));
    check!(card.writes.borrow()[..] == expected[..]);
}

#[test]
fn a_sync_writes_the_part_block_and_the_next_rewrites_it_whole() {
    let rows = [
        // (name, bytes appended before each sync)
        (
            "parts of blocks",
            [BLOCK_BYTES + 10, 2 * BLOCK_BYTES + 90, 7],
        ),
        (
            "whole blocks",
            [2 * BLOCK_BYTES, BLOCK_BYTES, 3 * BLOCK_BYTES],
        ),
        ("within a block", [10, 20, 30]),
    ];
    for (name, appends) in rows {
        let card = card(FORMAT);
        let mut stage = stage();
        let mut media = media(&card, &mut stage);
        media.probe().expect("probes");
        media.create(1).expect("creates");
        let data = stream(appends.iter().sum());
        let mut synced = 0;
        for count in appends {
            media
                .append(&data[synced..synced + count])
                .expect("appends");
            media.sync().expect("syncs");
            synced += count;
            let read = read_back(&card, "L0000001.LOG");
            check!(
                read == Some(Bytes::of(&data[..synced])),
                "{name}: {synced} bytes"
            );
        }
        media.close().expect("closes");
        check!(
            read_back(&card, "L0000001.LOG") == Some(Bytes(data)),
            "{name}"
        );
    }
}

#[test]
fn a_closed_log_holds_only_the_clusters_it_uses() {
    let card = card(FORMAT);
    let mut stage = stage();
    let mut media = media(&card, &mut stage);
    media.probe().expect("probes");
    let data = stream(10 * BLOCK_BYTES + 7);
    write_log(&mut media, 1, &data).expect("logs");
    let used = 11;
    let last = FIRST_RUN + used - 1;
    for copy in 0..2 {
        for cluster in FIRST_RUN..last {
            check!(fat_entry(&card, FORMAT, copy, cluster) == cluster + 1);
        }
        check!(fat_entry(&card, FORMAT, copy, last) == END_OF_CHAIN);
        check!(fat_entry(&card, FORMAT, copy, last + 1) == 0, "freed");
        check!(
            fat_entry(&card, FORMAT, copy, FIRST_RUN + RUN_CLUSTERS - 1) == 0,
            "freed"
        );
    }
    // The next log's run starts right after.
    check!(media.probe() == Ok(Some(1)));
    write_log(&mut media, 2, &stream(100)).expect("logs");
    check!(fat_entry(&card, FORMAT, 0, last + 1) == END_OF_CHAIN);
    check!(read_back(&card, "L0000001.LOG") == Some(Bytes(data)));
    check!(read_back(&card, "L0000002.LOG") == Some(Bytes(stream(100))));
}

#[test]
fn an_empty_log_holds_no_cluster() {
    let card = card(FORMAT);
    let mut stage = stage();
    let mut media = media(&card, &mut stage);
    media.probe().expect("probes");
    media.create(1).expect("creates");
    media.close().expect("closes");
    check!(read_back(&card, "L0000001.LOG") == Some(Bytes(vec![])));
    for copy in 0..2 {
        check!(fat_entry(&card, FORMAT, copy, FIRST_RUN) == 0);
        check!(fat_entry(&card, FORMAT, copy, FIRST_RUN + RUN_CLUSTERS - 1) == 0);
    }
}

#[test]
fn a_reserved_run_is_marked_in_every_fat_and_the_free_count_forgotten() {
    let card = card(FORMAT);
    let mut stage = stage();
    let mut media = media(&card, &mut stage);
    media.probe().expect("probes");
    media.create(1).expect("creates");
    let last = FIRST_RUN + RUN_CLUSTERS - 1;
    for copy in 0..2 {
        check!(fat_entry(&card, FORMAT, copy, FIRST_RUN) == FIRST_RUN + 1);
        check!(fat_entry(&card, FORMAT, copy, last - 1) == last);
        check!(fat_entry(&card, FORMAT, copy, last) == END_OF_CHAIN);
        check!(
            fat_entry(&card, FORMAT, copy, last + 1) == 0,
            "past the run"
        );
    }
    check!(le32(&card.block(1), FS_INFO_FREE_COUNT) == FREE_COUNT_UNKNOWN);
}

/// A power cut at each block a log writes: the card mounts, the file reads as the log up to a
/// sync (or isn't there yet), and the next log writes and reads back.
#[test]
fn a_power_cut_anywhere_leaves_the_log_as_its_last_sync() {
    let data = stream(41 + 20 * 4096);
    let blocks_written = {
        let card = card(FORMAT);
        let mut stage = stage();
        let mut media = media(&card, &mut stage);
        media.probe().expect("probes");
        card.writes.borrow_mut().clear();
        write_log(&mut media, 1, &data).expect("logs");
        card.writes
            .borrow()
            .iter()
            .map(|&(_, blocks)| blocks)
            .sum::<usize>()
    };
    // The lengths a reader may see: none, each sync's, the whole log.
    let chunks = (data.len() - HEADER_BYTES).div_ceil(4096);
    let synced: Vec<usize> = (0..chunks)
        .filter(|index| index % 4 == 3)
        .map(|index| HEADER_BYTES + (index + 1) * 4096)
        .chain([0, data.len()])
        .collect();
    for budget in 0..blocks_written {
        let card = card(FORMAT);
        let mut stage = stage();
        let mut media = media(&card, &mut stage);
        media.probe().expect("probes");
        card.budget.set(Some(budget));
        check!(write_log(&mut media, 1, &data).is_err(), "cut at {budget}");
        card.budget.set(None);
        if let Some(Bytes(read)) = read_back(&card, "L0000001.LOG") {
            check!(
                synced.contains(&read.len()),
                "cut at {budget}: {} bytes",
                read.len()
            );
            check!(
                Bytes::of(&read) == Bytes::of(&data[..read.len()]),
                "cut at {budget}"
            );
        }
        let mut stage = self::stage();
        let mut media = self::media(&card, &mut stage);
        check!(media.probe().is_ok(), "cut at {budget}");
        write_log(&mut media, 2, &data[..5000]).expect("the next log");
        check!(read_back(&card, "L0000002.LOG") == Some(Bytes::of(&data[..5000])));
    }
}

#[test]
fn the_default_run_holds_an_hour_and_a_half_of_the_armed_log() {
    // The ARK FPV's armed stream: a 343 B record every 4 ms tick plus the link's other frames.
    const ARMED_BYTES_PER_S: u32 = 92_000;
    let config = FatLogConfig::default();
    let run_minutes = config.extent_bytes / ARMED_BYTES_PER_S / 60;
    let min_minutes = config.min_extent_bytes / ARMED_BYTES_PER_S / 60;
    check!((90..100).contains(&run_minutes), "{run_minutes} min");
    check!(min_minutes == 3, "{min_minutes} min");
}

#[test]
fn by_default_a_card_smaller_than_a_run_logs_in_its_longest() {
    // The test card holds about 34 MB: under the 512 MiB run, over the 16 MiB minimum.
    let card = card(FORMAT);
    let mut stage = stage();
    let mut media = FatLog::new(card.clone(), Clock, &mut stage, FatLogConfig::default());
    media.probe().expect("probes");
    media.create(1).expect("creates");
    let last = FIRST_CLUSTER + CLUSTERS - 1;
    check!(fat_entry(&card, FORMAT, 0, last) == END_OF_CHAIN);
    check!(fat_entry(&card, FORMAT, 0, last - 1) == last);
}

#[test]
fn a_log_that_outgrows_its_run_is_full() {
    let card = card(FORMAT);
    let mut stage = stage();
    let mut media = media(&card, &mut stage);
    media.probe().expect("probes");
    media.create(1).expect("creates");
    let run_bytes = CONFIG.extent_bytes as usize;
    for chunk in stream(run_bytes).chunks(4096) {
        media.append(chunk).expect("fits");
    }
    check!(media.append(&[1]) == Err(MediaError::Full));
    media.close().expect("closes");
    check!(read_back(&card, "L0000001.LOG") == Some(Bytes(stream(run_bytes))));
}

#[test]
fn a_card_with_no_free_run_long_enough_probes_full() {
    // 128 one-block clusters (the minimum) take a log; 127 don't. `/LOGS` takes the first free
    // cluster after the used ones, leaving `free` at the end.
    for (free, probed) in [(128, Ok(None)), (127, Err(MediaError::Full))] {
        let card = card(Format {
            used: CLUSTERS - 2 - free,
            ..FORMAT
        });
        let mut stage = stage();
        let mut media = media(&card, &mut stage);
        check!(media.probe() == probed, "{free} free");
    }
}

#[test]
fn a_log_takes_a_run_past_the_cluster_its_entry_grows_logs_into() {
    // `/LOGS` holds 16 entries in its one-block cluster, two of them `.` and `..`: the 15th log
    // grows it into the cluster after the 14th log's.
    let card = card(FORMAT);
    let mut stage = stage();
    let mut media = media(&card, &mut stage);
    for number in 1..=15 {
        media.probe().expect("probes");
        write_log(&mut media, number, &stream(number as usize)).expect("logs");
    }
    for number in 1..=15 {
        let name = log_store::file_name(number);
        let name = core::str::from_utf8(&name).expect("ASCII");
        check!(
            read_back(&card, name) == Some(Bytes(stream(number as usize))),
            "{name}"
        );
    }
}

#[test]
fn the_run_is_the_first_long_enough_else_the_longest() {
    let rows = [
        // (name, clusters wanted, each cluster free or not, the run found)
        (
            "first long enough",
            3,
            "x...x...",
            Some(Run {
                first: 1,
                clusters: 3,
            }),
        ),
        (
            "longest",
            5,
            "x..x...x",
            Some(Run {
                first: 4,
                clusters: 3,
            }),
        ),
        (
            "the first of equals",
            5,
            "..x..",
            Some(Run {
                first: 0,
                clusters: 2,
            }),
        ),
        (
            "one",
            1,
            "x.",
            Some(Run {
                first: 1,
                clusters: 1,
            }),
        ),
        ("none free", 2, "xxx", None),
    ];
    for (name, want, clusters, found) in rows {
        let mut finder = RunFinder::new(want);
        let mut stopped = None;
        for (cluster, state) in (0..).zip(clusters.chars()) {
            if finder.push(cluster, state == '.') {
                stopped = Some(cluster);
                break;
            }
        }
        check!(finder.found() == found, "{name}");
        let long_enough = found.filter(|run| run.clusters >= want);
        check!(
            stopped == long_enough.map(|run| run.first + run.clusters - 1),
            "{name}"
        );
    }
}

#[test]
fn set_chain_links_the_run_ends_it_and_frees_the_rest() {
    let run = Run {
        first: 130,
        clusters: 5,
    };
    let rows = [
        ("whole run", 5, [131, 132, 133, 134, END_OF_CHAIN]),
        ("trimmed", 2, [131, END_OF_CHAIN, 0, 0, 0]),
        ("one cluster", 1, [END_OF_CHAIN, 0, 0, 0, 0]),
        ("none", 0, [0, 0, 0, 0, 0]),
    ];
    for (name, chain, expected) in rows {
        // Two FAT blocks from entry 128: the run is entries 2–6 of the first.
        let mut fat = [Block::new(), Block::new()];
        fat[0].contents.fill(0xA5);
        set_chain(&mut fat, 128, run, chain);
        let entries: Vec<u32> = entries(&fat).collect();
        let cluster_bits: Vec<u32> = entries[2..7]
            .iter()
            .map(|entry| entry & ENTRY_MASK)
            .collect();
        check!(cluster_bits == expected, "{name}");
        check!(
            entries[2..7].iter().all(|entry| entry >> 28 == 0xA),
            "{name}: top bits kept"
        );
        check!(entries[1] == 0xA5A5_A5A5, "{name}: before the run kept");
        check!(entries[7] == 0xA5A5_A5A5, "{name}: after the run kept");
        check!(entries[128..].iter().all(|&entry| entry == 0), "{name}");
    }
}

#[test]
fn a_card_that_isnt_fat32_on_512_byte_blocks_is_an_error() {
    let rows = [
        // Too few clusters for FAT32.
        (
            "FAT16",
            Format {
                clusters: 5000,
                root_entries: 512,
                ..FORMAT
            },
        ),
        (
            "too few clusters for FAT32",
            Format {
                clusters: FAT32_MIN_CLUSTERS - 1,
                ..FORMAT
            },
        ),
        (
            "1024-byte blocks",
            Format {
                bytes_per_block: 1024,
                ..FORMAT
            },
        ),
        (
            "past 32-bit block numbers",
            Format {
                volume_start: u32::MAX - 2000,
                ..FORMAT
            },
        ),
    ];
    for (name, format) in rows {
        let card = card(format);
        let mut stage = stage();
        let mut media = media(&card, &mut stage);
        check!(media.probe() == Err(MediaError::Io), "{name}");
    }
    let blank = RamCard::new(Blocks::default(), 100_000);
    let mut stage = stage();
    check!(
        media(&blank, &mut stage).probe() == Err(MediaError::Io),
        "blank"
    );
}

/// Volumes at the edges of what a FAT32 boot sector may say mount.
#[test]
fn a_boot_sector_at_its_limits_mounts() {
    // 70,014 clusters and the two reserved entries fill 547 FAT blocks exactly.
    let exactly_full = 547 * ENTRIES_PER_BLOCK - FIRST_CLUSTER;
    let rows = [
        ("the fewest clusters FAT32 has", FAT32_MIN_CLUSTERS, 2),
        ("a FAT exactly full", exactly_full, 2),
        ("the root in the last cluster", CLUSTERS, CLUSTERS + 1),
    ];
    for (name, clusters, root) in rows {
        let card = card(Format { clusters, ..FORMAT });
        put(&card.blocks, 0, 44, &root.to_le_bytes());
        let mut stage = stage();
        check!(media(&card, &mut stage).probe() == Ok(None), "{name}");
    }
}

/// A boot sector each row corrupts one way: the probe reads it as an error, before the FAT
/// library divides by its blocks per cluster, and nothing is written past the card (the RAM
/// card panics on that).
#[test]
fn a_corrupt_boot_sector_is_an_error_not_a_panic() {
    let fat_blocks = fat_blocks(FORMAT);
    let total = RESERVED + 2 * fat_blocks + CLUSTERS;
    let rows: [(&str, usize, &[u8]); 21] = [
        ("1024-byte blocks", 11, &[0x00, 0x04]),
        ("0 blocks per cluster", 13, &[0]),
        ("3 blocks per cluster", 13, &[3]),
        ("a FAT16 root directory", 17, &[0x00, 0x02]),
        ("a FAT16 block count", 19, &[0x00, 0x10]),
        ("a FAT16 FAT size", 22, &[0x10, 0x00]),
        ("0 FATs", 16, &[0]),
        ("255 FATs", 16, &[255]),
        ("FSInfo at block 0", 48, &[0, 0]),
        (
            "FSInfo past the reserved blocks",
            48,
            &(RESERVED as u16).to_le_bytes(),
        ),
        ("0 reserved blocks", 14, &[0, 0]),
        ("0 blocks", 32, &[0, 0, 0, 0]),
        ("one block past the card", 32, &(total + 1).to_le_bytes()),
        ("past 32-bit block numbers", 32, &u32::MAX.to_le_bytes()),
        ("a FAT of 0 blocks", 36, &[0, 0, 0, 0]),
        ("a FAT a block short", 36, &(fat_blocks - 1).to_le_bytes()),
        ("a FAT past the card", 36, &(total / 2).to_le_bytes()),
        (
            "a FAT past 32-bit block numbers",
            36,
            &u32::MAX.to_le_bytes(),
        ),
        ("the root in cluster 0", 44, &[0, 0, 0, 0]),
        ("the root in cluster 1", 44, &[1, 0, 0, 0]),
        (
            "the root past the last cluster",
            44,
            &(CLUSTERS + 2).to_le_bytes(),
        ),
    ];
    for (name, at, bytes) in rows {
        let card = card(FORMAT);
        put(&card.blocks, 0, at, bytes);
        let mut stage = stage();
        let mut media = media(&card, &mut stage);
        check!(media.probe() == Err(MediaError::Io), "{name}");
    }
    // A FAT three entries short of its clusters: a volume of 70,015 clusters on 548 FAT blocks
    // that says 547 (two blocks more for clusters, 70,019 entries in 70,016).
    let card = card(Format {
        clusters: 547 * ENTRIES_PER_BLOCK - 1,
        ..FORMAT
    });
    put(&card.blocks, 0, 36, &547u32.to_le_bytes());
    let mut stage = stage();
    check!(
        media(&card, &mut stage).probe() == Err(MediaError::Io),
        "a FAT 3 entries short"
    );
}

#[test]
fn a_volume_whose_reserved_blocks_pass_32_bit_block_numbers_is_an_error() {
    // The volume ends inside 32-bit block numbers, but its FAT would start past them.
    let card = card(FORMAT);
    put(&card.blocks, 0, 32, &10u32.to_le_bytes());
    let start = u32::MAX - 20;
    check!(Geometry::parse(start, u32::MAX, &card.block(0)) == Err(MediaError::Io));
}

#[test]
fn logs_follow_one_another_without_a_probe_between() {
    for blocks_per_cluster in [1, 8, 64] {
        let format = Format {
            blocks_per_cluster,
            ..FORMAT
        };
        let card = card(format);
        let mut stage = stage();
        let mut media = media(&card, &mut stage);
        media.probe().expect("probes");
        let (first, second) = (stream(3 * 4096 + 77), stream(9 * 4096 + 5));
        for (number, data) in [(1, &first), (2, &second), (3, &first)] {
            write_log(&mut media, number, data).expect("logs");
        }
        for (name, data) in [
            ("L0000001.LOG", &first),
            ("L0000002.LOG", &second),
            ("L0000003.LOG", &first),
        ] {
            check!(
                read_back(&card, name) == Some(Bytes::of(data)),
                "{blocks_per_cluster}: {name}"
            );
        }
    }
}

/// The bytes a test's ring holds: `queued` of them, each 7.
struct Queued(usize);

impl crate::log_store::LogSource for Queued {
    fn read(&mut self, out: &mut [u8]) -> usize {
        let count = self.0.min(out.len());
        out[..count].fill(7);
        self.0 -= count;
        count
    }

    fn set_open(&mut self, _open: bool) {}
}

/// `LogStore` probes only every 2 s while disarmed, so an arming soon after a disarm creates
/// its log on the last probe's mount.
#[test]
fn a_log_store_rearmed_soon_after_a_disarm_logs_again() {
    use crate::log_store::{CHUNK_BYTES, LogState, LogStore};
    let card = card(FORMAT);
    let mut stage = stage();
    let mut media = media(&card, &mut stage);
    let mut chunk = [0; CHUNK_BYTES];
    let mut store = LogStore::new(b"header", &mut chunk);
    let mut queued = Queued(0);
    // Disarmed at 0 ms (a probe), armed 500 to 1,000 ms, disarmed, armed again from 1,500.
    for now_ms in (0..4000u32).step_by(10) {
        let armed = (500..1000).contains(&now_ms) || now_ms >= 1500;
        if armed {
            queued.0 += 900;
        }
        store.poll(armed, &mut media, &mut queued, || now_ms);
    }
    check!(store.status().state == LogState::Logging);
    check!(store.status().write_errors == 0);
    check!(store.status().file == Some(2));
}

#[test]
fn a_card_swapped_since_the_probe_is_not_written() {
    let card = card(FORMAT);
    let mut stage = stage();
    let mut media = media(&card, &mut stage);
    media.probe().expect("probes");
    write_log(&mut media, 1, b"x").expect("logs");
    // Another card, formatted with fewer clusters, in its place.
    let other = self::card(Format {
        clusters: CLUSTERS - 1000,
        ..FORMAT
    });
    let blocks = other.blocks.borrow().clone();
    *card.blocks.borrow_mut() = blocks;
    card.writes.borrow_mut().clear();
    check!(media.create(2) == Err(MediaError::Io));
    check!(card.writes.borrow().is_empty());
}

#[test]
fn a_card_that_doesnt_start_is_no_card_until_it_does() {
    let mut card = card(FORMAT);
    card.start = Err(MediaError::NoCard);
    let mut stage = stage();
    let mut media = media(&card, &mut stage);
    check!(media.probe() == Err(MediaError::NoCard));
    let (pulled, clock) = media.volumes.take().expect("rebuilt").free();
    let inserted = RamCard {
        start: Ok(()),
        ..pulled
    };
    media.volumes = Some(VolumeManager::new_with_limits(inserted, clock, 0));
    check!(media.probe() == Ok(None));
}

/// The card pulled out at each transfer of two logs: the step that needs it fails as no card,
/// and the next probe finds none.
#[test]
fn a_card_pulled_out_anywhere_is_no_card() {
    let mut transfers = None;
    for pull_after in 0..10_000 {
        let card = card(FORMAT);
        card.pull_after.set(Some(pull_after));
        let mut stage = stage();
        let mut media = media(&card, &mut stage);
        let mut logged = || {
            // Two stages, synced at the first: each kind of transfer; then an empty log.
            for (number, length) in [(1, 8 * 4096 + 100), (2, 8 * 4096 + 100), (3, 0)] {
                media.probe()?;
                write_log(&mut media, number, &stream(length))?;
            }
            Ok(())
        };
        let result: Result<(), MediaError> = logged();
        if result.is_ok() {
            transfers = Some(pull_after);
            break;
        }
        check!(
            result == Err(MediaError::NoCard),
            "pulled after {pull_after}"
        );
        check!(
            media.probe() == Err(MediaError::NoCard),
            "pulled after {pull_after}"
        );
    }
    // The loop reached a run with no pull: every transfer was tried.
    check!(transfers > Some(50), "{transfers:?}");
}

#[test]
fn steps_out_of_order_are_errors() {
    let card = card(FORMAT);
    let mut stage = stage();
    let mut media = media(&card, &mut stage);
    check!(
        media.create(1) == Err(MediaError::Io),
        "create before a probe"
    );
    check!(media.append(b"x") == Err(MediaError::Io));
    check!(media.sync() == Err(MediaError::Io));
    check!(media.close() == Err(MediaError::Io));
    media.probe().expect("probes");
    write_log(&mut media, 1, b"x").expect("logs");
    check!(media.create(1) == Err(MediaError::Io), "a name taken");
}

#[test]
fn the_highest_log_number_counts_only_log_names() {
    let names = [
        "L0000099.TXT",
        "X0000099.LOG",
        "L999.LOG",
        "L0000098.LO",
        "NOTES",
    ];
    for name in names {
        let short = ShortFileName::create_from_str(name).expect("8.3");
        check!(log_number(&short) == None, "{name}");
    }
    let short = ShortFileName::create_from_str("L0000041.LOG").expect("8.3");
    check!(log_number(&short) == Some(41));
    let card = card(FORMAT);
    let mut stage = stage();
    let mut media = media(&card, &mut stage);
    media.probe().expect("probes");
    write_log(&mut media, 41, b"x").expect("logs");
    media.probe().expect("probes");
    write_log(&mut media, 7, b"x").expect("logs");
    check!(media.probe() == Ok(Some(41)));
}

#[test]
fn library_errors_map_to_the_log_states() {
    use embedded_sdmmc::Error;
    let rows: [(&str, Error<RamError>, MediaError); 5] = [
        (
            "card gone",
            Error::DeviceError(RamError::Gone),
            MediaError::NoCard,
        ),
        (
            "card failed",
            Error::DeviceError(RamError::Cut),
            MediaError::Io,
        ),
        ("disk full", Error::DiskFull, MediaError::Full),
        ("no space", Error::NotEnoughSpace, MediaError::Full),
        ("other", Error::FormatError("bad"), MediaError::Io),
    ];
    for (name, error, expected) in rows {
        check!(media_error::<RamCard>(error) == expected, "{name}");
    }
}

/// An 8 MiB run: 16,384 one-block clusters, whose FAT entries span 129 FAT blocks, five stages.
const LONG_RUN: FatLogConfig = FatLogConfig {
    extent_bytes: 8 * 1024 * 1024,
    min_extent_bytes: 64 * 1024,
};

#[test]
fn a_run_is_chained_and_trimmed_a_stage_of_fat_blocks_at_a_time() {
    // A used cluster right past the run: its entry shares the run's last FAT block, and stays.
    let run_clusters = LONG_RUN.extent_bytes / BLOCK_BYTES as u32;
    let past = FIRST_RUN + run_clusters;
    let format = Format {
        used: 1,
        used_from: past,
        ..FORMAT
    };
    let card = card(format);
    let mut stage = stage();
    let mut media = FatLog::new(card.clone(), Clock, &mut stage, LONG_RUN);
    media.probe().expect("probes");
    // Making `/LOGS` wrote the FAT too.
    card.writes.borrow_mut().clear();
    media.create(1).expect("creates");
    let fat = |copy: u32| 1 + RESERVED + copy * fat_blocks(format);
    // Blocks 0 to 128 of each FAT, in stages: 32, 32, 32, 32, 1.
    let stages =
        |copy| [0, 32, 64, 96, 128].map(|at| (fat(copy) + at, if at < 128 { 32 } else { 1 }));
    let fat_writes: Vec<(u32, usize)> = card
        .writes
        .borrow()
        .iter()
        .copied()
        .filter(|&(at, _)| (fat(0)..fat(2)).contains(&at))
        .collect();
    check!(fat_writes[..5] == stages(0));
    check!(fat_writes[5..] == stages(1));
    let last = past - 1;
    for copy in 0..2 {
        check!(fat_entry(&card, format, copy, last) == END_OF_CHAIN);
        check!(
            fat_entry(&card, format, copy, past) == END_OF_CHAIN,
            "the neighbor kept"
        );
    }
    card.writes.borrow_mut().clear();
    media.append(&stream(3 * BLOCK_BYTES)).expect("appends");
    media.close().expect("closes");
    for copy in 0..2 {
        check!(fat_entry(&card, format, copy, FIRST_RUN + 2) == END_OF_CHAIN);
        check!(fat_entry(&card, format, copy, FIRST_RUN + 3) == 0);
        check!(
            fat_entry(&card, format, copy, last) == 0,
            "the run's last freed"
        );
        check!(
            fat_entry(&card, format, copy, past) == END_OF_CHAIN,
            "the neighbor kept"
        );
    }
}

#[test]
fn a_probe_reads_the_fat_a_stage_at_a_time_to_its_end() {
    // No run long enough: the probe reads the whole FAT, 547 blocks, the last stage 3 of them.
    let format = Format {
        used: CLUSTERS - 2 - 100,
        ..FORMAT
    };
    let card = card(format);
    let mut stage = stage();
    let mut media = media(&card, &mut stage);
    check!(media.probe() == Err(MediaError::Full));
    let fat = 1 + RESERVED;
    let expected: Vec<(u32, usize)> = (0..fat_blocks(format))
        .step_by(STAGE_BLOCKS)
        .map(|at| {
            (
                fat + at,
                (fat_blocks(format) - at).min(STAGE_BLOCKS as u32) as usize,
            )
        })
        .collect();
    check!(fat_blocks(format) == 547);
    check!(*card.multi_reads.borrow() == expected);
}

/// FAT blocks (either copy) `card` has read since its reads were last cleared.
fn fat_blocks_read(card: &RamCard, format: Format) -> u32 {
    let fat = format.volume_start + RESERVED;
    let fats = fat..fat + 2 * fat_blocks(format);
    card.reads
        .borrow()
        .iter()
        .flat_map(|&(start, count)| start..start + count as u32)
        .filter(|block| fats.contains(block))
        .count() as u32
}

/// The FAT blocks holding the entries of [`RUN_CLUSTERS`] from `first`.
fn run_fat_blocks(first: u32) -> u32 {
    (first + RUN_CLUSTERS).div_ceil(ENTRIES_PER_BLOCK) - first / ENTRIES_PER_BLOCK
}

/// A create after a probe takes the probe's run: it reads that run's FAT blocks (once to check
/// them free, once per copy to chain them), however much of the card lies used ahead of it.
#[test]
fn a_create_after_a_probe_reads_only_its_runs_fat_blocks() {
    // (case, clusters used ahead of the run)
    let rows = [
        ("an empty card", 0),
        ("a card 90% full ahead of the run", 63_000),
    ];
    for (name, used) in rows {
        let format = Format {
            used,
            used_from: FIRST_RUN,
            ..FORMAT
        };
        let card = card(format);
        let mut stage = stage();
        let mut media = media(&card, &mut stage);
        media.probe().expect("probes");
        card.reads.borrow_mut().clear();
        media.create(1).expect("creates");
        check!(
            fat_blocks_read(&card, format) == 3 * run_fat_blocks(FIRST_RUN + used),
            "{name}"
        );
        let data = stream(5 * 4096 + 9);
        media.append(&data).expect("appends");
        media.close().expect("closes");
        check!(
            read_back(&card, "L0000001.LOG") == Some(Bytes::of(&data)),
            "{name}"
        );
    }
}

/// A run something took part of since the probe isn't used: the create scans for another, and
/// the log reads back whole.
#[test]
fn a_create_whose_run_was_taken_since_the_probe_scans_for_another() {
    // (case, clusters used ahead of the run): the run in the FAT's first block, and past it.
    let rows = [
        ("the run in the first FAT block", 0),
        ("the run past it", 1000),
    ];
    for (name, used) in rows {
        let format = Format {
            used,
            used_from: FIRST_RUN,
            ..FORMAT
        };
        let card = card(format);
        let mut stage = stage();
        let mut media = media(&card, &mut stage);
        media.probe().expect("probes");
        // A cluster 100 into the probe's run marked used, in both FATs, after the probe.
        let run = FIRST_RUN + used;
        let taken = run + 100;
        for copy in 0..2 {
            let fat = RESERVED + copy * fat_blocks(format);
            put(
                &card.blocks,
                fat + taken / ENTRIES_PER_BLOCK,
                (taken % ENTRIES_PER_BLOCK) as usize * 4,
                &END_OF_CHAIN.to_le_bytes(),
            );
        }
        let data = stream(3 * 4096 + 1);
        write_log(&mut media, 1, &data).expect("logs");
        check!(
            read_back(&card, "L0000001.LOG") == Some(Bytes::of(&data)),
            "{name}"
        );
        check!(
            fat_entry(&card, format, 0, taken) == END_OF_CHAIN,
            "{name}: the taken cluster kept"
        );
        check!(
            fat_entry(&card, format, 0, run) == 0,
            "{name}: the run before it untouched"
        );
        // The first cluster past the taken one starts the log's run.
        check!(
            fat_entry(&card, format, 0, taken + 1) == taken + 2,
            "{name}: the log in the run after it"
        );
    }
}

/// The run a create took is spent: the next create with no probe between scans for a run, past
/// the closed log's clusters.
#[test]
fn a_create_with_no_probe_since_the_last_scans_the_fat() {
    let format = FORMAT;
    let card = card(format);
    let mut stage = stage();
    let mut media = media(&card, &mut stage);
    media.probe().expect("probes");
    let data = stream(3 * 4096);
    write_log(&mut media, 1, &data).expect("logs");
    card.reads.borrow_mut().clear();
    media.create(2).expect("creates");
    let first = FIRST_RUN + 24;
    // The scan reads the FAT up to the new run's end once, then the run's blocks per copy.
    let scanned = (first + RUN_CLUSTERS)
        .div_ceil(ENTRIES_PER_BLOCK)
        .next_multiple_of(STAGE_BLOCKS as u32)
        .min(fat_blocks(format));
    check!(fat_blocks_read(&card, format) == scanned + 2 * run_fat_blocks(first));
}

/// A probe that holds an unspent run, on the same layout, checks only that run: the FAT is
/// scanned once per disarm, however full the card is, and the card still reads as not full.
#[test]
fn probes_holding_a_run_read_only_its_fat_blocks() {
    // (case, clusters used ahead of the run)
    let rows = [
        ("an empty card", 0),
        ("a card 90% full ahead of the run", 63_000),
    ];
    for (name, used) in rows {
        let format = Format {
            used,
            used_from: FIRST_RUN,
            ..FORMAT
        };
        let card = card(format);
        let mut stage = stage();
        let mut media = media(&card, &mut stage);
        media.probe().expect("probes");
        for probe in 1..=3 {
            card.reads.borrow_mut().clear();
            check!(media.probe() == Ok(None), "{name}: probe {probe}");
            check!(
                fat_blocks_read(&card, format) == run_fat_blocks(FIRST_RUN + used),
                "{name}: probe {probe}"
            );
        }
        let data = stream(2 * 4096 + 3);
        write_log(&mut media, 1, &data).expect("logs");
        check!(
            read_back(&card, "L0000001.LOG") == Some(Bytes::of(&data)),
            "{name}"
        );
    }
}

/// The FAT blocks a scan reads to find a run of [`RUN_CLUSTERS`] from `first`: whole stages up
/// to the one holding its last entry.
fn scanned_blocks(format: Format, first: u32) -> u32 {
    (first + RUN_CLUSTERS)
        .div_ceil(ENTRIES_PER_BLOCK)
        .next_multiple_of(STAGE_BLOCKS as u32)
        .min(fat_blocks(format))
}

/// A probe scans the FAT again when its held run is gone: part of it taken since the last
/// probe, spent by a create, or the card's layout changed.
#[test]
fn a_probe_without_a_free_held_run_scans_the_fat() {
    let format = FORMAT;
    let taken = FIRST_RUN + 100;

    // Part of the held run taken: the check reads its blocks up to the taken entry's stage
    // (all 17 here), then the scan finds the run past it.
    let card = card(format);
    let mut stage = stage();
    let mut media = media(&card, &mut stage);
    media.probe().expect("probes");
    for copy in 0..2 {
        let fat = RESERVED + copy * fat_blocks(format);
        put(
            &card.blocks,
            fat + taken / ENTRIES_PER_BLOCK,
            (taken % ENTRIES_PER_BLOCK) as usize * 4,
            &END_OF_CHAIN.to_le_bytes(),
        );
    }
    card.reads.borrow_mut().clear();
    check!(media.probe() == Ok(None));
    check!(
        fat_blocks_read(&card, format)
            == run_fat_blocks(FIRST_RUN) + scanned_blocks(format, taken + 1),
        "a run taken"
    );
    let data = stream(4096);
    write_log(&mut media, 1, &data).expect("logs");
    check!(
        fat_entry(&card, format, 0, taken) == END_OF_CHAIN,
        "the taken cluster kept"
    );
    check!(
        fat_entry(&card, format, 0, taken + 1) == taken + 2,
        "the log past it"
    );

    // Spent by a create: the next probe scans.
    card.reads.borrow_mut().clear();
    check!(media.probe() == Ok(Some(1)));
    let after_log = taken + 1 + 9;
    check!(
        fat_blocks_read(&card, format) == scanned_blocks(format, after_log),
        "a run spent"
    );

    // Another layout in the card's place, the held run free on it too: scanned.
    let card = self::card(format);
    let mut stage = self::stage();
    let mut media = self::media(&card, &mut stage);
    media.probe().expect("probes");
    let other = Format {
        clusters: CLUSTERS - 1000,
        ..FORMAT
    };
    let blocks = self::card(other).blocks.borrow().clone();
    *card.blocks.borrow_mut() = blocks;
    card.reads.borrow_mut().clear();
    check!(media.probe() == Ok(None));
    check!(
        // One more: the library's, making `/LOGS` on the new card.
        fat_blocks_read(&card, other) == scanned_blocks(other, FIRST_RUN) + 1,
        "another layout"
    );
}

/// A probe whose held run is taken, with no other run long enough, reads full.
#[test]
fn a_probe_whose_held_run_is_taken_on_a_full_card_reads_full() {
    // One free run, 200 clusters from FIRST_RUN; the minimum is 128 (64 KiB).
    let format = Format {
        used: CLUSTERS - 200 - 2,
        used_from: FIRST_RUN + 200,
        ..FORMAT
    };
    let card = card(format);
    let mut stage = stage();
    let mut media = media(&card, &mut stage);
    check!(media.probe() == Ok(None));
    // Its middle taken: two runs of 100 and 99 clusters, both short of the minimum.
    let taken = FIRST_RUN + 100;
    for copy in 0..2 {
        let fat = RESERVED + copy * fat_blocks(format);
        put(
            &card.blocks,
            fat + taken / ENTRIES_PER_BLOCK,
            (taken % ENTRIES_PER_BLOCK) as usize * 4,
            &END_OF_CHAIN.to_le_bytes(),
        );
    }
    check!(media.probe() == Err(MediaError::Full));
}

/// A card pulled at any transfer of a probe holding a run, its check included, reads `NoCard`.
#[test]
fn a_card_pulled_during_a_probe_holding_a_run_reads_no_card() {
    let mut completed = None;
    for pull_after in 0..100 {
        let card = card(FORMAT);
        let mut stage = stage();
        let mut media = media(&card, &mut stage);
        media.probe().expect("probes");
        card.pull_after.set(Some(pull_after));
        let probed = media.probe();
        if probed.is_ok() {
            completed = Some(pull_after);
            break;
        }
        check!(
            probed == Err(MediaError::NoCard),
            "pulled after {pull_after}"
        );
    }
    // The loop reached a probe with no pull: every transfer was tried.
    check!(completed.is_some());
}
