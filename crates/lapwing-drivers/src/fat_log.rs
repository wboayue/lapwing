//! The flight log's files on a FAT32 card, each written as one run of contiguous clusters
//! reserved before the first byte: a [`LogMedia`] for [`log_store`].
//!
//! A FAT library writes a file a block at a time, and an SD card takes single-block writes
//! slowly: on the ARK FPV's card they fell behind the 92 KB/s log for seconds at a time, dropping
//! frames ([finding](https://github.com/wboayue/lapwing/blob/main/docs/findings/ark-fpv-sd-card.md)).
//! So the FAT library (`embedded-sdmmc`) only mounts the volume and keeps the directory: it makes
//! `/LOGS`, lists it, and creates each log file empty. The log's data goes to the card in
//! multi-block writes of [`STAGE_BYTES`] into clusters this module reserves itself:
//!
//! - **Probe** (disarmed): mounts the card, then reads the FAT for the first run of free,
//!   contiguous clusters [`FatLogConfig::extent_bytes`] long, or else the longest; a run shorter
//!   than [`FatLogConfig::min_extent_bytes`] means [`MediaError::Full`].
//! - **Create:** the library makes the file's directory entry; this module then finds the run
//!   again (the entry may have taken a cluster of it to grow `/LOGS`), links its clusters into one chain in every FAT copy and points the entry at it, size 0. It marks the
//!   volume's free cluster count unknown (FSInfo), which a computer recounts.
//! - **Append:** bytes gather in the stage; each full stage is written to the file's next blocks
//!   in one multi-block write. A file that would outgrow its run fails [`MediaError::Full`].
//! - **Sync:** writes what is staged, the last block zero-padded (rewritten whole by a later
//!   sync), then the directory entry's size: the bytes appended.
//! - **Close:** syncs, then trims the chain to the clusters the file uses, freeing the rest of
//!   the run.
//!
//! A power cut leaves the file as its last sync: the directory entry's size covers only synced
//! bytes, all on the card, so a reader sees a whole log up to that sync and nothing after. The
//! chain still spans the whole run: the clusters past the size stay the file's, unread, until it
//! is deleted (which frees the whole chain) or a disk check trims it. A cut during the close's
//! trim leaves the chain ended at the file's last cluster and some clusters after it marked used
//! by no file, which a disk check frees.
//!
//! # Examples
//!
//! ```ignore
//! // On a board: `card` is the SD card's `Card`, `stage` a static in RAM its DMA reaches.
//! let mut media = FatLog::new(card, NoClock, &mut stage, FatLogConfig::default());
//! let mut store = LogStore::new(header, &mut chunk);
//! store.poll(armed, &mut media, &mut source, now_ms);
//! ```

use core::ops::ControlFlow;

pub use embedded_sdmmc;
use embedded_sdmmc::fat::Bpb;
use embedded_sdmmc::{
    Block, BlockDevice, BlockIdx, Mode, RawDirectory, RawVolume, ShortFileName, TimeSource,
    VolumeIdx, VolumeManager,
};

use crate::log_store::{self, LOG_DIR, LogMedia, MediaError};

#[cfg(test)]
mod tests;

/// Blocks the stage holds: each multi-block write of the log's data is this many.
pub const STAGE_BLOCKS: usize = 32;
/// Bytes the stage holds: 16 KB.
pub const STAGE_BYTES: usize = STAGE_BLOCKS * BLOCK_BYTES;
/// Default [`FatLogConfig::extent_bytes`]: 512 MiB, 97 minutes at the armed 92 KB/s.
pub const DEFAULT_EXTENT_BYTES: u32 = 512 * 1024 * 1024;
/// Default [`FatLogConfig::min_extent_bytes`]: 16 MiB, 3 minutes at 92 KB/s.
pub const DEFAULT_MIN_EXTENT_BYTES: u32 = 16 * 1024 * 1024;

const BLOCK_BYTES: usize = Block::LEN;
/// FAT32 entries per FAT block.
const ENTRIES_PER_BLOCK: u32 = (BLOCK_BYTES / 4) as u32;
/// The bits of a FAT32 entry that hold a cluster; the top four are reserved and kept.
const ENTRY_MASK: u32 = 0x0FFF_FFFF;
/// A FAT32 entry ending a chain.
const END_OF_CHAIN: u32 = 0x0FFF_FFFF;
/// Clusters 0 and 1 have FAT entries but no data.
const FIRST_CLUSTER: u32 = 2;

/// A directory entry's fields: the first cluster's high and low halves, the size.
const ENTRY_CLUSTER_HIGH: usize = 20;
const ENTRY_CLUSTER_LOW: usize = 26;
const ENTRY_SIZE: usize = 28;
const ENTRY_BYTES: usize = 32;

/// FSInfo's free cluster count (Microsoft's FAT specification, "FAT32 FSInfo Sector
/// Structure"); `0xFFFF_FFFF` means unknown.
const FS_INFO_FREE_COUNT: usize = 488;
const FREE_COUNT_UNKNOWN: u32 = 0xFFFF_FFFF;

/// Where the MBR's first partition entry keeps its first block.
const PARTITION_FIRST_BLOCK: usize = 446 + 8;

/// The card under the volume: the FAT library's block device, and starting it.
pub trait Card: BlockDevice {
    /// Starts the card (again), as after an insertion: [`MediaError::NoCard`] when nothing
    /// answers, [`MediaError::Io`] when it answers wrong.
    fn start(&mut self) -> Result<(), MediaError>;

    /// What a failed block transfer means to the log.
    fn media_error(error: &Self::Error) -> MediaError;
}

/// How big a log's reserved run is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FatLogConfig {
    /// The run reserved for each log, in bytes: the longest log that fits. Longer: fewer logs
    /// cut short by [`MediaError::Full`], but each probe reads further into the FAT to find it.
    pub extent_bytes: u32,
    /// The shortest run worth starting a log in, in bytes; a card with no free run this long
    /// probes [`MediaError::Full`].
    pub min_extent_bytes: u32,
}

impl Default for FatLogConfig {
    fn default() -> Self {
        Self {
            extent_bytes: DEFAULT_EXTENT_BYTES,
            min_extent_bytes: DEFAULT_MIN_EXTENT_BYTES,
        }
    }
}

/// The volume manager: two directories (the root while `/LOGS` opens, then `/LOGS`), one file,
/// one volume.
pub type Volumes<C, T> = VolumeManager<C, T, 2, 1, 1>;

/// The log's files on a FAT32 card: see the [module](self).
pub struct FatLog<'a, C: Card, T: TimeSource> {
    config: FatLogConfig,
    /// Rebuilt by each probe, so no handle or cached block outlives a card swap; `None` only
    /// while a probe rebuilds it.
    volumes: Option<Volumes<C, T>>,
    /// The log's bytes on their way to the card, and the FAT's blocks while a probe reads them.
    stage: &'a mut [Block; STAGE_BLOCKS],
    /// A directory entry's or FSInfo's block, read and written back.
    scratch: Block,
    /// From the last probe that mounted the card.
    mounted: Option<Mounted>,
    file: Option<OpenFile>,
}

/// What a probe found: `/LOGS` and the volume's layout.
#[derive(Clone, Copy, Debug)]
struct Mounted {
    logs: RawDirectory,
    volume: Geometry,
}

/// The open log: where its entry is, its run, and what is written and staged.
#[derive(Clone, Copy, Debug)]
struct OpenFile {
    entry_block: u32,
    entry_offset: usize,
    run: Run,
    first_block: u32,
    capacity_bytes: u64,
    /// Bytes appended.
    bytes: u32,
    /// The file block the stage's first block goes to.
    stage_block: u32,
    /// Bytes in the stage.
    staged: usize,
}

impl<'a, C: Card, T: TimeSource> FatLog<'a, C, T> {
    /// The log on `card`, dating files by `clock`, staging through `stage`.
    pub fn new(
        card: C,
        clock: T,
        stage: &'a mut [Block; STAGE_BLOCKS],
        config: FatLogConfig,
    ) -> Self {
        Self {
            config,
            volumes: Some(VolumeManager::new_with_limits(card, clock, 0)),
            stage,
            scratch: Block::new(),
            mounted: None,
            file: None,
        }
    }

    /// Starts the card (again) and mounts its volume: the volume manager rebuilt.
    fn mount(&mut self) -> Result<RawVolume, MediaError> {
        let (mut card, clock) = self.volumes.take().ok_or(MediaError::Io)?.free();
        let started = card.start();
        let volumes = self
            .volumes
            .insert(VolumeManager::new_with_limits(card, clock, 0));
        started?;
        volumes
            .open_raw_volume(VolumeIdx(0))
            .map_err(media_error::<C>)
    }
}

impl<C: Card, T: TimeSource> LogMedia for FatLog<'_, C, T> {
    fn probe(&mut self) -> Result<Option<u32>, MediaError> {
        // A rebuilt volume manager drops whatever was open.
        self.mounted = None;
        self.file = None;
        let volume = self.mount()?;
        let volumes = mounted_volumes(&self.volumes)?;
        let logs = open_log_dir(volumes, volume)?;
        let mut highest = None;
        volumes
            .iterate_dir(logs, |entry| {
                highest = highest.max(log_number(&entry.name));
                ControlFlow::Continue(())
            })
            .map_err(media_error::<C>)?;
        let config = self.config;
        let (stage, scratch) = (&mut *self.stage, &mut self.scratch);
        // A card with no run long enough reads full before a log starts.
        let volume = volumes.device(|card| {
            let volume = read_geometry(card, scratch)?;
            find_extent(card, &volume, stage, config)?;
            Ok::<_, MediaError>(volume)
        })?;
        self.mounted = Some(Mounted { logs, volume });
        Ok(highest)
    }

    fn create(&mut self, number: u32) -> Result<(), MediaError> {
        let Mounted { logs, volume, .. } = self.mounted.take().ok_or(MediaError::Io)?;
        let name = log_store::file_name(number);
        // ASCII: `file_name` writes only letters, digits, and a dot.
        let name = core::str::from_utf8(&name).map_err(|_| MediaError::Io)?;
        let volumes = mounted_volumes(&self.volumes)?;
        let file = volumes
            .open_file_in_dir(logs, name, Mode::ReadWriteCreate)
            .map_err(media_error::<C>)?;
        volumes.close_file(file).map_err(media_error::<C>)?;
        let entry = volumes
            .find_directory_entry(logs, name)
            .map_err(media_error::<C>)?;
        let config = self.config;
        let (stage, scratch) = (&mut *self.stage, &mut self.scratch);
        // Found again: the entry may have grown `/LOGS` into the run the probe found.
        let extent = volumes.device(|card| find_extent(card, &volume, stage, config))?;
        let file = OpenFile {
            entry_block: entry.entry_block.0,
            entry_offset: entry.entry_offset as usize,
            run: extent,
            first_block: volume.cluster_block(extent.first),
            capacity_bytes: u64::from(extent.clusters) * u64::from(volume.cluster_bytes()),
            bytes: 0,
            stage_block: 0,
            staged: 0,
        };
        volumes.device(|card| {
            // The chain first: a cut before the entry points at it leaves clusters no file
            // holds, which a disk check frees.
            write_chain(card, &volume, stage, extent, extent.clusters, extent.first)?;
            set_entry(card, scratch, &file, extent.first, 0)?;
            forget_free_count(card, scratch, &volume)
        })?;
        // Kept for the trim at close.
        self.mounted = Some(Mounted { logs, volume });
        self.file = Some(file);
        Ok(())
    }

    fn append(&mut self, bytes: &[u8]) -> Result<(), MediaError> {
        let file = self.file.as_mut().ok_or(MediaError::Io)?;
        let total = file.bytes as usize + bytes.len();
        if total as u64 > file.capacity_bytes {
            return Err(MediaError::Full);
        }
        let volumes = mounted_volumes(&self.volumes)?;
        let stage = &mut *self.stage;
        let mut rest = bytes;
        while !rest.is_empty() {
            let taken = rest.len().min(STAGE_BYTES - file.staged);
            let (now, later) = rest.split_at(taken);
            copy_in(stage, file.staged, now);
            file.staged += taken;
            file.bytes += taken as u32;
            rest = later;
            if file.staged == STAGE_BYTES {
                let at = file.first_block + file.stage_block;
                volumes
                    .device(|card| card.write(&stage[..], BlockIdx(at)))
                    .map_err(|error| C::media_error(&error))?;
                file.stage_block += STAGE_BLOCKS as u32;
                file.staged = 0;
            }
        }
        Ok(())
    }

    fn sync(&mut self) -> Result<(), MediaError> {
        let file = self.file.as_mut().ok_or(MediaError::Io)?;
        let volumes = mounted_volumes(&self.volumes)?;
        let (stage, scratch) = (&mut *self.stage, &mut self.scratch);
        volumes.device(|card| sync_file(card, stage, scratch, file))
    }

    fn close(&mut self) -> Result<(), MediaError> {
        let mut file = self.file.take().ok_or(MediaError::Io)?;
        let Mounted { volume, .. } = self.mounted.take().ok_or(MediaError::Io)?;
        let volumes = mounted_volumes(&self.volumes)?;
        let (stage, scratch) = (&mut *self.stage, &mut self.scratch);
        volumes.device(|card| {
            sync_file(card, stage, scratch, &mut file)?;
            let used = file.bytes.div_ceil(volume.cluster_bytes());
            if used == 0 {
                // An empty file holds no cluster.
                set_entry(card, scratch, &file, 0, 0)?;
            }
            // From the last used cluster on: its end of chain lands first.
            let from = file.run.first + used.saturating_sub(1);
            write_chain(card, &volume, stage, file.run, used, from)
        })
    }
}

/// The volume manager, which only a probe's rebuild takes away.
fn mounted_volumes<C: Card, T: TimeSource>(
    volumes: &Option<Volumes<C, T>>,
) -> Result<&Volumes<C, T>, MediaError> {
    volumes.as_ref().ok_or(MediaError::Io)
}

/// Opens `/LOGS` on `volume`, making it first if it's missing.
fn open_log_dir<C: Card, T: TimeSource>(
    volumes: &Volumes<C, T>,
    volume: RawVolume,
) -> Result<RawDirectory, MediaError> {
    let root = volumes.open_root_dir(volume).map_err(media_error::<C>)?;
    let made = match volumes.make_dir_in_dir(root, LOG_DIR) {
        Ok(()) | Err(embedded_sdmmc::Error::DirAlreadyExists) => Ok(()),
        Err(error) => Err(media_error::<C>(error)),
    };
    let logs = made.and_then(|()| volumes.open_dir(root, LOG_DIR).map_err(media_error::<C>));
    let _ = volumes.close_dir(root);
    logs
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

/// What a FAT library failure means to the log: a card that stopped answering is gone (the
/// card's call), a volume with no free cluster is full, anything else an I/O error.
fn media_error<C: Card>(error: embedded_sdmmc::Error<C::Error>) -> MediaError {
    match error {
        embedded_sdmmc::Error::DeviceError(error) => C::media_error(&error),
        embedded_sdmmc::Error::DiskFull | embedded_sdmmc::Error::NotEnoughSpace => MediaError::Full,
        _ => MediaError::Io,
    }
}

/// A FAT32 volume's layout, in the card's blocks as the library reads them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Geometry {
    fat_start: u32,
    fat_blocks: u32,
    fats: u32,
    data_start: u32,
    blocks_per_cluster: u32,
    /// Data clusters: numbered from [`FIRST_CLUSTER`].
    clusters: u32,
    fs_info: u32,
}

impl Geometry {
    /// The layout of the FAT32 volume starting at `volume_start`, whose boot sector reads
    /// `boot`: [`MediaError::Io`] for anything but FAT32 on 512-byte blocks that fits the card's
    /// 32-bit block numbers.
    fn parse(volume_start: u32, boot: &[u8; BLOCK_BYTES]) -> Result<Self, MediaError> {
        let bpb = Bpb::create_from_bytes(boot).map_err(|_| MediaError::Io)?;
        // FAT16 has no FSInfo.
        let fs_info = bpb.fs_info_block().ok_or(MediaError::Io)?.0;
        if usize::from(bpb.bytes_per_block()) != BLOCK_BYTES {
            return Err(MediaError::Io);
        }
        // Every block the volume holds, and so every one computed below, fits a u32.
        let end = u64::from(volume_start) + u64::from(bpb.total_blocks());
        u32::try_from(end).map_err(|_| MediaError::Io)?;
        let fat_start = volume_start + u32::from(bpb.reserved_block_count());
        let fats = u32::from(bpb.num_fats());
        Ok(Self {
            fat_start,
            fat_blocks: bpb.fat_size(),
            fats,
            data_start: fat_start + fats * bpb.fat_size(),
            blocks_per_cluster: u32::from(bpb.blocks_per_cluster()),
            clusters: bpb.total_clusters(),
            fs_info: volume_start + fs_info,
        })
    }

    fn cluster_bytes(&self) -> u32 {
        self.blocks_per_cluster * BLOCK_BYTES as u32
    }

    fn cluster_block(&self, cluster: u32) -> u32 {
        self.data_start + (cluster - FIRST_CLUSTER) * self.blocks_per_cluster
    }
}

/// Reads the volume's layout: the first partition's start from block 0's MBR (the library has
/// already checked it), then its boot sector.
fn read_geometry<C: Card>(card: &C, scratch: &mut Block) -> Result<Geometry, MediaError> {
    read(card, core::slice::from_mut(scratch), 0)?;
    let start = le32(&scratch.contents, PARTITION_FIRST_BLOCK);
    read(card, core::slice::from_mut(scratch), start)?;
    Geometry::parse(start, &scratch.contents)
}

/// A run of contiguous clusters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Run {
    /// Its first cluster.
    pub first: u32,
    /// How many.
    pub clusters: u32,
}

/// Finds a run of free clusters, fed the clusters in order: the first `want` long, or the
/// longest.
#[derive(Clone, Copy, Debug)]
pub struct RunFinder {
    want: u32,
    current: Option<Run>,
    longest: Option<Run>,
}

impl RunFinder {
    /// Looking for `want` free clusters in a row.
    pub fn new(want: u32) -> Self {
        Self {
            want,
            current: None,
            longest: None,
        }
    }

    /// Takes the next cluster, `free` or not; true once a run `want` long is found.
    pub fn push(&mut self, cluster: u32, free: bool) -> bool {
        if !free {
            self.current = None;
            return false;
        }
        let run = self.current.get_or_insert(Run {
            first: cluster,
            clusters: 0,
        });
        run.clusters += 1;
        if self
            .longest
            .is_none_or(|longest| run.clusters > longest.clusters)
        {
            self.longest = Some(*run);
        }
        run.clusters >= self.want
    }

    /// The first run `want` long, else the longest found; `None` when no cluster was free.
    pub fn found(&self) -> Option<Run> {
        self.longest
    }
}

/// Reads the FAT, a stage at a time, for the run the next log takes.
fn find_extent<C: Card>(
    card: &C,
    volume: &Geometry,
    stage: &mut [Block; STAGE_BLOCKS],
    config: FatLogConfig,
) -> Result<Run, MediaError> {
    let cluster_bytes = volume.cluster_bytes();
    let mut finder = RunFinder::new((config.extent_bytes / cluster_bytes).max(1));
    let end = volume.clusters + FIRST_CLUSTER;
    let fat_blocks = end.div_ceil(ENTRIES_PER_BLOCK);
    'scan: for batch in (0..fat_blocks).step_by(STAGE_BLOCKS) {
        let count = (fat_blocks - batch).min(STAGE_BLOCKS as u32) as usize;
        read(card, &mut stage[..count], volume.fat_start + batch)?;
        let first_cluster = batch * ENTRIES_PER_BLOCK;
        for (cluster, entry) in (first_cluster..end).zip(entries(&stage[..count])) {
            if cluster >= FIRST_CLUSTER && finder.push(cluster, entry & ENTRY_MASK == 0) {
                break 'scan;
            }
        }
    }
    let min_clusters = config.min_extent_bytes.div_ceil(cluster_bytes);
    finder
        .found()
        .filter(|run| run.clusters >= min_clusters)
        .ok_or(MediaError::Full)
}

/// The FAT32 entries in `blocks`, in order.
fn entries(blocks: &[Block]) -> impl Iterator<Item = u32> + '_ {
    blocks
        .iter()
        .flat_map(|block| block.contents.as_chunks::<4>().0)
        .map(|&entry| u32::from_le_bytes(entry))
}

/// Writes `run`'s FAT entries from cluster `from` on, in every FAT copy: its first `chain`
/// clusters linked in order and the last of them ending the chain, the rest free.
fn write_chain<C: Card>(
    card: &C,
    volume: &Geometry,
    stage: &mut [Block; STAGE_BLOCKS],
    run: Run,
    chain: u32,
    from: u32,
) -> Result<(), MediaError> {
    let first = from / ENTRIES_PER_BLOCK;
    let last = (run.first + run.clusters - 1) / ENTRIES_PER_BLOCK;
    for copy in 0..volume.fats {
        let fat = volume.fat_start + copy * volume.fat_blocks;
        for batch in (first..=last).step_by(STAGE_BLOCKS) {
            let count = (last + 1 - batch).min(STAGE_BLOCKS as u32) as usize;
            let blocks = &mut stage[..count];
            read(card, blocks, fat + batch)?;
            set_chain(blocks, batch * ENTRIES_PER_BLOCK, run, chain);
            write(card, blocks, fat + batch)?;
        }
    }
    Ok(())
}

/// Sets the entries in `fat` (FAT blocks whose first entry is cluster `first_entry`) of `run`'s
/// clusters: the first `chain` linked in order, the last of them ending the chain, the rest
/// free. Entries outside the run, and every entry's reserved top four bits, stay.
pub fn set_chain(fat: &mut [Block], first_entry: u32, run: Run, chain: u32) {
    let bytes = fat
        .iter_mut()
        .flat_map(|block| block.contents.as_chunks_mut::<4>().0);
    for (cluster, entry) in (first_entry..).zip(bytes) {
        let Some(position) = cluster
            .checked_sub(run.first)
            .filter(|&at| at < run.clusters)
        else {
            continue;
        };
        let next = match (position + 1).cmp(&chain) {
            core::cmp::Ordering::Less => cluster + 1,
            core::cmp::Ordering::Equal => END_OF_CHAIN,
            core::cmp::Ordering::Greater => 0,
        };
        let old = u32::from_le_bytes(*entry);
        *entry = ((old & !ENTRY_MASK) | next).to_le_bytes();
    }
}

/// Writes the staged bytes, the last block zero-padded, then the entry's size; keeps a part of a
/// block at the stage's front for the next sync to rewrite whole.
fn sync_file<C: Card>(
    card: &C,
    stage: &mut [Block; STAGE_BLOCKS],
    scratch: &mut Block,
    file: &mut OpenFile,
) -> Result<(), MediaError> {
    let (full, part) = (file.staged / BLOCK_BYTES, file.staged % BLOCK_BYTES);
    let blocks = full + usize::from(part > 0);
    if blocks > 0 {
        stage[full..blocks]
            .iter_mut()
            .for_each(|block| block.contents[part..].fill(0));
        write(card, &stage[..blocks], file.first_block + file.stage_block)?;
        // The part block, if any, to the front.
        stage.swap(0, full);
        file.stage_block += full as u32;
        file.staged = part;
    }
    set_entry(card, scratch, file, file.run.first, file.bytes)
}

/// Points `file`'s directory entry at `first_cluster` with `size` bytes.
fn set_entry<C: Card>(
    card: &C,
    scratch: &mut Block,
    file: &OpenFile,
    first_cluster: u32,
    size: u32,
) -> Result<(), MediaError> {
    let block = core::slice::from_mut(scratch);
    read(card, block, file.entry_block)?;
    let entry = block[0]
        .contents
        .get_mut(file.entry_offset..file.entry_offset + ENTRY_BYTES)
        .ok_or(MediaError::Io)?;
    let [low0, low1, high0, high1] = first_cluster.to_le_bytes();
    entry[ENTRY_CLUSTER_HIGH..ENTRY_CLUSTER_HIGH + 2].copy_from_slice(&[high0, high1]);
    entry[ENTRY_CLUSTER_LOW..ENTRY_CLUSTER_LOW + 2].copy_from_slice(&[low0, low1]);
    entry[ENTRY_SIZE..ENTRY_SIZE + 4].copy_from_slice(&size.to_le_bytes());
    write(card, block, file.entry_block)
}

/// Marks the volume's free cluster count unknown in FSInfo: the runs reserved and freed here
/// don't keep it. (The library mounts only a volume whose FSInfo is signed.)
fn forget_free_count<C: Card>(
    card: &C,
    scratch: &mut Block,
    volume: &Geometry,
) -> Result<(), MediaError> {
    let block = core::slice::from_mut(scratch);
    read(card, block, volume.fs_info)?;
    block[0].contents[FS_INFO_FREE_COUNT..FS_INFO_FREE_COUNT + 4]
        .copy_from_slice(&FREE_COUNT_UNKNOWN.to_le_bytes());
    write(card, block, volume.fs_info)
}

/// Copies `bytes` into the stage from byte `at`.
fn copy_in(stage: &mut [Block; STAGE_BLOCKS], at: usize, bytes: &[u8]) {
    let flat = stage.iter_mut().flat_map(|block| block.contents.iter_mut());
    for (slot, &byte) in flat.skip(at).zip(bytes) {
        *slot = byte;
    }
}

fn read<C: Card>(card: &C, blocks: &mut [Block], at: u32) -> Result<(), MediaError> {
    card.read(blocks, BlockIdx(at))
        .map_err(|error| C::media_error(&error))
}

fn write<C: Card>(card: &C, blocks: &[Block], at: u32) -> Result<(), MediaError> {
    card.write(blocks, BlockIdx(at))
        .map_err(|error| C::media_error(&error))
}

fn le32(bytes: &[u8; BLOCK_BYTES], at: usize) -> u32 {
    u32::from_le_bytes([bytes[at], bytes[at + 1], bytes[at + 2], bytes[at + 3]])
}
