//! The flight log's files on a FAT32 card, each written as one run of contiguous clusters
//! reserved before the first byte: a [`LogMedia`] for [`log_store`].
//!
//! A FAT library writes a file a block at a time, and an SD card takes single-block writes
//! slowly: on the ARK FPV's card they fell behind the 92 KB/s log for minutes at a time, dropping
//! frames ([finding](https://github.com/wboayue/lapwing/blob/main/docs/findings/ark-fpv-sd-card.md)).
//! So the FAT library (`embedded-sdmmc`) only mounts the volume and keeps the directory: it makes
//! `/LOGS`, lists it, and creates each log file empty. The log's data goes to the card in
//! multi-block writes of [`STAGE_BYTES`] into clusters this module reserves itself:
//!
//! - **Probe** (disarmed): mounts the card (its boot sector checked first, so a corrupt one is
//!   an error, never a panic or a write past the volume), then reads the FAT for the first run
//!   of free, contiguous clusters [`FatLogConfig::extent_bytes`] long, or else the longest; a run
//!   shorter than [`FatLogConfig::min_extent_bytes`] means [`MediaError::Full`]. It keeps the
//!   run: the next probe, on the same layout, reads only that run's FAT entries to check it is
//!   still free, and scans again only without one (none yet, or a create spent it) or when
//!   something took part of it. A held run stays even if space freed elsewhere since.
//! - **Create** (on arming): checks the card is the one probed (its volume's layout
//!   unchanged), and the library makes the file's directory entry. This module then takes the
//!   probe's run, after reading only that run's FAT entries to check they are still free, so a
//!   create costs the same however full the card is. If the entry grew `/LOGS` into the run, or
//!   no probe has run since the last create, it scans the FAT for a run as a probe does: up to
//!   the first free run, which on a full card is the whole FAT. It links the run's clusters into
//!   one chain in every FAT copy and points the entry at it, size 0, then marks the volume's
//!   free cluster count unknown (FSInfo), which a computer recounts. Between a close and the
//!   next create, no probe is needed: the mount holds.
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

/// The boot sector's fields (Microsoft's FAT specification, "BPB"), by byte offset.
const BPB_BYTES_PER_BLOCK: usize = 11;
const BPB_BLOCKS_PER_CLUSTER: usize = 13;
const BPB_RESERVED_BLOCKS: usize = 14;
const BPB_FATS: usize = 16;
const BPB_ROOT_ENTRIES: usize = 17;
const BPB_TOTAL_BLOCKS_16: usize = 19;
const BPB_FAT_BLOCKS_16: usize = 22;
const BPB_TOTAL_BLOCKS_32: usize = 32;
const BPB_FAT_BLOCKS_32: usize = 36;
const BPB_ROOT_CLUSTER: usize = 44;
const BPB_FS_INFO: usize = 48;
/// The fewest clusters a FAT32 volume has: fewer make it FAT16 (the FAT specification, "FAT
/// Type Determination").
const FAT32_MIN_CLUSTERS: u32 = 65_525;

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
type Volumes<C, T> = VolumeManager<C, T, 2, 1, 1>;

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

/// What a probe found: `/LOGS`, the volume's layout, and the free run the next log takes.
#[derive(Clone, Copy, Debug)]
struct Mounted {
    logs: RawDirectory,
    volume: Geometry,
    /// The run the probe found, until a create takes it; `None` after, so a create with no
    /// probe between finds one by scanning the FAT.
    run: Option<Run>,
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

    /// Starts the card (again) and mounts its volume, the volume manager rebuilt: its layout
    /// checked before the library reads it.
    fn mount(&mut self) -> Result<(RawVolume, Geometry), MediaError> {
        let (mut card, clock) = self.volumes.take().ok_or(MediaError::Io)?.free();
        let started = card.start();
        let volumes = self
            .volumes
            .insert(VolumeManager::new_with_limits(card, clock, 0));
        started?;
        let scratch = &mut self.scratch;
        let volume = volumes.device(|card| read_geometry(card, scratch))?;
        let raw = volumes
            .open_raw_volume(VolumeIdx(0))
            .map_err(media_error::<C>)?;
        Ok((raw, volume))
    }
}

impl<C: Card, T: TimeSource> LogMedia for FatLog<'_, C, T> {
    fn probe(&mut self) -> Result<Option<u32>, MediaError> {
        // TODO(#921): trim a log a power cut left holding its whole run.
        // The run the last probe kept, unspent by a create.
        let held = self
            .mounted
            .and_then(|mounted| mounted.run.map(|run| (mounted.volume, run)));
        // A rebuilt volume manager drops whatever was open.
        self.mounted = None;
        self.file = None;
        let (raw, volume) = self.mount()?;
        let volumes = mounted_volumes(&self.volumes)?;
        let logs = open_log_dir(volumes, raw)?;
        let mut highest = None;
        volumes
            .iterate_dir(logs, |entry| {
                highest = highest.max(log_number(&entry.name));
                ControlFlow::Continue(())
            })
            .map_err(media_error::<C>)?;
        let config = self.config;
        let stage = &mut *self.stage;
        // The held run, on the same layout and still free, is kept after reading only its own
        // FAT blocks, so a probe scans the FAT once per disarm, not every period: an arming
        // waits out at most the run's check. Without one, the scan: a card with no run long
        // enough reads full before a log starts.
        let run = volumes.device(|card| match held {
            Some((held_volume, run))
                if held_volume == volume && run_is_free(card, &volume, stage, run)? =>
            {
                Ok(run)
            }
            _ => find_extent(card, &volume, stage, config),
        })?;
        self.mounted = Some(Mounted {
            logs,
            volume,
            run: Some(run),
        });
        Ok(highest)
    }

    fn create(&mut self, number: u32) -> Result<(), MediaError> {
        let Mounted { logs, volume, run } = self.mounted.ok_or(MediaError::Io)?;
        let name = log_store::file_name(number);
        // ASCII: `file_name` writes only letters, digits, and a dot.
        let name = core::str::from_utf8(&name).map_err(|_| MediaError::Io)?;
        let volumes = mounted_volumes(&self.volumes)?;
        // A card swapped since the probe, without one since, is not written to.
        let scratch = &mut self.scratch;
        if volumes.device(|card| read_geometry(card, scratch))? != volume {
            return Err(MediaError::Io);
        }
        let file = volumes
            .open_file_in_dir(logs, name, Mode::ReadWriteCreate)
            .map_err(media_error::<C>)?;
        volumes.close_file(file).map_err(media_error::<C>)?;
        let entry = volumes
            .find_directory_entry(logs, name)
            .map_err(media_error::<C>)?;
        let config = self.config;
        let (stage, scratch) = (&mut *self.stage, &mut self.scratch);
        // The probe's run, read to be still free: the entry may have grown `/LOGS` into it.
        // Only that run's FAT blocks are read, however full the card; a run taken, or none
        // (no probe since the last create), costs a scan of the FAT up to the first free run.
        let extent = volumes.device(|card| match run {
            Some(run) if run_is_free(card, &volume, stage, run)? => Ok(run),
            _ => find_extent(card, &volume, stage, config),
        })?;
        // Taken: the next create without a probe between scans.
        self.mounted = Some(Mounted {
            logs,
            volume,
            run: None,
        });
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
            write_chain(card, &volume, stage, extent, extent.clusters)?;
            set_entry(card, scratch, &file, extent.first, 0)?;
            forget_free_count(card, scratch, &volume)
        })?;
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
        // The mount holds for the next create.
        let Mounted { volume, .. } = self.mounted.ok_or(MediaError::Io)?;
        let volumes = mounted_volumes(&self.volumes)?;
        let (stage, scratch) = (&mut *self.stage, &mut self.scratch);
        volumes.device(|card| {
            sync_file(card, stage, scratch, &mut file)?;
            let used = file.bytes.div_ceil(volume.cluster_bytes());
            if used == 0 {
                // An empty file holds no cluster.
                set_entry(card, scratch, &file, 0, 0)?;
            }
            write_chain(card, &volume, stage, file.run, used)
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
    /// The layout of the FAT32 volume starting at `volume_start` on a card of `card_blocks`,
    /// whose boot sector reads `boot` (Microsoft's FAT specification, "BPB"): [`MediaError::Io`]
    /// for anything but FAT32 on 512-byte blocks lying inside the card, so a corrupt boot sector
    /// never reaches the FAT library (which divides by its blocks per cluster) or a write.
    fn parse(
        volume_start: u32,
        card_blocks: u32,
        boot: &[u8; BLOCK_BYTES],
    ) -> Result<Self, MediaError> {
        let field16 = |at: usize| u32::from(u16::from_le_bytes([boot[at], boot[at + 1]]));
        let blocks_per_cluster = u32::from(boot[BPB_BLOCKS_PER_CLUSTER]);
        let reserved = field16(BPB_RESERVED_BLOCKS);
        let fats = u32::from(boot[BPB_FATS]);
        let fs_info = field16(BPB_FS_INFO);
        // FAT32 leaves FAT16's fixed root directory, block count, and FAT size zero.
        let fat32_fields = field16(BPB_ROOT_ENTRIES) == 0
            && field16(BPB_TOTAL_BLOCKS_16) == 0
            && field16(BPB_FAT_BLOCKS_16) == 0;
        let valid = field16(BPB_BYTES_PER_BLOCK) == BLOCK_BYTES as u32
            && blocks_per_cluster.is_power_of_two()
            && fat32_fields
            && fats != 0
            && (1..reserved).contains(&fs_info);
        if !valid {
            return Err(MediaError::Io);
        }
        let fat_blocks = le32(boot, BPB_FAT_BLOCKS_32);
        let end = volume_start
            .checked_add(le32(boot, BPB_TOTAL_BLOCKS_32))
            .filter(|&end| end <= card_blocks)
            .ok_or(MediaError::Io)?;
        let fat_start = volume_start.checked_add(reserved).ok_or(MediaError::Io)?;
        let data_start = fats
            .checked_mul(fat_blocks)
            .and_then(|blocks| blocks.checked_add(fat_start))
            .ok_or(MediaError::Io)?;
        let data_blocks = end.checked_sub(data_start).ok_or(MediaError::Io)?;
        let clusters = data_blocks / blocks_per_cluster;
        let cluster_end = clusters + FIRST_CLUSTER;
        // FAT32 by its cluster count, as the library counts; a FAT with an entry for each
        // cluster; the root directory in one.
        let fat_entries = u64::from(fat_blocks) * u64::from(ENTRIES_PER_BLOCK);
        let root = le32(boot, BPB_ROOT_CLUSTER);
        if clusters < FAT32_MIN_CLUSTERS
            || fat_entries < u64::from(cluster_end)
            || !(FIRST_CLUSTER..cluster_end).contains(&root)
        {
            return Err(MediaError::Io);
        }
        Ok(Self {
            fat_start,
            fat_blocks,
            fats,
            data_start,
            blocks_per_cluster,
            clusters,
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

/// Reads the volume's layout: the first partition's start from block 0's MBR (the library
/// checks the MBR itself), then its boot sector.
fn read_geometry<C: Card>(card: &C, scratch: &mut Block) -> Result<Geometry, MediaError> {
    let card_blocks = card.num_blocks().map_err(|error| C::media_error(&error))?.0;
    read(card, core::slice::from_mut(scratch), 0)?;
    let start = le32(&scratch.contents, PARTITION_FIRST_BLOCK);
    read(card, core::slice::from_mut(scratch), start)?;
    Geometry::parse(start, card_blocks, &scratch.contents)
}

/// A run of contiguous clusters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Run {
    /// Its first cluster.
    first: u32,
    /// How many.
    clusters: u32,
}

/// Finds a run of free clusters, fed the clusters in order: the first `want` long, or the
/// longest.
#[derive(Clone, Copy, Debug)]
struct RunFinder {
    want: u32,
    current: Option<Run>,
    longest: Option<Run>,
}

impl RunFinder {
    /// Looking for `want` free clusters in a row.
    fn new(want: u32) -> Self {
        Self {
            want,
            current: None,
            longest: None,
        }
    }

    /// Takes the next cluster, `free` or not; true once a run `want` long is found.
    fn push(&mut self, cluster: u32, free: bool) -> bool {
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
    fn found(&self) -> Option<Run> {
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

/// Whether every cluster of `run` is still free in the first FAT (the copy the library reads),
/// reading only the FAT blocks that hold its entries, a stage at a time.
fn run_is_free<C: Card>(
    card: &C,
    volume: &Geometry,
    stage: &mut [Block; STAGE_BLOCKS],
    run: Run,
) -> Result<bool, MediaError> {
    let run_end = run.first + run.clusters;
    let first = run.first / ENTRIES_PER_BLOCK;
    let end = run_end.div_ceil(ENTRIES_PER_BLOCK);
    for batch in (first..end).step_by(STAGE_BLOCKS) {
        let count = (end - batch).min(STAGE_BLOCKS as u32) as usize;
        read(card, &mut stage[..count], volume.fat_start + batch)?;
        let taken = (batch * ENTRIES_PER_BLOCK..)
            .zip(entries(&stage[..count]))
            .any(|(cluster, entry)| {
                (run.first..run_end).contains(&cluster) && entry & ENTRY_MASK != 0
            });
        if taken {
            return Ok(false);
        }
    }
    Ok(true)
}

/// The FAT32 entries in `blocks`, in order.
fn entries(blocks: &[Block]) -> impl Iterator<Item = u32> + '_ {
    blocks
        .iter()
        .flat_map(|block| block.contents.as_chunks::<4>().0)
        .map(|&entry| u32::from_le_bytes(entry))
}

/// Writes `run`'s FAT entries in every FAT copy: its first `chain` clusters linked in order and
/// the last of them ending the chain, the rest free. Whole stages of FAT blocks at a time, read
/// and written back, the first copy first: a cut midway leaves each block old or new, and the
/// first copy, the one read, ahead.
fn write_chain<C: Card>(
    card: &C,
    volume: &Geometry,
    stage: &mut [Block; STAGE_BLOCKS],
    run: Run,
    chain: u32,
) -> Result<(), MediaError> {
    let first = run.first / ENTRIES_PER_BLOCK;
    let end = (run.first + run.clusters).div_ceil(ENTRIES_PER_BLOCK);
    for copy in 0..volume.fats {
        let fat = volume.fat_start + copy * volume.fat_blocks;
        for batch in (first..end).step_by(STAGE_BLOCKS) {
            let count = (end - batch).min(STAGE_BLOCKS as u32) as usize;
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
fn set_chain(fat: &mut [Block], first_entry: u32, run: Run, chain: u32) {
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
    let blocks = file.staged.div_ceil(BLOCK_BYTES);
    if blocks != 0 {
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
