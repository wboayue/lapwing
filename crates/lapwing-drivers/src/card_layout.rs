//! A card's blocks as a FAT library that reads only partitioned cards sees them.
//!
//! An SD card normally starts with a master boot record (MBR): block 0 holds a partition table,
//! and the FAT volume starts at a block it names. A card formatted without one (a "superfloppy",
//! as PX4's NuttX `mkfatfs` leaves it) holds the volume's FAT32 boot sector at block 0 instead,
//! which a library that opens volumes through the MBR (`embedded-sdmmc`) can't mount.
//!
//! [`CardLayout::detect`] reads block 0 and tells the two apart. For a superfloppy card the board
//! shows the library one block more than the card holds: block 0 is an MBR made up here
//! ([`CardLayout::write_mbr`]), with one FAT32 partition from block 1 that spans the whole card,
//! and block `n` is the card's block `n - 1` ([`CardLayout::locate`]). Nothing is written to the
//! card to do so; the made-up MBR can't be written. A partitioned card's blocks pass through.
//!
//! # Examples
//!
//! ```
//! use lapwing_drivers::card_layout::{BLOCK_BYTES, CardLayout, Location};
//!
//! // Block 0 of a card formatted FAT32 with no partition table: a boot sector.
//! let mut block0 = [0u8; BLOCK_BYTES];
//! block0[0] = 0xEB; // the boot sector's jump
//! block0[0x52..0x5A].copy_from_slice(b"FAT32   ");
//! block0[510..].copy_from_slice(&[0x55, 0xAA]);
//!
//! let layout = CardLayout::detect(&block0, 1_000_000);
//! assert!(layout.is_superfloppy());
//! assert_eq!(layout.num_blocks(), 1_000_001);
//! assert_eq!(layout.locate(0), Location::Mbr);
//! assert_eq!(layout.locate(1), Location::Card(0));
//!
//! let mut mbr = [0u8; BLOCK_BYTES];
//! layout.write_mbr(&mut mbr);
//! assert_eq!(mbr[446 + 4], 0x0C, "one FAT32 (LBA) partition");
//! ```

#[cfg(test)]
mod tests;

/// A card's block, in bytes: the only size SD cards address in.
pub const BLOCK_BYTES: usize = 512;

/// Where a FAT32 boot sector holds its file system type, `BS_FilSysType` (Microsoft's FAT
/// specification, "FAT32 Structure Starting at Offset 36").
const FS_TYPE_OFFSET: usize = 0x52;
/// `BS_FilSysType` on a FAT32 volume, space-padded.
const FAT32_FS_TYPE: &[u8; 8] = b"FAT32   ";
/// The first byte of a boot sector's `BS_jmpBoot`: a short jump (`EB`) or a near one (`E9`).
const JUMP_SHORT: u8 = 0xEB;
const JUMP_NEAR: u8 = 0xE9;
/// Where an MBR or a boot sector ends with its signature, `55 AA`.
const SIGNATURE_OFFSET: usize = 510;
const SIGNATURE: [u8; 2] = [0x55, 0xAA];

/// Where the MBR's first partition entry starts, and its fields' offsets within it.
const PARTITION_ENTRY: usize = 446;
const PARTITION_TYPE: usize = 4;
const PARTITION_FIRST_BLOCK: usize = 8;
const PARTITION_BLOCKS: usize = 12;
/// The partition type of a FAT32 volume addressed by block (LBA).
const FAT32_LBA: u8 = 0x0C;

/// How a card's blocks map to those the FAT library reads: see the [module](self).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CardLayout {
    /// The blocks the card holds.
    card_blocks: u32,
    /// Block 0 is a FAT32 boot sector: no partition table.
    superfloppy: bool,
}

/// Where a block the library asks for is: [`CardLayout::locate`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Location {
    /// The card's block with this index.
    Card(u32),
    /// The made-up MBR ([`CardLayout::write_mbr`]): on no card block, and not writable.
    Mbr,
}

impl CardLayout {
    /// The layout of a card of `card_blocks` blocks whose block 0 reads `block0`: a superfloppy
    /// when block 0 is a FAT32 boot sector (a jump first, `FAT32   ` as its file system type,
    /// and the `55 AA` signature), partitioned otherwise. An MBR's boot code may start with a
    /// jump too, but carries no file system type at `0x52`.
    pub fn detect(block0: &[u8; BLOCK_BYTES], card_blocks: u32) -> Self {
        let jumps = matches!(block0[0], JUMP_SHORT | JUMP_NEAR);
        let fat32 = block0[FS_TYPE_OFFSET..FS_TYPE_OFFSET + FAT32_FS_TYPE.len()] == *FAT32_FS_TYPE;
        let signed = block0[SIGNATURE_OFFSET..] == SIGNATURE;
        Self {
            card_blocks,
            superfloppy: jumps && fat32 && signed,
        }
    }

    /// Whether the card has no partition table, its FAT32 volume starting at block 0.
    pub fn is_superfloppy(&self) -> bool {
        self.superfloppy
    }

    /// The blocks the library sees: the card's, and the made-up MBR's on a superfloppy card
    /// (saturating).
    pub fn num_blocks(&self) -> u32 {
        self.card_blocks.saturating_add(u32::from(self.superfloppy))
    }

    /// Where the library's block `block` is.
    pub fn locate(&self, block: u32) -> Location {
        if !self.superfloppy {
            return Location::Card(block);
        }
        match block.checked_sub(1) {
            Some(card_block) => Location::Card(card_block),
            None => Location::Mbr,
        }
    }

    /// Writes the made-up MBR into `block`: one FAT32 (LBA) partition from block 1, spanning the
    /// card's blocks, not bootable, and the signature. Meant for a superfloppy card's block 0.
    pub fn write_mbr(&self, block: &mut [u8; BLOCK_BYTES]) {
        block.fill(0);
        let entry = &mut block[PARTITION_ENTRY..PARTITION_ENTRY + 16];
        entry[PARTITION_TYPE] = FAT32_LBA;
        entry[PARTITION_FIRST_BLOCK..PARTITION_FIRST_BLOCK + 4]
            .copy_from_slice(&1u32.to_le_bytes());
        entry[PARTITION_BLOCKS..PARTITION_BLOCKS + 4]
            .copy_from_slice(&self.card_blocks.to_le_bytes());
        block[SIGNATURE_OFFSET..].copy_from_slice(&SIGNATURE);
    }
}
