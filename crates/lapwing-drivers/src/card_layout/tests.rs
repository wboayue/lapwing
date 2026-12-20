use assert2::check;

use super::*;

/// Block 0 of a card formatted FAT32 with no partition table, as NuttX's `mkfatfs` writes the
/// fields read here: a short jump, the file system type, the signature.
fn boot_sector() -> [u8; BLOCK_BYTES] {
    let mut block = [0u8; BLOCK_BYTES];
    block[0] = 0xEB;
    block[1] = 0x58;
    block[2] = 0x90;
    block[3..11].copy_from_slice(b"NUTTX   ");
    block[0x52..0x5A].copy_from_slice(b"FAT32   ");
    block[510] = 0x55;
    block[511] = 0xAA;
    block
}

/// Block 0 of a partitioned card: boot code that doesn't jump, one FAT32 partition from block
/// 8192, the signature.
fn mbr() -> [u8; BLOCK_BYTES] {
    let mut block = [0u8; BLOCK_BYTES];
    block[0] = 0xFA;
    block[446 + 4] = 0x0C;
    block[446 + 8..446 + 12].copy_from_slice(&8192u32.to_le_bytes());
    block[510] = 0x55;
    block[511] = 0xAA;
    block
}

#[test]
fn detects_a_fat32_boot_sector_at_block_0_as_a_superfloppy() {
    type Edit = fn(&mut [u8; BLOCK_BYTES]);
    let rows: [(&str, [u8; BLOCK_BYTES], Edit, bool); 10] = [
        ("boot sector, short jump", boot_sector(), |_| {}, true),
        (
            "boot sector, near jump",
            boot_sector(),
            |b| b[0] = 0xE9,
            true,
        ),
        ("an MBR", mbr(), |_| {}, false),
        (
            "an MBR whose boot code jumps",
            mbr(),
            |b| b[0] = 0xEB,
            false,
        ),
        ("blank", [0; BLOCK_BYTES], |_| {}, false),
        ("no jump", boot_sector(), |b| b[0] = 0x00, false),
        (
            "FAT16",
            boot_sector(),
            |b| b[0x52..0x5A].copy_from_slice(b"FAT16   "),
            false,
        ),
        (
            "type's last byte off",
            boot_sector(),
            |b| b[0x59] = b'X',
            false,
        ),
        (
            "signature's first byte off",
            boot_sector(),
            |b| b[510] = 0x00,
            false,
        ),
        (
            "signature's last byte off",
            boot_sector(),
            |b| b[511] = 0x00,
            false,
        ),
    ];
    for (name, mut block, edit, superfloppy) in rows {
        edit(&mut block);
        check!(
            CardLayout::detect(&block, 1000).is_superfloppy() == superfloppy,
            "{name}"
        );
    }
}

#[test]
fn a_superfloppy_card_shows_one_block_more() {
    let rows = [
        ("partitioned", mbr(), 1000, 1000),
        ("superfloppy", boot_sector(), 1000, 1001),
        ("partitioned, largest", mbr(), u32::MAX, u32::MAX),
        ("superfloppy, largest", boot_sector(), u32::MAX, u32::MAX),
    ];
    for (name, block0, card_blocks, shown) in rows {
        check!(
            CardLayout::detect(&block0, card_blocks).num_blocks() == shown,
            "{name}"
        );
    }
}

#[test]
fn a_superfloppy_card_shifts_each_block_by_one_behind_the_mbr() {
    let partitioned = CardLayout::detect(&mbr(), 1000);
    let superfloppy = CardLayout::detect(&boot_sector(), 1000);
    let rows = [
        ("partitioned, 0", partitioned, 0, Location::Card(0)),
        ("partitioned, 5", partitioned, 5, Location::Card(5)),
        ("superfloppy, 0", superfloppy, 0, Location::Mbr),
        ("superfloppy, 1", superfloppy, 1, Location::Card(0)),
        ("superfloppy, 1000", superfloppy, 1000, Location::Card(999)),
        (
            "superfloppy, last",
            superfloppy,
            u32::MAX,
            Location::Card(u32::MAX - 1),
        ),
    ];
    for (name, layout, block, location) in rows {
        check!(layout.locate(block) == location, "{name}");
    }
}

/// The fields an MBR reader (`embedded-sdmmc`'s `open_raw_volume`) checks: the signature, the
/// first entry's status (0x00 or 0x80), type, first block, and length.
#[test]
fn the_made_up_mbr_holds_one_fat32_partition_over_the_card() {
    let layout = CardLayout::detect(&boot_sector(), 0x0123_4567);
    let mut block = [0xFF; BLOCK_BYTES];
    layout.write_mbr(&mut block);

    let entry = &block[446..462];
    check!(entry[0] == 0x00, "not bootable");
    check!(entry[4] == 0x0C, "FAT32, LBA");
    check!(entry[8..12] == 1u32.to_le_bytes(), "from block 1");
    check!(
        entry[12..16] == 0x0123_4567u32.to_le_bytes(),
        "the card's blocks"
    );
    check!(block[510..] == [0x55, 0xAA]);
    let others = block[..446].iter().chain(&entry[1..4]).chain(&entry[5..8]);
    check!(
        others.chain(&block[462..510]).all(|&byte| byte == 0),
        "the rest blank"
    );
}
