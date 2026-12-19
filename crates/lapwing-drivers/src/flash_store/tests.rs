use assert2::{assert, check};
use std::vec::Vec;

use super::*;

/// A sector's bytes for the tests: room for the largest record and erased after it.
const SECTOR_BYTES: usize = MAX_RECORD_BYTES + 2 * WORD_BYTES;

fn erased() -> Vec<u8> {
    std::vec![0xFF; SECTOR_BYTES]
}

/// An erased sector holding the record of `payload` with `sequence`.
fn sector(sequence: u32, payload: &[u8]) -> Vec<u8> {
    let mut sector = erased();
    let mut image = std::vec![0; MAX_RECORD_BYTES];
    let encoded = encode(sequence, payload, &mut image).unwrap();
    sector[..encoded.bytes().len()].copy_from_slice(encoded.bytes());
    sector
}

/// `sector` with its header rewritten by `edit` and the header's CRC recomputed, so only the
/// edited field is wrong.
fn with_header(mut sector: Vec<u8>, edit: impl FnOnce(&mut [u8])) -> Vec<u8> {
    edit(&mut sector[..WORD_BYTES]);
    let crc = CRC.checksum(&sector[..HEADER_CHECKED_BYTES]);
    sector[HEADER_CHECKED_BYTES..WORD_BYTES].copy_from_slice(&crc.to_le_bytes());
    sector
}

fn selected(a: &[u8], b: &[u8]) -> Option<(Slot, u32)> {
    select(a, b).map(|s| (s.slot, s.sequence))
}

#[test]
fn selects_the_newest_valid_record() {
    // (A's sequence, B's sequence, expected) with None for an erased sector.
    let rows = [
        (None, None, None),
        (Some(3), None, Some((Slot::A, 3))),
        (None, Some(3), Some((Slot::B, 3))),
        (Some(4), Some(5), Some((Slot::B, 5))),
        (Some(5), Some(4), Some((Slot::A, 5))),
        // Across the wrap: 0 follows u32::MAX, each way round.
        (Some(u32::MAX), Some(0), Some((Slot::B, 0))),
        (Some(0), Some(u32::MAX), Some((Slot::A, 0))),
        (
            Some(u32::MAX - 1),
            Some(u32::MAX),
            Some((Slot::B, u32::MAX)),
        ),
        // Equal, which no save writes: A.
        (Some(7), Some(7), Some((Slot::A, 7))),
    ];
    for (a, b, expected) in rows {
        let a = a.map_or_else(erased, |s| sector(s, b"a"));
        let b = b.map_or_else(erased, |s| sector(s, b"b"));
        check!(
            selected(&a, &b) == expected,
            "A {:?} B {:?}",
            &a[8..12],
            &b[8..12]
        );
    }
}

#[test]
fn returns_the_selected_records_payload() {
    let a = sector(1, b"older");
    let b = sector(2, b"newer");
    assert!(let Some(selection) = select(&a, &b));
    check!(selection.payload == b"newer");
}

#[test]
fn falls_back_to_the_older_record_when_the_newer_is_invalid() {
    let older = sector(1, b"older");
    let mut newer = sector(2, b"newer");
    newer[WORD_BYTES] ^= 0x01;
    check!(selected(&older, &newer) == Some((Slot::A, 1)));
    check!(selected(&newer, &older) == Some((Slot::B, 1)));
}

#[test]
fn rejects_a_header_field_out_of_spec() {
    let valid = || sector(1, b"payload");
    let rows: [(&str, Vec<u8>); 6] = [
        (
            "magic",
            with_header(valid(), |h| h[0..4].copy_from_slice(b"LWPT")),
        ),
        (
            "newer version",
            with_header(valid(), |h| {
                h[4..6].copy_from_slice(&(FORMAT_VERSION + 1).to_le_bytes())
            }),
        ),
        (
            "older version",
            with_header(valid(), |h| {
                h[4..6].copy_from_slice(&(FORMAT_VERSION - 1).to_le_bytes())
            }),
        ),
        (
            "length past the record's capacity",
            with_header(valid(), |h| {
                h[12..16].copy_from_slice(&(MAX_PAYLOAD_BYTES as u32 + 1).to_le_bytes())
            }),
        ),
        (
            "length past the bytes given",
            with_header(valid(), |h| {
                h[12..16].copy_from_slice(&u32::MAX.to_le_bytes())
            }),
        ),
        ("payload CRC", with_header(valid(), |h| h[16] ^= 0x01)),
    ];
    for (name, sector) in rows {
        check!(select(&sector, &erased()).is_none(), "{name}");
        check!(select(&erased(), &sector).is_none(), "{name}");
    }
}

#[test]
fn accepts_a_record_at_the_payload_capacity() {
    let payload = std::vec![0x5A; MAX_PAYLOAD_BYTES];
    let full = sector(9, &payload);
    assert!(let Some(selection) = select(&full, &[]));
    check!(selection.payload == &payload[..]);
}

#[test]
fn rejects_a_payload_cut_short_by_the_bytes_given() {
    let whole = sector(1, &[0x11; 40]);
    // The header and 39 of the 40 payload bytes.
    check!(select(&whole[..WORD_BYTES + 39], &[]).is_none());
    check!(select(&whole[..WORD_BYTES + 40], &[]).is_some());
}

#[test]
fn rejects_every_single_bit_flip() {
    let payload = b"STAB_RATE_RLL_P\0\x00\x00\x80?";
    let valid = sector(1, payload);
    let record_bytes = WORD_BYTES + payload.len();
    for byte in 0..record_bytes {
        for bit in 0..8 {
            let mut flipped = valid.clone();
            flipped[byte] ^= 1 << bit;
            // The header's CRC covers its reserved bytes too; only the padding goes unchecked.
            check!(select(&flipped, &[]).is_none(), "byte {byte} bit {bit}");
        }
    }
}

#[test]
fn ignores_the_padding_after_the_payload() {
    let mut padded = sector(1, b"abc");
    padded[WORD_BYTES + 3] = 0x00;
    check!(select(&padded, &[]).is_some());
}

#[test]
fn treats_an_unreadable_or_short_sector_as_empty() {
    let valid = sector(2, b"x");
    // Empty: the board couldn't read it. Short: not even a header word.
    for unreadable in [&[][..], &valid[..WORD_BYTES - 1]] {
        check!(select(unreadable, unreadable).is_none());
        check!(selected(unreadable, &valid) == Some((Slot::B, 2)));
        check!(selected(&valid, unreadable) == Some((Slot::A, 2)));
    }
}

#[test]
fn rejects_garbage_in_both_sectors() {
    let zeros = std::vec![0u8; SECTOR_BYTES];
    let pattern: Vec<u8> = (0..SECTOR_BYTES).map(|i| (i * 37 + 11) as u8).collect();
    check!(select(&zeros, &pattern).is_none());
    check!(select(&pattern, &zeros).is_none());
}

#[test]
fn rejects_a_torn_write_until_the_header_lands() {
    // The payload's words go in one at a time, then the header: any prefix short of the
    // header leaves the sector without a valid record; the older one in A stays selected.
    let older = sector(4, b"older");
    let payload: Vec<u8> = (0..100).collect();
    let mut image = std::vec![0; MAX_RECORD_BYTES];
    let encoded = encode(5, &payload, &mut image).unwrap();
    let mut target = erased();
    for (index, word) in encoded.payload_words().chunks(WORD_BYTES).enumerate() {
        let offset = WORD_BYTES * (1 + index);
        target[offset..offset + WORD_BYTES].copy_from_slice(word);
        check!(selected(&older, &target) == Some((Slot::A, 4)));
    }
    target[..WORD_BYTES].copy_from_slice(encoded.header());
    check!(selected(&older, &target) == Some((Slot::B, 5)));
}

#[test]
fn rejects_a_torn_erase() {
    // An erase cut short leaves some of the old record's bits, in any pattern.
    let record = sector(3, &[0x42; 200]);
    let erased_prefix = {
        let mut s = record.clone();
        s[..WORD_BYTES].fill(0xFF);
        s
    };
    let erased_suffix = {
        let mut s = record.clone();
        s[WORD_BYTES + 100..].fill(0xFF);
        s
    };
    let scattered = {
        let mut s = record.clone();
        for byte in s.iter_mut().step_by(7) {
            *byte = 0xFF;
        }
        s
    };
    for torn in [erased_prefix, erased_suffix, scattered] {
        check!(select(&torn, &[]).is_none());
    }
}

#[test]
fn next_write_alternates_sectors_and_counts_up() {
    let rows = [
        (None, (Slot::A, 0)),
        (Some((Slot::A, 0)), (Slot::B, 1)),
        (Some((Slot::B, 1)), (Slot::A, 2)),
        (Some((Slot::A, u32::MAX)), (Slot::B, 0)),
    ];
    for (newest, expected) in rows {
        let newest = newest.map(|(slot, sequence)| Selection {
            slot,
            sequence,
            payload: &[],
        });
        check!(next_write(newest.as_ref()) == expected);
    }
}

#[test]
fn record_bytes_reads_a_valid_headers_payload_words_or_the_header_alone() {
    let header = |sector: &[u8]| -> [u8; WORD_BYTES] { sector[..WORD_BYTES].try_into().unwrap() };
    let too_long = (MAX_PAYLOAD_BYTES as u32 + 1).to_le_bytes();
    // (sector, bytes to read)
    let rows = [
        (sector(0, &[]), WORD_BYTES),
        (sector(0, &[1]), 2 * WORD_BYTES),
        (sector(0, &[1; WORD_BYTES]), 2 * WORD_BYTES),
        (sector(0, &[1; WORD_BYTES + 1]), 3 * WORD_BYTES),
        (sector(0, &[1; MAX_PAYLOAD_BYTES]), MAX_RECORD_BYTES),
        (erased(), WORD_BYTES),
        (with_header(sector(0, &[1]), |h| h[0] ^= 1), WORD_BYTES),
        (with_header(sector(0, &[1]), |h| h[4] ^= 1), WORD_BYTES),
        (
            with_header(sector(0, &[1]), |h| h[12..16].copy_from_slice(&too_long)),
            WORD_BYTES,
        ),
        // The header's own CRC broken.
        (
            {
                let mut s = sector(0, &[1]);
                s[HEADER_CHECKED_BYTES] ^= 1;
                s
            },
            WORD_BYTES,
        ),
    ];
    for (index, (sector, bytes)) in rows.iter().enumerate() {
        check!(record_bytes(&header(sector)) == *bytes, "row {index}");
    }
}

#[test]
fn encodes_the_header_then_the_payload_padded_with_erased_bytes() {
    let mut out = [0u8; 3 * WORD_BYTES];
    assert!(let Ok(image) = encode(0x0102_0304, b"abc", &mut out));
    check!(image.bytes().len() == 2 * WORD_BYTES);
    check!(image.header() == &image.bytes()[..WORD_BYTES]);
    check!(image.payload_words() == &image.bytes()[WORD_BYTES..]);
    let header = image.header();
    check!(header[0..4] == *b"LWPS");
    check!(header[4..6] == FORMAT_VERSION.to_le_bytes());
    check!(header[6..8] == [0xFF, 0xFF]);
    check!(header[8..12] == [0x04, 0x03, 0x02, 0x01]);
    check!(header[12..16] == 3u32.to_le_bytes());
    // CRC-32/ISO-HDLC of "abc", the check value zlib gives.
    check!(header[16..20] == 0x3524_41C2u32.to_le_bytes());
    check!(header[20..28] == [0xFF; 8]);
    check!(&image.payload_words()[..3] == b"abc");
    check!(image.payload_words()[3..].iter().all(|&b| b == 0xFF));
    // Bytes past the record are left alone.
    check!(out[2 * WORD_BYTES..].iter().all(|&b| b == 0));
}

#[test]
fn encodes_an_empty_payload_as_a_header_alone() {
    let mut out = [0u8; WORD_BYTES];
    assert!(let Ok(image) = encode(1, &[], &mut out));
    check!(image.bytes().len() == WORD_BYTES);
    check!(image.payload_words().is_empty());
    let mut sector = erased();
    sector[..WORD_BYTES].copy_from_slice(&out);
    assert!(let Some(selection) = select(&sector, &[]));
    check!(selection.payload.is_empty());
}

#[test]
fn round_trips_payloads_of_every_padding() {
    for length in [1, 31, 32, 33, 63, 64, 65, MAX_PAYLOAD_BYTES] {
        let payload: Vec<u8> = (0..length).map(|i| (i % 251) as u8).collect();
        let sector = sector(7, &payload);
        assert!(let Some(selection) = select(&sector, &[]), "length {length}");
        check!(selection.payload == &payload[..], "length {length}");
    }
}

#[test]
fn refuses_a_payload_past_capacity_or_a_buffer_too_small() {
    let mut out = std::vec![0u8; MAX_RECORD_BYTES + WORD_BYTES];
    let too_large = std::vec![0u8; MAX_PAYLOAD_BYTES + 1];
    check!(encode(0, &too_large, &mut out) == Err(EncodeError::TooLarge(MAX_PAYLOAD_BYTES + 1)));
    let mut small = [0u8; 2 * WORD_BYTES - 1];
    check!(
        encode(0, b"abc", &mut small)
            == Err(EncodeError::BufferTooSmall {
                needed: 2 * WORD_BYTES,
                available: 2 * WORD_BYTES - 1
            })
    );
    let mut exact = [0u8; 2 * WORD_BYTES];
    check!(encode(0, b"abc", &mut exact).is_ok());
}

#[test]
fn slot_other_swaps() {
    check!(Slot::A.other() == Slot::B);
    check!(Slot::B.other() == Slot::A);
}
