//! A record kept in two flash sectors, A and B, that a power cut can't lose.
//!
//! Each save erases the sector not holding the newest record and writes the new one there, so
//! the newest record survives a power cut at any point of the save: until the new record is
//! whole, the old one is still the newest valid one. A record is one header word and a payload,
//! in the flash's 32-byte program words:
//!
//! | Bytes | Field |
//! |---|---|
//! | 0..4 | [`MAGIC`], little-endian |
//! | 4..6 | [`FORMAT_VERSION`] |
//! | 6..8 | reserved, `0xFFFF` |
//! | 8..12 | sequence number: one more than the record it replaces, wrapping |
//! | 12..16 | payload length in bytes, at most [`MAX_PAYLOAD_BYTES`] |
//! | 16..20 | CRC-32 of the payload |
//! | 20..28 | reserved, `0xFF` |
//! | 28..32 | CRC-32 of bytes 0..28 |
//! | 32.. | the payload, padded with `0xFF` to a whole word |
//!
//! **Commit last:** a save programs the payload's words first and the header's word last, so
//! a record whose header checks out was written whole; a cut before the header leaves the
//! sector without a valid one. No word is programmed twice between erases: the flash keeps one
//! error-correcting code per word, and programming a word again can leave data its code doesn't
//! match.
//!
//! [`select`] picks the record to load from both sectors' bytes, [`next_write`] where and
//! with what sequence the next save goes, and [`encode`] lays a record out for programming.
//! Reading and programming the flash is the board's: this module sees only bytes.
//!
//! ```
//! use lapwing_drivers::flash_store::{self, Slot};
//!
//! let mut a = [0xFF; 128];
//! let b = [0xFF; 128];
//! // Both sectors erased: nothing to load, and the first save goes to A as sequence 0.
//! assert!(flash_store::select(&a, &b).is_none());
//! assert_eq!(flash_store::next_write(None), (Slot::A, 0));
//!
//! let mut image = [0; 128];
//! let encoded = flash_store::encode(0, b"gains", &mut image).unwrap();
//! a[..encoded.bytes().len()].copy_from_slice(encoded.bytes());
//! let selected = flash_store::select(&a, &b).unwrap();
//! assert_eq!((selected.slot, selected.sequence, selected.payload), (Slot::A, 0, &b"gains"[..]));
//! assert_eq!(flash_store::next_write(Some(&selected)), (Slot::B, 1));
//! ```

use crc::{CRC_32_ISO_HDLC, Crc, NoTable};

#[cfg(test)]
mod tests;

/// The flash's program word: the H743 programs 256 bits at once, each word with its own
/// error-correcting code (RM0433 Rev 9, §4.3.9).
pub const WORD_BYTES: usize = 32;
/// Marks a sector holding a record: "LWPS" in ASCII, little-endian.
pub const MAGIC: u32 = u32::from_le_bytes(*b"LWPS");
/// The record layout this module reads and writes. A record of any other version is invalid:
/// its payload may not mean what this one's does.
pub const FORMAT_VERSION: u16 = 1;
/// The largest record: header and payload. Fixed so a board can size its buffers; far below
/// a 128 KB sector.
pub const MAX_RECORD_BYTES: usize = 4096;
/// The largest payload: a record less its header word.
pub const MAX_PAYLOAD_BYTES: usize = MAX_RECORD_BYTES - WORD_BYTES;

/// CRC-32 (ISO-HDLC, as zlib and Ethernet compute it), without a table: a 4 KB record is checked
/// once a boot and once a save, and the table would cost a kilobyte of flash.
const CRC: Crc<u32, NoTable> = Crc::<u32, NoTable>::new(&CRC_32_ISO_HDLC);
/// Header bytes the header's own CRC covers: all but the CRC.
const HEADER_CHECKED_BYTES: usize = WORD_BYTES - 4;

/// One of the two sectors.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Slot {
    A,
    B,
}

impl Slot {
    /// The other sector.
    pub fn other(self) -> Self {
        match self {
            Slot::A => Slot::B,
            Slot::B => Slot::A,
        }
    }
}

/// A valid record: where it was, its sequence number, and its payload.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Selection<'a> {
    pub slot: Slot,
    pub sequence: u32,
    pub payload: &'a [u8],
}

/// The newest valid record of the two sectors' contents, or `None` when neither holds one.
///
/// A sector is valid when its header carries [`MAGIC`], [`FORMAT_VERSION`], and a matching
/// CRC, its length fits [`MAX_PAYLOAD_BYTES`] and the bytes given, and its payload's CRC
/// matches. Of two valid records the newer sequence wins, compared across the wrap (0 is
/// newer than `u32::MAX`); equal sequences, which no save writes, pick A. A sector the board
/// couldn't read (a word whose error-correcting code failed) is passed as an empty slice.
pub fn select<'a>(slot_a: &'a [u8], slot_b: &'a [u8]) -> Option<Selection<'a>> {
    let a = decode(slot_a).map(|(sequence, payload)| Selection {
        slot: Slot::A,
        sequence,
        payload,
    });
    let b = decode(slot_b).map(|(sequence, payload)| Selection {
        slot: Slot::B,
        sequence,
        payload,
    });
    match (a, b) {
        (Some(a), Some(b)) => Some(if is_newer(b.sequence, a.sequence) {
            b
        } else {
            a
        }),
        (a, b) => a.or(b),
    }
}

/// Where the next save goes and its sequence number: the sector not holding `newest`, one
/// sequence past it (wrapping); with no valid record, A as sequence 0.
pub fn next_write(newest: Option<&Selection<'_>>) -> (Slot, u32) {
    match newest {
        Some(newest) => (newest.slot.other(), newest.sequence.wrapping_add(1)),
        None => (Slot::A, 0),
    }
}

/// Why [`encode`] couldn't lay a record out.
#[derive(Clone, Copy, Debug, PartialEq, Eq, thiserror::Error)]
pub enum EncodeError {
    /// The payload is longer than [`MAX_PAYLOAD_BYTES`].
    #[error("payload of {0} B exceeds the record's {MAX_PAYLOAD_BYTES} B")]
    TooLarge(usize),
    /// The output buffer can't hold the record.
    #[error("record of {needed} B doesn't fit the {available} B buffer")]
    BufferTooSmall { needed: usize, available: usize },
}

/// A record laid out for programming: the header word, then the payload padded to whole words.
/// Program [`payload_words`](Image::payload_words) first and [`header`](Image::header) last.
#[derive(Debug, PartialEq, Eq)]
pub struct Image<'a> {
    bytes: &'a [u8],
}

impl Image<'_> {
    /// The whole record, header first: what a sector holds once both are programmed. Its
    /// length is a whole number of words.
    pub fn bytes(&self) -> &[u8] {
        self.bytes
    }

    /// The header word, programmed last, at the sector's start.
    pub fn header(&self) -> &[u8] {
        &self.bytes[..WORD_BYTES]
    }

    /// The payload's words, programmed first, from the sector's second word on. Empty for an
    /// empty payload.
    pub fn payload_words(&self) -> &[u8] {
        &self.bytes[WORD_BYTES..]
    }
}

/// Lays out the record of `payload` with `sequence` in `out`: the header, then the payload
/// padded with `0xFF` (the erased state) to whole words.
pub fn encode<'a>(
    sequence: u32,
    payload: &[u8],
    out: &'a mut [u8],
) -> Result<Image<'a>, EncodeError> {
    if payload.len() > MAX_PAYLOAD_BYTES {
        return Err(EncodeError::TooLarge(payload.len()));
    }
    let needed = WORD_BYTES + payload.len().next_multiple_of(WORD_BYTES);
    if out.len() < needed {
        return Err(EncodeError::BufferTooSmall {
            needed,
            available: out.len(),
        });
    }
    let record = &mut out[..needed];
    record.fill(0xFF);
    record[WORD_BYTES..WORD_BYTES + payload.len()].copy_from_slice(payload);

    let header = &mut record[..WORD_BYTES];
    header[0..4].copy_from_slice(&MAGIC.to_le_bytes());
    header[4..6].copy_from_slice(&FORMAT_VERSION.to_le_bytes());
    header[8..12].copy_from_slice(&sequence.to_le_bytes());
    // Fits: at most MAX_PAYLOAD_BYTES, checked above.
    header[12..16].copy_from_slice(&(payload.len() as u32).to_le_bytes());
    header[16..20].copy_from_slice(&CRC.checksum(payload).to_le_bytes());
    let header_crc = CRC.checksum(&header[..HEADER_CHECKED_BYTES]);
    header[HEADER_CHECKED_BYTES..].copy_from_slice(&header_crc.to_le_bytes());
    Ok(Image { bytes: record })
}

/// How many bytes of a sector to read for the record `header` starts: the header and its
/// payload's words when the header checks out, else the header alone (no record follows it).
/// A board reads a sector word by word up to this, then passes the bytes to [`select`].
pub fn record_bytes(header: &[u8; WORD_BYTES]) -> usize {
    match payload_length(header) {
        Some(length) => WORD_BYTES + length.next_multiple_of(WORD_BYTES),
        None => WORD_BYTES,
    }
}

/// A sector's sequence number and payload, if it holds a valid record.
fn decode(sector: &[u8]) -> Option<(u32, &[u8])> {
    let header = sector.get(..WORD_BYTES)?;
    let length = payload_length(header)?;
    let payload = sector.get(WORD_BYTES..WORD_BYTES + length)?;
    (CRC.checksum(payload) == read_u32(header, 16)).then_some((read_u32(header, 8), payload))
}

/// The payload length a header word names, if the header checks out: magic, version, its CRC,
/// and a length within [`MAX_PAYLOAD_BYTES`].
fn payload_length(header: &[u8]) -> Option<usize> {
    let header_crc = read_u32(header, HEADER_CHECKED_BYTES);
    if read_u32(header, 0) != MAGIC
        || u16::from_le_bytes([header[4], header[5]]) != FORMAT_VERSION
        || CRC.checksum(&header[..HEADER_CHECKED_BYTES]) != header_crc
    {
        return None;
    }
    let length = usize::try_from(read_u32(header, 12)).ok()?;
    (length <= MAX_PAYLOAD_BYTES).then_some(length)
}

/// The little-endian `u32` at `offset` of a header word.
fn read_u32(header: &[u8], offset: usize) -> u32 {
    u32::from_le_bytes([
        header[offset],
        header[offset + 1],
        header[offset + 2],
        header[offset + 3],
    ])
}

/// Whether sequence `a` was written after `b`: within half the number space ahead of it, so
/// the count wraps from `u32::MAX` to 0 and stays ordered (as TCP orders its sequence numbers).
pub fn is_newer(a: u32, b: u32) -> bool {
    (a.wrapping_sub(b) as i32) > 0
}
