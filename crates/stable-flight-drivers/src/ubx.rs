//! u-blox's binary protocol, UBX: a byte-at-a-time frame [`Parser`] that decodes NAV-PVT (the
//! navigation solution) and ACK, and an encoder for CFG-VALSET (configuration).
//!
//! Every frame is two sync bytes, a message class and ID, a little-endian payload length, the
//! payload, and two checksum bytes over everything from the class on (an 8-bit Fletcher sum).
//! Layouts follow u-blox's M10 SPG 5.10 interface description (UBX-21035062), section "UBX
//! protocol", by message and field name.

use core::time::Duration;

use stable_flight::Vec3;
use stable_flight::estimation::{GnssFix, GnssSample};

#[cfg(test)]
mod tests;

/// The two bytes every frame starts with.
pub const SYNC: [u8; 2] = [0xB5, 0x62];
/// Sync, class, ID, and the 2-byte length, before the payload.
const HEADER_BYTES: usize = 6;
/// CK_A and CK_B, after the payload.
const CHECKSUM_BYTES: usize = 2;

/// Longest payload the parser accepts. A longer length is taken for a false sync (a `0xB5 0x62`
/// inside another frame's payload) and the parser looks for the next frame: past every message
/// the receiver is configured to send, and short enough that a false length loses few frames.
pub const MAX_PAYLOAD_BYTES: u16 = 1024;

/// A message's class and ID.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MessageId {
    /// The class: NAV 0x01, ACK 0x05, CFG 0x06, ...
    pub class: u8,
    /// The message within its class.
    pub id: u8,
}

impl MessageId {
    /// UBX-NAV-PVT: position, velocity, time, and their accuracies, once per navigation epoch.
    pub const NAV_PVT: Self = Self::new(0x01, 0x07);
    /// UBX-ACK-ACK: the receiver accepted a configuration message.
    pub const ACK_ACK: Self = Self::new(0x05, 0x01);
    /// UBX-ACK-NAK: the receiver refused a configuration message.
    pub const ACK_NAK: Self = Self::new(0x05, 0x00);
    /// UBX-CFG-VALSET: sets configuration keys.
    pub const CFG_VALSET: Self = Self::new(0x06, 0x8A);

    /// The message `class`/`id`.
    pub const fn new(class: u8, id: u8) -> Self {
        Self { class, id }
    }
}

/// A frame that arrived whole, with a good checksum.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Frame {
    /// A navigation solution.
    NavPvt(NavPvt),
    /// The receiver accepted the message named.
    Ack(MessageId),
    /// The receiver refused the message named.
    Nak(MessageId),
    /// Any other message, or one of the above with the wrong payload length (counted in
    /// [`ParserStats::malformed`]).
    Other(MessageId),
}

/// A decoded UBX-NAV-PVT.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NavPvt {
    /// GPS time of week of the navigation epoch, in ms (`iTOW`): equal on every message of one
    /// epoch.
    pub itow_ms: u32,
    /// The solution, with [`GnssSample::age`] zero: the receiver doesn't know how long the
    /// frame took to reach the flight controller, so the caller sets it ([`NavPvt::with_age`]).
    pub sample: GnssSample,
}

impl NavPvt {
    /// The solution, measured `age` before the tick it's handed to.
    pub fn with_age(self, age: Duration) -> GnssSample {
        GnssSample { age, ..self.sample }
    }
}

/// What the parser has seen since it was made, each count saturating.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ParserStats {
    /// Frames with a good checksum.
    pub frames: u32,
    /// Frames whose checksum didn't match: corrupted on the wire, or a false sync.
    pub checksum_errors: u32,
    /// Lengths past [`MAX_PAYLOAD_BYTES`]: a false sync.
    pub oversized: u32,
    /// Good frames of a known message with the wrong payload length (a protocol version this
    /// parser doesn't read).
    pub malformed: u32,
}

/// Payload bytes the parser keeps: the longest message it decodes (NAV-PVT). Longer frames are
/// checksummed whole and reported as [`Frame::Other`].
const KEPT_PAYLOAD_BYTES: usize = NAV_PVT_BYTES;

/// Turns a byte stream into [`Frame`]s, one byte at a time, so the caller can feed it from any
/// UART read size. Bytes between frames (NMEA sentences, line noise) are skipped; after a bad
/// frame it waits for the next sync.
///
/// ```
/// use stable_flight_drivers::ubx::{Frame, MessageId, Parser};
///
/// // ACK-ACK for a CFG-VALSET, after some noise.
/// let bytes = [0x00, 0xB5, 0x62, 0x05, 0x01, 0x02, 0x00, 0x06, 0x8A, 0x98, 0xC1];
/// let mut parser = Parser::new();
/// let frames: Vec<Frame> = bytes.iter().filter_map(|&byte| parser.push(byte)).collect();
/// assert_eq!(frames, [Frame::Ack(MessageId::CFG_VALSET)]);
/// ```
#[derive(Debug, Clone)]
pub struct Parser {
    state: State,
    id: MessageId,
    length: u16,
    received: u16,
    payload: [u8; KEPT_PAYLOAD_BYTES],
    checksum: Checksum,
    stats: ParserStats,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum State {
    Sync1,
    Sync2,
    Class,
    Id,
    Length1,
    Length2,
    Payload,
    ChecksumA,
    ChecksumB(u8),
}

impl Default for Parser {
    fn default() -> Self {
        Self::new()
    }
}

impl Parser {
    /// A parser waiting for a frame's first sync byte.
    pub const fn new() -> Self {
        Self {
            state: State::Sync1,
            id: MessageId::new(0, 0),
            length: 0,
            received: 0,
            payload: [0; KEPT_PAYLOAD_BYTES],
            checksum: Checksum::new(),
            stats: ParserStats {
                frames: 0,
                checksum_errors: 0,
                oversized: 0,
                malformed: 0,
            },
        }
    }

    /// Takes the next byte; returns the frame it completed, if any.
    pub fn push(&mut self, byte: u8) -> Option<Frame> {
        match self.state {
            State::Sync1 => {
                if byte == SYNC[0] {
                    self.state = State::Sync2;
                }
            }
            State::Sync2 => self.sync2(byte),
            State::Class => {
                self.id.class = byte;
                self.checksum.add(byte);
                self.state = State::Id;
            }
            State::Id => {
                self.id.id = byte;
                self.checksum.add(byte);
                self.state = State::Length1;
            }
            State::Length1 => {
                self.length = u16::from(byte);
                self.checksum.add(byte);
                self.state = State::Length2;
            }
            State::Length2 => self.length2(byte),
            State::Payload => self.payload_byte(byte),
            State::ChecksumA => self.state = State::ChecksumB(byte),
            State::ChecksumB(ck_a) => return self.finish(ck_a, byte),
        }
        None
    }

    /// What the parser has seen since it was made.
    pub fn stats(&self) -> ParserStats {
        self.stats
    }

    /// A second `0xB5` keeps waiting for `0x62`: `0xB5 0xB5 0x62` still starts a frame.
    fn sync2(&mut self, byte: u8) {
        self.state = match byte {
            b if b == SYNC[1] => {
                self.checksum = Checksum::new();
                State::Class
            }
            b if b == SYNC[0] => State::Sync2,
            _ => State::Sync1,
        };
    }

    fn length2(&mut self, byte: u8) {
        self.length |= u16::from(byte) << 8;
        self.checksum.add(byte);
        if self.length > MAX_PAYLOAD_BYTES {
            self.stats.oversized = self.stats.oversized.saturating_add(1);
            self.state = State::Sync1;
            return;
        }
        self.received = 0;
        self.state = if self.length == 0 {
            State::ChecksumA
        } else {
            State::Payload
        };
    }

    fn payload_byte(&mut self, byte: u8) {
        if let Some(slot) = self.payload.get_mut(usize::from(self.received)) {
            *slot = byte;
        }
        self.checksum.add(byte);
        self.received += 1;
        if self.received == self.length {
            self.state = State::ChecksumA;
        }
    }

    fn finish(&mut self, ck_a: u8, ck_b: u8) -> Option<Frame> {
        self.state = State::Sync1;
        if [ck_a, ck_b] != self.checksum.bytes() {
            self.stats.checksum_errors = self.stats.checksum_errors.saturating_add(1);
            return None;
        }
        self.stats.frames = self.stats.frames.saturating_add(1);
        let frame = self.decode();
        if frame == Frame::Other(self.id) && self.is_known() {
            self.stats.malformed = self.stats.malformed.saturating_add(1);
        }
        Some(frame)
    }

    fn is_known(&self) -> bool {
        [MessageId::NAV_PVT, MessageId::ACK_ACK, MessageId::ACK_NAK].contains(&self.id)
    }

    fn decode(&self) -> Frame {
        let length = usize::from(self.length);
        let payload = &self.payload[..length.min(KEPT_PAYLOAD_BYTES)];
        match (self.id, length) {
            (MessageId::NAV_PVT, NAV_PVT_BYTES) => Frame::NavPvt(decode_nav_pvt(payload)),
            (MessageId::ACK_ACK, ACK_BYTES) => Frame::Ack(acked(payload)),
            (MessageId::ACK_NAK, ACK_BYTES) => Frame::Nak(acked(payload)),
            _ => Frame::Other(self.id),
        }
    }
}

/// The 8-bit Fletcher checksum UBX frames carry ("UBX checksum").
#[derive(Debug, Clone, Copy)]
struct Checksum {
    a: u8,
    b: u8,
}

impl Checksum {
    const fn new() -> Self {
        Self { a: 0, b: 0 }
    }

    fn add(&mut self, byte: u8) {
        self.a = self.a.wrapping_add(byte);
        self.b = self.b.wrapping_add(self.a);
    }

    fn bytes(self) -> [u8; 2] {
        [self.a, self.b]
    }
}

/// UBX-ACK-ACK and -NAK payload: the acknowledged message's class and ID.
const ACK_BYTES: usize = 2;

fn acked(payload: &[u8]) -> MessageId {
    MessageId::new(payload[0], payload[1])
}

/// UBX-NAV-PVT payload length.
const NAV_PVT_BYTES: usize = 92;

// UBX-NAV-PVT field offsets, named as the interface description names them.
const PVT_ITOW: usize = 0;
const PVT_FIX_TYPE: usize = 20;
const PVT_FLAGS: usize = 21;
const PVT_NUM_SV: usize = 23;
const PVT_LON: usize = 24;
const PVT_LAT: usize = 28;
const PVT_HEIGHT: usize = 32;
const PVT_H_ACC: usize = 40;
const PVT_V_ACC: usize = 44;
const PVT_VEL_N: usize = 48;
const PVT_VEL_E: usize = 52;
const PVT_VEL_D: usize = 56;
const PVT_S_ACC: usize = 68;
const PVT_FLAGS3: usize = 78;

/// `flags` bit 0, `gnssFixOK`: the fix is within the receiver's accuracy masks.
const GNSS_FIX_OK: u8 = 1 << 0;
/// `flags3` (X2, little-endian, so bit 0 is in its first byte) bit 0, `invalidLlh`: latitude,
/// longitude, and heights are invalid.
const INVALID_LLH: u8 = 1 << 0;

/// `fixType` 2: a 2D fix.
const FIX_TYPE_2D: u8 = 2;
/// `fixType` 3: a 3D fix.
const FIX_TYPE_3D: u8 = 3;
/// `fixType` 4: GNSS and dead reckoning combined, still a 3D position from satellites.
const FIX_TYPE_GNSS_DEAD_RECKONING: u8 = 4;

/// Degrees per count of `lat` and `lon`.
const DEG_PER_COUNT: f64 = 1e-7;
/// Metres per mm, for heights, velocities, and accuracies.
const M_PER_MM: f32 = 1e-3;

fn decode_nav_pvt(payload: &[u8]) -> NavPvt {
    let u32_at = |offset: usize| {
        u32::from_le_bytes([
            payload[offset],
            payload[offset + 1],
            payload[offset + 2],
            payload[offset + 3],
        ])
    };
    let i32_at = |offset: usize| u32_at(offset) as i32;
    let mm_to_m = |mm: i32| mm as f32 * M_PER_MM;
    let unsigned_mm_to_m = |mm: u32| mm as f32 * M_PER_MM;

    // NED, as `GnssSample` wants it: velD positive down.
    let velocity_ned_mps = Vec3::new(
        mm_to_m(i32_at(PVT_VEL_N)),
        mm_to_m(i32_at(PVT_VEL_E)),
        mm_to_m(i32_at(PVT_VEL_D)),
    );
    NavPvt {
        itow_ms: u32_at(PVT_ITOW),
        sample: GnssSample {
            fix: fix(
                payload[PVT_FIX_TYPE],
                payload[PVT_FLAGS],
                payload[PVT_FLAGS3],
            ),
            latitude_deg: f64::from(i32_at(PVT_LAT)) * DEG_PER_COUNT,
            longitude_deg: f64::from(i32_at(PVT_LON)) * DEG_PER_COUNT,
            height_m: mm_to_m(i32_at(PVT_HEIGHT)),
            velocity_ned_mps,
            horizontal_accuracy_m: unsigned_mm_to_m(u32_at(PVT_H_ACC)),
            vertical_accuracy_m: unsigned_mm_to_m(u32_at(PVT_V_ACC)),
            // sAcc is in mm/s.
            speed_accuracy_mps: unsigned_mm_to_m(u32_at(PVT_S_ACC)),
            satellites: payload[PVT_NUM_SV],
            age: Duration::ZERO,
        },
    }
}

/// A position counts only when the receiver says it's within its accuracy masks
/// (`gnssFixOK`) and its coordinates are valid; dead reckoning alone and time-only fixes are
/// no position.
fn fix(fix_type: u8, flags: u8, flags3: u8) -> GnssFix {
    let fix_ok = flags & GNSS_FIX_OK != 0;
    let coordinates_valid = flags3 & INVALID_LLH == 0;
    if !(fix_ok && coordinates_valid) {
        return GnssFix::NoFix;
    }
    match fix_type {
        FIX_TYPE_2D => GnssFix::Fix2d,
        FIX_TYPE_3D | FIX_TYPE_GNSS_DEAD_RECKONING => GnssFix::Fix3d,
        _ => GnssFix::NoFix,
    }
}

/// Where a CFG-VALSET stores its values: a bit set per layer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Layers(pub u8);

impl Layers {
    /// The running configuration, lost at power off.
    pub const RAM: Self = Self(1 << 0);
    /// Battery-backed RAM, kept while backup power lasts.
    pub const BBR: Self = Self(1 << 1);
    /// Flash, kept for good.
    pub const FLASH: Self = Self(1 << 2);
}

/// A configuration value. Its width must match the size its key encodes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Value {
    /// Type L, one bit sent as a byte.
    Bit(bool),
    /// One byte: U1, I1, X1, or E1.
    U1(u8),
    /// Two bytes: U2, I2, X2, or E2.
    U2(u16),
    /// Four bytes: U4, I4, X4, or E4.
    U4(u32),
}

impl Value {
    /// The size code a key carries in bits 30..28 for a value this wide.
    fn size_code(self) -> u32 {
        match self {
            Value::Bit(_) => 1,
            Value::U1(_) => 2,
            Value::U2(_) => 3,
            Value::U4(_) => 4,
        }
    }

    fn write(self, out: &mut [u8]) -> usize {
        match self {
            Value::Bit(bit) => write_bytes(out, &[u8::from(bit)]),
            Value::U1(value) => write_bytes(out, &[value]),
            Value::U2(value) => write_bytes(out, &value.to_le_bytes()),
            Value::U4(value) => write_bytes(out, &value.to_le_bytes()),
        }
    }

    fn bytes(self) -> usize {
        match self {
            Value::Bit(_) | Value::U1(_) => 1,
            Value::U2(_) => 2,
            Value::U4(_) => 4,
        }
    }
}

fn write_bytes(out: &mut [u8], bytes: &[u8]) -> usize {
    out[..bytes.len()].copy_from_slice(bytes);
    bytes.len()
}

/// One configuration key and the value to set it to.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ConfigItem {
    /// The key ID, as the interface description lists it (`CFG-RATE-MEAS` is `0x30210001`).
    pub key: u32,
    /// Its new value.
    pub value: Value,
}

impl ConfigItem {
    /// Key ID bits 30..28: the value's size.
    const SIZE_SHIFT: u32 = 28;
    const SIZE_MASK: u32 = 0b111;

    fn size_matches(&self) -> bool {
        (self.key >> Self::SIZE_SHIFT) & Self::SIZE_MASK == self.value.size_code()
    }
}

/// Most key-value pairs one CFG-VALSET may carry.
pub const MAX_VALSET_ITEMS: usize = 64;
/// CFG-VALSET's `version`, `layers`, and two reserved bytes, before the items.
const VALSET_HEADER_BYTES: usize = 4;
/// Each item's key ID.
const KEY_BYTES: usize = 4;

/// Why a frame couldn't be encoded.
#[derive(Debug, Clone, Copy, PartialEq, Eq, thiserror::Error)]
pub enum EncodeError {
    /// The output buffer is shorter than the frame.
    #[error("the frame needs {needed} bytes")]
    BufferTooSmall {
        /// The frame's length, in bytes.
        needed: usize,
    },
    /// More items than one CFG-VALSET carries.
    #[error("{0} items, past the {MAX_VALSET_ITEMS} one CFG-VALSET carries")]
    TooManyItems(usize),
    /// A value's width doesn't match the size its key encodes: a wrong key or a wrong type.
    #[error("key {key:#010x} encodes a different size than its value")]
    SizeMismatch {
        /// The key.
        key: u32,
    },
}

/// Encodes a whole CFG-VALSET frame setting `items` in `layers` into `out`; returns its length.
///
/// ```
/// use stable_flight_drivers::ubx::{ConfigItem, Layers, Value, encode_valset};
///
/// // CFG-RATE-MEAS: measure every 200 ms.
/// let items = [ConfigItem { key: 0x3021_0001, value: Value::U2(200) }];
/// let mut frame = [0; 32];
/// let length = encode_valset(Layers::RAM, &items, &mut frame)?;
/// assert_eq!(length, 18);
/// assert_eq!(frame[..4], [0xB5, 0x62, 0x06, 0x8A]);
/// # Ok::<(), stable_flight_drivers::ubx::EncodeError>(())
/// ```
pub fn encode_valset(
    layers: Layers,
    items: &[ConfigItem],
    out: &mut [u8],
) -> Result<usize, EncodeError> {
    if items.len() > MAX_VALSET_ITEMS {
        return Err(EncodeError::TooManyItems(items.len()));
    }
    if let Some(item) = items.iter().find(|item| !item.size_matches()) {
        return Err(EncodeError::SizeMismatch { key: item.key });
    }
    let payload_bytes = VALSET_HEADER_BYTES
        + items
            .iter()
            .map(|item| KEY_BYTES + item.value.bytes())
            .sum::<usize>();
    let needed = HEADER_BYTES + payload_bytes + CHECKSUM_BYTES;
    if out.len() < needed {
        return Err(EncodeError::BufferTooSmall { needed });
    }

    const VERSION: u8 = 0;
    let payload = &mut out[HEADER_BYTES..HEADER_BYTES + payload_bytes];
    let mut at = write_bytes(payload, &[VERSION, layers.0, 0, 0]);
    for item in items {
        at += write_bytes(&mut payload[at..], &item.key.to_le_bytes());
        at += item.value.write(&mut payload[at..]);
    }
    // At most 64 items of 8 bytes each, so the payload length fits a u16.
    let length = payload_bytes as u16;
    finish_frame(MessageId::CFG_VALSET, length, &mut out[..needed]);
    Ok(needed)
}

/// Fills in the header and checksum around a payload already in place.
fn finish_frame(id: MessageId, length: u16, frame: &mut [u8]) {
    let [length_low, length_high] = length.to_le_bytes();
    frame[..HEADER_BYTES].copy_from_slice(&[
        SYNC[0],
        SYNC[1],
        id.class,
        id.id,
        length_low,
        length_high,
    ]);
    let checksum_at = frame.len() - CHECKSUM_BYTES;
    let mut checksum = Checksum::new();
    for &byte in &frame[SYNC.len()..checksum_at] {
        checksum.add(byte);
    }
    frame[checksum_at..].copy_from_slice(&checksum.bytes());
}
