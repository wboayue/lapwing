//! Flight logs: the downlink as a companion received it, saved as link frames.
//!
//! A log is a [`LogHeader`] frame, then each [`Downlink`] in the order it arrived, every one a
//! link frame (COBS, `0x00`-delimited, with [`PROTOCOL_VERSION`](crate::PROTOCOL_VERSION) and a
//! CRC) after a `0x00` of its own. The records ([`Downlink::Record`]) are the log's data;
//! status text, autotune reports, and params ride along, as a MAVLink telemetry log keeps every
//! message.
//!
//! The framing bounds the damage: a corrupted byte fails one frame's CRC, and the reader
//! resumes at the next delimiter. A torn write cuts one frame short; the `0x00` before the next
//! frame ends it there, so the next frame still reads. A zero-filled gap (an SD card's
//! unwritten block) reads as empty frames, which [`frames`] skips. A
//! [`Record::time`](crate::Record::time) gap past the record interval shows records lost (the
//! publisher paces records on measured time), and [`Record::tick`](crate::Record::tick) says
//! which ticks they were.
//!
//! A companion writes its log with [`LogWriter`]; a flight controller writes its own on board
//! through a [`LogRing`]: the publisher's tap
//! ([`LinkPublisher::with_log`](crate::publisher::LinkPublisher::with_log)) pushes each frame
//! into the ring between ticks, and a writer task below the flight loop drains it to the card.
//! Both write the same bytes: [`encode_frame`]'s.
//!
//! A log decodes only under the [`PROTOCOL_VERSION`](crate::PROTOCOL_VERSION) that wrote it:
//! the record is postcard, which doesn't describe itself. [`DecodeError::Version`] names the
//! version a log carries, and [`LogHeader::writer`] the build to check out to read it.
//!
//! # Examples
//!
//! ```
//! use lapwing_link::flight_log::{self, LogEntry, LogHeader, LogWriter};
//! use lapwing_link::{Downlink, StatusText};
//!
//! let header = LogHeader::new("link_pilot 4c73e1c3", 1_765_000_000_000);
//! let mut log = LogWriter::new(Vec::new(), &header).unwrap();
//! let status = Downlink::Status(StatusText::try_from("armed").unwrap());
//! log.write(&status).unwrap();
//!
//! let mut bytes = log.into_inner();
//! let entries: Vec<_> = flight_log::frames(&mut bytes).collect();
//! assert_eq!(entries, [Ok(LogEntry::Header(header)), Ok(LogEntry::Downlink(status))]);
//! ```

use serde::{Deserialize, Serialize};

use crate::frame::sealed::Sealed;
use crate::{DecodeError, Downlink, EncodeError, MAX_FRAME_LEN, Message};

mod ring;
#[cfg(test)]
mod tests;

pub use ring::{LogConsumer, LogProducer, LogRing, RingStats};

/// Longest frame [`encode_frame`] writes: a link frame and the `0x00` before it.
pub const MAX_LOG_FRAME_LEN: usize = MAX_FRAME_LEN + 1;

/// Encodes `message` as one log frame into `out` and returns its length: a `0x00`, which ends a
/// frame torn before this one instead of running into it, then the link frame. An `out` of
/// [`MAX_LOG_FRAME_LEN`] bytes always suffices. A flight controller encodes its log's
/// [`LogHeader`] with it; [`LogWriter`] writes every frame with it.
///
/// # Examples
///
/// ```
/// use lapwing_link::flight_log::{self, LogEntry, LogHeader, MAX_LOG_FRAME_LEN};
///
/// let header = LogHeader::new("ark-fpv 4c73e1c3", 0);
/// let mut frame = [0u8; MAX_LOG_FRAME_LEN];
/// let len = flight_log::encode_frame(&header, &mut frame).unwrap();
/// assert_eq!(frame[0], 0x00);
///
/// let entries: Vec<_> = flight_log::frames(&mut frame[..len]).collect();
/// assert_eq!(entries, [Ok(LogEntry::Header(header))]);
/// ```
pub fn encode_frame<M: Message>(message: &M, out: &mut [u8]) -> Result<usize, EncodeError> {
    let (delimiter, frame) = out.split_first_mut().ok_or(EncodeError::BufferTooSmall)?;
    *delimiter = 0;
    Ok(message.encode(frame)? + 1)
}

/// Longest [`LogHeader::writer`], in bytes.
pub const MAX_WRITER_LEN: usize = 64;

/// The first frame of a log: who wrote it, and when.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LogHeader {
    /// The program and build that wrote the log (`link_pilot 4c73e1c3`), cut to
    /// [`MAX_WRITER_LEN`] bytes.
    pub writer: heapless::String<MAX_WRITER_LEN, u8>,
    /// When the log started, in ms since the Unix epoch (UTC).
    pub started_unix_ms: u64,
}

impl LogHeader {
    /// A header naming `writer`, cut at a character boundary to [`MAX_WRITER_LEN`] bytes.
    pub fn new(writer: &str, started_unix_ms: u64) -> Self {
        let mut end = writer.len().min(MAX_WRITER_LEN);
        while !writer.is_char_boundary(end) {
            end -= 1;
        }
        let mut cut = heapless::String::new();
        // Fits: `end` is at most the capacity.
        let _ = cut.push_str(&writer[..end]);
        Self {
            writer: cut,
            started_unix_ms,
        }
    }
}

#[cfg(feature = "std")]
impl LogHeader {
    /// A header naming `writer`, started now by the system clock (0 if the clock reads before
    /// the epoch).
    pub fn now(writer: &str) -> Self {
        let since_epoch = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap_or_default();
        Self::new(
            writer,
            u64::try_from(since_epoch.as_millis()).unwrap_or(u64::MAX),
        )
    }
}

impl Sealed for LogHeader {}
impl Message for LogHeader {}

/// One decoded frame of a log.
#[derive(Debug, Clone, PartialEq)]
#[expect(
    clippy::large_enum_variant,
    reason = "no heap to box a Downlink in no_std; an entry lives on the stack while it's read"
)]
pub enum LogEntry {
    /// The log's first frame.
    Header(LogHeader),
    /// Any later frame: a downlink message as the companion received it.
    Downlink(Downlink),
}

/// Decodes `log`'s frames in place, in order: the first as a [`LogHeader`], the rest as
/// [`Downlink`]s. A frame that fails to decode (corrupted, cut short, another protocol
/// version) yields its error, and reading goes on at the next frame; empty frames are skipped.
pub fn frames(log: &mut [u8]) -> LogFrames<'_> {
    LogFrames {
        rest: log,
        first: true,
    }
}

/// The iterator [`frames`] returns.
#[derive(Debug)]
pub struct LogFrames<'a> {
    rest: &'a mut [u8],
    first: bool,
}

impl Iterator for LogFrames<'_> {
    type Item = Result<LogEntry, DecodeError>;

    fn next(&mut self) -> Option<Self::Item> {
        loop {
            if self.rest.is_empty() {
                return None;
            }
            let rest = core::mem::take(&mut self.rest);
            // Up to and including the delimiter; a log cut short ends without one.
            let end = rest
                .iter()
                .position(|&byte| byte == 0)
                .map_or(rest.len(), |delimiter| delimiter + 1);
            let (frame, rest) = rest.split_at_mut(end);
            self.rest = rest;
            if frame == [0] {
                continue;
            }
            let entry = if core::mem::replace(&mut self.first, false) {
                LogHeader::decode(frame).map(LogEntry::Header)
            } else {
                Downlink::decode(frame).map(LogEntry::Downlink)
            };
            return Some(entry);
        }
    }
}

/// Writes a log: its [`LogHeader`] on creation, then each [`Downlink`] it's given, as frames,
/// each after a `0x00` that ends a frame torn before it. The writer buffers nothing itself;
/// wrap a file in a `BufWriter`.
#[cfg(feature = "std")]
#[derive(Debug)]
pub struct LogWriter<W> {
    out: W,
}

#[cfg(feature = "std")]
impl<W: std::io::Write> LogWriter<W> {
    /// Starts a log on `out` with `header`.
    pub fn new(mut out: W, header: &LogHeader) -> std::io::Result<Self> {
        write_frame(&mut out, header)?;
        Ok(Self { out })
    }

    /// Appends `message`.
    pub fn write(&mut self, message: &Downlink) -> std::io::Result<()> {
        write_frame(&mut self.out, message)
    }

    /// Flushes the output.
    pub fn flush(&mut self) -> std::io::Result<()> {
        self.out.flush()
    }

    /// The output, e.g. the bytes written to a `Vec`.
    pub fn into_inner(self) -> W {
        self.out
    }
}

#[cfg(feature = "std")]
fn write_frame<M: Message>(out: &mut impl std::io::Write, message: &M) -> std::io::Result<()> {
    let mut frame = [0u8; MAX_LOG_FRAME_LEN];
    let len = encode_frame(message, &mut frame).map_err(std::io::Error::other)?;
    out.write_all(&frame[..len])
}
