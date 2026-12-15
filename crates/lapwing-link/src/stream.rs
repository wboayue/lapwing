//! Frames over a byte stream (USB-CDC, a UART, a serial port): [`FrameReader`] cuts the stream
//! into frames at each `0x00`, and [`FrameQueues`] carries whole frames between the flight task
//! and the task doing the I/O, so neither waits on the other.
//!
//! A datagram transport (UDP) delivers one frame per read; a stream delivers bytes in whatever
//! pieces the wire made, so the receiver collects them up to each frame's `0x00` delimiter. COBS
//! keeps `0x00` out of a frame's body, so a reader that joins mid-frame or loses bytes resyncs at
//! the next delimiter.
//!
//! ```
//! use lapwing_link::stream::FrameQueues;
//! use lapwing_link::{Control, LinkRx, LinkTx, MAX_FRAME_LEN, Message, Uplink};
//!
//! let mut queues = FrameQueues::<4, 4>::new();
//! let (mut rx, mut tx, mut input, mut output) = queues.split();
//!
//! // The I/O task: bytes off the wire, in two pieces, become one frame for the flight task.
//! let mut frame = [0u8; MAX_FRAME_LEN];
//! let len = Uplink::Control(Control::Arm(true)).encode(&mut frame).unwrap();
//! input.receive(&frame[..3]);
//! input.receive(&frame[3..len]);
//!
//! // The flight task: whole frames in and out, never blocking.
//! let len = rx.try_recv(&mut frame).unwrap().unwrap();
//! assert_eq!(Uplink::decode(&mut frame[..len]), Ok(Uplink::Control(Control::Arm(true))));
//! tx.send(&frame[..len]).unwrap();
//!
//! // The I/O task again: the next frame to write.
//! assert_eq!(output.peek().map(<[u8]>::len), Some(len));
//! output.pop();
//! assert_eq!(output.peek(), None);
//! ```

use core::fmt;

use heapless::spsc::{Consumer, Producer, Queue};

#[cfg(doc)]
use crate::Link;
use crate::{LinkRx, LinkTx, MAX_FRAME_LEN};

#[cfg(test)]
mod tests;

/// One whole frame, trailing `0x00` included.
pub type Frame = heapless::Vec<u8, MAX_FRAME_LEN>;

/// The frame delimiter.
const DELIMITER: u8 = 0x00;

/// Collects a byte stream into whole frames, one byte at a time ([`push`](Self::push)).
///
/// A frame ends at its `0x00` delimiter and is handed back with it. Bytes that run past
/// [`MAX_FRAME_LEN`] without a delimiter aren't a valid frame (a corrupted delimiter, or a
/// peer on another protocol): they are dropped and counted ([`overlong`](Self::overlong)), and
/// the reader resyncs at the next `0x00`. An empty frame (a lone `0x00`, as a sender may send
/// to resync the receiver) is skipped. A frame whose bytes were corrupted on the way still comes
/// back whole: its CRC rejects it at decode.
///
/// # Examples
///
/// ```
/// use lapwing_link::stream::FrameReader;
///
/// let mut reader = FrameReader::new();
/// let mut frames = Vec::new();
/// for &byte in &[0x02, 0x11, 0x00, 0x03, 0x22, 0x33, 0x00] {
///     if let Some(frame) = reader.push(byte) {
///         frames.push(frame.to_vec());
///     }
/// }
/// assert_eq!(frames, [vec![0x02, 0x11, 0x00], vec![0x03, 0x22, 0x33, 0x00]]);
/// ```
#[derive(Debug, Clone)]
pub struct FrameReader {
    buf: [u8; MAX_FRAME_LEN],
    len: usize,
    /// Dropping bytes to the next delimiter: the frame in progress ran past `MAX_FRAME_LEN`.
    discarding: bool,
    overlong: u32,
}

impl FrameReader {
    /// A reader waiting for the first frame.
    pub const fn new() -> Self {
        Self {
            buf: [0; MAX_FRAME_LEN],
            len: 0,
            discarding: false,
            overlong: 0,
        }
    }

    /// Takes the next byte of the stream: the whole frame, delimiter included, when `byte` ends
    /// one, `None` otherwise.
    pub fn push(&mut self, byte: u8) -> Option<&[u8]> {
        if byte == DELIMITER {
            return self.end_frame();
        }
        if self.discarding {
            return None;
        }
        // The last slot is the delimiter's: a body that fills it is overlong.
        if self.len == MAX_FRAME_LEN - 1 {
            self.discarding = true;
            self.overlong = self.overlong.saturating_add(1);
            return None;
        }
        self.buf[self.len] = byte;
        self.len += 1;
        None
    }

    /// Frames dropped for running past [`MAX_FRAME_LEN`], since construction (saturating).
    pub fn overlong(&self) -> u32 {
        self.overlong
    }

    /// Drops the frame in progress, for a stream that broke off mid-frame (a port closed or
    /// unplugged): the next byte starts a new frame instead of finishing one with bytes from
    /// another connection. Keeps [`overlong`](Self::overlong).
    pub fn reset(&mut self) {
        self.len = 0;
        self.discarding = false;
    }

    /// Closes the frame in progress at its delimiter: the frame if it holds anything.
    fn end_frame(&mut self) -> Option<&[u8]> {
        let len = self.len;
        let discarded = self.discarding;
        self.len = 0;
        self.discarding = false;
        if discarded || len == 0 {
            return None;
        }
        self.buf[len] = DELIMITER;
        Some(&self.buf[..=len])
    }
}

impl Default for FrameReader {
    fn default() -> Self {
        Self::new()
    }
}

/// Storage for a stream transport's two frame queues: received frames waiting for the flight
/// task (`RX`), and frames the flight task sent waiting for the wire (`TX`). Each is a
/// `heapless` SPSC queue, which holds one fewer than its size, so the flight task and the I/O
/// task (another task, thread, or interrupt priority) each own one end with no lock.
///
/// [`split`](Self::split) hands out the four ends: [`QueueRx`] and [`QueueTx`], the flight
/// task's [`Link`]; [`StreamIn`], which turns received bytes into frames; and [`StreamOut`],
/// which hands out the frames to write. Each slot holds one [`Frame`] (about
/// [`MAX_FRAME_LEN`] bytes), so size the queues for the rates that cross them: a tick's worth
/// of downlink frames, and the uplink frames that arrive between two polls.
pub struct FrameQueues<const RX: usize, const TX: usize> {
    rx: Queue<Frame, RX>,
    tx: Queue<Frame, TX>,
}

impl<const RX: usize, const TX: usize> FrameQueues<RX, TX> {
    /// Empty queues.
    pub const fn new() -> Self {
        Self {
            rx: Queue::new(),
            tx: Queue::new(),
        }
    }

    /// The flight task's ends ([`QueueRx`], [`QueueTx`]) and the I/O task's ([`StreamIn`],
    /// [`StreamOut`]).
    pub fn split(&mut self) -> (QueueRx<'_>, QueueTx<'_>, StreamIn<'_>, StreamOut<'_>) {
        let (received, to_flight) = self.rx.split();
        let (from_flight, to_write) = self.tx.split();
        (
            QueueRx { frames: to_flight },
            QueueTx {
                frames: from_flight,
            },
            StreamIn {
                frames: received,
                reader: FrameReader::new(),
                dropped: 0,
            },
            StreamOut { frames: to_write },
        )
    }
}

impl<const RX: usize, const TX: usize> Default for FrameQueues<RX, TX> {
    fn default() -> Self {
        Self::new()
    }
}

/// The flight task's receiving half of [`FrameQueues`]: the frames [`StreamIn`] collected.
pub struct QueueRx<'a> {
    frames: Consumer<'a, Frame>,
}

/// The flight task's sending half of [`FrameQueues`]: queues frames for [`StreamOut`].
pub struct QueueTx<'a> {
    frames: Producer<'a, Frame>,
}

/// [`QueueRx`] failure: the receive buffer can't hold the next frame, which was dropped.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BufferTooSmall;

impl fmt::Display for BufferTooSmall {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("receive buffer too small for frame")
    }
}

impl core::error::Error for BufferTooSmall {}

/// Why [`QueueTx`] dropped a frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SendError {
    /// The queue is full: the wire is slower than the sender, or nobody is reading it.
    QueueFull,
    /// The frame exceeds [`MAX_FRAME_LEN`].
    FrameTooLarge,
}

impl fmt::Display for SendError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::QueueFull => f.write_str("transmit queue full"),
            Self::FrameTooLarge => f.write_str("frame exceeds MAX_FRAME_LEN"),
        }
    }
}

impl core::error::Error for SendError {}

impl LinkRx for QueueRx<'_> {
    type Error = BufferTooSmall;

    fn try_recv(&mut self, buf: &mut [u8]) -> Result<Option<usize>, Self::Error> {
        let Some(frame) = self.frames.dequeue() else {
            return Ok(None);
        };
        let dest = buf.get_mut(..frame.len()).ok_or(BufferTooSmall)?;
        dest.copy_from_slice(&frame);
        Ok(Some(frame.len()))
    }
}

impl LinkTx for QueueTx<'_> {
    type Error = SendError;

    /// Queues `frame`, or drops it with an error, so a publisher counts it
    /// ([`LinkPublisher::send_errors`](crate::publisher::LinkPublisher::send_errors)). A full
    /// queue drops the newest frame: the queued ones belong to the other end.
    fn send(&mut self, frame: &[u8]) -> Result<(), Self::Error> {
        let frame = Frame::from_slice(frame).map_err(|_| SendError::FrameTooLarge)?;
        self.frames.enqueue(frame).map_err(|_| SendError::QueueFull)
    }
}

/// The I/O task's receiving end of [`FrameQueues`]: bytes read off the wire go in, whole frames
/// come out at [`QueueRx`].
pub struct StreamIn<'a> {
    frames: Producer<'a, Frame>,
    reader: FrameReader,
    dropped: u32,
}

impl StreamIn<'_> {
    /// Collects `bytes`, the next piece of the stream, queuing each frame it completes. A frame
    /// that finds the queue full is dropped and counted ([`dropped`](Self::dropped)): the
    /// flight task hasn't polled for a while, and a ground station retries.
    pub fn receive(&mut self, bytes: &[u8]) {
        for &byte in bytes {
            let Some(frame) = self.reader.push(byte) else {
                continue;
            };
            let queued = match Frame::from_slice(frame) {
                Ok(frame) => self.frames.enqueue(frame).is_ok(),
                // Never: `push` returns at most `MAX_FRAME_LEN` bytes.
                Err(_) => false,
            };
            if !queued {
                self.dropped = self.dropped.saturating_add(1);
            }
        }
    }

    /// Whole frames dropped because the receive queue was full (saturating).
    pub fn dropped(&self) -> u32 {
        self.dropped
    }

    /// Frames dropped for running past [`MAX_FRAME_LEN`] (see [`FrameReader::overlong`]).
    pub fn overlong(&self) -> u32 {
        self.reader.overlong()
    }

    /// Drops the frame in progress, at a new connection (see [`FrameReader::reset`]). Frames
    /// already queued stay.
    pub fn reset(&mut self) {
        self.reader.reset();
    }
}

/// The I/O task's sending end of [`FrameQueues`]: the frames [`QueueTx`] queued, oldest first.
pub struct StreamOut<'a> {
    frames: Consumer<'a, Frame>,
}

impl StreamOut<'_> {
    /// The oldest frame waiting to be written, delimiter included, without taking it: write it,
    /// then [`pop`](Self::pop) it.
    pub fn peek(&self) -> Option<&[u8]> {
        self.frames.peek().map(Frame::as_slice)
    }

    /// Drops the oldest frame, once written.
    pub fn pop(&mut self) {
        self.frames.dequeue();
    }

    /// Drops every queued frame: nobody is reading, so they'd be stale by the time anyone is.
    pub fn clear(&mut self) {
        while self.frames.dequeue().is_some() {}
    }
}
