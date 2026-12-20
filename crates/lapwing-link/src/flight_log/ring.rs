//! The byte ring between a flight controller's publisher and its log writer.

use core::convert::Infallible;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use heapless::spsc::{Consumer, Producer, Queue};

use crate::LinkTx;

#[cfg(test)]
mod tests;

/// A single-producer, single-consumer ring of log bytes: a flight controller's publisher pushes
/// whole frames in ([`LogProducer`], a [`LinkTx`] for
/// [`LinkPublisher::with_log`](crate::publisher::LinkPublisher::with_log)), and a writer task
/// at a lower priority drains them to the card ([`LogConsumer`]). Holds `N - 1` bytes.
///
/// - **Frame-atomic:** a frame goes in whole, after a `0x00` delimiter, or not at all, so the
///   drained bytes are [`encode_frame`](super::encode_frame)'s, a log [`frames`](super::frames)
///   reads.
/// - **Drop-newest:** a frame that doesn't fit is dropped and counted
///   ([`RingStats::dropped_frames`]); the frames already queued are kept, so the log loses a
///   stretch rather than tearing frames. A record's time gap shows where.
/// - **Gated:** the writer opens the ring while it can log and closes it on a card error or a
///   full card ([`LogConsumer::close`]); a closed ring takes nothing and counts nothing.
/// - **High-water mark:** the most bytes ever queued ([`RingStats::high_water_bytes`]), against
///   its capacity, says how near a card's stall came to dropping.
///
/// The halves share atomics only; `split` it once, in a `static` on a board.
///
/// # Examples
///
/// ```
/// use lapwing_link::flight_log::{self, LogEntry, LogRing};
/// use lapwing_link::{Downlink, MAX_FRAME_LEN, SendMessage, StatusText};
///
/// let mut ring = LogRing::<1024>::new();
/// let (mut producer, mut consumer) = ring.split();
/// consumer.open();
///
/// let status = Downlink::Status(StatusText::try_from("armed").unwrap());
/// producer.send_message(&status, &mut [0u8; MAX_FRAME_LEN]).unwrap();
///
/// let mut drained = [0u8; 1024];
/// let len = consumer.read(&mut drained);
/// let entries: Vec<_> = flight_log::frames(&mut drained[..len]).collect();
/// // A log's first frame reads as its header; this one is a status.
/// assert_eq!(entries.len(), 1);
/// assert_eq!(consumer.stats().dropped_frames, 0);
/// ```
pub struct LogRing<const N: usize> {
    queue: Queue<u8, N>,
    shared: Shared,
}

/// What the halves share.
struct Shared {
    open: AtomicBool,
    dropped_frames: AtomicU32,
    high_water_bytes: AtomicU32,
}

/// A [`LogRing`]'s counters since it was made.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct RingStats {
    /// Frames dropped while the ring was open because they didn't fit, saturating.
    pub dropped_frames: u32,
    /// The most bytes ever queued at once.
    pub high_water_bytes: u32,
    /// The bytes the ring holds.
    pub capacity_bytes: u32,
}

impl<const N: usize> LogRing<N> {
    /// An empty, closed ring.
    pub const fn new() -> Self {
        Self {
            queue: Queue::new(),
            shared: Shared {
                open: AtomicBool::new(false),
                dropped_frames: AtomicU32::new(0),
                high_water_bytes: AtomicU32::new(0),
            },
        }
    }

    /// The publisher's half and the writer's.
    pub fn split(&mut self) -> (LogProducer<'_>, LogConsumer<'_>) {
        let (producer, consumer) = self.queue.split();
        let shared = &self.shared;
        (
            LogProducer {
                queue: producer,
                shared,
            },
            LogConsumer {
                queue: consumer,
                shared,
            },
        )
    }
}

impl<const N: usize> Default for LogRing<N> {
    fn default() -> Self {
        Self::new()
    }
}

/// The publisher's half of a [`LogRing`]: each [`send`](LinkTx::send) pushes one frame.
pub struct LogProducer<'a> {
    queue: Producer<'a, u8>,
    shared: &'a Shared,
}

impl LinkTx for LogProducer<'_> {
    type Error = Infallible;

    /// Pushes a `0x00`, then `frame`, if the ring is open and has room for both; otherwise drops
    /// the frame, counting it if the ring is open. Never fails, never blocks.
    fn send(&mut self, frame: &[u8]) -> Result<(), Infallible> {
        if !self.shared.open.load(Ordering::Acquire) {
            return Ok(());
        }
        // Only the consumer frees room, so what is free now stays free while this pushes.
        let free = self.queue.capacity() - self.queue.len();
        if frame.len() + 1 > free {
            let dropped = &self.shared.dropped_frames;
            dropped.store(
                dropped.load(Ordering::Relaxed).saturating_add(1),
                Ordering::Relaxed,
            );
            return Ok(());
        }
        for &byte in core::iter::once(&0).chain(frame) {
            // Fits: room for the whole frame was checked above.
            let _ = self.queue.enqueue(byte);
        }
        let queued = u32::try_from(self.queue.len()).unwrap_or(u32::MAX);
        self.shared
            .high_water_bytes
            .fetch_max(queued, Ordering::Relaxed);
        Ok(())
    }
}

/// The writer's half of a [`LogRing`]: drains it, opens and closes it, and reads its counters.
pub struct LogConsumer<'a> {
    queue: Consumer<'a, u8>,
    shared: &'a Shared,
}

impl LogConsumer<'_> {
    /// Moves up to `out.len()` queued bytes into `out`, oldest first, and returns how many.
    pub fn read(&mut self, out: &mut [u8]) -> usize {
        let mut read = 0;
        for slot in out.iter_mut() {
            let Some(byte) = self.queue.dequeue() else {
                break;
            };
            *slot = byte;
            read += 1;
        }
        read
    }

    /// The bytes queued now.
    pub fn len(&self) -> usize {
        self.queue.len()
    }

    /// Whether nothing is queued.
    pub fn is_empty(&self) -> bool {
        self.queue.is_empty()
    }

    /// Takes frames from now on.
    pub fn open(&mut self) {
        self.shared.open.store(true, Ordering::Release);
    }

    /// Takes no more frames, and discards those queued: they belong to a log that has ended.
    pub fn close(&mut self) {
        self.shared.open.store(false, Ordering::Release);
        while self.queue.dequeue().is_some() {}
    }

    /// Whether the ring takes frames.
    pub fn is_open(&self) -> bool {
        self.shared.open.load(Ordering::Acquire)
    }

    /// The ring's counters.
    pub fn stats(&self) -> RingStats {
        RingStats {
            dropped_frames: self.shared.dropped_frames.load(Ordering::Relaxed),
            high_water_bytes: self.shared.high_water_bytes.load(Ordering::Relaxed),
            capacity_bytes: u32::try_from(self.queue.capacity()).unwrap_or(u32::MAX),
        }
    }
}
