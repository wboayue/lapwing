//! Serial transport (`serial` feature): frames over a serial port, such as a flight controller's
//! USB-CDC port (`/dev/ttyACM0` on Linux, `/dev/tty.usbmodem*` on macOS) or a UART adapter.
//!
//! ```no_run
//! use lapwing_link::serial::SerialLink;
//! use lapwing_link::{Downlink, MAX_FRAME_LEN, RecvMessage};
//!
//! // The companion's side: the flight controller on USB. CDC ignores the baud rate.
//! let (mut rx, _tx) = SerialLink::open("/dev/ttyACM0", 921_600)?.into_halves();
//! let mut buf = [0u8; MAX_FRAME_LEN];
//! while let Some(msg) = rx.recv_message::<Downlink>(&mut buf)? {
//!     // ...
//! }
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```

use std::borrow::ToOwned;
use std::boxed::Box;
use std::format;
use std::io::{self, ErrorKind, Read, Write};
use std::string::String;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{
    self, Receiver, RecvTimeoutError, Sender, SyncSender, TryRecvError, TrySendError,
};
use std::thread::{self, JoinHandle};
use std::time::Duration;
use std::vec::Vec;

use serialport::SerialPort;

#[cfg(doc)]
use crate::Link;
use crate::stream::FrameReader;
use crate::{LinkRx, LinkTx};

#[cfg(test)]
mod tests;

/// How long a blocking read or write waits before the I/O thread looks around: a read that
/// times out checks whether the link was dropped, a write that times out drops its frame.
const IO_TIMEOUT: Duration = Duration::from_millis(100);
/// How often a lost port is reopened.
const REOPEN_INTERVAL: Duration = Duration::from_millis(500);
/// Frames each direction holds between the link's halves and the I/O threads: over a second
/// of the flight controller's downlink at its default rates (heartbeat 5 Hz, state and output
/// 50 Hz each).
const QUEUE_FRAMES: usize = 128;
/// Bytes per blocking read.
const READ_CHUNK: usize = 1024;

/// A [`Link`] over a serial port, its blocking I/O in two threads so both halves stay
/// non-blocking: a reader thread cuts the byte stream into frames ([`FrameReader`]) and queues
/// them for [`SerialRx`], and a writer thread writes the frames [`SerialTx`] queues.
///
/// A port that goes away (the flight controller unplugged or rebooted) is reported once, as an
/// error from [`SerialRx`]'s next receive, then reopened at the same path every 0.5 s until
/// it's back; frames sent meanwhile are dropped. A queue that fills
/// (the other side stopped reading) drops frames: received ones silently, sent ones with a
/// [`WouldBlock`](ErrorKind::WouldBlock) error.
///
/// Dropping a half returns once its thread has stopped and closed its port, so a program that
/// drops the link before it exits never leaves the close to the exit. Dropping [`SerialRx`]
/// takes up to 0.1 s (a read's wait), or, while the reader waits to reopen a lost port, up to
/// 0.5 s, having opened the port once more if it came back meanwhile. Dropping [`SerialTx`]
/// writes the frames already queued, stopping at the first write that fails, so it takes up to
/// 0.1 s past those writes. On macOS, a process that exits with the port still open in its I/O
/// threads can leave a USB-CDC port where every later open waits about 100 s for that close,
/// and the device's replies stop arriving (#860).
#[derive(Debug)]
pub struct SerialLink {
    rx: SerialRx,
    tx: SerialTx,
}

impl SerialLink {
    /// Opens the serial port at `path` (8N1, no flow control) at `baud`, and starts its I/O
    /// threads. USB-CDC ignores `baud`; a UART runs at it.
    ///
    /// # Errors
    ///
    /// The port can't be opened or configured, or a thread can't be started.
    pub fn open(path: &str, baud: u32) -> io::Result<Self> {
        let port = open_port(path, baud)?;
        let writer_port = port.try_clone()?;
        let open = Arc::new(AtomicBool::new(true));
        let (frames_in, received) = mpsc::sync_channel(QUEUE_FRAMES);
        let (to_send, frames_out) = mpsc::sync_channel(QUEUE_FRAMES);
        let (new_ports, ports) = mpsc::channel();

        let reader = Reader {
            path: path.to_owned(),
            baud,
            frames: frames_in,
            ports: new_ports,
            open: Arc::clone(&open),
        };
        let reader = thread::Builder::new()
            .name(format!("serial-rx {path}"))
            .spawn(move || reader.run(port))?;
        let closing = Arc::new(AtomicBool::new(false));
        let writer_closing = Arc::clone(&closing);
        let writer = thread::Builder::new()
            .name(format!("serial-tx {path}"))
            .spawn(move || write_frames(writer_port, &frames_out, &ports, &writer_closing))?;

        Ok(Self {
            rx: SerialRx {
                frames: received,
                waited: None,
                open,
                reader: Some(reader),
            },
            tx: SerialTx {
                frames: Some(to_send),
                closing,
                writer: Some(writer),
            },
        })
    }

    /// The receiving and sending halves.
    pub fn into_halves(self) -> (SerialRx, SerialTx) {
        (self.rx, self.tx)
    }
}

/// Opens `path` at `baud` with [`IO_TIMEOUT`] on each read and write, and sets DTR: a USB-CDC
/// device such as the ARK FPV writes only while DTR says a program has the port open (opening a
/// tty sets it on Linux and macOS; this doesn't rely on that). A port without modem lines (a
/// pseudo-terminal) refuses DTR, which changes nothing.
fn open_port(path: &str, baud: u32) -> io::Result<Box<dyn SerialPort>> {
    let mut port = serialport::new(path, baud).timeout(IO_TIMEOUT).open()?;
    let _ = port.write_data_terminal_ready(true);
    Ok(port)
}

/// Receiving half of a [`SerialLink`].
#[derive(Debug)]
pub struct SerialRx {
    frames: Receiver<io::Result<Vec<u8>>>,
    /// The frame (or error) [`SerialRx::wait`] took off the queue, which the next receive
    /// returns first.
    waited: Option<io::Result<Vec<u8>>>,
    /// Cleared on drop, to stop the reader thread.
    open: Arc<AtomicBool>,
    /// Joined on drop, so the port is closed when the drop returns.
    reader: Option<JoinHandle<()>>,
}

/// Sending half of a [`SerialLink`].
#[derive(Debug)]
pub struct SerialTx {
    /// Dropped on drop (`None` only then), which ends the writer's queue.
    frames: Option<SyncSender<Vec<u8>>>,
    /// Set on drop: the writer stops at its first failed write.
    closing: Arc<AtomicBool>,
    /// Joined on drop, so the port is closed when the drop returns.
    writer: Option<JoinHandle<()>>,
}

impl SerialRx {
    /// Blocks until a frame (or a lost port's error) is ready to receive, or `timeout` passes;
    /// `true` if one is. A program that idles here, rather than polling [`try_recv`] in a busy
    /// loop, leaves its core free and still wakes as soon as the reader queues a frame. Returns
    /// at once, `true`, while a frame is already waiting.
    ///
    /// [`try_recv`]: LinkRx::try_recv
    pub fn wait(&mut self, timeout: Duration) -> bool {
        if self.waited.is_some() {
            return true;
        }
        match self.frames.recv_timeout(timeout) {
            Ok(frame) => {
                self.waited = Some(frame);
                true
            }
            Err(RecvTimeoutError::Timeout) => false,
            Err(RecvTimeoutError::Disconnected) => {
                self.waited = Some(Err(stopped("reader")));
                true
            }
        }
    }
}

impl Drop for SerialRx {
    fn drop(&mut self) {
        self.open.store(false, Ordering::Relaxed);
        if let Some(reader) = self.reader.take() {
            let _ = reader.join();
        }
    }
}

impl Drop for SerialTx {
    fn drop(&mut self) {
        self.closing.store(true, Ordering::Release);
        self.frames = None;
        if let Some(writer) = self.writer.take() {
            let _ = writer.join();
        }
    }
}

impl LinkRx for SerialRx {
    type Error = io::Error;

    /// The next frame the reader thread queued; an error once for each time the port was lost,
    /// or if `buf` can't hold the frame ([`InvalidInput`](ErrorKind::InvalidInput), the frame
    /// dropped).
    fn try_recv(&mut self, buf: &mut [u8]) -> Result<Option<usize>, Self::Error> {
        let next = match self.waited.take() {
            Some(frame) => Ok(frame),
            None => self.frames.try_recv(),
        };
        let frame = match next {
            Ok(frame) => frame?,
            Err(TryRecvError::Empty) => return Ok(None),
            Err(TryRecvError::Disconnected) => return Err(stopped("reader")),
        };
        let dest = buf.get_mut(..frame.len()).ok_or_else(|| {
            io::Error::new(
                ErrorKind::InvalidInput,
                "receive buffer too small for frame",
            )
        })?;
        dest.copy_from_slice(&frame);
        Ok(Some(frame.len()))
    }
}

impl LinkTx for SerialTx {
    type Error = io::Error;

    /// Queues `frame` for the writer thread. A full queue drops it with
    /// [`WouldBlock`](ErrorKind::WouldBlock).
    fn send(&mut self, frame: &[u8]) -> Result<(), Self::Error> {
        let frames = self
            .frames
            .as_ref()
            .unwrap_or_else(|| unreachable!("frames is None only inside drop"));
        match frames.try_send(frame.to_vec()) {
            Ok(()) => Ok(()),
            Err(TrySendError::Full(_)) => Err(io::Error::new(
                ErrorKind::WouldBlock,
                "serial transmit queue full",
            )),
            Err(TrySendError::Disconnected(_)) => Err(stopped("writer")),
        }
    }
}

/// An I/O thread is gone: it only stops on its half's drop, so this means it panicked.
fn stopped(thread: &str) -> io::Error {
    io::Error::new(ErrorKind::BrokenPipe, format!("serial {thread} stopped"))
}

impl LinkRx for SerialLink {
    type Error = io::Error;

    fn try_recv(&mut self, buf: &mut [u8]) -> Result<Option<usize>, Self::Error> {
        self.rx.try_recv(buf)
    }
}

impl LinkTx for SerialLink {
    type Error = io::Error;

    fn send(&mut self, frame: &[u8]) -> Result<(), Self::Error> {
        self.tx.send(frame)
    }
}

/// The reader thread's state: where to reopen the port, and where its frames and reopened
/// ports go.
struct Reader {
    path: String,
    baud: u32,
    frames: SyncSender<io::Result<Vec<u8>>>,
    /// Each reopened port's clone, for the writer thread.
    ports: Sender<Box<dyn SerialPort>>,
    open: Arc<AtomicBool>,
}

impl Reader {
    /// Reads `port` into frames until the link's [`SerialRx`] is dropped, reopening the port
    /// whenever it's lost.
    fn run(self, mut port: Box<dyn SerialPort>) {
        let mut reader = FrameReader::new();
        let mut chunk = [0u8; READ_CHUNK];
        while self.open.load(Ordering::Relaxed) {
            match port.read(&mut chunk) {
                Ok(len) => self.queue_frames(&mut reader, &chunk[..len]),
                Err(e) if e.kind() == ErrorKind::TimedOut => {}
                Err(e) => {
                    // A frame cut off by the loss can't complete; start the next one clean.
                    reader = FrameReader::new();
                    let _ = self.frames.try_send(Err(e));
                    let Some(reopened) = self.reopen() else {
                        return;
                    };
                    port = reopened;
                }
            }
        }
    }

    /// Queues every frame `bytes` completes, dropping those that find the queue full.
    fn queue_frames(&self, reader: &mut FrameReader, bytes: &[u8]) {
        for &byte in bytes {
            if let Some(frame) = reader.push(byte) {
                let _ = self.frames.try_send(Ok(frame.to_vec()));
            }
        }
    }

    /// Reopens the port every [`REOPEN_INTERVAL`] and hands a clone to the writer, or `None`
    /// once the link is dropped.
    fn reopen(&self) -> Option<Box<dyn SerialPort>> {
        while self.open.load(Ordering::Relaxed) {
            thread::sleep(REOPEN_INTERVAL);
            let Ok(port) = open_port(&self.path, self.baud) else {
                continue;
            };
            let Ok(clone) = port.try_clone() else {
                continue;
            };
            let _ = self.ports.send(clone);
            return Some(port);
        }
        None
    }
}

/// The writer thread: writes each queued frame to the latest port until the link's
/// [`SerialTx`] is dropped and the queue is empty. A write that fails drops its frame: it timed
/// out (nobody is reading), or the port is gone until the reader reopens it and hands the writer
/// the new one. Once `closing` is set, a failed write ends the thread, leaving the rest of the
/// queue: each would wait out its own timeout.
fn write_frames(
    mut port: Box<dyn SerialPort>,
    frames: &Receiver<Vec<u8>>,
    ports: &Receiver<Box<dyn SerialPort>>,
    closing: &AtomicBool,
) {
    for frame in frames {
        if let Some(reopened) = ports.try_iter().last() {
            port = reopened;
        }
        if port.write_all(&frame).is_err() && closing.load(Ordering::Acquire) {
            return;
        }
    }
}
