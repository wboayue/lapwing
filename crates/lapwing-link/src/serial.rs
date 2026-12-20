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
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Receiver, RecvTimeoutError, SyncSender, TryRecvError, TrySendError};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};
use std::vec::Vec;

use serialport::SerialPort;

#[cfg(doc)]
use crate::Link;
use crate::stream::FrameReader;
use crate::{LinkRx, LinkTx};

#[cfg(test)]
mod tests;

/// How long a read waits for bytes, or a write for the port to take any, before the I/O thread
/// looks around: a read that times out checks whether the link was dropped, a write that times
/// out drops its frame. It doesn't bound a write the port has started taking, nor a close.
const IO_TIMEOUT: Duration = Duration::from_millis(100);
/// How often a lost port is reopened.
const REOPEN_INTERVAL: Duration = Duration::from_millis(500);
/// Frames each direction holds between the link's halves and the I/O threads: over a second
/// of the flight controller's downlink at its default rates (heartbeat 5 Hz, state and output
/// 50 Hz each).
const QUEUE_FRAMES: usize = 128;
/// Bytes per blocking read.
const READ_CHUNK: usize = 1024;
/// How long dropping a half waits for its thread to stop before leaving it running: past a
/// read's or a write's wait (0.1 s) and a reopen's (0.5 s), and far short of a close stuck on a
/// lost USB-CDC device, which outlasted 3 min on macOS
/// (`docs/findings/macos-usb-cdc-close-after-reboot.md`).
const DROP_TIMEOUT: Duration = Duration::from_secs(1);
/// How long a reopen waits for the retired writer to stop before leaving it running: past one
/// write's wait (0.1 s), which a writer failing on the lost port finishes within.
const RETIRE_TIMEOUT: Duration = Duration::from_millis(200);
/// How often a drop or a reopen checks whether a thread has stopped.
const JOIN_POLL_INTERVAL: Duration = Duration::from_millis(5);

/// A [`Link`] over a serial port, its blocking I/O in threads so both halves stay non-blocking:
/// a reader thread cuts the byte stream into frames ([`FrameReader`]) and queues them for
/// [`SerialRx`], and a writer thread writes the frames [`SerialTx`] queues.
///
/// A port that goes away (the flight controller unplugged or rebooted) is reported once, as an
/// error from [`SerialRx`]'s next receive, then reopened at the same path every 0.5 s until it's
/// back. Each reopen starts a fresh writer thread and queue on the new port and retires the old
/// writer, which writes nothing more: frames sent while the port was away, or still queued for it,
/// are dropped. A retired writer stuck in a call on the lost port (on macOS, the close of a USB-CDC
/// port that rebooted, #905) is left to return on its own, holding its thread and descriptor until
/// then or the process exits (logged as a warning); sends go to the new port meanwhile. A queue
/// that fills (the other side stopped reading) drops frames: received ones silently, sent ones with
/// a [`WouldBlock`](ErrorKind::WouldBlock) error.
///
/// Dropping a half returns once its thread has stopped and closed its port, or after 1 s,
/// leaving a thread stuck in the kernel running. So a program that drops the link before it
/// exits leaves a close to the exit only when that close is stuck. Dropping [`SerialRx`] takes
/// up to 0.1 s (a read's wait), or, while the reader waits to reopen a lost port, up to 0.5 s,
/// having opened the port once more if it came back meanwhile. Dropping [`SerialTx`] writes the
/// frames already queued, stopping at the first write that fails or at 1 s. On macOS, a process
/// that exits with the port still open in its I/O threads can leave a USB-CDC port where every
/// later open waits about 100 s for that close, and the device's replies stop arriving (#860).
#[derive(Debug)]
pub struct SerialLink {
    rx: SerialRx,
    tx: SerialTx,
}

/// Opens a port: [`open_port`], or a test's stand-in for a reopen.
type OpenPort = fn(&str, u32) -> io::Result<Box<dyn SerialPort>>;

impl SerialLink {
    /// Opens the serial port at `path` (8N1, no flow control) at `baud`, and starts its I/O
    /// threads. USB-CDC ignores `baud`; a UART runs at it.
    ///
    /// # Errors
    ///
    /// The port can't be opened or configured, or a thread can't be started.
    pub fn open(path: &str, baud: u32) -> io::Result<Self> {
        Self::open_with(path, baud, open_port)
    }

    /// [`open`](Self::open), reopening a lost port with `reopen_port`.
    fn open_with(path: &str, baud: u32, reopen_port: OpenPort) -> io::Result<Self> {
        let port = open_port(path, baud)?;
        let transmit = Arc::new(Transmit::new(path));
        transmit.install(port.try_clone()?)?;
        let open = Arc::new(AtomicBool::new(true));
        let (frames_in, received) = mpsc::sync_channel(QUEUE_FRAMES);

        let reader = Reader {
            path: path.to_owned(),
            baud,
            reopen_port,
            frames: frames_in,
            transmit: Arc::clone(&transmit),
            open: Arc::clone(&open),
        };
        let reader = thread::Builder::new()
            .name(format!("serial-rx {path}"))
            .spawn(move || reader.run(port))?;

        Ok(Self {
            rx: SerialRx {
                frames: received,
                waited: None,
                open,
                reader: Some(reader),
            },
            tx: SerialTx { transmit },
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
    /// Joined on drop (for up to [`DROP_TIMEOUT`]), so the port is closed when the drop returns.
    reader: Option<JoinHandle<()>>,
}

/// Sending half of a [`SerialLink`].
#[derive(Debug)]
pub struct SerialTx {
    /// The current writer and its queue, which the reader replaces at each reopen.
    transmit: Arc<Transmit>,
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
            join_or_leave(reader, DROP_TIMEOUT);
        }
    }
}

impl Drop for SerialTx {
    fn drop(&mut self) {
        if let Some(writer) = self.transmit.close() {
            join_or_leave(writer, DROP_TIMEOUT);
        }
    }
}

/// Joins `thread` if it stops within `timeout`; otherwise leaves it running, detached, with a
/// warning: it holds its port until its call returns or the process exits.
fn join_or_leave(thread: JoinHandle<()>, timeout: Duration) {
    let deadline = Instant::now() + timeout;
    while !thread.is_finished() {
        if Instant::now() >= deadline {
            warn_left_running(&thread, timeout);
            return;
        }
        thread::sleep(JOIN_POLL_INTERVAL);
    }
    let _ = thread.join();
}

/// Warns that `thread` didn't stop within `waited` and is left running with its port open.
fn warn_left_running(thread: &JoinHandle<()>, waited: Duration) {
    log::warn!(
        "{} still running after {} ms, left with its port open until its call returns",
        thread.thread().name().unwrap_or("serial thread"),
        waited.as_millis()
    );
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

    /// Queues `frame` for the current writer thread. A full queue drops it with
    /// [`WouldBlock`](ErrorKind::WouldBlock).
    fn send(&mut self, frame: &[u8]) -> Result<(), Self::Error> {
        self.transmit.send(frame)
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

/// The writer side, shared by [`SerialTx`] and the reader thread: the current writer thread and
/// its queue, which each reopen replaces.
#[derive(Debug)]
struct Transmit {
    /// The port's path, naming the writer threads.
    path: String,
    /// Set by [`SerialTx`]'s drop: the writer stops at its first failed write.
    closing: Arc<AtomicBool>,
    state: Mutex<TransmitState>,
}

#[derive(Debug)]
struct TransmitState {
    /// The current writer's queue: `None` before the first writer starts.
    frames: Option<SyncSender<Vec<u8>>>,
    /// The current writer.
    writer: Option<Writer>,
    /// Set by [`SerialTx`]'s drop: a port reopened after it is closed, not written.
    closed: bool,
}

/// A writer thread, and the flag that retires it.
#[derive(Debug)]
struct Writer {
    thread: JoinHandle<()>,
    retired: Arc<AtomicBool>,
}

impl Transmit {
    fn new(path: &str) -> Self {
        Self {
            path: path.to_owned(),
            closing: Arc::new(AtomicBool::new(false)),
            state: Mutex::new(TransmitState {
                frames: None,
                writer: None,
                closed: false,
            }),
        }
    }

    /// Queues `frame` for the current writer. A full queue drops it with
    /// [`WouldBlock`](ErrorKind::WouldBlock).
    fn send(&self, frame: &[u8]) -> io::Result<()> {
        let state = self.lock();
        let frames = state.frames.as_ref().unwrap_or_else(|| {
            unreachable!("SerialLink::open starts a writer before it returns the SerialTx")
        });
        match frames.try_send(frame.to_vec()) {
            Ok(()) => Ok(()),
            Err(TrySendError::Full(_)) => Err(io::Error::new(
                ErrorKind::WouldBlock,
                "serial transmit queue full",
            )),
            Err(TrySendError::Disconnected(_)) => Err(stopped("writer")),
        }
    }

    /// Starts a writer on `port` with a fresh queue, and retires the writer before it, dropping
    /// the frames still in its queue: a writer stuck on a lost port never holds up the new one.
    /// Returns the retired writer's thread, if there was one. Once [`SerialTx`] is dropped,
    /// closes `port` instead.
    ///
    /// # Errors
    ///
    /// The writer thread can't be started; the current writer stays.
    fn install(&self, port: Box<dyn SerialPort>) -> io::Result<Option<JoinHandle<()>>> {
        let mut state = self.lock();
        if state.closed {
            drop(state);
            drop(port);
            return Ok(None);
        }
        let (frames, queue) = mpsc::sync_channel(QUEUE_FRAMES);
        let retired = Arc::new(AtomicBool::new(false));
        let writer_retired = Arc::clone(&retired);
        let closing = Arc::clone(&self.closing);
        let thread = thread::Builder::new()
            .name(format!("serial-tx {}", self.path))
            .spawn(move || write_frames(port, &queue, &writer_retired, &closing))?;
        state.frames = Some(frames);
        let Some(old) = state.writer.replace(Writer { thread, retired }) else {
            return Ok(None);
        };
        // Its queue's sender is gone, so an idle writer returns at once and a stuck one once its
        // call does, writing nothing more.
        old.retired.store(true, Ordering::Release);
        Ok(Some(old.thread))
    }

    /// Ends the current writer's queue, for [`SerialTx`]'s drop; the writer thread, to join.
    fn close(&self) -> Option<JoinHandle<()>> {
        let mut state = self.lock();
        self.closing.store(true, Ordering::Release);
        state.closed = true;
        state.frames = None;
        state.writer.take().map(|writer| writer.thread)
    }

    /// The state, even if a thread panicked holding it: no update leaves it half done.
    fn lock(&self) -> MutexGuard<'_, TransmitState> {
        self.state.lock().unwrap_or_else(PoisonError::into_inner)
    }
}

/// The reader thread's state: where to reopen the port, where its frames go, and the writer side
/// that gets each reopened port.
struct Reader {
    path: String,
    baud: u32,
    reopen_port: OpenPort,
    frames: SyncSender<io::Result<Vec<u8>>>,
    transmit: Arc<Transmit>,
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
                    // Closed while the writer still holds its clone, so the last close, which
                    // can wait on the lost device, falls to the writer the reopen retires.
                    drop(port);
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

    /// Reopens the port every [`REOPEN_INTERVAL`] and starts a writer on a clone of it, or
    /// `None` once the link is dropped.
    fn reopen(&self) -> Option<Box<dyn SerialPort>> {
        while self.open.load(Ordering::Relaxed) {
            thread::sleep(REOPEN_INTERVAL);
            let Ok(port) = (self.reopen_port)(&self.path, self.baud) else {
                continue;
            };
            let Ok(clone) = port.try_clone() else {
                continue;
            };
            let Ok(retired) = self.transmit.install(clone) else {
                continue;
            };
            if let Some(retired) = retired {
                join_or_leave(retired, RETIRE_TIMEOUT);
            }
            return Some(port);
        }
        None
    }
}

/// A writer thread: writes each queued frame to its one port until the queue ends (the writer
/// retired, or [`SerialTx`] dropped and the queue empty), then closes the port. A write that
/// fails drops its frame: it timed out (nobody is reading), or the port is gone until the reader
/// reopens it and starts the next writer. A retired writer writes nothing more. Once `closing`
/// is set, a failed write ends the thread, leaving the rest of the queue: each would wait out
/// its own timeout.
fn write_frames(
    mut port: Box<dyn SerialPort>,
    frames: &Receiver<Vec<u8>>,
    retired: &AtomicBool,
    closing: &AtomicBool,
) {
    for frame in frames {
        if retired.load(Ordering::Acquire) {
            return;
        }
        if port.write_all(&frame).is_err() && closing.load(Ordering::Acquire) {
            return;
        }
    }
}
