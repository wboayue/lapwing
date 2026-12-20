//! Through pseudo-terminal pairs: the test plays the flight controller on the pair's main end, the
//! link opens the other end by path, as it would a USB-CDC port.

#![cfg(unix)]

use std::path::PathBuf;
use std::sync::{Mutex, PoisonError};
use std::time::Instant;

use assert2::{assert, check};
use serialport::TTYPort;

use super::*;
use crate::{Control, Downlink, MAX_FRAME_LEN, Message, Uplink, encode_vec};

/// Long enough for the I/O threads on a loaded machine; a passing test returns far sooner.
const DEADLINE: Duration = Duration::from_secs(10);
/// macOS can't set a pseudo-terminal's speed (`ENOTTY`); `serialport` leaves it alone at 0.
const BAUD: u32 = if cfg!(target_os = "macos") {
    0
} else {
    921_600
};

/// Held while a pair is made: on macOS, `TTYPort::pair` names the other end with libc's
/// `ptsname`, whose buffer is shared, so two tests pairing at once can fail to open one (16 of 90
/// runs failed, 0 of 180 with this held, #886).
static PAIRING: Mutex<()> = Mutex::new(());

/// A pseudo-terminal pair: the main end, and the path of the other end for the link to open.
/// The pair's own descriptor on that end closes here; the end stays up while the main end is
/// open.
fn pty() -> (TTYPort, String) {
    let pairing = PAIRING.lock().unwrap_or_else(PoisonError::into_inner);
    let (mut main, other) = TTYPort::pair().expect("pseudo-terminal pair");
    drop(pairing);
    main.set_timeout(Duration::from_millis(50))
        .expect("timeout set");
    let path = other.name().expect("named end");
    (main, path)
}

/// Opens the link at `path`.
fn open(path: &str) -> SerialLink {
    SerialLink::open(path, BAUD).expect("port opens")
}

/// Receives until `count` frames arrived, ignoring errors, or the deadline passes.
fn receive(rx: &mut SerialRx, count: usize) -> Vec<Vec<u8>> {
    let mut frames = Vec::new();
    let mut buf = [0u8; MAX_FRAME_LEN];
    let start = Instant::now();
    while frames.len() < count && start.elapsed() < DEADLINE {
        match rx.try_recv(&mut buf) {
            Ok(Some(len)) => frames.push(buf[..len].to_vec()),
            Ok(None) | Err(_) => thread::sleep(Duration::from_millis(1)),
        }
    }
    frames
}

/// Reads `main` until `len` bytes arrived or the deadline passes.
fn read_main(main: &mut TTYPort, len: usize) -> Vec<u8> {
    let mut bytes = Vec::new();
    let mut chunk = [0u8; 512];
    let start = Instant::now();
    while bytes.len() < len && start.elapsed() < DEADLINE {
        if let Ok(n) = main.read(&mut chunk) {
            bytes.extend_from_slice(&chunk[..n]);
        }
    }
    bytes
}

/// Reads `main` until `expected` appears in what it read, or the deadline passes.
fn read_main_until(main: &mut TTYPort, expected: &[u8]) -> bool {
    let mut bytes = Vec::new();
    let mut chunk = [0u8; 512];
    let start = Instant::now();
    while start.elapsed() < DEADLINE {
        if let Ok(n) = main.read(&mut chunk) {
            bytes.extend_from_slice(&chunk[..n]);
        }
        if bytes.windows(expected.len()).any(|w| w == expected) {
            return true;
        }
    }
    false
}

fn status(text: &str) -> Vec<u8> {
    encode_vec(&Downlink::Status(text.try_into().expect("fits")))
}

#[test]
fn frames_round_trip_through_a_pseudo_terminal() {
    let (mut main, path) = pty();
    let (mut rx, mut tx) = open(&path).into_halves();

    // From the flight controller: one frame split across writes, then two in one write.
    let frames = [status("first"), status("second"), status("third")];
    let (head, tail) = frames[0].split_at(4);
    main.write_all(head).expect("written");
    main.flush().expect("flushed");
    thread::sleep(Duration::from_millis(20));
    main.write_all(tail).expect("written");
    main.write_all(&frames[1..].concat()).expect("written");

    let mut received = receive(&mut rx, 3);
    check!(received == frames);
    check!(Downlink::decode(&mut received[0]) == Ok(Downlink::Status("first".try_into().unwrap())));

    // To the flight controller.
    let uplink = encode_vec(&Uplink::Control(Control::Arm(true)));
    tx.send(&uplink).expect("queued");
    check!(read_main(&mut main, uplink.len()) == uplink);
}

#[test]
fn link_is_both_halves() {
    let (mut main, path) = pty();
    let mut link = open(&path);
    let frame = status("whole");

    main.write_all(&frame).expect("written");
    let mut buf = [0u8; MAX_FRAME_LEN];
    let start = Instant::now();
    let mut received = None;
    while received.is_none() && start.elapsed() < DEADLINE {
        received = link.try_recv(&mut buf).expect("receives");
    }
    check!(received == Some(frame.len()));

    link.send(&frame).expect("queued");
    check!(read_main(&mut main, frame.len()) == frame);
}

#[test]
fn waiting_returns_once_a_frame_arrives_and_keeps_it_for_the_next_receive() {
    let (mut main, path) = pty();
    let (mut rx, _tx) = open(&path).into_halves();
    let frame = status("woken");

    // Nothing on the wire: the wait times out.
    check!(!rx.wait(Duration::from_millis(20)));

    let writer = thread::spawn(move || {
        thread::sleep(Duration::from_millis(50));
        main.write_all(&frame).expect("written");
        main
    });
    let start = Instant::now();
    check!(rx.wait(DEADLINE));
    // Woken by the frame, not the deadline.
    check!(start.elapsed() < DEADLINE / 2);
    // Waiting again doesn't take a second frame off the queue.
    check!(rx.wait(Duration::ZERO));

    let mut buf = [0u8; MAX_FRAME_LEN];
    let len = rx.try_recv(&mut buf).expect("receives");
    check!(len.map(|len| buf[..len].to_vec()) == Some(status("woken")));
    check!(rx.try_recv(&mut buf).expect("receives") == None);
    drop(writer.join());
}

#[test]
fn quiet_port_is_not_a_lost_port() {
    let (mut main, path) = pty();
    let (mut rx, _tx) = open(&path).into_halves();

    // Several read timeouts pass with nothing on the wire.
    let quiet_until = Instant::now() + 3 * IO_TIMEOUT;
    while Instant::now() < quiet_until {
        check!(rx.try_recv(&mut [0u8; MAX_FRAME_LEN]).is_ok());
        thread::sleep(Duration::from_millis(5));
    }

    let frame = status("after the quiet");
    main.write_all(&frame).expect("written");
    check!(receive(&mut rx, 1) == [frame]);
}

#[test]
fn writes_resume_once_the_other_end_reads_again() {
    // Nobody reads the main end until the writer's queue is full and its writes time out.
    let (mut main, path) = pty();
    let (_rx, mut tx) = open(&path).into_halves();
    let filler = vec![1u8; MAX_FRAME_LEN - 1];
    let start = Instant::now();
    while tx.send(&filler).is_ok() && start.elapsed() < DEADLINE {}
    // Past a write's timeout (0.1 s), so the writer's current write has failed.
    thread::sleep(Duration::from_millis(350));

    // Drain everything queued, then a new frame still gets through: a failed write while the
    // link is open doesn't stop the writer.
    let marker = status("still writing");
    let start = Instant::now();
    let mut seen = Vec::new();
    let mut chunk = [0u8; 4096];
    let mut sent = false;
    while start.elapsed() < DEADLINE && !seen.ends_with(&marker) {
        if let Ok(n) = main.read(&mut chunk) {
            seen.extend_from_slice(&chunk[..n]);
        }
        if !sent {
            sent = tx.send(&marker).is_ok();
        }
    }
    check!(seen.ends_with(&marker));
}

#[test]
fn receive_into_a_short_buffer_drops_the_frame() {
    let (mut main, path) = pty();
    let (mut rx, _tx) = open(&path).into_halves();
    let frames = [status("too long for the buffer"), status("ok")];
    main.write_all(&frames.concat()).expect("written");

    let mut short = [0u8; 4];
    let start = Instant::now();
    let error = loop {
        match rx.try_recv(&mut short) {
            Err(e) => break Some(e),
            Ok(_) if start.elapsed() > DEADLINE => break None,
            Ok(_) => thread::sleep(Duration::from_millis(1)),
        }
    };
    assert!(let Some(error) = error);
    check!(error.kind() == ErrorKind::InvalidInput);
    // Only that frame is lost.
    check!(receive(&mut rx, 1) == [frames[1].clone()]);
}

#[test]
fn dropping_the_link_closes_the_port_before_it_returns() {
    let (mut main, path) = pty();
    let (mut rx, tx) = open(&path).into_halves();
    // A frame through first: the reader is then waiting in a read, not yet started.
    let frame = status("ready");
    main.write_all(&frame).expect("main end writes");
    assert!(receive(&mut rx, 1) == vec![frame]);

    drop((rx, tx));

    // The port is opened exclusively, so it opens at once only if both threads closed it (#860).
    check!(SerialLink::open(&path, BAUD).is_ok());
}

#[test]
fn dropping_the_sender_writes_the_frames_already_queued() {
    let (mut main, path) = pty();
    let (_rx, mut tx) = open(&path).into_halves();
    let frames: Vec<Vec<u8>> = (0..3).map(|i| status(&format!("queued {i}"))).collect();
    for frame in &frames {
        tx.send(frame).expect("frame queues");
    }

    drop(tx);

    let expected = frames.concat();
    check!(read_main(&mut main, expected.len()) == expected);
}

#[test]
fn dropping_the_sender_with_nobody_reading_stops_at_the_first_failed_write() {
    // Nobody reads the main end: the terminal's buffer fills, then the writer's queue.
    let (_main, path) = pty();
    let (rx, mut tx) = open(&path).into_halves();
    let frame = vec![1u8; MAX_FRAME_LEN - 1];
    let start = Instant::now();
    while tx.send(&frame).is_ok() && start.elapsed() < DEADLINE {}

    let dropping = Instant::now();
    drop(tx);
    // A full queue written out would wait a timeout for each frame: 128 × 0.1 s.
    check!(dropping.elapsed() < Duration::from_secs(2));

    // The writer closed its port before the drop returned, so with the reader gone it reopens.
    drop(rx);
    check!(SerialLink::open(&path, BAUD).is_ok());
}

#[test]
fn opening_a_missing_port_fails() {
    check!(SerialLink::open("/dev/lapwing-no-such-port", BAUD).is_err());
}

#[test]
fn full_transmit_queue_refuses_frames() {
    // Nobody reads the main end: the terminal's buffer fills, then the writer's queue.
    let (_main, path) = pty();
    let (_rx, mut tx) = open(&path).into_halves();
    let frame = vec![1u8; MAX_FRAME_LEN - 1];

    let start = Instant::now();
    let refused = loop {
        match tx.send(&frame) {
            Err(e) => break Some(e),
            Ok(()) if start.elapsed() > DEADLINE => break None,
            Ok(()) => {}
        }
    };
    assert!(let Some(refused) = refused);
    check!(refused.kind() == ErrorKind::WouldBlock);
}

/// A symlink in the temp dir, unique to this test process and `name`.
fn symlink_path(name: &str) -> PathBuf {
    std::env::temp_dir().join(format!("lapwing-{}-{name}", std::process::id()))
}

#[test]
fn lost_port_is_reported_then_reopened() {
    let (main, first_path) = pty();
    let link_path = symlink_path("reopen");
    let _ = std::fs::remove_file(&link_path);
    std::os::unix::fs::symlink(&first_path, &link_path).expect("symlink");
    let (mut rx, mut tx) = open(link_path.to_str().expect("utf-8")).into_halves();

    // The flight controller goes away, and comes back at the same path.
    drop(main);
    let mut buf = [0u8; MAX_FRAME_LEN];
    let start = Instant::now();
    let mut lost = false;
    while !lost && start.elapsed() < DEADLINE {
        lost = rx.try_recv(&mut buf).is_err();
        thread::sleep(Duration::from_millis(1));
    }
    let (mut main, second_path) = pty();
    std::fs::remove_file(&link_path).expect("symlink removed");
    std::os::unix::fs::symlink(&second_path, &link_path).expect("symlink");

    check!(lost);
    let frame = status("back");
    check!(write_until_heard(&mut main, &mut rx, &frame));

    // The writer has the reopened port too. The frames written before the reopen met the
    // terminal's default settings, which echo input back to the main end: read past that echo
    // to the uplink.
    let uplink = encode_vec(&Uplink::Control(Control::Arm(false)));
    tx.send(&uplink).expect("queued");
    check!(read_main_until(&mut main, &uplink));

    let _ = std::fs::remove_file(&link_path);
}

#[test]
fn port_away_for_several_reopen_attempts_comes_back() {
    let (main, first_path) = pty();
    let link_path = symlink_path("away");
    let _ = std::fs::remove_file(&link_path);
    std::os::unix::fs::symlink(&first_path, &link_path).expect("symlink");
    let (mut rx, _tx) = open(link_path.to_str().expect("utf-8")).into_halves();

    // The port goes away, and nothing is at its path for three reopen attempts.
    drop(main);
    std::fs::remove_file(&link_path).expect("symlink removed");
    let mut buf = [0u8; MAX_FRAME_LEN];
    let mut errors = 0;
    let away_until = Instant::now() + Duration::from_millis(1_600);
    while Instant::now() < away_until {
        if rx.try_recv(&mut buf).is_err() {
            errors += 1;
        }
        thread::sleep(Duration::from_millis(5));
    }
    let (mut main, second_path) = pty();
    std::os::unix::fs::symlink(&second_path, &link_path).expect("symlink");

    // Reported once, however long it's away.
    check!(errors == 1);
    let frame = status("back again");
    check!(write_until_heard(&mut main, &mut rx, &frame));

    let _ = std::fs::remove_file(&link_path);
}

/// Writes `frame` to `main` until `rx` hears it whole, or the deadline passes. Until the link
/// reopens the port, writes fail (nothing holds it open), go nowhere, or meet the terminal's
/// default line discipline, which rewrites some bytes (carriage return to newline): only a write
/// after the link set the port raw arrives intact.
fn write_until_heard(main: &mut TTYPort, rx: &mut SerialRx, frame: &[u8]) -> bool {
    let start = Instant::now();
    while start.elapsed() < DEADLINE {
        let _ = main.write_all(frame);
        if receive_for(rx, Duration::from_millis(100))
            .iter()
            .any(|f| f == frame)
        {
            return true;
        }
    }
    false
}

/// Every frame received within `wait`.
fn receive_for(rx: &mut SerialRx, wait: Duration) -> Vec<Vec<u8>> {
    let mut frames = Vec::new();
    let mut buf = [0u8; MAX_FRAME_LEN];
    let start = Instant::now();
    while start.elapsed() < wait {
        match rx.try_recv(&mut buf) {
            Ok(Some(len)) => frames.push(buf[..len].to_vec()),
            Ok(None) | Err(_) => thread::sleep(Duration::from_millis(1)),
        }
    }
    frames
}

/// A frame past what a pseudo-terminal holds with nobody reading its main end, so the write
/// blocks in the kernel, past [`IO_TIMEOUT`]: on macOS any write from 2 KiB does (measured, #905),
/// on Linux one past the pair's 8 KiB buffer and the main end's 4 KiB (`pty_common_install`,
/// `N_TTY_BUF_SIZE`).
const STUCK_FRAME_LEN: usize = 64 * 1024;

/// Sends a frame the writer's write sticks on, nobody reading the main end, and waits until the
/// writer is in that write.
fn stick_writer(tx: &mut SerialTx) {
    tx.send(&vec![1u8; STUCK_FRAME_LEN]).expect("queued");
    thread::sleep(Duration::from_millis(300));
}

/// Whether `run`, on a thread of its own, returns within `limit`.
fn returns_within(run: impl FnOnce() + Send + 'static, limit: Duration) -> bool {
    let (done, finished) = mpsc::channel();
    thread::spawn(move || {
        run();
        let _ = done.send(());
    });
    finished.recv_timeout(limit).is_ok()
}

/// A drop that hangs on its thread is seen within this; a bounded one returns in about 1 s.
const DROP_LIMIT: Duration = Duration::from_secs(5);

#[test]
fn frames_reach_a_reopened_port_while_a_write_is_stuck_on_the_lost_one() {
    let (_lost_main, lost_path) = pty();
    let (_rx, mut tx) = open(&lost_path).into_halves();
    stick_writer(&mut tx);

    // The reader's reopen, onto another port.
    let (mut main, path) = pty();
    let port = open_port(&path, BAUD).expect("port opens");
    tx.transmit.install(port).expect("writer starts");

    let frame = status("to the reopened port");
    tx.send(&frame).expect("queued");
    check!(read_main(&mut main, frame.len()) == frame);
}

#[test]
fn a_retired_writer_writes_nothing_more() {
    let (mut lost_main, lost_path) = pty();
    let (_rx, mut tx) = open(&lost_path).into_halves();
    stick_writer(&mut tx);
    let queued = status("queued for the lost port");
    tx.send(&queued).expect("queued");

    let (_main, path) = pty();
    tx.transmit
        .install(open_port(&path, BAUD).expect("port opens"))
        .expect("writer starts");

    // The stuck write completes once the main end reads; the frame queued behind it stays.
    let mut written = read_main(&mut lost_main, STUCK_FRAME_LEN);
    let quiet_until = Instant::now() + Duration::from_millis(500);
    let mut chunk = [0u8; 512];
    while Instant::now() < quiet_until {
        if let Ok(n) = lost_main.read(&mut chunk) {
            written.extend_from_slice(&chunk[..n]);
        }
    }
    check!(written.len() == STUCK_FRAME_LEN);
}

#[test]
fn dropping_the_sender_returns_while_a_write_is_stuck() {
    let (_main, path) = pty();
    let (_rx, mut tx) = open(&path).into_halves();
    stick_writer(&mut tx);

    check!(returns_within(move || drop(tx), DROP_LIMIT));
}

/// Warnings logged by any test, for the ones checking a thread left running is reported.
static WARNINGS: Mutex<Vec<String>> = Mutex::new(Vec::new());

struct WarningLog;

impl log::Log for WarningLog {
    fn enabled(&self, metadata: &log::Metadata) -> bool {
        metadata.level() <= log::Level::Warn
    }

    fn log(&self, record: &log::Record) {
        if self.enabled(record.metadata()) {
            WARNINGS
                .lock()
                .unwrap_or_else(PoisonError::into_inner)
                .push(record.args().to_string());
        }
    }

    fn flush(&self) {}
}

/// Installs [`WarningLog`] as the process's logger, once.
fn capture_warnings() {
    static INSTALLED: std::sync::Once = std::sync::Once::new();
    INSTALLED.call_once(|| {
        log::set_logger(&WarningLog).expect("no other logger");
        log::set_max_level(log::LevelFilter::Warn);
    });
}

/// Whether a warning names `thread` as left running.
fn warned_left_running(thread: &str) -> bool {
    WARNINGS
        .lock()
        .unwrap_or_else(PoisonError::into_inner)
        .iter()
        .any(|warning| warning.contains(thread) && warning.contains("left with its port open"))
}

#[test]
fn a_writer_left_running_by_the_drop_is_logged() {
    capture_warnings();
    let (_main, path) = pty();
    let (_rx, mut tx) = open(&path).into_halves();
    stick_writer(&mut tx);

    drop(tx);

    check!(warned_left_running(&format!("serial-tx {path}")));
}

#[test]
fn the_reader_comes_back_on_a_reopened_port_while_the_retired_writer_is_stuck() {
    capture_warnings();
    let (lost_main, lost_path) = pty();
    let link_path = symlink_path("stuck-writer");
    let _ = std::fs::remove_file(&link_path);
    std::os::unix::fs::symlink(&lost_path, &link_path).expect("symlink");
    let link_path = link_path.to_str().expect("utf-8").to_owned();
    let (mut rx, mut tx) = open(&link_path).into_halves();

    // The writer sticks on a port of its own, whose main end stays open and unread, so the
    // write stays stuck when the reader's port goes away.
    let (_stuck_main, stuck_path) = pty();
    tx.transmit
        .install(open_port(&stuck_path, BAUD).expect("port opens"))
        .expect("writer starts");
    stick_writer(&mut tx);

    // The reader's port goes away and comes back at the same path; the reopen retires the
    // stuck writer.
    drop(lost_main);
    let mut buf = [0u8; MAX_FRAME_LEN];
    let start = Instant::now();
    let mut lost = false;
    while !lost && start.elapsed() < DEADLINE {
        lost = rx.try_recv(&mut buf).is_err();
        thread::sleep(Duration::from_millis(1));
    }
    assert!(lost);
    let (mut main, path) = pty();
    std::fs::remove_file(&link_path).expect("symlink removed");
    std::os::unix::fs::symlink(&path, &link_path).expect("symlink");

    // Back within a few reopen attempts, not held by the stuck writer.
    let frame = status("back with the writer stuck");
    let start = Instant::now();
    let mut heard = false;
    while !heard && start.elapsed() < Duration::from_secs(3) {
        let _ = main.write_all(&frame);
        heard = receive_for(&mut rx, Duration::from_millis(100))
            .iter()
            .any(|f| f == &frame);
    }
    check!(heard);
    check!(warned_left_running(&format!("serial-tx {link_path}")));

    let _ = std::fs::remove_file(&link_path);
}

/// A reopen that hangs, as an open of a macOS USB-CDC port can for about 100 s (#860).
fn hanging_open(_path: &str, _baud: u32) -> io::Result<Box<dyn SerialPort>> {
    thread::sleep(Duration::from_secs(60));
    Err(io::Error::other("hung open"))
}

#[test]
fn dropping_the_receiver_returns_while_the_reader_is_stuck() {
    let (main, path) = pty();
    let (mut rx, _tx) = SerialLink::open_with(&path, BAUD, hanging_open)
        .expect("port opens")
        .into_halves();

    // The port goes away; the reader's first reopen hangs.
    drop(main);
    let mut buf = [0u8; MAX_FRAME_LEN];
    let start = Instant::now();
    let mut lost = false;
    while !lost && start.elapsed() < DEADLINE {
        lost = rx.try_recv(&mut buf).is_err();
        thread::sleep(Duration::from_millis(1));
    }
    assert!(lost);
    thread::sleep(REOPEN_INTERVAL + Duration::from_millis(200));

    check!(returns_within(move || drop(rx), DROP_LIMIT));
}

#[test]
fn a_port_reopened_after_the_sender_dropped_is_closed() {
    let (_main, path) = pty();
    let (_rx, tx) = open(&path).into_halves();
    let transmit = Arc::clone(&tx.transmit);
    drop(tx);

    let (_other_main, other_path) = pty();
    transmit
        .install(open_port(&other_path, BAUD).expect("port opens"))
        .expect("installs");

    // Opened exclusively, so it opens again only if the reopened port was closed.
    check!(open_port(&other_path, BAUD).is_ok());
}
