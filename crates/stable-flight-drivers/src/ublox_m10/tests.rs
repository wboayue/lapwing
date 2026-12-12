use std::cell::RefCell;
use std::collections::VecDeque;
use std::rc::Rc;
use std::vec;
use std::vec::Vec;

use assert2::check;
use embedded_io_async::{ErrorKind, ErrorType};
use stable_flight::estimation::GnssFix;

use super::*;
use crate::test_support::{Event, MockDelay, block_on, log};

// u-blox's key IDs, written out so a wrong one in the driver fails here.
const KEY_UART1_OUTPROT_UBX: u32 = 0x1074_0001;
const KEY_UART1_OUTPROT_NMEA: u32 = 0x1074_0002;
const KEY_MSGOUT_NAV_PVT_UART1: u32 = 0x2091_0007;
const KEY_RATE_MEAS: u32 = 0x3021_0001;
const KEY_RATE_NAV: u32 = 0x3021_0002;
const KEY_NAVSPG_DYNMODEL: u32 = 0x2011_0021;
const KEY_GPS_ENA: u32 = 0x1031_001F;
const KEY_GAL_ENA: u32 = 0x1031_0021;
const KEY_BDS_ENA: u32 = 0x1031_0022;
const KEY_GLO_ENA: u32 = 0x1031_0025;

#[derive(Debug, Clone, Copy, PartialEq, Eq, thiserror::Error)]
#[error("UART fault")]
struct UartFault;

impl embedded_io_async::Error for UartFault {
    fn kind(&self) -> ErrorKind {
        ErrorKind::Other
    }
}

/// What the receiver sends, one `read` per entry: bytes, or a fault. Empty: the stream ends.
type Script = Rc<RefCell<VecDeque<Result<Vec<u8>, UartFault>>>>;

struct MockRx(Script);

impl ErrorType for MockRx {
    type Error = UartFault;
}

impl Read for MockRx {
    async fn read(&mut self, buf: &mut [u8]) -> Result<usize, UartFault> {
        let Some(next) = self.0.borrow_mut().pop_front() else {
            return Ok(0);
        };
        let bytes = next?;
        let length = bytes.len().min(buf.len());
        buf[..length].copy_from_slice(&bytes[..length]);
        if length < bytes.len() {
            self.0.borrow_mut().push_front(Ok(bytes[length..].to_vec()));
        }
        Ok(length)
    }
}

/// Every byte written, and whether writes fail.
#[derive(Default)]
struct Sent {
    bytes: Vec<u8>,
    flushes: usize,
    fail: bool,
}

struct MockTx(Rc<RefCell<Sent>>);

impl ErrorType for MockTx {
    type Error = UartFault;
}

impl Write for MockTx {
    async fn write(&mut self, buf: &[u8]) -> Result<usize, UartFault> {
        let mut sent = self.0.borrow_mut();
        if sent.fail {
            return Err(UartFault);
        }
        sent.bytes.extend_from_slice(buf);
        Ok(buf.len())
    }

    async fn flush(&mut self) -> Result<(), UartFault> {
        self.0.borrow_mut().flushes += 1;
        Ok(())
    }
}

struct Harness {
    gnss: UbloxM10<MockRx, MockTx>,
    sent: Rc<RefCell<Sent>>,
}

/// A receiver whose UART delivers `reads`, one per `read` call.
fn receiver(reads: Vec<Result<Vec<u8>, UartFault>>) -> Harness {
    let script: Script = Rc::new(RefCell::new(reads.into()));
    let sent = Rc::new(RefCell::new(Sent::default()));
    Harness {
        gnss: UbloxM10::new(MockRx(script), MockTx(Rc::clone(&sent))),
        sent,
    }
}

/// A frame around `payload`, checksummed here.
fn frame(class: u8, id: u8, payload: &[u8]) -> Vec<u8> {
    let length = u16::try_from(payload.len()).expect("payload fits a frame");
    let mut bytes = vec![0xB5, 0x62, class, id];
    bytes.extend_from_slice(&length.to_le_bytes());
    bytes.extend_from_slice(payload);
    let (mut ck_a, mut ck_b) = (0u8, 0u8);
    for &byte in &bytes[2..] {
        ck_a = ck_a.wrapping_add(byte);
        ck_b = ck_b.wrapping_add(ck_a);
    }
    bytes.extend_from_slice(&[ck_a, ck_b]);
    bytes
}

fn ack_valset() -> Vec<u8> {
    frame(0x05, 0x01, &[0x06, 0x8A])
}

fn nak_valset() -> Vec<u8> {
    frame(0x05, 0x00, &[0x06, 0x8A])
}

/// A 3D NAV-PVT with `num_sv` satellites, the rest zero.
fn nav_pvt(num_sv: u8) -> Vec<u8> {
    let mut payload = [0u8; 92];
    payload[20] = 3; // fixType: 3D
    payload[21] = 1; // flags: gnssFixOK
    payload[23] = num_sv;
    frame(0x01, 0x07, &payload)
}

/// A key and its value's bytes.
type Item = (u32, Vec<u8>);
/// A CFG-VALSET's layers and items.
type Valset = (u8, Vec<Item>);

/// The CFG-VALSET frames in `bytes`.
fn valsets(bytes: &[u8]) -> Vec<Valset> {
    let mut frames = Vec::new();
    let mut at = 0;
    while at < bytes.len() {
        check!(bytes[at..at + 4] == [0xB5, 0x62, 0x06, 0x8A]);
        let length = usize::from(u16::from_le_bytes([bytes[at + 4], bytes[at + 5]]));
        let payload = &bytes[at + 6..at + 6 + length];
        check!(payload[0] == 0, "version");
        let mut items = Vec::new();
        let mut i = 4;
        while i < payload.len() {
            let key =
                u32::from_le_bytes([payload[i], payload[i + 1], payload[i + 2], payload[i + 3]]);
            let width = match (key >> 28) & 0b111 {
                1 | 2 => 1,
                3 => 2,
                4 => 4,
                size => panic!("unexpected size {size}"),
            };
            items.push((key, payload[i + 4..i + 4 + width].to_vec()));
            i += 4 + width;
        }
        frames.push((payload[1], items));
        at += 6 + length + 2;
    }
    frames
}

#[test]
fn configures_ubx_output_rate_and_constellations_in_ram() {
    let log = log();
    let mut harness = receiver(vec![Ok(ack_valset()), Ok(ack_valset())]);

    block_on(
        harness
            .gnss
            .configure(&Config::default(), &mut MockDelay(log.clone())),
    )
    .expect("configures");

    let sent = harness.sent.borrow();
    const RAM: u8 = 0x01;
    check!(
        valsets(&sent.bytes)
            == [
                (
                    RAM,
                    vec![
                        (KEY_UART1_OUTPROT_UBX, vec![1]),
                        (KEY_UART1_OUTPROT_NMEA, vec![0]),
                        (KEY_MSGOUT_NAV_PVT_UART1, vec![1]),
                        (KEY_RATE_MEAS, vec![200, 0]),
                        (KEY_RATE_NAV, vec![1, 0]),
                        (KEY_NAVSPG_DYNMODEL, vec![8]),
                    ]
                ),
                (
                    RAM,
                    vec![
                        (KEY_GPS_ENA, vec![1]),
                        (KEY_GAL_ENA, vec![1]),
                        (KEY_BDS_ENA, vec![1]),
                        (KEY_GLO_ENA, vec![0]),
                    ]
                ),
            ]
    );
    check!(sent.flushes == 2);
    // The GNSS subsystem's restart after the signal change.
    check!(*log.borrow() == [Event::DelayUs(500_000)]);
}

#[test]
fn encodes_each_config_field() {
    // (dynamic model, its value)
    let models = [
        (DynamicModel::Airborne1g, 6),
        (DynamicModel::Airborne2g, 7),
        (DynamicModel::Airborne4g, 8),
    ];
    for (model, expected) in models {
        let config = Config {
            measurement_interval_ms: 125,
            dynamic_model: model,
            constellations: Constellations {
                gps: false,
                galileo: true,
                beidou: false,
                glonass: true,
            },
        };
        let mut harness = receiver(vec![Ok(ack_valset()), Ok(ack_valset())]);
        block_on(harness.gnss.configure(&config, &mut MockDelay(log()))).expect("configures");

        let frames = valsets(&harness.sent.borrow().bytes);
        check!(frames[0].1[3] == (KEY_RATE_MEAS, vec![125, 0]), "{model:?}");
        check!(
            frames[0].1[5] == (KEY_NAVSPG_DYNMODEL, vec![expected]),
            "{model:?}"
        );
        let enabled: Vec<u8> = frames[1].1.iter().map(|(_, value)| value[0]).collect();
        check!(enabled == [0, 1, 0, 1], "{model:?}");
    }
}

#[test]
fn defaults_are_five_hz_airborne_without_glonass() {
    check!(
        Config::default()
            == Config {
                measurement_interval_ms: 200,
                dynamic_model: DynamicModel::Airborne4g,
                constellations: Constellations {
                    gps: true,
                    galileo: true,
                    beidou: true,
                    glonass: false,
                },
            }
    );
}

#[test]
fn waits_for_its_own_acknowledgement() {
    // NMEA still flowing, a NAV-PVT, and an ACK for another message come before it.
    let other_ack = frame(0x05, 0x01, &[0x06, 0x8B]);
    let other_nak = frame(0x05, 0x00, &[0x06, 0x01]);
    let nmea = b"$GNRMC,,V,,,,,,,,,,N,V*37\r\n".to_vec();
    let mut harness = receiver(vec![
        Ok(nmea),
        Ok(nav_pvt(9)),
        Ok(other_ack),
        Ok(other_nak),
        Ok(ack_valset()),
        Ok(ack_valset()),
    ]);

    let result = block_on(
        harness
            .gnss
            .configure(&Config::default(), &mut MockDelay(log())),
    );

    check!(result == Ok(()));
    check!(valsets(&harness.sent.borrow().bytes).len() == 2);
}

#[test]
fn a_refused_configuration_stops_there() {
    // (replies, VALSETs sent, delayed)
    let rows = [
        ("output refused", vec![nak_valset()], 1, false),
        (
            "signals refused",
            vec![ack_valset(), nak_valset()],
            2,
            false,
        ),
    ];
    for (name, replies, sent, delayed) in rows {
        let log = log();
        let mut harness = receiver(replies.into_iter().map(Ok).collect());
        let result = block_on(
            harness
                .gnss
                .configure(&Config::default(), &mut MockDelay(log.clone())),
        );
        check!(result == Err(Error::Rejected), "{name}");
        check!(
            valsets(&harness.sent.borrow().bytes).len() == sent,
            "{name}"
        );
        check!(log.borrow().is_empty() != delayed, "{name}");
    }
}

#[test]
fn skips_faults_from_a_line_caught_mid_byte() {
    // (faults before the two acknowledgements, result)
    let rows = [
        ("one fault", 1, Ok(())),
        ("two faults", 2, Ok(())),
        ("three faults: a wrong baud", 3, Err(Error::Uart(UartFault))),
    ];
    for (name, faults, expected) in rows {
        let mut reads = vec![Err(UartFault); faults];
        reads.extend([Ok(ack_valset()), Ok(ack_valset())]);
        let mut harness = receiver(reads);
        let result = block_on(
            harness
                .gnss
                .configure(&Config::default(), &mut MockDelay(log())),
        );
        check!(result == expected, "{name}");
    }
}

#[test]
fn reports_every_fault_after_the_first_frame() {
    let mut harness = receiver(vec![Ok(nav_pvt(8)), Err(UartFault), Ok(nav_pvt(9))]);
    check!(block_on(harness.gnss.next_fix()).is_ok());
    check!(block_on(harness.gnss.next_fix()) == Err(Error::Uart(UartFault)));
}

#[test]
fn reports_uart_faults_and_a_closed_stream() {
    let rows = [
        (
            "read faults past the skipped ones",
            vec![Err(UartFault); 3],
            false,
            Error::Uart(UartFault),
        ),
        ("closed before the ack", vec![], false, Error::Closed),
        (
            "write fault",
            vec![Ok(ack_valset())],
            true,
            Error::Uart(UartFault),
        ),
    ];
    for (name, reads, write_fails, expected) in rows {
        let mut harness = receiver(reads);
        harness.sent.borrow_mut().fail = write_fails;
        let result = block_on(
            harness
                .gnss
                .configure(&Config::default(), &mut MockDelay(log())),
        );
        check!(result == Err(expected), "{name}");
    }
}

#[test]
fn next_fix_skips_other_frames() {
    let mut harness = receiver(vec![
        Ok(ack_valset()),
        Ok(frame(0x01, 0x35, &[0; 8])),
        Ok(nav_pvt(11)),
        Ok(nav_pvt(12)),
    ]);

    let first = block_on(harness.gnss.next_fix()).expect("a fix");
    let second = block_on(harness.gnss.next_fix()).expect("a fix");

    check!(first.sample.satellites == 11);
    check!(first.sample.fix == GnssFix::Fix3d);
    check!(second.sample.satellites == 12);
    check!(harness.gnss.parser_stats().frames == 4);
}

#[test]
fn a_fix_split_across_reads_arrives_whole() {
    let bytes = nav_pvt(7);
    let reads = bytes.chunks(5).map(|chunk| Ok(chunk.to_vec())).collect();
    let mut harness = receiver(reads);

    let fix = block_on(harness.gnss.next_fix()).expect("a fix");

    check!(fix.sample.satellites == 7);
}

#[test]
fn reads_past_one_chunk() {
    // Three fixes in one read longer than the driver's chunk.
    let bytes = [nav_pvt(1), nav_pvt(2), nav_pvt(3)].concat();
    check!(bytes.len() > CHUNK_BYTES);
    let mut harness = receiver(vec![Ok(bytes)]);

    let satellites: Vec<u8> = (0..3)
        .map(|_| {
            block_on(harness.gnss.next_fix())
                .expect("a fix")
                .sample
                .satellites
        })
        .collect();

    check!(satellites == [1, 2, 3]);
}

#[test]
fn next_fix_reports_a_closed_stream_and_a_fault() {
    let mut closed = receiver(vec![Ok(ack_valset())]);
    check!(block_on(closed.gnss.next_fix()) == Err(Error::Closed));

    let mut faulty = receiver(vec![Err(UartFault); 3]);
    check!(block_on(faulty.gnss.next_fix()) == Err(Error::Uart(UartFault)));
}

#[test]
fn counts_corrupt_frames() {
    let mut corrupt = nav_pvt(5);
    corrupt[40] ^= 0xFF;
    let mut harness = receiver(vec![Ok(corrupt), Ok(nav_pvt(6))]);

    let fix = block_on(harness.gnss.next_fix()).expect("a fix");

    check!(fix.sample.satellites == 6);
    check!(harness.gnss.parser_stats().checksum_errors == 1);
}
