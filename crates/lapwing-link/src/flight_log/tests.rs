use core::time::Duration;

use assert2::check;
use lapwing::{
    ActuatorCommand, Command, ControlOutput, FlightModeReport, Saturation, Setpoint,
    TelemetryPublisher, TelemetryRecord, VehicleState,
};

use super::*;
use crate::Record;
use crate::loopback::Loopback;
use crate::publisher::{LinkPublisher, LinkPublisherConfig};
use crate::{DecodeError, MAX_FRAME_LEN, PROTOCOL_VERSION, RecvMessage, StatusText};

/// One read frame: an entry, or why it didn't decode.
type Entry = Result<LogEntry, DecodeError>;

fn header() -> LogHeader {
    LogHeader::new("test 0123abcd", 1_765_000_000_000)
}

fn status(text: &str) -> Downlink {
    Downlink::Status(StatusText::try_from(text).expect("fits"))
}

/// A log of `messages` after [`header`], as bytes.
fn log_of(messages: &[Downlink]) -> Vec<u8> {
    let mut log = LogWriter::new(Vec::new(), &header()).expect("header written");
    for message in messages {
        log.write(message).expect("written");
    }
    log.into_inner()
}

/// `message` framed as another protocol version would: version byte, postcard payload, CRC,
/// COBS, delimiter.
fn frame_at_version(message: &Downlink, version: u8) -> Vec<u8> {
    let mut raw = vec![version];
    let mut payload = [0u8; MAX_FRAME_LEN];
    raw.extend_from_slice(postcard::to_slice(message, &mut payload).expect("serializes"));
    let crc = crc::Crc::<u16, crc::NoTable>::new(&crc::CRC_16_IBM_3740).checksum(&raw);
    raw.extend_from_slice(&crc.to_le_bytes());
    let mut frame = vec![0u8; cobs::max_encoding_length(raw.len()) + 1];
    let len = cobs::encode(&raw, &mut frame);
    frame.truncate(len + 1);
    frame[len] = 0;
    frame
}

/// The byte ranges of each non-empty frame in `log`, its trailing delimiter included.
fn frame_spans(log: &[u8]) -> Vec<core::ops::Range<usize>> {
    let mut start = 0;
    let mut spans = Vec::new();
    for (i, &byte) in log.iter().enumerate() {
        if byte == 0 {
            if i > start {
                spans.push(start..i + 1);
            }
            start = i + 1;
        }
    }
    spans
}

#[test]
fn reads_back_the_header_and_each_message_in_order() {
    let messages = [status("one"), status("two"), status("three")];
    let mut log = log_of(&messages);

    let entries: Vec<_> = frames(&mut log).collect();

    let mut expected = vec![Ok(LogEntry::Header(header()))];
    expected.extend(messages.into_iter().map(|m| Ok(LogEntry::Downlink(m))));
    check!(entries == expected);
}

/// Damage costs the frame it lands in, and reading resumes at the next: a flipped byte, a
/// write cut short at the end or mid-log, a zero-filled gap, a frame from another protocol
/// version.
#[test]
fn damage_loses_only_the_frame_it_hits() {
    let messages = [status("one"), status("two"), status("three")];
    let clean = log_of(&messages);
    let spans = frame_spans(&clean);
    let two = spans[2].clone();

    let mut flipped = clean.clone();
    flipped[two.start + 2] ^= 0x40;

    let mut cut_short = clean.clone();
    cut_short.truncate(spans[3].end - 3);

    // "two" loses its last bytes, delimiter included, and "three" follows.
    let mut torn = clean.clone();
    torn.drain(two.end - 3..two.end);

    let mut gap = clean.clone();
    gap.splice(two.start..two.start, [0u8; 512]);

    let mut other_version = clean.clone();
    other_version.splice(
        two.clone(),
        frame_at_version(&status("two"), PROTOCOL_VERSION + 1),
    );

    let one = Ok(LogEntry::Downlink(status("one")));
    let three = Ok(LogEntry::Downlink(status("three")));
    let first_two = [Ok(LogEntry::Header(header())), one.clone()];
    // (case, log, the entries after the header and "one")
    let cases: [(&str, Vec<u8>, Vec<Entry>); 5] = [
        (
            "flipped byte",
            flipped,
            vec![Err(DecodeError::Crc), three.clone()],
        ),
        (
            "cut short",
            cut_short,
            // Its COBS or its CRC fails, as the cut's bytes fall: either is the frame lost.
            vec![Ok(LogEntry::Downlink(status("two"))), Err(DecodeError::Crc)],
        ),
        (
            "torn mid-log",
            torn,
            vec![Err(DecodeError::Cobs), three.clone()],
        ),
        (
            "zero-filled gap",
            gap,
            vec![Ok(LogEntry::Downlink(status("two"))), three.clone()],
        ),
        (
            "other version",
            other_version,
            vec![
                Err(DecodeError::Version {
                    got: PROTOCOL_VERSION + 1,
                }),
                three,
            ],
        ),
    ];
    for (case, mut log, rest) in cases {
        let mut entries: Vec<_> = frames(&mut log).collect();
        if case == "cut short"
            && let Some(last @ Err(DecodeError::Cobs)) = entries.last_mut()
        {
            *last = Err(DecodeError::Crc);
        }
        check!(entries[..2] == first_two, "{case}");
        check!(entries[2..] == rest, "{case}");
    }
}

#[test]
fn empty_log_has_no_entries() {
    check!(frames(&mut []).next().is_none());
}

/// A writer name past the limit is cut at a character boundary, never mid-character.
#[test]
fn header_cuts_a_long_writer_name_at_a_character() {
    let ascii = "w".repeat(MAX_WRITER_LEN + 10);
    check!(LogHeader::new(&ascii, 0).writer.len() == MAX_WRITER_LEN);

    // 63 ASCII bytes, then a 2-byte character straddling the limit.
    let straddling = format!("{}é", "w".repeat(MAX_WRITER_LEN - 1));
    let header = LogHeader::new(&straddling, 0);
    check!(header.writer.as_str() == "w".repeat(MAX_WRITER_LEN - 1));
}

/// The link's records, saved by a log writer on the companion, read back as the records the
/// loop published at the record interval; dropping a frame shows as a tick gap.
#[test]
fn logs_the_records_the_loop_published_at_the_record_interval() {
    const DT: Duration = Duration::from_millis(10);
    const EVERY_TICKS: u32 = 5;
    let loopback = Loopback::<64>::new();
    let (fc, mut companion) = loopback.split();
    let config = LinkPublisherConfig {
        record_interval: Some(DT * EVERY_TICKS),
        ..LinkPublisherConfig::default()
    };
    let mut publisher = LinkPublisher::new(fc, config);
    let mut log = LogWriter::new(Vec::new(), &header()).expect("header written");

    let (command, setpoint, state) = (
        Command::default(),
        Setpoint::Attitude(Default::default()),
        VehicleState::default(),
    );
    let (control, actuators) = (ControlOutput::default(), ActuatorCommand::default());
    let mut published = Vec::new();
    for tick in 0..50 {
        let telemetry = TelemetryRecord {
            tick,
            time: DT * tick,
            dt: DT,
            elapsed: DT,
            armed: false,
            command: &command,
            setpoint: &setpoint,
            state: &state,
            control: &control,
            actuators: &actuators,
            saturation: Saturation::default(),
            failsafe: None,
            flight_mode: FlightModeReport::default(),
            wind: None,
            landed: None,
            estimator_health: None,
            crashed: false,
        };
        publisher.publish(&telemetry);
        published.push(Record::from(&telemetry));
        let mut buf = [0u8; MAX_FRAME_LEN];
        while let Ok(Some(message)) = companion.recv_message::<Downlink>(&mut buf) {
            log.write(&message).expect("written");
        }
    }

    let bytes = log.into_inner();
    let records = logged_records(&bytes);
    // The publisher sends the first tick's record, then one each interval after.
    let gaps: Vec<u32> = records
        .windows(2)
        .map(|pair| pair[1].tick - pair[0].tick)
        .collect();
    check!(
        gaps[1..].iter().all(|&gap| gap == EVERY_TICKS),
        "gaps {gaps:?}"
    );
    for record in &records {
        check!(*record == published[record.tick as usize]);
    }

    // A frame lost on the way shows as one gap of two intervals.
    let lost = records[3].tick;
    let mut dropped = Vec::new();
    for span in frame_spans(&bytes) {
        let mut frame = bytes[span.clone()].to_vec();
        let is_lost = matches!(
            Downlink::decode(&mut frame),
            Ok(Downlink::Record(Record { tick, .. })) if tick == lost
        );
        if !is_lost {
            dropped.extend_from_slice(&bytes[span]);
        }
    }
    let gaps: Vec<u32> = logged_records(&dropped)
        .windows(2)
        .map(|pair| pair[1].tick - pair[0].tick)
        .collect();
    check!(
        gaps.iter().filter(|&&gap| gap == 2 * EVERY_TICKS).count() == 1,
        "gaps {gaps:?}"
    );
}

/// The records among `log`'s frames.
fn logged_records(log: &[u8]) -> Vec<Record> {
    let mut log = log.to_vec();
    frames(&mut log)
        .filter_map(|entry| match entry {
            Ok(LogEntry::Downlink(Downlink::Record(record))) => Some(record),
            _ => None,
        })
        .collect()
}

/// [`encode_frame`] writes what [`LogWriter`] does: a delimiter, then the frame; a buffer too
/// small for either is refused.
#[test]
fn encode_frame_writes_a_delimiter_then_the_frame() {
    let message = status("armed");
    let mut frame = [0u8; MAX_LOG_FRAME_LEN];
    let len = encode_frame(&message, &mut frame).expect("fits");

    let header_len = LogWriter::new(Vec::new(), &header())
        .expect("header written")
        .into_inner()
        .len();
    let mut log = LogWriter::new(Vec::new(), &header()).expect("header written");
    log.write(&message).expect("written");
    check!(log.into_inner()[header_len..] == frame[..len]);

    check!(encode_frame(&message, &mut []) == Err(EncodeError::BufferTooSmall));
    check!(encode_frame(&message, &mut [0u8; 4]) == Err(EncodeError::BufferTooSmall));
}

/// The largest link frame and its delimiter fit [`MAX_LOG_FRAME_LEN`].
#[test]
fn a_log_frame_holds_the_largest_link_frame_and_its_delimiter() {
    check!(MAX_LOG_FRAME_LEN == MAX_FRAME_LEN + 1);
}
