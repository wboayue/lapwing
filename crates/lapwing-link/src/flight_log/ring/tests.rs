use assert2::check;

use super::*;
use crate::flight_log::{LogEntry, LogHeader, encode_frame, frames};
use crate::{Downlink, MAX_FRAME_LEN, Message, SendMessage, StatusText};

fn status(text: &str) -> Downlink {
    Downlink::Status(StatusText::try_from(text).expect("fits"))
}

/// `message`'s link frame, no delimiter.
fn frame_of(message: &Downlink) -> Vec<u8> {
    let mut frame = [0u8; MAX_FRAME_LEN];
    let len = message.encode(&mut frame).expect("fits");
    frame[..len].to_vec()
}

/// Everything queued in `consumer`.
fn drain(consumer: &mut LogConsumer<'_>) -> Vec<u8> {
    let mut out = vec![0u8; consumer.len()];
    let read = consumer.read(&mut out);
    out.truncate(read);
    out
}

/// A pushed frame drains as the delimiter, then the frame: [`encode_frame`]'s bytes.
#[test]
fn a_frame_drains_as_encode_frame_writes_it() {
    let mut ring = LogRing::<256>::new();
    let (mut producer, mut consumer) = ring.split();
    consumer.open();
    let message = status("armed");

    producer
        .send_message(&message, &mut [0u8; MAX_FRAME_LEN])
        .expect("infallible");

    let mut expected = [0u8; MAX_FRAME_LEN + 1];
    let len = encode_frame(&message, &mut expected).expect("fits");
    check!(drain(&mut consumer) == expected[..len]);
}

/// A frame that doesn't fit is dropped whole and counted, the frames before it kept; one that
/// fits exactly goes in.
#[test]
fn drops_the_newest_frame_that_does_not_fit_and_counts_it() {
    let frame = frame_of(&status("a frame"));
    // Room for exactly two frames and their delimiters.
    let capacity = 2 * (frame.len() + 1);
    let mut ring = LogRing::<64>::new();
    let (mut producer, mut consumer) = ring.split();
    assert!(consumer.stats().capacity_bytes as usize >= capacity);
    // Fill the rest so exactly `capacity` bytes are free.
    consumer.open();
    let filler = 63 - capacity - 1;
    producer.send(&vec![1u8; filler]).expect("infallible");
    check!(consumer.len() == filler + 1);

    for _ in 0..3 {
        producer.send(&frame).expect("infallible");
    }

    check!(consumer.len() == 63, "two frames in, the ring full");
    check!(consumer.stats().dropped_frames == 1);
    let drained = drain(&mut consumer);
    let mut expected = vec![0u8];
    expected.extend(vec![1u8; filler]);
    for _ in 0..2 {
        expected.push(0);
        expected.extend(&frame);
    }
    check!(drained == expected, "the third frame dropped, nothing torn");
}

/// Frames pushed and drained past the end of the ring's storage come out whole and in order.
#[test]
fn frames_wrap_around_the_ring_whole() {
    let mut ring = LogRing::<100>::new();
    let (mut producer, mut consumer) = ring.split();
    consumer.open();
    let mut drained = Vec::new();
    let mut chunk = [0u8; 7];
    // 40 frames of about 10 bytes through a 99-byte ring, drained 7 bytes at a time.
    for i in 0..40 {
        producer
            .send_message(&status(&format!("s{i}")), &mut [0u8; MAX_FRAME_LEN])
            .expect("infallible");
        while consumer.len() > 30 {
            let read = consumer.read(&mut chunk);
            drained.extend_from_slice(&chunk[..read]);
        }
    }
    drained.extend(drain(&mut consumer));

    check!(consumer.stats().dropped_frames == 0);
    let texts: Vec<_> = frames(&mut drained)
        .skip(1) // the first frame reads as a header
        .map(|entry| match entry {
            Ok(LogEntry::Downlink(Downlink::Status(text))) => text.as_str().to_owned(),
            other => panic!("{other:?}"),
        })
        .collect();
    let expected: Vec<_> = (1..40).map(|i| format!("s{i}")).collect();
    check!(texts == expected);
}

/// A closed ring takes nothing and counts nothing; closing discards what was queued.
#[test]
fn a_closed_ring_takes_nothing_and_closing_discards() {
    let mut ring = LogRing::<64>::new();
    let (mut producer, mut consumer) = ring.split();
    let frame = frame_of(&status("x"));

    check!(!consumer.is_open(), "made closed");
    producer.send(&frame).expect("infallible");
    check!(consumer.is_empty());

    consumer.open();
    check!(consumer.is_open());
    producer.send(&frame).expect("infallible");
    check!(!consumer.is_empty());

    consumer.close();
    check!(!consumer.is_open());
    check!(consumer.is_empty(), "closing discards");
    producer.send(&[0u8; 100]).expect("infallible");
    check!(consumer.stats().dropped_frames == 0, "closed: not counted");
}

/// The high-water mark keeps the most bytes ever queued, through drains.
#[test]
fn keeps_the_high_water_mark() {
    let mut ring = LogRing::<64>::new();
    let (mut producer, mut consumer) = ring.split();
    consumer.open();
    check!(consumer.stats().high_water_bytes == 0);

    producer.send(&[1; 20]).expect("infallible");
    producer.send(&[1; 9]).expect("infallible");
    check!(consumer.stats().high_water_bytes == 31);
    check!(
        consumer.read(&mut [0u8; 64]) == 31,
        "a longer buffer reads what is queued"
    );
    producer.send(&[1; 4]).expect("infallible");

    check!(
        consumer.stats()
            == RingStats {
                dropped_frames: 0,
                high_water_bytes: 31,
                capacity_bytes: 63,
            }
    );
}

/// A header encoded with [`encode_frame`] and frames from the ring make a log [`frames`]
/// reads, header first.
#[test]
fn a_header_and_drained_frames_read_as_a_log() {
    let mut ring = LogRing::<256>::default();
    let (mut producer, mut consumer) = ring.split();
    consumer.open();
    let header = LogHeader::new("ark-fpv test", 0);
    producer
        .send_message(&status("armed"), &mut [0u8; MAX_FRAME_LEN])
        .expect("infallible");

    let mut log = vec![0u8; MAX_FRAME_LEN + 1];
    let len = encode_frame(&header, &mut log).expect("fits");
    log.truncate(len);
    log.extend(drain(&mut consumer));

    let entries: Vec<_> = frames(&mut log).collect();
    check!(
        entries
            == [
                Ok(LogEntry::Header(header)),
                Ok(LogEntry::Downlink(status("armed")))
            ]
    );
}

/// A frame one byte too long for the room left is dropped whole: its delimiter needs a byte too.
#[test]
fn a_frame_needs_room_for_its_delimiter() {
    let mut ring = LogRing::<64>::new();
    let (mut producer, mut consumer) = ring.split();
    consumer.open();
    // 63 bytes of room: a 40-byte frame leaves 22, one byte short of a 22-byte frame and its
    // delimiter.
    producer.send(&[1; 40]).expect("infallible");

    producer.send(&[2; 22]).expect("infallible");

    check!(consumer.stats().dropped_frames == 1);
    check!(consumer.len() == 41, "nothing of the dropped frame queued");
    producer.send(&[3; 21]).expect("infallible");
    check!(consumer.len() == 63, "a frame that fits exactly goes in");
}
