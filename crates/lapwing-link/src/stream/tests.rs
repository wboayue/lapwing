use assert2::{assert, check};

use super::*;
use crate::{Control, Downlink, Message, Uplink, encode_vec};

/// Every frame `reader` completes from `bytes`, in order.
fn read_all(reader: &mut FrameReader, bytes: &[u8]) -> Vec<Vec<u8>> {
    bytes
        .iter()
        .filter_map(|&byte| reader.push(byte).map(<[u8]>::to_vec))
        .collect()
}

fn arm() -> Vec<u8> {
    encode_vec(&Uplink::Control(Control::Arm(true)))
}

fn status(text: &str) -> Vec<u8> {
    encode_vec(&Downlink::Status(text.try_into().expect("fits")))
}

#[test]
fn reader_reassembles_a_frame_split_across_reads() {
    let frame = status("split across reads");
    // Every split point, including one that leaves only the delimiter for the second read.
    for split in 1..frame.len() {
        let mut reader = FrameReader::new();
        let first = read_all(&mut reader, &frame[..split]);
        let second = read_all(&mut reader, &frame[split..]);
        check!(first.is_empty(), "split at {split}");
        check!(second == [&frame[..]], "split at {split}");
    }
}

#[test]
fn reader_returns_each_frame_of_one_read() {
    let frames = [arm(), status("second"), status("third")];
    let mut reader = FrameReader::new();

    check!(read_all(&mut reader, &frames.concat()) == frames);
    check!(reader.overlong() == 0);
}

#[test]
fn read_frames_decode() {
    let mut reader = FrameReader::new();
    let mut frames = read_all(&mut reader, &arm());

    assert!(frames.len() == 1);
    check!(Uplink::decode(&mut frames[0]) == Ok(Uplink::Control(Control::Arm(true))));
}

#[test]
fn reader_skips_empty_frames() {
    let frame = arm();
    let mut bytes = vec![0, 0];
    bytes.extend_from_slice(&frame);
    bytes.push(0);
    let mut reader = FrameReader::new();

    check!(read_all(&mut reader, &bytes) == [frame]);
}

#[test]
fn reader_takes_the_longest_frame() {
    // A body filling every slot but the delimiter's.
    let mut longest = vec![1u8; MAX_FRAME_LEN - 1];
    longest.push(0);
    let mut reader = FrameReader::new();

    check!(read_all(&mut reader, &longest) == [longest.clone()]);
    check!(reader.overlong() == 0);
}

#[test]
fn reader_drops_an_overlong_frame_and_resyncs() {
    // One byte past the longest body, then a valid frame.
    let mut bytes = vec![1u8; MAX_FRAME_LEN];
    bytes.push(0);
    let frame = arm();
    bytes.extend_from_slice(&frame);
    let mut reader = FrameReader::new();

    check!(read_all(&mut reader, &bytes) == [frame]);
    check!(reader.overlong() == 1);
}

#[test]
fn reader_counts_each_overlong_frame_once() {
    let mut bytes = vec![1u8; 3 * MAX_FRAME_LEN];
    bytes.push(0);
    bytes.extend_from_slice(&[1u8; MAX_FRAME_LEN]);
    bytes.push(0);
    let mut reader = FrameReader::default();

    check!(read_all(&mut reader, &bytes).is_empty());
    check!(reader.overlong() == 2);
}

#[test]
fn reset_drops_the_frame_in_progress() {
    let frame = arm();
    let mut reader = FrameReader::new();
    // A connection breaks off mid-frame; the next one sends a whole frame.
    check!(read_all(&mut reader, &status("cut off")[..5]).is_empty());
    reader.reset();

    check!(read_all(&mut reader, &frame) == [&frame[..]]);
}

#[test]
fn reset_ends_discarding_an_overlong_frame() {
    let frame = arm();
    let mut reader = FrameReader::new();
    check!(read_all(&mut reader, &[1u8; MAX_FRAME_LEN]).is_empty());
    reader.reset();

    // Without the reset, the frame's bytes would be discarded up to its delimiter.
    check!(read_all(&mut reader, &frame) == [&frame[..]]);
    check!(reader.overlong() == 1);
}

#[test]
fn frames_cross_the_queues_both_ways() {
    let mut queues = FrameQueues::<4, 4>::new();
    let (mut rx, mut tx, mut input, mut output) = queues.split();
    let mut buf = [0u8; MAX_FRAME_LEN];

    let frame = arm();
    let (head, tail) = frame.split_at(2);
    input.receive(head);
    check!(rx.try_recv(&mut buf) == Ok(None));
    input.receive(tail);
    check!(rx.try_recv(&mut buf) == Ok(Some(frame.len())));
    check!(buf[..frame.len()] == frame[..]);

    let sent = status("down");
    check!(tx.send(&sent) == Ok(()));
    check!(output.peek() == Some(&sent[..]));
    output.pop();
    check!(output.peek() == None);
}

#[test]
fn queues_keep_frame_order() {
    let mut queues = FrameQueues::<4, 4>::default();
    let (mut rx, mut tx, mut input, mut output) = queues.split();
    let mut buf = [0u8; MAX_FRAME_LEN];
    let frames = [arm(), status("b"), status("c")];

    input.receive(&frames.concat());
    for frame in &frames {
        check!(rx.try_recv(&mut buf) == Ok(Some(frame.len())));
        check!(buf[..frame.len()] == frame[..]);
    }

    for frame in &frames {
        tx.send(frame).unwrap();
    }
    for frame in &frames {
        check!(output.peek() == Some(&frame[..]));
        output.pop();
    }
}

#[test]
fn empty_queues_have_nothing() {
    let mut queues = FrameQueues::<2, 2>::new();
    let (mut rx, _tx, _input, mut output) = queues.split();

    check!(rx.try_recv(&mut [0u8; MAX_FRAME_LEN]) == Ok(None));
    check!(output.peek() == None);
    output.pop(); // nothing to drop: a no-op
    check!(output.peek() == None);
}

#[test]
fn full_receive_queue_drops_and_counts_the_newest_frame() {
    // Size 3 holds 2 frames.
    let mut queues = FrameQueues::<3, 2>::new();
    let (mut rx, _tx, mut input, _output) = queues.split();
    let frames = [status("one"), status("two"), status("three")];
    let mut buf = [0u8; MAX_FRAME_LEN];

    input.receive(&frames.concat());

    check!(input.dropped() == 1);
    for frame in &frames[..2] {
        check!(rx.try_recv(&mut buf) == Ok(Some(frame.len())));
        check!(buf[..frame.len()] == frame[..]);
    }
    check!(rx.try_recv(&mut buf) == Ok(None));

    // Room again: the next frame is queued.
    input.receive(&frames[2]);
    check!(input.dropped() == 1);
    check!(rx.try_recv(&mut buf) == Ok(Some(frames[2].len())));
}

#[test]
fn full_transmit_queue_refuses_the_newest_frame() {
    let mut queues = FrameQueues::<2, 3>::new();
    let (_rx, mut tx, _input, mut output) = queues.split();
    let frames = [status("one"), status("two"), status("three")];

    check!(tx.send(&frames[0]) == Ok(()));
    check!(tx.send(&frames[1]) == Ok(()));
    check!(tx.send(&frames[2]) == Err(SendError::QueueFull));

    // The queued frames are untouched.
    check!(output.peek() == Some(&frames[0][..]));
    output.pop();
    check!(output.peek() == Some(&frames[1][..]));
    output.pop();
    check!(tx.send(&frames[2]) == Ok(()));
}

#[test]
fn transmit_queue_refuses_an_oversized_frame() {
    let mut queues = FrameQueues::<2, 2>::new();
    let (_rx, mut tx, _input, output) = queues.split();

    check!(tx.send(&[1u8; MAX_FRAME_LEN + 1]) == Err(SendError::FrameTooLarge));
    check!(tx.send(&[1u8; MAX_FRAME_LEN]) == Ok(()));
    check!(output.peek().map(<[u8]>::len) == Some(MAX_FRAME_LEN));
}

#[test]
fn receive_into_a_short_buffer_drops_the_frame() {
    let mut queues = FrameQueues::<4, 2>::new();
    let (mut rx, _tx, mut input, _output) = queues.split();
    let frames = [status("too long for the buffer"), arm()];

    input.receive(&frames.concat());

    let mut short = [0u8; 4];
    check!(rx.try_recv(&mut short) == Err(BufferTooSmall));
    // Only that frame is lost.
    let mut buf = [0u8; MAX_FRAME_LEN];
    check!(rx.try_recv(&mut buf) == Ok(Some(frames[1].len())));
}

#[test]
fn stream_in_reset_drops_only_the_frame_in_progress() {
    let mut queues = FrameQueues::<4, 2>::new();
    let (mut rx, _tx, mut input, _output) = queues.split();
    let (queued, cut, next) = (status("queued"), status("cut off"), arm());
    let mut buf = [0u8; MAX_FRAME_LEN];

    input.receive(&queued);
    input.receive(&cut[..4]);
    input.reset();
    input.receive(&next);

    check!(rx.try_recv(&mut buf) == Ok(Some(queued.len())));
    check!(rx.try_recv(&mut buf) == Ok(Some(next.len())));
    check!(buf[..next.len()] == next[..]);
    check!(rx.try_recv(&mut buf) == Ok(None));
}

#[test]
fn clear_drops_every_queued_frame() {
    let mut queues = FrameQueues::<2, 4>::new();
    let (_rx, mut tx, _input, mut output) = queues.split();
    for text in ["a", "b", "c"] {
        tx.send(&status(text)).unwrap();
    }

    output.clear();

    check!(output.peek() == None);
    // Room for the queue's full capacity again.
    for text in ["d", "e", "f"] {
        check!(tx.send(&status(text)) == Ok(()));
    }
}

#[test]
fn stream_in_counts_overlong_frames() {
    let mut queues = FrameQueues::<4, 2>::new();
    let (mut rx, _tx, mut input, _output) = queues.split();
    check!(input.overlong() == 0);

    for _ in 0..2 {
        input.receive(&[1u8; MAX_FRAME_LEN + 1]);
        input.receive(&[0]);
    }

    check!(input.overlong() == 2);
    check!(input.dropped() == 0);
    check!(rx.try_recv(&mut [0u8; MAX_FRAME_LEN]) == Ok(None));
}

#[test]
fn errors_say_what_failed() {
    check!(BufferTooSmall.to_string() == "receive buffer too small for frame");
    check!(SendError::QueueFull.to_string() == "transmit queue full");
    check!(SendError::FrameTooLarge.to_string() == "frame exceeds MAX_FRAME_LEN");
}

#[test]
fn publisher_counts_frames_a_full_queue_refuses() {
    use core::time::Duration;

    use lapwing::TelemetryPublisher;

    use crate::Record;
    use crate::publisher::{LinkPublisher, LinkPublisherConfig};

    // Size 2 holds one frame; the first tick sends a heartbeat, a state, and an output.
    let mut queues = FrameQueues::<2, 2>::new();
    let (_rx, tx, _input, output) = queues.split();
    let mut publisher = LinkPublisher::new(tx, LinkPublisherConfig::default());
    let record = Record {
        tick: 0,
        time: Duration::ZERO,
        dt: Duration::from_millis(4),
        elapsed: Duration::from_millis(4),
        armed: false,
        command: Default::default(),
        setpoint: lapwing::Setpoint::Attitude(Default::default()),
        state: Default::default(),
        control: Default::default(),
        actuators: Default::default(),
        saturation: Default::default(),
        failsafe: None,
        flight_mode: Default::default(),
        wind: None,
        landed: None,
        estimator_health: None,
        crashed: false,
    };

    publisher.publish(&record.telemetry());

    check!(publisher.frames_sent() == 1);
    check!(publisher.send_errors() == 2);
    check!(output.peek().is_some());
}
