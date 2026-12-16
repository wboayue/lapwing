use std::time::Duration;

use assert2::check;
use lapwing::VehicleState;
use lapwing::guidance::copter::{CopterGuidance, CopterGuidanceConfig};
use lapwing::mixers::TableMixer;
use lapwing::stabilizers::copter::{CopterStabilizer, CopterStabilizerConfig};
use lapwing::testing::{ConstantCommander, NullVehicle};
use lapwing::{Command, ControlInput, FlightLoop, TelemetryRecord};
use lapwing_link::autotune::{AutotuneProgress, AutotuneReport};
use lapwing_link::diagnostics::DiagnosticsReply;
use lapwing_link::flight_log::{LogHeader, LogWriter};
use lapwing_link::hil::HilActuators;
use lapwing_link::loopback::Loopback;
use lapwing_link::publisher::{LinkPublisher, LinkPublisherConfig};
use lapwing_link::{MAX_FRAME_LEN, Output, ParamName, ParamValue, RecvMessage, StatusText};
use lapwing_sitl::recorder::{CopterColumns, CsvRecorder};

use super::*;

/// The ticks of the records a sink saw.
#[derive(Default)]
struct Ticks(Vec<u32>);

impl TelemetryPublisher for Ticks {
    fn publish(&mut self, record: &TelemetryRecord) {
        self.0.push(record.tick);
    }
}

/// The interval is the median time between records; a gap counts the records it lost, read
/// from time: a loop catching up after a stall packs more ticks into one interval, not fewer
/// records.
#[test]
fn finds_the_record_interval_and_the_records_lost() {
    // (case, record times in s, expected interval, expected lost)
    let cases: [(&str, &[f64], Option<f64>, u32); 6] = [
        ("none", &[], None, 0),
        ("one", &[7.0], None, 0),
        (
            "steady, a short first",
            &[0.0, 0.096, 0.196, 0.296, 0.396],
            Some(0.1),
            0,
        ),
        (
            "jitter: the lower middle",
            &[0.0, 0.1, 0.199, 0.302, 0.4],
            Some(0.099),
            0,
        ),
        ("one lost", &[0.0, 0.1, 0.2, 0.4, 0.5], Some(0.1), 1),
        ("three lost", &[0.0, 0.1, 0.2, 0.3, 0.7, 0.8], Some(0.1), 3),
    ];
    for (case, times, interval, lost) in cases {
        let gaps: Vec<f64> = times.windows(2).map(|pair| pair[1] - pair[0]).collect();
        let found = median(&gaps);
        check!(
            found.map(|s| (s * 1e3).round()) == interval.map(|s| (s * 1e3).round()),
            "{case}"
        );
        check!(
            found.map_or(0, |i| lost_records(&gaps, i)) == lost,
            "{case}"
        );
    }
}

/// A log's frames sorted: the header named, records replayed in order, other messages and bad
/// frames counted, a frame of another protocol version named.
#[test]
fn sums_up_what_the_log_holds() {
    let status = Downlink::Status(StatusText::try_from("armed").expect("fits"));
    let mut log =
        LogWriter::new(Vec::new(), &LogHeader::new("link_pilot abc", 42)).expect("header written");
    log.write(&status).expect("written");
    let mut bytes = log.into_inner();
    // A frame cut short, then one under the next protocol version.
    bytes.extend_from_slice(&[0x05, 0x01, 0x02, 0x00]);
    bytes.extend(frame_at_version(PROTOCOL_VERSION + 1, b"payload"));

    let summary = replay(&mut bytes, &mut ());

    check!(summary.writer.as_deref() == Some("link_pilot abc"));
    check!(summary.started_unix_ms == Some(42));
    check!((summary.records, summary.messages, summary.bad_frames) == (0, 1, 2));
    check!(summary.other_version == Some(PROTOCOL_VERSION + 1));
    check!(summary.json()["other_version"] == PROTOCOL_VERSION + 1);
}

/// Each downlink kind gets its variant's name: one row per variant the other tests don't log.
#[test]
fn names_each_downlink_kind() {
    let param = ParamValue {
        name: ParamName::try_from("ATC_RAT_RLL_P").expect("fits"),
        value: 0.1,
        index: 0,
        count: 1,
    };
    let autotune = AutotuneReport {
        stage: 1,
        stages: 1,
        progress: AutotuneProgress::Started,
    };
    // (message, its kind)
    let cases = [
        (Downlink::State(VehicleState::default()), "State"),
        (Downlink::Output(Output::default()), "Output"),
        (Downlink::Param(param), "Param"),
        (
            Downlink::Status(StatusText::try_from("armed").expect("fits")),
            "Status",
        ),
        (Downlink::Autotune(autotune), "Autotune"),
        (
            Downlink::Diagnostics(DiagnosticsReply::CrashReport(None)),
            "Diagnostics",
        ),
        (Downlink::Actuators(HilActuators::default()), "Actuators"),
    ];
    for (message, kind) in cases {
        check!(kind_name(&message) == kind);
    }
}

/// Each message kind is counted, and its rate is read over the records' span: a loop logged
/// at the link's stream intervals shows each stream at its rate (#835).
#[test]
fn counts_each_message_kind_at_its_rate() {
    const DT: Duration = Duration::from_millis(4);
    // 10 s of flight: N messages over the records' span of N - 1 intervals reads at most
    // 1% fast on the 10 Hz records, the slowest stream timed on both ends.
    const TICKS: usize = 2500;
    // The rate band: the 1% above, plus up to one message more or fewer at either end.
    const RATE_TOLERANCE: f32 = 0.03;
    let config = LinkPublisherConfig {
        record_interval: Some(Duration::from_millis(100)),
        ..LinkPublisherConfig::default()
    };
    let loopback = Loopback::<64>::new();
    let (fc, mut companion) = loopback.split();
    let mut flight_loop = FlightLoop::new(
        ConstantCommander::new(Command::new(true, ControlInput::default())),
        NullVehicle::new(),
        CopterGuidance::new(CopterGuidanceConfig::default()),
        CopterStabilizer::new(CopterStabilizerConfig::default()),
        TableMixer::quad_x(),
        LinkPublisher::new(fc, config),
    );
    let mut log = LogWriter::new(Vec::new(), &LogHeader::new("test", 0)).expect("header");
    log.write(&Downlink::Status(
        StatusText::try_from("armed").expect("fits"),
    ))
    .expect("written");
    flight_loop.prime();
    let mut buf = [0u8; MAX_FRAME_LEN];
    for _ in 0..TICKS {
        flight_loop.step(DT);
        while let Some(message) = companion
            .recv_message::<Downlink>(&mut buf)
            .expect("a valid frame")
        {
            log.write(&message).expect("written");
        }
    }

    let summary = replay(&mut log.into_inner(), &mut ());

    let kind = |name: &str| {
        summary
            .kinds
            .iter()
            .find(|kind| kind.kind == name)
            .unwrap_or_else(|| panic!("{name} counted"))
    };
    check!(kind("Status").count == 1);
    check!(kind("Record").count == summary.records);
    // (kind, its interval)
    let streams = [
        ("Heartbeat", config.heartbeat_interval),
        ("State", config.state_interval),
        ("Output", config.state_interval),
        ("Record", Duration::from_millis(100)),
    ];
    for (name, interval) in streams {
        let expected_hz = 1.0 / interval.as_secs_f32();
        let rate_hz = kind(name).rate_hz.expect("records give a span");
        check!(
            (rate_hz / expected_hz - 1.0).abs() < RATE_TOLERANCE,
            "{name}: {rate_hz} Hz, expected {expected_hz}"
        );
    }
    let json = summary.json();
    check!(json["kinds"]["Status"]["count"] == 1);
    check!(json["kinds"]["State"]["rate_hz"].as_f64().is_some());
    check!(summary.sentence().contains("State "));
}

/// A log without two records has no clock: its kinds are counted without a rate.
#[test]
fn counts_kinds_without_a_rate_when_no_records_give_a_span() {
    let status = Downlink::Status(StatusText::try_from("armed").expect("fits"));
    let mut log = LogWriter::new(Vec::new(), &LogHeader::new("test", 0)).expect("header");
    log.write(&status).expect("written");
    log.write(&status).expect("written");

    let summary = replay(&mut log.into_inner(), &mut ());

    check!(
        summary.kinds
            == [KindCount {
                kind: "Status",
                count: 2,
                rate_hz: None
            }]
    );
    check!(summary.json()["kinds"]["Status"]["rate_hz"].is_null());
    check!(summary.sentence().ends_with("; per kind: Status 2"));
}

/// A loop's records, sent at the record interval over the link and saved by a companion's log
/// writer, replay into the same CSV rows a recorder on the loop wrote for those ticks, the
/// time column aside (loop time against the host clock).
#[test]
fn a_logged_flight_replays_into_the_rows_a_live_recorder_wrote() {
    const DT: Duration = Duration::from_millis(4);
    const TICKS: usize = 200;
    let loopback = Loopback::<64>::new();
    let (fc, mut companion) = loopback.split();
    let link = LinkPublisher::new(
        fc,
        LinkPublisherConfig {
            record_interval: Some(DT * 10),
            ..LinkPublisherConfig::default()
        },
    );
    let live = CsvRecorder::new(Some(Vec::new()), CopterColumns).expect("header written");
    let mut flight_loop = FlightLoop::new(
        ConstantCommander::new(Command::new(true, ControlInput::default())),
        NullVehicle::new(),
        CopterGuidance::new(CopterGuidanceConfig::default()),
        CopterStabilizer::new(CopterStabilizerConfig::default()),
        TableMixer::quad_x(),
        (link, live),
    );
    let mut log = LogWriter::new(Vec::new(), &LogHeader::new("test", 0)).expect("header");
    flight_loop.prime();
    let mut buf = [0u8; MAX_FRAME_LEN];
    for _ in 0..TICKS {
        flight_loop.step(DT);
        while let Some(message) = companion
            .recv_message::<Downlink>(&mut buf)
            .expect("a valid frame")
        {
            log.write(&message).expect("written");
        }
    }
    let (.., (_, live)) = flight_loop.into_parts();
    let live = String::from_utf8(live.into_writer().expect("a writer")).expect("UTF-8");
    let live_rows: Vec<&str> = live.lines().skip(1).collect();

    let mut bytes = log.into_inner();
    let mut replayed =
        CsvRecorder::on_loop_time(Some(Vec::new()), CopterColumns).expect("header written");
    let mut ticks = Ticks::default();
    let summary = replay(&mut bytes.clone(), &mut ticks);
    replay(&mut bytes, &mut replayed);
    let replayed = String::from_utf8(replayed.into_writer().expect("a writer")).expect("UTF-8");

    check!(summary.records == ticks.0.len());
    check!(summary.records >= TICKS / 10);
    check!(summary.lost_records == 0);
    check!(summary.bad_frames == 0);
    let without_time = |row: &str| row.split_once(',').expect("a time column").1.to_owned();
    for (row, &tick) in replayed.lines().skip(1).zip(&ticks.0) {
        let tick = tick as usize;
        check!(
            without_time(row) == without_time(live_rows[tick]),
            "tick {tick}"
        );
        let time_s: f64 = row
            .split(',')
            .next()
            .expect("a time")
            .parse()
            .expect("a number");
        approx::assert_relative_eq!(time_s, (DT * tick as u32).as_secs_f64(), epsilon = 1e-4);
    }
}

/// A frame as protocol `version` would write one: version byte, `payload`, CRC, COBS, delimiter.
fn frame_at_version(version: u8, payload: &[u8]) -> Vec<u8> {
    let mut raw = vec![version];
    raw.extend_from_slice(payload);
    let crc = crc::Crc::<u16, crc::NoTable>::new(&crc::CRC_16_IBM_3740).checksum(&raw);
    raw.extend_from_slice(&crc.to_le_bytes());
    let mut frame = cobs::encode_vec(&raw);
    frame.push(0);
    frame
}
