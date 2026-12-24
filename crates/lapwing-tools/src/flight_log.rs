//! Reads a flight log (`lapwing_link::flight_log`) back: replays its records into a
//! [`TelemetryPublisher`] (a CSV recorder, for `log_to_csv`) and sums up what the log holds,
//! with each message kind's count and rate.
//! [`LoggedEstimate`] adds the estimator's columns to that recorder.
//!
//! # Examples
//!
//! ```
//! use lapwing_link::flight_log::{LogHeader, LogWriter};
//! use lapwing_link::{Downlink, StatusText};
//! use lapwing_tools::flight_log::replay;
//!
//! let mut log = LogWriter::new(Vec::new(), &LogHeader::new("test", 0)).unwrap();
//! log.write(&Downlink::Status(StatusText::try_from("armed").unwrap())).unwrap();
//! let mut bytes = log.into_inner();
//!
//! let summary = replay(&mut bytes, &mut ());
//! assert_eq!((summary.records, summary.messages), (0, 1));
//! assert_eq!(summary.writer.as_deref(), Some("test"));
//! assert_eq!((summary.kinds[0].kind, summary.kinds[0].count), ("Status", 1));
//! assert_eq!(summary.kinds[0].rate_hz, None, "no records: no clock");
//! ```

use lapwing::{TelemetryPublisher, TelemetryRecord};
use lapwing_link::flight_log::{self, LogEntry};
use lapwing_link::{DecodeError, Downlink, PROTOCOL_VERSION};
use lapwing_sitl::estimation::EstimationFeed;
use serde_json::{Map, Value, json};

use crate::report::json_number;

#[cfg(test)]
mod tests;

/// What a flight log held.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct LogSummary {
    /// The header's writer; `None` when the first frame wasn't a readable header.
    pub writer: Option<String>,
    /// The header's start, in ms since the Unix epoch.
    pub started_unix_ms: Option<u64>,
    /// Telemetry records replayed.
    pub records: usize,
    /// Other downlink messages (heartbeats, state, status text, params).
    pub messages: usize,
    /// Frames that didn't decode: corrupted, cut short, or of another protocol version.
    pub bad_frames: usize,
    /// The protocol version of the first frame written by another one, if any: the log needs
    /// the build that reads it ([`writer`](Self::writer)).
    pub other_version: Option<u8>,
    /// The median time between records, in s: the record interval. `None` with fewer than two
    /// records.
    pub record_interval_s: Option<f32>,
    /// Records missing from time gaps longer than the interval (a gap of `n` intervals, rounded,
    /// lost `n - 1`): lost on the link or the disk. Read from time, not tick numbers: the
    /// publisher paces records on measured time, and a loop catching up after a stall runs
    /// more ticks into one interval.
    pub lost_records: u32,
    /// From the first record's time to the last's, in s.
    pub span_s: f32,
    /// Each downlink message kind the log held, records among them, in the order each first
    /// appeared.
    pub kinds: Vec<KindCount>,
}

/// How many messages of one [`Downlink`] kind a flight log held.
#[derive(Debug, Clone, PartialEq)]
pub struct KindCount {
    /// The kind: the [`Downlink`] variant's name (`State`, `Heartbeat`, `Record`).
    pub kind: &'static str,
    /// Messages of this kind that decoded.
    pub count: usize,
    /// The mean rate, in Hz: `count` over the records' [`span_s`](LogSummary::span_s), the only
    /// clock a log holds (frames carry no time; records do). `None` when the span isn't
    /// positive: fewer than two records, or a log whose record times restarted (the flight
    /// controller rebooted mid-log). Messages logged before the first record or after the last
    /// count without lengthening the span, so the rate reads high on a log that is mostly
    /// before or after its records, and a reboot mid-log shortens the span.
    pub rate_hz: Option<f32>,
}

impl LogSummary {
    /// One sentence, for a person.
    pub fn sentence(&self) -> String {
        let interval = self.record_interval_s.map_or_else(
            || "no interval".to_owned(),
            |interval_s| format!("every {interval_s:.3} s"),
        );
        let mut sentence = format!(
            "{} records ({interval}) over {:.1} s, {} lost; {} other messages; {} bad frames; written by {}",
            self.records,
            self.span_s,
            self.lost_records,
            self.messages,
            self.bad_frames,
            self.writer.as_deref().unwrap_or("an unknown writer"),
        );
        if !self.kinds.is_empty() {
            let kinds: Vec<String> = self
                .kinds
                .iter()
                .map(|kind| match kind.rate_hz {
                    Some(rate_hz) => format!("{} {} ({rate_hz:.1} Hz)", kind.kind, kind.count),
                    None => format!("{} {}", kind.kind, kind.count),
                })
                .collect();
            sentence.push_str(&format!("; per kind: {}", kinds.join(", ")));
        }
        if let Some(version) = self.other_version {
            sentence.push_str(&format!(
                "; frames of protocol version {version} skipped (this build reads {PROTOCOL_VERSION})"
            ));
        }
        sentence
    }

    /// One JSON object, for a program: the fields by name, times rounded to ms; `kinds` maps
    /// each kind to its `count` and `rate_hz`.
    pub fn json(&self) -> Value {
        let kinds: Map<String, Value> = self
            .kinds
            .iter()
            .map(|kind| {
                let counted = json!({
                    "count": kind.count,
                    "rate_hz": kind.rate_hz.map(json_number),
                });
                (kind.kind.to_owned(), counted)
            })
            .collect();
        json!({
            "writer": self.writer,
            "started_unix_ms": self.started_unix_ms,
            "records": self.records,
            "messages": self.messages,
            "bad_frames": self.bad_frames,
            "other_version": self.other_version,
            "record_interval_s": self.record_interval_s.map(json_number),
            "lost_records": self.lost_records,
            "span_s": json_number(self.span_s),
            "kinds": kinds,
        })
    }
}

/// Feeds each record's state to an [`EstimationFeed`] as the estimate, with no truth beside it,
/// then passes the record on: a flight log holds only the state flown, the estimate on a board.
/// So `estimator_stats` reads a log's estimator health, with its errors NaN.
///
/// # Examples
///
/// ```
/// use lapwing_sitl::estimation::EstimationFeed;
/// use lapwing_sitl::recorder::{CopterColumns, CsvRecorder};
/// use lapwing_tools::flight_log::{LoggedEstimate, replay};
///
/// let feed = EstimationFeed::new();
/// let recorder = CsvRecorder::on_loop_time(Some(Vec::new()), feed.columns(CopterColumns))
///     .expect("header written");
/// let mut sink = LoggedEstimate::new(feed, recorder);
/// # let mut log = Vec::new();
/// replay(&mut log, &mut sink);
/// let recorder = sink.into_inner();
/// # assert!(recorder.into_writer().is_some());
/// ```
#[derive(Debug)]
pub struct LoggedEstimate<P> {
    feed: EstimationFeed,
    sink: P,
}

impl<P> LoggedEstimate<P> {
    /// Sets `feed` from each record before `sink` gets it; `sink` writes `feed`'s columns.
    pub fn new(feed: EstimationFeed, sink: P) -> Self {
        LoggedEstimate { feed, sink }
    }

    /// The sink, e.g. to flush its writer.
    pub fn into_inner(self) -> P {
        self.sink
    }
}

impl<P: TelemetryPublisher> TelemetryPublisher for LoggedEstimate<P> {
    fn publish(&mut self, record: &TelemetryRecord) {
        self.feed.set_estimate(record.state);
        self.sink.publish(record);
    }
}

/// Decodes `log` in place, publishes each record to `sink` in order, and sums up the log.
pub fn replay(log: &mut [u8], sink: &mut impl TelemetryPublisher) -> LogSummary {
    let mut summary = LogSummary::default();
    let mut times = Vec::new();
    let mut counts: Vec<(&'static str, usize)> = Vec::new();
    for entry in flight_log::frames(log) {
        if let Ok(LogEntry::Downlink(message)) = &entry {
            count(&mut counts, kind_name(message));
        }
        match entry {
            Ok(LogEntry::Header(header)) => {
                summary.writer = Some(header.writer.as_str().to_owned());
                summary.started_unix_ms = Some(header.started_unix_ms);
            }
            Ok(LogEntry::Downlink(Downlink::Record(record))) => {
                summary.records += 1;
                times.push(record.time.as_secs_f64());
                sink.publish(&record.telemetry());
            }
            Ok(LogEntry::Downlink(_)) => summary.messages += 1,
            Err(error) => {
                summary.bad_frames += 1;
                if let DecodeError::Version { got } = error {
                    summary.other_version.get_or_insert(got);
                }
            }
        }
    }
    if let (Some(first), Some(last)) = (times.first(), times.last()) {
        summary.span_s = (last - first) as f32;
    }
    let span_s = summary.span_s;
    summary.kinds = counts
        .into_iter()
        .map(|(kind, count)| KindCount {
            kind,
            count,
            rate_hz: (span_s > 0.0).then_some(count as f32 / span_s),
        })
        .collect();
    let gaps: Vec<f64> = times.windows(2).map(|pair| pair[1] - pair[0]).collect();
    let interval_s = median(&gaps);
    summary.record_interval_s = interval_s.map(|interval_s| interval_s as f32);
    summary.lost_records = interval_s.map_or(0, |interval_s| lost_records(&gaps, interval_s));
    summary
}

/// Adds one message of `kind` to `counts`, a new entry for a kind not seen yet.
fn count(counts: &mut Vec<(&'static str, usize)>, kind: &'static str) {
    match counts.iter_mut().find(|(seen, _)| *seen == kind) {
        Some((_, count)) => *count += 1,
        None => counts.push((kind, 1)),
    }
}

/// The name of `message`'s [`Downlink`] variant; `Other` for a variant added since this
/// match (the enum is `non_exhaustive`).
fn kind_name(message: &Downlink) -> &'static str {
    match message {
        Downlink::Heartbeat { .. } => "Heartbeat",
        Downlink::State(_) => "State",
        Downlink::Output(_) => "Output",
        Downlink::Record(_) => "Record",
        Downlink::Param(_) => "Param",
        Downlink::Status(_) => "Status",
        Downlink::Autotune(_) => "Autotune",
        Downlink::Diagnostics(_) => "Diagnostics",
        Downlink::Actuators(_) => "Actuators",
        _ => "Other",
    }
}

/// The middle of `values` (the lower middle of an even count); `None` when empty.
fn median(values: &[f64]) -> Option<f64> {
    let mut sorted = values.to_vec();
    sorted.sort_by(f64::total_cmp);
    sorted.get(sorted.len().saturating_sub(1) / 2).copied()
}

/// The records missing from `gaps` (s) between records sent every `interval_s`: a gap of `n`
/// intervals, rounded, lost `n - 1`.
fn lost_records(gaps: &[f64], interval_s: f64) -> u32 {
    if interval_s <= 0.0 {
        return 0;
    }
    gaps.iter()
        .map(|gap_s| {
            let intervals = (gap_s / interval_s).round();
            // Saturates: `as` clamps a float to the integer's range.
            (intervals - 1.0).max(0.0) as u32
        })
        .fold(0, u32::saturating_add)
}
