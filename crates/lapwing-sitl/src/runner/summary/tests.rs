use std::path::Path;
use std::time::Duration;

use assert2::check;

use super::*;

const PERIOD: Duration = Duration::from_millis(4);

#[test]
fn summarizes_the_stats_in_seconds_and_hz() {
    let stats = RunStats {
        ticks: 45_012,
        elapsed: Duration::from_micros(180_312_345),
        overruns: 2,
        skipped_ticks: 61,
        host_slow: true,
        slow_stretches: 1,
        slow_time: Duration::from_micros(3_400_400),
        loop_time: Duration::from_micros(201_234_567),
        max_step: Duration::from_millis(12),
        long_steps: 3,
    };

    let summary = RunSummary::new(&stats, PERIOD);

    check!(
        summary
            == RunSummary {
                ticks: 45_012,
                elapsed_s: 180.312,
                nominal_hz: 250.0,
                average_hz: Some(249.633),
                overruns: 2,
                skipped_ticks: 61,
                slow_stretches: 1,
                slow_s: 3.4,
                loop_s: 201.235,
            }
    );
}

#[test]
fn has_no_average_rate_when_nothing_ran() {
    let summary = RunSummary::new(&RunStats::default(), PERIOD);
    let json = serde_json::to_value(summary).expect("serializes");

    check!(json["ticks"] == 0);
    check!(json["average_hz"].is_null());
}

#[test]
fn writes_nothing_without_a_recording() {
    let summary = RunSummary::new(&RunStats::default(), PERIOD);
    check!(summary.write_beside(None::<&str>).is_none());
}

#[test]
fn reads_back_the_summary_it_writes() {
    let dir = std::env::temp_dir().join(format!("run-summary-{}", std::process::id()));
    std::fs::create_dir_all(&dir).expect("dir created");
    let stats = RunStats {
        ticks: 500,
        elapsed: Duration::from_secs(2),
        ..RunStats::default()
    };
    let summary = RunSummary::new(&stats, PERIOD);

    let written = summary.write_beside(Some(dir.join("run.csv")));

    let json = std::fs::read_to_string(dir.join("run.summary.json")).expect("file readable");
    std::fs::remove_dir_all(&dir).expect("dir removed");
    check!(written == Some(dir.join("run.summary.json")));
    let read: RunSummary = serde_json::from_str(&json).expect("parses");
    check!(read == summary);
}

#[test]
fn logs_rather_than_fails_a_write_in_a_missing_directory() {
    let summary = RunSummary::new(&RunStats::default(), PERIOD);
    let record = Path::new("/no-such-dir-run-summary/run.csv");
    check!(summary.write_beside(Some(record)).is_none());
}

#[test]
fn reads_a_summary_written_before_the_loop_time() {
    let json = r#"{"ticks":500,"elapsed_s":2.0,"nominal_hz":250.0,"average_hz":250.0,"overruns":0,"skipped_ticks":0,"slow_stretches":0,"slow_s":0.0}"#;
    let read: RunSummary = serde_json::from_str(json).expect("parses");
    check!(read.loop_s == 0.0);
}
