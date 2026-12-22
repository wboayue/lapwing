use std::os::unix::process::ExitStatusExt;
use std::path::Path;

use assert2::check;

use super::*;

#[path = "../common/recorded.rs"]
mod recorded;

const HEADER: &str = "wall_s,armed,mode,altitude,north_m,east_m";

/// Armed on the ground at 10 m altitude, then a climb to 200 m above it in copter mode.
const CLIMB: [&str; 2] = ["0.0,1,0,10,0,0", "1.0,1,0,210,0,0"];

const ALL_LIMITS: Limits = Limits {
    floor_m: Some(100.0),
    radius_m: Some(499.0),
    timeout_s: None,
};

/// A row-limit case: name, limits, rows after the climb, expected stop.
type RowCase = (&'static str, Limits, &'static [&'static str], Option<Stop>);

/// The first stop `rows` trip after [`CLIMB`], read under [`HEADER`] with `limits`.
fn first_stop(limits: Limits, rows: &[&str]) -> Option<Stop> {
    let header = Header::parse(HEADER).expect("a header");
    let mut watchdog = Watchdog::new(limits, &header).expect("a watchdog");
    CLIMB
        .iter()
        .chain(rows)
        .find_map(|line| watchdog.observe(&header.row(line).expect("a whole row")))
}

/// The floor holds only in plane flight; the radius from the
/// start; disarming only after an armed row; a limit not given never trips.
#[test]
fn stops_on_each_row_limit() {
    let rows: [RowCase; 7] = [
        (
            "plane under the floor",
            ALL_LIMITS,
            &["2.0,1,1,100,0,0"],
            Some(Stop::Floor {
                height_m: 90.0,
                floor_m: 100.0,
            }),
        ),
        (
            "copter under the floor",
            ALL_LIMITS,
            &["2.0,1,0,100,0,0"],
            None,
        ),
        (
            "transition under the floor",
            ALL_LIMITS,
            &["2.0,1,2,100,0,0"],
            None,
        ),
        (
            "no floor given",
            Limits::default(),
            &["2.0,1,1,100,0,0"],
            None,
        ),
        (
            "past the radius",
            ALL_LIMITS,
            &["2.0,1,0,210,300,400"],
            Some(Stop::Radius {
                distance_m: 500.0,
                radius_m: 499.0,
            }),
        ),
        (
            "no radius given",
            Limits::default(),
            &["2.0,1,0,210,300,400"],
            None,
        ),
        (
            "disarmed after landing",
            Limits::default(),
            &["2.0,1,0,10,3,4", "3.0,0,0,10,3,4"],
            Some(Stop::Disarmed { distance_m: 5.0 }),
        ),
    ];
    for (name, limits, rows, expected) in rows {
        check!(first_stop(limits, rows) == expected, "{name}");
    }
}

/// Without a `mode` column there's no plane flight to hold above the floor.
#[test]
fn skips_the_floor_without_a_mode_column() {
    let header = Header::parse("wall_s,armed,altitude,north_m,east_m").expect("a header");
    let mut watchdog = Watchdog::new(ALL_LIMITS, &header).expect("a watchdog");
    for line in ["0.0,1,10,0,0", "1.0,1,210,0,0", "2.0,1,100,0,0"] {
        check!(
            watchdog
                .observe(&header.row(line).expect("a whole row"))
                .is_none()
        );
    }
}

/// A recording that starts disarmed (before arming) never trips the disarm stop.
#[test]
fn waits_for_arming_before_watching_for_a_disarm() {
    let header = Header::parse(HEADER).expect("a header");
    let mut watchdog = Watchdog::new(Limits::default(), &header).expect("a watchdog");
    for line in ["0.0,0,0,10,0,0", "0.1,0,0,10,0,0"] {
        check!(
            watchdog
                .observe(&header.row(line).expect("a whole row"))
                .is_none()
        );
    }
}

/// A recording without the columns the limits read isn't watchable.
#[test]
fn needs_position_and_arming_columns() {
    let header = Header::parse("wall_s,armed,altitude").expect("a header");
    check!(let Err(WatchError::Recording(RecordingError::MissingColumn("north_m"))) = Watchdog::new(ALL_LIMITS, &header));
}

/// A run flown on an estimate without a horizontal position records NaN `north_m`/`east_m`: the
/// radius reads the truth recorded beside it, and the flown columns only without both true ones
/// (#723).
#[test]
fn measures_the_radius_on_the_true_position_when_recorded() {
    let rows: [(&str, &str, [&str; 3], Option<Stop>); 3] = [
        (
            "true position, flown NaN",
            "wall_s,armed,altitude,north_m,east_m,true_north_m,true_east_m",
            [
                "0.0,1,10,NaN,NaN,0,0",
                "1.0,1,210,NaN,NaN,0,0",
                "2.0,1,210,NaN,NaN,300,400",
            ],
            Some(Stop::Radius {
                distance_m: 500.0,
                radius_m: 499.0,
            }),
        ),
        (
            "true position inside, flown past",
            "wall_s,armed,altitude,north_m,east_m,true_north_m,true_east_m",
            [
                "0.0,1,10,0,0,0,0",
                "1.0,1,210,0,0,0,0",
                "2.0,1,210,300,400,30,40",
            ],
            None,
        ),
        (
            "true north only: flown columns",
            "wall_s,armed,altitude,north_m,east_m,true_north_m",
            ["0.0,1,10,0,0,0", "1.0,1,210,0,0,0", "2.0,1,210,300,400,0"],
            Some(Stop::Radius {
                distance_m: 500.0,
                radius_m: 499.0,
            }),
        ),
    ];
    for (name, header, lines, expected) in rows {
        let header = Header::parse(header).expect("a header");
        let mut watchdog = Watchdog::new(ALL_LIMITS, &header).expect("a watchdog");
        let stop = lines
            .iter()
            .find_map(|line| watchdog.observe(&header.row(line).expect("a whole row")));
        check!(stop == expected, "{name}");
    }
}

/// The timeout trips once the elapsed time passes it, and never without one.
#[test]
fn times_out() {
    let limits = Limits {
        timeout_s: Some(10.0),
        ..Limits::default()
    };
    check!(limits.timed_out(9.9).is_none());
    check!(limits.timed_out(10.1) == Some(Stop::Timeout { timeout_s: 10.0 }));
    check!(Limits::default().timed_out(1e6).is_none());
}

/// A row split across reads comes out once, whole, when its line end arrives.
#[test]
fn joins_rows_split_across_reads() {
    let mut lines = PartialLines::default();
    check!(lines.feed(b"wall_s,armed\n0.0,") == ["wall_s,armed"]);
    check!(lines.feed(b"1").is_empty());
    check!(lines.feed(b"\n0.1,1\n0.2") == ["0.0,1", "0.1,1"]);
    check!(lines.feed(b",0\n") == ["0.2,0"]);
}

/// A stop prints what tripped and where.
#[test]
fn says_why_it_stopped() {
    check!(
        Stop::Floor {
            height_m: 87.25,
            floor_m: 100.0
        }
        .to_string()
            == "plane at 87.2 m, under the 100 m floor"
    );
    check!(Stop::Disarmed { distance_m: 0.164 }.to_string() == "disarmed 0.16 m from the start");
}

/// A temporary directory per test, removed after.
fn temp_dir(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("watch_run_{name}_{}", process::id()));
    std::fs::create_dir_all(&dir).expect("temp dir");
    dir
}

fn args(pid: u32, csv: &Path, limits: Limits) -> Args {
    Args {
        pid,
        csv: csv.to_path_buf(),
        limits,
        disarm_grace_s: 0.0,
        // Unreaped, a signaled `sleep` stays a zombie that `kill -0` finds.
        exit_wait_s: 0.0,
        json: false,
    }
}

/// Each trigger SIGTERMs a running process: a canned recording per row limit, and a timeout
/// on a recording that trips nothing.
#[test]
fn signals_the_run_on_each_trigger() {
    let dir = temp_dir("triggers");
    let timeout = Limits {
        timeout_s: Some(0.05),
        ..Limits::default()
    };
    // (name, rows after the climb, limits, expected stop)
    let rows: [(&str, &str, Limits, Stop); 4] = [
        (
            "floor",
            "2.0,1,1,100,0,0\n",
            ALL_LIMITS,
            Stop::Floor {
                height_m: 90.0,
                floor_m: 100.0,
            },
        ),
        (
            "radius",
            "2.0,1,0,210,300,400\n",
            ALL_LIMITS,
            Stop::Radius {
                distance_m: 500.0,
                radius_m: 499.0,
            },
        ),
        (
            "disarm",
            "2.0,1,0,10,0,0\n3.0,0,0,10,0,0\n",
            ALL_LIMITS,
            Stop::Disarmed { distance_m: 0.0 },
        ),
        (
            "timeout",
            "2.0,1,0,210,0,0\n",
            timeout,
            Stop::Timeout { timeout_s: 0.05 },
        ),
    ];
    for (name, rows, limits, expected) in rows {
        let csv = dir.join(format!("{name}.csv"));
        std::fs::write(
            &csv,
            format!("{HEADER}\n{}\n{}\n{rows}", CLIMB[0], CLIMB[1]),
        )
        .expect("written");
        let mut run = Command::new("sleep").arg("30").spawn().expect("sleep runs");
        let outcome = watch(&args(run.id(), &csv, limits), Duration::from_millis(10));
        let status = run.wait().expect("sleep reaped");
        check!(
            outcome.ok().map(|o| o.ending) == Some(Ending::Stopped(expected)),
            "{name}"
        );
        check!(status.signal() == Some(15), "{name}");
    }
    std::fs::remove_dir_all(&dir).expect("cleaned up");
}

/// A timeout trips while the example hasn't written its CSV yet.
#[test]
fn times_out_before_the_recording_appears() {
    let dir = temp_dir("no_csv");
    let csv = dir.join("never.csv");
    let limits = Limits {
        timeout_s: Some(0.05),
        ..Limits::default()
    };
    let mut run = Command::new("sleep").arg("30").spawn().expect("sleep runs");
    let outcome = watch(&args(run.id(), &csv, limits), Duration::from_millis(10));
    let status = run.wait().expect("sleep reaped");
    let outcome = outcome.expect("a timeout");
    check!(outcome.ending == Ending::Stopped(Stop::Timeout { timeout_s: 0.05 }));
    check!(outcome.max_height_m == 0.0);
    check!(status.signal() == Some(15));
    std::fs::remove_dir_all(&dir).expect("cleaned up");
}

/// An example that exits by itself in the disarm grace, gone when the signal would go, reports
/// the landing unsignaled; one still running is signaled. `stop_run` is called past the grace,
/// so no timing decides which.
#[test]
fn reports_a_landing_whose_example_exits_in_the_grace() {
    let landing = Stop::Disarmed { distance_m: 0.0 };
    let mut ended = Command::new("true").spawn().expect("true runs");
    ended.wait().expect("true reaped");
    let gone = stop_run(
        &args(ended.id(), Path::new("run.csv"), Limits::default()),
        landing,
    );
    check!(gone.ok() == Some(Ending::Recorded(landing)));

    let mut running = Command::new("sleep").arg("30").spawn().expect("sleep runs");
    let signaled = stop_run(
        &args(running.id(), Path::new("run.csv"), Limits::default()),
        landing,
    );
    let status = running.wait().expect("sleep reaped");
    check!(signaled.ok() == Some(Ending::Stopped(landing)));
    check!(status.signal() == Some(15));
}

/// After SIGTERM, `watch_run` returns once the example has exited (its run summary written),
/// not at once and not after the whole wait.
#[test]
fn waits_for_the_signaled_example_to_exit() {
    const EXIT_DELAY: Duration = Duration::from_millis(300);
    let dir = temp_dir("exit_wait");
    let csv = dir.join("never.csv");
    // Takes 0.3 s to exit on SIGTERM, as an example writing its summary would; exits by itself
    // after about 5 s, so a watcher that never signals fails the test rather than hanging it.
    let mut run = Command::new("sh")
        .args([
            "-c",
            "trap 'sleep 0.3; exit 0' TERM; i=0; while [ $i -lt 250 ]; do sleep 0.02; i=$((i+1)); done",
        ])
        .spawn()
        .expect("sh runs");
    let pid = run.id();
    // Reaped as it exits, so `kill -0` stops finding it.
    let reaper = thread::spawn(move || run.wait());
    let args = Args {
        exit_wait_s: 5.0,
        ..args(
            pid,
            &csv,
            Limits {
                timeout_s: Some(0.05),
                ..Limits::default()
            },
        )
    };

    let start = Instant::now();
    let outcome = watch(&args, Duration::from_millis(10));
    let waited = start.elapsed();

    check!(
        outcome.ok().map(|o| o.ending) == Some(Ending::Stopped(Stop::Timeout { timeout_s: 0.05 }))
    );
    check!(waited >= EXIT_DELAY, "returned before the example exited");
    check!(waited < Duration::from_secs(3), "waited past the exit");
    reaper.join().expect("reaper joined").expect("sh reaped");
    std::fs::remove_dir_all(&dir).expect("cleaned up");
}

/// A run that ends by itself is reported with its highest point, one that recorded its landing
/// first reports the landing, and one that ends before its CSV appears is an error.
#[test]
fn reports_a_run_that_exits_first() {
    let dir = temp_dir("exits");
    let csv = dir.join("run.csv");
    let mut ended = Command::new("true").spawn().expect("true runs");
    ended.wait().expect("true reaped");
    let poll = Duration::from_millis(10);

    let missing = watch(&args(ended.id(), &csv, ALL_LIMITS), poll);
    check!(let Err(WatchError::ExitedBeforeRecording) = missing);

    std::fs::write(&csv, format!("{HEADER}\n{}\n{}\n", CLIMB[0], CLIMB[1])).expect("written");
    let exited = watch(&args(ended.id(), &csv, ALL_LIMITS), poll);
    let exited = exited.expect("an exit");
    check!(exited.ending == Ending::Exited);
    check!(exited.max_height_m == 200.0);

    // Rows recorded before the exit are read first: a landing reports as one.
    std::fs::write(
        &csv,
        format!("{HEADER}\n{}\n{}\n3.0,0,0,10,0,0\n", CLIMB[0], CLIMB[1]),
    )
    .expect("written");
    let landed = watch(&args(ended.id(), &csv, ALL_LIMITS), poll).expect("a landing");
    check!(landed.ending == Ending::Recorded(Stop::Disarmed { distance_m: 0.0 }));
    std::fs::remove_dir_all(&dir).expect("cleaned up");
}

/// `json` parsed, so a comparison ignores key order.
fn parsed(json: &str) -> serde_json::Value {
    serde_json::from_str(json).expect("valid JSON")
}

/// An ending: the outcome (or an error), the exit status, and the JSON report.
type ReportCase = (&'static str, Result<Outcome, WatchError>, i32, &'static str);

fn ran(ending: Ending) -> Result<Outcome, WatchError> {
    Ok(Outcome {
        ending,
        after_s: 412.3,
        max_height_m: 38.25,
    })
}

/// Each ending exits with its own status and reports its fields as JSON: a landing succeeds, a
/// limit, an exit on its own, or an error doesn't.
#[test]
fn reports_each_ending_with_its_own_status() {
    let cases: [ReportCase; 7] = [
        (
            "disarmed",
            ran(Ending::Stopped(Stop::Disarmed { distance_m: 0.164 })),
            0,
            r#"{"outcome":"disarmed","distance_m":0.164,"signaled":true,"after_s":412.3,"max_height_m":38.25}"#,
        ),
        (
            "floor",
            ran(Ending::Stopped(Stop::Floor {
                height_m: 87.25,
                floor_m: 100.0,
            })),
            3,
            r#"{"outcome":"floor","height_m":87.25,"floor_m":100.0,"signaled":true,"after_s":412.3,"max_height_m":38.25}"#,
        ),
        (
            "radius",
            ran(Ending::Stopped(Stop::Radius {
                distance_m: 9012.0,
                radius_m: 9000.0,
            })),
            4,
            r#"{"outcome":"radius","distance_m":9012.0,"radius_m":9000.0,"signaled":true,"after_s":412.3,"max_height_m":38.25}"#,
        ),
        (
            "timeout",
            ran(Ending::Stopped(Stop::Timeout { timeout_s: 1800.0 })),
            5,
            r#"{"outcome":"timeout","timeout_s":1800.0,"signaled":true,"after_s":412.3,"max_height_m":38.25}"#,
        ),
        (
            "recorded radius",
            ran(Ending::Recorded(Stop::Radius {
                distance_m: 9012.0,
                radius_m: 9000.0,
            })),
            4,
            r#"{"outcome":"radius","distance_m":9012.0,"radius_m":9000.0,"signaled":false,"after_s":412.3,"max_height_m":38.25}"#,
        ),
        (
            "exited",
            ran(Ending::Exited),
            6,
            r#"{"outcome":"exited","signaled":false,"after_s":412.3,"max_height_m":38.25}"#,
        ),
        (
            "error",
            Err(WatchError::ExitedBeforeRecording),
            1,
            r#"{"outcome":"error","error":"the example exited before recording"}"#,
        ),
    ];
    for (name, result, status, json) in cases {
        let report = Report::new(&result);
        check!(report.status == status, "{name}");
        check!(parsed(&report.json) == parsed(json), "{name}");
    }
}

/// The sentence says what tripped (signaled, or recorded before the example exited), or how long
/// an exited run lasted.
#[test]
fn reports_each_ending_as_a_sentence() {
    let landed = Report::new(&ran(Ending::Stopped(Stop::Disarmed { distance_m: 0.164 })));
    check!(landed.sentence == "watch_run: disarmed 0.16 m from the start: SIGTERM");
    let recorded = Report::new(&ran(Ending::Recorded(Stop::Disarmed { distance_m: 0.164 })));
    check!(
        recorded.sentence == "watch_run: disarmed 0.16 m from the start (the example had exited)"
    );
    let exited = Report::new(&ran(Ending::Exited));
    check!(exited.sentence == "watch_run: example exited after 412 s (max height 38.2 m)");
}

/// A height that isn't a number is `null`, not an invalid JSON number.
#[test]
fn reports_a_nan_as_null() {
    let report = Report::new(&Ok(Outcome {
        ending: Ending::Exited,
        after_s: 1.0,
        max_height_m: f32::NAN,
    }));
    check!(
        parsed(&report.json)
            == parsed(r#"{"outcome":"exited","signaled":false,"after_s":1.0,"max_height_m":null}"#)
    );
}

/// A copter recording (`CopterColumns`, `mode` 0), loop fields and all, never trips the plane
/// floor, and its landing stops the run.
#[test]
fn watches_a_copter_recording() {
    use lapwing::{FlightMode, Vec3};
    use lapwing_sitl::recorder::CopterColumns;

    let altitude = |altitude_m| recorded::tick(FlightMode::Copter, Vec3::new(0.0, 0.0, altitude_m));
    let mut landed = altitude(10.0);
    landed.armed = false;
    // Up 200 m, down to 90 m (under the 100 m floor), landed.
    let ticks = [altitude(10.0), altitude(210.0), altitude(100.0), landed];
    let csv = recorded::csv(CopterColumns, &ticks);
    let mut lines = csv.lines();
    let header = Header::parse(lines.next().expect("a header")).expect("a header");
    let mut watchdog = Watchdog::new(ALL_LIMITS, &header).expect("a watchdog");
    let stop = lines.find_map(|line| watchdog.observe(&header.row(line).expect("a whole row")));
    check!(let Some(Stop::Disarmed { .. }) = stop);
}

/// A wait that would panic converting to a `Duration` (NaN, infinite, huge, negative) is
/// rejected when the arguments parse, before the run is under way.
#[test]
fn rejects_waits_that_are_not_a_duration() {
    // (flag, value, accepted)
    let rows = [
        ("--disarm-grace-s", "2", true),
        ("--disarm-grace-s", "0", true),
        ("--disarm-grace-s", "3600", true),
        ("--disarm-grace-s", "inf", false),
        ("--disarm-grace-s", "1e20", false),
        ("--disarm-grace-s", "NaN", false),
        ("--disarm-grace-s", "-1", false),
        ("--exit-wait-s", "5", true),
        ("--exit-wait-s", "inf", false),
        ("--exit-wait-s", "1e20", false),
        ("--exit-wait-s", "NaN", false),
        ("--exit-wait-s", "-1", false),
    ];
    for (flag, value, accepted) in rows {
        let parsed = Args::try_parse_from([
            "watch_run",
            "--pid",
            "1",
            "--csv",
            "run.csv",
            &format!("{flag}={value}"),
        ]);
        check!(parsed.is_ok() == accepted, "{flag} {value}");
    }
}
