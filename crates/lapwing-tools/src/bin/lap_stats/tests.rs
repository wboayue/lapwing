use approx::assert_relative_eq;
use assert2::check;

use super::*;

#[path = "../common/recorded.rs"]
mod recorded;

const HEADER: &str =
    "wall_s,armed,mode,altitude,climb_mps,roll,pitch,sp_kind,sp_roll,sp_pitch,north_m,east_m";

/// An altitude in m, or a vertical speed in m/s, against time in s.
type Profile = fn(f32) -> f32;

/// Tick spacing of the synthetic laps, in s.
const TICK_S: f32 = 0.1;

/// One tick of a synthetic lap; `sp_*` NaN means no attitude setpoint.
#[derive(Clone, Copy)]
struct Tick {
    armed: bool,
    mode: u8,
    altitude_m: f32,
    climb_mps: f32,
    roll_rad: f32,
    pitch_rad: f32,
    sp_roll_rad: f32,
    sp_pitch_rad: f32,
    north_m: f32,
    east_m: f32,
}

/// Armed level plane flight at 100 m, on its setpoint, over the start.
const PLANE: Tick = Tick {
    armed: true,
    mode: 1,
    altitude_m: 100.0,
    climb_mps: 0.0,
    roll_rad: 0.0,
    pitch_rad: 0.0,
    sp_roll_rad: 0.0,
    sp_pitch_rad: 0.0,
    north_m: 0.0,
    east_m: 0.0,
};

/// A recording of `ticks`, [`TICK_S`] apart.
fn lap(ticks: &[Tick]) -> Recording {
    let mut csv = format!("{HEADER}\n");
    for (i, t) in ticks.iter().enumerate() {
        csv += &format!(
            "{},{},{},{},{},{},{},plane,{},{},{},{}\n",
            i as f32 * TICK_S,
            u8::from(t.armed),
            t.mode,
            t.altitude_m,
            t.climb_mps,
            t.roll_rad,
            t.pitch_rad,
            t.sp_roll_rad,
            t.sp_pitch_rad,
            t.north_m,
            t.east_m
        );
    }
    Recording::parse(&csv).expect("a recording")
}

/// `seconds` of plane ticks with altitude `altitude_m(time_s)`.
fn plane_profile(seconds: f32, altitude_m: impl Fn(f32) -> f32) -> Vec<Tick> {
    (0..=(seconds / TICK_S).round() as usize)
        .map(|i| Tick {
            altitude_m: altitude_m(i as f32 * TICK_S),
            ..PLANE
        })
        .collect()
}

fn stats(ticks: &[Tick]) -> LapStats {
    LapStats::from_recording(&lap(ticks)).expect("lap stats")
}

/// Plane time runs from the first plane row to the last; copter rows around it don't count.
#[test]
fn times_plane_flight() {
    let copter = Tick { mode: 0, ..PLANE };
    let mut ticks = vec![copter; 10];
    ticks.extend(plane_profile(20.0, |_| 100.0));
    ticks.extend([copter; 10]);
    let stats = stats(&ticks);
    check!(stats.clock == Clock::Wall);
    assert_relative_eq!(stats.plane_s, 20.0, epsilon = 1e-3);
}

/// Peak sink is the fastest mean vertical speed over a 0.5 s window, down positive; climbing
/// reads 0. Altitude doesn't count: a simulator clock that stalls and catches up (#700) holds
/// it, then drops it in a burst.
#[test]
fn measures_peak_sink_over_half_a_second() {
    // Altitude held from 5.0 s to 5.2 s, then caught up, on a 4.5 m/s descent.
    fn stalled_m(time_s: f32) -> f32 {
        let held_s = if (5.0..5.2).contains(&time_s) {
            5.0
        } else {
            time_s
        };
        100.0 - 4.5 * held_s
    }
    // (name, altitude, vertical speed, expected peak sink m/s)
    let rows: [(&str, Profile, Profile, f32); 6] = [
        ("steady 2 m/s descent", |t| 100.0 - 2.0 * t, |_| -2.0, 2.0),
        ("level", |_| 100.0, |_| 0.0, 0.0),
        ("climb", |t| 100.0 + 3.0 * t, |_| 3.0, 0.0),
        (
            "altitude stall on a 4.5 m/s descent",
            stalled_m,
            |_| -4.5,
            4.5,
        ),
        // The vertical speed, not the altitude, when they disagree (#701).
        (
            "altitude 5 m/s, vertical speed 4 m/s",
            |t| 100.0 - 5.0 * t,
            |_| -4.0,
            4.0,
        ),
        // A blank cell doesn't lose the rest of the lap.
        (
            "unreadable vertical speed before a 3 m/s descent",
            |_| 100.0,
            |t| {
                if t < 1.05 {
                    f32::NAN
                } else if t < 2.0 {
                    0.0
                } else {
                    -3.0
                }
            },
            3.0,
        ),
    ];
    for (name, altitude_m, climb_mps, expected) in rows {
        let ticks: Vec<Tick> = plane_profile(10.0, altitude_m)
            .into_iter()
            .enumerate()
            .map(|(i, tick)| Tick {
                climb_mps: climb_mps(i as f32 * TICK_S),
                ..tick
            })
            .collect();
        let sink = stats(&ticks).peak_sink_mps;
        check!((sink - expected).abs() < 1e-3, "{name}: {sink}");
    }
}

/// Rows further apart than the window's shortest span are a gap, not a sink.
#[test]
fn ignores_sinks_across_sparse_rows() {
    let recording = Recording::parse(
        "wall_s,armed,mode,altitude,climb_mps,roll,pitch,sp_roll,sp_pitch,north_m,east_m
0.0,1,1,100,-33,0,0,0,0,0,0
0.3,1,1,90,-33,0,0,0,0,0,0
0.6,1,1,80,-33,0,0,0,0,0,0
0.9,1,1,70,-33,0,0,0,0,0,0",
    )
    .expect("a recording");
    let stats = LapStats::from_recording(&recording).expect("lap stats");
    check!(stats.peak_sink_mps == 0.0);
}

/// Sinks 4 m and climbs back, every 8 s.
fn sag_m(time_s: f32) -> f32 {
    100.0 - 4.0 * (time_s * core::f32::consts::FRAC_PI_4).sin()
}

/// A sag the airframe climbs back from within 30 s is a dip; a descent it doesn't climb back
/// from isn't, nor one recovered only after 30 s. Holding the handoff's altitude before the
/// sag doesn't end it.
#[test]
fn measures_the_dip_after_the_handoff() {
    // (name, altitude profile, expected dip m)
    let rows: [(&str, Profile, Option<f32>); 5] = [
        ("sag", sag_m, Some(4.0)),
        (
            "level, then a sag",
            |t| sag_m((t - 1.0).max(0.0)),
            Some(4.0),
        ),
        ("descent", |t| 100.0 - 4.0 * t.min(25.0), None),
        (
            "recovered after 30 s",
            |t| 90.0 + (t - 32.0).abs().min(10.0),
            None,
        ),
        ("climb", |t| 100.0 + t, Some(0.0)),
    ];
    for (name, profile, expected) in rows {
        let dip = stats(&plane_profile(40.0, profile)).handoff_dip_m;
        check!(
            dip.map(|d| (d * 100.0).round() / 100.0) == expected,
            "{name}: {dip:?}"
        );
    }
}

/// Tracking RMS reads the setpoint error in degrees over rows with a setpoint; peak bank is the
/// largest |roll| in plane, either side.
#[test]
fn measures_tracking_and_bank_in_plane() {
    let mut ticks = vec![
        Tick {
            sp_roll_rad: 0.01,
            sp_pitch_rad: -0.02,
            roll_rad: -0.4,
            ..PLANE
        };
        5
    ];
    // No setpoint: left out of the RMS whatever the attitude.
    ticks.push(Tick {
        sp_roll_rad: f32::NAN,
        sp_pitch_rad: f32::NAN,
        pitch_rad: 1.0,
        ..PLANE
    });
    // A copter row's bank isn't plane bank.
    ticks.push(Tick {
        mode: 0,
        roll_rad: 0.9,
        ..PLANE
    });
    let stats = stats(&ticks);
    assert_relative_eq!(stats.roll_rms_deg, 0.41_f32.to_degrees(), epsilon = 1e-3);
    assert_relative_eq!(stats.pitch_rms_deg, 0.02_f32.to_degrees(), epsilon = 1e-3);
    assert_relative_eq!(stats.peak_bank_deg, 0.4_f32.to_degrees(), epsilon = 1e-3);
}

/// Touchdown is the last armed row's distance from the first row, not the last row's.
#[test]
fn measures_touchdown_from_the_start() {
    let ticks = [
        Tick {
            north_m: 10.0,
            east_m: 20.0,
            ..PLANE
        },
        Tick {
            north_m: 13.0,
            east_m: 24.0,
            mode: 0,
            ..PLANE
        },
        Tick {
            north_m: 50.0,
            east_m: 50.0,
            armed: false,
            mode: 0,
            ..PLANE
        },
    ];
    assert_relative_eq!(stats(&ticks).touchdown_m, 5.0, epsilon = 1e-4);
}

/// A recording without a `mode` column, a lap that never reaches plane, and one never armed
/// have no metrics.
#[test]
fn rejects_laps_without_plane_flight() {
    let copter = Recording::parse(
        "wall_s,armed,roll,pitch,altitude,sp_roll,sp_pitch,north_m,east_m\n0,1,0,0,1,0,0,0,0",
    )
    .expect("a recording");
    check!(let Err(LapError::Recording(RecordingError::MissingColumn("mode"))) = LapStats::from_recording(&copter));
    let hover = lap(&[Tick { mode: 0, ..PLANE }]);
    check!(let Err(LapError::NoPlaneFlight) = LapStats::from_recording(&hover));
    let disarmed = lap(&[Tick {
        armed: false,
        ..PLANE
    }]);
    check!(let Err(LapError::NeverArmed) = LapStats::from_recording(&disarmed));
}

/// A table row has a cell per header column, every metric in the header's order, a missing dip as "—", and the file's
/// stem as its name.
#[test]
fn formats_a_table_row() {
    let stats = LapStats {
        clock: Clock::Sim,
        plane_s: 426.2,
        peak_sink_mps: 3.524,
        handoff_dip_m: Some(4.04),
        roll_rms_deg: 1.701,
        pitch_rms_deg: 0.594,
        peak_bank_deg: 22.24,
        touchdown_m: 0.158,
    };
    check!(
        table_row(&run_name(Path::new("runs/537-tB.csv")), &stats)
            == "| 537-tB | sim | 426 s | 3.52 m/s | 4.0 m | 1.70° / 0.59° | 22.2° | 0.16 m |"
    );
    let descent = LapStats {
        handoff_dip_m: None,
        ..stats
    };
    check!(table_row("d", &descent).contains("| — |"));
    for line in TABLE_HEADER.lines() {
        check!(line.matches('|').count() == table_row("d", &stats).matches('|').count());
    }
}

/// JSON's numbers rebuild the markdown row, a missing dip as null; CSV carries JSON's values
/// (`report`'s tests).
#[test]
fn machine_formats_carry_the_table_numbers() {
    let laid = LapStats {
        clock: Clock::Sim,
        plane_s: 426.2,
        peak_sink_mps: 3.524,
        handoff_dip_m: Some(4.04),
        roll_rms_deg: 1.701,
        pitch_rms_deg: 0.594,
        peak_bank_deg: 22.24,
        touchdown_m: 0.158,
    };
    let descent = LapStats {
        handoff_dip_m: None,
        ..laid
    };
    let on_the_wall = LapStats {
        clock: Clock::Wall,
        ..laid
    };
    for stats in [laid, descent, on_the_wall] {
        let markdown = table_row("537-tB", &stats);
        let mut output = Output::new(Format::Json, TABLE_HEADER);
        let line = output.row("537-tB", &markdown, &stats.fields());
        let values: serde_json::Value = serde_json::from_str(&line).expect("JSON");
        check!(values["run"] == "537-tB");
        check!(values["clock"] == stats.clock.name());
        check!(values["handoff_dip_m"].is_null() == stats.handoff_dip_m.is_none());
        check!(
            table_row("537-tB", &from_json(&values)) == markdown,
            "{line}"
        );
    }
}

/// The metrics a JSON line holds, each by its column name.
fn from_json(values: &serde_json::Value) -> LapStats {
    let number = |name: &str| values[name].as_f64().map(|value| value as f32);
    let required = |name: &str| number(name).expect(name);
    let clock = match values["clock"].as_str() {
        Some("sim") => Clock::Sim,
        Some("wall") => Clock::Wall,
        other => panic!("clock {other:?}"),
    };
    LapStats {
        clock,
        plane_s: required("plane_s"),
        peak_sink_mps: required("peak_sink_mps"),
        handoff_dip_m: number("handoff_dip_m"),
        roll_rms_deg: required("roll_rms_deg"),
        pitch_rms_deg: required("pitch_rms_deg"),
        peak_bank_deg: required("peak_bank_deg"),
        touchdown_m: required("touchdown_m"),
    }
}

/// Markdown unless `--format` says otherwise.
#[test]
fn prints_markdown_by_default() {
    for (flags, format) in [
        (&[][..], Some(Format::Markdown)),
        (&["--format", "csv"][..], Some(Format::Csv)),
        (&["--format", "json"][..], Some(Format::Json)),
        (&["--format", "xml"][..], None),
    ] {
        let args = ["lap_stats", "a.csv"].iter().chain(flags);
        let parsed = Args::try_parse_from(args).ok().map(|args| args.format);
        check!(parsed == format, "{flags:?}");
    }
}

/// The tailsitter and quadplane sets' recordings, loop fields and all, give a lap's metrics.
#[test]
fn reads_the_recorders_plane_column_sets() {
    use lapwing::nalgebra::UnitQuaternion;
    use lapwing::{FlightMode, Vec3};
    use lapwing_sitl::recorder::{QuadPlaneColumns, TailsitterColumns};

    let ticks = [
        recorded::tick(FlightMode::Copter, Vec3::new(0.0, 0.0, 10.0)),
        recorded::tick(FlightMode::Plane, Vec3::new(30.0, 40.0, 50.0)),
    ];
    let tailsitter = TailsitterColumns {
        view: UnitQuaternion::identity(),
    };
    let csvs = [
        ("tailsitter", recorded::csv(tailsitter, &ticks)),
        ("quadplane", recorded::csv(QuadPlaneColumns, &ticks)),
    ];
    for (set, csv) in csvs {
        let recording = Recording::parse(&csv).expect("a recording");
        let stats = LapStats::from_recording(&recording);
        check!(
            stats.as_ref().map(|s| s.touchdown_m).ok() == Some(50.0),
            "{set}: {stats:?}"
        );
    }
}

/// An X-Plane recording is timed by its simulator time, not `wall_s`: plane time and the
/// sink's window span X-Plane's seconds (#790). Its rows here come a few microseconds apart on
/// the wall, so over `wall_s` the lap would read no plane time and no sink.
#[test]
fn times_a_recording_by_its_simulator_clock() {
    use lapwing::{FlightMode, Vec3};
    use lapwing_sitl::recorder::{QuadPlaneColumns, SimTimeColumns};

    let mut sinking = recorded::tick(FlightMode::Plane, Vec3::new(0.0, 0.0, 50.0));
    sinking.state.velocity_mps.z = -5.0;
    let ticks = vec![sinking; 12];
    let mut tick = 0.0_f32;
    let x_plane = SimTimeColumns::new(QuadPlaneColumns, move || {
        let sim_time_s = 100.0 + TICK_S * tick;
        tick += 1.0;
        sim_time_s
    });

    let recording = Recording::parse(&recorded::csv(x_plane, &ticks)).expect("a recording");
    let stats = LapStats::from_recording(&recording).expect("lap stats");
    check!(stats.clock == Clock::Sim);
    assert_relative_eq!(stats.plane_s, 1.1, epsilon = 1e-3);
    assert_relative_eq!(stats.peak_sink_mps, 5.0, epsilon = 1e-3);
}

/// A non-finite simulator time in any row, the first plane row's or a later one's, fails the
/// lap rather than reading a NaN plane time or no sink, or mixing in `wall_s`.
#[test]
fn rejects_a_non_finite_simulator_time() {
    use lapwing::{FlightMode, Vec3};
    use lapwing_sitl::recorder::{QuadPlaneColumns, SimTimeColumns};

    let ticks = vec![recorded::tick(FlightMode::Plane, Vec3::new(0.0, 0.0, 50.0)); 4];
    // (row whose time is bad, its time)
    let rows = [(0, f32::NAN), (2, f32::NAN), (3, f32::INFINITY)];
    for (bad_row, bad_time_s) in rows {
        let mut row = 0;
        let x_plane = SimTimeColumns::new(QuadPlaneColumns, move || {
            let time_s = if row == bad_row {
                bad_time_s
            } else {
                100.0 + TICK_S * row as f32
            };
            row += 1;
            time_s
        });
        let recording = Recording::parse(&recorded::csv(x_plane, &ticks)).expect("a recording");
        let result = LapStats::from_recording(&recording);
        check!(
            matches!(result, Err(LapError::NonFiniteSimTime(n)) if n == bad_row + 1),
            "row {bad_row}: {result:?}"
        );
    }
}

/// A recording with its run metadata beside it (`<stem>.meta.json`) reads as one without.
#[test]
fn reads_a_recording_with_run_meta_beside_it() {
    use lapwing::{FlightMode, Vec3};
    use lapwing_sitl::recorder::QuadPlaneColumns;

    let ticks = [
        recorded::tick(FlightMode::Copter, Vec3::new(0.0, 0.0, 10.0)),
        recorded::tick(FlightMode::Plane, Vec3::new(30.0, 40.0, 50.0)),
    ];
    let path = recorded::write_run("lap-stats-meta", &recorded::csv(QuadPlaneColumns, &ticks));

    let stats = read(&path);
    std::fs::remove_dir_all(path.parent().expect("a dir")).expect("dir removed");

    check!(
        stats.as_ref().map(|s| s.touchdown_m).ok() == Some(50.0),
        "{stats:?}"
    );
}
