use approx::assert_relative_eq;
use assert2::check;

use super::*;

#[path = "../common/recorded.rs"]
mod recorded;

const HEADER: &str = "wall_s,failsafe,roll_rate,pitch_rate,roll,pitch,altitude,sp_p,sp_q";

/// Tick spacing of the synthetic flips, in s: 256 rows a second, every time exact in `f32`, so
/// no row sits on a threshold by rounding.
const TICK_S: f32 = 1.0 / 256.0;

/// One tick of a synthetic flip; `sp_*` NaN means no body-rate setpoint.
#[derive(Clone, Copy)]
struct Tick {
    failsafe: f32,
    roll_rate_radps: f32,
    pitch_rate_radps: f32,
    roll_rad: f32,
    pitch_rad: f32,
    altitude_m: f32,
    sp_p_radps: f32,
    sp_q_radps: f32,
}

/// Level at 70 m on the primary, no rate setpoint.
const HOVER: Tick = Tick {
    failsafe: 0.0,
    roll_rate_radps: 0.0,
    pitch_rate_radps: 0.0,
    roll_rad: 0.0,
    pitch_rad: 0.0,
    altitude_m: 70.0,
    sp_p_radps: f32::NAN,
    sp_q_radps: f32::NAN,
};

/// A recording of `seconds` of ticks [`TICK_S`] apart, each `tick(time_s)`; `None` drops the
/// row.
fn recording(seconds: f32, tick: impl Fn(f32) -> Option<Tick>) -> Recording {
    let mut csv = format!("{HEADER}\n");
    for i in 0..=(seconds / TICK_S) as usize {
        let time_s = i as f32 * TICK_S;
        let Some(t) = tick(time_s) else {
            continue;
        };
        csv += &format!(
            "{time_s},{},{},{},{},{},{},{},{}\n",
            t.failsafe,
            t.roll_rate_radps,
            t.pitch_rate_radps,
            t.roll_rad,
            t.pitch_rad,
            t.altitude_m,
            t.sp_p_radps,
            t.sp_q_radps
        );
    }
    Recording::parse(&csv).expect("a recording")
}

/// When the synthetic stream starts, in s.
const STREAM_S: f32 = 1.0;
/// When the synthetic hold takes over, in s.
const HOLD_S: f32 = 1.625;
/// The roll at the hold, in rad (172°), which the hold takes out over [`RIGHTING_S`].
const HOLD_ROLL_RAD: f32 = 3.0;
const RIGHTING_S: f32 = 0.75;

/// A 360°/s roll flip: a link loss under waypoint flight at 0.25 s (back at 0.5 s), the stream
/// from [`STREAM_S`], the hold at [`HOLD_S`] righting the roll linearly over [`RIGHTING_S`],
/// the altitude falling 4 m to its lowest at 2 s and back by 3 s, a 401°/s roll-rate spike
/// after the hold and a 573°/s one past the peak window, and a NaN altitude cell mid-stream.
fn flip(time_s: f32) -> Tick {
    let altitude_m = if (STREAM_S..3.0).contains(&time_s) {
        70.0 - 4.0 * (1.0 - (time_s - 2.0).abs())
    } else {
        70.0
    };
    if time_s < STREAM_S {
        let failsafe = if (0.25..0.5).contains(&time_s) {
            1.0
        } else {
            0.0
        };
        return Tick { failsafe, ..HOVER };
    }
    if time_s < HOLD_S {
        return Tick {
            roll_rate_radps: 360_f32.to_radians(),
            roll_rad: 4.0 * (time_s - STREAM_S),
            altitude_m: if time_s == 1.5 { f32::NAN } else { altitude_m },
            sp_p_radps: 360_f32.to_radians(),
            sp_q_radps: 0.0,
            ..HOVER
        };
    }
    let into_hold_s = time_s - HOLD_S;
    let roll_rate_radps = match into_hold_s {
        0.25..0.3 => 7.0,
        4.0..4.1 => 10.0,
        _ if into_hold_s < RIGHTING_S => -HOLD_ROLL_RAD / RIGHTING_S,
        _ => 0.0,
    };
    Tick {
        failsafe: 1.0,
        roll_rate_radps,
        pitch_rate_radps: if into_hold_s < 0.5 { -0.5 } else { 0.0 },
        roll_rad: (HOLD_ROLL_RAD * (1.0 - into_hold_s / RIGHTING_S)).max(0.0),
        altitude_m,
        ..HOVER
    }
}

fn stats(recording: &Recording) -> FlipStats {
    FlipStats::from_recording(recording).expect("flip stats")
}

/// Every metric on a known flip, timed from the stream that handed over, not the earlier
/// link loss's hold.
#[test]
fn measures_a_flip() {
    let stats = stats(&recording(20.0, |t| Some(flip(t))));
    assert_relative_eq!(stats.stream_roll_degps, 360.0, epsilon = 1e-3);
    check!(stats.stream_pitch_degps == 0.0);
    assert_relative_eq!(stats.stream_to_hold_s, HOLD_S - STREAM_S, epsilon = 1e-6);
    assert_relative_eq!(stats.tilt_at_hold_deg, 3_f32.to_degrees(), epsilon = 1e-3);
    // The NaN altitude cell mid-stream is skipped, not the lowest.
    assert_relative_eq!(stats.height_lost_m, 4.0, epsilon = 1e-4);
    // The roll falls through 10° at 0.75 × (1 − 10° / 3 rad) = 0.706 s after the hold; the
    // last row past it is the tick before.
    let level_s = RIGHTING_S * (1.0 - LEVEL_TILT_DEG.to_radians() / HOLD_ROLL_RAD);
    let level_s = (((HOLD_S + level_s) / TICK_S).floor() * TICK_S) - HOLD_S;
    assert_relative_eq!(stats.level_s.expect("level"), level_s, epsilon = 1e-6);
    // The spike past 3 s after the hold is outside the peak window.
    assert_relative_eq!(
        stats.peak_roll_rate_degps,
        7_f32.to_degrees(),
        epsilon = 1e-3
    );
    assert_relative_eq!(
        stats.peak_pitch_rate_degps,
        0.5_f32.to_degrees(),
        epsilon = 1e-3
    );
    check!(stats.slowest_second_rows == Some(256));
}

/// A flip about pitch reads its rate from `sp_q`, and the table names the axis.
#[test]
fn reads_a_pitch_flip() {
    let recording = recording(20.0, |time_s| {
        let tick = flip(time_s);
        Some(if tick.sp_p_radps.is_finite() {
            Tick {
                sp_p_radps: 0.0,
                sp_q_radps: -300_f32.to_radians(),
                ..tick
            }
        } else {
            tick
        })
    });
    let stats = stats(&recording);
    assert_relative_eq!(stats.stream_pitch_degps, -300.0, epsilon = 1e-3);
    check!(table_row("pitch", &stats).starts_with("| pitch | pitch -300°/s | 0.62 s |"));
    // The peak column is the flip's axis: the pitch rate's 29°/s, not the roll's 401°/s.
    check!(table_row("pitch", &stats).ends_with("| 29°/s | 256 |"));
}

/// Level is none while the last row is still past 10° (a crash, or a recording that ended),
/// and 0 when the hold starts within it. The slowest second needs a 1 s span inside the
/// recording.
#[test]
fn level_and_slowest_second_need_the_recording_to_reach_them() {
    let ended = stats(&recording(1.9, |t| Some(flip(t))));
    check!(ended.level_s.is_none());
    check!(ended.slowest_second_rows.is_none());

    let crashed = stats(&recording(20.0, |time_s| {
        let tick = flip(time_s);
        Some(if time_s >= HOLD_S {
            Tick {
                roll_rad: HOLD_ROLL_RAD,
                ..tick
            }
        } else {
            tick
        })
    }));
    check!(crashed.level_s.is_none());

    let level_at_hold = stats(&recording(20.0, |time_s| {
        let tick = flip(time_s);
        Some(Tick {
            roll_rad: tick.roll_rad.min(0.1),
            ..tick
        })
    }));
    check!(level_at_hold.level_s == Some(0.0));
}

/// The slowest second counts the rows a stalled tick drops.
#[test]
fn slowest_second_counts_dropped_rows() {
    let dropped = recording(20.0, |time_s| {
        let stalled = (1.25..1.25 + 10.0 * TICK_S).contains(&time_s);
        (!stalled).then(|| flip(time_s))
    });
    check!(stats(&dropped).slowest_second_rows == Some(246));
}

/// No metrics without a body-rate stream handed to a hold: none streamed, or the stream never
/// cut.
#[test]
fn rejects_a_recording_without_a_handed_over_stream() {
    let never_streamed = recording(20.0, |time_s| {
        Some(Tick {
            sp_p_radps: f32::NAN,
            sp_q_radps: f32::NAN,
            ..flip(time_s)
        })
    });
    let never_cut = recording(20.0, |time_s| {
        let tick = flip(time_s);
        Some(if time_s >= STREAM_S {
            Tick {
                failsafe: 0.0,
                ..tick
            }
        } else {
            tick
        })
    });
    for (name, recording) in [("never streamed", never_streamed), ("never cut", never_cut)] {
        let result = FlipStats::from_recording(&recording);
        check!(matches!(result, Err(FlipError::NoStream)), "{name}");
    }
}

/// A recording without a column the metrics read says which.
#[test]
fn rejects_a_recording_missing_a_column() {
    let recording = Recording::parse("wall_s,failsafe,roll_rate\n0,0,0\n").expect("a recording");
    let error = FlipStats::from_recording(&recording).expect_err("a missing column");
    check!(error.to_string() == "no `pitch_rate` column");
}

/// Tilt is the up axis's angle from vertical, whichever way it leans.
#[test]
fn tilt_is_the_angle_from_vertical() {
    // (roll_rad, pitch_rad, tilt_deg)
    let rows = [
        (0.0, 0.0, 0.0),
        (0.5, 0.0, 0.5_f32.to_degrees()),
        (0.0, -0.5, 0.5_f32.to_degrees()),
        (core::f32::consts::PI, 0.0, 180.0),
        (-3.0, 0.0, 3_f32.to_degrees()),
    ];
    for (roll_rad, pitch_rad, tilt_deg) in rows {
        let sample = Sample {
            time_s: 0.0,
            failsafe: 0.0,
            roll_rate_radps: 0.0,
            pitch_rate_radps: 0.0,
            roll_rad,
            pitch_rad,
            altitude_m: 0.0,
            sp_roll_rate_radps: f32::NAN,
            sp_pitch_rate_radps: f32::NAN,
        };
        assert_relative_eq!(sample.tilt_deg(), tilt_deg, epsilon = 1e-3);
    }
}

/// CSV and JSON carry the table's figures under their unit-suffixed names, none as `null`.
#[test]
fn machine_formats_carry_the_table_numbers() {
    let stats = FlipStats {
        level_s: None,
        slowest_second_rows: None,
        ..stats(&recording(20.0, |t| Some(flip(t))))
    };
    let names: Vec<String> = stats.fields().into_iter().map(|(name, _)| name).collect();
    check!(
        names
            == [
                "stream_roll_degps",
                "stream_pitch_degps",
                "stream_to_hold_s",
                "tilt_at_hold_deg",
                "height_lost_m",
                "level_s",
                "peak_roll_rate_degps",
                "peak_pitch_rate_degps",
                "slowest_second_rows",
            ]
    );
    let mut json = Output::new(Format::Json, TABLE_HEADER);
    let line = json.row("flip", "", &stats.fields());
    let value: Value = serde_json::from_str(&line).expect("JSON");
    check!(value["level_s"].is_null());
    check!(value["slowest_second_rows"].is_null());
    check!(value["stream_to_hold_s"] == 0.625);
    check!(value["height_lost_m"] == 4.0);
    check!(table_row("flip", &stats).contains("| — | 401°/s | — |"));
}

/// A recording the copter column set writes (`CopterColumns`, the companion examples') gives
/// the metrics: a body-rate stream, then the fallback.
#[test]
fn reads_the_recorders_copter_column_set() {
    use lapwing::{BodyRateSetpoint, FailsafeState, FlightMode, Setpoint, Vec3};
    use lapwing_sitl::recorder::CopterColumns;

    let fallback = recorded::tick(FlightMode::Copter, Vec3::new(0.0, 0.0, 70.0));
    let mut streaming = fallback.clone();
    streaming.failsafe = Some(FailsafeState::Primary);
    streaming.setpoint = Setpoint::BodyRate(BodyRateSetpoint {
        roll_radps: 2.0,
        ..Default::default()
    });
    let csv = recorded::csv(CopterColumns, &[streaming.clone(), streaming, fallback]);
    let stats = FlipStats::from_recording(&Recording::parse(&csv).expect("a recording"));
    check!(
        stats.as_ref().map(|s| s.stream_roll_degps).ok() == Some(2_f32.to_degrees()),
        "{stats:?}"
    );
}

/// #892's p360 run (`sandbox/892/p360.csv`, built from #902's head cb5b6533), trimmed to the
/// columns `flip_stats` reads from 0.5 s before the stream to 3.2 s after the hold, gives
/// #892's row: 174°, 5.4 m, 0.69 s (box 2 of #907). The trim keeps every metric's rows: the
/// lowest point is 1.04 s after the hold, level 0.69 s, the peak 0.29 s.
#[test]
fn reproduces_the_p360_row() {
    let csv = include_str!("p360-flip.csv");
    let stats = stats(&Recording::parse(csv).expect("a recording"));
    assert_relative_eq!(stats.stream_to_hold_s, 0.616, epsilon = 0.002);
    assert_relative_eq!(stats.tilt_at_hold_deg, 174.50, epsilon = 0.02);
    assert_relative_eq!(stats.height_lost_m, 5.406, epsilon = 0.005);
    assert_relative_eq!(stats.level_s.expect("level"), 0.688, epsilon = 0.002);
    assert_relative_eq!(stats.peak_roll_rate_degps, 415.7, epsilon = 0.2);
    check!(stats.slowest_second_rows == Some(250));
    check!(
        table_row("p360", &stats)
            == "| p360 | roll 360°/s | 0.62 s | 174° | 5.4 m | 0.69 s | 416°/s | 250 |"
    );
}

/// A CSV on disk reads into its metrics; a missing one is a read error.
#[test]
fn reads_a_recording_from_disk() {
    let path = recorded::write_run("flip-stats-read", include_str!("p360-flip.csv"));
    check!(read(&path).map(|s| s.slowest_second_rows).ok() == Some(Some(250)));
    let missing = path.with_file_name("missing.csv");
    check!(matches!(read(&missing), Err(FlipError::Read(_))));
    if let Some(dir) = path.parent() {
        std::fs::remove_dir_all(dir).expect("temp dir removed");
    }
}

/// Markdown by default; `--format` picks CSV or JSON; one CSV at least.
#[test]
fn parses_the_command_line() {
    for (line, format) in [
        ("flip_stats a.csv", Some(Format::Markdown)),
        ("flip_stats --format csv a.csv b.csv", Some(Format::Csv)),
        ("flip_stats --format json a.csv", Some(Format::Json)),
        ("flip_stats --format xml a.csv", None),
        ("flip_stats", None),
    ] {
        let parsed = Args::try_parse_from(line.split_whitespace()).ok();
        check!(parsed.map(|args| args.format) == format, "{line}");
    }
}

/// Height lost counts from the stream's first row: a sink during the stream, before the hold,
/// is part of it.
#[test]
fn height_lost_counts_from_the_stream_start() {
    // 10 m down to its lowest at 1.25 s, mid-stream, and back up by the hold.
    let sank_in_the_stream = recording(20.0, |time_s| {
        let tick = flip(time_s);
        let altitude_m = if (STREAM_S..HOLD_S).contains(&time_s) {
            70.0 - 10.0 * (1.0 - (time_s - 1.25).abs() / 0.25).max(0.0)
        } else {
            70.0
        };
        Some(Tick { altitude_m, ..tick })
    });
    assert_relative_eq!(
        stats(&sank_in_the_stream).height_lost_m,
        10.0,
        epsilon = 1e-4
    );
}

/// A NaN attitude isn't level: rows without one count as tilted, so they push level later or,
/// to the end, leave none.
#[test]
fn nan_attitude_is_not_level() {
    let nan_from = |from_s: f32, to_s: f32| {
        recording(20.0, move |time_s| {
            let tick = flip(time_s);
            Some(if (from_s..to_s).contains(&time_s) {
                Tick {
                    roll_rad: f32::NAN,
                    ..tick
                }
            } else {
                tick
            })
        })
    };
    let never = stats(&nan_from(HOLD_S, 21.0));
    check!(never.level_s.is_none());
    check!(never.tilt_at_hold_deg.is_nan());
    // NaN from 1 s after the hold for 0.5 s: level once it ends, 1.5 s after the hold less a
    // tick.
    let late = stats(&nan_from(HOLD_S + 1.0, HOLD_S + 1.5));
    assert_relative_eq!(late.level_s.expect("level"), 1.5 - TICK_S, epsilon = 1e-6);
}
