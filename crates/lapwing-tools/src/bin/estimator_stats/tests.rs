use approx::assert_relative_eq;
use assert2::check;

use super::*;

#[path = "../common/recorded.rs"]
mod recorded;

const HEADER: &str = "wall_s,armed,true_heading,true_altitude,true_climb_mps,est_heading,est_altitude,est_climb_mps,tilt_error_deg,est_tilt_ok,est_heading_ok,est_vertical_ok,est_horizontal_ok,true_north_m,true_east_m,est_north_m,est_east_m";

/// Tick spacing of the synthetic runs, in s: 10 rows per wall-clock second.
const TICK_S: f32 = 0.1;

/// One tick of a synthetic run.
#[derive(Clone, Copy)]
struct Tick {
    armed: bool,
    true_heading_rad: f32,
    true_altitude_m: f32,
    true_climb_mps: f32,
    est_heading_rad: f32,
    est_altitude_m: f32,
    est_climb_mps: f32,
    tilt_error_deg: f32,
    health: [bool; 4],
    /// North and east, in m.
    true_position_m: [f32; 2],
    est_position_m: [f32; 2],
}

/// Armed at 10 m, the estimate on the truth, every flag trusted but horizontal.
const FLYING: Tick = Tick {
    armed: true,
    true_heading_rad: 0.0,
    true_altitude_m: 10.0,
    true_climb_mps: 0.0,
    est_heading_rad: 0.0,
    est_altitude_m: 10.0,
    est_climb_mps: 0.0,
    tilt_error_deg: 0.0,
    health: [true, true, true, false],
    true_position_m: [0.0, 0.0],
    est_position_m: [f32::NAN, f32::NAN],
};

/// Disarmed on the ground at 0 m.
const GROUND: Tick = Tick {
    armed: false,
    true_altitude_m: 0.0,
    est_altitude_m: 0.0,
    ..FLYING
};

/// A recording of `ticks`, [`TICK_S`] apart from 0 s.
fn recording(ticks: &[Tick]) -> Recording {
    let flag = |on: bool| u8::from(on);
    let rows: String = ticks
        .iter()
        .enumerate()
        .map(|(i, t)| {
            format!(
                "\n{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{}",
                i as f32 * TICK_S,
                flag(t.armed),
                t.true_heading_rad,
                t.true_altitude_m,
                t.true_climb_mps,
                t.est_heading_rad,
                t.est_altitude_m,
                t.est_climb_mps,
                t.tilt_error_deg,
                flag(t.health[0]),
                flag(t.health[1]),
                flag(t.health[2]),
                flag(t.health[3]),
                t.true_position_m[0],
                t.true_position_m[1],
                t.est_position_m[0],
                t.est_position_m[1],
            )
        })
        .collect();
    Recording::parse(&format!("{HEADER}{rows}")).expect("a recording")
}

/// `n` copies of `tick`.
fn repeat(tick: Tick, n: usize) -> Vec<Tick> {
    vec![tick; n]
}

fn stats(ticks: &[Tick]) -> EstimatorStats {
    EstimatorStats::from_recording(&recording(ticks)).expect("figures")
}

/// Each error's RMS and worst |error|, over the airborne rows.
#[test]
fn measures_each_error_over_the_airborne_rows() {
    let off = |tilt_deg: f32, heading_rad: f32, altitude_m: f32, climb_mps: f32| Tick {
        tilt_error_deg: tilt_deg,
        est_heading_rad: heading_rad,
        est_altitude_m: 10.0 + altitude_m,
        est_climb_mps: climb_mps,
        ..FLYING
    };
    // On the ground, far off: ignored.
    let mut ticks = repeat(
        Tick {
            tilt_error_deg: 90.0,
            est_altitude_m: 50.0,
            ..GROUND
        },
        5,
    );
    ticks.extend([off(3.0, 0.1, -0.3, 0.4), off(4.0, -0.2, 0.4, -0.3)]);
    let stats = stats(&ticks);

    assert_relative_eq!(stats.tilt_deg.rms, 12.5_f32.sqrt(), epsilon = 1e-5);
    check!(stats.tilt_deg.worst == 4.0);
    assert_relative_eq!(
        stats.heading_deg.rms,
        0.025_f32.sqrt().to_degrees(),
        epsilon = 1e-3
    );
    assert_relative_eq!(
        stats.heading_deg.worst,
        0.2_f32.to_degrees(),
        epsilon = 1e-3
    );
    assert_relative_eq!(stats.height_m.rms, 0.125_f32.sqrt(), epsilon = 1e-5);
    assert_relative_eq!(stats.height_m.worst, 0.4, epsilon = 1e-5);
    assert_relative_eq!(stats.climb_mps.rms, 0.125_f32.sqrt(), epsilon = 1e-5);
    assert_relative_eq!(stats.climb_mps.worst, 0.4, epsilon = 1e-5);
}

/// The estimate's and the truth's positions each count from their own on the first row the
/// estimate has one: a start away from the simulator's origin, and the estimate's offset at
/// that row, aren't errors.
#[test]
fn measures_the_horizontal_error_from_the_estimates_start() {
    let at = |true_position_m: [f32; 2], est_position_m: [f32; 2]| Tick {
        true_position_m,
        est_position_m,
        ..FLYING
    };
    let ticks = [
        // No estimated position yet: no start, and no error.
        Tick {
            true_position_m: [100.0, 50.0],
            ..GROUND
        },
        // The start: the truth 100 m north and 50 m east of the simulator's origin, the
        // estimate 1 m north of its own.
        Tick {
            true_position_m: [100.0, 50.0],
            est_position_m: [1.0, 0.0],
            ..GROUND
        },
        at([110.0, 50.0], [11.0, 0.0]),          // on: 0 m
        at([110.0, 50.0], [14.0, 4.0]),          // 3 m north, 4 m east: 5 m
        at([110.0, 50.0], [f32::NAN, f32::NAN]), // lost: skipped
    ];
    let stats = stats(&ticks);
    assert_relative_eq!(stats.horizontal_m.rms, 12.5_f32.sqrt(), epsilon = 1e-5);
    assert_relative_eq!(stats.horizontal_m.worst, 5.0, epsilon = 1e-5);
}

/// The reference filter has no position, and a recording before the estimated position was
/// recorded has no columns for it: no horizontal figure, not a perfect one.
#[test]
fn reads_no_horizontal_error_without_an_estimated_position() {
    let unplaced = stats(&[GROUND, FLYING]).horizontal_m;
    check!(
        unplaced.rms.is_nan() && unplaced.worst.is_nan(),
        "{unplaced:?}"
    );

    let header = HEADER.split(",true_north_m").next().expect("a header");
    let csv = format!("{header}\n0.0,1,0,0,0,0,0,0,0,1,1,1,0\n0.1,1,0,10,0,0,10,0,0,1,1,1,0");
    let recording = Recording::parse(&csv).expect("a recording");
    let old = EstimatorStats::from_recording(&recording).expect("figures");
    check!(
        old.horizontal_m.rms.is_nan() && old.horizontal_m.worst.is_nan(),
        "{old:?}"
    );
}

/// Headings either side of north are a few degrees apart, not nearly 360.
#[test]
fn wraps_the_heading_error_across_north() {
    for (truth_deg, estimate_deg, error_deg) in [
        (179.0, -179.0, 2.0),
        (-179.0, 179.0, 2.0),
        (1.0, 359.0, 2.0),
        (90.0, 80.0, 10.0),
    ] {
        let tick = Tick {
            true_heading_rad: f32::to_radians(truth_deg),
            est_heading_rad: f32::to_radians(estimate_deg),
            ..FLYING
        };
        let stats = stats(&[GROUND, tick]);
        assert_relative_eq!(stats.heading_deg.worst, error_deg, epsilon = 1e-3);
    }
}

/// Disarmed rows, and armed rows within 0.5 m of the start, aren't airborne.
#[test]
fn counts_only_armed_rows_clear_of_the_ground() {
    for (name, tick, airborne) in [
        (
            "disarmed aloft",
            Tick {
                armed: false,
                ..FLYING
            },
            false,
        ),
        (
            "armed at 0.4 m",
            Tick {
                true_altitude_m: 0.4,
                ..FLYING
            },
            false,
        ),
        (
            "armed at 0.6 m",
            Tick {
                true_altitude_m: 0.6,
                ..FLYING
            },
            true,
        ),
    ] {
        let result = EstimatorStats::from_recording(&recording(&[GROUND, tick, tick]));
        check!(result.is_ok() == airborne, "{name}");
    }
}

/// The start's height, not 0 m, is the ground: a field above sea level still has a floor.
#[test]
fn takes_the_ground_from_the_first_row() {
    let raised = |tick: Tick| Tick {
        true_altitude_m: tick.true_altitude_m + 100.0,
        est_altitude_m: tick.est_altitude_m + 100.0,
        ..tick
    };
    let mut ticks = repeat(raised(GROUND), 3);
    ticks.extend(repeat(
        Tick {
            armed: true,
            ..raised(GROUND)
        },
        3,
    ));
    check!(matches!(
        EstimatorStats::from_recording(&recording(&ticks)),
        Err(StatsError::NeverAirborne)
    ));
    ticks.extend(repeat(raised(FLYING), 3));
    check!(EstimatorStats::from_recording(&recording(&ticks)).is_ok());
}

/// Airborne time adds only the flights, not the time on the ground between them.
#[test]
fn times_only_the_flights() {
    let mut ticks = repeat(GROUND, 3);
    ticks.extend(repeat(FLYING, 11)); // 1.0 s
    ticks.extend(repeat(GROUND, 20));
    ticks.extend(repeat(FLYING, 6)); // 0.5 s
    assert_relative_eq!(stats(&ticks).airborne_s, 1.5, epsilon = 1e-4);
}

/// A NaN error cell (an estimate not yet made) adds nothing.
#[test]
fn skips_nan_errors() {
    let unmade = Tick {
        est_altitude_m: f32::NAN,
        tilt_error_deg: f32::NAN,
        ..FLYING
    };
    let stats = stats(&[
        GROUND,
        unmade,
        Tick {
            est_altitude_m: 10.5,
            tilt_error_deg: 2.0,
            ..FLYING
        },
    ]);
    check!(
        stats.tilt_deg
            == ErrorStats {
                rms: 2.0,
                worst: 2.0
            }
    );
    check!(
        stats.height_m
            == ErrorStats {
                rms: 0.5,
                worst: 0.5
            }
    );
}

/// Each flag's share of the airborne rows, and its switches over the whole run.
#[test]
fn reports_each_health_flags_share_and_switches() {
    let untrusted_tilt = Tick {
        health: [false, true, true, false],
        ..FLYING
    };
    // Tilt off on the ground (not counted in the share), on for 3 airborne rows, off for 1.
    let ticks = [
        Tick {
            health: [false, false, false, false],
            ..GROUND
        },
        FLYING,
        FLYING,
        FLYING,
        untrusted_tilt,
    ];
    let stats = stats(&ticks);
    check!(
        stats.health[0]
            == HealthStats {
                airborne_share: 0.75,
                switches: 2
            }
    );
    check!(
        stats.health[1]
            == HealthStats {
                airborne_share: 1.0,
                switches: 1
            }
    );
    check!(
        stats.health[3]
            == HealthStats {
                airborne_share: 0.0,
                switches: 0
            }
    );
}

/// A flag not recorded (NaN, as a recording of a vehicle with no estimator writes) counts
/// neither toward the share nor as a switch: all NaN reads NaN, a few NaN rows are skipped.
#[test]
fn skips_health_flags_not_recorded() {
    // Tilt: NaN throughout. Heading: trusted, NaN, trusted, untrusted: two of its three
    // recorded rows trusted, and one switch.
    let flags = [["NaN", "1"], ["NaN", "NaN"], ["NaN", "1"], ["NaN", "0"]];
    let rows: String = flags
        .iter()
        .enumerate()
        .map(|(i, [tilt, heading])| {
            format!(
                "\n{},1,0,10,0,0,10,0,0,{tilt},{heading},1,0,0,0,NaN,NaN",
                i as f32 * TICK_S
            )
        })
        .collect();
    // Starting on the ground, which sets the airborne floor.
    let ground = "\n-0.1,0,0,0,0,0,0,0,0,NaN,NaN,1,0,0,0,NaN,NaN";
    let recording = Recording::parse(&format!("{HEADER}{ground}{rows}")).expect("a recording");
    let stats = EstimatorStats::from_recording(&recording).expect("figures");
    check!(stats.health[0].airborne_share.is_nan());
    check!(stats.health[0].switches == 0);
    assert_relative_eq!(stats.health[1].airborne_share, 2.0 / 3.0);
    check!(stats.health[1].switches == 1);
}

/// A recording with no truth (a flight log through `log_to_csv`) reads airborne from the
/// estimated altitude, its ground the first one estimated: the health figures read, the errors
/// NaN.
#[test]
fn reads_airborne_from_the_estimate_without_a_truth() {
    let no_truth = |tick: Tick| Tick {
        true_heading_rad: f32::NAN,
        true_altitude_m: f32::NAN,
        true_climb_mps: f32::NAN,
        tilt_error_deg: f32::NAN,
        true_position_m: [f32::NAN; 2],
        ..tick
    };
    let unestimated = Tick {
        est_altitude_m: f32::NAN,
        ..no_truth(GROUND)
    };
    let armed_on_ground = Tick {
        armed: true,
        ..no_truth(GROUND)
    };
    let mut ticks = vec![unestimated, no_truth(GROUND), armed_on_ground];
    ticks.extend(repeat(no_truth(FLYING), 3));

    let stats = stats(&ticks);
    // Three rows airborne, two intervals: the armed row on the ground isn't one.
    assert_relative_eq!(stats.airborne_s, 2.0 * TICK_S);
    check!(stats.health[0].airborne_share == 1.0);
    check!(stats.health[3].airborne_share == 0.0);
    for error in [
        stats.tilt_deg,
        stats.heading_deg,
        stats.height_m,
        stats.climb_mps,
        stats.horizontal_m,
    ] {
        check!(error.rms.is_nan() && error.worst.is_nan(), "{error:?}");
    }
}

/// A board's flight log, as a companion saves its downlink, through `log_to_csv`'s columns
/// (`LoggedEstimate`): the health the board's records carried reads back as each flag's share.
#[test]
fn reads_a_boards_flight_log_through_log_to_csv() {
    use lapwing::estimation::EstimatorHealth;
    use lapwing::guidance::copter::{CopterGuidance, CopterGuidanceConfig};
    use lapwing::mixers::TableMixer;
    use lapwing::stabilizers::copter::{CopterStabilizer, CopterStabilizerConfig};
    use lapwing::testing::{ConstantCommander, NullVehicle};
    use lapwing::{
        Actuator, ActuatorCommand, Command, ControlInput, FlightLoop, StateSource, VehicleState,
    };
    use lapwing_link::flight_log::{LogHeader, LogWriter};
    use lapwing_link::loopback::Loopback;
    use lapwing_link::publisher::{LinkPublisher, LinkPublisherConfig};
    use lapwing_link::{Downlink, MAX_FRAME_LEN, RecvMessage};
    use lapwing_sitl::estimation::EstimationFeed;
    use lapwing_sitl::recorder::{CopterColumns, CsvRecorder};
    use lapwing_tools::flight_log::{LoggedEstimate, replay};
    use std::time::Duration;

    /// Climbs 0.1 m a tick on its estimate, trusting tilt and height, and its position from
    /// the tenth read.
    #[derive(Default)]
    struct Climbing {
        reads: u32,
        actuators: NullVehicle,
    }
    impl StateSource for Climbing {
        fn state(&mut self, _dt: Duration) -> VehicleState {
            self.reads += 1;
            VehicleState {
                position_m: [0.0, 0.0, 0.1 * self.reads as f32].into(),
                ..Default::default()
            }
        }
        fn estimator_health(&self) -> Option<EstimatorHealth> {
            Some(EstimatorHealth {
                tilt: true,
                heading: false,
                vertical: true,
                horizontal: self.reads >= 10,
            })
        }
    }
    impl Actuator for Climbing {
        fn actuate(&mut self, command: &ActuatorCommand) {
            self.actuators.actuate(command);
        }
    }

    const DT: Duration = Duration::from_millis(4);
    let loopback = Loopback::<64>::new();
    let (fc, mut companion) = loopback.split();
    let link = LinkPublisher::new(
        fc,
        LinkPublisherConfig {
            record_interval: Some(DT),
            ..LinkPublisherConfig::default()
        },
    );
    let mut flight_loop = FlightLoop::new(
        ConstantCommander::new(Command::new(true, ControlInput::default())),
        Climbing::default(),
        CopterGuidance::new(CopterGuidanceConfig::default()),
        CopterStabilizer::new(CopterStabilizerConfig::default()),
        TableMixer::quad_x(),
        link,
    );
    let mut log = LogWriter::new(Vec::new(), &LogHeader::new("test", 0)).expect("header");
    flight_loop.prime();
    let mut buf = [0u8; MAX_FRAME_LEN];
    for _ in 0..40 {
        flight_loop.step(DT);
        while let Some(message) = companion
            .recv_message::<Downlink>(&mut buf)
            .expect("a valid frame")
        {
            log.write(&message).expect("written");
        }
    }

    let feed = EstimationFeed::new();
    let recorder = CsvRecorder::on_loop_time(Some(Vec::new()), feed.columns(CopterColumns))
        .expect("header written");
    let mut sink = LoggedEstimate::new(feed, recorder);
    let summary = replay(&mut log.into_inner(), &mut sink);
    let csv = sink.into_inner().into_writer().expect("a writer");
    let recording = Recording::parse(&String::from_utf8(csv).expect("UTF-8")).expect("a recording");
    let stats = EstimatorStats::from_recording(&recording).expect("figures");

    check!(summary.records > 30);
    check!(stats.health[0].airborne_share == 1.0);
    check!(stats.health[1].airborne_share == 0.0);
    let horizontal = stats.health[3];
    check!(horizontal.airborne_share > 0.5 && horizontal.airborne_share < 1.0);
    check!(horizontal.switches == 1);
    check!(stats.tilt_deg.rms.is_nan());
}

/// The fewest rows in a whole second that holds an airborne row; the cut-short last second and
/// seconds spent on the ground don't count.
#[test]
fn finds_the_worst_airborne_second() {
    let rows = |times: &[f32], airborne_from_s: f32| -> Vec<Vec<f32>> {
        times
            .iter()
            .map(|&t| vec![t, f32::from(u8::from(t >= airborne_from_s))])
            .collect()
    };
    let airborne = |row: &Vec<f32>| row[1] == 1.0;
    let second = |start: f32, n: usize| (0..n).map(move |i| start + i as f32 / n as f32);
    for (name, times, airborne_from_s, worst) in [
        (
            "a slow second aloft",
            second(0.0, 10)
                .chain(second(1.0, 6))
                .chain(second(2.0, 10))
                .chain([3.0])
                .collect::<Vec<_>>(),
            0.0,
            Some(6),
        ),
        (
            "slow on the ground",
            second(0.0, 4)
                .chain(second(1.0, 10))
                .chain(second(2.0, 10))
                .chain([3.0])
                .collect(),
            1.0,
            Some(10),
        ),
        (
            "the last second cut short",
            second(0.0, 10)
                .chain(second(1.0, 10))
                .chain([2.0, 2.1])
                .collect(),
            0.0,
            Some(10),
        ),
        (
            "airborne only in the cut-short last second",
            second(0.0, 10).chain([1.0, 1.1]).collect(),
            1.0,
            None,
        ),
    ] {
        check!(
            worst_second_ticks(&rows(&times, airborne_from_s), airborne) == worst,
            "{name}"
        );
    }
}

/// A recording without a column the figures need says which.
#[test]
fn names_a_missing_column() {
    let recording = Recording::parse("wall_s,armed,true_altitude\n0.0,1,5.0").expect("a recording");
    check!(matches!(
        EstimatorStats::from_recording(&recording),
        Err(StatsError::Recording(RecordingError::MissingColumn(
            "est_tilt_ok"
        )))
    ));
}

/// The table row prints each figure in the header's order.
#[test]
fn prints_a_row_under_the_header() {
    let stats = EstimatorStats {
        airborne_s: 107.1,
        worst_second_ticks: Some(242),
        tilt_deg: ErrorStats {
            rms: 2.86,
            worst: 4.91,
        },
        heading_deg: ErrorStats {
            rms: 3.67,
            worst: 5.75,
        },
        height_m: ErrorStats {
            rms: 0.34,
            worst: 1.07,
        },
        climb_mps: ErrorStats {
            rms: 0.26,
            worst: 0.98,
        },
        horizontal_m: ErrorStats {
            rms: 0.81,
            worst: 2.4,
        },
        health: [
            HealthStats {
                airborne_share: 1.0,
                switches: 1,
            },
            HealthStats {
                airborne_share: 1.0,
                switches: 1,
            },
            HealthStats {
                airborne_share: 1.0,
                switches: 1,
            },
            HealthStats {
                airborne_share: 0.0,
                switches: 0,
            },
        ],
    };
    let row = table_row("run-4", &stats);
    check!(
        row == "| run-4 | 107.1 s | 242 ticks | 2.86° / 4.91° | 3.67° / 5.75° | 0.34 / 1.07 m | \
                0.26 / 0.98 m/s | 0.81 / 2.40 m | 100% (1) | 100% (1) | 100% (1) | 0% (0) |"
    );
    let header = table_header();
    let columns = |line: &str| line.matches('|').count();
    check!(header.lines().all(|line| columns(line) == columns(&row)));
}

/// A run with no measurable airborne second prints a dash, not a stall of 0 ticks.
#[test]
fn prints_a_dash_without_a_worst_second() {
    let stats = EstimatorStats {
        worst_second_ticks: None,
        ..stats(&[GROUND, FLYING])
    };
    let row = table_row("short", &stats);
    let worst_second = row.split('|').nth(3).map(str::trim);
    check!(worst_second == Some("—"), "{row}");
}

/// JSON's numbers rebuild the markdown row, a missing worst second as null; CSV carries JSON's
/// values (`report`'s tests).
#[test]
fn machine_formats_carry_the_table_numbers() {
    let error = |rms, worst| ErrorStats { rms, worst };
    let flag = |airborne_share, switches| HealthStats {
        airborne_share,
        switches,
    };
    let measured = EstimatorStats {
        airborne_s: 107.1,
        worst_second_ticks: Some(242),
        tilt_deg: error(2.86, 4.91),
        heading_deg: error(3.67, 5.75),
        height_m: error(0.34, 1.07),
        climb_mps: error(0.26, 0.98),
        horizontal_m: error(0.81, 2.4),
        health: [flag(1.0, 1), flag(0.97, 3), flag(0.5, 2), flag(0.0, 0)],
    };
    let short = EstimatorStats {
        worst_second_ticks: None,
        ..measured.clone()
    };
    let unplaced = EstimatorStats {
        horizontal_m: ErrorStats::NONE,
        ..measured.clone()
    };
    for stats in [measured, short, unplaced] {
        let markdown = table_row("run-4", &stats);
        let mut output = Output::new(Format::Json, table_header());
        let line = output.row("run-4", &markdown, &stats.fields());
        let values: serde_json::Value = serde_json::from_str(&line).expect("JSON");
        check!(values["run"] == "run-4");
        check!(values["worst_second_ticks"].is_null() == stats.worst_second_ticks.is_none());
        check!(
            table_row("run-4", &from_json(&values)) == markdown,
            "{line}"
        );
    }
}

/// The figures a JSON line holds, each by its column name.
fn from_json(values: &serde_json::Value) -> EstimatorStats {
    // A non-finite figure is null.
    let number = |name: &str| values[name].as_f64().map_or(f32::NAN, |value| value as f32);
    let count = |name: &str| values[name].as_u64().map(|count| count as usize);
    let error = |name: &str, unit: &str| ErrorStats {
        rms: number(&format!("{name}_rms_{unit}")),
        worst: number(&format!("{name}_worst_{unit}")),
    };
    EstimatorStats {
        airborne_s: number("airborne_s"),
        worst_second_ticks: count("worst_second_ticks"),
        tilt_deg: error("tilt", "deg"),
        heading_deg: error("heading", "deg"),
        height_m: error("height", "m"),
        climb_mps: error("climb", "mps"),
        horizontal_m: error("horizontal", "m"),
        health: HEALTH.map(|(column, _)| HealthStats {
            airborne_share: number(&format!("{column}_share")),
            switches: count(&format!("{column}_switches")).expect("switches"),
        }),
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
        let args = ["estimator_stats", "a.csv"].iter().chain(flags);
        let parsed = Args::try_parse_from(args).ok().map(|args| args.format);
        check!(parsed == format, "{flags:?}");
    }
}

/// An estimator recorded beside the truth (`EstimationColumns` after `CopterColumns`), loop
/// fields and all, has every column the figures read, the positions included, in rows of the
/// header's width.
#[test]
fn reads_the_recorders_estimation_columns() {
    use lapwing::estimation::complementary::ComplementaryFilter;
    use lapwing::estimation::synthetic::SensorModel;
    use lapwing::testing::NullVehicle;
    use lapwing::{FlightMode, FlyOn, Sensed, Vec3};
    use lapwing_sitl::estimation::RecordedSensed;
    use lapwing_sitl::recorder::CopterColumns;

    let vehicle = RecordedSensed::new(Sensed::new(
        NullVehicle::new(),
        SensorModel::default(),
        ComplementaryFilter::default(),
        FlyOn::Truth,
    ));
    let ticks: [_; 3] = std::array::from_fn(|_| recorded::tick(FlightMode::Copter, Vec3::zeros()));
    let csv = recorded::csv(vehicle.columns(CopterColumns), &ticks);
    let recording = Recording::parse(&csv).expect("a recording");
    check!(recording.rows().len() == ticks.len());
    let columns = Columns::of(&recording);
    check!(columns.is_ok_and(|columns| columns.horizontal.is_some()));
}

/// A recording with its run metadata beside it (`<stem>.meta.json`) reads as one without: the
/// file parses, and a run that never left the ground says so.
#[test]
fn reads_a_recording_with_run_meta_beside_it() {
    use lapwing::estimation::complementary::ComplementaryFilter;
    use lapwing::estimation::synthetic::SensorModel;
    use lapwing::testing::NullVehicle;
    use lapwing::{FlightMode, FlyOn, Sensed, Vec3};
    use lapwing_sitl::estimation::RecordedSensed;
    use lapwing_sitl::recorder::CopterColumns;

    let vehicle = RecordedSensed::new(Sensed::new(
        NullVehicle::new(),
        SensorModel::default(),
        ComplementaryFilter::default(),
        FlyOn::Truth,
    ));
    let ticks: [_; 3] = std::array::from_fn(|_| recorded::tick(FlightMode::Copter, Vec3::zeros()));
    let csv = recorded::csv(vehicle.columns(CopterColumns), &ticks);
    let path = recorded::write_run("estimator-stats-meta", &csv);

    let stats = read(&path);
    std::fs::remove_dir_all(path.parent().expect("a dir")).expect("dir removed");

    check!(matches!(stats, Err(StatsError::NeverAirborne)), "{stats:?}");
}
