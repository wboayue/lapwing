use assert2::check;
use lapwing::controllers::Gains;
use lapwing::stabilizers::copter::{CopterStabilizerConfig, TunedLoop};
use lapwing::stabilizers::plane::{PlaneLoop, PlaneStabilizerConfig};
use lapwing::tuning::autotune::{AutotuneAbort, AutotuneEvent, KeepReason, Outcome};
use lapwing::tuning::{Measurement, RateModel, StepMetrics, StepSummary, WingModel};

use super::*;

/// Writes `events` through an [`AutotuneLog`] and reads every line back.
fn written<C: TunedConfig>(
    events: &[AutotuneEvent<impl Debug, C::Gains>],
    config: &C,
) -> Vec<AutotuneRecord> {
    let mut log = AutotuneLog::new(Some(Vec::new()), "autotune-test");
    for event in events {
        log.write(event, config);
    }
    let out = String::from_utf8(log.into_writer().expect("a writer")).expect("utf-8");
    out.lines()
        .map(|line| serde_json::from_str(line).unwrap_or_else(|e| panic!("{line}: {e}")))
        .collect()
}

/// Two steps with distinct metrics, so a mean, min, and max all differ.
fn two_steps() -> StepSummary {
    let mut summary = StepSummary::default();
    summary.add(&StepMetrics {
        amplitude: 0.5,
        overshoot: 0.1,
        rise_time_s: Some(0.04),
        settling_time_s: Some(0.2),
        final_value: 1.0,
        ..Default::default()
    });
    summary.add(&StepMetrics {
        amplitude: -0.5,
        overshoot: 0.3,
        rise_time_s: None,
        settling_time_s: Some(0.1),
        final_value: 0.9,
        ..Default::default()
    });
    summary
}

/// `two_steps` as the sidecar writes it.
fn two_steps_record() -> StepStats {
    let stat = |count, mean, min, max| StatRecord {
        count,
        mean: Some(mean),
        min: Some(min),
        max: Some(max),
    };
    StepStats {
        count: 2,
        not_risen: 1,
        not_settled: 0,
        overshoot: stat(2, 0.2, 0.1, 0.3),
        overshoot_positive: stat(1, 0.1, 0.1, 0.1),
        overshoot_negative: stat(1, 0.3, 0.3, 0.3),
        rise_time_s: stat(1, 0.04, 0.04, 0.04),
        settling_time_s: stat(2, 0.15, 0.1, 0.2),
        bounce_back: stat(2, 0.0, 0.0, 0.0),
        final_value: stat(2, 0.95, 0.9, 1.0),
        overshoot_past_end: stat(2, 0.0, 0.0, 0.0),
    }
}

/// Every copter event reads back as what it carried: its loop, gains (each term distinct, so a
/// swap shows), outcome, verdict, steps, fit, and reason.
#[test]
fn reads_back_each_copter_event() {
    let config = CopterStabilizerConfig::default();
    let target = TunedLoop::RollRate;
    let gains = Gains {
        p: 0.1234,
        i: 0.0012,
        d: 0.0056,
    };
    let pid = LoopGains::Pid {
        p: 0.1234,
        i: 0.0012,
        d: 0.0056,
    };
    let model = RateModel {
        // A pole at 0.9: a 38 ms lag, which the sidecar rounds.
        rate_weights: [1.9, -0.9],
        moment_weights: [0.1, 0.0, 0.0],
        delay_ticks: 3,
        dt_s: 0.004,
    };
    let lag_s = model.lag_s().expect("a lag");
    check!(lag_s > 0.0 && rounded(lag_s) != Some(f64::from(lag_s)));
    let step = StepMetrics {
        amplitude: -0.5,
        peak: 1.04,
        peak_time_s: 0.09,
        overshoot: 0.04,
        rise_time_s: Some(0.0412),
        settling_time_s: None,
        bounce_back: 0.01,
        final_value: 0.98,
        saturated_s: 0.012,
    };
    let step_record = StepRecord {
        amplitude: Some(-0.5),
        peak: Some(1.04),
        peak_time_s: Some(0.09),
        overshoot: Some(0.04),
        rise_time_s: Some(0.041),
        settling_time_s: None,
        bounce_back: Some(0.01),
        final_value: Some(0.98),
        saturated_s: Some(0.012),
    };
    let name = || "RollRate".to_owned();
    // (event, record)
    let rows = [
        (
            AutotuneEvent::StageStarted(target),
            AutotuneRecord::StageStarted { target: name() },
        ),
        (
            AutotuneEvent::Measured {
                target,
                measurement: Measurement::Step(step),
            },
            AutotuneRecord::Step {
                target: name(),
                stalled: false,
                step: step_record,
            },
        ),
        (
            AutotuneEvent::Stalled {
                target,
                measurement: Some(Measurement::Step(step)),
            },
            AutotuneRecord::Step {
                target: name(),
                stalled: true,
                step: step_record,
            },
        ),
        (
            AutotuneEvent::Measured {
                target,
                measurement: Measurement::Identify(model),
            },
            AutotuneRecord::Fit {
                target: name(),
                stalled: false,
                fit: FitRecord::Rate {
                    delay_ticks: 3,
                    lag_s: model.lag_s().map(|lag_s| rounded(lag_s).expect("finite")),
                    accel_radps2: model
                        .accel_radps2()
                        .map(|accel| rounded(accel).expect("finite")),
                },
            },
        ),
        (
            AutotuneEvent::Stalled {
                target,
                measurement: None,
            },
            AutotuneRecord::Stalled { target: name() },
        ),
        (
            AutotuneEvent::Tried {
                target,
                gains,
                passed: true,
                steps: two_steps(),
            },
            AutotuneRecord::Tried {
                target: name(),
                gains: pid,
                passed: true,
                steps: two_steps_record(),
            },
        ),
        (
            AutotuneEvent::StageDone {
                target,
                gains,
                outcome: Outcome::Tuned,
                steps: Some(two_steps()),
                baseline: None,
            },
            AutotuneRecord::StageDone {
                target: name(),
                gains: pid,
                outcome: "Tuned".to_owned(),
                keep_reason: None,
                steps: Some(two_steps_record()),
                baseline: None,
            },
        ),
        (
            AutotuneEvent::StageDone {
                target,
                gains,
                outcome: Outcome::Kept(KeepReason::Worse),
                steps: None,
                baseline: Some(two_steps()),
            },
            AutotuneRecord::StageDone {
                target: name(),
                gains: pid,
                outcome: "Kept".to_owned(),
                keep_reason: Some("Worse".to_owned()),
                steps: None,
                baseline: Some(two_steps_record()),
            },
        ),
        (
            AutotuneEvent::Lowered { target, gains },
            AutotuneRecord::Lowered {
                target: name(),
                gains: pid,
            },
        ),
        (
            AutotuneEvent::Unsettled { target, gains },
            AutotuneRecord::Unsettled {
                target: name(),
                gains: pid,
            },
        ),
        (
            AutotuneEvent::StageFailed {
                target,
                reason: AutotuneAbort::NotSettled,
            },
            AutotuneRecord::StageFailed {
                target: name(),
                reason: "NotSettled".to_owned(),
            },
        ),
        (AutotuneEvent::Reverted, AutotuneRecord::Reverted),
    ];
    for (event, expected) in rows {
        let records = written(&[event], &config);
        check!(records.len() == 2, "{event:?}");
        check!(records[1] == expected, "{event:?}");
    }
}

/// A plane event reads back its axis gains, time constant included, and a wing fit its terms.
#[test]
fn reads_back_plane_gains_and_wing_fits() {
    let mut config = PlaneStabilizerConfig::default();
    config.rate.pitch.p = 0.2345;
    config.rate.pitch.i = 0.0678;
    config.rate.pitch.ff = 0.0567;
    config.time_constant_s.y = 0.45;
    let target = PlaneLoop::Pitch;
    let model = WingModel {
        stiffness_per_s2: 40.0,
        roll_in_per_s2: 0.0,
        roll_in_lag_s: 0.0,
        damping_per_s: 8.0,
        control_radps2: 120.0,
        lag_s: 0.02,
        delay_s: 0.012,
        path_turn_per_s: 1.2,
        trim_moment: 0.0912,
    };
    let events = [
        AutotuneEvent::Measured {
            target,
            measurement: Measurement::Wing(model),
        },
        AutotuneEvent::StageDone {
            target,
            gains: target.gains(&config),
            outcome: Outcome::Designed,
            steps: None,
            baseline: None,
        },
    ];

    let records = written(&events, &config);

    check!(
        records[1]
            == AutotuneRecord::Fit {
                target: "Pitch".to_owned(),
                stalled: false,
                fit: FitRecord::Wing {
                    stiffness_per_s2: Some(40.0),
                    roll_in_per_s2: Some(0.0),
                    roll_in_lag_s: Some(0.0),
                    damping_per_s: Some(8.0),
                    control_radps2: Some(120.0),
                    lag_s: Some(0.02),
                    delay_s: Some(0.012),
                    path_turn_per_s: Some(1.2),
                    trim_moment: Some(0.091),
                },
            }
    );
    check!(
        records[2]
            == AutotuneRecord::StageDone {
                target: "Pitch".to_owned(),
                gains: LoopGains::Plane {
                    p: 0.2345,
                    i: 0.0678,
                    ff: 0.0567,
                    time_constant_s: 0.45,
                },
                outcome: "Designed".to_owned(),
                keep_reason: None,
                steps: None,
                baseline: None,
            }
    );
}

/// The completion lists every tunable loop with the gains the config flies, in airframe order.
#[test]
fn complete_lists_every_tuned_loop() {
    let mut copter = CopterStabilizerConfig::default();
    TunedLoop::YawRate.gains_mut(&mut copter).i = 0.0789;
    TunedLoop::Heading.gains_mut(&mut copter).p = 3.25;
    let records = written(&[AutotuneEvent::<TunedLoop, Gains>::Complete], &copter);
    let AutotuneRecord::Complete { tuned } = &records[1] else {
        panic!("not a completion: {:?}", records[1]);
    };
    let loops = [
        TunedLoop::RollRate,
        TunedLoop::PitchRate,
        TunedLoop::YawRate,
        TunedLoop::Roll,
        TunedLoop::Pitch,
        TunedLoop::Heading,
    ];
    check!(tuned.len() == loops.len());
    for (record, target) in tuned.iter().zip(loops) {
        check!(record.target == format!("{target:?}"));
        check!(record.gains == LoopGains::from(&target.gains(&copter)));
    }

    let mut plane = PlaneStabilizerConfig::default();
    plane.rate.roll.ff = 0.0432;
    let records = written(
        &[AutotuneEvent::<PlaneLoop, PlaneAxisGains>::Complete],
        &plane,
    );
    let AutotuneRecord::Complete { tuned } = &records[1] else {
        panic!("not a completion: {:?}", records[1]);
    };
    let names: Vec<_> = tuned.iter().map(|record| record.target.as_str()).collect();
    check!(names == ["Roll", "Pitch"]);
    check!(tuned[0].gains == LoopGains::from(&PlaneLoop::Roll.gains(&plane)));
}

/// A metric with no samples is `null`, not 0, and reads back so.
#[test]
fn an_empty_stat_is_null() {
    let record = StatRecord::from(&Stat::default());
    let json = serde_json::to_string(&record).expect("serializes");
    check!(json == r#"{"count":0,"mean":null,"min":null,"max":null}"#);
    check!(serde_json::from_str::<StatRecord>(&json).expect("reads back") == record);
}

/// The first line names what wrote the file and the build that flew it.
#[test]
fn the_header_names_the_source_and_build() {
    let records = written(
        &[] as &[AutotuneEvent<TunedLoop, Gains>],
        &CopterStabilizerConfig::default(),
    );
    check!(
        records
            == [AutotuneRecord::Run {
                source: "autotune-test".to_owned(),
                build: crate::BUILD.to_owned(),
            }]
    );
}

/// Gains are written as their `f32`, not rounded: the line reads `0.0012`, not `0.001`.
#[test]
fn gains_are_written_exactly() {
    let gains = LoopGains::Pid {
        p: 0.1234,
        i: 0.0012,
        d: 0.0,
    };
    let json = serde_json::to_string(&gains).expect("serializes");
    check!(json == r#"{"p":0.1234,"i":0.0012,"d":0.0}"#);
}

/// A gain that isn't finite is written `null` and reads back as NaN, the rest of the line
/// intact.
#[test]
fn a_nan_gain_reads_back_as_nan() {
    let gains = Gains {
        p: f32::NAN,
        i: 0.5,
        d: f32::INFINITY,
    };
    let event = AutotuneEvent::Lowered {
        target: TunedLoop::RollRate,
        gains,
    };
    let records = written(&[event], &CopterStabilizerConfig::default());
    let AutotuneRecord::Lowered {
        gains: LoopGains::Pid { p, i, d },
        ..
    } = records[1]
    else {
        panic!("not lowered PID gains: {:?}", records[1]);
    };
    check!(p.is_nan());
    check!(i == 0.5);
    check!(d.is_nan());
}

/// Without a recording the log writes nothing and keeps going.
#[test]
fn no_recording_writes_nothing() {
    let mut log = AutotuneLog::beside(None::<&str>, "autotune-test");
    log.write(
        &AutotuneEvent::<TunedLoop, Gains>::Complete,
        &CopterStabilizerConfig::default(),
    );
    check!(log.into_writer().is_none());
}

/// A writer that fails every write.
struct Broken;

impl Write for Broken {
    fn write(&mut self, _: &[u8]) -> std::io::Result<usize> {
        Err(std::io::Error::other("broken"))
    }

    fn flush(&mut self) -> std::io::Result<()> {
        Ok(())
    }
}

/// A failed write stops the file without panicking: the flight goes on.
#[test]
fn a_failed_write_stops_the_file() {
    let mut log = AutotuneLog::new(Some(Broken), "autotune-test");
    check!(log.failed);
    log.write(
        &AutotuneEvent::<TunedLoop, Gains>::Reverted,
        &CopterStabilizerConfig::default(),
    );
    check!(log.failed);
}

/// Beside a recording, the results go in `<stem>.autotune.jsonl`, each line in the file as soon
/// as it's written.
#[test]
fn writes_beside_the_recording() {
    let dir = std::env::temp_dir().join(format!("autotune-results-{}", std::process::id()));
    std::fs::create_dir_all(&dir).expect("dir created");

    let mut log = AutotuneLog::beside(Some(dir.join("run.csv")), "autotune-test");
    log.write(
        &AutotuneEvent::<TunedLoop, Gains>::Reverted,
        &CopterStabilizerConfig::default(),
    );
    let json = std::fs::read_to_string(dir.join("run.autotune.jsonl")).expect("file readable");
    drop(log);
    std::fs::remove_dir_all(&dir).expect("dir removed");

    let records: Vec<AutotuneRecord> = json
        .lines()
        .map(|line| serde_json::from_str(line).expect("a record"))
        .collect();
    check!(records.len() == 2);
    check!(records[1] == AutotuneRecord::Reverted);
}
