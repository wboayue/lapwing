use std::time::Duration;

use assert2::check;
use lapwing::commanders::ArmBlocker;
use lapwing::estimation::SensorStats;
use lapwing::stabilizers::copter::{CopterStabilizer, CopterStabilizerConfig};
use lapwing_link::fc::FcLink;
use lapwing_link::loopback::Loopback;
use lapwing_link::router::RouteStats;
use lapwing_link::{MAX_FRAME_LEN, PROTOCOL_VERSION, SendMessage, Uplink};

use super::*;

const PERIOD: Duration = Duration::from_millis(4);

/// A host 10 s into a 250 Hz run, every count set apart from the others.
fn host() -> HostHealth {
    HostHealth {
        stats: RunStats {
            ticks: 2_475,
            elapsed: Duration::from_millis(10_000),
            overruns: 2,
            skipped_ticks: 30,
            max_step: Duration::from_micros(1_234),
            long_steps: 5,
            ..RunStats::default()
        },
        period: PERIOD,
        sensors: SensorStats::default().report(),
        estimator: EstimatorHealth {
            tilt: true,
            ..EstimatorHealth::default()
        },
        arm_blockers: [ArmBlocker::EstimatorHeading].into_iter().collect(),
        link: LinkHealth::new(
            RouteStats {
                frames: 7,
                decode_errors: 1,
                dropped: 2,
            },
            300,
            4,
        ),
    }
}

#[test]
fn reports_the_host_as_given_and_the_flight_loop_from_the_runner() {
    let host = host();
    let report = host.report();

    check!(report.uptime_ms == 10_000);
    check!(report.protocol_version == PROTOCOL_VERSION);
    check!(report.firmware_version == firmware_version());
    check!(report.estimator == host.estimator);
    check!(report.arm_blockers == host.arm_blockers);
    check!(report.sensors == host.sensors);
    check!(report.link == host.link);
    check!(report.buses.is_empty());
    check!(report.tasks.len() == 1);
    check!(
        report.tasks[0]
            == TaskHealth {
                task: TaskId::FlightLoop,
                runs: 2_475,
                target_rate_hz: 250,
                rate_hz: 247.5,
                max_run_us: 1_234,
                overruns: 5,
                slips: 2,
            }
    );
}

#[test]
fn flight_loop_row_rounds_the_rate_and_saturates_the_counts() {
    // (case, stats, period, expected target Hz, rate Hz, runs, longest µs, overruns, slips)
    let cases = [
        (
            "nothing ran",
            RunStats::default(),
            PERIOD,
            250,
            0.0,
            0,
            0,
            0,
            0,
        ),
        (
            "a rate off the integers",
            RunStats {
                ticks: 300,
                elapsed: Duration::from_secs(1),
                ..RunStats::default()
            },
            Duration::from_micros(3_333),
            300,
            300.0,
            300,
            0,
            0,
            0,
        ),
        (
            "past every range",
            RunStats {
                ticks: u64::MAX,
                elapsed: Duration::from_secs(1),
                overruns: u64::MAX,
                max_step: Duration::MAX,
                long_steps: u64::MAX,
                ..RunStats::default()
            },
            Duration::from_nanos(1),
            u16::MAX,
            u64::MAX as f64 as f32,
            u32::MAX,
            u32::MAX,
            u32::MAX,
            u32::MAX,
        ),
        (
            "slower than 1 Hz",
            RunStats::default(),
            Duration::from_secs(10),
            0,
            0.0,
            0,
            0,
            0,
            0,
        ),
    ];
    for (case, stats, period, target_hz, rate_hz, runs, max_run_us, overruns, slips) in cases {
        let task = flight_loop_task(&stats, period);
        check!(task.task == TaskId::FlightLoop, "{case}");
        check!(task.target_rate_hz == target_hz, "{case}");
        check!(task.rate_hz == rate_hz, "{case}");
        check!(task.runs == runs, "{case}");
        check!(task.max_run_us == max_run_us, "{case}");
        check!(task.overruns == overruns, "{case}");
        check!(task.slips == slips, "{case}");
    }
}

#[test]
fn firmware_version_is_the_build_cut_to_fit() {
    let version = firmware_version();
    check!(crate::BUILD.starts_with(version.as_str()));
    check!(!version.is_empty());
}

#[test]
fn answers_health_with_a_report_and_the_rest_as_a_simulator() {
    let report = host().report();
    // (request, expected reply)
    let cases = [
        (
            DiagnosticsRequest::Health,
            DiagnosticsReply::Health(report.clone()),
        ),
        (
            DiagnosticsRequest::CrashReport,
            DiagnosticsReply::CrashReport(None),
        ),
        (
            DiagnosticsRequest::Reboot {
                to_bootloader: false,
            },
            DiagnosticsReply::Reboot(RebootReply::Unsupported),
        ),
        (
            DiagnosticsRequest::Reboot {
                to_bootloader: true,
            },
            DiagnosticsReply::Reboot(RebootReply::Unsupported),
        ),
        (
            DiagnosticsRequest::ParamStore,
            DiagnosticsReply::ParamStore(None),
        ),
        (
            DiagnosticsRequest::SaveParams,
            DiagnosticsReply::SaveParams(StoreReply::Unsupported),
        ),
        (
            DiagnosticsRequest::EraseParams,
            DiagnosticsReply::EraseParams(StoreReply::Unsupported),
        ),
        (
            DiagnosticsRequest::FlightLog,
            DiagnosticsReply::FlightLog(FlightLogStatus::unsupported()),
        ),
        (
            DiagnosticsRequest::StageTiming,
            DiagnosticsReply::StageTiming(None),
        ),
        (
            DiagnosticsRequest::StageTimingReset,
            DiagnosticsReply::StageTiming(None),
        ),
    ];
    for (request, reply) in cases {
        let mut built = 0;
        let answered = answer(request, || {
            built += 1;
            report.clone()
        });
        check!(answered == reply, "{request:?}");
        let expected_built = usize::from(request == DiagnosticsRequest::Health);
        check!(
            built == expected_built,
            "{request:?}: a report built only when asked"
        );
    }
}

#[test]
fn serves_every_request_received_and_counts_the_dropped_replies() {
    let loopback = Loopback::<16>::new();
    let (mut companion, fc_end) = loopback.split();
    let (rx, tx) = fc_end.into_halves();
    // The reply queue holds 3, and nothing publishes them here: a 4th drops.
    let mut link = FcLink::<16, 8>::new();
    let (mut poller, _publisher) = link.wire(rx, tx);
    let mut stabilizer = CopterStabilizer::new(CopterStabilizerConfig::default());
    let mut buf = [0u8; MAX_FRAME_LEN];

    check!(serve(&mut poller, || unreachable!("nothing asked")) == Served::default());

    for request in [
        DiagnosticsRequest::Health,
        DiagnosticsRequest::CrashReport,
        DiagnosticsRequest::Reboot {
            to_bootloader: true,
        },
    ] {
        companion
            .send_message(&Uplink::Diagnostics(request), &mut buf)
            .expect("sent");
    }
    poller.poll(&mut stabilizer).expect("polled");
    let mut built = 0;
    let served = serve(&mut poller, || {
        built += 1;
        host().report()
    });
    check!(
        served
            == Served {
                answered: 3,
                dropped: 0
            }
    );
    check!(built == 1);

    companion
        .send_message(
            &Uplink::Diagnostics(DiagnosticsRequest::CrashReport),
            &mut buf,
        )
        .expect("sent");
    poller.poll(&mut stabilizer).expect("polled");
    check!(
        serve(&mut poller, || unreachable!("no health asked"))
            == Served {
                answered: 0,
                dropped: 1
            }
    );
}

/// A SITL vehicle built with a receiver reports its synthesized GNSS present and healthy, then
/// unhealthy from the first solution after an injected fix loss: `fc_diag health`'s verdict.
#[test]
fn reports_synthesized_gnss_healthy_until_its_fix_is_lost() {
    use lapwing::StateSource;
    use lapwing::estimation::complementary::ComplementaryFilter;
    use lapwing::estimation::synthetic::{
        GnssFault, GnssFaultKind, GnssFaults, SensorModel, SensorModelConfig,
    };
    use lapwing::estimation::{SensorConfig, SensorStatsConfig};
    use lapwing::testing::NullVehicle;
    use lapwing::{FlyOn, Sensed};

    /// When the fix goes, in s from the start; the receiver measures every 0.2 s, each
    /// solution arriving 0.1 s later.
    const LOST_AT_S: f32 = 2.0;

    let mut sensors = SensorModelConfig::default();
    if let Some(gnss) = sensors.gnss.as_mut() {
        gnss.faults = GnssFaults::NONE.with(GnssFault {
            start: Duration::from_secs_f32(LOST_AT_S),
            end: Duration::MAX,
            kind: GnssFaultKind::NoFix,
        });
    }
    let mut expected = SensorStatsConfig::default();
    expected.gnss = SensorConfig {
        enabled: true,
        ..expected.gnss
    };
    let mut vehicle = Sensed::new(
        NullVehicle::new(),
        SensorModel::new(sensors),
        ComplementaryFilter::default(),
        FlyOn::Truth,
    )
    .with_sensor_stats(SensorStats::new(expected).expect("valid stats config"));
    let gnss_at = |vehicle: &mut Sensed<_, _>, from_s: f32, to_s: f32| {
        let ticks = ((to_s - from_s) / PERIOD.as_secs_f32()).round() as usize;
        for _ in 0..ticks {
            vehicle.state(PERIOD);
        }
        HostHealth {
            sensors: vehicle.sensor_stats().report(),
            ..host()
        }
        .report()
        .sensors
        .gnss
    };

    vehicle.state(Duration::ZERO);
    // Before the loss, at 1.9 s; then past the first solution measured after it (2.1 s).
    let before = gnss_at(&mut vehicle, 0.0, 1.9);
    let after = gnss_at(&mut vehicle, 1.9, 2.25);

    check!(
        before.present && before.enabled && before.healthy,
        "{before:?}"
    );
    check!(
        after.present && after.enabled && !after.healthy,
        "{after:?}"
    );
}
