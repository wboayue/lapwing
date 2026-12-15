use core::time::Duration;

use assert2::check;

use super::*;
use crate::estimation::test_support::gnss_fix;
use crate::estimation::{BaroSample, GnssFix, GnssSample, ImuSample, MagSample};
use crate::{GRAVITY, Vec3};

fn ms(ms: u64) -> Duration {
    Duration::from_millis(ms)
}

fn imu(gyro_radps: f32) -> ImuSample {
    ImuSample {
        gyro_radps: Vec3::new(gyro_radps, 0.0, 0.0),
        specific_force_mps2: Vec3::new(0.0, 0.0, -GRAVITY),
    }
}

fn baro(altitude_m: f32) -> SensorFrame {
    SensorFrame {
        baro: Some(BaroSample { altitude_m }),
        ..Default::default()
    }
}

fn every_sensor() -> SensorFrame {
    SensorFrame {
        imu: Some(imu(0.0)),
        baro: Some(BaroSample { altitude_m: 10.0 }),
        mag: Some(MagSample {
            field_ut: Vec3::new(20.0, 0.0, 40.0),
        }),
        gnss: Some(gnss_fix()),
    }
}

fn gnss(sample: GnssSample) -> SensorFrame {
    SensorFrame {
        gnss: Some(sample),
        ..Default::default()
    }
}

/// Default stats after `ticks`, each `(dt, frame)`.
fn after(ticks: &[(Duration, SensorFrame)]) -> SensorStats {
    let mut stats = SensorStats::default();
    for (dt, frame) in ticks {
        stats.update(*dt, frame);
    }
    stats
}

#[test]
fn reports_each_sensor_from_its_readings() {
    let none = SensorFrame::default();
    let nan_gyro = SensorFrame {
        imu: Some(imu(f32::NAN)),
        ..Default::default()
    };
    let inf_gyro = SensorFrame {
        imu: Some(imu(f32::INFINITY)),
        ..Default::default()
    };
    let neg_inf_field = SensorFrame {
        mag: Some(MagSample {
            field_ut: Vec3::new(f32::NEG_INFINITY, 0.0, 0.0),
        }),
        ..Default::default()
    };
    // (what, ticks, sensor, present, healthy, samples, unusable, since_last_ms)
    #[expect(clippy::type_complexity, reason = "a table's row")]
    let rows: [(
        &str,
        Vec<(Duration, SensorFrame)>,
        SensorKind,
        bool,
        bool,
        u32,
        u32,
        Option<u32>,
    ); 18] = [
        (
            "never read",
            vec![(ms(0), none)],
            SensorKind::Imu,
            false,
            false,
            0,
            0,
            None,
        ),
        (
            "nothing at all",
            vec![],
            SensorKind::Baro,
            false,
            false,
            0,
            0,
            None,
        ),
        (
            "read at boot",
            vec![(ms(0), baro(5.0))],
            SensorKind::Baro,
            true,
            true,
            1,
            0,
            Some(0),
        ),
        (
            "every sensor",
            vec![(ms(0), every_sensor()), (ms(4), every_sensor())],
            SensorKind::Mag,
            true,
            true,
            2,
            0,
            Some(0),
        ),
        (
            "NaN altitude",
            vec![(ms(0), baro(f32::NAN))],
            SensorKind::Baro,
            true,
            false,
            1,
            1,
            Some(0),
        ),
        (
            "+inf altitude",
            vec![(ms(0), baro(f32::INFINITY))],
            SensorKind::Baro,
            true,
            false,
            1,
            1,
            Some(0),
        ),
        (
            "impossible altitude",
            vec![(ms(0), baro(1e6))],
            SensorKind::Baro,
            true,
            false,
            1,
            1,
            Some(0),
        ),
        (
            "NaN gyro",
            vec![(ms(0), nan_gyro)],
            SensorKind::Imu,
            true,
            false,
            1,
            1,
            Some(0),
        ),
        (
            "+inf gyro",
            vec![(ms(0), inf_gyro)],
            SensorKind::Imu,
            true,
            false,
            1,
            1,
            Some(0),
        ),
        (
            "-inf field",
            vec![(ms(0), neg_inf_field)],
            SensorKind::Mag,
            true,
            false,
            1,
            1,
            Some(0),
        ),
        (
            "a 3D fix",
            vec![(ms(0), gnss(gnss_fix()))],
            SensorKind::Gnss,
            true,
            true,
            1,
            0,
            Some(0),
        ),
        (
            "no fix",
            vec![(
                ms(0),
                gnss(GnssSample {
                    fix: GnssFix::NoFix,
                    ..gnss_fix()
                }),
            )],
            SensorKind::Gnss,
            true,
            false,
            1,
            1,
            Some(0),
        ),
        (
            "NaN latitude",
            vec![(
                ms(0),
                gnss(GnssSample {
                    latitude_deg: f64::NAN,
                    ..gnss_fix()
                }),
            )],
            SensorKind::Gnss,
            true,
            false,
            1,
            1,
            Some(0),
        ),
        (
            "+inf velocity",
            vec![(
                ms(0),
                gnss(GnssSample {
                    velocity_ned_mps: Vec3::new(0.0, f32::INFINITY, 0.0),
                    ..gnss_fix()
                }),
            )],
            SensorKind::Gnss,
            true,
            false,
            1,
            1,
            Some(0),
        ),
        (
            "no fix, then a 3D fix",
            vec![
                (
                    ms(0),
                    gnss(GnssSample {
                        fix: GnssFix::NoFix,
                        ..gnss_fix()
                    }),
                ),
                (ms(200), gnss(gnss_fix())),
            ],
            SensorKind::Gnss,
            true,
            true,
            2,
            1,
            Some(0),
        ),
        (
            "unusable, then usable",
            vec![(ms(0), baro(f32::NAN)), (ms(20), baro(3.0))],
            SensorKind::Baro,
            true,
            true,
            2,
            1,
            Some(0),
        ),
        (
            "usable, then unusable",
            vec![(ms(0), baro(3.0)), (ms(20), baro(f32::NEG_INFINITY))],
            SensorKind::Baro,
            true,
            false,
            2,
            1,
            Some(0),
        ),
        (
            "missed readings",
            vec![(ms(0), baro(3.0)), (ms(20), none), (ms(30), none)],
            SensorKind::Baro,
            true,
            true,
            1,
            0,
            Some(50),
        ),
    ];
    for (what, ticks, kind, present, healthy, samples, unusable, since_last_ms) in rows {
        let status = after(&ticks).status(kind);
        check!(status.present == present, "{what}");
        check!(status.healthy == healthy, "{what}");
        check!(status.samples == samples, "{what}");
        check!(status.unusable == unusable, "{what}");
        check!(status.since_last_ms == since_last_ms, "{what}");
    }
}

#[test]
fn a_sensor_goes_stale_past_its_limit() {
    // (sensor, frame reading it, ticks of 10 ms after the reading, healthy): each limit's
    // rows sit a tick either side of it, clear of its f32 rounding; the barometer's 0.5 s is
    // exact in f32, so a row on it pins the limit as included.
    let rows = [
        (SensorKind::Imu, every_sensor(), 9, true),
        (SensorKind::Imu, every_sensor(), 11, false),
        (SensorKind::Baro, baro(1.0), 49, true),
        (SensorKind::Baro, baro(1.0), 50, true),
        (SensorKind::Baro, baro(1.0), 51, false),
        (SensorKind::Mag, every_sensor(), 49, true),
        (SensorKind::Mag, every_sensor(), 51, false),
        (SensorKind::Gnss, every_sensor(), 399, true),
        (SensorKind::Gnss, every_sensor(), 401, false),
    ];
    for (kind, frame, ticks, healthy) in rows {
        let mut stats = SensorStats::default();
        stats.update(ms(0), &frame);
        for _ in 0..ticks {
            stats.update(ms(10), &SensorFrame::default());
        }
        let status = stats.status(kind);
        check!(status.healthy == healthy, "{kind:?} after {ticks} ticks");
        check!(status.present, "{kind:?} after {ticks} ticks");
        check!(status.since_last_ms == Some(ticks * 10), "{kind:?}");
    }
}

#[test]
fn staleness_follows_the_configured_limit() {
    let config = SensorStatsConfig {
        baro: SensorConfig {
            enabled: true,
            stale_after_s: 2.0,
        },
        ..SensorStatsConfig::default()
    };
    // (ms since the reading, healthy)
    for (since_ms, healthy) in [(1_900, true), (2_100, false)] {
        let mut stats = SensorStats::new(config).expect("valid config");
        stats.update(ms(0), &baro(1.0));
        stats.update(ms(since_ms), &SensorFrame::default());
        check!(
            stats.status(SensorKind::Baro).healthy == healthy,
            "{since_ms} ms"
        );
    }
}

#[test]
fn time_since_the_last_reading_saturates() {
    let stats = after(&[(ms(0), baro(1.0)), (Duration::MAX, SensorFrame::default())]);
    check!(stats.status(SensorKind::Baro).since_last_ms == Some(u32::MAX));
    let stats = after(&[
        (ms(0), baro(1.0)),
        (Duration::MAX, SensorFrame::default()),
        (Duration::MAX, SensorFrame::default()),
    ]);
    check!(stats.status(SensorKind::Baro).since_last_ms == Some(u32::MAX));
    check!(!stats.status(SensorKind::Baro).healthy);
}

#[test]
fn rate_counts_the_readings_in_the_last_second() {
    // (what, ticks of 4 ms after the first, a reading every nth tick, rate)
    let rows = [
        ("first second, still open", 249, 1, 0),
        ("250 Hz, one second", 250, 1, 250),
        ("250 Hz, two seconds", 500, 1, 250),
        ("50 Hz", 250, 5, 50),
        ("50 Hz, the window part-way", 400, 5, 50),
    ];
    for (what, ticks, every, rate_hz) in rows {
        let mut stats = SensorStats::default();
        stats.update(ms(0), &baro(1.0));
        for tick in 1..=ticks {
            let frame = if tick % every == 0 {
                baro(1.0)
            } else {
                SensorFrame::default()
            };
            stats.update(ms(4), &frame);
        }
        check!(stats.status(SensorKind::Baro).rate_hz == rate_hz, "{what}");
    }
}

#[test]
fn a_stall_stretches_the_window_it_closes_and_reads_low_in_the_next() {
    let mut stats = SensorStats::default();
    stats.update(ms(0), &baro(1.0));
    for _ in 1..100 {
        stats.update(ms(10), &baro(1.0));
    }
    // Ticks 0..99 fill the first second; the 3 s stall closes it with all 100.
    stats.update(ms(3_000), &baro(1.0));
    check!(stats.status(SensorKind::Baro).rate_hz == 100);
    // The stall's backlog is dropped: one reading in the next second.
    stats.update(ms(1_000), &SensorFrame::default());
    check!(stats.status(SensorKind::Baro).rate_hz == 1);
}

#[test]
fn enabled_follows_the_config() {
    let stats = SensorStats::default();
    let report = stats.report();
    check!(report.imu.enabled);
    check!(report.baro.enabled);
    check!(report.mag.enabled);
    check!(!report.gnss.enabled);
    check!(!report.rc.enabled);

    let config = SensorStatsConfig {
        imu: SensorConfig {
            enabled: false,
            stale_after_s: 0.1,
        },
        gnss: SensorConfig {
            enabled: true,
            stale_after_s: 4.0,
        },
        ..SensorStatsConfig::default()
    };
    let stats = SensorStats::new(config).expect("valid config");
    check!(!stats.status(SensorKind::Imu).enabled);
    check!(stats.status(SensorKind::Gnss).enabled);
    check!(stats.config() == &config);
}

#[test]
fn rc_reads_not_present_until_a_frame_carries_it() {
    let stats = after(&[(ms(0), every_sensor()), (ms(4), every_sensor())]);
    check!(stats.status(SensorKind::Rc) == SensorStatus::default());
}

#[test]
fn report_holds_each_sensor_in_its_row() {
    let stats = after(&[(
        ms(0),
        SensorFrame {
            mag: Some(MagSample {
                field_ut: Vec3::new(20.0, 0.0, 40.0),
            }),
            ..baro(f32::NAN)
        },
    )]);
    let report = stats.report();
    for (kind, status) in SensorKind::ALL.into_iter().zip([
        report.imu,
        report.baro,
        report.mag,
        report.gnss,
        report.rc,
    ]) {
        check!(status == stats.status(kind), "{kind:?}");
    }
    check!(report.baro.unusable == 1);
    check!(report.mag.healthy);
    check!(!report.imu.present);
}

#[test]
fn report_reads_each_row_by_its_kind() {
    let row = |samples| SensorStatus {
        samples,
        ..SensorStatus::default()
    };
    let report = SensorReport {
        imu: row(1),
        baro: row(2),
        mag: row(3),
        gnss: row(4),
        rc: row(5),
    };
    for (kind, samples) in SensorKind::ALL.into_iter().zip(1..) {
        check!(report.status(kind).samples == samples, "{kind:?}");
    }
}

#[test]
fn rejects_a_staleness_limit_that_is_not_a_positive_finite_time() {
    type Setter = fn(&mut SensorStatsConfig, f32);
    let with = |set: Setter, value| {
        let mut config = SensorStatsConfig::default();
        set(&mut config, value);
        config
    };
    let sections: [(&str, Setter); SENSOR_KINDS] = [
        ("imu", |c, v| c.imu.stale_after_s = v),
        ("baro", |c, v| c.baro.stale_after_s = v),
        ("mag", |c, v| c.mag.stale_after_s = v),
        ("gnss", |c, v| c.gnss.stale_after_s = v),
        ("rc", |c, v| c.rc.stale_after_s = v),
    ];
    let bad = [
        0.0,
        -0.0,
        -1.0,
        1e-12, // rounds to no time at all
        1e30,  // past Duration's range
        f32::NAN,
        f32::INFINITY,
        f32::NEG_INFINITY,
    ];
    for (section, set) in sections {
        for value in bad {
            let config = with(set, value);
            let error = config.validate().expect_err("rejected");
            check!(error.section == Some(section), "{section} {value}");
            check!(error.field == "stale_after_s", "{section} {value}");
            check!(SensorStats::new(config).is_err(), "{section} {value}");
        }
        check!(with(set, 1e-3).validate().is_ok(), "{section}");
        check!(with(set, 3600.0).validate().is_ok(), "{section}");
    }
    check!(SensorStatsConfig::default().validate().is_ok());
}
