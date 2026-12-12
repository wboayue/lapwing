use approx::assert_relative_eq;
use assert2::{assert, check};

use super::*;

const TICK: Duration = Duration::from_millis(4);

fn ms(ms: u64) -> Duration {
    Duration::from_millis(ms)
}

fn at(north_m: f32, east_m: f32, up_m: f32) -> VehicleState {
    VehicleState {
        position_m: Vec3::new(north_m, east_m, up_m),
        ..Default::default()
    }
}

/// Every solution arriving over `seconds` of `dt` ticks on a vehicle at `truth`, with when it
/// arrived.
fn arrivals(
    receiver: &mut GnssModel,
    truth: &VehicleState,
    dt: Duration,
    seconds: f32,
) -> Vec<(Duration, GnssSample)> {
    let mut arrived = Vec::new();
    let mut elapsed = Duration::ZERO;
    if let Some(sample) = receiver.sample(Duration::ZERO, truth) {
        arrived.push((elapsed, sample));
    }
    while elapsed.as_secs_f32() < seconds {
        elapsed += dt;
        if let Some(sample) = receiver.sample(dt, truth) {
            arrived.push((elapsed, sample));
        }
    }
    arrived
}

#[test]
fn solutions_arrive_at_the_rate_each_its_lag_late() {
    // (interval, lag, tick): ArduPilot's 5 Hz and 100 ms; no lag; a lag past one interval and at
    // three; a tick that doesn't divide the interval.
    let rows = [
        (ms(200), ms(100), TICK),
        (ms(200), ms(0), TICK),
        (ms(100), ms(250), TICK),
        (ms(200), ms(600), TICK),
        (ms(200), ms(100), ms(3)),
    ];
    for (interval, lag, tick) in rows {
        let config = GnssModelConfig {
            interval,
            lag,
            ..GnssModelConfig::noise_free()
        };
        let mut receiver = GnssModel::new(config, 0);
        let arrived = arrivals(&mut receiver, &at(0.0, 0.0, 0.0), tick, 10.0);
        let row = format!("interval {interval:?}, lag {lag:?}, tick {tick:?}");
        // Ten seconds, less the lag, at the rate: 50 at 5 Hz, one fewer per interval of lag.
        let expected = ((10.0 - lag.as_secs_f32()) / interval.as_secs_f32()).floor() as usize + 1;
        check!(
            arrived.len().abs_diff(expected) <= 1,
            "{row}: {}",
            arrived.len()
        );
        let (first_s, _) = arrived[0];
        check!(
            first_s >= lag && first_s < lag + tick,
            "{row}: first at {first_s:?}"
        );
        for (_, sample) in &arrived {
            // The age is the time it waited: the lag, up to a tick more.
            check!(
                sample.age >= lag && sample.age < lag + tick,
                "{row}: {:?}",
                sample.age
            );
        }
    }
}

#[test]
fn a_tick_longer_than_the_interval_brings_only_the_newest() {
    let mut receiver = GnssModel::new(GnssModelConfig::noise_free(), 0);
    let truth = at(0.0, 0.0, 0.0);
    check!(receiver.sample(Duration::ZERO, &truth).is_none());
    // A 1 s stall: one measurement in it (a schedule loses the ones a gap skips), which arrives.
    let sample = receiver.sample(ms(1000), &truth);
    assert!(let Some(sample) = sample);
    check!(sample.age == ms(1000));
    check!(receiver.sample(TICK, &truth).is_none());
}

#[test]
fn places_the_truth_on_the_earth_about_the_origin() {
    let receiver = || GnssModel::new(GnssModelConfig::noise_free(), 0);
    let origin = DEFAULT_GNSS_ORIGIN;
    // (truth, north, east, height above the origin's): 1° of latitude at 34.88° N is 110,938 m
    // on WGS84, 1° of longitude 91,416 m (NGA.STND.0036's radii of curvature).
    let rows = [
        (at(0.0, 0.0, 0.0), 0.0, 0.0, 0.0),
        (at(110.938, 0.0, 0.0), 1e-3, 0.0, 0.0),
        (at(0.0, 91.416, 0.0), 0.0, 1e-3, 0.0),
        (at(-55.469, -45.708, 12.5), -5e-4, -5e-4, 12.5),
    ];
    for (truth, north_deg, east_deg, up_m) in rows {
        let mut receiver = receiver();
        let config = receiver.config;
        let sample = arrivals(&mut receiver, &truth, TICK, config.lag.as_secs_f32())[0].1;
        let row = format!("{:?}", truth.position_m);
        assert_relative_eq!(
            sample.latitude_deg - origin.latitude_deg,
            north_deg,
            // 1e-8° is 1 mm on the ground.
            epsilon = 1e-8
        );
        assert_relative_eq!(
            sample.longitude_deg - origin.longitude_deg,
            east_deg,
            epsilon = 1e-8
        );
        check!(sample.height_m == origin.height_m + up_m, "{row}");
        check!(sample.fix == GnssFix::Fix3d, "{row}");
        check!(sample.is_usable(), "{row}");
    }
}

/// The receiver's geodetic step against fusion-nav's exact tangent plane, which the board
/// estimator converts back on.
#[cfg(feature = "fusion-nav")]
#[test]
fn agrees_with_fusion_navs_tangent_plane() {
    use ::fusion_nav::prelude::{Geodetic, LocalOrigin};

    /// Within a few hundred meters the flat step and the exact plane part by under 1 cm.
    const WITHIN_M: f32 = 0.01;
    let origin = DEFAULT_GNSS_ORIGIN;
    let plane = LocalOrigin::new(Geodetic::from_degrees(
        origin.latitude_deg,
        origin.longitude_deg,
        f64::from(origin.height_m),
    ))
    .expect("a usable origin");
    for truth in [
        at(100.0, 0.0, 0.0),
        at(0.0, 100.0, 0.0),
        at(-300.0, 250.0, 40.0),
    ] {
        let mut receiver = GnssModel::new(GnssModelConfig::noise_free(), 0);
        let sample = arrivals(&mut receiver, &truth, TICK, 0.3)[0].1;
        let ned = plane
            .to_ned(Geodetic::from_degrees(
                sample.latitude_deg,
                sample.longitude_deg,
                f64::from(sample.height_m),
            ))
            .to_array();
        let expected = [truth.position_m.x, truth.position_m.y, -truth.position_m.z];
        // The plane leaves the ellipsoid by d²/2R: 1.2 cm down at 390 m.
        let curvature_m = (truth.position_m.xy().norm_squared()) / (2.0 * 6.371e6);
        let row = format!("{:?}: {ned:?}", truth.position_m);
        check!((ned[0] - expected[0]).abs() < WITHIN_M, "{row}");
        check!((ned[1] - expected[1]).abs() < WITHIN_M, "{row}");
        check!(
            (ned[2] - curvature_m - expected[2]).abs() < WITHIN_M,
            "{row}"
        );
    }
}

#[test]
fn reports_velocity_north_east_down() {
    let truth = VehicleState {
        velocity_mps: Vec3::new(1.0, -2.0, 3.0),
        ..Default::default()
    };
    let mut receiver = GnssModel::new(GnssModelConfig::noise_free(), 0);
    let sample = arrivals(&mut receiver, &truth, TICK, 0.3)[0].1;
    check!(sample.velocity_ned_mps == Vec3::new(1.0, -2.0, -3.0));
}

#[test]
fn a_non_finite_truth_gives_an_unusable_solution() {
    for value in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        let rows = [
            at(value, 0.0, 0.0),
            at(0.0, 0.0, value),
            VehicleState {
                velocity_mps: Vec3::new(0.0, value, 0.0),
                ..Default::default()
            },
        ];
        for truth in rows {
            let mut receiver = GnssModel::new(GnssModelConfig::default(), 0);
            let sample = arrivals(&mut receiver, &truth, TICK, 0.3)[0].1;
            check!(!sample.is_usable(), "{truth:?}");
        }
    }
}

/// Standard deviation and lag-one autocorrelation of `values`.
fn spread_and_correlation(values: &[f32]) -> (f32, f32) {
    let n = values.len() as f32;
    let mean = values.iter().sum::<f32>() / n;
    let variance = values.iter().map(|v| (v - mean).powi(2)).sum::<f32>() / n;
    let covariance = values
        .windows(2)
        .map(|pair| (pair[0] - mean) * (pair[1] - mean))
        .sum::<f32>()
        / (n - 1.0);
    (variance.sqrt(), covariance / variance)
}

#[test]
fn the_error_wanders_about_its_standard_deviation_and_reports_its_own_accuracy() {
    // 100,000 solutions, one per interval: at the height's 55 s correlation about 180
    // independent stretches, so its spread is good to about 5% (one σ); the band is three of
    // that.
    const SPREAD_BAND: f32 = 0.15;
    /// The lag-one correlation's band: its error at the height's correlation is about 0.002.
    const CORRELATION_BAND: f32 = 0.02;
    let config = GnssModelConfig::default();
    let mut receiver = GnssModel::new(config, 3);
    let truth = at(0.0, 0.0, 0.0);
    let (m_per_deg_latitude, m_per_deg_longitude) = config.origin.meters_per_degree();
    let mut north_m = Vec::new();
    let mut east_m = Vec::new();
    let mut up_m = Vec::new();
    let mut north_mps = Vec::new();
    let mut reported = None;
    for (_, sample) in arrivals(&mut receiver, &truth, config.interval, 20_000.0) {
        north_m
            .push(((sample.latitude_deg - config.origin.latitude_deg) * m_per_deg_latitude) as f32);
        east_m.push(
            ((sample.longitude_deg - config.origin.longitude_deg) * m_per_deg_longitude) as f32,
        );
        up_m.push(sample.height_m - config.origin.height_m);
        north_mps.push(sample.velocity_ned_mps.x);
        reported = Some((
            sample.horizontal_accuracy_m,
            sample.vertical_accuracy_m,
            sample.speed_accuracy_mps,
        ));
    }
    check!(
        reported
            == Some((
                DEFAULT_GNSS_REPORTED_HORIZONTAL_ACCURACY_M,
                DEFAULT_GNSS_REPORTED_VERTICAL_ACCURACY_M,
                DEFAULT_GNSS_REPORTED_SPEED_ACCURACY_MPS
            ))
    );
    let interval_s = config.interval.as_secs_f32();
    // (what, its values, its σ, its correlation time)
    let rows = [
        (
            "north",
            &north_m,
            config.horizontal_error_m,
            config.position_correlation_s,
        ),
        (
            "east",
            &east_m,
            config.horizontal_error_m,
            config.position_correlation_s,
        ),
        (
            "up",
            &up_m,
            config.vertical_error_m,
            config.height_correlation_s,
        ),
        (
            "north speed",
            &north_mps,
            config.velocity_error_mps,
            config.velocity_correlation_s,
        ),
    ];
    for (what, values, sigma, correlation_s) in rows {
        let (spread, correlation) = spread_and_correlation(values);
        let expected_correlation = (-interval_s / correlation_s).exp();
        check!(
            (spread / sigma - 1.0).abs() < SPREAD_BAND,
            "{what}: σ {spread}"
        );
        check!(
            (correlation - expected_correlation).abs() < CORRELATION_BAND,
            "{what}: {correlation} against {expected_correlation}"
        );
    }
}

#[test]
fn one_seed_gives_the_same_solutions() {
    let solutions = |seed| {
        let mut receiver = GnssModel::new(GnssModelConfig::default(), seed);
        arrivals(&mut receiver, &at(1.0, 2.0, 3.0), TICK, 2.0)
    };
    check!(solutions(5) == solutions(5));
    check!(solutions(5) != solutions(6));
}

/// From 1 s to 2 s.
fn fault(kind: GnssFaultKind) -> GnssFaults {
    GnssFaults::NONE.with(GnssFault {
        start: ms(1000),
        end: ms(2000),
        kind,
    })
}

#[test]
fn each_fault_changes_the_solutions_only_while_it_lasts() {
    let jump_ned_m = Vec3::new(10.0, -5.0, 2.0);
    let rows = [
        ("silent", GnssFaultKind::Silent),
        ("no fix", GnssFaultKind::NoFix),
        ("degraded", GnssFaultKind::Degraded { scale: 4.0 }),
        (
            "jump",
            GnssFaultKind::Jump {
                offset_ned_m: jump_ned_m,
            },
        ),
        ("stuck", GnssFaultKind::Stuck),
    ];
    // A lag past one interval, so a newer measurement has stepped the error on when a solution
    // arrives: a degraded one still scales its own.
    let base = GnssModelConfig {
        lag: ms(300),
        ..Default::default()
    };
    for (what, kind) in rows {
        let config = GnssModelConfig {
            faults: fault(kind),
            ..base
        };
        let mut faulty = GnssModel::new(config, 0);
        let mut clean = GnssModel::new(base, 0);
        let mut elapsed = Duration::ZERO;
        let mut last_before = None;
        let mut seen_during = 0;
        for tick in 0..ticks_in(3.0) {
            let dt = if tick == 0 { Duration::ZERO } else { TICK };
            elapsed += dt;
            // Moving north at 2 m/s, so a stuck solution falls behind.
            let truth = VehicleState {
                position_m: Vec3::new(2.0 * elapsed.as_secs_f32(), 0.0, 5.0),
                velocity_mps: Vec3::new(2.0, 0.0, 0.0),
                ..Default::default()
            };
            let faulty = faulty.sample(dt, &truth);
            let clean = clean.sample(dt, &truth);
            let during = (ms(1000)..ms(2000)).contains(&elapsed);
            if !during {
                check!(faulty == clean, "{what} at {elapsed:?}");
                if elapsed < ms(1000) && clean.is_some() {
                    last_before = clean;
                }
                continue;
            }
            let Some(clean) = clean else {
                check!(faulty.is_none(), "{what} at {elapsed:?}");
                continue;
            };
            seen_during += 1;
            let row = format!("{what} at {elapsed:?}");
            match kind {
                GnssFaultKind::Silent => {
                    check!(faulty.is_none(), "{row}");
                }
                GnssFaultKind::NoFix => {
                    assert!(let Some(faulty) = faulty);
                    check!(faulty.fix == GnssFix::NoFix, "{row}");
                    check!(
                        faulty.latitude_deg == 0.0 && faulty.longitude_deg == 0.0,
                        "{row}"
                    );
                    check!(faulty.satellites == 0, "{row}");
                    check!(faulty.horizontal_accuracy_m == NO_FIX_ACCURACY, "{row}");
                    check!(faulty.age == clean.age, "{row}");
                    check!(!faulty.is_usable(), "{row}");
                }
                GnssFaultKind::Degraded { scale } => {
                    assert!(let Some(faulty) = faulty);
                    check!(faulty.horizontal_accuracy_m == scale * clean.horizontal_accuracy_m);
                    check!(faulty.vertical_accuracy_m == scale * clean.vertical_accuracy_m);
                    check!(faulty.speed_accuracy_mps == scale * clean.speed_accuracy_mps);
                    check!(faulty.is_usable(), "{row}");
                    // Each error, from the solution's measured truth, grows by the scale.
                    let measured_s = (elapsed - clean.age).as_secs_f32();
                    let truth_north_m = 2.0 * measured_s;
                    let (m_per_deg_latitude, m_per_deg_longitude) =
                        config.origin.meters_per_degree();
                    let origin = config.origin;
                    let north_m = |sample: &GnssSample| {
                        ((sample.latitude_deg - origin.latitude_deg) * m_per_deg_latitude) as f32
                            - truth_north_m
                    };
                    let east_m = |sample: &GnssSample| {
                        ((sample.longitude_deg - origin.longitude_deg) * m_per_deg_longitude) as f32
                    };
                    let up_m = |sample: &GnssSample| sample.height_m - origin.height_m - 5.0;
                    let speed_mps = |sample: &GnssSample| sample.velocity_ned_mps.x - 2.0;
                    for (what, error) in [
                        ("north", &north_m as &dyn Fn(&GnssSample) -> f32),
                        ("east", &east_m),
                        ("up", &up_m),
                        ("north speed", &speed_mps),
                    ] {
                        let expected = scale * error(&clean);
                        check!(
                            (error(&faulty) - expected).abs() < 1e-3,
                            "{row} {what}: {} against {expected}",
                            error(&faulty)
                        );
                    }
                }
                GnssFaultKind::Jump { offset_ned_m } => {
                    assert!(let Some(faulty) = faulty);
                    let (m_per_deg_latitude, m_per_deg_longitude) =
                        config.origin.meters_per_degree();
                    let north_m = (faulty.latitude_deg - clean.latitude_deg) * m_per_deg_latitude;
                    let east_m = (faulty.longitude_deg - clean.longitude_deg) * m_per_deg_longitude;
                    assert_relative_eq!(north_m, f64::from(offset_ned_m.x), epsilon = 1e-6);
                    assert_relative_eq!(east_m, f64::from(offset_ned_m.y), epsilon = 1e-6);
                    check!(faulty.height_m == clean.height_m - offset_ned_m.z, "{row}");
                    check!(faulty.horizontal_accuracy_m == clean.horizontal_accuracy_m);
                }
                GnssFaultKind::Stuck => {
                    assert!(let (Some(faulty), Some(last)) = (faulty, last_before));
                    check!(
                        faulty
                            == GnssSample {
                                age: clean.age,
                                ..last
                            },
                        "{row}"
                    );
                }
            }
        }
        check!(
            seen_during > 0 || matches!(kind, GnssFaultKind::Silent),
            "{what}"
        );
    }
}

fn ticks_in(seconds: f32) -> usize {
    (seconds / TICK.as_secs_f32()).round() as usize + 1
}

#[test]
fn overlapping_faults_both_apply() {
    let faults = fault(GnssFaultKind::Degraded { scale: 2.0 }).with(GnssFault {
        start: ms(1500),
        end: ms(2500),
        kind: GnssFaultKind::Degraded { scale: 3.0 },
    });
    let config = GnssModelConfig {
        faults,
        ..Default::default()
    };
    let mut receiver = GnssModel::new(config, 0);
    let arrived = arrivals(&mut receiver, &at(0.0, 0.0, 0.0), TICK, 3.0);
    let accuracy_at = |seconds: f32| {
        arrived
            .iter()
            .find(|(when, _)| when.as_secs_f32() >= seconds)
            .map(|(_, sample)| sample.horizontal_accuracy_m)
    };
    let h = DEFAULT_GNSS_REPORTED_HORIZONTAL_ACCURACY_M;
    check!(accuracy_at(0.5) == Some(h));
    check!(accuracy_at(1.2) == Some(2.0 * h));
    check!(accuracy_at(1.7) == Some(6.0 * h));
    check!(accuracy_at(2.2) == Some(3.0 * h));
}

#[test]
#[should_panic(expected = "at most 4 faults")]
fn a_fifth_fault_panics() {
    let one = GnssFault {
        start: ms(0),
        end: ms(1),
        kind: GnssFaultKind::Silent,
    };
    let _ = (0..5).fold(GnssFaults::NONE, |faults, _| faults.with(one));
}

#[test]
fn validate_names_the_first_bad_field() {
    let bad_fault = |kind, end| GnssModelConfig {
        faults: GnssFaults::NONE.with(GnssFault {
            start: ms(1000),
            end,
            kind,
        }),
        ..Default::default()
    };
    let rows: [(&str, GnssModelConfig); 17] = [
        (
            "origin",
            GnssModelConfig {
                origin: GnssOrigin {
                    latitude_deg: 90.0,
                    ..DEFAULT_GNSS_ORIGIN
                },
                ..Default::default()
            },
        ),
        (
            "origin",
            GnssModelConfig {
                origin: GnssOrigin {
                    longitude_deg: f64::NAN,
                    ..DEFAULT_GNSS_ORIGIN
                },
                ..Default::default()
            },
        ),
        (
            "origin",
            GnssModelConfig {
                origin: GnssOrigin {
                    height_m: f32::INFINITY,
                    ..DEFAULT_GNSS_ORIGIN
                },
                ..Default::default()
            },
        ),
        (
            "interval",
            GnssModelConfig {
                interval: Duration::ZERO,
                lag: Duration::ZERO,
                ..Default::default()
            },
        ),
        (
            "lag",
            GnssModelConfig {
                lag: ms(601),
                ..Default::default()
            },
        ),
        (
            "horizontal_error_m",
            GnssModelConfig {
                horizontal_error_m: -0.1,
                ..Default::default()
            },
        ),
        (
            "vertical_error_m",
            GnssModelConfig {
                vertical_error_m: f32::NAN,
                ..Default::default()
            },
        ),
        (
            "velocity_error_mps",
            GnssModelConfig {
                velocity_error_mps: f32::INFINITY,
                ..Default::default()
            },
        ),
        (
            "reported_horizontal_accuracy_m",
            GnssModelConfig {
                reported_horizontal_accuracy_m: -0.1,
                ..Default::default()
            },
        ),
        (
            "reported_vertical_accuracy_m",
            GnssModelConfig {
                reported_vertical_accuracy_m: f32::NAN,
                ..Default::default()
            },
        ),
        (
            "reported_speed_accuracy_mps",
            GnssModelConfig {
                reported_speed_accuracy_mps: f32::INFINITY,
                ..Default::default()
            },
        ),
        (
            "position_correlation_s",
            GnssModelConfig {
                position_correlation_s: 0.0,
                ..Default::default()
            },
        ),
        (
            "height_correlation_s",
            GnssModelConfig {
                height_correlation_s: f32::NAN,
                ..Default::default()
            },
        ),
        (
            "velocity_correlation_s",
            GnssModelConfig {
                velocity_correlation_s: -1.0,
                ..Default::default()
            },
        ),
        ("faults.end", bad_fault(GnssFaultKind::Silent, ms(1000))),
        (
            "faults.scale",
            bad_fault(GnssFaultKind::Degraded { scale: 0.5 }, ms(2000)),
        ),
        (
            "faults.offset_ned_m",
            bad_fault(
                GnssFaultKind::Jump {
                    offset_ned_m: Vec3::new(0.0, f32::NAN, 0.0),
                },
                ms(2000),
            ),
        ),
    ];
    for (field, config) in rows {
        let error = config.validate().expect_err(field);
        check!(error.field == field);
    }
    check!(GnssModelConfig::default().validate().is_ok());
    check!(GnssModelConfig::noise_free().validate().is_ok());
    // The lag's limit, three intervals, is allowed.
    let at_the_limit = GnssModelConfig {
        lag: ms(600),
        ..Default::default()
    };
    check!(at_the_limit.validate().is_ok());
}

#[test]
#[should_panic(expected = "invalid GnssModelConfig")]
fn new_panics_on_an_invalid_config() {
    let _ = GnssModel::new(
        GnssModelConfig {
            interval: Duration::ZERO,
            ..Default::default()
        },
        0,
    );
}
