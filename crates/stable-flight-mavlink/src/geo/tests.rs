use assert2::check;

use super::*;

#[test]
fn rejects_an_out_of_range_origin() {
    let origin = |latitude_deg, longitude_deg, altitude_m| GeodeticOrigin {
        latitude_deg,
        longitude_deg,
        altitude_m,
    };
    // (origin, valid)
    let cases = [
        (DEFAULT_ORIGIN, true),
        (origin(89.9, -180.0, -400.0), true),
        (origin(-89.9, 180.0, 8_000.0), true),
        (origin(90.0, 0.0, 0.0), false), // pole: longitude degenerates
        (origin(-90.0, 0.0, 0.0), false),
        (origin(f64::NAN, 0.0, 0.0), false),
        (origin(0.0, 180.5, 0.0), false),
        (origin(0.0, f64::NAN, 0.0), false),
        (origin(0.0, 0.0, f64::INFINITY), false),
    ];

    for (origin, valid) in cases {
        let result = FlatEarth::new(origin);
        if valid {
            check!(result.is_ok(), "{origin:?}");
        } else {
            assert2::assert!(let Err(InvalidOrigin(rejected)) = result);
            // Compared as text: NaN never equals itself.
            check!(format!("{rejected:?}") == format!("{origin:?}"));
        }
    }
}

#[test]
fn the_synthetic_receiver_places_the_origin_where_the_bridge_does() {
    let receiver = stable_flight::estimation::synthetic::DEFAULT_GNSS_ORIGIN;
    assert_eq!(receiver.latitude_deg, DEFAULT_ORIGIN.latitude_deg);
    assert_eq!(receiver.longitude_deg, DEFAULT_ORIGIN.longitude_deg);
    assert_eq!(f64::from(receiver.height_m), DEFAULT_ORIGIN.altitude_m);
}

#[test]
fn local_position_inverts_the_projection() {
    let origin = GeodeticOrigin {
        latitude_deg: 47.0,
        longitude_deg: 179.999,
        altitude_m: 120.0,
    };
    let earth = FlatEarth::new(origin).expect("valid origin");
    // (north, east, up): the origin, a few hundred meters out, and east across the antimeridian.
    let cases = [
        [0.0, 0.0, 0.0],
        [300.0, -250.0, 40.0],
        [-120.0, 500.0, -10.0],
    ];

    for position_m in cases {
        let (latitude_deg, longitude_deg, amsl_m) = earth.project(position_m);
        let local = earth.local_m(GlobalPoint {
            latitude_deg,
            longitude_deg: if longitude_deg > 180.0 {
                longitude_deg - 360.0
            } else {
                longitude_deg
            },
        });
        check!(
            (local.x - position_m[0]).abs() < 0.01,
            "{position_m:?} -> {local:?}"
        );
        check!(
            (local.y - position_m[1]).abs() < 0.01,
            "{position_m:?} -> {local:?}"
        );
        let up_m = earth.local_up_m(amsl_m as f32);
        check!(
            (up_m - position_m[2]).abs() < 0.01,
            "{position_m:?} -> {up_m}"
        );
    }
}
