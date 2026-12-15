extern crate std;

use std::panic::catch_unwind;
use std::vec::Vec;

use assert2::check;
use lapwing::Vec3;

use super::*;

const AXES: [SignedAxis; 6] = [
    SignedAxis::PosX,
    SignedAxis::NegX,
    SignedAxis::PosY,
    SignedAxis::NegY,
    SignedAxis::PosZ,
    SignedAxis::NegZ,
];

/// Every (forward, right, down) triple of sensor axes.
fn all_triples() -> impl Iterator<Item = (SignedAxis, SignedAxis, SignedAxis)> {
    AXES.into_iter().flat_map(|f| {
        AXES.into_iter()
            .flat_map(move |r| AXES.into_iter().map(move |d| (f, r, d)))
    })
}

#[test]
fn maps_each_body_axis_from_its_sensor_axis() {
    let sensor = Vec3::new(1.0, 2.0, 3.0);
    let rows = [
        // (forward, right, down, body)
        (
            SignedAxis::PosX,
            SignedAxis::PosY,
            SignedAxis::PosZ,
            Vec3::new(1.0, 2.0, 3.0),
        ),
        // +X right, +Y forward, +Z up.
        (
            SignedAxis::PosY,
            SignedAxis::PosX,
            SignedAxis::NegZ,
            Vec3::new(2.0, 1.0, -3.0),
        ),
        // Yawed 90° right: the sensor's +X points right, its −Y forward.
        (
            SignedAxis::NegY,
            SignedAxis::PosX,
            SignedAxis::PosZ,
            Vec3::new(-2.0, 1.0, 3.0),
        ),
        // Upside down about forward.
        (
            SignedAxis::PosX,
            SignedAxis::NegY,
            SignedAxis::NegZ,
            Vec3::new(1.0, -2.0, -3.0),
        ),
        // Each body axis from the next sensor axis.
        (
            SignedAxis::PosZ,
            SignedAxis::PosX,
            SignedAxis::PosY,
            Vec3::new(3.0, 1.0, 2.0),
        ),
    ];
    for (forward, right, down, body) in rows {
        check!(AxisMap::new(forward, right, down).to_body(&sensor) == body);
    }
}

#[test]
fn identity_leaves_a_vector_alone() {
    let sensor = Vec3::new(-0.5, 7.0, 9.81);
    check!(AxisMap::IDENTITY.to_body(&sensor) == sensor);
}

#[test]
fn accepts_exactly_the_24_rotations() {
    let accepted: Vec<AxisMap> = all_triples()
        .filter_map(|(f, r, d)| catch_unwind(|| AxisMap::new(f, r, d)).ok())
        .collect();
    check!(accepted.len() == 24);
    // A rotation keeps handedness: x × y = z still holds after mapping.
    for map in accepted {
        let x = map.to_body(&Vec3::x());
        let y = map.to_body(&Vec3::y());
        check!(x.cross(&y) == map.to_body(&Vec3::z()), "{map:?}");
    }
}

#[test]
fn refuses_a_repeated_axis() {
    let rows = [
        (SignedAxis::PosX, SignedAxis::PosX, SignedAxis::PosZ),
        (SignedAxis::PosX, SignedAxis::NegX, SignedAxis::PosZ),
        (SignedAxis::PosY, SignedAxis::PosX, SignedAxis::NegY),
        (SignedAxis::PosZ, SignedAxis::PosY, SignedAxis::PosZ),
    ];
    for (f, r, d) in rows {
        check!(
            catch_unwind(|| AxisMap::new(f, r, d)).is_err(),
            "{f:?} {r:?} {d:?}"
        );
    }
}

#[test]
fn refuses_a_mirror_image() {
    let rows = [
        // One axis flipped.
        (SignedAxis::PosX, SignedAxis::PosY, SignedAxis::NegZ),
        (SignedAxis::NegX, SignedAxis::PosY, SignedAxis::PosZ),
        // Two axes swapped.
        (SignedAxis::PosY, SignedAxis::PosX, SignedAxis::PosZ),
        // All three flipped.
        (SignedAxis::NegX, SignedAxis::NegY, SignedAxis::NegZ),
    ];
    for (f, r, d) in rows {
        check!(
            catch_unwind(|| AxisMap::new(f, r, d)).is_err(),
            "{f:?} {r:?} {d:?}"
        );
    }
}
