use approx::assert_relative_eq;
use assert2::check;
use lapwing::nalgebra::UnitQuaternion;
use lapwing::{GRAVITY, Vec3};

use super::*;
use crate::airframes;
use crate::body::{Body, Loads, MassProperties};

/// Integration step, as the Quail X4's `max_step_s`, in s.
const H: f32 = 0.001;

/// Half the Quail X4's box side and its bottom below the center of mass, in m.
const HALF_SIDE_M: f32 = 0.155;
const BOTTOM_M: f32 = 0.0726;

/// The Quail X4 on its box's corners: the mass, the box, and its friction.
fn quail_box() -> (MassProperties, ContactPoints, f32) {
    let model = airframes::quail_x4_on_box().model;
    let points = model.ground_contact.expect("box corners");
    (model.mass(), points, model.ground_friction)
}

fn weight_n(mass: &MassProperties) -> f32 {
    mass.mass_kg * GRAVITY
}

fn level_ground(points: ContactPoints, friction: f32) -> Contact {
    Contact {
        points,
        friction,
        into_ground_ned: Vec3::z(),
        pin: None,
    }
}

/// A body at `attitude` resting on `contact`'s lowest points, still.
fn resting(contact: &Contact, mass: &MassProperties, attitude: UnitQuaternion<f32>) -> Body {
    let height_m = contact
        .points
        .rest_height_m(mass.mass_kg, &attitude, &contact.into_ground_ned);
    Body {
        position_ned_m: -contact.into_ground_ned * height_m,
        attitude,
        ..Body::default()
    }
}

/// Steps `body` on `contact` for `seconds` under `force_body_n` and `torque_nm` (FRD body axes)
/// and gravity, calling `each` after every step with the time so far.
fn run(
    body: &mut Body,
    contact: &mut Contact,
    mass: &MassProperties,
    force_body_n: Vec3,
    torque_nm: Vec3,
    seconds: f32,
    mut each: impl FnMut(&Body, &Contact, f32),
) {
    let steps = (seconds / H).round() as usize;
    for step in 1..=steps {
        let lift_n = -(body.attitude * force_body_n).z;
        let wrench = contact.wrench(body, lift_n, H);
        let loads = Loads {
            force_ned_n: body.attitude * force_body_n + wrench.force_ned_n,
            torque_nm: torque_nm + wrench.torque_nm,
            damping_nm: Vec3::zeros(),
        };
        body.step(mass, &loads, H);
        each(body, contact, step as f32 * H);
    }
}

/// Each point's push along the ground's normal, in N (0 above the ground).
fn normal_forces_n(body: &Body, contact: &Contact) -> Vec<f32> {
    contact
        .points
        .points_m()
        .iter()
        .map(|point_m| {
            let position_ned_m = body.position_ned_m + body.attitude * point_m;
            contact
                .push_ned_n(body, point_m, position_ned_m)
                .map_or(0.0, |force_ned_n| {
                    -force_ned_n.dot(&contact.into_ground_ned)
                })
        })
        .collect()
}

/// Tilt between the body's down axis and `down`, in degrees.
fn tilt_from_deg(body: &Body, down: Vec3) -> f32 {
    (body.attitude * Vec3::z()).angle(&down).to_degrees()
}

#[test]
fn takes_three_to_eight_points() {
    let point = Vec3::new(0.1, 0.0, 0.05);
    // (points, accepted)
    let cases = [(2, false), (3, true), (8, true), (9, false)];
    for (count, accepted) in cases {
        let result = ContactPoints::new(&vec![point; count], 3000.0, 60.0);
        if accepted {
            check!(result.map(|points| points.points_m().len()) == Ok(count));
        } else {
            check!(result == Err(ModelError::ContactPointCount(count)));
        }
    }
}

#[test]
fn box_corners_are_its_bottom_then_its_top() {
    let points = ContactPoints::box_corners(0.4, 0.2, 0.1, 0.05, 3000.0, 60.0);
    let expected = [
        Vec3::new(0.2, -0.1, 0.05),
        Vec3::new(0.2, 0.1, 0.05),
        Vec3::new(-0.2, -0.1, 0.05),
        Vec3::new(-0.2, 0.1, 0.05),
        Vec3::new(0.2, -0.1, -0.05),
        Vec3::new(0.2, 0.1, -0.05),
        Vec3::new(-0.2, -0.1, -0.05),
        Vec3::new(-0.2, 0.1, -0.05),
    ];
    check!(points.points_m() == expected.as_slice());
}

/// A point moving only along the ground's normal meets no friction, and its push is the spring's
/// and the damper's, `k·depth + c·sink`, but never a pull: rising out fast it lets go.
#[test]
fn a_point_moving_along_the_normal_pushes_as_spring_and_damper_and_never_pulls() {
    let (_, points, friction) = quail_box();
    let contact = level_ground(points, friction);
    let (k, c) = (points.stiffness_n_per_m, points.damping_n_per_mps);
    let point_m = points.points_m()[0];
    const DEPTH_M: f32 = 0.002;
    // (sink speed, m/s, down positive; expected push, N)
    let cases = [
        (0.5, k * DEPTH_M + c * 0.5),
        (0.0, k * DEPTH_M),
        (-0.05, k * DEPTH_M - c * 0.05),
        (-1.0, 0.0),
    ];
    for (sink_mps, push_n) in cases {
        let body = Body {
            position_ned_m: Vec3::new(0.0, 0.0, DEPTH_M - point_m.z),
            velocity_ned_mps: Vec3::new(0.0, 0.0, sink_mps),
            ..Body::default()
        };
        let position_ned_m = body.position_ned_m + point_m;
        let force_ned_n = contact.push_ned_n(&body, &point_m, position_ned_m);
        check!(
            force_ned_n.map(|f| f.xy()) == Some(lapwing::Vec2::zeros()),
            "{sink_mps} m/s"
        );
        let normal_n = force_ned_n.map_or(f32::NAN, |f| -f.z);
        assert_relative_eq!(normal_n, push_n, epsilon = 1e-4);
    }
}

/// A pinned point is held by the same spring and damper in every direction: along the ground
/// against its offset from the anchor and its slide, along the normal against its depth and
/// sink, pulling as well as pushing.
#[test]
fn a_pinned_point_is_held_by_its_spring_and_damper_in_every_direction() {
    let (_, points, friction) = quail_box();
    let contact = level_ground(points, friction);
    let (k, c) = (points.stiffness_n_per_m, points.damping_n_per_mps);
    let point_m = points.points_m()[0];
    // (offset from the anchor along the ground, m; depth, m; velocity, m/s; expected force, N)
    let cases = [
        (
            Vec3::new(0.001, 0.0, 0.0),
            0.0,
            Vec3::zeros(),
            Vec3::new(-k * 0.001, 0.0, 0.0),
        ),
        (
            Vec3::new(0.0, -0.002, 0.0),
            0.0,
            Vec3::zeros(),
            Vec3::new(0.0, k * 0.002, 0.0),
        ),
        (
            Vec3::zeros(),
            0.001,
            Vec3::zeros(),
            Vec3::new(0.0, 0.0, -k * 0.001),
        ),
        // Above the ground it pulls down.
        (
            Vec3::zeros(),
            -0.001,
            Vec3::zeros(),
            Vec3::new(0.0, 0.0, k * 0.001),
        ),
        (
            Vec3::zeros(),
            0.0,
            Vec3::new(0.1, 0.0, 0.0),
            Vec3::new(-c * 0.1, 0.0, 0.0),
        ),
        (
            Vec3::zeros(),
            0.0,
            Vec3::new(0.0, 0.0, -0.1),
            Vec3::new(0.0, 0.0, c * 0.1),
        ),
    ];
    for (offset_m, depth_m, velocity_ned_mps, expected_n) in cases {
        let body = Body {
            position_ned_m: Vec3::new(0.0, 0.0, depth_m - point_m.z),
            velocity_ned_mps,
            ..Body::default()
        };
        // The anchor sits `offset_m` behind the point along the ground, at the point's depth.
        let force_n = contact.held_force_ned_n(&body, &point_m, offset_m + Vec3::z() * depth_m);
        check!(
            (force_n - expected_n).norm() < 1e-4,
            "{offset_m:?} {depth_m} {velocity_ned_mps:?}: {force_n:?}"
        );
    }
}

/// At rest the weight sinks the lowest points, each sharing it: four on the bottom face, two on
/// an edge, `m·g / (n·k)` below the lowest point's depth.
#[test]
fn rests_its_weight_on_the_points_it_stands_on() {
    let (mass, points, _) = quail_box();
    let level = Vec3::z();
    let on_edge = UnitQuaternion::from_euler_angles(-0.5, 0.0, 0.0);
    let edge_depth_m = (on_edge * points.points_m()[0]).z;
    // (attitude, lowest point's depth, points carrying the weight)
    let cases = [
        (UnitQuaternion::identity(), BOTTOM_M, 4.0),
        (on_edge, edge_depth_m, 2.0),
    ];
    for (attitude, depth_m, carrying) in cases {
        let sink_m = weight_n(&mass) / (carrying * points.stiffness_n_per_m);
        let height_m = points.rest_height_m(mass.mass_kg, &attitude, &level);
        assert_relative_eq!(height_m, depth_m - sink_m, max_relative = 1e-5);
    }
}

/// `1/m + r²/I` for `mass` and a farthest point `farthest_m` out: the bound `validate` holds a
/// point's spring and damper to is `k·h²·this ≤ 4/n` and `c·h·this ≤ 2/n` for `n ≥ 4` points
/// (its rustdoc).
fn per_effective_kg(mass: &MassProperties, farthest_m: f32) -> f32 {
    1.0 / mass.mass_kg + farthest_m * farthest_m / mass.inertia_kgm2.min()
}

#[test]
fn validates_each_parameter_and_the_steps_stability() {
    let (mass, points, _) = quail_box();
    let farthest_m = (2.0 * HALF_SIDE_M * HALF_SIDE_M + BOTTOM_M * BOTTOM_M).sqrt();
    // The box's eight corners share the bound: half a quarter's each.
    let share = 4.0 / 8.0;
    let stiffest_n_per_m = share / (H * H * per_effective_kg(&mass, farthest_m));
    let most_damping_n_per_mps = share * 0.5 / (H * per_effective_kg(&mass, farthest_m));
    let mut nan_point = points;
    nan_point.points_m[3].x = f32::NAN;
    let with = |stiffness_n_per_m: f32, damping_n_per_mps: f32| {
        let mut changed = points;
        changed.stiffness_n_per_m = stiffness_n_per_m;
        changed.damping_n_per_mps = damping_n_per_mps;
        changed
    };
    let (k, c) = (points.stiffness_n_per_m, points.damping_n_per_mps);
    // (points, expected)
    let cases = [
        (points, Ok(())),
        (
            nan_point,
            Err(ModelError::NotFinite("ground_contact.points_m")),
        ),
        (
            with(0.0, c),
            Err(ModelError::NotPositive("ground_contact.stiffness_n_per_m")),
        ),
        (
            with(f32::INFINITY, c),
            Err(ModelError::NotPositive("ground_contact.stiffness_n_per_m")),
        ),
        (
            with(k, -1.0),
            Err(ModelError::Negative("ground_contact.damping_n_per_mps")),
        ),
        (
            with(k, f32::NAN),
            Err(ModelError::Negative("ground_contact.damping_n_per_mps")),
        ),
        (with(k, 0.0), Ok(())),
        (with(0.99 * stiffest_n_per_m, c), Ok(())),
        (
            with(1.01 * stiffest_n_per_m, c),
            Err(ModelError::ContactTooStiff),
        ),
        (with(k, 0.99 * most_damping_n_per_mps), Ok(())),
        (
            with(k, 1.01 * most_damping_n_per_mps),
            Err(ModelError::ContactTooStiff),
        ),
    ];
    for (points, expected) in cases {
        check!(points.validate(&mass, H) == expected, "{points:?}");
    }
}

/// Resting level on its four bottom corners, each carries a quarter of the weight and sinks it
/// `m·g / (4·k)`, and the box stays level and still.
#[test]
fn rests_level_with_each_bottom_corner_carrying_a_quarter() {
    let (mass, points, friction) = quail_box();
    let mut contact = level_ground(points, friction);
    let mut body = resting(&contact, &mass, UnitQuaternion::identity());
    run(
        &mut body,
        &mut contact,
        &mass,
        Vec3::zeros(),
        Vec3::zeros(),
        5.0,
        |_, _, _| {},
    );
    let sink_m = weight_n(&mass) / (4.0 * points.stiffness_n_per_m);
    let measured_sink_m = BOTTOM_M + body.position_ned_m.z;
    assert_relative_eq!(measured_sink_m, sink_m, max_relative = 0.01);
    check!(tilt_from_deg(&body, Vec3::z()) < 0.01);
    check!(body.angular_velocity_radps.norm() < 1e-4);
    let normals_n = normal_forces_n(&body, &contact);
    for normal_n in &normals_n[..4] {
        assert_relative_eq!(*normal_n, weight_n(&mass) / 4.0, max_relative = 0.01);
    }
    check!(normals_n[4..].iter().all(|normal_n| *normal_n == 0.0));
}

/// A center of mass 20 mm ahead of the box's center loads the front corners more, by the lever
/// rule: `W·(a + d) / (2a)` on the front pair.
#[test]
fn an_offset_center_of_mass_loads_the_near_corners_by_the_lever_rule() {
    const OFFSET_M: f32 = 0.02;
    let (mass, points, friction) = quail_box();
    let mut shifted = points;
    for point_m in &mut shifted.points_m {
        point_m.x -= OFFSET_M;
    }
    let mut contact = level_ground(shifted, friction);
    let mut body = resting(&contact, &mass, UnitQuaternion::identity());
    run(
        &mut body,
        &mut contact,
        &mass,
        Vec3::zeros(),
        Vec3::zeros(),
        5.0,
        |_, _, _| {},
    );
    let normals_n = normal_forces_n(&body, &contact);
    let front_n = normals_n[0] + normals_n[1];
    let rear_n = normals_n[2] + normals_n[3];
    let expected_front_n = weight_n(&mass) * (HALF_SIDE_M + OFFSET_M) / (2.0 * HALF_SIDE_M);
    assert_relative_eq!(front_n, expected_front_n, max_relative = 0.02);
    assert_relative_eq!(
        rear_n,
        weight_n(&mass) - expected_front_n,
        max_relative = 0.02
    );
}

/// On a slope under friction's angle, the box rests on it, level to it, creeping downhill no
/// faster than friction's slip band allows (`SLIP_MPS · tan(slope) / friction`, 20% margin).
/// Past friction's angle (`atan(friction)`, 26.6° on 0.5) it slides, gaining speed as Coulomb
/// friction gives, `g·(sin θ − friction·cos θ)`, within 5%.
#[test]
fn rests_on_a_slope_under_frictions_angle_and_slides_past_it() {
    let (mass, points, friction) = quail_box();
    for slope_deg in [0.5f32, 5.0, 30.0] {
        let slope_rad = slope_deg.to_radians();
        let slope = UnitQuaternion::from_euler_angles(0.0, slope_rad, 0.0);
        let mut contact = Contact {
            into_ground_ned: slope * Vec3::z(),
            ..level_ground(points, friction)
        };
        let mut body = resting(&contact, &mass, slope);
        let mut speed_at_1s_mps = 0.0;
        run(
            &mut body,
            &mut contact,
            &mass,
            Vec3::zeros(),
            Vec3::zeros(),
            3.0,
            |body, _, t| {
                if (t - 1.0).abs() < H / 2.0 {
                    speed_at_1s_mps = body.velocity_ned_mps.norm();
                }
            },
        );
        let speed_mps = body.velocity_ned_mps.norm();
        if slope_rad < friction.atan() {
            check!(
                tilt_from_deg(&body, contact.into_ground_ned) < 0.05,
                "{slope_deg}°"
            );
            let creep_mps = SLIP_MPS * slope_rad.tan() / friction;
            check!(speed_mps < 1.2 * creep_mps, "{slope_deg}°: {speed_mps} m/s");
        } else {
            let accel_mps2 = GRAVITY * (slope_rad.sin() - friction * slope_rad.cos());
            let gained_mps = speed_mps - speed_at_1s_mps;
            assert_relative_eq!(gained_mps, 2.0 * accel_mps2, max_relative = 0.05);
        }
    }
}

/// Thrust under the weight with a roll torque lifting the right side pivots the box on its left
/// edge: the left corners stay down, the right rise, and the roll accelerates between a rigid
/// body's turning about that edge held fast, `(τ + (T − W)·a) / (Iₓ + m·(a² + b²))`, and about
/// that edge sliding free, `… / (Iₓ + m·a²)`, within 2%: friction's slip band lets the edge slide
/// a few mm/s, where the turn asks it to hold.
#[test]
fn uneven_thrust_pivots_on_the_far_edge_at_the_rigid_bodys_rate() {
    let (mass, points, friction) = quail_box();
    let mut contact = level_ground(points, friction);
    let mut body = resting(&contact, &mass, UnitQuaternion::identity());
    let thrust_n = 0.8 * weight_n(&mass);
    // Rolling left (−x) lifts the right side.
    let torque_nm = 0.8;
    let mut rates_radps = Vec::new();
    let mut least_left_n = f32::INFINITY;
    run(
        &mut body,
        &mut contact,
        &mass,
        Vec3::new(0.0, 0.0, -thrust_n),
        Vec3::new(-torque_nm, 0.0, 0.0),
        0.1,
        |body, contact, t| {
            rates_radps.push((t, body.angular_velocity_radps.x));
            let normals_n = normal_forces_n(body, contact);
            least_left_n = least_left_n.min(normals_n[0].min(normals_n[2]));
        },
    );
    let moment_nm = torque_nm + (thrust_n - weight_n(&mass)) * HALF_SIDE_M;
    let held_kgm2 = mass.inertia_kgm2.x + mass.mass_kg * (HALF_SIDE_M.powi(2) + BOTTOM_M.powi(2));
    let sliding_kgm2 = mass.inertia_kgm2.x + mass.mass_kg * HALF_SIDE_M.powi(2);
    let (held_radps2, sliding_radps2) = (moment_nm / held_kgm2, moment_nm / sliding_kgm2);
    let rate_at = |time_s: f32| {
        rates_radps
            .iter()
            .find(|(t, _)| *t >= time_s - H / 2.0)
            .map_or(f32::NAN, |(_, rate)| *rate)
    };
    let measured_radps2 = -(rate_at(0.1) - rate_at(0.05)) / 0.05;
    check!(measured_radps2 > 0.98 * held_radps2);
    check!(measured_radps2 < 1.02 * sliding_radps2);
    check!(least_left_n > 0.0);
    let normals_n = normal_forces_n(&body, &contact);
    check!(normals_n[1] == 0.0);
    check!(normals_n[3] == 0.0);
}

/// Released from rest tilted on its left edge, the box falls back level below its balance
/// angle (`atan(a / b)`, 64.9°), and above it falls over, past its side.
#[test]
fn tips_over_its_edge_only_past_the_balance_angle() {
    let (mass, points, friction) = quail_box();
    let balance_deg = (HALF_SIDE_M / BOTTOM_M).atan().to_degrees();
    // (tilt from level it starts at, degrees; whether it falls over)
    let cases = [(balance_deg - 5.0, false), (balance_deg + 5.0, true)];
    for (start_deg, falls_over) in cases {
        let mut contact = level_ground(points, friction);
        let start = UnitQuaternion::from_euler_angles(-start_deg.to_radians(), 0.0, 0.0);
        let mut body = resting(&contact, &mass, start);
        run(
            &mut body,
            &mut contact,
            &mass,
            Vec3::zeros(),
            Vec3::zeros(),
            5.0,
            |_, _, _| {},
        );
        let tilt_deg = tilt_from_deg(&body, Vec3::z());
        if falls_over {
            check!(tilt_deg > 89.0, "from {start_deg}°: {tilt_deg}°");
        } else {
            check!(tilt_deg < 1.0, "from {start_deg}°: {tilt_deg}°");
        }
    }
}

/// Thrust over the weight lifts every point off the ground, and the ground pushes no more.
#[test]
fn lifts_off_cleanly() {
    let (mass, points, friction) = quail_box();
    let mut contact = level_ground(points, friction);
    let mut body = resting(&contact, &mass, UnitQuaternion::identity());
    let thrust_n = 1.5 * weight_n(&mass);
    let thrust = Vec3::new(0.0, 0.0, -thrust_n);
    run(
        &mut body,
        &mut contact,
        &mass,
        thrust,
        Vec3::zeros(),
        0.5,
        |_, _, _| {},
    );
    let wrench = contact.wrench(&body, thrust_n, H);
    check!(!wrench.touching);
    check!(wrench.force_ned_n == Vec3::zeros());
    check!(wrench.torque_nm == Vec3::zeros());
}

/// A pinned corner holds where it was, the thrust pulling on it: with no end while the thrust
/// stays under the weight, then for its hold past the first step the thrust passes the weight,
/// then lets go for good.
#[test]
fn a_pinned_corner_holds_for_its_time_past_lifting_the_weight_then_lets_go() {
    const REAR_LEFT: usize = 2;
    const HOLD_S: f32 = 0.3;
    let (mass, points, friction) = quail_box();
    let mut contact = Contact {
        pin: Some(Pin::new(REAR_LEFT, weight_n(&mass), HOLD_S)),
        ..level_ground(points, friction)
    };
    let mut body = resting(&contact, &mass, UnitQuaternion::identity());
    let corner_ned_m =
        |body: &Body| body.position_ned_m + body.attitude * points.points_m()[REAR_LEFT];
    let start_ned_m = corner_ned_m(&body);
    // Under the weight the clock doesn't start: held past the hold.
    let under = Vec3::new(0.0, 0.0, -0.9 * weight_n(&mass));
    run(
        &mut body,
        &mut contact,
        &mass,
        under,
        Vec3::zeros(),
        2.0 * HOLD_S,
        |_, _, _| {},
    );
    check!(contact.pin.is_some_and(|pin| pin.lifting_s.is_none()));
    // Over it the corner stays within 2 mm while the body turns about it, short of the hold.
    let lifting = Vec3::new(0.0, 0.0, -1.2 * weight_n(&mass));
    let mut drift_m = 0.0f32;
    run(
        &mut body,
        &mut contact,
        &mass,
        lifting,
        Vec3::zeros(),
        HOLD_S - 0.01,
        |body, _, _| {
            drift_m = drift_m.max((corner_ned_m(body) - start_ned_m).norm());
        },
    );
    check!(drift_m < 0.002);
    check!(contact.pin.is_some());
    // About the rear-left corner the thrust rolls it left and pitches it nose up.
    check!(body.angular_velocity_radps.x < 0.0);
    check!(body.angular_velocity_radps.y > 0.0);
    // Past the hold it lets go, and the corner leaves the ground.
    run(
        &mut body,
        &mut contact,
        &mass,
        lifting,
        Vec3::zeros(),
        0.3,
        |_, _, _| {},
    );
    check!(contact.pin.is_none());
    check!(corner_ned_m(&body).z < start_ned_m.z - 0.02);
}

/// A point pinned in the air feels nothing until it touches, then the pin holds it there.
#[test]
fn a_point_pinned_in_the_air_falls_free_until_it_touches() {
    let (mass, points, friction) = quail_box();
    let mut contact = Contact {
        pin: Some(Pin::new(0, weight_n(&mass), 1.0)),
        ..level_ground(points, friction)
    };
    let mut body = Body {
        position_ned_m: Vec3::new(0.0, 0.0, -0.5),
        ..Body::default()
    };
    let aloft = contact.wrench(&body, 0.0, H);
    check!(!aloft.touching);
    check!(aloft.force_ned_n == Vec3::zeros());
    check!(contact.pin.is_some_and(|pin| pin.anchor_ned_m.is_none()));
    // Dropped onto the ground, it comes to rest held where the point first touched.
    run(
        &mut body,
        &mut contact,
        &mass,
        Vec3::zeros(),
        Vec3::zeros(),
        1.0,
        |_, _, _| {},
    );
    let anchor_ned_m = contact.pin.and_then(|pin| pin.anchor_ned_m);
    check!(anchor_ned_m.is_some_and(|anchor_ned_m| anchor_ned_m.z > 0.0 && anchor_ned_m.z < 0.01));
}
