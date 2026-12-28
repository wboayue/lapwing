//! A `SimCopter` on contact points ([`airframes::quail_x4_on_box`]): it starts at rest on them
//! with no drop (a low start too), reads off the ground in the air, rests on a slope its
//! friction holds, lies on its back, stays bounded on extreme commands and a hard landing and
//! still at its stability bound, holds a pinned corner for its time, and rejects a slope or a
//! pinned point it can't have. The contact's own physics
//! (load shares, pivot, tip, pin) is in `src/contact/tests.rs`.

use std::time::Duration;

use assert2::check;
use lapwing::nalgebra::UnitQuaternion;
use lapwing::{Actuator, ActuatorCommand, GRAVITY, StateSource, Vec3, VehicleState};
use lapwing_sim::{ContactPoints, ModelError, SimCopter, Start, airframes};

const STEP: Duration = Duration::from_millis(4);

/// The box's bottom and top below the center of mass, in m (`quail_x4_on_box`).
const BOTTOM_M: f32 = 0.0726;
const TOP_M: f32 = BOTTOM_M - 0.10;

fn on_box() -> SimCopter {
    let airframe = airframes::quail_x4_on_box();
    SimCopter::new(airframe.model, &airframe.mixer).expect("valid airframe")
}

/// Each corner's spring and the weight it shares with three others, in N/m and N.
fn stiffness_and_weight() -> (f32, f32) {
    let model = airframes::quail_x4_on_box().model;
    let points = model.ground_contact.expect("box corners");
    (points.stiffness_n_per_m, model.mass_kg * GRAVITY)
}

/// Steps `vehicle` under all four motors at `command` for `seconds`, calling `each` with each
/// state.
fn run(vehicle: &mut SimCopter, command: f32, seconds: f32, mut each: impl FnMut(&VehicleState)) {
    let mut motors = [0.0; ActuatorCommand::SLOTS];
    motors[..4].fill(command);
    for _ in 0..(seconds / STEP.as_secs_f32()).round() as usize {
        vehicle.actuate(&ActuatorCommand {
            motors,
            ..Default::default()
        });
        each(&vehicle.state(STEP));
    }
}

fn is_finite(state: &VehicleState) -> bool {
    let vectors = [
        state.position_m,
        state.velocity_mps,
        state.acceleration_mps2,
        state.angular_velocity_radps,
    ];
    vectors.iter().all(|v| v.iter().all(|x| x.is_finite()))
        && state.attitude.coords.iter().all(|x| x.is_finite())
}

/// The lowest box corner's depth below the ground, in m (negative above it).
fn deepest_corner_m(state: &VehicleState) -> f32 {
    let points = airframes::quail_x4_on_box()
        .model
        .ground_contact
        .expect("box corners");
    points
        .points_m()
        .iter()
        .map(|point_m| -(state.position_m.z - (state.attitude * point_m).z))
        .fold(f32::NEG_INFINITY, f32::max)
}

#[test]
fn starts_at_rest_on_its_corners_with_no_drop() {
    let (stiffness_n_per_m, weight_n) = stiffness_and_weight();
    let rest_m = BOTTOM_M - weight_n / (4.0 * stiffness_n_per_m);
    let mut vehicle = on_box();
    check!((vehicle.state(Duration::ZERO).position_m.z - rest_m).abs() < 1e-6);
    let mut farthest_m = 0.0f32;
    run(&mut vehicle, 0.0, 5.0, |state| {
        farthest_m = farthest_m.max((state.position_m.z - rest_m).abs());
    });
    // A drop would bounce it on the springs; resting where it starts, it moves under 0.01 mm.
    check!(farthest_m < 1e-5);
    check!(vehicle.on_ground());
}

/// A start on contact points low enough to put a corner below the ground rests on them, at no
/// speed, rather than thrown up by the buried springs; one above that starts where it is.
#[test]
fn a_start_below_its_rest_height_rests_on_its_corners() {
    let (stiffness_n_per_m, weight_n) = stiffness_and_weight();
    let rest_m = BOTTOM_M - weight_n / (4.0 * stiffness_n_per_m);
    // (start altitude, m; where it starts, m)
    let cases = [(0.0, rest_m), (0.01, rest_m), (0.05, rest_m), (1.0, 1.0)];
    for (altitude_m, placed_m) in cases {
        let start = Start {
            position_m: Vec3::new(3.0, 4.0, altitude_m),
            velocity_mps: Vec3::zeros(),
            attitude: UnitQuaternion::identity(),
            angular_velocity_radps: Vec3::zeros(),
        };
        let mut vehicle = on_box().with_start(start);
        let start_m = vehicle.state(Duration::ZERO).position_m.z;
        check!(
            (start_m - placed_m).abs() < 1e-6,
            "{altitude_m} m: placed at {start_m}"
        );
        let mut fastest_up_mps = 0.0f32;
        // 0.3 s: the 1 m start, falling, lands at 0.45 s.
        run(&mut vehicle, 0.0, 0.3, |state| {
            fastest_up_mps = fastest_up_mps.max(state.velocity_mps.z)
        });
        check!(fastest_up_mps < 0.01, "{altitude_m} m");
    }
}

/// In the air on contact points it reads off the ground, landed back on them it reads on it.
#[test]
fn reads_off_the_ground_in_the_air() {
    let aloft = Start {
        position_m: Vec3::new(0.0, 0.0, 2.0),
        velocity_mps: Vec3::zeros(),
        attitude: UnitQuaternion::identity(),
        angular_velocity_radps: Vec3::zeros(),
    };
    let mut vehicle = on_box().with_start(aloft);
    run(&mut vehicle, 0.0, 0.1, |_| {});
    check!(!vehicle.on_ground());
    run(&mut vehicle, 0.0, 3.0, |_| {});
    check!(vehicle.on_ground());
}

/// On a 10° slope, under friction's angle (`atan 0.5`, 27°), the corners' friction holds it:
/// it creeps at most at friction's slip, `SLIP_MPS·tan θ / μ`, 3.5 mm/s (20% margin), where
/// without friction it would slide `g·sin 10°·t²/2`, 3.4 m in 2 s.
#[test]
fn its_friction_holds_it_on_a_slope() {
    const SLIP_MPS: f32 = 0.01;
    let slope_rad = 10f32.to_radians();
    let friction = airframes::quail_x4_on_box().model.ground_friction;
    let creep_mps = SLIP_MPS * slope_rad.tan() / friction;
    let mut vehicle = on_box()
        .with_ground_slope(0.0, slope_rad)
        .expect("contact points");
    let start_m = vehicle.state(Duration::ZERO).position_m;
    run(&mut vehicle, 0.0, 2.0, |_| {});
    let moved_m = (vehicle.state(Duration::ZERO).position_m - start_m).norm();
    check!(moved_m < 1.2 * creep_mps * 2.0);
}

#[test]
fn rests_on_a_slope_level_to_it() {
    let (roll_rad, pitch_rad) = (2.0f32.to_radians(), -3.0f32.to_radians());
    let mut vehicle = on_box()
        .with_ground_slope(roll_rad, pitch_rad)
        .expect("contact points");
    run(&mut vehicle, 0.0, 3.0, |_| {});
    let state = vehicle.state(Duration::ZERO);
    let slope = UnitQuaternion::from_euler_angles(roll_rad, pitch_rad, 0.0);
    check!(state.attitude.angle_to(&slope).to_degrees() < 0.05);
    check!(vehicle.on_ground());
}

#[test]
fn rejects_a_slope_or_pin_it_cannot_have() {
    let level = airframes::quail_x4();
    let level_rest = || SimCopter::new(level.model, &level.mixer).expect("valid airframe");
    check!(level_rest().with_ground_slope(0.1, 0.0).err() == Some(ModelError::NoGroundContact));
    check!(
        level_rest().with_pinned_contact_point(0, 0.3).err() == Some(ModelError::NoGroundContact)
    );
    check!(
        on_box().with_ground_slope(f32::NAN, 0.0).err()
            == Some(ModelError::NotFinite("slope roll_rad"))
    );
    check!(
        on_box().with_pinned_contact_point(8, 0.3).err() == Some(ModelError::ContactPointIndex(8))
    );
    for hold_s in [0.0, -1.0, f32::NAN, f32::INFINITY] {
        check!(
            on_box().with_pinned_contact_point(0, hold_s).err()
                == Some(ModelError::NotPositive("hold_s")),
            "{hold_s}"
        );
    }
}

/// A pinned corner holds, the box turning about it, for its hold once the thrust passes the
/// weight, and then lets go; pinned in the air, it falls free.
#[test]
fn a_pinned_corner_holds_for_its_time_then_lets_go() {
    const REAR_LEFT: usize = 2;
    const HOLD_S: f32 = 0.3;
    // All four motors at the command for 1.2 times the weight on the Quail's curve,
    // `2.96 · command^1.50`.
    let command = (1.2f32 / 2.96).powf(1.0 / 1.5);
    let points = airframes::quail_x4_on_box()
        .model
        .ground_contact
        .expect("box corners");
    let corner_m = |state: &VehicleState| {
        state.position_m.z - (state.attitude * points.points_m()[REAR_LEFT]).z
    };
    let mut vehicle = on_box()
        .with_pinned_contact_point(REAR_LEFT, HOLD_S)
        .expect("a box corner");
    let start_m = corner_m(&vehicle.state(Duration::ZERO));
    let mut highest_m = f32::NEG_INFINITY;
    run(&mut vehicle, command, HOLD_S - 0.02, |state| {
        highest_m = highest_m.max(corner_m(state))
    });
    check!(highest_m - start_m < 0.002);
    check!(vehicle.state(Duration::ZERO).roll_rad < -0.01);
    run(&mut vehicle, command, 0.5, |_| {});
    check!(corner_m(&vehicle.state(Duration::ZERO)) - start_m > 0.05);

    // Pinned 2 m up, it falls as free (`g·t²/2`, 0.20 m in 0.2 s) and level.
    let aloft = Start {
        position_m: Vec3::new(0.0, 0.0, 2.0),
        velocity_mps: Vec3::zeros(),
        attitude: UnitQuaternion::identity(),
        angular_velocity_radps: Vec3::zeros(),
    };
    let mut vehicle = on_box()
        .with_start(aloft)
        .with_pinned_contact_point(REAR_LEFT, HOLD_S)
        .expect("a box corner");
    run(&mut vehicle, 0.0, 0.2, |_| {});
    let state = vehicle.state(Duration::ZERO);
    check!((2.0 - state.position_m.z - 0.5 * GRAVITY * 0.04).abs() < 0.01);
    check!(state.angular_velocity_radps.norm() < 1e-4);
}

/// With its stiffness and damping both at 0.99 of `validate`'s bound, it comes to rest on its
/// points from a tumbling drop: the box's eight corners, and eight points on a flat ring, all
/// touching together. Just past the bound it is rejected.
#[test]
fn rests_still_at_its_stability_bound() {
    let base = airframes::quail_x4();
    let ring_m: Vec<Vec3> = (0..8)
        .map(|i| {
            let angle_rad = i as f32 * core::f32::consts::FRAC_PI_4;
            Vec3::new(0.2 * angle_rad.cos(), 0.2 * angle_rad.sin(), 0.07)
        })
        .collect();
    let box_m = ContactPoints::box_corners(0.31, 0.31, 0.10, BOTTOM_M, 1.0, 0.0)
        .points_m()
        .to_vec();
    for (name, points_m) in [("box", box_m), ("ring", ring_m)] {
        // `validate`'s bound: `1/m + r²/I`, its share for 8 points `4/8` of the spring's 1 and
        // the damper's 0.5 per point.
        let farthest_m = points_m.iter().map(|p| p.norm()).fold(0.0, f32::max);
        let per_effective_kg =
            1.0 / base.model.mass_kg + farthest_m * farthest_m / base.model.inertia_kgm2.min();
        let h = base.model.max_step_s;
        let share = 4.0 / 8.0;
        let stiffest_n_per_m = share / (h * h * per_effective_kg);
        let most_damping_n_per_mps = share * 0.5 / (h * per_effective_kg);
        let model_with = |fraction: f32| {
            let mut model = base.model;
            model.ground_contact = Some(
                ContactPoints::new(
                    &points_m,
                    fraction * stiffest_n_per_m,
                    fraction * most_damping_n_per_mps,
                )
                .expect("8 points"),
            );
            model
        };
        check!(
            model_with(1.01).validate() == Err(ModelError::ContactTooStiff),
            "{name}"
        );
        let tumbling = Start {
            position_m: Vec3::new(0.0, 0.0, 0.3),
            velocity_mps: Vec3::new(1.0, 0.0, -5.0),
            attitude: UnitQuaternion::from_euler_angles(0.3, 0.2, 0.0),
            angular_velocity_radps: Vec3::new(3.0, -2.0, 1.0),
        };
        let mut vehicle = SimCopter::new(model_with(0.99), &base.mixer)
            .expect("at the bound")
            .with_start(tumbling);
        let mut finite = true;
        run(&mut vehicle, 0.0, 5.0, |state| finite &= is_finite(state));
        let state = vehicle.state(Duration::ZERO);
        check!(finite, "{name}");
        check!(
            state.velocity_mps.norm() < 0.01,
            "{name}: {}",
            state.velocity_mps.norm()
        );
        check!(
            state.angular_velocity_radps.norm() < 0.01,
            "{name}: {}",
            state.angular_velocity_radps.norm()
        );
    }
}

/// Upside down on the ground at full throttle, its thrust presses the top corners down: finite,
/// sunk no deeper than the four springs under the weight and the thrust (10% margin).
#[test]
fn full_throttle_on_its_back_presses_it_down_and_stays_bounded() {
    let (stiffness_n_per_m, weight_n) = stiffness_and_weight();
    let upside_down = Start {
        position_m: Vec3::zeros(),
        velocity_mps: Vec3::zeros(),
        attitude: UnitQuaternion::from_euler_angles(core::f32::consts::PI, 0.0, 0.0),
        angular_velocity_radps: Vec3::zeros(),
    };
    let mut vehicle = on_box().with_start(upside_down);
    // Resting on its top corners.
    let resting_m = vehicle.state(Duration::ZERO).position_m.z;
    check!((resting_m + TOP_M).abs() < 0.002);
    let thrust_n = 2.96 * weight_n;
    let bound_m = 1.1 * (weight_n + thrust_n) / (4.0 * stiffness_n_per_m);
    let mut deepest_m = 0.0f32;
    let mut finite = true;
    run(&mut vehicle, 1.0, 5.0, |state| {
        finite &= is_finite(state);
        deepest_m = deepest_m.max(deepest_corner_m(state));
    });
    check!(finite);
    check!(deepest_m < bound_m);
    check!(vehicle.on_ground());
}

/// Hitting the ground at 50 m/s, the springs stop it no deeper than they would undamped,
/// `v·√(m / 4k)`, and it comes to rest within 5 s, finite throughout.
#[test]
fn a_fifty_meter_per_second_landing_stays_bounded_and_comes_to_rest() {
    const IMPACT_MPS: f32 = 50.0;
    let (stiffness_n_per_m, weight_n) = stiffness_and_weight();
    let mass_kg = weight_n / GRAVITY;
    let falling = Start {
        position_m: Vec3::new(0.0, 0.0, BOTTOM_M + 0.001),
        velocity_mps: Vec3::new(0.0, 0.0, -IMPACT_MPS),
        attitude: UnitQuaternion::identity(),
        angular_velocity_radps: Vec3::zeros(),
    };
    let mut vehicle = on_box().with_start(falling);
    let bound_m = IMPACT_MPS * (mass_kg / (4.0 * stiffness_n_per_m)).sqrt();
    let mut deepest_m = 0.0f32;
    let mut finite = true;
    run(&mut vehicle, 0.0, 5.0, |state| {
        finite &= is_finite(state);
        deepest_m = deepest_m.max(deepest_corner_m(state));
    });
    check!(finite);
    check!(deepest_m < bound_m);
    let state = vehicle.state(Duration::ZERO);
    check!(state.velocity_mps.norm() < 0.01);
    check!(vehicle.on_ground());
}

/// NaN and infinite commands leave it finite on the ground.
#[test]
fn non_finite_commands_leave_it_finite() {
    for command in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        let mut vehicle = on_box();
        let mut finite = true;
        run(&mut vehicle, command, 2.0, |state| {
            finite &= is_finite(state)
        });
        check!(finite, "{command}");
    }
}
