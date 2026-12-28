//! A `SimCopter` on contact points ([`airframes::quail_x4_on_box`]): it starts at rest on them
//! with no drop, rests on a slope, lies on its back, stays bounded on extreme commands and a
//! hard landing, and rejects a slope or a pinned point it can't have. The contact's own physics
//! (load shares, pivot, tip, pin) is in `src/contact/tests.rs`.

use std::time::Duration;

use assert2::check;
use lapwing::nalgebra::UnitQuaternion;
use lapwing::{Actuator, ActuatorCommand, GRAVITY, StateSource, Vec3, VehicleState};
use lapwing_sim::{ModelError, SimCopter, Start, airframes};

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
        level_rest().with_pinned_contact_point(0, 1.25).err() == Some(ModelError::NoGroundContact)
    );
    check!(
        on_box().with_ground_slope(f32::NAN, 0.0).err()
            == Some(ModelError::NotFinite("slope roll_rad"))
    );
    check!(
        on_box().with_pinned_contact_point(8, 1.25).err() == Some(ModelError::ContactPointIndex(8))
    );
    check!(
        on_box().with_pinned_contact_point(0, 0.0).err()
            == Some(ModelError::NotPositive("release_thrust_to_weight"))
    );
}

/// A pinned corner holds while the thrust stays under its release (1.25 times the weight here),
/// the box turning about it, and lets go once the thrust passes it.
#[test]
fn a_pinned_corner_holds_under_its_release_and_lets_go_past_it() {
    const REAR_LEFT: usize = 2;
    const RELEASE: f32 = 1.25;
    // All four motors at the command for this thrust-to-weight on the Quail's curve,
    // `2.96 · command^1.50`.
    let command = |thrust_to_weight: f32| (thrust_to_weight / 2.96f32).powf(1.0 / 1.5);
    let points = airframes::quail_x4_on_box()
        .model
        .ground_contact
        .expect("box corners");
    let corner_m = |state: &VehicleState| {
        state.position_m.z - (state.attitude * points.points_m()[REAR_LEFT]).z
    };
    let mut vehicle = on_box()
        .with_pinned_contact_point(REAR_LEFT, RELEASE)
        .expect("a box corner");
    let start_m = corner_m(&vehicle.state(Duration::ZERO));
    let mut highest_m = f32::NEG_INFINITY;
    run(&mut vehicle, command(1.15), 0.3, |state| {
        highest_m = highest_m.max(corner_m(state))
    });
    check!(highest_m - start_m < 0.002);
    run(&mut vehicle, command(1.4), 0.5, |_| {});
    check!(corner_m(&vehicle.state(Duration::ZERO)) - start_m > 0.05);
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
