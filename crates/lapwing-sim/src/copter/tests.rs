use approx::assert_relative_eq;
use assert2::check;
use lapwing::nalgebra::UnitQuaternion;
use lapwing::{GRAVITY, Vec3};

use super::*;
use crate::airframes;
use crate::lockstep::vehicle_state;
use crate::perturbations::{GyroNoise, Vibration};

const TICK: Duration = Duration::from_millis(4);

fn vehicle() -> SimCopter {
    let airframe = airframes::quad_x();
    SimCopter::new(airframe.model, &airframe.mixer).expect("valid airframe")
}

fn motors(command: f32) -> ActuatorCommand {
    ActuatorCommand {
        motors: [command; ActuatorCommand::SLOTS],
        ..Default::default()
    }
}

/// Runs `ticks` loop ticks: read state, then actuate `command`, as `FlightLoop::step` does.
fn fly(vehicle: &mut SimCopter, command: &ActuatorCommand, ticks: usize) -> VehicleState {
    let mut state = vehicle.state(Duration::ZERO);
    for _ in 0..ticks {
        state = vehicle.state(TICK);
        vehicle.actuate(command);
    }
    state
}

#[test]
fn starts_at_rest_on_the_ground() {
    let mut vehicle = vehicle();
    let state = vehicle.state(Duration::ZERO);
    check!(state == vehicle_state(&Body::default(), Vec3::zeros()));
    check!(vehicle.on_ground());
    check!(vehicle.time_s() == 0.0);
}

#[test]
fn priming_call_does_not_step() {
    let mut vehicle = vehicle();
    vehicle.actuate(&motors(1.0));
    vehicle.state(Duration::ZERO);
    check!(vehicle.time_s() == 0.0);
    check!(vehicle.motor_thrusts_n() == [0.0; ActuatorCommand::SLOTS]);
}

#[test]
fn state_steps_the_last_actuated_command() {
    let mut vehicle = vehicle();
    vehicle.state(TICK);
    // Nothing commanded yet: the motors stay stopped.
    check!(vehicle.motor_thrusts_n()[0] == 0.0);
    vehicle.actuate(&motors(1.0));
    vehicle.state(TICK);
    check!(vehicle.motor_thrusts_n()[0] > 0.0);
    assert_relative_eq!(vehicle.time_s(), 0.008, epsilon = 1e-6);
}

#[test]
fn idle_stays_on_the_ground_at_rest() {
    let mut vehicle = vehicle();
    let state = fly(&mut vehicle, &motors(0.3), 250);
    check!(vehicle.on_ground());
    check!(state.position_m == Vec3::zeros());
    assert_relative_eq!(state.acceleration_mps2, Vec3::zeros(), epsilon = 1e-4);
}

#[test]
fn full_throttle_takes_off_and_climbs() {
    let mut vehicle = vehicle();
    let state = fly(&mut vehicle, &motors(1.0), 250);
    check!(!vehicle.on_ground());
    check!(state.position_m.z > 1.0);
    check!(state.velocity_mps.z > 0.0);
    check!(state.acceleration_mps2.z > 0.0);
}

#[test]
fn cutting_the_motors_falls_back_and_lands() {
    let mut vehicle = vehicle();
    fly(&mut vehicle, &motors(1.0), 125);
    // Coasting up after the cut: gravity plus drag against the climb, once the props spin down.
    let coasting = fly(&mut vehicle, &motors(0.0), 50);
    check!(coasting.velocity_mps.z > 0.0);
    check!(coasting.acceleration_mps2.z < -GRAVITY);
    let landed = fly(&mut vehicle, &motors(0.0), 2000);
    check!(vehicle.on_ground());
    check!(landed.position_m.z == 0.0);
    check!(landed.velocity_mps == Vec3::zeros());
}

/// A tick longer than the max step is split into equal steps no longer than it, so a slower
/// loop still integrates finely: a 10 ms tick at 1 ms steps matches ten 1 ms ticks.
#[test]
fn long_ticks_split_into_max_steps() {
    let model = MultirotorModel {
        max_step_s: 0.001,
        ..airframes::quad_x().model
    };
    let mixer = airframes::quad_x().mixer;
    let mut coarse = SimCopter::new(model, &mixer).expect("valid airframe");
    let mut fine = coarse.clone();
    coarse.actuate(&motors(1.0));
    fine.actuate(&motors(1.0));
    let long = coarse.state(Duration::from_millis(10));
    let mut short = fine.state(Duration::ZERO);
    for _ in 0..10 {
        short = fine.state(Duration::from_millis(1));
    }
    assert_relative_eq!(long.position_m, short.position_m, epsilon = 1e-6);
    assert_relative_eq!(long.velocity_mps, short.velocity_mps, epsilon = 1e-5);
    assert_relative_eq!(coarse.time_s(), 0.010, epsilon = 1e-9);
}

#[test]
fn servos_are_ignored() {
    let mut vehicle = vehicle();
    let command = ActuatorCommand {
        servos: [1.0; ActuatorCommand::SLOTS],
        ..Default::default()
    };
    let state = fly(&mut vehicle, &command, 50);
    check!(vehicle.motor_thrusts_n() == [0.0; ActuatorCommand::SLOTS]);
    check!(state.position_m == Vec3::zeros());
}

#[test]
fn airspeed_is_against_the_wind() {
    let wind = Wind {
        steady_mps: Vec3::new(3.0, 4.0, 0.0),
        gust: None,
    };
    let mut vehicle = vehicle().with_wind(wind);
    // At rest on the ground in a 5 m/s wind.
    let state = vehicle.state(Duration::ZERO);
    assert_relative_eq!(state.airspeed_mps.unwrap_or(f32::NAN), 5.0, epsilon = 1e-5);
}

#[test]
fn wind_pushes_an_airborne_vehicle_downwind() {
    let wind = Wind {
        steady_mps: Vec3::new(0.0, 5.0, 0.0),
        gust: None,
    };
    let mut vehicle = vehicle().with_wind(wind);
    let state = fly(&mut vehicle, &motors(1.0), 500);
    check!(state.velocity_mps.y > 0.5);
    check!(state.position_m.x.abs() < 1e-3);
}

#[test]
fn rejects_an_invalid_model_or_a_servo_mixer() {
    let airframe = airframes::quad_x();
    let model = MultirotorModel {
        max_step_s: 0.0,
        ..airframe.model
    };
    check!(
        SimCopter::new(model, &airframe.mixer).err() == Some(ModelError::NotPositive("max_step_s"))
    );
    check!(SimCopter::new(airframe.model, &TableMixer::tri()).err() == Some(ModelError::Servo(0)));
}

#[test]
fn same_commands_give_the_same_state() {
    let run = || {
        let mut vehicle = vehicle().with_wind(Wind {
            steady_mps: Vec3::new(1.0, -2.0, 0.0),
            gust: None,
        });
        let mut command = motors(0.7);
        command.motors[0] = 0.75;
        fly(&mut vehicle, &command, 500)
    };
    check!(run() == run());
}

fn perturbed(perturbations: Perturbations) -> SimCopter {
    vehicle()
        .with_perturbations(perturbations)
        .expect("valid perturbations")
}

/// Each `state` call advances `time_scale` times its `dt` of simulated time.
#[test]
fn time_scale_runs_the_physics_ahead_of_the_ticks() {
    // (time scale, simulated s after 10 ticks of 4 ms)
    let cases = [(1.0, 0.04), (1.12, 0.0448), (2.0, 0.08)];
    for (time_scale, expected_s) in cases {
        let mut vehicle = perturbed(Perturbations {
            time_scale,
            ..Default::default()
        });
        for _ in 0..10 {
            vehicle.state(Duration::from_millis(4));
        }
        assert_relative_eq!(vehicle.time_s(), expected_s, epsilon = 1e-6);
    }
}

#[test]
fn rejects_invalid_perturbations() {
    let perturbations = Perturbations {
        actuator_delay_s: 1.0,
        ..Default::default()
    };
    check!(
        vehicle().with_perturbations(perturbations).err()
            == Some(ModelError::DelayTooLong("actuator_delay_s"))
    );
}

/// A command reaches the motors one tick (the hold) plus `actuator_delay_s` after `actuate`,
/// to the 1 ms tick.
#[test]
fn delays_motor_commands_by_actuator_delay() {
    const MS: Duration = Duration::from_millis(1);
    for delay_ms in [0_u32, 10, 25] {
        let mut vehicle = perturbed(Perturbations {
            actuator_delay_s: delay_ms as f32 * 1e-3,
            ..Default::default()
        });
        vehicle.actuate(&motors(1.0));
        // The step that starts `delay_ms` after `actuate` is the first to spin the motors.
        for _ in 0..delay_ms {
            vehicle.state(MS);
        }
        check!(vehicle.motor_thrusts_n()[0] == 0.0, "{delay_ms} ms");
        vehicle.state(MS);
        check!(vehicle.motor_thrusts_n()[0] > 0.0, "{delay_ms} ms");
    }
}

/// At rest on the ground the true rates are zero, so the reported rates are the noise alone.
#[test]
fn gyro_noise_rms_reads_back() {
    const SAMPLES: usize = 10_000;
    let rms_radps = Vec3::new(0.01, 0.02, 0.05);
    let mut vehicle = perturbed(Perturbations {
        gyro: GyroNoise {
            rms_radps,
            vibration: None,
            seed: 11,
        },
        ..Default::default()
    });
    let sum_squares = (0..SAMPLES)
        .map(|_| vehicle.state(TICK).angular_velocity_radps)
        .fold(Vec3::zeros(), |sum, rates| {
            sum + rates.component_mul(&rates)
        });
    let measured_radps = (sum_squares / SAMPLES as f32).map(libm::sqrtf);
    check!(vehicle.on_ground());
    // The RMS estimate's standard error is RMS/√(2N), 0.7% here.
    assert_relative_eq!(measured_radps, rms_radps, max_relative = 0.03);
}

/// Zero crossings over a second of 1 kHz samples give the tone's frequency, and the peak its
/// amplitude.
#[test]
fn vibration_tone_reads_back() {
    const MS: Duration = Duration::from_millis(1);
    let amplitude_radps = Vec3::new(0.05, 0.1, 0.02);
    let frequency_hz = 80.0;
    let mut vehicle = perturbed(Perturbations {
        gyro: GyroNoise {
            vibration: Some(Vibration {
                amplitude_radps,
                frequency_hz,
            }),
            ..Default::default()
        },
        ..Default::default()
    });
    let rolls: Vec<f32> = (0..1000)
        .map(|_| vehicle.state(MS).angular_velocity_radps.x)
        .collect();
    let crossings = rolls
        .windows(2)
        .filter(|pair| (pair[0] < 0.0) != (pair[1] < 0.0))
        .count();
    check!((crossings as f32 / 2.0 - frequency_hz).abs() <= 1.0);
    let peak_radps = rolls
        .iter()
        .fold(0.0_f32, |peak, roll| peak.max(roll.abs()));
    // 1 kHz samples land within 0.04 cycle of the peak: sin ≥ 0.97.
    assert_relative_eq!(peak_radps, amplitude_radps.x, max_relative = 0.03);
}

/// From rest in the air, the disturbance moment accelerates each axis at `M / I`.
#[test]
fn disturbance_moment_accelerates_the_body() {
    let moment_nm = Vec3::new(0.01, -0.02, 0.005);
    let mut vehicle = perturbed(Perturbations {
        disturbance_moment_nm: moment_nm,
        ..Default::default()
    });
    vehicle.lockstep.body.position_ned_m.z = -10.0;
    let h_s = 0.001;
    let state = vehicle.state(Duration::from_millis(1));
    let expected_radps2 = moment_nm.component_div(&vehicle.dynamics.model.inertia_kgm2);
    assert_relative_eq!(
        state.angular_velocity_radps / h_s,
        expected_radps2,
        max_relative = 1e-4
    );
}

/// The multirotor's loads: thrust along body −z, drag against the air-relative velocity, and
/// damping against the body rates.
#[test]
fn loads_point_the_contract_way() {
    let model = airframes::quad_x().model;
    let mut dynamics = vehicle().dynamics;
    dynamics.begin(1.0);
    // All motors at full command after a step far longer than the lag: full thrust.
    let full_n = 4.0 * model.max_thrust_n;
    let alpha = 1.0 - libm::expf(-1.0 / model.motor_time_constant_s);
    let thrust_n = full_n * alpha * alpha;
    // (roll rad, body velocity NED m/s, wind NED m/s, body rates rad/s, expected force NED N)
    let cases = [
        (
            0.0,
            Vec3::zeros(),
            Vec3::zeros(),
            Vec3::zeros(),
            Vec3::new(0.0, 0.0, -thrust_n),
        ),
        (
            0.0,
            Vec3::new(2.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            Vec3::zeros(),
            Vec3::new(-2.0, 1.0, 0.0) * model.drag_n_per_mps + Vec3::new(0.0, 0.0, -thrust_n),
        ),
        // Banked right, the thrust leans east (NED +y).
        (
            0.2,
            Vec3::zeros(),
            Vec3::zeros(),
            Vec3::new(1.0, -1.0, 0.5),
            Vec3::new(0.0, libm::sinf(0.2), -libm::cosf(0.2)) * thrust_n,
        ),
    ];
    for (roll_rad, velocity_ned_mps, wind_ned_mps, rates_radps, force_ned_n) in cases {
        let mut dynamics = dynamics.clone();
        let body = Body {
            velocity_ned_mps,
            attitude: UnitQuaternion::from_euler_angles(roll_rad, 0.0, 0.0),
            angular_velocity_radps: rates_radps,
            ..Body::default()
        };
        let loads = dynamics.loads(&motors(1.0), &body, wind_ned_mps);
        assert_relative_eq!(loads.force_ned_n, force_ned_n, epsilon = 1e-5);
        assert_relative_eq!(
            loads.damping_nm,
            model
                .angular_damping_nm_per_radps
                .component_mul(&rates_radps)
        );
        assert_relative_eq!(
            dynamics.lift_n(&body),
            thrust_n * libm::cosf(roll_rad),
            epsilon = 1e-5
        );
    }
}

/// The drag's torque about the center of mass, from its center
/// [`drag_center_height_m`](MultirotorModel::drag_center_height_m) up the body −z axis: air
/// across the body pushes its top downwind; air along body z, through the center, turns
/// nothing.
#[test]
fn drag_above_the_center_of_mass_turns_the_top_downwind() {
    const HEIGHT_M: f32 = 0.05;
    let model = MultirotorModel {
        drag_center_height_m: HEIGHT_M,
        ..airframes::quad_x().model
    };
    let mut dynamics = SimCopter::new(model, &airframes::quad_x().mixer)
        .expect("valid airframe")
        .dynamics;
    dynamics.begin(0.001);
    let drag_nm_per_mps = HEIGHT_M * model.drag_n_per_mps;
    // (roll rad, body velocity NED m/s, wind NED m/s, expected torque FRD N·m)
    let cases = [
        // Moving right (body +y, level, nose north: east): rolls left.
        (
            0.0,
            Vec3::new(0.0, 2.0, 0.0),
            Vec3::zeros(),
            Vec3::new(-2.0 * drag_nm_per_mps, 0.0, 0.0),
        ),
        // Moving forward (body +x): pitches nose up.
        (
            0.0,
            Vec3::new(3.0, 0.0, 0.0),
            Vec3::zeros(),
            Vec3::new(0.0, 3.0 * drag_nm_per_mps, 0.0),
        ),
        // Falling level (body +z): through the center, no torque.
        (0.0, Vec3::new(0.0, 0.0, 4.0), Vec3::zeros(), Vec3::zeros()),
        // At rest in a wind from the east (blowing west): air from the right, as moving
        // right, rolls it left.
        (
            0.0,
            Vec3::zeros(),
            Vec3::new(0.0, -2.0, 0.0),
            Vec3::new(-2.0 * drag_nm_per_mps, 0.0, 0.0),
        ),
        // Rolled 90° right, falling: the fall comes up through its right side (body +y), so
        // it rolls back left.
        (
            core::f32::consts::FRAC_PI_2,
            Vec3::new(0.0, 0.0, 4.0),
            Vec3::zeros(),
            Vec3::new(-4.0 * drag_nm_per_mps, 0.0, 0.0),
        ),
    ];
    for (roll_rad, velocity_ned_mps, wind_ned_mps, torque_nm) in cases {
        let body = Body {
            position_ned_m: Vec3::new(0.0, 0.0, -10.0),
            velocity_ned_mps,
            attitude: UnitQuaternion::from_euler_angles(roll_rad, 0.0, 0.0),
            ..Body::default()
        };
        // Motors stopped: the drag's is the only torque.
        let loads = dynamics.clone().loads(&motors(0.0), &body, wind_ned_mps);
        assert_relative_eq!(loads.torque_nm, torque_nm, epsilon = 1e-6);
    }
}

/// With no drag center height, the torque is the motors' alone, bit for bit, even at an
/// infinite airspeed (where `0 × ∞` would be NaN).
#[test]
fn drag_through_the_center_of_mass_leaves_the_motor_torque() {
    let mut dynamics = vehicle().dynamics;
    check!(dynamics.model.drag_center_height_m == 0.0);
    dynamics.begin(0.001);
    let mut command = motors(0.6);
    command.motors[0] = 0.8;
    for velocity_ned_mps in [Vec3::new(1.0, -2.0, 3.0), Vec3::repeat(f32::INFINITY)] {
        let body = Body {
            velocity_ned_mps,
            attitude: UnitQuaternion::from_euler_angles(0.3, -0.2, 1.0),
            ..Body::default()
        };
        let mut motors_only = dynamics.clone();
        motors_only.motors.spin(&command.motors, motors_only.alpha);
        let (_, motor_torque_nm) = motors_only.motors.wrench();
        let loads = dynamics.clone().loads(&command, &body, Vec3::zeros());
        check!(loads.torque_nm == motor_torque_nm, "{velocity_ned_mps:?}");
    }
}

/// Motors stopped, a body dropped tilted 1 rad is turned upright by its fall through the air: with
/// the drag's center above the center of mass the tilt shrinks; with it at the center the body
/// stays as dropped.
#[test]
fn a_tilted_body_falling_turns_upright() {
    let tilt_after_fall_rad = |drag_center_height_m: f32| {
        let airframe = airframes::quadcopter_x();
        let model = MultirotorModel {
            drag_center_height_m,
            ..airframe.model
        };
        let mut vehicle = SimCopter::new(model, &airframe.mixer).expect("valid airframe");
        vehicle.lockstep.body.position_ned_m.z = -100.0;
        vehicle.lockstep.body.attitude = UnitQuaternion::from_euler_angles(1.0, 0.0, 0.0);
        let state = fly(&mut vehicle, &motors(0.0), 125);
        check!(!vehicle.on_ground());
        state.roll_rad
    };
    // Half a second of fall turns `quadcopter_x` from 1 rad to 0.71 (measured), not past level.
    let righted_rad = tilt_after_fall_rad(airframes::quadcopter_x().model.drag_center_height_m);
    check!((0.0..0.85).contains(&righted_rad));
    assert_relative_eq!(tilt_after_fall_rad(0.0), 1.0, epsilon = 1e-4);
}

/// The ground holds a resting vehicle level, so the wind's drag torque doesn't tip it.
#[test]
fn wind_does_not_tip_a_resting_vehicle() {
    let airframe = airframes::quadcopter_x();
    let mut vehicle = SimCopter::new(airframe.model, &airframe.mixer)
        .expect("valid airframe")
        .with_wind(Wind {
            steady_mps: Vec3::new(8.0, 6.0, 0.0),
            gust: None,
        });
    let state = fly(&mut vehicle, &motors(0.3), 500);
    check!(vehicle.on_ground());
    check!(state.roll_rad.abs() < 1e-6);
    check!(state.pitch_rad.abs() < 1e-6);
    check!(state.angular_velocity_radps == Vec3::zeros());
}

/// On sloping ground a resting vehicle sits at the slope's attitude, still, idle or at part
/// thrust; with the lift past its weight it leaves from that attitude. A non-finite slope is
/// level.
#[test]
fn a_slope_holds_a_resting_vehicle_at_its_attitude() {
    // (roll rad, pitch rad, expected roll, expected pitch)
    let rows = [
        (0.0, 0.1, 0.0, 0.1),
        (-0.05, 0.0, -0.05, 0.0),
        (0.05, -0.08, 0.05, -0.08),
        (f32::NAN, 0.1, 0.0, 0.1),
        (0.1, f32::INFINITY, 0.1, 0.0),
        (f32::NEG_INFINITY, f32::NAN, 0.0, 0.0),
    ];
    for (roll_rad, pitch_rad, roll, pitch) in rows {
        let airframe = airframes::quad_x();
        let sloped = || {
            SimCopter::new(airframe.model, &airframe.mixer)
                .expect("valid airframe")
                .with_ground_slope(roll_rad, pitch_rad)
        };
        for command in [0.0, 0.3] {
            let mut vehicle = sloped();
            let state = fly(&mut vehicle, &motors(command), 250);
            check!(vehicle.on_ground(), "{roll_rad}, {pitch_rad}");
            check!(
                (state.roll_rad - roll).abs() < 1e-5,
                "{roll_rad}: {}",
                state.roll_rad
            );
            check!(
                (state.pitch_rad - pitch).abs() < 1e-5,
                "{pitch_rad}: {}",
                state.pitch_rad
            );
            // Rolled and pitched at once, the contact keeps the heading of the body against
            // its rest frame, which a level start reads 0.23° off at the steepest row.
            check!(state.heading_rad.abs() < 0.005, "{roll_rad}, {pitch_rad}");
            check!(state.angular_velocity_radps == Vec3::zeros());
        }
        // The first step off the ground starts from the slope's attitude.
        let mut vehicle = sloped();
        fly(&mut vehicle, &motors(0.0), 10);
        let state = fly(&mut vehicle, &motors(1.0), 15);
        check!(!vehicle.on_ground(), "{roll_rad}, {pitch_rad}");
        check!(
            (state.roll_rad - roll).abs() < 0.01,
            "{roll_rad}: {}",
            state.roll_rad
        );
        check!(
            (state.pitch_rad - pitch).abs() < 0.01,
            "{pitch_rad}: {}",
            state.pitch_rad
        );
    }
}
