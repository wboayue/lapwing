use approx::assert_relative_eq;
use assert2::check;
use lapwing::nalgebra::UnitQuaternion;
use lapwing::stabilizers::copter::CopterStabilizer;
use lapwing::stabilizers::vtol::TailsitterStabilizer;
use lapwing::{AttitudeSetpoint, ControlOutput, Mixer, Setpoint, Stabilizer, VehicleState};

use super::*;
use crate::aero::{self, Wash};
use crate::body::Body;
use crate::lockstep::Dynamics;
use crate::motors::Motors;
use crate::wing::{FixedWing, Rotors};

/// ArduPilot's ring model: 3 kg on a 0.35 m diagonal (its default frame).
#[test]
fn ring_inertia_puts_half_the_mass_on_the_motor_ring() {
    let inertia_kgm2 = ring_inertia_kgm2(3.0, 0.35);
    assert_relative_eq!(inertia_kgm2.x, 3.0 * 0.25 * 0.175 * 0.175);
    check!(inertia_kgm2.x == inertia_kgm2.y);
    assert_relative_eq!(inertia_kgm2.z, 2.0 * inertia_kgm2.x);
}

#[test]
fn every_airframe_is_valid() {
    for (name, airframe) in all() {
        check!(airframe.model.validate() == Ok(()), "{name}");
        check!(airframe.guidance.validate() == Ok(()), "{name}");
        check!(airframe.stabilizer.validate() == Ok(()), "{name}");
    }
}

/// The hover and cruise thrusts worked out from each model stay as the tests over them were
/// measured on: (airframe, its thrust setpoint), exact.
#[test]
fn hover_and_cruise_thrusts_are_pinned() {
    let rows = [
        (
            "quad_x",
            quad_x().guidance.altitude.hover_thrust,
            0.504_457_35,
        ),
        (
            "heavy_quad",
            heavy_quad().guidance.altitude.hover_thrust,
            0.617_284,
        ),
        ("racer", racer().guidance.altitude.hover_thrust, 0.154_321),
        (
            "quail_x4",
            quail_x4().guidance.altitude.hover_thrust,
            0.395_680_37,
        ),
        (
            "alia250_hover",
            alia250_hover().guidance.altitude.hover_thrust,
            0.868_940_5,
        ),
        (
            "tailsitter hover",
            tailsitter().guidance.hover.altitude.hover_thrust,
            0.685_871_2,
        ),
        (
            "tailsitter cruise",
            tailsitter().guidance.plane.cruise_thrust,
            0.226_634_55,
        ),
        (
            "explora hover",
            explora().guidance.hover.altitude.hover_thrust,
            0.599_695_3,
        ),
        (
            "explora cruise",
            explora().guidance.plane.cruise_thrust,
            0.522_006_3,
        ),
        (
            "quadplane hover",
            quadplane().guidance.hover.altitude.hover_thrust,
            0.617_284,
        ),
        (
            "quadplane cruise",
            quadplane().guidance.plane.cruise_thrust,
            0.379_223_82,
        ),
        (
            "alia250 hover",
            alia250().guidance.hover.altitude.hover_thrust,
            0.868_940_5,
        ),
        (
            "alia250 cruise",
            alia250().guidance.plane.cruise_thrust,
            0.734_839_26,
        ),
        ("plane cruise", plane().guidance.cruise_thrust, 0.583_053_8),
    ];
    for (row, thrust, pinned) in rows {
        check!(thrust == pinned, "{row}: {thrust:?}");
    }
}

/// Quail X4 keeps the angle D its angle P was designed around and RealFlight's Quail flies
/// (#956, #979), not core's default.
#[test]
fn quail_x4_flies_its_own_angle_d() {
    let attitude = quail_x4().stabilizer.attitude;
    check!(attitude.roll_gains.d == QUAIL_X4_ANGLE_D);
    check!(attitude.pitch_gains.d == QUAIL_X4_ANGLE_D);
    check!(QUAIL_X4_ANGLE_D != lapwing::controllers::attitude::DEFAULT_ANGLE_D);
}

#[test]
fn max_thrust_gives_the_thrust_to_weight() {
    let racer = racer().model;
    assert_relative_eq!(
        4.0 * racer.max_thrust_n / (racer.mass_kg * GRAVITY),
        8.0,
        max_relative = 1e-6
    );
}

/// The hover thrust, through the stabilizer's curve and the mixer, gives motors whose thrust
/// carries the weight.
#[test]
fn hover_thrust_carries_the_weight() {
    for (name, airframe) in all() {
        check_hover_thrust(name, airframe);
    }
    // Power-commanded motors, a 0.8 thrust factor, and a 1.5 thrust curve.
    check_hover_thrust("alia250_hover", alia250_hover());
}

#[test]
fn alia250_is_valid() {
    let airframe = alia250_hover();
    check!(airframe.model.validate() == Ok(()));
    check!(airframe.guidance.validate() == Ok(()));
    check!(airframe.stabilizer.validate() == Ok(()));
}

fn check_hover_thrust(name: &str, airframe: Airframe) {
    let mut stabilizer = CopterStabilizer::new(airframe.stabilizer);
    let level = VehicleState::default();
    let setpoint = Setpoint::Attitude(AttitudeSetpoint {
        thrust: airframe.guidance.altitude.hover_thrust,
        ..Default::default()
    });
    let output: ControlOutput = stabilizer.stabilize(0.004, &setpoint, &level);
    let mut mixer = airframe.mixer;
    let command = mixer.mix(&output);

    let mut motors = Motors::new(airframe.mixer.rows(), &airframe.model.motor_layout());
    motors.spin(&command.motors, 1.0);
    let (thrust_n, _) = motors.wrench();
    assert_relative_eq!(
        thrust_n,
        airframe.model.mass_kg * GRAVITY,
        max_relative = 1e-4
    );
    // Plausible hover: motors neither near idle nor near full (the racer, thrust-to-weight 8,
    // hovers at 0.35).
    for motor in command.motors.iter().filter(|&&motor| motor > 0.0) {
        check!((0.3..0.95).contains(motor), "{name} hover motor {motor}");
    }
}

/// A body rate with its feedforward deflection makes the moment that neither does: the
/// surface cancels the rate damping, on each axis.
#[test]
fn rate_feedforward_cancels_rate_damping() {
    let model = plane().model;
    let airspeed_mps = 15.0;
    let feedforward = plane::rate_feedforward(&model, airspeed_mps);
    let air_mps = Vec3::new(airspeed_mps, 0.0, 0.0);
    let still_nm = aero::wrench(
        &model,
        air_mps,
        Vec3::zeros(),
        Vec3::zeros(),
        Wash::default(),
    )
    .torque_nm;
    for axis in 0..3 {
        let rates_radps = Vec3::ith(axis, 0.5);
        let deflection_rad = rates_radps
            .component_mul(&feedforward)
            .component_mul(&model.max_deflection_rad);
        let torque_nm = aero::wrench(
            &model,
            air_mps,
            rates_radps,
            deflection_rad,
            Wash::default(),
        )
        .torque_nm;
        assert_relative_eq!(torque_nm[axis], still_nm[axis], epsilon = 1e-4);
    }
}

#[test]
fn tailsitters_are_valid() {
    for (name, airframe) in [("tailsitter", tailsitter()), ("explora", explora())] {
        check!(airframe.model.validate() == Ok(()), "{name}");
        check!(airframe.guidance.validate() == Ok(()), "{name}");
        check!(airframe.stabilizer.validate() == Ok(()), "{name}");
    }
}

/// ArduPilot's tailsitter is its plane with 1.5× the thrust (`SIM_Plane.cpp`'s
/// `Plane::Plane`), here split over two motors.
#[test]
fn tailsitter_has_one_and_a_half_times_the_planes_thrust() {
    let (tailsitter, plane) = (tailsitter().model, plane().model);
    assert_relative_eq!(
        2.0 * tailsitter.wing.max_thrust_n,
        1.5 * plane.max_thrust_n,
        max_relative = 1e-6
    );
}

/// Nose up, the hover thrust, through the hover side's curve and the mixer, gives motors whose
/// thrust carries the weight.
#[test]
fn tailsitter_hover_thrust_carries_the_weight() {
    for airframe in [tailsitter(), explora()] {
        check_tailsitter_hover_thrust(airframe);
    }
}

fn check_tailsitter_hover_thrust(airframe: TailsitterAirframe) {
    let mut stabilizer = TailsitterStabilizer::new(airframe.stabilizer);
    let nose_up = VehicleState {
        attitude: UnitQuaternion::from_euler_angles(0.0, core::f32::consts::FRAC_PI_2, 0.0),
        ..Default::default()
    };
    let hover = airframe.guidance.hover.altitude.hover_thrust;
    let setpoint = Setpoint::Attitude(AttitudeSetpoint {
        thrust: hover,
        ..Default::default()
    });
    let output = stabilizer.stabilize(0.004, &setpoint, &nose_up);
    let mut mixer = airframe.mixer;
    let command = mixer.mix(&output);

    // Nose up in still air, after two steps far longer than the motor delay and lag: the
    // first starts the delay, the second runs on the command.
    let mut dynamics = FixedWing::new(
        airframe.model.wing,
        &airframe.mixer,
        Rotors::tailsitter(&airframe.model),
        UnitQuaternion::identity(),
    );
    dynamics.begin(100.0);
    let body = Body {
        attitude: nose_up.attitude,
        ..Body::default()
    };
    for _ in 0..2 {
        dynamics.loads(&command, &body, Vec3::zeros());
    }
    assert_relative_eq!(
        dynamics.lift_n(&body),
        airframe.model.wing.mass_kg * GRAVITY,
        max_relative = 1e-4
    );
    check!((0.5..0.95).contains(&hover), "hover thrust {hover}");
}

/// The quadplane's pusher commands are those its transition and waypoint tests were measured
/// on: at cruise trim, at the forward transition's cap, and for forward thrust at
/// `tan(pitch)` 0.2 (#448 gave the pusher its full range; the values above it keep these).
#[test]
fn quadplane_pusher_commands_are_as_measured() {
    use lapwing::{ControlOutput, CruiseOutput, Mixer, Vec3};
    let airframe = super::quadplane();
    let mut mixer = airframe.mixer;
    let mut pusher = |thrust| {
        let cruise = CruiseOutput {
            thrust,
            moments: Vec3::zeros(),
        };
        mixer
            .mix(&ControlOutput {
                cruise: Some(cruise),
                ..Default::default()
            })
            .motors[4]
    };
    let guidance = airframe.guidance;
    // (what, pusher command, as measured)
    let cases = [
        ("cruise", pusher(guidance.plane.cruise_thrust), 0.3792),
        (
            "transition",
            pusher(guidance.transition.forward_thrust),
            0.9,
        ),
        ("forward thrust", pusher(0.2 * guidance.forward.gain), 0.216),
    ];
    for (what, command, expected) in cases {
        assert!((command - expected).abs() < 1e-4, "{what}: {command}");
    }
}

#[test]
fn quadcopter_x_is_valid() {
    let airframe = quadcopter_x();
    check!(airframe.model.validate() == Ok(()));
    check!(airframe.guidance.validate() == Ok(()));
    check!(airframe.stabilizer.validate() == Ok(()));
}

/// The model gives back the fitted accelerations: roll per unit of motor differential, roll per
/// m/s of air along body y, and the damping and drag decays.
#[test]
fn quadcopter_x_model_gives_the_fitted_accelerations() {
    let model = quadcopter_x().model;
    let roll_kgm2 = model.inertia_kgm2.x;
    assert_relative_eq!(
        model.moment_arm_m * model.max_thrust_n / roll_kgm2,
        QUADCOPTER_X_ROLL_RADPS2_PER_DIFFERENTIAL,
        max_relative = 1e-5
    );
    assert_relative_eq!(
        model.drag_center_height_m * model.drag_n_per_mps / roll_kgm2,
        QUADCOPTER_X_ROLL_RADPS2_PER_MPS,
        max_relative = 1e-5
    );
    assert_relative_eq!(
        model.angular_damping_nm_per_radps.x / roll_kgm2,
        QUADCOPTER_X_RATE_DAMPING_PER_S,
        max_relative = 1e-5
    );
    assert_relative_eq!(
        model.drag_n_per_mps / model.mass_kg,
        QUADCOPTER_X_DRAG_PER_S,
        max_relative = 1e-5
    );
    assert_relative_eq!(
        4.0 * model.max_thrust_n / (model.mass_kg * GRAVITY),
        QUADCOPTER_X_THRUST_TO_WEIGHT,
        max_relative = 1e-5
    );
}

/// RealFlight's measured hover thrust carries the fitted model's weight within 2% (the altitude
/// loop's I holds the rest): the two were measured apart.
#[test]
fn quadcopter_x_hover_thrust_nearly_carries_the_weight() {
    let airframe = quadcopter_x();
    let mut stabilizer = CopterStabilizer::new(airframe.stabilizer);
    let setpoint = Setpoint::Attitude(AttitudeSetpoint {
        thrust: airframe.guidance.altitude.hover_thrust,
        ..Default::default()
    });
    let output = stabilizer.stabilize(0.004, &setpoint, &VehicleState::default());
    let mut mixer = airframe.mixer;
    let command = mixer.mix(&output);
    let mut motors = Motors::new(airframe.mixer.rows(), &airframe.model.motor_layout());
    motors.spin(&command.motors, 1.0);
    let (thrust_n, _) = motors.wrench();
    assert_relative_eq!(
        thrust_n,
        airframe.model.mass_kg * GRAVITY,
        max_relative = 0.02
    );
}

/// Each tailsitter thrust gain moved to the square-root curve moves the motors near its setpoint
/// as the gain it was flown at did on the squared curve: the motor command's change for a small
/// error matches within 1% (#759). The squared curve's setpoint is the flown one's fourth root,
/// the motor command they share.
#[test]
fn tailsitter_thrust_gains_move_the_motors_as_on_the_squared_curve() {
    use lapwing::guidance::plane::PlaneGuidanceConfig;
    use lapwing::guidance::vtol::TransitionConfig;
    let core_back_sink_gain = TransitionConfig::default().back_sink_gain;
    let explora = explora();
    let tailsitter = tailsitter();
    // (what, gain, its curve's exponent, the squared curve's gain, the setpoint it works near)
    let rows = [
        (
            "eXplora climb thrust per rad",
            explora.guidance.plane.climb_thrust_per_rad,
            explora.stabilizer.plane.thrust_curve_exponent,
            PlaneGuidanceConfig::default().climb_thrust_per_rad,
            explora.guidance.plane.cruise_thrust,
        ),
        (
            "eXplora back sink gain",
            explora.guidance.transition.back_sink_gain,
            explora.stabilizer.hover.thrust_curve_exponent,
            core_back_sink_gain,
            explora.guidance.transition.back_thrust,
        ),
        (
            "tailsitter climb thrust per rad",
            tailsitter.guidance.plane.climb_thrust_per_rad,
            tailsitter.stabilizer.plane.thrust_curve_exponent,
            plane().guidance.climb_thrust_per_rad,
            tailsitter.guidance.plane.cruise_thrust,
        ),
        (
            "tailsitter back sink gain",
            tailsitter.guidance.transition.back_sink_gain,
            tailsitter.stabilizer.hover.thrust_curve_exponent,
            core_back_sink_gain,
            tailsitter.guidance.transition.back_thrust,
        ),
    ];
    for (what, gain, exponent, squared_gain, setpoint) in rows {
        check!(exponent == 0.5, "{what}: exponent {exponent}");
        let squared_setpoint = libm::sqrtf(libm::sqrtf(setpoint));
        // An error small enough that both curves are straight across the thrust it asks for.
        let error = 1e-3 / squared_gain;
        let motor_step = (setpoint + gain * error).powf(exponent) - setpoint.powf(exponent);
        let flown_step =
            (squared_setpoint + squared_gain * error).powi(2) - squared_setpoint.powi(2);
        check!(
            (motor_step / flown_step - 1.0).abs() < 0.01,
            "{what}: motor step {motor_step}, flown {flown_step}"
        );
    }
}

/// A land gives up at least 0.85 g of lift: its target sits `altitude_leash_m` below and sinks at
/// the land speed, so a level vehicle's altitude loop asks for P × leash + D × land speed less than
/// hover, and no more while it hangs. Whatever carries more than that share of the weight, a wing or
/// rotors in a wind, holds the land up. X-Plane's Alia hung on 0.27 g at 0.30 g; 0.85 keeps the
/// Alia's 0.89 g within 5% (#1083).
#[test]
fn quadplane_lands_push_past_the_lift_of_a_wind() {
    const LEAST_MPS2: f32 = 0.85 * GRAVITY;
    for (name, hover) in [
        ("quadplane", quadplane().guidance.hover),
        ("alia250", alia250().guidance.hover),
    ] {
        let gives_up_mps2 = hover.altitude.gains.p * hover.altitude_leash_m
            + hover.altitude.gains.d * hover.land_speed_mps;
        check!(gives_up_mps2 >= LEAST_MPS2, "{name}: {gives_up_mps2}");
    }
}
