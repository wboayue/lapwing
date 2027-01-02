use approx::assert_relative_eq;
use assert2::check;
use lapwing::GRAVITY;

use super::*;
use crate::ThrustFalloff;
use crate::airframes;

/// The first two motors at `motors` and the first two servos (the elevons) at `elevons`.
fn command(motors: [f32; 2], elevons: [f32; 2]) -> ActuatorCommand {
    let mut command = ActuatorCommand::default();
    command.motors[..2].copy_from_slice(&motors);
    command.servos[..2].copy_from_slice(&elevons);
    command
}

fn plane() -> FixedWing {
    let airframe = airframes::plane();
    FixedWing::new(
        airframe.model,
        &airframe.mixer,
        Rotors::airplane(),
        UnitQuaternion::identity(),
    )
}

fn tailsitter() -> FixedWing {
    let airframe = airframes::tailsitter();
    FixedWing::new(
        airframe.model.wing,
        &airframe.mixer,
        Rotors::tailsitter(&airframe.model),
        UnitQuaternion::identity(),
    )
}

/// The loads on the airframe: prop thrust along the nose plus the aerodynamics, rotated to
/// the world, and the lift that would carry the weight on the ground.
#[test]
fn loads_combine_prop_and_aero() {
    let mut dynamics = plane();
    dynamics.begin(1.0);
    let body = Body {
        velocity_ned_mps: Vec3::new(15.0, 0.0, 0.0),
        ..Body::default()
    };
    let mut full = ActuatorCommand::default();
    full.motors[0] = 1.0;
    let loads = dynamics.loads(&full, &body, Vec3::zeros());
    let full_alpha = lag::factor(1.0, dynamics.model.motor_time_constant_s);
    let thrust_n = dynamics.model.max_thrust_n * full_alpha * full_alpha;
    let aero = dynamics.aero;
    assert_relative_eq!(
        loads.force_ned_n,
        aero.force_n + Vec3::new(thrust_n, 0.0, 0.0)
    );
    check!(loads.torque_nm == aero.torque_nm);
    check!(loads.damping_nm == Vec3::zeros());
    // At 15 m/s head-on, the wing's lift is short of the weight (it flies at α ≈ −2° only
    // because c_lift_0 is large): lift_n reads it.
    assert_relative_eq!(dynamics.lift_n(&body), -aero.force_n.z, max_relative = 1e-5);
    check!(dynamics.lift_n(&body) > 0.5 * dynamics.model.mass_kg * GRAVITY);
}

/// Thrust falls off with forward airspeed as `full_thrust_n` gives it, and a thrust line below
/// the center of gravity pitches the nose up by thrust times its offset.
#[test]
fn thrust_falls_off_with_airspeed_and_pitches_from_its_line() {
    // (falloff N per m/s, thrust line below the CG m)
    for (falloff, below_m) in [(0.0, 0.0), (0.5, 0.0), (0.5, 0.1), (0.0, -0.1)] {
        let airframe = airframes::plane();
        let model = FixedWingModel {
            thrust_falloff: ThrustFalloff::Linear { n_per_mps: falloff },
            thrust_line_below_cg_m: below_m,
            ..airframe.model
        };
        let mut dynamics = FixedWing::new(
            model,
            &airframe.mixer,
            Rotors::airplane(),
            UnitQuaternion::identity(),
        );
        dynamics.begin(1.0);
        let body = Body {
            velocity_ned_mps: Vec3::new(15.0, 0.0, 0.0),
            ..Body::default()
        };
        let mut full = ActuatorCommand::default();
        full.motors[0] = 1.0;
        let loads = dynamics.loads(&full, &body, Vec3::zeros());
        let full_alpha = lag::factor(1.0, model.motor_time_constant_s);
        let thrust_n = model.full_thrust_n(15.0) * full_alpha * full_alpha;
        let aero = dynamics.aero;
        let label = format!("falloff {falloff}, line {below_m}");
        assert_relative_eq!(
            loads.force_ned_n,
            aero.force_n + Vec3::new(thrust_n, 0.0, 0.0)
        );
        assert_relative_eq!(
            loads.torque_nm,
            aero.torque_nm + Vec3::new(0.0, thrust_n * below_m, 0.0)
        );
        check!(
            (thrust_n < model.max_thrust_n * full_alpha * full_alpha) == (falloff > 0.0),
            "{label}"
        );
    }
}

/// The thrust at full command never goes negative, however fast the air.
#[test]
fn full_thrust_stops_at_zero() {
    let model = FixedWingModel {
        thrust_falloff: ThrustFalloff::Linear { n_per_mps: 1.0 },
        ..airframes::plane().model
    };
    check!(model.full_thrust_n(-5.0) == model.max_thrust_n);
    check!(model.full_thrust_n(1.0e6) == 0.0);
}

/// A motor delay holds the thrust at its last command for the delay, then the motor lags
/// toward the new one; the surfaces start moving at once: (delay s, steps of 1 ms the thrust
/// stays at zero).
#[test]
fn a_motor_delay_holds_the_thrust_and_spares_the_surfaces() {
    for (delay_s, held_steps) in [(0.0, 0), (0.0105, 11)] {
        let airframe = airframes::tailsitter();
        let model = FixedWingModel {
            motor_delay_s: delay_s,
            ..airframe.model.wing
        };
        let mut dynamics = FixedWing::new(
            model,
            &airframe.mixer,
            Rotors::tailsitter(&airframe.model),
            UnitQuaternion::identity(),
        );
        dynamics.begin(0.001);
        let full = command([1.0, 1.0], [1.0, 1.0]);
        for step in 0..=held_steps {
            let loads = dynamics.loads(&full, &Body::default(), Vec3::zeros());
            let thrust_n = loads.force_ned_n.x - dynamics.aero.force_n.x;
            let deflection_rad = dynamics.surfaces.deflection_rad(&model.max_deflection_rad);
            let row = format!("delay {delay_s} s, step {step}");
            check!(
                (thrust_n > 0.0) == (step == held_steps),
                "{row}: {thrust_n} N"
            );
            check!(deflection_rad.norm() > 0.0, "{row}");
        }
    }
}

/// The tailsitter's torque moving at `velocity_mps` (body axes) through still air, after one
/// step far longer than the lags, so every motor and servo runs at its command.
fn torque_nm(command: &ActuatorCommand, velocity_mps: Vec3) -> Vec3 {
    let mut dynamics = tailsitter();
    dynamics.begin(100.0);
    let body = Body {
        velocity_ned_mps: velocity_mps,
        ..Body::default()
    };
    dynamics.loads(command, &body, Vec3::zeros()).torque_nm
}

/// [`torque_nm`] at rest: only the motors and the surfaces in their wash act.
fn still_air_torque_nm(command: &ActuatorCommand) -> Vec3 {
    torque_nm(command, Vec3::zeros())
}

/// In still air, `tailsitter_2p`'s moments come back as the mixer means them: differential
/// thrust yaws, and the elevons in the wash pitch together and roll apart.
#[test]
fn still_air_moments_follow_the_tailsitter_mixer() {
    // (case, motors, elevons, axis that turns, its sign)
    let cases = [
        ("left motor yaws right", [0.8, 0.6], [0.0, 0.0], 2, 1.0),
        ("right motor yaws left", [0.6, 0.8], [0.0, 0.0], 2, -1.0),
        ("elevons up pitch up", [0.7, 0.7], [0.5, 0.5], 1, 1.0),
        (
            "right elevon up rolls right",
            [0.7, 0.7],
            [-0.5, 0.5],
            0,
            1.0,
        ),
    ];
    for (case, motors, elevons, axis, sign) in cases {
        let torque_nm = still_air_torque_nm(&command(motors, elevons));
        check!(torque_nm[axis] * sign > 0.0, "{case}: {torque_nm:?}");
        for other in (0..3).filter(|other| *other != axis) {
            check!(torque_nm[other].abs() < 1e-4, "{case}: {torque_nm:?}");
        }
    }
}

/// Differential thrust yaws through the motor arm: `arm · (left − right)`.
#[test]
fn differential_thrust_yaws_through_the_arm() {
    let airframe = airframes::tailsitter();
    let (arm_m, max_thrust_n) = (airframe.model.motor_arm_m, airframe.model.wing.max_thrust_n);
    let torque_nm = still_air_torque_nm(&command([0.8, 0.6], [0.0, 0.0]));
    let expected_nm = arm_m * max_thrust_n * (0.8 * 0.8 - 0.6 * 0.6);
    assert_relative_eq!(torque_nm.z, expected_nm, max_relative = 1e-4);
}

/// Each motor loses its own share of thrust with airspeed: at 10 m/s forward the slower motor,
/// nearer its pitch speed, loses more, so differential thrust yaws harder than one factor on the
/// total would give.
#[test]
fn each_motor_loses_its_own_share_of_thrust() {
    let airframe = airframes::tailsitter();
    let model = FixedWingModel {
        thrust_falloff: ThrustFalloff::PitchSpeed { full_mps: 30.0 },
        ..airframe.model.wing
    };
    let mut dynamics = FixedWing::new(
        model,
        &airframe.mixer,
        Rotors::tailsitter(&airframe.model),
        UnitQuaternion::identity(),
    );
    dynamics.begin(100.0);
    let body = Body {
        velocity_ned_mps: Vec3::new(10.0, 0.0, 0.0),
        ..Body::default()
    };
    let loads = dynamics.loads(&command([0.9, 0.5], [0.0, 0.0]), &body, Vec3::zeros());
    let thrust_n = |running: f32| {
        let share = running * running;
        model.max_thrust_n * share * model.falloff_share(share, 10.0)
    };
    let expected_nm = airframe.model.motor_arm_m * (thrust_n(0.9) - thrust_n(0.5));
    assert_relative_eq!(
        loads.torque_nm.z - dynamics.aero.torque_nm.z,
        expected_nm,
        max_relative = 1e-4
    );
    let total_n = thrust_n(0.9) + thrust_n(0.5);
    assert_relative_eq!(
        loads.force_ned_n.x - dynamics.aero.force_n.x,
        total_n,
        max_relative = 1e-4
    );
}

/// The wash gives the elevons authority in still air, growing with thrust; without thrust, or
/// on the airplane (no wash), they have none.
#[test]
fn wash_scales_elevon_authority_with_thrust() {
    let pitch_nm = |throttle: f32| still_air_torque_nm(&command([throttle; 2], [0.5, 0.5])).y;
    check!(pitch_nm(0.0) == 0.0);
    // Thrust goes as the command squared, and so does the wash's pressure.
    assert_relative_eq!(pitch_nm(0.8), 4.0 * pitch_nm(0.4), max_relative = 1e-4);

    let mut airplane = plane();
    airplane.begin(100.0);
    let mut elevator = ActuatorCommand::default();
    elevator.motors[0] = 0.8;
    elevator.servos[1] = 0.5;
    let still = airplane.loads(&elevator, &Body::default(), Vec3::zeros());
    check!(still.torque_nm == Vec3::zeros());
}

/// Sinking tail first into the wash takes the elevons' authority: less pitch per deflection
/// the faster it sinks, none sinking as fast as the static jet (#123).
#[test]
fn sinking_into_the_wash_takes_elevon_authority() {
    // The elevons' pitch moment alone: deflected less centered, at the same motion.
    let elevon_pitch_nm = |sink_mps: f32| {
        let velocity_mps = Vec3::new(-sink_mps, 0.0, 0.0);
        torque_nm(&command([0.7; 2], [0.5, 0.5]), velocity_mps).y
            - torque_nm(&command([0.7; 2], [0.0, 0.0]), velocity_mps).y
    };
    let hover_nm = elevon_pitch_nm(0.0);
    check!(hover_nm > 0.0);
    check!(elevon_pitch_nm(2.0) < hover_nm);
    check!(elevon_pitch_nm(5.0) < elevon_pitch_nm(2.0));

    // The static jet at 0.7 on both motors.
    let airframe = airframes::tailsitter();
    let thrust_n = 2.0 * airframe.model.wing.max_thrust_n * 0.49;
    let disc_pa = thrust_n / airframe.model.prop_wash.disc_area_m2;
    let jet_mps = libm::sqrtf(2.0 * disc_pa / aero::AIR_DENSITY_KGPM3);
    check!(elevon_pitch_nm(jet_mps).abs() < 1e-3 * hover_nm);
}

/// A tailsitter with belly forces: in still air a nose-up pitch pushes it out the belly at the
/// force arm times the pitch acceleration, and moving along the belly drags it linearly, both
/// as far as the wash holds the surfaces' pressure; the airplane has neither.
#[test]
fn belly_forces_push_with_the_pitch_and_drag_along_the_belly() {
    let airframe = airframes::tailsitter();
    let belly = BellyForces {
        pitch_force_arm_m: 0.4,
        drag_per_s: 4.0,
        drag_arm_m: 0.0,
    };
    let model = TailsitterModel {
        belly,
        ..airframe.model
    };
    let mass_kg = model.wing.mass_kg;
    let pitch_inertia_kgm2 = model.wing.inertia_kgm2.y;
    // Body force beyond thrust and aerodynamics, after one step far longer than the lags.
    let belly_n = |rotors: Rotors, elevons: [f32; 2], velocity_mps: Vec3| {
        let mut dynamics = FixedWing::new(
            model.wing,
            &airframe.mixer,
            rotors,
            UnitQuaternion::identity(),
        );
        dynamics.begin(100.0);
        let body = Body {
            velocity_ned_mps: velocity_mps,
            ..Body::default()
        };
        let loads = dynamics.loads(&command([0.7; 2], elevons), &body, Vec3::zeros());
        (
            loads.force_ned_n.z - dynamics.aero.force_n.z,
            loads.torque_nm.y,
            dynamics.aero.wash_share,
        )
    };

    // Still, the wash is all the pressure over the surfaces: the whole push.
    let (push_n, pitch_nm, still_share) =
        belly_n(Rotors::tailsitter(&model), [0.5, 0.5], Vec3::zeros());
    check!(pitch_nm > 0.0);
    check!(still_share == 1.0);
    assert_relative_eq!(
        push_n,
        mass_kg * 0.4 * pitch_nm / pitch_inertia_kgm2,
        max_relative = 1e-5
    );

    // Drifting, the free stream takes a little of the surfaces' pressure, and as much of the
    // drag and of the push from whatever pitches the body with the elevons centered.
    let velocity_mps = Vec3::new(0.0, 0.0, 0.5);
    let (drift_n, drift_pitch_nm, drift_share) =
        belly_n(Rotors::tailsitter(&model), [0.0, 0.0], velocity_mps);
    check!(drift_share > 0.99 && drift_share < 1.0);
    assert_relative_eq!(
        drift_n,
        mass_kg * drift_share * (0.4 * drift_pitch_nm / pitch_inertia_kgm2 - 4.0 * 0.5),
        max_relative = 1e-5
    );

    // Cruising, the free stream takes more of it, and as much of the push and drag.
    let cruise_mps = Vec3::new(15.0, 0.0, 1.0);
    let (cruise_n, cruise_pitch_nm, cruise_share) =
        belly_n(Rotors::tailsitter(&model), [0.5, 0.5], cruise_mps);
    check!(cruise_share < drift_share);
    let attitude = UnitQuaternion::identity();
    let belly_air_mps = attitude.inverse_transform_vector(&cruise_mps).z;
    assert_relative_eq!(
        cruise_n,
        mass_kg * cruise_share * (0.4 * cruise_pitch_nm / pitch_inertia_kgm2 - 4.0 * belly_air_mps),
        max_relative = 1e-4
    );

    // No wash, no belly force.
    let (none_n, _, none_share) = belly_n(Rotors::airplane(), [0.5, 0.5], velocity_mps);
    check!(none_share == 0.0);
    check!(none_n == 0.0);
}

/// The belly push follows every pitch moment on the body, not the wing's alone: a thrust line
/// below the center of mass pitches a still hover with centered elevons, and pushes it as hard.
#[test]
fn belly_push_follows_the_thrust_lines_pitch_too() {
    let airframe = airframes::tailsitter();
    let mut model = TailsitterModel {
        belly: BellyForces {
            pitch_force_arm_m: 0.4,
            drag_per_s: 0.0,
            drag_arm_m: 0.0,
        },
        ..airframe.model
    };
    model.wing.thrust_line_below_cg_m = 0.05;
    let mut dynamics = FixedWing::new(
        model.wing,
        &airframe.mixer,
        Rotors::tailsitter(&model),
        UnitQuaternion::identity(),
    );
    dynamics.begin(100.0);
    let loads = dynamics.loads(
        &command([0.7; 2], [0.0, 0.0]),
        &Body::default(),
        Vec3::zeros(),
    );
    let push_n = loads.force_ned_n.z - dynamics.aero.force_n.z;
    let thrust_line_nm = loads.torque_nm.y - dynamics.aero.torque_nm.y;
    // The thrust line's moment dwarfs the wing's own with the elevons centered.
    check!(thrust_line_nm.abs() > 10.0 * dynamics.aero.torque_nm.y.abs());
    assert_relative_eq!(
        push_n,
        model.wing.mass_kg * 0.4 * loads.torque_nm.y / model.wing.inertia_kgm2.y,
        max_relative = 1e-5
    );
}

/// The belly drag acts behind the center of mass: moving out the belly, or pitching nose up,
/// drags the tail back and pitches the nose down by the drag times its arm; sinking tail
/// first thins the wash and the drag with it.
#[test]
fn belly_drag_pitches_from_behind_the_center_of_mass_and_thins_in_a_sink() {
    let airframe = airframes::tailsitter();
    let dragged = TailsitterModel {
        belly: BellyForces {
            pitch_force_arm_m: 0.0,
            drag_per_s: 4.0,
            drag_arm_m: 0.25,
        },
        ..airframe.model
    };
    let mass_kg = dragged.wing.mass_kg;
    // (belly force N, pitch moment N·m, wash share) after one step far longer than the lags.
    let loads = |model: &TailsitterModel, velocity_mps: Vec3, pitch_rate_radps: f32| {
        let mut dynamics = FixedWing::new(
            model.wing,
            &airframe.mixer,
            Rotors::tailsitter(model),
            UnitQuaternion::identity(),
        );
        dynamics.begin(100.0);
        let body = Body {
            velocity_ned_mps: velocity_mps,
            angular_velocity_radps: Vec3::new(0.0, pitch_rate_radps, 0.0),
            ..Body::default()
        };
        let loads = dynamics.loads(&command([0.7; 2], [0.0, 0.0]), &body, Vec3::zeros());
        (
            loads.force_ned_n.z - dynamics.aero.force_n.z,
            loads.torque_nm.y,
            dynamics.aero.wash_share,
        )
    };
    // The drag's force and moment: the dragged body's less the undragged one's.
    let drag = |velocity_mps: Vec3, pitch_rate_radps: f32| {
        let (force_n, pitch_nm, share) = loads(&dragged, velocity_mps, pitch_rate_radps);
        let (_, plain_nm, _) = loads(&airframe.model, velocity_mps, pitch_rate_radps);
        (force_n, pitch_nm - plain_nm, share)
    };

    // 0.5 m/s out the belly: back against it, nose down, as the wash holds the surfaces.
    let (belly_n, belly_nm, belly_share) = drag(Vec3::new(0.0, 0.0, 0.5), 0.0);
    assert_relative_eq!(
        belly_n,
        -mass_kg * 4.0 * belly_share * 0.5,
        max_relative = 1e-4
    );
    assert_relative_eq!(belly_nm, 0.25 * belly_n, max_relative = 1e-4);
    check!(belly_nm < 0.0);

    // 2 rad/s nose up swings the drag's point out the belly at 0.5 m/s: the same, still.
    let (rate_n, rate_nm, rate_share) = drag(Vec3::zeros(), 2.0);
    check!(rate_share == 1.0);
    assert_relative_eq!(rate_n, -mass_kg * 4.0 * 0.5, max_relative = 1e-4);
    assert_relative_eq!(rate_nm, 0.25 * rate_n, max_relative = 1e-4);

    // Sinking 2 m/s tail first as well: the sink thins the wash, and more of the drag than
    // the wash's share of the surfaces' pressure.
    let (sink_n, sink_nm, sink_share) = drag(Vec3::new(-2.0, 0.0, 0.5), 0.0);
    check!(sink_n < 0.0);
    check!(sink_n / belly_n < sink_share / belly_share);
    assert_relative_eq!(sink_nm, 0.25 * sink_n, max_relative = 1e-4);
}

/// Edgewise air adds what X-Plane's Alia gained in a hover at the measured rotor thrust, within
/// 0.04 of its weight (#1083), and at the still rotor's power.
#[test]
fn a_rotor_lifts_more_in_edgewise_air() {
    const WEIGHT_N: f32 = 2_857.0 * GRAVITY;
    const DISC_M2: f32 = 11.4;
    const WITHIN: f32 = 0.045;
    // (edgewise air, m/s; the rotors' still-air thrust and what else carried, shares of the weight)
    for (edgewise_mps, still_share, measured_share) in [
        (10.1, 0.944, 0.037),
        (14.8, 0.812, 0.169),
        (17.9, 0.784, 0.197),
        (20.1, 0.765, 0.216),
        (25.4, 0.717, 0.263),
    ] {
        let thrust_n = still_share * WEIGHT_N / 4.0;
        let gain = edgewise_gain(thrust_n, edgewise_mps, DISC_M2);
        let gained_share = still_share * gain;
        check!(
            (gained_share - measured_share).abs() < WITHIN,
            "{edgewise_mps} m/s: {gained_share} vs {measured_share}"
        );
        // Glauert: v² = (√(V⁴ + 4 (T / 2ρA)²) − V²) / 2, at T · v = the still rotor's.
        let loading = |n: f32| f64::from(n / (2.0 * AIR_DENSITY_KGPM3 * DISC_M2));
        let edgewise2 = f64::from(edgewise_mps).powi(2);
        let lifted = loading(thrust_n * (1.0 + gain));
        let down2 = (edgewise2.hypot(2.0 * lifted) - edgewise2) / 2.0;
        assert_relative_eq!(
            lifted * down2.sqrt(),
            loading(thrust_n).powf(1.5),
            max_relative = 1e-4
        );
    }
}

/// The Alia's lift rotors without the effects the tests below add one at a time.
fn plain_rotors() -> LiftRotors {
    LiftRotors {
        disc_area_m2: 0.0,
        slow_lag: None,
        edgewise_pitch: None,
        ..airframes::alia250().model.lift
    }
}

/// The lift rotors' wrench carries what edgewise air adds to their thrust, upward with it.
#[test]
fn lift_rotors_with_a_disc_lift_more_in_edgewise_air() {
    const EDGEWISE_MPS: f32 = 20.0;
    const DISC_M2: f32 = 11.4;
    let airframe = airframes::alia250();
    // The force along body z, + down, of the four rotors at half command on discs this large.
    let down_n = |disc_area_m2: f32, edgewise_mps: f32| {
        let lift = Lift {
            rotors: LiftRotors {
                disc_area_m2,
                ..plain_rotors()
            },
            pusher_slot: 4,
        };
        let mut group = LiftGroup::new(&airframe.mixer, &lift);
        group.alpha = 1.0;
        let commands = [0.5; ActuatorCommand::SLOTS];
        group
            .wrench(&commands, Vec3::new(edgewise_mps, 0.0, 0.0))
            .0
            .z
    };
    let still_n = down_n(0.0, EDGEWISE_MPS);
    check!(still_n < 0.0);
    check!(down_n(DISC_M2, 0.0) == still_n);
    let gain = edgewise_gain(-still_n / 4.0, EDGEWISE_MPS, DISC_M2);
    check!(gain > 0.1);
    assert_relative_eq!(
        down_n(DISC_M2, EDGEWISE_MPS),
        still_n * (1.0 + gain),
        max_relative = 1e-4
    );
}

/// No disc, no thrust, or no edgewise air gains nothing.
#[test]
fn a_rotor_gains_nothing_without_disc_thrust_or_edgewise_air() {
    for (thrust_n, edgewise_mps, disc_m2) in [
        (7_000.0, 20.0, 0.0),
        (0.0, 20.0, 11.4),
        (7_000.0, 0.0, 11.4),
    ] {
        check!(edgewise_gain(thrust_n, edgewise_mps, disc_m2).abs() < 1e-6);
    }
}

/// A rotor spinning down in a wind gains a finite thrust that dies with its own.
#[test]
fn a_rotor_spinning_down_in_a_wind_stops_lifting() {
    for thrust_n in [1.0, 1e-3, 1e-10, 1e-20, 1e-38, f32::from_bits(1)] {
        let gained_n = thrust_n * edgewise_gain(thrust_n, 25.0, 11.4);
        check!((0.0..100.0).contains(&gained_n), "{thrust_n} N: {gained_n}");
        check!(
            thrust_n > 1e-3 || gained_n < 1.0,
            "{thrust_n} N: {gained_n}"
        );
    }
}

/// Lift rotors on `airframe`'s mixer, and a second of steps of 1 ms on `command`, moving at
/// `forward_mps`: the last step's force and torque.
fn lift_after_a_second(rotors: LiftRotors, command: f32, forward_mps: f32) -> (Vec3, Vec3) {
    let airframe = airframes::alia250();
    let lift = Lift {
        rotors,
        pusher_slot: 4,
    };
    let mut group = LiftGroup::new(&airframe.mixer, &lift);
    group.step_s = 0.001;
    group.alpha = lag::factor(group.step_s, rotors.motor_time_constant_s);
    let commands = [command; ActuatorCommand::SLOTS];
    let air_mps = Vec3::new(forward_mps, 0.0, 0.0);
    (0..1000).fold((Vec3::zeros(), Vec3::zeros()), |_, _| {
        group.wrench(&commands, air_mps)
    })
}

/// A rotor that lags longer at a low command spins up behind one that doesn't.
#[test]
fn a_slow_lag_holds_back_rotors_starting_from_rest() {
    let rotors = plain_rotors();
    let slowed = LiftRotors {
        slow_lag: Some(crate::SlowLag {
            below_command: 0.6,
            longest_s: 1.5,
        }),
        ..rotors
    };
    let (quick_n, _) = lift_after_a_second(rotors, 0.5, 0.0);
    let (slow_n, _) = lift_after_a_second(slowed, 0.5, 0.0);
    check!(slow_n.z < 0.0);
    check!(slow_n.z > 0.95 * quick_n.z, "{slow_n} against {quick_n}");
}

/// Flying forward the rotors pitch the nose up, backward down, and in still air neither.
#[test]
fn edgewise_air_pitches_the_lift_rotors() {
    let still = plain_rotors();
    let pitched = LiftRotors {
        edgewise_pitch: Some(crate::EdgewisePitch {
            arm_m: 0.2,
            half_mps: 10.0,
        }),
        ..still
    };
    // (air from ahead in m/s, the arm it makes in m)
    for (forward_mps, arm_m) in [(0.0, 0.0), (10.0, 0.1), (30.0, 0.15), (-10.0, -0.1)] {
        let (force_n, torque_nm) = lift_after_a_second(pitched, 0.5, forward_mps);
        let (_, without_nm) = lift_after_a_second(still, 0.5, forward_mps);
        let gained_nm = torque_nm.y - without_nm.y;
        assert_relative_eq!(
            gained_nm,
            -force_n.z * arm_m,
            epsilon = 1e-3 * force_n.z.abs()
        );
    }
}
