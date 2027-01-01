use super::*;
use assert2::check;
use lapwing::Vec3;
use lapwing::commanders::TouchdownConfig;
use lapwing::controllers::{LateralControllerConfig, NotchConfig, YawControllerConfig};
use lapwing::estimation::wind::WindConfig;
use lapwing::guidance::copter::{AltitudeHoldConfig, DescendConfig, GroundConfig, LandPushConfig};
use lapwing::params::Params;
use lapwing::stabilizers::plane::PlaneLoop;
use lapwing::stabilizers::vtol::TailsitterStabilizer;
use lapwing::tuning::autotune::{PlaneAutotune, PlaneEnvelope, StagePlan};
use lapwing::{Configurable, Mixer};
use lapwing_sitl::cli::parse_param;

#[test]
fn quadcopter_x_maps_its_four_motors_validly() {
    let mapping = quadcopter_x().mapping;

    assert_eq!(mapping.validate(), Ok(()));
    assert!(mapping.motors[..4].iter().all(Option::is_some));
    assert!(mapping.motors[4..].iter().all(Option::is_none));
    assert!(mapping.servos.iter().all(Option::is_none));
}

/// Pins the flight-checked QuadCopterX set (#62), so a retune (or a core default change it
/// inherits) shows up in review.
#[test]
fn quadcopter_x_gains_are_the_flight_checked_set() {
    let airframe = quadcopter_x();
    let gains = |p, i, d| Gains { p, i, d };

    let stabilizer = CopterStabilizerConfig {
        body_rate: BodyRateControllerConfig {
            roll_gains: gains(0.5, 0.2, 0.004),
            pitch_gains: gains(0.5, 0.2, 0.004),
            yaw_gains: gains(1.1532, 0.3460, 0.0),
            max_integral: 0.5,
            yaw_max_integral: 0.5,
            yaw_trim: 0.43,
        },
        attitude: AttitudeControllerConfig {
            roll_gains: gains(3.0, 0.0, 0.1),
            pitch_gains: gains(3.0, 0.0, 0.1),
            max_integral: 100.0,
            max_angles_rad: Vec2::new(PI / 4.0, PI / 4.0),
            max_rate_radps: Vec2::new(3.0, 3.0),
            righting_rate_radps: 220.0_f32.to_radians(),
            righting_error_rad: 60.0_f32.to_radians(),
        },
        yaw: YawControllerConfig {
            gains: gains(2.5, 0.0, 0.06),
            max_integral: 100.0,
            max_rate_radps: 2.0,
        },
        full_scale_rates_radps: Vec3::new(3.0, 3.0, 3.0),
        thrust_curve_exponent: 0.5,
        gyro_cutoff_hz: 40.0,
        gyro_notch: NotchConfig::default(),
    };
    assert_eq!(airframe.stabilizer, stabilizer, "stabilizer");

    let guidance = CopterGuidanceConfig {
        altitude: AltitudeControllerConfig {
            gains: gains(6.0, 0.8, 8.0),
            max_integral: 5.0,
            hover_thrust: 0.453,
            integration_band_m: 1.0,
        },
        lateral: LateralControllerConfig {
            position_p: 0.5,
            velocity: gains(1.26, 0.4, 0.0),
            max_integral: 12.5,
            max_accel_mps2: 0.0,
            brake_mps2: 0.0,
            max_jerk_mps3: 5.0,
            max_brake_jerk_mps3: 40.0,
            brake_min_speed_mps: 0.5,
            braking_share: 0.7,
        },
        navigation_period_s: 0.02,
        tilt_ramp_share: 1.0,
        max_tilt_rad: 27.0_f32.to_radians(),
        max_stick_angles_rad: Vec2::new(PI / 4.0, PI / 4.0),
        stick_yaw_rate_radps: 1.0,
        idle_throttle: 0.05,
        max_descent_mps: 3.0,
        max_climb_mps: 3.0,
        descent_accel_mps2: 1.0,
        climb_decel_mps2: 2.5,
        altitude_leash_m: 1.0,
        altitude_hold: AltitudeHoldConfig {
            deadzone: 0.2,
            max_climb_mps: 2.5,
            max_sink_mps: 1.5,
            accel_mps2: 2.5,
            lock_speed_mps: 0.6,
        },
        ground: GroundConfig {
            touchdown: TouchdownConfig {
                stopped_mps: 0.1,
                hold_s: 1.0,
            },
            grounded_target_share: 0.25,
            waypoint_clearance_m: 0.5,
            max_ground_raise_m: 2.0,
            max_horizontal_mps: 1.5,
            airborne_sink_mps: 0.5,
            airborne_sink_s: 0.1,
        },
        // The core defaults, flown on the QuadCopterX in RealFlight (#736).
        descend: DescendConfig {
            speed_mps: 1.0,
            max_accel_mps2: 2.0,
            max_tilt_boost: 1.155,
        },
        land_speed_mps: 0.7,
        waypoint_yaw_radps: 60.0_f32.to_radians(),
        waypoint_yaw_accel_radps2: 40.0_f32.to_radians(),
        heading_rate_radps: 60.0_f32.to_radians(),
        waypoint_yaw_min_leg_m: 3.0,
        heading_yield_rad: 30.0_f32.to_radians(),
        heading_yield_rate_radps: 0.1,
        heading_yield_s: 1.0,
        wind_heading_min_mps: 0.0,
        wind_heading_from_wind_rad: 80.0_f32.to_radians(),
        wind_heading_max_sd_rad: 15.0_f32.to_radians(),
        wind_heading_deadband_rad: 10.0_f32.to_radians(),
        airborne_height_m: 1.0,
        feedforward_hold_band_mps: 0.3,
        thrust: ThrustLimits {
            min_thrust: 0.0,
            sink_limit_mps: 0.0,
            sink_gain: 0.0,
            max_boost_thrust: 1.0,
        },
        wind: WindConfig::default(),
        land_push: LandPushConfig {
            push_share: 0.3,
            push_s: 0.3,
            still_s: 0.5,
            max_response: 0.2,
            low_thrust_share: 0.6,
            still_climb_mps: 1.0,
            still_accel_mps2: 1.0,
            accel_filter_s: 0.16,
        },
    };
    assert_eq!(airframe.guidance, guidance, "guidance");
}

/// Mean motor command that holds the QuadCopterX's settled hover in RealFlight.
const QUADCOPTER_X_HOVER_MOTOR: f32 = 0.606;

/// `hover_thrust`, through the square-root thrust curve that linearizes the QuadCopterX's
/// quadratic props (#360) and the mixer, lands every motor on the measured hover command.
#[test]
fn quadcopter_x_hover_thrust_reaches_the_measured_hover_motor() {
    let airframe = quadcopter_x();
    let curved = airframe
        .guidance
        .altitude
        .hover_thrust
        .powf(airframe.stabilizer.thrust_curve_exponent);
    let mut mixer = airframe.mixer;
    let output = mixer.mix(&lapwing::ControlOutput::new(curved, Vec3::zeros()));
    for motor in &output.motors[..4] {
        assert!(
            (motor - QUADCOPTER_X_HOVER_MOTOR).abs() < 0.001,
            "motors {:?}",
            output.motors
        );
    }
}

/// Steady yaw moment (normalized, nose right) QuadCopterX needs to hover in RealFlight,
/// measured (#192): a mean motor yaw split of about 0.10 over the core `TableMixer::quad_x`'s
/// yaw scaling of 0.25. Re-measure if that scaling changes.
const MEASURED_HOVER_YAW_MOMENT: f32 = 0.40;

/// The flown rate gains hold zero yaw rate against the model's hover yaw imbalance with 25%
/// margin; with less integral authority, acro drifts in yaw.
#[test]
fn quadcopter_x_holds_zero_yaw_rate_against_the_hover_imbalance() {
    let body_rate = quadcopter_x().stabilizer.body_rate;
    for disturbance in [MEASURED_HOVER_YAW_MOMENT, 1.25 * MEASURED_HOVER_YAW_MOMENT] {
        let rate = lapwing::testing::settled_yaw_rate(&body_rate, disturbance);
        assert!(
            rate.abs() < 1e-3,
            "settled at {rate} rad/s against {disturbance}"
        );
    }
}

/// A HIL board (`hil` firmware) builds core's default guidance and stabilizer and the
/// `quad_x` mixer: the params `hil-realflight` sends it, set in its order, fly the QuadCopterX
/// the host simulates, with no config field left behind a missing param.
#[test]
fn quadcopter_x_reaches_a_default_board_through_its_params() {
    use lapwing::Configurable;
    use lapwing::guidance::copter::CopterGuidance;
    use lapwing::params::Params;
    use lapwing::stabilizers::copter::CopterStabilizer;

    let airframe = quadcopter_x();
    let mut guidance = CopterGuidance::new(CopterGuidanceConfig::default());
    let mut stabilizer = CopterStabilizer::new(CopterStabilizerConfig::default());

    let changes = lapwing_sitl::hil::copter_params(airframe.guidance, airframe.stabilizer);
    check!(!changes.is_empty());
    for change in &changes {
        let set = if guidance.param_index(&change.name).is_some() {
            guidance.set_param(&change.name, change.value)
        } else {
            stabilizer.set_param(&change.name, change.value)
        };
        check!(set == Ok(()), "{}", change.name);
    }

    check!(*guidance.config() == airframe.guidance);
    check!(*stabilizer.config() == airframe.stabilizer);
    check!(airframe.mixer == TableMixer::quad_x());
}

#[test]
fn explora_vtol_maps_two_motors_and_two_elevons_validly() {
    let mapping = explora_vtol().mapping;

    assert_eq!(mapping.validate(), Ok(()));
    assert_eq!(mapping.motors[..2], [Some(5), Some(4)]);
    assert!(mapping.motors[2..].iter().all(Option::is_none));
    assert_eq!(mapping.servos[..2], [Some(0), Some(1)]);
    assert!(mapping.servos[2..].iter().all(Option::is_none));
}

/// RealFlight-level on its tail is nose-up hover: 90° pitch in the vehicle frame.
#[test]
fn explora_vtol_reads_nose_up_at_realflight_level() {
    let (roll, pitch, _) = lapwing::euler_angles(&explora_vtol().body_rotation);
    assert!(roll.abs() < 1e-3);
    assert!((pitch - PI / 2.0).abs() < 1e-3, "pitch {pitch}");
}

/// The thrust the RealFlight eXplora's altitude loop needs before its tilt boost, by hover, on
/// #399's back-ramp runs, flown on the squared thrust curve (`docs/findings/explora-thrust.md`).
const MEASURED_HOVER_THRUSTS: [(&str, f32); 4] = [
    ("sinking 0.7 m/s near still", 0.940),
    ("level span leg at 3 m/s", 0.906),
    ("descending at 3 m/s", 0.892),
    ("belly first at the tilt cap", 0.786),
];

/// `hover_thrust` leaves every measured hover within the altitude integral's reach: the I
/// term's most acceleration (I gain × `max_integral`) covers what each needs beyond the
/// feedforward, `g · (needed / hover_thrust − 1)`.
#[test]
fn explora_vtol_hover_thrust_trims_every_measured_hover_within_the_integral() {
    let altitude = explora_vtol().guidance.hover.altitude;
    let reach_mps2 = altitude.gains.i * altitude.max_integral;
    for (hover, needed_squared) in MEASURED_HOVER_THRUSTS {
        let needed = on_square_root_curve(needed_squared);
        let trim_mps2 = lapwing::GRAVITY * (needed / altitude.hover_thrust - 1.0);
        assert!(
            trim_mps2.abs() <= reach_mps2,
            "{hover}: trims {trim_mps2} m/s², reach {reach_mps2}"
        );
    }
}

/// Each airframe's thrust floor sits below its hover thrust, so waypoint flight can descend
/// and a land can touch down.
#[test]
fn thrust_floor_stays_below_hover() {
    for (name, guidance) in [
        ("quadcopter_x", quadcopter_x().guidance),
        ("quail_x4", quail_x4().guidance),
        ("explora_vtol", explora_vtol().guidance.hover),
        ("titan_cobra", titan_cobra().guidance.hover),
    ] {
        assert!(
            guidance.thrust.min_thrust < guidance.altitude.hover_thrust,
            "{name}: {guidance:?}"
        );
    }
}

/// The eXplora's tailsitter configs validate, and fit together: both sides share a thrust
/// curve so a handoff keeps the motor commands continuous, and the forward ramp can reach its
/// completion.
#[test]
fn explora_vtol_transition_fits_both_sides() {
    let airframe = explora_vtol();
    let (guidance, stabilizer) = (airframe.guidance, airframe.stabilizer);
    assert_eq!(guidance.validate(), Ok(()));
    assert_eq!(stabilizer.validate(), Ok(()));
    let transition = guidance.transition;
    assert_eq!(
        stabilizer.plane.thrust_curve_exponent,
        stabilizer.hover.thrust_curve_exponent
    );
    assert!(transition.forward_max_tilt_rad >= transition.forward_done_rad);
}

/// The plane side is the sim eXplora's (lapwing-sim `airframes::explora`): its rate
/// gains and time constants (RealFlight's plane autotune, #535), trim, airspeeds, limits, and
/// cruise.
#[test]
fn explora_vtol_flies_the_sim_exploras_plane_side() {
    let sim = lapwing_sim::airframes::explora();
    let realflight = explora_vtol();

    assert_eq!(realflight.stabilizer.plane, sim.stabilizer.plane);
    assert_eq!(realflight.guidance.plane, sim.guidance.plane);
}

/// The eXplora's 18 m/s plane autotune starts by the command its script's header gives: with the
/// header's params set, the plan and its envelope are valid, trimmed at 18 m/s (#648). The
/// airframe's own maximum airspeed leaves no room over that trim.
#[test]
fn explora_vtol_tunes_at_18_mps_by_its_scripts_command() {
    let script = include_str!("../../../../flights/explora_plane_tune_18.csv");
    // The header as one line: a param may start on the line after its `--param`.
    let header = script
        .lines()
        .map_while(|line| line.strip_prefix('#'))
        .collect::<String>();
    let mut stabilizer = TailsitterStabilizer::new(explora_vtol().stabilizer);
    for arg in header.split("--param ").skip(1) {
        let arg = arg.split([' ', ')']).next().expect("a param");
        let (name, value) = parse_param(arg).expect("NAME=VALUE");
        assert_eq!(stabilizer.set_param(&name, value), Ok(()), "{arg}");
    }

    let plane = stabilizer.config().plane;
    assert_eq!(plane.trim_airspeed_mps, 18.0);
    let plan = [PlaneLoop::Roll, PlaneLoop::Pitch].map(|l| StagePlan::plane_design(l, &plane));
    let started = PlaneAutotune::new(&plan, PlaneEnvelope::for_plane(&plane));
    assert!(started.is_ok(), "{:?}", started.err());
}

/// The sim eXplora hovers on the gains RealFlight's autotunes gave the eXplora (#539, #1053),
/// so its sim tests fly the hover RealFlight flies.
#[test]
fn explora_vtol_hovers_on_the_sim_exploras_gains() {
    let sim = lapwing_sim::airframes::explora().stabilizer.hover;
    let realflight = explora_vtol().stabilizer.hover;

    assert_eq!(realflight, sim);
}

/// The Cobra's mapping drives each of its eight channels once: lift rotors, pusher, ailerons,
/// and the two A-tail panels (#433), none reversed, the tail panels trimmed +0.2.
#[test]
fn titan_cobra_maps_each_channel_once() {
    let mapping = titan_cobra().mapping;

    assert_eq!(mapping.validate(), Ok(()));
    assert_eq!(
        mapping.motors,
        [
            Some(6),
            Some(4),
            Some(5),
            Some(7),
            Some(2),
            None,
            None,
            None
        ]
    );
    assert_eq!(mapping.servos[..3], [Some(0), Some(3), Some(1)]);
    assert!(mapping.servos[3..].iter().all(Option::is_none));
    assert!(mapping.reversed_servos.iter().all(|&r| !r));
    assert_eq!(
        mapping.servo_trims,
        [0.0, 0.2, 0.2, 0.0, 0.0, 0.0, 0.0, 0.0]
    );
    let mut channels: Vec<usize> = mapping
        .motors
        .iter()
        .chain(&mapping.servos)
        .flatten()
        .copied()
        .collect();
    channels.sort_unstable();
    assert_eq!(channels, (0..8).collect::<Vec<_>>());
}

/// The Cobra's lift rotors mix as `quad_x` does at the Cobra's mixer config, so the copter
/// autotune flies them on `quad_x` with that config and the Cobra's mapping; in a hover (the
/// quadplane stabilizer's zero cruise output) the pusher is stopped and the surfaces centered.
#[test]
fn titan_cobra_lift_rotors_mix_as_quad_x() {
    let lift_only = lapwing::ControlOutput::new(0.6, Vec3::new(0.2, -0.3, 0.1));
    let hover = lapwing::ControlOutput {
        cruise: Some(lapwing::CruiseOutput::default()),
        ..lift_only
    };
    let mut mixer = titan_cobra().mixer;
    let output = mixer.mix(&hover);
    let lift = TableMixer::quad_x()
        .with_config(mixer.config())
        .expect("the Cobra's config")
        .mix(&lift_only);
    assert_eq!(output.motors[..4], lift.motors[..4]);
    assert_eq!(output.motors[4], 0.0);
    assert_eq!(output.servos[..3], [0.0; 3]);
}

/// The Cobra's quadplane configs validate.
#[test]
fn titan_cobra_configs_validate() {
    let airframe = titan_cobra();
    assert_eq!(airframe.guidance.validate(), Ok(()));
    assert_eq!(airframe.stabilizer.validate(), Ok(()));
}

/// The Cobra's guidance asks for no more airspeed than its stabilizer scales gains up to, and
/// that is the speed flown level in RealFlight (`docs/findings/titan-cobra-top-speed.md`).
#[test]
fn titan_cobra_flies_up_to_its_measured_airspeed() {
    let airframe = titan_cobra();
    assert_eq!(airframe.guidance.plane.tecs.max_airspeed_mps, 24.0);
    assert_eq!(airframe.stabilizer.plane.max_airspeed_mps, 24.0);
}

/// Steady nose-up moment (normalized) the Cobra needed to hover level in RealFlight at the
/// default thrust factor 0.9, whose unit moment moves each motor 0.1: front motors 0.60, rear
/// 0.52 (#433), and 0.376–0.378 over two autotunes (#438).
const MEASURED_HOVER_PITCH_MOMENT_AT_0_9: f32 = 0.37;

/// The pitch rate integrator can hold the Cobra's nose-heavy trim with 25% margin, the trim
/// rescaled to its mixer: the same motor split is a smaller moment where a unit moves the
/// motors further.
#[test]
fn titan_cobra_pitch_integrator_covers_the_hover_trim() {
    let airframe = titan_cobra();
    let headroom = 1.0 - airframe.mixer.config().thrust_factor;
    let default_headroom = 1.0 - MixerConfig::default().thrust_factor;
    let trim = MEASURED_HOVER_PITCH_MOMENT_AT_0_9 * default_headroom / headroom;
    let body_rate = airframe.stabilizer.hover.body_rate;
    let authority = body_rate.max_integral;
    assert!(
        authority >= 1.25 * trim,
        "pitch I authority {authority}, trim {trim}"
    );
}

/// Pins the Cobra's flown hover set (#538), so a retune (or a core default change it
/// inherits) shows up in review.
#[test]
fn titan_cobra_hover_gains_are_the_flown_set() {
    let gains = |p, i, d| Gains { p, i, d };
    let stabilizer = CopterStabilizerConfig {
        body_rate: BodyRateControllerConfig {
            roll_gains: gains(0.4847, 0.0969, 0.0),
            pitch_gains: gains(0.3970, 0.0794, 0.0),
            yaw_gains: gains(1.8091, 0.5427, 0.0),
            max_integral: 0.29,
            yaw_max_integral: 0.54,
            yaw_trim: 0.0,
        },
        attitude: AttitudeControllerConfig {
            roll_gains: gains(7.1338, 0.0, 0.1),
            pitch_gains: gains(6.5084, 0.0, 0.1),
            max_integral: 100.0,
            max_angles_rad: Vec2::new(PI / 4.0, PI / 4.0),
            max_rate_radps: Vec2::new(3.0, 3.0),
            righting_rate_radps: 220.0_f32.to_radians(),
            righting_error_rad: 60.0_f32.to_radians(),
        },
        yaw: YawControllerConfig {
            gains: gains(2.5, 0.0, 0.06),
            max_integral: 100.0,
            max_rate_radps: 2.0,
        },
        full_scale_rates_radps: Vec3::new(3.0, 3.0, 3.0),
        thrust_curve_exponent: 0.5,
        gyro_cutoff_hz: 40.0,
        gyro_notch: NotchConfig::default(),
    };
    assert_eq!(titan_cobra().stabilizer.hover, stabilizer);
}

/// The eXplora's and the Cobra's thrusts, moved to the square-root curve, run the motors at the
/// commands they flew on the squared one (#759): each setpoint through its side's curve and the
/// mixer's thrust factor against the squared curve's setpoint squared through the same factor.
#[test]
fn vtol_thrusts_keep_the_motor_commands_flown_on_the_squared_curve() {
    let explora = explora_vtol();
    let (hover, plane, transition) = (
        explora.guidance.hover,
        explora.guidance.plane,
        explora.guidance.transition,
    );
    let hover_exponent = explora.stabilizer.hover.thrust_curve_exponent;
    let plane_exponent = explora.stabilizer.plane.thrust_curve_exponent;
    let factor = MixerConfig::default().thrust_factor;
    let sink_at_3_mps =
        hover.thrust.min_thrust + hover.thrust.sink_gain * (3.0 - hover.thrust.sink_limit_mps);
    // (what, setpoint, its curve's exponent, thrust factor, the squared curve's setpoint)
    let rows = [
        (
            "eXplora hover",
            hover.altitude.hover_thrust,
            hover_exponent,
            factor,
            0.87,
        ),
        (
            "eXplora floor",
            hover.thrust.min_thrust,
            hover_exponent,
            factor,
            0.65,
        ),
        (
            "eXplora sink guard at 3 m/s",
            sink_at_3_mps,
            hover_exponent,
            factor,
            0.95,
        ),
        (
            "eXplora boost ceiling",
            hover.thrust.max_boost_thrust,
            hover_exponent,
            factor,
            0.9,
        ),
        (
            "eXplora forward transition",
            transition.forward_thrust,
            hover_exponent,
            factor,
            0.9,
        ),
        (
            "eXplora back transition",
            transition.back_thrust,
            hover_exponent,
            factor,
            0.75,
        ),
        (
            "eXplora cruise",
            plane.cruise_thrust,
            plane_exponent,
            factor,
            0.85,
        ),
        (
            "eXplora plane floor",
            plane.min_thrust,
            plane_exponent,
            factor,
            0.2,
        ),
        (
            "Cobra hover",
            titan_cobra().guidance.hover.altitude.hover_thrust,
            titan_cobra().stabilizer.hover.thrust_curve_exponent,
            COBRA_THRUST_FACTOR,
            0.79 * (0.9_f32 / COBRA_THRUST_FACTOR).sqrt(),
        ),
    ];
    for (what, setpoint, exponent, factor, squared_setpoint) in rows {
        let motor = factor * setpoint.powf(exponent);
        let flown = factor * squared_setpoint * squared_setpoint;
        assert!(
            (motor - flown).abs() < 1e-5,
            "{what}: motor {motor}, flown {flown}"
        );
    }
}

/// Each thrust gain moved to the square-root curve (thrust per unit of an error) moves the motors
/// near its setpoint as core's default did on the squared curve: the motor command's change for
/// a small error matches within 1% (#759).
#[test]
fn vtol_thrust_gains_move_the_motors_as_on_the_squared_curve() {
    let explora = explora_vtol();
    let hold = explora_tune_hold(14.0);
    let core_hold = PlaneTuneHoldConfig::new(explora.guidance.plane.cruise_thrust, 14.0);
    let plane_exponent = explora.stabilizer.plane.thrust_curve_exponent;
    let hover_exponent = explora.stabilizer.hover.thrust_curve_exponent;
    // (what, gain, its curve's exponent, core's gain on the squared curve, the squared curve's
    // setpoint it works near)
    let rows = [
        (
            "climb thrust per rad",
            explora.guidance.plane.climb_thrust_per_rad,
            plane_exponent,
            PlaneGuidanceConfig::default().climb_thrust_per_rad,
            EXPLORA_CRUISE_THRUST_ON_SQUARED_CURVE,
        ),
        (
            "back sink gain",
            explora.guidance.transition.back_sink_gain,
            hover_exponent,
            TransitionConfig::default().back_sink_gain,
            EXPLORA_BACK_THRUST_ON_SQUARED_CURVE,
        ),
        (
            "tune hold thrust per m",
            hold.thrust_per_m,
            plane_exponent,
            core_hold.thrust_per_m,
            EXPLORA_CRUISE_THRUST_ON_SQUARED_CURVE,
        ),
        (
            "tune hold thrust trim limit",
            hold.max_thrust_trim,
            plane_exponent,
            core_hold.max_thrust_trim,
            EXPLORA_CRUISE_THRUST_ON_SQUARED_CURVE,
        ),
    ];
    for (what, gain, exponent, core_gain, squared_setpoint) in rows {
        // An error small enough that both curves are straight across the thrust it asks for.
        let error = 1e-3 / core_gain;
        let setpoint = on_square_root_curve(squared_setpoint);
        let motor_step = (setpoint + gain * error).powf(exponent) - setpoint.powf(exponent);
        let flown_step = (squared_setpoint + core_gain * error).powi(2) - squared_setpoint.powi(2);
        check!(
            (motor_step / flown_step - 1.0).abs() < 0.01,
            "{what}: motor step {motor_step}, flown {flown_step}"
        );
    }
}

/// The VTOL hovers fly 4× core's altitude gains on the square-root curve: on their near-quadratic
/// props the squared curve made the loop answer 4× harder at hover than its gains (#360, #759).
#[test]
fn vtol_hovers_fly_four_times_cores_altitude_gains() {
    let core = CopterGuidanceConfig::default().altitude.gains;
    let rows = [
        ("eXplora", explora_vtol().guidance.hover.altitude.gains),
        ("Titan Cobra", titan_cobra().guidance.hover.altitude.gains),
    ];
    for (what, gains) in rows {
        check!(
            (gains.p, gains.i, gains.d) == (4.0 * core.p, 4.0 * core.i, 4.0 * core.d),
            "{what}: {gains:?}"
        );
    }
}

/// The Cobra's lift rotors hover on the motor command they flew at, 0.9 · 0.79² (#433), and a
/// unit pitch moment moves each lift rotor 0.2, twice the default thrust factor's 0.1 (#438).
#[test]
fn titan_cobra_hovers_on_its_flown_command_with_twice_the_pitch_range() {
    use lapwing::{ControlOutput, Mixer, Vec3};
    let airframe = titan_cobra();
    let mut mixer = airframe.mixer;
    let collective = airframe
        .guidance
        .hover
        .altitude
        .hover_thrust
        .powf(airframe.stabilizer.hover.thrust_curve_exponent);
    let mut lift_rotors = |pitch| {
        let motors = mixer
            .mix(&ControlOutput {
                thrust: collective,
                moments: Vec3::new(0.0, pitch, 0.0),
                ..Default::default()
            })
            .motors;
        [motors[0], motors[1], motors[2], motors[3]]
    };
    let level = lift_rotors(0.0);
    let nose_up = lift_rotors(1.0);
    for (motor, (at_level, pitched)) in level.iter().zip(&nose_up).enumerate() {
        assert!(
            (at_level - 0.9 * 0.79 * 0.79).abs() < 1e-5,
            "motor {motor}: {at_level}"
        );
        assert!(
            ((pitched - at_level).abs() - 0.2).abs() < 1e-5,
            "motor {motor}: {at_level} -> {pitched}"
        );
    }
}

/// The Cobra's forward lift ramp starts at its ArduPilot minimum airspeed, `ARSPD_FBW_MIN`
/// 11, which is also its plane side's minimum.
#[test]
fn titan_cobra_transitions_at_its_minimum_airspeed() {
    let airframe = titan_cobra();
    assert_eq!(airframe.guidance.transition.min_airspeed_mps, 11.0);
    assert_eq!(airframe.stabilizer.plane.min_airspeed_mps, 11.0);
}

/// The Cobra's pusher commands are those of its flights (#433): `TRIM_THROTTLE` 47 at cruise,
/// 0.9 at the forward transition's cap, and forward thrust 0.216 at `tan(pitch)` 0.2, the gain
/// that held a 100 m copter leg within 0.5 m of altitude where 0 lost 4.7 m.
#[test]
fn titan_cobra_pusher_commands_are_as_flown() {
    use lapwing::{ControlOutput, CruiseOutput, Mixer, Vec3};
    let airframe = titan_cobra();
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
    // (what, pusher command, as flown)
    let cases = [
        ("cruise", pusher(guidance.plane.cruise_thrust), 0.47),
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

/// Pins the Cobra's plane rate gains and time constants, the design's medians over three
/// RealFlight runs with no hand correction (#768), so a retune shows up in review.
#[test]
fn titan_cobra_plane_gains_are_the_designed_medians() {
    let plane = titan_cobra().stabilizer.plane;
    assert_eq!(
        plane.rate.roll,
        RateGains {
            p: 0.482,
            i: 5.01,
            ff: 0.0570,
        }
    );
    assert_eq!(
        plane.rate.pitch,
        RateGains {
            p: 0.29,
            i: 5.01,
            ff: 0.2481,
        }
    );
    assert_eq!(plane.time_constant_s, Vec2::new(0.257, 0.226));
}

/// Pins Quail X4's rate P and I from RealFlight's autotune (#959), the rate D picked on its
/// figure-eights (#979), the sim autotune's angle P (#956), and the angle D they flew with, so a
/// retune or a core default change shows here.
#[test]
fn quail_x4_gains_are_the_flight_checked_set() {
    let stabilizer = quail_x4().stabilizer;
    let roll_rate = Gains {
        p: 0.772971,
        i: 0.154594,
        d: 0.06,
    };
    let pitch_rate = Gains {
        p: 0.785888,
        i: 0.157178,
        d: 0.06,
    };
    check!(stabilizer.body_rate.roll_gains == roll_rate);
    check!(stabilizer.body_rate.pitch_gains == pitch_rate);
    check!(stabilizer.attitude.roll_gains.p == 9.0);
    check!(stabilizer.attitude.pitch_gains.p == 9.0);
    check!(stabilizer.attitude.roll_gains.d == 1.0);
    check!(stabilizer.attitude.pitch_gains.d == 1.0);
    check!(stabilizer.thrust_curve_exponent == 1.0 / 1.50);
    check!(stabilizer.validate() == Ok(()));
    check!(quail_x4().guidance.validate() == Ok(()));
}

/// Mean motor command of 56 s of steady RealFlight hover at 5 m on Quail X4's gains (#956).
const QUAIL_X4_HOVER_MOTOR: f32 = 0.485;

/// The hover thrust, through the thrust curve and the mixer, runs every motor at the measured
/// hover command.
#[test]
fn quail_x4_hover_thrust_reaches_the_measured_hover_motor() {
    let airframe = quail_x4();
    let curved = airframe
        .guidance
        .altitude
        .hover_thrust
        .powf(airframe.stabilizer.thrust_curve_exponent);
    let mut mixer = airframe.mixer;
    let output = mixer.mix(&lapwing::ControlOutput::new(curved, Vec3::zeros()));
    for motor in &output.motors[..4] {
        check!(
            (motor - QUAIL_X4_HOVER_MOTOR).abs() < 0.001,
            "motors {:?}",
            output.motors
        );
    }
}

/// A land gives up at least 0.85 g of lift: its target sits `altitude_leash_m` below and sinks at
/// the land speed, so a level vehicle's altitude loop asks for P × leash + D × land speed less than
/// hover, and no more while it hangs. Whatever carries more than that share of the weight, a wing or
/// rotors in a wind, holds the land up. X-Plane's Alia hung on 0.27 g at 0.30 g; 0.85 keeps the
/// Alia's 0.89 g within 5% (#1083).
#[test]
fn titan_cobra_land_pushes_past_the_lift_of_a_wind() {
    const LEAST_MPS2: f32 = 0.85 * lapwing::GRAVITY;
    let hover = titan_cobra().guidance.hover;
    let gives_up_mps2 = hover.altitude.gains.p * hover.altitude_leash_m
        + hover.altitude.gains.d * hover.land_speed_mps;
    check!(gives_up_mps2 >= LEAST_MPS2, "{gives_up_mps2}");
}
