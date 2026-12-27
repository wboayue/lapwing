use approx::assert_relative_eq;
use assert2::check;

use super::*;
use crate::tuning::DesignError;

#[test]
fn x_moment_arm_is_half_the_diagonal_at_45_degrees() {
    // A 250 mm diagonal: 125 mm arms, 88.4 mm from each axis.
    assert_relative_eq!(x_moment_arm_m(0.25), 0.088_388_35, max_relative = 1e-6);
}

/// The setpoint, through the thrust curve, the thrust factor, and the motor's curve, gives the
/// thrust asked for: (motor thrust exponent, thrust factor, thrust curve exponent).
#[test]
fn thrust_setpoint_runs_the_motor_at_the_thrust() {
    let rows = [
        (2.0, 0.9, 0.5),
        (1.5, 0.9, 1.0 / 1.5),
        (2.0 / 3.0, 0.8, 1.5),
        (1.85, 1.0, 1.0),
    ];
    for (thrust_exponent, thrust_factor, curve_exponent) in rows {
        let setpoint =
            thrust_setpoint_for(2.0, 5.0, thrust_factor, thrust_exponent, curve_exponent);
        let command = libm::powf(setpoint, curve_exponent) * thrust_factor;
        let thrust_n = 5.0 * libm::powf(command, thrust_exponent);
        assert_relative_eq!(thrust_n, 2.0, max_relative = 1e-5);
    }
}

/// `quad_x`'s inputs on the sim: 1 kg, 250 mm, 6 N motors, a 30 ms lag, its inertia and yaw
/// torque (`lapwing-sim`'s `airframes::quad_x`).
fn quad_x() -> AirframeInputs {
    AirframeInputs {
        mass_kg: 1.0,
        diagonal_m: 0.25,
        thrust: MaxThrust::PerMotorN(6.0),
        thrust_exponent: 2.0,
        motor_time_constant_s: 0.03,
        prop_diameter_m: 5.0 * METERS_PER_INCH,
        inertia: Inertia::Measured(Vec3::new(0.01, 0.01, 0.018)),
        yaw_torque: YawTorque::PerThrustM(0.016),
    }
}

/// Quail X4's bench inputs, with the sim model's inertia and yaw torque (`airframes::quail_x4`;
/// the real Quail's are computed from its parts until measured, #994).
fn quail_x4() -> AirframeInputs {
    AirframeInputs {
        mass_kg: 1.473,
        diagonal_m: 0.5,
        thrust: MaxThrust::ThrustToWeight(2.96),
        thrust_exponent: 1.5,
        motor_time_constant_s: 0.06,
        prop_diameter_m: 10.0 * METERS_PER_INCH,
        inertia: Inertia::Measured(QUAIL_SIM_INERTIA_KGM2),
        yaw_torque: YawTorque::PerThrustM(0.032),
    }
}

/// The sim's Quail X4 inertia, in kg·m².
const QUAIL_SIM_INERTIA_KGM2: Vec3 = Vec3::new(0.028_320_717, 0.028_320_717, 0.056_641_433);

/// The Quail X4's parts at their typical weights (`quail-x4-model`'s `src/quail_x4.toml`): a
/// 65 g motor, 13 g prop, and 41.5 g mount at each arm end; a 540 g pack, 150 × 48 × 38 mm,
/// its center 31 mm under the arms.
const QUAIL_PARTS: WeighedParts = WeighedParts {
    arm_end_mass_kg: 0.1195,
    battery_mass_kg: 0.54,
    battery_size_m: Vec3::new(0.150, 0.048, 0.038),
    battery_offset_m: 0.031,
};

/// Quail X4's bench inputs with its weighed parts and the yaw torque from its 10-inch props.
fn quail_x4_from_parts() -> AirframeInputs {
    AirframeInputs {
        inertia: Inertia::Parts(QUAIL_PARTS),
        yaw_torque: YawTorque::FromPropDiameter,
        ..quail_x4()
    }
}

/// The Alia 250's hover on the sim (`airframes::alia250_hover`): 2,857 kg, its 2.59 m arm as
/// a diagonal, power-commanded rotors (thrust as command^(2/3)) lifting off at 0.648, a
/// 0.17 s lag, its fitted inertia and yaw torque, on its 0.8 thrust factor and yaw ratio 1.
fn alia250() -> (AirframeInputs, InitialConfig) {
    let inputs = AirframeInputs {
        mass_kg: 2857.0,
        diagonal_m: 2.59 * 2.0 * core::f32::consts::SQRT_2,
        thrust: MaxThrust::ThrustToWeight(1.0 / libm::powf(0.648, 2.0 / 3.0)),
        thrust_exponent: 2.0 / 3.0,
        motor_time_constant_s: 0.17,
        prop_diameter_m: 3.81,
        inertia: Inertia::Measured(Vec3::new(8_570.0, 14_300.0, 8_570.0 * 4.99 / 6.84)),
        yaw_torque: YawTorque::PerThrustM(0.39),
    };
    let config = InitialConfig {
        mixer: MixerConfig {
            thrust_factor: 0.8,
            yaw_ratio: 1.0,
        },
        ..InitialConfig::default()
    };
    (inputs, config)
}

fn estimated(inputs: &AirframeInputs) -> InitialEstimate {
    estimate(inputs, &InitialConfig::default()).expect("a design")
}

/// Each input out of range is refused by name: zero, negative, NaN, and ±inf alike.
#[test]
fn refuses_each_input_out_of_range() {
    type Set = fn(&mut AirframeInputs, f32);
    let rows: [(&str, Set); 14] = [
        ("mass_kg", |i, v| i.mass_kg = v),
        ("diagonal_m", |i, v| i.diagonal_m = v),
        ("max_thrust_n", |i, v| i.thrust = MaxThrust::PerMotorN(v)),
        ("thrust_to_weight", |i, v| {
            i.thrust = MaxThrust::ThrustToWeight(v)
        }),
        ("thrust_exponent", |i, v| i.thrust_exponent = v),
        ("motor_time_constant_s", |i, v| i.motor_time_constant_s = v),
        ("prop_diameter_m", |i, v| i.prop_diameter_m = v),
        ("inertia_kgm2", |i, v| {
            i.inertia = Inertia::Measured(Vec3::new(0.01, v, 0.02))
        }),
        ("yaw_torque_per_thrust_m", |i, v| {
            i.yaw_torque = YawTorque::PerThrustM(v)
        }),
        ("arm_end_mass_kg", |i, v| {
            i.inertia = Inertia::Parts(WeighedParts {
                arm_end_mass_kg: v,
                ..QUAIL_PARTS
            })
        }),
        ("battery_mass_kg", |i, v| {
            i.inertia = Inertia::Parts(WeighedParts {
                battery_mass_kg: v,
                ..QUAIL_PARTS
            })
        }),
        ("battery_size_m", |i, v| {
            i.inertia = Inertia::Parts(WeighedParts {
                battery_size_m: Vec3::new(0.15, 0.05, v),
                ..QUAIL_PARTS
            })
        }),
        ("battery_offset_m", |i, v| {
            // Zero is a battery on the arms' plane: only the negatives and NaN are refused.
            let v = if v == 0.0 { -1e-3 } else { v };
            i.inertia = Inertia::Parts(WeighedParts {
                battery_offset_m: v,
                ..QUAIL_PARTS
            })
        }),
        ("mass_kg", |i, v| {
            // The parts with the craft's mass out of range.
            i.inertia = Inertia::Parts(QUAIL_PARTS);
            i.mass_kg = v;
        }),
    ];
    for (field, set) in rows {
        for value in [0.0, -1.0, f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            let mut inputs = quad_x();
            set(&mut inputs, value);
            let refused = estimate(&inputs, &InitialConfig::default());
            check!(
                matches!(refused, Err(InitialError::Invalid(e)) if e.field == field),
                "{field} = {value}: {refused:?}"
            );
        }
    }
}

/// Each config field out of range is refused by name.
#[test]
fn refuses_each_config_field_out_of_range() {
    type Set = fn(&mut InitialConfig, f32);
    // (field, setter, values out of range)
    let rows: [(&str, Set, &[f32]); 9] = [
        (
            "dt_s",
            |c, v| c.dt_s = v,
            // 1e-44 to 1e-30 s would overflow the delay ticks; 100 kHz would design on 1,501;
            // 1/1001 s is just past MAX_LOOP_HZ.
            &[
                0.0,
                -0.004,
                f32::NAN,
                f32::INFINITY,
                1e-44,
                1e-40,
                1e-38,
                1e-30,
                1e-5,
                1.0 / 1001.0,
            ],
        ),
        (
            "assumed_latency_s",
            |c, v| c.assumed_latency_s = v,
            &[-0.001, f32::NAN, f32::INFINITY],
        ),
        (
            "gain_back_off",
            |c, v| c.gain_back_off = v,
            &[0.0, 1.01, f32::NAN, f32::INFINITY],
        ),
        (
            "mixer.thrust_factor",
            |c, v| c.mixer.thrust_factor = v,
            &[-0.5, 0.0, 1.0, f32::NAN, f32::INFINITY, f32::NEG_INFINITY],
        ),
        (
            "mixer.yaw_ratio",
            |c, v| c.mixer.yaw_ratio = v,
            &[0.0, f32::NAN, f32::INFINITY],
        ),
        (
            "large_lag_s",
            |c, v| c.large_lag_s = v,
            &[0.0, f32::NAN, f32::INFINITY, f32::NEG_INFINITY],
        ),
        (
            "gyro_cutoff_hz",
            |c, v| c.gyro_cutoff_hz = Some(v),
            &[-1.0, f32::NAN, f32::INFINITY],
        ),
        (
            "yaw_torque_per_diameter",
            |c, v| c.yaw_torque_per_diameter = v,
            &[0.0, -0.07, f32::NAN, f32::INFINITY],
        ),
        (
            "least_yaw_torque_per_diameter",
            |c, v| c.least_yaw_torque_per_diameter = v,
            // Past the default yaw_torque_per_diameter, 0.0773.
            &[0.0, -0.04, f32::NAN, f32::INFINITY, 0.08],
        ),
    ];
    for (field, set, values) in rows {
        for &value in values {
            let mut config = InitialConfig::default();
            set(&mut config, value);
            let refused = estimate(&quad_x(), &config);
            check!(
                matches!(refused, Err(InitialError::Invalid(e)) if e.field == field),
                "{field} = {value}: {refused:?}"
            );
        }
    }
}

/// The default latency designs at every loop rate up to [`MAX_LOOP_HZ`], a faster loop more ticks of
/// it: (loop Hz, delay ticks with the loop's own).
#[test]
fn designs_the_default_latency_at_any_loop_rate() {
    let rows = [(100.0, 3), (250.0, 5), (500.0, 9), (MAX_LOOP_HZ, 16)];
    for (loop_hz, ticks) in rows {
        let config = InitialConfig {
            dt_s: 1.0 / loop_hz,
            ..InitialConfig::default()
        };
        for inputs in [quad_x(), quail_x4()] {
            let designed = estimate(&inputs, &config);
            check!(
                designed.map(|e| e.steps.delay_ticks) == Ok(ticks),
                "{loop_hz} Hz: {designed:?}"
            );
        }
    }
}

/// The longest assumed latency is a design, and past it a refusal giving seconds and ticks:
/// (loop Hz, longest s, its delay ticks with the loop's own). At 250 Hz and slower, 9 ticks
/// past the loop's own, the autotune fit's longest delay ([`MAX_DELAY_TICKS`]); faster, 36 ms.
#[test]
fn refuses_a_latency_past_the_loop_rates_most() {
    let rows = [
        (100.0, 0.09, MAX_DELAY_TICKS),
        (250.0, 0.036, MAX_DELAY_TICKS),
        (1000.0, 0.036, 37),
    ];
    for (loop_hz, longest_s, ticks) in rows {
        let at = |assumed_latency_s| InitialConfig {
            dt_s: 1.0 / loop_hz,
            assumed_latency_s,
            ..InitialConfig::default()
        };
        let longest = estimate(&quad_x(), &at(longest_s));
        check!(
            longest.map(|e| e.steps.delay_ticks) == Ok(ticks),
            "{loop_hz} Hz: {longest:?}"
        );
        // 1e30 s and f32::MAX would overflow the tick count.
        for past_s in [longest_s + 0.001, 1e6, 1e30, f32::MAX] {
            let refused = estimate(&quad_x(), &at(past_s));
            let named = matches!(
                refused,
                Err(InitialError::LatencyPastBound { latency_s, max_s, max_ticks, .. })
                    if latency_s == past_s
                        && (max_s - longest_s).abs() < 1e-6
                        && (max_ticks - longest_s * loop_hz).abs() < 1e-3
            );
            check!(named, "{loop_hz} Hz, {past_s} s: {refused:?}");
        }
    }
    let message = estimate(&quad_x(), &at_1000_hz(0.04))
        .expect_err("past")
        .to_string();
    check!(
        message
            == "assumed_latency_s 0.0400 s (40.0 ticks) is past this loop rate's most, 0.0360 s (36.0 ticks)"
    );
}

/// The default config at 1000 Hz, assuming `assumed_latency_s`.
fn at_1000_hz(assumed_latency_s: f32) -> InitialConfig {
    InitialConfig {
        dt_s: 0.001,
        assumed_latency_s,
        ..InitialConfig::default()
    }
}

/// The measured inertia and yaw torque are flown as given: twice the inertia, half the
/// acceleration per unit moment; twice the yaw torque, twice the yaw's.
#[test]
fn flies_the_measured_inertia_and_yaw_torque() {
    let measured = estimated(&quail_x4());
    check!(measured.steps.inertia_kgm2 == QUAIL_SIM_INERTIA_KGM2);
    check!(measured.steps.yaw_torque_per_thrust_m == 0.032);
    let heavier = estimated(&AirframeInputs {
        inertia: Inertia::Measured(2.0 * QUAIL_SIM_INERTIA_KGM2),
        ..quail_x4()
    });
    assert_relative_eq!(
        heavier.steps.accel_radps2,
        measured.steps.accel_radps2 / 2.0,
        max_relative = 1e-6
    );
    let draggier = estimated(&AirframeInputs {
        yaw_torque: YawTorque::PerThrustM(0.064),
        ..quail_x4()
    });
    assert_relative_eq!(
        draggier.steps.accel_radps2.z,
        2.0 * measured.steps.accel_radps2.z,
        max_relative = 1e-6
    );
    check!(draggier.steps.accel_radps2.x == measured.steps.accel_radps2.x);
}

/// The parts model: each arm end a point at its motor, the battery a box with its offset on
/// roll and pitch. Worked by hand for the Quail X4's parts: roll 4 · 0.1195 · 0.17678² +
/// 0.54 · (0.048² + 0.038²) / 12 + 0.54 · 0.031², pitch with the length for the width, yaw
/// 4 · 0.1195 · 0.25² + 0.54 · (0.150² + 0.048²) / 12.
#[test]
fn works_the_inertia_out_from_the_parts() {
    let kgm2 = parts_inertia_kgm2(0.5, &QUAIL_PARTS);
    assert_relative_eq!(
        kgm2.x,
        0.014_937_5 + 0.000_168_66 + 0.000_518_94,
        max_relative = 1e-4
    );
    assert_relative_eq!(
        kgm2.y,
        0.014_937_5 + 0.001_077_48 + 0.000_518_94,
        max_relative = 1e-4
    );
    assert_relative_eq!(kgm2.z, 0.029_875 + 0.001_116_18, max_relative = 1e-4);
    // (row, parts, roll, pitch, yaw): each part's own share.
    let bare = WeighedParts {
        arm_end_mass_kg: 0.1,
        battery_mass_kg: 0.5,
        battery_size_m: Vec3::new(1e-9, 1e-9, 1e-9),
        battery_offset_m: 0.0,
    };
    let rows = [
        ("arm ends alone", bare, 0.4 * 0.125, 0.4 * 0.125, 0.4 * 0.25),
        (
            "a 0.1 m offset",
            WeighedParts {
                battery_offset_m: 0.1,
                ..bare
            },
            0.05 + 0.005,
            0.05 + 0.005,
            0.1,
        ),
        (
            "a 0.12 m cube",
            WeighedParts {
                battery_size_m: Vec3::repeat(0.12),
                ..bare
            },
            0.05 + 0.0012,
            0.05 + 0.0012,
            0.1 + 0.0012,
        ),
    ];
    for (row, parts, roll, pitch, yaw) in rows {
        // A 1 m diagonal: arms 0.5 m, 0.354 m from roll and pitch (0.125 m²).
        let kgm2 = parts_inertia_kgm2(1.0, &parts);
        check!((kgm2.x - roll).abs() < 1e-6, "{row}: {kgm2:?}");
        check!((kgm2.y - pitch).abs() < 1e-6, "{row}: {kgm2:?}");
        check!((kgm2.z - yaw).abs() < 1e-6, "{row}: {kgm2:?}");
    }
}

/// Parts heavier than the craft are refused: four arm ends and the battery past its mass.
#[test]
fn refuses_parts_heavier_than_the_craft() {
    // Four 0.1195 kg ends and 0.54 kg: 1.018 kg.
    for (mass_kg, ok) in [(1.0, false), (1.017, false), (1.02, true), (1.473, true)] {
        let inputs = AirframeInputs {
            mass_kg,
            ..quail_x4_from_parts()
        };
        let result = estimate(&inputs, &InitialConfig::default());
        let refused =
            matches!(result, Err(InitialError::Invalid(e)) if e.field == "arm_end_mass_kg");
        check!(refused != ok, "{mass_kg} kg: {result:?}");
    }
}

/// From the parts and the prop: the parts' inertia, the yaw torque `k · diameter`, and heading P
/// designed around the yaw `least / k` as strong, lower than on the measured yaw torque it
/// works out to.
#[test]
fn estimates_from_the_parts_and_the_prop() {
    let from_parts = estimated(&quail_x4_from_parts());
    let steps = from_parts.steps;
    check!(steps.inertia_kgm2 == parts_inertia_kgm2(0.5, &QUAIL_PARTS));
    let k_m = DEFAULT_YAW_TORQUE_PER_DIAMETER * 10.0 * METERS_PER_INCH;
    assert_relative_eq!(steps.yaw_torque_per_thrust_m, k_m, max_relative = 1e-6);
    let weakest = DEFAULT_LEAST_YAW_TORQUE_PER_DIAMETER / DEFAULT_YAW_TORQUE_PER_DIAMETER;
    assert_relative_eq!(
        steps.heading_yaw_accel_radps2,
        steps.accel_radps2.z * weakest,
        max_relative = 1e-6
    );
    // The same yaw torque given as measured: the same yaw rate gains, heading P designed on the
    // predicted yaw.
    let measured = estimated(&AirframeInputs {
        yaw_torque: YawTorque::PerThrustM(steps.yaw_torque_per_thrust_m),
        ..quail_x4_from_parts()
    });
    check!(measured.steps.heading_yaw_accel_radps2 == measured.steps.accel_radps2.z);
    check!(measured.stabilizer.body_rate.yaw_gains == from_parts.stabilizer.body_rate.yaw_gains);
    let (prop_p, measured_p) = (
        from_parts.stabilizer.yaw.gains.p,
        measured.stabilizer.yaw.gains.p,
    );
    check!(prop_p < 0.8 * measured_p, "{prop_p} against {measured_p}");
    // A narrower spread designs closer to the measured: none at all, the same.
    let no_spread = estimate(
        &quail_x4_from_parts(),
        &InitialConfig {
            least_yaw_torque_per_diameter: DEFAULT_YAW_TORQUE_PER_DIAMETER,
            ..InitialConfig::default()
        },
    )
    .expect("a design");
    check!(no_spread.stabilizer.yaw.gains.p == measured_p);
}

/// The predicted acceleration per unit moment matches the sim's fits: `quad_x` 27.1 rad/s² of
/// roll and 6.8 of yaw (the probe fits 26.96 and 6.73), the Alia's 1.74 of roll and 1.04 of
/// pitch (fitted 1.74 and 1.04) (#406).
#[test]
fn predicts_the_acceleration_per_unit_moment() {
    let quad_x = estimated(&quad_x()).steps.accel_radps2;
    let (alia_inputs, alia_config) = alia250();
    let alia = estimate(&alia_inputs, &alia_config)
        .expect("a design")
        .steps
        .accel_radps2;
    // (row, predicted, expected)
    let rows = [
        ("quad_x roll", quad_x.x, 27.12),
        ("quad_x pitch", quad_x.y, 27.12),
        ("quad_x yaw", quad_x.z, 6.82),
        ("alia roll", alia.x, 1.74),
        ("alia pitch", alia.y, 1.04),
    ];
    for (row, predicted, expected) in rows {
        check!(
            (predicted - expected).abs() < 0.01 * expected,
            "{row}: {predicted}"
        );
    }
}

/// Thrust given per motor or as thrust-to-weight is the same estimate.
#[test]
fn per_motor_thrust_and_thrust_to_weight_agree() {
    let per_motor = estimated(&quad_x());
    let ratio = 4.0 * 6.0 / GRAVITY;
    let as_ratio = estimated(&AirframeInputs {
        thrust: MaxThrust::ThrustToWeight(ratio),
        ..quad_x()
    });
    assert_relative_eq!(as_ratio.steps.max_thrust_n, 6.0, max_relative = 1e-6);
    assert_relative_eq!(per_motor.steps.thrust_to_weight, ratio, max_relative = 1e-6);
    assert_relative_eq!(
        as_ratio.stabilizer.body_rate.roll_gains.p,
        per_motor.stabilizer.body_rate.roll_gains.p,
        max_relative = 1e-4
    );
}

/// The hover thrust carries the weight through the mixer's thrust factor and the thrust curve
/// the estimate sets: Quail X4's committed 0.396, `(0.485 / 0.9)^1.5` (#956).
#[test]
fn hover_thrust_carries_the_weight() {
    let quail = estimated(&quail_x4());
    assert_relative_eq!(quail.stabilizer.thrust_curve_exponent, 1.0 / 1.5);
    check!(
        (quail.hover_thrust - 0.396).abs() < 0.001,
        "{}",
        quail.hover_thrust
    );
    check!((quail.steps.hover_command - 0.485).abs() < 0.001);
}

/// A frame that hovers at or past the mixer's thrust factor has no headroom to turn: refused.
/// (thrust-to-weight on quadratic motors: a hover command of `1/√TW` against 0.9)
#[test]
fn refuses_a_hover_without_headroom() {
    let with = |ratio: f32| {
        estimate(
            &AirframeInputs {
                thrust: MaxThrust::ThrustToWeight(ratio),
                ..quad_x()
            },
            &InitialConfig::default(),
        )
    };
    for ratio in [0.5, 1.0, 1.2] {
        let refused = with(ratio);
        check!(
            matches!(refused, Err(InitialError::NoHoverHeadroom { .. })),
            "{ratio}: {refused:?}"
        );
    }
    // 1.3 hovers at 0.877, under 0.9.
    check!(with(1.3).is_ok());
}

/// The back-off scales the designed rate P and D (yaw: P) and nothing else of the rate loop;
/// at 1 the rate gains are the design's.
#[test]
fn applies_the_back_off_to_rate_p_and_d() {
    let full = estimated(&quad_x());
    let backed_off = estimate(
        &quad_x(),
        &InitialConfig {
            gain_back_off: 0.8,
            ..InitialConfig::default()
        },
    )
    .expect("a design");
    check!(full.steps.designed_rate == backed_off.steps.designed_rate);
    let rates = |e: &InitialEstimate| {
        let rate = e.stabilizer.body_rate;
        [rate.roll_gains, rate.pitch_gains, rate.yaw_gains]
    };
    let pairs = rates(&full).into_iter().zip(rates(&backed_off));
    for (axis, (full_gains, backed_off_gains)) in pairs.enumerate() {
        let designed = full.steps.designed_rate[axis];
        check!(full_gains.p == designed.p, "axis {axis}");
        check!(full_gains.d == designed.d, "axis {axis}");
        assert_relative_eq!(backed_off_gains.p, 0.8 * full_gains.p, max_relative = 1e-6);
        assert_relative_eq!(backed_off_gains.d, 0.8 * full_gains.d, max_relative = 1e-6);
        assert_relative_eq!(backed_off_gains.i, 0.8 * full_gains.i, max_relative = 1e-6);
    }
}

/// More assumed latency is more delay ticks, a lower rate P and D, and no higher angle P: the
/// margin errs sluggish.
#[test]
fn more_assumed_latency_lowers_the_gains() {
    let at = |latency_s: f32| {
        estimate(
            &quail_x4(),
            &InitialConfig {
                assumed_latency_s: latency_s,
                ..InitialConfig::default()
            },
        )
        .expect("a design")
    };
    let mut last = at(0.0);
    for latency_s in [0.005, 0.010, 0.015, 0.025] {
        let next = at(latency_s);
        let (rate, last_rate) = (next.stabilizer.body_rate, last.stabilizer.body_rate);
        check!(
            next.steps.delay_ticks > last.steps.delay_ticks,
            "{latency_s}"
        );
        check!(rate.roll_gains.p < last_rate.roll_gains.p, "{latency_s}");
        check!(rate.roll_gains.d < last_rate.roll_gains.d, "{latency_s}");
        check!(rate.yaw_gains.p < last_rate.yaw_gains.p, "{latency_s}");
        check!(
            next.stabilizer.attitude.roll_gains.p <= last.stabilizer.attitude.roll_gains.p,
            "{latency_s}"
        );
        last = next;
    }
}

/// The assumed latency rounds up to whole ticks, past `f32` rounding: (latency s, ticks of
/// delay at 250 Hz, the loop's one included).
#[test]
fn rounds_the_latency_up_to_whole_ticks() {
    let rows = [
        (0.0, 1),
        (0.001, 2),
        (0.004, 2),
        (0.008, 3),
        (0.010, 4),
        (0.012, 4),
        (0.015, 5),
        (0.016, 5),
    ];
    for (latency_s, ticks) in rows {
        check!(delay_ticks(latency_s, 0.004) == ticks, "{latency_s}");
    }
}

/// The gyro low-pass falls with prop size and holds at 20 Hz: (inches, Hz).
#[test]
fn gyro_cutoff_falls_with_prop_size() {
    // (prop inches, cutoff): under about 2.7 inches, 125 Hz or more, a 250 Hz loop's Nyquist.
    let rows = [
        (2.0, 162.0),
        (2.6, 130.0),
        (2.8, 122.0),
        (3.0, 115.0),
        (5.0, 75.0),
        (7.0, 57.0),
        (10.0, 42.0),
        (20.0, 23.0),
        (40.0, 20.0),
    ];
    for (inches, cutoff_hz) in rows {
        check!(
            gyro_cutoff_hz(inches * METERS_PER_INCH) == cutoff_hz,
            "{inches} in"
        );
    }
}

/// The estimate flies the prop's gyro low-pass, or the one given.
#[test]
fn sets_the_gyro_cutoff_from_the_prop_or_as_given() {
    check!(estimated(&quail_x4()).stabilizer.gyro_cutoff_hz == 42.0);
    let given = estimate(
        &quail_x4(),
        &InitialConfig {
            gyro_cutoff_hz: Some(30.0),
            ..InitialConfig::default()
        },
    )
    .expect("a design");
    check!(given.stabilizer.gyro_cutoff_hz == 30.0);
}

/// A small copter's rate loops get D that cancels the lag and I from P; a large one's (the
/// Alia's 0.17 s lag) neither, and no angle D, as the large-copter plan tunes them.
#[test]
fn designs_a_large_copter_without_d_or_i() {
    let small = estimated(&quail_x4());
    check!(!small.steps.large);
    let roll = small.stabilizer.body_rate.roll_gains;
    assert_relative_eq!(roll.d / roll.p, 0.06, max_relative = 1e-3);
    assert_relative_eq!(roll.i, RATE_I_PER_P * roll.p);
    let yaw = small.stabilizer.body_rate.yaw_gains;
    assert_relative_eq!(yaw.i, YAW_RATE_I_PER_P * yaw.p);
    check!(yaw.d == 0.0);
    check!(small.stabilizer.attitude.roll_gains.d > 0.0);

    let (inputs, config) = alia250();
    let large = estimate(&inputs, &config).expect("a design");
    check!(large.steps.large);
    let rate = large.stabilizer.body_rate;
    for gains in [rate.roll_gains, rate.pitch_gains, rate.yaw_gains] {
        check!(gains.p > 0.0);
        check!(gains.i == 0.0);
        check!(gains.d == 0.0);
    }
    check!(large.stabilizer.attitude.roll_gains.d == 0.0);
    check!(large.stabilizer.attitude.pitch_gains.d == 0.0);
}

/// Angle and heading P are the autotune's designs around the estimate's own rate loops, on the
/// predicted model: Quail X4's heading lands off core's default.
#[test]
fn designs_angle_and_heading_p_around_the_rate_loops() {
    let estimate = estimated(&quail_x4());
    let steps = estimate.steps;
    let stabilizer = estimate.stabilizer;
    let filters = GyroFilters::low_pass(stabilizer.gyro_cutoff_hz);
    let model = |axis: usize| {
        RateModel::lagged_integrator(
            steps.accel_radps2[axis],
            quail_x4().motor_time_constant_s,
            steps.delay_ticks,
            DEFAULT_DT_S,
        )
    };
    let roll_p = design_angle_p(
        &model(0),
        stabilizer.body_rate.roll_gains,
        Gains {
            p: 0.0,
            ..stabilizer.attitude.roll_gains
        },
        filters,
        &COPTER_LOOP_SHAPING,
    )
    .expect("a roll design");
    assert_relative_eq!(stabilizer.attitude.roll_gains.p, roll_p);
    let yaw_shaping = LoopShapingConfig {
        cancel_lag: false,
        ..COPTER_LOOP_SHAPING
    };
    let heading_p = design_angle_p(
        &model(2),
        stabilizer.body_rate.yaw_gains,
        CopterStabilizerConfig::default().yaw.gains,
        filters,
        &yaw_shaping,
    )
    .expect("a heading design");
    assert_relative_eq!(stabilizer.yaw.gains.p, heading_p);
    check!(heading_p != CopterStabilizerConfig::default().yaw.gains.p);
}

/// Every estimate is a config the stabilizer takes, with a hover thrust guidance takes.
#[test]
fn estimates_are_valid_configs() {
    let (alia_inputs, alia_config) = alia250();
    let rows = [
        ("quad_x", estimated(&quad_x())),
        ("quail_x4", estimated(&quail_x4())),
        (
            "alia",
            estimate(&alia_inputs, &alia_config).expect("a design"),
        ),
    ];
    for (row, estimate) in rows {
        check!(estimate.stabilizer.validate() == Ok(()), "{row}");
        check!(
            estimate.hover_thrust > 0.0 && estimate.hover_thrust < 1.0,
            "{row}"
        );
    }
}

/// A design that finds nothing names its loop: the Alia's rate loop backed off to half leaves
/// no angle P that keeps the angle margin (#406).
#[test]
fn a_failed_design_names_its_loop() {
    let (inputs, config) = alia250();
    let refused = estimate(
        &inputs,
        &InitialConfig {
            gain_back_off: 0.5,
            ..config
        },
    );
    check!(
        matches!(
            refused,
            Err(InitialError::Design {
                target: TunedLoop::Roll | TunedLoop::Pitch,
                error: DesignError::AngleUnstable,
            })
        ),
        "{refused:?}"
    );
    let message = refused.map(|_| ()).unwrap_err().to_string();
    check!(
        message.starts_with("no design for the Roll loop: ")
            || message.starts_with("no design for the Pitch loop: "),
        "{message}"
    );
}
