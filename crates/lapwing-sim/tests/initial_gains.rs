//! Core's initial gains ([`lapwing::tuning::initial::estimate`]) on each sim copter, from the
//! inputs a builder would measure on it, its inertia and yaw torque included: the physics they
//! predict against the identify probe's fit, the gains against the autotuned ones, and the steps
//! and hover they fly.
//!
//! The estimates run on the default margin (15 ms of assumed latency, no back-off) and the
//! prop-size gyro low-pass. Each band is a measurement with its margin beside it (#406).
//!
//! The same estimates from a builder's easy inputs (weighed parts, the prop's diameter) are
//! held to the specs at the ends of those inputs' error band: the inertia the parts read and
//! the yaw torque the prop fit's spread allows (#995).

mod common;

use assert2::check;
use lapwing::Vec3;
use lapwing::stabilizers::copter::TunedLoop;
use lapwing::tuning::autotune::{COPTER_IDENTIFY, COPTER_YAW_RATE_TEST_STEP};
use lapwing::tuning::initial::{
    AirframeInputs, DEFAULT_LEAST_YAW_TORQUE_PER_DIAMETER, DEFAULT_YAW_TORQUE_PER_DIAMETER,
    Inertia, InitialConfig, InitialError, InitialEstimate, MaxThrust, YawTorque, estimate,
};
use lapwing::tuning::{Measurement, ProbeConfig, ProbeStatus, RateModel};
use lapwing_sim::airframes::{self, Airframe};
use lapwing_sim::{Gust, Wind};

use common::robustness::{Set, perturbations};
use common::{
    CALM_ALTITUDE_M, CALM_ANGLE_DEG, CALM_HORIZONTAL_M, HOVER_ALTITUDE_M, HOVER_SETTLE_S, Plant,
    large, spec,
};

/// The airframes an estimate is held to: the sim autotune's three, Quail X4 (its design
/// search), and the Alia 250's hover (the large-copter plan's autotune).
fn airframes() -> [(&'static str, Airframe); 5] {
    [
        ("quad_x", airframes::quad_x()),
        ("heavy_quad", airframes::heavy_quad()),
        ("racer", airframes::racer()),
        ("quail_x4", airframes::quail_x4()),
        ("alia250_hover", airframes::alia250_hover()),
    ]
}

/// What a builder measures on `airframe`, on its mixer: its mass, size, thrust, lag, and props,
/// and the inertia and yaw torque the sim flies (measured, as a bench would).
fn inputs(airframe: &Airframe) -> (AirframeInputs, InitialConfig) {
    let model = airframe.model;
    let inputs = AirframeInputs {
        mass_kg: model.mass_kg,
        // The sim's arm is the motors' distance from each axis: the diagonal over 2√2.
        diagonal_m: model.moment_arm_m * 2.0 * core::f32::consts::SQRT_2,
        thrust: MaxThrust::PerMotorN(model.max_thrust_n),
        thrust_exponent: model.thrust_exponent,
        motor_time_constant_s: model.motor_time_constant_s,
        prop_diameter_m: airframe.prop_diameter_m,
        inertia: Inertia::Measured(model.inertia_kgm2),
        yaw_torque: YawTorque::PerThrustM(model.yaw_torque_per_thrust_m),
    };
    let config = InitialConfig {
        mixer: airframe.mixer.config(),
        ..InitialConfig::default()
    };
    (inputs, config)
}

fn estimated(airframe: &Airframe) -> InitialEstimate {
    let (inputs, config) = inputs(airframe);
    estimate(&inputs, &config).expect("a design")
}

/// `airframe` flying its estimate: the stabilizer config and the hover thrust.
fn on_estimate(airframe: &Airframe) -> Airframe {
    flying(airframe, &estimated(airframe))
}

/// `airframe` flying `estimate`.
fn flying(airframe: &Airframe, estimate: &InitialEstimate) -> Airframe {
    let mut flown = *airframe;
    flown.stabilizer = estimate.stabilizer;
    flown.guidance.altitude.hover_thrust = estimate.hover_thrust;
    flown
}

/// What a builder gets for `airframe` without a pendulum or a thrust stand: the inertia the
/// weighed parts read, `inertia_share` of the true one on each axis, and with `yaw_read`, the
/// yaw torque from the prop's diameter, read `yaw_read` times the true one (`None`: measured).
/// The fit's spread keeps its share of the read, so the heading is designed as from the
/// defaults.
fn easy_inputs(
    airframe: &Airframe,
    inertia_share: Vec3,
    yaw_read: Option<f32>,
) -> (AirframeInputs, InitialConfig) {
    let (mut inputs, mut config) = inputs(airframe);
    let model = airframe.model;
    inputs.inertia = Inertia::Measured(model.inertia_kgm2.component_mul(&inertia_share));
    if let Some(read) = yaw_read {
        inputs.yaw_torque = YawTorque::FromPropDiameter;
        config.yaw_torque_per_diameter =
            read * model.yaw_torque_per_thrust_m / airframe.prop_diameter_m;
        config.least_yaw_torque_per_diameter = config.yaw_torque_per_diameter
            * DEFAULT_LEAST_YAW_TORQUE_PER_DIAMETER
            / DEFAULT_YAW_TORQUE_PER_DIAMETER;
    }
    (inputs, config)
}

/// `airframe` on `set`'s perturbations, in calm air.
fn plant(airframe: &Airframe, set: Set) -> Plant {
    Plant {
        airframe: *airframe,
        wind: Wind::default(),
        perturbations: perturbations(set, airframe),
    }
}

/// How far the predicted acceleration per unit moment and lag may sit from the probe's fit,
/// as a share of the fit: 3.5% measured at worst (`quail_x4` yaw), so 5% (#406).
const MAX_MODEL_ERROR: f32 = 0.05;

/// The physics predicts what the identify probe fits on each axis: the acceleration per unit
/// moment and the motor lag.
#[test]
fn predicts_the_model_the_probe_fits() {
    let axes = [
        (0, TunedLoop::RollRate),
        (1, TunedLoop::PitchRate),
        (2, TunedLoop::YawRate),
    ];
    for (name, airframe) in airframes() {
        let steps = estimated(&airframe).steps;
        for (axis, target) in axes {
            let row = format!("{name} {target:?}");
            let fit = identified(&Plant::clean(airframe), target).expect("a fit");
            let fit_accel = fit.accel_radps2().expect("a lag");
            let fit_lag_s = fit.lag_s().expect("a lag");
            let accel_error = steps.accel_radps2[axis] / fit_accel - 1.0;
            let lag_error = airframe.model.motor_time_constant_s / fit_lag_s - 1.0;
            check!(accel_error.abs() < MAX_MODEL_ERROR, "{row}: {accel_error}");
            check!(lag_error.abs() < MAX_MODEL_ERROR, "{row}: {lag_error}");
        }
    }
}

fn identified(plant: &Plant, target: TunedLoop) -> Option<RateModel> {
    match common::probe(plant, target, ProbeConfig::Identify(COPTER_IDENTIFY), 12.0) {
        Some(ProbeStatus::Done(Measurement::Identify(model))) => Some(model),
        _ => None,
    }
}

/// Least roll and pitch rate P of an estimate as a share of the autotuned one: 0.160 measured
/// (`racer`), so 0.12 (#406). Under it the estimate wallows past what its margin buys.
const MIN_RATE_P_SHARE: f32 = 0.12;

/// Most angle P: the design's ceiling (`COPTER_ANGLE_P_MAX`), 9, where the autotune also lands
/// on `quad_x`, `racer`, and `quail_x4`.
const MAX_ANGLE_P: f32 = 9.0;

/// The estimate errs low against the autotuned gains (#347, #366, #351, #956): roll and pitch
/// rate P and D at or under them, P above [`MIN_RATE_P_SHARE`] of them, angle P at most
/// [`MAX_ANGLE_P`]. Measured: P 0.16–0.31× on the small copters and 0.92–0.94× on the Alia, D
/// 0.28–0.44×.
#[test]
fn estimates_fall_under_the_autotuned_gains() {
    for (name, airframe) in airframes() {
        let estimate = estimated(&airframe).stabilizer;
        let tuned = airframe.stabilizer;
        let rows = [
            (
                "roll",
                tuned.body_rate.roll_gains,
                estimate.body_rate.roll_gains,
            ),
            (
                "pitch",
                tuned.body_rate.pitch_gains,
                estimate.body_rate.pitch_gains,
            ),
        ];
        for (axis, tuned, estimate) in rows {
            let row = format!("{name} {axis}: estimate {estimate:?}, tuned {tuned:?}");
            let p_share = estimate.p / tuned.p;
            check!(p_share <= 1.0, "{row}");
            check!(p_share >= MIN_RATE_P_SHARE, "{row}");
            check!(estimate.d <= tuned.d, "{row}");
        }
        for angle in [estimate.attitude.roll_gains, estimate.attitude.pitch_gains] {
            check!(angle.p <= MAX_ANGLE_P, "{name}: {angle:?}");
        }
    }
}

/// Longest roll and pitch rate rise on an estimate, in s. The spec's 0.14 s (PX4's
/// `MC_AT_RISE_TIME`) is out of reach behind the margin, which trades rise for a first hover on
/// the sluggish side: 0.184 s measured (`quail_x4`), so 0.20 s (#406).
const MAX_ESTIMATE_RATE_RISE_S: f32 = 0.20;

/// Each small copter's estimate meets the step spec on roll, pitch, and heading and their
/// rates, the rate rise relaxed to [`MAX_ESTIMATE_RATE_RISE_S`], clean and with 10 ms of
/// delay. Yaw rate: [`small_copters_hold_yaw_steps_on_their_estimates`].
#[test]
fn small_copters_meet_the_step_spec_on_their_estimates() {
    let loops = spec::ALL
        .into_iter()
        .filter(|target| *target != TunedLoop::YawRate);
    for (name, airframe) in airframes() {
        if estimated(&airframe).steps.large {
            continue;
        }
        for set in [Set::Clean, Set::Delay10Ms] {
            let plant = plant(&on_estimate(&airframe), set);
            for target in loops.clone() {
                let max_rise_s = matches!(target, TunedLoop::RollRate | TunedLoop::PitchRate)
                    .then_some(MAX_ESTIMATE_RATE_RISE_S);
                let plan = spec::plan(target);
                for step in [plan.step, plan.step.reversed()] {
                    let row = format!("{name} {set:?} {target:?} {}", step.amplitude);
                    let m = spec::respond(&plant, target, step).expect("a measurement");
                    let missed = spec::missed_bands(target, &m, plan.max_saturated_s, max_rise_s);
                    check!(missed.is_empty(), "{row}: {missed:?} in {m:?}");
                }
            }
        }
    }
}

/// Longest yaw rate rise on an estimate, on the 1 s yaw step, in s: 0.280 s measured
/// (`quail_x4`), so 0.30 s (#406). The spec's 0.25 s search step is too short for it.
const MAX_ESTIMATE_YAW_RISE_S: f32 = 0.30;

/// Each small copter's yaw rate on its estimate meets the spec's overshoot, bounce-back, clip,
/// and settling on the 1 s yaw step, rising within [`MAX_ESTIMATE_YAW_RISE_S`], clean and with
/// 10 ms of delay.
#[test]
fn small_copters_hold_yaw_steps_on_their_estimates() {
    let target = TunedLoop::YawRate;
    let step = COPTER_YAW_RATE_TEST_STEP;
    for (name, airframe) in airframes() {
        if estimated(&airframe).steps.large {
            continue;
        }
        for set in [Set::Clean, Set::Delay10Ms] {
            let plant = plant(&on_estimate(&airframe), set);
            for step in [step, step.reversed()] {
                let row = format!("{name} {set:?} {}", step.amplitude);
                let m = spec::respond(&plant, target, step).expect("a measurement");
                let missed = spec::missed_bands(
                    target,
                    &m,
                    spec::plan(target).max_saturated_s,
                    Some(MAX_ESTIMATE_YAW_RISE_S),
                );
                check!(missed.is_empty(), "{row}: {missed:?} in {m:?}");
            }
        }
    }
}

/// The Alia 250's estimate meets the large-copter steps on roll and pitch and their rates,
/// clean and with 10 ms of delay.
#[test]
fn a_large_copter_meets_its_steps_on_its_estimate() {
    let airframe = airframes::alia250_hover();
    check!(estimated(&airframe).steps.large);
    let loops = [
        TunedLoop::RollRate,
        TunedLoop::PitchRate,
        TunedLoop::Roll,
        TunedLoop::Pitch,
    ];
    check_large_steps(&on_estimate(&airframe), &loops);
}

/// The Alia 250's yaw and heading on its estimate: yaw rate P comes out 1.38× its hand tune,
/// and the yaw moment clips for 0.30–0.32 s of its 0.2 s allowance, heading for 1.27–1.37 s of
/// 1.0 s (#980).
#[test]
#[ignore = "the Alia's estimated yaw clips past the large-copter allowance (#980)"]
fn a_large_copter_holds_yaw_on_its_estimate() {
    check_large_steps(
        &on_estimate(&airframes::alia250_hover()),
        &[TunedLoop::YawRate, TunedLoop::Heading],
    );
}

/// Each of `loops` on `flown`, an airframe on an estimate, both ways, against the large-copter
/// steps.
fn check_large_steps(flown: &Airframe, loops: &[TunedLoop]) {
    for set in [Set::Clean, Set::Delay10Ms] {
        let plant = plant(flown, set);
        for &target in loops {
            let (step, max_saturated_s) = large::step(target);
            for step in [step, step.reversed()] {
                let row = format!("{set:?} {target:?} {}", step.amplitude);
                let m = spec::respond_within(&plant, target, step, 2.0 * step.duration_s + 5.0)
                    .expect("a measurement");
                let missed = spec::missed_bands(target, &m, max_saturated_s, None);
                check!(missed.is_empty(), "{row}: {missed:?} in {m:?}");
            }
        }
    }
}

/// How far from its hover point an estimate may end 27 s after a 2 s, 5 m/s gust, in m: 0.033 m
/// measured at worst (the Alia), so 0.1 m (#406).
const GUST_RETURN_M: f32 = 0.1;

/// Each airframe hovers on its estimate: a 10 s calm hold within the hover bands, and back over
/// its point after a 5 m/s gust.
#[test]
fn each_airframe_hovers_on_its_estimate() {
    for (name, airframe) in airframes() {
        check_hovers(name, on_estimate(&airframe));
    }
}

/// `flown`, an airframe on an estimate, holds a 10 s calm hover within the hover bands and
/// returns over its point after a 5 m/s gust.
fn check_hovers(name: &str, flown: Airframe) {
    let plant = Plant::clean(flown);
    let mut flight_loop = common::hover(&plant);
    check!(flight_loop.commander().is_complete(), "{name}");
    let (mut altitude_m, mut horizontal_m, mut tilt_deg) = (0f32, 0f32, 0f32);
    common::fly(&mut flight_loop, 10.0, |flight_loop, _| {
        let state = flight_loop.state();
        altitude_m = altitude_m.max((state.position_m.z - HOVER_ALTITUDE_M).abs());
        horizontal_m = horizontal_m.max(state.position_m.xy().norm());
        let (roll, pitch, _) = lapwing::euler_angles(&state.attitude);
        tilt_deg = tilt_deg.max(roll.abs().max(pitch.abs()).to_degrees());
    });
    check!(altitude_m < CALM_ALTITUDE_M, "{name}: {altitude_m}");
    check!(horizontal_m < CALM_HORIZONTAL_M, "{name}: {horizontal_m}");
    check!(tilt_deg < CALM_ANGLE_DEG, "{name}: {tilt_deg}");

    let gusty = Plant {
        wind: Wind {
            steady_mps: Vec3::zeros(),
            gust: Some(Gust {
                start_s: HOVER_SETTLE_S + 1.0,
                duration_s: 2.0,
                peak_mps: Vec3::new(0.0, 5.0, 0.0),
            }),
        },
        ..plant
    };
    let mut flight_loop = common::hover(&gusty);
    let mut end_m = f32::NAN;
    common::fly(&mut flight_loop, 30.0, |flight_loop, _| {
        end_m = flight_loop.state().position_m.xy().norm();
    });
    check!(end_m < GUST_RETURN_M, "{name}: {end_m}");
}

/// The low end of the weighed parts' inertia, as shares of the true one (roll, pitch, yaw): what
/// they read on the Quail X4 against a 34-part sum of its parts' shapes
/// (`docs/tuning/copter-initial-gains.md#weighing-the-parts`, #995). The parts are points, so the
/// model reads at most the true inertia, the band's high end.
const PARTS_LOW_SHARE: Vec3 = Vec3::new(0.899, 0.891, 0.983);

/// The most yaw torque per thrust over prop diameter among the props behind
/// [`DEFAULT_YAW_TORQUE_PER_DIAMETER`] (the UIUC fit's range 0.0430–0.0910,
/// `docs/tuning/copter-initial-gains.md#yaw-torque-from-prop-size`).
const MOST_YAW_TORQUE_PER_DIAMETER: f32 = 0.0910;

/// The prop fit's yaw torque over a prop's, at the fit's two ends: 0.82× (a prop with the most
/// drag) to 1.73× (the least).
fn yaw_reads() -> [f32; 2] {
    [
        DEFAULT_YAW_TORQUE_PER_DIAMETER / MOST_YAW_TORQUE_PER_DIAMETER,
        DEFAULT_YAW_TORQUE_PER_DIAMETER / DEFAULT_LEAST_YAW_TORQUE_PER_DIAMETER,
    ]
}

/// Longest yaw rate rise, on the 1 s yaw step, of an estimate whose yaw torque comes from the
/// prop's diameter, in s: 0.636 s measured (`quail_x4` at the parts' low end, the yaw torque
/// read 1.73× high), plus 0.11 s (about 18%), so 0.75 s (#995). A yaw torque read high is a low yaw rate P, the sluggish
/// side the estimate errs to; the spec's 0.2 s (PX4) is out of reach of the margin at any read.
const MAX_PROP_SIZE_YAW_RISE_S: f32 = 0.75;

/// Each small copter's estimate from the easy inputs, at the ends of their error band (the
/// parts' inertia from its low end to the truth, the prop's yaw torque from 0.82× to 1.73× its
/// own, and the low end with a measured yaw torque), meets the step spec as the estimates from
/// measurements do (the yaw rise within [`MAX_PROP_SIZE_YAW_RISE_S`] when from the prop), clean
/// and with 10 ms of delay, and hovers.
#[test]
fn small_copters_meet_the_specs_across_the_easy_inputs_band() {
    let mut corners = vec![(PARTS_LOW_SHARE, None)];
    for share in [PARTS_LOW_SHARE, Vec3::repeat(1.0)] {
        for read in yaw_reads() {
            corners.push((share, Some(read)));
        }
    }
    for (name, airframe) in airframes() {
        if estimated(&airframe).steps.large {
            continue;
        }
        for &(share, yaw_read) in &corners {
            let (inputs, config) = easy_inputs(&airframe, share, yaw_read);
            let estimate = estimate(&inputs, &config).expect("a design");
            let flown = flying(&airframe, &estimate);
            let row = format!("{name} inertia {share:?} yaw read {yaw_read:?}");
            let max_yaw_rise_s = if yaw_read.is_some() {
                MAX_PROP_SIZE_YAW_RISE_S
            } else {
                MAX_ESTIMATE_YAW_RISE_S
            };
            check_small_steps(&row, &flown, max_yaw_rise_s);
            check_hovers(&row, flown);
        }
    }
}

/// Every copter loop on `flown`, a small copter on an estimate, both ways, clean and with 10 ms
/// of delay: the spec with the rate rise relaxed to [`MAX_ESTIMATE_RATE_RISE_S`], and yaw rate
/// on the 1 s yaw step rising within `max_yaw_rise_s`.
fn check_small_steps(row: &str, flown: &Airframe, max_yaw_rise_s: f32) {
    for set in [Set::Clean, Set::Delay10Ms] {
        let plant = plant(flown, set);
        for target in spec::ALL {
            let plan = spec::plan(target);
            let (step, max_rise_s) = match target {
                TunedLoop::YawRate => (COPTER_YAW_RATE_TEST_STEP, Some(max_yaw_rise_s)),
                TunedLoop::RollRate | TunedLoop::PitchRate => {
                    (plan.step, Some(MAX_ESTIMATE_RATE_RISE_S))
                }
                _ => (plan.step, None),
            };
            for step in [step, step.reversed()] {
                let at = format!("{row} {set:?} {target:?} {}", step.amplitude);
                let m = spec::respond(&plant, target, step).expect("a measurement");
                let missed = spec::missed_bands(target, &m, plan.max_saturated_s, max_rise_s);
                check!(missed.is_empty(), "{at}: {missed:?} in {m:?}");
            }
        }
    }
}

/// The Alia 250's estimate from its weighed parts, at the band's two ends, meets the
/// large-copter steps on roll and pitch and their rates, clean and with 10 ms of delay, and
/// hovers, on its measured yaw torque. From its rotors' diameter the heading has no design: its
/// 0.39 m of yaw torque per thrust is rotor drag and 3° of toe, which no prop fit covers, and
/// the weakest yaw the fit allows leaves even the least heading P short of its margin.
#[test]
fn a_large_copter_meets_its_steps_across_the_parts_band() {
    let airframe = airframes::alia250_hover();
    let loops = [
        TunedLoop::RollRate,
        TunedLoop::PitchRate,
        TunedLoop::Roll,
        TunedLoop::Pitch,
    ];
    for share in [PARTS_LOW_SHARE, Vec3::repeat(1.0)] {
        let (inputs, config) = easy_inputs(&airframe, share, None);
        let estimate = estimate(&inputs, &config).expect("a design");
        let flown = flying(&airframe, &estimate);
        check_large_steps(&flown, &loops);
        check_hovers(&format!("alia250_hover {share:?}"), flown);
    }
    let (inputs, config) = easy_inputs(&airframe, PARTS_LOW_SHARE, Some(1.0));
    let refused = estimate(&inputs, &config);
    check!(
        matches!(
            refused,
            Err(InitialError::Design {
                target: TunedLoop::Heading,
                ..
            })
        ),
        "{refused:?}"
    );
}
