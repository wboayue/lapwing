//! Rate-axis identification (#516) through `CopterStabilizer`'s probe host, and the gains
//! loop shaping designs from it (#517): excited on the roll and pitch rate loops, each copter
//! airframe's fitted model matches its own motor lag and the actuator delay from the low and
//! high starts alike, and the designed gains meet the step spec on the same plant.

mod common;

use std::ops::Range;

use assert2::check;
use lapwing::controllers::GyroFilters;
use lapwing::estimation::synthetic::{DEFAULT_GYRO_NOISE_RADPS, SensorModel, SensorModelConfig};
use lapwing::guidance::copter::{CopterGuidance, CopterGuidanceConfig};
use lapwing::stabilizers::copter::{CopterStabilizer, CopterStabilizerConfig, TunedLoop};
use lapwing::tuning::autotune::{COPTER_IDENTIFY, COPTER_LOOP_SHAPING};
use lapwing::tuning::{
    IdentifyAbort, Measurement, ProbeAbort, ProbeConfig, ProbeStatus, RateModel, design_angle_p,
    design_rate,
};
use lapwing::{FlightLoop, FlyOn, Sensed};
use lapwing_sim::airframes::{self, Airframe};
use lapwing_sim::{Perturbations, Wind};

use common::board;
use common::robustness::{Set, Start, notch_for, perturbations, starting};
use common::{ArmThenHover, Plant, spec};

/// Most the fitted lag may miss the model's motor lag, as a share of it: measured within 0.6%
/// (#516), so 5% leaves about 8× margin.
const LAG_SHARE: f32 = 0.05;

/// Simulated seconds a probe may run: the excitation's 3 s plus margin.
const TIMEOUT_S: f32 = 5.0;

/// (set, delays it may fit, in ticks): the actuator delay's ticks plus the zero-order hold's
/// one; 25 ms is 6.25 ticks, so 6 or 7, and 10 ms 2.5, so 2 or 3 (`heavy_quad`'s low-start
/// roll fit reads 2 at angle D 0.1, every other row 3, #1004).
const SETS: [(Set, &[usize]); 3] = [
    (Set::Clean, &[1]),
    (Set::Delay10Ms, &[2, 3]),
    (Set::Delay25Ms, &[6, 7]),
];

/// How a probe whose window clips and lost its motor lag ends.
const SATURATED: ProbeStatus = ProbeStatus::Aborted(ProbeAbort::Identify(IdentifyAbort::Saturated));

/// Most times a start is lowered: past any row's count.
const MAX_LOWERED: usize = 8;

/// Each airframe's least squares reads its own motor lag and the actuator delay, with no gyro
/// noise, from the first window but on two rows: `racer`'s high starts ring at the moment's
/// limit there and leave over 0.0005 rad/s a tick, so its 15 ms lag isn't trusted and the probe
/// aborts. Those starts are lowered as the autotune's design stage lowers them, by the
/// exact count, and then fit within the same bands.
#[test]
fn fits_each_airframes_motor_lag_and_delay() {
    let airframes = [
        ("quad_x", airframes::quad_x()),
        ("heavy_quad", airframes::heavy_quad()),
        ("racer", airframes::racer()),
    ];
    for (name, airframe) in airframes {
        let lag_s = airframe.model.motor_time_constant_s;
        for (set, delays) in SETS {
            for start in [Start::Low, Start::High] {
                let mut plant = Plant {
                    airframe: starting(airframe, start),
                    wind: Wind::default(),
                    perturbations: perturbations(set, &airframe),
                };
                for target in [TunedLoop::RollRate, TunedLoop::PitchRate] {
                    let row = format!("{name} {set:?} {start:?} {target:?}");
                    let probe = |plant: &Plant| {
                        let config = ProbeConfig::Identify(COPTER_IDENTIFY);
                        common::probe(plant, target, config, TIMEOUT_S)
                    };
                    let mut status = probe(&plant);
                    let mut lowered = 0;
                    while status == Some(SATURATED) && lowered < MAX_LOWERED {
                        let gains = target.gains_mut(&mut plant.airframe.stabilizer);
                        *gains = common::lowered(*gains, 1);
                        lowered += 1;
                        status = probe(&plant);
                    }
                    let expected = match (name, set, start, target) {
                        ("racer", Set::Delay10Ms, Start::High, TunedLoop::RollRate) => 4,
                        ("racer", Set::Delay25Ms, Start::High, TunedLoop::PitchRate) => 2,
                        _ => 0,
                    };
                    check!(lowered == expected, "{row}: starts lowered");
                    let Some(ProbeStatus::Done(Measurement::Identify(model))) = status else {
                        check!(false, "{row}: {status:?}");
                        continue;
                    };
                    check!(delays.contains(&model.delay_ticks), "{row}: {model:?}");
                    let fitted_s = model.lag_s().unwrap_or(f32::NAN);
                    check!(
                        (fitted_s - lag_s).abs() <= LAG_SHARE * lag_s,
                        "{row}: lag {fitted_s} s against {lag_s} s"
                    );
                }
            }
        }
    }
}

/// Simulated seconds a probe of a noisy window may run: its extension's 8 s plus margin.
const NOISY_TIMEOUT_S: f32 = 10.0;

/// Under the robustness rows' gyro noise, with the gyro notch at its tone, the fit reads the
/// actuator delay within a tick of the quiet least squares' (1 tick clean, 3 at 10 ms), on roll
/// and pitch, every copter airframe, from the low start, over noise seeds 1–5. The per-tick fit
/// read `quad_x`'s 10 ms as 1 tick on 2 of 10 fits, and before #603 every noisy fit read 1.
#[test]
fn fits_the_delay_through_gyro_noise() {
    let airframes = [
        ("quad_x", airframes::quad_x()),
        ("heavy_quad", airframes::heavy_quad()),
        ("racer", airframes::racer()),
    ];
    let sets: [(Set, usize); 2] = [(Set::Noise, 1), (Set::DelayNoise, 3)];
    for (name, airframe) in airframes {
        for (set, quiet_ticks) in sets {
            for seed in 1..=5 {
                let mut perturbations = perturbations(set, &airframe);
                perturbations.gyro.seed = seed;
                let mut tuned = starting(airframe, Start::Low);
                tuned.stabilizer.gyro_notch = notch_for(&perturbations);
                let plant = Plant {
                    airframe: tuned,
                    wind: Wind::default(),
                    perturbations,
                };
                for target in [TunedLoop::RollRate, TunedLoop::PitchRate] {
                    let row = format!("{name} {set:?} seed {seed} {target:?}");
                    let config = ProbeConfig::Identify(COPTER_IDENTIFY);
                    let status = common::probe(&plant, target, config, NOISY_TIMEOUT_S);
                    let Some(ProbeStatus::Done(Measurement::Identify(model))) = status else {
                        check!(false, "{row}: {status:?}");
                        continue;
                    };
                    check!(
                        model.delay_ticks.abs_diff(quiet_ticks) <= 1,
                        "{row}: {model:?}"
                    );
                }
            }
        }
    }
}

/// `target`'s fitted model on `plant`, through the probe.
fn identified(plant: &Plant, target: TunedLoop) -> RateModel {
    let config = ProbeConfig::Identify(COPTER_IDENTIFY);
    match common::probe(plant, target, config, TIMEOUT_S) {
        Some(ProbeStatus::Done(Measurement::Identify(model))) => model,
        other => panic!("{target:?}: {other:?}"),
    }
}

/// Roll and pitch rate and angle gains designed from each axis's fit (`COPTER_LOOP_SHAPING`)
/// meet the step spec (`spec::misses`, ArduPilot's and PX4's autotune targets) on the plant they
/// were fitted on: every copter airframe, clean and with 10 and 25 ms of delay, from the low
/// start.
#[test]
fn designed_gains_meet_the_spec() {
    let airframes = [
        ("quad_x", airframes::quad_x()),
        ("heavy_quad", airframes::heavy_quad()),
        ("racer", airframes::racer()),
    ];
    for (name, airframe) in airframes {
        for (set, _) in SETS {
            let row = format!("{name} {set:?}");
            let plant = Plant {
                airframe: starting(airframe, Start::Low),
                wind: Wind::default(),
                perturbations: perturbations(set, &airframe),
            };
            let mut config = plant.airframe.stabilizer;
            let loops = [
                (TunedLoop::RollRate, TunedLoop::Roll),
                (TunedLoop::PitchRate, TunedLoop::Pitch),
            ];
            for (rate_loop, angle_loop) in loops {
                let model = identified(&plant, rate_loop);
                let start = rate_loop.gains(&config);
                let gyro_hz = config.gyro_cutoff_hz;
                let rate = design_rate(
                    &model,
                    start,
                    GyroFilters::low_pass(gyro_hz),
                    &COPTER_LOOP_SHAPING,
                )
                .expect("rate gains");
                *rate_loop.gains_mut(&mut config) = rate;
                let angle = angle_loop.gains(&config);
                let p = design_angle_p(
                    &model,
                    rate,
                    angle,
                    GyroFilters::low_pass(gyro_hz),
                    &COPTER_LOOP_SHAPING,
                )
                .expect("angle P");
                angle_loop.gains_mut(&mut config).p = p;
            }
            let tuned = Plant {
                airframe: Airframe {
                    stabilizer: config,
                    ..airframe
                },
                ..plant
            };
            let misses = spec::misses(&tuned, &spec::TUNED);
            check!(misses.is_empty(), "{row}: {misses:#?}");
        }
    }
}

/// Most a fit on a slow host may lower the designed rate P, as a share of the nominal design:
/// with the physics 12% ahead of the ticks it came out 5–13% lower (#524), so 15% leaves a
/// point or two.
const SLOW_HOST_P_SHARE: f32 = 0.15;

/// Physics per tick on RealFlight at about 223 Hz under the 250 Hz loop (#524).
const SLOW_HOST_TIME_SCALE: f32 = 1.12;

/// A fit on a host ticking slower than the loop's rate (every tick still passes the nominal
/// `dt`) designs a rate P no higher than on a host that keeps time, and at most
/// [`SLOW_HOST_P_SHARE`] lower: a slow host only makes the design cautious, so autotune fits
/// through it (#524). Every copter airframe, clean and with 10 ms of delay.
#[test]
fn a_fit_on_a_slow_host_designs_a_cautious_rate_p() {
    let airframes = [
        ("quad_x", airframes::quad_x()),
        ("heavy_quad", airframes::heavy_quad()),
        ("racer", airframes::racer()),
    ];
    for (name, airframe) in airframes {
        for set in [Set::Clean, Set::Delay10Ms] {
            let row = format!("{name} {set:?}");
            let plant = Plant {
                airframe: starting(airframe, Start::Low),
                wind: Wind::default(),
                perturbations: perturbations(set, &airframe),
            };
            let slow = Plant {
                perturbations: Perturbations {
                    time_scale: SLOW_HOST_TIME_SCALE,
                    ..plant.perturbations
                },
                ..plant
            };
            let start = TunedLoop::RollRate.gains(&plant.airframe.stabilizer);
            let designed_p = |plant: &Plant| {
                let model = identified(plant, TunedLoop::RollRate);
                design_rate(
                    &model,
                    start,
                    plant.airframe.stabilizer.gyro_filters_on(0),
                    &COPTER_LOOP_SHAPING,
                )
                .expect("rate gains")
                .p
            };
            let (nominal_p, slow_p) = (designed_p(&plant), designed_p(&slow));
            check!(slow_p <= nominal_p, "{row}: {slow_p} against {nominal_p}");
            check!(
                slow_p >= (1.0 - SLOW_HOST_P_SHARE) * nominal_p,
                "{row}: {slow_p} against {nominal_p}"
            );
        }
    }
}

/// Seconds the board-wired copter flies before its first probe: alignment, arming, the climb,
/// and the hover settling.
const BOARD_SETTLE_S: f32 = 20.0;

/// Angle D the board flew #306's HIL runs on, core's default then: at it all 40 fits over seeds
/// 0–19 read 3 ticks at 0.01 rad/s of gyro noise (#1004).
const HIL_ANGLE_D: f32 = 1.0;

/// As the board flew under `hil` (#306): core's default configs (rate P 0.15) but angle D
/// [`HIL_ANGLE_D`], on the `FusionNav` estimate from synthesized sensors with their default
/// 0.01 rad/s of gyro noise, on QuadCopterX shaped as RealFlight's fits (3 ticks of delay). At
/// that start the excitation moves the axis less than the noise does: the least squares leaves
/// most of the rate's change unexplained and read every one of these fits as 1 tick. Such a
/// window reads noisy, so every roll and pitch rate fit reads the plant's delay within a tick,
/// over seeds 0–4.
#[test]
fn the_board_at_hils_gains_reads_the_delay_through_gyro_noise() {
    let mut stabilizer = CopterStabilizerConfig::default();
    stabilizer.attitude.roll_gains.d = HIL_ANGLE_D;
    stabilizer.attitude.pitch_gains.d = HIL_ANGLE_D;
    check_board_reads_the_delay(stabilizer, DEFAULT_GYRO_NOISE_RADPS, 0..5);
}

/// The same board on core's defaults, angle D 0.1 included, at gyro noise from 0.0035 rad/s
/// to the default 0.01: with less angle D damping the hover, the excitation lifts the axis
/// only a little over the noise. The least squares' 1% tie took 1 tick for 3 on 4, 4, and 2
/// of these 40 fits at the three levels: 3 s windows leaving 0.68–0.75 of the rate's change
/// unexplained, and at 0.01 rad/s 8 s ones leaving 0.74. A window past 0.55 is excited longer,
/// and one past 0.68 reads noisy, so every fit reads the delay within a tick: 2 and 3 ticks are
/// the same model on this plant, whose 3 ms lag puts a small tail on the fourth (#1038).
#[test]
fn the_board_at_its_defaults_reads_the_delay_through_gyro_noise() {
    for gyro_noise_radps in [0.0035, 0.005, DEFAULT_GYRO_NOISE_RADPS] {
        check_board_reads_the_delay(CopterStabilizerConfig::default(), gyro_noise_radps, 0..20);
    }
}

/// Every roll and pitch rate fit of the board-wired, RealFlight-shaped QuadCopterX on
/// `stabilizer`, its gyro reading `gyro_noise_radps` of noise (RMS), reads its 3 ticks of delay
/// within a tick, on each of `seeds`.
fn check_board_reads_the_delay(
    stabilizer: CopterStabilizerConfig,
    gyro_noise_radps: f32,
    seeds: Range<u64>,
) {
    let plant_ticks = 3;
    board_rate_fits(stabilizer, gyro_noise_radps, seeds, |row, model| {
        check!(
            model.delay_ticks.abs_diff(plant_ticks) <= 1,
            "{row}: {model:?}"
        );
    });
}

/// Longest motor lag, in s, the noise-free board may read for the plant's
/// [`board::REALFLIGHT_MOTOR_LAG_S`]: its fits read 3.5–6.2 ms over seeds 0–19; a lag its moment
/// weights cancel read 51 ms to 33 s (#1039).
const NOISE_FREE_MAX_LAG_S: f32 = 0.010;

/// The plant's roll and pitch angular acceleration per unit moment, in rad/s², as the board's
/// fits read it through gyro noise (#1039), and the share either way a noise-free fit may read:
/// those read 31.7–32.0.
const PLANT_ACCEL_RADPS2: f32 = 31.0;
const PLANT_ACCEL_SHARE: f32 = 0.1;

/// The board on core's defaults with no gyro noise, as RealFlight's SITL flies the true state,
/// reads the RealFlight-shaped QuadCopterX's 3 ms lag, 3 ticks of delay, and acceleration on
/// every roll and pitch rate fit over seeds 0–4. Its first windows are quiet, and the least
/// squares there reads the lag as a long one its moment weights cancel (the drag above the CG
/// is a torque it has no term for), so those windows take the integrated fit.
#[test]
fn the_board_at_its_defaults_reads_the_lag_with_no_gyro_noise() {
    let plant_ticks = 3;
    board_rate_fits(
        CopterStabilizerConfig::default(),
        0.0,
        0..5,
        |row, model| {
            check!(model.delay_ticks == plant_ticks, "{row}: {model:?}");
            let lag_s = model.lag_s();
            check!(
                lag_s.is_some_and(|lag_s| lag_s < NOISE_FREE_MAX_LAG_S),
                "{row}: lag {lag_s:?} from {model:?}"
            );
            let accel = model.accel_radps2();
            check!(
                accel.is_some_and(|accel| {
                    (accel - PLANT_ACCEL_RADPS2).abs() <= PLANT_ACCEL_SHARE * PLANT_ACCEL_RADPS2
                }),
                "{row}: accel {accel:?} from {model:?}"
            );
        },
    );
}

/// Flies the board-wired, RealFlight-shaped QuadCopterX on `stabilizer` (core's default
/// guidance) through `gyro_noise_radps` of gyro noise, and hands `check` each roll and pitch
/// rate fit, on each of `seeds`, with its row's name.
fn board_rate_fits(
    stabilizer: CopterStabilizerConfig,
    gyro_noise_radps: f32,
    seeds: Range<u64>,
    mut check: impl FnMut(&str, &RateModel),
) {
    let mut airframe = airframes::quadcopter_x();
    airframe.stabilizer = stabilizer;
    airframe.guidance = CopterGuidanceConfig::default();
    airframe.model.motor_time_constant_s = board::REALFLIGHT_MOTOR_LAG_S;
    let mut plant = Plant::clean(airframe);
    plant.perturbations.actuator_delay_s = board::REALFLIGHT_DELAY_S;
    for seed in seeds {
        let estimator = board::estimator();
        let sensors = SensorModel::new(SensorModelConfig {
            seed,
            gyro_noise_radps,
            ..SensorModelConfig::default()
        });
        let commander = ArmThenHover::default();
        let mut flight_loop = FlightLoop::new(
            commander,
            Sensed::new(plant.vehicle(), sensors, estimator, FlyOn::Estimate),
            CopterGuidance::new(airframe.guidance),
            CopterStabilizer::new(airframe.stabilizer),
            airframe.mixer,
            (),
        );
        flight_loop.prime();
        common::fly(&mut flight_loop, BOARD_SETTLE_S, |_, _| {});
        check!(flight_loop.armed(), "seed {seed}: not armed");
        for target in [TunedLoop::RollRate, TunedLoop::PitchRate] {
            let row = format!("{gyro_noise_radps} rad/s, seed {seed} {target:?}");
            let config = ProbeConfig::Identify(COPTER_IDENTIFY);
            let status = common::probe_on(&mut flight_loop, target, config, NOISY_TIMEOUT_S);
            let Some(ProbeStatus::Done(Measurement::Identify(model))) = status else {
                check!(false, "{row}: {status:?}");
                continue;
            };
            check(&row, &model);
        }
    }
}
