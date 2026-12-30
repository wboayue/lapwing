//! `airframes::quadcopter_x()` against RealFlight's QuadCopterX: a roll at a body rate,
//! streamed as over the link, stops; the last rates fly on until the failsafe's timeout, then
//! `HoldCommander` rights the vehicle. The height lost and the time to come level match the
//! RealFlight runs on main (`docs/findings/quadcopterx-fall-rights.md`, #892). Its autotune
//! under a little gyro noise reads its motor lag and tunes it as a quiet gyro does (#1055).

mod common;

use assert2::check;
use lapwing::Vec3;
use lapwing::stabilizers::copter::{CopterStabilizerConfig, TunedLoop};
use lapwing::tuning::autotune::StagePlan;
use lapwing_sim::GyroNoise;
use lapwing_sim::airframes;

use common::roll::roll_then_hold;
use common::{AUTOTUNE_TIMEOUT_S, AutotuneRun, Plant};

/// `quadcopter_x()` as RealFlight's QuadCopterX flew: under the steady yaw torque its hovers
/// hold with their yaw trim (`common::yaw`), which takes mixer headroom from the recovery too.
fn realflight_plant() -> Plant {
    let mut plant = common::yaw::yaw_trimmed(airframes::quadcopter_x());
    plant.airframe.stabilizer.body_rate.yaw_trim = common::yaw::QUADCOPTER_X_YAW_TRIM;
    plant
}

/// The RealFlight runs on main that the hold took over upside down (past 110°) and that pass
/// the tick-rate screen, each flown here with the stream RealFlight's ran (its time to the
/// handover less [`LAST_RATES_S`]). The handover tilt lands within 6° of RealFlight's (4°
/// measured), the height lost within 1.0 m (0.7 m measured), and the time to level within
/// 0.75 s (0.53 s measured, at 170°/s and 165°). Without the drag's torque the 170°/s rows lose
/// 18–20 m. These runs are in the fit's set: no run is held out.
///
/// Left out: m170c and m720a, which ran below 245 Hz around the roll; and the runs handed over
/// at 64° and 74°, where the height lost jumps from about 1 m to 5–8 m over a few degrees of
/// handover in both, the sim's jump near 60° and RealFlight's near 70° (the finding's table).
#[test]
fn hold_recovers_from_a_roll_as_realflight_does() {
    // (run, rate °/s, stream s; RealFlight: tilt at handover °, lost m, level s)
    let runs = [
        ("m170a", 170.0, 0.89, 168.0, 10.3, 1.60),
        ("m170b", 170.0, 1.04, 165.0, 11.6, 1.55),
        ("m360c", 360.0, 0.25, 114.0, 6.0, 1.00),
        ("m360", 360.0, 0.40, 164.0, 5.4, 0.82),
    ];
    let plant = realflight_plant();
    for (run, rate_degps, stream_s, tilt_deg, lost_m, level_s) in runs {
        let recovery = roll_then_hold(&plant, rate_degps, stream_s);
        check!(
            (recovery.handover_tilt_deg - tilt_deg).abs() < 6.0,
            "{run}: {recovery:?}"
        );
        check!(
            (recovery.lost_m - lost_m).abs() < 1.0,
            "{run}: {recovery:?}"
        );
        check!(
            (recovery.level_s - level_s).abs() < 0.75,
            "{run}: {recovery:?}"
        );
    }
}

/// Most height a hold may lose righting the QuadCopterX from upside down, in m: RealFlight's
/// worst among the screened runs on main handed over past 110° (m170b, 11.6 m), plus the 1.0 m
/// [`hold_recovers_from_a_roll_as_realflight_does`] holds the sim to RealFlight within
/// (`docs/findings/quadcopterx-fall-rights.md`, #892's run table). Measured 11.6 m (170°/s, a
/// 1.0 s stream, handed over at 171°).
const UPSIDE_DOWN_MAX_LOST_M: f32 = 12.6;

/// Longest a hold may take to bring the QuadCopterX level from upside down, in s: RealFlight's
/// slowest among the same runs (m170a, 1.60 s), plus the 0.75 s the sim is held to it within.
/// Measured 1.92 s (170°/s, a 0.6 s stream, handed over at 117°).
const UPSIDE_DOWN_MAX_LEVEL_S: f32 = 2.35;

/// Least tilt at the handover for a row to count as upside down, in degrees: past 110° the sim
/// matches RealFlight's height lost and time to level (the finding's closed-loop table).
const UPSIDE_DOWN_DEG: f32 = 110.0;

/// A hold taking over the QuadCopterX upside down, at any point of a 170, 360, or 720°/s roll
/// streamed for up to 1 s, rights it within [`UPSIDE_DOWN_MAX_LOST_M`] and
/// [`UPSIDE_DOWN_MAX_LEVEL_S`]. The attitude loop's righting rate barely changes these:
/// without it the worst rows read 11.7 m and 1.93 s, since its fall turns the QuadCopterX
/// upright faster than either rate cap (#892).
#[test]
fn a_hold_rights_the_quadcopter_x_from_upside_down() {
    let plant = realflight_plant();
    let mut upside_down = 0;
    for rate_degps in [170.0, 360.0, 720.0] {
        for tenths in 1..=10 {
            let stream_s = tenths as f32 * 0.1;
            let recovery = roll_then_hold(&plant, rate_degps, stream_s);
            if recovery.handover_tilt_deg < UPSIDE_DOWN_DEG {
                continue;
            }
            upside_down += 1;
            let row = format!("{rate_degps}°/s for {stream_s:.1} s: {recovery:?}");
            check!(recovery.lost_m <= UPSIDE_DOWN_MAX_LOST_M, "{row}");
            check!(recovery.level_s <= UPSIDE_DOWN_MAX_LEVEL_S, "{row}");
        }
    }
    // 5 rows at 170°/s, 4 at 360°/s, 4 at 720°/s.
    check!(upside_down == 13);
}

/// How far apart, as a fraction of the larger, two rate P may be (as `autotune.rs`).
const AGREEMENT: f32 = 0.25;

/// How far a rate fit's lag may be from the model's, as a share of it: a third, 5 ms of 15.
/// Measured 13.5–18.8 ms, the noise-free run 15.0–17.5: 3.8 ms off at worst. The least squares
/// alone reads 0.
const LAG_SHARE: f32 = 1.0 / 3.0;

/// Most the tuned loop's roll and pitch rate in a hover may grow on a plant that departs from
/// the one it was tuned on ([`EXTRA_DELAY_S`], [`EXTRA_AUTHORITY`]), as a multiple of its rate
/// there, 0.005–0.008 rad/s of it mostly the gyro's noise. Measured 1.12–1.14 with the delay and
/// 1.24–1.26 with the authority. A loop at its limit reads 3.0 or more (twice the authority; 8 ms
/// of delay, 6.5–13.5), and one tuned 1.6 times as hot 14–31 on these same plants.
const MAX_HOVER_RATE_GROWTH: f32 = 2.0;

/// Delay the tuned loop must hover through beyond what it was tuned with, in s: one tick.
const EXTRA_DELAY_S: f32 = 0.004;

/// Multiple of the moment's authority (acceleration per unit moment) it must hover through.
const EXTRA_AUTHORITY: f32 = 1.5;

/// `quadcopter_x()` on core's default roll and pitch gains, under white gyro noise.
fn from_core_defaults(noise_radps: f32, seed: u64) -> Plant {
    let defaults = CopterStabilizerConfig::default();
    let airframe = common::retuned(airframes::quadcopter_x(), |target, _| {
        target.gains(&defaults)
    });
    let mut plant = Plant::clean(airframe);
    plant.perturbations.gyro = GyroNoise {
        rms_radps: Vec3::repeat(noise_radps),
        vibration: None,
        seed,
    };
    plant
}

/// The RMS of `plant`'s roll and pitch rate over 3 s of settled hover, as its gyro reads it, in
/// rad/s.
fn hover_rate_rms_radps(plant: &Plant) -> f32 {
    let (mut squares, mut count) = (0.0f32, 0.0f32);
    let mut flight_loop = common::hover(plant);
    common::fly(&mut flight_loop, 3.0, |flight_loop, _| {
        let rate_radps = flight_loop.state().angular_velocity_radps.xy();
        squares += rate_radps.norm_squared();
        count += 1.0;
    });
    (squares / count).sqrt()
}

/// Under 0.003 and 0.005 rad/s of gyro noise, too little to read as noise, the least squares
/// reads the QuadCopterX's 15 ms motor lag as delay and the tune ends at a quarter of the rate P
/// a quiet gyro's does (#1055). Every rate fit here reads the lag within [`LAG_SHARE`], and rate
/// P lands within [`AGREEMENT`] of the noise-free run's, as designed from the fit and as tuned.
/// The designed P is held too, as the step search takes both runs to its ceiling (2.70), where
/// the tuned P would agree however hot the design.
///
/// The tuned loop has 6 dB of gain margin or less (`docs/findings/least-squares-loses-long-lag.md`),
/// so it's also flown with [`EXTRA_DELAY_S`] more delay and [`EXTRA_AUTHORITY`] times the
/// moment, and mustn't ring.
#[test]
fn a_little_gyro_noise_tunes_it_as_a_quiet_gyro_does() {
    let autotune = |plant: &Plant| {
        common::autotune(
            plant,
            &StagePlan::copter_design_search(),
            AUTOTUNE_TIMEOUT_S,
        )
    };
    let rate_loops = [TunedLoop::RollRate, TunedLoop::PitchRate];
    let designed = |run: &AutotuneRun| rate_loops.map(|t| run.designed_p(t).unwrap_or(f32::NAN));
    let tuned = |run: &AutotuneRun| rate_loops.map(|t| t.gains(&run.config).p);
    let agree = |a: [f32; 2], b: [f32; 2]| {
        a.iter()
            .zip(b)
            .all(|(a, b)| (a - b).abs() <= AGREEMENT * a.max(b))
    };

    let quiet = autotune(&from_core_defaults(0.0, 1));
    check!(quiet.all_designed_and_searched(), "{:?}", quiet.stages);
    let lag_ms = 1000.0 * airframes::quadcopter_x().model.motor_time_constant_s;
    for (noise_radps, seed) in [(0.003, 1), (0.003, 2), (0.005, 1), (0.005, 2)] {
        let case = format!("{noise_radps} rad/s, seed {seed}");
        let plant = from_core_defaults(noise_radps, seed);
        let run = autotune(&plant);
        check!(run.all_designed_and_searched(), "{case}: {:?}", run.stages);
        let lags_ms = run.rate_lags_ms();
        check!(!lags_ms.is_empty(), "{case}");
        for fitted_ms in lags_ms {
            let miss_ms = (fitted_ms - lag_ms).abs();
            check!(miss_ms <= LAG_SHARE * lag_ms, "{case}: {fitted_ms} ms");
        }
        let (p, quiet_p) = (designed(&run), designed(&quiet));
        check!(agree(p, quiet_p), "{case}: designed {p:?} vs {quiet_p:?}");
        let (p, quiet_p) = (tuned(&run), tuned(&quiet));
        check!(agree(p, quiet_p), "{case}: tuned {p:?} vs {quiet_p:?}");

        let nominal = plant.with_config(run.config);
        let mut late = nominal;
        late.perturbations.actuator_delay_s += EXTRA_DELAY_S;
        let mut strong = nominal;
        strong.airframe.model.inertia_kgm2 /= EXTRA_AUTHORITY;
        let hover_radps = hover_rate_rms_radps(&nominal);
        for (departure, plant) in [("delay", late), ("authority", strong)] {
            let growth = hover_rate_rms_radps(&plant) / hover_radps;
            check!(
                growth <= MAX_HOVER_RATE_GROWTH,
                "{case}, {departure}: {growth}"
            );
        }
    }
}
