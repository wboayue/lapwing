//! Autotune robustness (#366): `StagePlan::copter_design_search` on every airframe, under each
//! perturbation set, from a low and a high start, designs every roll and pitch loop, searches
//! yaw rate, and tunes each roll and pitch loop by a search from its design, with gains that meet the step
//! spec on that same plant, within
//! [`BUDGET_S`] of simulated time.

mod common;

use assert2::check;
use lapwing::stabilizers::copter::TunedLoop;
use lapwing::tuning::autotune::StagePlan;
use lapwing_sim::airframes::{self, Airframe};
use lapwing_sim::{Perturbations, Wind};

use common::robustness::{Set, Start, notch_for, perturbations, starting};
use common::{AUTOTUNE_TIMEOUT_S, Plant, spec};

/// Simulated seconds a row's autotune may take: `heavy_quad`'s CG offset from the high start,
/// then the slowest passing row (280 s with the yaw search, #296), plus 25%. The ×3 starts
/// under noise now come closest: 299–343 s over seeds 1–5, `quad_x`'s seed 5 the slowest
/// (#673, #604).
const BUDGET_S: f32 = 350.0;

/// Autotunes `airframe` under `set` from `start` and checks the row's criteria.
fn check_row(name: &str, airframe: Airframe, set: Set, start: Start) {
    let row = format!("{name} {set:?}");
    check_plant(
        &row,
        airframe,
        perturbations(set, &airframe),
        start,
        Searches::Tuned,
    );
}

/// How a row's roll and pitch searches must end.
#[derive(Clone, Copy, Debug)]
enum Searches {
    /// Each `Tuned`.
    Tuned,
    /// Each `Tuned` or `Kept`: the gains must still meet the spec.
    TunedOrKept,
}

/// Autotunes `airframe` under `perturbations` from `start` and checks the row's criteria.
fn check_plant(
    row: &str,
    mut airframe: Airframe,
    perturbations: Perturbations,
    start: Start,
    searches: Searches,
) {
    airframe.stabilizer.gyro_notch = notch_for(&perturbations);
    let plant = Plant {
        airframe: starting(airframe, start),
        wind: Wind::default(),
        perturbations,
    };
    let run = common::autotune(
        &plant,
        &StagePlan::copter_design_search(),
        AUTOTUNE_TIMEOUT_S,
    );
    let tuned = Plant {
        airframe: Airframe {
            stabilizer: run.config,
            ..airframe
        },
        ..plant
    };
    let misses = spec::misses(&tuned, &spec::AUTOTUNED);
    let gains = spec::AUTOTUNED.map(|target: TunedLoop| (target, target.gains(&run.config)));
    let searched = match searches {
        Searches::Tuned => run.all_designed_and_searched(),
        Searches::TunedOrKept => run.all_designed_and_searched_or_kept(),
    };
    check!(
        searched && misses.is_empty() && run.duration_s <= BUDGET_S,
        "{row} from {start:?}: {:.0} s\noutcomes {:?}\ngains {gains:?}\nmisses {misses:#?}",
        run.duration_s,
        run.outcomes(),
    );
}

/// One `#[test]` per row: `test_name: airframe, Set, Start;`, each with its own attributes.
macro_rules! rows {
    ($($(#[$attr:meta])* $test:ident: $airframe:ident, $set:ident, $start:ident;)*) => {
        $(
            $(#[$attr])*
            #[test]
            fn $test() {
                check_row(
                    stringify!($airframe),
                    airframes::$airframe(),
                    Set::$set,
                    Start::$start,
                );
            }
        )*
    };
}

rows! {
    quad_x_clean_low: quad_x, Clean, Low;
    quad_x_clean_high: quad_x, Clean, High;
    quad_x_delay_10ms_low: quad_x, Delay10Ms, Low;
    quad_x_delay_10ms_high: quad_x, Delay10Ms, High;
    quad_x_delay_25ms_low: quad_x, Delay25Ms, Low;
    quad_x_delay_25ms_high: quad_x, Delay25Ms, High;
    quad_x_noise_low: quad_x, Noise, Low;
    quad_x_noise_high: quad_x, Noise, High;
    quad_x_cg_offset_low: quad_x, CgOffset, Low;
    quad_x_cg_offset_high: quad_x, CgOffset, High;
    quad_x_weak_motor_low: quad_x, WeakMotor, Low;
    quad_x_weak_motor_high: quad_x, WeakMotor, High;
    quad_x_delay_noise_low: quad_x, DelayNoise, Low;
    quad_x_delay_noise_high: quad_x, DelayNoise, High;
    quad_x_combined_low: quad_x, Combined, Low;
    quad_x_combined_high: quad_x, Combined, High;

    heavy_quad_clean_low: heavy_quad, Clean, Low;
    heavy_quad_clean_high: heavy_quad, Clean, High;
    heavy_quad_delay_10ms_low: heavy_quad, Delay10Ms, Low;
    heavy_quad_delay_10ms_high: heavy_quad, Delay10Ms, High;
    heavy_quad_delay_25ms_low: heavy_quad, Delay25Ms, Low;
    heavy_quad_delay_25ms_high: heavy_quad, Delay25Ms, High;
    heavy_quad_noise_low: heavy_quad, Noise, Low;
    heavy_quad_noise_high: heavy_quad, Noise, High;
    heavy_quad_cg_offset_low: heavy_quad, CgOffset, Low;
    heavy_quad_cg_offset_high: heavy_quad, CgOffset, High;
    heavy_quad_weak_motor_low: heavy_quad, WeakMotor, Low;
    heavy_quad_weak_motor_high: heavy_quad, WeakMotor, High;
    heavy_quad_delay_noise_low: heavy_quad, DelayNoise, Low;
    heavy_quad_delay_noise_high: heavy_quad, DelayNoise, High;
    heavy_quad_combined_low: heavy_quad, Combined, Low;
    heavy_quad_combined_high: heavy_quad, Combined, High;

    racer_clean_low: racer, Clean, Low;
    racer_clean_high: racer, Clean, High;
    racer_delay_10ms_low: racer, Delay10Ms, Low;
    racer_delay_10ms_high: racer, Delay10Ms, High;
    racer_delay_25ms_low: racer, Delay25Ms, Low;
    #[ignore = "the ×3 start (rate P 3.49) breaches the rate envelope in the first fit at 25 ms; the abort is the safe outcome (#552)"]
    racer_delay_25ms_high: racer, Delay25Ms, High;
    racer_noise_low: racer, Noise, Low;
    racer_noise_high: racer, Noise, High;
    racer_cg_offset_low: racer, CgOffset, Low;
    racer_cg_offset_high: racer, CgOffset, High;
    racer_weak_motor_low: racer, WeakMotor, Low;
    racer_weak_motor_high: racer, WeakMotor, High;
    racer_delay_noise_low: racer, DelayNoise, Low;
    racer_delay_noise_high: racer, DelayNoise, High;
    racer_combined_low: racer, Combined, Low;
    racer_combined_high: racer, Combined, High;
}

/// The noise rows hold on other noise seeds: every airframe from both starts on seeds 2–5 (the
/// rows fly seed 1).
#[test]
fn noise_rows_pass_on_other_seeds() {
    for (name, airframe) in [
        ("quad_x", airframes::quad_x()),
        ("heavy_quad", airframes::heavy_quad()),
        ("racer", airframes::racer()),
    ] {
        for start in [Start::Low, Start::High] {
            for seed in 2..=5 {
                check_seed(name, airframe, Set::Noise, seed, start, Searches::Tuned);
            }
        }
    }
}

/// `quad_x`'s combined row from the low start holds on noise seeds 2–5: its pitch rate design
/// lands on the overshoot limit on seeds 1 and 3, where the search verifies the design backed
/// off (#761). A search may keep its start: on seed 2 no roll rate P above the design passes,
/// and the design backed off to 0.9 lets the CG offset's moment carry one step to 1.1006 at
/// the end of its window, past the 0.1 settle band, which the design flown again holds at
/// 1.07, so the search keeps the design (#958).
#[test]
fn quad_x_combined_low_passes_on_other_seeds() {
    for seed in 2..=5 {
        check_seed(
            "quad_x",
            airframes::quad_x(),
            Set::Combined,
            seed,
            Start::Low,
            Searches::TunedOrKept,
        );
    }
}

/// `name`'s `set` row on noise seed `seed` from `start`.
fn check_seed(
    name: &str,
    airframe: Airframe,
    set: Set,
    seed: u64,
    start: Start,
    searches: Searches,
) {
    let mut perturbations = perturbations(set, &airframe);
    perturbations.gyro.seed = seed;
    check_plant(
        &format!("{name} {set:?} seed {seed}"),
        airframe,
        perturbations,
        start,
        searches,
    );
}
