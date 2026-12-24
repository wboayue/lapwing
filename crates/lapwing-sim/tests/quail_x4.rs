//! Quail X4 ([`airframes::quail_x4`]), the maiden-hover quad: the design search tunes it from
//! core's defaults to the airframe's gains, and on them every loop meets the copter step spec
//! (`common::spec`) and it holds a hover (#956).

mod common;

use assert2::check;
use lapwing::stabilizers::copter::CopterStabilizerConfig;
use lapwing::tuning::autotune::StagePlan;
use lapwing_sim::airframes::{self, Airframe};

use common::spec::{self, ALL, TUNED};
use common::{AUTOTUNE_TIMEOUT_S, HOVER_ALTITUDE_M, Plant};

/// How far apart, as a fraction of the larger, a tuned gain may be from the airframe's (as
/// `autotune.rs`).
const AGREEMENT: f32 = 0.25;

/// Quail X4 with core's default roll and pitch rate and angle gains.
fn from_core_defaults() -> Airframe {
    let defaults = CopterStabilizerConfig::default();
    common::retuned(airframes::quail_x4(), |target, _| target.gains(&defaults))
}

fn tuned_p(config: &CopterStabilizerConfig) -> [f32; 4] {
    TUNED.map(|target| target.gains(config).p)
}

/// From core's defaults, the design search designs then searches every loop, to within
/// [`AGREEMENT`] of the airframe's P.
#[test]
fn design_search_tunes_core_defaults_to_the_airframes_gains() {
    let run = common::autotune(
        &Plant::clean(from_core_defaults()),
        &StagePlan::copter_design_search(),
        AUTOTUNE_TIMEOUT_S,
    );
    check!(run.all_designed_and_searched(), "{:?}", run.stages);
    let (tuned, reference) = (
        tuned_p(&run.config),
        tuned_p(&airframes::quail_x4().stabilizer),
    );
    for (index, target) in TUNED.iter().enumerate() {
        let (a, b) = (tuned[index], reference[index]);
        check!(
            (a - b).abs() <= AGREEMENT * a.max(b),
            "{target:?}: {tuned:?} vs {reference:?}"
        );
    }
}

/// Every loop's steps, both ways, meet the spec's rise, overshoot, bounce-back and settling
/// targets.
#[test]
fn every_loop_meets_the_step_spec() {
    let misses = spec::misses(&Plant::clean(airframes::quail_x4()), &ALL);
    check!(misses.is_empty(), "{misses:#?}");
}

/// Within 0.1 m of [`HOVER_ALTITUDE_M`] after taking off and settling: the hover thrust worked
/// out from the model carries it. Measured 4.6 cm over the 10 s; 0.1 m leaves twice that.
#[test]
fn holds_a_hover() {
    let mut flight_loop = common::hover(&Plant::clean(airframes::quail_x4()));
    let mut worst_m = 0f32;
    common::fly(&mut flight_loop, 10.0, |flight_loop, _| {
        let altitude_m = flight_loop.state().position_m.z;
        worst_m = worst_m.max((altitude_m - HOVER_ALTITUDE_M).abs());
    });
    check!(worst_m < 0.1, "worst altitude error {worst_m} m");
}
