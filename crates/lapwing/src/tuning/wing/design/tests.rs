use assert2::{assert, check};

use super::*;
use crate::Vec2;
use crate::math::DEG;
use crate::stabilizers::plane::{PlaneLoop, PlaneStabilizerConfig};
use crate::tuning::autotune::PlaneDesignPlan;

extern crate std;

/// The plane spec's targets on a 30° roll step: 5% overshoot, rise in 2.2τ, 42 ms of clipping.
const CONFIG: WingDesignConfig = WingDesignConfig {
    amplitude_rad: 0.52,
    step_duration_s: 4.0,
    max_rate_radps: 1.2,
    max_moment: 0.8,
    max_integral: 2.0,
    static_trim: 0.0,
    max_overshoot: 0.05,
    max_saturated_s: 0.042,
    time_constant_range_s: [0.2, 1.5],
    rise_per_time_constant: 2.2,
    rate_step_radps: 8.0 * DEG,
    rate_step_s: 1.0,
    rate_step_max_overshoot: 0.05,
};

/// A roll axis like the test plant's wing.
const ROLL: WingModel = WingModel {
    stiffness_per_s2: 0.0,
    roll_in_per_s2: 0.0,
    roll_in_lag_s: 0.0,
    damping_per_s: 8.0,
    control_radps2: 40.0,
    lag_s: 0.0,
    delay_s: 0.0,
    path_turn_per_s: 0.0,
    trim_moment: 0.0,
};

/// The sweep's airplane pitch fit (#533).
const PITCH: WingModel = WingModel {
    stiffness_per_s2: 15.3,
    roll_in_per_s2: 0.0,
    roll_in_lag_s: 0.0,
    damping_per_s: 7.05,
    control_radps2: 13.0,
    lag_s: 0.0,
    delay_s: 0.0,
    path_turn_per_s: 15.1,
    trim_moment: 0.0,
};

/// The plane spec's targets on a 10° pitch step.
const PITCH_STEP: WingDesignConfig = WingDesignConfig {
    amplitude_rad: 0.17,
    max_rate_radps: 1.0,
    ..CONFIG
};

/// Runs `design` to its end; the candidates it stepped and its status.
fn run(mut design: WingDesign) -> (usize, WingDesignStatus) {
    let mut candidates = 0;
    loop {
        let status = design.advance(1);
        if status != WingDesignStatus::Running {
            return (candidates, status);
        }
        candidates += 1;
    }
}

#[test]
fn designs_gains_whose_model_step_meets_the_targets() {
    // (row, model, config)
    let rows = [
        ("roll", ROLL, CONFIG),
        (
            "roll, lagged and late",
            WingModel {
                lag_s: 0.06,
                delay_s: 0.016,
                ..ROLL
            },
            CONFIG,
        ),
        ("airplane pitch", PITCH, PITCH_STEP),
        (
            "eXplora pitch: stiff",
            WingModel {
                stiffness_per_s2: 566.0,
                roll_in_per_s2: 0.0,
                damping_per_s: 7.2,
                control_radps2: 222.0,
                path_turn_per_s: 41.0,
                ..PITCH
            },
            PITCH_STEP,
        ),
        (
            "Alia 250 pitch: slow, its surfaces lagged",
            WingModel {
                stiffness_per_s2: 4.49,
                roll_in_per_s2: 0.0,
                roll_in_lag_s: 0.0,
                damping_per_s: 0.32,
                control_radps2: 0.61,
                lag_s: 0.06,
                delay_s: 0.016,
                path_turn_per_s: 0.56,
                trim_moment: 0.0,
            },
            WingDesignConfig {
                amplitude_rad: 0.087,
                ..PITCH_STEP
            },
        ),
    ];
    for (row, model, config) in rows {
        let (candidates, status) = run(WingDesign::new(model, config));
        let WingDesignStatus::Done(gains) = status else {
            panic!("{row}: {status:?}");
        };
        check!(gains.rate.ff == model.feedforward(), "{row}");
        let metrics = model_step(&model, gains, &config);
        check!(
            metrics.is_some_and(|m| meets_targets(&m, gains.time_constant_s, &config)),
            "{row}: {gains:?} {metrics:?}"
        );
        let [least_s, most_s] = config.time_constant_range_s;
        check!((least_s..=most_s).contains(&gains.time_constant_s), "{row}");
        check!(candidates <= 10 * CELLS, "{row}: {candidates} candidates");
    }
}

/// The integral holds the trim beyond the static trim within half its limit: a model trimmed
/// at 0.6 of the throw, with no static trim and a 2 rad limit, needs I of at least 0.6.
#[test]
fn designs_an_i_that_holds_the_trim() {
    // (row, trim moment, static trim, least I)
    let rows = [
        ("no trim", 0.0, 0.0, 0.0),
        ("trimmed by the integral", 0.6, 0.0, 0.6),
        ("trimmed by the static trim", 0.6, 0.6, 0.0),
        ("nose-down trim", -0.3, 0.0, 0.3),
    ];
    for (row, trim_moment, static_trim, least_i) in rows {
        let model = WingModel {
            trim_moment,
            ..ROLL
        };
        let config = WingDesignConfig {
            static_trim,
            ..CONFIG
        };
        let (_, status) = run(WingDesign::new(model, config));
        let WingDesignStatus::Done(gains) = status else {
            panic!("{row}: {status:?}");
        };
        check!(gains.rate.i >= least_i, "{row}: {gains:?}");
    }
}

#[test]
fn a_stiff_axis_fitted_without_damping_designs_with_no_feedforward() {
    // The sim eXplora's pitch fitted from three times its gains (#618).
    let explora = WingModel {
        stiffness_per_s2: 95.7,
        roll_in_per_s2: 0.0,
        damping_per_s: -0.72,
        control_radps2: 81.8,
        path_turn_per_s: 18.4,
        trim_moment: 0.091,
        ..PITCH
    };
    // (row, model)
    let rows = [
        ("eXplora pitch, damping below 0", explora),
        (
            "eXplora pitch, no damping",
            WingModel {
                damping_per_s: 0.0,
                ..explora
            },
        ),
    ];
    for (row, model) in rows {
        let (_, status) = run(WingDesign::new(model, PITCH_STEP));
        let WingDesignStatus::Done(gains) = status else {
            panic!("{row}: {status:?}");
        };
        check!(gains.rate.ff == 0.0, "{row}");
        let undamped = WingModel {
            damping_per_s: 0.0,
            ..model
        };
        let metrics = model_step(&undamped, gains, &PITCH_STEP);
        check!(
            metrics.is_some_and(|m| meets_targets(&m, gains.time_constant_s, &PITCH_STEP)),
            "{row}: {gains:?} {metrics:?}"
        );
    }
}

#[test]
fn a_model_it_cant_fly_fails() {
    // (row, model, config)
    let rows = [
        (
            "no control",
            WingModel {
                control_radps2: 0.0,
                ..ROLL
            },
            CONFIG,
        ),
        (
            "reversed control",
            WingModel {
                control_radps2: -40.0,
                ..ROLL
            },
            CONFIG,
        ),
        (
            "no damping",
            WingModel {
                damping_per_s: 0.0,
                ..ROLL
            },
            CONFIG,
        ),
        (
            "damping below 0, not stiff",
            WingModel {
                damping_per_s: -0.7,
                ..ROLL
            },
            CONFIG,
        ),
        (
            "too slow for any step to rise in time",
            WingModel {
                control_radps2: 0.5,
                lag_s: 0.3,
                delay_s: 0.04,
                ..ROLL
            },
            WingDesignConfig {
                max_moment: 0.05,
                ..CONFIG
            },
        ),
    ];
    for (row, model, config) in rows {
        check!(
            run(WingDesign::new(model, config)).1 == WingDesignStatus::Failed,
            "{row}"
        );
    }
}

/// A roll axis that rolls into its turns as the sim quadplane at 6 times its yaw rate's roll
/// moment fits: 3.0/s² of roll-in on 7.8/s of damping and 10.7 rad/s² of control (#640).
const ROLLING_IN: WingModel = WingModel {
    roll_in_per_s2: 3.0,
    damping_per_s: 7.8,
    control_radps2: 10.7,
    lag_s: 0.02,
    ..ROLL
};

/// Where `CONFIG`'s rate step may end on a trimmed feedforward: its allowance.
const ALLOWED_END: f32 = 1.0 + CONFIG.rate_step_max_overshoot;

#[test]
fn the_feedforward_holds_the_rate_step_on_a_wing_that_rolls_in() {
    // (row, model, P, I, feedforward kept at the model's)
    let rows = [
        ("no roll-in", ROLL, 0.02, 0.08, true),
        (
            "rolls out",
            WingModel {
                roll_in_per_s2: -3.0,
                ..ROLLING_IN
            },
            0.02,
            0.08,
            true,
        ),
        (
            "roll-in NaN",
            WingModel {
                roll_in_per_s2: f32::NAN,
                ..ROLLING_IN
            },
            0.02,
            0.08,
            true,
        ),
        // A little roll-in and a stiff rate loop: the step ends within the allowance.
        (
            "rolls in a little",
            WingModel {
                roll_in_per_s2: 0.3,
                ..ROLLING_IN
            },
            0.8,
            0.08,
            true,
        ),
        ("rolls in, weak P", ROLLING_IN, 0.02, 0.08, false),
        ("rolls in, more I", ROLLING_IN, 0.1, 0.63, false),
    ];
    for (row, model, p, i, kept) in rows {
        let trim = RateStepTrim::new(&model, p, i, &CONFIG);
        check!(
            rate_step_feedforward(&model, p, i, &CONFIG) == trim.ff,
            "{row}"
        );
        if kept {
            check!(trim.ff == model.feedforward(), "{row}");
            check!(trim.end <= ALLOWED_END, "{row}: {}", trim.end);
            continue;
        }
        check!(trim.ff < model.feedforward(), "{row}");
        check!(trim.ff >= 0.0, "{row}");
        check!(
            (trim.end - ALLOWED_END).abs() < 0.002,
            "{row}: {}",
            trim.end
        );
        check!(
            trim.end == rate_step_end(&model, RateGains { p, i, ff: trim.ff }, &CONFIG),
            "{row}"
        );
    }
}

/// On the model's feedforward, the [`ROLLING_IN`] wing's rate step runs past its target, as
/// the sim quadplane's ran 1.30–1.33 at 6 times its yaw rate's roll moment (#640).
#[test]
fn a_wing_that_rolls_in_runs_its_rate_step_fast_on_the_models_feedforward() {
    let gains = RateGains {
        p: 0.0229,
        i: 0.08,
        ff: ROLLING_IN.feedforward(),
    };
    check!(rate_step_end(&ROLLING_IN, gains, &CONFIG) > 1.2);
}

/// A roll-in that builds over a lag runs the rate step fast, less so than one on the bank
/// itself: over the 1 s step the lagged bank trails the bank (#769).
#[test]
fn a_lagged_roll_in_runs_the_rate_step_less_fast() {
    let gains = RateGains {
        p: 0.0229,
        i: 0.08,
        ff: ROLLING_IN.feedforward(),
    };
    let end = |roll_in_per_s2, roll_in_lag_s| {
        let model = WingModel {
            roll_in_per_s2,
            roll_in_lag_s,
            ..ROLLING_IN
        };
        rate_step_end(&model, gains, &CONFIG)
    };
    let (none, lagged, on_the_bank) = (end(0.0, 0.0), end(3.0, 0.4), end(3.0, 0.0));
    check!(none < lagged, "{none} {lagged}");
    check!(lagged < on_the_bank, "{lagged} {on_the_bank}");
}

/// A roll-in lag below 0 or NaN is designed as none.
#[test]
fn a_roll_in_lag_below_zero_designs_as_none() {
    for roll_in_lag_s in [-0.4, f32::NAN] {
        let fitted = WingModel {
            roll_in_lag_s,
            ..ROLLING_IN
        };
        let design = WingDesign::new(fitted, CONFIG);
        check!(design.model() == ROLLING_IN, "{roll_in_lag_s}");
    }
}

/// The design reports the rate step on the model it designs on: a wing that rolls out ends it
/// as one that doesn't.
#[test]
fn the_design_reports_its_models_rate_step_end() {
    let gains = RateGains {
        p: 0.0229,
        i: 0.08,
        ff: ROLLING_IN.feedforward(),
    };
    let rolls_out = WingModel {
        roll_in_per_s2: -3.0,
        ..ROLLING_IN
    };
    let design = WingDesign::new(rolls_out, CONFIG);
    check!(design.rate_step_end(gains) == rate_step_end(&design.model(), gains, &CONFIG));
    check!(design.rate_step_end(gains) != rate_step_end(&rolls_out, gains, &CONFIG));
}

/// A step its I runs past on its own keeps no feedforward and still ends past: at P 0.1 and
/// I 2.51 the [`ROLLING_IN`] wing's step ends 1.12 with none, 1.16 on the model's.
#[test]
fn an_i_that_runs_the_rate_step_past_alone_takes_no_feedforward() {
    let trim = RateStepTrim::new(&ROLLING_IN, 0.1, 2.51, &CONFIG);
    check!(trim.ff == 0.0);
    check!(
        trim.end > ALLOWED_END + RATE_STEP_END_TOLERANCE,
        "{}",
        trim.end
    );
}

/// A step the feedforward doesn't speed keeps the model's feedforward: at P 0.005 and I 3 the
/// [`ROLLING_IN`] wing's I swings its step further past with no feedforward (1.15) than on the
/// model's (1.11).
#[test]
fn a_feedforward_that_doesnt_speed_the_step_stays() {
    let trim = RateStepTrim::new(&ROLLING_IN, 0.005, 3.0, &CONFIG);
    check!(trim.ff == ROLLING_IN.feedforward());
    check!(trim.end > ALLOWED_END, "{}", trim.end);
}

/// On a wing that rolls into its turns, the design's gains end the model's rate step within
/// its allowance as well as meeting the attitude targets, and the feedforward is below the
/// model's.
#[test]
fn designs_gains_that_hold_the_rate_step_on_a_wing_that_rolls_in() {
    let (_, status) = run(WingDesign::new(ROLLING_IN, CONFIG));
    let WingDesignStatus::Done(gains) = status else {
        panic!("{status:?}");
    };
    check!(gains.rate.ff < ROLLING_IN.feedforward(), "{gains:?}");
    let end = rate_step_end(&ROLLING_IN, gains.rate, &CONFIG);
    check!(
        end <= ALLOWED_END + RATE_STEP_END_TOLERANCE,
        "{gains:?}: {end}"
    );
    let metrics = model_step(&ROLLING_IN, gains, &CONFIG);
    check!(
        metrics.is_some_and(|m| meets_targets(&m, gains.time_constant_s, &CONFIG)),
        "{gains:?} {metrics:?}"
    );
}

/// A wing that rolls out of its turns is designed as one that doesn't.
#[test]
fn a_wing_that_rolls_out_designs_as_one_that_doesnt() {
    let rolls_out = WingModel {
        roll_in_per_s2: -3.0,
        ..ROLLING_IN
    };
    let level = WingModel {
        roll_in_per_s2: 0.0,
        ..ROLLING_IN
    };
    let design = WingDesign::new(rolls_out, CONFIG);
    check!(design.model() == level);
    check!(run(design).1 == run(WingDesign::new(level, CONFIG)).1);
}

#[test]
fn advances_by_the_candidates_asked() {
    let mut design = WingDesign::new(ROLL, CONFIG);
    check!(design.advance(1) == WingDesignStatus::Running);
    // The first candidate at the slowest time constant passes or moves on: still running.
    check!(design.advance(1) == WingDesignStatus::Running);
    let done = design.advance(usize::MAX);
    check!(matches!(done, WingDesignStatus::Done(_)));
    // A finished design keeps its result.
    check!(design.advance(1) == done);
}

/// The X-Plane Alia 250's roll design at a 15°/s rate limit with 0.3 s of clipping, where its
/// fits' scatter tied the pick: its 20° step and 15% overshoot (`plane-autotune-xplane`).
const ALIA_ROLL: WingDesignConfig = WingDesignConfig {
    amplitude_rad: 20.0 * DEG,
    max_rate_radps: 15.0 * DEG,
    max_overshoot: 0.15,
    max_saturated_s: 0.3,
    ..CONFIG
};

/// Most that the designed roll P may vary over [`ALIA_ROLL`]'s fits, as the largest over
/// the smallest: the 25 fits design 0.038 to 0.105 (2.8×) where a pick that needs every
/// direction at once designs 0.005 to 0.482 (#694).
const MAX_ROLL_P_SPREAD: f32 = 3.0;

/// The X-Plane Alia's roll passes across two decades of P in a few I cells; the design takes
/// the middle of that band, so a fit a little off moves P little. The fits span the two
/// X-Plane runs' 3.4/s and 4.0/s of damping and about 1.6 rad/s² of control, and past them
/// (#694).
#[test]
fn the_alias_roll_design_holds_its_p_over_its_fits_scatter() {
    let mut designed_p = std::vec::Vec::new();
    for damping_per_s in [3.0, 3.4, 3.7, 4.0, 4.4] {
        for control_radps2 in [1.5, 1.75, 2.0, 2.25, 2.5] {
            let model = WingModel {
                stiffness_per_s2: 0.0,
                roll_in_per_s2: 0.0,
                roll_in_lag_s: 0.0,
                damping_per_s,
                control_radps2,
                lag_s: 0.0,
                delay_s: 0.0,
                path_turn_per_s: 0.0,
                trim_moment: -0.07,
            };
            let (_, status) = run(WingDesign::new(model, ALIA_ROLL));
            let WingDesignStatus::Done(gains) = status else {
                panic!("damping {damping_per_s} control {control_radps2}: {status:?}");
            };
            designed_p.push(gains.rate.p);
        }
    }
    check!(spread(&designed_p) <= MAX_ROLL_P_SPREAD, "P {designed_p:?}");
}

/// The largest of `values` over the smallest.
fn spread(values: &[f32]) -> f32 {
    let least = values.iter().copied().fold(f32::INFINITY, f32::min);
    let most = values.iter().copied().fold(0.0, f32::max);
    most / least
}

/// The X-Plane Alia 250's roll design as it flies: its 12°/s rate limit, at the default clip.
const ALIA_ROLL_12: WingDesignConfig = WingDesignConfig {
    max_rate_radps: 12.0 * DEG,
    max_saturated_s: CONFIG.max_saturated_s,
    ..ALIA_ROLL
};

/// Most that [`ALIA_ROLL_12`]'s designed roll P and I may vary over its fits, as the largest
/// over the smallest: they design P 0.038 to 0.063 (1.66×) and I 0.32 to 0.63 (1.97×).
const MAX_ROLL_12_P_SPREAD: f32 = 2.0;
const MAX_ROLL_12_I_SPREAD: f32 = 2.5;

/// At 12°/s the design holds P and I over the refined fits of three X-Plane runs, damping
/// 7.3–9.3/s, and the recorded windows' feedforward 2.8–3.2 and a step past it (#694).
#[test]
fn the_alias_12_degps_roll_design_holds_its_gains_over_its_fits_scatter() {
    let mut designed = std::vec::Vec::new();
    for damping_per_s in [7.3, 8.0, 8.6, 9.3] {
        for feedforward in [2.8, 3.0, 3.15, 3.3] {
            let model = WingModel {
                stiffness_per_s2: 0.0,
                roll_in_per_s2: 0.0,
                roll_in_lag_s: 0.0,
                damping_per_s,
                control_radps2: damping_per_s / feedforward,
                lag_s: 0.0,
                delay_s: 0.0,
                path_turn_per_s: 0.0,
                trim_moment: -0.07,
            };
            let (_, status) = run(WingDesign::new(model, ALIA_ROLL_12));
            let WingDesignStatus::Done(gains) = status else {
                panic!("damping {damping_per_s} feedforward {feedforward}: {status:?}");
            };
            designed.push((gains.rate.p, gains.rate.i));
        }
    }
    let (designed_p, designed_i): (std::vec::Vec<f32>, std::vec::Vec<f32>) =
        designed.iter().copied().unzip();
    check!(spread(&designed_p) <= MAX_ROLL_12_P_SPREAD, "{designed:?}");
    check!(spread(&designed_i) <= MAX_ROLL_12_I_SPREAD, "{designed:?}");
}

/// Most that the Alia's designed pitch P may vary over its fits, as the largest over the
/// smallest: one step of the P grid (0.8 to 1.33, 1.66×), the fits straddling the damping
/// where the pick moves a cell. A pin on the design's grid, not a spec band.
const MAX_PITCH_P_SPREAD: f32 = 1.7;

/// The design of the X-Plane Alia's stiff, lightly damped pitch stays within one P cell and
/// one I over the scatter of three runs' fits (stiffness 7.16–7.66/s², damping 0.95–1.17/s,
/// control 1.09–1.17 rad/s², path turn 1.05–1.09/s) and past it, on the plane design's pitch
/// plan with the Alia's 5° step and 60°/s rate limit. Every fit read an 8 ms delay and a 0.22
/// trim moment (0.215–0.227), held fixed. The steps that verified the runs' gains rose in
/// 1.82–1.90 s and overshot at most 0.04 (#694).
#[test]
fn the_alias_pitch_design_holds_one_p_cell_over_its_fits_scatter() {
    let stabilizer = PlaneStabilizerConfig {
        max_attitude_rate_radps: Vec2::new(12.0 * DEG, 60.0 * DEG),
        ..PlaneStabilizerConfig::default()
    };
    let mut config = PlaneDesignPlan::for_plane(PlaneLoop::Pitch, &stabilizer).design;
    config.amplitude_rad = 5.0 * DEG;
    let mut designed = std::vec::Vec::new();
    for stiffness_per_s2 in [7.0, 7.35, 7.8] {
        for damping_per_s in [0.9, 1.05, 1.2] {
            for control_radps2 in [1.05, 1.13, 1.2] {
                for path_turn_per_s in [1.05, 1.13] {
                    let model = WingModel {
                        stiffness_per_s2,
                        roll_in_per_s2: 0.0,
                        roll_in_lag_s: 0.0,
                        damping_per_s,
                        control_radps2,
                        lag_s: 0.0,
                        delay_s: 0.008,
                        path_turn_per_s,
                        trim_moment: 0.22,
                    };
                    let (_, status) = run(WingDesign::new(model, config));
                    let WingDesignStatus::Done(gains) = status else {
                        panic!("{model:?}: {status:?}");
                    };
                    designed.push((gains.rate.p, gains.rate.i));
                }
            }
        }
    }
    let (designed_p, designed_i): (std::vec::Vec<f32>, std::vec::Vec<f32>) =
        designed.iter().copied().unzip();
    check!(spread(&designed_p) <= MAX_PITCH_P_SPREAD, "{designed:?}");
    check!(spread(&designed_i) == 1.0, "{designed:?}");
}

#[test]
fn meets_targets_checks_each() {
    let good = StepMetrics {
        overshoot: 0.03,
        settling_time_s: Some(1.0),
        rise_time_s: Some(0.5),
        saturated_s: 0.0,
        ..StepMetrics::default()
    };
    // (row, metrics, meets at τ 0.4 s)
    let rows = [
        ("within every target", good, true),
        (
            "overshoots",
            StepMetrics {
                overshoot: 0.06,
                ..good
            },
            false,
        ),
        (
            "unsettled",
            StepMetrics {
                settling_time_s: None,
                ..good
            },
            false,
        ),
        (
            "slow: rise past 2.2τ",
            StepMetrics {
                rise_time_s: Some(0.9),
                ..good
            },
            false,
        ),
        (
            "never rose",
            StepMetrics {
                rise_time_s: None,
                ..good
            },
            false,
        ),
        (
            "clipped",
            StepMetrics {
                saturated_s: 0.05,
                ..good
            },
            false,
        ),
    ];
    for (row, metrics, meets) in rows {
        check!(meets_targets(&metrics, 0.4, &CONFIG) == meets, "{row}");
    }
}

#[test]
fn validate_checks_each_field() {
    let rows = [
        (
            "amplitude_rad",
            WingDesignConfig {
                amplitude_rad: 0.0,
                ..CONFIG
            },
        ),
        (
            "step_duration_s",
            WingDesignConfig {
                step_duration_s: f32::NAN,
                ..CONFIG
            },
        ),
        (
            "max_rate_radps",
            WingDesignConfig {
                max_rate_radps: -1.0,
                ..CONFIG
            },
        ),
        (
            "max_moment",
            WingDesignConfig {
                max_moment: 0.0,
                ..CONFIG
            },
        ),
        (
            "max_integral",
            WingDesignConfig {
                max_integral: 0.0,
                ..CONFIG
            },
        ),
        (
            "static_trim",
            WingDesignConfig {
                static_trim: 1.5,
                ..CONFIG
            },
        ),
        (
            "max_overshoot",
            WingDesignConfig {
                max_overshoot: -0.1,
                ..CONFIG
            },
        ),
        (
            "max_saturated_s",
            WingDesignConfig {
                max_saturated_s: f32::INFINITY,
                ..CONFIG
            },
        ),
        (
            "time_constant_range_s[0]",
            WingDesignConfig {
                time_constant_range_s: [0.0, 1.0],
                ..CONFIG
            },
        ),
        (
            "time_constant_range_s[1]",
            WingDesignConfig {
                time_constant_range_s: [0.5, 0.4],
                ..CONFIG
            },
        ),
        (
            "rise_per_time_constant",
            WingDesignConfig {
                rise_per_time_constant: 0.0,
                ..CONFIG
            },
        ),
        (
            "rate_step_radps",
            WingDesignConfig {
                rate_step_radps: 0.0,
                ..CONFIG
            },
        ),
        (
            "rate_step_s",
            WingDesignConfig {
                rate_step_s: f32::INFINITY,
                ..CONFIG
            },
        ),
        (
            "rate_step_max_overshoot",
            WingDesignConfig {
                rate_step_max_overshoot: -0.01,
                ..CONFIG
            },
        ),
        (
            "rate_step_max_overshoot",
            WingDesignConfig {
                rate_step_max_overshoot: f32::NAN,
                ..CONFIG
            },
        ),
    ];
    assert!(CONFIG.validate().is_ok());
    for (field, config) in rows {
        let error = config.validate().expect_err(field);
        check!(error.field == field);
    }
}
