use std::collections::VecDeque;

use approx::assert_relative_eq;
use assert2::{assert, check};

use super::*;
use crate::tuning::probe::test_buffer;
use crate::tuning::{LoopSignals, Measurement, Probe, ProbeAbort, ProbeConfig, ProbeStatus};
use nalgebra::Complex;

/// The flight loop's tick: 250 Hz.
const DT: f32 = 0.004;

/// A 0.3 rad/s square wave for 6 s, washed out over 0.2 s.
const CONFIG: IdentifyConfig = IdentifyConfig {
    amplitude: 0.3,
    duration_s: 6.0,
    washout_tc_s: 0.2,
    noisy: None,
    fit_rows_per_tick: None,
};

/// The rate loop the tests close around the wing: moment per rad/s of rate error.
const RATE_P: f32 = 0.2;

/// A wing axis as [`WingModel`] describes it, stepped at [`DT`]: `α′ = rate − path_turn·α`,
/// `bank′ = rate`, the roll-in on the bank through its lag.
struct Axis {
    model: WingModel,
    rate_radps: f32,
    alpha_rad: f32,
    bank_rad: f32,
    lagged_bank_rad: f32,
    surface: f32,
    queue: VecDeque<f32>,
}

impl Axis {
    fn new(model: WingModel) -> Self {
        let delay_ticks = (model.delay_s / DT).round() as usize;
        Self {
            model,
            rate_radps: 0.0,
            alpha_rad: 0.0,
            bank_rad: 0.0,
            lagged_bank_rad: 0.0,
            surface: 0.0,
            queue: VecDeque::from(vec![0.0; delay_ticks]),
        }
    }

    fn step(&mut self, moment: f32) {
        let m = self.model;
        self.queue.push_back(moment);
        let felt = self.queue.pop_front().unwrap_or(moment);
        let share = DT / (DT + m.lag_s);
        self.surface += share * (felt - self.surface);
        self.lagged_bank_rad +=
            DT / (DT + m.roll_in_lag_s) * (self.bank_rad - self.lagged_bank_rad);
        let accel = -m.stiffness_per_s2 * self.alpha_rad + m.roll_in_per_s2 * self.lagged_bank_rad
            - m.damping_per_s * self.rate_radps
            + m.control_radps2 * self.surface;
        self.alpha_rad += (self.rate_radps - m.path_turn_per_s * self.alpha_rad) * DT;
        self.bank_rad += self.rate_radps * DT;
        self.rate_radps += accel * DT;
    }
}

/// Runs a probe on `model`'s axis inside a rate loop, `alpha` reporting the angle of attack
/// (else 0, as on a roll axis); the finished probe's status.
fn identify(model: WingModel, alpha: bool) -> WingStatus {
    let mut probe = WingIdentifyProbe::new(CONFIG, test_buffer());
    let mut axis = Axis::new(model);
    let mut last_moment = 0.0f32;
    while matches!(probe.status(), WingStatus::Running { .. }) {
        let alpha_rad = if alpha { axis.alpha_rad } else { 0.0 };
        let offset = probe.step(DT, axis.rate_radps, last_moment, alpha_rad);
        last_moment = (RATE_P * (offset - axis.rate_radps)).clamp(-1.0, 1.0);
        axis.step(last_moment);
    }
    probe.status()
}

fn fitted(status: WingStatus) -> WingModel {
    match status {
        WingStatus::Done(model) => model,
        other => panic!("expected Done, got {other:?}"),
    }
}

/// The sweep's fitted airplane pitch axis (#533): stiff, damped, quick surfaces.
const PITCH: WingModel = WingModel {
    stiffness_per_s2: 15.0,
    roll_in_per_s2: 0.0,
    roll_in_lag_s: 0.0,
    damping_per_s: 7.0,
    control_radps2: 13.0,
    lag_s: 0.0,
    delay_s: 0.0,
    path_turn_per_s: 15.0,
    trim_moment: 0.0,
};

/// A roll axis: no stiffness, no path turn, no roll-in.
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

/// The body rate per unit moment `model` answers with at `w_radps`: the moment through the
/// surfaces' lag and delay, against the damping and, through the angle of attack
/// (`α = rate / (jω + path_turn)`), the stiffness, helped by the roll-in through the bank
/// (`bank = rate / jω`) through its lag.
fn response(model: &WingModel, w_radps: f32) -> Complex<f32> {
    let jw = Complex::new(0.0, w_radps);
    let late_rad = -w_radps * model.delay_s;
    let surface = Complex::new(late_rad.cos(), late_rad.sin()) / (jw * model.lag_s + 1.0);
    let stiffness = if model.path_turn_per_s == 0.0 && model.stiffness_per_s2 == 0.0 {
        Complex::new(0.0, 0.0)
    } else {
        Complex::new(model.stiffness_per_s2, 0.0) / (jw + model.path_turn_per_s)
    };
    let roll_in = Complex::new(model.roll_in_per_s2, 0.0) / (jw * (jw * model.roll_in_lag_s + 1.0));
    surface * model.control_radps2 / (jw + model.damping_per_s + stiffness - roll_in)
}

#[test]
fn recovers_a_wing_axis() {
    // (row, model, angle of attack reported)
    let rows = [
        ("roll", ROLL, false),
        (
            "roll, lagged",
            WingModel {
                lag_s: 0.06,
                ..ROLL
            },
            false,
        ),
        // The sim quadplane's at 6 times its yaw rate's roll moment fits 3.0/s² (#640).
        (
            "roll, rolling into its turns",
            WingModel {
                roll_in_per_s2: 3.0,
                ..ROLL
            },
            false,
        ),
        // The sim eXplora fits 12.4/s² built over 0.4 s (#769).
        (
            "roll, rolling into its turns as the bank builds",
            WingModel {
                roll_in_per_s2: 12.0,
                roll_in_lag_s: 0.4,
                ..ROLL
            },
            false,
        ),
        (
            "roll, rolling out of its turns",
            WingModel {
                roll_in_per_s2: -3.0,
                ..ROLL
            },
            false,
        ),
        ("pitch", PITCH, true),
        (
            "pitch, lagged and late",
            WingModel {
                lag_s: 0.04,
                delay_s: 0.016,
                ..PITCH
            },
            true,
        ),
        (
            "the Alia 250's slow pitch",
            WingModel {
                stiffness_per_s2: 4.5,
                damping_per_s: 0.32,
                control_radps2: 0.61,
                path_turn_per_s: 0.56,
                ..PITCH
            },
            true,
        ),
    ];
    // A stiff wing's angle of attack follows its rate, so stiffness and damping trade off in
    // the fit with little change in how the axis answers: the response is what's checked,
    // over the excitation's 0.2–1 s half-periods and up to the loops' crossover.
    for (row, truth, alpha) in rows {
        let model = fitted(identify(truth, alpha));
        for w_radps in [1.0, 3.0, 10.0, 20.0] {
            let (fit, true_response) = (response(&model, w_radps), response(&truth, w_radps));
            let ratio = fit / true_response;
            let gain = ratio.norm_sqr().sqrt();
            let phase_deg = ratio.im.atan2(ratio.re).to_degrees();
            check!(
                (gain - 1.0).abs() < 0.1,
                "{row} at {w_radps} rad/s: {model:?}"
            );
            check!(
                phase_deg.abs() < 10.0,
                "{row} at {w_radps} rad/s: {model:?}"
            );
        }
    }
}

/// The X-Plane Alia 250's roll windows, three plane autotunes at 45 m/s (#694): per window,
/// each tick's roll rate and the moment commanded on the tick before.
fn xplane_alia_roll_windows() -> [Vec<(f32, f32)>; 3] {
    let mut windows: [Vec<(f32, f32)>; 3] = core::array::from_fn(|_| Vec::new());
    let fixture = include_str!("xplane_alia_roll_windows.csv");
    for line in fixture.lines().filter(|line| !line.starts_with('#')) {
        let fields: Vec<&str> = line.split(',').collect();
        let window: usize = fields[0].parse().expect("window");
        let rate_radps = fields[1].parse().expect("rate");
        let last_moment = fields[2].parse().expect("moment");
        windows[window].push((rate_radps, last_moment));
    }
    windows
}

/// The model a probe fits to the recorded `ticks`.
fn fit_recorded(ticks: &[(f32, f32)]) -> WingModel {
    let mut window = Window::new(test_buffer());
    for &(rate_radps, last_moment) in ticks {
        window.record(DT, rate_radps, last_moment, 0.0);
    }
    fit(&mut window).expect("a fit")
}

/// Most a roll fit's feedforward may differ over the X-Plane Alia's three windows, as a ratio:
/// they fit 2.80 to 3.17 (1.13), and on the rate's change alone 2.09 to 3.12 (1.49) (#694).
const MAX_ROLL_FEEDFORWARD_SPREAD: f32 = 1.2;

#[test]
fn the_xplane_alias_roll_fits_one_feedforward_over_three_runs() {
    let feedforwards = xplane_alia_roll_windows().map(|ticks| fit_recorded(&ticks).feedforward());
    check!(
        feedforwards.iter().all(|ff| ff.is_finite()),
        "{feedforwards:?}"
    );
    let low = feedforwards.iter().copied().fold(f32::INFINITY, f32::min);
    let high = feedforwards.iter().copied().fold(0.0, f32::max);
    check!(
        high / low <= MAX_ROLL_FEEDFORWARD_SPREAD,
        "{feedforwards:?}"
    );
}

/// The refinement's sample, in s.
const REFINE_SAMPLE_S: f32 = DT * DECIMATION as f32;

/// The roll terms `refine_case`'s window is simulated from.
const TRUE_ROLL: RollTerms = RollTerms {
    roll_in_per_s2: 2.0,
    damping_per_s: 8.0,
    control_radps2: 3.0,
    constant_radps2: 0.1,
    start_radps: 0.0,
};

/// Roll terms whose simulation runs away: damping −225/s multiplies the rate by 19 each
/// sample.
const RUNAWAY_ROLL: RollTerms = RollTerms {
    damping_per_s: -225.0,
    ..TRUE_ROLL
};

/// A full window whose rate `TRUE_ROLL` simulates exactly from a ±`amplitude` surface square
/// wave of 1 s and the bank the rate sums to, with no delay; the window holds the bank, as the
/// fit leaves it, and the surface.
fn refine_case(amplitude: f32) -> (Samples<'static>, [f32; WINDOW_CAPACITY]) {
    let Columns {
        rates_radps,
        moments,
        angles_rad,
        ..
    } = columns(test_buffer());
    let mut surface = [0.0f32; WINDOW_CAPACITY];
    let h = f64::from(REFINE_SAMPLE_S);
    let half_damping = 0.5 * h * TRUE_ROLL.damping_per_s;
    let mut rate = TRUE_ROLL.start_radps;
    // The bank as `fill_bank` sums it, in f32: the sample's and the last one's.
    let (mut bank_rad, mut last_bank_rad) = (0.0f32, 0.0f32);
    for k in 0..WINDOW_CAPACITY {
        let half_period = (k as f32 * REFINE_SAMPLE_S / 0.5) as usize;
        surface[k] = if half_period.is_multiple_of(2) {
            amplitude
        } else {
            -amplitude
        };
        if k > 0 {
            let between_rad = f64::from(0.5 * (bank_rad + last_bank_rad));
            let push = TRUE_ROLL.roll_in_per_s2 * between_rad
                + TRUE_ROLL.control_radps2 * f64::from(surface[k])
                + TRUE_ROLL.constant_radps2;
            rate = ((1.0 - half_damping) * rate + h * push) / (1.0 + half_damping);
        }
        rates_radps[k] = rate as f32;
        moments[k] = surface[k];
        last_bank_rad = bank_rad;
        bank_rad += rate as f32 * REFINE_SAMPLE_S;
    }
    fill_bank(angles_rad, rates_radps, REFINE_SAMPLE_S);
    let window = Samples {
        rates_radps,
        moments,
        angles_rad,
        len: WINDOW_CAPACITY,
    };
    (window, surface)
}

/// A least squares fit holding `terms`.
fn fit_holding(terms: &RollTerms) -> Fit {
    Fit {
        terms: SVector::<f64, TERMS>::new(
            terms.roll_in_per_s2,
            -terms.damping_per_s,
            terms.control_radps2,
            terms.constant_radps2,
        ),
        residual: 0.0,
    }
}

#[test]
fn refines_roll_terms_or_keeps_the_start() {
    let biased = RollTerms {
        roll_in_per_s2: 0.0,
        damping_per_s: 4.0,
        control_radps2: 1.5,
        ..TRUE_ROLL
    };
    // (name, surface amplitude, start, expected terms)
    let rows = [
        (
            "a biased start recovers the simulated terms",
            0.3,
            biased,
            TRUE_ROLL,
        ),
        // No surface moves the rate: no step lowers the residual.
        ("an unexcited window keeps its start", 0.0, biased, biased),
        // Every simulation runs away, so no step lowers the residual and the damping passes
        // `MAX_REFINE_DAMPING`.
        ("a runaway start is kept", 0.3, RUNAWAY_ROLL, RUNAWAY_ROLL),
    ];
    for (name, amplitude, start, expected) in rows {
        let (window, surface) = refine_case(amplitude);
        let (refined, _) = refine_roll_terms(
            &window,
            &surface,
            window.angles_rad,
            0,
            REFINE_SAMPLE_S,
            &fit_holding(&start),
        );
        for (got, want) in [
            (refined.roll_in_per_s2, expected.roll_in_per_s2),
            (refined.damping_per_s, expected.damping_per_s),
            (refined.control_radps2, expected.control_radps2),
            (refined.constant_radps2, expected.constant_radps2),
        ] {
            check!(
                (got - want).abs() <= 1e-3 * want.abs().max(1.0),
                "{name}: {refined:?}"
            );
        }
    }
}

#[test]
fn a_runaway_simulation_is_infinitely_off() {
    let (window, surface) = refine_case(0.3);
    let bank = &window.angles_rad;
    let residual = simulate(
        &window,
        &surface,
        bank,
        0,
        REFINE_SAMPLE_S,
        &RUNAWAY_ROLL,
        None,
    );
    check!(residual == f64::INFINITY);
    let exact = simulate(
        &window,
        &surface,
        bank,
        0,
        REFINE_SAMPLE_S,
        &TRUE_ROLL,
        None,
    );
    check!(exact < 1e-6);
}

#[test]
fn a_roll_axis_fits_no_stiffness() {
    let model = fitted(identify(ROLL, false));
    check!(model.stiffness_per_s2 == 0.0);
    check!(model.path_turn_per_s == 0.0);
}

#[test]
fn a_pitch_axis_fits_no_roll_in() {
    let model = fitted(identify(PITCH, true));
    check!(model.roll_in_per_s2 == 0.0);
}

/// The roll-in and its lag a roll axis fits, `(row, true roll-in, true lag)`: the roll-in
/// within a tenth of the damping, the size the response check in [`recovers_a_wing_axis`]
/// tells apart, and the lag the grid's own.
#[test]
fn a_roll_axis_fits_its_roll_in() {
    let rows = [
        ("none", 0.0, 0.0),
        ("rolls in", 3.0, 0.0),
        ("rolls out", -3.0, 0.0),
        // As the sim eXplora's sideslip builds through its turn (#769).
        ("rolls in as the bank builds", 12.0, 0.4),
        ("rolls in a little later", 3.0, 0.1),
    ];
    for (row, roll_in_per_s2, roll_in_lag_s) in rows {
        let truth = WingModel {
            roll_in_per_s2,
            roll_in_lag_s,
            ..ROLL
        };
        let model = fitted(identify(truth, false));
        check!(
            (model.roll_in_per_s2 - roll_in_per_s2).abs() < 0.1 * ROLL.damping_per_s,
            "{row}: {model:?}"
        );
        check!(model.roll_in_lag_s == roll_in_lag_s, "{row}: {model:?}");
    }
}

/// A wing that rolls out of its turns fits no roll-in lag, however its roll-out builds: the
/// design flies it as a wing that doesn't roll in.
#[test]
fn a_wing_that_rolls_out_fits_no_lag() {
    let truth = WingModel {
        roll_in_per_s2: -3.0,
        roll_in_lag_s: 0.4,
        ..ROLL
    };
    let model = fitted(identify(truth, false));
    check!(model.roll_in_per_s2 < 0.0, "{model:?}");
    check!(model.roll_in_lag_s == 0.0, "{model:?}");
}

/// Rate noise on each tick, in rad/s, uniform: a thirtieth of the square wave.
const RATE_NOISE_RADPS: f32 = 0.01;

/// [`identify`] on a roll axis whose rate the probe reads with [`RATE_NOISE_RADPS`] of noise.
fn identify_noisy(model: WingModel) -> WingStatus {
    let mut probe = WingIdentifyProbe::new(CONFIG, test_buffer());
    let mut axis = Axis::new(model);
    let mut last_moment = 0.0f32;
    // A fixed linear congruential sequence, so the noise is the same each run.
    let mut seed = 1u32;
    while matches!(probe.status(), WingStatus::Running { .. }) {
        seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        let unit = (seed >> 8) as f32 / (1u32 << 24) as f32;
        let read_radps = axis.rate_radps + RATE_NOISE_RADPS * (2.0 * unit - 1.0);
        let offset = probe.step(DT, read_radps, last_moment, 0.0);
        last_moment = (RATE_P * (offset - read_radps)).clamp(-1.0, 1.0);
        axis.step(last_moment);
    }
    probe.status()
}

/// A small roll-in read through rate noise fits no lag: one fits a little better on the
/// noise alone (0.2 s, its roll-in −0.12/s², without the margin).
#[test]
fn a_noisy_roll_in_fits_no_lag() {
    let truth = WingModel {
        roll_in_per_s2: 0.5,
        ..ROLL
    };
    let model = fitted(identify_noisy(truth));
    check!(model.roll_in_lag_s == 0.0, "{model:?}");
}

/// The fit takes a roll-in lag only where the roll-in through it stays above 0 and its
/// residual beats the bank's by the margin, `(row, roll-in through the lag in 1/s², residual,
/// residual to beat, taken)`.
#[test]
fn takes_a_roll_in_lag_only_on_a_roll_in_that_beats_the_bank() {
    let rows = [
        ("rolls in and beats the bank", 2.0, 0.5, 1.0, true),
        ("rolls in short of the margin", 2.0, 1.5, 1.0, false),
        ("ties the margin", 2.0, 1.0, 1.0, false),
        // As the noisy roll-in does without the margin (0.2 s, −0.12/s²).
        ("rolls out through the lag", -0.12, 0.5, 1.0, false),
        ("no roll-in through the lag", 0.0, 0.5, 1.0, false),
    ];
    for (row, roll_in_per_s2, residual, to_beat, taken) in rows {
        let terms = RollTerms {
            roll_in_per_s2,
            ..TRUE_ROLL
        };
        check!(
            takes_roll_in_lag(&terms, residual, to_beat) == taken,
            "{row}"
        );
    }
}

/// A roll rate that chatters about 0, one value per window sample in turn, in rad/s: it sums
/// to 0 every three samples, so its bank spreads 16 µrad, below the fit's floor for a varying
/// angle, while the rate between samples still varies to fit damping on.
const CHATTER_RADPS: [f32; 3] = [1e-3, 1e-3, -2e-3];

/// A roll axis whose rate only chatters about 0 while its surface sweeps (a rate reading
/// that doesn't follow the wing) banks too little to fit a roll-in on: it fits no lag.
#[test]
fn a_roll_axis_that_never_banks_fits_no_lag() {
    let mut probe = WingIdentifyProbe::new(CONFIG, test_buffer());
    let mut last_moment = 0.0f32;
    let mut tick = 0usize;
    while matches!(probe.status(), WingStatus::Running { .. }) {
        let rate_radps = CHATTER_RADPS[(tick / DECIMATION) % CHATTER_RADPS.len()];
        last_moment = probe.step(DT, rate_radps, last_moment, 0.0);
        tick += 1;
    }
    let model = fitted(probe.status());
    check!(model.roll_in_lag_s == 0.0, "{model:?}");
}

#[test]
fn a_motionless_axis_is_unexcited() {
    let mut probe = WingIdentifyProbe::new(CONFIG, test_buffer());
    while matches!(probe.status(), WingStatus::Running { .. }) {
        probe.step(DT, 0.0, 0.0, 0.0);
    }
    assert!(probe.status() == WingStatus::Aborted(IdentifyAbort::Unexcited));
}

#[test]
fn holds_a_non_finite_tick_at_the_last_value() {
    let mut window = Window::new(test_buffer());
    let ticks = [
        (0.1, 0.2, 0.3),
        (0.1, 0.2, 0.3),
        (f32::NAN, f32::INFINITY, f32::NAN),
        (f32::NAN, 0.6, 0.7),
    ];
    for (rate, moment, alpha) in ticks {
        window.record(DT, rate, moment, alpha);
    }
    // Every second tick: the second's rate and angle of attack, then the fourth's with its
    // NaN rate held at the last finite one; each sample's moment the mean of its two ticks'.
    check!(window.len == 2);
    let recorded = columns(window.buffer);
    check!(recorded.rates_radps[..2] == [0.1, 0.1]);
    check!(recorded.moments[..2] == [0.2, 0.4]);
    check!(recorded.angles_rad[..2] == [0.3, 0.7]);
    assert_relative_eq!(window.sample_s(), 2.0 * DT);
}

#[test]
fn a_long_window_fits_its_first_samples() {
    let mut window = Window::new(test_buffer());
    for _ in 0..3 * WINDOW_CAPACITY {
        window.record(DT, 0.1, 0.2, 0.0);
    }
    check!(window.len == WINDOW_CAPACITY);
}

#[test]
fn a_finished_probe_offsets_nothing() {
    let config = IdentifyConfig {
        duration_s: 0.01,
        ..CONFIG
    };
    let mut probe = WingIdentifyProbe::new(config, test_buffer());
    for _ in 0..5 {
        probe.step(DT, 0.0, 0.0, 0.0);
    }
    check!(!matches!(probe.status(), WingStatus::Running { .. }));
    check!(probe.step(DT, 0.0, 0.0, 0.0) == 0.0);
}

#[test]
fn a_probe_identifies_a_wing_on_its_rate_setpoint() {
    let mut probe = Probe::new(ProbeConfig::IdentifyWing(CONFIG), test_buffer());
    let signals = LoopSignals {
        setpoint: 0.1,
        ..LoopSignals::default()
    };
    let setpoint = probe.step(DT, &signals);
    check!(setpoint > 0.1 && setpoint <= 0.1 + CONFIG.amplitude);
    check!(matches!(probe.status(), ProbeStatus::Running(_)));

    // A `Probe` (a copter's host) flies it as an identification; the plane hosts the wing fit.
    let status = ProbeStatus::from(identify(PITCH, true));
    check!(matches!(status, ProbeStatus::Done(Measurement::Wing(_))));
    let aborted = ProbeStatus::from(WingStatus::Aborted(IdentifyAbort::Unexcited));
    check!(matches!(
        aborted,
        ProbeStatus::Aborted(ProbeAbort::Identify(_))
    ));
}
