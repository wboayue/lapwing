//! Gains from an identified [`RateModel`] by loop shaping: see [`design_rate`] and
//! [`design_angle_p`].
//!
//! Both read the model's frequency response and set a gain for a target
//! [phase margin](https://github.com/wboayue/lapwing/blob/main/docs/glossary.md): how far the loop is from oscillating where its
//! open-loop gain crosses 1. The rule and its alternatives (PX4's pole placement, a step search
//! on the model) are in `docs/architecture/autotune-design-search.md#design`; the comparison behind them is the
//! `autotune_methods` sweep in `lapwing-sim` (#312).

use core::f32::consts::PI;

use nalgebra::Complex;
use thiserror::Error;

use super::RateModel;
use super::identify::unit_delay;

use crate::controllers::{Gains, GyroFilters, InvalidConfig, check, check_positive};

#[cfg(test)]
mod tests;

/// Lowest frequency of the design grid, in rad/s: below any copter's crossover.
const LOWEST_RADPS: f32 = 0.1;

/// Points on the log-spaced grid from [`LOWEST_RADPS`] to Nyquist: about 2% apart.
const GRID_POINTS: usize = 400;

/// Bisections between two grid points to place a crossing, and on angle P.
const BISECTIONS: usize = 16;

/// How the design sets the gains.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LoopShapingConfig {
    /// The rate loop's phase margin, in degrees, in `(0, 90)`: more is a slower rate loop with
    /// less overshoot. 65° met the step spec on every clean and delayed sim row; 60° and 55°
    /// missed on some (#312).
    pub rate_margin_deg: f32,
    /// Whether the rate design's D cancels the fitted motor lag ([`design_rate`]); else D is 0
    /// and P reaches the margin through the lag. Cancelling the lag lets the crossover go as
    /// far as the delay and the gyro filters allow, about 50 rad/s on every sim copter. Past
    /// 1/lag the motors fall behind; the crossover sits 1.25–2.5 times 1/lag on the small
    /// copters but 8.5 times on the Alia 250's 0.17 s lag: rate P 28.6 and D 4.9, against the
    /// step search's 1.5 without D. Under gyro noise that D drives the motors to their limits (#572).
    pub cancel_lag: bool,
    /// Longest fitted lag, in s, the rate design's D cancels when
    /// [`cancel_lag`](Self::cancel_lag) is on; a longer lag gets D for this much and P reaches
    /// the margin through the rest. Positive and finite. D acts on the measured rate, not the
    /// setpoint, so a D that cancels the lag leaves that lag in the response to the setpoint:
    /// RealFlight's eXplora roll, 113 ms cancelled whole, ended its 0.25 s rate steps at 0.78,
    /// none risen (`docs/findings/explora-roll-lag.md`). Higher: more damping and a slower
    /// response to the setpoint on a long-lagged axis; no change on one whose lag is under it.
    pub max_cancelled_lag_s: f32,
    /// The angle loop's phase margin around the designed rate loop, in degrees, in `(0, 90)`.
    pub angle_margin_deg: f32,
    /// Least angle P, in rad/s of rate per rad of angle: the bottom of the angle search's range.
    pub angle_p_min: f32,
    /// Most angle P, in rad/s per rad: the top of the angle search's range.
    pub angle_p_max: f32,
    /// Share of the largest angle P that meets the margin kept, in `(0, 1]`, as the search
    /// backs off its result.
    pub angle_back_off: f32,
}

impl LoopShapingConfig {
    /// Checks every field's stated requirement, and that the angle range is ordered.
    ///
    /// # Examples
    ///
    /// ```
    /// use lapwing::tuning::autotune::COPTER_LOOP_SHAPING;
    /// use lapwing::tuning::LoopShapingConfig;
    ///
    /// assert!(COPTER_LOOP_SHAPING.validate().is_ok());
    /// let bad = LoopShapingConfig { rate_margin_deg: 95.0, ..COPTER_LOOP_SHAPING };
    /// assert!(bad.validate().is_err());
    /// ```
    pub fn validate(&self) -> Result<(), InvalidConfig> {
        let margin = |deg: f32| deg > 0.0 && deg < 90.0;
        check(
            "rate_margin_deg",
            margin(self.rate_margin_deg),
            "in (0, 90)",
        )?;
        check(
            "angle_margin_deg",
            margin(self.angle_margin_deg),
            "in (0, 90)",
        )?;
        check_positive("max_cancelled_lag_s", self.max_cancelled_lag_s)?;
        check_positive("angle_p_min", self.angle_p_min)?;
        check(
            "angle_p_max",
            self.angle_p_max.is_finite() && self.angle_p_max >= self.angle_p_min,
            "finite and at least angle_p_min",
        )?;
        check(
            "angle_back_off",
            self.angle_back_off > 0.0 && self.angle_back_off <= 1.0,
            "in (0, 1]",
        )
    }
}

/// Why a design found no gains.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Error)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum DesignError {
    /// The fitted pole isn't a lag ([`RateModel::lag_s`] is `None`): at or past 1, the fit
    /// grows rather than lags.
    #[error("the fitted model has no motor lag")]
    NotALag,
    /// The rate loop's phase never reaches the margin, or falls past it before any frequency,
    /// or the model's moment doesn't push the axis the way commanded: the model has no usable
    /// crossover.
    #[error("no frequency meets the rate margin")]
    NoCrossover,
    /// Even the least angle P misses the angle margin around the designed rate loop.
    #[error("the least angle P misses the angle margin")]
    AngleUnstable,
    /// No gains on the wing design's grid meet its targets on the fitted
    /// [`WingModel`](crate::tuning::WingModel), even at the slowest time constant, or the
    /// model's control or damping isn't positive ([`WingDesign`](crate::tuning::WingDesign)).
    #[error("no gains meet the targets on the fitted wing")]
    NoWingDesign,
}

/// Rate gains for `model`: P puts the crossover where the loop keeps `config`'s rate margin; D
/// cancels the motor lag, up to
/// [`max_cancelled_lag_s`](LoopShapingConfig::max_cancelled_lag_s) of it, or is 0
/// ([`cancel_lag`](LoopShapingConfig::cancel_lag)); I stays `start`'s, since it holds trim
/// rather than shaping the response.
///
/// With the lag cancelled, D/P is the fitted lag `τ`, at most the cap, so the PD's zero
/// `1 + τ·s` cancels the lag's pole (or the cap's share of it), and `C = 1 + τ·(1 − z⁻¹)/dt` is
/// the PD at unit P; otherwise D is 0 and `C = 1`.
/// P is `1/|C·G·F|` at the first frequency where the phase of `C·G·F` falls to
/// `−180° + margin`, with `G` the model's [`response`](RateModel::response) and `F` the `gyro`
/// filters (the stabilizer's
/// [`gyro_filters_on`](crate::stabilizers::copter::CopterStabilizerConfig::gyro_filters_on)
/// the axis: its notch, if on, and its low-pass) that the loop's P and D both act through. Its
/// lag at the crossover is most of the margin: on `quad_x` at 40 Hz, a design that leaves it out keeps about 2° of its 65° (#373).
/// The kept I isn't in that loop: its lag at the crossover costs the flown loop a little margin
/// (0.6° at I 0.2 over seven ticks of delay). A fitted integrator past 1 (`r₁ + r₂ > 1`, an
/// unstable pole from noise, whose phase meets no crossover) is held at 1, the lag kept.
///
/// # Errors
///
/// [`DesignError::NotALag`] without a lag, [`DesignError::NoCrossover`] when the moment
/// doesn't push the axis or no frequency on the grid meets the margin.
///
/// # Examples
///
/// ```
/// use lapwing::controllers::{Gains, GyroFilters};
/// use lapwing::tuning::autotune::COPTER_LOOP_SHAPING;
/// use lapwing::tuning::{RateModel, design_rate};
///
/// // quad_x's fit on the sim: a 30 ms lag, one tick of delay.
/// let model = RateModel {
///     rate_weights: [1.87437, -0.87447],
///     moment_weights: [0.0136, 0.0, 0.0],
///     delay_ticks: 1,
///     dt_s: 0.004,
/// };
/// let start = Gains { p: 0.1, i: 0.0, d: 0.002 };
/// let gains = design_rate(&model, start, GyroFilters::low_pass(40.0), &COPTER_LOOP_SHAPING).unwrap();
/// assert!((gains.d / gains.p - model.lag_s().unwrap()).abs() < 1e-6);
/// ```
pub fn design_rate(
    model: &RateModel,
    start: Gains,
    gyro: GyroFilters,
    config: &LoopShapingConfig,
) -> Result<Gains, DesignError> {
    let model = &integrating(model);
    let lag_s = model.lag_s().ok_or(DesignError::NotALag)?;
    // A reversed axis's phase starts half a turn from an integrator's; through the gyro
    // filter it then drifts across the margin, which would read as a crossover.
    if model.moment_effect() <= 0.0 {
        return Err(DesignError::NoCrossover);
    }
    let dt_s = model.dt_s;
    let d_per_p = if config.cancel_lag {
        lag_s.min(config.max_cancelled_lag_s)
    } else {
        0.0
    };
    let unit_pd = Gains {
        p: 1.0,
        i: 0.0,
        d: d_per_p,
    };
    let open_loop = |w_radps: f32| {
        let z1 = unit_delay(w_radps, dt_s);
        pid_response(unit_pd, z1, dt_s) * model.response(w_radps) * gyro.response(dt_s, z1)
    };
    let floor_deg = config.rate_margin_deg - 180.0;
    let crossover = first_crossing(dt_s, open_loop, |point| point.phase_deg > floor_deg)
        .ok_or(DesignError::NoCrossover)?;
    let p = 1.0 / crossover.gain;
    Ok(Gains {
        p,
        i: start.i,
        d: d_per_p * p,
    })
}

/// Angle P for `model` flown on the `rate` gains: the largest in `config`'s range whose angle
/// loop keeps the angle margin, times the back-off. `angle`'s I and D stay.
///
/// The angle loop's open loop is `C_angle · T · dt/(1 − z⁻¹)`: the angle PID, the closed rate
/// loop `T = P_rate·G/(1 + C_rate·G·F)`, and the integration from rate to angle. In `T`,
/// `C_rate` is the rate P and D (`BodyRateController`; its I is left out) acting through the
/// `gyro` filters `F`, and only P acts on the rate setpoint (D acts on the
/// measured rate). The angle loop reads the attitude, not the filtered rates, so `F` is in the
/// rate loop alone. Its margin is read where its gain falls to 1, and angle P is bisected on
/// it. A fitted integrator past 1 is held at 1, as in [`design_rate`].
///
/// It walks the frequency grid once for each angle P it tries, 18 times; an autotune design
/// stage can spread the walks over its updates
/// ([`DesignPlan::walks_per_update`](crate::tuning::autotune::DesignPlan::walks_per_update)).
///
/// # Errors
///
/// [`DesignError::AngleUnstable`] when even `angle_p_min` misses the margin.
pub fn design_angle_p(
    model: &RateModel,
    rate: Gains,
    angle: Gains,
    gyro: GyroFilters,
    config: &LoopShapingConfig,
) -> Result<f32, DesignError> {
    let mut design = AngleDesign::new(model, rate, angle, gyro, config);
    loop {
        if let Some(result) = design.advance() {
            return result;
        }
    }
}

/// [`design_angle_p`] a frequency-grid walk at a time: one for its least angle P, one for its
/// most, and one per bisection between them ([`BISECTIONS`]), 18 in all. A walk costs about
/// 1.4 ms on the ARK FPV's M7 at 400 MHz on a synthetic model (it varies: a walk stops at the
/// first crossover, and one with none walks the whole grid), the whole design 24.6 ms
/// (`docs/findings/ark-fpv-autotune-timing.md`), so a board spreads it over its updates.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct AngleDesign {
    /// The model, its integrator held at 1.
    model: RateModel,
    /// The rate gains, I left out.
    rate: Gains,
    angle: Gains,
    gyro: GyroFilters,
    config: LoopShapingConfig,
    step: AngleStep,
}

/// Where an [`AngleDesign`] stands: the angle P it tries next.
#[derive(Clone, Copy, Debug, PartialEq)]
enum AngleStep {
    /// The range's least.
    Least,
    /// The range's most.
    Most,
    /// Bisecting between `keeps` and `misses` the margin, `done` bisections in.
    Bisect {
        keeps: f32,
        misses: f32,
        done: usize,
    },
}

impl AngleDesign {
    /// [`design_angle_p`]'s design, before any walk.
    pub(crate) fn new(
        model: &RateModel,
        rate: Gains,
        angle: Gains,
        gyro: GyroFilters,
        config: &LoopShapingConfig,
    ) -> Self {
        // The rate loop's I acts far below the angle crossover (its zero at I/P), so it costs
        // the margin little, and its integrator around a fit with a pole just outside the unit
        // circle swings the margin from one near-identical fit to the next (#374): the model
        // leaves it out.
        AngleDesign {
            model: integrating(model),
            rate: Gains { i: 0.0, ..rate },
            angle,
            gyro,
            config: *config,
            step: AngleStep::Least,
        }
    }

    /// Walks the grid once, for the next angle P: the result once the design is done, else
    /// `None`.
    ///
    /// # Errors
    ///
    /// Done with [`DesignError::AngleUnstable`] when even `angle_p_min` misses the margin.
    pub(crate) fn advance(&mut self) -> Option<Result<f32, DesignError>> {
        let (low, high) = (self.config.angle_p_min, self.config.angle_p_max);
        let back_off = self.config.angle_back_off;
        match self.step {
            AngleStep::Least => {
                if !self.keeps_margin(low) {
                    return Some(Err(DesignError::AngleUnstable));
                }
                self.step = AngleStep::Most;
                None
            }
            AngleStep::Most => {
                if self.keeps_margin(high) {
                    return Some(Ok(high * back_off));
                }
                self.step = AngleStep::Bisect {
                    keeps: low,
                    misses: high,
                    done: 0,
                };
                None
            }
            AngleStep::Bisect {
                mut keeps,
                mut misses,
                done,
            } => {
                let middle = libm::sqrtf(keeps * misses);
                if self.keeps_margin(middle) {
                    keeps = middle;
                } else {
                    misses = middle;
                }
                if done + 1 == BISECTIONS {
                    return Some(Ok(keeps * back_off));
                }
                self.step = AngleStep::Bisect {
                    keeps,
                    misses,
                    done: done + 1,
                };
                None
            }
        }
    }

    /// Whether the angle loop at `angle_p` keeps the angle margin: its phase where its gain
    /// first falls to 1 is above `−180° + margin`. One walk of the grid.
    fn keeps_margin(&self, angle_p: f32) -> bool {
        let (model, rate, gyro) = (&self.model, self.rate, self.gyro);
        let dt_s = model.dt_s;
        let one = Complex::new(1.0, 0.0);
        let angle_pid_gains = Gains {
            p: angle_p,
            ..self.angle
        };
        let open_loop = |w_radps: f32| {
            let z1 = unit_delay(w_radps, dt_s);
            let rate_pid = pid_response(rate, z1, dt_s);
            let plant = model.response(w_radps);
            let filters = gyro.response(dt_s, z1);
            let closed_rate = plant * rate.p / (one + rate_pid * plant * filters);
            let angle_pid = pid_response(angle_pid_gains, z1, dt_s);
            let to_angle = Complex::new(dt_s, 0.0) / (one - z1);
            angle_pid * closed_rate * to_angle
        };
        let floor_deg = self.config.angle_margin_deg - 180.0;
        let crossover = first_crossing(dt_s, open_loop, |point| point.gain > 1.0);
        crossover.is_some_and(|point| point.phase_deg > floor_deg)
    }
}

/// `model` with its integrator held at 1 (`r₁ + r₂ ≤ 1`, the lag's pole `−r₂` kept): a body
/// integrates its moment exactly, less any rate damping, so a fit past 1 is an unstable pole
/// from noise, whose phase starts near −180° and meets no crossover (`r₁ + r₂ = 1.00012` on
/// `quad_x` from a start ringing with 25 ms of delay, #518). A fit at or below 1 stays.
fn integrating(model: &RateModel) -> RateModel {
    let [_, r2] = model.rate_weights;
    if model.rate_weights.iter().sum::<f32>() <= 1.0 {
        return *model;
    }
    RateModel {
        rate_weights: [1.0 - r2, r2],
        ..*model
    }
}

/// A PID's frequency response at `z1 = e^(−jω·dt)`: `P + I·dt/(1 − z⁻¹) + D·(1 − z⁻¹)/dt`,
/// core's law in its feedback path (`BodyRateController`, `AttitudeController`: a running
/// integral and a one-tick difference).
fn pid_response(gains: Gains, z1: Complex<f32>, dt_s: f32) -> Complex<f32> {
    let one = Complex::new(1.0, 0.0);
    let integral = Complex::new(dt_s, 0.0) / (one - z1);
    let difference = (one - z1) / dt_s;
    one * gains.p + integral * gains.i + difference * gains.d
}

/// One frequency of an open loop's response: its gain and its phase in degrees, unwrapped from
/// [`LOWEST_RADPS`] up, so a lag past −360° reads as such rather than wrapping back toward 0.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Point {
    w_radps: f32,
    gain: f32,
    phase_deg: f32,
}

/// The last point where `above` holds before it first turns false, walking `open_loop` up the
/// log grid from [`LOWEST_RADPS`] with its phase unwrapped, refined by bisection between that
/// grid point and the next; `None` if `above` never turns false or is false from the start.
fn first_crossing(
    dt_s: f32,
    open_loop: impl Fn(f32) -> Complex<f32>,
    above: impl Fn(&Point) -> bool,
) -> Option<Point> {
    // The phase on the branch nearest `near_deg`, in degrees.
    let point = |w_radps: f32, near_deg: f32| {
        let response = open_loop(w_radps);
        let raw_deg = libm::atan2f(response.im, response.re).to_degrees();
        let turns = libm::roundf((near_deg - raw_deg) / 360.0);
        Point {
            w_radps,
            gain: libm::hypotf(response.re, response.im),
            phase_deg: raw_deg + 360.0 * turns,
        }
    };
    let nyquist_radps = PI / dt_s;
    let step = libm::powf(nyquist_radps / LOWEST_RADPS, 1.0 / (GRID_POINTS - 1) as f32);
    // Open loops here start as an integrator: −90°.
    let mut last = point(LOWEST_RADPS, -90.0);
    if !above(&last) {
        return None;
    }
    for i in 1..GRID_POINTS {
        let next = point(LOWEST_RADPS * libm::powf(step, i as f32), last.phase_deg);
        if !above(&next) {
            let keeps = |w_radps: f32| above(&point(w_radps, last.phase_deg));
            let w_radps = bisect_geometric(last.w_radps, next.w_radps, keeps);
            return Some(point(w_radps, last.phase_deg));
        }
        last = next;
    }
    None
}

/// The largest value between `keeps`, where `holds` is true, and `misses`, where it's false,
/// after [`BISECTIONS`] geometric halvings: the steps are even in ratio, for values that span
/// orders of magnitude (frequency, angle P).
fn bisect_geometric(mut keeps: f32, mut misses: f32, holds: impl Fn(f32) -> bool) -> f32 {
    for _ in 0..BISECTIONS {
        let middle = libm::sqrtf(keeps * misses);
        if holds(middle) {
            keeps = middle;
        } else {
            misses = middle;
        }
    }
    keeps
}
