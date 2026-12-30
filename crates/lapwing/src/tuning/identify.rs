//! Closed-loop identification of a rate axis: see [`IdentifyProbe`].
//!
//! Flies the excitation PX4's autotune flies (`mc_autotune_attitude_control`'s
//! `getIdentificationSignal`, added to the rate setpoint by `mc_att_control`), described, not
//! copied: a washed-out square wave whose half-periods shrink. PX4 fits a second-order model by
//! recursive least squares on the measured rate (`ArxRls` in `system_identification`); in
//! closed loop the controller feeds gyro noise into the moment, and that fit reads every lag as
//! 0 under the sim's noise. This probe keeps a least-squares fit on the recorded moments for a
//! quiet window, and fits a noisy one, excited longer and harder, with both sides integrated
//! instead (`docs/architecture/autotune-design-search.md#identify`, #551, #603).

use core::num::NonZeroUsize;

use nalgebra::{ArrayStorage, Complex, SMatrix, SVector};

use super::ProbeBuffer;
use crate::controllers::{InvalidConfig, check, check_positive};
use crate::math::{assert_dt, lagged};

#[cfg(test)]
mod tests;

/// Longest delay the fit tries, in ticks: 40 ms at 250 Hz, past the sim's 25 ms actuator delay
/// (7 ticks with the hold).
pub const MAX_DELAY_TICKS: usize = 10;

/// Share of the window's moments at the rate loop's limit past which a noisy window aborts
/// rather than taking [`IntegratedFit`]: a moment clipped at ±1 isn't the moment the airframe
/// felt, and the copter's ×3 starts ring there for 510–629 of 750 ticks; the low starts and
/// RealFlight's QuadCopterX don't saturate at all (#551). A quiet window keeps
/// least squares ([`DelayFits`]), which is exact on a clipped moment too.
const SATURATED_SHARE: f32 = 0.2;

/// A moment at or past this magnitude counts as at the rate loop's ±1 limit.
const SATURATED_MOMENT: f32 = 0.999;

/// The least-squares fit's residual, RMS per tick in rad/s, past which the window counts as
/// noisy: the least squares then doesn't explain it, which is gyro noise read through the
/// closed loop, and the probe extends the window ([`IdentifyConfig::noisy`]) and fits it with
/// [`IntegratedFit`]. Below it the least squares is exact and stays. RealFlight's windows
/// leave 0.002–0.012 (eXplora and QuadCopterX, 8 windows), the sim eXplora with 0.01 rad/s of
/// gyro noise 0.012, and the sim's noise rows 0.024–0.100. A clean sim window leaves under
/// 0.001 whatever its gains, a loop that rings included (#551).
const NOISY_RESIDUAL_RADPS: f32 = 0.017;

/// Share of the rate's change per tick (RMS about its mean) the least squares may leave
/// unexplained before the window counts as noisy, beside [`NOISY_RESIDUAL_RADPS`]: when the
/// excitation moves the axis less than the gyro noise does, the least squares has only noise to
/// fit, every delay leaves about the same residual, and the tie rule takes the shortest, which
/// designs too hot a loop. That residual can sit under the absolute gate. The windows the least
/// squares reads cleanly leave 0.35–0.66 unexplained (RealFlight's QuadCopterX and eXplora in
/// SITL, HIL's true rates and its estimate at rate P 0.94, 28 windows; the eXplora's roll reads
/// the delay ceiling, [`MAX_DELAY_TICKS`], for a 110 ms lag only a longer window fits,
/// `docs/findings/explora-roll-lag.md`), 0.02 under the gate, and
/// a RealFlight roll fit known to have picked noise 0.688 (#529); the HIL windows it read as
/// noise, at rate P 0.15 through the board's estimate, 0.82–0.87 (8 windows, 1–2 ticks for a
/// true 3–4) (`docs/findings/hil-noise-dominated-windows.md`). On the sim, an extended window
/// read a 3-tick delay as 1 from 0.711 unexplained up, 0.03 over the gate
/// (`docs/findings/least-squares-short-delay-share.md`).
const NOISY_UNEXPLAINED_SHARE: f32 = 0.68;

/// Share of the rate's change per tick past which a window that isn't noisy is still excited
/// longer when the probe can extend it ([`IdentifyConfig::noisy`]), then fitted as it reads at
/// the end: a window the excitation lifts only a little over the gyro noise can leave the 1%
/// tie to a delay too short. On the sim, under the noise gate alone, 3 s windows read a 3-tick
/// delay as 1 from 0.614 unexplained up, and none of the 189 under 0.60 did; with this gate in,
/// one at 0.599 did, before its extension read the delay right (#1038,
/// `docs/findings/least-squares-short-delay-share.md`). RealFlight's QuadCopterX windows leave
/// 0.35–0.44 and stop at 3 s. Its eXplora roll windows leave 0.46–0.69 and read the delay
/// ceiling at 3 s; extended to 8 s, one of five read a 113 ms lag and four the ceiling again
/// (`docs/findings/explora-roll-lag.md`); #539's, at 0.60, is extended.
const EXTEND_UNEXPLAINED_SHARE: f32 = 0.55;

/// Share of the moment weights left at the fitted lag's pole ([`RateModel::lag_is_cancelled`])
/// under which a quiet window's lag counts as unmeasured, cancelled by a zero of its own
/// weights, and the window takes the noisy window's extension, then [`IntegratedFit`] if its
/// lag still reads cancelled at the end. A slow
/// torque the least squares has no term for (QuadCopterX's drag center above its CG, a torque
/// following sideways speed) bends a short motor lag into a long one: the sim QuadCopterX at a
/// 3 ms lag and no gyro noise reads 51 ms to 33 s at shares under 0.23. The sim's quiet fits
/// spread from 0.005 to 1 with no gap (0.494 and 0.523 on the sim QuadCopterX at its 15 ms
/// lag), so 0.5 is a judgment with no margin either way, not a measured edge. The two errors
/// cost unequally. A window sent on wrongly flies 5 s more at twice the excitation and is
/// classified again: on that 15 ms lag the 19 of 40 windows sent (shares 0.26–0.40, 3 s fits
/// reading 28.8–42.2 ms) read quiet and uncancelled at 8 s and keep the least squares there,
/// reading 17.3–18.9 ms. A window kept wrongly flies the least squares' lag, which the design
/// hold and the tilt envelope then judge. The recorded windows (RealFlight's and HIL's true
/// rates) all fit a lag under 3.2 ms or none, where the share is large whatever the weights,
/// so no recording tests the threshold on an airframe with a 15–40 ms lag
/// (`docs/findings/quiet-fit-cancels-short-lag.md`).
const CANCELLED_LAG_SHARE: f32 = 0.5;

/// Share of the variance of the rate's change that a lag on a coarse grid ([`COARSE_LAGS`])
/// explains and a quiet window's least squares doesn't ([`LagCheck`]), past which that fit has
/// lost the lag and the window takes the noisy window's path. Gyro noise under the noise gates
/// biases the least squares, whose terms include the measured rate: it still predicts the next
/// tick, but reads a 50 ms motor lag as 10 ticks of delay and a third of the acceleration, and
/// the design from it rings at the moment's limit. RealFlight's windows that lost the lag leave
/// 0.050–0.22 (the Quail X4's and the eXplora's roll, 11 windows), and those that read it 0.023
/// at most (Titan Cobra, QuadCopterX, the eXplora's pitch, HIL's true rates, 33 windows).
/// A window sent on wrongly costs 5 s of excitation and, still sent on at 8 s, the integrated
/// fit (about 16 s on a board); one kept wrongly flies a design that rings. A misread can leave
/// less than this limit; [`TRUSTED_LAG_S`] catches those
/// (`docs/findings/least-squares-loses-long-lag.md`).
const LOST_LAG_SHARE: f64 = 0.03;

/// The longest motor lag, in s, a quiet window's least squares is trusted to read under gyro
/// noise: when the coarse grid's best lag ([`LagCheck`]) is longer, the least squares counts as
/// having lost it, unless it's exact ([`EXACT_RESIDUAL_RADPS`]). The noise is in the measured
/// rate, one of the least squares' own terms, so it pulls the fitted lag toward 0 and hands the
/// rest to the delay; the grid runs on recorded moments only, so the noise doesn't bend its lag.
/// A misread can leave as little unexplained as a right fit ([`LOST_LAG_SHARE`]): the sim
/// QuadCopterX's 15 ms lag read as delay leaves a median of 0.006 or less (#1055).
///
/// Recorded windows the least squares reads right put the grid's lag at 0–7.5 ms (RealFlight's
/// QuadCopterX, Titan Cobra, and eXplora pitch, HIL's true rates). One QuadCopterX flight's roll
/// window, replayed from 303 start ticks, read 11.25 ms from 2 of them: a right fit sent on only
/// takes the longer path, to about the same model. Those that lost the lag put it at 25–128 ms,
/// and the sim's misreads at 11.25 ms or more. The grid has no lag between 7.5 and 11.25 ms, so
/// any limit there decides the same. Higher: a lag up to the limit is read as delay, and the
/// tune is cautious; lower: more right fits take the longer path.
///
/// A true lag near 9 ms lands on either side by the noise's seed, so the tuned rate P does too
/// (0.97–2.70 on the sim QuadCopterX's 9 ms); both ends met the step spec
/// (`docs/findings/least-squares-loses-long-lag.md`).
const TRUSTED_LAG_S: f32 = 0.010;

/// The least squares' residual, RMS per tick in rad/s, at or under which it is exact and keeps
/// its lag however long ([`TRUSTED_LAG_S`]): there is then too little noise to bias it far.
/// Noise-free sim windows sit under it, but for a few that ring at the moment's limit, and
/// 0.0005 rad/s of gyro noise over it. Between them the bias is small, not gone: at
/// 0.0001–0.0002 rad/s the sim's `heavy_quad` tunes to rate P 1.35–2.51 against 2.46 without
/// noise, within the step spec. No real gyro is expected to be that quiet, so on hardware every
/// axis with a lag past [`TRUSTED_LAG_S`] takes the integrated fit. Higher: at 0.001, the sim's
/// `quad_x` at 24 ms of delay and `quail_x4` miss the step spec under 0.0005 rad/s of noise.
const EXACT_RESIDUAL_RADPS: f32 = 0.0005;

/// Ticks of rate, moment, and excitation the probe records: 8.2 s at 250 Hz, past the copter's
/// 8 s noisy window. A longer window fits its first `WINDOW_CAPACITY` ticks.
pub(super) const WINDOW_CAPACITY: usize = 2048;

/// Time constant, in s, of the leaky integrator [`IntegratedFit`] runs both sides of its fit
/// through. Integrated, the target's gyro noise is mostly the current tick's, which no moment
/// commanded before it carries; per tick, the rate's change holds the last tick's noise too,
/// which the moment one tick on answered, and that fit read `quad_x`'s 10 ms delay as 1 to 8
/// ticks (rate P up to 2.3× the noise-free design's). Longer integrates more of the slow rate
/// drift into the target: at 0.1 and 0.2 s the delay read 3–4 ticks on every copter over 5
/// seeds, at 0.4 s some read 2, with rate P to 1.6× (#603).
const INTEGRATION_TC_S: f32 = 0.1;

/// The lags an [`IntegratedFit`] searches: 0, then `min_s` up to `max_s`, each `ratio` times
/// the last.
#[derive(Clone, Copy, Debug, PartialEq)]
struct LagGrid {
    min_s: f32,
    max_s: f32,
    ratio: f32,
    /// Whether the best point's lag is then [`Refine`]d between its neighbors.
    refined: bool,
}

/// The grid a noisy window's model comes from. The top is past the Alia 250's 0.17 s motors on
/// the sim.
const FINE_LAGS: LagGrid = LagGrid {
    min_s: 0.001,
    max_s: 0.5,
    ratio: 1.05,
    refined: true,
};

/// The grid [`LagCheck`] holds the least squares against, 10 lags: 0 and 5 to 128 ms. It only
/// has to come near the lag, not read it: on 11 RealFlight windows a grid at 10% steps
/// explained at most 0.01 more of the rate's change (RMS).
const COARSE_LAGS: LagGrid = LagGrid {
    min_s: 0.005,
    max_s: 0.15,
    ratio: 1.5,
    refined: false,
};

/// The square wave's half-periods, in s: 1.0 down to 0.2 by 0.1, then 0.6 down to 0.2,
/// repeating (PX4's sweep, `getIdentificationSignal`).
fn half_period_s(index: usize) -> f32 {
    // The first sweep's nine halves, 1.0 down to 0.2 s; then sweeps of five, 0.6 down to 0.2.
    const FIRST_SWEEP_HALVES: usize = 9;
    match index {
        0..FIRST_SWEEP_HALVES => 1.0 - 0.1 * index as f32,
        _ => 0.6 - 0.1 * ((index - FIRST_SWEEP_HALVES) % 5) as f32,
    }
}

/// Residuals within this share of the least count as tied in the least squares
/// ([`DelayFits`]), and the
/// shortest such delay wins, so rounding doesn't pick between near-equal delays (a 25 ms delay
/// fit at 6 or 7 ticks, #516). Wider favors delays too short, which design too hot a loop: on
/// QuadCopterX in RealFlight, 5% took 1 tick in 6 of 67 fits against 1 at 1%, and in run 35 a
/// 1-tick pick at 2.2% over the least designed roll rate P 1.79, which rang and failed its
/// stage (#529). [`IntegratedFit`] takes the least alone: gyro noise fills its residual, every
/// delay sits within 0.05% of the least, and any tie share took the shortest (#603).
const TIE_SHARE: f32 = 0.01;

/// Configures an [`IdentifyProbe`].
///
/// The amplitude is in the probed loop's setpoint units (rad/s on a rate loop), so there is no
/// `Default`; [`COPTER_IDENTIFY`](crate::tuning::autotune::COPTER_IDENTIFY) is the copter's.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct IdentifyConfig {
    /// Height of the square wave added to the setpoint, in setpoint units. Non-zero and
    /// finite: larger moves the vehicle further and lifts the response over noise.
    pub amplitude: f32,
    /// How long the axis is excited and recorded, in s. Positive and finite.
    pub duration_s: f32,
    /// Time constant of the washout taken off the square wave, in s (PX4: 0.2 s): each edge
    /// becomes a pulse that decays, so the setpoint offset averages near zero. Positive and
    /// finite.
    pub washout_tc_s: f32,
    /// How an [`IdentifyProbe`] goes on exciting a window that reads noisy, or close to it
    /// ([`IdentifyProbe`] says when), at `duration_s`, or whose fitted lag its own moment
    /// weights cancel or the lag check finds lost; `None` fits such a window as it stands (a
    /// noisy, cancelled, or lost one by the integrated fit). A [`WingIdentifyProbe`](crate::tuning::WingIdentifyProbe) doesn't
    /// extend.
    pub noisy: Option<IdentifyExtension>,
    /// Rows of the window the lag check, then the integrated fit, work through per
    /// [`IdentifyProbe::step`], the probe running meanwhile; `None` does both on the tick the
    /// excitation ends. The check of a quiet window takes about 160,000 rows on 3 s and 420,000
    /// on 8 s. A row is one tick of the window through one lag or one delay's sums:
    /// a noisy 8 s window takes about 5.5 million, the M7 at 400 MHz about 0.35 µs each (derived
    /// from the whole fit's time)
    /// (`docs/findings/ark-fpv-autotune-timing.md`), so a board that has 0.5 ms of its tick
    /// to spare takes 1,400 and fits in about 16 s. A desktop or a simulator fits the whole
    /// window in about 12 ms and takes `None`. A
    /// [`WingIdentifyProbe`](crate::tuning::WingIdentifyProbe) fits in one tick whatever it
    /// says.
    pub fit_rows_per_tick: Option<NonZeroUsize>,
}

/// More excitation for a window gyro noise fills: an axis whose noise hides its delay shows it
/// over a longer window at a larger amplitude.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct IdentifyExtension {
    /// Height of the square wave from `duration_s` on, in setpoint units. Non-zero and finite.
    pub amplitude: f32,
    /// The window's whole length once extended, in s. Finite and at least the config's
    /// `duration_s`; the probe records 8.2 s at 250 Hz and fits the first ticks of a longer one.
    pub duration_s: f32,
}

impl IdentifyConfig {
    /// Checks every field's stated requirement.
    ///
    /// # Examples
    ///
    /// ```
    /// use lapwing::tuning::autotune::COPTER_IDENTIFY;
    /// use lapwing::tuning::IdentifyConfig;
    ///
    /// assert!(COPTER_IDENTIFY.validate().is_ok());
    /// let bad = IdentifyConfig { duration_s: 0.0, ..COPTER_IDENTIFY };
    /// assert!(bad.validate().is_err());
    /// ```
    pub fn validate(&self) -> Result<(), InvalidConfig> {
        check(
            "amplitude",
            non_zero_finite(self.amplitude),
            "non-zero and finite",
        )?;
        check_positive("duration_s", self.duration_s)?;
        check_positive("washout_tc_s", self.washout_tc_s)?;
        let Some(noisy) = self.noisy else {
            return Ok(());
        };
        check(
            "noisy.amplitude",
            non_zero_finite(noisy.amplitude),
            "non-zero and finite",
        )?;
        check(
            "noisy.duration_s",
            noisy.duration_s.is_finite() && noisy.duration_s >= self.duration_s,
            "finite and at least duration_s",
        )
    }
}

fn non_zero_finite(value: f32) -> bool {
    value != 0.0 && value.is_finite()
}

/// A rate axis's response to its moment command, fitted in flight: the body rate one tick on
/// from the last two rates and three moments, `delay_ticks` back.
///
/// `y[k] = r₁·y[k−1] + r₂·y[k−2] + m₀·u[k−d] + m₁·u[k−d−1] + m₂·u[k−d−2]`, with `y` the body
/// rate in rad/s, `u` the normalized moment, `r` the [`rate_weights`](Self::rate_weights), `m`
/// the [`moment_weights`](Self::moment_weights), and `d` the delay. A body that integrates its
/// moment through one motor lag fits it with `r₁ = 1 + p`, `r₂ = −p`, `p` the lag's pole: the
/// form [`IdentifyProbe`] fits, its moment on one weight or, half a tick later, two equal ones.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RateModel {
    /// Weights of the last two body rates, `y[k−1]` and `y[k−2]`.
    pub rate_weights: [f32; 2],
    /// Weights of the moments `u[k−d]`, `u[k−d−1]`, and `u[k−d−2]`.
    pub moment_weights: [f32; 3],
    /// Ticks from a moment command to its first effect on the rate, at least 1.
    pub delay_ticks: usize,
    /// The tick the model steps at, in s: the mean `dt` it was fitted over.
    pub dt_s: f32,
}

impl RateModel {
    /// An axis that integrates its moment through one motor lag: `accel_radps2` of angular
    /// acceleration per unit moment once the lag settles, the lag's `lag_s`, and `delay_ticks`
    /// (at least 1) at `dt_s` a tick. The form an [`IdentifyProbe`] fits, here from the
    /// physics: `p = e^(−dt/lag)`, `r = [1 + p, −p]`, `m₀ = accel · (1 − p) · dt`.
    ///
    /// # Examples
    ///
    /// ```
    /// use lapwing::tuning::RateModel;
    ///
    /// let model = RateModel::lagged_integrator(27.0, 0.03, 1, 0.004);
    /// assert!((model.lag_s().unwrap() - 0.03).abs() < 1e-5);
    /// assert!((model.accel_radps2().unwrap() - 27.0).abs() < 1e-3);
    /// ```
    pub fn lagged_integrator(accel_radps2: f32, lag_s: f32, delay_ticks: usize, dt_s: f32) -> Self {
        let pole = libm::expf(-dt_s / lag_s);
        Self {
            rate_weights: [1.0 + pole, -pole],
            moment_weights: [accel_radps2 * (1.0 - pole) * dt_s, 0.0, 0.0],
            delay_ticks,
            dt_s,
        }
    }

    /// The motor lag's time constant, in s, from its pole `p = −r₂`: `−dt / ln p` for a pole
    /// in `(0, 1)`. A pole at or below 0 is a lag under a tick, which the delay absorbs, so 0
    /// (#563). `None` for a pole at or past 1, which grows rather than lags.
    ///
    /// # Examples
    ///
    /// ```
    /// use lapwing::tuning::RateModel;
    ///
    /// // A 30 ms lag at 250 Hz: p = e^(−0.004/0.03).
    /// let p = (-0.004f32 / 0.03).exp();
    /// let model = RateModel {
    ///     rate_weights: [1.0 + p, -p],
    ///     moment_weights: [0.1, 0.0, 0.0],
    ///     delay_ticks: 1,
    ///     dt_s: 0.004,
    /// };
    /// assert!((model.lag_s().unwrap() - 0.03).abs() < 1e-5);
    /// ```
    pub fn lag_s(&self) -> Option<f32> {
        let pole = -self.rate_weights[1];
        if pole >= 1.0 || pole.is_nan() {
            return None;
        }
        Some(if pole > 0.0 {
            -self.dt_s / libm::logf(pole)
        } else {
            0.0
        })
    }

    /// The model's frequency response at `w_radps`: body rate per unit moment, delay included,
    /// `(m₀ + m₁·z⁻¹ + m₂·z⁻²)·z⁻ᵈ / (1 − r₁·z⁻¹ − r₂·z⁻²)` at `z⁻¹ = e^(−jω·dt)`. Its phase
    /// starts near −90° (the body integrates its moment) and falls with the lag and the delay.
    ///
    /// # Examples
    ///
    /// ```
    /// use lapwing::tuning::RateModel;
    ///
    /// // An integrator alone, one tick of delay: about 1/(jω) per unit gain.
    /// let model = RateModel {
    ///     rate_weights: [1.0, 0.0],
    ///     moment_weights: [0.004, 0.0, 0.0],
    ///     delay_ticks: 1,
    ///     dt_s: 0.004,
    /// };
    /// let response = model.response(1.0);
    /// assert!((response.norm_sqr() - 1.0).abs() < 0.02);
    /// ```
    pub fn response(&self, w_radps: f32) -> Complex<f32> {
        let z1 = unit_delay(w_radps, self.dt_s);
        let [m0, m1, m2] = self.moment_weights;
        let [r1, r2] = self.rate_weights;
        let one = Complex::new(1.0, 0.0);
        let numerator = (one * m0 + z1 * m1 + z1 * z1 * m2) * z1.powu(self.delay_ticks as u32);
        numerator / (one - z1 * r1 - z1 * z1 * r2)
    }

    /// The axis's angular acceleration per unit moment once the lag has settled, in rad/s²:
    /// the moments' total weight over `(1 − p)·dt`, a pole at or below 0 taken as 0, as
    /// [`lag_s`](Self::lag_s) takes it. `None` without a lag.
    pub fn accel_radps2(&self) -> Option<f32> {
        self.lag_s()?;
        let pole = (-self.rate_weights[1]).max(0.0);
        Some(self.moment_effect() / ((1.0 - pole) * self.dt_s))
    }

    /// The moments' total weight: its sign is the sign of the axis's response to a held moment
    /// (`accel_radps2` divides it by a positive `(1 − p)·dt`, and the design holds a pole past
    /// 1 at 1). Negative, the model pushes the axis against the moment commanded.
    pub(crate) fn moment_effect(&self) -> f32 {
        self.moment_weights.iter().sum()
    }

    /// Whether the moment weights cancel the lag: their zero sits on or near the lag's pole,
    /// so the fit hardly depends on that pole and the lag it reads isn't measured. The share
    /// of the weights left at the pole, `|m₀ + m₁/p + m₂/p²| / (|m₀| + |m₁| + |m₂|)` with `p`
    /// the pole, is under [`CANCELLED_LAG_SHARE`]. A pole past 1 counts; no lag pole (at or
    /// below 0), a NaN, or weights that sum to nothing or to infinity don't.
    fn lag_is_cancelled(&self) -> bool {
        let pole = -self.rate_weights[1];
        // No lag pole: the delay absorbs a lag under a tick. A NaN pole reads NaN at the pole
        // below, which isn't under the share.
        if pole <= 0.0 {
            return false;
        }
        let [m0, m1, m2] = self.moment_weights;
        let at_pole = (m0 + m1 / pole + m2 / (pole * pole)).abs();
        let total = m0.abs() + m1.abs() + m2.abs();
        at_pole < CANCELLED_LAG_SHARE * total
    }
}

/// `z⁻¹ = e^(−jω·dt)`: one tick's delay at `w_radps`.
pub(crate) fn unit_delay(w_radps: f32, dt_s: f32) -> Complex<f32> {
    let angle = -w_radps * dt_s;
    Complex::new(libm::cosf(angle), libm::sinf(angle))
}

/// Why an [`IdentifyProbe`] gave up.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[non_exhaustive]
pub enum IdentifyAbort {
    /// The fit couldn't be solved: the window was too short, or the excitation didn't move the
    /// moment enough to tell its terms apart.
    Unexcited,
    /// Over a fifth of the window's moments sat at the rate loop's limit, and the least squares
    /// left it noisy or lost its motor lag: a clipped moment isn't the one the airframe felt, so
    /// the integrated fit can't read it, and the least squares reads the noise as the airframe.
    /// Lower gains unclip it.
    Saturated,
}

/// Where an [`IdentifyProbe`] stands.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum IdentifyStatus {
    /// Exciting and recording, or fitting what it recorded.
    Running {
        /// Time since the excitation began, in s.
        elapsed_s: f32,
        /// Whether the excitation has ended and a check or fit of the window runs over ticks
        /// ([`IdentifyConfig::fit_rows_per_tick`]), the probe offsetting nothing. While an
        /// extension is left, the lag check runs with this `false`, the excitation going on.
        fitting: bool,
    },
    /// The fitted model.
    Done(RateModel),
    /// Gave up.
    Aborted(IdentifyAbort),
}

/// Excites one loop with a square wave on its setpoint while recording its axis's body rate and
/// moment command, then fits a [`RateModel`] to them.
///
/// Each tick the host hands it the axis's body rate and the moment it commanded on the last
/// tick; the probe returns the offset to add to the loop's setpoint. Every loop stays closed, so
/// the fit sees the airframe through its own controllers.
///
/// The fit asks how the moment commanded, through a motor lag and a delay, accelerates the
/// axis. It first fits the rate's change per tick by least squares to the last two rates and
/// the recorded moments at each delay from 1 to [`MAX_DELAY_TICKS`], keeping the delay with
/// the least residual (the shortest of a near-tie) among those whose moment pushes the axis
/// the way it was pushed (among all when none does). That is exact without noise, unless a
/// slow torque the fit has no term for (drag following sideways speed) meets a short motor
/// lag: the fit then reads the lag as a long one that a zero of its own moment weights
/// cancels (under half their weight left at the lag's pole), and the probe treats the window
/// as noisy, unless its moments clip.
///
/// Gyro noise too small to call the window noisy can still cost that fit a long motor lag: it
/// predicts each tick well from the measured rates before it, but reads the lag as delay and
/// the acceleration low, and a design from it rings at the moment's limit. So a quiet window's
/// model is checked before it's kept: run on the recorded moments alone (a
/// [free run](https://github.com/wboayue/lapwing/blob/main/docs/glossary.md)), it must explain
/// the rate about as well as the best plain lag and delay on a coarse grid. When the lag
/// explains over 0.03 more of the variance of the rate's change, or is over 10 ms and the least
/// squares isn't exact (it leaves over 0.0005 rad/s a tick), the probe treats the window as
/// noisy, or aborts one whose moments clip. So an axis with a motor lag past 10 ms takes the
/// longer excitation and the integrated fit from about 0.0003 rad/s of gyro noise.
///
/// In closed loop, though, the gyro noise is in the measured rate, and the moment carries the
/// controller's answer to it, so that fit reads the noise as part of the airframe. When it
/// leaves more than 0.017 rad/s of the rate's change per tick unexplained (RMS), or more than
/// 0.68 of it (the excitation moving the axis less than the noise does: every delay then fits
/// about as well, and the shortest wins), the window is noisy: the probe goes on exciting it to
/// the config's [`noisy`](IdentifyConfig::noisy) length and amplitude, and classifies it again
/// at the end. A window that leaves more than 0.55 of it, the excitation barely lifting the axis
/// over the noise, is excited longer the same way before the least squares is trusted with
/// it. If it's still noisy at the end, the probe fits it another way. It filters the
/// recorded moment through each lag on a grid and each delay, half ticks included, and fits the
/// rate to it (a gain and a constant for the trim), with both sides integrated: the measured
/// rate only the target, so the noise in it doesn't bend the airframe's terms, and the
/// integration keeps most of the target's noise out of the moments it's fitted to (a
/// [leaky integrator](https://github.com/wboayue/lapwing/blob/main/docs/glossary.md)).
/// Gyro noise still fills that fit's residual, so the delay with the least residual wins
/// outright. A noisy window whose moments mostly sit at
/// the rate loop's limit (a start that rings) aborts, as no fit reads a clipped moment
/// through noise.
///
/// The probe records the window into its lent [`ProbeBuffer`], feeding the least squares'
/// sums a tick at a time as it records (about 15 µs a tick on the ARK FPV's M7, derived from
/// the whole fit's time), and solves
/// them on the tick the excitation ends. A noisy window's integrated fit (129 lags, zero and
/// 128 from 1 ms to 500 ms, × 20 delays over an 8 s window, about 5.5 million rows) takes about 12 ms on a desktop and
/// 1.8 s on the M7 with its FPU (`docs/findings/ark-fpv-autotune-timing.md`): it runs on the
/// tick the excitation ends, or [`fit_rows_per_tick`](IdentifyConfig::fit_rows_per_tick) rows
/// a tick from there, the probe running until it's fitted. The check of a quiet window (10
/// lags × 20 delays, about 160,000 rows on 3 s) is worked through the same way, the excitation
/// going on meanwhile while the window can still be extended. A non-finite rate or moment is
/// recorded as the last finite one for the integrated fit; the least squares skips that tick
/// and the next `MAX_DELAY_TICKS + 2` while its history refills.
///
/// # Examples
///
/// ```
/// use lapwing::tuning::autotune::COPTER_IDENTIFY;
/// use lapwing::tuning::{IdentifyProbe, IdentifyStatus, ProbeBuffer};
///
/// let buffer = Box::leak(Box::new(ProbeBuffer::new()));
/// let mut probe = IdentifyProbe::new(COPTER_IDENTIFY, buffer);
/// // The square wave starts high: the first tick's offset is the step less its washout.
/// let offset = probe.step(0.004, 0.0, 0.0);
/// assert!(offset > 0.0 && offset <= COPTER_IDENTIFY.amplitude);
/// assert!(matches!(probe.status(), IdentifyStatus::Running { .. }));
/// ```
#[derive(Debug, PartialEq)]
pub struct IdentifyProbe {
    duration_s: f32,
    /// The extension still to come; `None` once taken or when there's none.
    noisy: Option<IdentifyExtension>,
    status: IdentifyStatus,
    sweep: SquareSweep,
    window: Window,
    /// [`IdentifyConfig::fit_rows_per_tick`], `usize::MAX` for the whole fit.
    fit_rows_per_tick: usize,
}

impl IdentifyProbe {
    /// A probe ready to run, recording into `buffer` (cleared first).
    ///
    /// # Panics
    ///
    /// If `config` is invalid ([`IdentifyConfig::validate`]).
    pub fn new(config: IdentifyConfig, buffer: &'static mut ProbeBuffer) -> Self {
        if let Err(error) = config.validate() {
            panic!("invalid IdentifyConfig: {error}");
        }
        IdentifyProbe {
            duration_s: config.duration_s,
            noisy: config.noisy,
            status: IdentifyStatus::Running {
                elapsed_s: 0.0,
                fitting: false,
            },
            sweep: SquareSweep::new(config.amplitude, config.washout_tc_s),
            window: Window::new(buffer),
            fit_rows_per_tick: config
                .fit_rows_per_tick
                .map_or(usize::MAX, NonZeroUsize::get),
        }
    }

    /// Advances the probe by `dt` seconds with the axis's body rate this tick (rad/s) and its
    /// moment command on the last tick, and returns the offset to add to the loop's setpoint
    /// (0 once the excitation has ended). Fits the model when the excitation ends, past the
    /// config's `duration_s` when the window reads noisy or close to it there, or its fit lost
    /// the motor lag: over the ticks the check and the integrated fit's [`fit_rows_per_tick`](IdentifyConfig::fit_rows_per_tick)
    /// take, the probe running until it's fitted.
    ///
    /// # Panics
    ///
    /// If `dt` is not positive and finite.
    pub fn step(&mut self, dt: f32, rate_radps: f32, last_moment: f32) -> f32 {
        assert_dt(dt);
        let IdentifyStatus::Running { elapsed_s, fitting } = self.status else {
            return 0.0;
        };
        let elapsed_s = elapsed_s + dt;
        self.status = IdentifyStatus::Running { elapsed_s, fitting };
        if fitting {
            self.advance_fit(elapsed_s);
            return 0.0;
        }
        let offset = self.sweep.next(dt, elapsed_s);
        self.window.record(dt, rate_radps, last_moment, offset);
        if self.window.is_checking() {
            self.advance_check(elapsed_s);
        } else if elapsed_s >= self.duration_s {
            self.fit(elapsed_s);
        }
        offset
    }

    /// Takes the window as it reads at the end of the excitation ([`classify`]): a noisy or
    /// marginal one goes on being excited, once, and a quiet one's lag is checked before its
    /// least squares is kept.
    fn fit(&mut self, elapsed_s: f32) {
        match self.window.classify() {
            Err(abort) => self.status = IdentifyStatus::Aborted(abort),
            Ok(Fit::Integrated) => self.excite_longer_or_integrate(elapsed_s),
            Ok(Fit::Marginal(_)) if self.excite_longer(elapsed_s) => {}
            Ok(Fit::Recorded(fitted) | Fit::Marginal(fitted)) => {
                self.window.start_check(fitted);
                // While the check may still ask for a longer window the excitation goes on, so
                // the window has no gap.
                self.status = IdentifyStatus::Running {
                    elapsed_s,
                    fitting: self.noisy.is_none(),
                };
                self.advance_check(elapsed_s);
            }
        }
    }

    /// Goes on exciting the window to the extension's length and amplitude; `false` once the
    /// extension is spent, there is none, or it ends no later than now.
    fn excite_longer(&mut self, elapsed_s: f32) -> bool {
        let Some(noisy) = self.noisy.take() else {
            return false;
        };
        self.duration_s = noisy.duration_s;
        self.sweep.amplitude = noisy.amplitude;
        elapsed_s < self.duration_s
    }

    /// Goes on exciting the window or, once it can't, starts the integrated fit.
    fn excite_longer_or_integrate(&mut self, elapsed_s: f32) {
        if self.excite_longer(elapsed_s) {
            return;
        }
        self.window.start_integrated();
        self.status = IdentifyStatus::Running {
            elapsed_s,
            fitting: true,
        };
        self.advance_integrated();
    }

    /// Works the fit the ended excitation left running a tick further.
    fn advance_fit(&mut self, elapsed_s: f32) {
        if self.window.is_checking() {
            self.advance_check(elapsed_s);
        } else {
            self.advance_integrated();
        }
    }

    /// Works [`fit_rows_per_tick`](IdentifyConfig::fit_rows_per_tick) rows further through
    /// the lag check: once done, the probe ends with the least squares' model, or takes the
    /// noisy window's path when that lost the lag.
    fn advance_check(&mut self, elapsed_s: f32) {
        match self.window.advance_check(self.fit_rows_per_tick) {
            None => {}
            Some(Checked::Kept(model)) => self.status = IdentifyStatus::Done(model),
            Some(Checked::LagLost) => self.excite_longer_or_integrate(elapsed_s),
            Some(Checked::Clipped) => {
                self.status = IdentifyStatus::Aborted(IdentifyAbort::Saturated);
            }
        }
    }

    /// Works [`fit_rows_per_tick`](IdentifyConfig::fit_rows_per_tick) rows further through
    /// the integrated fit, and ends the probe with its model once it's done.
    fn advance_integrated(&mut self) {
        let Some(model) = self.window.advance_integrated(self.fit_rows_per_tick) else {
            return;
        };
        self.status = match model {
            Some(model) => IdentifyStatus::Done(model),
            None => IdentifyStatus::Aborted(IdentifyAbort::Unexcited),
        };
    }

    /// Where the probe stands.
    pub fn status(&self) -> IdentifyStatus {
        self.status
    }

    /// Ends the probe and hands back its buffer.
    pub fn into_buffer(self) -> &'static mut ProbeBuffer {
        self.window.buffer
    }
}

/// PX4's shrinking square wave ([`half_period_s`]), less its washout: each edge a pulse that
/// decays over the washout's time constant.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct SquareSweep {
    amplitude: f32,
    washout_tc_s: f32,
    /// When the next edge falls, in s since the start, and its index.
    next_edge_s: f32,
    edge: usize,
    /// Whether the wave is at its amplitude (else 0).
    high: bool,
    /// The wave through a low-pass at the washout's time constant, in setpoint units.
    washout: f32,
}

impl SquareSweep {
    pub(super) fn new(amplitude: f32, washout_tc_s: f32) -> Self {
        SquareSweep {
            amplitude,
            washout_tc_s,
            next_edge_s: half_period_s(0),
            edge: 0,
            high: true,
            washout: 0.0,
        }
    }

    /// The offset at `elapsed_s`, `dt` after the last call.
    pub(super) fn next(&mut self, dt: f32, elapsed_s: f32) -> f32 {
        while elapsed_s >= self.next_edge_s {
            self.edge += 1;
            self.next_edge_s += half_period_s(self.edge);
            self.high = !self.high;
        }
        let square = if self.high { self.amplitude } else { 0.0 };
        self.washout = lagged(self.washout, square, dt, self.washout_tc_s);
        square - self.washout
    }
}

/// The recorded window, in its [`ProbeBuffer`]: each tick's body rate, the moment commanded
/// on the tick before, and the excitation offset returned for the tick; the buffer's last row
/// is the integrated fit's scratch, and its [`FitScratch`] the fits' sums and progress.
#[derive(Debug, PartialEq)]
struct Window {
    buffer: &'static mut ProbeBuffer,
    len: usize,
    /// Sum of the recorded ticks' `dt`, in s.
    duration_s: f32,
}

/// A recorded window's samples, as the fits read them.
struct Samples<'a> {
    rates_radps: &'a [f32; WINDOW_CAPACITY],
    moments: &'a [f32; WINDOW_CAPACITY],
    /// Kept for the tests, which check the excitation it records.
    #[cfg_attr(not(test), allow(dead_code))]
    offsets: &'a [f32; WINDOW_CAPACITY],
    /// Ticks whose rate or moment wasn't finite, recorded as the last finite one.
    #[cfg_attr(not(test), allow(dead_code))]
    held: &'a [bool; WINDOW_CAPACITY],
    len: usize,
    duration_s: f32,
}

impl Samples<'_> {
    /// Whether more than [`SATURATED_SHARE`] of the moments sit at the rate loop's limit.
    fn clips(&self) -> bool {
        let saturated = self.moments[..self.len]
            .iter()
            .filter(|moment| moment.abs() >= SATURATED_MOMENT)
            .count();
        saturated as f32 > SATURATED_SHARE * self.len as f32
    }

    /// The window's mean tick, in s.
    fn dt_s(&self) -> f32 {
        self.duration_s / self.len.max(1) as f32
    }
}

impl Window {
    fn new(buffer: &'static mut ProbeBuffer) -> Self {
        buffer.clear();
        Window {
            buffer,
            len: 0,
            duration_s: 0.0,
        }
    }

    /// Records a tick, a non-finite rate or moment as the last finite one (0 before any), and
    /// adds it to the least squares' sums, which skip a held tick; past [`WINDOW_CAPACITY`]
    /// ticks, records nothing.
    fn record(&mut self, dt: f32, rate_radps: f32, last_moment: f32, offset: f32) {
        let index = self.len;
        if index == WINDOW_CAPACITY {
            return;
        }
        let held = |value: f32, values: &[f32; WINDOW_CAPACITY]| {
            if value.is_finite() {
                value
            } else {
                index.checked_sub(1).map_or(0.0, |last| values[last])
            }
        };
        let [rates_radps, moments, offsets, _] = &mut self.buffer.rows;
        rates_radps[index] = held(rate_radps, rates_radps);
        moments[index] = held(last_moment, moments);
        offsets[index] = offset;
        let finite = rate_radps.is_finite() && last_moment.is_finite();
        self.buffer.flags[index] = !finite;
        // A held tick goes in as not finite, which restarts the history past it.
        let fitted_rate_radps = if finite { rate_radps } else { f32::NAN };
        self.buffer
            .fit
            .recorded
            .record(fitted_rate_radps, moments[index]);
        self.len += 1;
        self.duration_s += dt;
    }

    /// The fit the window takes as it stands ([`classify`]).
    fn classify(&mut self) -> Result<Fit, IdentifyAbort> {
        let (samples, _, fit) = self.split();
        classify(&samples, fit.recorded.solve(samples.dt_s()))
    }

    /// Starts the integrated fit over the window as it stands.
    fn start_integrated(&mut self) {
        let (samples, _, fit) = self.split();
        fit.integrated = IntegratedFit::start(&samples, FINE_LAGS);
    }

    /// Starts checking the least squares' `fitted` over the window as it stands ([`LagCheck`]);
    /// ticks recorded from here on aren't part of it.
    fn start_check(&mut self, fitted: RecordedFit) {
        let (samples, _, fit) = self.split();
        fit.check = Some(LagCheck::start(&samples, fitted));
    }

    fn is_checking(&self) -> bool {
        self.buffer.fit.check.is_some()
    }

    /// Works up to `rows` rows further through the lag check: its outcome once it's done, else
    /// `None`.
    fn advance_check(&mut self, rows: usize) -> Option<Checked> {
        let (samples, scratch, fit) = self.split();
        let checked = fit.check.as_mut()?.advance(samples, scratch, rows)?;
        fit.check = None;
        Some(checked)
    }

    /// Works up to `rows` rows further through the integrated fit: its model once it's done
    /// (`None` when no delay solved), else `None`.
    fn advance_integrated(&mut self, rows: usize) -> Option<Option<RateModel>> {
        let (samples, scratch, fit) = self.split();
        fit.integrated.advance(&samples, scratch, rows)
    }

    /// The samples, the scratch the integrated fit fills, and the fits' sums and progress.
    fn split(&mut self) -> (Samples<'_>, &mut [f32; WINDOW_CAPACITY], &mut FitScratch) {
        let ProbeBuffer { rows, flags, fit } = &mut *self.buffer;
        let [rates_radps, moments, offsets, scratch] = rows;
        let samples = Samples {
            rates_radps,
            moments,
            offsets,
            held: flags,
            len: self.len,
            duration_s: self.duration_s,
        };
        (samples, scratch, fit)
    }
}

/// What an [`IdentifyProbe`] keeps in its [`ProbeBuffer`] beside the window, about 3 KB:
/// the least squares' sums, fed as ticks arrive, and the lag check's and the integrated fit's
/// progress. No
/// stabilizer holds it (`docs/architecture/autotune.md`, the probe buffer).
#[derive(Clone, Debug, PartialEq)]
pub(super) struct FitScratch {
    recorded: DelayFits,
    /// The check of the least squares under way.
    check: Option<LagCheck>,
    integrated: IntegratedFit,
}

impl FitScratch {
    /// Empty sums, no fit under way; `const`, for [`ProbeBuffer::new`].
    pub(super) const fn new() -> Self {
        FitScratch {
            recorded: DelayFits::new(),
            check: None,
            integrated: IntegratedFit::idle(),
        }
    }
}

/// The [`RateModel`] fitted to `window`, by the fit [`classify`] and [`LagCheck`] pick, each
/// whole.
#[cfg(test)]
fn fit_window(window: &mut Window) -> Result<RateModel, IdentifyAbort> {
    match window.classify()? {
        Fit::Recorded(fitted) | Fit::Marginal(fitted) => {
            window.start_check(fitted);
            match window.advance_check(usize::MAX) {
                Some(Checked::Kept(model)) => return Ok(model),
                Some(Checked::Clipped) => return Err(IdentifyAbort::Saturated),
                Some(Checked::LagLost) | None => {}
            }
        }
        Fit::Integrated => {}
    }
    window.start_integrated();
    window
        .advance_integrated(usize::MAX)
        .flatten()
        .ok_or(IdentifyAbort::Unexcited)
}

/// The fit a window takes.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Fit {
    /// Quiet: the least squares' model, once [`LagCheck`] finds it kept the lag.
    Recorded(RecordedFit),
    /// Quiet, but close enough to noisy that the least squares may read the delay short: its
    /// model, which a window the probe can still extend is excited longer before it trusts
    /// ([`EXTEND_UNEXPLAINED_SHARE`]).
    Marginal(RecordedFit),
    /// Noisy: the integrated fit ([`IntegratedFit`]).
    Integrated,
}

/// By least squares on the recorded moments (`recorded`, from [`DelayFits`]), marginal when
/// that fit leaves more than [`EXTEND_UNEXPLAINED_SHARE`] of the rate's change unexplained,
/// unless it leaves more than [`NOISY_RESIDUAL_RADPS`], or more than
/// [`NOISY_UNEXPLAINED_SHARE`] of the rate's change, when the integrated fit fits it instead,
/// or the window aborts as saturated if more than [`SATURATED_SHARE`] of its moments sit at
/// the rate loop's limit. A quiet window whose fitted lag its own moment weights cancel
/// ([`RateModel::lag_is_cancelled`]) takes the integrated fit too, unless it clips.
/// Unexcited when the least squares doesn't solve.
fn classify(window: &Samples, recorded: Option<RecordedFit>) -> Result<Fit, IdentifyAbort> {
    let recorded = recorded.ok_or(IdentifyAbort::Unexcited)?;
    let clips = window.clips();
    if recorded.is_noisy() {
        return if clips {
            Err(IdentifyAbort::Saturated)
        } else {
            Ok(Fit::Integrated)
        };
    }
    // A clipped window goes on to the lag check, which aborts it only if a lag explains it
    // better: aborting it here lowers a ringing start for nothing, and on the sim's one such
    // case (a 50 ms delay past the fit's reach, ringing at ±1) the integrated fit ends the same
    // after 5 s more of it.
    if !clips && recorded.model.lag_is_cancelled() {
        return Ok(Fit::Integrated);
    }
    if recorded.leaves_unexplained(EXTEND_UNEXPLAINED_SHARE) {
        return Ok(Fit::Marginal(recorded));
    }
    Ok(Fit::Recorded(recorded))
}

/// Asks whether a quiet window's least squares kept the motor lag. The lag is lost when either
/// answer says so:
///
/// 1. Does its model, given only the recorded moments (a
///    [free run](https://github.com/wboayue/lapwing/blob/main/docs/glossary.md)), reproduce how
///    the rate moved about as well as a plain lag and delay do?
/// 2. Is the best plain lag short enough ([`TRUSTED_LAG_S`]) for the least squares to read
///    through gyro noise, or the least squares exact ([`EXACT_RESIDUAL_RADPS`])?
///
/// The least squares predicts one tick from the measured rates before it, which a wrong model
/// does nearly as well as the right one. Run on the moments alone, a model that lost the lag
/// moves at the wrong time and by the wrong amount. A short lag read as delay moves it nearly
/// right, though, so the first question misses it and the second asks how long the lag is. Both
/// sides are compared as the integrated
/// fit compares them ([`GainPass`]: integrated, each with its own gain and constant), against
/// the best lag and delay on [`COARSE_LAGS`]; past [`LOST_LAG_SHARE`] the lag is lost.
///
/// Works through a budget of rows at a time, as [`IntegratedFit`] does: about 160,000 rows on a
/// 3 s window and 420,000 on 8 s, against 5.5 million for that fit of an 8 s one.
#[derive(Clone, Copy, Debug, PartialEq)]
struct LagCheck {
    model: RateModel,
    /// Whether the least squares is exact on the window ([`RecordedFit::is_exact`]).
    exact: bool,
    /// Ticks of the window when the check started.
    len: usize,
    /// The least squares' model on the moments alone.
    free_run: Pass,
    /// What the free run left unexplained, once it's through.
    left: Option<Unexplained>,
    /// The coarse grid, worked through after the free run.
    grid: IntegratedFit,
}

/// What a [`LagCheck`] found.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Checked {
    /// The least squares kept the lag, or no lag on the grid solved to say otherwise: its
    /// model.
    Kept(RateModel),
    /// The least squares lost the lag: one on the grid explains more of the window, or is longer
    /// than the least squares reads through noise.
    LagLost,
    /// The same, but the window clips ([`Samples::clips`]), so no fit reads its lag.
    Clipped,
}

impl LagCheck {
    /// A check of `fitted`'s model over `window` from its first row.
    fn start(window: &Samples, fitted: RecordedFit) -> Self {
        let model = fitted.model;
        LagCheck {
            model,
            exact: fitted.is_exact(),
            len: window.len,
            free_run: Pass::free_run(&model),
            left: None,
            grid: IntegratedFit::start(window, COARSE_LAGS),
        }
    }

    /// Works up to `rows` rows further, `accel` the lagged moment's scratch: the outcome once
    /// the check is done, else `None`. `window` may have grown since the check started.
    fn advance(
        &mut self,
        window: Samples,
        accel: &mut [f32; WINDOW_CAPACITY],
        rows: usize,
    ) -> Option<Checked> {
        let window = Samples {
            len: self.len,
            ..window
        };
        let kept = Some(Checked::Kept(self.model));
        if window.len <= FIRST_ROW + 1 {
            return kept;
        }
        let mut rows_left = rows;
        let left = loop {
            if let Some(left) = self.left {
                break left;
            }
            if rows_left == 0 {
                return None;
            }
            let delay = Delay {
                ticks: self.model.delay_ticks,
                half: false,
            };
            let integrator = self.grid.integrator;
            let (used, fit) = self
                .free_run
                .run(&window, accel, integrator, delay, rows_left);
            rows_left -= used;
            if fit.is_some() {
                self.left = self.free_run.unexplained();
                if self.left.is_none() {
                    return kept;
                }
            }
        };
        // `None` when no lag solved: nothing says the least squares is wrong.
        let Some(best) = self.grid.advance(&window, accel, rows_left)? else {
            return kept;
        };
        let explains_more = self
            .grid
            .residual()
            .is_some_and(|least| left.residual - f64::from(least) > LOST_LAG_SHARE * left.change);
        let has_long_lag = best.lag_s().is_some_and(|lag_s| lag_s > TRUSTED_LAG_S);
        let lost = explains_more || (has_long_lag && !self.exact);
        match lost {
            false => kept,
            true if window.clips() => Some(Checked::Clipped),
            true => Some(Checked::LagLost),
        }
    }
}

/// What a [`GainPass`] left unexplained of the integrated rate change, both as sums of squares.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Unexplained {
    residual: f64,
    /// The rate change's own, about its constant.
    change: f64,
}

/// The [`RateModel`] fitted to the recorded moments through each lag and delay, both sides
/// integrated ([`IdentifyProbe`] says how), at the delay with the least residual among those
/// pushing the right way ([`delay_to_fit`]), worked through a budget of rows at a time.
///
/// Each lag on its [`LagGrid`] ([`GridPoint`]) runs the window's moments through it into the
/// scratch ([`LagPass`]), then fits the rate to that at each delay ([`GainPass`]), keeping each
/// delay's best; on [`FINE_LAGS`] the chosen delay's lag is then [`Refine`]d between its grid
/// neighbors. Every pass takes a row per tick of the window, so a budget of rows bounds a
/// call's work wherever it lands, and the sums carry across calls in the order one call adds
/// them: any budget fits the same model, bit for bit.
#[derive(Clone, Copy, Debug, PartialEq)]
struct IntegratedFit {
    /// The window's mean tick, in s.
    dt_s: f32,
    grid: LagGrid,
    integrator: Integrator,
    /// Each delay's best grid fit so far, shortest first ([`Delay::at`]).
    best: [Option<LagFit>; DELAY_STEPS],
    stage: FitStage,
}

/// Where an [`IntegratedFit`] stands.
#[derive(Clone, Copy, Debug, PartialEq)]
enum FitStage {
    /// On the grid at `point`, its pass at the `step`-th delay; `previous_pole` is the grid's
    /// pole before it (0 at the first), the lower end of its bracket.
    Grid {
        point: GridPoint,
        previous_pole: f32,
        step: usize,
        pass: Pass,
    },
    /// Refining the chosen delay's lag.
    Refine(Refine),
    /// Fitted: the model, `None` when no delay solved; also before any fit starts.
    Done(Option<RateModel>),
}

/// The first tick every delay's two moment terms and the rate's last tick reach: where a
/// [`GainPass`] starts.
const FIRST_ROW: usize = MAX_DELAY_TICKS + 1;

impl IntegratedFit {
    /// No fit under way; `const`, for [`ProbeBuffer::new`].
    const fn idle() -> Self {
        IntegratedFit {
            dt_s: 0.0,
            grid: FINE_LAGS,
            integrator: Integrator { carry: 0.0 },
            best: [None; DELAY_STEPS],
            stage: FitStage::Done(None),
        }
    }

    /// A fit of `window` over the lags of `grid` from its first row; done at once, with no
    /// model, when the window is too short to fit any delay.
    fn start(window: &Samples, grid: LagGrid) -> Self {
        let dt_s = window.dt_s();
        let stage = if window.len <= FIRST_ROW + 1 {
            FitStage::Done(None)
        } else {
            FitStage::Grid {
                point: GridPoint::Zero,
                previous_pole: 0.0,
                step: 0,
                pass: Pass::at(GridPoint::Zero.pole(dt_s)),
            }
        };
        IntegratedFit {
            dt_s,
            grid,
            integrator: Integrator::new(dt_s),
            best: [None; DELAY_STEPS],
            stage,
        }
    }

    /// The residual the grid's fit leaves at the delay [`delay_to_fit`] picks; `None` when no
    /// delay solved.
    fn residual(&self) -> Option<f32> {
        self.chosen().map(|(_, fit)| fit.residual)
    }

    /// Works up to `rows` rows further, `accel` the lagged moment's scratch: the model once
    /// the fit is done (`None` inside when no delay solved), else `None`. `window` is the one
    /// the fit started on.
    fn advance(
        &mut self,
        window: &Samples,
        accel: &mut [f32; WINDOW_CAPACITY],
        rows: usize,
    ) -> Option<Option<RateModel>> {
        let mut rows_left = rows;
        loop {
            if let FitStage::Done(model) = self.stage {
                return Some(model);
            }
            if rows_left == 0 {
                return None;
            }
            rows_left -= self.work(window, accel, rows_left);
        }
    }

    /// Runs the current pass for up to `rows` rows, and moves on once its gain is fitted;
    /// returns the rows run.
    fn work(&mut self, window: &Samples, accel: &mut [f32; WINDOW_CAPACITY], rows: usize) -> usize {
        match self.stage {
            FitStage::Grid {
                point,
                previous_pole,
                step,
                mut pass,
            } => {
                let (used, fit) = pass.run(window, accel, self.integrator, Delay::at(step), rows);
                self.stage = match fit {
                    None => FitStage::Grid {
                        point,
                        previous_pole,
                        step,
                        pass,
                    },
                    Some(fit) => self.on_grid(point, previous_pole, step, pass.pole(), fit),
                };
                used
            }
            FitStage::Refine(mut refine) => {
                let (used, fit) =
                    refine
                        .pass
                        .run(window, accel, self.integrator, refine.delay, rows);
                self.stage = match fit {
                    None => FitStage::Refine(refine),
                    Some(fit) => refine.next(fit, self.dt_s),
                };
                used
            }
            FitStage::Done(_) => 0,
        }
    }

    /// Keeps the `step`-th delay's `fit` at `point` (pole `pole`) if it's that delay's best
    /// so far, bracketed by its grid neighbors' poles, then goes on to the next delay, the
    /// next point, or, past the grid's last, the refine.
    fn on_grid(
        &mut self,
        point: GridPoint,
        previous_pole: f32,
        step: usize,
        pole: f32,
        fit: Option<LagFit>,
    ) -> FitStage {
        let next = point.next(self.grid);
        let next_pole = next.map_or(pole, |next| next.pole(self.dt_s));
        let best = &mut self.best[step];
        if let Some(fit) = fit
            && best.is_none_or(|kept| fit.residual < kept.residual)
        {
            *best = Some(LagFit {
                bracket: [previous_pole, next_pole],
                ..fit
            });
        }
        if step + 1 < DELAY_STEPS {
            return FitStage::Grid {
                point,
                previous_pole,
                step: step + 1,
                pass: Pass::Gain {
                    pole,
                    gain: GainPass::new(Delay::at(step + 1)),
                },
            };
        }
        match next {
            Some(next) => FitStage::Grid {
                point: next,
                previous_pole: pole,
                step: 0,
                pass: Pass::at(next_pole),
            },
            None => self.after_grid(),
        }
    }

    /// The refine of the delay [`delay_to_fit`] picks from the grid's best fits, or done: with
    /// that fit's model on a grid that isn't refined, and with none when no delay solved.
    fn after_grid(&self) -> FitStage {
        match self.chosen() {
            Some((delay, fit)) if self.grid.refined => FitStage::Refine(Refine::new(delay, fit)),
            Some((delay, fit)) => FitStage::Done(Some(fit.model(delay, self.dt_s))),
            None => FitStage::Done(None),
        }
    }

    /// The delay [`delay_to_fit`] picks from the grid's best fits, with its fit.
    fn chosen(&self) -> Option<(Delay, LagFit)> {
        let effects = self.best.map(|fit| fit.map(|fit| (fit.gain, fit.residual)));
        let step = delay_to_fit(&effects, 0.0)? - 1;
        Some((Delay::at(step), self.best[step]?))
    }
}

/// A point on a [`LagGrid`]: a lag of 0 (pole 0), then each lag `τ` (pole `e^(−dt/τ)`).
#[derive(Clone, Copy, Debug, PartialEq)]
enum GridPoint {
    Zero,
    Lag { lag_s: f32 },
}

impl GridPoint {
    /// The point's pole at ticks of `dt_s`.
    fn pole(self, dt_s: f32) -> f32 {
        match self {
            GridPoint::Zero => 0.0,
            GridPoint::Lag { lag_s } => libm::expf(-dt_s / lag_s),
        }
    }

    /// The next point up `grid`; `None` past its longest lag.
    fn next(self, grid: LagGrid) -> Option<Self> {
        let lag_s = match self {
            GridPoint::Zero => grid.min_s,
            GridPoint::Lag { lag_s } => lag_s * grid.ratio,
        };
        (lag_s <= grid.max_s).then_some(GridPoint::Lag { lag_s })
    }
}

/// One pole's work: the window's moment through its lag into the scratch, then a delay's gain
/// on it.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Pass {
    Lag(LagPass),
    /// The gain on the lagged moment of pole `pole`, already in the scratch.
    Gain {
        pole: f32,
        gain: GainPass,
    },
}

impl Pass {
    /// A pass at `pole` from its first row.
    fn at(pole: f32) -> Self {
        Pass::Lag(LagPass::new(pole))
    }

    /// `model` run on the moments alone from its first row: its moment weights through its lag's
    /// pole, held in [0, 1) as a lag the moments settle through.
    fn free_run(model: &RateModel) -> Self {
        // Just under 1: a lag of 40 s at 250 Hz, past any window.
        const LONGEST_POLE: f32 = 0.9999;
        let pole = (-model.rate_weights[1]).clamp(0.0, LONGEST_POLE);
        Pass::Lag(LagPass {
            taps: model.moment_weights,
            ..LagPass::new(pole)
        })
    }

    fn pole(&self) -> f32 {
        match self {
            Pass::Lag(lag) => lag.pole,
            Pass::Gain { pole, .. } => *pole,
        }
    }

    /// What the gain's fit leaves unexplained of the rows run; `None` before the gain or when
    /// it doesn't solve.
    fn unexplained(&self) -> Option<Unexplained> {
        match self {
            Pass::Lag(_) => None,
            Pass::Gain { gain, .. } => gain.unexplained(),
        }
    }

    /// Runs up to `rows` rows, the gain at `delay` once the lag is through: returns the rows
    /// run and, once the gain is fitted, its fit at the pass's pole (`None` inside when it
    /// doesn't solve).
    fn run(
        &mut self,
        window: &Samples,
        accel: &mut [f32; WINDOW_CAPACITY],
        integrator: Integrator,
        delay: Delay,
        rows: usize,
    ) -> (usize, Option<Option<LagFit>>) {
        match self {
            Pass::Lag(lag) => {
                let used = lag.run(window.moments, window.len, accel, rows);
                if lag.row == window.len {
                    let pole = lag.pole;
                    *self = Pass::Gain {
                        pole,
                        gain: GainPass::new(delay),
                    };
                }
                (used, None)
            }
            Pass::Gain { pole, gain } => {
                let used = gain.run(window, accel, integrator, rows);
                let pole = *pole;
                let fitted = gain.row == window.len;
                (
                    used,
                    fitted.then(|| gain.fit().map(|fit| LagFit { pole, ..fit })),
                )
            }
        }
    }
}

/// `moments` through a lag of pole `pole` into the scratch,
/// `a[k] = p·a[k−1] + t₀·u[k] + t₁·u[k−1] + t₂·u[k−2]`, a row at a time from `row`: `t` the
/// taps, `[1 − p, 0, 0]` for a plain lag, a moment before the window 0.
#[derive(Clone, Copy, Debug, PartialEq)]
struct LagPass {
    pole: f32,
    taps: [f32; 3],
    row: usize,
    /// `a[row − 1]`.
    lagged: f32,
}

impl LagPass {
    fn new(pole: f32) -> Self {
        LagPass {
            pole,
            taps: [1.0 - pole, 0.0, 0.0],
            row: 0,
            lagged: 0.0,
        }
    }

    /// Runs up to `rows` more of the first `len` rows into `accel`; returns the rows run.
    fn run(
        &mut self,
        moments: &[f32; WINDOW_CAPACITY],
        len: usize,
        accel: &mut [f32; WINDOW_CAPACITY],
        rows: usize,
    ) -> usize {
        let (start, end) = (self.row, self.row.saturating_add(rows).min(len));
        let (pole, [now, last, before], mut lagged) = (self.pole, self.taps, self.lagged);
        let moment = |row: usize, back: usize| row.checked_sub(back).map_or(0.0, |k| moments[k]);
        for row in start..end {
            lagged = pole * lagged
                + now * moments[row]
                + last * moment(row, 1)
                + before * moment(row, 2);
            accel[row] = lagged;
        }
        self.lagged = lagged;
        self.row = end;
        end - start
    }
}

/// Fits `y[k] − y[k−1] ≈ gain·x[k] + constant`, both sides through the [`Integrator`], over
/// ticks [`FIRST_ROW`]`..` of the window by least squares, `x` the lagged moment in the
/// scratch at `delay` (`a[k − d + 1]`, or its mean with `a[k − d]` at a half tick), a row at
/// a time from `row`. Integrated, the constant is a ramp, so it's a regressor like the moment.
/// Sums in `f64`: the residual cancels to a small share of the target's, and delays differ by
/// a smaller one still.
#[derive(Clone, Copy, Debug, PartialEq)]
struct GainPass {
    delay: Delay,
    row: usize,
    sums: GainSums,
}

/// A [`GainPass`]'s running sums: the integrated moment, constant, and target, and the
/// least squares' products of them.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct GainSums {
    moment: f64,
    constant: f64,
    target: f64,
    smm: f64,
    smc: f64,
    scc: f64,
    smt: f64,
    sct: f64,
    stt: f64,
}

impl GainPass {
    fn new(delay: Delay) -> Self {
        GainPass {
            delay,
            row: FIRST_ROW,
            sums: GainSums::default(),
        }
    }

    /// Runs up to `rows` more rows of `window`, on the lagged moment in `accel`; returns the
    /// rows run.
    fn run(
        &mut self,
        window: &Samples,
        accel: &[f32; WINDOW_CAPACITY],
        integrator: Integrator,
        rows: usize,
    ) -> usize {
        let [now, next] = self.delay.split().map(f64::from);
        let carry = integrator.carry;
        let (start, end) = (self.row, self.row.saturating_add(rows).min(window.len));
        let mut sums = self.sums;
        for tick in start..end {
            let felt = tick + 1 - self.delay.ticks;
            let x = now * f64::from(accel[felt]) + next * f64::from(accel[felt - 1]);
            let change = f64::from(window.rates_radps[tick] - window.rates_radps[tick - 1]);
            sums.moment = carry * sums.moment + x;
            sums.constant = carry * sums.constant + 1.0;
            sums.target = carry * sums.target + change;
            sums.smm += sums.moment * sums.moment;
            sums.smc += sums.moment * sums.constant;
            sums.scc += sums.constant * sums.constant;
            sums.smt += sums.moment * sums.target;
            sums.sct += sums.constant * sums.target;
            sums.stt += sums.target * sums.target;
        }
        self.sums = sums;
        self.row = end;
        end - start
    }

    /// The gain and residual of the rows summed (pole and bracket 0, the caller's); `None`
    /// when the lagged moment doesn't vary.
    fn fit(&self) -> Option<LagFit> {
        let (gain, residual) = self.solve()?;
        Some(LagFit {
            pole: 0.0,
            bracket: [0.0; 2],
            gain: gain as f32,
            residual: residual as f32,
        })
    }

    /// What that fit leaves unexplained, against the rate change's own sum of squares about
    /// its constant.
    fn unexplained(&self) -> Option<Unexplained> {
        let (_, residual) = self.solve()?;
        let GainSums { scc, sct, stt, .. } = self.sums;
        Some(Unexplained {
            residual,
            change: stt - sct * sct / scc,
        })
    }

    /// The least squares' gain and residual, both in `f64`.
    fn solve(&self) -> Option<(f64, f64)> {
        let GainSums {
            smm,
            smc,
            scc,
            smt,
            sct,
            stt,
            ..
        } = self.sums;
        let det = smm * scc - smc * smc;
        // A lagged moment that doesn't vary apart from the constant (or a NaN) leaves the gain
        // and the constant unsolved.
        let varies = det > f64::EPSILON * smm * scc;
        if !varies {
            return None;
        }
        let gain = (smt * scc - smc * sct) / det;
        let trim = (smm * sct - smc * smt) / det;
        Some((gain, (stt - gain * smt - trim * sct).max(0.0)))
    }
}

/// Golden-section steps that refine the grid's best lag between its neighbors: the bracket
/// shrinks to 0.618¹² ≈ 0.3% of a 10% step, and a grid point alone sits up to 2.5% off, past
/// the lag a test can hold (a 31 ms lag read 31.9 between grid points 30.4 and 31.9, #551).
const REFINE_STEPS: usize = 12;

/// The golden section's share: each refine step's two poles sit this far into the bracket
/// from either end.
const GOLDEN: f32 = 0.618_034;

/// The grid's best fit at `delay`, its pole refined by golden section within its bracket on
/// the residual: each step fits a pole at each golden point of the bracket and keeps the
/// better one's side, for [`REFINE_STEPS`] or until a pole doesn't solve. The best of the
/// grid's fit and every refined pole's wins.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Refine {
    delay: Delay,
    /// The bracket's poles.
    low: f32,
    high: f32,
    best: LagFit,
    /// Steps done.
    steps: usize,
    /// The step's left pole's fit, once its pass is done.
    left: Option<Option<LagFit>>,
    pass: Pass,
}

impl Refine {
    fn new(delay: Delay, grid_fit: LagFit) -> Self {
        let [low, high] = grid_fit.bracket;
        let mut refine = Refine {
            delay,
            low,
            high,
            best: grid_fit,
            steps: 0,
            left: None,
            pass: Pass::at(0.0),
        };
        refine.pass = Pass::at(refine.left_pole());
        refine
    }

    /// The bracket's golden point nearer `low`.
    fn left_pole(&self) -> f32 {
        self.high - GOLDEN * (self.high - self.low)
    }

    /// The bracket's golden point nearer `high`.
    fn right_pole(&self) -> f32 {
        self.low + GOLDEN * (self.high - self.low)
    }

    /// The next pass once the current one fitted `fit`: the step's right pole after its left,
    /// the next step's left after its right, or the model at `dt_s` once the refine is over.
    fn next(mut self, fit: Option<LagFit>, dt_s: f32) -> FitStage {
        let Some(left) = self.left else {
            self.left = Some(fit);
            self.pass = Pass::at(self.right_pole());
            return FitStage::Refine(self);
        };
        let (Some(left_fit), Some(right_fit)) = (left, fit) else {
            return FitStage::Done(Some(self.model(dt_s)));
        };
        let kept = if left_fit.residual < right_fit.residual {
            self.high = self.right_pole();
            left_fit
        } else {
            self.low = self.left_pole();
            right_fit
        };
        if kept.residual < self.best.residual {
            self.best = kept;
        }
        self.steps += 1;
        if self.steps == REFINE_STEPS {
            return FitStage::Done(Some(self.model(dt_s)));
        }
        self.left = None;
        self.pass = Pass::at(self.left_pole());
        FitStage::Refine(self)
    }

    /// The model of the best fit, at ticks of `dt_s`.
    fn model(&self, dt_s: f32) -> RateModel {
        self.best.model(self.delay, dt_s)
    }
}

/// The least squares' model ([`DelayFits`]), and how much of the rate's change per tick it
/// leaves unexplained.
#[derive(Clone, Copy, Debug, PartialEq)]
struct RecordedFit {
    model: RateModel,
    /// RMS of the residual per tick, in rad/s.
    residual_radps: f32,
    /// RMS of the fitted rate change per tick about its mean, in rad/s: what a fit of the
    /// constant alone would leave.
    rate_change_radps: f32,
}

impl RecordedFit {
    /// Whether the least squares leaves the window noisy: more than [`NOISY_RESIDUAL_RADPS`]
    /// unexplained, or more than [`NOISY_UNEXPLAINED_SHARE`] of the rate's change.
    fn is_noisy(&self) -> bool {
        self.residual_radps > NOISY_RESIDUAL_RADPS
            || self.leaves_unexplained(NOISY_UNEXPLAINED_SHARE)
    }

    /// Whether the least squares leaves too little unexplained for gyro noise to have biased its
    /// lag ([`EXACT_RESIDUAL_RADPS`]).
    fn is_exact(&self) -> bool {
        self.residual_radps <= EXACT_RESIDUAL_RADPS
    }

    /// Whether the least squares leaves more than `share` of the rate's change unexplained.
    fn leaves_unexplained(&self, share: f32) -> bool {
        self.residual_radps > share * self.rate_change_radps
    }
}

/// Moments [`DelayFits`] keeps: the longest delay's oldest term, `u[k − d − 2]`.
const HISTORY: usize = MAX_DELAY_TICKS + 2;

/// Terms in [`DelayFits`]: two rates, three moments, a constant.
const TERMS: usize = 6;

/// Rate change per tick fitted to the last two rates and three recorded moments
/// (`y[k] − y[k−1]` on `y[k−1]`, `y[k−1] − y[k−2]`, `u[k−d]`, `u[k−d−1]`, `u[k−d−2]`, and a
/// constant) at each delay, by least squares, at the delay [`delay_to_fit`] picks: each
/// delay's sums, fed a tick at a time as the window records it, and their solution. Exact on a
/// clean window, saturated or not, but for a short lag beside a slow torque it has no term for
/// ([`RateModel::lag_is_cancelled`]); under gyro noise it reads every lag as 0, as the measured
/// rate is among its terms (#551). Its rate terms are the change and the difference rather
/// than the two rates: at 250 Hz the last two rates are nearly equal, and fitting them side by
/// side loses the lag in `f32` (#516). A tick costs about 15 µs on the M7 (derived from the
/// whole fit's time), against 31 ms for
/// a whole 8 s window at once (`docs/findings/ark-fpv-autotune-timing.md`).
#[derive(Clone, Debug, PartialEq)]
struct DelayFits {
    /// The last two body rates, `y[k−1]` then `y[k−2]`, in rad/s.
    rates_radps: [f32; 2],
    /// The moments, newest first: `moments[0]` is `u[k−1]`.
    moments: [f32; HISTORY],
    /// Consecutive finite ticks recorded, up to [`HISTORY`].
    filled: usize,
    /// Each delay's sums, delay 1 first.
    sums: [Sums; MAX_DELAY_TICKS],
    /// Ticks the sums hold.
    rows: usize,
}

impl DelayFits {
    const fn new() -> Self {
        DelayFits {
            rates_radps: [0.0; 2],
            moments: [0.0; HISTORY],
            filled: 0,
            sums: [Sums::ZERO; MAX_DELAY_TICKS],
            rows: 0,
        }
    }

    /// Adds this tick to every delay's sums once the history is full, then shifts the history;
    /// a non-finite tick empties it instead.
    fn record(&mut self, rate_radps: f32, last_moment: f32) {
        if !(rate_radps.is_finite() && last_moment.is_finite()) {
            self.filled = 0;
            return;
        }
        self.moments.rotate_right(1);
        self.moments[0] = last_moment;
        self.filled = (self.filled + 1).min(HISTORY);
        if self.filled == HISTORY {
            let [previous, before] = self.rates_radps;
            let target = rate_radps - previous;
            for (index, sums) in self.sums.iter_mut().enumerate() {
                // Delay d = index + 1: u[k − d − j] is moments[d − 1 + j].
                let regressors = SVector::<f32, TERMS>::from([
                    previous,
                    previous - before,
                    self.moments[index],
                    self.moments[index + 1],
                    self.moments[index + 2],
                    1.0,
                ]);
                sums.add(&regressors, target);
            }
            self.rows += 1;
        }
        self.rates_radps = [rate_radps, self.rates_radps[0]];
    }

    /// The fit at the delay [`delay_to_fit`] picks; `None` when no delay's sums solve. Each
    /// row counts the window's mean tick, `window_dt_s`, and the model steps at the rows'
    /// mean, summed a row at a time in `f32`.
    fn solve(&self, window_dt_s: f32) -> Option<RecordedFit> {
        let rows_dt_s = (0..self.rows).fold(0.0f32, |sum, _| sum + window_dt_s);
        let dt_s = rows_dt_s / self.rows.max(1) as f32;
        let fits: [Option<(RateModel, f32)>; MAX_DELAY_TICKS] = core::array::from_fn(|index| {
            let (solution, residual) = self.sums[index].solve()?;
            Some((model_at(index + 1, &solution, dt_s), residual))
        });
        let effects =
            fits.map(|fit| fit.map(|(model, residual)| (model.moment_effect(), residual)));
        let delay_ticks = delay_to_fit(&effects, TIE_SHARE)?;
        let (model, residual) = fits[delay_ticks - 1]?;
        let rows = self.rows.max(1) as f32;
        Some(RecordedFit {
            model,
            residual_radps: libm::sqrtf(residual / rows),
            rate_change_radps: self.rate_change_radps(rows),
        })
    }

    /// RMS of the rate's change per tick about its mean over `rows` rows, in rad/s, from the
    /// sums every delay shares: the target `t` is the same at each, and the constant regressor
    /// makes `Σφt`'s last entry `Σt`.
    fn rate_change_radps(&self, rows: f32) -> f32 {
        let sums = &self.sums[0];
        let mean_radps = sums.projected[TERMS - 1] / rows;
        let mean_square = sums.target_squared / rows;
        libm::sqrtf((mean_square - mean_radps * mean_radps).max(0.0))
    }
}

/// The model a delay's least-squares `solution` gives, at `delay_ticks` and ticks of `dt_s`.
fn model_at(delay_ticks: usize, solution: &SVector<f32, TERMS>, dt_s: f32) -> RateModel {
    // Δy[k] = c₀·y[k−1] + c₁·(y[k−1] − y[k−2]) + …, so y[k] = (1 + c₀ + c₁)·y[k−1] − c₁·y[k−2] + ….
    let (change, difference) = (solution[0], solution[1]);
    RateModel {
        rate_weights: [1.0 + change + difference, -difference],
        moment_weights: [solution[2], solution[3], solution[4]],
        delay_ticks,
        dt_s,
    }
}

/// The least-squares sums at one delay. `normal` keeps the full symmetric matrix (21 entries
/// would do) for a plain `φ·φᵀ` and nalgebra's solve; halving it saves about 0.6 KB.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Sums {
    /// `Σ φ·φᵀ` over the regressors.
    normal: SMatrix<f32, TERMS, TERMS>,
    /// `Σ φ·t` against the targets.
    projected: SVector<f32, TERMS>,
    /// `Σ t²`.
    target_squared: f32,
}

impl Sums {
    /// No ticks summed; `const`, for [`ProbeBuffer::new`].
    const ZERO: Self = Sums {
        normal: SMatrix::from_array_storage(ArrayStorage([[0.0; TERMS]; TERMS])),
        projected: SVector::from_array_storage(ArrayStorage([[0.0; TERMS]; 1])),
        target_squared: 0.0,
    };

    fn add(&mut self, regressors: &SVector<f32, TERMS>, target: f32) {
        self.normal += regressors * regressors.transpose();
        self.projected += regressors * target;
        self.target_squared += target * target;
    }

    /// The least-squares solution and its residual `Σt² − θ·Σφt` (at least 0); `None` when
    /// the sums don't factor or solve to a non-finite value.
    fn solve(&self) -> Option<(SVector<f32, TERMS>, f32)> {
        let solution = self.normal.cholesky()?.solve(&self.projected);
        let residual = (self.target_squared - solution.dot(&self.projected)).max(0.0);
        let finite = solution.iter().all(|x| x.is_finite()) && residual.is_finite();
        finite.then_some((solution, residual))
    }
}

/// Delays the fit tries: each whole tick from 1 to [`MAX_DELAY_TICKS`], and each half tick
/// past it.
const DELAY_STEPS: usize = 2 * MAX_DELAY_TICKS;

/// A delay in half ticks: `ticks`, plus half a tick when `half`, the moment then felt half on
/// each of two ticks. The zero-order hold leaves a moment's first tick partly felt, and with
/// whole ticks alone a 20 ms lag read 24 ms at 1 tick, or right at 2 (#551). A free weight on
/// each tick instead fitted noise, opposite in sign.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Delay {
    ticks: usize,
    half: bool,
}

impl Delay {
    /// The `step`-th delay, shortest first: 1, 1½, 2, 2½, … ticks.
    fn at(step: usize) -> Self {
        Delay {
            ticks: step / 2 + 1,
            half: step % 2 == 1,
        }
    }

    /// The share of the moment felt `ticks` back and one tick more.
    fn split(self) -> [f32; 2] {
        if self.half { [0.5, 0.5] } else { [1.0, 0.0] }
    }
}

/// One lag and delay's least squares: the gain from the lagged moment to the rate's change per
/// tick (positive pushes the axis the way the moment does), and the residual left. `pole` and
/// `bracket` are filled in by the caller.
#[derive(Clone, Copy, Debug, PartialEq)]
struct LagFit {
    pole: f32,
    /// The neighboring grid poles, which [`Refine`] searches between.
    bracket: [f32; 2],
    gain: f32,
    residual: f32,
}

impl LagFit {
    /// The fit's model at `delay` and ticks of `dt_s`.
    fn model(&self, delay: Delay, dt_s: f32) -> RateModel {
        let LagFit { pole, gain, .. } = *self;
        let [now, next] = delay.split().map(|share| share * gain * (1.0 - pole));
        RateModel {
            rate_weights: [1.0 + pole, -pole],
            moment_weights: [now, next, 0.0],
            delay_ticks: delay.ticks,
            dt_s,
        }
    }
}

/// A leaky integrator, `f[k] = c·f[k−1] + v[k]`, at [`INTEGRATION_TC_S`]: `c = e^(−dt/τ)`.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Integrator {
    carry: f64,
}

impl Integrator {
    fn new(dt_s: f32) -> Self {
        Integrator {
            carry: f64::from(libm::expf(-dt_s / INTEGRATION_TC_S)),
        }
    }
}

/// The delay to fit, as its index in `fits` + 1 (shortest first, at most [`DELAY_STEPS`]), from
/// each delay's moment effect and residual: [`shortest_tied`] at `tie_share` among those with a
/// positive moment effect, or among all when none has one (a reversed axis, which the design
/// rejects as such). A negative effect pushes the axis against the moment commanded, which no
/// design can use, and in flight it comes from noise favoring a wrong delay (#529). A pushing
/// delay wins however far its residual is from a wrong-way least: on QuadCopterX in
/// RealFlight the 7 fits it decided sat 1–9% above it, 5 read 37–63 rad/s² (the axis's
/// healthy fits read 30–70), and the design rejects the other 2 (0 and 8). `None` when no
/// delay solved.
fn delay_to_fit(fits: &[Option<(f32, f32)>], tie_share: f32) -> Option<usize> {
    let fit_at = |index: usize| fits.get(index).copied().flatten();
    let pushing: [Option<f32>; DELAY_STEPS] = core::array::from_fn(|index| {
        fit_at(index)
            .filter(|(effect, _)| *effect > 0.0)
            .map(|(_, residual)| residual)
    });
    let all: [Option<f32>; DELAY_STEPS] =
        core::array::from_fn(|index| fit_at(index).map(|(_, residual)| residual));
    shortest_tied(&pushing, tie_share).or_else(|| shortest_tied(&all, tie_share))
}

/// The shortest delay, as its index + 1, whose residual is within `tie_share` of the least;
/// `None` when no delay solved.
fn shortest_tied(residuals: &[Option<f32>], tie_share: f32) -> Option<usize> {
    let least = residuals.iter().flatten().copied().reduce(f32::min)?;
    let tied = least + tie_share * least;
    residuals
        .iter()
        .position(|residual| residual.is_some_and(|r| r <= tied))
        .map(|index| index + 1)
}
