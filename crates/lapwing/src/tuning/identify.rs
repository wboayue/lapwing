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

use nalgebra::{Complex, SMatrix, SVector};

use super::ProbeBuffer;
use crate::controllers::{InvalidConfig, check, check_positive};
use crate::math::{assert_dt, lagged};

#[cfg(test)]
mod tests;

/// Longest delay the fit tries, in ticks: 40 ms at 250 Hz, past the sim's 25 ms actuator delay
/// (7 ticks with the hold).
pub const MAX_DELAY_TICKS: usize = 10;

/// Share of the window's moments at the rate loop's limit past which a noisy window aborts
/// rather than taking [`fit_integrated`]: a moment clipped at ±1 isn't the moment the airframe
/// felt, and the copter's ×3 starts ring there for 510–629 of 750 ticks; the low starts and
/// RealFlight's QuadCopterX don't saturate at all (#551). A quiet window keeps
/// [`fit_recorded`], which is exact on a clipped moment too.
const SATURATED_SHARE: f32 = 0.2;

/// A moment at or past this magnitude counts as at the rate loop's ±1 limit.
const SATURATED_MOMENT: f32 = 0.999;

/// The least-squares fit's residual, RMS per tick in rad/s, past which the window counts as
/// noisy: the least squares then doesn't explain it, which is gyro noise read through the
/// closed loop, and the probe extends the window ([`IdentifyConfig::noisy`]) and fits it with
/// [`fit_integrated`]. Below it the least squares is exact and stays. RealFlight's windows
/// leave 0.002–0.012 (eXplora and QuadCopterX, 8 windows), the sim eXplora with 0.01 rad/s of
/// gyro noise 0.012, and the sim's noise rows 0.024–0.100. A clean sim window leaves under
/// 0.001 whatever its gains, a loop that rings included (#551).
const NOISY_RESIDUAL_RADPS: f32 = 0.017;

/// Ticks of rate, moment, and excitation the probe records: 8.2 s at 250 Hz, past the copter's
/// 8 s noisy window. A longer window fits its first `WINDOW_CAPACITY` ticks.
pub(super) const WINDOW_CAPACITY: usize = 2048;

/// Time constant, in s, of the leaky integrator [`fit_integrated`] runs both sides of its fit
/// through. Integrated, the target's gyro noise is mostly the current tick's, which no moment
/// commanded before it carries; per tick, the rate's change holds the last tick's noise too,
/// which the moment one tick on answered, and that fit read `quad_x`'s 10 ms delay as 1 to 8
/// ticks (rate P up to 2.3× the noise-free design's). Longer integrates more of the slow rate
/// drift into the target: at 0.1 and 0.2 s the delay read 3–4 ticks on every copter over 5
/// seeds, at 0.4 s some read 2, with rate P to 1.6× (#603).
const INTEGRATION_TC_S: f32 = 0.1;

/// The lag grid [`fit_integrated`] searches, in s: 0, then `MIN_LAG_S` up to `MAX_LAG_S` in
/// steps of `LAG_RATIO`, then [`refine`]s between the best point's neighbors. The top is past
/// the Alia 250's 0.17 s motors on the sim.
const MIN_LAG_S: f32 = 0.001;
const MAX_LAG_S: f32 = 0.5;
const LAG_RATIO: f32 = 1.05;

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

/// Residuals within this share of the least count as tied in [`fit_recorded`], and the
/// shortest such delay wins, so rounding doesn't pick between near-equal delays (a 25 ms delay
/// fit at 6 or 7 ticks, #516). Wider favors delays too short, which design too hot a loop: on
/// QuadCopterX in RealFlight, 5% took 1 tick in 6 of 67 fits against 1 at 1%, and in run 35 a
/// 1-tick pick at 2.2% over the least designed roll rate P 1.79, which rang and failed its
/// stage (#529). [`fit_integrated`] takes the least alone: gyro noise fills its residual, every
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
    /// How an [`IdentifyProbe`] goes on exciting a window that reads noisy at `duration_s`;
    /// `None` fits it as it stands. A [`WingIdentifyProbe`](crate::tuning::WingIdentifyProbe)
    /// doesn't extend.
    pub noisy: Option<IdentifyExtension>,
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
    /// Most of the window's moments sat at the rate loop's limit, and the least squares left
    /// it noisy: a clipped moment isn't the one the airframe felt, so the integrated fit can't
    /// read it, and the least squares reads the noise as the airframe. Lower gains unclip it.
    Saturated,
}

/// Where an [`IdentifyProbe`] stands.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum IdentifyStatus {
    /// Exciting and recording.
    Running {
        /// Time since the excitation began, in s.
        elapsed_s: f32,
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
/// the way it was pushed (among all when none does). That is exact without noise.
///
/// In closed loop, though, the gyro noise is in the measured rate, and the moment carries the
/// controller's answer to it, so that fit reads the noise as part of the airframe. When it
/// leaves more than 0.017 rad/s of the rate's change per tick unexplained (RMS), the window is
/// noisy: the probe goes on exciting it to the config's [`noisy`](IdentifyConfig::noisy)
/// length and amplitude, then fits it another way. It filters the recorded moment through each
/// lag on a grid and each delay, half ticks included, and fits the rate to it (a gain and a
/// constant for the trim), with both sides integrated: the measured rate only the target, so
/// the noise in it doesn't bend the airframe's terms, and the integration keeps most of the
/// target's noise out of the moments it's fitted to (a
/// [leaky integrator](https://github.com/wboayue/lapwing/blob/main/docs/glossary.md)).
/// Gyro noise still fills that fit's residual, so the delay with the least residual wins
/// outright. A noisy window whose moments mostly sit at
/// the rate loop's limit (a start that rings) aborts, as no fit reads a clipped moment
/// through noise.
///
/// The probe records the window into its lent [`ProbeBuffer`] and fits it on the tick the
/// excitation ends. The
/// least squares costs about 0.1 ms there on a desktop, the integrated fit about 11 ms (128
/// lags × 20 delays over an 8 s window), so a noisy window's last tick runs long. A non-finite
/// rate or moment is recorded as the last finite one for the integrated fit; the least squares
/// skips that tick and the next `MAX_DELAY_TICKS + 2` while its history refills.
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
            status: IdentifyStatus::Running { elapsed_s: 0.0 },
            sweep: SquareSweep::new(config.amplitude, config.washout_tc_s),
            window: Window::new(buffer),
        }
    }

    /// Advances the probe by `dt` seconds with the axis's body rate this tick (rad/s) and its
    /// moment command on the last tick, and returns the offset to add to the loop's setpoint
    /// (0 once it has finished). Fits the model on the tick the excitation ends, past the
    /// config's `duration_s` when the window reads noisy there.
    ///
    /// # Panics
    ///
    /// If `dt` is not positive and finite.
    pub fn step(&mut self, dt: f32, rate_radps: f32, last_moment: f32) -> f32 {
        assert_dt(dt);
        let IdentifyStatus::Running { elapsed_s } = self.status else {
            return 0.0;
        };
        let elapsed_s = elapsed_s + dt;
        let offset = self.sweep.next(dt, elapsed_s);
        self.window.record(dt, rate_radps, last_moment, offset);
        self.status = IdentifyStatus::Running { elapsed_s };
        if elapsed_s < self.duration_s {
            return offset;
        }
        let (samples, scratch) = self.window.split();
        let fit = classify(&samples);
        // A noisy window takes the extension, once, before it's fitted.
        if let (Some(noisy), Ok(Fit::Integrated)) = (self.noisy.take(), fit) {
            self.duration_s = noisy.duration_s;
            self.sweep.amplitude = noisy.amplitude;
            if elapsed_s < self.duration_s {
                return offset;
            }
        }
        self.status = match fit_classified(&samples, fit, scratch) {
            Ok(model) => IdentifyStatus::Done(model),
            Err(abort) => IdentifyStatus::Aborted(abort),
        };
        offset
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
/// is the fit's scratch.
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
    held: &'a [bool; WINDOW_CAPACITY],
    len: usize,
    duration_s: f32,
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

    /// Records a tick, a non-finite rate or moment as the last finite one (0 before any);
    /// past [`WINDOW_CAPACITY`] ticks, records nothing.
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
        self.buffer.flags[index] = !(rate_radps.is_finite() && last_moment.is_finite());
        self.len += 1;
        self.duration_s += dt;
    }

    /// The samples, and the scratch a fit fills.
    fn split(&mut self) -> (Samples<'_>, &mut [f32; WINDOW_CAPACITY]) {
        let [rates_radps, moments, offsets, scratch] = &mut self.buffer.rows;
        let samples = Samples {
            rates_radps,
            moments,
            offsets,
            held: &self.buffer.flags,
            len: self.len,
            duration_s: self.duration_s,
        };
        (samples, scratch)
    }
}

/// The [`RateModel`] fitted to `window`, by the fit [`classify`] picks.
#[cfg(test)]
fn fit_window(window: &mut Window) -> Result<RateModel, IdentifyAbort> {
    let (samples, scratch) = window.split();
    fit_classified(&samples, classify(&samples), scratch)
}

/// The [`RateModel`] fitted to `window` by `fit`, the fit [`classify`] picked for it, with
/// `accel` as scratch.
fn fit_classified(
    window: &Samples,
    fit: Result<Fit, IdentifyAbort>,
    accel: &mut [f32; WINDOW_CAPACITY],
) -> Result<RateModel, IdentifyAbort> {
    match fit? {
        Fit::Recorded(model) => Ok(model),
        Fit::Integrated => fit_integrated(window, accel).ok_or(IdentifyAbort::Unexcited),
    }
}

/// The fit a window takes.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Fit {
    /// Quiet: [`fit_recorded`]'s model.
    Recorded(RateModel),
    /// Noisy: [`fit_integrated`].
    Integrated,
}

/// By least squares on the recorded moments ([`fit_recorded`]), unless that fit leaves more
/// than [`NOISY_RESIDUAL_RADPS`] unexplained, when [`fit_integrated`] fits it instead, or the
/// window aborts as saturated if more than [`SATURATED_SHARE`] of its moments sit at the rate
/// loop's limit. Unexcited when the least squares doesn't solve.
fn classify(window: &Samples) -> Result<Fit, IdentifyAbort> {
    let recorded = fit_recorded(window).ok_or(IdentifyAbort::Unexcited)?;
    if recorded.residual_radps <= NOISY_RESIDUAL_RADPS {
        return Ok(Fit::Recorded(recorded.model));
    }
    let moments = &window.moments[..window.len];
    let saturated = moments
        .iter()
        .filter(|moment| moment.abs() >= SATURATED_MOMENT)
        .count();
    if saturated as f32 > SATURATED_SHARE * window.len as f32 {
        return Err(IdentifyAbort::Saturated);
    }
    Ok(Fit::Integrated)
}

/// The [`RateModel`] fitted to the recorded moments through each lag and delay, both sides
/// integrated ([`IdentifyProbe`] says how), at the delay with the least residual among those
/// pushing the right way ([`delay_to_fit`]); `None` when the window is too short to fit any
/// delay or no delay solves. `accel` is scratch for each lag's moment.
fn fit_integrated(window: &Samples, accel: &mut [f32; WINDOW_CAPACITY]) -> Option<RateModel> {
    let len = window.len;
    let dt_s = window.duration_s / len.max(1) as f32;
    // The first tick every delay's two moment terms and the rate's last tick reach.
    let first = MAX_DELAY_TICKS + 1;
    if len <= first + 1 {
        return None;
    }
    let integrator = Integrator::new(dt_s);
    let mut best: [Option<LagFit>; DELAY_STEPS] = [None; DELAY_STEPS];
    let mut previous_pole = 0.0;
    let mut poles = lag_poles(dt_s).peekable();
    while let Some(pole) = poles.next() {
        lag_through(window.moments, pole, len, accel);
        let next_pole = poles.peek().copied().unwrap_or(pole);
        for (step, best) in best.iter_mut().enumerate() {
            let fit = fit_gain(window, accel, Delay::at(step), first, integrator);
            if fit.is_some_and(|fit| best.is_none_or(|kept| fit.residual < kept.residual)) {
                *best = fit.map(|fit| LagFit {
                    pole,
                    bracket: [previous_pole, next_pole],
                    ..fit
                });
            }
        }
        previous_pole = pole;
    }
    let effects = best.map(|fit| fit.map(|fit| (fit.gain, fit.residual)));
    let step = delay_to_fit(&effects, 0.0)? - 1;
    let delay = Delay::at(step);
    let grid_fit = best[step]?;
    let LagFit { pole, gain, .. } = refine(window, delay, grid_fit, first, integrator, accel);
    let [now, next] = delay.split().map(|share| share * gain * (1.0 - pole));
    Some(RateModel {
        rate_weights: [1.0 + pole, -pole],
        moment_weights: [now, next, 0.0],
        delay_ticks: delay.ticks,
        dt_s,
    })
}

/// `moments` through a lag of pole `pole` into `accel`, over the first `len` ticks:
/// `a[k] = p·a[k−1] + (1 − p)·u[k]`.
fn lag_through(
    moments: &[f32; WINDOW_CAPACITY],
    pole: f32,
    len: usize,
    accel: &mut [f32; WINDOW_CAPACITY],
) {
    let mut lagged = 0.0;
    for (accel, moment) in accel.iter_mut().zip(moments).take(len) {
        lagged = pole * lagged + (1.0 - pole) * moment;
        *accel = lagged;
    }
}

/// Golden-section steps that refine the grid's best lag between its neighbors: the bracket
/// shrinks to 0.618¹² ≈ 0.3% of a 10% step, and a grid point alone sits up to 2.5% off, past
/// the lag a test can hold (a 31 ms lag read 31.9 between grid points 30.4 and 31.9, #551).
const REFINE_STEPS: usize = 12;

/// `grid_fit` at `delay`, its pole refined by golden section within its bracket on the
/// residual; the grid's own fit if no refined pole beats it. `accel` is scratch for each
/// pole's lagged moment.
fn refine(
    window: &Samples,
    delay: Delay,
    grid_fit: LagFit,
    first: usize,
    integrator: Integrator,
    accel: &mut [f32; WINDOW_CAPACITY],
) -> LagFit {
    const GOLDEN: f32 = 0.618_034;
    let mut fit_at = |pole: f32| {
        lag_through(window.moments, pole, window.len, accel);
        fit_gain(window, accel, delay, first, integrator).map(|fit| LagFit { pole, ..fit })
    };
    let [mut low, mut high] = grid_fit.bracket;
    let mut best = grid_fit;
    for _ in 0..REFINE_STEPS {
        let left = high - GOLDEN * (high - low);
        let right = low + GOLDEN * (high - low);
        let (Some(left_fit), Some(right_fit)) = (fit_at(left), fit_at(right)) else {
            break;
        };
        let kept = if left_fit.residual < right_fit.residual {
            high = right;
            left_fit
        } else {
            low = left;
            right_fit
        };
        if kept.residual < best.residual {
            best = kept;
        }
    }
    best
}

/// The lag grid's poles at ticks of `dt_s`: a lag of 0 (pole 0), then `e^(−dt/τ)` for each
/// lag `τ` from [`MIN_LAG_S`] to [`MAX_LAG_S`] by [`LAG_RATIO`].
fn lag_poles(dt_s: f32) -> impl Iterator<Item = f32> {
    let lags_s = core::iter::successors(Some(MIN_LAG_S), |lag_s| Some(lag_s * LAG_RATIO))
        .take_while(|lag_s| *lag_s <= MAX_LAG_S);
    core::iter::once(0.0).chain(lags_s.map(move |lag_s| libm::expf(-dt_s / lag_s)))
}

/// Rate change per tick fitted to the last two rates and three recorded moments
/// (`y[k] − y[k−1]` on `y[k−1]`, `y[k−1] − y[k−2]`, `u[k−d]`, `u[k−d−1]`, `u[k−d−2]`, and a
/// constant) at each delay, by least squares, at the delay [`delay_to_fit`] picks; `None` when
/// no delay's sums solve. Exact on a clean window, saturated or not; under gyro noise it reads
/// every lag as 0, as the measured rate is among its terms (#551). Its rate terms are the
/// change and the difference rather than the two rates: at 250 Hz the last two rates are
/// nearly equal, and fitting them side by side loses the lag in `f32` (#516).
fn fit_recorded(window: &Samples) -> Option<RecordedFit> {
    let dt_s = window.duration_s / window.len.max(1) as f32;
    let mut fits = DelayFits::new();
    for tick in 0..window.len {
        // A held tick goes in as not finite, which restarts the history past it.
        let rate_radps = if window.held[tick] {
            f32::NAN
        } else {
            window.rates_radps[tick]
        };
        fits.record(dt_s, rate_radps, window.moments[tick]);
    }
    fits.solve()
}

/// [`fit_recorded`]'s model, and how much of the rate's change per tick it leaves unexplained.
#[derive(Clone, Copy, Debug, PartialEq)]
struct RecordedFit {
    model: RateModel,
    /// RMS of the residual per tick, in rad/s.
    residual_radps: f32,
}

/// Moments [`fit_recorded`] keeps: the longest delay's oldest term, `u[k − d − 2]`.
const HISTORY: usize = MAX_DELAY_TICKS + 2;

/// Terms in [`fit_recorded`]: two rates, three moments, a constant.
const TERMS: usize = 6;

/// Each delay's least-squares sums for [`fit_recorded`], fed one tick at a time, and their
/// solution.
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
    /// Ticks the sums hold, and their total `dt`, in s.
    rows: usize,
    rows_dt_s: f32,
}

impl DelayFits {
    fn new() -> Self {
        DelayFits {
            rates_radps: [0.0; 2],
            moments: [0.0; HISTORY],
            filled: 0,
            sums: [Sums::default(); MAX_DELAY_TICKS],
            rows: 0,
            rows_dt_s: 0.0,
        }
    }

    /// Adds this tick to every delay's sums once the history is full, then shifts the history;
    /// a non-finite tick empties it instead.
    fn record(&mut self, dt: f32, rate_radps: f32, last_moment: f32) {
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
            self.rows_dt_s += dt;
        }
        self.rates_radps = [rate_radps, self.rates_radps[0]];
    }

    /// The fit at the delay [`delay_to_fit`] picks; `None` when no delay's sums solve.
    fn solve(&self) -> Option<RecordedFit> {
        let dt_s = self.rows_dt_s / self.rows.max(1) as f32;
        let fits: [Option<(RateModel, f32)>; MAX_DELAY_TICKS] = core::array::from_fn(|index| {
            let (solution, residual) = self.sums[index].solve()?;
            Some((model_at(index + 1, &solution, dt_s), residual))
        });
        let effects =
            fits.map(|fit| fit.map(|(model, residual)| (model.moment_effect(), residual)));
        let delay_ticks = delay_to_fit(&effects, TIE_SHARE)?;
        let (model, residual) = fits[delay_ticks - 1]?;
        Some(RecordedFit {
            model,
            residual_radps: libm::sqrtf(residual / self.rows.max(1) as f32),
        })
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

impl Default for Sums {
    fn default() -> Self {
        Sums {
            normal: SMatrix::zeros(),
            projected: SVector::zeros(),
            target_squared: 0.0,
        }
    }
}

impl Sums {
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
    /// The neighboring grid poles, which [`refine`] searches between.
    bracket: [f32; 2],
    gain: f32,
    residual: f32,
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

/// Fits `y[k] − y[k−1] ≈ gain·x[k] + constant`, both sides through `integrator`, over ticks
/// `first..` of the window by least squares, `x` the lagged moment at `delay` (`a[k − d + 1]`,
/// or its mean with `a[k − d]` at a half tick); `None` when it doesn't vary. Integrated, the
/// constant is a ramp, so it's a regressor like the moment. Sums in `f64`: the residual cancels
/// to a small share of the target's, and delays differ by a smaller one still.
fn fit_gain(
    window: &Samples,
    accel: &[f32; WINDOW_CAPACITY],
    delay: Delay,
    first: usize,
    integrator: Integrator,
) -> Option<LagFit> {
    let [now, next] = delay.split().map(f64::from);
    let carry = integrator.carry;
    let (mut moment, mut constant, mut target) = (0.0f64, 0.0f64, 0.0f64);
    let (mut smm, mut smc, mut scc, mut smt, mut sct, mut stt) = (0.0f64, 0.0, 0.0, 0.0, 0.0, 0.0);
    for tick in first..window.len {
        let felt = tick + 1 - delay.ticks;
        let x = now * f64::from(accel[felt]) + next * f64::from(accel[felt - 1]);
        let change = f64::from(window.rates_radps[tick] - window.rates_radps[tick - 1]);
        moment = carry * moment + x;
        constant = carry * constant + 1.0;
        target = carry * target + change;
        smm += moment * moment;
        smc += moment * constant;
        scc += constant * constant;
        smt += moment * target;
        sct += constant * target;
        stt += target * target;
    }
    let det = smm * scc - smc * smc;
    // A lagged moment that doesn't vary apart from the constant (or a NaN) leaves the gain
    // and the constant unsolved.
    let varies = det > f64::EPSILON * smm * scc;
    if !varies {
        return None;
    }
    let gain = (smt * scc - smc * sct) / det;
    let trim = (smm * sct - smc * smt) / det;
    let residual = (stt - gain * smt - trim * sct).max(0.0);
    Some(LagFit {
        pole: 0.0,
        bracket: [0.0; 2],
        gain: gain as f32,
        residual: residual as f32,
    })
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
