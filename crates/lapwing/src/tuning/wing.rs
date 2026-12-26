//! Closed-loop identification of a wing's roll or pitch axis: see [`WingIdentifyProbe`].

use nalgebra::{SMatrix, SVector};

use super::identify::SquareSweep;
use super::probe::PROBE_BUFFER_ROW;
use super::{IdentifyAbort, IdentifyConfig, ProbeBuffer};
use crate::math::assert_dt;

pub mod design;
#[cfg(test)]
mod tests;

/// Ticks per recorded sample: every second tick, 8 ms at 250 Hz. A wing's loops answer over
/// tenths of a second, and the surfaces' lags on the sim's planes fit at 0–0.1 s (#533).
const DECIMATION: usize = 2;

/// Samples the probe records: 6 s at 250 Hz, the window the sweep fitted (#533). A longer
/// excitation fits its first `WINDOW_CAPACITY` samples.
const WINDOW_CAPACITY: usize = 750;

/// The surface lags the fit tries, in s, up to the Alia 250's 0.17 s motors with room.
const LAGS_S: [f32; 12] = [
    0.0, 0.02, 0.04, 0.06, 0.08, 0.1, 0.12, 0.14, 0.17, 0.2, 0.25, 0.3,
];

/// Longest delay the fit tries, in samples: 40 ms, past the sim's 25 ms actuator delay.
const MAX_DELAY_SAMPLES: usize = 5;

/// Terms of the fit: an angle (angle of attack in pitch, bank in roll), rate, lagged moment,
/// and a constant for the trim.
const TERMS: usize = 4;

/// An angle that varies by less than this over the window, in rad, isn't fitted: an angle of
/// attack that doesn't vary is a roll axis, whose host reports none, and a bank that doesn't
/// vary leaves the roll-in unseen.
const MIN_ANGLE_SPREAD_RAD: f32 = 1e-4;

/// A wing axis's response to its moment command, fitted in flight: how the moment, through the
/// surfaces' lag and a delay, accelerates the axis against its damping and, in pitch, the
/// wing's stiffness in angle of attack; in roll, how the bank rolls it further in.
///
/// `rate′ = −stiffness·α + roll_in·φ_lag − damping·rate + control·surface`, with `rate` the
/// body rate in rad/s, `α` the angle of attack off its trim in rad, `φ_lag` the bank in rad
/// through a first-order lag of `roll_in_lag_s`, and `surface` the normalized moment command
/// through a first-order lag of `lag_s`, `delay_s` late. A stable wing has positive stiffness
/// and damping. In pitch the flight path turns with angle of attack, `γ′ = path_turn·α`, so a
/// held pitch settles back to the trim angle of attack over `1 / path_turn` seconds. In roll a
/// banked wing turns, and the turn's yaw rate rolls it further in (the outer wing flies faster):
/// a moment that grows with the bank, which the rate loop's feedforward doesn't hold against,
/// so a held roll rate runs fast and keeps speeding up (#640). Where the wing turns faster than
/// its flight path it skids, and the sideslip, building over the turn, rolls it further in
/// still: the roll-in lags the bank (#769).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WingModel {
    /// Pitch acceleration per rad of angle of attack, nose down for a positive one, in 1/s²; 0
    /// on a roll axis.
    pub stiffness_per_s2: f32,
    /// Roll acceleration per rad of bank, toward the bank, in 1/s²: positive on a wing that
    /// rolls into its turns, negative on one that rolls out of them; 0 on an axis fitted with
    /// angle of attack (pitch). The fit takes an axis whose angle of attack doesn't vary for
    /// roll, and fits it a roll-in.
    pub roll_in_per_s2: f32,
    /// How long the roll-in takes to build after the bank, in s: the roll-in acts on the bank
    /// through a first-order lag of this. 0 on a wing whose roll-in follows the bank at once,
    /// one that doesn't roll in, and an axis fitted with angle of attack.
    pub roll_in_lag_s: f32,
    /// Rate acceleration per rad/s of body rate, against the rate, in 1/s.
    pub damping_per_s: f32,
    /// Rate acceleration per unit moment at full surface, in rad/s².
    pub control_radps2: f32,
    /// The surfaces' first-order lag, in s.
    pub lag_s: f32,
    /// Time from a moment command to its first effect, in s.
    pub delay_s: f32,
    /// The flight path's turn per rad of angle of attack (lift over mass and speed), in 1/s; 0
    /// on a roll axis.
    pub path_turn_per_s: f32,
    /// The moment that holds the axis in trim: the window's mean moment command (the square
    /// wave, washed out, averages near 0). Normalized.
    pub trim_moment: f32,
}

impl WingModel {
    /// The moment per rad/s of body rate that holds a rate against the damping, `damping /
    /// control`: the rate loop's feedforward on a wing that doesn't roll into its turns
    /// ([`WingDesign`](design::WingDesign) lowers it on one that does).
    ///
    /// # Examples
    ///
    /// ```
    /// use lapwing::tuning::WingModel;
    ///
    /// let model = WingModel {
    ///     stiffness_per_s2: 0.0,
    ///     roll_in_per_s2: 0.0,
    ///     roll_in_lag_s: 0.0,
    ///     damping_per_s: 7.0,
    ///     control_radps2: 14.0,
    ///     lag_s: 0.0,
    ///     delay_s: 0.0,
    ///     path_turn_per_s: 0.0,
    ///     trim_moment: 0.0,
    /// };
    /// assert_eq!(model.feedforward(), 0.5);
    /// ```
    pub fn feedforward(&self) -> f32 {
        self.damping_per_s / self.control_radps2
    }
}

/// Where a [`WingIdentifyProbe`] stands.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum WingStatus {
    /// Exciting and recording.
    Running {
        /// Time since the excitation began, in s.
        elapsed_s: f32,
    },
    /// The fitted model.
    Done(WingModel),
    /// Gave up.
    Aborted(IdentifyAbort),
}

/// Excites a wing's rate loop with the square wave an [`IdentifyProbe`](super::IdentifyProbe)
/// flies while recording its axis's body rate, moment command, and angle of attack, then fits
/// a [`WingModel`] to them.
///
/// Each tick the host hands it the axis's body rate, the moment it commanded on the last tick,
/// and the angle of attack (0 on a roll axis); the probe returns the offset to add to the rate
/// setpoint. Every loop stays closed.
///
/// The fit is least squares on every second tick: the rate's change against the angle of
/// attack (pitch) or the bank (roll: the rate summed over the window, from its start), the
/// rate, the moment through each surface lag in a grid from 0 to 0.3 s and each delay up to
/// 40 ms, and a constant for the trim, keeping the lag and delay that leave the least
/// residual. On an axis fitted without angle of attack (roll) the roll-in, damping, and
/// control are then refined to the rate itself, simulated from the moments and bank: a noisy
/// rate biases the fit on its change, which fitted the X-Plane Alia 250's three recorded roll
/// windows' feedforward at 2.09 to 3.12, against 2.80 to 3.17 refined (#694). Without the
/// bank the fit lays a roll-in on the damping: the sim quadplane at 4 and 6 times its yaw
/// rate's roll moment fitted damping 7.4 and 6.9/s, against 7.7 and 7.6/s with it (#640). A
/// roll-in above 0 is refined again on the bank through each roll-in lag in a grid from 0.05
/// to 0.6 s, keeping the lag that leaves the least residual if it beats the bank's own by 5%.
/// The square wave's banks are brief, so a roll-in on the bank itself reads only what builds
/// at once: the sim eXplora fitted 3.3/s² and its model ended 8°/s rate steps at 1.05 where it
/// flew 1.105–1.147; lagged, from its own gains, a third, and three times them, it fits 8.6
/// to 16.5/s² over 0.3–0.4 s, and its designed gains fly them 1.026–1.029 against the model's
/// 1.032–1.052 (#769). The
/// flight path's turn is fitted apart: the climb angle (pitch less angle of attack) changes at
/// `rate − α′`, regressed on α. A wing's pitch damping and stiffness both change the moment a
/// held rate needs, so a fit on rate and moment alone misreads the feedforward (0.53 against
/// the Alia 250's 0.907 on the sim, #533).
///
/// The window holds 750 samples, in the lent [`ProbeBuffer`] with the fit's scratch, and is
/// fitted on the tick the excitation ends: 12 lags
/// × 6 delays over it and, without angle of attack, up to 21 simulations, and on a wing that
/// rolls in up to 21 more for each of 7 roll-in lags: about 0.3 ms on a desktop, 1 ms on a
/// wing that rolls in, so that tick runs long. A non-finite rate, moment, or angle of attack
/// is recorded as the last finite one.
///
/// # Examples
///
/// ```
/// use lapwing::tuning::{IdentifyConfig, ProbeBuffer, WingIdentifyProbe, WingStatus};
///
/// let config = IdentifyConfig { amplitude: 0.3, duration_s: 6.0, washout_tc_s: 0.2, noisy: None, fit_rows_per_tick: None };
/// let buffer = Box::leak(Box::new(ProbeBuffer::new()));
/// let mut probe = WingIdentifyProbe::new(config, buffer);
/// let offset = probe.step(0.004, 0.0, 0.0, 0.0);
/// assert!(offset > 0.0 && offset <= config.amplitude);
/// assert!(matches!(probe.status(), WingStatus::Running { .. }));
/// ```
#[derive(Debug, PartialEq)]
pub struct WingIdentifyProbe {
    duration_s: f32,
    status: WingStatus,
    sweep: SquareSweep,
    window: Window,
}

impl WingIdentifyProbe {
    /// A probe ready to run, recording into `buffer` (cleared first).
    ///
    /// # Panics
    ///
    /// If `config` is invalid ([`IdentifyConfig::validate`]).
    pub fn new(config: IdentifyConfig, buffer: &'static mut ProbeBuffer) -> Self {
        if let Err(error) = config.validate() {
            panic!("invalid IdentifyConfig: {error}");
        }
        Self {
            duration_s: config.duration_s,
            status: WingStatus::Running { elapsed_s: 0.0 },
            sweep: SquareSweep::new(config.amplitude, config.washout_tc_s),
            window: Window::new(buffer),
        }
    }

    /// Advances the probe by `dt` seconds with the axis's body rate this tick (rad/s), its
    /// moment command on the last tick, and the angle of attack (rad), and returns the offset
    /// to add to the rate setpoint (0 once it has finished). Fits the model on the tick the
    /// excitation ends.
    ///
    /// # Panics
    ///
    /// If `dt` is not positive and finite.
    pub fn step(&mut self, dt: f32, rate_radps: f32, last_moment: f32, alpha_rad: f32) -> f32 {
        assert_dt(dt);
        let WingStatus::Running { elapsed_s } = self.status else {
            return 0.0;
        };
        let elapsed_s = elapsed_s + dt;
        let offset = self.sweep.next(dt, elapsed_s);
        self.window.record(dt, rate_radps, last_moment, alpha_rad);
        self.status = if elapsed_s < self.duration_s {
            WingStatus::Running { elapsed_s }
        } else {
            match fit(&mut self.window) {
                Some(model) => WingStatus::Done(model),
                None => WingStatus::Aborted(IdentifyAbort::Unexcited),
            }
        };
        offset
    }

    /// Where the probe stands.
    pub fn status(&self) -> WingStatus {
        self.status
    }

    /// Ends the probe and hands back its buffer.
    pub fn into_buffer(self) -> &'static mut ProbeBuffer {
        self.window.buffer
    }
}

/// The recorded window, in its [`ProbeBuffer`] ([`columns`]): every [`DECIMATION`]th tick's
/// body rate and angle of attack, and the mean of the moments that moved the rate there from
/// the last sample (the last [`DECIMATION`] ticks' last moments).
#[derive(Debug, PartialEq)]
struct Window {
    buffer: &'static mut ProbeBuffer,
    len: usize,
    /// Ticks seen, recorded or not.
    ticks: usize,
    /// Sum of every tick's `dt` up to the last sample, in s.
    duration_s: f32,
    /// The last finite rate, moment, and angle of attack, which stand in for a non-finite one.
    last: [f32; 3],
    /// The moments since the last sample, summed.
    moment_sum: f32,
}

impl Window {
    fn new(buffer: &'static mut ProbeBuffer) -> Self {
        buffer.clear();
        Self {
            buffer,
            len: 0,
            ticks: 0,
            duration_s: 0.0,
            last: [0.0; 3],
            moment_sum: 0.0,
        }
    }

    /// Notes a tick, recording every [`DECIMATION`]th; past [`WINDOW_CAPACITY`] samples,
    /// records nothing.
    fn record(&mut self, dt: f32, rate_radps: f32, last_moment: f32, alpha_rad: f32) {
        if self.len == WINDOW_CAPACITY {
            return;
        }
        for (last, value) in self
            .last
            .iter_mut()
            .zip([rate_radps, last_moment, alpha_rad])
        {
            if value.is_finite() {
                *last = value;
            }
        }
        self.duration_s += dt;
        self.ticks += 1;
        let [rate_radps, moment, alpha_rad] = self.last;
        self.moment_sum += moment;
        if !self.ticks.is_multiple_of(DECIMATION) {
            return;
        }
        let columns = columns(self.buffer);
        columns.rates_radps[self.len] = rate_radps;
        columns.moments[self.len] = self.moment_sum / DECIMATION as f32;
        columns.angles_rad[self.len] = alpha_rad;
        self.moment_sum = 0.0;
        self.len += 1;
    }

    /// The time between samples, in s.
    fn sample_s(&self) -> f32 {
        self.duration_s / self.ticks.max(1) as f32 * DECIMATION as f32
    }
}

/// A [`ProbeBuffer`]'s rows as a wing window uses them: the rate, moment, and angle columns
/// in the first three, both fit scratches in the last.
struct Columns<'a> {
    rates_radps: &'a mut [f32; WINDOW_CAPACITY],
    moments: &'a mut [f32; WINDOW_CAPACITY],
    angles_rad: &'a mut [f32; WINDOW_CAPACITY],
    /// The moments through a lag ([`lag_through`]).
    surface: &'a mut [f32; WINDOW_CAPACITY],
    /// The bank through a roll-in lag ([`lag_bank`]).
    lagged_bank: &'a mut [f32; WINDOW_CAPACITY],
}

const _: () = assert!(
    2 * WINDOW_CAPACITY <= PROBE_BUFFER_ROW,
    "a buffer row holds both of the wing fit's scratches"
);

/// `buffer` cut into a wing window's [`Columns`].
fn columns(buffer: &mut ProbeBuffer) -> Columns<'_> {
    let [rates_radps, moments, angles_rad, scratch] = &mut buffer.rows;
    let (surface, lagged_bank) = scratch.split_at_mut(WINDOW_CAPACITY);
    Columns {
        rates_radps: cut(rates_radps),
        moments: cut(moments),
        angles_rad: cut(angles_rad),
        surface: cut(surface),
        lagged_bank: cut(lagged_bank),
    }
}

/// The first [`WINDOW_CAPACITY`] values of `row`.
fn cut(row: &mut [f32]) -> &mut [f32; WINDOW_CAPACITY] {
    row.first_chunk_mut().unwrap_or_else(|| {
        unreachable!("every cut row holds a window: asserted against PROBE_BUFFER_ROW")
    })
}

/// A recorded window's samples, as the fits read them.
struct Samples<'a> {
    rates_radps: &'a [f32; WINDOW_CAPACITY],
    moments: &'a [f32; WINDOW_CAPACITY],
    /// The angle of attack; on a roll axis, which reports none, the fit replaces it with the
    /// bank ([`fill_bank`]).
    angles_rad: &'a [f32; WINDOW_CAPACITY],
    len: usize,
}

/// Whether `angles` varied enough to fit their term on: the stiffness in angle of attack, or
/// the roll-in once [`fill_bank`] has put the bank there.
fn angle_varies(angles: &[f32]) -> bool {
    let (low, high) = angles
        .iter()
        .fold((f32::INFINITY, f32::NEG_INFINITY), |(low, high), &angle| {
            (low.min(angle), high.max(angle))
        });
    high - low > MIN_ANGLE_SPREAD_RAD
}

/// Replaces `angles` with the bank from the window's start, in rad: each sample's rate summed
/// over the samples before it. Near level the body roll rate is the bank's rate.
fn fill_bank(angles: &mut [f32], rates_radps: &[f32], sample_s: f32) {
    let mut bank_rad = 0.0;
    for (angle, &rate_radps) in angles.iter_mut().zip(rates_radps) {
        *angle = bank_rad;
        bank_rad += rate_radps * sample_s;
    }
}

/// What a window's angle is: the angle of attack, or (on a roll axis, which reports none) the
/// bank.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Angle {
    Attack,
    Bank,
}

/// One lag and delay's least squares: the terms and the RMS residual of the rate's change, in
/// rad/s².
struct Fit {
    terms: SVector<f64, TERMS>,
    residual: f64,
}

/// The [`WingModel`] fitted to `window` (see [`WingIdentifyProbe`]); `None` when no lag and
/// delay solve. On a roll axis, the window's angles become the bank.
fn fit(window: &mut Window) -> Option<WingModel> {
    let sample_s = window.sample_s();
    let len = window.len;
    let Columns {
        rates_radps,
        moments,
        angles_rad,
        surface,
        lagged_bank,
    } = columns(window.buffer);
    let angle = if angle_varies(&angles_rad[..len]) {
        Angle::Attack
    } else {
        fill_bank(&mut angles_rad[..len], &rates_radps[..len], sample_s);
        Angle::Bank
    };
    let with_angle = angle_varies(&angles_rad[..len]);
    let window = &Samples {
        rates_radps,
        moments,
        angles_rad,
        len,
    };
    let mut best: Option<(Fit, f32, usize)> = None;
    for lag_s in LAGS_S {
        lag_through(window, lag_s, sample_s, surface);
        for delay in 0..=MAX_DELAY_SAMPLES {
            let Some(fit) = fit_at(
                window,
                surface,
                window.angles_rad,
                delay,
                sample_s,
                with_angle,
            ) else {
                continue;
            };
            if best
                .as_ref()
                .is_none_or(|(kept, ..)| fit.residual < kept.residual)
            {
                best = Some((fit, lag_s, delay));
            }
        }
    }
    let (mut fit, lag_s, delay) = best?;
    let mut roll_in_lag_s = 0.0;
    if angle == Angle::Bank {
        // The sweep left `surface` at the last lag: rebuild the best one's.
        lag_through(window, lag_s, sample_s, surface);
        let (refined, bank_lag_s) = refine_roll(
            window,
            surface,
            lagged_bank,
            delay,
            sample_s,
            &fit,
            with_angle,
        );
        // The constant and starting rate only absorb the trim and the window's first rate.
        fit.terms[0] = refined.roll_in_per_s2;
        fit.terms[1] = -refined.damping_per_s;
        fit.terms[2] = refined.control_radps2;
        roll_in_lag_s = bank_lag_s;
    }
    let moments = &window.moments[..window.len];
    let trim_moment = moments.iter().sum::<f32>() / moments.len() as f32;
    let (stiffness_per_s2, roll_in_per_s2, path_turn_per_s) = match angle {
        Angle::Attack => (-fit.terms[0] as f32, 0.0, fit_path_turn(window, sample_s)?),
        Angle::Bank => (0.0, fit.terms[0] as f32, 0.0),
    };
    Some(WingModel {
        stiffness_per_s2,
        roll_in_per_s2,
        roll_in_lag_s,
        damping_per_s: -fit.terms[1] as f32,
        control_radps2: fit.terms[2] as f32,
        lag_s,
        delay_s: delay as f32 * sample_s,
        path_turn_per_s,
        trim_moment,
    })
}

/// The window's moments through a first-order lag of `lag_s` into `surface`, starting at the
/// first moment.
fn lag_through(window: &Samples, lag_s: f32, sample_s: f32, surface: &mut [f32; WINDOW_CAPACITY]) {
    let share = sample_s / (sample_s + lag_s);
    let mut lagged = window.moments[0];
    for (out, &moment) in surface.iter_mut().zip(&window.moments[..window.len]) {
        lagged += share * (moment - lagged);
        *out = lagged;
    }
}

/// The roll-in lags the fit tries past none, in s.
const ROLL_IN_LAGS_S: [f32; 7] = [0.05, 0.1, 0.15, 0.2, 0.3, 0.4, 0.6];

/// The share by which a roll-in lag must lower the simulated rate's RMS difference below the
/// bank's own before the fit takes it: 5%. The sim eXplora's lags lower it 11–29% from its
/// own gains, a third, and three times them; RealFlight's Titan Cobra's 0.5%, and the sim
/// Alia 250's at roll rate I 3 from a third of its gains 3.8%, a 0.6 s lag on a roll-in of
/// 0.1/s² that slowed its roll design to τ 1.5 s (#769).
const MIN_ROLL_IN_LAG_GAIN: f64 = 0.05;

/// A roll axis's terms refined to its rate ([`refine_roll_terms`]) from the least squares
/// `fit` at its `surface` and `delay`, and the roll-in lag they take: none, or, on a roll-in
/// above 0, the one of [`ROLL_IN_LAGS_S`] whose refined terms leave the least residual, where
/// it beats the bank's own by [`MIN_ROLL_IN_LAG_GAIN`] and still rolls in. `lagged_bank` is
/// scratch for each lag's bank.
fn refine_roll(
    window: &Samples,
    surface: &[f32; WINDOW_CAPACITY],
    lagged_bank: &mut [f32; WINDOW_CAPACITY],
    delay: usize,
    sample_s: f32,
    fit: &Fit,
    with_angle: bool,
) -> (RollTerms, f32) {
    let (terms, residual) =
        refine_roll_terms(window, surface, window.angles_rad, delay, sample_s, fit);
    let mut best = (terms, 0.0);
    let rolls_in = with_angle && terms.roll_in_per_s2 > 0.0;
    if !rolls_in {
        return best;
    }
    // On noise a lag beats the bank by a little.
    let mut to_beat = residual * (1.0 - MIN_ROLL_IN_LAG_GAIN);
    for bank_lag_s in ROLL_IN_LAGS_S {
        lag_bank(window, bank_lag_s, sample_s, lagged_bank);
        let Some(start) = fit_at(window, surface, lagged_bank, delay, sample_s, true) else {
            continue;
        };
        let (terms, residual) =
            refine_roll_terms(window, surface, lagged_bank, delay, sample_s, &start);
        if takes_roll_in_lag(&terms, residual, to_beat) {
            best = (terms, bank_lag_s);
            to_beat = residual;
        }
    }
    best
}

/// Whether the fit takes a roll-in lag whose refined `terms` leave `residual`: only on a
/// roll-in still above 0 through the lag (a lag on a roll-out would describe a wing the
/// design flies as one that doesn't roll in) and a residual below `to_beat`.
fn takes_roll_in_lag(terms: &RollTerms, residual: f64, to_beat: f64) -> bool {
    terms.roll_in_per_s2 > 0.0 && residual < to_beat
}

/// The window's bank through a first-order lag of `lag_s` into `lagged`, from the first.
fn lag_bank(window: &Samples, lag_s: f32, sample_s: f32, lagged: &mut [f32; WINDOW_CAPACITY]) {
    let share = sample_s / (sample_s + lag_s);
    let mut bank_rad = window.angles_rad[0];
    for (out, &angle) in lagged.iter_mut().zip(&window.angles_rad[..window.len]) {
        bank_rad += share * (angle - bank_rad);
        *out = bank_rad;
    }
}

/// The least squares of the rate's change per second from sample `k − 1` to `k` on the angle
/// (when `with_angle`) and the rate between them, `surface` `delay` samples before `k` (the
/// moments that moved the rate), and a constant. `None` when it doesn't solve or the window is
/// too short.
fn fit_at(
    window: &Samples,
    surface: &[f32; WINDOW_CAPACITY],
    angles: &[f32; WINDOW_CAPACITY],
    delay: usize,
    sample_s: f32,
    with_angle: bool,
) -> Option<Fit> {
    let len = window.len;
    if len < delay + TERMS + 2 {
        return None;
    }
    let between = |values: &[f32; WINDOW_CAPACITY], k: usize| 0.5 * (values[k] + values[k - 1]);
    let regressors = |k: usize| {
        let angle = if with_angle { between(angles, k) } else { 0.0 };
        SVector::<f64, TERMS>::new(
            f64::from(angle),
            f64::from(between(window.rates_radps, k)),
            f64::from(surface[k - delay]),
            1.0,
        )
    };
    let accel =
        |k: usize| f64::from((window.rates_radps[k] - window.rates_radps[k - 1]) / sample_s);
    let first = delay + 1;
    let mut normal = SMatrix::<f64, TERMS, TERMS>::zeros();
    let mut moment = SVector::<f64, TERMS>::zeros();
    let mut accel_squares = 0.0f64;
    for k in first..len {
        let (x, y) = (regressors(k), accel(k));
        normal += x * x.transpose();
        moment += x * y;
        accel_squares += y * y;
    }
    if !with_angle {
        // No angle term: its row and column are empty, so pin its weight to 0.
        normal[(0, 0)] = 1.0;
    }
    let terms = normal.lu().solve(&moment)?;
    // The least squares' residual without a second pass: Σ(y − x·θ)² = Σy² − θ·Σxy at the
    // solution, θ the terms. Rounding can take it a hair below 0.
    let sum_squares = (accel_squares - terms.dot(&moment)).max(0.0);
    let count = (len - first) as f64;
    terms.iter().all(|term| term.is_finite()).then(|| Fit {
        terms,
        residual: libm::sqrt(sum_squares / count),
    })
}

/// A roll axis's terms, simulated: `rate′ = roll_in·bank − damping·rate + control·surface +
/// constant` from `start_radps` on the sample before the fit's first.
#[derive(Clone, Copy, Debug, PartialEq)]
struct RollTerms {
    roll_in_per_s2: f64,
    damping_per_s: f64,
    control_radps2: f64,
    constant_radps2: f64,
    start_radps: f64,
}

impl RollTerms {
    /// The terms of a least squares `fit` at `delay`, starting from the window's rate.
    fn from_fit(fit: &Fit, window: &Samples, delay: usize) -> Self {
        Self {
            roll_in_per_s2: fit.terms[0],
            damping_per_s: -fit.terms[1],
            control_radps2: fit.terms[2],
            constant_radps2: fit.terms[3],
            start_radps: f64::from(window.rates_radps[delay]),
        }
    }

    fn as_vector(&self) -> SVector<f64, ROLL_TERMS> {
        SVector::<f64, ROLL_TERMS>::from([
            self.roll_in_per_s2,
            self.damping_per_s,
            self.control_radps2,
            self.constant_radps2,
            self.start_radps,
        ])
    }

    fn from_vector(terms: &SVector<f64, ROLL_TERMS>) -> Self {
        Self {
            roll_in_per_s2: terms[0],
            damping_per_s: terms[1],
            control_radps2: terms[2],
            constant_radps2: terms[3],
            start_radps: terms[4],
        }
    }
}

/// Terms of a roll axis's simulated fit: roll-in, damping, control, a constant, and the
/// starting rate.
const ROLL_TERMS: usize = 5;

/// Most refinement steps.
const MAX_REFINE_STEPS: usize = 20;

/// The refinement's damping on a step, as a share of the curvature, to start; a step that
/// doesn't lower the residual raises it tenfold, one that does lowers it tenfold.
const REFINE_DAMPING: f64 = 1e-3;

/// The refinement gives up once its damping passes this: no step lowers the residual.
const MAX_REFINE_DAMPING: f64 = 1e6;

/// The roll terms that leave the least RMS difference between the window's rate and the one
/// they simulate from its moments at `fit`'s lag and delay, refined from `fit` by damped
/// Gauss-Newton steps (Levenberg-Marquardt). The least squares on the rate's change reads a
/// noisy rate's damping low: the X-Plane Alia 250's at 4.2/s where its rate refines to 7.2/s
/// (#694).
fn refine_roll_terms(
    window: &Samples,
    surface: &[f32; WINDOW_CAPACITY],
    bank: &[f32; WINDOW_CAPACITY],
    delay: usize,
    sample_s: f32,
    fit: &Fit,
) -> (RollTerms, f64) {
    let mut terms = RollTerms::from_fit(fit, window, delay);
    let mut slopes = Slopes::zeros();
    let mut residual = simulate(
        window,
        surface,
        bank,
        delay,
        sample_s,
        &terms,
        Some(&mut slopes),
    );
    let mut damping = REFINE_DAMPING;
    for _ in 0..MAX_REFINE_STEPS {
        if damping > MAX_REFINE_DAMPING {
            break;
        }
        let mut curvature = slopes.curvature;
        for k in 0..ROLL_TERMS {
            curvature[(k, k)] *= 1.0 + damping;
        }
        let Some(step) = curvature.lu().solve(&slopes.gradient) else {
            break;
        };
        let tried = RollTerms::from_vector(&(terms.as_vector() + step));
        let mut tried_slopes = Slopes::zeros();
        let tried_residual = simulate(
            window,
            surface,
            bank,
            delay,
            sample_s,
            &tried,
            Some(&mut tried_slopes),
        );
        if tried_residual < residual {
            (terms, slopes, residual) = (tried, tried_slopes, tried_residual);
            damping /= 10.0;
        } else {
            damping *= 10.0;
        }
    }
    (terms, residual)
}

/// A simulated fit's first-order slopes: `JᵀJ` and `Jᵀe` of the rate's error `e` against
/// each term's effect on the simulated rate `J`.
struct Slopes {
    curvature: SMatrix<f64, ROLL_TERMS, ROLL_TERMS>,
    gradient: SVector<f64, ROLL_TERMS>,
}

impl Slopes {
    fn zeros() -> Self {
        Self {
            curvature: SMatrix::zeros(),
            gradient: SVector::zeros(),
        }
    }
}

/// The RMS difference, in rad/s, between the window's rate and the rate `terms` simulate from
/// `surface` `delay` samples late and the window's bank, over the samples [`fit_at`] fits;
/// with `slopes`, also each term's effect on it. Each step takes the rate and bank between two
/// samples, as the least squares does: `rate_k = rate_(k−1) + sample·(roll_in·bank −
/// damping·(rate_k + rate_(k−1))/2 + control·surface + constant)`. Infinite when the
/// simulation runs away.
fn simulate(
    window: &Samples,
    surface: &[f32; WINDOW_CAPACITY],
    bank: &[f32; WINDOW_CAPACITY],
    delay: usize,
    sample_s: f32,
    terms: &RollTerms,
    mut slopes: Option<&mut Slopes>,
) -> f64 {
    let h = f64::from(sample_s);
    let half_damping = 0.5 * h * terms.damping_per_s;
    // rate_k = carry·rate_(k−1) + gain·(control·surface + constant), and their slopes in
    // damping.
    let carry = (1.0 - half_damping) / (1.0 + half_damping);
    let gain = h / (1.0 + half_damping);
    let carry_per_damping = -h / ((1.0 + half_damping) * (1.0 + half_damping));
    let gain_per_damping = -0.5 * h * h / ((1.0 + half_damping) * (1.0 + half_damping));
    let first = delay + 1;
    let mut rate = terms.start_radps;
    // The simulated rate's slope in roll-in, damping, control, constant, and starting rate.
    let mut effect = SVector::<f64, ROLL_TERMS>::from([0.0, 0.0, 0.0, 0.0, 1.0]);
    let mut sum_squares = 0.0f64;
    for k in first..window.len {
        let moment = f64::from(surface[k - delay]);
        let bank_rad = f64::from(0.5 * (bank[k] + bank[k - 1]));
        let push =
            terms.roll_in_per_s2 * bank_rad + terms.control_radps2 * moment + terms.constant_radps2;
        effect = SVector::<f64, ROLL_TERMS>::from([
            carry * effect[0] + gain * bank_rad,
            carry * effect[1] + carry_per_damping * rate + gain_per_damping * push,
            carry * effect[2] + gain * moment,
            carry * effect[3] + gain,
            carry * effect[4],
        ]);
        rate = carry * rate + gain * push;
        let error = f64::from(window.rates_radps[k]) - rate;
        sum_squares += error * error;
        if let Some(slopes) = slopes.as_deref_mut() {
            slopes.curvature += effect * effect.transpose();
            slopes.gradient += effect * error;
        }
    }
    let count = window.len.saturating_sub(first).max(1) as f64;
    let residual = libm::sqrt(sum_squares / count);
    if residual.is_finite() {
        residual
    } else {
        f64::INFINITY
    }
}

/// The flight path's turn per rad of angle of attack, in 1/s: the climb angle changes at
/// `rate − α′`, regressed on α with a constant, each between two samples. `None` when α
/// doesn't vary.
fn fit_path_turn(window: &Samples, sample_s: f32) -> Option<f32> {
    let (mut sxx, mut sx, mut sxy, mut sy, mut n) = (0.0f64, 0.0f64, 0.0f64, 0.0f64, 0.0f64);
    for k in 1..window.len {
        let (alphas, rates) = (&window.angles_rad, &window.rates_radps);
        let alpha = f64::from(0.5 * (alphas[k] + alphas[k - 1]));
        let alpha_rate = (alphas[k] - alphas[k - 1]) / sample_s;
        let path_rate = f64::from(0.5 * (rates[k] + rates[k - 1]) - alpha_rate);
        sxx += alpha * alpha;
        sx += alpha;
        sxy += alpha * path_rate;
        sy += path_rate;
        n += 1.0;
    }
    let spread = n * sxx - sx * sx;
    (spread > 0.0).then_some(((n * sxy - sx * sy) / spread) as f32)
}
