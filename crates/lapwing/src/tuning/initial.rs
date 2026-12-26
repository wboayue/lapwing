//! A copter's first gains from what can be measured on the bench, with no flight: its mass, size,
//! thrust, motor lag, prop size, inertia, and yaw torque ([`AirframeInputs`]) go to a stabilizer
//! config and a hover thrust ([`estimate`]).
//!
//! The estimate predicts each axis's [`RateModel`] from the physics (how fast a unit of moment
//! turns the frame, and the motors' lag), then runs the autotune's own design on it
//! ([`design_rate`], [`design_angle_p`]). The autotune fits the same model in flight; here it
//! is worked out instead. Its margin comes from the delay it assumes: a real build answers
//! later than its motors' lag alone says (ESC and gyro latency, a filter, a slower loop), so
//! the design assumes [`InitialConfig::assumed_latency_s`] more delay than one tick, rounded up
//! to whole ticks. More assumed delay is a lower crossover: lower P and D, errors on the
//! sluggish side, as a first hover wants. Method, evidence, and the rejected designs:
//! `docs/architecture/autotune.md#initial-gains`.
//!
//! # Examples
//!
//! ```
//! use lapwing::Vec3;
//! use lapwing::tuning::initial::{AirframeInputs, InitialConfig, MaxThrust, estimate};
//!
//! // A 1.47 kg, 500 mm quad with 10-inch props: Quail X4.
//! let inputs = AirframeInputs {
//!     mass_kg: 1.473,
//!     diagonal_m: 0.5,
//!     thrust: MaxThrust::ThrustToWeight(2.96),
//!     thrust_exponent: 1.5,
//!     motor_time_constant_s: 0.06,
//!     prop_diameter_m: 0.254,
//!     // The sim model's inertia and yaw torque: the real Quail's await a measurement (#994).
//!     inertia_kgm2: Vec3::new(0.0283, 0.0283, 0.0566),
//!     yaw_torque_per_thrust_m: 0.032,
//! };
//! let estimate = estimate(&inputs, &InitialConfig::default()).expect("a design");
//! assert!((estimate.hover_thrust - 0.396).abs() < 0.001);
//! assert_eq!(estimate.stabilizer.gyro_cutoff_hz, 42.0);
//! assert!(estimate.stabilizer.validate().is_ok());
//! ```

use thiserror::Error;

use super::autotune::{COPTER_LOOP_SHAPING, LARGE_COPTER_LOOP_SHAPING};
use super::identify::MAX_DELAY_TICKS;
use super::{DesignError, LoopShapingConfig, RateModel, design_angle_p, design_rate};
use crate::controllers::{
    AttitudeControllerConfig, BodyRateControllerConfig, Gains, GyroFilters, InvalidConfig,
    RATE_I_PER_P, YAW_RATE_I_PER_P, YawControllerConfig, check, check_limit, check_positive,
    check_unit_interval,
};
use crate::mixers::MixerConfig;
use crate::stabilizers::copter::{CopterStabilizerConfig, TunedLoop};
use crate::{GRAVITY, Vec3};

#[cfg(test)]
mod tests;

/// Motors on the frames [`estimate`] covers: an X quad.
const MOTORS: f32 = 4.0;

/// What a builder measures on the bench: the inputs of [`estimate`], for an X quad.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AirframeInputs {
    /// Take-off mass, battery included, in kg.
    pub mass_kg: f32,
    /// Motor to motor across the frame's diagonal, in m.
    pub diagonal_m: f32,
    /// Each motor's thrust at full command, given directly or as the whole frame's
    /// thrust-to-weight.
    pub thrust: MaxThrust,
    /// How a motor's thrust grows with its command: thrust is `max · command^n`. 2 for a prop
    /// whose speed follows the command; RealFlight's quads read 1.5–1.85 (#360, #956).
    pub thrust_exponent: f32,
    /// A motor's first-order lag from command to thrust, in s: its time to 63% of a step.
    pub motor_time_constant_s: f32,
    /// Prop diameter, in m: sets the gyro low-pass ([`gyro_cutoff_hz`]).
    pub prop_diameter_m: f32,
    /// Principal inertia (roll, pitch, yaw), in kg·m², measured: a bifilar pendulum per axis,
    /// or CAD mass properties with the motors, props, and battery in. No size-based model
    /// stands in for it: a ring of half the mass through the motors reads `quad_x`'s at 0.39×
    /// and the Alia 250's yaw at 3.1×: `quad_x`'s rate P comes out at 0.12× its tune and the
    /// Alia's yaw rate P at 3.4× (#995).
    pub inertia_kgm2: Vec3,
    /// Prop drag torque about the yaw axis per newton of thrust, in m, measured: a thrust
    /// stand's torque over its thrust near the hover, or the prop maker's torque and thrust
    /// tables.
    pub yaw_torque_per_thrust_m: f32,
}

/// A motor's thrust at full command, as measured.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum MaxThrust {
    /// One motor's, in N (a thrust stand's reading).
    PerMotorN(f32),
    /// All the motors' together over the frame's weight (above 1 to lift it).
    ThrustToWeight(f32),
}

/// What [`estimate`] assumes beyond the airframe: the loop, the margin, and the mixer.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct InitialConfig {
    /// The flight loop's tick, in s: at least `1 / MAX_LOOP_HZ` ([`MAX_LOOP_HZ`]).
    pub dt_s: f32,
    /// Delay assumed past the one tick the loop always adds, in s, rounded up to whole ticks:
    /// the conservative margin, at most [`InitialConfig::max_assumed_latency_s`]. Higher: lower
    /// P and D, a slower first hover. Lower: closer to what the autotune finds, and less room
    /// for a build that answers later than assumed.
    pub assumed_latency_s: f32,
    /// Share of the designed rate P and D kept, in `(0, 1]`: a second margin, multiplying.
    /// Lower: a slower rate loop, around which the angle loop keeps less P; at 0.5 the Alia
    /// 250's angle design finds none that keeps its margin.
    pub gain_back_off: f32,
    /// The mixer the gains fly through: its thrust factor sets the moments' headroom and the
    /// hover thrust, its yaw ratio the yaw moment's share.
    pub mixer: MixerConfig,
    /// Motor lag, in s, at or past which the frame is a large copter: designed without rate D
    /// or I and without angle D, as the autotune's large-copter plan tunes it
    /// ([`LARGE_COPTER_LOOP_SHAPING`]).
    pub large_lag_s: f32,
    /// The gyro low-pass, in Hz; `None`: from the prop diameter ([`gyro_cutoff_hz`]), which
    /// on props under about 2.7 inches reaches a 250 Hz loop's Nyquist rate (no low-pass).
    pub gyro_cutoff_hz: Option<f32>,
}

/// [`InitialConfig::dt_s`]'s default: the flight loop's 250 Hz.
pub const DEFAULT_DT_S: f32 = 0.004;

/// The fastest loop [`estimate`] designs for, in Hz: the ARK FPV's configured gyro rate, its
/// IIM-42653 at ODR 0x06, 1 kHz (`docs/hardware/iim-42653.md`). That is the board's setting, not
/// a sensor limit: a board that reads its gyro faster raises it. A faster loop reruns on the
/// same reading. It bounds the delay at 37 ticks (36 ms of assumed latency plus the loop's own
/// tick).
pub const MAX_LOOP_HZ: f32 = 1000.0;

/// [`InitialConfig::assumed_latency_s`]'s default, in s: 15 ms, five ticks of delay at 250 Hz. Its
/// designs meet the step spec on every sim copter, clean and with 10 ms of delay the design didn't
/// model (the Alia 250's yaw aside, #980), the small copters' rate loops rising in 0.10–0.18 s
/// clean at rate P 0.16–0.31× their autotuned. With no assumed latency, every one misses a
/// band with 10 ms of delay and four overshoot; at 10 ms, `quad_x`'s heading steps clip (#406).
pub const DEFAULT_ASSUMED_LATENCY_S: f32 = 0.015;

/// [`InitialConfig::gain_back_off`]'s default: none past the assumed latency (#406).
pub const DEFAULT_GAIN_BACK_OFF: f32 = 1.0;

/// [`InitialConfig::large_lag_s`]'s default, in s: between the small quads' 15–60 ms lags and
/// the Alia 250's 0.17 s.
pub const DEFAULT_LARGE_LAG_S: f32 = 0.1;

impl Default for InitialConfig {
    fn default() -> Self {
        Self {
            dt_s: DEFAULT_DT_S,
            assumed_latency_s: DEFAULT_ASSUMED_LATENCY_S,
            gain_back_off: DEFAULT_GAIN_BACK_OFF,
            mixer: MixerConfig::default(),
            large_lag_s: DEFAULT_LARGE_LAG_S,
            gyro_cutoff_hz: None,
        }
    }
}

/// The estimate: a stabilizer config and hover thrust, and the steps behind them.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct InitialEstimate {
    /// Core's defaults with the designed gains, the thrust curve that linearizes the motors
    /// (`1 / thrust_exponent`), and the gyro low-pass.
    pub stabilizer: CopterStabilizerConfig,
    /// The linear thrust setpoint that holds a level hover (guidance's
    /// [`hover_thrust`](crate::controllers::AltitudeControllerConfig::hover_thrust)).
    pub hover_thrust: f32,
    /// The physics and design steps the gains come from.
    pub steps: Steps,
}

/// Where an [`InitialEstimate`]'s numbers come from, in the order they're worked out.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Steps {
    /// Each motor's thrust at full command, in N.
    pub max_thrust_n: f32,
    /// All the motors' thrust over the weight.
    pub thrust_to_weight: f32,
    /// The motor command that carries the weight: `(1 / thrust_to_weight)^(1/n)`.
    pub hover_command: f32,
    /// Distance from the roll and pitch axes to each motor, in m.
    pub moment_arm_m: f32,
    /// Inertia (roll, pitch, yaw), in kg·m².
    pub inertia_kgm2: Vec3,
    /// Yaw torque per newton of thrust, in m.
    pub yaw_torque_per_thrust_m: f32,
    /// Thrust one motor gains per unit of moment command around the hover, in N.
    pub thrust_per_moment_n: f32,
    /// Angular acceleration per unit of moment command (roll, pitch, yaw), in rad/s².
    pub accel_radps2: Vec3,
    /// Ticks from a moment command to its effect the design assumes.
    pub delay_ticks: usize,
    /// Whether the frame is a large copter ([`InitialConfig::large_lag_s`]).
    pub large: bool,
    /// The rate gains the design found (roll, pitch, yaw), before
    /// [`InitialConfig::gain_back_off`].
    pub designed_rate: [Gains; 3],
}

/// Why [`estimate`] has no gains.
#[derive(Clone, Copy, Debug, PartialEq, Error)]
pub enum InitialError {
    /// An input or config field is out of its range: names it.
    #[error(transparent)]
    Invalid(#[from] InvalidConfig),
    /// The motors can't hold a hover with the mixer's headroom left for moments: the hover
    /// command is at or past the thrust factor (a thrust-to-weight at or near 1).
    #[error(
        "hovers at motor command {hover_command:.3}, past the mixer's thrust factor {thrust_factor}: no headroom for moments"
    )]
    NoHoverHeadroom {
        /// The motor command that carries the weight.
        hover_command: f32,
        /// The mixer's share of each motor's range for thrust.
        thrust_factor: f32,
    },
    /// The design found no gains for a loop: names it.
    #[error("no design for the {target:?} loop: {error}")]
    Design {
        /// The loop with no design.
        target: TunedLoop,
        /// Why.
        error: DesignError,
    },
    /// The assumed latency is past the most this loop rate takes
    /// ([`InitialConfig::max_assumed_latency_s`]).
    #[error(
        "assumed_latency_s {latency_s:.4} s ({ticks:.1} ticks) is past this loop rate's most, {max_s:.4} s ({max_ticks:.1} ticks)"
    )]
    LatencyPastBound {
        /// The assumed latency, in s.
        latency_s: f32,
        /// The assumed latency in ticks of the loop.
        ticks: f32,
        /// The most this loop rate takes, in s.
        max_s: f32,
        /// The most this loop rate takes, in ticks.
        max_ticks: f32,
    },
}

/// First gains for an X quad from `inputs`: see the [module docs](self).
///
/// 1. The motor command that holds the hover, `(1 / thrust_to_weight)^(1/n)`. Around it a unit
///    of moment command moves each motor's thrust by the curve's slope there times the mixer's
///    headroom: `n · max_thrust · hover^(n−1) · (1 − thrust_factor)`.
/// 2. Roll and pitch: the four motors push on their arms, so a unit of moment turns the frame at
///    `4 · arm · that thrust / inertia` rad/s². Yaw: the props' drag torque, `4 · yaw torque per
///    thrust · that thrust · yaw_ratio / yaw inertia`.
/// 3. Each axis is that acceleration through the motors' lag and the assumed delay: a
///    [`RateModel::lagged_integrator`].
/// 4. The autotune's design: rate P (and D that cancels the lag, on a small copter) at its
///    phase margin through the gyro low-pass, rate I from P ([`RATE_I_PER_P`],
///    [`YAW_RATE_I_PER_P`]); angle P around that rate loop; heading P around the yaw loop.
///
/// # Errors
///
/// [`InitialError::Invalid`] for an input or config field out of range (non-positive, NaN, or
/// infinite), [`InitialError::LatencyPastBound`] for an assumed latency past the loop rate's
/// most, [`InitialError::NoHoverHeadroom`] when the motors can't hover with headroom, and
/// [`InitialError::Design`] when a loop has no design.
pub fn estimate(
    inputs: &AirframeInputs,
    config: &InitialConfig,
) -> Result<InitialEstimate, InitialError> {
    inputs.validate()?;
    config.validate()?;
    check_latency(config)?;
    let weight_n = inputs.mass_kg * GRAVITY;
    let max_thrust_n = match inputs.thrust {
        MaxThrust::PerMotorN(thrust_n) => thrust_n,
        MaxThrust::ThrustToWeight(ratio) => weight_n * ratio / MOTORS,
    };
    let thrust_to_weight = MOTORS * max_thrust_n / weight_n;
    let n = inputs.thrust_exponent;
    let hover_command = libm::powf(1.0 / thrust_to_weight, 1.0 / n);
    let thrust_factor = config.mixer.thrust_factor;
    if hover_command >= thrust_factor {
        return Err(InitialError::NoHoverHeadroom {
            hover_command,
            thrust_factor,
        });
    }
    let thrust_curve_exponent = 1.0 / n;
    let hover_thrust = thrust_setpoint_for(
        weight_n / MOTORS,
        max_thrust_n,
        thrust_factor,
        n,
        thrust_curve_exponent,
    );

    // Physics: acceleration per unit of moment command on each axis.
    let moment_arm_m = x_moment_arm_m(inputs.diagonal_m);
    let inertia_kgm2 = inputs.inertia_kgm2;
    let yaw_torque_per_thrust_m = inputs.yaw_torque_per_thrust_m;
    let headroom = 1.0 - thrust_factor;
    let thrust_per_moment_n = n * max_thrust_n * libm::powf(hover_command, n - 1.0) * headroom;
    let roll_pitch_torque_nm = MOTORS * moment_arm_m * thrust_per_moment_n;
    let yaw_torque_nm =
        MOTORS * yaw_torque_per_thrust_m * thrust_per_moment_n * config.mixer.yaw_ratio;
    let accel_radps2 = Vec3::new(
        roll_pitch_torque_nm / inertia_kgm2.x,
        roll_pitch_torque_nm / inertia_kgm2.y,
        yaw_torque_nm / inertia_kgm2.z,
    );

    // Design: the autotune's, on the predicted models.
    let delay_ticks = delay_ticks(config.assumed_latency_s, config.dt_s);
    let lag_s = inputs.motor_time_constant_s;
    let large = lag_s >= config.large_lag_s;
    let shaping = if large {
        LARGE_COPTER_LOOP_SHAPING
    } else {
        COPTER_LOOP_SHAPING
    };
    let gyro_cutoff_hz = config
        .gyro_cutoff_hz
        .unwrap_or_else(|| gyro_cutoff_hz(inputs.prop_diameter_m));
    let filters = GyroFilters::low_pass(gyro_cutoff_hz);
    let model = |axis: usize| {
        RateModel::lagged_integrator(accel_radps2[axis], lag_s, delay_ticks, config.dt_s)
    };
    let defaults = CopterStabilizerConfig::default();
    let angle_start = Gains {
        d: if large {
            0.0
        } else {
            defaults.attitude.roll_gains.d
        },
        ..defaults.attitude.roll_gains
    };
    let mut designed_rate = [Gains::default(); 3];
    let mut rate = [Gains::default(); 3];
    let mut angle = [angle_start; 2];
    let axes = [
        (TunedLoop::RollRate, TunedLoop::Roll),
        (TunedLoop::PitchRate, TunedLoop::Pitch),
    ];
    for (axis, (rate_loop, angle_loop)) in axes.into_iter().enumerate() {
        let model = model(axis);
        designed_rate[axis] = design(
            rate_loop,
            design_rate(&model, Gains::default(), filters, &shaping),
        )?;
        let p = designed_rate[axis].p * config.gain_back_off;
        rate[axis] = Gains {
            p,
            i: if large { 0.0 } else { RATE_I_PER_P * p },
            d: designed_rate[axis].d * config.gain_back_off,
        };
        angle[axis].p = design(
            angle_loop,
            design_angle_p(&model, rate[axis], angle_start, filters, &shaping),
        )?;
    }

    // Yaw: prop drag acts through the same lag, which nothing cancels (no yaw D).
    let yaw_shaping = LoopShapingConfig {
        cancel_lag: false,
        ..shaping
    };
    let yaw_model = model(2);
    designed_rate[2] = design(
        TunedLoop::YawRate,
        design_rate(&yaw_model, Gains::default(), filters, &yaw_shaping),
    )?;
    let yaw_p = designed_rate[2].p * config.gain_back_off;
    rate[2] = Gains {
        p: yaw_p,
        i: if large { 0.0 } else { YAW_RATE_I_PER_P * yaw_p },
        d: 0.0,
    };
    let heading = Gains {
        p: design(
            TunedLoop::Heading,
            design_angle_p(
                &yaw_model,
                rate[2],
                defaults.yaw.gains,
                filters,
                &yaw_shaping,
            ),
        )?,
        ..defaults.yaw.gains
    };

    let stabilizer = CopterStabilizerConfig {
        body_rate: BodyRateControllerConfig {
            roll_gains: rate[0],
            pitch_gains: rate[1],
            yaw_gains: rate[2],
            ..defaults.body_rate
        },
        attitude: AttitudeControllerConfig {
            roll_gains: angle[0],
            pitch_gains: angle[1],
            ..defaults.attitude
        },
        yaw: YawControllerConfig {
            gains: heading,
            ..defaults.yaw
        },
        thrust_curve_exponent,
        gyro_cutoff_hz,
        ..defaults
    };
    Ok(InitialEstimate {
        stabilizer,
        hover_thrust,
        steps: Steps {
            max_thrust_n,
            thrust_to_weight,
            hover_command,
            moment_arm_m,
            inertia_kgm2,
            yaw_torque_per_thrust_m,
            thrust_per_moment_n,
            accel_radps2,
            delay_ticks,
            large,
            designed_rate,
        },
    })
}

impl AirframeInputs {
    /// Checks every input is positive and finite (a given inertia's each axis).
    ///
    /// # Errors
    ///
    /// The first input that isn't, by name.
    pub fn validate(&self) -> Result<(), InvalidConfig> {
        check_positive("mass_kg", self.mass_kg)?;
        check_positive("diagonal_m", self.diagonal_m)?;
        match self.thrust {
            MaxThrust::PerMotorN(thrust_n) => check_positive("max_thrust_n", thrust_n)?,
            MaxThrust::ThrustToWeight(ratio) => check_positive("thrust_to_weight", ratio)?,
        }
        check_positive("thrust_exponent", self.thrust_exponent)?;
        check_positive("motor_time_constant_s", self.motor_time_constant_s)?;
        check_positive("prop_diameter_m", self.prop_diameter_m)?;
        check(
            "inertia_kgm2",
            self.inertia_kgm2
                .iter()
                .all(|kgm2| *kgm2 > 0.0 && kgm2.is_finite()),
            "positive and finite on each axis",
        )?;
        check_positive("yaw_torque_per_thrust_m", self.yaw_torque_per_thrust_m)?;
        Ok(())
    }
}

impl InitialConfig {
    /// Checks every field's stated range: the mixer's as `TableMixer` takes it, but a yaw ratio
    /// above 0, since the yaw design needs a yaw moment.
    ///
    /// # Errors
    ///
    /// The first field out of range, by name.
    pub fn validate(&self) -> Result<(), InvalidConfig> {
        check_positive("dt_s", self.dt_s)?;
        check(
            "dt_s",
            self.dt_s >= 1.0 / MAX_LOOP_HZ,
            "at least 1 / MAX_LOOP_HZ: a loop at most 1000 Hz",
        )?;
        check_limit("assumed_latency_s", self.assumed_latency_s)?;
        check_unit_interval("gain_back_off", self.gain_back_off)?;
        check(
            "mixer.thrust_factor",
            self.mixer.thrust_factor > 0.0 && self.mixer.thrust_factor < 1.0,
            "in (0, 1)",
        )?;
        check_positive("mixer.yaw_ratio", self.mixer.yaw_ratio)?;
        check_positive("large_lag_s", self.large_lag_s)?;
        if let Some(cutoff_hz) = self.gyro_cutoff_hz {
            check_limit("gyro_cutoff_hz", cutoff_hz)?;
        }
        Ok(())
    }

    /// The most [`InitialConfig::assumed_latency_s`] takes at this loop rate, in s: the longer
    /// of 9 ticks and 36 ms. At the default 250 Hz both are the autotune fit's longest delay
    /// with the loop's own tick ([`MAX_DELAY_TICKS`]), a model the autotune could have
    /// fitted. Latency is a time, not a tick count, so a faster loop keeps the 36 ms: at
    /// 1000 Hz ([`MAX_LOOP_HZ`]), 36 ticks, and the default 15 ms designs at every loop rate up to
    /// it.
    ///
    /// # Examples
    ///
    /// ```
    /// use lapwing::tuning::initial::InitialConfig;
    ///
    /// let at = |dt_s| InitialConfig { dt_s, ..InitialConfig::default() };
    /// assert!((at(0.004).max_assumed_latency_s() - 0.036).abs() < 1e-6);
    /// assert!((at(0.001).max_assumed_latency_s() - 0.036).abs() < 1e-6);
    /// assert!((at(0.01).max_assumed_latency_s() - 0.09).abs() < 1e-6);
    /// ```
    pub fn max_assumed_latency_s(&self) -> f32 {
        (MAX_ASSUMED_LATENCY_TICKS * self.dt_s).max(MAX_ASSUMED_LATENCY_S)
    }
}

/// [`InitialError::LatencyPastBound`] when `config`'s assumed latency is past
/// [`InitialConfig::max_assumed_latency_s`], within a tick's `f32` rounding.
fn check_latency(config: &InitialConfig) -> Result<(), InitialError> {
    let max_s = config.max_assumed_latency_s();
    let ticks = config.assumed_latency_s / config.dt_s;
    let max_ticks = max_s / config.dt_s;
    if ticks <= max_ticks + TICK_ROUNDING {
        return Ok(());
    }
    Err(InitialError::LatencyPastBound {
        latency_s: config.assumed_latency_s,
        ticks,
        max_s,
        max_ticks,
    })
}

/// `result` with its error named for `target`.
fn design<T>(target: TunedLoop, result: Result<T, DesignError>) -> Result<T, InitialError> {
    result.map_err(|error| InitialError::Design { target, error })
}

/// Ticks from a moment command to its effect: the one the loop always adds, plus
/// `latency_s` rounded up to whole ticks. A latency a whole number of ticks long, within `f32`
/// rounding, stays that many: 10 ms at 250 Hz is 2.5 ticks, which rounding to the nearest would
/// put on either side by the last bit.
fn delay_ticks(latency_s: f32, dt_s: f32) -> usize {
    let ticks = latency_s / dt_s - TICK_ROUNDING;
    1 + libm::ceilf(ticks.max(0.0)) as usize
}

/// [`InitialConfig::max_assumed_latency_s`]'s ticks: with the loop's own tick, the autotune
/// fit's longest delay ([`MAX_DELAY_TICKS`]).
const MAX_ASSUMED_LATENCY_TICKS: f32 = (MAX_DELAY_TICKS - 1) as f32;

/// [`InitialConfig::max_assumed_latency_s`]'s floor, in s: those ticks at the default 250 Hz.
const MAX_ASSUMED_LATENCY_S: f32 = MAX_ASSUMED_LATENCY_TICKS * DEFAULT_DT_S;

/// Share of a tick that [`delay_ticks`] reads as `f32` rounding, not latency.
const TICK_ROUNDING: f32 = 1e-3;

/// The gyro low-pass for props of `prop_diameter_m`, in Hz: Mission Planner's initial
/// parameters fit (`ConfigInitialParams`'s `calc_values`, `INS_GYRO_FILTER`), a power law
/// that falls with prop size, rounded to whole hertz and held at 20 Hz or above: 75 Hz on
/// 5-inch props, 42 Hz on 10-inch. Bigger props spin slower, so their vibration sits lower and
/// the filter moves down to meet it, trading the rate loop's lag for less noise. The rule
/// knows no loop rate: under about 2.7-inch props it gives 125 Hz or more, at or past a 250 Hz
/// loop's Nyquist rate, which [`GyroFilters`] flies as no low-pass, so such a frame wants
/// [`InitialConfig::gyro_cutoff_hz`] given.
///
/// # Examples
///
/// ```
/// use lapwing::tuning::initial::gyro_cutoff_hz;
///
/// let inch_m = 0.0254;
/// assert_eq!(gyro_cutoff_hz(5.0 * inch_m), 75.0);
/// assert_eq!(gyro_cutoff_hz(10.0 * inch_m), 42.0);
/// assert_eq!(gyro_cutoff_hz(30.0 * inch_m), 20.0);
/// ```
pub fn gyro_cutoff_hz(prop_diameter_m: f32) -> f32 {
    let inches = prop_diameter_m / METERS_PER_INCH;
    let fit_hz = GYRO_CUTOFF_AT_ONE_INCH_HZ * libm::powf(inches, -GYRO_CUTOFF_FALLOFF);
    libm::roundf(fit_hz).max(MIN_GYRO_CUTOFF_HZ)
}

/// The gyro fit's cutoff for a 1-inch prop, in Hz (`calc_values`).
const GYRO_CUTOFF_AT_ONE_INCH_HZ: f32 = 289.22;

/// How fast the gyro fit's cutoff falls with prop size: the power of the inches it divides by.
const GYRO_CUTOFF_FALLOFF: f32 = 0.838;

/// The gyro fit's floor, in Hz.
const MIN_GYRO_CUTOFF_HZ: f32 = 20.0;

/// Distance from the roll or pitch axis to each motor of an X quad whose motors are
/// `diagonal_m` apart across the diagonal, in m: the arm (half the diagonal) at 45° to each
/// axis.
///
/// # Examples
///
/// ```
/// use lapwing::tuning::initial::x_moment_arm_m;
///
/// // A 250 mm diagonal: 125 mm arms, 88.4 mm from each axis.
/// assert!((x_moment_arm_m(0.25) - 0.088_388_35).abs() < 1e-7);
/// ```
pub fn x_moment_arm_m(diagonal_m: f32) -> f32 {
    diagonal_m / 2.0 * core::f32::consts::FRAC_1_SQRT_2
}

/// The linear thrust setpoint that runs each motor at `motor_n` of `max_thrust_n`: it undoes
/// the motor's `max_thrust_n · command^thrust_exponent`, the `thrust_factor` the mixer scales
/// the motor by (1 for a pusher), and the stabilizer's `thrust_curve_exponent`.
///
/// # Examples
///
/// ```
/// use lapwing::tuning::initial::thrust_setpoint_for;
///
/// // A quarter of full thrust on a prop (command²) is half the command; through a 0.9 thrust
/// // factor and a square-root thrust curve, the setpoint is (0.5 / 0.9)².
/// let setpoint = thrust_setpoint_for(1.5, 6.0, 0.9, 2.0, 0.5);
/// assert!((setpoint - (0.5f32 / 0.9).powi(2)).abs() < 1e-6);
/// ```
pub fn thrust_setpoint_for(
    motor_n: f32,
    max_thrust_n: f32,
    thrust_factor: f32,
    thrust_exponent: f32,
    thrust_curve_exponent: f32,
) -> f32 {
    let fraction = motor_n / max_thrust_n;
    // A square root exactly when quadratic, so quadratic motors keep their values.
    let motor_command = if thrust_exponent == 2.0 {
        libm::sqrtf(fraction)
    } else {
        libm::powf(fraction, 1.0 / thrust_exponent)
    };
    libm::powf(motor_command / thrust_factor, 1.0 / thrust_curve_exponent)
}

/// Meters in an inch: props are sold by the inch.
pub const METERS_PER_INCH: f32 = 0.0254;
