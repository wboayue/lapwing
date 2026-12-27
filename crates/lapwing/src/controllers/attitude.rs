use core::f32::consts::{FRAC_PI_4, PI};

use crate::Vec2;

use super::derivative::DerivativeState;
use super::{Gains, InvalidConfig, check, check_gains, check_limit, rescale_integral};
use crate::math::{assert_dt, clamp_symmetric, clamp_symmetric_each, saturate_symmetric};

/// Configures the attitude controller for a vehicle.
/// Defines PID gains, maximum angles, and maximum angular rates for roll and pitch control.
/// Yaw is typically handled separately by a dedicated yaw controller.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AttitudeControllerConfig {
    /// PID gains for roll.
    pub roll_gains: Gains,

    /// PID gains for pitch.
    pub pitch_gains: Gains,

    /// Maximum angles in radians for roll (x) and pitch (y) (e.g., π/4 = 45°).
    /// Limits the vehicle's tilt in each axis.
    pub max_angles_rad: Vec2,

    /// Maximum absolute value of the integrated angle error, in rad·s, per axis.
    /// Prevents integral windup by limiting error accumulation.
    pub max_integral: f32,

    /// Maximum angular rates in radians/second for roll (x) and pitch (y).
    /// Limits the output rates sent to the rate controller, except while righting
    /// ([`righting_rate_radps`](Self::righting_rate_radps)).
    pub max_rate_radps: Vec2,

    /// Rate cap, in rad/s on each of roll and pitch, while both the tilt error and the measured
    /// tilt are past [`righting_error_rad`](Self::righting_error_rad): an overturned vehicle turns back
    /// upright at up to this, not `max_rate_radps`, so it spends less time with its thrust
    /// pointing away from the sky. Below an axis's `max_rate_radps` that axis keeps its own;
    /// `0` turns righting off. Higher: rights faster, asks more of the motors' spread. As
    /// PX4's attitude loop caps its rates (`MC_ROLLRATE_MAX`, `MC_PITCHRATE_MAX`,
    /// `AttitudeControl::update`). Must be non-negative and finite. Defaults to
    /// [`DEFAULT_RIGHTING_RATE_RADPS`].
    pub righting_rate_radps: f32,

    /// Angle, in radians, past which the rate cap is
    /// [`righting_rate_radps`](Self::righting_rate_radps), once both the tilt error (the angle
    /// between the body's thrust axis and the setpoint's, so heading doesn't count) and the
    /// measured tilt from level (in the frame the stabilizer flies, a tailsitter's hover view)
    /// are past it. The error alone would trip on a full stick reversal (a 90° error between
    /// two 45° tilts). The tilt alone would trip while the vehicle tracks a setpoint far from
    /// level, which [`rate_limits_radps`](Self::rate_limits_radps) keeps at the everyday cap.
    /// Lower: more of a large correction flies at the righting rate. Must be finite and at
    /// least the tilt [`max_angles_rad`](Self::max_angles_rad) combine to (full roll and pitch
    /// together: 60° for 45° caps), so a full diagonal stick reversal can't trip it; raise it
    /// before raising the caps when writing them one at a time. At `π`
    /// the stabilizer's quaternion error and tilt never trip it; the Euler angles
    /// [`AttitudeController::control`] takes can. Defaults to [`DEFAULT_RIGHTING_ERROR_RAD`].
    pub righting_error_rad: f32,
}

/// Default [`AttitudeControllerConfig::righting_rate_radps`]: 220°/s, PX4's `MC_ROLLRATE_MAX`
/// and `MC_PITCHRATE_MAX` defaults. A hold taking over `lapwing-sim`'s `quad_x` upside down
/// comes level in 1.2–2.6 s at it, against 2.1–3.1 s at the 115°/s everyday cap. The
/// QuadCopterX, which its own fall turns upright, gains little: over streams up to 1 s its
/// worst cases read the same within 0.12 m and 0.01 s (#892).
pub const DEFAULT_RIGHTING_RATE_RADPS: f32 = 220.0_f32.to_radians();

/// How far, as a cosine, the righting angle may sit short of the tilt the angle caps combine
/// to: f32 rounding of the cosines, so a threshold computed from the caps (or the default 60°
/// for the default 45° caps) passes whatever ulp `libm` lands on. About 0.0007° at 60°, far
/// under any setting's resolution.
const RIGHTING_COSINE_TOLERANCE: f32 = 1e-5;

/// Default [`AttitudeControllerConfig::righting_error_rad`]: 60°, the tilt the default 45° roll
/// and pitch caps combine to, so a full diagonal stick reaches it but doesn't pass it (#892).
pub const DEFAULT_RIGHTING_ERROR_RAD: f32 = 60.0_f32.to_radians();

/// Default roll and pitch angle D, in (rad/s) per (rad/s) of angle error change. The D term
/// acts on the tick-to-tick change of the attitude estimate, so it passes gyro noise straight
/// to the rate setpoint, past the gyro's low-pass. Higher: damps an angle step more, and the
/// autotune's angle stages settle less often through gyro noise. On `lapwing-sim` with the
/// board's wiring at 0.02 rad/s of gyro noise, the autotune completes 23 and 25 of 30 seeds at
/// 1.0 and all 30 at 0.5 and below; QuadCopterX and the Titan Cobra fly 0.1 in RealFlight
/// (#1004). PX4's and ArduPilot's angle loops carry no D (`MC_ROLL_P`, `ATC_ANG_RLL_P`).
pub const DEFAULT_ANGLE_D: f32 = 0.1;

impl Default for AttitudeControllerConfig {
    /// Untuned starting values (45° tilt, 2 rad/s rate cap, angle D [`DEFAULT_ANGLE_D`]);
    /// airframes override them with flight-checked sets. Righting at 220°/s past a 60° tilt
    /// error.
    fn default() -> Self {
        let gains = Gains {
            p: 3.0,
            i: 0.001,
            d: DEFAULT_ANGLE_D,
        };
        Self {
            roll_gains: gains,
            pitch_gains: gains,
            max_angles_rad: Vec2::new(FRAC_PI_4, FRAC_PI_4), // 45° for roll and pitch
            max_integral: 100.0,
            max_rate_radps: Vec2::new(2.0, 2.0), // 2 rad/s (~114°/s) for roll and pitch
            righting_rate_radps: DEFAULT_RIGHTING_RATE_RADPS,
            righting_error_rad: DEFAULT_RIGHTING_ERROR_RAD,
        }
    }
}

impl AttitudeControllerConfig {
    /// Checks the config: each axis's gains, `max_angles_rad`, `max_rate_radps`, `max_integral`,
    /// `righting_rate_radps`, and `righting_error_rad` must be non-negative and finite, and
    /// `righting_error_rad` at least the tilt `max_angles_rad` combine to.
    ///
    /// # Examples
    ///
    /// ```
    /// use lapwing::controllers::AttitudeControllerConfig;
    /// use lapwing::Vec2;
    ///
    /// assert!(AttitudeControllerConfig::default().validate().is_ok());
    /// let bad = AttitudeControllerConfig {
    ///     max_angles_rad: Vec2::new(-1.0, 0.5),
    ///     ..Default::default()
    /// };
    /// assert!(bad.validate().is_err());
    /// ```
    pub fn validate(&self) -> Result<(), InvalidConfig> {
        check_gains(
            ["roll_gains.p", "roll_gains.i", "roll_gains.d"],
            self.roll_gains,
        )?;
        check_gains(
            ["pitch_gains.p", "pitch_gains.i", "pitch_gains.d"],
            self.pitch_gains,
        )?;
        check_limit("max_angles_rad.x", self.max_angles_rad.x)?;
        check_limit("max_angles_rad.y", self.max_angles_rad.y)?;
        check_limit("max_rate_radps.x", self.max_rate_radps.x)?;
        check_limit("max_rate_radps.y", self.max_rate_radps.y)?;
        check_limit("max_integral", self.max_integral)?;
        check_limit("righting_rate_radps", self.righting_rate_radps)?;
        check_limit("righting_error_rad", self.righting_error_rad)?;
        // Compared as cosines, which fall as the tilt grows; past `π` counts as `π`, as the
        // caps do.
        let righting_cosine = libm::cosf(self.righting_error_rad.min(PI));
        check(
            "righting_error_rad",
            righting_cosine <= self.steepest_tilt_cosine() + RIGHTING_COSINE_TOLERANCE,
            "at least the tilt max_angles_rad combine to (lower the caps, or raise \
             righting_error_rad before them)",
        )
    }

    /// The cosine of the steepest tilt the angle caps allow, full roll and pitch together:
    /// `cos(roll cap) · cos(pitch cap)`. Past 90° on an axis, that axis's cosine alone is
    /// steeper (the other axis level); a cap past `π` counts as `π`, upside down.
    fn steepest_tilt_cosine(&self) -> f32 {
        let roll = libm::cosf(self.max_angles_rad.x.min(PI));
        let pitch = libm::cosf(self.max_angles_rad.y.min(PI));
        if roll < 0.0 || pitch < 0.0 {
            roll.min(pitch)
        } else {
            roll * pitch
        }
    }

    /// The rate cap, in rad/s per axis (roll, pitch), for the tilt `error` in radians and the
    /// measured `tilt_cosine` (`cos(roll) · cos(pitch)`, 1 level, −1 upside down):
    /// `max_rate_radps`, or while both the error's magnitude and the tilt are past
    /// `righting_error_rad`, each axis raised to `righting_rate_radps`. A non-finite error or
    /// a NaN cosine gets `max_rate_radps`.
    ///
    /// # Examples
    ///
    /// ```
    /// use lapwing::controllers::AttitudeControllerConfig;
    /// use lapwing::Vec2;
    ///
    /// let config = AttitudeControllerConfig::default();
    /// let upside_down = -1.0;
    /// let small_error = Vec2::new(0.5, 0.0);
    /// assert_eq!(config.rate_limits_radps(small_error, upside_down), config.max_rate_radps);
    /// // A full stick reversal: a large error, but a 45° tilt.
    /// let reversal = config.rate_limits_radps(Vec2::new(1.57, 0.0), 0.707);
    /// assert_eq!(reversal, config.max_rate_radps);
    /// let righting = config.rate_limits_radps(Vec2::new(3.0, 0.0), upside_down);
    /// assert_eq!(righting, Vec2::repeat(config.righting_rate_radps));
    /// ```
    pub fn rate_limits_radps(&self, error: Vec2, tilt_cosine: f32) -> Vec2 {
        let threshold_rad = self.righting_error_rad;
        // `>` and `<` are false for NaN; the cosine is taken only for a large error.
        let righting = error.norm_squared() > threshold_rad * threshold_rad
            && tilt_cosine < libm::cosf(threshold_rad);
        if righting {
            self.max_rate_radps
                .map(|max| max.max(self.righting_rate_radps))
        } else {
            self.max_rate_radps
        }
    }

    /// Gains per axis: roll, pitch.
    fn axis_gains(&self) -> [Gains; 2] {
        [self.roll_gains, self.pitch_gains]
    }
}

/// Roll/pitch angle PID loop: turns roll/pitch setpoints in radians into body-rate setpoints for the
/// [`BodyRateController`](super::BodyRateController).
///
/// It holds only state (integral and derivative history); gains and limits come from the
/// [`AttitudeControllerConfig`] passed to each [`control`](Self::control) call, so they can
/// change between ticks without resetting the state.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct AttitudeController {
    integrated_error: Vec2, // Accumulated error (roll, pitch)
    /// Previous error per axis for the derivative term; empty on the first tick and after a
    /// gap.
    derivative: [DerivativeState<f32>; 2],
}

impl AttitudeController {
    /// Computes desired angular rates to achieve target roll and pitch angles.
    ///
    /// Uses a PID controller to convert angle errors into angular rates (rad/s)
    /// for the rate control loop. Input angles are clamped to
    /// [-max_angles_rad.x, max_angles_rad.x] for roll and [-max_angles_rad.y, max_angles_rad.y] for pitch.
    /// Output rates are clamped to [-max_rate_radps.x, max_rate_radps.x] for roll and
    /// [-max_rate_radps.y, max_rate_radps.y] for pitch, raised while righting
    /// ([`rate_limits_radps`](AttitudeControllerConfig::rate_limits_radps)).
    ///
    /// # Arguments
    /// * `config` - Gains and limits; assumed valid ([`AttitudeControllerConfig::validate`]).
    ///   An invalid limit does not panic: a negative or NaN limit acts as 0 (a rate limit, as
    ///   the righting rate while righting).
    /// * `dt` - Time step since the last update in seconds (must be positive and finite).
    /// * `desired_angles_rad` - Target roll/pitch in radians. Values beyond `max_angles_rad`
    ///   saturate to it, and NaN is treated as 0 (level).
    /// * `estimated_angles_rad` - Current roll/pitch angles in radians
    ///
    /// # Returns
    /// Desired angular rates (roll rate, pitch rate) in radians/second,
    /// clamped to configured max_rate_radps limits
    ///
    /// # Panics
    ///
    /// If `dt` is not positive and finite.
    ///
    /// # Examples
    ///
    /// ```
    /// use lapwing::controllers::{AttitudeController, AttitudeControllerConfig};
    /// use lapwing::Vec2;
    ///
    /// let config = AttitudeControllerConfig::default();
    /// let mut controller = AttitudeController::default();
    /// let dt = 0.004;
    /// let desired_angles_rad = Vec2::new(0.4, -0.15); // roll right, pitch down
    /// let estimated_angles_rad = Vec2::new(0.1, 0.0); // current roll/pitch in radians
    ///
    /// let angular_rates = controller.control(&config, dt, desired_angles_rad, estimated_angles_rad);
    /// assert!(angular_rates.x > 0.0 && angular_rates.y < 0.0);
    /// ```
    pub fn control(
        &mut self,
        config: &AttitudeControllerConfig,
        dt: f32,
        desired_angles_rad: Vec2,
        estimated_angles_rad: Vec2,
    ) -> Vec2 {
        let error = Self::angle_error(config, desired_angles_rad, estimated_angles_rad);
        let tilt_cosine = libm::cosf(estimated_angles_rad.x) * libm::cosf(estimated_angles_rad.y);
        let max_rates_radps = config.rate_limits_radps(error, tilt_cosine);
        self.control_error(config, dt, error, [false; 2], max_rates_radps)
    }

    /// The PID of [`control`](Self::control) on an angle error already taken (roll, pitch, in
    /// radians): for a caller that measures the error itself, e.g. from quaternions. Output
    /// rates are clamped to `max_rates_radps` (the caller's
    /// [`rate_limits_radps`](AttitudeControllerConfig::rate_limits_radps)); a non-finite error
    /// gives zero rates. An axis set in `hold_integral` keeps its integral this tick instead of
    /// adding its error.
    ///
    /// # Panics
    ///
    /// If `dt` is not positive and finite.
    pub(crate) fn control_error(
        &mut self,
        config: &AttitudeControllerConfig,
        dt: f32,
        error: Vec2,
        hold_integral: [bool; 2],
        max_rates_radps: Vec2,
    ) -> Vec2 {
        assert_dt(dt);

        // A non-finite error (NaN/∞ estimate) yields no rate command and never enters the
        // integral or derivative history (see `crate::math` for the policy).
        if !(error.x.is_finite() && error.y.is_finite()) {
            self.derivative.iter_mut().for_each(DerivativeState::forget);
            return Vec2::zeros();
        }

        // Derivative term: rate of change of error (skipped on the first tick after a gap)
        let error_derivative = Vec2::from_fn(|axis, _| self.derivative[axis].step(error[axis], dt));

        // Integral term with anti-windup
        let integrated_error =
            clamp_symmetric_each(self.integrated_error + dt * error, config.max_integral);
        self.integrated_error = Vec2::from_fn(|axis, _| {
            if hold_integral[axis] {
                self.integrated_error[axis]
            } else {
                integrated_error[axis]
            }
        });

        // PID calculation per axis: Kp×error + Ki×∫error + Kd×d(error)/dt
        let gains = config.axis_gains();
        let rates = Vec2::from_fn(|axis, _| {
            let Gains { p, i, d } = gains[axis];
            p * error[axis] + i * self.integrated_error[axis] + d * error_derivative[axis]
        });

        Vec2::new(
            clamp_symmetric(rates.x, max_rates_radps.x),
            clamp_symmetric(rates.y, max_rates_radps.y),
        )
    }

    /// The angle error (setpoint − estimate) the loop acts on, per axis. Outer loops and pilots
    /// can ask for more than full tilt, or NaN: the setpoint saturates to `max_angles_rad`
    /// (NaN is level) rather than panic the flight loop.
    pub(crate) fn angle_error(
        config: &AttitudeControllerConfig,
        desired_angles_rad: Vec2,
        estimated_angles_rad: Vec2,
    ) -> Vec2 {
        Self::saturate_setpoint(config.max_angles_rad, desired_angles_rad) - estimated_angles_rad
    }

    /// `desired_angles_rad` saturated to `max_angles_rad` (roll, pitch), NaN as level.
    pub(crate) fn saturate_setpoint(max_angles_rad: Vec2, desired_angles_rad: Vec2) -> Vec2 {
        Vec2::new(
            saturate_symmetric(desired_angles_rad.x, max_angles_rad.x),
            saturate_symmetric(desired_angles_rad.y, max_angles_rad.y),
        )
    }

    /// Restarts `axis` with no derivative history, keeping its integral. The other axis is
    /// untouched.
    pub(crate) fn hand_back(&mut self, axis: usize) {
        self.derivative[axis] = DerivativeState::default();
    }

    /// The integrated angle error per axis (roll, pitch), in rad·s.
    #[cfg(test)]
    pub(crate) fn integral(&self) -> Vec2 {
        self.integrated_error
    }

    /// Zeroes the integral, keeping the derivative history, and returns what it was.
    pub(crate) fn take_integral(&mut self) -> Vec2 {
        core::mem::take(&mut self.integrated_error)
    }

    /// Puts back an integral [`take_integral`](Self::take_integral) returned.
    pub(crate) fn restore_integral(&mut self, integrated_error: Vec2) {
        self.integrated_error = integrated_error;
    }

    /// Rescales the integral for a change of integral gain from `old` to `new`, so the next
    /// tick's I term picks up where the last left off (`rescale_integral`).
    pub(crate) fn rescale_integral(
        &mut self,
        old: &AttitudeControllerConfig,
        new: &AttitudeControllerConfig,
    ) {
        let (old, new) = (old.axis_gains(), new.axis_gains());
        self.integrated_error = Vec2::from_fn(|axis, _| {
            rescale_integral(self.integrated_error[axis], old[axis].i, new[axis].i)
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn gains(p: f32, i: f32, d: f32) -> AttitudeControllerConfig {
        AttitudeControllerConfig {
            roll_gains: Gains { p, i, d },
            pitch_gains: Gains { p, i, d },
            ..AttitudeControllerConfig::default()
        }
    }

    #[test]
    fn default_is_zeroed_state() {
        let controller = AttitudeController::default();

        assert_eq!(controller.integrated_error, Vec2::zeros());
        assert_eq!(controller.derivative, [DerivativeState::default(); 2]);
    }

    /// A fresh controller has no previous error, so D alone gives nothing on the first tick.
    #[test]
    fn first_tick_has_no_derivative_kick() {
        let mut controller = AttitudeController::default();
        let rates = controller.control(
            &gains(0.0, 0.0, 0.5),
            0.1,
            Vec2::new(0.3, -0.2),
            Vec2::zeros(),
        );
        assert_eq!(rates, Vec2::zeros());
    }

    #[test]
    fn validate_rejects_negative_or_non_finite_limits() {
        let default = AttitudeControllerConfig::default();
        let (angles, rates) = (default.max_angles_rad, default.max_rate_radps);
        // (max_angles_rad, max_rate_radps, max_integral, offending field)
        let cases = [
            (Vec2::new(-1.0, angles.y), rates, 1.0, "max_angles_rad.x"),
            (Vec2::new(angles.x, -1.0), rates, 1.0, "max_angles_rad.y"),
            (angles, Vec2::new(-1.0, rates.y), 1.0, "max_rate_radps.x"),
            (angles, Vec2::new(rates.x, -1.0), 1.0, "max_rate_radps.y"),
            (angles, rates, -1.0, "max_integral"),
        ];
        assert!(default.validate().is_ok());
        for (max_angles_rad, max_rate_radps, max_integral, field) in cases {
            let config = AttitudeControllerConfig {
                max_angles_rad,
                max_rate_radps,
                max_integral,
                ..default
            };
            assert_eq!(config.validate().map_err(|e| e.field), Err(field));
        }
    }

    /// The righting rate takes zero (righting off); the rate and error reject negative or
    /// non-finite values.
    #[test]
    fn validate_checks_the_righting_rate_and_error() {
        let default = AttitudeControllerConfig::default();
        let rate = |righting_rate_radps| AttitudeControllerConfig {
            righting_rate_radps,
            ..default
        };
        let error = |righting_error_rad| AttitudeControllerConfig {
            righting_error_rad,
            ..default
        };
        // (config, offending field, if any)
        let cases = [
            (rate(0.0), None),
            (error(4.0), None),
            (rate(-0.1), Some("righting_rate_radps")),
            (rate(f32::NAN), Some("righting_rate_radps")),
            (rate(f32::INFINITY), Some("righting_rate_radps")),
            (error(-0.1), Some("righting_error_rad")),
            (error(f32::NAN), Some("righting_error_rad")),
            (error(f32::INFINITY), Some("righting_error_rad")),
        ];
        for (config, field) in cases {
            let got = config.validate().map_err(|e| e.field);
            match field {
                Some(field) => assert_eq!(got, Err(field)),
                None => assert_eq!(got, Ok(()), "{config:?}"),
            }
        }
    }

    /// The righting angle must be at least the tilt the angle caps combine to: 60° for 45°
    /// caps, 45° for a 45° roll cap and no pitch, 0 with no caps. Past 90° the steeper axis
    /// alone sets it, and a cap or a righting angle past `π` counts as `π`. The combined tilt
    /// computed in f32 passes for any caps.
    #[test]
    fn validate_holds_the_righting_angle_at_the_caps_combined_tilt() {
        let config =
            |roll_cap_deg: f32, pitch_cap_deg: f32, righting_deg: f32| AttitudeControllerConfig {
                max_angles_rad: Vec2::new(roll_cap_deg.to_radians(), pitch_cap_deg.to_radians()),
                righting_error_rad: righting_deg.to_radians(),
                ..AttitudeControllerConfig::default()
            };
        // (roll cap °, pitch cap °, righting angle °, accepted)
        let cases = [
            (45.0, 45.0, 60.0, true), // the defaults: equal cosines, within the tolerance
            (45.0, 45.0, 60.5, true),
            (45.0, 45.0, 59.0, false),
            (30.0, 30.0, 41.5, true), // combined 41.4°
            (30.0, 30.0, 41.0, false),
            (45.0, 0.0, 45.5, true),
            (45.0, 0.0, 44.0, false),
            (0.0, 50.0, 50.5, true),
            (0.0, 50.0, 49.0, false),
            (0.0, 0.0, 0.5, true),
            (60.0, 60.0, 76.0, true), // combined 75.5°
            (60.0, 60.0, 75.0, false),
            (100.0, 60.0, 100.5, true), // roll alone: 100°
            (100.0, 60.0, 97.0, false), // past the product's 95°
            (60.0, 100.0, 97.0, false),
            (120.0, 100.0, 120.5, true), // the steeper of two past 90°
            (120.0, 100.0, 110.0, false),
            (250.0, 0.0, 180.0, true), // past π counts as π
            (250.0, 0.0, 170.0, false),
            (60.0, 60.0, 360.0, true), // a righting angle past π counts as π
            (60.0, 60.0, 229.0, true),
        ];
        for (roll_cap_deg, pitch_cap_deg, righting_deg, accepted) in cases {
            let got = config(roll_cap_deg, pitch_cap_deg, righting_deg).validate();
            let row = format!("{roll_cap_deg}° {pitch_cap_deg}° {righting_deg}°: {got:?}");
            match accepted {
                true => assert!(got.is_ok(), "{row}"),
                false => assert_eq!(got.map_err(|e| e.field), Err("righting_error_rad"), "{row}"),
            }
        }
        // The combined tilt computed in f32 from any whole-degree caps passes.
        for cap_deg in 1..=89 {
            let cap_rad = (cap_deg as f32).to_radians();
            let combined_tilt_rad = (cap_rad.cos() * cap_rad.cos()).acos();
            let config = AttitudeControllerConfig {
                max_angles_rad: Vec2::repeat(cap_rad),
                righting_error_rad: combined_tilt_rad,
                ..AttitudeControllerConfig::default()
            };
            assert!(config.validate().is_ok(), "{cap_deg}°");
        }
    }

    /// The rate cap is `max_rate_radps` unless both the error and the measured tilt are past
    /// the righting angle (1 rad here, cosine 0.54), when each axis rises to the righting rate:
    /// an axis already faster keeps its own, a righting rate of 0 changes nothing, and a
    /// non-finite error or a NaN cosine gets `max_rate_radps`.
    #[test]
    fn rate_limits_rise_to_the_righting_rate_past_the_righting_angle() {
        let max = Vec2::new(2.0, 5.0);
        let config = |righting_rate_radps| AttitudeControllerConfig {
            max_rate_radps: max,
            righting_rate_radps,
            righting_error_rad: 1.0,
            ..AttitudeControllerConfig::default()
        };
        let righting = Vec2::new(3.84, 5.0);
        let at_angle = libm::cosf(1.0);
        let up = -1.0; // upside down
        // (righting rate, error, tilt cosine, expected cap)
        let cases = [
            (3.84, Vec2::zeros(), up, max),
            (3.84, Vec2::new(0.9, 0.0), up, max),
            (3.84, Vec2::new(0.0, -0.9), up, max),
            (3.84, Vec2::new(1.0, 0.0), up, max), // at it: not past
            (3.84, Vec2::new(0.0, -1.0), up, max),
            (3.84, Vec2::new(0.7, 0.7), up, max), // 0.99 together
            (3.84, Vec2::new(0.75, 0.75), up, righting), // 1.06 together
            (3.84, Vec2::new(1.1, 0.0), up, righting),
            (3.84, Vec2::new(0.0, -3.0), up, righting),
            (3.84, Vec2::new(3.0, 0.0), 0.0, righting), // on its side
            (3.84, Vec2::new(3.0, 0.0), 0.5, righting), // 60° of tilt
            (3.84, Vec2::new(3.0, 0.0), at_angle, max), // at it: not past
            (3.84, Vec2::new(1.6, 0.0), 0.71, max),     // a stick reversal: 45° of tilt
            (3.84, Vec2::new(3.0, 0.0), 1.0, max),      // level
            (3.84, Vec2::new(3.0, 0.0), f32::NAN, max),
            (1.0, Vec2::new(3.0, 0.0), up, max), // under both axes' own
            (0.0, Vec2::new(3.0, 0.0), up, max), // off
            (3.84, Vec2::new(f32::NAN, 3.0), up, max),
            (3.84, Vec2::new(f32::INFINITY, 0.0), up, righting),
            (3.84, Vec2::new(0.0, f32::NEG_INFINITY), up, righting),
        ];
        for (righting_rate_radps, error, tilt_cosine, expected) in cases {
            let limits = config(righting_rate_radps).rate_limits_radps(error, tilt_cosine);
            assert_eq!(
                limits, expected,
                "{righting_rate_radps}, {error:?}, {tilt_cosine}"
            );
        }
        // At the default 60° (1.047 rad), just short of it and just past it.
        let default = AttitudeControllerConfig::default();
        let righting = Vec2::repeat(default.righting_rate_radps);
        for (error_rad, expected) in [(1.03, default.max_rate_radps), (1.07, righting)] {
            let limits = default.rate_limits_radps(Vec2::new(error_rad, 0.0), up);
            assert_eq!(limits, expected, "{error_rad}");
        }
    }

    /// `control_error` clamps to the cap it is given; a non-finite error, at any size, gives no
    /// rates.
    #[test]
    fn control_error_clamps_to_the_cap_given() {
        let config = gains(100.0, 0.0, 0.0);
        // (error in rad, cap in rad/s, expected rates in rad/s)
        let cases = [
            (
                Vec2::new(0.5, -0.5),
                Vec2::new(2.0, 3.0),
                Vec2::new(2.0, -3.0),
            ),
            (
                Vec2::new(-2.0, 0.0),
                Vec2::new(4.0, 4.0),
                Vec2::new(-4.0, 0.0),
            ),
            (
                Vec2::new(0.01, 0.0),
                Vec2::new(4.0, 4.0),
                Vec2::new(1.0, 0.0),
            ),
            (Vec2::new(f32::NAN, 3.0), Vec2::new(4.0, 4.0), Vec2::zeros()),
            (
                Vec2::new(f32::INFINITY, 0.0),
                Vec2::new(4.0, 4.0),
                Vec2::zeros(),
            ),
            (
                Vec2::new(0.0, f32::NEG_INFINITY),
                Vec2::new(4.0, 4.0),
                Vec2::zeros(),
            ),
        ];
        for (error, cap, expected) in cases {
            let rates =
                AttitudeController::default().control_error(&config, 0.1, error, [false; 2], cap);
            approx::assert_relative_eq!(rates.x, expected.x, epsilon = 1e-5);
            approx::assert_relative_eq!(rates.y, expected.y, epsilon = 1e-5);
        }
    }

    /// `control` reads the tilt from the estimated angles: upside down, a large error turns at
    /// the righting rate; a full stick reversal between two 45° rolls, at `max_rate_radps`.
    #[test]
    fn control_rights_only_past_the_righting_tilt() {
        let config = AttitudeControllerConfig {
            max_rate_radps: Vec2::new(2.0, 2.0),
            righting_rate_radps: 4.0,
            ..gains(100.0, 0.0, 0.0)
        };
        // (desired roll/pitch, estimated roll/pitch, expected rates in rad/s)
        let cases = [
            (Vec2::zeros(), Vec2::new(2.5, 0.0), Vec2::new(-4.0, 0.0)),
            (Vec2::zeros(), Vec2::new(0.0, -2.5), Vec2::new(0.0, 4.0)),
            // 82° of tilt, from a roll and a pitch together.
            (Vec2::zeros(), Vec2::new(1.2, 1.2), Vec2::new(-4.0, -4.0)),
            (
                Vec2::new(1.0, 0.0),
                Vec2::new(-FRAC_PI_4, 0.0),
                Vec2::new(2.0, 0.0),
            ),
            (Vec2::zeros(), Vec2::new(f32::NAN, 0.0), Vec2::zeros()),
        ];
        for (desired, estimated, expected) in cases {
            let rates = AttitudeController::default().control(&config, 0.1, desired, estimated);
            assert_eq!(rates, expected, "{desired:?}, {estimated:?}");
        }
    }

    /// An invalid limit fails `validate` but `control` stays panic-free: the limit acts as 0.
    #[test]
    fn invalid_limits_give_neutral_output_without_panicking() {
        for bad in [-1.0, f32::NAN] {
            let config = AttitudeControllerConfig {
                max_angles_rad: Vec2::new(bad, bad),
                max_rate_radps: Vec2::new(bad, bad),
                max_integral: bad,
                ..AttitudeControllerConfig::default()
            };
            let mut controller = AttitudeController::default();
            let rates = controller.control(&config, 0.1, Vec2::new(1.0, -1.0), Vec2::new(0.2, 0.0));

            assert_eq!(rates, Vec2::zeros(), "limit {bad}");
            assert_eq!(controller.integrated_error, Vec2::zeros(), "limit {bad}");
        }
    }

    #[test]
    fn test_control_zero_error() {
        let mut controller = AttitudeController::default();

        let rates = controller.control(
            &AttitudeControllerConfig::default(),
            0.1,
            Vec2::zeros(),
            Vec2::zeros(),
        );

        assert_eq!(rates, Vec2::zeros()); // No error, no rate output
        assert_eq!(controller.integrated_error, Vec2::zeros()); // No integral buildup
    }

    #[test]
    fn test_control_proportional_response() {
        let config = gains(2.0, 0.0, 0.0);
        let mut controller = AttitudeController::default();
        let dt = 0.1;
        let desired_angles = Vec2::new(1.0, -1.0); // Beyond 45°: saturates to the max

        let rates = controller.control(&config, dt, desired_angles, Vec2::zeros());

        let expected_error = Vec2::new(FRAC_PI_4, -FRAC_PI_4); // 45° in radians
        let expected_rates = Vec2::new(
            config.roll_gains.p * expected_error.x,
            config.pitch_gains.p * expected_error.y,
        );
        assert!((rates.x - expected_rates.x).abs() < 1e-6);
        assert!((rates.y - expected_rates.y).abs() < 1e-6);
        assert_eq!(controller.integrated_error, dt * expected_error);
    }

    #[test]
    fn test_control_rate_clamping() {
        let config = AttitudeControllerConfig {
            max_rate_radps: Vec2::new(2.0, 2.0),
            // 64° of error together: off, so the everyday cap holds.
            righting_rate_radps: 0.0,
            ..gains(100.0, 0.0, 0.0) // High P gain to exceed max_rate_radps
        };

        let rates =
            AttitudeController::default().control(&config, 0.1, Vec2::new(1.0, 1.0), Vec2::zeros());

        assert_eq!(rates, Vec2::new(2.0, 2.0)); // Clamped to max_rate_radps
    }

    /// A retune rescales each axis's integral by its own gain change: doubling roll's `i`
    /// halves roll's integral and leaves pitch's alone.
    #[test]
    fn retune_rescales_each_axis_integral_by_its_own_gain() {
        let old = gains(0.0, 1.0, 0.0);
        let mut controller = AttitudeController::default();
        controller.control(&old, 0.1, Vec2::new(0.5, 0.5), Vec2::zeros());
        let integral = controller.integrated_error;

        let new = AttitudeControllerConfig {
            roll_gains: Gains {
                i: 2.0,
                ..old.roll_gains
            },
            ..old
        };
        controller.rescale_integral(&old, &new);

        approx::assert_relative_eq!(controller.integrated_error.x, integral.x / 2.0);
        assert_eq!(controller.integrated_error.y, integral.y);
    }

    /// Handing back one axis clears its derivative history and keeps its integral; the other
    /// axis keeps both.
    #[test]
    fn hand_back_restarts_one_axis_only() {
        let config = gains(1.0, 2.0, 0.5);
        let mut controller = AttitudeController::default();
        controller.control(&config, 0.1, Vec2::new(0.5, 0.5), Vec2::zeros());
        let roll_integral = controller.integrated_error.x;
        let pitch_integral = controller.integrated_error.y;
        let pitch_derivative = controller.derivative[1];

        controller.hand_back(0);

        assert_eq!(controller.integrated_error.x, roll_integral);
        assert_eq!(controller.derivative[0], DerivativeState::default());
        assert_eq!(controller.integrated_error.y, pitch_integral);
        assert_eq!(controller.derivative[1], pitch_derivative);
    }

    /// Roll uses `roll_gains` and pitch `pitch_gains`, for each PID term.
    #[test]
    fn each_axis_uses_its_own_gains() {
        let pid = |p, i, d| Gains { p, i, d };
        // (roll gains, pitch gains, expected first-tick rates for a 0.5 rad error on both axes
        // over dt 0.1: P·e + I·e·dt, no derivative yet)
        let cases = [
            (pid(1.0, 0.0, 0.0), pid(3.0, 0.0, 0.0), Vec2::new(0.5, 1.5)),
            (pid(0.0, 2.0, 0.0), pid(0.0, 4.0, 0.0), Vec2::new(0.1, 0.2)),
        ];
        for (roll_gains, pitch_gains, expected) in cases {
            let config = AttitudeControllerConfig {
                roll_gains,
                pitch_gains,
                max_rate_radps: Vec2::new(10.0, 10.0),
                ..AttitudeControllerConfig::default()
            };
            let rates = AttitudeController::default().control(
                &config,
                0.1,
                Vec2::new(0.5, 0.5),
                Vec2::zeros(),
            );
            approx::assert_relative_eq!(rates, expected, epsilon = 1e-6);
        }

        // Derivative: second tick after the error drops by 0.1 rad on both axes.
        let config = AttitudeControllerConfig {
            roll_gains: pid(0.0, 0.0, 0.1),
            pitch_gains: pid(0.0, 0.0, 0.3),
            max_rate_radps: Vec2::new(10.0, 10.0),
            ..AttitudeControllerConfig::default()
        };
        let mut controller = AttitudeController::default();
        controller.control(&config, 0.1, Vec2::new(0.5, 0.5), Vec2::zeros());
        let rates = controller.control(&config, 0.1, Vec2::new(0.5, 0.5), Vec2::new(0.1, 0.1));
        approx::assert_relative_eq!(rates, Vec2::new(-0.1, -0.3), epsilon = 1e-5);
    }

    #[test]
    fn test_control_integral_buildup() {
        let config = gains(1.0, 1.0, 0.0);
        let mut controller = AttitudeController::default();
        let dt = 0.1;
        let desired_angles = Vec2::new(0.5, 0.5);

        controller.control(&config, dt, desired_angles, Vec2::zeros());
        let rates2 = controller.control(&config, dt, desired_angles, Vec2::zeros());

        let error = desired_angles;
        let expected_integral = dt * 2.0 * error; // Two steps
        assert_eq!(controller.integrated_error, expected_integral);
        let expected_rates = 1.0 * error + 1.0 * expected_integral; // P + I terms
        assert!((rates2.x - expected_rates.x).abs() < 1e-6);
        assert!((rates2.y - expected_rates.y).abs() < 1e-6);
    }

    #[test]
    fn test_control_integral_clamping() {
        let config = AttitudeControllerConfig {
            max_integral: 1.0, // Low limit for testing
            // 64° of error together: off, so the everyday cap holds.
            righting_rate_radps: 0.0,
            ..gains(0.0, 8000.0, 0.0) // High I to hit max_integral
        };
        let mut controller = AttitudeController::default();
        let dt = 2.0; // Large dt to quickly reach max_integral

        let rates = controller.control(&config, dt, Vec2::new(1.0, 1.0), Vec2::zeros());

        assert_eq!(controller.integrated_error, Vec2::new(1.0, 1.0)); // Clamped to max_integral
        assert_eq!(rates, Vec2::new(2.0, 2.0));
    }

    /// A gain change between ticks applies on the next tick and keeps the integral; a shrunk
    /// `max_integral` clamps the existing integral.
    #[test]
    fn config_change_between_ticks_keeps_state() {
        let mut controller = AttitudeController::default();
        controller.control(
            &gains(0.0, 1.0, 0.0),
            1.0,
            Vec2::new(1.0, 0.0),
            Vec2::zeros(),
        );
        let integral = controller.integrated_error;

        let rates = controller.control(&gains(0.0, 2.0, 0.0), 0.1, Vec2::zeros(), Vec2::zeros());
        assert_eq!(controller.integrated_error, integral);
        approx::assert_relative_eq!(rates.x, 2.0 * integral.x);

        let shrunk = AttitudeControllerConfig {
            max_integral: 0.1,
            ..gains(0.0, 1.0, 0.0)
        };
        controller.control(&shrunk, 0.1, Vec2::zeros(), Vec2::zeros());
        assert_eq!(controller.integrated_error.x, 0.1);
    }

    #[test]
    fn test_control_derivative_response() {
        let config = gains(0.0, 0.0, 0.5);
        let mut controller = AttitudeController::default();
        let dt = 0.1;
        let desired_angles = Vec2::new(1.0, 1.0); // saturates to 45°
        let estimated_angles2 = Vec2::new(0.5 * FRAC_PI_4, 0.5 * FRAC_PI_4);

        controller.control(&config, dt, desired_angles, Vec2::zeros());
        let rates2 = controller.control(&config, dt, desired_angles, estimated_angles2);

        let error1 = Vec2::new(FRAC_PI_4, FRAC_PI_4);
        let error2 = error1 - estimated_angles2;
        let derivative = (error2 - error1) / dt;
        let expected_rates = Vec2::new(
            config.roll_gains.d * derivative.x,
            config.pitch_gains.d * derivative.y,
        );
        assert!((rates2.x - expected_rates.x).abs() < 1e-6);
        assert!((rates2.y - expected_rates.y).abs() < 1e-6);
    }

    #[test]
    #[should_panic(expected = "dt must be positive and finite")]
    fn zero_dt_panics() {
        AttitudeController::default().control(
            &AttitudeControllerConfig::default(),
            0.0,
            Vec2::zeros(),
            Vec2::zeros(),
        );
    }

    #[test]
    fn out_of_range_or_nan_desired_angles_saturate_instead_of_panicking() {
        let config = AttitudeControllerConfig::default();
        let max = FRAC_PI_4; // default max_angles_rad
        // (requested angles in rad, equivalent in-range request)
        let cases = [
            (Vec2::new(2.0, 0.0), Vec2::new(max, 0.0)),
            (Vec2::new(0.0, -4.6), Vec2::new(0.0, -max)),
            (Vec2::new(-1.5, 3.0), Vec2::new(-max, max)),
            (Vec2::new(f32::NAN, 0.5), Vec2::new(0.0, 0.5)),
            (
                Vec2::new(f32::INFINITY, f32::NEG_INFINITY),
                Vec2::new(max, -max),
            ),
        ];
        for (requested, equivalent) in cases {
            let rates =
                AttitudeController::default().control(&config, 0.1, requested, Vec2::zeros());
            let expected =
                AttitudeController::default().control(&config, 0.1, equivalent, Vec2::zeros());
            assert!(
                rates.x.is_finite() && rates.y.is_finite(),
                "{requested:?} gave non-finite rates {rates:?}"
            );
            approx::assert_relative_eq!(rates.x, expected.x);
            approx::assert_relative_eq!(rates.y, expected.y);
        }
    }

    #[test]
    fn nan_estimate_does_not_poison_later_ticks() {
        let config = AttitudeControllerConfig::default();
        let mut controller = AttitudeController::default();
        let desired = Vec2::new(0.5, -0.5);

        let during = controller.control(&config, 0.1, desired, Vec2::new(f32::NAN, 0.0));
        assert!(during == Vec2::zeros(), "NaN estimate gave {during:?}");
        assert!(controller.integrated_error == Vec2::zeros());

        // First finite tick after the gap: P + I only (no derivative from the pre-gap error).
        let after_nan = controller.control(&config, 0.1, desired, Vec2::zeros());
        let error = desired;
        let [roll, pitch] = config.axis_gains();
        let expected = Vec2::new(
            roll.p * error.x + roll.i * (0.1 * error.x),
            pitch.p * error.y + pitch.i * (0.1 * error.y),
        );
        approx::assert_relative_eq!(after_nan.x, expected.x.clamp(-2.0, 2.0));
        approx::assert_relative_eq!(after_nan.y, expected.y.clamp(-2.0, 2.0));
    }
}
