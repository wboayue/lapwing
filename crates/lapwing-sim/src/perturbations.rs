//! Departures from the clean plant that hardware brings: see [`Perturbations`].

use lapwing::{ActuatorCommand, Vec3};

use crate::model::{ModelError, check_non_negative, check_positive};

#[cfg(test)]
mod tests;

/// Longest [`Perturbations::actuator_delay_s`], in s.
pub const MAX_ACTUATOR_DELAY_S: f32 = 0.05;

/// Delay, gyro noise, a disturbance moment, motor mismatch, and a slow host on a
/// [`SimCopter`](crate::SimCopter) or [`SimPlane`](crate::SimPlane), each a value to sweep
/// rather than a fit to one plant.
///
/// The default turns every perturbation off, which leaves the clean plant exactly as it was.
///
/// # Examples
///
/// ```
/// use lapwing::Vec3;
/// use lapwing_sim::{GyroNoise, Perturbations, SimCopter, Vibration, airframes};
///
/// let mut motor_thrust_scale = Perturbations::default().motor_thrust_scale;
/// motor_thrust_scale[0] = 0.95;
/// let perturbations = Perturbations {
///     actuator_delay_s: 0.01,
///     gyro: GyroNoise {
///         rms_radps: Vec3::repeat(0.02),
///         vibration: Some(Vibration { amplitude_radps: Vec3::repeat(0.05), frequency_hz: 90.0 }),
///         seed: 7,
///     },
///     disturbance_moment_nm: Vec3::new(0.01, 0.0, 0.0),
///     motor_thrust_scale,
///     time_scale: 1.12,
/// };
/// let airframe = airframes::quad_x();
/// let vehicle = SimCopter::new(airframe.model, &airframe.mixer)
///     .expect("valid airframe")
///     .with_perturbations(perturbations)
///     .expect("valid perturbations");
/// # drop(vehicle);
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Perturbations {
    /// Delay from [`actuate`](lapwing::Actuator::actuate) to the motors and servos, in s,
    /// on top of the one-tick hold in the [timing contract](crate::SimCopter#timing-contract)
    /// (ESC update, gyro filtering, estimator). At most [`MAX_ACTUATOR_DELAY_S`].
    pub actuator_delay_s: f32,
    /// Noise and vibration on the reported body rates.
    pub gyro: GyroNoise,
    /// A constant moment on the FRD body axes (roll, pitch, yaw), in N·m, such as a CG offset.
    pub disturbance_moment_nm: Vec3,
    /// Each motor slot's thrust as a fraction of the model's (mismatched motors or props).
    /// Positive; yaw drag torque scales with it, since it goes with thrust.
    pub motor_thrust_scale: [f32; ActuatorCommand::SLOTS],
    /// Simulated seconds per second of each [`state`](lapwing::StateSource::state)
    /// call's `dt`: above 1, the physics runs ahead of the ticks, as on a host that ticks
    /// slower than the loop's rate while every tick passes the nominal `dt` (RealFlight at
    /// about 223 Hz under a 250 Hz loop: 1.12). Positive.
    pub time_scale: f32,
}

impl Default for Perturbations {
    /// Every perturbation off.
    fn default() -> Self {
        Perturbations {
            actuator_delay_s: 0.0,
            gyro: GyroNoise::default(),
            disturbance_moment_nm: Vec3::zeros(),
            motor_thrust_scale: [1.0; ActuatorCommand::SLOTS],
            time_scale: 1.0,
        }
    }
}

/// Error on the reported [`angular_velocity_radps`](lapwing::VehicleState::angular_velocity_radps):
/// Gaussian white noise plus an optional [`Vibration`] tone. It never reaches the physics, and
/// attitude stays exact.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct GyroNoise {
    /// RMS (standard deviation) of the white noise per FRD axis, in rad/s.
    pub rms_radps: Vec3,
    /// A sinusoidal vibration added on top.
    pub vibration: Option<Vibration>,
    /// Seed of the noise generator: one seed gives the same noise, bit for bit.
    pub seed: u64,
}

/// A vibration tone on the gyro: `amplitude · sin(2π · frequency · t)`, in simulated time.
///
/// It is sampled at each [`state`](lapwing::StateSource::state) call, so a tone above half
/// the loop rate aliases to a lower frequency, as on an unfiltered gyro read at the loop rate.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Vibration {
    /// Peak per FRD axis, in rad/s.
    pub amplitude_radps: Vec3,
    /// Tone frequency, in Hz.
    pub frequency_hz: f32,
}

impl Perturbations {
    /// Checks every field's range.
    ///
    /// # Errors
    ///
    /// [`ModelError::DelayTooLong`] for a delay over [`MAX_ACTUATOR_DELAY_S`];
    /// [`ModelError::Negative`] for a negative or non-finite delay, noise RMS, or vibration
    /// amplitude; [`ModelError::NotPositive`] for a vibration frequency that isn't positive and
    /// finite; [`ModelError::NotFinite`] for a non-finite disturbance moment;
    /// [`ModelError::ThrustScale`] for a motor scale that isn't positive and finite; and
    /// [`ModelError::NotPositive`] for a time scale that isn't.
    pub fn validate(&self) -> Result<(), ModelError> {
        let vibration = self.gyro.vibration;
        let amplitude_radps = vibration.map_or(Vec3::zeros(), |v| v.amplitude_radps);
        let non_negative = [
            ("actuator_delay_s", self.actuator_delay_s),
            ("gyro.rms_radps.x", self.gyro.rms_radps.x),
            ("gyro.rms_radps.y", self.gyro.rms_radps.y),
            ("gyro.rms_radps.z", self.gyro.rms_radps.z),
            ("gyro.vibration.amplitude_radps.x", amplitude_radps.x),
            ("gyro.vibration.amplitude_radps.y", amplitude_radps.y),
            ("gyro.vibration.amplitude_radps.z", amplitude_radps.z),
        ];
        check_non_negative(&non_negative)?;
        if self.actuator_delay_s > MAX_ACTUATOR_DELAY_S {
            return Err(ModelError::DelayTooLong("actuator_delay_s"));
        }
        if let Some(vibration) = vibration {
            check_positive(&[("gyro.vibration.frequency_hz", vibration.frequency_hz)])?;
        }
        check_positive(&[("time_scale", self.time_scale)])?;
        if !self.disturbance_moment_nm.iter().all(|m| m.is_finite()) {
            return Err(ModelError::NotFinite("disturbance_moment_nm"));
        }
        if let Some(slot) = self
            .motor_thrust_scale
            .iter()
            .position(|scale| !(scale.is_finite() && *scale > 0.0))
        {
            // `slot` is below `ActuatorCommand::SLOTS` (8).
            return Err(ModelError::ThrustScale(slot as u8));
        }
        Ok(())
    }
}
