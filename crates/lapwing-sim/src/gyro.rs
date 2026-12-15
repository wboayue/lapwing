//! The error a [`GyroNoise`] puts on the reported body rates: see [`Gyro`].

use core::f32::consts::TAU;

use lapwing::{SplitMix64, Vec3};

use crate::perturbations::GyroNoise;

#[cfg(test)]
mod tests;

/// [`GyroNoise`] with its generator's state.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Gyro {
    noise: GyroNoise,
    rng: SplitMix64,
}

impl Gyro {
    pub(crate) fn new(noise: GyroNoise) -> Self {
        Gyro {
            rng: SplitMix64::new(noise.seed),
            noise,
        }
    }

    /// The rate error at `time_s` seconds of simulated time, in rad/s: white noise from the
    /// next three draws plus the vibration tone. `None` when the noise is off, so a clean run
    /// draws nothing.
    pub(crate) fn error_radps(&mut self, time_s: f64) -> Option<Vec3> {
        let rms_radps = self.noise.rms_radps;
        let white_radps = (rms_radps != Vec3::zeros()).then(|| {
            Vec3::new(self.rng.normal(), self.rng.normal(), self.rng.normal())
                .component_mul(&rms_radps)
        });
        let tone_radps = self.noise.vibration.map(|vibration| {
            // The phase in cycles, wrapped in f64 so a long run keeps the tone's precision.
            let cycles = f64::from(vibration.frequency_hz) * time_s;
            let phase = (cycles - libm::floor(cycles)) as f32;
            vibration.amplitude_radps * libm::sinf(TAU * phase)
        });
        match (white_radps, tone_radps) {
            (None, None) => None,
            (white, tone) => Some(white.unwrap_or_default() + tone.unwrap_or_default()),
        }
    }
}
