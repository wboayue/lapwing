//! An IMU faster than the flight loop, averaged down to one sample per tick.

use lapwing::Vec3;
use lapwing::estimation::ImuSample;

#[cfg(test)]
mod tests;

/// Averages every `ratio` IMU samples into one, the reading a flight-loop tick takes.
///
/// The IMU samples faster than the loop runs, so a tick sees the mean of the samples since
/// the last one: the gyro's mean rate over the tick (what the estimator integrates), and an
/// accelerometer with the vibration between ticks averaged down rather than aliased onto one
/// instant. A box average is the plainest low-pass filter for that.
///
/// ```
/// use lapwing::Vec3;
/// use lapwing::estimation::ImuSample;
/// use lapwing_drivers::ImuAverage;
///
/// // A 1 kHz IMU feeding a 500 Hz loop.
/// let mut average = ImuAverage::new(2);
/// let sample = |rate| ImuSample { gyro_radps: Vec3::new(rate, 0.0, 0.0), ..Default::default() };
/// assert_eq!(average.push(sample(1.0)), None);
/// assert_eq!(average.push(sample(3.0)), Some(sample(2.0)));
/// ```
#[derive(Debug, Clone)]
pub struct ImuAverage {
    ratio: u16,
    count: u16,
    gyro_sum_radps: Vec3,
    specific_force_sum_mps2: Vec3,
}

impl ImuAverage {
    /// Averages every `ratio` samples: the IMU's rate over the loop's.
    ///
    /// # Panics
    ///
    /// If `ratio` is zero.
    pub fn new(ratio: u16) -> Self {
        assert!(ratio > 0, "an IMU average needs at least one sample");
        Self {
            ratio,
            count: 0,
            gyro_sum_radps: Vec3::zeros(),
            specific_force_sum_mps2: Vec3::zeros(),
        }
    }

    /// Adds one IMU sample; every `ratio`th returns the mean of the last `ratio` and starts
    /// the next.
    pub fn push(&mut self, sample: ImuSample) -> Option<ImuSample> {
        self.gyro_sum_radps += sample.gyro_radps;
        self.specific_force_sum_mps2 += sample.specific_force_mps2;
        self.count += 1;
        if self.count < self.ratio {
            return None;
        }
        let samples = f32::from(self.count);
        let mean = ImuSample {
            gyro_radps: self.gyro_sum_radps / samples,
            specific_force_mps2: self.specific_force_sum_mps2 / samples,
        };
        *self = Self::new(self.ratio);
        Some(mean)
    }
}
