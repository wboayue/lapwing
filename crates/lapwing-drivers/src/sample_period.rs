//! The real period of a loop paced by a sensor's clock, measured against the MCU's.

#[cfg(test)]
mod tests;

/// The flight loop's real tick period when a sensor's data-ready paces it.
///
/// The sensor's oscillator isn't the MCU's: the ARK FPV's IIM-42653 runs about 0.6% fast
/// (#130), so a loop that assumes its nominal period integrates every rotation 0.6% large.
/// Fed the interval between ticks as the MCU's clock measures it, this smooths out the jitter
/// (interrupt latency, a few µs) with a moving average over about `smoothing_ticks` ticks and
/// returns the period to use as `dt`. An interval off the nominal by more than `tolerance` (a
/// dropped tick spans two, a stall more; NaN, or a clock wrap) isn't the sensor's period and
/// is skipped.
///
/// ```
/// use lapwing_drivers::SamplePeriod;
///
/// // A 250 Hz loop on an IMU 0.6% fast, its ticks measured at 3.976 ms.
/// let mut period = SamplePeriod::new(0.004, 0.05, 250.0);
/// for _ in 0..5_000 {
///     period.update(0.003_976);
/// }
/// assert!((period.period_s() - 0.003_976).abs() < 1e-7);
/// // A dropped tick's 8 ms is skipped.
/// assert!((period.update(0.008) - 0.003_976).abs() < 1e-7);
/// ```
#[derive(Debug, Clone)]
pub struct SamplePeriod {
    nominal_s: f32,
    tolerance: f32,
    smoothing_ticks: f32,
    period_s: f32,
}

impl SamplePeriod {
    /// Starts at `nominal_s`; takes intervals within `tolerance` (a fraction: 0.05 is ±5%) of
    /// it, each moving the estimate `1 / smoothing_ticks` of the way.
    ///
    /// # Panics
    ///
    /// If `nominal_s` isn't positive and finite, `tolerance` isn't in (0, 1), or
    /// `smoothing_ticks` is under 1 or not finite.
    pub fn new(nominal_s: f32, tolerance: f32, smoothing_ticks: f32) -> Self {
        assert!(
            nominal_s > 0.0 && nominal_s.is_finite(),
            "the nominal period must be positive and finite"
        );
        assert!(
            tolerance > 0.0 && tolerance < 1.0,
            "the tolerance must be in (0, 1)"
        );
        assert!(
            smoothing_ticks >= 1.0 && smoothing_ticks.is_finite(),
            "smoothing must be at least one tick"
        );
        Self {
            nominal_s,
            tolerance,
            smoothing_ticks,
            period_s: nominal_s,
        }
    }

    /// Takes the interval since the last tick, in s, and returns the period estimate.
    pub fn update(&mut self, interval_s: f32) -> f32 {
        let deviation = (interval_s - self.nominal_s).abs() / self.nominal_s;
        // NaN deviates by NaN, which `is_some_and` turns down with the rest.
        let in_band = deviation
            .partial_cmp(&self.tolerance)
            .is_some_and(|order| order.is_le());
        if !in_band {
            return self.period_s;
        }
        self.period_s += (interval_s - self.period_s) / self.smoothing_ticks;
        self.period_s
    }

    /// The period estimate, in s.
    pub fn period_s(&self) -> f32 {
        self.period_s
    }
}
