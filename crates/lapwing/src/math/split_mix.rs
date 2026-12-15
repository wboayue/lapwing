//! Seeded noise for simulated sensors: see [`SplitMix64`].

use core::f32::consts::TAU;

#[cfg(test)]
mod tests;

/// A small, seedable random number generator for simulated noise: one seed gives the same
/// draws, bit for bit, on every run.
///
/// Every seed, zero included, gives a full sequence. Statistical quality is ample for sensor
/// noise; it isn't for cryptography.
///
/// # Examples
///
/// ```
/// use lapwing::SplitMix64;
///
/// let mut rng = SplitMix64::new(7);
/// let noise_m = 0.1 * rng.normal(); // standard deviation 0.1 m
/// assert!(noise_m.is_finite());
/// assert_eq!(0.1 * SplitMix64::new(7).normal(), noise_m);
/// ```
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SplitMix64(u64);

impl SplitMix64 {
    /// A generator starting from `seed`.
    pub fn new(seed: u64) -> Self {
        SplitMix64(seed)
    }

    /// The next draw from the standard normal distribution, by Box–Muller (the cosine half).
    pub fn normal(&mut self) -> f32 {
        let radius = libm::sqrtf(-2.0 * libm::logf(self.uniform()));
        radius * libm::cosf(TAU * self.uniform())
    }

    /// Uniform in (0, 1]: the top 24 bits, so every value is exact in `f32` and never 0.
    fn uniform(&mut self) -> f32 {
        ((self.next_u64() >> 40) + 1) as f32 / (1u32 << 24) as f32
    }

    fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }
}
