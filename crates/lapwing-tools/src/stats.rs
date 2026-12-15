//! Summary statistics the metric tools share.
//!
//! # Examples
//!
//! ```
//! use lapwing_tools::stats::rms;
//!
//! assert_eq!(rms([3.0, -3.0].into_iter()), 3.0);
//! assert_eq!(rms(std::iter::empty()), 0.0);
//! ```

#[cfg(test)]
mod tests;

/// Root mean square of `values`; 0 without any.
pub fn rms(values: impl Iterator<Item = f32>) -> f32 {
    let (sum_sq, count) = values.fold((0.0_f64, 0_u32), |(sum, n), value| {
        (sum + f64::from(value) * f64::from(value), n + 1)
    });
    if count == 0 {
        return 0.0;
    }
    // f64 sums keep a half-hour run's 10⁵ rows from rounding away the small values.
    (sum_sq / f64::from(count)).sqrt() as f32
}
