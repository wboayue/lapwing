use approx::assert_relative_eq;
use assert2::check;

use super::*;

#[test]
fn rms_weighs_each_value_by_its_square() {
    for (values, expected) in [
        (vec![], 0.0),
        (vec![2.0], 2.0),
        (vec![-1.0, 1.0], 1.0),
        (vec![3.0, 4.0], 12.5_f32.sqrt()),
    ] {
        assert_relative_eq!(rms(values.into_iter()), expected, epsilon = 1e-6);
    }
}

/// 10⁵ small values beside one large one don't round away.
#[test]
fn rms_keeps_small_values_beside_many_rows() {
    let values = std::iter::repeat_n(1e-3_f32, 100_000).chain([1.0]);
    let expected = ((100_000.0 * 1e-6 + 1.0) / 100_001.0_f64).sqrt() as f32;
    check!((rms(values) - expected).abs() < 1e-7);
}
