use approx::assert_relative_eq;
use assert2::check;

use super::*;

/// The generator's published first outputs for seed 0 (Vigna's `splitmix64.c`).
#[test]
fn follows_the_reference_sequence() {
    let mut rng = SplitMix64::new(0);
    check!(rng.next_u64() == 0xe220_a839_7b1d_cdaf);
    check!(rng.next_u64() == 0x6e78_9e6a_a1b9_65f4);
    check!(rng.next_u64() == 0x06c4_5d18_8009_454f);
}

#[test]
fn normal_draws_have_zero_mean_and_unit_variance() {
    const SAMPLES: usize = 100_000;
    let mut rng = SplitMix64::new(42);
    let draws: Vec<f32> = (0..SAMPLES).map(|_| rng.normal()).collect();
    let mean = draws.iter().sum::<f32>() / SAMPLES as f32;
    let variance = draws.iter().map(|x| (x - mean) * (x - mean)).sum::<f32>() / SAMPLES as f32;
    // Standard error of the mean is 1/√N ≈ 0.003; of the variance √(2/N) ≈ 0.0045.
    check!(mean.abs() < 0.015);
    assert_relative_eq!(variance, 1.0, epsilon = 0.02);
}

#[test]
fn uniform_stays_in_the_half_open_unit_interval() {
    let mut rng = SplitMix64::new(0);
    for _ in 0..10_000 {
        let u = rng.uniform();
        check!(u > 0.0 && u <= 1.0);
    }
}
