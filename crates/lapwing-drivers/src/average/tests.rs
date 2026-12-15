extern crate std;

use std::panic::catch_unwind;

use approx::assert_relative_eq;
use assert2::check;

use super::*;

fn sample(gyro_radps: [f32; 3], specific_force_mps2: [f32; 3]) -> ImuSample {
    ImuSample {
        gyro_radps: Vec3::from(gyro_radps),
        specific_force_mps2: Vec3::from(specific_force_mps2),
    }
}

#[test]
fn returns_the_mean_every_ratio_samples() {
    let mut average = ImuAverage::new(4);
    let inputs = [
        sample([0.1, -0.2, 0.0], [0.0, 0.0, -9.0]),
        sample([0.3, -0.2, 1.0], [1.0, 0.0, -10.0]),
        sample([0.1, 0.2, -1.0], [-1.0, 2.0, -9.5]),
        sample([0.3, 0.2, 2.0], [0.0, 2.0, -10.5]),
    ];
    let mut outputs = inputs.map(|s| average.push(s));
    let Some(mean) = outputs[3].take() else {
        panic!("no mean after 4 samples");
    };
    check!(outputs == [None, None, None, None]);
    assert_relative_eq!(mean.gyro_radps, Vec3::new(0.2, 0.0, 0.5), epsilon = 1e-6);
    assert_relative_eq!(
        mean.specific_force_mps2,
        Vec3::new(0.0, 1.0, -9.75),
        epsilon = 1e-6
    );
}

#[test]
fn starts_each_mean_afresh() {
    let mut average = ImuAverage::new(2);
    let high = sample([10.0; 3], [10.0; 3]);
    let low = sample([2.0; 3], [-2.0; 3]);
    check!(average.push(high) == None);
    check!(average.push(high) == Some(high));
    check!(average.push(low) == None);
    check!(average.push(low) == Some(low));
}

#[test]
fn passes_each_sample_through_at_ratio_one() {
    let mut average = ImuAverage::new(1);
    for gyro in [0.0, 1.5, -3.0] {
        let s = sample([gyro; 3], [0.0, 0.0, -9.8]);
        check!(average.push(s) == Some(s));
    }
}

#[test]
fn refuses_a_zero_ratio() {
    check!(catch_unwind(|| ImuAverage::new(0)).is_err());
}
