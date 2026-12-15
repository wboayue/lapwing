//! Helpers the estimators' tests share: driving an [`Estimator`] through still and moving
//! scenarios, and measuring its error.

use core::time::Duration;

use assert2::check;
use nalgebra::UnitQuaternion;

use super::synthetic::DEFAULT_GNSS_ORIGIN;
use super::synthetic::{SensorModel, SensorModelConfig};
use super::{Estimator, GnssFix, GnssSample, SensorFrame};
use crate::testing::conformance::Scenario;
use crate::{Vec3, VehicleState, wrap_angle};

pub(crate) const TICK: Duration = Duration::from_millis(4);
pub(crate) const DT: f32 = 0.004;

/// A good 3D fix over the synthetic receiver's default origin, still, arriving 100 ms late,
/// with the accuracies PX4's simulated receiver reports.
pub(crate) fn gnss_fix() -> GnssSample {
    GnssSample {
        fix: GnssFix::Fix3d,
        latitude_deg: DEFAULT_GNSS_ORIGIN.latitude_deg,
        longitude_deg: DEFAULT_GNSS_ORIGIN.longitude_deg,
        height_m: DEFAULT_GNSS_ORIGIN.height_m,
        velocity_ned_mps: Vec3::zeros(),
        horizontal_accuracy_m: 0.9,
        vertical_accuracy_m: 1.78,
        speed_accuracy_mps: 0.4,
        satellites: 10,
        age: Duration::from_millis(100),
    }
}

/// Sensors without noise or bias and without a GNSS receiver: what the IMU, barometer, and
/// magnetometer alone give.
pub(crate) fn noise_free_without_gnss() -> SensorModelConfig {
    SensorModelConfig {
        gnss: None,
        ..SensorModelConfig::noise_free()
    }
}

pub(crate) fn ticks(seconds: f32) -> usize {
    (seconds / DT).round() as usize
}

/// Primes `filter` on `frame`, then holds it for `seconds`.
pub(crate) fn hold(filter: &mut impl Estimator, frame: &SensorFrame, seconds: f32) -> VehicleState {
    let mut state = filter.estimate(Duration::ZERO, frame);
    for _ in 0..ticks(seconds) {
        state = filter.estimate(TICK, frame);
    }
    state
}

/// Primes `filter` on what `sensors` read in `truth`, then holds it there for `seconds`.
pub(crate) fn held(
    filter: &mut impl Estimator,
    sensors: &mut SensorModel,
    truth: &VehicleState,
    seconds: f32,
) -> VehicleState {
    let mut state = filter.estimate(Duration::ZERO, &sensors.sample(Duration::ZERO, truth));
    for _ in 0..ticks(seconds) {
        state = filter.estimate(TICK, &sensors.sample(TICK, truth));
    }
    state
}

/// Angle between the two states' down axes, in degrees.
pub(crate) fn tilt_error_deg(a: &VehicleState, b: &VehicleState) -> f32 {
    let down_ned = Vec3::z();
    let down_in = |s: &VehicleState| s.attitude.inverse() * down_ned;
    down_in(a).angle(&down_in(b)).to_degrees()
}

pub(crate) fn heading_error_deg(a: &VehicleState, b: &VehicleState) -> f32 {
    wrap_angle(a.heading_rad - b.heading_rad).abs().to_degrees()
}

/// `state` with the horizontal position and velocity, which nothing measures and the filter
/// must report as NaN, taken from `scenario`, so the rest can be checked against it.
pub(crate) fn with_horizontal_of(scenario: &Scenario, mut state: VehicleState) -> VehicleState {
    let expected = scenario.expected_state();
    for (estimated, expected) in [
        (&mut state.position_m, expected.position_m),
        (&mut state.velocity_mps, expected.velocity_mps),
    ] {
        check!(estimated.x.is_nan() && estimated.y.is_nan());
        estimated.x = expected.x;
        estimated.y = expected.y;
    }
    state
}

/// `filter`'s estimate of `scenario` reached by moving into it: 10 s at rest, then the
/// scenario's rates for a second, or its acceleration from a standstill, ending in its state.
pub(crate) fn moved_into(mut filter: impl Estimator, scenario: &Scenario) -> VehicleState {
    let end = scenario.expected_state();
    let acceleration_mps2 = end.acceleration_mps2;
    let moving_s = if acceleration_mps2.norm() > 0.0 {
        end.velocity_mps.norm() / acceleration_mps2.norm()
    } else {
        1.0
    };
    // The true state `before_s` ahead of the end.
    let state_at = |before_s: f32| {
        let moving = before_s < moving_s;
        let before_s = before_s.min(moving_s);
        let turned_rad = end.angular_velocity_radps * before_s;
        VehicleState {
            position_m: end.position_m - end.velocity_mps * before_s
                + acceleration_mps2 * (0.5 * before_s * before_s),
            velocity_mps: end.velocity_mps - acceleration_mps2 * before_s,
            acceleration_mps2: acceleration_mps2 * f32::from(moving),
            attitude: end.attitude * UnitQuaternion::from_scaled_axis(-turned_rad),
            angular_velocity_radps: end.angular_velocity_radps * f32::from(moving),
            ..Default::default()
        }
    };

    let moving_ticks = ticks(moving_s);
    let mut sensors = SensorModel::new(noise_free_without_gnss());
    let mut state = held(&mut filter, &mut sensors, &state_at(f32::INFINITY), 10.0);
    for ticks_left in (0..moving_ticks).rev() {
        let frame = sensors.sample(TICK, &state_at(ticks_left as f32 * DT));
        state = filter.estimate(TICK, &frame);
    }
    with_horizontal_of(scenario, state)
}
