//! A board's wiring under `hil`: the `FusionNav` estimate of synthesized readings (armed by
//! [`super::ArmThenHover`] once it has a position), and QuadCopterX shaped as RealFlight's fits
//! read it.

use lapwing::estimation::fusion_nav::{FusionNav, FusionNavConfig};
use lapwing::estimation::synthetic::DEFAULT_BARO_NOISE_M;
use lapwing_sim::airframes;

use super::Plant;

/// Actuator delay of the plant shaped as RealFlight's QuadCopterX fits read it, in s: with the
/// one-tick hold, 3 ticks, as its least-squares fits read (3–4 ticks, #306).
pub const REALFLIGHT_DELAY_S: f32 = 0.008;

/// That plant's motor lag, in s: RealFlight's QuadCopterX fits read 0–3 ms (#306).
pub const REALFLIGHT_MOTOR_LAG_S: f32 = 0.003;

/// The board's estimator under `hil`: told the synthesized barometer's noise.
pub fn estimator() -> FusionNav {
    FusionNav::new(FusionNavConfig {
        baro_noise_m: DEFAULT_BARO_NOISE_M,
        ..FusionNavConfig::default()
    })
}

/// The sim QuadCopterX yaw-trimmed as [`super::yaw::yaw_trimmed`] trims it, then shaped as
/// RealFlight's fits read it: [`REALFLIGHT_DELAY_S`] of actuator delay and a
/// [`REALFLIGHT_MOTOR_LAG_S`] motor lag.
pub fn realflight_quadcopter_x() -> Plant {
    let mut plant = super::yaw::yaw_trimmed(airframes::quadcopter_x());
    plant.airframe.model.motor_time_constant_s = REALFLIGHT_MOTOR_LAG_S;
    plant.perturbations.actuator_delay_s = REALFLIGHT_DELAY_S;
    plant
}
