//! A board's wiring under `hil`: the `FusionNav` estimate of synthesized readings (armed by
//! [`super::ArmThenHover`] once it has a position).

use lapwing::estimation::fusion_nav::{FusionNav, FusionNavConfig};
use lapwing::estimation::synthetic::DEFAULT_BARO_NOISE_M;

/// The board's estimator under `hil`: told the synthesized barometer's noise.
pub fn estimator() -> FusionNav {
    FusionNav::new(FusionNavConfig {
        baro_noise_m: DEFAULT_BARO_NOISE_M,
        ..FusionNavConfig::default()
    })
}
