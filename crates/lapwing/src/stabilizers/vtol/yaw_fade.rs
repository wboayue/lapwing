//! [`YawFade`]: a tailsitter's hover yaw rate gains faded as airspeed builds, so the elevons
//! don't ring through the forward ramp.

use crate::controllers::{InvalidConfig, check_positive, check_unit_interval};
use crate::{Configurable, VehicleState};

mod params;
#[cfg(test)]
mod tests;

/// Default [`YawFadeConfig::start_mps`], in m/s: just past the 3.8 m/s the RealFlight
/// eXplora's calm hover legs reach, so they fly the gains in full (#1053).
pub const DEFAULT_YAW_FADE_START_MPS: f32 = 4.0;

/// Default [`YawFadeConfig::floor`]: 1, no fade.
pub const DEFAULT_YAW_FADE_FLOOR: f32 = 1.0;

/// [`YawFade`] settings.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct YawFadeConfig {
    /// Airspeed up to which the gains fly in full, in m/s; positive and finite. Set it just
    /// above the airspeed calm hover legs reach. Higher: firmer yaw into the ramp, nearer the
    /// elevons' ringing. Defaults to [`DEFAULT_YAW_FADE_START_MPS`].
    pub start_mps: f32,
    /// The smallest share of the gains flown, in `(0, 1]`: at high airspeed, and without a
    /// usable airspeed, in a hover too. 1 is no fade. Lower: quieter elevons late in the ramp,
    /// weaker yaw on a vehicle with no airspeed sensor. Defaults to [`DEFAULT_YAW_FADE_FLOOR`].
    pub floor: f32,
}

impl YawFadeConfig {
    /// `Ok` when the start is positive and finite and the floor in `(0, 1]`.
    ///
    /// # Errors
    ///
    /// [`InvalidConfig`] naming the first field out of range.
    pub fn validate(&self) -> Result<(), InvalidConfig> {
        check_positive("start_mps", self.start_mps)?;
        check_unit_interval("floor", self.floor)
    }
}

impl Default for YawFadeConfig {
    /// No fade.
    fn default() -> Self {
        YawFadeConfig {
            start_mps: DEFAULT_YAW_FADE_START_MPS,
            floor: DEFAULT_YAW_FADE_FLOOR,
        }
    }
}

/// Fades a tailsitter's hover yaw rate gains as airspeed builds.
///
/// Turning about the vertical, a hovering tailsitter moves its elevons apart. Their force grows
/// with the square of the airspeed over them, so gains tuned in a still hover push harder and
/// harder through the forward ramp, until the loop rings. Past
/// [`start_mps`](YawFadeConfig::start_mps) the gains are multiplied by `(start / airspeed)²`,
/// which undoes that growth, down to [`floor`](YawFadeConfig::floor). The plane side scales its
/// feedback the same way
/// ([`PlaneRateController`](crate::controllers::PlaneRateController)).
///
/// Without a usable airspeed the gains fly at the floor: weak yaw in a hover is safe, ringing
/// elevons aren't.
///
/// # Examples
///
/// ```
/// use lapwing::VehicleState;
/// use lapwing::stabilizers::vtol::{YawFade, YawFadeConfig};
///
/// let fade = YawFade::new(YawFadeConfig { start_mps: 5.0, floor: 0.4 });
/// let at = |airspeed_mps| {
///     fade.gain_share(&VehicleState { airspeed_mps, ..Default::default() })
/// };
/// assert_eq!(at(Some(3.0)), 1.0); // hovering
/// assert!((at(Some(6.25)) - 0.64).abs() < 1e-6); // (5 / 6.25)²
/// assert_eq!(at(Some(20.0)), 0.4); // the floor
/// assert_eq!(at(None), 0.4);
/// ```
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct YawFade {
    config: YawFadeConfig,
}

impl YawFade {
    /// A fade with `config`.
    ///
    /// # Panics
    ///
    /// If `config` is invalid ([`YawFadeConfig::validate`]).
    pub fn new(config: YawFadeConfig) -> Self {
        if let Err(error) = config.validate() {
            panic!("invalid YawFadeConfig: {error}");
        }
        YawFade { config }
    }

    /// The share of the hover yaw rate gains to fly at `state`'s airspeed, in `[floor, 1]`.
    pub fn gain_share(&self, state: &VehicleState) -> f32 {
        let YawFadeConfig { start_mps, floor } = self.config;
        let Some(airspeed_mps) = state.valid_airspeed_mps() else {
            return floor;
        };
        // At most 1, and no division by zero: `start_mps` is positive.
        let speed_ratio = start_mps / airspeed_mps.max(start_mps);
        (speed_ratio * speed_ratio).max(floor)
    }
}

impl Configurable for YawFade {
    type Config = YawFadeConfig;

    fn config(&self) -> &YawFadeConfig {
        &self.config
    }

    /// Validates with [`YawFadeConfig::validate`]; applies from the next tick.
    fn set_config(&mut self, config: YawFadeConfig) -> Result<(), InvalidConfig> {
        config.validate()?;
        self.config = config;
        Ok(())
    }
}
