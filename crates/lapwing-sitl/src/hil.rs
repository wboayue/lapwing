//! Hardware in the loop, host side: what a host sends a board before it flies the board on a
//! simulated airframe.

use lapwing::guidance::copter::{CopterGuidance, CopterGuidanceConfig};
use lapwing::stabilizers::copter::{CopterStabilizer, CopterStabilizerConfig};

use crate::recorder::{ParamChange, ParamSnapshot};

#[cfg(test)]
mod tests;

/// The params that turn a copter board built on core's default guidance and stabilizer into
/// one flying `guidance` and `stabilizer`, the airframe the host simulates: each param whose
/// value differs, with core's default as [`ParamChange::default`] and the airframe's as
/// [`ParamChange::value`], guidance's first, each part in index order.
///
/// A HIL board (`hil` firmware) keeps no params and builds its pipeline on core's defaults, so
/// a host sends these over the link before the first frame of the simulated airframe. A config
/// field with no param can't reach the board this way: setting these on default-built parts
/// gives back `guidance` and `stabilizer` only when every field they change has one.
///
/// # Examples
///
/// ```
/// use lapwing::guidance::copter::CopterGuidanceConfig;
/// use lapwing::stabilizers::copter::CopterStabilizerConfig;
/// use lapwing_sitl::hil;
///
/// let mut stabilizer = CopterStabilizerConfig::default();
/// stabilizer.body_rate.roll_gains.p = 0.5;
///
/// let changes = hil::copter_params(CopterGuidanceConfig::default(), stabilizer);
/// assert_eq!(changes.len(), 1);
/// assert_eq!(changes[0].value, 0.5);
/// ```
pub fn copter_params(
    guidance: CopterGuidanceConfig,
    stabilizer: CopterStabilizerConfig,
) -> Vec<ParamChange> {
    let default_guidance = ParamSnapshot::of(&CopterGuidance::new(CopterGuidanceConfig::default()));
    let default_stabilizer =
        ParamSnapshot::of(&CopterStabilizer::new(CopterStabilizerConfig::default()));
    let mut changes = default_guidance.changes(&CopterGuidance::new(guidance));
    changes.extend(default_stabilizer.changes(&CopterStabilizer::new(stabilizer)));
    changes
}
