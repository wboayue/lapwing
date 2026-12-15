//! Home and the landed state together: see [`GroundTracker`].

use mavlink::common::MavLandedState;
use lapwing::home::Home;
use lapwing::{ControlMode, Vec3};

use crate::LandDetector;

#[cfg(test)]
mod tests;

/// Mirrors the flight controller's [`Home`] and tracks the landed state ([`LandDetector`], fed
/// the height above that home), and reports when either changes, so a caller can send
/// `HOME_POSITION` and `EXTENDED_SYS_STATE` at once instead of waiting for their next period.
/// Home is the flight controller's ([`HomeTracker`](lapwing::home::HomeTracker)), so it
/// survives a restart of the caller. The landed state is undefined until the first update.
///
/// # Examples
///
/// ```
/// use lapwing::ControlMode::Attitude;
/// use lapwing::home::Home;
/// use lapwing_mavlink::GroundTracker;
/// use lapwing_mavlink::mavlink::common::MavLandedState;
///
/// let home = Home { position_m: Some([0.0, 0.0].into()), altitude_m: Some(10.0) };
/// let mut ground = GroundTracker::default();
/// let changes = ground.update(true, Attitude, None, home, [0.0, 0.0, 10.0].into()); // armed
/// assert!(changes.home && changes.landed);
/// assert_eq!(ground.landed_state(), MavLandedState::MAV_LANDED_STATE_ON_GROUND);
///
/// let changes = ground.update(true, Attitude, None, home, [0.0, 0.0, 12.0].into()); // took off
/// assert!(!changes.home && changes.landed);
/// assert_eq!(ground.landed_state(), MavLandedState::MAV_LANDED_STATE_IN_AIR);
/// ```
#[derive(Debug)]
pub struct GroundTracker {
    home: Home,
    land_detector: LandDetector,
    landed_state: MavLandedState,
}

/// What a [`GroundTracker::update`] changed.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct GroundChanges {
    /// Home differs from the previous update's.
    pub home: bool,
    /// The landed state differs from the previous update's.
    pub landed: bool,
}

impl Default for GroundTracker {
    fn default() -> Self {
        GroundTracker {
            home: Home::default(),
            land_detector: LandDetector::default(),
            landed_state: MavLandedState::MAV_LANDED_STATE_UNDEFINED,
        }
    }
}

impl GroundTracker {
    /// Advances by one update with the flight controller's arm state, `mode`, ground reading
    /// (`landed`, `None` without one; [`LandDetector::update`]), and `home`, and local
    /// `position_m` (north/east/up).
    pub fn update(
        &mut self,
        armed: bool,
        mode: ControlMode,
        landed: Option<bool>,
        home: Home,
        position_m: Vec3,
    ) -> GroundChanges {
        let home_changed = home != self.home;
        self.home = home;
        let height_m = home
            .altitude_m
            .map_or(f32::NAN, |home_altitude_m| position_m.z - home_altitude_m);
        let landed_state = self.land_detector.update(armed, mode, landed, height_m);
        let landed_changed = landed_state != self.landed_state;
        self.landed_state = landed_state;
        GroundChanges {
            home: home_changed,
            landed: landed_changed,
        }
    }

    /// The flight controller's home, as of the latest update.
    pub fn home(&self) -> Home {
        self.home
    }

    /// The latest landed state.
    pub fn landed_state(&self) -> MavLandedState {
        self.landed_state
    }
}
