//! Where home is: [`Home`], tracked by [`HomeTracker`].

use crate::{Vec2, Vec3};

#[cfg(test)]
mod tests;

/// Home, the local position the vehicle took off from: what `HOME_POSITION` reports and
/// relative altitude is measured from. Each part is `None` until known; an estimator may know
/// only the altitude.
///
/// # Examples
///
/// ```
/// use lapwing::home::Home;
///
/// let home = Home { position_m: Some([1.0, 2.0].into()), altitude_m: Some(5.0) };
/// assert_eq!(home.local_m(), Some([1.0, 2.0, 5.0].into()));
/// assert_eq!(Home { position_m: None, ..home }.local_m(), None);
/// ```
#[derive(Debug, Clone, Copy, Default, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Home {
    /// North, east (local, meters), once a finite horizontal position has been seen.
    pub position_m: Option<Vec2>,
    /// Altitude (local up, meters), once a finite one has been seen.
    pub altitude_m: Option<f32>,
}

impl Home {
    /// Home as local north/east/up, once both its horizontal position and altitude are known.
    pub fn local_m(&self) -> Option<Vec3> {
        let position_m = self.position_m?;
        Some(Vec3::new(position_m.x, position_m.y, self.altitude_m?))
    }
}

/// Tracks [`Home`]: the position at the latest arming (the takeoff point), or before the first
/// arm, the first finite one.
///
/// Its altitude and its horizontal position latch apart, since an estimator may know only the
/// altitude. One that isn't finite at arming keeps its last value, and latches at its next finite
/// one while still armed. So a horizontal position found in flight sets home there, at the
/// altitude of the arming, and relative altitude doesn't jump.
///
/// The flight controller runs it, so home outlives a companion restart; a ground station's view
/// of home mirrors it.
///
/// # Examples
///
/// ```
/// use lapwing::home::HomeTracker;
///
/// let mut home = HomeTracker::default();
/// assert!(home.update(false, [0.0, 0.0, 5.0].into())); // first finite position
/// assert!(!home.update(false, [1.0, 0.0, 5.0].into())); // moved while disarmed: home stays
/// assert!(home.update(true, [1.0, 0.0, 5.0].into())); // arming re-latches
/// assert_eq!(home.home().local_m(), Some([1.0, 0.0, 5.0].into()));
///
/// let mut home = HomeTracker::default();
/// assert!(home.update(true, [f32::NAN, f32::NAN, 5.0].into())); // no horizontal position
/// assert_eq!((home.home().altitude_m, home.home().position_m), (Some(5.0), None));
/// ```
#[derive(Debug, Default)]
pub struct HomeTracker {
    /// North, east.
    position_m: Latch<Vec2>,
    altitude_m: Latch<f32>,
    /// The previous update's arm state, to find the arming edge.
    was_armed: bool,
}

impl HomeTracker {
    /// Advances by one update with the arm state and local `position_m` (north/east/up).
    /// Returns whether this update latched (set or moved) home's altitude or horizontal position.
    pub fn update(&mut self, armed: bool, position_m: Vec3) -> bool {
        let arming = armed && !self.was_armed;
        self.was_armed = armed;
        let horizontal_m = position_m.xy();
        let horizontal_finite = horizontal_m.iter().all(|c| c.is_finite());
        let altitude_m = position_m.z;
        // `|`, not `||`: both advance on every update.
        self.position_m
            .update(arming, armed, horizontal_finite.then_some(horizontal_m))
            | self
                .altitude_m
                .update(arming, armed, altitude_m.is_finite().then_some(altitude_m))
    }

    /// Home so far: each part `None` until its first finite value.
    pub fn home(&self) -> Home {
        Home {
            position_m: self.position_m.value,
            altitude_m: self.altitude_m.value,
        }
    }
}

/// One part of home.
#[derive(Debug, Default)]
struct Latch<T> {
    value: Option<T>,
    /// Armed since the last known value: latch the next one.
    pending: bool,
}

impl<T> Latch<T> {
    /// Takes `current` (`None` when unknown) at the arming, the first time it is known, or the
    /// first time since an arming without it. Returns whether it did.
    fn update(&mut self, arming: bool, armed: bool, current: Option<T>) -> bool {
        self.pending = arming || (self.pending && armed);
        if current.is_none() || !(self.pending || self.value.is_none()) {
            return false;
        }
        self.value = current;
        self.pending = false;
        true
    }
}
