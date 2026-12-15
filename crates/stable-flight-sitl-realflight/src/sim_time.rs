//! [`SimTime`]: RealFlight's physics time, shared outside the flight loop.

use std::sync::Arc;
use std::sync::atomic::{AtomicU32, Ordering};

/// RealFlight's physics time (`current_physics_time_s`, s) of a vehicle's newest report, from
/// [`RealFlightVehicle::sim_time`](crate::RealFlightVehicle::sim_time): NaN before the first.
/// It follows the wall's clock whatever pace the flight loop keeps (#874), so a recording read
/// on it times the physics even on a host that ticks slow. Clones share one value, lock-free,
/// so a recorder on the flight loop's thread reads it without blocking.
///
/// # Examples
///
/// ```
/// use stable_flight_sitl_realflight::SimTime;
///
/// let sim_time = SimTime::default();
/// assert!(sim_time.seconds().is_nan()); // nothing reported yet
/// ```
#[derive(Debug, Clone)]
pub struct SimTime(Arc<AtomicU32>);

impl Default for SimTime {
    fn default() -> Self {
        SimTime(Arc::new(AtomicU32::new(f32::NAN.to_bits())))
    }
}

impl SimTime {
    /// The physics time, s; NaN before the first report.
    pub fn seconds(&self) -> f32 {
        f32::from_bits(self.0.load(Ordering::Relaxed))
    }

    pub(crate) fn set(&self, seconds: f32) {
        self.0.store(seconds.to_bits(), Ordering::Relaxed);
    }
}
