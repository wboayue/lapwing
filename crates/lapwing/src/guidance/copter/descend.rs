//! A descent without a height, for a vehicle that has lost its height estimate
//! ([`ControlInput::Descend`](crate::ControlInput::Descend)): see [`DescendConfig`].

use crate::controllers::{InvalidConfig, check, check_positive};
use crate::math::tilt_boost;
use crate::{AttitudeSetpoint, DescendCommand, GRAVITY, VehicleState};

use super::CopterGuidance;

#[cfg(test)]
mod tests;

/// Default [`DescendConfig::speed_mps`]. The climb rate integrated from the accelerometer
/// alone drifts on the sim quad, about 0.013 m/s each second toward reading a faster sink than
/// the vehicle flies, so it touches down slower than asked: at 1 m/s, from 6, 11, and 26 m in
/// 7–37 s at 0.46–0.85 m/s. At PX4's 0.7 m/s land speed (`MPC_LAND_SPEED`) the descent from
/// 26 m hadn't touched down after 120 s (#736).
pub const DEFAULT_DESCEND_SPEED_MPS: f32 = 1.0;

/// Default [`DescendConfig::max_accel_mps2`]. On the sim quad, 1 and 3 m/s² touched down as
/// fast and disarmed as soon (#736); 2 leaves a thrust cut clear of the 0.75 m/s² a vehicle
/// still on the ground reads.
pub const DEFAULT_DESCEND_MAX_ACCEL_MPS2: f32 = 2.0;

/// Default [`DescendConfig::max_tilt_boost`]: `1 / cos 30°`, a 30° tilt's boost. The descend
/// flies level, so a larger tilt is the ground's doing: in RealFlight a quad that touched down
/// on a bush rolled to 60° as the full boost doubled its thrust, and flipped over (#736).
pub const DEFAULT_DESCEND_MAX_TILT_BOOST: f32 = 1.155;

/// How a copter descends without a height ([`ControlInput::Descend`](crate::ControlInput::Descend)).
///
/// The vehicle flies level, holds its heading, and sinks at `speed_mps` on its climb rate
/// alone: the climb rate the estimator integrates from the accelerometer stays close for tens
/// of seconds after the barometer is gone, where the height it integrates from that does not.
/// The thrust is held within `max_accel_mps2` of hover either way, so a climb rate that drifts
/// can't drive it to full or to none. Hover is the altitude loop's when the descend starts: its
/// `hover_thrust` trimmed by its integral.
///
/// PX4 descends without a vertical velocity on thrust alone, 0.3 m/s² below hover
/// (`FlightTaskDescend`); on the sim quad that touched down at 2.8–3.8 m/s, and 3.9–8.2 m/s
/// without drag. A band topped at hover fails the same way with little drag: it can't take back
/// the sink each thrust cut in the air adds, and touched down at 1.7–3.9 m/s (#736).
///
/// Its limit is the climb rate's drift: the vehicle sinks at `speed_mps` less the drift, so a
/// drift as large as the sink rate holds it up, and one the other way doubles its sink. On the
/// sim quad with no drag the drift ran the other way, 0.05 m/s each second, and a descent from
/// 26 m touched down at 2 m/s (#736).
///
/// # Examples
///
/// ```
/// use lapwing::guidance::copter::DescendConfig;
///
/// let config = DescendConfig { speed_mps: 0.0, ..DescendConfig::default() };
/// assert_eq!(config.validate().unwrap_err().to_string(), "speed_mps must be positive and finite");
/// ```
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DescendConfig {
    /// Sink rate flown, in m/s, reached at the guidance's
    /// [`descent_accel_mps2`](super::CopterGuidanceConfig::descent_accel_mps2). Higher: down
    /// sooner and less held up by a drifting climb rate, but a harder touchdown. Must be
    /// positive and finite. Defaults to [`DEFAULT_DESCEND_SPEED_MPS`].
    pub speed_mps: f32,
    /// Most acceleration, in m/s², the thrust asks for either way about hover; down, it's what
    /// [`DescendCommand::cut_thrust`] flies. Higher: a thrust cut tells the air from the ground
    /// sooner and the sink rate is held tighter, but a drifting climb rate can drive the thrust
    /// further. Must be positive and below `GRAVITY`. Defaults to
    /// [`DEFAULT_DESCEND_MAX_ACCEL_MPS2`].
    pub max_accel_mps2: f32,
    /// Most the thrust is raised for tilt, as a multiplier on its level value (`1 / cos(tilt)`
    /// up to this). Higher: a gust's tilt costs less height, but a vehicle tipping on the
    /// ground gets more thrust to flip it. Must be at least 1 and finite. Defaults to
    /// [`DEFAULT_DESCEND_MAX_TILT_BOOST`].
    pub max_tilt_boost: f32,
}

impl Default for DescendConfig {
    fn default() -> Self {
        Self {
            speed_mps: DEFAULT_DESCEND_SPEED_MPS,
            max_accel_mps2: DEFAULT_DESCEND_MAX_ACCEL_MPS2,
            max_tilt_boost: DEFAULT_DESCEND_MAX_TILT_BOOST,
        }
    }
}

impl DescendConfig {
    /// Checks that `speed_mps` is positive and finite, `max_accel_mps2` is in `(0, GRAVITY)`,
    /// and `max_tilt_boost` is at least 1 and finite.
    ///
    /// # Errors
    ///
    /// [`InvalidConfig`] naming the first field out of range.
    pub fn validate(&self) -> Result<(), InvalidConfig> {
        check_positive("speed_mps", self.speed_mps)?;
        check(
            "max_accel_mps2",
            self.max_accel_mps2 > 0.0 && self.max_accel_mps2 < GRAVITY,
            "in (0, GRAVITY)",
        )?;
        check(
            "max_tilt_boost",
            self.max_tilt_boost >= 1.0 && self.max_tilt_boost.is_finite(),
            "at least 1 and finite",
        )
    }
}

/// A descend's progress: the hover it descends below and how fast it sinks so far.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) struct DescendState {
    /// Linear thrust that held hover when the descend started; `None` outside one.
    hover_thrust: Option<f32>,
    /// Sink rate asked for, in m/s, rising to `speed_mps`.
    speed_mps: f32,
}

impl DescendState {
    /// Forgets the descend, so the next starts from the hover of its time.
    pub(super) fn reset(&mut self) {
        *self = Self::default();
    }
}

impl CopterGuidance {
    /// Starts a descend from the altitude loop's hover, unless one is under way. Called before
    /// the altitude loop is reset for a flight that doesn't use it.
    pub(super) fn start_descend(&mut self) {
        if self.descend.hover_thrust.is_none() {
            let hover_thrust = self.altitude.hover_thrust(&self.config.altitude);
            self.descend.hover_thrust = Some(hover_thrust);
        }
    }

    /// Flies a descend: level, the heading held, and the thrust from the climb-rate loop held
    /// within `max_accel_mps2` of hover ([`DescendConfig`]), or that far below it for a
    /// `cut_thrust`, raised for tilt up to `max_tilt_boost`, and held at the
    /// [`righting_thrust`](super::ThrustLimits::righting_thrust) past the boost's fade unless
    /// cutting thrust.
    pub(super) fn descend(
        &mut self,
        dt: f32,
        command: &DescendCommand,
        estimated_state: &VehicleState,
    ) -> AttitudeSetpoint {
        self.set_heading_target(self.heading, estimated_state);
        let config = &self.config.descend;
        let speed_mps = config
            .speed_mps
            .min(self.descend.speed_mps + self.config.descent_accel_mps2 * dt);
        self.descend.speed_mps = speed_mps;

        // Up positive. The altitude loop's D gain turns a climb-rate error into an acceleration,
        // as it does in altitude flight.
        let climb_error_mps = -speed_mps - estimated_state.velocity_mps.z;
        let asked_accel_mps2 = self.config.altitude.gains.d * climb_error_mps;
        let max_accel_mps2 = config.max_accel_mps2;
        let accel_mps2 = if command.cut_thrust {
            -max_accel_mps2
        } else if asked_accel_mps2.is_nan() {
            // No climb rate: hover, keeping the sink it has.
            0.0
        } else {
            asked_accel_mps2.clamp(-max_accel_mps2, max_accel_mps2)
        };
        self.saturation.thrust = accel_mps2.abs() == max_accel_mps2;

        let hover_thrust = self
            .descend
            .hover_thrust
            .unwrap_or(self.config.altitude.hover_thrust);
        let boost = tilt_boost(&estimated_state.attitude).min(config.max_tilt_boost);
        let thrust = (hover_thrust * (GRAVITY + accel_mps2) / GRAVITY * boost).clamp(0.0, 1.0);
        // A thrust cut tells the ground apart from a sink (the touchdown detector's): a vehicle
        // tipped over on the ground gets none, not the righting thrust.
        let thrust = if command.cut_thrust {
            thrust
        } else {
            self.righting(thrust, &estimated_state.attitude)
        };
        AttitudeSetpoint {
            roll_rad: 0.0,
            pitch_rad: 0.0,
            heading_rad: self.heading,
            thrust,
            transition: false,
            idle: false,
        }
    }
}
