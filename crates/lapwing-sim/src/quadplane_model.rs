//! The physical parameters of a simulated lift+cruise VTOL: see [`QuadPlaneModel`].

use lapwing::Vec2;

use crate::fixed_wing::FixedWingModel;
use crate::model::{ModelError, check_finite, check_non_negative, check_positive};
use crate::motors::MotorLayout;

#[cfg(test)]
mod tests;

/// Physical parameters of a simulated quadplane: an airplane ([`FixedWingModel`]) with lift
/// rotors thrusting along body `−z` and a pusher along body `x`, one rigid body.
///
/// The lift rotors are laid out like [`MultirotorModel`](crate::MultirotorModel)'s, from the
/// mixer's motor rows: a roll or pitch factor of 1 sits [`LiftRotors::moment_arm_m`] from the
/// axis, a yaw factor of ±1 gives [`LiftRotors::yaw_torque_per_thrust_m`]. The mixer's
/// [`pusher`](lapwing::mixers::MixRow::pusher) row is the pusher;
/// [`wing`](Self::wing)'s `max_thrust_n` and motor lag are the pusher's.
///
/// # Examples
///
/// ```
/// use lapwing_sim::{LiftRotors, QuadPlaneModel};
///
/// let model = lapwing_sim::airframes::quadplane().model;
/// assert!(model.validate().is_ok());
/// let no_thrust = LiftRotors { max_thrust_n: 0.0, ..model.lift };
/// assert!(QuadPlaneModel { lift: no_thrust, ..model }.validate().is_err());
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct QuadPlaneModel {
    /// The airframe as an airplane: mass, inertia, wing, aerodynamics, surfaces, and the
    /// pusher's thrust and lag. Its parasitic drag carries the booms and the stopped lift
    /// rotors.
    pub wing: FixedWingModel,
    /// The lift rotors.
    pub lift: LiftRotors,
}

/// A quadplane's lift rotors: thrust along body `−z`, laid out by the mixer's motor rows.
///
/// Spinning edgewise to the air, they drag in their plane (H-force): a linear drag on the
/// air's velocity in the body `x`–`y` plane, [`drag_n_per_mps`](Self::drag_n_per_mps) with
/// every rotor at full thrust, scaled down with their thrust, so it is gone with the rotors
/// stopped and never more than `drag_n_per_mps` times the airspeed.
///
/// Edgewise air also feeds a disc more air than it draws in standing still, so at the same power
/// it lifts more ([`disc_area_m2`](Self::disc_area_m2)).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LiftRotors {
    /// Distance from the roll or pitch axis of a rotor whose row factor is 1, in m.
    pub moment_arm_m: f32,
    /// Thrust of one rotor at full command, in N, `max_thrust_n · command^thrust_exponent`.
    pub max_thrust_n: f32,
    /// How a rotor's thrust follows its command: 2 for a fixed-pitch prop at a set voltage;
    /// 2/3 where the command sets the motor's power, as X-Plane's electric engines (thrust
    /// goes with power^(2/3), #351). Positive.
    pub thrust_exponent: f32,
    /// First-order lag from a rotor's command to the command it runs at, in s.
    pub motor_time_constant_s: f32,
    /// Prop drag torque about the yaw axis per newton of thrust, in N·m/N (m).
    pub yaw_torque_per_thrust_m: f32,
    /// In-plane drag on the air's velocity with every rotor at full thrust, in N per m/s.
    pub drag_n_per_mps: f32,
    /// One rotor's disc, in m², for the thrust it gains in edgewise air (translational lift):
    /// momentum theory's thrust at the power it hovers on. The torques leave the gain out. 0
    /// gains nothing; the airframes leave it at 0. On the Alia's 11.4 m², without its wing's
    /// lift, it comes within 0.04 of the weight of the lift X-Plane's Alia gained hovering in
    /// 10 to 25 m/s (#1083).
    pub disc_area_m2: f32,
    /// A longer lag for a rotor running slowly; `None` lags by
    /// [`motor_time_constant_s`](Self::motor_time_constant_s) at any command.
    pub slow_lag: Option<SlowLag>,
    /// The nose-up moment the rotors' thrust makes in air from ahead; `None` makes none.
    pub edgewise_pitch: Option<EdgewisePitch>,
}

/// How much longer a slowly running rotor takes to change speed: a motor commanded in power has
/// little of it to spin a big rotor up with at a low command, and little drag to slow it.
///
/// The lag is the rotor's [`motor_time_constant_s`](LiftRotors::motor_time_constant_s) from
/// [`below_command`](Self::below_command) up, and under it grows as one over the command the
/// rotor runs at, to at most [`longest_s`](Self::longest_s).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SlowLag {
    /// The command under which the lag grows. Positive.
    pub below_command: f32,
    /// The lag of a stopped rotor, in s. Positive; below the rotor's own lag it adds none.
    pub longest_s: f32,
}

impl SlowLag {
    /// The lag, in s, of a rotor running at command `running`, its own lag `time_constant_s`.
    pub(crate) fn time_constant_s(&self, time_constant_s: f32, running: f32) -> f32 {
        // A stopped rotor divides by 0: infinite, so the longest.
        let slowed_s = time_constant_s * self.below_command / running.max(0.0);
        slowed_s.min(self.longest_s).max(time_constant_s)
    }
}

/// The nose-up moment of lift rotors flying forward: a disc in edgewise air lifts more on its
/// leading edge, as if its thrust moved ahead of its hub.
///
/// The moment is the rotors' thrust times `arm_m · u / (half_mps + V)`, with `u` the air from
/// ahead and `V` all the air in the discs' plane: none in still air, half the arm flying
/// forward at [`half_mps`](Self::half_mps), leveling off toward the whole arm, and nose down
/// flying backward.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EdgewisePitch {
    /// How far ahead the thrust moves at most, in m.
    pub arm_m: f32,
    /// The airspeed at which it has moved half as far, in m/s. Positive.
    pub half_mps: f32,
}

impl EdgewisePitch {
    /// The pitch moment, nose up positive, in N·m, of `thrust_n` in air moving through the
    /// discs' plane at `edgewise_mps` (body `x`, `y`).
    pub(crate) fn moment_nm(&self, thrust_n: f32, edgewise_mps: Vec2) -> f32 {
        thrust_n * self.arm_m * edgewise_mps.x / (self.half_mps + edgewise_mps.norm())
    }
}

impl LiftRotors {
    /// The rotors' torque arms and strength.
    pub(crate) fn motor_layout(&self) -> MotorLayout {
        MotorLayout {
            moment_arm_m: self.moment_arm_m,
            yaw_torque_per_thrust_m: self.yaw_torque_per_thrust_m,
            max_thrust_n: self.max_thrust_n,
            thrust_exponent: self.thrust_exponent,
        }
    }
}

impl QuadPlaneModel {
    /// Checks every parameter's range.
    ///
    /// # Errors
    ///
    /// [`FixedWingModel::validate`]'s errors; [`ModelError::NotPositive`] for a lift moment
    /// arm, max thrust, thrust exponent, time constant, slow lag, or edgewise pitch's airspeed
    /// that isn't positive and finite; [`ModelError::Negative`] for a yaw torque, drag, or disc
    /// area that is negative or not finite; [`ModelError::NotFinite`] for an edgewise pitch's
    /// arm.
    pub fn validate(&self) -> Result<(), ModelError> {
        self.wing.validate()?;
        let lift = &self.lift;
        check_positive(&[
            ("lift.moment_arm_m", lift.moment_arm_m),
            ("lift.max_thrust_n", lift.max_thrust_n),
            ("lift.thrust_exponent", lift.thrust_exponent),
            ("lift.motor_time_constant_s", lift.motor_time_constant_s),
        ])?;
        check_non_negative(&[
            ("lift.yaw_torque_per_thrust_m", lift.yaw_torque_per_thrust_m),
            ("lift.drag_n_per_mps", lift.drag_n_per_mps),
            ("lift.disc_area_m2", lift.disc_area_m2),
        ])?;
        if let Some(slow) = lift.slow_lag {
            check_positive(&[
                ("lift.slow_lag.below_command", slow.below_command),
                ("lift.slow_lag.longest_s", slow.longest_s),
            ])?;
        }
        if let Some(pitch) = lift.edgewise_pitch {
            check_finite(&[("lift.edgewise_pitch.arm_m", pitch.arm_m)])?;
            check_positive(&[("lift.edgewise_pitch.half_mps", pitch.half_mps)])?;
        }
        Ok(())
    }
}
