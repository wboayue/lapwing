//! The simulator as a flight-loop backend: see [`SimCopter`].

use core::time::Duration;

use lapwing::mixers::{Slot, TableMixer};
use lapwing::nalgebra::UnitQuaternion;
use lapwing::{Actuator, ActuatorCommand, StateSource, Vec3, VehicleState};

use crate::body::{Body, Loads, MassProperties};
use crate::ground::Ground;
use crate::lag;
use crate::lockstep::{Dynamics, Lockstep};
use crate::model::{ModelError, MultirotorModel};
use crate::motors::Motors;
use crate::perturbations::Perturbations;
use crate::start::Start;
use crate::wind::Wind;

#[cfg(test)]
mod tests;

/// A simulated multirotor that a [`FlightLoop`](lapwing::FlightLoop) flies: a
/// [`StateSource`] and [`Actuator`] stepped in lockstep with the loop, with no wall clock.
///
/// The physics: a rigid body with [`MultirotorModel`]'s mass and diagonal inertia, under gravity,
/// motor thrust and torque, linear drag through the [`Wind`] (with its torque about the center
/// of mass, [`MultirotorModel::drag_center_height_m`]), and rotational damping, on a
/// ground plane at altitude 0. It starts at rest there, at the origin, level, nose north, or
/// where [`with_start`](Self::with_start) puts it.
/// [`Perturbations`] add delay, gyro noise, a disturbance moment, and motor mismatch.
///
/// # Timing contract
///
/// [`actuate`](Actuator::actuate) stores the command. [`state`](StateSource::state)`(dt)`
/// integrates the last stored command over `dt` (in steps of at most
/// [`MultirotorModel::max_step_s`]) and returns
/// the state at the end, so tick *n* sees the result of tick *n − 1*'s command, a one-tick
/// zero-order hold. [`Perturbations::actuator_delay_s`] delays each command further, to the
/// integration step. The priming call (`dt == Duration::ZERO`) returns the current state
/// without stepping. State is exact (no estimation) apart from [`Perturbations::gyro`] on the
/// body rates.
///
/// # Examples
///
/// ```
/// use std::time::Duration;
/// use lapwing::{Actuator, ActuatorCommand, StateSource};
/// use lapwing_sim::{SimCopter, airframes};
///
/// let airframe = airframes::quad_x();
/// let mut vehicle = SimCopter::new(airframe.model, &airframe.mixer).expect("valid airframe");
/// assert_eq!(vehicle.state(Duration::ZERO).position_m.z, 0.0);
///
/// // Full throttle for a second climbs.
/// vehicle.actuate(&ActuatorCommand { motors: [1.0; 8], ..Default::default() });
/// for _ in 0..250 {
///     vehicle.state(Duration::from_millis(4));
/// }
/// assert!(vehicle.state(Duration::ZERO).position_m.z > 1.0);
/// ```
#[derive(Debug, Clone)]
pub struct SimCopter {
    lockstep: Lockstep,
    dynamics: Multirotor,
}

/// The multirotor's physics: motors through the lag, thrust along body −z, linear drag, and
/// rotational damping.
#[derive(Debug, Clone)]
struct Multirotor {
    model: MultirotorModel,
    motors: Motors,
    /// The motor lag's step factor for the current step length.
    alpha: f32,
    /// Total thrust over the last step, in N.
    thrust_n: f32,
    /// The attitude the ground holds the resting body at, relative to level with its heading
    /// kept: identity on level ground.
    ground_rest: UnitQuaternion<f32>,
}

impl SimCopter {
    /// A vehicle with `model`'s physics whose motors are laid out by `mixer`'s rows (see
    /// [`MultirotorModel`]), at rest on the ground in calm air.
    ///
    /// # Errors
    ///
    /// [`MultirotorModel::validate`]'s errors, or [`ModelError::Servo`] when `mixer` drives a servo.
    pub fn new<const N: usize>(
        model: MultirotorModel,
        mixer: &TableMixer<N>,
    ) -> Result<Self, ModelError> {
        model.validate()?;
        if let Some(index) = mixer.rows().iter().find_map(|row| match row.slot() {
            Slot::Servo(index) => Some(index),
            Slot::Motor(_) => None,
        }) {
            return Err(ModelError::Servo(index));
        }
        Ok(SimCopter {
            lockstep: Lockstep::new(),
            dynamics: Multirotor {
                motors: Motors::new(mixer.rows(), &model.motor_layout()),
                model,
                alpha: 0.0,
                thrust_n: 0.0,
                ground_rest: UnitQuaternion::identity(),
            },
        })
    }

    /// This vehicle starting at `start`: in flight, or on the ground at another attitude
    /// (upside down, as a crash leaves it).
    pub fn with_start(mut self, start: Start) -> Self {
        self.lockstep.place(&start);
        self
    }

    /// This vehicle on ground sloping under it: resting, it sits rolled `roll_rad` (right side
    /// down positive) and pitched `pitch_rad` (nose up positive) from level, its heading
    /// kept, and lifts off from there. NaN or infinite angles mean level ground.
    ///
    /// The ground holding a body off the attitude its setpoint asks, as a slope does, is where
    /// a stabilizer's integrators wind up before liftoff (#985).
    ///
    /// # Examples
    ///
    /// ```
    /// use std::time::Duration;
    /// use lapwing::StateSource;
    /// use lapwing_sim::{SimCopter, airframes};
    ///
    /// let airframe = airframes::quad_x();
    /// let mut vehicle = SimCopter::new(airframe.model, &airframe.mixer)
    ///     .expect("valid airframe")
    ///     .with_ground_slope(0.0, 0.1);
    /// let state = vehicle.state(Duration::from_millis(4));
    /// assert!((state.pitch_rad - 0.1).abs() < 1e-5);
    /// ```
    pub fn with_ground_slope(mut self, roll_rad: f32, pitch_rad: f32) -> Self {
        let finite = |angle_rad: f32| {
            if angle_rad.is_finite() {
                angle_rad
            } else {
                0.0
            }
        };
        self.dynamics.ground_rest =
            UnitQuaternion::from_euler_angles(finite(roll_rad), finite(pitch_rad), 0.0);
        self
    }

    /// This vehicle flying through `wind`.
    pub fn with_wind(mut self, wind: Wind) -> Self {
        self.lockstep.set_wind(wind);
        self
    }

    /// This vehicle under `perturbations` (all off by default).
    ///
    /// # Errors
    ///
    /// [`Perturbations::validate`]'s errors.
    pub fn with_perturbations(mut self, perturbations: Perturbations) -> Result<Self, ModelError> {
        perturbations.validate()?;
        self.lockstep.set_perturbations(&perturbations);
        self.dynamics
            .motors
            .set_thrust_scale(perturbations.motor_thrust_scale);
        Ok(self)
    }

    /// Simulated time since construction, in s.
    pub fn time_s(&self) -> f64 {
        self.lockstep.time_s()
    }

    /// Whether the vehicle rests on the ground (thrust below its weight there).
    pub fn on_ground(&self) -> bool {
        self.lockstep.resting()
    }

    /// Each motor's thrust, in N, by motor slot.
    pub fn motor_thrusts_n(&self) -> [f32; ActuatorCommand::SLOTS] {
        self.dynamics.motors.thrusts_n()
    }
}

impl Dynamics for Multirotor {
    fn mass(&self) -> MassProperties {
        MassProperties {
            mass_kg: self.model.mass_kg,
            inertia_kgm2: self.model.inertia_kgm2,
        }
    }

    fn ground(&self) -> Ground {
        Ground {
            mass_kg: self.model.mass_kg,
            friction: self.model.ground_friction,
            rest: self.ground_rest,
        }
    }

    fn max_step_s(&self) -> f32 {
        self.model.max_step_s
    }

    fn begin(&mut self, h: f32) {
        self.alpha = lag::factor(h, self.model.motor_time_constant_s);
    }

    fn loads(&mut self, command: &ActuatorCommand, body: &Body, wind_ned_mps: Vec3) -> Loads {
        self.motors.spin(&command.motors, self.alpha);
        let (thrust_n, torque_nm) = self.motors.wrench();
        self.thrust_n = thrust_n;
        let thrust_ned_n = body.attitude * Vec3::new(0.0, 0.0, -thrust_n);
        let drag_ned_n =
            body.air_relative_velocity_ned_mps(wind_ned_mps) * self.model.drag_n_per_mps;
        Loads {
            force_ned_n: thrust_ned_n - drag_ned_n,
            torque_nm: self.with_drag_torque_nm(torque_nm, body, drag_ned_n),
            damping_nm: self
                .model
                .angular_damping_nm_per_radps
                .component_mul(&body.angular_velocity_radps),
        }
    }

    fn lift_n(&self, body: &Body) -> f32 {
        -(body.attitude * Vec3::new(0.0, 0.0, -self.thrust_n)).z
    }
}

impl Multirotor {
    /// `torque_nm` plus the torque, in N·m on the FRD body axes, of the drag acting at its
    /// center, [`drag_center_height_m`](MultirotorModel::drag_center_height_m) up the body −z
    /// axis: air from the body's right (moving right, body +y) rolls it left, from ahead
    /// (moving forward, body +x) pitches it nose up. `drag_ned_n` is the drag opposing the
    /// motion, subtracted from the force.
    fn with_drag_torque_nm(&self, torque_nm: Vec3, body: &Body, drag_ned_n: Vec3) -> Vec3 {
        let height_m = self.model.drag_center_height_m;
        // Untouched at zero height: no −0 turned +0 by an added zero, and no 0 × ∞ at an
        // infinite airspeed, so those airframes' torques are exactly the motors'.
        if height_m == 0.0 {
            return torque_nm;
        }
        let drag_force_body_n = body.attitude.inverse_transform_vector(&-drag_ned_n);
        let center_body_m = Vec3::new(0.0, 0.0, -height_m);
        torque_nm + center_body_m.cross(&drag_force_body_n)
    }
}

impl StateSource for SimCopter {
    /// Steps `dt` and returns the new state; `Duration::ZERO` returns the current state
    /// unchanged (see the [timing contract](SimCopter#timing-contract)).
    fn state(&mut self, dt: Duration) -> VehicleState {
        self.lockstep.state(&mut self.dynamics, dt)
    }
}

impl Actuator for SimCopter {
    /// Queues the motor commands for the next [`state`](StateSource::state) step, after any
    /// [`actuator_delay_s`](Perturbations::actuator_delay_s); servos are ignored.
    fn actuate(&mut self, actuator_command: &ActuatorCommand) {
        self.lockstep.push(actuator_command);
    }
}
