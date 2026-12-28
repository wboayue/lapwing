//! The simulator as a flight-loop backend: see [`SimCopter`].

use core::time::Duration;

use lapwing::mixers::{Slot, TableMixer};
use lapwing::nalgebra::UnitQuaternion;
use lapwing::{Actuator, ActuatorCommand, GRAVITY, StateSource, Vec3, VehicleState};

use crate::body::{Body, Loads, MassProperties};
use crate::contact::{Contact, Pin, Wrench};
use crate::ground::Ground;
use crate::lag;
use crate::lockstep::{Dynamics, Lockstep};
use crate::model::{ModelError, MultirotorModel, check_finite, check_positive};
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
/// where [`with_start`](Self::with_start) puts it. On
/// [`ground_contact`](MultirotorModel::ground_contact) points it rests on them, its center of
/// mass their height above the ground, on level ground or
/// [a slope](Self::with_ground_slope).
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
    /// The ground under [`MultirotorModel::ground_contact`]'s points.
    contact: Option<Contact>,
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
        let contact = model.ground_contact.map(|points| Contact {
            points,
            friction: model.ground_friction,
            into_ground_ned: Vec3::z(),
            pin: None,
        });
        let mut vehicle = SimCopter {
            lockstep: Lockstep::new(),
            dynamics: Multirotor {
                motors: Motors::new(mixer.rows(), &model.motor_layout()),
                model,
                alpha: 0.0,
                thrust_n: 0.0,
                contact,
            },
        };
        vehicle.rest_on_contact_points();
        Ok(vehicle)
    }

    /// This vehicle starting at `start`: in flight, or on the ground at another attitude
    /// (upside down, as a crash leaves it). On contact points, a start on the ground (altitude 0
    /// or below) or low enough to put a point below it rests on its lowest points at `start`'s
    /// attitude.
    pub fn with_start(mut self, start: Start) -> Self {
        self.lockstep.place(&start);
        if start.position_m.z <= 0.0 || self.below_rest() {
            self.rest_on_contact_points();
        }
        self
    }

    /// This vehicle at rest on ground sloping `roll_rad` (right side down) and `pitch_rad` (nose
    /// up) from level: the ground's plane through the origin, the body level on it, nose north,
    /// at the origin; a later [`with_start`](Self::with_start) moves it.
    ///
    /// # Errors
    ///
    /// [`ModelError::NoGroundContact`] without [`MultirotorModel::ground_contact`] (the level
    /// rest knows no slope), [`ModelError::NotFinite`] for an angle that isn't finite.
    ///
    /// # Examples
    ///
    /// ```
    /// use std::time::Duration;
    /// use lapwing::StateSource;
    /// use lapwing_sim::{SimCopter, airframes};
    ///
    /// let airframe = airframes::quail_x4_on_box();
    /// let mut vehicle = SimCopter::new(airframe.model, &airframe.mixer)
    ///     .expect("valid airframe")
    ///     .with_ground_slope(0.0, 5f32.to_radians())
    ///     .expect("contact points");
    /// // It rests nose up with the ground.
    /// let pitch_deg = vehicle.state(Duration::ZERO).pitch_rad.to_degrees();
    /// assert!((pitch_deg - 5.0).abs() < 1e-3);
    /// ```
    pub fn with_ground_slope(mut self, roll_rad: f32, pitch_rad: f32) -> Result<Self, ModelError> {
        check_finite(&[("slope roll_rad", roll_rad), ("slope pitch_rad", pitch_rad)])?;
        let contact = self
            .dynamics
            .contact
            .as_mut()
            .ok_or(ModelError::NoGroundContact)?;
        let slope = UnitQuaternion::from_euler_angles(roll_rad, pitch_rad, 0.0);
        contact.into_ground_ned = slope * Vec3::z();
        self.lockstep.place(&Start {
            position_m: Vec3::zeros(),
            velocity_mps: Vec3::zeros(),
            attitude: slope,
            angular_velocity_radps: Vec3::zeros(),
        });
        self.rest_on_contact_points();
        Ok(self)
    }

    /// This vehicle with contact point `index` held as a hinge, a stress case for tests: the
    /// ground holds that point where it first touches (no lift, no slip; it pulls) for `hold_s`
    /// past the first step the thrust's upward part passes the weight, then lets go for good. A
    /// point pinned in the air falls free until it touches. Not a model of any ground: it stands
    /// in for a simulator's ground that holds a corner while the rest of the frame lifts, as
    /// RealFlight's held the Quail X4's for up to 0.37 s past first motion, which came as the
    /// thrust reached the weight
    /// ([`quail-x4-corner-hold`](https://github.com/wboayue/lapwing/blob/main/docs/findings/quail-x4-corner-hold.md)).
    ///
    /// # Errors
    ///
    /// [`ModelError::NoGroundContact`] without [`MultirotorModel::ground_contact`],
    /// [`ModelError::ContactPointIndex`] for an `index` past its points,
    /// [`ModelError::NotPositive`] for a `hold_s` that isn't positive and finite.
    ///
    /// # Examples
    ///
    /// ```
    /// use lapwing_sim::{SimCopter, airframes};
    ///
    /// let airframe = airframes::quail_x4_on_box();
    /// // The box's rear-left corner (`ContactPoints::box_corners`' third), held 0.3 s once the
    /// // thrust lifts the weight.
    /// let vehicle = SimCopter::new(airframe.model, &airframe.mixer)
    ///     .expect("valid airframe")
    ///     .with_pinned_contact_point(2, 0.3)
    ///     .expect("a box corner");
    /// ```
    pub fn with_pinned_contact_point(
        mut self,
        index: usize,
        hold_s: f32,
    ) -> Result<Self, ModelError> {
        check_positive(&[("hold_s", hold_s)])?;
        let weight_n = self.dynamics.model.mass_kg * GRAVITY;
        let contact = self
            .dynamics
            .contact
            .as_mut()
            .ok_or(ModelError::NoGroundContact)?;
        if index >= contact.points.points_m().len() {
            return Err(ModelError::ContactPointIndex(index));
        }
        contact.pin = Some(Pin::new(index, weight_n, hold_s));
        Ok(self)
    }

    /// Whether the center of mass sits closer to the ground than its rest on contact points at
    /// the body's attitude, a point below the ground; `false` without them.
    fn below_rest(&self) -> bool {
        self.dynamics.contact.as_ref().is_some_and(|contact| {
            let body = &self.lockstep.body;
            let height_m = -body.position_ned_m.dot(&contact.into_ground_ned);
            height_m
                < contact.points.rest_height_m(
                    self.dynamics.model.mass_kg,
                    &body.attitude,
                    &contact.into_ground_ned,
                )
        })
    }

    /// On contact points, moves the center of mass along the ground's normal to rest on the
    /// lowest of them at the body's attitude, with no drop at the start.
    fn rest_on_contact_points(&mut self) {
        let Some(contact) = &self.dynamics.contact else {
            return;
        };
        let body = &mut self.lockstep.body;
        let height_m = contact.points.rest_height_m(
            self.dynamics.model.mass_kg,
            &body.attitude,
            &contact.into_ground_ned,
        );
        body.position_ned_m -= contact.into_ground_ned
            * (body.position_ned_m.dot(&contact.into_ground_ned) + height_m);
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

    /// Whether the vehicle rests on the ground: thrust below its weight there, or on contact
    /// points, any of them touching.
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
        self.model.mass()
    }

    fn ground(&self) -> Ground {
        Ground {
            mass_kg: self.model.mass_kg,
            friction: self.model.ground_friction,
            rest: UnitQuaternion::identity(),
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

    fn contact_wrench(&mut self, body: &Body, h: f32) -> Option<Wrench> {
        let lift_n = self.lift_n(body);
        self.contact
            .as_mut()
            .map(|contact| contact.wrench(body, lift_n, h))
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
