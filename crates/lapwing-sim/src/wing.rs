//! Fixed-wing physics shared by [`SimPlane`](crate::SimPlane),
//! [`SimTailsitter`](crate::SimTailsitter), and [`SimQuadPlane`](crate::SimQuadPlane): see
//! [`FixedWing`].

use lapwing::mixers::TableMixer;
use lapwing::nalgebra::UnitQuaternion;
use lapwing::{ActuatorCommand, Vec3};

use crate::aero::{self, AIR_DENSITY_KGPM3, Aero, Wash};
use crate::body::{Body, Loads, MassProperties};
use crate::delay::DelayLine;
use crate::fixed_wing::FixedWingModel;
use crate::ground::Ground;
use crate::lag;
use crate::lockstep::Dynamics;
use crate::motors::{MotorLayout, Motors};
use crate::quadplane_model::{LiftRotors, QuadPlaneModel};
use crate::surfaces::Surfaces;
use crate::tailsitter_model::{BellyAir, BellyForces, PropWash, TailsitterModel};

#[cfg(test)]
mod tests;

/// Where a [`FixedWing`]'s motors sit and what their wash reaches.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Rotors {
    /// Distance from the centerline of a motor whose mixer yaw factor is 1, in m: its thrust
    /// along body `x` yaws the body by this arm. 0 for one prop on the centerline.
    pub motor_arm_m: f32,
    /// The props' wash over the surfaces; `None` for surfaces out of it.
    pub wash: Option<PropWash>,
    /// Lift rotors along body `−z` and the one motor slot thrusting along body `x`; `None`
    /// for every motor along body `x`.
    pub lift: Option<Lift>,
    /// Forces along the belly the aerodynamics leave out; none but a tailsitter's.
    pub belly: BellyForces,
}

/// A quadplane's lift rotors, and the slot of its pusher, the one motor along body `x`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Lift {
    pub rotors: LiftRotors,
    pub pusher_slot: u8,
}

impl Rotors {
    /// One prop on the centerline, nothing in its wash: an airplane.
    pub(crate) fn airplane() -> Self {
        Rotors {
            motor_arm_m: 0.0,
            wash: None,
            lift: None,
            belly: BellyForces::default(),
        }
    }

    /// `model`'s motors along the wing, the surfaces in their wash.
    pub(crate) fn tailsitter(model: &TailsitterModel) -> Self {
        Rotors {
            motor_arm_m: model.motor_arm_m,
            wash: Some(model.prop_wash),
            lift: None,
            belly: model.belly,
        }
    }

    /// `model`'s lift rotors and its pusher on `pusher_slot`, on the centerline, nothing in
    /// their wash.
    pub(crate) fn quadplane(model: &QuadPlaneModel, pusher_slot: u8) -> Self {
        Rotors {
            lift: Some(Lift {
                rotors: model.lift,
                pusher_slot,
            }),
            ..Self::airplane()
        }
    }
}

/// Lift rotors through their lag: thrust along body `−z`, their torque, and their drag and
/// pitch moment in edgewise air ([`LiftRotors`]).
#[derive(Debug, Clone)]
struct LiftGroup {
    rotors: LiftRotors,
    motors: Motors,
    /// In-plane drag per m/s of air per newton of lift thrust, in 1/s: the rotors'
    /// `drag_n_per_mps` over their total thrust at full command; 0 without rotors.
    drag_per_thrust_n_per_mps: f32,
    /// The rotor lag's step factor for the current step length.
    alpha: f32,
    /// The current step length, in s: a slow rotor's lag ([`LiftRotors::slow_lag`]) changes
    /// within it.
    step_s: f32,
}

impl LiftGroup {
    /// `mixer`'s motor rows but the pusher's, laid out by `lift`'s rotors.
    fn new<const N: usize>(mixer: &TableMixer<N>, lift: &Lift) -> Self {
        let motors = Motors::excluding(mixer.rows(), &lift.rotors.motor_layout(), lift.pusher_slot);
        let max_total_thrust_n = motors.max_total_thrust_n();
        // A mixer without lift rotors has no thrust to scale the drag by.
        let drag_per_thrust_n_per_mps = if max_total_thrust_n > 0.0 {
            lift.rotors.drag_n_per_mps / max_total_thrust_n
        } else {
            0.0
        };
        LiftGroup {
            rotors: lift.rotors,
            motors,
            drag_per_thrust_n_per_mps,
            alpha: 0.0,
            step_s: 0.0,
        }
    }

    /// Runs the rotors one step on `commands` and returns their force and torque on the body
    /// axes, moving through the air at `air_mps` (body axes), in N and N·m.
    fn wrench(&mut self, commands: &[f32; ActuatorCommand::SLOTS], air_mps: Vec3) -> (Vec3, Vec3) {
        let rotors = &self.rotors;
        match rotors.slow_lag {
            Some(slow) => self.motors.spin_with(commands, |running| {
                lag::factor(
                    self.step_s,
                    slow.time_constant_s(rotors.motor_time_constant_s, running),
                )
            }),
            None => self.motors.spin(commands, self.alpha),
        }
        let (thrust_n, mut torque_nm) = self.motors.wrench();
        let in_plane_mps = Vec3::new(air_mps.x, air_mps.y, 0.0);
        let drag_n = in_plane_mps * (self.drag_per_thrust_n_per_mps * thrust_n);
        let edgewise_mps = in_plane_mps.norm();
        if let Some(pitch) = self.rotors.edgewise_pitch {
            torque_nm.y += pitch.moment_nm(thrust_n, air_mps.xy());
        }
        let gained_n: f32 = self
            .motors
            .thrusts_n()
            .iter()
            .map(|&each_n| each_n * edgewise_gain(each_n, edgewise_mps, self.rotors.disc_area_m2))
            .sum();
        (
            Vec3::new(0.0, 0.0, -thrust_n - gained_n) - drag_n,
            torque_nm,
        )
    }
}

/// The share of `thrust_n`, one rotor's in still air, that a disc of `disc_area_m2` adds to it at
/// the same power in air crossing it at `edgewise_mps`; 0 without a disc area or thrust.
///
/// Glauert's momentum theory: a disc lifting `T` in edgewise air `V` pulls air down at `v`, with
/// `v² = (√(V⁴ + 4 (T / 2ρA)²) − V²) / 2`. The power `T · v` stays the still-air rotor's, so `T`
/// rises as `v` falls.
fn edgewise_gain(thrust_n: f32, edgewise_mps: f32, disc_area_m2: f32) -> f32 {
    /// The averaged fixed point settles to `f32` precision within these.
    const ITERATIONS: usize = 24;
    if disc_area_m2 <= 0.0 || thrust_n <= 0.0 {
        return 0.0;
    }
    // In f64: a rotor spinning down passes thrusts whose squares `f32` can't hold.
    let edgewise2 = f64::from(edgewise_mps * edgewise_mps);
    // Still air's `v²`.
    let still2 = f64::from(thrust_n) / f64::from(2.0 * AIR_DENSITY_KGPM3 * disc_area_m2);
    let mut lift_ratio = 1.0;
    for _ in 0..ITERATIONS {
        let loaded2 = lift_ratio * still2;
        // The same `v²` with the difference of two near-equal terms divided out, so it stays above
        // 0 on a rotor that hardly lifts.
        let down2 = 2.0 * loaded2 * loaded2
            / (libm::sqrt(edgewise2 * edgewise2 + 4.0 * loaded2 * loaded2) + edgewise2);
        lift_ratio = 0.5 * (lift_ratio + libm::sqrt(still2 / down2));
    }
    (lift_ratio - 1.0) as f32
}

/// A fixed wing's physics: the motors (after their delay) and surfaces through their lags,
/// thrust along body `x`, and the aerodynamics, with the surfaces in the props' wash when [`Rotors::wash`] says so
/// and lift rotors along body `−z` when [`Rotors::lift`] has them.
#[derive(Debug, Clone)]
pub(crate) struct FixedWing {
    model: FixedWingModel,
    rotors: Rotors,
    /// The attitude resting on the ground, relative to level ([`Ground::rest`]).
    rest: UnitQuaternion<f32>,
    /// The motors along body `x`.
    motors: Motors,
    /// Commands for the motors along body `x`, waiting out the model's `motor_delay_s`.
    motor_commands: DelayLine,
    /// The motor commands last queued on `motor_commands`.
    queued_motors: [f32; ActuatorCommand::SLOTS],
    lift: Option<LiftGroup>,
    surfaces: Surfaces,
    /// The motor and servo lags' step factors for the current step length.
    motor_alpha: f32,
    servo_alpha: f32,
    /// The current step length, in s.
    step_s: f32,
    /// Time over the steps run, in s: the motor delay's clock.
    time_s: f64,
    /// Thrust, lift rotors', and aerodynamic force over the last step, on the body axes, in N.
    force_n: Vec3,
    /// The aerodynamics over the last step.
    aero: Aero,
}

impl FixedWing {
    /// `model`'s physics, its motors and surfaces driven by `mixer`'s rows and placed by
    /// `rotors`, resting on the ground at `rest`. `model` must be valid.
    pub(crate) fn new<const N: usize>(
        model: FixedWingModel,
        mixer: &TableMixer<N>,
        rotors: Rotors,
        rest: UnitQuaternion<f32>,
    ) -> Self {
        let (motors, lift) = match rotors.lift {
            Some(lift) => (
                Motors::single(lift.pusher_slot, model.max_thrust_n, model.thrust_exponent),
                Some(LiftGroup::new(mixer, &lift)),
            ),
            None => {
                // Each motor's thrust is along body `x`, so a roll or pitch factor turns
                // nothing, and prop drag torque isn't modeled: a yaw factor acts through the
                // motor's arm.
                let layout = MotorLayout {
                    moment_arm_m: 0.0,
                    yaw_torque_per_thrust_m: rotors.motor_arm_m,
                    max_thrust_n: model.max_thrust_n,
                    thrust_exponent: model.thrust_exponent,
                };
                (Motors::new(mixer.rows(), &layout), None)
            }
        };
        FixedWing {
            motors,
            motor_commands: DelayLine::new(model.motor_delay_s),
            queued_motors: [0.0; ActuatorCommand::SLOTS],
            lift,
            surfaces: Surfaces::new(mixer.rows()),
            model,
            rotors,
            rest,
            motor_alpha: 0.0,
            servo_alpha: 0.0,
            step_s: 0.0,
            time_s: 0.0,
            force_n: Vec3::zeros(),
            aero: Aero::default(),
        }
    }

    /// Scales each motor's thrust (mismatched motors).
    pub(crate) fn set_thrust_scale(&mut self, thrust_scale: [f32; ActuatorCommand::SLOTS]) {
        self.motors.set_thrust_scale(thrust_scale);
        if let Some(lift) = &mut self.lift {
            lift.motors.set_thrust_scale(thrust_scale);
        }
    }

    /// Each lift rotor's thrust, in N, by motor slot; all zero without lift rotors.
    pub(crate) fn lift_thrusts_n(&self) -> [f32; ActuatorCommand::SLOTS] {
        self.lift
            .as_ref()
            .map_or([0.0; ActuatorCommand::SLOTS], |lift| {
                lift.motors.thrusts_n()
            })
    }

    /// The commands the motors along body `x` run on this step: `command`'s, `motor_delay_s`
    /// late. Commands change once a tick, so only a change is queued, which keeps the line
    /// short at any step length; compared bit for bit, so a NaN command is one change, not one
    /// each step.
    fn delayed_motors(&mut self, command: &ActuatorCommand) -> [f32; ActuatorCommand::SLOTS] {
        let changed = command
            .motors
            .iter()
            .zip(&self.queued_motors)
            .any(|(new, queued)| new.to_bits() != queued.to_bits());
        if changed {
            self.queued_motors = command.motors;
            self.motor_commands.push(self.time_s, *command);
        }
        self.motor_commands.due_at(self.time_s).motors
    }

    /// The aerodynamics over the last step.
    pub(crate) fn aero(&self) -> &Aero {
        &self.aero
    }
}

impl Dynamics for FixedWing {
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
            rest: self.rest,
        }
    }

    fn max_step_s(&self) -> f32 {
        self.model.max_step_s
    }

    fn begin(&mut self, h: f32) {
        self.step_s = h;
        self.motor_alpha = lag::factor(h, self.model.motor_time_constant_s);
        self.servo_alpha = lag::factor(h, self.model.servo_time_constant_s);
        if let Some(lift) = &mut self.lift {
            lift.alpha = lag::factor(h, lift.rotors.motor_time_constant_s);
            lift.step_s = h;
        }
    }

    fn loads(&mut self, command: &ActuatorCommand, body: &Body, wind_ned_mps: Vec3) -> Loads {
        let motor_command = self.delayed_motors(command);
        self.motors.spin(&motor_command, self.motor_alpha);
        self.surfaces.move_to(&command.servos, self.servo_alpha);
        let air_mps = body
            .attitude
            .inverse_transform_vector(&body.air_relative_velocity_ned_mps(wind_ned_mps));
        let (thrust_n, motor_torque_nm) = self
            .motors
            .wrench_with(|share| self.model.falloff_share(share, air_mps.x));
        let thrust_line_nm = Vec3::new(0.0, thrust_n * self.model.thrust_line_below_cg_m, 0.0);
        // The thrust axis is body `x`.
        let wash = self
            .rotors
            .wash
            .map_or(Wash::default(), |wash| wash.wash(thrust_n, air_mps.x));
        self.aero = aero::wrench(
            &self.model,
            air_mps,
            body.angular_velocity_radps,
            self.surfaces.deflection_rad(&self.model.max_deflection_rad),
            wash,
        );
        let (lift_force_n, lift_torque_nm) = self
            .lift
            .as_mut()
            .map_or((Vec3::zeros(), Vec3::zeros()), |lift| {
                lift.wrench(&command.motors, air_mps)
            });
        let torque_nm = self.aero.torque_nm + motor_torque_nm + thrust_line_nm + lift_torque_nm;
        let belly = self.rotors.belly.loads(
            self.model.mass_kg,
            self.model.inertia_kgm2.y,
            torque_nm.y,
            BellyAir {
                belly_mps: air_mps.z,
                pitch_rate_radps: body.angular_velocity_radps.y,
                wash_share: self.aero.wash_share,
                wash_kept: wash.kept_share,
            },
        );
        let torque_nm = torque_nm + Vec3::new(0.0, belly.pitch_nm, 0.0);
        self.force_n = self.aero.force_n + Vec3::new(thrust_n, 0.0, belly.force_n) + lift_force_n;
        self.time_s += f64::from(self.step_s);
        Loads {
            force_ned_n: body.attitude * self.force_n,
            torque_nm,
            damping_nm: Vec3::zeros(),
        }
    }

    fn lift_n(&self, body: &Body) -> f32 {
        -(body.attitude * self.force_n).z
    }
}
