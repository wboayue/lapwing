//! A copter's physics from the measurements a builder can take on the bench: its inertia when
//! none is measured, its motors' distance from the roll and pitch axes, and the thrust setpoint
//! that runs its motors at a given thrust.

use crate::Vec3;

#[cfg(test)]
mod tests;

/// Principal inertia (roll, pitch, yaw) of a quad with half its mass on a ring through the
/// motors, in kg·m²: ArduPilot SITL's model when a frame gives none
/// (`libraries/SITL/SIM_Frame.cpp`'s `Frame::update_parameters`). `diagonal_m` is the motor to
/// motor distance across the frame.
///
/// # Examples
///
/// ```
/// use lapwing::tuning::initial::ring_inertia_kgm2;
///
/// // 3 kg on a 0.35 m diagonal: 0.75 kg at 0.175 m, half the mass on the ring's two axes.
/// let inertia_kgm2 = ring_inertia_kgm2(3.0, 0.35);
/// assert!((inertia_kgm2.x - 3.0 * 0.25 * 0.175 * 0.175).abs() < 1e-7);
/// assert_eq!(inertia_kgm2.z, 2.0 * inertia_kgm2.x);
/// ```
pub fn ring_inertia_kgm2(mass_kg: f32, diagonal_m: f32) -> Vec3 {
    let radius_m = diagonal_m / 2.0;
    let roll_kgm2 = mass_kg * 0.25 * radius_m * radius_m;
    Vec3::new(roll_kgm2, roll_kgm2, 2.0 * roll_kgm2)
}

/// Distance from the roll or pitch axis to each motor of an X quad whose motors are
/// `diagonal_m` apart across the diagonal, in m: the arm (half the diagonal) at 45° to each
/// axis.
///
/// # Examples
///
/// ```
/// use lapwing::tuning::initial::x_moment_arm_m;
///
/// // A 250 mm diagonal: 125 mm arms, 88.4 mm from each axis.
/// assert!((x_moment_arm_m(0.25) - 0.088_388_35).abs() < 1e-7);
/// ```
pub fn x_moment_arm_m(diagonal_m: f32) -> f32 {
    diagonal_m / 2.0 * core::f32::consts::FRAC_1_SQRT_2
}

/// The linear thrust setpoint that runs each motor at `motor_n` of `max_thrust_n`: it undoes
/// the motor's `max_thrust_n · command^thrust_exponent`, the `thrust_factor` the mixer scales
/// the motor by (1 for a pusher), and the stabilizer's `thrust_curve_exponent`.
///
/// # Examples
///
/// ```
/// use lapwing::tuning::initial::thrust_setpoint_for;
///
/// // A quarter of full thrust on a prop (command²) is half the command; through a 0.9 thrust
/// // factor and a square-root thrust curve, the setpoint is (0.5 / 0.9)².
/// let setpoint = thrust_setpoint_for(1.5, 6.0, 0.9, 2.0, 0.5);
/// assert!((setpoint - (0.5f32 / 0.9).powi(2)).abs() < 1e-6);
/// ```
pub fn thrust_setpoint_for(
    motor_n: f32,
    max_thrust_n: f32,
    thrust_factor: f32,
    thrust_exponent: f32,
    thrust_curve_exponent: f32,
) -> f32 {
    let fraction = motor_n / max_thrust_n;
    // A square root exactly when quadratic, so quadratic motors keep their values.
    let motor_command = if thrust_exponent == 2.0 {
        libm::sqrtf(fraction)
    } else {
        libm::powf(fraction, 1.0 / thrust_exponent)
    };
    libm::powf(motor_command / thrust_factor, 1.0 / thrust_curve_exponent)
}

/// Meters in an inch: props are sold by the inch.
pub const METERS_PER_INCH: f32 = 0.0254;
