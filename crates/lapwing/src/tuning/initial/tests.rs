use approx::assert_relative_eq;
use assert2::check;

use super::*;

/// ArduPilot's ring model: 3 kg on a 0.35 m diagonal (its default frame).
#[test]
fn ring_inertia_puts_half_the_mass_on_the_motor_ring() {
    let inertia_kgm2 = ring_inertia_kgm2(3.0, 0.35);
    assert_relative_eq!(inertia_kgm2.x, 3.0 * 0.25 * 0.175 * 0.175);
    check!(inertia_kgm2.x == inertia_kgm2.y);
    assert_relative_eq!(inertia_kgm2.z, 2.0 * inertia_kgm2.x);
}

#[test]
fn x_moment_arm_is_half_the_diagonal_at_45_degrees() {
    // A 250 mm diagonal: 125 mm arms, 88.4 mm from each axis.
    assert_relative_eq!(x_moment_arm_m(0.25), 0.088_388_35, max_relative = 1e-6);
}

/// The setpoint, through the thrust curve, the thrust factor, and the motor's curve, gives the
/// thrust asked for: (motor thrust exponent, thrust factor, thrust curve exponent).
#[test]
fn thrust_setpoint_runs_the_motor_at_the_thrust() {
    let rows = [
        (2.0, 0.9, 0.5),
        (1.5, 0.9, 1.0 / 1.5),
        (2.0 / 3.0, 0.8, 1.5),
        (1.85, 1.0, 1.0),
    ];
    for (thrust_exponent, thrust_factor, curve_exponent) in rows {
        let setpoint =
            thrust_setpoint_for(2.0, 5.0, thrust_factor, thrust_exponent, curve_exponent);
        let command = libm::powf(setpoint, curve_exponent) * thrust_factor;
        let thrust_n = 5.0 * libm::powf(command, thrust_exponent);
        assert_relative_eq!(thrust_n, 2.0, max_relative = 1e-5);
    }
}
