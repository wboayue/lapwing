//! The copter thrust curve (#360): `quad_x`'s square-root curve undoes its props' thrust going
//! as the motor command squared, so thrust is linear in the setpoint, and the altitude loop
//! answers a step the same way whatever the vehicle hovers at.

mod common;

use assert2::check;
use lapwing::mixers::MixerConfig;
use lapwing::{AbsoluteAttitudeCommand, ControlInput, GRAVITY};
use lapwing_sim::airframes::{self, Airframe};

use common::{Plant, ThenFly, fly, hover_at, waypoint};

/// Height the vehicles hover at before an input, in m.
const HOVER_M: f32 = 10.0;

/// Seconds to take off and settle on [`HOVER_M`]: the 10 m climb and the integral's trim.
const SETTLE_S: f32 = 25.0;

/// `quad_x` at `thrust_to_weight`, its hover thrust worked out for it: the linear setpoint whose
/// motor command, through the stabilizer's curve and the mixer's default thrust factor, carries
/// the weight on the model's quadratic motors.
fn quad_x_at(thrust_to_weight: f32) -> Airframe {
    let mut airframe = airframes::quad_x();
    let model = &mut airframe.model;
    model.max_thrust_n = model.mass_kg * GRAVITY * thrust_to_weight / 4.0;
    let motor_command = libm::sqrtf(1.0 / thrust_to_weight);
    let curved = motor_command / MixerConfig::default().thrust_factor;
    airframe.guidance.altitude.hover_thrust =
        libm::powf(curved, 1.0 / airframe.stabilizer.thrust_curve_exponent);
    airframe
}

/// `airframe` settled on [`HOVER_M`], then flying `input`.
fn flight(airframe: Airframe, input: ControlInput) -> common::SimLoop<ThenFly> {
    let commander = ThenFly {
        hover: hover_at(HOVER_M),
        elapsed_s: 0.0,
        after_s: SETTLE_S,
        input: Some(input),
    };
    let mut flight_loop = common::sim_loop_with(&Plant::clean(airframe), commander);
    fly(&mut flight_loop, SETTLE_S, |_, _| {});
    flight_loop
}

/// How far a thrust step's vertical acceleration may miss the setpoint's share of g, as a share
/// of it: the rows land 0.6–0.8% short (drag taken out, #360). On the squared curve thrust goes
/// as the setpoint⁴, and the rows miss by 2× to 6× (a step of 0.1: (1.1⁴ − 1) / 0.1 = 4.6).
const LINEARITY_TOLERANCE: f32 = 0.02;

/// Seconds after a thrust step its acceleration is read: past the motors' 30 ms lag (five time
/// constants), before speed builds much drag.
const ACCEL_READ_S: f32 = 0.15;

/// A step of the thrust setpoint by a share of hover moves the vehicle by that share of g,
/// down as up, at any hover thrust.
#[test]
fn thrust_is_linear_in_the_setpoint() {
    // (thrust-to-weight, step as a share of hover thrust)
    let cases = [
        (2.4, 0.3),
        (2.4, 0.1),
        (2.4, -0.2),
        (2.4, -0.5),
        (1.5, 0.15),
        (1.5, -0.5),
        (4.0, 0.3),
        (4.0, -0.5),
    ];
    for (thrust_to_weight, step) in cases {
        let airframe = quad_x_at(thrust_to_weight);
        let hover_thrust = airframe.guidance.altitude.hover_thrust;
        let input = ControlInput::AbsoluteAttitude(AbsoluteAttitudeCommand {
            roll_rad: 0.0,
            pitch_rad: 0.0,
            heading_rad: 0.0,
            thrust: hover_thrust * (1.0 + step),
        });
        let mut flight_loop = flight(airframe, input);
        fly(&mut flight_loop, ACCEL_READ_S, |_, _| {});
        let state = flight_loop.state();
        // Up positive; the model's linear drag on the climb rate taken out.
        let drag_mps2 =
            airframe.model.drag_n_per_mps * state.velocity_mps.z / airframe.model.mass_kg;
        let thrust_accel_mps2 = state.acceleration_mps2.z + drag_mps2;
        let share = thrust_accel_mps2 / (step * GRAVITY);
        check!(
            (share - 1.0).abs() < LINEARITY_TOLERANCE,
            "T/W {thrust_to_weight}, step {step}: {thrust_accel_mps2} m/s² is {share}× the setpoint's"
        );
    }
}

/// An altitude step's response: how far it passes the target and when it settles.
#[derive(Debug, Clone, Copy)]
struct StepResponse {
    /// Furthest past the target, in m.
    overshoot_m: f32,
    /// Seconds until the vehicle stays within [`SETTLED_M`] of the target.
    settle_s: f32,
}

/// How close to the target a step counts as settled, in m.
const SETTLED_M: f32 = 0.05;

/// Height of an altitude step, in m: the altitude loop's first ask, P 6 × 0.75 = 4.5 m/s², stays
/// within what the heavier quad's headroom gives (6.1 m/s² at thrust-to-weight 2), so neither
/// clips.
const STEP_M: f32 = 0.75;

/// Seconds an altitude step is flown and read.
const STEP_S: f32 = 30.0;

/// `airframe` settled on [`HOVER_M`], then sent to `to_m`.
fn altitude_step(airframe: Airframe, to_m: f32) -> StepResponse {
    let mut flight_loop = flight(airframe, ControlInput::Waypoint(waypoint(0.0, 0.0, to_m)));
    let direction = (to_m - HOVER_M).signum();
    let mut response = StepResponse {
        overshoot_m: 0.0,
        settle_s: 0.0,
    };
    fly(&mut flight_loop, STEP_S, |flight_loop, t| {
        let altitude_m = flight_loop.state().position_m.z;
        let past_m = (altitude_m - to_m) * direction;
        response.overshoot_m = response.overshoot_m.max(past_m);
        if (altitude_m - to_m).abs() > SETTLED_M {
            response.settle_s = t;
        }
    });
    response
}

/// How far two hover thrusts' step responses may differ: overshoot, in m, and settling, in s.
/// Measured at most 0.0005 m and 0.008 s apart (#360); on the squared curve the climb's are
/// 0.003 m and 0.23 s apart, the heavier quad running out of headroom.
const SAME_OVERSHOOT_M: f32 = 0.01;
const SAME_SETTLE_S: f32 = 0.2;

/// A climb and a descent of [`STEP_M`] overshoot and settle alike on a quad hovering at motor
/// 0.71 (thrust-to-weight 2) and one hovering at 0.50 (4).
#[test]
fn altitude_steps_answer_alike_at_any_hover_thrust() {
    for to_m in [HOVER_M + STEP_M, HOVER_M - STEP_M] {
        let heavy = altitude_step(quad_x_at(2.0), to_m);
        let light = altitude_step(quad_x_at(4.0), to_m);
        check!(
            (heavy.overshoot_m - light.overshoot_m).abs() < SAME_OVERSHOOT_M
                && (heavy.settle_s - light.settle_s).abs() < SAME_SETTLE_S,
            "to {to_m} m: heavy {heavy:?}, light {light:?}"
        );
    }
}
