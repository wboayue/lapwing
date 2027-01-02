//! Simulated airframes: physics paired with the mixer and flight-controller configs that fly
//! them.

use core::f32::consts::FRAC_PI_4;

use lapwing::GRAVITY;
use lapwing::controllers::{
    AltitudeControllerConfig, AttitudeControllerConfig, BodyRateControllerConfig, Gains,
    LateralControllerConfig, RATE_I_PER_P, YawControllerConfig,
};
use lapwing::guidance::copter::CopterGuidanceConfig;
use lapwing::mixers::{MixerConfig, Slot, TableMixer};
use lapwing::stabilizers::copter::CopterStabilizerConfig;
use lapwing::tuning::initial::{METERS_PER_INCH, thrust_setpoint_for, x_moment_arm_m};
use lapwing::{Vec2, Vec3};

use crate::contact::ContactPoints;
use crate::model::MultirotorModel;
use crate::motors::QUADRATIC;

mod alia;
mod explora;
mod plane;
mod quadplane;
mod tailsitter;
#[cfg(test)]
mod tests;

pub use alia::{alia250, alia250_back_transition};
pub use explora::explora;
pub use plane::{PlaneAirframe, plane};
pub use quadplane::{QuadPlaneAirframe, quadplane};
pub use tailsitter::{TailsitterAirframe, tailsitter};

/// A simulated multirotor: its physics, the mixer that lays out its motors, and the guidance
/// and stabilizer configs tuned for it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Airframe {
    /// Physical parameters.
    pub model: MultirotorModel,
    /// The mixer; [`SimCopter`](crate::SimCopter) takes the motor layout from its rows.
    pub mixer: TableMixer<4>,
    /// Guidance (position-loop) configuration.
    pub guidance: CopterGuidanceConfig,
    /// Stabilizer configuration.
    pub stabilizer: CopterStabilizerConfig,
    /// Prop diameter, in m: data for what is worked out from prop size (core's
    /// `tuning::initial`), not physics the sim flies.
    pub prop_diameter_m: f32,
}

/// A 1 kg X quad, 250 mm motor to motor, thrust-to-weight about 2.4: roughly a 5-inch
/// freestyle quad with a camera, chosen to be plausible, not to match a real one.
///
/// Roll and pitch rate and angle gains are a sim autotune's step search (#347); yaw rate and
/// heading are hand-tuned on the sim's step responses
/// (`tests/step_response.rs`). Guidance uses the core defaults but for 4× core's altitude gains,
/// with the hover thrust worked out from the model rather than measured.
///
/// # Examples
///
/// ```
/// use lapwing::FlightLoop;
/// use lapwing::guidance::copter::CopterGuidance;
/// use lapwing::stabilizers::copter::CopterStabilizer;
/// use lapwing::testing::{ConstantCommander, RecordingTelemetry};
/// use lapwing_sim::{SimCopter, airframes};
///
/// let airframe = airframes::quad_x();
/// let vehicle = SimCopter::new(airframe.model, &airframe.mixer).expect("valid airframe");
/// let flight_loop = FlightLoop::new(
///     ConstantCommander::default(),
///     vehicle,
///     CopterGuidance::new(airframe.guidance),
///     CopterStabilizer::new(airframe.stabilizer),
///     airframe.mixer,
///     RecordingTelemetry::<16>::new(),
/// );
/// ```
pub fn quad_x() -> Airframe {
    let model = MultirotorModel {
        mass_kg: 1.0,
        inertia_kgm2: Vec3::new(0.01, 0.01, 0.018),
        // 250 mm motor to motor on the diagonal.
        moment_arm_m: x_moment_arm_m(0.25),
        max_thrust_n: 6.0,
        thrust_exponent: QUADRATIC,
        motor_time_constant_s: 0.03,
        yaw_torque_per_thrust_m: 0.016,
        drag_n_per_mps: 0.3,
        drag_center_height_m: 0.0,
        angular_damping_nm_per_radps: Vec3::new(0.002, 0.002, 0.004),
        ground_friction: 0.5,
        ground_contact: None,
        max_step_s: 0.001,
    };
    build(
        model,
        5.0 * METERS_PER_INCH,
        Tune {
            // Sim autotune from core's defaults (#373); from rate P × 0.3 to × 3 alike.
            roll_rate: rate_gains(2.70, 0.0567),
            pitch_rate: rate_gains(2.70, 0.0567),
            angle_p: 9.0,
            yaw_rate_p: YAW_RATE_P,
            heading_p: HEADING_P,
        },
    )
}

/// A 3 kg X quad, 350 mm motor to motor, thrust-to-weight 2: ArduPilot SITL's default
/// multicopter (`libraries/SITL/SIM_Frame.cpp`, `Frame` params `MASS` and `DIAG_SZ`), heavier
/// and slower to turn than [`quad_x`].
///
/// Inertia follows ArduPilot's ring model: half the mass on the motor ring
/// (`Frame::update_parameters`). The rest isn't in ArduPilot's model and is chosen:
/// thrust-to-weight 2 at the low end of what flies well (ArduPilot's own hover throttle maps
/// through a PWM curve that isn't comparable to the sim's `command²`), 50 ms motor lag for
/// larger props, and drag, damping, and yaw torque scaled from `quad_x`. Gains come from the
/// sim autotune like `quad_x`'s.
pub fn heavy_quad() -> Airframe {
    const MASS_KG: f32 = 3.0;
    const DIAGONAL_M: f32 = 0.35;
    let model = MultirotorModel {
        mass_kg: MASS_KG,
        inertia_kgm2: ring_inertia_kgm2(MASS_KG, DIAGONAL_M),
        moment_arm_m: x_moment_arm_m(DIAGONAL_M),
        max_thrust_n: max_thrust_n(MASS_KG, 2.0),
        thrust_exponent: QUADRATIC,
        motor_time_constant_s: 0.05,
        // Prop drag torque per thrust grows with prop diameter: about 7-inch props against
        // `quad_x`'s 5-inch.
        yaw_torque_per_thrust_m: 0.022,
        // Frontal area goes with the diagonal squared.
        drag_n_per_mps: 0.6,
        drag_center_height_m: 0.0,
        // `quad_x`'s scaled by mass × moment arm (about 4.2).
        angular_damping_nm_per_radps: Vec3::new(0.0084, 0.0084, 0.0168),
        ground_friction: 0.5,
        ground_contact: None,
        max_step_s: 0.001,
    };
    build(
        model,
        7.0 * METERS_PER_INCH,
        Tune {
            // Sim autotune from core's defaults (#373).
            roll_rate: rate_gains(2.47, 0.0559),
            pitch_rate: rate_gains(2.47, 0.0559),
            angle_p: 8.54,
            // `quad_x`'s: they hold heading in a hover; the autotune doesn't tune them.
            yaw_rate_p: YAW_RATE_P,
            heading_p: HEADING_P,
        },
    )
}

/// A 0.8 kg X quad, 250 mm motor to motor, thrust-to-weight 8: ArduPilot SITL's 5-inch
/// freestyle model (`Tools/autotest/models/freestyle.json`, mass and diagonal), lighter and
/// far stronger than [`quad_x`].
///
/// Inertia follows ArduPilot's ring model: half the mass on the motor ring
/// (`Frame::update_parameters`). The rest is chosen: thrust-to-weight 8, typical of a freestyle
/// build (the model's hover throttle maps through a PWM curve that isn't comparable to the
/// sim's `command²`), 15 ms motor lag for small high-kV motors, and drag, damping, and yaw
/// torque from `quad_x`, the same size. Gains come from the sim autotune like `quad_x`'s.
///
/// The gyro low-pass is at [`RACER_GYRO_CUTOFF_HZ`] rather than core's 40 Hz default.
pub fn racer() -> Airframe {
    const MASS_KG: f32 = 0.8;
    const DIAGONAL_M: f32 = 0.25;
    let model = MultirotorModel {
        mass_kg: MASS_KG,
        inertia_kgm2: ring_inertia_kgm2(MASS_KG, DIAGONAL_M),
        moment_arm_m: x_moment_arm_m(DIAGONAL_M),
        max_thrust_n: max_thrust_n(MASS_KG, 8.0),
        thrust_exponent: QUADRATIC,
        motor_time_constant_s: 0.015,
        yaw_torque_per_thrust_m: 0.016,
        drag_n_per_mps: 0.3,
        drag_center_height_m: 0.0,
        // `quad_x`'s scaled by mass (same moment arm).
        angular_damping_nm_per_radps: Vec3::new(0.0016, 0.0016, 0.0032),
        ground_friction: 0.5,
        ground_contact: None,
        max_step_s: 0.001,
    };
    let mut airframe = build(
        model,
        5.0 * METERS_PER_INCH,
        Tune {
            // Sim autotune from core's defaults at RACER_GYRO_CUTOFF_HZ (#552).
            roll_rate: rate_gains(1.162, 0.00998),
            pitch_rate: rate_gains(1.162, 0.00998),
            angle_p: 9.0,
            // `quad_x`'s: they hold heading in a hover; the autotune doesn't tune them.
            yaw_rate_p: YAW_RATE_P,
            heading_p: HEADING_P,
        },
    );
    airframe.stabilizer.gyro_cutoff_hz = RACER_GYRO_CUTOFF_HZ;
    airframe
}

/// [`racer`]'s gyro low-pass cutoff, in Hz: what Mission Planner's initial parameters set
/// for 5-inch props (`ConfigInitialParams`, `INS_GYRO_FILTER` from prop size). Lower: more of
/// the rate loop's lag is the filter's, and the design search's rate loop rises 40% slower
/// than the fastest P/D pair at 40 Hz. Higher: less lag, more gyro noise in the moments; at
/// 80 Hz the noise row's autotune runs 388 s, past its 350 s budget (#552).
pub const RACER_GYRO_CUTOFF_HZ: f32 = 75.0;

/// RealFlight's QuadCopterX, its physics fitted to its recorded falls (#892), flown on the
/// configs `lapwing-sitl-realflight`'s `airframes::quadcopter_x` flies it on in RealFlight.
///
/// The model comes from [`quadcopterx-fall-rights`]: mass and geometry from the `.RFX`, the
/// rest fitted to nine RealFlight runs that roll at 170 and 360°/s, stop the roll's rate
/// stream, and fall while the hold rights the vehicle. What sets it apart from [`quad_x`] is
/// the drag's center 5.2 cm above the center of mass (from the fitted 2.04 rad/s² of roll per
/// m/s of air along body y): a vehicle falling tilted is turned upright by the air, so a hold
/// taking over upside down after a 170°/s roll loses 11–12 m, as RealFlight's did (10–12 m),
/// where a drag through the center of mass loses 18–20 m.
///
/// - **Mass:** 1.67 kg, the `.RFX` parts' weights.
/// - **Moment arm:** 0.154 m, the `.RFX` prop hubs' distance from the roll and pitch axes
///   (8-inch props on a 435 mm diagonal).
/// - **Thrust:** `max_thrust_n · command^1.85`
///   ([`quadcopterx-thrust`](https://github.com/wboayue/lapwing/blob/main/docs/findings/quadcopterx-thrust.md)),
///   thrust-to-weight 2.57 at full command (fitted in flight).
/// - **Roll inertia:** what gives the fitted roll acceleration per unit of motor differential
///   on that arm and thrust. Pitch takes the same: the rolls barely excite it, so it isn't
///   fitted. Yaw takes twice it (ArduPilot's ring model's ratio).
/// - **Motor lag, rotational damping, drag, drag center:** fitted. The drag center holds
///   across the runs kept; the motor lag doesn't (26 ms with the three slow runs, 15 ms
///   without).
/// - **Yaw torque per thrust:** `quad_x`'s scaled by prop diameter (8-inch against 5), not
///   measured.
///
/// RealFlight's yaw trim (a steady yaw moment RealFlight's model needs in a hover) is left
/// out: the sim has no such moment, and `tests/common/yaw.rs` adds one where a test needs it.
///
/// Not in [`all`]: its gains are RealFlight's hand tune, not the sim autotune's, so the
/// sim-autotune bands the tests over [`all`] hold don't apply to it.
///
/// [`quadcopterx-fall-rights`]: https://github.com/wboayue/lapwing/blob/main/docs/findings/quadcopterx-fall-rights.md
///
/// # Examples
///
/// ```
/// use lapwing_sim::{SimCopter, airframes};
///
/// let airframe = airframes::quadcopter_x();
/// assert!(airframe.model.drag_center_height_m > 0.0);
/// let vehicle = SimCopter::new(airframe.model, &airframe.mixer).expect("valid airframe");
/// ```
pub fn quadcopter_x() -> Airframe {
    const MASS_KG: f32 = QUADCOPTER_X_MASS_KG;
    const MOMENT_ARM_M: f32 = QUADCOPTER_X_MOMENT_ARM_M;
    let max_thrust_n = max_thrust_n(MASS_KG, QUADCOPTER_X_THRUST_TO_WEIGHT);
    // Roll acceleration = moment arm · max thrust · differential / inertia.
    let roll_inertia_kgm2 = MOMENT_ARM_M * max_thrust_n / QUADCOPTER_X_ROLL_RADPS2_PER_DIFFERENTIAL;
    let inertia_kgm2 = Vec3::new(
        roll_inertia_kgm2,
        roll_inertia_kgm2,
        2.0 * roll_inertia_kgm2,
    );
    let drag_n_per_mps = QUADCOPTER_X_DRAG_PER_S * MASS_KG;
    // Roll acceleration per m/s of air along body y = height · drag / inertia.
    let drag_center_height_m =
        QUADCOPTER_X_ROLL_RADPS2_PER_MPS * roll_inertia_kgm2 / drag_n_per_mps;
    let model = MultirotorModel {
        mass_kg: MASS_KG,
        inertia_kgm2,
        moment_arm_m: MOMENT_ARM_M,
        max_thrust_n,
        thrust_exponent: QUADCOPTER_X_THRUST_EXPONENT,
        motor_time_constant_s: QUADCOPTER_X_MOTOR_TIME_CONSTANT_S,
        yaw_torque_per_thrust_m: 0.016 * 8.0 / 5.0,
        drag_n_per_mps,
        drag_center_height_m,
        angular_damping_nm_per_radps: inertia_kgm2 * QUADCOPTER_X_RATE_DAMPING_PER_S,
        ground_friction: 0.5,
        ground_contact: None,
        max_step_s: 0.001,
    };
    // The configs below are `lapwing-sitl-realflight`'s `airframes::quadcopter_x` (this crate
    // can't depend on it), but for its yaw trim; that function holds their evidence.
    let rate_roll_pitch = Gains {
        p: 0.5,
        i: 0.2,
        d: 0.004,
    };
    let attitude_roll_pitch = Gains {
        p: 3.0,
        i: 0.0,
        d: 0.1,
    };
    let defaults = CopterStabilizerConfig::default();
    let stabilizer = CopterStabilizerConfig {
        body_rate: BodyRateControllerConfig {
            roll_gains: rate_roll_pitch,
            pitch_gains: rate_roll_pitch,
            yaw_gains: Gains {
                p: 1.1532,
                i: 0.3460,
                d: 0.0,
            },
            ..defaults.body_rate
        },
        attitude: AttitudeControllerConfig {
            roll_gains: attitude_roll_pitch,
            pitch_gains: attitude_roll_pitch,
            max_integral: 100.0,
            max_angles_rad: Vec2::repeat(FRAC_PI_4),
            max_rate_radps: Vec2::repeat(3.0),
            ..defaults.attitude
        },
        ..defaults
    };
    let guidance = CopterGuidanceConfig {
        altitude: AltitudeControllerConfig {
            hover_thrust: 0.453,
            gains: ALTITUDE_GAINS,
            ..CopterGuidanceConfig::default().altitude
        },
        ..CopterGuidanceConfig::default()
    };
    Airframe {
        model,
        mixer: TableMixer::quad_x(),
        guidance,
        stabilizer,
        prop_diameter_m: 8.0 * METERS_PER_INCH,
    }
}

/// [`quadcopter_x`]'s mass, in kg: the `.RFX` parts' weights.
const QUADCOPTER_X_MASS_KG: f32 = 1.67;

/// [`quadcopter_x`]'s moment arm, in m: the `.RFX` prop hubs' distance from the roll and pitch
/// axes.
const QUADCOPTER_X_MOMENT_ARM_M: f32 = 0.154;

/// [`quadcopter_x`]'s thrust-to-weight at full command: the fit of its falls' vertical
/// acceleration to `command^1.85` thrust (#892), below the 2.79 its liftoff windows read
/// (#360) because thrust falls with climb and the fit spans climbs and falls ([finding]).
///
/// [finding]: https://github.com/wboayue/lapwing/blob/main/docs/findings/quadcopterx-fall-rights.md
const QUADCOPTER_X_THRUST_TO_WEIGHT: f32 = 2.57;

/// How [`quadcopter_x`]'s thrust grows with the command
/// ([`quadcopterx-thrust`](https://github.com/wboayue/lapwing/blob/main/docs/findings/quadcopterx-thrust.md)).
const QUADCOPTER_X_THRUST_EXPONENT: f32 = 1.85;

/// [`quadcopter_x`]'s roll acceleration per unit of motor differential (the sum over the
/// motors of `± command^1.85` by their roll factor), in rad/s², fitted (#892).
const QUADCOPTER_X_ROLL_RADPS2_PER_DIFFERENTIAL: f32 = 66.5;

/// [`quadcopter_x`]'s motor lag, in s, fitted (#892).
const QUADCOPTER_X_MOTOR_TIME_CONSTANT_S: f32 = 0.015;

/// [`quadcopter_x`]'s rotational damping, the body rate's decay per second, fitted (#892).
const QUADCOPTER_X_RATE_DAMPING_PER_S: f32 = 0.51;

/// [`quadcopter_x`]'s linear drag, the velocity's decay per second, fitted (#892).
const QUADCOPTER_X_DRAG_PER_S: f32 = 0.57;

/// [`quadcopter_x`]'s roll acceleration per m/s of air along body y, in rad/s², fitted
/// (#892): air from the right rolls it left.
const QUADCOPTER_X_ROLL_RADPS2_PER_MPS: f32 = 2.04;

/// Quail X4, the printed 500 mm X quad of the maiden hover (#411): the RealFlight model in
/// [`quail-x4-model`]'s `exports/rfx/quail_x4.RFX`, flown on the gains of a sim autotune's design
/// search on this model (#956).
///
/// - **Mass and geometry:** 1.473 kg and 500 mm motor to motor, the `.RFX`'s.
/// - **Thrust:** `max_thrust_n · command^1.50`, the exponent from RealFlight's liftoff windows
///   read by `thrust_curve`, and thrust-to-weight 2.96 at full command, from the motor command
///   a RealFlight hover holds
///   ([`quail-x4-thrust`](https://github.com/wboayue/lapwing/blob/main/docs/findings/quail-x4-thrust.md)).
/// - **Motor lag:** those windows' spin-up, 0.06 s.
/// - **Inertia, rotational damping, drag:** not measured on this model. Inertia is the ring
///   model's scaled by what [`quadcopter_x`]'s fitted roll inertia is of its own ring model,
///   damping and drag [`quadcopter_x`]'s per-second decays: the same simulator's physics on a
///   frame of the same kind. The drag acts through the center of mass.
/// - **Yaw torque per thrust:** `quad_x`'s scaled by prop diameter (10-inch against 5).
///
/// Not in [`all`]: its tests name it, as [`quadcopter_x`]'s do.
///
/// [`quail-x4-model`]: https://github.com/wboayue/quail-x4-model
///
/// # Examples
///
/// ```
/// use lapwing_sim::{SimCopter, airframes};
///
/// let airframe = airframes::quail_x4();
/// let vehicle = SimCopter::new(airframe.model, &airframe.mixer).expect("valid airframe");
/// ```
pub fn quail_x4() -> Airframe {
    const MASS_KG: f32 = 1.473;
    const DIAGONAL_M: f32 = 0.5;
    let inertia_kgm2 = ring_inertia_kgm2(MASS_KG, DIAGONAL_M) * quadcopter_x_inertia_over_ring();
    let model = MultirotorModel {
        mass_kg: MASS_KG,
        inertia_kgm2,
        moment_arm_m: x_moment_arm_m(DIAGONAL_M),
        max_thrust_n: max_thrust_n(MASS_KG, QUAIL_X4_THRUST_TO_WEIGHT),
        thrust_exponent: QUAIL_X4_THRUST_EXPONENT,
        motor_time_constant_s: QUAIL_X4_MOTOR_TIME_CONSTANT_S,
        yaw_torque_per_thrust_m: 0.016 * 10.0 / 5.0,
        drag_n_per_mps: QUADCOPTER_X_DRAG_PER_S * MASS_KG,
        drag_center_height_m: 0.0,
        angular_damping_nm_per_radps: inertia_kgm2 * QUADCOPTER_X_RATE_DAMPING_PER_S,
        ground_friction: 0.5,
        ground_contact: None,
        max_step_s: 0.001,
    };
    let mut airframe = build(
        model,
        10.0 * METERS_PER_INCH,
        Tune {
            // Sim autotune's design search from core's defaults (#956).
            roll_rate: rate_gains(2.553, 0.1074),
            pitch_rate: rate_gains(2.553, 0.1074),
            angle_p: 9.0,
            // `quad_x`'s: they hold heading in a hover; the autotune doesn't tune them.
            yaw_rate_p: YAW_RATE_P,
            heading_p: HEADING_P,
        },
    );
    // The angle D the autotune designed this angle P around and RealFlight's Quail X4 flies
    // (#956, #979).
    airframe.stabilizer.attitude.roll_gains.d = QUAIL_X4_ANGLE_D;
    airframe.stabilizer.attitude.pitch_gains.d = QUAIL_X4_ANGLE_D;
    airframe
}

/// [`quail_x4`] resting on the corners of its fuselage box, RealFlight's model's only ground
/// contact: 310 × 310 × 100 mm, its bottom 72.6 mm below the center of mass
/// ([`quail-x4-model`]'s `docs/realflight.md`). It can rest unevenly, pivot on a corner, and tip
/// over, where [`quail_x4`] rests level.
///
/// Each corner's spring, 3000 N/m, sinks the box 1.2 mm under its weight, within the 0–3 mm
/// RealFlight's box sits about its rest height before liftoff
/// ([`quail-x4-corner-hold`](https://github.com/wboayue/lapwing/blob/main/docs/findings/quail-x4-corner-hold.md));
/// its damper, 60 N·s/m, is 0.9 of critical for the box bouncing on its four bottom corners
/// (`2·√(4·k·m) / 4`, 66 N·s/m), so a rest doesn't ring. Neither is fitted to RealFlight's
/// ground: its corner hold isn't modeled (the sim README's **Limits**).
///
/// [`quail-x4-model`]: https://github.com/wboayue/quail-x4-model
///
/// # Examples
///
/// ```
/// use std::time::Duration;
/// use lapwing::StateSource;
/// use lapwing_sim::{SimCopter, airframes};
///
/// let airframe = airframes::quail_x4_on_box();
/// let mut vehicle = SimCopter::new(airframe.model, &airframe.mixer).expect("valid airframe");
/// // Its center of mass rests the box's bottom, less the springs' sink, above the ground.
/// let height_m = vehicle.state(Duration::ZERO).position_m.z;
/// assert!((height_m - 0.0714).abs() < 1e-3);
/// ```
pub fn quail_x4_on_box() -> Airframe {
    let mut airframe = quail_x4();
    airframe.model.ground_contact = Some(ContactPoints::box_corners(
        QUAIL_X4_BOX_SIDE_M,
        QUAIL_X4_BOX_SIDE_M,
        QUAIL_X4_BOX_HEIGHT_M,
        QUAIL_X4_BOX_BOTTOM_BELOW_CG_M,
        QUAIL_X4_BOX_STIFFNESS_N_PER_M,
        QUAIL_X4_BOX_DAMPING_N_PER_MPS,
    ));
    airframe
}

/// [`quail_x4_on_box`]'s box side (length and width) and height, in m.
const QUAIL_X4_BOX_SIDE_M: f32 = 0.31;
const QUAIL_X4_BOX_HEIGHT_M: f32 = 0.10;
/// How far [`quail_x4_on_box`]'s box bottom sits below the center of mass, in m.
const QUAIL_X4_BOX_BOTTOM_BELOW_CG_M: f32 = 0.0726;
/// [`quail_x4_on_box`]'s corner spring and damper (its rustdoc gives their basis).
const QUAIL_X4_BOX_STIFFNESS_N_PER_M: f32 = 3000.0;
const QUAIL_X4_BOX_DAMPING_N_PER_MPS: f32 = 60.0;

/// [`quail_x4`]'s roll and pitch angle D.
const QUAIL_X4_ANGLE_D: f32 = 1.0;

/// How many times its ring model's roll inertia [`quadcopter_x`]'s fitted one is: RealFlight's
/// quads turn slower per unit of moment than the ring model has them.
fn quadcopter_x_inertia_over_ring() -> f32 {
    let fitted_kgm2 = QUADCOPTER_X_MOMENT_ARM_M
        * max_thrust_n(QUADCOPTER_X_MASS_KG, QUADCOPTER_X_THRUST_TO_WEIGHT)
        / QUADCOPTER_X_ROLL_RADPS2_PER_DIFFERENTIAL;
    // The arm is the hubs' distance from the roll axis, so the diagonal is 2√2 times it.
    let diagonal_m = 2.0 * core::f32::consts::SQRT_2 * QUADCOPTER_X_MOMENT_ARM_M;
    let ring_kgm2 = ring_inertia_kgm2(QUADCOPTER_X_MASS_KG, diagonal_m).x;
    fitted_kgm2 / ring_kgm2
}

/// [`quail_x4`]'s thrust-to-weight at full command: `(1 / 0.485)^1.50`, from the mean motor
/// command 0.485 of 56 s of steady RealFlight hover at 5 m. The liftoff windows read 3.39, as
/// the QuadCopterX's read above its fitted 2.57
/// ([`quail-x4-thrust`](https://github.com/wboayue/lapwing/blob/main/docs/findings/quail-x4-thrust.md)).
const QUAIL_X4_THRUST_TO_WEIGHT: f32 = 2.96;

/// How [`quail_x4`]'s thrust grows with the command, the same fit's exponent.
const QUAIL_X4_THRUST_EXPONENT: f32 = 1.50;

/// [`quail_x4`]'s motor lag, in s: the liftoff windows' spin-up time constant (0.042–0.068 s,
/// median 0.06).
const QUAIL_X4_MOTOR_TIME_CONSTANT_S: f32 = 0.06;

/// The Alia's mixer: [`alia250_hover`]'s reasons.
// TODO(#440): a higher yaw ratio once yaw yields to collective in the mixer.
const ALIA_MIXER: MixerConfig = MixerConfig {
    thrust_factor: 0.8,
    yaw_ratio: 1.0,
};

/// The Alia 250's lift rotor diameter, in m: twice the `.acf`'s 6.25 ft blades
/// (`_blad/0/_semilen_SEG` to `_blad/3/`).
const ALIA_ROTOR_DIAMETER_M: f32 = 2.0 * 6.25 * 0.3048;

/// The BETA Technologies Alia 250 eVTOL in copter mode, as X-Plane 12 flies it (Laminar's
/// stock model): four lift rotors on X-Plane's engines 0–3, the pusher idle, at X-Plane's
/// default load (6,299 lb). The model is sized from the `.acf` and an `engine-sweep-xplane`
/// run (`lapwing-sitl-xplane`, #351) rather than from the real aircraft:
///
/// - **Thrust:** X-Plane's electric engine throttle sets motor power, and static prop thrust
///   goes with power^(2/3), so `thrust_exponent` is 2/3. It fits both sweep steps from the
///   liftoff throttle 0.648 (0.1 → 1.24 m/s², 0.2 → 1.9–2.1 m/s²; linear predicts 1.52 and
///   3.04, quadratic 3.27 and 7.03). Full thrust is the liftoff thrust scaled by
///   (1 / 0.648)^(2/3): thrust-to-weight 1.34. The stabilizer's `thrust_curve_exponent` 1.5
///   undoes the 2/3.
/// - **Motor lag:** 0.17 s, the step's time to 63% (0.16–0.20 s over two runs).
/// - **Moments:** airborne ±0.05 throttle pulses gave 0.416 rad/s² of roll and 0.249 rad/s² of
///   pitch, so with the roll arm (the rotors 2.59 m either side) the effective inertias are
///   8,570 and 14,300 kg·m²; the pitch figure folds in the longer pitch arm (3.04 m), so one
///   arm serves both axes. Yaw inertia takes the `.acf`'s yaw-to-roll ratio (4.99 / 6.84), and
///   the yaw pulse's −0.087 rad/s² (the first diagonal up) gives the yaw torque per newton:
///   0.39 m, prop drag plus the rotors' 3° toe.
/// - **Spin:** each diagonal turns the aircraft the other way from `quad_x`'s on the ground
///   and in the air, so the mixer is `quad_x` with yaw reversed.
/// - **Not measured:** drag (a guess from the airframe's size) and damping (none).
///
/// X-Plane also pitches the Alia up at 2.2 °/s² with level thrust, which this model leaves
/// out; in X-Plane the pitch rate I trims it.
///
/// The mixer runs at thrust factor 0.8, and the lateral loop is slowed for the aircraft's slow
/// tilt (both below). Roll and pitch rate and angle gains are the sim autotune's on a plan
/// scaled to the aircraft: core's copter probes ask for more than its authority gives.
pub fn alia250_hover() -> Airframe {
    const MASS_KG: f32 = 2857.0;
    /// Per-engine throttle at liftoff in the sweep.
    const LIFTOFF_THROTTLE: f32 = 0.648;
    const THRUST_EXPONENT: f32 = 2.0 / 3.0;
    let hover_motor_n = MASS_KG * GRAVITY / 4.0;
    let model = MultirotorModel {
        mass_kg: MASS_KG,
        inertia_kgm2: Vec3::new(8_570.0, 14_300.0, 8_570.0 * 4.99 / 6.84),
        moment_arm_m: 2.59,
        max_thrust_n: hover_motor_n / libm::powf(LIFTOFF_THROTTLE, THRUST_EXPONENT),
        thrust_exponent: THRUST_EXPONENT,
        motor_time_constant_s: 0.17,
        yaw_torque_per_thrust_m: 0.39,
        // About 100 N per m/s: side and top area of a 15 m wing and 12 m fuselage at a few
        // m/s.
        drag_n_per_mps: 100.0,
        drag_center_height_m: 0.0,
        angular_damping_nm_per_radps: Vec3::zeros(),
        ground_friction: 0.5,
        ground_contact: None,
        max_step_s: 0.001,
    };
    let mut airframe = build_with(
        model,
        TableMixer::quad_x().with_reversed_yaw(),
        // Twice the default moment headroom: at 0.9 a full moment moves each motor by 0.1,
        // about 0.8 rad/s² of roll, and the rate loop can't follow the autotune's steps. The
        // hover (0.648 per motor) stays under the 0.8 ceiling. Yaw at roll's motor factor: at
        // the default 2.5, full yaw drove one diagonal to its ceiling and the other near zero,
        // and the desaturation gave up collective (X-Plane: a sink to the ground at full
        // throttle, #351).
        ALIA_MIXER,
        1.0 / THRUST_EXPONENT,
        ALIA_ROTOR_DIAMETER_M,
        Tune {
            // Sim autotune on the large-aircraft plan (`tests/alia.rs`), from rate P 1 and 3
            // with angle P 1 (#351); that plan keeps rate I out (#374).
            roll_rate: Gains {
                p: 1.52,
                i: 0.0,
                d: 0.0,
            },
            pitch_rate: Gains {
                p: 2.57,
                i: 0.0,
                d: 0.0,
            },
            angle_p: 1.03,
            // Hand-tuned on the yaw steps (`tests/alia.rs`): `quad_x`'s overshot a 29° heading
            // step by 70% and limit-cycled in X-Plane (#351).
            yaw_rate_p: 5.0,
            heading_p: 0.8,
        },
    );
    // No yaw rate I: on this slow axis it overshoots the heading steps by 25–50%.
    airframe.stabilizer.body_rate.yaw_gains.i = 0.0;
    // The autotune ran on angle loops without D (an angle D of 1.0 holds a 5° step to three
    // quarters of it after 2.5 s).
    airframe.stabilizer.attitude.roll_gains.d = 0.0;
    airframe.stabilizer.attitude.pitch_gains.d = 0.0;
    // A land can give up 0.89 g on these, so lift on the wing or the rotors in a wind doesn't hold
    // it level as on core's gains, which give up 0.30 g (#1083).
    airframe.guidance.altitude.gains = Gains {
        p: 4.5,
        i: 0.6,
        d: 6.0,
    };
    // A slower lateral loop for the slower tilt: on core's defaults the position loop sways
    // into the 27° tilt cap after a 5° attitude step; at these, a 6 m/s gust moves the
    // aircraft 0.9 m and it returns (#351).
    airframe.guidance.lateral = LateralControllerConfig {
        position_p: 0.2,
        velocity: Gains {
            p: 0.4,
            i: 0.05,
            d: 0.0,
        },
        // Worth 5 m/s² at this I, as core's 12.5 is at its own 0.4. Holding an 8 m/s crosswind
        // takes about 1.2 m/s²; at 12.5, worth 0.63, it stopped 8 m downwind (#1156).
        max_integral: 100.0,
        ..LateralControllerConfig::default()
    };
    airframe
}

/// Every airframe, by its function's name: [`quad_x`], [`heavy_quad`], and [`racer`].
///
/// # Examples
///
/// ```
/// let names = lapwing_sim::airframes::all().map(|(name, _)| name);
/// assert_eq!(names, ["quad_x", "heavy_quad", "racer"]);
/// ```
pub fn all() -> [(&'static str, Airframe); 3] {
    [
        ("quad_x", quad_x()),
        ("heavy_quad", heavy_quad()),
        ("racer", racer()),
    ]
}

/// The setpoint on core's square-root thrust curve that runs the motors at the command
/// `squared_setpoint` ran them at on the squared curve: the command goes as √s on one and s² on
/// the other, so s⁴. The VTOL airframes' thrusts were flown on the squared curve, as their
/// RealFlight counterparts' were (lapwing-sitl-realflight's `airframes`, #759).
const fn on_square_root_curve(squared_setpoint: f32) -> f32 {
    let motor_share = squared_setpoint * squared_setpoint;
    motor_share * motor_share
}

/// How fast [`on_square_root_curve`]'s setpoint moves per unit of the squared curve's, at
/// `squared_setpoint`: 4s³. A thrust per unit of something (a sink gain) flown on the squared
/// curve, times this, moves the motors as it did there.
const fn square_root_curve_slope(squared_setpoint: f32) -> f32 {
    4.0 * squared_setpoint * squared_setpoint * squared_setpoint
}

/// Principal inertia (roll, pitch, yaw) of a quad with half its mass on a ring through the
/// motors, in kg·m²: ArduPilot SITL's model when a frame gives none
/// (`libraries/SITL/SIM_Frame.cpp`'s `Frame::update_parameters`). `diagonal_m` is the motor to
/// motor distance across the frame.
fn ring_inertia_kgm2(mass_kg: f32, diagonal_m: f32) -> Vec3 {
    let radius_m = diagonal_m / 2.0;
    let roll_kgm2 = mass_kg * 0.25 * radius_m * radius_m;
    Vec3::new(roll_kgm2, roll_kgm2, 2.0 * roll_kgm2)
}

/// One motor's full thrust, in N, giving a quad of `mass_kg` a thrust-to-weight of
/// `thrust_to_weight`.
fn max_thrust_n(mass_kg: f32, thrust_to_weight: f32) -> f32 {
    mass_kg * GRAVITY * thrust_to_weight / 4.0
}

/// Yaw rate P, hand-tuned on `quad_x`: prop drag gives yaw about 7 rad/s² per unit moment,
/// and P 1.5 rises in 0.16 s on a 0.5 rad/s step without clipping (#347).
const YAW_RATE_P: f32 = 1.5;

/// Heading P, hand-tuned on `quad_x`: a 10° heading step without overshoot or clipping on the
/// [`YAW_RATE_P`] loop (#347).
const HEADING_P: f32 = 3.5;

/// Altitude gains for the quads and the VTOL hovers: RealFlight's QuadCopterX's
/// (`airframes::quadcopter_x` in lapwing-sitl-realflight), 4× core's, the hover response
/// flight-checked there (#96), which the VTOLs flew at core's gains on the squared thrust
/// curve (#759).
/// On their linearized motors, at core's gains, a descent from 30 m sinks 0.61 m past its
/// waypoint; at these, 0.17 m (#360).
const ALTITUDE_GAINS: Gains = Gains {
    p: 6.0,
    i: 0.8,
    d: 8.0,
};

/// The gains an airframe's stabilizer differs from the core defaults by.
struct Tune {
    roll_rate: Gains,
    pitch_rate: Gains,
    /// Roll and pitch angle P.
    angle_p: f32,
    yaw_rate_p: f32,
    heading_p: f32,
}

/// Roll or pitch rate gains `p` and `d`, with I at the autotune's share of P
/// ([`RATE_I_PER_P`]).
const fn rate_gains(p: f32, d: f32) -> Gains {
    Gains {
        p,
        i: RATE_I_PER_P * p,
        d,
    }
}

/// `model` on `prop_diameter_m` props and the X-quad mixer, flown by core's configs with
/// `tune`'s gains, the thrust curve that linearizes the model's motors (1 / `thrust_exponent`),
/// [`ALTITUDE_GAINS`], and the hover thrust worked out from the model.
fn build(model: MultirotorModel, prop_diameter_m: f32, tune: Tune) -> Airframe {
    let mut airframe = build_with(
        model,
        TableMixer::quad_x(),
        MixerConfig::default(),
        1.0 / model.thrust_exponent,
        prop_diameter_m,
        tune,
    );
    airframe.guidance.altitude.gains = ALTITUDE_GAINS;
    airframe
}

/// As [`build`], on `mixer` with `mixer_config`, with the stabilizer's
/// `thrust_curve_exponent`.
fn build_with(
    model: MultirotorModel,
    mixer: TableMixer<4>,
    mixer_config: MixerConfig,
    thrust_curve_exponent: f32,
    prop_diameter_m: f32,
    tune: Tune,
) -> Airframe {
    let mixer = mixer
        .with_config(mixer_config)
        .unwrap_or_else(|e| unreachable!("airframe mixer configs are in range: {e}"));
    let defaults = CopterStabilizerConfig {
        thrust_curve_exponent,
        ..CopterStabilizerConfig::default()
    };
    let angle = Gains {
        p: tune.angle_p,
        ..defaults.attitude.roll_gains
    };
    let stabilizer = CopterStabilizerConfig {
        body_rate: BodyRateControllerConfig {
            roll_gains: tune.roll_rate,
            pitch_gains: tune.pitch_rate,
            yaw_gains: Gains {
                p: tune.yaw_rate_p,
                ..defaults.body_rate.yaw_gains
            },
            ..defaults.body_rate
        },
        attitude: AttitudeControllerConfig {
            roll_gains: angle,
            pitch_gains: angle,
            ..defaults.attitude
        },
        yaw: YawControllerConfig {
            gains: Gains {
                p: tune.heading_p,
                i: 0.0,
                d: 0.0,
            },
            ..defaults.yaw
        },
        ..defaults
    };
    let guidance = CopterGuidanceConfig {
        altitude: AltitudeControllerConfig {
            hover_thrust: hover_thrust(
                model.mass_kg,
                model.max_thrust_n,
                &mixer,
                &mixer_config,
                model.thrust_exponent,
                stabilizer.thrust_curve_exponent,
            ),
            ..CopterGuidanceConfig::default().altitude
        },
        ..CopterGuidanceConfig::default()
    };
    Airframe {
        model,
        mixer,
        guidance,
        stabilizer,
        prop_diameter_m,
    }
}

/// The linear thrust setpoint that holds `mass_kg` level in a hover on `mixer`'s motors, each
/// `max_thrust_n` at full command: the motor command whose thrust carries the weight
/// (`max_thrust_n · command^thrust_exponent`), undone through the mixer's thrust factor
/// (`mixer_config`, which `TableMixer` doesn't expose) and the stabilizer's
/// `thrust_curve_exponent`.
fn hover_thrust<const N: usize>(
    mass_kg: f32,
    max_thrust_n: f32,
    mixer: &TableMixer<N>,
    mixer_config: &MixerConfig,
    thrust_exponent: f32,
    thrust_curve_exponent: f32,
) -> f32 {
    let motor_n = mass_kg * GRAVITY / motor_count(mixer);
    thrust_setpoint_for(
        motor_n,
        max_thrust_n,
        mixer_config.thrust_factor,
        thrust_exponent,
        thrust_curve_exponent,
    )
}

/// How many motors `mixer` drives, not counting pushers.
fn motor_count<const N: usize>(mixer: &TableMixer<N>) -> f32 {
    mixer
        .rows()
        .iter()
        .filter(|row| matches!(row.slot(), Slot::Motor(_)) && !row.is_pusher())
        .count() as f32
}
