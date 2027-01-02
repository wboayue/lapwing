//! The simulated tailsitter: see [`tailsitter`].

use core::f32::consts::PI;

use lapwing::Vec2;
use lapwing::controllers::{
    AltitudeControllerConfig, AttitudeControllerConfig, BodyRateControllerConfig, Gains,
    LateralControllerConfig, RateGains,
};
use lapwing::estimation::wind::WindConfig;
use lapwing::guidance::copter::CopterGuidanceConfig;
use lapwing::guidance::plane::PlaneGuidanceConfig;
use lapwing::guidance::vtol::{TailsitterGuidanceConfig, TransitionConfig};
use lapwing::mixers::{MixerConfig, TableMixer};
use lapwing::stabilizers::copter::CopterStabilizerConfig;
use lapwing::stabilizers::plane::PlaneStabilizerConfig;
use lapwing::stabilizers::vtol::TailsitterStabilizerConfig;

use crate::fixed_wing::{AeroCoefficients, FixedWingModel};
use crate::tailsitter_model::{BellyForces, PropWash, TailsitterModel};

use super::plane::{cruise_thrust, plane};
use super::{ALTITUDE_GAINS, hover_thrust, on_square_root_curve, square_root_curve_slope};
use crate::motors::QUADRATIC;

/// A simulated tailsitter: its physics, the mixer that drives its motors and elevons, and the
/// guidance and stabilizer configs tuned for it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TailsitterAirframe {
    /// Physical parameters.
    pub model: TailsitterModel,
    /// The mixer; [`SimTailsitter`](crate::SimTailsitter) reads the motors and surfaces from
    /// its rows.
    pub mixer: TableMixer<4>,
    /// Guidance configuration: hover, plane, and the transition between them.
    pub guidance: TailsitterGuidanceConfig,
    /// Stabilizer configuration: hover and plane.
    pub stabilizer: TailsitterStabilizerConfig,
}

/// ArduPilot SITL's tailsitter (`plane-tailsitter`: [`plane`]'s airframe with 1.5× its
/// thrust, `libraries/SITL/SIM_Plane.cpp`'s `Plane::Plane`, Plane-4.5), its thrust split over
/// two motors on [`TableMixer::tailsitter_2p`], with the elevons in their wash.
///
/// The rest isn't in ArduPilot's model and is chosen:
/// - A flying wing's sideslip terms in place of the airplane's, whose tail weathercocks a
///   hover in a wind along the span (90° of sideslip) past what differential thrust holds.
/// - Motors 25 cm either side of the centerline, for the differential thrust that yaws it.
/// - Two 10-inch props washing the elevons wholly. In a hover that is about 190 Pa over them,
///   as from 18 m/s of airspeed; ArduPilot adds 20 m/s × throttle to the airspeed of its
///   moments instead (`Plane::getTorque`).
///
/// The hover side flies the eXplora's hand tune from RealFlight (#123, #328; the same layout
/// of differential thrust and elevons) with view pitch rate D added for the gyro low-pass,
/// which holds the sim's nose-up hover within the copter's calm-air bands
/// (`tests/tailsitter_hover.rs`). The plane side is [`plane`]'s,
/// without the rudder feedforward (yaw is differential thrust here), on the hover side's
/// thrust curve so a handoff keeps the motor commands continuous, and with room to pitch up
/// for the back transition. Transitions fly core's defaults but for the airspeed gate, the
/// wing's minimum airspeed; they meet PX4's limits in `tests/tailsitter_transition.rs`.
///
/// # Examples
///
/// ```
/// use lapwing::FlightLoop;
/// use lapwing::guidance::vtol::TailsitterGuidance;
/// use lapwing::stabilizers::vtol::TailsitterStabilizer;
/// use lapwing::testing::{ConstantCommander, RecordingTelemetry};
/// use lapwing_sim::{SimTailsitter, airframes};
///
/// let airframe = airframes::tailsitter();
/// let vehicle = SimTailsitter::new(airframe.model, &airframe.mixer).expect("valid airframe");
/// let flight_loop = FlightLoop::new(
///     ConstantCommander::default(),
///     vehicle,
///     TailsitterGuidance::new(airframe.guidance),
///     TailsitterStabilizer::new(airframe.stabilizer),
///     airframe.mixer,
///     RecordingTelemetry::<16>::new(),
/// );
/// ```
pub fn tailsitter() -> TailsitterAirframe {
    const MOTORS: u8 = 2;
    const PROP_DIAMETER_M: f32 = 0.254;
    let airplane = plane();
    let model = TailsitterModel {
        wing: FixedWingModel {
            max_thrust_n: 1.5 * airplane.model.max_thrust_n / f32::from(MOTORS),
            aero: AeroCoefficients {
                // A flying wing's sideslip terms, the Zagi's (Beard and McLain, *Small Unmanned
                // Aircraft*, App. E): no tail to weathercock it. In a nose-up hover, wind along
                // the span is 90° of sideslip, and the airplane's tail turns 4 m/s of it into a
                // yaw moment past differential thrust (#387).
                c_side_beta: -0.07359,
                c_roll_beta: -0.02854,
                c_yaw_beta: -0.0004,
                // A tailsitter flies its back transition broadside and sinks tail first: past
                // the stall the wing pitches as a flat plate and its elevons work in the wash
                // alone. Without them the sim eXplora flew back ramps cleanly at thrust it
                // stalls at in RealFlight (#399).
                post_stall_pitch_share: 1.0,
                stall_pitch_up: None,
                surface_stall_share: 1.0,
                ..airplane.model.aero
            },
            ..airplane.model
        },
        motor_arm_m: 0.25,
        // Its props, 25 cm out on the airplane's 2.9 m wing, wash under 2% of the wing's rate
        // damping (`PropWash::span_damping_share`): left out.
        prop_wash: PropWash::props(MOTORS, PROP_DIAMETER_M, 1.0, 0.0),
        belly: BellyForces::default(),
    };
    let mixer = TableMixer::tailsitter_2p();
    let gains = |p, i, d| Gains { p, i, d };
    let hover_stabilizer = CopterStabilizerConfig {
        body_rate: BodyRateControllerConfig {
            // View roll: differential thrust.
            roll_gains: gains(0.4, 0.2, 0.0),
            // View pitch: the elevons together. The D damps them against the gyro low-pass's
            // lag: without it, a hover requested mid-transition rings to 13.8° of tilt at the
            // default 40 Hz. D 0.001–0.04 holds the calm-air bands, and higher damps the angle
            // steps more (overshoot 0.10 at 0.0025, 0.015 at 0.01); 0.08 rings again. 0.01
            // sits 10× above the low end and 4× below the high one (#550).
            pitch_gains: gains(0.3, 0.5, 0.01),
            // View yaw: the elevons opposite ways.
            yaw_gains: gains(0.1, 0.05, 0.0),
            // The trim the I terms held when they were tuned: pitch's I × 1 rad of error, and
            // yaw's (#374).
            max_integral: 0.5,
            yaw_max_integral: 0.05,
            ..BodyRateControllerConfig::default()
        },
        attitude: AttitudeControllerConfig {
            roll_gains: gains(4.0, 0.0, 0.0),
            pitch_gains: gains(4.0, 0.0, 0.0),
            max_integral: 100.0,
            // 30° of view roll and pitch; the forward ramp flies past it.
            max_angles_rad: Vec2::new(PI / 6.0, PI / 6.0),
            max_rate_radps: Vec2::new(2.0, 2.0),
            ..AttitudeControllerConfig::default()
        },
        ..CopterStabilizerConfig::default()
    };
    let thrust_curve_exponent = hover_stabilizer.thrust_curve_exponent;
    let plane_stabilizer = PlaneStabilizerConfig {
        rate: lapwing::controllers::PlaneRateControllerConfig {
            yaw: RateGains {
                ff: 0.0,
                ..airplane.stabilizer.rate.yaw
            },
            ..airplane.stabilizer.rate
        },
        thrust_curve_exponent,
        ..airplane.stabilizer
    };
    let mixer_config = MixerConfig::default();
    let cruise = cruise_thrust(
        &model.wing,
        &mixer,
        &mixer_config,
        thrust_curve_exponent,
        plane_stabilizer.trim_airspeed_mps,
    );
    let guidance = TailsitterGuidanceConfig {
        hover: CopterGuidanceConfig {
            altitude: AltitudeControllerConfig {
                hover_thrust: hover_thrust(
                    model.wing.mass_kg,
                    model.wing.max_thrust_n,
                    &mixer,
                    &mixer_config,
                    QUADRATIC,
                    thrust_curve_exponent,
                ),
                gains: ALTITUDE_GAINS,
                ..CopterGuidanceConfig::default().altitude
            },
            // The eXplora's: unshaped, a hover leg along the span at 3 m/s overshoots its speed
            // past what differential thrust holds against the sideslip, and departs (#418).
            lateral: LateralControllerConfig {
                max_accel_mps2: 1.0,
                ..LateralControllerConfig::default()
            },
            // The eXplora's: legs hold the heading, since facing one flies it belly first, and
            // never yield it.
            waypoint_yaw_radps: 0.0,
            heading_yield_s: 0.0,
            // The eXplora's: the tilt steps between lateral loop runs. Ramped over the period,
            // its lag lifts the soft pitch tune's held 1.5 m/s descent swing from 0.83° to 1.04°,
            // past RealFlight's held 0.04–0.9° (#970).
            tilt_ramp_share: 0.0,
            // The model's own drag in a hover, fitted on the steady lean in 0.5–3 m/s winds:
            // bluff, k = ½ρ/B, 0.29/m across the belly and 0.016/m along the span. It feeds the
            // drag of a leg's speed forward, so the lateral I doesn't learn it and carry it past
            // the waypoint (#609), and drives the wind estimate.
            wind: WindConfig {
                ballistic_kgpm2: Vec2::new(2.1, 39.0),
                ..WindConfig::default()
            },
            ..CopterGuidanceConfig::default()
        },
        plane: PlaneGuidanceConfig {
            cruise_thrust: cruise,
            // The plane's floor and climb thrust as the squared curve flew them, its slope
            // taken at cruise.
            min_thrust: on_square_root_curve(airplane.guidance.min_thrust),
            climb_thrust_per_rad: airplane.guidance.climb_thrust_per_rad
                * square_root_curve_slope(libm::sqrtf(libm::sqrtf(cruise))),
            ..airplane.guidance
        },
        transition: TransitionConfig {
            // The wing's own: handing over slower, it sinks while gaining speed (#124).
            min_airspeed_mps: plane_stabilizer.min_airspeed_mps,
            // A slow nose-up at below-cruise thrust turns the plane leg's speed into a slowdown
            // rather than a climb, handing over at about 2.5 m/s; the sink guard (default)
            // catches a ramp that stalls (#343).
            back_rate_radps: 25f32.to_radians(),
            back_done_rad: 20f32.to_radians(),
            // 0.6 on the squared curve, and core's forward thrust and back sink guard as it
            // flew them.
            back_thrust: on_square_root_curve(BACK_THRUST_ON_SQUARED_CURVE),
            forward_thrust: on_square_root_curve(TransitionConfig::default().forward_thrust),
            back_sink_gain: TransitionConfig::default().back_sink_gain
                * square_root_curve_slope(BACK_THRUST_ON_SQUARED_CURVE),
            ..TransitionConfig::default()
        },
    };
    TailsitterAirframe {
        model,
        mixer,
        guidance,
        stabilizer: TailsitterStabilizerConfig {
            hover: hover_stabilizer,
            plane: plane_stabilizer,
            ..TailsitterStabilizerConfig::default()
        },
    }
}

/// The back transition's thrust as flown on the squared thrust curve: a slow nose-up at
/// below-cruise thrust (#343).
const BACK_THRUST_ON_SQUARED_CURVE: f32 = 0.6;
