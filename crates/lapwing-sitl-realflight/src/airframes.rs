//! Tuned setups for the RealFlight models this backend flies.
//!
//! Gains belong to the simulated airframe, not to an example: each function returns an
//! [`Airframe`] with the guidance and stabilizer configurations, the mixer, the channel
//! mapping, and the body rotation for one model, so examples (and any other wiring) share one tuned set.

use std::f32::consts::PI;

use lapwing::FlightRegime;
use lapwing::commanders::{ManeuverConfig, PlaneTuneHoldConfig};
use lapwing::controllers::{
    AltitudeControllerConfig, AttitudeControllerConfig, BodyRateControllerConfig, Gains,
    LateralControllerConfig, PlaneRateControllerConfig, RateGains, YawControllerConfig,
};
use lapwing::estimation::wind::WindConfig;
use lapwing::guidance::copter::{CopterGuidanceConfig, ThrustLimits};
use lapwing::guidance::plane::{PlaneGuidanceConfig, TecsConfig};
use lapwing::guidance::vtol::{
    ForwardThrustConfig, LiftTransitionConfig, QuadPlaneGuidanceConfig, TailsitterGuidanceConfig,
    TransitionConfig,
};
use lapwing::mixers::{MixerConfig, TableMixer};
use lapwing::nalgebra::UnitQuaternion;
use lapwing::stabilizers::copter::CopterStabilizerConfig;
use lapwing::stabilizers::plane::PlaneStabilizerConfig;
use lapwing::stabilizers::vtol::{
    QuadPlaneStabilizerConfig, TailsitterStabilizerConfig, YawFadeConfig,
};
use lapwing::{Vec2, Vec3};

use crate::ActuatorMapping;

#[cfg(test)]
mod tests;

/// Everything model-specific about one RealFlight airframe.
///
/// `G` is the guidance configuration, `S` the stabilizer configuration, and `M` the mixer.
/// The mixer is part of the airframe because `mapping` is only valid for its motor order.
#[derive(Debug, Clone, PartialEq)]
pub struct Airframe<G, S, M> {
    /// Guidance (position-loop) configuration.
    pub guidance: G,
    /// Tuned stabilizer configuration.
    pub stabilizer: S,
    /// The mixer whose motor order `mapping` follows.
    pub mixer: M,
    /// RealFlight channel for each of the mixer's outputs.
    pub mapping: ActuatorMapping,
    /// The vehicle's body frame expressed in RealFlight's
    /// ([`RealFlightConfiguration::body_rotation`](crate::RealFlightConfiguration::body_rotation)).
    pub body_rotation: UnitQuaternion<f32>,
}

/// A quad's airframe: copter guidance and stabilizer on a four-motor mixer.
pub type CopterAirframe = Airframe<CopterGuidanceConfig, CopterStabilizerConfig, TableMixer<4>>;

/// The ArduPilot SITL_Models
/// [QuadCopterX](https://github.com/ArduPilot/SITL_Models/tree/master/RealFlight/Released_Models/Multicopters/QuadCopterX)
/// in RealFlight.
///
/// The stabilizer gains are hand-tuned in attitude mode on the squared thrust curve. They carry
/// over to core's square-root curve, which linearizes this model's quadratic props
/// (`docs/findings/quadcopterx-thrust.md`), since the hover motor command (0.606), and with it
/// the moment authority, is unchanged.
/// Guidance uses the core defaults (lateral gains and the tilt cap are flight-checked on this
/// model) with this model's measured hover thrust and 4× core's altitude gains. The QuadCopterX
/// examples fly this set. The model is four motors on channels 0–3; its other channels drive
/// nothing (#271).
///
/// # Examples
///
/// ```
/// use lapwing::guidance::copter::CopterGuidance;
/// use lapwing::stabilizers::copter::CopterStabilizer;
/// use lapwing_sitl_realflight::airframes;
///
/// let airframe = airframes::quadcopter_x();
/// let guidance = CopterGuidance::new(airframe.guidance);
/// let stabilizer = CopterStabilizer::new(airframe.stabilizer);
/// let mixer = airframe.mixer;
/// assert_eq!(airframe.mapping.motors[0], Some(2));
/// ```
pub fn quadcopter_x() -> CopterAirframe {
    // Roll and pitch share one hand tune; autotune can split them.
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
    Airframe {
        guidance: CopterGuidanceConfig {
            altitude: AltitudeControllerConfig {
                // Measured: a settled hover holds at mean motor 0.606 = 0.9 · √0.453, through
                // the square-root thrust curve and the mixer's thrust factor.
                hover_thrust: 0.453,
                // 4× core's: the hover response flight-checked on this model (#96), which the
                // squared thrust curve flew at 4× core's gains' strength on its quadratic props
                // (#360). Near ArduPilot's defaults, `PSC_POSZ_P` 1 into `PSC_VELZ_P` 5 (P 5,
                // D 5). Lower: softer holds, deeper sinks braking a descent onto a waypoint.
                gains: SQUARE_ROOT_ALTITUDE_GAINS,
                ..CopterGuidanceConfig::default().altitude
            },
            ..CopterGuidanceConfig::default()
        },
        stabilizer: CopterStabilizerConfig {
            body_rate: BodyRateControllerConfig {
                roll_gains: rate_roll_pitch,
                pitch_gains: rate_roll_pitch,
                // Yaw authority is differential prop drag only, so yaw needs its own, higher gains.
                // The model needs a steady nose-right yaw moment to hover; core's default
                // yaw_max_integral (0.5) cancels it with margin; with less, acro drifts in yaw
                // (#192). The RealFlight autotune's yaw search (I at 0.3 of P), at 250 Hz: 0.5
                // rad/s steps overshoot 0.01 and rise in 0.50–0.89 s, one of six reaching only 0.89
                // in the 1 s window (#558). P damps the heading loop: 30° heading turns overshoot
                // 7% and settle within 1° in 1.6 s; at P 0.6 they overshoot 25% and ring for 4.2 s,
                // and any kick (a stall, a stick) swings the heading for seconds (#383).
                yaw_gains: Gains {
                    p: 1.1532,
                    i: 0.3460,
                    d: 0.0,
                },
                // The yaw moment its settled hovers hold (medians 0.415–0.450 over 12 RealFlight
                // runs, higher at higher throttle), from the first tick after arming: without it
                // the I term builds it after liftoff, and the heading swings 6.6–7° (#712, which
                // lists the runs). The I term holds what the trim misses.
                yaw_trim: 0.43,
                ..BodyRateControllerConfig::default()
            },
            attitude: AttitudeControllerConfig {
                roll_gains: attitude_roll_pitch,
                pitch_gains: attitude_roll_pitch,
                max_integral: 100.0,
                max_angles_rad: Vec2::new(PI / 4.0, PI / 4.0), // 45° for roll and pitch
                max_rate_radps: Vec2::new(3.0, 3.0),           // Max roll, pitch rates in rad/s
                ..AttitudeControllerConfig::default()
            },
            ..Default::default()
        },
        mixer: TableMixer::quad_x(),
        // `TableMixer::quad_x` motor `i` drives RealFlight channel `motors[i]`.
        mapping: ActuatorMapping {
            motors: [Some(2), Some(0), Some(1), Some(3), None, None, None, None],
            ..Default::default()
        },
        // RealFlight's frame for this model is already the copter's.
        body_rotation: UnitQuaternion::identity(),
    }
}

/// Quail X4, the printed 500 mm quad of the maiden hover (#411), in RealFlight: the model in
/// [`quail-x4-model`](https://github.com/wboayue/quail-x4-model)'s `exports/rfx/quail_x4.RFX`.
///
/// Its channels and spins are the [`quadcopter_x`]'s, so it shares that airframe's mixer and
/// mapping. Its props give thrust as command^1.50
/// ([`quail-x4-thrust`](https://github.com/wboayue/lapwing/blob/main/docs/findings/quail-x4-thrust.md)),
/// so the stabilizer's `thrust_curve_exponent` is 1/1.50. Its roll and pitch rate P and I are
/// RealFlight's autotune's, and their D is picked on RealFlight figure-eights, between the loop's
/// 10 Hz ringing in fast turns and a slower wobble
/// ([`quail-x4-rate-ringing`](https://github.com/wboayue/lapwing/blob/main/docs/findings/quail-x4-rate-ringing.md)); its
/// angle gains are the sim autotune's on `lapwing-sim`'s `airframes::quail_x4`, a model sized
/// from the `.RFX` and those measurements; yaw and heading are the sim quads' (`quad_x`'s). The
/// model has no yaw trim: all four props carry their back torque, where the QuadCopterX's
/// front right doesn't.
///
/// # Examples
///
/// ```
/// use lapwing_sitl_realflight::airframes;
///
/// let airframe = airframes::quail_x4();
/// assert_eq!(airframe.mapping, airframes::quadcopter_x().mapping);
/// ```
pub fn quail_x4() -> CopterAirframe {
    let defaults = CopterStabilizerConfig::default();
    // P and I: the medians of four RealFlight autotunes (#959), which tune D 0.030–0.040. D 0.06 is
    // picked by flight, between that and a hand tune's 0.0981: in the figure-eight's fast turns,
    // higher D brings back the loop's 10 Hz ringing, and lower wobbles more at 2–7 Hz. Against the
    // hand tune (P 0.756, I 0.54), the moments above 5 Hz halve (SD 0.13 and 0.14 against 0.26 and
    // 0.27, three runs each), but the rates move 20–28% more at 2–7 Hz. No motor reached 0 on it;
    // on the autotune's D one did in turns, two runs of three.
    // Higher P: faster rate steps, more ringing (at 1.08, with the hand tune's D, SD 0.37 and a
    // motor at 0; at 2.70 a hover wobbles at 4–5 Hz, #956). Hover rate steps rise in 181–186 ms
    // to 0.92, against the autotune's D's 83–87 ms to 0.97 (#979).
    let roll_rate = Gains {
        p: 0.772971,
        i: 0.154594,
        d: 0.06,
    };
    let pitch_rate = Gains {
        p: 0.785888,
        i: 0.157178,
        d: 0.06,
    };
    // Angle D 1.0: the one these rate gains and angle P flew with in RealFlight (#956, #979). Angle P 5
    // wobbles less in fast turns but tracks the tilt worst; 7 barely helps (#979).
    let angle_roll_pitch = Gains {
        p: 9.0,
        d: 1.0,
        ..defaults.attitude.roll_gains
    };
    let quadcopter_x = quadcopter_x();
    Airframe {
        guidance: CopterGuidanceConfig {
            altitude: AltitudeControllerConfig {
                // The motor command that carries the weight, 0.485 (56 s of steady RealFlight
                // hover at 5 m on these gains), through the mixer's 0.9 thrust factor and the
                // 1/1.50 thrust curve: (0.485 / 0.9)^1.50 (#956).
                hover_thrust: 0.396,
                // As the QuadCopterX's: thrust linear in the setpoint on both.
                gains: SQUARE_ROOT_ALTITUDE_GAINS,
                ..CopterGuidanceConfig::default().altitude
            },
            ..CopterGuidanceConfig::default()
        },
        stabilizer: CopterStabilizerConfig {
            thrust_curve_exponent: 1.0 / 1.50,
            body_rate: BodyRateControllerConfig {
                roll_gains: roll_rate,
                pitch_gains: pitch_rate,
                yaw_gains: Gains {
                    p: 1.5,
                    ..defaults.body_rate.yaw_gains
                },
                ..defaults.body_rate
            },
            attitude: AttitudeControllerConfig {
                roll_gains: angle_roll_pitch,
                pitch_gains: angle_roll_pitch,
                ..defaults.attitude
            },
            yaw: YawControllerConfig {
                gains: Gains {
                    p: 3.5,
                    i: 0.0,
                    d: 0.0,
                },
                ..defaults.yaw
            },
            ..defaults
        },
        mixer: quadcopter_x.mixer,
        mapping: quadcopter_x.mapping,
        body_rotation: quadcopter_x.body_rotation,
    }
}

/// 4× core's altitude gains, for an airframe on the square-root thrust curve whose hover was
/// flown on the squared one: the squared curve made thrust go as setpoint⁴ on quadratic props,
/// so the altitude loop answered 4× harder at hover than its gains say, and these give the same
/// response on thrust linear in the setpoint (#360, #759). Near ArduPilot's defaults,
/// `PSC_POSZ_P` 1 into `PSC_VELZ_P` 5 (P 5, D 5). Lower: softer holds, deeper sinks braking a
/// descent onto a waypoint.
const SQUARE_ROOT_ALTITUDE_GAINS: Gains = Gains {
    p: 6.0,
    i: 0.8,
    d: 8.0,
};

/// The setpoint on core's square-root thrust curve that runs the motors at the command
/// `squared_setpoint` ran them at on the squared curve: the command goes as √s on one and s² on
/// the other, so s⁴. The eXplora's and the Titan Cobra's thrusts were flown on the squared
/// curve, and their RealFlight props are near quadratic (command^1.77–1.83,
/// `docs/findings/vtol-thrust-curves.md`), which the square root linearizes.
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

/// The eXplora's thrusts as flown on the squared curve: hover, the floor, the tilt boost's
/// ceiling, plane cruise, and the transitions (each one's flights are at its use).
const EXPLORA_HOVER_THRUST_ON_SQUARED_CURVE: f32 = 0.87;
const EXPLORA_MIN_THRUST_ON_SQUARED_CURVE: f32 = 0.65;
const EXPLORA_MAX_BOOST_THRUST_ON_SQUARED_CURVE: f32 = 0.9;
const EXPLORA_CRUISE_THRUST_ON_SQUARED_CURVE: f32 = 0.85;
const EXPLORA_FORWARD_THRUST_ON_SQUARED_CURVE: f32 = 0.9;
const EXPLORA_BACK_THRUST_ON_SQUARED_CURVE: f32 = 0.75;
/// The eXplora's sink guard as flown on the squared curve: past `sink_limit_mps` (1 m/s),
/// 0.15 per m/s, so 0.95 at a 3 m/s sink; mapped, it keeps the floor and the 3 m/s point.
const EXPLORA_SINK_GAIN_ON_SQUARED_CURVE: f32 = 0.15;
const EXPLORA_SINK_SPAN_MPS: f32 = 2.0;

/// The eXplora's least plane airspeed, in m/s: a guess until plane flights measure it (#124).
const EXPLORA_MIN_AIRSPEED_MPS: f32 = 9.0;

/// The eXplora's most plane airspeed, in m/s: just under the 18.9 m/s it tops out at, level at
/// full thrust in RealFlight, as ArduPilot's `AIRSPEED_MAX` advises. At 18 m/s it holds its
/// height on a thrust setpoint of 0.90, rising to 0.96 as the flight goes on. Higher: past its
/// top speed, a fast leg gives up height for the missing speed (11 m on a 24 m/s leg,
/// `docs/findings/explora-top-speed.md`).
const EXPLORA_MAX_AIRSPEED_MPS: f32 = 18.0;

/// The [eXplora VTOL](https://github.com/robustini/eXploraVTOL/tree/main/simulation) tailsitter
/// in RealFlight: two motors on the wing and two elevons, hovering nose up.
///
/// - **Mixer:** [`TableMixer::tailsitter_2p`], whose factors are in the airplane body
///   frame (x the nose).
/// - **Mapping:** motors 0/1 (left/right) on channels 6/5, elevons (servos 0/1) on channels
///   1/2 (RealFlight numbering; 5/4 and 0/1 here), the left elevon reversed (captures: #120,
///   #121). A sweep of every other channel (3, 4, 7–12; 2, 3, 6–11 here) moved nothing: the
///   model has no other surfaces, so sending them 0.0 is harmless (#271).
/// - **Body rotation:** +90° pitch. RealFlight's frame for this model is hover-level (sitting
///   on its tail reads level), and the vehicle's is the airplane's, so hover reads pitch 90°.
/// - **Thrust:** core's square-root curve, which linearizes its near-quadratic props
///   (`docs/findings/vtol-thrust-curves.md`); each thrust below was flown on the squared curve
///   and keeps its motor command here (its setpoint to the fourth power), and the altitude loop's
///   gains keep its hover response.
/// - **Thrust limits:** the elevons hold the nose up only in the propwash, and a sink turns
///   the airflow against it (flight data: #123). A floor (motor 0.38, below the 0.68 hover) and
///   a sink guard (past 1 m/s) keep the propwash; the tilt boost stops at motor 0.73, leaving
///   motor headroom for differential thrust. Waypoint descents are held to 2 m/s, where the nose
///   tracks its setpoint as at 1.5 m/s (#653).
///
/// Fly it with [`TailsitterGuidance`](lapwing::guidance::vtol::TailsitterGuidance) and
/// [`TailsitterStabilizer`](lapwing::stabilizers::vtol::TailsitterStabilizer), as the
/// tailsitter examples do: hover runs the copter controllers in the tailsitter
/// [`View`](lapwing::View), where hover is level; forward flight runs the plane
/// controllers in the airplane frame.
///
/// - **Hover:** gains in the view's axes (roll: tilting sideways, yaw: turning about the
///   vertical), hand-tuned from stick pulses and low-throttle descents (flight data: #123,
///   #328). View pitch is capped at 85° for the forward ramp; sticks at 30°.
/// - **Plane and transition:** starting values (cruise throttle, airspeeds, thrusts) until
///   plane flights measure them (#124). The plane side uses the hover thrust curve, so a
///   handoff keeps the motor commands continuous.
///
/// How each value is tuned: the
/// [tailsitter tuning guide](https://github.com/wboayue/lapwing/blob/main/docs/tuning/tailsitter.md).
///
/// # Examples
///
/// ```
/// use lapwing_sitl_realflight::airframes;
///
/// let airframe = airframes::explora_vtol();
/// assert_eq!(airframe.mapping.motors[..2], [Some(5), Some(4)]);
/// assert_eq!(airframe.mapping.servos[..2], [Some(0), Some(1)]);
/// ```
pub fn explora_vtol()
-> Airframe<TailsitterGuidanceConfig, TailsitterStabilizerConfig, TableMixer<4>> {
    let gains = |p, i, d| Gains { p, i, d };
    let rate_defaults = PlaneRateControllerConfig::default();
    Airframe {
        guidance: TailsitterGuidanceConfig {
            hover: CopterGuidanceConfig {
                altitude: AltitudeControllerConfig {
                    // The thrust the altitude loop needs, before its tilt boost, depends on
                    // the hover: on the squared curve, 0.94 sinking slowly near still, 0.91 on
                    // a level 3 m/s leg along the span, 0.79 belly first at the 27° tilt cap,
                    // where the wing's face lifts. 0.87 there leaves each within the integral's
                    // ±1 m/s² (0.8 near still, −0.95 belly first). Higher: belly-first legs
                    // ride high past the integral's reach; lower: still holds sag past it
                    // (`docs/findings/explora-thrust.md`). Here 0.573: motor 0.681.
                    hover_thrust: on_square_root_curve(EXPLORA_HOVER_THRUST_ON_SQUARED_CURVE),
                    gains: SQUARE_ROOT_ALTITUDE_GAINS,
                    ..CopterGuidanceConfig::default().altitude
                },
                // The elevons hold the nose up only in the propwash, and a sink of a few m/s
                // turns the airflow against it and drops the nose, whatever the floor. The
                // floor keeps some propwash (0.65 on the squared curve, motor 0.380, about a
                // third of hover thrust); the sink guard brings thrust back toward hover past a
                // 1 m/s sink (0.65 + 0.15 · 2 m/s = 0.95 at 3 m/s on the squared curve; here
                // 0.179 + 0.318 · 2 = 0.815).
                thrust: ThrustLimits {
                    min_thrust: on_square_root_curve(EXPLORA_MIN_THRUST_ON_SQUARED_CURVE),
                    sink_limit_mps: 1.0,
                    sink_gain: (on_square_root_curve(
                        EXPLORA_MIN_THRUST_ON_SQUARED_CURVE
                            + EXPLORA_SINK_GAIN_ON_SQUARED_CURVE * EXPLORA_SINK_SPAN_MPS,
                    ) - on_square_root_curve(EXPLORA_MIN_THRUST_ON_SQUARED_CURVE))
                        / EXPLORA_SINK_SPAN_MPS,
                    // At full boost the motor pair saturates and differential thrust (view
                    // roll) can only push one way, so a roll can't be stopped (#123).
                    max_boost_thrust: on_square_root_curve(
                        EXPLORA_MAX_BOOST_THRUST_ON_SQUARED_CURVE,
                    ),
                },
                // A new leg along the span asked for 20° of view roll in one tick, which
                // differential thrust overshot to 35°; shaped at 1 m/s², the request starts at
                // about 8° and the roll peaks at 11° (#418).
                lateral: LateralControllerConfig {
                    max_accel_mps2: 1.0,
                    ..LateralControllerConfig::default()
                },
                // Full stick at the stabilizer's 30° tilt.
                max_stick_angles_rad: Vec2::new(PI / 6.0, PI / 6.0),
                // Higher: faster descents, and a longer brake onto the waypoint at
                // `descent_accel_mps2`, where the nose lags. At 2 m/s the nose tracks as at
                // ArduPilot's and PX4's 1.5 (`WP_SPD_DN`,
                // `MPC_Z_V_AUTO_DN`) in calm air, 5 km/h wind and after a back transition;
                // at 2.5 the calm arrival lags further (`docs/findings/explora-descent-limit.md`).
                // A limit of the pitch tune: the hand tune's swung from 2.5
                // (`docs/findings/explora-descent-swing.md`).
                max_descent_mps: 2.0,
                // Holds the heading on waypoint legs, and never yields it to the wind: facing
                // a leg flies it belly first, the wing's flat face into the airflow, and the
                // hover legs above are flown with the heading held (#418). Turning a wingtip
                // into the wind is `wind_heading_min_mps`'s job (#470).
                waypoint_yaw_radps: 0.0,
                heading_yield_s: 0.0,
                // The eXplora's: the tilt steps between lateral loop runs. Ramped over the
                // period, its lag lifts the sim's soft pitch tune's held 1.5 m/s descent swing
                // from 0.83° to 1.04°, past RealFlight's held 0.04–0.9° (#970).
                tilt_ramp_share: 0.0,
                // The rate that turned the wing 90° in 3 mph wind without losing the hold
                // (#417).
                heading_rate_radps: 30.0_f32.to_radians(),
                // Holds and lands with a wingtip into the wind: belly into RealFlight's 2 m/s
                // wind it pinned the 27° tilt cap and drifted 47 m in a 60 -> 20 m descent;
                // turned, it drifted under 1.5 m (#470). Belly-on, the estimate's direction
                // settles within 10° of the 15° it needs by 4 s into the climb.
                wind_heading_min_mps: 1.0,
                // Fitted against RealFlight's own wind (2.1-2.3 m/s, 8 headings at 40 m, 0.2 s
                // means): the push is linear in the air's speed, a wing in its propwash,
                // at 4.76/s across the belly (R² 0.98, residual 0.45 m/s²); a v² term fits no
                // better. Along the span it is 0.22/s with a wingtip into the wind and 0.26-0.30
                // elsewhere; 0.24 read both check flights within 4° and 22% of the truth, where
                // the overall fit's 0.27 read a wingtip wind 30% slow (#473).
                wind: WindConfig {
                    momentum_per_s: Vec2::new(4.76, 0.24),
                    force_noise_mps2: 0.45,
                    ..WindConfig::default()
                },
                ..CopterGuidanceConfig::default()
            },
            plane: PlaneGuidanceConfig {
                // Level cruise held at 14–15 m/s with the stick at 0.85–0.89 on the squared
                // curve (#124): motor 0.650.
                cruise_thrust: on_square_root_curve(EXPLORA_CRUISE_THRUST_ON_SQUARED_CURVE),
                // Core's 0.2 floor as the squared curve flew it: motor 0.036.
                min_thrust: on_square_root_curve(PlaneGuidanceConfig::default().min_thrust),
                // Core's, as the squared curve moved the motors near cruise.
                climb_thrust_per_rad: PlaneGuidanceConfig::default().climb_thrust_per_rad
                    * square_root_curve_slope(EXPLORA_CRUISE_THRUST_ON_SQUARED_CURVE),
                tecs: TecsConfig {
                    min_airspeed_mps: EXPLORA_MIN_AIRSPEED_MPS,
                    max_airspeed_mps: EXPLORA_MAX_AIRSPEED_MPS,
                    ..TecsConfig::default()
                },
                ..Default::default()
            },
            transition: TransitionConfig {
                // Above a script's hover climb: its first leg is reached on horizontal distance,
                // before the climb ends (#124).
                min_height_m: 20.0,
                // Half the scripts' 30 m plane legs: room for the back transition's loss
                // below it (3.9 m at a 4.6 m/s sink on the sim eXplora, #450).
                plane_min_height_m: 15.0,
                // A slower nose-up, handing over closer to vertical (PX4 hands over at 15°):
                // at 50°/s and 45° it reached hover at 11 m/s and ballooned 10 m, and the hover
                // side cut thrust to descend and tumbled for 8 s (#343).
                back_rate_radps: 25f32.to_radians(),
                back_done_rad: 20f32.to_radians(),
                // The plane side's minimum airspeed: completing at 45° and 1.5 m/s, the wing
                // sank 6 m while it gained speed (#124).
                min_airspeed_mps: EXPLORA_MIN_AIRSPEED_MPS,
                // More than hover (0.87 on the squared curve, as this 0.9): lift drops as the
                // nose tilts over, until the wing flies.
                forward_thrust: on_square_root_curve(EXPLORA_FORWARD_THRUST_ON_SQUARED_CURVE),
                // Below cruise, so the slow nose-up turns speed into a slowdown more than a
                // climb: on the squared curve, 0.75 is the lowest thrust that hands over
                // without sinking, climbing 9 m (18 m at 0.84; at 0.6 the elevons lost the
                // propwash and the nose wallowed, #343).
                back_thrust: on_square_root_curve(EXPLORA_BACK_THRUST_ON_SQUARED_CURVE),
                // Core's sink guard on the ramp, as the squared curve moved the motors near
                // the back thrust.
                back_sink_gain: TransitionConfig::default().back_sink_gain
                    * square_root_curve_slope(EXPLORA_BACK_THRUST_ON_SQUARED_CURVE),
                ..Default::default()
            },
        },
        stabilizer: TailsitterStabilizerConfig {
            hover: CopterStabilizerConfig {
                body_rate: BodyRateControllerConfig {
                    // The rate and angle gains are RealFlight's autotune of the hover at the
                    // default 40 Hz gyro filter (`copter-autotune-realflight --airframe
                    // explora`), each the median of three runs (#1053).
                    //
                    // Differential thrust (the mixer's airplane yaw, 0.25 per unit moment):
                    // weak and slow, 14 rad/s² per unit moment after 16-20 ms and a 107-114 ms
                    // motor lag. D cancels 60 ms of that lag at the design's P 0.67, which the
                    // step search then raised (`docs/findings/explora-roll-lag.md`). Higher P:
                    // faster rate steps, 5% over their target by 1.07 (#1053).
                    roll_gains: gains(0.949564, 0.189913, 0.040518),
                    // Elevons (full range per unit moment): 17-23 rad/s² after 8-16 ms. Higher P:
                    // faster steps, on a design whose delay reads a tick or two apart run to
                    // run. Sinking, the airflow pushes the nose over; the integral holds 0.29 of
                    // moment, and P the rest: descents at 2 m/s hold the nose (#1053).
                    pitch_gains: gains(1.429408, 0.285882, 0.0),
                    // The elevons apart (airplane roll), firm in a still hover and faded by
                    // `yaw_fade` through the forward ramp. Higher P: yaw rate steps end nearer
                    // their request, 0.80 of it at 1.02 and 0.88 here (#1053).
                    yaw_gains: gains(1.8871, 0.5661, 0.0),
                    // The trim each I term held when it was tuned: its I gain × 1 rad of
                    // error, the larger of roll's and pitch's (#374).
                    max_integral: 0.29,
                    yaw_max_integral: 0.57,
                    ..BodyRateControllerConfig::default()
                },
                attitude: AttitudeControllerConfig {
                    // 5° steps rise in 0.41 s in roll, 0.17 s in pitch, at most 4% over
                    // (#1053).
                    roll_gains: gains(2.872635, 0.0, 0.0),
                    pitch_gains: gains(9.0, 0.0, 0.0),
                    max_integral: 100.0,
                    // 30° of view roll and pitch; the forward ramp flies past it, to 80°, which
                    // the quaternion attitude error flies cleanly (#124).
                    max_angles_rad: Vec2::new(PI / 6.0, PI / 6.0),
                    max_rate_radps: Vec2::new(2.0, 2.0),
                    ..AttitudeControllerConfig::default()
                },
                // Core's square root, which linearizes its props (command^1.77,
                // `docs/findings/vtol-thrust-curves.md`).
                // The default 40 Hz gyro low-pass, which the autotune tuned on (#539).
                ..Default::default()
            },
            // The elevons bite harder as the forward ramp gains airspeed: unfaded, yaw rate P
            // 1.655 rang them to 0.95 of their travel by 8.4 m/s (#1064). The start clears the
            // 3.8 m/s its calm hover legs reach; its descents in a 2.3 m/s wind reach 4.45 m/s,
            // where yaw flies 0.81 of its gains (#1053). From 5 m/s the elevons rang up to 0.13
            // on one calm ramp of three (#1064). At the floor yaw flies P 0.94, under the 1.02
            // that flew the ramp quiet unfaded.
            yaw_fade: YawFadeConfig {
                start_mps: 4.0,
                floor: 0.5,
            },
            plane: PlaneStabilizerConfig {
                // The plane design's (`StagePlan::plane_design`), each gain the median of
                // three RealFlight runs at 14 m/s and cruise thrust (#535).
                rate: PlaneRateControllerConfig {
                    // Roll is all damping (23/s, no stiffness) on a strong elevon (183 rad/s²
                    // per unit moment), so feedforward carries a roll rate and P only trims
                    // it: 8°/s steps rise in 55–60 ms, 6% over. Higher P or FF: more overshoot.
                    roll: RateGains {
                        p: 0.0229,
                        i: 0.08,
                        ff: 0.1279,
                    },
                    // Pitch is stiff (69–93/s² of weathercock) and barely damped (0–1.3/s), so
                    // P does the work and FF almost none: steps rise in 70–90 ms, 4% over.
                    // I 0.63 (one run 1.26) holds the rate against that stiffness. Higher P:
                    // less damped.
                    pitch: RateGains {
                        p: 0.29,
                        i: 0.63,
                        ff: 0.006,
                    },
                    // The nose-up moment of level flight at 14 m/s (#342, run 0); the plane
                    // design's fits read 0.089 (#535).
                    trim: Vec3::new(0.0, 0.09, 0.0),
                    ..rate_defaults
                },
                // How fast the attitude loops close an angle error, in s: 5° steps rise in
                // 440 ms in roll, 420 ms in pitch, without overshoot (#535). Lower: faster,
                // until the rate loop can't follow.
                time_constant_s: Vec2::new(0.226, 0.226),
                // The hover side's thrust curve, so a handoff keeps the motor commands
                // continuous.
                thrust_curve_exponent: CopterStabilizerConfig::default().thrust_curve_exponent,
                // A guess until plane flights measure it (#124).
                trim_airspeed_mps: 14.0,
                min_airspeed_mps: EXPLORA_MIN_AIRSPEED_MPS,
                max_airspeed_mps: EXPLORA_MAX_AIRSPEED_MPS,
                ..Default::default()
            },
        },
        mixer: TableMixer::tailsitter_2p(),
        mapping: ActuatorMapping {
            // Left motor on channel 6, right on 5.
            motors: [Some(5), Some(4), None, None, None, None, None, None],
            servos: [Some(0), Some(1), None, None, None, None, None, None],
            // The elevon channels run opposite ways; the left one is reversed.
            reversed_servos: [true, false, false, false, false, false, false, false],
            ..Default::default()
        },
        body_rotation: UnitQuaternion::from_euler_angles(0.0, PI / 2.0, 0.0),
    }
}

/// How the eXplora flies scripted maneuvers (lapwing-sitl's
/// `ScriptCommander::with_maneuver_config`): rolls and loops at full thrust, doublets at its
/// plane cruise thrust, so a doublet measures the rate loop in the propwash the elevons see in
/// level flight (#342).
///
/// # Examples
///
/// ```
/// use lapwing_sitl_realflight::airframes;
///
/// let maneuvers = airframes::explora_maneuvers();
/// assert_eq!(
///     maneuvers.cruise_thrust,
///     airframes::explora_vtol().guidance.plane.cruise_thrust
/// );
/// ```
pub fn explora_maneuvers() -> ManeuverConfig {
    ManeuverConfig {
        cruise_thrust: explora_vtol().guidance.plane.cruise_thrust,
        ..ManeuverConfig::default()
    }
}

/// The plane tune hold the eXplora's plane autotune flies (`plane-autotune-realflight`): its
/// cruise thrust, the pitch trimmed toward `trim_airspeed_mps`, and a hover to recover to. The
/// thrust trim is core's as the squared thrust curve moved the motors near cruise, so the hold
/// holds its height as it did in the autotunes its plane gains come from (#535, #759).
///
/// # Examples
///
/// ```
/// use lapwing_sitl_realflight::airframes;
///
/// let hold = airframes::explora_tune_hold(14.0);
/// assert_eq!(hold.thrust, airframes::explora_vtol().guidance.plane.cruise_thrust);
/// assert!(hold.validate().is_ok());
/// ```
pub fn explora_tune_hold(trim_airspeed_mps: f32) -> PlaneTuneHoldConfig {
    let core = PlaneTuneHoldConfig::new(
        explora_vtol().guidance.plane.cruise_thrust,
        trim_airspeed_mps,
    );
    let slope = square_root_curve_slope(EXPLORA_CRUISE_THRUST_ON_SQUARED_CURVE);
    PlaneTuneHoldConfig {
        thrust_per_m: core.thrust_per_m * slope,
        max_thrust_trim: core.max_thrust_trim * slope,
        recover_to: FlightRegime::Copter,
        ..core
    }
}

/// The share of the full pusher the Titan Cobra's forward thrust gain (1.2) and core's
/// transition pusher defaults are flown at: the pusher commands of its flights (#433, #448).
const COBRA_PUSHER_SHARE: f32 = 0.9;

/// The Titan Cobra's lift-rotor mixer thrust factor: twice the default moment headroom, a
/// unit moment moving each motor ±0.2. The nose-heavy hover holds a steady 0.38 nose-up
/// moment; at the default 0.9 (±0.1 per unit) that left 0.62 for a step, and nose-up clipped
/// 15× as often as nose-down in an autotune (#438). The Alia's mixer takes the same (#440).
const COBRA_THRUST_FACTOR: f32 = 0.8;

/// The Titan Cobra's mixer: its lift rotors at [`COBRA_THRUST_FACTOR`], with `MixerConfig`'s
/// default yaw ratio (2.5), which holds its heading (#433).
const COBRA_MIXER: MixerConfig = MixerConfig {
    thrust_factor: COBRA_THRUST_FACTOR,
    yaw_ratio: 2.5,
};

/// The motor command the Titan Cobra's lift rotors hover at: linear thrust 0.79 at the default
/// thrust factor on the squared curve, 0.9 · 0.79², from a steady 0.7 m/s descent (#433).
/// ArduPilot's hover, 0.322 of full thrust (`Q_M_THST_HOVER`), agrees: √0.322 = 0.57 on
/// RealFlight's squared props, and so do its open-loop liftoffs, 0.555
/// (`docs/findings/vtol-thrust-curves.md`).
const COBRA_HOVER_MOTOR: f32 = 0.9 * 0.79 * 0.79;

/// The Titan Cobra's least plane airspeed, in m/s: the model's `ARSPD_FBW_MIN`.
const COBRA_MIN_AIRSPEED_MPS: f32 = 11.0;

/// The Titan Cobra's most plane airspeed, in m/s: held level on 0.83 of the pusher in RealFlight
/// (`docs/findings/titan-cobra-top-speed.md`), above the model's own `ARSPD_FBW_MAX` of 18.
const COBRA_MAX_AIRSPEED_MPS: f32 = 24.0;

/// The ArduPilot SITL_Models
/// [Titan Cobra VTOL](https://github.com/ArduPilot/SITL_Models/tree/master/RealFlight/Released_Models/QuadPlanes/Titan_Cobra_VTOL)
/// in RealFlight: a lift+cruise quadplane, four fixed lift rotors, a pusher, ailerons, and an
/// A-tail.
///
/// - **Mixer:** [`TableMixer::quadplane_vtail`] at thrust factor 0.8, a unit moment moving
///   each lift rotor ±0.2: twice the default's room for the nose-heavy trim (#438). Its lift
///   rotors are in [`TableMixer::quad_x`]'s order, so a copter wiring (the autotune) flies them
///   on `quad_x` at this config with this mapping.
/// - **Mapping** (channels 0-based; RealFlight numbering is one higher), from a channel sweep
///   and hops on the ground (#433):
///
///   | Slot | Channel | Actuator |
///   |---|---|---|
///   | motor 0 | 6 | front-left lift rotor, clockwise from above |
///   | motor 1 | 4 | front-right, counterclockwise |
///   | motor 2 | 5 | rear-left, counterclockwise |
///   | motor 3 | 7 | rear-right, clockwise |
///   | motor 4 | 2 | pusher |
///   | servo 0 | 0 | ailerons |
///   | servo 1 | 3 | right A-tail panel (a V-tail's left ruddervator) |
///   | servo 2 | 1 | left A-tail panel (a V-tail's right ruddervator) |
///
///   No surface is reversed: ArduPilot drives these channels unreversed through its V-tail
///   mixer, right panel (elevator + rudder)/2, left (elevator − rudder)/2
///   (`Plane::channel_function_mixer`, ArduPilot `b032bcbde3`), with positive aileron,
///   elevator, and rudder outputs rolling right, raising the nose, and yawing right
///   (SITL `Plane::getTorque` on its default `c_l_deltaa`, `c_m_deltae`, and `c_n_deltar`);
///   the rows of [`TableMixer::quadplane_vtail`] match. In flight at 12–16 m/s, a 0.3 cruise
///   moment on each axis and sign pushed the way the mixer expects (`surface-probe-realflight`,
///   #433).
///   Both tail panels are trimmed +0.2 (`SERVO2_TRIM`, `SERVO4_TRIM` 1600).
/// - **Body rotation:** identity; RealFlight's frame for this model is the airplane's.
///
/// Fly it with [`QuadPlaneGuidance`](lapwing::guidance::vtol::QuadPlaneGuidance) and
/// [`QuadPlaneStabilizer`](lapwing::stabilizers::vtol::QuadPlaneStabilizer).
///
/// - **Hover:** every rate and angle gain from the RealFlight design search at thrust factor
///   0.8: at 250 Hz every loop's step test rises, and every rate and pitch step settles. Roll
///   angle steps overshoot 0.04–0.11 on the + side, varying from run to run: late in each 1.5 s
///   step the Cobra rolls into its sideways drift, which no hover gain tried removes without a
///   cost (`docs/findings/titan-cobra-hover-roll-in.md`). The model is nose-heavy on its
///   lift rotors: with equal front and rear thrust a hop pitched nose down at 155°/s (#433),
///   and a level hover holds front motors at 0.61 and rear at 0.54 (#438), so the pitch rate
///   loop holds a steady nose-up moment: 0.37 of the default mixer's range, 0.18–0.19 of this
///   one's (#438, #538).
/// - **Plane and transition:** core defaults, with the upstream ArduPilot parameter file's
///   airspeeds, trim pitch, and cruise throttle (`TitanCobraVTOL.param`); the forward
///   transition hands over to the wing at its minimum airspeed, as ArduPilot does. A lap
///   (`flights/cobra_transition_lap.csv`) transitions in 8.9 s within 29.0–29.5 m, holds
///   28.9–30.7 m in plane, and transitions back in 5.5 s within 29.9–30.9 m (#538).
/// - **Pusher:** the forward thrust gain (1.08) and the transition's pusher cap (0.9) and slew
///   (0.297/s) are the pusher commands the flights below ran, 0.9 of the gain 1.2 and of
///   core's transition defaults (#433, #448).
/// - **Copter legs:** brake along a curve at 1.2 m/s² (`GUID_LAT_BRK`): uncapped 300 m legs
///   stop 3 m short to 0.1 m past. The linear position loop starts braking at 16.7 m/s only
///   34 m out and overshoots 15–20 m (#488).
/// - **Forward thrust:** on in copter flight (gain 1.08): on a 100 m copter leg ahead the
///   pusher keeps the nose within 7° of level, and the leg loses 0.5 m and climbs 1.4 m at
///   most; without it the nose goes 33° down and the leg loses 4.7 m and balloons 6.4 m
///   (#433).
///
/// # Examples
///
/// ```
/// use lapwing::guidance::vtol::QuadPlaneGuidance;
/// use lapwing::stabilizers::vtol::QuadPlaneStabilizer;
/// use lapwing_sitl_realflight::airframes;
///
/// let airframe = airframes::titan_cobra();
/// let guidance = QuadPlaneGuidance::new(airframe.guidance);
/// let stabilizer = QuadPlaneStabilizer::new(airframe.stabilizer);
/// assert_eq!(airframe.mapping.motors[4], Some(2)); // the pusher
/// ```
pub fn titan_cobra() -> Airframe<QuadPlaneGuidanceConfig, QuadPlaneStabilizerConfig, TableMixer<8>>
{
    let gains = |p, i, d| Gains { p, i, d };
    let defaults = QuadPlaneGuidanceConfig::default();
    Airframe {
        guidance: QuadPlaneGuidanceConfig {
            hover: CopterGuidanceConfig {
                altitude: AltitudeControllerConfig {
                    // The linear thrust that runs the lift rotors at the hover command through
                    // the square-root thrust curve and the mixer's thrust factor: 0.493.
                    hover_thrust: (COBRA_HOVER_MOTOR / COBRA_THRUST_FACTOR).powi(2),
                    gains: SQUARE_ROOT_ALTITUDE_GAINS,
                    ..defaults.hover.altitude
                },
                lateral: LateralControllerConfig {
                    // Uncapped 300 m legs at 16 m/s stop 3 m short to 0.1 m past their waypoints
                    // (#488). The linear loop, braking from 34 m out, overshot 15–20 m. At 1.5
                    // one stop went 5.5 m past: the velocity I holds the pusher on past the
                    // curve, and the pitch lags its setpoint by 8–10°.
                    brake_mps2: 1.2,
                    ..defaults.hover.lateral
                },
                ..defaults.hover
            },
            plane: PlaneGuidanceConfig {
                // `TRIM_PITCH_CD` 420.
                trim_pitch_rad: 4.2f32.to_radians(),
                // `TRIM_THROTTLE` 47 on a linear pusher curve.
                cruise_thrust: 0.47,
                // ArduPilot's TECS defaults, as the model's params leave them.
                tecs: TecsConfig {
                    min_airspeed_mps: COBRA_MIN_AIRSPEED_MPS,
                    max_airspeed_mps: COBRA_MAX_AIRSPEED_MPS,
                    ..TecsConfig::default()
                },
                ..defaults.plane
            },
            // Copter legs lose 0.5 m with it, 4.7 m without (rustdoc above, #433); PX4's limit
            // is 20 m (`VT_QC_T_ALT_LOSS`).
            forward: ForwardThrustConfig {
                gain: COBRA_PUSHER_SHARE * 1.2,
                ..defaults.forward
            },
            transition: LiftTransitionConfig {
                // ArduPilot starts the forward lift ramp past `ARSPD_FBW_MIN`
                // (`SLT_Transition::update`), 11 for this model; core's 9 is ArduPilot's default
                // (`AIRSPEED_FBW_MIN`).
                min_airspeed_mps: COBRA_MIN_AIRSPEED_MPS,
                forward_thrust: COBRA_PUSHER_SHARE * defaults.transition.forward_thrust,
                pusher_slew_per_s: COBRA_PUSHER_SHARE * defaults.transition.pusher_slew_per_s,
                // Half the scripts' 30 m plane legs: room for the back transition's loss
                // below it (1.9 m at a 3.5 m/s sink on the sim quadplane, #450).
                plane_min_height_m: 15.0,
                ..defaults.transition
            },
            ..defaults
        },
        stabilizer: QuadPlaneStabilizerConfig {
            hover: CopterStabilizerConfig {
                // Every gain below: the RealFlight design search (`copter-autotune-realflight
                // --airframe titan-cobra`, 250 Hz). Step tests on this set rise in 76 ms (roll
                // rate), 86 ms (pitch rate), 466 ms (yaw rate), 161 ms (roll angle) and 198 ms
                // (pitch angle, overshoot 0.04) (#538). Roll angle overshoots 0.04–0.11 on the +
                // side from run to run, as the Cobra rolls into its drift late in the step; a
                // larger rate I or angle P costs more than it buys
                // (`docs/findings/titan-cobra-hover-roll-in.md`).
                body_rate: BodyRateControllerConfig {
                    // D 0: the fit puts the motor lag under a tick, inside the 36–40 ms delay
                    // (#563); the hand tune's D 0.0123 on pitch slowed the rate loop's rise to
                    // 175 ms (#538).
                    roll_gains: gains(0.4847, 0.0969, 0.0),
                    pitch_gains: gains(0.3970, 0.0794, 0.0),
                    yaw_gains: gains(1.8091, 0.5427, 0.0),
                    // The nose-heavy hover needs a steady 0.18–0.19 nose-up moment; 0.29 holds
                    // it with about 50% margin. The trim each I term held when it was tuned:
                    // its I gain × 3 rad of error, the larger of roll's and pitch's (#374).
                    max_integral: 0.29,
                    // Its I gain × 1 rad (#374).
                    yaw_max_integral: 0.54,
                    ..BodyRateControllerConfig::default()
                },
                attitude: AttitudeControllerConfig {
                    roll_gains: gains(7.1338, 0.0, 0.1),
                    pitch_gains: gains(6.5084, 0.0, 0.1),
                    max_integral: 100.0,
                    max_angles_rad: Vec2::new(PI / 4.0, PI / 4.0),
                    max_rate_radps: Vec2::new(3.0, 3.0),
                    ..AttitudeControllerConfig::default()
                },
                // Core's square root, which linearizes its lift rotors (command^1.83,
                // `docs/findings/vtol-thrust-curves.md`).
                ..Default::default()
            },
            plane: PlaneStabilizerConfig {
                // The plane design's (`StagePlan::plane_design`), each gain the median of
                // three RealFlight runs at 14 m/s and cruise thrust (#768).
                rate: PlaneRateControllerConfig {
                    // Roll is all damping (17.6–20.9/s, no stiffness) on weak ailerons
                    // (30–35 rad/s² per unit moment), and a banked Cobra rolls further in
                    // (roll-in 6.9–8.4/s²), which a large I holds. The design sets FF so that
                    // an 8°/s rate step ends at most 5% fast; at I 5.01 the I alone nearly
                    // does, so FF lands near 0 (0–0.13 over the runs). The runs chose three
                    // P/I pairs (0.482/5.01, 0.482/2.51, 0.29/5.01); on each run's own gains
                    // 8°/s steps ended 1.00–1.05 and 30° steps overshot at most 4.4%; on
                    // these medians 1.01–1.02 and 3.7% (#768).
                    // Higher FF: faster rate, ending further past the step.
                    roll: RateGains {
                        p: 0.482,
                        i: 5.01,
                        ff: 0.0570,
                    },
                    // Pitch is stiff (53.5–55.2/s² of weathercock), lightly damped
                    // (3.1–4.4/s), and weak (15.7–17.1 rad/s²), so P and a large I hold it:
                    // rate steps rise in about 110 ms to 0.92–0.95, and 10° angle steps
                    // overshoot at most 2%. Higher P: less damped; P was 0.29–0.482 over the
                    // runs, I 5.01 on every run (#768).
                    pitch: RateGains {
                        p: 0.29,
                        i: 5.01,
                        ff: 0.2481,
                    },
                    ..PlaneRateControllerConfig::default()
                },
                // How fast the attitude loops close an angle error, in s: 30° roll steps rise
                // in 415–739 ms (τ 0.234–0.445 over the runs), 10° pitch steps in 430–490 ms
                // (#768). Lower: faster, until the rate loop can't follow.
                time_constant_s: Vec2::new(0.257, 0.226),
                // The scripts' plane legs' cruise, and where the plane autotune's hold flies:
                // at `TRIM_ARSPD_CM`'s 12.4 m/s its 10° nose-up steps bled to 10.0 m/s, under
                // `ARSPD_FBW_MIN` 11, and sank back to 0.56–0.68 of the step (#536).
                trim_airspeed_mps: 14.0,
                min_airspeed_mps: COBRA_MIN_AIRSPEED_MPS,
                max_airspeed_mps: COBRA_MAX_AIRSPEED_MPS,
                ..Default::default()
            },
        },
        mixer: TableMixer::quadplane_vtail()
            .with_config(COBRA_MIXER)
            .unwrap_or_else(|e| unreachable!("0.8 is a valid thrust factor: {e}")),
        mapping: ActuatorMapping {
            motors: [
                Some(6),
                Some(4),
                Some(5),
                Some(7),
                Some(2),
                None,
                None,
                None,
            ],
            servos: [Some(0), Some(3), Some(1), None, None, None, None, None],
            // `SERVO2_TRIM`, `SERVO4_TRIM` 1600: (1600 − 1500) / 500.
            servo_trims: [0.0, 0.2, 0.2, 0.0, 0.0, 0.0, 0.0, 0.0],
            ..Default::default()
        },
        body_rotation: UnitQuaternion::identity(),
    }
}
