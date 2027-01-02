//! Tuned setups for the X-Plane models this backend flies.
//!
//! Gains belong to the simulated airframe, not to an example: each function returns an
//! [`Airframe`] with the guidance and stabilizer configurations, the mixer, and the actuator
//! mapping for one model, so examples (and any other wiring) share one tuned set.

use lapwing::Vec2;
use lapwing::controllers::{
    AltitudeControllerConfig, AttitudeControllerConfig, BodyRateControllerConfig, Gains,
    LateralControllerConfig, PlaneRateControllerConfig, RateGains, YawControllerConfig,
};
use lapwing::guidance::copter::CopterGuidanceConfig;
use lapwing::guidance::plane::{PlaneGuidanceConfig, TecsConfig};
use lapwing::guidance::vtol::{
    DEFAULT_LEG_ACCEL_MPS2, DEFAULT_LEG_JERK_MPS3, LiftTransitionConfig, QuadPlaneGuidanceConfig,
};
use lapwing::mixers::{MixerConfig, TableMixer};
use lapwing::stabilizers::copter::CopterStabilizerConfig;
use lapwing::stabilizers::plane::PlaneStabilizerConfig;
use lapwing::stabilizers::vtol::QuadPlaneStabilizerConfig;

use crate::{ActuatorMapping, Surface, SurfaceLink};

#[cfg(test)]
mod tests;

/// Everything model-specific about one X-Plane airframe.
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
    /// X-Plane engine for each of the mixer's motors, and what is held idle or neutral.
    pub mapping: ActuatorMapping,
}

/// Per-engine throttle at which the Alia leaves the runway at X-Plane's default load
/// (6,299 lb), from `engine-sweep-xplane` (0.645–0.649 over three runs, #351).
const ALIA_LIFTOFF_THROTTLE: f32 = 0.648;

/// The Alia's mixer thrust factor: twice the default moment headroom (see [`alia250`]).
const ALIA_THRUST_FACTOR: f32 = 0.8;

/// The Alia's thrust curve: X-Plane's electric engine throttle sets motor power, and static
/// thrust goes with power^(2/3) (sweep steps from liftoff, #351), so the stabilizer raises its
/// linear thrust to the 1.5 to command the motors.
const ALIA_THRUST_CURVE_EXPONENT: f32 = 1.5;

/// The Alia's lift and pusher engines, its wing surfaces, nothing idle.
const ALIA_MAPPING: ActuatorMapping = ActuatorMapping {
    motors: [
        Some(1),
        Some(0),
        Some(2),
        Some(3),
        Some(4),
        None,
        None,
        None,
    ],
    idle_engines: &[],
    surfaces: &ALIA_SURFACES,
    neutral_wings: &[],
};

/// The Alia's surfaces on [`TableMixer::quadplane`]'s servos, deflected as X-Plane's own
/// yoke deflects them at full travel (xplane-bridge `design.md`, Spike findings: Surfaces):
/// full right roll drops the left ailerons 10° and raises the right 20°, full back stick
/// raises the elevators 20°, full right rudder reads −30° on the left fin and +30° on the
/// right. The `.acf`'s left wings are 2, 4, 8, and 10 (`_is_right_mult` −1).
const ALIA_SURFACES: [SurfaceLink; 8] = [
    // Servo 0 rolls right: left ailerons down, right up, 20° up and 10° down.
    SurfaceLink::new(0, Surface::Aileron, 2, 10.0, -20.0),
    SurfaceLink::new(0, Surface::Aileron, 4, 10.0, -20.0),
    SurfaceLink::new(0, Surface::Aileron, 3, -20.0, 10.0),
    SurfaceLink::new(0, Surface::Aileron, 5, -20.0, 10.0),
    // Servo 1 raises the nose: trailing edges up (X-Plane's negative).
    SurfaceLink::new(1, Surface::Elevator, 8, -20.0, 20.0),
    SurfaceLink::new(1, Surface::Elevator, 9, -20.0, 20.0),
    // Servo 2 turns the nose right.
    SurfaceLink::new(2, Surface::Rudder, 10, -30.0, 30.0),
    SurfaceLink::new(2, Surface::Rudder, 11, 30.0, -30.0),
];

/// The BETA Technologies Alia 250 (Laminar's stock X-Plane 12 model), a lift+cruise VTOL: four
/// lift rotors on X-Plane's engines 0–3, the pusher on engine 4, the ailerons, elevators, and
/// rudders on its wings. It flies [`QuadPlaneGuidance`] and [`QuadPlaneStabilizer`]; copter
/// flight is its copter regime. Load: X-Plane's default, 6,299 lb (2,857 kg).
///
/// [`QuadPlaneGuidance`]: lapwing::guidance::vtol::QuadPlaneGuidance
/// [`QuadPlaneStabilizer`]: lapwing::stabilizers::vtol::QuadPlaneStabilizer
///
/// - **Mixer:** [`TableMixer::quadplane`] with the lift rotors' yaw reversed: in
///   `engine-sweep-xplane`, the front-right and rear-left pair (engines 0 and 2) turn the
///   aircraft nose left, on its wheels and in the air, the reverse of `quad_x`'s matching
///   pair. Thrust factor 0.8: at 0.9 a full moment moves each motor by 0.1 of command, about
///   0.8 rad/s² of roll, and the rate loops can't follow a step; the hover (0.648 per motor)
///   stays under 0.8. The pusher spans its full range (#448). Yaw ratio 1: at the default 2.5, a
///   full yaw drove one diagonal to its ceiling and the other near zero, the desaturation
///   gave up collective, and the Alia sank 53 m at full throttle (#351). At 1, the tail
///   weathervanes it past what yaw can hold at a few m/s sideways: the heading ran 50° off
///   for 6 s (#440).
/// - **Mapping:** `quad_x`'s front-left, front-right, rear-left, rear-right on engines 1, 0,
///   2, 3 (the `.acf`'s engine positions); the pusher on 4; the surfaces as X-Plane's yoke
///   moves them (ailerons on wings 2–5, elevators 8 and 9, rudders 10 and 11).
/// - **Hover gains:** roll rate and the roll and pitch angle P from the sim autotune of
///   `lapwing-sim`'s `alia250_hover()`, which is sized from the `.acf` and the sweep; its
///   lateral loop, slowed for the aircraft's slow tilt; yaw rate (P 5, no I) and heading (P
///   0.8) from that airframe's yaw steps. Pitch rate P from `copter-autotune-xplane`'s step
///   search in X-Plane: 1.78 against the sim's 2.57. Roll rate and both angle loops keep the
///   sim's values: the search's lower gains for them step-tested no better (#540). The roll
///   and pitch rate I (0.2, the QuadCopterX's) trims X-Plane's nose-up pitch at level thrust
///   (2.2 °/s², which the sim leaves out). The angle I (0.25 roll, 0.15 pitch) holds a tilt
///   against the moment X-Plane's airframe builds as a held tilt drifts it sideways, which
///   the sim's multirotor model (drag only) leaves out too: angle steps end within 7% of the
///   step against 13–23% short at core's 0.001. Nose-up pitch steps still overshoot 6–10%,
///   one-sided as the pitch rate steps' overshoot is (#540, #576).
/// - **Hover thrust:** the liftoff throttle through the mixer's thrust factor and the thrust
///   curve.
/// - **Plane and transitions:** `lapwing-sim`'s `alia250()`, tuned on a model fitted to
///   this aircraft's level flight, pulses, roll holds, and full-power climb (#392), pinned by a
///   test: trim 45 m/s and airspeeds 40–60 m/s (the band X-Plane holds level), the transition
///   gate at 40 m/s, 15° pitch up (below the stall), 7° trim pitch, roll asking at most
///   12°/s of the ailerons' 17°/s (the plane design holds a rate within 0.8 of the throw:
///   at 15°/s X-Plane's roll design flipped between τ 0.6 and 1.4 s, #694), and total
///   energy control's climb, sink, pitch damping, and 3 s time constant. X-Plane's own: the
///   cruise thrust, the pusher it held level at 45 m/s (0.72, `plane-probe-xplane`), and the
///   roll and pitch rate gains and attitude time constants, from `plane-autotune-xplane`'s
///   design (#537, #694). Bank (20°,
///   `FW_R_LIM`), the pusher slew (`VT_PSHER_SLEW`), the back ramp (`VT_B_TRANS_RAMP`), the 20 m least height (`VT_FW_MIN_ALT`), and the
///   45 s forward transition limit (`VT_F_TRANS_DUR`) are px4xplane's Alia
///   (`config/px4_params/5020_xplane_alia250`). The back transition's 9° nose-up limit keeps
///   the wing short of the stall that swings the nose up, and its 45 s limit fits the slower
///   slowdown (#1152). The loiter radius is a 20° turn at trim
///   airspeed, about 850 m.
///
/// # Examples
///
/// ```
/// use lapwing_sitl_xplane::airframes;
///
/// let airframe = airframes::alia250();
/// assert_eq!(airframe.mapping.motors[..5], [Some(1), Some(0), Some(2), Some(3), Some(4)]);
/// assert_eq!(airframe.stabilizer.plane.trim_airspeed_mps, 45.0);
/// ```
pub fn alia250() -> Airframe<QuadPlaneGuidanceConfig, QuadPlaneStabilizerConfig, TableMixer<8>> {
    let plane_rate = PlaneRateControllerConfig::default();
    Airframe {
        guidance: QuadPlaneGuidanceConfig {
            hover: alia250_hover_guidance(),
            plane: PlaneGuidanceConfig {
                max_bank_rad: 20.0f32.to_radians(),
                max_pitch_up_rad: 15.0f32.to_radians(),
                trim_pitch_rad: 7.0f32.to_radians(),
                cruise_thrust: ALIA_CRUISE_THROTTLE,
                // `NPFG_PERIOD` 40.
                l1_period_s: 40.0,
                loiter_radius_m: 850.0,
                tecs: TecsConfig {
                    max_climb_mps: 1.8,
                    min_sink_mps: 3.5,
                    pitch_damping: 0.5,
                    time_constant_s: 3.0,
                    // Below ArduPilot's 1, pitch chases airspeed less and height more, and
                    // thrust takes more of the speed: lower damps the TECS and pitch loop that
                    // rings at 2–2.5 s on X-Plane's airspeed motion at 45 m/s. At 0.8, X-Plane's
                    // transition lap tracked pitch within 0.46–0.49° RMS against 0.55–0.56°,
                    // peaked at 3.04–3.05 m/s of sink against 3.36, and dipped 3.5–3.6 m at the
                    // handoff against 3.9–4.0; the turning descent sank 4.74 m/s against 4.62
                    // (limit 5.25). 0.7 sinks past the limit there on the sim (#582).
                    speed_weight: 0.8,
                    min_airspeed_mps: ALIA_MIN_AIRSPEED_MPS,
                    max_airspeed_mps: ALIA_MAX_AIRSPEED_MPS,
                    ..TecsConfig::default()
                },
                ..PlaneGuidanceConfig::default()
            },
            transition: LiftTransitionConfig {
                min_airspeed_mps: ALIA_MIN_AIRSPEED_MPS,
                timeout_s: 45.0,
                min_height_m: 20.0,
                // px4xplane's `VT_FW_MIN_ALT` (`config/px4_params/5020_xplane_alia250`): falling
                // back from a 4.3 m/s sink at 50 m/s, X-Plane bottoms out 3.0–3.3 m below it, then
                // slows to hover at 5 m/s and holds within 0.5 m (#493, #496).
                plane_min_height_m: 20.0,
                back_ramp_s: 10.0,
                // The nose-up limit, the speed a canceled transition slows down first from, and the
                // hold while the lift rotors run down are the sim Alia's, fitted to X-Plane's
                // back transition: at 17° and 28 s X-Plane's nose swung up to 40–49° (#1152).
                back_timeout_s: 45.0,
                back_pitch_max_rad: 9.0f32.to_radians(),
                cancel_speed_mps: 20.0,
                plane_hold_s: 4.0,
                pusher_slew_per_s: 0.45,
                ..LiftTransitionConfig::default()
            },
            ..QuadPlaneGuidanceConfig::default()
        },
        stabilizer: QuadPlaneStabilizerConfig {
            hover: alia250_hover_stabilizer(),
            plane: PlaneStabilizerConfig {
                rate: PlaneRateControllerConfig {
                    // The plane design's in X-Plane at the 12°/s roll rate limit, the median of
                    // three runs' gains (`plane-autotune-xplane`): its fits read a roll damped
                    // 7.3–9.3/s (feedforward 3.13–3.15) and a stiff, lightly damped pitch
                    // (7.2–7.7/s², 0.95–1.17/s), so the integrators carry most of the hold. Roll
                    // P is every run's; its I is two runs', its feedforward and time constant
                    // the third's, whose pitch set this is. Their steps: roll rate rises in
                    // 243 ms without overshoot, pitch rate in 289 ms but bounces 0.29 and doesn't
                    // settle, a 20° bank in 1.44 s (#694).
                    roll: RateGains {
                        p: 0.0632,
                        i: 0.64,
                        ff: ALIA_ROLL_FEEDFORWARD,
                    },
                    pitch: RateGains {
                        p: 1.33,
                        i: 10.0,
                        ff: 0.94,
                    },
                    // The sim Alia's: its feedforward from the yaw damping and rudder power
                    // fitted to X-Plane's rudder holds (#458).
                    yaw: RateGains {
                        p: 0.1,
                        i: 0.12,
                        ff: 0.999,
                    },
                    ..plane_rate
                },
                time_constant_s: Vec2::new(0.849, 0.876),
                max_attitude_rate_radps: Vec2::new(12.0f32.to_radians(), 60.0f32.to_radians()),
                max_bank_rad: 20.0f32.to_radians(),
                trim_airspeed_mps: 45.0,
                min_airspeed_mps: ALIA_MIN_AIRSPEED_MPS,
                max_airspeed_mps: ALIA_MAX_AIRSPEED_MPS,
                ..PlaneStabilizerConfig::default()
            },
        },
        mixer: TableMixer::quadplane()
            .with_reversed_yaw()
            .with_config(ALIA_MIXER)
            .unwrap_or_else(|e| unreachable!("0.8 is a valid thrust factor: {e}")),
        mapping: ALIA_MAPPING,
    }
}

/// The roll rate feedforward `alia250()`'s plane design reads in X-Plane: the median of three
/// runs' 3.13–3.15 (#694).
#[expect(clippy::approx_constant, reason = "a fitted feedforward, not π")]
const ALIA_ROLL_FEEDFORWARD: f32 = 3.14;

/// The plane side's slowest, and where the lift ramp starts: the sim `alia250()`'s.
const ALIA_MIN_AIRSPEED_MPS: f32 = 40.0;

/// The plane side's fastest: the sim `alia250()`'s.
const ALIA_MAX_AIRSPEED_MPS: f32 = 60.0;

/// The pusher X-Plane holds level at the 45 m/s trim (`plane-probe-xplane`, #392).
const ALIA_CRUISE_THROTTLE: f32 = 0.72;

/// The Alia's mixer: see [`alia250`].
// TODO(#440): a higher yaw ratio once yaw yields to collective in the mixer.
const ALIA_MIXER: MixerConfig = MixerConfig {
    thrust_factor: ALIA_THRUST_FACTOR,
    yaw_ratio: 1.0,
};

/// 3× core's altitude gains, the sim `alia250()`'s: a land gives up at most P × the 1 m leash
/// plus D × the land speed, 0.89 g here. On core's gains it gives up 0.30 g, and in 25 m/s of wind
/// something carried 0.27 of the weight, so the land hung 23 m up (#1083).
const ALIA_ALTITUDE_GAINS: Gains = Gains {
    p: 4.5,
    i: 0.6,
    d: 6.0,
};

/// The Alia's hover guidance: see [`alia250`].
fn alia250_hover_guidance() -> CopterGuidanceConfig {
    CopterGuidanceConfig {
        altitude: AltitudeControllerConfig {
            hover_thrust: (ALIA_LIFTOFF_THROTTLE / ALIA_THRUST_FACTOR)
                .powf(1.0 / ALIA_THRUST_CURVE_EXPONENT),
            gains: ALIA_ALTITUDE_GAINS,
            ..CopterGuidanceConfig::default().altitude
        },
        lateral: LateralControllerConfig {
            position_p: 0.2,
            velocity: Gains {
                p: 0.4,
                i: 0.05,
                d: 0.0,
            },
            // Worth 5 m/s² at this I, to hold a crosswind: the sim's Alia stopped 8 m downwind
            // at core's 12.5, worth 0.63 (#1156).
            max_integral: 100.0,
            // Its copter legs are a quadplane's.
            max_accel_mps2: DEFAULT_LEG_ACCEL_MPS2,
            max_jerk_mps3: DEFAULT_LEG_JERK_MPS3,
            ..LateralControllerConfig::default()
        },
        ..CopterGuidanceConfig::default()
    }
}

/// The Alia's hover stabilizer: see [`alia250`].
fn alia250_hover_stabilizer() -> CopterStabilizerConfig {
    let defaults = CopterStabilizerConfig::default();
    let rate = |p| Gains { p, i: 0.2, d: 0.0 };
    // No D, as the autotune ran. The I holds a tilt against the moment X-Plane's airframe
    // builds as the tilt drifts it sideways (1–2.6 m/s within a 5° step): at core's 0.001,
    // angle steps end 13–23% short. Higher: steps end closer, then overshoot: at 0.5, roll 6%
    // and pitch 25% (#576).
    let angle = |i| Gains { p: 1.03, i, d: 0.0 };
    CopterStabilizerConfig {
        body_rate: BodyRateControllerConfig {
            roll_gains: rate(1.52),
            // Higher overshoots nose-up steps: 12% at the sim tune's 2.57, 4% at 1.78, which
            // also settles in 0.8 s against 1.1 s (#540).
            pitch_gains: rate(1.78),
            yaw_gains: Gains {
                p: 5.0,
                i: 0.0,
                d: 0.0,
            },
            // The trim the I terms held when they were tuned: I 0.2 × 1 rad of error (#374).
            max_integral: 0.2,
            ..defaults.body_rate
        },
        attitude: AttitudeControllerConfig {
            roll_gains: angle(0.25),
            pitch_gains: angle(0.15),
            ..defaults.attitude
        },
        yaw: YawControllerConfig {
            gains: Gains {
                p: 0.8,
                i: 0.0,
                d: 0.0,
            },
            ..defaults.yaw
        },
        thrust_curve_exponent: ALIA_THRUST_CURVE_EXPONENT,
        ..defaults
    }
}
