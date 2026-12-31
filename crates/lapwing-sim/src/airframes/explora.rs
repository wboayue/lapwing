//! The simulated eXplora: see [`explora`].

use core::f32::consts::PI;

use lapwing::GRAVITY;
use lapwing::controllers::{Gains, PlaneRateControllerConfig, RateGains};
use lapwing::guidance::plane::{PlaneGuidanceConfig, TecsConfig};
use lapwing::guidance::vtol::TransitionConfig;
use lapwing::mixers::MixerConfig;
use lapwing::stabilizers::copter::{CopterStabilizerConfig, DEFAULT_GYRO_CUTOFF_HZ};
use lapwing::stabilizers::plane::PlaneStabilizerConfig;
use lapwing::stabilizers::vtol::{TailsitterStabilizerConfig, YawFadeConfig};
use lapwing::{Vec2, Vec3};

use super::plane::{aerosonde_inertia, plane};
use super::tailsitter::{TailsitterAirframe, tailsitter};
use super::{hover_thrust, motor_count, on_square_root_curve, square_root_curve_slope};
use crate::fixed_wing::{AeroCoefficients, FixedWingModel, PitchTrimKnee, ThrustFalloff};
use crate::motors::QUADRATIC;
use crate::{BellyForces, PropWash, SinkLossCurve, TailsitterModel};

/// The RealFlight eXplora VTOL (`eXplora_Tailsiter_VTOL.RFX`) as flown in RealFlight: the
/// tailsitter's layout ([`tailsitter`]: two motors, elevons in their wash) sized from the
/// model's `.rfvehicle`, with its hover flown on `explora_vtol()`'s gains
/// (lapwing-sitl-realflight), its plane side on RealFlight's plane autotune (#535).
///
/// From the `.rfvehicle`:
/// - Wing: 1.40 m span (0.105 m center section and 0.594 m panels each side), 0.43 m², a
///   NACA 0014 section (no camber: no lift at zero angle of attack).
/// - Elevons: ±45°.
/// - Mass: its components weigh 0.217 kg, the placeholder values the BOM variant replaces,
///   plus a 3S 4000 mAh pack and two 1.83 oz motors: about 0.63 kg. The light wing behind
///   ±45° elevons is why its rates run far past what PX4's default feedforward expects (#342).
/// - Inertia: none listed, only modifiers (roll 60%); scaled from the Aerosonde's here, then
///   calibrated per axis (below).
/// - Props: two 10 × 4.5", kv1000 on 3S, 0.325 m out each side, so the wash covers the
///   elevons' inboard part.
/// - Winglets: two small fins, which turn the wing into the air and damp its yaw far less than
///   the Aerosonde's tail.
///
/// Its thrust is RealFlight's (`docs/findings/explora-thrust.md`): on the squared thrust curve
/// RealFlight's was flown on, it hovers at setpoint 0.88 and flies level at 14 m/s on 0.86 (0.60
/// and 0.55 on the square-root curve it flies, at the same motor commands), and its prop loses thrust with airspeed faster at part
/// throttle, so its back ramps climb as RealFlight's do. Also matched to RealFlight (#342,
/// run 0): a level nose-up moment of 0.09, and default-gain roll doublets at 30°/s peaking near
/// 3.2×.
///
/// Its cruise is calibrated to RealFlight's plane autotune fits of it (#587, #619), three
/// runs at 14 m/s. Its pitch is a flying wing's, stiff in angle of attack and barely damped:
/// stiffness 61/s², damping 0.8/s, control 87 rad/s², and a path turn of 18.8/s against
/// RealFlight's 69–93, 0–1.3, 80–82, and 18.3. Its roll fits damping 22/s and control
/// 194 rad/s² against RealFlight's 23–24 and 180–184. At 18 m/s (#648) its pitch control fits
/// 126 rad/s² and its path turn 23.1/s against RealFlight's 123 and 23.1, and its trim command
/// falls from 0.090 to 0.073 against RealFlight's 0.089 to 0.074: above trim airspeed its trim
/// moment grows slower than dynamic pressure, as RealFlight's does.
///
/// Its hover is calibrated to RealFlight's autotune of it (#539), flown with RealFlight's 6 ms
/// exchange as [`actuator_delay_s`](crate::Perturbations::actuator_delay_s) and 0.01 rad/s of
/// gyro noise. The hand tune's and the autotuned gains' step tests end within 0.1 of their
/// finals there and rise within a factor of 2 of their times (half within 20%), and the design
/// search designs within 25% of RealFlight's gains (roll rate 0.83 against 0.94, pitch rate
/// 2.34 against 2.48 on the square-root curve, #759). Its rates fit as RealFlight's do, in the hover view: differential thrust
/// (roll) on 9 ticks of pure delay and no lag, the elevons (pitch) on 2.
///
/// # Examples
///
/// ```
/// use lapwing_sim::{SimTailsitter, airframes};
///
/// let airframe = airframes::explora();
/// SimTailsitter::new(airframe.model, &airframe.mixer).expect("valid airframe");
/// ```
pub fn explora() -> TailsitterAirframe {
    const MASS_KG: f32 = 0.63;
    const SPAN_M: f32 = 1.40;
    const WING_AREA_M2: f32 = 0.43;
    /// RealFlight's roll inertia modifier, `RollIntertia` 60 (%).
    const ROLL_INERTIA_SHARE: f32 = 0.6;
    /// Motors' distance from the centerline, from the `.rfvehicle`, in m.
    const MOTOR_ARM_M: f32 = 0.325;
    const PROP_DIAMETER_M: f32 = 0.254;
    /// Hover thrust setpoint measured in RealFlight near still, on the squared thrust curve
    /// (`docs/findings/explora-thrust.md`): motor command 0.9 · 0.88².
    const HOVER_THRUST_ON_SQUARED_CURVE: f32 = 0.88;
    /// `explora_vtol()`'s cruise thrust on the squared curve (#124).
    const CRUISE_THRUST_ON_SQUARED_CURVE: f32 = 0.85;
    /// `explora_vtol()`'s back ramp thrust on the squared curve: a clean ramp in RealFlight
    /// (elevons at most 0.23, #399) and here. Lower: less zoom climb, nearer the stall.
    const BACK_THRUST_ON_SQUARED_CURVE: f32 = 0.75;
    /// Airspeed at which full-command thrust reaches 0, in m/s: fitted to RealFlight's back
    /// ramps and cruise thrust (`docs/findings/explora-thrust.md`), past the 21 m/s a 4.5"
    /// pitch at 1000 rpm/V on 11.1 V screws forward unloaded. Lower: less zoom climb on the
    /// back ramp, more cruise thrust.
    const PITCH_SPEED_MPS: f32 = 35.0;
    const TRIM_AIRSPEED_MPS: f32 = 14.0;
    /// Airspeed at which the trim moment is `c_pitch_0`'s, leaving dynamic pressure on either
    /// side, in m/s: the slowest of RealFlight's fits (#648). Lower: the trim at 14 m/s falls
    /// below RealFlight's (13: 0.085 against 0.089), and a stronger `c_pitch_0` to make it up
    /// hands #661's 0.65 back ramp over instead of stalling it.
    const TRIM_KNEE_MPS: f32 = 14.0;
    let base = tailsitter();
    let airplane = plane().model.aero;
    let mixer = base.mixer;
    let mixer_config = MixerConfig::default();
    let thrust_curve_exponent = base.stabilizer.hover.thrust_curve_exponent;
    // How much heavier than the Aerosonde's scaled inertia the eXplora answers its controls in
    // RealFlight (roll, pitch, yaw in the airplane frame). Roll: RealFlight's cruise roll fit,
    // damping and control both (#619). Pitch and yaw: its hover, where its hand tune's rate
    // steps end at 0.80 (view pitch) and 0.55 (view roll, differential thrust) of their
    // command, and here at 0.80–0.82 and 0.60–0.62 (#539). Yaw follows differential thrust's
    // authority, the thrust per unit of motor command, which falls as the hover's command
    // rises: 6.1 at hover 0.88 answers as 7.0 did at 0.82 (#651). Higher: the hover's roll rate
    // steps end shorter. Scaling inertia keeps the controls' authority against the wing's own
    // moments; less wash over the elevons in its place matched the rate steps, but a 5° tilt's
    // drift then pushed the angle steps 10–20% past their target, which RealFlight's don't.
    let inertia_scale = Vec3::new(29.0, 19.0, 6.1);
    let mut inertia_kgm2 = aerosonde_inertia(MASS_KG, SPAN_M).component_mul(&inertia_scale);
    inertia_kgm2.x *= ROLL_INERTIA_SHARE;
    // Each motor's static thrust, so hover lands on the measured motor command: the squared
    // curve's setpoint squared, through the mixer's thrust factor, and the quadratic motor gives
    // the command squared of its full thrust.
    let hover_command =
        HOVER_THRUST_ON_SQUARED_CURVE * HOVER_THRUST_ON_SQUARED_CURVE * mixer_config.thrust_factor;
    let hover_fraction = hover_command * hover_command;
    let max_thrust_n = MASS_KG * GRAVITY / motor_count(&mixer) / hover_fraction;
    let wing = FixedWingModel {
        mass_kg: MASS_KG,
        inertia_kgm2,
        wing_area_m2: WING_AREA_M2,
        span_m: SPAN_M,
        chord_m: WING_AREA_M2 / SPAN_M,
        aero: AeroCoefficients {
            c_lift_0: 0.0,
            // The lift slope behind RealFlight's fitted path turn, 18.3/s at 14 m/s (#587),
            // below lifting-line theory's 4.4/rad for its 4.6 aspect ratio. Higher: the flight
            // path follows a pitch change faster.
            c_lift_alpha: 3.0,
            // Level flight at 14 m/s takes thrust setpoint 0.86, as in RealFlight
            // (`docs/findings/explora-thrust.md`).
            c_drag_0: 0.043,
            // Calibrated to RealFlight: level flight at 14 m/s takes a nose-up moment command of
            // 0.09 (#342, run 0; #587's fits), this and the wash's own pitch below at cruise
            // thrust (worth −0.01) together. The command is the two over the elevons'
            // effectiveness.
            c_pitch_0: -0.115,
            // Past the knee RealFlight's trim moment grows as about V^0.9, so the command that
            // holds it falls as V^-0.73: 0.089 at 14 m/s, 0.074 at 18 (#648); here 0.090 and
            // 0.073. Higher: the trim command holds up at speed.
            c_pitch_0_knee: Some(PitchTrimKnee {
                knee_mps: TRIM_KNEE_MPS,
                exponent: 1.0,
                // Below the knee the trim moment shrinks slower than dynamic pressure too, so
                // centered rate sticks losing speed drift 0.38° per m/s lost, RealFlight's 0.36°
                // (`tests/maneuver.rs`). RealFlight's own replayed moment there follows V¹
                // (#666), but V¹ here drifts 0.60°. Higher: more drift (1.04° at 2).
                low_exponent: 0.5,
                // Below it the moment follows dynamic pressure again, so the back ramps hold
                // RealFlight's elevons and 0.65 still stalls
                // (`docs/findings/explora-wash-pitch.md`). Lower: more nose-down moment at low
                // airspeed, and from 6 the 0.70 ramp is no longer clean; higher: less, the 0.75
                // ramp's elevons 0.23 from 8 (#666).
                floor_mps: 7.0,
            }),
            // Sinking tail first in a hover, the wing keeps three tenths of its zero-α moment, so
            // the elevons' mean through RealFlight's descents sits within 0.035 of RealFlight's:
            // 0.112, 0.138, 0.155, 0.220 at 1.5, 2, 2.5, 3 m/s against 0.146, 0.155, 0.169,
            // 0.198. It grows faster with the sink, 0.108 from 1.5 to 3 m/s against RealFlight's
            // 0.052. Higher: the diagonal descents' trim at 2.5 m/s runs past RealFlight's (0.219
            // against 0.169 at 0.35). Lower: the soft tune's swing at 3 m/s damps faster with its
            // pitch rate P (1.48° at P 0.6 at 0.25, against RealFlight's 3.12°;
            // `docs/findings/explora-belly-forces.md`).
            c_pitch_0_tail_first_share: 0.30,
            // Calibrated to RealFlight (#342, run 0): default-gain 30°/s roll doublets peak at
            // 3.2× in their first half, here 3.24×.
            c_roll_aileron: 2.4 * base.model.wing.aero.c_roll_aileron,
            // RealFlight's cruise pitch control, 80–82 rad/s² (#619). Higher: the cruise pitch
            // answers its elevons faster, and the hover's (with the wash below) too.
            c_pitch_elevator: 1.65 * base.model.wing.aero.c_pitch_elevator,
            // A flying wing's small static margin, about 3% of chord (this over the lift slope):
            // RealFlight's fitted stiffness, 69–93/s² at 14 m/s (#587), where the Aerosonde's
            // tail gives 600. More negative: stiffer in angle of attack.
            c_pitch_alpha: -0.10,
            // No tail: the wing's own pitch damping, near the Zagi's -1.4 (Beard and McLain,
            // *Small Unmanned Aircraft*, app. E) and RealFlight's fitted 0–1.3/s (#587). More
            // negative: the wash damps the hover's pitch, and its searched pitch rate settles
            // short.
            c_pitch_q: -5.0,
            // The winglets alone: about 0.036 m² of fin 0.15 m behind the center on a 0.43 m²,
            // 1.4 m wing, at a fin lift slope near 2/rad. The Aerosonde's tail turns the wing
            // into a 5° tilt's drift hard enough to push its hover's angle steps 15% past
            // their target, where RealFlight's settle on it (#539).
            c_yaw_beta: 0.02,
            // The airplane's side force and dihedral, where its plane side was fitted (#539):
            // the Zagi's from `tailsitter()` lose 6.35 m in a 90°/s roll, past
            // `tests/maneuver.rs`'s 5.8 m band.
            c_side_beta: airplane.c_side_beta,
            c_roll_beta: airplane.c_roll_beta,
            // The same fins' damping and the wing's profile drag: with the Aerosonde's, the
            // wash damped differential thrust's rate steps in a hover to two-thirds of
            // RealFlight's (#539).
            c_yaw_r: -0.02,
            ..base.model.wing.aero
        },
        max_deflection_rad: base.model.wing.max_deflection_rad.map(|_| PI / 4.0),
        // The elevon servos' speed is 0.01 in the `.rfvehicle`, and RealFlight's fit reads no
        // lag on them (#539).
        servo_time_constant_s: 0.004,
        // RealFlight's differential thrust fits as 9–10 ticks of pure delay and a 2 ms lag
        // (#539): with its 6 ms exchange and the one-tick hold, 28 ms of spin-up.
        motor_time_constant_s: 0.004,
        motor_delay_s: 0.028,
        max_thrust_n,
        thrust_exponent: QUADRATIC,
        thrust_falloff: ThrustFalloff::PitchSpeed {
            full_mps: PITCH_SPEED_MPS,
        },
        ..base.model.wing
    };
    let model = TailsitterModel {
        wing,
        motor_arm_m: MOTOR_ARM_M,
        // The wake's pressure over the elevons that, with the inertia and elevons above, flies
        // the hover's elevon rate steps as RealFlight does (#539, #619): 0.4 of it pitching them,
        // 0.14 rolling them apart (view yaw: the hand tune's steps end at 0.24–0.36, here too).
        // The washed strip is a third of the elevons' span for roll and pitch alike (by `∫y`
        // and `∫1`), so the split is fitted, not derived. The wash damps the span it covers.
        // Sinking, the wash leaves the elevons along an exponential, 3.2 times as fast as
        // momentum theory has it in a slow sink: fitted on RealFlight's hover descents, where a
        // soft pitch tune swings the nose from 2 m/s of sink and the autotuned one holds at
        // 3 m/s, and on its diagonals. The window is narrow: at 3.3 the soft tune swings 4.67°
        // at 2 m/s against RealFlight's 3.09°, and at 3.1 its swing at 3 m/s on pitch rate P
        // 0.6 falls to 1.34° against 3.12°. Momentum theory's linear loss at 1.4 holds the soft
        // tune at 0.17° at 2 m/s once the belly drag damps it
        // (`docs/findings/explora-descent-swing.md`).
        // The wash pitches the wing nose down, so the hover holds about 0.1 of nose-up elevon
        // as RealFlight's does, and harder past the stall nose first, so the back ramp at 0.65
        // thrust stalls at full elevon where 0.70 holds on half
        // (`docs/findings/explora-wash-pitch.md`). More nose down in the hover: the soft
        // tune's descents stop swinging (its rate I pins at `max_integral`); past the stall:
        // 0.70 stalls too.
        prop_wash: PropWash::props(
            2,
            PROP_DIAMETER_M,
            0.4,
            PropWash::span_damping_share(MOTOR_ARM_M, PROP_DIAMETER_M, SPAN_M),
        )
        .with_roll_fraction(0.14)
        .with_sink_loss(3.2)
        .with_sink_loss_curve(SinkLossCurve::Exponential)
        .with_pitch_moment(-0.13)
        .with_stall_pitch_moment(-2.0),
        belly: BellyForces {
            // RealFlight's hover moves out the belly 0.39–0.42 m/s² per rad/s² of pitch
            // acceleration, hovering and swinging in descents; here the arm and the drag's
            // moment give 0.413 through a kick. Higher: the soft tune's 2 m/s swing grows (4.25°
            // at 0.50 against RealFlight's 3.09°) and the kick fits 0.516, past RealFlight's;
            // lower: the kick fits 0.362 at 0.35, under it (#966).
            pitch_force_arm_m: 0.40,
            // RealFlight's drags 2.8–3.6/s on the whole belly air in its diagonal descents on
            // the tilt cap (sinking 1.5–2.5 m/s), about 4.3/s level; here the sink's thinning
            // of the wash takes the 3.8 down. The diagonals' belly air runs 0.57, 0.52, and
            // 0.475 m/s against RealFlight's 0.58, 0.46, and 0.39. Lower: the belly air runs
            // fast (0.515 m/s at 2.5 m/s at 3.4, 32% over); higher: the hover legs settle
            // slower (43.1 s at 4.2). None: the diagonals depart, and the soft tune swings
            // 9.29° at 1.5 m/s (`docs/findings/explora-belly-forces.md`).
            drag_per_s: 3.8,
            // RealFlight's elevons trim the diagonals' drag moment as a drag 0.19–0.49 m behind
            // the center of mass on the sim's no-sink authority; here 0.17, as the wash's
            // authority falls with the sink too, puts the elevons' half that flips with the
            // direction at 0.245, 0.351, 0.507 against 0.244, 0.337, 0.475 at 1.5–2.5 m/s.
            // Higher: that half runs past RealFlight's (0.534 at 2.5 m/s at 0.19); lower: the
            // 0.65 back ramp no longer stalls at full elevon (0.86 at 0.15).
            drag_arm_m: 0.17,
        },
    };
    let plane_stabilizer = PlaneStabilizerConfig {
        rate: explora_rate(),
        // RealFlight's plane autotune's, like the rate gains: 5° steps rise in 420–440 ms (#535).
        time_constant_s: Vec2::new(0.226, 0.226),
        thrust_curve_exponent,
        trim_airspeed_mps: TRIM_AIRSPEED_MPS,
        min_airspeed_mps: 9.0,
        // `explora_vtol()`'s, just under RealFlight's top speed, which the model shares: 18.96
        // m/s level at full thrust, against 18.9 (`docs/findings/explora-top-speed.md`).
        max_airspeed_mps: 18.0,
        ..PlaneStabilizerConfig::default()
    };
    let mut guidance = base.guidance;
    // The model's own drag in a hover, fitted on the steady lean in 0.5–2 m/s winds (past
    // 2.5 m/s across the belly it leans on its tilt cap): bluff, k = ½ρ/B, 0.84/m across the
    // belly and 0.56/m along the span (#609).
    guidance.hover.wind.ballistic_kgpm2 = Vec2::new(0.73, 1.1);
    // The belly's linear drag as `explora_vtol()`'s hover feeds it forward, fitted against
    // RealFlight's own wind: 4.76/s across the belly and 0.24 along the span, 0.45 m/s² of
    // residual (#473). Without it the belly drag carries a 3 m/s belly-first leg 0.93 m past
    // its waypoint.
    guidance.hover.wind.momentum_per_s = Vec2::new(4.76, 0.24);
    guidance.hover.wind.force_noise_mps2 = 0.45;
    guidance.hover.altitude.hover_thrust = hover_thrust(
        MASS_KG,
        max_thrust_n,
        &mixer,
        &mixer_config,
        QUADRATIC,
        thrust_curve_exponent,
    );
    let plane_defaults = PlaneGuidanceConfig::default();
    guidance.plane = PlaneGuidanceConfig {
        cruise_thrust: on_square_root_curve(CRUISE_THRUST_ON_SQUARED_CURVE),
        min_thrust: on_square_root_curve(plane_defaults.min_thrust),
        climb_thrust_per_rad: plane_defaults.climb_thrust_per_rad
            * square_root_curve_slope(CRUISE_THRUST_ON_SQUARED_CURVE),
        tecs: TecsConfig {
            min_airspeed_mps: plane_stabilizer.min_airspeed_mps,
            max_airspeed_mps: plane_stabilizer.max_airspeed_mps,
            ..TecsConfig::default()
        },
        ..PlaneGuidanceConfig::default()
    };
    guidance.transition.min_airspeed_mps = plane_stabilizer.min_airspeed_mps;
    guidance.transition.back_thrust = on_square_root_curve(BACK_THRUST_ON_SQUARED_CURVE);
    guidance.transition.back_sink_gain = TransitionConfig::default().back_sink_gain
        * square_root_curve_slope(BACK_THRUST_ON_SQUARED_CURVE);
    TailsitterAirframe {
        model,
        mixer,
        guidance,
        stabilizer: TailsitterStabilizerConfig {
            hover: explora_hover(base.stabilizer.hover),
            // `explora_vtol()`'s: quiet elevons through the forward ramp in calm air and a
            // 1.4 m/s crosswind (`tests/explora.rs`). Here a start of 5 m/s is as quiet, where
            // RealFlight's ramp rings to 0.13 (README, Limits); at 7 m/s it rings here too (#1064).
            yaw_fade: YawFadeConfig {
                start_mps: 4.0,
                floor: 0.5,
            },
            plane: plane_stabilizer,
        },
    }
}

/// The eXplora's hover gains, as `explora_vtol()` flies them: RealFlight's autotune of its
/// hover at the default 40 Hz gyro filter: roll and pitch from #1053, yaw from #539.
fn explora_hover(hover: CopterStabilizerConfig) -> CopterStabilizerConfig {
    let gains = |p, i, d| Gains { p, i, d };
    let mut hover = CopterStabilizerConfig {
        gyro_cutoff_hz: DEFAULT_GYRO_CUTOFF_HZ,
        ..hover
    };
    hover.body_rate.roll_gains = gains(0.949564, 0.189913, 0.040518);
    hover.body_rate.pitch_gains = gains(1.429408, 0.285882, 0.0);
    hover.body_rate.yaw_gains = gains(1.8871, 0.5661, 0.0);
    hover.attitude.roll_gains = gains(2.872635, 0.0, 0.0);
    hover.attitude.pitch_gains = gains(9.0, 0.0, 0.0);
    hover.body_rate.max_integral = 0.29;
    hover.body_rate.yaw_max_integral = 0.57;
    hover
}

/// The eXplora's plane rate loop, as `explora_vtol()` flies it: RealFlight's plane autotune
/// (#535). Roll is all damping on a strong elevon, so feedforward carries a roll rate; pitch is
/// stiff and barely damped, so P does the work and I holds the rate against the stiffness.
fn explora_rate() -> PlaneRateControllerConfig {
    PlaneRateControllerConfig {
        roll: RateGains {
            p: 0.0229,
            i: 0.08,
            ff: 0.1279,
        },
        pitch: RateGains {
            p: 0.29,
            i: 0.63,
            ff: 0.006,
        },
        trim: Vec3::new(0.0, 0.09, 0.0),
        ..PlaneRateControllerConfig::default()
    }
}
