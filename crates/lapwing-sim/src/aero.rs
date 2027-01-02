//! Fixed-wing aerodynamic forces and moments: see [`wrench`].

use core::f32::consts::PI;

use lapwing::Vec3;

use crate::fixed_wing::{AeroCoefficients, FixedWingModel};

#[cfg(test)]
mod tests;

/// Sea-level air density, in kg/m³ (ISA).
pub(crate) const AIR_DENSITY_KGPM3: f32 = 1.225;

/// Largest exponent the stall blend evaluates: `e^60` is far past where the blend settles and
/// inside `f32` range; a product of two overflows to infinity, which is the blend's limit (0).
const MAX_BLEND_EXPONENT: f32 = 60.0;

/// The aerodynamic force and moment on an airplane, and the flow angles they came from.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub(crate) struct Aero {
    /// Force on the FRD body axes, in N.
    pub force_n: Vec3,
    /// Moment on the FRD body axes, in N·m.
    pub torque_nm: Vec3,
    /// Angle of attack, in rad.
    pub alpha_rad: f32,
    /// Sideslip, in rad: positive with the air coming from the right.
    pub beta_rad: f32,
    /// The wash's share of the dynamic pressure over the surfaces, `wash / (q + wash)`, in [0,
    /// 1]: 1 in a still hover, toward 0 as the free stream takes over; 0 with no wash.
    pub wash_share: f32,
}

/// Prop wash over a wing, as [`wrench`] takes it: what it adds over the surfaces and how hard it
/// damps the wing's turn rates. The default is no wash.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub(crate) struct Wash {
    /// Dynamic pressure added over the surfaces on top of the free stream's, in Pa; negative
    /// where the wash opposes it (the sum is never below zero).
    pub pressure_pa: f32,
    /// Share of the still wash's pressure a tail-first sink leaves, in `[0, 1]`: 1 nose first
    /// or still, 0 with no thrust or no wash.
    pub kept_share: f32,
    /// The same for the surfaces' roll (aileron) action, in Pa.
    pub roll_pressure_pa: f32,
    /// Pitch moment the wash puts on the wing undeflected, over wing area times chord, in Pa:
    /// positive nose up.
    pub pitch_moment_pa: f32,
    /// Pitch moment the wash adds past the stall flying nose first, as `pitch_moment_pa`, before
    /// [`wrench`] scales it by how far past the stall, how nose first, and the free stream's
    /// share of the pressure over the surfaces, in Pa: positive nose up.
    pub stall_pitch_moment_pa: f32,
    /// The airspeed whose rate damping the wash adds, in m/s: a flow over the whole wing at it
    /// damps as the wash does over its part of the span. Non-negative.
    pub damping_mps: f32,
}

/// The aerodynamics of `model` moving through the air at `air_mps` (its velocity relative to
/// the air, FRD body axes) while turning at `rates_radps`, with its aileron, elevator, and
/// rudder axes deflected by `deflection_rad` (`x`, `y`, `z`), in `wash`.
///
/// α is `atan2(w, u)` and β is `asin(v / V)`. Lift, drag, and the pitch moment take their
/// dynamic pressure from the air in the wing's plane of symmetry (`u`, `w`) alone: air along
/// the span (`v`) lifts and drags nothing, as Gazebo's `LiftDragPlugin` drops the spanwise
/// velocity. So a tailsitter hovering in a wind along its span feels only the sideslip terms,
/// which take the whole airspeed's pressure. Rate terms are written per unit of airspeed
/// rather than divided by it, so they vanish smoothly as the airspeed goes to zero. The wash
/// adds its damping on top ([`Wash::damping_mps`]), so at zero airspeed the surfaces in the wash
/// act, the wash damps the turn rates, and it pitches the wing by
/// [`Wash::pitch_moment_pa`]. Moving past the stall nose first, it also pitches the wing by
/// [`Wash::stall_pitch_moment_pa`], scaled by the stall's blend, `cos α`, and the free stream's
/// share of the pressure over the surfaces, `q / (q + wash)`.
pub(crate) fn wrench(
    model: &FixedWingModel,
    air_mps: Vec3,
    rates_radps: Vec3,
    deflection_rad: Vec3,
    wash: Wash,
) -> Aero {
    let c = &model.aero;
    let (span, chord) = (model.span_m, model.chord_m);
    let speed_mps = air_mps.norm();
    // `>` is false for NaN: unknown air is still air.
    let moving = speed_mps > 0.0;

    // Dynamic pressure times wing area; the surfaces also see the wash.
    let pressure_area_n = if moving {
        pressure_area_n(model, speed_mps)
    } else {
        0.0
    };
    // The flow angle in the plane of symmetry: lift, drag, the pitch moment, and whether the
    // flow over the surfaces is attached.
    let alpha_rad = libm::atan2f(air_mps.z, air_mps.x);
    let blend = stall_blend(c, alpha_rad);
    let surface_free_n = if moving {
        pressure_area_n * (1.0 - c.surface_stall_share * blend)
    } else {
        0.0
    };
    let with_wash = |wash_pa: f32| (surface_free_n + wash_pa * model.wing_area_m2).max(0.0);
    let surfaces = surface_wrench(
        model,
        with_wash(wash.roll_pressure_pa),
        with_wash(wash.pressure_pa),
        deflection_rad,
    );
    let wash_pitch_nm = Vec3::new(0.0, wash.pitch_moment_pa * model.wing_area_m2 * chord, 0.0);
    // The wash's rate scale, as the free stream's below: `½ρ·V·S`.
    let wash_rate_scale = 0.5 * AIR_DENSITY_KGPM3 * wash.damping_mps * model.wing_area_m2;
    if !moving {
        return Aero {
            torque_nm: surfaces.torque_nm
                + wash_pitch_nm
                + rate_moments(model, wash_rate_scale, rates_radps),
            wash_share: pressure_shares(0.0, wash.pressure_pa).1,
            ..surfaces
        };
    }

    // The air in the plane of symmetry (body x–z), which lift and drag act in.
    let symmetric_speed_mps = libm::sqrtf(air_mps.x * air_mps.x + air_mps.z * air_mps.z);
    let symmetric_area_n = self::pressure_area_n(model, symmetric_speed_mps);
    let beta_rad = libm::asinf((air_mps.y / speed_mps).clamp(-1.0, 1.0));
    // The rate terms' per-unit-airspeed scale: the free stream's and the wash's.
    let rate_scale = pressure_area_n / speed_mps + wash_rate_scale;

    let (sin_alpha, cos_alpha) = (libm::sinf(alpha_rad), libm::cosf(alpha_rad));
    let lift_n = symmetric_area_n * lift_coefficient(c, alpha_rad, blend, sin_alpha, cos_alpha);
    let drag_n =
        symmetric_area_n * (1.0 - blend) * drag_coefficient(model, linear_lift(c, alpha_rad))
            + symmetric_area_n * blend * flat_plate_drag(c, sin_alpha);
    let side_n = pressure_area_n * c.c_side_beta * beta_rad;
    // Lift is normal to the air in the plane of symmetry, toward body −z; drag along it.
    let force_n = Vec3::new(
        lift_n * sin_alpha - drag_n * cos_alpha,
        side_n,
        -lift_n * cos_alpha - drag_n * sin_alpha,
    );

    let roll_nm = pressure_area_n * span * c.c_roll_beta * beta_rad;
    let pitch_nm = symmetric_area_n
        * chord
        * (pitch_coefficient(c, alpha_rad, blend, sin_alpha, cos_alpha)
            + pitch_0_change(c, symmetric_speed_mps, cos_alpha)
            + c.stall_pitch_up
                .map_or(0.0, |swing| swing.coefficient(alpha_rad)));
    let yaw_nm = pressure_area_n * span * c.c_yaw_beta * beta_rad;
    let static_nm = Vec3::new(roll_nm, pitch_nm, yaw_nm);
    // Past the stall, flying nose first, the wash pitches the wing harder as the free stream
    // takes over the flow on the surfaces: a hover's wash alone, an attached wing, or a
    // tail-first sink adds nothing (#661).
    let free_pa = pressure_area_n / model.wing_area_m2;
    let (free_share, wash_share) = pressure_shares(free_pa, wash.pressure_pa);
    let stall_share = blend * free_share * cos_alpha.max(0.0);
    let stall_wash_nm = Vec3::new(
        0.0,
        stall_share * wash.stall_pitch_moment_pa * model.wing_area_m2 * chord,
        0.0,
    );

    Aero {
        force_n: force_n + surfaces.force_n,
        torque_nm: static_nm
            + wash_pitch_nm
            + stall_wash_nm
            + rate_moments(model, rate_scale, rates_radps)
            + surfaces.torque_nm,
        alpha_rad,
        beta_rad,
        wash_share,
    }
}

/// The free stream's and the wash's shares of the dynamic pressure over the surfaces,
/// `free / (free + wash)` and `wash / (free + wash)`, from the free stream's `free_pa` and the
/// wash's `wash_pa` (a wash opposing the free stream counts as none). Barely moving with no
/// wash, both round to 0: nothing to share.
fn pressure_shares(free_pa: f32, wash_pa: f32) -> (f32, f32) {
    let wash_pa = wash_pa.max(0.0);
    let total_pa = free_pa + wash_pa;
    if total_pa > 0.0 {
        (free_pa / total_pa, wash_pa / total_pa)
    } else {
        (0.0, 0.0)
    }
}

/// The static pitch moment coefficient at `alpha_rad` (with its [`stall_blend`], sine, and
/// cosine): static
/// stability on `sin α` (the slope at small α, strongest broadside, gone with the flow
/// reversed), blended past the stall into a flat plate's by
/// [`post_stall_pitch_share`](AeroCoefficients::post_stall_pitch_share).
fn pitch_coefficient(
    c: &AeroCoefficients,
    alpha_rad: f32,
    blend: f32,
    sin_alpha: f32,
    cos_alpha: f32,
) -> f32 {
    let on_sin_alpha = c.c_pitch_0 + c.c_pitch_alpha * sin_alpha;
    let plate_share = c.post_stall_pitch_share * blend;
    if plate_share <= 0.0 {
        return on_sin_alpha;
    }
    let plate = c.c_pitch_0 + flat_plate_pitch(c, alpha_rad, sin_alpha, cos_alpha);
    on_sin_alpha + plate_share * (plate - on_sin_alpha)
}

/// What the knee and the flow from behind add to the zero-α pitch moment coefficient at
/// `speed_mps` and `cos_alpha` (finite, as [`pitch_0_off_knee`]'s): the coefficient with its
/// knee ([`pitch_0_off_knee`]), scaled toward
/// [`c_pitch_0_tail_first_share`](AeroCoefficients::c_pitch_0_tail_first_share) by how far tail
/// first the air comes, `max(−cos α, 0)`, less [`c_pitch_0`](AeroCoefficients::c_pitch_0).
/// Exactly the knee's with a share of 1.
fn pitch_0_change(c: &AeroCoefficients, speed_mps: f32, cos_alpha: f32) -> f32 {
    let knee = pitch_0_off_knee(c, speed_mps);
    // 0 from ahead and broadside, 1 straight from behind.
    let tail_first = (-cos_alpha).max(0.0);
    let lost_share = tail_first * (1.0 - c.c_pitch_0_tail_first_share);
    knee - lost_share * (c.c_pitch_0 + knee)
}

/// What [`c_pitch_0_knee`](AeroCoefficients::c_pitch_0_knee) adds to the zero-α pitch moment
/// coefficient at `speed_mps` (finite: [`wrench`] returns before it for unknown air): past the
/// knee the coefficient scales by `(knee / V)^(2 − exponent)`, so the moment grows as
/// `V^exponent`; below it by `(knee / V)^(2 − low_exponent)`, with `V` no lower than the floor
/// (or the knee, if the floor is above it); 0 at the knee, or without one.
fn pitch_0_off_knee(c: &AeroCoefficients, speed_mps: f32) -> f32 {
    let Some(knee) = c.c_pitch_0_knee else {
        return 0.0;
    };
    let (speed_mps, exponent) = if speed_mps > knee.knee_mps {
        (speed_mps, knee.exponent)
    } else {
        let floor_mps = knee.floor_mps.min(knee.knee_mps);
        (speed_mps.max(floor_mps), knee.low_exponent)
    };
    let share = libm::powf(knee.knee_mps / speed_mps, 2.0 - exponent);
    c.c_pitch_0 * (share - 1.0)
}

/// A flat plate's pitch moment coefficient about the center of gravity at `alpha_rad` (with its
/// sine and cosine): its
/// normal force (the flat plate's lift and drag resolved onto body `−z`, `2·sin²α` broadside)
/// at a center of pressure from the quarter chord at α 0 back to the three-quarter chord at
/// ±180°, mid-chord broadside. The center of gravity sits ahead of the quarter chord by the
/// static margin, `−c_pitch_alpha / c_lift_alpha` chords.
fn flat_plate_pitch(c: &AeroCoefficients, alpha_rad: f32, sin_alpha: f32, cos_alpha: f32) -> f32 {
    // Positive toward body −z (up in level flight).
    let normal = flat_plate_lift(alpha_rad, sin_alpha, cos_alpha) * cos_alpha
        + flat_plate_pressure_drag(sin_alpha) * sin_alpha;
    let static_margin_chords = if c.c_lift_alpha > 0.0 {
        -c.c_pitch_alpha / c.c_lift_alpha
    } else {
        0.0
    };
    // Both from the leading edge, in chords.
    let center_of_gravity = QUARTER_CHORD - static_margin_chords;
    let center_of_pressure = QUARTER_CHORD + 0.5 * alpha_rad.abs() / PI;
    // A normal force behind the center of gravity pushes the nose down.
    -normal * (center_of_pressure - center_of_gravity)
}

/// Where attached flow's lift acts on a thin wing, in chords from the leading edge.
const QUARTER_CHORD: f32 = 0.25;

/// A flat plate's lift coefficient at `alpha_rad` (with its sine and cosine),
/// `2·sign α·sin²α·cos α`: its normal force's share across the air.
fn flat_plate_lift(alpha_rad: f32, sin_alpha: f32, cos_alpha: f32) -> f32 {
    2.0 * alpha_rad.signum() * sin_alpha * sin_alpha * cos_alpha
}

/// A flat plate's pressure drag coefficient at `sin_alpha`, `2·sin²α`: its normal force's share
/// along the air, without the parasitic drag.
fn flat_plate_pressure_drag(sin_alpha: f32) -> f32 {
    2.0 * sin_alpha * sin_alpha
}

/// The rate damping and cross terms of `model` turning at `rates_radps` under `rate_scale`
/// (dynamic pressure times wing area per unit of airspeed, in N·s/m), in N·m on the FRD body
/// axes.
fn rate_moments(model: &FixedWingModel, rate_scale: f32, rates_radps: Vec3) -> Vec3 {
    let c = &model.aero;
    let (span, chord) = (model.span_m, model.chord_m);
    let (p, q, r) = (rates_radps.x, rates_radps.y, rates_radps.z);
    Vec3::new(
        rate_scale * span * span / 2.0 * (c.c_roll_p * p + c.c_roll_r * r),
        rate_scale * chord * chord / 2.0 * c.c_pitch_q * q,
        rate_scale * span * span / 2.0 * (c.c_yaw_p * p + c.c_yaw_r * r),
    )
}

/// The side force and moments of `model`'s surfaces deflected by `deflection_rad` (aileron,
/// elevator, rudder): the aileron's under `roll_area_n`, the others' under `pressure_area_n`
/// (their dynamic pressure times wing area, in N).
fn surface_wrench(
    model: &FixedWingModel,
    roll_area_n: f32,
    pressure_area_n: f32,
    deflection_rad: Vec3,
) -> Aero {
    let c = &model.aero;
    let (aileron, elevator, rudder) = (deflection_rad.x, deflection_rad.y, deflection_rad.z);
    let aileron_nm = Vec3::new(
        roll_area_n * model.span_m * c.c_roll_aileron * aileron,
        0.0,
        0.0,
    );
    let elevator_and_rudder_nm = Vec3::new(
        model.span_m * c.c_roll_rudder * rudder,
        model.chord_m * c.c_pitch_elevator * elevator,
        model.span_m * c.c_yaw_rudder * rudder,
    ) * pressure_area_n;
    Aero {
        force_n: Vec3::new(0.0, pressure_area_n * c.c_side_rudder * rudder, 0.0),
        torque_nm: aileron_nm + elevator_and_rudder_nm,
        ..Aero::default()
    }
}

/// Dynamic pressure at `speed_mps` times `model`'s wing area, in N.
pub(crate) fn pressure_area_n(model: &FixedWingModel, speed_mps: f32) -> f32 {
    0.5 * AIR_DENSITY_KGPM3 * speed_mps * speed_mps * model.wing_area_m2
}

/// The linear lift coefficient at `alpha_rad`: `c_lift_0 + c_lift_alpha · α`.
pub(crate) fn linear_lift(c: &AeroCoefficients, alpha_rad: f32) -> f32 {
    c.c_lift_0 + c.c_lift_alpha * alpha_rad
}

/// Drag coefficient of the attached flow at `linear_lift` (the linear lift coefficient):
/// parasitic plus induced, `c_drag_0 + CL²/(π·e·AR)`.
pub(crate) fn drag_coefficient(model: &FixedWingModel, linear_lift: f32) -> f32 {
    let c = &model.aero;
    c.c_drag_0 + linear_lift * linear_lift / (PI * c.oswald * model.aspect_ratio())
}

/// Drag coefficient past the stall: parasitic plus a flat plate's `2·sin²α`, at most
/// `c_drag_0 + 2` broadside.
fn flat_plate_drag(c: &AeroCoefficients, sin_alpha: f32) -> f32 {
    c.c_drag_0 + flat_plate_pressure_drag(sin_alpha)
}

/// How far past the stall `alpha_rad` is: a sigmoid that is 0 inside `±alpha_stall_rad` and 1
/// outside.
pub(crate) fn stall_blend(c: &AeroCoefficients, alpha_rad: f32) -> f32 {
    let exponent = |x: f32| libm::expf(x.clamp(-MAX_BLEND_EXPONENT, MAX_BLEND_EXPONENT));
    let past_positive = exponent(-c.stall_sharpness * (alpha_rad - c.alpha_stall_rad));
    let past_negative = exponent(c.stall_sharpness * (alpha_rad + c.alpha_stall_rad));
    (1.0 + past_positive + past_negative) / ((1.0 + past_positive) * (1.0 + past_negative))
}

/// Lift coefficient at `alpha_rad` (with its [`stall_blend`], sine, and cosine): linear below
/// the stall, a flat plate's past it.
pub(crate) fn lift_coefficient(
    c: &AeroCoefficients,
    alpha_rad: f32,
    blend: f32,
    sin_alpha: f32,
    cos_alpha: f32,
) -> f32 {
    (1.0 - blend) * linear_lift(c, alpha_rad)
        + blend * flat_plate_lift(alpha_rad, sin_alpha, cos_alpha)
}
