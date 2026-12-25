//! The physical parameters of a simulated tailsitter: see [`TailsitterModel`].

use crate::aero::{AIR_DENSITY_KGPM3, Wash};
use crate::fixed_wing::FixedWingModel;
use crate::model::{ModelError, check_finite, check_fraction, check_non_negative, check_positive};

#[cfg(test)]
mod tests;

/// Physical parameters of a simulated tailsitter: an airplane ([`FixedWingModel`]) with its
/// motors spread along the wing and its surfaces in their wash.
///
/// Every motor thrusts along body `x`, so the tailsitter hovers nose up and flies forward on
/// the same thrust. The mixer's yaw factor on a motor yaws it through
/// [`motor_arm_m`](Self::motor_arm_m) (differential thrust); its roll and pitch factors turn
/// nothing. [`wing`](Self::wing)'s `max_thrust_n` and lag are each motor's.
///
/// # Examples
///
/// ```
/// use lapwing_sim::TailsitterModel;
///
/// let model = lapwing_sim::airframes::tailsitter().model;
/// assert!(model.validate().is_ok());
/// assert!(TailsitterModel { motor_arm_m: 0.0, ..model }.validate().is_err());
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TailsitterModel {
    /// The airframe as an airplane: mass, inertia, wing, aerodynamics, surfaces, and each
    /// motor's thrust and lag.
    pub wing: FixedWingModel,
    /// Distance from the centerline of a motor whose mixer yaw factor is 1, in m.
    pub motor_arm_m: f32,
    /// The props' wash over the surfaces.
    pub prop_wash: PropWash,
    /// What pushes the body along its belly beyond the wing's aerodynamics; none by default.
    pub belly: BellyForces,
}

/// Forces along body `z` (out the belly: horizontal in a nose-up hover) that the wing's
/// aerodynamics leave out: a push that follows the body's pitch acceleration, and a drag linear
/// in the air's speed along the belly, acting at a point behind the center of mass. All 0 by
/// default (`BellyForces::default()`). Both fade as the free stream takes the surfaces'
/// pressure from the wash, so they act in a hover and leave the plane side alone.
///
/// Pitching the body pushes it along the belly: a nose-up pitch acceleration pushes it out the
/// belly. With [`pitch_force_arm_m`](Self::pitch_force_arm_m) `a`, the body accelerates `a`
/// m/s² along `z` per rad/s² of pitch acceleration from all the moments on it, the drag's
/// own included, so a pitch rate carries it along its belly at about `a` m/s per rad/s. An
/// empirical fit: RealFlight's hovering eXplora shows it on its pitch acceleration as a whole,
/// not on its elevons' share (`docs/findings/explora-belly-forces.md`).
///
/// The drag pushes back on the air the belly moves through: [`drag_per_s`](Self::drag_per_s)
/// `k` decelerates the body `k` m/s² per m/s of it. It acts [`drag_arm_m`](Self::drag_arm_m)
/// `d` behind the center of mass (toward the tail), so it reads the air there, the body's belly
/// air plus the pitch rate's `q·d` (a nose-up rate swings the tail out the belly), and pitches
/// the body by its force times `d`: air from the belly side (the body moving out the belly)
/// drags the tail back and pitches the nose down. The belly air is all of it along body `z`,
/// the horizontal air across a tilted hover and a sink's share alike. A tail-first sink thins
/// the wash and with it the drag: it fades as the square root of the wash pressure the sink
/// leaves ([`PropWash`]), the wash's speed, as RealFlight's eXplora drags 4.3/s level on its
/// tilt cap and 3.2–3.6/s sinking 1.5–2 m/s (#966).
///
/// # Examples
///
/// ```
/// use lapwing_sim::{BellyForces, TailsitterModel};
///
/// let model = TailsitterModel {
///     belly: BellyForces {
///         pitch_force_arm_m: 0.40,
///         drag_per_s: 3.8,
///         drag_arm_m: 0.17,
///     },
///     ..lapwing_sim::airframes::explora().model
/// };
/// assert!(model.validate().is_ok());
/// ```
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct BellyForces {
    /// Acceleration along body `z`, in m/s², per rad/s² of the body's pitch acceleration from
    /// all its moments (in m), positive out the belly for nose up. Non-negative; 0 for no push.
    pub pitch_force_arm_m: f32,
    /// Drag along body `z` per m/s of air along it, as acceleration, in 1/s. Non-negative; 0
    /// for none.
    pub drag_per_s: f32,
    /// Distance behind the center of mass, along body `−x`, where the drag acts, in m.
    /// Non-negative; 0 for a drag through the center of mass, which pitches nothing.
    pub drag_arm_m: f32,
}

/// The air a [`BellyForces`] acts in, on one step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct BellyAir {
    /// The body's speed through the air along body `z` at its center of mass, in m/s:
    /// positive moving out the belly.
    pub belly_mps: f32,
    /// The body's pitch rate, in rad/s, positive nose up.
    pub pitch_rate_radps: f32,
    /// The wash's share of the dynamic pressure over the surfaces, in `[0, 1]`.
    pub wash_share: f32,
    /// The share of the still wash's pressure a tail-first sink leaves, in `[0, 1]`: 1 nose
    /// first or still ([`Wash::kept_share`]).
    pub wash_kept: f32,
}

/// What [`BellyForces`] put on the body on one step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct BellyLoads {
    /// Force along body `z`, in N, positive out the belly.
    pub force_n: f32,
    /// The drag's pitch moment, in N·m, positive nose up.
    pub pitch_nm: f32,
}

impl BellyForces {
    /// The belly's force and the drag's pitch moment on a body of `mass_kg` and pitch inertia
    /// `pitch_inertia_kgm2` under a pitch moment of `pitch_nm` from everything else (positive
    /// nose up), in `air`.
    pub(crate) fn loads(
        &self,
        mass_kg: f32,
        pitch_inertia_kgm2: f32,
        pitch_nm: f32,
        air: BellyAir,
    ) -> BellyLoads {
        // The wash's speed, the square root of its pressure: 1 nose first or still. A NaN
        // share reads as no wash left.
        let wash_kept = if air.wash_kept.is_nan() {
            0.0
        } else {
            air.wash_kept.clamp(0.0, 1.0)
        };
        let drag_fade = air.wash_share * libm::sqrtf(wash_kept);
        // Body `z` air at the drag's point, `drag_arm_m` toward the tail: a nose-up rate moves
        // the tail out the belly.
        let drag_point_air_mps = air.belly_mps + air.pitch_rate_radps * self.drag_arm_m;
        let drag_mps2 = -self.drag_per_s * drag_fade * drag_point_air_mps;
        let drag_n = mass_kg * drag_mps2;
        // A force out the belly behind the center of mass pitches the nose up.
        let drag_pitch_nm = self.drag_arm_m * drag_n;
        let pitch_radps2 = (pitch_nm + drag_pitch_nm) / pitch_inertia_kgm2;
        let push_n = mass_kg * air.wash_share * self.pitch_force_arm_m * pitch_radps2;
        BellyLoads {
            force_n: push_n + drag_n,
            pitch_nm: drag_pitch_nm,
        }
    }
}

/// The props' slipstream over the control surfaces, by actuator-disc momentum theory along the
/// thrust axis.
///
/// Flying nose first (or still), the far wake carries `thrust / disc area` more dynamic
/// pressure than the free stream. Sinking tail first, the air meets the wash head on: the
/// flow over the surfaces is the static jet's speed less the sink, so the wash's share shrinks
/// and, sinking as fast as the jet, is gone (the eXplora's elevons lose the nose sinking a few
/// m/s, #123). [`sink_loss`](Self::sink_loss) scales how fast the sink takes it away. Vortex-ring
/// flow (thrust lost or buffeting near the disc) isn't modeled.
///
/// The surfaces see [`surface_fraction`](Self::surface_fraction) of it on top of the free
/// stream's, so they keep authority in a hover; their roll action (elevons apart) sees
/// [`roll_fraction`](Self::roll_fraction). The part of the span in the wash is damped by
/// it as by the free stream, [`damping_fraction`](Self::damping_fraction) of the wing's rate
/// damping; the wing's lift and drag see the free stream only. The total thrust over the total
/// disc area washes every surface evenly. The wash can also pitch the wing on its own,
/// [`pitch_moment`](Self::pitch_moment) per unit of the pressure the surfaces see, so a hover
/// holds its elevons off center in still air, and [`stall_pitch_moment`](Self::stall_pitch_moment)
/// more past the stall flying nose first.
///
/// # Examples
///
/// ```
/// use lapwing_sim::PropWash;
///
/// // Two 10-inch props, 0.325 m out on a 1.4 m wing.
/// let wash = PropWash::props(2, 0.254, 1.0, PropWash::span_damping_share(0.325, 0.254, 1.4));
/// assert!((wash.disc_area_m2 - 0.1013).abs() < 1e-4);
/// assert!((wash.damping_fraction - 0.24).abs() < 0.01);
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PropWash {
    /// Total disc area of the props, in m².
    pub disc_area_m2: f32,
    /// Share of the wake's added dynamic pressure the surfaces see, in `[0, 1]`: 1 for surfaces
    /// wholly inside the wash.
    pub surface_fraction: f32,
    /// Share of the wake's added dynamic pressure the surfaces' roll action sees, in `[0, 1]`:
    /// [`surface_fraction`](Self::surface_fraction) unless set apart
    /// ([`with_roll_fraction`](Self::with_roll_fraction)).
    pub roll_fraction: f32,
    /// Share of the wing's rate damping inside the wash, in `[0, 1]`: the wash damps that part
    /// of the span at its jet's speed ([`span_damping_share`](Self::span_damping_share)).
    pub damping_fraction: f32,
    /// Scales the wash pressure a tail-first sink takes off the surfaces, momentum theory's
    /// `ρ·v·V` at sink `V` against a static jet `v`, positive: 1 ([`DEFAULT_SINK_LOSS`]) is
    /// momentum theory; higher, the wash is gone sooner, at `1/k` of the sink, and a soft pitch loop
    /// swings sinking sooner. An empirical fit for the flow momentum theory misses near the
    /// disc, not a model of it.
    pub sink_loss: f32,
    /// How the sink's loss grows with the sink: [`SinkLossCurve::Linear`]
    /// ([`props`](Self::props)), momentum theory's, or [`SinkLossCurve::Exponential`].
    pub sink_loss_curve: SinkLossCurve,
    /// Pitch moment coefficient the wash puts on the wing, on the pressure the surfaces see
    /// (as [`AeroCoefficients::c_pitch_0`](crate::AeroCoefficients::c_pitch_0) on the free
    /// stream's, times wing area and chord), positive nose up. 0 ([`props`](Self::props)): the
    /// wash pitches nothing undeflected. An empirical fit, as `sink_loss`: it fades as a sink
    /// takes the wash away, and pushes nothing once the sink has taken it all.
    pub pitch_moment: f32,
    /// Pitch moment coefficient the wash adds past the stall, on the pressure the surfaces
    /// see, as [`pitch_moment`](Self::pitch_moment), positive nose up. It acts as far as the
    /// wing is past the stall, as `cos α` (nose first only), and as the free stream's share of
    /// the pressure over the surfaces, so neither a hover, an attached cruise, nor a tail-first
    /// sink feels it. 0 ([`props`](Self::props)). An empirical fit, as `pitch_moment`.
    pub stall_pitch_moment: f32,
}

/// [`PropWash::sink_loss`] by momentum theory alone.
pub const DEFAULT_SINK_LOSS: f32 = 1.0;

/// How a tail-first sink takes the wash's pressure away ([`PropWash::sink_loss_curve`]). With
/// `x = k·ρ·v·V / (T/A) = 2kV/v`, the loss as a share of the still wash's `T/A` (sink `V`,
/// static jet `v`, [`sink_loss`](PropWash::sink_loss) `k`):
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum SinkLossCurve {
    /// `T/A·(1 − x)`: momentum theory's, the wash gone at `x = 1` and the surfaces' pressure
    /// below the free stream's past it.
    #[default]
    Linear,
    /// `T/A·e^−x`: the same loss in a slow sink, falling off as it grows, so a little wash is
    /// always left. The eXplora's elevons keep their nose through a sink RealFlight's swings
    /// past on a narrow band of `k` this way (#966).
    Exponential,
}

impl PropWash {
    /// `count` props of `diameter_m`, with `surface_fraction` of their wake over the surfaces,
    /// roll and pitch alike, and `damping_fraction` of the wing's rate damping in it.
    pub fn props(count: u8, diameter_m: f32, surface_fraction: f32, damping_fraction: f32) -> Self {
        let radius_m = diameter_m / 2.0;
        PropWash {
            disc_area_m2: f32::from(count) * core::f32::consts::PI * radius_m * radius_m,
            surface_fraction,
            roll_fraction: surface_fraction,
            damping_fraction,
            sink_loss: DEFAULT_SINK_LOSS,
            sink_loss_curve: SinkLossCurve::Linear,
            pitch_moment: 0.0,
            stall_pitch_moment: 0.0,
        }
    }

    /// This wash with `roll_fraction` of the wake's added pressure on the surfaces' roll
    /// action, apart from their pitch.
    ///
    /// # Examples
    ///
    /// ```
    /// use lapwing_sim::PropWash;
    ///
    /// let wash = PropWash::props(2, 0.254, 0.4, 0.24).with_roll_fraction(0.14);
    /// assert_eq!((wash.surface_fraction, wash.roll_fraction), (0.4, 0.14));
    /// ```
    pub fn with_roll_fraction(self, roll_fraction: f32) -> Self {
        PropWash {
            roll_fraction,
            ..self
        }
    }

    /// This wash with a tail-first sink taking `sink_loss` times momentum theory's share of it.
    ///
    /// # Examples
    ///
    /// ```
    /// use lapwing_sim::PropWash;
    ///
    /// let wash = PropWash::props(2, 0.254, 0.4, 0.24).with_sink_loss(1.4);
    /// assert_eq!(wash.sink_loss, 1.4);
    /// ```
    pub fn with_sink_loss(self, sink_loss: f32) -> Self {
        PropWash { sink_loss, ..self }
    }

    /// This wash with a sink taking its pressure along `sink_loss_curve`.
    ///
    /// # Examples
    ///
    /// ```
    /// use lapwing_sim::{PropWash, SinkLossCurve};
    ///
    /// let wash = PropWash::props(2, 0.254, 0.4, 0.24)
    ///     .with_sink_loss_curve(SinkLossCurve::Exponential);
    /// assert_eq!(wash.sink_loss_curve, SinkLossCurve::Exponential);
    /// ```
    pub fn with_sink_loss_curve(self, sink_loss_curve: SinkLossCurve) -> Self {
        PropWash {
            sink_loss_curve,
            ..self
        }
    }

    /// This wash pitching the wing by `pitch_moment` on its pressure over the surfaces,
    /// positive nose up.
    ///
    /// # Examples
    ///
    /// ```
    /// use lapwing_sim::PropWash;
    ///
    /// let wash = PropWash::props(2, 0.254, 0.4, 0.24).with_pitch_moment(-0.3);
    /// assert_eq!(wash.pitch_moment, -0.3);
    /// ```
    pub fn with_pitch_moment(self, pitch_moment: f32) -> Self {
        PropWash {
            pitch_moment,
            ..self
        }
    }

    /// This wash pitching the wing past the stall by `stall_pitch_moment` on its pressure over
    /// the surfaces, positive nose up.
    ///
    /// # Examples
    ///
    /// ```
    /// use lapwing_sim::PropWash;
    ///
    /// let wash = PropWash::props(2, 0.254, 0.4, 0.24).with_stall_pitch_moment(-3.0);
    /// assert_eq!(wash.stall_pitch_moment, -3.0);
    /// ```
    pub fn with_stall_pitch_moment(self, stall_pitch_moment: f32) -> Self {
        PropWash {
            stall_pitch_moment,
            ..self
        }
    }

    /// The share of a wing's rate damping inside the wash of a prop `motor_arm_m` out each side,
    /// `diameter_m` across, on a wing of `span_m`: by strip theory each strip of span damps a
    /// roll as its distance from the center squared, so the share is `∫y²` over the washed
    /// strip (the arm ± the radius, clipped to the half-span) over `∫y²` to the tip.
    pub fn span_damping_share(motor_arm_m: f32, diameter_m: f32, span_m: f32) -> f32 {
        let half_span_m = span_m / 2.0;
        let radius_m = diameter_m / 2.0;
        let inner_m = (motor_arm_m - radius_m).clamp(0.0, half_span_m);
        let outer_m = (motor_arm_m + radius_m).clamp(0.0, half_span_m);
        let cube = |y_m: f32| y_m * y_m * y_m;
        (cube(outer_m) - cube(inner_m)) / cube(half_span_m)
    }

    /// The wash at `thrust_n` while moving through the air at `axial_mps` along the thrust
    /// axis (negative sinking tail first): the pressure it adds over the surfaces, its
    /// [`surface_fraction`](Self::surface_fraction) of [`added_pa`](Self::added_pa), and the
    /// speed it damps the wing at, its jet's (less any sink) times
    /// [`damping_fraction`](Self::damping_fraction), 0 where it takes from the free stream.
    /// The roll action's pressure is [`roll_fraction`](Self::roll_fraction) of it, and its pitch
    /// moment [`pitch_moment`](Self::pitch_moment) of it while it adds to the free stream.
    pub(crate) fn wash(&self, thrust_n: f32, axial_mps: f32) -> Wash {
        let added_pa = self.added_pa(thrust_n, axial_mps);
        let flow_mps = libm::sqrtf(2.0 * added_pa.max(0.0) / AIR_DENSITY_KGPM3);
        let pressure_pa = self.surface_fraction * added_pa;
        let still_pa = thrust_n / self.disc_area_m2;
        let kept_share = if still_pa > 0.0 {
            (added_pa / still_pa).clamp(0.0, 1.0)
        } else {
            0.0
        };
        Wash {
            pressure_pa,
            kept_share,
            pitch_moment_pa: self.pitch_moment * pressure_pa.max(0.0),
            stall_pitch_moment_pa: self.stall_pitch_moment * pressure_pa.max(0.0),
            roll_pressure_pa: self.roll_fraction * added_pa,
            damping_mps: self.damping_fraction * flow_mps,
        }
    }

    /// Dynamic pressure the wake adds where it flows, before the surfaces' share, at `thrust_n`
    /// while moving through the air at `axial_mps`, in Pa; negative where it takes away from
    /// the free stream's.
    ///
    /// Nose first, `T/A`. Tail first at speed `V` against a static jet of speed
    /// `v = √(2T/ρA)`, the surfaces see `½ρ(v − V)²` in place of the free stream's `½ρV²`:
    /// `T/A − ρ·v·V`; with the sink's loss scaled by [`sink_loss`](Self::sink_loss) `k`,
    /// `T/A − k·ρ·v·V`. [`SinkLossCurve::Exponential`] takes the same loss as `T/A·e^−x`,
    /// `x = k·ρ·v·V / (T/A)`.
    fn added_pa(&self, thrust_n: f32, axial_mps: f32) -> f32 {
        let disc_pa = thrust_n / self.disc_area_m2;
        if axial_mps >= 0.0 {
            return disc_pa;
        }
        let jet_mps = libm::sqrtf(2.0 * disc_pa / AIR_DENSITY_KGPM3);
        let loss_pa = self.sink_loss * AIR_DENSITY_KGPM3 * jet_mps * -axial_mps;
        match self.sink_loss_curve {
            SinkLossCurve::Linear => disc_pa - loss_pa,
            // No thrust, no wash to lose (and no 0/0).
            SinkLossCurve::Exponential if disc_pa <= 0.0 => disc_pa,
            SinkLossCurve::Exponential => disc_pa * libm::expf(-loss_pa / disc_pa),
        }
    }
}

impl TailsitterModel {
    /// Checks every parameter's range.
    ///
    /// # Errors
    ///
    /// [`FixedWingModel::validate`]'s errors; [`ModelError::NotPositive`] for a motor arm, disc
    /// area, or sink loss that isn't positive and finite; [`ModelError::NotFraction`] for a
    /// wash fraction outside `[0, 1]`; [`ModelError::NotFinite`] for a wash pitch moment that
    /// isn't finite; [`ModelError::Negative`] for a belly force that is negative or not finite.
    pub fn validate(&self) -> Result<(), ModelError> {
        self.wing.validate()?;
        check_non_negative(&[
            ("belly.pitch_force_arm_m", self.belly.pitch_force_arm_m),
            ("belly.drag_per_s", self.belly.drag_per_s),
            ("belly.drag_arm_m", self.belly.drag_arm_m),
        ])?;
        check_positive(&[
            ("motor_arm_m", self.motor_arm_m),
            ("prop_wash.disc_area_m2", self.prop_wash.disc_area_m2),
            ("prop_wash.sink_loss", self.prop_wash.sink_loss),
        ])?;
        check_finite(&[
            ("prop_wash.pitch_moment", self.prop_wash.pitch_moment),
            (
                "prop_wash.stall_pitch_moment",
                self.prop_wash.stall_pitch_moment,
            ),
        ])?;
        check_fraction(&[
            (
                "prop_wash.surface_fraction",
                self.prop_wash.surface_fraction,
            ),
            ("prop_wash.roll_fraction", self.prop_wash.roll_fraction),
            (
                "prop_wash.damping_fraction",
                self.prop_wash.damping_fraction,
            ),
        ])
    }
}
