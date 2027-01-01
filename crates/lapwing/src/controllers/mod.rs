#![doc = include_str!("README.md")]

use core::fmt;

use crate::Vec3;

pub mod altitude;
pub mod attitude;
mod biquad;
pub mod body_rate;
mod derivative;
pub mod gyro;
pub mod lateral;
pub(crate) mod low_pass;
pub mod notch;
pub mod plane_rate;
pub mod yaw;

pub use altitude::{
    AltitudeController, AltitudeControllerConfig, AltitudeEstimate, AltitudeTarget,
    DEFAULT_HOVER_THRUST, DEFAULT_INTEGRATION_BAND_M,
};
pub use attitude::{
    AttitudeController, AttitudeControllerConfig, DEFAULT_RIGHTING_ERROR_RAD,
    DEFAULT_RIGHTING_RATE_RADPS,
};
pub use body_rate::{BodyRateController, BodyRateControllerConfig, RATE_I_PER_P, YAW_RATE_I_PER_P};
pub use gyro::GyroFilters;
pub use lateral::{
    DEFAULT_BRAKING_SHARE, LateralController, LateralControllerConfig, LateralEstimate,
    LateralTarget,
};
pub use notch::NotchConfig;
pub use plane_rate::{PlaneRateController, PlaneRateControllerConfig, RateGains};
pub use yaw::{YawController, YawControllerConfig};

#[cfg(test)]
mod tests;

/// A controller config value that [`validate`](BodyRateControllerConfig::validate) rejected.
///
/// Controllers assume a valid config: check it once at construction and on every live change.
/// A composite config (e.g.
/// [`CopterStabilizerConfig`](crate::stabilizers::copter::CopterStabilizerConfig)) attributes
/// its part's error to that part's section, so the error names every section it passed through:
///
/// ```
/// use lapwing::stabilizers::vtol::TailsitterStabilizerConfig;
///
/// let mut config = TailsitterStabilizerConfig::default();
/// config.hover.body_rate.roll_gains.p = -1.0;
/// let error = config.validate().unwrap_err();
/// assert!(error.sections().eq(["hover", "body_rate"]));
/// assert_eq!(error.field, "roll_gains.p");
/// assert_eq!(
///     error.to_string(),
///     "hover.body_rate.roll_gains.p must be non-negative and finite"
/// );
/// ```
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub struct InvalidConfig {
    /// The sections the error passed through, outermost first, unused slots `None` at the end.
    sections: [Option<Section>; MAX_SECTIONS],
    /// The offending field, e.g. `"max_integral"`.
    pub field: &'static str,
    /// What the field must satisfy, e.g. `"non-negative and finite"`.
    pub requirement: &'static str,
}

/// How many sections an [`InvalidConfig`] keeps: one past the deepest chain, an autotune plane
/// design plan's `plan.design.identify`. Past it the innermost section drops.
const MAX_SECTIONS: usize = 4;

impl InvalidConfig {
    pub(crate) fn new(field: &'static str, requirement: &'static str) -> Self {
        Self {
            sections: [None; MAX_SECTIONS],
            field,
            requirement,
        }
    }

    /// The same error, attributed to `section` of a composite config, outside the sections it
    /// already names.
    pub(crate) fn in_section(mut self, section: Section) -> Self {
        let [outermost, middle, inner, _innermost] = self.sections;
        self.sections = [Some(section), outermost, middle, inner];
        self
    }

    /// The sections of composite configs the field sits in, outermost first (`hover`, then
    /// `body_rate`); empty from a controller config itself.
    pub fn sections(&self) -> impl Iterator<Item = &'static str> + '_ {
        self.sections.iter().flatten().map(|section| section.name())
    }
}

impl fmt::Display for InvalidConfig {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        for section in self.sections() {
            write!(f, "{section}.")?;
        }
        write!(f, "{} must be {}", self.field, self.requirement)
    }
}

impl core::error::Error for InvalidConfig {}

/// A composite config's part, named in an [`InvalidConfig`]'s path: the field name of that
/// part in its parent config (`hover`, `body_rate`).
///
/// One byte, not a `&'static str`: four string sections, carried through every `validate`,
/// cost the ARK FPV firmware 6.5 KB of flash against 1.8 KB for one-byte sections (CI's
/// `embedded` job, #1015).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Section {
    Hover,
    Plane,
    BodyRate,
    Attitude,
    Yaw,
    YawFade,
    GyroNotch,
    Rate,
    Altitude,
    Lateral,
    AltitudeHold,
    Ground,
    Descend,
    Thrust,
    Wind,
    Tecs,
    Transition,
    Forward,
    OffNose,
    LandReturn,
    GroundCheck,
    LandPush,
    Path,
    Recovery,
    Touchdown,
    DescendTouchdown,
    MagCalibration,
    Imu,
    Baro,
    Mag,
    Gnss,
    Rc,
    Plan,
    Envelope,
    StepTest,
    Search,
    Design,
    Identify,
    Verify,
}

impl Section {
    /// The part's field name in its parent config.
    fn name(self) -> &'static str {
        match self {
            Self::Hover => "hover",
            Self::Plane => "plane",
            Self::BodyRate => "body_rate",
            Self::Attitude => "attitude",
            Self::Yaw => "yaw",
            Self::YawFade => "yaw_fade",
            Self::GyroNotch => "gyro_notch",
            Self::Rate => "rate",
            Self::Altitude => "altitude",
            Self::Lateral => "lateral",
            Self::AltitudeHold => "altitude_hold",
            Self::Ground => "ground",
            Self::Descend => "descend",
            Self::Thrust => "thrust",
            Self::Wind => "wind",
            Self::Tecs => "tecs",
            Self::Transition => "transition",
            Self::Forward => "forward",
            Self::OffNose => "off_nose",
            Self::LandReturn => "land_return",
            Self::GroundCheck => "ground_check",
            Self::LandPush => "land_push",
            Self::Path => "path",
            Self::Recovery => "recovery",
            Self::Touchdown => "touchdown",
            Self::DescendTouchdown => "descend_touchdown",
            Self::MagCalibration => "mag_calibration",
            Self::Imu => "imu",
            Self::Baro => "baro",
            Self::Mag => "mag",
            Self::Gnss => "gnss",
            Self::Rc => "rc",
            Self::Plan => "plan",
            Self::Envelope => "envelope",
            Self::StepTest => "step_test",
            Self::Search => "search",
            Self::Design => "design",
            Self::Identify => "identify",
            Self::Verify => "verify",
        }
    }
}

/// `Ok` when `value` is non-negative and finite, the rule for every controller limit and gain.
pub(crate) fn check_limit(field: &'static str, value: f32) -> Result<(), InvalidConfig> {
    check(
        field,
        value >= 0.0 && value.is_finite(),
        "non-negative and finite",
    )
}

/// `Ok` when each of `gains`' terms is non-negative and finite ([`check_limit`]), `fields`
/// naming the P, I, and D terms in errors. A negative gain turns its term's feedback positive:
/// the loop pushes further the way the error already points, and the vehicle flips (#1010).
// Out of line: inlined into its eight callers it grew the ARK FPV firmware's flash by 2,224 B,
// called by 888 B (CI's `embedded` job, from 381,996 B; #1011).
#[inline(never)]
pub(crate) fn check_gains(fields: [&'static str; 3], gains: Gains) -> Result<(), InvalidConfig> {
    let [p_field, i_field, d_field] = fields;
    check_limit(p_field, gains.p)?;
    check_limit(i_field, gains.i)?;
    check_limit(d_field, gains.d)
}

/// `Ok` when `value` is positive and finite.
pub(crate) fn check_positive(field: &'static str, value: f32) -> Result<(), InvalidConfig> {
    check(
        field,
        value > 0.0 && value.is_finite(),
        "positive and finite",
    )
}

/// `Ok` when `value` is in `(0, 1]` (a fraction of full scale that must not be zero).
pub(crate) fn check_unit_interval(field: &'static str, value: f32) -> Result<(), InvalidConfig> {
    check(field, value > 0.0 && value <= 1.0, "in (0, 1]")
}

/// `Ok` when `value` is a tilt angle strictly between level and vertical, `(0, π/2)` rad.
pub(crate) fn check_tilt(field: &'static str, value: f32) -> Result<(), InvalidConfig> {
    check(
        field,
        value > 0.0 && value < core::f32::consts::FRAC_PI_2,
        "in (0, π/2) rad",
    )
}

/// `Ok` when `ok`, otherwise an [`InvalidConfig`] naming `field` and its `requirement`.
pub(crate) fn check(
    field: &'static str,
    ok: bool,
    requirement: &'static str,
) -> Result<(), InvalidConfig> {
    if ok {
        Ok(())
    } else {
        Err(InvalidConfig::new(field, requirement))
    }
}

/// The integrated error that keeps the I term `i · integral` unchanged when the integral gain
/// goes from `old_i` to `new_i`, so a retune doesn't bump the output (the policy in
/// `docs/architecture/config.md#config-ownership`).
///
/// Unchanged when the gain is. Zero when either gain is zero (an integral accumulated under a
/// zero gain was never applied, so carrying it in would bump) or the ratio isn't finite.
pub(crate) fn rescale_integral(integral: f32, old_i: f32, new_i: f32) -> f32 {
    if old_i == new_i {
        return integral;
    }
    if old_i == 0.0 || new_i == 0.0 {
        return 0.0;
    }
    let rescaled = integral * (old_i / new_i);
    if rescaled.is_finite() { rescaled } else { 0.0 }
}

/// PID gains for a single control loop.
#[derive(Default, Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Gains {
    pub p: f32,
    pub i: f32,
    pub d: f32,
}

// alpha 0.1 is a good starting point for most applications
pub fn low_pass_filter_vec3(prev: Vec3, new: Vec3, alpha: f32) -> Vec3 {
    Vec3::new(
        alpha * new.x + (1.0 - alpha) * prev.x,
        alpha * new.y + (1.0 - alpha) * prev.y,
        alpha * new.z + (1.0 - alpha) * prev.z,
    )
}
