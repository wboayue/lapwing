//! VTOL stabilization: [`TailsitterStabilizer`] flies each setpoint on the side it belongs to,
//! hover or plane; [`QuadPlaneStabilizer`] flies a lift+cruise VTOL's lift rotors and surfaces,
//! both at once through a transition.

use crate::controllers::{InvalidConfig, Section};
use crate::params::{ParamError, Params, locate, requires_disarmed_in};
use crate::stabilizers::copter::{CopterStabilizer, CopterStabilizerConfig, TunedLoop};
use crate::stabilizers::plane::{PlaneLoop, PlaneStabilizer, PlaneStabilizerConfig};
use crate::tuning::{ProbeBuffer, ProbeConfig, ProbeStatus, StoppedProbe, Tunable};
use crate::{Configurable, ControlOutput, Saturation, Setpoint, Stabilizer, VehicleState, View};
use nalgebra::UnitQuaternion;

mod quadplane;
#[cfg(test)]
mod tests;
mod yaw_fade;

pub use quadplane::{QuadPlaneStabilizer, QuadPlaneStabilizerConfig};
pub use yaw_fade::{DEFAULT_YAW_FADE_FLOOR, DEFAULT_YAW_FADE_START_MPS, YawFade, YawFadeConfig};

/// [`TailsitterStabilizer`] settings: its two stabilizers', and the hover yaw's fade.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TailsitterStabilizerConfig {
    /// Hover stabilizer, flown in the tailsitter [`View`] (its gains in view axes).
    pub hover: CopterStabilizerConfig,
    /// How the hover side's yaw rate gains fade as airspeed builds; off by default.
    pub yaw_fade: YawFadeConfig,
    /// Wing-borne stabilizer, in the airplane frame.
    pub plane: PlaneStabilizerConfig,
}

impl TailsitterStabilizerConfig {
    /// `Ok` when every part validates.
    ///
    /// # Errors
    ///
    /// The first part's [`InvalidConfig`], in its section (`hover`, `yaw_fade`, `plane`).
    pub fn validate(&self) -> Result<(), InvalidConfig> {
        self.hover
            .validate()
            .map_err(|e| e.in_section(Section::Hover))?;
        self.yaw_fade
            .validate()
            .map_err(|e| e.in_section(Section::YawFade))?;
        self.plane
            .validate()
            .map_err(|e| e.in_section(Section::Plane))
    }
}

/// A tailsitter's stabilizer: copter stabilization in the tailsitter [`View`] for
/// [`Setpoint::Attitude`], [`Setpoint::Rate`], and [`Setpoint::BodyRate`], and a
/// [`PlaneStabilizer`] for [`Setpoint::Plane`] and [`Setpoint::PlaneRate`]. The setpoint picks
/// the side, so the guidance's mode reaches it without a copy: one side runs per tick, and when
/// the side changes the incoming stabilizer is primed, so it starts without the integrals of
/// the flight it last flew (PX4 resets the inactive side's rate integrators,
/// `FixedwingRateControl.cpp`, `MulticopterRateControl.cpp`).
///
/// Through the forward ramp, which the hover side flies, [`YawFade`] fades the hover yaw rate
/// gains as airspeed builds.
///
/// Autotune probes go to the hover side. While one runs in a hover the yaw gains fly in full,
/// airspeed or not, so a tune measures the gains it sets. Params chain the parts' (`STAB_*`,
/// `STAB_FADE_*`, `PSTAB_*`).
///
/// # Examples
///
/// ```
/// use lapwing::stabilizers::vtol::{TailsitterStabilizer, TailsitterStabilizerConfig};
/// use lapwing::{PlaneSetpoint, Setpoint, Stabilizer, VehicleState};
///
/// let mut stabilizer = TailsitterStabilizer::new(TailsitterStabilizerConfig::default());
/// let bank = Setpoint::Plane(PlaneSetpoint { roll_rad: 0.3, thrust: 0.6, ..Default::default() });
/// let output = stabilizer.stabilize(0.004, &bank, &VehicleState::default());
/// assert!(output.moments.x > 0.0); // the plane side rolls right
/// ```
pub struct TailsitterStabilizer {
    config: TailsitterStabilizerConfig,
    hover: View<CopterStabilizer>,
    yaw_fade: YawFade,
    plane: PlaneStabilizer,
    /// Whether the last tick flew the plane side.
    on_plane: bool,
}

impl TailsitterStabilizer {
    /// A stabilizer with `config`, on the hover side.
    ///
    /// # Panics
    ///
    /// If `config` is invalid ([`TailsitterStabilizerConfig::validate`]).
    pub fn new(config: TailsitterStabilizerConfig) -> Self {
        if let Err(error) = config.validate() {
            panic!("invalid TailsitterStabilizerConfig: {error}");
        }
        TailsitterStabilizer {
            config,
            hover: View::tailsitter(CopterStabilizer::new(config.hover)),
            yaw_fade: YawFade::new(config.yaw_fade),
            plane: PlaneStabilizer::new(config.plane),
            on_plane: false,
        }
    }

    /// Copies the parts' configs back after a param write, so [`Configurable::config`] stays
    /// the one view of them.
    fn sync_config(&mut self) {
        self.config = TailsitterStabilizerConfig {
            hover: *self.hover.config(),
            yaw_fade: *self.yaw_fade.config(),
            plane: *self.plane.config(),
        };
    }

    /// The share of the hover yaw rate gains this tick flies: [`YawFade`]'s, or all of them
    /// while an autotune probe runs in a hover, at any airspeed: it tunes the gains the fade
    /// scales, and measuring them faded would set them too high to fly. The forward ramp
    /// always fades.
    fn hover_yaw_gain_share(&self, setpoint: &Setpoint, state: &VehicleState) -> f32 {
        let ramp = matches!(setpoint, Setpoint::Attitude(attitude) if attitude.transition);
        let probing = self
            .hover
            .probe()
            .is_some_and(|(_, status)| status.is_running());
        if probing && !ramp {
            1.0
        } else {
            self.yaw_fade.gain_share(state)
        }
    }
}

impl Stabilizer for TailsitterStabilizer {
    fn stabilize(&mut self, dt: f32, setpoint: &Setpoint, state: &VehicleState) -> ControlOutput {
        let on_plane = matches!(setpoint, Setpoint::Plane(_) | Setpoint::PlaneRate(_));
        if on_plane != self.on_plane {
            if on_plane {
                self.plane.prime(state);
            } else {
                self.hover.prime(state);
            }
            self.on_plane = on_plane;
        }
        // A probe flies only while its side does.
        if on_plane {
            self.hover.inner_mut().interrupt_stage();
            self.plane.stabilize(dt, setpoint, state)
        } else {
            self.plane.interrupt_stage();
            let yaw_gain_share = self.hover_yaw_gain_share(setpoint, state);
            self.hover
                .inner_mut()
                .set_yaw_rate_gain_share(yaw_gain_share);
            self.hover.stabilize(dt, setpoint, state)
        }
    }

    /// Primes both sides; the hover side flies next.
    fn prime(&mut self, state: &VehicleState) {
        self.hover.prime(state);
        self.plane.prime(state);
        self.on_plane = false;
    }

    /// The side that flew the last tick.
    fn saturation(&self) -> Saturation {
        if self.on_plane {
            self.plane.saturation()
        } else {
            self.hover.saturation()
        }
    }
}

impl Configurable for TailsitterStabilizer {
    type Config = TailsitterStabilizerConfig;

    fn config(&self) -> &TailsitterStabilizerConfig {
        &self.config
    }

    /// Validates the whole config first, then hands each part its own.
    fn set_config(&mut self, config: TailsitterStabilizerConfig) -> Result<(), InvalidConfig> {
        config.validate()?;
        self.hover.set_config(config.hover)?;
        self.yaw_fade.set_config(config.yaw_fade)?;
        self.plane.set_config(config.plane)?;
        self.config = config;
        Ok(())
    }
}

/// The parts' params, chained: hover (`STAB_*`), yaw fade (`STAB_FADE_*`), plane (`PSTAB_*`).
impl Params for TailsitterStabilizer {
    fn param_count(&self) -> usize {
        self.hover.param_count() + self.yaw_fade.param_count() + self.plane.param_count()
    }

    fn param_name(&self, index: usize) -> Option<&'static str> {
        match locate(&[&self.hover, &self.yaw_fade, &self.plane], index)? {
            (0, i) => self.hover.param_name(i),
            (1, i) => self.yaw_fade.param_name(i),
            (_, i) => self.plane.param_name(i),
        }
    }

    fn param_at(&self, index: usize) -> Option<f32> {
        match locate(&[&self.hover, &self.yaw_fade, &self.plane], index)? {
            (0, i) => self.hover.param_at(i),
            (1, i) => self.yaw_fade.param_at(i),
            (_, i) => self.plane.param_at(i),
        }
    }

    fn requires_disarmed(&self, index: usize) -> bool {
        requires_disarmed_in(&[&self.hover, &self.yaw_fade, &self.plane], index)
    }

    fn set_param_at(&mut self, index: usize, value: f32) -> Result<(), ParamError> {
        let result = match locate(&[&self.hover, &self.yaw_fade, &self.plane], index)
            .ok_or(ParamError::Unknown)?
        {
            (0, i) => self.hover.set_param_at(i, value),
            (1, i) => self.yaw_fade.set_param_at(i, value),
            (_, i) => self.plane.set_param_at(i, value),
        };
        self.sync_config();
        result
    }
}

/// Hover probes, on the hover side in its view: they fly only while the hover side does.
impl Tunable<TunedLoop> for TailsitterStabilizer {
    fn start_probe(
        &mut self,
        target: TunedLoop,
        config: ProbeConfig,
        buffer: &'static mut ProbeBuffer,
    ) -> Option<StoppedProbe<TunedLoop>> {
        self.hover.start_probe(target, config, buffer)
    }

    fn probe(&self) -> Option<(TunedLoop, ProbeStatus)> {
        self.hover.probe()
    }

    fn stop_probe(&mut self) -> Option<StoppedProbe<TunedLoop>> {
        self.hover.stop_probe()
    }

    /// The hover view's: autotune judges the hover in its view axes.
    fn probe_frame(&self) -> UnitQuaternion<f32> {
        self.hover.probe_frame()
    }
}

/// Plane probes, on the plane side: they fly only while it does, and a transition ramp
/// interrupts them.
impl Tunable<PlaneLoop> for TailsitterStabilizer {
    fn start_probe(
        &mut self,
        target: PlaneLoop,
        config: ProbeConfig,
        buffer: &'static mut ProbeBuffer,
    ) -> Option<StoppedProbe<PlaneLoop>> {
        self.plane.start_probe(target, config, buffer)
    }

    fn probe(&self) -> Option<(PlaneLoop, ProbeStatus)> {
        self.plane.probe()
    }

    fn stop_probe(&mut self) -> Option<StoppedProbe<PlaneLoop>> {
        self.plane.stop_probe()
    }
}
