//! [`LandReturn`]: a quadplane's way back to the point it was told to land at, when the land
//! starts far from it.

use crate::commanders::touchdown::DESCENDING_MPS;
use crate::controllers::{InvalidConfig, check, check_limit};
use crate::{Configurable, ControlInput, LandCommand, Vec2, VehicleState, WaypointCommand};

mod params;
#[cfg(test)]
mod tests;

/// Default [`LandReturnConfig::speed_mps`], in m/s: the speed waypoints already fly tail first
/// ([`OffNoseSpeed`](super::OffNoseSpeed)), and ArduPilot's quadplane waypoint speed (`Q_WP_SPD`).
/// At 10 m/s the sim's Alia comes back as cleanly and a minute sooner, on a wing whose reverse
/// flow isn't fitted (#1087).
pub const DEFAULT_LAND_RETURN_SPEED_MPS: f32 = 5.0;

/// Least [`LandReturnConfig::speed_mps`], in m/s. Slower, the way back outlasts any battery: from
/// 720 m off, the sim's Alia is down after 15 min at 1 m/s, and still up after 66 min at 0.1 m/s
/// (#1101).
const MIN_LAND_RETURN_SPEED_MPS: f32 = 1.0;

/// Default [`LandReturnConfig::margin_s`], in s.
pub const DEFAULT_LAND_RETURN_MARGIN_S: f32 = 30.0;

/// How many times over the way back at the return's speed is allowed for before the vehicle gives
/// up: a wind that halves its speed over the ground still lets it arrive.
const TIMES_OVER: f32 = 2.0;

/// How long, in s, the vehicle is allowed to coast on at the speed the return starts with, on top
/// of the way there. The sim's Alia, told to land at 42 m/s in the forward transition, coasts
/// 280 m: 7 s of it (#1087).
const COAST_S: f32 = 10.0;

/// Settings of a quadplane's way back to the point it was told to land at, flown before the land
/// itself ([`QuadPlaneGuidance`](super::QuadPlaneGuidance)).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LandReturnConfig {
    /// Fastest flown back to the land point, in m/s. It also sets how far off the point a land
    /// flies back first: where the position loop would ask for more than this. A land told while
    /// moving faster than this slows to it before it descends. Higher: down
    /// sooner, but tail first the wing pitches the vehicle up, and past some speed flips it.
    /// Finite, and at least 1 m/s: slower, the way back outlasts any battery. Defaults to [`DEFAULT_LAND_RETURN_SPEED_MPS`].
    pub speed_mps: f32,
    /// Time allowed for turning and gathering speed, in s, on top of twice the way back at
    /// `speed_mps`, coasting included; past both it lands where it is. Longer: keeps trying
    /// against a wind it can hardly beat, at the battery's cost. Non-negative and finite. Defaults
    /// to [`DEFAULT_LAND_RETURN_MARGIN_S`].
    pub margin_s: f32,
}

impl Default for LandReturnConfig {
    fn default() -> Self {
        LandReturnConfig {
            speed_mps: DEFAULT_LAND_RETURN_SPEED_MPS,
            margin_s: DEFAULT_LAND_RETURN_MARGIN_S,
        }
    }
}

impl LandReturnConfig {
    /// `Ok` when the speed is at least 1 m/s and finite, and the margin non-negative and finite.
    ///
    /// # Errors
    ///
    /// [`InvalidConfig`] naming the first field out of range.
    ///
    /// # Examples
    ///
    /// ```
    /// use lapwing::guidance::vtol::LandReturnConfig;
    ///
    /// assert!(LandReturnConfig::default().validate().is_ok());
    /// let still = LandReturnConfig { speed_mps: 0.0, ..Default::default() };
    /// assert!(still.validate().is_err());
    /// ```
    pub fn validate(&self) -> Result<(), InvalidConfig> {
        check(
            "speed_mps",
            self.speed_mps >= MIN_LAND_RETURN_SPEED_MPS && self.speed_mps.is_finite(),
            "at least 1 m/s, finite",
        )?;
        check_limit("margin_s", self.margin_s)
    }
}

/// What a land does this tick.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
enum Phase {
    /// There is no land, or how far it is from its point isn't known: it lands as commanded,
    /// level while the position is unknown.
    #[default]
    Undecided,
    /// Flying back to the point at `altitude_m`, NaN until one is known.
    Returning { altitude_m: f32 },
    /// Landing at the point commanded, `point_m`.
    AtPoint { point_m: Vec2 },
    /// Landing where the return ended short of the point.
    Short { here_m: Vec2 },
}

/// Flies a land that starts far from its point back to it at the height it is at, no faster than
/// [`speed_mps`](LandReturnConfig::speed_mps), before it descends there.
///
/// A land's own way to its point has no speed limit: it assumes the vehicle is already there. Told
/// to land in cruise, a quadplane is carried hundreds of meters past by its back transition, and
/// flew back tail first at up to 38 m/s on the sim, which flipped it (#1087). Told so on its rotors
/// but still fast, in a forward transition, it is over the point and about to be far from it, so
/// that returns too.
///
/// The return always ends, by whichever comes first:
///
/// - **Near the point**, where the position loop asks for no more than `speed_mps`
///   (`distance · position_p ≤ speed_mps`), and no faster than `speed_mps` over the ground: it
///   lands there.
/// - **On the ground**, as the hover guidance reads it: it lands there.
/// - **Out of time**, [`margin_s`](LandReturnConfig::margin_s) and twice `distance / speed_mps`
///   from the start, as in a wind it can't beat: it lands where it is. The distance has what the
///   vehicle coasts at its speed then added. A point moved on the way doesn't add time.
///
/// Once it lands short of the point, on the ground or out of time, it stays with that: a new land
/// point is ignored until something other than a land is commanded.
///
/// While the position is unknown (not finite) it lands as commanded, level, the time still
/// running, and is judged again once the position is back. Any input but a land ends it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct LandReturn {
    config: LandReturnConfig,
    phase: Phase,
    /// The time the return has left, in s; `None` while this land hasn't had to return.
    left_s: Option<f32>,
    /// The return has ended, and the vehicle hasn't sunk since.
    awaits_sink: bool,
}

impl LandReturn {
    /// No land flown yet, with `config` (validated by the caller).
    pub(crate) fn new(config: LandReturnConfig) -> Self {
        LandReturn {
            config,
            phase: Phase::Undecided,
            left_s: None,
            awaits_sink: false,
        }
    }

    /// Forgets the land: call whenever anything else is flown.
    pub(super) fn reset(&mut self) {
        *self = Self::new(self.config);
    }

    /// What to fly for `land` this tick: a waypoint while returning, else a land. `landed` is the
    /// hover guidance's ground reading, and `position_p` its position loop's gain, in (m/s)/m.
    pub(super) fn input(
        &mut self,
        dt: f32,
        land: &LandCommand,
        landed: Option<bool>,
        position_p: f32,
        state: &VehicleState,
    ) -> ControlInput {
        let was_returning = self.returning();
        self.left_s = self.left_s.map(|left_s| left_s - dt);
        self.phase = self.next_phase(land, landed == Some(true), position_p, state);
        // `<` is false for NaN: an unknown climb isn't a sink.
        let sinks = state.velocity_mps.z < -DESCENDING_MPS;
        self.awaits_sink = (self.awaits_sink || was_returning) && landed != Some(true) && !sinks;
        match self.phase {
            Phase::Returning { altitude_m } => ControlInput::Waypoint(WaypointCommand {
                position_m: land.position_m,
                altitude_m,
                cruise_speed_mps: self.config.speed_mps,
                ..Default::default()
            }),
            Phase::Short { here_m } => ControlInput::Land(LandCommand { position_m: here_m }),
            Phase::Undecided | Phase::AtPoint { .. } => ControlInput::Land(*land),
        }
    }

    /// The phase this tick flies, starting the return's clock with the return.
    fn next_phase(
        &mut self,
        land: &LandCommand,
        on_the_ground: bool,
        position_p: f32,
        state: &VehicleState,
    ) -> Phase {
        match self.phase {
            Phase::Short { .. } => return self.phase,
            Phase::AtPoint { point_m } if point_m == land.position_m => return self.phase,
            _ => {}
        }
        let here_m = state.position_m.xy();
        let distance_m = (land.position_m - here_m).norm();
        if !distance_m.is_finite() {
            return Phase::Undecided;
        }
        let speed_mps = self.config.speed_mps;
        let over_ground_mps = Some(state.velocity_mps.xy().norm())
            .filter(|mps| mps.is_finite())
            .unwrap_or(0.0);
        if distance_m * position_p <= speed_mps && over_ground_mps <= speed_mps {
            self.left_s = None;
            return Phase::AtPoint {
                point_m: land.position_m,
            };
        }
        let way_m = distance_m + COAST_S * over_ground_mps;
        let left_s = *self
            .left_s
            .get_or_insert(self.config.margin_s + TIMES_OVER * way_m / speed_mps);
        if on_the_ground || left_s <= 0.0 {
            return Phase::Short { here_m };
        }
        let altitude_m = match self.phase {
            Phase::Returning { altitude_m } if altitude_m.is_finite() => altitude_m,
            _ => state.position_m.z,
        };
        Phase::Returning { altitude_m }
    }

    fn returning(&self) -> bool {
        matches!(self.phase, Phase::Returning { .. })
    }

    /// Whether the vehicle flies level under a land because of the return: on the way back, and
    /// after it until the vehicle sinks or is on the ground. A failsafe reads a land that stopped
    /// sinking as down, and this one sank before the return and stops for it.
    pub(super) fn holds_level(&self) -> bool {
        self.returning() || self.awaits_sink
    }
}

impl Configurable for LandReturn {
    type Config = LandReturnConfig;

    fn config(&self) -> &LandReturnConfig {
        &self.config
    }

    /// Validates with [`LandReturnConfig::validate`]. A return under way takes the new speed from
    /// the next tick and keeps the time it was given.
    fn set_config(&mut self, config: LandReturnConfig) -> Result<(), InvalidConfig> {
        config.validate()?;
        self.config = config;
        Ok(())
    }
}
