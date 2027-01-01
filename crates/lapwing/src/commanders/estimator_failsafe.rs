//! Arming and landing on what the estimator trusts: see [`EstimatorFailsafe`].
//!
//! An estimator says which parts of its estimate can be flown on ([`EstimatorHealth`]). Before
//! arming, that decides whether the vehicle may arm; in flight, losing the position a waypoint
//! needs lands it, as ArduPilot's EKF failsafe does (`Copter::ekf_check`, `FS_EKF_ACTION` 1),
//! and losing the height descends it on its climb rate, as PX4's `Descend` does.

use crate::commanders::touchdown::{GuidanceReading, LandTouchdown};
use crate::commanders::{
    ArmBlocker, ArmBlockers, ArmHold, DEFAULT_REARM_QUIET_S, DEFAULT_TAKEOVER_STICK_DELTA,
    DescendTouchdown, DescendTouchdownConfig, FailsafeCommander, Fallback, LinkedCommander,
    TouchdownConfig, failsafe::sticks_moved,
};
use crate::controllers::{InvalidConfig, Section, check_limit, check_positive};
use crate::estimation::EstimatorHealth;
use crate::params::Params;
use crate::{
    Command, Commander, ControlInput, DescendCommand, FailsafeState, LandCommand, Vec2,
    VehicleState,
};

#[cfg(test)]
mod tests;

/// Default [`EstimatorFailsafeConfig::lost_for_s`]: ArduPilot's `Copter::ekf_check` needs 1 s
/// of bad estimates (10 checks at 10 Hz) before its failsafe.
pub const DEFAULT_LOST_FOR_S: f32 = 1.0;

/// What an [`EstimatorFailsafe`] needs from the estimate, and how long a loss must last.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EstimatorFailsafeConfig {
    /// The parts of the estimate that must be trusted before the vehicle arms: each one set
    /// here must be set in the health. Defaults to tilt, heading, and height (`vertical`), what
    /// a copter holds without a position.
    pub arm_requires: EstimatorHealth,
    /// How long, in s, a part the flight needs must stay untrusted before the vehicle lands or
    /// descends, so a moment's loss doesn't. Must be non-negative and finite. Defaults to
    /// [`DEFAULT_LOST_FOR_S`].
    pub lost_for_s: f32,
    /// When the land has touched down, or a copter has rested on the ground since it started, and
    /// the vehicle disarms.
    pub touchdown: TouchdownConfig,
    /// When the descend has touched down, and the vehicle disarms.
    pub descend_touchdown: DescendTouchdownConfig,
    /// How long, in s, the inner commander's arm request must stay dropped after a land or
    /// descend touches down before a new one arms the vehicle. Higher: a companion repeating
    /// its arm request at longer intervals still can't re-arm the landed vehicle, and an
    /// operator waits longer to arm again. Must be non-negative and finite. Defaults to
    /// [`DEFAULT_REARM_QUIET_S`].
    pub rearm_quiet_s: f32,
    /// How far a stick axis (normalized) must move from where it was when a land or descend
    /// started under an outer hold ([`Commander::flown_instead`]) before the pilot's sticks
    /// take the vehicle back from it. Under a hold the sticks never flew: they may rest at zero
    /// throttle, and handing the vehicle to them would drop it. Lower: a lighter touch takes
    /// over, and stick noise can too. Must be positive and finite. Defaults to
    /// [`DEFAULT_TAKEOVER_STICK_DELTA`].
    pub takeover_stick_delta: f32,
}

impl Default for EstimatorFailsafeConfig {
    fn default() -> Self {
        Self {
            arm_requires: EstimatorHealth {
                tilt: true,
                heading: true,
                vertical: true,
                horizontal: false,
            },
            lost_for_s: DEFAULT_LOST_FOR_S,
            touchdown: TouchdownConfig::default(),
            descend_touchdown: DescendTouchdownConfig::default(),
            rearm_quiet_s: DEFAULT_REARM_QUIET_S,
            takeover_stick_delta: DEFAULT_TAKEOVER_STICK_DELTA,
        }
    }
}

impl EstimatorFailsafeConfig {
    /// Checks the documented requirements of every field, and the touchdown configs
    /// ([`TouchdownConfig::validate`], section `touchdown`;
    /// [`DescendTouchdownConfig::validate`], section `descend_touchdown`).
    ///
    /// # Errors
    ///
    /// [`InvalidConfig`] naming the first field out of range.
    pub fn validate(&self) -> Result<(), InvalidConfig> {
        check_limit("lost_for_s", self.lost_for_s)?;
        check_limit("rearm_quiet_s", self.rearm_quiet_s)?;
        check_positive("takeover_stick_delta", self.takeover_stick_delta)?;
        self.touchdown
            .validate()
            .map_err(|e| e.in_section(Section::Touchdown))?;
        self.descend_touchdown
            .validate()
            .map_err(|e| e.in_section(Section::DescendTouchdown))
    }
}

/// Flies `inner`, arming only on a trusted estimate, landing when a waypoint loses the
/// position it flies to, and descending when a flight on the height loses it.
///
/// The application hands it the estimator's health before each tick
/// ([`set_health`](Self::set_health)), from
/// [`Estimator::health`](crate::estimation::Estimator::health).
///
/// - **Arming** needs every part of the estimate in
///   [`arm_requires`](EstimatorFailsafeConfig::arm_requires) trusted. An arm request before then
///   is refused, as ArduPilot's and PX4's arming checks refuse one: the vehicle stays disarmed
///   until the request drops and comes back, rather than arming on its own once the estimator
///   aligns, after a ground station was told the arm failed. Once armed, the vehicle stays
///   armed whatever the health, until the inner commander disarms it or a land touches down.
/// - **In flight**, a part the flight needs that stays untrusted for
///   [`lost_for_s`](EstimatorFailsafeConfig::lost_for_s) is reacted to:
///
///   | Untrusted | Reaction |
///   |---|---|
///   | `vertical` (height and climb rate), flying on the height: a [`ControlInput::AltitudeHold`], [`ControlInput::Waypoint`], or [`ControlInput::Land`] | descend ([`ControlInput::Descend`]), on the climb rate alone |
///   | `horizontal` (position), flying a [`ControlInput::Waypoint`] or [`ControlInput::Land`] to a position | land, without a position |
///   | `tilt` | none: a land or a descend can't fly without one either |
///   | `heading` | none: a copter holds its height and level without one |
///
///   With both lost, the vehicle descends, and a land that loses the height too turns into a
///   descend. A land flies the height: on the accelerometer alone that drifts until the land
///   never comes down or the hold climbs away, where the climb rate stays close for tens of
///   seconds (#736). ArduPilot's EKF failsafe lands (`FS_EKF_ACTION` 1); PX4 descends or
///   terminates (`Failsafe::checkModeFallback`), its descend without a vertical velocity on
///   thrust alone (`FlightTaskDescend`). Neither disarms a flying vehicle on a bad estimate,
///   and neither does this.
/// - **The land or descend** runs until it touches down, whatever the health does meanwhile, as
///   ArduPilot's land does, unless the pilot takes over in a flight the estimate can fly: a
///   land ends on an input that needs no position (attitude, an altitude hold, a waypoint or a
///   land at no position), as ArduPilot's `Copter::set_mode` still enters a mode that needs no
///   position after its EKF failsafe; a descend only on one that needs no height either
///   (attitude, rates). Only the pilot's input does: while the inner commander reports its
///   fallback flying ([`FailsafeState::Fallback`] or
///   [`AwaitingSticks`](FailsafeState::AwaitingSticks)), its hold comes down on. A disarm from
///   the inner commander is honored at any time. On touchdown
///   ([`TouchdownDetector`](super::TouchdownDetector) for a land, [`DescendTouchdown`] for a
///   descend, whose thrust cuts pass through as [`DescendCommand::cut_thrust`]) the vehicle
///   disarms. A land that starts on the ground never descends: a copter in one is down once it
///   has rested there for [`TouchdownConfig::hold_s`], by guidance's reading
///   ([`set_landed`](Self::set_landed)) and its own speed, as a [`FailsafeCommander`]'s land is.
///   While a wing may carry the vehicle, a land's descent that stops isn't the ground
///   ([`set_wing_may_carry`](Self::set_wing_may_carry)).
///   The vehicle stays disarmed until the inner commander's arm request has stayed dropped for
///   [`rearm_quiet_s`](EstimatorFailsafeConfig::rearm_quiet_s) and comes back. A companion
///   that keeps repeating its arm request (`link_pilot`'s, a mission's while it arms) never
///   re-arms the landed vehicle: ArduPilot's land mode refuses arming
///   (`ModeLand::allows_arming`), so a new arm there needs a mode change, a deliberate act.
/// - **Under an outer hold** (an [`AutotuneHold`](crate::commanders::AutotuneHold) around
///   it, which tells it what it flies through [`Commander::flown_instead`]), the loss is judged
///   on the hold's input, not the inner commander's: a position hold on a lost position lands,
///   and on a lost height descends, as the inner commander's own waypoint would. The hold then
///   lets go of the land or descend it sees. The pilot's sticks never flew under the hold, so
///   they may rest at zero throttle: such a reaction ends only once a stick axis moves
///   [`takeover_stick_delta`](EstimatorFailsafeConfig::takeover_stick_delta) from where it was
///   when the reaction started (or the input changes kind), in a flight the estimate can fly.
/// - **A descend the inner commander asks for** ([`ControlInput::Descend`], on any health) is
///   flown as the reaction's: it gets the thrust cuts and disarms on touchdown, since nothing
///   else reads touchdown without a height.
///
/// An inner commander that latches its arm request (a link's) only drops it on the next disarm
/// request: while [`holds_disarmed`](Self::holds_disarmed), the application syncs it to
/// disarmed, so the next arm request counts (after a touchdown, once none has come for
/// [`rearm_quiet_s`](EstimatorFailsafeConfig::rearm_quiet_s)). Over a [`FailsafeCommander`],
/// [`update_health`](EstimatorFailsafe::update_health) does both steps of each tick.
///
/// The inner commander runs every tick, flying or not, and its
/// [`failsafe`](Commander::failsafe) state passes through: that reports the link, and
/// [`is_landing`](Self::is_landing) and [`is_descending`](Self::is_descending) this
/// failsafe's land or descend.
///
/// # Examples
///
/// ```
/// use lapwing::commanders::{EstimatorFailsafe, EstimatorFailsafeConfig};
/// use lapwing::estimation::EstimatorHealth;
/// use lapwing::{Command, Commander, ControlInput, VehicleState};
///
/// struct ArmSwitch(bool);
/// impl Commander for ArmSwitch {
///     fn next_command(&mut self, _dt: f32, _state: &VehicleState) -> Command {
///         Command::new(self.0, ControlInput::AltitudeHold(Default::default()))
///     }
/// }
///
/// let mut commander = EstimatorFailsafe::new(ArmSwitch(true), EstimatorFailsafeConfig::default())?;
/// let state = VehicleState::default();
/// commander.set_health(EstimatorHealth::default()); // aligning
/// assert!(!commander.next_command(0.004, &state).arm);
/// assert!(commander.holds_disarmed());
///
/// let trusted = EstimatorHealth { tilt: true, heading: true, vertical: true, horizontal: false };
/// commander.set_health(trusted);
/// assert!(!commander.next_command(0.004, &state).arm, "refused until asked again");
///
/// commander.inner_mut().0 = false;
/// commander.next_command(0.004, &state);
/// commander.inner_mut().0 = true;
/// assert!(commander.next_command(0.004, &state).arm);
/// # Ok::<(), lapwing::controllers::InvalidConfig>(())
/// ```
#[derive(Debug)]
pub struct EstimatorFailsafe<C> {
    inner: C,
    config: EstimatorFailsafeConfig,
    health: EstimatorHealth,
    /// How long a part the flight needs has been untrusted, in s.
    lost_s: f32,
    /// What it flies in place of the inner commander, if anything.
    reaction: Option<Reaction>,
    /// What an outer commander flies in place of this one's command on the coming tick
    /// ([`Commander::flown_instead`]), taken by that tick.
    held: Option<ControlInput>,
    /// The pilot's input when the reaction started under an outer hold: the reaction ends only
    /// once the sticks move away from it. `None` for a reaction started on the pilot's own
    /// input, which ends on the input kind alone.
    takeover_reference: Option<ControlInput>,
    /// Holds the vehicle disarmed until the inner commander's arm request has stayed dropped:
    /// for no time after a refused arm request, for
    /// [`EstimatorFailsafeConfig::rearm_quiet_s`] after a touchdown.
    hold: ArmHold,
    /// The last command flown.
    last: Command,
    /// What guidance read, for the coming tick ([`set_landed`](Self::set_landed),
    /// [`set_touched_down`](Self::set_touched_down),
    /// [`set_wing_may_carry`](Self::set_wing_may_carry)), taken by that tick.
    guidance: GuidanceReading,
    touchdown: LandTouchdown,
    descend_touchdown: DescendTouchdown,
}

/// What an [`EstimatorFailsafe`] flies in place of the inner commander, for the part of the
/// estimate it lost.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Reaction {
    /// A land without a position: the position was lost.
    Land,
    /// A descend without a height: the height was lost.
    Descend,
}

impl Reaction {
    /// The input it flies, before any thrust cut.
    fn input(self) -> ControlInput {
        match self {
            Reaction::Land => ControlInput::Land(LandCommand {
                position_m: Vec2::repeat(f32::NAN),
            }),
            Reaction::Descend => ControlInput::Descend(DescendCommand::default()),
        }
    }

    /// Whether the pilot's `input` needs what this reaction was to, so it can't end it.
    fn holds_against(self, input: &ControlInput) -> bool {
        match self {
            Reaction::Land => needs_position(input),
            Reaction::Descend => {
                needs_position(input)
                    || needs_height(input)
                    || matches!(input, ControlInput::Descend(_))
            }
        }
    }
}

impl<C: Commander> EstimatorFailsafe<C> {
    /// Flies `inner`, gated on the estimate per `config`. Trusts nothing until the first
    /// [`set_health`](Self::set_health).
    ///
    /// # Errors
    ///
    /// [`InvalidConfig`] if `config` fails [`EstimatorFailsafeConfig::validate`].
    pub fn new(inner: C, config: EstimatorFailsafeConfig) -> Result<Self, InvalidConfig> {
        config.validate()?;
        let touchdown = LandTouchdown::new(config.touchdown)?;
        let descend_touchdown = DescendTouchdown::new(config.descend_touchdown)?;
        Ok(Self {
            inner,
            config,
            health: EstimatorHealth::default(),
            lost_s: 0.0,
            reaction: None,
            held: None,
            takeover_reference: None,
            hold: ArmHold::default(),
            last: Command::default(),
            guidance: GuidanceReading::default(),
            touchdown,
            descend_touchdown,
        })
    }

    /// Sets what the estimate can be trusted for, as of the coming tick.
    pub fn set_health(&mut self, health: EstimatorHealth) {
        self.health = health;
    }

    /// Takes a copter's ground reading from the last tick
    /// ([`Guidance::landed`](crate::Guidance::landed)), for the coming tick only: call it before
    /// each one, or a copter that loses its position on the ground lands there and stays armed.
    ///
    /// **Copters only**, and not forwarded: a [`FailsafeCommander`] inside takes its own
    /// ([`FailsafeCommander::set_landed`], which also says why a vehicle with a wing hands over
    /// `None`). [`CrashDisarm::update`](super::CrashDisarm::update) hands it to both.
    ///
    /// # Examples
    ///
    /// ```
    /// use lapwing::commanders::{EstimatorFailsafe, EstimatorFailsafeConfig};
    /// use lapwing::estimation::EstimatorHealth;
    /// use lapwing::testing::ConstantCommander;
    /// use lapwing::{Command, Commander, ControlInput, VehicleState};
    ///
    /// // Armed on the ground under a waypoint, at a position the estimate lacks.
    /// let waypoint = Command::new(true, ControlInput::Waypoint(Default::default()));
    /// let mut commander =
    ///     EstimatorFailsafe::new(ConstantCommander::new(waypoint), EstimatorFailsafeConfig::default())?;
    /// commander.set_health(EstimatorHealth {
    ///     tilt: true,
    ///     heading: true,
    ///     vertical: true,
    ///     horizontal: false,
    /// });
    /// let mut armed_for = |ticks| {
    ///     let mut armed = false;
    ///     for _ in 0..ticks {
    ///         // In an application: `flight_loop.guidance().landed()`.
    ///         commander.set_landed(Some(true));
    ///         armed = commander.next_command(0.1, &VehicleState::default()).arm;
    ///     }
    ///     armed
    /// };
    /// assert!(armed_for(15)); // the position lost for 1 s, then a land
    /// assert!(!armed_for(10)); // on the ground for 1 s of it: disarmed
    /// # Ok::<(), lapwing::controllers::InvalidConfig>(())
    /// ```
    pub fn set_landed(&mut self, landed: Option<bool>) {
        self.guidance.landed = landed;
    }

    /// Takes whether guidance's own check says the land has come to stand on the ground, as of the
    /// last tick ([`Guidance::touched_down`](crate::Guidance::touched_down)), for the coming tick
    /// only: call it before each one. This failsafe's land disarms on it in place of a
    /// descent that stops. Not forwarded: a [`FailsafeCommander`] inside takes its own
    /// ([`FailsafeCommander::set_touched_down`], which says more and has an example).
    /// [`CrashDisarm::update`](super::CrashDisarm::update) hands it to both.
    pub fn set_touched_down(&mut self, touched_down: Option<bool>) {
        self.guidance.touched_down = touched_down;
    }

    /// Takes whether a wing may be holding the vehicle up, as of the last tick
    /// ([`Guidance::wing_may_carry`](crate::Guidance::wing_may_carry)), for the coming tick only:
    /// while it is `true`, the stop of this failsafe's land isn't a touchdown. Call it before each
    /// tick for a vehicle with a wing. Not forwarded: a [`FailsafeCommander`] inside takes its own
    /// ([`FailsafeCommander::set_wing_may_carry`], which says why and has an example).
    /// [`CrashDisarm::update`](super::CrashDisarm::update) hands it to both.
    pub fn set_wing_may_carry(&mut self, wing_may_carry: bool) {
        self.guidance.wing_may_carry = wing_may_carry;
    }

    /// The inner commander.
    pub fn inner(&self) -> &C {
        &self.inner
    }

    /// The inner commander, to change between ticks.
    pub fn inner_mut(&mut self) -> &mut C {
        &mut self.inner
    }

    /// Whether the vehicle is held disarmed until the inner commander's arm request drops: after
    /// an arm request the estimate couldn't support, or, for
    /// [`rearm_quiet_s`](EstimatorFailsafeConfig::rearm_quiet_s), after a touchdown.
    pub fn holds_disarmed(&self) -> bool {
        self.hold.is_held()
    }

    /// Whether the vehicle is landing on a lost position.
    pub fn is_landing(&self) -> bool {
        self.reaction == Some(Reaction::Land)
    }

    /// Whether the vehicle is descending: on a lost height, or because the inner commander asked
    /// for a descend.
    pub fn is_descending(&self) -> bool {
        self.reaction == Some(Reaction::Descend)
    }

    /// The parts of [`arm_requires`](EstimatorFailsafeConfig::arm_requires) the health set by
    /// [`set_health`](Self::set_health) doesn't trust: what refuses an arm request now. Empty
    /// when the vehicle may arm.
    ///
    /// # Examples
    ///
    /// ```
    /// use lapwing::commanders::{ArmBlocker, EstimatorFailsafe, EstimatorFailsafeConfig};
    /// use lapwing::estimation::EstimatorHealth;
    /// use lapwing::testing::ConstantCommander;
    ///
    /// let mut commander =
    ///     EstimatorFailsafe::new(ConstantCommander::default(), EstimatorFailsafeConfig::default())?;
    /// commander.set_health(EstimatorHealth { tilt: true, vertical: true, ..Default::default() });
    /// let blockers: Vec<_> = commander.arm_blockers().iter().collect();
    /// assert_eq!(blockers, [ArmBlocker::EstimatorHeading]);
    /// # Ok::<(), lapwing::controllers::InvalidConfig>(())
    /// ```
    pub fn arm_blockers(&self) -> ArmBlockers {
        let required = &self.config.arm_requires;
        let health = &self.health;
        [
            (required.tilt && !health.tilt, ArmBlocker::EstimatorTilt),
            (
                required.heading && !health.heading,
                ArmBlocker::EstimatorHeading,
            ),
            (
                required.vertical && !health.vertical,
                ArmBlocker::EstimatorVertical,
            ),
            (
                required.horizontal && !health.horizontal,
                ArmBlocker::EstimatorHorizontal,
            ),
        ]
        .into_iter()
        .filter_map(|(blocks, blocker)| blocks.then_some(blocker))
        .collect()
    }

    /// Whether flying `input` needs a part of the estimate that isn't trusted.
    fn needs_what_is_lost(&self, input: &ControlInput) -> bool {
        (needs_position(input) && !self.health.horizontal)
            || (needs_height(input) && !self.health.vertical)
    }

    /// Whether the inner commander's input is the pilot's: no fallback of its own flies.
    fn pilot_flies(&self) -> bool {
        matches!(self.inner.failsafe(), None | Some(FailsafeState::Primary))
    }

    /// `command`, with the arm gate and any reaction applied, before touchdown. `held` is what
    /// an outer hold flies in place of `command`'s input this tick, if anything: the loss is
    /// judged on it.
    fn gate(&mut self, dt: f32, command: Command, held: Option<ControlInput>) -> Command {
        if !command.arm {
            // A disarm from the inner commander is honored at once, and ends any reaction.
            self.end_reaction();
            self.lost_s = 0.0;
            self.hold.update(dt, false);
            return command;
        }
        if !self.hold.is_held() && !self.last.arm && !self.arm_blockers().is_empty() {
            // Refused, and not acted on once the estimate is trusted.
            self.hold.start(0.0);
        }
        if self.hold.update(dt, true) {
            return Command {
                arm: false,
                ..command
            };
        }
        if let Some(reaction) = self.reaction
            && self.pilot_flies()
            && !reaction.holds_against(&command.input)
            && self.moved_off_reference(&command.input)
        {
            // The pilot took over in a flight the estimate can fly.
            self.end_reaction();
        }
        if self.reaction.is_none() && matches!(command.input, ControlInput::Descend(_)) {
            // A descend the inner commander asks for is flown as the reaction is: its thrust
            // cuts and touchdown are this commander's, or nothing would disarm it.
            self.reaction = Some(Reaction::Descend);
        }
        if self.reaction != Some(Reaction::Descend) && self.last.arm {
            let judged = held.unwrap_or(command.input);
            let flown = self.reaction.map_or(judged, Reaction::input);
            self.lost_s = if self.needs_what_is_lost(&flown) {
                self.lost_s + dt
            } else {
                0.0
            };
            if self.lost_s >= self.config.lost_for_s {
                if self.reaction.is_none() {
                    // Under a hold the pilot's sticks never flew; a land turning into a
                    // descend keeps the reference it started with.
                    self.takeover_reference = held.map(|_| command.input);
                }
                // A lost height comes first: a land would fly it.
                self.reaction = Some(if self.health.vertical {
                    Reaction::Land
                } else {
                    Reaction::Descend
                });
                self.lost_s = 0.0;
            }
        }
        match self.reaction {
            Some(reaction) => Command {
                input: reaction.input(),
                ..command
            },
            None => command,
        }
    }

    /// Whether the pilot's `input` moved away from the `takeover_reference` a reaction under a
    /// hold started with; always, for one started on the pilot's own input.
    fn moved_off_reference(&self, input: &ControlInput) -> bool {
        self.takeover_reference.is_none_or(|reference| {
            sticks_moved(&reference, input, self.config.takeover_stick_delta)
        })
    }

    /// Ends any reaction, and its take-over reference with it.
    fn end_reaction(&mut self) {
        self.reaction = None;
        self.takeover_reference = None;
    }

    /// `command`, with a descend's thrust cuts, and disarmed once the land or descend it flies
    /// is down, a land by what `guidance` read too.
    fn disarm_on_touchdown(
        &mut self,
        dt: f32,
        guidance: GuidanceReading,
        state: &VehicleState,
        command: Command,
    ) -> Command {
        let reaction = self.reaction.filter(|_| command.arm);
        if reaction != Some(Reaction::Land) {
            self.touchdown.reset();
        }
        if reaction != Some(Reaction::Descend) {
            self.descend_touchdown.reset();
        }
        let (touched_down, command) = match reaction {
            None => return command,
            Some(Reaction::Land) => (self.touchdown.update(dt, guidance, state), command),
            Some(Reaction::Descend) => {
                let step = self.descend_touchdown.update(dt, state);
                let input = ControlInput::Descend(DescendCommand {
                    cut_thrust: step.cut_thrust,
                });
                (step.touched_down, Command { input, ..command })
            }
        };
        if !touched_down {
            return command;
        }
        self.end_reaction();
        self.lost_s = 0.0;
        self.hold.start(self.config.rearm_quiet_s);
        Command {
            arm: false,
            ..command
        }
    }
}

impl<P: LinkedCommander, F: Fallback> EstimatorFailsafe<FailsafeCommander<P, F>> {
    /// Sets what the estimate can be trusted for, as of the coming tick
    /// ([`set_health`](Self::set_health)), and, while the vehicle is
    /// [held disarmed](Self::holds_disarmed), drops the primary commander's latched arm request
    /// ([`LinkedCommander::sync_arm`]): the hold then ends on a tick with no new request (after
    /// a touchdown, once none has come for
    /// [`rearm_quiet_s`](EstimatorFailsafeConfig::rearm_quiet_s)), and the primary's next arm
    /// request is a fresh one. Returns whether the vehicle is held disarmed.
    ///
    /// Call it once per tick, before the primary's source is polled (the link's frames routed
    /// to it), so an arm request arriving this tick is latched after the drop, not wiped by it.
    ///
    /// # Examples
    ///
    /// ```
    /// use lapwing::commanders::{
    ///     EstimatorFailsafe, EstimatorFailsafeConfig, FailsafeCommander, FailsafeConfig,
    ///     HoldCommander, LinkedCommander,
    /// };
    /// use lapwing::estimation::EstimatorHealth;
    /// use lapwing::{Command, Commander, ControlInput, VehicleState};
    ///
    /// /// A link that latches its last arm request.
    /// struct Link(bool);
    /// impl Commander for Link {
    ///     fn next_command(&mut self, _dt: f32, _state: &VehicleState) -> Command {
    ///         Command::new(self.0, ControlInput::default())
    ///     }
    /// }
    /// impl LinkedCommander for Link {
    ///     fn since_update_s(&self) -> Option<f32> { Some(0.0) }
    ///     fn sync_arm(&mut self, armed: bool) { self.0 = armed; }
    ///     fn sync_regime(&mut self, _regime: lapwing::FlightRegime) {}
    /// }
    ///
    /// let link = FailsafeCommander::new(Link(false), HoldCommander::default(), FailsafeConfig::default())?;
    /// let mut commander = EstimatorFailsafe::new(link, EstimatorFailsafeConfig::default())?;
    /// let state = VehicleState::default();
    /// let aligning = EstimatorHealth::default();
    /// let mut tick = |commander: &mut EstimatorFailsafe<_>| {
    ///     let held = commander.update_health(aligning); // before polling the link
    ///     (held, commander.next_command(0.1, &state).arm)
    /// };
    /// for _ in 0..20 {
    ///     tick(&mut commander); // the link failsafe hands the fresh link control
    /// }
    ///
    /// commander.inner_mut().primary_mut().0 = true; // the companion asks to arm
    /// assert_eq!(tick(&mut commander), (false, false), "refused: the estimate is aligning");
    /// assert_eq!(tick(&mut commander), (true, false), "held: the request dropped");
    /// assert!(!commander.inner().primary().0);
    /// assert!(!commander.holds_disarmed(), "the hold ended: the next request counts");
    /// # Ok::<(), lapwing::controllers::InvalidConfig>(())
    /// ```
    pub fn update_health(&mut self, health: EstimatorHealth) -> bool {
        self.set_health(health);
        let held = self.holds_disarmed();
        if held {
            self.inner.primary_mut().sync_arm(false);
        }
        held
    }
}

impl<C: Commander> Commander for EstimatorFailsafe<C> {
    fn next_command(&mut self, dt: f32, current_state: &VehicleState) -> Command {
        let held = self.held.take();
        let guidance = core::mem::take(&mut self.guidance);
        let command = self.inner.next_command(dt, current_state);
        let command = self.gate(dt, command, held);
        let command = self.disarm_on_touchdown(dt, guidance, current_state, command);
        self.last = command;
        command
    }

    fn failsafe(&self) -> Option<FailsafeState> {
        self.inner.failsafe()
    }

    fn crashed(&self) -> bool {
        self.inner.crashed()
    }

    fn params(&self) -> Option<&dyn Params> {
        self.inner.params()
    }

    fn params_mut(&mut self) -> Option<&mut dyn Params> {
        self.inner.params_mut()
    }

    /// Judges `input` on the coming tick, in place of the inner commander's (see the type). Not
    /// forwarded: what flies is this commander's to judge.
    fn flown_instead(&mut self, input: ControlInput) {
        self.held = Some(input);
    }
}

/// Whether flying `input` needs a horizontal position: a waypoint or a land at one. At a NaN
/// position, a waypoint holds the altitude, level, and a land descends level: neither needs one.
fn needs_position(input: &ControlInput) -> bool {
    let position_m = match input {
        ControlInput::Waypoint(waypoint) => waypoint.position_m,
        ControlInput::Land(land) => land.position_m,
        _ => return false,
    };
    position_m.iter().any(|m| m.is_finite())
}

/// Whether flying `input` needs a height: the altitude loop flies an altitude hold, a waypoint,
/// and a land, at a position or not.
fn needs_height(input: &ControlInput) -> bool {
    matches!(
        input,
        ControlInput::AltitudeHold(_) | ControlInput::Waypoint(_) | ControlInput::Land(_)
    )
}
