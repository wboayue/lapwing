//! Falling back when a link-fed commander goes quiet: see [`FailsafeCommander`].
//!
//! A companion computer's link drops (late USB enumeration, a brownout, a crashed bridge), and
//! the flight controller, not the companion, decides what happens then. The primary commander
//! reports how long ago it last heard the link ([`LinkedCommander`]); when that exceeds a
//! timeout, a [`Fallback`] such as [`HoldCommander`] flies until the link has been back long
//! enough. A fallback that has flown an armed vehicle for long enough lands it, so a link lost for
//! good in flight ends on the ground, disarmed, rather than in a hold that lasts until the
//! battery runs out. A copter at rest on the ground, as guidance reads it, is disarmed there.

use crate::Configurable;
use crate::commanders::touchdown::{GroundRest, GuidanceReading, LandTouchdown};
use crate::commanders::{ArmHold, DEFAULT_REARM_QUIET_S, TouchdownConfig};
use crate::controllers::{InvalidConfig, Section, check_limit, check_positive};
use crate::math::all_finite;
use crate::params::Params;
use crate::{
    Command, Commander, ControlInput, ControlMode, FailsafeState, FlightRegime, LandCommand, Vec2,
    VehicleState, WaypointCommand,
};

mod params;
#[cfg(test)]
mod tests;

/// A [`Commander`] fed by a link, which knows how long ago it last heard it.
pub trait LinkedCommander: Commander {
    /// Seconds since the last valid message, as of the last
    /// [`next_command`](Commander::next_command) call; `None` if none has arrived. Measured on
    /// this side from the `dt` the commander is given, so it needs no clock from the sender.
    fn since_update_s(&self) -> Option<f32>;

    /// Sets the arm state this commander reports to `armed`. A [`FailsafeCommander`] calls it
    /// when it hands control back, with the vehicle's actual arm state, so an arm request this
    /// commander latched while the fallback flew (and that the vehicle never acted on) is
    /// dropped rather than arming the vehicle at the handover.
    fn sync_arm(&mut self, armed: bool);

    /// Sets the regime this commander requests to `regime`. A [`FailsafeCommander`] calls it
    /// when it hands control back, with the regime the fallback flew, so a regime request from
    /// before the link went quiet (or latched while the fallback flew) is dropped rather than
    /// transitioning the vehicle at the handover.
    fn sync_regime(&mut self, regime: FlightRegime);
}

/// A [`Commander`] that flies while a [`FailsafeCommander`]'s primary is stale.
pub trait Fallback: Commander {
    /// The failsafe switched to this fallback, with the vehicle in `state` and `last` the
    /// command that flew the tick before (disarmed and neutral before the first tick), so a
    /// fallback can keep its arm state or finish what it was doing, e.g. a land. Called once
    /// per switch, before this tick's [`next_command`](Commander::next_command). The default
    /// does nothing.
    fn engage(&mut self, state: &VehicleState, last: &Command) {
        let _ = (state, last);
    }

    /// Whether the primary may take over again once fresh. `false` keeps the fallback flying,
    /// e.g. a landing that must finish. The default always releases.
    fn can_release(&self) -> bool {
        true
    }

    /// The failsafe has flown this fallback over an armed vehicle for
    /// [`land_after_s`](FailsafeConfig::land_after_s): land, from this tick's
    /// [`next_command`](Commander::next_command) on, until engaged again. Called every tick past
    /// that time, so it must keep a land already started (a [`HoldCommander`] keeps the land's
    /// position). The default does nothing.
    fn land(&mut self) {}
}

/// [`FailsafeConfig::timeout_s`]'s default, in s: PX4's `COM_OF_LOSS_T`.
pub const DEFAULT_FAILSAFE_TIMEOUT_S: f32 = 1.0;

/// [`FailsafeConfig::rate_stream_timeout_s`]'s default, in s. A 720°/s roll stream cut on the
/// sim's quad turns 147° before the hold takes over, against 721° on the 1 s timeout (#779);
/// a stream must send faster than 5 Hz, and 10 Hz leaves room for jitter.
pub const DEFAULT_RATE_STREAM_TIMEOUT_S: f32 = 0.2;

/// [`FailsafeConfig::takeover_stick_delta`]'s and
/// [`EstimatorFailsafeConfig::takeover_stick_delta`](super::EstimatorFailsafeConfig::takeover_stick_delta)'s
/// default, normalized to full stick: a tenth of the stick's travel, clear of a joystick's
/// resting noise.
pub const DEFAULT_TAKEOVER_STICK_DELTA: f32 = 0.1;

/// [`FailsafeConfig::land_after_s`]'s default, in s: PX4's `COM_DL_LOSS_T`, its wait after a
/// data link loss before its action. With [`DEFAULT_FAILSAFE_TIMEOUT_S`] the descent starts 11 s
/// after the last message, between ArduPilot's (`FS_GCS_TIMEOUT` 5 s, then a 4 s pause in land)
/// and PX4's (`COM_DL_LOSS_T`, then `COM_FAIL_ACT_T`'s 5 s hold).
pub const DEFAULT_LAND_AFTER_S: f32 = 10.0;

/// [`FailsafeConfig::ground_disarm_after_s`]'s default, in s: with
/// [`DEFAULT_FAILSAFE_TIMEOUT_S`] a vehicle on the ground disarms 5 s after the last message, at
/// ArduPilot's `FS_GCS_TIMEOUT`, which is when its `Copter::should_disarm_on_failsafe` disarms a
/// landed copter. The wait alone doesn't tell the ground from the air: guidance can read a copter
/// in the air as landed for a moment (0.10 s on the sim, #1067), so the vehicle must have come to
/// rest too ([`FailsafeCommander`]'s **Disarms on the ground**).
/// A noisy climb rate delays that rest: on `FusionNav` at the sim's default 0.06 m/s GNSS velocity
/// error, 2 of 100 seeds disarm later than 5.1 s after the last message (12.4 s at worst), and at
/// 0.2 m/s 62 do (19.2 s) (#1047).
pub const DEFAULT_GROUND_DISARM_AFTER_S: f32 = 4.0;

/// When a [`FailsafeCommander`] falls back, and when it returns.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FailsafeConfig {
    /// The primary is stale once this many seconds pass without a message. Must be positive
    /// and finite. Defaults to [`DEFAULT_FAILSAFE_TIMEOUT_S`].
    pub timeout_s: f32,
    /// In place of [`timeout_s`](Self::timeout_s) while the primary flies absolute body rates
    /// ([`ControlInput::AbsoluteRate`]): a rate stream that stops keeps turning the vehicle at
    /// its last rates until the fallback flies, so it goes stale sooner than inputs that hold
    /// an attitude or a position. Lower: less rotation when a stream stops; too low, and a
    /// slow or jittery stream drops into the fallback (a stream slower than one message per
    /// this many seconds always does). Above `timeout_s` it acts as `timeout_s`. Must be
    /// positive and finite. Defaults to [`DEFAULT_RATE_STREAM_TIMEOUT_S`].
    pub rate_stream_timeout_s: f32,
    /// The primary takes over again only after it has been fresh this long without a break,
    /// so a flapping link doesn't toggle control. Must be non-negative and finite.
    pub recover_after_s: f32,
    /// How far a stick axis (normalized) must move before the primary's sticks take back an
    /// armed vehicle from the fallback, so a forgotten joystick resending the same positions
    /// can't drop the vehicle out of a hold. Must be positive and finite.
    pub takeover_stick_delta: f32,
    /// When a land the primary flies has touched down, and the vehicle disarms. Its thresholds
    /// also set the rest on the ground that [`ground_disarm_after_s`](Self::ground_disarm_after_s)
    /// needs.
    pub touchdown: TouchdownConfig,
    /// How long, in s, the primary's arm request must stay dropped after a land touches down
    /// before a new one arms the vehicle. Higher: a companion repeating its arm request at
    /// longer intervals still can't re-arm the landed vehicle, and an operator waits longer to
    /// arm again; 0 arms on a request after any tick without one. Taken at the touchdown: a
    /// change applies from the next one. Must be non-negative and finite. Defaults to
    /// [`DEFAULT_REARM_QUIET_S`].
    pub rearm_quiet_s: f32,
    /// How long, in s, the fallback flies an armed vehicle before it [lands](Fallback::land) it,
    /// counted from when the fallback took over (so [`timeout_s`](Self::timeout_s) more after
    /// the last message). Higher: a link that comes back later still finds the vehicle in the
    /// air, at the cost of battery spent holding; lower: a shorter outage ends the flight. 0
    /// never lands: the fallback flies until the link is back. The land disarms a copter at rest
    /// on the ground after the touchdown hold ([`TouchdownConfig::hold_s`]), even before
    /// [`ground_disarm_after_s`](Self::ground_disarm_after_s). Must be non-negative and finite.
    /// Defaults to [`DEFAULT_LAND_AFTER_S`].
    pub land_after_s: f32,
    /// How long, in s, the fallback flies an armed copter before it disarms one at rest on the
    /// ground ([`FailsafeCommander::set_landed`]), counted as
    /// [`land_after_s`](Self::land_after_s) is. Higher: a longer dropout on the ground keeps
    /// the arm, and a landed copter idles armed longer; lower: a shorter dropout ends in a
    /// disarm. 0 disarms as soon as it has rested for the touchdown hold
    /// ([`TouchdownConfig::hold_s`]), which every value waits for. It bounds a hold, not a land: a
    /// land on the ground, begun at [`land_after_s`](Self::land_after_s) or flying when the link
    /// was lost, disarms once the copter has rested for the touchdown hold, however long this is.
    /// Must be non-negative and finite. Defaults to [`DEFAULT_GROUND_DISARM_AFTER_S`].
    pub ground_disarm_after_s: f32,
}

impl Default for FailsafeConfig {
    /// Fall back after 1 s without a message, 0.2 s for a rate stream; land after 10 s of it, or
    /// disarm after 4 s on the ground; return after 1 s of messages, sticks once one axis has
    /// moved 0.1; touchdown per [`TouchdownConfig::default`]; re-arm after a touchdown once the
    /// arm request has stayed dropped for 1 s.
    fn default() -> Self {
        Self {
            timeout_s: DEFAULT_FAILSAFE_TIMEOUT_S,
            rate_stream_timeout_s: DEFAULT_RATE_STREAM_TIMEOUT_S,
            recover_after_s: 1.0,
            takeover_stick_delta: DEFAULT_TAKEOVER_STICK_DELTA,
            touchdown: TouchdownConfig::default(),
            rearm_quiet_s: DEFAULT_REARM_QUIET_S,
            land_after_s: DEFAULT_LAND_AFTER_S,
            ground_disarm_after_s: DEFAULT_GROUND_DISARM_AFTER_S,
        }
    }
}

impl FailsafeConfig {
    /// Checks the documented requirements of every field, and the touchdown config
    /// ([`TouchdownConfig::validate`], section `touchdown`).
    ///
    /// # Errors
    ///
    /// [`InvalidConfig`] naming the first field out of range.
    pub fn validate(&self) -> Result<(), InvalidConfig> {
        check_positive("timeout_s", self.timeout_s)?;
        check_positive("rate_stream_timeout_s", self.rate_stream_timeout_s)?;
        check_limit("recover_after_s", self.recover_after_s)?;
        check_positive("takeover_stick_delta", self.takeover_stick_delta)?;
        check_limit("rearm_quiet_s", self.rearm_quiet_s)?;
        check_limit("land_after_s", self.land_after_s)?;
        check_limit("ground_disarm_after_s", self.ground_disarm_after_s)?;
        self.touchdown
            .validate()
            .map_err(|e| e.in_section(Section::Touchdown))
    }
}

/// Flies a link-fed `primary` while it is fresh, and a `fallback` otherwise.
///
/// - **Starts in the fallback**: until the primary is heard, nothing it says is trusted.
/// - **Falls back** as soon as the primary has gone [`timeout_s`](FailsafeConfig::timeout_s)
///   without a message ([`rate_stream_timeout_s`](FailsafeConfig::rate_stream_timeout_s) while
///   it flies absolute body rates), [engaging](Fallback::engage) the fallback with the current
///   state and arm state.
/// - **Lands** a link lost for good: once the fallback has flown an armed vehicle for
///   [`land_after_s`](FailsafeConfig::land_after_s), it tells the fallback to
///   [land](Fallback::land), and the land disarms on touchdown (**Landing**). The time starts
///   over each time the fallback takes over, and counts while the primary is back but waits for
///   its sticks to move, so a forgotten joystick can't keep the vehicle up. A primary that takes
///   over mid-land flies again, as from the hold.
/// - **Disarms on the ground** (copters): a fallback that holds doesn't land, so no touchdown
///   disarms a vehicle armed on the ground. Once the fallback has flown it armed for
///   [`ground_disarm_after_s`](FailsafeConfig::ground_disarm_after_s), it disarms, held as after a
///   touchdown (**Landing**), if it has also rested for the touchdown hold
///   ([`TouchdownConfig::hold_s`]) without a break: guidance reads it landed, its vertical speed
///   is under [`TouchdownConfig::stopped_mps`] (an unknown one isn't), and its speed across the
///   ground isn't known to reach
///   [`DEFAULT_MAX_HORIZONTAL_MPS`](crate::guidance::copter::DEFAULT_MAX_HORIZONTAL_MPS), the
///   most guidance reads landed itself. Neither part is enough alone: guidance can read landed in
///   the air, and a hover is as still as the ground. The application hands over guidance's
///   reading before each tick ([`set_landed`](Self::set_landed), copters only). Without one, a
///   vehicle on the ground stays armed.
/// - **Returns** once the primary has been fresh for
///   [`recover_after_s`](FailsafeConfig::recover_after_s) without a break and the fallback
///   [can release](Fallback::can_release). To an **armed** vehicle, sticks (an attitude or rate
///   command) take over only once an axis has moved
///   [`takeover_stick_delta`](FailsafeConfig::takeover_stick_delta) from where it was when the
///   primary recovered, so a joystick left at low throttle can't drop the vehicle out of a hold;
///   a waypoint, or anything to a disarmed vehicle, takes over at once.
/// - **At the handover**, the primary's arm state is [synced](LinkedCommander::sync_arm) to the
///   vehicle's (disarmed if either the vehicle or the primary is), so an arm request made while
///   the fallback flew doesn't arm the vehicle; a new one does. Its regime is
///   [synced](LinkedCommander::sync_regime) to the one the fallback flew (a [`HoldCommander`]
///   flies [`FlightRegime::Copter`]), so a VTOL brought back to a hover stays there until the
///   primary requests plane again.
/// - **Arming:** the fallback may keep the vehicle armed or disarm it, but never arms it (a
///   [`HoldCommander`] keeps the arm state it was engaged with), and a fresh primary's disarm
///   is always honored, even while it waits to take over.
/// - **Landing:** while an armed land ([`ControlInput::Land`]) flies, from either commander, a
///   touchdown counts as guidance tells it by its own check, as copter guidance does with thrust
///   pushes ([`set_touched_down`](Self::set_touched_down)). Without one, a
///   [`TouchdownDetector`](super::TouchdownDetector) watches for a descent that stops. Either way a
///   vehicle counts as down too once it has rested for the touchdown hold since the land started,
///   on guidance's reading as in **Disarms on the ground**: one already on the ground never
///   descends. While a wing may carry the vehicle, a descent that stops
///   isn't the ground ([`set_wing_may_carry`](Self::set_wing_may_carry)). Once down, the vehicle
///   disarms and the primary's arm is [synced](LinkedCommander::sync_arm) to it. It stays
///   disarmed until the primary's arm request has stayed dropped for
///   [`rearm_quiet_s`](FailsafeConfig::rearm_quiet_s) and comes back: a request before then is
///   refused and synced away, and starts the quiet over, so a companion repeating its arm
///   request never re-arms the landed vehicle, as ArduPilot's land mode refuses arming
///   (`ModeLand::allows_arming`). A disarm request counts as quiet. Only the
///   primary's requests count, whichever commander flies: a link that comes back after the
///   quiet still asking to arm makes a new request, and arms. A land that carries on across a
///   handover (a [`HoldCommander`] finishes the primary's land when the link drops) keeps its
///   detector and its rest; anything else (a hold, a disarm, another input) starts it over, so a
///   hold that follows a descent can't read as touchdown.
///
/// The primary runs every tick, flying or not, so it keeps draining its link and timing its
/// freshness. [`failsafe`](Commander::failsafe) reports which commander flew.
///
/// Its config is [`Configurable`] between ticks and exposed as `FS_` params
/// ([`Commander::params`]), so a [`FlightLoop`](crate::FlightLoop) serves them beside its
/// guidance's and stabilizer's.
///
/// # Examples
///
/// ```
/// use lapwing::commanders::{
///     FailsafeCommander, FailsafeConfig, HoldCommander, LinkedCommander,
/// };
/// use lapwing::{Command, Commander, FailsafeState, FlightRegime, VehicleState};
///
/// /// A link that was last heard `since_s` ago.
/// struct Link {
///     since_s: Option<f32>,
/// }
///
/// impl Commander for Link {
///     fn next_command(&mut self, _dt: f32, _state: &VehicleState) -> Command {
///         Command::default()
///     }
/// }
///
/// impl LinkedCommander for Link {
///     fn since_update_s(&self) -> Option<f32> {
///         self.since_s
///     }
///
///     fn sync_arm(&mut self, _armed: bool) {}
///
///     fn sync_regime(&mut self, _regime: FlightRegime) {}
/// }
///
/// let link = Link { since_s: None };
/// let mut commander =
///     FailsafeCommander::new(link, HoldCommander::default(), FailsafeConfig::default())?;
/// commander.next_command(0.004, &VehicleState::default());
/// assert_eq!(commander.failsafe(), Some(FailsafeState::Fallback)); // never heard
/// # Ok::<(), lapwing::controllers::InvalidConfig>(())
/// ```
#[derive(Debug)]
pub struct FailsafeCommander<P, F> {
    primary: P,
    fallback: F,
    config: FailsafeConfig,
    /// Which commander flew the last tick; `None` before the first.
    state: Option<FailsafeState>,
    /// How long the primary has been fresh without a break, while the fallback flies.
    fresh_for_s: f32,
    /// How long the fallback has flown the vehicle armed since it last took over.
    fallback_for_s: f32,
    /// What guidance read, for the coming tick ([`set_landed`](Self::set_landed),
    /// [`set_touched_down`](Self::set_touched_down),
    /// [`set_wing_may_carry`](Self::set_wing_may_carry)), taken by that tick.
    guidance: GuidanceReading,
    /// The vehicle's rest on the ground while the fallback flies.
    fallback_rest: GroundRest,
    /// The last command flown, to engage the fallback with.
    last: Command,
    /// The primary's sticks when it recovered over an armed vehicle, waiting to move before
    /// they take over.
    takeover_reference: Option<ControlInput>,
    /// Watches a land, whichever commander flies it.
    touchdown: LandTouchdown,
    /// Holds the vehicle disarmed after a touchdown, for the re-arm quiet.
    hold: ArmHold,
}

impl<P: LinkedCommander, F: Fallback> FailsafeCommander<P, F> {
    /// Flies `primary`, falling back to `fallback` per `config`.
    ///
    /// # Errors
    ///
    /// [`InvalidConfig`] if `config` fails [`FailsafeConfig::validate`].
    pub fn new(primary: P, fallback: F, config: FailsafeConfig) -> Result<Self, InvalidConfig> {
        config.validate()?;
        let touchdown = LandTouchdown::new(config.touchdown)?;
        Ok(Self {
            primary,
            fallback,
            config,
            state: None,
            fresh_for_s: 0.0,
            fallback_for_s: 0.0,
            guidance: GuidanceReading::default(),
            fallback_rest: GroundRest::default(),
            last: Command::default(),
            takeover_reference: None,
            touchdown,
            hold: ArmHold::default(),
        })
    }

    /// The primary commander.
    pub fn primary(&self) -> &P {
        &self.primary
    }

    /// The primary commander, to change between ticks (e.g. to
    /// [sync its arm request](LinkedCommander::sync_arm)).
    pub fn primary_mut(&mut self) -> &mut P {
        &mut self.primary
    }

    /// Takes a copter's ground reading from the last tick
    /// ([`Guidance::landed`](crate::Guidance::landed)), for the coming tick only: call it before
    /// each one, or a copter on the ground stays armed, both when its link is lost and when it is
    /// told to land there. A disarmed vehicle's reading may be handed over too; it changes
    /// nothing. An [`EstimatorFailsafe`](super::EstimatorFailsafe) around this one needs it too
    /// ([`EstimatorFailsafe::set_landed`](super::EstimatorFailsafe::set_landed)).
    ///
    /// **Copters only.** Hand a vehicle with a wing `None`, or don't call this; it stays armed on
    /// the ground after a lost link, or in a land that starts there (#1069). Guidance can read a
    /// copter in the air as landed until it sinks (#1067): it idles its motors and falls, too fast
    /// to count as at rest. A wing can hold the vehicle level in rising air, which looks like
    /// rest, and a wrong reading would disarm it there.
    ///
    /// # Examples
    ///
    /// ```
    /// use lapwing::commanders::{
    ///     FailsafeCommander, FailsafeConfig, HoldCommander, LinkedCommander,
    /// };
    /// use lapwing::{Command, Commander, ControlInput, FlightRegime, VehicleState};
    ///
    /// /// An armed link, last heard `since_s` ago.
    /// struct Link {
    ///     since_s: f32,
    /// }
    /// impl Commander for Link {
    ///     fn next_command(&mut self, _dt: f32, _state: &VehicleState) -> Command {
    ///         Command::new(true, ControlInput::Waypoint(Default::default()))
    ///     }
    /// }
    /// impl LinkedCommander for Link {
    ///     fn since_update_s(&self) -> Option<f32> { Some(self.since_s) }
    ///     fn sync_arm(&mut self, _armed: bool) {}
    ///     fn sync_regime(&mut self, _regime: FlightRegime) {}
    /// }
    ///
    /// let (link, hold) = (Link { since_s: 0.0 }, HoldCommander::default());
    /// let mut commander = FailsafeCommander::new(link, hold, FailsafeConfig::default())?;
    /// let mut armed_for = |commander: &mut FailsafeCommander<_, _>, ticks| {
    ///     let mut armed = false;
    ///     for _ in 0..ticks {
    ///         // In an application: `flight_loop.guidance().landed()`.
    ///         commander.set_landed(Some(true));
    ///         armed = commander.next_command(0.1, &VehicleState::default()).arm;
    ///     }
    ///     armed
    /// };
    /// assert!(armed_for(&mut commander, 20)); // the link flies
    ///
    /// commander.primary_mut().since_s = 2.0; // lost, on the ground
    /// assert!(armed_for(&mut commander, 30)); // 3 s
    /// assert!(!armed_for(&mut commander, 20)); // past 4 s
    /// # Ok::<(), lapwing::controllers::InvalidConfig>(())
    /// ```
    pub fn set_landed(&mut self, landed: Option<bool>) {
        self.guidance.landed = landed;
    }

    /// Takes whether guidance's own check says the land has come to stand on the ground, as of the
    /// last tick ([`Guidance::touched_down`](crate::Guidance::touched_down)), for the coming tick
    /// only: call it before each one. Given one, a land disarms on it, and a descent that stops is no longer the
    /// ground: a slow start of the descent, or rising air, stops one in the air. Without the call, or
    /// with `None`, the [`TouchdownDetector`](super::TouchdownDetector) decides. A land's first tick
    /// doesn't read it, since it may be left from a land before. An
    /// [`EstimatorFailsafe`](super::EstimatorFailsafe) around this one needs it too
    /// ([`EstimatorFailsafe::set_touched_down`](super::EstimatorFailsafe::set_touched_down)).
    ///
    /// # Examples
    ///
    /// ```
    /// use lapwing::commanders::{FailsafeCommander, FailsafeConfig, HoldCommander, LinkedCommander};
    /// use lapwing::{Command, Commander, ControlInput, FlightRegime, VehicleState};
    ///
    /// struct Link;
    /// impl Commander for Link {
    ///     fn next_command(&mut self, _dt: f32, _state: &VehicleState) -> Command {
    ///         Command::new(true, ControlInput::Land(Default::default()))
    ///     }
    /// }
    /// impl LinkedCommander for Link {
    ///     fn since_update_s(&self) -> Option<f32> {
    ///         Some(0.0)
    ///     }
    ///     fn sync_arm(&mut self, _armed: bool) {}
    ///     fn sync_regime(&mut self, _regime: FlightRegime) {}
    /// }
    ///
    /// let mut commander = FailsafeCommander::new(Link, HoldCommander::default(), FailsafeConfig::default())?;
    /// for _ in 0..15 {
    ///     commander.next_command(0.1, &VehicleState::default()); // the link takes over
    /// }
    /// let mut armed_on = |touched_down| {
    ///     // In an application: `flight_loop.guidance().touched_down()`.
    ///     commander.set_touched_down(touched_down);
    ///     commander.next_command(0.1, &VehicleState::default()).arm
    /// };
    /// assert!(armed_on(Some(false)));
    /// assert!(!armed_on(Some(true))); // on the ground: disarmed
    /// # Ok::<(), lapwing::controllers::InvalidConfig>(())
    /// ```
    pub fn set_touched_down(&mut self, touched_down: Option<bool>) {
        self.guidance.touched_down = touched_down;
    }

    /// Takes whether a wing may be holding the vehicle up, as of the last tick
    /// ([`Guidance::wing_may_carry`](crate::Guidance::wing_may_carry)), for the coming tick only:
    /// call it before each one for a vehicle with a wing. While it is `true`, a land's descent
    /// that stops isn't a touchdown: a wing can hold the vehicle level in rising air, or as it
    /// slows from cruise, and the land would disarm it there (#1068). The descent still counts, so
    /// a vehicle that landed meanwhile disarms the touchdown hold
    /// ([`TouchdownConfig::hold_s`]) after it turns `false`; until then it stays armed. Without the
    /// call, the vertical speed alone decides, as for a copter.
    /// An [`EstimatorFailsafe`](super::EstimatorFailsafe) around this one needs it too.
    ///
    /// # Examples
    ///
    /// ```
    /// use lapwing::commanders::{
    ///     FailsafeCommander, FailsafeConfig, HoldCommander, LinkedCommander,
    /// };
    /// use lapwing::{Command, Commander, ControlInput, FlightRegime, Vec3, VehicleState};
    ///
    /// /// An armed link that asks for a land.
    /// struct Link;
    /// impl Commander for Link {
    ///     fn next_command(&mut self, _dt: f32, _state: &VehicleState) -> Command {
    ///         Command::new(true, ControlInput::Land(Default::default()))
    ///     }
    /// }
    /// impl LinkedCommander for Link {
    ///     fn since_update_s(&self) -> Option<f32> { Some(0.0) }
    ///     fn sync_arm(&mut self, _armed: bool) {}
    ///     fn sync_regime(&mut self, _regime: FlightRegime) {}
    /// }
    ///
    /// let hold = HoldCommander::default();
    /// let mut commander = FailsafeCommander::new(Link, hold, FailsafeConfig::default())?;
    /// let mut armed_after = |climb_mps, wing_may_carry, ticks| {
    ///     let velocity_mps = Vec3::new(0.0, 0.0, climb_mps);
    ///     let state = VehicleState { velocity_mps, ..Default::default() };
    ///     let mut armed = false;
    ///     for _ in 0..ticks {
    ///         // In an application: `flight_loop.guidance().wing_may_carry()`.
    ///         commander.set_wing_may_carry(wing_may_carry);
    ///         armed = commander.next_command(0.1, &state).arm;
    ///     }
    ///     armed
    /// };
    /// armed_after(0.0, true, 15); // the link takes over from the hold
    /// assert!(armed_after(-1.0, true, 10)); // descending
    /// assert!(armed_after(0.0, true, 50)); // level for 5 s: the wing may hold it
    /// assert!(!armed_after(0.0, false, 12)); // level for 1.2 s without it: down
    /// # Ok::<(), lapwing::controllers::InvalidConfig>(())
    /// ```
    pub fn set_wing_may_carry(&mut self, wing_may_carry: bool) {
        self.guidance.wing_may_carry = wing_may_carry;
    }

    /// The fallback commander.
    pub fn fallback(&self) -> &F {
        &self.fallback
    }

    /// Switches to the fallback.
    fn fall_back(&mut self, state: &VehicleState) {
        self.state = Some(FailsafeState::Fallback);
        self.fresh_for_s = 0.0;
        self.fallback_for_s = 0.0;
        self.fallback_rest.reset();
        self.takeover_reference = None;
        self.fallback.engage(state, &self.last);
    }

    /// Whether the recovered primary, flying `input`, may take over now: at once, unless it
    /// flies sticks over an armed vehicle, which must first move.
    fn may_take_over(&mut self, input: &ControlInput) -> bool {
        if !self.last.arm || !input.is_sticks() {
            return true;
        }
        let reference = *self.takeover_reference.get_or_insert(*input);
        sticks_moved(&reference, input, self.config.takeover_stick_delta)
    }

    /// `primary`, with its arm request refused (and synced away) while the vehicle is held
    /// disarmed after a touchdown.
    fn refuse_held_arm(&mut self, dt: f32, primary: Command) -> Command {
        if !self.hold.update(dt, primary.arm) {
            return primary;
        }
        self.primary.sync_arm(false);
        Command {
            arm: false,
            ..primary
        }
    }

    /// `command`, disarmed (with the primary synced, and held disarmed for the re-arm quiet)
    /// once the armed land it flies is down, by what `guidance` read or a descent that
    /// stopped. Anything but an armed land starts that over.
    fn disarm_on_touchdown(
        &mut self,
        dt: f32,
        guidance: GuidanceReading,
        state: &VehicleState,
        command: Command,
    ) -> Command {
        if !command.arm || command.input.mode() != ControlMode::Land {
            self.touchdown.reset();
            return command;
        }
        if !self.touchdown.update(dt, guidance, state) {
            return command;
        }
        self.disarmed(command)
    }

    /// The fallback's `command`, disarmed (as a touchdown is) once the fallback has flown the
    /// armed vehicle for [`ground_disarm_after_s`](FailsafeConfig::ground_disarm_after_s) and
    /// it has rested on the ground, by guidance's reading `landed`, for the touchdown hold.
    fn disarm_on_the_ground(
        &mut self,
        dt: f32,
        landed: Option<bool>,
        state: &VehicleState,
        command: Command,
    ) -> Command {
        let long_enough = self.fallback_for_s >= self.config.ground_disarm_after_s;
        let touchdown = &self.config.touchdown;
        let rested = self.fallback_rest.update(dt, landed, state, touchdown);
        if !command.arm || !long_enough || !rested {
            return command;
        }
        self.disarmed(command)
    }

    /// `command`, disarmed, with the primary's arm synced to it and held off for the re-arm
    /// quiet.
    fn disarmed(&mut self, command: Command) -> Command {
        self.primary.sync_arm(false);
        self.hold.start(self.config.rearm_quiet_s);
        Command {
            arm: false,
            ..command
        }
    }

    /// Counts the time the fallback has flown an armed vehicle. A tick whose `dt` isn't positive
    /// and finite counts no time, as the re-arm quiet's doesn't.
    fn count_armed_fallback(&mut self, dt: f32) {
        if self.last.arm && dt.is_finite() && dt > 0.0 {
            self.fallback_for_s += dt;
        }
    }

    /// Tells the fallback to land once it has flown an armed vehicle for
    /// [`land_after_s`](FailsafeConfig::land_after_s) (never at 0).
    fn land_a_long_fallback(&mut self) {
        let lands = self.config.land_after_s > 0.0;
        if self.last.arm && lands && self.fallback_for_s >= self.config.land_after_s {
            self.fallback.land();
        }
    }

    /// How long the primary, flying `input`, may go without a message: no longer than
    /// [`timeout_s`](FailsafeConfig::timeout_s), and shorter for absolute body rates, which keep
    /// turning the vehicle until the fallback flies.
    fn timeout_s(&self, input: &ControlInput) -> f32 {
        match input {
            ControlInput::AbsoluteRate(_) => {
                self.config.rate_stream_timeout_s.min(self.config.timeout_s)
            }
            _ => self.config.timeout_s,
        }
    }

    /// Decides who flies this tick, given whether the primary is `fresh` and what it flies.
    /// Returns whether the primary took over this tick.
    fn update_state(
        &mut self,
        fresh: bool,
        dt: f32,
        input: &ControlInput,
        state: &VehicleState,
    ) -> bool {
        match self.state {
            Some(FailsafeState::Primary) if fresh => return false,
            None | Some(FailsafeState::Primary) => self.fall_back(state),
            _ => {}
        }
        // The fallback flies: is the primary back, and may it take over?
        self.fresh_for_s = if fresh { self.fresh_for_s + dt } else { 0.0 };
        let recovered =
            fresh && self.fresh_for_s >= self.config.recover_after_s && self.fallback.can_release();
        if !recovered {
            self.state = Some(FailsafeState::Fallback);
            self.takeover_reference = None;
            return false;
        }
        if !self.may_take_over(input) {
            self.state = Some(FailsafeState::AwaitingSticks);
            return false;
        }
        self.state = Some(FailsafeState::Primary);
        self.takeover_reference = None;
        true
    }
}

impl<P: LinkedCommander, F: Fallback> Commander for FailsafeCommander<P, F> {
    fn next_command(&mut self, dt: f32, current_state: &VehicleState) -> Command {
        let guidance = core::mem::take(&mut self.guidance);
        let primary = self.primary.next_command(dt, current_state);
        let primary = self.refuse_held_arm(dt, primary);
        let timeout_s = self.timeout_s(&primary.input);
        let fresh = self
            .primary
            .since_update_s()
            .is_some_and(|s| s <= timeout_s);

        let handed_over = self.update_state(fresh, dt, &primary.input, current_state);

        let command = if self.state == Some(FailsafeState::Primary) {
            if handed_over {
                // Drop an arm the primary latched while the fallback flew; keep its disarm.
                let armed = self.last.arm && primary.arm;
                self.primary.sync_arm(armed);
                // Keep flying the fallback's regime until the primary asks for another.
                self.primary.sync_regime(self.last.regime);
                Command::new(armed, primary.input).with_regime(self.last.regime)
            } else {
                primary
            }
        } else {
            self.count_armed_fallback(dt);
            self.land_a_long_fallback();
            let mut command = self.fallback.next_command(dt, current_state);
            // The fallback never arms, and a disarm from any source is honored.
            command.arm &= self.last.arm && (!fresh || primary.arm);
            self.disarm_on_the_ground(dt, guidance.landed, current_state, command)
        };
        let command = self.disarm_on_touchdown(dt, guidance, current_state, command);
        self.last = command;
        command
    }

    fn failsafe(&self) -> Option<FailsafeState> {
        self.state
    }

    fn params(&self) -> Option<&dyn Params> {
        Some(self)
    }

    fn params_mut(&mut self) -> Option<&mut dyn Params> {
        Some(self)
    }
}

impl<P, F> Configurable for FailsafeCommander<P, F> {
    type Config = FailsafeConfig;

    fn config(&self) -> &FailsafeConfig {
        &self.config
    }

    /// Replaces the config if valid. A changed [`touchdown`](FailsafeConfig::touchdown) restarts
    /// touchdown detection, so a land in progress must descend again, or on the ground rest for
    /// the whole hold again, before it reads as down.
    fn set_config(&mut self, config: FailsafeConfig) -> Result<(), InvalidConfig> {
        config.validate()?;
        if config.touchdown != self.config.touchdown {
            self.touchdown = LandTouchdown::new(config.touchdown)?;
        }
        self.config = config;
        Ok(())
    }
}

/// Whether the sticks in `now` moved more than `delta` on any axis from `reference`; a change of
/// kind (attitude, rate, altitude hold) counts. A NaN axis never counts as moved.
pub(super) fn sticks_moved(reference: &ControlInput, now: &ControlInput, delta: f32) -> bool {
    let moved = |a: f32, b: f32| (a - b).abs() > delta;
    match (reference, now) {
        (ControlInput::Attitude(a), ControlInput::Attitude(b)) => {
            moved(a.throttle, b.throttle)
                || moved(a.roll, b.roll)
                || moved(a.pitch, b.pitch)
                || moved(a.yaw, b.yaw)
        }
        (ControlInput::AltitudeHold(a), ControlInput::AltitudeHold(b)) => {
            moved(a.climb, b.climb)
                || moved(a.roll, b.roll)
                || moved(a.pitch, b.pitch)
                || moved(a.yaw, b.yaw)
        }
        (ControlInput::Rate(a), ControlInput::Rate(b)) => {
            moved(a.throttle, b.throttle)
                || moved(a.roll_rate, b.roll_rate)
                || moved(a.pitch_rate, b.pitch_rate)
                || moved(a.yaw_rate, b.yaw_rate)
        }
        _ => true,
    }
}

/// [`HoldCommander`]'s default speed back to the hold point, in m/s.
pub const DEFAULT_HOLD_SPEED_MPS: f32 = 2.0;

/// A [`Fallback`] that holds position: when engaged, it latches where the vehicle is
/// (horizontal position and altitude) and its arm state, then flies a waypoint there, at most
/// [`cruise_speed_mps`](Self::new) back to it after any drift. It never arms a disarmed
/// vehicle.
///
/// Engaged during an armed land ([`ControlInput::Land`]), it [finishes that
/// land](Self::is_landing) at the same position instead, as PX4 does when the link drops
/// mid-land; the [`FailsafeCommander`] disarms on touchdown. [Told to land](Fallback::land)
/// (the failsafe's [`land_after_s`](FailsafeConfig::land_after_s) has passed), it lands at its
/// hold point, keeping its arm state: a link lost for good in flight ends on the ground.
///
/// The altitude and the horizontal position latch apart, each where the vehicle was when engaged,
/// or at its first finite value after. Until then the waypoint has NaN there (the input policy):
/// without a horizontal position guidance holds the altitude, level, and the vehicle drifts with
/// the wind; without an altitude it flies hover thrust, which climbs or sinks by however far that
/// is off.
///
/// # Examples
///
/// ```
/// use lapwing::commanders::{Fallback, HoldCommander};
/// use lapwing::{Command, Commander, ControlInput, LandCommand, Vec2, VehicleState};
///
/// let state = VehicleState { position_m: [3.0, 4.0, 10.0].into(), ..Default::default() };
/// let hovering = Command::new(true, ControlInput::Waypoint(Default::default()));
/// let mut hold = HoldCommander::default();
/// hold.engage(&state, &hovering);
///
/// let command = hold.next_command(0.004, &VehicleState::default());
/// assert!(command.arm);
/// let ControlInput::Waypoint(waypoint) = command.input else { panic!("a waypoint") };
/// assert_eq!((waypoint.position_m.x, waypoint.altitude_m), (3.0, 10.0));
///
/// hold.land(); // the link stayed lost
/// let at_hold_point = LandCommand { position_m: Vec2::new(3.0, 4.0) };
/// assert_eq!(hold.next_command(0.004, &state).input, ControlInput::Land(at_hold_point));
///
/// let land = LandCommand { position_m: Vec2::new(1.0, 2.0) };
/// let landing = Command::new(true, ControlInput::Land(land));
/// hold.engage(&state, &landing);
/// assert!(hold.is_landing());
/// assert_eq!(hold.next_command(0.004, &state).input, landing.input);
/// ```
#[derive(Debug, Clone)]
pub struct HoldCommander {
    cruise_speed_mps: f32,
    /// The hold point (north, east); NaN until latched.
    position_m: Vec2,
    /// The altitude to hold; NaN until latched.
    altitude_m: f32,
    /// The land it finishes instead of holding.
    land: Option<LandCommand>,
    armed: bool,
}

impl Default for HoldCommander {
    /// Holds at [`DEFAULT_HOLD_SPEED_MPS`].
    fn default() -> Self {
        Self {
            cruise_speed_mps: DEFAULT_HOLD_SPEED_MPS,
            position_m: Vec2::repeat(f32::NAN),
            altitude_m: f32::NAN,
            land: None,
            armed: false,
        }
    }
}

impl HoldCommander {
    /// Holds, flying back to the hold point at most `cruise_speed_mps`.
    ///
    /// # Errors
    ///
    /// [`InvalidConfig`] unless `cruise_speed_mps` is positive and finite.
    pub fn new(cruise_speed_mps: f32) -> Result<Self, InvalidConfig> {
        check_positive("cruise_speed_mps", cruise_speed_mps)?;
        Ok(Self {
            cruise_speed_mps,
            ..Self::default()
        })
    }

    /// Whether it lands rather than holding: it was engaged during an armed land, or told to land
    /// since it was engaged.
    pub fn is_landing(&self) -> bool {
        self.land.is_some()
    }

    /// Latches whichever of `state`'s horizontal position and altitude isn't yet, if finite.
    fn latch(&mut self, state: &VehicleState) {
        let position_m = state.position_m.xy();
        if !all_finite(&self.position_m) && all_finite(&position_m) {
            self.position_m = position_m;
        }
        if !self.altitude_m.is_finite() {
            self.altitude_m = state.position_m.z;
        }
    }
}

impl Commander for HoldCommander {
    fn next_command(&mut self, _dt: f32, current_state: &VehicleState) -> Command {
        if let Some(land) = self.land {
            return Command::new(self.armed, ControlInput::Land(land));
        }
        self.latch(current_state);
        let waypoint = WaypointCommand {
            position_m: self.position_m,
            altitude_m: self.altitude_m,
            cruise_speed_mps: self.cruise_speed_mps,
            ..Default::default()
        };
        Command::new(self.armed, ControlInput::Waypoint(waypoint))
    }
}

impl Fallback for HoldCommander {
    fn engage(&mut self, state: &VehicleState, last: &Command) {
        self.armed = last.arm;
        self.land = match last.input {
            ControlInput::Land(land) if last.arm => Some(land),
            _ => None,
        };
        self.position_m = Vec2::repeat(f32::NAN);
        self.altitude_m = f32::NAN;
        self.latch(state);
    }

    /// Lands at the hold point (level, drifting with the wind, if it has no horizontal position),
    /// unless it already lands: a land it finishes, or one it started, keeps its position.
    fn land(&mut self) {
        if self.land.is_none() {
            self.land = Some(LandCommand {
                position_m: self.position_m,
            });
        }
    }
}
