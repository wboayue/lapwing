//! Arms and disarms the flight controller for an agent (`POST /arm`, `POST /disarm`), and
//! holds the arm: see [`ArmService`] and [`ArmSwitch`].

#[cfg(test)]
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::mpsc::{self, Receiver, Sender};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::time::{Duration, Instant};

use lapwing_bridge::{MissionBusy, MissionProgress, MissionRefused, Missions};
use lapwing_link::diagnostics::{DiagnosticsReply, DiagnosticsRequest};
use lapwing_link::lapwing::commanders::ArmBlockers;
use lapwing_link::lapwing::{Command, ControlInput};
use lapwing_link::{Control, Downlink, Uplink};
use lapwing_mavlink::mission::MissionItem;
use log::{info, warn};

use crate::fc::{ARM_TIMEOUT, CONTROL_INTERVAL, DEFAULT_FC_TIMEOUT};
use crate::service::{Service, ServiceActivity};

#[cfg(test)]
mod tests;

/// The arm service's name.
pub const ARM: &str = "arm";

/// How long an arm is held when the request names no hold: two minutes, the length of a board
/// bench's armed checks (#953).
pub const DEFAULT_HOLD: Duration = Duration::from_secs(120);

/// The shortest hold a request may ask for: 1 s, the smallest whole number of seconds `hold_s`
/// can name.
pub const MIN_HOLD: Duration = Duration::from_secs(1);

/// The longest hold a request may ask for: an hour, past any bench run it serves; an agent that
/// needs longer arms again before the hold ends, which restarts it. No hold is unlimited: an
/// agent that dies leaves the vehicle armed at most this long.
pub const MAX_HOLD: Duration = Duration::from_secs(3600);

/// How long the service waits for the flight controller's health report: the bridge's
/// `diagnostics_timeout`, so `POST /arm` and `GET /diagnostics/health` give up on a silent
/// flight controller alike.
const DEFAULT_HEALTH_TIMEOUT: Duration = Duration::from_secs(2);

/// The [`ArmService`]'s timings.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ArmConfig {
    /// How often it sends its control and a link heartbeat while it arms, holds, or disarms
    /// ([`CONTROL_INTERVAL`], 100 ms): shorter than the link's staleness timeout.
    pub interval: Duration,
    /// How long it asks the flight controller to arm, or disarm, before it gives up
    /// ([`ARM_TIMEOUT`], 5 s): longer than the flight controller's 1 s link handover plus an arm.
    pub arm_timeout: Duration,
    /// How long it waits for a health report (2 s, the bridge's `diagnostics_timeout`).
    pub health_timeout: Duration,
}

impl Default for ArmConfig {
    fn default() -> Self {
        Self {
            interval: CONTROL_INTERVAL,
            arm_timeout: ARM_TIMEOUT,
            health_timeout: DEFAULT_HEALTH_TIMEOUT,
        }
    }
}

/// What became of an [`ArmSwitch`] request.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ArmOutcome {
    /// The flight controller armed; the service holds the arm for `hold`.
    Armed {
        /// How long the hold lasts, unless it ends sooner.
        hold: Duration,
    },
    /// The flight controller disarmed.
    Disarmed,
    /// The vehicle was armed already. `hold` is the hold restarted when the arm was this
    /// service's; `None` when another source armed it, which keeps it.
    AlreadyArmed {
        /// The restarted hold, if the service holds the arm.
        hold: Option<Duration>,
    },
    /// The vehicle was disarmed already.
    AlreadyDisarmed,
    /// The flight controller refused the arm: what blocks it, from its health report. Empty
    /// when it didn't arm in time and names no blocker: the re-arm quiet after a touchdown
    /// (`FS_REARM_QUIET`), or after a crash, a tipped liftoff, or an arm refused for its lean
    /// (`FS_CRASH_QUIET`), or its link not handed over yet.
    Refused(ArmBlockers),
    /// A disarm refused, not forced: guidance reads the vehicle in the air (`landed` false), which
    /// only altitude-hold, waypoint, and land flight report.
    Flying,
    /// Not tried: a mission commands the vehicle, another request is pending, or a ground
    /// station or mission took control mid-request. Says which.
    Busy(&'static str),
    /// No flight controller heartbeat within [`DEFAULT_FC_TIMEOUT`].
    NoFlightController,
    /// The flight controller didn't answer in time: no health report, or a disarm its
    /// heartbeat didn't show. Says which.
    NoAnswer(&'static str),
}

/// What an agent asks the [`ArmService`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Request {
    Arm {
        hold: Duration,
    },
    /// `force`: even while guidance reads the vehicle in the air.
    Disarm {
        force: bool,
    },
}

/// What the switch and the service share.
#[derive(Debug, Default)]
struct Inbox {
    /// The request not yet taken by the service, and where its outcome goes.
    request: Option<(Request, Reply)>,
    /// A ground station took control: the service drops its claim at once.
    released: bool,
    /// Requests the service has been handed, for a test to wait on.
    #[cfg(test)]
    submitted: usize,
    /// Outcomes sent, for a test to stop stepping on.
    #[cfg(test)]
    answers: Arc<AtomicUsize>,
}

/// Where a request's outcome goes.
#[derive(Debug)]
struct Reply {
    outcome: Sender<ArmOutcome>,
    #[cfg(test)]
    answers: Arc<AtomicUsize>,
}

/// The [`ArmService`]'s handle, for the HTTP server's thread and the ground station's
/// takeover. Each request returns at once with a receiver its [`ArmOutcome`] arrives on, once
/// the service has stepped through it (within about 9 s: a health report, an arm, and a second
/// report). A request while one is pending is answered [`ArmOutcome::Busy`] at once.
#[derive(Debug, Clone, Default)]
pub struct ArmSwitch(Arc<Mutex<Inbox>>);

impl ArmSwitch {
    fn lock(&self) -> MutexGuard<'_, Inbox> {
        // The inbox holds plain data, whole after any write.
        self.0.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// Asks the service to arm the vehicle and hold the arm for `hold`, clamped to
    /// [`MIN_HOLD`]..=[`MAX_HOLD`].
    pub fn arm(&self, hold: Duration) -> Receiver<ArmOutcome> {
        let hold = hold.clamp(MIN_HOLD, MAX_HOLD);
        self.submit(Request::Arm { hold })
    }

    /// Asks the service to disarm the vehicle, unless guidance reads it in the air.
    pub fn disarm(&self) -> Receiver<ArmOutcome> {
        self.submit(Request::Disarm { force: false })
    }

    /// Asks the service to disarm the vehicle even while guidance reads it in the air, where it
    /// falls: for one seen standing on the ground that guidance can't tell is there, as a
    /// quadplane landed in a wind its wing may carry it in.
    pub fn force_disarm(&self) -> Receiver<ArmOutcome> {
        self.submit(Request::Disarm { force: true })
    }

    /// Ends the service's claim on control at once, for a ground station taking over: the
    /// ground station's own command goes out in the same pass, and the service sends no more
    /// control until a new request.
    pub fn release(&self) {
        self.lock().released = true;
    }

    fn submit(&self, request: Request) -> Receiver<ArmOutcome> {
        let (sender, outcome) = mpsc::channel();
        let mut inbox = self.lock();
        let reply = Reply {
            outcome: sender,
            #[cfg(test)]
            answers: Arc::clone(&inbox.answers),
        };
        if inbox.request.is_some() {
            answer(&reply, ArmOutcome::Busy(PENDING));
        } else {
            inbox.request = Some((request, reply));
            #[cfg(test)]
            {
                inbox.submitted += 1;
            }
        }
        outcome
    }

    /// Whether a request waits for the service to take it.
    #[cfg(test)]
    pub(crate) fn pending(&self) -> bool {
        self.lock().request.is_some()
    }

    /// How many requests the service has been handed.
    #[cfg(test)]
    pub(crate) fn submitted(&self) -> usize {
        self.lock().submitted
    }

    /// How many outcomes have been sent, busy ones at submission among them.
    #[cfg(test)]
    pub(crate) fn answered(&self) -> usize {
        self.lock().answers.load(Ordering::SeqCst)
    }
}

/// Why a request is busy while another is pending.
const PENDING: &str = "another arm or disarm is pending";

/// Why a request ended when a ground station or a mission took control.
const TAKEN_OVER: &str = "a ground station or a mission took control";

/// Arms and disarms the vehicle for an agent, and holds the arm: the service named `"arm"`,
/// added after the mission so a mission's claim outranks it. Driven through its
/// [`ArmSwitch`].
///
/// - **Arm:** with no flight controller heard within [`DEFAULT_FC_TIMEOUT`], answered
///   [`NoFlightController`](ArmOutcome::NoFlightController); a vehicle armed already,
///   [`AlreadyArmed`](ArmOutcome::AlreadyArmed), left to whoever armed it. Otherwise it asks
///   the flight controller's health first: arm blockers standing refuse the arm at once, with
///   nothing sent. With none, it [claims control](Service::claims_control) and sends a link
///   heartbeat, an arm, and a neutral command (level, zero throttle, as a ground station's
///   centered virtual joystick) every 100 ms until the heartbeat shows the vehicle armed. The
///   heartbeats come first because the flight controller hands its commander from its link
///   failsafe to the link only after 1 s of them, dropping an arm sent before. Not armed
///   within 5 s, it sends one disarm, so a late arm can't land, and asks the health again for
///   why: [`Refused`](ArmOutcome::Refused).
/// - **Hold:** armed, it keeps sending the heartbeat and the neutral command every 100 ms, so
///   the flight controller's link stays fresh and the vehicle armed at idle, for the hold the
///   request named. Then it disarms the vehicle: a deadman for an agent that stopped. The hold
///   ends sooner, with nothing more sent, when the flight controller disarms or goes quiet, a
///   ground station takes control ([`ArmSwitch::release`]), or another service does
///   ([`Service::control_lost`]: a mission started). An arm request while it holds restarts
///   the hold. Stopping the pilot ends it too: the flight controller's link failsafe holds the
///   vehicle, still armed, and lands it if the pilot stays stopped (`FS_LAND_AFTER`); a copter
///   on the ground it disarms (`FS_GND_DISARM`, 5 s after the pilot's last message, even if the
///   pilot is back by then, unless a waypoint or moved sticks take the vehicle back), a winged
///   vehicle there stays armed.
/// - **Disarm:** refused ([`Flying`](ArmOutcome::Flying)) while the heartbeat reads the
///   vehicle in the air (`landed` false), as ArduCopter's `AP_Arming_Copter::disarm` and PX4's
///   `Commander::disarm` refuse a ground station's disarm in flight unless forced, and forced
///   ([`ArmSwitch::force_disarm`]) it goes through. Only
///   altitude-hold, waypoint, and land flight read the ground: in attitude and rate flight
///   `landed` is unknown and a disarm goes through, as the bridge passes QGC's. Otherwise it
///   claims control and sends a heartbeat and a disarm every 100 ms until the heartbeat shows
///   the vehicle disarmed, for up to 5 s.
///
/// # Examples
///
/// ```
/// use std::time::{Duration, Instant};
///
/// use lapwing_pilot::arm::{ArmConfig, ArmOutcome, ArmService};
/// use lapwing_pilot::Service;
///
/// let (mut service, switch) = ArmService::new(ArmConfig::default());
/// let outcome = switch.arm(Duration::from_secs(60));
/// service.step(Instant::now(), &mut Vec::new());
/// assert_eq!(outcome.try_recv(), Ok(ArmOutcome::NoFlightController));
/// assert!(!service.claims_control());
/// ```
#[derive(Debug)]
pub struct ArmService {
    switch: ArmSwitch,
    config: ArmConfig,
    state: State,
    /// The flight controller's latest heartbeat.
    fc: Option<FcSeen>,
    /// The arm blockers of the latest health report since the service last asked for one.
    health: Option<ArmBlockers>,
    /// When it last sent its control.
    last_sent: Option<Instant>,
    /// Whether its last step sent control or holds it: what it claims until the next.
    claiming: bool,
}

/// The flight controller as its latest heartbeat showed it.
#[derive(Debug, Clone, Copy)]
struct FcSeen {
    armed: bool,
    landed: Option<bool>,
    heard: Instant,
}

/// Where the service is.
#[derive(Debug, Default)]
enum State {
    #[default]
    Idle,
    /// Asked the health before an arm, at `since`.
    Checking {
        since: Instant,
        hold: Duration,
        reply: Reply,
    },
    /// Asking the flight controller to arm since `since`.
    Arming {
        since: Instant,
        hold: Duration,
        reply: Reply,
    },
    /// Gave up an arm and asked the health again, at `since`, for why.
    Explaining { since: Instant, reply: Reply },
    /// Holding the arm until `until`.
    Holding { until: Instant },
    /// Asking the flight controller to disarm since `since`: for a request, or for the hold's
    /// end (no reply).
    Disarming {
        since: Instant,
        reply: Option<Reply>,
    },
}

impl State {
    /// Whether the service sends control in this state.
    fn commands(&self) -> bool {
        matches!(
            self,
            State::Arming { .. } | State::Holding { .. } | State::Disarming { .. }
        )
    }
}

impl ArmService {
    /// An idle service with `config`'s timings, and its switch.
    pub fn new(config: ArmConfig) -> (Self, ArmSwitch) {
        let switch = ArmSwitch::default();
        let service = Self {
            switch: switch.clone(),
            config,
            state: State::Idle,
            fc: None,
            health: None,
            last_sent: None,
            claiming: false,
        };
        (service, switch)
    }

    /// The flight controller's latest heartbeat, if it came within [`DEFAULT_FC_TIMEOUT`] of
    /// `now`.
    fn fc(&self, now: Instant) -> Option<FcSeen> {
        self.fc
            .filter(|fc| now.saturating_duration_since(fc.heard) < DEFAULT_FC_TIMEOUT)
    }

    /// Ends whatever control the service holds, answering a pending request `why`.
    fn end_control(&mut self, why: &'static str) {
        if !self.state.commands() {
            return;
        }
        match std::mem::take(&mut self.state) {
            State::Arming { reply, .. }
            | State::Disarming {
                reply: Some(reply), ..
            } => answer(&reply, ArmOutcome::Busy(why)),
            _ => {}
        }
        info!("arm: control ended: {why}");
        self.claiming = false;
    }

    /// A ground station took control ([`ArmSwitch::release`]): ends the control the service
    /// holds and an arm still at its health check, which would otherwise claim control from the
    /// ground station on a clear report. Unlike [`Service::control_lost`], which also comes when
    /// the service's own claim drops (a hold that ended, then an arm request in the same pass),
    /// a release is always the ground station's deliberate act.
    fn taken_over(&mut self) {
        match std::mem::take(&mut self.state) {
            State::Checking { reply, .. } => {
                info!("arm: arm dropped at its health check: {TAKEN_OVER}");
                answer(&reply, ArmOutcome::Busy(TAKEN_OVER));
            }
            state => {
                self.state = state;
                self.end_control(TAKEN_OVER);
            }
        }
    }

    /// The state after `state` at `now`, queuing what giving up an arm sends; whether it sent
    /// control.
    fn advance(&mut self, state: State, now: Instant, to_fc: &mut Vec<Uplink>) -> (State, bool) {
        let fc = self.fc(now);
        let elapsed = |since: Instant| now.saturating_duration_since(since);
        let next = match state {
            State::Idle => State::Idle,
            State::Checking { since, hold, reply } => {
                if let Some(blockers) = self.health.take() {
                    if fc.is_some_and(|fc| fc.armed) {
                        // Another source armed it meanwhile, and keeps it.
                        answer(&reply, ArmOutcome::AlreadyArmed { hold: None });
                        State::Idle
                    } else if blockers.is_empty() {
                        self.last_sent = None;
                        State::Arming {
                            since: now,
                            hold,
                            reply,
                        }
                    } else {
                        answer(&reply, ArmOutcome::Refused(blockers));
                        State::Idle
                    }
                } else if elapsed(since) > self.config.health_timeout {
                    answer(&reply, ArmOutcome::NoAnswer(NO_HEALTH));
                    State::Idle
                } else {
                    State::Checking { since, hold, reply }
                }
            }
            State::Arming { since, hold, reply } => match fc {
                None => {
                    answer(&reply, ArmOutcome::NoFlightController);
                    State::Idle
                }
                Some(fc) if fc.armed => {
                    info!("arm: armed, holding for {hold:?}");
                    answer(&reply, ArmOutcome::Armed { hold });
                    State::Holding { until: now + hold }
                }
                Some(_) if elapsed(since) > self.config.arm_timeout => {
                    info!(
                        "arm: not armed within {:?}: disarming in case it lands late",
                        self.config.arm_timeout
                    );
                    to_fc.push(Uplink::Control(Control::Heartbeat));
                    to_fc.push(Uplink::Control(Control::Arm(false)));
                    to_fc.push(Uplink::Diagnostics(DiagnosticsRequest::Health));
                    self.health = None;
                    return (State::Explaining { since: now, reply }, true);
                }
                Some(_) => State::Arming { since, hold, reply },
            },
            State::Explaining { since, reply } => {
                if let Some(blockers) = self.health.take() {
                    answer(&reply, ArmOutcome::Refused(blockers));
                    State::Idle
                } else if elapsed(since) > self.config.health_timeout {
                    answer(&reply, ArmOutcome::Refused(ArmBlockers::default()));
                    State::Idle
                } else {
                    State::Explaining { since, reply }
                }
            }
            State::Holding { until } => match fc {
                None => {
                    info!("arm: hold ended: the flight controller went quiet");
                    State::Idle
                }
                Some(fc) if !fc.armed => {
                    info!("arm: hold ended: the flight controller disarmed");
                    State::Idle
                }
                Some(_) if now >= until => {
                    info!("arm: hold ran out: disarming");
                    self.last_sent = None;
                    State::Disarming {
                        since: now,
                        reply: None,
                    }
                }
                Some(_) => State::Holding { until },
            },
            State::Disarming { since, reply } => {
                let outcome = match fc {
                    None => Some(ArmOutcome::NoFlightController),
                    Some(fc) if !fc.armed => Some(ArmOutcome::Disarmed),
                    Some(_) if elapsed(since) > self.config.arm_timeout => {
                        Some(ArmOutcome::NoAnswer(NO_DISARM))
                    }
                    Some(_) => None,
                };
                match outcome {
                    Some(outcome) => {
                        info!("arm: disarm ended: {outcome:?}");
                        if let Some(reply) = reply {
                            answer(&reply, outcome);
                        }
                        State::Idle
                    }
                    None => State::Disarming { since, reply },
                }
            }
        };
        (next, false)
    }

    /// Takes `request`, at `now`, in `state`: the state after it.
    fn take(
        &mut self,
        state: State,
        request: Request,
        reply: Reply,
        now: Instant,
        to_fc: &mut Vec<Uplink>,
    ) -> State {
        let Some(fc) = self.fc(now) else {
            answer(&reply, ArmOutcome::NoFlightController);
            return state;
        };
        match (state, request) {
            (State::Holding { .. }, Request::Arm { hold }) => {
                info!("arm: hold restarted for {hold:?}");
                answer(&reply, ArmOutcome::AlreadyArmed { hold: Some(hold) });
                State::Holding { until: now + hold }
            }
            (state @ (State::Idle | State::Holding { .. }), Request::Disarm { force }) => {
                if !fc.armed {
                    answer(&reply, ArmOutcome::AlreadyDisarmed);
                    state
                } else if fc.landed == Some(false) && !force {
                    answer(&reply, ArmOutcome::Flying);
                    state
                } else {
                    if force {
                        warn!("arm: forced disarm, guidance reads landed {:?}", fc.landed);
                    }
                    self.last_sent = None;
                    State::Disarming {
                        since: now,
                        reply: Some(reply),
                    }
                }
            }
            (State::Idle, Request::Arm { .. }) if fc.armed => {
                answer(&reply, ArmOutcome::AlreadyArmed { hold: None });
                State::Idle
            }
            (State::Idle, Request::Arm { hold }) => {
                to_fc.push(Uplink::Diagnostics(DiagnosticsRequest::Health));
                self.health = None;
                State::Checking {
                    since: now,
                    hold,
                    reply,
                }
            }
            // The hold's own disarm, joined by a request for one.
            (State::Disarming { since, reply: None }, Request::Disarm { .. }) => State::Disarming {
                since,
                reply: Some(reply),
            },
            (state, _) => {
                answer(&reply, ArmOutcome::Busy(PENDING));
                state
            }
        }
    }

    /// Queues the state's control at `now` if it is due: a link heartbeat, then an arm or a
    /// disarm while it asks for one, then the neutral command while the vehicle is to be armed.
    /// Whether the state sends control at all.
    fn send(&mut self, now: Instant, to_fc: &mut Vec<Uplink>) -> bool {
        let (arm, neutral) = match self.state {
            State::Arming { .. } => (Some(true), true),
            State::Holding { .. } => (None, true),
            State::Disarming { .. } => (Some(false), false),
            _ => return false,
        };
        let due = self
            .last_sent
            .is_none_or(|last| now.saturating_duration_since(last) >= self.config.interval);
        if !due {
            return true;
        }
        self.last_sent = Some(now);
        to_fc.push(Uplink::Control(Control::Heartbeat));
        if let Some(arm) = arm {
            to_fc.push(Uplink::Control(Control::Arm(arm)));
        }
        if neutral {
            // Level at zero throttle: idle on the ground. Its `arm` is ignored by the link.
            to_fc.push(Uplink::Control(Control::Command(Command::armed(
                ControlInput::default(),
            ))));
        }
        true
    }
}

/// Why an arm or disarm got no answer: no health report.
const NO_HEALTH: &str = "the flight controller sent no health report";

/// Why a disarm got no answer: the heartbeat still shows the vehicle armed.
const NO_DISARM: &str = "the flight controller's heartbeat didn't show the vehicle disarmed";

/// Sends `outcome` to whoever asked; one who stopped waiting (the HTTP route timed out) misses
/// it.
fn answer(reply: &Reply, outcome: ArmOutcome) {
    #[cfg(test)]
    reply.answers.fetch_add(1, Ordering::SeqCst);
    let _ = reply.outcome.send(outcome);
}

impl Service for ArmService {
    fn name(&self) -> &'static str {
        ARM
    }

    fn on_downlink(&mut self, msg: &Downlink, now: Instant) {
        match msg {
            Downlink::Heartbeat { armed, landed, .. } => {
                self.fc = Some(FcSeen {
                    armed: *armed,
                    landed: *landed,
                    heard: now,
                });
            }
            // Kept until a check reads it; each health request clears it first, so only a
            // report that came after the request answers it.
            Downlink::Diagnostics(DiagnosticsReply::Health(report)) => {
                self.health = Some(report.arm_blockers);
            }
            _ => {}
        }
    }

    fn step(&mut self, now: Instant, to_fc: &mut Vec<Uplink>) -> ServiceActivity {
        let (released, request) = {
            let mut inbox = self.switch.lock();
            (std::mem::take(&mut inbox.released), inbox.request.take())
        };
        if released {
            self.taken_over();
        }
        let state = std::mem::take(&mut self.state);
        let (state, gave_up) = self.advance(state, now, to_fc);
        self.state = match request {
            Some((request, reply)) => self.take(state, request, reply, now, to_fc),
            None => state,
        };
        let commands = self.send(now, to_fc);
        self.claiming = gave_up || commands;
        ServiceActivity::default()
    }

    /// Alive while it arms, holds, or disarms the vehicle.
    fn alive(&self, _now: Instant) -> bool {
        self.state.commands()
    }

    /// While it arms, holds, or disarms, and in the pass that gives up an arm (its disarm goes
    /// out); never once a ground station [took control](ArmSwitch::release).
    fn claims_control(&self) -> bool {
        self.claiming && !self.switch.lock().released
    }

    /// Ends the arm, the hold, or the disarm: a mission or a ground station flies now.
    fn control_lost(&mut self) {
        self.end_control(TAKEN_OVER);
    }
}

/// A ground station's [`Missions`] that also ends the arm service's hold when the ground
/// station takes control ([`ArmSwitch::release`]): the ground station never claims control, so
/// the hold yields to its deliberate act (a stick moved on purpose, an arm, a disarm, a land)
/// as a mission does, and its command goes out in the same pass.
#[derive(Debug)]
pub(crate) struct YieldingMissions<M> {
    pub(crate) missions: M,
    pub(crate) arm: ArmSwitch,
}

impl<M: Missions> Missions for YieldingMissions<M> {
    fn replace(&mut self, items: Vec<MissionItem>) -> Result<(), MissionBusy> {
        self.missions.replace(items)
    }

    fn items(&self) -> Vec<MissionItem> {
        self.missions.items()
    }

    fn start(&mut self, first: u16) -> Result<(), MissionRefused> {
        self.missions.start(first)
    }

    fn pause(&mut self, pause: bool) -> Result<(), MissionRefused> {
        self.missions.pause(pause)
    }

    fn take_over(&mut self) -> bool {
        self.arm.release();
        self.missions.take_over()
    }

    fn progress(&self) -> Option<MissionProgress> {
        self.missions.progress()
    }
}
