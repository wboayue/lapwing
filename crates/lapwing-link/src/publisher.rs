//! Writing the link: telemetry and param replies, at configured rates.

use core::sync::atomic::{AtomicU32, Ordering};
use core::time::Duration;

use heapless::spsc::Consumer;
use lapwing::home::HomeTracker;
use lapwing::timing::Every;
use lapwing::{
    ControlMode, FailsafeState, ModeRefusal, Saturation, TelemetryPublisher, TelemetryRecord,
};

use crate::autotune::AutotuneReport;
use crate::diagnostics::DiagnosticsReply;
use crate::hil::HilActuators;
use crate::{Downlink, LinkTx, MAX_FRAME_LEN, Output, ParamValue, Record, SendMessage, StatusText};

#[cfg(test)]
mod tests;

/// How often [`LinkPublisher`] sends each stream.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LinkPublisherConfig {
    /// [`Downlink::Heartbeat`] period: how quickly the companion notices a lost flight
    /// controller.
    pub heartbeat_interval: Duration,
    /// [`Downlink::State`] period, each followed by a [`Downlink::Output`].
    pub state_interval: Duration,
    /// [`Downlink::Record`] period, or `None` for no records. A record is the largest message
    /// (about 225 bytes); keep it slow.
    pub record_interval: Option<Duration>,
    /// Most [`Downlink::Param`] replies sent per tick, so a listing doesn't crowd out
    /// telemetry.
    pub max_params_per_tick: usize,
}

impl Default for LinkPublisherConfig {
    /// Heartbeat 5 Hz, state 50 Hz, no records, 2 params per tick.
    fn default() -> Self {
        Self {
            heartbeat_interval: Duration::from_millis(200),
            state_interval: Duration::from_millis(20),
            record_interval: None,
            max_params_per_tick: 2,
        }
    }
}

/// A [`TelemetryPublisher`] that sends [`Downlink`]s over a [`LinkTx`]: heartbeat, state (each
/// followed by an output), and optional records at their [`LinkPublisherConfig`] rates, plus the
/// [`ParamServer`](crate::params::ParamServer)'s replies.
///
/// [`Downlink::Output`] carries the latest tick's thrust and the union of every tick's
/// [`Saturation`] since the previous output, so a one-tick saturation between sends isn't lost.
///
/// Streams are paced on each record's measured [`elapsed`](TelemetryRecord::elapsed), not its
/// nominal `dt`, so they keep their rates when the loop overruns. A stream is checked for being
/// due before it's encoded, so a tick with nothing due costs almost nothing. One frame buffer,
/// kept in the struct, serves every send. Send failures are counted
/// ([`send_errors`](Self::send_errors)), never returned: telemetry is fire-and-forget.
///
/// [`Downlink::Heartbeat`] reports the loop's [`armed`](TelemetryRecord::armed) state, the
/// command's [`mode`](lapwing::ControlInput::mode), the record's
/// [`landed`](TelemetryRecord::landed), and home: a [`HomeTracker`] fed every record keeps it
/// on the flight controller, so it outlives a companion restart;
/// `link_ok` is `false` while a failsafe flies its fallback (the record's
/// [`failsafe`](lapwing::TelemetryRecord::failsafe)), and `true` otherwise. Each change
/// of failsafe state is announced once as [`Downlink::Status`] text for the pilot ("Link quiet:
/// holding position", "Link back: move the sticks to take control", "Flying from the link"),
/// and each new [`ModeRefusal`] in the record's [`flight_mode`](TelemetryRecord::flight_mode)
/// the same way ("Transition refused: too low"), except `Unsupported`, the airframe's own.
///
/// # Examples
///
/// ```
/// use lapwing_link::loopback::Loopback;
/// use lapwing_link::publisher::{LinkPublisher, LinkPublisherConfig};
///
/// let loopback = Loopback::<16>::new();
/// let (fc, _companion) = loopback.split();
/// let (_, tx) = fc.into_halves();
/// let telemetry = LinkPublisher::new(tx, LinkPublisherConfig::default());
/// // Hand `telemetry` to a `FlightLoop`; add `.with_param_replies(consumer)` to serve params.
/// ```
pub struct LinkPublisher<'a, T> {
    tx: T,
    buf: [u8; MAX_FRAME_LEN],
    heartbeat: Every,
    state: Every,
    record: Option<Every>,
    replies: Option<Consumer<'a, ParamValue>>,
    autotune: Option<Consumer<'a, AutotuneReport>>,
    diagnostics: Option<Consumer<'a, DiagnosticsReply>>,
    /// Under hardware in the loop, the `seq` each tick's [`Downlink::Actuators`] echoes.
    flown_seq: Option<&'a AtomicU32>,
    max_params_per_tick: usize,
    frames_sent: u32,
    send_errors: u32,
    /// The failsafe state last announced, to send [`Downlink::Status`] when it changes.
    failsafe: Option<FailsafeState>,
    /// The mode refusal last seen, to send [`Downlink::Status`] when a new one appears.
    refusal: Option<ModeRefusal>,
    /// Limits hit since the last [`Downlink::Output`].
    saturation: Saturation,
    /// Home from the latest arming, fed every record.
    home: HomeTracker,
}

impl<'a, T: LinkTx> LinkPublisher<'a, T> {
    /// A publisher sending on `tx` at `config`'s rates. Param replies need
    /// [`with_param_replies`](Self::with_param_replies).
    pub fn new(tx: T, config: LinkPublisherConfig) -> Self {
        Self {
            tx,
            buf: [0; MAX_FRAME_LEN],
            heartbeat: Every::new(config.heartbeat_interval),
            state: Every::new(config.state_interval),
            record: config.record_interval.map(Every::new),
            replies: None,
            autotune: None,
            diagnostics: None,
            flown_seq: None,
            max_params_per_tick: config.max_params_per_tick,
            frames_sent: 0,
            send_errors: 0,
            failsafe: None,
            refusal: None,
            saturation: Saturation::default(),
            home: HomeTracker::default(),
        }
    }

    /// Sends the [`ParamServer`](crate::params::ParamServer)'s replies from `replies`.
    pub fn with_param_replies(mut self, replies: Consumer<'a, ParamValue>) -> Self {
        self.replies = Some(replies);
        self
    }

    /// Sends the autotune reports queued on `reports` (see [`crate::autotune`]), all of them
    /// on each tick: a run reports at most one step per update.
    pub fn with_autotune_reports(mut self, reports: Consumer<'a, AutotuneReport>) -> Self {
        self.autotune = Some(reports);
        self
    }

    /// Sends the diagnostics replies queued on `replies` (see [`crate::diagnostics`]), all of
    /// them on each tick: one answers each request.
    pub fn with_diagnostics_replies(mut self, replies: Consumer<'a, DiagnosticsReply>) -> Self {
        self.diagnostics = Some(replies);
        self
    }

    /// Sends a [`Downlink::Actuators`] first thing each tick, echoing the `seq` in `flown_seq`
    /// (see [`crate::hil`]); wired by [`HilLink::wire`](crate::hil::HilLink::wire).
    pub(crate) fn with_actuators(mut self, flown_seq: &'a AtomicU32) -> Self {
        self.flown_seq = Some(flown_seq);
        self
    }

    /// Frames sent since construction, saturating.
    pub fn frames_sent(&self) -> u32 {
        self.frames_sent
    }

    /// Sends that failed (transport or encode) since construction, saturating.
    pub fn send_errors(&self) -> u32 {
        self.send_errors
    }

    fn send(&mut self, msg: &Downlink) {
        match self.tx.send_message(msg, &mut self.buf) {
            Ok(()) => self.frames_sent = self.frames_sent.saturating_add(1),
            Err(_) => self.send_errors = self.send_errors.saturating_add(1),
        }
    }
}

impl<T: LinkTx> TelemetryPublisher for LinkPublisher<'_, T> {
    fn publish(&mut self, record: &TelemetryRecord) {
        // First: under HIL the host's simulator waits on it.
        if let Some(seq) = self.flown_seq {
            self.send(&Downlink::Actuators(HilActuators {
                seq: seq.load(Ordering::Relaxed),
                actuators: *record.actuators,
            }));
        }
        self.saturation = self.saturation.merge(record.saturation);
        self.home.update(record.armed, record.state.position_m);
        if record.failsafe != self.failsafe {
            self.failsafe = record.failsafe;
            if let Some(text) = record
                .failsafe
                .and_then(|state| failsafe_status(state, record.command.input.mode()))
            {
                self.send(&Downlink::Status(text));
            }
        }
        let refusal = record.flight_mode.refusal;
        if refusal != self.refusal {
            self.refusal = refusal;
            if let Some(text) = refusal.and_then(refusal_status) {
                self.send(&Downlink::Status(text));
            }
        }
        if self.heartbeat.ready(record.elapsed) {
            self.send(&Downlink::Heartbeat {
                armed: record.armed,
                mode: record.command.input.mode(),
                flight_mode: record.flight_mode,
                link_ok: record.failsafe != Some(FailsafeState::Fallback),
                landed: record.landed,
                home: self.home.home(),
            });
        }
        if self.state.ready(record.elapsed) {
            self.send(&Downlink::State(record.state.clone()));
            let saturation = core::mem::take(&mut self.saturation);
            self.send(&Downlink::Output(Output {
                thrust: record.control.thrust,
                saturation,
            }));
        }
        if self
            .record
            .as_mut()
            .is_some_and(|every| every.ready(record.elapsed))
        {
            self.send(&Downlink::Record(Record::from(record)));
        }
        while let Some(report) = self.autotune.as_mut().and_then(Consumer::dequeue) {
            self.send(&Downlink::Autotune(report));
        }
        while let Some(reply) = self.diagnostics.as_mut().and_then(Consumer::dequeue) {
            self.send(&Downlink::Diagnostics(reply));
        }
        for _ in 0..self.max_params_per_tick {
            let Some(reply) = self.replies.as_mut().and_then(Consumer::dequeue) else {
                break;
            };
            self.send(&Downlink::Param(reply));
        }
    }
}

/// What a ground station should tell the pilot when the failsafe enters `state`, flying `mode`.
fn failsafe_status(state: FailsafeState, mode: ControlMode) -> Option<StatusText> {
    let text = match state {
        // A descend comes down without a height: the ground station shows it as a land.
        FailsafeState::Fallback if matches!(mode, ControlMode::Land | ControlMode::Descend) => {
            "Link quiet: landing"
        }
        FailsafeState::Fallback => "Link quiet: holding position",
        FailsafeState::AwaitingSticks => "Link back: move the sticks to take control",
        FailsafeState::Primary => "Flying from the link",
        // `FailsafeState` is non-exhaustive: a new state announces nothing until mapped here.
        _ => return None,
    };
    // Each text is well under `MAX_STATUS_LEN`.
    StatusText::try_from(text).ok()
}

/// What a ground station should tell the pilot when guidance starts refusing a regime for
/// `refusal`. [`ModeRefusal::Unsupported`] announces nothing: it is the airframe's, not the
/// pilot's (a plane's guidance refuses the default `Copter` request from its first tick).
fn refusal_status(refusal: ModeRefusal) -> Option<StatusText> {
    let text = match refusal {
        ModeRefusal::OnGround => "Transition refused: on the ground",
        ModeRefusal::BelowMinAltitude => "Transition refused: too low",
        ModeRefusal::TransitionTimeout => "Transition timed out",
        ModeRefusal::RollError => "Transition aborted: roll error",
        ModeRefusal::BelowPlaneMinAltitude => "Quadchute: below plane minimum height",
        ModeRefusal::Unsupported => return None,
        // `ModeRefusal` is non-exhaustive: a new refusal announces nothing until mapped here.
        _ => return None,
    };
    // Each text is well under `MAX_STATUS_LEN`.
    StatusText::try_from(text).ok()
}
