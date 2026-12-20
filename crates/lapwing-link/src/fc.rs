//! The flight controller's side of the link, wired in one call: the param, autotune, and
//! diagnostics queues,
//! [`UplinkRouter`], [`ParamServer`], and [`LinkPublisher`]. A flight controller (a SITL example,
//! a board) or a test gets the whole stack from [`FcLink::wire`]: the publisher is the flight
//! loop's telemetry, and the [`FcPoller`] runs between ticks.
//!
//! ```
//! use lapwing_link::loopback::Loopback;
//! use lapwing_link::lapwing::params::Params;
//! use lapwing_link::lapwing::stabilizers::copter::{
//!     CopterStabilizer, CopterStabilizerConfig,
//! };
//! use lapwing_link::fc::FcLink;
//! use lapwing_link::{MAX_FRAME_LEN, ParamRequest, SendMessage, Uplink};
//!
//! let loopback = Loopback::<16>::new();
//! let (mut companion, fc_end) = loopback.split();
//! let (rx, tx) = fc_end.into_halves();
//! let mut link = FcLink::<16, 8>::new();
//! // `_publisher` is the flight loop's telemetry, which sends the echo.
//! let (mut poller, _publisher) = link.wire(rx, tx);
//! let mut stabilizer = CopterStabilizer::new(CopterStabilizerConfig::default());
//!
//! let set = ParamRequest::Set { name: "STAB_ATT_AMAX_X".try_into().unwrap(), value: 30.0 };
//! companion.send_message(&Uplink::Param(set), &mut [0u8; MAX_FRAME_LEN]).unwrap();
//! poller.poll(&mut stabilizer).unwrap(); // between ticks
//!
//! let stored = stabilizer.param("STAB_ATT_AMAX_X").unwrap();
//! assert!((stored - 30.0).abs() < 1e-4);
//! ```

use heapless::spsc::{Consumer, Producer, Queue};
use lapwing::params::Params;

use crate::autotune::{AutotuneReport, AutotuneRequest};
use crate::commander::LinkCommander;
use crate::diagnostics::{DiagnosticsReply, DiagnosticsRequest};
use crate::hil::HilSensors;
use crate::params::ParamServer;
use crate::publisher::{LinkPublisher, LinkPublisherConfig};
use crate::router::{RouteStats, UplinkRouter};
use crate::{Control, LinkRx, LinkTx, ParamRequest, ParamValue};

/// How an [`FcLink`] is wired: the publisher's rates and the per-poll limits.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FcLinkConfig {
    /// The publisher's rates.
    pub publisher: LinkPublisherConfig,
    /// Uplink frames the router decodes per poll; more wait for the next. Must be > 0. With
    /// [`FcLink::wire_linked`], a control queue holding fewer delays the overflow to the next
    /// poll.
    pub max_frames_per_poll: usize,
    /// Param writes the server applies per poll; a ground station's "load from file" bursts
    /// hundreds, so this bounds the time a burst adds to one gap between ticks. Must be > 0.
    pub max_writes_per_poll: usize,
}

impl Default for FcLinkConfig {
    /// The default publisher rates, 8 frames and 4 param writes per poll.
    fn default() -> Self {
        Self {
            publisher: LinkPublisherConfig::default(),
            max_frames_per_poll: 8,
            max_writes_per_poll: 4,
        }
    }
}

/// Size of each autotune queue, requests and reports (holding one fewer): a run reports at
/// most one step per update, and the publisher drains the reports every tick.
const AUTOTUNE_QUEUE: usize = 8;

/// Size of each diagnostics queue, requests and replies (holding one fewer): a companion asks
/// one at a time, and the publisher drains the replies every tick.
const DIAGNOSTICS_QUEUE: usize = 4;

/// Storage for the flight controller's link queues, sized `REQUESTS` (param requests), `REPLIES`
/// (param replies), and `CONTROLS` (control messages for a [`LinkCommander`],
/// [`wire_linked`](Self::wire_linked) only). Each is a `heapless` SPSC queue, which holds one
/// fewer than its size: an `FcLink<32, 16>` holds 31 requests, 15 replies, and 15 control
/// messages. Control messages are never dropped: a poll stops reading while the control queue
/// is full, and the commander drains it every tick. The default 16 holds a full poll
/// ([`FcLinkConfig::max_frames_per_poll`]); a smaller queue delays the overflow to the next
/// poll. It also holds the autotune requests and reports ([`FcPoller::autotune_request`],
/// [`FcPoller::report_autotune`]) and the diagnostics requests and replies
/// ([`FcPoller::diagnostics_request`], [`FcPoller::reply_diagnostics`]). [`wire`](Self::wire)
/// borrows it to build the stack.
pub struct FcLink<const REQUESTS: usize, const REPLIES: usize, const CONTROLS: usize = 16> {
    requests: Queue<ParamRequest, REQUESTS>,
    replies: Queue<ParamValue, REPLIES>,
    controls: Queue<Control, CONTROLS>,
    autotune_requests: Queue<AutotuneRequest, AUTOTUNE_QUEUE>,
    autotune_reports: Queue<AutotuneReport, AUTOTUNE_QUEUE>,
    diagnostics_requests: Queue<DiagnosticsRequest, DIAGNOSTICS_QUEUE>,
    diagnostics_replies: Queue<DiagnosticsReply, DIAGNOSTICS_QUEUE>,
}

impl<const REQUESTS: usize, const REPLIES: usize, const CONTROLS: usize>
    FcLink<REQUESTS, REPLIES, CONTROLS>
{
    /// Empty queues.
    pub const fn new() -> Self {
        Self {
            requests: Queue::new(),
            replies: Queue::new(),
            controls: Queue::new(),
            autotune_requests: Queue::new(),
            autotune_reports: Queue::new(),
            diagnostics_requests: Queue::new(),
            diagnostics_replies: Queue::new(),
        }
    }

    /// The stack over the flight controller's link halves: an [`FcPoller`] to call between
    /// ticks, and the [`LinkPublisher`] (param replies attached) to use as the flight loop's
    /// telemetry, with [`FcLinkConfig::default`].
    pub fn wire<R: LinkRx, T: LinkTx>(
        &mut self,
        rx: R,
        tx: T,
    ) -> (FcPoller<'_, R>, LinkPublisher<'_, T>) {
        self.wire_with(rx, tx, FcLinkConfig::default())
    }

    /// As [`wire`](Self::wire), with the publisher's rates and per-poll limits from `config`.
    ///
    /// # Panics
    ///
    /// If either per-poll limit is zero.
    ///
    /// # Examples
    ///
    /// ```
    /// use core::time::Duration;
    ///
    /// use lapwing_link::fc::{FcLink, FcLinkConfig};
    /// use lapwing_link::loopback::Loopback;
    /// use lapwing_link::publisher::LinkPublisherConfig;
    ///
    /// let loopback = Loopback::<16>::new();
    /// let (_companion, fc_end) = loopback.split();
    /// let (rx, tx) = fc_end.into_halves();
    /// let mut link = FcLink::<32, 16>::new();
    /// let config = FcLinkConfig {
    ///     publisher: LinkPublisherConfig {
    ///         record_interval: Some(Duration::from_millis(200)),
    ///         ..LinkPublisherConfig::default()
    ///     },
    ///     max_writes_per_poll: 2,
    ///     ..FcLinkConfig::default()
    /// };
    /// let (_poller, _telemetry) = link.wire_with(rx, tx, config);
    /// ```
    pub fn wire_with<R: LinkRx, T: LinkTx>(
        &mut self,
        rx: R,
        tx: T,
        config: FcLinkConfig,
    ) -> (FcPoller<'_, R>, LinkPublisher<'_, T>) {
        let queues = Queues {
            requests: &mut self.requests,
            replies: &mut self.replies,
            autotune_requests: &mut self.autotune_requests,
            autotune_reports: &mut self.autotune_reports,
            diagnostics_requests: &mut self.diagnostics_requests,
            diagnostics_replies: &mut self.diagnostics_replies,
        };
        stack(queues, None, rx, tx, config)
    }

    /// As [`wire_with`](Self::wire_with), plus a [`LinkCommander`] fed by the link's
    /// [`Control`] messages, for a vehicle flown from the companion; wrap it in a
    /// [`FailsafeCommander`](lapwing::commanders::FailsafeCommander). A control queue
    /// holding fewer than `config.max_frames_per_poll` messages (`CONTROLS - 1`) delays a
    /// burst's overflow to the next poll, never dropping it.
    ///
    /// # Panics
    ///
    /// If either per-poll limit is zero.
    ///
    /// # Examples
    ///
    /// ```
    /// use lapwing_link::fc::{FcLink, FcLinkConfig};
    /// use lapwing_link::loopback::Loopback;
    /// use lapwing_link::lapwing::commanders::{
    ///     FailsafeCommander, FailsafeConfig, HoldCommander,
    /// };
    ///
    /// let loopback = Loopback::<16>::new();
    /// let (_companion, fc_end) = loopback.split();
    /// let (rx, tx) = fc_end.into_halves();
    /// let mut link = FcLink::<32, 16>::new();
    /// let (_poller, _telemetry, link_commander) =
    ///     link.wire_linked(rx, tx, FcLinkConfig::default());
    /// let hold = HoldCommander::default();
    /// let commander = FailsafeCommander::new(link_commander, hold, FailsafeConfig::default())?;
    /// # Ok::<(), lapwing_link::lapwing::controllers::InvalidConfig>(())
    /// ```
    pub fn wire_linked<R: LinkRx, T: LinkTx>(
        &mut self,
        rx: R,
        tx: T,
        config: FcLinkConfig,
    ) -> (FcPoller<'_, R>, LinkPublisher<'_, T>, LinkCommander<'_>) {
        let (to_commander, from_router) = self.controls.split();
        let queues = Queues {
            requests: &mut self.requests,
            replies: &mut self.replies,
            autotune_requests: &mut self.autotune_requests,
            autotune_reports: &mut self.autotune_reports,
            diagnostics_requests: &mut self.diagnostics_requests,
            diagnostics_replies: &mut self.diagnostics_replies,
        };
        let (poller, publisher) = stack(queues, Some(to_commander), rx, tx, config);
        (poller, publisher, LinkCommander::new(from_router))
    }
}

/// An [`FcLink`]'s queues but the control queue, borrowed to build the stack.
struct Queues<'a, const REQUESTS: usize, const REPLIES: usize> {
    requests: &'a mut Queue<ParamRequest, REQUESTS>,
    replies: &'a mut Queue<ParamValue, REPLIES>,
    autotune_requests: &'a mut Queue<AutotuneRequest, AUTOTUNE_QUEUE>,
    autotune_reports: &'a mut Queue<AutotuneReport, AUTOTUNE_QUEUE>,
    diagnostics_requests: &'a mut Queue<DiagnosticsRequest, DIAGNOSTICS_QUEUE>,
    diagnostics_replies: &'a mut Queue<DiagnosticsReply, DIAGNOSTICS_QUEUE>,
}

/// The poller and publisher over `queues`, routing control messages to `control` when given.
fn stack<'a, R: LinkRx, T: LinkTx, const REQUESTS: usize, const REPLIES: usize>(
    queues: Queues<'a, REQUESTS, REPLIES>,
    control: Option<Producer<'a, Control>>,
    rx: R,
    tx: T,
    config: FcLinkConfig,
) -> (FcPoller<'a, R>, LinkPublisher<'a, T>) {
    let (to_server, from_router) = queues.requests.split();
    let (to_publisher, from_server) = queues.replies.split();
    let (to_host, from_link) = queues.autotune_requests.split();
    let (report, to_send) = queues.autotune_reports.split();
    let (diagnostics_to_host, diagnostics_from_link) = queues.diagnostics_requests.split();
    let (reply, reply_to_send) = queues.diagnostics_replies.split();
    let mut router = UplinkRouter::new(rx, config.max_frames_per_poll)
        .with_params(to_server)
        .with_autotune(to_host)
        .with_diagnostics(diagnostics_to_host);
    if let Some(control) = control {
        router = router.with_control(control);
    }
    let poller = FcPoller {
        router,
        server: ParamServer::new(from_router, to_publisher, config.max_writes_per_poll),
        autotune_requests: from_link,
        autotune_reports: report,
        diagnostics_requests: diagnostics_from_link,
        diagnostics_replies: reply,
        received: RouteStats::default(),
    };
    let publisher = LinkPublisher::new(tx, config.publisher)
        .with_param_replies(from_server)
        .with_autotune_reports(to_send)
        .with_diagnostics_replies(reply_to_send);
    (poller, publisher)
}

impl<const REQUESTS: usize, const REPLIES: usize, const CONTROLS: usize> Default
    for FcLink<REQUESTS, REPLIES, CONTROLS>
{
    fn default() -> Self {
        Self::new()
    }
}

/// The between-ticks half of an [`FcLink`]: reads the link (queuing control messages for the
/// [`LinkCommander`], if wired), then serves params. It also carries autotune and diagnostics
/// requests to the host and its answers back to the publisher, and counts what it received
/// ([`received`](Self::received)).
pub struct FcPoller<'a, R> {
    router: UplinkRouter<'a, R>,
    server: ParamServer<'a>,
    autotune_requests: Consumer<'a, AutotuneRequest>,
    autotune_reports: Producer<'a, AutotuneReport>,
    diagnostics_requests: Consumer<'a, DiagnosticsRequest>,
    diagnostics_replies: Producer<'a, DiagnosticsReply>,
    /// What every poll received, summed.
    received: RouteStats,
}

impl<'a, R: LinkRx> FcPoller<'a, R> {
    /// Routes waiting uplinks, then applies param requests to `params`: the hook
    /// `RealTimeRunner::run_with` runs between ticks.
    ///
    /// # Errors
    ///
    /// The link failed to receive; param requests already queued are still served.
    pub fn poll(&mut self, params: &mut impl Params) -> Result<RouteStats, R::Error> {
        let routed = self.router.poll();
        if let Ok(stats) = &routed {
            self.received = self.received.saturating_add(*stats);
        }
        self.server.poll(params);
        routed
    }

    /// Copies `params`' current values as the defaults every param reply carries
    /// ([`ParamServer::snapshot_defaults`]): call it once the flight loop is built from its
    /// airframe, before any saved params load over it.
    pub fn snapshot_defaults(&mut self, params: &impl Params) {
        self.server.snapshot_defaults(params);
    }

    /// What every [`poll`](Self::poll) received since wiring, summed (saturating): the link's
    /// side of a [`LinkHealth`](crate::diagnostics::LinkHealth). A poll the transport failed
    /// mid-way counts nothing.
    pub fn received(&self) -> RouteStats {
        self.received
    }

    /// The oldest autotune request [`poll`](Self::poll) received, for the host to act on
    /// (see [`crate::autotune`], whose [`serve`](crate::autotune::serve) takes them). A host
    /// that never takes them drops new ones once the queue fills, and the ground station's
    /// request goes unanswered.
    ///
    /// # Examples
    ///
    /// ```
    /// use lapwing_link::autotune::{AutotuneProgress, AutotuneReport, AutotuneRequest};
    /// use lapwing_link::fc::FcLink;
    /// use lapwing_link::loopback::Loopback;
    /// use lapwing_link::lapwing::stabilizers::copter::{
    ///     CopterStabilizer, CopterStabilizerConfig,
    /// };
    /// use lapwing_link::{MAX_FRAME_LEN, SendMessage, Uplink};
    ///
    /// let loopback = Loopback::<16>::new();
    /// let (mut companion, fc_end) = loopback.split();
    /// let (rx, tx) = fc_end.into_halves();
    /// let mut link = FcLink::<16, 8>::new();
    /// let (mut poller, _publisher) = link.wire(rx, tx);
    /// let mut stabilizer = CopterStabilizer::new(CopterStabilizerConfig::default());
    ///
    /// let start = Uplink::Autotune(AutotuneRequest::Start);
    /// companion.send_message(&start, &mut [0u8; MAX_FRAME_LEN]).unwrap();
    /// poller.poll(&mut stabilizer).unwrap();
    /// assert_eq!(poller.autotune_request(), Some(AutotuneRequest::Start));
    ///
    /// // The host starts its run, then tells the ground station.
    /// let started = AutotuneReport { stage: 1, stages: 9, progress: AutotuneProgress::Started };
    /// assert!(poller.report_autotune(started));
    /// ```
    pub fn autotune_request(&mut self) -> Option<AutotuneRequest> {
        self.autotune_requests.dequeue()
    }

    /// Queues `report` for the publisher's next tick; `false` if the queue is full (the
    /// publisher hasn't run for several reports), dropping it.
    pub fn report_autotune(&mut self, report: AutotuneReport) -> bool {
        self.autotune_reports.enqueue(report).is_ok()
    }

    /// The oldest diagnostics request [`poll`](Self::poll) received, for the host to answer
    /// with [`reply_diagnostics`](Self::reply_diagnostics) (see [`crate::diagnostics`]). A host
    /// that never takes them drops new ones once the queue fills, and the companion's request
    /// goes unanswered.
    ///
    /// # Examples
    ///
    /// ```
    /// use lapwing_link::diagnostics::{DiagnosticsReply, DiagnosticsRequest, RebootReply};
    /// use lapwing_link::fc::FcLink;
    /// use lapwing_link::loopback::Loopback;
    /// use lapwing_link::lapwing::stabilizers::copter::{
    ///     CopterStabilizer, CopterStabilizerConfig,
    /// };
    /// use lapwing_link::{MAX_FRAME_LEN, SendMessage, Uplink};
    ///
    /// let loopback = Loopback::<16>::new();
    /// let (mut companion, fc_end) = loopback.split();
    /// let (rx, tx) = fc_end.into_halves();
    /// let mut link = FcLink::<16, 8>::new();
    /// let (mut poller, _publisher) = link.wire(rx, tx);
    /// let mut stabilizer = CopterStabilizer::new(CopterStabilizerConfig::default());
    ///
    /// let reboot = Uplink::Diagnostics(DiagnosticsRequest::Reboot { to_bootloader: false });
    /// companion.send_message(&reboot, &mut [0u8; MAX_FRAME_LEN]).unwrap();
    /// poller.poll(&mut stabilizer).unwrap();
    /// let request = poller.diagnostics_request();
    /// assert_eq!(request, Some(DiagnosticsRequest::Reboot { to_bootloader: false }));
    ///
    /// // A simulator can't reboot.
    /// assert!(poller.reply_diagnostics(DiagnosticsReply::Reboot(RebootReply::Unsupported)));
    /// assert_eq!(poller.received().frames, 1);
    /// ```
    pub fn diagnostics_request(&mut self) -> Option<DiagnosticsRequest> {
        self.diagnostics_requests.dequeue()
    }

    /// Queues `reply` for the publisher's next tick; `false` if the queue is full (the
    /// publisher hasn't run for several replies), dropping it.
    pub fn reply_diagnostics(&mut self, reply: DiagnosticsReply) -> bool {
        self.diagnostics_replies.enqueue(reply).is_ok()
    }

    /// Routes [`Uplink::Sensors`](crate::Uplink::Sensors) frames to `sensors`; wired by
    /// [`HilLink::wire`](crate::hil::HilLink::wire).
    pub(crate) fn with_sensors(mut self, sensors: Producer<'a, HilSensors>) -> Self {
        self.router = self.router.with_sensors(sensors);
        self
    }
}
