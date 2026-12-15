//! Reading the link: decode [`Uplink`]s and hand each to the component that consumes it.

use heapless::spsc::Producer;

use crate::autotune::AutotuneRequest;
use crate::diagnostics::DiagnosticsRequest;
use crate::hil::HilSensors;
use crate::{Control, LinkError, LinkRx, MAX_FRAME_LEN, ParamRequest, RecvMessage, Uplink};

#[cfg(test)]
mod tests;

/// What one [`UplinkRouter::poll`] did, or several summed
/// ([`FcPoller::received`](crate::fc::FcPoller::received)).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct RouteStats {
    /// Frames received, decoded or not.
    pub frames: usize,
    /// Frames that failed to decode (corrupt, or another protocol version).
    pub decode_errors: usize,
    /// Decoded messages dropped: their queue was full, or nothing consumes them.
    pub dropped: usize,
}

impl RouteStats {
    /// Both polls' counts, summed, each saturating.
    pub fn saturating_add(self, other: RouteStats) -> RouteStats {
        RouteStats {
            frames: self.frames.saturating_add(other.frames),
            decode_errors: self.decode_errors.saturating_add(other.decode_errors),
            dropped: self.dropped.saturating_add(other.dropped),
        }
    }
}

/// Drains a [`LinkRx`] and routes each [`Uplink`] to its consumer's queue: params to the
/// [`ParamServer`](crate::params::ParamServer), [`Control`] to a link-fed commander, autotune
/// requests to the host driving the autotune, diagnostics requests to the host answering them,
/// sensor frames to a board under hardware in the loop.
///
/// Reading the link is separate from any commander so params work whichever commander flies.
/// Call [`poll`](Self::poll) between ticks, or from a receive task: the queues decouple it
/// from the loop. A full queue drops the message (a ground station retries a param request)
/// rather than stalling the link, except the control queue: a control message (an `Arm`, a
/// `Regime`) can't be retried, so a poll stops reading once that queue is full and leaves the
/// rest in the transport for the next poll, after the commander drained it.
/// [`FcLink`](crate::fc::FcLink)'s default holds a poll's worth, so it doesn't fill within one
/// poll.
///
/// # Examples
///
/// ```
/// use lapwing_link::heapless::spsc::Queue;
/// use lapwing_link::loopback::Loopback;
/// use lapwing_link::router::UplinkRouter;
/// use lapwing_link::{MAX_FRAME_LEN, ParamRequest, SendMessage, Uplink};
///
/// let loopback = Loopback::<4>::new();
/// let (mut companion, fc) = loopback.split();
/// let mut requests = Queue::<ParamRequest, 8>::new();
/// let (to_server, mut from_router) = requests.split();
/// let mut router = UplinkRouter::new(fc, 8).with_params(to_server);
///
/// let mut buf = [0u8; MAX_FRAME_LEN];
/// companion.send_message(&Uplink::Param(ParamRequest::List), &mut buf).unwrap();
///
/// let stats = router.poll().unwrap();
/// assert_eq!(stats.frames, 1);
/// assert_eq!(from_router.dequeue(), Some(ParamRequest::List));
/// ```
pub struct UplinkRouter<'a, R> {
    rx: R,
    buf: [u8; MAX_FRAME_LEN],
    params: Option<Producer<'a, ParamRequest>>,
    control: Option<Producer<'a, Control>>,
    autotune: Option<Producer<'a, AutotuneRequest>>,
    diagnostics: Option<Producer<'a, DiagnosticsRequest>>,
    sensors: Option<Producer<'a, HilSensors>>,
    max_frames_per_poll: usize,
}

impl<'a, R: LinkRx> UplinkRouter<'a, R> {
    /// A router reading `rx`, decoding at most `max_frames_per_poll` frames per
    /// [`poll`](Self::poll). Each kind of message is dropped (and counted) until a builder
    /// gives it a queue: [`with_params`](Self::with_params),
    /// [`with_control`](Self::with_control), [`with_autotune`](Self::with_autotune),
    /// [`with_diagnostics`](Self::with_diagnostics), [`with_sensors`](Self::with_sensors).
    ///
    /// # Panics
    ///
    /// If `max_frames_per_poll` is zero: nothing would be read.
    pub fn new(rx: R, max_frames_per_poll: usize) -> Self {
        assert!(max_frames_per_poll > 0, "max_frames_per_poll must be > 0");
        Self {
            rx,
            buf: [0; MAX_FRAME_LEN],
            params: None,
            control: None,
            autotune: None,
            diagnostics: None,
            sensors: None,
            max_frames_per_poll,
        }
    }

    /// Routes [`Uplink::Param`] requests to `params`, for a
    /// [`ParamServer`](crate::params::ParamServer).
    pub fn with_params(mut self, params: Producer<'a, ParamRequest>) -> Self {
        self.params = Some(params);
        self
    }

    /// Routes [`Uplink::Control`] messages to `control`, for a link-fed commander.
    pub fn with_control(mut self, control: Producer<'a, Control>) -> Self {
        self.control = Some(control);
        self
    }

    /// Routes [`Uplink::Autotune`] requests to `autotune`, for the host driving an autotune.
    pub fn with_autotune(mut self, autotune: Producer<'a, AutotuneRequest>) -> Self {
        self.autotune = Some(autotune);
        self
    }

    /// Routes [`Uplink::Diagnostics`] requests to `diagnostics`, for the host answering them.
    pub fn with_diagnostics(mut self, diagnostics: Producer<'a, DiagnosticsRequest>) -> Self {
        self.diagnostics = Some(diagnostics);
        self
    }

    /// Routes [`Uplink::Sensors`] frames to `sensors`, for a board under hardware in the loop
    /// ([`crate::hil`]).
    pub fn with_sensors(mut self, sensors: Producer<'a, HilSensors>) -> Self {
        self.sensors = Some(sensors);
        self
    }

    /// Decodes and routes waiting frames, at most `max_frames_per_poll`. Stops early, reading
    /// nothing more, while a wired control queue is full: the next frame may be a control
    /// message, and it waits in the transport rather than being dropped.
    ///
    /// # Errors
    ///
    /// The transport failed; frames before the failure were routed.
    pub fn poll(&mut self) -> Result<RouteStats, R::Error> {
        let mut stats = RouteStats::default();
        while stats.frames < self.max_frames_per_poll && self.control_has_room() {
            let msg = match self.rx.recv_message::<Uplink>(&mut self.buf) {
                Ok(Some(msg)) => msg,
                Ok(None) => break,
                Err(LinkError::Transport(e)) => return Err(e),
                // `Encode` can't happen on receive; count it with decode failures.
                Err(LinkError::Decode(_) | LinkError::Encode(_)) => {
                    stats.frames += 1;
                    stats.decode_errors += 1;
                    continue;
                }
            };
            stats.frames += 1;
            if !self.route(msg) {
                stats.dropped += 1;
            }
        }
        Ok(stats)
    }

    /// The control queue, if wired, has room for one more message.
    fn control_has_room(&self) -> bool {
        self.control.as_ref().is_none_or(Producer::ready)
    }

    /// Queues `msg` for its consumer; `false` if it was dropped.
    fn route(&mut self, msg: Uplink) -> bool {
        match msg {
            Uplink::Param(request) => offer(&mut self.params, request),
            Uplink::Control(control) => offer(&mut self.control, control),
            Uplink::Autotune(request) => offer(&mut self.autotune, request),
            Uplink::Diagnostics(request) => offer(&mut self.diagnostics, request),
            Uplink::Sensors(sensors) => offer(&mut self.sensors, sensors),
        }
    }
}

/// Enqueues `item` if there's a queue with room; `false` if it was dropped.
fn offer<T>(queue: &mut Option<Producer<'_, T>>, item: T) -> bool {
    queue
        .as_mut()
        .is_some_and(|queue| queue.enqueue(item).is_ok())
}
