//! Params between MAVLink and the link: see [`ParamService`].

use std::collections::VecDeque;
use std::time::{Duration, Instant};

use lapwing_link::{ParamName, ParamRequest, ParamValue, Uplink};
use mavlink::MavHeader;
use mavlink::common::*;
use mavlink::types::CharArray;

use crate::encode;
use crate::metadata::Defaults;
use crate::outbox::Outbox;
use crate::param_calls::{ListedParam, Listing};

#[cfg(test)]
mod tests;

/// The last [`ParamValue`] the flight controller sent for each index, to answer
/// `PARAM_REQUEST_READ` without a round trip. Filled from listings and write echoes.
#[derive(Debug, Default)]
struct ParamCache {
    /// One slot per index, `0..count`; `None` until that index arrives.
    values: Vec<Option<ParamValue>>,
}

impl ParamCache {
    /// Stores `param` at its index. A `count` other than the cached one means a different
    /// table (the flight controller restarted), so the cache starts over at the new size. An
    /// index outside `0..count` is ignored. Returns whether this insert completed the cache:
    /// every index had arrived after it and not before.
    fn insert(&mut self, param: ParamValue) -> bool {
        let was_complete = self.complete();
        if usize::from(param.count) != self.values.len() {
            self.values = vec![None; usize::from(param.count)];
        }
        if let Some(slot) = self.values.get_mut(usize::from(param.index)) {
            *slot = Some(param);
        }
        !was_complete && self.complete()
    }

    /// Whether every index has arrived (an empty cache hasn't).
    fn complete(&self) -> bool {
        !self.values.is_empty() && self.values.iter().all(Option::is_some)
    }

    /// The param at `index`, if it has arrived.
    fn get(&self, index: usize) -> Option<&ParamValue> {
        self.values.get(index)?.as_ref()
    }

    /// The param named `name`, if it has arrived.
    fn find(&self, name: &str) -> Option<&ParamValue> {
        self.values.iter().flatten().find(|p| p.name == name)
    }

    /// Forgets every param.
    fn clear(&mut self) {
        self.values.clear();
    }
}

/// A MAVLink `param_id` as a link [`ParamName`]: the bytes up to the first NUL (all 16 when
/// there is none). `None` if they aren't UTF-8 or are empty.
fn param_name(param_id: &CharArray<16>) -> Option<ParamName> {
    let name = param_id.to_str().ok().filter(|name| !name.is_empty())?;
    ParamName::try_from(name).ok()
}

/// Translates params between the ground station and the flight controller, which is the only
/// judge of a value: listings and writes go to it, and every param it sends (a listing entry or
/// a write's echo, which carries the index) goes out unchanged as a `REAL32` `PARAM_VALUE`. A
/// cache of those answers `PARAM_REQUEST_READ`; a miss gets no reply, and the ground station
/// retries. A non-`REAL32` write is rejected by echoing the cached value.
///
/// Each param carries its airframe default when the flight controller reports one. The cache
/// supplies them to the param metadata once a listing completes ([`on_param`](Self::on_param)),
/// and resets every param to its default on the ground station's "Reset all to firmware's
/// defaults" ([`on_command_long`](Self::on_command_long)).
#[derive(Debug)]
pub(crate) struct ParamService {
    cache: ParamCache,
    reset: Reset,
    /// How long a reset to defaults waits for an echo before sending its unanswered sets
    /// again.
    resend_after: Duration,
    /// Times in a row a reset to defaults sends its unanswered sets again before giving up.
    resends: u32,
}

impl Default for ParamService {
    /// [`DEFAULT_RESET_RESEND_AFTER`] and [`DEFAULT_RESET_RESENDS`].
    fn default() -> Self {
        Self::new(DEFAULT_RESET_RESEND_AFTER, DEFAULT_RESET_RESENDS)
    }
}

impl ParamService {
    /// A service whose resets to defaults send their unanswered sets again after
    /// `resend_after`, `resends` times in a row, before giving up.
    pub(crate) fn new(resend_after: Duration, resends: u32) -> Self {
        Self {
            cache: ParamCache::default(),
            reset: Reset::default(),
            resend_after,
            resends,
        }
    }

    /// The flight controller appeared (or came back) at `now`: its table may have changed, so
    /// forget the cache and list again.
    pub(crate) fn fc_appeared(&mut self, _now: Instant, out: &mut Outbox) {
        self.cache.clear();
        self.reset = Reset::default();
        self.on_request_list(out);
    }

    /// A param from the flight controller at `now`: forward it and cache it, and, during a
    /// reset to defaults, take it as its set's echo and send the next set. Returns the defaults
    /// of every param when this one completed the cache (a listing ended).
    pub(crate) fn on_param(
        &mut self,
        param: &ParamValue,
        now: Instant,
        out: &mut Outbox,
    ) -> Option<Defaults> {
        send_value(param, out);
        self.reset.on_echo(&param.name, now, out);
        self.cache.insert(param.clone()).then(|| self.defaults())
    }

    /// Every cached param, for an HTTP client.
    pub(crate) fn listing(&self) -> Listing {
        let params = self.cache.values.iter().flatten().map(|param| {
            let listed = ListedParam {
                value: param.value,
                default: param.default,
                index: param.index,
            };
            (param.name.to_string(), listed)
        });
        Listing {
            complete: self.cache.complete(),
            params: params.collect(),
        }
    }

    /// Each cached param's default, by name; params with none are left out.
    fn defaults(&self) -> Defaults {
        self.cache
            .values
            .iter()
            .flatten()
            .filter_map(|param| Some((param.name.to_string(), param.default?)))
            .collect()
    }

    /// `PARAM_REQUEST_LIST`: the flight controller streams every param.
    pub(crate) fn on_request_list(&self, out: &mut Outbox) {
        out.to_fc.push(Uplink::Param(ParamRequest::List));
    }

    /// `PARAM_REQUEST_READ`, by index or, with a negative index, by name: from the cache.
    pub(crate) fn on_request_read(&self, data: &PARAM_REQUEST_READ_DATA, out: &mut Outbox) {
        let cached = match usize::try_from(data.param_index) {
            Ok(index) => self.cache.get(index),
            Err(_) => param_name(&data.param_id).and_then(|name| self.cache.find(&name)),
        };
        if let Some(param) = cached {
            send_value(param, out);
        }
    }

    /// `PARAM_SET`: a `REAL32` write goes to the flight controller, even for a name the cache
    /// hasn't seen (the flight controller decides); another type is rejected with the cached
    /// value. A write without a name is ignored. Returns whether the write went to the flight
    /// controller.
    pub(crate) fn on_set(&self, data: &PARAM_SET_DATA, out: &mut Outbox) -> bool {
        let Some(name) = param_name(&data.param_id) else {
            return false;
        };
        if data.param_type == MavParamType::MAV_PARAM_TYPE_REAL32 {
            out.to_fc.push(Uplink::Param(ParamRequest::Set {
                name,
                value: data.param_value,
            }));
            return true;
        }
        if let Some(current) = self.cache.find(&name) {
            send_value(current, out);
        }
        false
    }

    /// `MAV_CMD_PREFLIGHT_STORAGE` with param1 2, QGC's "Reset all to firmware's defaults"
    /// (`ParameterManager::resetAllParametersToDefaults`), from `sender`, with the flight
    /// controller `armed` (`None`: not alive): each param whose value isn't its default is set
    /// to it, and the echoes update the ground station. The sets go out a few at a time, each
    /// echo sending the next, and [`poll`](Self::poll) sends again those left unanswered.
    /// Acked:
    ///
    /// - `ACCEPTED` once the sets are queued (none when every param is at its default);
    /// - `DENIED` while armed: a reset mid-flight changes every gain at once;
    /// - `TEMPORARILY_REJECTED` with no flight controller, or before its listing completed;
    /// - `UNSUPPORTED` when it reports no defaults.
    ///
    /// The other storage actions (param1 0 and 1: read and write) and every other command are
    /// left to the caller. Returns `None` for those, else how many params it sets, which the
    /// caller saves as it does a ground station's sets
    /// ([`ParamSaver`](crate::param_save::ParamSaver)), for as long as
    /// [`resetting`](Self::resetting).
    pub(crate) fn on_command_long(
        &mut self,
        sender: &MavHeader,
        data: &COMMAND_LONG_DATA,
        armed: Option<bool>,
        now: Instant,
        out: &mut Outbox,
    ) -> Option<usize> {
        if data.command != MavCmd::MAV_CMD_PREFLIGHT_STORAGE || data.param1 != RESET_TO_DEFAULTS {
            return None;
        }
        let (result, sets): (_, Vec<(ParamName, f32)>) = match armed {
            None => (MavResult::MAV_RESULT_TEMPORARILY_REJECTED, Vec::new()),
            Some(true) => (MavResult::MAV_RESULT_DENIED, Vec::new()),
            Some(false) if !self.cache.complete() => {
                (MavResult::MAV_RESULT_TEMPORARILY_REJECTED, Vec::new())
            }
            Some(false) => match self.reset_sets() {
                Some(sets) => (MavResult::MAV_RESULT_ACCEPTED, sets),
                None => (MavResult::MAV_RESULT_UNSUPPORTED, Vec::new()),
            },
        };
        let count = sets.len();
        if result == MavResult::MAV_RESULT_ACCEPTED {
            self.reset = Reset::new(sets, now, out);
        }
        let ack = encode::command_ack(sender, data.command, result);
        out.to_gcs.push(MavMessage::COMMAND_ACK(ack));
        Some(count)
    }

    /// Moves a reset to defaults along at `now`, with the flight controller `armed` (`None`:
    /// not alive): sends again the sets left unanswered for `resend_after`, up to `resends`
    /// times in a row, then gives the reset up; stops it once the flight controller arms, as
    /// a reset is refused while armed. Either warns the ground station. Returns whether sets
    /// went out again.
    pub(crate) fn poll(&mut self, now: Instant, armed: Option<bool>, out: &mut Outbox) -> bool {
        if armed == Some(true) && self.reset.active() {
            self.reset.stop("stopped on arming", out);
            return false;
        }
        self.reset.poll(now, self.resend_after, self.resends, out)
    }

    /// Whether a reset to defaults has sets not yet echoed.
    pub(crate) fn resetting(&self) -> bool {
        self.reset.active()
    }

    /// A set to its default for each cached param that isn't at it; `None` when no param
    /// carries a default.
    fn reset_sets(&self) -> Option<Vec<(ParamName, f32)>> {
        let params = self.cache.values.iter().flatten();
        let mut with_default = params
            .filter_map(|param| Some((param, param.default?)))
            .peekable();
        with_default.peek()?;
        Some(
            with_default
                .filter(|(param, default)| param.value != *default)
                .map(|(param, default)| (param.name.clone(), default))
                .collect(),
        )
    }
}

/// Sets of a reset to defaults in flight at once. A flight controller decodes up to 8 uplink
/// frames a poll (`FcLinkConfig::max_frames_per_poll`) into a param request queue as short as
/// 32 (the board's `FcLink<32, 16>`) and drops what doesn't fit: a burst of 60 sets left 2
/// params off their defaults (#229). 8 leaves the queue room for the ground station's own
/// requests.
const RESET_WINDOW: usize = 8;

/// [`BridgeConfig::reset_resend_after`](crate::BridgeConfig::reset_resend_after)'s default: a
/// flight controller answers a set within a few ticks.
pub(crate) const DEFAULT_RESET_RESEND_AFTER: Duration = Duration::from_secs(1);

/// [`BridgeConfig::reset_resends`](crate::BridgeConfig::reset_resends)'s default: a set the
/// flight controller doesn't know gets no echo, ever.
pub(crate) const DEFAULT_RESET_RESENDS: u32 = 3;

/// A reset to defaults under way: each param's set to its default, sent [`RESET_WINDOW`] at a
/// time, each echo (a param of that name from the flight controller) sending the next.
#[derive(Debug, Default)]
struct Reset {
    /// Sets not sent yet, in listing order.
    waiting: VecDeque<(ParamName, f32)>,
    /// Sets sent and not yet echoed.
    in_flight: Vec<(ParamName, f32)>,
    /// When the last set went out or was echoed.
    last_progress: Option<Instant>,
    /// Times the unanswered sets have gone out again since the last echo.
    resends: u32,
}

impl Reset {
    /// Starts a reset of `sets` at `now`, sending the first window.
    fn new(sets: Vec<(ParamName, f32)>, now: Instant, out: &mut Outbox) -> Self {
        let mut reset = Self {
            waiting: sets.into(),
            ..Self::default()
        };
        reset.refill(now, out);
        reset
    }

    /// Whether any set is waiting or in flight.
    fn active(&self) -> bool {
        !self.waiting.is_empty() || !self.in_flight.is_empty()
    }

    /// A param named `name` arrived at `now`: its set, if in flight, is done; send the next.
    fn on_echo(&mut self, name: &ParamName, now: Instant, out: &mut Outbox) {
        let before = self.in_flight.len();
        self.in_flight.retain(|(sent, _)| sent != name);
        if self.in_flight.len() < before {
            self.last_progress = Some(now);
            self.resends = 0;
            self.refill(now, out);
        }
    }

    /// Fills the window from the waiting sets.
    fn refill(&mut self, now: Instant, out: &mut Outbox) {
        while self.in_flight.len() < RESET_WINDOW {
            let Some(set) = self.waiting.pop_front() else {
                break;
            };
            out.to_fc.push(set_request(&set));
            self.in_flight.push(set);
            self.last_progress = Some(now);
        }
    }

    /// Sends the unanswered sets again once nothing moved for `resend_after`; after `resends`
    /// of those in a row, drops the reset and warns. Returns whether sets went out again.
    fn poll(
        &mut self,
        now: Instant,
        resend_after: Duration,
        resends: u32,
        out: &mut Outbox,
    ) -> bool {
        let stalled = self
            .last_progress
            .is_some_and(|last| now.duration_since(last) >= resend_after);
        if self.in_flight.is_empty() || !stalled {
            return false;
        }
        if self.resends == resends {
            self.stop("unanswered", out);
            return false;
        }
        self.resends += 1;
        self.last_progress = Some(now);
        out.to_fc.extend(self.in_flight.iter().map(set_request));
        true
    }

    /// Drops the reset, warning the ground station how many params it left, and `why`.
    fn stop(&mut self, why: &str, out: &mut Outbox) {
        let left = self.in_flight.len() + self.waiting.len();
        log::warn!("reset to defaults: {left} params {why}, giving up");
        let text = format!("Reset to defaults: {left} params {why}");
        out.to_gcs
            .push(MavMessage::STATUSTEXT(encode::statustext(&text)));
        *self = Self::default();
    }
}

/// The link request setting `set`'s param to its value.
fn set_request((name, value): &(ParamName, f32)) -> Uplink {
    Uplink::Param(ParamRequest::Set {
        name: name.clone(),
        value: *value,
    })
}

/// `MAV_CMD_PREFLIGHT_STORAGE`'s param1 for "reset params to their defaults"
/// (`PREFLIGHT_STORAGE_PARAMETER_ACTION`'s `PARAM_RESET_CONFIG_DEFAULT`).
const RESET_TO_DEFAULTS: f32 = 2.0;

/// Queues `param` for the ground station as a `PARAM_VALUE`.
fn send_value(param: &ParamValue, out: &mut Outbox) {
    out.to_gcs
        .push(MavMessage::PARAM_VALUE(encode::param_value(param)));
}
