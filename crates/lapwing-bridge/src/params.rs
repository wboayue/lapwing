//! Params between MAVLink and the link: see [`ParamService`].

use std::time::Instant;

use lapwing_link::{ParamName, ParamRequest, ParamValue, Uplink};
use mavlink::MavHeader;
use mavlink::common::*;
use mavlink::types::CharArray;

use crate::encode;
use crate::metadata::Defaults;
use crate::outbox::Outbox;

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
#[derive(Debug, Default)]
pub(crate) struct ParamService {
    cache: ParamCache,
}

impl ParamService {
    /// The flight controller appeared (or came back) at `now`: its table may have changed, so
    /// forget the cache and list again.
    pub(crate) fn fc_appeared(&mut self, _now: Instant, out: &mut Outbox) {
        self.cache.clear();
        self.on_request_list(out);
    }

    /// A param from the flight controller: forward it and cache it. Returns the defaults of
    /// every param when this one completed the cache (a listing ended).
    pub(crate) fn on_param(&mut self, param: &ParamValue, out: &mut Outbox) -> Option<Defaults> {
        send_value(param, out);
        self.cache.insert(param.clone()).then(|| self.defaults())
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
    /// to it, and the echoes update the ground station. Acked:
    ///
    /// - `ACCEPTED` once the sets are queued (none when every param is at its default);
    /// - `DENIED` while armed: a reset mid-flight changes every gain at once;
    /// - `TEMPORARILY_REJECTED` with no flight controller, or before its listing completed;
    /// - `UNSUPPORTED` when it reports no defaults.
    ///
    /// The other storage actions (param1 0 and 1: read and write) and every other command are
    /// left to the caller. Returns `None` for those, else how many params it set, which the
    /// caller saves as it does a ground station's sets
    /// ([`ParamSaver`](crate::param_save::ParamSaver)).
    pub(crate) fn on_command_long(
        &self,
        sender: &MavHeader,
        data: &COMMAND_LONG_DATA,
        armed: Option<bool>,
        out: &mut Outbox,
    ) -> Option<usize> {
        if data.command != MavCmd::MAV_CMD_PREFLIGHT_STORAGE || data.param1 != RESET_TO_DEFAULTS {
            return None;
        }
        let (result, sets) = match armed {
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
        out.to_fc.extend(sets.into_iter().map(Uplink::Param));
        let ack = encode::command_ack(sender, data.command, result);
        out.to_gcs.push(MavMessage::COMMAND_ACK(ack));
        Some(count)
    }

    /// A set to its default for each cached param that isn't at it; `None` when no param
    /// carries a default.
    fn reset_sets(&self) -> Option<Vec<ParamRequest>> {
        let params = self.cache.values.iter().flatten();
        let mut with_default = params
            .filter_map(|param| Some((param, param.default?)))
            .peekable();
        with_default.peek()?;
        Some(
            with_default
                .filter(|(param, default)| param.value != *default)
                .map(|(param, default)| ParamRequest::Set {
                    name: param.name.clone(),
                    value: default,
                })
                .collect(),
        )
    }
}

/// `MAV_CMD_PREFLIGHT_STORAGE`'s param1 for "reset params to their defaults"
/// (`PREFLIGHT_STORAGE_PARAMETER_ACTION`'s `PARAM_RESET_CONFIG_DEFAULT`).
const RESET_TO_DEFAULTS: f32 = 2.0;

/// Queues `param` for the ground station as a `PARAM_VALUE`.
fn send_value(param: &ParamValue, out: &mut Outbox) {
    out.to_gcs
        .push(MavMessage::PARAM_VALUE(encode::param_value(param)));
}
