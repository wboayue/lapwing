//! `GET /params` and `POST /params`: param calls from the HTTP server, answered by the flight
//! controller over the link. [`ParamCalls`] tracks the one set call in flight with no I/O; its
//! types are the routes' JSON.

use std::collections::BTreeMap;
use std::fmt;
use std::time::{Duration, Instant};

use lapwing_link::lapwing::params::MAX_NAME_LEN;
use lapwing_link::{ParamName, ParamRequest, ParamValue, Uplink};
use serde::de::{Deserialize, Deserializer, MapAccess, Visitor};
use serde::{Serialize, Serializer};
use thiserror::Error;

use crate::call::{Call, Client};
use crate::interval::Interval;
use crate::outbox::Outbox;

#[cfg(test)]
mod tests;

/// Most params one call sets. A flight controller queues 31 requests (`FcLink<32, 16>`) and
/// may answer only two a tick, so a full call fits beside a ground station's writes.
pub(crate) const MAX_SETS: usize = 16;
/// Time between a call's writes: the ARK FPV takes uplink frames every 4 ms tick from a queue of
/// 7, so a burst would lose writes. This leaves most of the queue to other traffic.
pub(crate) const SEND_INTERVAL: Duration = Duration::from_millis(2);

/// The HTTP server's end of the param channel to the pump.
pub(crate) type ParamClient = Client<ParamCall, ParamAnswer>;
/// A param call from the HTTP server's thread, as the channel carries it.
pub(crate) type QueuedParamCall = Call<ParamCall, ParamAnswer>;
/// What a param call came to.
pub(crate) type ParamAnswer = Result<ParamReply, ParamCallError>;

/// What an HTTP client asks of the params.
#[derive(Debug, Clone, PartialEq)]
pub(crate) enum ParamCall {
    /// `GET /params`: every param the bridge holds.
    List,
    /// `POST /params`: set some.
    Set(SetCall),
}

/// The params a `POST /params` sets, in the body's order, each named once.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct SetCall {
    sets: Vec<(ParamName, f32)>,
    /// Refuse the call while the vehicle is armed.
    require_disarmed: bool,
}

impl SetCall {
    /// The call `POST /params?<query>` makes with `body`, or why it can't be one, naming the
    /// param at fault. A value is rounded to the nearest `f32`, so a number printed from an
    /// `f32`, shortest or widened to `f64`, comes back as that `f32`, bit for bit; one too small
    /// for an `f32` becomes 0.
    pub(crate) fn parse(query: &str, body: &[u8]) -> Result<Self, String> {
        let require_disarmed = match query {
            "" => false,
            "require=disarmed" => true,
            // A mistyped condition must not read as none.
            _ => return Err(format!("?{query}: only ?require=disarmed is taken")),
        };
        let Body(entries) = serde_json::from_slice(body)
            .map_err(|e| format!("the body must be a JSON object of param values: {e}"))?;
        if entries.is_empty() {
            return Err("the body names no param".to_owned());
        }
        if entries.len() > MAX_SETS {
            let count = entries.len();
            return Err(format!("{count} params: a call sets at most {MAX_SETS}"));
        }
        let mut sets: Vec<(ParamName, f32)> = Vec::with_capacity(entries.len());
        for (name, value) in &entries {
            let name = ParamName::try_from(name.as_str())
                .ok()
                .filter(|name| !name.is_empty())
                .ok_or_else(|| format!("{name:?}: a param name has 1 to {MAX_NAME_LEN} bytes"))?;
            if sets.iter().any(|(earlier, _)| *earlier == name) {
                return Err(format!("{name} is set twice"));
            }
            let value = value
                .as_f64()
                .map(|value| value as f32)
                .filter(|value| value.is_finite())
                .ok_or_else(|| format!("{name}: {value} isn't a number an f32 holds"))?;
            sets.push((name, value));
        }
        Ok(Self {
            sets,
            require_disarmed,
        })
    }
}

/// A JSON object's entries as written: in order, repeated names kept, where `serde_json`'s own
/// map sorts them and keeps the last of a repeated name.
struct Body(Vec<(String, serde_json::Value)>);

impl<'de> Deserialize<'de> for Body {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        struct Entries;

        impl<'de> Visitor<'de> for Entries {
            type Value = Body;

            fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                f.write_str(r#"an object such as {"NAME": 1.5}"#)
            }

            fn visit_map<A: MapAccess<'de>>(self, mut map: A) -> Result<Body, A::Error> {
                let mut entries = Vec::new();
                while let Some(entry) = map.next_entry()? {
                    entries.push(entry);
                }
                Ok(Body(entries))
            }
        }

        deserializer.deserialize_map(Entries)
    }
}

/// A call answered, as its `200` body.
#[derive(Debug, Clone, PartialEq, Serialize)]
#[serde(untagged)]
pub(crate) enum ParamReply {
    Listing(Listing),
    Set(Outcomes),
}

/// Every param the bridge holds, as the flight controller last sent it.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub(crate) struct Listing {
    /// Every param of the flight controller's table is here; `false` while its listing runs.
    pub(crate) complete: bool,
    /// By name.
    pub(crate) params: BTreeMap<String, ListedParam>,
}

/// One param in a [`Listing`].
#[derive(Debug, Clone, PartialEq, Serialize)]
pub(crate) struct ListedParam {
    pub(crate) value: f32,
    /// The airframe's value; `null` when the flight controller reports none.
    pub(crate) default: Option<f32>,
    pub(crate) index: u16,
}

/// What became of each param set, by name.
pub(crate) type Outcomes = BTreeMap<String, Outcome>;

/// What became of one param set.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Outcome {
    /// The value sent.
    pub(crate) sent: f32,
    /// The value the flight controller last reported: the one sent if it took it, else the
    /// one it kept. NaN and infinities are `null` in JSON.
    pub(crate) echo: f32,
}

impl Outcome {
    /// Whether the flight controller took the value: it echoes one it takes bit for bit.
    pub(crate) fn accepted(&self) -> bool {
        self.echo.to_bits() == self.sent.to_bits()
    }
}

impl Serialize for Outcome {
    /// `{"sent", "echo", "accepted"}`.
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        #[derive(Serialize)]
        struct Fields {
            sent: f32,
            echo: f32,
            accepted: bool,
        }
        Fields {
            sent: self.sent,
            echo: self.echo,
            accepted: self.accepted(),
        }
        .serialize(serializer)
    }
}

/// A set call that ended before the flight controller answered for every param.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Partial {
    /// The params it answered for.
    pub(crate) outcomes: Outcomes,
    /// The params it didn't, in the call's order: set or not, the bridge can't tell.
    pub(crate) unanswered: Vec<String>,
}

/// Why a param call wasn't answered in full. Only [`Timeout`](Self::Timeout),
/// [`FcReappeared`](Self::FcReappeared), and [`BridgeStopped`](Self::BridgeStopped) may have set
/// anything.
#[derive(Debug, Clone, PartialEq, Error)]
pub(crate) enum ParamCallError {
    /// The flight controller hasn't been heard from within the bridge's timeout.
    #[error("no flight controller on the link")]
    NoFlightController,
    /// The call requires a disarmed vehicle.
    #[error("the vehicle is armed")]
    Armed,
    /// Another set call is waiting for its echoes.
    #[error("another call is setting params")]
    Busy,
    /// Some params got no echo in time: unknown to the flight controller, or lost on the way.
    #[error("no echo within {} ms for {}", .0.as_millis(), .1.unanswered.join(", "))]
    Timeout(Duration, Partial),
    /// The flight controller came back after a silence, perhaps restarted.
    #[error("the flight controller came back mid-call; unknown: {}", .0.unanswered.join(", "))]
    FcReappeared(Partial),
    /// The pump stopped, or didn't answer in time.
    #[error("the bridge didn't answer; GET /params shows what was set")]
    BridgeStopped,
}

/// One param of the call in flight.
#[derive(Debug)]
struct Set {
    name: ParamName,
    sent: f32,
    /// The flight controller's latest value since this write went out, kept once it is the one
    /// sent.
    echo: Option<f32>,
}

impl Set {
    fn outcome(&self) -> Option<Outcome> {
        let sent = self.sent;
        self.echo.map(|echo| Outcome { sent, echo })
    }
}

/// The set call in flight.
#[derive(Debug)]
struct Pending {
    started: Instant,
    /// Every param of the call, in its order.
    sets: Vec<Set>,
    /// How many of `sets`, from the first, have had their write sent.
    written: usize,
}

impl Pending {
    /// The params `answers` holds for, with the rest unanswered.
    fn partial(&self, answers: impl Fn(&Outcome) -> bool) -> Partial {
        let mut partial = Partial {
            outcomes: Outcomes::new(),
            unanswered: Vec::new(),
        };
        for set in &self.sets {
            match set.outcome().filter(&answers) {
                Some(outcome) => {
                    partial.outcomes.insert(set.name.to_string(), outcome);
                }
                None => partial.unanswered.push(set.name.to_string()),
            }
        }
        partial
    }
}

/// Sets params for one HTTP call at a time and matches the flight controller's echoes.
///
/// A param from the flight controller carries no sign of what caused it: this call's write, a
/// ground station's, a listing running, or a call that timed out. Only its value tells, since a
/// value taken is echoed bit for bit. So:
///
/// - a report ahead of the param's own write says nothing of it, and is ignored;
/// - after it, a param at the value sent is accepted at once; the call is answered when every
///   one is;
/// - a param at another value may be a rejection's echo, or may precede the real one. It
///   counts as a rejection only when no match comes within `timeout`, so a call with a
///   rejected value takes that long.
///
/// Writes go out one per [`SEND_INTERVAL`]. They are never saved from here, nor resent.
#[derive(Debug)]
pub(crate) struct ParamCalls {
    timeout: Duration,
    pacing: Interval,
    pending: Option<Pending>,
}

impl ParamCalls {
    /// Calls answered within `timeout`.
    pub(crate) fn new(timeout: Duration) -> Self {
        Self {
            timeout,
            pacing: Interval::new(SEND_INTERVAL),
            pending: None,
        }
    }

    /// Starts `call` at `now`, with the flight controller alive and `armed`; its answer comes in
    /// [`Outbox::params`].
    pub(crate) fn start(
        &mut self,
        call: SetCall,
        armed: bool,
        now: Instant,
    ) -> Result<(), ParamCallError> {
        if self.pending.is_some() {
            return Err(ParamCallError::Busy);
        }
        if call.require_disarmed && armed {
            return Err(ParamCallError::Armed);
        }
        self.pacing.start(now);
        self.pending = Some(Pending {
            started: now,
            sets: call
                .sets
                .into_iter()
                .map(|(name, sent)| Set {
                    name,
                    sent,
                    echo: None,
                })
                .collect(),
            written: 0,
        });
        Ok(())
    }

    /// A param from the flight controller, whatever caused it.
    pub(crate) fn on_param(&mut self, param: &ParamValue, out: &mut Outbox) {
        let Some(pending) = &mut self.pending else {
            return;
        };
        for set in pending.sets.iter_mut().take(pending.written) {
            // Once accepted, a later value is another writer's.
            let accepted = set.outcome().is_some_and(|outcome| outcome.accepted());
            if set.name == param.name && !accepted {
                set.echo = Some(param.value);
            }
        }
        let partial = pending.partial(Outcome::accepted);
        if partial.unanswered.is_empty() {
            self.pending = None;
            out.params.push(Ok(ParamReply::Set(partial.outcomes)));
        }
    }

    /// The flight controller appeared (or came back): it may have restarted, so a value it lists
    /// now says nothing about a write sent before.
    pub(crate) fn fc_appeared(&mut self, out: &mut Outbox) {
        if let Some(pending) = self.pending.take() {
            let partial = pending.partial(Outcome::accepted);
            out.params.push(Err(ParamCallError::FcReappeared(partial)));
        }
    }

    /// Sends the next write due at `now`, and answers the call once `timeout` has passed.
    pub(crate) fn poll(&mut self, now: Instant, out: &mut Outbox) {
        let Some(pending) = &mut self.pending else {
            return;
        };
        if now.saturating_duration_since(pending.started) >= self.timeout {
            let partial = pending.partial(|_| true);
            self.pending = None;
            out.params.push(if partial.unanswered.is_empty() {
                Ok(ParamReply::Set(partial.outcomes))
            } else {
                Err(ParamCallError::Timeout(self.timeout, partial))
            });
        } else if self.pacing.due(now)
            && let Some(set) = pending.sets.get(pending.written)
        {
            let (name, value) = (set.name.clone(), set.sent);
            pending.written += 1;
            out.to_fc
                .push(Uplink::Param(ParamRequest::Set { name, value }));
        }
    }
}
