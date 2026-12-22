//! `mag-cal --apply`: a fit's nine `MAG_` params set on the flight controller, each checked by
//! its echo, all set back on a rejection, then saved.
//!
//! The params reach the flight controller through the bridge (`GET /params`, `POST
//! /params?require=disarmed`) or, with `--serial`, over the link directly ([`ParamLink`]).

use std::fmt::Write as _;
use std::thread;
use std::time::{Duration, Instant};

use lapwing_link::diagnostics::{StoreActivity, StoreReply};
use lapwing_link::serial::SerialLink;
use lapwing_link::{
    Downlink, LinkError, MAX_FRAME_LEN, ParamName, ParamRequest, ParamValue, RecvMessage,
    SendMessage, Uplink,
};
use lapwing_tools::mag_fit::{MagFit, RejectedFit};
use serde_json::{Map, Value, json};
use thiserror::Error;

use super::{
    ANSWERED, ANSWERED_NO, Args, AskError, NO_ANSWER, Request, SERIAL_POLL, Via, fit_json,
    fit_summary, http, ok_body, store_done, store_json, store_line, store_wait,
};

#[cfg(test)]
mod tests;

/// A param and its value.
pub(crate) type Set = (&'static str, f32);

/// Checks `fit`, sets its params where `args` says (the bridge, or `--serial`), saves them once
/// all are set, and reports each step: the text or JSON, and the exit status. [`ANSWERED`]
/// once saved; [`ANSWERED_NO`] for a fit that fails its check, the vehicle armed, firmware
/// without the params, a param rejected (all set back), or a save refused or failed;
/// [`NO_ANSWER`] when the flight controller stops answering.
pub(crate) fn run(args: &Args, fit: &MagFit) -> (String, i32) {
    let sets = fit.params();
    let outcome = match fit.check() {
        Err(rejected) => Outcome::FitRefused(rejected),
        Ok(()) => {
            let set = match args.via() {
                Via::Bridge(addr) => apply(
                    &mut Bridge {
                        addr,
                        timeout: args.timeout,
                    },
                    &sets,
                ),
                Via::Serial { path, baud } => apply(
                    &mut Serial {
                        path,
                        baud,
                        timeout: args.timeout,
                    },
                    &sets,
                ),
            };
            match set {
                Ok(old) => Outcome::Set {
                    old,
                    save: store_wait(args, Request::ParamsSave),
                },
                Err(not_set) => Outcome::NotSet(not_set),
            }
        }
    };
    report(fit, &sets, &outcome, args.json)
}

/// What `run` came to.
#[derive(Debug)]
enum Outcome {
    /// The fit failed its check: nothing was sent.
    FitRefused(RejectedFit),
    /// The params were sent but not all set.
    NotSet(NotSet),
    /// Every param was set, `old` what each held before; `save` is the save's reply and the
    /// store's last state.
    Set {
        old: Vec<f32>,
        save: Result<(StoreReply, Option<StoreActivity>), AskError>,
    },
}

/// The report of `outcome` for `fit` and its `sets`, and the exit status.
fn report(fit: &MagFit, sets: &[Set], outcome: &Outcome, as_json: bool) -> (String, i32) {
    let (result, status, line) = verdict(outcome);
    let old = match outcome {
        Outcome::Set { old, .. }
        | Outcome::NotSet(
            NotSet::RolledBack { old, .. } | NotSet::NoAnswer { old: Some(old), .. },
        ) => Some(old.as_slice()),
        _ => None,
    };
    let old_of = |i: usize| old.and_then(|old| old.get(i).copied());
    if as_json {
        let params: Map<String, Value> = sets
            .iter()
            .enumerate()
            .map(|(i, &(name, new))| (name.to_owned(), json!({ "old": old_of(i), "new": new })))
            .collect();
        let (rejected, restored) = match outcome {
            Outcome::NotSet(NotSet::RolledBack {
                rejected, restored, ..
            }) => (rejected.clone(), Some(*restored)),
            _ => (Vec::new(), None),
        };
        let save = match outcome {
            Outcome::Set {
                save: Ok((reply, activity)),
                ..
            } => Some(store_json(
                *reply,
                *activity,
                store_done(Request::ParamsSave, *activity),
            )),
            _ => None,
        };
        let error = (status != ANSWERED).then_some(line);
        let text = json!({
            "fit": fit_json(fit),
            "apply": {
                "result": result,
                "error": error,
                "params": params,
                "rejected": rejected,
                "restored": restored,
                "save": save,
            },
        });
        return (text.to_string(), status);
    }
    let mut out = fit_summary(fit);
    let _ = writeln!(out, "\n| Param | Old | New |\n|---|---:|---:|");
    for (i, &(name, new)) in sets.iter().enumerate() {
        let old = old_of(i).map_or_else(|| "—".to_owned(), |old| old.to_string());
        let _ = writeln!(out, "| {name} | {old} | {new} |");
    }
    let _ = write!(out, "\n{result}: {line}");
    (out, status)
}

/// `outcome`'s result (a word for JSON), exit status, and the line saying it.
fn verdict(outcome: &Outcome) -> (&'static str, i32, String) {
    match outcome {
        Outcome::FitRefused(why) => ("fit_refused", ANSWERED_NO, format!("not applied: {why}")),
        Outcome::Set {
            save: Ok((reply, activity)),
            ..
        } => {
            let line = store_line(*reply, *activity);
            if store_done(Request::ParamsSave, *activity) {
                ("saved", ANSWERED, format!("set and saved: {line}"))
            } else {
                (
                    "not_saved",
                    ANSWERED_NO,
                    format!("set, flying until the next boot, but not saved: {line}"),
                )
            }
        }
        Outcome::Set {
            save: Err(error), ..
        } => (
            "not_saved",
            NO_ANSWER,
            format!("set, flying until the next boot; the save got no answer: {error}"),
        ),
        Outcome::NotSet(NotSet::Refused(why)) => {
            ("refused", ANSWERED_NO, format!("nothing set: {why}"))
        }
        Outcome::NotSet(NotSet::RolledBack {
            rejected, restored, ..
        }) => {
            let back = if *restored {
                "every param set back to its old value"
            } else {
                "setting them back didn't echo every old value: check `GET /params`"
            };
            (
                "rolled_back",
                ANSWERED_NO,
                format!("{} rejected; {back}", rejected.join(", ")),
            )
        }
        Outcome::NotSet(NotSet::NoAnswer { why, .. }) => (
            "no_answer",
            NO_ANSWER,
            format!("no answer, what is set is unknown: {why}"),
        ),
    }
}

/// How `apply` reaches the flight controller's params.
pub(crate) trait ParamLink {
    /// The values of `names`, in their order.
    fn read(&mut self, names: &[&'static str]) -> Result<Vec<f32>, LinkFailure>;

    /// Sets each of `sets` and returns the flight controller's echo of each, in their order: the
    /// value sent if it took it, the value it kept if not. With `require_disarmed`, sets none
    /// while the vehicle is armed.
    fn set(&mut self, sets: &[Set], require_disarmed: bool) -> Result<Vec<f32>, LinkFailure>;
}

/// Why a [`ParamLink`] call came to nothing.
#[derive(Debug, Clone, PartialEq, Error)]
pub(crate) enum LinkFailure {
    /// The vehicle is armed: nothing was set.
    #[error("the vehicle is armed")]
    Armed,
    /// The flight controller doesn't have these params: firmware without them.
    #[error("the flight controller has no {}", .0.join(", "))]
    Missing(Vec<String>),
    /// No answer, or only part of one: what was set is unknown.
    #[error("{0}")]
    NoAnswer(String),
}

/// Why an apply didn't set every param.
#[derive(Debug, Clone, PartialEq)]
pub(crate) enum NotSet {
    /// Nothing was set: the vehicle armed, or the params missing.
    Refused(LinkFailure),
    /// Some params refused their value, so every one was set back to `old`; `restored` says
    /// whether each echoed its old value back. A vehicle armed mid-apply refuses the `MAG_`
    /// writes still to come and the rollback too (the flight controller takes no `MAG_` write
    /// armed), so it keeps a partial fit: rolled back, `restored` false.
    RolledBack {
        old: Vec<f32>,
        rejected: Vec<&'static str>,
        restored: bool,
    },
    /// The flight controller stopped answering partway: what it holds is unknown (`fc_diag`'s
    /// caller reads it back with `GET /params`). `old` is what the params held, if read.
    NoAnswer { old: Option<Vec<f32>>, why: String },
}

/// Reads the params `sets` names, sets them all (refused while armed), and compares each echo
/// with the value sent, bit for bit, as the flight controller echoes a value it takes: the
/// values read once every param took its own. If any differs, sets every param back to the
/// value read. Armed partway through, the flight controller refuses the remaining writes and
/// the rollback alike, so the vehicle keeps a partial fit: [`NotSet::RolledBack`] with
/// `restored` false.
pub(crate) fn apply(link: &mut dyn ParamLink, sets: &[Set]) -> Result<Vec<f32>, NotSet> {
    let names: Vec<&'static str> = sets.iter().map(|&(name, _)| name).collect();
    let old = match link.read(&names) {
        Ok(old) => old,
        Err(LinkFailure::NoAnswer(why)) => return Err(NotSet::NoAnswer { old: None, why }),
        Err(refused) => return Err(NotSet::Refused(refused)),
    };
    let echoes = match link.set(sets, true) {
        Ok(echoes) => echoes,
        Err(LinkFailure::NoAnswer(why)) => {
            return Err(NotSet::NoAnswer {
                old: Some(old),
                why,
            });
        }
        Err(refused) => return Err(NotSet::Refused(refused)),
    };
    let rejected = differing(sets, &echoes);
    if rejected.is_empty() {
        return Ok(old);
    }
    let back: Vec<Set> = names.iter().copied().zip(old.iter().copied()).collect();
    // Not `require_disarmed`, so the bridge doesn't refuse the call whole; the flight controller
    // still refuses each `MAG_` write armed, so arming mid-apply leaves a partial fit, reported
    // as rolled back with `restored` false.
    Err(match link.set(&back, false) {
        Ok(echoes) => NotSet::RolledBack {
            restored: differing(&back, &echoes).is_empty(),
            old,
            rejected,
        },
        Err(failure) => NotSet::NoAnswer {
            old: Some(old),
            why: format!(
                "{} refused, and setting them all back failed: {failure}",
                rejected.join(", ")
            ),
        },
    })
}

/// The params whose echo isn't the value sent, bit for bit; a missing echo counts as one.
fn differing(sets: &[Set], echoes: &[f32]) -> Vec<&'static str> {
    sets.iter()
        .enumerate()
        .filter(|&(i, &(_, sent))| echoes.get(i).map(|echo| echo.to_bits()) != Some(sent.to_bits()))
        .map(|(_, &(name, _))| name)
        .collect()
}

/// How often [`Bridge::read`] asks again while the bridge's listing runs.
const LISTING_POLL: Duration = Duration::from_millis(250);

/// The params through the bridge's HTTP server at `addr`.
pub(crate) struct Bridge<'a> {
    pub(crate) addr: &'a str,
    pub(crate) timeout: Duration,
}

impl ParamLink for Bridge<'_> {
    /// `GET /params`, asked again while the bridge's listing is incomplete and lacks a name,
    /// for up to the timeout.
    fn read(&mut self, names: &[&'static str]) -> Result<Vec<f32>, LinkFailure> {
        let start = Instant::now();
        loop {
            let response =
                http(self.addr, "GET", "/params", "", self.timeout).map_err(no_answer)?;
            let listing: Value = serde_json::from_str(ok_body(&response).map_err(no_answer)?)
                .map_err(|e| LinkFailure::NoAnswer(format!("bad listing from the bridge: {e}")))?;
            let values: Vec<Option<f32>> = names
                .iter()
                .map(|name| listing["params"][name]["value"].as_f64().map(|v| v as f32))
                .collect();
            if let Some(values) = values.iter().copied().collect::<Option<Vec<f32>>>() {
                return Ok(values);
            }
            if listing["complete"] == true {
                let missing = names
                    .iter()
                    .zip(&values)
                    .filter(|(_, value)| value.is_none())
                    .map(|(name, _)| (*name).to_owned())
                    .collect();
                return Err(LinkFailure::Missing(missing));
            }
            if start.elapsed() >= self.timeout {
                return Err(LinkFailure::NoAnswer(format!(
                    "the bridge's param listing didn't finish within {:?}",
                    self.timeout
                )));
            }
            thread::sleep(LISTING_POLL);
        }
    }

    /// `POST /params`, with `?require=disarmed` when asked: a `409` saying `"armed": true` is
    /// [`LinkFailure::Armed`]; any other error, or a reply missing a param, no answer.
    fn set(&mut self, sets: &[Set], require_disarmed: bool) -> Result<Vec<f32>, LinkFailure> {
        let path = if require_disarmed {
            "/params?require=disarmed"
        } else {
            "/params"
        };
        let body: Map<String, Value> = sets
            .iter()
            .map(|&(name, value)| (name.to_owned(), Value::from(value)))
            .collect();
        let body = Value::Object(body).to_string();
        let response = http(self.addr, "POST", path, &body, self.timeout).map_err(no_answer)?;
        let outcomes: Value = match ok_body(&response) {
            Ok(body) => serde_json::from_str(body)
                .map_err(|e| LinkFailure::NoAnswer(format!("bad reply from the bridge: {e}")))?,
            Err(AskError::Http { status: 409, .. }) if refused_armed(&response) => {
                return Err(LinkFailure::Armed);
            }
            Err(error) => return Err(no_answer(error)),
        };
        sets.iter()
            .map(|&(name, _)| {
                let outcome = outcomes.get(name).ok_or_else(|| {
                    LinkFailure::NoAnswer(format!("the bridge's reply leaves out {name}"))
                })?;
                // A NaN or infinite echo is `null`.
                Ok(outcome["echo"]
                    .as_f64()
                    .map_or(f32::NAN, |echo| echo as f32))
            })
            .collect()
    }
}

/// Whether an error response is the bridge refusing an armed vehicle: its body says
/// `"armed": true`, which a busy bridge's doesn't.
fn refused_armed(response: &str) -> bool {
    response
        .split_once("\r\n\r\n")
        .and_then(|(_, body)| serde_json::from_str::<Value>(body).ok())
        .is_some_and(|body| body["armed"] == true)
}

fn no_answer(error: AskError) -> LinkFailure {
    LinkFailure::NoAnswer(error.to_string())
}

/// The params over the link on the serial port at `path`, each call on the port opened anew.
pub(crate) struct Serial<'a> {
    pub(crate) path: &'a str,
    pub(crate) baud: u32,
    pub(crate) timeout: Duration,
}

impl Serial<'_> {
    fn open(&self) -> Result<SerialLink, LinkFailure> {
        SerialLink::open(self.path, self.baud).map_err(|e| self.failed(&e.to_string()))
    }

    fn failed(&self, why: &str) -> LinkFailure {
        LinkFailure::NoAnswer(format!("serial port {}: {why}", self.path))
    }

    /// Sends `uplink` on `link`.
    fn send(&self, link: &mut SerialLink, uplink: &Uplink) -> Result<(), LinkFailure> {
        let mut buf = [0u8; MAX_FRAME_LEN];
        link.send_message(uplink, &mut buf)
            .map_err(|e| self.failed(&e.to_string()))
    }

    /// Reads `link` until `wanted` takes a downlink or the timeout from `start` passes, skipping
    /// what doesn't decode; `None` at the timeout.
    fn until<T>(
        &self,
        link: &mut SerialLink,
        start: Instant,
        mut wanted: impl FnMut(Downlink) -> Option<T>,
    ) -> Result<Option<T>, LinkFailure> {
        let mut buf = [0u8; MAX_FRAME_LEN];
        while start.elapsed() < self.timeout {
            match link.recv_message::<Downlink>(&mut buf) {
                Ok(Some(downlink)) => {
                    if let Some(found) = wanted(downlink) {
                        return Ok(Some(found));
                    }
                }
                Err(LinkError::Decode(_)) => {}
                Ok(None) => thread::sleep(SERIAL_POLL),
                Err(e) => return Err(self.failed(&e.to_string())),
            }
        }
        Ok(None)
    }
}

impl ParamLink for Serial<'_> {
    /// Asks for the listing and keeps the named params' values; past the listing's last param
    /// without all of them, they're missing.
    fn read(&mut self, names: &[&'static str]) -> Result<Vec<f32>, LinkFailure> {
        let mut link = self.open()?;
        self.send(&mut link, &Uplink::Param(ParamRequest::List))?;
        let mut values: Vec<Option<f32>> = vec![None; names.len()];
        let done = self.until(&mut link, Instant::now(), |downlink| {
            let Downlink::Param(param) = downlink else {
                return None;
            };
            if let Some(i) = names.iter().position(|name| param.name == **name) {
                values[i] = Some(param.value);
            }
            let all = values.iter().all(Option::is_some);
            (all || param.index + 1 >= param.count).then_some(())
        })?;
        if done.is_none() {
            return Err(LinkFailure::NoAnswer(format!(
                "no param listing on {} within {:?}",
                self.path, self.timeout
            )));
        }
        let missing: Vec<String> = names
            .iter()
            .zip(&values)
            .filter(|(_, value)| value.is_none())
            .map(|(name, _)| (*name).to_owned())
            .collect();
        if !missing.is_empty() {
            return Err(LinkFailure::Missing(missing));
        }
        Ok(values.into_iter().flatten().collect())
    }

    /// With `require_disarmed`, waits for a heartbeat and refuses while it reads armed; then
    /// sets each param in turn, waiting for its echo before the next.
    fn set(&mut self, sets: &[Set], require_disarmed: bool) -> Result<Vec<f32>, LinkFailure> {
        let mut link = self.open()?;
        if require_disarmed {
            let armed = self.until(&mut link, Instant::now(), |downlink| match downlink {
                Downlink::Heartbeat { armed, .. } => Some(armed),
                _ => None,
            })?;
            match armed {
                Some(false) => {}
                Some(true) => return Err(LinkFailure::Armed),
                None => {
                    return Err(LinkFailure::NoAnswer(format!(
                        "no heartbeat on {} within {:?}",
                        self.path, self.timeout
                    )));
                }
            }
        }
        let mut echoes = Vec::with_capacity(sets.len());
        for &(name, value) in sets {
            let param_name = ParamName::try_from(name)
                .map_err(|_| LinkFailure::NoAnswer(format!("{name}: too long a name")))?;
            self.send(
                &mut link,
                &Uplink::Param(ParamRequest::Set {
                    name: param_name.clone(),
                    value,
                }),
            )?;
            let echo = self.until(&mut link, Instant::now(), |downlink| match downlink {
                Downlink::Param(ParamValue { name, value, .. }) if name == param_name => {
                    Some(value)
                }
                _ => None,
            })?;
            let Some(echo) = echo else {
                return Err(LinkFailure::NoAnswer(format!(
                    "no echo for {name} within {:?}",
                    self.timeout
                )));
            };
            echoes.push(echo);
        }
        Ok(echoes)
    }
}
