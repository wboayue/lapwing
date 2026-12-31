//! What the pilot reports as it happens: [`Event`], numbered and kept in an [`EventLog`] for
//! `GET /events` and `--json`.

use std::collections::VecDeque;

use lapwing_bridge::{MissionProgress, MissionState};
use lapwing_link::lapwing::{ControlMode, FlightModeReport};
use serde::Serialize;

use crate::fc::FcHeartbeat;

#[cfg(test)]
mod tests;

/// Events kept for `GET /events`: a poller that falls further behind than this misses the
/// oldest, and sees so in [`EventLog::since`]'s `missed`.
pub const EVENT_LOG_CAPACITY: usize = 1024;

/// Something that changed, as JSON `{"event": "<snake_case name>", ...fields}`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
#[serde(tag = "event", rename_all = "snake_case")]
pub enum Event {
    /// The flight controller appeared on the link, or came back after [`Lost`](Self::Lost):
    /// its heartbeat.
    Connected {
        /// The heartbeat it came back with.
        fc: FcHeartbeat,
    },
    /// No heartbeat from the flight controller within the timeout.
    Lost,
    /// The motors armed (`true`) or disarmed.
    Armed {
        /// Armed now.
        armed: bool,
    },
    /// The control mode or the flight mode changed.
    Mode {
        /// The control mode its commander flies now.
        mode: ControlMode,
        /// What guidance flies now.
        flight_mode: FlightModeReport,
    },
    /// Guidance reads the vehicle on the ground (`true`) or in the air.
    Landed {
        /// On the ground now.
        landed: bool,
    },
    /// The flight controller stopped hearing the companion and its link failsafe flies
    /// (`true`), or it hears it again.
    LinkFailsafe {
        /// The failsafe flies now.
        active: bool,
    },
    /// The flight controller's crash check disarmed the vehicle: it stayed far off its attitude
    /// setpoint, leaning and still, as after a crash, or tipped over while lifting off.
    Crashed,
    /// A mission started, moved to another item, or changed state.
    Mission {
        /// Where it is.
        #[serde(flatten)]
        mission: MissionStatus,
    },
    /// The mission counted a low copter waypoint as reached from over it: the vehicle hovers there,
    /// above its altitude acceptance, after touching ground higher than known, or in rising air.
    ReachedHigh {
        /// The waypoint's item, counted from 0.
        item: u16,
        /// How far over the waypoint it hovers, in m.
        over_m: f32,
    },
    /// Which service commands the flight controller changed.
    Source {
        /// The service that commanded before; `None`: none.
        from: Option<&'static str>,
        /// The service that commands now.
        to: &'static str,
    },
}

/// Where a mission is: [`Event::Mission`], and `GET /status`'s `mission`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
pub struct MissionStatus {
    /// The item flown or last flown, counted from 0, as QGC numbers them.
    pub item: u16,
    /// Items in the plan.
    pub total: u16,
    /// `active`, `paused`, `complete` (flew to the plan's end, holding or landed), or `stopped`
    /// (the ground station took over, or the vehicle disarmed).
    pub state: &'static str,
}

impl From<MissionProgress> for MissionStatus {
    fn from(progress: MissionProgress) -> Self {
        Self {
            item: progress.current,
            total: progress.total,
            state: match progress.state {
                MissionState::Active => "active",
                MissionState::Paused => "paused",
                MissionState::Complete => "complete",
                MissionState::Stopped => "stopped",
            },
        }
    }
}

/// An [`Event`] with its sequence number (from 1) and when it happened (seconds since the
/// pilot started): one line of `--json`, one entry of `GET /events`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct EventRecord {
    /// Its place in the pilot's events, from 1, without gaps.
    pub seq: u64,
    /// Seconds since the pilot started.
    pub time_s: f64,
    /// What happened.
    #[serde(flatten)]
    pub event: Event,
}

/// The latest [`EVENT_LOG_CAPACITY`] events, numbered in order.
///
/// # Examples
///
/// ```
/// use lapwing_pilot::events::{Event, EventLog};
///
/// let mut log = EventLog::default();
/// log.push(Event::Lost, 1.5);
/// log.push(Event::Armed { armed: true }, 2.0);
/// let page = log.since(1);
/// assert_eq!(page.events.len(), 1);
/// assert_eq!((page.next, page.missed), (2, 0));
/// ```
#[derive(Debug, Default)]
pub struct EventLog {
    records: VecDeque<EventRecord>,
    /// The sequence number of the latest event; 0 before any.
    latest: u64,
}

/// What [`EventLog::since`] returns: the body of `GET /events`.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct EventPage {
    /// The events after the asked-for sequence number, oldest first.
    pub events: Vec<EventRecord>,
    /// The sequence number to ask from next: the latest event's.
    pub next: u64,
    /// Events after the asked-for number that are no longer kept.
    pub missed: u64,
}

impl EventLog {
    /// Records `event` at `time_s` seconds since the pilot started, dropping the oldest past
    /// capacity; returns it numbered.
    pub fn push(&mut self, event: Event, time_s: f64) -> EventRecord {
        self.latest += 1;
        let record = EventRecord {
            seq: self.latest,
            time_s,
            event,
        };
        if self.records.len() == EVENT_LOG_CAPACITY {
            self.records.pop_front();
        }
        self.records.push_back(record);
        record
    }

    /// The events numbered after `seq` (0: from the first), with how many of them are gone.
    pub fn since(&self, seq: u64) -> EventPage {
        let oldest = self.records.front().map_or(self.latest + 1, |r| r.seq);
        EventPage {
            events: self
                .records
                .iter()
                .filter(|r| r.seq > seq)
                .copied()
                .collect(),
            next: self.latest,
            missed: oldest.saturating_sub(seq.saturating_add(1)),
        }
    }
}
