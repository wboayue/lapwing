//! What the pilot knows of the flight controller, from its link heartbeat: see [`FcTracker`].

use std::time::{Duration, Instant};

use lapwing_link::Downlink;
use lapwing_link::lapwing::home::Home;
use lapwing_link::lapwing::{ControlMode, FlightModeReport};
use serde::Serialize;

use crate::events::Event;

#[cfg(test)]
mod tests;

/// How long after its last heartbeat the flight controller counts as gone: the bridge's
/// `fc_timeout`, so the pilot and the ground station see the link drop together.
pub const DEFAULT_FC_TIMEOUT: Duration = Duration::from_secs(3);

/// How often a source commanding the vehicle (a mission, an arm held) sends the flight
/// controller its control and a link heartbeat: 10 Hz, as the bridge forwards a ground
/// station's setpoints, well inside the link's staleness timeout.
pub const CONTROL_INTERVAL: Duration = Duration::from_millis(100);

/// How long a source that asks the flight controller to arm waits for its heartbeat to show the
/// vehicle armed before it gives up: long enough for a few link heartbeats (each 0.5 s at most
/// apart) and the arm itself.
pub const ARM_TIMEOUT: Duration = Duration::from_secs(5);

/// The flight controller's latest `Downlink::Heartbeat`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct FcHeartbeat {
    /// Motors armed.
    pub armed: bool,
    /// The control mode its commander flies.
    pub mode: ControlMode,
    /// What guidance flies, and why a requested regime isn't flown.
    pub flight_mode: FlightModeReport,
    /// The flight controller hears the companion; `false` while its link failsafe flies.
    pub link_ok: bool,
    /// Guidance reads the vehicle on the ground; `None` when it reads no ground, or disarmed.
    pub landed: Option<bool>,
    /// The flight controller disarmed the vehicle on a crash, and it hasn't armed since.
    pub crashed: bool,
    /// Home, local north/east and up (meters), once known.
    pub home: Home,
}

impl FcHeartbeat {
    /// The heartbeat `msg` carries, if it is one.
    pub fn from_downlink(msg: &Downlink) -> Option<Self> {
        let Downlink::Heartbeat {
            armed,
            mode,
            flight_mode,
            link_ok,
            landed,
            crashed,
            home,
        } = *msg
        else {
            return None;
        };
        Some(Self {
            armed,
            mode,
            flight_mode,
            link_ok,
            landed,
            crashed,
            home,
        })
    }
}

/// Tracks whether the flight controller is on the link (a heartbeat within `timeout`) and turns
/// changes between its heartbeats into [`Event`]s: connected (with the heartbeat) when it first
/// appears or comes back, lost on the timeout, and, while connected, armed, mode, landed, and
/// link failsafe each when it changes, and a crash disarm when it starts.
///
/// # Examples
///
/// ```
/// use std::time::{Duration, Instant};
///
/// use lapwing_pilot::events::Event;
/// use lapwing_pilot::fc::{FcHeartbeat, FcTracker};
/// use lapwing_link::lapwing::ControlMode;
///
/// let mut fc = FcTracker::new(Duration::from_secs(3));
/// let heartbeat = FcHeartbeat {
///     armed: false,
///     mode: ControlMode::Attitude,
///     flight_mode: Default::default(),
///     link_ok: true,
///     landed: None,
///     crashed: false,
///     home: Default::default(),
/// };
/// let mut events = Vec::new();
/// let t0 = Instant::now();
/// fc.on_heartbeat(heartbeat, t0, &mut events);
/// fc.on_heartbeat(FcHeartbeat { armed: true, ..heartbeat }, t0, &mut events);
/// fc.poll(t0 + Duration::from_secs(4), &mut events);
/// assert_eq!(events.len(), 3); // connected, armed, lost
/// assert!(fc.heartbeat().is_none());
/// ```
#[derive(Debug)]
pub struct FcTracker {
    timeout: Duration,
    /// The latest heartbeat and when it came, while the flight controller counts as connected.
    latest: Option<(FcHeartbeat, Instant)>,
}

impl FcTracker {
    /// A tracker counting the flight controller gone `timeout` after its last heartbeat.
    pub fn new(timeout: Duration) -> Self {
        Self {
            timeout,
            latest: None,
        }
    }

    /// Takes a heartbeat received at `now`, appending what changed to `events`.
    pub fn on_heartbeat(&mut self, heartbeat: FcHeartbeat, now: Instant, events: &mut Vec<Event>) {
        self.poll(now, events);
        match self.latest {
            None => events.push(Event::Connected { fc: heartbeat }),
            Some((previous, _)) => changes(&previous, &heartbeat, events),
        }
        self.latest = Some((heartbeat, now));
    }

    /// Appends [`Event::Lost`] if the flight controller's heartbeat is overdue at `now`.
    pub fn poll(&mut self, now: Instant, events: &mut Vec<Event>) {
        if let Some((_, seen)) = self.latest
            && now.saturating_duration_since(seen) >= self.timeout
        {
            self.latest = None;
            events.push(Event::Lost);
        }
    }

    /// The latest heartbeat, while the flight controller counts as connected (as of the last
    /// [`poll`](Self::poll) or heartbeat).
    pub fn heartbeat(&self) -> Option<FcHeartbeat> {
        self.latest.map(|(heartbeat, _)| heartbeat)
    }
}

/// Appends an event for each field that differs from `previous` to `next`.
fn changes(previous: &FcHeartbeat, next: &FcHeartbeat, events: &mut Vec<Event>) {
    if next.armed != previous.armed {
        events.push(Event::Armed { armed: next.armed });
    }
    if (next.mode, next.flight_mode) != (previous.mode, previous.flight_mode) {
        events.push(Event::Mode {
            mode: next.mode,
            flight_mode: next.flight_mode,
        });
    }
    if let Some(landed) = next.landed
        && next.landed != previous.landed
    {
        events.push(Event::Landed { landed });
    }
    if next.link_ok != previous.link_ok {
        events.push(Event::LinkFailsafe {
            active: !next.link_ok,
        });
    }
    if next.crashed && !previous.crashed {
        events.push(Event::Crashed);
    }
}
