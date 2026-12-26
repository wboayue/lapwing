use std::time::{Duration, Instant};

use assert2::check;
use lapwing_link::lapwing::{FlightMode, ModeRefusal};

use super::*;

const TIMEOUT: Duration = Duration::from_secs(3);

fn disarmed() -> FcHeartbeat {
    FcHeartbeat {
        armed: false,
        mode: ControlMode::Attitude,
        flight_mode: FlightModeReport::default(),
        link_ok: true,
        landed: None,
        crashed: false,
        home: Home::default(),
    }
}

#[test]
fn reports_each_change_between_heartbeats() {
    let base = disarmed();
    let refused = FlightModeReport {
        mode: FlightMode::Copter,
        refusal: Some(ModeRefusal::Unsupported),
    };
    // (case, next heartbeat, expected events)
    let cases = [
        ("nothing changed", base, vec![]),
        (
            "armed",
            FcHeartbeat {
                armed: true,
                ..base
            },
            vec![Event::Armed { armed: true }],
        ),
        (
            "control mode",
            FcHeartbeat {
                mode: ControlMode::Waypoint,
                ..base
            },
            vec![Event::Mode {
                mode: ControlMode::Waypoint,
                flight_mode: FlightModeReport::default(),
            }],
        ),
        (
            "flight mode refusal",
            FcHeartbeat {
                flight_mode: refused,
                ..base
            },
            vec![Event::Mode {
                mode: ControlMode::Attitude,
                flight_mode: refused,
            }],
        ),
        (
            "landed read",
            FcHeartbeat {
                landed: Some(true),
                ..base
            },
            vec![Event::Landed { landed: true }],
        ),
        (
            "link failsafe",
            FcHeartbeat {
                link_ok: false,
                ..base
            },
            vec![Event::LinkFailsafe { active: true }],
        ),
        (
            "crash disarm",
            FcHeartbeat {
                crashed: true,
                ..base
            },
            vec![Event::Crashed],
        ),
        (
            "home moved: no event",
            FcHeartbeat {
                home: Home {
                    position_m: Some([1.0, 2.0].into()),
                    altitude_m: Some(3.0),
                },
                ..base
            },
            vec![],
        ),
        (
            "two at once, in field order",
            FcHeartbeat {
                armed: true,
                link_ok: false,
                ..base
            },
            vec![
                Event::Armed { armed: true },
                Event::LinkFailsafe { active: true },
            ],
        ),
    ];
    for (case, next, expected) in cases {
        let mut fc = FcTracker::new(TIMEOUT);
        let mut events = Vec::new();
        let now = Instant::now();
        fc.on_heartbeat(base, now, &mut events);
        events.clear();
        fc.on_heartbeat(next, now, &mut events);
        check!(events == expected, "{case}");
        check!(fc.heartbeat() == Some(next), "{case}");
    }
}

/// A crash clearing (the vehicle armed again) is no event: the arm is.
#[test]
fn a_crash_clearing_is_no_event() {
    let mut fc = FcTracker::new(TIMEOUT);
    let mut events = Vec::new();
    let now = Instant::now();
    let crashed = FcHeartbeat {
        crashed: true,
        ..disarmed()
    };
    fc.on_heartbeat(crashed, now, &mut events);
    events.clear();
    fc.on_heartbeat(crashed, now, &mut events);
    fc.on_heartbeat(disarmed(), now, &mut events);
    check!(events.is_empty());
}

#[test]
fn landed_going_unknown_is_no_event() {
    let mut fc = FcTracker::new(TIMEOUT);
    let mut events = Vec::new();
    let now = Instant::now();
    let landed = FcHeartbeat {
        landed: Some(true),
        ..disarmed()
    };
    fc.on_heartbeat(landed, now, &mut events);
    events.clear();

    fc.on_heartbeat(disarmed(), now, &mut events);

    check!(events.is_empty());
}

#[test]
fn connects_loses_and_reconnects_on_the_timeout() {
    let mut fc = FcTracker::new(TIMEOUT);
    let mut events = Vec::new();
    let t0 = Instant::now();

    fc.on_heartbeat(disarmed(), t0, &mut events);
    fc.poll(t0 + TIMEOUT - Duration::from_millis(1), &mut events);
    check!(events == [Event::Connected { fc: disarmed() }]);
    check!(fc.heartbeat().is_some(), "still within the timeout");

    events.clear();
    fc.poll(t0 + TIMEOUT, &mut events);
    fc.poll(t0 + TIMEOUT * 2, &mut events);
    check!(events == [Event::Lost], "lost once");
    check!(fc.heartbeat().is_none());

    // Back armed: the whole heartbeat in the connected event, no armed event beside it.
    events.clear();
    let armed = FcHeartbeat {
        armed: true,
        ..disarmed()
    };
    fc.on_heartbeat(armed, t0 + TIMEOUT * 3, &mut events);
    check!(events == [Event::Connected { fc: armed }]);
}

#[test]
fn an_overdue_heartbeat_reads_as_lost_then_connected() {
    let mut fc = FcTracker::new(TIMEOUT);
    let mut events = Vec::new();
    let t0 = Instant::now();
    fc.on_heartbeat(disarmed(), t0, &mut events);
    events.clear();

    fc.on_heartbeat(disarmed(), t0 + TIMEOUT, &mut events);

    check!(events == [Event::Lost, Event::Connected { fc: disarmed() }]);
}

#[test]
fn only_a_heartbeat_reads_as_one() {
    let status = Downlink::Status("hi".try_into().expect("short text"));
    check!(FcHeartbeat::from_downlink(&status).is_none());
    let heartbeat = Downlink::Heartbeat {
        armed: true,
        mode: ControlMode::Attitude,
        flight_mode: FlightModeReport::default(),
        link_ok: false,
        landed: Some(false),
        crashed: false,
        home: Home::default(),
    };
    let expected = FcHeartbeat {
        armed: true,
        link_ok: false,
        landed: Some(false),
        ..disarmed()
    };
    check!(FcHeartbeat::from_downlink(&heartbeat) == Some(expected));
}
