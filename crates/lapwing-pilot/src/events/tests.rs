use assert2::check;

use super::*;

#[test]
fn pages_events_after_a_sequence_number() {
    let mut log = EventLog::default();
    let empty = EventPage {
        events: vec![],
        next: 0,
        missed: 0,
    };
    check!(log.since(0) == empty);
    let first = log.push(Event::Lost, 1.0);
    let second = log.push(Event::Armed { armed: true }, 2.0);
    check!((first.seq, second.seq) == (1, 2));

    // (since, expected events)
    let cases = [
        (0, vec![first, second]),
        (1, vec![second]),
        (2, vec![]),
        (7, vec![]),
    ];
    for (since, events) in cases {
        let page = log.since(since);
        check!(page.events == events, "since {since}");
        check!((page.next, page.missed) == (2, 0), "since {since}");
    }
}

#[test]
fn drops_the_oldest_past_capacity_and_counts_them_missed() {
    let mut log = EventLog::default();
    let total = EVENT_LOG_CAPACITY as u64 + 5;
    for _ in 0..total {
        log.push(Event::Lost, 0.0);
    }

    let page = log.since(0);
    check!(page.events.len() == EVENT_LOG_CAPACITY);
    check!(page.events.first().map(|r| r.seq) == Some(6));
    check!((page.next, page.missed) == (total, 5));
    check!(log.since(3).missed == 2);
    check!(log.since(5).missed == 0);
}

#[test]
fn serializes_as_one_flat_object_per_event() {
    let mut log = EventLog::default();
    // (event, its record as JSON)
    let cases = [
        (Event::Lost, r#"{"seq":1,"time_s":1.5,"event":"lost"}"#),
        (
            Event::Armed { armed: true },
            r#"{"seq":2,"time_s":1.5,"event":"armed","armed":true}"#,
        ),
        (
            Event::LinkFailsafe { active: false },
            r#"{"seq":3,"time_s":1.5,"event":"link_failsafe","active":false}"#,
        ),
        (
            Event::Source {
                from: None,
                to: "gcs",
            },
            r#"{"seq":4,"time_s":1.5,"event":"source","from":null,"to":"gcs"}"#,
        ),
        (
            Event::Mission {
                mission: MissionStatus {
                    item: 2,
                    total: 5,
                    state: "paused",
                },
            },
            r#"{"seq":5,"time_s":1.5,"event":"mission","item":2,"total":5,"state":"paused"}"#,
        ),
        (
            Event::Crashed,
            r#"{"seq":6,"time_s":1.5,"event":"crashed"}"#,
        ),
        (
            Event::ReachedHigh {
                item: 3,
                over_m: 1.5,
            },
            r#"{"seq":7,"time_s":1.5,"event":"reached_high","item":3,"over_m":1.5}"#,
        ),
    ];
    for (event, json) in cases {
        let record = log.push(event, 1.5);
        check!(serde_json::to_string(&record).expect("serializes") == json);
    }
}

#[test]
fn names_each_mission_state() {
    // (state, its name)
    let cases = [
        (MissionState::Active, "active"),
        (MissionState::Paused, "paused"),
        (MissionState::Complete, "complete"),
        (MissionState::Stopped, "stopped"),
    ];
    for (state, name) in cases {
        let progress = MissionProgress {
            current: 3,
            total: 4,
            state,
        };
        let status = MissionStatus::from(progress);
        check!(
            status
                == MissionStatus {
                    item: 3,
                    total: 4,
                    state: name
                }
        );
    }
}
