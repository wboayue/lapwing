use std::io;

use assert2::check;
use lapwing_link::{Control, ParamRequest};
use lapwing_mavlink::testing::MockConnection;
use mavlink::Message;
use mavlink::error::ParserError;

use super::*;
use crate::test_support::{GCS, heartbeat, param, request_list};

/// A pump serving `gcs` with the default bridge.
fn pump(gcs: &MockConnection) -> Pump {
    Pump::new(Box::new(gcs.clone()), BridgeConfig::default())
}

/// One pass at `now`, returning its activity and the uplinks it handed over.
fn step(pump: &mut Pump) -> (Activity, Vec<Uplink>) {
    let mut to_fc = Vec::new();
    let activity = pump.step(Instant::now(), &mut to_fc);
    (activity, to_fc)
}

#[test]
fn moves_messages_both_ways_as_the_flight_controller() {
    let gcs = MockConnection::default();
    let mut pump = pump(&gcs);

    pump.on_downlink(&heartbeat(false), Instant::now());
    pump.on_downlink(&Downlink::Param(param("A", 1.0, 0, 1)), Instant::now());
    let (_, to_fc) = step(&mut pump);

    let sent = gcs.sent();
    let config = BridgeConfig::default();
    check!(
        sent.iter()
            .all(|(h, _)| (h.system_id, h.component_id) == (config.system_id, config.component_id)),
        "sent as the flight controller"
    );
    let names: Vec<_> = sent.iter().map(|(_, msg)| msg.message_name()).collect();
    check!(names == ["PARAM_VALUE", "HEARTBEAT"]);
    check!(
        to_fc == [Uplink::Param(ParamRequest::List)],
        "listing on appearing"
    );
    check!(!pump.gcs_connected(Instant::now()));

    gcs.push_received(GCS, request_list());
    let (activity, to_fc) = step(&mut pump);

    check!(activity.mavlink == 1);
    check!(pump.gcs_connected(Instant::now()));
    check!(
        to_fc
            == [
                Uplink::Param(ParamRequest::List),
                // The ground station is alive now, so the link heartbeat starts.
                Uplink::Control(Control::Heartbeat),
            ]
    );
}

#[test]
fn forwards_flight_controller_state_as_mavlink() {
    let gcs = MockConnection::default();
    let mut pump = pump(&gcs);

    pump.on_downlink(&heartbeat(false), Instant::now());
    pump.on_downlink(
        &Downlink::State(lapwing_link::lapwing::VehicleState {
            roll_rad: 10_f32.to_radians(),
            ..Default::default()
        }),
        Instant::now(),
    );
    step(&mut pump);

    let attitude = gcs.sent().into_iter().find_map(|(_, msg)| match msg {
        MavMessage::ATTITUDE(data) => Some(data),
        _ => None,
    });
    check!(attitude.map(|a| a.roll) == Some(10_f32.to_radians()));
}

/// How a row sets up the pass.
enum Setup {
    /// The ground station's `try_recv` fails with this, then a param listing request arrives.
    GcsErrorThenRequest(fn() -> MessageReadError),
    /// The flight controller appears, so the pump sends a heartbeat; every send fails.
    FailingSends,
}

#[test]
fn applies_the_error_policy() {
    // (case, setup, expected activity, ground-station results left unread)
    let cases = [
        (
            "MAVLink that doesn't parse is skipped; the next is read",
            Setup::GcsErrorThenRequest(|| {
                MessageReadError::Parse(ParserError::UnknownMessage { id: 9999 })
            }),
            Activity {
                mavlink: 1,
                dropped: 1,
                ..Activity::default()
            },
            0,
        ),
        (
            "ground-station receive error ends its reads for the pass",
            Setup::GcsErrorThenRequest(|| {
                MessageReadError::Io(io::Error::from(io::ErrorKind::ConnectionReset))
            }),
            Activity {
                failures: 1,
                ..Activity::default()
            },
            1,
        ),
        (
            "failed sends are dropped; the pass continues",
            Setup::FailingSends,
            Activity {
                failures: 1,
                ..Activity::default()
            },
            0,
        ),
    ];
    for (case, setup, expected, unread) in cases {
        let gcs = match setup {
            Setup::FailingSends => MockConnection::failing(),
            Setup::GcsErrorThenRequest(_) => MockConnection::default(),
        };
        let mut pump = pump(&gcs);
        match setup {
            Setup::GcsErrorThenRequest(error) => {
                gcs.push_error(error());
                gcs.push_received(GCS, request_list());
            }
            Setup::FailingSends => pump.on_downlink(&heartbeat(false), Instant::now()),
        }

        check!(step(&mut pump).0 == expected, "{case}");
        check!(gcs.pending() == unread, "{case}");
    }
}

#[test]
fn reads_at_most_a_bounded_batch_per_pass() {
    let gcs = MockConnection::default();
    let mut pump = pump(&gcs);
    for _ in 0..MAX_READS_PER_PASS + 6 {
        gcs.push_received(GCS, request_list());
    }

    let (first, _) = step(&mut pump);
    let (second, _) = step(&mut pump);

    check!(first.mavlink == MAX_READS_PER_PASS);
    check!(second.mavlink == 6);
}

#[test]
fn forwards_the_ground_stations_joystick_as_commands() {
    let gcs = MockConnection::default();
    let mut pump = pump(&gcs);
    pump.on_downlink(&heartbeat(false), Instant::now());
    step(&mut pump);

    gcs.push_received(
        GCS,
        MavMessage::MANUAL_CONTROL(mavlink::common::MANUAL_CONTROL_DATA {
            target: 1,
            x: 0,
            y: 500,
            z: 600,
            r: 0,
            ..Default::default()
        }),
    );
    let (_, to_fc) = step(&mut pump);

    let commands: Vec<_> = to_fc
        .into_iter()
        .filter_map(|u| match u {
            Uplink::Control(Control::Command(c)) => Some(c.input),
            _ => None,
        })
        .collect();
    // The default throttle is a climb rate: z 600 is a fifth of the way up from center.
    let [lapwing_link::lapwing::ControlInput::AltitudeHold(sticks)] = commands[..] else {
        panic!("expected one altitude hold, got {commands:?}");
    };
    check!(sticks.roll == 0.5);
    check!((sticks.climb - 0.2).abs() < 1e-6);
}

/// A diagnostics request from the HTTP side reaches the flight controller, and its reply
/// comes back to the asker; with no flight controller the asker hears so at once.
#[test]
fn carries_a_diagnostics_request_and_its_reply() {
    use std::sync::mpsc;

    use lapwing_link::diagnostics::{DiagnosticsReply, DiagnosticsRequest, RebootReply};

    use crate::diagnostics::{DiagnosticsCall, DiagnosticsError};

    let (calls_tx, calls) = mpsc::channel();
    let mut pump = pump(&MockConnection::default()).with_diagnostics(calls);
    let reboot = DiagnosticsRequest::Reboot {
        to_bootloader: false,
    };
    let call = |request| {
        let (answer, answered) = mpsc::sync_channel(1);
        calls_tx
            .send(DiagnosticsCall { request, answer })
            .expect("pump listens");
        answered
    };

    let answered = call(reboot);
    step(&mut pump);
    check!(answered.try_recv() == Ok(Err(DiagnosticsError::NoFlightController)));

    pump.on_downlink(&heartbeat(false), Instant::now());
    let answered = call(reboot);
    let (_, to_fc) = step(&mut pump);
    check!(to_fc.contains(&Uplink::Diagnostics(reboot)));
    check!(answered.try_recv().is_err(), "waiting for the reply");

    let busy = call(DiagnosticsRequest::Health);
    step(&mut pump);
    check!(busy.try_recv() == Ok(Err(DiagnosticsError::Busy)));

    let reply = DiagnosticsReply::Reboot(RebootReply::Unsupported);
    pump.on_downlink(&Downlink::Diagnostics(reply.clone()), Instant::now());
    step(&mut pump);
    check!(answered.try_recv() == Ok(Ok(reply)));
}

/// An autotune start goes to the flight controller and its report comes back to the asker;
/// with no flight controller, or another start in flight, the asker hears so at once; with no
/// report within the bridge's timeout, it hears that.
#[test]
fn carries_an_autotune_request_and_its_answer() {
    use std::sync::mpsc;

    use lapwing_link::autotune::{AutotuneProgress, AutotuneReport, AutotuneRequest};
    use lapwing_link::lapwing::tuning::autotune::AutotuneStatus;

    use crate::autotune_calls::{AutotuneCall, AutotuneCallError};

    let (calls_tx, calls) = mpsc::channel();
    let mut pump = pump(&MockConnection::default()).with_autotune(calls);
    let call = |request| {
        let (answer, answered) = mpsc::sync_channel(1);
        calls_tx
            .send(AutotuneCall { request, answer })
            .expect("pump listens");
        answered
    };
    let start = Instant::now();
    let mut to_fc = Vec::new();

    let answered = call(AutotuneRequest::Start);
    pump.step(start, &mut to_fc);
    check!(answered.try_recv() == Ok(Err(AutotuneCallError::NoFlightController)));

    pump.on_downlink(&heartbeat(true), start);
    let answered = call(AutotuneRequest::Start);
    pump.step(start, &mut to_fc);
    check!(to_fc.contains(&Uplink::Autotune(AutotuneRequest::Start)));
    check!(answered.try_recv().is_err(), "waiting for the report");

    let busy = call(AutotuneRequest::Stop);
    pump.step(start, &mut to_fc);
    check!(busy.try_recv() == Ok(Err(AutotuneCallError::Busy)));

    let report = AutotuneReport::new(
        AutotuneProgress::Started,
        AutotuneStatus::Settling { stage: 0 },
        9,
    );
    pump.on_downlink(&Downlink::Autotune(report), start);
    pump.step(start, &mut to_fc);
    check!(answered.try_recv() == Ok(Ok(AutotuneProgress::Started)));

    // No report: the bridge's 2 s timeout, while the flight controller is still alive (3 s).
    let timeout = BridgeConfig::default().diagnostics_timeout;
    let unanswered = call(AutotuneRequest::Stop);
    pump.step(start, &mut to_fc);
    pump.step(start + timeout, &mut to_fc);
    check!(unanswered.try_recv() == Ok(Err(AutotuneCallError::Timeout(timeout))));
}

/// An answer with no asker (a pump without the HTTP side) is dropped.
#[test]
fn drops_a_diagnostics_answer_nobody_waits_for() {
    let mut pump = pump(&MockConnection::default());
    pump.out.diagnostics.push(Ok(
        lapwing_link::diagnostics::DiagnosticsReply::CrashReport(None),
    ));
    step(&mut pump);
    check!(pump.out.diagnostics.is_empty());
}

#[test]
fn takes_a_mission_upload_and_reads_it_back() {
    use lapwing_mavlink::mission::MissionItem;
    use mavlink::common::*;

    let gcs = MockConnection::default();
    // A plan of the host's, holding a land start before the upload replaces it.
    let mut plan = crate::MissionList::default();
    crate::Missions::replace(&mut plan, vec![MissionItem::LandStart]).unwrap();
    let mut pump = pump(&gcs).with_missions(Box::new(plan));
    gcs.push_received(
        GCS,
        MavMessage::MISSION_REQUEST_LIST(MISSION_REQUEST_LIST_DATA {
            target_system: 1,
            target_component: 1,
            mission_type: MavMissionType::MAV_MISSION_TYPE_MISSION,
        }),
    );
    step(&mut pump);
    let Some((_, MavMessage::MISSION_COUNT(held))) = gcs.sent().pop() else {
        panic!("expected a count");
    };
    check!(held.count == 1, "the host's plan");
    let sent_before = gcs.sent().len();
    let rtl = MissionItem::ReturnToLaunch.to_mavlink(0);
    let (system, component) = (1, 1);
    let mission = MavMissionType::MAV_MISSION_TYPE_MISSION;

    gcs.push_received(
        GCS,
        MavMessage::MISSION_COUNT(MISSION_COUNT_DATA {
            count: 1,
            target_system: system,
            target_component: component,
            mission_type: mission,
            opaque_id: 0,
        }),
    );
    step(&mut pump);
    gcs.push_received(
        GCS,
        MavMessage::MISSION_ITEM_INT(MISSION_ITEM_INT_DATA {
            target_system: system,
            target_component: component,
            ..rtl
        }),
    );
    step(&mut pump);
    gcs.push_received(
        GCS,
        MavMessage::MISSION_REQUEST_LIST(MISSION_REQUEST_LIST_DATA {
            target_system: system,
            target_component: component,
            mission_type: mission,
        }),
    );
    gcs.push_received(
        GCS,
        MavMessage::MISSION_REQUEST_INT(MISSION_REQUEST_INT_DATA {
            seq: 0,
            target_system: system,
            target_component: component,
            mission_type: mission,
        }),
    );
    step(&mut pump);

    let sent: Vec<_> = gcs.sent()[sent_before..]
        .iter()
        .map(|(_, msg)| msg.clone())
        .collect();
    let names: Vec<_> = sent.iter().map(|msg| msg.message_name()).collect();
    check!(
        names
            == [
                "MISSION_REQUEST_INT",
                "MISSION_ACK",
                "MISSION_COUNT",
                "MISSION_ITEM_INT"
            ]
    );
    let MavMessage::MISSION_ACK(ack) = &sent[1] else {
        unreachable!()
    };
    check!(ack.mavtype == MavMissionResult::MAV_MISSION_ACCEPTED);
    let MavMessage::MISSION_ITEM_INT(item) = &sent[3] else {
        unreachable!()
    };
    check!(MissionItem::from_mavlink(item) == Ok(MissionItem::ReturnToLaunch));
}

#[test]
fn a_pump_can_move_to_another_thread() {
    fn send<T: Send>() {}
    send::<Pump>();
}

#[test]
fn serves_the_metadata_a_listing_rebuilt() {
    use crate::http::ServedFiles;
    use crate::metadata::{MetadataFiles, MetadataService, copter_params};
    use crate::test_support::param_with_default;

    let gcs = MockConnection::default();
    let metadata =
        MetadataService::new("http://127.0.0.1:14580", Duration::from_secs(1)).expect("short URI");
    let served = ServedFiles::new(metadata.files().served());
    let mut pump = pump(&gcs).with_metadata(metadata, served.clone());

    pump.on_downlink(&heartbeat(false), Instant::now());
    let gain = param_with_default("STAB_RATE_RLL_P", 0.3, 0.15, 0, 1);
    pump.on_downlink(&Downlink::Param(gain), Instant::now());
    step(&mut pump);

    let defaults = [("STAB_RATE_RLL_P".to_owned(), 0.15)].into_iter().collect();
    let rebuilt = MetadataFiles::build("http://127.0.0.1:14580", copter_params(), &defaults)
        .expect("short URI");
    for (path, body) in rebuilt.served() {
        check!(served.get(&path) == Some(body), "{path}");
    }
}

/// An answer still waiting to go out goes to the call it answers, not to one taken since.
#[test]
fn answers_a_settled_param_call_before_taking_the_next() {
    use std::sync::mpsc;

    use crate::param_calls::{ParamCallError, ParamReply, QueuedParamCall, SetCall};

    let (calls_tx, calls) = mpsc::channel();
    let mut pump = pump(&MockConnection::default()).with_params(calls);
    let call = || {
        let (answer, answered) = mpsc::sync_channel(1);
        let set = SetCall::parse("", br#"{"A": 1}"#).expect("valid");
        let request = ParamCall::Set(set);
        calls_tx
            .send(QueuedParamCall { request, answer })
            .expect("pump listens");
        answered
    };

    let refused = call();
    step(&mut pump);
    check!(refused.try_recv() == Ok(Err(ParamCallError::NoFlightController)));

    pump.on_downlink(&heartbeat(false), Instant::now());
    let first = call();
    step(&mut pump);
    check!(first.try_recv().is_err(), "waiting for the echo");
    pump.on_downlink(&Downlink::Param(param("A", 1.0, 0, 1)), Instant::now());
    let second = call();
    step(&mut pump);
    check!(matches!(first.try_recv(), Ok(Ok(ParamReply::Set(_)))));
    check!(second.try_recv().is_err(), "still waiting for its own echo");
}

/// A param answer with no asker is dropped.
#[test]
fn drops_a_param_answer_nobody_waits_for() {
    let mut pump = pump(&MockConnection::default());
    let error = crate::param_calls::ParamCallError::Busy;
    pump.out.params.push(Err(error));
    step(&mut pump);
    check!(pump.out.params.is_empty());
}
