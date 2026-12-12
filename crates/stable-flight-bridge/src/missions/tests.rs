use std::sync::{Arc, Mutex};

use assert2::check;
use mavlink::Message;
use stable_flight_mavlink::mission::{Altitude, AltitudeFrame, GlobalPoint};

use super::*;
use crate::test_support::GCS;

const MISSION: MavMissionType = MavMissionType::MAV_MISSION_TYPE_MISSION;
const FENCE: MavMissionType = MavMissionType::MAV_MISSION_TYPE_FENCE;

/// A plan the test reads while the service holds it, refusing changes while `busy`.
#[derive(Debug, Default, Clone)]
struct Plan {
    items: Arc<Mutex<Vec<MissionItem>>>,
    busy: Arc<Mutex<bool>>,
}

impl Missions for Plan {
    fn replace(&mut self, items: Vec<MissionItem>) -> Result<(), MissionBusy> {
        if *self.busy.lock().unwrap() {
            return Err(MissionBusy);
        }
        *self.items.lock().unwrap() = items;
        Ok(())
    }

    fn items(&self) -> Vec<MissionItem> {
        self.items.lock().unwrap().clone()
    }
}

fn service(plan: &Plan) -> MissionService {
    MissionService::new(Box::new(plan.clone()))
}

/// Waypoint `n`: 1e-5° north of the last, 10 m above home.
fn waypoint(n: u16) -> MissionItem {
    MissionItem::Waypoint {
        at: GlobalPoint {
            latitude_deg: 34.0 + f64::from(n) * 1e-5,
            longitude_deg: -120.0,
        },
        altitude: Altitude {
            up_m: 10.0,
            frame: AltitudeFrame::AboveHome,
        },
        hold_s: 0.0,
        acceptance_radius_m: None,
        heading_deg: None,
    }
}

fn count(count: u16, mission_type: MavMissionType) -> MISSION_COUNT_DATA {
    MISSION_COUNT_DATA {
        count,
        target_system: 1,
        target_component: 1,
        mission_type,
        opaque_id: 0,
    }
}

/// `item` as the ground station sends it, number `seq`.
fn sent(item: MissionItem, seq: u16) -> MISSION_ITEM_INT_DATA {
    MISSION_ITEM_INT_DATA {
        target_system: 1,
        target_component: 1,
        ..item.to_mavlink(seq)
    }
}

fn request(seq: u16) -> MISSION_REQUEST_INT_DATA {
    MISSION_REQUEST_INT_DATA {
        seq,
        target_system: 1,
        target_component: 1,
        mission_type: MISSION,
    }
}

fn list(mission_type: MavMissionType) -> MISSION_REQUEST_LIST_DATA {
    MISSION_REQUEST_LIST_DATA {
        target_system: 1,
        target_component: 1,
        mission_type,
    }
}

fn clear(mission_type: MavMissionType) -> MISSION_CLEAR_ALL_DATA {
    MISSION_CLEAR_ALL_DATA {
        target_system: 1,
        target_component: 1,
        mission_type,
    }
}

/// The sequence number of each `MISSION_REQUEST_INT` in `out`, draining it.
fn requested(out: &mut Outbox) -> Vec<u16> {
    out.to_gcs
        .drain(..)
        .map(|msg| match msg {
            MavMessage::MISSION_REQUEST_INT(r) => r.seq,
            other => panic!("expected a request, got {}", other.message_name()),
        })
        .collect()
}

/// The one `MISSION_ACK` in `out`, draining it.
fn acked(out: &mut Outbox) -> MISSION_ACK_DATA {
    let sent = std::mem::take(&mut out.to_gcs);
    let [MavMessage::MISSION_ACK(ack)] = sent.as_slice() else {
        panic!("expected one ack, got {sent:?}");
    };
    check!((ack.target_system, ack.target_component) == (GCS.system_id, GCS.component_id));
    ack.clone()
}

/// Uploads `items` to `service` at `now`, the ground station answering every request.
fn upload(service: &mut MissionService, items: &[MissionItem], now: Instant) -> MISSION_ACK_DATA {
    let mut out = Outbox::default();
    let total = u16::try_from(items.len()).unwrap();
    service.on_count(&GCS, &count(total, MISSION), now, &mut out);
    for (seq, item) in (0..).zip(items) {
        check!(requested(&mut out) == [seq]);
        service.on_item(&GCS, &sent(*item, seq), now, &mut out);
    }
    acked(&mut out)
}

#[test]
fn takes_an_upload_item_by_item_and_acks_it() {
    let plan = Plan::default();
    let mut service = service(&plan);
    let items = [waypoint(0), MissionItem::ReturnToLaunch, waypoint(2)];

    let ack = upload(&mut service, &items, Instant::now());

    check!(ack.mavtype == MavMissionResult::MAV_MISSION_ACCEPTED);
    check!(ack.mission_type == MISSION);
    check!(*plan.items.lock().unwrap() == items);
}

#[test]
fn reads_the_plan_back_as_it_was_at_the_count() {
    let plan = Plan::default();
    *plan.items.lock().unwrap() = vec![waypoint(0), MissionItem::ReturnToLaunch];
    let mut service = service(&plan);
    let mut out = Outbox::default();

    service.on_request_list(&GCS, &list(MISSION), &mut out);
    let [MavMessage::MISSION_COUNT(listed)] = out.to_gcs.as_slice() else {
        panic!("expected a count, got {:?}", out.to_gcs);
    };
    check!(listed.count == 2);
    check!((listed.target_system, listed.target_component) == (GCS.system_id, GCS.component_id));
    out.to_gcs.clear();

    // A plan changed mid-read doesn't change what is read.
    plan.items.lock().unwrap().clear();
    for seq in [0, 1, 1] {
        service.on_request(&GCS, &request(seq), &mut out);
        let [MavMessage::MISSION_ITEM_INT(item)] = out.to_gcs.as_slice() else {
            panic!("expected item {seq}, got {:?}", out.to_gcs);
        };
        check!(item.seq == seq);
        check!((item.target_system, item.target_component) == (GCS.system_id, GCS.component_id));
        let expected = [waypoint(0), MissionItem::ReturnToLaunch][usize::from(seq)];
        check!(MissionItem::from_mavlink(item) == Ok(expected));
        out.to_gcs.clear();
    }

    service.on_request(&GCS, &request(2), &mut out);
    check!(acked(&mut out).mavtype == MavMissionResult::MAV_MISSION_INVALID_SEQUENCE);

    // A fence ack doesn't end the mission read; the mission's does.
    service.on_ack(&MISSION_ACK_DATA {
        mission_type: FENCE,
        ..Default::default()
    });
    service.on_request(&GCS, &request(0), &mut out);
    check!(matches!(
        out.to_gcs.as_slice(),
        [MavMessage::MISSION_ITEM_INT(_)]
    ));
    out.to_gcs.clear();
    service.on_ack(&MISSION_ACK_DATA {
        mission_type: MISSION,
        ..Default::default()
    });
    service.on_request(&GCS, &request(0), &mut out);
    check!(acked(&mut out).mavtype == MavMissionResult::MAV_MISSION_INVALID_SEQUENCE);
}

#[test]
fn has_no_fence_or_rally_plan() {
    let plan = Plan::default();
    *plan.items.lock().unwrap() = vec![waypoint(0)];
    let mut service = service(&plan);
    let mut out = Outbox::default();
    let other_types = [FENCE, MavMissionType::MAV_MISSION_TYPE_RALLY];

    for mission_type in other_types {
        service.on_request_list(&GCS, &list(mission_type), &mut out);
        let [MavMessage::MISSION_COUNT(listed)] = out.to_gcs.as_slice() else {
            panic!("{mission_type:?}: expected a count, got {:?}", out.to_gcs);
        };
        check!(listed.count == 0, "{mission_type:?}");
        check!(listed.mission_type == mission_type);
        out.to_gcs.clear();

        let read = MISSION_REQUEST_INT_DATA {
            mission_type,
            ..request(0)
        };
        service.on_request(&GCS, &read, &mut out);
        check!(acked(&mut out).mavtype == MavMissionResult::MAV_MISSION_INVALID_SEQUENCE);

        service.on_count(&GCS, &count(0, mission_type), Instant::now(), &mut out);
        let ack = acked(&mut out);
        check!(
            ack.mavtype == MavMissionResult::MAV_MISSION_ACCEPTED,
            "{mission_type:?}: empty"
        );
        check!(ack.mission_type == mission_type);

        service.on_count(&GCS, &count(3, mission_type), Instant::now(), &mut out);
        check!(acked(&mut out).mavtype == MavMissionResult::MAV_MISSION_UNSUPPORTED);

        service.on_clear_all(&GCS, &clear(mission_type), &mut out);
        check!(acked(&mut out).mavtype == MavMissionResult::MAV_MISSION_ACCEPTED);
    }
    check!(
        *plan.items.lock().unwrap() == [waypoint(0)],
        "the mission plan untouched"
    );
}

#[test]
fn clears_the_plan() {
    // (how, mission type)
    let rows = [
        ("clear mission", Some(MISSION)),
        ("clear all", Some(MavMissionType::MAV_MISSION_TYPE_ALL)),
        ("upload of none", None),
    ];
    for (name, clear_type) in rows {
        let plan = Plan::default();
        *plan.items.lock().unwrap() = vec![waypoint(0)];
        let mut service = service(&plan);
        let mut out = Outbox::default();

        match clear_type {
            Some(mission_type) => service.on_clear_all(&GCS, &clear(mission_type), &mut out),
            None => service.on_count(&GCS, &count(0, MISSION), Instant::now(), &mut out),
        }

        let ack = acked(&mut out);
        check!(
            ack.mavtype == MavMissionResult::MAV_MISSION_ACCEPTED,
            "{name}"
        );
        check!(plan.items.lock().unwrap().is_empty(), "{name}");
    }
}

#[test]
fn a_busy_plan_denies_changes_and_keeps_its_items() {
    let plan = Plan::default();
    *plan.items.lock().unwrap() = vec![waypoint(0)];
    *plan.busy.lock().unwrap() = true;
    let mut service = service(&plan);
    let mut out = Outbox::default();

    let ack = upload(&mut service, &[waypoint(1), waypoint(2)], Instant::now());
    check!(
        ack.mavtype == MavMissionResult::MAV_MISSION_DENIED,
        "upload"
    );

    service.on_count(&GCS, &count(0, MISSION), Instant::now(), &mut out);
    check!(
        acked(&mut out).mavtype == MavMissionResult::MAV_MISSION_DENIED,
        "upload of none"
    );

    service.on_clear_all(&GCS, &clear(MISSION), &mut out);
    check!(
        acked(&mut out).mavtype == MavMissionResult::MAV_MISSION_DENIED,
        "clear"
    );

    check!(*plan.items.lock().unwrap() == [waypoint(0)]);
}

#[test]
fn rejects_the_whole_upload_for_an_item_it_cannot_fly() {
    let plan = Plan::default();
    *plan.items.lock().unwrap() = vec![waypoint(0)];
    let mut service = service(&plan);
    let mut out = Outbox::default();
    let now = Instant::now();

    service.on_count(&GCS, &count(3, MISSION), now, &mut out);
    service.on_item(&GCS, &sent(waypoint(1), 0), now, &mut out);
    check!(requested(&mut out) == [0, 1]);
    let loiter = MISSION_ITEM_INT_DATA {
        command: MavCmd::MAV_CMD_NAV_LOITER_UNLIM,
        ..sent(waypoint(2), 1)
    };
    service.on_item(&GCS, &loiter, now, &mut out);

    check!(acked(&mut out).mavtype == MavMissionResult::MAV_MISSION_UNSUPPORTED);
    check!(
        *plan.items.lock().unwrap() == [waypoint(0)],
        "the plan as it was"
    );
    service.on_item(&GCS, &sent(waypoint(3), 2), now, &mut out);
    check!(out.to_gcs.is_empty(), "the upload is over");
}

#[test]
fn asks_again_for_an_item_out_of_turn() {
    let plan = Plan::default();
    let mut service = service(&plan);
    let mut out = Outbox::default();
    let now = Instant::now();

    service.on_count(&GCS, &count(2, MISSION), now, &mut out);
    check!(requested(&mut out) == [0]);
    service.on_item(&GCS, &sent(waypoint(1), 1), now, &mut out);
    check!(requested(&mut out) == [0], "ahead");
    service.on_item(&GCS, &sent(waypoint(0), 0), now, &mut out);
    check!(requested(&mut out) == [1]);
    service.on_item(&GCS, &sent(waypoint(0), 0), now, &mut out);
    check!(requested(&mut out) == [1], "again");
    service.on_item(&GCS, &sent(waypoint(1), 1), now, &mut out);

    check!(acked(&mut out).mavtype == MavMissionResult::MAV_MISSION_ACCEPTED);
    check!(*plan.items.lock().unwrap() == [waypoint(0), waypoint(1)]);
}

#[test]
fn ignores_items_that_are_not_for_the_upload() {
    let plan = Plan::default();
    let mut service = service(&plan);
    let mut out = Outbox::default();
    let now = Instant::now();
    let other = MavHeader {
        system_id: 254,
        ..GCS
    };

    service.on_item(&GCS, &sent(waypoint(0), 0), now, &mut out);
    check!(out.to_gcs.is_empty(), "no upload");

    service.on_count(&GCS, &count(1, MISSION), now, &mut out);
    out.to_gcs.clear();
    service.on_item(&other, &sent(waypoint(0), 0), now, &mut out);
    check!(out.to_gcs.is_empty(), "another ground station");
    service.on_count(&other, &count(1, MISSION), now, &mut out);
    let [MavMessage::MISSION_ACK(denied)] = out.to_gcs.as_slice() else {
        panic!("expected an ack, got {:?}", out.to_gcs);
    };
    check!(denied.mavtype == MavMissionResult::MAV_MISSION_DENIED);
    check!(denied.target_system == other.system_id);
    out.to_gcs.clear();
    service.on_item(&GCS, &sent(waypoint(0), 0), now, &mut out);
    check!(
        acked(&mut out).mavtype == MavMissionResult::MAV_MISSION_ACCEPTED,
        "first upload goes on"
    );
    check!(*plan.items.lock().unwrap() == [waypoint(0)]);
    *plan.items.lock().unwrap() = Vec::new();
    service.on_count(&GCS, &count(1, MISSION), now, &mut out);
    out.to_gcs.clear();
    let fence_item = MISSION_ITEM_INT_DATA {
        mission_type: FENCE,
        ..sent(waypoint(0), 0)
    };
    service.on_item(&GCS, &fence_item, now, &mut out);
    check!(out.to_gcs.is_empty(), "a fence item");
    check!(plan.items.lock().unwrap().is_empty());
}

#[test]
fn a_new_count_starts_over() {
    let plan = Plan::default();
    let mut service = service(&plan);
    let mut out = Outbox::default();
    let now = Instant::now();

    service.on_count(&GCS, &count(3, MISSION), now, &mut out);
    service.on_item(&GCS, &sent(waypoint(9), 0), now, &mut out);
    out.to_gcs.clear();

    let ack = upload(&mut service, &[waypoint(0)], now);
    check!(ack.mavtype == MavMissionResult::MAV_MISSION_ACCEPTED);
    check!(*plan.items.lock().unwrap() == [waypoint(0)]);
}

#[test]
fn asks_again_after_a_timeout_then_cancels() {
    let plan = Plan::default();
    let mut service = service(&plan);
    let mut out = Outbox::default();
    let start = Instant::now();

    service.on_count(&GCS, &count(2, MISSION), start, &mut out);
    service.on_item(&GCS, &sent(waypoint(0), 0), start, &mut out);
    check!(requested(&mut out) == [0, 1]);

    let just_before = start + ITEM_TIMEOUT - Duration::from_millis(1);
    service.poll(just_before, &mut out);
    check!(out.to_gcs.is_empty(), "not yet");

    let mut now = start;
    for retry in 1..=MAX_RETRIES {
        now += ITEM_TIMEOUT;
        service.poll(now, &mut out);
        check!(requested(&mut out) == [1], "retry {retry}");
    }
    now += ITEM_TIMEOUT;
    service.poll(now, &mut out);
    check!(acked(&mut out).mavtype == MavMissionResult::MAV_MISSION_OPERATION_CANCELLED);
    check!(plan.items.lock().unwrap().is_empty());

    now += ITEM_TIMEOUT;
    service.poll(now, &mut out);
    check!(out.to_gcs.is_empty(), "over");
}

#[test]
fn an_answer_restarts_the_timeout_and_the_retries() {
    let plan = Plan::default();
    let mut service = service(&plan);
    let mut out = Outbox::default();
    let start = Instant::now();

    service.on_count(&GCS, &count(2, MISSION), start, &mut out);
    let mut now = start;
    for _ in 0..MAX_RETRIES {
        now += ITEM_TIMEOUT;
        service.poll(now, &mut out);
    }
    check!(requested(&mut out) == [0; MAX_RETRIES as usize + 1]);

    service.on_item(&GCS, &sent(waypoint(0), 0), now, &mut out);
    check!(requested(&mut out) == [1]);
    for _ in 0..MAX_RETRIES {
        now += ITEM_TIMEOUT;
        service.poll(now, &mut out);
    }
    check!(
        requested(&mut out) == [1; MAX_RETRIES as usize],
        "a full set of retries"
    );
}

#[test]
fn acks_a_last_item_sent_again() {
    let plan = Plan::default();
    let mut service = service(&plan);
    let mut out = Outbox::default();
    let now = Instant::now();
    let items = [waypoint(0), waypoint(1)];

    upload(&mut service, &items, now);
    service.on_item(&GCS, &sent(items[1], 1), now, &mut out);
    check!(acked(&mut out).mavtype == MavMissionResult::MAV_MISSION_ACCEPTED);

    service.on_item(&GCS, &sent(items[0], 0), now, &mut out);
    check!(out.to_gcs.is_empty(), "not the last item");
}

#[test]
fn takes_a_plan_kept_elsewhere() {
    let first = Plan::default();
    let mut service = service(&first);
    let second = Plan::default();
    *second.items.lock().unwrap() = vec![waypoint(7)];
    let mut out = Outbox::default();

    service.on_count(&GCS, &count(2, MISSION), Instant::now(), &mut out);
    service.set_plan(Box::new(second.clone()));
    service.on_request_list(&GCS, &list(MISSION), &mut out);
    let names: Vec<_> = out.to_gcs.iter().map(MavMessage::message_name).collect();
    check!(names == ["MISSION_REQUEST_INT", "MISSION_COUNT"]);
    let Some(MavMessage::MISSION_COUNT(listed)) = out.to_gcs.last() else {
        unreachable!()
    };
    check!(listed.count == 1);
    service.on_item(&GCS, &sent(waypoint(0), 0), Instant::now(), &mut out);
    check!(
        out.to_gcs.len() == 2,
        "the upload to the first plan is over"
    );
}

/// What a [`Flyer`] was asked and answers, kept by the test.
#[derive(Debug, Default)]
struct Flown {
    starts: Vec<u16>,
    pauses: Vec<bool>,
    takeovers: usize,
    answer: Option<MissionRefused>,
    progress: Option<MissionProgress>,
}

/// A host that flies missions: records each request and answers with `answer`.
#[derive(Debug, Default, Clone)]
struct Flyer(Arc<Mutex<Flown>>);

impl Missions for Flyer {
    fn replace(&mut self, _items: Vec<MissionItem>) -> Result<(), MissionBusy> {
        Ok(())
    }

    fn items(&self) -> Vec<MissionItem> {
        Vec::new()
    }

    fn start(&mut self, first: u16) -> Result<(), MissionRefused> {
        let mut flown = self.0.lock().unwrap();
        flown.starts.push(first);
        flown.answer.clone().map_or(Ok(()), Err)
    }

    fn pause(&mut self, pause: bool) -> Result<(), MissionRefused> {
        let mut flown = self.0.lock().unwrap();
        flown.pauses.push(pause);
        flown.answer.clone().map_or(Ok(()), Err)
    }

    fn take_over(&mut self) {
        self.0.lock().unwrap().takeovers += 1;
    }

    fn progress(&self) -> Option<MissionProgress> {
        self.0.lock().unwrap().progress
    }
}

fn command(command: MavCmd, param1: f32) -> COMMAND_LONG_DATA {
    COMMAND_LONG_DATA {
        command,
        param1,
        target_system: 1,
        target_component: 1,
        ..COMMAND_LONG_DATA::DEFAULT
    }
}

/// The command ack and the status texts `out` holds, emptying it.
fn answered(out: &mut Outbox) -> (Option<MavResult>, Vec<String>) {
    let mut result = None;
    let mut texts = Vec::new();
    for msg in out.to_gcs.drain(..) {
        match msg {
            MavMessage::COMMAND_ACK(ack) => result = Some(ack.result),
            MavMessage::STATUSTEXT(text) => texts.push(text.text.to_str().unwrap().to_owned()),
            other => panic!("unexpected {other:?}"),
        }
    }
    (result, texts)
}

#[test]
fn starts_a_mission_only_while_armed() {
    let plan = Plan::default();
    let mut out = Outbox::default();
    let start = command(MavCmd::MAV_CMD_MISSION_START, 0.0);
    // (armed, ack, text): a plan kept with no host to fly it can't start.
    let cases = [
        (None, MavResult::MAV_RESULT_TEMPORARILY_REJECTED, None),
        (
            Some(false),
            MavResult::MAV_RESULT_DENIED,
            Some("mission: arm first"),
        ),
        (Some(true), MavResult::MAV_RESULT_UNSUPPORTED, None),
    ];
    for (armed, ack, text) in cases {
        let mut service = service(&plan);
        check!(service.on_command_long(&GCS, &start, armed, &mut out));
        let (result, texts) = answered(&mut out);
        check!(result == Some(ack), "{armed:?}");
        check!(texts == text.into_iter().collect::<Vec<_>>(), "{armed:?}");
    }
}

#[test]
fn starts_from_the_item_param1_names() {
    // (param1, first item)
    let cases = [
        (0.0, 0),
        (2.0, 2),
        (65_535.0, 65_535),
        (65_536.0, 0),
        (-1.0, 0),
        (2.5, 0),
        (f32::NAN, 0),
        (f32::INFINITY, 0),
    ];
    for (param1, first) in cases {
        let flyer = Flyer::default();
        let mut service = MissionService::new(Box::new(flyer.clone()));
        let mut out = Outbox::default();
        service.on_command_long(
            &GCS,
            &command(MavCmd::MAV_CMD_MISSION_START, param1),
            Some(true),
            &mut out,
        );
        check!(answered(&mut out).0 == Some(MavResult::MAV_RESULT_ACCEPTED));
        check!(flyer.0.lock().unwrap().starts == [first], "{param1}");
    }
}

#[test]
fn acks_what_the_host_answers_with_its_reason() {
    // (answer, ack, text)
    let cases = [
        (None, MavResult::MAV_RESULT_ACCEPTED, None),
        (
            Some(MissionRefused::Unsupported),
            MavResult::MAV_RESULT_UNSUPPORTED,
            None,
        ),
        (
            Some(MissionRefused::NotFlying),
            MavResult::MAV_RESULT_DENIED,
            None,
        ),
        (
            Some(MissionRefused::Plan("no home".into())),
            MavResult::MAV_RESULT_DENIED,
            Some("mission: no home"),
        ),
    ];
    for (answer, ack, text) in cases {
        for cmd in [
            command(MavCmd::MAV_CMD_MISSION_START, 0.0),
            command(MavCmd::MAV_CMD_DO_PAUSE_CONTINUE, 0.0),
        ] {
            let flyer = Flyer::default();
            flyer.0.lock().unwrap().answer = answer.clone();
            let mut service = MissionService::new(Box::new(flyer));
            let mut out = Outbox::default();
            service.on_command_long(&GCS, &cmd, Some(true), &mut out);
            let (result, texts) = answered(&mut out);
            check!(result == Some(ack), "{answer:?} {:?}", cmd.command);
            check!(texts == text.into_iter().collect::<Vec<_>>(), "{answer:?}");
        }
    }
}

#[test]
fn pauses_and_continues_on_param1() {
    // (param1, asked to pause, ack)
    let cases = [
        (0.0, Some(true), MavResult::MAV_RESULT_ACCEPTED),
        (1.0, Some(false), MavResult::MAV_RESULT_ACCEPTED),
        (2.0, None, MavResult::MAV_RESULT_DENIED),
        (f32::NAN, None, MavResult::MAV_RESULT_DENIED),
    ];
    for (param1, pause, ack) in cases {
        let flyer = Flyer::default();
        let mut service = MissionService::new(Box::new(flyer.clone()));
        let mut out = Outbox::default();
        let cmd = command(MavCmd::MAV_CMD_DO_PAUSE_CONTINUE, param1);
        // Disarmed or not: a pause doesn't depend on it.
        check!(service.on_command_long(&GCS, &cmd, None, &mut out));
        check!(answered(&mut out).0 == Some(ack), "{param1}");
        check!(flyer.0.lock().unwrap().pauses == pause.into_iter().collect::<Vec<_>>());
    }
    let mut service = service(&Plan::default());
    let mut out = Outbox::default();
    let cmd = command(MavCmd::MAV_CMD_DO_PAUSE_CONTINUE, 0.0);
    service.on_command_long(&GCS, &cmd, Some(true), &mut out);
    check!(
        answered(&mut out).0 == Some(MavResult::MAV_RESULT_DENIED),
        "nothing flying"
    );
}

#[test]
fn leaves_other_commands_to_others() {
    let mut service = service(&Plan::default());
    let mut out = Outbox::default();
    let cmd = command(MavCmd::MAV_CMD_NAV_LAND, 0.0);
    check!(!service.on_command_long(&GCS, &cmd, Some(true), &mut out));
    check!(out.to_gcs.is_empty());
}

fn progress(current: u16, state: MissionState) -> MissionProgress {
    MissionProgress {
        current,
        total: 4,
        state,
    }
}

#[test]
fn a_takeover_stops_only_a_mission_flying() {
    // (state, stopped)
    let cases = [
        (None, false),
        (Some(MissionState::Active), true),
        (Some(MissionState::Paused), true),
        (Some(MissionState::Complete), false),
        (Some(MissionState::Stopped), false),
    ];
    for (state, stopped) in cases {
        let flyer = Flyer::default();
        flyer.0.lock().unwrap().progress = state.map(|state| progress(1, state));
        let mut service = MissionService::new(Box::new(flyer.clone()));
        check!(service.flying() == stopped, "{state:?}");
        let mut out = Outbox::default();
        service.take_over(&mut out);
        check!(
            flyer.0.lock().unwrap().takeovers == usize::from(stopped),
            "{state:?}"
        );
        let (_, texts) = answered(&mut out);
        let said = stopped.then_some("mission: ground station took control");
        check!(texts == said.into_iter().collect::<Vec<_>>(), "{state:?}");
    }
}

/// The `MISSION_CURRENT`s `out` holds, emptying it.
fn currents(out: &mut Outbox) -> Vec<MISSION_CURRENT_DATA> {
    out.to_gcs
        .drain(..)
        .filter_map(|msg| match msg {
            MavMessage::MISSION_CURRENT(data) => Some(data),
            _ => None,
        })
        .collect()
}

#[test]
fn reports_progress_on_a_change_and_every_second() {
    let flyer = Flyer::default();
    let mut service = MissionService::new(Box::new(flyer.clone()));
    let mut out = Outbox::default();
    let start = Instant::now();
    let at = |ms: u64| start + Duration::from_millis(ms);

    service.poll(at(0), &mut out);
    check!(currents(&mut out).is_empty(), "nothing before a mission");

    flyer.0.lock().unwrap().progress = Some(progress(0, MissionState::Active));
    service.poll(at(100), &mut out);
    check!(currents(&mut out).iter().map(|c| c.seq).collect::<Vec<_>>() == [0]);
    service.poll(at(600), &mut out);
    check!(currents(&mut out).is_empty(), "no change, not due");
    service.poll(at(1100), &mut out);
    check!(currents(&mut out).len() == 1, "every second");

    flyer.0.lock().unwrap().progress = Some(progress(1, MissionState::Active));
    service.poll(at(1200), &mut out);
    check!(
        currents(&mut out).iter().map(|c| c.seq).collect::<Vec<_>>() == [1],
        "at once"
    );
    service.poll(at(2100), &mut out);
    check!(currents(&mut out).is_empty(), "a second from the change");
    service.poll(at(2200), &mut out);
    check!(currents(&mut out).len() == 1);
}

#[test]
fn reports_each_state_as_mavlink_does() {
    use mavlink::common::MissionState as Mav;
    // (state, MAVLink state, mission mode)
    let cases = [
        (MissionState::Active, Mav::MISSION_STATE_ACTIVE, 1),
        (MissionState::Paused, Mav::MISSION_STATE_PAUSED, 1),
        (MissionState::Complete, Mav::MISSION_STATE_COMPLETE, 2),
        (MissionState::Stopped, Mav::MISSION_STATE_PAUSED, 2),
    ];
    for (state, mavlink_state, mode) in cases {
        let current = mission_current(progress(3, state));
        check!(current.seq == 3);
        check!(current.total == 4);
        check!(current.mission_state == mavlink_state, "{state:?}");
        check!(current.mission_mode == mode, "{state:?}");
    }
}
