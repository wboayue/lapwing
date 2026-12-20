use assert2::check;

use super::*;
use crate::test_support::{
    GCS, param, param_value_of, param_with_default, read_index, read_name, set,
};

#[test]
fn param_id_converts_to_a_name() {
    // (case, param_id bytes, expected name)
    let cases: [(&str, &[u8], Option<&str>); 4] = [
        (
            "NUL-terminated",
            b"STAB_RATE_RLL_P\0",
            Some("STAB_RATE_RLL_P"),
        ),
        (
            "all 16 bytes, no NUL",
            b"ABCDEFGHIJKLMNOP",
            Some("ABCDEFGHIJKLMNOP"),
        ),
        ("empty", b"", None),
        ("not UTF-8", b"\xff\xfe", None),
    ];
    for (case, bytes, expected) in cases {
        let mut data = [0u8; 16];
        data[..bytes.len()].copy_from_slice(bytes);
        let name = param_name(&CharArray::new(data));
        check!(name.as_deref() == expected, "{case}");
    }
}

#[test]
fn cache_finds_params_by_index_and_name() {
    let mut cache = ParamCache::default();
    cache.insert(param("A", 1.0, 0, 2));
    cache.insert(param("B", 2.0, 1, 2));

    check!(cache.get(1).map(|p| p.value) == Some(2.0));
    check!(cache.find("A").map(|p| p.index) == Some(0));
    check!(cache.get(2).is_none());
    check!(cache.find("C").is_none());
}

#[test]
fn echo_replaces_the_cached_value() {
    let mut cache = ParamCache::default();
    cache.insert(param("A", 1.0, 0, 1));
    cache.insert(param("A", 5.0, 0, 1));

    check!(cache.find("A").map(|p| p.value) == Some(5.0));
}

#[test]
fn new_count_restarts_the_cache() {
    let mut cache = ParamCache::default();
    cache.insert(param("A", 1.0, 0, 2));
    cache.insert(param("B", 2.0, 1, 3));

    check!(cache.get(0).is_none());
    check!(cache.find("B").map(|p| p.index) == Some(1));
}

#[test]
fn index_beyond_count_is_ignored() {
    let mut cache = ParamCache::default();
    cache.insert(param("A", 1.0, 2, 2));

    check!(cache.find("A").is_none());
}

#[test]
fn clear_forgets_every_param() {
    let mut cache = ParamCache::default();
    cache.insert(param("A", 1.0, 0, 1));
    cache.clear();

    check!(cache.get(0).is_none());
}

fn uplink_set(name: &str, value: f32) -> Uplink {
    Uplink::Param(ParamRequest::Set {
        name: name.try_into().unwrap(),
        value,
    })
}

/// A service with params `A` (index 0) = 1.0 and `B` = 2.0 cached.
fn service_with_params() -> ParamService {
    let mut service = ParamService::default();
    let mut out = Outbox::default();
    service.on_param(&param("A", 1.0, 0, 2), Instant::now(), &mut out);
    service.on_param(&param("B", 2.0, 1, 2), Instant::now(), &mut out);
    service
}

/// A ground-station request to the service.
enum Request {
    List,
    Read(PARAM_REQUEST_READ_DATA),
    Set(PARAM_SET_DATA),
}

#[test]
fn params_translate_between_mavlink_and_the_link() {
    let a = Some(("A".to_owned(), 1.0, 0, 2));
    // (case, from the ground station, expected uplinks, expected PARAM_VALUE)
    let cases = [
        (
            "list goes to the flight controller",
            Request::List,
            vec![Uplink::Param(ParamRequest::List)],
            None,
        ),
        (
            "read by index from the cache",
            Request::Read(read_index(0)),
            vec![],
            a.clone(),
        ),
        (
            "read by name from the cache",
            Request::Read(read_name("A")),
            vec![],
            a.clone(),
        ),
        (
            "read of an uncached index: no reply",
            Request::Read(read_index(5)),
            vec![],
            None,
        ),
        (
            "read of an uncached name: no reply",
            Request::Read(read_name("C")),
            vec![],
            None,
        ),
        (
            "REAL32 set goes to the flight controller",
            Request::Set(set("A", 30.0, MavParamType::MAV_PARAM_TYPE_REAL32)),
            vec![uplink_set("A", 30.0)],
            None,
        ),
        (
            "set of an uncached name still goes; the flight controller decides",
            Request::Set(set("C", 3.0, MavParamType::MAV_PARAM_TYPE_REAL32)),
            vec![uplink_set("C", 3.0)],
            None,
        ),
        (
            "non-REAL32 set is rejected with the current value",
            Request::Set(set("A", 30.0, MavParamType::MAV_PARAM_TYPE_INT32)),
            vec![],
            a.clone(),
        ),
        (
            "set without a name is ignored",
            Request::Set(set("", 30.0, MavParamType::MAV_PARAM_TYPE_REAL32)),
            vec![],
            None,
        ),
    ];
    for (case, request, to_fc, to_gcs) in cases {
        let service = service_with_params();
        let mut out = Outbox::default();
        match &request {
            Request::List => service.on_request_list(&mut out),
            Request::Read(data) => service.on_request_read(data, &mut out),
            Request::Set(data) => {
                let forwarded = service.on_set(data, &mut out);
                check!(
                    forwarded == !to_fc.is_empty(),
                    "{case}: says whether it went"
                );
            }
        }
        check!(out.to_fc == to_fc, "{case}");
        check!(
            out.to_gcs.iter().map(param_value_of).collect::<Vec<_>>()
                == Vec::from_iter(to_gcs.map(Some)),
            "{case}"
        );
    }
}

#[test]
fn every_flight_controller_param_goes_out_as_param_value() {
    // (case, param)
    let cases = [
        ("listing entry", param("A", 1.0, 0, 2)),
        (
            "accepted write's echo: the value sent",
            param("STAB_ATT_AMAX_X", 30.0, 4, 20),
        ),
        (
            "rejected write's echo: the current value",
            param("STAB_RATE_IMAX", 0.3, 7, 20),
        ),
    ];
    for (case, sent) in cases {
        let mut service = ParamService::default();
        let mut out = Outbox::default();
        service.on_param(&sent, Instant::now(), &mut out);
        let expected = (sent.name.to_string(), sent.value, sent.index, sent.count);
        check!(
            out.to_gcs.iter().map(param_value_of).collect::<Vec<_>>() == [Some(expected)],
            "{case}"
        );
        check!(out.to_fc.is_empty(), "{case}");
    }
}

#[test]
fn echo_updates_the_cache() {
    let mut service = service_with_params();
    let mut out = Outbox::default();
    service.on_param(&param("A", 5.0, 0, 2), Instant::now(), &mut out);
    out.to_gcs.clear();

    service.on_request_read(&read_name("A"), &mut out);

    check!(
        out.to_gcs.iter().map(param_value_of).collect::<Vec<_>>()
            == [Some(("A".to_owned(), 5.0, 0, 2))]
    );
}

#[test]
fn flight_controller_appearing_clears_the_cache_and_lists() {
    let mut service = service_with_params();
    let mut out = Outbox::default();

    service.fc_appeared(Instant::now(), &mut out);
    check!(out.to_fc == [Uplink::Param(ParamRequest::List)]);

    service.on_request_read(&read_index(0), &mut out);
    check!(out.to_gcs.is_empty(), "cache cleared");
}

#[test]
fn a_listing_reports_every_default_once_when_it_completes() {
    let mut service = ParamService::default();
    let mut out = Outbox::default();
    // (case, param from the flight controller, defaults reported)
    let rows = [
        (
            "first of three",
            param_with_default("A", 1.0, 0.5, 0, 3),
            None,
        ),
        ("no default", param("B", 2.0, 1, 3), None),
        (
            "last: complete",
            param_with_default("C", 3.0, 3.0, 2, 3),
            Some(vec![("A", 0.5), ("C", 3.0)]),
        ),
        (
            "an echo after",
            param_with_default("A", 0.7, 0.5, 0, 3),
            None,
        ),
    ];
    for (case, param, expected) in rows {
        let reported = service.on_param(&param, Instant::now(), &mut out);
        let expected = expected.map(|pairs| {
            pairs
                .into_iter()
                .map(|(name, value)| (name.to_owned(), value))
                .collect::<Defaults>()
        });
        check!(reported == expected, "{case}");
    }

    // The flight controller comes back: its listing completes again.
    service.fc_appeared(Instant::now(), &mut out);
    check!(
        service.on_param(&param("A", 1.0, 0, 1), Instant::now(), &mut out) == Some(Defaults::new())
    );
}

/// `MAV_CMD_PREFLIGHT_STORAGE` with `param1`.
fn storage(param1: f32) -> COMMAND_LONG_DATA {
    COMMAND_LONG_DATA {
        command: MavCmd::MAV_CMD_PREFLIGHT_STORAGE,
        param1,
        param2: -1.0,
        target_system: 1,
        target_component: 1,
        ..Default::default()
    }
}

/// A service whose cache holds `params`.
fn service_holding(params: &[ParamValue]) -> ParamService {
    let mut service = ParamService::default();
    for param in params {
        service.on_param(param, Instant::now(), &mut Outbox::default());
    }
    service
}

#[test]
fn reset_all_sets_each_param_off_its_default_back_to_it() {
    let listed = [
        param_with_default("AT", 1.0, 1.0, 0, 4),
        param_with_default("OFF", 2.0, 0.5, 1, 4),
        param("NONE", 3.0, 2, 4),
        param_with_default("OFF2", -1.0, 4.0, 3, 4),
    ];
    let incomplete = &listed[..3];
    let no_defaults = [param("A", 1.0, 0, 2), param("B", 2.0, 1, 2)];
    let at_defaults = [param_with_default("AT", 1.0, 1.0, 0, 1)];
    let resets = vec![uplink_set("OFF", 0.5), uplink_set("OFF2", 4.0)];

    // (case, params cached, armed (None: no flight controller), ack, sets)
    let cases = [
        (
            "disarmed, listed",
            &listed[..],
            Some(false),
            MavResult::MAV_RESULT_ACCEPTED,
            resets,
        ),
        (
            "armed",
            &listed[..],
            Some(true),
            MavResult::MAV_RESULT_DENIED,
            vec![],
        ),
        (
            "no flight controller",
            &listed[..],
            None,
            MavResult::MAV_RESULT_TEMPORARILY_REJECTED,
            vec![],
        ),
        (
            "listing incomplete",
            incomplete,
            Some(false),
            MavResult::MAV_RESULT_TEMPORARILY_REJECTED,
            vec![],
        ),
        (
            "no defaults reported",
            &no_defaults[..],
            Some(false),
            MavResult::MAV_RESULT_UNSUPPORTED,
            vec![],
        ),
        (
            "every param at its default",
            &at_defaults[..],
            Some(false),
            MavResult::MAV_RESULT_ACCEPTED,
            vec![],
        ),
    ];
    for (case, params, armed, result, sets) in cases {
        let mut service = service_holding(params);
        let mut out = Outbox::default();

        let handled = service.on_command_long(&GCS, &storage(2.0), armed, Instant::now(), &mut out);

        check!(handled == Some(sets.len()), "{case}");
        check!(out.to_fc == sets, "{case}");
        let [MavMessage::COMMAND_ACK(ack)] = out.to_gcs.as_slice() else {
            panic!("{case}: expected one ack, got {:?}", out.to_gcs);
        };
        check!(ack.result == result, "{case}");
        check!(ack.command == MavCmd::MAV_CMD_PREFLIGHT_STORAGE, "{case}");
        check!((ack.target_system, ack.target_component) == (GCS.system_id, GCS.component_id));
    }
}

#[test]
fn leaves_other_storage_actions_and_commands_to_the_caller() {
    let mut service = service_holding(&[param_with_default("OFF", 2.0, 0.5, 0, 1)]);
    let reboot = COMMAND_LONG_DATA {
        command: MavCmd::MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN,
        param1: 2.0,
        ..Default::default()
    };
    // (case, command)
    let cases = [
        ("read params", storage(0.0)),
        ("write params", storage(1.0)),
        ("reset sensor defaults", storage(3.0)),
        ("another command", reboot),
    ];
    for (case, data) in cases {
        let mut out = Outbox::default();
        check!(
            service
                .on_command_long(&GCS, &data, Some(false), Instant::now(), &mut out)
                .is_none(),
            "{case}"
        );
        check!(out.to_fc.is_empty() && out.to_gcs.is_empty(), "{case}");
    }
}

/// `n` params, each off its default (value `i + 1`, default 0), named `P0`, `P1`, …
fn params_off_default(n: u16) -> Vec<ParamValue> {
    (0..n)
        .map(|i| param_with_default(&format!("P{i}"), f32::from(i) + 1.0, 0.0, i, n))
        .collect()
}

/// The names of the sets in `out`.
fn set_names(out: &Outbox) -> Vec<String> {
    out.to_fc
        .iter()
        .filter_map(|uplink| match uplink {
            Uplink::Param(ParamRequest::Set { name, .. }) => Some(name.to_string()),
            _ => None,
        })
        .collect()
}

/// `P{from}`..`P{to}` as names.
fn names(range: std::ops::Range<u16>) -> Vec<String> {
    range.map(|i| format!("P{i}")).collect()
}

#[test]
fn reset_all_sends_a_window_of_sets_and_each_echo_the_next() {
    let params = params_off_default(20);
    let mut service = service_holding(&params);
    let start = Instant::now();
    let mut out = Outbox::default();

    let handled = service.on_command_long(&GCS, &storage(2.0), Some(false), start, &mut out);

    check!(handled == Some(20));
    check!(set_names(&out) == names(0..RESET_WINDOW as u16));
    // (case, echoed param, sets sent after it)
    let cases = [
        ("an echo sends the next", "P0", names(8..9)),
        ("a param not in flight sends nothing", "P15", vec![]),
        (
            "a second echo of the same param sends nothing",
            "P0",
            vec![],
        ),
        ("another echo sends the next", "P3", names(9..10)),
    ];
    for (case, echoed, sent) in cases {
        let mut out = Outbox::default();
        let echo = param_with_default(echoed, 0.0, 0.0, 0, 20);
        service.on_param(&echo, start, &mut out);
        check!(set_names(&out) == sent, "{case}");
    }
    check!(service.resetting());
}

#[test]
fn reset_all_ends_once_every_set_is_echoed() {
    let params = params_off_default(3);
    let mut service = service_holding(&params);
    let now = Instant::now();
    service.on_command_long(
        &GCS,
        &storage(2.0),
        Some(false),
        now,
        &mut Outbox::default(),
    );

    for name in names(0..3) {
        check!(service.resetting());
        let echo = param_with_default(&name, 0.0, 0.0, 0, 3);
        service.on_param(&echo, now, &mut Outbox::default());
    }

    check!(!service.resetting());
    let mut out = Outbox::default();
    service.poll(now + 10 * DEFAULT_RESET_RESEND_AFTER, Some(false), &mut out);
    check!(out.to_fc.is_empty() && out.to_gcs.is_empty());
}

#[test]
fn reset_all_sends_unanswered_sets_again_then_gives_up() {
    let params = params_off_default(10);
    let mut service = service_holding(&params);
    let start = Instant::now();
    service.on_command_long(
        &GCS,
        &storage(2.0),
        Some(false),
        start,
        &mut Outbox::default(),
    );
    let window = names(0..RESET_WINDOW as u16);
    let ms = Duration::from_millis;
    // The 8 in flight and the 2 waiting.
    let warning = |out: &Outbox| warnings(out) == ["Reset to defaults: 10 params unanswered"];

    // (case, at, sets sent again, warns)
    let cases = [
        (
            "before the wait",
            DEFAULT_RESET_RESEND_AFTER - ms(1),
            vec![],
            false,
        ),
        (
            "first resend",
            DEFAULT_RESET_RESEND_AFTER,
            window.clone(),
            false,
        ),
        (
            "waits again",
            DEFAULT_RESET_RESEND_AFTER + ms(500),
            vec![],
            false,
        ),
        (
            "second resend",
            2 * DEFAULT_RESET_RESEND_AFTER,
            window.clone(),
            false,
        ),
        (
            "third resend",
            3 * DEFAULT_RESET_RESEND_AFTER,
            window.clone(),
            false,
        ),
        ("gives up", 4 * DEFAULT_RESET_RESEND_AFTER, vec![], true),
        ("given up", 10 * DEFAULT_RESET_RESEND_AFTER, vec![], false),
    ];
    for (case, at, sent, warns) in cases {
        let mut out = Outbox::default();
        service.poll(start + at, Some(false), &mut out);
        check!(set_names(&out) == sent, "{case}");
        check!(warning(&out) == warns, "{case}");
    }
    check!(!service.resetting());
}

#[test]
fn an_echo_restarts_the_resend_count() {
    let params = params_off_default(10);
    let mut service = service_holding(&params);
    let start = Instant::now();
    service.on_command_long(
        &GCS,
        &storage(2.0),
        Some(false),
        start,
        &mut Outbox::default(),
    );

    for round in 1..=DEFAULT_RESET_RESENDS {
        service.poll(
            start + round * DEFAULT_RESET_RESEND_AFTER,
            Some(false),
            &mut Outbox::default(),
        );
    }
    let echoed_at =
        start + DEFAULT_RESET_RESENDS * DEFAULT_RESET_RESEND_AFTER + Duration::from_millis(10);
    let echo = param_with_default("P0", 0.0, 0.0, 0, 10);
    service.on_param(&echo, echoed_at, &mut Outbox::default());
    let mut out = Outbox::default();
    service.poll(
        echoed_at + DEFAULT_RESET_RESEND_AFTER,
        Some(false),
        &mut out,
    );

    check!(set_names(&out) == names(1..RESET_WINDOW as u16 + 1));
    check!(service.resetting());
}

#[test]
fn flight_controller_appearing_drops_a_reset() {
    let params = params_off_default(10);
    let mut service = service_holding(&params);
    let start = Instant::now();
    service.on_command_long(
        &GCS,
        &storage(2.0),
        Some(false),
        start,
        &mut Outbox::default(),
    );

    service.fc_appeared(start, &mut Outbox::default());

    check!(!service.resetting());
    let mut out = Outbox::default();
    service.poll(start + DEFAULT_RESET_RESEND_AFTER, Some(false), &mut out);
    check!(set_names(&out).is_empty());
}

/// The texts of the `STATUSTEXT`s in `out`.
fn warnings(out: &Outbox) -> Vec<String> {
    out.to_gcs
        .iter()
        .filter_map(|m| match m {
            MavMessage::STATUSTEXT(data) => Some(data.text.to_str().expect("UTF-8").to_owned()),
            _ => None,
        })
        .collect()
}

#[test]
fn a_param_not_in_flight_leaves_the_resend_count() {
    let params = params_off_default(10);
    let mut service = service_holding(&params);
    let start = Instant::now();
    service.on_command_long(
        &GCS,
        &storage(2.0),
        Some(false),
        start,
        &mut Outbox::default(),
    );
    for round in 1..=DEFAULT_RESET_RESENDS {
        let at = start + round * DEFAULT_RESET_RESEND_AFTER;
        service.poll(at, Some(false), &mut Outbox::default());
    }
    let last_resend = start + DEFAULT_RESET_RESENDS * DEFAULT_RESET_RESEND_AFTER;

    // P9 waits behind the window: its value arriving isn't an echo.
    let stray = param_with_default("P9", 0.0, 0.0, 9, 10);
    service.on_param(&stray, last_resend, &mut Outbox::default());
    let mut out = Outbox::default();
    service.poll(
        last_resend + DEFAULT_RESET_RESEND_AFTER,
        Some(false),
        &mut out,
    );

    check!(warnings(&out) == ["Reset to defaults: 10 params unanswered"]);
    check!(!service.resetting());
}

#[test]
fn arming_stops_a_reset_with_a_warning() {
    let params = params_off_default(10);
    let mut service = service_holding(&params);
    let start = Instant::now();
    service.on_command_long(
        &GCS,
        &storage(2.0),
        Some(false),
        start,
        &mut Outbox::default(),
    );

    let mut out = Outbox::default();
    let resent = service.poll(start, Some(true), &mut out);

    check!(!resent);
    check!(warnings(&out) == ["Reset to defaults: 10 params stopped on arming"]);
    check!(set_names(&out).is_empty());
    check!(!service.resetting());
}
