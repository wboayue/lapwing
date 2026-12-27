use assert2::{assert, check};

use super::*;

const BASE: &str = "http://127.0.0.1:14580";

fn parse(file: &MetadataFile) -> Value {
    serde_json::from_slice(&file.bytes).expect("valid JSON")
}

/// The keys QGC's parameter schema accepts; any other drops that param's metadata.
const QGC_PARAM_KEYS: [&str; 11] = [
    "name",
    "type",
    "shortDesc",
    "category",
    "group",
    "units",
    "min",
    "max",
    "values",
    "rebootRequired",
    "default",
];

#[test]
fn describes_every_param_with_only_keys_qgc_accepts() {
    let files = MetadataFiles::build(BASE, copter_params(), &Defaults::new()).expect("short URI");
    let json = parse(&files.parameters);

    check!(json["version"] == 1);
    let params = json["parameters"].as_array().expect("an array");
    check!(params.len() == copter_params().count());
    for (param, meta) in params.iter().zip(copter_params()) {
        let object = param.as_object().expect("an object");
        let name = meta.name();
        for key in object.keys() {
            check!(QGC_PARAM_KEYS.contains(&key.as_str()), "{name}: {key}");
        }
        check!(param["name"] == name);
        check!(param["type"] == "Float", "{name}: every param is REAL32");
        check!(param["shortDesc"] == meta.description());
        check!(param["category"] == meta.category());
        check!(param["group"] == meta.group());
    }
}

#[test]
fn writes_units_and_bounds_only_when_present() {
    let files = MetadataFiles::build(BASE, copter_params(), &Defaults::new()).expect("short URI");
    let json = parse(&files.parameters);
    let param = |name: &str| {
        json["parameters"]
            .as_array()
            .expect("an array")
            .iter()
            .find(|p| p["name"] == name)
            .cloned()
            .expect("listed")
    };

    // (name, expected units, min, max); `Null` is absent.
    let cases = [
        ("SENS_BOARD_ROT", Value::Null, Value::Null, Value::Null), // listed values: none
        ("STAB_RATE_RLL_P", Value::Null, json!(0.0), Value::Null), // gain: no top
        ("STAB_ATT_IMAX", json!("rad*s"), json!(0.0), Value::Null),
        ("GUID_ALT_HOVER", Value::Null, json!(0.0), json!(1.0)), // exclusive min as its value
        ("GUID_TILT_MAX", json!("deg"), json!(0.0), json!(90.0)),
    ];
    for (name, units, min, max) in cases {
        let p = param(name);
        check!(p["units"] == units, "{name}");
        check!(p["min"] == min, "{name}");
        check!(p["max"] == max, "{name}");
    }
}

/// The board rotation goes to QGC as a list of its rotations, needing a reboot; a ranged param
/// carries neither key.
#[test]
fn writes_values_and_reboot_only_when_present() {
    let files = MetadataFiles::build(BASE, copter_params(), &Defaults::new()).expect("short URI");
    let json = parse(&files.parameters);
    let params = json["parameters"].as_array().expect("an array");
    let param = |name: &str| params.iter().find(|p| p["name"] == name).expect("listed");

    let rotation = param("SENS_BOARD_ROT");
    let values = rotation["values"].as_array().expect("listed values");
    check!(values.len() == 26);
    check!(values[0] == json!({ "value": 0.0, "description": "No rotation" }));
    check!(values[1] == json!({ "value": 2.0, "description": "Yaw 90°" }));
    check!(rotation["rebootRequired"] == true);
    check!(rotation["min"] == Value::Null);

    let gain = param("STAB_RATE_RLL_P");
    check!(gain["values"] == Value::Null);
    check!(gain["rebootRequired"] == Value::Null);
}

#[test]
fn general_file_points_to_the_parameters_by_crc_versioned_uri() {
    let files = MetadataFiles::build(&format!("{BASE}/"), copter_params(), &Defaults::new())
        .expect("short URI");
    let general = parse(&files.general);

    check!(general["version"] == 1);
    let types = general["metadataTypes"].as_array().expect("an array");
    let [parameters] = types.as_slice() else {
        panic!("expected one metadata type, got {types:?}");
    };
    check!(parameters["type"] == COMP_METADATA_TYPE_PARAMETER);
    check!(parameters["fileCrc"] == files.parameters.crc);
    let crc = files.parameters.crc;
    check!(
        parameters["uri"] == format!("{BASE}/{crc:08x}/parameters.json"),
        "trailing / trimmed"
    );
    check!(files.parameters.path == format!("/{crc:08x}/parameters.json"));
    check!(files.general_uri == format!("{BASE}{}", files.general.path));

    let metadata = files.component_metadata();
    check!(metadata.crc == files.general.crc);
    let uri = files.general_uri.as_bytes();
    check!(&metadata.uri[..uri.len()] == uri);
    check!(
        metadata.uri[uri.len()..].iter().all(|&b| b == 0),
        "NUL-padded"
    );
}

#[test]
fn crcs_and_paths_change_with_the_content() {
    let all = MetadataFiles::build(BASE, copter_params(), &Defaults::new()).expect("short URI");
    let fewer =
        MetadataFiles::build(BASE, copter_params().skip(1), &Defaults::new()).expect("short URI");
    let again = MetadataFiles::build(BASE, copter_params(), &Defaults::new()).expect("short URI");

    check!(all == again, "deterministic");
    check!(all.parameters.crc != fewer.parameters.crc);
    check!(all.parameters.path != fewer.parameters.path);
    check!(
        all.general.crc != fewer.general.crc,
        "the general file names the parameters' CRC"
    );
}

#[test]
fn advertises_the_bind_address_unless_it_is_every_interface() {
    // (http_bind, http_url, expected base URL; None: refused)
    let cases = [
        ("127.0.0.1:14580", None, Some("http://127.0.0.1:14580")),
        (
            "192.168.1.30:14580",
            None,
            Some("http://192.168.1.30:14580"),
        ),
        ("localhost:14580", None, Some("http://localhost:14580")), // a name: used as is
        ("0.0.0.0:14580", None, None),
        ("[::]:14580", None, None),
        (
            "0.0.0.0:14580",
            Some("http://192.168.1.30:14580"),
            Some("http://192.168.1.30:14580"),
        ),
        (
            "127.0.0.1:14580",
            Some("http://proxy/sf"),
            Some("http://proxy/sf"),
        ),
    ];
    for (bind, url, expected) in cases {
        let result = base_url(bind, url);
        check!(result.as_deref().ok() == expected, "{bind} {url:?}");
        if expected.is_none() {
            assert!(let Err(UnreachableUrl(rejected)) = result);
            check!(rejected == bind);
        }
    }
}

#[test]
fn rejects_a_base_url_too_long_for_component_metadata() {
    let long = format!("http://{}.example:14580", "a".repeat(60));
    let result = MetadataFiles::build(&long, copter_params(), &Defaults::new());
    assert!(let Err(UriTooLong(uri)) = result);
    check!(uri.len() > MAX_URI_LEN);
}

/// `pairs` as [`Defaults`].
fn defaults<const N: usize>(pairs: [(&str, f32); N]) -> Defaults {
    pairs
        .into_iter()
        .map(|(name, value)| (name.to_owned(), value))
        .collect()
}

/// The `parameters.json` entry for `name`.
fn entry(files: &MetadataFiles, name: &str) -> Value {
    parse(&files.parameters)["parameters"]
        .as_array()
        .expect("an array")
        .iter()
        .find(|p| p["name"] == name)
        .cloned()
        .expect("listed")
}

#[test]
fn writes_each_finite_default_exactly_and_leaves_the_rest_out() {
    let files = MetadataFiles::build(
        BASE,
        copter_params(),
        &defaults([
            ("STAB_RATE_RLL_P", 0.15),
            ("GUID_TILT_MAX", f32::NAN),
            ("STAB_ATT_IMAX", f32::INFINITY),
            ("NOT_IN_THE_TABLE", 1.0),
        ]),
    )
    .expect("short URI");

    // (name, expected default; None: absent)
    let cases = [
        ("STAB_RATE_RLL_P", Some(0.15_f32)),
        ("GUID_TILT_MAX", None),  // NaN: JSON has none
        ("STAB_ATT_IMAX", None),  // infinite: JSON has none
        ("GUID_ALT_HOVER", None), // not reported
    ];
    for (name, expected) in cases {
        let default = entry(&files, name)["default"].as_f64();
        // QGC compares a value to its default exactly: the f32 survives the f64 round trip.
        check!(default.map(|d| d as f32) == expected, "{name}");
    }
    let json = parse(&files.parameters);
    let names: Vec<_> = json["parameters"]
        .as_array()
        .expect("an array")
        .iter()
        .map(|p| p["name"].clone())
        .collect();
    check!(
        !names.contains(&json!("NOT_IN_THE_TABLE")),
        "only the table's params"
    );
}

#[test]
fn crcs_and_paths_change_with_a_default() {
    let build = |defaults: &Defaults| {
        MetadataFiles::build(BASE, copter_params(), defaults).expect("short URI")
    };
    let none = build(&Defaults::new());
    let one = build(&defaults([("STAB_RATE_RLL_P", 0.15)]));
    let other = build(&defaults([("STAB_RATE_RLL_P", 0.16)]));

    for (case, a, b) in [("added", &none, &one), ("changed", &one, &other)] {
        check!(a.parameters.crc != b.parameters.crc, "{case}");
        check!(a.parameters.path != b.parameters.path, "{case}");
        check!(a.general.crc != b.general.crc, "{case}");
        check!(a.general_uri != b.general_uri, "{case}");
    }
}

#[test]
fn paths_are_one_length_whatever_the_crc() {
    let lengths: Vec<_> = (0..20)
        .map(|i| {
            let defaults = defaults([("STAB_RATE_RLL_P", i as f32 / 100.0)]);
            let files = MetadataFiles::build(BASE, copter_params(), &defaults).expect("short URI");
            (files.general_uri.len(), files.parameters.path.len())
        })
        .collect();
    check!(lengths.iter().all(|&l| l == lengths[0]), "{lengths:?}");
    check!(lengths[0].1 == "/".len() + 8 + "/parameters.json".len());
}

#[test]
fn served_files_are_the_general_and_parameters_files() {
    let files = MetadataFiles::build(BASE, copter_params(), &Defaults::new()).expect("short URI");
    check!(
        files.served()
            == vec![
                (files.general.path.clone(), files.general.bytes.clone()),
                (
                    files.parameters.path.clone(),
                    files.parameters.bytes.clone()
                ),
            ]
    );
}

mod service {
    use std::time::{Duration, Instant};

    use assert2::check;
    use mavlink::Message;
    use mavlink::common::{AUTOPILOT_VERSION_DATA, COMMAND_LONG_DATA, COMPONENT_METADATA_DATA};

    use super::super::*;
    use super::{BASE, defaults};
    use crate::test_support::GCS;

    const WAIT: Duration = Duration::from_secs(1);

    fn service() -> MetadataService {
        MetadataService::new(BASE, WAIT).expect("short URI")
    }

    fn request_message(id: u32) -> COMMAND_LONG_DATA {
        COMMAND_LONG_DATA {
            command: MavCmd::MAV_CMD_REQUEST_MESSAGE,
            param1: id as f32,
            target_system: 1,
            target_component: 1,
            ..Default::default()
        }
    }

    /// What the service did with a `COMPONENT_METADATA` request at `now`: whether it took it,
    /// and the messages it sent.
    fn ask(service: &MetadataService, now: Instant) -> (bool, Vec<MavMessage>) {
        let mut out = Outbox::default();
        let handled = service.on_command_long(
            &GCS,
            &request_message(COMPONENT_METADATA_DATA::ID),
            now,
            &mut out,
        );
        (handled, out.to_gcs)
    }

    #[test]
    fn answers_a_metadata_request_with_the_files_uri_and_crc() {
        let service = service();
        let (handled, sent) = ask(&service, Instant::now());

        check!(handled);
        let [
            MavMessage::COMMAND_ACK(ack),
            MavMessage::COMPONENT_METADATA(data),
        ] = sent.as_slice()
        else {
            panic!("expected an ack then the metadata, got {sent:?}");
        };
        check!(ack.result == MavResult::MAV_RESULT_ACCEPTED);
        check!(ack.command == MavCmd::MAV_CMD_REQUEST_MESSAGE);
        check!((ack.target_system, ack.target_component) == (GCS.system_id, GCS.component_id));
        check!(data.file_crc == service.files().general.crc);
        check!(data.uri.to_str().ok() == Some(service.files().general_uri.as_str()));
    }

    #[test]
    fn leaves_every_other_command_to_the_caller() {
        let arm = COMMAND_LONG_DATA {
            command: MavCmd::MAV_CMD_COMPONENT_ARM_DISARM,
            param1: COMPONENT_METADATA_DATA::ID as f32,
            ..Default::default()
        };
        for (case, data) in [
            (
                "another message",
                request_message(AUTOPILOT_VERSION_DATA::ID),
            ),
            ("another command", arm),
        ] {
            let mut out = Outbox::default();
            check!(
                !service().on_command_long(&GCS, &data, Instant::now(), &mut out),
                "{case}"
            );
            check!(out.to_gcs.is_empty(), "{case}");
        }
    }

    #[test]
    fn holds_the_request_while_the_first_listing_runs_for_at_most_the_wait() {
        let start = Instant::now();
        let quarter = WAIT / 4;
        // (case, listing completed, time since the flight controller appeared, answered)
        let cases = [
            ("listing, just appeared", false, Duration::ZERO, false),
            ("listing, before the wait", false, WAIT - quarter, false),
            ("listing, at the wait", false, WAIT, true),
            ("listing, past the wait", false, WAIT + quarter, true),
            ("listed", true, quarter, true),
        ];
        for (case, listed, elapsed, answered) in cases {
            let mut service = service();
            service.fc_appeared(start);
            if listed {
                service.on_listing(Defaults::new(), &mut Outbox::default());
            }
            let (handled, sent) = ask(&service, start + elapsed);
            check!(handled, "{case}: never UNSUPPORTED");
            check!(
                sent.iter().map(|m| m.message_name()).collect::<Vec<_>>()
                    == if answered {
                        vec!["COMMAND_ACK", "COMPONENT_METADATA"]
                    } else {
                        vec![]
                    },
                "{case}"
            );
        }
    }

    #[test]
    fn a_listing_with_other_defaults_rebuilds_the_files_and_queues_them() {
        let mut service = service();
        let before = service.files().clone();
        // (case, listing's defaults, rebuilt)
        let cases = [
            ("no defaults, as built", Defaults::new(), false),
            ("defaults", defaults([("STAB_RATE_RLL_P", 0.15)]), true),
            (
                "the same again",
                defaults([("STAB_RATE_RLL_P", 0.15)]),
                false,
            ),
            (
                "another default",
                defaults([("STAB_RATE_RLL_P", 0.16)]),
                true,
            ),
        ];
        let mut served = before;
        for (case, defaults, rebuilt) in cases {
            let mut out = Outbox::default();
            service.on_listing(defaults.clone(), &mut out);
            check!(out.metadata.len() == usize::from(rebuilt), "{case}");
            check!((service.files() != &served) == rebuilt, "{case}");
            if let Some(files) = out.metadata.first() {
                check!(files == service.files(), "{case}: queues what it serves");
                let expected =
                    MetadataFiles::build(BASE, copter_params(), &defaults).expect("short URI");
                check!(files == &expected, "{case}");
            }
            served = service.files().clone();
        }
    }
}
