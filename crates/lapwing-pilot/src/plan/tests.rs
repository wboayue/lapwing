use assert2::{assert, check};
use lapwing_mavlink::mission::{Altitude, AltitudeFrame, GlobalPoint, SpeedKind};

use super::*;

/// A plan as QGC 4 saves one for a generic multirotor: takeoff, two waypoints, a speed change,
/// and a return, with its planned home and speeds.
const QGC_PLAN: &str = r#"{
    "fileType": "Plan",
    "geoFence": {"circles": [], "polygons": [], "version": 2},
    "groundStation": "QGroundControl",
    "mission": {
        "cruiseSpeed": 15,
        "firmwareType": 0,
        "globalPlanAltitudeMode": 1,
        "hoverSpeed": 5,
        "items": [
            {"AMSLAltAboveTerrain": null, "Altitude": 10, "AltitudeMode": 1,
             "autoContinue": true, "command": 22, "doJumpId": 1, "frame": 3,
             "params": [0, 0, 0, null, 34.884389, -120.4035, 10], "type": "SimpleItem"},
            {"AMSLAltAboveTerrain": null, "Altitude": 12, "AltitudeMode": 1,
             "autoContinue": true, "command": 16, "doJumpId": 2, "frame": 3,
             "params": [2, 0, 0, null, 34.8846, -120.4033, 12], "type": "SimpleItem"},
            {"autoContinue": true, "command": 178, "doJumpId": 3, "frame": 2,
             "params": [1, 3, -1, 0, 0, 0, 0], "type": "SimpleItem"},
            {"AMSLAltAboveTerrain": null, "Altitude": 40, "AltitudeMode": 2,
             "autoContinue": true, "command": 16, "doJumpId": 4, "frame": 0,
             "params": [0, 1.5, 0, 90, 34.8847, -120.4036, 40], "type": "SimpleItem"},
            {"autoContinue": true, "command": 20, "doJumpId": 5, "frame": 2,
             "params": [0, 0, 0, 0, 0, 0, 0], "type": "SimpleItem"}
        ],
        "plannedHomePosition": [34.884389, -120.4035, 0],
        "vehicleType": 2,
        "version": 2
    },
    "rallyPoints": {"points": [], "version": 2},
    "version": 1
}"#;

fn above_home(up_m: f32) -> Altitude {
    Altitude {
        up_m,
        frame: AltitudeFrame::AboveHome,
    }
}

#[test]
fn reads_a_qgc_plan_item_by_item() {
    let items = parse(QGC_PLAN.as_bytes()).expect("a plan");
    assert!(items.len() == 5);
    check!(
        items[0]
            == MissionItem::Takeoff {
                at: Some(GlobalPoint {
                    latitude_deg: 34.884389,
                    longitude_deg: -120.4035,
                }),
                altitude: above_home(10.0),
                heading_deg: None,
            }
    );
    check!(
        items[1]
            == MissionItem::Waypoint {
                at: GlobalPoint {
                    latitude_deg: 34.8846,
                    longitude_deg: -120.4033,
                },
                altitude: above_home(12.0),
                hold_s: 2.0,
                acceptance_radius_m: None,
                heading_deg: None,
            }
    );
    check!(
        items[2]
            == MissionItem::ChangeSpeed {
                kind: SpeedKind::Ground,
                speed_mps: Some(3.0),
            }
    );
    check!(
        items[3]
            == MissionItem::Waypoint {
                at: GlobalPoint {
                    latitude_deg: 34.8847,
                    longitude_deg: -120.4036,
                },
                altitude: Altitude {
                    up_m: 40.0,
                    frame: AltitudeFrame::AboveMeanSeaLevel,
                },
                hold_s: 0.0,
                acceptance_radius_m: Some(1.5),
                heading_deg: Some(90.0),
            }
    );
    check!(items[4] == MissionItem::ReturnToLaunch);
}

/// QGC's plan with `items` as its mission's items.
fn plan_of(items: &str) -> String {
    format!(r#"{{"fileType": "Plan", "mission": {{"version": 2, "items": [{items}]}}}}"#)
}

fn simple(command: u16, frame: u8, params: &str) -> String {
    format!(
        r#"{{"type": "SimpleItem", "command": {command}, "frame": {frame}, "params": [{params}]}}"#
    )
}

#[test]
fn reads_an_empty_mission_and_skips_what_it_does_not_fly_on() {
    // (case, file)
    let cases = [
        ("no items", plan_of("")),
        (
            "empty fence and rally lists",
            r#"{"fileType": "Plan", "mission": {"version": 2, "items": []},
                "geoFence": {"circles": [], "polygons": []}, "rallyPoints": {"points": []}}"#
                .to_owned(),
        ),
        (
            "fence and rally without lists",
            r#"{"fileType": "Plan", "mission": {"version": 2, "items": []},
                "geoFence": {}, "rallyPoints": {}}"#
                .to_owned(),
        ),
    ];
    for (case, file) in cases {
        check!(parse(file.as_bytes()) == Ok(Vec::new()), "{case}");
    }
}

#[test]
fn null_or_absent_coordinates_take_off_where_the_vehicle_is() {
    for params in ["0, 0, 0, null, null, null, 10", "0, 0, 0, null, 0, 0, 10"] {
        let items = parse(plan_of(&simple(22, 3, params)).as_bytes());
        check!(
            items
                == Ok(vec![MissionItem::Takeoff {
                    at: None,
                    altitude: above_home(10.0),
                    heading_deg: None,
                }]),
            "{params}"
        );
    }
}

#[test]
fn refuses_what_it_does_not_fly() {
    let item = |index, reason: &str| PlanError::Item {
        index,
        reason: reason.to_owned(),
    };
    let waypoint = simple(16, 3, "0, 0, 0, null, 34.8846, -120.4033, 12");
    // (case, file, error)
    let cases = [
        (
            "not JSON",
            "{".to_owned(),
            PlanError::Json("EOF while parsing an object at line 1 column 1".to_owned()),
        ),
        (
            "no mission",
            r#"{"fileType": "Plan"}"#.to_owned(),
            PlanError::Json("missing field `mission` at line 1 column 20".to_owned()),
        ),
        (
            "another file type",
            r#"{"fileType": "GeoFence", "mission": {"version": 2, "items": []}}"#.to_owned(),
            PlanError::FileType("GeoFence".to_owned()),
        ),
        (
            "mission version 1",
            r#"{"fileType": "Plan", "mission": {"version": 1, "items": []}}"#.to_owned(),
            PlanError::Version(1),
        ),
        (
            "a survey",
            plan_of(&format!(
                r#"{waypoint}, {{"type": "ComplexItem", "complexItemType": "survey"}}"#
            )),
            PlanError::Complex {
                index: 1,
                kind: "survey".to_owned(),
            },
        ),
        (
            "an item of no type",
            plan_of(r#"{"command": 16}"#),
            item(0, "type None, not a SimpleItem"),
        ),
        (
            "a simple item without params",
            plan_of(r#"{"type": "SimpleItem", "command": 16, "frame": 3}"#),
            item(0, "missing field `params`"),
        ),
        (
            "six params",
            plan_of(&simple(16, 3, "0, 0, 0, 0, 34.8, -120.4")),
            item(0, "6 params, not 7"),
        ),
        (
            "a command MAVLink doesn't have",
            plan_of(&simple(65_000, 3, "0, 0, 0, 0, 0, 0, 0")),
            item(0, "unknown command 65000"),
        ),
        (
            "a frame MAVLink doesn't have",
            plan_of(&simple(16, 200, "0, 0, 0, 0, 34.8, -120.4, 10")),
            item(0, "unknown frame 200"),
        ),
        (
            "a command this pilot doesn't fly (DO_JUMP)",
            plan_of(&format!(
                "{waypoint}, {}",
                simple(177, 2, "1, 3, 0, 0, 0, 0, 0")
            )),
            item(1, "unsupported command MAV_CMD_DO_JUMP"),
        ),
        (
            "a terrain frame",
            plan_of(&simple(16, 10, "0, 0, 0, 0, 34.8, -120.4, 10")),
            item(0, "unsupported frame MAV_FRAME_GLOBAL_TERRAIN_ALT"),
        ),
        (
            "a latitude past i32 degrees e7",
            plan_of(&simple(16, 3, "0, 0, 0, 0, 1000, -120.4, 10")),
            item(0, "invalid param5: latitude beyond ±90°"),
        ),
        (
            "a null altitude",
            plan_of(&simple(16, 3, "0, 0, 0, 0, 34.8, -120.4, null")),
            item(0, "invalid param7: altitude not finite"),
        ),
    ];
    for (case, file, error) in cases {
        check!(parse(file.as_bytes()) == Err(error), "{case}");
    }
}

#[test]
fn reads_every_plan_in_flights() {
    let flights = concat!(env!("CARGO_MANIFEST_DIR"), "/../../flights");
    let mut read = 0;
    for entry in std::fs::read_dir(flights).expect("flights/ is there") {
        let path = entry.expect("a directory entry").path();
        if path.extension().is_some_and(|e| e == "plan") {
            let items = parse(&std::fs::read(&path).expect("the plan is readable"));
            check!(items.is_ok_and(|i| !i.is_empty()), "{path:?}");
            read += 1;
        }
    }
    check!(read > 0);
}

#[test]
fn refuses_a_fence_or_rally_points_it_would_not_fly() {
    let base = r#""fileType": "Plan", "mission": {"version": 2, "items": []}"#;
    // (case, file, error)
    let cases = [
        (
            "a fence polygon",
            format!(r#"{{{base}, "geoFence": {{"circles": [], "polygons": [{{}}]}}}}"#),
            PlanError::Unflown("a geofence"),
        ),
        (
            "a fence circle",
            format!(r#"{{{base}, "geoFence": {{"circles": [{{}}], "polygons": []}}}}"#),
            PlanError::Unflown("a geofence"),
        ),
        (
            "a rally point",
            format!(r#"{{{base}, "rallyPoints": {{"points": [[34.8, -120.4, 10]]}}}}"#),
            PlanError::Unflown("rally points"),
        ),
    ];
    for (case, file, error) in cases {
        check!(parse(file.as_bytes()) == Err(error), "{case}");
    }
}

#[test]
fn refuses_more_items_than_a_mission_numbers() {
    let item = simple(20, 2, "0, 0, 0, 0, 0, 0, 0");
    let items = vec![item.as_str(); usize::from(u16::MAX) + 1].join(",");
    check!(parse(plan_of(&items).as_bytes()) == Err(PlanError::TooLong(65_536)));
    let items = vec![item.as_str(); usize::from(u16::MAX)].join(",");
    check!(parse(plan_of(&items).as_bytes()).map(|i| i.len()) == Ok(65_535));
}

#[test]
fn says_which_item_is_wrong() {
    let error = PlanError::Complex {
        index: 3,
        kind: "CorridorScan".to_owned(),
    };
    check!(
        error.to_string() == "item 3: a CorridorScan complex item; this flies only simple items"
    );
    check!(
        PlanError::Unflown("rally points").to_string()
            == "the plan has rally points, which this pilot doesn't fly"
    );
}
