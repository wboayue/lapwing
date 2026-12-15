use assert2::check;
use lapwing::FlightRegime;
use mavlink::common::{MISSION_ITEM_INT_DATA, MavCmd, MavFrame, MavMissionResult};

use super::*;

/// 34.884389 N, 120.4035 W, as `MISSION_ITEM_INT` scales them.
const LAT_E7: i32 = 348_843_890;
const LON_E7: i32 = -1_204_035_000;

const POINT: GlobalPoint = GlobalPoint {
    latitude_deg: 34.884389,
    longitude_deg: -120.4035,
};

const RELATIVE_20M: Altitude = Altitude {
    up_m: 20.0,
    frame: AltitudeFrame::AboveHome,
};

/// A `command` item at the test point, 20 m above home, params as QGC's Plan view defaults them
/// (param4 NaN).
fn item(command: MavCmd) -> MISSION_ITEM_INT_DATA {
    MISSION_ITEM_INT_DATA {
        command,
        frame: MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT,
        x: LAT_E7,
        y: LON_E7,
        z: 20.0,
        param4: f32::NAN,
        ..Default::default()
    }
}

/// `item(command)` with no position and `frame`, as QGC sends return to launch and the `DO_`
/// commands.
fn unplaced(command: MavCmd, param1: f32, param2: f32) -> MISSION_ITEM_INT_DATA {
    MISSION_ITEM_INT_DATA {
        x: 0,
        y: 0,
        z: 0.0,
        frame: MavFrame::MAV_FRAME_MISSION,
        param1,
        param2,
        ..item(command)
    }
}

#[test]
fn reads_each_command_it_flies() {
    use MavCmd as C;
    let rows = [
        (
            "takeoff",
            item(C::MAV_CMD_NAV_TAKEOFF),
            MissionItem::Takeoff {
                at: Some(POINT),
                altitude: RELATIVE_20M,
                heading_deg: None,
            },
        ),
        (
            "waypoint",
            MISSION_ITEM_INT_DATA {
                param1: 5.0,
                param2: 2.0,
                param4: 90.0,
                ..item(C::MAV_CMD_NAV_WAYPOINT)
            },
            MissionItem::Waypoint {
                at: POINT,
                altitude: RELATIVE_20M,
                hold_s: 5.0,
                acceptance_radius_m: Some(2.0),
                heading_deg: Some(90.0),
            },
        ),
        (
            "land",
            item(C::MAV_CMD_NAV_LAND),
            MissionItem::Land {
                at: Some(POINT),
                altitude: RELATIVE_20M,
                heading_deg: None,
            },
        ),
        (
            "return to launch",
            unplaced(C::MAV_CMD_NAV_RETURN_TO_LAUNCH, 0.0, 0.0),
            MissionItem::ReturnToLaunch,
        ),
        (
            "change ground speed",
            unplaced(C::MAV_CMD_DO_CHANGE_SPEED, 1.0, 8.0),
            MissionItem::ChangeSpeed {
                kind: SpeedKind::Ground,
                speed_mps: Some(8.0),
            },
        ),
        (
            "VTOL takeoff",
            item(C::MAV_CMD_NAV_VTOL_TAKEOFF),
            MissionItem::VtolTakeoff {
                at: Some(POINT),
                altitude: RELATIVE_20M,
                heading_deg: None,
            },
        ),
        (
            "VTOL land",
            item(C::MAV_CMD_NAV_VTOL_LAND),
            MissionItem::VtolLand {
                at: Some(POINT),
                altitude: RELATIVE_20M,
                heading_deg: None,
            },
        ),
        (
            "transition to plane",
            unplaced(C::MAV_CMD_DO_VTOL_TRANSITION, 4.0, 0.0),
            MissionItem::Transition(FlightRegime::Plane),
        ),
        (
            "transition to copter",
            unplaced(C::MAV_CMD_DO_VTOL_TRANSITION, 3.0, 0.0),
            MissionItem::Transition(FlightRegime::Copter),
        ),
        (
            "land start",
            unplaced(C::MAV_CMD_DO_LAND_START, 0.0, 0.0),
            MissionItem::LandStart,
        ),
    ];
    for (name, data, expected) in rows {
        check!(MissionItem::from_mavlink(&data) == Ok(expected), "{name}");
    }
}

#[test]
#[allow(deprecated)]
fn reads_the_optional_fields_as_their_defaults() {
    use MavCmd as C;
    let rows = [
        (
            "takeoff at (0, 0): where the vehicle is",
            MISSION_ITEM_INT_DATA {
                x: 0,
                y: 0,
                ..item(C::MAV_CMD_NAV_TAKEOFF)
            },
            MissionItem::Takeoff {
                at: None,
                altitude: RELATIVE_20M,
                heading_deg: None,
            },
        ),
        (
            "land at (0, 0): where the vehicle is",
            MISSION_ITEM_INT_DATA {
                x: 0,
                y: 0,
                ..item(C::MAV_CMD_NAV_LAND)
            },
            MissionItem::Land {
                at: None,
                altitude: RELATIVE_20M,
                heading_deg: None,
            },
        ),
        (
            "acceptance 0 (QGC's default): the service's default",
            MISSION_ITEM_INT_DATA {
                param2: 0.0,
                ..item(C::MAV_CMD_NAV_WAYPOINT)
            },
            MissionItem::Waypoint {
                at: POINT,
                altitude: RELATIVE_20M,
                hold_s: 0.0,
                acceptance_radius_m: None,
                heading_deg: None,
            },
        ),
        (
            "acceptance NaN: the default",
            MISSION_ITEM_INT_DATA {
                param2: f32::NAN,
                ..item(C::MAV_CMD_NAV_WAYPOINT)
            },
            MissionItem::Waypoint {
                at: POINT,
                altitude: RELATIVE_20M,
                hold_s: 0.0,
                acceptance_radius_m: None,
                heading_deg: None,
            },
        ),
        (
            "acceptance infinite: the default",
            MISSION_ITEM_INT_DATA {
                param2: f32::INFINITY,
                ..item(C::MAV_CMD_NAV_WAYPOINT)
            },
            MissionItem::Waypoint {
                at: POINT,
                altitude: RELATIVE_20M,
                hold_s: 0.0,
                acceptance_radius_m: None,
                heading_deg: None,
            },
        ),
        (
            "on the equator: a position",
            MISSION_ITEM_INT_DATA {
                x: 0,
                ..item(C::MAV_CMD_NAV_TAKEOFF)
            },
            MissionItem::Takeoff {
                at: Some(GlobalPoint {
                    latitude_deg: 0.0,
                    ..POINT
                }),
                altitude: RELATIVE_20M,
                heading_deg: None,
            },
        ),
        (
            "on the prime meridian: a position",
            MISSION_ITEM_INT_DATA {
                y: 0,
                ..item(C::MAV_CMD_NAV_TAKEOFF)
            },
            MissionItem::Takeoff {
                at: Some(GlobalPoint {
                    longitude_deg: 0.0,
                    ..POINT
                }),
                altitude: RELATIVE_20M,
                heading_deg: None,
            },
        ),
        (
            "the pole and the antimeridian: in range",
            MISSION_ITEM_INT_DATA {
                x: 900_000_000,
                y: 1_800_000_000,
                ..item(C::MAV_CMD_NAV_TAKEOFF)
            },
            MissionItem::Takeoff {
                at: Some(GlobalPoint {
                    latitude_deg: 90.0,
                    longitude_deg: 180.0,
                }),
                altitude: RELATIVE_20M,
                heading_deg: None,
            },
        ),
        (
            "speed -1: unchanged",
            unplaced(C::MAV_CMD_DO_CHANGE_SPEED, 0.0, -1.0),
            MissionItem::ChangeSpeed {
                kind: SpeedKind::Air,
                speed_mps: None,
            },
        ),
        (
            "mean sea level, _INT frame",
            MISSION_ITEM_INT_DATA {
                frame: MavFrame::MAV_FRAME_GLOBAL_INT,
                ..item(C::MAV_CMD_NAV_TAKEOFF)
            },
            MissionItem::Takeoff {
                at: Some(POINT),
                altitude: Altitude {
                    up_m: 20.0,
                    frame: AltitudeFrame::AboveMeanSeaLevel,
                },
                heading_deg: None,
            },
        ),
        (
            "relative, _INT frame",
            MISSION_ITEM_INT_DATA {
                frame: MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                ..item(C::MAV_CMD_NAV_TAKEOFF)
            },
            MissionItem::Takeoff {
                at: Some(POINT),
                altitude: RELATIVE_20M,
                heading_deg: None,
            },
        ),
    ];
    for (name, data, expected) in rows {
        check!(MissionItem::from_mavlink(&data) == Ok(expected), "{name}");
    }
}

#[test]
fn rejects_what_it_cannot_fly_with_the_ack_that_says_why() {
    use MavCmd as C;
    use MavMissionResult as R;
    let rows = [
        (
            "loiter",
            item(C::MAV_CMD_NAV_LOITER_UNLIM),
            R::MAV_MISSION_UNSUPPORTED,
        ),
        (
            "terrain frame",
            MISSION_ITEM_INT_DATA {
                frame: MavFrame::MAV_FRAME_GLOBAL_TERRAIN_ALT,
                ..item(C::MAV_CMD_NAV_WAYPOINT)
            },
            R::MAV_MISSION_UNSUPPORTED_FRAME,
        ),
        (
            "local frame land",
            MISSION_ITEM_INT_DATA {
                frame: MavFrame::MAV_FRAME_LOCAL_NED,
                ..item(C::MAV_CMD_NAV_LAND)
            },
            R::MAV_MISSION_UNSUPPORTED_FRAME,
        ),
        (
            "waypoint at (0, 0)",
            MISSION_ITEM_INT_DATA {
                x: 0,
                y: 0,
                ..item(C::MAV_CMD_NAV_WAYPOINT)
            },
            R::MAV_MISSION_INVALID_PARAM5_X,
        ),
        (
            "latitude past 90",
            MISSION_ITEM_INT_DATA {
                x: 900_000_001,
                ..item(C::MAV_CMD_NAV_WAYPOINT)
            },
            R::MAV_MISSION_INVALID_PARAM5_X,
        ),
        (
            "longitude past 180",
            MISSION_ITEM_INT_DATA {
                y: 1_800_000_001,
                ..item(C::MAV_CMD_NAV_WAYPOINT)
            },
            R::MAV_MISSION_INVALID_PARAM6_Y,
        ),
        (
            "NaN altitude",
            MISSION_ITEM_INT_DATA {
                z: f32::NAN,
                ..item(C::MAV_CMD_NAV_TAKEOFF)
            },
            R::MAV_MISSION_INVALID_PARAM7,
        ),
        (
            "infinite altitude",
            MISSION_ITEM_INT_DATA {
                z: f32::INFINITY,
                ..item(C::MAV_CMD_NAV_WAYPOINT)
            },
            R::MAV_MISSION_INVALID_PARAM7,
        ),
        (
            "negative hold",
            MISSION_ITEM_INT_DATA {
                param1: -1.0,
                ..item(C::MAV_CMD_NAV_WAYPOINT)
            },
            R::MAV_MISSION_INVALID_PARAM1,
        ),
        (
            "infinite hold",
            MISSION_ITEM_INT_DATA {
                param1: f32::INFINITY,
                ..item(C::MAV_CMD_NAV_WAYPOINT)
            },
            R::MAV_MISSION_INVALID_PARAM1,
        ),
        (
            "NaN hold",
            MISSION_ITEM_INT_DATA {
                param1: f32::NAN,
                ..item(C::MAV_CMD_NAV_WAYPOINT)
            },
            R::MAV_MISSION_INVALID_PARAM1,
        ),
        (
            "speed type 4",
            unplaced(C::MAV_CMD_DO_CHANGE_SPEED, 4.0, 5.0),
            R::MAV_MISSION_INVALID_PARAM1,
        ),
        (
            "NaN speed",
            unplaced(C::MAV_CMD_DO_CHANGE_SPEED, 1.0, f32::NAN),
            R::MAV_MISSION_INVALID_PARAM2,
        ),
        (
            "infinite speed",
            unplaced(C::MAV_CMD_DO_CHANGE_SPEED, 1.0, f32::INFINITY),
            R::MAV_MISSION_INVALID_PARAM2,
        ),
        (
            "VTOL state 1",
            unplaced(C::MAV_CMD_DO_VTOL_TRANSITION, 1.0, 0.0),
            R::MAV_MISSION_INVALID_PARAM1,
        ),
    ];
    for (name, data, result) in rows {
        let read = MissionItem::from_mavlink(&data);
        check!(
            read.map_err(|e| e.result()) == Err(result),
            "{name}: {read:?}"
        );
    }
}

#[test]
fn numbers_each_invalid_param_as_its_ack_does() {
    use MavMissionResult as R;
    let results = [
        R::MAV_MISSION_INVALID_PARAM1,
        R::MAV_MISSION_INVALID_PARAM2,
        R::MAV_MISSION_INVALID_PARAM3,
        R::MAV_MISSION_INVALID_PARAM4,
        R::MAV_MISSION_INVALID_PARAM5_X,
        R::MAV_MISSION_INVALID_PARAM6_Y,
        R::MAV_MISSION_INVALID_PARAM7,
    ];
    for (param, result) in (1..).zip(results) {
        let error = ItemError::InvalidParam { param, reason: "" };
        check!(error.result() == result, "param{param}");
    }
}

#[test]
fn writes_back_what_it_reads() {
    use MavCmd as C;
    let items = [
        item(C::MAV_CMD_NAV_TAKEOFF),
        MISSION_ITEM_INT_DATA {
            x: 0,
            y: 0,
            ..item(C::MAV_CMD_NAV_TAKEOFF)
        },
        MISSION_ITEM_INT_DATA {
            param1: 3.0,
            param2: 1.5,
            param4: 45.0,
            frame: MavFrame::MAV_FRAME_GLOBAL,
            ..item(C::MAV_CMD_NAV_WAYPOINT)
        },
        MISSION_ITEM_INT_DATA {
            z: 25.0,
            frame: MavFrame::MAV_FRAME_GLOBAL,
            ..item(C::MAV_CMD_NAV_LAND)
        },
        unplaced(C::MAV_CMD_NAV_RETURN_TO_LAUNCH, 0.0, 0.0),
        unplaced(C::MAV_CMD_DO_CHANGE_SPEED, 0.0, 12.0),
        unplaced(C::MAV_CMD_DO_CHANGE_SPEED, 1.0, 6.0),
        unplaced(C::MAV_CMD_DO_CHANGE_SPEED, 2.0, -1.0),
        unplaced(C::MAV_CMD_DO_CHANGE_SPEED, 3.0, 1.0),
        item(C::MAV_CMD_NAV_VTOL_TAKEOFF),
        item(C::MAV_CMD_NAV_VTOL_LAND),
        unplaced(C::MAV_CMD_DO_VTOL_TRANSITION, 3.0, 0.0),
        unplaced(C::MAV_CMD_DO_VTOL_TRANSITION, 4.0, 0.0),
        unplaced(C::MAV_CMD_DO_LAND_START, 0.0, 0.0),
    ];
    for (seq, data) in (0..).zip(items) {
        let read = MissionItem::from_mavlink(&data).expect("a supported item");
        let written = read.to_mavlink(seq);
        check!(written.seq == seq);
        check!(written.mission_type == MavMissionType::MAV_MISSION_TYPE_MISSION);
        check!(written.autocontinue == 1);
        check!(
            MissionItem::from_mavlink(&written) == Ok(read),
            "{:?}",
            data.command
        );
        check!(
            (written.x, written.y) == (data.x, data.y),
            "{:?}",
            data.command
        );
        check!(written.frame == data.frame, "{:?}", data.command);
        check!(written.z == data.z, "{:?}", data.command);
    }
}
