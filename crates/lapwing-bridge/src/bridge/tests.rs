use std::time::{Duration, Instant};

use assert2::{assert, check};
use lapwing::guidance::copter::{CopterGuidance, CopterGuidanceConfig};
use lapwing::mixers::TableMixer;
use lapwing::params::Params;
use lapwing::stabilizers::copter::{CopterStabilizer, CopterStabilizerConfig};
use lapwing::testing::{ConstantCommander, NullVehicle};
use lapwing::{
    Command, ControlInput, FlightLoop, FlightMode, FlightModeReport, FlightRegime, LandCommand,
    Saturation, TelemetryPublisher, Vec2, VehicleState,
};
use lapwing_link::fc::FcLink;
use lapwing_link::loopback::{Loopback, LoopbackLink};
use lapwing_link::publisher::LinkPublisher;
use lapwing_link::{MAX_FRAME_LEN, Output, ParamRequest, RecvMessage, SendMessage, Uplink};
use mavlink::{Message, MessageData};

use super::*;
use crate::test_support::{
    GCS, at_altitude, earth, heartbeat, heartbeat_home, home_at, home_zs, landed_states, param,
    param_value_of, read_index, relative_altitudes_m, request_list, set, throttles, vtol_states,
};

/// A bridge whose flight controller is up, with params `A` (index 0) = 1.0 and `B` = 2.0 cached.
fn bridge_with_params(now: Instant) -> Bridge {
    let mut bridge = Bridge::new(BridgeConfig::default());
    let mut out = Outbox::default();
    bridge.on_downlink(&heartbeat(false), now, &mut out);
    bridge.on_downlink(&Downlink::Param(param("A", 1.0, 0, 2)), now, &mut out);
    bridge.on_downlink(&Downlink::Param(param("B", 2.0, 1, 2)), now, &mut out);
    bridge
}

#[test]
fn ignores_mavlink_addressed_elsewhere() {
    // (case, target system, target component, handled)
    let cases = [
        ("the flight controller", 1, 1, true),
        ("broadcast component", 1, 0, true),
        ("broadcast system", 0, 1, true),
        ("another system", 2, 1, false),
        ("another component", 1, 191, false),
    ];
    for (case, target_system, target_component, handled) in cases {
        let mut bridge = Bridge::new(BridgeConfig::default());
        let mut out = Outbox::default();
        let msg = MavMessage::PARAM_REQUEST_LIST(PARAM_REQUEST_LIST_DATA {
            target_system,
            target_component,
        });
        bridge.on_mavlink(&GCS, &msg, Instant::now(), &mut out);
        check!(!out.to_fc.is_empty() == handled, "{case}");
    }
}

#[test]
fn heartbeats_only_while_the_flight_controller_is_alive() {
    let config = BridgeConfig::default();
    let t0 = Instant::now();
    let mut bridge = Bridge::new(config);
    let mut out = Outbox::default();
    let mut heartbeats_at = |bridge: &mut Bridge, at: Instant| {
        bridge.poll(at, &mut out);
        let n = out.to_gcs.len();
        out.to_gcs.clear();
        n
    };

    check!(
        heartbeats_at(&mut bridge, t0) == 0,
        "no flight controller yet"
    );
    bridge.on_downlink(&heartbeat(true), t0, &mut Outbox::default());
    check!(heartbeats_at(&mut bridge, t0) == 1, "right away");
    check!(
        heartbeats_at(&mut bridge, t0 + config.fc_timeout) == 0,
        "timed out"
    );
}

/// A level `SET_ATTITUDE_TARGET` for `target_system`.
fn attitude_target(target_system: u8) -> MavMessage {
    MavMessage::SET_ATTITUDE_TARGET(SET_ATTITUDE_TARGET_DATA {
        target_system,
        target_component: 1,
        q: [1.0, 0.0, 0.0, 0.0],
        thrust: 0.5,
        ..Default::default()
    })
}

#[test]
fn routes_each_message_to_its_service() {
    let mission_list = MavMessage::MISSION_REQUEST_LIST(MISSION_REQUEST_LIST_DATA {
        target_system: 1,
        target_component: 1,
        mission_type: MavMissionType::MAV_MISSION_TYPE_MISSION,
    });
    let mission_count = |target_component| {
        MavMessage::MISSION_COUNT(MISSION_COUNT_DATA {
            count: 1,
            target_system: 1,
            target_component,
            mission_type: MavMissionType::MAV_MISSION_TYPE_MISSION,
            opaque_id: 0,
        })
    };
    let mission_item = MavMessage::MISSION_ITEM_INT(MISSION_ITEM_INT_DATA {
        target_system: 1,
        target_component: 1,
        ..Default::default()
    });
    let mission_request = MavMessage::MISSION_REQUEST_INT(MISSION_REQUEST_INT_DATA {
        target_system: 1,
        target_component: 1,
        ..Default::default()
    });
    let mission_ack = MavMessage::MISSION_ACK(MISSION_ACK_DATA {
        target_system: 1,
        target_component: 1,
        ..Default::default()
    });
    let mission_clear = MavMessage::MISSION_CLEAR_ALL(MISSION_CLEAR_ALL_DATA {
        target_system: 1,
        target_component: 1,
        mission_type: MavMissionType::MAV_MISSION_TYPE_MISSION,
    });
    let command = MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
        command: MavCmd::MAV_CMD_COMPONENT_ARM_DISARM,
        target_system: 1,
        target_component: 1,
        ..Default::default()
    });
    // (case, message, uplinks sent, MAVLink message names sent)
    let cases = [
        ("list: params", request_list(), 1, vec![]),
        (
            "read: params, from the cache",
            MavMessage::PARAM_REQUEST_READ(read_index(0)),
            0,
            vec!["PARAM_VALUE"],
        ),
        (
            "set: params",
            MavMessage::PARAM_SET(set("A", 3.0, MavParamType::MAV_PARAM_TYPE_REAL32)),
            1,
            vec![],
        ),
        (
            "mission list: missions",
            mission_list,
            0,
            vec!["MISSION_COUNT"],
        ),
        (
            "mission count: missions",
            mission_count(1),
            0,
            vec!["MISSION_REQUEST_INT"],
        ),
        (
            "mission count for another component: ignored",
            mission_count(2),
            0,
            vec![],
        ),
        (
            "mission item with no upload: missions, ignored",
            mission_item,
            0,
            vec![],
        ),
        (
            "mission request past the plan: missions",
            mission_request,
            0,
            vec!["MISSION_ACK"],
        ),
        ("mission ack: missions", mission_ack, 0, vec![]),
        (
            "mission clear: missions",
            mission_clear,
            0,
            vec!["MISSION_ACK"],
        ),
        ("command: connect", command, 0, vec!["COMMAND_ACK"]),
        ("attitude target: setpoints", attitude_target(1), 1, vec![]),
        (
            "attitude target for another system: ignored",
            attitude_target(2),
            0,
            vec![],
        ),
        (
            "unrouted message: ignored",
            MavMessage::HEARTBEAT(HEARTBEAT_DATA::default()),
            0,
            vec![],
        ),
    ];
    for (case, msg, uplinks, sent) in cases {
        let mut bridge = bridge_with_params(Instant::now());
        let mut out = Outbox::default();
        bridge.on_mavlink(&GCS, &msg, Instant::now(), &mut out);
        check!(out.to_fc.len() == uplinks, "{case}");
        check!(
            out.to_gcs
                .iter()
                .map(|m| m.message_name())
                .collect::<Vec<_>>()
                == sent,
            "{case}"
        );
    }
}

#[test]
fn refills_the_cache_whenever_the_flight_controller_appears() {
    let config = BridgeConfig::default();
    let t0 = Instant::now();
    let mut bridge = bridge_with_params(t0);
    let list = [Uplink::Param(ParamRequest::List)];
    let mut out = Outbox::default();

    bridge.on_downlink(&heartbeat(false), t0 + Duration::from_millis(200), &mut out);
    check!(out.to_fc.is_empty(), "still alive: no new listing");

    let back = t0 + Duration::from_millis(200) + config.fc_timeout;
    bridge.on_downlink(&heartbeat(false), back, &mut out);
    check!(out.to_fc == list, "back after a timeout: list again");

    bridge.on_mavlink(
        &GCS,
        &MavMessage::PARAM_REQUEST_READ(read_index(0)),
        Instant::now(),
        &mut out,
    );
    check!(out.to_gcs.is_empty(), "cache cleared");
}

#[test]
fn takes_state_only_while_the_flight_controller_is_alive_with_its_arm_state() {
    let config = BridgeConfig {
        earth: Some(earth()),
        ..BridgeConfig::default()
    };
    let at = |altitude_m| Downlink::State(at_altitude(altitude_m));
    let homes = |out: &Outbox| home_zs(&out.to_gcs);
    let t0 = Instant::now();
    let ms = Duration::from_millis;
    let mut bridge = Bridge::new(config);
    let mut out = Outbox::default();

    bridge.on_downlink(&at(5.0), t0, &mut out);
    bridge.poll(t0, &mut out);
    check!(
        out.to_gcs.is_empty(),
        "no flight controller yet: state ignored"
    );

    bridge.on_downlink(&heartbeat_home(false, home_at(10.0)), t0, &mut out);
    bridge.on_downlink(&at(10.0), t0, &mut out);
    out = Outbox::default();
    bridge.poll(t0, &mut out);
    check!(homes(&out) == [-10.0], "the heartbeat's home");

    // The heartbeat's home reaches the state service: the arming moved it.
    bridge.on_downlink(&heartbeat_home(true, home_at(12.0)), t0 + ms(10), &mut out);
    bridge.on_downlink(&at(12.0), t0 + ms(10), &mut out);
    out = Outbox::default();
    bridge.poll(t0 + ms(10), &mut out);
    check!(
        homes(&out) == [-12.0],
        "armed: the flight controller's new home"
    );

    let gone = t0 + ms(10) + config.fc_timeout;
    out = Outbox::default();
    bridge.on_downlink(&at(20.0), gone, &mut out);
    bridge.poll(gone, &mut out);
    check!(out.to_gcs.is_empty(), "timed out: nothing sent");
}

/// One flight-controller tick's telemetry: `armed`, at `position_m` (north/east/up).
fn fc_tick(armed: bool, position_m: [f32; 3]) -> lapwing_link::Record {
    lapwing_link::Record {
        tick: 0,
        time: Duration::ZERO,
        dt: Duration::from_millis(4),
        elapsed: Duration::from_millis(4),
        armed,
        command: Command::default(),
        setpoint: lapwing::Setpoint::Attitude(Default::default()),
        state: VehicleState {
            position_m: position_m.into(),
            ..Default::default()
        },
        control: Default::default(),
        actuators: Default::default(),
        saturation: Saturation::default(),
        failsafe: None,
        flight_mode: FlightModeReport::default(),
        wind: None,
        landed: None,
        estimator_health: None,
        crashed: false,
    }
}

#[test]
fn a_bridge_restarted_in_flight_reports_the_home_of_the_arming() {
    const TICK: Duration = Duration::from_millis(4);
    let config = BridgeConfig {
        earth: Some(earth()),
        ..BridgeConfig::default()
    };
    let loopback = Loopback::<64>::new();
    let (mut companion, fc_end) = loopback.split();
    let (_, tx) = fc_end.into_halves();
    let mut publisher = LinkPublisher::new(tx, Default::default());
    let t0 = Instant::now();
    let mut now = t0;
    // One flight-controller tick, then the bridge's handling of what it sent and a poll.
    let mut step = |bridge: &mut Bridge, armed, position_m| {
        now += TICK;
        publisher.publish(&fc_tick(armed, position_m).telemetry());
        let mut buf = [0u8; MAX_FRAME_LEN];
        let mut out = Outbox::default();
        while let Some(msg) = companion.recv_message::<Downlink>(&mut buf).expect("valid") {
            bridge.on_downlink(&msg, now, &mut out);
        }
        bridge.poll(now, &mut out);
        out.to_gcs
    };

    // Carried to the pad at 1 m disarmed, armed at 2 m (home), climbed to 12 m.
    let mut bridge = Bridge::new(config);
    for _ in 0..10 {
        step(&mut bridge, false, [5.0, 0.0, 1.0]);
    }
    for altitude_m in [2.0, 2.0, 4.0, 8.0, 12.0] {
        step(&mut bridge, true, [3.0, 0.0, altitude_m]);
    }

    // The bridge restarts in the hover: fresh services, the flight controller unaware.
    let mut bridge = Bridge::new(config);
    let mut sent = Vec::new();
    for _ in 0..100 {
        sent.extend(step(&mut bridge, true, [3.0, 0.0, 12.0]));
    }
    let homes: Vec<_> = sent
        .iter()
        .filter_map(|m| match m {
            MavMessage::HOME_POSITION(d) => Some((d.x, d.y, d.z)),
            _ => None,
        })
        .collect();
    check!(!homes.is_empty());
    check!(
        homes.iter().all(|home| *home == (3.0, 0.0, -2.0)),
        "the arming's home, not the hover: {homes:?}"
    );
    let relative_m = relative_altitudes_m(&sent);
    check!(!relative_m.is_empty());
    check!(
        relative_m.iter().all(|m| *m == 10.0),
        "height above the arming's home: {relative_m:?}"
    );
}

#[test]
fn takes_control_output_only_while_the_flight_controller_is_alive() {
    let output = Downlink::Output(Output {
        thrust: 0.4,
        saturation: Saturation::default(),
    });
    let t0 = Instant::now();
    let mut bridge = Bridge::new(BridgeConfig::default());
    let mut out = Outbox::default();

    bridge.on_downlink(&output, t0, &mut out);
    bridge.on_downlink(&heartbeat(true), t0, &mut out);
    bridge.on_downlink(&Downlink::State(at_altitude(10.0)), t0, &mut out);
    bridge.poll(t0, &mut out);
    check!(
        throttles(&out.to_gcs) == [0],
        "no flight controller yet: output ignored"
    );

    bridge.on_downlink(&output, t0, &mut out);
    out = Outbox::default();
    bridge.poll(t0 + Duration::from_secs(1), &mut out);
    check!(throttles(&out.to_gcs) == [40]);
}

#[test]
fn first_heartbeat_lists_params() {
    let mut bridge = Bridge::new(BridgeConfig::default());
    let mut out = Outbox::default();
    bridge.on_downlink(&heartbeat(false), Instant::now(), &mut out);
    check!(out.to_fc == [Uplink::Param(ParamRequest::List)]);
}

type FcLoop<'a> = FlightLoop<
    ConstantCommander,
    NullVehicle,
    CopterGuidance,
    CopterStabilizer,
    TableMixer<4>,
    LinkPublisher<'a, lapwing_link::loopback::LoopbackTx<'a, 64>>,
>;

/// Runs the bridge against a real flight-controller link stack (router, param server, link
/// publisher, flight loop) over a loopback, until `done` holds for the ground-station messages
/// collected so far.
fn exchange(
    bridge: &mut Bridge,
    companion: &mut LoopbackLink<'_, 64>,
    fc: &mut impl FnMut(),
    gcs: &mut Vec<MavMessage>,
    done: &dyn Fn(&[MavMessage]) -> bool,
) {
    let mut buf = [0u8; MAX_FRAME_LEN];
    let mut out = Outbox::default();
    for _ in 0..10_000 {
        let now = Instant::now();
        fc();
        while let Some(msg) = companion.recv_message::<Downlink>(&mut buf).expect("valid") {
            bridge.on_downlink(&msg, now, &mut out);
        }
        bridge.poll(now, &mut out);
        for msg in out.to_fc.drain(..) {
            companion.send_message(&msg, &mut buf).expect("sends");
        }
        gcs.append(&mut out.to_gcs);
        if done(gcs) {
            return;
        }
    }
    panic!("no answer after 10k ticks");
}

#[test]
fn ground_station_lists_and_sets_flight_controller_params() {
    const DT: Duration = Duration::from_millis(4);
    let loopback = Loopback::<64>::new();
    let (mut companion, fc_end) = loopback.split();
    let (rx, tx) = fc_end.into_halves();
    let mut fc_link = FcLink::<16, 8>::new();
    let (mut poller, telemetry) = fc_link.wire(rx, tx);
    let mut flight_loop: FcLoop = FlightLoop::new(
        ConstantCommander::new(Command::default()),
        NullVehicle::new(),
        CopterGuidance::new(CopterGuidanceConfig::default()),
        CopterStabilizer::new(CopterStabilizerConfig::default()),
        TableMixer::quad_x(),
        telemetry,
    );
    let count = flight_loop.param_count();
    let default_imax = flight_loop.param("STAB_RATE_IMAX").expect("exists");
    flight_loop.prime();
    let mut fc = || {
        // One tick, as `RealTimeRunner::run_with` runs it.
        poller.poll(&mut flight_loop).expect("link up");
        flight_loop.step(DT);
    };
    let mut bridge = Bridge::new(BridgeConfig::default());
    let mut gcs = Vec::new();
    let param_values =
        |gcs: &[MavMessage]| gcs.iter().filter_map(param_value_of).collect::<Vec<_>>();

    // The first heartbeat lists params into the cache (and out to the ground station).
    exchange(&mut bridge, &mut companion, &mut fc, &mut gcs, &|gcs| {
        param_values(gcs).len() >= count
    });
    let listing = param_values(&gcs);
    check!(listing.len() == count);
    for (i, (_, _, index, total)) in listing.iter().enumerate() {
        check!(usize::from(*index) == i);
        check!(usize::from(*total) == count);
    }
    check!(
        gcs.iter()
            .any(|msg| matches!(msg, MavMessage::HEARTBEAT(_)))
    );

    // QGC re-reads an index it missed: served from the cache.
    gcs.clear();
    let mut out = Outbox::default();
    bridge.on_mavlink(
        &GCS,
        &MavMessage::PARAM_REQUEST_READ(read_index(3)),
        Instant::now(),
        &mut out,
    );
    check!(param_values(&out.to_gcs) == [listing[3].clone()]);

    // (case, set, echoed value)
    let cases = [
        (
            "accepted degree param echoes the value sent",
            "STAB_ATT_AMAX_X",
            30.0,
            30.0,
        ),
        (
            "rejected value echoes the current value",
            "STAB_RATE_IMAX",
            -1.0,
            default_imax,
        ),
    ];
    for (case, name, value, echoed) in cases {
        gcs.clear();
        let mut out = Outbox::default();
        bridge.on_mavlink(
            &GCS,
            &MavMessage::PARAM_SET(set(name, value, MavParamType::MAV_PARAM_TYPE_REAL32)),
            Instant::now(),
            &mut out,
        );
        for msg in out.to_fc.drain(..) {
            companion
                .send_message(&msg, &mut [0u8; MAX_FRAME_LEN])
                .expect("sends");
        }
        exchange(&mut bridge, &mut companion, &mut fc, &mut gcs, &|gcs| {
            !param_values(gcs).is_empty()
        });
        let (echo_name, echo_value, index, _) = param_values(&gcs).remove(0);
        check!(echo_name == name, "{case}");
        check!(echo_value == echoed, "{case}");
        let listed = listing.iter().find(|(n, ..)| n == name).expect("listed");
        check!(index == listed.2, "{case}: the echo keeps the listed index");
    }

    drop(fc);
    let stored = flight_loop.param("STAB_ATT_AMAX_X").expect("exists");
    assert!((stored - 30.0).abs() < 1e-4);
}

/// `MAV_CMD_PREFLIGHT_STORAGE` with param1 2: QGC's "Reset all to firmware's defaults".
fn reset_all() -> MavMessage {
    MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
        command: MavCmd::MAV_CMD_PREFLIGHT_STORAGE,
        param1: 2.0,
        param2: -1.0,
        target_system: 1,
        target_component: 1,
        ..Default::default()
    })
}

/// `REQUEST_MESSAGE` for `COMPONENT_METADATA`, as QGC sends it while connecting.
fn request_metadata() -> MavMessage {
    MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
        command: MavCmd::MAV_CMD_REQUEST_MESSAGE,
        param1: COMPONENT_METADATA_DATA::ID as f32,
        target_system: 1,
        target_component: 1,
        ..Default::default()
    })
}

/// The flight controller reports the airframe's values as defaults: QGC's metadata carries
/// them once the listing completes, and its "Reset all" sets each changed param back.
#[test]
fn points_qgc_to_the_airframe_defaults_and_resets_to_them() {
    const DT: Duration = Duration::from_millis(4);
    const GAIN: &str = "STAB_RATE_RLL_P";
    let loopback = Loopback::<64>::new();
    let (mut companion, fc_end) = loopback.split();
    let (rx, tx) = fc_end.into_halves();
    let mut fc_link = FcLink::<16, 8>::new();
    let (mut poller, telemetry) = fc_link.wire(rx, tx);
    let mut flight_loop: FcLoop = FlightLoop::new(
        ConstantCommander::new(Command::default()),
        NullVehicle::new(),
        CopterGuidance::new(CopterGuidanceConfig::default()),
        CopterStabilizer::new(CopterStabilizerConfig::default()),
        TableMixer::quad_x(),
        telemetry,
    );
    poller.snapshot_defaults(&flight_loop);
    let airframe = flight_loop.param(GAIN).expect("exists");
    // A saved gain loads over the airframe's.
    let saved = airframe * 2.0;
    flight_loop.set_param(GAIN, saved).expect("in range");
    flight_loop.prime();
    let mut fc = || {
        poller.poll(&mut flight_loop).expect("link up");
        flight_loop.step(DT);
    };

    let start = Instant::now();
    let metadata =
        MetadataService::new("http://127.0.0.1:14580", Duration::from_secs(60)).expect("short URI");
    let built_without = metadata.files().clone();
    let mut bridge = Bridge::new(BridgeConfig::default());
    bridge.set_metadata(metadata);
    let mut out = Outbox::default();
    bridge.on_downlink(&heartbeat(false), start, &mut out);
    for msg in out.to_fc.drain(..) {
        companion
            .send_message(&msg, &mut [0u8; MAX_FRAME_LEN])
            .expect("sends");
    }

    // Asked before the listing completes: held, neither answered nor refused.
    bridge.on_mavlink(&GCS, &request_metadata(), start, &mut out);
    check!(
        out.to_gcs
            .iter()
            .all(|m| !matches!(m, MavMessage::COMMAND_ACK(_)))
    );

    let count = fc_param_count();
    let mut gcs = Vec::new();
    exchange(&mut bridge, &mut companion, &mut fc, &mut gcs, &|gcs| {
        gcs.iter().filter_map(param_value_of).count() >= count
    });

    let files = bridge.metadata.as_ref().expect("served").files().clone();
    check!(files != built_without, "rebuilt with the defaults");
    let json: serde_json::Value =
        serde_json::from_slice(&files.parameters.bytes).expect("valid JSON");
    let entry = json["parameters"]
        .as_array()
        .expect("an array")
        .iter()
        .find(|p| p["name"] == GAIN)
        .cloned()
        .expect("listed");
    check!(entry["default"].as_f64().map(|d| d as f32) == Some(airframe));

    // Asked again (QGC resends): answered with the new files.
    let mut out = Outbox::default();
    bridge.on_mavlink(&GCS, &request_metadata(), Instant::now(), &mut out);
    let answer = out.to_gcs.iter().find_map(|m| match m {
        MavMessage::COMPONENT_METADATA(data) => Some(data.file_crc),
        _ => None,
    });
    check!(answer == Some(files.general.crc));

    // Reset all: the changed gain goes back to the airframe's.
    let mut out = Outbox::default();
    bridge.on_mavlink(&GCS, &reset_all(), Instant::now(), &mut out);
    let set_back = Uplink::Param(ParamRequest::Set {
        name: GAIN.try_into().expect("fits"),
        value: airframe,
    });
    check!(out.to_fc == [set_back]);
    for msg in out.to_fc.drain(..) {
        companion
            .send_message(&msg, &mut [0u8; MAX_FRAME_LEN])
            .expect("sends");
    }
    gcs.clear();
    exchange(&mut bridge, &mut companion, &mut fc, &mut gcs, &|gcs| {
        gcs.iter()
            .filter_map(param_value_of)
            .any(|(name, ..)| name == GAIN)
    });
    drop(fc);
    check!(flight_loop.param(GAIN) == Some(airframe));
}

/// How many params the copter flight loop of these tests serves.
fn fc_param_count() -> usize {
    CopterGuidance::new(CopterGuidanceConfig::default()).param_count()
        + CopterStabilizer::new(CopterStabilizerConfig::default()).param_count()
}

/// A reset to defaults with more params off them than a flight controller's request queue
/// holds restores every one (a burst of 60 sets left 2 off).
#[test]
fn reset_all_restores_more_params_than_the_flight_controllers_queue_holds() {
    const DT: Duration = Duration::from_millis(4);
    const OFF: usize = 60;
    let loopback = Loopback::<64>::new();
    let (mut companion, fc_end) = loopback.split();
    let (rx, tx) = fc_end.into_halves();
    // The board's queue sizes.
    let mut fc_link = FcLink::<32, 16>::new();
    let (mut poller, telemetry) = fc_link.wire(rx, tx);
    let mut flight_loop: FcLoop = FlightLoop::new(
        ConstantCommander::new(Command::default()),
        NullVehicle::new(),
        CopterGuidance::new(CopterGuidanceConfig::default()),
        CopterStabilizer::new(CopterStabilizerConfig::default()),
        TableMixer::quad_x(),
        telemetry,
    );
    poller.snapshot_defaults(&flight_loop);
    let count = flight_loop.param_count();
    let defaults: Vec<f32> = (0..count)
        .map(|i| flight_loop.param_at(i).expect("in the table"))
        .collect();
    let off_default = |flight_loop: &FcLoop| {
        (0..count)
            .filter(|&i| flight_loop.param_at(i) != Some(defaults[i]))
            .count()
    };
    // Moves the first `OFF` params a value accepts off their defaults.
    for (i, default) in defaults.iter().enumerate() {
        if off_default(&flight_loop) == OFF {
            break;
        }
        let candidates = [default * 0.9, default * 1.1, default + 0.01];
        let _ = candidates
            .iter()
            .find(|&&value| value != *default && flight_loop.set_param_at(i, value).is_ok());
    }
    assert!(off_default(&flight_loop) == OFF);
    flight_loop.prime();
    let mut fc = || {
        poller.poll(&mut flight_loop).expect("link up");
        flight_loop.step(DT);
    };

    let mut bridge = Bridge::new(BridgeConfig::default());
    let mut out = Outbox::default();
    bridge.on_downlink(&heartbeat(false), Instant::now(), &mut out);
    for msg in out.to_fc.drain(..) {
        companion
            .send_message(&msg, &mut [0u8; MAX_FRAME_LEN])
            .expect("sends");
    }
    let mut gcs = Vec::new();
    exchange(&mut bridge, &mut companion, &mut fc, &mut gcs, &|gcs| {
        gcs.iter().filter_map(param_value_of).count() >= count
    });

    let mut out = Outbox::default();
    bridge.on_mavlink(&GCS, &reset_all(), Instant::now(), &mut out);
    for msg in out.to_fc.drain(..) {
        companion
            .send_message(&msg, &mut [0u8; MAX_FRAME_LEN])
            .expect("sends");
    }
    gcs.clear();
    exchange(&mut bridge, &mut companion, &mut fc, &mut gcs, &|gcs| {
        gcs.iter().filter_map(param_value_of).count() >= OFF
    });
    // Ticks past the last echo, for any set still in a queue.
    for _ in 0..100 {
        fc();
    }
    drop(fc);
    check!(off_default(&flight_loop) == 0);
}

/// A reset that sets params starts a save once they go quiet, as a ground station's sets do;
/// one with every param at its default saves nothing.
#[test]
fn saves_the_params_a_reset_all_set() {
    use crate::test_support::param_with_default;
    use lapwing_link::diagnostics::DiagnosticsRequest;

    // (case, the flight controller's param, saves)
    let cases = [
        (
            "a param off its default",
            param_with_default("A", 1.0, 0.5, 0, 1),
            true,
        ),
        (
            "every param at its default",
            param_with_default("A", 0.5, 0.5, 0, 1),
            false,
        ),
    ];
    for (case, listed, saves) in cases {
        let start = Instant::now();
        let mut bridge = Bridge::new(BridgeConfig::default());
        let mut out = Outbox::default();
        bridge.on_downlink(&heartbeat(false), start, &mut out);
        bridge.on_downlink(&Downlink::Param(listed), start, &mut out);
        bridge.on_mavlink(&GCS, &reset_all(), start, &mut out);
        let echoed = start + Duration::from_millis(10);
        let echo = param_with_default("A", 0.5, 0.5, 0, 1);
        bridge.on_downlink(&Downlink::Param(echo), echoed, &mut out);
        out.to_fc.clear();

        let quiet = echoed + crate::param_save::QUIET;
        bridge.on_downlink(&heartbeat(false), quiet, &mut out);
        bridge.poll(quiet, &mut out);
        let save = Uplink::Diagnostics(DiagnosticsRequest::SaveParams);
        check!(out.to_fc.contains(&save) == saves, "{case}");
    }
}

/// A reset whose set was lost saves once the set sent again is echoed, not before: the save
/// waits for the reset's last echo.
#[test]
fn a_reset_saves_after_its_last_echo() {
    use crate::param_save::QUIET;
    use crate::test_support::param_with_default;
    use lapwing_link::diagnostics::DiagnosticsRequest;

    let start = Instant::now();
    let ms = Duration::from_millis;
    let mut bridge = Bridge::new(BridgeConfig::default());
    let mut out = Outbox::default();
    bridge.on_downlink(&heartbeat(false), start, &mut out);
    for listed in [
        param_with_default("A", 1.0, 0.5, 0, 2),
        param_with_default("B", 2.0, 0.5, 1, 2),
    ] {
        bridge.on_downlink(&Downlink::Param(listed), start, &mut out);
    }
    bridge.on_mavlink(&GCS, &reset_all(), start, &mut out);
    let echo = |name| Downlink::Param(param_with_default(name, 0.5, 0.5, 0, 2));
    // A is echoed; B's set is lost, then sent again.
    let b_echoed = start + 2 * DEFAULT_RESET_RESEND_AFTER + ms(100);
    // (case, at, the flight controller's param then, saves)
    let steps = [
        ("A echoed", start + ms(10), Some(echo("A")), false),
        (
            "B sent again",
            start + DEFAULT_RESET_RESEND_AFTER + ms(20),
            None,
            false,
        ),
        (
            "quiet since A, B unanswered",
            start + ms(10) + QUIET + ms(20),
            None,
            false,
        ),
        ("B echoed", b_echoed, Some(echo("B")), false),
        (
            "before quiet since B",
            b_echoed + QUIET - ms(10),
            None,
            false,
        ),
        ("quiet since B", b_echoed + QUIET, None, true),
    ];
    let save = Uplink::Diagnostics(DiagnosticsRequest::SaveParams);
    for (case, at, param, saves) in steps {
        let mut out = Outbox::default();
        bridge.on_downlink(&heartbeat(false), at, &mut out);
        if let Some(param) = param {
            bridge.on_downlink(&param, at, &mut out);
        }
        bridge.poll(at, &mut out);
        check!(out.to_fc.contains(&save) == saves, "{case}");
    }
}

/// A reset under way stops when the flight controller arms, with a warning: no set lands
/// while armed.
#[test]
fn arming_stops_a_reset() {
    use crate::test_support::param_with_default;

    let start = Instant::now();
    let mut bridge = Bridge::new(BridgeConfig::default());
    let mut out = Outbox::default();
    bridge.on_downlink(&heartbeat(false), start, &mut out);
    bridge.on_downlink(
        &Downlink::Param(param_with_default("A", 1.0, 0.5, 0, 1)),
        start,
        &mut out,
    );
    bridge.on_mavlink(&GCS, &reset_all(), start, &mut out);

    let armed_at = start + Duration::from_millis(100);
    let mut out = Outbox::default();
    bridge.on_downlink(&heartbeat(true), armed_at, &mut out);
    bridge.poll(armed_at, &mut out);
    let warned = out
        .to_gcs
        .iter()
        .any(|m| matches!(m, MavMessage::STATUSTEXT(_)));
    check!(warned);

    let mut out = Outbox::default();
    let later = start + 5 * DEFAULT_RESET_RESEND_AFTER;
    bridge.on_downlink(&heartbeat(true), later, &mut out);
    bridge.poll(later, &mut out);
    let sets = out
        .to_fc
        .iter()
        .filter(|u| matches!(u, Uplink::Param(ParamRequest::Set { .. })))
        .count();
    check!(sets == 0);
}

/// The control messages in `out` to the flight controller.
fn controls(out: &Outbox) -> Vec<Control> {
    out.to_fc
        .iter()
        .filter_map(|u| match u {
            Uplink::Control(c) => Some(c.clone()),
            _ => None,
        })
        .collect()
}

#[test]
fn heartbeats_the_link_only_while_both_ends_are_alive() {
    let config = BridgeConfig::default();
    let t0 = Instant::now();
    let ms = Duration::from_millis;
    let gcs_heartbeat = MavMessage::HEARTBEAT(HEARTBEAT_DATA::default());
    // (case, at ms, FC heartbeat, GCS message, expected link heartbeats from a poll)
    let ticks = [
        ("nobody yet", 0, false, false, 0),
        ("flight controller only", 10, true, false, 0),
        ("ground station appears: at once", 20, false, true, 1),
        ("within the interval", 100, true, false, 0),
        ("due", 220, true, false, 1),
        ("ground station silent, still alive", 2_900, true, false, 1),
        ("ground station gone", 3_100, true, false, 0),
        ("back: at once", 3_200, true, true, 1),
        ("flight controller gone", 6_300, false, true, 0),
    ];
    let mut bridge = Bridge::new(config);
    for (case, at_ms, fc, gcs, expected) in ticks {
        let now = t0 + ms(at_ms);
        let mut out = Outbox::default();
        if fc {
            bridge.on_downlink(&heartbeat(false), now, &mut out);
        }
        if gcs {
            bridge.on_mavlink(&GCS, &gcs_heartbeat, now, &mut out);
        }
        let mut polled = Outbox::default();
        bridge.poll(now, &mut polled);
        let sent = controls(&polled)
            .into_iter()
            .filter(|c| *c == Control::Heartbeat)
            .count();
        check!(sent == expected, "{case}");
    }
    check!(config.gcs_timeout == Duration::from_secs(3));
}

#[test]
fn arms_through_the_flight_controller_and_acks_unhandled_commands_unsupported() {
    let t0 = Instant::now();
    let ms = Duration::from_millis;
    let mut bridge = Bridge::new(BridgeConfig::default());
    bridge.on_downlink(&heartbeat(false), t0, &mut Outbox::default());
    let command = |command, param1| {
        MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
            command,
            param1,
            target_system: 1,
            target_component: 1,
            ..Default::default()
        })
    };
    let ack_results = |out: &Outbox| -> Vec<(MavCmd, MavResult)> {
        out.to_gcs
            .iter()
            .filter_map(|m| match m {
                MavMessage::COMMAND_ACK(a) => Some((a.command, a.result)),
                _ => None,
            })
            .collect()
    };

    let mut out = Outbox::default();
    bridge.on_mavlink(
        &GCS,
        &command(MavCmd::MAV_CMD_NAV_TAKEOFF, 0.0),
        t0,
        &mut out,
    );
    check!(
        ack_results(&out)
            == [(
                MavCmd::MAV_CMD_NAV_TAKEOFF,
                MavResult::MAV_RESULT_UNSUPPORTED
            )],
        "no service handles it"
    );

    let mut out = Outbox::default();
    bridge.on_mavlink(
        &GCS,
        &command(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, 1.0),
        t0,
        &mut out,
    );
    check!(controls(&out) == [Control::Arm(true)]);
    check!(
        ack_results(&out).is_empty(),
        "waits for the flight controller"
    );

    let mut out = Outbox::default();
    bridge.on_downlink(&heartbeat(true), t0 + ms(200), &mut out);
    check!(
        ack_results(&out)
            == [(
                MavCmd::MAV_CMD_COMPONENT_ARM_DISARM,
                MavResult::MAV_RESULT_ACCEPTED
            )],
        "confirmed by its heartbeat"
    );
}

#[test]
fn lands_at_the_latest_position_and_reports_landing_then_the_touchdown_the_heartbeat_shows() {
    let t0 = Instant::now();
    let ms = Duration::from_millis;
    let mut bridge = Bridge::new(BridgeConfig::default());
    let land_heartbeat = Downlink::Heartbeat {
        armed: true,
        mode: ControlMode::Land,
        flight_mode: FlightModeReport::default(),
        link_ok: true,
        landed: None,
        crashed: false,
        home: home_at(10.0),
    };
    let nav_land = MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
        command: MavCmd::MAV_CMD_NAV_LAND,
        target_system: 1,
        target_component: 1,
        ..Default::default()
    });
    let landed = |out: &Outbox| landed_states(&out.to_gcs);
    let mut out = Outbox::default();
    bridge.on_downlink(&heartbeat_home(true, home_at(10.0)), t0, &mut out);
    bridge.on_downlink(
        &Downlink::State(VehicleState {
            position_m: [3.0, 4.0, 10.0].into(),
            ..Default::default()
        }),
        t0,
        &mut out,
    );
    bridge.on_downlink(
        &Downlink::State(VehicleState {
            position_m: [3.0, 4.0, 12.0].into(),
            ..Default::default()
        }),
        t0,
        &mut out,
    );
    out = Outbox::default();
    bridge.poll(t0, &mut out);
    check!(landed(&out) == [MavLandedState::MAV_LANDED_STATE_IN_AIR]);

    out = Outbox::default();
    bridge.on_mavlink(&GCS, &nav_land, t0, &mut out);
    check!(
        controls(&out)
            == [Control::Command(Command::new(
                false,
                ControlInput::Land(LandCommand {
                    position_m: Vec2::new(3.0, 4.0),
                }),
            ))],
        "a land at the latest position"
    );

    out = Outbox::default();
    bridge.on_downlink(&land_heartbeat, t0 + ms(200), &mut out);
    bridge.on_downlink(&Downlink::State(at_altitude(11.0)), t0 + ms(200), &mut out);
    bridge.poll(t0 + ms(200), &mut out);
    check!(out.to_gcs.iter().any(|m| matches!(
        m,
        MavMessage::COMMAND_ACK(a)
            if a.command == MavCmd::MAV_CMD_NAV_LAND && a.result == MavResult::MAV_RESULT_ACCEPTED
    )));
    check!(landed(&out) == [MavLandedState::MAV_LANDED_STATE_LANDING]);

    // The flight controller reads the touchdown 1 m over home: on the ground, armed.
    out = Outbox::default();
    let touched_down = Downlink::Heartbeat {
        armed: true,
        mode: ControlMode::Land,
        flight_mode: FlightModeReport::default(),
        link_ok: true,
        landed: Some(true),
        crashed: false,
        home: home_at(10.0),
    };
    bridge.on_downlink(&touched_down, t0 + ms(400), &mut out);
    bridge.on_downlink(&Downlink::State(at_altitude(11.0)), t0 + ms(400), &mut out);
    bridge.poll(t0 + ms(400), &mut out);
    check!(landed(&out) == [MavLandedState::MAV_LANDED_STATE_ON_GROUND]);
}

#[test]
fn a_vtol_reports_its_type_and_state_and_transitions_on_the_ground_stations_command() {
    let t0 = Instant::now();
    let ms = Duration::from_millis;
    let mut bridge = Bridge::new(BridgeConfig {
        vehicle: VehicleKind::Quadplane,
        ..BridgeConfig::default()
    });
    let flying = |mode| Downlink::Heartbeat {
        armed: true,
        mode: ControlMode::Waypoint,
        flight_mode: FlightModeReport {
            mode,
            refusal: None,
        },
        link_ok: true,
        landed: None,
        crashed: false,
        home: home_at(0.0),
    };
    let mut out = Outbox::default();
    bridge.on_downlink(&flying(FlightMode::Copter), t0, &mut out);
    bridge.on_downlink(&Downlink::State(at_altitude(20.0)), t0, &mut out);
    bridge.poll(t0, &mut out);
    let heartbeat_types: Vec<_> = out
        .to_gcs
        .iter()
        .filter_map(|m| match m {
            MavMessage::HEARTBEAT(d) => Some(d.mavtype),
            _ => None,
        })
        .collect();
    check!(heartbeat_types == [MavType::MAV_TYPE_VTOL_FIXEDROTOR]);
    check!(vtol_states(&out.to_gcs) == [MavVtolState::MAV_VTOL_STATE_MC]);

    let mut out = Outbox::default();
    let to_plane = MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
        command: MavCmd::MAV_CMD_DO_VTOL_TRANSITION,
        param1: MavVtolState::MAV_VTOL_STATE_FW as u8 as f32,
        target_system: 1,
        target_component: 1,
        ..Default::default()
    });
    bridge.on_mavlink(&GCS, &to_plane, t0 + ms(10), &mut out);
    check!(controls(&out) == [Control::Regime(FlightRegime::Plane)]);

    let mut out = Outbox::default();
    bridge.on_downlink(&flying(FlightMode::ToPlane), t0 + ms(200), &mut out);
    bridge.poll(t0 + ms(200), &mut out);
    check!(out.to_gcs.iter().any(|m| matches!(
        m,
        MavMessage::COMMAND_ACK(a)
            if a.command == MavCmd::MAV_CMD_DO_VTOL_TRANSITION
                && a.result == MavResult::MAV_RESULT_ACCEPTED
    )));
    check!(vtol_states(&out.to_gcs) == [MavVtolState::MAV_VTOL_STATE_TRANSITION_TO_FW]);
}

#[test]
fn forwards_the_flight_controllers_status_text_to_the_ground_station() {
    let mut bridge = Bridge::new(BridgeConfig::default());
    let mut out = Outbox::default();
    let text = "Link back: move the sticks to take control";
    bridge.on_downlink(
        &Downlink::Status(text.try_into().expect("short")),
        Instant::now(),
        &mut out,
    );
    let [MavMessage::STATUSTEXT(data)] = out.to_gcs.as_slice() else {
        panic!("expected one STATUSTEXT, got {:?}", out.to_gcs);
    };
    check!(data.text.to_str().ok() == Some(text));
}

/// A ground station's autotune start goes to the flight controller, whose report acks it and
/// reaches the ground station as text.
#[test]
fn starts_an_autotune_and_relays_its_reports() {
    use lapwing_link::autotune::{AutotuneProgress, AutotuneReport, AutotuneRequest};

    let t0 = Instant::now();
    let mut bridge = Bridge::new(BridgeConfig::default());
    bridge.on_downlink(&heartbeat(true), t0, &mut Outbox::default());
    let start = MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
        command: MavCmd::MAV_CMD_DO_AUTOTUNE_ENABLE,
        param1: 1.0,
        target_system: 1,
        target_component: 1,
        ..Default::default()
    });

    let mut out = Outbox::default();
    bridge.on_mavlink(&GCS, &start, t0, &mut out);
    check!(out.to_fc == [Uplink::Autotune(AutotuneRequest::Start)]);
    check!(out.to_gcs.is_empty(), "waits for the flight controller");

    let mut out = Outbox::default();
    let report = AutotuneReport {
        stage: 1,
        stages: 9,
        progress: AutotuneProgress::Started,
    };
    bridge.on_downlink(&Downlink::Autotune(report), t0, &mut out);
    let [MavMessage::COMMAND_ACK(ack), MavMessage::STATUSTEXT(text)] = out.to_gcs.as_slice() else {
        panic!("expected an ack and a STATUSTEXT, got {:?}", out.to_gcs);
    };
    check!(
        (ack.command, ack.result)
            == (
                MavCmd::MAV_CMD_DO_AUTOTUNE_ENABLE,
                MavResult::MAV_RESULT_ACCEPTED
            )
    );
    check!(text.text.to_str().ok() == Some("AutoTune: started, 9 stages"));
}

/// A diagnostics request needs a live flight controller, and one it never answers times out on
/// a poll; even after the flight controller goes quiet.
#[test]
fn diagnostics_requests_need_a_live_flight_controller_and_time_out() {
    use lapwing_link::diagnostics::DiagnosticsRequest;

    let config = BridgeConfig::default();
    let start = Instant::now();
    let mut bridge = Bridge::new(config);
    let mut out = Outbox::default();
    let health = DiagnosticsRequest::Health;
    check!(
        bridge.request_diagnostics(health, start, &mut out)
            == Err(DiagnosticsError::NoFlightController)
    );

    bridge.on_downlink(&heartbeat(false), start, &mut out);
    check!(bridge.request_diagnostics(health, start, &mut out) == Ok(()));
    check!(out.to_fc.contains(&Uplink::Diagnostics(health)));
    let late = start + config.diagnostics_timeout.max(config.fc_timeout);
    bridge.poll(late, &mut out);
    check!(out.diagnostics == [Err(DiagnosticsError::Timeout(config.diagnostics_timeout))]);
    check!(
        bridge.request_diagnostics(health, late, &mut out)
            == Err(DiagnosticsError::NoFlightController)
    );
}

#[test]
fn a_ground_stations_mission_ack_ends_its_read_back() {
    use lapwing_mavlink::mission::MissionItem;

    let mut bridge = Bridge::new(BridgeConfig::default());
    bridge.set_missions(Box::new(crate::MissionList::default()));
    let mut out = Outbox::default();
    let now = Instant::now();
    let mission = MavMissionType::MAV_MISSION_TYPE_MISSION;
    let upload = [
        MavMessage::MISSION_COUNT(MISSION_COUNT_DATA {
            count: 1,
            target_system: 1,
            target_component: 1,
            mission_type: mission,
            opaque_id: 0,
        }),
        MavMessage::MISSION_ITEM_INT(MISSION_ITEM_INT_DATA {
            target_system: 1,
            target_component: 1,
            ..MissionItem::ReturnToLaunch.to_mavlink(0)
        }),
        MavMessage::MISSION_REQUEST_LIST(MISSION_REQUEST_LIST_DATA {
            target_system: 1,
            target_component: 1,
            mission_type: mission,
        }),
    ];
    for msg in &upload {
        bridge.on_mavlink(&GCS, msg, now, &mut out);
    }
    let request = MavMessage::MISSION_REQUEST_INT(MISSION_REQUEST_INT_DATA {
        seq: 0,
        target_system: 1,
        target_component: 1,
        mission_type: mission,
    });
    out.to_gcs.clear();
    bridge.on_mavlink(&GCS, &request, now, &mut out);
    check!(matches!(
        out.to_gcs.as_slice(),
        [MavMessage::MISSION_ITEM_INT(_)]
    ));

    let ack = MavMessage::MISSION_ACK(MISSION_ACK_DATA {
        target_system: 1,
        target_component: 1,
        mission_type: mission,
        ..Default::default()
    });
    out.to_gcs.clear();
    bridge.on_mavlink(&GCS, &ack, now, &mut out);
    bridge.on_mavlink(&GCS, &request, now, &mut out);
    let [MavMessage::MISSION_ACK(answer)] = out.to_gcs.as_slice() else {
        panic!("expected an ack, got {:?}", out.to_gcs);
    };
    check!(
        answer.mavtype == MavMissionResult::MAV_MISSION_INVALID_SEQUENCE,
        "read back over"
    );
}

/// A mission host for the bridge's routing: counts starts and takeovers, flying until taken over.
#[derive(Debug, Default, Clone)]
struct MissionHost(std::sync::Arc<std::sync::Mutex<(usize, usize, bool)>>);

impl Missions for MissionHost {
    fn replace(
        &mut self,
        _items: Vec<lapwing_mavlink::mission::MissionItem>,
    ) -> Result<(), crate::MissionBusy> {
        Ok(())
    }

    fn items(&self) -> Vec<lapwing_mavlink::mission::MissionItem> {
        Vec::new()
    }

    fn start(&mut self, _first: u16) -> Result<(), crate::MissionRefused> {
        let mut host = self.0.lock().unwrap();
        host.0 += 1;
        host.2 = true;
        Ok(())
    }

    fn take_over(&mut self) -> bool {
        let mut host = self.0.lock().unwrap();
        host.1 += 1;
        std::mem::replace(&mut host.2, false)
    }

    fn progress(&self) -> Option<crate::MissionProgress> {
        let state = if self.0.lock().unwrap().2 {
            crate::MissionState::Active
        } else {
            crate::MissionState::Stopped
        };
        Some(crate::MissionProgress {
            current: 0,
            total: 1,
            state,
        })
    }
}

#[test]
fn starts_a_mission_and_hands_control_back_on_a_moved_stick_or_a_command() {
    let t0 = Instant::now();
    let host = MissionHost::default();
    let mut bridge = Bridge::new(BridgeConfig::default());
    bridge.set_missions(Box::new(host.clone()));
    bridge.on_downlink(&heartbeat(true), t0, &mut Outbox::default());
    let start = MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
        command: MavCmd::MAV_CMD_MISSION_START,
        target_system: 1,
        target_component: 1,
        ..Default::default()
    });
    let mut out = Outbox::default();
    bridge.on_mavlink(&GCS, &start, t0, &mut out);
    check!(
        host.0.lock().unwrap().0 == 1,
        "started, the flight controller armed"
    );
    check!(out.to_gcs.iter().any(|m| matches!(
        m,
        MavMessage::COMMAND_ACK(COMMAND_ACK_DATA {
            result: MavResult::MAV_RESULT_ACCEPTED,
            ..
        })
    )));

    let sticks = |x: i16| {
        MavMessage::MANUAL_CONTROL(MANUAL_CONTROL_DATA {
            x,
            z: 500,
            target: 1,
            ..Default::default()
        })
    };
    let ms = Duration::from_millis;
    for i in 0..10 {
        bridge.on_mavlink(&GCS, &sticks(0), t0 + ms(40 * i), &mut Outbox::default());
    }
    check!(
        host.0.lock().unwrap().1 == 0,
        "centered sticks don't take over"
    );
    let mut out = Outbox::default();
    for i in 0..4 {
        bridge.on_mavlink(
            &GCS,
            &sticks(100 * i as i16),
            t0 + ms(400 + 40 * i),
            &mut out,
        );
    }
    check!(
        host.0.lock().unwrap().1 == 1,
        "a stick moved on purpose does"
    );
    check!(
        !controls(&out).is_empty(),
        "and still goes to the flight controller"
    );

    bridge.on_mavlink(&GCS, &start, t0 + ms(600), &mut Outbox::default());
    let arm = MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
        command: MavCmd::MAV_CMD_COMPONENT_ARM_DISARM,
        param1: 0.0,
        target_system: 1,
        target_component: 1,
        ..Default::default()
    });
    let took_control = |out: &Outbox| {
        out.to_gcs.iter().any(|m| {
            matches!(m, MavMessage::STATUSTEXT(data)
                if data.text.to_str().is_ok_and(|t| t.contains("took control")))
        })
    };
    let mut out = Outbox::default();
    bridge.on_mavlink(&GCS, &arm, t0 + ms(640), &mut out);
    check!(host.0.lock().unwrap().1 == 2, "a disarm takes over too");
    check!(took_control(&out));
    let mut out = Outbox::default();
    bridge.on_mavlink(&GCS, &arm, t0 + ms(680), &mut out);
    check!(
        !took_control(&out),
        "only a mission commanding is said taken over"
    );
}

/// A ground station's param write is saved once the params go quiet: the save and its status
/// go to the flight controller, the end comes back as a `STATUSTEXT`, and no answer of the
/// autosave's reaches an HTTP client.
/// An autosave the flight controller never answers times out like any diagnostics request
/// and is asked again once that kind may be: the saver isn't left waiting on it.
#[test]
fn asks_again_for_a_save_the_flight_controller_never_answered() {
    use lapwing_link::diagnostics::DiagnosticsRequest;

    let start = Instant::now();
    let mut bridge = bridge_with_params(start);
    let mut out = Outbox::default();
    let write = MavMessage::PARAM_SET(set("A", 3.0, MavParamType::MAV_PARAM_TYPE_REAL32));
    bridge.on_mavlink(&GCS, &write, start, &mut out);
    let save = Uplink::Diagnostics(DiagnosticsRequest::SaveParams);
    let mut saves = Vec::new();
    // Polled every 100 ms for 7 s, the flight controller alive and silent but for heartbeats.
    for step in 0..70 {
        let now = start + Duration::from_millis(step * 100);
        bridge.on_downlink(&heartbeat(false), now, &mut out);
        out.to_fc.clear();
        bridge.poll(now, &mut out);
        if out.to_fc.contains(&save) {
            saves.push(step * 100);
        }
    }
    // Asked once quiet, then again after the 2 s timeout and the 2 s its kind waits after one.
    check!(saves == [1_000, 5_000]);
}

/// A `PARAM_SET` the bridge doesn't forward (not `REAL32`) changes nothing on the flight
/// controller, so it starts no save.
#[test]
fn saves_nothing_for_a_param_write_it_doesnt_forward() {
    use lapwing_link::diagnostics::DiagnosticsRequest;

    let start = Instant::now();
    let mut bridge = bridge_with_params(start);
    let mut out = Outbox::default();
    let write = MavMessage::PARAM_SET(set("A", 3.0, MavParamType::MAV_PARAM_TYPE_INT32));
    bridge.on_mavlink(&GCS, &write, start, &mut out);
    let save = Uplink::Diagnostics(DiagnosticsRequest::SaveParams);
    for step in 0..30 {
        let now = start + Duration::from_millis(step * 100);
        bridge.on_downlink(&heartbeat(false), now, &mut out);
        bridge.poll(now, &mut out);
    }
    check!(!out.to_fc.contains(&save));
}

#[test]
fn saves_a_ground_stations_param_write_and_says_so() {
    use lapwing_link::diagnostics::{
        DiagnosticsReply, DiagnosticsRequest, ParamStoreStatus, StoreActivity, StoreBoot,
        StoreReply,
    };

    let start = Instant::now();
    let mut bridge = bridge_with_params(start);
    let mut out = Outbox::default();
    let write = MavMessage::PARAM_SET(set("A", 3.0, MavParamType::MAV_PARAM_TYPE_REAL32));
    bridge.on_mavlink(&GCS, &write, start, &mut out);
    out.to_fc.clear();

    let quiet = start + crate::param_save::QUIET;
    // The flight controller's heartbeat keeps it alive through the save.
    bridge.on_downlink(&heartbeat(false), quiet, &mut out);
    bridge.poll(quiet, &mut out);
    let save = Uplink::Diagnostics(DiagnosticsRequest::SaveParams);
    check!(out.to_fc.contains(&save));
    out.to_fc.clear();

    let started = DiagnosticsReply::SaveParams(StoreReply::Started);
    bridge.on_downlink(&Downlink::Diagnostics(started), quiet, &mut out);
    let asked = quiet + crate::param_save::STATUS_INTERVAL;
    bridge.poll(asked, &mut out);
    check!(
        out.to_fc
            .contains(&Uplink::Diagnostics(DiagnosticsRequest::ParamStore))
    );
    let saved = DiagnosticsReply::ParamStore(Some(ParamStoreStatus {
        boot: StoreBoot::Empty,
        activity: StoreActivity::Saved {
            sequence: 0,
            stored: 1,
        },
    }));
    out.to_gcs.clear();
    bridge.on_downlink(&Downlink::Diagnostics(saved), asked, &mut out);
    let texts: Vec<_> = out
        .to_gcs
        .iter()
        .filter_map(|msg| match msg {
            MavMessage::STATUSTEXT(data) => data.text.to_str().ok().map(str::to_owned),
            _ => None,
        })
        .collect();
    check!(texts == ["Params saved"]);
    check!(out.diagnostics.is_empty());
}
