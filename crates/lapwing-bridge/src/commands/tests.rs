use assert2::check;

use super::*;
use lapwing_link::lapwing::{Command, FlightMode, ModeRefusal};

use crate::test_support::GCS;
use crate::vehicle::VehicleKind;

const TIMEOUT: Duration = Duration::from_secs(1);

/// Flying copter, refusing nothing.
const COPTER: FlightModeReport = FlightModeReport {
    mode: FlightMode::Copter,
    refusal: None,
};

fn arm_disarm(param1: f32, param2: f32) -> COMMAND_LONG_DATA {
    COMMAND_LONG_DATA {
        command: MavCmd::MAV_CMD_COMPONENT_ARM_DISARM,
        param1,
        param2,
        target_system: 1,
        target_component: 1,
        ..Default::default()
    }
}

fn nav_land() -> COMMAND_LONG_DATA {
    COMMAND_LONG_DATA {
        command: MavCmd::MAV_CMD_NAV_LAND,
        target_system: 1,
        target_component: 1,
        ..Default::default()
    }
}

/// A live flight controller, `armed` in attitude mode at (3, 4).
fn fc(armed: bool) -> Option<FcView> {
    Some(FcView {
        armed,
        mode: ControlMode::Attitude,
        flight_mode: FlightModeReport::default(),
        position_m: Some(Vec2::new(3.0, 4.0)),
    })
}

/// The results of the arm/disarm acks in `out`, in order.
fn acks(out: &Outbox) -> Vec<MavResult> {
    acks_of(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, out)
}

/// The results of the acks of `command` in `out`, in order.
fn acks_of(command: MavCmd, out: &Outbox) -> Vec<MavResult> {
    out.to_gcs
        .iter()
        .map(|m| match m {
            MavMessage::COMMAND_ACK(ack) => {
                check!(ack.command == command);
                check!(
                    (ack.target_system, ack.target_component) == (GCS.system_id, GCS.component_id)
                );
                ack.result
            }
            other => panic!("expected only acks, got {other:?}"),
        })
        .collect()
}

#[test]
fn answers_each_request_by_the_flight_controllers_state() {
    use MavResult::*;
    // (case, param1, param2, FC (None: not alive), expected uplink, immediate ack)
    let cases = [
        ("arm", 1.0, 0.0, fc(false), Some(true), None),
        ("disarm", 0.0, 0.0, fc(true), Some(false), None),
        ("force arm", 1.0, 2989.0, fc(false), Some(true), None),
        ("emergency stop", 0.0, 21196.0, fc(true), Some(false), None),
        (
            "already armed",
            1.0,
            0.0,
            fc(true),
            None,
            Some(MAV_RESULT_ACCEPTED),
        ),
        (
            "already disarmed",
            0.0,
            0.0,
            fc(false),
            None,
            Some(MAV_RESULT_ACCEPTED),
        ),
        (
            "no flight controller",
            1.0,
            0.0,
            None,
            None,
            Some(MAV_RESULT_TEMPORARILY_REJECTED),
        ),
    ];
    for (case, param1, param2, fc, uplink, ack) in cases {
        let mut service = CommandService::new(TIMEOUT, VehicleKind::Copter);
        let mut out = Outbox::default();
        let handled = service.on_command_long(
            &GCS,
            &arm_disarm(param1, param2),
            fc,
            Instant::now(),
            &mut out,
        );

        check!(handled, "{case}");
        let expected_uplinks: Vec<_> = uplink
            .map(|arm| Uplink::Control(Control::Arm(arm)))
            .into_iter()
            .collect();
        check!(out.to_fc == expected_uplinks, "{case}");
        check!(acks(&out) == Vec::from_iter(ack), "{case}");
    }
}

/// (case, heartbeats (offset ms, armed), then poll at ms, expected acks in order)
type Case = (
    &'static str,
    &'static [(u64, bool)],
    u64,
    &'static [MavResult],
);

#[test]
fn acks_once_the_heartbeat_confirms_or_fails_at_the_timeout() {
    use MavResult::*;
    let cases: [Case; 4] = [
        ("confirmed", &[(200, true)], 300, &[MAV_RESULT_ACCEPTED]),
        (
            "confirmed after a stale heartbeat",
            &[(100, false), (400, true)],
            500,
            &[MAV_RESULT_ACCEPTED],
        ),
        ("never confirmed", &[(200, false), (800, false)], 999, &[]),
        (
            "times out",
            &[(200, false), (800, false)],
            1000,
            &[MAV_RESULT_FAILED],
        ),
    ];
    for (case, heartbeats, poll_ms, expected) in cases {
        let t0 = Instant::now();
        let ms = Duration::from_millis;
        let mut service = CommandService::new(TIMEOUT, VehicleKind::Copter);
        service.on_command_long(
            &GCS,
            &arm_disarm(1.0, 0.0),
            fc(false),
            t0,
            &mut Outbox::default(),
        );

        let mut out = Outbox::default();
        for &(at_ms, armed) in heartbeats {
            service.poll(t0 + ms(at_ms), &mut out);
            service.on_fc_heartbeat(armed, ControlMode::Attitude, COPTER, &mut out);
        }
        service.poll(t0 + ms(poll_ms), &mut out);
        check!(acks(&out) == expected, "{case}");

        // Settled or not, a later poll and heartbeat ack nothing more.
        let mut later = Outbox::default();
        service.poll(t0 + ms(5000), &mut later);
        service.on_fc_heartbeat(true, ControlMode::Attitude, COPTER, &mut later);
        let settled = !expected.is_empty();
        check!(later.to_gcs.is_empty() == settled, "{case}: acked once");
    }
}

#[test]
fn rejects_a_second_request_while_one_is_pending() {
    let t0 = Instant::now();
    let mut service = CommandService::new(TIMEOUT, VehicleKind::Copter);
    let mut out = Outbox::default();
    service.on_command_long(&GCS, &arm_disarm(1.0, 0.0), fc(false), t0, &mut out);
    service.on_command_long(&GCS, &arm_disarm(0.0, 0.0), fc(false), t0, &mut out);

    check!(
        out.to_fc == [Uplink::Control(Control::Arm(true))],
        "only the first goes out"
    );
    check!(acks(&out) == [MavResult::MAV_RESULT_TEMPORARILY_REJECTED]);
}

#[test]
fn leaves_other_commands_to_the_caller() {
    let mut service = CommandService::new(TIMEOUT, VehicleKind::Copter);
    let mut out = Outbox::default();
    let data = COMMAND_LONG_DATA {
        command: MavCmd::MAV_CMD_NAV_TAKEOFF,
        ..Default::default()
    };
    check!(!service.on_command_long(&GCS, &data, fc(false), Instant::now(), &mut out));
    check!(out.to_gcs.is_empty() && out.to_fc.is_empty());
}

#[test]
fn lands_at_the_latest_position_only_while_armed_in_the_air() {
    use MavResult::*;
    let land_at = |x: f32, y: f32| {
        Uplink::Control(Control::Command(Command::new(
            false,
            ControlInput::Land(LandCommand {
                position_m: Vec2::new(x, y),
            }),
        )))
    };
    let view = |armed: bool, mode: ControlMode, position_m: Option<Vec2>| {
        Some(FcView {
            armed,
            mode,
            flight_mode: FlightModeReport::default(),
            position_m,
        })
    };
    let here = Some(Vec2::new(3.0, 4.0));
    // (case, FC (None: not alive), expected uplink, immediate ack)
    let cases = [
        (
            "armed",
            view(true, ControlMode::Waypoint, here),
            Some(land_at(3.0, 4.0)),
            None,
        ),
        (
            "disarmed",
            view(false, ControlMode::Attitude, here),
            None,
            Some(MAV_RESULT_DENIED),
        ),
        (
            "already landing",
            view(true, ControlMode::Land, here),
            None,
            Some(MAV_RESULT_ACCEPTED),
        ),
        (
            "no state yet",
            view(true, ControlMode::Attitude, None),
            None,
            Some(MAV_RESULT_TEMPORARILY_REJECTED),
        ),
        (
            "no flight controller",
            None,
            None,
            Some(MAV_RESULT_TEMPORARILY_REJECTED),
        ),
    ];
    for (case, fc, uplink, ack) in cases {
        let mut service = CommandService::new(TIMEOUT, VehicleKind::Copter);
        let mut out = Outbox::default();
        check!(
            service.on_command_long(&GCS, &nav_land(), fc, Instant::now(), &mut out),
            "{case}"
        );
        check!(out.to_fc == Vec::from_iter(uplink), "{case}");
        check!(
            acks_of(MavCmd::MAV_CMD_NAV_LAND, &out) == Vec::from_iter(ack),
            "{case}"
        );
    }
}

#[test]
fn lands_level_where_it_is_without_a_position() {
    let fc = Some(FcView {
        armed: true,
        mode: ControlMode::AltitudeHold,
        flight_mode: FlightModeReport::default(),
        position_m: Some(Vec2::repeat(f32::NAN)),
    });
    let mut service = CommandService::new(TIMEOUT, VehicleKind::Copter);
    let mut out = Outbox::default();
    check!(service.on_command_long(&GCS, &nav_land(), fc, Instant::now(), &mut out));
    check!(
        acks_of(MavCmd::MAV_CMD_NAV_LAND, &out).is_empty(),
        "pending, not refused"
    );
    let [Uplink::Control(Control::Command(command))] = out.to_fc.as_slice() else {
        panic!("one command, got {:?}", out.to_fc);
    };
    let ControlInput::Land(land) = command.input else {
        panic!("a land, got {:?}", command.input);
    };
    check!(land.position_m.iter().all(|c| c.is_nan()));
}

#[test]
fn acks_a_land_once_the_heartbeat_shows_the_land_mode() {
    let t0 = Instant::now();
    let ms = Duration::from_millis;
    let mut service = CommandService::new(TIMEOUT, VehicleKind::Copter);
    let mut out = Outbox::default();
    service.on_command_long(&GCS, &nav_land(), fc(true), t0, &mut out);
    check!(out.to_gcs.is_empty(), "pending");

    service.on_fc_heartbeat(true, ControlMode::Attitude, COPTER, &mut out);
    service.poll(t0 + ms(200), &mut out);
    check!(out.to_gcs.is_empty(), "not landing yet");

    // An arm while the land is pending waits its turn.
    service.on_command_long(&GCS, &arm_disarm(0.0, 0.0), fc(true), t0, &mut out);
    check!(acks(&out) == [MavResult::MAV_RESULT_TEMPORARILY_REJECTED]);

    let mut out = Outbox::default();
    service.on_fc_heartbeat(true, ControlMode::Land, COPTER, &mut out);
    check!(acks_of(MavCmd::MAV_CMD_NAV_LAND, &out) == [MavResult::MAV_RESULT_ACCEPTED]);

    // A land that never shows fails at the timeout.
    let mut service = CommandService::new(TIMEOUT, VehicleKind::Copter);
    let mut out = Outbox::default();
    service.on_command_long(&GCS, &nav_land(), fc(true), t0, &mut out);
    service.on_fc_heartbeat(true, ControlMode::Attitude, COPTER, &mut out);
    service.poll(t0 + TIMEOUT, &mut out);
    check!(acks_of(MavCmd::MAV_CMD_NAV_LAND, &out) == [MavResult::MAV_RESULT_FAILED]);
}

fn transition(state: MavVtolState) -> COMMAND_LONG_DATA {
    COMMAND_LONG_DATA {
        command: MavCmd::MAV_CMD_DO_VTOL_TRANSITION,
        param1: state as u8 as f32,
        target_system: 1,
        target_component: 1,
        ..Default::default()
    }
}

/// A live VTOL flight controller, `armed`, flying `mode`.
fn vtol(armed: bool, mode: FlightMode) -> Option<FcView> {
    Some(FcView {
        armed,
        mode: ControlMode::Waypoint,
        flight_mode: FlightModeReport {
            mode,
            refusal: None,
        },
        position_m: Some(Vec2::new(3.0, 4.0)),
    })
}

fn regime(regime: FlightRegime) -> Uplink {
    Uplink::Control(Control::Regime(regime))
}

#[test]
fn sends_a_transition_by_the_vehicle_and_its_regime() {
    use FlightMode::{Copter, Plane, ToCopter, ToPlane};
    use FlightRegime as R;
    use MavResult::*;
    use MavVtolState::{MAV_VTOL_STATE_FW as FW, MAV_VTOL_STATE_MC as MC};
    // (case, VTOL vehicle, requested state, FC (None: not alive), expected uplink, immediate ack)
    let cases = [
        (
            "to plane",
            true,
            FW,
            vtol(true, Copter),
            Some(R::Plane),
            None,
        ),
        (
            "to copter",
            true,
            MC,
            vtol(true, Plane),
            Some(R::Copter),
            None,
        ),
        (
            "back mid forward transition",
            true,
            MC,
            vtol(true, ToPlane),
            Some(R::Copter),
            None,
        ),
        (
            "already in plane",
            true,
            FW,
            vtol(true, Plane),
            None,
            Some(MAV_RESULT_ACCEPTED),
        ),
        (
            "already heading to copter",
            true,
            MC,
            vtol(true, ToCopter),
            None,
            Some(MAV_RESULT_ACCEPTED),
        ),
        (
            "not a VTOL state",
            true,
            MavVtolState::MAV_VTOL_STATE_TRANSITION_TO_FW,
            vtol(true, Copter),
            None,
            Some(MAV_RESULT_DENIED),
        ),
        (
            "disarmed",
            true,
            FW,
            vtol(false, Copter),
            None,
            Some(MAV_RESULT_DENIED),
        ),
        (
            "no flight controller",
            true,
            FW,
            None,
            None,
            Some(MAV_RESULT_TEMPORARILY_REJECTED),
        ),
        (
            "a copter",
            false,
            FW,
            vtol(true, Copter),
            None,
            Some(MAV_RESULT_UNSUPPORTED),
        ),
    ];
    for (case, is_vtol, state, fc, uplink, ack) in cases {
        let vehicle = if is_vtol {
            VehicleKind::Tailsitter
        } else {
            VehicleKind::Copter
        };
        let mut service = CommandService::new(TIMEOUT, vehicle);
        let mut out = Outbox::default();
        check!(
            service.on_command_long(&GCS, &transition(state), fc, Instant::now(), &mut out),
            "{case}"
        );
        check!(out.to_fc == Vec::from_iter(uplink.map(regime)), "{case}");
        check!(
            acks_of(MavCmd::MAV_CMD_DO_VTOL_TRANSITION, &out) == Vec::from_iter(ack),
            "{case}"
        );
    }
}

#[test]
fn acks_a_transition_once_shown_and_withdraws_one_refused_or_unconfirmed() {
    use FlightMode::{Copter, ToPlane};
    use MavResult::*;
    let report = |mode, refusal| FlightModeReport { mode, refusal };
    // (case, heartbeats (offset ms, report), then poll at ms, expected ack, withdrawn)
    let cases = [
        (
            "shown by the forward transition",
            vec![(100, report(Copter, None)), (300, report(ToPlane, None))],
            400,
            Some(MAV_RESULT_ACCEPTED),
            false,
        ),
        (
            "refused for height",
            vec![(200, report(Copter, Some(ModeRefusal::BelowMinAltitude)))],
            300,
            Some(MAV_RESULT_FAILED),
            true,
        ),
        (
            "refused after an abandoned transition",
            vec![(200, report(Copter, Some(ModeRefusal::TransitionTimeout)))],
            300,
            Some(MAV_RESULT_FAILED),
            true,
        ),
        (
            "not yet",
            vec![(200, report(Copter, None))],
            999,
            None,
            false,
        ),
        (
            "times out",
            vec![(200, report(Copter, None))],
            1000,
            Some(MAV_RESULT_FAILED),
            true,
        ),
    ];
    for (case, heartbeats, poll_ms, expected, withdrawn) in cases {
        let t0 = Instant::now();
        let ms = Duration::from_millis;
        let mut service = CommandService::new(TIMEOUT, VehicleKind::Tailsitter);
        let mut sent = Outbox::default();
        let fw = transition(MavVtolState::MAV_VTOL_STATE_FW);
        service.on_command_long(&GCS, &fw, vtol(true, Copter), t0, &mut sent);
        check!(sent.to_fc == [regime(FlightRegime::Plane)], "{case}");

        let mut out = Outbox::default();
        for (at_ms, report) in heartbeats {
            service.poll(t0 + ms(at_ms), &mut out);
            service.on_fc_heartbeat(true, ControlMode::Waypoint, report, &mut out);
        }
        service.poll(t0 + ms(poll_ms), &mut out);
        check!(
            acks_of(MavCmd::MAV_CMD_DO_VTOL_TRANSITION, &out) == Vec::from_iter(expected),
            "{case}"
        );
        let withdrawal = withdrawn.then(|| regime(FlightRegime::Copter));
        check!(out.to_fc == Vec::from_iter(withdrawal), "{case}");
    }
}

fn autotune_enable(param1: f32) -> COMMAND_LONG_DATA {
    COMMAND_LONG_DATA {
        command: MavCmd::MAV_CMD_DO_AUTOTUNE_ENABLE,
        param1,
        target_system: 1,
        target_component: 1,
        ..Default::default()
    }
}

/// An autotune start or stop goes out on a live copter's flight controller; others are acked at
/// once by the request and the vehicle.
#[test]
fn answers_each_autotune_request_by_the_vehicle() {
    use MavResult::*;
    // (case, param1, copter, FC, expected uplink, immediate ack)
    let cases = [
        (
            "start",
            1.0,
            true,
            fc(true),
            Some(AutotuneRequest::Start),
            None,
        ),
        (
            "stop",
            0.0,
            true,
            fc(true),
            Some(AutotuneRequest::Stop),
            None,
        ),
        (
            "stop disarmed",
            0.0,
            true,
            fc(false),
            Some(AutotuneRequest::Stop),
            None,
        ),
        (
            "start disarmed",
            1.0,
            true,
            fc(false),
            None,
            Some(MAV_RESULT_DENIED),
        ),
        (
            "non-zero param1 starts, as ArduPlane takes it",
            2.0,
            true,
            fc(true),
            Some(AutotuneRequest::Start),
            None,
        ),
        (
            "NaN param1",
            f32::NAN,
            true,
            fc(true),
            None,
            Some(MAV_RESULT_DENIED),
        ),
        (
            "no FC",
            1.0,
            true,
            None,
            None,
            Some(MAV_RESULT_TEMPORARILY_REJECTED),
        ),
        (
            "not a copter",
            1.0,
            false,
            fc(true),
            None,
            Some(MAV_RESULT_UNSUPPORTED),
        ),
    ];
    for (case, param1, copter, fc, uplink, ack) in cases {
        let mut service = CommandService::new(
            TIMEOUT,
            if copter {
                VehicleKind::Copter
            } else {
                VehicleKind::Quadplane
            },
        );
        let mut out = Outbox::default();
        let handled =
            service.on_command_long(&GCS, &autotune_enable(param1), fc, Instant::now(), &mut out);

        check!(handled, "{case}");
        let expected: Vec<_> = uplink.map(Uplink::Autotune).into_iter().collect();
        check!(out.to_fc == expected, "{case}");
        let acks = acks_of(MavCmd::MAV_CMD_DO_AUTOTUNE_ENABLE, &out);
        check!(acks == Vec::from_iter(ack), "{case}");
    }
}

/// A sent autotune request is acked by the report that answers it, once; other reports, and
/// heartbeats, leave it pending until the timeout fails it.
#[test]
fn acks_an_autotune_request_on_its_report() {
    use AutotuneProgress::*;
    use MavResult::*;
    let stage = AutotuneProgress::StageStarted(
        lapwing_link::lapwing::stabilizers::copter::TunedLoop::RollRate,
    );
    // (case, param1, reports, expected acks)
    let cases: [(&str, f32, &[AutotuneProgress], &[MavResult]); 8] = [
        ("started", 1.0, &[Started], &[MAV_RESULT_ACCEPTED]),
        (
            "disarmed",
            1.0,
            &[Refused(StartError::NotArmed)],
            &[MAV_RESULT_DENIED],
        ),
        (
            "already running",
            1.0,
            &[Refused(StartError::Running)],
            &[MAV_RESULT_TEMPORARILY_REJECTED],
        ),
        (
            "start ignores a stage",
            1.0,
            &[stage, Started],
            &[MAV_RESULT_ACCEPTED],
        ),
        (
            "start ignores a revert",
            1.0,
            &[Reverted],
            &[MAV_RESULT_FAILED],
        ),
        (
            "reverted",
            0.0,
            &[Reverted, Reverted],
            &[MAV_RESULT_ACCEPTED],
        ),
        ("nothing to stop", 0.0, &[Idle], &[MAV_RESULT_ACCEPTED]),
        (
            "stop ignores a start",
            0.0,
            &[Started],
            &[MAV_RESULT_FAILED],
        ),
    ];
    for (case, param1, reports, expected) in cases {
        let t0 = Instant::now();
        let mut service = CommandService::new(TIMEOUT, VehicleKind::Copter);
        let mut out = Outbox::default();
        service.on_command_long(&GCS, &autotune_enable(param1), fc(true), t0, &mut out);
        out.to_fc.clear();
        for &progress in reports {
            service.on_autotune(progress, &mut out);
            service.on_fc_heartbeat(true, ControlMode::Attitude, COPTER, &mut out);
        }
        service.poll(t0 + TIMEOUT, &mut out);

        let acks = acks_of(MavCmd::MAV_CMD_DO_AUTOTUNE_ENABLE, &out);
        check!(acks == expected, "{case}");
        check!(out.to_fc.is_empty(), "{case}: nothing withdrawn");
    }
}
