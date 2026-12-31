use assert2::check;
use heapless::spsc::Queue;
use lapwing::{
    ActuatorCommand, AttitudeSetpoint, Command, ControlInput, ControlMode, ControlOutput,
    FlightMode, FlightModeReport, FlightRegime, ModeRefusal, Saturation, Setpoint, Vec2, Vec3,
    VehicleState, home::Home,
};

use super::*;
use crate::loopback::{FailingLink, Loopback, LoopbackLink};
use crate::{Message, ParamName, RecvMessage};

const MS: fn(u64) -> Duration = Duration::from_millis;

/// One tick's telemetry, owned, with `dt` and `arm` set: measured as `dt`, the loop armed as
/// commanded.
fn tick(dt: Duration, arm: bool) -> Record {
    Record {
        tick: 0,
        time: Duration::ZERO,
        dt,
        elapsed: dt,
        armed: arm,
        command: Command {
            arm,
            ..Default::default()
        },
        setpoint: Setpoint::Attitude(AttitudeSetpoint::default()),
        state: VehicleState::default(),
        control: ControlOutput::default(),
        actuators: ActuatorCommand::default(),
        saturation: Saturation::default(),
        failsafe: None,
        flight_mode: FlightModeReport::default(),
        wind: None,
        landed: None,
        estimator_health: None,
        crashed: false,
    }
}

fn received(companion: &mut LoopbackLink<'_, 64>) -> Vec<Downlink> {
    let mut buf = [0u8; MAX_FRAME_LEN];
    core::iter::from_fn(|| companion.recv_message::<Downlink>(&mut buf).unwrap()).collect()
}

/// The status texts among what `companion` received.
fn status_texts(companion: &mut LoopbackLink<'_, 64>) -> Vec<String> {
    received(companion)
        .into_iter()
        .filter_map(|msg| match msg {
            Downlink::Status(text) => Some(text.as_str().to_string()),
            _ => None,
        })
        .collect()
}

#[derive(Debug, Default, PartialEq)]
struct Counts {
    heartbeats: usize,
    states: usize,
    outputs: usize,
    records: usize,
}

fn count(msgs: &[Downlink]) -> Counts {
    let mut counts = Counts::default();
    for msg in msgs {
        match msg {
            Downlink::Heartbeat { .. } => counts.heartbeats += 1,
            Downlink::State(_) => counts.states += 1,
            Downlink::Output(_) => counts.outputs += 1,
            Downlink::Record(_) => counts.records += 1,
            _ => {}
        }
    }
    counts
}

#[test]
fn streams_go_out_at_their_configured_rates() {
    let config = |record_interval| LinkPublisherConfig {
        heartbeat_interval: MS(200),
        state_interval: MS(20),
        record_interval,
        max_params_per_tick: 2,
    };
    // (case, config, ticks of 4 ms nominal, measured time each took, expected counts: first
    // tick fires every stream)
    let cases = [
        (
            "one second at 250 Hz, no records",
            config(None),
            250,
            MS(4),
            Counts {
                heartbeats: 6,
                states: 51,
                outputs: 51,
                records: 0,
            },
        ),
        (
            "one second with 2 Hz records",
            config(Some(MS(500))),
            250,
            MS(4),
            Counts {
                heartbeats: 6,
                states: 51,
                outputs: 51,
                records: 3,
            },
        ),
        (
            // Paced on the nominal 4 ms, these 50 ticks would read as 0.2 s: 2 heartbeats.
            "one second of overrun ticks, 20 ms each",
            config(Some(MS(500))),
            50,
            MS(20),
            Counts {
                heartbeats: 6,
                states: 50,
                outputs: 50,
                records: 3,
            },
        ),
    ];
    for (case, config, ticks, elapsed, expected) in cases {
        let loopback = Loopback::<64>::new();
        let (fc, mut companion) = loopback.split();
        let mut publisher = LinkPublisher::new(fc, config);

        let mut total = Counts::default();
        for _ in 0..ticks {
            let record = Record {
                elapsed,
                ..tick(MS(4), false)
            };
            publisher.publish(&record.telemetry());
            let counts = count(&received(&mut companion));
            total.heartbeats += counts.heartbeats;
            total.states += counts.states;
            total.outputs += counts.outputs;
            total.records += counts.records;
        }
        check!(total == expected, "{case}");
        check!(publisher.send_errors() == 0, "{case}");
    }
}

#[test]
fn heartbeat_reports_the_armed_state_and_mode() {
    // (arm, input, expected mode)
    let cases = [
        (
            false,
            ControlInput::Attitude(Default::default()),
            ControlMode::Attitude,
        ),
        (
            true,
            ControlInput::Rate(Default::default()),
            ControlMode::Rate,
        ),
        (
            true,
            ControlInput::Waypoint(Default::default()),
            ControlMode::Waypoint,
        ),
        (
            true,
            ControlInput::AbsoluteAttitude(Default::default()),
            ControlMode::AbsoluteAttitude,
        ),
    ];
    for (arm, input, mode) in cases {
        let loopback = Loopback::<64>::new();
        let (fc, mut companion) = loopback.split();
        let mut publisher = LinkPublisher::new(fc, LinkPublisherConfig::default());
        let mut record = tick(MS(4), arm);
        record.command.input = input;
        record.flight_mode = FlightModeReport::copter_only(FlightRegime::Plane);

        publisher.publish(&record.telemetry());

        let heartbeat = received(&mut companion)
            .into_iter()
            .find(|msg| matches!(msg, Downlink::Heartbeat { .. }));
        check!(
            heartbeat
                == Some(Downlink::Heartbeat {
                    armed: arm,
                    mode,
                    flight_mode: FlightModeReport::copter_only(FlightRegime::Plane),
                    link_ok: true,
                    landed: None,
                    crashed: false,
                    home: Home {
                        position_m: Some(Vec2::zeros()),
                        altitude_m: Some(0.0),
                    },
                }),
            "{input:?}"
        );
    }
}

#[test]
fn heartbeat_reports_the_loops_armed_state_not_the_commanded_arm() {
    // (commanded arm, loop armed)
    for (arm, armed) in [(true, false), (false, true), (true, true), (false, false)] {
        let loopback = Loopback::<64>::new();
        let (fc, mut companion) = loopback.split();
        let mut publisher = LinkPublisher::new(fc, LinkPublisherConfig::default());
        let record = Record {
            armed,
            ..tick(MS(4), arm)
        };

        publisher.publish(&record.telemetry());

        let heartbeat = received(&mut companion)
            .into_iter()
            .find_map(|msg| match msg {
                Downlink::Heartbeat { armed, .. } => Some(armed),
                _ => None,
            });
        check!(heartbeat == Some(armed), "arm {arm}, armed {armed}");
    }
}

#[test]
fn heartbeat_link_ok_is_false_only_while_a_failsafe_flies_its_fallback() {
    // (failsafe, expected link_ok)
    let cases = [
        (None, true),
        (Some(FailsafeState::Primary), true),
        (Some(FailsafeState::Fallback), false),
    ];
    for (failsafe, link_ok) in cases {
        let loopback = Loopback::<64>::new();
        let (fc, mut companion) = loopback.split();
        let mut publisher = LinkPublisher::new(fc, LinkPublisherConfig::default());
        let mut record = tick(MS(4), false);
        record.failsafe = failsafe;

        publisher.publish(&record.telemetry());

        let heartbeat = received(&mut companion)
            .into_iter()
            .find_map(|msg| match msg {
                Downlink::Heartbeat { link_ok, .. } => Some(link_ok),
                _ => None,
            });
        check!(heartbeat == Some(link_ok), "{failsafe:?}");
    }
}

#[test]
fn heartbeat_carries_the_ground_reading() {
    for landed in [None, Some(true), Some(false)] {
        let loopback = Loopback::<64>::new();
        let (fc, mut companion) = loopback.split();
        let mut publisher = LinkPublisher::new(fc, LinkPublisherConfig::default());
        let record = tick(MS(4), true);
        let telemetry = TelemetryRecord {
            landed,
            ..record.telemetry()
        };

        publisher.publish(&telemetry);

        let heartbeat = received(&mut companion)
            .into_iter()
            .find_map(|msg| match msg {
                Downlink::Heartbeat { landed, .. } => Some(landed),
                _ => None,
            });
        check!(heartbeat == Some(landed), "{landed:?}");
    }
}

#[test]
fn heartbeat_carries_the_crash_disarm() {
    for crashed in [false, true] {
        let loopback = Loopback::<64>::new();
        let (fc, mut companion) = loopback.split();
        let mut publisher = LinkPublisher::new(fc, LinkPublisherConfig::default());
        let record = Record {
            crashed,
            ..tick(MS(4), false)
        };

        publisher.publish(&record.telemetry());

        let heartbeat = received(&mut companion)
            .into_iter()
            .find_map(|msg| match msg {
                Downlink::Heartbeat { crashed, .. } => Some(crashed),
                _ => None,
            });
        check!(heartbeat == Some(crashed), "{crashed}");
    }
}

#[test]
fn heartbeat_carries_home_from_the_latest_arming() {
    let loopback = Loopback::<64>::new();
    let (fc, mut companion) = loopback.split();
    let config = LinkPublisherConfig {
        heartbeat_interval: MS(4),
        ..Default::default()
    };
    let mut publisher = LinkPublisher::new(fc, config);
    let home_at = |north_m, altitude_m| Home {
        position_m: Some(Vec2::new(north_m, 0.0)),
        altitude_m: Some(altitude_m),
    };
    // (armed, position_m, expected home): the home latch itself is core's (`HomeTracker`); this
    // checks the publisher feeds it every record and sends what it holds.
    let ticks = [
        (false, [1.0, 0.0, 2.0], home_at(1.0, 2.0)), // first position
        (false, [3.0, 0.0, 2.0], home_at(1.0, 2.0)), // moved on the ground
        (true, [3.0, 0.0, 2.5], home_at(3.0, 2.5)),  // armed: takeoff point
        (true, [9.0, 0.0, 12.0], home_at(3.0, 2.5)), // flying
    ];
    for (i, (armed, position_m, home)) in ticks.into_iter().enumerate() {
        let mut record = tick(MS(4), armed);
        record.state.position_m = Vec3::from(position_m);

        publisher.publish(&record.telemetry());

        let heartbeat = received(&mut companion)
            .into_iter()
            .find_map(|msg| match msg {
                Downlink::Heartbeat { home, .. } => Some(home),
                _ => None,
            });
        check!(heartbeat == Some(home), "tick {i}");
    }
}

#[test]
fn sends_at_most_the_param_limit_per_tick_in_order() {
    let loopback = Loopback::<64>::new();
    let (fc, mut companion) = loopback.split();
    let mut replies = Queue::<ParamValue, 8>::new();
    let (mut server, replies) = replies.split();
    let config = LinkPublisherConfig {
        max_params_per_tick: 2,
        ..Default::default()
    };
    let mut publisher = LinkPublisher::new(fc, config).with_param_replies(replies);

    for index in 0..5 {
        server
            .enqueue(ParamValue {
                name: ParamName::try_from("P").unwrap(),
                value: f32::from(index),
                default: None,
                index,
                count: 5,
            })
            .unwrap();
    }

    let mut per_tick = Vec::new();
    let mut indices = Vec::new();
    for _ in 0..4 {
        publisher.publish(&tick(MS(4), false).telemetry());
        let params: Vec<_> = received(&mut companion)
            .into_iter()
            .filter_map(|msg| match msg {
                Downlink::Param(value) => Some(value.index),
                _ => None,
            })
            .collect();
        per_tick.push(params.len());
        indices.extend(params);
    }
    check!(per_tick == [2, 2, 1, 0]);
    check!(indices == [0, 1, 2, 3, 4]);
}

/// Every queued autotune report goes out on the next tick, in order.
#[test]
fn sends_every_queued_autotune_report() {
    use crate::autotune::{AutotuneProgress, AutotuneReport};

    let loopback = Loopback::<64>::new();
    let (fc, mut companion) = loopback.split();
    let mut reports = Queue::<AutotuneReport, 8>::new();
    let (mut host, reports) = reports.split();
    let mut publisher =
        LinkPublisher::new(fc, LinkPublisherConfig::default()).with_autotune_reports(reports);
    let queued =
        [AutotuneProgress::Started, AutotuneProgress::Complete].map(|progress| AutotuneReport {
            stage: 1,
            stages: 9,
            progress,
        });
    for report in queued {
        host.enqueue(report).unwrap();
    }

    let autotune = |msgs: Vec<Downlink>| -> Vec<_> {
        msgs.into_iter()
            .filter_map(|msg| match msg {
                Downlink::Autotune(report) => Some(report),
                _ => None,
            })
            .collect()
    };
    publisher.publish(&tick(MS(4), false).telemetry());
    check!(autotune(received(&mut companion)) == queued);
    publisher.publish(&tick(MS(4), false).telemetry());
    check!(autotune(received(&mut companion)) == []);
}

/// Every queued diagnostics reply goes out on the next tick, in order.
#[test]
fn sends_every_queued_diagnostics_reply() {
    use crate::diagnostics::{DiagnosticsReply, RebootReply};

    let loopback = Loopback::<64>::new();
    let (fc, mut companion) = loopback.split();
    let mut replies = Queue::<DiagnosticsReply, 4>::new();
    let (mut host, replies) = replies.split();
    let mut publisher =
        LinkPublisher::new(fc, LinkPublisherConfig::default()).with_diagnostics_replies(replies);
    let queued = [
        DiagnosticsReply::CrashReport(None),
        DiagnosticsReply::Reboot(RebootReply::Unsupported),
    ];
    for reply in queued.clone() {
        host.enqueue(reply).unwrap();
    }

    let diagnostics = |msgs: Vec<Downlink>| -> Vec<_> {
        msgs.into_iter()
            .filter_map(|msg| match msg {
                Downlink::Diagnostics(reply) => Some(reply),
                _ => None,
            })
            .collect()
    };
    publisher.publish(&tick(MS(4), false).telemetry());
    check!(diagnostics(received(&mut companion)) == queued);
    publisher.publish(&tick(MS(4), false).telemetry());
    check!(diagnostics(received(&mut companion)) == []);
}

#[test]
fn counts_the_frames_it_sends() {
    let loopback = Loopback::<64>::new();
    let (fc, mut companion) = loopback.split();
    let mut publisher = LinkPublisher::new(fc, LinkPublisherConfig::default());

    publisher.publish(&tick(MS(4), false).telemetry()); // heartbeat + state + output
    publisher.publish(&tick(MS(4), false).telemetry()); // nothing due

    check!(publisher.frames_sent() == 3);
    check!(publisher.send_errors() == 0);
    check!(received(&mut companion).len() == 3);
}

#[test]
fn failed_sends_are_counted_not_returned() {
    let mut publisher = LinkPublisher::new(FailingLink, LinkPublisherConfig::default());

    publisher.publish(&tick(MS(4), false).telemetry()); // heartbeat + state + output
    publisher.publish(&tick(MS(4), false).telemetry()); // nothing due

    check!(publisher.send_errors() == 3);
    check!(publisher.frames_sent() == 0);
}

#[test]
fn announces_each_failsafe_change_once() {
    use FailsafeState::{AwaitingSticks, Fallback, Primary};
    const AWAITING: &str = "Link back: move the sticks to take control";
    const LANDING_AWAITING: &str = "Link back: landing; move sticks to take control";
    let (sticks, land, descend) = (
        ControlInput::default(),
        ControlInput::Land(Default::default()),
        ControlInput::Descend(Default::default()),
    );
    // (failsafe this tick, input flown, expected status text sent)
    let ticks = [
        (None, sticks, None),
        (Some(Fallback), sticks, Some("Link quiet: holding position")),
        (Some(Fallback), sticks, None), // unchanged: once
        (
            Some(AwaitingSticks),
            sticks,
            Some("Link back: move the sticks to take control"),
        ),
        (Some(Primary), sticks, Some("Flying from the link")),
        (Some(Primary), land, None),
        (Some(Fallback), land, Some("Link quiet: landing")), // the fallback finishes it
        (Some(Primary), land, Some("Flying from the link")),
        (Some(Fallback), descend, Some("Link quiet: landing")), // a lost height's descend
        (Some(Primary), sticks, Some("Flying from the link")),
        (Some(Fallback), sticks, Some("Link quiet: holding position")),
        (Some(Fallback), land, Some("Link quiet: landing")), // the link stayed lost (#1034)
        (Some(Fallback), descend, None),                     // still coming down: once
        (Some(Fallback), land, None),
        (Some(AwaitingSticks), land, Some(LANDING_AWAITING)),
        (Some(AwaitingSticks), sticks, Some(AWAITING)),
        (Some(AwaitingSticks), land, Some(LANDING_AWAITING)), // the land starts while it waits
        (Some(AwaitingSticks), descend, None),
        (Some(Fallback), sticks, Some("Link quiet: holding position")),
        (None, sticks, None), // no failsafe: nothing to announce
    ];
    let loopback = Loopback::<64>::new();
    let (fc, mut companion) = loopback.split();
    let mut publisher = LinkPublisher::new(fc, LinkPublisherConfig::default());
    // MAVLink's `STATUSTEXT.text` holds 50 characters: a longer text reaches QGC cut short.
    const MAVLINK_STATUSTEXT_LEN: usize = 50;
    for text in ticks.iter().filter_map(|(_, _, text)| *text) {
        check!(text.len() <= MAVLINK_STATUSTEXT_LEN, "{text}");
    }
    for (i, (failsafe, input, expected)) in ticks.into_iter().enumerate() {
        let mut record = tick(MS(4), false);
        record.failsafe = failsafe;
        record.command.input = input;
        publisher.publish(&record.telemetry());

        check!(
            status_texts(&mut companion) == Vec::from_iter(expected),
            "tick {i}"
        );
    }
}

/// A disarm while the fallback flies is announced once; one the link asked for, or a crash's
/// (announced as such), isn't (#1047).
#[test]
fn announces_each_disarm_by_the_failsafe_once() {
    use FailsafeState::{AwaitingSticks, Fallback, Primary};
    const QUIET: &str = "Link quiet: disarmed";
    const BACK: &str = "Link back: disarmed";
    // (case, failsafe, crashed, the text announcing the disarm)
    let rows = [
        ("the fallback flies", Some(Fallback), false, Some(QUIET)),
        (
            "waiting for sticks",
            Some(AwaitingSticks),
            false,
            Some(BACK),
        ),
        ("the link flies", Some(Primary), false, None),
        ("no failsafe", None, false, None),
        ("a crash", Some(Fallback), true, None),
        ("a crash, waiting", Some(AwaitingSticks), true, None),
    ];
    for (case, failsafe, crashed, expected) in rows {
        let loopback = Loopback::<64>::new();
        let (fc, mut companion) = loopback.split();
        let mut publisher = LinkPublisher::new(fc, LinkPublisherConfig::default());
        // The failsafe's disarm texts a tick sends.
        let mut announces = |armed: bool, crashed: bool| -> Vec<String> {
            let mut record = tick(MS(4), armed);
            record.failsafe = failsafe;
            record.crashed = crashed;
            publisher.publish(&record.telemetry());
            let mut texts = status_texts(&mut companion);
            texts.retain(|text| [QUIET, BACK].contains(&text.as_str()));
            texts
        };
        check!(
            announces(false, false) == [""; 0],
            "{case}: starts disarmed"
        );
        for flight in 0..2 {
            let row = format!("{case}: flight {flight}");
            check!(announces(true, false) == [""; 0], "{row}: armed");
            let disarmed = announces(false, crashed);
            check!(disarmed == Vec::from_iter(expected), "{row}: disarmed");
            check!(announces(false, crashed) == [""; 0], "{row}: once");
        }
    }
}

/// A crash disarm is announced once, when `crashed` starts reading `true`, and again after the
/// vehicle armed and crashed once more (#986).
#[test]
fn announces_each_crash_disarm_once() {
    // (crashed this tick, expected status text sent)
    let ticks = [
        (false, None),
        (true, Some("Crash: disarmed")),
        (true, None),  // unchanged: once
        (false, None), // armed again: nothing to announce
        (true, Some("Crash: disarmed")),
    ];
    let loopback = Loopback::<64>::new();
    let (fc, mut companion) = loopback.split();
    let mut publisher = LinkPublisher::new(fc, LinkPublisherConfig::default());
    for (i, (crashed, expected)) in ticks.into_iter().enumerate() {
        let record = Record {
            crashed,
            ..tick(MS(4), false)
        };
        publisher.publish(&record.telemetry());
        check!(
            status_texts(&mut companion) == Vec::from_iter(expected),
            "tick {i}"
        );
    }
}

#[test]
fn announces_each_new_mode_refusal_once() {
    use ModeRefusal::{
        AltitudeLoss, BelowMinAltitude, BelowPlaneMinAltitude, OnGround, RollError,
        TransitionTimeout, Unsupported,
    };
    // (refusal this tick, expected status text sent)
    let ticks = [
        (None, None),
        (Some(OnGround), Some("Transition refused: on the ground")),
        (Some(OnGround), None), // unchanged: once
        (Some(BelowMinAltitude), Some("Transition refused: too low")),
        (None, None), // flown: nothing to announce
        (Some(TransitionTimeout), Some("Transition timed out")),
        (Some(RollError), Some("Transition aborted: roll error")),
        (
            Some(BelowPlaneMinAltitude),
            Some("Quadchute: below plane minimum height"),
        ),
        (
            Some(AltitudeLoss),
            Some("Quadchute: transition lost height"),
        ),
        (Some(Unsupported), None), // the airframe's (a plane refusing copter), not the pilot's
        (None, None),
        (Some(OnGround), Some("Transition refused: on the ground")), // again after clearing
    ];
    let loopback = Loopback::<64>::new();
    let (fc, mut companion) = loopback.split();
    let mut publisher = LinkPublisher::new(fc, LinkPublisherConfig::default());
    for (i, (refusal, expected)) in ticks.into_iter().enumerate() {
        let mut record = tick(MS(4), false);
        record.flight_mode = FlightModeReport {
            mode: FlightMode::Copter,
            refusal,
        };
        publisher.publish(&record.telemetry());
        check!(
            status_texts(&mut companion) == Vec::from_iter(expected),
            "tick {i}"
        );
    }
}

#[test]
fn output_carries_the_latest_thrust_and_every_saturation_since_the_last_output() {
    let tilt = {
        let mut saturation = Saturation::default();
        saturation.tilt = true;
        saturation
    };
    let yaw = {
        let mut saturation = Saturation::default();
        saturation.moments[2] = true;
        saturation
    };
    let none = Saturation::default();
    // (saturation this tick, thrust this tick, expected output). State every 20 ms with 4 ms
    // ticks: the first tick sends and carries 4 ms over, so ticks 0, 4, and 9 send.
    let ticks = [
        (none, 0.1, Some((0.1, none))),
        (tilt, 0.2, None), // one tick, between sends
        (none, 0.3, None),
        (yaw, 0.4, None),
        (none, 0.5, Some((0.5, tilt.merge(yaw)))),
        (none, 0.6, None),
        (none, 0.6, None),
        (none, 0.6, None),
        (none, 0.6, None),
        (none, 0.7, Some((0.7, none))), // cleared by the previous send
    ];
    let loopback = Loopback::<64>::new();
    let (fc, mut companion) = loopback.split();
    let mut publisher = LinkPublisher::new(fc, LinkPublisherConfig::default());
    for (i, (saturation, thrust, expected)) in ticks.into_iter().enumerate() {
        let mut record = tick(MS(4), true);
        record.saturation = saturation;
        record.control.thrust = thrust;
        publisher.publish(&record.telemetry());

        let output = received(&mut companion)
            .into_iter()
            .find_map(|msg| match msg {
                Downlink::Output(output) => Some((output.thrust, output.saturation)),
                _ => None,
            });
        check!(output == expected, "tick {i}");
    }
}

/// Every frame a sink was given, in order.
#[derive(Default)]
struct Frames(Vec<Vec<u8>>);

impl LinkTx for &mut Frames {
    type Error = core::convert::Infallible;

    fn send(&mut self, frame: &[u8]) -> Result<(), Self::Error> {
        self.0.push(frame.to_vec());
        Ok(())
    }
}

/// Whether `frame` decodes as a record.
fn is_record(frame: &[u8]) -> bool {
    matches!(
        Downlink::decode(&mut frame.to_vec()),
        Ok(Downlink::Record(_))
    )
}

/// On armed ticks the log gets every frame the link does, byte for byte, plus the records due on
/// its own interval; a disarmed tick gives it nothing.
#[test]
fn the_log_gets_every_armed_frame_the_link_does_and_its_own_records() {
    // (case, link record interval, log record interval, ticks of 4 ms, armed, link records,
    // log records). 49 ticks: each stream fires on the first, then once per interval of the
    // 4 ms each tick adds.
    let cases = [
        ("records only to the log", None, MS(0), 49, true, 0, 49),
        (
            "link at 10 Hz, log every tick",
            Some(MS(100)),
            MS(0),
            49,
            true,
            2,
            49,
        ),
        (
            "log slower than the link",
            Some(MS(20)),
            MS(100),
            49,
            true,
            10,
            2,
        ),
        (
            "disarmed: nothing logged",
            Some(MS(100)),
            MS(0),
            49,
            false,
            2,
            0,
        ),
    ];
    for (case, link_interval, log_interval, ticks, armed, link_records, log_records) in cases {
        let mut link = Frames::default();
        let mut log = Frames::default();
        let config = LinkPublisherConfig {
            record_interval: link_interval,
            ..LinkPublisherConfig::default()
        };
        {
            let mut publisher =
                LinkPublisher::new(&mut link, config).with_log(&mut log, log_interval);
            for _ in 0..ticks {
                publisher.publish(&tick(MS(4), armed).telemetry());
            }
            check!(publisher.send_errors() == 0, "{case}");
        }

        let records = |frames: &Frames| frames.0.iter().filter(|f| is_record(f)).count();
        check!(records(&link) == link_records, "{case}");
        check!(records(&log) == log_records, "{case}");
        let link_others: Vec<_> = link.0.iter().filter(|f| !is_record(f)).collect();
        let log_others: Vec<_> = log.0.iter().filter(|f| !is_record(f)).collect();
        if armed {
            check!(log_others == link_others, "{case}: the same bytes");
            check!(!log_others.is_empty(), "{case}");
        } else {
            check!(log.0.is_empty(), "{case}");
        }
    }
}

/// A record due on both is encoded once: the link's and the log's frames are the same bytes.
#[test]
fn a_record_due_on_both_sinks_is_the_same_frame() {
    let mut link = Frames::default();
    let mut log = Frames::default();
    let config = LinkPublisherConfig {
        record_interval: Some(MS(4)),
        ..LinkPublisherConfig::default()
    };
    {
        let mut publisher = LinkPublisher::new(&mut link, config).with_log(&mut log, MS(0));
        for i in 0..3 {
            let record = Record {
                tick: i,
                ..tick(MS(4), true)
            };
            publisher.publish(&record.telemetry());
        }
    }

    let records = |frames: &Frames| -> Vec<Vec<u8>> {
        frames.0.iter().filter(|f| is_record(f)).cloned().collect()
    };
    check!(records(&link).len() == 3);
    check!(records(&link) == records(&log));
}

/// A log that refuses every frame costs the link nothing: no send errors, every frame sent.
#[test]
fn a_failing_log_is_not_a_link_send_error() {
    let mut link = Frames::default();
    let config = LinkPublisherConfig::default();
    let mut publisher = LinkPublisher::new(&mut link, config).with_log(FailingLink, MS(0));

    publisher.publish(&tick(MS(4), true).telemetry());

    check!(publisher.send_errors() == 0);
    // Heartbeat, state, output.
    check!(publisher.frames_sent() == 3);
}

/// A full ring drops frames on its side, counted there, not as link send errors.
#[test]
fn a_full_ring_counts_its_drops_not_the_links() {
    use crate::flight_log::LogRing;

    let loopback = Loopback::<64>::new();
    let (fc, _companion) = loopback.split();
    // Room for a few small frames, not a record.
    let mut ring = LogRing::<128>::new();
    let (producer, mut consumer) = ring.split();
    consumer.open();
    let mut publisher =
        LinkPublisher::new(fc, LinkPublisherConfig::default()).with_log(producer, MS(0));

    publisher.publish(&tick(MS(4), true).telemetry());

    check!(publisher.send_errors() == 0);
    check!(consumer.stats().dropped_frames >= 1);
}

/// Without a tap the publisher's log is [`NoLog`], which takes every frame and keeps none.
#[test]
fn no_log_takes_every_frame() {
    check!(NoLog.send(&[1, 2, 3]) == Ok(()));
}
