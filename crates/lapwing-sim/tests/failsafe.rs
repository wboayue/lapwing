//! Failsafe handover: a companion flies the vehicle over the link (`FcLink::wire_linked`), goes
//! silent, and comes back. `FailsafeCommander` hands over to `HoldCommander`, which holds the
//! vehicle where it was, armed, and back to the link once it's heard again, in the regime the
//! hold flew. A body-rate stream that stops hands over sooner, so the vehicle stops turning.

mod common;

use std::time::Duration;

use assert2::check;
use lapwing::commanders::{FailsafeCommander, FailsafeConfig, HoldCommander};
use lapwing::{
    AbsoluteRateCommand, Command, Commander, ControlInput, FailsafeState, FlightMode, FlightRegime,
    Vec3, WaypointCommand,
};
use lapwing_link::fc::{FcLink, FcLinkConfig};
use lapwing_link::loopback::{Loopback, LoopbackLink};
use lapwing_link::publisher::LinkPublisherConfig;
use lapwing_link::{Control, Downlink, MAX_FRAME_LEN, RecvMessage, SendMessage, Uplink};
use lapwing_sim::airframes;

use common::quadplane::{QuadPlanePlant, quadplane_pipeline};
use common::{Plant, TICK};

/// Loopback queue depth, in frames.
const DEPTH: usize = 64;

/// The companion's heartbeat period while it talks, and the vehicle's back.
const HEARTBEAT: Duration = Duration::from_millis(100);

/// Where the link flies the vehicle (over the origin), in m.
const ALTITUDE_M: f32 = 5.0;

/// What the companion does during a phase.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Companion {
    Talks,
    Silent,
}

/// What the vehicle reported over one phase.
#[derive(Debug, Default)]
struct Phase {
    /// The last heartbeat's `link_ok`: the link, not the fallback, flies.
    link_flies: bool,
    /// Seconds into the phase of the first heartbeat whose `link_ok` differs from the phase's
    /// first one.
    switched_s: Option<f32>,
    /// Armed on every heartbeat.
    armed: bool,
    /// Largest distance from the position at the phase's start, in m.
    moved_m: f32,
}

/// Each heartbeat the vehicle has sent since the last call: `(armed, link_ok, flight mode)`.
fn heartbeats(
    companion: &mut LoopbackLink<'_, DEPTH>,
    buf: &mut [u8; MAX_FRAME_LEN],
) -> Vec<(bool, bool, FlightMode)> {
    std::iter::from_fn(|| {
        companion
            .recv_message::<Downlink>(buf)
            .expect("valid frame")
    })
    .filter_map(|message| match message {
        Downlink::Heartbeat {
            armed,
            link_ok,
            flight_mode,
            ..
        } => Some((armed, link_ok, flight_mode.mode)),
        _ => None,
    })
    .collect()
}

#[test]
fn holds_position_through_a_link_outage_and_hands_back() {
    let loopback = Loopback::<DEPTH>::new();
    let (mut companion, fc_end) = loopback.split();
    let (rx, tx) = fc_end.into_halves();
    let mut fc_link = FcLink::<16, 8>::new();
    let config = FcLinkConfig {
        publisher: LinkPublisherConfig {
            heartbeat_interval: HEARTBEAT,
            ..LinkPublisherConfig::default()
        },
        ..FcLinkConfig::default()
    };
    let (mut poller, telemetry, link_commander) = fc_link.wire_linked(rx, tx, config);
    let failsafe = FailsafeConfig::default();
    let commander = FailsafeCommander::new(link_commander, HoldCommander::default(), failsafe)
        .expect("valid config");
    let mut flight_loop =
        common::pipeline(&Plant::clean(airframes::quad_x()), commander, telemetry);

    let mut buf = [0u8; MAX_FRAME_LEN];
    let mut recv = [0u8; MAX_FRAME_LEN];
    let hover = Command::new(
        true,
        ControlInput::Waypoint(WaypointCommand {
            altitude_m: ALTITUDE_M,
            ..Default::default()
        }),
    );
    let mut send = |companion: &mut LoopbackLink<'_, DEPTH>, control: Control| {
        companion
            .send_message(&Uplink::Control(control), &mut buf)
            .expect("loopback has room");
    };

    // Connect (the failsafe trusts the link after its recovery time; an arm before that is
    // dropped), climb and settle on the link, lose it, then get it back.
    let phases = [
        (Companion::Talks, 2.0),
        (Companion::Talks, 15.0),
        (Companion::Silent, 5.0),
        (Companion::Talks, 5.0),
    ];
    let heartbeat_ticks = common::ticks(HEARTBEAT.as_secs_f32());
    let mut tick = 0;
    let mut reports = Vec::new();
    for (index, (talking, seconds)) in phases.into_iter().enumerate() {
        if index == 1 {
            send(&mut companion, Control::Arm(true));
            send(&mut companion, Control::Command(hover));
        }
        let start = flight_loop.state().position_m;
        let mut report = Phase {
            armed: true,
            ..Phase::default()
        };
        let mut first_link_ok = None;
        for phase_tick in 1..=common::ticks(seconds) {
            if talking == Companion::Talks && tick % heartbeat_ticks == 0 {
                send(&mut companion, Control::Heartbeat);
            }
            poller.poll(&mut flight_loop).expect("loopback receives");
            flight_loop.step(TICK);
            tick += 1;

            let moved: Vec3 = flight_loop.state().position_m - start;
            report.moved_m = report.moved_m.max(moved.norm());
            for (armed, link_ok, _) in heartbeats(&mut companion, &mut recv) {
                report.armed &= armed;
                report.link_flies = link_ok;
                let first = *first_link_ok.get_or_insert(link_ok);
                if link_ok != first && report.switched_s.is_none() {
                    report.switched_s = Some(common::seconds(phase_tick));
                }
            }
        }
        reports.push(report);
    }

    let [connect, climb, outage, back] = &reports[..] else {
        unreachable!("four phases");
    };
    check!(connect.link_flies, "{connect:?}");
    // The link flies the climb and holds there.
    check!(climb.link_flies, "{climb:?}");
    check!(climb.armed, "{climb:?}");
    // Silent: the hold takes over within the timeout plus a heartbeat, armed, in place.
    check!(!outage.link_flies, "{outage:?}");
    let handover_s = failsafe.timeout_s + HEARTBEAT.as_secs_f32();
    check!(
        outage.switched_s.is_some_and(|s| s <= handover_s),
        "{outage:?}"
    );
    check!(outage.armed, "{outage:?}");
    check!(outage.moved_m < 0.1, "{outage:?}");
    // Heard again: the link flies after the recovery time, still in place.
    check!(back.link_flies, "{back:?}");
    let recovered_s = failsafe.recover_after_s + HEARTBEAT.as_secs_f32();
    check!(
        back.switched_s.is_some_and(|s| s <= recovered_s),
        "{back:?}"
    );
    check!(back.armed, "{back:?}");
    check!(back.moved_m < 0.1, "{back:?}");
    let altitude_m = flight_loop.state().position_m.z;
    check!(
        (altitude_m - ALTITUDE_M).abs() < 0.1,
        "altitude {altitude_m}"
    );
}

/// A quadplane the link sent toward plane, brought back to a hover by the hold when the link
/// goes quiet, stays in the hover when the link returns: the plane request from before the
/// outage is dropped at the handover, so it doesn't transition again without a new one.
#[test]
fn a_vtol_the_hold_brought_to_a_hover_stays_there_when_the_link_returns() {
    let loopback = Loopback::<DEPTH>::new();
    let (mut companion, fc_end) = loopback.split();
    let (rx, tx) = fc_end.into_halves();
    let mut fc_link = FcLink::<16, 8>::new();
    let config = FcLinkConfig {
        publisher: LinkPublisherConfig {
            heartbeat_interval: HEARTBEAT,
            ..LinkPublisherConfig::default()
        },
        ..FcLinkConfig::default()
    };
    let (mut poller, telemetry, link_commander) = fc_link.wire_linked(rx, tx, config);
    let commander = FailsafeCommander::new(
        link_commander,
        HoldCommander::default(),
        FailsafeConfig::default(),
    )
    .expect("valid config");
    let plant = QuadPlanePlant::clean(airframes::quadplane());
    let mut flight_loop = quadplane_pipeline(&plant, commander, telemetry);

    let mut buf = [0u8; MAX_FRAME_LEN];
    let mut recv = [0u8; MAX_FRAME_LEN];
    // Above the transition's minimum height.
    let climb = Command::new(
        true,
        ControlInput::Waypoint(WaypointCommand {
            altitude_m: 40.0,
            ..Default::default()
        }),
    );
    let mut send = |companion: &mut LoopbackLink<'_, DEPTH>, control: Control| {
        companion
            .send_message(&Uplink::Control(control), &mut buf)
            .expect("loopback has room");
    };

    // Connect, climb, ask for plane, go quiet through the hold's back transition, then talk
    // again with no new request. (companion, seconds, controls sent at the phase's start)
    let phases = [
        (Companion::Talks, 2.0, vec![]),
        (
            Companion::Talks,
            25.0,
            vec![Control::Arm(true), Control::Command(climb)],
        ),
        (
            Companion::Talks,
            3.0,
            vec![Control::Regime(FlightRegime::Plane)],
        ),
        (Companion::Silent, 20.0, vec![]),
        (Companion::Talks, 10.0, vec![]),
    ];
    let heartbeat_ticks = common::ticks(HEARTBEAT.as_secs_f32());
    let mut tick = 0;
    let mut reports = Vec::new();
    for (talking, seconds, controls) in phases {
        for control in controls {
            send(&mut companion, control);
        }
        let mut modes = Vec::new();
        for _ in 0..common::ticks(seconds) {
            if talking == Companion::Talks && tick % heartbeat_ticks == 0 {
                send(&mut companion, Control::Heartbeat);
            }
            poller.poll(&mut flight_loop).expect("loopback receives");
            flight_loop.step(TICK);
            tick += 1;
            let received = heartbeats(&mut companion, &mut recv);
            modes.extend(received.into_iter().map(|(_, _, mode)| mode));
        }
        reports.push(modes);
    }

    let [_, climbed, to_plane, outage, back] = &reports[..] else {
        unreachable!("five phases");
    };
    check!(climbed.last() == Some(&FlightMode::Copter));
    check!(
        to_plane.contains(&FlightMode::ToPlane),
        "the plane request started a transition: {to_plane:?}"
    );
    check!(
        outage.last() == Some(&FlightMode::Copter),
        "the hold flew it back"
    );
    check!(
        back.iter().all(|mode| *mode == FlightMode::Copter),
        "no transition on the link's return: {back:?}"
    );
}

/// Roll rate the companion streams, in rad/s: a flip, past `quad_x`'s default full-scale rate.
const FLIP_RADPS: f32 = 4.0 * core::f32::consts::PI;

/// What a cut body-rate stream flew.
#[derive(Debug, Default)]
struct RateStream {
    /// The hold flew at some tick while commands still arrived.
    fell_back_while_streaming: bool,
    /// Roll flown after the last command until the hold flew, in degrees.
    rotation_deg: f32,
    /// Seconds from the last command until the hold flew; `None` if it never did.
    handover_s: Option<f32>,
}

/// What one tick left: who flew, the roll rate in rad/s, and the thrust setpoint.
struct Ticked {
    failsafe: Option<FailsafeState>,
    roll_radps: f32,
    thrust: f32,
}

/// `quad_x` (full-scale rates raised to [`FLIP_RADPS`]) hovering on the link at 40 m, then
/// rolling at [`FLIP_RADPS`] on an `AbsoluteRate` stream sent every `period_s` for
/// `stream_s`; then commands stop while heartbeats go on.
fn cut_rate_stream(period_s: f32, stream_s: f32) -> RateStream {
    let loopback = Loopback::<DEPTH>::new();
    let (mut companion, fc_end) = loopback.split();
    let (rx, tx) = fc_end.into_halves();
    let mut fc_link = FcLink::<16, 8>::new();
    let (mut poller, telemetry, link_commander) =
        fc_link.wire_linked(rx, tx, FcLinkConfig::default());
    let commander = FailsafeCommander::new(
        link_commander,
        HoldCommander::default(),
        FailsafeConfig::default(),
    )
    .expect("valid config");
    let plant = Plant::clean(airframes::quad_x());
    let mut stabilizer = plant.airframe.stabilizer;
    stabilizer.full_scale_rates_radps = Vec3::repeat(FLIP_RADPS);
    let mut flight_loop = common::pipeline(&plant.with_config(stabilizer), commander, telemetry);

    let mut buf = [0u8; MAX_FRAME_LEN];
    let heartbeat_ticks = common::ticks(HEARTBEAT.as_secs_f32());
    let mut tick = 0;
    // One tick, heartbeats on, sending `control` first if any.
    let mut step = |control: Option<Control>| -> Ticked {
        let heartbeat = (tick % heartbeat_ticks == 0).then_some(Control::Heartbeat);
        for control in control.into_iter().chain(heartbeat) {
            companion
                .send_message(&Uplink::Control(control), &mut buf)
                .expect("loopback has room");
        }
        poller.poll(&mut flight_loop).expect("loopback receives");
        flight_loop.step(TICK);
        tick += 1;
        Ticked {
            failsafe: flight_loop.commander().failsafe(),
            roll_radps: flight_loop.state().angular_velocity_radps.x,
            thrust: flight_loop.setpoint().thrust(),
        }
    };

    // Connect, then arm and climb on the link, and settle.
    for _ in 0..common::ticks(2.0) {
        step(None);
    }
    let climb = ControlInput::Waypoint(WaypointCommand {
        altitude_m: 40.0,
        ..Default::default()
    });
    step(Some(Control::Arm(true)));
    let mut settled = step(Some(Control::Command(Command::new(true, climb))));
    for _ in 0..common::ticks(25.0) {
        settled = step(None);
    }
    assert!(settled.failsafe == Some(FailsafeState::Primary));
    let roll = Command::new(
        true,
        ControlInput::AbsoluteRate(AbsoluteRateCommand {
            roll_radps: FLIP_RADPS,
            thrust: settled.thrust,
            ..Default::default()
        }),
    );

    let mut flown = RateStream::default();
    let period_ticks = common::ticks(period_s);
    let stream_ticks = common::ticks(stream_s);
    for i in 0..stream_ticks {
        let control = (i % period_ticks == 0).then_some(Control::Command(roll));
        flown.fell_back_while_streaming |= step(control).failsafe != Some(FailsafeState::Primary);
    }
    // The last command went out on the last period's first tick.
    let since_last_s = common::seconds((stream_ticks - 1) % period_ticks);
    for i in 1..=common::ticks(2.0) {
        let ticked = step(None);
        if ticked.failsafe == Some(FailsafeState::Primary) {
            flown.rotation_deg += ticked.roll_radps.abs().to_degrees() * TICK.as_secs_f32();
        } else if flown.handover_s.is_none() {
            flown.handover_s = Some(since_last_s + common::seconds(i));
        }
    }
    flown
}

/// Most roll a cut flip stream may fly before the hold, in degrees: half a turn. Measured 132°
/// on a 50 Hz stream; flying its last rates until the 1 s `timeout_s` turned 704° (#779). 1.36×
/// margin.
const CUT_STREAM_MAX_ROLL_DEG: f32 = 180.0;

/// A body-rate stream that stops hands over to the hold after `rate_stream_timeout_s` (within
/// two ticks), though heartbeats go on, so a flip stops within
/// [`CUT_STREAM_MAX_ROLL_DEG`].
#[test]
fn a_cut_body_rate_stream_hands_over_within_half_a_turn() {
    let flown = cut_rate_stream(0.02, 0.5);
    check!(!flown.fell_back_while_streaming, "{flown:?}");
    check!(flown.rotation_deg <= CUT_STREAM_MAX_ROLL_DEG, "{flown:?}");
    let handover_s = FailsafeConfig::default().rate_stream_timeout_s + 2.0 * TICK.as_secs_f32();
    check!(
        flown.handover_s.is_some_and(|s| s <= handover_s),
        "{flown:?}"
    );
}

/// A body-rate stream at 10 Hz, half `rate_stream_timeout_s` apart, keeps flying: the shorter
/// timeout doesn't drop a slow but live stream into the hold.
#[test]
fn a_slow_body_rate_stream_keeps_flying() {
    let flown = cut_rate_stream(0.1, 1.0);
    check!(!flown.fell_back_while_streaming, "{flown:?}");
}
