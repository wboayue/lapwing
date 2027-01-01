//! Failsafe handover: a companion flies the vehicle over the link (`FcLink::wire_linked`), goes
//! silent, and comes back. `FailsafeCommander` hands over to `HoldCommander`, which holds the
//! vehicle where it was, armed, and back to the link once it's heard again, in the regime the
//! hold flew. A body-rate stream that stops hands over sooner, so the vehicle stops turning. A
//! link lost for good ends in a land, or, for a copter already on the ground, in a disarm there. A
//! land the link asks for on the ground disarms there too.

mod common;

use std::time::Duration;

use assert2::check;
use lapwing::commanders::{FailsafeCommander, FailsafeConfig, HoldCommander, LinkedCommander};
use lapwing::guidance::copter::CopterGuidance;
use lapwing::mixers::TableMixer;
use lapwing::stabilizers::copter::CopterStabilizer;
use lapwing::{
    AbsoluteRateCommand, AltitudeHoldCommand, AttitudeCommand, Command, Commander, ControlInput,
    ControlMode, FailsafeState, FlightLoop, FlightMode, FlightRegime, Guidance, LandCommand,
    TelemetryPublisher, Vec3, Vehicle, WaypointCommand,
};
use lapwing_link::fc::{FcLink, FcLinkConfig};
use lapwing_link::loopback::{Loopback, LoopbackLink};
use lapwing_link::publisher::LinkPublisherConfig;
use lapwing_link::{Control, Downlink, MAX_FRAME_LEN, RecvMessage, SendMessage, Uplink};
use lapwing_sim::{Gust, Wind, airframes};

use common::quadplane::{QuadPlanePlant, quadplane_pipeline};
use common::valley::{ChopsThrottle, HeardUntil, OverValley};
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
            hand_over_landed(&mut flight_loop);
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
        hand_over_landed(&mut flight_loop);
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

/// Hands the failsafe guidance's ground reading before a tick, as a copter's application does.
fn hand_over_landed<P: LinkedCommander, V: Vehicle, T: TelemetryPublisher>(
    flight_loop: &mut FlightLoop<
        FailsafeCommander<P, HoldCommander>,
        V,
        CopterGuidance,
        CopterStabilizer,
        TableMixer<4>,
        T,
    >,
) {
    let landed = flight_loop.guidance().landed();
    let touched_down = flight_loop.guidance().touched_down();
    let commander = flight_loop.commander_mut();
    commander.set_landed(landed);
    commander.set_touched_down(touched_down);
}

/// Inputs a companion sends, each by the seconds after it arms.
type Plan = Vec<(f32, ControlInput)>;

/// A flight on the link that loses it.
struct Loss {
    wind: Wind,
    /// The guidance's `descent_accel_mps2`: how fast a descent speeds up.
    descent_accel_mps2: f32,
    failsafe: FailsafeConfig,
    plan: Plan,
    /// How long the companion talks after it arms, then how long it is silent (`None`: for
    /// good), and how long the vehicle flies from the silence, in s.
    talk_s: f32,
    silent_s: Option<f32>,
    fly_s: f32,
    /// What the companion sends once, by the seconds from the silence.
    later: Vec<(f32, Control)>,
}

impl Default for Loss {
    /// A hover at [`ALTITUDE_M`], settled, then silent for good.
    fn default() -> Self {
        Self {
            wind: Wind::default(),
            descent_accel_mps2: airframes::quad_x().guidance.descent_accel_mps2,
            failsafe: FailsafeConfig::default(),
            plan: vec![(0.0, waypoint(ALTITUDE_M))],
            talk_s: 15.0,
            silent_s: None,
            fly_s: 40.0,
            later: Vec::new(),
        }
    }
}

fn waypoint(altitude_m: f32) -> ControlInput {
    ControlInput::Waypoint(WaypointCommand {
        altitude_m,
        ..Default::default()
    })
}

/// What a [`Loss`] flew after the companion went silent.
#[derive(Debug, Default)]
struct LostLink {
    /// The height when the silence began, in m.
    lost_at_m: f32,
    /// Seconds from the silence to the hold flying (`link_ok` false), and to the hold's land.
    held_s: Option<f32>,
    landing_s: Option<f32>,
    /// Seconds from the silence to the first disarmed tick, and the height then, in m.
    disarmed_s: Option<f32>,
    disarmed_at_m: f32,
    /// Disarmed on every tick after the first.
    stayed_disarmed: bool,
    /// Largest horizontal distance from where the silence began, and highest height, in m.
    drift_m: f32,
    highest_m: f32,
    /// Status texts sent after the silence.
    statuses: Vec<String>,
    /// At the end: who flew, armed, and the height in m.
    end: (Option<FailsafeState>, bool, f32),
}

/// `quad_x` hovering at [`ALTITUDE_M`], silent for `silent_s` (`None`: for good), flown `fly_s`
/// from the silence.
fn lose_the_link(silent_s: Option<f32>, fly_s: f32) -> LostLink {
    fly_loss(Loss {
        silent_s,
        fly_s,
        ..Loss::default()
    })
}

/// `quad_x` flying `loss` over the link: connected for 2 s (the failsafe trusts the link after its
/// recovery time), armed, and flown.
fn fly_loss(loss: Loss) -> LostLink {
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
    let commander = FailsafeCommander::new(link_commander, HoldCommander::default(), loss.failsafe)
        .expect("valid config");
    let mut airframe = airframes::quad_x();
    airframe.guidance.descent_accel_mps2 = loss.descent_accel_mps2;
    let plant = Plant::in_wind(airframe, loss.wind);
    let mut flight_loop = common::pipeline(&plant, commander, telemetry);

    let mut buf = [0u8; MAX_FRAME_LEN];
    let mut recv = [0u8; MAX_FRAME_LEN];
    let mut send = |companion: &mut LoopbackLink<'_, DEPTH>, control: Control| {
        companion
            .send_message(&Uplink::Control(control), &mut buf)
            .expect("loopback has room");
    };
    let heartbeat_ticks = common::ticks(HEARTBEAT.as_secs_f32());
    let connect_ticks = common::ticks(2.0);
    let talk_ticks = connect_ticks + common::ticks(loss.talk_s);
    let fly_ticks = common::ticks(loss.fly_s);
    let silent_ticks = loss.silent_s.map_or(fly_ticks, common::ticks);
    let mut flown = LostLink {
        stayed_disarmed: true,
        ..LostLink::default()
    };
    let mut start = Vec3::zeros();
    for tick in 0..talk_ticks + fly_ticks {
        if tick == connect_ticks {
            send(&mut companion, Control::Arm(true));
        }
        for &(from_s, input) in &loss.plan {
            if tick == connect_ticks + common::ticks(from_s) {
                send(&mut companion, Control::Command(Command::new(true, input)));
            }
        }
        for (at_s, control) in &loss.later {
            if tick == talk_ticks + common::ticks(*at_s) {
                send(&mut companion, control.clone());
            }
        }
        let silent = (talk_ticks..talk_ticks + silent_ticks).contains(&tick);
        if !silent && tick % heartbeat_ticks == 0 {
            send(&mut companion, Control::Heartbeat);
        }
        hand_over_landed(&mut flight_loop);
        poller.poll(&mut flight_loop).expect("loopback receives");
        flight_loop.step(TICK);
        let downlink: Vec<_> = std::iter::from_fn(|| {
            companion
                .recv_message::<Downlink>(&mut recv)
                .expect("valid frame")
        })
        .collect();
        let position_m = flight_loop.state().position_m;
        if tick < talk_ticks {
            start = position_m;
            continue;
        }
        if tick == talk_ticks {
            assert!(flight_loop.armed(), "armed on the link");
            flown.lost_at_m = start.z;
        }
        let since_s = common::seconds(tick + 1 - talk_ticks);
        for message in downlink {
            match message {
                Downlink::Heartbeat { link_ok, mode, .. } => {
                    if !link_ok && flown.held_s.is_none() {
                        flown.held_s = Some(since_s);
                    }
                    if !link_ok && mode == ControlMode::Land && flown.landing_s.is_none() {
                        flown.landing_s = Some(since_s);
                    }
                }
                Downlink::Status(text) => flown.statuses.push(text.as_str().to_owned()),
                _ => {}
            }
        }
        flown.drift_m = flown.drift_m.max((position_m.xy() - start.xy()).norm());
        flown.highest_m = flown.highest_m.max(position_m.z);
        if !flight_loop.armed() && flown.disarmed_s.is_none() {
            flown.disarmed_s = Some(since_s);
            flown.disarmed_at_m = position_m.z;
        }
        flown.stayed_disarmed &= flown.disarmed_s.is_none() || !flight_loop.armed();
    }
    flown.end = (
        flight_loop.commander().failsafe(),
        flight_loop.armed(),
        flight_loop.state().position_m.z,
    );
    flown
}

/// The companion lost for good over a hover: the hold flies for `FS_LAND_AFTER`, lands at the
/// hold point, and disarms on the ground, with no sticks, as ArduPilot's and PX4's link loss
/// failsafes end in a land (#1034).
#[test]
fn a_link_lost_for_good_lands_and_disarms() {
    let failsafe = FailsafeConfig::default();
    let guidance = airframes::quad_x().guidance;
    let heartbeat_s = HEARTBEAT.as_secs_f32();
    let flown = lose_the_link(None, 40.0);

    // The hold flies within the timeout plus a heartbeat, and lands `land_after_s` after; the
    // last message came up to a heartbeat before the silence, and a heartbeat reports the land.
    let held_s = failsafe.timeout_s + heartbeat_s;
    check!(flown.held_s.is_some_and(|s| s <= held_s), "{flown:?}");
    let land_s = failsafe.timeout_s + failsafe.land_after_s;
    check!(
        flown
            .landing_s
            .is_some_and(|s| (s - land_s).abs() <= heartbeat_s),
        "{flown:?}"
    );
    check!(
        flown.statuses.contains(&"Link quiet: landing".to_owned()),
        "{flown:?}"
    );
    // Down within the hold, the descent at `land_speed_mps` (PX4's `MPC_LAND_SPEED`), and the two
    // pushes that tell the ground; the descent's ramp and the wait for a still touch add 0.6 s
    // (measured), and 0.4 s more is margin.
    let descent_s = ALTITUDE_M / guidance.land_speed_mps;
    let push = guidance.land_push;
    let disarm_by_s = land_s + descent_s + 2.0 * (push.still_s + push.push_s) + 1.0;
    check!(
        flown.disarmed_s.is_some_and(|s| s <= disarm_by_s),
        "{flown:?}"
    );
    check!(flown.disarmed_at_m < 0.05, "on the ground: {flown:?}");
    check!(flown.stayed_disarmed, "{flown:?}");
    check!(flown.end.0 == Some(FailsafeState::Fallback), "{flown:?}");
    // At the hold point, never climbing out of the hold.
    check!(flown.drift_m < common::CALM_HORIZONTAL_M, "{flown:?}");
    check!(
        flown.highest_m < ALTITUDE_M + common::CALM_ALTITUDE_M,
        "{flown:?}"
    );
}

/// The companion back before `FS_LAND_AFTER` keeps the outage a hold, handed back to the link
/// as before; back mid-land, the link takes the vehicle back as from the hold (#1034).
#[test]
fn a_link_back_before_or_during_the_land_flies_on() {
    // (case, silent for s, lands)
    let cases = [
        ("back before the time: never lands", 5.0, false),
        ("back mid-land: climbs back to the hover", 13.0, true),
    ];
    for (case, silent_s, lands) in cases {
        let flown = lose_the_link(Some(silent_s), 30.0);
        check!(flown.landing_s.is_some() == lands, "{case}: {flown:?}");
        check!(
            flown.statuses.contains(&"Link quiet: landing".to_owned()) == lands,
            "{case}: {flown:?}"
        );
        check!(flown.disarmed_s.is_none(), "{case}: {flown:?}");
        let (state, armed, altitude_m) = flown.end;
        check!(state == Some(FailsafeState::Primary), "{case}: {flown:?}");
        check!(armed, "{case}");
        check!(
            (altitude_m - ALTITUDE_M).abs() < common::CALM_ALTITUDE_M,
            "{case}: {flown:?}"
        );
    }
}

/// Longest a copter armed on the ground may stay armed after the link's last message, in s:
/// ArduPilot's `FS_GCS_TIMEOUT` (5 s), when `Copter::should_disarm_on_failsafe` disarms a landed
/// copter, plus the heartbeat the last message may be ahead of the silence by (measured 4.9 s
/// from the silence).
const GROUND_DISARM_BY_S: f32 = 5.0 + HEARTBEAT.as_secs_f32();

/// `input` sent with every heartbeat for `for_s`, as a joystick's is: the link goes stale without
/// commands while it flies sticks.
fn stream(input: ControlInput, for_s: f32) -> Plan {
    (0..common::ticks(for_s) / common::ticks(HEARTBEAT.as_secs_f32()))
        .map(|i| (i as f32 * HEARTBEAT.as_secs_f32(), input))
        .collect()
}

/// What `quad_x` flew when the link was lost with it on the ground: (case, plan, talk s).
fn on_the_ground() -> [(&'static str, Plan, f32); 4] {
    let spooling = ControlInput::AltitudeHold(AltitudeHoldCommand {
        climb: 0.1,
        ..Default::default()
    });
    let idle = ControlInput::Attitude(AttitudeCommand::default());
    let down = ControlInput::AltitudeHold(AltitudeHoldCommand {
        climb: -1.0,
        ..Default::default()
    });
    let hover_then_down = std::iter::once((0.0, waypoint(5.0)))
        .chain(
            stream(down, 20.0)
                .into_iter()
                .map(|(t, input)| (t + 10.0, input)),
        )
        .collect();
    [
        ("a waypoint at 0 m", vec![(0.0, waypoint(0.0))], 3.0),
        ("sticks at zero throttle", stream(idle, 3.0), 3.0),
        ("altitude hold, spooling up", vec![(0.0, spooling)], 0.1),
        ("back on the ground after a hover", hover_then_down, 30.0),
    ]
}

/// A copter armed on the ground whose link is lost for good disarms there within
/// [`GROUND_DISARM_BY_S`], with no sticks, and stays disarmed, whether or not the hold lands a
/// link lost in flight (#1047).
#[test]
fn an_armed_copter_on_the_ground_disarms_when_the_link_stays_lost() {
    for land_after_s in [FailsafeConfig::default().land_after_s, 0.0] {
        for (case, plan, talk_s) in on_the_ground() {
            let case = format!("{case}, FS_LAND_AFTER {land_after_s}");
            let flown = fly_loss(Loss {
                plan,
                talk_s,
                failsafe: FailsafeConfig {
                    land_after_s,
                    ..FailsafeConfig::default()
                },
                fly_s: 65.0,
                ..Loss::default()
            });
            check!(flown.lost_at_m < 0.05, "{case}: {flown:?}");
            check!(
                flown.disarmed_s.is_some_and(|s| s <= GROUND_DISARM_BY_S),
                "{case}: {flown:?}"
            );
            check!(flown.disarmed_at_m < 0.05, "{case}: {flown:?}");
            check!(flown.stayed_disarmed, "{case}: {flown:?}");
            let texts = flown
                .statuses
                .iter()
                .filter(|text| *text == "Link quiet: disarmed");
            check!(texts.count() == 1, "{case}: {flown:?}");
        }
    }
}

/// Longest a copter on the ground may stay armed after the link asks it to land, in s: ArduCopter's
/// `LAND_DETECTOR_TRIGGER_SEC` and PX4's `MulticopterLandDetector` both wait 1 s, plus 0.1 s
/// (measured 1.004 s).
const GROUND_LAND_DISARM_BY_S: f32 = 1.1;

/// `quad_x` flying `plan` for `talk_s`, then asked to land where it armed, the link alive
/// throughout. [`LostLink`]'s times count from the land.
fn fly_land(plan: Plan, talk_s: f32) -> LostLink {
    fly_land_at(plan, talk_s, Loss::default().descent_accel_mps2)
}

/// [`fly_land`], the descent speeding up at `descent_accel_mps2`.
fn fly_land_at(mut plan: Plan, talk_s: f32, descent_accel_mps2: f32) -> LostLink {
    plan.push((talk_s, ControlInput::Land(LandCommand::default())));
    fly_loss(Loss {
        plan,
        talk_s,
        silent_s: Some(0.0),
        fly_s: 30.0,
        descent_accel_mps2,
        ..Loss::default()
    })
}

/// A land the link asks for on an armed copter on the ground, which never descends, disarms it
/// there, however it was armed (#1066).
#[test]
fn a_land_asked_for_on_the_ground_disarms() {
    let idle = ControlInput::Attitude(AttitudeCommand::default());
    let spooling = ControlInput::AltitudeHold(AltitudeHoldCommand {
        climb: 0.1,
        ..Default::default()
    });
    // (case, plan before the land, how long it flies, in s)
    let cases = [
        ("under a waypoint at 0 m", vec![(0.0, waypoint(0.0))], 5.0),
        ("on idle sticks", stream(idle, 5.0), 5.0),
        ("with the land", vec![], 0.0),
        ("spooling up 0.1 s", vec![(0.0, spooling)], 0.1),
        ("spooling up 0.5 s", vec![(0.0, spooling)], 0.5),
    ];
    for (case, plan, talk_s) in cases {
        let flown = fly_land(plan, talk_s);
        let row = format!("{case}: {flown:?}");
        check!(flown.held_s.is_none(), "{row}: the link flies");
        check!(
            flown
                .disarmed_s
                .is_some_and(|s| s <= GROUND_LAND_DISARM_BY_S),
            "{row}"
        );
        check!(flown.highest_m < 0.05, "{row}: never left the ground");
        check!(flown.stayed_disarmed, "{row}");
    }
}

/// A descent that speeds up so gently, in m/s², that a copter stays under the 0.1 m/s that counts
/// as stopped for 2 s: longer than the touchdown hold, so only guidance's reading tells the start
/// of a land from the ground (0.22 s at the airframes' defaults).
const GENTLE_DESCENT_MPS2: f32 = 0.05;

/// A land the link asks for in the air disarms only once down: from a hover, from one the land
/// leaves gently, and with the throttle chopped for a tick just before it, when guidance reads the
/// copter landed in the air (#1066).
#[test]
fn a_land_asked_for_in_the_air_disarms_only_once_down() {
    let idle = ControlInput::Attitude(AttitudeCommand::default());
    let chopped_s = 15.0 + TICK.as_secs_f32();
    let default_mps2 = Loss::default().descent_accel_mps2;
    let hover = || vec![(0.0, waypoint(5.0))];
    // (case, plan before the land, how long it flies in s, the height then in m, the descent's
    // acceleration)
    let cases = [
        ("5 m hover", hover(), 15.0, 5.0, default_mps2),
        // It brakes its climb as gently, so it takes longer to settle.
        ("5 m hover, gently", hover(), 40.0, 5.0, GENTLE_DESCENT_MPS2),
        (
            "0.6 m hover, throttle chopped a tick",
            vec![(0.0, waypoint(0.6)), (15.0, idle)],
            chopped_s,
            0.6,
            default_mps2,
        ),
    ];
    for (case, plan, talk_s, height_m, descent_accel_mps2) in cases {
        let flown = fly_land_at(plan, talk_s, descent_accel_mps2);
        let row = format!("{case}: {flown:?}");
        check!((flown.lost_at_m - height_m).abs() < 0.1, "{row}");
        check!(
            flown.disarmed_s.is_some() && flown.disarmed_at_m < 0.05,
            "{row}"
        );
        check!(flown.stayed_disarmed, "{row}");
    }
}

/// A hover whose link is lost never disarms before its land touches down, however low (#1047).
#[test]
fn a_hover_whose_link_is_lost_disarms_only_once_down() {
    let crosswind = Wind {
        steady_mps: Vec3::new(0.0, 8.0, 0.0),
        gust: None,
    };
    // (waypoint in m, the height it hovers at in m: a low one is held 0.5 m up, wind)
    let cases = [
        (0.3, 0.5, Wind::default()),
        (1.0, 1.0, Wind::default()),
        (5.0, 5.0, Wind::default()),
        (5.0, 5.0, crosswind),
    ];
    for (waypoint_m, height_m, wind) in cases {
        let flown = fly_loss(Loss {
            plan: vec![(0.0, waypoint(waypoint_m))],
            wind,
            ..Loss::default()
        });
        let case = format!("{waypoint_m} m, {wind:?}: {flown:?}");
        check!((flown.lost_at_m - height_m).abs() < 0.1, "{case}");
        // The hold flies out its time first.
        let land_s = flown.landing_s.expect("lands");
        check!(flown.disarmed_s.is_some_and(|s| s > land_s), "{case}");
        check!(flown.disarmed_at_m < 0.05, "{case}");
        check!(flown.stayed_disarmed, "{case}");
    }
}

/// On the ground, under a waypoint, a short dropout keeps the arm: the link flies again. A longer
/// one disarms; the link's return arms nothing by itself, and a new request arms and climbs
/// (#1047).
#[test]
fn a_dropout_on_the_ground_disarms_only_past_the_ground_disarm() {
    let grounded = |silent_s, later| {
        fly_loss(Loss {
            plan: vec![(0.0, waypoint(0.0))],
            talk_s: 3.0,
            silent_s: Some(silent_s),
            later,
            ..Loss::default()
        })
    };
    let short = grounded(3.0, vec![]);
    check!(short.disarmed_s.is_none(), "{short:?}");
    check!(short.end.0 == Some(FailsafeState::Primary), "{short:?}");

    let long = grounded(6.0, vec![]);
    check!(
        long.disarmed_s.is_some_and(|s| s <= GROUND_DISARM_BY_S),
        "{long:?}"
    );
    check!(long.stayed_disarmed, "{long:?}");
    check!(long.end.0 == Some(FailsafeState::Primary), "{long:?}");

    let hover = Control::Command(Command::new(true, waypoint(ALTITUDE_M)));
    let again = grounded(6.0, vec![(10.0, Control::Arm(true)), (10.0, hover)]);
    let (state, armed, height_m) = again.end;
    check!(state == Some(FailsafeState::Primary) && armed, "{again:?}");
    check!(
        (height_m - ALTITUDE_M).abs() < common::CALM_ALTITUDE_M,
        "{again:?}"
    );
}

/// A dropout shorter than the ground disarm still ends in it when no command takes the copter
/// back: with sticks at idle (what the pilot's arm service sends) the failsafe waits for them to
/// move once they stream again, and with no stream the link stays stale though it heartbeats.
/// Either way the hold flies on, and its time counts (#1047).
#[test]
fn a_short_dropout_with_idle_sticks_disarms_on_the_ground_all_the_same() {
    let idle = ControlInput::Attitude(AttitudeCommand::default());
    let command = |s: f32| (s, Control::Command(Command::new(true, idle)));
    for silent_s in [1.5, 3.0] {
        // (the idle sticks stream again, the text announcing the disarm)
        for (streams, text) in [
            (true, "Link back: disarmed"),
            (false, "Link quiet: disarmed"),
        ] {
            let later = if streams {
                stream(idle, 40.0 - silent_s)
                    .into_iter()
                    .map(|(at_s, _)| command(silent_s + at_s))
                    .collect()
            } else {
                Vec::new()
            };
            let flown = fly_loss(Loss {
                plan: stream(idle, 3.0),
                talk_s: 3.0,
                silent_s: Some(silent_s),
                later,
                ..Loss::default()
            });
            let row = format!("silent {silent_s} s, streams again: {streams}: {flown:?}");
            check!(
                flown.disarmed_s.is_some_and(|s| s <= GROUND_DISARM_BY_S),
                "{row}"
            );
            // Not sooner than the wait: from the timeout, a heartbeat's slack before it.
            let failsafe = FailsafeConfig::default();
            let wait_s = failsafe.timeout_s + failsafe.ground_disarm_after_s;
            let from_s = wait_s - HEARTBEAT.as_secs_f32();
            check!(flown.disarmed_s.is_some_and(|s| s >= from_s), "{row}");
            check!(flown.stayed_disarmed, "{row}");
            let texts = flown.statuses.iter().filter(|t| t.ends_with(": disarmed"));
            check!(texts.collect::<Vec<_>>() == [text], "{row}");
        }
    }
}

/// The throttle chopped just above the ground as the link is lost: guidance takes the copter for
/// landed while it falls, and it isn't disarmed until it is down (#1047).
#[test]
fn a_throttle_chop_near_the_ground_never_disarms_in_the_air() {
    let idle = ControlInput::Attitude(AttitudeCommand::default());
    let failsafe = FailsafeConfig {
        timeout_s: 0.1,
        ..FailsafeConfig::default()
    };
    for ground_disarm_after_s in [failsafe.ground_disarm_after_s, 0.0] {
        let flown = fly_loss(Loss {
            plan: vec![(0.0, waypoint(0.9)), (15.0, idle)],
            talk_s: 15.1,
            failsafe: FailsafeConfig {
                ground_disarm_after_s,
                ..failsafe
            },
            ..Loss::default()
        });
        check!(flown.lost_at_m > 0.5, "{flown:?}");
        check!(
            flown.disarmed_s.is_some() && flown.disarmed_at_m < 0.05,
            "{flown:?}"
        );
    }
}

/// When the link goes quiet over the valley, in s.
const VALLEY_LOST_S: f32 = 130.0;

/// `heavy_quad`, its motors a fifth weak, over a valley: below the height it took off at, its
/// throttle chopped, it goes on falling for seconds after the hold takes over, past the 4 s
/// `ground_disarm_after_s`. Told all the way down that guidance reads it landed, as guidance once
/// did (#1067), the failsafe doesn't disarm it, since it isn't at rest: in calm, in rising air
/// that slows the fall, and with no ground speed known (#1047).
#[test]
fn a_copter_falling_over_a_valley_is_never_disarmed_as_landed() {
    /// Flown past the hold taking over, in s: longer than the longest fall here (6.9 s
    /// measured), and before the 10 s `land_after_s`.
    const FLY_S: f32 = 9.0;
    for updraft_mps in [0.0, 3.0, 6.0] {
        for chop_s in [3.0, 8.0] {
            for ground_speed_known in [true, false] {
                let row = format!(
                    "updraft {updraft_mps} m/s, chopped {chop_s} s before, ground speed known: \
                     {ground_speed_known}"
                );
                let flown = fall_over_a_valley(updraft_mps, chop_s, ground_speed_known, FLY_S);
                let wait_s = FailsafeConfig::default().ground_disarm_after_s;
                check!(flown.fell_s > wait_s, "{row}: tests nothing: {flown:?}");
                check!(flown.disarmed_at_m.is_none(), "{row}: {flown:?}");
                check!(flown.end_m > 10.0, "{row}: in the air: {flown:?}");
            }
        }
    }
}

/// What a fall over a valley flew after the hold took over.
#[derive(Debug)]
struct Fall {
    /// How long it went on before it climbed, the failsafe told it was landed, in s.
    fell_s: f32,
    /// The height it disarmed at, and the height at the end, in m.
    disarmed_at_m: Option<f32>,
    end_m: f32,
}

/// `heavy_quad` flown by [`ChopsThrottle`] over a 500 m valley, in an updraft peaking at
/// `updraft_mps` 10 s after the link is lost, for `fly_s` after the hold takes over, the failsafe
/// told it is landed until it climbs.
fn fall_over_a_valley(updraft_mps: f32, chop_s: f32, ground_speed_known: bool, fly_s: f32) -> Fall {
    let failsafe = FailsafeConfig::default();
    let airframe = airframes::heavy_quad();
    let updraft = Gust {
        start_s: VALLEY_LOST_S - 10.0,
        duration_s: 40.0,
        peak_mps: Vec3::new(0.0, 0.0, updraft_mps),
    };
    let wind = Wind {
        steady_mps: Vec3::zeros(),
        gust: Some(updraft),
    };
    let mut plant = Plant::in_wind(airframe, wind);
    plant.perturbations.motor_thrust_scale = [0.8; 8];
    let link = ChopsThrottle::new(waypoint(0.5), VALLEY_LOST_S - chop_s);
    let commander = FailsafeCommander::new(
        HeardUntil::new(link, VALLEY_LOST_S),
        HoldCommander::default(),
        failsafe,
    )
    .expect("valid config");
    let vehicle = OverValley::new(plant.vehicle(), 500.0, 5.0, 115.0)
        .with_ground_speed_known(ground_speed_known);
    let mut flight_loop = FlightLoop::new(
        commander,
        vehicle,
        CopterGuidance::new(airframe.guidance),
        CopterStabilizer::new(airframe.stabilizer),
        airframe.mixer,
        (),
    );
    flight_loop.prime();
    let held_s = VALLEY_LOST_S + failsafe.timeout_s;
    /// Climbing faster than this, in m/s, guidance reads a landed copter airborne.
    const CLIMBS_MPS: f32 = 0.2;
    let mut climbed = false;
    let mut fall = Fall {
        fell_s: 0.0,
        disarmed_at_m: None,
        end_m: f32::NAN,
    };
    for tick in 1..=common::ticks(held_s + fly_s) {
        let since_s = common::seconds(tick) - held_s;
        climbed |= since_s > 0.0 && flight_loop.state().velocity_mps.z > CLIMBS_MPS;
        flight_loop.commander_mut().set_landed(Some(!climbed));
        flight_loop.step(TICK);
        fall.end_m = flight_loop.vehicle().truth_m();
        if since_s <= 0.0 {
            continue;
        }
        if !climbed {
            fall.fell_s = since_s;
        }
        if !flight_loop.armed() && fall.disarmed_at_m.is_none() {
            fall.disarmed_at_m = Some(fall.end_m);
        }
    }
    fall
}
