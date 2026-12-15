use assert2::{assert, check};
use heapless::spsc::Queue;
use lapwing::{AttitudeCommand, Command, ControlInput};

use super::*;
use crate::loopback::{FailingLink, LinkDown, Loopback, LoopbackLink};
use crate::{LinkTx, SendMessage, encode_vec};

fn hover() -> Command {
    Command::armed(ControlInput::Attitude(AttitudeCommand {
        throttle: 0.5,
        ..Default::default()
    }))
}

fn send_all(companion: &mut LoopbackLink<'_, 16>, msgs: &[Uplink]) {
    let mut buf = [0u8; MAX_FRAME_LEN];
    for msg in msgs {
        companion.send_message(msg, &mut buf).unwrap();
    }
}

fn list() -> Uplink {
    Uplink::Param(ParamRequest::List)
}

#[test]
fn routes_params_and_control_to_their_queues() {
    let loopback = Loopback::<16>::new();
    let (mut companion, fc) = loopback.split();
    let mut params = Queue::<ParamRequest, 8>::new();
    let mut control = Queue::<Control, 8>::new();
    let (to_server, mut server) = params.split();
    let (to_commander, mut commander) = control.split();
    let mut router = UplinkRouter::new(fc, 16)
        .with_params(to_server)
        .with_control(to_commander);

    let controls = [
        Control::Heartbeat,
        Control::Command(hover()),
        Control::Arm(true),
    ];
    let mut msgs: Vec<_> = controls.iter().cloned().map(Uplink::Control).collect();
    msgs.insert(1, list());
    send_all(&mut companion, &msgs);

    check!(
        router.poll()
            == Ok(RouteStats {
                frames: 4,
                ..Default::default()
            })
    );
    check!(server.dequeue() == Some(ParamRequest::List));
    check!(server.dequeue() == None);
    let routed: Vec<_> = core::iter::from_fn(|| commander.dequeue()).collect();
    check!(routed == controls);
}

/// Autotune requests go to their own queue, in order; without one they're dropped and counted.
#[test]
fn routes_autotune_requests_to_their_queue() {
    use crate::autotune::AutotuneRequest;

    let loopback = Loopback::<16>::new();
    let (mut companion, fc) = loopback.split();
    let mut autotune = Queue::<AutotuneRequest, 4>::new();
    let (to_host, mut host) = autotune.split();
    let mut router = UplinkRouter::new(fc, 16).with_autotune(to_host);
    let requests = [AutotuneRequest::Start, AutotuneRequest::Stop];
    send_all(&mut companion, &requests.map(Uplink::Autotune));

    check!(router.poll().map(|stats| (stats.frames, stats.dropped)) == Ok((2, 0)));
    let routed: Vec<_> = core::iter::from_fn(|| host.dequeue()).collect();
    check!(routed == requests);

    let loopback = Loopback::<16>::new();
    let (mut companion, fc) = loopback.split();
    let mut router = UplinkRouter::new(fc, 16);
    send_all(&mut companion, &[Uplink::Autotune(AutotuneRequest::Start)]);
    check!(router.poll().map(|stats| stats.dropped) == Ok(1));
}

/// Diagnostics requests go to their own queue, in order; without one they're dropped and
/// counted.
#[test]
fn routes_diagnostics_requests_to_their_queue() {
    use crate::diagnostics::DiagnosticsRequest;

    let loopback = Loopback::<16>::new();
    let (mut companion, fc) = loopback.split();
    let mut diagnostics = Queue::<DiagnosticsRequest, 4>::new();
    let (to_host, mut host) = diagnostics.split();
    let mut router = UplinkRouter::new(fc, 16).with_diagnostics(to_host);
    let requests = [
        DiagnosticsRequest::Health,
        DiagnosticsRequest::CrashReport,
        DiagnosticsRequest::Reboot {
            to_bootloader: true,
        },
    ];
    send_all(&mut companion, &requests.map(Uplink::Diagnostics));

    check!(router.poll().map(|stats| (stats.frames, stats.dropped)) == Ok((3, 0)));
    let routed: Vec<_> = core::iter::from_fn(|| host.dequeue()).collect();
    check!(routed == requests);

    let loopback = Loopback::<16>::new();
    let (mut companion, fc) = loopback.split();
    let mut router = UplinkRouter::new(fc, 16);
    send_all(
        &mut companion,
        &[Uplink::Diagnostics(DiagnosticsRequest::Health)],
    );
    check!(router.poll().map(|stats| stats.dropped) == Ok(1));
}

#[test]
fn summed_stats_add_each_count_and_saturate() {
    let stats = |frames, decode_errors, dropped| RouteStats {
        frames,
        decode_errors,
        dropped,
    };
    check!(stats(1, 2, 3).saturating_add(stats(10, 20, 30)) == stats(11, 22, 33));
    check!(
        stats(usize::MAX, 1, usize::MAX - 1).saturating_add(stats(1, usize::MAX, 5))
            == stats(usize::MAX, usize::MAX, usize::MAX)
    );
}

#[test]
fn drops_and_counts_what_has_no_room_or_no_consumer() {
    let control = Uplink::Control;
    // (case, messages, expected dropped); params get a queue with room for one, control none
    let cases = [
        (
            "control without a control queue",
            vec![control(Control::Heartbeat), control(Control::Arm(true))],
            2,
        ),
        ("params beyond a full queue", vec![list(); 3], 2),
    ];
    for (case, msgs, dropped) in &cases {
        let loopback = Loopback::<16>::new();
        let (mut companion, fc) = loopback.split();
        let mut params = Queue::<ParamRequest, 2>::new();
        let (to_server, _server) = params.split();
        let mut router = UplinkRouter::new(fc, 16).with_params(to_server);

        send_all(&mut companion, msgs);
        let stats = router.poll().unwrap();
        check!(stats.frames == msgs.len(), "{case}");
        check!(stats.dropped == *dropped, "{case}");
    }
}

#[test]
fn router_without_queues_drops_everything() {
    let loopback = Loopback::<16>::new();
    let (mut companion, fc) = loopback.split();
    let mut router = UplinkRouter::new(fc, 16);

    send_all(
        &mut companion,
        &[list(), Uplink::Control(Control::Heartbeat)],
    );

    check!(
        router.poll()
            == Ok(RouteStats {
                frames: 2,
                decode_errors: 0,
                dropped: 2
            })
    );
}

#[test]
fn counts_corrupt_frames_and_keeps_routing() {
    let loopback = Loopback::<16>::new();
    let (mut companion, fc) = loopback.split();
    let mut params = Queue::<ParamRequest, 4>::new();
    let (to_server, mut server) = params.split();
    let mut router = UplinkRouter::new(fc, 16).with_params(to_server);

    let mut corrupt = encode_vec(&Uplink::Control(Control::Heartbeat));
    corrupt[1] ^= 0x55;
    companion.send(&corrupt).unwrap();
    send_all(&mut companion, &[list()]);

    let stats = router.poll().unwrap();
    check!(
        stats
            == RouteStats {
                frames: 2,
                decode_errors: 1,
                dropped: 0
            }
    );
    check!(server.dequeue() == Some(ParamRequest::List));
}

#[test]
fn reads_at_most_the_frame_limit_per_poll() {
    let loopback = Loopback::<16>::new();
    let (mut companion, fc) = loopback.split();
    let mut params = Queue::<ParamRequest, 8>::new();
    let (to_server, _server) = params.split();
    let mut router = UplinkRouter::new(fc, 2).with_params(to_server);

    send_all(&mut companion, &vec![list(); 5]);

    let frames: Vec<_> = (0..4).map(|_| router.poll().unwrap().frames).collect();
    check!(frames == [2, 2, 1, 0]);
}

/// A full control queue stops the poll: the controls behind it wait in the transport, in
/// order, until the commander drains the queue, rather than being dropped (#808).
#[test]
fn full_control_queue_leaves_the_rest_for_the_next_poll() {
    let loopback = Loopback::<16>::new();
    let (mut companion, fc) = loopback.split();
    let mut params = Queue::<ParamRequest, 8>::new();
    let mut control = Queue::<Control, 4>::new(); // holds 3
    let (to_server, mut server) = params.split();
    let (to_commander, mut commander) = control.split();
    let mut router = UplinkRouter::new(fc, 16)
        .with_params(to_server)
        .with_control(to_commander);
    let controls = [
        Control::Heartbeat,
        Control::Arm(true),
        Control::Command(hover()),
        Control::Regime(lapwing::FlightRegime::Plane),
        Control::Arm(false),
    ];
    let mut msgs: Vec<_> = controls.iter().cloned().map(Uplink::Control).collect();
    msgs.insert(1, list());
    send_all(&mut companion, &msgs);

    // (frames read, dropped) per poll: the queue fills on the third control, a poll without a
    // drain reads nothing, and the one after the drain reads the rest.
    let first = router.poll().map(|stats| (stats.frames, stats.dropped));
    let undrained = router.poll().map(|stats| (stats.frames, stats.dropped));
    let mut routed: Vec<_> = core::iter::from_fn(|| commander.dequeue()).collect();
    let drained = router.poll().map(|stats| (stats.frames, stats.dropped));
    routed.extend(core::iter::from_fn(|| commander.dequeue()));

    check!(first == Ok((4, 0)));
    check!(undrained == Ok((0, 0)));
    check!(drained == Ok((2, 0)));
    check!(routed == controls);
    check!(server.dequeue() == Some(ParamRequest::List));
}

#[test]
fn transport_failure_is_returned() {
    let mut router = UplinkRouter::new(FailingLink, 4);
    assert!(router.poll() == Err(LinkDown));
}

#[test]
#[should_panic(expected = "max_frames_per_poll must be > 0")]
fn zero_frame_limit_is_rejected_at_construction() {
    UplinkRouter::new(FailingLink, 0);
}
