use std::cell::{Cell, RefCell};
use std::io;
use std::rc::Rc;
use std::time::Duration;

use assert2::{assert, check};
use lapwing_bridge::{BridgeConfig, Pump};
use lapwing_link::autotune::AutotuneRequest;
use lapwing_link::lapwing::{ControlMode, FlightModeReport, VehicleState};
use lapwing_link::loopback::{FailingLink, Loopback, LoopbackLink, LoopbackRx, LoopbackTx};
use lapwing_link::{Control, ParamRequest, ParamValue};
use lapwing_mavlink::DEFAULT_ORIGIN;
use lapwing_mavlink::mavlink::MavHeader;
use lapwing_mavlink::mavlink::common::{MavMessage, PARAM_REQUEST_LIST_DATA};
use lapwing_mavlink::testing::MockConnection;

use super::*;
use crate::events::MissionStatus;
use crate::service::{GCS, ServiceActivity};

const DEPTH: usize = 256;

type LoopbackHub<'a> = Hub<LoopbackRx<'a, DEPTH>, LoopbackTx<'a, DEPTH>>;

/// A hub on one end of `loopback`, with the flight controller's end returned for the test to
/// drive.
fn hub(loopback: &Loopback<DEPTH>) -> (LoopbackHub<'_>, LoopbackLink<'_, DEPTH>) {
    let (pilot_end, fc) = loopback.split();
    let (rx, tx) = pilot_end.into_halves();
    (Hub::new(rx, tx), fc)
}

fn send(fc: &mut LoopbackLink<'_, DEPTH>, msg: &Downlink) {
    fc.send_message(msg, &mut [0u8; MAX_FRAME_LEN])
        .expect("loopback has room");
}

fn uplinks(fc: &mut LoopbackLink<'_, DEPTH>) -> Vec<Uplink> {
    let mut buf = [0u8; MAX_FRAME_LEN];
    std::iter::from_fn(|| fc.recv_message::<Uplink>(&mut buf).expect("valid uplink")).collect()
}

/// The flight controller's heartbeat, in attitude mode.
fn heartbeat(armed: bool) -> Downlink {
    Downlink::Heartbeat {
        armed,
        mode: ControlMode::Attitude,
        flight_mode: FlightModeReport::default(),
        link_ok: true,
        landed: None,
        crashed: false,
        home: Default::default(),
    }
}

fn param() -> Downlink {
    Downlink::Param(ParamValue {
        name: "A".try_into().expect("short name"),
        value: 1.0,
        default: None,
        index: 0,
        count: 1,
    })
}

/// What a [`Probe`] saw, kept by the test.
#[derive(Debug, Default)]
struct Seen {
    downlinks: Vec<Downlink>,
    steps: usize,
    /// Times it stopped being the active source.
    lost: usize,
}

/// A service that records what it is handed and queues `sends` every pass.
struct Probe {
    name: &'static str,
    sends: Vec<Uplink>,
    seen: Rc<RefCell<Seen>>,
    /// Claims control while set.
    claim: Rc<Cell<bool>>,
    /// Clears this on each step: another service's claim, dropped as a ground station takes over.
    releases: Option<Rc<Cell<bool>>>,
}

impl Probe {
    fn boxed(name: &'static str, sends: Vec<Uplink>) -> (Box<dyn Service>, Rc<RefCell<Seen>>) {
        let seen = Rc::new(RefCell::new(Seen::default()));
        let probe = Self {
            name,
            sends,
            seen: Rc::clone(&seen),
            claim: Rc::default(),
            releases: None,
        };
        (Box::new(probe), seen)
    }

    /// A probe that claims control while `claim` is set, and clears `releases` on each step if
    /// given.
    fn claiming(
        name: &'static str,
        sends: Vec<Uplink>,
        claim: Rc<Cell<bool>>,
        releases: Option<Rc<Cell<bool>>>,
    ) -> Box<dyn Service> {
        Box::new(Self {
            name,
            sends,
            seen: Rc::default(),
            claim,
            releases,
        })
    }
}

impl Service for Probe {
    fn name(&self) -> &'static str {
        self.name
    }

    fn on_downlink(&mut self, msg: &Downlink, _now: Instant) {
        self.seen.borrow_mut().downlinks.push(msg.clone());
    }

    fn step(&mut self, _now: Instant, to_fc: &mut Vec<Uplink>) -> ServiceActivity {
        self.seen.borrow_mut().steps += 1;
        if let Some(released) = &self.releases {
            released.set(false);
        }
        to_fc.extend(self.sends.iter().cloned());
        ServiceActivity {
            received: 1,
            ..ServiceActivity::default()
        }
    }

    fn alive(&self, _now: Instant) -> bool {
        self.name == "a"
    }

    fn claims_control(&self) -> bool {
        self.claim.get()
    }

    fn control_lost(&mut self) {
        self.seen.borrow_mut().lost += 1;
    }
}

const HEARTBEAT: Uplink = Uplink::Control(Control::Heartbeat);
const LIST: Uplink = Uplink::Param(ParamRequest::List);

#[test]
fn hands_every_downlink_to_every_service_in_order() {
    let loopback = Loopback::new();
    let (mut hub, mut fc) = hub(&loopback);
    let (a, seen_a) = Probe::boxed("a", Vec::new());
    let (b, seen_b) = Probe::boxed("b", Vec::new());
    hub.add_service(a);
    hub.add_service(b);
    send(&mut fc, &heartbeat(false));
    send(&mut fc, &param());

    let activity = hub.step(Instant::now());

    check!(
        activity
            == Activity {
                downlinks: 2,
                received: 2,
                ..Activity::default()
            }
    );
    for seen in [seen_a, seen_b] {
        check!(seen.borrow().downlinks == [heartbeat(false), param()]);
        check!(seen.borrow().steps == 1);
    }
}

#[test]
fn only_the_active_source_sends_control() {
    // (uplink, from the active source, sent)
    let cases = [
        (HEARTBEAT, true, true),
        (HEARTBEAT, false, false),
        (Uplink::Control(Control::Arm(true)), false, false),
        (
            Uplink::Control(Control::Regime(Default::default())),
            false,
            false,
        ),
        (
            Uplink::Control(Control::Command(Default::default())),
            false,
            false,
        ),
        (LIST, false, true),
        (Uplink::Autotune(AutotuneRequest::Stop), false, true),
        (
            Uplink::Diagnostics(lapwing_link::diagnostics::DiagnosticsRequest::Health),
            false,
            true,
        ),
    ];
    for (uplink, from_active, sent) in cases {
        check!(
            may_send(&uplink, from_active) == sent,
            "{uplink:?} {from_active}"
        );
    }
}

#[test]
fn switching_the_active_source_switches_whose_control_goes_out() {
    let loopback = Loopback::new();
    let (mut hub, mut fc) = hub(&loopback);
    let (a, _) = Probe::boxed("a", vec![HEARTBEAT, LIST]);
    let (b, _) = Probe::boxed("b", vec![Uplink::Control(Control::Arm(true)), LIST]);
    hub.add_service(a);
    hub.add_service(b);

    hub.step(Instant::now());
    check!(
        uplinks(&mut fc) == [LIST, LIST],
        "no active source: no control"
    );

    hub.set_active("a").expect("a is hosted");
    hub.step(Instant::now());
    check!(uplinks(&mut fc) == [HEARTBEAT, LIST, LIST]);

    hub.set_active("b").expect("b is hosted");
    hub.step(Instant::now());
    check!(uplinks(&mut fc) == [LIST, Uplink::Control(Control::Arm(true)), LIST]);

    let events: Vec<_> = hub.take_events().collect();
    check!(
        events
            == [
                Event::Source {
                    from: None,
                    to: "a"
                },
                Event::Source {
                    from: Some("a"),
                    to: "b"
                },
            ]
    );
}

#[test]
fn a_service_claiming_control_takes_it_from_the_default_and_hands_it_back() {
    let loopback = Loopback::new();
    let (mut hub, mut fc) = hub(&loopback);
    let arm = Uplink::Control(Control::Arm(true));
    let (gcs, _) = Probe::boxed("gcs", vec![arm.clone()]);
    let claim = Rc::new(Cell::new(false));
    hub.add_service(gcs);
    hub.add_service(Probe::claiming(
        "mission",
        vec![HEARTBEAT],
        Rc::clone(&claim),
        None,
    ));
    hub.set_active("gcs").expect("gcs is hosted");

    hub.step(Instant::now());
    check!(
        uplinks(&mut fc) == std::slice::from_ref(&arm),
        "the default flies"
    );
    check!(hub.status(Instant::now()).active_source == Some("gcs"));

    claim.set(true);
    hub.step(Instant::now());
    check!(
        uplinks(&mut fc) == [HEARTBEAT],
        "the claim flies, the default's control dropped"
    );
    check!(hub.status(Instant::now()).active_source == Some("mission"));

    claim.set(false);
    hub.step(Instant::now());
    check!(uplinks(&mut fc) == [arm], "back to the default");

    let events: Vec<_> = hub.take_events().collect();
    check!(
        events
            == [
                Event::Source {
                    from: None,
                    to: "gcs"
                },
                Event::Source {
                    from: Some("gcs"),
                    to: "mission"
                },
                Event::Source {
                    from: Some("mission"),
                    to: "gcs"
                },
            ]
    );
}

#[test]
fn a_claim_dropped_by_an_earlier_service_hands_back_control_in_that_pass() {
    let loopback = Loopback::new();
    let (mut hub, mut fc) = hub(&loopback);
    let arm = Uplink::Control(Control::Arm(false));
    let claim = Rc::new(Cell::new(true));
    // The ground station steps first and, taking over, drops the mission's claim: its own
    // control goes out in that pass, the mission's doesn't.
    hub.add_service(Probe::claiming(
        "gcs",
        vec![arm.clone()],
        Rc::default(),
        Some(Rc::clone(&claim)),
    ));
    hub.add_service(Probe::claiming("mission", vec![HEARTBEAT], claim, None));
    hub.set_active("gcs").expect("gcs is hosted");
    check!(hub.status(Instant::now()).active_source == Some("mission"));

    hub.step(Instant::now());

    check!(uplinks(&mut fc) == [arm]);
    check!(hub.status(Instant::now()).active_source == Some("gcs"));
}

/// A claiming probe named `name` and what it saw.
fn watched(name: &'static str, claim: &Rc<Cell<bool>>) -> (Box<dyn Service>, Rc<RefCell<Seen>>) {
    let seen = Rc::new(RefCell::new(Seen::default()));
    let probe = Probe {
        name,
        sends: vec![HEARTBEAT],
        seen: Rc::clone(&seen),
        claim: Rc::clone(claim),
        releases: None,
    };
    (Box::new(probe), seen)
}

/// Each service that stops being the active source hears so once, whether another claimed
/// control or its own claim dropped; a pass that changes nothing tells no one.
#[test]
fn the_service_that_loses_control_is_told() {
    let loopback = Loopback::new();
    let (mut hub, _fc) = hub(&loopback);
    let (gcs_claim, mission_claim, arm_claim) = (Rc::default(), Rc::default(), Rc::default());
    let (gcs, gcs_seen) = watched("gcs", &gcs_claim);
    let (mission, mission_seen) = watched("mission", &mission_claim);
    let (arm, arm_seen) = watched("arm", &arm_claim);
    hub.add_service(gcs);
    hub.add_service(mission);
    hub.add_service(arm);
    hub.set_active("gcs").expect("gcs is hosted");
    let now = Instant::now();
    hub.step(now);

    // (claims set before the pass (mission, arm), active after it, times lost (gcs, mission, arm))
    let passes = [
        ((false, false), "gcs", (0, 0, 0)),
        ((false, true), "arm", (1, 0, 0)),
        ((false, true), "arm", (1, 0, 0)),
        ((true, true), "mission", (1, 0, 1)),
        ((false, true), "arm", (1, 1, 1)),
        ((false, false), "gcs", (1, 1, 2)),
    ];
    for (pass, ((mission, arm), active, lost)) in passes.into_iter().enumerate() {
        mission_claim.set(mission);
        arm_claim.set(arm);
        hub.step(now);
        check!(hub.status(now).active_source == Some(active), "pass {pass}");
        let seen = (
            gcs_seen.borrow().lost,
            mission_seen.borrow().lost,
            arm_seen.borrow().lost,
        );
        check!(seen == lost, "pass {pass}");
    }
}

#[test]
fn set_active_refuses_an_unknown_service_and_ignores_no_change() {
    let loopback = Loopback::new();
    let (mut hub, _fc) = hub(&loopback);
    let (a, _) = Probe::boxed("a", Vec::new());
    hub.add_service(a);

    check!(hub.set_active("z") == Err(UnknownService("z".into())));
    check!(hub.status(Instant::now()).active_source.is_none());
    hub.set_active("a").expect("a is hosted");
    hub.set_active("a").expect("a is hosted");
    check!(hub.take_events().count() == 1, "one switch, not two");
}

#[test]
fn keeps_the_hosts_events_among_its_own() {
    let loopback = Loopback::new();
    let (mut hub, _fc) = hub(&loopback);
    let (a, _) = Probe::boxed("a", Vec::new());
    hub.add_service(a);
    hub.set_active("a").expect("a is hosted");
    let mission = MissionStatus {
        item: 1,
        total: 3,
        state: "active",
    };
    hub.record(Event::Mission { mission });
    let events: Vec<_> = hub.take_events().collect();
    check!(
        events
            == [
                Event::Source {
                    from: None,
                    to: "a"
                },
                Event::Mission { mission }
            ]
    );
}

#[test]
fn reports_the_flight_controller_and_services() {
    let loopback = Loopback::new();
    let (mut hub, mut fc) = hub(&loopback);
    let (a, _) = Probe::boxed("a", Vec::new());
    let (b, _) = Probe::boxed("b", Vec::new());
    hub.add_service(a);
    hub.add_service(b);
    hub.set_active("a").expect("a is hosted");
    hub.take_events().for_each(drop);
    let t0 = Instant::now();

    send(&mut fc, &heartbeat(true));
    hub.step(t0);

    let status = hub.status(t0);
    check!(status.fc.map(|fc| fc.armed) == Some(true));
    check!(status.active_source == Some("a"));
    check!(
        status.services
            == [
                ServiceStatus {
                    name: "a",
                    alive: true
                },
                ServiceStatus {
                    name: "b",
                    alive: false
                },
            ]
    );
    let events: Vec<_> = hub.take_events().collect();
    assert!(let [Event::Connected { fc }] = events.as_slice());
    check!(fc.armed);

    hub.step(t0 + DEFAULT_FC_TIMEOUT + Duration::from_millis(1));
    check!(hub.status(t0).fc.is_none());
    check!(hub.take_events().collect::<Vec<_>>() == [Event::Lost]);
}

fn state(position_m: [f32; 3]) -> Downlink {
    Downlink::State(VehicleState {
        position_m: Vec3::from(position_m),
        ..VehicleState::default()
    })
}

#[test]
fn reports_the_position_while_the_flight_controller_is_on_the_link() {
    let earth = FlatEarth::new(DEFAULT_ORIGIN).expect("valid origin");
    let loopback = Loopback::new();
    let (hub, mut fc) = hub(&loopback);
    let mut hub = hub.with_earth(earth);
    let t0 = Instant::now();

    send(&mut fc, &state([10.0, -20.0, 5.0]));
    hub.step(t0);
    check!(hub.status(t0).position.is_none(), "no heartbeat yet");

    send(&mut fc, &heartbeat(true));
    hub.step(t0);
    let position = hub.status(t0).position.expect("a position");
    check!((position.north_m, position.east_m, position.up_m) == (10.0, -20.0, 5.0));
    let (latitude_deg, longitude_deg, altitude_m) = earth.project([10.0, -20.0, 5.0]);
    check!(position.latitude_deg == Some(latitude_deg));
    check!(position.longitude_deg == Some(longitude_deg));
    check!(position.altitude_m == Some(altitude_m));
    check!(
        latitude_deg > DEFAULT_ORIGIN.latitude_deg,
        "north of the origin"
    );
    check!(
        longitude_deg < DEFAULT_ORIGIN.longitude_deg,
        "west of the origin"
    );

    send(&mut fc, &state([f32::NAN, 0.0, 0.0]));
    hub.step(t0);
    check!(hub.status(t0).position.is_none(), "no position: NaN");

    send(&mut fc, &state([1.0, 2.0, 3.0]));
    hub.step(t0);
    check!(hub.status(t0).position.is_some());
    hub.step(t0 + DEFAULT_FC_TIMEOUT + Duration::from_millis(1));
    check!(
        hub.status(t0).position.is_none(),
        "the flight controller gone"
    );
}

#[test]
fn reports_the_attitude_while_the_flight_controller_is_on_the_link() {
    use lapwing_link::lapwing::nalgebra::UnitQuaternion;
    let loopback = Loopback::new();
    let (mut hub, mut fc) = hub(&loopback);
    let t0 = Instant::now();
    let tilted = |roll_rad: f32| {
        Downlink::State(VehicleState {
            attitude: UnitQuaternion::from_euler_angles(roll_rad, 0.0, 0.0),
            ..VehicleState::default()
        })
    };

    send(&mut fc, &tilted(0.5));
    hub.step(t0);
    check!(hub.status(t0).attitude.is_none(), "no heartbeat yet");

    send(&mut fc, &heartbeat(true));
    hub.step(t0);
    let attitude = hub.status(t0).attitude.expect("an attitude");
    check!((attitude.roll_deg - 0.5f32.to_degrees()).abs() < 1e-3);

    hub.step(t0 + DEFAULT_FC_TIMEOUT + Duration::from_millis(1));
    check!(
        hub.status(t0).attitude.is_none(),
        "the flight controller gone"
    );
}

#[test]
fn reports_only_the_local_position_without_an_origin() {
    let loopback = Loopback::new();
    let (mut hub, mut fc) = hub(&loopback);
    let t0 = Instant::now();
    send(&mut fc, &heartbeat(false));
    send(&mut fc, &state([1.0, 2.0, 3.0]));
    hub.step(t0);
    let position = hub.status(t0).position.expect("a position");
    check!((position.north_m, position.east_m, position.up_m) == (1.0, 2.0, 3.0));
    check!(position.latitude_deg.is_none());
    check!(position.longitude_deg.is_none());
    check!(position.altitude_m.is_none());
}

#[test]
fn skips_a_frame_that_does_not_decode() {
    let loopback = Loopback::new();
    let (mut hub, mut fc) = hub(&loopback);
    fc.send(&[1, 2, 3, 0]).expect("loopback has room");
    send(&mut fc, &heartbeat(false));

    check!(
        hub.step(Instant::now())
            == Activity {
                downlinks: 1,
                dropped: 1,
                ..Activity::default()
            }
    );
}

#[test]
fn a_failed_link_still_steps_the_services() {
    let mut hub = Hub::new(FailingLink, FailingLink);
    let (a, seen) = Probe::boxed("a", vec![LIST]);
    hub.add_service(a);

    let activity = hub.step(Instant::now());

    // The receive fails, the service still runs, and sending its uplink fails.
    check!(
        activity
            == Activity {
                received: 1,
                failures: 2,
                ..Activity::default()
            }
    );
    check!(seen.borrow().steps == 1);
}

/// A service that only reports `did` every pass.
struct Reporter(ServiceActivity);

impl Service for Reporter {
    fn name(&self) -> &'static str {
        "reporter"
    }

    fn on_downlink(&mut self, _msg: &Downlink, _now: Instant) {}

    fn step(&mut self, _now: Instant, _to_fc: &mut Vec<Uplink>) -> ServiceActivity {
        self.0
    }

    fn alive(&self, _now: Instant) -> bool {
        true
    }
}

/// A pass's activity sums the services', and a service's peer alone counts as received: it
/// is what keeps the loop from backing off while only the ground station talks.
#[test]
fn sums_what_the_services_did() {
    let loopback = Loopback::new();
    let (mut hub, _fc) = hub(&loopback);
    check!(!hub.step(Instant::now()).received(), "nothing arrived");

    for (received, dropped, failures) in [(2, 1, 4), (3, 2, 1)] {
        hub.add_service(Box::new(Reporter(ServiceActivity {
            received,
            dropped,
            failures,
        })));
    }

    let activity = hub.step(Instant::now());
    check!(
        activity
            == Activity {
                downlinks: 0,
                received: 5,
                dropped: 3,
                failures: 5,
            }
    );
    check!(activity.received());
}

/// The link and a service's peer together count as received, whatever their counts.
#[test]
fn counts_the_link_and_a_service_together_as_received() {
    let loopback = Loopback::new();
    let (mut hub, mut fc) = hub(&loopback);
    hub.add_service(Box::new(Reporter(ServiceActivity {
        received: 1,
        ..ServiceActivity::default()
    })));
    send(&mut fc, &heartbeat(false));

    let activity = hub.step(Instant::now());
    check!((activity.downlinks, activity.received) == (1, 1));
    check!(activity.received());
}

#[test]
fn reads_at_most_a_bounded_batch_per_pass() {
    let loopback = Loopback::new();
    let (mut hub, mut fc) = hub(&loopback);
    for _ in 0..MAX_READS_PER_PASS + 6 {
        send(&mut fc, &heartbeat(false));
    }

    check!(hub.step(Instant::now()).downlinks == MAX_READS_PER_PASS);
    check!(hub.step(Instant::now()).downlinks == 6);
}

/// A buffered file the test keeps a handle to: writes wait in `pending` until a flush moves
/// them to `flushed`, what a stopped pilot leaves on disk.
#[derive(Clone, Default)]
struct SharedBuf(Rc<RefCell<Buffered>>);

#[derive(Default)]
struct Buffered {
    pending: Vec<u8>,
    flushed: Vec<u8>,
    flushes: usize,
}

impl io::Write for SharedBuf {
    fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
        self.0.borrow_mut().pending.extend_from_slice(bytes);
        Ok(bytes.len())
    }

    fn flush(&mut self) -> io::Result<()> {
        let mut file = self.0.borrow_mut();
        let pending = core::mem::take(&mut file.pending);
        file.flushed.extend_from_slice(&pending);
        file.flushes += 1;
        Ok(())
    }
}

/// With a flight log, each link message is appended in order after the header and flushed by
/// the end of the pass; a pass that receives nothing doesn't flush, and closing does.
#[test]
fn logs_every_link_message_it_receives() {
    use lapwing_link::flight_log::{self, LogEntry, LogHeader};

    let loopback = Loopback::new();
    let (hub, mut fc) = hub(&loopback);
    let buf = SharedBuf::default();
    let header = LogHeader::new("test", 0);
    let out: Box<dyn io::Write> = Box::new(buf.clone());
    let mut hub = hub.with_log(LogWriter::new(out, &header).expect("header written"));

    let messages = [heartbeat(false), param()];
    for message in &messages {
        send(&mut fc, message);
    }
    hub.step(Instant::now());

    let mut bytes = buf.0.borrow().flushed.clone();
    let entries: Vec<_> = flight_log::frames(&mut bytes).collect();
    let mut expected = vec![Ok(LogEntry::Header(header))];
    expected.extend(messages.into_iter().map(|m| Ok(LogEntry::Downlink(m))));
    check!(entries == expected);
    check!(buf.0.borrow().pending.is_empty());

    hub.step(Instant::now());
    check!(buf.0.borrow().flushes == 1, "an idle pass flushes nothing");
    hub.close().expect("flushes");
    check!(buf.0.borrow().flushes == 2);
}

/// A file that takes the header, then fails every write and flush once `broken` is set.
struct BreakingFile(Rc<std::cell::Cell<bool>>);

impl io::Write for BreakingFile {
    fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
        if self.0.get() {
            return Err(io::Error::other("disk full"));
        }
        Ok(bytes.len())
    }

    fn flush(&mut self) -> io::Result<()> {
        if self.0.get() {
            return Err(io::Error::other("disk full"));
        }
        Ok(())
    }
}

/// A flight log that fails counts each failed write and flush, and the link's messages still
/// reach the services.
#[test]
fn a_failing_flight_log_counts_failures_and_still_delivers() {
    let loopback = Loopback::new();
    let (hub, mut fc) = hub(&loopback);
    let broken = Rc::new(std::cell::Cell::new(false));
    let out: Box<dyn io::Write> = Box::new(BreakingFile(Rc::clone(&broken)));
    let header = lapwing_link::flight_log::LogHeader::new("test", 0);
    let mut hub = hub.with_log(LogWriter::new(out, &header).expect("header written"));
    let (probe, seen) = Probe::boxed("a", vec![]);
    hub.add_service(probe);
    broken.set(true);

    send(&mut fc, &heartbeat(false));
    send(&mut fc, &param());
    let activity = hub.step(Instant::now());

    check!(activity.downlinks == 2);
    check!(activity.failures == 3, "two writes and the pass's flush");
    check!(seen.borrow().downlinks == [heartbeat(false), param()]);
    check!(hub.close().is_err());
}

const GROUND_STATION: MavHeader = MavHeader {
    system_id: 255,
    component_id: 190,
    sequence: 0,
};

fn request_list() -> MavMessage {
    MavMessage::PARAM_REQUEST_LIST(PARAM_REQUEST_LIST_DATA {
        target_system: 1,
        target_component: 1,
    })
}

/// The ground-station bridge as a hosted service: the flight controller's messages reach the
/// ground station as MAVLink, the ground station's requests reach the flight controller, and
/// the bridge's link heartbeat goes out only while it is the active source.
#[test]
fn hosts_the_ground_station_bridge() {
    let loopback = Loopback::new();
    let (mut hub, mut fc) = hub(&loopback);
    let gcs = MockConnection::default();
    hub.add_service(Box::new(Pump::new(
        Box::new(gcs.clone()),
        BridgeConfig::default(),
    )));
    hub.set_active(GCS).expect("gcs is hosted");

    send(&mut fc, &heartbeat(false));
    hub.step(Instant::now());
    let names: Vec<_> = gcs
        .sent()
        .into_iter()
        .map(|(_, msg)| lapwing_mavlink::mavlink::Message::message_name(&msg))
        .collect();
    check!(names.contains(&"HEARTBEAT"));
    check!(
        uplinks(&mut fc) == [LIST],
        "the bridge lists params on appearing"
    );

    gcs.push_received(GROUND_STATION, request_list());
    let activity = hub.step(Instant::now());
    check!(activity.received == 1);
    check!(uplinks(&mut fc) == [LIST, HEARTBEAT]);
    check!(
        hub.status(Instant::now()).services
            == [ServiceStatus {
                name: GCS,
                alive: true
            }]
    );

    // A second, active source takes the control; the bridge's heartbeat stops reaching the
    // flight controller, its param requests don't.
    let (a, _) = Probe::boxed("a", Vec::new());
    hub.add_service(a);
    hub.set_active("a").expect("a is hosted");
    gcs.push_received(GROUND_STATION, request_list());
    hub.step(Instant::now() + Duration::from_millis(500));
    check!(uplinks(&mut fc) == [LIST]);
}
