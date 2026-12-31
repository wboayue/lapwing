use std::time::Duration;

use assert2::{assert, check};
use lapwing_bridge::MissionState;
use lapwing_link::lapwing::{
    ControlInput, ControlMode, FlightModeReport, FlightRegime, Vec2, VehicleState,
};
use lapwing_mavlink::DEFAULT_ORIGIN;
use lapwing_mavlink::mission::{Altitude, AltitudeFrame, GlobalPoint};

use super::*;

const SETTINGS: Settings = Settings {
    cruise_speed_mps: 5.0,
    return_altitude_m: 15.0,
};

fn earth() -> FlatEarth {
    FlatEarth::new(DEFAULT_ORIGIN).expect("valid origin")
}

/// A service and its plan, placed around the default origin.
fn mission() -> (MissionService, MissionPlan) {
    MissionService::new(Some(earth()), SETTINGS)
}

fn heartbeat(armed: bool, home: Home) -> Downlink {
    Downlink::Heartbeat {
        armed,
        mode: ControlMode::Waypoint,
        flight_mode: FlightModeReport::default(),
        link_ok: true,
        landed: None,
        crashed: false,
        home,
    }
}

fn home_at_origin() -> Home {
    Home {
        position_m: Some(Vec2::zeros()),
        altitude_m: Some(0.0),
    }
}

fn state(position_m: [f32; 3]) -> Downlink {
    Downlink::State(VehicleState {
        position_m: Vec3::from(position_m),
        ..VehicleState::default()
    })
}

fn takeoff(up_m: f32) -> MissionItem {
    MissionItem::Takeoff {
        at: None,
        altitude: Altitude {
            up_m,
            frame: AltitudeFrame::AboveHome,
        },
        heading_deg: None,
    }
}

/// `service` hearing an armed vehicle at the origin, on the ground, home there.
fn armed_on_the_ground(service: &mut MissionService, now: Instant) {
    service.on_downlink(&heartbeat(true, home_at_origin()), now);
    service.on_downlink(&state([0.0; 3]), now);
}

/// What a start needs, one thing changed per case.
struct StartCase {
    earth: bool,
    home: Option<Home>,
    position: Option<[f32; 3]>,
    items: Vec<MissionItem>,
    first: u16,
    answer: Result<(), MissionRefused>,
}

impl Default for StartCase {
    fn default() -> Self {
        Self {
            earth: true,
            home: Some(home_at_origin()),
            position: Some([0.0; 3]),
            items: vec![takeoff(10.0)],
            first: 0,
            answer: Ok(()),
        }
    }
}

#[test]
fn starts_only_a_plan_it_can_place() {
    let now = Instant::now();
    let refusal = |why: &str| Err(MissionRefused::Plan(why.into()));
    let cases = [
        StartCase::default(),
        StartCase {
            earth: false,
            answer: refusal("no origin (--no-origin)"),
            ..StartCase::default()
        },
        StartCase {
            home: Some(Home::default()),
            answer: refusal("no home yet"),
            ..StartCase::default()
        },
        StartCase {
            home: None,
            position: None,
            answer: refusal("no home yet"),
            ..StartCase::default()
        },
        StartCase {
            position: Some([f32::NAN, 0.0, 0.0]),
            answer: refusal("no position"),
            ..StartCase::default()
        },
        StartCase {
            items: Vec::new(),
            answer: refusal("no plan"),
            ..StartCase::default()
        },
        StartCase {
            first: 1,
            answer: refusal("start past the plan's end"),
            ..StartCase::default()
        },
        StartCase {
            items: vec![takeoff(0.0)],
            answer: refusal("item 0: takeoff at or below home"),
            ..StartCase::default()
        },
    ];
    for case in cases {
        let (mut service, mut plan) = MissionService::new(case.earth.then(earth), SETTINGS);
        if let Some(home) = case.home {
            service.on_downlink(&heartbeat(true, home), now);
        }
        if let Some(position) = case.position {
            service.on_downlink(&state(position), now);
        }
        plan.replace(case.items).expect("not flying");
        check!(plan.start(case.first) == case.answer, "{:?}", case.answer);
        check!(plan.progress().is_some() == case.answer.is_ok());
    }
}

#[test]
fn keeps_the_plan_until_a_mission_flies_it() {
    let now = Instant::now();
    let (mut service, mut plan) = mission();
    armed_on_the_ground(&mut service, now);
    plan.replace(vec![takeoff(10.0)]).expect("not flying");
    check!(plan.items() == [takeoff(10.0)]);

    plan.start(0).expect("placeable");
    check!(plan.replace(Vec::new()) == Err(MissionBusy), "flying");
    check!(plan.items() == [takeoff(10.0)]);

    check!(plan.take_over(), "flying");
    check!(plan.progress().map(|p| p.state) == Some(MissionState::Stopped));
    plan.replace(vec![MissionItem::ReturnToLaunch])
        .expect("stopped");
    check!(plan.progress().is_none(), "a new plan, no mission yet");
}

#[test]
fn pauses_only_a_mission_flying() {
    let now = Instant::now();
    let (mut service, mut plan) = mission();
    check!(
        plan.pause(true) == Err(MissionRefused::NotFlying),
        "none started"
    );
    check!(plan.pause(false) == Err(MissionRefused::NotFlying));
    check!(!plan.take_over(), "none started");

    armed_on_the_ground(&mut service, now);
    plan.replace(vec![takeoff(10.0)]).expect("not flying");
    plan.start(0).expect("placeable");
    check!(plan.pause(true) == Ok(()));
    check!(plan.progress().map(|p| p.state) == Some(MissionState::Paused));
    check!(plan.pause(false) == Ok(()));
    check!(plan.take_over(), "flying");
    check!(
        plan.pause(false) == Err(MissionRefused::NotFlying),
        "taken over"
    );
    check!(!plan.take_over(), "stopped already");
}

/// The control uplinks in `to_fc`.
fn controls(to_fc: &[Uplink]) -> Vec<Control> {
    to_fc
        .iter()
        .map(|uplink| match uplink {
            Uplink::Control(control) => control.clone(),
            other => panic!("not control: {other:?}"),
        })
        .collect()
}

#[test]
fn flies_the_mission_at_ten_hertz_while_it_claims_control() {
    let t0 = Instant::now();
    let ms = Duration::from_millis;
    let (mut service, mut plan) = mission();
    check!(service.name() == "mission");
    let mut to_fc = Vec::new();
    service.step(t0, &mut to_fc);
    check!(to_fc.is_empty(), "nothing heard, nothing flown");
    armed_on_the_ground(&mut service, t0);
    plan.replace(vec![takeoff(10.0)]).expect("not flying");
    service.step(t0, &mut to_fc);
    check!(to_fc.is_empty(), "no mission started");
    check!(!service.claims_control());
    check!(!service.alive(t0));

    plan.start(0).expect("placeable");
    check!(service.claims_control());
    check!(service.alive(t0));
    service.step(t0, &mut to_fc);
    assert!(let [Control::Heartbeat, Control::Command(command)] = &controls(&to_fc)[..]);
    check!(command.arm, "the flight controller ignores a command's arm");
    assert!(let ControlInput::Waypoint(climb) = command.input);
    check!(climb.altitude_m == 10.0);

    to_fc.clear();
    service.step(t0 + ms(50), &mut to_fc);
    check!(to_fc.is_empty(), "not due");
    service.step(t0 + ms(100), &mut to_fc);
    check!(controls(&to_fc).len() == 2, "every 100 ms");

    service.on_downlink(&heartbeat(false, home_at_origin()), t0 + ms(150));
    check!(!service.claims_control(), "disarmed: control goes back");
    to_fc.clear();
    service.step(t0 + ms(300), &mut to_fc);
    check!(to_fc.is_empty());
    check!(plan.progress().map(|p| p.state) == Some(MissionState::Stopped));
}

#[test]
fn a_paused_mission_still_claims_control_and_a_stopped_one_does_not() {
    let now = Instant::now();
    let (mut service, mut plan) = mission();
    armed_on_the_ground(&mut service, now);
    plan.replace(vec![takeoff(10.0)]).expect("not flying");
    plan.start(0).expect("placeable");
    plan.pause(true).expect("flying");
    check!(service.claims_control());
    check!(plan.take_over(), "paused commands the vehicle");
    check!(!service.claims_control());
    check!(!service.alive(now));
}

#[test]
fn asks_for_the_regime_an_item_needs() {
    let now = Instant::now();
    let (mut service, mut plan) = mission();
    armed_on_the_ground(&mut service, now);
    plan.replace(vec![MissionItem::Transition(FlightRegime::Plane)])
        .expect("not flying");
    plan.start(0).expect("placeable");
    let mut to_fc = Vec::new();
    service.step(now, &mut to_fc);
    assert!(
        let [
            Control::Heartbeat,
            Control::Regime(FlightRegime::Plane),
            Control::Command(_)
        ] = &controls(&to_fc)[..]
    );
}

#[test]
fn ignores_state_before_the_first_heartbeat() {
    let now = Instant::now();
    let (mut service, mut plan) = mission();
    service.on_downlink(&state([1.0, 2.0, 3.0]), now);
    plan.replace(vec![takeoff(10.0)]).expect("not flying");
    check!(plan.start(0) == Err(MissionRefused::Plan("no home yet".into())));
    service.on_downlink(&heartbeat(true, home_at_origin()), now);
    check!(
        plan.start(0) == Err(MissionRefused::Plan("no position".into())),
        "the state before it was dropped"
    );
}

#[test]
fn holds_at_the_end_of_a_plan_without_a_land_until_taken_over() {
    let now = Instant::now();
    let (mut service, mut plan) = mission();
    armed_on_the_ground(&mut service, now);
    plan.replace(vec![takeoff(10.0)]).expect("not flying");
    plan.start(0).expect("placeable");
    service.on_downlink(&state([0.0, 0.0, 10.0]), now);
    let mut to_fc = Vec::new();
    service.step(now, &mut to_fc);
    check!(plan.progress().map(|p| p.state) == Some(MissionState::Complete));
    check!(controls(&to_fc).len() == 2, "holding");
    check!(service.claims_control(), "the hold keeps control");
    check!(service.alive(now));
    check!(plan.replace(Vec::new()) == Err(MissionBusy), "holding");

    check!(plan.take_over(), "the hold commands the vehicle");
    check!(!service.claims_control());
    to_fc.clear();
    service.step(now + Duration::from_secs(1), &mut to_fc);
    check!(to_fc.is_empty());
    plan.replace(Vec::new()).expect("taken over");
}

#[test]
fn stops_when_the_flight_controller_goes_quiet_until_a_new_start() {
    let t0 = Instant::now();
    let (mut service, mut plan) = mission();
    armed_on_the_ground(&mut service, t0);
    plan.replace(vec![takeoff(10.0)]).expect("not flying");
    plan.start(0).expect("placeable");
    let mut to_fc = Vec::new();
    service.step(t0 + Duration::from_millis(2900), &mut to_fc);
    check!(!to_fc.is_empty(), "heard within the timeout");
    to_fc.clear();
    service.step(t0 + DEFAULT_FC_TIMEOUT, &mut to_fc);
    check!(!to_fc.is_empty(), "quiet only past the timeout");

    to_fc.clear();
    service.step(t0 + Duration::from_millis(3100), &mut to_fc);
    check!(to_fc.is_empty());
    check!(plan.progress().map(|p| p.state) == Some(MissionState::Stopped));
    check!(!service.claims_control());

    let back = t0 + Duration::from_secs(4);
    service.on_downlink(&heartbeat(true, home_at_origin()), back);
    service.step(back, &mut to_fc);
    check!(to_fc.is_empty(), "back: no resume without a start");
    plan.start(0).expect("placeable");
    service.step(back, &mut to_fc);
    check!(!to_fc.is_empty(), "a new start flies");
}

/// `service` hearing a disarmed vehicle at `position_m`, home at the origin.
fn disarmed_at(service: &mut MissionService, position_m: [f32; 3], now: Instant) {
    service.on_downlink(&heartbeat(false, home_at_origin()), now);
    service.on_downlink(&state(position_m), now);
}

#[test]
fn a_start_that_arms_stays_put_until_armed_then_flies() {
    let t0 = Instant::now();
    let ms = Duration::from_millis;
    let (mut service, mut plan) = mission();
    disarmed_at(&mut service, [3.0, 4.0, 0.0], t0);
    plan.replace(vec![takeoff(10.0)]).expect("not flying");
    plan.start_arming(0, t0).expect("placeable");
    check!(service.claims_control(), "arming takes control");
    check!(service.alive(t0));
    check!(plan.replace(Vec::new()) == Err(MissionBusy), "arming");

    let mut to_fc = Vec::new();
    service.step(t0, &mut to_fc);
    assert!(
        let [Control::Heartbeat, Control::Arm(true), Control::Command(command)] =
            &controls(&to_fc)[..]
    );
    assert!(let ControlInput::Waypoint(stay) = command.input);
    check!(stay.position_m == Vec2::new(3.0, 4.0), "where it sits");
    check!(stay.altitude_m == 0.0);

    to_fc.clear();
    service.step(t0 + ms(50), &mut to_fc);
    check!(to_fc.is_empty(), "every 100 ms");
    service.on_downlink(&heartbeat(false, home_at_origin()), t0 + ms(90));
    service.step(t0 + ms(100), &mut to_fc);
    assert!(let [Control::Heartbeat, Control::Arm(true), Control::Command(_)] = &controls(&to_fc)[..]);

    service.on_downlink(&heartbeat(true, home_at_origin()), t0 + ms(150));
    to_fc.clear();
    service.step(t0 + ms(200), &mut to_fc);
    assert!(
        let [Control::Heartbeat, Control::Command(command)] = &controls(&to_fc)[..],
        "armed: flies the plan, no more arms"
    );
    assert!(let ControlInput::Waypoint(climb) = command.input);
    check!(climb.altitude_m == 10.0);
    check!(service.claims_control());

    service.on_downlink(&heartbeat(false, home_at_origin()), t0 + ms(250));
    to_fc.clear();
    service.step(t0 + ms(300), &mut to_fc);
    check!(
        to_fc.is_empty(),
        "a disarm in flight stops it: it arms only at its start"
    );
    check!(plan.progress().map(|p| p.state) == Some(MissionState::Stopped));
}

#[test]
fn a_start_that_arms_disarms_and_stops_unarmed_past_five_seconds() {
    let t0 = Instant::now();
    let ms = Duration::from_millis;
    let (mut service, mut plan) = mission();
    disarmed_at(&mut service, [0.0; 3], t0);
    plan.replace(vec![takeoff(10.0)]).expect("not flying");
    plan.start_arming(0, t0).expect("placeable");
    let mut to_fc = Vec::new();
    for s in 1..=4 {
        service.on_downlink(
            &heartbeat(false, home_at_origin()),
            t0 + Duration::from_secs(s),
        );
    }
    service.step(t0 + ARM_TIMEOUT, &mut to_fc);
    check!(
        controls(&to_fc).contains(&Control::Arm(true)),
        "still arming at the timeout"
    );

    // Past it, 50 ms after the last order: the disarm goes out at once, while still in control,
    // so an arm the flight controller acts on late can't leave the vehicle armed.
    to_fc.clear();
    service.step(t0 + ARM_TIMEOUT + ms(50), &mut to_fc);
    assert!(
        let [Control::Heartbeat, Control::Arm(false), Control::Command(_)] = &controls(&to_fc)[..]
    );
    check!(service.claims_control(), "in control for the disarm's pass");

    to_fc.clear();
    service.step(t0 + ARM_TIMEOUT + ms(200), &mut to_fc);
    check!(to_fc.is_empty());
    check!(plan.progress().map(|p| p.state) == Some(MissionState::Stopped));
    check!(!service.claims_control());
    plan.replace(Vec::new()).expect("stopped");
}

#[test]
fn a_late_arm_after_giving_up_flies_nothing() {
    let t0 = Instant::now();
    let ms = Duration::from_millis;
    let (mut service, mut plan) = mission();
    disarmed_at(&mut service, [0.0; 3], t0);
    plan.replace(vec![takeoff(10.0)]).expect("not flying");
    plan.start_arming(0, t0).expect("placeable");
    for s in 1..=5 {
        service.on_downlink(
            &heartbeat(false, home_at_origin()),
            t0 + Duration::from_secs(s),
        );
    }
    let mut to_fc = Vec::new();
    service.step(t0 + ARM_TIMEOUT + ms(50), &mut to_fc);
    check!(controls(&to_fc).contains(&Control::Arm(false)), "gave up");

    // An arm the flight controller acted on before the disarm reached it.
    service.on_downlink(
        &heartbeat(true, home_at_origin()),
        t0 + ARM_TIMEOUT + ms(100),
    );
    to_fc.clear();
    service.step(t0 + ARM_TIMEOUT + ms(200), &mut to_fc);
    check!(to_fc.is_empty(), "no takeoff: the mission gave up");
    check!(plan.progress().map(|p| p.state) == Some(MissionState::Stopped));
    check!(!service.claims_control());
}

#[test]
fn a_takeover_while_arming_stops_the_arming() {
    let t0 = Instant::now();
    let (mut service, mut plan) = mission();
    disarmed_at(&mut service, [0.0; 3], t0);
    plan.replace(vec![takeoff(10.0)]).expect("not flying");
    plan.start_arming(0, t0).expect("placeable");
    check!(plan.take_over(), "arming commands the vehicle");
    check!(!service.claims_control());
    let mut to_fc = Vec::new();
    service.step(t0, &mut to_fc);
    check!(to_fc.is_empty(), "no arm after a takeover");

    service.on_downlink(&heartbeat(true, home_at_origin()), t0);
    service.step(t0 + Duration::from_secs(1), &mut to_fc);
    check!(
        to_fc.is_empty(),
        "armed by the ground station: the mission stays stopped"
    );
}

#[test]
fn only_a_start_that_arms_arms() {
    let t0 = Instant::now();
    // (case, armed, arming start, expected controls of the first pass)
    let cases = [
        ("a start on a disarmed vehicle", false, false, 0),
        ("a start that arms on an armed vehicle", true, true, 2),
        ("a start that arms on a disarmed vehicle", false, true, 3),
    ];
    for (case, armed, arming, sent) in cases {
        let (mut service, mut plan) = mission();
        service.on_downlink(&heartbeat(armed, home_at_origin()), t0);
        service.on_downlink(&state([0.0; 3]), t0);
        plan.replace(vec![takeoff(10.0)]).expect("not flying");
        if arming {
            plan.start_arming(0, t0).expect("placeable");
        } else {
            plan.start(0).expect("placeable");
        }
        check!(service.claims_control() == (armed || arming), "{case}");
        let mut to_fc = Vec::new();
        service.step(t0, &mut to_fc);
        let controls = controls(&to_fc);
        check!(controls.len() == sent, "{case}: {controls:?}");
        check!(
            controls.contains(&Control::Arm(true)) == (sent == 3),
            "{case}"
        );
    }
}

#[test]
fn a_refused_start_that_arms_does_not_arm() {
    let t0 = Instant::now();
    let (mut service, mut plan) = mission();
    disarmed_at(&mut service, [0.0; 3], t0);
    check!(plan.start_arming(0, t0) == Err(MissionRefused::Plan("no plan".into())));
    check!(!service.claims_control());
    let mut to_fc = Vec::new();
    service.step(t0, &mut to_fc);
    check!(to_fc.is_empty());
}

#[test]
fn a_new_plan_or_start_ends_the_arming() {
    let t0 = Instant::now();
    let (mut service, mut plan) = mission();
    disarmed_at(&mut service, [0.0; 3], t0);
    plan.replace(vec![takeoff(10.0)]).expect("not flying");
    plan.start_arming(0, t0).expect("placeable");
    plan.start(0).expect("a plain start restarts it");
    check!(!service.claims_control(), "disarmed, not arming");
    let mut to_fc = Vec::new();
    service.step(t0, &mut to_fc);
    check!(to_fc.is_empty());
}

/// A vehicle that hovers too high over a low waypoint is told of once, with the item and how far
/// over it, for the `reached_high` event; without a mission there's nothing to tell (#1104).
#[test]
fn tells_once_of_a_waypoint_reached_from_too_high() {
    let t0 = Instant::now();
    let (mut service, mut plan) = mission();
    check!(plan.take_reached_high() == None);
    armed_on_the_ground(&mut service, t0);
    service.on_downlink(&state([0.0, 0.0, 2.0]), t0);
    let waypoint = MissionItem::Waypoint {
        at: GlobalPoint {
            latitude_deg: DEFAULT_ORIGIN.latitude_deg,
            longitude_deg: DEFAULT_ORIGIN.longitude_deg,
        },
        altitude: Altitude {
            up_m: 0.5,
            frame: AltitudeFrame::AboveHome,
        },
        hold_s: 0.0,
        acceptance_radius_m: None,
        heading_deg: None,
    };
    plan.replace(vec![waypoint]).expect("not flying");
    plan.start(0).expect("placeable");
    let mut to_fc = Vec::new();
    for tenths in 0..60 {
        let now = t0 + Duration::from_millis(100 * tenths);
        service.on_downlink(&heartbeat(true, home_at_origin()), now);
        service.on_downlink(&state([0.0, 0.0, 2.0]), now);
        service.step(now, &mut to_fc);
    }
    let high = ReachedHigh {
        item: 0,
        over_m: 1.5,
    };
    check!(plan.take_reached_high() == Some(high));
    check!(plan.take_reached_high() == None, "told once");
}
