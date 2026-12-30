use std::sync::mpsc::{Receiver, TryRecvError};

use assert2::{assert, check};
use lapwing_link::diagnostics::HealthReport;
use lapwing_link::lapwing::ControlMode;
use lapwing_link::lapwing::commanders::ArmBlocker;

use super::*;

const HEARTBEAT: Uplink = Uplink::Control(Control::Heartbeat);
const ARM_ON: Uplink = Uplink::Control(Control::Arm(true));
const ARM_OFF: Uplink = Uplink::Control(Control::Arm(false));
const HEALTH: Uplink = Uplink::Diagnostics(DiagnosticsRequest::Health);
const HOLD: Duration = Duration::from_secs(60);

fn neutral() -> Uplink {
    Uplink::Control(Control::Command(Command::armed(ControlInput::default())))
}

fn ms(ms: u64) -> Duration {
    Duration::from_millis(ms)
}

fn heartbeat(armed: bool, landed: Option<bool>) -> Downlink {
    Downlink::Heartbeat {
        armed,
        mode: ControlMode::Attitude,
        flight_mode: Default::default(),
        link_ok: true,
        landed,
        crashed: false,
        home: Default::default(),
    }
}

fn health(blockers: &[ArmBlocker]) -> Downlink {
    Downlink::Diagnostics(DiagnosticsReply::Health(HealthReport {
        arm_blockers: blockers.iter().copied().collect(),
        ..HealthReport::default()
    }))
}

/// An arm service on a synthetic clock, `t0` its start.
struct Bench {
    service: ArmService,
    switch: ArmSwitch,
    t0: Instant,
}

impl Bench {
    /// A service that has heard a heartbeat (`armed`, `landed`) at `t0`.
    fn heard(armed: bool, landed: Option<bool>) -> Self {
        let mut bench = Self::silent();
        bench.hear(0, &heartbeat(armed, landed));
        bench
    }

    /// A service that has heard nothing.
    fn silent() -> Self {
        let (service, switch) = ArmService::new(ArmConfig::default());
        Self {
            service,
            switch,
            t0: Instant::now(),
        }
    }

    fn at(&self, at_ms: u64) -> Instant {
        self.t0 + ms(at_ms)
    }

    fn hear(&mut self, at_ms: u64, msg: &Downlink) {
        let now = self.at(at_ms);
        self.service.on_downlink(msg, now);
    }

    /// One step at `at_ms`: what it sent.
    fn step(&mut self, at_ms: u64) -> Vec<Uplink> {
        let mut to_fc = Vec::new();
        let activity = self.service.step(self.at(at_ms), &mut to_fc);
        check!(activity == ServiceActivity::default());
        to_fc
    }

    /// Arms the disarmed vehicle at `at_ms`: health clear, then the heartbeat armed.
    fn armed(&mut self, at_ms: u64, hold: Duration) {
        let outcome = self.switch.arm(hold);
        check!(self.step(at_ms) == [HEALTH]);
        self.hear(at_ms + 10, &health(&[]));
        check!(self.step(at_ms + 20) == [HEARTBEAT, ARM_ON, neutral()]);
        self.hear(at_ms + 30, &heartbeat(true, None));
        check!(self.step(at_ms + 40) == []);
        check!(outcome.try_recv() == Ok(ArmOutcome::Armed { hold }));
    }

    /// Asks to arm (health clear) or disarm; the outcome's receiver, once it is asking the
    /// flight controller (from 20 ms).
    fn asking(&mut self, arm: bool) -> Receiver<ArmOutcome> {
        if !arm {
            return self.switch.disarm();
        }
        let outcome = self.switch.arm(HOLD);
        self.step(0);
        self.hear(10, &health(&[]));
        outcome
    }
}

#[test]
fn answers_at_once_with_no_flight_controller_or_nothing_to_do() {
    // (case, heartbeat (armed, landed) at 0 ms, step at ms, arm (else disarm), outcome)
    let cases = [
        ("never heard", None, 0, true, ArmOutcome::NoFlightController),
        (
            "quiet 3.1 s",
            Some((false, None)),
            3100,
            true,
            ArmOutcome::NoFlightController,
        ),
        (
            "disarm, never heard",
            None,
            0,
            false,
            ArmOutcome::NoFlightController,
        ),
        (
            "quiet 3 s",
            Some((false, None)),
            3000,
            true,
            ArmOutcome::NoFlightController,
        ),
        (
            "armed by another",
            Some((true, None)),
            2999,
            true,
            ArmOutcome::AlreadyArmed { hold: None },
        ),
        (
            "disarmed",
            Some((false, Some(true))),
            100,
            false,
            ArmOutcome::AlreadyDisarmed,
        ),
        (
            "flying",
            Some((true, Some(false))),
            100,
            false,
            ArmOutcome::Flying,
        ),
    ];
    for (case, fc, step_ms, arm, expected) in cases {
        let mut bench = Bench::silent();
        if let Some((armed, landed)) = fc {
            bench.hear(0, &heartbeat(armed, landed));
        }
        let outcome = if arm {
            bench.switch.arm(HOLD)
        } else {
            bench.switch.disarm()
        };
        check!(bench.step(step_ms) == [], "{case}: nothing sent");
        check!(outcome.try_recv() == Ok(expected), "{case}");
        check!(!bench.service.claims_control(), "{case}");
        check!(!bench.service.alive(bench.at(step_ms)), "{case}");
    }
}

#[test]
fn refuses_with_the_blockers_standing_sending_only_the_health_request() {
    let mut bench = Bench::heard(false, None);
    let outcome = bench.switch.arm(HOLD);
    check!(bench.step(0) == [HEALTH]);
    check!(!bench.service.claims_control(), "no claim while it checks");
    check!(bench.step(500) == []);
    check!(outcome.try_recv() == Err(TryRecvError::Empty));

    bench.hear(600, &health(&[ArmBlocker::EstimatorTilt]));
    check!(bench.step(700) == []);
    let blockers = [ArmBlocker::EstimatorTilt].into_iter().collect();
    check!(outcome.try_recv() == Ok(ArmOutcome::Refused(blockers)));
    check!(!bench.service.claims_control());
}

#[test]
fn no_health_report_is_no_answer() {
    let mut bench = Bench::heard(false, None);
    let outcome = bench.switch.arm(HOLD);
    check!(bench.step(0) == [HEALTH]);
    bench.hear(1000, &heartbeat(false, None));
    check!(bench.step(2000) == []);
    check!(outcome.try_recv() == Err(TryRecvError::Empty), "within 2 s");
    check!(bench.step(2001) == []);
    check!(outcome.try_recv() == Ok(ArmOutcome::NoAnswer(NO_HEALTH)));
}

#[test]
fn a_health_report_before_the_request_is_not_its_answer() {
    let mut bench = Bench::heard(false, None);
    bench.hear(0, &health(&[ArmBlocker::EstimatorTilt]));
    let outcome = bench.switch.arm(HOLD);
    check!(bench.step(10) == [HEALTH]);
    check!(bench.step(20) == []);
    check!(outcome.try_recv() == Err(TryRecvError::Empty));
}

/// Heartbeat, arm, and the neutral command every 100 ms while it arms; heartbeat and the
/// neutral command while it holds; claimed and alive throughout.
#[test]
fn arms_on_a_clear_health_report_and_holds() {
    let mut bench = Bench::heard(false, None);
    let outcome = bench.switch.arm(HOLD);
    check!(bench.step(0) == [HEALTH]);
    bench.hear(50, &health(&[]));
    let arming = vec![HEARTBEAT, ARM_ON, neutral()];
    // (step at ms, sent)
    let steps = [
        (100, arming.clone()),
        (150, vec![]),
        (199, vec![]),
        (200, arming.clone()),
        (300, arming.clone()),
    ];
    for (at_ms, sent) in steps {
        check!(bench.step(at_ms) == sent, "{at_ms} ms");
        check!(bench.service.claims_control(), "{at_ms} ms");
        check!(bench.service.alive(bench.at(at_ms)), "{at_ms} ms");
    }
    check!(outcome.try_recv() == Err(TryRecvError::Empty));

    bench.hear(350, &heartbeat(true, None));
    check!(bench.step(360) == []);
    check!(outcome.try_recv() == Ok(ArmOutcome::Armed { hold: HOLD }));
    let holding = vec![HEARTBEAT, neutral()];
    for at_ms in [400, 500, 600] {
        bench.hear(at_ms, &heartbeat(true, None));
        check!(bench.step(at_ms) == holding, "{at_ms} ms");
        check!(bench.service.claims_control(), "{at_ms} ms");
    }
}

#[test]
fn an_arm_not_shown_in_time_is_disarmed_once_and_explained() {
    // (case, health reply after giving up, outcome)
    let cases = [
        (
            "a blocker now",
            Some(vec![ArmBlocker::EstimatorHeading]),
            ArmOutcome::Refused([ArmBlocker::EstimatorHeading].into_iter().collect()),
        ),
        (
            "none: the re-arm quiet",
            Some(vec![]),
            ArmOutcome::Refused(ArmBlockers::default()),
        ),
        (
            "no report",
            None,
            ArmOutcome::Refused(ArmBlockers::default()),
        ),
    ];
    for (case, reply, expected) in cases {
        let mut bench = Bench::heard(false, None);
        let outcome = bench.asking(true);
        bench.step(20);
        bench.hear(4900, &heartbeat(false, None));
        check!(bench.step(5020) == [HEARTBEAT, ARM_ON, neutral()], "{case}");
        check!(bench.service.claims_control(), "{case}: within 5 s");

        check!(
            bench.step(5021) == [HEARTBEAT, ARM_OFF, HEALTH],
            "{case}: one disarm"
        );
        check!(
            bench.service.claims_control(),
            "{case}: the disarm goes out"
        );
        check!(bench.step(5200) == [], "{case}: no more control");
        check!(!bench.service.claims_control(), "{case}");
        check!(outcome.try_recv() == Err(TryRecvError::Empty), "{case}");

        if let Some(blockers) = reply {
            bench.hear(5300, &health(&blockers));
        } else {
            bench.step(7021);
            check!(
                outcome.try_recv() == Err(TryRecvError::Empty),
                "{case}: within 2 s"
            );
        }
        bench.step(7022);
        check!(outcome.try_recv() == Ok(expected), "{case}");
    }
}

#[test]
fn a_late_arm_after_giving_up_is_not_held() {
    let mut bench = Bench::heard(false, None);
    let outcome = bench.asking(true);
    bench.step(20);
    bench.hear(4900, &heartbeat(false, None));
    bench.step(5100);
    bench.hear(5150, &heartbeat(true, None));
    for at_ms in [5200, 5300, 7200] {
        check!(bench.step(at_ms) == [], "{at_ms} ms");
        check!(!bench.service.claims_control(), "{at_ms} ms");
    }
    check!(outcome.try_recv() == Ok(ArmOutcome::Refused(ArmBlockers::default())));
}

#[test]
fn another_source_arming_during_the_check_keeps_the_vehicle() {
    let mut bench = Bench::heard(false, None);
    let outcome = bench.switch.arm(HOLD);
    bench.step(0);
    bench.hear(10, &heartbeat(true, None));
    bench.hear(20, &health(&[]));
    check!(bench.step(30) == []);
    check!(outcome.try_recv() == Ok(ArmOutcome::AlreadyArmed { hold: None }));
    check!(!bench.service.claims_control());
}

#[test]
fn the_flight_controller_going_quiet_ends_an_arm_or_disarm() {
    for arm in [true, false] {
        let mut bench = Bench::heard(!arm, None);
        let outcome = bench.asking(arm);
        check!(bench.step(20) != [], "arm {arm}: asking");
        check!(bench.step(3100) == [], "arm {arm}: quiet");
        check!(
            outcome.try_recv() == Ok(ArmOutcome::NoFlightController),
            "arm {arm}"
        );
        check!(!bench.service.claims_control(), "arm {arm}");
    }
}

/// How a hold ends early.
#[derive(Debug, Clone, Copy)]
enum Ends {
    Disarmed,
    Quiet,
    Released,
    ControlLost,
}

/// Each way a hold ends sends no more control: a neutral command must never reach a vehicle
/// the service doesn't hold.
#[test]
fn a_hold_ends_on_a_disarm_silence_or_a_takeover() {
    for ends in [
        Ends::Disarmed,
        Ends::Quiet,
        Ends::Released,
        Ends::ControlLost,
    ] {
        let mut bench = Bench::heard(false, None);
        bench.armed(0, HOLD);
        bench.hear(120, &heartbeat(true, None));
        check!(bench.step(120) == [HEARTBEAT, neutral()], "{ends:?}");
        let mut from_ms = 200;
        match ends {
            Ends::Disarmed => bench.hear(150, &heartbeat(false, None)),
            Ends::Quiet => from_ms = 3200,
            Ends::Released => {
                bench.switch.release();
                check!(!bench.service.claims_control(), "{ends:?}: at once");
            }
            Ends::ControlLost => bench.service.control_lost(),
        }
        for at_ms in [from_ms, from_ms + 100, from_ms + 1000] {
            check!(bench.step(at_ms) == [], "{ends:?} {at_ms} ms");
            check!(!bench.service.claims_control(), "{ends:?} {at_ms} ms");
            check!(!bench.service.alive(bench.at(at_ms)), "{ends:?} {at_ms} ms");
        }
    }
}

#[test]
fn the_hold_runs_out_and_disarms() {
    let mut bench = Bench::heard(false, None);
    bench.armed(0, Duration::from_secs(2));
    bench.hear(1900, &heartbeat(true, None));
    check!(bench.step(1950) == [HEARTBEAT, neutral()]);
    check!(bench.step(2050) == [HEARTBEAT, ARM_OFF], "the hold ran out");
    check!(bench.service.claims_control());
    check!(bench.step(2150) == [HEARTBEAT, ARM_OFF]);
    bench.hear(2200, &heartbeat(false, None));
    check!(bench.step(2250) == []);
    check!(!bench.service.claims_control());
}

#[test]
fn an_arm_while_holding_restarts_the_hold() {
    let mut bench = Bench::heard(false, None);
    bench.armed(0, Duration::from_secs(2));
    bench.hear(1500, &heartbeat(true, None));
    let outcome = bench.switch.arm(Duration::from_secs(3));
    bench.step(1500);
    check!(
        outcome.try_recv()
            == Ok(ArmOutcome::AlreadyArmed {
                hold: Some(Duration::from_secs(3))
            })
    );
    bench.hear(4400, &heartbeat(true, None));
    check!(bench.step(4400) == [HEARTBEAT, neutral()], "held past 2 s");
    check!(bench.step(4600) == [HEARTBEAT, ARM_OFF], "out at 4.5 s");
}

#[test]
fn disarms_until_the_heartbeat_shows_it() {
    // (case, armed by this service first)
    for (case, held) in [("another's arm", false), ("its own hold", true)] {
        let mut bench = Bench::heard(!held, Some(true));
        if held {
            bench.armed(0, HOLD);
        }
        bench.hear(100, &heartbeat(true, Some(true)));
        let outcome = bench.switch.disarm();
        check!(bench.step(100) == [HEARTBEAT, ARM_OFF], "{case}");
        check!(bench.service.claims_control(), "{case}");
        check!(bench.step(150) == [], "{case}");
        check!(bench.step(200) == [HEARTBEAT, ARM_OFF], "{case}");
        check!(outcome.try_recv() == Err(TryRecvError::Empty), "{case}");
        bench.hear(250, &heartbeat(false, None));
        check!(bench.step(260) == [], "{case}");
        check!(outcome.try_recv() == Ok(ArmOutcome::Disarmed), "{case}");
        check!(!bench.service.claims_control(), "{case}");
    }
}

/// Forced, a disarm goes out whatever guidance reads: the way out of a land in a wind the wing may
/// carry the vehicle in, which never reads landed (#1068). Unforced, it is refused and sends
/// nothing.
#[test]
fn a_forced_disarm_goes_out_in_the_air() {
    for landed in [Some(false), Some(true), None] {
        let mut bench = Bench::heard(true, landed);
        let outcome = bench.switch.force_disarm();
        check!(bench.step(0) == [HEARTBEAT, ARM_OFF], "{landed:?}");
        check!(outcome.try_recv() == Err(TryRecvError::Empty), "{landed:?}");
        bench.hear(10, &heartbeat(false, landed));
        check!(bench.step(20) == [], "{landed:?}");
        check!(outcome.try_recv() == Ok(ArmOutcome::Disarmed), "{landed:?}");
    }

    let mut bench = Bench::heard(true, Some(false));
    let outcome = bench.switch.disarm();
    check!(bench.step(0) == []);
    check!(outcome.try_recv() == Ok(ArmOutcome::Flying));

    let mut bench = Bench::heard(false, None);
    let outcome = bench.switch.force_disarm();
    check!(bench.step(0) == [], "nothing to disarm");
    check!(outcome.try_recv() == Ok(ArmOutcome::AlreadyDisarmed));
}

#[test]
fn a_disarm_not_shown_in_time_is_no_answer() {
    let mut bench = Bench::heard(true, None);
    let outcome = bench.switch.disarm();
    bench.step(0);
    bench.hear(4900, &heartbeat(true, None));
    check!(bench.step(5000) == [HEARTBEAT, ARM_OFF], "within 5 s");
    check!(outcome.try_recv() == Err(TryRecvError::Empty));
    check!(bench.step(5001) == []);
    check!(outcome.try_recv() == Ok(ArmOutcome::NoAnswer(NO_DISARM)));
    check!(!bench.service.claims_control());
}

#[test]
fn a_disarm_joins_the_holds_own() {
    let mut bench = Bench::heard(false, None);
    bench.armed(0, Duration::from_secs(1));
    bench.hear(1000, &heartbeat(true, None));
    check!(bench.step(1050) == [HEARTBEAT, ARM_OFF]);
    let outcome = bench.switch.disarm();
    bench.step(1100);
    bench.hear(1120, &heartbeat(false, None));
    bench.step(1150);
    check!(outcome.try_recv() == Ok(ArmOutcome::Disarmed));
}

#[test]
fn a_second_request_while_one_is_pending_is_busy() {
    let mut bench = Bench::heard(false, None);
    let first = bench.switch.arm(HOLD);
    assert!(bench.switch.pending());
    let queued = bench.switch.disarm();
    check!(
        queued.try_recv() == Ok(ArmOutcome::Busy(PENDING)),
        "not yet taken"
    );
    bench.step(0);
    assert!(!bench.switch.pending());
    let checking = bench.switch.arm(HOLD);
    bench.step(10);
    check!(
        checking.try_recv() == Ok(ArmOutcome::Busy(PENDING)),
        "while it checks"
    );
    check!(
        bench.switch.submitted() == 2,
        "the busy one at submission isn't handed over"
    );
    check!(bench.switch.answered() == 2, "both busy answers");
    check!(first.try_recv() == Err(TryRecvError::Empty));
}

#[test]
fn a_takeover_mid_request_answers_busy() {
    // (case, arm (else disarm), released (else control lost))
    let cases = [
        ("arm released", true, true),
        ("arm lost", true, false),
        ("disarm released", false, true),
        ("disarm lost", false, false),
    ];
    for (case, arm, released) in cases {
        let mut bench = Bench::heard(!arm, None);
        let outcome = bench.asking(arm);
        check!(bench.step(20) != [], "{case}");
        if released {
            bench.switch.release();
        } else {
            bench.service.control_lost();
        }
        check!(bench.step(120) == [], "{case}");
        check!(
            outcome.try_recv() == Ok(ArmOutcome::Busy(TAKEN_OVER)),
            "{case}"
        );
        check!(!bench.service.claims_control(), "{case}");
    }
}

#[test]
fn a_release_with_nothing_held_does_not_block_the_next_arm() {
    let mut bench = Bench::heard(false, None);
    bench.switch.release();
    bench.step(0);
    bench.armed(100, HOLD);
    check!(bench.service.claims_control());
}

/// A ground station's takeover while the arm waits for its health report drops the arm: a
/// clear report must not then claim control from the ground station.
#[test]
fn a_takeover_while_checking_drops_the_arm() {
    let mut bench = Bench::heard(false, None);
    let outcome = bench.switch.arm(HOLD);
    check!(bench.step(0) == [HEALTH]);
    bench.switch.release();
    bench.hear(10, &health(&[]));
    for at_ms in [20, 120, 220] {
        check!(bench.step(at_ms) == [], "{at_ms} ms: nothing sent");
        check!(!bench.service.claims_control(), "{at_ms} ms");
    }
    check!(outcome.try_recv() == Ok(ArmOutcome::Busy(TAKEN_OVER)));
}

/// Losing control at the check is not a takeover: the hub also says so when the service's own
/// claim drops, as when a hold ends and an arm request comes in the same pass.
#[test]
fn losing_control_while_checking_keeps_the_request() {
    let mut bench = Bench::heard(false, None);
    let outcome = bench.switch.arm(HOLD);
    bench.step(0);
    bench.service.control_lost();
    bench.hear(10, &health(&[ArmBlocker::EstimatorTilt]));
    bench.step(20);
    let blockers = [ArmBlocker::EstimatorTilt].into_iter().collect();
    check!(outcome.try_recv() == Ok(ArmOutcome::Refused(blockers)));
}

#[test]
fn a_hold_is_clamped_to_its_range() {
    // (asked, held)
    let cases = [
        (Duration::ZERO, MIN_HOLD),
        (MIN_HOLD, MIN_HOLD),
        (MAX_HOLD, MAX_HOLD),
        (MAX_HOLD + ms(1), MAX_HOLD),
    ];
    for (asked, held) in cases {
        let mut bench = Bench::heard(false, None);
        let outcome = bench.switch.arm(asked);
        bench.step(0);
        bench.hear(10, &health(&[]));
        bench.step(20);
        bench.hear(30, &heartbeat(true, None));
        bench.step(40);
        check!(
            outcome.try_recv() == Ok(ArmOutcome::Armed { hold: held }),
            "{asked:?}"
        );
    }
}

#[test]
fn defaults_to_the_shared_timings() {
    check!(
        ArmConfig::default()
            == ArmConfig {
                interval: CONTROL_INTERVAL,
                arm_timeout: ARM_TIMEOUT,
                health_timeout: Duration::from_secs(2),
            }
    );
    check!(ArmService::new(ArmConfig::default()).0.name() == ARM);
}

/// A [`Missions`] that answers each call with a value telling it apart.
#[derive(Debug, Default)]
struct Marked {
    taken_over: bool,
}

impl Missions for Marked {
    fn replace(&mut self, _items: Vec<MissionItem>) -> Result<(), MissionBusy> {
        Err(MissionBusy)
    }

    fn items(&self) -> Vec<MissionItem> {
        vec![MissionItem::ReturnToLaunch]
    }

    fn start(&mut self, first: u16) -> Result<(), MissionRefused> {
        Err(MissionRefused::Plan(format!("start {first}")))
    }

    fn pause(&mut self, _pause: bool) -> Result<(), MissionRefused> {
        Err(MissionRefused::NotFlying)
    }

    fn take_over(&mut self) -> bool {
        self.taken_over = true;
        true
    }

    fn progress(&self) -> Option<MissionProgress> {
        Some(MissionProgress {
            current: 1,
            total: 2,
            state: lapwing_bridge::MissionState::Paused,
        })
    }
}

#[test]
fn yielding_missions_pass_every_call_through_and_release_on_a_takeover() {
    let (_service, switch) = ArmService::new(ArmConfig::default());
    let mut missions = YieldingMissions {
        missions: Marked::default(),
        arm: switch.clone(),
    };
    check!(missions.replace(Vec::new()) == Err(MissionBusy));
    check!(missions.items() == [MissionItem::ReturnToLaunch]);
    check!(missions.start(3) == Err(MissionRefused::Plan("start 3".to_owned())));
    check!(missions.pause(true) == Err(MissionRefused::NotFlying));
    check!(missions.progress().map(|p| p.current) == Some(1));
    check!(!switch.lock().released);
    check!(missions.take_over());
    check!(missions.missions.taken_over);
    check!(switch.lock().released);
}
