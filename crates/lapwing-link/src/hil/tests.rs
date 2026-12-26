use assert2::check;
use lapwing::estimation::synthetic::SensorModelConfig;
use lapwing::estimation::{BaroSample, ImuSample};
use lapwing::stabilizers::copter::{CopterStabilizer, CopterStabilizerConfig};
use lapwing::testing::NullVehicle;
use lapwing::{TelemetryPublisher, Vec3};

use super::*;
use crate::autotune::AutotuneRequest;
use crate::diagnostics::{DiagnosticsReply, DiagnosticsRequest, RebootReply};
use crate::fc::{FcLink, FcLinkConfig};
use crate::loopback::{Loopback, LoopbackLink};
use crate::{
    Control, Downlink, MAX_FRAME_LEN, ParamRequest, Record, RecvMessage, SendMessage, Uplink,
};

const TICK: Duration = Duration::from_millis(4);
const DEPTH: usize = 64;

/// A frame numbered `seq`, its barometer reading `seq` m so frames tell apart.
fn frame(seq: u32) -> HilSensors {
    HilSensors {
        seq,
        dt: TICK,
        frame: SensorFrame {
            baro: Some(BaroSample {
                altitude_m: seq as f32,
            }),
            ..Default::default()
        },
    }
}

fn send(host: &mut LoopbackLink<'_, DEPTH>, sensors: HilSensors) {
    host.send_message(&Uplink::Sensors(sensors), &mut [0u8; MAX_FRAME_LEN])
        .expect("loopback has room");
}

fn received(host: &mut LoopbackLink<'_, DEPTH>) -> Vec<Downlink> {
    let mut buf = [0u8; MAX_FRAME_LEN];
    core::iter::from_fn(|| {
        host.recv_message::<Downlink>(&mut buf)
            .expect("valid frame")
    })
    .collect()
}

/// A tick's telemetry commanding `actuators`.
fn record(actuators: ActuatorCommand) -> Record {
    Record {
        tick: 0,
        time: Duration::ZERO,
        dt: TICK,
        elapsed: TICK,
        armed: true,
        command: Default::default(),
        setpoint: lapwing::Setpoint::Attitude(Default::default()),
        state: VehicleState::default(),
        control: Default::default(),
        actuators,
        saturation: Default::default(),
        failsafe: None,
        flight_mode: Default::default(),
        wind: None,
        landed: None,
        estimator_health: None,
        crashed: false,
    }
}

fn params() -> CopterStabilizer {
    CopterStabilizer::new(CopterStabilizerConfig::default())
}

#[test]
fn a_board_with_no_frame_waiting_reads_nothing_and_does_not_step() {
    let mut hil = HilLink::new();
    let (_to_sensors, frames) = hil.frames.split();
    let mut sensors = LinkSensors {
        frames,
        flown_seq: &hil.flown_seq,
    };
    check!(sensors.pending_dt() == None);
    check!(sensors.sample(TICK) == SensorFrame::default());
}

#[test]
fn frames_are_flown_once_each_oldest_first() {
    let loopback = Loopback::<DEPTH>::new();
    let (mut host, board) = loopback.split();
    let (rx, tx) = board.into_halves();
    let mut fc_link = FcLink::<16, 8>::new();
    let mut hil = HilLink::new();
    let (poller, publisher) = fc_link.wire(rx, tx);
    let (mut poller, _publisher, mut sensors) = hil.wire(poller, publisher);

    send(&mut host, frame(1));
    send(
        &mut host,
        HilSensors {
            dt: 2 * TICK,
            ..frame(2)
        },
    );
    let stats = poller.poll(&mut params()).expect("loopback receives");
    check!(stats.dropped == 0);

    check!(sensors.pending_dt() == Some(TICK));
    check!(sensors.sample(Duration::ZERO) == frame(1).frame);
    check!(sensors.pending_dt() == Some(2 * TICK));
    check!(sensors.sample(Duration::ZERO) == frame(2).frame);
    check!(sensors.pending_dt() == None);
    check!(sensors.sample(TICK) == SensorFrame::default());
}

#[test]
fn frames_past_the_queue_are_dropped_and_counted() {
    let loopback = Loopback::<DEPTH>::new();
    let (mut host, board) = loopback.split();
    let (rx, tx) = board.into_halves();
    let mut fc_link = FcLink::<16, 8>::new();
    let mut hil = HilLink::new();
    let (poller, publisher) = fc_link.wire(rx, tx);
    let (mut poller, _publisher, mut sensors) = hil.wire(poller, publisher);

    // The queue holds one fewer than its size.
    let held = SENSOR_QUEUE as u32 - 1;
    for seq in 1..=held + 1 {
        send(&mut host, frame(seq));
    }
    let stats = poller.poll(&mut params()).expect("loopback receives");
    check!(stats.dropped == 1);
    // Bounded: a `sample` that never drains would otherwise collect forever.
    let flown: Vec<_> = core::iter::from_fn(|| {
        sensors.pending_dt()?;
        Some(sensors.sample(TICK))
    })
    .take(SENSOR_QUEUE)
    .collect();
    check!(flown == (1..=held).map(|seq| frame(seq).frame).collect::<Vec<_>>());
}

#[test]
fn a_board_without_hil_drops_sensor_frames() {
    let loopback = Loopback::<DEPTH>::new();
    let (mut host, board) = loopback.split();
    let (rx, tx) = board.into_halves();
    let mut fc_link = FcLink::<16, 8>::new();
    let (mut poller, mut publisher) = fc_link.wire(rx, tx);

    send(&mut host, frame(1));
    let stats = poller.poll(&mut params()).expect("loopback receives");
    check!(stats.frames == 1);
    check!(stats.dropped == 1);
    // Nor does it answer with actuators.
    publisher.publish(&record(ActuatorCommand::default()).telemetry());
    let answered = received(&mut host)
        .iter()
        .any(|msg| matches!(msg, Downlink::Actuators(_)));
    check!(!answered);
}

#[test]
fn each_tick_answers_first_with_its_actuators_and_the_seq_it_flew_on() {
    let loopback = Loopback::<DEPTH>::new();
    let (mut host, board) = loopback.split();
    let (rx, tx) = board.into_halves();
    let mut fc_link = FcLink::<16, 8>::new();
    let mut hil = HilLink::new();
    let (poller, publisher) = fc_link.wire_with(rx, tx, FcLinkConfig::default());
    let (mut poller, mut publisher, mut sensors) = hil.wire(poller, publisher);
    let mut actuators = ActuatorCommand::default();
    actuators.motors[2] = 0.6;
    actuators.servos[1] = -0.3;

    for seq in [7, 8] {
        send(&mut host, frame(seq));
        poller.poll(&mut params()).expect("loopback receives");
        sensors.sample(TICK);
        publisher.publish(&record(actuators).telemetry());

        let downlinks = received(&mut host);
        let answers: Vec<_> = downlinks
            .iter()
            .filter(|msg| matches!(msg, Downlink::Actuators(_)))
            .collect();
        check!(answers.len() == 1, "{downlinks:?}");
        check!(downlinks[0] == Downlink::Actuators(HilActuators { seq, actuators }));
    }
}

#[test]
fn a_tick_without_a_frame_echoes_the_last_seq() {
    let mut hil = HilLink::new();
    let (mut to_sensors, frames) = hil.frames.split();
    let mut sensors = LinkSensors {
        frames,
        flown_seq: &hil.flown_seq,
    };
    check!(to_sensors.enqueue(frame(5)).is_ok());
    sensors.sample(TICK);
    sensors.sample(TICK);
    check!(hil.flown_seq.load(Ordering::Relaxed) == 5);
}

#[test]
fn the_plant_reads_the_vehicle_through_the_sensor_model() {
    let truth = VehicleState {
        position_m: Vec3::new(1.0, 2.0, 30.0),
        ..Default::default()
    };
    let config = SensorModelConfig::noise_free();
    let mut plant = HilPlant::new(
        NullVehicle::with_state(truth.clone()),
        SensorModel::new(config),
    );
    let mut model = SensorModel::new(config);

    let first = plant.read(Duration::ZERO);
    let second = plant.read(TICK);
    check!(first.seq == 1);
    check!(first.dt == Duration::ZERO);
    check!(first.frame == model.sample(Duration::ZERO, &truth));
    check!(second.seq == 2);
    check!(second.dt == TICK);
    check!(second.frame == model.sample(TICK, &truth));
    check!(plant.truth() == &truth);
    let imu = second.frame.imu.unwrap_or_default();
    check!(imu != ImuSample::default(), "at rest it feels gravity");
}

#[test]
fn the_plant_applies_only_the_answer_to_its_last_frame() {
    let mut plant = HilPlant::new(NullVehicle::new(), SensorModel::default());
    let mut answer = HilActuators::default();
    answer.actuators.motors[0] = 0.4;

    // Nothing read yet: no frame to answer but `seq` 0, which isn't one.
    check!(!plant.actuate(&HilActuators { seq: 1, ..answer }));
    let first = plant.read(TICK);
    let second = plant.read(TICK);
    check!(!plant.actuate(&HilActuators {
        seq: first.seq,
        ..answer
    }));
    check!(plant.vehicle().actuations() == 0);
    check!(plant.actuate(&HilActuators {
        seq: second.seq,
        ..answer
    }));
    check!(plant.vehicle().actuations() == 1);
    check!(plant.vehicle().last_actuation() == Some(&answer.actuators));
}

#[test]
fn the_plant_numbers_frames_through_wraparound() {
    let mut plant = HilPlant::new(NullVehicle::new(), SensorModel::default());
    plant.seq = u32::MAX;
    let wrapped = plant.read(TICK);
    check!(wrapped.seq == 0);
    check!(plant.actuate(&HilActuators {
        seq: 0,
        ..Default::default()
    }));
}

#[test]
fn a_frame_dt_is_held_to_a_step_the_loop_can_take() {
    let rows = [
        ("zero, a prime frame", Duration::ZERO, MIN_STEP_DT),
        ("under the floor", Duration::from_micros(500), MIN_STEP_DT),
        ("the floor", MIN_STEP_DT, MIN_STEP_DT),
        ("a tick", TICK, TICK),
        ("the ceiling", MAX_STEP_DT, MAX_STEP_DT),
        ("a second", Duration::from_secs(1), MAX_STEP_DT),
        ("the longest a Duration holds", Duration::MAX, MAX_STEP_DT),
    ];
    for (name, dt, stepped) in rows {
        let mut hil = HilLink::new();
        let (mut to_sensors, frames) = hil.frames.split();
        let sensors = LinkSensors {
            frames,
            flown_seq: &hil.flown_seq,
        };
        check!(to_sensors.enqueue(HilSensors { dt, ..frame(1) }).is_ok());
        check!(sensors.pending_dt() == Some(stepped), "{name}");
    }
}

#[test]
fn a_resend_is_a_new_frame_and_the_late_answer_to_the_old_one_is_ignored() {
    let mut plant = HilPlant::new(NullVehicle::new(), SensorModel::default());
    let mut answer = HilActuators::default();
    answer.actuators.motors[0] = 0.4;

    let sent = plant.read(TICK);
    // No answer in time: the host reads again rather than sending `sent` again.
    let resent = plant.read(TICK);
    check!(resent.seq == sent.seq + 1);
    check!(!plant.actuate(&HilActuators {
        seq: sent.seq,
        ..answer
    }));
    check!(plant.vehicle().actuations() == 0);
    check!(plant.actuate(&HilActuators {
        seq: resent.seq,
        ..answer
    }));
    check!(plant.vehicle().actuations() == 1);
}

const ANSWER_TIMEOUT: Duration = Duration::from_millis(100);

fn ms(ms: u64) -> Duration {
    Duration::from_millis(ms)
}

#[test]
fn the_pacer_sends_on_each_answer_but_no_faster_than_the_period() {
    let mut pacer = HilPacer::new(TICK, ANSWER_TIMEOUT);
    check!(pacer.poll(ms(0)) == Pace::Send);
    pacer.answered();
    // Answered at once: the next frame still waits out the period.
    check!(pacer.poll(ms(3)) == Pace::Wait);
    check!(pacer.poll(ms(4)) == Pace::Send);
    pacer.answered();
    check!(pacer.poll(ms(8)) == Pace::Send);
    check!(pacer.sent() == 3);
    check!(pacer.resends() == 0);
}

#[test]
fn the_pacer_waits_for_the_answer_however_long_the_period() {
    let mut pacer = HilPacer::new(TICK, ANSWER_TIMEOUT);
    check!(pacer.poll(ms(0)) == Pace::Send);
    for now in [4, 10, 99] {
        check!(pacer.poll(ms(now)) == Pace::Wait, "{now} ms");
    }
}

#[test]
fn a_late_host_sends_on_the_answer_without_bursting_to_catch_up() {
    let mut pacer = HilPacer::new(TICK, ANSWER_TIMEOUT);
    check!(pacer.poll(ms(0)) == Pace::Send);
    // A slow simulator: the answer comes 20 ms later.
    pacer.answered();
    check!(pacer.poll(ms(20)) == Pace::Send);
    pacer.answered();
    // Due one period after that send, not at the four periods it fell behind.
    check!(pacer.poll(ms(21)) == Pace::Wait);
    check!(pacer.poll(ms(24)) == Pace::Send);
}

#[test]
fn the_pacer_resends_a_new_frame_after_the_answer_timeout() {
    let mut pacer = HilPacer::new(TICK, ANSWER_TIMEOUT);
    check!(pacer.poll(ms(0)) == Pace::Send);
    check!(pacer.poll(ms(99)) == Pace::Wait);
    check!(pacer.poll(ms(100)) == Pace::Resend);
    // The resent frame waits its own timeout.
    check!(pacer.poll(ms(150)) == Pace::Wait);
    check!(pacer.poll(ms(200)) == Pace::Resend);
    pacer.answered();
    check!(pacer.poll(ms(204)) == Pace::Send);
    check!(pacer.sent() == 4);
    check!(pacer.resends() == 2);
}

#[test]
fn the_pacer_takes_a_clock_that_steps_back_as_no_time_passed() {
    let mut pacer = HilPacer::new(TICK, ANSWER_TIMEOUT);
    check!(pacer.poll(ms(50)) == Pace::Send);
    check!(pacer.poll(ms(10)) == Pace::Wait);
}

#[test]
fn a_send_a_little_late_keeps_the_grid() {
    let mut pacer = HilPacer::new(TICK, ANSWER_TIMEOUT);
    check!(pacer.poll(ms(0)) == Pace::Send);
    pacer.answered();
    // Due at 4 ms, sent at 6: the next is still due at 8, not 10.
    check!(pacer.poll(ms(6)) == Pace::Send);
    pacer.answered();
    check!(pacer.poll(ms(8)) == Pace::Send);
}

#[test]
fn a_send_a_period_late_restarts_the_grid_rather_than_sending_twice_at_once() {
    let mut pacer = HilPacer::new(TICK, ANSWER_TIMEOUT);
    check!(pacer.poll(ms(0)) == Pace::Send);
    pacer.answered();
    // Due at 4 ms, sent at 8: on the old grid the next would be due at 8 too.
    check!(pacer.poll(ms(8)) == Pace::Send);
    pacer.answered();
    check!(pacer.poll(ms(8)) == Pace::Wait);
    check!(pacer.poll(ms(12)) == Pace::Send);
}

#[test]
fn a_host_applies_answers_records_records_and_relays_the_rest_of_the_board() {
    let rows = [
        (
            Downlink::Actuators(HilActuators {
                seq: 1,
                actuators: ActuatorCommand::default(),
            }),
            HilRoute::Answer,
        ),
        (
            Downlink::Record(record(ActuatorCommand::default())),
            HilRoute::Record,
        ),
        (Downlink::State(VehicleState::default()), HilRoute::Relay),
        (
            Downlink::Status("hello".try_into().expect("fits")),
            HilRoute::Relay,
        ),
        (
            Downlink::Diagnostics(DiagnosticsReply::Reboot(RebootReply::Accepted)),
            HilRoute::Relay,
        ),
    ];
    for (message, route) in rows {
        check!(route_from_board(&message) == route, "{message:?}");
    }
}

#[test]
fn a_host_relays_the_companion_but_drops_its_sensor_frames() {
    let rows = [
        (Uplink::Sensors(frame(1)), HilRoute::Drop),
        (Uplink::Control(Control::Arm(true)), HilRoute::Relay),
        (Uplink::Control(Control::Heartbeat), HilRoute::Relay),
        (Uplink::Param(ParamRequest::List), HilRoute::Relay),
        (Uplink::Autotune(AutotuneRequest::Start), HilRoute::Relay),
        (
            Uplink::Diagnostics(DiagnosticsRequest::Reboot {
                to_bootloader: false,
            }),
            HilRoute::Relay,
        ),
    ];
    for (message, route) in rows {
        check!(route_from_companion(&message) == route, "{message:?}");
    }
}
