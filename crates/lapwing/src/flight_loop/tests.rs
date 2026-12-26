use std::cell::RefCell;
use std::rc::Rc;
use std::time::Duration;

use crate::Vec3;
use assert2::check;

use super::*;
use crate::tuning::probe::test_buffer;
use crate::{
    Actuator, ActuatorCommand, AttitudeCommand, AttitudeSetpoint, Command, ControlInput,
    ControlOutput, FailsafeState, FlightMode, FlightModeReport, FlightRegime, Setpoint,
    StateSource,
};

/// Shared, ordered log of pipeline calls. Test-only; the loop itself never allocates.
type Log = Rc<RefCell<Vec<String>>>;

/// A state whose `heading` identifies which estimate produced it.
fn state_with_heading(heading: f32) -> VehicleState {
    VehicleState {
        heading_rad: heading,
        ..Default::default()
    }
}

/// Commands throttle 0.25, armed per `arms` (one entry per tick, the last one repeating).
struct RecordingCommander {
    log: Log,
    arms: Vec<bool>,
    ticks: usize,
}
impl Commander for RecordingCommander {
    fn next_command(&mut self, dt: f32, state: &VehicleState) -> Command {
        let arm = self.arms[self.ticks.min(self.arms.len() - 1)];
        self.ticks += 1;
        self.log.borrow_mut().push(format!(
            "command dt={dt} seen_heading={} arm={arm}",
            state.heading_rad
        ));
        Command::new(
            arm,
            ControlInput::Attitude(AttitudeCommand {
                throttle: 0.25,
                ..Default::default()
            }),
        )
    }
}

/// Returns heading 0 for the priming read, then 1, 2, … per tick.
struct RecordingVehicle {
    log: Log,
    state_reads: u32,
}
impl StateSource for RecordingVehicle {
    fn state(&mut self, dt: Duration) -> VehicleState {
        self.log
            .borrow_mut()
            .push(format!("state dt={}", dt.as_secs_f32()));
        let state = state_with_heading(self.state_reads as f32);
        self.state_reads += 1;
        state
    }
}
impl Actuator for RecordingVehicle {
    fn actuate(&mut self, command: &ActuatorCommand) {
        self.log
            .borrow_mut()
            .push(format!("actuate motor0={}", command.motors[0]));
    }
}

/// Doubles attitude-command throttle into setpoint thrust, so the logs tell the command, the
/// setpoint, and the control output apart.
struct RecordingGuidance {
    log: Log,
}
impl Guidance for RecordingGuidance {
    fn guide(
        &mut self,
        dt: f32,
        _regime: FlightRegime,
        input: &ControlInput,
        state: &VehicleState,
    ) -> Setpoint {
        let ControlInput::Attitude(attitude) = input else {
            unreachable!("RecordingCommander only emits attitude commands");
        };
        self.log.borrow_mut().push(format!(
            "guide dt={dt} throttle={} heading={}",
            attitude.throttle, state.heading_rad
        ));
        Setpoint::Attitude(AttitudeSetpoint {
            thrust: 2.0 * attitude.throttle,
            ..Default::default()
        })
    }

    fn prime(&mut self, state: &VehicleState) {
        self.log
            .borrow_mut()
            .push(format!("prime guidance heading={}", state.heading_rad));
    }
}

struct RecordingStabilizer {
    log: Log,
}
impl Stabilizer for RecordingStabilizer {
    fn stabilize(&mut self, dt: f32, setpoint: &Setpoint, state: &VehicleState) -> ControlOutput {
        let Setpoint::Attitude(attitude) = setpoint else {
            unreachable!("RecordingGuidance only emits attitude setpoints");
        };
        self.log.borrow_mut().push(format!(
            "stabilize dt={dt} thrust={} heading={}",
            attitude.thrust, state.heading_rad
        ));
        ControlOutput::new(attitude.thrust + 0.25, Vec3::zeros())
    }

    fn prime(&mut self, state: &VehicleState) {
        self.log
            .borrow_mut()
            .push(format!("prime stabilizer heading={}", state.heading_rad));
    }
}

/// Puts thrust on motor 0 so the actuator log shows the mixer output was forwarded.
struct RecordingMixer {
    log: Log,
}
impl Mixer for RecordingMixer {
    fn mix(&mut self, controls: &ControlOutput) -> ActuatorCommand {
        self.log
            .borrow_mut()
            .push(format!("mix thrust={}", controls.thrust));
        let mut command = ActuatorCommand::default();
        command.motors[0] = controls.thrust;
        command
    }
}

struct LogTelemetry {
    log: Log,
}
impl TelemetryPublisher for LogTelemetry {
    fn publish(&mut self, record: &TelemetryRecord) {
        self.log.borrow_mut().push(format!(
            "publish dt={} arm={} throttle={} setpoint_thrust={} setpoint_heading={} heading={} thrust={} motor0={}",
            record.dt.as_secs_f32(),
            record.command.arm,
            match record.command.input {
                ControlInput::Attitude(attitude) => attitude.throttle,
                _ => f32::NAN,
            },
            record.setpoint.thrust(),
            match record.setpoint {
                Setpoint::Attitude(attitude) => attitude.heading_rad,
                _ => f32::NAN,
            },
            record.state.heading_rad,
            record.control.thrust,
            record.actuators.motors[0]
        ));
    }
}

fn recording_loop(
    log: &Log,
) -> FlightLoop<
    RecordingCommander,
    RecordingVehicle,
    RecordingGuidance,
    RecordingStabilizer,
    RecordingMixer,
    LogTelemetry,
> {
    recording_loop_with_arms(log, &[true])
}

fn recording_loop_with_arms(
    log: &Log,
    arms: &[bool],
) -> FlightLoop<
    RecordingCommander,
    RecordingVehicle,
    RecordingGuidance,
    RecordingStabilizer,
    RecordingMixer,
    LogTelemetry,
> {
    FlightLoop::new(
        RecordingCommander {
            log: log.clone(),
            arms: arms.to_vec(),
            ticks: 0,
        },
        RecordingVehicle {
            log: log.clone(),
            state_reads: 0,
        },
        RecordingGuidance { log: log.clone() },
        RecordingStabilizer { log: log.clone() },
        RecordingMixer { log: log.clone() },
        LogTelemetry { log: log.clone() },
    )
}

#[test]
fn prime_reads_state_with_zero_dt_and_primes_guidance_then_stabilizer_from_it() {
    let log = Log::default();
    let mut flight_loop = recording_loop(&log);

    flight_loop.prime();

    check!(
        *log.borrow()
            == [
                "state dt=0",
                "prime guidance heading=0",
                "prime stabilizer heading=0",
            ]
    );
    check!(flight_loop.state().heading_rad == 0.0);
}

#[test]
fn new_does_not_touch_the_vehicle() {
    let log = Log::default();
    let _flight_loop = recording_loop(&log);

    check!(log.borrow().is_empty());
}

#[test]
fn step_runs_the_pipeline_in_order_and_publishes_the_tick() {
    let log = Log::default();
    let mut flight_loop = recording_loop(&log);
    flight_loop.prime();
    log.borrow_mut().clear();

    flight_loop.step(Duration::from_millis(4));

    check!(
        *log.borrow()
            == [
                // Commander sees the primed state (heading 0), not this tick's estimate.
                "command dt=0.004 seen_heading=0 arm=true",
                "state dt=0.004",
                // The first armed tick re-primes from the fresh estimate (heading 1)...
                "prime guidance heading=1",
                "prime stabilizer heading=1",
                // ...and guidance and stabilizer see it too.
                "guide dt=0.004 throttle=0.25 heading=1",
                "stabilize dt=0.004 thrust=0.5 heading=1",
                "mix thrust=0.75",
                "actuate motor0=0.75",
                "publish dt=0.004 arm=true throttle=0.25 setpoint_thrust=0.5 setpoint_heading=0 heading=1 thrust=0.75 motor0=0.75",
            ]
    );
    check!(flight_loop.state().heading_rad == 1.0);
}

#[test]
fn disarmed_tick_holds_the_motors_off_and_skips_guidance_stabilizer_and_mixer() {
    let log = Log::default();
    let mut flight_loop = recording_loop_with_arms(&log, &[false]);
    flight_loop.prime();
    log.borrow_mut().clear();

    flight_loop.step(Duration::from_millis(4));

    check!(
        *log.borrow()
            == [
                "command dt=0.004 seen_heading=0 arm=false",
                "state dt=0.004",
                "actuate motor0=0",
                // Neutral setpoint at the current heading, zero control.
                "publish dt=0.004 arm=false throttle=0.25 setpoint_thrust=0 setpoint_heading=1 heading=1 thrust=0 motor0=0",
            ]
    );
    // Flagged idle, so a setpoint read off the loop says the motors were held off.
    let idle_setpoint = AttitudeSetpoint {
        heading_rad: 1.0,
        idle: true,
        ..Default::default()
    };
    check!(*flight_loop.setpoint() == Setpoint::Attitude(idle_setpoint));
}

/// Guidance and the stabilizer are re-primed on each disarmed → armed edge, and only then.
#[test]
fn reprimes_on_each_arm_edge_only() {
    let cases: &[(&[bool], &[usize])] = &[
        // arms per tick, ticks (0-based) that prime
        (&[true, true, true], &[0]),
        (&[false, false, true, true], &[2]),
        (&[true, false, true], &[0, 2]),
        (&[false, false, false], &[]),
    ];
    for &(arms, primed_ticks) in cases {
        let log = Log::default();
        let mut flight_loop = recording_loop_with_arms(&log, arms);
        flight_loop.prime();

        let mut primed = Vec::new();
        for tick in 0..arms.len() {
            log.borrow_mut().clear();
            flight_loop.step(Duration::from_millis(4));
            let lines = log.borrow();
            let guidance = lines.iter().position(|l| l.starts_with("prime guidance"));
            let stabilizer = lines.iter().position(|l| l.starts_with("prime stabilizer"));
            check!(
                guidance.is_some() == stabilizer.is_some(),
                "arms {arms:?} tick {tick}"
            );
            if let (Some(g), Some(s)) = (guidance, stabilizer) {
                check!(g < s, "guidance primes before the stabilizer");
                primed.push(tick);
            }
        }
        check!(primed == primed_ticks, "arms {arms:?}");
    }
}

/// `armed()` reports the last tick's arm flag, false before the first tick.
#[test]
fn armed_follows_the_last_tick() {
    let arms = [false, true, true, false, true];
    let log = Log::default();
    let mut flight_loop = recording_loop_with_arms(&log, &arms);
    flight_loop.prime();
    check!(!flight_loop.armed());

    for (tick, &arm) in arms.iter().enumerate() {
        flight_loop.step(Duration::from_millis(4));
        check!(flight_loop.armed() == arm, "tick {tick}");
    }
}

#[test]
fn record_carries_the_measured_elapsed_time_and_the_loops_armed_state() {
    use crate::guidance::copter::{CopterGuidance, CopterGuidanceConfig};
    use crate::mixers::TableMixer;
    use crate::testing::{ConstantCommander, NullVehicle, RecordingTelemetry};

    const DT: Duration = Duration::from_millis(4);
    // (arm, measured time passed to `step_timed`, or `None` for `step`, recorded elapsed)
    let cases = [
        (true, None, DT),
        (false, None, DT),
        (
            true,
            Some(Duration::from_millis(40)),
            Duration::from_millis(40),
        ),
        (
            false,
            Some(Duration::from_millis(1)),
            Duration::from_millis(1),
        ),
    ];
    for (arm, measured, expected) in cases {
        let mut flight_loop = FlightLoop::new(
            ConstantCommander::new(Command::new(arm, ControlInput::default())),
            NullVehicle::new(),
            CopterGuidance::new(CopterGuidanceConfig::default()),
            Flagged(Saturation::default()),
            TableMixer::quad_x(),
            RecordingTelemetry::<1>::new(),
        );
        flight_loop.prime();
        match measured {
            Some(elapsed) => flight_loop.step_timed(DT, elapsed),
            None => flight_loop.step(DT),
        }

        let (.., telemetry) = flight_loop.into_parts();
        assert2::assert!(let Some(tick) = telemetry.iter().last());
        check!(tick.dt == DT, "{arm} {measured:?}");
        check!(tick.elapsed == expected, "{arm} {measured:?}");
        check!(tick.armed == arm, "{arm} {measured:?}");
    }
}

/// Each record numbers its tick and times its start from the first tick's: the first tick's
/// elapsed is ignored, each later tick's adds up, armed or not.
#[test]
fn record_numbers_each_tick_and_times_it_from_the_first() {
    use crate::guidance::copter::{CopterGuidance, CopterGuidanceConfig};
    use crate::mixers::TableMixer;
    use crate::testing::{ConstantCommander, NullVehicle, RecordingTelemetry};

    const DT: Duration = Duration::from_millis(4);
    let ms = Duration::from_millis;
    // (measured time passed to `step_timed`, or `None` for `step`; expected tick and time)
    let ticks = [
        (Some(ms(7)), 0, ms(0)),
        (Some(ms(40)), 1, ms(40)),
        (None, 2, ms(44)),
        (Some(ms(3)), 3, ms(47)),
    ];
    for arm in [false, true] {
        let mut flight_loop = FlightLoop::new(
            ConstantCommander::new(Command::new(arm, ControlInput::default())),
            NullVehicle::new(),
            CopterGuidance::new(CopterGuidanceConfig::default()),
            Flagged(Saturation::default()),
            TableMixer::quad_x(),
            RecordingTelemetry::<4>::new(),
        );
        flight_loop.prime();
        for (measured, ..) in ticks {
            match measured {
                Some(elapsed) => flight_loop.step_timed(DT, elapsed),
                None => flight_loop.step(DT),
            }
        }

        let (.., telemetry) = flight_loop.into_parts();
        let recorded: Vec<_> = telemetry
            .iter()
            .map(|tick| (tick.tick, tick.time))
            .collect();
        let expected: Vec<_> = ticks.iter().map(|&(_, tick, time)| (tick, time)).collect();
        check!(recorded == expected, "armed {arm}");
    }
}

/// The tick number wraps past `u32::MAX` and the time saturates at `Duration::MAX`, rather than
/// panicking in a long run.
#[test]
fn tick_wraps_and_time_saturates() {
    use crate::guidance::copter::{CopterGuidance, CopterGuidanceConfig};
    use crate::mixers::TableMixer;
    use crate::testing::{ConstantCommander, NullVehicle, RecordingTelemetry};

    let mut flight_loop = FlightLoop::new(
        ConstantCommander::new(Command::default()),
        NullVehicle::new(),
        CopterGuidance::new(CopterGuidanceConfig::default()),
        Flagged(Saturation::default()),
        TableMixer::quad_x(),
        RecordingTelemetry::<2>::new(),
    );
    flight_loop.prime();
    flight_loop.next_tick = u32::MAX;
    flight_loop.time = Some(Duration::MAX - Duration::from_millis(1));
    flight_loop.step(Duration::from_millis(4));
    flight_loop.step(Duration::from_millis(4));

    let (.., telemetry) = flight_loop.into_parts();
    let recorded: Vec<_> = telemetry
        .iter()
        .map(|tick| (tick.tick, tick.time))
        .collect();
    check!(recorded == [(u32::MAX, Duration::MAX), (0, Duration::MAX)]);
}

/// A copter loop on the null vehicle, primed and one tick in, with the stabilizer `S`.
fn tunable_loop<S: crate::Stabilizer>(
    stabilizer: S,
) -> FlightLoop<
    crate::testing::ConstantCommander,
    crate::testing::NullVehicle,
    crate::guidance::copter::CopterGuidance,
    S,
    crate::mixers::TableMixer<4>,
    (),
> {
    use crate::guidance::copter::{CopterGuidance, CopterGuidanceConfig};
    let mut flight_loop = FlightLoop::new(
        crate::testing::ConstantCommander::new(Command::armed(ControlInput::default())),
        crate::testing::NullVehicle::new(),
        CopterGuidance::new(CopterGuidanceConfig::default()),
        stabilizer,
        crate::mixers::TableMixer::quad_x(),
        (),
    );
    flight_loop.prime();
    flight_loop.step(Duration::from_millis(4));
    flight_loop
}

fn copter_stabilizer() -> crate::stabilizers::copter::CopterStabilizer {
    use crate::stabilizers::copter::{CopterStabilizer, CopterStabilizerConfig};
    CopterStabilizer::new(CopterStabilizerConfig::default())
}

/// The copter rate step, as a probe config.
const RATE_STEP: crate::tuning::ProbeConfig =
    crate::tuning::ProbeConfig::Step(crate::tuning::autotune::COPTER_RATE_STEP);

/// The probe calls reach a `Tunable` stabilizer between ticks: a probe started between ticks
/// runs on the next one, and stopping it returns its status.
#[test]
fn probe_calls_reach_the_stabilizer_between_ticks() {
    use crate::stabilizers::copter::TunedLoop;
    use crate::tuning::{ProbeStatus, Progress};

    let mut flight_loop = tunable_loop(copter_stabilizer());
    flight_loop.lend_probe_buffer(test_buffer());

    check!(flight_loop.start_probe(TunedLoop::YawRate, RATE_STEP) == Ok(()));
    // The step's first tick records where it starts; the second advances it.
    flight_loop.step(Duration::from_millis(4));
    flight_loop.step(Duration::from_millis(4));

    let running = Some((
        TunedLoop::YawRate,
        ProbeStatus::Running(Progress::Step { elapsed_s: 0.004 }),
    ));
    check!(flight_loop.probe() == running);
    check!(flight_loop.stop_probe() == running);
    check!(flight_loop.probe() == None);
}

/// No probe starts without a lent buffer; with one, the probe holds it while it runs and the
/// loop takes it back when it stops, so the next probe starts.
#[test]
fn a_probe_holds_the_lent_buffer_while_it_runs() {
    use crate::stabilizers::copter::TunedLoop;
    use crate::tuning::NoProbeBuffer;

    let mut flight_loop = tunable_loop(copter_stabilizer());
    check!(!flight_loop.probe_buffer_free());
    check!(flight_loop.start_probe(TunedLoop::RollRate, RATE_STEP) == Err(NoProbeBuffer));
    check!(flight_loop.probe::<TunedLoop>() == None);

    check!(flight_loop.lend_probe_buffer(test_buffer()).is_none());
    check!(flight_loop.probe_buffer_free());
    check!(flight_loop.start_probe(TunedLoop::RollRate, RATE_STEP) == Ok(()));
    check!(!flight_loop.probe_buffer_free());

    check!(flight_loop.stop_probe::<TunedLoop>().is_some());
    check!(flight_loop.probe_buffer_free());
    check!(flight_loop.start_probe(TunedLoop::PitchRate, RATE_STEP) == Ok(()));
    check!(
        flight_loop.probe::<TunedLoop>().map(|(target, _)| target) == Some(TunedLoop::PitchRate)
    );
}

/// Starting a probe while one runs on the same loops replaces it, with the same buffer.
#[test]
fn a_probe_on_the_same_loops_gives_its_buffer_to_the_next() {
    use crate::stabilizers::copter::TunedLoop;

    let mut flight_loop = tunable_loop(copter_stabilizer());
    flight_loop.lend_probe_buffer(test_buffer());
    check!(flight_loop.start_probe(TunedLoop::RollRate, RATE_STEP) == Ok(()));
    check!(flight_loop.start_probe(TunedLoop::YawRate, RATE_STEP) == Ok(()));
    check!(flight_loop.probe::<TunedLoop>().map(|(target, _)| target) == Some(TunedLoop::YawRate));
    check!(flight_loop.stop_probe::<TunedLoop>().is_some());
    check!(flight_loop.probe_buffer_free());
}

/// Lending again hands back the buffer lent before, if the loop held it.
#[test]
fn lending_again_returns_the_buffer_held() {
    let mut flight_loop = tunable_loop(copter_stabilizer());
    let first: *const ProbeBuffer = flight_loop
        .lend_probe_buffer(test_buffer())
        .map_or(core::ptr::null(), |buffer| buffer);
    check!(first.is_null());
    let lent = test_buffer();
    let lent_at: *const ProbeBuffer = lent;
    flight_loop.lend_probe_buffer(lent);
    let returned = flight_loop.lend_probe_buffer(test_buffer());
    check!(returned.map(|buffer| core::ptr::eq(buffer, lent_at)) == Some(true));
}

/// A buffer lent while a probe holds the loop's comes straight back, so stopping the probe
/// loses neither.
#[test]
fn lending_while_a_probe_holds_the_buffer_returns_the_new_one() {
    use crate::stabilizers::copter::TunedLoop;

    let mut flight_loop = tunable_loop(copter_stabilizer());
    let held = test_buffer();
    let held_at: *const ProbeBuffer = held;
    flight_loop.lend_probe_buffer(held);
    check!(flight_loop.start_probe(TunedLoop::RollRate, RATE_STEP) == Ok(()));

    let spare = test_buffer();
    let spare_at: *const ProbeBuffer = spare;
    let returned = flight_loop.lend_probe_buffer(spare);
    check!(returned.map(|buffer| core::ptr::eq(buffer, spare_at)) == Some(true));

    flight_loop.stop_probe::<TunedLoop>();
    let back = flight_loop.lend_probe_buffer(test_buffer());
    check!(back.map(|buffer| core::ptr::eq(buffer, held_at)) == Some(true));
}

/// A VTOL's hover probe holds the one buffer, so a plane probe can't start until it stops.
#[test]
fn a_probe_on_other_loops_holds_the_buffer() {
    use crate::stabilizers::copter::TunedLoop;
    use crate::stabilizers::plane::PlaneLoop;
    use crate::stabilizers::vtol::{TailsitterStabilizer, TailsitterStabilizerConfig};
    use crate::tuning::NoProbeBuffer;

    let mut flight_loop = tunable_loop(TailsitterStabilizer::new(
        TailsitterStabilizerConfig::default(),
    ));
    flight_loop.lend_probe_buffer(test_buffer());
    check!(flight_loop.start_probe(TunedLoop::RollRate, RATE_STEP) == Ok(()));
    check!(flight_loop.start_probe(PlaneLoop::Roll, RATE_STEP) == Err(NoProbeBuffer));

    check!(flight_loop.stop_probe::<TunedLoop>().is_some());
    check!(flight_loop.start_probe(PlaneLoop::Roll, RATE_STEP) == Ok(()));
}

/// Priming (a re-arm) ends the probe as interrupted, and stopping it still gives the buffer
/// back.
#[test]
fn priming_keeps_the_buffer_for_stop() {
    use crate::stabilizers::copter::TunedLoop;
    use crate::tuning::ProbeStatus;

    let mut flight_loop = tunable_loop(copter_stabilizer());
    flight_loop.lend_probe_buffer(test_buffer());
    check!(flight_loop.start_probe(TunedLoop::RollRate, RATE_STEP) == Ok(()));
    flight_loop.prime();

    let interrupted = Some((TunedLoop::RollRate, ProbeStatus::Interrupted));
    check!(flight_loop.probe() == interrupted);
    check!(flight_loop.stop_probe() == interrupted);
    check!(flight_loop.probe_buffer_free());
}

/// End to end with the copter pipeline: full throttle while disarmed leaves every motor at 0;
/// arming spins them.
#[test]
fn disarmed_copter_keeps_motors_off_at_full_throttle() {
    use crate::guidance::copter::{CopterGuidance, CopterGuidanceConfig};
    use crate::mixers::TableMixer;
    use crate::stabilizers::copter::{CopterStabilizer, CopterStabilizerConfig};
    use crate::testing::{ConstantCommander, NullVehicle};

    let full_throttle = ControlInput::Attitude(AttitudeCommand {
        throttle: 1.0,
        ..Default::default()
    });
    for (arm, spins) in [(false, false), (true, true)] {
        let mut flight_loop = FlightLoop::new(
            ConstantCommander::new(Command::new(arm, full_throttle)),
            NullVehicle::new(),
            CopterGuidance::new(CopterGuidanceConfig::default()),
            CopterStabilizer::new(CopterStabilizerConfig::default()),
            TableMixer::quad_x(),
            (),
        );
        flight_loop.prime();
        flight_loop.step(Duration::from_millis(4));

        let (_, vehicle, ..) = flight_loop.into_parts();
        assert2::assert!(let Some(actuators) = vehicle.last_actuation());
        check!(
            actuators.motors.iter().any(|&m| m > 0.0) == spins,
            "arm={arm}"
        );
    }
}

#[test]
fn commander_sees_previous_tick_state_across_steps() {
    let log = Log::default();
    let mut flight_loop = recording_loop(&log);
    flight_loop.prime();

    for _ in 0..3 {
        flight_loop.step(Duration::from_millis(4));
    }

    let seen: Vec<String> = log
        .borrow()
        .iter()
        .filter(|line| line.starts_with("command"))
        .cloned()
        .collect();
    check!(
        seen == [
            "command dt=0.004 seen_heading=0 arm=true",
            "command dt=0.004 seen_heading=1 arm=true",
            "command dt=0.004 seen_heading=2 arm=true",
        ]
    );
}

#[test]
fn telemetry_and_into_parts_return_the_components_with_their_state() {
    use crate::guidance::copter::{CopterGuidance, CopterGuidanceConfig};
    use crate::mixers::TableMixer;
    use crate::stabilizers::copter::{CopterStabilizer, CopterStabilizerConfig};
    use crate::testing::{ConstantCommander, NullVehicle, RecordingTelemetry};

    let mut flight_loop = FlightLoop::new(
        ConstantCommander::default(),
        NullVehicle::new(),
        CopterGuidance::new(CopterGuidanceConfig::default()),
        CopterStabilizer::new(CopterStabilizerConfig::default()),
        TableMixer::quad_x(),
        RecordingTelemetry::<8>::new(),
    );
    flight_loop.prime();
    flight_loop.step(Duration::from_millis(4));
    flight_loop.step(Duration::from_millis(4));
    check!(flight_loop.telemetry().total() == 2);

    let (_commander, vehicle, _guidance, _stabilizer, _mixer, telemetry) = flight_loop.into_parts();
    check!(vehicle.state_reads() == 3); // prime + 2 ticks
    check!(vehicle.actuations() == 2);
    check!(telemetry.total() == 2);
}

/// The config setters reach the composites in a running loop: a valid config applies, an
/// invalid one is rejected and the current one kept.
#[test]
fn config_setters_retune_the_composites_between_ticks() {
    use crate::guidance::copter::{CopterGuidance, CopterGuidanceConfig};
    use crate::mixers::TableMixer;
    use crate::stabilizers::copter::{CopterStabilizer, CopterStabilizerConfig};
    use crate::testing::{ConstantCommander, NullVehicle};

    let mut flight_loop = FlightLoop::new(
        ConstantCommander::new(Command::armed(ControlInput::default())),
        NullVehicle::new(),
        CopterGuidance::new(CopterGuidanceConfig::default()),
        CopterStabilizer::new(CopterStabilizerConfig::default()),
        TableMixer::quad_x(),
        (),
    );
    flight_loop.prime();
    flight_loop.step(Duration::from_millis(4));

    let mut guidance = *flight_loop.guidance().config();
    guidance.max_tilt_rad = 0.4;
    check!(flight_loop.set_guidance_config(guidance).is_ok());
    let mut stabilizer = *flight_loop.stabilizer().config();
    stabilizer.body_rate.roll_gains.p = 0.2;
    check!(flight_loop.set_stabilizer_config(stabilizer).is_ok());

    let mut bad_guidance = guidance;
    bad_guidance.max_tilt_rad = 0.0;
    check!(flight_loop.set_guidance_config(bad_guidance).is_err());
    let mut bad_stabilizer = stabilizer;
    bad_stabilizer.thrust_curve_exponent = -1.0;
    check!(flight_loop.set_stabilizer_config(bad_stabilizer).is_err());

    check!(*flight_loop.guidance().config() == guidance);
    check!(*flight_loop.stabilizer().config() == stabilizer);
    flight_loop.step(Duration::from_millis(4));
}

/// Reports fixed saturation flags from guidance, the stabilizer, or the mixer.
struct Flagged(Saturation);
impl Guidance for Flagged {
    fn guide(
        &mut self,
        _dt: f32,
        _regime: FlightRegime,
        _input: &ControlInput,
        _state: &VehicleState,
    ) -> Setpoint {
        Setpoint::Attitude(AttitudeSetpoint::default())
    }
    fn saturation(&self) -> Saturation {
        self.0
    }
}
impl Stabilizer for Flagged {
    fn stabilize(
        &mut self,
        _dt: f32,
        _setpoint: &Setpoint,
        _state: &VehicleState,
    ) -> ControlOutput {
        ControlOutput::default()
    }
    fn saturation(&self) -> Saturation {
        self.0
    }
}
impl Mixer for Flagged {
    fn mix(&mut self, _controls: &ControlOutput) -> ActuatorCommand {
        ActuatorCommand::default()
    }
    fn saturation(&self) -> Saturation {
        self.0
    }
}

/// The record carries the union of what guidance, the stabilizer, and the mixer report on an
/// armed tick, and no saturation on a disarmed one (none of them ran).
#[test]
fn record_merges_the_saturation_each_stage_reports() {
    use crate::testing::{ConstantCommander, NullVehicle, RecordingTelemetry};

    let guidance = Saturation {
        tilt: true,
        ..Default::default()
    };
    let stabilizer = Saturation {
        moments: [false, true, false],
        ..Default::default()
    };
    let mixer = Saturation {
        mixer_thrust: true,
        ..Default::default()
    };
    let merged = guidance.merge(stabilizer).merge(mixer);

    for (arm, expected) in [(true, merged), (false, Saturation::default())] {
        let mut flight_loop = FlightLoop::new(
            ConstantCommander::new(Command::new(arm, ControlInput::default())),
            NullVehicle::new(),
            Flagged(guidance),
            Flagged(stabilizer),
            Flagged(mixer),
            RecordingTelemetry::<1>::new(),
        );
        flight_loop.prime();
        flight_loop.step(Duration::from_millis(4));

        let (.., telemetry) = flight_loop.into_parts();
        assert2::assert!(let Some(tick) = telemetry.iter().last());
        check!(tick.saturation == expected, "arm={arm}");
    }
    check!(merged.tilt && merged.moments == [false, true, false] && merged.mixer_thrust);
    check!(!merged.thrust && !merged.mixer_moments);
}

/// Reports a fixed failsafe state, flying a disarmed default command.
struct ReportsFailsafe(Option<FailsafeState>);

impl Commander for ReportsFailsafe {
    fn next_command(&mut self, _dt: f32, _state: &VehicleState) -> Command {
        Command::default()
    }

    fn failsafe(&self) -> Option<FailsafeState> {
        self.0
    }
}

#[test]
fn record_carries_the_commanders_failsafe_state() {
    use crate::mixers::TableMixer;
    use crate::testing::{NullVehicle, RecordingTelemetry};

    for failsafe in [
        None,
        Some(FailsafeState::Primary),
        Some(FailsafeState::Fallback),
    ] {
        let mut flight_loop = FlightLoop::new(
            ReportsFailsafe(failsafe),
            NullVehicle::new(),
            Flagged(Saturation::default()),
            Flagged(Saturation::default()),
            TableMixer::quad_x(),
            RecordingTelemetry::<1>::new(),
        );
        flight_loop.prime();
        flight_loop.step(Duration::from_millis(4));

        let (.., telemetry) = flight_loop.into_parts();
        assert2::assert!(let Some(tick) = telemetry.iter().last());
        check!(tick.failsafe == failsafe, "{failsafe:?}");
    }
}

/// Reports a fixed crash state, flying a disarmed default command.
struct ReportsCrashed(bool);

impl Commander for ReportsCrashed {
    fn next_command(&mut self, _dt: f32, _state: &VehicleState) -> Command {
        Command::default()
    }

    fn crashed(&self) -> bool {
        self.0
    }
}

#[test]
fn record_carries_the_commanders_crash_disarm() {
    use crate::mixers::TableMixer;
    use crate::testing::{NullVehicle, RecordingTelemetry};

    for crashed in [false, true] {
        let mut flight_loop = FlightLoop::new(
            ReportsCrashed(crashed),
            NullVehicle::new(),
            Flagged(Saturation::default()),
            Flagged(Saturation::default()),
            TableMixer::quad_x(),
            RecordingTelemetry::<1>::new(),
        );
        flight_loop.prime();
        flight_loop.step(Duration::from_millis(4));

        let (.., telemetry) = flight_loop.into_parts();
        assert2::assert!(let Some(tick) = telemetry.iter().last());
        check!(tick.crashed == crashed);
    }
}

/// `limited_setpoint` is guidance's setpoint as the stabilizer flies it: an absolute roll of
/// 1.5 rad, which copter guidance passes through, at the stabilizer's 45° limit; a stabilizer
/// with no limits of its own gives it as guidance did.
#[test]
fn limited_setpoint_is_the_setpoint_at_the_stabilizers_limits() {
    use crate::guidance::copter::{CopterGuidance, CopterGuidanceConfig};
    use crate::mixers::TableMixer;
    use crate::stabilizers::copter::{CopterStabilizer, CopterStabilizerConfig};
    use crate::testing::{ConstantCommander, NullVehicle};

    let roll = Command::new(
        true,
        ControlInput::AbsoluteAttitude(crate::AbsoluteAttitudeCommand {
            roll_rad: 1.5,
            thrust: 0.5,
            ..Default::default()
        }),
    );
    let limit_rad = CopterStabilizerConfig::default().attitude.max_angles_rad.x;
    let mut flight_loop = FlightLoop::new(
        ConstantCommander::new(roll),
        NullVehicle::new(),
        CopterGuidance::new(CopterGuidanceConfig::default()),
        CopterStabilizer::new(CopterStabilizerConfig::default()),
        TableMixer::quad_x(),
        (),
    );
    flight_loop.prime();
    flight_loop.step(Duration::from_millis(4));
    assert2::assert!(let Setpoint::Attitude(asked) = *flight_loop.setpoint());
    check!(asked.roll_rad == 1.5);
    assert2::assert!(let Setpoint::Attitude(flown) = flight_loop.limited_setpoint());
    check!(flown.roll_rad == limit_rad);

    let mut unlimited = FlightLoop::new(
        ConstantCommander::new(roll),
        NullVehicle::new(),
        CopterGuidance::new(CopterGuidanceConfig::default()),
        Flagged(Saturation::default()),
        TableMixer::quad_x(),
        (),
    );
    unlimited.prime();
    unlimited.step(Duration::from_millis(4));
    check!(unlimited.limited_setpoint() == *unlimited.setpoint());
}

/// Records the regime each `guide` call is asked for, and reports a fixed flight mode.
struct RegimeGuidance {
    requested: Option<FlightRegime>,
    report: Option<FlightModeReport>,
}
impl Guidance for RegimeGuidance {
    fn guide(
        &mut self,
        _dt: f32,
        regime: FlightRegime,
        _input: &ControlInput,
        _state: &VehicleState,
    ) -> Setpoint {
        self.requested = Some(regime);
        Setpoint::Attitude(AttitudeSetpoint::default())
    }
    fn flight_mode(&self) -> Option<FlightModeReport> {
        self.report
    }
}

/// Guidance gets the command's regime on armed ticks; the record carries guidance's flight
/// mode, or the copter-only report for a guidance that has none or didn't run (disarmed).
#[test]
fn guidance_gets_the_requested_regime_and_the_record_its_flight_mode() {
    use crate::mixers::TableMixer;
    use crate::testing::{ConstantCommander, NullVehicle, RecordingTelemetry};

    let to_plane = FlightModeReport {
        mode: FlightMode::ToPlane,
        refusal: None,
    };
    // (arm, requested, guidance's report, regime guidance saw, recorded flight mode)
    let cases = [
        (
            true,
            FlightRegime::Copter,
            None,
            Some(FlightRegime::Copter),
            FlightModeReport::default(),
        ),
        (
            true,
            FlightRegime::Plane,
            None,
            Some(FlightRegime::Plane),
            FlightModeReport::copter_only(FlightRegime::Plane),
        ),
        (
            true,
            FlightRegime::Plane,
            Some(to_plane),
            Some(FlightRegime::Plane),
            to_plane,
        ),
        (
            false,
            FlightRegime::Plane,
            None,
            None,
            FlightModeReport::copter_only(FlightRegime::Plane),
        ),
        (
            false,
            FlightRegime::Plane,
            Some(to_plane),
            None,
            FlightModeReport::copter_only(FlightRegime::Plane),
        ),
    ];

    for (arm, requested, report, seen, expected) in cases {
        let command = Command::new(arm, ControlInput::default()).with_regime(requested);
        let mut flight_loop = FlightLoop::new(
            ConstantCommander::new(command),
            NullVehicle::new(),
            RegimeGuidance {
                requested: None,
                report,
            },
            Flagged(Saturation::default()),
            TableMixer::quad_x(),
            RecordingTelemetry::<1>::new(),
        );
        flight_loop.prime();
        flight_loop.step(Duration::from_millis(4));

        let (_, _, guidance, .., telemetry) = flight_loop.into_parts();
        assert2::assert!(let Some(tick) = telemetry.iter().last());
        check!(guidance.requested == seen, "{arm} {requested:?} {report:?}");
        check!(
            tick.flight_mode == expected,
            "{arm} {requested:?} {report:?}"
        );
    }
}

/// An armed tick records guidance's ground reading; a disarmed one, where guidance doesn't
/// run, records none, even after an armed tick that read the ground.
#[test]
fn record_carries_guidances_ground_reading_while_armed() {
    use crate::guidance::copter::{CopterGuidance, CopterGuidanceConfig};
    use crate::mixers::TableMixer;
    use crate::testing::{NullVehicle, RecordingTelemetry};

    /// Arms on each tick as `arms` says, flying `input`.
    struct Arms {
        arms: Vec<bool>,
        input: ControlInput,
    }
    impl Commander for Arms {
        fn next_command(&mut self, _dt: f32, _state: &VehicleState) -> Command {
            Command::new(self.arms.remove(0), self.input)
        }
    }

    let waypoint = ControlInput::Waypoint(Default::default());
    // (arm on each tick, input, recorded ground reading on the last): on the ground at the
    // origin.
    let cases = [
        (vec![true], waypoint, Some(true)),
        (vec![true], ControlInput::default(), None),
        (vec![true, false], waypoint, None),
    ];
    for (arms, input, expected) in cases {
        let ticks = arms.len();
        let mut flight_loop = FlightLoop::new(
            Arms {
                arms: arms.clone(),
                input,
            },
            NullVehicle::new(),
            CopterGuidance::new(CopterGuidanceConfig::default()),
            Flagged(Saturation::default()),
            TableMixer::quad_x(),
            RecordingTelemetry::<1>::new(),
        );
        flight_loop.prime();
        for _ in 0..ticks {
            flight_loop.step(Duration::from_millis(4));
        }

        let (.., telemetry) = flight_loop.into_parts();
        assert2::assert!(let Some(tick) = telemetry.iter().last());
        check!(tick.landed == expected, "{arms:?} {input:?}");
    }
}

/// The place of a commander or vehicle without params: nothing to name, read, or write.
#[test]
fn an_empty_part_serves_no_params() {
    let mut empty = NoParams;
    check!(empty.param_count() == 0);
    check!(empty.param_name(0) == None);
    check!(empty.param_at(0) == None);
    check!(empty.set_param_at(0, 1.0) == Err(ParamError::Unknown));
}
