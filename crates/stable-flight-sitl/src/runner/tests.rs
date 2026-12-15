use std::thread;
use std::time::{Duration, Instant};

use assert2::check;
use stable_flight::guidance::copter::{CopterGuidance, CopterGuidanceConfig};
use stable_flight::mixers::TableMixer;
use stable_flight::params::Params;
use stable_flight::stabilizers::copter::{CopterStabilizer, CopterStabilizerConfig};
use stable_flight::testing::{ConstantCommander, NullVehicle, RecordingTelemetry};
use stable_flight::{
    Actuator, ActuatorCommand, AttitudeCommand, Command, ControlInput, FlightLoop, StateSource,
    VehicleState,
};

use super::*;

type TestLoop = FlightLoop<
    ConstantCommander,
    NullVehicle,
    CopterGuidance,
    CopterStabilizer,
    TableMixer<4>,
    RecordingTelemetry<1>,
>;

/// A hovering quad on a still vehicle: real guidance, stabilizer, and mixer, core test doubles
/// elsewhere.
fn hover_loop() -> TestLoop {
    FlightLoop::new(
        ConstantCommander::new(Command::armed(ControlInput::Attitude(AttitudeCommand {
            throttle: 0.5,
            ..Default::default()
        }))),
        NullVehicle::new(),
        CopterGuidance::new(CopterGuidanceConfig::default()),
        CopterStabilizer::new(CopterStabilizerConfig::default()),
        TableMixer::quad_x(),
        RecordingTelemetry::<1>::new(),
    )
}

#[test]
fn rejects_non_positive_or_non_finite_frequencies() {
    // Non-positive, non-finite, too slow to fit a Duration, too fast for a non-zero period.
    for hz in [0.0, -50.0, f64::NAN, f64::INFINITY, 1e-30, 1e10] {
        assert2::assert!(let Err(InvalidFrequency(reported)) = RealTimeRunner::new(hz));
        check!(reported.to_bits() == hz.to_bits(), "frequency {hz}");
    }
}

#[test]
fn period_is_the_reciprocal_of_frequency() {
    // (frequency Hz, expected period)
    let cases = [
        (250.0, Duration::from_millis(4)),
        (1000.0, Duration::from_millis(1)),
        (50.0, Duration::from_millis(20)),
        (300.0, Duration::from_nanos(3_333_333)),
    ];
    for (hz, expected) in cases {
        assert2::assert!(let Ok(runner) = RealTimeRunner::new(hz));
        check!(runner.period() == expected, "frequency {hz}");
    }
}

#[test]
fn already_set_signal_primes_but_runs_no_ticks() {
    let mut flight_loop = hover_loop();
    let shutdown = ShutdownSignal::new();
    shutdown.trigger();

    let stats = RealTimeRunner::new(250.0)
        .expect("valid frequency")
        .run(&mut flight_loop, &shutdown);

    check!(stats.ticks == 0);
    check!(stats.average_hz().is_none());
    let (_, vehicle, _, _, _, telemetry) = flight_loop.into_parts();
    check!(vehicle.state_reads() == 1); // the priming read only
    check!(telemetry.total() == 0); // nothing published
}

#[test]
fn runs_until_signalled_and_steps_with_the_nominal_period() {
    let mut flight_loop = hover_loop();
    let shutdown = ShutdownSignal::new();
    let trigger = shutdown.clone();
    let stopper = thread::spawn(move || {
        thread::sleep(Duration::from_millis(30));
        trigger.trigger();
    });

    let stats = RealTimeRunner::new(1000.0)
        .expect("valid frequency")
        .run(&mut flight_loop, &shutdown);
    stopper.join().expect("stopper thread");

    check!(stats.ticks > 0);
    check!(stats.average_hz().is_some());
    let (_, vehicle, _, _, _, telemetry) = flight_loop.into_parts();
    check!(vehicle.state_reads() == stats.ticks + 1); // priming + one per tick
    check!(vehicle.actuations() == stats.ticks);
    check!(telemetry.total() == stats.ticks);
    check!(telemetry.last().map(|tick| tick.dt) == Some(Duration::from_millis(1)));
}

/// Each tick records the measured time since the previous step started: the nominal period
/// on the first, and a stall's time on the tick after it.
#[test]
fn records_the_measured_time_since_the_previous_step() {
    const STALL: Duration = Duration::from_millis(30);
    let (commander, vehicle, guidance, stabilizer, mixer, _) = hover_loop().into_parts();
    let mut flight_loop = FlightLoop::new(
        commander,
        vehicle,
        guidance,
        stabilizer,
        mixer,
        RecordingTelemetry::<8>::new(),
    );
    let shutdown = ShutdownSignal::new();
    let trigger = shutdown.clone();
    let mut hooks = 0u64;
    let start = Instant::now();

    let runner = RealTimeRunner::new(1000.0).expect("valid frequency");
    runner.run_with(&mut flight_loop, &shutdown, |_, _| {
        hooks += 1;
        if hooks == 3 {
            thread::sleep(STALL); // before the third step
        }
        if hooks == 5 {
            trigger.trigger();
        }
    });
    let wall = start.elapsed();

    let (.., telemetry) = flight_loop.into_parts();
    let elapsed: Vec<Duration> = telemetry.iter().map(|tick| tick.elapsed).collect();
    check!(elapsed.len() == 5);
    check!(elapsed[0] == runner.period());
    check!(elapsed[2] >= STALL, "{elapsed:?}");
    check!(elapsed[1..].iter().all(|e| !e.is_zero()), "{elapsed:?}");
    check!(elapsed[1..].iter().sum::<Duration>() <= wall, "{elapsed:?}");
}

#[test]
fn before_step_runs_once_before_each_tick_and_can_write_params() {
    let mut flight_loop = hover_loop();
    let shutdown = ShutdownSignal::new();
    let trigger = shutdown.clone();
    let mut hooks = 0u64;

    let stats = RealTimeRunner::new(1000.0)
        .expect("valid frequency")
        .run_with(&mut flight_loop, &shutdown, |flight_loop, stats| {
            check!(stats.ticks == hooks);
            hooks += 1;
            flight_loop
                .set_param("STAB_RATE_RLL_P", 0.01 * hooks as f32)
                .expect("valid value");
            if hooks == 5 {
                trigger.trigger(); // this tick still runs; the next doesn't
            }
        });

    check!(stats.ticks == 5);
    check!(hooks == stats.ticks);
    check!(flight_loop.param("STAB_RATE_RLL_P") == Some(0.01 * 5.0));
}

/// Under `run_on_sim_clock`, each tick's `dt` follows the simulator's clock: on a host that
/// ticks the loop 1.3 times slower than the simulator runs (192 Hz under 250 Hz on RealFlight,
/// whose clock follows the wall's, #874), the `dt`s cover the simulator's time once the clock
/// has half a second of ticks. `run_with`'s `dt`s are the period, and so are those of a tick
/// with no simulator time.
#[test]
fn follows_the_simulator_clock() {
    // At 1000 Hz, each tick 1.3 ms of simulator time from 100 s; 600 ticks, about 0.6 s.
    const SIM_STEP_S: f64 = 0.0013;
    let (ticks_to_run, sim_start_s) = (600_u64, 100.0_f64);
    let mut flight_loop = hover_loop();
    let shutdown = ShutdownSignal::new();
    let trigger = shutdown.clone();
    let mut reads = 0_u64;
    let (mut held, mut late) = (None, None);

    let runner = RealTimeRunner::new(1000.0).expect("valid frequency");
    let stats = runner.run_on_sim_clock(
        &mut flight_loop,
        &shutdown,
        |_| {
            reads += 1;
            Some((sim_start_s + SIM_STEP_S * (reads - 1) as f64) as f32)
        },
        |_, stats| {
            // Under half a second of ticks, the clock holds 1; past it, the window is filled.
            if stats.ticks == 400 {
                held = Some(stats.loop_time);
            }
            if stats.ticks == 520 {
                late = Some(stats.loop_time);
            }
            if stats.ticks + 1 == ticks_to_run {
                trigger.trigger();
            }
        },
    );

    check!(stats.ticks == ticks_to_run);
    check!(held == Some(Duration::from_millis(400)));
    let late = late.expect("ran past 520 ticks");
    let late_loop_s = (stats.loop_time - late).as_secs_f64();
    let late_sim_s = SIM_STEP_S * (ticks_to_run - 520) as f64;
    check!(
        (late_loop_s / late_sim_s - 1.0).abs() < 0.01,
        "loop {late_loop_s} s over {late_sim_s} s of simulator time"
    );

    let ms = Duration::from_millis;
    for sim_time_s in [None, Some(f32::NAN)] {
        let mut flight_loop = hover_loop();
        let shutdown = ShutdownSignal::new();
        let trigger = shutdown.clone();
        let stats = runner.run_on_sim_clock(
            &mut flight_loop,
            &shutdown,
            |_| sim_time_s,
            |_, stats| {
                if stats.ticks == 2 {
                    trigger.trigger();
                }
            },
        );
        check!(stats.loop_time == ms(3));
    }

    let mut flight_loop = hover_loop();
    let shutdown = ShutdownSignal::new();
    let trigger = shutdown.clone();
    let stats = runner.run_with(&mut flight_loop, &shutdown, |_, stats| {
        if stats.ticks == 2 {
            trigger.trigger();
        }
    });
    check!(stats.loop_time == ms(3));
}

/// A scale that isn't positive and finite, or whose `dt` isn't a non-zero `Duration`, gives
/// the period: `FlightLoop` needs `dt > 0`.
#[test]
fn scaled_dt_falls_back_to_the_period() {
    let period = Duration::from_millis(4);
    // (scale, expected dt)
    let rows = [
        (1.0, period),
        (1.116, Duration::from_micros(4464)),
        (0.0, period),
        (-1.0, period),
        (f64::NAN, period),
        (f64::INFINITY, period),
        (f64::NEG_INFINITY, period),
        (1e-30, period),
        (1e300, period),
    ];
    for (scale, expected) in rows {
        check!(scaled(period, scale) == expected, "scale {scale}");
    }
}

#[test]
fn already_set_signal_never_calls_before_step() {
    let mut flight_loop = hover_loop();
    let shutdown = ShutdownSignal::new();
    shutdown.trigger();
    let mut hooks = 0;

    RealTimeRunner::new(250.0)
        .expect("valid frequency")
        .run_with(&mut flight_loop, &shutdown, |_, _| hooks += 1);

    check!(hooks == 0);
}

#[test]
fn advance_catches_up_short_lag_and_resyncs_after_a_stall() {
    let period = Duration::from_millis(4);
    let max_lag = Duration::from_millis(100);
    // (lag past the advanced deadline, ticks skipped, deadline resynced to now)
    let cases = [
        (Duration::ZERO, 0, false),                 // on time
        (Duration::from_millis(2), 0, false),       // under a period
        (Duration::from_millis(20), 0, false),      // simulator jitter: caught up
        (Duration::from_millis(100), 0, false),     // exactly max_lag: caught up
        (Duration::from_micros(100_001), 25, true), // just over max_lag
        (Duration::from_millis(250), 62, true),     // a reconnect timeout
        (Duration::from_secs(60), 15_000, true),    // a long outage
    ];
    for (lag, expected_skipped, resynced) in cases {
        let start = Instant::now();
        let mut next_deadline = start;
        let now = start + period + lag;

        let skipped = advance(&mut next_deadline, now, period, max_lag);

        check!(skipped == expected_skipped, "lag {lag:?}");
        let expected_deadline = if resynced { now } else { start + period };
        check!(next_deadline == expected_deadline, "lag {lag:?}");
    }
}

#[test]
fn advance_never_skips_when_ahead_of_schedule() {
    let period = Duration::from_millis(4);
    let start = Instant::now();
    let mut next_deadline = start;

    check!(advance(&mut next_deadline, start, period, MAX_LAG) == 0);
    check!(next_deadline == start + period);
}

#[test]
fn resyncs_after_a_stall_instead_of_replaying_missed_ticks() {
    const STALL: Duration = Duration::from_millis(150);
    const TICKS_AFTER_STALL: u64 = 20;
    let mut flight_loop = hover_loop();
    let shutdown = ShutdownSignal::new();
    let trigger = shutdown.clone();
    let mut hooks = 0u64;

    let runner = RealTimeRunner::new(1000.0).expect("valid frequency");
    let mut seen_after_stall = 0;
    let stats = runner.run_with(&mut flight_loop, &shutdown, |_, stats| {
        hooks += 1;
        if hooks == 2 {
            thread::sleep(STALL);
        }
        if hooks == 3 {
            seen_after_stall = stats.skipped_ticks;
        }
        if hooks == 2 + TICKS_AFTER_STALL {
            trigger.trigger();
        }
    });

    check!(stats.ticks == 2 + TICKS_AFTER_STALL);
    check!(stats.overruns >= 1);
    check!(stats.skipped_ticks >= 140);
    // The hook sees the stall on the next tick.
    check!(seen_after_stall == stats.skipped_ticks);
    // Replayed ticks would run back-to-back right after the stall; resynced ones are paced.
    let paced = runner.period() * (TICKS_AFTER_STALL as u32 - 1);
    check!(stats.elapsed >= STALL + paced);
}

/// A vehicle whose state read on tick `slow_tick` (counting the prime as 0) takes `hold`: one
/// slow simulator round trip.
struct SlowRead {
    reads: u64,
    slow_tick: u64,
    hold: Duration,
}

impl StateSource for SlowRead {
    fn state(&mut self, _dt: Duration) -> VehicleState {
        if self.reads == self.slow_tick {
            thread::sleep(self.hold);
        }
        self.reads += 1;
        VehicleState::default()
    }
}

impl Actuator for SlowRead {
    fn actuate(&mut self, _command: &ActuatorCommand) {}
}

/// One 15 ms step in a 250 Hz loop is its longest and runs long; the hook sees it on the next
/// tick, and the time in the hook isn't counted.
#[test]
fn times_the_longest_step_and_counts_the_long_ones() {
    const HOLD: Duration = Duration::from_millis(15);
    const SLOW_TICK: u64 = 5;
    let mut flight_loop = FlightLoop::new(
        ConstantCommander::default(),
        SlowRead {
            reads: 0,
            slow_tick: SLOW_TICK,
            hold: HOLD,
        },
        CopterGuidance::new(CopterGuidanceConfig::default()),
        CopterStabilizer::new(CopterStabilizerConfig::default()),
        TableMixer::quad_x(),
        RecordingTelemetry::<1>::new(),
    );
    let shutdown = ShutdownSignal::new();
    let trigger = shutdown.clone();
    let mut seen = Vec::new();

    let stats = RealTimeRunner::new(250.0)
        .expect("valid frequency")
        .run_with(&mut flight_loop, &shutdown, |_, stats| {
            seen.push((stats.max_step, stats.long_steps));
            // A long hook: not a step.
            if stats.ticks == 1 {
                thread::sleep(HOLD * 2);
            }
            if stats.ticks == 10 {
                trigger.trigger();
            }
        });

    // Tick 5's read is the 5th step (the prime read 0); the hook before the 6th sees it.
    let (before, _) = seen[SLOW_TICK as usize - 1];
    let (after, long_after) = seen[SLOW_TICK as usize];
    check!(before < HOLD, "the hook's own sleep isn't a step");
    check!(after >= HOLD);
    check!(long_after >= 1);
    check!(stats.max_step >= HOLD);
    check!(stats.long_steps >= 1);
}

/// A 20 ms hold puts the loop two ticks behind, well inside the lag it replays, so the ticks
/// after it run short and nothing is skipped. The hold comes after a warmup and only the ticks
/// from it on are checked: under coverage the first run of each line traps to the tracer, so
/// the first ticks run long on their own. At 100 Hz each replayed tick has 10 ms to run.
#[test]
fn catches_up_jitter_below_max_lag() {
    const JITTER: Duration = Duration::from_millis(20);
    const WARMUP_TICKS: u64 = 20;
    const TICKS_AFTER_JITTER: u64 = 40;
    let mut flight_loop = hover_loop();
    let shutdown = ShutdownSignal::new();
    let trigger = shutdown.clone();
    let mut hooks = 0u64;
    let mut overruns_before = 0;
    let mut skipped_before = 0;

    let stats = RealTimeRunner::new(100.0)
        .expect("valid frequency")
        .run_with(&mut flight_loop, &shutdown, |_, stats| {
            hooks += 1;
            if hooks == WARMUP_TICKS {
                overruns_before = stats.overruns;
                skipped_before = stats.skipped_ticks;
                thread::sleep(JITTER);
            }
            if hooks == WARMUP_TICKS + TICKS_AFTER_JITTER {
                trigger.trigger();
            }
        });

    check!(stats.overruns == overruns_before);
    check!(stats.skipped_ticks == skipped_before);
}

/// A hook that holds each tick 8 ms halves a 250 Hz loop: once the rate window fills the runner
/// reports the host slow, and once the hook stops holding it keeps time again.
#[test]
fn reports_the_host_slow_while_ticks_run_long() {
    const HELD_TICKS: u64 = 200;
    const FREE_TICKS: u64 = 200;
    let mut flight_loop = hover_loop();
    let shutdown = ShutdownSignal::new();
    let trigger = shutdown.clone();
    let mut verdicts = Vec::new();

    let stats = RealTimeRunner::new(250.0)
        .expect("valid frequency")
        .run_with(&mut flight_loop, &shutdown, |_, stats| {
            verdicts.push(stats.host_slow);
            if stats.ticks < HELD_TICKS {
                thread::sleep(Duration::from_millis(8));
            }
            if stats.ticks + 1 == HELD_TICKS + FREE_TICKS {
                trigger.trigger();
            }
        });

    check!(!verdicts[0], "the window not yet full");
    check!(
        verdicts[HELD_TICKS as usize],
        "slow after 200 ticks at about 120 Hz"
    );
    check!(!stats.host_slow, "keeping time after 200 ticks at 250 Hz");
    // Slow from when the window fills (0.5 s of ticks) until it holds 240 Hz again, at least
    // the rest of the 1.6 s of held ticks.
    check!(stats.slow_stretches == 1);
    check!(stats.slow_time > Duration::from_millis(500));
}

/// The summary of a run with a 150 ms stall, written beside a recording and read back by key:
/// the keys are the contract a screen reads.
#[test]
fn summary_reads_back_a_stall() {
    const STALL: Duration = Duration::from_millis(150);
    const TICKS: u64 = 22;
    let mut flight_loop = hover_loop();
    let shutdown = ShutdownSignal::new();
    let trigger = shutdown.clone();
    let mut hooks = 0u64;
    let runner = RealTimeRunner::new(1000.0).expect("valid frequency");
    let stats = runner.run_with(&mut flight_loop, &shutdown, |_, _| {
        hooks += 1;
        if hooks == 2 {
            thread::sleep(STALL);
        }
        if hooks == TICKS {
            trigger.trigger();
        }
    });
    let dir = std::env::temp_dir().join(format!("runner-summary-{}", std::process::id()));
    std::fs::create_dir_all(&dir).expect("dir created");

    let path = runner
        .summary(&stats)
        .write_beside(Some(dir.join("run.csv")))
        .expect("summary written");

    let text = std::fs::read_to_string(&path).expect("file readable");
    std::fs::remove_dir_all(&dir).expect("dir removed");
    let json: serde_json::Value = serde_json::from_str(&text).expect("parses");
    check!(json["ticks"] == TICKS);
    check!(json["nominal_hz"] == 1000.0);
    check!(json["overruns"].as_u64() >= Some(1));
    check!(json["skipped_ticks"].as_u64() >= Some(140));
    check!(json["elapsed_s"].as_f64() >= Some(0.15));
    check!(json["elapsed_s"].as_f64() < Some(10.0), "seconds, not ms");
    let average_hz = json["average_hz"].as_f64().expect("a rate");
    check!(
        average_hz < 1000.0 * TICKS as f64 / 150.0,
        "the stall counts"
    );
    check!(json["slow_stretches"].as_u64().is_some());
    check!(json["slow_s"].as_f64().is_some());
}

/// The build stamp is a commit, maybe with a hash of uncommitted changes, or `unknown`.
#[test]
fn names_the_build() {
    let hex =
        |text: &str, len: usize| text.len() == len && text.chars().all(|c| c.is_ascii_hexdigit());
    let build = crate::BUILD;
    let well_formed = match build.split_once("-dirty.") {
        _ if build == "unknown" => true,
        Some((commit, diff)) => hex(commit, 10) && hex(diff, 8),
        None => hex(build, 10),
    };
    check!(well_formed, "{build}");
}
