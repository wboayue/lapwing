use std::time::Duration;

use approx::assert_relative_eq;
use assert2::check;
use lapwing::guidance::copter::CopterGuidanceConfig;
use lapwing::stabilizers::copter::CopterStabilizerConfig;
use lapwing_link::hil::{MAX_STEP_DT, MIN_STEP_DT};

use super::{FrameClock, copter_params};
use crate::recorder::ParamChange;

fn change(name: &str, default: f32, value: f32) -> ParamChange {
    ParamChange {
        name: name.to_owned(),
        default,
        value,
    }
}

#[test]
fn copter_params_name_only_what_the_airframe_changes() {
    struct Row {
        name: &'static str,
        guidance: CopterGuidanceConfig,
        stabilizer: CopterStabilizerConfig,
        expected: Vec<ParamChange>,
    }
    let guidance = CopterGuidanceConfig::default();
    let stabilizer = CopterStabilizerConfig::default();
    let rows = [
        Row {
            name: "core's defaults: nothing to send",
            guidance,
            stabilizer,
            expected: vec![],
        },
        Row {
            name: "a stabilizer gain",
            guidance,
            stabilizer: {
                let mut config = stabilizer;
                config.body_rate.roll_gains.p = 0.5;
                config
            },
            expected: vec![change(
                "STAB_RATE_RLL_P",
                stabilizer.body_rate.roll_gains.p,
                0.5,
            )],
        },
        Row {
            name: "a guidance value",
            guidance: {
                let mut config = guidance;
                config.altitude.hover_thrust = 0.453;
                config
            },
            stabilizer,
            expected: vec![change(
                "GUID_ALT_HOVER",
                guidance.altitude.hover_thrust,
                0.453,
            )],
        },
        Row {
            name: "both parts: guidance's first, each in index order",
            guidance: {
                let mut config = guidance;
                config.altitude.hover_thrust = 0.453;
                config
            },
            stabilizer: {
                let mut config = stabilizer;
                config.attitude.roll_gains.d = 0.1;
                config.body_rate.yaw_trim = 0.43;
                config
            },
            expected: vec![
                change("GUID_ALT_HOVER", guidance.altitude.hover_thrust, 0.453),
                change("STAB_RATE_TRIM_Z", stabilizer.body_rate.yaw_trim, 0.43),
                change("STAB_ATT_RLL_D", stabilizer.attitude.roll_gains.d, 0.1),
            ],
        },
    ];
    for row in rows {
        let changes = copter_params(row.guidance, row.stabilizer);
        check!(changes == row.expected, "{}", row.name);
    }
}

/// RealFlight's clock as #1009's runs read it: an `f32` 6.8 days up, in 62.5 ms steps.
const UPTIME_S: f64 = 590_000.0;

/// The step of an `f32` clock at [`UPTIME_S`], in s.
const CLOCK_STEP_S: f64 = 0.0625;

/// The host's 4 ms grid.
const PERIOD: Duration = Duration::from_millis(4);

/// Each `dt` `clock` tells for frames whose states were read `gaps_ms` apart on the host's
/// clock, the simulator running at `speed` against it.
fn frames(clock: &mut FrameClock, speed: f64, gaps_ms: &[f64]) -> Vec<Duration> {
    let mut host = Duration::ZERO;
    gaps_ms
        .iter()
        .map(|gap_ms| {
            host += Duration::from_secs_f64(gap_ms * 1e-3);
            let sim_time_s = (UPTIME_S + host.as_secs_f64() * speed) as f32;
            clock.dt(host, Some(sim_time_s))
        })
        .collect()
}

/// 4 ms frames for 12 s, then five bursts of 10 frames 17 ms apart, 3 s of 4 ms frames before
/// each: the late frames `lapwing-sim`'s `tests/hil_frame_time.rs` flies (#1009).
fn bursts() -> Vec<f64> {
    let burst = (0..750).map(|_| 4.0).chain((0..10).map(|_| 17.0));
    (0..3_000)
        .map(|_| 4.0)
        .chain(burst.cycle().take(5 * 760))
        .collect()
}

/// Each frame tells the time the simulator flew since the last state, so the frames add up to
/// it, however unevenly they come; at another speed, scaled by it once measured.
#[test]
fn a_frame_tells_the_time_the_simulator_flew() {
    // (name, the simulator's speed against the host's clock)
    let rows = [
        ("real time", 1.0),
        ("a little slow", 0.997),
        ("slowed by host load", 0.8),
    ];
    for (name, speed) in rows {
        let mut clock = FrameClock::new(PERIOD);
        let gaps_ms = bursts();
        let dts = frames(&mut clock, speed, &gaps_ms);

        // Once the speed's window is full (10 s of 4 ms frames), within a step of the
        // simulator's clock over the simulator time the window spans.
        let measured = 2_600;
        let within = CLOCK_STEP_S / (10.0 * speed);
        let told_s: f64 = dts[measured..].iter().map(Duration::as_secs_f64).sum();
        let flown_s: f64 = gaps_ms[measured..].iter().sum::<f64>() * 1e-3 * speed;
        assert_relative_eq!(told_s, flown_s, max_relative = within);

        // Each late frame its own time, not the grid's.
        for (gap_ms, dt) in gaps_ms.iter().zip(&dts).skip(measured) {
            let flown_ms = gap_ms * speed;
            let told_ms = dt.as_secs_f64() * 1e3;
            check!(
                (told_ms - flown_ms).abs() <= within * flown_ms,
                "{name}: told {told_ms} ms, flew {flown_ms} ms"
            );
        }
    }
}

/// With no simulator time (a vehicle at rest, a paused simulator) a frame tells the host's own
/// time; the first frame tells the clock's first `dt`; the board's bounds hold the rest.
#[test]
fn a_frame_without_simulator_time_tells_the_hosts_held_to_the_boards_bounds() {
    let ms = Duration::from_millis;
    // (name, gap before the frame, expected dt)
    let rows = [
        ("the host's grid", ms(4), ms(4)),
        ("a late read", ms(17), ms(17)),
        ("the same state again", ms(0), MIN_STEP_DT),
        (
            "a stall past the board's longest step",
            ms(250),
            MAX_STEP_DT,
        ),
    ];
    for (name, gap, expected) in rows {
        let mut clock = FrameClock::new(ms(5));
        check!(
            clock.dt(ms(1_000), None) == ms(5),
            "{name}: the first frame"
        );
        check!(clock.dt(ms(1_000) + gap, None) == expected, "{name}");
    }

    // A read stamped before the last (a host clock that stepped back) is no time passing.
    let mut clock = FrameClock::new(PERIOD);
    let _ = clock.dt(ms(1_000), None);
    check!(clock.dt(ms(990), None) == MIN_STEP_DT);
}

/// A frame with no new state (a lost answer, a failed exchange: the simulator time `None`)
/// keeps the speed measured: the next new state's frame tells all the time since the last at
/// that speed, not the host's time.
#[test]
fn a_frame_with_no_new_state_keeps_the_speed() {
    let mut clock = FrameClock::new(PERIOD);
    let gaps_ms = vec![4.0; 3_000];
    let _ = frames(&mut clock, 0.8, &gaps_ms);
    let last_read = Duration::from_millis(12_000);

    check!(clock.dt(last_read, None) == MIN_STEP_DT);
    let next_read = last_read + Duration::from_millis(17);
    let sim_time_s = (UPTIME_S + next_read.as_secs_f64() * 0.8) as f32;
    let told_ms = clock.dt(next_read, Some(sim_time_s)).as_secs_f64() * 1e3;
    let within = CLOCK_STEP_S / (10.0 * 0.8);
    check!((told_ms - 13.6).abs() <= within * 13.6, "told {told_ms} ms");
}
