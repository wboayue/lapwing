use approx::assert_relative_eq;
use assert2::check;

use super::*;

/// The loop's nominal period at 250 Hz, s.
const PERIOD_S: f64 = 0.004;

/// `count` ticks from loop time `loop_start_s`, each `PERIOD_S` of loop time and `ratio` ×
/// `PERIOD_S` of simulator time, from `sim_start_s`.
fn feed(clock: &mut SimClock, loop_start_s: f64, sim_start_s: f32, ratio: f32, count: u32) {
    for i in 0..count {
        let loop_s = PERIOD_S * f64::from(i);
        let sim_s = sim_start_s + ratio * loop_s as f32;
        clock.observe(Some(sim_s), loop_start_s + loop_s);
    }
}

/// Over a full window, the ratio is the simulator's time over the loop's, within its bounds.
#[test]
fn reads_simulator_seconds_per_loop_second() {
    // (simulator seconds per loop second, expected)
    let rows = [
        (1.0, 1.0),
        (1.116, 1.116),
        (1.3, 1.3),
        (0.9, 0.9),
        (4.2, 4.2),
        (6.0, MAX_RATIO),
        (0.2, MIN_RATIO),
    ];
    for (rate, expected) in rows {
        let mut clock = SimClock::new();
        feed(&mut clock, 0.0, 1000.0, rate, 400);
        assert_relative_eq!(clock.ratio(), expected, max_relative = 1e-3);
    }
}

/// Uneven simulator steps average out over the window: RealFlight's steps spread from 0 to
/// several ticks' worth (#874). Every fourth tick here carries three ticks' worth of simulator
/// time at 1.3, the rest a third of a tick's.
#[test]
fn averages_uneven_simulator_steps() {
    let mut clock = SimClock::new();
    let mut sim_s = 1000.0_f32;
    for i in 0..400 {
        let step_ticks = if i % 4 == 3 { 3.0 } else { 1.0 / 3.0 };
        sim_s += 1.3 * step_ticks * PERIOD_S as f32;
        clock.observe(Some(sim_s), PERIOD_S * f64::from(i));
    }
    assert_relative_eq!(clock.ratio(), 1.3, max_relative = 0.02);
}

/// Only the last second of loop time counts: a change of pace shows fully a second later;
/// a reading exactly a second old still counts.
#[test]
fn forgets_readings_older_than_the_window() {
    let mut clock = SimClock::new();
    feed(&mut clock, 0.0, 1000.0, 1.0, 400);
    feed(&mut clock, 1.6, 1001.6, 1.3, 260);
    assert_relative_eq!(clock.ratio(), 1.3, max_relative = 1e-3);

    let mut clock = SimClock::new();
    clock.observe(Some(1000.0), 0.0);
    clock.observe(Some(1000.9), WINDOW_S);
    assert_relative_eq!(clock.ratio(), 0.9, max_relative = 1e-3);
}

/// Until the readings span half a second of loop time, the ratio reads 1.
#[test]
fn reads_one_until_the_window_spans_half_a_second() {
    // (ticks 4 ms apart, expected)
    // 125 ticks span 0.496 s, 127 span 0.504 s: clear of the boundary.
    let rows = [(0, 1.0), (1, 1.0), (125, 1.0), (127, 1.3), (200, 1.3)];
    for (count, expected) in rows {
        let mut clock = SimClock::new();
        feed(&mut clock, 0.0, 1000.0, 1.3, count);
        assert_relative_eq!(clock.ratio(), expected, max_relative = 1e-3);
    }
}

/// No simulator time (paused), a non-finite one, a reset (backward), and a jump forward each
/// start the window over: the ratio reads 1 until the window spans half a second again, then
/// the new pace.
#[test]
fn starts_over_after_a_pause_or_a_jump() {
    // The reading after a second at 1.3 from 1000 s.
    let rows = [
        None,
        Some(f32::NAN),
        Some(f32::INFINITY),
        Some(10.0),
        Some(1003.0),
    ];
    for row in rows {
        let mut clock = SimClock::new();
        feed(&mut clock, 0.0, 1000.0, 1.3, 251);
        assert_relative_eq!(clock.ratio(), 1.3, max_relative = 1e-3);
        clock.observe(row, 1.004);
        check!(clock.ratio() == 1.0, "{row:?}");

        // The simulator at 1.1 now: 1 under half a second, then 1.1.
        feed(&mut clock, 1.008, 2000.0, 1.1, 125);
        check!(clock.ratio() == 1.0, "{row:?}");
        clock.observe(Some(2000.0 + 1.1 * 0.51), 1.518);
        assert_relative_eq!(clock.ratio(), 1.1, max_relative = 1e-3);
    }
}

/// A simulator step at the jump limit is time passing; one past it starts over.
#[test]
fn a_step_up_to_a_second_is_time_passing() {
    let mut clock = SimClock::new();
    clock.observe(Some(1000.0), 0.0);
    clock.observe(Some(1000.0 + MAX_STEP_S), 0.6);
    assert_relative_eq!(clock.ratio(), MAX_STEP_S / 0.6, max_relative = 1e-3);

    let mut clock = SimClock::new();
    clock.observe(Some(1000.0), 0.0);
    clock.observe(Some(1001.25), 0.6);
    check!(clock.ratio() == 1.0);
}
