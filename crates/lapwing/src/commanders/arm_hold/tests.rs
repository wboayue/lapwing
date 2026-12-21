use assert2::check;

use super::*;

const DT: f32 = 0.1;

/// Ticks of [`DT`] the default 1 s quiet takes, clear of rounding.
const QUIET_TICKS: usize = 11;

/// A hold started with `quiet_s`.
fn held(quiet_s: f32) -> ArmHold {
    let mut hold = ArmHold::default();
    hold.start(quiet_s);
    hold
}

/// Ticks `hold` `ticks` times at `dt`, each with the arm request `requested`; returns the last
/// tick's refusal.
fn tick(hold: &mut ArmHold, dt: f32, requested: bool, ticks: usize) -> bool {
    (0..ticks).fold(false, |_, _| hold.update(dt, requested))
}

#[test]
fn not_held_refuses_nothing() {
    let mut hold = ArmHold::default();
    check!(!hold.is_held());
    check!(!hold.update(DT, true));
    check!(!hold.update(DT, false));
    check!(!hold.is_held());
}

/// Ticks held with an arm request or without.
type Step = (usize, bool);

#[test]
fn refuses_a_request_while_held_until_it_stays_dropped_for_the_quiet() {
    // (case, each step's ticks and request; whether the last tick refused, held after)
    let rows: [(&str, &[Step], bool, bool); 6] = [
        ("requested", &[(1, true)], true, true),
        ("dropped 0.9 s", &[(9, false), (1, true)], true, true),
        (
            "dropped 0.9 s twice, a request between",
            &[(9, false), (1, true), (9, false), (1, true)],
            true,
            true,
        ),
        ("dropped 1.1 s", &[(QUIET_TICKS, false)], false, false),
        (
            "dropped 1.1 s, then requested",
            &[(QUIET_TICKS, false), (1, true)],
            false,
            false,
        ),
        (
            "a request restarts the quiet",
            &[(9, false), (1, true), (9, false)],
            false,
            true,
        ),
    ];
    for (case, steps, refused, still_held) in rows {
        let mut hold = held(DEFAULT_REARM_QUIET_S);
        let mut last = false;
        for &(ticks, requested) in steps {
            last = tick(&mut hold, DT, requested, ticks);
        }
        check!(last == refused, "{case}");
        check!(hold.is_held() == still_held, "{case}");
    }
}

#[test]
fn a_dt_that_isnt_positive_and_finite_counts_no_quiet() {
    // (one tick's dt, held after nine more of 0.1 s)
    let rows = [
        (f32::NAN, true),
        (f32::INFINITY, true),
        (f32::NEG_INFINITY, true),
        (-1.0, true),
        (0.0, true),
        (DT, false),
    ];
    for (dt, still_held) in rows {
        // A 0.95 s quiet: nine finite ticks (0.9 s) fall short of it, ten clear it.
        let mut hold = held(0.95);
        check!(!hold.update(dt, false), "{dt}");
        tick(&mut hold, DT, false, 9);
        check!(hold.is_held() == still_held, "{dt}");
        // The bad tick doesn't poison the count: finite ticks still release.
        tick(&mut hold, DT, false, 2);
        check!(!hold.is_held(), "{dt}");
    }
}

#[test]
fn releases_on_the_first_quiet_tick_past_the_quiet() {
    // (quiet, ticks dropped, held after)
    let rows = [
        (0.0, 1, false),
        (0.0, 0, true),
        (1.0, QUIET_TICKS - 2, true),
        (1.0, QUIET_TICKS, false),
        (f32::MAX, 1000, true),
    ];
    for (quiet_s, ticks, still_held) in rows {
        let mut hold = held(quiet_s);
        tick(&mut hold, DT, false, ticks);
        check!(
            hold.is_held() == still_held,
            "{quiet_s} s quiet, {ticks} ticks"
        );
    }
}

#[test]
fn a_quiet_of_zero_releases_even_on_a_tick_with_no_time() {
    let mut hold = held(0.0);
    check!(hold.update(DT, true), "a request while held is refused");
    check!(!hold.update(f32::NAN, false));
    check!(!hold.is_held());
}

#[test]
fn start_restarts_the_quiet() {
    let mut hold = held(DEFAULT_REARM_QUIET_S);
    tick(&mut hold, DT, false, 9);
    hold.start(DEFAULT_REARM_QUIET_S);
    tick(&mut hold, DT, false, 9);
    check!(hold.is_held());
}
