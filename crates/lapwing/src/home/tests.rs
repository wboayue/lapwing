use assert2::check;

use super::*;

const NAN: f32 = f32::NAN;

#[test]
fn latches_home_at_the_first_finite_position_then_at_each_arming() {
    // (armed, position_m, expected latched, expected home_m after)
    let ticks = [
        (false, [NAN, 0.0, NAN], false, None), // nothing finite: no home
        (false, [1.0, 0.0, 2.0], true, Some([1.0, 0.0, 2.0])), // first finite position
        (false, [5.0, 0.0, 2.0], false, Some([1.0, 0.0, 2.0])), // moved while disarmed
        (true, [5.0, 0.0, 3.0], true, Some([5.0, 0.0, 3.0])), // arming re-latches
        (true, [9.0, 0.0, 9.0], false, Some([5.0, 0.0, 3.0])), // flying
        (false, [9.0, 0.0, 0.0], false, Some([5.0, 0.0, 3.0])),
        (true, [NAN, NAN, NAN], false, Some([5.0, 0.0, 3.0])), // arming on nothing finite
        (true, [7.0, 0.0, 1.0], true, Some([7.0, 0.0, 1.0])),  // the next finite one latches
        (true, [8.0, 0.0, 4.0], false, Some([7.0, 0.0, 1.0])),
        (false, [NAN, NAN, NAN], false, Some([7.0, 0.0, 1.0])),
        (true, [NAN, 0.0, NAN], false, Some([7.0, 0.0, 1.0])),
        (false, [2.0, 0.0, 0.0], false, Some([7.0, 0.0, 1.0])), // disarmed first: latch dropped
    ];

    let mut home = HomeTracker::default();
    for (i, (armed, position_m, latched, home_m)) in ticks.into_iter().enumerate() {
        check!(home.update(armed, position_m.into()) == latched, "tick {i}");
        check!(home.home().local_m() == home_m.map(Vec3::from), "tick {i}");
        check!(home.home().altitude_m == home_m.map(|m| m[2]), "tick {i}");
    }
}

#[test]
fn latches_altitude_and_horizontal_position_apart() {
    // (armed, position_m, expected latched, expected home altitude, expected home_m)
    let ticks = [
        (false, [NAN, NAN, 2.0], true, Some(2.0), None), // an altitude alone
        (true, [NAN, NAN, 3.0], true, Some(3.0), None),  // arming
        (true, [NAN, 0.0, 9.0], false, Some(3.0), None), // half a position isn't one
        // A position found in flight: home there, at the arming's altitude.
        (
            true,
            [4.0, 5.0, 10.0],
            true,
            Some(3.0),
            Some([4.0, 5.0, 3.0]),
        ),
        (
            true,
            [6.0, 6.0, 11.0],
            false,
            Some(3.0),
            Some([4.0, 5.0, 3.0]),
        ),
        (
            false,
            [6.0, 6.0, 1.0],
            false,
            Some(3.0),
            Some([4.0, 5.0, 3.0]),
        ),
        // Armed again with the position lost: the new altitude, at the last known position.
        (
            true,
            [NAN, NAN, 1.0],
            true,
            Some(1.0),
            Some([4.0, 5.0, 1.0]),
        ),
        (
            false,
            [NAN, NAN, 1.0],
            false,
            Some(1.0),
            Some([4.0, 5.0, 1.0]),
        ),
        // Armed again with the altitude lost: the other way around.
        (
            true,
            [7.0, 8.0, NAN],
            true,
            Some(1.0),
            Some([7.0, 8.0, 1.0]),
        ),
        (
            true,
            [9.0, 9.0, 2.0],
            true,
            Some(2.0),
            Some([7.0, 8.0, 2.0]),
        ),
    ];

    let mut home = HomeTracker::default();
    for (i, (armed, position_m, latched, altitude_m, home_m)) in ticks.into_iter().enumerate() {
        check!(home.update(armed, position_m.into()) == latched, "tick {i}");
        check!(home.home().altitude_m == altitude_m, "tick {i}");
        check!(home.home().local_m() == home_m.map(Vec3::from), "tick {i}");
    }
}
