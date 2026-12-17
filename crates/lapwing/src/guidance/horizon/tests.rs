use assert2::check;

use super::*;

const NORTH: Vec2 = Vec2::new(1.0, 0.0);
const CORNER: Vec2 = Vec2::new(100.0, 0.0);
/// Corner range for rows that aren't about it: wider than any of their positions are from the
/// corner.
const RANGE_M: f32 = 90.0;

fn v(north: f32, east: f32) -> Vec2 {
    Vec2::new(north, east)
}

/// A corner has a turn when both legs have a direction and the next doesn't reverse the
/// incoming one. (case, leg into the corner, next target, expected outgoing direction)
#[test]
fn outgoing_leg_is_the_unit_direction_on_to_the_next_target() {
    let half = core::f32::consts::FRAC_1_SQRT_2;
    type Case = (&'static str, Option<Vec2>, Option<Vec2>, Option<Vec2>);
    let cases: [Case; 12] = [
        (
            "right angle east",
            Some(NORTH),
            Some(v(100.0, 50.0)),
            Some(v(0.0, 1.0)),
        ),
        (
            "right angle west",
            Some(NORTH),
            Some(v(100.0, -50.0)),
            Some(v(0.0, -1.0)),
        ),
        ("straight on", Some(NORTH), Some(v(300.0, 0.0)), Some(NORTH)),
        (
            "sharp turn",
            Some(v(20.0, 0.0)),
            Some(v(0.0, 100.0)),
            Some(v(-half, half)),
        ),
        (
            "leg of any length",
            Some(v(0.001, 0.0)),
            Some(v(100.0, 7.0)),
            Some(v(0.0, 1.0)),
        ),
        ("hairpin", Some(NORTH), Some(v(0.0, 0.0)), None),
        ("no next target", Some(NORTH), None, None),
        ("no leg into it", None, Some(v(100.0, 50.0)), None),
        ("next on the corner", Some(NORTH), Some(CORNER), None),
        (
            "zero-length leg into it",
            Some(Vec2::zeros()),
            Some(v(100.0, 50.0)),
            None,
        ),
        ("NaN next", Some(NORTH), Some(v(f32::NAN, 0.0)), None),
        (
            "infinite leg",
            Some(v(f32::INFINITY, 0.0)),
            Some(v(100.0, 50.0)),
            None,
        ),
    ];
    for (case, leg, next, expected) in cases {
        let got = outgoing_leg(CORNER, leg, next);
        match (got, expected) {
            (Some(got), Some(expected)) => {
                check!((got - expected).norm() < 1e-5, "{case}: {got:?}");
            }
            _ => {
                check!(got == expected, "{case}");
            }
        }
    }
}

/// Within the hairpin guard the next leg reverses the incoming one; just outside it, a turn.
#[test]
fn outgoing_leg_reads_a_near_reversal_as_a_turn() {
    // 179° of turn: |incoming + outgoing|² = (2 sin 0.5°)² ≈ 3e-4, clear of the 1e-6 guard.
    let turn_rad = 179.0_f32.to_radians();
    let next = CORNER + v(libm::cosf(turn_rad), libm::sinf(turn_rad)) * 50.0;
    check!(outgoing_leg(CORNER, Some(NORTH), Some(next)).is_some());
}

/// The finish line runs along the corner's bisector; without a turn, square to the leg in.
/// (case, position, next target, passed)
#[test]
fn passed_waypoint_crosses_the_corner_bisector() {
    let east_next = Some(v(100.0, 100.0));
    let cases: [(&str, Vec2, Option<Vec2>, bool); 14] = [
        ("short on the leg", v(95.0, 0.0), east_next, false),
        ("on the corner", CORNER, east_next, true),
        (
            "turned early onto the next leg's side",
            v(95.0, 10.0),
            east_next,
            true,
        ),
        (
            "outside the corner, short of the bisector",
            v(95.0, -10.0),
            east_next,
            false,
        ),
        ("on the next leg", v(100.0, 30.0), east_next, true),
        ("overshot along the leg", v(110.0, 0.0), east_next, true),
        ("no next: short on the leg", v(95.0, 10.0), None, false),
        (
            "no next: past the end of the leg",
            v(100.5, -10.0),
            None,
            true,
        ),
        (
            "straight on: short",
            v(99.0, 20.0),
            Some(v(300.0, 0.0)),
            false,
        ),
        (
            "straight on: past",
            v(101.0, 20.0),
            Some(v(300.0, 0.0)),
            true,
        ),
        (
            "hairpin: as without a next",
            v(99.0, 10.0),
            Some(v(0.0, 0.0)),
            false,
        ),
        ("NaN position", v(f32::NAN, 0.0), east_next, false),
        (
            "infinite position",
            v(f32::INFINITY, f32::NEG_INFINITY),
            east_next,
            false,
        ),
        ("infinitely far past", v(f32::INFINITY, 0.0), None, false),
    ];
    for (case, position, next, passed) in cases {
        check!(
            passed_waypoint(position, CORNER, Some(NORTH), next, RANGE_M) == passed,
            "{case}"
        );
    }
}

/// The bisector counts only within the corner range: a sharp corner's runs back nearly along
/// the incoming leg, so farther out the line square to the leg decides. The far rows are the
/// verifier's (#658). (case, turn in degrees (right), position, range, passed)
#[test]
fn passed_waypoint_takes_the_bisector_only_near_the_corner() {
    let cases: [(&str, f32, Vec2, f32, bool); 13] = [
        (
            "179°, 100 m short, 1 m aside",
            179.0,
            v(0.0, 1.0),
            90.0,
            false,
        ),
        (
            "170°, 100 m short, 9 m aside",
            170.0,
            v(0.0, 9.0),
            90.0,
            false,
        ),
        (
            "150°, 50 m short, 14 m aside, far",
            150.0,
            v(50.0, 14.0),
            40.0,
            false,
        ),
        (
            "150°, 50 m short, 14 m aside, near",
            150.0,
            v(50.0, 14.0),
            90.0,
            true,
        ),
        (
            "135°, 50 m short, 21 m aside",
            135.0,
            v(50.0, 21.0),
            40.0,
            false,
        ),
        (
            "90°, turned early within range",
            90.0,
            v(95.0, 10.0),
            90.0,
            true,
        ),
        ("90°, range 0: square line", 90.0, v(95.0, 10.0), 0.0, false),
        (
            "90°, range NaN: square line",
            90.0,
            v(95.0, 10.0),
            f32::NAN,
            false,
        ),
        (
            "90°, range negative: square line",
            90.0,
            v(95.0, 10.0),
            -90.0,
            false,
        ),
        (
            "90°, range infinite",
            90.0,
            v(95.0, 10.0),
            f32::INFINITY,
            true,
        ),
        ("90°, at the range's edge", 90.0, v(97.0, 4.0), 5.0, true),
        (
            "90°, just past the range's edge",
            90.0,
            v(97.0, 4.1),
            5.0,
            false,
        ),
        (
            "150°, overshot past the end, far",
            150.0,
            v(150.0, 0.0),
            40.0,
            true,
        ),
    ];
    for (case, turn_deg, position, range_m, passed) in cases {
        let turn_rad = turn_deg.to_radians();
        let next = CORNER + v(turn_rad.cos(), turn_rad.sin()) * 100.0;
        check!(
            passed_waypoint(position, CORNER, Some(NORTH), Some(next), range_m) == passed,
            "{case}"
        );
    }
}

/// Without a usable leg into the waypoint there is no line to pass.
#[test]
fn passed_waypoint_needs_a_leg_into_the_waypoint() {
    let past = v(200.0, 0.0);
    for leg in [None, Some(Vec2::zeros()), Some(v(f32::NAN, 0.0))] {
        check!(
            !passed_waypoint(past, CORNER, leg, Some(v(100.0, 100.0)), RANGE_M),
            "{leg:?}"
        );
    }
}

/// The finish line is the same whatever the length of the leg direction given.
#[test]
fn passed_waypoint_ignores_the_leg_direction_length() {
    let position = v(97.0, 2.5);
    let next = Some(v(100.0, 100.0));
    let unit = passed_waypoint(position, CORNER, Some(NORTH), next, RANGE_M);
    let long = passed_waypoint(position, CORNER, Some(NORTH * 25.0), next, RANGE_M);
    check!(unit == long);
}
