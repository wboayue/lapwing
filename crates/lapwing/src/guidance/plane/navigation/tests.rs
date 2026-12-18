use approx::assert_relative_eq;
use assert2::check;

use super::*;

const PERIOD_S: f32 = 12.0;
const DAMPING: f32 = 0.75;

fn track(position: (f32, f32), velocity: (f32, f32)) -> f32 {
    // The line along north through the origin.
    track_accel_mps2(
        Vec2::new(position.0, position.1),
        Vec2::new(velocity.0, velocity.1),
        Vec2::zeros(),
        Vec2::new(1.0, 0.0),
        PERIOD_S,
        DAMPING,
    )
}

/// On the line and along it: no turn. Off to one side or angled away: a turn back toward the
/// line, matching the L1 formula. (position (n, e), velocity (n, e), expected sign)
#[test]
fn track_turns_toward_the_line() {
    let cases = [
        ((0.0, 0.0), (15.0, 0.0), 0),
        ((-50.0, 0.0), (15.0, 0.0), 0), // behind the point, on the line
        ((0.0, 10.0), (15.0, 0.0), -1), // right of the line: turn left
        ((0.0, -10.0), (15.0, 0.0), 1), // left: turn right
        ((0.0, 0.0), (15.0, 5.0), -1),  // on it, heading right of it
        ((0.0, 0.0), (15.0, -5.0), 1),
    ];
    for (position, velocity, sign) in cases {
        let accel = track(position, velocity);
        let got = if accel.abs() < 1e-4 {
            0
        } else {
            accel.signum() as i32
        };
        check!(got == sign, "{position:?} {velocity:?}: {accel}");
    }

    // The formula: aligned with the line, 10 m right of it, at 15 m/s.
    let speed = 15.0_f32;
    let l1 = DAMPING * PERIOD_S * speed / core::f32::consts::PI;
    let capture = (10.0 / l1).asin().min(core::f32::consts::FRAC_PI_4);
    let expected = 4.0 * DAMPING * DAMPING * speed * speed / l1 * (-capture).sin();
    assert_relative_eq!(track((0.0, 10.0), (speed, 0.0)), expected, epsilon = 1e-4);
}

/// Crabbing into a crosswind on the line, the ground velocity is along it: no turn, though
/// the nose points upwind.
#[test]
fn crosswind_crab_on_the_line_needs_no_turn() {
    // Ground track north at 15 m/s; the nose's heading doesn't enter.
    check!(track((0.0, 0.0), (15.0, 0.0)).abs() < 1e-5);
}

/// Far off or pointing away, the demand saturates at η = ±90° instead of growing.
#[test]
fn track_saturates_far_off() {
    let near = track((0.0, 200.0), (15.0, 0.0));
    let away = track((0.0, 0.0), (0.0, 15.0)); // flying due east, off a north line
    let speed = 15.0_f32;
    let l1 = DAMPING * PERIOD_S * speed / core::f32::consts::PI;
    let full = 4.0 * DAMPING * DAMPING * speed * speed / l1;
    check!(near < 0.0 && near.abs() <= full + 1e-4);
    assert_relative_eq!(away, -full, epsilon = 1e-3);
}

/// Too slow, a degenerate direction, or NaN: no demand.
#[test]
fn track_is_quiet_without_a_course() {
    check!(track((0.0, 10.0), (0.5, 0.0)) == 0.0);
    check!(track((f32::NAN, 0.0), (15.0, 0.0)) == 0.0);
    let no_direction = track_accel_mps2(
        Vec2::zeros(),
        Vec2::new(15.0, 0.0),
        Vec2::zeros(),
        Vec2::zeros(),
        PERIOD_S,
        DAMPING,
    );
    check!(no_direction == 0.0);
}

/// On the circle, flying its clockwise tangent: exactly the centripetal demand; outside, more
/// (turn in); inside, less.
#[test]
fn loiter_holds_a_clockwise_circle() {
    let (radius, speed) = (40.0, 15.0);
    let at = |north: f32, velocity: (f32, f32)| {
        loiter_accel_mps2(
            Vec2::new(north, 0.0),
            Vec2::new(velocity.0, velocity.1),
            Vec2::zeros(),
            radius,
            PERIOD_S,
            DAMPING,
        )
    };
    // North of the center, clockwise is due east.
    let on = at(radius, (0.0, speed));
    assert_relative_eq!(on, speed * speed / radius, epsilon = 1e-4);
    check!(at(radius + 10.0, (0.0, speed)) > on);
    check!(at(radius - 10.0, (0.0, speed)) < on);
    // At the center: the centripetal turn alone.
    assert_relative_eq!(
        at(0.0, (0.0, speed)),
        speed * speed / radius,
        epsilon = 1e-4
    );
    check!(at(radius, (0.0, 0.2)) == 0.0);
}

/// Bank for a level turn: atan(a/g), NaN level.
#[test]
fn bank_for_accel_is_atan_a_over_g() {
    assert_relative_eq!(
        bank_for_accel_rad(GRAVITY),
        core::f32::consts::FRAC_PI_4,
        epsilon = 1e-6
    );
    assert_relative_eq!(
        bank_for_accel_rad(-GRAVITY),
        -core::f32::consts::FRAC_PI_4,
        epsilon = 1e-6
    );
    check!(bank_for_accel_rad(0.0) == 0.0);
    check!(bank_for_accel_rad(f32::NAN) == 0.0);
}

/// The PI loop: P and I, clamped output, integral held while pinned in the error's
/// direction, NaN error → fallback with the integral untouched.
#[test]
fn pi_loop_clamps_and_holds_its_integral_when_pinned() {
    let mut pi = PiLoop::default();
    // P only below the limit.
    assert_relative_eq!(pi.step(0.1, 2.0, 0.1, 0.0, 10.0, (-1.0, 1.0), 0.0), 0.2);
    // I accumulates: 0.2 from P plus 0.5 · (2 · 0.1 · 2 ticks) = 0.4.
    let mut pi = PiLoop::default();
    pi.step(0.1, 2.0, 0.1, 0.5, 10.0, (-1.0, 1.0), 0.0);
    assert_relative_eq!(
        pi.step(0.1, 2.0, 0.1, 0.5, 10.0, (-1.0, 1.0), 0.0),
        0.4,
        epsilon = 1e-6
    );

    // Pinned at the top by a large error: the integral stops growing.
    let mut pi = PiLoop::default();
    for _ in 0..100 {
        check!(pi.step(0.1, 50.0, 0.1, 0.5, 10.0, (-1.0, 1.0), 0.0) == 1.0);
    }
    let held = pi.integral;
    check!(held < 1.0); // stopped near where the output pinned
    // Error reverses: unwinds at once from the held integral.
    let back = pi.step(0.1, -1.0, 0.1, 0.5, 10.0, (-1.0, 1.0), 0.0);
    check!(back < 1.0);

    let before = pi.integral;
    check!(pi.step(0.1, f32::NAN, 0.1, 0.5, 10.0, (-1.0, 1.0), 0.3) == 0.3);
    check!(pi.integral == before);
}

/// The fastest ground speed a turn reaches: the airspeed plus the wind's speed, or the ground
/// speed without a valid airspeed or a finite heading.
/// (case, ground velocity north/east m/s, airspeed m/s, heading °, expected m/s)
#[test]
fn a_turn_is_sized_for_its_fastest_ground_speed() {
    let cases = [
        ("calm", Vec2::new(50.0, 0.0), Some(50.0), 0.0, 50.0),
        (
            "calm, heading east",
            Vec2::new(0.0, 50.0),
            Some(50.0),
            90.0,
            50.0,
        ),
        // Crabbing north in a 10 m/s wind from the west: nose 11.5° left, 49 m/s over the
        // ground.
        ("crosswind", Vec2::new(48.99, 0.0), Some(50.0), -11.54, 60.0),
        ("headwind", Vec2::new(40.0, 0.0), Some(50.0), 0.0, 60.0),
        ("tailwind", Vec2::new(60.0, 0.0), Some(50.0), 0.0, 60.0),
        ("no airspeed", Vec2::new(48.0, 0.0), None, 0.0, 48.0),
        (
            "NaN heading",
            Vec2::new(48.0, 0.0),
            Some(50.0),
            f32::NAN,
            48.0,
        ),
        (
            "infinite heading",
            Vec2::new(48.0, 0.0),
            Some(50.0),
            f32::INFINITY,
            48.0,
        ),
        ("stopped", Vec2::zeros(), Some(0.0), 0.0, 0.0),
        (
            "NaN velocity",
            Vec2::new(f32::NAN, 0.0),
            Some(50.0),
            0.0,
            f32::NAN,
        ),
    ];
    for (case, velocity_mps, airspeed_mps, heading_deg, expected_mps) in cases {
        let got = turn_ground_speed_mps(velocity_mps, airspeed_mps, f32::to_radians(heading_deg));
        if expected_mps.is_nan() {
            check!(got.is_nan(), "{case}: {got}");
        } else {
            check!(
                (got - expected_mps).abs() < 0.05,
                "{case}: {got} vs {expected_mps}"
            );
        }
    }
}

/// The turn distance: the larger of L1's lead (the L1 distance times the turn over a quarter
/// turn, as ArduPilot's) and the arc's (the turn radius at the bank cap times tan(θ/2)),
/// capped, the arc's at most a quarter turn's, as L1's. A small plane at 15 m/s and 45° turns
/// on 23 m, inside L1's 43 m (at 10°, on 130 m, past it); at 48 m/s and 20° it turns on 645 m,
/// past L1's 137 m.
/// (case, ground speed m/s, bank cap °, cap m, outgoing direction, expected m)
#[test]
fn turn_distance_is_the_larger_of_l1_and_the_arc() {
    let l1_15_m = DAMPING * PERIOD_S * 15.0 / core::f32::consts::PI; // 43 m
    let radius_m = |speed_mps: f32, bank_deg: f32| {
        speed_mps * speed_mps / (GRAVITY * bank_deg.to_radians().tan())
    };
    let radius_48_m = radius_m(48.0, 20.0); // 645 m
    let tan_22_5 = (22.5f32).to_radians().tan();
    let half = core::f32::consts::FRAC_1_SQRT_2;
    let north = Vec2::new(1.0, 0.0);
    let (east, west) = (Vec2::new(0.0, 1.0), Vec2::new(0.0, -1.0));
    let (forty_five, one_thirty_five) = (Vec2::new(half, half), Vec2::new(-half, half));
    let back_rad = 175.0f32.to_radians();
    let nearly_back = Vec2::new(back_rad.cos(), back_rad.sin());
    let cases = [
        ("right angle: L1's", 15.0, 45.0, 1000.0, east, l1_15_m),
        ("right angle, left", 15.0, 45.0, 1000.0, west, l1_15_m),
        (
            "45°: half L1's",
            15.0,
            45.0,
            1000.0,
            forty_five,
            l1_15_m / 2.0,
        ),
        (
            "135°: L1's quarter turn, past the arc's",
            15.0,
            45.0,
            1000.0,
            one_thirty_five,
            l1_15_m,
        ),
        (
            "175°: L1's quarter turn",
            15.0,
            45.0,
            1000.0,
            nearly_back,
            l1_15_m,
        ),
        (
            "slow 175°: the arc's quarter turn, no more",
            15.0,
            10.0,
            1000.0,
            nearly_back,
            radius_m(15.0, 10.0),
        ),
        (
            "wide right angle: the arc's",
            48.0,
            20.0,
            1000.0,
            east,
            radius_48_m,
        ),
        (
            "wide 45°: the arc's",
            48.0,
            20.0,
            1000.0,
            forty_five,
            radius_48_m * tan_22_5,
        ),
        (
            "wide 135°: a quarter turn's arc",
            48.0,
            20.0,
            1000.0,
            one_thirty_five,
            radius_48_m,
        ),
        ("wide, capped at 90 m", 48.0, 20.0, 90.0, east, 90.0),
        ("straight on", 15.0, 45.0, 1000.0, north, 0.0),
        ("capped", 15.0, 45.0, 30.0, east, 30.0),
        ("capped at 0", 15.0, 45.0, 0.0, east, 0.0),
        ("stopped", 0.0, 45.0, 1000.0, east, 0.0),
        ("no bank: L1's", 15.0, 0.0, 1000.0, east, l1_15_m),
        ("NaN bank: L1's", 15.0, f32::NAN, 1000.0, east, l1_15_m),
        ("level bank: L1's", 15.0, 90.0, 1000.0, east, l1_15_m),
        ("reversal: L1's", 15.0, 45.0, 1000.0, -north, l1_15_m),
        (
            "infinite speed: the cap",
            f32::INFINITY,
            45.0,
            90.0,
            east,
            90.0,
        ),
        ("NaN speed", f32::NAN, 45.0, 1000.0, east, 0.0),
        ("negative speed", -15.0, 45.0, 1000.0, east, 0.0),
        (
            "NaN direction",
            15.0,
            45.0,
            1000.0,
            Vec2::new(f32::NAN, 0.0),
            0.0,
        ),
    ];
    for (case, speed_mps, bank_deg, cap_m, outgoing, expected_m) in cases {
        let bank_rad = f32::to_radians(bank_deg);
        let got = turn_distance_m(
            speed_mps, PERIOD_S, DAMPING, bank_rad, cap_m, north, outgoing,
        );
        check!(
            (got - expected_m).abs() < 1e-2,
            "{case}: {got} vs {expected_m}"
        );
    }
}
