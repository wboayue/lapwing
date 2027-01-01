use assert2::{assert, check};

use super::*;
use crate::guidance::ground_push::Phase;
use crate::{AttitudeSetpoint, Vec3};

const DT: f32 = 0.01;
/// The thrust the land flies on its own.
const THRUST: f32 = 0.1;
/// A push's thrust on the default configs: 0.3 of the 0.5 hover thrust on top of [`THRUST`].
const PUSHED: f32 = 0.25;
const NAN: f32 = f32::NAN;
const INF: f32 = f32::INFINITY;

fn hover() -> CopterGuidanceConfig {
    let mut hover = CopterGuidanceConfig::default();
    hover.altitude.hover_thrust = 0.5;
    hover
}

fn thrust_of(thrust: f32) -> Setpoint {
    Setpoint::Attitude(AttitudeSetpoint {
        thrust,
        ..Default::default()
    })
}

fn moving(velocity_mps: Vec3) -> VehicleState {
    VehicleState {
        velocity_mps,
        ..Default::default()
    }
}

fn climbing(climb_mps: f32) -> VehicleState {
    moving(Vec3::new(0.0, 0.0, climb_mps))
}

fn fresh() -> GroundCheck {
    GroundCheck::new(GroundCheckConfig::default())
}

/// One tick in `state`; the thrust flown.
fn tick(ground: &mut GroundCheck, state: &VehicleState) -> f32 {
    ground
        .update(DT, thrust_of(THRUST), &hover(), state)
        .thrust()
}

/// Whether it is pushing.
fn pushes(ground: &GroundCheck) -> bool {
    matches!(ground.pushes.phase, Phase::Pushing { .. })
}

/// The most ticks a wait or a push may take in these tests.
const MOST_TICKS: i32 = 500;

/// Ticks in `state` until it pushes; how many.
fn wait_out(ground: &mut GroundCheck, state: &VehicleState) -> i32 {
    let waited = (1..MOST_TICKS).find(|_| {
        tick(ground, state);
        pushes(ground)
    });
    assert!(let Some(waited) = waited);
    waited
}

/// Ticks in `state` until a push ends; the thrust of each that pushed.
fn push_out(ground: &mut GroundCheck, state: &VehicleState) -> Vec<f32> {
    let mut flown = Vec::new();
    while pushes(ground) {
        assert!(flown.len() < MOST_TICKS as usize);
        flown.push(tick(ground, state));
    }
    flown.pop();
    flown
}

/// Still until a push starts, then `pushed` through it.
fn push_once(ground: &mut GroundCheck, pushed: &VehicleState) {
    wait_out(ground, &climbing(0.0));
    push_out(ground, pushed);
}

/// Stands on the ground, by its pushes.
fn grounded() -> GroundCheck {
    let mut ground = fresh();
    push_once(&mut ground, &climbing(0.0));
    push_once(&mut ground, &climbing(0.0));
    check!(ground.on_ground());
    ground
}

/// Still, it waits half a second, pushes for 0.3 s, and again; then it stands on the
/// ground and pushes no more.
#[test]
fn two_pushes_that_move_nothing_tell_the_ground() {
    let mut ground = fresh();
    let thrusts: Vec<f32> = (0..300)
        .map(|_| tick(&mut ground, &climbing(0.0)))
        .collect();
    // (the push's first tick, ticks it lasts)
    let mut pushed = Vec::new();
    for (i, thrust) in thrusts.iter().enumerate() {
        if (thrust - PUSHED).abs() < 1e-6 {
            match pushed.last_mut() {
                Some((from, ticks)) if *from + *ticks == i => *ticks += 1,
                _ => pushed.push((i, 1)),
            }
        } else {
            check!(*thrust == THRUST, "tick {i}");
        }
    }
    let [(first, first_ticks), (second, second_ticks)] = pushed[..] else {
        panic!("not two pushes: {pushed:?}")
    };
    // The tick that starts a push, and rounding, may add one each.
    check!((49..=51).contains(&first), "{pushed:?}");
    check!((79..=83).contains(&(second - first)), "{pushed:?}");
    check!((29..=31).contains(&first_ticks), "{pushed:?}");
    check!((29..=31).contains(&second_ticks), "{pushed:?}");
    check!(ground.on_ground());
}

/// One isn't enough, nor two with one between that moved it.
#[test]
fn the_pushes_must_be_in_a_row() {
    let mut ground = fresh();
    push_once(&mut ground, &climbing(0.0));
    check!(!ground.on_ground());
    push_once(&mut ground, &climbing(0.5));
    check!(!ground.on_ground());
    push_once(&mut ground, &climbing(0.0));
    check!(!ground.on_ground());
    push_once(&mut ground, &climbing(0.0));
    check!(ground.on_ground());
}

/// What a push may do to a vehicle on the ground: change its climb rate by under 0.088 m/s (0.1 of
/// what 0.3 g gives in 0.3 s), up or down, while it isn't known to slide.
#[test]
fn a_push_that_moves_it_says_it_is_in_the_air() {
    // (case, velocity at the push's end in m/s, on the ground)
    let rows = [
        ("still", Vec3::zeros(), true),
        ("just under", Vec3::new(0.0, 0.0, 0.08), true),
        ("just over", Vec3::new(0.0, 0.0, 0.1), false),
        ("free", Vec3::new(0.0, 0.0, 0.88), false),
        ("a gust down, just under", Vec3::new(0.0, 0.0, -0.08), true),
        ("a gust down, just over", Vec3::new(0.0, 0.0, -0.1), false),
        ("slow across", Vec3::new(1.4, 0.0, 0.0), true),
        ("fast across", Vec3::new(0.0, -1.6, 0.0), false),
        ("NaN climb", Vec3::new(0.0, 0.0, NAN), false),
        ("infinite climb", Vec3::new(0.0, 0.0, INF), false),
        ("infinite sink", Vec3::new(0.0, 0.0, -INF), false),
        ("unknown across", Vec3::new(NAN, NAN, 0.0), true),
        ("half unknown across", Vec3::new(NAN, 0.0, 0.0), true),
        (
            "unknown across, just under",
            Vec3::new(NAN, NAN, 0.08),
            true,
        ),
        ("unknown across, just over", Vec3::new(NAN, NAN, 0.1), false),
        ("infinite across", Vec3::new(0.0, INF, 0.0), false),
    ];
    for (case, velocity_mps, expected) in rows {
        let mut ground = fresh();
        for _ in 0..2 {
            push_once(&mut ground, &moving(velocity_mps));
        }
        check!(ground.on_ground() == expected, "{case}");
    }
}

/// The change counts, from the climb rate the push began at.
#[test]
fn a_push_is_judged_from_the_climb_rate_it_began_at() {
    // (climb rate as the push begins, and at its end, m/s; on the ground)
    for (from_mps, to_mps, expected) in [
        (-0.09, -0.02, true),
        (-0.09, 0.09, false),
        (0.09, 0.16, true),
        (0.09, -0.09, false),
    ] {
        let mut ground = fresh();
        for _ in 0..2 {
            wait_out(&mut ground, &climbing(from_mps));
            push_out(&mut ground, &climbing(to_mps));
        }
        check!(ground.on_ground() == expected, "{from_mps} to {to_mps}");
    }
}

/// It pushes only a vehicle that is known to hold its height and not known to move across.
#[test]
fn a_moving_vehicle_is_not_pushed() {
    // (case, velocity in m/s, pushed)
    let rows = [
        ("still", Vec3::zeros(), true),
        ("nearly", Vec3::new(1.4, 0.0, -0.09), true),
        ("sinking", Vec3::new(0.0, 0.0, -0.11), false),
        ("climbing", Vec3::new(0.0, 0.0, 0.11), false),
        ("across", Vec3::new(1.2, 1.2, 0.0), false),
        ("NaN climb", Vec3::new(0.0, 0.0, NAN), false),
        ("unknown across", Vec3::new(NAN, NAN, 0.0), true),
        ("half unknown across", Vec3::new(0.0, NAN, 0.0), true),
        ("unknown across, sinking", Vec3::new(NAN, NAN, -0.11), false),
        ("infinite climb", Vec3::new(0.0, 0.0, INF), false),
        ("infinite sink", Vec3::new(0.0, 0.0, -INF), false),
        ("infinite across", Vec3::new(-INF, 0.0, 0.0), false),
    ];
    for (case, velocity_mps, expected) in rows {
        let mut ground = fresh();
        let pushed = (0..100).any(|_| {
            tick(&mut ground, &moving(velocity_mps));
            pushes(&ground)
        });
        check!(pushed == expected, "{case}");
    }
}

/// Moving starts the wait over. A jolt, as from landing gear springing back, leaves the count of
/// pushes; clear motion starts that over too.
#[test]
fn moving_starts_it_over() {
    // (climb rate for a tick in m/s, pushes still needed after)
    for (climb_mps, needed) in [(0.15, 1), (-0.15, 1), (0.25, 2), (-0.25, 2), (NAN, 2)] {
        let mut ground = fresh();
        push_once(&mut ground, &climbing(0.0));
        for _ in 0..40 {
            tick(&mut ground, &climbing(0.0));
        }
        tick(&mut ground, &climbing(climb_mps));
        for _ in 0..40 {
            tick(&mut ground, &climbing(0.0));
            check!(!pushes(&ground), "{climb_mps}: waits again");
        }
        for pushed in 1..=needed {
            check!(!ground.on_ground(), "{climb_mps}, push {pushed}");
            push_once(&mut ground, &climbing(0.0));
        }
        check!(ground.on_ground(), "{climb_mps}");
    }
}

/// Each limit counts as moving: at the still speeds it waits, and at the clear motion speed it
/// starts over.
#[test]
fn a_limit_itself_is_moving() {
    let ground = hover().ground;
    let still_mps = ground.touchdown.stopped_mps;
    for velocity_mps in [
        Vec3::new(ground.max_horizontal_mps, 0.0, 0.0),
        Vec3::new(0.0, 0.0, still_mps),
        Vec3::new(0.0, 0.0, -still_mps),
    ] {
        let mut ground = fresh();
        for _ in 0..100 {
            tick(&mut ground, &moving(velocity_mps));
            check!(!pushes(&ground), "{velocity_mps:?}");
        }
    }
    let mut ground = grounded();
    tick(&mut ground, &climbing(DESCENDING_MPS));
    check!(!ground.on_ground());
}

/// The wait and the push last as long as set, not a tick longer: 4 and 2 ticks of 0.125 s, which
/// add up exactly.
#[test]
fn the_wait_and_the_push_end_on_time() {
    let mut ground = GroundCheck::new(GroundCheckConfig {
        still_s: 0.5,
        push_s: 0.25,
        ..Default::default()
    });
    let pushed: Vec<bool> = (0..8)
        .map(|_| {
            let flown = ground.update(0.125, thrust_of(THRUST), &hover(), &climbing(0.0));
            flown.thrust() > THRUST
        })
        .collect();
    check!(pushed == [false, false, false, true, true, false, false, false]);
}

/// Once the speed across has been unknown in a push, that push lasts 0.45 s, though the speed comes
/// back; one with it known throughout lasts 0.3 s (#1123).
#[test]
fn a_push_that_loses_the_speed_across_lasts_longer() {
    let known = climbing(0.0);
    let lost = moving(Vec3::new(NAN, NAN, 0.0));
    // (case, state until the push starts, for its first 10 ticks, and after, ticks it lasts)
    let rows = [
        ("known throughout", &known, &known, &known, 30),
        ("known in it, lost before", &lost, &known, &known, 45),
        ("lost throughout", &lost, &lost, &lost, 45),
        ("lost partway", &known, &known, &lost, 45),
        ("regained partway", &known, &lost, &known, 45),
    ];
    for (case, before, first, then, expected) in rows {
        let mut ground = fresh();
        for push in 1..=2 {
            wait_out(&mut ground, before);
            let mut ticks = 0;
            while pushes(&ground) {
                assert!(ticks < MOST_TICKS);
                ticks += 1;
                tick(&mut ground, if ticks <= 10 { first } else { then });
            }
            check!((ticks - expected).abs() <= 1, "{case}, push {push}");
        }
        check!(ground.on_ground(), "{case}");
    }
}

/// A push that lost the speed across partway is judged as any other, and one that then reads as
/// moving across says it isn't on the ground.
#[test]
fn a_regained_speed_across_counts_again() {
    // (velocity as the speed comes back in m/s, on the ground)
    for (regained_mps, expected) in [
        (Vec3::new(1.4, 0.0, 0.0), true),
        (Vec3::new(1.6, 0.0, 0.0), false),
        (Vec3::new(0.0, -INF, 0.0), false),
    ] {
        let mut ground = fresh();
        for _ in 0..2 {
            wait_out(&mut ground, &moving(Vec3::new(NAN, NAN, 0.0)));
            push_out(&mut ground, &moving(regained_mps));
        }
        check!(ground.on_ground() == expected, "{regained_mps:?}");
    }
}

/// On the ground a jolt changes nothing, nor does losing the speed across (#1123); sinking,
/// climbing, or sliding does, and so does a climb rate it doesn't know.
#[test]
fn it_stays_on_the_ground_until_it_clearly_moves() {
    // (case, velocity in m/s, still on the ground)
    let rows = [
        ("jolt up", Vec3::new(0.0, 0.0, 0.19), true),
        ("jolt down", Vec3::new(0.0, 0.0, -0.19), true),
        ("climbs", Vec3::new(0.0, 0.0, 0.21), false),
        ("sinks", Vec3::new(0.0, 0.0, -0.21), false),
        ("nudged across", Vec3::new(1.4, 0.0, 0.0), true),
        ("slides", Vec3::new(1.6, 0.0, 0.0), false),
        ("NaN climb", Vec3::new(0.0, 0.0, NAN), false),
        ("unknown across", Vec3::new(NAN, NAN, 0.0), true),
        ("unknown across, sinks", Vec3::new(NAN, NAN, -0.21), false),
        ("infinite", Vec3::new(0.0, 0.0, INF), false),
    ];
    for (case, velocity_mps, expected) in rows {
        let mut ground = grounded();
        let thrust = tick(&mut ground, &moving(velocity_mps));
        check!(ground.on_ground() == expected, "{case}");
        check!(thrust == THRUST, "{case}");
    }
}

/// With too little thrust left for a whole push there is none, so no answer.
#[test]
fn no_push_past_full_thrust() {
    // (the land's thrust, pushed): a push adds 0.15.
    for (thrust, expected) in [
        (0.0, true),
        (0.84, true),
        (0.86, false),
        (1.0, false),
        (NAN, false),
    ] {
        let mut ground = fresh();
        let mut most = 0.0_f32;
        for _ in 0..300 {
            let flown = ground.update(DT, thrust_of(thrust), &hover(), &climbing(0.0));
            most = most.max(flown.thrust());
        }
        check!(ground.on_ground() == expected, "{thrust}");
        check!(most <= 1.0, "{thrust}");
    }
}

/// The thrust stays where the push began, whatever the land asks for meanwhile, and the setpoint
/// is otherwise the land's: an idle one stays idle, so the stabilizer's integrals stay held.
#[test]
fn a_push_changes_only_the_thrust() {
    let idle = AttitudeSetpoint {
        roll_rad: 0.1,
        pitch_rad: -0.2,
        heading_rad: 0.3,
        idle: true,
        ..Default::default()
    };
    let mut ground = fresh();
    for _ in 0..60 {
        ground.update(DT, Setpoint::Attitude(idle), &hover(), &climbing(0.0));
    }
    check!(pushes(&ground));
    let asks_down = AttitudeSetpoint {
        thrust: 0.05,
        ..idle
    };
    let flown = ground.update(DT, Setpoint::Attitude(asks_down), &hover(), &climbing(0.0));
    let expected = AttitudeSetpoint {
        thrust: 0.3 * 0.5,
        ..idle
    };
    check!(flown == Setpoint::Attitude(expected));
}

/// A reset forgets the answer and the push under way, and keeps the config.
#[test]
fn a_reset_forgets_everything_but_the_config() {
    let config = GroundCheckConfig {
        push_s: 0.4,
        ..Default::default()
    };
    let mut ground = GroundCheck::new(config);
    push_once(&mut ground, &climbing(0.0));
    wait_out(&mut ground, &climbing(0.0));
    ground.reset();
    check!(ground == GroundCheck::new(config));

    let mut ground = grounded();
    ground.reset();
    check!(!ground.on_ground());
}

/// Each setting does what it says: doubled, the push is twice as strong or long, or waits twice as
/// long, and twice the response still reads as ground.
#[test]
fn the_settings_set_the_push() {
    let default = GroundCheckConfig::default();
    // (config, the push's thrust, ticks before it, ticks it lasts, most rise in m/s)
    let rows = [
        (default, 0.25, 50, 30, 0.0883),
        (
            GroundCheckConfig {
                push_share: 0.6,
                ..default
            },
            0.4,
            50,
            30,
            0.1766,
        ),
        (
            GroundCheckConfig {
                push_s: 0.6,
                ..default
            },
            0.25,
            50,
            60,
            0.1766,
        ),
        // With the speed across known, the push for an unknown one changes nothing.
        (
            GroundCheckConfig {
                lost_push_s: 0.9,
                ..default
            },
            0.25,
            50,
            30,
            0.0883,
        ),
        (
            GroundCheckConfig {
                still_s: 1.0,
                ..default
            },
            0.25,
            100,
            30,
            0.0883,
        ),
        (
            GroundCheckConfig {
                max_response: 0.2,
                ..default
            },
            0.25,
            50,
            30,
            0.1766,
        ),
    ];
    for (config, thrust, wait_ticks, push_ticks, rise_mps) in rows {
        let mut ground = fresh();
        check!(ground.set_config(config).is_ok());
        check!(*ground.config() == config);
        let waited = wait_out(&mut ground, &climbing(0.0));
        let flown = push_out(&mut ground, &climbing(0.0));
        // The tick that ended the wait pushed too.
        let pushed = 1 + flown.len() as i32;
        for flown in flown {
            check!((flown - thrust).abs() < 1e-6, "{config:?}");
        }
        check!((waited - wait_ticks).abs() <= 1, "{config:?}");
        check!((pushed - push_ticks).abs() <= 1, "{config:?}");
        for (share, expected) in [(0.95, true), (1.05, false)] {
            let mut ground = GroundCheck::new(config);
            for _ in 0..2 {
                push_once(&mut ground, &climbing(share * rise_mps));
            }
            check!(ground.on_ground() == expected, "{config:?}, {share}");
        }
    }
}

/// With the speed across unknown, a push lasts as set, to the tick, and the climb rate it may change
/// stays that of a push with it known.
#[test]
fn a_push_with_the_speed_across_unknown_lasts_as_set() {
    let config = GroundCheckConfig {
        still_s: 0.5,
        push_s: 0.25,
        lost_push_s: 0.5,
        ..Default::default()
    };
    let lost = moving(Vec3::new(NAN, NAN, 0.0));
    let mut ground = GroundCheck::new(config);
    let pushed: Vec<bool> = (0..10)
        .map(|_| {
            let flown = ground.update(0.125, thrust_of(THRUST), &hover(), &lost);
            flown.thrust() > THRUST
        })
        .collect();
    // 4 ticks of 0.125 s to wait, 4 to push, adding up exactly.
    let expected = [
        false, false, false, true, true, true, true, false, false, false,
    ];
    check!(pushed == expected);

    // 0.1 of the 0.736 m/s a free vehicle gains in the 0.25 s.
    for (climb_mps, expected) in [(0.07, true), (0.077, false)] {
        let mut ground = GroundCheck::new(config);
        for _ in 0..2 {
            push_once(&mut ground, &moving(Vec3::new(NAN, NAN, climb_mps)));
        }
        check!(ground.on_ground() == expected, "{climb_mps}");
    }
}

/// An invalid config is refused, by name, and changes nothing.
#[test]
fn refuses_an_invalid_config() {
    type Set = fn(&mut GroundCheckConfig, f32);
    // (field, set it, values refused)
    let rows: [(&str, Set, &[f32]); 5] = [
        (
            "push_share",
            |c, v| c.push_share = v,
            &[0.0, 1.0, -0.1, NAN, INF],
        ),
        ("push_s", |c, v| c.push_s = v, &[0.0, -1.0, NAN, INF]),
        (
            "lost_push_s",
            |c, v| c.lost_push_s = v,
            &[0.0, -1.0, NAN, INF],
        ),
        ("still_s", |c, v| c.still_s = v, &[0.0, -1.0, NAN, INF]),
        (
            "max_response",
            |c, v| c.max_response = v,
            &[0.0, 1.0, -0.1, NAN, INF],
        ),
    ];
    for (field, set, values) in rows {
        for value in values {
            let mut config = GroundCheckConfig::default();
            set(&mut config, *value);
            let mut ground = fresh();
            let error = ground.set_config(config).expect_err(field);
            check!(error.to_string().starts_with(field), "{value}: {error}");
            check!(ground == fresh());
        }
    }
}
