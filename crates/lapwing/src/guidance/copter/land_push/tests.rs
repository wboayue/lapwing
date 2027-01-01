use assert2::{assert, check};

use super::*;
use crate::{AttitudeSetpoint, Vec3};

const DT: f32 = 0.01;
const HOVER_THRUST: f32 = 0.5;
/// The thrust the land flies on its own: under 0.6 of hover.
const THRUST: f32 = 0.1;
const NAN: f32 = f32::NAN;
const INF: f32 = f32::INFINITY;

/// One tick's input: a land's thrust, and the copter's climb rate and vertical acceleration.
#[derive(Debug, Clone, Copy)]
struct Tick {
    thrust: f32,
    climb_mps: f32,
    accel_mps2: f32,
}

/// At rest on the ground.
const RESTS: Tick = Tick {
    thrust: THRUST,
    climb_mps: 0.0,
    accel_mps2: 0.0,
};

const fn climbs(climb_mps: f32) -> Tick {
    Tick { climb_mps, ..RESTS }
}

fn flown(push: &mut LandPush, landing: bool, config: &LandPushConfig, tick: Tick) -> f32 {
    let setpoint = Setpoint::Attitude(AttitudeSetpoint {
        thrust: tick.thrust,
        ..Default::default()
    });
    let state = VehicleState {
        velocity_mps: Vec3::new(0.0, 0.0, tick.climb_mps),
        acceleration_mps2: Vec3::new(0.0, 0.0, tick.accel_mps2),
        ..Default::default()
    };
    push.update(DT, landing, setpoint, config, HOVER_THRUST, &state)
        .thrust()
}

/// A land's tick at the defaults; the thrust flown.
fn land(push: &mut LandPush, tick: Tick) -> f32 {
    flown(push, true, &LandPushConfig::default(), tick)
}

/// Lands until a push starts, for at most 3 s; the ticks it took.
fn wait_for_push(push: &mut LandPush, config: &LandPushConfig, tick: Tick) -> Option<usize> {
    (1..=300).find(|_| flown(push, true, config, tick) > tick.thrust)
}

/// Lands through a push under way; the ticks it lasted after its first.
fn through_push(push: &mut LandPush, config: &LandPushConfig, tick: Tick) -> usize {
    (0..300)
        .take_while(|_| flown(push, true, config, tick) > tick.thrust)
        .count()
}

/// Two pushes that don't move the copter, each after 0.5 s still and 0.3 s long, tell the ground, in
/// 1.6 s.
#[test]
fn two_pushes_that_move_nothing_tell_the_ground() {
    let mut push = LandPush::default();
    let down = (1..=300).find(|_| {
        land(&mut push, RESTS);
        push.touched_down() == Some(true)
    });
    assert!(let Some(ticks) = down);
    check!((158..=164).contains(&ticks), "{ticks}");
    // No more pushes once down.
    check!((0..100).all(|_| land(&mut push, RESTS) == THRUST));
    check!(push.touched_down() == Some(true));
}

/// What a push does decides, whatever the climb rate read before it: a steady error cancels. Within
/// 0.18 m/s (0.2 of a free push's 0.88) up or down is the ground.
#[test]
fn a_push_is_judged_by_the_climb_rate_it_changes() {
    // (climb rate read before the push, and at its end, in m/s; the ground)
    let rows = [
        (0.0, 0.17, true),
        (0.0, -0.17, true),
        (0.0, 0.19, false),
        (0.0, -0.19, false),
        (0.5, 0.5, true),
        (-0.5, -0.5, true),
        (-0.5, -0.2, false),
        (0.9, 1.05, true),
        (0.0, NAN, false),
        (0.0, INF, false),
        (0.0, -INF, false),
    ];
    let config = LandPushConfig::default();
    for (before_mps, after_mps, ground) in rows {
        let mut push = LandPush::default();
        for _ in 0..2 {
            assert!(
                wait_for_push(&mut push, &config, climbs(before_mps)).is_some(),
                "{before_mps}"
            );
            through_push(&mut push, &config, climbs(after_mps));
        }
        check!(
            push.touched_down() == Some(ground),
            "{before_mps} to {after_mps}"
        );
    }
}

/// Only a copter that flies little thrust, neither climbing, sinking, nor accelerating much, is
/// pushed. An acceleration that isn't known leaves it to the rest.
#[test]
fn pushes_only_a_still_copter_on_little_thrust() {
    let thrust = |thrust| Tick { thrust, ..RESTS };
    let accel = |accel_mps2| Tick {
        accel_mps2,
        ..RESTS
    };
    let rows = [
        ("at rest", RESTS, true),
        ("under 0.6 of hover", thrust(0.29), true),
        ("over 0.6 of hover", thrust(0.31), false),
        ("unknown thrust", thrust(NAN), false),
        ("endless thrust", thrust(INF), false),
        ("climbs slowly", climbs(0.95), true),
        ("climbs", climbs(1.05), false),
        ("sinks slowly", climbs(-0.95), true),
        ("sinks", climbs(-1.05), false),
        ("unknown climb rate", climbs(NAN), false),
        ("endless climb rate", climbs(INF), false),
        ("speeds up a little", accel(0.95), true),
        ("speeds up", accel(1.05), false),
        ("falls a little", accel(-0.95), true),
        ("falls", accel(-1.05), false),
        ("unknown acceleration", accel(NAN), true),
        ("endless acceleration", accel(INF), true),
    ];
    for (case, tick, pushed) in rows {
        let mut push = LandPush::default();
        // The low-pass settles first: a fall is under the limit until it does.
        for _ in 0..200 {
            flown(&mut push, false, &LandPushConfig::default(), tick);
        }
        let waited = wait_for_push(&mut push, &LandPushConfig::default(), tick);
        check!(waited.is_some() == pushed, "{case}");
        check!(push.touched_down() == Some(false), "{case}");
    }
}

/// An endless negative thrust flies on as it is, pushes or not.
#[test]
fn an_endless_negative_thrust_stays_one() {
    let mut push = LandPush::default();
    let tick = Tick {
        thrust: -INF,
        ..RESTS
    };
    check!((0..300).all(|_| land(&mut push, tick) == -INF));
}

/// Each limit of still is outside it: at exactly the limit, nothing is pushed.
#[test]
fn at_a_limit_of_still_nothing_is_pushed() {
    let config = LandPushConfig::default();
    let rows = [
        Tick {
            thrust: config.low_thrust_share * HOVER_THRUST,
            ..RESTS
        },
        climbs(config.still_climb_mps),
        climbs(-config.still_climb_mps),
        Tick {
            accel_mps2: config.still_accel_mps2,
            ..RESTS
        },
    ];
    for tick in rows {
        // The filter settled on the row's acceleration, so it stays exactly there.
        let mut push = LandPush {
            accel_mps2: tick.accel_mps2,
            ..Default::default()
        };
        check!(wait_for_push(&mut push, &config, tick) == None, "{tick:?}");
    }
}

/// Moving between two pushes starts them over: the copter was in the air.
#[test]
fn moving_between_the_pushes_starts_over() {
    let config = LandPushConfig::default();
    for (case, moved) in [("climbs", climbs(1.05)), ("unknown", climbs(NAN))] {
        let mut push = LandPush::default();
        assert!(wait_for_push(&mut push, &config, RESTS).is_some());
        through_push(&mut push, &config, RESTS);
        land(&mut push, moved);
        assert!(wait_for_push(&mut push, &config, RESTS).is_some());
        through_push(&mut push, &config, RESTS);
        check!(push.touched_down() == Some(false), "{case}");
        assert!(wait_for_push(&mut push, &config, RESTS).is_some());
        through_push(&mut push, &config, RESTS);
        check!(push.touched_down() == Some(true), "{case}");
    }
}

/// Anything but a land reads no ground, flies its own thrust, and forgets the land's pushes, one
/// under way too; the acceleration filter goes on through it.
#[test]
fn another_input_ends_the_pushes() {
    let config = LandPushConfig::default();
    let mut push = LandPush::default();
    check!(push.touched_down() == None);
    for _ in 0..300 {
        land(&mut push, RESTS);
    }
    assert!(push.touched_down() == Some(true));
    check!(flown(&mut push, false, &config, RESTS) == THRUST);
    check!(push.touched_down() == None);
    land(&mut push, RESTS);
    check!(push.touched_down() == Some(false));

    assert!(wait_for_push(&mut push, &config, RESTS).is_some());
    check!(flown(&mut push, false, &config, RESTS) == THRUST);
    check!(land(&mut push, RESTS) == THRUST);

    let falls = Tick {
        accel_mps2: -9.0,
        ..RESTS
    };
    for _ in 0..100 {
        flown(&mut push, false, &config, falls);
    }
    // 0.35 s for the fall to leave the filter, then the 0.5 s wait.
    assert!(let Some(waited) = wait_for_push(&mut push, &config, RESTS));
    check!((80..90).contains(&waited), "{waited}");
}

/// An acceleration that isn't finite leaves the filter as it was, rather than stuck.
#[test]
fn an_unknown_acceleration_does_not_stick() {
    for bad in [NAN, INF, -INF] {
        let mut push = LandPush::default();
        land(
            &mut push,
            Tick {
                accel_mps2: bad,
                ..RESTS
            },
        );
        check!(
            wait_for_push(&mut push, &LandPushConfig::default(), RESTS).is_some(),
            "{bad}"
        );
    }
}

/// Each setting does what it says, just inside and just outside what it sets.
#[test]
fn the_settings_set_the_push() {
    let default = LandPushConfig::default();
    // (config, the push's thrust, ticks before it, ticks it lasts, most it may move in m/s)
    let rows = [
        (default, 0.25, 50, 30, 0.1766),
        (
            LandPushConfig {
                push_share: 0.6,
                ..default
            },
            0.4,
            50,
            30,
            0.3532,
        ),
        (
            LandPushConfig {
                push_s: 0.6,
                ..default
            },
            0.25,
            50,
            60,
            0.3532,
        ),
        (
            LandPushConfig {
                still_s: 1.0,
                ..default
            },
            0.25,
            100,
            30,
            0.1766,
        ),
        (
            LandPushConfig {
                max_response: 0.1,
                ..default
            },
            0.25,
            50,
            30,
            0.0883,
        ),
    ];
    for (config, thrust, wait_ticks, push_ticks, most_mps) in rows {
        let mut push = LandPush::default();
        assert!(let Some(waited) = wait_for_push(&mut push, &config, RESTS));
        let pushed = flown(&mut push, true, &config, RESTS);
        // The ticks that started and measured the push count too.
        let lasted = 2 + through_push(&mut push, &config, RESTS);
        check!((pushed - thrust).abs() < 1e-6, "{config:?}");
        check!(waited.abs_diff(wait_ticks) <= 1, "{config:?}: {waited}");
        check!(lasted.abs_diff(push_ticks) <= 1, "{config:?}: {lasted}");
        for (share, ground) in [(0.95, true), (1.05, false)] {
            let mut push = LandPush::default();
            for _ in 0..2 {
                wait_for_push(&mut push, &config, RESTS);
                through_push(&mut push, &config, climbs(share * most_mps));
            }
            check!(
                push.touched_down() == Some(ground),
                "{config:?}, {share} of the limit"
            );
        }
    }

    // (config, a tick the default pushes on, pushed)
    let wider = [
        (
            LandPushConfig {
                low_thrust_share: 0.3,
                ..default
            },
            Tick {
                thrust: 0.2,
                ..RESTS
            },
        ),
        (
            LandPushConfig {
                still_climb_mps: 0.5,
                ..default
            },
            climbs(0.6),
        ),
        (
            LandPushConfig {
                still_accel_mps2: 0.5,
                ..default
            },
            Tick {
                accel_mps2: 0.6,
                ..RESTS
            },
        ),
    ];
    for (tighter, tick) in wider {
        for (config, pushed) in [(default, true), (tighter, false)] {
            let mut push = LandPush::default();
            for _ in 0..200 {
                flown(&mut push, false, &config, tick);
            }
            let waited = wait_for_push(&mut push, &config, tick);
            check!(waited.is_some() == pushed, "{config:?}");
        }
    }

    // A jolt passes the filter later the longer its time constant.
    let jolt = Tick {
        accel_mps2: 5.0,
        ..RESTS
    };
    let waited = [0.16, 0.32].map(|accel_filter_s| {
        let config = LandPushConfig {
            accel_filter_s,
            ..default
        };
        let mut push = LandPush::default();
        for _ in 0..200 {
            flown(&mut push, true, &config, jolt);
        }
        wait_for_push(&mut push, &config, RESTS).expect("pushes once the jolt is out")
    });
    // ln 5 time constants to fall from 5 to 1 m/s², then the 0.5 s wait.
    check!(waited[0].abs_diff(76) <= 3, "{waited:?}");
    check!(waited[1].abs_diff(101) <= 3, "{waited:?}");
}

/// A push that would go past full thrust isn't made, so nothing is told from it.
#[test]
fn no_push_past_full_thrust() {
    let config = LandPushConfig {
        push_share: 0.9,
        low_thrust_share: 0.9,
        ..Default::default()
    };
    // Of 0.9 hover thrust: a push adds 0.81.
    for (thrust, pushed) in [(0.18, true), (0.2, false)] {
        let mut push = LandPush::default();
        let setpoint = Setpoint::Attitude(AttitudeSetpoint {
            thrust,
            ..Default::default()
        });
        let most = (0..300)
            .map(|_| {
                push.update(DT, true, setpoint, &config, 0.9, &VehicleState::default())
                    .thrust()
            })
            .fold(0.0, f32::max);
        check!((most > thrust) == pushed, "{thrust}");
        check!(most <= 1.0, "{thrust}");
        check!(push.touched_down() == Some(pushed), "{thrust}");
    }
}

#[test]
fn refuses_an_invalid_config() {
    type Set = fn(&mut LandPushConfig, f32);
    let share = "must be in (0, 1)";
    let positive = "must be positive and finite";
    let fields: [(&str, &str, Set); 8] = [
        ("push_share", share, |c, v| c.push_share = v),
        ("push_s", positive, |c, v| c.push_s = v),
        ("still_s", positive, |c, v| c.still_s = v),
        ("max_response", share, |c, v| c.max_response = v),
        ("low_thrust_share", share, |c, v| c.low_thrust_share = v),
        ("still_climb_mps", positive, |c, v| c.still_climb_mps = v),
        ("still_accel_mps2", positive, |c, v| c.still_accel_mps2 = v),
        ("accel_filter_s", positive, |c, v| c.accel_filter_s = v),
    ];
    check!(LandPushConfig::default().validate().is_ok());
    for (field, requirement, set) in fields {
        let mut values = vec![0.0, -0.1, NAN, INF];
        if requirement == share {
            values.push(1.0);
        }
        for value in values {
            let mut config = LandPushConfig::default();
            set(&mut config, value);
            check!(
                config.validate().map_err(|e| e.to_string())
                    == Err(format!("{field} {requirement}")),
                "{value}"
            );
        }
    }
}
