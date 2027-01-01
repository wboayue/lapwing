//! A copter's land tells the ground by pushing against it (`LandPushConfig`): it disarms soon after
//! touching down however wrong its climb rate reads (#1125, #937), and never in the air, however
//! gently it starts down or the air rises (#1079). The sim's ground is flat, so ground higher or
//! lower than known is a height that reads lower or higher.

mod common;

use std::cell::Cell;
use std::rc::Rc;
use std::time::Duration;

use assert2::check;
use lapwing::commanders::{
    EstimatorFailsafe, EstimatorFailsafeConfig, FailsafeCommander, FailsafeConfig, HoldCommander,
    LinkedCommander, TouchdownConfig,
};
use lapwing::estimation::fusion_nav::FusionNav;
use lapwing::estimation::synthetic::{SensorModel, SensorModelConfig};
use lapwing::estimation::{Estimator, EstimatorHealth};
use lapwing::guidance::copter::CopterGuidance;
use lapwing::stabilizers::copter::CopterStabilizer;
use lapwing::{
    Actuator, ActuatorCommand, AttitudeCommand, Command, Commander, ControlInput, FlightLoop,
    FlightRegime, FlyOn, Guidance, LandCommand, Sensed, StateSource, Vec2, Vec3, VehicleState,
    WaypointCommand,
};
use lapwing_sim::airframes::{self, Airframe};
use lapwing_sim::{Gust, SimCopter, Wind};

use common::TICK;

/// The true height under which a copter is on the ground, in m.
const DOWN_M: f32 = 0.02;

/// Longest from touchdown to disarm, in s. Two pushes, each after 0.5 s still and 0.3 s long, take
/// 1.6 s, and a touch leaves the thrust and the filtered acceleration about 0.3 s from still: a land
/// measures 1.9 s, from the climb rate that reads right to the worst of 200 on five quads with
/// velocity errors of 0.06 and 0.2 m/s (#937).
const DISARM_WITHIN_S: f32 = 2.1;

/// What the companion flies before its land.
#[derive(Clone, Copy)]
enum From {
    /// A hover at this height, in m.
    Hover(f32),
    /// The same, with no position, and the throttle then chopped for this long, in s.
    Chopped(f32, f32),
    /// A hover at 3 m, and from 30 s a waypoint at the ground.
    LowWaypoint,
}

/// A land on a copter.
#[derive(Clone)]
struct Land {
    airframe: Airframe,
    from: From,
    wind: Wind,
    /// How much higher the ground is than known, in m, from 27 s on.
    ground_off_m: f32,
    /// `FusionNav`'s seed and, if not the default, the receiver's velocity error in m/s; `None`
    /// flies the true state.
    estimate: Option<(u64, Option<f32>)>,
    /// When the companion asks for the land, in s; `None`: never, and the estimator failsafe starts
    /// its own once it loses the position.
    at_s: Option<f32>,
    /// Both failsafes' touchdown hold, in s.
    hold_s: f32,
}

impl Land {
    /// A land at 30 s from a hover at 5 m, in calm air, on the true state.
    fn of(airframe: Airframe) -> Self {
        Land {
            airframe,
            from: From::Hover(5.0),
            wind: Wind::default(),
            ground_off_m: 0.0,
            estimate: None,
            at_s: Some(30.0),
            hold_s: TouchdownConfig::default().hold_s,
        }
    }
}

/// How a land ended, times in s from its start.
#[derive(Debug, Clone, Copy)]
struct Landed {
    touched_s: Option<f32>,
    disarmed_s: Option<f32>,
    /// The true height when it disarmed, in m.
    disarmed_at_m: f32,
}

impl Landed {
    /// From touching the ground, or from the land's start on it, to the disarm, in s; infinite for a
    /// copter still armed at the end.
    fn waited_s(&self) -> f32 {
        let down_s = self.touched_s.unwrap_or(f32::INFINITY);
        self.disarmed_s.map_or(f32::INFINITY, |s| s - down_s)
    }

    /// Disarmed off the ground.
    fn in_the_air(&self) -> bool {
        self.disarmed_s.is_some() && self.disarmed_at_m > 0.05
    }
}

/// The sim vehicle, its height misread before the sensors see it.
struct Misread {
    inner: SimCopter,
    ground_off_m: f32,
    elapsed_s: f32,
    truth_m: Rc<Cell<f32>>,
}

impl StateSource for Misread {
    fn state(&mut self, dt: Duration) -> VehicleState {
        let mut state = self.inner.state(dt);
        self.elapsed_s += dt.as_secs_f32();
        self.truth_m.set(state.position_m.z);
        let share = ((self.elapsed_s - 12.0) / 15.0).clamp(0.0, 1.0);
        state.position_m.z += self.ground_off_m * share;
        state
    }
}

impl Actuator for Misread {
    fn actuate(&mut self, command: &ActuatorCommand) {
        self.inner.actuate(command);
    }
}

/// A companion that never goes quiet: arms at `arm_at_s`, flies `from`, and lands at `at_s`.
struct Companion {
    from: From,
    arm_at_s: f32,
    at_s: f32,
    elapsed_s: f32,
}

impl Companion {
    fn input(&self) -> ControlInput {
        let hover = |altitude_m, position_m| {
            ControlInput::Waypoint(WaypointCommand {
                position_m,
                altitude_m,
                ..Default::default()
            })
        };
        let here = Vec2::zeros();
        let nowhere = Vec2::repeat(f32::NAN);
        let since_s = self.elapsed_s - self.at_s;
        match self.from {
            From::Hover(height_m) if since_s < 0.0 => hover(height_m, here),
            From::Chopped(height_m, _) if since_s < 0.0 => hover(height_m, nowhere),
            From::Chopped(_, chop_s) if since_s < chop_s => {
                ControlInput::Attitude(AttitudeCommand::default())
            }
            From::Chopped(..) => ControlInput::Land(LandCommand {
                position_m: nowhere,
            }),
            From::LowWaypoint if since_s < 0.0 && self.elapsed_s < 30.0 => hover(3.0, here),
            From::LowWaypoint if since_s < 0.0 => hover(0.0, here),
            _ => ControlInput::Land(LandCommand::default()),
        }
    }
}

impl Commander for Companion {
    fn next_command(&mut self, dt: f32, _state: &VehicleState) -> Command {
        self.elapsed_s += dt;
        Command::new(self.elapsed_s >= self.arm_at_s, self.input())
    }
}

impl LinkedCommander for Companion {
    fn since_update_s(&self) -> Option<f32> {
        Some(0.0)
    }
    fn sync_arm(&mut self, _armed: bool) {}
    fn sync_regime(&mut self, _regime: FlightRegime) {}
}

/// Flies `land` until it disarms, for at most `for_s` from its start.
fn fly(land: &Land, for_s: f32) -> Landed {
    const TRUSTED: EstimatorHealth = EstimatorHealth {
        tilt: true,
        heading: true,
        vertical: true,
        horizontal: true,
    };
    let airframe = land.airframe;
    let truth_m = Rc::new(Cell::new(0.0));
    let vehicle = Misread {
        inner: SimCopter::new(airframe.model, &airframe.mixer)
            .expect("valid airframe")
            .with_wind(land.wind),
        ground_off_m: land.ground_off_m,
        elapsed_s: 0.0,
        truth_m: Rc::clone(&truth_m),
    };
    let (seed, velocity_error_mps) = land.estimate.unwrap_or((0, None));
    let mut sensors = SensorModelConfig {
        seed,
        ..Default::default()
    };
    if let (Some(error_mps), Some(gnss)) = (velocity_error_mps, sensors.gnss.as_mut()) {
        gnss.velocity_error_mps = error_mps;
    }
    let fly_on = match land.estimate {
        Some(_) => FlyOn::Estimate,
        None => FlyOn::Truth,
    };
    let companion = Companion {
        from: land.from,
        // The estimator failsafe arms only on a position it has come to trust.
        arm_at_s: if land.at_s.is_some() { 1.5 } else { 5.0 },
        at_s: land.at_s.unwrap_or(f32::INFINITY),
        elapsed_s: 0.0,
    };
    let touchdown = TouchdownConfig {
        hold_s: land.hold_s,
        ..Default::default()
    };
    let link_failsafe = FailsafeCommander::new(
        companion,
        HoldCommander::default(),
        FailsafeConfig {
            touchdown,
            ..Default::default()
        },
    )
    .expect("valid config");
    let commander = EstimatorFailsafe::new(
        link_failsafe,
        EstimatorFailsafeConfig {
            touchdown,
            ..Default::default()
        },
    )
    .expect("valid config");
    let mut flight_loop = FlightLoop::new(
        commander,
        Sensed::new(
            vehicle,
            SensorModel::new(sensors),
            FusionNav::default(),
            fly_on,
        ),
        CopterGuidance::new(airframe.guidance),
        CopterStabilizer::new(airframe.stabilizer),
        airframe.mixer,
        (),
    );
    flight_loop.prime();

    let mut landed = Landed {
        touched_s: None,
        disarmed_s: None,
        disarmed_at_m: f32::NAN,
    };
    let chop_s = match land.from {
        From::Chopped(_, chop_s) => chop_s,
        _ => 0.0,
    };
    let mut started_s = land.at_s.map(|s| s + chop_s);
    let latest_s = land.at_s.unwrap_or(90.0) + for_s;
    for tick in 1..=common::ticks(latest_s) {
        // As an application hands it over.
        let health = match land.at_s {
            Some(_) => TRUSTED,
            None => flight_loop.vehicle().estimator().health(),
        };
        let ground = flight_loop.guidance().landed();
        let touched_down = flight_loop.guidance().touched_down();
        let guard = flight_loop.commander_mut();
        guard.set_health(health);
        guard.set_landed(ground);
        guard.set_touched_down(touched_down);
        guard.inner_mut().set_landed(ground);
        guard.inner_mut().set_touched_down(touched_down);
        flight_loop.step(TICK);

        let now_s = common::seconds(tick);
        if started_s.is_none() && flight_loop.commander().is_landing() {
            started_s = Some(now_s);
        }
        let Some(since_s) = started_s.map(|s| now_s - s).filter(|s| *s > 0.0) else {
            continue;
        };
        if truth_m.get() < DOWN_M {
            landed.touched_s.get_or_insert(since_s);
        }
        if !flight_loop.armed() {
            landed.disarmed_s = Some(since_s);
            landed.disarmed_at_m = truth_m.get();
            break;
        }
    }
    landed
}

fn wind_from(north_mps: f32, east_mps: f32) -> Wind {
    Wind {
        steady_mps: Vec3::new(-north_mps, -east_mps, 0.0),
        gust: None,
    }
}

/// Every copter that could fly with a wrong climb rate.
fn quads() -> [(&'static str, Airframe); 5] {
    [
        ("quad_x", airframes::quad_x()),
        ("heavy_quad", airframes::heavy_quad()),
        ("racer", airframes::racer()),
        ("quail_x4", airframes::quail_x4()),
        ("quadcopter_x", airframes::quadcopter_x()),
    ]
}

/// A copter that touches down leaning into the wind on ground higher than known, its estimate reading
/// a sink of up to 0.55 m/s at rest, disarms as soon as one whose climb rate reads right: from a
/// hover, from a waypoint at the ground, and in the estimator failsafe's own land. By the climb rate
/// alone these three stay armed for 15 s or more after touching down (#1125).
#[test]
fn a_land_whose_climb_rate_reads_a_sink_disarms() {
    let quadcopter_x = Land {
        from: From::Hover(3.0),
        wind: wind_from(6.0, 0.0),
        ground_off_m: 0.3,
        estimate: Some((3, None)),
        at_s: Some(60.0),
        ..Land::of(airframes::quadcopter_x())
    };
    let rows = [
        ("from 3 m", quadcopter_x.clone()),
        (
            "from a low waypoint",
            Land {
                from: From::LowWaypoint,
                ground_off_m: 1.0,
                estimate: Some((6, None)),
                ..quadcopter_x
            },
        ),
        (
            "the estimator failsafe's",
            Land {
                from: From::LowWaypoint,
                wind: wind_from(0.0, -6.0),
                ground_off_m: 1.0,
                estimate: Some((7, None)),
                at_s: None,
                ..Land::of(airframes::quail_x4())
            },
        ),
    ];
    for (case, land) in rows {
        let landed = fly(&land, 30.0);
        check!(landed.waited_s() < DISARM_WITHIN_S, "{case}: {landed:?}");
        check!(!landed.in_the_air(), "{case}: {landed:?}");
    }
}

/// A receiver whose velocity is off by 0.2 m/s, over three times the ARK SAM GPS's held still, holds
/// no land armed: seeds 0 to 9 on every quad. By the climb rate alone they wait up to 4.3 s (#937).
#[test]
fn a_land_on_a_noisy_climb_rate_disarms() {
    for (name, airframe) in quads() {
        for seed in 0..10 {
            let land = Land {
                estimate: Some((seed, Some(0.2))),
                ..Land::of(airframe)
            };
            let landed = fly(&land, 40.0);
            check!(
                landed.waited_s() < DISARM_WITHIN_S,
                "{name}, seed {seed}: {landed:?}"
            );
            check!(!landed.in_the_air(), "{name}, seed {seed}: {landed:?}");
        }
    }
}

/// A land that starts down gently, or stops sinking in rising air, disarms on the ground only, on a
/// touchdown hold of 1 s or of 0.2 s. By the climb rate alone each of these disarms in the air, as
/// high as 28.7 m (#1079).
#[test]
fn a_land_that_stops_sinking_in_the_air_stays_armed() {
    /// The hover's height over ground that has fallen away 30 m.
    const OVER_VALLEY_M: f32 = 0.4;
    const TICK_S: f32 = 0.004;
    /// Starts down at 0.05 m/s².
    const GENTLE: Option<f32> = Some(0.05);
    let up = |mps| Wind {
        steady_mps: Vec3::zeros(),
        gust: Some(Gust {
            start_s: 28.0,
            duration_s: 20.0,
            peak_mps: Vec3::new(0.0, 0.0, mps),
        }),
    };
    // (case, from, the valley's depth in m, wind, the descent's start, hold in s)
    let rows = [
        (
            "gentle after a chop over a valley",
            From::Chopped(OVER_VALLEY_M, TICK_S),
            30.0,
            up(0.0),
            GENTLE,
            1.0,
        ),
        (
            "gentle after a chop",
            From::Chopped(5.0, 25.0 * TICK_S),
            0.0,
            up(0.0),
            GENTLE,
            1.0,
        ),
        (
            "gentle in rising air over a valley",
            From::Chopped(5.0, 0.0),
            30.0,
            up(12.0),
            GENTLE,
            1.0,
        ),
        (
            "short hold after a chop",
            From::Chopped(5.0, 100.0 * TICK_S),
            0.0,
            up(0.0),
            None,
            0.2,
        ),
    ];
    for (case, from, valley_m, wind, descent_accel_mps2, hold_s) in rows {
        let mut airframe = airframes::quad_x();
        if let Some(accel_mps2) = descent_accel_mps2 {
            airframe.guidance.descent_accel_mps2 = accel_mps2;
        }
        let land = Land {
            from,
            wind,
            ground_off_m: -valley_m,
            hold_s,
            ..Land::of(airframe)
        };
        let landed = fly(&land, 120.0);
        check!(!landed.in_the_air(), "{case}: {landed:?}");
        check!(landed.waited_s() < DISARM_WITHIN_S, "{case}: {landed:?}");
    }
}

/// A push answered by a gust doesn't disarm in the air: every quad, in air that rises steadily at up
/// to 15 m/s with a gust up or down at any moment of the land. Some never come down in it, or stay
/// armed on the ground: only the disarm in the air fails.
#[test]
fn gusts_in_rising_air_do_not_disarm_in_the_air() {
    for (name, airframe) in quads() {
        for (i, up_mps) in [4.0, 8.0, 12.0, 15.0].into_iter().enumerate() {
            for (k, peak_mps) in [-12.0, -6.0, 6.0, 12.0].into_iter().enumerate() {
                let start_s = 31.0 + 2.3 * i as f32 + 0.7 * k as f32;
                let land = Land {
                    from: From::Chopped(5.0, 0.0),
                    wind: Wind {
                        steady_mps: Vec3::new(0.0, 0.0, up_mps),
                        gust: Some(Gust {
                            start_s,
                            duration_s: 0.3 + 0.5 * k as f32,
                            peak_mps: Vec3::new(0.0, 0.0, peak_mps),
                        }),
                    },
                    ..Land::of(airframe)
                };
                let landed = fly(&land, 40.0);
                check!(
                    !landed.in_the_air(),
                    "{name}, rising {up_mps} m/s, gust {peak_mps} m/s at {start_s} s: {landed:?}"
                );
            }
        }
    }
}

/// A copter with a thrust floor too high to push from lands on its climb rate, and disarms no later
/// than one that pushes (#1125).
#[test]
fn a_copter_floored_above_the_pushes_disarms() {
    for (name, mut airframe) in quads() {
        airframe.guidance.thrust.min_thrust = 0.65 * airframe.guidance.altitude.hover_thrust;
        let landed = fly(&Land::of(airframe), 60.0);
        check!(!landed.in_the_air(), "{name}: {landed:?}");
        check!(landed.waited_s() < DISARM_WITHIN_S, "{name}: {landed:?}");
    }
}
