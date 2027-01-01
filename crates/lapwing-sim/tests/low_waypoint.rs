//! Waypoints at the ground (#1104): only a land goes down to it. Waypoint flight holds a waypoint at
//! the known ground's height a little over it, on every airframe, on the true state and on
//! `FusionNav`'s estimate; a vehicle that touches the ground there all the same climbs off and
//! hovers over where it touched, up to a limit; and one armed on the ground under such a waypoint
//! stays idle, however its height drifts. The sim's ground is flat, so ground higher or lower than known
//! is a height that reads higher or lower.

mod common;

use std::cell::Cell;
use std::rc::Rc;
use std::time::Duration;

use assert2::check;
use lapwing::commanders::{FailsafeCommander, FailsafeConfig, HoldCommander, LinkedCommander};
use lapwing::estimation::fusion_nav::FusionNav;
use lapwing::estimation::synthetic::{SensorModel, SensorModelConfig};
use lapwing::guidance::copter::CopterGuidance;
use lapwing::guidance::vtol::{QuadPlaneGuidance, TailsitterGuidance};
use lapwing::stabilizers::copter::CopterStabilizer;
use lapwing::stabilizers::vtol::{QuadPlaneStabilizer, TailsitterStabilizer};
use lapwing::{
    Actuator, ActuatorCommand, Command, Commander, ControlInput, FlightLoop, FlightRegime, FlyOn,
    Guidance, LandCommand, Mixer, Sensed, Stabilizer, StateSource, Vec2, Vec3, VehicleState,
    WaypointCommand,
};
use lapwing_sim::airframes::{self, Airframe, QuadPlaneAirframe, TailsitterAirframe};
use lapwing_sim::{Gust, SimCopter, SimQuadPlane, SimTailsitter, Wind};

use common::TICK;

/// The true height under which a vehicle is on the ground, in m.
const DOWN_M: f32 = 0.02;

/// When a flight arms, in s: `FusionNav` has its position by then.
const ARM_AT_S: f32 = 1.5;

/// When a flight goes to its low waypoint, in s: settled in its hover, and past every height
/// misreading that comes on before.
const LOW_AT_S: f32 = 30.0;

/// `FusionNav` seeds each row flies, beside the true state.
const SEEDS: [Option<u64>; 4] = [None, Some(0), Some(1), Some(2)];

enum Craft {
    Copter(Airframe),
    QuadPlane(QuadPlaneAirframe),
    Tailsitter(TailsitterAirframe),
}

/// Every airframe type, with the steady wind it holds its waypoint in (north and east, in m/s):
/// ahead, or on a wingtip for the tailsitters, whose belly a headwind pushes away. From
/// 8 to 10 m/s ahead the racer, the Quail, and QuadCopterX are pushed off their place, as the
/// tailsitters are from less, and stay up on the slope, over no ground they could touch.
fn crafts() -> Vec<(&'static str, Craft, Vec2)> {
    let ahead = |mps: f32| Vec2::new(-mps, 0.0);
    let on_a_wingtip = |mps: f32| Vec2::new(0.0, mps);
    let copter = Craft::Copter;
    vec![
        ("quad_x", copter(airframes::quad_x()), ahead(6.0)),
        ("heavy_quad", copter(airframes::heavy_quad()), ahead(6.0)),
        ("racer", copter(airframes::racer()), ahead(6.0)),
        ("quail_x4", copter(airframes::quail_x4()), ahead(6.0)),
        (
            "quadcopter_x",
            copter(airframes::quadcopter_x()),
            ahead(6.0),
        ),
        (
            "quadplane",
            Craft::QuadPlane(airframes::quadplane()),
            ahead(8.0),
        ),
        (
            "alia250",
            Craft::QuadPlane(airframes::alia250()),
            ahead(12.0),
        ),
        (
            "tailsitter",
            Craft::Tailsitter(airframes::tailsitter()),
            on_a_wingtip(6.0),
        ),
        (
            "explora",
            Craft::Tailsitter(airframes::explora()),
            on_a_wingtip(1.5),
        ),
    ]
}

/// What a companion asks, by the time in s.
type Asks = fn(t: f32) -> ControlInput;

/// How far off the height reads, in m, by the time in s and the true height in m.
type Misreads = Rc<dyn Fn(f32, f32) -> f32>;

fn waypoint_at(north_m: f32, altitude_m: f32) -> ControlInput {
    ControlInput::Waypoint(WaypointCommand {
        position_m: Vec2::new(north_m, 0.0),
        altitude_m,
        ..Default::default()
    })
}

fn land() -> ControlInput {
    ControlInput::Land(LandCommand::default())
}

/// The height reads right.
fn reads_right() -> Misreads {
    Rc::new(|_, _| 0.0)
}

/// The height comes to read `off_m` off between 12 and 27 s: over ground that much higher than
/// known (lower, below 0).
fn ground_off(off_m: f32) -> Misreads {
    Rc::new(move |t, _| off_m * ((t - 12.0) / 15.0).clamp(0.0, 1.0))
}

/// A flight on one airframe.
struct Flight {
    asks: Asks,
    misreads: Misreads,
    wind: Wind,
    /// `FusionNav`'s noise; `None` flies the true state.
    seed: Option<u64>,
    /// When it is scored from, and ends, in s.
    from_s: f32,
    end_s: f32,
}

impl Default for Flight {
    fn default() -> Self {
        Flight {
            asks: |_| land(),
            misreads: reads_right(),
            wind: Wind::default(),
            seed: None,
            from_s: LOW_AT_S,
            end_s: 60.0,
        }
    }
}

/// How a flight went from `from_s` on, heights true.
#[derive(Clone, Copy, Debug)]
struct Flown {
    lowest_m: f32,
    highest_m: f32,
    touched_s: Option<f32>,
    touched_mps: f32,
    /// When it last began idling on the ground without leaving it since.
    idle_s: Option<f32>,
    /// Farthest it was across from where it armed, in m.
    farthest_m: f32,
    /// Longest it idled armed off the ground, in s.
    idle_in_air_s: f32,
    /// How high it was at the end, in m.
    end_m: f32,
    armed_at_end: bool,
}

/// The sim vehicle, its height misread before the sensors see it.
struct Misread<V> {
    inner: V,
    misreads: Misreads,
    elapsed_s: f32,
    /// True position and vertical speed.
    truth: Rc<Cell<(Vec3, f32)>>,
}

impl<V: StateSource> StateSource for Misread<V> {
    fn state(&mut self, dt: Duration) -> VehicleState {
        let mut state = self.inner.state(dt);
        self.elapsed_s += dt.as_secs_f32();
        self.truth.set((state.position_m, state.velocity_mps.z));
        state.position_m.z += (self.misreads)(self.elapsed_s, state.position_m.z);
        state
    }
}

impl<V: Actuator> Actuator for Misread<V> {
    fn actuate(&mut self, command: &ActuatorCommand) {
        self.inner.actuate(command);
    }
}

/// A companion that arms at [`ARM_AT_S`] and never goes quiet.
struct Companion {
    asks: Asks,
    elapsed_s: f32,
    armed: bool,
    told_disarmed: bool,
}

impl Commander for Companion {
    fn next_command(&mut self, dt: f32, _state: &VehicleState) -> Command {
        self.elapsed_s += dt;
        self.armed = self.elapsed_s >= ARM_AT_S && !self.told_disarmed;
        Command::new(self.armed, (self.asks)(self.elapsed_s))
    }
}

impl LinkedCommander for Companion {
    fn since_update_s(&self) -> Option<f32> {
        Some(0.0)
    }

    fn sync_arm(&mut self, armed: bool) {
        self.told_disarmed |= self.armed && !armed;
    }

    fn sync_regime(&mut self, _regime: FlightRegime) {}
}

impl Craft {
    fn fly(&self, flight: &Flight) -> Flown {
        match self {
            Craft::Copter(a) => flight.fly(
                SimCopter::new(a.model, &a.mixer)
                    .expect("valid airframe")
                    .with_wind(flight.wind),
                CopterGuidance::new(a.guidance),
                CopterStabilizer::new(a.stabilizer),
                a.mixer,
            ),
            Craft::QuadPlane(a) => flight.fly(
                SimQuadPlane::new(a.model, &a.mixer)
                    .expect("valid airframe")
                    .with_wind(flight.wind),
                QuadPlaneGuidance::new(a.guidance),
                QuadPlaneStabilizer::new(a.stabilizer),
                a.mixer,
            ),
            Craft::Tailsitter(a) => flight.fly(
                SimTailsitter::new(a.model, &a.mixer)
                    .expect("valid airframe")
                    .with_wind(flight.wind),
                TailsitterGuidance::new(a.guidance),
                TailsitterStabilizer::new(a.stabilizer),
                a.mixer,
            ),
        }
    }
}

impl Flight {
    fn fly<V, G, S, M>(&self, sim: V, guidance: G, stabilizer: S, mixer: M) -> Flown
    where
        V: StateSource + Actuator,
        G: Guidance,
        S: Stabilizer,
        M: Mixer,
    {
        let truth = Rc::new(Cell::new((Vec3::zeros(), 0.0)));
        let misread = Misread {
            inner: sim,
            misreads: Rc::clone(&self.misreads),
            elapsed_s: 0.0,
            truth: Rc::clone(&truth),
        };
        let sensors = SensorModel::new(SensorModelConfig {
            seed: self.seed.unwrap_or(0),
            ..SensorModelConfig::default()
        });
        let fly_on = match self.seed {
            Some(_) => FlyOn::Estimate,
            None => FlyOn::Truth,
        };
        let companion = Companion {
            asks: self.asks,
            elapsed_s: 0.0,
            armed: false,
            told_disarmed: false,
        };
        let commander = FailsafeCommander::new(
            companion,
            HoldCommander::default(),
            FailsafeConfig::default(),
        )
        .expect("valid config");
        let mut flight_loop = FlightLoop::new(
            commander,
            Sensed::new(misread, sensors, FusionNav::default(), fly_on),
            guidance,
            stabilizer,
            mixer,
            (),
        );
        flight_loop.prime();
        let mut flown = Flown {
            lowest_m: f32::INFINITY,
            highest_m: f32::NEG_INFINITY,
            touched_s: None,
            touched_mps: 0.0,
            idle_s: None,
            farthest_m: 0.0,
            idle_in_air_s: 0.0,
            end_m: f32::NAN,
            armed_at_end: false,
        };
        let mut idling_in_air_s = 0.0;
        let mut climb_mps = 0.0;
        for tick in 1..=common::ticks(self.end_s) {
            // As an application does: the failsafe disarms a land by guidance's ground reading.
            let landed = flight_loop.guidance().landed();
            let touched_down = flight_loop.guidance().touched_down();
            let wing_may_carry = flight_loop.guidance().wing_may_carry();
            flight_loop.commander_mut().set_landed(landed);
            flight_loop.commander_mut().set_touched_down(touched_down);
            flight_loop
                .commander_mut()
                .set_wing_may_carry(wing_may_carry);
            flight_loop.step(TICK);
            let t = common::seconds(tick);
            let (position_m, now_mps) = truth.get();
            let up_m = position_m.z;
            let before_mps = std::mem::replace(&mut climb_mps, now_mps);
            if t < self.from_s {
                continue;
            }
            flown.lowest_m = flown.lowest_m.min(up_m);
            flown.highest_m = flown.highest_m.max(up_m);
            flown.end_m = up_m;
            flown.farthest_m = flown.farthest_m.max(position_m.xy().norm());
            flown.armed_at_end = flight_loop.armed();
            let down = up_m < DOWN_M;
            if down && flown.touched_s.is_none() {
                flown.touched_s = Some(t);
                flown.touched_mps = -before_mps;
            }
            let idle = flight_loop.setpoint().idle();
            if idle && down {
                flown.idle_s.get_or_insert(t);
            } else {
                flown.idle_s = None;
            }
            idling_in_air_s = if idle && !down && flight_loop.armed() {
                idling_in_air_s + TICK.as_secs_f32()
            } else {
                0.0
            };
            flown.idle_in_air_s = flown.idle_in_air_s.max(idling_in_air_s);
        }
        flown
    }
}

/// Lowest a waypoint held at the ground may bring the vehicle, in m. Measured over 8 seeds, in
/// winds it holds its place in: 0.13 on `quadplane` in 12 m/s, 0.21 on the others, the rest of the
/// 0.5 m clearance being the height estimate's wander.
const LOWEST_M: f32 = 0.05;

/// Highest it is held, in m: measured 0.89 over the same flights.
const HELD_M: f32 = 1.0;

/// Fastest a land from there touches down, in m/s: PX4's `MPC_LAND_SPEED` is 0.7, and the most
/// measured over 8 seeds 0.92 (`alia250`).
const TOUCHDOWN_MPS: f32 = 1.1;

/// How long a land from there has to touch down and disarm, in s: about 1 s down, and ArduCopter's
/// `LAND_DETECTOR_TRIGGER_SEC` (1 s) at rest.
const DISARMED_AFTER_S: f32 = 6.0;

/// A waypoint at the ground's height, or up to a leash under it, hovers over the ground and never
/// touches it, on every airframe, in still air and in wind; a land from there touches down and
/// disarms (#1104).
#[test]
fn a_waypoint_at_the_ground_hovers_until_a_land() {
    const LAND_AT_S: f32 = 60.0;
    let asks: [(f32, Asks); 2] = [
        (0.0, |t| {
            waypoint_at(0.0, if t < LOW_AT_S { 3.0 } else { 0.0 })
        }),
        (-0.9, |t| {
            waypoint_at(0.0, if t < LOW_AT_S { 3.0 } else { -0.9 })
        }),
    ];
    for (name, craft, holds_in_mps) in crafts() {
        for (waypoint_m, asks) in asks {
            for wind_mps in [Vec2::zeros(), holds_in_mps] {
                for seed in SEEDS {
                    let flown = craft.fly(&Flight {
                        asks,
                        wind: Wind {
                            steady_mps: wind_mps.push(0.0),
                            gust: None,
                        },
                        seed,
                        from_s: LOW_AT_S + 10.0,
                        ..Flight::default()
                    });
                    let case =
                        format!("{name}, {waypoint_m} m, {wind_mps} m/s, {seed:?}: {flown:?}");
                    check!(flown.lowest_m > LOWEST_M, "{case}");
                    check!(flown.highest_m < HELD_M, "{case}");
                    check!(flown.idle_in_air_s == 0.0, "{case}");
                }
            }
        }
        for seed in SEEDS {
            let flown = craft.fly(&Flight {
                asks: |t| match t {
                    ..LOW_AT_S => waypoint_at(0.0, 3.0),
                    ..LAND_AT_S => waypoint_at(0.0, 0.0),
                    _ => land(),
                },
                seed,
                from_s: LAND_AT_S,
                end_s: LAND_AT_S + DISARMED_AFTER_S,
                ..Flight::default()
            });
            check!(flown.touched_s.is_some(), "{name}, {seed:?}: {flown:?}");
            check!(
                flown.touched_mps < TOUCHDOWN_MPS,
                "{name}, {seed:?}: {flown:?}"
            );
            check!(!flown.armed_at_end, "{name}, {seed:?}: {flown:?}");
        }
    }
}

/// Highest the Alia ends a fast leg, in m: it swings 6 m back through the waypoint, which reads as
/// the wind dragging it off, and climbs. It ends at 1.5 m, 1.7 m at most on 48 `FusionNav` flights.
const SWUNG_M: f32 = 2.0;

/// A fast leg to a waypoint at the ground's height, with no cruise speed cap, comes down on its
/// slope clear of the ground, and hovers there, never idling in the air: from 3 m and 100 m away it
/// flies level at first, and from 20 m and 50 m away it arrives high (#720, #726, #1104).
#[test]
fn a_fast_leg_to_the_ground_stays_clear_of_it() {
    let legs: [(&str, Asks); 2] = [
        ("100 m from 3 m", |t| match t {
            ..LOW_AT_S => waypoint_at(0.0, 3.0),
            _ => waypoint_at(100.0, 0.0),
        }),
        ("50 m from 20 m", |t| match t {
            ..LOW_AT_S => waypoint_at(0.0, 20.0),
            _ => waypoint_at(50.0, 0.0),
        }),
    ];
    for (name, craft, _) in crafts() {
        for (leg, asks) in legs {
            let flown = craft.fly(&Flight {
                asks,
                end_s: 120.0,
                ..Flight::default()
            });
            check!(flown.lowest_m > LOWEST_M, "{name}, {leg}: {flown:?}");
            let end_m = if name == "alia250" { SWUNG_M } else { HELD_M };
            check!(flown.end_m < end_m, "{name}, {leg}: {flown:?}");
            check!(flown.idle_in_air_s == 0.0, "{name}, {leg}: {flown:?}");
        }
    }
}

/// Highest a takeoff to 0.6 m goes, in m: measured 1.0 over 24 seeds on every airframe (#1104).
const LOW_TAKEOFF_M: f32 = 1.2;

/// A takeoff to a low waypoint overshoots it and settles there: that isn't a touch, so it doesn't
/// raise the hover, on an estimate that has just started too. Each seed read as one on at least one
/// airframe before the target had to stand first (#1104).
#[test]
fn a_takeoff_to_a_low_waypoint_stays_low() {
    let asks: [(f32, Asks); 2] = [
        (0.3, |_| waypoint_at(0.0, 0.3)),
        (0.6, |_| waypoint_at(0.0, 0.6)),
    ];
    for (name, craft, _) in crafts() {
        for (waypoint_m, asks) in asks {
            for seed in [None, Some(2), Some(9), Some(10), Some(15), Some(17)] {
                let flown = craft.fly(&Flight {
                    asks,
                    seed,
                    from_s: ARM_AT_S,
                    ..Flight::default()
                });
                let case = format!("{name}, {waypoint_m} m, {seed:?}: {flown:?}");
                check!(flown.highest_m < LOW_TAKEOFF_M, "{case}");
                // Under about 0.3 m, a height that reads a little high keeps it on the ground.
                check!(flown.end_m > LOWEST_M || waypoint_m < 0.5, "{case}");
            }
        }
    }
}

/// A vehicle that arrives low from a fast leg with its altitude loop still holding up against a
/// downforce eases down to its target too slowly to look like flying: that isn't a touch either.
/// RealFlight's QuadCopterX flies such a leg at 0.91 of thrust and hovers at 0.66; the sim's air has
/// no such downforce, so sinking air that fades on arrival stands in for it (#1104).
#[test]
fn a_slow_arrival_from_a_fast_leg_is_not_a_touch() {
    for (name, craft, _) in crafts() {
        if !matches!(craft, Craft::Copter(_)) {
            continue;
        }
        for seed in SEEDS {
            let flown = craft.fly(&Flight {
                asks: |t| match t {
                    ..LOW_AT_S => waypoint_at(0.0, 3.0),
                    _ => waypoint_at(100.0, 0.0),
                },
                wind: Wind {
                    steady_mps: Vec3::zeros(),
                    gust: Some(Gust {
                        start_s: LOW_AT_S,
                        duration_s: 12.0,
                        peak_mps: Vec3::new(0.0, 0.0, -8.0),
                    }),
                },
                seed,
                from_s: LOW_AT_S + 25.0,
                end_s: LOW_AT_S + 45.0,
                ..Flight::default()
            });
            check!(flown.highest_m < HELD_M, "{name}, {seed:?}: {flown:?}");
            check!(flown.lowest_m > LOWEST_M, "{name}, {seed:?}: {flown:?}");
        }
    }
}

/// Highest a vehicle that climbed off ground higher than known hovers over it, in m: the 0.5 m
/// clearance, the height it touched at reading up to 0.4 m high, and the estimate's wander.
const RAISED_M: f32 = 1.5;

/// How long after a hard touch a vehicle is clear of the ground, in s: measured 2.3 at most, half
/// again as margin.
const CLEAR_AFTER_S: f32 = 3.5;

/// On ground 0.7 to 1.5 m higher than known, a vehicle sent to hold a waypoint at the known ground
/// touches, climbs off without idling, and hovers over where it touched; a land from there touches
/// down and disarms (#1104). On `FusionNav` the height reads up to half a meter off after the
/// touch, so it can meet the ground again, and it hovers clear once that settles: none of 432 such
/// flights was on the ground 55 s after the waypoint went low, against 38 at 25 s.
#[test]
fn an_accidental_touch_climbs_off_until_a_land() {
    const LAND_AT_S: f32 = 60.0;
    for (name, craft, _) in crafts() {
        for off_m in [0.7, 1.0, 1.5] {
            for seed in SEEDS {
                let case = format!("{name}, ground {off_m} m higher, {seed:?}");
                let hover: Asks = |t| waypoint_at(0.0, if t < LOW_AT_S { 3.0 } else { 0.0 });
                let touch = craft.fly(&Flight {
                    asks: hover,
                    misreads: ground_off(off_m),
                    seed,
                    end_s: LAND_AT_S,
                    ..Flight::default()
                });
                check!(touch.touched_s.is_some(), "{case}: {touch:?}");
                check!(touch.idle_s == None, "{case}: {touch:?}");
                let settled = craft.fly(&Flight {
                    asks: hover,
                    misreads: ground_off(off_m),
                    seed,
                    from_s: LAND_AT_S + 25.0,
                    end_s: LAND_AT_S + 30.0,
                    ..Flight::default()
                });
                check!(settled.lowest_m > LOWEST_M, "{case}: {settled:?}");
                check!(settled.highest_m < RAISED_M, "{case}: {settled:?}");

                let landed = craft.fly(&Flight {
                    asks: |t| match t {
                        ..LOW_AT_S => waypoint_at(0.0, 3.0),
                        ..LAND_AT_S => waypoint_at(0.0, 0.0),
                        _ => land(),
                    },
                    misreads: ground_off(off_m),
                    seed,
                    from_s: LAND_AT_S,
                    end_s: LAND_AT_S + DISARMED_AFTER_S,
                    ..Flight::default()
                });
                check!(landed.touched_mps < TOUCHDOWN_MPS, "{case}: {landed:?}");
                check!(landed.touched_s.is_some(), "{case}: {landed:?}");
                check!(!landed.armed_at_end, "{case}: {landed:?}");
            }
        }
    }
}

/// A vehicle that comes down hard on ground 0.7 m higher than known climbs off it once it has rested
/// there for the touchdown hold, without the 10 s its target would take to settle: it is clear of
/// the ground from [`CLEAR_AFTER_S`] after the touch (#1104). On the true state, since the
/// estimate's height can be off enough after a touch to meet the ground again.
#[test]
fn a_hard_touch_climbs_off_at_once() {
    for (name, craft, _) in crafts() {
        let fly = |from_s, end_s| {
            craft.fly(&Flight {
                asks: |t| waypoint_at(0.0, if t < LOW_AT_S { 3.0 } else { 0.0 }),
                misreads: ground_off(0.7),
                from_s,
                end_s,
                ..Flight::default()
            })
        };
        let touch = fly(LOW_AT_S, 60.0);
        let Some(touched_s) = touch.touched_s else {
            check!(false, "{name}: {touch:?}");
            continue;
        };
        let clear = fly(touched_s + CLEAR_AFTER_S, touched_s + 9.0);
        check!(clear.lowest_m > LOWEST_M, "{name}: {clear:?}");
    }
}

/// Farthest the wind drags a multirotor along ground it brushes, in m: measured 9.8 on the Quail,
/// against 35 (quad_x) to 104 (heavy_quad) with nothing answering the drag.
const DRAGGED_M: f32 = 15.0;

/// On ground as high as its hover, where a vehicle standing on it can't be told from one hovering,
/// 6 m/s of wind drags a multirotor off its waypoint only until it climbs off (#1104). On the true
/// state: on the estimate the sim's flat ground levels a vehicle its estimate doesn't (#1114).
#[test]
fn wind_that_drags_a_vehicle_along_the_ground_lifts_it_off() {
    for (name, craft, _) in crafts() {
        if !matches!(craft, Craft::Copter(_)) {
            continue;
        }
        for wind_mps in [Vec3::new(-6.0, 0.0, 0.0), Vec3::new(0.0, 6.0, 0.0)] {
            let flown = craft.fly(&Flight {
                asks: |t| waypoint_at(0.0, if t < LOW_AT_S { 3.0 } else { 0.0 }),
                misreads: ground_off(0.5),
                wind: Wind {
                    steady_mps: wind_mps,
                    gust: None,
                },
                end_s: 90.0,
                ..Flight::default()
            });
            check!(
                flown.farthest_m < DRAGGED_M,
                "{name}, {wind_mps}: {flown:?}"
            );
        }
    }
}

/// Highest a low hover goes in rising air or on a height drifting high, in m: the 2 m of raises, the
/// 0.5 m clearance, and the height estimate's wander. The multirotors and quadplanes ended 8,640
/// flights through rising air at most 2.43 m high (#1104).
const RAISED_MOST_M: f32 = 3.2;

/// A height that drifts high brings a low hover down to the ground again and again: each touch
/// climbs off, until the raises reach their most, and then it idles and stays down (#1104).
#[test]
fn a_height_drifting_high_does_not_raise_a_low_hover_without_end() {
    for (name, craft, _) in crafts() {
        for seed in SEEDS {
            let flown = craft.fly(&Flight {
                asks: |t| waypoint_at(0.0, if t < LOW_AT_S { 3.0 } else { 0.0 }),
                misreads: Rc::new(|t, _| 0.1 * (t - LOW_AT_S - 10.0).clamp(0.0, 40.0)),
                seed,
                from_s: LOW_AT_S + 10.0,
                end_s: 120.0,
                ..Flight::default()
            });
            check!(flown.touched_s.is_some(), "{name}, {seed:?}: {flown:?}");
            check!(
                flown.highest_m < RAISED_MOST_M,
                "{name}, {seed:?}: {flown:?}"
            );
            check!(flown.idle_s.is_some(), "{name}, {seed:?}: {flown:?}");
            check!(flown.idle_in_air_s == 0.0, "{name}, {seed:?}: {flown:?}");
        }
    }
}

/// Armed on the ground under a waypoint at its height, the vehicle stays idle, whichever way its
/// height drifts, on every airframe (#1104).
#[test]
fn a_drifting_height_before_takeoff_lifts_nothing_off() {
    for (name, craft, _) in crafts() {
        for drift_mps in [-0.05_f32, 0.05] {
            for seed in SEEDS {
                let flown = craft.fly(&Flight {
                    asks: |_| waypoint_at(0.0, 0.0),
                    misreads: Rc::new(move |t, _| drift_mps * (t - 5.0).clamp(0.0, 30.0)),
                    seed,
                    from_s: ARM_AT_S,
                    end_s: 45.0,
                    ..Flight::default()
                });
                let case = format!("{name}, {drift_mps} m/s, {seed:?}: {flown:?}");
                check!(flown.armed_at_end, "{case}");
                check!(flown.highest_m < DOWN_M, "{case}");
                check!(flown.idle_s.is_some_and(|s| s < ARM_AT_S + 0.1), "{case}");
            }
        }
    }
}

/// Rising air that holds a low hover up can look like the ground, so the vehicle may climb, by no
/// more than the most raise, but it never idles in the air: through steady updrafts and short ones,
/// over ground at its known height and lower, and with its height misread meanwhile (#1104).
#[test]
fn rising_air_over_a_low_waypoint_never_idles_in_the_air() {
    for (name, craft, _) in crafts() {
        for (up_mps, for_s) in [
            (1.0, 20.0),
            (2.0, 20.0),
            (4.0, 20.0),
            (4.0, 3.0),
            (6.0, 3.0),
        ] {
            for (ground_m, blip_m) in [(0.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0)] {
                for seed in SEEDS {
                    let ground = ground_off(ground_m);
                    let flown = craft.fly(&Flight {
                        asks: |t| waypoint_at(0.0, if t < LOW_AT_S { 3.0 } else { 0.0 }),
                        misreads: Rc::new(move |t, up_m| {
                            let blip = (46.0..46.5).contains(&t);
                            ground(t, up_m) + if blip { blip_m } else { 0.0 }
                        }),
                        wind: Wind {
                            steady_mps: Vec3::new(-1.5, 0.0, 0.0),
                            gust: Some(Gust {
                                start_s: 45.0,
                                duration_s: for_s,
                                peak_mps: Vec3::new(0.0, 0.0, up_mps),
                            }),
                        },
                        seed,
                        from_s: 44.0,
                        end_s: 70.0,
                    });
                    check!(
                        flown.idle_in_air_s == 0.0,
                        "{name}, {up_mps} m/s for {for_s} s, ground {ground_m} m, blip {blip_m} m, {seed:?}: {flown:?}"
                    );
                    // The updraft itself lifts a tailsitter's wing; over lower ground the hover is
                    // as much higher.
                    if !matches!(craft, Craft::Tailsitter(_)) {
                        check!(
                            flown.end_m < RAISED_MOST_M - ground_m,
                            "{name}, {up_mps} m/s for {for_s} s, ground {ground_m} m, blip {blip_m} m, {seed:?}: {flown:?}"
                        );
                    }
                }
            }
        }
    }
}
