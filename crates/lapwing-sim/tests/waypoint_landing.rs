//! Landing on a waypoint, not with a land: a copter, or a VTOL on its lift rotors, idles once the
//! ground stops it, on the true state and on the board's estimate, with its height reading wrong
//! or the ground lower than where it armed (#1090).

mod common;

use lapwing::estimation::fusion_nav::FusionNav;
use lapwing::estimation::synthetic::{SensorModel, SensorModelConfig};
use lapwing::guidance::copter::CopterGuidance;
use lapwing::guidance::vtol::QuadPlaneGuidance;
use lapwing::stabilizers::copter::CopterStabilizer;
use lapwing::stabilizers::vtol::QuadPlaneStabilizer;
use lapwing::{
    Actuator, Command, Commander, ControlInput, FlightLoop, FlyOn, Guidance, Mixer, Sensed,
    Stabilizer, StateSource, Vec3, VehicleState, WaypointCommand,
};

use assert2::check;
use lapwing_sim::{Gust, SimCopter, SimQuadPlane, Wind, airframes};

use common::TICK;
use common::valley::{Misreads, dips};

/// When a flight comes down from its first waypoint, in s: settled there by then.
const DOWN_AT_S: f32 = 30.0;

/// When the height reading starts to drift, or the ground to rise or fall away, and for how long,
/// in s.
const DRIFT_S: (f32, f32) = (12.0, 8.0);

/// Longest from touching the ground on the true state to idling there, in s: a target sinking the
/// ground margin (0.25 m) at the 0.7 m/s land speed takes 0.36 s, then the 1 s hold. Measured
/// 1.4 s at most, and a tenth of margin.
const IDLES_WITHIN_S: f32 = 1.54;

/// Seeds of the estimate's sensors each landing flies.
const SEEDS: std::ops::Range<u64> = 0..5;

/// What flies.
#[derive(Clone, Copy, Debug)]
enum Craft {
    QuadX,
    QuailX4,
    QuadPlane,
}

/// The state a flight flies on.
#[derive(Clone, Copy, Debug)]
enum State {
    Truth,
    /// `FusionNav`'s estimate of default sensors with this seed.
    Estimate(u64),
}

/// Arms at 1.5 s and flies the waypoint `altitude_m` gives for the time since the start, in s.
struct Waypoints<A> {
    altitude_m: A,
    elapsed_s: f32,
}

impl<A: FnMut(f32) -> f32> Commander for Waypoints<A> {
    fn next_command(&mut self, dt: f32, _state: &VehicleState) -> Command {
        self.elapsed_s += dt;
        let waypoint = WaypointCommand {
            altitude_m: (self.altitude_m)(self.elapsed_s),
            ..Default::default()
        };
        Command::new(self.elapsed_s >= 1.5, ControlInput::Waypoint(waypoint))
    }
}

/// How a flight ended after it came down from its first waypoint.
#[derive(Clone, Copy, Debug, Default)]
struct Landed {
    touched_s: Option<f32>,
    /// When it began the idle it ended in, on the ground.
    idle_from_s: Option<f32>,
    /// Longest it idled over 0.1 m up, in s.
    idle_in_air_s: f32,
    idling_in_air_s: f32,
    /// Highest over the ground after its first idle, in m.
    highest_m: f32,
}

impl Landed {
    fn see(&mut self, now_s: f32, height_m: f32, idle: bool) {
        if height_m < 0.02 {
            self.touched_s.get_or_insert(now_s);
        }
        if self.idle_from_s.is_some() {
            self.highest_m = self.highest_m.max(height_m);
        }
        if idle && height_m < 0.05 {
            self.idle_from_s.get_or_insert(now_s);
        } else {
            self.idle_from_s = None;
        }
        self.idling_in_air_s = if idle && height_m > 0.1 {
            self.idling_in_air_s + TICK.as_secs_f32()
        } else {
            0.0
        };
        self.idle_in_air_s = self.idle_in_air_s.max(self.idling_in_air_s);
    }

    /// Seconds from touchdown to the idle it ended in.
    fn idles_after_s(&self) -> Option<f32> {
        Some(self.idle_from_s? - self.touched_s?)
    }
}

/// A landing on a waypoint.
struct Landing<A, F> {
    craft: Craft,
    state: State,
    wind: Wind,
    /// The waypoint's altitude, in m, for the time since the start, in s.
    altitude_m: A,
    /// How far off the height reads, in m, for the time in s and the true height in m: also how
    /// ground higher (positive) or lower than where it armed looks, for the sim's ground is flat.
    reads_off_m: F,
    end_s: f32,
}

impl<A: FnMut(f32) -> f32, F: FnMut(f32, f32) -> f32> Landing<A, F> {
    fn fly(self) -> Landed {
        match self.craft {
            Craft::QuadX => self.fly_copter(airframes::quad_x()),
            Craft::QuailX4 => self.fly_copter(airframes::quail_x4()),
            Craft::QuadPlane => {
                let airframe = airframes::quadplane();
                let vehicle = SimQuadPlane::new(airframe.model, &airframe.mixer)
                    .expect("valid airframe")
                    .with_wind(self.wind);
                self.fly_on(
                    vehicle,
                    QuadPlaneGuidance::new(airframe.guidance),
                    QuadPlaneStabilizer::new(airframe.stabilizer),
                    airframe.mixer,
                )
            }
        }
    }

    fn fly_copter(self, airframe: airframes::Airframe) -> Landed {
        let vehicle = SimCopter::new(airframe.model, &airframe.mixer)
            .expect("valid airframe")
            .with_wind(self.wind);
        self.fly_on(
            vehicle,
            CopterGuidance::new(airframe.guidance),
            CopterStabilizer::new(airframe.stabilizer),
            airframe.mixer,
        )
    }

    fn fly_on<V, G, S, M>(self, vehicle: V, guidance: G, stabilizer: S, mixer: M) -> Landed
    where
        V: StateSource + Actuator,
        G: Guidance,
        S: Stabilizer,
        M: Mixer,
    {
        let (seed, fly_on) = match self.state {
            State::Truth => (0, FlyOn::Truth),
            State::Estimate(seed) => (seed, FlyOn::Estimate),
        };
        let sensors = SensorModelConfig {
            seed,
            ..Default::default()
        };
        let vehicle = Sensed::new(
            Misreads::new(vehicle, self.reads_off_m),
            SensorModel::new(sensors),
            FusionNav::default(),
            fly_on,
        );
        let commander = Waypoints {
            altitude_m: self.altitude_m,
            elapsed_s: 0.0,
        };
        let mut flight_loop = FlightLoop::new(commander, vehicle, guidance, stabilizer, mixer, ());
        flight_loop.prime();
        let mut landed = Landed::default();
        for tick in 1..=common::ticks(self.end_s) {
            flight_loop.step(TICK);
            let now_s = common::seconds(tick);
            if now_s > DOWN_AT_S + 1.0 {
                let height_m = flight_loop.vehicle().vehicle().truth_m();
                landed.see(now_s, height_m, flight_loop.setpoint().idle());
            }
        }
        landed
    }
}

/// A steady headwind, and air rising at `up_mps`.
fn wind(head_mps: f32, up_mps: f32) -> Wind {
    Wind {
        steady_mps: Vec3::new(-head_mps, 0.0, up_mps),
        gust: None,
    }
}

/// `to_m` reached over `(from, over)` s.
fn ramp((from_s, over_s): (f32, f32), to_m: f32) -> impl Fn(f32) -> f32 {
    move |now_s| to_m * ((now_s - from_s) / over_s).clamp(0.0, 1.0)
}

/// The waypoint `first_m` up, then at `then_m` from [`DOWN_AT_S`].
fn steps_down(first_m: f32, then_m: f32) -> impl Fn(f32) -> f32 {
    move |now_s| if now_s < DOWN_AT_S { first_m } else { then_m }
}

/// The true state and [`SEEDS`] of the estimate.
fn states() -> impl Iterator<Item = State> {
    std::iter::once(State::Truth).chain(SEEDS.map(State::Estimate))
}

/// On the true state, a waypoint landing idles as soon as a land would, on a waypoint from 0.2 m
/// over the takeoff height to 0.9 m under it, with the height reading up to 0.6 m high since
/// arming or dipping as it touches down.
#[test]
fn a_waypoint_landing_idles_as_a_land_does() {
    let off = |drift_m: f32, dip_m: f32| {
        let (drift, mut dips) = (ramp(DRIFT_S, drift_m), dips(dip_m, DOWN_AT_S));
        move |now_s, height_m| drift(now_s) + dips(now_s, height_m)
    };
    // (waypoint m, reads off m, dips m, idles within s of touchdown: the dip's 0.5 s on top)
    for (to_m, drift_m, dip_m, within_s) in [
        (0.2, 0.0, 0.0, IDLES_WITHIN_S),
        (0.0, 0.0, 0.0, IDLES_WITHIN_S),
        (-0.24, 0.0, 0.0, IDLES_WITHIN_S),
        (-0.26, 0.0, 0.0, IDLES_WITHIN_S),
        (-0.5, 0.0, 0.0, IDLES_WITHIN_S),
        (-0.9, 0.0, 0.0, IDLES_WITHIN_S),
        (0.0, 0.3, 0.0, IDLES_WITHIN_S),
        (0.0, 0.6, 0.0, IDLES_WITHIN_S),
        (0.0, 0.0, 0.3, IDLES_WITHIN_S + 0.5),
        (0.0, 0.0, 0.8, IDLES_WITHIN_S + 0.5),
        (-0.4, 0.0, 0.3, IDLES_WITHIN_S + 0.5),
        (-0.4, 0.0, 0.8, IDLES_WITHIN_S + 0.5),
    ] {
        let landed = Landing {
            craft: Craft::QuadX,
            state: State::Truth,
            wind: wind(0.0, 0.0),
            altitude_m: steps_down(5.0, to_m),
            reads_off_m: off(drift_m, dip_m),
            end_s: 50.0,
        }
        .fly();
        check!(
            landed.idles_after_s().is_some_and(|s| s < within_s),
            "{to_m} m, reads {drift_m} m off, dips {dip_m} m: {landed:?}"
        );
    }
}

/// With its height reading low since arming, or the ground that much lower than where it armed,
/// which look the same to it, a vehicle landed on a waypoint at the takeoff height or 0.4 m under
/// it idles, and stays down when the reading comes back up.
#[test]
fn a_waypoint_landing_on_lower_ground_idles() {
    for craft in [Craft::QuadX, Craft::QuailX4, Craft::QuadPlane] {
        for to_m in [0.0, -0.4] {
            for low_m in [0.1, 0.2, 0.3] {
                for state in states() {
                    let (low, back) = (ramp(DRIFT_S, -low_m), ramp((65.0, 5.0), low_m));
                    let landed = Landing {
                        craft,
                        state,
                        wind: wind(0.0, 0.0),
                        altitude_m: steps_down(6.0, to_m),
                        reads_off_m: |now_s, _| low(now_s) + back(now_s),
                        end_s: 80.0,
                    }
                    .fly();
                    let row = format!("{craft:?}, {state:?}, to {to_m} m, {low_m} m low");
                    check!(
                        landed.idle_from_s.is_some_and(|s| s < 60.0),
                        "{row}: {landed:?}"
                    );
                    check!(landed.highest_m < 0.05, "{row}: {landed:?}");
                }
            }
        }
    }
}

/// Standing on ground 0.2 or 0.4 m lower than where it armed, a vehicle takes off for a waypoint
/// 0.3 m over where it armed on the true state, and 0.4 m over it on the estimate, and lands again
/// on a waypoint at the takeoff height.
#[test]
fn a_vehicle_takes_off_from_lower_ground_and_lands_there_again() {
    const UP_S: f32 = 60.0;
    const DOWN_AGAIN_S: f32 = 80.0;
    for craft in [Craft::QuadX, Craft::QuadPlane] {
        for low_m in [0.2, 0.4] {
            for state in states() {
                let up_m = if matches!(state, State::Truth) {
                    0.3
                } else {
                    0.4
                };
                let mut highest_m = 0.0_f32;
                let low = ramp(DRIFT_S, -low_m);
                let landed = Landing {
                    craft,
                    state,
                    wind: wind(0.0, 0.0),
                    altitude_m: |now_s| match now_s {
                        UP_S..DOWN_AGAIN_S => up_m,
                        DOWN_AT_S.. => 0.0,
                        _ => 6.0,
                    },
                    reads_off_m: |now_s, height_m: f32| {
                        if (UP_S..DOWN_AGAIN_S).contains(&now_s) {
                            highest_m = highest_m.max(height_m);
                        }
                        low(now_s)
                    },
                    end_s: 120.0,
                }
                .fly();
                let row = format!("{craft:?}, {state:?}, {low_m} m low: up {highest_m} m");
                check!(highest_m > 0.5 * (up_m + low_m), "{row}: {landed:?}");
                check!(
                    landed.idle_from_s.is_some_and(|s| s > UP_S),
                    "{row}: {landed:?}"
                );
            }
        }
    }
}

/// On ground it hasn't stood on, 5 m over where it armed, a copter idles on a waypoint stepped
/// 0.4 m or more under it, also when the estimate's noise brings its height within the ground
/// margin (0.25 m) of the waypoint for a moment. A vehicle that counted as arrived there, asked
/// down no more, stood flying in 302 of 384 landings at 0.4 m (#1088).
#[test]
fn a_waypoint_a_little_under_unknown_ground_lands() {
    for craft in [Craft::QuadX, Craft::QuailX4] {
        for under_m in [0.4, 0.5, 0.7] {
            for state in states() {
                let hill = ramp(DRIFT_S, 5.0);
                let landed = Landing {
                    craft,
                    state,
                    wind: wind(0.0, 0.0),
                    altitude_m: steps_down(8.0, 5.0 - under_m),
                    reads_off_m: |now_s, _| hill(now_s),
                    end_s: 75.0,
                }
                .fly();
                let row = format!("{craft:?}, {state:?}, {under_m} m under");
                check!(landed.idle_from_s.is_some(), "{row}: {landed:?}");
            }
        }
    }
}

/// One height reading 20 m low, or not finite, on the way down doesn't keep a vehicle from
/// landing, on the ground it armed on or 2 m over the waypoint on ground it hasn't stood on.
#[test]
fn one_wrong_height_does_not_keep_a_vehicle_from_landing() {
    for craft in [Craft::QuadX, Craft::QuadPlane] {
        for (hill_m, to_m) in [(0.0, 0.0), (0.0, -3.0), (5.0, 3.0)] {
            for wrong_m in [-20.0, f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
                for state in [State::Truth, State::Estimate(0)] {
                    let hill = ramp(DRIFT_S, hill_m);
                    let mut wrong = false;
                    let landed = Landing {
                        craft,
                        state,
                        wind: wind(0.0, 0.0),
                        altitude_m: steps_down(8.0, to_m),
                        reads_off_m: |now_s, _| {
                            let now = now_s > DOWN_AT_S + 0.5 && !wrong;
                            wrong |= now;
                            hill(now_s) + if now { wrong_m } else { 0.0 }
                        },
                        end_s: 75.0,
                    }
                    .fly();
                    let row = format!("{craft:?}, {state:?}, {hill_m} m to {to_m} m, {wrong_m} m");
                    check!(landed.idle_from_s.is_some(), "{row}: {landed:?}");
                }
            }
        }
    }
}

/// Landed on a waypoint in a breeze its wing may carry it in, a small quadplane idles on the
/// estimate too, which has no airspeed to tell it the wing may.
#[test]
fn a_quadplanes_waypoint_landing_in_a_breeze_idles() {
    for to_m in [0.0, -0.4] {
        for head_mps in [5.0, 8.0, 12.0] {
            for state in states() {
                let landed = Landing {
                    craft: Craft::QuadPlane,
                    state,
                    wind: wind(head_mps, 0.0),
                    altitude_m: steps_down(6.0, to_m),
                    reads_off_m: |_, _| 0.0,
                    end_s: 75.0,
                }
                .fly();
                let row = format!("{state:?}, to {to_m} m in {head_mps} m/s");
                check!(landed.idle_from_s.is_some(), "{row}: {landed:?}");
            }
        }
    }
}

/// Over ground 5 m lower than where it armed, rising air that holds a vehicle near its waypoint
/// at the takeoff height doesn't idle it for longer than PX4's land detector takes to read a free
/// fall.
#[test]
fn a_waypoint_at_the_takeoff_height_over_lower_ground_does_not_idle_in_the_air() {
    /// PX4's `MulticopterLandDetector` free-fall hysteresis, 0.3 s, and 0.15 s for the estimate.
    /// Measured 0.26 s on the true state and 0.43 s on the estimate.
    const MOST_IDLE_S: f32 = 0.45;
    for craft in [Craft::QuadX, Craft::QuailX4, Craft::QuadPlane] {
        for to_m in [0.0, -0.4] {
            for up_mps in [4.0, 9.0] {
                for state in [State::Truth, State::Estimate(0), State::Estimate(1)] {
                    let low = ramp(DRIFT_S, -5.0);
                    let landed = Landing {
                        craft,
                        state,
                        wind: Wind {
                            steady_mps: Vec3::new(-3.0, 0.0, 0.0),
                            gust: Some(Gust {
                                start_s: 50.0,
                                duration_s: 15.0,
                                peak_mps: Vec3::new(0.0, 0.0, up_mps),
                            }),
                        },
                        altitude_m: steps_down(5.0, to_m),
                        reads_off_m: |now_s, _| low(now_s),
                        end_s: 90.0,
                    }
                    .fly();
                    let row = format!("{craft:?}, {state:?}, to {to_m} m, {up_mps} m/s up");
                    check!(landed.idle_in_air_s < MOST_IDLE_S, "{row}: {landed:?}");
                    check!(landed.touched_s.is_none(), "{row}: {landed:?}");
                }
            }
        }
    }
}
