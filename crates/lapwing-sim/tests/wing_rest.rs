//! A quadplane landed in a wind its wing may carry it in stays armed, and rests: level, its loops
//! wound down, until it is asked up or its thrust or motion says it flies (#1068), whether a land
//! or a waypoint took it down (#1090).

mod common;

use std::time::Duration;

use assert2::check;
use lapwing::controllers::Gains;
use lapwing::guidance::vtol::QuadPlaneGuidance;
use lapwing::stabilizers::vtol::QuadPlaneStabilizer;
use lapwing::{
    Actuator, ActuatorCommand, Command, Commander, ControlInput, FlightLoop, Guidance, LandCommand,
    StateSource, TelemetryPublisher, TelemetryRecord, Vec2, Vec3, VehicleState, WaypointCommand,
    euler_angles,
};
use lapwing_sim::airframes::{self, QuadPlaneAirframe};
use lapwing_sim::{SimQuadPlane, Wind};

use common::TICK;
use common::valley::{Misreads, dips};

/// When the commander asks for the land, in s: settled in its hover by then.
const LAND_AT_S: f32 = 30.0;

/// How long after touchdown a rest has begun, in s: the 1 s hold, once the altitude loop's thrust
/// has run down to nothing. Measured 2.3 s at most.
const RESTS_WITHIN_S: f32 = 4.0;

/// Most moment, and motor command, of a resting vehicle, normalized. Asked to stay level with its
/// integrals held, it has nothing to push against on level ground: measured under 1e-6.
const MOST_RESTING_MOMENT: f32 = 0.05;

/// What takes a vehicle down to the ground.
#[derive(Clone, Copy, Debug)]
enum Descent {
    Land,
    /// A waypoint this high, in m.
    Waypoint(f32),
}

/// Arms at [`ARM_S`], hovers `hover_m` up over the origin, comes down `off_m` north and east of it
/// at [`LAND_AT_S`], and climbs back at `up_at_s`.
struct LandsOff {
    hover_m: f32,
    descent: Descent,
    off_m: f32,
    up_at_s: f32,
    elapsed_s: f32,
}

const ARM_S: f32 = 1.5;
const HOVER_M: f32 = 10.0;

impl Commander for LandsOff {
    fn next_command(&mut self, dt: f32, _state: &VehicleState) -> Command {
        self.elapsed_s += dt;
        let down = (LAND_AT_S..self.up_at_s).contains(&self.elapsed_s);
        let position_m = Vec2::new(self.off_m, self.off_m);
        let input = match self.descent {
            Descent::Land if down => ControlInput::Land(LandCommand { position_m }),
            Descent::Waypoint(altitude_m) if down => ControlInput::Waypoint(WaypointCommand {
                position_m,
                altitude_m,
                ..Default::default()
            }),
            _ => ControlInput::Waypoint(WaypointCommand {
                altitude_m: self.hover_m,
                ..Default::default()
            }),
        };
        Command::new(self.elapsed_s >= ARM_S, input)
    }
}

/// When an airspeed reading starts to swing, in s: the vehicle has rested a while by then.
const GUSTS_FROM_S: f32 = 65.0;

/// `inner`, its airspeed reading swinging 4 m/s either side of `about_mps` every 1.6 s from
/// [`GUSTS_FROM_S`] on, if set.
struct Gusty<V> {
    inner: V,
    about_mps: Option<f32>,
    elapsed_s: f32,
}

impl<V: StateSource> StateSource for Gusty<V> {
    fn state(&mut self, dt: Duration) -> VehicleState {
        let mut state = self.inner.state(dt);
        self.elapsed_s += dt.as_secs_f32();
        if let Some(about_mps) = self.about_mps
            && self.elapsed_s > GUSTS_FROM_S
        {
            let swing = (self.elapsed_s * std::f32::consts::TAU / 1.6).sin();
            state.airspeed_mps = Some(about_mps + 4.0 * swing);
        }
        state
    }
}

impl<V: Actuator> Actuator for Gusty<V> {
    fn actuate(&mut self, command: &ActuatorCommand) {
        self.inner.actuate(command);
    }
}

/// The largest moment and motor command since last cleared.
#[derive(Clone, Default)]
struct Peaks(std::rc::Rc<std::cell::Cell<(f32, f32)>>);

impl TelemetryPublisher for Peaks {
    fn publish(&mut self, record: &TelemetryRecord) {
        let (moment, motor) = self.0.get();
        let motors = record.actuators.motors[..4].iter().copied();
        self.0.set((
            moment.max(record.control.moments.amax()),
            motors.fold(motor, f32::max),
        ));
    }
}

/// The sim's Alia on the roll and pitch loops X-Plane's flies, on which that one reared up on its
/// gear (#1068).
fn xplanes_alia() -> QuadPlaneAirframe {
    let mut airframe = airframes::alia250();
    let hover = &mut airframe.stabilizer.hover;
    let rate_gains = |p| Gains { p, i: 0.2, d: 0.0 };
    hover.body_rate.roll_gains = rate_gains(1.52);
    hover.body_rate.pitch_gains = rate_gains(1.78);
    hover.body_rate.max_integral = 0.2;
    hover.attitude.roll_gains.i = 0.25;
    hover.attitude.pitch_gains.i = 0.15;
    airframe
}

/// A minute parked in a wind.
#[derive(Debug, Default)]
struct Parked {
    /// From touchdown to the first rest, in s.
    rests_after_s: Option<f32>,
    /// Times a rest ended.
    breaks: usize,
    /// From [`RESTS_WITHIN_S`] after touchdown on.
    most_moment: f32,
    most_motor: f32,
    /// Read landed at any time.
    read_landed: bool,
}

/// A landing in a wind.
#[derive(Clone, Copy)]
struct Landing {
    airframe: QuadPlaneAirframe,
    /// North, east, and up.
    wind_mps: Vec3,
    hover_m: f32,
    descent: Descent,
    off_m: f32,
    swings_about_mps: Option<f32>,
    dip_m: f32,
}

impl Landing {
    /// X-Plane's Alia landed on its target in a 23 m/s headwind.
    fn alia() -> Self {
        Self {
            airframe: xplanes_alia(),
            wind_mps: Vec3::new(-23.0, 0.0, 0.0),
            hover_m: HOVER_M,
            descent: Descent::Land,
            off_m: 0.0,
            swings_about_mps: None,
            dip_m: 0.0,
        }
    }
}

/// Flies `landing` and stays there a minute or more.
fn park(landing: Landing) -> Parked {
    let airframe = landing.airframe;
    let wind = Wind {
        steady_mps: landing.wind_mps,
        gust: None,
    };
    let vehicle = SimQuadPlane::new(airframe.model, &airframe.mixer)
        .expect("valid airframe")
        .with_wind(wind);
    let vehicle = Gusty {
        inner: Misreads::new(vehicle, dips(landing.dip_m, LAND_AT_S)),
        about_mps: landing.swings_about_mps,
        elapsed_s: 0.0,
    };
    let peaks = Peaks::default();
    let mut flight_loop = FlightLoop::new(
        LandsOff {
            hover_m: landing.hover_m,
            descent: landing.descent,
            off_m: landing.off_m,
            up_at_s: f32::INFINITY,
            elapsed_s: 0.0,
        },
        vehicle,
        QuadPlaneGuidance::new(airframe.guidance),
        QuadPlaneStabilizer::new(airframe.stabilizer),
        airframe.mixer,
        peaks.clone(),
    );
    flight_loop.prime();
    let mut parked = Parked::default();
    let mut touched_s = None;
    let mut was_idle = false;
    for tick in 1..=common::ticks(120.0) {
        flight_loop.step(TICK);
        let now_s = common::seconds(tick);
        if now_s < LAND_AT_S {
            continue;
        }
        if touched_s.is_none() && flight_loop.vehicle().inner.inner.on_ground() {
            touched_s = Some(now_s);
        }
        let Some(touched_s) = touched_s else { continue };
        let idle = flight_loop.setpoint().idle();
        if idle {
            parked.rests_after_s.get_or_insert(now_s - touched_s);
        }
        parked.breaks += usize::from(was_idle && !idle);
        was_idle = idle;
        parked.read_landed |= flight_loop.guidance().landed() == Some(true);
        if now_s - touched_s < RESTS_WITHIN_S {
            peaks.0.set((0.0, 0.0));
        }
    }
    (parked.most_moment, parked.most_motor) = peaks.0.get();
    parked
}

/// Landed in a 23 m/s wind, on its target and 5 m off it, X-Plane's Alia rests: nothing winds up,
/// though it never reads landed. Flying its waypoint there instead, its moments reach their limit
/// (#1068).
#[test]
fn a_quadplane_landed_in_a_strong_wind_rests() {
    for off_m in [0.0, 5.0] {
        let parked = park(Landing {
            off_m,
            ..Landing::alia()
        });
        check!(
            parked.rests_after_s.is_some_and(|s| s < RESTS_WITHIN_S),
            "{off_m} m off: {parked:?}"
        );
        check!(parked.breaks == 0, "{off_m} m off: {parked:?}");
        check!(
            parked.most_moment < MOST_RESTING_MOMENT,
            "{off_m} m off: {parked:?}"
        );
        check!(
            parked.most_motor < MOST_RESTING_MOMENT,
            "{off_m} m off: {parked:?}"
        );
        check!(!parked.read_landed, "{off_m} m off: {parked:?}");
    }
}

/// Landed on a waypoint at its takeoff height or a little under it, not with a land, a quadplane
/// rests as after a land: the Alia in a strong wind, and a small one in a breeze. A height reading
/// that dips as it touches down doesn't keep it from it (#1090).
#[test]
fn a_quadplane_landed_on_a_waypoint_in_a_wind_rests() {
    let alia = |wind_mps: f32, up_mps| Landing {
        wind_mps: Vec3::new(-wind_mps, 0.0, up_mps),
        ..Landing::alia()
    };
    // Its wing may carry it from 4.5 m/s.
    let small = |wind_mps: f32, up_mps| Landing {
        airframe: airframes::quadplane(),
        wind_mps: Vec3::new(-wind_mps, 0.0, up_mps),
        ..Landing::alia()
    };
    for (name, landing) in [
        ("alia, 22 m/s", alia(22.0, 0.0)),
        ("alia, 22 m/s, 2 m/s up", alia(22.0, 2.0)),
        (
            "alia, 22 m/s, 2 m/s up, from 4 m",
            Landing {
                hover_m: 4.0,
                ..alia(22.0, 2.0)
            },
        ),
        ("quadplane, 5 m/s", small(5.0, 0.0)),
        ("quadplane, 8 m/s", small(8.0, 0.0)),
        ("quadplane, 12 m/s, 1 m/s up", small(12.0, 1.0)),
    ] {
        for to_m in [0.0, -0.4] {
            for dip_m in [0.0, 0.3, 0.8] {
                let parked = park(Landing {
                    descent: Descent::Waypoint(to_m),
                    dip_m,
                    ..landing
                });
                let row = format!("{name}, to {to_m} m, dip {dip_m} m: {parked:?}");
                check!(
                    parked.rests_after_s.is_some_and(|s| s < RESTS_WITHIN_S),
                    "{row}"
                );
                check!(parked.most_moment < MOST_RESTING_MOMENT, "{row}");
                check!(parked.most_motor < MOST_RESTING_MOMENT, "{row}");
                check!(!parked.read_landed, "{row}");
            }
        }
    }
}

/// An airspeed swinging through the one its wing may carry it from (20 m/s) doesn't break the
/// rest: once begun, it holds without the wing (#1068).
#[test]
fn a_rest_holds_through_gusts_across_the_airspeed_limit() {
    let parked = park(Landing {
        off_m: 5.0,
        swings_about_mps: Some(20.0),
        ..Landing::alia()
    });
    check!(parked.rests_after_s.is_some(), "{parked:?}");
    check!(parked.breaks == 0, "{parked:?}");
    check!(parked.most_moment < MOST_RESTING_MOMENT, "{parked:?}");
}

/// A climb from the ground to [`HOVER_M`].
#[derive(Debug, Default)]
struct Takeoff {
    /// To 0.5 m up, and to within 0.5 m of the height asked, in s.
    off_after_s: Option<f32>,
    there_after_s: Option<f32>,
    most_tilt_rad: f32,
    /// Farthest across from where it began, in m.
    most_drift_m: f32,
}

impl Takeoff {
    /// `state`, `after_s` into the climb from `from_m`.
    fn watch(&mut self, after_s: f32, from_m: Vec2, state: &VehicleState) {
        let (roll_rad, pitch_rad, _) = euler_angles(&state.attitude);
        self.most_tilt_rad = self.most_tilt_rad.max(roll_rad.abs()).max(pitch_rad.abs());
        self.most_drift_m = self
            .most_drift_m
            .max((state.position_m.xy() - from_m).norm());
        if state.position_m.z > 0.5 {
            self.off_after_s.get_or_insert(after_s);
        }
        if state.position_m.z > HOVER_M - 0.5 {
            self.there_after_s.get_or_insert(after_s);
        }
    }
}

/// How much later than from arming a climb out of a rest leaves the ground, in s: its altitude
/// target, held below the vehicle, first ramps up past it. Measured 0.7 s.
const UP_LATER_S: f32 = 1.0;

/// Asked up from a rest, a quadplane takes off with no more tilt or drift than it did when it was
/// armed in the same wind, and soon after (#1068).
#[test]
fn a_quadplane_takes_off_from_a_rest() {
    let airframe = xplanes_alia();
    let wind = Wind {
        steady_mps: Vec3::new(-23.0, 0.0, 0.0),
        gust: None,
    };
    let up_at_s = 80.0;
    let mut flight_loop = FlightLoop::new(
        LandsOff {
            hover_m: HOVER_M,
            descent: Descent::Land,
            off_m: 0.0,
            up_at_s,
            elapsed_s: 0.0,
        },
        SimQuadPlane::new(airframe.model, &airframe.mixer)
            .expect("valid airframe")
            .with_wind(wind),
        QuadPlaneGuidance::new(airframe.guidance),
        QuadPlaneStabilizer::new(airframe.stabilizer),
        airframe.mixer,
        (),
    );
    flight_loop.prime();
    let (mut armed, mut from_rest) = (Takeoff::default(), Takeoff::default());
    let mut rest_m = Vec2::zeros();
    let mut rested = false;
    for tick in 1..=common::ticks(up_at_s + 20.0) {
        flight_loop.step(TICK);
        let now_s = common::seconds(tick);
        let state = flight_loop.state();
        if (ARM_S..ARM_S + 20.0).contains(&now_s) {
            armed.watch(now_s - ARM_S, Vec2::zeros(), state);
        } else if now_s >= up_at_s {
            from_rest.watch(now_s - up_at_s, rest_m, state);
        } else if now_s < up_at_s - 0.1 {
            rested = flight_loop.setpoint().idle();
            rest_m = state.position_m.xy();
        }
    }
    check!(rested, "at rest when asked up");
    let takeoffs = format!("armed {armed:?}, from a rest {from_rest:?}");
    let later_s = |from_rest: Option<f32>, armed: Option<f32>| Some(from_rest? - armed?);
    for later_s in [
        later_s(from_rest.off_after_s, armed.off_after_s),
        later_s(from_rest.there_after_s, armed.there_after_s),
    ] {
        check!(later_s.is_some_and(|s| s < UP_LATER_S), "{takeoffs}");
    }
    check!(from_rest.most_tilt_rad < armed.most_tilt_rad, "{takeoffs}");
    check!(from_rest.most_drift_m < armed.most_drift_m, "{takeoffs}");
}
