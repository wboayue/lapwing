//! Crash check: a copter armed and upside down on the ground disarms within ArduCopter's 2 s
//! (`CRASH_CHECK_TRIGGER_SEC`), and nothing that flies does: hard maneuvers in the air (righting
//! rolls from upside down, full stick reversals, a dash reversed) and normal landings, calm and
//! in a gusty crosswind. `CrashDisarm` wraps each commander, handed the setpoint before each
//! tick, as the examples and the board wire it.

mod common;

use assert2::check;
use lapwing::commanders::{
    CrashCheckConfig, CrashDisarm, Fallback, HoldCommander, RouteEnd, WaypointFollower,
};
use lapwing::guidance::copter::CopterGuidance;
use lapwing::nalgebra::UnitQuaternion;
use lapwing::stabilizers::copter::CopterStabilizer;
use lapwing::testing::RecordingTelemetry;
use lapwing::{
    AbsoluteAttitudeCommand, AbsoluteRateCommand, AttitudeCommand, Command, Commander,
    ControlInput, FlightLoop, LandCommand, TelemetryPublisher, Vec2, Vec3, VehicleState,
};
use lapwing_link::fc::FcLink;
use lapwing_link::loopback::{Loopback, LoopbackLink};
use lapwing_link::{Downlink, MAX_FRAME_LEN, RecvMessage};
use lapwing_sim::airframes::{self, Airframe};
use lapwing_sim::{Gust, Start, Wind};

use common::{Pipeline, Plant, TICK, waypoint};

/// ArduCopter's `CRASH_CHECK_TRIGGER_SEC`, the default `trigger_s`.
const TRIGGER_S: f32 = 2.0;

/// How far from [`TRIGGER_S`] after arming a copter upside down on the ground may disarm, in s:
/// a tick or two for the arming tick (which counts nothing) and rounding, with room to spare.
/// Measured 2.008 s (#986).
const TRIGGER_TOLERANCE_S: f32 = 0.1;

/// Most a copter dropped upside down from 3 m may take to disarm after it lands, in s: the 2 s
/// trigger plus the acceleration filter settling from the impact (1 Hz, ArduCopter's
/// `LAND_DETECTOR_ACCEL_LPF_CUTOFF`). Measured 2.40 s (#986).
const MAX_DISARM_AFTER_IMPACT_S: f32 = 3.0;

fn frames() -> [(&'static str, Airframe); 2] {
    [
        ("quad_x", airframes::quad_x()),
        ("quail_x4", airframes::quail_x4()),
    ]
}

/// `commander` under the default crash check.
fn checked<C: Commander>(commander: C) -> CrashDisarm<C> {
    CrashDisarm::new(commander, CrashCheckConfig::default()).expect("valid config")
}

/// Steps `flight_loop` for `seconds`, handing the crash check the last tick's setpoint before
/// each tick, as an application does, then calling `each` with the seconds flown.
fn fly_checked<C: Commander, T: TelemetryPublisher>(
    flight_loop: &mut Pipeline<CrashDisarm<C>, T>,
    seconds: f32,
    mut each: impl FnMut(&Pipeline<CrashDisarm<C>, T>, f32),
) {
    for tick in 1..=common::ticks(seconds) {
        let setpoint = flight_loop.limited_setpoint();
        flight_loop.commander_mut().observe(setpoint);
        flight_loop.step(TICK);
        each(flight_loop, common::seconds(tick));
    }
}

/// What a run showed of the crash check.
#[derive(Debug, Default)]
struct Watch {
    /// Seconds into the run of the first disarmed tick after an armed one.
    disarmed_s: Option<f32>,
    /// Whether any tick recorded a crash disarm.
    crashed: bool,
    /// Whether every tick ran armed.
    armed_throughout: bool,
    was_armed: bool,
}

impl Watch {
    fn new() -> Self {
        Self {
            armed_throughout: true,
            ..Self::default()
        }
    }

    fn tick<C: Commander, T>(&mut self, flight_loop: &Pipeline<CrashDisarm<C>, T>, t_s: f32) {
        let armed = flight_loop.armed();
        if self.was_armed && !armed && self.disarmed_s.is_none() {
            self.disarmed_s = Some(t_s);
        }
        self.was_armed = armed;
        self.armed_throughout &= armed;
        self.crashed |= flight_loop.commander().crashed();
    }
}

/// A commander from a closure of (seconds since the first tick, dt, state).
struct Script<F>(f32, F);

impl<F: FnMut(f32, f32, &VehicleState) -> Command> Commander for Script<F> {
    fn next_command(&mut self, dt: f32, state: &VehicleState) -> Command {
        self.0 += dt;
        (self.1)(self.0, dt, state)
    }
}

fn script<F: FnMut(f32, f32, &VehicleState) -> Command>(f: F) -> Script<F> {
    Script(0.0, f)
}

/// Upside down at `altitude_m`, still: RealFlight's Quail X4 lay at roll 178° (#986).
fn upside_down_at(altitude_m: f32) -> Start {
    Start {
        position_m: Vec3::new(0.0, 0.0, altitude_m),
        velocity_mps: Vec3::zeros(),
        attitude: UnitQuaternion::from_euler_angles(178f32.to_radians(), 0.0, 0.0),
        angular_velocity_radps: Vec3::zeros(),
    }
}

/// `plant` placed at `start`, flown by `commander` under the crash check, recording, primed.
fn placed<C: Commander>(
    plant: &Plant,
    start: Start,
    commander: C,
) -> Pipeline<CrashDisarm<C>, RecordingTelemetry<1>> {
    let airframe = plant.airframe;
    let mut flight_loop = FlightLoop::new(
        checked(commander),
        plant.vehicle().with_start(start),
        CopterGuidance::new(airframe.guidance),
        CopterStabilizer::new(airframe.stabilizer),
        airframe.mixer,
        RecordingTelemetry::new(),
    );
    flight_loop.prime();
    flight_loop
}

/// The inputs a copter may be flying when it crashes: a waypoint, a land, the sticks.
fn crash_inputs() -> [(&'static str, ControlInput); 3] {
    [
        (
            "waypoint 5 m",
            ControlInput::Waypoint(waypoint(0.0, 0.0, 5.0)),
        ),
        (
            "land",
            ControlInput::Land(LandCommand {
                position_m: Vec2::repeat(f32::NAN),
            }),
        ),
        (
            "attitude sticks, throttle 0.2",
            ControlInput::Attitude(AttitudeCommand {
                throttle: 0.2,
                ..Default::default()
            }),
        ),
    ]
}

#[test]
fn an_inverted_copter_on_the_ground_disarms() {
    for (name, airframe) in frames() {
        for (input_name, input) in crash_inputs() {
            let case = format!("{name}, {input_name}");
            let commander = script(move |_, _, _| Command::new(true, input));
            let mut flight_loop = placed(&Plant::clean(airframe), upside_down_at(0.0), commander);
            let mut watch = Watch::new();
            fly_checked(&mut flight_loop, 5.0, |flight_loop, t_s| {
                watch.tick(flight_loop, t_s)
            });

            let disarmed_s = watch.disarmed_s.expect("disarmed");
            check!(
                (disarmed_s - TRIGGER_S).abs() < TRIGGER_TOLERANCE_S,
                "{case}: disarmed at {disarmed_s} s"
            );
            check!(watch.crashed, "{case}");
            check!(!flight_loop.armed(), "{case}: held disarmed");
            let (roll_rad, ..) = lapwing::euler_angles(&flight_loop.state().attitude);
            check!(roll_rad.abs() > 3.0, "{case}: still upside down");
            let (.., telemetry) = flight_loop.into_parts();
            check!(telemetry.last().is_some_and(|tick| tick.crashed), "{case}");
        }
    }
}

#[test]
fn a_copter_dropped_inverted_disarms_after_it_lands() {
    for (name, airframe) in frames() {
        let commander =
            script(|_, _, _| Command::new(true, ControlInput::Waypoint(waypoint(0.0, 0.0, 3.0))));
        let mut flight_loop = placed(&Plant::clean(airframe), upside_down_at(3.0), commander);
        let mut contact_s = None;
        let mut watch = Watch::new();
        fly_checked(&mut flight_loop, 8.0, |flight_loop, t_s| {
            if contact_s.is_none() && flight_loop.state().position_m.z <= 0.0 {
                contact_s = Some(t_s);
                check!(flight_loop.armed(), "{name}: armed until it lands");
            }
            watch.tick(flight_loop, t_s);
        });
        let contact_s = contact_s.expect("landed");
        let disarmed_s = watch.disarmed_s.expect("disarmed");
        let after_s = disarmed_s - contact_s;
        check!(
            (TRIGGER_S..MAX_DISARM_AFTER_IMPACT_S).contains(&after_s),
            "{name}: disarmed {after_s} s after landing"
        );
        check!(watch.crashed, "{name}");
    }
}

/// A script that keeps asking to arm can't re-arm a crashed copter; one that drops its request
/// for the quiet and asks again arms it, and the crash clears.
#[test]
fn a_fresh_arm_request_re_arms_and_a_held_one_doesnt() {
    // Ask to arm throughout, but for 1.5 s from 6 s.
    let commander = script(|t, _, _| {
        let asking = !(6.0..7.5).contains(&t);
        Command::new(asking, ControlInput::Waypoint(waypoint(0.0, 0.0, 5.0)))
    });
    let mut flight_loop = placed(
        &Plant::clean(airframes::quad_x()),
        upside_down_at(0.0),
        commander,
    );
    let mut armed_at = Vec::new();
    let mut crashed_at = Vec::new();
    fly_checked(&mut flight_loop, 7.6, |flight_loop, t_s| {
        armed_at.push((t_s, flight_loop.armed()));
        crashed_at.push((t_s, flight_loop.commander().crashed()));
    });
    let armed = |from_s: f32, to_s: f32| {
        armed_at
            .iter()
            .filter(|(t_s, _)| (from_s..to_s).contains(t_s))
            .all(|(_, armed)| *armed)
    };
    let disarmed = |from_s: f32, to_s: f32| {
        armed_at
            .iter()
            .filter(|(t_s, _)| (from_s..to_s).contains(t_s))
            .all(|(_, armed)| !*armed)
    };
    check!(armed(0.0, 1.9));
    check!(
        disarmed(2.1, 7.5),
        "held through the held request and the quiet"
    );
    check!(crashed_at.iter().any(|(_, crashed)| *crashed));
    check!(flight_loop.armed(), "the fresh request arms");
    check!(!flight_loop.commander().crashed(), "cleared on arming");
}

/// A body-rate roll at `rate_degps` for `stream_s` from 40 s, from a hover at `altitude_m`, then
/// the hold engaged where the roll left it, which rights it (as `righting.rs`).
fn roll_then_hold(
    plant: &Plant,
    rate_degps: f32,
    stream_s: f32,
    altitude_m: f32,
) -> impl Commander + use<> {
    let hover_thrust = plant.airframe.guidance.altitude.hover_thrust;
    let mut hold = HoldCommander::default();
    let mut engaged = false;
    let mut last = Command::default();
    script(move |t, dt, state| {
        let rolling_s = t - 40.0;
        let command = if rolling_s < 0.0 {
            Command::new(true, ControlInput::Waypoint(waypoint(0.0, 0.0, altitude_m)))
        } else if rolling_s < stream_s {
            Command::new(
                true,
                ControlInput::AbsoluteRate(AbsoluteRateCommand {
                    roll_radps: rate_degps.to_radians(),
                    thrust: hover_thrust,
                    ..Default::default()
                }),
            )
        } else {
            if !engaged {
                hold.engage(state, &last);
                engaged = true;
            }
            hold.next_command(dt, state)
        };
        last = command;
        command
    })
}

/// Flies `commander` for `seconds` under the crash check, after `lead_s` unwatched.
fn watched<C: Commander>(plant: &Plant, commander: C, lead_s: f32, seconds: f32) -> Watch {
    let mut flight_loop = common::sim_loop_with(plant, checked(commander));
    fly_checked(&mut flight_loop, lead_s, |_, _| {});
    let mut watch = Watch::new();
    fly_checked(&mut flight_loop, seconds, |flight_loop, t_s| {
        watch.tick(flight_loop, t_s);
    });
    watch
}

#[test]
fn righting_rolls_stick_reversals_and_dashes_stay_armed() {
    for (name, airframe) in frames() {
        let plant = Plant::clean(airframe);
        // Rolled to 90–180° by the stream, then righted by the hold at 70 m: the tilt error passes
        // 30° for up to 1.7 s, but the vehicle accelerates all the while (#986).
        for stream_s in [0.5, 0.7, 1.0] {
            let mut stabilizer = plant.airframe.stabilizer;
            stabilizer.full_scale_rates_radps.x = 180f32.to_radians();
            let plant = plant.with_config(stabilizer);
            let watch = watched(
                &plant,
                roll_then_hold(&plant, 170.0, stream_s, 70.0),
                39.0,
                12.0,
            );
            check!(
                watch.armed_throughout && !watch.crashed,
                "{name}: roll {stream_s} s, {watch:?}"
            );
        }

        // Full attitude stick reversals at 50 m, roll and diagonal.
        for diagonal in [false, true] {
            let commander = script(move |t, _, _| {
                if t < 20.0 {
                    return Command::new(true, ControlInput::Waypoint(waypoint(0.0, 0.0, 50.0)));
                }
                let stick = if t < 22.0 { -1.0 } else { 1.0 };
                Command::new(
                    true,
                    ControlInput::Attitude(AttitudeCommand {
                        throttle: 0.5,
                        roll: stick,
                        pitch: if diagonal { stick } else { 0.0 },
                        yaw: 0.0,
                    }),
                )
            });
            let watch = watched(&plant, commander, 19.0, 6.0);
            check!(
                watch.armed_throughout && !watch.crashed,
                "{name}: stick reversal, diagonal {diagonal}, {watch:?}"
            );
        }

        // A waypoint 150 m off, then back the other way at full speed.
        let commander = script(move |t, _, _| {
            let north_m = if t < 12.0 { 150.0 } else { -150.0 };
            Command::new(true, ControlInput::Waypoint(waypoint(north_m, 0.0, 20.0)))
        });
        let watch = watched(&plant, commander, 0.0, 40.0);
        check!(
            watch.armed_throughout && !watch.crashed,
            "{name}: dash, {watch:?}"
        );
    }
}

/// A companion asking an absolute roll past the stabilizer's 45° tilt limit gets a copter held
/// at the limit, not one off its setpoint: into a headwind it holds still enough for the
/// acceleration and speed tests, and measured against the 80° asked it disarmed in the air 3.0
/// s in (quail_x4, 10 m/s) to 7.9 s (quad_x, 40 m/s) (#986).
#[test]
fn an_absolute_roll_past_the_tilt_limit_stays_armed() {
    for (name, airframe) in frames() {
        let hover_thrust = airframe.guidance.altitude.hover_thrust;
        // East winds against a roll to the right: the copter hangs at its 45° limit.
        for headwind_mps in [10.0, 20.0, 40.0] {
            for roll_deg in [80.0f32, 89.0] {
                let plant = Plant::in_wind(
                    airframe,
                    Wind {
                        steady_mps: Vec3::new(0.0, -headwind_mps, 0.0),
                        gust: None,
                    },
                );
                let commander = script(move |t, _, _| {
                    if t < 20.0 {
                        return Command::new(
                            true,
                            ControlInput::Waypoint(waypoint(0.0, 0.0, 60.0)),
                        );
                    }
                    // The thrust that holds height at 45° (1 / cos 45°).
                    Command::new(
                        true,
                        ControlInput::AbsoluteAttitude(AbsoluteAttitudeCommand {
                            roll_rad: roll_deg.to_radians(),
                            pitch_rad: 0.0,
                            heading_rad: 0.0,
                            thrust: (hover_thrust * core::f32::consts::SQRT_2).min(1.0),
                        }),
                    )
                });
                let watch = watched(&plant, commander, 19.0, 26.0);
                check!(
                    watch.armed_throughout && !watch.crashed,
                    "{name}: roll {roll_deg}° into {headwind_mps} m/s, {watch:?}"
                );
            }
        }
    }
}

#[test]
fn landings_disarm_on_touchdown_not_as_crashes() {
    let gusty = Wind {
        steady_mps: Vec3::new(0.0, 8.0, 0.0),
        gust: Some(Gust {
            start_s: 12.0,
            duration_s: 3.0,
            peak_mps: Vec3::new(0.0, 6.0, 0.0),
        }),
    };
    let square = [
        waypoint(60.0, 0.0, 10.0),
        waypoint(60.0, 60.0, 10.0),
        waypoint(0.0, 60.0, 10.0),
        waypoint(0.0, 0.0, 10.0),
    ];
    for (name, airframe) in frames() {
        // (case, plant, route)
        let lands: [(&str, Plant, Vec<_>); 4] = [
            (
                "a leg out, then land",
                Plant::clean(airframe),
                vec![waypoint(20.0, -15.0, 5.0)],
            ),
            (
                "land back over the start",
                Plant::clean(airframe),
                vec![waypoint(0.0, 0.0, 5.0)],
            ),
            (
                "a 60 m square, then land",
                Plant::clean(airframe),
                square.to_vec(),
            ),
            (
                "8 m/s crosswind, 6 m/s gust",
                Plant::in_wind(airframe, gusty),
                vec![waypoint(0.0, 0.0, 5.0)],
            ),
        ];
        for (case, plant, route) in lands {
            let follower = WaypointFollower::new(route)
                .expect("waypoints")
                .with_route_end(RouteEnd::Land);
            let mut flight_loop = common::sim_loop_with(&plant, checked(follower));
            let mut watch = Watch::new();
            fly_checked(&mut flight_loop, 120.0, |flight_loop, t_s| {
                watch.tick(flight_loop, t_s);
            });
            check!(
                flight_loop.commander().inner().is_complete(),
                "{name}: {case}: never landed"
            );
            check!(watch.disarmed_s.is_some(), "{name}: {case}: never disarmed");
            check!(!watch.crashed, "{name}: {case}: {watch:?}");
        }
    }
}

/// Each loopback queue's depth, in frames: a tick's frames are read before the next.
const DEPTH: usize = 16;

/// Over the link, the heartbeat reads `crashed` from the crash disarm on, and the status text
/// says so once.
#[test]
fn the_link_reports_the_crash_disarm() {
    let loopback = Loopback::<DEPTH>::new();
    let (mut companion, fc_end) = loopback.split();
    let (rx, tx) = fc_end.into_halves();
    let mut fc_link = FcLink::<16, 8>::new();
    let (_poller, telemetry) = fc_link.wire(rx, tx);
    let airframe = airframes::quad_x();
    let commander =
        script(|_, _, _| Command::new(true, ControlInput::Waypoint(waypoint(0.0, 0.0, 5.0))));
    let mut flight_loop = FlightLoop::new(
        checked(commander),
        Plant::clean(airframe)
            .vehicle()
            .with_start(upside_down_at(0.0)),
        CopterGuidance::new(airframe.guidance),
        CopterStabilizer::new(airframe.stabilizer),
        airframe.mixer,
        telemetry,
    );
    flight_loop.prime();

    let mut buf = [0u8; MAX_FRAME_LEN];
    let mut heartbeats = Vec::new();
    let mut texts = Vec::new();
    let mut drain = |companion: &mut LoopbackLink<'_, DEPTH>| {
        while let Some(message) = companion
            .recv_message::<Downlink>(&mut buf)
            .expect("valid frame")
        {
            match message {
                Downlink::Heartbeat { armed, crashed, .. } => heartbeats.push((armed, crashed)),
                Downlink::Status(text) => texts.push(text.as_str().to_owned()),
                _ => {}
            }
        }
    };
    for _ in 0..common::ticks(4.0) {
        let setpoint = flight_loop.limited_setpoint();
        flight_loop.commander_mut().observe(setpoint);
        flight_loop.step(TICK);
        drain(&mut companion);
    }
    check!(heartbeats.first() == Some(&(true, false)));
    check!(heartbeats.last() == Some(&(false, true)));
    check!(texts == ["Crash: disarmed"]);
}
