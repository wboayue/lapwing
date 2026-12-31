//! Crash check: a copter armed and upside down on the ground disarms within ArduCopter's 2 s
//! (`CRASH_CHECK_TRIGGER_SEC`), and nothing that flies does: hard maneuvers in the air (righting
//! rolls from upside down, full stick reversals, a dash reversed) and normal landings, calm and
//! in a gusty crosswind, with the liftoff guard on too. A copter that leans on the ground is
//! refused an arm, crashed or not; one falling through the air arms again. `CrashDisarm` wraps
//! each commander, handed the setpoint before each tick, as the examples and the board wire it.

mod common;

use core::f32::consts::PI;

use assert2::check;
use lapwing::commanders::{
    ArmBlocker, CrashCheckConfig, CrashDisarm, EstimatorFailsafe, EstimatorFailsafeConfig,
    Fallback, HoldCommander, LiftoffGuardConfig, RouteEnd, WaypointFollower,
};
use lapwing::estimation::EstimatorHealth;
use lapwing::guidance::copter::CopterGuidance;
use lapwing::nalgebra::UnitQuaternion;
use lapwing::stabilizers::copter::CopterStabilizer;
use lapwing::testing::RecordingTelemetry;
use lapwing::{
    AbsoluteAttitudeCommand, AbsoluteRateCommand, AttitudeCommand, Command, Commander,
    ControlInput, FlightLoop, Guidance, LandCommand, Mixer, Stabilizer, TelemetryPublisher, Vec2,
    Vec3, Vehicle, VehicleState,
};
use lapwing_link::fc::FcLink;
use lapwing_link::loopback::{Loopback, LoopbackLink};
use lapwing_link::{Downlink, MAX_FRAME_LEN, RecvMessage};
use lapwing_sim::airframes::{self, Airframe};
use lapwing_sim::{Gust, Start, Wind};

use common::quadplane::{QuadPlanePlant, quadplane_loop};
use common::tailsitter::{TailsitterPlant, hover_view_loop, tailsitter_loop};
use common::{Pipeline, Plant, TICK, fly_checked, waypoint};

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

/// `commander` under the default crash check, arming upside down too.
fn armed_at_any_lean<C: Commander>(commander: C) -> CrashDisarm<C> {
    let any_lean = CrashCheckConfig {
        max_arm_lean_rad: PI,
        ..CrashCheckConfig::default()
    };
    CrashDisarm::new(commander, any_lean).expect("valid config")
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

/// `plant` placed at `start`, flown by `commander` under the crash check, recording, primed. It
/// arms at any lean, to be armed upside down, and the liftoff guard is off: a copter armed upside
/// down trips it 0.1 s in, before the crash check.
fn placed<C: Commander>(
    plant: &Plant,
    start: Start,
    commander: C,
) -> Pipeline<CrashDisarm<C>, RecordingTelemetry<1>> {
    let airframe = plant.airframe;
    let unguarded = LiftoffGuardConfig {
        enabled: false,
        ..LiftoffGuardConfig::default()
    };
    let commander = armed_at_any_lean(commander)
        .with_liftoff_guard(unguarded)
        .expect("valid config");
    let mut flight_loop = FlightLoop::new(
        commander,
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

/// `commander` as the board wraps it, short of the link: the crash check over an estimator
/// failsafe trusting everything.
fn guarded<C: Commander>(commander: C) -> CrashDisarm<EstimatorFailsafe<C>> {
    let mut failsafe = EstimatorFailsafe::new(commander, EstimatorFailsafeConfig::default())
        .expect("valid config");
    failsafe.set_health(EstimatorHealth {
        tilt: true,
        heading: true,
        vertical: true,
        horizontal: true,
    });
    checked(failsafe)
}

fn lean_deg(state: &VehicleState) -> f32 {
    lapwing::tilt_cosine(&state.attitude)
        .clamp(-1.0, 1.0)
        .acos()
        .to_degrees()
}

/// Rolls over 3 m up and falls on its back, where the crash check disarms it. A fresh arm there
/// is refused by name; set back on its feet it stays disarmed through the request it was refused,
/// and arms on the next (#993).
#[test]
fn a_crashed_copter_is_refused_an_arm_until_righted() {
    // Arm requests: to 20 s, 22–31 s on its back and through being righted at 30 s, then from
    // 33 s.
    const ASKED_AGAIN_S: f32 = 22.0;
    const RIGHTED_S: f32 = 30.0;
    const DROPPED_S: f32 = 31.0;
    const ASKED_LAST_S: f32 = 33.0;
    for (name, airframe) in frames() {
        let (mut rolled_over, mut down) = (false, false);
        let commander = script(move |t, _, state| {
            let asks =
                !(20.0..ASKED_AGAIN_S).contains(&t) && !(DROPPED_S..ASKED_LAST_S).contains(&t);
            rolled_over |= lean_deg(state) > 150.0;
            down |= rolled_over && state.position_m.z <= 0.05;
            let input = if t < 10.0 {
                ControlInput::Waypoint(waypoint(0.0, 0.0, 3.0))
            } else if down {
                ControlInput::Attitude(AttitudeCommand::default())
            } else {
                ControlInput::AbsoluteRate(AbsoluteRateCommand {
                    roll_radps: if rolled_over { 0.0 } else { 2.0 * PI },
                    thrust: if rolled_over { 0.0 } else { 0.5 },
                    ..Default::default()
                })
            };
            Command::new(asks, input)
        });
        let plant = Plant::clean(airframe);
        let mut flight_loop = common::sim_loop_with(&plant, guarded(commander));
        let mut watch = Watch::new();
        fly_checked(&mut flight_loop, ASKED_AGAIN_S - 0.1, |flight_loop, t_s| {
            watch.tick(flight_loop, t_s);
        });
        check!(watch.crashed, "{name}: {watch:?}");
        check!(lean_deg(flight_loop.state()) > 150.0, "{name}: on its back");
        let commander = flight_loop.commander();
        check!(!commander.holds_disarmed(), "{name}: the quiet has passed");
        let blockers: Vec<_> = commander.arm_blockers().iter().collect();
        check!(blockers == [ArmBlocker::Leaning], "{name}");

        let mut armed = false;
        fly_checked(
            &mut flight_loop,
            RIGHTED_S - ASKED_AGAIN_S + 0.1,
            |flight_loop, _| {
                armed |= flight_loop.armed();
            },
        );
        check!(!armed, "{name}: refused on its back");

        let (commander, ..) = flight_loop.into_parts();
        let mut flight_loop = common::sim_loop_with(&plant, commander);
        fly_checked(
            &mut flight_loop,
            ASKED_LAST_S - RIGHTED_S - 0.1,
            |flight_loop, _| {
                armed |= flight_loop.armed();
            },
        );
        check!(!armed, "{name}: righted, on the request it was refused");
        check!(flight_loop.commander().arm_blockers().is_empty(), "{name}");
        fly_checked(&mut flight_loop, 0.2, |_, _| {});
        check!(flight_loop.armed(), "{name}: righted, asked again");
        check!(!flight_loop.commander().crashed(), "{name}");
    }
}

/// A copter disarmed in the air may arm again there however it leans, its lean first judged once
/// free fall is past the crash check's limits.
#[test]
fn a_copter_disarmed_in_the_air_arms_again_at_any_lean() {
    const DISARMED_S: f32 = 20.0;
    for (name, airframe) in frames() {
        for off_s in [0.1, 0.5, 2.0] {
            let commander = script(move |t, _, state| {
                let asks = !(DISARMED_S..DISARMED_S + off_s).contains(&t);
                let input = if t < DISARMED_S - 1.0 {
                    ControlInput::Waypoint(waypoint(0.0, 0.0, 60.0))
                } else {
                    // Rolls to 90° in 0.5 s, stops there, and falls so.
                    ControlInput::AbsoluteRate(AbsoluteRateCommand {
                        roll_radps: if lean_deg(state) < 90.0 { PI } else { 0.0 },
                        thrust: 0.5,
                        ..Default::default()
                    })
                };
                Command::new(asks, input)
            });
            let mut flight_loop =
                common::sim_loop_with(&Plant::clean(airframe), guarded(commander));
            fly_checked(&mut flight_loop, DISARMED_S + off_s - 0.02, |_, _| {});
            let case = format!("{name}, off for {off_s} s");
            check!(!flight_loop.armed(), "{case}");
            check!(lean_deg(flight_loop.state()) > 45.0, "{case}");
            check!(
                flight_loop.state().position_m.z > 10.0,
                "{case}: in the air"
            );
            check!(flight_loop.commander().arm_blockers().is_empty(), "{case}");
            fly_checked(&mut flight_loop, 0.04, |_, _| {});
            check!(flight_loop.armed(), "{case}: armed again");
        }
    }
}

/// A copter disarmed for a moment in the air arms again on the first request, though the crash
/// check still reads it as at rest: one held leaning at the 45° limit into a headwind, where it
/// neither accelerates nor (at some winds) moves fast, and one pulled out of a drop at full thrust,
/// whose upward acceleration the filter must forget before a fall shows. It read as at rest for up
/// to 0.08 s after the first and 0.21 s after the second (#993).
#[test]
fn a_copter_disarmed_for_a_moment_in_the_air_arms_again_at_once() {
    const DISARMED_S: f32 = 26.4;
    for (name, airframe) in frames() {
        let hover_thrust = airframe.guidance.altitude.hover_thrust;
        for off_ms in [4.0f32, 40.0, 60.0, 72.0, 100.0, 150.0, 200.0, 300.0] {
            for (headwind_mps, pulls_up) in
                [(10.0f32, false), (20.0, false), (40.0, false), (10.0, true)]
            {
                let on_again_s = DISARMED_S + off_ms / 1000.0;
                let commander = script(move |t, _, _| {
                    let asks = !(DISARMED_S..on_again_s).contains(&t);
                    let input = if t < 20.0 || (pulls_up && t < 25.7) {
                        ControlInput::Waypoint(waypoint(0.0, 0.0, 60.0))
                    } else if pulls_up {
                        // Drops for 0.3 s, then pulls up; its lean into the wind stays.
                        ControlInput::AbsoluteRate(AbsoluteRateCommand {
                            thrust: if t < 26.0 { 0.0 } else { 1.0 },
                            ..Default::default()
                        })
                    } else {
                        ControlInput::AbsoluteAttitude(AbsoluteAttitudeCommand {
                            roll_rad: 80f32.to_radians(),
                            pitch_rad: 0.0,
                            heading_rad: 0.0,
                            thrust: (hover_thrust * core::f32::consts::SQRT_2).min(1.0),
                        })
                    };
                    Command::new(asks, input)
                });
                let headwind = Wind {
                    steady_mps: Vec3::new(0.0, -headwind_mps, 0.0),
                    gust: None,
                };
                let mut commander = guarded(commander);
                if pulls_up {
                    // Every lean is too far, so only the wait lets it arm.
                    let no_lean = CrashCheckConfig {
                        max_arm_lean_rad: 0.0,
                        ..CrashCheckConfig::default()
                    };
                    commander.set_config(no_lean).expect("valid config");
                }
                let plant = Plant::in_wind(airframe, headwind);
                let mut flight_loop = common::sim_loop_with(&plant, commander);
                let case = format!(
                    "{name}, off for {off_ms} ms, {headwind_mps} m/s, pulling up {pulls_up}"
                );
                let (mut disarmed, mut refused) = (false, false);
                fly_checked(&mut flight_loop, on_again_s + 0.02, |flight_loop, t_s| {
                    if t_s >= DISARMED_S {
                        disarmed |= !flight_loop.armed();
                        refused |= !flight_loop.commander().arm_blockers().is_empty();
                    }
                });
                check!(disarmed, "{case}");
                check!(!refused, "{case}: no blocker named");
                check!(flight_loop.armed(), "{case}: armed again");
            }
        }
    }
}

/// Whether `flight_loop`'s vehicle, at rest, arms when asked, and whether it's refused for its
/// lean.
fn arms_at_rest<V, G, S, M, T, C>(
    mut flight_loop: FlightLoop<CrashDisarm<C>, V, G, S, M, T>,
) -> (bool, bool)
where
    V: Vehicle,
    G: Guidance,
    S: Stabilizer,
    M: Mixer,
    T: TelemetryPublisher,
    C: Commander,
{
    for _ in 0..5 {
        let setpoint = flight_loop.limited_setpoint();
        flight_loop.commander_mut().observe(setpoint);
        flight_loop.step(TICK);
    }
    (
        flight_loop.armed(),
        flight_loop.commander().leans_too_far_to_arm(),
    )
}

/// Each airframe type at rest: a copter and a quadplane rest level and arm on the defaults, as
/// does a copter on a slope under the limit. A tailsitter rests nose up, 90° off level in the
/// body frame the check reads: refused by name on the defaults, it arms with the limit at π,
/// whether its own guidance flies it or a copter's in the nose-up view.
#[test]
fn each_airframe_type_arms_at_rest() {
    let asks =
        || script(|_, _, _| Command::new(true, ControlInput::Waypoint(waypoint(0.0, 0.0, 5.0))));
    let nose_up = || {
        CrashDisarm::new(
            asks(),
            CrashCheckConfig {
                enabled: false,
                max_arm_lean_rad: PI,
                ..CrashCheckConfig::default()
            },
        )
        .expect("valid config")
    };
    const ARMS: (bool, bool) = (true, false);
    const REFUSED: (bool, bool) = (false, true);

    for (name, airframe) in frames() {
        let flight_loop = common::sim_loop_with(&Plant::clean(airframe), checked(asks()));
        check!(arms_at_rest(flight_loop) == ARMS, "{name}");
    }

    let airframe = airframes::quail_x4_on_box();
    for (slope_deg, expected) in [
        (25.0f32, ARMS),
        (-25.0, ARMS),
        (35.0, REFUSED),
        (-35.0, REFUSED),
    ] {
        let vehicle = Plant::clean(airframe)
            .vehicle()
            .with_ground_slope(0.0, slope_deg.to_radians())
            .expect("contact points");
        let mut flight_loop = FlightLoop::new(
            checked(asks()),
            vehicle,
            CopterGuidance::new(airframe.guidance),
            CopterStabilizer::new(airframe.stabilizer),
            airframe.mixer,
            (),
        );
        flight_loop.prime();
        check!(
            arms_at_rest(flight_loop) == expected,
            "a {slope_deg}° slope"
        );
    }

    let quadplane = QuadPlanePlant::clean(airframes::alia250());
    check!(arms_at_rest(quadplane_loop(&quadplane, checked(asks()))) == ARMS);

    let tailsitter = TailsitterPlant::clean(airframes::explora());
    check!(arms_at_rest(tailsitter_loop(&tailsitter, checked(asks()))) == REFUSED);
    check!(arms_at_rest(tailsitter_loop(&tailsitter, nose_up())) == ARMS);
    let hover = tailsitter.airframe.stabilizer.hover;
    check!(arms_at_rest(hover_view_loop(&tailsitter, hover, checked(asks()))) == REFUSED);
    check!(arms_at_rest(hover_view_loop(&tailsitter, hover, nose_up())) == ARMS);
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
        armed_at_any_lean(commander),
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
