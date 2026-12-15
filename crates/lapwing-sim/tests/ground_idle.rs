//! Ground idle on the sim's copters: guidance reads the ground in altitude-hold, waypoint, and land
//! flight, marks the setpoint idle there up to liftoff, and the stabilizer holds its integrals
//! and yaw trim out of the moments meanwhile (#395, #397, #443, #712, #717, #720).

mod common;

use std::cell::Cell;
use std::rc::Rc;

use assert2::check;
use lapwing::{
    AltitudeHoldCommand, Command, Commander, ControlInput, LandCommand, TelemetryPublisher,
    TelemetryRecord, Vec2, Vec3, VehicleState, WaypointCommand, wrap_angle,
};
use lapwing_sim::{Wind, airframes};

use common::yaw::{QUADCOPTER_X_YAW_RATE, QUADCOPTER_X_YAW_TRIM, quadcopter_x_yaw, yaw_trimmed};
use common::{Plant, fly, pipeline};

/// Flies `script(t)`, `t` the seconds since the start.
struct Script<F: FnMut(f32) -> ControlInput> {
    elapsed_s: f32,
    script: F,
}

impl<F: FnMut(f32) -> ControlInput> Script<F> {
    fn new(script: F) -> Self {
        Script {
            elapsed_s: 0.0,
            script,
        }
    }
}

impl<F: FnMut(f32) -> ControlInput> Commander for Script<F> {
    fn next_command(&mut self, dt: f32, _state: &VehicleState) -> Command {
        self.elapsed_s += dt;
        Command::armed((self.script)(self.elapsed_s))
    }
}

/// The last tick's thrust, yaw moment, and ground reading.
#[derive(Clone, Default)]
struct Watch {
    thrust: Rc<Cell<f32>>,
    yaw_moment: Rc<Cell<f32>>,
    landed: Rc<Cell<Option<bool>>>,
}

impl TelemetryPublisher for Watch {
    fn publish(&mut self, record: &TelemetryRecord) {
        self.thrust.set(record.control.thrust);
        self.yaw_moment.set(record.control.moments.z);
        self.landed.set(record.landed);
    }
}

/// Height, in m, past which the vehicle has left the ground (the sim's ground is at 0).
const OFF_THE_GROUND_M: f32 = 0.02;

/// Most a land held armed may take from touching the ground to idling, in s: measured 1.36 s,
/// the target running a quarter of the leash below the stopped vehicle (0.36 s at the 0.7 m/s
/// land speed) and then the 1 s touchdown hold, ArduPilot's `LAND_DETECTOR_TRIGGER_SEC` and
/// PX4's multicopter land detector; 1.5 s leaves 0.14 s.
const LAND_TO_IDLE_S: f32 = 1.5;

/// A land held armed (as a link's is: nothing on the flight controller disarms it) idles on the
/// ground within [`LAND_TO_IDLE_S`] of touching it, at zero thrust, and stays idle, reporting
/// landed (#395).
#[test]
fn a_land_held_armed_idles_on_the_ground() {
    const LAND_AT_S: f32 = 10.0;
    let script = Script::new(|t| {
        if t < LAND_AT_S {
            ControlInput::Waypoint(WaypointCommand {
                altitude_m: 3.0,
                ..Default::default()
            })
        } else {
            ControlInput::Land(LandCommand {
                position_m: Vec2::zeros(),
            })
        }
    });
    let watch = Watch::default();
    let mut flight_loop = pipeline(&Plant::clean(airframes::quad_x()), script, watch.clone());
    let mut contact_s = None;
    let mut idle_s = None;
    let mut left_idle = false;
    fly(&mut flight_loop, 25.0, |flight_loop, t| {
        let on_ground = flight_loop.state().position_m.z < OFF_THE_GROUND_M;
        if t > LAND_AT_S && on_ground {
            contact_s.get_or_insert(t);
        }
        let idle = flight_loop.setpoint().idle();
        match (contact_s, idle_s) {
            (Some(_), None) if idle => idle_s = Some(t),
            (_, Some(_)) => left_idle |= !idle || watch.thrust.get() != 0.0,
            _ => {}
        }
    });
    let contact_s = contact_s.expect("landed");
    let to_idle_s = idle_s.expect("idled") - contact_s;
    check!(to_idle_s < LAND_TO_IDLE_S, "{to_idle_s} s");
    check!(!left_idle, "idle at zero thrust from then on");
    check!(watch.landed.get() == Some(true));
}

/// Armed on the ground, a waypoint at the ground's height idles the motors at zero thrust,
/// reporting landed; one above lifts the vehicle off, flying (not idle) from the first tick so
/// the integrals build against the ground as they would in the air, and reporting landed until
/// it climbs off (#395).
#[test]
fn a_waypoint_on_the_ground_idles_and_one_above_lifts_off() {
    const CLIMB_AT_S: f32 = 3.0;
    let script = Script::new(|t| {
        ControlInput::Waypoint(WaypointCommand {
            altitude_m: if t < CLIMB_AT_S { 0.0 } else { 3.0 },
            ..Default::default()
        })
    });
    let watch = Watch::default();
    let mut flight_loop = pipeline(&Plant::clean(airframes::quad_x()), script, watch.clone());
    let mut idled_at_zero = true;
    let mut flew_while_climbing = true;
    let mut landed_on_the_ground = true;
    let mut liftoff_s = None;
    fly(&mut flight_loop, 6.0, |flight_loop, t| {
        let state = flight_loop.state();
        let idle = flight_loop.setpoint().idle();
        let landed = watch.landed.get();
        // A tick clear of the switch: the script's clock and this one round apart.
        let tick_s = common::TICK.as_secs_f32();
        if t < CLIMB_AT_S - tick_s {
            idled_at_zero &= idle && watch.thrust.get() == 0.0 && landed == Some(true);
        }
        if t < CLIMB_AT_S + tick_s {
            return;
        }
        flew_while_climbing &= !idle;
        if state.position_m.z == 0.0 {
            landed_on_the_ground &= landed == Some(true);
        }
        if landed == Some(false) {
            liftoff_s.get_or_insert(t);
        }
    });
    check!(idled_at_zero);
    check!(flew_while_climbing);
    check!(landed_on_the_ground);
    check!(liftoff_s.is_some(), "lifted off");
    check!(watch.landed.get() == Some(false));
}

/// Armed on the ground under a waypoint within a quarter of the leash above it, QuadCopterX's
/// yaw under its trim idles at zero thrust on every tick, reading landed, rather than hopping
/// off and cutting thrust each time it crosses the target (18.6° to 42° of heading swing); a
/// waypoint past the margin lifts it off and never idles on the way, even one just past it,
/// which it nears before it reads airborne (0.28 m idled and fell back 59 times) (#395).
#[test]
fn a_waypoint_just_above_the_ground_idles_there() {
    // (waypoint altitude m, stays idle on the ground)
    let cases = [
        (0.005, true),
        (0.1, true),
        (0.2, true),
        (0.26, false),
        (0.28, false),
        (0.3, false),
        (0.35, false),
    ];
    for (altitude_m, stays) in cases {
        let script = Script::new(move |_| {
            ControlInput::Waypoint(WaypointCommand {
                altitude_m,
                ..Default::default()
            })
        });
        let plant = yaw_trimmed(quadcopter_x_yaw(QUADCOPTER_X_YAW_RATE));
        let watch = Watch::default();
        let mut flight_loop = pipeline(&plant, script, watch.clone());
        let (mut idle_ticks, mut ticks) = (0, 0);
        fly(&mut flight_loop, 10.0, |flight_loop, _| {
            ticks += 1;
            idle_ticks += usize::from(flight_loop.setpoint().idle() && watch.thrust.get() == 0.0);
        });
        let expected = if stays { ticks } else { 0 };
        check!(
            idle_ticks == expected,
            "{altitude_m} m: {idle_ticks} of {ticks} idle"
        );
        check!(watch.landed.get() == Some(stays), "{altitude_m} m");
    }
}

/// Most a waypoint descent to the ground's height may take from touching the ground to idling,
/// in s: measured 1.41 s (quad_x), 1.42 s (heavy_quad), and 1.52 s (alia250_hover) straight
/// down, 1.37–1.60 s at the end of a 20 m or 50 m leg, the target aimed half a leash below the
/// ground and the 1 s touchdown hold; 1.8 s leaves 0.2 s.
const WAYPOINT_TO_IDLE_S: f32 = 1.8;

/// Fastest a waypoint descent may touch the ground, in m/s: PX4's `MPC_LAND_SPEED` default
/// (0.7 m/s), which the target is capped at, plus 0.1 m/s; measured 0.71–0.72 m/s straight
/// down, 0.43–0.69 m/s at the end of a leg.
const WAYPOINT_TOUCHDOWN_MPS: f32 = 0.8;

/// Farthest across from the waypoint the vehicle may idle, in m: the 1 m landing radius plus
/// what it slides; measured 0.3–0.9 m at the end of a 20 m or 50 m leg.
const IDLE_FROM_WAYPOINT_M: f32 = 1.5;

/// From 3 m, a waypoint at or within a quarter of the leash above the ground it was armed on
/// idles within [`WAYPOINT_TO_IDLE_S`] of touching it, no faster than
/// [`WAYPOINT_TOUCHDOWN_MPS`], within [`IDLE_FROM_WAYPOINT_M`] of the waypoint, reading
/// landed, and the next waypoint lifts it off; one past the margin never idles. The target
/// stopped at the waypoint would read no touchdown, so it aims below the ground, once over the
/// waypoint (#717).
#[test]
fn a_waypoint_descent_to_the_grounds_height_idles_there() {
    const DESCEND_AT_S: f32 = 10.0;
    const CLIMB_AT_S: f32 = 45.0;
    // (waypoint altitude m, m north, idles)
    let straight_down = [(0.0, 0.0, true), (0.25, 0.0, true), (0.26, 0.0, false)];
    let legs = [(0.0, 20.0, true), (0.25, 20.0, true), (0.0, 50.0, true)];
    // alia250_hover's sim sinks past a low leg's altitude to the ground on the way, as it does
    // without this aim, so it flies straight down only.
    let flights = [
        ("quad_x", airframes::quad_x(), &[straight_down, legs][..]),
        (
            "heavy_quad",
            airframes::heavy_quad(),
            &[straight_down, legs][..],
        ),
        (
            "alia250_hover",
            airframes::alia250_hover(),
            &[straight_down][..],
        ),
    ];
    for (name, airframe, row_sets) in flights {
        for &(altitude_m, north_m, idles) in row_sets.iter().flatten() {
            let script = Script::new(move |t| {
                let (north_m, altitude_m) = match t {
                    t if t < DESCEND_AT_S => (0.0, 3.0),
                    t if t < CLIMB_AT_S => (north_m, altitude_m),
                    _ => (north_m, 2.0),
                };
                ControlInput::Waypoint(WaypointCommand {
                    position_m: Vec2::new(north_m, 0.0),
                    altitude_m,
                    ..Default::default()
                })
            });
            let watch = Watch::default();
            let mut flight_loop = pipeline(&Plant::clean(airframe), script, watch.clone());
            let (mut contact, mut idle, mut landed) = (None, None, None);
            let mut lifted_off = false;
            fly(&mut flight_loop, CLIMB_AT_S + 5.0, |flight_loop, t| {
                let state = flight_loop.state();
                if t > CLIMB_AT_S {
                    lifted_off |= state.position_m.z > 1.0;
                    return;
                }
                if t > DESCEND_AT_S && state.position_m.z < OFF_THE_GROUND_M && contact.is_none() {
                    contact = Some((t, -state.velocity_mps.z));
                }
                if flight_loop.setpoint().idle() && watch.thrust.get() == 0.0 && idle.is_none() {
                    idle = Some((t, (state.position_m.x - north_m).abs()));
                }
                landed = watch.landed.get();
            });
            let case = format!("{name}, {altitude_m} m, {north_m} m north");
            check!(lifted_off, "{case}");
            if !idles {
                check!(idle.is_none(), "{case}");
                continue;
            }
            let (Some((contact_s, sink_mps)), Some((idle_s, off_m))) = (contact, idle) else {
                check!(false, "{case}: contact {contact:?}, idle {idle:?}");
                continue;
            };
            check!(
                idle_s - contact_s < WAYPOINT_TO_IDLE_S,
                "{case}: {} s",
                idle_s - contact_s
            );
            check!(sink_mps < WAYPOINT_TOUCHDOWN_MPS, "{case}: {sink_mps} m/s");
            check!(off_m < IDLE_FROM_WAYPOINT_M, "{case}: {off_m} m");
            check!(landed == Some(true), "{case}");
        }
    }
}

/// Furthest across, in m, from a waypoint at the ground's height a fast leg to it may first
/// touch the ground: the 1 m [`landing_radius_m`] default, where the landing descent starts.
/// Measured 0.72–0.90 m, the furthest alia250_hover's 100 m leg from 3 m; 0.10 m to spare.
///
/// [`landing_radius_m`]: lapwing::guidance::copter::GroundConfig::landing_radius_m
const CONTACT_FROM_WAYPOINT_M: f32 = 1.0;

/// A fast leg to a waypoint at the ground's height, with no cruise speed cap, crosses clear of
/// the ground and lands on the waypoint, never idling in the air. From a 3 m hover 100 m away,
/// aimed at the crossing height from the leg's start, alia250_hover met the ground 91 m short at
/// 8.8 m/s across and never idled (#726); descending along the leg instead, it first touches
/// within [`CONTACT_FROM_WAYPOINT_M`]. At full tilt the vehicle can't follow its descending
/// target, sinking slower than `stopped_mps` with the target well below it, as on the ground,
/// but it crosses far faster than `max_horizontal_mps`: without that condition quad_x and
/// heavy_quad idled at 0.66 m crossing at 12.5–15 m/s (#720). From 20 m, 50 m away, the
/// vehicle arrives high and descends over the waypoint: the leg's line holds the target only
/// until the landing radius. Each lands within [`IDLE_FROM_WAYPOINT_M`], reading landed.
/// alia250_hover flies only the 100 m leg: at the end of shorter legs it settles 1.9–2.2 m
/// off the waypoint on `main` too.
#[test]
fn a_fast_leg_to_a_ground_level_waypoint_lands_on_it() {
    const LEG_AT_S: f32 = 10.0;
    // (airframe, start altitude m, leg m north)
    let cases = [
        ("quad_x", airframes::quad_x(), 3.0, 100.0),
        ("quad_x", airframes::quad_x(), 20.0, 50.0),
        ("heavy_quad", airframes::heavy_quad(), 3.0, 100.0),
        ("heavy_quad", airframes::heavy_quad(), 20.0, 50.0),
        ("alia250_hover", airframes::alia250_hover(), 3.0, 100.0),
    ];
    for (name, airframe, start_m, north_m) in cases {
        let script = Script::new(move |t| {
            let (to_north_m, altitude_m) = if t < LEG_AT_S {
                (0.0, start_m)
            } else {
                (north_m, 0.0)
            };
            ControlInput::Waypoint(WaypointCommand {
                position_m: Vec2::new(to_north_m, 0.0),
                altitude_m,
                ..Default::default()
            })
        });
        let watch = Watch::default();
        let mut flight_loop = pipeline(&Plant::clean(airframe), script, watch.clone());
        let (mut contact, mut idle_in_air, mut idle) = (None, None, None);
        fly(&mut flight_loop, LEG_AT_S + 40.0, |flight_loop, t| {
            let state = flight_loop.state();
            let off_m = (state.position_m.xy() - Vec2::new(north_m, 0.0)).norm();
            if t > LEG_AT_S && state.position_m.z < OFF_THE_GROUND_M && contact.is_none() {
                contact = Some((off_m, state.velocity_mps.xy().norm()));
            }
            if !flight_loop.setpoint().idle() {
                return;
            }
            if state.position_m.z > OFF_THE_GROUND_M && idle_in_air.is_none() {
                idle_in_air = Some((t, state.position_m.z, state.velocity_mps.xy().norm()));
            }
            if idle.is_none() {
                idle = Some(off_m);
            }
        });
        let case = format!("{name}, {north_m} m from {start_m} m");
        check!(
            contact.is_some_and(|(off_m, _)| off_m < CONTACT_FROM_WAYPOINT_M),
            "{case}: (m from the waypoint, across m/s) {contact:?}"
        );
        check!(
            idle_in_air.is_none(),
            "{case}: (t, z m, across m/s) {idle_in_air:?}"
        );
        check!(
            idle.is_some_and(|off_m| off_m < IDLE_FROM_WAYPOINT_M),
            "{case}: {idle:?}"
        );
        check!(watch.landed.get() == Some(true), "{case}");
    }
}

/// Most a descent in a 12 m/s crosswind may take from touching the ground to idling, in s:
/// measured 1.34 s on quad_x, sliding 1.52 m/s downwind at idle; the 1.8 s of
/// [`WAYPOINT_TO_IDLE_S`] leaves 0.46 s.
const CROSSWIND_TO_IDLE_S: f32 = WAYPOINT_TO_IDLE_S;

/// A descent from 3 m to a waypoint at the ground's height in a 12 m/s crosswind idles once
/// down, though the wind slides the vehicle past `max_horizontal_mps` along the ground within
/// the touchdown hold: the speed gates only the hold's start. Gated throughout, quad_x never
/// idled and skated 48 m downwind at hover thrust (#720).
#[test]
fn a_descent_in_a_strong_crosswind_idles_while_sliding() {
    const DESCEND_AT_S: f32 = 10.0;
    let wind = Wind {
        steady_mps: Vec3::new(0.0, 12.0, 0.0),
        ..Default::default()
    };
    let script = Script::new(|t| {
        ControlInput::Waypoint(WaypointCommand {
            altitude_m: if t < DESCEND_AT_S { 3.0 } else { 0.0 },
            ..Default::default()
        })
    });
    let watch = Watch::default();
    let plant = Plant::in_wind(airframes::quad_x(), wind);
    let mut flight_loop = pipeline(&plant, script, watch.clone());
    let (mut contact_s, mut idle_s) = (None, None);
    fly(&mut flight_loop, DESCEND_AT_S + 20.0, |flight_loop, t| {
        let state = flight_loop.state();
        if t > DESCEND_AT_S && state.position_m.z < OFF_THE_GROUND_M && contact_s.is_none() {
            contact_s = Some(t);
        }
        if flight_loop.setpoint().idle() && idle_s.is_none() {
            idle_s = Some(t);
        }
    });
    let (Some(contact_s), Some(idle_s)) = (contact_s, idle_s) else {
        check!(false, "contact {contact_s:?}, idle {idle_s:?}");
        return;
    };
    check!(
        idle_s - contact_s < CROSSWIND_TO_IDLE_S,
        "{} s",
        idle_s - contact_s
    );
    check!(watch.landed.get() == Some(true));
}

/// Most QuadCopterX's heading may swing in the 8 s after a liftoff, in degrees: measured 0.91°
/// on a liftoff from ground idle, armed since its last flight, with the integrals held through
/// the idle (#397), against 3.24° with them cleared there; 2° leaves about 2× margin. The first
/// liftoff after arming, its I terms primed to zero, measured 0.96° on the airframe's yaw trim
/// and 4.13° without it (#712).
const LIFTOFF_SWING_DEG: f32 = 2.0;

/// Seconds after a liftoff the heading swing is watched over.
const SWING_WATCH_S: f32 = 8.0;

/// QuadCopterX's yaw under its trim (#192), hopping twice in altitude hold without disarming:
/// the second liftoff starts from the yaw trim the first flight built, so the heading holds
/// within [`LIFTOFF_SWING_DEG`] (#397).
#[test]
fn a_second_liftoff_keeps_the_yaw_trim() {
    let plant = yaw_trimmed(quadcopter_x_yaw(QUADCOPTER_X_YAW_RATE));
    let swings_deg = two_hop_swings_deg(&plant);
    check!(swings_deg.len() == 2, "{swings_deg:?}");
    let second_deg = swings_deg.get(1).copied().unwrap_or(f32::NAN);
    check!(second_deg < LIFTOFF_SWING_DEG, "{swings_deg:?}");
}

/// QuadCopterX's yaw under its trim (#192), flying QuadCopterX's `yaw_trim`: the first liftoff
/// after arming, its I terms primed to zero, starts from the trim, so the heading holds within
/// [`LIFTOFF_SWING_DEG`] as a liftoff on a held trim does (#712). The airframe's trim (0.43)
/// is a little past the sim's (0.40), as it misses RealFlight's from flight to flight.
#[test]
fn the_first_liftoff_after_arming_starts_from_the_yaw_trim() {
    let mut airframe = quadcopter_x_yaw(QUADCOPTER_X_YAW_RATE);
    airframe.stabilizer.body_rate.yaw_trim = QUADCOPTER_X_YAW_TRIM;
    let swings_deg = two_hop_swings_deg(&yaw_trimmed(airframe));
    check!(swings_deg.len() == 2, "{swings_deg:?}");
    check!(
        swings_deg
            .iter()
            .all(|swing_deg| *swing_deg < LIFTOFF_SWING_DEG),
        "{swings_deg:?}"
    );
}

/// The largest heading swing in the [`SWING_WATCH_S`] after each liftoff, in degrees, armed
/// from the start and hopping twice in altitude hold without disarming: idle, a 6 s
/// throttle-up to 0.6 of climb stick, a hold, down to idle on the ground; again.
fn two_hop_swings_deg(plant: &Plant) -> Vec<f32> {
    let script = Script::new(|t| {
        let climb = match t {
            t if t < 10.0 => -1.0,
            t if t < 16.0 => (t - 10.0) / 6.0 * 0.6,
            t if t < 18.0 => 0.6,
            t if t < 50.0 => 0.0,
            t if t < 70.0 => -1.0,
            t if t < 76.0 => (t - 70.0) / 6.0 * 0.6,
            t if t < 78.0 => 0.6,
            _ => 0.0,
        };
        ControlInput::AltitudeHold(AltitudeHoldCommand {
            climb,
            ..Default::default()
        })
    });
    let mut flight_loop = pipeline(plant, script, Watch::default());
    // (liftoff time s, heading at liftoff rad, largest swing deg)
    let mut liftoffs: Vec<(f32, f32, f32)> = Vec::new();
    let mut airborne = false;
    fly(&mut flight_loop, 90.0, |flight_loop, t| {
        let state = flight_loop.state();
        if !airborne && state.position_m.z > OFF_THE_GROUND_M {
            liftoffs.push((t, state.heading_rad, 0.0));
        }
        airborne = state.position_m.z > OFF_THE_GROUND_M;
        if let Some((liftoff_s, heading_rad, swing_deg)) = liftoffs.last_mut()
            && t - *liftoff_s < SWING_WATCH_S
        {
            let off_deg = wrap_angle(state.heading_rad - *heading_rad)
                .to_degrees()
                .abs();
            *swing_deg = swing_deg.max(off_deg);
        }
    });
    liftoffs.iter().map(|liftoff| liftoff.2).collect()
}

/// Landed with the heading target well off the vehicle's (the yaw stick held through the
/// touchdown, the vehicle stopped turning on the ground), the yaw moment at idle is 0, and the
/// next takeoff holds the heading it landed at within the calm-air band (#443).
#[test]
fn a_landing_off_heading_leaves_no_yaw_moment_at_idle() {
    const LIFT_AT_S: f32 = 25.0;
    let script = Script::new(|t| {
        let (climb, yaw) = match t {
            t if t < 3.0 => (1.0, 0.0),
            t if t < 8.0 => (0.0, 0.0),
            t if t < 12.0 => (-1.0, 0.0),
            // Yawing through the touchdown: the target runs ahead of the stopped heading.
            t if t < 16.0 => (-1.0, 1.0),
            t if t < LIFT_AT_S => (-1.0, 0.0),
            t if t < 28.0 => (0.6, 0.0),
            _ => (0.0, 0.0),
        };
        ControlInput::AltitudeHold(AltitudeHoldCommand {
            climb,
            yaw,
            ..Default::default()
        })
    });
    let watch = Watch::default();
    let mut flight_loop = pipeline(&Plant::clean(airframes::quad_x()), script, watch.clone());
    let mut largest_error_deg: f32 = 0.0;
    let mut idle_moment_max: f32 = 0.0;
    let mut idle_ticks = 0;
    let mut landed_rad = f32::NAN;
    let mut swing_deg: f32 = 0.0;
    let mut liftoff_s = None;
    fly(&mut flight_loop, 40.0, |flight_loop, t| {
        let state = flight_loop.state();
        let setpoint = flight_loop.setpoint();
        if t < LIFT_AT_S && setpoint.idle() {
            idle_ticks += 1;
            idle_moment_max = idle_moment_max.max(watch.yaw_moment.get().abs());
            landed_rad = state.heading_rad;
        } else if t < LIFT_AT_S
            && let lapwing::Setpoint::Attitude(attitude) = setpoint
            && state.position_m.z < OFF_THE_GROUND_M
        {
            let error_deg = wrap_angle(attitude.heading_rad - state.heading_rad).to_degrees();
            largest_error_deg = largest_error_deg.max(error_deg.abs());
        }
        if t > LIFT_AT_S && state.position_m.z > OFF_THE_GROUND_M {
            liftoff_s.get_or_insert(t);
        }
        if liftoff_s.is_some_and(|liftoff_s| t - liftoff_s < SWING_WATCH_S) {
            let off_deg = wrap_angle(state.heading_rad - landed_rad)
                .to_degrees()
                .abs();
            swing_deg = swing_deg.max(off_deg);
        }
    });
    check!(largest_error_deg > 30.0, "landed {largest_error_deg}° off");
    check!(idle_ticks > 0);
    check!(
        idle_moment_max < 1e-3,
        "yaw moment {idle_moment_max} at idle"
    );
    check!(liftoff_s.is_some());
    check!(
        swing_deg < common::CALM_ANGLE_DEG,
        "{swing_deg}° from the landed heading"
    );
}
