//! The liftoff guard (`LiftoffGuard`, acted on by `CrashDisarm`, #985): a liftoff with a corner
//! of the box held until it tips is disarmed while still low, and goes over with the guard's
//! param off; clean liftoffs of every copter stay armed, in wind, off balance, off a slope, and
//! under the sticks. `CrashDisarm` gets the setpoint before each tick, as the examples and the
//! board wire it.
//!
//! A tip here is a stress case, not RealFlight's: the sim's loop recovers from holds as long as
//! RealFlight's (`quail_x4_liftoff`), so these hold longer.

mod common;

use assert2::check;
use lapwing::commanders::{CrashCheckConfig, CrashDisarm};
use lapwing::controllers::Gains;
use lapwing::guidance::copter::CopterGuidance;
use lapwing::params::Params;
use lapwing::stabilizers::copter::CopterStabilizer;
use lapwing::testing::RecordingTelemetry;
use lapwing::{
    AltitudeHoldCommand, Command, Commander, ControlInput, FlightLoop, Vec3, VehicleState,
};
use lapwing_sim::airframes::{self, Airframe};
use lapwing_sim::{Gust, Perturbations, SimCopter, Wind};

use common::roll::tilt_deg;
use common::{Pipeline, fly_checked, hover_at};

type Guarded<C> = Pipeline<CrashDisarm<C>, RecordingTelemetry<1>>;

/// How long a corner is held past the thrust passing the weight, in s, long enough that every
/// row tips onto its back with the guard off. Held 0.8 s, the vehicle reaches 50–81° and
/// recovers (#985).
const TIPPING_HOLDS_S: [f32; 2] = [1.0, 1.5];

/// The box's rear corners, by `ContactPoints::box_corners`' order.
const REAR_CORNERS: [usize; 2] = [2, 3];

/// RealFlight's nose-up pitch trim on the Quail X4, in N·m
/// (`docs/findings/quail-x4-corner-hold.md`).
const REALFLIGHT_TRIM_NM: f32 = 0.11;

/// Highest a tipping liftoff may be disarmed, in m over its start: RealFlight's upsets reach
/// the trip at 0.22 m or lower (#985), plus a third. Measured here 0.13–0.14 m.
const LOW_M: f32 = 0.3;

/// Past this tilt, in degrees, a copter has gone over and won't come back.
const OVER_DEG: f32 = 120.0;

/// How long a liftoff is watched, in s.
const WATCH_S: f32 = 4.0;

/// `vehicle` on `airframe`'s guidance, stabilizer, and mixer, flown by `commander` under the
/// default crash check and liftoff guard, primed.
fn guarded<C: Commander>(airframe: &Airframe, vehicle: SimCopter, commander: C) -> Guarded<C> {
    let commander = CrashDisarm::new(commander, CrashCheckConfig::default()).expect("valid config");
    let mut flight_loop = FlightLoop::new(
        commander,
        vehicle,
        CopterGuidance::new(airframe.guidance),
        CopterStabilizer::new(airframe.stabilizer),
        airframe.mixer,
        RecordingTelemetry::new(),
    );
    flight_loop.prime();
    flight_loop
}

/// What a liftoff showed.
#[derive(Debug, Default)]
struct Liftoff {
    /// The height over the start, in m, of the first disarmed tick after an armed one.
    disarmed_m: Option<f32>,
    crashed: bool,
    peak_tilt_deg: f32,
    peak_height_m: f32,
}

fn watch<C: Commander>(flight_loop: &mut Guarded<C>, seconds: f32) -> Liftoff {
    let start_m = flight_loop.state().position_m.z;
    let mut seen = Liftoff::default();
    let mut was_armed = false;
    fly_checked(flight_loop, seconds, |flight_loop, _| {
        let height_m = flight_loop.state().position_m.z - start_m;
        if was_armed && !flight_loop.armed() && seen.disarmed_m.is_none() {
            seen.disarmed_m = Some(height_m);
        }
        was_armed = flight_loop.armed();
        seen.crashed |= flight_loop.commander().crashed();
        seen.peak_tilt_deg = seen.peak_tilt_deg.max(tilt_deg(flight_loop.state()));
        seen.peak_height_m = seen.peak_height_m.max(height_m);
    });
    seen
}

/// The Quail X4 on its box, on the sim's rate gains or RealFlight's (`lapwing-sitl-realflight`'s
/// `airframes::quail_x4`, #959, #979).
fn quail(realflight_rates: bool) -> Airframe {
    let mut airframe = airframes::quail_x4_on_box();
    if realflight_rates {
        let rates = |p, i| Gains { p, i, d: 0.06 };
        airframe.stabilizer.body_rate.roll_gains = rates(0.772971, 0.154594);
        airframe.stabilizer.body_rate.pitch_gains = rates(0.785888, 0.157178);
    }
    airframe
}

/// Done when: a liftoff with a corner held long enough to tip the vehicle is disarmed while
/// low, and tips with the guard switched off, through its param.
#[test]
fn a_tipping_liftoff_disarms_while_low_and_goes_over_with_the_guard_off() {
    for realflight_rates in [false, true] {
        for trim_nm in [0.0, REALFLIGHT_TRIM_NM] {
            for corner in REAR_CORNERS {
                for hold_s in TIPPING_HOLDS_S {
                    let airframe = quail(realflight_rates);
                    let trim = Perturbations {
                        disturbance_moment_nm: Vec3::new(0.0, trim_nm, 0.0),
                        ..Perturbations::default()
                    };
                    let lift_off = |guard_on: f32| {
                        let vehicle = SimCopter::new(airframe.model, &airframe.mixer)
                            .and_then(|vehicle| vehicle.with_perturbations(trim))
                            .and_then(|vehicle| vehicle.with_pinned_contact_point(corner, hold_s))
                            .expect("a box corner");
                        let mut flight_loop = guarded(&airframe, vehicle, hover_at(5.0));
                        flight_loop
                            .set_param("FS_TKO_CHECK", guard_on)
                            .expect("a switch");
                        // Off, the wreck lies on its back armed until the crash check's 2 s.
                        watch(
                            &mut flight_loop,
                            if guard_on == 1.0 { WATCH_S } else { 2.0 },
                        )
                    };
                    let case = format!(
                        "RealFlight rates {realflight_rates}, trim {trim_nm} N·m, corner {corner} \
                         held {hold_s} s"
                    );
                    let on = lift_off(1.0);
                    println!("{case}: {on:?}");
                    check!(on.crashed, "{case}: {on:?}");
                    check!(
                        on.disarmed_m.is_some_and(|height_m| height_m < LOW_M),
                        "{case}: {on:?}"
                    );
                    check!(on.peak_height_m < LOW_M, "{case}: {on:?}");
                    let off = lift_off(0.0);
                    check!(
                        off.disarmed_m.is_none() && off.peak_tilt_deg > OVER_DEG,
                        "{case}, guard off: {off:?}"
                    );
                }
            }
        }
    }
}

/// Every copter the sim has.
fn copters() -> Vec<(&'static str, Airframe)> {
    let mut copters = airframes::all().to_vec();
    copters.extend([
        ("quadcopter_x", airframes::quadcopter_x()),
        ("quail_x4", airframes::quail_x4()),
        ("quail_x4_on_box", airframes::quail_x4_on_box()),
        ("alia250_hover", airframes::alia250_hover()),
    ]);
    copters
}

/// A copter lifting off cleanly stays armed and climbs away.
fn check_clean<C: Commander>(case: &str, mut flight_loop: Guarded<C>, seconds: f32) {
    let seen = watch(&mut flight_loop, seconds);
    check!(flight_loop.armed() && !seen.crashed, "{case}: {seen:?}");
    // Past the guard's height limit: it watched the whole liftoff.
    check!(seen.peak_height_m > 1.0, "{case}: {seen:?}");
}

/// Winds to 12 m/s, a 1 s gust of 8 m/s over 8 m/s as it lifts off, and a center of gravity to
/// 20 mm off (the hobby-build error #985 sweeps to, over ten times the Quail X4's 1.4 mm).
#[test]
fn clean_waypoint_liftoffs_stay_armed_in_wind_and_off_balance() {
    for (name, airframe) in copters() {
        let weight_n = airframe.model.mass_kg * 9.81;
        for (wind_mps, gust_mps, cg_mm) in [
            (0.0, 0.0, 0.0),
            (8.0, 0.0, 0.0),
            (12.0, 0.0, 0.0),
            (8.0, 8.0, 0.0),
            (0.0, 0.0, 20.0),
            (12.0, 0.0, 20.0),
        ] {
            let wind = Wind {
                steady_mps: Vec3::new(0.0, wind_mps, 0.0),
                gust: Some(Gust {
                    start_s: 0.1,
                    duration_s: 1.0,
                    peak_mps: Vec3::new(0.0, gust_mps, 0.0),
                }),
            };
            let off_balance = Perturbations {
                disturbance_moment_nm: Vec3::new(0.0, weight_n * cg_mm / 1000.0, 0.0),
                ..Perturbations::default()
            };
            let vehicle = SimCopter::new(airframe.model, &airframe.mixer)
                .expect("valid airframe")
                .with_wind(wind)
                .with_perturbations(off_balance)
                .expect("valid perturbations");
            let case = format!("{name}, wind {wind_mps} + {gust_mps} m/s, CG {cg_mm} mm");
            check_clean(&case, guarded(&airframe, vehicle, hover_at(5.0)), WATCH_S);
        }
    }
}

/// Slopes to 20°, on the one airframe with contact points: past the guard's 15° lean, so only
/// its 30° error keeps it from tripping.
#[test]
fn clean_liftoffs_off_a_slope_stay_armed() {
    let airframe = airframes::quail_x4_on_box();
    for slope_deg in [5.0f32, 10.0, 15.0, 20.0, -20.0] {
        for (roll, pitch) in [(1.0, 0.0), (0.0, 1.0)] {
            let slope_rad = slope_deg.to_radians();
            let vehicle = SimCopter::new(airframe.model, &airframe.mixer)
                .and_then(|vehicle| vehicle.with_ground_slope(roll * slope_rad, pitch * slope_rad))
                .expect("contact points");
            let case = format!("slope {slope_deg}°, roll {roll}, pitch {pitch}");
            check_clean(&case, guarded(&airframe, vehicle, hover_at(5.0)), WATCH_S);
        }
    }
}

/// Altitude-hold sticks, asking to climb with a roll stick on and off every `period_s`.
struct Sticks {
    climb: f32,
    roll: f32,
    period_s: f32,
    elapsed_s: f32,
}

impl Commander for Sticks {
    fn next_command(&mut self, dt: f32, _state: &VehicleState) -> Command {
        self.elapsed_s += dt;
        let held = (self.elapsed_s / self.period_s) as u32 % 2 == 0;
        Command::new(
            true,
            ControlInput::AltitudeHold(AltitudeHoldCommand {
                climb: self.climb,
                roll: if held { self.roll } else { 0.0 },
                ..Default::default()
            }),
        )
    }
}

/// A roll stick to its stop and let go, again and again while lifting off: far off the setpoint
/// at each change, but closing on it. (Reversed stop to stop under 0.5 m it can trip.)
#[test]
fn stick_pushes_and_releases_at_liftoff_stay_armed() {
    for (name, airframe) in copters() {
        for roll in [0.5, 1.0] {
            for climb in [0.3, 1.0] {
                for period_s in [0.4, 0.6, 0.8] {
                    let sticks = Sticks {
                        climb,
                        roll,
                        period_s,
                        elapsed_s: 0.0,
                    };
                    let vehicle =
                        SimCopter::new(airframe.model, &airframe.mixer).expect("valid airframe");
                    let case = format!("{name}, roll {roll}, climb {climb}, {period_s} s");
                    check_clean(&case, guarded(&airframe, vehicle, sticks), 6.0);
                }
            }
        }
    }
}
