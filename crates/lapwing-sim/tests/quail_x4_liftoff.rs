//! `main`'s liftoff of the Quail X4 on its box's corners ([`airframes::quail_x4_on_box`]): free
//! on the corners, and with each rear corner held as a hinge until the thrust passes
//! [`RELEASE_THRUST_TO_WEIGHT`] (`SimCopter::with_pinned_contact_point`), the stress case for
//! RealFlight's corner hold (`docs/findings/quail-x4-corner-hold.md`, #985). Each liftoff flies
//! the sim airframe's rate gains and RealFlight's, with no trim and RealFlight's nose-up trim.

mod common;

use assert2::check;
use lapwing::FlightLoop;
use lapwing::Vec3;
use lapwing::controllers::Gains;
use lapwing::guidance::copter::CopterGuidance;
use lapwing::stabilizers::copter::CopterStabilizer;
use lapwing::testing::RecordingTelemetry;
use lapwing_sim::airframes::{self, Airframe};
use lapwing_sim::{Perturbations, SimCopter};

use common::roll::tilt_deg;
use common::{fly, hover_at};

/// The pinned corner lets go once the thrust's upward part passes this many times the weight.
/// RealFlight held a rear corner of the box down at command 0.55 on all four motors, 1.21 times
/// the weight on the Quail's thrust curve (`2.96 · 0.55^1.50`), for 0.44–0.60 s in the open-loop
/// captures that held one; 1.25 holds through that thrust with a margin.
const RELEASE_THRUST_TO_WEIGHT: f32 = 1.25;

/// The box's rear corners, by `ContactPoints::box_corners`' order.
const REAR_LEFT: usize = 2;
const REAR_RIGHT: usize = 3;

/// Past this tilt a liftoff is an upset, as #985's RealFlight tables count one, in degrees.
const UPSET_DEG: f32 = 10.0;

/// How long a liftoff is watched, in s: RealFlight's upsets peaked within 2 s of first motion.
const WATCH_S: f32 = 3.0;

/// The altitude the liftoff climbs to, in m.
const CLIMB_TO_M: f32 = 5.0;

/// The Quail X4's roll and pitch rate gains in RealFlight, `lapwing-sitl-realflight`'s
/// `airframes::quail_x4` (#979): the sim crate can't depend on that crate, so they are copied.
const REALFLIGHT_RATE: Gains = Gains {
    p: 0.756,
    i: 0.54,
    d: 0.0981,
};

/// RealFlight's nose-up pitch trim on the Quail X4, in N·m: its open-loop liftoffs' pitch
/// acceleration free of the ground, 3.8 rad/s² (median of 3.6–4.5), on the sim Quail's pitch
/// inertia, 0.0283 kg·m² (`docs/findings/quail-x4-corner-hold.md`).
const REALFLIGHT_TRIM_NM: f32 = 0.11;

/// [`airframes::quail_x4_on_box`] on its own (sim-autotuned) gains or RealFlight's.
fn airframe(realflight_rates: bool) -> Airframe {
    let mut airframe = airframes::quail_x4_on_box();
    if realflight_rates {
        airframe.stabilizer.body_rate.roll_gains = REALFLIGHT_RATE;
        airframe.stabilizer.body_rate.pitch_gains = REALFLIGHT_RATE;
    }
    airframe
}

/// The peak tilt, in degrees, of `main`'s liftoff to [`CLIMB_TO_M`] on `airframe` under a
/// nose-up `trim_nm`, with corner `pinned` held until [`RELEASE_THRUST_TO_WEIGHT`].
fn peak_tilt_deg(airframe: Airframe, trim_nm: f32, pinned: Option<usize>) -> f32 {
    let trim = Perturbations {
        disturbance_moment_nm: Vec3::new(0.0, trim_nm, 0.0),
        ..Perturbations::default()
    };
    let mut vehicle = SimCopter::new(airframe.model, &airframe.mixer)
        .expect("valid airframe")
        .with_perturbations(trim)
        .expect("valid trim");
    if let Some(index) = pinned {
        vehicle = vehicle
            .with_pinned_contact_point(index, RELEASE_THRUST_TO_WEIGHT)
            .expect("a box corner");
    }
    let mut flight_loop = FlightLoop::new(
        hover_at(CLIMB_TO_M),
        vehicle,
        CopterGuidance::new(airframe.guidance),
        CopterStabilizer::new(airframe.stabilizer),
        airframe.mixer,
        RecordingTelemetry::<1>::new(),
    );
    flight_loop.prime();
    let mut peak_deg = 0.0f32;
    fly(&mut flight_loop, WATCH_S, |flight_loop, _| {
        peak_deg = peak_deg.max(tilt_deg(flight_loop.state()));
    });
    peak_deg
}

/// Each liftoff's peak tilt, printed for the PR (`--nocapture`).
#[test]
fn lifts_off_under_ten_degrees_free_and_with_a_rear_corner_held() {
    for realflight_rates in [false, true] {
        for trim_nm in [0.0, REALFLIGHT_TRIM_NM] {
            for pinned in [None, Some(REAR_LEFT), Some(REAR_RIGHT)] {
                let peak_deg = peak_tilt_deg(airframe(realflight_rates), trim_nm, pinned);
                let row = format!(
                    "RealFlight rates {realflight_rates}, trim {trim_nm} N·m, pinned {pinned:?}"
                );
                println!("{row}: peak tilt {peak_deg:.2}°");
                check!(peak_deg < UPSET_DEG, "{row}: {peak_deg}°");
            }
        }
    }
}
