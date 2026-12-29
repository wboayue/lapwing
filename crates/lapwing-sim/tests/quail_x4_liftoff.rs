//! The Quail X4's liftoff on its box's corners ([`airframes::quail_x4_on_box`]): a waypoint hold
//! 5 m over the origin (`WaypointFollower`) on `CopterGuidance` and `CopterStabilizer` with the
//! airframe's config, free on the corners, and with each rear corner held as a hinge for a
//! RealFlight upset's hold ([`UPSET_HOLDS_S`], `SimCopter::with_pinned_contact_point`), the
//! stress case for RealFlight's corner hold (`docs/findings/quail-x4-corner-hold.md`, #985).
//! Each liftoff flies the sim airframe's rate gains and RealFlight's, with no trim and
//! RealFlight's nose-up trim.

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

/// How long the pinned corner is held past the first step the thrust's upward part passes the
/// weight, in s: RealFlight's upsets in 50 liftoffs kept a corner down 0.186–0.361 s past first
/// motion (median 0.308), and a later build's 0.372 s, and first motion came as the thrust
/// reached the weight (0.97–1.02 times it, `docs/findings/quail-x4-corner-hold.md`). Its clean
/// liftoffs, 0.108–0.245 s, overlap the shortest.
const UPSET_HOLDS_S: [f32; 4] = [0.19, 0.31, 0.36, 0.37];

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
/// `airframes::quail_x4` (#959, #979): the sim crate can't depend on that crate, so they are copied.
const REALFLIGHT_ROLL_RATE: Gains = Gains {
    p: 0.772971,
    i: 0.154594,
    d: 0.06,
};
const REALFLIGHT_PITCH_RATE: Gains = Gains {
    p: 0.785888,
    i: 0.157178,
    d: 0.06,
};

/// RealFlight's nose-up pitch trim on the Quail X4, in N·m: its open-loop liftoffs' pitch
/// acceleration free of the ground, 3.8 rad/s² (median of 3.6–4.5), on the sim Quail's pitch
/// inertia, 0.0283 kg·m² (`docs/findings/quail-x4-corner-hold.md`).
const REALFLIGHT_TRIM_NM: f32 = 0.11;

/// [`airframes::quail_x4_on_box`] on its own (sim-autotuned) gains or RealFlight's.
fn airframe(realflight_rates: bool) -> Airframe {
    let mut airframe = airframes::quail_x4_on_box();
    if realflight_rates {
        airframe.stabilizer.body_rate.roll_gains = REALFLIGHT_ROLL_RATE;
        airframe.stabilizer.body_rate.pitch_gains = REALFLIGHT_PITCH_RATE;
    }
    airframe
}

/// The peak tilt, in degrees, of the liftoff to [`CLIMB_TO_M`] on `airframe` under a nose-up
/// `trim_nm`, with corner `pinned` held for its hold, in s.
fn peak_tilt_deg(airframe: Airframe, trim_nm: f32, pinned: Option<(usize, f32)>) -> f32 {
    let trim = Perturbations {
        disturbance_moment_nm: Vec3::new(0.0, trim_nm, 0.0),
        ..Perturbations::default()
    };
    let mut vehicle = SimCopter::new(airframe.model, &airframe.mixer)
        .expect("valid airframe")
        .with_perturbations(trim)
        .expect("valid trim");
    if let Some((index, hold_s)) = pinned {
        vehicle = vehicle
            .with_pinned_contact_point(index, hold_s)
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

/// One liftoff: RealFlight's rate gains or the sim's, the trim in N·m, the corner pinned and
/// its hold in s.
type Row = (bool, f32, Option<(usize, f32)>);

/// Every liftoff: each rate gains and trim, free and each rear corner for each upset hold.
fn rows() -> Vec<Row> {
    let mut rows = Vec::new();
    for realflight_rates in [false, true] {
        for trim_nm in [0.0, REALFLIGHT_TRIM_NM] {
            rows.push((realflight_rates, trim_nm, None));
            for hold_s in UPSET_HOLDS_S {
                for corner in [REAR_LEFT, REAR_RIGHT] {
                    rows.push((realflight_rates, trim_nm, Some((corner, hold_s))));
                }
            }
        }
    }
    rows
}

/// Flies `rows`, printing each peak tilt for the PR (`--nocapture`), each under [`UPSET_DEG`].
fn check_under_upset(rows: impl Iterator<Item = Row>) {
    for (realflight_rates, trim_nm, pinned) in rows {
        let peak_deg = peak_tilt_deg(airframe(realflight_rates), trim_nm, pinned);
        let row =
            format!("RealFlight rates {realflight_rates}, trim {trim_nm} N·m, pinned {pinned:?}");
        println!("{row}: peak tilt {peak_deg:.2}°");
        check!(peak_deg < UPSET_DEG, "{row}: {peak_deg}°");
    }
}

#[test]
fn lifts_off_under_ten_degrees_free_and_with_a_rear_corner_held() {
    check_under_upset(rows().into_iter());
}
