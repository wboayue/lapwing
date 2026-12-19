//! `airframes::quadcopter_x()` against RealFlight's QuadCopterX: a roll at a body rate,
//! streamed as over the link, stops; the last rates fly on until the failsafe's timeout, then
//! `HoldCommander` rights the vehicle. The height lost and the time to come level match the
//! RealFlight runs on main (`docs/findings/quadcopterx-fall-rights.md`, #892).

mod common;

use assert2::check;
use lapwing_sim::airframes;

use common::Plant;
use common::roll::roll_then_hold;

/// `quadcopter_x()` as RealFlight's QuadCopterX flew: under the steady yaw torque its hovers
/// hold with their yaw trim (`common::yaw`), which takes mixer headroom from the recovery too.
fn realflight_plant() -> Plant {
    let mut plant = common::yaw::yaw_trimmed(airframes::quadcopter_x());
    plant.airframe.stabilizer.body_rate.yaw_trim = common::yaw::QUADCOPTER_X_YAW_TRIM;
    plant
}

/// The RealFlight runs on main that the hold took over upside down (past 110°) and that pass
/// the tick-rate screen, each flown here with the stream RealFlight's ran (its time to the
/// handover less [`LAST_RATES_S`]). The handover tilt lands within 6° of RealFlight's (4°
/// measured), the height lost within 1.0 m (0.6 m measured), and the time to level within
/// 0.75 s (0.51 s measured, at 170°/s and 165°). Without the drag's torque the 170°/s rows lose
/// 18–20 m. These runs are in the fit's set: no run is held out.
///
/// Left out: m170c and m720a, which ran below 245 Hz around the roll; and the runs handed over
/// at 64° and 74°, where the height lost jumps from about 1 m to 5–8 m over a few degrees of
/// handover in both, the sim's jump near 60° and RealFlight's near 70° (the finding's table).
#[test]
fn hold_recovers_from_a_roll_as_realflight_does() {
    // (run, rate °/s, stream s; RealFlight: tilt at handover °, lost m, level s)
    let runs = [
        ("m170a", 170.0, 0.89, 168.0, 10.3, 1.60),
        ("m170b", 170.0, 1.04, 165.0, 11.6, 1.55),
        ("m360c", 360.0, 0.25, 114.0, 6.0, 1.00),
        ("m360", 360.0, 0.40, 164.0, 5.4, 0.82),
    ];
    let plant = realflight_plant();
    for (run, rate_degps, stream_s, tilt_deg, lost_m, level_s) in runs {
        let recovery = roll_then_hold(&plant, rate_degps, stream_s);
        check!(
            (recovery.handover_tilt_deg - tilt_deg).abs() < 6.0,
            "{run}: {recovery:?}"
        );
        check!(
            (recovery.lost_m - lost_m).abs() < 1.0,
            "{run}: {recovery:?}"
        );
        check!(
            (recovery.level_s - level_s).abs() < 0.75,
            "{run}: {recovery:?}"
        );
    }
}
