//! `airframes::quadcopter_x()` against RealFlight's QuadCopterX: a roll at a body rate,
//! streamed as over the link, stops; the last rates fly on until the failsafe's timeout, then
//! `HoldCommander` rights the vehicle. The height lost and the time to come level match the
//! RealFlight runs on main (`docs/findings/quadcopterx-fall-rights.md`, #892).

mod common;

use assert2::check;
use lapwing::commanders::{Fallback, HoldCommander};
use lapwing::{AbsoluteRateCommand, Command, Commander, ControlInput, VehicleState};
use lapwing_sim::airframes;

use common::{Plant, TICK};

/// Where the roll starts, in m: RealFlight's runs flew from 70 m.
const ALTITUDE_M: f32 = 70.0;

/// Seconds the climb to [`ALTITUDE_M`] and the hover there get to settle.
const SETTLE_S: f32 = 40.0;

/// How long the last rates fly after the stream stops, before the hold takes over, in s:
/// RealFlight's runs handed over 0.18–0.20 s after the stream's last message.
const LAST_RATES_S: f32 = 0.2;

/// Seconds flown after the handover: every RealFlight run had come level within 3.2 s.
const RECOVERY_S: f32 = 8.0;

/// Tilt past which the vehicle isn't level, in degrees (the runs' time to level).
const LEVEL_DEG: f32 = 10.0;

/// Climbs to [`ALTITUDE_M`], streams a roll at `rate_radps` for `stream_s`, flies those rates
/// on for [`LAST_RATES_S`], then hands over to the hold, as the failsafe does.
struct RollThenHold {
    elapsed_s: f32,
    rate_radps: f32,
    stream_s: f32,
    hover_thrust: f32,
    hold: HoldCommander,
    engaged: bool,
    last: Command,
}

impl Commander for RollThenHold {
    fn next_command(&mut self, dt: f32, state: &VehicleState) -> Command {
        self.elapsed_s += dt;
        let rolling_s = self.elapsed_s - SETTLE_S;
        let command = if rolling_s < 0.0 {
            Command::new(
                true,
                ControlInput::Waypoint(common::waypoint(0.0, 0.0, ALTITUDE_M)),
            )
        } else if rolling_s < self.stream_s + LAST_RATES_S {
            Command::new(
                true,
                ControlInput::AbsoluteRate(AbsoluteRateCommand {
                    roll_radps: self.rate_radps,
                    thrust: self.hover_thrust,
                    ..Default::default()
                }),
            )
        } else {
            if !self.engaged {
                self.hold.engage(state, &self.last);
                self.engaged = true;
            }
            self.hold.next_command(dt, state)
        };
        self.last = command;
        command
    }
}

/// What one roll and recovery did.
#[derive(Debug)]
struct Recovery {
    /// Tilt from level when the hold took over, in degrees.
    handover_tilt_deg: f32,
    /// Height lost below where the roll started, in m.
    lost_m: f32,
    /// Seconds after the handover until the tilt stays within [`LEVEL_DEG`].
    level_s: f32,
}

/// Tilt from level (the body's z axis from the vertical), in degrees.
fn tilt_deg(state: &VehicleState) -> f32 {
    let q = &state.attitude;
    let up_cosine = 1.0 - 2.0 * (q.i * q.i + q.j * q.j);
    up_cosine.clamp(-1.0, 1.0).acos().to_degrees()
}

/// `quadcopter_x()` as RealFlight's QuadCopterX flew: under the steady yaw torque its hovers
/// hold with their yaw trim (`common::yaw`), which takes mixer headroom from the recovery too.
fn realflight_plant() -> Plant {
    let mut plant = common::yaw::yaw_trimmed(airframes::quadcopter_x());
    plant.airframe.stabilizer.body_rate.yaw_trim = common::yaw::QUADCOPTER_X_YAW_TRIM;
    plant
}

/// Flies `plant` through a roll at `rate_degps` streamed for `stream_s` and the hold's recovery.
fn roll_then_hold(plant: &Plant, rate_degps: f32, stream_s: f32) -> Recovery {
    // The runs raised the full-scale roll rate 10°/s past the roll's, so it flew unclipped.
    let mut stabilizer = plant.airframe.stabilizer;
    stabilizer.full_scale_rates_radps.x = (rate_degps + 10.0).to_radians();
    let plant = plant.with_config(stabilizer);
    let commander = RollThenHold {
        elapsed_s: 0.0,
        rate_radps: rate_degps.to_radians(),
        stream_s,
        hover_thrust: plant.airframe.guidance.altitude.hover_thrust,
        hold: HoldCommander::default(),
        engaged: false,
        last: Command::default(),
    };
    let mut flight_loop = common::sim_loop_with(&plant, commander);
    common::fly(&mut flight_loop, SETTLE_S, |_, _| {});
    let start_m = flight_loop.state().position_m.z;
    assert!((start_m - ALTITUDE_M).abs() < 0.5, "settled at {start_m} m");
    common::fly(&mut flight_loop, stream_s + LAST_RATES_S, |_, _| {});
    let handover_tilt_deg = tilt_deg(flight_loop.state());
    let mut lowest_m = start_m;
    let mut level_s = 0.0;
    common::fly(&mut flight_loop, RECOVERY_S, |flight_loop, t_s| {
        let state = flight_loop.state();
        lowest_m = lowest_m.min(state.position_m.z);
        if tilt_deg(state) > LEVEL_DEG {
            level_s = t_s + TICK.as_secs_f32();
        }
    });
    Recovery {
        handover_tilt_deg,
        lost_m: start_m - lowest_m,
        level_s,
    }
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
