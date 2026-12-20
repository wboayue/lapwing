//! A roll at a body rate, streamed as over the link, that stops: the last rates fly on until
//! the failsafe's timeout, then `HoldCommander` rights the vehicle, as in RealFlight's runs
//! (`docs/findings/quadcopterx-fall-rights.md`, #892).

use lapwing::commanders::{Fallback, HoldCommander};
use lapwing::{AbsoluteRateCommand, Command, Commander, ControlInput, VehicleState};

use super::{Plant, TICK};

/// Where the roll starts, in m: RealFlight's runs flew from 70 m.
pub const ALTITUDE_M: f32 = 70.0;

/// Seconds the climb to [`ALTITUDE_M`] and the hover there get to settle.
pub const SETTLE_S: f32 = 40.0;

/// How long the last rates fly after the stream stops, before the hold takes over, in s:
/// RealFlight's runs handed over 0.18–0.20 s after the stream's last message.
pub const LAST_RATES_S: f32 = 0.2;

/// Seconds flown after the handover: every RealFlight run had come level within 3.2 s.
pub const RECOVERY_S: f32 = 8.0;

/// Tilt past which the vehicle isn't level, in degrees (the runs' time to level).
pub const LEVEL_DEG: f32 = 10.0;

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
                ControlInput::Waypoint(super::waypoint(0.0, 0.0, ALTITUDE_M)),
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
pub struct Recovery {
    /// Tilt from level when the hold took over, in degrees.
    pub handover_tilt_deg: f32,
    /// Height lost below where the roll started, in m.
    pub lost_m: f32,
    /// Seconds after the handover until the tilt stays within [`LEVEL_DEG`].
    pub level_s: f32,
    /// Fastest the vehicle tilted (roll and pitch rates together) after the handover while
    /// within 90° of level, the upright half where the hold turns it back, in °/s.
    pub upright_rate_degps: f32,
}

/// Tilt from level (the body's z axis from the vertical), in degrees.
pub fn tilt_deg(state: &VehicleState) -> f32 {
    let q = &state.attitude;
    let up_cosine = 1.0 - 2.0 * (q.i * q.i + q.j * q.j);
    up_cosine.clamp(-1.0, 1.0).acos().to_degrees()
}

/// Flies `plant` through a roll at `rate_degps` streamed for `stream_s` and the hold's recovery.
pub fn roll_then_hold(plant: &Plant, rate_degps: f32, stream_s: f32) -> Recovery {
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
    let mut flight_loop = super::sim_loop_with(&plant, commander);
    super::fly(&mut flight_loop, SETTLE_S, |_, _| {});
    let start_m = flight_loop.state().position_m.z;
    assert!((start_m - ALTITUDE_M).abs() < 0.5, "settled at {start_m} m");
    super::fly(&mut flight_loop, stream_s + LAST_RATES_S, |_, _| {});
    let handover_tilt_deg = tilt_deg(flight_loop.state());
    let mut lowest_m = start_m;
    let mut level_s = 0.0;
    let mut upright_rate_degps = 0.0_f32;
    super::fly(&mut flight_loop, RECOVERY_S, |flight_loop, t_s| {
        let state = flight_loop.state();
        lowest_m = lowest_m.min(state.position_m.z);
        let tilt_deg = tilt_deg(state);
        if tilt_deg > LEVEL_DEG {
            level_s = t_s + TICK.as_secs_f32();
        }
        if tilt_deg < 90.0 {
            let tilt_rate_degps = state.angular_velocity_radps.xy().norm().to_degrees();
            upright_rate_degps = upright_rate_degps.max(tilt_rate_degps);
        }
    });
    Recovery {
        handover_tilt_deg,
        lost_m: start_m - lowest_m,
        level_s,
        upright_rate_degps,
    }
}
