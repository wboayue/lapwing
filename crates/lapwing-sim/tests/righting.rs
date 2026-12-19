//! The attitude loop's righting rate: a hold that takes over an upside-down vehicle turns it
//! back faster than the everyday rate cap, and a full stick reversal in attitude flight, a
//! large tilt error between two tilts short of the righting angle, flies at the everyday cap
//! (#892).

mod common;

use assert2::check;
use lapwing::{AttitudeCommand, Command, Commander, ControlInput, VehicleState};
use lapwing_sim::airframes;

use common::Plant;
use common::roll::roll_then_hold;

/// Roll rate that leaves `quad_x` upside down when its stream stops, in °/s: the hold takes over
/// at 105–173° for streams of 0.5–1.0 s.
const ROLL_DEGPS: f32 = 170.0;

/// Fastest a hold may turn an upside-down `quad_x` back no faster than, in °/s: halfway between
/// its everyday cap (115°/s) and the righting rate (220°/s), so the rate loop's overshoot past
/// either doesn't decide it. Measured 195–207°/s, and 114–125°/s with the righting rate at 0.
const RIGHTING_MIN_DEGPS: f32 = 167.5;

/// A hold taking over `quad_x` upside down turns it back past the everyday rate cap, at the
/// righting rate: the tilt and its error are both past the righting angle. On `quad_x`, whose
/// drag acts through its center of mass, the attitude loop alone turns it upright; there it
/// comes level in 1.2–2.6 s and loses 17–21 m, against 2.1–3.1 s and 23–25 m at the everyday
/// cap.
#[test]
fn a_hold_turns_an_upside_down_vehicle_back_at_the_righting_rate() {
    let plant = Plant::clean(airframes::quad_x());
    for tenths in 5..=10 {
        let stream_s = tenths as f32 * 0.1;
        let recovery = roll_then_hold(&plant, ROLL_DEGPS, stream_s);
        check!(
            recovery.upright_rate_degps > RIGHTING_MIN_DEGPS,
            "{stream_s:.1} s: {recovery:?}"
        );
    }
}

/// Seconds hovering at the waypoint before the sticks.
const SETTLE_S: f32 = 20.0;

/// Seconds each stick side is held.
const HOLD_S: f32 = 2.0;

/// Hovers, then holds the sticks full one way for [`HOLD_S`], then full the other.
struct Reversal {
    elapsed_s: f32,
    throttle: f32,
    /// Pitch along with roll: a diagonal.
    diagonal: bool,
}

impl Commander for Reversal {
    fn next_command(&mut self, dt: f32, _state: &VehicleState) -> Command {
        self.elapsed_s += dt;
        if self.elapsed_s < SETTLE_S {
            return Command::new(
                true,
                ControlInput::Waypoint(common::waypoint(0.0, 0.0, 50.0)),
            );
        }
        let stick = if self.elapsed_s < SETTLE_S + HOLD_S {
            -1.0
        } else {
            1.0
        };
        let pitch = if self.diagonal { stick } else { 0.0 };
        Command::new(
            true,
            ControlInput::Attitude(AttitudeCommand {
                throttle: self.throttle,
                roll: stick,
                pitch,
                yaw: 0.0,
            }),
        )
    }
}

/// The largest roll and pitch rates `quad_x` flies through a full stick reversal, and its
/// attitude loop's everyday cap, in rad/s.
fn reversal_peak_radps(diagonal: bool) -> (f32, f32, f32) {
    let mut plant = Plant::clean(airframes::quad_x());
    let stabilizer = plant.airframe.stabilizer;
    let cap_radps = stabilizer.attitude.max_rate_radps.x;
    plant = plant.with_config(stabilizer);
    let throttle = plant.airframe.guidance.altitude.hover_thrust;
    let commander = Reversal {
        elapsed_s: 0.0,
        throttle,
        diagonal,
    };
    let mut flight_loop = common::sim_loop_with(&plant, commander);
    common::fly(&mut flight_loop, SETTLE_S + HOLD_S, |_, _| {});
    let (mut roll_radps, mut pitch_radps) = (0.0_f32, 0.0_f32);
    common::fly(&mut flight_loop, HOLD_S, |flight_loop, _| {
        let rates = flight_loop.state().angular_velocity_radps;
        roll_radps = roll_radps.max(rates.x.abs());
        pitch_radps = pitch_radps.max(rates.y.abs());
    });
    (roll_radps, pitch_radps, cap_radps)
}

/// Most a reversal's roll or pitch rate may pass the everyday cap, as a share: the rate loop's
/// overshoot. Measured 1.009 (diagonal pitch), the same with righting off; the error-only gate
/// flew 1.92 (220°/s on a 115°/s cap). 5% margin.
const MAX_OVER_CAP: f32 = 1.05;

/// A full roll, and a full diagonal, stick reversal flies at the everyday rate cap: the 90°
/// (roll) and about 83° (diagonal) tilt errors are past the righting angle, but the tilts
/// aren't.
#[test]
fn a_stick_reversal_turns_at_the_everyday_rate_cap() {
    for diagonal in [false, true] {
        let (roll_radps, pitch_radps, cap_radps) = reversal_peak_radps(diagonal);
        let limit_radps = MAX_OVER_CAP * cap_radps;
        check!(
            roll_radps <= limit_radps,
            "diagonal {diagonal}: roll {roll_radps}"
        );
        check!(
            pitch_radps <= limit_radps,
            "diagonal {diagonal}: pitch {pitch_radps}"
        );
    }
}
