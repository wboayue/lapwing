//! The attitude loop's righting rate: a hold that takes over an upside-down vehicle turns it
//! back faster than the everyday rate cap, and a full stick reversal in attitude flight, a
//! large tilt error between two tilts short of the righting angle, flies at the everyday cap
//! (#892).

mod common;

use assert2::check;
use lapwing::{AttitudeCommand, Command, Commander, ControlInput, Vec2, VehicleState};
use lapwing_sim::airframes;

use common::Plant;
use common::roll::roll_then_hold;

/// Roll rate that leaves `quad_x` upside down when its stream stops, in °/s: the hold takes over
/// at 105–173° for streams of 0.5–1.0 s.
const ROLL_DEGPS: f32 = 170.0;

/// Least peak rate, in °/s, at which a hold must turn an upside-down `quad_x` back: halfway
/// between its everyday cap (115°/s) and the righting rate (220°/s), so the rate loop's
/// overshoot past either doesn't decide it. Measured 173–198°/s (195–207°/s with the braking
/// jerk limit off, #973), and 114–125°/s with the righting rate at 0.
const RIGHTING_MIN_DEGPS: f32 = 167.5;

/// A hold taking over `quad_x` upside down turns it back past the everyday rate cap, at the
/// righting rate: the tilt and its error are both past the righting angle. On `quad_x`, whose
/// drag acts through its center of mass, the attitude loop alone turns it upright; there it
/// comes level in 1.1–2.6 s and loses 18–21 m, against 2.1–3.1 s and 23–25 m at the everyday
/// cap. The braking jerk limit slows the hold's first swing back: with it off, 1.2–2.6 s and
/// 17–21 m at 195–207°/s (#973).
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
/// attitude loop's everyday cap, in rad/s. Its stick and angle caps are `cap_deg` on both
/// axes, and its righting angle the least `validate` takes for them: the tilt they combine to.
fn reversal_peak_radps(diagonal: bool, cap_deg: f32) -> (f32, f32, f32) {
    let mut plant = Plant::clean(airframes::quad_x());
    let cap_rad = cap_deg.to_radians();
    plant.airframe.guidance.max_stick_angles_rad = Vec2::repeat(cap_rad);
    let mut stabilizer = plant.airframe.stabilizer;
    stabilizer.attitude.max_angles_rad = Vec2::repeat(cap_rad);
    // A hair past the combined tilt, so rounding can't put it under.
    let combined_tilt_rad = (cap_rad.cos() * cap_rad.cos()).acos() + 1e-5;
    stabilizer.attitude.righting_error_rad = combined_tilt_rad;
    let plant = plant.with_config(stabilizer);
    let cap_radps = plant.airframe.stabilizer.attitude.max_rate_radps.x;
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
/// overshoot. Measured 1.009–1.013 (diagonal pitch, 45–60° caps), 1.009 with righting off at
/// 45°; the error-only gate flew 1.92 (220°/s on a 115°/s cap), and a 60° righting angle under
/// 60° caps 1.81. 5% margin.
const MAX_OVER_CAP: f32 = 1.05;

/// A full roll, and a full diagonal, stick reversal flies at the everyday rate cap, with the
/// righting angle as low as `validate` lets it sit for the caps: at the default 45° caps it is
/// the default 60°, which the diagonal's tilt reaches. The tilt errors (90° and more) are
/// past it; the tilts aren't.
#[test]
fn a_stick_reversal_turns_at_the_everyday_rate_cap() {
    for (diagonal, cap_deg) in [(false, 45.0), (true, 45.0), (true, 50.0), (true, 60.0)] {
        let (roll_radps, pitch_radps, cap_radps) = reversal_peak_radps(diagonal, cap_deg);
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
