//! Placeholder pipeline components until ESCs and a transmitter are wired in. They let the
//! full `FlightLoop` run on target so its timing and flash cost are real: the command and
//! motor commands pass through [`black_box`], so the optimizer
//! can't fold the pipeline (or the guidance paths a constant command never takes) away. The core
//! `testing` doubles aren't reused: that feature is dev-only and carries formatting code.

use core::hint::black_box;

use lapwing::{Actuator, ActuatorCommand};
#[cfg(not(feature = "link-native"))]
use lapwing::{Command, Commander, ControlInput, VehicleState};

/// Whether [`HoldCommander`] arms: only with the `bench-armed` feature.
#[cfg(not(feature = "link-native"))]
const HOLD_ARMED: bool = cfg!(feature = "bench-armed");

/// Always commands zero throttle, level; disarmed unless built with `bench-armed`, which
/// makes every tick run guidance, the stabilizer, and the mixer so the loop's timing is real.
/// `arm` passes through [`black_box`], so both builds link the full pipeline and flash cost
/// is the same. Flies only without `link-native`, which flies the link's commands over a hold.
/// TODO(#134): replace with a receiver-driven commander.
#[cfg(not(feature = "link-native"))]
pub struct HoldCommander;

#[cfg(not(feature = "link-native"))]
impl Commander for HoldCommander {
    fn next_command(&mut self, _dt: f32, _current_state: &VehicleState) -> Command {
        black_box(Command::new(HOLD_ARMED, ControlInput::default()))
    }
}

/// Discards motor commands. Replaced by the ESC (PWM/DShot) output driver.
pub struct NullActuator;

impl Actuator for NullActuator {
    fn actuate(&mut self, actuator_command: &ActuatorCommand) {
        black_box(actuator_command);
    }
}
