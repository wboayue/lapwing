//! Flight over ground that falls away, and links that go quiet there: the sim's ground is flat,
//! so [`OverValley`] sinks the height a vehicle reports instead.

use std::time::Duration;

use lapwing::commanders::LinkedCommander;
use lapwing::{
    Actuator, ActuatorCommand, AttitudeCommand, Command, Commander, ControlInput, FlightRegime,
    StateSource, VehicleState,
};

/// `inner` over ground falling away `depth_m` (or rising, when negative) over `over_s` from
/// `from_s`: the height the vehicle reports sinks by that much, and it climbs to hold it.
pub struct OverValley<V> {
    inner: V,
    depth_m: f32,
    from_s: f32,
    over_s: f32,
    /// Without it, the reported position and velocity across are NaN.
    ground_speed_known: bool,
    elapsed_s: f32,
    truth_m: f32,
}

impl<V> OverValley<V> {
    pub fn new(inner: V, depth_m: f32, from_s: f32, over_s: f32) -> Self {
        Self {
            inner,
            depth_m,
            from_s,
            over_s,
            ground_speed_known: true,
            elapsed_s: 0.0,
            truth_m: 0.0,
        }
    }

    pub fn with_ground_speed_known(mut self, known: bool) -> Self {
        self.ground_speed_known = known;
        self
    }

    /// The height over the sim's ground, in m.
    pub fn truth_m(&self) -> f32 {
        self.truth_m
    }
}

impl<V: StateSource> StateSource for OverValley<V> {
    fn state(&mut self, dt: Duration) -> VehicleState {
        let mut state = self.inner.state(dt);
        self.elapsed_s += dt.as_secs_f32();
        self.truth_m = state.position_m.z;
        let share = ((self.elapsed_s - self.from_s) / self.over_s).clamp(0.0, 1.0);
        state.position_m.z -= self.depth_m * share;
        if !self.ground_speed_known {
            for i in 0..2 {
                state.position_m[i] = f32::NAN;
                state.velocity_mps[i] = f32::NAN;
            }
        }
        state
    }
}

impl<V: Actuator> Actuator for OverValley<V> {
    fn actuate(&mut self, command: &ActuatorCommand) {
        self.inner.actuate(command);
    }
}

/// Arms at [`ARM_S`](Self::ARM_S), flies `input`, and chops the throttle at `chop_s`.
pub struct ChopsThrottle {
    /// Flown until its time in s, before `input`.
    first: Option<(ControlInput, f32)>,
    input: ControlInput,
    chop_s: f32,
    elapsed_s: f32,
}

impl ChopsThrottle {
    pub const ARM_S: f32 = 1.5;

    pub fn new(input: ControlInput, chop_s: f32) -> Self {
        Self {
            first: None,
            input,
            chop_s,
            elapsed_s: 0.0,
        }
    }

    /// Flies `first` until `until_s`, then its input: a liftoff before a waypoint below the
    /// arming height, which lifts nothing off.
    pub fn after(self, first: ControlInput, until_s: f32) -> Self {
        Self {
            first: Some((first, until_s)),
            ..self
        }
    }
}

impl Commander for ChopsThrottle {
    fn next_command(&mut self, dt: f32, _state: &VehicleState) -> Command {
        self.elapsed_s += dt;
        let input = if self.elapsed_s >= self.chop_s {
            ControlInput::Attitude(AttitudeCommand::default())
        } else {
            match self.first {
                Some((first, until_s)) if self.elapsed_s < until_s => first,
                _ => self.input,
            }
        };
        Command::new(self.elapsed_s >= Self::ARM_S, input)
    }
}

/// `inner` as a link last heard at `lost_s`.
pub struct HeardUntil<C> {
    inner: C,
    lost_s: f32,
    elapsed_s: f32,
}

impl<C> HeardUntil<C> {
    pub fn new(inner: C, lost_s: f32) -> Self {
        Self {
            inner,
            lost_s,
            elapsed_s: 0.0,
        }
    }
}

impl<C: Commander> Commander for HeardUntil<C> {
    fn next_command(&mut self, dt: f32, state: &VehicleState) -> Command {
        self.elapsed_s += dt;
        self.inner.next_command(dt, state)
    }
}

impl<C: Commander> LinkedCommander for HeardUntil<C> {
    fn since_update_s(&self) -> Option<f32> {
        Some((self.elapsed_s - self.lost_s).max(0.0))
    }

    fn sync_arm(&mut self, _armed: bool) {}

    fn sync_regime(&mut self, _regime: FlightRegime) {}
}
