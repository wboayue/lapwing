use std::time::{Duration, Instant};

use log::{debug, info, warn};
use realflight_bridge::{
    BridgeError, ControlInputs, Quaternion as RealFlightQuaternion, RealFlightBridge,
    SimulatorState,
};
use stable_flight::Vec3;
use stable_flight::nalgebra::{Quaternion, UnitQuaternion};

use stable_flight::{Actuator, ActuatorCommand, GRAVITY, StateSource, VehicleState};

use crate::airframes::Airframe;
use crate::{ActuatorMapping, MappingError, SimTime, TrueWind};
use health::LinkHealth;
use thiserror::Error;

mod health;
#[cfg(test)]
mod tests;

/// [`RealFlightVehicle`] logs an exchange slower than this at `debug` (five ticks at 250 Hz),
/// to tell a stall in the RealFlight round trip from one elsewhere in the tick. The
/// `exchange-latency-realflight` example's default threshold.
pub const SLOW_EXCHANGE: Duration = Duration::from_millis(20);

/// I/O timeout for a `RealFlightRemoteBridge` (`with_timeouts`), as the examples use it:
/// realflight-bridge's own default, which `with_timeouts` doesn't expose.
///
/// It stays above the proxy's request timeout (150 ms by default), so a slow RealFlight comes
/// back as `BridgeError::Simulator` on a connection still in sync, not as a client timeout. A
/// client timeout is a `BridgeError::Connection`: the connection is dropped, and
/// [`with_reconnect`](RealFlightVehicle::with_reconnect) rebuilds it.
pub const REMOTE_IO_TIMEOUT: Duration = Duration::from_millis(250);

/// Attempts at the aircraft reset in [`RealFlightVehicle::new`]: RealFlight can take longer than
/// the proxy's request timeout to reset, which comes back as `BridgeError::Simulator` on a
/// connection that's still usable.
const RESET_ATTEMPTS: usize = 3;

/// Builds a fresh bridge after the connection is lost; see
/// [`RealFlightVehicle::with_reconnect`].
type Reconnect<T> = Box<dyn FnMut() -> Result<T, BridgeError> + Send>;

/// Configuration parameters for connecting to a RealFlight simulation environment.
///
/// This structure combines the communication bridge with the channel mapping and the airframe's
/// body rotation. [`from_airframe`](Self::from_airframe) takes both from an
/// [`Airframe`](crate::airframes::Airframe), so a flight example doesn't repeat them.
///
/// # Type Parameters
///
/// * `T` - The type implementing `RealFlightBridge` for simulator communication.
///
/// # Examples
///
/// ```no_run
/// use stable_flight_sitl_realflight::realflight_bridge::RealFlightLocalBridge;
/// use stable_flight_sitl_realflight::{ActuatorMapping, RealFlightConfiguration};
/// use stable_flight::nalgebra::UnitQuaternion;
///
/// let bridge = RealFlightLocalBridge::new().expect("Failed to create bridge");
/// let config = RealFlightConfiguration {
///     mapping: ActuatorMapping::default(),
///     body_rotation: UnitQuaternion::identity(),
///     bridge,
/// };
/// ```
pub struct RealFlightConfiguration<T>
where
    T: RealFlightBridge,
{
    /// Configuration mapping actuator commands to simulator channels.
    pub mapping: ActuatorMapping,
    /// The vehicle's body frame expressed in RealFlight's: the attitude the vehicle reports when
    /// RealFlight reads level. Identity for a model whose RealFlight frame is already the
    /// vehicle's; see [Body rotation](RealFlightVehicle#body-rotation).
    pub body_rotation: UnitQuaternion<f32>,
    /// The bridge implementation for RealFlight communication.
    pub bridge: T,
}

impl<T: RealFlightBridge> RealFlightConfiguration<T> {
    /// A configuration over `bridge` with `airframe`'s channel mapping and body rotation.
    ///
    /// # Examples
    ///
    /// ```no_run
    /// use stable_flight_sitl_realflight::realflight_bridge::RealFlightLocalBridge;
    /// use stable_flight_sitl_realflight::{RealFlightConfiguration, airframes};
    ///
    /// let bridge = RealFlightLocalBridge::new().expect("Failed to create bridge");
    /// let config = RealFlightConfiguration::from_airframe(&airframes::explora_vtol(), bridge);
    /// ```
    pub fn from_airframe<G, S, M>(airframe: &Airframe<G, S, M>, bridge: T) -> Self {
        RealFlightConfiguration {
            mapping: airframe.mapping,
            body_rotation: airframe.body_rotation,
            bridge,
        }
    }
}

/// A vehicle implementation interfacing with the RealFlight flight simulator.
///
/// This struct provides a bridge between generic vehicle control commands and the
/// RealFlight simulation environment, handling both actuator commands and state updates.
///
/// # Type Parameters
///
/// * `T` - The type implementing `RealFlightBridge` for simulator communication.
///
/// # Timing
///
/// RealFlight Link sends controls and returns state in one round-trip, so each tick makes
/// exactly one exchange, in [`Actuator::actuate`]. [`StateSource::state`] returns
/// the state cached from that exchange: guidance and the stabilizer on tick *n* see the state RealFlight
/// reported when it received tick *n − 1*'s controls, one tick old. The one exception is the
/// priming call (`dt == Duration::ZERO`), which makes an exchange with neutral inputs so the
/// first state is real; if that exchange fails, it logs an error and returns a default state
/// with its position unknown (NaN), so nothing anchors to a position never read. `exchange_data` is a blocking network round-trip, so a slow link
/// stalls the tick; an exchange over 20 ms is logged at `debug` with its duration. The bridge
/// bounds the stall: `RealFlightRemoteBridge` times each call out ([`REMOTE_IO_TIMEOUT`]), its
/// proxy each simulator request (150 ms by default), and `RealFlightLocalBridge` each simulator
/// request. A proxy-side timeout is a `BridgeError::Simulator`, retried on the same bridge; a
/// client-side one is a `BridgeError::Connection` (see Connection loss). See the core
/// `Vehicle` docs for the cross-backend contract.
///
/// # Connection loss
///
/// A failed exchange is logged at most once a second, with a count of the failures skipped in
/// between. `state` keeps returning the last state RealFlight reported until an exchange
/// succeeds again: outputs computed meanwhile never reach the simulator, and the controllers
/// only wind up against a frozen error, bounded by their `max_integral`.
/// [`state_is_stale`](RealFlightVehicle::state_is_stale) tells the caller, e.g. so an autotune
/// doesn't measure the frozen state, or judge the jump when the link comes back.
///
/// A `BridgeError::Connection` can leave the bridge unusable (a remote bridge is then out of
/// sync for good). With [`with_reconnect`](RealFlightVehicle::with_reconnect), the vehicle
/// drops the bridge at once (closing its connection: the RealFlight proxy serves one client at a
/// time, and accepts a new one only once the old one disconnects), waits 0.5 s, and builds a new bridge, doubling the wait after each failed
/// attempt up to 4 s (`INITIAL_BACKOFF_S`, `MAX_BACKOFF_S` in `vehicle/health.rs`). A new
/// bridge gets `disable_rc` again (but no aircraft reset: it is mid-flight) and replaces the old
/// one. A `Connection` or `Simulator` error from `disable_rc` fails the attempt (RC isn't known to
/// be off); RealFlight keeps the Link controller across connections, so it may answer with a SOAP
/// fault, which is logged and ignored as in [`new`](RealFlightVehicle::new). Waits count the ticks' nominal `dt`, and an
/// attempt blocks its tick for as long as building the bridge takes, so give the closure a short
/// connect timeout. Other errors, or any error without the hook, just retry the exchange on
/// the next tick.
///
/// # Frames
///
/// RealFlight's axes are undocumented and inconsistent across fields. A live capture (the
/// `capture-state-realflight` example) shows: position `x` east and `y` north, with altitude above
/// sea level; world velocity NED; the quaternion in `(w, y, x, -z)` order relative to NED → FRD;
/// azimuth and yaw rate counterclockwise-positive (nose left); roll, inclination, and roll and
/// pitch rates in the contract's sense; angles in degrees. World acceleration is unreliable, so it
/// is derived from the FRD body specific force. That force is wrong too while the aircraft touches
/// the ground (#79), so there the vertical acceleration is the change in climb rate since the last
/// tick, which holds a landing's jolt, and the horizontal is 0. The first tick off the ground takes
/// its vertical acceleration the same way, for a bounce's. Body rates are passed on as reported in
/// the air. On the ground the reported ones are false (`docs/findings/realflight-ground-rates.md`),
/// so there they are the turn between this tick's attitude and the last one's. This type converts
/// all of these to the `VehicleState` frame contract (north/east/up, radians) at the boundary.
///
/// # Body rotation
///
/// Some models' RealFlight body frame isn't the vehicle's. The eXplora VTOL tailsitter reads level
/// sitting on its tail (a hover-level, copter-style frame), while a tailsitter's body frame is the
/// airplane's, x along the nose, so that hover is pitch +90°. Like a flight controller
/// board's mounting, this is a constant rotation applied at the boundary:
/// [`RealFlightConfiguration::body_rotation`] `m`, the vehicle's body frame expressed in
/// RealFlight's. With RealFlight's attitude `q_rf`, the vehicle's attitude is `q_rf · m`, and
/// body rates and specific force (RF frame) are rotated by `m⁻¹`. World-frame quantities don't
/// change. The eXplora's `m` is +90° about body y: on its tail it reads pitch +90°, and level
/// forward flight reads pitch 0.
///
/// # Examples
///
/// ```no_run
/// use stable_flight_sitl_realflight::realflight_bridge::RealFlightLocalBridge;
/// use stable_flight_sitl_realflight::{ActuatorMapping, RealFlightConfiguration, RealFlightVehicle};
/// use stable_flight::nalgebra::UnitQuaternion;
/// use stable_flight::{Actuator, ActuatorCommand, StateSource};
/// use std::time::Duration;
///
/// let mut vehicle = RealFlightVehicle::new(RealFlightConfiguration {
///     mapping: ActuatorMapping::default(),
///     body_rotation: UnitQuaternion::identity(),
///     bridge: RealFlightLocalBridge::new().expect("Failed to create bridge"),
/// });
///
/// let command = ActuatorCommand::default();
/// vehicle.actuate(&command);
/// let state = vehicle.state(Duration::from_secs(1));
/// ```
pub struct RealFlightVehicle<T>
where
    T: RealFlightBridge,
{
    /// The communication bridge to the RealFlight simulator; `None` once a connection error
    /// dropped it, until a reconnect replaces it.
    bridge: Option<T>,
    /// The last state RealFlight reported.
    state: VehicleState,
    /// The aircraft touched the ground in that report.
    on_ground: bool,
    /// Climb rate in the state last returned, in m/s.
    last_climb_mps: f32,
    /// The aircraft touched the ground in the state last returned.
    last_on_ground: bool,
    /// Attitude in the state last returned.
    last_attitude: UnitQuaternion<f32>,
    /// Configuration mapping actuator commands to simulator channels.
    mapping: ActuatorMapping,
    /// The vehicle's body frame expressed in RealFlight's.
    body_rotation: UnitQuaternion<f32>,
    /// Builds a new bridge after a connection error; `None` keeps the one bridge.
    reconnect: Option<Reconnect<T>>,
    /// Reconnect timing and failure-log rate limiting.
    health: LinkHealth,
    /// RealFlight's own wind, from the last exchange.
    true_wind: TrueWind,
    /// RealFlight's physics time, from the last report.
    sim_time: SimTime,
    /// RealFlight reported the aircraft frozen (paused) in the last report.
    locked: bool,
    /// The last exchange didn't update `state`: it failed, the connection is lost, or none has
    /// run yet.
    stale: bool,
}

/// Why [`RealFlightVehicle::try_new`] couldn't start a flight.
#[derive(Debug, Error)]
pub enum StartError {
    /// The configuration's [`ActuatorMapping`] is invalid.
    #[error("invalid ActuatorMapping: {0}")]
    Mapping(#[from] MappingError),
    /// RealFlight didn't reset the aircraft, so it would fly from wherever the last flight left
    /// it (upside down after a crash).
    #[error("failed to reset aircraft: {0}")]
    Reset(#[source] BridgeError),
}

/// Resets the aircraft, retrying a reset RealFlight didn't finish in time (`Simulator`) up to
/// [`RESET_ATTEMPTS`] in all; returns the last failure.
fn reset_aircraft(bridge: &impl RealFlightBridge) -> Result<(), BridgeError> {
    for attempt in 1..RESET_ATTEMPTS {
        match bridge.reset_aircraft() {
            Err(BridgeError::Simulator(e)) => {
                debug!("Aircraft reset not finished ({e}), retrying (attempt {attempt})");
            }
            result => return result,
        }
    }
    bridge.reset_aircraft()
}

/// The state before any exchange: defaults, with the position unknown (NaN), as a script
/// anchors only to a finite one (`ScriptCommander::anchored`).
fn unread_state() -> VehicleState {
    VehicleState {
        position_m: Vec3::repeat(f32::NAN),
        ..VehicleState::default()
    }
}

impl<T> StateSource for RealFlightVehicle<T>
where
    T: RealFlightBridge,
{
    /// Returns the vehicle state cached from the last simulator exchange.
    ///
    /// Does not contact the simulator, except on the priming call (`dt == Duration::ZERO`),
    /// which makes one exchange with neutral inputs (see [Timing](RealFlightVehicle#timing)).
    /// Otherwise `dt` only turns the change in climb rate into an acceleration on the ground (see
    /// [Frames](RealFlightVehicle#frames)): the simulator reports its own truth state.
    fn state(&mut self, dt: Duration) -> VehicleState {
        self.health.advance(dt.as_secs_f32());
        if dt.is_zero() {
            // initialize state if dt is zero
            self.exchange(&ControlInputs::default());
        }

        let mut state = self.state.clone();
        let climb_mps = state.velocity_mps.z;
        // Also on the first tick off the ground: a bounce that ends between two reports pushed the
        // aircraft up by as much as 1.1 m/s that the airborne force doesn't show (#79).
        if (self.on_ground || self.last_on_ground) && !dt.is_zero() {
            // Over the tick's own `dt`, so an estimator integrating it gets the whole jolt of a
            // landing. Without the jolt its climb rate stays at the sink for seconds, and the
            // altitude loop holds near-hover thrust on the ground (#79). Horizontally the contact
            // jitters, which an accelerometer reads as up to 10° of tilt.
            state.acceleration_mps2.z = (climb_mps - self.last_climb_mps) / dt.as_secs_f32();
        }
        if self.on_ground && !dt.is_zero() {
            // The reported rates are false at rest, and an estimator integrates them into tilt
            // (`docs/findings/realflight-ground-rates.md`).
            state.angular_velocity_radps =
                body_rates_between(&self.last_attitude, &state.attitude, dt);
        }
        self.last_climb_mps = climb_mps;
        self.last_on_ground = self.on_ground;
        self.last_attitude = state.attitude;
        state
    }
}

impl<T> Actuator for RealFlightVehicle<T>
where
    T: RealFlightBridge,
{
    /// Applies actuator commands and updates vehicle state from simulator feedback.
    ///
    /// # Arguments
    ///
    /// * `command` - The actuator commands to send to the simulator.
    fn actuate(&mut self, command: &ActuatorCommand) {
        let input = self.mapping.channels(command);
        self.exchange(&input);
    }
}

impl<T> RealFlightVehicle<T>
where
    T: RealFlightBridge,
{
    /// Creates a new RealFlight vehicle instance with the given configuration.
    ///
    /// Initializes the simulator connection by disabling RC mode and resetting the aircraft (a
    /// reset RealFlight doesn't finish in time is retried, up to three attempts). A warning is
    /// logged if disabling RC fails; the vehicle is still created.
    ///
    /// # Panics
    ///
    /// If `configuration.mapping` is invalid ([`ActuatorMapping::validate`]) or the aircraft
    /// reset fails; use [`try_new`](Self::try_new) to handle those as errors.
    pub fn new(configuration: RealFlightConfiguration<T>) -> RealFlightVehicle<T> {
        Self::try_new(configuration).unwrap_or_else(|e| panic!("{e}"))
    }

    /// Like [`new`](Self::new), but returns an invalid mapping or a failed reset as an error
    /// instead of panicking. Validates before touching the simulator; after a failed reset,
    /// hands control back to RC, as dropping the vehicle would.
    ///
    /// # Errors
    ///
    /// [`StartError::Mapping`] with the mapping's first [`MappingError`], or
    /// [`StartError::Reset`] with the reset's last failure.
    ///
    /// # Examples
    ///
    /// ```no_run
    /// use stable_flight_sitl_realflight::realflight_bridge::RealFlightLocalBridge;
    /// use stable_flight_sitl_realflight::{
    ///     ActuatorMapping, MappingError, RealFlightConfiguration, RealFlightVehicle, StartError,
    /// };
    /// use stable_flight::nalgebra::UnitQuaternion;
    ///
    /// let mut mapping = ActuatorMapping::default();
    /// mapping.motors[0] = Some(12); // RealFlight has channels 0–11
    /// let result = RealFlightVehicle::try_new(RealFlightConfiguration {
    ///     mapping,
    ///     body_rotation: UnitQuaternion::identity(),
    ///     bridge: RealFlightLocalBridge::new().expect("Failed to create bridge"),
    /// });
    /// assert!(matches!(
    ///     result,
    ///     Err(StartError::Mapping(MappingError::ChannelOutOfRange { channel: 12 }))
    /// ));
    /// ```
    pub fn try_new(
        configuration: RealFlightConfiguration<T>,
    ) -> Result<RealFlightVehicle<T>, StartError> {
        configuration.mapping.validate()?;

        if let Err(e) = configuration.bridge.disable_rc() {
            warn!("Failed to disable RC: {}", e);
        }

        if let Err(e) = reset_aircraft(&configuration.bridge) {
            if let Err(e) = configuration.bridge.enable_rc() {
                warn!("Failed to enable RC: {e}");
            }
            return Err(StartError::Reset(e));
        }

        Ok(RealFlightVehicle {
            bridge: Some(configuration.bridge),
            state: unread_state(),
            on_ground: false,
            last_climb_mps: 0.0,
            last_on_ground: false,
            last_attitude: UnitQuaternion::identity(),
            mapping: configuration.mapping,
            body_rotation: configuration.body_rotation,
            reconnect: None,
            health: LinkHealth::default(),
            true_wind: TrueWind::default(),
            sim_time: SimTime::default(),
            locked: false,
            stale: true,
        })
    }

    /// A handle onto the wind RealFlight reports, updated on each exchange: simulator truth to
    /// log beside a wind estimate, never fed to the flight loop.
    pub fn true_wind(&self) -> TrueWind {
        self.true_wind.clone()
    }

    /// A handle reading RealFlight's physics time of the last report, shared with the vehicle:
    /// for a recorder (or anything else outside the flight loop that owns the vehicle) to time
    /// a tick on the simulator's clock.
    ///
    /// # Examples
    ///
    /// ```no_run
    /// use stable_flight_sitl_realflight::realflight_bridge::RealFlightLocalBridge;
    /// use stable_flight_sitl_realflight::{ActuatorMapping, RealFlightConfiguration, RealFlightVehicle};
    /// use stable_flight::nalgebra::UnitQuaternion;
    ///
    /// let vehicle = RealFlightVehicle::new(RealFlightConfiguration {
    ///     mapping: ActuatorMapping::default(),
    ///     body_rotation: UnitQuaternion::identity(),
    ///     bridge: RealFlightLocalBridge::new().expect("Failed to create bridge"),
    /// });
    /// let sim_time = vehicle.sim_time();
    /// // The vehicle moves into the flight loop; the handle keeps reading it.
    /// println!("RealFlight at {:.3} s", sim_time.seconds());
    /// ```
    pub fn sim_time(&self) -> SimTime {
        self.sim_time.clone()
    }

    /// RealFlight's physics time of the last report, in s, for the runner to follow
    /// (`stable_flight_sitl::RealTimeRunner::run_on_sim_clock`); `None` while the state is
    /// [stale](Self::state_is_stale) (no report yet, or the last exchange failed) or RealFlight
    /// reports the aircraft frozen (paused).
    pub fn sim_time_s(&self) -> Option<f32> {
        (!self.stale && !self.locked).then(|| self.sim_time.seconds())
    }

    /// Rebuilds the bridge with `reconnect` after a connection error, with backoff (see
    /// [Connection loss](RealFlightVehicle#connection-loss)).
    ///
    /// `reconnect` is called on the flight loop's thread and blocks the tick, so it should
    /// connect with a short timeout and keep a bounded I/O timeout ([`REMOTE_IO_TIMEOUT`]): the
    /// new bridge's `disable_rc` runs in the same tick.
    ///
    /// # Examples
    ///
    /// ```no_run
    /// use std::time::Duration;
    /// use stable_flight_sitl_realflight::realflight_bridge::RealFlightRemoteBridge;
    /// use stable_flight_sitl_realflight::{
    ///     ActuatorMapping, REMOTE_IO_TIMEOUT, RealFlightConfiguration, RealFlightVehicle,
    /// };
    /// use stable_flight::nalgebra::UnitQuaternion;
    ///
    /// let host = String::from("127.0.0.1:8080");
    /// let connect = move || {
    ///     RealFlightRemoteBridge::with_timeouts(&host, Duration::from_millis(250), REMOTE_IO_TIMEOUT)
    /// };
    /// let vehicle = RealFlightVehicle::new(RealFlightConfiguration {
    ///     mapping: ActuatorMapping::default(),
    ///     body_rotation: UnitQuaternion::identity(),
    ///     bridge: connect().expect("Failed to create bridge"),
    /// })
    /// .with_reconnect(connect);
    /// ```
    pub fn with_reconnect(
        mut self,
        reconnect: impl FnMut() -> Result<T, BridgeError> + Send + 'static,
    ) -> Self {
        self.reconnect = Some(Box::new(reconnect));
        self
    }

    /// Whether the state is stale: the tick's exchange failed, or the connection is lost and
    /// waiting for a reconnect, so [`state`](StateSource::state) returns the last state
    /// RealFlight reported while the aircraft flies on unseen. The first state after it clears
    /// can jump by however far the aircraft went meanwhile (#309).
    pub fn state_is_stale(&self) -> bool {
        self.stale
    }

    /// Makes the tick's one exchange, updating the state on success. While the connection is
    /// lost, skips it, except to reconnect when an attempt is due.
    fn exchange(&mut self, input: &ControlInputs) {
        self.stale = true;
        if self.health.is_down() && !(self.health.retry_due() && self.try_reconnect()) {
            return;
        }
        let Some(bridge) = &self.bridge else {
            return;
        };

        let start = Instant::now();
        let result = bridge.exchange_data(input);
        let elapsed = start.elapsed();
        if elapsed > SLOW_EXCHANGE {
            debug!("Slow RealFlight exchange: {} ms", elapsed.as_millis());
        }
        match result {
            Ok(state) => {
                self.stale = false;
                self.state = vehicle_state(&state, &self.body_rotation);
                self.on_ground = state.is_touching_ground;
                self.true_wind
                    .set_from_realflight(state.wind_mps.x, state.wind_mps.y);
                self.sim_time.set(state.current_physics_time_s);
                self.locked = state.is_locked;
            }
            Err(e) => {
                self.health
                    .report(format_args!("Failed to exchange data with RealFlight: {e}"));
                if matches!(e, BridgeError::Connection(_)) && self.reconnect.is_some() {
                    // Close the connection now, so the proxy can accept the reconnect.
                    self.bridge = None;
                    self.health.connection_lost();
                }
            }
        }
    }

    /// Builds a new bridge and switches RealFlight to Link control on it (`disable_rc`). Returns
    /// whether it replaced the old one.
    fn try_reconnect(&mut self) -> bool {
        let Some(reconnect) = &mut self.reconnect else {
            return false;
        };

        let bridge = reconnect().and_then(|bridge| match bridge.disable_rc() {
            // RC isn't known to be off: fail the attempt and back off.
            Err(e @ (BridgeError::Connection(_) | BridgeError::Simulator(_))) => Err(e),
            // RealFlight keeps the Link controller across connections, so a new bridge can get a
            // "Preexisting controller reference" fault although the Link is still in control.
            Err(e) => {
                warn!("Failed to disable RC on the new RealFlight bridge: {e}");
                Ok(bridge)
            }
            Ok(()) => Ok(bridge),
        });
        match bridge {
            Ok(bridge) => {
                self.bridge = Some(bridge);
                let failed = self.health.reconnected();
                info!("Reconnected to RealFlight after {failed} failed attempts");
                true
            }
            Err(e) => {
                let retry_in_s = self.health.reconnect_failed();
                self.health.report(format_args!(
                    "Failed to reconnect to RealFlight: {e}; retrying in {retry_in_s} s"
                ));
                false
            }
        }
    }
}

/// Converts one RealFlight report to the `VehicleState` frame contract.
///
/// A pure function, so it can also convert recorded or replayed reports. [`RealFlightVehicle`] adds
/// only the vertical acceleration at the ground, which takes two reports. See [Frames](RealFlightVehicle#frames) for
/// RealFlight's conventions, and [Body rotation](RealFlightVehicle#body-rotation) for
/// `body_rotation`, the vehicle's body frame expressed in RealFlight's (identity for most models).
///
/// # Examples
///
/// ```
/// use stable_flight::nalgebra::UnitQuaternion;
/// use stable_flight_sitl_realflight::realflight_bridge::{Quaternion, SimulatorState};
/// use stable_flight_sitl_realflight::vehicle_state;
///
/// // RealFlight reports position east/north; the contract wants north/east.
/// let report = SimulatorState {
///     aircraft_position_x_m: 3.0,
///     aircraft_position_y_m: 4.0,
///     ..Default::default()
/// };
/// let state = vehicle_state(&report, &UnitQuaternion::identity());
/// assert_eq!(state.position_m.x, 4.0);
/// assert_eq!(state.position_m.y, 3.0);
///
/// // A tailsitter whose RealFlight frame is hover-level: level in RealFlight is nose up.
/// let level = SimulatorState {
///     orientation: Quaternion { w: 1.0, x: 0.0, y: 0.0, z: 0.0 },
///     ..Default::default()
/// };
/// let nose_up = UnitQuaternion::from_euler_angles(0.0, std::f32::consts::FRAC_PI_2, 0.0);
/// let state = vehicle_state(&level, &nose_up);
/// assert!((state.pitch_rad.to_degrees() - 90.0).abs() < 0.05);
/// ```
pub fn vehicle_state(state: &SimulatorState, body_rotation: &UnitQuaternion<f32>) -> VehicleState {
    // RealFlight's own body frame first; `rotate_body` then turns it into the vehicle's and
    // fills the Euler fields from the quaternion.
    let attitude = realflight_attitude(&state.orientation);

    // World velocity is NED.
    let velocity = state.velocity_world_mps;

    // RealFlight's world acceleration is unreliable (z reads ~7.5 m/s² at rest), so rotate the
    // FRD body specific force to NED and add gravity back. The world result doesn't depend on
    // the body frame.
    let f = state.acceleration_body_mps2;
    let acceleration = if state.is_touching_ground {
        // The body specific force is wrong while the ground holds the aircraft: sitting still it
        // reads 2.3 to 8.9 m/s² on the models captured, not 1 g, and tips up to 13° (#79). One
        // report can't show a landing's jolt; `RealFlightVehicle::state` adds it.
        Vec3::zeros()
    } else {
        attitude * Vec3::new(f.x, f.y, f.z) + Vec3::new(0.0, 0.0, GRAVITY)
    };

    VehicleState {
        // Position is east/north; altitude is already up-positive.
        position_m: Vec3::new(
            state.aircraft_position_y_m,
            state.aircraft_position_x_m,
            state.altitude_asl_m,
        ),
        velocity_mps: Vec3::new(velocity.x, velocity.y, -velocity.z),
        acceleration_mps2: Vec3::new(acceleration.x, acceleration.y, -acceleration.z),
        attitude,
        angular_velocity_radps: realflight_body_rates_radps(state),
        airspeed_mps: Some(state.airspeed_mps),
        // From the quaternion (by `rotate_body`) rather than RealFlight's own Euler angles, so
        // they always agree with `attitude` (they match RealFlight's away from ±90° pitch,
        // where both are degenerate: roll and heading turn about the same axis).
        ..Default::default()
    }
    .rotate_body(body_rotation)
}

/// RealFlight's attitude (NED → RealFlight's FRD body frame), before any body rotation. Its
/// quaternion axes are (y, x, -z) of NED → FRD. Taken as reported, without renormalizing: it is
/// already unit.
fn realflight_attitude(q: &RealFlightQuaternion) -> UnitQuaternion<f32> {
    UnitQuaternion::new_unchecked(Quaternion::new(q.w, q.y, q.x, -q.z))
}

/// The body rates, in rad/s about forward, right, and down, that turn `from` into `to` in `dt`:
/// the rotation between them, taken in the body frame (`to = from · turn`).
fn body_rates_between(from: &UnitQuaternion<f32>, to: &UnitQuaternion<f32>, dt: Duration) -> Vec3 {
    (from.inverse() * to).scaled_axis() / dt.as_secs_f32()
}

/// RealFlight's body rates in its FRD body frame, rad/s, before any body rotation. Yaw rate is
/// counterclockwise-positive (nose left).
fn realflight_body_rates_radps(state: &SimulatorState) -> Vec3 {
    Vec3::new(
        state.roll_rate_dps.to_radians(),
        state.pitch_rate_dps.to_radians(),
        -state.yaw_rate_dps.to_radians(),
    )
}

impl<T> Drop for RealFlightVehicle<T>
where
    T: RealFlightBridge,
{
    /// Cleans up by re-enabling RC mode when the vehicle is dropped.
    ///
    /// # Notes
    ///
    /// Logs a warning if RC mode cannot be re-enabled, including when a lost connection left
    /// no bridge to do it on.
    fn drop(&mut self) {
        let Some(bridge) = &self.bridge else {
            warn!("Failed to enable RC: no RealFlight connection");
            return;
        };
        if let Err(e) = bridge.enable_rc() {
            warn!("Failed to enable RC: {}", e);
        }
    }
}
