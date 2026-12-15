//! Measures the Alia 250's wing in X-Plane for fitting a sim model to it (#392), on
//! [`airframes::alia250`]: steady level flight at several airspeeds, a climb at full power, and
//! surface pulses and roll and rudder holds in level flight.
//!
//! It flies a waypoint script (default `flights/alia_plane_probe.csv`, from Oceano, L52: a climb
//! in hover, a transition, then level plane legs offshore at 48, 46, 44, and 40 m/s and a second
//! lap at 44, and a back transition home) and records every tick (`--record`,
//! `QuadPlaneColumns`, then `sim_time_s`). For the climb at full power, fly
//! `flights/alia_full_power.csv` on `quadplane-auto-xplane` with `--param PGUID_THR_MIN=1`. On each
//! plane leg, once the airspeed has held within 1.5 m/s of the leg's speed and the wings within
//! 3° of level for 5 s, it adds a cruise moment of `--pulse` for 1 s on one axis at a time, each
//! sign in turn, with 4 s of quiet before each: roll (ailerons), pitch (elevators), and yaw
//! (rudders). The plane loops keep flying under the pulse, so the response is the airframe's and
//! the loops' together; the log names each pulse's and hold's start, in the recording's `wall_s`, for the fit. After the pulses it holds
//! the ailerons at `--roll-hold` open loop (the roll loop's output replaced) for 1.5 s right,
//! 3 s left, and 1.5 s right, ending near wings level: the steady roll rate under a held
//! aileron measures the roll damping (#392). Then it holds the rudders at `--yaw-hold` open
//! loop (the yaw loop's output replaced; the roll loop still flies the wings) for 4 s right,
//! 8 s left, and 4 s right, ending near the leg's heading: the sideslip and yaw rate under a
//! held rudder measure the weathercock, yaw damping, and sideslip force (#458). Each leg runs
//! the schedule once; `--no-pulses` skips the pulses, so the holds fit on the 3 km legs, and
//! `--no-roll-holds` the roll holds: the roll loop's I term winds up under a held aileron and
//! saturates the ailerons the other way on release, swinging the bank past 50° (#458).
//!
//! The first recorded tick's UTC time is logged, to line the recording up with a side log of
//! X-Plane's own values (engine thrust and power). It lands on the script's last waypoint and
//! exits once disarmed; Ctrl-C stops it sooner (`XPlaneVehicle` hands control back).
//!
//! ```text
//! cargo run --release -p stable-flight-sitl-xplane --example plane-probe-xplane -- --record probe.csv
//! # the rudder holds alone, on the 3 km legs, without the roll holds' windup swing
//! cargo run --release -p stable-flight-sitl-xplane --example plane-probe-xplane -- --no-pulses --no-roll-holds --record probe.csv
//! ```

use std::cell::{Cell, RefCell};
use std::rc::Rc;
use std::time::{Instant, SystemTime, UNIX_EPOCH};

use clap::Parser;
use env_logger::Builder;
use log::{info, warn};

use stable_flight::commanders::RouteEnd;
use stable_flight::guidance::vtol::QuadPlaneGuidance;
use stable_flight::stabilizers::vtol::QuadPlaneStabilizer;
use stable_flight::{
    ActuatorCommand, ControlInput, ControlOutput, FlightLoop, FlightMode, Mixer, Saturation,
    TelemetryPublisher, TelemetryRecord, Vec3,
};
use stable_flight_sitl::commanders::ScriptCommander;
use stable_flight_sitl::recorder::{CsvRecorder, QuadPlaneColumns, RunMeta, SimTimeColumns};
use stable_flight_sitl::{RealTimeRunner, ShutdownSignal};
use stable_flight_sitl_xplane::xplane_bridge::XPlaneUdpBridge;
use stable_flight_sitl_xplane::{XPlaneConfiguration, XPlaneVehicle, airframes};

/// How long the airspeed and the wings hold before a leg's first pulse, in s.
const SETTLE_S: f32 = 5.0;
/// How close to the leg's speed the airspeed must hold, in m/s.
const SPEED_BAND_MPS: f32 = 1.5;
/// How close to level the wings must hold, in rad.
const BANK_BAND_RAD: f32 = 3.0 * core::f32::consts::PI / 180.0;
/// The open-loop holds: axis (0 roll, 2 yaw), sign, and seconds; on each axis right, then left
/// twice as long, then right, so the bank or heading comes back. The rudder holds run long
/// enough for the sideslip to settle through the yaw oscillation.
const HOLDS: [(usize, f32, f32); 6] = [
    (0, 1.0, 1.5),
    (0, -1.0, 3.0),
    (0, 1.0, 1.5),
    (2, 1.0, 4.0),
    (2, -1.0, 8.0),
    (2, 1.0, 4.0),
];
/// Quiet before each pulse, in s.
const QUIET_S: f32 = 4.0;
/// Each pulse, in s.
const PULSE_S: f32 = 1.0;
/// The pulses: axis (0 roll, 1 pitch, 2 yaw) and sign.
const PULSES: [(usize, f32); 6] = [
    (0, 1.0),
    (0, -1.0),
    (1, 1.0),
    (1, -1.0),
    (2, 1.0),
    (2, -1.0),
];
const AXES: [&str; 3] = ["roll", "pitch", "yaw"];

/// Plane-side measurements of the Alia in X-Plane: trim legs, a climb, and surface pulses.
#[derive(Parser)]
struct Args {
    /// Waypoint CSV to fly (columns: x,y,altitude,cruise_speed,regime).
    #[arg(default_value = "flights/alia_plane_probe.csv")]
    script: String,
    /// X-Plane's UDP address (`host:port`).
    #[arg(long, default_value = "127.0.0.1:49000")]
    host: String,
    /// Each pulse's cruise moment (normalized, as the plane stabilizer's output).
    #[arg(long, default_value_t = 0.15)]
    pulse: f32,
    /// The roll holds' aileron command, in place of the roll loop's (normalized).
    #[arg(long, default_value_t = 0.5)]
    roll_hold: f32,
    /// The yaw holds' rudder command, in place of the yaw loop's (normalized): 0.15 flew every
    /// leg of the Alia's yaw fit, where 0.5 banked it to 64° (#458).
    #[arg(long, default_value_t = 0.15)]
    yaw_hold: f32,
    /// Skip the surface pulses: only the roll and rudder holds on each leg.
    #[arg(long)]
    no_pulses: bool,
    /// Skip the roll holds: only the rudder holds after any pulses.
    #[arg(long)]
    no_roll_holds: bool,
    /// Write one CSV row per tick to this file.
    #[arg(long)]
    record: Option<String>,
}

fn main() {
    Builder::from_default_env().format_timestamp_millis().init();
    let args = Args::parse();

    let commander = ScriptCommander::new(&args.script)
        .expect("failed to load flight script")
        .with_route_end(RouteEnd::Land)
        .anchored();

    let airframe = airframes::alia250();
    let bridge = XPlaneUdpBridge::connect(&args.host).expect("failed to open the socket");
    let vehicle = XPlaneVehicle::connect(XPlaneConfiguration::new(bridge, airframe.mapping))
        .expect("X-Plane not ready");

    // The probe's log times read on this clock, the recorder's `wall_s` made with it, so a fit
    // finds each hold at its logged time.
    let wall_start = Instant::now();
    // Each row ends in X-Plane's simulator time (`sim_time_s`), which runs apart from `wall_s`.
    let sim_time = vehicle.sim_time();
    let columns = SimTimeColumns::new(QuadPlaneColumns, move || sim_time.seconds());
    let recorder = CsvRecorder::create(args.record.as_deref(), columns)
        .expect("failed to create the record CSV");
    let injection = Rc::new(Cell::new(Vec3::zeros()));
    let hold = Rc::new(Cell::new(None));
    let probe = Rc::new(RefCell::new(Probe::new(
        Schedule {
            pulse: args.pulse,
            holds: Vec3::new(args.roll_hold, 0.0, args.yaw_hold),
            pulses: !args.no_pulses,
            roll_holds: !args.no_roll_holds,
        },
        injection.clone(),
        hold.clone(),
        wall_start,
    )));
    let mixer = ProbeMixer {
        inner: airframe.mixer,
        injection,
        hold,
    };

    let mut flight_loop = FlightLoop::new(
        commander,
        vehicle,
        QuadPlaneGuidance::new(airframe.guidance),
        QuadPlaneStabilizer::new(airframe.stabilizer),
        mixer,
        (recorder, ProbeLog(probe.clone())),
    );

    // What flew, beside the recording (`<stem>.meta.json`).
    RunMeta::new(env!("CARGO_BIN_NAME"), "alia250", std::env::args().skip(1))
        .write_beside(args.record.as_deref());

    let shutdown = ShutdownSignal::install().expect("failed to install Ctrl-C handler");
    let runner = RealTimeRunner::new(250.0).expect("valid loop frequency"); // Hz
    let stats = runner.run_on_sim_clock(
        &mut flight_loop,
        &shutdown,
        |flight_loop| flight_loop.vehicle().sim_time_s(),
        |flight_loop, _| {
            if flight_loop.commander().follower().is_complete() && !flight_loop.armed() {
                info!("touched down: disarmed");
                shutdown.trigger();
            }
        },
    );
    runner.summary(&stats).write_beside(args.record.as_deref());
    let legs = probe.borrow().legs_probed;
    if legs == 0 {
        warn!("no leg was probed");
    }
    info!("legs probed: {legs}");
}

/// The airframe's mixer with a probe's cruise moment added, and one axis's moment replaced
/// during a hold.
struct ProbeMixer<M> {
    inner: M,
    injection: Rc<Cell<Vec3>>,
    /// The held axis and its moment.
    hold: Rc<Cell<Option<(usize, f32)>>>,
}

impl<M: Mixer> Mixer for ProbeMixer<M> {
    fn mix(&mut self, controls: &ControlOutput) -> ActuatorCommand {
        let mut controls = *controls;
        if let Some(cruise) = controls.cruise.as_mut() {
            cruise.moments += self.injection.get();
            if let Some((axis, moment)) = self.hold.get() {
                cruise.moments[axis] = moment;
            }
        }
        self.inner.mix(&controls)
    }

    fn saturation(&self) -> Saturation {
        self.inner.saturation()
    }
}

/// Where a leg's pulse schedule is.
#[derive(Clone, Copy, PartialEq)]
enum Phase {
    /// Waiting for a steady leg; time it has held.
    Settling(f32),
    /// Quiet before pulse `n`; time in it.
    Quiet(usize, f32),
    /// Pulse `n`; time in it.
    Pulse(usize, f32),
    /// Quiet before hold `n`, the first on its axis; time in it.
    HoldQuiet(usize, f32),
    /// Hold `n`; time in it.
    Hold(usize, f32),
    /// This leg is done.
    Done,
}

/// What each leg flies: the pulses' moment, each axis's hold moment, and whether to pulse and
/// to hold the roll.
struct Schedule {
    pulse: f32,
    holds: Vec3,
    pulses: bool,
    roll_holds: bool,
}

impl Schedule {
    /// The first of [`HOLDS`] a leg flies.
    fn first_hold(&self) -> usize {
        if self.roll_holds {
            0
        } else {
            HOLDS.iter().position(|hold| hold.0 != 0).unwrap_or(0)
        }
    }
}

/// Runs each plane leg's pulse schedule.
struct Probe {
    schedule: Schedule,
    injection: Rc<Cell<Vec3>>,
    hold: Rc<Cell<Option<(usize, f32)>>>,
    phase: Phase,
    /// The current leg's waypoint, to tell legs apart.
    leg: Option<[f32; 3]>,
    /// Where the log's times count from: the recorder's `wall_s` clock.
    wall_start: Instant,
    started: bool,
    legs_probed: usize,
}

impl Probe {
    fn new(
        schedule: Schedule,
        injection: Rc<Cell<Vec3>>,
        hold: Rc<Cell<Option<(usize, f32)>>>,
        wall_start: Instant,
    ) -> Self {
        Probe {
            schedule,
            injection,
            hold,
            phase: Phase::Settling(0.0),
            leg: None,
            wall_start,
            started: false,
            legs_probed: 0,
        }
    }

    fn update(&mut self, record: &TelemetryRecord) {
        if !self.started {
            self.started = true;
            let unix_s = SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .map_or(f64::NAN, |d| d.as_secs_f64());
            info!("recording starts at unix {unix_s:.3}");
        }
        let dt = record.dt.as_secs_f32();
        let ControlInput::Waypoint(waypoint) = record.command.input else {
            return;
        };
        let leg = [
            waypoint.position_m.x,
            waypoint.position_m.y,
            waypoint.altitude_m,
        ];
        if self.leg != Some(leg) {
            self.leg = Some(leg);
            self.quiet();
            self.phase = Phase::Settling(0.0);
        }
        if record.flight_mode.mode != FlightMode::Plane {
            self.quiet();
            self.phase = Phase::Settling(0.0);
            return;
        }
        let state = &record.state;
        let airspeed = state.valid_airspeed_mps().unwrap_or(0.0);
        let steady = (airspeed - waypoint.cruise_speed_mps).abs() <= SPEED_BAND_MPS
            && state.roll_rad.abs() <= BANK_BAND_RAD;
        self.phase = match self.phase {
            Phase::Settling(held) if steady => {
                if held + dt >= SETTLE_S {
                    info!(
                        "t {:.1} s: leg at {:.0} m/s steady ({airspeed:.1} m/s, {:.0} m MSL): probing",
                        self.wall_s(),
                        waypoint.cruise_speed_mps,
                        state.position_m.z
                    );
                    if self.schedule.pulses {
                        Phase::Quiet(0, 0.0)
                    } else {
                        Phase::HoldQuiet(self.schedule.first_hold(), 0.0)
                    }
                } else {
                    Phase::Settling(held + dt)
                }
            }
            Phase::Settling(_) => Phase::Settling(0.0),
            Phase::Quiet(n, t) if t + dt >= QUIET_S => {
                let (axis, sign) = PULSES[n];
                let mut injection = Vec3::zeros();
                injection[axis] = sign * self.schedule.pulse;
                self.injection.set(injection);
                info!(
                    "t {:.3} s: pulse {} {:+.2} at {airspeed:.1} m/s",
                    self.wall_s(),
                    AXES[axis],
                    sign * self.schedule.pulse
                );
                Phase::Pulse(n, 0.0)
            }
            Phase::Quiet(n, t) => Phase::Quiet(n, t + dt),
            Phase::Pulse(n, t) if t + dt >= PULSE_S => {
                self.injection.set(Vec3::zeros());
                if n + 1 < PULSES.len() {
                    Phase::Quiet(n + 1, 0.0)
                } else {
                    Phase::HoldQuiet(self.schedule.first_hold(), 0.0)
                }
            }
            Phase::Pulse(n, t) => Phase::Pulse(n, t + dt),
            Phase::HoldQuiet(n, t) if t + dt >= QUIET_S => self.start_hold(n, airspeed),
            Phase::HoldQuiet(n, t) => Phase::HoldQuiet(n, t + dt),
            Phase::Hold(n, t) if t + dt >= HOLDS[n].2 => {
                if n + 1 == HOLDS.len() {
                    self.quiet();
                    self.legs_probed += 1;
                    info!("t {:.1} s: leg probed", self.wall_s());
                    Phase::Done
                } else if HOLDS[n + 1].0 != HOLDS[n].0 {
                    self.quiet();
                    Phase::HoldQuiet(n + 1, 0.0)
                } else {
                    self.start_hold(n + 1, airspeed)
                }
            }
            Phase::Hold(n, t) => Phase::Hold(n, t + dt),
            Phase::Done => Phase::Done,
        };
    }
}

impl Probe {
    /// Seconds on the recorder's `wall_s` clock.
    fn wall_s(&self) -> f32 {
        self.wall_start.elapsed().as_secs_f32()
    }

    /// No injection, no hold.
    fn quiet(&self) {
        self.injection.set(Vec3::zeros());
        self.hold.set(None);
    }

    /// Starts hold `n`.
    fn start_hold(&mut self, n: usize, airspeed: f32) -> Phase {
        let (axis, sign, hold_s) = HOLDS[n];
        let moment = sign * self.schedule.holds[axis];
        self.hold.set(Some((axis, moment)));
        info!(
            "t {:.3} s: {} hold {moment:+.2} for {hold_s:.1} s at {airspeed:.1} m/s",
            self.wall_s(),
            AXES[axis]
        );
        Phase::Hold(n, 0.0)
    }
}

/// Feeds each tick to the probe.
struct ProbeLog(Rc<RefCell<Probe>>);

impl TelemetryPublisher for ProbeLog {
    fn publish(&mut self, record: &TelemetryRecord) {
        self.0.borrow_mut().update(record);
    }
}
