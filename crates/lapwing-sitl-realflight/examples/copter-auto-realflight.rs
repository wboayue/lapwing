//! Flies a scripted figure-eight in RealFlight using a [`ScriptCommander`].
//!
//! The commander replays the waypoints in a CSV script (default `flights/figure_eight.csv`,
//! which starts and ends over the QuadCopterX spawn point; regenerate it with
//! `cargo run --bin generate_figure_eight`) once, then follows `--end`:
//! `hold` (the default) hovers on the last waypoint until interrupted, `loop` flies the path
//! again and again, and `land` lands on the last waypoint and disarms on touchdown.
//!
//! Params and telemetry go over the native link for the bridge (`just bridge`), as
//! `copter-manual-realflight` does, so QGC shows the path and params can be tuned while it
//! flies.
//!
//! The script path is the first argument (default `flights/figure_eight.csv`); the RealFlight
//! host defaults to `10.211.55.3:8080` via `--host`; the link addresses are `--link-bind` and
//! `--link-peer`. `--record` writes one row per tick (`CopterColumns`). `--param NAME=VALUE`
//! (repeatable) sets a param before takeoff, recorded in the run's `.meta.json`.
//!
//! An estimator runs on sensor readings synthesized from RealFlight's true state, GNSS
//! included, and the record has both states (`EstimationColumns`), so the estimator's error
//! shows on a route that repeats. `--estimator` picks it: the reference filter (the default) or
//! the board's (`fusion-nav`). `--fly-on` picks the state the loop flies: RealFlight's truth (the
//! default), or the estimate, which needs `--estimator fusion-nav`: the reference filter has no
//! horizontal position. On the estimate the script's start is where the estimate starts, and
//! nothing lands a flight that loses its position (`copter-companion-realflight` has the
//! estimator failsafe). The script arms once the estimator trusts its tilt, as a board's arming
//! check would, so the estimator starts at rest rather than in the climb; on the estimate, once
//! it trusts its heading, height, and horizontal position too. `--gyro-bias-step-degps` adds a
//! gyro bias about body z to the estimator's readings from `--gyro-bias-step-at-s` on, one it
//! didn't measure at its start: the recording shows how far its heading turns off, whether it is
//! distrusted (`est_heading_ok`), and how fast it comes back. `--height-misread-m` makes the height
//! read that much too high (too low, below 0), at 0.1 m/s from `--height-misread-at-s` on, for
//! guidance, the estimator, and the record alike: the ground is then higher (lower) than the flight
//! knows, as after a barometer's drift, and still RealFlight's own ground to touch. A vehicle that
//! climbs off such ground hovers well over a low waypoint, which the script then never counts as
//! reached: `--altitude-acceptance-m` widens how far off its altitude it does. RealFlight's ground
//! stays where it is, only the reading is off, so every other height of the flight is off as much
//! (a 3 m waypoint flies 3 m less the misreading over the ground), and the ground is as flat as
//! ever. The record's `true_up_m` is the height that reads right: judge a touch by it.
//!
//! A `CrashDisarm` wraps the script: a copter that stays far off its attitude setpoint, leaning
//! and still, for 2 s (upside down after a crash) disarms and stays disarmed, the log says
//! `crash check: disarmed`, and the record's `crashed` column reads 1. So does one that tips
//! while lifting off (`LiftoffGuard`; `--param FS_TKO_CHECK=0` turns that off).
//!
//! ```text
//! cargo run -p lapwing-pilot   # once, in a second terminal
//! cargo run -p lapwing-sitl-realflight --example copter-auto-realflight
//! cargo run -p lapwing-sitl-realflight --example copter-auto-realflight -- --end loop
//! cargo run -p lapwing-sitl-realflight --example copter-auto-realflight -- --end land --record fig8.csv
//! cargo run -p lapwing-sitl-realflight --example copter-auto-realflight -- --airframe quail-x4 --end land --param STAB_RATE_RLL_P=0.756 --record fig8.csv
//! cargo run -p lapwing-sitl-realflight --example copter-auto-realflight -- --estimator fusion-nav --record fig8.csv
//! cargo run -p lapwing-sitl-realflight --example copter-auto-realflight -- --estimator fusion-nav --fly-on estimate --record fig8.csv
//! cargo run -p lapwing-sitl-realflight --example copter-auto-realflight -- --estimator fusion-nav --gyro-bias-step-degps 0.5 --record fig8.csv
//! cargo run -p lapwing-sitl-realflight --example copter-auto-realflight -- flights/ground_higher_than_known.csv --height-misread-m 0.7 --altitude-acceptance-m 4 --end land --record high.csv
//! cargo run -p lapwing-sitl-realflight --example copter-auto-realflight -- flights/wide.csv --host 192.168.1.20:8080
//! ```

use std::borrow::Cow;
use std::cell::Cell;
use std::io::{self, Write};
use std::rc::Rc;
use std::time::Duration;

use clap::{Parser, ValueEnum};
use env_logger::Builder;
use log::{debug, info, warn};

use lapwing::commanders::waypoint::DEFAULT_ALTITUDE_ACCEPTANCE_M;
use lapwing::commanders::{CrashCheckConfig, CrashDisarm, RouteEnd};
use lapwing::estimation::complementary::ComplementaryFilter;
use lapwing::estimation::synthetic::{SensorModel, SensorModelConfig};
use lapwing::estimation::{Estimator, EstimatorHealth, SensorFrame};
use lapwing::guidance::copter::CopterGuidance;
use lapwing::params::Params;
use lapwing::stabilizers::copter::CopterStabilizer;
use lapwing::{
    Actuator, ActuatorCommand, Command, Commander, FlightLoop, FlightRegime, FlyOn, Sensed,
    StateSource, TelemetryRecord, VehicleState,
};
use lapwing_link::fc::FcLink;
use lapwing_link::udp::{DEFAULT_BRIDGE_ADDR, DEFAULT_FC_ADDR, UdpLink};
use lapwing_sitl::cli::parse_param;
use lapwing_sitl::commanders::ScriptCommander;
use lapwing_sitl::estimation::{EstimatorChoice, RecordedSensed};
use lapwing_sitl::recorder::{
    Columns, CopterColumns, CsvRecorder, ParamSnapshot, RunMeta, SimTimeColumns,
};
use lapwing_sitl::{RealTimeRunner, ShutdownSignal};
use lapwing_sitl_realflight::realflight_bridge::RealFlightRemoteBridge;
use lapwing_sitl_realflight::{
    REMOTE_IO_TIMEOUT, RealFlightConfiguration, RealFlightVehicle, airframes,
};

/// Connect timeout for the RealFlight proxy; a reconnect attempt blocks its tick.
const CONNECT_TIMEOUT: Duration = Duration::from_millis(250);

/// Scripted figure-eight flight in RealFlight.
#[derive(Parser)]
struct Args {
    /// The quad loaded in RealFlight: its gains, thrust curve and channel mapping.
    #[arg(long, value_enum, default_value_t = Quad::QuadcopterX)]
    airframe: Quad,
    /// Waypoint CSV to fly (columns: x,y,altitude,cruise_speed).
    #[arg(default_value = "flights/figure_eight.csv")]
    script: String,

    /// RealFlight host to connect to (`host:port`).
    #[arg(long, default_value = "10.211.55.3:8080")]
    host: String,

    /// What to do after the last waypoint.
    #[arg(long, value_enum, default_value_t = End::Hold)]
    end: End,

    /// Local address the link listens on.
    #[arg(long, default_value = DEFAULT_FC_ADDR)]
    link_bind: String,
    /// The bridge's link address.
    #[arg(long, default_value = DEFAULT_BRIDGE_ADDR)]
    link_peer: String,
    /// Write one CSV row per tick to this file.
    #[arg(long)]
    record: Option<String>,
    /// Estimator run on the synthesized readings, recorded beside the truth.
    #[arg(long, value_enum, default_value_t = Beside::Complementary)]
    estimator: Beside,
    /// State the loop flies on: the estimate needs `--estimator fusion-nav`.
    #[arg(long, value_enum, default_value_t = Flown::Truth)]
    fly_on: Flown,
    /// Gyro bias, in °/s about body z (nose right), added to the estimator's readings from
    /// `--gyro-bias-step-at-s` on. 0 adds none.
    #[arg(long, default_value_t = 0.0)]
    gyro_bias_step_degps: f32,
    /// When the gyro bias step begins, in s after the start.
    #[arg(long, default_value_t = 30.0)]
    gyro_bias_step_at_s: f32,
    /// How far too high the height comes to read, in m (too low, below 0), from
    /// `--height-misread-at-s` on. 0 reads it right. RealFlight's ground stays where it is, so
    /// every height of the flight is off as much; the record's `true_up_m` has the right one.
    #[arg(long, default_value_t = 0.0, allow_negative_numbers = true)]
    height_misread_m: f32,
    /// When the height starts to misread, in s after the start.
    #[arg(long, default_value_t = 10.0)]
    height_misread_at_s: f32,
    /// How far off a waypoint's altitude, in m either way, the script counts it as reached.
    #[arg(long, default_value_t = DEFAULT_ALTITUDE_ACCEPTANCE_M)]
    altitude_acceptance_m: f32,
    /// Set a param before takeoff, as `NAME=VALUE` (repeatable).
    #[arg(long = "param", value_parser = parse_param)]
    params: Vec<(String, f32)>,
}

/// An estimator whose gyro reads `step_radps` more about body z from `at_s` on.
struct GyroBiasStep<E> {
    estimator: E,
    step_radps: f32,
    at_s: f32,
    elapsed_s: f32,
}

impl<E: Estimator> Estimator for GyroBiasStep<E> {
    fn estimate(&mut self, dt: Duration, frame: &SensorFrame) -> VehicleState {
        self.elapsed_s += dt.as_secs_f32();
        let mut frame = *frame;
        if let Some(imu) = frame.imu.as_mut().filter(|_| self.elapsed_s >= self.at_s) {
            imu.gyro_radps.z += self.step_radps;
        }
        self.estimator.estimate(dt, &frame)
    }

    fn health(&self) -> EstimatorHealth {
        self.estimator.health()
    }
}

/// How fast a misread height goes off, in m/s: slow enough that a hover follows it.
const HEIGHT_MISREAD_MPS: f32 = 0.1;

/// A vehicle whose height comes to read `off_m` too high from `at_s` on, at
/// [`HEIGHT_MISREAD_MPS`].
struct MisreadHeight<V> {
    vehicle: V,
    off_m: f32,
    at_s: f32,
    elapsed_s: f32,
    /// The height before misreading, in m, for [`TrueHeightColumn`].
    true_up_m: Rc<Cell<f32>>,
}

/// `true_up_m`: the vehicle's height read right, in m, after another set's columns.
struct TrueHeightColumn<C> {
    columns: C,
    true_up_m: Rc<Cell<f32>>,
}

impl<C: Columns> Columns for TrueHeightColumn<C> {
    const HEADER: &'static str = "true_up_m";

    fn header(&self) -> Cow<'static, str> {
        Cow::Owned(format!("{},{}", self.columns.header(), Self::HEADER))
    }

    fn write_row(&mut self, out: &mut impl Write, record: &TelemetryRecord) -> io::Result<()> {
        self.columns.write_row(out, record)?;
        write!(out, ",{:.4}", self.true_up_m.get())
    }
}

impl<V: StateSource> StateSource for MisreadHeight<V> {
    fn state(&mut self, dt: Duration) -> VehicleState {
        self.elapsed_s += dt.as_secs_f32();
        let mut state = self.vehicle.state(dt);
        self.true_up_m.set(state.position_m.z);
        let gone_m = HEIGHT_MISREAD_MPS * (self.elapsed_s - self.at_s).max(0.0);
        state.position_m.z += gone_m.min(self.off_m.abs()).copysign(self.off_m);
        state
    }
}

impl<V: Actuator> Actuator for MisreadHeight<V> {
    fn actuate(&mut self, command: &ActuatorCommand) {
        self.vehicle.actuate(command);
    }
}

/// `--fly-on`: the core [`FlyOn`], as a CLI value.
#[derive(Clone, Copy, PartialEq, Eq, ValueEnum)]
enum Flown {
    /// RealFlight's true state.
    Truth,
    /// The `--estimator`'s estimate.
    Estimate,
}

impl From<Flown> for FlyOn {
    fn from(flown: Flown) -> Self {
        match flown {
            Flown::Truth => FlyOn::Truth,
            Flown::Estimate => FlyOn::Estimate,
        }
    }
}

impl Flown {
    /// Whether `health` lets the script arm: a trusted tilt, and on the estimate every part a
    /// waypoint flies on.
    fn ready(self, health: EstimatorHealth) -> bool {
        match self {
            Flown::Truth => health.tilt,
            Flown::Estimate => {
                health.tilt && health.heading && health.vertical && health.horizontal
            }
        }
    }
}

/// `--estimator`: the estimator that runs beside the flight.
#[derive(Clone, Copy, ValueEnum)]
enum Beside {
    /// The reference filter (`ComplementaryFilter`).
    Complementary,
    /// The board estimator (`FusionNav`).
    FusionNav,
}

impl Beside {
    /// The estimator, told the barometer noise `sensors` synthesize.
    fn estimator(self, sensors: &SensorModelConfig) -> EstimatorChoice {
        match self {
            Beside::Complementary => EstimatorChoice::Complementary(ComplementaryFilter::default()),
            Beside::FusionNav => EstimatorChoice::fusion_nav_for(sensors),
        }
    }
}

/// `--end`: the core [`RouteEnd`], as a CLI value.
#[derive(Clone, Copy, ValueEnum)]
enum End {
    /// Hover on the last waypoint.
    Hold,
    /// Fly the path again.
    Loop,
    /// Land on the last waypoint and disarm.
    Land,
}

impl From<End> for RouteEnd {
    fn from(end: End) -> Self {
        match end {
            End::Hold => RouteEnd::Hold,
            End::Loop => RouteEnd::Loop,
            End::Land => RouteEnd::Land,
        }
    }
}

/// The script, held disarmed until the estimator is ready ([`Flown::ready`]).
struct ArmWhenReady {
    script: ScriptCommander,
    ready: bool,
}

impl Commander for ArmWhenReady {
    fn next_command(&mut self, dt: f32, current_state: &VehicleState) -> Command {
        if !self.ready {
            return Command::default();
        }
        self.script.next_command(dt, current_state)
    }
}

/// `--airframe`: the quad loaded in RealFlight.
#[derive(Clone, Copy, ValueEnum)]
enum Quad {
    /// ArduPilot SITL_Models QuadCopterX.
    QuadcopterX,
    /// Quail X4, the maiden-hover quad.
    QuailX4,
}

impl Quad {
    /// The quad's `airframes` function, for the run metadata.
    fn name(self) -> &'static str {
        match self {
            Quad::QuadcopterX => "quadcopter_x",
            Quad::QuailX4 => "quail_x4",
        }
    }

    fn airframe(self) -> airframes::CopterAirframe {
        match self {
            Quad::QuadcopterX => airframes::quadcopter_x(),
            Quad::QuailX4 => airframes::quail_x4(),
        }
    }
}

fn main() {
    // Initialize logger
    Builder::from_default_env().format_timestamp_millis().init();

    let args = Args::parse();
    if args.fly_on == Flown::Estimate && !matches!(args.estimator, Beside::FusionNav) {
        eprintln!(
            "--fly-on estimate needs --estimator fusion-nav: the reference filter has no position"
        );
        std::process::exit(2);
    }

    if args.altitude_acceptance_m.is_nan() || args.altitude_acceptance_m < 0.0 {
        eprintln!("--altitude-acceptance-m must be 0 or more");
        std::process::exit(2);
    }

    // Replays the waypoints from the CSV script, then holds the last, loops, or lands.
    let script = ScriptCommander::new(&args.script)
        .expect("failed to load flight script")
        .with_route_end(args.end.into())
        .with_altitude_acceptance(FlightRegime::Copter, args.altitude_acceptance_m)
        .anchored();
    let commander = ArmWhenReady {
        script,
        ready: false,
    };

    // The `--airframe` quad: tuned gains, mixer, and motor-to-channel mapping.
    let airframe = args.airframe.airframe();

    // A lost or stalled RealFlight connection is dropped and rebuilt with backoff; short
    // timeouts bound each attempt's stall.
    let host = args.host.clone();
    let connect =
        move || RealFlightRemoteBridge::with_timeouts(&host, CONNECT_TIMEOUT, REMOTE_IO_TIMEOUT);
    let vehicle = RealFlightVehicle::new(RealFlightConfiguration::from_airframe(
        &airframe,
        connect().expect("Failed to create bridge"),
    ))
    .with_reconnect(connect);

    // Sensor readings synthesized from the true state feed the `--estimator`; the loop flies on
    // the state `--fly-on` picks, and both are recorded.
    let sensors = SensorModelConfig::default();
    let true_up_m = Rc::new(Cell::new(f32::NAN));
    let vehicle = RecordedSensed::new(Sensed::new(
        MisreadHeight {
            vehicle,
            off_m: args.height_misread_m,
            at_s: args.height_misread_at_s,
            elapsed_s: 0.0,
            true_up_m: Rc::clone(&true_up_m),
        },
        SensorModel::new(sensors),
        GyroBiasStep {
            estimator: args.estimator.estimator(&sensors),
            step_radps: args.gyro_bias_step_degps.to_radians(),
            at_s: args.gyro_bias_step_at_s,
            elapsed_s: 0.0,
        },
        args.fly_on.into(),
    ));

    // Position loops that turn each waypoint into an attitude setpoint.
    let guidance = CopterGuidance::new(airframe.guidance);

    let stabilizer = CopterStabilizer::new(airframe.stabilizer);

    let mixer = airframe.mixer;

    // The link: the publisher writes it each tick (the flight loop's telemetry), and the poller
    // reads it and serves params between ticks. Queue sizes: 32 param requests, 16 replies.
    let (link_rx, link_tx) = UdpLink::bind(&args.link_bind, &args.link_peer)
        .expect("failed to open link socket")
        .into_halves();
    let mut fc_link = FcLink::<32, 16>::new();
    let (mut poller, telemetry) = fc_link.wire(link_rx, link_tx);

    // Each row ends in RealFlight's physics time (`sim_time_s`), which the loop's `dt`s follow.
    let sim_time = vehicle.sensed().vehicle().vehicle.sim_time();
    let columns = TrueHeightColumn {
        columns: SimTimeColumns::new(vehicle.columns(CopterColumns), move || sim_time.seconds()),
        true_up_m,
    };
    let recorder = CsvRecorder::create(args.record.as_deref(), columns)
        .expect("failed to create the record CSV");

    // Disarms a crashed copter, whatever the script asks.
    let commander =
        CrashDisarm::new(commander, CrashCheckConfig::default()).expect("valid crash check config");
    let mut flight_loop = FlightLoop::new(
        commander,
        vehicle,
        guidance,
        stabilizer,
        mixer,
        (telemetry, recorder),
    );
    poller.snapshot_defaults(&flight_loop);

    let defaults = ParamSnapshot::of(&flight_loop);
    for (name, value) in &args.params {
        if let Err(e) = flight_loop.set_param(name, *value) {
            eprintln!("--param {name}={value}: {e:?}");
            std::process::exit(2);
        }
        info!("param {name} = {value}");
    }
    // What flew, beside the recording (`<stem>.meta.json`): the params as `--param` changed them.
    RunMeta::new(
        env!("CARGO_BIN_NAME"),
        args.airframe.name(),
        std::env::args().skip(1),
    )
    .with_params(defaults.changes(&flight_loop))
    .write_beside(args.record.as_deref());

    // Ctrl-C stops the loop cleanly (RealFlightVehicle re-enables RC control on drop).
    let shutdown = ShutdownSignal::install().expect("failed to install Ctrl-C handler");

    let runner = RealTimeRunner::new(250.0).expect("valid loop frequency"); // Hz
    let mut complete = false;
    let mut crashed = false;
    let stats = runner.run_on_sim_clock(
        &mut flight_loop,
        &shutdown,
        |flight_loop| {
            flight_loop
                .vehicle()
                .sensed()
                .vehicle()
                .vehicle
                .sim_time_s()
        },
        |flight_loop, _| {
            let setpoint = flight_loop.limited_setpoint();
            flight_loop.commander_mut().observe(setpoint);
            if flight_loop.commander().crashed() && !crashed {
                warn!("crash check: disarmed");
            }
            crashed = flight_loop.commander().crashed();
            if !flight_loop.commander().inner().ready
                && args
                    .fly_on
                    .ready(flight_loop.vehicle().sensed().estimator().health())
            {
                info!("estimator ready: arming");
                flight_loop.commander_mut().inner_mut().ready = true;
            }
            if !complete
                && flight_loop
                    .commander()
                    .inner()
                    .script
                    .follower()
                    .is_complete()
            {
                complete = true;
                match args.end {
                    End::Land => {
                        let position_m = flight_loop.state().position_m
                            - flight_loop.commander().inner().script.origin_m();
                        info!(
                            "touched down {:.2} m north, {:.2} m east of the start: disarmed",
                            position_m.x, position_m.y
                        );
                    }
                    End::Hold => info!("reached the last waypoint: holding"),
                    End::Loop => {}
                }
            }
            match poller.poll(flight_loop) {
                Ok(stats) if stats.decode_errors > 0 || stats.dropped > 0 => {
                    debug!("link: {stats:?}");
                }
                Ok(_) => {}
                Err(e) => warn!("link receive failed: {e}"),
            }
        },
    );
    runner.summary(&stats).write_beside(args.record.as_deref());
}
