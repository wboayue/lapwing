//! Flies the Titan Cobra VTOL quadplane through a waypoint script in RealFlight, using a
//! [`ScriptCommander`], on [`airframes::titan_cobra`]: a hover over its spawn point by default.
//!
//! Reference: https://github.com/ArduPilot/SITL_Models/tree/master/RealFlight/Released_Models/QuadPlanes/Titan_Cobra_VTOL
//!
//! It flies on [`QuadPlaneGuidance`] and [`QuadPlaneStabilizer`]: the copter controllers on the
//! lift rotors, the plane controllers on the surfaces and pusher, blended through each
//! transition. A script's optional `regime` column asks for plane or copter per leg; each mode
//! change is logged, and `--record` writes one row per tick (`QuadPlaneColumns`: both sides'
//! outputs, every lift rotor, the pusher, and the surfaces).
//!
//! [`QuadPlaneGuidance`]: lapwing::guidance::vtol::QuadPlaneGuidance
//! [`QuadPlaneStabilizer`]: lapwing::stabilizers::vtol::QuadPlaneStabilizer
//!
//! The commander replays the waypoints in a CSV script (default `flights/cobra_hover.csv`,
//! holding 5 m over the spawn point) once, then follows `--end`: `hold` (the default) hovers on
//! the last waypoint until interrupted, `loop` flies the path again and again, and `land` lands
//! on the last waypoint and disarms on touchdown.
//!
//! Params and telemetry go over the native link for the bridge (`just bridge`), as
//! `copter-manual-realflight` does, so QGC shows the path and params can be tuned while it
//! flies.
//!
//! It flies on RealFlight's true state. `--estimator fusion-nav` flies the board estimator's
//! estimate instead, on sensor readings synthesized from the truth, GNSS included: the script arms
//! once every part of the estimate is trusted, and its start is where the estimate starts. That
//! estimate has no airspeed, so a land by the estimator failsafe tells the ground by the ground
//! check's pushes. `--gnss-loss-at-s <s>` loses the GNSS fix that long after the start, for
//! good: within 2 s the position goes untrusted, 1 s later the estimator failsafe lands the
//! waypoint being flown, and the vehicle disarms on the ground (#1123). Lost at 0 or 1 s, before
//! the estimate has a position to trust, the vehicle never arms. A script's own land
//! (`--end land`) disarms after 1 s at rest, without the ground check. The record has both states
//! (`EstimationColumns`); flown on the truth, the reference filter runs beside it.
//!
//! The script path is the first argument; the RealFlight host defaults to `10.211.55.3:8080`
//! via `--host`; the link addresses are `--link-bind` and `--link-peer`. `--param NAME=VALUE`
//! (repeatable) sets a param before takeoff, as the link would (e.g. `FWD_THR_GAIN=1.2`); an
//! unknown name or a rejected value stops the example before it flies.
//!
//! ```text
//! cargo run -p lapwing-pilot   # once, in a second terminal
//! cargo run -p lapwing-sitl-realflight --example quadplane-auto-realflight -- --end land
//! cargo run -p lapwing-sitl-realflight --example quadplane-auto-realflight -- --record hover.csv
//! cargo run -p lapwing-sitl-realflight --example quadplane-auto-realflight -- flights/cobra_legs.csv --param FWD_THR_GAIN=1.2
//! cargo run -p lapwing-sitl-realflight --example quadplane-auto-realflight -- --host 192.168.1.20:8080
//! cargo run -p lapwing-sitl-realflight --example quadplane-auto-realflight -- --estimator fusion-nav --gnss-loss-at-s 40 --record lost.csv
//! ```

use std::time::Duration;

use clap::{Parser, ValueEnum};
use env_logger::Builder;
use log::{debug, info, warn};

use lapwing::commanders::{EstimatorFailsafe, EstimatorFailsafeConfig, RouteEnd};
use lapwing::estimation::EstimatorHealth;
use lapwing::estimation::complementary::ComplementaryFilter;
use lapwing::estimation::synthetic::{
    GnssFault, GnssFaultKind, GnssFaults, SensorModel, SensorModelConfig,
};
use lapwing::guidance::vtol::QuadPlaneGuidance;
use lapwing::params::Params;
use lapwing::stabilizers::vtol::QuadPlaneStabilizer;
use lapwing::{
    Command, Commander, FlightLoop, FlightModeReport, FlyOn, Guidance, Sensed, TelemetryPublisher,
    TelemetryRecord, VehicleState,
};
use lapwing_link::fc::FcLink;
use lapwing_link::udp::{DEFAULT_BRIDGE_ADDR, DEFAULT_FC_ADDR, UdpLink};
use lapwing_sitl::cli::parse_param;
use lapwing_sitl::commanders::ScriptCommander;
use lapwing_sitl::estimation::{EstimatorChoice, RecordedSensed};
use lapwing_sitl::recorder::{
    CsvRecorder, ParamSnapshot, QuadPlaneColumns, RunMeta, SimTimeColumns,
};
use lapwing_sitl::{RealTimeRunner, ShutdownSignal};
use lapwing_sitl_realflight::realflight_bridge::RealFlightRemoteBridge;
use lapwing_sitl_realflight::{
    REMOTE_IO_TIMEOUT, RealFlightConfiguration, RealFlightVehicle, airframes,
};

/// Connect timeout for the RealFlight proxy; a reconnect attempt blocks its tick.
const CONNECT_TIMEOUT: Duration = Duration::from_millis(250);

/// Scripted quadplane flight in RealFlight: hover, and with a regime column, transitions and
/// plane legs.
#[derive(Parser)]
struct Args {
    /// Waypoint CSV to fly (columns: x,y,altitude,cruise_speed, optional regime).
    #[arg(default_value = "flights/cobra_hover.csv")]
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
    /// Set a param before takeoff, as `NAME=VALUE` (repeatable).
    #[arg(long = "param", value_parser = parse_param)]
    params: Vec<(String, f32)>,
    /// State to fly on.
    #[arg(long, value_enum, default_value_t = EstimatorKind::Truth)]
    estimator: EstimatorKind,
    /// Lose the GNSS fix this many seconds after the start, for the rest of the run (needs
    /// `--estimator fusion-nav`).
    #[arg(long)]
    gnss_loss_at_s: Option<f32>,
}

/// `--estimator`: the state the flight loop gets.
#[derive(Clone, Copy, PartialEq, ValueEnum)]
enum EstimatorKind {
    /// RealFlight's true state; the reference filter only runs beside it.
    Truth,
    /// The board estimator's (`FusionNav`), which aligns from 2 s at rest first.
    FusionNav,
}

impl EstimatorKind {
    /// The estimator that runs beside the flight, or flies it.
    fn estimator(self, sensors: &SensorModelConfig) -> EstimatorChoice {
        match self {
            EstimatorKind::Truth => EstimatorChoice::Complementary(ComplementaryFilter::default()),
            EstimatorKind::FusionNav => EstimatorChoice::fusion_nav_for(sensors),
        }
    }
}

impl From<EstimatorKind> for FlyOn {
    fn from(estimator: EstimatorKind) -> Self {
        match estimator {
            EstimatorKind::Truth => FlyOn::Truth,
            EstimatorKind::FusionNav => FlyOn::Estimate,
        }
    }
}

/// The default synthesized sensors, the GNSS fix lost from `gnss_loss_at` on.
fn sensors(gnss_loss_at: Option<Duration>) -> SensorModelConfig {
    let mut sensors = SensorModelConfig::default();
    if let (Some(start), Some(gnss)) = (gnss_loss_at, sensors.gnss.as_mut()) {
        gnss.faults = GnssFaults::NONE.with(GnssFault {
            start,
            end: Duration::MAX,
            kind: GnssFaultKind::NoFix,
        });
    }
    sensors.validate().expect("valid sensor config");
    sensors
}

/// The script, held disarmed until every part of the state it flies on is trusted: a refused arm
/// request holds until it drops, and a script's never does.
struct ArmWhenReady {
    script: ScriptCommander,
    ready: bool,
}

impl Commander for ArmWhenReady {
    fn next_command(&mut self, dt: f32, state: &VehicleState) -> Command {
        if !self.ready {
            return Command::default();
        }
        self.script.next_command(dt, state)
    }
}

/// Whether every part a scripted flight needs is trusted.
fn ready(health: EstimatorHealth) -> bool {
    health.tilt && health.heading && health.vertical && health.horizontal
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

fn main() {
    // Initialize logger
    Builder::from_default_env().format_timestamp_millis().init();

    let args = Args::parse();

    // A time from 0 s that a `Duration` holds, short of its end.
    let gnss_loss_at = args.gnss_loss_at_s.map(|at_s| {
        Duration::try_from_secs_f32(at_s)
            .ok()
            .filter(|at| *at < Duration::MAX)
            .unwrap_or_else(|| {
                eprintln!("--gnss-loss-at-s takes a time from 0 s, at most about 1.8e19 s");
                std::process::exit(2);
            })
    });
    if gnss_loss_at.is_some() && args.estimator == EstimatorKind::Truth {
        eprintln!("--gnss-loss-at-s needs --estimator fusion-nav");
        std::process::exit(2);
    }

    // Replays the waypoints from the CSV script, then holds the last, loops, or lands.
    let script = ScriptCommander::new(&args.script)
        .expect("failed to load flight script")
        .with_route_end(args.end.into())
        .anchored();

    // Titan Cobra VTOL model: gains, mixer, and channel mapping.
    let airframe = airframes::titan_cobra();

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

    // Sensor readings synthesized from the true state feed an estimator; the loop flies on the
    // state `--estimator` picks.
    let sensors = sensors(gnss_loss_at);
    let vehicle = RecordedSensed::new(Sensed::new(
        vehicle,
        SensorModel::new(sensors),
        args.estimator.estimator(&sensors),
        args.estimator.into(),
    ));

    // Lands a waypoint that loses its position. The truth is trusted from the first tick, so it
    // arms on it as the script alone does.
    let health = vehicle.sensed().health();
    let commander = ArmWhenReady {
        script,
        ready: ready(health),
    };
    let mut commander = EstimatorFailsafe::new(commander, EstimatorFailsafeConfig::default())
        .expect("valid estimator failsafe config");
    commander.set_health(health);

    // Hover and plane controllers under one transition; in the copter regime the position
    // loops turn each waypoint into an attitude setpoint for the lift rotors.
    let guidance = QuadPlaneGuidance::new(airframe.guidance);
    let stabilizer = QuadPlaneStabilizer::new(airframe.stabilizer);

    let mixer = airframe.mixer;

    // The link: the publisher writes it each tick (the flight loop's telemetry), and the poller
    // reads it and serves params between ticks. Queue sizes: 32 param requests, 16 replies.
    let (link_rx, link_tx) = UdpLink::bind(&args.link_bind, &args.link_peer)
        .expect("failed to open link socket")
        .into_halves();
    let mut fc_link = FcLink::<32, 16>::new();
    let (mut poller, telemetry) = fc_link.wire(link_rx, link_tx);

    // Each row ends in RealFlight's physics time (`sim_time_s`), which the loop's `dt`s follow.
    let sim_time = vehicle.sensed().vehicle().sim_time();
    let columns = SimTimeColumns::new(vehicle.columns(QuadPlaneColumns), move || {
        sim_time.seconds()
    });
    let recorder = CsvRecorder::create(args.record.as_deref(), columns)
        .expect("failed to create the record CSV");

    let mut flight_loop = FlightLoop::new(
        commander,
        vehicle,
        guidance,
        stabilizer,
        mixer,
        (telemetry, (recorder, ModeLog::default())),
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
        "titan_cobra",
        std::env::args().skip(1),
    )
    .with_params(defaults.changes(&flight_loop))
    .write_beside(args.record.as_deref());

    // Ctrl-C stops the loop cleanly (RealFlightVehicle re-enables RC control on drop).
    let shutdown = ShutdownSignal::install().expect("failed to install Ctrl-C handler");

    let runner = RealTimeRunner::new(250.0).expect("valid loop frequency"); // Hz
    let mut complete = false;
    let mut landing = false;
    let mut armed = false;
    let stats = runner.run_on_sim_clock(
        &mut flight_loop,
        &shutdown,
        |flight_loop| flight_loop.vehicle().sensed().vehicle().sim_time_s(),
        |flight_loop, _| {
            // What the estimate can be trusted for, and whether the wing may hold the vehicle up,
            // for the coming tick.
            let health = flight_loop.vehicle().sensed().health();
            let wing_may_carry = flight_loop.guidance().wing_may_carry();
            let failsafe = flight_loop.commander_mut();
            failsafe.set_health(health);
            failsafe.set_wing_may_carry(wing_may_carry);
            if !failsafe.inner().ready && ready(health) {
                failsafe.inner_mut().ready = true;
                info!("estimator ready: arming");
            }
            if failsafe.is_landing() && !landing {
                landing = true;
                warn!("position lost on a waypoint: landing");
            }
            if armed && !flight_loop.armed() && landing {
                info!("landed without a position: disarmed");
            }
            armed = flight_loop.armed();
            let script = &flight_loop.commander().inner().script;
            if !complete && script.follower().is_complete() {
                complete = true;
                match args.end {
                    End::Land => {
                        let position_m = flight_loop.state().position_m - script.origin_m();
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

/// Logs each change of flight mode, and why a requested regime is refused.
#[derive(Default)]
struct ModeLog {
    last: Option<FlightModeReport>,
}

impl TelemetryPublisher for ModeLog {
    fn publish(&mut self, record: &TelemetryRecord) {
        if self.last != Some(record.flight_mode) {
            let FlightModeReport { mode, refusal } = record.flight_mode;
            info!(
                "flight mode {mode:?}, refused: {refusal:?}, requested {:?}",
                record.command.regime
            );
            self.last = Some(record.flight_mode);
        }
    }
}
