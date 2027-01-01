//! Flies a quadcopter in RealFlight from a Logitech Extreme 3D joystick (or, with
//! `--commander spektrum`, a Spektrum transmitter through the WS3000T dongle), using the
//! hand-tuned gains from [`airframes::quadcopter_x`], with params and telemetry over the native
//! link (`lapwing-link`, UDP) so they can be watched and tuned in flight.
//!
//! Reference: https://github.com/ArduPilot/SITL_Models/tree/master/RealFlight/Released_Models/Multicopters/QuadCopterX
//!
//! The link binds `--link-bind` and talks to the bridge (`lapwing-bridge`, or any host
//! speaking the link protocol) at `--link-peer`; both default to the localhost ports the bridge
//! expects. QGC connects through the bridge, which speaks MAVLink for the flight
//! controller: params, attitude, and position (records at 5 Hz carry the thrust QGC shows as
//! throttle). The bridge can keep running across flights. The RealFlight host defaults to
//! `10.211.55.3:8080`; override it with `--host`.
//!
//! `--record <csv>` writes one row per tick: body rates, attitude, moments, the attitude
//! setpoint, and the stick yaw (`lapwing_sitl::recorder::CopterColumns`).
//!
//! An estimator runs beside the flight on sensor readings synthesized from RealFlight's true
//! state, and the record has both states (`lapwing_sitl::estimation::EstimationColumns`).
//! `--estimator` picks the one to fly on: the truth (the default), the reference filter's
//! estimate, or the board estimator's (`fusion-nav`), as a board would. Neither has a horizontal
//! position, which the stick modes don't need; without one QGC shows the altitude and the landed
//! state but no place on the map. Each aligns from 2 s at rest before it trusts the tilt, and an
//! `EstimatorFailsafe` refuses an arm before then: the log says `estimator ready`. After a
//! refused arm, press disarm, then arm again; after the failsafe's land, hold disarm 1 s first.
//!
//! A `CrashDisarm` around that disarms a copter that stays far off its attitude setpoint, leaning
//! and still, for 2 s (upside down after a crash), or tips while lifting off (`LiftoffGuard`):
//! the log says `crash check: disarmed`; hold
//! disarm 1 s, then arm again.
//!
//! ```text
//! cargo run -p lapwing-pilot   # once, in a second terminal
//! cargo run -p lapwing-sitl-realflight --example copter-manual-realflight
//! cargo run -p lapwing-sitl-realflight --example copter-manual-realflight -- --host 192.168.1.20:8080
//! cargo run -p lapwing-sitl-realflight --example copter-manual-realflight -- --commander spektrum
//! cargo run -p lapwing-sitl-realflight --example copter-manual-realflight -- --link-peer 192.168.1.30:14561
//! cargo run -p lapwing-sitl-realflight --example copter-manual-realflight -- --record flight.csv
//! cargo run -p lapwing-sitl-realflight --example copter-manual-realflight -- --estimator complementary --record flight.csv
//! cargo run -p lapwing-sitl-realflight --example copter-manual-realflight -- --estimator fusion-nav --record flight.csv
//! ```

use std::time::Duration;

use clap::{Parser, ValueEnum};
use env_logger::Builder;
use log::{debug, info, warn};

use lapwing::commanders::{
    CrashCheckConfig, CrashDisarm, EstimatorFailsafe, EstimatorFailsafeConfig,
};
use lapwing::estimation::Estimator;
use lapwing::estimation::complementary::ComplementaryFilter;
use lapwing::estimation::synthetic::{SensorModel, SensorModelConfig};
use lapwing::guidance::copter::CopterGuidance;
use lapwing::stabilizers::copter::CopterStabilizer;
use lapwing::{Commander, FlightLoop, FlyOn, Guidance, Sensed};
use lapwing_link::fc::FcLink;
use lapwing_link::udp::{DEFAULT_BRIDGE_ADDR, DEFAULT_FC_ADDR, UdpLink};
use lapwing_sitl::commanders::{Extreme3DCommander, SpektrumCommander};
use lapwing_sitl::estimation::{EstimatorChoice, RecordedSensed};
use lapwing_sitl::recorder::{CopterColumns, CsvRecorder, RunMeta, SimTimeColumns};
use lapwing_sitl::{RealTimeRunner, ShutdownSignal};
use lapwing_sitl_realflight::realflight_bridge::RealFlightRemoteBridge;
use lapwing_sitl_realflight::{
    REMOTE_IO_TIMEOUT, RealFlightConfiguration, RealFlightVehicle, airframes,
};

/// Connect timeout for the RealFlight proxy; a reconnect attempt blocks its tick.
const CONNECT_TIMEOUT: Duration = Duration::from_millis(250);

/// Stick-driven quadcopter flight in RealFlight, with params and telemetry over the native link.
#[derive(Parser)]
struct Args {
    /// The quad loaded in RealFlight: its gains, thrust curve and channel mapping.
    #[arg(long, value_enum, default_value_t = Quad::QuadcopterX)]
    airframe: Quad,
    /// RealFlight host to connect to (`host:port`).
    #[arg(long, default_value = "10.211.55.3:8080")]
    host: String,
    /// Local address the link listens on.
    #[arg(long, default_value = DEFAULT_FC_ADDR)]
    link_bind: String,
    /// The bridge's link address.
    #[arg(long, default_value = DEFAULT_BRIDGE_ADDR)]
    link_peer: String,
    /// Stick input device.
    #[arg(long, value_enum, default_value_t = Device::Extreme3d)]
    commander: Device,
    /// State to fly on.
    #[arg(long, value_enum, default_value_t = EstimatorKind::Truth)]
    estimator: EstimatorKind,
    /// Write one CSV row per tick to this file.
    #[arg(long)]
    record: Option<String>,
}

/// The stick input devices `--commander` selects.
#[derive(Clone, Copy, ValueEnum)]
enum Device {
    /// Logitech Extreme 3D joystick.
    Extreme3d,
    /// Spektrum transmitter through the WS3000T dongle.
    Spektrum,
}

/// `--estimator`: the state the flight loop gets.
#[derive(Clone, Copy, ValueEnum)]
enum EstimatorKind {
    /// RealFlight's true state; the reference filter only runs beside it.
    Truth,
    /// The reference filter's estimate (`ComplementaryFilter`).
    Complementary,
    /// The board estimator's (`FusionNav`), which aligns from 2 s at rest first.
    FusionNav,
}

impl EstimatorKind {
    /// The estimator that runs beside the flight, or flies it.
    fn estimator(self, sensors: &SensorModelConfig) -> EstimatorChoice {
        match self {
            EstimatorKind::Truth | EstimatorKind::Complementary => {
                EstimatorChoice::Complementary(ComplementaryFilter::default())
            }
            EstimatorKind::FusionNav => EstimatorChoice::fusion_nav_for(sensors),
        }
    }
}

impl From<EstimatorKind> for FlyOn {
    fn from(estimator: EstimatorKind) -> Self {
        match estimator {
            EstimatorKind::Truth => FlyOn::Truth,
            EstimatorKind::Complementary | EstimatorKind::FusionNav => FlyOn::Estimate,
        }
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
    Builder::from_default_env().format_timestamp_millis().init();

    let args = Args::parse();

    // Stick commander drives the vehicle attitude/rate directly.
    match args.commander {
        Device::Extreme3d => fly(
            Extreme3DCommander::new().expect("Failed to initialize Extreme3D joystick"),
            &args,
        ),
        Device::Spektrum => fly(
            SpektrumCommander::new().expect("Failed to initialize Spektrum dongle"),
            &args,
        ),
    }
}

/// Flies the QuadCopterX pipeline from `commander` until Ctrl-C, with params and telemetry over
/// the native link.
fn fly(commander: impl Commander, args: &Args) {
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

    let sensors = SensorModelConfig::default();
    // Sensor readings synthesized from the true state feed an estimator; the loop flies on the
    // state `--estimator` picks.
    let vehicle = RecordedSensed::new(Sensed::new(
        vehicle,
        SensorModel::new(sensors),
        args.estimator.estimator(&sensors),
        args.estimator.into(),
    ));

    // Heading hold for the attitude-mode sticks; the stabilizer tracks the resulting setpoint.
    let guidance = CopterGuidance::new(airframe.guidance);
    let stabilizer = CopterStabilizer::new(airframe.stabilizer);
    let mixer = airframe.mixer;

    // The link: the publisher writes it each tick (the flight loop's telemetry), and the poller
    // reads it and serves params between ticks. Queue sizes: 32 param requests, 16 replies.
    let (link_rx, link_tx) = UdpLink::bind(&args.link_bind, &args.link_peer)
        .expect("failed to open link socket")
        .into_halves();
    let mut fc_link = FcLink::<32, 16>::new();
    let (mut poller, link) = fc_link.wire(link_rx, link_tx);
    // Each row ends in RealFlight's physics time (`sim_time_s`), which the loop's `dt`s follow.
    let sim_time = vehicle.sensed().vehicle().sim_time();
    let columns = SimTimeColumns::new(vehicle.columns(CopterColumns), move || sim_time.seconds());
    let recorder = CsvRecorder::create(args.record.as_deref(), columns)
        .expect("failed to create the record CSV");

    // Arms only once the state flown on is trusted.
    let commander = EstimatorFailsafe::new(commander, EstimatorFailsafeConfig::default())
        .expect("valid estimator failsafe config");
    // Disarms a crashed copter, outermost, so it acts whoever flies; the application hands it
    // each tick's setpoint (below).
    let commander =
        CrashDisarm::new(commander, CrashCheckConfig::default()).expect("valid crash check config");
    let mut flight_loop = FlightLoop::new(
        commander,
        vehicle,
        guidance,
        stabilizer,
        mixer,
        (link, recorder),
    );
    // The airframe's values, before anything changes them: the defaults the link reports, which
    // a ground station's "reset to default" restores.
    poller.snapshot_defaults(&flight_loop);

    // What flew, beside the recording (`<stem>.meta.json`).
    RunMeta::new(
        env!("CARGO_BIN_NAME"),
        args.airframe.name(),
        std::env::args().skip(1),
    )
    .write_beside(args.record.as_deref());

    // Ctrl-C stops the loop cleanly (RealFlightVehicle re-enables RC control on drop).
    let shutdown = ShutdownSignal::install().expect("failed to install Ctrl-C handler");

    let runner = RealTimeRunner::new(250.0).expect("valid loop frequency"); // Hz
    let mut estimator_ready = false;
    let mut crashed = false;
    let stats = runner.run_on_sim_clock(
        &mut flight_loop,
        &shutdown,
        |flight_loop| flight_loop.vehicle().sensed().vehicle().sim_time_s(),
        |flight_loop, _| {
            // The crash check reads the setpoint the last tick flew against the state it saw.
            let setpoint = flight_loop.limited_setpoint();
            flight_loop.commander_mut().observe(setpoint);
            if flight_loop.commander().crashed() && !crashed {
                warn!("crash check: disarmed");
            }
            crashed = flight_loop.commander().crashed();
            let health = flight_loop.vehicle().sensed().health();
            // Guidance's ground readings, which end a land.
            let landed = flight_loop.guidance().landed();
            let touched_down = flight_loop.guidance().touched_down();
            let failsafe = flight_loop.commander_mut().inner_mut();
            failsafe.set_health(health);
            failsafe.set_landed(landed);
            failsafe.set_touched_down(touched_down);
            if !estimator_ready && flight_loop.vehicle().sensed().estimator().health().tilt {
                estimator_ready = true;
                info!("estimator ready: tilt trusted");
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
