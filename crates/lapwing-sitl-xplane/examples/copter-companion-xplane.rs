//! Flies the Alia 250 in X-Plane from the native link (`lapwing-link`, UDP), as a
//! companion computer would: the link's commands fly it, and a failsafe holds position when
//! the link goes quiet (or finishes a land it was flying), lands if it stays quiet
//! (`FS_LAND_AFTER`), and hands control back once the link has been back for a second. It flies
//! the quadplane controllers of [`airframes::alia250`]: the link's regime requests
//! (`Control::Regime`, from a mission's transitions or QGC's transition button) take it between
//! hover and plane flight. A link lost for good on the ground leaves it armed there: a vehicle with
//! a wing doesn't disarm at rest (#1069).
//!
//! The commander is `FailsafeCommander<LinkCommander, HoldCommander>`: the link arms and
//! disarms (`Control::Arm`) and says what to fly (`Control::Command`); a hold never arms. A
//! `CrashDisarm` around it disarms a copter that stays far off its attitude setpoint, leaning and
//! still, for 2 s (upside down after a crash), or tips while lifting off (`LiftoffGuard`), and
//! holds it disarmed until the link asks to arm
//! again after 1 s without a request; plane setpoints count nothing. Params
//! and telemetry go over the same link. The link binds `--link-bind` and talks to the companion
//! at `--link-peer` (the bridge's localhost ports by default). Drive it with QGC through
//! `just pilot --vehicle-type quadplane --origin <lat,lon,0>`, taking the origin the vehicle logs
//! at connect, so QGC's map matches X-Plane; or with `lapwing-tools`' `link_pilot`. X-Plane listens on UDP
//! 49000; override it with `--host`. Each mode change, and each refusal, is logged. `--record
//! <csv>` writes one row per tick (`QuadPlaneColumns`, then X-Plane's simulator time,
//! `sim_time_s`).
//!
//! ```text
//! cargo run --release -p lapwing-sitl-xplane --example copter-companion-xplane
//! cargo run -p lapwing-pilot -- --vehicle-type quadplane --origin <logged origin>   # in a second terminal
//! ```

use clap::Parser;
use env_logger::Builder;
use log::{debug, info, warn};

use lapwing::commanders::{
    CrashCheckConfig, CrashDisarm, FailsafeCommander, FailsafeConfig, HoldCommander,
    LinkedCommander,
};
use lapwing::guidance::vtol::QuadPlaneGuidance;
use lapwing::stabilizers::vtol::QuadPlaneStabilizer;
use lapwing::{
    Commander, FailsafeState, FlightLoop, FlightModeReport, Guidance, TelemetryPublisher,
    TelemetryRecord,
};
use std::time::Duration;

use lapwing_link::fc::{FcLink, FcLinkConfig};
use lapwing_link::publisher::LinkPublisherConfig;
use lapwing_link::udp::{DEFAULT_BRIDGE_ADDR, DEFAULT_FC_ADDR, UdpLink};
use lapwing_sitl::recorder::{CsvRecorder, QuadPlaneColumns, RunMeta, SimTimeColumns};
use lapwing_sitl::{RealTimeRunner, ShutdownSignal};
use lapwing_sitl_xplane::xplane_bridge::{DatarefSource, XPlaneUdpBridge};
use lapwing_sitl_xplane::{XPlaneConfiguration, XPlaneVehicle, airframes};

/// Alia 250 flight in X-Plane from the native link, holding when the link goes quiet.
#[derive(Parser)]
struct Args {
    /// X-Plane's UDP address (`host:port`).
    #[arg(long, default_value = "127.0.0.1:49000")]
    host: String,
    /// Local address the link listens on.
    #[arg(long, default_value = DEFAULT_FC_ADDR)]
    link_bind: String,
    /// The companion's link address.
    #[arg(long, default_value = DEFAULT_BRIDGE_ADDR)]
    link_peer: String,
    /// Send a full telemetry record (`Downlink::Record`) every this many ms, for a companion's
    /// flight log (`link_pilot --log`); none without it.
    #[arg(long)]
    record_interval_ms: Option<u64>,
    /// Write one CSV row per tick to this file.
    #[arg(long)]
    record: Option<String>,
}

fn main() {
    Builder::from_default_env().format_timestamp_millis().init();

    let args = Args::parse();

    // Alia 250: tuned gains, mixer, and engine and surface mapping.
    let airframe = airframes::alia250();

    let bridge = XPlaneUdpBridge::connect(&args.host).expect("failed to open the socket");
    let vehicle = XPlaneVehicle::connect(XPlaneConfiguration::new(bridge, airframe.mapping))
        .expect("X-Plane not ready");

    // Waypoint commands from the link become attitude setpoints here.
    let guidance = QuadPlaneGuidance::new(airframe.guidance);
    let stabilizer = QuadPlaneStabilizer::new(airframe.stabilizer);
    let mixer = airframe.mixer;

    // The link: the publisher writes it each tick (the flight loop's telemetry), the poller
    // reads it and serves params between ticks, and the link commander flies from its control
    // messages. Queue sizes: 32 param requests, 16 replies, 8 control messages (the default).
    let (link_rx, link_tx) = UdpLink::bind(&args.link_bind, &args.link_peer)
        .expect("failed to open link socket")
        .into_halves();
    let link_config = FcLinkConfig {
        publisher: LinkPublisherConfig {
            record_interval: args.record_interval_ms.map(Duration::from_millis),
            ..LinkPublisherConfig::default()
        },
        ..FcLinkConfig::default()
    };
    let mut fc_link = FcLink::<32, 16>::new();
    let (mut poller, link, link_commander) = fc_link.wire_linked(link_rx, link_tx, link_config);

    // Hold position after 1 s without a message; hand back after 1 s of messages.
    let commander = FailsafeCommander::new(
        link_commander,
        HoldCommander::default(),
        FailsafeConfig::default(),
    )
    .expect("valid failsafe config");
    // Disarms a crashed copter, whoever flies it.
    let commander =
        CrashDisarm::new(commander, CrashCheckConfig::default()).expect("valid crash check config");

    // Each row ends in X-Plane's simulator time (`sim_time_s`), which runs apart from `wall_s`.
    let sim_time = vehicle.sim_time();
    let columns = SimTimeColumns::new(QuadPlaneColumns, move || sim_time.seconds());
    let recorder = CsvRecorder::create(args.record.as_deref(), columns)
        .expect("failed to create the record CSV");

    let mut flight_loop = FlightLoop::new(
        commander,
        vehicle,
        guidance,
        stabilizer,
        mixer,
        (link, (recorder, ModeLog::default())),
    );
    poller.snapshot_defaults(&flight_loop);

    // What flew, beside the recording (`<stem>.meta.json`).
    RunMeta::new(env!("CARGO_BIN_NAME"), "alia250", std::env::args().skip(1))
        .write_beside(args.record.as_deref());

    // Ctrl-C stops the loop cleanly (XPlaneVehicle hands control back on drop).
    let shutdown = ShutdownSignal::install().expect("failed to install Ctrl-C handler");

    // The failsafe state last logged, and whether its fallback was landing.
    let mut failsafe = (None, false);
    let mut crashed = false;
    let runner = RealTimeRunner::new(250.0).expect("valid loop frequency"); // Hz
    let stats = runner.run_on_sim_clock(
        &mut flight_loop,
        &shutdown,
        |flight_loop| flight_loop.vehicle().sim_time_s(),
        |flight_loop, _| {
            // Before the link is polled, so a request arriving this tick is latched after the
            // crash hold drops the last one.
            let setpoint = flight_loop.limited_setpoint();
            let wing_may_carry = flight_loop.guidance().wing_may_carry();
            let commander = flight_loop.commander_mut();
            commander.observe(setpoint);
            // A land isn't down while the wing may hold the vehicle up.
            commander.inner_mut().set_wing_may_carry(wing_may_carry);
            if commander.holds_disarmed() {
                commander.inner_mut().primary_mut().sync_arm(false);
            }
            if flight_loop.commander().crashed() && !crashed {
                warn!("crash check: disarmed");
            }
            crashed = flight_loop.commander().crashed();
            match poller.poll(flight_loop) {
                Ok(stats) if stats.decode_errors > 0 || stats.dropped > 0 => {
                    debug!("link: {stats:?}");
                }
                Ok(_) => {}
                Err(e) => warn!("link receive failed: {e}"),
            }
            // Log each handover and the hold turning into a land (lifecycle events), not every
            // tick.
            let state = flight_loop.commander().failsafe();
            let landing = state != Some(FailsafeState::Primary)
                && flight_loop.commander().inner().fallback().is_landing();
            if (state, landing) != failsafe {
                match (state, landing) {
                    (Some(FailsafeState::Fallback), true) => info!("link quiet: landing"),
                    (Some(FailsafeState::Fallback), false) => {
                        info!("link quiet: holding position");
                    }
                    (Some(FailsafeState::AwaitingSticks), true) => {
                        info!("link back: landing until the sticks move");
                    }
                    (Some(FailsafeState::AwaitingSticks), false) => {
                        info!("link back: holding until the sticks move");
                    }
                    (Some(FailsafeState::Primary), _) => info!("link back: flying from the link"),
                    _ => {}
                }
                failsafe = (state, landing);
            }
        },
    );
    runner.summary(&stats).write_beside(args.record.as_deref());
    info!("X-Plane: {:?}", flight_loop.vehicle().bridge().stats());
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
