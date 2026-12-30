//! Flies the eXplora VTOL tailsitter in RealFlight from the native link (`lapwing-link`,
//! UDP), as `copter-companion-realflight` flies the quad: the link's commands fly it, its regime
//! requests (`Control::Regime`, e.g. QGC's transition button through the bridge) transition it
//! between hover and plane, and a failsafe holds position in hover when the link goes quiet,
//! lands if it stays quiet (`FS_LAND_AFTER`), and hands control back once the link has been
//! back for a second. A link lost for good on the ground leaves it armed there: only copters
//! disarm at rest (#1069).
//!
//! The commander is `FailsafeCommander<LinkCommander, HoldCommander>`; the pipeline is
//! `tailsitter-manual-realflight`'s ([`airframes::explora_vtol`]), so asking for plane starts
//! the transition once 10 m above where it armed. Each mode change, and each refusal, is logged.
//! Fly it with the bridge as a tailsitter, so QGC shows its VTOL state, the transition button,
//! and hover attitude in the hover view. The RealFlight host defaults to `10.211.55.3:8080`;
//! override it with `--host`. `--record <csv>` writes one row per tick (the tailsitter columns).
//!
//! ```text
//! cargo run -p lapwing-sitl-realflight --example tailsitter-companion-realflight
//! cargo run -p lapwing-pilot -- --vehicle-type tailsitter   # in a second terminal
//! ```

use std::time::Duration;

use clap::Parser;
use env_logger::Builder;
use log::{debug, info, warn};

use lapwing::commanders::{FailsafeCommander, FailsafeConfig, HoldCommander};
use lapwing::guidance::vtol::TailsitterGuidance;
use lapwing::stabilizers::vtol::TailsitterStabilizer;
use lapwing::view::tailsitter_rotation;
use lapwing::{
    Commander, FailsafeState, FlightLoop, FlightModeReport, Guidance, TelemetryPublisher,
    TelemetryRecord,
};
use lapwing_link::fc::{FcLink, FcLinkConfig};
use lapwing_link::publisher::LinkPublisherConfig;
use lapwing_link::udp::{DEFAULT_BRIDGE_ADDR, DEFAULT_FC_ADDR, UdpLink};
use lapwing_sitl::recorder::{CsvRecorder, RunMeta, SimTimeColumns, TailsitterColumns};
use lapwing_sitl::{RealTimeRunner, ShutdownSignal};
use lapwing_sitl_realflight::realflight_bridge::RealFlightRemoteBridge;
use lapwing_sitl_realflight::{
    REMOTE_IO_TIMEOUT, RealFlightConfiguration, RealFlightVehicle, airframes,
};

/// Connect timeout for the RealFlight proxy; a reconnect attempt blocks its tick.
const CONNECT_TIMEOUT: Duration = Duration::from_millis(250);

/// eXplora tailsitter flight in RealFlight from the native link, holding when the link goes
/// quiet.
#[derive(Parser)]
struct Args {
    /// RealFlight host to connect to (`host:port`).
    #[arg(long, default_value = "10.211.55.3:8080")]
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

    // eXplora VTOL model: hover (view axes) and plane gains, transition, mixer, channel
    // mapping, and body rotation.
    let airframe = airframes::explora_vtol();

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

    // Hover (copter controllers in the tailsitter view) and plane controllers, under one
    // transition.
    let guidance = TailsitterGuidance::new(airframe.guidance);
    let stabilizer = TailsitterStabilizer::new(airframe.stabilizer);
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

    // Hold position (in hover) after 1 s without a message; hand back after 1 s of messages.
    let commander = FailsafeCommander::new(
        link_commander,
        HoldCommander::default(),
        FailsafeConfig::default(),
    )
    .expect("valid failsafe config");

    let columns = TailsitterColumns {
        view: tailsitter_rotation(),
    };
    // Each row ends in RealFlight's physics time (`sim_time_s`), which the loop's `dt`s follow.
    let sim_time = vehicle.sim_time();
    let columns = SimTimeColumns::new(columns, move || sim_time.seconds());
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
    RunMeta::new(
        env!("CARGO_BIN_NAME"),
        "explora_vtol",
        std::env::args().skip(1),
    )
    .write_beside(args.record.as_deref());

    // Ctrl-C stops the loop cleanly (RealFlightVehicle re-enables RC control on drop).
    let shutdown = ShutdownSignal::install().expect("failed to install Ctrl-C handler");

    // The failsafe state last logged, and whether its fallback was landing.
    let mut failsafe = (None, false);
    let runner = RealTimeRunner::new(250.0).expect("valid loop frequency"); // Hz
    let stats = runner.run_on_sim_clock(
        &mut flight_loop,
        &shutdown,
        |flight_loop| flight_loop.vehicle().sim_time_s(),
        |flight_loop, _| {
            // A land isn't down while the wing may hold the vehicle up.
            let wing_may_carry = flight_loop.guidance().wing_may_carry();
            flight_loop
                .commander_mut()
                .set_wing_may_carry(wing_may_carry);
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
                && flight_loop.commander().fallback().is_landing();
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
