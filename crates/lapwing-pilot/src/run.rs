//! The pilot program: its command line ([`Args`]) and its loop ([`run`]).

use std::fs::File;
use std::io::{self, BufWriter, Write};
use std::path::PathBuf;
use std::process::ExitCode;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, PoisonError};
use std::time::Instant;

use clap::Parser;
use lapwing_bridge::{BridgeArgs, Missions, StartError};
use lapwing_link::flight_log::{LogHeader, LogWriter};
use lapwing_link::udp::{DEFAULT_BRIDGE_ADDR, DEFAULT_FC_ADDR};
use log::{error, info, warn};
use signal_hook::consts::{SIGINT, SIGTERM};
use thiserror::Error;

use crate::arm::{ArmConfig, ArmService, YieldingMissions};
use crate::events::{Event, MissionStatus};
use crate::hub::{FlightLog, Hub};
use crate::idle::IdleBackoff;
use crate::link::LinkAddr;
use crate::mission::{
    DEFAULT_CRUISE_SPEED_MPS, DEFAULT_RETURN_ALTITUDE_M, MissionService, Settings,
};
use crate::service::GCS;
use crate::status::{Api, Shared, Status};

#[cfg(test)]
mod tests;

/// Exit status after a stop by SIGTERM or SIGINT (Ctrl-C).
pub const EXIT_STOPPED: u8 = 0;
/// Exit status when the pilot couldn't start: the link, the ground station connection, the HTTP
/// server, the flight log, or the signal handlers. clap exits 2 for a malformed command line.
pub const EXIT_START_FAILED: u8 = 1;
/// Exit status after a second SIGTERM or SIGINT before the first one's stop finished: at once,
/// the flight log not flushed.
pub const EXIT_FORCED: u8 = 3;

/// The companion's one program: owns the flight controller's link and hosts the ground-station
/// bridge, the mission service, and the arm service on it.
#[derive(Debug, Parser)]
#[command(
    version,
    after_help = "Routes: GET /status, GET /events?since=<seq>, POST /mission (a QGC plan file), \
                  POST /mission/{start,pause,continue,clear}, POST /arm?hold_s=<n> (held n s, \
                  default 120, then disarmed), POST /disarm (?force=drop: in the air too), \
                  GET and POST /params, \
                  /diagnostics/* on --http-bind.\n\
                  Exit status: 0 stopped by SIGTERM or SIGINT (the vehicle left to its link \
                  failsafe), 1 couldn't start, 2 a malformed command line, 3 a second signal \
                  stopped it at once."
)]
pub struct Args {
    /// The flight controller's link: `serial:<path>:<baud>` (the board's USB port, e.g.
    /// serial:/dev/ttyACM0:921600) or `udp:<bind>,<peer>` [default: udp:LINK_BIND,LINK_PEER].
    #[arg(long, conflicts_with_all = ["link_bind", "link_peer"])]
    pub link: Option<LinkAddr>,
    /// Local address the link listens on, over UDP.
    #[arg(long, default_value = DEFAULT_BRIDGE_ADDR)]
    pub link_bind: String,
    /// The flight controller's link address, over UDP.
    #[arg(long, default_value = DEFAULT_FC_ADDR)]
    pub link_peer: String,
    /// Save everything the flight controller sends to this flight log
    /// (`lapwing_link::flight_log`; `log_to_csv` reads it).
    #[arg(long)]
    pub log: Option<PathBuf>,
    /// Print each event (connected, lost, armed, mode, landed, link failsafe, source) to stdout
    /// as one JSON object per line; the log stays on stderr.
    #[arg(long)]
    pub json: bool,
    /// A mission's horizontal speed, in m/s, until a speed item in the plan changes it.
    #[arg(long, default_value_t = DEFAULT_CRUISE_SPEED_MPS)]
    pub mission_speed: f32,
    /// The least height above home, in meters, a mission's return flies home at; higher if the
    /// vehicle already is.
    #[arg(long, default_value_t = DEFAULT_RETURN_ALTITUDE_M)]
    pub rtl_alt: f32,
    /// The ground station and the HTTP server.
    #[command(flatten)]
    pub bridge: BridgeArgs,
}

impl Args {
    /// `--link`, or the UDP link `--link-bind` and `--link-peer` name.
    pub fn link_addr(&self) -> LinkAddr {
        self.link.clone().unwrap_or_else(|| LinkAddr::Udp {
            bind: self.link_bind.clone(),
            peer: self.link_peer.clone(),
        })
    }
}

/// Why the pilot couldn't start.
#[derive(Debug, Error)]
pub enum RunError {
    /// The signal handlers didn't install.
    #[error("failed to install signal handlers: {0}")]
    Signals(io::Error),
    /// The flight controller's link didn't open.
    #[error("failed to open link {addr}: {source}")]
    Link {
        /// The link.
        addr: LinkAddr,
        /// Why it didn't open.
        source: io::Error,
    },
    /// The flight log couldn't be created or its header written.
    #[error("failed to create log {}: {source}", path.display())]
    Log {
        /// The `--log` path.
        path: PathBuf,
        /// Why.
        source: io::Error,
    },
    /// The bridge didn't start.
    #[error(transparent)]
    Bridge(#[from] StartError),
}

/// Runs the pilot until SIGTERM or SIGINT, then flushes the flight log and returns
/// [`EXIT_STOPPED`]; [`EXIT_START_FAILED`] if it couldn't start. Stopping sends the flight
/// controller nothing, never a disarm: its link failsafe takes over.
pub fn run(args: &Args) -> ExitCode {
    match serve(args) {
        Ok(()) => ExitCode::from(EXIT_STOPPED),
        Err(e) => {
            error!("{e}");
            ExitCode::from(EXIT_START_FAILED)
        }
    }
}

fn serve(args: &Args) -> Result<(), RunError> {
    let stop = Arc::new(AtomicBool::new(false));
    watch_signals(Arc::clone(&stop))?;

    let addr = args.link_addr();
    let (link_rx, link_tx) = addr.open().map_err(|source| RunError::Link {
        addr: addr.clone(),
        source,
    })?;
    let shared = Arc::new(Mutex::new(Shared::default()));
    let settings = Settings {
        cruise_speed_mps: args.mission_speed,
        return_altitude_m: args.rtl_alt,
    };
    let earth = args.bridge.earth().map_err(StartError::from)?;
    let (mission, plan) = MissionService::new(earth, settings);
    let (arm, switch) = ArmService::new(ArmConfig::default());
    let progress = plan.clone();
    let api = Api::new(Arc::clone(&shared), plan.clone(), switch.clone());
    // Held from before the HTTP server starts until the first status is in, so a request that
    // arrives first waits for it instead of reading an empty status (#987).
    let mut first = shared.lock().unwrap_or_else(PoisonError::into_inner);
    let gcs = args
        .bridge
        .start(Some(Box::new(api)))?
        .with_missions(Box::new(YieldingMissions {
            missions: plan,
            arm: switch,
        }));
    info!("pilot on link {addr}");

    let mut hub = Hub::new(link_rx, link_tx);
    if let Some(earth) = earth {
        hub = hub.with_earth(earth);
    }
    if let Some(path) = &args.log {
        hub = hub.with_log(flight_log(path)?);
    }
    hub.add_service(Box::new(gcs));
    hub.add_service(Box::new(mission));
    // After the mission: a mission's claim outranks an arm held.
    hub.add_service(Box::new(arm));
    hub.set_active(GCS)
        .unwrap_or_else(|_| unreachable!("the gcs service was just added"));
    // What `GET /status` serves: the hub's view plus the mission's progress.
    let status_at = |hub: &Hub<_, _>, now| Status {
        mission: progress.progress().map(MissionStatus::from),
        ..hub.status(now)
    };
    first.status = status_at(&hub, Instant::now());
    drop(first);

    let start = Instant::now();
    let mut stdout = io::stdout().lock();
    let mut backoff = IdleBackoff::default();
    let mut reported_mission = None;
    while !stop.load(Ordering::Relaxed) {
        let now = Instant::now();
        let activity = hub.step(now);
        let time_s = now.duration_since(start).as_secs_f64();
        let status = status_at(&hub, now);
        let mut shared = shared.lock().unwrap_or_else(PoisonError::into_inner);
        if let Some(high) = progress.take_reached_high() {
            hub.record(Event::ReachedHigh {
                item: high.item,
                over_m: high.over_m,
            });
        }
        if status.mission != reported_mission {
            reported_mission = status.mission;
            if let Some(mission) = status.mission {
                hub.record(Event::Mission { mission });
            }
        }
        shared.status = status;
        for event in hub.take_events() {
            let record = shared.events.push(event, time_s);
            info!("event: {record:?}");
            if args.json {
                // Serializing plain data can't fail; a closed stdout can.
                let line = serde_json::to_string(&record).unwrap_or_default();
                if let Err(e) = writeln!(stdout, "{line}") {
                    warn!("stdout: {e}");
                }
            }
        }
        drop(shared);
        std::thread::sleep(backoff.next(&activity));
    }

    info!("stopping: the flight controller's link failsafe takes over");
    if let Err(e) = hub.close() {
        warn!("flight log flush failed: {e}");
    }
    Ok(())
}

/// Sets `stop` on the first SIGTERM or SIGINT and exits [`EXIT_FORCED`] on the next, at once: a
/// pilot stuck in a pass still dies on a second signal, never needing SIGKILL. One atomic swap
/// both reads and sets the flag, so two signals handled on two threads at once still count as
/// two; a check and a set in separate handlers could each find the flag unset.
fn watch_signals(stop: Arc<AtomicBool>) -> Result<(), RunError> {
    for signal in [SIGTERM, SIGINT] {
        let stop = Arc::clone(&stop);
        // SAFETY: the handler only swaps an atomic and calls `_exit`, both async-signal-safe.
        unsafe {
            signal_hook::low_level::register(signal, move || {
                if stop.swap(true, Ordering::SeqCst) {
                    signal_hook::low_level::exit(i32::from(EXIT_FORCED));
                }
            })
        }
        .map_err(RunError::Signals)?;
    }
    Ok(())
}

/// Creates the flight log at `path`, its header written.
fn flight_log(path: &PathBuf) -> Result<FlightLog, RunError> {
    let log_error = |source| RunError::Log {
        path: path.clone(),
        source,
    };
    let file = File::create(path).map_err(log_error)?;
    let header = LogHeader::now(concat!("lapwing-pilot ", env!("CARGO_PKG_VERSION")));
    let out: Box<dyn Write> = Box::new(BufWriter::new(file));
    let log = LogWriter::new(out, &header).map_err(log_error)?;
    info!(
        "logging the flight controller's messages to {}",
        path.display()
    );
    Ok(log)
}
