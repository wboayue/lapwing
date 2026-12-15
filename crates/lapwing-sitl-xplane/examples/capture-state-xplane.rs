//! Records every raw X-Plane state sample to CSV, unconverted, while you fly with X-Plane's own
//! controls: it reads only, setting no override, so X-Plane keeps the aircraft.
//!
//! The CSV is for checking the backend's frame conversion offline
//! (`cargo run --bin check_frames -- --sim xplane capture.csv`). After the samples, `wall_s`
//! is the host's clock when each arrived, seconds since the first row: against `sim_time_s` it
//! shows where X-Plane's clock ran slower or faster than the wall's. It reads only, so it can
//! also run beside a flight example (e.g. `quadplane-auto-xplane`) to capture its flight.
//!
//! Flown by hand, fly a mix of roll, pitch, yaw, translation, and climb, and sit still on the
//! ground for a few seconds (the gravity check); stop with Ctrl-C. X-Plane listens on UDP
//! 49000 by default; `--host` takes a hostname (e.g.
//! `oya.local:49000`) for X-Plane on another machine.
//!
//! ```text
//! cargo run -p lapwing-sitl-xplane --example capture-state-xplane -- --output capture.csv
//! ```

use std::fs::File;
use std::io::{BufWriter, Write};
use std::path::PathBuf;
use std::thread;
use std::time::{Duration, Instant};

use clap::Parser;
use env_logger::Builder;
use log::{info, warn};

use lapwing_sitl::ShutdownSignal;
use lapwing_sitl_xplane::capture::{write_header, write_row};
use lapwing_sitl_xplane::xplane_bridge::{
    Dataref, DatarefSource, Latest, Sub, XPlaneUdpBridge,
};
use lapwing_sitl_xplane::{DEFAULT_READY_TIMEOUT, STATE_RATE, StateDatarefs, wait_ready};

/// Gap between polls: well under X-Plane's frame time, so every frame is its own row.
const POLL_INTERVAL: Duration = Duration::from_millis(1);

/// X-Plane's timing datarefs, each a column after `wall_s`: the column's name and the
/// dataref (X-Plane 12 `Resources/plugins/DataRefs.txt` describes each). RREF sends every
/// value as a float, integers and booleans included.
const TIMING: [(&str, &str); 9] = [
    // The simulator's time step for the frame (writable with `override_timestep`).
    (
        "frame_rate_period_s",
        "sim/operation/misc/frame_rate_period",
    ),
    // The smoothed time to draw a frame: 1 / fps.
    ("framerate_period_s", "sim/time/framerate_period"),
    // The requested multiplier on real time (1: real time, 0: paused).
    ("sim_speed", "sim/time/sim_speed"),
    // The achieved multiplier, after fps limiting.
    ("sim_speed_actual", "sim/time/sim_speed_actual"),
    // The achieved multiplier, after fps limiting and the time dilation below 19 fps.
    ("sim_speed_actual_ogl", "sim/time/sim_speed_actual_ogl"),
    // The multiplier on ground speed (double-distance travel).
    ("ground_speed", "sim/time/ground_speed_flt"),
    // How close X-Plane's time matches real time (always 1 since X-Plane 9.30, by its docs).
    ("time_ratio", "sim/operation/misc/time_ratio"),
    // Whether a plugin overrides the time step (0/1).
    (
        "override_timestep",
        "sim/operation/override/override_timestep",
    ),
    // Seconds since the flight was last reset: a second simulator clock.
    ("flight_time_s", "sim/time/total_flight_time_sec"),
];

/// How long to wait for the timing datarefs after the state's, resubscribing meanwhile.
const TIMING_TIMEOUT: Duration = Duration::from_secs(3);

/// How often to resubscribe while a timing dataref has no value: X-Plane drops `RREF`s that
/// arrive in a burst.
const RESUBSCRIBE_INTERVAL: Duration = Duration::from_millis(250);

/// Raw X-Plane state capture, flown with X-Plane's own controls.
#[derive(Parser)]
struct Args {
    /// X-Plane's UDP address (`host:port`).
    #[arg(long, default_value = "127.0.0.1:49000")]
    host: String,
    /// CSV file to write.
    #[arg(long, default_value = "xplane-capture.csv")]
    output: PathBuf,
}

fn main() {
    Builder::from_default_env().format_timestamp_millis().init();
    let args = Args::parse();

    let mut bridge = XPlaneUdpBridge::connect(&args.host).expect("failed to open the socket");
    let datarefs = StateDatarefs::subscribe(&mut bridge).expect("failed to subscribe");
    let timing = TIMING.map(|(_, path)| {
        let dataref = Dataref::<f32>::new(path).expect("valid dataref path");
        bridge
            .subscribe(&dataref, STATE_RATE)
            .expect("failed to subscribe")
    });
    let mut latest = Latest::default();
    wait_ready(&mut bridge, &datarefs, &mut latest, DEFAULT_READY_TIMEOUT)
        .expect("X-Plane not ready");
    wait_for_timing(&mut bridge, &timing, &mut latest);

    let mut out = BufWriter::new(File::create(&args.output).expect("failed to create the CSV"));
    let columns: Vec<&str> = ["wall_s"]
        .into_iter()
        .chain(TIMING.iter().map(|(name, _)| *name))
        .collect();
    write_header(&mut out, &columns).expect("failed to write the header");
    info!("Capturing to {}; Ctrl-C to stop", args.output.display());

    let shutdown = ShutdownSignal::install().expect("failed to install Ctrl-C handler");
    let mut rows = 0usize;
    let mut first_row: Option<Instant> = None;
    while !shutdown.is_set() {
        match bridge.poll() {
            Ok(Some(frame)) => {
                latest.apply(&frame);
                if let Some(sample) = datarefs.sample(&latest) {
                    let wall_s = first_row.get_or_insert_with(Instant::now).elapsed();
                    let extra: Vec<f32> = [wall_s.as_secs_f32()]
                        .into_iter()
                        .chain(timing.iter().map(|&sub| timing_value(&latest, sub)))
                        .collect();
                    write_row(&mut out, &sample, &extra).expect("failed to write a row");
                    rows += 1;
                }
            }
            Ok(None) => thread::sleep(POLL_INTERVAL),
            Err(e) => warn!("X-Plane receive failed: {e}"),
        }
    }
    out.flush().expect("failed to flush the CSV");
    info!("{rows} samples written; {:?}", bridge.stats());
}

/// Polls until every timing dataref has a value, resubscribing every 250 ms, for up to
/// [`TIMING_TIMEOUT`]; warns about the ones still missing (their columns read NaN).
fn wait_for_timing(bridge: &mut XPlaneUdpBridge, timing: &[Sub<f32>], latest: &mut Latest) {
    let start = Instant::now();
    let mut resubscribed = start;
    loop {
        while let Some(frame) = bridge.poll().expect("X-Plane receive failed") {
            latest.apply(&frame);
        }
        let missing: Vec<&str> = TIMING
            .iter()
            .zip(timing)
            .filter(|(_, sub)| latest.get(**sub).is_none())
            .map(|((name, _), _)| *name)
            .collect();
        if missing.is_empty() {
            return;
        }
        let now = Instant::now();
        if now.duration_since(start) >= TIMING_TIMEOUT {
            warn!("No value from X-Plane for {missing:?}; their columns read NaN");
            return;
        }
        if now.duration_since(resubscribed) >= RESUBSCRIBE_INTERVAL {
            bridge.resubscribe().expect("failed to resubscribe");
            resubscribed = now;
        }
        thread::sleep(POLL_INTERVAL);
    }
}

/// The newest value of a timing dataref, or NaN if none has arrived.
fn timing_value(latest: &Latest, sub: Sub<f32>) -> f32 {
    latest.get(sub).map_or(f32::NAN, |(value, _)| value)
}
