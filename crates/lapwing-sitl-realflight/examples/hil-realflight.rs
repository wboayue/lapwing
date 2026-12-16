//! Hardware in the loop: the ARK FPV's firmware (built with `hil`) flies a QuadCopterX in
//! RealFlight. This host reads RealFlight's true state through the synthesized sensors
//! (`SensorModel`), sends each tick's readings to the board over its USB port, and applies the
//! motor commands the board answers with (`lapwing_link::hil`). The board runs its own flight
//! loop, estimator, and failsafes on them, as it would in the air.
//!
//! The host also stands in for the board on the companion's UDP link: it binds the flight
//! controller's address (`--link-bind`) and relays every other message between the board and
//! the companion at `--link-peer`, so `just pilot` with QGC, or `link_pilot`, flies the board
//! unchanged. A companion's stray `Uplink::Sensors` is dropped.
//!
//! The board steps once per frame, on the frame's `dt`. The host sends the next frame once the
//! board has answered the last, no faster than 250 Hz, the board's own rate (`HilPacer`): a
//! RealFlight that keeps up runs the board at its real rate, a slower one runs it slower. A
//! frame whose answer doesn't come within 100 ms (lost, or the board restarting) is followed by
//! a new one, never sent again. Each frame's `dt` follows RealFlight's physics clock, as the
//! SITL examples' ticks do (`SimClock`).
//!
//! `--record <csv>` writes a row per answered tick: the board's `Downlink::Record` (sitl's
//! `CopterColumns`) beside the true state of the frame it answered (`EstimationColumns` through
//! an `EstimationFeed`). The board's estimator health isn't in its record, so the `est_*_ok`
//! columns read NaN (#883). Beside it, `<stem>.summary.json` gives the frames sent and
//! answered, stale answers, resends, the answered rate, and the round trip (send to answer)
//! percentiles, in ms; the log prints the same at exit.
//!
//! ```text
//! just fw-flash hil
//! cargo run -p lapwing-sitl-realflight --example hil-realflight -- --board /dev/cu.usbmodem2101 --record hil.csv
//! cargo run --bin link_pilot   # in a second terminal: the scripted flight, through the relay
//! ```
//!
//! `--bench` flies a vehicle at rest instead of RealFlight: the link and the board's timing
//! alone, such as the round trip, with no simulator running.
//!
//! Ctrl-C stops it (RealFlight gets its RC back). Reflash the default firmware after
//! (`just fw-flash`): a `hil` board never flies its own sensors.

use std::cell::Cell;
use std::rc::Rc;
use std::time::{Duration, Instant};

use clap::Parser;
use env_logger::Builder;
use log::{debug, info, warn};
use serde_json::json;

use lapwing::estimation::synthetic::{SensorModel, SensorModelConfig};
use lapwing::testing::NullVehicle;
use lapwing::{StateSource, TelemetryPublisher, Vehicle, VehicleState};
use lapwing_link::hil::{HilPacer, HilPlant, Pace};
use lapwing_link::serial::SerialLink;
use lapwing_link::udp::{DEFAULT_BRIDGE_ADDR, DEFAULT_FC_ADDR, UdpLink};
use lapwing_link::{Downlink, MAX_FRAME_LEN, RecvMessage, SendMessage, Uplink};
use lapwing_sitl::ShutdownSignal;
use lapwing_sitl::estimation::EstimationFeed;
use lapwing_sitl::recorder::{CopterColumns, CsvRecorder, RunMeta, SimTimeColumns};
use lapwing_sitl::runner::SimClock;
use lapwing_sitl::sidecar;
use lapwing_sitl_realflight::realflight_bridge::RealFlightRemoteBridge;
use lapwing_sitl_realflight::{
    REMOTE_IO_TIMEOUT, RealFlightConfiguration, RealFlightVehicle, airframes,
};

/// Longest an idle pass waits for the board before checking the companion and the pacer again.
const IDLE_WAIT: Duration = Duration::from_millis(1);
/// Connect timeout for the RealFlight proxy; a reconnect attempt blocks its tick.
const CONNECT_TIMEOUT: Duration = Duration::from_millis(250);
/// The board's tick: frames go no faster than this.
const PERIOD: Duration = Duration::from_millis(4);
/// How long a frame waits for its answer before a new one follows: 25 ticks, past RealFlight's
/// slowest measured exchange (17 ms p99, #438) and a USB hiccup, short of the board's link
/// failsafe (1 s).
const ANSWER_TIMEOUT: Duration = Duration::from_millis(100);

/// The ARK FPV's `hil` firmware flying a QuadCopterX in RealFlight.
#[derive(Parser)]
struct Args {
    /// RealFlight host to connect to (`host:port`).
    #[arg(long, default_value = "10.211.55.3:8080")]
    host: String,
    /// The board's USB serial port (`/dev/cu.usbmodem*` on macOS, `/dev/ttyACM0` on Linux).
    #[arg(long)]
    board: String,
    /// The port's baud rate; USB-CDC ignores it.
    #[arg(long, default_value_t = 921_600)]
    baud: u32,
    /// Local address the companion's link reaches the board at.
    #[arg(long, default_value = DEFAULT_FC_ADDR)]
    link_bind: String,
    /// The companion's link address.
    #[arg(long, default_value = DEFAULT_BRIDGE_ADDR)]
    link_peer: String,
    /// Write each answered tick (the board's record beside the truth) to this CSV.
    #[arg(long)]
    record: Option<String>,
    /// Fly a vehicle at rest instead of RealFlight (no `--host`): the link and the board's
    /// timing alone, e.g. the round trip.
    #[arg(long)]
    bench: bool,
}

/// What the run counted, for the summary.
#[derive(Debug, Default)]
struct Counts {
    answered: u64,
    stale_answers: u64,
    records: u64,
    relayed_down: u64,
    relayed_up: u64,
    stray_sensors: u64,
    send_errors: u64,
    /// Send-to-answer round trips, in ms.
    round_trips_ms: Vec<f64>,
}

fn main() {
    Builder::from_default_env().format_timestamp_millis().init();
    let args = Args::parse();
    if args.bench {
        info!("bench: a vehicle at rest, no RealFlight");
        fly(&args, HilPlant::new(NullVehicle::new(), sensors()), |_| {
            None
        });
        return;
    }

    let airframe = airframes::quadcopter_x();
    let host = args.host.clone();
    let connect =
        move || RealFlightRemoteBridge::with_timeouts(&host, CONNECT_TIMEOUT, REMOTE_IO_TIMEOUT);
    let mut vehicle = RealFlightVehicle::new(RealFlightConfiguration::from_airframe(
        &airframe,
        connect().expect("Failed to create bridge"),
    ))
    .with_reconnect(connect);
    // Primed as `FlightLoop::prime` primes a vehicle: one exchange, so the first frame carries a
    // state RealFlight reported, not the unread one (its position NaN).
    vehicle.state(Duration::ZERO);
    fly(&args, HilPlant::new(vehicle, sensors()), |vehicle| {
        vehicle.sim_time_s()
    });
}

/// The SITL examples' readings, GNSS included; the board's estimator is told their barometer
/// noise.
fn sensors() -> SensorModel {
    SensorModel::new(SensorModelConfig::default())
}

/// Runs the host until Ctrl-C: `plant`'s frames to the board and its answers back, the
/// companion's messages relayed. `sim_time_s` reads the simulator's physics clock, `None`
/// without one.
fn fly<V: Vehicle>(args: &Args, mut plant: HilPlant<V>, sim_time_s: impl Fn(&V) -> Option<f32>) {
    let (mut board_rx, mut board_tx) = SerialLink::open(&args.board, args.baud)
        .expect("failed to open the board's port")
        .into_halves();
    let (mut pilot_rx, mut pilot_tx) = UdpLink::bind(&args.link_bind, &args.link_peer)
        .expect("failed to open the companion's link socket")
        .into_halves();

    // Each row: the board's record, the truth of the frame it answered, RealFlight's time then.
    let feed = EstimationFeed::new();
    let row_sim_time_s = Rc::new(Cell::new(f32::NAN));
    let columns = SimTimeColumns::new(feed.columns(CopterColumns), {
        let row_sim_time_s = Rc::clone(&row_sim_time_s);
        move || row_sim_time_s.get()
    });
    let mut recorder = CsvRecorder::create(args.record.as_deref(), columns)
        .expect("failed to create the record CSV");
    RunMeta::new(
        env!("CARGO_BIN_NAME"),
        "quadcopter_x",
        std::env::args().skip(1),
    )
    .write_beside(args.record.as_deref());

    let shutdown = ShutdownSignal::install().expect("failed to install Ctrl-C handler");
    let mut pacer = HilPacer::new(PERIOD, ANSWER_TIMEOUT);
    let mut sim_clock = SimClock::new();
    let mut counts = Counts::default();
    let mut buf = [0u8; MAX_FRAME_LEN];
    let mut out = [0u8; MAX_FRAME_LEN];
    // When the frame awaiting its answer went.
    let mut sent_at = Instant::now();
    // The truth of the frame the board just answered, and RealFlight's time then, for its record.
    let mut answered_truth: Option<(VehicleState, f32)> = None;
    let start = Instant::now();
    info!(
        "HIL: board on {}, companion link {} -> {}",
        args.board, args.link_bind, args.link_peer
    );

    while !shutdown.is_set() {
        let mut busy = false;

        // The board: its answer flies the vehicle; its record is written beside the truth it
        // answered; everything but the answer goes on to the companion.
        loop {
            let message = match board_rx.recv_message::<Downlink>(&mut buf) {
                Ok(Some(message)) => message,
                Ok(None) => break,
                Err(error) => {
                    warn!("board link: {error:?}");
                    break;
                }
            };
            busy = true;
            match message {
                Downlink::Actuators(answer) => {
                    if plant.actuate(&answer) {
                        pacer.answered();
                        counts.answered += 1;
                        counts
                            .round_trips_ms
                            .push(sent_at.elapsed().as_secs_f64() * 1e3);
                        let now_s = sim_time_s(plant.vehicle()).unwrap_or(f32::NAN);
                        answered_truth = Some((plant.truth().clone(), now_s));
                    } else {
                        counts.stale_answers += 1;
                        answered_truth = None;
                    }
                }
                Downlink::Record(record) => {
                    // A record follows its tick's answer; with no answer before it (lost, or
                    // stale), there's no truth to set beside it.
                    if let Some((truth, sim_time_s)) = answered_truth.take() {
                        feed.set(&truth, &record.state, None);
                        row_sim_time_s.set(sim_time_s);
                        recorder.publish(&record.telemetry());
                        counts.records += 1;
                    }
                    relay(
                        &mut pilot_tx,
                        &Downlink::Record(record),
                        &mut out,
                        &mut counts,
                    );
                    counts.relayed_down += 1;
                }
                other => {
                    relay(&mut pilot_tx, &other, &mut out, &mut counts);
                    counts.relayed_down += 1;
                }
            }
        }

        // The companion: everything but sensor frames goes on to the board.
        loop {
            let message = match pilot_rx.recv_message::<Uplink>(&mut buf) {
                Ok(Some(message)) => message,
                Ok(None) => break,
                Err(error) => {
                    debug!("companion link: {error:?}");
                    break;
                }
            };
            busy = true;
            if let Uplink::Sensors(_) = message {
                counts.stray_sensors += 1;
                continue;
            }
            relay(&mut board_tx, &message, &mut out, &mut counts);
            counts.relayed_up += 1;
        }

        // The next frame, when it's due.
        let pace = pacer.poll(start.elapsed());
        if pace != Pace::Wait {
            if pace == Pace::Resend {
                debug!("no answer in {ANSWER_TIMEOUT:?}: a new frame");
            }
            // The loop's own time: a tick per frame sent before this one.
            let loop_time_s = f64::from(pacer.sent() - 1) * PERIOD.as_secs_f64();
            sim_clock.observe(sim_time_s(plant.vehicle()), loop_time_s);
            let dt = PERIOD.mul_f64(f64::from(sim_clock.ratio()));
            let frame = plant.read(dt);
            relay(
                &mut board_tx,
                &Uplink::Sensors(frame),
                &mut out,
                &mut counts,
            );
            sent_at = Instant::now();
            busy = true;
        }

        // Idle until the board sends something, up to `IDLE_WAIT`: woken by its answer at once,
        // without a busy core taken from the simulator beside it.
        if !busy {
            board_rx.wait(IDLE_WAIT);
        }
    }

    let summary = summary(&counts, &pacer, start.elapsed());
    info!("HIL summary: {summary}");
    if let Err(error) = sidecar::write_json(args.record.as_deref(), "summary.json", &summary) {
        warn!("summary not written: {error}");
    }
}

/// Encodes and sends `message`, counting a failure: a full queue or a lost port drops it.
fn relay<T: SendMessage, M: lapwing_link::Message>(
    tx: &mut T,
    message: &M,
    out: &mut [u8],
    counts: &mut Counts,
) {
    if tx.send_message(message, out).is_err() {
        counts.send_errors += 1;
    }
}

/// The run's figures as JSON.
fn summary(counts: &Counts, pacer: &HilPacer, elapsed: Duration) -> serde_json::Value {
    let mut round_trips_ms = counts.round_trips_ms.clone();
    round_trips_ms.sort_by(f64::total_cmp);
    let percentile = |p: f64| -> Option<f64> {
        let last = round_trips_ms.len().checked_sub(1)?;
        let index = (p * last as f64).round() as usize;
        round_trips_ms.get(index).map(|ms| (ms * 1e3).round() / 1e3)
    };
    let elapsed_s = elapsed.as_secs_f64();
    json!({
        "elapsed_s": (elapsed_s * 10.0).round() / 10.0,
        "frames_sent": pacer.sent(),
        "resends": pacer.resends(),
        "answered": counts.answered,
        "stale_answers": counts.stale_answers,
        "answered_hz": (counts.answered as f64 / elapsed_s * 10.0).round() / 10.0,
        "records": counts.records,
        "relayed_down": counts.relayed_down,
        "relayed_up": counts.relayed_up,
        "stray_sensors": counts.stray_sensors,
        "send_errors": counts.send_errors,
        "round_trip_ms": {
            "p50": percentile(0.5),
            "p99": percentile(0.99),
            "max": percentile(1.0),
        },
    })
}
