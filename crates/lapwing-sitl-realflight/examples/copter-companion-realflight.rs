//! Flies a quadcopter in RealFlight from the native link (`lapwing-link`, UDP), as a
//! companion computer would: the link's commands fly it, and a failsafe holds position when the
//! link goes quiet (or finishes a land it was flying), lands if it stays quiet (`FS_LAND_AFTER`),
//! disarms a quad on the ground (`FS_GND_DISARM`), and hands control back once the link has been
//! back for a second.
//!
//! The commander is `FailsafeCommander<LinkCommander, HoldCommander>`: the link arms and
//! disarms (`Control::Arm`) and says what to fly (`Control::Command`); a hold never arms. An
//! `EstimatorFailsafe` around it arms only once the state flown on is trusted, lands a
//! waypoint that loses its position, and descends a flight that loses its height; a
//! `CrashDisarm` around that disarms a copter that stays far off its attitude setpoint, leaning
//! and still, for 2 s (upside down after a crash), or tips while lifting off
//! (`LiftoffGuard`), and holds it disarmed until the link asks to
//! arm again after 1 s without a request. Params
//! and telemetry go over the same link. The link binds `--link-bind` and talks to the companion
//! at `--link-peer` (the bridge's localhost ports by default). Drive it with
//! `lapwing-tools`' `link_pilot`, which plays the companion: stop the pilot mid-flight
//! and the quad holds. The RealFlight host defaults to `10.211.55.3:8080`; override it with
//! `--host`.
//!
//! The link also starts and stops an autotune (`Uplink::Autotune`, from the bridge's
//! `MAV_CMD_DO_AUTOTUNE_ENABLE` or `link_pilot --autotune`): the copter design search, flown
//! from an `AutotuneHold` where the quad was, since a ground station's sticks hold no height.
//! The roll or pitch stick takes over and reverts the run; a disarm before completion, a lost
//! link (the link failsafe's hold flies, and lands if the link stays lost), and the estimator failsafe's land or descend, which
//! judges the hold, revert it too. On completion the tuned gains fly and print for pasting
//! into the airframe; a stop afterwards, in the air or landed, puts the start gains back. Each
//! step goes down the link as an `AutotuneReport`.
//!
//! `--record <csv>` writes every tick's telemetry (sitl's `CopterColumns` and `EstimationColumns`).
//!
//! An estimator runs beside the flight on sensor readings synthesized from RealFlight's true
//! state, GNSS included, and the record has both states
//! (`lapwing_sitl::estimation::EstimationColumns`). `--estimator` picks the one to fly on:
//! the truth (the default), the reference filter's estimate, or the board estimator's
//! (`fusion-nav`), as a board would. Each trusts the tilt once it has aligned from 2 s at rest:
//! the log says `estimator ready`. An arm before then is refused (QGC reports it failed) and the
//! link's request dropped, so the next one counts. fusion-nav fuses the GNSS, so its estimate
//! flies waypoints and holds position. The reference filter has no horizontal position: QGC
//! shows the altitude and the landed state but no place on the map, a waypoint to a position
//! lands, and a hold keeps the height while the quad drifts with the wind. On the in-repo
//! simulator an autotune on the reference filter's estimate fails at the roll angle stage, which
//! ends the run on the gains it last kept (#715).
//!
//! The link also answers diagnostics requests between ticks (`lapwing_sitl::diagnostics`,
//! `fc_diag` through the bridge): a health report with the loop's timing, each sensor's row,
//! the estimate's health, the arm blockers, and the link's counters; no crash report; and a
//! reboot unsupported. GNSS is a sensor the vehicle is built with, so its row counts toward
//! `fc_diag health`'s verdict. `--gnss-loss-at-s <s>` makes the receiver lose its fix that long
//! after the start, for good (`GnssFaultKind::NoFix`): the row reads unhealthy from its next
//! solution (`fc_diag health` exits 1), and fusion-nav's position goes untrusted, which lands a
//! waypoint flown on it. `--gnss-fault` picks another fault from then on: `stuck` repeats the
//! last solution (fusion-nav drops the repeats, and the position goes untrusted as on a lost
//! fix), `jump` moves every solution 50 m east (the gate rejects them, and the position goes
//! untrusted after `gnss_rejection_timeout_s`, 2 s). Either keeps the GNSS row healthy: the
//! receiver reports a good fix (#812).
//!
//! `--drop-baro-after-s <s>` stops the barometer readings that long after arming, so a flight on
//! an estimate (`--estimator complementary`) loses its height in the air: the estimator failsafe
//! descends on the climb rate, cutting the thrust to read the ground, and disarms on it (#736).
//!
//! ```text
//! cargo run -p lapwing-sitl-realflight --example copter-companion-realflight
//! cargo run --bin link_pilot   # in a second terminal
//! cargo run -p lapwing-sitl-realflight --example copter-companion-realflight -- --estimator complementary --record flight.csv
//! cargo run -p lapwing-sitl-realflight --example copter-companion-realflight -- --estimator fusion-nav --gnss-loss-at-s 60
//! cargo run -p lapwing-sitl-realflight --example copter-companion-realflight -- --estimator fusion-nav --gnss-loss-at-s 60 --gnss-fault stuck
//! ```

use std::cell::Cell;
use std::rc::Rc;
use std::time::Duration;

use clap::{Parser, ValueEnum};
use env_logger::Builder;
use log::{debug, info, warn};

use lapwing::commanders::{
    AutotuneHold, AutotuneHoldConfig, CrashCheckConfig, CrashDisarm, EstimatorFailsafe,
    EstimatorFailsafeConfig, FailsafeCommander, FailsafeConfig, HoldCommander,
};
use lapwing::estimation::complementary::ComplementaryFilter;
use lapwing::estimation::synthetic::{
    GnssFault, GnssFaultKind, GnssFaults, SensorModel, SensorModelConfig,
};
use lapwing::estimation::{
    Estimator, EstimatorHealth, SensorConfig, SensorFrame, SensorStats, SensorStatsConfig,
};
use lapwing::guidance::copter::CopterGuidance;
use lapwing::stabilizers::copter::CopterStabilizer;
use lapwing::tuning::autotune::{Autotune, Envelope, StagePlan};
use lapwing::{
    Commander, Configurable, FailsafeState, FlightLoop, FlyOn, Guidance, Sensed, Vec3, VehicleState,
};
use lapwing_link::autotune::{self, AutotuneProgress};
use lapwing_link::diagnostics::LinkHealth;
use lapwing_link::fc::{FcLink, FcLinkConfig};
use lapwing_link::publisher::LinkPublisherConfig;
use lapwing_link::udp::{DEFAULT_BRIDGE_ADDR, DEFAULT_FC_ADDR, UdpLink};
use lapwing_sitl::autotune::{HostTiming, log_event};
use lapwing_sitl::diagnostics::{self, HostHealth};
use lapwing_sitl::estimation::{EstimatorChoice, RecordedSensed};
use lapwing_sitl::recorder::{CopterColumns, CsvRecorder, RunMeta, SimTimeColumns};
use lapwing_sitl::{RealTimeRunner, ShutdownSignal};
use lapwing_sitl_realflight::realflight_bridge::RealFlightRemoteBridge;
use lapwing_sitl_realflight::{
    REMOTE_IO_TIMEOUT, RealFlightConfiguration, RealFlightVehicle, airframes,
};

/// Connect timeout for the RealFlight proxy; a reconnect attempt blocks its tick.
const CONNECT_TIMEOUT: Duration = Duration::from_millis(250);

/// Loop rate, in Hz, and its tick, in s.
const LOOP_HZ: f64 = 250.0;
const LOOP_DT_S: f32 = (1.0 / LOOP_HZ) as f32;

/// The example that tunes, heading the printed gains.
const SOURCE: &str = "copter-companion-realflight";

/// Quadcopter flight in RealFlight from the native link, holding when the link goes quiet.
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
    /// The companion's link address.
    #[arg(long, default_value = DEFAULT_BRIDGE_ADDR)]
    link_peer: String,
    /// Send a full telemetry record (`Downlink::Record`) every this many ms, for a companion's
    /// flight log (`link_pilot --log`); none without it.
    #[arg(long)]
    record_interval_ms: Option<u64>,
    /// State to fly on.
    #[arg(long, value_enum, default_value_t = EstimatorKind::Truth)]
    estimator: EstimatorKind,
    /// Write every tick's telemetry to this CSV (sitl's `CopterColumns` and `EstimationColumns`).
    #[arg(long)]
    record: Option<String>,
    /// Stop the barometer this many seconds after arming, so the estimate loses its height in
    /// the air (needs an `--estimator` other than `truth`).
    #[arg(long)]
    drop_baro_after_s: Option<f32>,
    /// Lose the GNSS fix this many seconds after the start, for the rest of the run (the fault
    /// `--gnss-fault` names).
    #[arg(long)]
    gnss_loss_at_s: Option<f32>,
    /// What the receiver does from `--gnss-loss-at-s` on.
    #[arg(long, value_enum, default_value_t = GnssFaultArg::NoFix, requires = "gnss_loss_at_s")]
    gnss_fault: GnssFaultArg,
}

/// `--gnss-fault`: how the receiver fails.
#[derive(Clone, Copy, ValueEnum)]
enum GnssFaultArg {
    /// Reports no fix.
    NoFix,
    /// Repeats its last solution, as a receiver stuck on it.
    Stuck,
    /// Reports every solution 50 m east of the truth.
    Jump,
}

impl From<GnssFaultArg> for GnssFaultKind {
    fn from(fault: GnssFaultArg) -> Self {
        match fault {
            GnssFaultArg::NoFix => GnssFaultKind::NoFix,
            GnssFaultArg::Stuck => GnssFaultKind::Stuck,
            GnssFaultArg::Jump => GnssFaultKind::Jump {
                offset_ned_m: Vec3::new(0.0, 50.0, 0.0),
            },
        }
    }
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

/// An estimator whose barometer readings stop once `dropped` is set: a lost height in flight,
/// for `--drop-baro-after-s`.
struct BaroDrop<E> {
    inner: E,
    dropped: Rc<Cell<bool>>,
}

impl<E: Estimator> Estimator for BaroDrop<E> {
    fn estimate(&mut self, dt: Duration, frame: &SensorFrame) -> VehicleState {
        let mut frame = *frame;
        if self.dropped.get() {
            frame.baro = None;
        }
        self.inner.estimate(dt, &frame)
    }

    fn health(&self) -> EstimatorHealth {
        self.inner.health()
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

/// The default synthesized sensors, the receiver failing as `fault` from `gnss_loss_at` on.
fn sensors(gnss_loss_at: Option<Duration>, fault: GnssFaultKind) -> SensorModelConfig {
    let mut sensors = SensorModelConfig::default();
    if let (Some(start), Some(gnss)) = (gnss_loss_at, sensors.gnss.as_mut()) {
        gnss.faults = GnssFaults::NONE.with(GnssFault {
            start,
            end: Duration::MAX,
            kind: fault,
        });
    }
    sensors.validate().expect("valid sensor config");
    sensors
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
    if args.drop_baro_after_s.is_some() && matches!(args.estimator, EstimatorKind::Truth) {
        eprintln!("--drop-baro-after-s needs --estimator complementary or fusion-nav");
        std::process::exit(2);
    }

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

    let sensors = sensors(gnss_loss_at, args.gnss_fault.into());
    // Sensor readings synthesized from the true state feed an estimator; the loop flies on the
    // state `--estimator` picks.
    let baro_dropped = Rc::new(Cell::new(false));
    let estimator = BaroDrop {
        inner: args.estimator.estimator(&sensors),
        dropped: Rc::clone(&baro_dropped),
    };
    // Built with a receiver: its row counts toward the health verdict.
    let mut expected_sensors = SensorStatsConfig::default();
    expected_sensors.gnss = SensorConfig {
        enabled: true,
        ..expected_sensors.gnss
    };
    let sensor_stats = SensorStats::new(expected_sensors).expect("valid sensor stats config");
    let vehicle = RecordedSensed::new(
        Sensed::new(
            vehicle,
            SensorModel::new(sensors),
            estimator,
            args.estimator.into(),
        )
        .with_sensor_stats(sensor_stats),
    );

    // Waypoint commands from the link become attitude setpoints here.
    let guidance = CopterGuidance::new(airframe.guidance);
    let stabilizer = CopterStabilizer::new(airframe.stabilizer);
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

    // Hold position after 1 s without a message; hand back after 1 s of messages. Around
    // it, the hold an autotune flies from, which tells the estimator failsafe what it flies.
    let failsafe = FailsafeCommander::new(
        link_commander,
        HoldCommander::default(),
        FailsafeConfig::default(),
    )
    .expect("valid failsafe config");
    // Arms only on a trusted estimate, and lands a waypoint that loses its position.
    let guarded = EstimatorFailsafe::new(failsafe, EstimatorFailsafeConfig::default())
        .expect("valid estimator failsafe config");
    // Disarms a crashed copter, whoever flies it.
    let checked =
        CrashDisarm::new(guarded, CrashCheckConfig::default()).expect("valid crash check config");
    let commander =
        AutotuneHold::new(checked, AutotuneHoldConfig::default()).expect("valid hold config");

    // Each row ends in RealFlight's physics time (`sim_time_s`), which the loop's `dt`s follow.
    let sim_time = vehicle.sensed().vehicle().sim_time();
    let columns = SimTimeColumns::new(vehicle.columns(CopterColumns), move || sim_time.seconds());
    let recorder = CsvRecorder::create(args.record.as_deref(), columns)
        .expect("failed to create the record CSV");
    let telemetry = (link, recorder);
    let mut flight_loop =
        FlightLoop::new(commander, vehicle, guidance, stabilizer, mixer, telemetry);
    poller.snapshot_defaults(&flight_loop);
    // Autotune runs here: lend its probes their buffer.
    flight_loop.lend_probe_buffer(Box::leak(Box::default()));

    // What flew, beside the recording (`<stem>.meta.json`).
    RunMeta::new(
        env!("CARGO_BIN_NAME"),
        args.airframe.name(),
        std::env::args().skip(1),
    )
    .write_beside(args.record.as_deref());

    // Ctrl-C stops the loop cleanly (RealFlightVehicle re-enables RC control on drop).
    let shutdown = ShutdownSignal::install().expect("failed to install Ctrl-C handler");

    let plan = StagePlan::copter_design_search();
    let mut tune = Autotune::new(&plan, Envelope::default()).expect("valid autotune plan");

    // The failsafe state last logged, and whether its fallback was landing.
    let mut failsafe = (None, false);
    let mut timing = HostTiming::default();
    let runner = RealTimeRunner::new(LOOP_HZ).expect("valid loop frequency");
    let mut estimator_ready = false;
    let mut estimate_lost = (false, false);
    let mut held_disarmed = false;
    let mut crashed = false;
    let mut armed_s = 0.0_f32;
    let stats = runner.run_on_sim_clock(
        &mut flight_loop,
        &shutdown,
        |flight_loop| flight_loop.vehicle().sensed().vehicle().sim_time_s(),
        |flight_loop, stats| {
            if flight_loop.armed() {
                armed_s += LOOP_DT_S;
            }
            if let Some(after_s) = args.drop_baro_after_s
                && armed_s >= after_s
                && !baro_dropped.get()
            {
                baro_dropped.set(true);
                warn!("barometer dropped {after_s} s after arming: the estimate has no height");
            }
            let health = flight_loop.vehicle().sensed().health();
            let setpoint = flight_loop.limited_setpoint();
            let landed = flight_loop.guidance().landed();
            let touched_down = flight_loop.guidance().touched_down();
            let wing_may_carry = flight_loop.guidance().wing_may_carry();
            // Before the link is polled below, as `update` requires.
            let holds_disarmed = flight_loop.commander_mut().inner_mut().update(
                setpoint,
                landed,
                touched_down,
                wing_may_carry,
                health,
            );
            if flight_loop.commander().crashed() && !crashed {
                warn!("crash check: disarmed");
            }
            crashed = flight_loop.commander().crashed();
            if !estimator_ready && flight_loop.vehicle().sensed().estimator().health().tilt {
                estimator_ready = true;
                info!("estimator ready: tilt trusted");
            }
            if holds_disarmed && !held_disarmed {
                info!(
                    "held disarmed (arm refused on an untrusted estimate, landed, or crashed): \
                     arm again (after a land or a crash, once no request has come for 1 s)"
                );
            }
            held_disarmed = holds_disarmed;
            let guard = flight_loop.commander().inner().inner();
            let reaction = (guard.is_landing(), guard.is_descending());
            if reaction != estimate_lost {
                estimate_lost = reaction;
                match reaction {
                    (true, _) => warn!("position lost on a waypoint: landing"),
                    (_, true) => warn!("descending without a height, on the climb rate"),
                    _ => {}
                }
            }
            match poller.poll(flight_loop) {
                Ok(stats) if stats.decode_errors > 0 || stats.dropped > 0 => {
                    debug!("link: {stats:?}");
                }
                Ok(_) => {}
                Err(e) => warn!("link receive failed: {e}"),
            }

            // Diagnostics: a health report only when asked.
            let received = poller.received();
            let served = diagnostics::serve(&mut poller, || {
                let sensed = flight_loop.vehicle().sensed();
                let publisher = &flight_loop.telemetry().0;
                HostHealth {
                    stats: *stats,
                    period: runner.period(),
                    sensors: sensed.sensor_stats().report(),
                    estimator: sensed.health(),
                    arm_blockers: flight_loop.commander().inner().arm_blockers(),
                    link: LinkHealth::new(
                        received,
                        publisher.frames_sent(),
                        publisher.send_errors(),
                    ),
                }
                .report()
            });
            if served.dropped > 0 {
                warn!("diagnostics: reply queue full, dropped {}", served.dropped);
            }

            // The autotune: the host's timing in, the link's requests, the pilot's override, then
            // a step of the run, each reported down the link.
            timing.update(stats, &mut tune);
            tune.set_state_stale(flight_loop.vehicle().sensed().vehicle().state_is_stale());
            let served = autotune::serve(&mut poller, &mut tune, flight_loop, LOOP_DT_S);
            match served.answer {
                Some(AutotuneProgress::Started) => info!("autotune: started from the link"),
                Some(AutotuneProgress::Refused(e)) => warn!("autotune: can't start: {e}"),
                Some(AutotuneProgress::Reverted) => info!("autotune: stopped; start gains back"),
                _ => {}
            }
            if let Some(event) = served.event {
                log_event(&event, flight_loop.stabilizer().config(), SOURCE);
            }
            if served.dropped > 0 {
                warn!("autotune: report queue full, dropped {}", served.dropped);
            }

            // Log each handover and the hold turning into a land (lifecycle events), not every
            // tick.
            let state = flight_loop.commander().failsafe();
            let landing = state != Some(FailsafeState::Primary)
                && flight_loop
                    .commander()
                    .inner()
                    .inner()
                    .inner()
                    .fallback()
                    .is_landing();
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
