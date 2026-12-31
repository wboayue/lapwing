//! Autotunes a multirotor in RealFlight: climbs to the hover script's waypoint,
//! tunes roll and pitch rate, then roll and pitch angle, by design search, with yaw rate
//! searched from its start gains between the designs and the searches, lands, and disarms
//! (`StagePlan::copter_design_search`, `docs/architecture/autotune-design-search.md`). Each roll and pitch loop's
//! axis is fitted from a 3 s square wave on its rate loop (the fit logged: delay, motor lag,
//! acceleration) and its gains designed from the fit; once every loop is designed, each
//! loop's P is searched
//! by pairs of steps from its design, verified, and kept only if no worse than the design
//! (each judgment logged with its steps); a design whose own steps miss the criterion gives
//! way to the loop's start gains. On completion it logs baseline vs verify per loop and
//! prints the tuned config as an `airframes.rs` snippet. A failed stage (envelope breach, too
//! many invalid steps, a fit the design can't use) keeps the searched loops and puts back the
//! rest.
//!
//! `--rate-p-scale` starts from deliberately bad rate gains (e.g. `0.1` or `10`), to check the
//! tune recovers from them.
//!
//! `--step-test` appends step tests of roll, pitch, and yaw rate and roll and pitch angle:
//! alternating steps,
//! each one's response logged at `debug`, and a summary per loop at `info` (overshoot, rise,
//! settling, bounce-back: mean and range). `--stages none --step-test` measures the hand tune.
//! The Titan Cobra's angle steps, tested and searched, last 1 s instead of 1.5 s
//! (`Model::angle_step_window_s`); each angle stage's window is logged at startup.
//! A freeze (a tick over 50 ms after
//! the last) makes the running probe run again and excuses breaches for a second. While
//! RealFlight runs slow (`RunStats::host_slow`: under 225 Hz over 0.5 s until it regains
//! 240 Hz; it drops to about 120 Hz for stretches, #438), the running step stops and the
//! autotune waits: a step held for its ticks at half rate would tilt twice as far, and settles
//! would time out. A design stage's fit and hold run on: a slow host only lowers the design.
//! While the vehicle's state is stale (`RealFlightVehicle::state_is_stale`: an exchange failed,
//! or the link is down awaiting a reconnect), the autotune is told (`Autotune::set_state_stale`):
//! the running probe runs again, the jump when the link comes back fails nothing, and past
//! 2 s (`Envelope::max_stale_s`) the run ends `HostFault`, keeping the finished stages; the
//! landing waits for the link, and a link down for 30 s ends the run with exit status 1
//! (#309). `--drop-link SECS@AT` cuts the link for SECS seconds, AT seconds into the
//! autotune, to check that. Params and telemetry go over
//! the native link for the bridge, so QGC shows the gains change. The RealFlight host defaults to
//! `10.211.55.3:8080`; override it with `--host`.
//!
//! The run ends with exit status 1 and RC handed back when the vehicle stays inverted for 3 s
//! (in any phase: it never touches down to end the run) or RealFlight doesn't reset the aircraft
//! before arming, so unattended back-to-back runs don't wait on a crash. A `CrashDisarm` disarms
//! a copter sooner (`crash check: disarmed`): one that stays far off its attitude setpoint,
//! leaning and still, for 2 s, or that tips while lifting off. Not the eXplora, whose setpoint
//! is in the viewed frame.
//!
//! `--airframe` picks the model: `quadcopter-x` (the default), `quail-x4`, `titan-cobra`, whose lift
//! rotors fly on `TableMixer::quad_x` with its hover gains, the pusher stopped and the surfaces
//! centered, or `explora`, the eXplora tailsitter's hover side on its own mixer, its hover
//! gains and guidance flown nose up in `View::tailsitter`'s frame, where the autotune and the
//! inverted check read its tilt and rates (`Tunable::probe_frame`); the plane side isn't
//! flown. The default script hovers over the chosen model's spawn point. `--param NAME=VALUE`
//! (repeatable) sets a param before takeoff, as the link would (`STAB_GYRO_FLT=40`: the gyro
//! low-pass the eXplora flies without).
//!
//! ```text
//! cargo run -p lapwing-sitl-realflight --example copter-autotune-realflight
//! cargo run -p lapwing-sitl-realflight --example copter-autotune-realflight -- --step-test
//! cargo run -p lapwing-sitl-realflight --example copter-autotune-realflight -- --rate-p-scale 10
//! cargo run -p lapwing-sitl-realflight --example copter-autotune-realflight -- --stages none --step-test
//! cargo run -p lapwing-sitl-realflight --example copter-autotune-realflight -- --airframe titan-cobra --step-test
//! cargo run -p lapwing-sitl-realflight --example copter-autotune-realflight -- --airframe explora --stages none --step-test --param STAB_GYRO_FLT=40
//! ```

use std::process::ExitCode;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Duration;

use clap::error::ErrorKind;
use clap::{CommandFactory, Parser, ValueEnum};
use env_logger::Builder;
use log::{debug, error, info, warn};

use lapwing::commanders::{CrashCheckConfig, CrashDisarm, LiftoffGuardConfig, RouteEnd};
use lapwing::guidance::copter::CopterGuidance;
use lapwing::mixers::TableMixer;
use lapwing::nalgebra::UnitQuaternion;
use lapwing::params::Params;
use lapwing::stabilizers::copter::{CopterStabilizer, TunedLoop};
use lapwing::tuning::Tunable;
use lapwing::tuning::autotune::{
    Autotune, AutotuneEvent, AutotuneStatus, Envelope, Method, StagePlan, StepTestPlan,
};
use lapwing::view::{View, tailsitter_rotation};
use lapwing::{Commander, Configurable, FlightLoop};
use lapwing_link::fc::FcLink;
use lapwing_link::udp::{DEFAULT_BRIDGE_ADDR, DEFAULT_FC_ADDR, UdpLink};
use lapwing_sitl::autotune::results::AutotuneLog;
use lapwing_sitl::autotune::{HostTiming, ThenLand, format_brief, is_inverted, log_event};
use lapwing_sitl::cli::parse_param;
use lapwing_sitl::commanders::ScriptCommander;
use lapwing_sitl::recorder::{CopterColumns, CsvRecorder, ParamSnapshot, RunMeta, SimTimeColumns};
use lapwing_sitl::{RealTimeRunner, ShutdownSignal};
use lapwing_sitl_realflight::airframes::{self, Airframe};
use lapwing_sitl_realflight::realflight_bridge::{
    BridgeError, ControlInputs, RealFlightBridge, RealFlightRemoteBridge, SimulatorState,
};
use lapwing_sitl_realflight::{REMOTE_IO_TIMEOUT, RealFlightConfiguration, RealFlightVehicle};

/// Connect timeout for the RealFlight proxy; a reconnect attempt blocks its tick.
const CONNECT_TIMEOUT: Duration = Duration::from_millis(250);
/// The flight loop's rate.
const LOOP_HZ: f64 = 250.0;
/// The flight loop's period, in s: the supervisor's `dt`.
const LOOP_DT_S: f32 = (1.0 / LOOP_HZ) as f32;
/// How long the vehicle's state may stay stale before the run ends, exit status 1: the link
/// isn't coming back, and an unattended batch shouldn't wait on it (#309).
const STALE_EXIT: Duration = Duration::from_secs(30);
/// How long the vehicle may stay inverted (tilted past 90°) before the run ends: past a tumble
/// through inverted, well inside the 10 s an unattended batch waits on a crash (#523).
const INVERTED_EXIT: Duration = Duration::from_secs(3);
/// How often a running stage's status is logged at `debug`, in ticks (1 s).
const STATUS_EVERY_TICKS: u32 = 250;
/// The rate loops (the others are angle and heading loops); `--rate-p-scale` scales all
/// three.
const RATE_LOOPS: [TunedLoop; 3] = [
    TunedLoop::RollRate,
    TunedLoop::PitchRate,
    TunedLoop::YawRate,
];

/// Autotune of a multirotor's rate and angle loops in RealFlight.
#[derive(Parser)]
struct Args {
    /// Waypoint CSV to climb to and hover at (columns: x,y,altitude,cruise_speed); defaults to
    /// a hover over the airframe's spawn point.
    script: Option<String>,

    /// The RealFlight model.
    #[arg(long, value_enum, default_value_t = Model::QuadcopterX)]
    airframe: Model,

    /// RealFlight host to connect to (`host:port`).
    #[arg(long, default_value = "10.211.55.3:8080")]
    host: String,

    /// Scales the rate loops' P before tuning (roll, pitch, yaw), to start from bad gains.
    /// Positive.
    #[arg(long, default_value_t = 1.0, value_parser = positive)]
    rate_p_scale: f32,

    /// Which loops to tune.
    #[arg(long, value_enum, default_value_t = Stages::DesignSearch)]
    stages: Stages,

    /// After tuning, step-tests roll, pitch, and yaw rate and roll and pitch angle and logs
    /// their responses.
    #[arg(long)]
    step_test: bool,

    /// Writes every tick (body rates, angles, moments, setpoint; `CopterColumns`) to this CSV,
    /// to diagnose a run. The autotune's results go beside it as data
    /// (`<stem>.autotune.jsonl`).
    #[arg(long)]
    record: Option<String>,

    /// Cuts the RealFlight link for SECS seconds, AT seconds after the autotune starts
    /// (`SECS@AT`, e.g. `1@30`): every exchange and reconnect attempt fails as on a lost
    /// connection, to check how the run handles it (#309).
    #[arg(long, value_parser = drop_link, value_name = "SECS@AT")]
    drop_link: Option<DropLink>,

    /// Set a param before takeoff, as `NAME=VALUE` (repeatable).
    #[arg(long = "param", value_parser = parse_param)]
    params: Vec<(String, f32)>,

    /// Local address the link listens on.
    #[arg(long, default_value = DEFAULT_FC_ADDR)]
    link_bind: String,
    /// The bridge's link address.
    #[arg(long, default_value = DEFAULT_BRIDGE_ADDR)]
    link_peer: String,
}

/// `--airframe`.
#[derive(Clone, Copy, ValueEnum)]
enum Model {
    /// ArduPilot SITL_Models QuadCopterX.
    QuadcopterX,
    /// Quail X4, the maiden-hover quad.
    QuailX4,
    /// Titan Cobra VTOL: its lift rotors only.
    TitanCobra,
    /// eXplora VTOL tailsitter: its hover side, nose up.
    Explora,
}

impl Model {
    /// The model's `airframes` function, for the run metadata.
    fn name(self) -> &'static str {
        match self {
            Model::QuadcopterX => "quadcopter_x",
            Model::QuailX4 => "quail_x4",
            Model::TitanCobra => "titan_cobra",
            Model::Explora => "explora_vtol",
        }
    }

    /// The model's copter airframe: for the Cobra, its hover side on `quad_x` at its mixer
    /// config, which mixes its lift rotors as its quadplane mixer does, with its mapping; for
    /// the eXplora, its hover side on its tailsitter mixer, flown in [`Model::view`].
    fn airframe(self) -> airframes::CopterAirframe {
        match self {
            Model::QuadcopterX => airframes::quadcopter_x(),
            Model::QuailX4 => airframes::quail_x4(),
            Model::TitanCobra => {
                let cobra = airframes::titan_cobra();
                Airframe {
                    guidance: cobra.guidance.hover,
                    stabilizer: cobra.stabilizer.hover,
                    mixer: TableMixer::quad_x()
                        .with_config(cobra.mixer.config())
                        .expect("the Cobra's mixer config is valid"),
                    mapping: cobra.mapping,
                    body_rotation: cobra.body_rotation,
                }
            }
            Model::Explora => {
                let explora = airframes::explora_vtol();
                Airframe {
                    guidance: explora.guidance.hover,
                    stabilizer: explora.stabilizer.hover,
                    mixer: explora.mixer,
                    mapping: explora.mapping,
                    body_rotation: explora.body_rotation,
                }
            }
        }
    }

    /// The frame guidance and the stabilizer fly in, in the body frame: the eXplora's nose-up
    /// view (as `TailsitterGuidance` and `TailsitterStabilizer` fly its hover), else the body.
    fn view(self) -> UnitQuaternion<f32> {
        match self {
            Model::QuadcopterX | Model::QuailX4 | Model::TitanCobra => UnitQuaternion::identity(),
            Model::Explora => tailsitter_rotation(),
        }
    }

    /// The default script: a hover over the model's spawn point.
    fn hover_script(self) -> &'static str {
        match self {
            Model::QuadcopterX | Model::QuailX4 => "flights/hover.csv",
            Model::TitanCobra => "flights/cobra_hover.csv",
            Model::Explora => "flights/explora_hover.csv",
        }
    }

    /// How long the model's roll and pitch angle steps are held, in s; `None` keeps the plan's
    /// own window.
    ///
    /// The Cobra's end at 1 s. A held tilt carries it sideways, and past about 0.7 m/s it rolls
    /// into that drift, so a longer step measures the drift instead of the angle loop, which
    /// settles in 0.3 s (`docs/findings/titan-cobra-hover-roll-in.md`). ArduPilot ends its
    /// angle twitches earlier still: at three times the time to 63% of the target, about 0.5 s
    /// here (`AC_AutoTune_Multi::twitching_test_angle`).
    fn angle_step_window_s(self) -> Option<f32> {
        match self {
            Model::TitanCobra => Some(1.0),
            Model::QuadcopterX | Model::QuailX4 | Model::Explora => None,
        }
    }
}

/// `--drop-link`: when the link goes down, after the autotune starts, and for how long.
#[derive(Clone, Copy)]
struct DropLink {
    at: Duration,
    lasting: Duration,
}

impl DropLink {
    /// Whether the link is cut `since_start` after the autotune started.
    fn is_cut(&self, since_start: Duration) -> bool {
        (self.at..self.at + self.lasting).contains(&since_start)
    }
}

/// Parses `--drop-link`'s `SECS@AT`, each a non-negative number of seconds.
fn drop_link(value: &str) -> Result<DropLink, String> {
    let (lasting, at) = value.split_once('@').ok_or("expected SECS@AT")?;
    let seconds = |text: &str| {
        text.parse::<f32>()
            .ok()
            .and_then(|secs| Duration::try_from_secs_f32(secs).ok())
            .ok_or(format!("{text:?} isn't a number of seconds"))
    };
    Ok(DropLink {
        at: seconds(at)?,
        lasting: seconds(lasting)?,
    })
}

/// A RealFlight bridge whose link `cut` takes down: every call fails as a lost connection
/// does (`--drop-link`).
struct Cuttable<B> {
    bridge: B,
    cut: Arc<AtomicBool>,
}

impl<B: RealFlightBridge> Cuttable<B> {
    /// `Err` while the link is cut, else `call` on the bridge.
    fn unless_cut<R>(
        &self,
        call: impl FnOnce(&B) -> Result<R, BridgeError>,
    ) -> Result<R, BridgeError> {
        if self.cut.load(Ordering::Relaxed) {
            return Err(link_cut());
        }
        call(&self.bridge)
    }
}

impl<B: RealFlightBridge> RealFlightBridge for Cuttable<B> {
    fn exchange_data(&self, control: &ControlInputs) -> Result<SimulatorState, BridgeError> {
        self.unless_cut(|bridge| bridge.exchange_data(control))
    }

    fn enable_rc(&self) -> Result<(), BridgeError> {
        self.unless_cut(B::enable_rc)
    }

    fn disable_rc(&self) -> Result<(), BridgeError> {
        self.unless_cut(B::disable_rc)
    }

    fn reset_aircraft(&self) -> Result<(), BridgeError> {
        self.unless_cut(B::reset_aircraft)
    }
}

/// The error a cut link fails with: a lost connection, which the vehicle reconnects.
fn link_cut() -> BridgeError {
    BridgeError::Connection(std::io::Error::other("link cut by --drop-link"))
}

/// `--stages`.
#[derive(Clone, Copy, ValueEnum)]
enum Stages {
    /// Roll and pitch rate, then angle, designed from a fit of each axis, then searched from
    /// the design.
    DesignSearch,
    /// None: the hand tune (with `--step-test`, to measure it).
    None,
}

/// The loops `--step-test` measures, in order.
const STEP_TESTED: [TunedLoop; 5] = [
    TunedLoop::RollRate,
    TunedLoop::PitchRate,
    TunedLoop::YawRate,
    TunedLoop::Roll,
    TunedLoop::Pitch,
];

impl Stages {
    fn plan(self) -> Vec<StagePlan> {
        match self {
            Stages::None => Vec::new(),
            Stages::DesignSearch => StagePlan::copter_design_search().into(),
        }
    }
}

/// The run's plan: the tuning stages, then the step tests if asked for, with the model's window
/// on the angle steps.
fn plan(args: &Args) -> Vec<StagePlan> {
    let mut plan = args.stages.plan();
    if args.step_test {
        plan.extend(STEP_TESTED.map(StagePlan::copter_step_test));
    }
    if let Some(window_s) = args.airframe.angle_step_window_s() {
        for steps in plan.iter_mut().filter_map(angle_steps) {
            steps.step.duration_s = window_s;
        }
    }
    plan
}

/// The steps a roll or pitch angle stage flies; `None` for a rate loop's stage or a design,
/// which flies none.
fn angle_steps(stage: &mut StagePlan) -> Option<&mut StepTestPlan> {
    if !matches!(stage.target, TunedLoop::Roll | TunedLoop::Pitch) {
        return None;
    }
    match &mut stage.method {
        Method::StepTest(steps) => Some(steps),
        Method::Search(search) => Some(&mut search.test),
        Method::Design(_) => None,
    }
}

/// Logs how long each angle stage of `plan` holds its steps. It finds the stages itself, not
/// through [`angle_steps`], so a stage the window override missed shows its own window.
fn log_angle_windows(plan: &[StagePlan]) {
    for stage in plan {
        if !matches!(stage.target, TunedLoop::Roll | TunedLoop::Pitch) {
            continue;
        }
        let (kind, steps) = match &stage.method {
            Method::Search(search) => ("search", &search.test),
            Method::StepTest(steps) => ("step test", steps),
            Method::Design(_) => continue,
        };
        let window_s = steps.step.duration_s;
        info!("{:?} {kind}: angle steps held {window_s} s", stage.target);
    }
}

fn main() -> ExitCode {
    Builder::from_default_env().format_timestamp_millis().init();

    let args = Args::parse();
    let plan = plan(&args);
    if plan.is_empty() {
        Args::command()
            .error(
                ErrorKind::MissingRequiredArgument,
                "--stages none tunes nothing: add --step-test",
            )
            .exit();
    }
    log_angle_windows(&plan);

    // Climbs to the script's waypoint and holds; `land` ends the flight after the autotune.
    let script = ScriptCommander::new(
        args.script
            .as_deref()
            .unwrap_or(args.airframe.hover_script()),
    )
    .expect("failed to load flight script")
    .with_route_end(RouteEnd::Hold)
    .anchored();
    let (commander, land) = ThenLand::new(script);

    // The model: hand-tuned gains (the baseline), mixer, and motor-to-channel mapping.
    let airframe = args.airframe.airframe();
    let mut stabilizer_config = airframe.stabilizer;
    for target in RATE_LOOPS {
        target.gains_mut(&mut stabilizer_config).p *= args.rate_p_scale;
    }

    // A lost or stalled RealFlight connection is dropped and rebuilt with backoff; short
    // timeouts bound each attempt's stall. `cut` takes the link down for `--drop-link`.
    let host = args.host.clone();
    let cut = Arc::new(AtomicBool::new(false));
    let connect = {
        let cut = Arc::clone(&cut);
        move || -> Result<_, BridgeError> {
            if cut.load(Ordering::Relaxed) {
                return Err(link_cut());
            }
            let bridge =
                RealFlightRemoteBridge::with_timeouts(&host, CONNECT_TIMEOUT, REMOTE_IO_TIMEOUT)?;
            Ok(Cuttable {
                bridge,
                cut: Arc::clone(&cut),
            })
        }
    };
    // A failed reset would start the run from wherever the last one left the aircraft.
    let vehicle = match RealFlightVehicle::try_new(RealFlightConfiguration::from_airframe(
        &airframe,
        connect().expect("Failed to create bridge"),
    )) {
        Ok(vehicle) => vehicle.with_reconnect(connect),
        Err(e) => {
            error!("can't start: {e}");
            return ExitCode::FAILURE;
        }
    };

    let view = args.airframe.view();
    let guidance = View::new(CopterGuidance::new(airframe.guidance), view);
    let stabilizer = View::new(CopterStabilizer::new(stabilizer_config), view);
    let mixer = airframe.mixer;

    // The link: the publisher writes it each tick (the flight loop's telemetry), and the poller
    // reads it and serves params between ticks. Queue sizes: 32 param requests, 16 replies.
    let (link_rx, link_tx) = UdpLink::bind(&args.link_bind, &args.link_peer)
        .expect("failed to open link socket")
        .into_halves();
    let mut fc_link = FcLink::<32, 16>::new();
    let (mut poller, link) = fc_link.wire(link_rx, link_tx);
    // Each row ends in RealFlight's physics time (`sim_time_s`), which the loop's `dt`s follow.
    let sim_time = vehicle.sim_time();
    let columns = SimTimeColumns::new(CopterColumns, move || sim_time.seconds());
    let recorder = CsvRecorder::create(args.record.as_deref(), columns)
        .expect("failed to create the record CSV");
    let telemetry = (link, recorder);

    // Disarms a copter that crashed or tips lifting off, and refuses to arm one that leans. Off
    // for the eXplora: all read the attitude in the vehicle's frame, where a nose-up rest or hover
    // is 90° off level and off a setpoint in the viewed frame.
    let level_rest = view == UnitQuaternion::identity();
    let defaults = CrashCheckConfig::default();
    let crash_check = CrashCheckConfig {
        enabled: level_rest,
        max_arm_lean_rad: if level_rest {
            defaults.max_arm_lean_rad
        } else {
            std::f32::consts::PI
        },
        ..defaults
    };
    let liftoff_guard = LiftoffGuardConfig {
        enabled: level_rest,
        ..LiftoffGuardConfig::default()
    };
    let commander = CrashDisarm::new(commander, crash_check)
        .and_then(|commander| commander.with_liftoff_guard(liftoff_guard))
        .expect("valid crash check and liftoff guard configs");
    let mut flight_loop =
        FlightLoop::new(commander, vehicle, guidance, stabilizer, mixer, telemetry);
    poller.snapshot_defaults(&flight_loop);
    // Autotune runs here: lend its probes their buffer.
    flight_loop.lend_probe_buffer(Box::leak(Box::default()));

    let defaults = ParamSnapshot::of(&flight_loop);
    for (name, value) in &args.params {
        if let Err(e) = flight_loop.set_param(name, *value) {
            eprintln!("--param {name}={value}: {e:?}");
            return ExitCode::from(2);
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

    let mut autotune = Autotune::new(&plan, Envelope::default()).expect("valid autotune plan");

    // Ctrl-C stops the loop cleanly (RealFlightVehicle re-enables RC control on drop); so do
    // touchdown after the autotune and staying inverted.
    let shutdown = ShutdownSignal::install().expect("failed to install Ctrl-C handler");

    info!(
        "climbing to the hover point; rate P scaled by {}",
        args.rate_p_scale
    );
    let runner = RealTimeRunner::new(LOOP_HZ).expect("valid loop frequency");
    let mut timing = HostTiming::default();
    let mut ticks = 0u32;
    let mut inverted_since = None;
    let mut crashed = false;
    let mut stayed_inverted = false;
    let mut started_at = None;
    let mut stale_since = None;
    let mut link_lost = false;
    let mut finished = false;
    let mut searched = Vec::new();
    let mut results = AutotuneLog::beside(args.record.as_deref(), "copter-autotune-realflight");
    let stats = runner.run_on_sim_clock(
        &mut flight_loop,
        &shutdown,
        |flight_loop| flight_loop.vehicle().sim_time_s(),
        |flight_loop, stats| {
            let setpoint = flight_loop.limited_setpoint();
            flight_loop.commander_mut().observe(setpoint);
            if flight_loop.commander().crashed() && !crashed {
                warn!("crash check: disarmed");
            }
            crashed = flight_loop.commander().crashed();
            // Inverted, in any phase (climb, tune, landing), the vehicle never touches down to end
            // the run.
            if !is_inverted(flight_loop.state(), &flight_loop.stabilizer().probe_frame()) {
                inverted_since = None;
            } else if inverted_since.is_none() {
                inverted_since = Some(stats.elapsed);
            }
            if let Some(since) = inverted_since
                && stats.elapsed.saturating_sub(since) >= INVERTED_EXIT
            {
                error!("inverted for {} s: stopping", INVERTED_EXIT.as_secs());
                stayed_inverted = true;
                shutdown.trigger();
                return;
            }
            timing.update(stats, &mut autotune);
            if let (Some(drop), Some(started_at)) = (args.drop_link, started_at) {
                cut.store(
                    drop.is_cut(stats.elapsed.saturating_sub(started_at)),
                    Ordering::Relaxed,
                );
            }
            // A stale state is the aircraft flying on unseen (#309).
            let stale = flight_loop.vehicle().state_is_stale();
            match (stale, stale_since) {
                (true, None) => {
                    info!("RealFlight state stale: autotune waits");
                    stale_since = Some(stats.elapsed);
                }
                (true, Some(since)) if stats.elapsed.saturating_sub(since) >= STALE_EXIT => {
                    error!(
                        "RealFlight link down for {} s: stopping",
                        STALE_EXIT.as_secs()
                    );
                    link_lost = true;
                    shutdown.trigger();
                    return;
                }
                (false, Some(since)) => {
                    info!(
                        "RealFlight state back after {:.2} s",
                        stats.elapsed.saturating_sub(since).as_secs_f32()
                    );
                    stale_since = None;
                }
                _ => {}
            }
            autotune.set_state_stale(stale);
            // The landing waits for a fresh state: on a stale one, the touchdown detector would
            // read the held vertical speed as a touchdown and disarm in the air.
            if finished && !stale && !land.is_landing() {
                info!("landing");
                land.land();
            }
            match poller.poll(flight_loop) {
                Ok(stats) if stats.decode_errors > 0 || stats.dropped > 0 => {
                    debug!("link: {stats:?}");
                }
                Ok(_) => {}
                Err(e) => warn!("link receive failed: {e}"),
            }

            if land.is_landing() {
                if !flight_loop.armed() {
                    info!("touched down: disarmed");
                    shutdown.trigger();
                }
                return;
            }
            if autotune.status() == AutotuneStatus::Idle
                && flight_loop
                    .commander()
                    .inner()
                    .at_hover_point(flight_loop.state())
            {
                match autotune.start(flight_loop) {
                    Ok(()) => {
                        info!("autotune: started");
                        started_at = Some(stats.elapsed);
                    }
                    Err(e) => warn!("autotune: can't start: {e}"),
                }
            }
            ticks = ticks.wrapping_add(1);
            if ticks.is_multiple_of(STATUS_EVERY_TICKS)
                && let Some((target, status)) = flight_loop.probe()
            {
                debug!("autotune: {target:?} {status:?}");
            }
            let Some(event) = autotune.update(flight_loop, LOOP_DT_S) else {
                return;
            };
            log_event(
                &event,
                flight_loop.stabilizer().config(),
                "copter-autotune-realflight",
            );
            results.write(&event, flight_loop.stabilizer().config());
            if let AutotuneEvent::StageDone {
                target,
                outcome,
                steps: Some(verify),
                baseline: Some(baseline),
                ..
            } = event
            {
                searched.push((target, outcome, baseline, verify));
            }
            // Every finished search's baseline vs verify, however the run ends.
            if !autotune.is_running() {
                for (target, outcome, baseline, verify) in &searched {
                    info!(
                        "autotune: {target:?} {outcome:?}: {} -> {}",
                        format_brief(baseline),
                        format_brief(verify)
                    );
                }
            }
            finished = !autotune.is_running();
        },
    );
    runner.summary(&stats).write_beside(args.record.as_deref());
    // Dropping the flight loop on return hands RC back.
    if stayed_inverted || link_lost {
        ExitCode::FAILURE
    } else {
        ExitCode::SUCCESS
    }
}

/// `--rate-p-scale`: a positive, finite factor (zero, negative, or NaN would invert or drop the
/// rate loops' P).
fn positive(value: &str) -> Result<f32, String> {
    match value.parse::<f32>() {
        Ok(scale) if scale > 0.0 && scale.is_finite() => Ok(scale),
        Ok(_) => Err("must be positive and finite".into()),
        Err(e) => Err(e.to_string()),
    }
}
