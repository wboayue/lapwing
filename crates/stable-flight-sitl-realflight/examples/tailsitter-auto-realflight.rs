//! Flies the eXplora VTOL tailsitter through a waypoint script in RealFlight, using a
//! [`ScriptCommander`], on [`airframes::explora_vtol`]: a figure-eight in hover by default, or a
//! mission with transitions and plane legs.
//!
//! Reference: https://github.com/robustini/eXploraVTOL/tree/main/simulation
//!
//! As in `tailsitter-manual-realflight`, the vehicle frame is the airplane's, and it flies on
//! [`TailsitterGuidance`] and [`TailsitterStabilizer`]: the copter controllers in a tailsitter
//! view, where nose-up hover reads level, and the plane controllers in the airplane frame. A
//! script's optional `regime` column asks for plane or copter per leg, so
//! `flights/explora_transition.csv` climbs in hover, transitions, flies two plane laps,
//! transitions back, and comes home in hover (`flights/explora_transition_lap.csv` flies one
//! lap); each mode change is logged, and `--record` writes one row per tick as
//! `tailsitter-manual-realflight` does.
//!
//! [`TailsitterGuidance`]: stable_flight::guidance::vtol::TailsitterGuidance
//! [`TailsitterStabilizer`]: stable_flight::stabilizers::vtol::TailsitterStabilizer
//!
//! The commander replays the waypoints in a CSV script (default
//! `flights/explora_figure_eight.csv`, small and slow for this airframe, starting and ending
//! over its spawn point; `flights/explora_hover.csv` holds 5 m over it) once, then follows
//! `--end`:
//! `hold` (the default) hovers on the last waypoint until interrupted, `loop` flies the path
//! again and again, and `land` lands on the last waypoint and disarms on touchdown.
//!
//! Params and telemetry go over the native link for the bridge (`just bridge`), as
//! `copter-manual-realflight` does, so QGC shows the path and params can be tuned while it
//! flies.
//!
//! The script path is the first argument (default `flights/explora_figure_eight.csv`); the
//! RealFlight host defaults to `10.211.55.3:8080` via `--host`; the link addresses are
//! `--link-bind` and `--link-peer`. `--param NAME=VALUE` (repeatable) sets a param before
//! takeoff, as the link would (e.g. `GUID_TILT_MAX=35`); an unknown name or a rejected value
//! stops the example before it flies.
//!
//! ```text
//! cargo run -p stable-flight-pilot   # once, in a second terminal
//! cargo run -p stable-flight-sitl-realflight --example tailsitter-auto-realflight
//! cargo run -p stable-flight-sitl-realflight --example tailsitter-auto-realflight -- flights/explora_hover.csv
//! cargo run -p stable-flight-sitl-realflight --example tailsitter-auto-realflight -- --end land
//! cargo run -p stable-flight-sitl-realflight --example tailsitter-auto-realflight -- flights/explora_descent.csv --param GUID_THR_MIN=0.75
//! cargo run -p stable-flight-sitl-realflight --example tailsitter-auto-realflight -- --host 192.168.1.20:8080
//! ```

use std::borrow::Cow;
use std::io::{self, Write};
use std::time::Duration;

use clap::{Parser, ValueEnum};
use env_logger::Builder;
use log::{debug, info, warn};

use stable_flight::commanders::RouteEnd;
use stable_flight::estimation::wind::specific_force_ned;
use stable_flight::guidance::vtol::TailsitterGuidance;
use stable_flight::nalgebra::UnitQuaternion;
use stable_flight::params::Params;
use stable_flight::stabilizers::vtol::TailsitterStabilizer;
use stable_flight::view::tailsitter_rotation;
use stable_flight::{FlightLoop, FlightModeReport, TelemetryPublisher, TelemetryRecord, Vec2};
use stable_flight_link::fc::FcLink;
use stable_flight_link::udp::{DEFAULT_BRIDGE_ADDR, DEFAULT_FC_ADDR, UdpLink};
use stable_flight_sitl::cli::parse_param;
use stable_flight_sitl::commanders::ScriptCommander;
use stable_flight_sitl::recorder::{
    Columns, CsvRecorder, ParamSnapshot, RunMeta, SimTimeColumns, TailsitterColumns,
};
use stable_flight_sitl::{RealTimeRunner, ShutdownSignal};
use stable_flight_sitl_realflight::realflight_bridge::RealFlightRemoteBridge;
use stable_flight_sitl_realflight::{
    REMOTE_IO_TIMEOUT, RealFlightConfiguration, RealFlightVehicle, TrueWind, airframes,
};

/// Connect timeout for the RealFlight proxy; a reconnect attempt blocks its tick.
const CONNECT_TIMEOUT: Duration = Duration::from_millis(250);

/// Scripted tailsitter flight in RealFlight: hover, and with a regime column, transitions and
/// plane legs.
#[derive(Parser)]
struct Args {
    /// Waypoint CSV to fly (columns: x,y,altitude,cruise_speed, optional regime).
    #[arg(default_value = "flights/explora_figure_eight.csv")]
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

    // Replays the waypoints from the CSV script, then holds the last, loops, or lands.
    let commander = ScriptCommander::new(&args.script)
        .expect("failed to load flight script")
        .with_route_end(args.end.into())
        .with_maneuver_config(airframes::explora_maneuvers())
        .anchored();

    // eXplora VTOL model: gains (in the view's axes), mixer, channel mapping, and body rotation.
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

    // Hover and plane controllers under one transition; in the copter regime the position
    // loops turn each waypoint into an attitude setpoint in the tailsitter view.
    let guidance = TailsitterGuidance::new(airframe.guidance);
    let stabilizer = TailsitterStabilizer::new(airframe.stabilizer);

    let mixer = airframe.mixer;

    // The link: the publisher writes it each tick (the flight loop's telemetry), and the poller
    // reads it and serves params between ticks. Queue sizes: 32 param requests, 16 replies.
    let (link_rx, link_tx) = UdpLink::bind(&args.link_bind, &args.link_peer)
        .expect("failed to open link socket")
        .into_halves();
    let mut fc_link = FcLink::<32, 16>::new();
    let (mut poller, telemetry) = fc_link.wire(link_rx, link_tx);

    let columns = WindColumns {
        columns: TailsitterColumns {
            view: tailsitter_rotation(),
        },
        view: tailsitter_rotation(),
        wind: vehicle.true_wind(),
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
        (telemetry, (recorder, ModeLog::default())),
    );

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
        "explora_vtol",
        std::env::args().skip(1),
    )
    .with_params(defaults.changes(&flight_loop))
    .write_beside(args.record.as_deref());

    // Ctrl-C stops the loop cleanly (RealFlightVehicle re-enables RC control on drop).
    let shutdown = ShutdownSignal::install().expect("failed to install Ctrl-C handler");

    let runner = RealTimeRunner::new(250.0).expect("valid loop frequency"); // Hz
    let mut complete = false;
    let stats = runner.run_on_sim_clock(
        &mut flight_loop,
        &shutdown,
        |flight_loop| flight_loop.vehicle().sim_time_s(),
        |flight_loop, _| {
            if !complete && flight_loop.commander().follower().is_complete() {
                complete = true;
                match args.end {
                    End::Land => {
                        let position_m =
                            flight_loop.state().position_m - flight_loop.commander().origin_m();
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

/// `columns`, then RealFlight's own wind (`true_wind_north_mps`, `true_wind_east_mps`; NaN
/// before the first report) and the specific force along the hover view's `x` (belly), `y`
/// (span), and `z` (tail, so thrust reads negative) (`view_force_x_mps2`, `view_force_y_mps2`,
/// `view_force_z_mps2`): the air's push, to check guidance's wind estimate against and fit its
/// drag coefficients from, and the thrust delivered against the thrust commanded.
struct WindColumns<C> {
    columns: C,
    /// The tailsitter view's rotation from the body frame.
    view: UnitQuaternion<f32>,
    wind: TrueWind,
}

impl<C: Columns> Columns for WindColumns<C> {
    const HEADER: &'static str = "true_wind_north_mps,true_wind_east_mps,view_force_x_mps2,view_force_y_mps2,view_force_z_mps2";

    fn header(&self) -> Cow<'static, str> {
        Cow::Owned(format!("{},{}", self.columns.header(), Self::HEADER))
    }

    fn write_row(&mut self, out: &mut impl Write, record: &TelemetryRecord) -> io::Result<()> {
        self.columns.write_row(out, record)?;
        let wind = self.wind.get().unwrap_or(Vec2::repeat(f32::NAN));
        let view_attitude = record.state.attitude * self.view;
        let force = view_attitude.inverse_transform_vector(&specific_force_ned(record.state));
        write!(
            out,
            ",{:.3},{:.3},{:.4},{:.4},{:.4}",
            wind.x, wind.y, force.x, force.y, force.z
        )
    }
}
