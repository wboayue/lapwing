//! Flies a flight controller over the native link (`lapwing-link`, UDP) as a companion
//! would, for `copter-companion-realflight`: heartbeats at 5 Hz, an arm request until the
//! vehicle first reports armed, and a short scripted flight as waypoint commands, relative to
//! where the vehicle starts. Once the vehicle has armed it never asks again: a vehicle the
//! flight controller's failsafe landed and disarmed stays on the ground.
//!
//! It waits for the first `Downlink::State` with a height and takes that position as home. On an
//! estimate with no horizontal position (`--estimator complementary`) home's north and east
//! are unknown (NaN), and every waypoint is at no position: it holds the height, level, where
//! the vehicle is, so the leg north is a hover. Then:
//!
//! 1. climbs to `--altitude` above home and hovers,
//! 2. after `--hover-s`, flies `--distance` north,
//! 3. holds there until stopped.
//!
//! With `--autotune` it flies no leg north: after the hover it starts an autotune
//! (`Uplink::Autotune`), prints each `AutotuneReport`, and lands where it is once the run ends
//! (the flight controller disarms on touchdown). The vehicle keeps the tuned gains on
//! completion; a stop from the bridge (`MAV_CMD_DO_AUTOTUNE_ENABLE` param1 0) reverts them.
//!
//! Stopping it (Ctrl-C) plays a companion that died: it just goes quiet, without disarming, so
//! the flight controller's failsafe holds position, then lands after `FS_LAND_AFTER` (10 s) if
//! it stays quiet, or disarms a copter on the ground after `FS_GND_DISARM` (4 s). Started again,
//! it takes the vehicle's position at that moment as home and flies the script from there.
//!
//! With `--flip-degps` it flies no leg north either: after the hover it flips (the [`flip`]
//! module: the full-scale rate raised, a body-rate stream for `--flip-s` from its first
//! command, then quiet), and the flight controller's rate-stream failsafe hands over to its
//! hold mid-flip. Quiet means heartbeats only, no command and no arm, until stopped. It prints
//! one line at each step, times in seconds since home (link_pilot's clock, about 3 s behind the
//! recorder's `wall_s`: analyze the recording, with `flip_stats`):
//!
//! ```text
//! flip: STAB_FS_RATE_X raised to 370 deg/s at 45.31 s
//! flip: stream start at 45.471 s (roll 360 deg/s, thrust 0.453)
//! flip: stream cut at 45.881 s (42 commands over 0.410 s)
//! ```
//!
//! The cut's time is its last command's; the `vehicle: armed=true link_ok=false` line after it
//! marks the handover. The raised full-scale rate stays raised: restart the example per flip.
//!
//! Exit status: 1 on a failure (the link, the log, or a refused full-scale rate, since a flip
//! clipped to the old one flies wrong), 2 on a usage error, 3 when setting the full-scale rate
//! gets no answer. Exiting goes quiet as Ctrl-C does.
//!
//! `--log <path>` saves everything the flight controller sends as a flight log
//! (`lapwing_link::flight_log`), which `log_to_csv` turns into a CSV. The records in it
//! come at the flight controller's record interval (`--record-interval-ms` on the companion
//! examples). A failed log write is reported and ends the log, not the flight.
//!
//! It binds the bridge's link address, so run it instead of the bridge.
//!
//! ```text
//! cargo run -p lapwing-sitl-realflight --example copter-companion-realflight
//! cargo run --bin link_pilot
//! cargo run --bin link_pilot -- --altitude 8 --distance 20
//! cargo run --bin link_pilot -- --autotune
//! cargo run --bin link_pilot -- --log flight.log
//! cargo run --bin link_pilot -- --altitude 70 --hover-s 45 --flip-degps 360 --flip-s 0.42
//! ```

use std::fs::File;
use std::io::BufWriter;
use std::path::PathBuf;
use std::process::ExitCode;
use std::thread;
use std::time::{Duration, Instant};

use clap::Parser;
use lapwing::{Command, ControlInput, LandCommand, Vec2, Vec3, WaypointCommand};
use lapwing_link::autotune::{AutotuneProgress, AutotuneRequest};
use lapwing_link::flight_log::{LogHeader, LogWriter};
use lapwing_link::udp::{DEFAULT_BRIDGE_ADDR, DEFAULT_FC_ADDR, UdpLink};
use lapwing_link::{
    Control, Downlink, MAX_FRAME_LEN, ParamRequest, RecvMessage, SendMessage, Uplink,
};

use flip::{Axis, Flip, FlipError, FlipRun, Step};

mod flip;

/// Time between sends: heartbeat, arm, and the current waypoint.
const SEND_INTERVAL: Duration = Duration::from_millis(200);
/// Speed cap toward each waypoint, in m/s.
const CRUISE_SPEED_MPS: f32 = 2.0;

/// Flies a flight controller over the native link with a scripted waypoint flight.
#[derive(Parser)]
struct Args {
    /// Local address the link listens on (the bridge's, by default).
    #[arg(long, default_value = DEFAULT_BRIDGE_ADDR)]
    link_bind: String,
    /// The flight controller's link address.
    #[arg(long, default_value = DEFAULT_FC_ADDR)]
    link_peer: String,
    /// Hover height above home, in meters.
    #[arg(long, default_value_t = 5.0)]
    altitude: f32,
    /// How far north to fly after the hover, in meters.
    #[arg(long, default_value_t = 10.0)]
    distance: f32,
    /// How long to hover before moving, in seconds.
    #[arg(long, default_value_t = 10.0)]
    hover_s: f32,
    /// After the hover, autotune there instead of flying north, then land.
    #[arg(long)]
    autotune: bool,
    /// After the hover, flip at this body rate instead of flying north, in deg/s (roll right,
    /// pitch nose up positive), then cut the stream.
    #[arg(
        long,
        allow_negative_numbers = true,
        conflicts_with = "autotune",
        value_parser = flip::parse_rate_degps
    )]
    flip_degps: Option<f32>,
    /// The flip's axis.
    #[arg(long, value_enum, default_value_t = Axis::Roll, requires = "flip_degps")]
    flip_axis: Axis,
    /// How long the flip's stream lasts from its first command, in s, as whole 10 ms commands
    /// (0.42: 42). The hold takes over `FS_RATE_TIMEOUT` (0.2 s by default) after the last.
    #[arg(
        long,
        default_value_t = 0.5,
        requires = "flip_degps",
        value_parser = flip::parse_stream_s
    )]
    flip_s: f32,
    /// Collective thrust during the flip, 0 to 1; the default is the QuadCopterX's hover thrust
    /// (`airframes`' `hover_thrust`).
    #[arg(
        long,
        default_value_t = 0.453,
        requires = "flip_degps",
        value_parser = flip::parse_thrust
    )]
    flip_thrust: f32,
    /// Save everything the flight controller sends to this flight log
    /// (`lapwing_link::flight_log`; `log_to_csv` reads it).
    #[arg(long)]
    log: Option<PathBuf>,
}

impl Args {
    /// The flip asked for, if any.
    fn flip(&self) -> Option<Flip> {
        self.flip_degps.map(|rate_degps| Flip {
            axis: self.flip_axis,
            rate_degps,
            stream_s: self.flip_s,
            thrust: self.flip_thrust,
        })
    }
}

/// Where an `--autotune` flight stands.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Tune {
    /// Climbing and hovering; the start goes out after the hover.
    Hovering,
    /// The start went out; waiting for the run to end.
    Running,
    /// The run ended: landing.
    Landing,
}

impl Tune {
    /// The next stage after the vehicle reported `progress`.
    fn after(self, progress: AutotuneProgress) -> Self {
        match progress {
            AutotuneProgress::Complete
            | AutotuneProgress::StageFailed { .. }
            | AutotuneProgress::Reverted
            | AutotuneProgress::Refused(_) => Tune::Landing,
            _ => self,
        }
    }
}

/// The scripted flight, relative to home (north, east, up).
#[derive(Debug, Clone, Copy, PartialEq)]
struct Script {
    altitude_m: f32,
    distance_m: f32,
    hover_s: f32,
}

impl Script {
    /// The waypoint to fly `elapsed_s` into the script, from `home_m` (north, east, up).
    fn waypoint(&self, home_m: Vec3, elapsed_s: f32) -> WaypointCommand {
        let north_m = if elapsed_s < self.hover_s {
            0.0
        } else {
            self.distance_m
        };
        WaypointCommand {
            position_m: Vec2::new(home_m.x + north_m, home_m.y),
            altitude_m: home_m.z + self.altitude_m,
            cruise_speed_mps: CRUISE_SPEED_MPS,
            ..Default::default()
        }
    }
}

fn main() -> ExitCode {
    match run(&Args::parse()) {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("{error}");
            exit_status(error.as_ref())
        }
    }
}

/// The exit status for `error`: 3 when the flight controller didn't answer, 1 otherwise.
fn exit_status(error: &(dyn std::error::Error + 'static)) -> ExitCode {
    match error.downcast_ref::<FlipError>() {
        Some(FlipError::NoAnswer { .. }) => ExitCode::from(NO_ANSWER),
        _ => ExitCode::FAILURE,
    }
}

/// Exit status: the flight controller didn't answer (`fc_diag`'s).
const NO_ANSWER: u8 = 3;

/// Flies the script until stopped or a failure.
fn run(args: &Args) -> Result<(), Box<dyn std::error::Error>> {
    let script = Script {
        altitude_m: args.altitude,
        distance_m: args.distance,
        hover_s: args.hover_s,
    };
    // A leg north would move the hold's point under a flip.
    let script = if args.autotune || args.flip_degps.is_some() {
        Script {
            distance_m: 0.0,
            ..script
        }
    } else {
        script
    };
    let mut tune = Tune::Hovering;
    let mut link = UdpLink::bind(&args.link_bind, &args.link_peer).map_err(|e| {
        format!(
            "failed to open link {} -> {}: {e}",
            args.link_bind, args.link_peer
        )
    })?;
    println!(
        "piloting {} from {}; waiting for the vehicle's state",
        args.link_peer, args.link_bind
    );

    let mut log = args
        .log
        .as_ref()
        .map(|path| -> Result<_, Box<dyn std::error::Error>> {
            let file = File::create(path)
                .map_err(|e| format!("failed to create log {}: {e}", path.display()))?;
            let header = LogHeader::now(&format!("link_pilot {}", lapwing_sitl::BUILD));
            println!("logging to {}", path.display());
            Ok(LogWriter::new(BufWriter::new(file), &header)?)
        })
        .transpose()?;

    let mut buf = [0u8; MAX_FRAME_LEN];
    let mut home: Option<(Vec3, Instant)> = None;
    let mut last_report = None;
    let mut has_armed = false;
    let mut flip_run = args.flip().map(FlipRun::new);
    let flip_param = flip_run
        .as_ref()
        .map(|run| run.flip().full_scale_param())
        .transpose()?;
    let mut last_step = None;
    loop {
        let pass = Instant::now();
        // Read everything waiting; note home from the first state.
        let mut latest = None;
        while let Some(msg) = link.recv_message::<Downlink>(&mut buf)? {
            if let Some(writer) = &mut log
                && let Err(e) = writer.write(&msg)
            {
                stop_logging(&mut log, &e);
            }
            match msg {
                Downlink::State(state) => latest = Some(state.position_m),
                Downlink::Heartbeat { armed, link_ok, .. } => {
                    has_armed |= armed;
                    if last_report != Some((armed, link_ok)) {
                        println!("vehicle: armed={armed} link_ok={link_ok}");
                        last_report = Some((armed, link_ok));
                    }
                }
                Downlink::Autotune(report) => {
                    println!(
                        "autotune {}/{}: {:?}",
                        report.stage, report.stages, report.progress
                    );
                    let next = tune.after(report.progress);
                    if next == Tune::Landing && tune != Tune::Landing {
                        println!("autotune ended: landing");
                    }
                    tune = next;
                }
                Downlink::Param(param) if Some(&param.name) == flip_param.as_ref() => {
                    if let Some(run) = &mut flip_run
                        && run.rate_echo(param.value)?
                        && let Some((_, start)) = home
                    {
                        println!(
                            "flip: {} raised to {} deg/s at {:.2} s",
                            param.name,
                            param.value,
                            start.elapsed().as_secs_f32()
                        );
                    }
                }
                _ => {}
            }
        }
        // Flushed every pass: Ctrl-C ends the process without unwinding, and a log loses only
        // what arrived since.
        if let Some(writer) = &mut log
            && let Err(e) = writer.flush()
        {
            stop_logging(&mut log, &e);
        }
        if home.is_none()
            && let Some(position_m) = latest.filter(|p| p.z.is_finite())
        {
            println!(
                "home at ({:.1}, {:.1}, {:.1}); arming and climbing {} m",
                position_m.x, position_m.y, position_m.z, script.altitude_m
            );
            home = Some((position_m, Instant::now()));
        }

        // Heartbeat always; arm and the current waypoint once home is known. Repeating them
        // each round covers a flight controller started after the pilot, and an arm refused
        // while the estimate aligns; the arm only until the vehicle has armed.
        link.send_message(&Uplink::Control(Control::Heartbeat), &mut buf)?;
        let mut next_pass = pass + SEND_INTERVAL;
        if let Some((home_m, start)) = home {
            let elapsed_s = start.elapsed().as_secs_f32();
            let waypoint = script.waypoint(home_m, elapsed_s);
            let step = match &mut flip_run {
                Some(run) => {
                    let step = run.step(elapsed_s, elapsed_s >= script.hover_s)?;
                    if let Some(line) = flip_line(run.flip(), last_step, step, elapsed_s) {
                        println!("{line}");
                    }
                    // The stream's passes go on its own grid, from home's clock.
                    let next_s = run.next_pass_s(elapsed_s, SEND_INTERVAL);
                    next_pass = start + Duration::from_secs_f32(next_s.max(0.0));
                    step
                }
                None => Step::Fly,
            };
            last_step = Some(step);
            // `arm` is ignored on a command: arming is `Control::Arm`'s. A landing stops arming,
            // so the touchdown's disarm holds; so does having armed once. A flip's cut stops
            // both, leaving the heartbeat, so the rate-stream failsafe takes over.
            let input = match (step, &flip_run) {
                (Step::Cut { .. } | Step::Quiet, _) => None,
                (Step::Stream, Some(run)) => Some(ControlInput::AbsoluteRate(run.flip().command())),
                _ if tune == Tune::Landing => Some(ControlInput::Land(LandCommand {
                    position_m: waypoint.position_m,
                })),
                _ => Some(ControlInput::Waypoint(waypoint)),
            };
            if let Some(input) = input {
                if !has_armed && !matches!(input, ControlInput::Land(_)) {
                    link.send_message(&Uplink::Control(Control::Arm(true)), &mut buf)?;
                }
                let command = Command::new(false, input);
                link.send_message(&Uplink::Control(Control::Command(command)), &mut buf)?;
            }
            if step == Step::RaiseRate
                && let (Some(run), Some(name)) = (&flip_run, &flip_param)
            {
                let set = ParamRequest::Set {
                    name: name.clone(),
                    value: run.flip().full_scale_degps(),
                };
                link.send_message(&Uplink::Param(set), &mut buf)?;
            }
            if args.autotune && tune == Tune::Hovering && elapsed_s >= script.hover_s {
                println!("starting the autotune");
                link.send_message(&Uplink::Autotune(AutotuneRequest::Start), &mut buf)?;
                tune = Tune::Running;
            }
        }
        thread::sleep(next_pass.saturating_duration_since(Instant::now()));
    }
}

/// The line a flip prints on reaching `step` at `now_s` from `last` (the step before), if any:
/// the stream's first command and its cut.
fn flip_line(flip: &Flip, last: Option<Step>, step: Step, now_s: f32) -> Option<String> {
    match step {
        Step::Stream if last != Some(Step::Stream) => {
            let axis = match flip.axis {
                Axis::Roll => "roll",
                Axis::Pitch => "pitch",
            };
            Some(format!(
                "flip: stream start at {now_s:.3} s ({axis} {} deg/s, thrust {})",
                flip.rate_degps, flip.thrust
            ))
        }
        Step::Cut {
            commands,
            first_s,
            last_s,
        } => Some(format!(
            "flip: stream cut at {last_s:.3} s ({commands} commands over {:.3} s)",
            last_s - first_s
        )),
        _ => None,
    }
}

/// Reports a failed log write and drops the log: the flight goes on without it, as the bridge's
/// does.
fn stop_logging<W>(log: &mut Option<LogWriter<W>>, error: &std::io::Error) {
    eprintln!("flight log failed, logging stopped: {error}");
    *log = None;
}

#[cfg(test)]
mod tests;
