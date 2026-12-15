//! Flies a flight controller over the native link (`lapwing-link`, UDP) as a companion
//! would, for `copter-companion-realflight`: heartbeats at 5 Hz, an arm request, and a short
//! scripted flight as waypoint commands, relative to where the vehicle starts.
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
//! the flight controller's failsafe holds position. Started again, it takes the vehicle's
//! position at that moment as home and flies the script from there.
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
//! ```

use std::fs::File;
use std::io::BufWriter;
use std::path::PathBuf;
use std::thread;
use std::time::{Duration, Instant};

use clap::Parser;
use lapwing::{Command, ControlInput, LandCommand, Vec2, Vec3, WaypointCommand};
use lapwing_link::autotune::{AutotuneProgress, AutotuneRequest};
use lapwing_link::flight_log::{LogHeader, LogWriter};
use lapwing_link::udp::{DEFAULT_BRIDGE_ADDR, DEFAULT_FC_ADDR, UdpLink};
use lapwing_link::{Control, Downlink, MAX_FRAME_LEN, RecvMessage, SendMessage, Uplink};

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
    /// Save everything the flight controller sends to this flight log
    /// (`lapwing_link::flight_log`; `log_to_csv` reads it).
    #[arg(long)]
    log: Option<PathBuf>,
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

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args = Args::parse();
    let script = Script {
        altitude_m: args.altitude,
        distance_m: args.distance,
        hover_s: args.hover_s,
    };
    let script = if args.autotune {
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
    loop {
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
                Downlink::Heartbeat { armed, link_ok, .. }
                    if last_report != Some((armed, link_ok)) =>
                {
                    println!("vehicle: armed={armed} link_ok={link_ok}");
                    last_report = Some((armed, link_ok));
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
        // each round covers a flight controller started after the pilot.
        link.send_message(&Uplink::Control(Control::Heartbeat), &mut buf)?;
        if let Some((home_m, start)) = home {
            let elapsed_s = start.elapsed().as_secs_f32();
            let waypoint = script.waypoint(home_m, elapsed_s);
            // `arm` is ignored on a command: arming is `Control::Arm`'s. A landing stops arming,
            // so the touchdown's disarm holds.
            let input = if tune == Tune::Landing {
                ControlInput::Land(LandCommand {
                    position_m: waypoint.position_m,
                })
            } else {
                link.send_message(&Uplink::Control(Control::Arm(true)), &mut buf)?;
                ControlInput::Waypoint(waypoint)
            };
            let command = Command::new(false, input);
            link.send_message(&Uplink::Control(Control::Command(command)), &mut buf)?;
            if args.autotune && tune == Tune::Hovering && elapsed_s >= script.hover_s {
                println!("starting the autotune");
                link.send_message(&Uplink::Autotune(AutotuneRequest::Start), &mut buf)?;
                tune = Tune::Running;
            }
        }
        thread::sleep(SEND_INTERVAL);
    }
}

/// Reports a failed log write and drops the log: the flight goes on without it, as the bridge's
/// does.
fn stop_logging<W>(log: &mut Option<LogWriter<W>>, error: &std::io::Error) {
    eprintln!("flight log failed, logging stopped: {error}");
    *log = None;
}

#[cfg(test)]
mod tests {
    use assert2::check;

    use super::*;

    /// A failed log write drops the log, so the flight goes on unlogged.
    #[test]
    fn a_failed_log_write_drops_the_log() {
        let mut log = Some(LogWriter::new(Vec::new(), &LogHeader::new("test", 0)).expect("header"));
        stop_logging(&mut log, &std::io::Error::other("disk full"));
        check!(log.is_none());
    }

    /// An autotune flight lands once the run ends, however it ends, and not before.
    #[test]
    fn lands_once_the_autotune_ends() {
        use lapwing::stabilizers::copter::TunedLoop;
        use lapwing::tuning::autotune::{AutotuneAbort, StartError};

        let rows = [
            (AutotuneProgress::Started, Tune::Running),
            (
                AutotuneProgress::StageStarted(TunedLoop::RollRate),
                Tune::Running,
            ),
            (AutotuneProgress::Complete, Tune::Landing),
            (
                AutotuneProgress::StageFailed {
                    target: TunedLoop::Roll,
                    reason: AutotuneAbort::Tilt,
                },
                Tune::Landing,
            ),
            (AutotuneProgress::Reverted, Tune::Landing),
            (
                AutotuneProgress::Refused(StartError::NotArmed),
                Tune::Landing,
            ),
        ];
        for (progress, expected) in rows {
            check!(Tune::Running.after(progress) == expected, "{progress:?}");
        }
        check!(Tune::Landing.after(AutotuneProgress::Started) == Tune::Landing);
    }

    #[test]
    fn hovers_above_home_then_flies_north_and_holds() {
        let script = Script {
            altitude_m: 5.0,
            distance_m: 10.0,
            hover_s: 10.0,
        };
        let home_m = Vec3::new(3.0, 4.0, 100.0);
        // (elapsed_s, expected (north, east, altitude))
        let cases = [
            (0.0, (3.0, 4.0, 105.0)),
            (9.9, (3.0, 4.0, 105.0)),
            (10.0, (13.0, 4.0, 105.0)),
            (600.0, (13.0, 4.0, 105.0)), // holds there
        ];
        for (elapsed_s, (north, east, altitude)) in cases {
            let waypoint = script.waypoint(home_m, elapsed_s);
            check!(
                (
                    waypoint.position_m.x,
                    waypoint.position_m.y,
                    waypoint.altitude_m
                ) == (north, east, altitude),
                "{elapsed_s} s"
            );
            check!(waypoint.cruise_speed_mps == CRUISE_SPEED_MPS);
            check!(waypoint.velocity_mps.is_none(), "stops on each point");
        }
    }
}
