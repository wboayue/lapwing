//! Asks the flight controller for its diagnostics through the pilot's HTTP server
//! (`lapwing-pilot`, the bridge's `/diagnostics/*`): its health, its crash report, or a
//! reboot; and arms or disarms it (the pilot's `POST /arm`, `POST /disarm`). With
//! `--serial <path>` it asks the board on that port directly instead, as `just fw-flash` does
//! to put it in DFU; that fails while a pilot holds the port, which it opens exclusively.
//!
//! - `health`: the health report as markdown tables (uptime and versions, the estimate's
//!   health, arm blockers, each sensor, each task, each bus, the link's counters), then a
//!   verdict: healthy, or the sensors the vehicle is built with (`enabled`) that aren't healthy.
//!   Arm blockers and the estimate's health are shown, not judged: a vehicle still aligning
//!   reports them while healthy.
//! - `crash`: why the flight controller last reset, and where it panicked; none from a simulator.
//! - `raw`: the sensors' newest readings before calibration (the magnetometer in the board's axes,
//!   the accelerometer in the board's before its offset and the board's rotation, the
//!   barometer's height above boot); none from a simulator.
//! - `mag-cal`: reads the magnetometer for `--duration-s` (60) while someone turns the vehicle
//!   through every orientation, then fits its hard- and soft-iron calibration
//!   ([`lapwing_tools::mag_fit`]), checks it (`MagFit::check`: the field 20–70 µT, the residual
//!   at most 3.2 µT, every value in the params' ranges), and prints it as the nine `MAG_` params.
//!   With `--apply` it then sets them (`apply`): it reads their values, sets all nine (refused
//!   while armed: `?require=disarmed` through the bridge, the heartbeat on `--serial`), compares
//!   each echo with the value sent bit for bit, sets every one back on a rejection, and saves
//!   them as `params-save` does. Progress goes to stderr.
//! - `reboot`, `dfu`: restart the flight controller, into its bootloader for `dfu`. Refused while
//!   armed; unsupported in SITL.
//! - `params`: the param store: what the boot loaded (the sector, its sequence, and how many
//!   params it held, set, didn't know, and refused) and the last save or erase.
//! - `params-save`, `params-erase`: keep the params' current values across a power cycle, or
//!   forget the kept ones so the next boot flies the defaults; each waits, asking the store's
//!   state every 250 ms for up to `--store-wait-s` (15), until the save or erase ends. Refused
//!   while armed; unsupported in SITL.
//! - `log`: the on-board flight log: its state (no card, ready, logging, full, an error and the
//!   card operation that failed), the log file and its bytes, and since boot the frames dropped,
//!   the card writes that failed, the ring's high-water mark against its capacity, and the longest
//!   write. Unsupported in SITL.
//! - `stages`: where the flight loop's tick spends its time: each stage's mean and longest run
//!   since boot (or the last reset), its time in the longest tick and its share of it, and the
//!   longest tick's time no stage covers (`untimed`); then the same for each part of the
//!   estimator's update, with how many ticks it ran on and its mean over those, and the
//!   `Estimate` stage's time in the longest tick that no part covers (`Sensors`: the sensor
//!   reads and the host's bookkeeping around the update); a part that never ran is left out of
//!   the table. With `--reset` the flight controller answers with the timing as
//!   it stood, then zeroes it, armed or not: the next `stages` covers only the ticks since. Not
//!   timed in SITL.
//! - `arm`, `disarm`: arm or disarm the vehicle through the pilot, waiting `--timeout-s` plus
//!   10 s for its answer. The pilot checks the arm blockers first, arms, and holds the arm for
//!   `--hold-s` (120, the pilot takes 1 to 3600), heartbeating the flight controller at idle,
//!   then disarms it; the hold ends sooner on a disarm, a ground station or a mission taking
//!   control, or the pilot stopping. An arm again while it holds restarts the hold. A disarm is
//!   refused while guidance reads the vehicle in the air (`landed` false: altitude-hold, waypoint,
//!   and land flight only; in attitude or rate flight it goes through) or a mission flies it;
//!   `disarm --force drop` disarms it anyway, stopping the mission: a vehicle in the air falls.
//!   One line: `armed: held 120 s, then disarmed`,
//!   `refused: EstimatorTilt`, `disarmed`. Not with `--serial`: only the pilot keeps
//!   heartbeating an armed vehicle (exit 2).
//! - `autotune start`, `autotune stop`: start the flight controller's autotune where the vehicle
//!   is, or stop it, putting back the gains it started from, through the pilot
//!   (`POST /autotune/start`, `POST /autotune/stop`). One line: `started`, `refused: NotArmed`,
//!   `stopped: start gains back`, `idle: no run to stop`. The run's progress goes to the ground
//!   station's messages and the flight log, not here. Not with `--serial` (exit 2): a run needs
//!   an armed vehicle, which only the pilot keeps armed.
//!
//! - `board-check`: the board suite ([`board_check`]): the board, each sensor, the link, and
//!   the estimate against their bands, as a markdown table of check, result (`pass`, `FAIL`,
//!   `skip`, `waits`), value, band, and the band's source. Guided steps prompt on stderr;
//!   `--auto` skips them (the board flat and still), `--gnss` requires a fix, `--pose <step>`
//!   runs one guided step alone (`flat`, `right-edge-up`, `nose-up`, `turn`), and
//!   `--pose-timeout-s` sets how long each pose may take (20 s). Through the pilot
//!   it reads the attitude from `GET /status`; on `--serial`, from the board's state stream,
//!   and it also sends a frame over 64 B and reopens the port. Any subcommand takes the global
//!   options after it too (`board-check --serial <port>`).
//!
//! `--json` prints one JSON object instead: `health` as `{"healthy", "unhealthy", "report"}`
//! (`report` the bridge's `HealthReport`, arm blockers by name), `crash` as `{"crash"}` (`null`
//! for none), `raw` as `{"raw"}`, `mag-cal` as `{"fit"}` (`hard_iron_ut`, `soft_iron` by rows,
//! `field_ut`, `residual_ut`, `samples`, `coverage`, `params` by name, `check`: `null` when it
//! passes, else why not) or `{"error", "samples"}` when it can't fit, with `--apply` as `{"fit",
//! "apply"}` (`apply`: `result` one of `saved`, `not_saved`, `fit_refused`, `refused`,
//! `rolled_back`, `no_answer`; `error`, `null` once saved; `params` by name as `{"old", "new"}`;
//! `rejected` and `restored` for a rollback; `save` as `params-save`'s), `reboot` and `dfu` as
//! `{"reboot", "accepted"}`, `params` as `{"store"}` (`null`
//! where params aren't kept), `params-save` and `params-erase` as `{"reply", "activity",
//! "done"}` (`activity` the store's last state, `null` when refused), `log` as `{"log", "ok"}`
//! (`log` the bridge's `FlightLogStatus`, `ok` the exit status's verdict), `stages` as
//! `{"stages", "untimed_us", "sensors_us", "reset"}` (`stages` the bridge's `StageTiming`,
//! `null` where stages aren't timed, `untimed_us` the longest tick less its stages, `sensors_us`
//! the `Estimate` stage in it less the estimator's parts, `null` without parts, and `reset`
//! whether `--reset` zeroed it), `arm` and `disarm` as the pilot's answer (`result` one of
//! `armed`, `already_armed`, `disarmed`, `already_disarmed`, `refused`, `flying`, `busy`,
//! `no_flight_controller`, `no_answer`; `armed`, `hold_s`, `blockers` by name, `error`) plus
//! `http_status`, `autotune` as `{"autotune"}` (the bridge's `AutotuneProgress`: `"Started"`,
//! `{"Refused": "NotArmed"}`, `"Reverted"`, `"Idle"`), `board-check` as `{"checks", "passed"}` (each check `{"check", "verdict",
//! "value", "band", "source"}`), and a failed request as
//! `{"error", "http_status"}` (`http_status` `null` when the bridge didn't answer).
//!
//! | Status | Meaning |
//! |---|---|
//! | 0 | answered: healthy, a crash report (or none), raw readings, a calibration fitted (with `--apply`: set and saved), the param store's state, params saved or erased, the flight log ready or logging with no frame dropped and no card write failed since boot, the stages' timing, armed or disarmed (or already), an autotune started or stopped (or none to stop), every board check passed or skipped |
//! | 1 | answered no: unhealthy, a reboot refused or unsupported, no magnetometer, no fit, with `--apply` a fit that fails its check, the vehicle armed, firmware without the `MAG_` params, a param rejected (all set back), or the save refused or failed, a save or erase refused, unsupported, failed, or still running after the wait, the flight log not ready (no card, full, an error, unsupported), a frame dropped, a card write failed, or stages not timed, an arm refused (its blockers named, or none: the re-arm quiet after a touchdown, a crash, or an arm refused for its lean, or the link not handed over), a disarm not forced while `landed` reads false, or a mission commanding the vehicle or another arm or disarm pending, an autotune start refused (disarmed, running, no probe buffer), a board check failed |
//! | 2 | usage error: also `arm`, `disarm`, or `autotune` with `--serial`, a `--hold-s` the pilot refuses, or a `--force` other than `drop` |
//! | 3 | no answer: the bridge or the serial port unreachable, the board silent on the port, no flight controller on the link (HTTP 503), another request in flight or one of the same kind just timed out (409), the flight controller silent (504), or a response that doesn't parse; with `--apply`, a param with no echo (what is set is unknown) |
//!
//! ```text
//! just bridge                      # in one terminal, with the flight controller on its link
//! cargo run --bin fc_diag -- health
//! cargo run --bin fc_diag -- --json health
//! cargo run --bin fc_diag -- --bridge 192.168.1.30:14580 reboot
//! cargo run --bin fc_diag -- mag-cal --duration-s 90
//! cargo run --bin fc_diag -- --json mag-cal --apply
//! cargo run --bin fc_diag -- --serial /dev/cu.usbmodem2101 dfu   # no bridge running
//! cargo run --bin fc_diag -- --json params-save
//! cargo run --bin fc_diag -- --json log
//! cargo run --bin fc_diag -- stages
//! cargo run --bin fc_diag -- stages --reset
//! cargo run --bin fc_diag -- arm --hold-s 300   # through the pilot, held 5 minutes
//! cargo run --bin fc_diag -- --json disarm
//! cargo run --bin fc_diag -- autotune start   # armed through the pilot first
//! cargo run --bin fc_diag -- board-check --serial /dev/cu.usbmodem2101
//! cargo run --bin fc_diag -- board-check --auto --json
//! ```

use std::fmt::Write as _;
use std::io::{Read, Write};
use std::net::{TcpStream, ToSocketAddrs};
use std::process;
use std::time::{Duration, Instant};

use clap::{CommandFactory, Parser, Subcommand};
use lapwing_link::autotune::AutotuneProgress;
use lapwing_link::diagnostics::{
    BusHealth, CrashReport, DiagnosticsReply, DiagnosticsRequest, FaultRecord, FlightLogStatus,
    HealthReport, LogState, ParamStoreStatus, RawSensors, RebootReply, StageId, StageTiming,
    StoreActivity, StoreBoot, StoreReply, TaskHealth,
};
use lapwing_link::lapwing::estimation::{GnssFix, GnssSample, SensorKind, SensorStatus};
use lapwing_link::lapwing::nalgebra::Vector3;
use lapwing_link::serial::SerialLink;
use lapwing_link::{Downlink, LinkError, MAX_FRAME_LEN, RecvMessage, SendMessage, Uplink};
use lapwing_tools::mag_fit::{self, FitError, MagFit};
use serde_json::{Map, Value, json};
use thiserror::Error;

mod apply;
mod bench;
mod board_check;
#[cfg(test)]
mod tests;

/// Ask the flight controller for its diagnostics through the bridge.
#[derive(Parser)]
#[command(name = "fc_diag")]
struct Args {
    /// The bridge's HTTP server (its `--http-bind`).
    #[arg(long, global = true, default_value = "127.0.0.1:14580")]
    bridge: String,
    /// Ask the board on this serial port (its USB, e.g. `/dev/cu.usbmodem*` or
    /// `/dev/ttyACM0`) directly, not through the bridge.
    #[arg(long, global = true, value_name = "PATH", conflicts_with = "bridge")]
    serial: Option<String>,
    /// How long to wait for the bridge's answer, in s: longer than the bridge's own wait for
    /// the flight controller (3 s).
    #[arg(long = "timeout-s", global = true, value_name = "S", default_value = "5", value_parser = parse_timeout)]
    timeout: Duration,
    /// How long `params-save` and `params-erase` wait for the save or erase to end, in s: a
    /// sector's erase takes up to 4 s (2 s typical), and an erase clears two.
    #[arg(long = "store-wait-s", value_name = "S", default_value = "15", value_parser = parse_timeout)]
    store_wait: Duration,
    /// Print one JSON object rather than tables.
    #[arg(long, global = true)]
    json: bool,
    #[command(subcommand)]
    command: Request,
}

/// What to ask.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Subcommand)]
enum Request {
    /// The health report; exits 1 when a sensor the vehicle is built with isn't healthy.
    Health,
    /// Why the flight controller last reset.
    Crash,
    /// The sensors' newest readings before calibration.
    Raw,
    /// Fit the magnetometer's calibration while the vehicle is turned through every
    /// orientation; exits 1 when it can't.
    MagCal {
        /// How long to read, in s.
        #[arg(long = "duration-s", value_name = "S", default_value = "60")]
        duration_s: u32,
        /// How often to read, in Hz.
        #[arg(long = "rate-hz", value_name = "HZ", default_value = "20")]
        rate_hz: u32,
        /// Set the fit's `MAG_` params on the flight controller and save them, once the fit
        /// passes its check; refused while armed, set back if any is rejected.
        #[arg(long)]
        apply: bool,
    },
    /// Restart the flight controller; exits 1 unless it accepts.
    Reboot,
    /// Restart the flight controller into its bootloader, to flash it; exits 1 unless it
    /// accepts.
    Dfu,
    /// The param store: what the boot loaded, and the last save or erase.
    Params,
    /// Keep the params' current values across a power cycle, waiting for the save to end;
    /// exits 1 unless it saved.
    ParamsSave,
    /// Forget the kept params (the next boot flies the defaults), waiting for the erase to
    /// end; exits 1 unless it erased.
    ParamsErase,
    /// The on-board flight log; exits 1 unless it is ready or logging with no frame dropped and
    /// no card write failed since boot.
    Log,
    /// Where the flight loop's tick spends its time, stage by stage and by the estimator's
    /// parts; exits 1 when the flight controller doesn't time its stages.
    Stages {
        /// Zero the timing after reading it (allowed armed), so the next `stages` covers only
        /// the ticks since.
        #[arg(long)]
        reset: bool,
    },
    /// Arm the vehicle through the pilot, which holds the arm, then disarms it; exits 1 when
    /// refused (an arm blocker, a mission flying). Needs the pilot: not with `--serial`.
    Arm {
        /// How long the pilot holds the arm before it disarms the vehicle, in s (the pilot
        /// takes 1 to 3600).
        #[arg(long = "hold-s", value_name = "S", default_value = "120")]
        hold_s: u32,
    },
    /// Disarm the vehicle through the pilot; exits 1 when refused (guidance reads it in the air, a mission
    /// flying). Needs the pilot: not with `--serial`.
    Disarm {
        /// Disarm even while guidance reads the vehicle in the air or a mission flies it: `drop`,
        /// spelled out, since a vehicle in the air falls. For one seen standing on the ground.
        #[arg(long, value_enum, value_name = "drop")]
        force: Option<Force>,
    },
    /// Start or stop the flight controller's autotune through the pilot; exits 1 when a start
    /// is refused (disarmed, already running). Needs the pilot: not with `--serial`.
    Autotune {
        /// `start` where the vehicle is, or `stop`, putting back the gains the run started from.
        #[arg(value_enum)]
        action: TuneAction,
    },
    /// The board suite: checks the board and each sensor against its bands, guiding the
    /// operator through tilts and a turn; exits 1 when a check fails.
    BoardCheck {
        /// Skip the guided steps: the board sits flat and still.
        #[arg(long)]
        auto: bool,
        /// Require a GNSS receiver with a fix (outdoors).
        #[arg(long)]
        gnss: bool,
        /// Run one guided step alone: its prompt, then its rows (agent-driven: say the step,
        /// then run it).
        #[arg(long, value_enum, conflicts_with_all = ["auto", "gnss"])]
        pose: Option<board_check::PoseStep>,
        /// How long the operator gets to reach each pose, in s: time to read a prompt and move
        /// the board.
        #[arg(long = "pose-timeout-s", value_name = "S", default_value = "20", value_parser = parse_pose_timeout)]
        pose_timeout: Duration,
    },
}

/// What `disarm --force` takes, naming what it does to a vehicle in the air.
#[derive(Clone, Copy, Debug, PartialEq, Eq, clap::ValueEnum)]
enum Force {
    /// The vehicle falls if it is in the air.
    Drop,
}

/// What `autotune` asks.
#[derive(Clone, Copy, Debug, PartialEq, Eq, clap::ValueEnum)]
enum TuneAction {
    /// Start a run where the vehicle is.
    Start,
    /// Stop the run, putting back the gains it started from.
    Stop,
}

impl Args {
    /// Where requests go: the serial port when given, the bridge otherwise.
    fn via(&self) -> Via<'_> {
        match &self.serial {
            Some(path) => Via::Serial {
                path,
                baud: SERIAL_BAUD,
            },
            None => Via::Bridge(&self.bridge),
        }
    }
}

/// The baud rate `--serial` opens at; the board's USB-CDC ignores it, and the bridge's README
/// gives the same.
const SERIAL_BAUD: u32 = 921_600;

/// Where a request goes.
#[derive(Debug, Clone, Copy)]
enum Via<'a> {
    /// The bridge's HTTP server at this address.
    Bridge(&'a str),
    /// The flight controller's link on this serial port.
    Serial { path: &'a str, baud: u32 },
}

impl Request {
    /// What goes over the link; `None` for `arm` and `disarm`, which only the pilot serves.
    fn link_request(self) -> Option<DiagnosticsRequest> {
        let request = match self {
            Request::Health => DiagnosticsRequest::Health,
            Request::Crash => DiagnosticsRequest::CrashReport,
            Request::Raw | Request::MagCal { .. } => DiagnosticsRequest::RawSensors,
            Request::Reboot => DiagnosticsRequest::Reboot {
                to_bootloader: false,
            },
            Request::Dfu => DiagnosticsRequest::Reboot {
                to_bootloader: true,
            },
            Request::Params => DiagnosticsRequest::ParamStore,
            Request::ParamsSave => DiagnosticsRequest::SaveParams,
            Request::ParamsErase => DiagnosticsRequest::EraseParams,
            Request::Log => DiagnosticsRequest::FlightLog,
            Request::Stages { reset: false } => DiagnosticsRequest::StageTiming,
            Request::Stages { reset: true } => DiagnosticsRequest::StageTimingReset,
            Request::Arm { .. }
            | Request::Disarm { .. }
            | Request::Autotune { .. }
            | Request::BoardCheck { .. } => return None,
        };
        Some(request)
    }

    /// The bridge route's method and path.
    fn route(self) -> (&'static str, &'static str) {
        match self {
            Request::Arm { .. } => ("POST", "/arm"),
            Request::Disarm { .. } => ("POST", "/disarm"),
            Request::Autotune {
                action: TuneAction::Start,
            } => ("POST", "/autotune/start"),
            Request::Autotune {
                action: TuneAction::Stop,
            } => ("POST", "/autotune/stop"),
            Request::BoardCheck { .. } => ("GET", "/status"),
            request => match request.link_request() {
                Some(link_request) => diagnostics_route(link_request),
                None => unreachable!(
                    "only arm, disarm, autotune, and board-check go over no link request"
                ),
            },
        }
    }
}

/// The bridge's route for a diagnostics request: its method and path.
fn diagnostics_route(request: DiagnosticsRequest) -> (&'static str, &'static str) {
    match request {
        DiagnosticsRequest::Health => ("GET", "/diagnostics/health"),
        DiagnosticsRequest::CrashReport => ("GET", "/diagnostics/crash"),
        DiagnosticsRequest::RawSensors => ("GET", "/diagnostics/raw-sensors"),
        DiagnosticsRequest::Reboot {
            to_bootloader: false,
        } => ("POST", "/diagnostics/reboot"),
        DiagnosticsRequest::Reboot {
            to_bootloader: true,
        } => ("POST", "/diagnostics/dfu"),
        DiagnosticsRequest::ParamStore => ("GET", "/diagnostics/params"),
        DiagnosticsRequest::SaveParams => ("POST", "/diagnostics/params/save"),
        DiagnosticsRequest::EraseParams => ("POST", "/diagnostics/params/erase"),
        DiagnosticsRequest::FlightLog => ("GET", "/diagnostics/log"),
        DiagnosticsRequest::StageTiming => ("GET", "/diagnostics/stages"),
        DiagnosticsRequest::StageTimingReset => ("POST", "/diagnostics/stages/reset"),
    }
}

/// Parses `--timeout-s`: seconds, positive and finite.
fn parse_timeout(s: &str) -> Result<Duration, String> {
    let seconds: f64 = s
        .trim()
        .parse()
        .map_err(|e| format!("{s:?} is not a number: {e}"))?;
    match Duration::try_from_secs_f64(seconds) {
        Ok(timeout) if !timeout.is_zero() => Ok(timeout),
        _ => Err(format!("must be positive and finite seconds, got {s}")),
    }
}

/// Parses `--pose-timeout-s`: a timeout no shorter than the hold a pose needs, which a
/// shorter one could never see.
fn parse_pose_timeout(s: &str) -> Result<Duration, String> {
    let timeout = parse_timeout(s)?;
    if timeout < board_check::STEADY {
        return Err(format!(
            "must be at least the {} s a pose is held, got {s}",
            board_check::STEADY.as_secs_f32()
        ));
    }
    Ok(timeout)
}

/// Exit status: answered yes.
const ANSWERED: i32 = 0;
/// Exit status: answered no (unhealthy, refused, unsupported).
const ANSWERED_NO: i32 = 1;
/// Exit status: a usage error, as clap exits for a malformed command line.
const USAGE: i32 = 2;
/// Exit status: no answer.
const NO_ANSWER: i32 = 3;

fn main() {
    let args = Args::parse();
    if let Some(why) = needs_the_pilot(&args) {
        Args::command()
            .error(clap::error::ErrorKind::ArgumentConflict, why)
            .exit();
    }
    let (text, status) = match args.command {
        Request::MagCal {
            duration_s,
            rate_hz,
            apply,
        } => mag_cal(
            &args,
            Duration::from_secs(u64::from(duration_s)),
            rate_hz,
            apply,
        ),
        Request::ParamsSave | Request::ParamsErase => store_action(&args),
        Request::Arm { .. } | Request::Disarm { .. } => arm_switch(&args),
        Request::Autotune { .. } => autotune(&args),
        Request::BoardCheck {
            auto,
            gnss,
            pose,
            pose_timeout,
        } => board_check_run(
            &args,
            board_check::Options {
                auto,
                commit: checked_out_commit(),
                gnss,
                pose,
                pose_timeout,
            },
        ),
        // The reply doesn't say it was reset; the request does.
        request @ Request::Stages { reset: true } => match ask(args.via(), request, args.timeout) {
            Ok(DiagnosticsReply::StageTiming(timing)) => {
                stages_answer(timing.as_ref(), true, args.json)
            }
            Ok(reply) => answer(&reply, args.json),
            Err(error) => failure(&error, args.json),
        },
        request => match ask(args.via(), request, args.timeout) {
            Ok(reply) => answer(&reply, args.json),
            Err(error) => failure(&error, args.json),
        },
    };
    println!("{text}");
    process::exit(status);
}

/// Why `args` is a usage error: `arm`, `disarm`, or `autotune` with `--serial`. An arm needs a
/// source that heartbeats the flight controller for as long as it holds, which only the pilot
/// is, and an autotune flies only armed.
fn needs_the_pilot(args: &Args) -> Option<&'static str> {
    let switches = matches!(
        args.command,
        Request::Arm { .. } | Request::Disarm { .. } | Request::Autotune { .. }
    );
    (switches && args.serial.is_some())
        .then_some("arm, disarm, and autotune go through the pilot, not --serial")
}

/// How much longer than `--timeout-s` an arm or a disarm may take: the pilot's own wait for
/// its arm service (10 s: a health report, the arm, and a second report).
const ARM_ROUTE_WAIT: Duration = Duration::from_secs(10);

/// Arms or disarms the vehicle through the pilot (`POST /arm?hold_s=<n>`, `POST /disarm`,
/// `POST /disarm?force=drop`).
fn arm_switch(args: &Args) -> (String, i32) {
    let (method, path) = args.command.route();
    let target = match args.command {
        Request::Arm { hold_s } => format!("{path}?hold_s={hold_s}"),
        Request::Disarm {
            force: Some(Force::Drop),
        } => format!("{path}?force=drop"),
        _ => path.to_owned(),
    };
    let response = http(
        &args.bridge,
        method,
        &target,
        "",
        args.timeout + ARM_ROUTE_WAIT,
    );
    match response.and_then(|response| status_and_body(&response)) {
        Ok((status, body)) => arm_text(status, body, args.json),
        Err(error) => failure(&error, args.json),
    }
}

/// The text for the pilot's answer to an arm or disarm (HTTP `status`, JSON `body`) and its exit
/// status: [`ANSWERED`] for `200` (armed, disarmed, already so), [`ANSWERED_NO`] for `409`
/// (refused, flying, busy), [`USAGE`] for `400` (a hold out of range), [`NO_ANSWER`] for the
/// rest (no flight controller, no answer).
fn arm_text(status: u16, body: Value, as_json: bool) -> (String, i32) {
    let exit = match status {
        200 => ANSWERED,
        409 => ANSWERED_NO,
        400 => USAGE,
        _ => NO_ANSWER,
    };
    if as_json {
        let mut json = body;
        if let Some(object) = json.as_object_mut() {
            object.insert("http_status".to_owned(), Value::from(status));
        }
        return (json.to_string(), exit);
    }
    let result = body["result"].as_str().unwrap_or("no result");
    let error = body["error"].as_str().unwrap_or("no reason given");
    let text = match (result, body["hold_s"].as_u64()) {
        ("armed" | "already_armed", Some(hold_s)) => {
            format!(
                "{}: held {hold_s} s, then disarmed",
                result.replace('_', " ")
            )
        }
        ("armed" | "already_armed" | "disarmed" | "already_disarmed", _) => {
            result.replace('_', " ")
        }
        ("refused", _) => {
            let blockers: Vec<_> = body["blockers"]
                .as_array()
                .into_iter()
                .flatten()
                .filter_map(Value::as_str)
                .collect();
            if blockers.is_empty() {
                format!("refused: {error}")
            } else {
                format!("refused: {}", blockers.join(", "))
            }
        }
        ("flying" | "busy", _) => format!("{result}: {error}"),
        _ => format!("fc_diag: HTTP {status}: {error}"),
    };
    (text, exit)
}

/// Starts or stops the flight controller's autotune through the pilot
/// (`POST /autotune/start`, `POST /autotune/stop`).
fn autotune(args: &Args) -> (String, i32) {
    let (method, path) = args.command.route();
    let progress = http(&args.bridge, method, path, "", args.timeout).and_then(|response| {
        serde_json::from_str(ok_body(&response)?).map_err(|e| AskError::BadResponse(e.to_string()))
    });
    match progress {
        Ok(progress) => autotune_answer(progress, args.json),
        Err(error) => failure(&error, args.json),
    }
}

/// The text for the flight controller's answer to an autotune start or stop, and its exit
/// status: [`ANSWERED`] for a start, a stop, or no run to stop, [`ANSWERED_NO`] for a refused
/// start or anything else.
fn autotune_answer(progress: AutotuneProgress, as_json: bool) -> (String, i32) {
    let (text, exit) = match progress {
        AutotuneProgress::Started => ("started".to_owned(), ANSWERED),
        AutotuneProgress::Refused(why) => (format!("refused: {why:?}"), ANSWERED_NO),
        AutotuneProgress::Reverted => ("stopped: start gains back".to_owned(), ANSWERED),
        AutotuneProgress::Idle => ("idle: no run to stop".to_owned(), ANSWERED),
        other => (format!("unexpected answer: {other:?}"), ANSWERED_NO),
    };
    if as_json {
        return (json!({ "autotune": progress }).to_string(), exit);
    }
    (text, exit)
}

/// Reads the magnetometer at `rate_hz` for `duration`, then fits its calibration, and with
/// `apply` sets and saves it ([`apply::run`]). Stops at the first request that gets no answer.
fn mag_cal(args: &Args, duration: Duration, rate_hz: u32, apply: bool) -> (String, i32) {
    let period = Duration::from_secs(1) / rate_hz.max(1);
    let start = Instant::now();
    let mut readings = Vec::new();
    let mut last_progress = start;
    eprintln!(
        "mag-cal: turn the vehicle slowly through every orientation for {} s",
        duration.as_secs()
    );
    while start.elapsed() < duration {
        let tick = Instant::now();
        match ask(args.via(), args.command, args.timeout) {
            Ok(DiagnosticsReply::RawSensors(RawSensors {
                mag_ut: Some(field),
                ..
            })) => readings.push(Vector3::new(field.x, field.y, field.z).cast::<f64>()),
            Ok(_) => return no_magnetometer(args.json),
            Err(error) => return failure(&error, args.json),
        }
        if last_progress.elapsed() >= Duration::from_secs(5) {
            last_progress = Instant::now();
            eprintln!(
                "mag-cal: {} readings, {} s left",
                readings.len(),
                duration.saturating_sub(start.elapsed()).as_secs()
            );
        }
        std::thread::sleep(period.saturating_sub(tick.elapsed()));
    }
    match mag_fit::fit(&readings) {
        Ok(fit) if apply => apply::run(args, &fit),
        fit => mag_cal_text(&fit, readings.len(), args.json),
    }
}

/// How often [`store_action`] asks the store's state while a save or erase runs.
const STORE_POLL: Duration = Duration::from_millis(250);

/// Asks for a save or an erase, then the store's state until it ends or `--store-wait-s`
/// passes.
fn store_action(args: &Args) -> (String, i32) {
    match store_wait(args, args.command) {
        Ok((reply, activity)) => store_text(args.command, reply, activity, args.json),
        Err(error) => failure(&error, args.json),
    }
}

/// Asks for `request`, a save or an erase, then the store's state until it ends or
/// `--store-wait-s` passes: the reply, and the store's last state (`None` unless it started).
fn store_wait(
    args: &Args,
    request: Request,
) -> Result<(StoreReply, Option<StoreActivity>), AskError> {
    let reply = match ask(args.via(), request, args.timeout)? {
        DiagnosticsReply::SaveParams(reply) | DiagnosticsReply::EraseParams(reply) => reply,
        _ => return Err(AskError::BadResponse("a reply of another kind".to_owned())),
    };
    if reply != StoreReply::Started {
        return Ok((reply, None));
    }
    let start = Instant::now();
    let mut activity = None;
    while start.elapsed() < args.store_wait {
        std::thread::sleep(STORE_POLL);
        match ask(args.via(), Request::Params, args.timeout) {
            Ok(DiagnosticsReply::ParamStore(status)) => {
                activity = status.map(|status| status.activity);
                if !activity.is_some_and(running) {
                    break;
                }
            }
            // A missed answer: the next one may come.
            Ok(_) | Err(AskError::Http { .. } | AskError::Silent { .. }) => {}
            Err(error) => return Err(error),
        }
    }
    Ok((reply, activity))
}

/// Whether a save or an erase is still running.
fn running(activity: StoreActivity) -> bool {
    matches!(activity, StoreActivity::Saving | StoreActivity::Erasing)
}

/// The text for a save's or an erase's end and its exit status: [`ANSWERED`] once it saved
/// (`params-save`) or erased (`params-erase`), [`ANSWERED_NO`] otherwise.
fn store_text(
    request: Request,
    reply: StoreReply,
    activity: Option<StoreActivity>,
    as_json: bool,
) -> (String, i32) {
    let done = store_done(request, activity);
    let text = if as_json {
        store_json(reply, activity, done).to_string()
    } else {
        store_line(reply, activity)
    };
    (text, if done { ANSWERED } else { ANSWERED_NO })
}

/// Whether `request`'s save or erase ended done: saved, or erased.
fn store_done(request: Request, activity: Option<StoreActivity>) -> bool {
    matches!(
        (request, activity),
        (Request::ParamsSave, Some(StoreActivity::Saved { .. }))
            | (Request::ParamsErase, Some(StoreActivity::Erased))
    )
}

/// A save's or an erase's end as JSON: `{"reply", "activity", "done"}`.
fn store_json(reply: StoreReply, activity: Option<StoreActivity>, done: bool) -> Value {
    json!({ "reply": reply, "activity": activity, "done": done })
}

/// A save's or an erase's end as a line.
fn store_line(reply: StoreReply, activity: Option<StoreActivity>) -> String {
    match activity {
        Some(activity) => format!("{reply:?}: {}", activity_text(activity)),
        None => format!("{reply:?}"),
    }
}

/// The param store's state as text.
fn store_status_text(status: Option<&ParamStoreStatus>) -> String {
    let Some(status) = status else {
        return "no param store: params aren't kept (a simulator)".to_owned();
    };
    let boot = match status.boot {
        StoreBoot::Empty => "empty: the firmware's defaults".to_owned(),
        StoreBoot::Invalid => "no valid record: the firmware's defaults".to_owned(),
        StoreBoot::Loaded {
            slot,
            sequence,
            stored,
            applied,
            unknown,
            rejected,
        } => format!(
            "loaded sector {slot:?}, sequence {sequence}: {stored} stored, {applied} applied, \
             {unknown} unknown, {rejected} rejected"
        ),
        other => format!("{other:?}"),
    };
    format!("boot: {boot}\nlast: {}", activity_text(status.activity))
}

/// A save's or an erase's state as text.
fn activity_text(activity: StoreActivity) -> String {
    match activity {
        StoreActivity::Idle => "no save or erase since boot".to_owned(),
        StoreActivity::Saving => "saving".to_owned(),
        StoreActivity::Saved { sequence, stored } => {
            format!("saved sequence {sequence}, {stored} params changed from their defaults")
        }
        StoreActivity::Erasing => "erasing".to_owned(),
        StoreActivity::Erased => "erased: the next boot flies the defaults".to_owned(),
        StoreActivity::Failed(failure) => format!("failed: {failure:?}"),
        other => format!("{other:?}"),
    }
}

/// The text for a reply with no magnetometer reading, and [`ANSWERED_NO`].
fn no_magnetometer(as_json: bool) -> (String, i32) {
    let why = "the flight controller reports no magnetometer reading";
    let text = if as_json {
        json!({ "error": why, "samples": 0 }).to_string()
    } else {
        format!("mag-cal: {why}")
    };
    (text, ANSWERED_NO)
}

/// The text for a fit (or why there is none) over `samples` readings, and its exit status:
/// [`ANSWERED`] for a fit, whether or not it passes its check.
fn mag_cal_text(fit: &Result<MagFit, FitError>, samples: usize, as_json: bool) -> (String, i32) {
    let fit = match fit {
        Ok(fit) => fit,
        Err(error) => {
            let text = if as_json {
                json!({ "error": error.to_string(), "samples": samples }).to_string()
            } else {
                format!("mag-cal: no fit from {samples} readings: {error}")
            };
            return (text, ANSWERED_NO);
        }
    };
    if as_json {
        return (json!({ "fit": fit_json(fit) }).to_string(), ANSWERED);
    }
    let mut out = fit_summary(fit);
    let _ = writeln!(out, "\n| Param | Value |\n|---|---:|");
    for (name, value) in fit.params() {
        let _ = writeln!(out, "| {name} | {value} |");
    }
    out.push_str("\nset and save them with `fc_diag mag-cal --apply`");
    (out, ANSWERED)
}

/// A fit as JSON: `hard_iron_ut`, `soft_iron` by rows, `field_ut`, `residual_ut`, `samples`,
/// `coverage`, `params` (the `MAG_` params by name), and `check` (`null` when it passes, else
/// why not).
fn fit_json(fit: &MagFit) -> Value {
    let h = &fit.hard_iron_ut;
    let rows: Vec<[f64; 3]> = (0..3)
        .map(|r| {
            [
                fit.soft_iron[(r, 0)],
                fit.soft_iron[(r, 1)],
                fit.soft_iron[(r, 2)],
            ]
        })
        .collect();
    let params: Map<String, Value> = fit
        .params()
        .into_iter()
        .map(|(name, value)| (name.to_owned(), Value::from(value)))
        .collect();
    json!({
        "hard_iron_ut": [h.x, h.y, h.z],
        "soft_iron": rows,
        "field_ut": fit.field_ut,
        "residual_ut": fit.residual_ut,
        "samples": fit.samples,
        "coverage": fit.coverage,
        "params": params,
        "check": fit.check().err().map(|why| why.to_string()),
    })
}

/// A fit's first lines: its readings, coverage, field, and residual, then whether it passes its
/// check.
fn fit_summary(fit: &MagFit) -> String {
    let check = match fit.check() {
        Ok(()) => "ok".to_owned(),
        Err(why) => format!("FAILS: {why}"),
    };
    format!(
        "mag-cal: {} readings, coverage {:.2}, field {:.1} µT, residual {:.2} µT\ncheck: {check}\n",
        fit.samples, fit.coverage, fit.field_ut, fit.residual_ut
    )
}

/// Why a request got no answer.
#[derive(Debug, Error)]
enum AskError {
    /// The bridge couldn't be reached, or broke off.
    #[error("bridge at {addr}: {source}")]
    Io {
        addr: String,
        source: std::io::Error,
    },
    /// The bridge answered with an HTTP error.
    #[error("HTTP {status}: {why}")]
    Http { status: u16, why: String },
    /// The bridge's response didn't parse.
    #[error("bad response from the bridge: {0}")]
    BadResponse(String),
    /// The serial port couldn't be opened, read, or written: missing, or held by a pilot.
    #[error("serial port {path}: {why}")]
    Serial { path: String, why: String },
    /// No reply on the serial port before the timeout: no flight controller there, or one on
    /// another protocol version (its frames don't decode).
    #[error("no reply on {path} within {timeout:?}")]
    Silent { path: String, timeout: Duration },
}

impl AskError {
    fn http_status(&self) -> Option<u16> {
        match self {
            AskError::Http { status, .. } => Some(*status),
            _ => None,
        }
    }
}

/// Sends `request` and reads the flight controller's reply.
fn ask(via: Via<'_>, request: Request, timeout: Duration) -> Result<DiagnosticsReply, AskError> {
    match via {
        Via::Bridge(addr) => ask_bridge(addr, request, timeout),
        Via::Serial { path, baud } => ask_serial(path, baud, request, timeout),
    }
}

/// Sends `request` to the flight controller on the serial port at `path` and waits up to
/// `timeout` for its reply, skipping the telemetry it streams meanwhile.
fn ask_serial(
    path: &str,
    baud: u32,
    request: Request,
    timeout: Duration,
) -> Result<DiagnosticsReply, AskError> {
    let serial = |why: String| AskError::Serial {
        path: path.to_owned(),
        why,
    };
    let link_request = request
        .link_request()
        .ok_or_else(|| serial("only the pilot arms and disarms".to_owned()))?;
    let mut link = SerialLink::open(path, baud).map_err(|e| serial(e.to_string()))?;
    recv_reply(&mut link, path, link_request, timeout)
}

/// Sends `request` on `link` (the port at `path`) and waits up to `timeout` for its reply,
/// skipping the telemetry it streams meanwhile.
fn recv_reply(
    link: &mut SerialLink,
    path: &str,
    request: DiagnosticsRequest,
    timeout: Duration,
) -> Result<DiagnosticsReply, AskError> {
    let serial = |why: String| AskError::Serial {
        path: path.to_owned(),
        why,
    };
    let mut buf = [0u8; MAX_FRAME_LEN];
    link.send_message(&Uplink::Diagnostics(request), &mut buf)
        .map_err(|e| serial(e.to_string()))?;
    let start = Instant::now();
    while start.elapsed() < timeout {
        match link.recv_message::<Downlink>(&mut buf) {
            Ok(Some(Downlink::Diagnostics(reply))) if answers(&reply, request) => {
                return Ok(reply);
            }
            Ok(Some(_)) | Err(LinkError::Decode(_)) => {}
            Ok(None) => std::thread::sleep(SERIAL_POLL),
            Err(e) => return Err(serial(e.to_string())),
        }
    }
    Err(AskError::Silent {
        path: path.to_owned(),
        timeout,
    })
}

/// How long [`ask_serial`] waits when nothing is waiting on the port: the board streams state
/// at 50 Hz, so a frame is rarely further off.
const SERIAL_POLL: Duration = Duration::from_millis(5);

/// Whether `reply` is the kind `request` asks for: a late reply to an earlier request isn't.
fn answers(reply: &DiagnosticsReply, request: DiagnosticsRequest) -> bool {
    matches!(
        (reply, request),
        (DiagnosticsReply::Health(_), DiagnosticsRequest::Health)
            | (
                DiagnosticsReply::CrashReport(_),
                DiagnosticsRequest::CrashReport
            )
            | (
                DiagnosticsReply::RawSensors(_),
                DiagnosticsRequest::RawSensors
            )
            | (
                DiagnosticsReply::Reboot(_),
                DiagnosticsRequest::Reboot { .. }
            )
            | (
                DiagnosticsReply::ParamStore(_),
                DiagnosticsRequest::ParamStore
            )
            | (
                DiagnosticsReply::SaveParams(_),
                DiagnosticsRequest::SaveParams
            )
            | (
                DiagnosticsReply::EraseParams(_),
                DiagnosticsRequest::EraseParams
            )
            | (
                DiagnosticsReply::FlightLog(_),
                DiagnosticsRequest::FlightLog
            )
            | (
                DiagnosticsReply::StageTiming(_),
                DiagnosticsRequest::StageTiming | DiagnosticsRequest::StageTimingReset
            )
    )
}

/// Sends `request` to the bridge at `addr` and reads the flight controller's reply.
fn ask_bridge(
    addr: &str,
    request: Request,
    timeout: Duration,
) -> Result<DiagnosticsReply, AskError> {
    let (method, path) = request.route();
    parse_response(&http(addr, method, path, "", timeout)?)
}

/// Sends the diagnostics `request` to the bridge at `addr` and reads the flight controller's
/// reply.
fn ask_bridge_request(
    addr: &str,
    request: DiagnosticsRequest,
    timeout: Duration,
) -> Result<DiagnosticsReply, AskError> {
    let (method, path) = diagnostics_route(request);
    parse_response(&http(addr, method, path, "", timeout)?)
}

/// Runs the board suite ([`board_check`]) through the pilot or on the serial port, against the
/// commit checked out, and prints its table (or `{"checks", "passed"}` as JSON). Exits
/// [`ANSWERED`] when no check fails, [`ANSWERED_NO`] when one does, [`NO_ANSWER`] when the
/// flight controller stops answering.
fn board_check_run(args: &Args, options: board_check::Options) -> (String, i32) {
    let rows = match args.via() {
        Via::Bridge(addr) => board_check::run(
            &mut bench::PilotBench {
                addr,
                timeout: args.timeout,
            },
            &options,
        ),
        Via::Serial { path, baud } => board_check::run(
            &mut bench::SerialBench {
                path,
                baud,
                timeout: args.timeout,
                link: None,
            },
            &options,
        ),
    };
    match rows {
        Ok(rows) => board_check_answer(&rows, args.json),
        Err(error) => failure(&error, args.json),
    }
}

/// The board suite's `rows` as text or JSON, and the exit status they mean.
fn board_check_answer(rows: &[board_check::Row], as_json: bool) -> (String, i32) {
    let passed = board_check::passed(rows);
    let status = if passed { ANSWERED } else { ANSWERED_NO };
    let text = if as_json {
        let checks: Vec<Value> = rows.iter().map(board_check::Row::json).collect();
        json!({"checks": checks, "passed": passed}).to_string()
    } else {
        board_check::table(rows)
    };
    (text, status)
}

/// The commit checked out, its first 10 hex digits as the firmware's stamp gives them; `None`
/// outside a git checkout.
fn checked_out_commit() -> Option<String> {
    let output = process::Command::new("git")
        .args(["rev-parse", "--short=10", "HEAD"])
        .output()
        .ok()?;
    let commit = String::from_utf8(output.stdout).ok()?.trim().to_owned();
    (output.status.success() && !commit.is_empty()).then_some(commit)
}

/// Sends one HTTP request with `body` to the bridge at `addr` and reads the whole response.
fn http(
    addr: &str,
    method: &str,
    path: &str,
    body: &str,
    timeout: Duration,
) -> Result<String, AskError> {
    let io = |source| AskError::Io {
        addr: addr.to_owned(),
        source,
    };
    let socket = addr
        .to_socket_addrs()
        .map_err(io)?
        .next()
        .ok_or_else(|| AskError::BadResponse(format!("{addr} resolves to no address")))?;
    let mut stream = TcpStream::connect_timeout(&socket, timeout).map_err(io)?;
    stream.set_read_timeout(Some(timeout)).map_err(io)?;
    stream.set_write_timeout(Some(timeout)).map_err(io)?;
    let head = format!(
        "{method} {path} HTTP/1.1\r\nHost: {addr}\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
        body.len()
    );
    stream.write_all(head.as_bytes()).map_err(io)?;
    stream.write_all(body.as_bytes()).map_err(io)?;
    let mut response = String::new();
    stream.read_to_string(&mut response).map_err(io)?;
    Ok(response)
}

/// The reply in an HTTP response: a `200`'s body, or the error a non-`200` names.
fn parse_response(response: &str) -> Result<DiagnosticsReply, AskError> {
    let body = ok_body(response)?;
    serde_json::from_str(body).map_err(|e| AskError::BadResponse(e.to_string()))
}

/// A response's status code and body.
fn split_response(response: &str) -> Result<(u16, &str), AskError> {
    let bad = |why: &str| AskError::BadResponse(why.to_owned());
    let (head, body) = response
        .split_once("\r\n\r\n")
        .ok_or_else(|| bad("no end to the head"))?;
    let status: u16 = head
        .lines()
        .next()
        .and_then(|line| line.split_whitespace().nth(1))
        .and_then(|code| code.parse().ok())
        .ok_or_else(|| bad("no status code"))?;
    Ok((status, body))
}

/// A response's status code and JSON body, whatever the status.
fn status_and_body(response: &str) -> Result<(u16, Value), AskError> {
    let (status, body) = split_response(response)?;
    let body = serde_json::from_str(body).map_err(|e| AskError::BadResponse(e.to_string()))?;
    Ok((status, body))
}

/// A `200` response's body, or the error a non-`200` names.
fn ok_body(response: &str) -> Result<&str, AskError> {
    let (status, body) = split_response(response)?;
    if status != 200 {
        let why = serde_json::from_str::<Value>(body)
            .ok()
            .and_then(|json| json["error"].as_str().map(str::to_owned))
            .unwrap_or_else(|| "no reason given".to_owned());
        return Err(AskError::Http { status, why });
    }
    Ok(body)
}

/// The text to print for `reply` and the exit status it means.
fn answer(reply: &DiagnosticsReply, as_json: bool) -> (String, i32) {
    match reply {
        DiagnosticsReply::Health(report) => {
            let unhealthy = unhealthy_sensors(report);
            let status = if unhealthy.is_empty() {
                ANSWERED
            } else {
                ANSWERED_NO
            };
            let text = if as_json {
                json!({
                    "healthy": unhealthy.is_empty(),
                    "unhealthy": unhealthy,
                    "report": report,
                })
                .to_string()
            } else {
                health_tables(report, &unhealthy)
            };
            (text, status)
        }
        DiagnosticsReply::CrashReport(crash) => {
            let text = if as_json {
                json!({ "crash": crash }).to_string()
            } else {
                crash_text(crash.as_ref())
            };
            (text, ANSWERED)
        }
        DiagnosticsReply::RawSensors(raw) => {
            let text = if as_json {
                json!({ "raw": raw }).to_string()
            } else {
                raw_text(raw)
            };
            (text, ANSWERED)
        }
        DiagnosticsReply::Reboot(reboot) => {
            let accepted = *reboot == RebootReply::Accepted;
            let text = if as_json {
                json!({ "reboot": reboot, "accepted": accepted }).to_string()
            } else {
                format!("reboot: {reboot:?}")
            };
            (text, if accepted { ANSWERED } else { ANSWERED_NO })
        }
        DiagnosticsReply::ParamStore(status) => {
            let text = if as_json {
                json!({ "store": status }).to_string()
            } else {
                store_status_text(status.as_ref())
            };
            (text, ANSWERED)
        }
        // Asked for by `store_action`, which waits for the end: a bare reply here only says
        // whether it started.
        DiagnosticsReply::SaveParams(reply) | DiagnosticsReply::EraseParams(reply) => {
            let started = *reply == StoreReply::Started;
            let text = if as_json {
                json!({ "reply": reply, "activity": null, "done": false }).to_string()
            } else {
                format!("{reply:?}")
            };
            (text, if started { ANSWERED } else { ANSWERED_NO })
        }
        DiagnosticsReply::FlightLog(status) => {
            let ok = log_ok(status);
            let text = if as_json {
                json!({ "log": status, "ok": ok }).to_string()
            } else {
                log_text(status, ok)
            };
            (text, if ok { ANSWERED } else { ANSWERED_NO })
        }
        DiagnosticsReply::StageTiming(timing) => stages_answer(timing.as_ref(), false, as_json),
    }
}

/// The text for a stage timing reply, `reset` when the request asked to zero it after, and the
/// exit status: [`ANSWERED`] when the flight controller times its stages. A host that times
/// nothing zeroed nothing, so its JSON says `"reset": false`.
fn stages_answer(timing: Option<&StageTiming>, reset: bool, as_json: bool) -> (String, i32) {
    let reset = reset && timing.is_some();
    let text = if as_json {
        json!({
            "stages": timing,
            "untimed_us": timing.map(untimed_us),
            "sensors_us": timing.and_then(sensors_us),
            "reset": reset,
        })
        .to_string()
    } else if reset {
        format!(
            "reset: the counts start over; as they stood:\n\n{}",
            stages_text(timing)
        )
    } else {
        stages_text(timing)
    };
    let status = if timing.is_some() {
        ANSWERED
    } else {
        ANSWERED_NO
    };
    (text, status)
}

/// The longest tick's time, in µs, that none of its stages covers: the host's untimed gaps
/// between them. Each stage's µs and the tick's are rounded down apart, which inflates this by up
/// to about 1 µs a stage; the saturation at zero is defensive.
fn untimed_us(timing: &StageTiming) -> u32 {
    let staged = timing.stages.iter().fold(0u32, |sum, stage| {
        sum.saturating_add(stage.in_worst_tick_us)
    });
    timing.worst_tick_us.saturating_sub(staged)
}

/// The `Estimate` stage's time in the longest tick, in µs, that none of the estimator's parts
/// covers: the sensor reads and the host's bookkeeping around the update. `None` without parts
/// or an `Estimate` stage.
/// Rounded down apart as [`untimed_us`] is.
fn sensors_us(timing: &StageTiming) -> Option<u32> {
    if timing.estimate_parts.is_empty() {
        return None;
    }
    let estimate = timing
        .stages
        .iter()
        .find(|stage| stage.stage == StageId::Estimate)?;
    let parts = timing
        .estimate_parts
        .iter()
        .fold(0u32, |sum, part| sum.saturating_add(part.in_worst_tick_us));
    Some(estimate.in_worst_tick_us.saturating_sub(parts))
}

/// The stages' timing as a markdown table, a row per stage and one for the untimed gaps, each
/// with its share of the longest tick; then, where the host times them, a row per estimator
/// part that ran, and one for the `Estimate` time no part covers.
fn stages_text(timing: Option<&StageTiming>) -> String {
    let Some(timing) = timing else {
        return "stages: not timed (a simulator)".to_owned();
    };
    let share = |us: u32| {
        if timing.worst_tick_us == 0 {
            "—".to_owned()
        } else {
            format!(
                "{:.1}",
                100.0 * f64::from(us) / f64::from(timing.worst_tick_us)
            )
        }
    };
    let mut out = format!(
        "{} ticks, longest {} µs

| Stage | Mean (µs) | Max (µs) | In longest tick (µs) | Of longest tick (%) |
|---|---:|---:|---:|---:|
",
        timing.ticks, timing.worst_tick_us
    );
    for stage in &timing.stages {
        let _ = writeln!(
            out,
            "| {:?} | {:.1} | {} | {} | {} |",
            stage.stage,
            stage.mean_run_us,
            stage.max_run_us,
            stage.in_worst_tick_us,
            share(stage.in_worst_tick_us)
        );
    }
    let untimed = untimed_us(timing);
    let _ = write!(out, "| untimed | | | {untimed} | {} |", share(untimed));
    if timing.estimate_parts.is_empty() {
        return out;
    }
    out.push_str(
        "

| Estimate part | Runs | Mean per run (µs) | Max (µs) | In longest tick (µs) | Of longest tick (%) |
|---|---:|---:|---:|---:|---:|
",
    );
    // A part that never ran (the start, once aligned before the reset) has nothing to show; the
    // JSON keeps its row.
    let shown = timing
        .estimate_parts
        .iter()
        .filter(|part| part.runs > 0 || part.in_worst_tick_us > 0);
    for part in shown {
        let _ = writeln!(
            out,
            "| {:?} | {} | {:.1} | {} | {} | {} |",
            part.part,
            part.runs,
            part.mean_run_us,
            part.max_run_us,
            part.in_worst_tick_us,
            share(part.in_worst_tick_us)
        );
    }
    if let Some(sensors) = sensors_us(timing) {
        let _ = write!(out, "| Sensors | | | | {sensors} | {} |", share(sensors));
    }
    out.trim_end().to_owned()
}

/// Whether every log since boot is whole: ready or logging, with no frame dropped and no card
/// write failed since boot. A log a failed write cut short reads ready again after the next
/// disarmed probe; its write error still counts.
fn log_ok(status: &FlightLogStatus) -> bool {
    matches!(status.state, LogState::Ready | LogState::Logging)
        && status.frames_dropped == 0
        && status.write_errors == 0
}

/// The flight log's status as text: the state and file, the counters, then the verdict.
fn log_text(status: &FlightLogStatus, ok: bool) -> String {
    let state = match status.state {
        LogState::Unsupported => {
            "unsupported: no on-board log (a simulator, a HIL build)".to_owned()
        }
        LogState::NoCard => "no card".to_owned(),
        LogState::Ready => "ready: the next arming starts a log".to_owned(),
        LogState::Logging => "logging".to_owned(),
        LogState::Full => "card full".to_owned(),
        LogState::Error(fault) => format!("error: {fault:?} failed"),
        other => format!("{other:?}"),
    };
    let file = status.file_number.map_or_else(
        || "no log file since boot".to_owned(),
        |number| format!("file L{number:07}.LOG, {} bytes", status.bytes_written),
    );
    format!(
        "log: {state}
{file}
since boot: {} frames dropped, {} write errors, ring high water {} of \
         {} bytes, longest write {} ms, longest create {} ms
{}",
        status.frames_dropped,
        status.write_errors,
        status.ring_high_water_bytes,
        status.ring_capacity_bytes,
        status.longest_write_ms,
        status.longest_create_ms,
        if ok { "ok" } else { "NOT OK" }
    )
}

/// The text to print for a request that got no answer, and [`NO_ANSWER`].
fn failure(error: &AskError, as_json: bool) -> (String, i32) {
    let text = if as_json {
        json!({ "error": error.to_string(), "http_status": error.http_status() }).to_string()
    } else {
        format!("fc_diag: {error}")
    };
    (text, NO_ANSWER)
}

/// Each sensor's name (`imu`, `baro`, ..., as the report's JSON fields) and row, in
/// [`SensorKind::ALL`] order.
fn sensors(report: &HealthReport) -> impl Iterator<Item = (String, SensorStatus)> + '_ {
    SensorKind::ALL.into_iter().map(|kind| {
        let name = format!("{kind:?}").to_lowercase();
        (name, report.sensors.status(kind))
    })
}

/// The sensors the vehicle is built with that aren't healthy.
fn unhealthy_sensors(report: &HealthReport) -> Vec<String> {
    sensors(report)
        .filter(|(_, status)| status.enabled && !status.healthy)
        .map(|(name, _)| name)
        .collect()
}

/// The health report as markdown tables, then the verdict.
fn health_tables(report: &HealthReport, unhealthy: &[String]) -> String {
    let mut out = String::new();
    let yes = |flag: bool| if flag { "yes" } else { "no" };
    let _ = writeln!(
        out,
        "uptime {:.1} s, firmware {}, protocol {}",
        f64::from(report.uptime_ms) / 1000.0,
        report.firmware_version,
        report.protocol_version
    );
    let estimator = &report.estimator;
    let _ = writeln!(
        out,
        "estimate trusted: tilt {}, heading {}, vertical {}, horizontal {}",
        yes(estimator.tilt),
        yes(estimator.heading),
        yes(estimator.vertical),
        yes(estimator.horizontal)
    );
    let blockers: Vec<_> = report
        .arm_blockers
        .iter()
        .map(|blocker| format!("{blocker:?}"))
        .collect();
    let blockers = if blockers.is_empty() {
        "none".to_owned()
    } else {
        blockers.join(", ")
    };
    let _ = writeln!(out, "arm blockers: {blockers}\n");

    let _ = writeln!(
        out,
        "| Sensor | Present | Enabled | Healthy | Samples | Unusable | Since last (ms) | Rate (Hz) |"
    );
    let _ = writeln!(out, "|---|---|---|---|---:|---:|---:|---:|");
    for (name, status) in sensors(report) {
        let since_last = status
            .since_last_ms
            .map_or_else(|| "—".to_owned(), |ms| ms.to_string());
        let _ = writeln!(
            out,
            "| {name} | {} | {} | {} | {} | {} | {since_last} | {} |",
            yes(status.present),
            yes(status.enabled),
            yes(status.healthy),
            status.samples,
            status.unusable,
            status.rate_hz
        );
    }

    if !report.tasks.is_empty() {
        let _ = writeln!(
            out,
            "\n| Task | Runs | Target (Hz) | Rate (Hz) | Max run (µs) | Overruns | Slips |"
        );
        let _ = writeln!(out, "|---|---:|---:|---:|---:|---:|---:|");
        for task in &report.tasks {
            let TaskHealth {
                task,
                runs,
                target_rate_hz,
                rate_hz,
                max_run_us,
                overruns,
                slips,
            } = task;
            let _ = writeln!(
                out,
                "| {task:?} | {runs} | {target_rate_hz} | {rate_hz:.2} | {max_run_us} | {overruns} | {slips} |"
            );
        }
    }

    if !report.buses.is_empty() {
        let _ = writeln!(out, "\n| Bus | Transactions | Errors |");
        let _ = writeln!(out, "|---|---:|---:|");
        for BusHealth {
            bus,
            transactions,
            errors,
        } in &report.buses
        {
            let _ = writeln!(out, "| {bus:?} | {transactions} | {errors} |");
        }
    }

    let link = &report.link;
    let _ = writeln!(
        out,
        "\nlink: {} frames in ({} undecoded, {} dropped), {} out ({} send errors)\n",
        link.frames_in, link.decode_errors, link.dropped_in, link.frames_out, link.send_errors
    );
    if unhealthy.is_empty() {
        out.push_str("healthy");
    } else {
        let _ = write!(out, "UNHEALTHY: {}", unhealthy.join(", "));
    }
    out
}

/// The crash report as a sentence: the reset's cause, then the panic or fault before it.
fn crash_text(crash: Option<&CrashReport>) -> String {
    let Some(crash) = crash else {
        return "crash report: none kept".to_owned();
    };
    let mut text = format!("reset: {:?}", crash.reset_cause);
    if let Some(panic) = &crash.panic {
        let _ = write!(
            text,
            ", after a panic at {}:{}:{}",
            panic.file, panic.line, panic.column
        );
    }
    if let Some(fault) = &crash.fault {
        let _ = write!(text, ", after a fault: {}", fault_text(fault));
    }
    if crash.panic.is_none() && crash.fault.is_none() {
        text.push_str(", no panic or fault");
    }
    text
}

/// A fault's registers in hex, for `llvm-objdump` and the reference manual.
fn fault_text(fault: &FaultRecord) -> String {
    let frame = fault.frame.map_or_else(
        || "no frame (stack pointer outside the stack)".to_owned(),
        |frame| {
            format!(
                "pc {:#010x}, lr {:#010x}, xpsr {:#010x}",
                frame.pc, frame.lr, frame.xpsr
            )
        },
    );
    format!(
        "{frame}, sp {:#010x}, cfsr {:#010x}, hfsr {:#010x}, mmfar {:#010x}, bfar {:#010x}",
        fault.sp, fault.cfsr, fault.hfsr, fault.mmfar, fault.bfar
    )
}

/// The raw readings, one line each.
fn raw_text(raw: &RawSensors) -> String {
    let vector = |reading: Option<lapwing_link::lapwing::Vec3>| {
        reading.map_or_else(
            || "none".to_owned(),
            |v| format!("{:.2}, {:.2}, {:.2}", v.x, v.y, v.z),
        )
    };
    let baro = raw
        .baro_altitude_m
        .map_or_else(|| "none".to_owned(), |m| format!("{m:.2}"));
    format!(
        "mag (µT, board forward right down, uncalibrated): {}\naccel (m/s², board forward right down, no offset): {}\ngyro (°/s, board forward right down, bias in): {}\nbaro (m above boot, up): {}\ngnss: {}",
        vector(raw.mag_ut),
        vector(raw.specific_force_mps2),
        vector(raw.gyro_radps.map(|rate| rate.map(f32::to_degrees))),
        baro,
        raw.gnss
            .as_ref()
            .map_or_else(|| "none".to_owned(), gnss_text)
    )
}

/// A GNSS solution on one line: fix, satellites, position, velocity, and the accuracies the
/// receiver reports, its estimates: u-blox states no confidence level for them (#862).
fn gnss_text(gnss: &GnssSample) -> String {
    let fix = match gnss.fix {
        GnssFix::NoFix => "no fix",
        GnssFix::Fix2d => "2D",
        GnssFix::Fix3d => "3D",
    };
    let v = gnss.velocity_ned_mps;
    format!(
        "{fix}, {} sats, {:.7}° {:.7}°, {:.2} m ellipsoid (± {:.2} m horizontal, {:.2} m vertical), \
         {:.2}, {:.2}, {:.2} m/s north east down (± {:.2})",
        gnss.satellites,
        gnss.latitude_deg,
        gnss.longitude_deg,
        gnss.height_m,
        gnss.horizontal_accuracy_m,
        gnss.vertical_accuracy_m,
        v.x,
        v.y,
        v.z,
        gnss.speed_accuracy_mps
    )
}
