//! The board suite's [`Bench`]es: the flight controller through the pilot's HTTP server, or on
//! its serial port, and the operator on stderr.

use std::thread;
use std::time::{Duration, Instant};

use lapwing_link::diagnostics::{DiagnosticsReply, DiagnosticsRequest};
use lapwing_link::hil::HilSensors;
use lapwing_link::lapwing::Vec3;
use lapwing_link::lapwing::estimation::{
    BaroSample, GnssFix, GnssSample, ImuSample, MagSample, SensorFrame,
};
use lapwing_link::serial::SerialLink;
use lapwing_link::{Downlink, LinkError, LinkTx, MAX_FRAME_LEN, Message, RecvMessage, Uplink};
use serde_json::Value;

use super::apply::{self, LinkFailure, ParamLink};
use super::board_check::{Attitude, Bench};
use super::{AskError, SERIAL_POLL, ask_bridge_request, http, ok_body, recv_reply};

/// The flight controller through the pilot at `addr`: diagnostics through the bridge's routes,
/// the attitude from `GET /status`, the params from `GET /params`.
pub(crate) struct PilotBench<'a> {
    pub(crate) addr: &'a str,
    pub(crate) timeout: Duration,
}

impl Bench for PilotBench<'_> {
    fn ask(&mut self, request: DiagnosticsRequest) -> Result<DiagnosticsReply, AskError> {
        ask_bridge_request(self.addr, request, self.timeout)
    }

    fn attitude(&mut self) -> Result<Option<Attitude>, AskError> {
        let response = http(self.addr, "GET", "/status", "", self.timeout)?;
        let status: Value = serde_json::from_str(ok_body(&response)?)
            .map_err(|e| AskError::BadResponse(e.to_string()))?;
        Ok(status_attitude(&status))
    }

    fn params(&mut self, names: &[&'static str]) -> Result<Option<Vec<f32>>, AskError> {
        params(
            &mut apply::Bridge {
                addr: self.addr,
                timeout: self.timeout,
            },
            names,
        )
    }

    fn send_large_frame(&mut self) -> Option<Result<usize, AskError>> {
        None
    }

    fn reconnect(&mut self) -> Option<Result<(), AskError>> {
        None
    }

    fn prompt(&mut self, text: &str) {
        prompt(text);
    }

    fn pause(&mut self, duration: Duration) {
        thread::sleep(duration);
    }
}

/// The flight controller on the serial port at `path`, the port held open between requests
/// (a reconnect closes and opens it).
pub(crate) struct SerialBench<'a> {
    pub(crate) path: &'a str,
    pub(crate) baud: u32,
    pub(crate) timeout: Duration,
    /// The open port; `None` until the first request, and while closed.
    pub(crate) link: Option<SerialLink>,
}

impl SerialBench<'_> {
    /// The port, opened if it isn't.
    fn link(&mut self) -> Result<&mut SerialLink, AskError> {
        if self.link.is_none() {
            let link = SerialLink::open(self.path, self.baud)
                .map_err(|e| serial(self.path, &e.to_string()))?;
            self.link = Some(link);
        }
        self.link
            .as_mut()
            .ok_or_else(|| serial(self.path, "not open"))
    }
}

fn serial(path: &str, why: &str) -> AskError {
    AskError::Serial {
        path: path.to_owned(),
        why: why.to_owned(),
    }
}

impl Bench for SerialBench<'_> {
    fn ask(&mut self, request: DiagnosticsRequest) -> Result<DiagnosticsReply, AskError> {
        let (path, timeout) = (self.path, self.timeout);
        recv_reply(self.link()?, path, request, timeout)
    }

    /// The newest state the board streamed: what is waiting is read through to its last state,
    /// or, with nothing waiting, the next one.
    fn attitude(&mut self) -> Result<Option<Attitude>, AskError> {
        let mut buf = [0u8; MAX_FRAME_LEN];
        let mut latest = None;
        let (path, timeout) = (self.path, self.timeout);
        let link = self.link()?;
        let start = Instant::now();
        while start.elapsed() < timeout {
            match link.recv_message::<Downlink>(&mut buf) {
                Ok(Some(Downlink::State(state))) => latest = Some(state.attitude),
                Ok(Some(_)) | Err(LinkError::Decode(_)) => {}
                Ok(None) if latest.is_some() => break,
                Ok(None) => thread::sleep(SERIAL_POLL),
                Err(e) => return Err(serial(path, &e.to_string())),
            }
        }
        match latest {
            Some(attitude) => Ok(Attitude::from_quaternion(&attitude)),
            None => Err(AskError::Silent {
                path: path.to_owned(),
                timeout,
            }),
        }
    }

    fn params(&mut self, names: &[&'static str]) -> Result<Option<Vec<f32>>, AskError> {
        // `apply::Serial` opens the port itself, so this one closes first (the port is
        // exclusive); the next request opens it again.
        self.link = None;
        params(
            &mut apply::Serial {
                path: self.path,
                baud: self.baud,
                timeout: self.timeout,
            },
            names,
        )
    }

    fn send_large_frame(&mut self) -> Option<Result<usize, AskError>> {
        let mut buf = [0u8; MAX_FRAME_LEN];
        let path = self.path;
        let sent = large_frame()
            .encode(&mut buf)
            .map_err(|e| serial(path, &format!("encoding: {e:?}")))
            .and_then(|len| {
                let frame = buf.get(..len).unwrap_or_default();
                self.link()?
                    .send(frame)
                    .map_err(|e| serial(path, &e.to_string()))?;
                Ok(len)
            });
        Some(sent)
    }

    fn reconnect(&mut self) -> Option<Result<(), AskError>> {
        self.link = None;
        Some(self.link().map(|_| ()))
    }

    fn prompt(&mut self, text: &str) {
        prompt(text);
    }

    fn pause(&mut self, duration: Duration) {
        thread::sleep(duration);
    }
}

/// A hardware in the loop sensor frame with every reading filled in: larger than one USB
/// packet, and dropped by firmware that isn't flying hardware in the loop.
pub(crate) fn large_frame() -> Uplink {
    Uplink::Sensors(HilSensors {
        seq: u32::MAX,
        dt: Duration::from_millis(4),
        frame: SensorFrame {
            imu: Some(ImuSample {
                gyro_radps: Vec3::new(0.1, -0.2, 0.3),
                specific_force_mps2: Vec3::new(0.1, 0.2, -9.8),
            }),
            baro: Some(BaroSample { altitude_m: 1.5 }),
            mag: Some(MagSample {
                field_ut: Vec3::new(21.0, -3.0, 44.0),
            }),
            gnss: Some(GnssSample {
                fix: GnssFix::Fix3d,
                latitude_deg: 47.397_742,
                longitude_deg: 8.545_594,
                height_m: 488.0,
                velocity_ned_mps: Vec3::new(1.0, 2.0, -0.3),
                horizontal_accuracy_m: 0.9,
                vertical_accuracy_m: 1.8,
                speed_accuracy_mps: 0.4,
                satellites: 14,
                age: Duration::ZERO,
            }),
        },
    })
}

/// The values of `names` through `link`; `None` when the flight controller lacks one.
fn params(link: &mut dyn ParamLink, names: &[&'static str]) -> Result<Option<Vec<f32>>, AskError> {
    match link.read(names) {
        Ok(values) => Ok(Some(values)),
        Err(LinkFailure::Missing(_)) => Ok(None),
        Err(failure) => Err(AskError::BadResponse(format!("params: {failure}"))),
    }
}

/// The `attitude` of the pilot's `GET /status` body; `None` when it's `null` (no flight
/// controller on the link) or lacks an angle.
pub(crate) fn status_attitude(status: &Value) -> Option<Attitude> {
    let attitude = &status["attitude"];
    let angle = |name: &str| attitude[name].as_f64().map(|v| v as f32);
    Some(Attitude {
        roll_deg: angle("roll_deg")?,
        pitch_deg: angle("pitch_deg")?,
        heading_deg: angle("heading_deg")?,
    })
}

fn prompt(text: &str) {
    eprintln!("board-check: {text}");
}
