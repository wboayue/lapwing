//! The ground-station side's command-line options and startup: see [`BridgeArgs`].

use std::net::TcpListener;
use std::time::Duration;

use clap::Args;
use lapwing_mavlink::{DEFAULT_ORIGIN, FlatEarth, InvalidOrigin};
use log::info;
use mavlink::common::MavMessage;
use mavlink::{MavConnection, MavlinkVersion};
use thiserror::Error;

use crate::autotune_calls::AutotuneClient;
use crate::bridge::BridgeConfig;
use crate::cli::{parse_origin, parse_speed};
use crate::diagnostics::DiagnosticsClient;
use crate::http::{self, Clients, Routes, ServedFiles};
use crate::metadata::{MetadataService, UnreachableUrl, UriTooLong, base_url};
use crate::param_calls::ParamClient;
use crate::pump::Pump;
use crate::setpoints::ThrottleMode;
use crate::vehicle::VehicleKind;

#[cfg(test)]
mod tests;

/// How long the HTTP server waits for the pump's answer to a diagnostics request or a param
/// call: past the bridge's own reply timeouts, so a slow flight controller reads as a timeout,
/// not a stalled bridge.
const ANSWER_WAIT: Duration = Duration::from_secs(3);

/// The ground station, the HTTP server, and how the flight controller is shown, as command-line
/// options: a host binary flattens them into its own (`#[command(flatten)]`) and
/// [`start`](Self::start)s the bridge from them.
///
/// # Examples
///
/// ```
/// use clap::Parser;
/// use lapwing_bridge::BridgeArgs;
///
/// #[derive(Parser)]
/// struct Cli {
///     #[command(flatten)]
///     bridge: BridgeArgs,
/// }
///
/// let cli = Cli::parse_from(["host", "--gcs", "udpout:192.168.1.20:14550"]);
/// assert_eq!(cli.bridge.gcs, "udpout:192.168.1.20:14550");
/// ```
#[derive(Debug, Clone, Args)]
pub struct BridgeArgs {
    /// Ground station connection, as a `mavlink::connect` address.
    #[arg(long, default_value = "udpout:127.0.0.1:14550")]
    pub gcs: String,
    /// Where the flight controller's local origin is on the earth, as `lat,lon,alt` (degrees,
    /// degrees, meters above sea level), for global position and home
    /// [default: 34.884389,-120.4035,0].
    #[arg(long, value_parser = parse_origin, allow_hyphen_values = true)]
    pub origin: Option<FlatEarth>,
    /// Send no global position or home.
    #[arg(long, conflicts_with = "origin")]
    pub no_origin: bool,
    /// Local address the HTTP server (param metadata, diagnostics, params, autotune) listens on
    /// (0.0.0.0:14580 for QGC on another machine).
    #[arg(long, default_value = "127.0.0.1:14580")]
    pub http_bind: String,
    /// Base URL QGC fetches the param metadata from, as QGC reaches this machine; required with
    /// an all-interfaces --http-bind [default: http://HTTP_BIND].
    #[arg(long)]
    pub http_url: Option<String>,
    /// Speed cap, in m/s, for position targets from offboard apps (`SET_POSITION_TARGET_LOCAL_NED`
    /// carries none).
    #[arg(long, default_value = "5", value_parser = parse_speed)]
    pub offboard_speed: f32,
    /// The airframe, as the ground station sees it: its type, a VTOL's state and transition
    /// command, and a tailsitter's hover attitude.
    #[arg(long, value_enum, default_value_t = VehicleKind::Copter)]
    pub vehicle_type: VehicleKind,
    /// What the joystick's throttle means: `climb`, a climb rate with centered holding the
    /// height (QGC's virtual joystick, whose throttle springs to center); `thrust`, collective
    /// thrust (a stick that stays where it's left).
    #[arg(long, value_enum, default_value_t = ThrottleMode::Climb)]
    pub throttle: ThrottleMode,
    /// Serve no param metadata: QGC lists the params without descriptions, units, or ranges.
    #[arg(long, conflicts_with_all = ["http_url"])]
    pub no_metadata: bool,
}

/// Why [`BridgeArgs::start`] couldn't start the bridge.
#[derive(Debug, Error)]
pub enum StartError {
    /// `--origin`'s default isn't a valid origin.
    #[error("invalid origin: {0}")]
    Origin(#[from] InvalidOrigin),
    /// The ground station connection didn't open.
    #[error("failed to open ground station connection {addr}: {source}")]
    Gcs {
        /// The `--gcs` address.
        addr: String,
        /// Why it didn't open.
        source: std::io::Error,
    },
    /// The metadata URL can't be one QGC fetches from.
    #[error(transparent)]
    MetadataUrl(#[from] UnreachableUrl),
    /// The metadata URI is too long for `COMPONENT_METADATA`.
    #[error(transparent)]
    MetadataUri(#[from] UriTooLong),
    /// The HTTP server didn't start.
    #[error("failed to open HTTP server on {addr}: {source}")]
    Http {
        /// The `--http-bind` address.
        addr: String,
        /// Why it didn't start.
        source: std::io::Error,
    },
}

impl BridgeArgs {
    /// Where the flight controller's local origin is on the earth: `--origin`, the default
    /// origin, or none with `--no-origin`.
    ///
    /// # Errors
    ///
    /// [`InvalidOrigin`] if the default origin isn't valid.
    pub fn earth(&self) -> Result<Option<FlatEarth>, InvalidOrigin> {
        match (self.no_origin, self.origin) {
            (true, _) => Ok(None),
            (false, Some(earth)) => Ok(Some(earth)),
            (false, None) => FlatEarth::new(DEFAULT_ORIGIN).map(Some),
        }
    }

    /// Opens the ground station connection, starts the HTTP server on `--http-bind` (param
    /// metadata, the flight controller's diagnostics, params, and autotune, and `routes`, the
    /// host's own), and returns the [`Pump`] that serves the ground station. The host owns the
    /// flight controller's link: it hands the pump every message the flight controller sends and
    /// sends the uplinks the pump returns.
    ///
    /// # Errors
    ///
    /// [`StartError`]: the connection, the server, or the metadata URL.
    pub fn start(&self, routes: Option<Box<dyn Routes>>) -> Result<Pump, StartError> {
        let earth = self.earth()?;
        let mut gcs =
            mavlink::connect::<MavMessage>(&self.gcs).map_err(|source| StartError::Gcs {
                addr: self.gcs.clone(),
                source,
            })?;
        gcs.set_protocol_version(MavlinkVersion::V2);
        info!("serving ground station {}", self.gcs);

        let config = BridgeConfig {
            vehicle: self.vehicle_type,
            earth,
            offboard_speed_mps: self.offboard_speed,
            throttle: self.throttle,
            ..BridgeConfig::default()
        };
        let metadata = if self.no_metadata {
            None
        } else {
            let url = base_url(&self.http_bind, self.http_url.as_deref())?;
            Some(MetadataService::new(&url, config.metadata_wait)?)
        };
        let files = ServedFiles::new(
            metadata
                .as_ref()
                .map_or_else(Vec::new, |metadata| metadata.files().served()),
        );
        let (diagnostics, diagnostics_calls) = DiagnosticsClient::new(ANSWER_WAIT);
        let (params, param_calls) = ParamClient::new(ANSWER_WAIT);
        let (autotune, autotune_calls) = AutotuneClient::new(ANSWER_WAIT);
        let http_error = |source| StartError::Http {
            addr: self.http_bind.clone(),
            source,
        };
        let listener = TcpListener::bind(&self.http_bind).map_err(http_error)?;
        let clients = Clients {
            diagnostics,
            params,
            autotune,
        };
        http::serve(listener, files.clone(), Some(clients), routes).map_err(http_error)?;
        info!(
            "serving diagnostics at http://{0}/diagnostics/, params at http://{0}/params",
            self.http_bind
        );

        let pump = Pump::new(Box::new(gcs), config)
            .with_diagnostics(diagnostics_calls)
            .with_params(param_calls)
            .with_autotune(autotune_calls);
        Ok(match metadata {
            Some(metadata) => pump.with_metadata(metadata, files),
            None => pump,
        })
    }
}
