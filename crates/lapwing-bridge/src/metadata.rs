//! QGC's component metadata for the flight controller's params, built from the core's tables
//! and the defaults the flight controller reports: see [`MetadataFiles`] and
//! [`MetadataService`]. Pure: no I/O; [`crate::http`] serves the files.

use std::collections::HashMap;
use std::fmt;
use std::net::SocketAddr;
use std::time::{Duration, Instant};

use crc::{CRC_32_ISO_HDLC, Crc};
use lapwing::commanders::{CrashCheckConfig, FailsafeConfig, LiftoffGuardConfig};
use lapwing::estimation::mount::MountConfig;
use lapwing::guidance::copter::CopterGuidanceConfig;
use lapwing::params::metadata::{ParamMeta, ParamMetadata};
use lapwing::stabilizers::copter::CopterStabilizerConfig;
use log::{info, warn};
use mavlink::MavHeader;
use mavlink::MessageData;
use mavlink::common::{COMMAND_LONG_DATA, COMPONENT_METADATA_DATA, MavCmd, MavMessage, MavResult};
use serde_json::{Map, Value, json};

use crate::encode;
use crate::http::Files;
use crate::outbox::Outbox;

#[cfg(test)]
mod tests;

/// The checksum QGC caches metadata files by. It never verifies it, so it only has to change
/// when the content does; this is the CRC-32 the MAVLink spec names.
const FILE_CRC: Crc<u32> = Crc::<u32>::new(&CRC_32_ISO_HDLC);

/// `COMP_METADATA_TYPE_PARAMETER` in `component_general.json`'s `metadataTypes`.
const COMP_METADATA_TYPE_PARAMETER: u32 = 1;

/// Longest URI `COMPONENT_METADATA` carries (its `uri` field).
pub(crate) const MAX_URI_LEN: usize = 100;

/// Every param a copter flight controller serves: its stabilizer's, its guidance's, its link
/// failsafe's, crash check's, and liftoff guard's (`FS_`), then a board's rotation and magnetometer calibration (`SENS_BOARD_ROT`,
/// `MAG_`), which a simulator doesn't serve: QGC describes only the params a flight controller lists. A second airframe will pick
/// its components' tables here.
pub(crate) fn copter_params() -> impl Iterator<Item = &'static ParamMeta> {
    CopterStabilizerConfig::METADATA
        .iter()
        .chain(CopterGuidanceConfig::METADATA)
        .chain(FailsafeConfig::METADATA)
        .chain(CrashCheckConfig::METADATA)
        .chain(LiftoffGuardConfig::METADATA)
        .chain(MountConfig::METADATA)
}

/// Each param's airframe default by name, as the flight controller reports it
/// ([`ParamValue::default`](lapwing_link::ParamValue::default)).
pub(crate) type Defaults = HashMap<String, f32>;

/// One file to serve: where, what, and its CRC.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct MetadataFile {
    /// URL path, `/<crc>/<name>` with the CRC as 8 hex digits: versioned by content, because
    /// QGC caches an HTTP download by URL and never fetches the same URL again. Fixed width, so
    /// a URI that fits `COMPONENT_METADATA` once fits for every CRC.
    pub(crate) path: String,
    pub(crate) bytes: Vec<u8>,
    pub(crate) crc: u32,
}

impl MetadataFile {
    fn new(name: &str, json: &Value) -> Self {
        let bytes = json.to_string().into_bytes();
        let crc = FILE_CRC.checksum(&bytes);
        Self {
            path: format!("/{crc:08x}/{name}"),
            bytes,
            crc,
        }
    }
}

/// What the bridge serves so QGC can describe the params: `parameters.json` from the core's
/// metadata tables and the flight controller's defaults, and `component_general.json` pointing
/// to it. QGC asks for the general file through `COMPONENT_METADATA`
/// ([`MetadataFiles::component_metadata`]).
///
/// Only the keys QGC's parameter schema accepts are written (it drops a param's metadata on any
/// other): `name`, `type` (`"Float"`: every param is `REAL32` on the wire), `shortDesc`,
/// `category`, `group`, and when present `units`, `min`, `max`, `values`, `rebootRequired`,
/// and `default`. `values` lists a param's only valid values, `{"value", "description"}` each,
/// which QGC shows as a list to pick from, for a `Float` param too: `createFromJsonObject`
/// (`FactMetaData`) reads them as doubles and converts each to the param's type.
/// `rebootRequired` makes QGC say a changed value needs a restart. An exclusive
/// bound is sent as its value; the flight controller still rejects the value itself. The
/// `default` is the airframe's value, which QGC's "Reset To Default" sets
/// (`ParameterEditorDialog`) and its param list compares each value to, exactly
/// (`Fact::valueEqualsDefault`): an `f32` widens to JSON's `f64` and narrows back unchanged.
/// QGC ignores a default outside `min`..`max` (`FactMetaData::setRawDefaultValue`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct MetadataFiles {
    pub(crate) parameters: MetadataFile,
    pub(crate) general: MetadataFile,
    /// Where QGC fetches the general file.
    pub(crate) general_uri: String,
}

impl MetadataFiles {
    /// The files for `params`, each with its default from `defaults` if there (a finite one),
    /// with URIs under `base_url` (e.g. `http://127.0.0.1:14580`, as QGC reaches the bridge).
    ///
    /// # Errors
    ///
    /// [`UriTooLong`] if the general file's URI doesn't fit `COMPONENT_METADATA`.
    pub(crate) fn build<'a>(
        base_url: &str,
        params: impl IntoIterator<Item = &'a ParamMeta>,
        defaults: &Defaults,
    ) -> Result<Self, UriTooLong> {
        let base_url = base_url.trim_end_matches('/');
        let entries: Vec<_> = params
            .into_iter()
            .map(|meta| param_json(meta, defaults.get(meta.name()).copied()))
            .collect();
        let parameters = MetadataFile::new(
            "parameters.json",
            &json!({
                "version": 1,
                "parameters": entries,
            }),
        );
        let general = MetadataFile::new(
            "component_general.json",
            &json!({
                "version": 1,
                "metadataTypes": [{
                    "type": COMP_METADATA_TYPE_PARAMETER,
                    "uri": format!("{base_url}{}", parameters.path),
                    "fileCrc": parameters.crc,
                }],
            }),
        );
        let general_uri = format!("{base_url}{}", general.path);
        if general_uri.len() > MAX_URI_LEN {
            return Err(UriTooLong(general_uri));
        }
        Ok(Self {
            parameters,
            general,
            general_uri,
        })
    }
}

impl MetadataFiles {
    /// The files as the HTTP server serves them: path and body.
    pub(crate) fn served(&self) -> Files {
        [&self.general, &self.parameters]
            .into_iter()
            .map(|file| (file.path.clone(), file.bytes.clone()))
            .collect()
    }

    /// What `COMPONENT_METADATA` carries: the general file's URI and CRC.
    pub(crate) fn component_metadata(&self) -> ComponentMetadata {
        // `build` checked the URI fits.
        let mut uri = [0u8; MAX_URI_LEN];
        uri[..self.general_uri.len()].copy_from_slice(self.general_uri.as_bytes());
        ComponentMetadata {
            uri,
            crc: self.general.crc,
        }
    }
}

/// `COMPONENT_METADATA`'s payload: where the general metadata file is, and its CRC.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct ComponentMetadata {
    /// The URI, NUL-padded, as the message's `uri` field.
    pub(crate) uri: [u8; MAX_URI_LEN],
    pub(crate) crc: u32,
}

/// Points QGC to the param metadata, and keeps it carrying the defaults the flight controller
/// reports:
///
/// - Each time a listing completes ([`on_listing`](Self::on_listing)) with defaults other than
///   the files carry, the files are built again and queued in [`Outbox::metadata`] for the HTTP
///   server: new content, so a new CRC and paths, which QGC fetches anew.
/// - `REQUEST_MESSAGE` for `COMPONENT_METADATA` is acked and answered with the files' URI and
///   CRC. QGC asks once per connection, before it lists the params
///   (`InitialConnectStateMachine`), so while the first listing since the flight controller
///   appeared is still running, the request goes unanswered for up to `wait`: QGC resends an
///   unanswered request (`MavCommandQueue`, every 1.2 s, three times), and the next one is
///   answered with the defaults. Past `wait`, it is answered with the files as they are.
#[derive(Debug)]
pub(crate) struct MetadataService {
    base_url: String,
    files: MetadataFiles,
    /// The defaults `files` carry.
    defaults: Defaults,
    wait: Duration,
    /// When the flight controller appeared, while its first listing since is incomplete.
    listing_since: Option<Instant>,
}

impl MetadataService {
    /// The copter's metadata under `base_url`, with no defaults until a listing brings them;
    /// a request waits at most `wait` for one.
    ///
    /// # Errors
    ///
    /// [`UriTooLong`] if the general file's URI doesn't fit `COMPONENT_METADATA`.
    pub(crate) fn new(base_url: &str, wait: Duration) -> Result<Self, UriTooLong> {
        let defaults = Defaults::new();
        let files = MetadataFiles::build(base_url, copter_params(), &defaults)?;
        info!("serving param metadata at {}", files.general_uri);
        Ok(Self {
            base_url: base_url.to_owned(),
            files,
            defaults,
            wait,
            listing_since: None,
        })
    }

    /// The files served now.
    pub(crate) fn files(&self) -> &MetadataFiles {
        &self.files
    }

    /// The flight controller appeared (or came back) at `now`: its listing starts again.
    pub(crate) fn fc_appeared(&mut self, now: Instant) {
        self.listing_since = Some(now);
    }

    /// A listing completed with `defaults`: if they differ from the files', the files are built
    /// again and queued for the HTTP server.
    pub(crate) fn on_listing(&mut self, defaults: Defaults, out: &mut Outbox) {
        self.listing_since = None;
        if defaults == self.defaults {
            return;
        }
        match MetadataFiles::build(&self.base_url, copter_params(), &defaults) {
            Ok(files) => {
                info!(
                    "serving param metadata with {} defaults at {}",
                    defaults.len(),
                    files.general_uri
                );
                out.metadata.push(files.clone());
                self.files = files;
                self.defaults = defaults;
            }
            // Can't happen: the paths are fixed width, and `new` built them under this base.
            Err(e) => warn!("param metadata not rebuilt: {e}"),
        }
    }

    /// Answers a `COMMAND_LONG` from `sender` at `now` requesting `COMPONENT_METADATA`, or
    /// holds it unanswered while the first listing runs (see [`MetadataService`]). Returns
    /// whether the command was this service's.
    pub(crate) fn on_command_long(
        &self,
        sender: &MavHeader,
        data: &COMMAND_LONG_DATA,
        now: Instant,
        out: &mut Outbox,
    ) -> bool {
        // `param1` carries the message id as a float.
        if data.command != MavCmd::MAV_CMD_REQUEST_MESSAGE
            || data.param1 != COMPONENT_METADATA_DATA::ID as f32
        {
            return false;
        }
        let listing = self
            .listing_since
            .is_some_and(|since| now.saturating_duration_since(since) < self.wait);
        if listing {
            return true;
        }
        let ack = encode::command_ack(sender, data.command, MavResult::MAV_RESULT_ACCEPTED);
        out.to_gcs.push(MavMessage::COMMAND_ACK(ack));
        out.to_gcs
            .push(MavMessage::COMPONENT_METADATA(encode::component_metadata(
                &self.files.component_metadata(),
            )));
        true
    }
}

/// One entry of `parameters.json`, with `default` if given and finite (JSON has no NaN).
fn param_json(meta: &ParamMeta, default: Option<f32>) -> Value {
    let mut param = Map::new();
    param.insert("name".into(), meta.name().into());
    param.insert("type".into(), "Float".into());
    param.insert("shortDesc".into(), meta.description().into());
    param.insert("category".into(), meta.category().into());
    param.insert("group".into(), meta.group().into());
    if !meta.units().is_empty() {
        param.insert("units".into(), meta.units().into());
    }
    if let Some(min) = meta.min() {
        param.insert("min".into(), min.value().into());
    }
    if let Some(max) = meta.max() {
        param.insert("max".into(), max.value().into());
    }
    if !meta.values().is_empty() {
        let values: Vec<Value> = meta
            .values()
            .iter()
            .map(|&(value, label)| json!({ "value": value, "description": label }))
            .collect();
        param.insert("values".into(), values.into());
    }
    if meta.is_reboot_required() {
        param.insert("rebootRequired".into(), true.into());
    }
    if let Some(default) = default.filter(|default| default.is_finite()) {
        param.insert("default".into(), default.into());
    }
    Value::Object(param)
}

/// The base URL QGC fetches the metadata from: `http_url` if given, else the server's own
/// `http_bind` address.
///
/// # Errors
///
/// [`UnreachableUrl`] when `http_bind` listens on every interface (`0.0.0.0`, `::`) and no
/// `http_url` names one: QGC can't fetch from an unspecified address, and it only logs the
/// failure, so the params would silently show no descriptions.
pub(crate) fn base_url(http_bind: &str, http_url: Option<&str>) -> Result<String, UnreachableUrl> {
    if let Some(url) = http_url {
        return Ok(url.to_owned());
    }
    match http_bind.parse::<SocketAddr>() {
        Ok(addr) if addr.ip().is_unspecified() => Err(UnreachableUrl(http_bind.to_owned())),
        _ => Ok(format!("http://{http_bind}")),
    }
}

/// Returned by `base_url`: the server listens on every interface, so its address isn't one
/// QGC can fetch from.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct UnreachableUrl(pub(crate) String);

impl fmt::Display for UnreachableUrl {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "--http-bind {} listens on every interface; set --http-url to an address QGC can reach, \
             e.g. http://192.168.1.30:14580",
            self.0
        )
    }
}

impl std::error::Error for UnreachableUrl {}

/// Returned by `MetadataFiles::build`: the general file's URI is longer than
/// `COMPONENT_METADATA`'s 100 bytes. Use a shorter `--http-url`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct UriTooLong(pub(crate) String);

impl fmt::Display for UriTooLong {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "metadata URI {} is longer than COMPONENT_METADATA's {MAX_URI_LEN} bytes",
            self.0
        )
    }
}

impl std::error::Error for UriTooLong {}
