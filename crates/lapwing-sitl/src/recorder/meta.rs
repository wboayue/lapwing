//! A run's provenance as data: the `meta.json` sidecar.

use std::fs;
use std::io;
use std::path::{Path, PathBuf};

use lapwing::params::Params;
use log::{info, warn};
use serde::{Deserialize, Serialize};

use crate::sidecar;

#[cfg(test)]
mod tests;

/// What produced a recording, for telling runs apart without trusting file names: the build,
/// the example and its arguments, the airframe, and the params set away from their defaults.
/// Written beside the recording as `<stem>.meta.json` ([`sidecar`]) before the first tick, so
/// a run that is killed or crashes still has it.
///
/// `build` is [`BUILD`](crate::BUILD): a commit, maybe with a hash of uncommitted changes. It
/// doesn't cover `flights/`, so a script edited in place between runs reads the same.
///
/// # Examples
///
/// ```
/// use lapwing_sitl::recorder::RunMeta;
///
/// let meta = RunMeta::new("copter-auto-realflight", "quadcopter_x", ["flights/hover.csv"]);
/// assert_eq!(meta.build, lapwing_sitl::BUILD);
/// assert_eq!(meta.args, ["flights/hover.csv"]);
/// assert!(meta.params.is_empty());
/// ```
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RunMeta {
    /// The build stamp ([`BUILD`](crate::BUILD)).
    pub build: String,
    /// The example (or binary) that flew, e.g. `copter-auto-realflight`.
    pub example: String,
    /// Its command-line arguments, without the program name.
    pub args: Vec<String>,
    /// The airframe it flew, named as its `airframes` function (`titan_cobra`).
    pub airframe: String,
    /// The params set before takeoff to a value other than the example's built config's.
    pub params: Vec<ParamChange>,
}

/// A param set away from its default before takeoff.
///
/// Values are in the param's own units (as the link sends them) and written exactly: a
/// sidecar's 3-decimal rounding ([`sidecar::rounded`]) would turn a 0.0017 gain into 0.002,
/// and an `f32` prints its shortest round-trip form, so no binary error shows.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ParamChange {
    /// The param's name.
    pub name: String,
    /// Its value before the change: the airframe's, after any example flags that build the
    /// config (`--rate-p-scale`, recorded in [`RunMeta::args`]); core's default for a HIL
    /// board, which builds core's configs ([`crate::hil::copter_params`]).
    pub default: f32,
    /// The value flown.
    pub value: f32,
}

impl RunMeta {
    /// The sidecar kind the metadata is written as: `run.csv` gets `run.meta.json`.
    pub const KIND: &'static str = "meta.json";

    /// The metadata of `example` flying `airframe` with `args` (an example passes
    /// `env!("CARGO_BIN_NAME")` and `std::env::args().skip(1)`), on this [`BUILD`](crate::BUILD),
    /// with no params changed.
    pub fn new(
        example: impl Into<String>,
        airframe: impl Into<String>,
        args: impl IntoIterator<Item = impl Into<String>>,
    ) -> Self {
        Self {
            build: crate::BUILD.to_owned(),
            example: example.into(),
            args: args.into_iter().map(Into::into).collect(),
            airframe: airframe.into(),
            params: Vec::new(),
        }
    }

    /// The metadata with `params` as the params changed ([`ParamSnapshot::changes`]).
    #[must_use]
    pub fn with_params(mut self, params: Vec<ParamChange>) -> Self {
        self.params = params;
        self
    }

    /// Writes the metadata beside the recording at `record` (`--record`; `None` writes nothing)
    /// and returns the sidecar's path. A failed write is logged at `warn` and returns `None`:
    /// it loses diagnostics, not flight.
    ///
    /// # Examples
    ///
    /// ```no_run
    /// use lapwing_sitl::recorder::RunMeta;
    ///
    /// let record: Option<&str> = Some("run.csv"); // `--record`
    /// RunMeta::new("copter-auto-realflight", "quadcopter_x", std::env::args().skip(1))
    ///     .write_beside(record); // run.meta.json
    /// ```
    pub fn write_beside(&self, record: Option<impl AsRef<Path>>) -> Option<PathBuf> {
        match sidecar::write_json(record, Self::KIND, self) {
            Ok(Some(path)) => {
                info!("run metadata: {}", path.display());
                Some(path)
            }
            Ok(None) => None,
            Err(error) => {
                warn!("run metadata not written: {error}");
                None
            }
        }
    }

    /// Reads the metadata beside the recording at `record`, or `None` when it has none (a
    /// recording made before the sidecar, or without `--record`'s example).
    ///
    /// # Errors
    ///
    /// When the sidecar exists but can't be read or isn't valid metadata.
    pub fn read_beside(record: impl AsRef<Path>) -> io::Result<Option<Self>> {
        let path = sidecar::path(record.as_ref(), Self::KIND);
        let text = match fs::read_to_string(path) {
            Ok(text) => text,
            Err(error) if error.kind() == io::ErrorKind::NotFound => return Ok(None),
            Err(error) => return Err(error),
        };
        Ok(Some(serde_json::from_str(&text)?))
    }
}

/// Every param's value at one moment, to find the ones changed since: take it after building
/// the flight loop and before applying `--param`, then [`changes`](Self::changes) gives
/// [`RunMeta::params`].
///
/// # Examples
///
/// ```
/// use lapwing::guidance::copter::{CopterGuidance, CopterGuidanceConfig};
/// use lapwing::params::Params;
/// use lapwing_sitl::recorder::ParamSnapshot;
///
/// let mut guidance = CopterGuidance::new(CopterGuidanceConfig::default());
/// let defaults = ParamSnapshot::of(&guidance);
/// let name = guidance.param_name(0).expect("a param");
/// let value = guidance.param_at(0).expect("a value") * 0.5;
/// guidance.set_param(name, value).expect("in range");
///
/// let changes = defaults.changes(&guidance);
/// assert_eq!(changes.len(), 1);
/// assert_eq!(changes[0].name, name);
/// assert_eq!(changes[0].value, value);
/// ```
#[derive(Debug, Clone, PartialEq)]
pub struct ParamSnapshot {
    /// Each param's index, name, and value.
    values: Vec<(usize, &'static str, f32)>,
}

impl ParamSnapshot {
    /// Every param of `params`, in index order.
    pub fn of(params: &impl Params) -> Self {
        let values = (0..params.param_count())
            .filter_map(|index| Some((index, params.param_name(index)?, params.param_at(index)?)))
            .collect();
        Self { values }
    }

    /// The params whose value in `params` (the same component the snapshot was taken of)
    /// differs from the snapshot's, in index order.
    pub fn changes(&self, params: &impl Params) -> Vec<ParamChange> {
        self.values
            .iter()
            .filter_map(|&(index, name, default)| {
                let value = params.param_at(index)?;
                (value != default).then(|| ParamChange {
                    name: name.to_owned(),
                    default,
                    value,
                })
            })
            .collect()
    }
}
