//! Files written beside a recording: what a run reports as data rather than log lines.
//!
//! A sidecar sits next to the `--record <path>` CSV, at that path with its extension swapped for
//! the sidecar's kind: `run-3.csv` gives `run-3.summary.json`. A `*.csv` glob over the
//! recordings never matches one. Kinds:
//!
//! | Kind | Holds | Written by |
//! |---|---|---|
//! | `summary.json` | the runner's ticks, rate, stalls, and slow stretches | [`RunSummary`](crate::runner::RunSummary) |
//! | `meta.json` | the build, example, arguments, airframe, and changed params | [`RunMeta`](crate::recorder::RunMeta) |
//! | `autotune.jsonl` | an autotune's events: fits, judged gains, stage results, tuned gains | [`AutotuneLog`](crate::autotune::results::AutotuneLog) |
//!
//! The format, for every kind:
//!
//! - A `.json` sidecar is one compact JSON object; a stream is JSON Lines (`.jsonl`), one object
//!   per line.
//! - Keys are snake_case, and a physical quantity carries its unit suffix (`elapsed_s`,
//!   `average_hz`). A value that doesn't exist is `null`.
//! - Numbers are rounded to 3 decimals ([`rounded`]): an `f32` widened as is would print its
//!   binary error (412.29998779296875). A value to reproduce or paste back into code, a param
//!   value or an autotune's gains, is the exception: it is written as its `f32`, whose shortest
//!   round-trip form has no binary error (0.0012, not 0.001).
//! - Adding a key isn't breaking; renaming or removing one is.
//!
//! No `--record` means no sidecar. A failed write loses diagnostics, not flight: callers log it
//! rather than panic.
//!
//! # Examples
//!
//! ```no_run
//! use lapwing_sitl::sidecar;
//!
//! let record: Option<&str> = Some("run.csv"); // `--record`
//! let written = sidecar::write_json(record, "summary.json", &[1, 2, 3]).expect("written");
//! assert_eq!(written.as_deref(), Some(std::path::Path::new("run.summary.json")));
//! ```

use std::fs::File;
use std::io::{self, BufWriter, Write};
use std::path::{Path, PathBuf};

use serde::Serialize;

#[cfg(test)]
mod tests;

/// The path of the `kind` sidecar (e.g. `"summary.json"`) beside the recording at `record`:
/// `record` with its extension, if any, replaced by `kind`.
///
/// # Examples
///
/// ```
/// use std::path::Path;
/// use lapwing_sitl::sidecar;
///
/// let path = sidecar::path(Path::new("flights/run-3.csv"), "summary.json");
/// assert_eq!(path, Path::new("flights/run-3.summary.json"));
/// ```
pub fn path(record: &Path, kind: &str) -> PathBuf {
    record.with_extension(kind)
}

/// Writes `value` as one line of compact JSON to the `kind` sidecar beside `record`, replacing
/// any earlier file, and returns its path; with no `record`, writes nothing and returns `None`.
///
/// # Errors
///
/// Returns the I/O error when the file can't be created or written, or `value` can't be
/// serialized (e.g. a map with non-string keys).
///
/// # Examples
///
/// ```
/// use lapwing_sitl::sidecar;
///
/// // No `--record` given: nothing written.
/// assert!(sidecar::write_json(None::<&str>, "summary.json", &0).expect("no file").is_none());
/// ```
pub fn write_json(
    record: Option<impl AsRef<Path>>,
    kind: &str,
    value: &impl Serialize,
) -> io::Result<Option<PathBuf>> {
    let Some(record) = record else {
        return Ok(None);
    };
    let path = path(record.as_ref(), kind);
    let mut out = BufWriter::new(File::create(&path)?);
    serde_json::to_writer(&mut out, value)?;
    out.write_all(b"\n")?;
    out.flush()?;
    Ok(Some(path))
}

/// A JSON Lines sidecar: one compact JSON object per [`write`](Self::write), each flushed as it
/// is written, so a run that is killed keeps every line before it. With no recording, writes
/// nothing.
///
/// # Examples
///
/// ```
/// use lapwing_sitl::sidecar::JsonLines;
///
/// let mut lines = JsonLines::new(Some(Vec::new()));
/// lines.write(&[1, 2])?;
/// lines.write(&"done")?;
/// let out = lines.into_writer().expect("a writer");
/// assert_eq!(String::from_utf8(out)?, "[1,2]\n\"done\"\n");
/// # Ok::<(), Box<dyn std::error::Error>>(())
/// ```
#[derive(Debug)]
pub struct JsonLines<W: Write = BufWriter<File>> {
    out: Option<W>,
    path: Option<PathBuf>,
}

impl JsonLines {
    /// Creates (or replaces) the `kind` sidecar beside `record` (e.g. `"autotune.jsonl"`); with
    /// no `record`, a sidecar that writes nothing.
    ///
    /// # Errors
    ///
    /// Returns the I/O error when the file can't be created.
    pub fn create(record: Option<impl AsRef<Path>>, kind: &str) -> io::Result<Self> {
        let Some(record) = record else {
            return Ok(Self::new(None));
        };
        let path = path(record.as_ref(), kind);
        let out = BufWriter::new(File::create(&path)?);
        Ok(Self {
            out: Some(out),
            path: Some(path),
        })
    }
}

impl<W: Write> JsonLines<W> {
    /// Lines written to `out`; `None` writes nothing.
    pub fn new(out: Option<W>) -> Self {
        Self { out, path: None }
    }

    /// The sidecar's path, when [`create`](JsonLines::create)d beside a recording.
    pub fn path(&self) -> Option<&Path> {
        self.path.as_deref()
    }

    /// Writes `value` as one line of compact JSON and flushes it.
    ///
    /// # Errors
    ///
    /// Returns the I/O error when the line can't be written or flushed, or `value` can't be
    /// serialized.
    pub fn write(&mut self, value: &impl Serialize) -> io::Result<()> {
        let Some(out) = &mut self.out else {
            return Ok(());
        };
        serde_json::to_writer(&mut *out, value)?;
        out.write_all(b"\n")?;
        out.flush()
    }

    /// The writer, if any.
    pub fn into_writer(self) -> Option<W> {
        self.out
    }
}

/// `value` rounded to 3 decimals (ms, mm, mHz), or `None` when it isn't finite: a sidecar writes
/// `None` as `null`.
///
/// # Examples
///
/// ```
/// use lapwing_sitl::sidecar::rounded;
///
/// assert_eq!(rounded(249.87654), Some(249.877));
/// assert_eq!(rounded(f64::NAN), None);
/// ```
pub fn rounded(value: f64) -> Option<f64> {
    value
        .is_finite()
        .then(|| (value * 1e3).round() / 1e3)
        .filter(|rounded| rounded.is_finite())
}
