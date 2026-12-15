//! Reading a recorder CSV (`lapwing_sitl::recorder`): a header line naming the columns,
//! `wall_s` first, then one numeric row per tick.
//!
//! Columns are found by their header names, so any column set reads. Text cells (`sp_kind`)
//! read as NaN, and a row of the wrong width (the last one of a stopped run) is dropped.
//! [`run_meta`] reads what produced a recording, from the metadata sidecar beside it.
//!
//! # Examples
//!
//! ```
//! use lapwing_tools::recording::Recording;
//!
//! let recording = Recording::parse("wall_s,altitude\n0.0,1.5\n0.1,1.6\n").expect("a recording");
//! let altitude = recording.column("altitude").expect("an altitude column");
//! assert_eq!(recording.rows()[1][altitude], 1.6);
//! ```

use std::io;
use std::path::Path;

use lapwing_sitl::recorder::RunMeta;
use thiserror::Error;

#[cfg(test)]
mod tests;

/// The time column every recorder writes first, seconds since the recorder was made.
pub const TIME: &str = "wall_s";

/// The simulator's own time, s, where the recording has it (X-Plane's examples:
/// `SimTimeColumns`). X-Plane's clock runs about 1.1 times [`TIME`]'s
/// (`docs/findings/xplane-sim-clock-runs-fast.md`), so a rate or an integral over the physics
/// reads true over this one.
pub const SIM_TIME: &str = "sim_time_s";

/// `mode` in plane flight (every recorder column set: 0 copter, 1 plane, 2 to plane, 3 to
/// copter, 9 other).
pub const PLANE_MODE: f32 = 1.0;

/// What produced the recording at `csv` (build, example, arguments, airframe, changed params),
/// from the `<stem>.meta.json` sidecar the examples write beside it; `None` without one.
///
/// # Errors
///
/// When the sidecar exists but can't be read or isn't run metadata.
///
/// # Examples
///
/// ```
/// use std::path::Path;
///
/// use lapwing_tools::recording::run_meta;
///
/// let meta = run_meta(Path::new("no-such-run.csv")).expect("no sidecar isn't an error");
/// assert!(meta.is_none());
/// ```
pub fn run_meta(csv: &Path) -> io::Result<Option<RunMeta>> {
    RunMeta::read_beside(csv)
}

/// Why a CSV isn't a recording.
#[derive(Debug, Clone, PartialEq, Eq, Error)]
pub enum RecordingError {
    /// The text has no header line.
    #[error("empty recording")]
    Empty,
    /// The header's first column isn't [`TIME`].
    #[error("not a recording: the first column isn't `{TIME}`")]
    NoTime,
    /// A column the reader needs isn't in the header.
    #[error("no `{0}` column")]
    MissingColumn(&'static str),
}

/// A recording's column names, from its header line.
///
/// # Examples
///
/// Reading a recording a line at a time, as it grows:
///
/// ```
/// use lapwing_tools::recording::Header;
///
/// let header = Header::parse("wall_s,mode,sp_kind").expect("a header");
/// let row = header.row("0.5,1,plane").expect("a whole row");
/// assert_eq!(row[header.column("mode").expect("a mode column")], 1.0);
/// assert!(row[2].is_nan());
/// assert!(header.row("0.6,1").is_none());
/// ```
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Header {
    columns: Vec<String>,
}

impl Header {
    /// Parses a header line.
    ///
    /// # Errors
    ///
    /// [`RecordingError::NoTime`] when the first column isn't [`TIME`].
    pub fn parse(line: &str) -> Result<Self, RecordingError> {
        let columns: Vec<String> = line.trim_end().split(',').map(str::to_owned).collect();
        if columns.first().map(String::as_str) != Some(TIME) {
            return Err(RecordingError::NoTime);
        }
        Ok(Self { columns })
    }

    /// `name`'s index in a row, or `None` without the column.
    pub fn column(&self, name: &str) -> Option<usize> {
        self.columns.iter().position(|c| c == name)
    }

    /// `name`'s index in a row, for a column the reader can't do without.
    ///
    /// # Errors
    ///
    /// [`RecordingError::MissingColumn`] without the column.
    pub fn require(&self, name: &'static str) -> Result<usize, RecordingError> {
        self.column(name).ok_or(RecordingError::MissingColumn(name))
    }

    /// One data line's cells, text as NaN; `None` when its width isn't the header's.
    pub fn row(&self, line: &str) -> Option<Vec<f32>> {
        let row: Vec<f32> = line
            .trim_end()
            .split(',')
            .map(|cell| cell.trim().parse().unwrap_or(f32::NAN))
            .collect();
        (row.len() == self.columns.len()).then_some(row)
    }
}

/// A parsed recorder CSV: its header and numeric rows.
#[derive(Debug, Clone, PartialEq)]
pub struct Recording {
    header: Header,
    rows: Vec<Vec<f32>>,
}

impl Recording {
    /// Parses a whole recorder CSV, dropping rows of the wrong width.
    ///
    /// # Errors
    ///
    /// No header, or no [`TIME`] column first.
    pub fn parse(text: &str) -> Result<Self, RecordingError> {
        let mut lines = text.lines();
        let header = Header::parse(lines.next().ok_or(RecordingError::Empty)?)?;
        let rows = lines.filter_map(|line| header.row(line)).collect();
        Ok(Self { header, rows })
    }

    /// `name`'s index in a row, or `None` without the column.
    pub fn column(&self, name: &str) -> Option<usize> {
        self.header.column(name)
    }

    /// `name`'s index in a row, for a column the reader can't do without.
    ///
    /// # Errors
    ///
    /// [`RecordingError::MissingColumn`] without the column.
    pub fn require(&self, name: &'static str) -> Result<usize, RecordingError> {
        self.header.require(name)
    }

    /// The rows, in time order, [`TIME`] at index 0.
    pub fn rows(&self) -> &[Vec<f32>] {
        &self.rows
    }

    /// Each row's simulator time ([`SIM_TIME`]), s; `None` for a recording without it.
    ///
    /// # Examples
    ///
    /// ```
    /// use lapwing_tools::recording::Recording;
    ///
    /// let csv = "wall_s,sim_time_s\n0.0,100.0\n0.1,100.112\n";
    /// let x_plane = Recording::parse(csv).expect("a recording");
    /// assert_eq!(x_plane.sim_time_s(), Some(vec![100.0, 100.112]));
    /// let other = Recording::parse("wall_s,altitude\n0.0,1.5\n").expect("a recording");
    /// assert_eq!(other.sim_time_s(), None);
    /// ```
    pub fn sim_time_s(&self) -> Option<Vec<f32>> {
        let index = self.column(SIM_TIME)?;
        Some(self.rows.iter().map(|row| row[index]).collect())
    }

    /// `name`'s (time, value · scale) points within `window` (seconds, inclusive), split at
    /// NaN cells into runs; `None` without the column.
    pub fn series(
        &self,
        name: &str,
        scale: f32,
        (from_s, to_s): (f32, f32),
    ) -> Option<Vec<Vec<(f32, f32)>>> {
        let index = self.column(name)?;
        let mut runs = vec![Vec::new()];
        for row in &self.rows {
            let (time, value) = (row[0], row[index]);
            if !(from_s..=to_s).contains(&time) {
                continue;
            }
            if value.is_nan() {
                if runs.last().is_some_and(|run| !run.is_empty()) {
                    runs.push(Vec::new());
                }
                continue;
            }
            if let Some(run) = runs.last_mut() {
                run.push((time, value * scale));
            }
        }
        runs.retain(|run| !run.is_empty());
        Some(runs)
    }
}
