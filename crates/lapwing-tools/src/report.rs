//! Output the metric tools share: a run's figures as a markdown table row (the tool's own), a
//! CSV row, or a JSON line, chosen with `--format`.
//!
//! CSV and JSON carry the same columns: `run` (the CSV's file stem), then the tool's
//! [`Fields`], named with their unit suffix (`peak_sink_mps`, `tilt_rms_deg`). A figure with no
//! value (markdown's "—") is an empty CSV cell and a JSON `null`, and so is a non-finite one
//! (markdown's `NaN`). Numbers are rounded to 3 decimals. CSV prints its header once, above
//! the first row; JSON prints one object per line, keys in name order.
//!
//! # Examples
//!
//! ```
//! use std::path::Path;
//!
//! use lapwing_tools::report::{Format, Output, json_number, run_name};
//!
//! assert_eq!(run_name(Path::new("runs/run-4.csv")), "run-4");
//! let fields = vec![
//!     ("airborne_s".to_owned(), json_number(107.1)),
//!     ("worst_second_ticks".to_owned(), serde_json::Value::Null),
//! ];
//! let mut csv = Output::new(Format::Csv, "| Run | ... |");
//! assert_eq!(csv.header(), None);
//! assert_eq!(csv.row("run-4", "", &fields), "run,airborne_s,worst_second_ticks\nrun-4,107.1,");
//! assert_eq!(csv.row("run-5", "", &fields), "run-5,107.1,");
//! let mut json = Output::new(Format::Json, "| Run | ... |");
//! assert_eq!(
//!     json.row("run-4", "", &fields),
//!     r#"{"airborne_s":107.1,"run":"run-4","worst_second_ticks":null}"#
//! );
//! ```

use std::path::Path;

use serde_json::Value;
use lapwing_sitl::sidecar;

#[cfg(test)]
mod tests;

/// How a metric tool prints its rows.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, clap::ValueEnum)]
pub enum Format {
    /// A markdown table, to paste on an issue or PR.
    #[default]
    Markdown,
    /// A header, then one comma-separated row per run.
    Csv,
    /// One JSON object per run, one per line.
    Json,
}

/// One run's figures in column order, by name with its unit suffix; a figure with no value is
/// [`Value::Null`].
pub type Fields = Vec<(String, Value)>;

/// A metric tool's output in one [`Format`]: its markdown rows under their header, or CSV
/// or JSON lines from each run's [`Fields`].
#[derive(Debug)]
pub struct Output {
    format: Format,
    markdown_header: String,
    rows: usize,
}

impl Output {
    /// Output in `format`; `markdown_header` heads a markdown table.
    pub fn new(format: Format, markdown_header: impl Into<String>) -> Self {
        Self {
            format,
            markdown_header: markdown_header.into(),
            rows: 0,
        }
    }

    /// What prints before any run: the markdown header, or nothing (CSV's header comes with its
    /// first row, from that row's names).
    pub fn header(&self) -> Option<&str> {
        (self.format == Format::Markdown).then_some(self.markdown_header.as_str())
    }

    /// One run's lines, without a trailing newline: `markdown_row`, a CSV row (under the header
    /// on the first), or a JSON object.
    pub fn row(&mut self, run: &str, markdown_row: &str, fields: &Fields) -> String {
        self.rows += 1;
        match self.format {
            Format::Markdown => markdown_row.to_owned(),
            Format::Csv => {
                let row = csv_line(run, fields.iter().map(|(_, value)| csv_cell(value)));
                if self.rows > 1 {
                    return row;
                }
                let names = fields.iter().map(|(name, _)| csv_text(name));
                format!("{}\n{row}", csv_line("run", names))
            }
            Format::Json => {
                let mut object = serde_json::Map::new();
                object.insert("run".into(), run.into());
                for (name, value) in fields {
                    object.insert(name.clone(), value.clone());
                }
                Value::Object(object).to_string()
            }
        }
    }
}

/// `first`, then `cells`, comma-separated.
fn csv_line(first: &str, cells: impl Iterator<Item = String>) -> String {
    let mut line = csv_text(first);
    for cell in cells {
        line.push(',');
        line.push_str(&cell);
    }
    line
}

/// A value as a CSV cell: empty for `null`.
fn csv_cell(value: &Value) -> String {
    match value {
        Value::Null => String::new(),
        Value::String(text) => csv_text(text),
        other => other.to_string(),
    }
}

/// `text` as a CSV cell, quoted (inner quotes doubled) when it holds a comma, quote, or line
/// break.
fn csv_text(text: &str) -> String {
    if text.contains([',', '"', '\n', '\r']) {
        format!("\"{}\"", text.replace('"', "\"\""))
    } else {
        text.to_owned()
    }
}

/// The file's stem, or its path when it has none: a run's name in a report.
pub fn run_name(path: &Path) -> String {
    path.file_stem().map_or_else(
        || path.display().to_string(),
        |stem| stem.to_string_lossy().into_owned(),
    )
}

/// `value` rounded to 3 decimals (mm, ms), as sitl's sidecars round theirs
/// ([`sidecar::rounded`]): an `f32` widened as is prints its binary error (412.29998779296875).
/// Not a number, or infinite, is `null`.
pub fn json_number(value: f32) -> Value {
    sidecar::rounded(f64::from(value))
        .and_then(serde_json::Number::from_f64)
        .map_or(Value::Null, Into::into)
}
