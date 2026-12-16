//! Turns a flight log (`link_pilot --log`, the bridge's `--log`) into a recorder CSV: one row
//! per logged record, in a sitl recorder column set followed by its `EstimationColumns`, with
//! `wall_s` the record's time since the flight's first tick. The estimation columns hold the
//! record's state as the estimate and its estimator health (`est_*_ok`), the truth NaN, so
//! `estimator_stats` reads the log's health. Then prints what the log held: records, the record
//! interval, records lost (from time gaps), other messages, bad frames, and each message kind's
//! count and mean rate over the records' span (`--json`: one JSON object, the kinds under
//! `kinds`).
//!
//! A log decodes only with the protocol version that wrote it; frames of another are counted
//! and named, and the header's writer says which build reads them. It exits 1 when the log
//! holds no record it can read.
//!
//! ```text
//! cargo run --release --bin log_to_csv -- flight.log flight.csv
//! cargo run --release --bin log_to_csv -- flight.log flight.csv --columns tailsitter --json
//! ```

use std::fs::{self, File};
use std::io::{BufWriter, Write};
use std::path::PathBuf;
use std::process;

use clap::{Parser, ValueEnum};
use lapwing_sitl::estimation::EstimationFeed;
use lapwing_sitl::lapwing::view::tailsitter_rotation;
use lapwing_sitl::recorder::{
    Columns, CopterColumns, CsvRecorder, QuadPlaneColumns, TailsitterColumns,
};
use lapwing_tools::flight_log::{LogSummary, LoggedEstimate, replay};

/// Turn a flight log into a recorder CSV.
#[derive(Parser)]
struct Args {
    /// The flight log.
    log: PathBuf,
    /// The CSV to write (truncating one there).
    csv: PathBuf,
    /// The recorder column set to write.
    #[arg(long, value_enum, default_value_t = ColumnSet::Copter)]
    columns: ColumnSet,
    /// Print the summary as one JSON object rather than a sentence.
    #[arg(long)]
    json: bool,
}

/// `--columns`: sitl's recorder column sets.
#[derive(Clone, Copy, ValueEnum)]
enum ColumnSet {
    /// `CopterColumns`.
    Copter,
    /// `TailsitterColumns`, in the eXplora's nose-up hover view.
    Tailsitter,
    /// `QuadPlaneColumns`.
    Quadplane,
}

fn main() {
    let args = Args::parse();
    match run(&args) {
        Ok(summary) => {
            if args.json {
                println!("{}", summary.json());
            } else {
                println!("log_to_csv: {}", summary.sentence());
            }
            if summary.records == 0 {
                eprintln!("log_to_csv: no record to write");
                process::exit(1);
            }
        }
        Err(error) => {
            eprintln!("log_to_csv: {error}");
            process::exit(1);
        }
    }
}

fn run(args: &Args) -> Result<LogSummary, Box<dyn std::error::Error>> {
    let mut log =
        fs::read(&args.log).map_err(|e| format!("failed to read {}: {e}", args.log.display()))?;
    let out = File::create(&args.csv)
        .map_err(|e| format!("failed to create {}: {e}", args.csv.display()))?;
    let out = BufWriter::new(out);
    match args.columns {
        ColumnSet::Copter => convert(&mut log, out, CopterColumns),
        ColumnSet::Tailsitter => {
            let columns = TailsitterColumns {
                view: tailsitter_rotation(),
            };
            convert(&mut log, out, columns)
        }
        ColumnSet::Quadplane => convert(&mut log, out, QuadPlaneColumns),
    }
}

/// Replays `log` into `columns` and the estimation columns on `out`, flushing it.
fn convert<C: Columns, W: Write>(
    log: &mut [u8],
    out: W,
    columns: C,
) -> Result<LogSummary, Box<dyn std::error::Error>> {
    let feed = EstimationFeed::new();
    let recorder = CsvRecorder::on_loop_time(Some(out), feed.columns(columns))?;
    let mut sink = LoggedEstimate::new(feed, recorder);
    let summary = replay(log, &mut sink);
    if let Some(mut out) = sink.into_inner().into_writer() {
        out.flush()?;
    }
    Ok(summary)
}
