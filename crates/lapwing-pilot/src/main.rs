//! `lapwing-pilot`: runs on the companion computer (or a laptop), owns the flight
//! controller's link, and serves a MAVLink ground station such as QGC through it. Usage, exit
//! codes, and the HTTP routes: the crate README.
//!
//! ```text
//! cargo run -p lapwing-pilot
//! cargo run -p lapwing-pilot -- --gcs udpout:192.168.1.20:14550
//! cargo run -p lapwing-pilot -- --link serial:/dev/ttyACM0:921600
//! cargo run -p lapwing-pilot -- --json --log flight.log
//! ```

use std::process::ExitCode;

use clap::Parser;
use env_logger::Builder;
use lapwing_pilot::run::{Args, run};

fn main() -> ExitCode {
    Builder::new()
        .filter_level(log::LevelFilter::Info)
        .parse_default_env()
        .format_timestamp_millis()
        .init();
    run(&Args::parse())
}
