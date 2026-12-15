use std::net::TcpListener;

use assert2::{assert, check};
use clap::Parser;

use super::*;

#[derive(Parser)]
struct Cli {
    #[command(flatten)]
    bridge: BridgeArgs,
}

const GCS: &str = "udpin:127.0.0.1:0";
const HTTP_BIND: &str = "127.0.0.1:0";

/// The bridge's options: the ground station on `gcs`, the HTTP server on `http_bind`, then
/// `flags`.
fn args(gcs: &str, http_bind: &str, flags: &[&str]) -> BridgeArgs {
    let mut argv = vec!["test", "--gcs", gcs, "--http-bind", http_bind];
    argv.extend_from_slice(flags);
    Cli::try_parse_from(argv).expect("valid flags").bridge
}

/// A metadata URL for a server bound to a port the system picks.
const URL: [&str; 2] = ["--http-url", "http://127.0.0.1:14580"];

#[test]
fn starts_a_pump_on_its_ground_station_and_http_server() {
    for flags in [
        &URL[..],
        &["--no-origin", "--no-metadata"],
        &["--origin", "47.0,8.0,500", URL[0], URL[1]],
    ] {
        check!(args(GCS, HTTP_BIND, flags).start(None).is_ok(), "{flags:?}");
    }
}

#[test]
fn reports_why_it_could_not_start() {
    let taken = TcpListener::bind("127.0.0.1:0").expect("a free port");
    let taken = taken.local_addr().expect("bound").to_string();

    let gcs = args("nonsense", HTTP_BIND, &URL).start(None);
    assert!(let Err(StartError::Gcs { addr, .. }) = gcs);
    check!(addr == "nonsense");

    let http = args(GCS, &taken, &URL).start(None);
    assert!(let Err(StartError::Http { addr, .. }) = http);
    check!(addr == taken);

    let unreachable = args(GCS, "0.0.0.0:0", &[]).start(None);
    assert!(let Err(StartError::MetadataUrl(_)) = unreachable);
}
