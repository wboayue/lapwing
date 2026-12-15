//! A second stop signal, of the other kind, exits the process with status 1. A test binary of
//! its own: it runs itself again as the process that takes the signals.
#![cfg(unix)]

use std::process::Command;

use lapwing_sitl::ShutdownSignal;
use signal_hook::consts::{SIGINT, SIGTERM};

/// Set in the child: install the handlers and raise both signals there.
const CHILD: &str = "SHUTDOWN_SECOND_SIGNAL_CHILD";

#[test]
fn a_second_stop_signal_exits() {
    if std::env::var_os(CHILD).is_some() {
        let shutdown = ShutdownSignal::install().expect("handler registers");
        signal_hook::low_level::raise(SIGTERM).expect("raises");
        assert!(shutdown.is_set());
        signal_hook::low_level::raise(SIGINT).expect("raises");
        // Still running: the second signal didn't exit.
        std::process::exit(0);
    }

    let status = Command::new(std::env::current_exe().expect("test binary"))
        .args(["--exact", "a_second_stop_signal_exits", "--nocapture"])
        .env(CHILD, "1")
        .status()
        .expect("runs");
    assert_eq!(status.code(), Some(1));
}
