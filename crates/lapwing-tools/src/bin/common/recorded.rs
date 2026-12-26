//! Recordings made by the simulator recorder (`lapwing_sitl::recorder::CsvRecorder`), for
//! the tools' tests: each test that includes this file reads the CSV a column set writes today,
//! not a hand-written header that can fall behind it.

use std::path::PathBuf;
use std::time::Duration;

use lapwing::testing::RecordedTick;
use lapwing::{
    ActuatorCommand, AttitudeSetpoint, Command, ControlOutput, FailsafeState, FlightMode,
    FlightModeReport, Saturation, Setpoint, TelemetryPublisher, Vec3, VehicleState,
};
use lapwing_sitl::recorder::{Columns, CsvRecorder, ParamChange, RunMeta};

/// An armed tick in `mode` at `position_m` (NED from the origin, `z` the altitude up), flown by a
/// failsafe's fallback with the pitch rate loop saturated: every loop field set.
pub fn tick(mode: FlightMode, position_m: Vec3) -> RecordedTick {
    let mut saturation = Saturation::default();
    saturation.moments[1] = true;
    RecordedTick {
        tick: 0,
        time: Duration::ZERO,
        dt: Duration::from_millis(4),
        elapsed: Duration::from_millis(7),
        armed: true,
        command: Command::default(),
        setpoint: Setpoint::Attitude(AttitudeSetpoint::default()),
        state: VehicleState {
            position_m,
            ..Default::default()
        },
        control: ControlOutput::default(),
        actuators: ActuatorCommand::default(),
        saturation,
        failsafe: Some(FailsafeState::Fallback),
        flight_mode: FlightModeReport {
            mode,
            ..Default::default()
        },
        wind: None,
        landed: None,
        estimator_health: None,
        crashed: false,
    }
}

/// The CSV `columns` write for `ticks`.
pub fn csv<C: Columns>(columns: C, ticks: &[RecordedTick]) -> String {
    let mut recorder = CsvRecorder::new(Some(Vec::new()), columns).expect("header written");
    for tick in ticks {
        recorder.publish(&tick.as_record());
    }
    String::from_utf8(recorder.into_writer().expect("a writer")).expect("UTF-8")
}

/// A run's metadata, as an example writes it beside its recording.
#[allow(dead_code)] // Not every test binary including this file reads a run from disk.
pub fn meta() -> RunMeta {
    RunMeta::new(
        "quadplane-auto-realflight",
        "titan_cobra",
        ["flights/cobra_legs.csv", "--param", "FWD_THR_GAIN=1.2"],
    )
    .with_params(vec![ParamChange {
        name: "FWD_THR_GAIN".to_owned(),
        default: 1.0,
        value: 1.2,
    }])
}

/// Writes `csv` as `run.csv` in a new temp directory named for `test`, with [`meta`] beside it
/// as an example writes it, and returns the CSV's path. The caller removes its directory.
#[allow(dead_code)] // Not every test binary including this file reads a run from disk.
pub fn write_run(test: &str, csv: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("{test}-{}", std::process::id()));
    std::fs::create_dir_all(&dir).expect("dir created");
    let path = dir.join("run.csv");
    std::fs::write(&path, csv).expect("CSV written");
    meta().write_beside(Some(&path)).expect("metadata written");
    path
}
