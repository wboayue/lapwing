use std::path::Path;

use assert2::check;
use lapwing::params::{ParamError, Params};

use super::{ParamChange, ParamSnapshot, RunMeta};

/// Three params, by hand: `A`, `B`, `C`.
#[derive(Debug, Clone, Copy)]
struct Three([f32; 3]);

const NAMES: [&str; 3] = ["A", "B", "C"];

impl Params for Three {
    fn param_count(&self) -> usize {
        NAMES.len()
    }

    fn param_name(&self, index: usize) -> Option<&'static str> {
        NAMES.get(index).copied()
    }

    fn param_at(&self, index: usize) -> Option<f32> {
        self.0.get(index).copied()
    }

    fn set_param_at(&mut self, index: usize, value: f32) -> Result<(), ParamError> {
        *self.0.get_mut(index).ok_or(ParamError::Unknown)? = value;
        Ok(())
    }
}

const DEFAULTS: [f32; 3] = [1.0, 0.0017, -2.5];

fn change(name: &str, default: f32, value: f32) -> ParamChange {
    ParamChange {
        name: name.to_owned(),
        default,
        value,
    }
}

#[test]
fn records_params_changed_from_defaults() {
    struct Row {
        name: &'static str,
        writes: &'static [(&'static str, f32)],
        expected: Vec<ParamChange>,
    }
    let rows = [
        Row {
            name: "none changed",
            writes: &[],
            expected: vec![],
        },
        Row {
            name: "one changed",
            writes: &[("B", 0.0021)],
            expected: vec![change("B", 0.0017, 0.0021)],
        },
        Row {
            name: "two changed, in index order",
            writes: &[("C", 3.0), ("A", 2.0)],
            expected: vec![change("A", 1.0, 2.0), change("C", -2.5, 3.0)],
        },
        Row {
            name: "set to its default",
            writes: &[("A", 1.0)],
            expected: vec![],
        },
        Row {
            name: "changed, then restored",
            writes: &[("C", 3.0), ("C", -2.5)],
            expected: vec![],
        },
    ];
    for row in rows {
        let mut params = Three(DEFAULTS);
        let snapshot = ParamSnapshot::of(&params);
        for &(name, value) in row.writes {
            params.set_param(name, value).expect("a known param");
        }
        check!(snapshot.changes(&params) == row.expected, "{}", row.name);
    }
}

fn meta() -> RunMeta {
    RunMeta::new(
        "copter-auto-realflight",
        "quadcopter_x",
        ["flights/hover.csv", "--param", "B=0.0021"],
    )
    .with_params(vec![change("B", 0.0017, 0.0021)])
}

#[test]
fn stamps_the_build() {
    let meta = meta();
    check!(meta.build == crate::BUILD);
    check!(meta.example == "copter-auto-realflight");
    check!(meta.airframe == "quadcopter_x");
}

#[test]
fn writes_nothing_without_a_recording() {
    check!(meta().write_beside(None::<&str>).is_none());
}

#[test]
fn reads_back_the_metadata_it_writes() {
    let dir = std::env::temp_dir().join(format!("run-meta-{}", std::process::id()));
    std::fs::create_dir_all(&dir).expect("dir created");
    let record = dir.join("run.csv");

    let written = meta().write_beside(Some(&record));
    let read = RunMeta::read_beside(&record);

    std::fs::remove_dir_all(&dir).expect("dir removed");
    check!(written == Some(dir.join("run.meta.json")));
    // Read back exactly: the param values aren't rounded.
    check!(read.ok().flatten() == Some(meta()));
}

#[test]
fn writes_param_values_unrounded() {
    let json = serde_json::to_string(&meta()).expect("serializes");
    check!(json.contains(r#"{"name":"B","default":0.0017,"value":0.0021}"#));
}

#[test]
fn reads_none_without_a_sidecar() {
    let read = RunMeta::read_beside(Path::new("/no-such-dir-run-meta/run.csv"));
    check!(matches!(read, Ok(None)));
}

#[test]
fn rejects_a_sidecar_that_isnt_metadata() {
    let dir = std::env::temp_dir().join(format!("run-meta-bad-{}", std::process::id()));
    std::fs::create_dir_all(&dir).expect("dir created");
    std::fs::write(dir.join("run.meta.json"), "{\"ticks\":3}\n").expect("written");

    let read = RunMeta::read_beside(dir.join("run.csv"));

    std::fs::remove_dir_all(&dir).expect("dir removed");
    check!(read.is_err());
}

#[test]
fn logs_rather_than_fails_a_write_in_a_missing_directory() {
    let record = Path::new("/no-such-dir-run-meta/run.csv");
    check!(meta().write_beside(Some(record)).is_none());
}
