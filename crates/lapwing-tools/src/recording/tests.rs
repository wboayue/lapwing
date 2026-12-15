use assert2::check;

use super::*;

#[path = "../bin/common/recorded.rs"]
mod recorded;

/// A quadplane-like recording: a text column, a NaN gap, and a truncated last row.
const CSV: &str = "wall_s,mode,altitude,sp_kind,lift_share,north_m,east_m
0.0,0,1.0,attitude,NaN,0.0,0.0
0.5,2,2.0,blend,1.0,1.0,0.0
1.0,2,3.0,blend,0.5,2.0,1.0
1.5,1,4.0,plane,NaN,3.0,2.0
2.0,3,5.0,blend,0.8,4.0,3.0
2.5,3,6.0";

/// A series' runs of (time, value) points.
type Runs = Vec<Vec<(f32, f32)>>;

/// A time window, in seconds.
type Window = (f32, f32);

fn recording() -> Recording {
    Recording::parse(CSV).expect("parsed")
}

/// Text cells read as NaN, and a short row is dropped.
#[test]
fn parses_numbers_and_drops_short_rows() {
    let recording = recording();
    check!(recording.rows.len() == 5);
    check!(recording.rows[1][3].is_nan());
    check!(recording.rows[1][2] == 2.0);
}

/// A file without `wall_s` first, or without a header, isn't a recording.
#[test]
fn rejects_other_csvs() {
    check!(Recording::parse("x,y,altitude,cruise_speed\n0,0,5,2").is_err());
    check!(Recording::parse("").is_err());
}

/// A header line finds columns by name; a data line reads only at the header's width, its
/// line end ignored.
#[test]
fn reads_a_line_at_a_time() {
    let header = Header::parse("wall_s,mode,sp_kind\n").expect("a header");
    check!(header.column("sp_kind") == Some(2));
    check!(header.column("altitude").is_none());
    check!(header.require("mode") == Ok(1));
    check!(header.require("altitude") == Err(RecordingError::MissingColumn("altitude")));
    let row = header.row("0.5,1,plane\n").expect("a whole row");
    check!(row[..2] == [0.5, 1.0]);
    check!(row[2].is_nan());
    check!(header.row("0.5,1").is_none());
    check!(header.row("0.5,1,plane,2").is_none());
    check!(Header::parse("mode,wall_s") == Err(RecordingError::NoTime));
    check!(Recording::parse("") == Err(RecordingError::Empty));
}

/// A series breaks at NaN cells, keeps to the window, and scales; a missing column is `None`.
#[test]
fn splits_series_at_gaps_within_the_window() {
    let recording = recording();
    let all = (f32::NEG_INFINITY, f32::INFINITY);
    // (column, scale, window, expected runs)
    let rows: [(&str, f32, Window, Option<Runs>); 4] = [
        (
            "lift_share",
            1.0,
            all,
            Some(vec![vec![(0.5, 1.0), (1.0, 0.5)], vec![(2.0, 0.8)]]),
        ),
        (
            "altitude",
            2.0,
            (0.5, 1.0),
            Some(vec![vec![(0.5, 4.0), (1.0, 6.0)]]),
        ),
        ("lift_share", 1.0, (1.4, 1.6), Some(vec![])),
        ("airspeed_mps", 1.0, all, None),
    ];
    for (column, scale, window, expected) in rows {
        check!(
            recording.series(column, scale, window) == expected,
            "{column} {window:?}"
        );
    }
}

/// Each column set's recording reads with the loop fields numeric: the measured tick, the
/// failsafe's code, and the saturation flags.
#[test]
fn reads_the_loop_fields_of_each_column_set() {
    use lapwing::FlightMode;
    use lapwing::nalgebra::UnitQuaternion;
    use lapwing_sitl::recorder::{CopterColumns, QuadPlaneColumns, TailsitterColumns};

    let ticks = [recorded::tick(FlightMode::Plane, Default::default())];
    let tailsitter = TailsitterColumns {
        view: UnitQuaternion::identity(),
    };
    let csvs = [
        ("copter", recorded::csv(CopterColumns, &ticks)),
        ("tailsitter", recorded::csv(tailsitter, &ticks)),
        ("quadplane", recorded::csv(QuadPlaneColumns, &ticks)),
    ];
    // (column, expected value)
    let expected = [
        ("elapsed_s", 0.007),
        ("failsafe", 1.0),
        ("sat_tilt", 0.0),
        ("sat_moment_y", 1.0),
        ("mode", PLANE_MODE),
    ];
    for (set, csv) in csvs {
        let recording = Recording::parse(&csv).expect("a recording");
        check!(recording.rows().len() == 1, "{set}");
        for (name, value) in expected {
            let column = recording.require(name).expect(name);
            check!(recording.rows()[0][column] == value, "{set}: {name}");
        }
    }
}

/// An X-Plane recording's simulator time reads back row by row; a recording without the
/// column reads `None` (#790).
#[test]
fn reads_the_simulator_time_when_recorded() {
    use lapwing::FlightMode;
    use lapwing_sitl::recorder::{QuadPlaneColumns, SimTimeColumns};

    let ticks = vec![recorded::tick(FlightMode::Plane, Default::default()); 2];
    let mut sim_times_s = [250.5, 250.5045].into_iter();
    let x_plane = SimTimeColumns::new(QuadPlaneColumns, move || {
        sim_times_s.next().unwrap_or(f32::NAN)
    });

    let recording = Recording::parse(&recorded::csv(x_plane, &ticks)).expect("a recording");
    check!(recording.sim_time_s() == Some(vec![250.5, 250.5045]));
    let recording =
        Recording::parse(&recorded::csv(QuadPlaneColumns, &ticks)).expect("a recording");
    check!(recording.sim_time_s() == None);
}

/// A recording an example wrote, with its run metadata beside it: the CSV parses as ever, and
/// the metadata reads back as written.
#[test]
fn reads_the_run_meta_beside_a_recording() {
    use lapwing::{FlightMode, Vec3};
    use lapwing_sitl::recorder::CopterColumns;

    let ticks = [recorded::tick(FlightMode::Copter, Vec3::zeros())];
    let path = recorded::write_run("recording-meta", &recorded::csv(CopterColumns, &ticks));

    let meta = run_meta(&path);
    let csv = std::fs::read_to_string(&path).expect("CSV readable");
    std::fs::remove_dir_all(path.parent().expect("a dir")).expect("dir removed");

    check!(meta.ok().flatten() == Some(recorded::meta()));
    check!(Recording::parse(&csv).map(|r| r.rows().len()).ok() == Some(1));
}

#[test]
fn reads_no_run_meta_without_a_sidecar() {
    let meta = run_meta(Path::new("/no-such-dir-recording/run.csv"));
    check!(matches!(meta, Ok(None)));
}
