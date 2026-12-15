use assert2::check;

use super::*;

#[path = "../../common/recorded.rs"]
mod recorded;

/// A quadplane-like recording: a text column, a NaN gap, and a truncated last row.
const CSV: &str = "wall_s,mode,altitude,sp_kind,lift_share,north_m,east_m
0.0,0,1.0,attitude,NaN,0.0,0.0
0.5,2,2.0,blend,1.0,1.0,0.0
1.0,2,3.0,blend,0.5,2.0,1.0
1.5,1,4.0,plane,NaN,3.0,2.0
2.0,3,5.0,blend,0.8,4.0,3.0
2.5,3,6.0";

fn recording() -> Recording {
    Recording::parse(CSV).expect("parsed")
}

/// Only panels with a column in the recording are drawn, in order.
#[test]
fn draws_only_panels_it_has_columns_for() {
    let titles: Vec<_> = panels(&recording()).iter().map(|p| p.title).collect();
    check!(titles == ["altitude (m)", "lift and thrust", "flight mode"]);
}

/// A recording renders to SVG; an empty window, an unknown extension, and a recording with no
/// plottable column are errors.
#[test]
fn renders_a_recording() {
    let dir = std::env::temp_dir().join(format!("plot_flight_{}", std::process::id()));
    std::fs::create_dir_all(&dir).expect("temp dir");
    let input = dir.join("lap.csv");
    std::fs::write(&input, CSV).expect("written");
    let input = input.to_str().expect("utf-8");
    let output = dir.join("lap.svg");
    let output = output.to_str().expect("utf-8");

    let all = (f32::NEG_INFINITY, f32::INFINITY);
    check!(render(input, output, all).is_ok());
    let svg = std::fs::read_to_string(output).expect("svg written");
    check!(svg.contains("ground track"));
    check!(render(input, output, (10.0, 20.0)).is_err());
    check!(render(input, &dir.join("lap.txt").to_string_lossy(), all).is_err());

    // Time and an unknown column: nothing to plot.
    let bare = dir.join("bare.csv");
    std::fs::write(&bare, "wall_s,other\n0.0,1.0\n").expect("written");
    check!(render(&bare.to_string_lossy(), output, all).is_err());
    std::fs::remove_dir_all(&dir).expect("cleaned up");
}

/// A copter recording (`CopterColumns`), loop fields and all, draws its panels and its flight
/// mode.
#[test]
fn draws_a_copter_recording() {
    use lapwing::{FlightMode, Vec3};
    use lapwing_sitl::recorder::CopterColumns;

    let ticks: [_; 2] = std::array::from_fn(|_| recorded::tick(FlightMode::Copter, Vec3::zeros()));
    let recording = Recording::parse(&recorded::csv(CopterColumns, &ticks)).expect("a recording");
    check!(recording.rows().len() == ticks.len());
    let titles: Vec<_> = panels(&recording).iter().map(|p| p.title).collect();
    check!(titles.contains(&"flight mode"));
    check!(titles.contains(&"altitude (m)"));
}
