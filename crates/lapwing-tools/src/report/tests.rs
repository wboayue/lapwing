use std::path::Path;

use assert2::check;

use super::*;

fn fields() -> Fields {
    vec![
        ("plane_s".into(), json_number(426.2)),
        ("handoff_dip_m".into(), Value::Null),
        ("worst_second_ticks".into(), 242_usize.into()),
    ]
}

/// Markdown prints the tool's header and rows as given.
#[test]
fn prints_markdown_as_given() {
    let mut output = Output::new(Format::Markdown, "| Lap |\n|---|");
    check!(output.header() == Some("| Lap |\n|---|"));
    for _ in 0..2 {
        check!(output.row("a", "| a |", &fields()) == "| a |");
    }
}

/// CSV prints its header with the first row only, a missing value as an empty cell.
#[test]
fn prints_the_csv_header_once() {
    let mut output = Output::new(Format::Csv, "| Lap |");
    check!(output.header() == None);
    check!(
        output.row("a", "| a |", &fields())
            == "run,plane_s,handoff_dip_m,worst_second_ticks\na,426.2,,242"
    );
    check!(output.row("b", "| b |", &fields()) == "b,426.2,,242");
}

/// JSON prints one object per run, a missing value as null.
#[test]
fn prints_a_json_object_per_run() {
    let mut output = Output::new(Format::Json, "| Lap |");
    check!(output.header() == None);
    for run in ["a", "b"] {
        let line = output.row(run, "", &fields());
        let object: Value = serde_json::from_str(&line).expect("JSON");
        check!(object["run"] == run);
        check!(object["plane_s"] == 426.2);
        check!(object["handoff_dip_m"].is_null());
        check!(object["worst_second_ticks"] == 242);
        check!(object.as_object().map(serde_json::Map::len) == Some(4));
    }
}

/// Each CSV cell holds the JSON value of its column.
#[test]
fn csv_and_json_carry_the_same_values() {
    let mut csv = Output::new(Format::Csv, "");
    let mut json = Output::new(Format::Json, "");
    let csv = csv.row("a", "", &fields());
    let object: Value = serde_json::from_str(&json.row("a", "", &fields())).expect("JSON");
    let mut lines = csv.lines();
    let (names, cells) = (lines.next().expect("header"), lines.next().expect("row"));
    check!(names.split(',').count() == cells.split(',').count());
    for (name, cell) in names.split(',').zip(cells.split(',')) {
        let expected = match &object[name] {
            Value::Null => String::new(),
            Value::String(text) => text.clone(),
            number => number.to_string(),
        };
        check!(cell == expected, "{name}");
    }
}

/// A cell quotes a comma, quote, or line break, doubling inner quotes.
#[test]
fn quotes_csv_cells_that_need_it() {
    for (value, cell) in [
        (Value::from("537-tB"), "537-tB"),
        (Value::from("a,b"), "\"a,b\""),
        (Value::from("a\"b"), "\"a\"\"b\""),
        (Value::from("a\nb"), "\"a\nb\""),
        (Value::Null, ""),
        (json_number(0.158), "0.158"),
        (Value::from(242_usize), "242"),
    ] {
        check!(csv_cell(&value) == cell, "{value}");
    }
}

#[test]
fn names_a_run_after_its_file_stem() {
    for (path, name) in [
        ("runs/537-tB.csv", "537-tB"),
        ("run-4", "run-4"),
        ("/", "/"),
    ] {
        check!(run_name(Path::new(path)) == name);
    }
}

/// Rounded to 3 decimals, so an `f32` doesn't print its binary error; not a number is null.
#[test]
fn rounds_json_numbers_to_three_decimals() {
    for (value, json) in [
        (412.3_f32, "412.3"),
        (0.16449_f32, "0.164"),
        (-3.5_f32, "-3.5"),
        (f32::NAN, "null"),
        (f32::INFINITY, "null"),
    ] {
        check!(json_number(value).to_string() == json, "{value}");
    }
}
