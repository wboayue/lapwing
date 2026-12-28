use std::path::PathBuf;

use assert2::{assert, check};

use super::*;

/// The test-only input: Quail X4's bench inputs with the sim model's inertia and yaw torque.
const SIM_QUAIL: &str = "airframes/test/sim-quail-x4.json";

/// Most params a `POST /params` takes: the bridge's `MAX_SETS`.
const MAX_SETS: usize = 16;

/// A repo path from the workspace root.
fn repo(path: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .join(path)
}

fn args(flags: &[&str]) -> Args {
    Args::try_parse_from(["initial_gains"].iter().chain(flags)).expect("valid flags")
}

/// A scratch airframe file holding `json`.
fn file_with(name: &str, json: &str) -> PathBuf {
    let path =
        std::env::temp_dir().join(format!("initial_gains-{}-{name}.json", std::process::id()));
    fs::write(&path, json).expect("written");
    path
}

/// A 1 kg, 250 mm quad on 5-inch props, by the issue's flags: `quad_x`'s inputs on the sim.
const QUAD_FLAGS: [&str; 14] = [
    "--mass",
    "1.0",
    "--diagonal",
    "0.25",
    "--thrust-to-weight",
    "2.4",
    "--motor-time-constant-s",
    "0.03",
    "--prop-diameter-m",
    "0.127",
    "--inertia-kgm2",
    "0.01,0.01,0.018",
    "--yaw-torque-per-thrust-m",
    "0.016",
];

/// Flags alone are an airframe: the issue's `--mass ... --diagonal ...` prints a config.
#[test]
fn flags_alone_print_a_config() {
    let printed = run(&args(&QUAD_FLAGS)).expect("an estimate");
    for part in [
        "CopterStabilizerConfig {",
        "roll_gains: Gains {",
        "yaw_gains: Gains {",
        "thrust_curve_exponent: 0.5000",
        "gyro_cutoff_hz: 75.00",
        "hover_thrust",
    ] {
        check!(printed.output.contains(part), "{part}: {}", printed.output);
    }
    check!(printed.explanation.is_none());
}

/// The file's inputs, each flag over the file's value.
#[test]
fn a_flag_overrides_the_files_value() {
    let path = repo(SIM_QUAIL);
    let path_text = path.to_str().expect("a UTF-8 path");
    let (inputs, _) = resolve(&args(&["--airframe", path_text])).expect("resolves");
    check!(inputs.mass_kg == 1.473);
    check!(inputs.thrust == MaxThrust::ThrustToWeight(2.96));
    check!(inputs.thrust_exponent == 1.5);
    check!(
        inputs.inertia == Inertia::Measured(Vec3::new(0.028_320_717, 0.028_320_717, 0.056_641_433))
    );
    let (inputs, config) = resolve(&args(&[
        "--airframe",
        path_text,
        "--mass-kg",
        "1.6",
        "--max-thrust-n",
        "11",
        "--inertia-kgm2",
        "0.02,0.02,0.04",
        "--loop-hz",
        "500",
    ]))
    .expect("resolves");
    check!(inputs.mass_kg == 1.6);
    check!(inputs.diagonal_m == 0.5);
    check!(inputs.thrust == MaxThrust::PerMotorN(11.0));
    check!(inputs.inertia == Inertia::Measured(Vec3::new(0.02, 0.02, 0.04)));
    check!(config.dt_s == 1.0 / 500.0);
}

/// Every input and design key a file may hold is read.
#[test]
fn reads_every_key_of_a_file() {
    let path = file_with(
        "every-key",
        r#"{"description": "x", "mass_kg": 2, "diagonal_m": 0.4, "max_thrust_n": 12,
            "thrust_exponent": 1.8, "motor_time_constant_s": 0.04, "prop_diameter_m": 0.2,
            "inertia_kgm2": [0.03, 0.04, 0.06], "yaw_torque_per_thrust_m": 0.02,
            "arm_end_mass_kg": 0.1, "battery_mass_kg": 0.5, "battery_size_m": [0.15, 0.05, 0.04],
            "battery_offset_m": 0.03,
            "loop_hz": 400, "assumed_latency_s": 0.01, "gain_back_off": 0.9,
            "thrust_factor": 0.85, "yaw_ratio": 2, "gyro_cutoff_hz": 50,
            "yaw_torque_per_diameter": 0.07, "least_yaw_torque_per_diameter": 0.05}"#,
    );
    let (inputs, config) =
        resolve(&args(&["--airframe", path.to_str().expect("UTF-8")])).expect("resolves");
    let expected_inputs = AirframeInputs {
        mass_kg: 2.0,
        diagonal_m: 0.4,
        thrust: MaxThrust::PerMotorN(12.0),
        thrust_exponent: 1.8,
        motor_time_constant_s: 0.04,
        prop_diameter_m: 0.2,
        // The measured inertia wins over the parts.
        inertia: Inertia::Measured(Vec3::new(0.03, 0.04, 0.06)),
        yaw_torque: YawTorque::PerThrustM(0.02),
    };
    let expected_config = InitialConfig {
        dt_s: 1.0 / 400.0,
        assumed_latency_s: 0.01,
        gain_back_off: 0.9,
        mixer: MixerConfig {
            thrust_factor: 0.85,
            yaw_ratio: 2.0,
        },
        gyro_cutoff_hz: Some(50.0),
        yaw_torque_per_diameter: 0.07,
        least_yaw_torque_per_diameter: 0.05,
        ..InitialConfig::default()
    };
    check!(inputs == expected_inputs);
    check!(config == expected_config);
}

/// A 1 kg, 250 mm quad on 5-inch props from its weighed parts and its prop alone: no inertia or
/// yaw torque.
const PARTS_FLAGS: [&str; 18] = [
    "--mass",
    "1.0",
    "--diagonal",
    "0.25",
    "--thrust-to-weight",
    "2.4",
    "--motor-time-constant-s",
    "0.03",
    "--prop-diameter-m",
    "0.127",
    "--arm-end-mass-kg",
    "0.045",
    "--battery-mass-kg",
    "0.2",
    "--battery-size-m",
    "0.075,0.035,0.035",
    "--battery-offset-m",
    "0.02",
];

/// A file of the parts keys alone, no inertia or yaw torque, prints a config, its inertia from
/// the parts and its yaw torque from the prop (#995).
#[test]
fn parts_keys_alone_print_a_config() {
    let path = file_with(
        "parts",
        r#"{"mass_kg": 1.473, "diagonal_m": 0.5, "thrust_to_weight": 2.96,
            "thrust_exponent": 1.5, "motor_time_constant_s": 0.06, "prop_diameter_m": 0.254,
            "arm_end_mass_kg": 0.1195, "battery_mass_kg": 0.54,
            "battery_size_m": [0.150, 0.048, 0.038], "battery_offset_m": 0.031}"#,
    );
    let path = path.to_str().expect("UTF-8");
    let printed = run(&args(&["--airframe", path])).expect("an estimate");
    check!(
        printed.output.contains("CopterStabilizerConfig {"),
        "{}",
        printed.output
    );
    let (inputs, _) = resolve(&args(&["--airframe", path])).expect("resolves");
    let parts = WeighedParts {
        arm_end_mass_kg: 0.1195,
        battery_mass_kg: 0.54,
        battery_size_m: Vec3::new(0.150, 0.048, 0.038),
        battery_offset_m: 0.031,
    };
    check!(inputs.inertia == Inertia::Parts(parts));
    check!(inputs.yaw_torque == YawTorque::FromPropDiameter);
    // Each part by flag over the file's.
    let (inputs, _) = resolve(&args(&[
        "--airframe",
        path,
        "--arm-end-mass-kg",
        "0.12",
        "--battery-size-m",
        "0.16,0.05,0.04",
    ]))
    .expect("resolves");
    check!(
        inputs.inertia
            == Inertia::Parts(WeighedParts {
                arm_end_mass_kg: 0.12,
                battery_size_m: Vec3::new(0.16, 0.05, 0.04),
                ..parts
            })
    );
}

/// `--format json` and `--explain` name where the inertia and yaw torque came from: the parts
/// and the prop, or measured.
#[test]
fn json_and_explain_name_each_values_source() {
    let mut flags = PARTS_FLAGS.to_vec();
    flags.extend(["--format", "json", "--explain"]);
    let printed = run(&args(&flags)).expect("an estimate");
    let json: Value = serde_json::from_str(&printed.output).expect("JSON");
    check!(json["sources"]["inertia"] == "parts");
    check!(json["sources"]["yaw_torque"] == "prop_diameter");
    check!(json["inputs"]["inertia_kgm2"].is_null());
    check!(json["inputs"]["yaw_torque_per_thrust_m"].is_null());
    check!(json["inputs"]["parts"]["arm_end_mass_kg"] == 0.045);
    check!(json["inputs"]["parts"]["battery_size_m"][0] == 0.075);
    check!(json["config"]["yaw_torque_per_diameter"] == 0.0773);
    check!(json["config"]["least_yaw_torque_per_diameter"] == 0.043);
    check!(json["steps"]["inertia_kgm2"][0].is_number());
    check!(json["steps"]["heading_yaw_accel_radps2"].is_number());
    let explanation = printed.explanation.expect("an explanation");
    for part in [
        "(from the parts: 4 arm ends of 0.045 kg at the motors, a 0.2 kg battery",
        "yaw torque per thrust: 0.0773 x 0.1270 m prop = 0.0098 m (from the prop diameter)",
        "heading: designed on the weakest yaw the prop fit allows",
    ] {
        check!(explanation.contains(part), "{part}: {explanation}");
    }

    let mut flags = QUAD_FLAGS.to_vec();
    flags.extend(["--format", "json", "--explain"]);
    let printed = run(&args(&flags)).expect("an estimate");
    let json: Value = serde_json::from_str(&printed.output).expect("JSON");
    check!(json["sources"]["inertia"] == "measured");
    check!(json["sources"]["yaw_torque"] == "measured");
    check!(json["inputs"]["parts"].is_null());
    let explanation = printed.explanation.expect("an explanation");
    for part in ["yaw 0.01800 kg*m^2 (measured)", "0.0160 m (measured)"] {
        check!(explanation.contains(part), "{part}: {explanation}");
    }
    check!(!explanation.contains("weakest yaw"), "{explanation}");
}

/// A negative battery offset by flag reaches the estimate, which refuses it (exit 1): the flag
/// takes a value starting with `-`.
#[test]
fn a_negative_battery_offset_is_refused_by_the_estimate() {
    let mut flags = PARTS_FLAGS.to_vec();
    flags[17] = "-0.02";
    let failure = run(&args(&flags)).expect_err("a refusal");
    check!(failure.status == 1);
    check!(
        failure.message == "no estimate: battery_offset_m must be non-negative and finite",
        "{}",
        failure.message
    );
}

/// Weighed parts beside a measured inertia are checked but unused: the measured one wins.
#[test]
fn a_measured_inertia_wins_over_valid_parts() {
    let flags = [&QUAD_FLAGS[..], &PARTS_FLAGS[10..]].concat();
    let printed = run(&args(&[&flags[..], &["--format", "json"]].concat())).expect("an estimate");
    let json: Value = serde_json::from_str(&printed.output).expect("JSON");
    check!(json["sources"]["inertia"] == "measured");
    check!(json["inputs"]["parts"] == Value::Null);
}

/// What leaves nothing to estimate from is a usage error (exit 2), naming why.
#[test]
fn usage_errors_name_what_is_wrong() {
    let path = |name: &str, json: &str| file_with(name, json).to_str().expect("UTF-8").to_owned();
    let missing = path("missing", r#"{"mass_kg": 1, "diagonal_m": 0.25}"#);
    let both = path(
        "both",
        r#"{"mass_kg": 1, "diagonal_m": 0.25, "max_thrust_n": 6, "thrust_to_weight": 2}"#,
    );
    let misspelled = path("misspelled", r#"{"mass": 1}"#);
    let not_number = path("not-number", r#"{"mass_kg": "1"}"#);
    let bad_inertia = path(
        "bad-inertia",
        r#"{"mass_kg": 1, "diagonal_m": 0.25, "max_thrust_n": 6, "inertia_kgm2": [0.01, 0.01]}"#,
    );
    let bad_battery = path(
        "bad-battery",
        r#"{"mass_kg": 1, "diagonal_m": 0.25, "max_thrust_n": 6, "battery_size_m": [0.1, 0.03]}"#,
    );
    let not_object = path("not-object", "[1, 2]");
    let malformed = path("malformed", "{");
    // (case, flags, part of the message)
    let no_inertia = &QUAD_FLAGS[..10];
    let no_offset = &PARTS_FLAGS[..16];
    let mut two_battery_sides = PARTS_FLAGS.to_vec();
    two_battery_sides[15] = "0.075,0.035";
    let at_loop_hz = |hz| [&QUAD_FLAGS[..], &["--loop-hz", hz]].concat();
    let beside_measured = |parts: &[&'static str]| [&QUAD_FLAGS[..], parts].concat();
    let cases: [(&str, Vec<&str>, &str); 19] = [
        (
            "a refused part beside a measured inertia",
            beside_measured(&[
                "--arm-end-mass-kg=-5",
                "--battery-mass-kg",
                "0.2",
                "--battery-size-m",
                "0.075,0.035,0.035",
                "--battery-offset-m",
                "0.02",
            ]),
            "the weighed parts, unused beside the measured inertia_kgm2: arm_end_mass_kg must be \
             positive",
        ),
        (
            "a part missing beside a measured inertia",
            beside_measured(&["--arm-end-mass-kg", "0.045"]),
            "battery_mass_kg is required",
        ),
        (
            "a negative battery offset beside a measured inertia",
            [
                &QUAD_FLAGS[..],
                &PARTS_FLAGS[10..16],
                &["--battery-offset-m", "-0.02"],
            ]
            .concat(),
            "battery_offset_m must be non-negative",
        ),
        (
            "a loop past 1 kHz",
            at_loop_hz("1001"),
            "loop_hz 1001 Hz is past the fastest loop the estimate designs for, 1000 Hz",
        ),
        (
            "a 1e30 Hz loop",
            at_loop_hz("1e30"),
            "1000 Hz (the board's configured gyro rate)",
        ),
        (
            "no inertia or parts",
            no_inertia.to_vec(),
            "or a measured inertia_kgm2 (docs/tuning/copter-initial-gains.md#weighing-the-parts)",
        ),
        (
            "a part missing",
            no_offset.to_vec(),
            "battery_offset_m is required",
        ),
        (
            "two battery sides by flag",
            two_battery_sides,
            "--airframe battery_size_m: must be three numbers: length, width, height",
        ),
        (
            "two battery sides",
            vec!["--airframe", &bad_battery],
            "must be three numbers: length, width, height",
        ),
        (
            "no diagonal",
            vec!["--mass", "1", "--thrust-to-weight", "2"],
            "diagonal_m is required",
        ),
        (
            "two inertia axes by flag",
            vec![
                "--mass",
                "1",
                "--diagonal",
                "0.25",
                "--thrust-to-weight",
                "2",
                "--inertia-kgm2",
                "0.01,0.01",
            ],
            "three numbers: roll, pitch, yaw",
        ),
        (
            "no thrust",
            vec!["--airframe", &missing],
            "max_thrust_n or thrust_to_weight is required",
        ),
        (
            "both thrusts in the file",
            vec!["--airframe", &both],
            "not both",
        ),
        (
            "a misspelled key",
            vec!["--airframe", &misspelled],
            "--airframe mass: isn't an input",
        ),
        (
            "a string",
            vec!["--airframe", &not_number],
            "mass_kg: must be a number",
        ),
        (
            "two inertia axes",
            vec!["--airframe", &bad_inertia],
            "three numbers",
        ),
        (
            "not an object",
            vec!["--airframe", &not_object],
            "not a JSON object",
        ),
        ("malformed", vec!["--airframe", &malformed], "EOF"),
        (
            "no file",
            vec!["--airframe", "/nonexistent/airframe.json"],
            "/nonexistent/airframe.json",
        ),
    ];
    for (case, flags, part) in cases {
        let failure = run(&args(&flags)).expect_err(case);
        check!(failure.status == 2, "{case}");
        check!(
            failure.message.contains(part),
            "{case}: {}",
            failure.message
        );
    }
}

/// An input out of range or a motor without hover headroom is no estimate (exit 1), naming
/// why.
#[test]
fn no_estimate_exits_one_naming_why() {
    let mut nan = QUAD_FLAGS.to_vec();
    nan[1] = "NaN";
    let mut weak = QUAD_FLAGS.to_vec();
    weak[5] = "1.1";
    // The Alia 250's hover side at half its designed rate gains: no roll angle design.
    let alia_backed_off = vec![
        "--mass-kg",
        "2857",
        "--diagonal-m",
        "7.3256",
        "--thrust-to-weight",
        "1.3354",
        "--thrust-exponent",
        "0.66667",
        "--motor-time-constant-s",
        "0.17",
        "--prop-diameter-m",
        "3.81",
        "--inertia-kgm2",
        "8570,14300,6252",
        "--yaw-torque-per-thrust-m",
        "0.39",
        "--thrust-factor",
        "0.8",
        "--yaw-ratio",
        "1",
        "--gain-back-off",
        "0.5",
    ];
    let mut late = QUAD_FLAGS.to_vec();
    late.extend(["--loop-hz", "1000", "--assumed-latency-s", "0.04"]);
    // (case, flags, part of the message)
    let cases = [
        ("NaN mass", nan, "mass_kg"),
        (
            "40 ms at 1000 Hz",
            late,
            "no estimate: assumed_latency_s 0.0400 s (40.0 ticks) is past this loop rate's most, \
             0.0360 s (36.0 ticks)",
        ),
        ("thrust-to-weight 1.1", weak, "no headroom"),
        (
            "a slow frame backed off",
            alia_backed_off,
            "no estimate: no design for the Roll loop: ",
        ),
    ];
    for (case, flags, part) in cases {
        let failure = run(&args(&flags)).expect_err(case);
        check!(failure.status == 1, "{case}");
        check!(
            failure.message.contains(part),
            "{case}: {}",
            failure.message
        );
    }
}

/// The default assumed latency gives an estimate at fast loop rates too: (loop Hz, delay ticks).
#[test]
fn estimates_at_fast_loop_rates() {
    for (loop_hz, ticks) in [("500", 9), ("1000", 16)] {
        let mut flags = QUAD_FLAGS.to_vec();
        flags.extend(["--loop-hz", loop_hz, "--format", "json"]);
        let printed = run(&args(&flags)).expect(loop_hz);
        let json: Value = serde_json::from_str(&printed.output).expect("json");
        check!(json["steps"]["delay_ticks"] == ticks, "{loop_hz} Hz");
    }
}

/// `--format params` names at most [`MAX_SETS`] params, each one of the stabilizer's or the
/// hover thrust, and the values are the estimate's.
#[test]
fn params_are_stabilizer_params_and_the_hover_thrust() {
    let mut flags = QUAD_FLAGS.to_vec();
    flags.extend(["--format", "params"]);
    let printed = run(&args(&flags)).expect("an estimate");
    let body: Map<String, Value> = serde_json::from_str(&printed.output).expect("JSON");
    check!(body.len() <= MAX_SETS);
    check!(body.len() == PARAMS.len());
    for name in body.keys() {
        let stabilizer = CopterStabilizerConfig::PARAMS
            .iter()
            .any(|param| param.name() == name);
        check!(stabilizer || name == "GUID_ALT_HOVER", "{name}");
    }
    let (inputs, config) = resolve(&args(&QUAD_FLAGS)).expect("resolves");
    let estimate = estimate(&inputs, &config).expect("an estimate");
    let value = |name: &str| body[name].as_f64().expect("a number") as f32;
    let s = estimate.stabilizer;
    check!(value("STAB_RATE_RLL_P") == s.body_rate.roll_gains.p);
    check!(value("STAB_RATE_PIT_D") == s.body_rate.pitch_gains.d);
    check!(value("STAB_RATE_YAW_I") == s.body_rate.yaw_gains.i);
    check!(value("STAB_ATT_RLL_D") == s.attitude.roll_gains.d);
    check!(value("STAB_YAW_P") == s.yaw.gains.p);
    check!(value("STAB_THR_EXPO") == s.thrust_curve_exponent);
    check!(value("STAB_GYRO_FLT") == s.gyro_cutoff_hz);
    check!(value("GUID_ALT_HOVER") == estimate.hover_thrust);
}

/// Each golden params file is what `--format params` prints for its airframe: the real Quail's
/// computed parts (`airframes/quail-x4.json`), and the test-only sim inertia
/// (`airframes/test/sim-quail-x4.json`) the bridge's route test posts. Regenerate one with
/// `cargo run --bin initial_gains -- --airframe <airframe>.json --format params >
/// <airframe>.params.json`.
#[test]
fn the_golden_params_are_each_airframes_estimate() {
    let mut stale = Vec::new();
    for (airframe, golden) in [
        ("airframes/quail-x4.json", "airframes/quail-x4.params.json"),
        (SIM_QUAIL, "airframes/test/sim-quail-x4.params.json"),
    ] {
        let path = repo(airframe);
        let printed = run(&args(&[
            "--airframe",
            path.to_str().expect("UTF-8"),
            "--format",
            "params",
        ]))
        .expect("an estimate");
        let golden: Value =
            serde_json::from_str(&fs::read_to_string(repo(golden)).expect("golden")).expect("JSON");
        let printed: Value = serde_json::from_str(&printed.output).expect("JSON");
        if printed != golden {
            stale.push(airframe);
        }
    }
    assert!(stale.is_empty(), "golden params out of date for {stale:?}");
}

/// `--format json` parses and carries the inputs, the steps, and the gains.
#[test]
fn json_carries_inputs_steps_and_gains() {
    let mut flags = QUAD_FLAGS.to_vec();
    flags.extend(["--format", "json"]);
    let printed = run(&args(&flags)).expect("an estimate");
    let json: Value = serde_json::from_str(&printed.output).expect("JSON");
    check!(json["inputs"]["mass_kg"] == 1.0);
    check!(json["inputs"]["thrust_to_weight"] == 2.4);
    check!(json["inputs"]["max_thrust_n"].is_null());
    check!(json["config"]["assumed_latency_s"] == 0.015);
    check!(json["inputs"]["inertia_kgm2"][2] == 0.018);
    check!(json["inputs"]["yaw_torque_per_thrust_m"] == 0.016);
    check!(json["steps"]["delay_ticks"] == 5);
    check!(json["steps"]["large"] == false);
    check!(json["steps"]["accel_radps2"].as_array().map(Vec::len) == Some(3));
    check!(json["steps"]["designed_rate"]["yaw"]["p"].is_number());
    for gain in [
        "roll_rate",
        "pitch_rate",
        "yaw_rate",
        "roll",
        "pitch",
        "heading",
    ] {
        check!(json["gains"][gain]["p"].is_number(), "{gain}");
    }
    check!(json["gains"]["gyro_cutoff_hz"] == 75.0);
    check!(json["hover_thrust"].is_number());
    check!(json["params"]["GUID_ALT_HOVER"] == json["hover_thrust"]);
}

/// `--format json` carries a per-motor thrust as given.
#[test]
fn json_carries_a_per_motor_thrust() {
    let json: Value = serde_json::from_str(
        &run(&args(&[
            "--mass-kg",
            "1.0",
            "--diagonal-m",
            "0.25",
            "--max-thrust-n",
            "6",
            "--motor-time-constant-s",
            "0.03",
            "--prop-diameter-m",
            "0.127",
            "--inertia-kgm2",
            "0.01,0.01,0.018",
            "--yaw-torque-per-thrust-m",
            "0.016",
            "--format",
            "json",
        ]))
        .expect("an estimate")
        .output,
    )
    .expect("JSON");
    check!(json["inputs"]["max_thrust_n"] == 6.0);
    check!(json["inputs"]["thrust_to_weight"].is_null());
    check!(json["steps"]["thrust_to_weight"] == 2.447_318_8); // 4 × 6 N over 9.80665 N
}

/// `--explain` gives each gain's steps, apart from the output.
#[test]
fn explain_gives_each_gains_steps() {
    let mut flags = QUAD_FLAGS.to_vec();
    flags.extend(["--explain", "--format", "json"]);
    let printed = run(&args(&flags)).expect("an estimate");
    serde_json::from_str::<Value>(&printed.output).expect("the output stays JSON");
    let explanation = printed.explanation.expect("an explanation");
    for part in [
        "hover command",
        "hover thrust",
        "inertia: roll 0.01000, pitch 0.01000, yaw 0.01800",
        "m torque per thrust",
        "5 ticks of delay",
        "gyro low-pass 75 Hz (from the prop size)",
        "roll and pitch: D cancels the motor lag up to 0.06 s (D/P = the lag, at most that), I = 0.2 x P",
        "yaw: no D, I = 0.3 x P",
        "roll rate: P",
        "pitch rate: P",
        "yaw rate: P",
        "roll angle: P",
        "pitch angle: P",
        "heading angle: P",
    ] {
        check!(explanation.contains(part), "{part}: {explanation}");
    }
}

/// A large copter's explanation says why it has no D or I, and names a given gyro low-pass.
#[test]
fn explains_a_large_copters_design() {
    let mut flags = QUAD_FLAGS.to_vec();
    flags[7] = "0.17";
    flags.extend(["--explain", "--gyro-cutoff-hz", "30"]);
    let explanation = run(&args(&flags))
        .expect("an estimate")
        .explanation
        .expect("an explanation");
    for part in ["large copter", "30 Hz (given)"] {
        check!(explanation.contains(part), "{part}: {explanation}");
    }
}

/// Rust literals keep four significant figures and a decimal point: (value, literal).
#[test]
fn rust_literals_keep_four_figures() {
    let rows = [
        (2.553, "2.553"),
        (0.107_43, "0.1074"),
        (0.002_789, "0.002789"),
        (9.0, "9.000"),
        (42.0, "42.00"),
        (1234.5, "1234.5"),
        (0.0, "0.000"),
        (1.234_5e-12, "0.000000000"),
        (f32::INFINITY, "inf"),
    ];
    for (value, literal) in rows {
        check!(sig(value) == literal, "{value}");
    }
}
