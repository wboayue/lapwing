//! A copter's first gains from what can be measured on the bench, with no flight: core's
//! [`estimate`] on an airframe file's inputs, a flag overriding any of them, printed as Rust,
//! as params a board takes, or as JSON. The method is in
//! `docs/architecture/autotune.md#initial-gains`; how to fly the result, in
//! `docs/tuning/copter-initial-gains.md`.
//!
//! **Inputs**, each a flag or a key of the `--airframe` JSON object (the flag's name with `_`
//! for `-`; a flag wins over the file):
//!
//! - required: `mass_kg`, `diagonal_m` (motor to motor across the frame), one of
//!   `max_thrust_n` (per motor) or `thrust_to_weight`, `motor_time_constant_s`,
//!   `prop_diameter_m`;
//! - the inertia, one of: the weighed parts, `arm_end_mass_kg` (a motor, its prop, and its
//!   mount), `battery_mass_kg`, `battery_size_m` (length, width, height), and
//!   `battery_offset_m` (how far its center sits above or below the arms, positive either
//!   way); or `inertia_kgm2` (roll, pitch, yaw, measured), which wins over the parts, still
//!   checked when given;
//! - optional airframe: `thrust_exponent` (default 2: thrust as command²),
//!   `yaw_torque_per_thrust_m` (measured; else from the prop diameter);
//! - optional design: `loop_hz` (250, at most 1000), `assumed_latency_s`, `gain_back_off`,
//!   `thrust_factor`, `yaw_ratio`, `gyro_cutoff_hz` (else from the prop),
//!   `yaw_torque_per_diameter` and `least_yaw_torque_per_diameter` (the prop fit), each
//!   defaulting to core's.
//!
//! A file may also hold a `description` string. A thrust given one way in the file and the
//! other by flag takes the flag's.
//!
//! **Output** (`--format`):
//!
//! - `rust` (default): the `CopterStabilizerConfig` and hover thrust as an `airframes.rs`
//!   snippet;
//! - `params`: one JSON object of the [`PARAMS`] the estimate sets, by name, for the pilot's
//!   `POST /params` (then `just fc-diag params-save`); every other param stays at the board's
//!   value, so start from core's defaults (`just fc-diag params-erase`);
//! - `json`: one object, `inputs` (as resolved), `sources` (where the inertia and the yaw
//!   torque came from), `config`, `steps` (the physics and the design before the back-off),
//!   `gains`, `hover_thrust`, and `params`.
//!
//! `--explain` prints each gain's steps on stderr, naming where the inertia and yaw torque came
//! from.
//!
//! It exits 0 on an estimate, 1 when there is none (an input out of range, an assumed latency past
//! the loop rate's most in seconds and ticks, no hover headroom, or a loop with no design, named),
//! and 2 on a usage error (an input missing, no inertia or parts saying what to weigh, a part
//! missing by name, a loop rate past 1000 Hz, an unreadable or malformed file).
//!
//! ```text
//! cargo run --bin initial_gains -- --airframe airframes/test/sim-quail-x4.json
//! cargo run --bin initial_gains -- --mass 1.0 --diagonal 0.25 --thrust-to-weight 2.4 \
//!     --motor-time-constant-s 0.03 --prop-diameter-m 0.127 --arm-end-mass-kg 0.045 \
//!     --battery-mass-kg 0.2 --battery-size-m 0.075,0.035,0.035 --battery-offset-m 0.02 \
//!     --format json --explain
//! ```

use std::fmt::Write as _;
use std::fs;
use std::path::{Path, PathBuf};
use std::process;

use clap::{Parser, ValueEnum};
use serde_json::{Map, Value, json};
use thiserror::Error;

use lapwing::Vec3;
use lapwing::controllers::{Gains, RATE_I_PER_P, YAW_RATE_I_PER_P};
use lapwing::guidance::copter::CopterGuidanceConfig;
use lapwing::mixers::MixerConfig;
use lapwing::params::ParamTable;
use lapwing::stabilizers::copter::CopterStabilizerConfig;
use lapwing::tuning::autotune::COPTER_LOOP_SHAPING;
use lapwing::tuning::initial::{
    AirframeInputs, Inertia, InitialConfig, InitialEstimate, MAX_LOOP_HZ, MaxThrust, WeighedParts,
    YawTorque, estimate,
};

#[cfg(test)]
mod tests;

/// A copter's first gains from its bench measurements.
#[derive(Parser, Debug, Default)]
struct Args {
    /// A JSON object of inputs, by the flags' names with `_` (a flag overrides it).
    #[arg(long)]
    airframe: Option<PathBuf>,
    /// Take-off mass, in kg.
    #[arg(long, alias = "mass")]
    mass_kg: Option<f32>,
    /// Motor to motor across the frame's diagonal, in m.
    #[arg(long, alias = "diagonal")]
    diagonal_m: Option<f32>,
    /// One motor's thrust at full command, in N.
    #[arg(long, conflicts_with = "thrust_to_weight")]
    max_thrust_n: Option<f32>,
    /// All the motors' thrust at full command over the weight.
    #[arg(long)]
    thrust_to_weight: Option<f32>,
    /// n in thrust = max · command^n (2 for props).
    #[arg(long)]
    thrust_exponent: Option<f32>,
    /// A motor's lag from command to thrust, in s.
    #[arg(long)]
    motor_time_constant_s: Option<f32>,
    /// Prop diameter, in m.
    #[arg(long)]
    prop_diameter_m: Option<f32>,
    /// Inertia roll,pitch,yaw in kg·m², measured (a pendulum or CAD); wins over the parts, which
    /// are still checked when given.
    #[arg(long, value_delimiter = ',')]
    inertia_kgm2: Option<Vec<f32>>,
    /// One arm end weighed, in kg: a motor, its prop, and its mount.
    #[arg(long)]
    arm_end_mass_kg: Option<f32>,
    /// The battery's mass, in kg.
    #[arg(long)]
    battery_mass_kg: Option<f32>,
    /// The battery's length,width,height as mounted, in m.
    #[arg(long, value_delimiter = ',')]
    battery_size_m: Option<Vec<f32>>,
    /// How far the battery's center sits above or below the arms, in m, positive either way.
    /// A negative one is refused.
    #[arg(long, allow_negative_numbers = true)]
    battery_offset_m: Option<f32>,
    /// Prop drag torque per newton of thrust, in m, measured (a thrust stand's torque over
    /// thrust, or the prop maker's tables); else from the prop diameter.
    #[arg(long)]
    yaw_torque_per_thrust_m: Option<f32>,
    /// The flight loop's rate, in Hz: at most 1000, the board's configured gyro rate.
    #[arg(long)]
    loop_hz: Option<f32>,
    /// Delay assumed past the loop's one tick, in s: the margin.
    #[arg(long)]
    assumed_latency_s: Option<f32>,
    /// Share of the designed rate P and D kept, in (0, 1].
    #[arg(long)]
    gain_back_off: Option<f32>,
    /// The mixer's thrust factor.
    #[arg(long)]
    thrust_factor: Option<f32>,
    /// The mixer's yaw ratio.
    #[arg(long)]
    yaw_ratio: Option<f32>,
    /// The gyro low-pass, in Hz (else from the prop).
    #[arg(long)]
    gyro_cutoff_hz: Option<f32>,
    /// Yaw torque per thrust over prop diameter, for a yaw torque from the prop.
    #[arg(long)]
    yaw_torque_per_diameter: Option<f32>,
    /// The least yaw torque per thrust over prop diameter a prop may have: the heading's margin.
    #[arg(long)]
    least_yaw_torque_per_diameter: Option<f32>,
    /// Output: an `airframes.rs` snippet, `POST /params` JSON, or the whole estimate as JSON.
    #[arg(long, value_enum, default_value_t)]
    format: Format,
    /// Each gain's steps, on stderr.
    #[arg(long)]
    explain: bool,
}

/// What the tool prints.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, ValueEnum)]
enum Format {
    /// The config as an `airframes.rs` snippet.
    #[default]
    Rust,
    /// A `POST /params` body.
    Params,
    /// Inputs, steps, gains, and params as one JSON object.
    Json,
}

/// The params `--format params` sets: every stabilizer param the estimate designs or sets
/// apart from core's defaults (yaw rate D stays 0, heading I and D stay core's), and the hover
/// thrust. At most the 16 a `POST /params` takes.
const PARAMS: [&str; 16] = [
    "STAB_RATE_RLL_P",
    "STAB_RATE_RLL_I",
    "STAB_RATE_RLL_D",
    "STAB_RATE_PIT_P",
    "STAB_RATE_PIT_I",
    "STAB_RATE_PIT_D",
    "STAB_RATE_YAW_P",
    "STAB_RATE_YAW_I",
    "STAB_ATT_RLL_P",
    "STAB_ATT_RLL_D",
    "STAB_ATT_PIT_P",
    "STAB_ATT_PIT_D",
    "STAB_YAW_P",
    "STAB_THR_EXPO",
    "STAB_GYRO_FLT",
    "GUID_ALT_HOVER",
];

/// Why the tool has nothing to estimate from: a usage error (exit 2).
#[derive(Debug, Error, PartialEq)]
enum UsageError {
    #[error("{0}: {1}")]
    File(String, String),
    #[error("{0} is required (a flag or an --airframe key)")]
    Missing(&'static str),
    #[error("{field} is required (a flag or an --airframe key): {how}")]
    Unmeasured {
        field: &'static str,
        how: &'static str,
    },
    #[error("--airframe {key}: {why}")]
    Key { key: String, why: &'static str },
    #[error("the weighed parts, unused beside the measured inertia_kgm2: {0}")]
    UnusedParts(String),
    #[error(
        "loop_hz {0} Hz is past the fastest loop the estimate designs for, {MAX_LOOP_HZ} Hz (the board's configured gyro rate)"
    )]
    LoopRate(f32),
}

/// How to give a missing inertia: the guide's section on weighing the parts.
const INERTIA_HOW: &str = "weigh the parts and give arm_end_mass_kg, battery_mass_kg, \
     battery_size_m, and battery_offset_m, or a measured inertia_kgm2 \
     (docs/tuning/copter-initial-gains.md#weighing-the-parts)";

/// The keys of the weighed parts.
const PARTS_KEYS: [&str; 4] = [
    "arm_end_mass_kg",
    "battery_mass_kg",
    "battery_size_m",
    "battery_offset_m",
];

fn main() {
    match run(&Args::parse()) {
        Ok(printed) => {
            if let Some(explanation) = printed.explanation {
                eprint!("{explanation}");
            }
            println!("{}", printed.output);
        }
        Err(failure) => {
            eprintln!("initial_gains: {}", failure.message);
            process::exit(failure.status);
        }
    }
}

/// What a run prints: the output on stdout, `--explain`'s steps on stderr.
#[derive(Debug)]
struct Printed {
    output: String,
    explanation: Option<String>,
}

/// Why a run printed nothing: the message and the exit status.
#[derive(Debug)]
struct Failure {
    status: i32,
    message: String,
}

/// The estimate `args` ask for, formatted.
fn run(args: &Args) -> Result<Printed, Failure> {
    let (inputs, config) = resolve(args).map_err(|error| Failure {
        status: 2,
        message: error.to_string(),
    })?;
    let estimate = estimate(&inputs, &config).map_err(|error| Failure {
        status: 1,
        message: format!("no estimate: {error}"),
    })?;
    let output = match args.format {
        Format::Rust => rust(&estimate),
        Format::Params => Value::Object(params(&estimate)).to_string(),
        Format::Json => full_json(&inputs, &config, &estimate).to_string(),
    };
    Ok(Printed {
        output,
        explanation: args.explain.then(|| explain(&inputs, &config, &estimate)),
    })
}

/// The inputs and config from `args`'s file and flags, a flag over the file's value.
fn resolve(args: &Args) -> Result<(AirframeInputs, InitialConfig), UsageError> {
    let file = match &args.airframe {
        Some(path) => read_file(path)?,
        None => Map::new(),
    };
    let number = |key: &'static str, flag: Option<f32>| -> Result<Option<f32>, UsageError> {
        if flag.is_some() {
            return Ok(flag);
        }
        file.get(key)
            .map(|value| {
                value.as_f64().map(|v| v as f32).ok_or(UsageError::Key {
                    key: key.into(),
                    why: "must be a number",
                })
            })
            .transpose()
    };
    let required =
        |key: &'static str, flag: Option<f32>| number(key, flag)?.ok_or(UsageError::Missing(key));
    let mass_kg = required("mass_kg", args.mass_kg)?;
    let diagonal_m = required("diagonal_m", args.diagonal_m)?;
    // A thrust by flag replaces the file's either way.
    let thrust = match (args.max_thrust_n, args.thrust_to_weight) {
        (Some(n), _) => MaxThrust::PerMotorN(n),
        (_, Some(ratio)) => MaxThrust::ThrustToWeight(ratio),
        (None, None) => match (
            number("max_thrust_n", None)?,
            number("thrust_to_weight", None)?,
        ) {
            (Some(n), None) => MaxThrust::PerMotorN(n),
            (None, Some(ratio)) => MaxThrust::ThrustToWeight(ratio),
            (Some(_), Some(_)) => {
                return Err(UsageError::Key {
                    key: "max_thrust_n".into(),
                    why: "give it or thrust_to_weight, not both",
                });
            }
            (None, None) => return Err(UsageError::Missing("max_thrust_n or thrust_to_weight")),
        },
    };
    let measured_inertia = match &args.inertia_kgm2 {
        Some(axes) => Some(three("inertia_kgm2", axes, INERTIA_AXES)?),
        None => file
            .get("inertia_kgm2")
            .map(|value| three_from_file("inertia_kgm2", value, INERTIA_AXES))
            .transpose()?,
    };
    let given_parts = parts(args, &file, number)?;
    let inertia = match (measured_inertia, given_parts) {
        (Some(kgm2), parts) => {
            // Parts beside a measured inertia go unused, but are checked so a slip in them
            // doesn't pass unseen.
            if let Some(parts) = parts {
                parts
                    .validate(mass_kg)
                    .map_err(|error| UsageError::UnusedParts(error.to_string()))?;
            }
            Inertia::Measured(kgm2)
        }
        (None, Some(parts)) => Inertia::Parts(parts),
        (None, None) => {
            return Err(UsageError::Unmeasured {
                field: "the inertia",
                how: INERTIA_HOW,
            });
        }
    };
    let yaw_torque = match number("yaw_torque_per_thrust_m", args.yaw_torque_per_thrust_m)? {
        Some(m) => YawTorque::PerThrustM(m),
        None => YawTorque::FromPropDiameter,
    };
    let inputs = AirframeInputs {
        mass_kg,
        diagonal_m,
        thrust,
        thrust_exponent: number("thrust_exponent", args.thrust_exponent)?.unwrap_or(2.0),
        motor_time_constant_s: required("motor_time_constant_s", args.motor_time_constant_s)?,
        prop_diameter_m: required("prop_diameter_m", args.prop_diameter_m)?,
        inertia,
        yaw_torque,
    };
    let defaults = InitialConfig::default();
    let loop_hz = number("loop_hz", args.loop_hz)?;
    if let Some(hz) = loop_hz
        && hz > MAX_LOOP_HZ
    {
        return Err(UsageError::LoopRate(hz));
    }
    let config = InitialConfig {
        dt_s: loop_hz.map_or(defaults.dt_s, |hz| 1.0 / hz),
        assumed_latency_s: number("assumed_latency_s", args.assumed_latency_s)?
            .unwrap_or(defaults.assumed_latency_s),
        gain_back_off: number("gain_back_off", args.gain_back_off)?
            .unwrap_or(defaults.gain_back_off),
        mixer: MixerConfig {
            thrust_factor: number("thrust_factor", args.thrust_factor)?
                .unwrap_or(defaults.mixer.thrust_factor),
            yaw_ratio: number("yaw_ratio", args.yaw_ratio)?.unwrap_or(defaults.mixer.yaw_ratio),
        },
        gyro_cutoff_hz: number("gyro_cutoff_hz", args.gyro_cutoff_hz)?,
        yaw_torque_per_diameter: number("yaw_torque_per_diameter", args.yaw_torque_per_diameter)?
            .unwrap_or(defaults.yaw_torque_per_diameter),
        least_yaw_torque_per_diameter: number(
            "least_yaw_torque_per_diameter",
            args.least_yaw_torque_per_diameter,
        )?
        .unwrap_or(defaults.least_yaw_torque_per_diameter),
        ..defaults
    };
    Ok((inputs, config))
}

/// The weighed parts from `args`'s flags and `file`, a flag over the file's value: `None` when
/// none is given, the first missing named when only some are.
fn parts(
    args: &Args,
    file: &Map<String, Value>,
    number: impl Fn(&'static str, Option<f32>) -> Result<Option<f32>, UsageError>,
) -> Result<Option<WeighedParts>, UsageError> {
    let battery_size_m = match &args.battery_size_m {
        Some(sides) => Some(three("battery_size_m", sides, BATTERY_SIDES)?),
        None => file
            .get("battery_size_m")
            .map(|value| three_from_file("battery_size_m", value, BATTERY_SIDES))
            .transpose()?,
    };
    let arm_end_mass_kg = number("arm_end_mass_kg", args.arm_end_mass_kg)?;
    let battery_mass_kg = number("battery_mass_kg", args.battery_mass_kg)?;
    let battery_offset_m = number("battery_offset_m", args.battery_offset_m)?;
    let given = [
        arm_end_mass_kg.is_some(),
        battery_mass_kg.is_some(),
        battery_size_m.is_some(),
        battery_offset_m.is_some(),
    ];
    match (
        arm_end_mass_kg,
        battery_mass_kg,
        battery_size_m,
        battery_offset_m,
    ) {
        (
            Some(arm_end_mass_kg),
            Some(battery_mass_kg),
            Some(battery_size_m),
            Some(battery_offset_m),
        ) => Ok(Some(WeighedParts {
            arm_end_mass_kg,
            battery_mass_kg,
            battery_size_m,
            battery_offset_m,
        })),
        _ if given.iter().any(|g| *g) => {
            let missing = PARTS_KEYS
                .iter()
                .zip(given)
                .find(|(_, given)| !given)
                .map(|(key, _)| *key)
                .unwrap_or_else(|| unreachable!("a part is missing when not all are given"));
            Err(UsageError::Missing(missing))
        }
        _ => Ok(None),
    }
}

/// `values` as a vector, `key` refused with `why` unless there are three.
fn three(key: &'static str, values: &[f32], why: &'static str) -> Result<Vec3, UsageError> {
    if values.len() != 3 {
        return Err(UsageError::Key {
            key: key.into(),
            why,
        });
    }
    Ok(Vec3::from_column_slice(values))
}

/// Why an inertia isn't one.
const INERTIA_AXES: &str = "must be three numbers: roll, pitch, yaw";

/// Why a battery size isn't one.
const BATTERY_SIDES: &str = "must be three numbers: length, width, height";

/// Every key an airframe file may hold.
const FILE_KEYS: [&str; 22] = [
    "description",
    "mass_kg",
    "diagonal_m",
    "max_thrust_n",
    "thrust_to_weight",
    "thrust_exponent",
    "motor_time_constant_s",
    "prop_diameter_m",
    "inertia_kgm2",
    "arm_end_mass_kg",
    "battery_mass_kg",
    "battery_size_m",
    "battery_offset_m",
    "yaw_torque_per_thrust_m",
    "loop_hz",
    "assumed_latency_s",
    "gain_back_off",
    "thrust_factor",
    "yaw_ratio",
    "gyro_cutoff_hz",
    "yaw_torque_per_diameter",
    "least_yaw_torque_per_diameter",
];

/// `path`'s JSON object, every key one the tool reads (a misspelled key must not read as
/// missing).
fn read_file(path: &Path) -> Result<Map<String, Value>, UsageError> {
    let file_error = |why: String| UsageError::File(path.display().to_string(), why);
    let text = fs::read_to_string(path).map_err(|e| file_error(e.to_string()))?;
    let Value::Object(map) = serde_json::from_str(&text).map_err(|e| file_error(e.to_string()))?
    else {
        return Err(file_error("not a JSON object".into()));
    };
    if let Some(key) = map.keys().find(|key| !FILE_KEYS.contains(&key.as_str())) {
        return Err(UsageError::Key {
            key: key.clone(),
            why: "isn't an input",
        });
    }
    Ok(map)
}

/// A file's three-number `key`, refused with `why` unless it is one.
fn three_from_file(
    key: &'static str,
    value: &Value,
    why: &'static str,
) -> Result<Vec3, UsageError> {
    let numbers: Option<Vec<f32>> = value
        .as_array()
        .filter(|numbers| numbers.len() == 3)
        .and_then(|numbers| {
            numbers
                .iter()
                .map(|v| v.as_f64().map(|v| v as f32))
                .collect()
        });
    numbers
        .map(|numbers| Vec3::from_column_slice(&numbers))
        .ok_or(UsageError::Key {
            key: key.into(),
            why,
        })
}

/// The estimate as an `airframes.rs` snippet.
fn rust(estimate: &InitialEstimate) -> String {
    let s = &estimate.stabilizer;
    let gains = |g: Gains| {
        format!(
            "Gains {{ p: {}, i: {}, d: {} }}",
            sig(g.p),
            sig(g.i),
            sig(g.d)
        )
    };
    let mut out = String::new();
    let _ = writeln!(
        out,
        "// initial_gains: hover_thrust {}",
        sig(estimate.hover_thrust)
    );
    let _ = writeln!(out, "let defaults = CopterStabilizerConfig::default();");
    let _ = writeln!(out, "CopterStabilizerConfig {{");
    let _ = writeln!(out, "    body_rate: BodyRateControllerConfig {{");
    let _ = writeln!(
        out,
        "        roll_gains: {},",
        gains(s.body_rate.roll_gains)
    );
    let _ = writeln!(
        out,
        "        pitch_gains: {},",
        gains(s.body_rate.pitch_gains)
    );
    let _ = writeln!(out, "        yaw_gains: {},", gains(s.body_rate.yaw_gains));
    let _ = writeln!(out, "        ..defaults.body_rate");
    let _ = writeln!(out, "    }},");
    let _ = writeln!(out, "    attitude: AttitudeControllerConfig {{");
    let _ = writeln!(out, "        roll_gains: {},", gains(s.attitude.roll_gains));
    let _ = writeln!(
        out,
        "        pitch_gains: {},",
        gains(s.attitude.pitch_gains)
    );
    let _ = writeln!(out, "        ..defaults.attitude");
    let _ = writeln!(out, "    }},");
    let _ = writeln!(out, "    yaw: YawControllerConfig {{");
    let _ = writeln!(out, "        gains: {},", gains(s.yaw.gains));
    let _ = writeln!(out, "        ..defaults.yaw");
    let _ = writeln!(out, "    }},");
    let _ = writeln!(
        out,
        "    thrust_curve_exponent: {},",
        sig(s.thrust_curve_exponent)
    );
    let _ = writeln!(out, "    gyro_cutoff_hz: {},", sig(s.gyro_cutoff_hz));
    let _ = writeln!(out, "    ..defaults");
    let _ = write!(out, "}}");
    out
}

/// Most decimals [`sig`] prints: four figures of a gain as small as 1e-6.
const MAX_DECIMALS: i32 = 9;

/// `value` to 4 significant figures, as a Rust `f32` literal (a decimal point always).
fn sig(value: f32) -> String {
    // Zero has no magnitude: it prints at the figures of a value near 1.
    let magnitude = if value == 0.0 {
        0
    } else {
        value.abs().log10().floor() as i32
    };
    let decimals = (3 - magnitude).clamp(1, MAX_DECIMALS) as usize;
    format!("{value:.decimals$}")
}

/// The [`PARAMS`] of `estimate`, by name, each the `f32` the board will hold.
fn params(estimate: &InitialEstimate) -> Map<String, Value> {
    let guidance = CopterGuidanceConfig {
        altitude: lapwing::controllers::AltitudeControllerConfig {
            hover_thrust: estimate.hover_thrust,
            ..CopterGuidanceConfig::default().altitude
        },
        ..CopterGuidanceConfig::default()
    };
    PARAMS
        .iter()
        .map(|&name| {
            let stabilizer = CopterStabilizerConfig::PARAMS
                .iter()
                .find(|param| param.name() == name)
                .map(|param| param.get(&estimate.stabilizer));
            let value = stabilizer.or_else(|| {
                CopterGuidanceConfig::PARAMS
                    .iter()
                    .find(|param| param.name() == name)
                    .map(|param| param.get(&guidance))
            });
            let value = value.unwrap_or_else(|| unreachable!("{name} is a param of either table"));
            (name.to_owned(), exact(value))
        })
        .collect()
}

/// `value` as the shortest decimal that reads back as it: the bridge rounds a body's number to
/// the nearest `f32`.
fn exact(value: f32) -> Value {
    format!("{value}")
        .parse::<f64>()
        .ok()
        .and_then(serde_json::Number::from_f64)
        .map_or(Value::Null, Value::Number)
}

fn gains_json(gains: Gains) -> Value {
    json!({ "p": exact(gains.p), "i": exact(gains.i), "d": exact(gains.d) })
}

fn vec_json(v: Vec3) -> Value {
    json!([exact(v.x), exact(v.y), exact(v.z)])
}

/// The whole estimate as one JSON object.
fn full_json(inputs: &AirframeInputs, config: &InitialConfig, estimate: &InitialEstimate) -> Value {
    let (max_thrust_n, thrust_to_weight) = match inputs.thrust {
        MaxThrust::PerMotorN(n) => (exact(n), Value::Null),
        MaxThrust::ThrustToWeight(ratio) => (Value::Null, exact(ratio)),
    };
    let steps = &estimate.steps;
    let s = &estimate.stabilizer;
    let (inertia_kgm2, parts) = match inputs.inertia {
        Inertia::Measured(kgm2) => (vec_json(kgm2), Value::Null),
        Inertia::Parts(parts) => (
            Value::Null,
            json!({
                "arm_end_mass_kg": exact(parts.arm_end_mass_kg),
                "battery_mass_kg": exact(parts.battery_mass_kg),
                "battery_size_m": vec_json(parts.battery_size_m),
                "battery_offset_m": exact(parts.battery_offset_m),
            }),
        ),
    };
    let yaw_torque_per_thrust_m = match inputs.yaw_torque {
        YawTorque::PerThrustM(m) => exact(m),
        YawTorque::FromPropDiameter => Value::Null,
    };
    json!({
        "inputs": {
            "mass_kg": exact(inputs.mass_kg),
            "diagonal_m": exact(inputs.diagonal_m),
            "max_thrust_n": max_thrust_n,
            "thrust_to_weight": thrust_to_weight,
            "thrust_exponent": exact(inputs.thrust_exponent),
            "motor_time_constant_s": exact(inputs.motor_time_constant_s),
            "prop_diameter_m": exact(inputs.prop_diameter_m),
            "inertia_kgm2": inertia_kgm2,
            "parts": parts,
            "yaw_torque_per_thrust_m": yaw_torque_per_thrust_m,
        },
        "sources": {
            "inertia": inertia_source(inputs),
            "yaw_torque": yaw_torque_source(inputs),
        },
        "config": {
            "dt_s": exact(config.dt_s),
            "assumed_latency_s": exact(config.assumed_latency_s),
            "gain_back_off": exact(config.gain_back_off),
            "thrust_factor": exact(config.mixer.thrust_factor),
            "yaw_ratio": exact(config.mixer.yaw_ratio),
            "large_lag_s": exact(config.large_lag_s),
            "gyro_cutoff_hz": config.gyro_cutoff_hz.map_or(Value::Null, exact),
            "yaw_torque_per_diameter": exact(config.yaw_torque_per_diameter),
            "least_yaw_torque_per_diameter": exact(config.least_yaw_torque_per_diameter),
        },
        "steps": {
            "max_thrust_n": exact(steps.max_thrust_n),
            "thrust_to_weight": exact(steps.thrust_to_weight),
            "hover_command": exact(steps.hover_command),
            "moment_arm_m": exact(steps.moment_arm_m),
            "inertia_kgm2": vec_json(steps.inertia_kgm2),
            "yaw_torque_per_thrust_m": exact(steps.yaw_torque_per_thrust_m),
            "thrust_per_moment_n": exact(steps.thrust_per_moment_n),
            "accel_radps2": vec_json(steps.accel_radps2),
            "heading_yaw_accel_radps2": exact(steps.heading_yaw_accel_radps2),
            "delay_ticks": steps.delay_ticks,
            "large": steps.large,
            "designed_rate": {
                "roll": gains_json(steps.designed_rate[0]),
                "pitch": gains_json(steps.designed_rate[1]),
                "yaw": gains_json(steps.designed_rate[2]),
            },
        },
        "gains": {
            "roll_rate": gains_json(s.body_rate.roll_gains),
            "pitch_rate": gains_json(s.body_rate.pitch_gains),
            "yaw_rate": gains_json(s.body_rate.yaw_gains),
            "roll": gains_json(s.attitude.roll_gains),
            "pitch": gains_json(s.attitude.pitch_gains),
            "heading": gains_json(s.yaw.gains),
            "thrust_curve_exponent": exact(s.thrust_curve_exponent),
            "gyro_cutoff_hz": exact(s.gyro_cutoff_hz),
        },
        "hover_thrust": exact(estimate.hover_thrust),
        "params": Value::Object(params(estimate)),
    })
}

/// Where `inputs`' inertia comes from: `measured` or `parts`.
fn inertia_source(inputs: &AirframeInputs) -> &'static str {
    match inputs.inertia {
        Inertia::Measured(_) => "measured",
        Inertia::Parts(_) => "parts",
    }
}

/// Where `inputs`' yaw torque comes from: `measured` or `prop_diameter`.
fn yaw_torque_source(inputs: &AirframeInputs) -> &'static str {
    match inputs.yaw_torque {
        YawTorque::PerThrustM(_) => "measured",
        YawTorque::FromPropDiameter => "prop_diameter",
    }
}

/// Each gain with the steps behind it, one line each.
fn explain(inputs: &AirframeInputs, config: &InitialConfig, estimate: &InitialEstimate) -> String {
    let steps = &estimate.steps;
    let s = &estimate.stabilizer;
    let n = inputs.thrust_exponent;
    let tf = config.mixer.thrust_factor;
    let shaping = COPTER_LOOP_SHAPING;
    let mut out = String::new();
    let mut line = |text: String| {
        out.push_str(&text);
        out.push('\n');
    };
    line(format!(
        "thrust: {:.3} N a motor, thrust-to-weight {:.3}; hover command (1 / {:.3})^(1/{n}) = {:.3}",
        steps.max_thrust_n, steps.thrust_to_weight, steps.thrust_to_weight, steps.hover_command
    ));
    line(format!(
        "hover thrust: (hover command / thrust factor {tf})^{n} = {:.4} (thrust curve exponent 1/{n} = {:.4})",
        estimate.hover_thrust, s.thrust_curve_exponent
    ));
    line(format!(
        "moment: a unit of moment moves each motor {n} x {:.3} N x {:.3}^{} x (1 - {tf}) = {:.4} N",
        steps.max_thrust_n,
        steps.hover_command,
        n - 1.0,
        steps.thrust_per_moment_n
    ));
    let inertia_from = match inputs.inertia {
        Inertia::Measured(_) => "measured".to_owned(),
        Inertia::Parts(p) => format!(
            "from the parts: 4 arm ends of {} kg at the motors, a {} kg battery {:.3} x {:.3} x {:.3} m, {} m off the arms",
            p.arm_end_mass_kg,
            p.battery_mass_kg,
            p.battery_size_m.x,
            p.battery_size_m.y,
            p.battery_size_m.z,
            p.battery_offset_m
        ),
    };
    line(format!(
        "inertia: roll {:.5}, pitch {:.5}, yaw {:.5} kg*m^2 ({inertia_from}); arm {:.4} m from roll and pitch",
        steps.inertia_kgm2.x, steps.inertia_kgm2.y, steps.inertia_kgm2.z, steps.moment_arm_m
    ));
    line(match inputs.yaw_torque {
        YawTorque::PerThrustM(m) => format!("yaw torque per thrust: {m:.4} m (measured)"),
        YawTorque::FromPropDiameter => format!(
            "yaw torque per thrust: {} x {:.4} m prop = {:.4} m (from the prop diameter)",
            config.yaw_torque_per_diameter, inputs.prop_diameter_m, steps.yaw_torque_per_thrust_m
        ),
    });
    line(format!(
        "acceleration per unit moment: roll 4 x {:.4} m x {:.4} N / {:.5} = {:.2} rad/s^2, pitch {:.2}",
        steps.moment_arm_m,
        steps.thrust_per_moment_n,
        steps.inertia_kgm2.x,
        steps.accel_radps2.x,
        steps.accel_radps2.y
    ));
    line(format!(
        "  yaw: 4 x {:.4} m torque per thrust x {:.4} N x yaw ratio {} / {:.5} = {:.2} rad/s^2",
        steps.yaw_torque_per_thrust_m,
        steps.thrust_per_moment_n,
        config.mixer.yaw_ratio,
        steps.inertia_kgm2.z,
        steps.accel_radps2.z
    ));
    line(format!(
        "model: each axis integrates its moment through the {:.3} s motor lag, {} ticks of delay (1 + {:.1} ms assumed, rounded up, at {:.1} ms a tick); gyro low-pass {} Hz{}",
        inputs.motor_time_constant_s,
        steps.delay_ticks,
        config.assumed_latency_s * 1000.0,
        config.dt_s * 1000.0,
        s.gyro_cutoff_hz,
        if config.gyro_cutoff_hz.is_some() {
            " (given)"
        } else {
            " (from the prop size)"
        }
    ));
    let large = if steps.large {
        format!(
            "large copter (lag at or past {} s): no rate D or I, no angle D",
            config.large_lag_s
        )
    } else {
        format!(
            "roll and pitch: D cancels the motor lag up to {} s (D/P = the lag, at most that), I = {RATE_I_PER_P} x P; yaw: no D, I = {YAW_RATE_I_PER_P} x P",
            shaping.max_cancelled_lag_s
        )
    };
    let rate = |axis: &str, designed: Gains, flown: Gains| {
        format!(
            "{axis} rate: P {:.4}, D {:.5} at the {}° phase margin; x back-off {} = P {:.4}, I {:.4}, D {:.5}",
            designed.p,
            designed.d,
            shaping.rate_margin_deg,
            config.gain_back_off,
            flown.p,
            flown.i,
            flown.d
        )
    };
    line(format!("design: {large}"));
    line(rate("roll", steps.designed_rate[0], s.body_rate.roll_gains));
    line(rate(
        "pitch",
        steps.designed_rate[1],
        s.body_rate.pitch_gains,
    ));
    line(rate("yaw", steps.designed_rate[2], s.body_rate.yaw_gains));
    let angle = |axis: &str, p: f32| {
        format!(
            "{axis} angle: P {p:.3}, the largest in [{}, {}] keeping the {}° margin around the rate loop, x {}",
            shaping.angle_p_min,
            shaping.angle_p_max,
            shaping.angle_margin_deg,
            shaping.angle_back_off
        )
    };
    line(angle("roll", s.attitude.roll_gains.p));
    line(angle("pitch", s.attitude.pitch_gains.p));
    line(angle("heading", s.yaw.gains.p));
    if let YawTorque::FromPropDiameter = inputs.yaw_torque {
        line(format!(
            "  heading: designed on the weakest yaw the prop fit allows, {:.2} rad/s^2 (x {} / {})",
            steps.heading_yaw_accel_radps2,
            config.least_yaw_torque_per_diameter,
            config.yaw_torque_per_diameter
        ));
    }
    out
}
