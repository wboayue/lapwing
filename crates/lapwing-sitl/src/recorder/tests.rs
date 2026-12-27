use std::io::{self, Write};
use std::time::Duration;

use assert2::check;
use lapwing::nalgebra::{Matrix2, UnitQuaternion};
use lapwing::testing::RecordedTick;
use lapwing::{
    ActuatorCommand, AttitudeCommand, AttitudeSetpoint, BlendSetpoint, BodyRateSetpoint, Command,
    ControlInput, ControlOutput, CruiseOutput, FailsafeState, FlightMode, FlightModeReport,
    ModeRefusal, PlaneSetpoint, RateCommand, RateSetpoint, Saturation, Setpoint,
    TelemetryPublisher, Vec2, Vec3, VehicleState, WaypointCommand, WindEstimate,
};

use super::{
    Columns, CopterColumns, CsvRecorder, LOOP_HEADER, QuadPlaneColumns, SimTimeColumns,
    TailsitterColumns,
};

/// A level, armed tick with `setpoint` and `input`.
fn tick(setpoint: Setpoint, input: ControlInput) -> RecordedTick {
    RecordedTick {
        tick: 0,
        time: Duration::ZERO,
        dt: Duration::from_millis(4),
        elapsed: Duration::from_millis(4),
        armed: true,
        command: Command::new(true, input),
        setpoint,
        state: VehicleState {
            angular_velocity_radps: Vec3::new(0.1, -0.2, 0.3),
            position_m: Vec3::new(0.0, 0.0, 5.0),
            ..Default::default()
        },
        control: ControlOutput::new(0.5, Vec3::new(0.01, 0.02, 0.03)),
        actuators: ActuatorCommand::default(),
        saturation: Saturation::default(),
        failsafe: None,
        flight_mode: FlightModeReport::default(),
        wind: None,
        landed: None,
        estimator_health: None,
        crashed: false,
    }
}

fn attitude_setpoint() -> Setpoint {
    Setpoint::Attitude(AttitudeSetpoint {
        roll_rad: 0.25,
        pitch_rad: -0.125,
        heading_rad: 1.5,
        thrust: 0.5,
        transition: false,
        idle: false,
        lifting_off: false,
    })
}

fn attitude_sticks(yaw: f32) -> ControlInput {
    ControlInput::Attitude(AttitudeCommand {
        throttle: 0.6,
        yaw,
        ..Default::default()
    })
}

/// The CSV `columns` writes for `ticks`, as lines of fields.
fn recorded<C: Columns>(columns: C, ticks: &[RecordedTick]) -> Vec<Vec<String>> {
    let mut recorder = CsvRecorder::new(Some(Vec::new()), columns).expect("header written");
    for tick in ticks {
        recorder.publish(&tick.as_record());
    }
    let csv = String::from_utf8(recorder.into_writer().expect("a writer")).expect("UTF-8");
    csv.lines()
        .map(|line| line.split(',').map(str::to_owned).collect())
        .collect()
}

/// `row`'s field named `name` in `header`.
fn field<'a>(header: &[String], row: &'a [String], name: &str) -> &'a str {
    let index = header
        .iter()
        .position(|h| h == name)
        .unwrap_or_else(|| panic!("no column {name}"));
    &row[index]
}

fn setpoints() -> [Setpoint; 5] {
    [
        attitude_setpoint(),
        Setpoint::Rate(RateSetpoint::default()),
        Setpoint::BodyRate(BodyRateSetpoint::default()),
        Setpoint::Plane(PlaneSetpoint::default()),
        Setpoint::PlaneRate(BodyRateSetpoint::default()),
    ]
}

fn inputs() -> [ControlInput; 3] {
    [
        attitude_sticks(0.0),
        ControlInput::Rate(RateCommand::default()),
        ControlInput::Waypoint(WaypointCommand::default()),
    ]
}

/// Every setpoint and input under `columns`: a header starting `wall_s`, then one row per tick
/// with a field per name.
fn check_shape<C: Columns>(columns: C) {
    let ticks: Vec<_> = setpoints()
        .into_iter()
        .flat_map(|s| inputs().map(|i| tick(s, i)))
        .collect();
    let lines = recorded(columns, &ticks);
    check!(lines[0].join(",") == format!("wall_s,{LOOP_HEADER},{}", C::HEADER));
    check!(lines.len() == ticks.len() + 1);
    for row in &lines[1..] {
        check!(row.len() == lines[0].len());
        check!(row[0].parse::<f32>().is_ok_and(|s| s >= 0.0));
    }
}

#[test]
fn copter_rows_match_the_header() {
    check_shape(CopterColumns);
}

#[test]
fn tailsitter_rows_match_the_header() {
    check_shape(TailsitterColumns {
        view: UnitQuaternion::identity(),
    });
}

#[test]
fn quadplane_rows_match_the_header() {
    check_shape(QuadPlaneColumns);
}

/// The loop fields' names, in [`LOOP_HEADER`]'s order.
const LOOP_FIELDS: [&str; 9] = [
    "elapsed_s",
    "failsafe",
    "sat_tilt",
    "sat_thrust",
    "sat_moment_x",
    "sat_moment_y",
    "sat_moment_z",
    "sat_mixer_thrust",
    "sat_mixer_moments",
];

/// `columns`' loop fields for one tick.
fn loop_fields<C: Columns>(columns: C, tick: RecordedTick) -> [String; 9] {
    let lines = recorded(columns, &[tick]);
    LOOP_FIELDS.map(|name| field(&lines[0], &lines[1], name).to_owned())
}

/// A tick that overran (7 ms against a nominal 4 ms), flown by a failsafe's fallback, with the
/// pitch rate loop saturated.
fn overrun_fallback_tick() -> RecordedTick {
    let mut tick = tick(attitude_setpoint(), attitude_sticks(0.0));
    tick.elapsed = Duration::from_millis(7);
    tick.failsafe = Some(FailsafeState::Fallback);
    tick.saturation.moments[1] = true;
    tick
}

#[test]
fn every_column_set_records_the_measured_tick_failsafe_and_saturation() {
    let expected = ["0.00700", "1", "0", "0", "0", "1", "0", "0", "0"].map(str::to_owned);
    let tailsitter = TailsitterColumns {
        view: UnitQuaternion::identity(),
    };
    check!(loop_fields(CopterColumns, overrun_fallback_tick()) == expected);
    check!(loop_fields(tailsitter, overrun_fallback_tick()) == expected);
    check!(loop_fields(QuadPlaneColumns, overrun_fallback_tick()) == expected);
}

#[test]
fn encodes_each_failsafe_state() {
    // (failsafe, expected `failsafe`)
    let cases = [
        (None, "NaN"),
        (Some(FailsafeState::Primary), "0"),
        (Some(FailsafeState::Fallback), "1"),
        (Some(FailsafeState::AwaitingSticks), "2"),
    ];
    for (failsafe, expected) in cases {
        let mut tick = tick(attitude_setpoint(), attitude_sticks(0.0));
        tick.failsafe = failsafe;
        check!(
            loop_fields(CopterColumns, tick)[1] == expected,
            "{failsafe:?}"
        );
    }
}

/// A saturation flag set alone, and the column recording it.
type FlagCase = (fn(&mut Saturation), &'static str);

#[test]
fn records_each_saturation_flag_in_its_own_column() {
    let cases: [FlagCase; 7] = [
        (|s| s.tilt = true, "sat_tilt"),
        (|s| s.thrust = true, "sat_thrust"),
        (|s| s.moments[0] = true, "sat_moment_x"),
        (|s| s.moments[1] = true, "sat_moment_y"),
        (|s| s.moments[2] = true, "sat_moment_z"),
        (|s| s.mixer_thrust = true, "sat_mixer_thrust"),
        (|s| s.mixer_moments = true, "sat_mixer_moments"),
    ];
    for (set, column) in cases {
        let mut tick = tick(attitude_setpoint(), attitude_sticks(0.0));
        set(&mut tick.saturation);
        let fields = loop_fields(CopterColumns, tick);
        for (name, value) in LOOP_FIELDS.iter().zip(&fields).skip(2) {
            let expected = if *name == column { "1" } else { "0" };
            check!(value == expected, "{column} set: {name}");
        }
    }
}

#[test]
fn copter_columns_carry_the_attitude_setpoint_and_sticks() {
    // (scenario, setpoint, input, expected (sp_roll, sp_pitch, sp_heading, stick_yaw,
    // stick_throttle))
    let cases = [
        (
            "attitude sticks",
            attitude_setpoint(),
            attitude_sticks(-0.5),
            ["0.2500", "-0.1250", "1.5000", "-0.5000", "0.6000"],
        ),
        (
            "rate sticks",
            Setpoint::Rate(RateSetpoint::default()),
            ControlInput::Rate(RateCommand {
                yaw_rate: 0.75,
                ..Default::default()
            }),
            ["NaN", "NaN", "NaN", "0.7500", "0.0000"],
        ),
        (
            "altitude hold: the climb stick as the throttle",
            attitude_setpoint(),
            ControlInput::AltitudeHold(lapwing::AltitudeHoldCommand {
                climb: -0.25,
                yaw: 0.5,
                ..Default::default()
            }),
            ["0.2500", "-0.1250", "1.5000", "0.5000", "-0.2500"],
        ),
        (
            "a waypoint",
            attitude_setpoint(),
            ControlInput::Waypoint(WaypointCommand::default()),
            ["0.2500", "-0.1250", "1.5000", "NaN", "NaN"],
        ),
    ];
    for (scenario, setpoint, input, expected) in cases {
        let lines = recorded(CopterColumns, &[tick(setpoint, input)]);
        let (header, row) = (&lines[0], &lines[1]);
        let names = [
            "sp_roll",
            "sp_pitch",
            "sp_heading",
            "stick_yaw",
            "stick_throttle",
        ];
        let got = names.map(|name| field(header, row, name));
        check!(got == expected, "{scenario}");
        check!(field(header, row, "armed") == "1", "{scenario}");
        check!(field(header, row, "yaw_rate") == "0.3000", "{scenario}");
        check!(field(header, row, "moment_z") == "0.0300", "{scenario}");
        check!(field(header, row, "altitude") == "5.000", "{scenario}");
    }
}

#[test]
fn copter_columns_record_the_flight_mode() {
    // (flight mode, expected `mode`)
    let cases = [
        (FlightMode::Copter, "0"),
        (FlightMode::Plane, "1"),
        (FlightMode::ToPlane, "2"),
        (FlightMode::ToCopter, "3"),
    ];
    for (mode, expected) in cases {
        let mut tick = tick(attitude_setpoint(), attitude_sticks(0.0));
        tick.flight_mode.mode = mode;
        let lines = recorded(CopterColumns, &[tick]);
        check!(field(&lines[0], &lines[1], "mode") == expected, "{mode:?}");
    }
}

#[test]
fn tailsitter_columns_name_the_setpoint_and_mode() {
    let body_rate = BodyRateSetpoint {
        roll_radps: 1.0,
        pitch_radps: 2.0,
        yaw_radps: 3.0,
        thrust: 0.5,
        idle: false,
    };
    // (setpoint, flight mode, expected (sp_kind, sp_roll, sp_p, mode))
    let cases = [
        (
            attitude_setpoint(),
            FlightMode::Copter,
            ["attitude", "0.2500", "NaN", "0"],
        ),
        (
            Setpoint::Plane(PlaneSetpoint {
                roll_rad: 0.5,
                ..Default::default()
            }),
            FlightMode::Plane,
            ["plane", "0.5000", "NaN", "1"],
        ),
        (
            Setpoint::BodyRate(body_rate),
            FlightMode::ToPlane,
            ["body_rate", "NaN", "1.0000", "2"],
        ),
        (
            Setpoint::PlaneRate(body_rate),
            FlightMode::ToCopter,
            ["plane_rate", "NaN", "1.0000", "3"],
        ),
        (
            Setpoint::Rate(RateSetpoint::default()),
            FlightMode::Copter,
            ["rate", "NaN", "NaN", "0"],
        ),
        (
            Setpoint::Blend(BlendSetpoint {
                hover: AttitudeSetpoint {
                    roll_rad: 0.25,
                    ..Default::default()
                },
                ..Default::default()
            }),
            FlightMode::ToPlane,
            ["blend", "0.2500", "NaN", "2"],
        ),
    ];
    let columns = TailsitterColumns {
        view: UnitQuaternion::identity(),
    };
    for (setpoint, mode, expected) in cases {
        let mut tick = tick(setpoint, attitude_sticks(0.0));
        tick.flight_mode.mode = mode;
        let lines = recorded(columns, &[tick]);
        let (header, row) = (&lines[0], &lines[1]);
        let got = ["sp_kind", "sp_roll", "sp_p", "mode"].map(|name| field(header, row, name));
        check!(got == expected, "{setpoint:?}");
    }
}

#[test]
fn tailsitter_columns_flag_a_refused_regime() {
    let columns = TailsitterColumns {
        view: UnitQuaternion::identity(),
    };
    // (refusal, expected `refused`)
    let cases = [(None, "0"), (Some(ModeRefusal::OnGround), "1")];
    for (refusal, expected) in cases {
        let mut tick = tick(attitude_setpoint(), attitude_sticks(0.0));
        tick.flight_mode.refusal = refusal;
        let lines = recorded(columns, &[tick]);
        check!(
            field(&lines[0], &lines[1], "refused") == expected,
            "{refusal:?}"
        );
    }
}

/// `north_m`, `east_m`, `vel_north_mps`, and `vel_east_mps` of one tick recorded with `columns`.
fn horizontal<C: Columns>(columns: C) -> [String; 4] {
    let mut tick = tick(attitude_setpoint(), attitude_sticks(0.0));
    tick.state.position_m = Vec3::new(12.5, -3.25, 5.0);
    tick.state.velocity_mps = Vec3::new(1.5, -0.75, 0.5);
    let lines = recorded(columns, &[tick]);
    ["north_m", "east_m", "vel_north_mps", "vel_east_mps"]
        .map(|name| field(&lines[0], &lines[1], name).to_owned())
}

#[test]
fn every_column_set_records_horizontal_position_and_velocity() {
    let expected = ["12.500", "-3.250", "1.500", "-0.750"].map(str::to_owned);
    check!(horizontal(CopterColumns) == expected);
    let tailsitter = TailsitterColumns {
        view: UnitQuaternion::identity(),
    };
    check!(horizontal(tailsitter) == expected);
    check!(horizontal(QuadPlaneColumns) == expected);
}

/// `columns`' `armed` field for a tick whose commander asked for `arm` and whose loop ran
/// `armed`.
fn armed_field<C: Columns>(columns: C, arm: bool, armed: bool) -> String {
    let mut tick = tick(attitude_setpoint(), attitude_sticks(0.0));
    tick.command.arm = arm;
    tick.armed = armed;
    let lines = recorded(columns, &[tick]);
    field(&lines[0], &lines[1], "armed").to_owned()
}

#[test]
fn every_column_set_records_the_loops_armed_state_not_the_commanded_arm() {
    let tailsitter = TailsitterColumns {
        view: UnitQuaternion::identity(),
    };
    // (commanded arm, loop armed, expected field)
    for (arm, armed, expected) in [(true, false, "0"), (false, true, "1")] {
        check!(
            armed_field(CopterColumns, arm, armed) == expected,
            "{arm} {armed}"
        );
        check!(
            armed_field(tailsitter, arm, armed) == expected,
            "{arm} {armed}"
        );
        check!(
            armed_field(QuadPlaneColumns, arm, armed) == expected,
            "{arm} {armed}"
        );
    }
}

/// `columns`' wind fields for a tick with `wind`.
fn wind_fields<C: Columns>(columns: C, wind: Option<WindEstimate>) -> [String; 4] {
    let mut tick = tick(attitude_setpoint(), attitude_sticks(0.0));
    tick.wind = wind;
    let lines = recorded(columns, &[tick]);
    [
        "wind_north_mps",
        "wind_east_mps",
        "wind_sd_north_mps",
        "wind_sd_east_mps",
    ]
    .map(|name| field(&lines[0], &lines[1], name).to_owned())
}

/// Every set records the wind estimate and its standard deviations, NaN without one.
#[test]
fn every_column_set_records_the_wind_estimate() {
    let wind = WindEstimate {
        velocity_mps: Vec2::new(1.5, -2.25),
        covariance_m2ps2: Matrix2::new(0.25, 0.0, 0.0, 4.0),
    };
    let expected = ["1.500", "-2.250", "0.500", "2.000"].map(str::to_owned);
    let none = ["NaN"; 4].map(str::to_owned);
    let tailsitter = TailsitterColumns {
        view: UnitQuaternion::identity(),
    };
    check!(wind_fields(CopterColumns, Some(wind)) == expected);
    check!(wind_fields(tailsitter, Some(wind)) == expected);
    check!(wind_fields(QuadPlaneColumns, Some(wind)) == expected);
    check!(wind_fields(CopterColumns, None) == none);
}

/// The quadplane set records both sides: the lift rotors, the pusher, and the surfaces, the
/// cruise output (NaN without one), a blend's lift share (NaN for other setpoints), and the
/// setpoint and mode as the tailsitter set does.
#[test]
fn quadplane_columns_carry_lift_and_cruise() {
    let blend = Setpoint::Blend(BlendSetpoint {
        hover: AttitudeSetpoint {
            roll_rad: 0.25,
            ..Default::default()
        },
        lift_share: 0.75,
        ..Default::default()
    });
    let mut actuators = ActuatorCommand::default();
    actuators.motors[..5].copy_from_slice(&[0.5, 0.25, 0.125, 0.75, 0.375]);
    actuators.servos[..3].copy_from_slice(&[0.5, -0.25, 1.0]);
    let names = [
        "mode",
        "sp_kind",
        "sp_roll",
        "lift_share",
        "cruise_thrust",
        "cruise_moment_y",
        "motor_0",
        "motor_3",
        "pusher",
        "servo_0",
        "servo_2",
    ];
    // (scenario, setpoint, mode, cruise, expected fields in `names` order)
    let cases = [
        (
            "transition: blend with cruise",
            blend,
            FlightMode::ToPlane,
            Some(CruiseOutput {
                thrust: 0.625,
                moments: Vec3::new(0.0, -0.5, 0.0),
            }),
            [
                "2", "blend", "0.2500", "0.7500", "0.6250", "-0.5000", "0.5000", "0.7500",
                "0.3750", "0.5000", "1.0000",
            ],
        ),
        (
            "copter: no cruise output",
            attitude_setpoint(),
            FlightMode::Copter,
            None,
            [
                "0", "attitude", "0.2500", "NaN", "NaN", "NaN", "0.5000", "0.7500", "0.3750",
                "0.5000", "1.0000",
            ],
        ),
    ];
    for (scenario, setpoint, mode, cruise, expected) in cases {
        let mut tick = tick(setpoint, attitude_sticks(0.0));
        tick.flight_mode.mode = mode;
        tick.control.cruise = cruise;
        tick.actuators = actuators;
        let lines = recorded(QuadPlaneColumns, &[tick]);
        let got = names.map(|name| field(&lines[0], &lines[1], name));
        check!(got == expected, "{scenario}");
    }
}

/// The simulator-time set follows the set it wraps with `sim_time_s`, read for each row: the
/// wrapped set's fields stay where they were.
#[test]
fn sim_time_columns_follow_the_wrapped_set_with_each_rows_simulator_time() {
    let mut sim_times_s = [100.0, 100.0045, 100.0091].into_iter();
    let columns = SimTimeColumns::new(QuadPlaneColumns, move || {
        sim_times_s.next().unwrap_or(f32::NAN)
    });
    let ticks = vec![tick(attitude_setpoint(), attitude_sticks(0.0)); 3];
    let lines = recorded(columns, &ticks);
    let plain = recorded(QuadPlaneColumns, &ticks);

    let width = plain[0].len();
    check!(lines[0][..width] == plain[0][..]);
    check!(lines[0][width..] == ["sim_time_s"]);
    let sim_time_s: Vec<&str> = lines[1..]
        .iter()
        .map(|row| field(&lines[0], row, "sim_time_s"))
        .collect();
    check!(sim_time_s == ["100.0000", "100.0045", "100.0091"]);
    for (row, plain_row) in lines[1..].iter().zip(&plain[1..]) {
        check!(row.len() == width + 1);
        // `wall_s` differs between the two recordings; the set's fields don't.
        check!(row[1..width] == plain_row[1..]);
    }
}

#[test]
fn records_nothing_without_a_writer() {
    let mut recorder =
        CsvRecorder::<_, Vec<u8>>::new(None, CopterColumns).expect("no header to write");
    recorder.publish(&tick(attitude_setpoint(), attitude_sticks(0.0)).as_record());
    check!(recorder.into_writer().is_none());
}

#[test]
fn records_nothing_without_a_path() {
    let recorder = CsvRecorder::create(None::<&str>, CopterColumns).expect("no file to create");
    check!(recorder.into_writer().is_none());
}

#[test]
fn creates_the_file_with_its_header() {
    let path = std::env::temp_dir().join(format!("csv-recorder-{}.csv", std::process::id()));
    let mut recorder = CsvRecorder::create(Some(&path), CopterColumns).expect("file created");
    recorder.publish(&tick(attitude_setpoint(), attitude_sticks(0.0)).as_record());
    drop(recorder);
    let csv = std::fs::read_to_string(&path).expect("file readable");
    std::fs::remove_file(&path).expect("file removed");
    check!(csv.lines().count() == 2);
    check!(csv.starts_with("wall_s,elapsed_s,failsafe,"));
}

#[test]
fn fails_to_create_in_a_missing_directory() {
    let path = std::env::temp_dir().join("no-such-dir-csv-recorder/flight.csv");
    check!(CsvRecorder::create(Some(&path), CopterColumns).is_err());
}

/// A writer that accepts `budget` bytes, then fails every write.
struct FailingWriter {
    budget: usize,
    written: Vec<u8>,
}

impl Write for FailingWriter {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        if self.budget == 0 {
            return Err(io::Error::other("disk full"));
        }
        let n = buf.len().min(self.budget);
        self.budget -= n;
        self.written.extend_from_slice(&buf[..n]);
        Ok(n)
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

#[test]
fn a_failed_header_write_is_an_error() {
    let writer = FailingWriter {
        budget: 0,
        written: Vec::new(),
    };
    check!(CsvRecorder::new(Some(writer), CopterColumns).is_err());
}

#[test]
fn a_failed_row_write_is_ignored() {
    let header_len = "wall_s,".len() + LOOP_HEADER.len() + 1 + CopterColumns::HEADER.len() + 1;
    let writer = FailingWriter {
        budget: header_len,
        written: Vec::new(),
    };
    let mut recorder = CsvRecorder::new(Some(writer), CopterColumns).expect("header fits");
    let tick = tick(attitude_setpoint(), attitude_sticks(0.0));
    // Each publish fails to write; neither panics.
    recorder.publish(&tick.as_record());
    recorder.publish(&tick.as_record());
    let writer = recorder.into_writer().expect("a writer");
    check!(writer.written.len() == header_len);
}

/// On loop time, `wall_s` is each record's time since the first tick, not the host clock's, so
/// records replayed later keep their flight's timing.
#[test]
fn on_loop_time_writes_each_records_time() {
    let mut recorder =
        CsvRecorder::on_loop_time(Some(Vec::new()), CopterColumns).expect("header written");
    for time_ms in [0, 4, 1_234_567] {
        let tick = RecordedTick {
            time: Duration::from_millis(time_ms),
            ..tick(
                Setpoint::Attitude(AttitudeSetpoint::default()),
                ControlInput::default(),
            )
        };
        recorder.publish(&tick.as_record());
    }

    let csv = String::from_utf8(recorder.into_writer().expect("a writer")).expect("UTF-8");
    let times: Vec<&str> = csv
        .lines()
        .skip(1)
        .map(|row| row.split(',').next().expect("a time"))
        .collect();
    check!(times == ["0.0000", "0.0040", "1234.5670"]);
}

/// Every column set records the nominal period beside the measured one, and a copter's rows
/// carry its body-rate setpoint and all eight motor slots.
#[test]
fn records_the_nominal_period_and_a_copters_rate_setpoint_and_motors() {
    let mut tick = tick(
        Setpoint::BodyRate(BodyRateSetpoint {
            roll_radps: 0.5,
            pitch_radps: -0.25,
            yaw_radps: 0.125,
            thrust: 0.4,
            idle: false,
        }),
        attitude_sticks(0.0),
    );
    tick.actuators.motors = [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8];
    let lines = recorded(CopterColumns, &[tick.clone()]);
    let copter = |name: &str| field(&lines[0], &lines[1], name).to_owned();
    check!(copter("dt_s") == "0.00400");
    check!([copter("sp_p"), copter("sp_q"), copter("sp_r")] == ["0.5000", "-0.2500", "0.1250"]);
    let motors: Vec<String> = (0..8).map(|i| copter(&format!("motor_{i}"))).collect();
    check!(
        motors
            == [
                "0.1000", "0.2000", "0.3000", "0.4000", "0.5000", "0.6000", "0.7000", "0.8000"
            ]
    );

    let lines = recorded(QuadPlaneColumns, &[tick]);
    check!(field(&lines[0], &lines[1], "dt_s") == "0.00400");
}

/// The `crashed` column reads 1 on a tick the crash check disarmed, 0 otherwise, in every column
/// set (#986).
#[test]
fn records_a_crash_disarm() {
    let tailsitter = TailsitterColumns {
        view: UnitQuaternion::identity(),
    };
    for crashed in [false, true] {
        let tick = RecordedTick {
            crashed,
            ..tick(attitude_setpoint(), attitude_sticks(0.0))
        };
        let expected = if crashed { "1" } else { "0" };
        for lines in [
            recorded(CopterColumns, std::slice::from_ref(&tick)),
            recorded(tailsitter, std::slice::from_ref(&tick)),
            recorded(QuadPlaneColumns, std::slice::from_ref(&tick)),
        ] {
            check!(
                field(&lines[0], &lines[1], "crashed") == expected,
                "{crashed}"
            );
        }
    }
}

/// The `landed` column reads guidance's ground reading (1 landed, 0 airborne, NaN without one),
/// and `lifting_off` 1 on a setpoint marked lifting off, in every column set (#985).
#[test]
fn records_the_ground_reading_and_the_liftoff_hold() {
    let tailsitter = TailsitterColumns {
        view: UnitQuaternion::identity(),
    };
    let lifting = Setpoint::Attitude(AttitudeSetpoint {
        lifting_off: true,
        ..AttitudeSetpoint::default()
    });
    // (ground reading, setpoint, landed, lifting_off)
    let rows = [
        (Some(true), lifting, "1", "1"),
        (Some(true), attitude_setpoint(), "1", "0"),
        (Some(false), attitude_setpoint(), "0", "0"),
        (None, attitude_setpoint(), "NaN", "0"),
    ];
    for (landed, setpoint, expected_landed, expected_lifting) in rows {
        let tick = RecordedTick {
            landed,
            ..tick(setpoint, attitude_sticks(0.0))
        };
        for lines in [
            recorded(CopterColumns, std::slice::from_ref(&tick)),
            recorded(tailsitter, std::slice::from_ref(&tick)),
            recorded(QuadPlaneColumns, std::slice::from_ref(&tick)),
        ] {
            check!(
                field(&lines[0], &lines[1], "landed") == expected_landed,
                "{landed:?}"
            );
            check!(
                field(&lines[0], &lines[1], "lifting_off") == expected_lifting,
                "{setpoint:?}"
            );
        }
    }
}
