use assert2::check;
use lapwing::estimation::SensorFrame;
use lapwing::estimation::synthetic::{SensorModel, SensorModelConfig};
use lapwing::nalgebra::UnitQuaternion;
use lapwing::testing::{NullVehicle, RecordedTick};
use lapwing::{
    Command, ControlInput, ControlOutput, DescendCommand, FlightModeReport, FlyOn, RateSetpoint,
    Saturation, Setpoint, TelemetryPublisher,
};

use super::*;
use crate::recorder::CsvRecorder;

/// Always estimates the same state, trusting its tilt and height.
struct Fixed(VehicleState);

impl Estimator for Fixed {
    fn estimate(&mut self, _dt: Duration, _frame: &SensorFrame) -> VehicleState {
        self.0.clone()
    }
    fn health(&self) -> EstimatorHealth {
        EstimatorHealth {
            tilt: true,
            vertical: true,
            ..Default::default()
        }
    }
}

/// Records the altitude flown on.
struct Altitude;

impl Columns for Altitude {
    const HEADER: &'static str = "altitude";

    fn write_row(&mut self, out: &mut impl Write, record: &TelemetryRecord) -> io::Result<()> {
        write!(out, "{:.3}", record.state.position_m.z)
    }
}

fn state(
    [roll_deg, pitch_deg, heading_deg]: [f32; 3],
    north_m: f32,
    altitude_m: f32,
) -> VehicleState {
    VehicleState {
        position_m: Vec3::new(north_m, 2.0, altitude_m),
        velocity_mps: Vec3::new(3.0, 4.0, 0.5),
        attitude: UnitQuaternion::from_euler_angles(
            roll_deg.to_radians(),
            pitch_deg.to_radians(),
            heading_deg.to_radians(),
        ),
        acceleration_mps2: Vec3::new(0.0, 0.0, -1.5),
        angular_velocity_radps: Vec3::new(0.1, 0.2, 0.3),
        ..Default::default()
    }
}

#[test]
fn records_truth_and_estimate_side_by_side_whichever_is_flown() {
    let truth = state([10.0, 5.0, 40.0], 7.0, 5.0);
    let estimate = state([13.0, 5.0, 60.0], f32::NAN, 6.0);
    for (fly_on, flown_altitude) in [(FlyOn::Truth, "5.000"), (FlyOn::Estimate, "6.000")] {
        let mut vehicle = RecordedSensed::new(Sensed::new(
            NullVehicle::with_state(truth.clone()),
            SensorModel::default(),
            Fixed(estimate.clone()),
            fly_on,
        ));
        let mut recorder =
            CsvRecorder::new(Some(Vec::new()), vehicle.columns(Altitude)).expect("header written");

        let flown = vehicle.state(Duration::ZERO);
        // As the flight loop reads it, after the state.
        let estimator_health = vehicle.estimator_health();
        let tick = RecordedTick {
            tick: 0,
            time: Duration::ZERO,
            landed: None,
            estimator_health,
            crashed: false,
            dt: Duration::from_millis(4),
            elapsed: Duration::from_millis(4),
            armed: false,
            command: Command::new(
                true,
                ControlInput::Descend(DescendCommand { cut_thrust: true }),
            ),
            setpoint: Setpoint::Rate(RateSetpoint::default()),
            state: flown,
            control: ControlOutput::default(),
            actuators: ActuatorCommand::default(),
            saturation: Saturation::default(),
            failsafe: None,
            flight_mode: FlightModeReport::default(),
            wind: None,
        };
        recorder.publish(&tick.as_record());

        let csv = String::from_utf8(recorder.into_writer().expect("a writer")).expect("UTF-8");
        let mut lines = csv.lines().map(|line| line.split(',').collect::<Vec<_>>());
        let (header, row) = (lines.next().expect("header"), lines.next().expect("a row"));
        check!(header.len() == row.len());
        let expected = [
            ("altitude", flown_altitude),
            ("true_roll_rate", "0.1000"),
            ("true_pitch_rate", "0.2000"),
            ("true_yaw_rate", "0.3000"),
            ("true_roll", "0.1745"),
            ("true_pitch", "0.0873"),
            ("true_heading", "0.6981"),
            ("true_altitude", "5.000"),
            ("true_climb_mps", "0.500"),
            ("true_climb_accel_mps2", "-1.500"),
            ("true_north_m", "7.000"),
            ("true_east_m", "2.000"),
            ("true_vel_north_mps", "3.000"),
            ("true_vel_east_mps", "4.000"),
            ("est_roll_rate", "0.1000"),
            ("est_pitch_rate", "0.2000"),
            ("est_yaw_rate", "0.3000"),
            ("est_roll", "0.2269"),
            ("est_pitch", "0.0873"),
            ("est_heading", "1.0472"),
            ("est_altitude", "6.000"),
            ("est_climb_mps", "0.500"),
            ("est_climb_accel_mps2", "-1.500"),
            ("est_north_m", "NaN"),
            ("est_east_m", "2.000"),
            ("est_vel_north_mps", "3.000"),
            ("est_vel_east_mps", "4.000"),
            // 3° of roll apart, less the 5° nose up: 3° · cos 5°.
            ("tilt_error_deg", "2.989"),
            ("est_tilt_ok", "1"),
            ("est_heading_ok", "0"),
            ("est_vertical_ok", "1"),
            ("est_horizontal_ok", "0"),
            ("descend_cut", "1"),
        ];
        for (name, value) in expected {
            let index = header.iter().position(|h| *h == name).expect(name);
            check!(row[index] == value, "{name}, {fly_on:?}");
        }
    }
}

#[test]
fn a_feed_records_the_states_it_was_given_and_the_records_health() {
    let feed = EstimationFeed::new();
    let mut recorder =
        CsvRecorder::new(Some(Vec::new()), feed.columns(Altitude)).expect("header written");
    let truth = state([10.0, 5.0, 40.0], 7.0, 5.0);
    let estimate = state([13.0, 5.0, 60.0], 1.0, 6.0);
    let rows = [
        (None, ["NaN", "NaN", "NaN", "NaN"]),
        (
            Some(EstimatorHealth {
                tilt: true,
                horizontal: true,
                ..Default::default()
            }),
            ["1", "0", "0", "1"],
        ),
    ];
    for (health, _) in &rows {
        feed.set(&truth, &estimate);
        let tick = RecordedTick {
            tick: 0,
            time: Duration::ZERO,
            landed: None,
            estimator_health: *health,
            crashed: false,
            dt: Duration::from_millis(4),
            elapsed: Duration::from_millis(4),
            armed: false,
            command: Command::default(),
            setpoint: Setpoint::Rate(RateSetpoint::default()),
            state: estimate.clone(),
            control: ControlOutput::default(),
            actuators: ActuatorCommand::default(),
            saturation: Saturation::default(),
            failsafe: None,
            flight_mode: FlightModeReport::default(),
            wind: None,
        };
        recorder.publish(&tick.as_record());
    }

    let csv = String::from_utf8(recorder.into_writer().expect("a writer")).expect("UTF-8");
    let mut lines = csv.lines().map(|line| line.split(',').collect::<Vec<_>>());
    let header = lines.next().expect("header");
    let column = |name| header.iter().position(|h| *h == name).expect(name);
    for (row, (_, health)) in lines.zip(rows) {
        check!(header.len() == row.len());
        check!(row[column("true_altitude")] == "5.000");
        check!(row[column("est_altitude")] == "6.000");
        check!(row[column("tilt_error_deg")] == "2.989");
        let flags = [
            "est_tilt_ok",
            "est_heading_ok",
            "est_vertical_ok",
            "est_horizontal_ok",
        ];
        for (flag, expected) in flags.into_iter().zip(health) {
            check!(row[column(flag)] == expected, "{flag}");
        }
    }
}

/// A flight log's record has the estimate alone: every truth column and the tilt error read NaN,
/// in a row as wide as the header.
#[test]
fn a_feed_without_a_truth_records_nan_beside_the_estimate() {
    let feed = EstimationFeed::new();
    let mut recorder =
        CsvRecorder::new(Some(Vec::new()), feed.columns(Altitude)).expect("header written");
    let estimate = state([13.0, 5.0, 60.0], 1.0, 6.0);
    feed.set_estimate(&estimate);
    let tick = RecordedTick {
        tick: 0,
        time: Duration::ZERO,
        dt: Duration::from_millis(4),
        elapsed: Duration::from_millis(4),
        armed: false,
        command: Command::default(),
        setpoint: Setpoint::Rate(RateSetpoint::default()),
        state: estimate,
        control: ControlOutput::default(),
        actuators: ActuatorCommand::default(),
        saturation: Saturation::default(),
        failsafe: None,
        flight_mode: FlightModeReport::default(),
        wind: None,
        landed: None,
        estimator_health: Some(EstimatorHealth::default()),
        crashed: false,
    };
    recorder.publish(&tick.as_record());

    let csv = String::from_utf8(recorder.into_writer().expect("a writer")).expect("UTF-8");
    let mut lines = csv.lines().map(|line| line.split(',').collect::<Vec<_>>());
    let (header, row) = (lines.next().expect("header"), lines.next().expect("a row"));
    check!(header.len() == row.len());
    for (name, value) in header.iter().zip(&row) {
        if name.starts_with("true_") || *name == "tilt_error_deg" {
            check!(*value == "NaN", "{name}");
        }
    }
    let column = |name| header.iter().position(|h| *h == name).expect(name);
    check!(row[column("est_altitude")] == "6.000");
    check!(row[column("est_tilt_ok")] == "0");
}

#[test]
fn tilt_error_ignores_the_heading() {
    let error_deg = tilt_error_deg(
        &state([20.0, 0.0, 0.0], 0.0, 0.0),
        &state([20.0, 0.0, 90.0], 0.0, 0.0),
    );
    check!(error_deg < 0.1, "{error_deg}°");
}

#[test]
fn commands_reach_the_vehicle() {
    let mut vehicle = RecordedSensed::new(Sensed::new(
        NullVehicle::new(),
        SensorModel::default(),
        Fixed(VehicleState::default()),
        FlyOn::Estimate,
    ));
    vehicle.actuate(&ActuatorCommand {
        motors: [0.75; 8],
        ..Default::default()
    });
    let simulator = vehicle.sensed().vehicle();
    check!(simulator.last_actuation().map(|c| c.motors[0]) == Some(0.75));
}

#[test]
fn each_choice_runs_its_own_estimator() {
    // Level, still, and pointing north, every sensor reading, for 3 s: past either's alignment.
    let frame = lapwing::testing::ideal_sensors(&VehicleState::default());
    let tick = Duration::from_millis(4);
    let complementary = ComplementaryFilter::default();
    let fusion_nav = FusionNav::default();
    let rows: [(EstimatorChoice, Box<dyn Estimator>); 2] = [
        (
            EstimatorChoice::Complementary(complementary.clone()),
            Box::new(complementary),
        ),
        (
            EstimatorChoice::FusionNav(Box::new(fusion_nav.clone())),
            Box::new(fusion_nav),
        ),
    ];
    for (mut choice, mut alone) in rows {
        let mut states = (
            choice.estimate(Duration::ZERO, &frame),
            alone.estimate(Duration::ZERO, &frame),
        );
        for _ in 0..750 {
            states = (choice.estimate(tick, &frame), alone.estimate(tick, &frame));
        }
        check!(
            format!("{:?}", states.0) == format!("{:?}", states.1),
            "{choice:?}"
        );
        check!(choice.health() == alone.health(), "{choice:?}");
        check!(choice.health().tilt, "{choice:?}");
    }
}

#[test]
fn fusion_nav_is_told_the_synthesized_barometer_noise() {
    let sensors = SensorModelConfig {
        baro_noise_m: 0.2,
        ..SensorModelConfig::default()
    };
    let EstimatorChoice::FusionNav(filter) = EstimatorChoice::fusion_nav_for(&sensors) else {
        panic!("not fusion-nav");
    };
    check!(filter.config().baro_noise_m == 0.2);
}
