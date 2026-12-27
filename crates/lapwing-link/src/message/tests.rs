use core::time::Duration;

use assert2::check;
use lapwing::nalgebra::{Matrix2, UnitQuaternion};
use lapwing::{
    AbsoluteAttitudeCommand, ActuatorCommand, AttitudeCommand, AttitudeSetpoint, BlendSetpoint,
    Command, ControlInput, ControlMode, ControlOutput, CruiseOutput, FailsafeState, FlightMode,
    FlightModeReport, FlightRegime, LandCommand, ModeRefusal, RateCommand, RateSetpoint,
    Saturation, Setpoint, TelemetryRecord, Vec2, Vec3, VehicleState, WaypointCommand, WindEstimate,
};

use super::*;
use crate::hil::{HilActuators, HilSensors};
use crate::{MAX_FRAME_LEN, encode_vec};

fn name(s: &str) -> ParamName {
    ParamName::try_from(s).expect("name fits")
}

fn round_trip<M: Message + Clone + PartialEq + core::fmt::Debug>(msg: &M) -> usize {
    let mut frame = encode_vec(msg);
    let len = frame.len();
    check!(M::decode(&mut frame) == Ok(msg.clone()));
    len
}

/// Largest possible `Record`: a waypoint command with every option set, and the longest
/// varint `Duration`. Its flags are mixed, so a field dropped or swapped in the round trip shows.
fn worst_case_record() -> Record {
    let mut saturation = Saturation::default();
    saturation.tilt = true;
    Record {
        tick: u32::MAX,
        time: Duration::new(u64::MAX, 999_999_999),
        dt: Duration::new(u64::MAX, 999_999_999),
        elapsed: Duration::new(u64::MAX, 999_999_999),
        armed: true,
        command: Command::armed(ControlInput::Waypoint(WaypointCommand {
            position_m: Vec2::new(1.0, 2.0),
            velocity_mps: Some(Vec2::new(3.0, 4.0)),
            altitude_m: 5.0,
            cruise_speed_mps: 6.0,
            heading_rad: Some(7.0),
            next_position_m: Some(Vec2::new(8.0, 9.0)),
        }))
        .with_regime(FlightRegime::Plane),
        setpoint: Setpoint::Blend(BlendSetpoint {
            hover: AttitudeSetpoint {
                roll_rad: 0.1,
                pitch_rad: 0.2,
                heading_rad: 0.3,
                thrust: 0.4,
                transition: false,
                idle: false,
                lifting_off: false,
            },
            plane: lapwing::PlaneSetpoint {
                roll_rad: 0.1,
                pitch_rad: 0.2,
                thrust: 0.5,
                transition: false,
            },
            lift_share: 0.6,
        }),
        state: sample_state(),
        control: ControlOutput {
            thrust: 0.5,
            moments: Vec3::new(0.1, 0.2, 0.3),
            cruise: Some(CruiseOutput {
                thrust: 0.4,
                moments: Vec3::new(-0.1, 0.0, 0.2),
            }),
        },
        actuators: ActuatorCommand {
            motors: [0.5; 8],
            servos: [-0.5; 8],
        },
        saturation,
        failsafe: Some(FailsafeState::Fallback),
        flight_mode: FlightModeReport {
            mode: FlightMode::ToCopter,
            refusal: Some(ModeRefusal::TransitionTimeout),
        },
        wind: Some(WindEstimate {
            velocity_mps: Vec2::new(3.0, -4.0),
            covariance_m2ps2: Matrix2::new(0.5, 0.1, 0.1, 0.6),
        }),
        landed: Some(false),
        estimator_health: Some(EstimatorHealth {
            tilt: true,
            heading: false,
            vertical: true,
            horizontal: true,
        }),
        crashed: true,
    }
}

/// Every flag set.
fn worst_case_saturation() -> Saturation {
    let mut saturation = Saturation::default();
    saturation.tilt = true;
    saturation.thrust = true;
    saturation.moments = [true; 3];
    saturation.mixer_thrust = true;
    saturation.mixer_moments = true;
    saturation
}

fn sample_state() -> VehicleState {
    VehicleState {
        position_m: Vec3::new(1.0, 2.0, 3.0),
        velocity_mps: Vec3::new(0.1, 0.2, 0.3),
        acceleration_mps2: Vec3::new(0.0, 0.0, -9.8),
        attitude: UnitQuaternion::from_euler_angles(0.1, 0.2, 0.3),
        angular_velocity_radps: Vec3::new(0.01, 0.02, 0.03),
        roll_rad: 0.1,
        pitch_rad: 0.2,
        heading_rad: 0.3,
        airspeed_mps: Some(4.0),
    }
}

/// Largest possible sensor frame: every sensor read, the longest varint `seq` and `Duration`s.
fn worst_case_sensors() -> HilSensors {
    use lapwing::estimation::{BaroSample, GnssFix, GnssSample, ImuSample, MagSample, SensorFrame};
    HilSensors {
        seq: u32::MAX,
        dt: Duration::MAX,
        frame: SensorFrame {
            imu: Some(ImuSample {
                gyro_radps: Vec3::new(0.1, -0.2, 0.3),
                specific_force_mps2: Vec3::new(0.5, -0.4, -9.8),
            }),
            baro: Some(BaroSample { altitude_m: 12.5 }),
            mag: Some(MagSample {
                field_ut: Vec3::new(20.0, -1.0, 45.0),
            }),
            gnss: Some(GnssSample {
                fix: GnssFix::Fix3d,
                latitude_deg: 47.397742,
                longitude_deg: -122.545594,
                height_m: 488.0,
                velocity_ned_mps: Vec3::new(1.0, -2.0, 0.5),
                horizontal_accuracy_m: 0.9,
                vertical_accuracy_m: 1.8,
                speed_accuracy_mps: 0.4,
                satellites: u8::MAX,
                age: Duration::MAX,
            }),
        },
    }
}

/// Largest possible actuator answer: the longest varint `seq`, every slot set.
fn worst_case_actuators() -> HilActuators {
    HilActuators {
        seq: u32::MAX,
        actuators: ActuatorCommand {
            motors: [1.0; 8],
            servos: [-1.0; 8],
        },
    }
}

#[test]
fn every_uplink_variant_round_trips() {
    let cases = [
        Uplink::Control(Control::Heartbeat),
        Uplink::Control(Control::Command(Command::armed(ControlInput::Attitude(
            AttitudeCommand {
                throttle: 0.5,
                roll: -0.1,
                pitch: 0.2,
                yaw: 0.3,
            },
        )))),
        Uplink::Control(Control::Command(Command::new(
            false,
            ControlInput::Rate(RateCommand {
                throttle: 0.4,
                roll_rate: 0.1,
                ..Default::default()
            }),
        ))),
        Uplink::Control(Control::Command(Command::new(
            false,
            ControlInput::AbsoluteAttitude(AbsoluteAttitudeCommand {
                roll_rad: 0.1,
                pitch_rad: -0.2,
                heading_rad: 3.0,
                thrust: 0.45,
            }),
        ))),
        Uplink::Control(Control::Command(Command::armed(ControlInput::Land(
            LandCommand {
                position_m: Vec2::new(4.0, -2.0),
            },
        )))),
        Uplink::Control(Control::Command(Command::armed(
            ControlInput::AbsoluteRate(lapwing::AbsoluteRateCommand {
                roll_radps: 3.0,
                pitch_radps: -1.0,
                yaw_radps: 0.5,
                thrust: 0.7,
            }),
        ))),
        Uplink::Control(Control::Command(worst_case_record().command)),
        // The target horizon's last target: no next one.
        Uplink::Control(Control::Command(Command::armed(ControlInput::Waypoint(
            WaypointCommand {
                position_m: Vec2::new(100.0, 0.0),
                velocity_mps: Some(Vec2::new(15.0, 0.0)),
                altitude_m: 30.0,
                cruise_speed_mps: 15.0,
                heading_rad: None,
                next_position_m: None,
            },
        )))),
        Uplink::Control(Control::Arm(true)),
        Uplink::Control(Control::Arm(false)),
        Uplink::Control(Control::Regime(FlightRegime::Plane)),
        Uplink::Control(Control::Regime(FlightRegime::Copter)),
        Uplink::Param(ParamRequest::Set {
            name: name("STAB_RATE_RLL_P"),
            value: 0.15,
        }),
        Uplink::Param(ParamRequest::List),
        Uplink::Autotune(crate::autotune::AutotuneRequest::Start),
        Uplink::Autotune(crate::autotune::AutotuneRequest::Stop),
        Uplink::Sensors(HilSensors::default()),
        Uplink::Sensors(worst_case_sensors()),
    ];
    for msg in &cases {
        round_trip(msg);
    }
}

#[test]
fn every_downlink_variant_round_trips() {
    let mut record = worst_case_record();
    record.setpoint = Setpoint::Rate(RateSetpoint {
        roll_rate: 0.1,
        pitch_rate: 0.2,
        yaw_rate: 0.3,
        thrust: 0.4,
        idle: false,
    });
    let cases = [
        Downlink::Heartbeat {
            armed: true,
            mode: ControlMode::Waypoint,
            flight_mode: FlightModeReport {
                mode: FlightMode::ToPlane,
                refusal: None,
            },
            link_ok: false,
            landed: Some(true),
            crashed: false,
            home: Home {
                position_m: Some(Vec2::new(-3.5, 120.0)),
                altitude_m: Some(42.0),
            },
        },
        Downlink::State(sample_state()),
        Downlink::Output(Output::default()),
        Downlink::Output(Output {
            thrust: 0.6,
            saturation: worst_case_saturation(),
        }),
        Downlink::Heartbeat {
            armed: true,
            mode: ControlMode::Land,
            flight_mode: FlightModeReport::copter_only(FlightRegime::Plane),
            link_ok: true,
            landed: None,
            crashed: false,
            home: Home::default(),
        },
        Downlink::Record(worst_case_record()),
        Downlink::Record(record.clone()),
        Downlink::Record(Record {
            setpoint: Setpoint::PlaneRate(lapwing::BodyRateSetpoint {
                roll_radps: 3.0,
                pitch_radps: 0.2,
                yaw_radps: 0.1,
                thrust: 0.6,
                idle: false,
            }),
            ..record.clone()
        }),
        Downlink::Record(Record {
            setpoint: Setpoint::Plane(lapwing::PlaneSetpoint {
                roll_rad: 0.4,
                pitch_rad: 0.1,
                transition: true,
                thrust: 0.5,
            }),
            flight_mode: FlightModeReport {
                mode: FlightMode::Plane,
                refusal: Some(ModeRefusal::RollError),
            },
            ..record
        }),
        Downlink::Heartbeat {
            armed: true,
            mode: ControlMode::AbsoluteRate,
            flight_mode: FlightModeReport::plane_only(FlightRegime::Copter),
            link_ok: true,
            landed: Some(false),
            crashed: false,
            home: Home {
                position_m: None,
                altitude_m: Some(-2.0),
            },
        },
        Downlink::Param(ParamValue {
            name: name("GUID_TILT_MAX"),
            value: 30.0,
            default: Some(25.0),
            index: 3,
            count: 40,
        }),
        Downlink::Status(StatusText::try_from("armed").expect("fits")),
        Downlink::Autotune(crate::autotune::AutotuneReport {
            stage: 3,
            stages: 9,
            progress: crate::autotune::AutotuneProgress::Complete,
        }),
        Downlink::Actuators(HilActuators::default()),
        Downlink::Actuators(worst_case_actuators()),
    ];
    for msg in &cases {
        round_trip(msg);
    }
}

#[test]
fn largest_messages_fit_max_frame_len() {
    let longest_name = name(&"N".repeat(params::MAX_NAME_LEN));
    let longest_status = StatusText::try_from("S".repeat(MAX_STATUS_LEN).as_str()).expect("fits");
    let downlinks = [
        Downlink::Record(worst_case_record()),
        Downlink::Output(Output {
            thrust: f32::MAX,
            saturation: worst_case_saturation(),
        }),
        Downlink::Param(ParamValue {
            name: longest_name.clone(),
            value: f32::MAX,
            default: Some(f32::MAX),
            index: u16::MAX,
            count: u16::MAX,
        }),
        Downlink::Status(longest_status),
        Downlink::Actuators(worst_case_actuators()),
    ];
    for msg in &downlinks {
        check!(round_trip(msg) <= MAX_FRAME_LEN);
    }
    let uplinks = [
        Uplink::Param(ParamRequest::Set {
            name: longest_name,
            value: f32::MAX,
        }),
        Uplink::Sensors(worst_case_sensors()),
    ];
    for msg in &uplinks {
        check!(round_trip(msg) <= MAX_FRAME_LEN);
    }
}

#[test]
fn record_mirrors_telemetry_record() {
    let record = worst_case_record();
    let telemetry: TelemetryRecord<'_> = record.telemetry();
    check!(Record::from(&telemetry) == record);
}
