use std::time::Duration;

use assert2::check;

use super::*;
use crate::estimation::synthetic::SensorModelConfig;
use crate::estimation::{EstimatorHealth, SensorFrame};
use crate::testing::{NullVehicle, RecordingTelemetry};
use crate::{Command, ControlOutput, Saturation, Setpoint, Vehicle};

/// State source that reports how many times it was asked, as the heading.
#[derive(Default)]
struct CountingSource {
    calls: u32,
}
impl StateSource for CountingSource {
    fn state(&mut self, _dt: Duration) -> VehicleState {
        self.calls += 1;
        VehicleState {
            heading_rad: self.calls as f32,
            ..Default::default()
        }
    }
}

fn assert_is_vehicle<V: Vehicle>(_: &V) {}

/// What the test estimators trust: tilt and height, not heading or position.
const TILT_AND_HEIGHT: EstimatorHealth = EstimatorHealth {
    tilt: true,
    heading: false,
    vertical: true,
    horizontal: false,
};

/// A state source with an estimator trusting [`TILT_AND_HEIGHT`].
struct Estimated;
impl StateSource for Estimated {
    fn state(&mut self, _dt: Duration) -> VehicleState {
        VehicleState::default()
    }
    fn estimator_health(&self) -> Option<EstimatorHealth> {
        Some(TILT_AND_HEIGHT)
    }
}

#[test]
fn composed_vehicle_reports_its_sources_estimator_health() {
    let without = ComposedVehicle::new(CountingSource::default(), NullVehicle::new());
    check!(without.estimator_health() == None);
    let with = ComposedVehicle::new(Estimated, NullVehicle::new());
    check!(with.estimator_health() == Some(TILT_AND_HEIGHT));
}

#[test]
fn composed_vehicle_routes_state_reads_and_actuation_to_their_halves() {
    let mut vehicle = ComposedVehicle::new(CountingSource::default(), NullVehicle::new());
    assert_is_vehicle(&vehicle);

    check!(vehicle.state(Duration::ZERO).heading_rad == 1.0);
    check!(vehicle.state(Duration::from_millis(4)).heading_rad == 2.0);
    vehicle.actuate(&ActuatorCommand {
        motors: [0.75; 8],
        ..Default::default()
    });

    // The actuator half saw only actuation; the source half saw only state reads.
    check!(vehicle.source().calls == 2);
    check!(vehicle.actuator().state_reads() == 0);
    check!(vehicle.actuator().actuations() == 1);

    let (source, actuator) = vehicle.into_parts();
    check!(source.calls == 2);
    check!(actuator.last_actuation().map(|c| c.motors[0]) == Some(0.75));
}

/// Reports the frame's altitude plus 100 m, trusting [`TILT_AND_HEIGHT`], and keeps each call's
/// `dt`.
#[derive(Default)]
struct HundredTooHigh {
    dts: Vec<Duration>,
}
impl Estimator for HundredTooHigh {
    fn estimate(&mut self, dt: Duration, frame: &SensorFrame) -> VehicleState {
        self.dts.push(dt);
        VehicleState {
            position_m: [0.0, 0.0, frame.baro.map_or(0.0, |b| b.altitude_m) + 100.0].into(),
            ..Default::default()
        }
    }
    fn health(&self) -> EstimatorHealth {
        TILT_AND_HEIGHT
    }
}

/// Telemetry gets the estimator's own health on either state, while [`Sensed::health`] trusts
/// the truth fully.
#[test]
fn sensed_reports_its_estimators_health_flown_on_either_state() {
    let all = EstimatorHealth {
        tilt: true,
        heading: true,
        vertical: true,
        horizontal: true,
    };
    for (fly_on, flown) in [(FlyOn::Truth, all), (FlyOn::Estimate, TILT_AND_HEIGHT)] {
        let sensors = SensorModel::new(SensorModelConfig::noise_free());
        let vehicle = Sensed::new(
            NullVehicle::new(),
            sensors,
            HundredTooHigh::default(),
            fly_on,
        );
        check!(
            vehicle.estimator_health() == Some(TILT_AND_HEIGHT),
            "{fly_on:?}"
        );
        check!(vehicle.health() == flown, "{fly_on:?}");
    }
}

#[test]
fn sensed_flies_on_the_chosen_state_and_keeps_both() {
    let tick = Duration::from_millis(20);
    for (fly_on, flown_m) in [(FlyOn::Truth, 5.0), (FlyOn::Estimate, 105.0)] {
        let simulator = NullVehicle::with_state(VehicleState {
            position_m: [0.0, 0.0, 5.0].into(),
            ..Default::default()
        });
        let sensors = SensorModel::new(SensorModelConfig::noise_free());
        let mut vehicle = Sensed::new(simulator, sensors, HundredTooHigh::default(), fly_on);
        assert_is_vehicle(&vehicle);

        for dt in [Duration::ZERO, tick] {
            check!(vehicle.state(dt).position_m.z == flown_m, "{fly_on:?}");
            check!(vehicle.truth().position_m.z == 5.0);
            check!(vehicle.estimate().position_m.z == 105.0);
        }
        check!(vehicle.estimator().dts == [Duration::ZERO, tick]);

        vehicle.actuate(&ActuatorCommand {
            motors: [0.75; 8],
            ..Default::default()
        });
        check!(vehicle.vehicle().last_actuation().map(|c| c.motors[0]) == Some(0.75));
        check!(vehicle.vehicle().state_reads() == 2);
    }
}

#[test]
fn sensed_counts_the_readings_it_makes_up() {
    use crate::estimation::{SensorConfig, SensorKind, SensorStats, SensorStatsConfig};
    let sensed = |stats: Option<SensorStats>| {
        let simulator = NullVehicle::new();
        let sensors = SensorModel::new(SensorModelConfig::noise_free());
        let vehicle = Sensed::new(simulator, sensors, HundredTooHigh::default(), FlyOn::Truth);
        match stats {
            Some(stats) => vehicle.with_sensor_stats(stats),
            None => vehicle,
        }
    };

    let mut vehicle = sensed(None);
    check!(!vehicle.sensor_stats().status(SensorKind::Imu).present);
    vehicle.state(Duration::ZERO);
    vehicle.state(Duration::from_millis(4));
    let imu = vehicle.sensor_stats().status(SensorKind::Imu);
    check!(imu.samples == 2);
    check!(imu.healthy);
    check!(vehicle.sensor_stats().status(SensorKind::Baro).present);

    let config = SensorStatsConfig {
        imu: SensorConfig {
            enabled: false,
            stale_after_s: 0.1,
        },
        ..SensorStatsConfig::default()
    };
    let vehicle = sensed(Some(SensorStats::new(config).expect("valid config")));
    check!(!vehicle.sensor_stats().status(SensorKind::Imu).enabled);
}

#[test]
fn tuple_publisher_fans_out_to_every_sink() {
    let mut sinks = (
        RecordingTelemetry::<4>::new(),
        (
            RecordingTelemetry::<4>::new(),
            RecordingTelemetry::<4>::new(),
        ),
    );
    let command = Command::default();
    let setpoint = Setpoint::Attitude(Default::default());
    let state = VehicleState::default();
    let actuators = ActuatorCommand::default();

    for thrust in [0.1, 0.2] {
        sinks.publish(&TelemetryRecord {
            tick: 0,
            time: Duration::ZERO,
            dt: Duration::from_millis(4),
            elapsed: Duration::from_millis(4),
            armed: false,
            command: &command,
            setpoint: &setpoint,
            state: &state,
            control: &ControlOutput {
                thrust,
                ..Default::default()
            },
            actuators: &actuators,
            saturation: Saturation::default(),
            failsafe: None,
            flight_mode: Default::default(),
            wind: None,
            landed: None,
            estimator_health: None,
            crashed: false,
        });
    }

    let (a, (b, c)) = &sinks;
    for sink in [a, b, c] {
        check!(sink.total() == 2);
        check!(sink.last().map(|tick| tick.control.thrust) == Some(0.2));
    }
}
