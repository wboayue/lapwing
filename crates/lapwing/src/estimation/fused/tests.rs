use std::time::Duration;

use assert2::check;

use super::*;
use crate::estimation::BaroSample;
use crate::guidance::copter::CopterGuidance;
use crate::mixers::TableMixer;
use crate::stabilizers::copter::CopterStabilizer;
use crate::testing::{ConstantCommander, NullVehicle};
use crate::{Command, ComposedVehicle, FlightLoop, Vec3};

/// Reports the number of calls so far as the altitude, and keeps each call's `dt`.
#[derive(Default)]
struct CountingSensors {
    dts: Vec<Duration>,
}
impl Sensors for CountingSensors {
    fn sample(&mut self, dt: Duration) -> SensorFrame {
        self.dts.push(dt);
        SensorFrame {
            baro: Some(BaroSample {
                altitude_m: self.dts.len() as f32,
            }),
            ..Default::default()
        }
    }
}

/// Reports the frame's altitude, and keeps each call's `dt`.
#[derive(Default)]
struct PassThrough {
    dts: Vec<Duration>,
}
impl Estimator for PassThrough {
    fn estimate(&mut self, dt: Duration, frame: &SensorFrame) -> VehicleState {
        self.dts.push(dt);
        VehicleState {
            position_m: Vec3::new(0.0, 0.0, frame.baro.map_or(f32::NAN, |b| b.altitude_m)),
            ..Default::default()
        }
    }
    fn health(&self) -> EstimatorHealth {
        EstimatorHealth {
            vertical: !self.dts.is_empty(),
            ..Default::default()
        }
    }
}

#[test]
fn each_frame_reaches_the_estimator_on_the_tick_it_was_sampled() {
    let mut source = Fused::new(CountingSensors::default(), PassThrough::default());

    check!(source.state(Duration::ZERO).position_m.z == 1.0);
    check!(source.state(Duration::from_millis(4)).position_m.z == 2.0);
    check!(source.sensors().dts.len() == 2);
}

#[test]
fn counts_each_frame_before_the_estimator_fuses_it() {
    use crate::estimation::{SensorConfig, SensorKind, SensorStatsConfig};
    let mut source = Fused::new(CountingSensors::default(), PassThrough::default());
    check!(!source.sensor_stats().status(SensorKind::Baro).present);

    source.state(Duration::ZERO);
    source.state(Duration::from_millis(4));
    let baro = source.sensor_stats().status(SensorKind::Baro);
    check!(baro.samples == 2);
    check!(baro.healthy);
    check!(!source.sensor_stats().status(SensorKind::Imu).present);

    let config = SensorStatsConfig {
        baro: SensorConfig {
            enabled: false,
            stale_after_s: 0.5,
        },
        ..SensorStatsConfig::default()
    };
    let stats = SensorStats::new(config).expect("valid config");
    let source =
        Fused::new(CountingSensors::default(), PassThrough::default()).with_sensor_stats(stats);
    check!(!source.sensor_stats().status(SensorKind::Baro).enabled);
}

#[test]
fn a_flight_loop_passes_the_priming_zero_and_every_tick_to_both_halves() {
    let tick = Duration::from_millis(4);
    let vehicle = ComposedVehicle::new(
        Fused::new(CountingSensors::default(), PassThrough::default()),
        NullVehicle::new(),
    );
    let mut flight_loop = FlightLoop::new(
        ConstantCommander::new(Command::default()),
        vehicle,
        CopterGuidance::new(Default::default()),
        CopterStabilizer::new(Default::default()),
        TableMixer::quad_x(),
        (),
    );
    check!(!flight_loop.vehicle().source().estimator().health().vertical);

    flight_loop.prime();
    flight_loop.step(tick);
    flight_loop.step(2 * tick);

    check!(flight_loop.vehicle().source().estimator().health().vertical);
    let (_, vehicle, ..) = flight_loop.into_parts();
    let (sensors, estimator) = vehicle.into_parts().0.into_parts();
    let expected = [Duration::ZERO, tick, 2 * tick];
    check!(sensors.dts == expected);
    check!(estimator.dts == expected);
}

/// Each tick's record carries the estimator's health, through `ComposedVehicle` and `Fused`.
#[test]
fn a_flight_loops_records_carry_the_estimators_health() {
    use crate::testing::RecordingTelemetry;

    let vehicle = ComposedVehicle::new(
        Fused::new(CountingSensors::default(), PassThrough::default()),
        NullVehicle::new(),
    );
    let mut flight_loop = FlightLoop::new(
        ConstantCommander::new(Command::default()),
        vehicle,
        CopterGuidance::new(Default::default()),
        CopterStabilizer::new(Default::default()),
        TableMixer::quad_x(),
        RecordingTelemetry::<1>::new(),
    );
    flight_loop.prime();
    flight_loop.step(Duration::from_millis(4));

    let record = flight_loop.telemetry().last().expect("a record");
    let vertical_only = EstimatorHealth {
        vertical: true,
        ..Default::default()
    };
    check!(record.estimator_health == Some(vertical_only));
}
