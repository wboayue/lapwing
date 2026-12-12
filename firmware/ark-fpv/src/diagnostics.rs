//! Answers the link's diagnostics requests (`link-native`): a health report with the flight
//! loop's and each sensor's timing and bus, the raw sensor readings, and a reboot (into the ROM
//! DFU bootloader on request, [`reboot`](crate::reboot)), refused while armed. No crash record
//! yet. TODO(#805): the link and heartbeat tasks' rows, and the crash record.

use core::sync::atomic::Ordering;

use rtic_monotonics::systick::prelude::*;
use stable_flight::estimation::Estimator;
use stable_flight_link::diagnostics::{
    BusHealth, BusId, DiagnosticsReply, DiagnosticsRequest, HealthReport, LinkHealth, RawSensors,
    RebootReply, TaskHealth, TaskId, firmware_version_from,
};

use crate::{
    CYCLES_PER_US, Flight, IMU_ERRORS, IMU_READS, IMU_READS_LAST_SECOND, IMU_RESTARTS,
    LOOP_RATE_HZ, MAX_IMU_CYCLES, MAX_TICK_CYCLES, Mono, OVERRUNS, Poller, TICKS,
    TICKS_LAST_SECOND, app, baro, gnss, imu, mag, sensors::TaskStats,
};

/// The reply to `request`.
pub fn answer(request: DiagnosticsRequest, flight: &Flight, poller: &Poller) -> DiagnosticsReply {
    match request {
        DiagnosticsRequest::Health => DiagnosticsReply::Health(health(flight, poller)),
        DiagnosticsRequest::CrashReport => DiagnosticsReply::CrashReport(None),
        DiagnosticsRequest::RawSensors => DiagnosticsReply::RawSensors(RawSensors {
            mag_ut: mag::RAW.get(),
            specific_force_mps2: imu::RAW_SPECIFIC_FORCE.get(),
            baro_altitude_m: baro::RAW_ALTITUDE.get(),
            gnss: gnss::RAW.get(),
        }),
        DiagnosticsRequest::Reboot { to_bootloader } => {
            DiagnosticsReply::Reboot(reboot(to_bootloader, flight))
        }
    }
}

/// Refuses while armed, as ArduPilot's `GCS_MAVLINK::handle_preflight_reboot` does without its
/// force value; otherwise starts the restart, which waits for this reply to go out and is
/// dropped if the vehicle arms first ([`restart_if_due`](crate::reboot::restart_if_due)). The
/// USB port's bootloader touch comes here too.
pub fn reboot(to_bootloader: bool, flight: &Flight) -> RebootReply {
    if flight.armed() {
        return RebootReply::RefusedArmed;
    }
    crate::reboot::request(to_bootloader);
    // Fails only while a restart is already pending, which then answers this request too.
    let _ = app::restart_board::spawn();
    RebootReply::Accepted
}

fn health(flight: &Flight, poller: &Poller) -> HealthReport {
    let fused = flight.vehicle().source();
    let load = |counter: &core::sync::atomic::AtomicU32| counter.load(Ordering::Relaxed);
    // `from_array` fails the build if a list holds more rows than its `MAX_TASKS` or `MAX_BUSES`.
    let tasks = stable_flight_link::heapless::Vec::from_array([
        TaskHealth {
            task: TaskId::FlightLoop,
            runs: load(&TICKS),
            target_rate_hz: LOOP_RATE_HZ as u16,
            rate_hz: load(&TICKS_LAST_SECOND) as f32,
            // From the IMU read that completed the tick's sample to the step's end (#322).
            max_run_us: load(&MAX_TICK_CYCLES) / CYCLES_PER_US,
            overruns: load(&OVERRUNS),
            slips: 0,
        },
        TaskHealth {
            task: TaskId::Imu,
            runs: load(&IMU_READS),
            target_rate_hz: imu::ODR.hz() as u16,
            rate_hz: load(&IMU_READS_LAST_SECOND) as f32,
            max_run_us: load(&MAX_IMU_CYCLES) / CYCLES_PER_US,
            overruns: 0,
            // A restart is a read that came 10 or more periods late.
            slips: load(&IMU_RESTARTS),
        },
        sensor_task(TaskId::Baro, &baro::STATS, baro::RATE_HZ),
        sensor_task(TaskId::Mag, &mag::STATS, mag::RATE_HZ),
        sensor_task(TaskId::Gnss, &gnss::STATS, gnss::RATE_HZ),
    ]);
    let buses = stable_flight_link::heapless::Vec::from_array([
        BusHealth {
            bus: BusId::Spi(1),
            transactions: load(&IMU_READS),
            errors: load(&IMU_ERRORS),
        },
        sensor_bus(BusId::I2c(2), &baro::STATS),
        sensor_bus(BusId::I2c(4), &mag::STATS),
        sensor_bus(BusId::Uart(1), &gnss::STATS),
    ]);
    let telemetry = flight.telemetry();
    HealthReport {
        uptime_ms: Mono::now().duration_since_epoch().as_millis(),
        firmware_version: firmware_version_from(env!("STABLE_FLIGHT_BUILD")),
        estimator: fused.estimator().health(),
        sensors: fused.sensor_stats().report(),
        tasks,
        buses,
        link: LinkHealth::new(
            poller.received(),
            telemetry.frames_sent(),
            telemetry.send_errors(),
        ),
        ..HealthReport::default()
    }
}

/// A sensor task's row: its longest run is its longest read, the wait for the bus included (none
/// for the GNSS receiver, which waits on its sender rather than a transfer), and
/// a slip is a restart of its bus after reads failed in a row, as the IMU's row counts its
/// restarts.
fn sensor_task(task: TaskId, stats: &TaskStats, target_rate_hz: u32) -> TaskHealth {
    TaskHealth {
        task,
        runs: stats.reads(),
        target_rate_hz: target_rate_hz as u16,
        rate_hz: stats.reads_last_second() as f32,
        max_run_us: stats.max_read_cycles() / CYCLES_PER_US,
        overruns: 0,
        slips: stats.restarts(),
    }
}

/// A sensor's bus, which it has alone: a transaction per read, an error per failed read or
/// start.
fn sensor_bus(bus: BusId, stats: &TaskStats) -> BusHealth {
    BusHealth {
        bus,
        transactions: stats.reads(),
        errors: stats.errors(),
    }
}
