//! Answers the link's diagnostics requests (`link-native`): a health report with the flight
//! loop's, each sensor's, the USB task's, and the heartbeat's timing, and each sensor's bus; the
//! crash record ([`crash`](crate::crash)); the raw sensor readings; a reboot (into the ROM
//! DFU bootloader on request, [`reboot`](crate::reboot)), refused while armed; and the param
//! store's state, a save, and an erase ([`param_store`](crate::param_store)), the last two
//! refused while armed; the flight log's state; and each stage of the flight loop's tick
//! ([`stages`](crate::stages)), with a reset of that timing allowed armed. Under `hil` the board
//! keeps no params and no log: no store, a save or erase unsupported, and the log unsupported.

use core::sync::atomic::Ordering;

use lapwing::estimation::Estimator;
use lapwing_drivers::param_store::Job;
use lapwing_link::diagnostics::{
    BusHealth, BusId, DiagnosticsReply, DiagnosticsRequest, FlightLogStatus, HealthReport,
    LinkHealth, RawSensors, RebootReply, StoreReply, TaskHealth, TaskId, firmware_version_from,
};

use crate::{
    CYCLES_PER_US, Flight, HEARTBEAT_PERIOD_MS, HEARTBEAT_STATS, IMU_ERRORS, IMU_READS,
    IMU_READS_LAST_SECOND, IMU_RESTARTS, LOOP_RATE_HZ, MAX_IMU_CYCLES, MAX_TICK_CYCLES, OVERRUNS,
    Poller, TICKS, TICKS_LAST_SECOND, app, baro, gnss, imu, mag,
    param_store::{self, Store},
    sensors::{self, TaskStats},
    stages::StageStats,
    usb,
};

/// The reply to `request`.
pub fn answer(
    request: DiagnosticsRequest,
    flight: &Flight,
    poller: &Poller,
    store: &mut Store,
    stage_stats: &mut StageStats,
) -> DiagnosticsReply {
    match request {
        DiagnosticsRequest::Health => DiagnosticsReply::Health(health(flight, poller)),
        DiagnosticsRequest::CrashReport => DiagnosticsReply::CrashReport(crate::crash::report()),
        DiagnosticsRequest::RawSensors => DiagnosticsReply::RawSensors(RawSensors {
            mag_ut: mag::RAW.get(),
            specific_force_mps2: imu::RAW_SPECIFIC_FORCE.get(),
            gyro_radps: imu::RAW_GYRO.get(),
            baro_altitude_m: baro::RAW_ALTITUDE.get(),
            gnss: gnss::RAW.get(),
        }),
        DiagnosticsRequest::Reboot { to_bootloader } => {
            DiagnosticsReply::Reboot(reboot(to_bootloader, flight))
        }
        DiagnosticsRequest::ParamStore => DiagnosticsReply::ParamStore(
            (!cfg!(feature = "hil")).then(|| param_store::status(store)),
        ),
        DiagnosticsRequest::SaveParams => {
            DiagnosticsReply::SaveParams(store_job(Job::Save, flight, store))
        }
        DiagnosticsRequest::EraseParams => {
            DiagnosticsReply::EraseParams(store_job(Job::Erase, flight, store))
        }
        DiagnosticsRequest::FlightLog => DiagnosticsReply::FlightLog(flight_log()),
        DiagnosticsRequest::StageTiming => {
            DiagnosticsReply::StageTiming(Some(stage_stats.timing()))
        }
        // The timing as it stood, then zeroed: a window starts here, armed or not.
        DiagnosticsRequest::StageTimingReset => {
            let timing = stage_stats.timing();
            stage_stats.reset();
            DiagnosticsReply::StageTiming(Some(timing))
        }
    }
}

/// The microSD card's flight log ([`sd_log`](crate::sd_log)); under `hil`, none.
#[cfg(not(feature = "hil"))]
fn flight_log() -> FlightLogStatus {
    crate::sd_log::status()
}
#[cfg(feature = "hil")]
fn flight_log() -> FlightLogStatus {
    FlightLogStatus::unsupported()
}

/// Starts a save or an erase ([`ParamStore::start`](lapwing_drivers::param_store::ParamStore::start))
/// on the `param_save` task.
fn store_job(job: Job, flight: &Flight, store: &mut Store) -> StoreReply {
    if cfg!(feature = "hil") {
        return StoreReply::Unsupported;
    }
    let started = store.start(job, flight.armed(), flight, |job| {
        app::param_save::spawn(job).is_ok()
    });
    param_store::reply(started)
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
    let tasks = lapwing_link::heapless::Vec::from_array([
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
        task(TaskId::Baro, &baro::STATS, baro::RATE_HZ),
        task(TaskId::Mag, &mag::STATS, mag::RATE_HZ),
        task(TaskId::Gnss, &gnss::STATS, gnss::RATE_HZ),
        task(TaskId::Usb, &usb::STATS, 0),
        task(
            TaskId::Heartbeat,
            &HEARTBEAT_STATS,
            1_000 / HEARTBEAT_PERIOD_MS,
        ),
    ]);
    let buses = lapwing_link::heapless::Vec::from_array([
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
        uptime_ms: sensors::now_ms(),
        firmware_version: firmware_version_from(env!("LAPWING_BUILD")),
        estimator: fused.estimator().health(),
        arm_blockers: flight.commander().inner().inner().arm_blockers(),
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

/// A task's row from its counters; none of these tasks counts overruns. A sensor task's longest
/// run is its longest read, the wait for the bus included (none for the GNSS receiver, which
/// waits on its sender rather than a transfer), and a slip is a restart of its bus after reads
/// failed in a row, as the IMU's row counts its restarts. A target rate of 0 is a task woken by
/// events rather than a period (the USB task). These tasks run at the lowest priority, so a longest
/// run includes time the flight and IMU tasks preempted it (a USB poll's 1.6 ms on the bench).
fn task(task: TaskId, stats: &TaskStats, target_rate_hz: u32) -> TaskHealth {
    TaskHealth {
        task,
        runs: stats.runs(),
        target_rate_hz: target_rate_hz as u16,
        rate_hz: stats.runs_last_second() as f32,
        max_run_us: stats.max_run_cycles() / CYCLES_PER_US,
        overruns: 0,
        slips: stats.slips(),
    }
}

/// A sensor's bus, which it has alone: a transaction per read, an error per failed read or
/// start.
fn sensor_bus(bus: BusId, stats: &TaskStats) -> BusHealth {
    BusHealth {
        bus,
        transactions: stats.runs(),
        errors: stats.errors(),
    }
}
