use core::time::Duration;

use assert2::check;
use lapwing::commanders::ArmBlocker;
use lapwing::estimation::{GnssFix, SensorStatus};
use lapwing::stabilizers::copter::{CopterStabilizer, CopterStabilizerConfig};
use lapwing::{TelemetryPublisher, VehicleState};

use super::*;
use crate::fc::FcLink;
use crate::loopback::{FailingLink, Loopback};
use crate::{Downlink, MAX_FRAME_LEN, Message, RecvMessage, SendMessage, Uplink, encode_vec};

fn round_trip<M: Message + Clone + PartialEq + core::fmt::Debug>(msg: &M) -> usize {
    let mut frame = encode_vec(msg);
    let len = frame.len();
    check!(M::decode(&mut frame) == Ok(msg.clone()));
    len
}

/// A sensor row at the top of every range.
fn largest_sensor() -> SensorStatus {
    SensorStatus {
        present: true,
        enabled: true,
        healthy: true,
        samples: u32::MAX,
        unusable: u32::MAX,
        since_last_ms: Some(u32::MAX),
        rate_hz: u16::MAX,
    }
}

/// A task row at the top of every range.
fn largest_task(task: TaskId) -> TaskHealth {
    TaskHealth {
        task,
        runs: u32::MAX,
        target_rate_hz: u16::MAX,
        rate_hz: f32::MAX,
        max_run_us: u32::MAX,
        overruns: u32::MAX,
        slips: u32::MAX,
    }
}

/// The largest report: every row at the top of its range, every list full, every text at its
/// longest.
fn largest_report() -> HealthReport {
    let sensor = largest_sensor();
    let tasks: [TaskId; MAX_TASKS] = [
        TaskId::FlightLoop,
        TaskId::Imu,
        TaskId::Baro,
        TaskId::Mag,
        TaskId::Gnss,
        TaskId::Usb,
        TaskId::Heartbeat,
    ];
    let buses: [BusId; MAX_BUSES] = [
        BusId::Spi(u8::MAX),
        BusId::I2c(u8::MAX),
        BusId::I2c(u8::MAX),
        BusId::Uart(u8::MAX),
        BusId::Uart(u8::MAX),
        BusId::Uart(u8::MAX),
    ];
    HealthReport {
        uptime_ms: u32::MAX,
        protocol_version: u8::MAX,
        firmware_version: FirmwareVersion::try_from("V".repeat(MAX_FIRMWARE_VERSION_LEN).as_str())
            .expect("fits"),
        estimator: EstimatorHealth {
            tilt: true,
            heading: true,
            vertical: true,
            horizontal: true,
        },
        arm_blockers: ArmBlocker::ALL.into_iter().collect(),
        sensors: SensorReport {
            imu: sensor,
            baro: sensor,
            mag: sensor,
            gnss: sensor,
            rc: sensor,
        },
        tasks: tasks.map(largest_task).into_iter().collect(),
        buses: buses
            .map(|bus| BusHealth {
                bus,
                transactions: u32::MAX,
                errors: u32::MAX,
            })
            .into_iter()
            .collect(),
        link: LinkHealth {
            frames_in: u32::MAX,
            decode_errors: u32::MAX,
            dropped_in: u32::MAX,
            frames_out: u32::MAX,
            send_errors: u32::MAX,
        },
    }
}

/// The smallest report: every row at the bottom of its range.
fn smallest_report() -> HealthReport {
    let mut report = HealthReport {
        protocol_version: 0,
        ..HealthReport::default()
    };
    report
        .tasks
        .push(TaskHealth {
            task: TaskId::Link,
            runs: 0,
            target_rate_hz: 0,
            rate_hz: 0.0,
            max_run_us: 0,
            overruns: 0,
            slips: 0,
        })
        .expect("room");
    report
        .buses
        .push(BusHealth {
            bus: BusId::Spi(0),
            transactions: 0,
            errors: 0,
        })
        .expect("room");
    report
}

fn largest_crash_report() -> CrashReport {
    CrashReport {
        panic: Some(PanicLocation {
            file: PanicFile::try_from("F".repeat(MAX_PANIC_FILE_LEN).as_str()).expect("fits"),
            line: u32::MAX,
            column: u32::MAX,
        }),
        fault: Some(largest_fault()),
        reset_cause: ResetCause::Unknown,
    }
}

/// A fault record at the top of every range.
fn largest_fault() -> FaultRecord {
    FaultRecord {
        frame: Some(FaultFrame {
            pc: u32::MAX,
            lr: u32::MAX,
            xpsr: u32::MAX,
        }),
        sp: u32::MAX,
        cfsr: u32::MAX,
        hfsr: u32::MAX,
        mmfar: u32::MAX,
        bfar: u32::MAX,
    }
}

fn full_raw_sensors() -> RawSensors {
    RawSensors {
        mag_ut: Some(Vec3::new(-4_915.2, 4_915.05, 0.15)),
        specific_force_mps2: Some(Vec3::new(f32::MAX, f32::MIN, -9.806_65)),
        gyro_radps: Some(Vec3::new(f32::MIN, f32::MAX, 0.001)),
        baro_altitude_m: Some(-1_234.5),
        // The largest a NAV-PVT can say: every field at its type's end.
        gnss: Some(GnssSample {
            fix: GnssFix::Fix3d,
            latitude_deg: -89.999_999_9,
            longitude_deg: 179.999_999_9,
            height_m: i32::MAX as f32 / 1_000.0,
            velocity_ned_mps: Vec3::new(f32::MAX, f32::MIN, -0.001),
            horizontal_accuracy_m: u32::MAX as f32 / 1_000.0,
            vertical_accuracy_m: u32::MAX as f32 / 1_000.0,
            speed_accuracy_mps: u32::MAX as f32 / 1_000.0,
            satellites: u8::MAX,
            age: Duration::from_millis(u64::MAX),
        }),
    }
}

/// The param store's status with every field at its widest.
fn largest_store_status() -> ParamStoreStatus {
    ParamStoreStatus {
        boot: StoreBoot::Loaded {
            slot: StoreSlot::B,
            sequence: u32::MAX,
            stored: u16::MAX,
            applied: u16::MAX,
            unknown: u16::MAX,
            rejected: u16::MAX,
        },
        activity: StoreActivity::Saved {
            sequence: u32::MAX,
            stored: u16::MAX,
        },
    }
}

/// Every param store reply: each boot, activity, failure, and save or erase answer.
fn store_replies() -> Vec<DiagnosticsReply> {
    let boots = [
        StoreBoot::Empty,
        StoreBoot::Invalid,
        StoreBoot::Loaded {
            slot: StoreSlot::A,
            sequence: 0,
            stored: 0,
            applied: 0,
            unknown: 0,
            rejected: 0,
        },
        largest_store_status().boot,
    ];
    let activities = [
        StoreActivity::Idle,
        StoreActivity::Saving,
        StoreActivity::Saved {
            sequence: 1,
            stored: 2,
        },
        StoreActivity::Erasing,
        StoreActivity::Erased,
        StoreActivity::Failed(StoreFailure::Erase),
        StoreActivity::Failed(StoreFailure::Program),
        StoreActivity::Failed(StoreFailure::Verify),
    ];
    let mut replies = vec![DiagnosticsReply::ParamStore(None)];
    for boot in boots {
        for activity in activities {
            replies.push(DiagnosticsReply::ParamStore(Some(ParamStoreStatus {
                boot,
                activity,
            })));
        }
    }
    for answer in [
        StoreReply::Started,
        StoreReply::RefusedArmed,
        StoreReply::Busy,
        StoreReply::Unsupported,
        StoreReply::Failed(StoreFailure::TooLarge),
        StoreReply::Failed(StoreFailure::ParamCount),
        StoreReply::Failed(StoreFailure::NameTooLong),
    ] {
        replies.push(DiagnosticsReply::SaveParams(answer));
        replies.push(DiagnosticsReply::EraseParams(answer));
    }
    replies
}

/// The flight log's status with every counter at its widest.
fn largest_log_status() -> FlightLogStatus {
    FlightLogStatus {
        state: LogState::Error(LogFault::Close),
        file_number: Some(u32::MAX),
        bytes_written: u32::MAX,
        frames_dropped: u32::MAX,
        write_errors: u32::MAX,
        ring_high_water_bytes: u32::MAX,
        ring_capacity_bytes: u32::MAX,
        longest_write_ms: u32::MAX,
        longest_create_ms: u32::MAX,
    }
}

/// Every flight log reply: each state and fault.
fn log_replies() -> Vec<DiagnosticsReply> {
    let states = [
        LogState::Unsupported,
        LogState::NoCard,
        LogState::Ready,
        LogState::Logging,
        LogState::Full,
        LogState::Error(LogFault::Mount),
        LogState::Error(LogFault::Create),
        LogState::Error(LogFault::Write),
        LogState::Error(LogFault::Sync),
        LogState::Error(LogFault::Close),
    ];
    let mut replies: Vec<_> = states
        .into_iter()
        .map(|state| {
            DiagnosticsReply::FlightLog(FlightLogStatus {
                state,
                file_number: Some(7),
                ..FlightLogStatus::unsupported()
            })
        })
        .collect();
    replies.push(DiagnosticsReply::FlightLog(FlightLogStatus::unsupported()));
    replies.push(DiagnosticsReply::FlightLog(largest_log_status()));
    replies
}

/// Stage timing with every row filled and every field at its widest.
fn largest_stage_timing() -> StageTiming {
    let row = |stage| StageHealth {
        stage,
        mean_run_us: f32::MAX,
        max_run_us: u32::MAX,
        in_worst_tick_us: u32::MAX,
    };
    let mut stages = heapless::Vec::new();
    let ids = [
        StageId::Wait,
        StageId::Link,
        StageId::Estimate,
        StageId::Control,
        StageId::Telemetry,
    ];
    for stage in ids.into_iter().cycle().take(MAX_STAGES) {
        stages.push(row(stage)).expect("room");
    }
    let part_row = |part| PartHealth {
        part,
        runs: u32::MAX,
        mean_run_us: f32::MAX,
        max_run_us: u32::MAX,
        in_worst_tick_us: u32::MAX,
    };
    let mut estimate_parts = heapless::Vec::new();
    for part in PART_IDS.into_iter().cycle().take(MAX_ESTIMATE_PARTS) {
        estimate_parts.push(part_row(part)).expect("room");
    }
    StageTiming {
        ticks: u32::MAX,
        worst_tick_us: u32::MAX,
        stages,
        estimate_parts,
    }
}

/// Every estimator part, in declaration order.
const PART_IDS: [EstimatePartId; 7] = [
    EstimatePartId::Start,
    EstimatePartId::Predict,
    EstimatePartId::Baro,
    EstimatePartId::Mag,
    EstimatePartId::GnssPosition,
    EstimatePartId::GnssVelocity,
    EstimatePartId::Output,
];

/// Every stage timing reply: none, empty, one row of each stage, and the largest.
fn stage_replies() -> Vec<DiagnosticsReply> {
    let ids = [
        StageId::Wait,
        StageId::Link,
        StageId::Estimate,
        StageId::Control,
        StageId::Telemetry,
    ];
    let mut replies = vec![
        DiagnosticsReply::StageTiming(None),
        DiagnosticsReply::StageTiming(Some(StageTiming::default())),
        DiagnosticsReply::StageTiming(Some(largest_stage_timing())),
    ];
    replies.extend(ids.map(|stage| {
        let mut timing = StageTiming {
            ticks: 250,
            worst_tick_us: 2_000,
            ..StageTiming::default()
        };
        let row = StageHealth {
            stage,
            mean_run_us: 12.5,
            max_run_us: 900,
            in_worst_tick_us: 850,
        };
        timing.stages.push(row).expect("room");
        DiagnosticsReply::StageTiming(Some(timing))
    }));
    replies.extend(PART_IDS.map(|part| {
        let mut timing = StageTiming {
            ticks: 250,
            worst_tick_us: 2_000,
            ..StageTiming::default()
        };
        let row = PartHealth {
            part,
            runs: 50,
            mean_run_us: 300.5,
            max_run_us: 700,
            in_worst_tick_us: 650,
        };
        timing.estimate_parts.push(row).expect("room");
        DiagnosticsReply::StageTiming(Some(timing))
    }));
    replies
}

#[test]
fn every_request_round_trips() {
    let requests = [
        DiagnosticsRequest::Health,
        DiagnosticsRequest::CrashReport,
        DiagnosticsRequest::RawSensors,
        DiagnosticsRequest::Reboot {
            to_bootloader: false,
        },
        DiagnosticsRequest::Reboot {
            to_bootloader: true,
        },
        DiagnosticsRequest::ParamStore,
        DiagnosticsRequest::SaveParams,
        DiagnosticsRequest::EraseParams,
        DiagnosticsRequest::FlightLog,
        DiagnosticsRequest::StageTiming,
        DiagnosticsRequest::StageTimingReset,
    ];
    for request in requests {
        round_trip(&Uplink::Diagnostics(request));
    }
}

#[test]
fn every_reply_round_trips() {
    let mut late_task = largest_task(TaskId::Rc);
    late_task.rate_hz = f32::INFINITY;
    let mut odd_rates = smallest_report();
    odd_rates.tasks[0] = late_task;
    odd_rates
        .tasks
        .push(largest_task(TaskId::Link))
        .expect("room");
    let mut replies = vec![
        DiagnosticsReply::Health(HealthReport::default()),
        DiagnosticsReply::Health(smallest_report()),
        DiagnosticsReply::Health(largest_report()),
        DiagnosticsReply::Health(odd_rates),
        DiagnosticsReply::CrashReport(None),
        DiagnosticsReply::CrashReport(Some(largest_crash_report())),
        DiagnosticsReply::CrashReport(Some(CrashReport {
            panic: Some(PanicLocation::new("", 0, 0)),
            fault: None,
            reset_cause: ResetCause::Software,
        })),
        DiagnosticsReply::CrashReport(Some(CrashReport {
            panic: None,
            fault: Some(FaultRecord {
                frame: None,
                sp: 0,
                cfsr: 0,
                hfsr: 0,
                mmfar: 0,
                bfar: 0,
            }),
            reset_cause: ResetCause::Software,
        })),
        DiagnosticsReply::Reboot(RebootReply::Accepted),
        DiagnosticsReply::Reboot(RebootReply::RefusedArmed),
        DiagnosticsReply::Reboot(RebootReply::Unsupported),
        DiagnosticsReply::RawSensors(RawSensors::default()),
        DiagnosticsReply::RawSensors(full_raw_sensors()),
    ];
    replies.extend(store_replies());
    replies.extend(log_replies());
    replies.extend(stage_replies());
    let causes = [
        ResetCause::PowerOn,
        ResetCause::Brownout,
        ResetCause::Pin,
        ResetCause::Software,
        ResetCause::Watchdog,
        ResetCause::WindowWatchdog,
        ResetCause::LowPower,
        ResetCause::Unknown,
    ];
    replies.extend(causes.map(|reset_cause| {
        DiagnosticsReply::CrashReport(Some(CrashReport {
            panic: None,
            fault: None,
            reset_cause,
        }))
    }));
    for reply in replies {
        round_trip(&Downlink::Diagnostics(reply));
    }
}

#[test]
fn the_largest_replies_fit_one_frame() {
    let health = round_trip(&Downlink::Diagnostics(DiagnosticsReply::Health(
        largest_report(),
    )));
    check!(health <= MAX_FRAME_LEN);
    let crash = round_trip(&Downlink::Diagnostics(DiagnosticsReply::CrashReport(Some(
        largest_crash_report(),
    ))));
    check!(crash <= MAX_FRAME_LEN);
    let raw = round_trip(&Downlink::Diagnostics(DiagnosticsReply::RawSensors(
        full_raw_sensors(),
    )));
    check!(raw <= MAX_FRAME_LEN);
    let store = round_trip(&Downlink::Diagnostics(DiagnosticsReply::ParamStore(Some(
        largest_store_status(),
    ))));
    check!(store <= MAX_FRAME_LEN);
    let log = round_trip(&Downlink::Diagnostics(DiagnosticsReply::FlightLog(
        largest_log_status(),
    )));
    check!(log <= MAX_FRAME_LEN);
    let stages = round_trip(&Downlink::Diagnostics(DiagnosticsReply::StageTiming(Some(
        largest_stage_timing(),
    ))));
    check!(stages <= MAX_FRAME_LEN);
}

/// Every reply reads back from JSON, as the bridge serves it, with the arm blockers by name.
#[test]
fn every_reply_round_trips_through_json() {
    let replies = [
        DiagnosticsReply::Health(largest_report()),
        DiagnosticsReply::Health(smallest_report()),
        DiagnosticsReply::CrashReport(Some(largest_crash_report())),
        DiagnosticsReply::CrashReport(None),
        DiagnosticsReply::Reboot(RebootReply::Unsupported),
        DiagnosticsReply::RawSensors(full_raw_sensors()),
        DiagnosticsReply::RawSensors(RawSensors::default()),
    ]
    .into_iter()
    .chain(store_replies())
    .chain(log_replies())
    .chain(stage_replies());
    for reply in replies {
        let json = serde_json::to_string(&reply).expect("serializes");
        let read: DiagnosticsReply = serde_json::from_str(&json).expect("deserializes");
        check!(read == reply, "{json}");
    }
}

/// JSON lists the blockers by name; postcard keeps the bits a derive wrote (one varint byte),
/// so the wire is unchanged.
#[test]
fn arm_blockers_read_as_names_in_json_and_bits_on_the_wire() {
    // (case, blockers, JSON, postcard bytes)
    let cases: [(&str, &[ArmBlocker], &str, &[u8]); 4] = [
        ("none", &[], "[]", &[0]),
        (
            "leaning",
            &[ArmBlocker::Leaning],
            r#"["Leaning"]"#,
            &[0b1_0000],
        ),
        (
            "tilt",
            &[ArmBlocker::EstimatorTilt],
            r#"["EstimatorTilt"]"#,
            &[1],
        ),
        (
            "every one",
            &ArmBlocker::ALL,
            r#"["EstimatorTilt","EstimatorHeading","EstimatorVertical","EstimatorHorizontal","Leaning"]"#,
            &[0b1_1111],
        ),
    ];
    for (case, list, json, wire) in cases {
        let blockers: ArmBlockers = list.iter().copied().collect();
        check!(
            serde_json::to_string(&blockers).expect("serializes") == json,
            "{case}"
        );
        let read: ArmBlockers = serde_json::from_str(json).expect("deserializes");
        check!(read == blockers, "{case}");

        let mut buf = [0u8; 4];
        let bytes = postcard::to_slice(&blockers, &mut buf).expect("encodes");
        check!(&bytes[..] == wire, "{case}");
        check!(
            postcard::from_bytes::<ArmBlockers>(wire) == Ok(blockers),
            "{case}"
        );
    }
    check!(serde_json::from_str::<ArmBlockers>(r#"["Unknown"]"#).is_err());
    let not_a_list = serde_json::from_str::<ArmBlockers>("3").expect_err("a number");
    check!(not_a_list.to_string().contains("a list of arm blockers"));
}

#[test]
fn a_new_report_speaks_this_protocol_and_knows_nothing() {
    let report = HealthReport::default();
    check!(report.protocol_version == PROTOCOL_VERSION);
    check!(report.estimator == EstimatorHealth::default());
    check!(report.arm_blockers.is_empty());
    check!(report.tasks.is_empty());
    check!(report.buses.is_empty());
}

#[test]
fn a_panic_keeps_the_end_of_its_path() {
    let long_ascii = format!("{}main.rs", "a/".repeat(40));
    // A path whose cut would land inside the two-byte 'é': the cut moves past it.
    let accented = format!("{}é{}", "b".repeat(10), "c".repeat(MAX_PANIC_FILE_LEN - 1));
    // (what, path, kept)
    let rows = [
        (
            "short",
            "src/main.rs".to_string(),
            "src/main.rs".to_string(),
        ),
        ("empty", String::new(), String::new()),
        (
            "exactly the limit",
            "d".repeat(MAX_PANIC_FILE_LEN),
            "d".repeat(MAX_PANIC_FILE_LEN),
        ),
        (
            "long",
            long_ascii.clone(),
            long_ascii[long_ascii.len() - MAX_PANIC_FILE_LEN..].to_string(),
        ),
        (
            "cut inside a character",
            accented,
            "c".repeat(MAX_PANIC_FILE_LEN - 1),
        ),
    ];
    for (what, path, kept) in rows {
        let location = PanicLocation::new(&path, 12, 5);
        check!(location.file.as_str() == kept, "{what}");
        check!((location.line, location.column) == (12, 5), "{what}");
    }
}

#[test]
fn a_panic_location_comes_from_the_panic() {
    let here = Location::caller();
    let location = PanicLocation::from(here);
    check!(location.file.as_str() == here.file());
    check!(location.line == here.line());
    check!(location.column == here.column());
}

#[test]
fn a_panic_location_survives_as_words() {
    // (what, location)
    let rows = [
        ("short", PanicLocation::new("src/main.rs", 42, 7)),
        ("empty", PanicLocation::new("", 0, 0)),
        (
            "exactly the limit",
            PanicLocation::new(&"d".repeat(MAX_PANIC_FILE_LEN), 1, 1),
        ),
        (
            "longer, cut to its end",
            PanicLocation::new(&format!("{}/src/main.rs", "deep/".repeat(20)), 9, 3),
        ),
        (
            "multibyte across a word boundary",
            PanicLocation::new("abcé/µ.rs", 5, 6),
        ),
        (
            "line and column at their ends",
            PanicLocation::new("src/x.rs", u32::MAX, u32::MAX),
        ),
    ];
    for (what, location) in rows {
        let words = location.to_words();
        check!(
            PanicLocation::from_words(&words) == Some(location),
            "{what}"
        );
    }
}

/// The words a board keeps are a layout two builds must agree on: pinned word by word.
#[test]
fn a_panic_location_keeps_its_word_layout() {
    let words = PanicLocation::new("src/ab.rs", 42, 7).to_words();
    let mut expected = [0; PANIC_RECORD_WORDS];
    expected[0] = PANIC_MAGIC;
    expected[1] = 42;
    expected[2] = 7;
    expected[3] = 9;
    // "src/", "ab.r", "s": four bytes a word, little-endian.
    expected[4] = u32::from_le_bytes(*b"src/");
    expected[5] = u32::from_le_bytes(*b"ab.r");
    expected[6] = u32::from_le_bytes([b's', 0, 0, 0]);
    check!(words == expected);
    check!(PANIC_RECORD_WORDS == 20);
    check!(FAULT_RECORD_WORDS == 10);
}

#[test]
fn panic_words_that_hold_no_panic_read_as_none() {
    let valid = PanicLocation::new("src/main.rs", 42, 7).to_words();
    let with = |index: usize, value: u32| {
        let mut words = valid;
        words[index] = value;
        words
    };
    let mut bad_utf8 = valid;
    // 0xFF never appears in UTF-8.
    bad_utf8[4] = 0x0000_00FF;
    // (what, words)
    let rows = [
        ("zeros", [0; PANIC_RECORD_WORDS]),
        ("all ones", [u32::MAX; PANIC_RECORD_WORDS]),
        ("the DFU mark's value", with(0, 0xDF00_B007)),
        ("the fault record's magic", with(0, FAULT_MAGIC)),
        ("magic absent, body valid", with(0, 0)),
        (
            "file one byte too long",
            with(3, MAX_PANIC_FILE_LEN as u32 + 1),
        ),
        ("file length past usize", with(3, u32::MAX)),
        ("not UTF-8", bad_utf8),
    ];
    for (what, words) in rows {
        check!(PanicLocation::from_words(&words) == None, "{what}");
    }
}

#[test]
fn a_fault_record_survives_as_words() {
    let stacked = FaultRecord {
        frame: Some(FaultFrame {
            pc: 0x0800_1234,
            lr: 0x0800_1201,
            xpsr: 0x0100_0000,
        }),
        sp: 0x2001_FF00,
        cfsr: 0x0000_8200,
        hfsr: 0x4000_0000,
        mmfar: 0xE000_ED34,
        bfar: 0xFFFF_FFF0,
    };
    let overflowed = FaultRecord {
        frame: None,
        sp: 0x1FFF_FFE0,
        cfsr: 0x0000_1000,
        hfsr: 0x4000_0000,
        mmfar: 1,
        bfar: 2,
    };
    // (what, record)
    let rows = [
        ("a stacked frame", stacked),
        ("no frame", overflowed),
        ("every field at its top", largest_fault()),
    ];
    for (what, record) in rows {
        check!(
            FaultRecord::from_words(&record.to_words()) == Some(record),
            "{what}"
        );
    }
}

#[test]
fn a_fault_record_keeps_its_word_layout() {
    let record = FaultRecord {
        frame: Some(FaultFrame {
            pc: 0x0800_1234,
            lr: 0x0800_1201,
            xpsr: 0x0100_0000,
        }),
        sp: 0x2001_FF00,
        cfsr: 0x0000_8200,
        hfsr: 0x4000_0000,
        mmfar: 0xE000_ED34,
        bfar: 0xFFFF_FFF0,
    };
    check!(
        record.to_words()
            == [
                FAULT_MAGIC,
                1,
                0x0800_1234,
                0x0800_1201,
                0x0100_0000,
                0x2001_FF00,
                0x0000_8200,
                0x4000_0000,
                0xE000_ED34,
                0xFFFF_FFF0,
            ]
    );
    let no_frame = FaultRecord {
        frame: None,
        ..record
    };
    check!(no_frame.to_words()[1..5] == [0, 0, 0, 0]);
}

#[test]
fn fault_words_that_hold_no_fault_read_as_none() {
    let valid = largest_fault().to_words();
    let with = |index: usize, value: u32| {
        let mut words = valid;
        words[index] = value;
        words
    };
    // (what, words)
    let rows = [
        ("zeros", [0; FAULT_RECORD_WORDS]),
        ("all ones", [u32::MAX; FAULT_RECORD_WORDS]),
        ("the DFU mark's value", with(0, 0xDF00_B007)),
        ("the panic record's magic", with(0, PANIC_MAGIC)),
        ("magic absent, body valid", with(0, 0)),
        ("frame flag 2", with(1, 2)),
        ("frame flag all ones", with(1, u32::MAX)),
    ];
    for (what, words) in rows {
        check!(FaultRecord::from_words(&words) == None, "{what}");
    }
}

#[test]
fn reset_flags_name_one_cause() {
    let none = ResetFlags::default();
    // (what, flags, cause)
    let rows = [
        ("none", none, ResetCause::Unknown),
        (
            "power-on alone",
            ResetFlags {
                power_on: true,
                ..none
            },
            ResetCause::PowerOn,
        ),
        (
            "brownout alone",
            ResetFlags {
                brownout: true,
                ..none
            },
            ResetCause::Brownout,
        ),
        (
            "pin alone",
            ResetFlags { pin: true, ..none },
            ResetCause::Pin,
        ),
        (
            "software alone",
            ResetFlags {
                software: true,
                ..none
            },
            ResetCause::Software,
        ),
        (
            "watchdog alone",
            ResetFlags {
                watchdog: true,
                ..none
            },
            ResetCause::Watchdog,
        ),
        (
            "window watchdog alone",
            ResetFlags {
                window_watchdog: true,
                ..none
            },
            ResetCause::WindowWatchdog,
        ),
        (
            "low power alone",
            ResetFlags {
                low_power: true,
                ..none
            },
            ResetCause::LowPower,
        ),
        (
            "power-on, as the chip reports it",
            ResetFlags {
                power_on: true,
                brownout: true,
                pin: true,
                ..none
            },
            ResetCause::PowerOn,
        ),
        (
            "brownout and pin",
            ResetFlags {
                brownout: true,
                pin: true,
                ..none
            },
            ResetCause::Brownout,
        ),
        (
            "software and pin",
            ResetFlags {
                software: true,
                pin: true,
                ..none
            },
            ResetCause::Software,
        ),
        (
            "watchdog after a software reset into DFU",
            ResetFlags {
                watchdog: true,
                software: true,
                pin: true,
                ..none
            },
            ResetCause::Watchdog,
        ),
        (
            "window watchdog over software",
            ResetFlags {
                window_watchdog: true,
                software: true,
                pin: true,
                ..none
            },
            ResetCause::WindowWatchdog,
        ),
        (
            "low power and pin",
            ResetFlags {
                low_power: true,
                pin: true,
                ..none
            },
            ResetCause::LowPower,
        ),
        (
            "software over low power",
            ResetFlags {
                software: true,
                low_power: true,
                ..none
            },
            ResetCause::Software,
        ),
        (
            "watchdog over window watchdog",
            ResetFlags {
                watchdog: true,
                window_watchdog: true,
                ..none
            },
            ResetCause::Watchdog,
        ),
        (
            "every flag",
            ResetFlags {
                power_on: true,
                brownout: true,
                pin: true,
                software: true,
                watchdog: true,
                window_watchdog: true,
                low_power: true,
            },
            ResetCause::PowerOn,
        ),
    ];
    for (what, flags, cause) in rows {
        check!(ResetCause::from_flags(flags) == cause, "{what}");
    }
}

#[test]
fn link_health_carries_the_counts_saturating() {
    let received = RouteStats {
        frames: 7,
        decode_errors: 2,
        dropped: 1,
    };
    let link = LinkHealth::new(received, 40, 3);
    check!(
        link == LinkHealth {
            frames_in: 7,
            decode_errors: 2,
            dropped_in: 1,
            frames_out: 40,
            send_errors: 3,
        }
    );
    let huge = RouteStats {
        frames: usize::MAX,
        decode_errors: usize::MAX,
        dropped: usize::MAX,
    };
    let link = LinkHealth::new(huge, u32::MAX, u32::MAX);
    check!(link.frames_in == u32::MAX);
    check!(link.decode_errors == u32::MAX);
    check!(link.dropped_in == u32::MAX);
}

/// A request crosses the link to the host, and the host's reply comes back on the publisher's
/// next tick, as `FcLink` wires them.
#[test]
fn a_request_reaches_the_host_and_its_reply_the_companion() {
    let loopback = Loopback::<16>::new();
    let (mut companion, fc_end) = loopback.split();
    let (rx, tx) = fc_end.into_halves();
    let mut link = FcLink::<16, 8>::new();
    let (mut poller, mut publisher) = link.wire(rx, tx);
    let mut stabilizer = CopterStabilizer::new(CopterStabilizerConfig::default());
    let mut buf = [0u8; MAX_FRAME_LEN];

    let requests = [
        DiagnosticsRequest::Health,
        DiagnosticsRequest::Reboot {
            to_bootloader: true,
        },
    ];
    for request in requests {
        companion
            .send_message(&Uplink::Diagnostics(request), &mut buf)
            .expect("sent");
    }
    poller.poll(&mut stabilizer).expect("polled");
    check!(poller.diagnostics_request() == Some(requests[0]));
    check!(poller.diagnostics_request() == Some(requests[1]));
    check!(poller.diagnostics_request() == None);
    check!(poller.received().frames == 2);

    let health = DiagnosticsReply::Health(largest_report());
    let refused = DiagnosticsReply::Reboot(RebootReply::RefusedArmed);
    check!(poller.reply_diagnostics(health.clone()));
    check!(poller.reply_diagnostics(refused.clone()));

    let (command, state) = (Default::default(), VehicleState::default());
    let setpoint = lapwing::Setpoint::Attitude(Default::default());
    let (control, actuators) = (Default::default(), Default::default());
    let record = lapwing::TelemetryRecord {
        tick: 0,
        time: Duration::ZERO,
        dt: Duration::from_millis(4),
        elapsed: Duration::from_millis(4),
        armed: false,
        command: &command,
        setpoint: &setpoint,
        state: &state,
        control: &control,
        actuators: &actuators,
        saturation: Default::default(),
        failsafe: None,
        flight_mode: Default::default(),
        wind: None,
        landed: None,
        estimator_health: None,
        crashed: false,
    };
    publisher.publish(&record);
    let replies: Vec<_> = core::iter::from_fn(|| {
        companion
            .recv_message::<Downlink>(&mut buf)
            .expect("received")
    })
    .filter_map(|msg| match msg {
        Downlink::Diagnostics(reply) => Some(reply),
        _ => None,
    })
    .collect();
    check!(replies == [health, refused]);
}

#[test]
fn replies_past_a_full_queue_are_dropped() {
    let loopback = Loopback::<16>::new();
    let (_companion, fc_end) = loopback.split();
    let (rx, tx) = fc_end.into_halves();
    let mut link = FcLink::<16, 8>::new();
    let (mut poller, _publisher) = link.wire(rx, tx);
    let reply = DiagnosticsReply::CrashReport(None);
    // The queue holds one fewer than its size of 4.
    let queued: Vec<_> = (0..4)
        .map(|_| poller.reply_diagnostics(reply.clone()))
        .collect();
    check!(queued == [true, true, true, false]);
}

#[test]
fn received_sums_every_poll_and_skips_a_failed_one() {
    let loopback = Loopback::<16>::new();
    let (mut companion, fc_end) = loopback.split();
    let (rx, tx) = fc_end.into_halves();
    let mut link = FcLink::<16, 8>::new();
    let (mut poller, _publisher) = link.wire(rx, tx);
    let mut stabilizer = CopterStabilizer::new(CopterStabilizerConfig::default());
    let mut buf = [0u8; MAX_FRAME_LEN];

    for _ in 0..2 {
        companion
            .send_message(&Uplink::Diagnostics(DiagnosticsRequest::Health), &mut buf)
            .expect("sent");
        poller.poll(&mut stabilizer).expect("polled");
    }
    check!(poller.received().frames == 2);

    let mut link = FcLink::<16, 8>::new();
    let (mut poller, _publisher) = link.wire(FailingLink, FailingLink);
    check!(poller.poll(&mut stabilizer).is_err());
    check!(poller.received() == RouteStats::default());
}

#[test]
fn firmware_version_from_keeps_what_fits() {
    // (case, text, kept)
    let cases = [
        ("unknown", "unknown", "unknown"),
        ("empty", "", ""),
        ("clean", "0123456789", "0123456789"),
        ("exactly full", "0123456789abcdef", "0123456789abcdef"),
        ("dirty", "0123456789-dirty.0a1b2c3d", "0123456789-dirty"),
        (
            "cut inside a character",
            "0123456789abcdeé",
            "0123456789abcde",
        ),
    ];
    for (case, text, kept) in cases {
        check!(firmware_version_from(text).as_str() == kept, "{case}");
    }
}
