use std::net::TcpListener;
use std::thread;

use assert2::check;
use lapwing_link::diagnostics::{
    BusId, CrashReport, EstimatePartId, FaultFrame, FaultRecord, LinkHealth, LogFault,
    PanicLocation, PartHealth, ResetCause, StageHealth, StageId, StoreFailure, StoreSlot, TaskId,
};
use lapwing_link::lapwing::commanders::ArmBlocker;
use lapwing_link::lapwing::estimation::{SensorStats, SensorStatsConfig};
use lapwing_link::{Message, PROTOCOL_VERSION};

use super::*;

/// A healthy sensor row the vehicle is built with.
fn healthy() -> SensorStatus {
    SensorStatus {
        present: true,
        enabled: true,
        healthy: true,
        samples: 2_500,
        unusable: 0,
        since_last_ms: Some(4),
        rate_hz: 250,
    }
}

/// A report with IMU, baro, and mag healthy, GNSS and RC not fitted, and one task and bus.
fn report() -> HealthReport {
    let mut report = HealthReport {
        uptime_ms: 12_345,
        firmware_version: "0123456789".try_into().expect("fits"),
        sensors: SensorStats::new(SensorStatsConfig::default())
            .expect("valid")
            .report(),
        link: LinkHealth {
            frames_in: 10,
            decode_errors: 1,
            dropped_in: 2,
            frames_out: 500,
            send_errors: 3,
        },
        ..HealthReport::default()
    };
    report.sensors.imu = healthy();
    report.sensors.baro = healthy();
    report.sensors.mag = healthy();
    report
        .tasks
        .push(TaskHealth {
            task: TaskId::FlightLoop,
            runs: 3_000,
            target_rate_hz: 250,
            rate_hz: 249.81,
            max_run_us: 950,
            overruns: 4,
            slips: 1,
        })
        .expect("room");
    report
        .buses
        .push(BusHealth {
            bus: BusId::Spi(1),
            transactions: 100,
            errors: 2,
        })
        .expect("room");
    report
}

#[test]
fn unhealthy_means_a_sensor_built_in_that_isnt_healthy() {
    let stale = SensorStatus {
        healthy: false,
        ..healthy()
    };
    let missing = SensorStatus {
        present: false,
        healthy: false,
        samples: 0,
        since_last_ms: None,
        rate_hz: 0,
        ..healthy()
    };
    // (case, change to the healthy report, unhealthy sensors)
    // Sets rows of the report from the stale and missing rows.
    type Change = fn(&mut HealthReport, SensorStatus, SensorStatus);
    let cases: [(&str, Change, &[&str]); 5] = [
        ("all well", |_, _, _| {}, &[]),
        (
            "baro stale",
            |r, stale, _| r.sensors.baro = stale,
            &["baro"],
        ),
        (
            "GNSS required, missing",
            |r, _, missing| r.sensors.gnss = missing,
            &["gnss"],
        ),
        (
            "GNSS missing, not required",
            |r, _, missing| {
                r.sensors.gnss = SensorStatus {
                    enabled: false,
                    ..missing
                }
            },
            &[],
        ),
        (
            "every built-in one",
            |r, stale, missing| {
                r.sensors.imu = stale;
                r.sensors.mag = missing;
                r.sensors.rc = missing;
            },
            &["imu", "mag", "rc"],
        ),
    ];
    for (case, change, expected) in cases {
        let mut report = report();
        change(&mut report, stale, missing);
        check!(unhealthy_sensors(&report) == expected, "{case}");
        let (_, status) = answer(&DiagnosticsReply::Health(report), false);
        let expected_status = if expected.is_empty() {
            ANSWERED
        } else {
            ANSWERED_NO
        };
        check!(status == expected_status, "{case}");
    }
}

#[test]
fn arm_blockers_and_the_estimate_are_shown_not_judged() {
    let mut report = report();
    report.arm_blockers = ArmBlocker::ALL.into_iter().collect();
    let (text, status) = answer(&DiagnosticsReply::Health(report), false);
    check!(status == ANSWERED);
    check!(text.contains(
        "arm blockers: EstimatorTilt, EstimatorHeading, EstimatorVertical, EstimatorHorizontal, \
         Leaning"
    ));
    check!(text.contains("estimate trusted: tilt no, heading no, vertical no, horizontal no"));
}

#[test]
fn health_prints_every_table_and_the_verdict() {
    let mut report = report();
    report.sensors.baro.healthy = false;
    let (text, _) = answer(&DiagnosticsReply::Health(report), false);
    let first = format!("uptime 12.3 s, firmware 0123456789, protocol {PROTOCOL_VERSION}");
    for line in [
        first.as_str(),
        "arm blockers: none",
        "| imu | yes | yes | yes | 2500 | 0 | 4 | 250 |",
        "| gnss | no | no | no | 0 | 0 | — | 0 |",
        "| FlightLoop | 3000 | 250 | 249.81 | 950 | 4 | 1 |",
        "| Spi(1) | 100 | 2 |",
        "link: 10 frames in (1 undecoded, 2 dropped), 500 out (3 send errors)",
    ] {
        check!(text.contains(line), "{line}\n{text}");
    }
    check!(text.ends_with("UNHEALTHY: baro"));
}

#[test]
fn health_without_tasks_or_buses_skips_their_tables() {
    let mut report = report();
    report.tasks.clear();
    report.buses.clear();
    let (text, status) = answer(&DiagnosticsReply::Health(report), false);
    check!(status == ANSWERED);
    check!(!text.contains("| Task |"));
    check!(!text.contains("| Bus |"));
    check!(text.ends_with("healthy"));
}

#[test]
fn health_as_json_carries_the_verdict_and_the_report() {
    let mut report = report();
    report.sensors.gnss.enabled = true;
    report.arm_blockers = [ArmBlocker::EstimatorHeading].into_iter().collect();
    let (text, status) = answer(&DiagnosticsReply::Health(report.clone()), true);
    check!(status == ANSWERED_NO);
    let json: Value = serde_json::from_str(&text).expect("JSON");
    check!(json["healthy"] == false);
    check!(json["unhealthy"] == json!(["gnss"]));
    check!(json["report"]["arm_blockers"] == json!(["EstimatorHeading"]));
    let read: HealthReport = serde_json::from_value(json["report"].clone()).expect("a report");
    check!(read == report);
}

#[test]
fn crash_and_reboot_answers() {
    let panicked = CrashReport {
        panic: Some(PanicLocation::new("src/main.rs", 42, 7)),
        fault: None,
        reset_cause: ResetCause::Software,
    };
    let watchdog = CrashReport {
        panic: None,
        fault: None,
        reset_cause: ResetCause::Watchdog,
    };
    let fault = FaultRecord {
        frame: Some(FaultFrame {
            pc: 0x0800_1234,
            lr: 0x0800_1201,
            xpsr: 0x0100_0000,
        }),
        sp: 0x2001_FF00,
        cfsr: 0x8200,
        hfsr: 0x4000_0000,
        mmfar: 0,
        bfar: 0xFFFF_FFF0,
    };
    let faulted = CrashReport {
        panic: None,
        fault: Some(fault),
        reset_cause: ResetCause::Software,
    };
    let overflowed = CrashReport {
        panic: None,
        fault: Some(FaultRecord {
            frame: None,
            sp: 0x1FFF_FFE0,
            ..fault
        }),
        reset_cause: ResetCause::Software,
    };
    // (case, reply, table text, JSON, status)
    let cases = [
        (
            "no crash report",
            DiagnosticsReply::CrashReport(None),
            "crash report: none kept",
            json!({ "crash": null }),
            ANSWERED,
        ),
        (
            "a panic",
            DiagnosticsReply::CrashReport(Some(panicked)),
            "reset: Software, after a panic at src/main.rs:42:7",
            json!({ "crash": { "panic": { "file": "src/main.rs", "line": 42, "column": 7 }, "fault": null, "reset_cause": "Software" } }),
            ANSWERED,
        ),
        (
            "a watchdog",
            DiagnosticsReply::CrashReport(Some(watchdog)),
            "reset: Watchdog, no panic or fault",
            json!({ "crash": { "panic": null, "fault": null, "reset_cause": "Watchdog" } }),
            ANSWERED,
        ),
        (
            "a fault",
            DiagnosticsReply::CrashReport(Some(faulted)),
            "reset: Software, after a fault: pc 0x08001234, lr 0x08001201, xpsr 0x01000000, sp 0x2001ff00, cfsr 0x00008200, hfsr 0x40000000, mmfar 0x00000000, bfar 0xfffffff0",
            json!({ "crash": { "panic": null, "fault": { "frame": { "pc": 0x0800_1234, "lr": 0x0800_1201, "xpsr": 0x0100_0000 }, "sp": 0x2001_FF00, "cfsr": 0x8200, "hfsr": 0x4000_0000, "mmfar": 0, "bfar": 0xFFFF_FFF0u32 }, "reset_cause": "Software" } }),
            ANSWERED,
        ),
        (
            "a fault with no frame",
            DiagnosticsReply::CrashReport(Some(overflowed)),
            "reset: Software, after a fault: no frame (stack pointer outside the stack), sp 0x1fffffe0, cfsr 0x00008200, hfsr 0x40000000, mmfar 0x00000000, bfar 0xfffffff0",
            json!({ "crash": { "panic": null, "fault": { "frame": null, "sp": 0x1FFF_FFE0, "cfsr": 0x8200, "hfsr": 0x4000_0000, "mmfar": 0, "bfar": 0xFFFF_FFF0u32 }, "reset_cause": "Software" } }),
            ANSWERED,
        ),
        (
            "reboot accepted",
            DiagnosticsReply::Reboot(RebootReply::Accepted),
            "reboot: Accepted",
            json!({ "reboot": "Accepted", "accepted": true }),
            ANSWERED,
        ),
        (
            "reboot refused",
            DiagnosticsReply::Reboot(RebootReply::RefusedArmed),
            "reboot: RefusedArmed",
            json!({ "reboot": "RefusedArmed", "accepted": false }),
            ANSWERED_NO,
        ),
        (
            "reboot unsupported",
            DiagnosticsReply::Reboot(RebootReply::Unsupported),
            "reboot: Unsupported",
            json!({ "reboot": "Unsupported", "accepted": false }),
            ANSWERED_NO,
        ),
    ];
    for (case, reply, text, as_json, status) in cases {
        check!(answer(&reply, false) == (text.to_owned(), status), "{case}");
        let (printed, json_status) = answer(&reply, true);
        let printed: Value = serde_json::from_str(&printed).expect("JSON");
        check!(printed == as_json, "{case}");
        check!(json_status == status, "{case}");
    }
}

#[test]
fn raw_readings_print_or_say_none() {
    use lapwing_link::lapwing::Vec3;
    let full = RawSensors {
        mag_ut: Some(Vec3::new(21.5, -3.25, 44.0)),
        specific_force_mps2: Some(Vec3::new(0.1, 0.0, -9.81)),
        gyro_radps: Some(Vec3::new(0.0012, -0.0034, 0.0)),
        baro_altitude_m: Some(-0.456),
        gnss: Some(GnssSample {
            fix: GnssFix::Fix3d,
            latitude_deg: 47.397_742,
            longitude_deg: 8.545_594,
            height_m: 488.123,
            velocity_ned_mps: Vec3::new(1.25, 2.5, -0.3),
            horizontal_accuracy_m: 0.95,
            vertical_accuracy_m: 1.8,
            speed_accuracy_mps: 0.4,
            satellites: 14,
            age: Duration::ZERO,
        }),
    };
    let (text, status) = answer(&DiagnosticsReply::RawSensors(full), false);
    check!(status == ANSWERED);
    check!(text.contains("mag (µT, board forward right down, uncalibrated): 21.50, -3.25, 44.00"));
    check!(text.contains("accel (m/s², board forward right down, no offset): 0.10, 0.00, -9.81"));
    check!(text.contains("gyro (°/s, board forward right down, bias in): 0.07, -0.19, 0.00"));
    check!(text.contains("baro (m above boot, up): -0.46"));
    check!(text.contains(
        "gnss: 3D, 14 sats, 47.3977420° 8.5455940°, 488.12 m ellipsoid (± 0.95 m horizontal, \
         1.80 m vertical), 1.25, 2.50, -0.30 m/s north east down (± 0.40)"
    ));
    let (text, status) = answer(&DiagnosticsReply::RawSensors(RawSensors::default()), false);
    check!(status == ANSWERED);
    check!(text.matches("none").count() == 5);
    let (text, _) = answer(&DiagnosticsReply::RawSensors(full), true);
    let json: Value = serde_json::from_str(&text).expect("JSON");
    check!(json["raw"]["mag_ut"][0] == 21.5);
    check!(json["raw"]["gnss"]["fix"] == "Fix3d");
    check!(json["raw"]["gnss"]["satellites"] == 14);
    check!(
        json["raw"]["baro_altitude_m"]
            .as_f64()
            .is_some_and(|m| (m + 0.456).abs() < 1e-6)
    );
}

/// A fit over a 48 µT field with hard iron, for the output tests.
fn fitted() -> MagFit {
    let readings: Vec<_> = (0..400)
        .map(|i| {
            let z = 1.0 - 2.0 * (f64::from(i) + 0.5) / 400.0;
            let angle = f64::from(i) * 2.399_963;
            let r = (1.0 - z * z).sqrt();
            Vector3::new(r * angle.cos(), r * angle.sin(), z) * 48.0
                + Vector3::new(12.0, -4.0, 31.0)
        })
        .collect();
    mag_fit::fit(&readings).expect("fits")
}

#[test]
fn mag_cal_prints_the_params_to_apply() {
    let (text, status) = mag_cal_text(&Ok(fitted()), 400, false);
    check!(status == ANSWERED);
    check!(text.contains("400 readings"));
    check!(text.contains("field 48.0 µT"));
    check!(text.contains("check: ok"));
    check!(text.contains("| MAG_HARD_X | 12 |"));
    check!(text.contains("| MAG_SOFT_XX | 1 |"));
    check!(text.ends_with("set and save them with `fc_diag mag-cal --apply`"));
}

#[test]
fn mag_cal_as_json_carries_the_fit() {
    let (text, status) = mag_cal_text(&Ok(fitted()), 400, true);
    check!(status == ANSWERED);
    let json: Value = serde_json::from_str(&text).expect("JSON");
    let fit = &json["fit"];
    check!((fit["hard_iron_ut"][2].as_f64().unwrap_or_default() - 31.0).abs() < 1e-6);
    check!((fit["soft_iron"][1][1].as_f64().unwrap_or_default() - 1.0).abs() < 1e-6);
    check!(fit["samples"] == 400);
    check!((fit["params"]["MAG_HARD_X"].as_f64().unwrap_or_default() - 12.0).abs() < 1e-5);
    check!(fit["check"] == Value::Null);
}

#[test]
fn mag_cal_without_a_fit_exits_1_with_why() {
    let error = Err(FitError::TooFewSamples(12));
    let (text, status) = mag_cal_text(&error, 12, false);
    check!(status == ANSWERED_NO);
    check!(text == "mag-cal: no fit from 12 readings: 12 readings; a fit takes 100");
    let (text, status) = mag_cal_text(&error, 12, true);
    check!(status == ANSWERED_NO);
    let json: Value = serde_json::from_str(&text).expect("JSON");
    check!(json["samples"] == 12);
    let (text, status) = no_magnetometer(true);
    check!(status == ANSWERED_NO);
    check!(text.contains("no magnetometer"));
}

#[test]
fn reads_a_reply_or_the_error_from_a_response() {
    let ok = format!(
        "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n\r\n{}",
        r#"{"Reboot":"Unsupported"}"#
    );
    check!(
        parse_response(&ok).expect("a reply") == DiagnosticsReply::Reboot(RebootReply::Unsupported)
    );

    // (case, response, expected error)
    let cases = [
        (
            "no flight controller",
            "HTTP/1.1 503 Service Unavailable\r\n\r\n{\"error\":\"no flight controller on the link\"}",
            "HTTP 503: no flight controller on the link",
        ),
        (
            "no reason",
            "HTTP/1.1 405 Method Not Allowed\r\n\r\n",
            "HTTP 405: no reason given",
        ),
        (
            "cut off",
            "HTTP/1.1 200 OK\r\n",
            "bad response from the bridge: no end to the head",
        ),
        (
            "no status",
            "garbage\r\n\r\n",
            "bad response from the bridge: no status code",
        ),
        (
            "not a reply",
            "HTTP/1.1 200 OK\r\n\r\n{\"other\":1}",
            "bad response from the bridge: ",
        ),
    ];
    for (case, response, error) in cases {
        let got = parse_response(response).expect_err(case).to_string();
        check!(got.starts_with(error), "{case}: {got}");
    }
}

#[test]
fn a_failed_request_exits_3_with_why() {
    let http = AskError::Http {
        status: 504,
        why: "the flight controller didn't reply within 2000 ms".to_owned(),
    };
    check!(
        failure(&http, false)
            == (
                "fc_diag: HTTP 504: the flight controller didn't reply within 2000 ms".to_owned(),
                NO_ANSWER
            )
    );
    let (text, status) = failure(&http, true);
    check!(status == NO_ANSWER);
    let json: Value = serde_json::from_str(&text).expect("JSON");
    check!(json["http_status"] == 504);
    check!(json["error"] == "HTTP 504: the flight controller didn't reply within 2000 ms");

    let bad = AskError::BadResponse("x".to_owned());
    let (text, _) = failure(&bad, true);
    let json: Value = serde_json::from_str(&text).expect("JSON");
    check!(json["http_status"] == Value::Null);
}

/// A one-shot server answering `response`; returns its address and the request it got.
fn bridge(response: &'static str) -> (String, thread::JoinHandle<String>) {
    let listener = TcpListener::bind("127.0.0.1:0").expect("binds");
    let addr = listener.local_addr().expect("bound").to_string();
    let served = thread::spawn(move || {
        let (mut stream, _) = listener.accept().expect("a client");
        let mut request = Vec::new();
        let mut byte = [0u8; 1];
        while !request.ends_with(b"\r\n\r\n") {
            stream.read_exact(&mut byte).expect("a request");
            request.push(byte[0]);
        }
        stream.write_all(response.as_bytes()).expect("answers");
        String::from_utf8_lossy(&request).into_owned()
    });
    (addr, served)
}

#[test]
fn asks_the_bridge_on_each_route() {
    let timeout = Duration::from_secs(2);
    // (request, expected request line)
    let cases = [
        (Request::Health, "GET /diagnostics/health HTTP/1.1"),
        (Request::Crash, "GET /diagnostics/crash HTTP/1.1"),
        (Request::Raw, "GET /diagnostics/raw-sensors HTTP/1.1"),
        (
            Request::MagCal {
                duration_s: 60,
                rate_hz: 20,
                apply: false,
            },
            "GET /diagnostics/raw-sensors HTTP/1.1",
        ),
        (Request::Reboot, "POST /diagnostics/reboot HTTP/1.1"),
        (Request::Dfu, "POST /diagnostics/dfu HTTP/1.1"),
        (Request::Params, "GET /diagnostics/params HTTP/1.1"),
        (
            Request::ParamsSave,
            "POST /diagnostics/params/save HTTP/1.1",
        ),
        (
            Request::ParamsErase,
            "POST /diagnostics/params/erase HTTP/1.1",
        ),
        (Request::Log, "GET /diagnostics/log HTTP/1.1"),
        (
            Request::Stages { reset: false },
            "GET /diagnostics/stages HTTP/1.1",
        ),
        (
            Request::Stages { reset: true },
            "POST /diagnostics/stages/reset HTTP/1.1",
        ),
    ];
    for (request, line) in cases {
        let (addr, served) = bridge("HTTP/1.1 200 OK\r\n\r\n{\"CrashReport\":null}");
        check!(
            ask(Via::Bridge(&addr), request, timeout).ok()
                == Some(DiagnosticsReply::CrashReport(None))
        );
        let got = served.join().expect("server");
        check!(got.starts_with(line), "{request:?}: {got}");
    }
}

#[test]
fn an_unreachable_bridge_is_an_io_error() {
    // Bound, then closed: nothing listens there.
    let addr = TcpListener::bind("127.0.0.1:0")
        .expect("binds")
        .local_addr()
        .expect("bound")
        .to_string();
    let error =
        ask(Via::Bridge(&addr), Request::Health, Duration::from_secs(2)).expect_err("refused");
    check!(matches!(error, AskError::Io { .. }));
    check!(
        error
            .to_string()
            .starts_with(&format!("bridge at {addr}: "))
    );
}

#[test]
fn each_command_asks_its_link_request() {
    // (command, request on the link)
    let cases = [
        (Request::Health, DiagnosticsRequest::Health),
        (Request::Crash, DiagnosticsRequest::CrashReport),
        (Request::Raw, DiagnosticsRequest::RawSensors),
        (
            Request::MagCal {
                duration_s: 60,
                rate_hz: 20,
                apply: false,
            },
            DiagnosticsRequest::RawSensors,
        ),
        (
            Request::Reboot,
            DiagnosticsRequest::Reboot {
                to_bootloader: false,
            },
        ),
        (
            Request::Dfu,
            DiagnosticsRequest::Reboot {
                to_bootloader: true,
            },
        ),
        (Request::Params, DiagnosticsRequest::ParamStore),
        (Request::ParamsSave, DiagnosticsRequest::SaveParams),
        (Request::ParamsErase, DiagnosticsRequest::EraseParams),
        (Request::Log, DiagnosticsRequest::FlightLog),
        (
            Request::Stages { reset: false },
            DiagnosticsRequest::StageTiming,
        ),
        (
            Request::Stages { reset: true },
            DiagnosticsRequest::StageTimingReset,
        ),
    ];
    for (command, request) in cases {
        check!(command.link_request() == Some(request), "{command:?}");
    }
    for command in [
        Request::Arm { hold_s: 120 },
        Request::Disarm { force: None },
    ] {
        check!(
            command.link_request() == None,
            "{command:?}: the pilot's only"
        );
    }
}

#[test]
fn a_reply_answers_only_its_own_kind() {
    let replies = [
        DiagnosticsReply::Health(report()),
        DiagnosticsReply::CrashReport(None),
        DiagnosticsReply::RawSensors(RawSensors::default()),
        DiagnosticsReply::Reboot(RebootReply::Accepted),
        DiagnosticsReply::ParamStore(None),
        DiagnosticsReply::SaveParams(StoreReply::Started),
        DiagnosticsReply::EraseParams(StoreReply::Started),
        DiagnosticsReply::FlightLog(FlightLogStatus::unsupported()),
        DiagnosticsReply::StageTiming(None),
    ];
    let requests = [
        DiagnosticsRequest::Health,
        DiagnosticsRequest::CrashReport,
        DiagnosticsRequest::RawSensors,
        DiagnosticsRequest::Reboot {
            to_bootloader: true,
        },
        DiagnosticsRequest::ParamStore,
        DiagnosticsRequest::SaveParams,
        DiagnosticsRequest::EraseParams,
        DiagnosticsRequest::FlightLog,
        DiagnosticsRequest::StageTiming,
    ];
    for (i, reply) in replies.iter().enumerate() {
        for (j, request) in requests.iter().enumerate() {
            check!(
                answers(reply, *request) == (i == j),
                "{reply:?} for {request:?}"
            );
        }
    }
    // A reset is answered with the timing as it stood: the stage timing reply, and no other.
    for reply in &replies {
        check!(
            answers(reply, DiagnosticsRequest::StageTimingReset)
                == matches!(reply, DiagnosticsReply::StageTiming(_)),
            "{reply:?}"
        );
    }
}

#[test]
fn serial_replaces_the_bridge() {
    let args =
        Args::try_parse_from(["fc_diag", "--serial", "/dev/ttyACM0", "dfu"]).expect("parses");
    check!(matches!(
        args.via(),
        Via::Serial {
            path: "/dev/ttyACM0",
            baud: SERIAL_BAUD
        }
    ));
    let args = Args::try_parse_from(["fc_diag", "dfu"]).expect("parses");
    check!(matches!(args.via(), Via::Bridge("127.0.0.1:14580")));
    let both = [
        "fc_diag",
        "--serial",
        "/dev/ttyACM0",
        "--bridge",
        "1.2.3.4:5",
        "dfu",
    ];
    check!(Args::try_parse_from(both).err().map(|e| e.exit_code()) == Some(2));
}

/// The baud rate a pseudo-terminal opens at: macOS can't set one's speed (`ENOTTY`), and
/// `serialport` leaves it alone at 0.
#[cfg(unix)]
const PTY_BAUD: u32 = if cfg!(target_os = "macos") {
    0
} else {
    921_600
};

/// A board on a pseudo-terminal's main end: the path of the other end, for `ask_serial`.
#[cfg(unix)]
fn pty_board() -> (serialport::TTYPort, String) {
    use serialport::SerialPort;

    let (mut board, other) = serialport::TTYPort::pair().expect("pseudo-terminal pair");
    board
        .set_timeout(Duration::from_millis(50))
        .expect("timeout set");
    let path = other.name().expect("named end");
    (board, path)
}

#[cfg(unix)]
#[test]
fn asks_the_board_on_the_serial_port() {
    let (mut board, path) = pty_board();
    let answered = thread::spawn(move || {
        // The request: one frame, ending at its zero byte.
        let mut written = Vec::new();
        let mut chunk = [0u8; 64];
        let start = Instant::now();
        while !written.ends_with(&[0]) && start.elapsed() < Duration::from_secs(5) {
            if let Ok(n) = board.read(&mut chunk) {
                written.extend_from_slice(&chunk[..n]);
            }
        }
        let request = Uplink::decode(&mut written);
        let mut buf = [0u8; MAX_FRAME_LEN];
        // A frame that doesn't decode (a board on another protocol version, line noise) comes
        // first: the reply, one byte changed, so its CRC fails.
        let reply = Downlink::Diagnostics(DiagnosticsReply::Reboot(RebootReply::Accepted));
        let len = reply.encode(&mut buf).expect("encoded");
        let changed = buf[..len - 1]
            .iter()
            .position(|&byte| byte > 1)
            .expect("a byte that stays nonzero");
        buf[changed] ^= 1;
        board.write_all(&buf[..len]).expect("written");
        // Telemetry and an earlier request's late reply come next; both are skipped.
        for reply in [
            Downlink::Status("streaming".try_into().expect("fits")),
            Downlink::Diagnostics(DiagnosticsReply::CrashReport(None)),
            Downlink::Diagnostics(DiagnosticsReply::Reboot(RebootReply::Accepted)),
        ] {
            let len = reply.encode(&mut buf).expect("encoded");
            board.write_all(&buf[..len]).expect("written");
        }
        // Held open until the reply is read: closing the main end hangs up the other.
        thread::sleep(Duration::from_millis(500));
        request
    });
    let reply = ask_serial(&path, PTY_BAUD, Request::Dfu, Duration::from_secs(5));
    check!(reply.ok() == Some(DiagnosticsReply::Reboot(RebootReply::Accepted)));
    let request = answered.join().expect("board");
    check!(
        request
            == Ok(Uplink::Diagnostics(DiagnosticsRequest::Reboot {
                to_bootloader: true
            }))
    );
}

#[cfg(unix)]
#[test]
fn a_silent_board_is_no_answer() {
    let (_board, path) = pty_board();
    let timeout = Duration::from_millis(300);
    let error = ask_serial(&path, PTY_BAUD, Request::Health, timeout).expect_err("silent");
    check!(matches!(error, AskError::Silent { .. }));
    check!(failure(&error, false).1 == NO_ANSWER);
    check!(error.to_string() == format!("no reply on {path} within {timeout:?}"));
}

#[test]
fn a_missing_port_is_a_serial_error() {
    let path = "/dev/lapwing-no-such-port";
    let error = ask(
        Via::Serial {
            path,
            baud: SERIAL_BAUD,
        },
        Request::Health,
        Duration::from_secs(1),
    )
    .expect_err("missing");
    check!(matches!(error, AskError::Serial { .. }));
    check!(
        error
            .to_string()
            .starts_with(&format!("serial port {path}: "))
    );
    check!(failure(&error, false).1 == NO_ANSWER);
}

#[test]
fn takes_only_a_positive_finite_timeout() {
    // (input, accepted as)
    let cases = [
        ("5", Some(Duration::from_secs(5))),
        ("0.25", Some(Duration::from_millis(250))),
        (" 2 ", Some(Duration::from_secs(2))),
        ("0", None),
        ("-0", None),
        ("-1", None),
        ("1e-12", None),
        ("nan", None),
        ("inf", None),
        ("1e30", None),
        ("soon", None),
    ];
    for (input, accepted) in cases {
        check!(parse_timeout(input).ok() == accepted, "{input}");
    }
}

#[test]
fn a_bad_timeout_is_a_usage_error() {
    for timeout in ["0", "nan", "-1"] {
        let parsed = Args::try_parse_from(["fc_diag", "--timeout-s", timeout, "health"]);
        let error = parsed.err().expect("refused");
        check!(error.exit_code() == 2, "{timeout}");
    }
    let parsed = Args::try_parse_from(["fc_diag", "--timeout-s", "1.5", "health"]).expect("parses");
    check!(parsed.timeout == Duration::from_millis(1500));
    check!(parsed.command == Request::Health);
}

#[test]
fn board_check_reads_the_attitude_from_the_pilot_status() {
    let status = serde_json::json!({
        "fc": null,
        "attitude": {"roll_deg": -2.5, "pitch_deg": 1.0, "heading_deg": 270.0},
    });
    check!(
        bench::status_attitude(&status)
            == Some(board_check::Attitude {
                roll_deg: -2.5,
                pitch_deg: 1.0,
                heading_deg: 270.0,
            })
    );
    for status in [
        serde_json::json!({"attitude": null}),
        serde_json::json!({}),
        serde_json::json!({"attitude": {"roll_deg": 1.0, "pitch_deg": 1.0}}),
        serde_json::json!({"attitude": {"roll_deg": "1", "pitch_deg": 1.0, "heading_deg": 0.0}}),
    ] {
        check!(bench::status_attitude(&status).is_none(), "{status}");
    }
}

#[test]
fn board_check_exits_by_its_verdict_with_checks_and_passed_in_json() {
    let pass = board_check::Row {
        check: "a".to_owned(),
        verdict: board_check::Verdict::Pass,
        value: "1".to_owned(),
        band: "1".to_owned(),
        source: "s",
    };
    let fail = board_check::Row {
        check: "b".to_owned(),
        verdict: board_check::Verdict::Fail,
        ..pass.clone()
    };
    let (text, status) = board_check_answer(std::slice::from_ref(&pass), true);
    check!(status == ANSWERED);
    let json: serde_json::Value = serde_json::from_str(&text).expect("JSON");
    check!(json["passed"] == true);
    check!(json["checks"][0]["check"] == "a");
    check!(json["checks"][0]["verdict"] == "pass");
    let (text, status) = board_check_answer(&[pass.clone(), fail], true);
    check!(status == ANSWERED_NO);
    let json: serde_json::Value = serde_json::from_str(&text).expect("JSON");
    check!(json["passed"] == false);
    check!(json["checks"][1]["verdict"] == "fail");
    let (text, status) = board_check_answer(&[pass], false);
    check!(status == ANSWERED);
    check!(text.ends_with("board check passed"), "{text}");
}

#[test]
fn board_check_takes_one_pose_and_its_timeout() {
    let parsed = Args::try_parse_from([
        "fc_diag",
        "board-check",
        "--pose",
        "right-edge-up",
        "--pose-timeout-s",
        "45",
    ])
    .expect("parses");
    check!(
        parsed.command
            == Request::BoardCheck {
                auto: false,
                gnss: false,
                pose: Some(board_check::PoseStep::RightEdgeUp),
                pose_timeout: Duration::from_secs(45),
            }
    );
    let parsed = Args::try_parse_from(["fc_diag", "board-check"]).expect("parses");
    check!(
        parsed.command
            == Request::BoardCheck {
                auto: false,
                gnss: false,
                pose: None,
                pose_timeout: Duration::from_secs(20),
            }
    );
    // A pose is one guided step: `--auto` skips them, and `--gnss` belongs to the full suite.
    for refused in [
        ["fc_diag", "board-check", "--pose", "flat", "--auto"],
        ["fc_diag", "board-check", "--pose", "flat", "--gnss"],
        ["fc_diag", "board-check", "--pose", "sideways", "--json"],
        ["fc_diag", "board-check", "--pose-timeout-s", "0", "--auto"],
        // Shorter than the 1 s hold: no pose could pass.
        [
            "fc_diag",
            "board-check",
            "--pose-timeout-s",
            "0.9",
            "--auto",
        ],
    ] {
        let error = Args::try_parse_from(refused).err().expect("refused");
        check!(error.exit_code() == 2, "{refused:?}");
    }
}

fn loaded() -> ParamStoreStatus {
    ParamStoreStatus {
        boot: StoreBoot::Loaded {
            slot: StoreSlot::B,
            sequence: 7,
            stored: 3,
            applied: 2,
            unknown: 1,
            rejected: 0,
        },
        activity: StoreActivity::Saved {
            sequence: 8,
            stored: 4,
        },
    }
}

#[test]
fn params_prints_the_store_or_says_there_is_none() {
    let (text, status) = answer(&DiagnosticsReply::ParamStore(Some(loaded())), false);
    check!(status == ANSWERED);
    check!(
        text == "boot: loaded sector B, sequence 7: 3 stored, 2 applied, 1 unknown, 0 rejected\n\
                 last: saved sequence 8, 4 params changed from their defaults"
    );
    let empty = ParamStoreStatus {
        boot: StoreBoot::Empty,
        activity: StoreActivity::Idle,
    };
    let (text, _) = answer(&DiagnosticsReply::ParamStore(Some(empty)), false);
    check!(text == "boot: empty: the firmware's defaults\nlast: no save or erase since boot");
    let (text, status) = answer(&DiagnosticsReply::ParamStore(None), false);
    check!(status == ANSWERED);
    check!(text.starts_with("no param store"));

    let (text, _) = answer(&DiagnosticsReply::ParamStore(Some(loaded())), true);
    let json: Value = serde_json::from_str(&text).expect("JSON");
    check!(json["store"]["boot"]["Loaded"]["sequence"] == 7);
    check!(json["store"]["activity"]["Saved"]["stored"] == 4);
    let (text, _) = answer(&DiagnosticsReply::ParamStore(None), true);
    check!(text == r#"{"store":null}"#);
}

#[test]
fn a_save_or_erase_exits_0_only_once_done() {
    let saved = Some(StoreActivity::Saved {
        sequence: 1,
        stored: 2,
    });
    let failed = Some(StoreActivity::Failed(StoreFailure::Erase));
    // (command, its reply, the store's last state, exit status, text)
    let rows = [
        (
            Request::ParamsSave,
            StoreReply::Started,
            saved,
            ANSWERED,
            "Started: saved sequence 1, 2 params changed from their defaults",
        ),
        (
            Request::ParamsErase,
            StoreReply::Started,
            Some(StoreActivity::Erased),
            ANSWERED,
            "Started: erased: the next boot flies the defaults",
        ),
        (
            Request::ParamsSave,
            StoreReply::Started,
            failed,
            ANSWERED_NO,
            "Started: failed: Erase",
        ),
        (
            Request::ParamsSave,
            StoreReply::Started,
            Some(StoreActivity::Saving),
            ANSWERED_NO,
            "Started: saving",
        ),
        (
            Request::ParamsErase,
            StoreReply::Started,
            saved,
            ANSWERED_NO,
            "Started: saved sequence 1, 2 params changed from their defaults",
        ),
        (
            Request::ParamsSave,
            StoreReply::RefusedArmed,
            None,
            ANSWERED_NO,
            "RefusedArmed",
        ),
        (
            Request::ParamsErase,
            StoreReply::Busy,
            None,
            ANSWERED_NO,
            "Busy",
        ),
        (
            Request::ParamsSave,
            StoreReply::Failed(StoreFailure::TooLarge),
            None,
            ANSWERED_NO,
            "Failed(TooLarge)",
        ),
        (
            Request::ParamsSave,
            StoreReply::Unsupported,
            None,
            ANSWERED_NO,
            "Unsupported",
        ),
    ];
    for (command, reply, activity, status, text) in rows {
        let label = format!("{command:?} {reply:?} {activity:?}");
        let (got, got_status) = store_text(command, reply, activity, false);
        check!(got == text, "{label}");
        check!(got_status == status, "{label}");
        let (json, _) = store_text(command, reply, activity, true);
        let json: Value = serde_json::from_str(&json).expect("JSON");
        check!(json["done"] == (status == ANSWERED), "{label}");
        check!(
            json["reply"] == serde_json::to_value(reply).expect("JSON"),
            "{label}"
        );
    }
}

#[test]
fn a_bare_save_or_erase_reply_says_whether_it_started() {
    let (text, status) = answer(&DiagnosticsReply::SaveParams(StoreReply::Started), false);
    check!((text.as_str(), status) == ("Started", ANSWERED));
    let (text, status) = answer(&DiagnosticsReply::EraseParams(StoreReply::Busy), true);
    check!(status == ANSWERED_NO);
    check!(text == r#"{"activity":null,"done":false,"reply":"Busy"}"#);
}

/// A server answering each of `responses` in turn, one connection each.
fn bridge_answering(responses: Vec<String>) -> String {
    let listener = TcpListener::bind("127.0.0.1:0").expect("binds");
    let addr = listener.local_addr().expect("bound").to_string();
    thread::spawn(move || {
        for response in responses {
            let (mut stream, _) = listener.accept().expect("a client");
            let mut request = Vec::new();
            let mut byte = [0u8; 1];
            while !request.ends_with(b"\r\n\r\n") {
                stream.read_exact(&mut byte).expect("a request");
                request.push(byte[0]);
            }
            stream.write_all(response.as_bytes()).expect("answers");
        }
    });
    addr
}

fn ok(reply: &DiagnosticsReply) -> String {
    format!(
        "HTTP/1.1 200 OK\r\n\r\n{}",
        serde_json::to_string(reply).expect("JSON")
    )
}

fn store(activity: StoreActivity) -> DiagnosticsReply {
    DiagnosticsReply::ParamStore(Some(ParamStoreStatus {
        boot: StoreBoot::Empty,
        activity,
    }))
}

#[test]
fn params_save_waits_through_the_save_and_a_busy_bridge() {
    let addr = bridge_answering(vec![
        ok(&DiagnosticsReply::SaveParams(StoreReply::Started)),
        ok(&store(StoreActivity::Saving)),
        "HTTP/1.1 409 Conflict\r\n\r\n{\"error\":\"busy\"}".to_owned(),
        ok(&store(StoreActivity::Saved {
            sequence: 3,
            stored: 1,
        })),
    ]);
    let args = Args::try_parse_from(["fc_diag", "--bridge", &addr, "params-save"]).expect("parses");
    let (text, status) = store_action(&args);
    check!(status == ANSWERED, "{text}");
    check!(text == "Started: saved sequence 3, 1 params changed from their defaults");
}

#[test]
fn params_erase_gives_up_after_the_wait() {
    let mut responses = vec![ok(&DiagnosticsReply::EraseParams(StoreReply::Started))];
    responses.extend((0..20).map(|_| ok(&store(StoreActivity::Erasing))));
    let addr = bridge_answering(responses);
    let args = Args::try_parse_from([
        "fc_diag",
        "--bridge",
        &addr,
        "--store-wait-s",
        "0.6",
        "--json",
        "params-erase",
    ])
    .expect("parses");
    let (text, status) = store_action(&args);
    check!(status == ANSWERED_NO);
    let json: Value = serde_json::from_str(&text).expect("JSON");
    check!(json["activity"] == "Erasing");
    check!(json["done"] == false);
}

#[test]
fn params_save_reports_a_refusal_or_no_answer_at_once() {
    let addr = bridge_answering(vec![ok(&DiagnosticsReply::SaveParams(
        StoreReply::RefusedArmed,
    ))]);
    let args = Args::try_parse_from(["fc_diag", "--bridge", &addr, "params-save"]).expect("parses");
    check!(store_action(&args) == ("RefusedArmed".to_owned(), ANSWERED_NO));

    let addr = bridge_answering(vec![ok(&DiagnosticsReply::ParamStore(None))]);
    let args = Args::try_parse_from(["fc_diag", "--bridge", &addr, "params-save"]).expect("parses");
    check!(store_action(&args).1 == NO_ANSWER);

    let addr = bridge_answering(vec![
        "HTTP/1.1 503 Service Unavailable\r\n\r\n{}".to_owned(),
    ]);
    let args =
        Args::try_parse_from(["fc_diag", "--bridge", &addr, "params-erase"]).expect("parses");
    check!(store_action(&args).1 == NO_ANSWER);
}

/// A log written since boot: file 42, its counters set.
fn logging() -> FlightLogStatus {
    FlightLogStatus {
        state: LogState::Logging,
        file_number: Some(42),
        bytes_written: 1_234_567,
        frames_dropped: 0,
        write_errors: 0,
        ring_high_water_bytes: 9_000,
        ring_capacity_bytes: 131_071,
        longest_write_ms: 18,
        longest_create_ms: 9,
    }
}

/// `log` exits 0 only for a log ready or logging with no frame dropped and no write failed: a
/// log cut short by a write error reads ready again after the next probe.
#[test]
fn log_exits_0_only_when_ready_or_logging_without_drops() {
    let with = |state, frames_dropped| FlightLogStatus {
        state,
        frames_dropped,
        ..logging()
    };
    let after_a_failed_write = FlightLogStatus {
        write_errors: 1,
        ..with(LogState::Ready, 0)
    };
    // (case, status, exit status)
    let rows = [
        ("logging", with(LogState::Logging, 0), ANSWERED),
        ("ready", with(LogState::Ready, 0), ANSWERED),
        (
            "logging, a frame dropped",
            with(LogState::Logging, 1),
            ANSWERED_NO,
        ),
        (
            "ready, frames dropped before",
            with(LogState::Ready, 3),
            ANSWERED_NO,
        ),
        ("no card", with(LogState::NoCard, 0), ANSWERED_NO),
        ("full", with(LogState::Full, 0), ANSWERED_NO),
        (
            "an error",
            with(LogState::Error(LogFault::Write), 0),
            ANSWERED_NO,
        ),
        ("unsupported", FlightLogStatus::unsupported(), ANSWERED_NO),
        (
            "ready after a log cut short",
            after_a_failed_write,
            ANSWERED_NO,
        ),
    ];
    for (case, status, exit) in rows {
        let (_, got) = answer(&DiagnosticsReply::FlightLog(status), false);
        check!(got == exit, "{case}");
        let (text, got) = answer(&DiagnosticsReply::FlightLog(status), true);
        check!(got == exit, "{case}: json");
        let json: Value = serde_json::from_str(&text).expect("JSON");
        check!(json["ok"] == (exit == ANSWERED), "{case}");
    }
}

#[test]
fn log_prints_the_state_the_file_and_the_counters() {
    let (text, _) = answer(&DiagnosticsReply::FlightLog(logging()), false);
    check!(
        text == "log: logging\nfile L0000042.LOG, 1234567 bytes\nsince boot: 0 frames dropped, \
                 0 write errors, ring high water 9000 of 131071 bytes, longest write 18 ms, longest create 9 ms\nok"
    );
    // (state, first line)
    let rows = [
        (
            LogState::Unsupported,
            "log: unsupported: no on-board log (a simulator, a HIL build)",
        ),
        (LogState::NoCard, "log: no card"),
        (LogState::Ready, "log: ready: the next arming starts a log"),
        (LogState::Full, "log: card full"),
        (LogState::Error(LogFault::Sync), "log: error: Sync failed"),
    ];
    for (state, first) in rows {
        let status = FlightLogStatus {
            state,
            file_number: None,
            ..logging()
        };
        let (text, _) = answer(&DiagnosticsReply::FlightLog(status), false);
        let lines: Vec<_> = text.lines().collect();
        check!(lines[0] == first);
        check!(lines[1] == "no log file since boot");
    }

    let (text, _) = answer(&DiagnosticsReply::FlightLog(logging()), true);
    let json: Value = serde_json::from_str(&text).expect("JSON");
    check!(json["log"]["state"] == "Logging");
    check!(json["log"]["file_number"] == 42);
    check!(json["log"]["frames_dropped"] == 0);
    let (text, _) = answer(
        &DiagnosticsReply::FlightLog(FlightLogStatus {
            state: LogState::Error(LogFault::Create),
            ..logging()
        }),
        true,
    );
    let json: Value = serde_json::from_str(&text).expect("JSON");
    check!(json["log"]["state"]["Error"] == "Create");
}

/// A board's stages: a 2,000 µs longest tick, 1,900 µs of it in stages, 100 µs untimed; of the
/// `Estimate` stage's 700 µs in it, 660 µs in the estimator's parts and 40 µs in the sensors.
fn timing() -> StageTiming {
    let row = |stage, mean_run_us, max_run_us, in_worst_tick_us| StageHealth {
        stage,
        mean_run_us,
        max_run_us,
        in_worst_tick_us,
    };
    let stages = [
        row(StageId::Wait, 40.3, 300, 100),
        row(StageId::Link, 20.0, 1_000, 900),
        row(StageId::Estimate, 400.0, 800, 700),
        row(StageId::Control, 150.5, 250, 150),
        row(StageId::Telemetry, 60.0, 90, 50),
    ];
    let part = |part, runs, mean_run_us, max_run_us, in_worst_tick_us| PartHealth {
        part,
        runs,
        mean_run_us,
        max_run_us,
        in_worst_tick_us,
    };
    let parts = [
        part(EstimatePartId::Start, 0, 0.0, 0, 0),
        part(EstimatePartId::Predict, 15_000, 250.2, 580, 260),
        part(EstimatePartId::Baro, 7_500, 160.0, 330, 100),
        part(EstimatePartId::Mag, 1_500, 150.0, 320, 90),
        part(EstimatePartId::GnssPosition, 300, 340.5, 700, 120),
        part(EstimatePartId::GnssVelocity, 300, 300.0, 600, 80),
        part(EstimatePartId::Output, 15_000, 9.0, 15, 10),
    ];
    StageTiming {
        ticks: 15_000,
        worst_tick_us: 2_000,
        stages: lapwing_link::heapless::Vec::from_array(stages),
        estimate_parts: lapwing_link::heapless::Vec::from_array(parts),
    }
}

/// [`timing`] without the estimator's parts: a host that doesn't time them.
fn timing_without_parts() -> StageTiming {
    StageTiming {
        estimate_parts: lapwing_link::heapless::Vec::new(),
        ..timing()
    }
}

#[test]
fn stages_print_each_stage_and_its_share_of_the_longest_tick() {
    let (text, status) = answer(&DiagnosticsReply::StageTiming(Some(timing())), false);
    check!(status == ANSWERED);
    check!(
        text == "15000 ticks, longest 2000 µs\n\n\
                 | Stage | Mean (µs) | Max (µs) | In longest tick (µs) | Of longest tick (%) |\n\
                 |---|---:|---:|---:|---:|\n\
                 | Wait | 40.3 | 300 | 100 | 5.0 |\n\
                 | Link | 20.0 | 1000 | 900 | 45.0 |\n\
                 | Estimate | 400.0 | 800 | 700 | 35.0 |\n\
                 | Control | 150.5 | 250 | 150 | 7.5 |\n\
                 | Telemetry | 60.0 | 90 | 50 | 2.5 |\n\
                 | untimed | | | 100 | 5.0 |\n\
                 \n\
                 | Estimate part | Runs | Mean per run (µs) | Max (µs) | In longest tick (µs) | Of longest tick (%) |\n\
                 |---|---:|---:|---:|---:|---:|\n\
                 | Predict | 15000 | 250.2 | 580 | 260 | 13.0 |\n\
                 | Baro | 7500 | 160.0 | 330 | 100 | 5.0 |\n\
                 | Mag | 1500 | 150.0 | 320 | 90 | 4.5 |\n\
                 | GnssPosition | 300 | 340.5 | 700 | 120 | 6.0 |\n\
                 | GnssVelocity | 300 | 300.0 | 600 | 80 | 4.0 |\n\
                 | Output | 15000 | 9.0 | 15 | 10 | 0.5 |\n\
                 | Sensors | | | | 40 | 2.0 |"
    );

    let (text, status) = answer(&DiagnosticsReply::StageTiming(Some(timing())), true);
    check!(status == ANSWERED);
    let json: Value = serde_json::from_str(&text).expect("JSON");
    check!(json["untimed_us"] == 100);
    check!(json["sensors_us"] == 40);
    check!(json["reset"] == false);
    // A part that never ran is left out of the table, not the JSON.
    check!(json["stages"]["estimate_parts"][0]["part"] == "Start");
    check!(json["stages"]["estimate_parts"][0]["runs"] == 0);
    check!(json["stages"]["estimate_parts"][1]["part"] == "Predict");
    check!(json["stages"]["estimate_parts"][1]["runs"] == 15_000);
    check!(json["stages"]["worst_tick_us"] == 2_000);
    check!(json["stages"]["stages"][2]["stage"] == "Estimate");
    check!(json["stages"]["stages"][2]["in_worst_tick_us"] == 700);
}

#[test]
fn stages_without_parts_print_no_parts_table() {
    let (text, status) = answer(
        &DiagnosticsReply::StageTiming(Some(timing_without_parts())),
        false,
    );
    check!(status == ANSWERED);
    check!(text.ends_with("| untimed | | | 100 | 5.0 |"));
    check!(!text.contains("Estimate part"));
    let (text, _) = answer(
        &DiagnosticsReply::StageTiming(Some(timing_without_parts())),
        true,
    );
    let json: Value = serde_json::from_str(&text).expect("JSON");
    check!(json["sensors_us"].is_null());
}

/// Parts without an `Estimate` stage to split are listed with no `Sensors` row.
#[test]
fn parts_without_an_estimate_stage_have_no_sensors_row() {
    let mut no_estimate = timing();
    no_estimate
        .stages
        .retain(|stage| stage.stage != StageId::Estimate);
    check!(sensors_us(&no_estimate).is_none());
    let text = stages_text(Some(&no_estimate));
    check!(text.ends_with("| Output | 15000 | 9.0 | 15 | 10 | 0.5 |"));
}

/// Parts that add up past the `Estimate` stage (each rounded down apart) leave no sensors time.
#[test]
fn parts_past_the_estimate_stage_leave_no_sensors_time() {
    let mut over = timing();
    over.stages[2].in_worst_tick_us = 600;
    check!(sensors_us(&over) == Some(0));
    check!(sensors_us(&timing()) == Some(40));
}

#[test]
fn a_reset_says_so_and_shows_the_timing_as_it_stood() {
    let (text, status) = stages_answer(Some(&timing()), true, false);
    check!(status == ANSWERED);
    check!(text.starts_with("reset: the counts start over; as they stood:\n\n15000 ticks"));
    let (text, status) = stages_answer(Some(&timing()), true, true);
    check!(status == ANSWERED);
    let json: Value = serde_json::from_str(&text).expect("JSON");
    check!(json["reset"] == true);
    check!(json["stages"]["ticks"] == 15_000);
    // Not timed: nothing was reset.
    let (text, status) = stages_answer(None, true, false);
    check!(status == ANSWERED_NO);
    check!(text == "stages: not timed (a simulator)");
    let (text, status) = stages_answer(None, true, true);
    check!(status == ANSWERED_NO);
    let json: Value = serde_json::from_str(&text).expect("JSON");
    check!(json["reset"] == false);
    check!(json["stages"].is_null());
}

/// A part with no runs and no time in the longest tick is left out of the table; either one
/// shows it.
#[test]
fn shows_a_part_that_never_ran_only_when_it_is_in_the_longest_tick() {
    let mut timing = timing();
    check!(!stages_text(Some(&timing)).contains("| Start |"));
    timing.estimate_parts[0].in_worst_tick_us = 5;
    check!(stages_text(Some(&timing)).contains("| Start | 0 | 0.0 | 0 | 5 | 0.2 |"));
    timing.estimate_parts[0].in_worst_tick_us = 0;
    timing.estimate_parts[0].runs = 1;
    check!(stages_text(Some(&timing)).contains("| Start | 1 |"));
}

#[test]
fn stages_before_a_tick_show_no_share() {
    let (text, status) = answer(
        &DiagnosticsReply::StageTiming(Some(StageTiming::default())),
        false,
    );
    check!(status == ANSWERED);
    check!(text.ends_with("| untimed | | | 0 | — |"));
}

/// Stages that add up past the longest tick (each rounded down apart) leave no untimed time.
#[test]
fn stages_past_the_longest_tick_leave_none_untimed() {
    let over = StageTiming {
        worst_tick_us: 1_000,
        ..timing()
    };
    check!(untimed_us(&over) == 0);
    check!(untimed_us(&timing()) == 100);
}

#[test]
fn stages_not_timed_exit_1() {
    let (text, status) = answer(&DiagnosticsReply::StageTiming(None), false);
    check!(status == ANSWERED_NO);
    check!(text == "stages: not timed (a simulator)");
    let (text, status) = answer(&DiagnosticsReply::StageTiming(None), true);
    check!(status == ANSWERED_NO);
    let json: Value = serde_json::from_str(&text).expect("JSON");
    check!(json["stages"].is_null());
    check!(json["untimed_us"].is_null());
}

#[test]
fn arm_and_disarm_need_the_pilot() {
    // (command line, usage error)
    let cases = [
        (vec!["fc_diag", "arm"], false),
        (vec!["fc_diag", "disarm"], false),
        (vec!["fc_diag", "--serial", "/dev/x", "arm"], true),
        (vec!["fc_diag", "--serial", "/dev/x", "disarm"], true),
        (vec!["fc_diag", "autotune", "start"], false),
        (
            vec!["fc_diag", "--serial", "/dev/x", "autotune", "start"],
            true,
        ),
        (
            vec!["fc_diag", "--serial", "/dev/x", "autotune", "stop"],
            true,
        ),
        (vec!["fc_diag", "--serial", "/dev/x", "health"], false),
    ];
    for (line, usage) in cases {
        let args = Args::try_parse_from(&line).expect("parses");
        check!(needs_the_pilot(&args).is_some() == usage, "{line:?}");
    }
    let args = Args::try_parse_from(["fc_diag", "arm"]).expect("parses");
    check!(
        args.command == Request::Arm { hold_s: 120 },
        "two minutes by default"
    );
    check!(
        Args::command().get_name() == "fc_diag",
        "usage errors name the program"
    );
    let error = ask(
        Via::Serial {
            path: "/dev/null",
            baud: SERIAL_BAUD,
        },
        Request::Arm { hold_s: 120 },
        Duration::from_millis(10),
    )
    .expect_err("not over serial");
    check!(error.to_string().contains("only the pilot"));
}

/// A forced disarm drops a vehicle in the air: only the word for it does, never a bare flag.
#[test]
fn a_forced_disarm_spells_out_the_drop() {
    // (what follows `disarm`, the request, `None` a usage error)
    let cases = [
        (vec![], Some(None)),
        (vec!["--force", "drop"], Some(Some(Force::Drop))),
        (vec!["--force"], None),
        (vec!["--force", "true"], None),
        (vec!["--force", "DROP"], None),
        (vec!["drop"], None),
        (vec!["-f", "drop"], None),
    ];
    for (flags, expected) in cases {
        let line = [vec!["fc_diag", "disarm"], flags].concat();
        let command = Args::try_parse_from(&line).ok().map(|args| args.command);
        check!(
            command == expected.map(|force| Request::Disarm { force }),
            "{line:?}"
        );
    }
}

#[test]
fn an_arm_answer_prints_and_exits_by_its_status() {
    // (status, body, text, exit)
    let cases = [
        (
            200,
            json!({"result": "armed", "armed": true, "hold_s": 120}),
            "armed: held 120 s, then disarmed",
            ANSWERED,
        ),
        (
            200,
            json!({"result": "already_armed", "armed": true, "hold_s": null}),
            "already armed",
            ANSWERED,
        ),
        (
            200,
            json!({"result": "disarmed", "armed": false}),
            "disarmed",
            ANSWERED,
        ),
        (
            200,
            json!({"result": "already_disarmed", "armed": false}),
            "already disarmed",
            ANSWERED,
        ),
        (
            409,
            json!({"result": "refused", "blockers": ["EstimatorTilt", "EstimatorHeading"], "error": "e"}),
            "refused: EstimatorTilt, EstimatorHeading",
            ANSWERED_NO,
        ),
        (
            409,
            json!({"result": "refused", "blockers": ["Leaning"], "error": "e"}),
            "refused: Leaning",
            ANSWERED_NO,
        ),
        (
            409,
            json!({"result": "refused", "blockers": [], "error": "the re-arm quiet"}),
            "refused: the re-arm quiet",
            ANSWERED_NO,
        ),
        (
            409,
            json!({"result": "flying", "error": "land it first"}),
            "flying: land it first",
            ANSWERED_NO,
        ),
        (
            409,
            json!({"result": "busy", "error": "a mission commands the vehicle"}),
            "busy: a mission commands the vehicle",
            ANSWERED_NO,
        ),
        (
            400,
            json!({"error": "hold_s=0 is outside 1..=3600 s"}),
            "fc_diag: HTTP 400: hold_s=0 is outside 1..=3600 s",
            USAGE,
        ),
        (
            503,
            json!({"result": "no_flight_controller", "error": "no flight controller on the link"}),
            "fc_diag: HTTP 503: no flight controller on the link",
            NO_ANSWER,
        ),
        (
            504,
            json!({"result": "no_answer", "error": "silent"}),
            "fc_diag: HTTP 504: silent",
            NO_ANSWER,
        ),
    ];
    for (status, body, text, exit) in cases {
        check!(
            arm_text(status, body.clone(), false) == (text.to_owned(), exit),
            "{body}"
        );
        let (json_text, json_exit) = arm_text(status, body.clone(), true);
        let mut json: Value = serde_json::from_str(&json_text).expect("JSON");
        check!(json_exit == exit, "{body}");
        check!(json["http_status"] == status, "{body}");
        json.as_object_mut()
            .expect("an object")
            .remove("http_status");
        check!(json == body, "{body}: the pilot's body");
    }
}

#[test]
fn arms_and_disarms_on_the_pilots_routes() {
    // (command, request line, response, exit)
    let cases = [
        (
            Request::Arm { hold_s: 30 },
            "POST /arm?hold_s=30 HTTP/1.1",
            "HTTP/1.1 200 OK\r\n\r\n{\"result\":\"armed\",\"armed\":true,\"hold_s\":30}",
            ANSWERED,
        ),
        (
            Request::Disarm { force: None },
            "POST /disarm HTTP/1.1",
            "HTTP/1.1 409 Conflict\r\n\r\n{\"result\":\"flying\",\"error\":\"x\"}",
            ANSWERED_NO,
        ),
        (
            Request::Disarm { force: None },
            "POST /disarm HTTP/1.1",
            "HTTP/1.1 200 OK\r\n\r\nnot json",
            NO_ANSWER,
        ),
        (
            Request::Disarm {
                force: Some(Force::Drop),
            },
            "POST /disarm?force=drop HTTP/1.1",
            "HTTP/1.1 200 OK\r\n\r\n{\"result\":\"disarmed\",\"armed\":false}",
            ANSWERED,
        ),
    ];
    for (command, line, response, exit) in cases {
        let (addr, served) = bridge(response);
        let args = Args {
            bridge: addr,
            serial: None,
            timeout: Duration::from_secs(2),
            store_wait: Duration::from_secs(1),
            json: false,
            command,
        };
        let (text, status) = arm_switch(&args);
        check!(status == exit, "{command:?}: {text}");
        let got = served.join().expect("server");
        check!(got.starts_with(line), "{command:?}: {got}");
    }
}

#[test]
fn reads_each_autotune_answer() {
    use lapwing_link::lapwing::stabilizers::copter::TunedLoop;
    use lapwing_link::lapwing::tuning::autotune::StartError;

    // (answer, text, exit, JSON)
    let cases = [
        (
            AutotuneProgress::Started,
            "started",
            ANSWERED,
            json!("Started"),
        ),
        (
            AutotuneProgress::Refused(StartError::NotArmed),
            "refused: NotArmed",
            ANSWERED_NO,
            json!({"Refused": "NotArmed"}),
        ),
        (
            AutotuneProgress::Refused(StartError::Running),
            "refused: Running",
            ANSWERED_NO,
            json!({"Refused": "Running"}),
        ),
        (
            AutotuneProgress::Reverted,
            "stopped: start gains back",
            ANSWERED,
            json!("Reverted"),
        ),
        (
            AutotuneProgress::Idle,
            "idle: no run to stop",
            ANSWERED,
            json!("Idle"),
        ),
        (
            AutotuneProgress::StageStarted(TunedLoop::RollRate),
            "unexpected answer: StageStarted(RollRate)",
            ANSWERED_NO,
            json!({"StageStarted": "RollRate"}),
        ),
    ];
    for (progress, text, exit, json) in cases {
        check!(
            autotune_answer(progress, false) == (text.to_owned(), exit),
            "{progress:?}"
        );
        let (json_text, json_exit) = autotune_answer(progress, true);
        check!(json_exit == exit, "{progress:?}");
        let got: Value = serde_json::from_str(&json_text).expect("JSON");
        check!(got == json!({ "autotune": json }), "{progress:?}");
    }
}

#[test]
fn starts_and_stops_the_autotune_on_the_pilots_routes() {
    let start = Request::Autotune {
        action: TuneAction::Start,
    };
    let stop = Request::Autotune {
        action: TuneAction::Stop,
    };
    // (command, request line, response, exit)
    let cases = [
        (
            start,
            "POST /autotune/start HTTP/1.1",
            "HTTP/1.1 200 OK\r\n\r\n\"Started\"",
            ANSWERED,
        ),
        (
            start,
            "POST /autotune/start HTTP/1.1",
            "HTTP/1.1 200 OK\r\n\r\n{\"Refused\":\"NotArmed\"}",
            ANSWERED_NO,
        ),
        (
            stop,
            "POST /autotune/stop HTTP/1.1",
            "HTTP/1.1 200 OK\r\n\r\n\"Reverted\"",
            ANSWERED,
        ),
        (
            stop,
            "POST /autotune/stop HTTP/1.1",
            "HTTP/1.1 504 Gateway Timeout\r\n\r\n{\"error\":\"silent\"}",
            NO_ANSWER,
        ),
        (
            start,
            "POST /autotune/start HTTP/1.1",
            "HTTP/1.1 200 OK\r\n\r\nnot json",
            NO_ANSWER,
        ),
    ];
    for (command, line, response, exit) in cases {
        let (addr, served) = bridge(response);
        let args = Args {
            bridge: addr,
            serial: None,
            timeout: Duration::from_secs(2),
            store_wait: Duration::from_secs(1),
            json: false,
            command,
        };
        let (text, status) = autotune(&args);
        check!(status == exit, "{command:?}: {text}");
        let got = served.join().expect("server");
        check!(got.starts_with(line), "{command:?}: {got}");
    }
    let args = Args::try_parse_from(["fc_diag", "autotune", "stop"]).expect("parses");
    check!(args.command == stop);
}
