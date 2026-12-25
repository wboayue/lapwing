use assert2::check;
use lapwing_link::diagnostics::{BusId, CrashReport, PanicLocation, ResetCause};
use lapwing_link::lapwing::commanders::ArmBlocker;
use lapwing_link::lapwing::estimation::{
    EstimatorHealth, GnssFix, GnssSample, SensorStats, SensorStatsConfig, SensorStatus,
};
use lapwing_link::{Message, PROTOCOL_VERSION};

use super::*;

const COMMIT: &str = "0123456789";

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

fn task(task: TaskId, target_rate_hz: u16, rate_hz: f32) -> TaskHealth {
    TaskHealth {
        task,
        runs: 3_000,
        target_rate_hz,
        rate_hz,
        max_run_us: 950,
        overruns: 0,
        slips: 0,
    }
}

/// A board that passes: the ARK FPV's tasks and buses at their rates, the estimate trusted.
fn report() -> HealthReport {
    let mut report = HealthReport {
        uptime_ms: 10_000,
        firmware_version: COMMIT.try_into().expect("fits"),
        estimator: EstimatorHealth {
            tilt: true,
            heading: true,
            vertical: true,
            horizontal: false,
        },
        sensors: SensorStats::new(SensorStatsConfig::default())
            .expect("valid")
            .report(),
        ..HealthReport::default()
    };
    report.sensors.imu = healthy();
    report.sensors.baro = healthy();
    report.sensors.mag = healthy();
    for t in [
        task(TaskId::FlightLoop, 250, 250.4),
        task(TaskId::Imu, 1_000, 1_006.0),
        task(TaskId::Baro, 50, 50.0),
        task(TaskId::Mag, 50, 49.8),
    ] {
        report.tasks.push(t).expect("room");
    }
    for bus in [BusId::Spi(1), BusId::I2c(2), BusId::I2c(4)] {
        report
            .buses
            .push(BusHealth {
                bus,
                transactions: 1_000,
                errors: 0,
            })
            .expect("room");
    }
    report
}

/// Raw readings of a board flat and still: gravity, a small gyro bias, the bench field.
fn raw_at_rest() -> RawSensors {
    RawSensors {
        mag_ut: Some(Vec3::new(20.0, 0.0, 40.0)),
        specific_force_mps2: Some(Vec3::new(0.0, 0.0, -9.81)),
        gyro_radps: Some(Vec3::new(0.002, -0.003, 0.001)),
        baro_altitude_m: Some(0.1),
        gnss: None,
    }
}

/// The specific force of a board at rest at `roll_deg` and `pitch_deg`.
fn force_at(roll_deg: f32, pitch_deg: f32) -> Vec3 {
    let (roll, pitch) = (roll_deg.to_radians(), pitch_deg.to_radians());
    let g = STANDARD_GRAVITY_MPS2;
    Vec3::new(
        g * pitch.sin(),
        -g * roll.sin() * pitch.cos(),
        -g * roll.cos() * pitch.cos(),
    )
}

fn attitude(roll_deg: f32, pitch_deg: f32, heading_deg: f32) -> Attitude {
    Attitude {
        roll_deg,
        pitch_deg,
        heading_deg,
    }
}

/// How the board answers a pose the operator was asked for.
type Response = fn(&str) -> Option<(Attitude, Vec3)>;

/// A scripted bench: the board answers from `report` and `raw`, and the operator moves it to
/// what `respond` gives for each prompt.
struct FakeBench {
    report: HealthReport,
    crash: Option<CrashReport>,
    raw: RawSensors,
    attitude: Option<Attitude>,
    params: Option<Vec<f32>>,
    serial: bool,
    respond: Response,
    prompts: Vec<String>,
    /// The ask that gets no answer, counting from 0; `None`: every one answers.
    silent_after: Option<usize>,
    asks: usize,
    /// Raw readings, counting from 0, whose gyro swings as a hand on the board would.
    moving_raw: usize,
    raws: usize,
    /// What the large frame does: its length, whether the board drops it decoded, whether it
    /// fails to decode, and whether a reconnect reboots the board.
    frame_len: usize,
    frame_dropped: bool,
    frame_undecoded: bool,
    reconnect_reboots: bool,
}

impl FakeBench {
    fn new() -> Self {
        Self {
            report: report(),
            crash: Some(CrashReport {
                panic: None,
                fault: None,
                reset_cause: ResetCause::Software,
            }),
            raw: raw_at_rest(),
            attitude: Some(attitude(0.3, -0.4, 10.0)),
            // The identity calibration: the raw field is the field.
            params: Some(vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 0.0, 0.0, 0.0]),
            serial: true,
            respond: operator,
            prompts: Vec::new(),
            silent_after: None,
            asks: 0,
            moving_raw: 0,
            raws: 0,
            frame_len: 150,
            frame_dropped: true,
            frame_undecoded: false,
            reconnect_reboots: false,
        }
    }
}

/// An operator who does as asked.
fn operator(prompt: &str) -> Option<(Attitude, Vec3)> {
    if prompt.contains("right edge") {
        Some((attitude(-30.0, 1.0, 10.0), force_at(-30.0, 1.0)))
    } else if prompt.contains("nose") {
        Some((attitude(1.0, 30.0, 10.0), force_at(1.0, 30.0)))
    } else if prompt.contains("quarter turn") {
        Some((attitude(0.5, 0.5, 98.0), force_at(0.5, 0.5)))
    } else if prompt.contains("flat") {
        Some((attitude(0.3, -0.4, 10.0), force_at(0.3, -0.4)))
    } else {
        None
    }
}

impl Bench for FakeBench {
    fn ask(&mut self, request: DiagnosticsRequest) -> Result<DiagnosticsReply, AskError> {
        if self.silent_after.is_some_and(|n| self.asks >= n) {
            return Err(AskError::Silent {
                path: "fake".to_owned(),
                timeout: Duration::from_secs(1),
            });
        }
        self.asks += 1;
        Ok(match request {
            DiagnosticsRequest::Health => {
                self.report.uptime_ms += 100;
                DiagnosticsReply::Health(self.report.clone())
            }
            DiagnosticsRequest::CrashReport => DiagnosticsReply::CrashReport(self.crash.clone()),
            DiagnosticsRequest::RawSensors => {
                let mut raw = self.raw;
                if self.raws < self.moving_raw {
                    let swing_radps = if self.raws % 2 == 0 { 0.1 } else { -0.05 };
                    raw.gyro_radps = Some(Vec3::new(swing_radps, 0.0, 0.0));
                }
                self.raws += 1;
                DiagnosticsReply::RawSensors(raw)
            }
            other => panic!("the suite doesn't ask {other:?}"),
        })
    }

    fn attitude(&mut self) -> Result<Option<Attitude>, AskError> {
        Ok(self.attitude)
    }

    fn params(&mut self, _names: &[&'static str]) -> Result<Option<Vec<f32>>, AskError> {
        Ok(self.params.clone())
    }

    fn send_large_frame(&mut self) -> Option<Result<usize, AskError>> {
        self.serial.then(|| {
            self.report.link.frames_in += 1;
            self.report.link.dropped_in += u32::from(self.frame_dropped);
            self.report.link.decode_errors += u32::from(self.frame_undecoded);
            Ok(self.frame_len)
        })
    }

    fn reconnect(&mut self) -> Option<Result<(), AskError>> {
        if self.reconnect_reboots {
            self.report.uptime_ms = 0;
        }
        self.serial.then_some(Ok(()))
    }

    fn prompt(&mut self, text: &str) {
        self.prompts.push(text.to_owned());
        if let Some((attitude, force)) = (self.respond)(text) {
            self.attitude = Some(attitude);
            self.raw.specific_force_mps2 = Some(force);
        }
    }

    fn pause(&mut self, _duration: Duration) {}
}

fn options(auto: bool) -> Options {
    Options {
        auto,
        commit: Some(COMMIT.to_owned()),
        gnss: false,
        pose: None,
        pose_timeout: Duration::from_secs(20),
    }
}

fn pose_options(step: PoseStep) -> Options {
    Options {
        pose: Some(step),
        ..options(false)
    }
}

#[test]
fn a_pose_runs_its_step_alone() {
    // (step, its checks, its prompts)
    let cases: [(PoseStep, &[&str], usize); 4] = [
        (PoseStep::Flat, &[LEVEL.check], 1),
        (
            PoseStep::RightEdgeUp,
            &[RIGHT_EDGE_UP.pose.check, RIGHT_EDGE_UP.check],
            1,
        ),
        (PoseStep::NoseUp, &[NOSE_UP.pose.check, NOSE_UP.check], 1),
        // Flat for the start heading, then the turn.
        (PoseStep::Turn, &[QUARTER_TURN_CHECK], 2),
    ];
    for (step, checks, prompts) in cases {
        let mut bench = FakeBench::new();
        let rows = run(&mut bench, &pose_options(step)).expect("answers");
        let got: Vec<&str> = rows.iter().map(|r| r.check.as_str()).collect();
        check!(got == checks, "{step:?}");
        check!(passed(&rows), "{step:?}");
        check!(
            bench.prompts.len() == prompts,
            "{step:?}: {:?}",
            bench.prompts
        );
    }
}

#[test]
fn a_pose_fails_when_its_timeout_ends_before_the_hold() {
    // 0.35 s gives 3 polls, short of the 10 a 1 s hold takes.
    for step in [PoseStep::Flat, PoseStep::RightEdgeUp, PoseStep::Turn] {
        let mut bench = FakeBench::new();
        let options = Options {
            pose_timeout: Duration::from_millis(350),
            ..pose_options(step)
        };
        let rows = run(&mut bench, &options).expect("answers");
        check!(!passed(&rows), "{step:?}");
    }
}

#[test]
fn a_pose_on_a_silent_board_is_no_answer() {
    let mut bench = FakeBench::new();
    bench.silent_after = Some(0);
    check!(let Err(AskError::Silent { .. }) = run(&mut bench, &pose_options(PoseStep::Flat)));
}

fn verdict_of(rows: &[Row], check: &str) -> Verdict {
    rows.iter()
        .find(|row| row.check == check)
        .unwrap_or_else(|| panic!("no row {check}: {rows:#?}"))
        .verdict
}

#[test]
fn a_healthy_board_passes_every_check_guided() {
    let mut bench = FakeBench::new();
    let rows = run(&mut bench, &options(false)).expect("answers");
    let failed: Vec<_> = rows.iter().filter(|r| r.verdict == Verdict::Fail).collect();
    check!(failed.is_empty(), "{failed:#?}");
    check!(passed(&rows));
    let skipped: Vec<_> = rows
        .iter()
        .filter(|r| r.verdict == Verdict::Skip)
        .map(|r| r.check.as_str())
        .collect();
    check!(skipped == ["GNSS: fix"], "only the receiver isn't fitted");
    for check in [
        LEVEL.check,
        RIGHT_EDGE_UP.pose.check,
        RIGHT_EDGE_UP.check,
        NOSE_UP.pose.check,
        NOSE_UP.check,
        QUARTER_TURN_CHECK,
        "link: a frame over 64 B decodes",
        "link: reconnects with no reboot",
    ] {
        check!(verdict_of(&rows, check) == Verdict::Pass, "{check}");
    }
    let waiting: Vec<_> = rows
        .iter()
        .filter(|r| r.verdict == Verdict::Waits)
        .collect();
    check!(waiting.len() == 3);
    check!(bench.prompts.len() == 5, "{:?}", bench.prompts);
}

#[test]
fn a_hand_left_on_the_board_is_waited_out_before_the_rest_readings() {
    let mut bench = FakeBench::new();
    // The first sample's 25 readings and a few of the second's swing.
    bench.moving_raw = 30;
    let rows = run(&mut bench, &options(false)).expect("answers");
    check!(passed(&rows));
    check!(bench.prompts.iter().any(|p| p.contains("hands off")));
}

#[test]
fn a_board_that_never_holds_still_fails_its_gyro_bias() {
    let mut bench = FakeBench::new();
    bench.moving_raw = usize::MAX;
    let rows = run(&mut bench, &options(true)).expect("answers");
    let row = rows
        .iter()
        .find(|r| r.check == "IMU: gyro bias at rest")
        .expect("a bias row");
    check!(row.verdict == Verdict::Fail);
    check!(row.value == "the board never held still");
}

#[test]
fn auto_skips_the_guided_steps_and_prompts_nothing() {
    let mut bench = FakeBench::new();
    let rows = run(&mut bench, &options(true)).expect("answers");
    check!(passed(&rows));
    check!(bench.prompts.is_empty());
    for check in [
        LEVEL.check,
        RIGHT_EDGE_UP.pose.check,
        NOSE_UP.pose.check,
        QUARTER_TURN_CHECK,
    ] {
        check!(verdict_of(&rows, check) == Verdict::Skip, "{check}");
    }
}

#[test]
fn through_the_pilot_the_link_frame_checks_are_skipped() {
    let mut bench = FakeBench {
        serial: false,
        ..FakeBench::new()
    };
    let rows = run(&mut bench, &options(true)).expect("answers");
    check!(passed(&rows));
    check!(verdict_of(&rows, "link: a frame over 64 B decodes") == Verdict::Skip);
    check!(verdict_of(&rows, "link: reconnects with no reboot") == Verdict::Skip);
}

/// An operator whose board was mounted yawed 90° in config (`SENS_BOARD_ROT` 2): raising the
/// right edge reads as the nose down, and the nose up as a roll.
fn yawed_mount(prompt: &str) -> Option<(Attitude, Vec3)> {
    if prompt.contains("right edge") {
        Some((attitude(1.0, -30.0, 10.0), force_at(-30.0, 1.0)))
    } else if prompt.contains("nose") {
        Some((attitude(30.0, 1.0, 10.0), force_at(1.0, 30.0)))
    } else {
        operator(prompt)
    }
}

/// An operator who tilts each the wrong way: the left edge up, the nose down.
fn wrong_sign(prompt: &str) -> Option<(Attitude, Vec3)> {
    if prompt.contains("right edge") {
        Some((attitude(30.0, 1.0, 10.0), force_at(30.0, 1.0)))
    } else if prompt.contains("nose") {
        Some((attitude(1.0, -30.0, 10.0), force_at(1.0, -30.0)))
    } else {
        operator(prompt)
    }
}

#[test]
fn a_tilt_the_wrong_way_fails() {
    let mut bench = FakeBench {
        respond: wrong_sign,
        ..FakeBench::new()
    };
    let rows = run(&mut bench, &options(false)).expect("answers");
    check!(verdict_of(&rows, RIGHT_EDGE_UP.pose.check) == Verdict::Fail);
    check!(verdict_of(&rows, NOSE_UP.pose.check) == Verdict::Fail);
}

#[test]
fn a_wrong_board_rotation_fails_the_guided_tilts() {
    let mut bench = FakeBench {
        respond: yawed_mount,
        ..FakeBench::new()
    };
    let rows = run(&mut bench, &options(false)).expect("answers");
    check!(!passed(&rows));
    check!(verdict_of(&rows, RIGHT_EDGE_UP.pose.check) == Verdict::Fail);
    check!(verdict_of(&rows, NOSE_UP.pose.check) == Verdict::Fail);
    // The pose never held, so its agreement with the accelerometer wasn't judged.
    check!(verdict_of(&rows, RIGHT_EDGE_UP.check) == Verdict::Skip);
}

/// An operator whose estimate lags the accelerometer by 10° at the held tilt.
fn lagging_estimate(prompt: &str) -> Option<(Attitude, Vec3)> {
    if prompt.contains("right edge") {
        Some((attitude(-25.0, 1.0, 10.0), force_at(-35.0, 1.0)))
    } else {
        operator(prompt)
    }
}

#[test]
fn an_estimate_apart_from_the_accelerometer_fails() {
    let mut bench = FakeBench {
        respond: lagging_estimate,
        ..FakeBench::new()
    };
    let rows = run(&mut bench, &options(false)).expect("answers");
    check!(verdict_of(&rows, RIGHT_EDGE_UP.pose.check) == Verdict::Pass);
    check!(verdict_of(&rows, RIGHT_EDGE_UP.check) == Verdict::Fail);
}

/// An operator who turns the board the wrong way.
fn counterclockwise(prompt: &str) -> Option<(Attitude, Vec3)> {
    if prompt.contains("quarter turn") {
        Some((attitude(0.5, 0.5, 280.0), force_at(0.5, 0.5)))
    } else {
        operator(prompt)
    }
}

/// An operator who never sets the board down flat for the turn.
fn never_flat(prompt: &str) -> Option<(Attitude, Vec3)> {
    if prompt.contains("away from steel") {
        Some((attitude(15.0, 0.0, 10.0), force_at(15.0, 0.0)))
    } else {
        operator(prompt)
    }
}

/// An operator who turns the board a quarter turn but tilts it 15° while holding it there.
fn turned_tilted(prompt: &str) -> Option<(Attitude, Vec3)> {
    if prompt.contains("quarter turn") {
        Some((attitude(15.0, 0.5, 98.0), force_at(15.0, 0.5)))
    } else {
        operator(prompt)
    }
}

#[test]
fn a_turn_the_heading_doesnt_follow_fails() {
    for respond in [counterclockwise as Response, never_flat, turned_tilted] {
        let mut bench = FakeBench {
            respond,
            ..FakeBench::new()
        };
        let rows = run(&mut bench, &options(false)).expect("answers");
        check!(verdict_of(&rows, QUARTER_TURN_CHECK) == Verdict::Fail);
    }
}

#[test]
fn no_attitude_fails_the_guided_steps() {
    let mut bench = FakeBench {
        respond: |_| None,
        attitude: None,
        ..FakeBench::new()
    };
    let rows = run(&mut bench, &options(false)).expect("answers");
    check!(verdict_of(&rows, LEVEL.check) == Verdict::Fail);
    check!(verdict_of(&rows, QUARTER_TURN_CHECK) == Verdict::Fail);
    let level = rows.iter().find(|r| r.check == LEVEL.check).expect("level");
    check!(level.value == "no attitude");
}

#[test]
fn a_silent_board_is_no_answer() {
    for silent_after in [0, 1, 3, 30] {
        let mut bench = FakeBench {
            silent_after: Some(silent_after),
            ..FakeBench::new()
        };
        check!(
            matches!(
                run(&mut bench, &options(true)),
                Err(AskError::Silent { .. })
            ),
            "{silent_after}"
        );
    }
}

#[test]
fn each_link_fault_fails_its_row() {
    const FRAME: &str = "link: a frame over 64 B decodes";
    const RECONNECT: &str = "link: reconnects with no reboot";
    // (case, the fault, the row it fails)
    type Fault = fn(&mut FakeBench);
    let cases: [(&str, Fault, &str); 4] = [
        ("one packet", |b| b.frame_len = USB_PACKET_BYTES, FRAME),
        ("not dropped", |b| b.frame_dropped = false, FRAME),
        // Dropped, as a good frame is, but counted a decode error too.
        ("undecoded", |b| b.frame_undecoded = true, FRAME),
        ("rebooted", |b| b.reconnect_reboots = true, RECONNECT),
    ];
    for (case, fault, failed) in cases {
        let mut bench = FakeBench::new();
        fault(&mut bench);
        let rows = run(&mut bench, &options(true)).expect("answers");
        for check in [FRAME, RECONNECT] {
            let want = if check == failed {
                Verdict::Fail
            } else {
                Verdict::Pass
            };
            check!(verdict_of(&rows, check) == want, "{case}: {check}");
        }
    }
}

#[test]
fn the_large_frame_spans_more_than_one_usb_packet() {
    let mut buf = [0u8; lapwing_link::MAX_FRAME_LEN];
    let len = super::super::bench::large_frame()
        .encode(&mut buf)
        .expect("fits");
    check!(len > USB_PACKET_BYTES, "{len}");
}

#[test]
fn alive_rows_catch_each_fault() {
    // (case, change to the healthy board, the check that fails)
    type Change = fn(&mut HealthReport, &mut Option<CrashReport>);
    let cases: [(&str, Change, &str); 7] = [
        (
            "another commit",
            |r, _| r.firmware_version = "abcdefabcd-dirty".try_into().expect("fits"),
            "firmware is the commit checked out",
        ),
        (
            "another protocol",
            |r, _| r.protocol_version = PROTOCOL_VERSION - 1,
            "protocol version",
        ),
        (
            "the loop 2.5% slow",
            |r, _| r.tasks[0].rate_hz = 243.75,
            "flight loop rate",
        ),
        (
            "an overrun",
            |r, _| r.tasks[0].overruns = 1,
            "flight loop overruns",
        ),
        (
            "a panic",
            |_, c| {
                c.as_mut().expect("record").panic = Some(PanicLocation {
                    file: "src/main.rs".try_into().expect("fits"),
                    line: 1,
                    column: 1,
                })
            },
            "last reset: no panic or fault",
        ),
        (
            "a sensor unhealthy",
            |r, _| r.sensors.baro.healthy = false,
            "sensors healthy",
        ),
        (
            "no flight loop",
            |r, _| r.tasks.clear(),
            "flight loop overruns",
        ),
    ];
    for (case, change, failing) in cases {
        let mut report = report();
        let mut crash = FakeBench::new().crash;
        change(&mut report, &mut crash);
        let mut rows = Vec::new();
        alive_rows(&report, crash.as_ref(), Some(COMMIT), &mut rows);
        let failed: Vec<_> = rows
            .iter()
            .filter(|r| r.verdict == Verdict::Fail)
            .map(|r| r.check.as_str())
            .collect();
        check!(failed.contains(&failing), "{case}: {failed:?}");
    }
}

#[test]
fn a_dirty_build_of_the_commit_passes_and_no_git_skips() {
    let mut report = report();
    report.firmware_version = format!("{COMMIT}-dirty").as_str().try_into().expect("fits");
    let mut rows = Vec::new();
    alive_rows(&report, None, Some(COMMIT), &mut rows);
    check!(rows[0].verdict == Verdict::Pass);
    check!(rows[0].value == "0123456789-dirty");
    let mut rows = Vec::new();
    alive_rows(&report, None, None, &mut rows);
    check!(rows[0].verdict == Verdict::Skip);
    check!(verdict_of(&rows, "last reset: no panic or fault") == Verdict::Pass);
}

#[test]
fn rates_pass_within_their_band() {
    // (measured Hz of a 250 Hz target, tolerance, passes)
    let cases = [
        (250.0, LOOP_RATE_TOLERANCE, true),
        (255.0 - 0.01, LOOP_RATE_TOLERANCE, true),
        (245.0 + 0.01, LOOP_RATE_TOLERANCE, true),
        (255.5, LOOP_RATE_TOLERANCE, false),
        (244.5, LOOP_RATE_TOLERANCE, false),
        (0.0, LOOP_RATE_TOLERANCE, false),
        (f32::NAN, LOOP_RATE_TOLERANCE, false),
        (f32::INFINITY, LOOP_RATE_TOLERANCE, false),
        (262.0, SENSOR_RATE_TOLERANCE, true),
        (263.0, SENSOR_RATE_TOLERANCE, false),
    ];
    for (rate_hz, tolerance, passes) in cases {
        let mut report = report();
        report.tasks[0].rate_hz = rate_hz;
        let row = rate_row(&report, TaskId::FlightLoop, "rate", tolerance, "");
        check!(
            (row.verdict == Verdict::Pass) == passes,
            "{rate_hz} Hz: {row:?}"
        );
    }
    let row = rate_row(&report(), TaskId::Gnss, "rate", LOOP_RATE_TOLERANCE, "");
    check!(row.verdict == Verdict::Fail, "no such task");
}

#[test]
fn buses_fail_on_an_error_or_no_transfers() {
    // (errors, transfers, passes)
    for (errors, transactions, passes) in [(0, 10, true), (1, 10, false), (0, 0, false)] {
        let mut report = report();
        report.buses[0].errors = errors;
        report.buses[0].transactions = transactions;
        let row = bus_row(&report, BusId::Spi(1), "bus");
        check!(
            (row.verdict == Verdict::Pass) == passes,
            "{errors} {transactions}"
        );
    }
    check!(bus_row(&report(), BusId::Spi(3), "bus").verdict == Verdict::Fail);
}

fn rest(force: Option<Vec3>, gyro_radps: Option<Vec3>) -> Rest {
    Rest {
        still: true,
        specific_force_mps2: force.into_iter().collect(),
        gyro_radps: gyro_radps.into_iter().collect(),
        ..Rest::default()
    }
}

fn imu_verdicts(rest: &Rest) -> (Verdict, Verdict) {
    let mut rows = Vec::new();
    imu_rows(&report(), rest, &mut rows);
    (
        verdict_of(&rows, "IMU: gravity at rest"),
        verdict_of(&rows, "IMU: gyro bias at rest"),
    )
}

#[test]
fn imu_at_rest_bands() {
    let bias_radps = |degps: f32| Some(Vec3::new(0.0, degps.to_radians(), 0.0));
    let down = |mps2: f32| Some(Vec3::new(0.0, 0.0, -mps2));
    // (case, force, gyro, gravity passes, bias passes)
    let cases = [
        ("at rest", down(9.81), bias_radps(0.1), true, true),
        (
            "tilted, same magnitude",
            Some(force_at(40.0, 20.0)),
            bias_radps(-1.2),
            true,
            true,
        ),
        (
            "gravity high",
            down(STANDARD_GRAVITY_MPS2 + 0.3),
            bias_radps(0.0),
            false,
            true,
        ),
        (
            "gravity low",
            down(STANDARD_GRAVITY_MPS2 - 0.3),
            bias_radps(0.0),
            false,
            true,
        ),
        ("bias high", down(9.81), bias_radps(1.4), true, false),
        ("bias negative", down(9.81), bias_radps(-1.4), true, false),
        (
            "NaN",
            Some(Vec3::new(f32::NAN, 0.0, -9.8)),
            Some(Vec3::new(f32::NAN, 0.0, 0.0)),
            false,
            false,
        ),
        (
            "inf",
            down(f32::INFINITY),
            Some(Vec3::new(f32::NEG_INFINITY, 0.0, 0.0)),
            false,
            false,
        ),
        ("no IMU", None, None, false, false),
    ];
    for (case, force, gyro, gravity, bias) in cases {
        let (got_gravity, got_bias) = imu_verdicts(&rest(force, gyro));
        check!((got_gravity == Verdict::Pass) == gravity, "{case}");
        check!((got_bias == Verdict::Pass) == bias, "{case}");
    }
}

#[test]
fn a_board_that_never_held_still_fails_the_gyro_bias() {
    let moving = Rest {
        still: false,
        ..rest(Some(Vec3::new(0.0, 0.0, -9.81)), Some(Vec3::zeros()))
    };
    let (gravity, bias) = imu_verdicts(&moving);
    check!(gravity == Verdict::Pass);
    check!(bias == Verdict::Fail);
}

#[test]
fn stillness_reads_the_gyro_spread() {
    let degps = |x: f32| Vec3::new(x.to_radians(), 0.0, 0.0);
    // (case, readings, still)
    let cases: [(&str, Vec<Vec3>, bool); 7] = [
        (
            "bench noise",
            vec![degps(-0.7), degps(-0.9), degps(-0.8)],
            true,
        ),
        // A σ of 0.4 °/s, clear of the 0.5 limit.
        ("just under", vec![degps(0.4), degps(-0.4)], true),
        // A σ of 0.6 °/s.
        ("just over", vec![degps(0.6), degps(-0.6)], false),
        (
            "a hand on it",
            vec![degps(5.0), degps(-2.0), degps(4.0)],
            false,
        ),
        // Still: the bias row fails the NaN at once, not after the whole wait.
        ("NaN", vec![degps(f32::NAN), degps(0.0)], true),
        ("inf", vec![degps(f32::INFINITY), degps(0.0)], true),
        ("none", vec![], true),
    ];
    for (case, readings, still) in cases {
        check!(is_still(&readings) == still, "{case}");
    }
}

#[test]
fn barometer_at_rest_bands() {
    // (case, heights, height passes, noise passes)
    let cases: [(&str, Vec<f32>, bool, bool); 5] = [
        ("quiet", vec![0.1, 0.2, 0.1, 0.0], true, true),
        ("drifted", vec![0.7, 0.6, 0.65], false, true),
        ("noisy", vec![-0.4, 0.4, -0.4, 0.4], true, false),
        ("NaN", vec![f32::NAN, 0.0], false, false),
        ("none", vec![], false, false),
    ];
    for (case, heights, height, noise) in cases {
        let rest = Rest {
            baro_altitude_m: heights,
            ..Rest::default()
        };
        let mut rows = Vec::new();
        baro_rows(&report(), &rest, &mut rows);
        check!(
            (verdict_of(&rows, "barometer: height at rest") == Verdict::Pass) == height,
            "{case}"
        );
        let noise_row = rows.iter().find(|r| r.check == "barometer: noise at rest");
        check!(
            noise_row.is_some_and(|r| r.verdict == Verdict::Pass) == noise,
            "{case}"
        );
    }
}

#[test]
fn magnetometer_field_is_judged_after_calibration() {
    let names = mag_param_names();
    check!(names.len() == 9);
    check!(names[0] == "MAG_HARD_X");
    // A hard iron along the field, which leaves the raw reading past 70 µT.
    let hard_iron_ut = Vec3::new(30.0, 0.0, 50.0);
    let field_ut = Vec3::new(20.0, 0.0, 40.3);
    let mut calibration = MountConfig::default();
    calibration.mag_calibration.hard_iron_ut = hard_iron_ut;
    // (case, raw field, calibration, verdict)
    let cases = [
        (
            "calibrated",
            Some(field_ut + hard_iron_ut),
            Some(calibration),
            Verdict::Pass,
        ),
        (
            "raw read as calibrated",
            Some(field_ut + hard_iron_ut),
            Some(MountConfig::default()),
            Verdict::Fail,
        ),
        (
            "weak",
            Some(Vec3::new(10.0, 0.0, 5.0)),
            Some(MountConfig::default()),
            Verdict::Fail,
        ),
        (
            "NaN",
            Some(Vec3::new(f32::NAN, 0.0, 0.0)),
            Some(MountConfig::default()),
            Verdict::Fail,
        ),
        (
            "no reading",
            None,
            Some(MountConfig::default()),
            Verdict::Fail,
        ),
        ("no params", Some(field_ut), None, Verdict::Skip),
    ];
    for (case, raw_ut, calibration, verdict) in cases {
        let rest = Rest {
            mag_ut: raw_ut.into_iter().collect(),
            ..Rest::default()
        };
        let mut rows = Vec::new();
        mag_rows(&report(), &rest, calibration.as_ref(), &mut rows);
        check!(
            verdict_of(&rows, "magnetometer: field strength") == verdict,
            "{case}"
        );
    }
}

#[test]
fn the_calibration_comes_from_the_params_in_order() {
    let mut bench = FakeBench {
        params: Some(vec![1.0, 2.0, 3.0, 1.1, 1.2, 1.3, 0.01, 0.02, 0.03]),
        ..FakeBench::new()
    };
    let config = mag_calibration(&mut bench)
        .expect("answers")
        .expect("params");
    check!(config.mag_calibration.hard_iron_ut == Vec3::new(1.0, 2.0, 3.0));
    let back: Vec<f32> = MountConfig::PARAMS
        .iter()
        .filter(|p| p.name().starts_with("MAG_"))
        .map(|p| p.get(&config))
        .collect();
    check!(back == [1.0, 2.0, 3.0, 1.1, 1.2, 1.3, 0.01, 0.02, 0.03]);
}

fn fix(fix: GnssFix, satellites: u8, horizontal_accuracy_m: f32) -> GnssSample {
    GnssSample {
        fix,
        latitude_deg: 47.0,
        longitude_deg: 8.0,
        height_m: 400.0,
        velocity_ned_mps: Vec3::zeros(),
        horizontal_accuracy_m,
        vertical_accuracy_m: 2.0,
        speed_accuracy_mps: 0.3,
        satellites,
        age: Duration::ZERO,
    }
}

#[test]
fn gnss_needs_a_good_fix_when_plugged_in_or_required() {
    // (case, solution, receiver enabled, required, verdict)
    let cases = [
        (
            "good",
            Some(fix(GnssFix::Fix3d, 12, 1.2)),
            true,
            false,
            Verdict::Pass,
        ),
        // Indoors: the receiver answers, but nothing asked for a fix.
        (
            "2D",
            Some(fix(GnssFix::Fix2d, 12, 1.2)),
            true,
            false,
            Verdict::Skip,
        ),
        (
            "2D, required",
            Some(fix(GnssFix::Fix2d, 12, 1.2)),
            true,
            true,
            Verdict::Fail,
        ),
        (
            "few sats",
            Some(fix(GnssFix::Fix3d, 7, 1.2)),
            true,
            false,
            Verdict::Fail,
        ),
        (
            "poor accuracy",
            Some(fix(GnssFix::Fix3d, 12, 3.0)),
            true,
            false,
            Verdict::Fail,
        ),
        (
            "NaN accuracy",
            Some(fix(GnssFix::Fix3d, 12, f32::NAN)),
            true,
            false,
            Verdict::Fail,
        ),
        ("no receiver", None, false, false, Verdict::Skip),
        (
            "plugged in, not built with one",
            Some(fix(GnssFix::Fix3d, 12, 1.2)),
            false,
            false,
            Verdict::Pass,
        ),
        (
            "plugged in, not built with one, poor fix",
            Some(fix(GnssFix::Fix3d, 12, 3.5)),
            false,
            false,
            Verdict::Fail,
        ),
        ("required, none", None, false, true, Verdict::Fail),
    ];
    for (case, gnss, enabled, required, verdict) in cases {
        let mut report = report();
        report.sensors.gnss.enabled = enabled;
        report.tasks.push(task(TaskId::Gnss, 5, 5.0)).expect("room");
        let last = RawSensors {
            gnss,
            ..RawSensors::default()
        };
        let mut rows = Vec::new();
        gnss_rows(&report, &last, required, &mut rows);
        check!(verdict_of(&rows, "GNSS: fix") == verdict, "{case}");
    }
}

#[test]
fn the_estimate_gets_its_wait_then_fails() {
    // (case, estimate trusted, a blocker, trusted passes, blockers pass)
    let cases = [
        ("ready", true, false, true, true),
        ("heading not trusted", false, false, false, true),
        ("tilt blocked", true, true, true, false),
    ];
    for (case, heading, blocked, trusted_passes, blockers_pass) in cases {
        let mut bench = FakeBench::new();
        bench.report.estimator.heading = heading;
        if blocked {
            bench.report.arm_blockers.insert(ArmBlocker::EstimatorTilt);
        }
        let mut rows = Vec::new();
        estimator_rows(&mut bench, &mut rows).expect("answers");
        check!(
            (verdict_of(&rows, "estimate trusted at rest") == Verdict::Pass) == trusted_passes,
            "{case}"
        );
        check!(
            (verdict_of(&rows, "arm blockers at rest") == Verdict::Pass) == blockers_pass,
            "{case}"
        );
        let polls = (ESTIMATOR_WAIT.as_millis() / ESTIMATOR_POLL.as_millis()) as usize;
        let expected = if heading && !blocked { 1 } else { polls + 1 };
        check!(bench.asks == expected, "{case}: waits only while it must");
    }
}

#[test]
fn accelerometer_tilt_reads_roll_and_pitch() {
    // (roll, pitch) in degrees
    for (roll_deg, pitch_deg) in [
        (0.0, 0.0),
        (-30.0, 1.0),
        (1.0, 30.0),
        (45.0, -45.0),
        (170.0, 0.0),
    ] {
        let force = force_at(roll_deg, pitch_deg);
        check!(
            (accel_roll_deg(&force) - roll_deg).abs() < 1e-3,
            "{roll_deg}"
        );
        check!(
            (accel_pitch_deg(&force) - pitch_deg).abs() < 1e-3,
            "{pitch_deg}"
        );
    }
}

#[test]
fn heading_change_wraps_through_north() {
    // (from, to, change) in degrees
    let cases = [
        (10.0, 100.0, 90.0),
        (300.0, 30.0, 90.0),
        (30.0, 300.0, -90.0),
        (0.0, 180.0, 180.0),
        (90.0, 90.0, 0.0),
    ];
    for (from_deg, to_deg, change_deg) in cases {
        let got = heading_change_deg(from_deg, to_deg);
        check!(
            (got - change_deg).abs() < 1e-4,
            "{from_deg} → {to_deg}: {got}"
        );
    }
    check!(heading_change_deg(f32::NAN, 0.0).is_nan());
}

#[test]
fn attitude_from_a_quaternion_reads_a_compass_heading() {
    let q = UnitQuaternion::from_euler_angles(0.2_f32, -0.1, (-90.0_f32).to_radians());
    let a = Attitude::from_quaternion(&q).expect("finite");
    check!((a.roll_deg - 0.2_f32.to_degrees()).abs() < 1e-3);
    check!((a.pitch_deg + 0.1_f32.to_degrees()).abs() < 1e-3);
    check!((a.heading_deg - 270.0).abs() < 1e-3);
    // Just west of north: rem_euclid alone rounds it to 360.
    let q = UnitQuaternion::from_euler_angles(0.0_f32, 0.0, (-0.00001_f32).to_radians());
    let heading_deg = Attitude::from_quaternion(&q).expect("finite").heading_deg;
    check!((0.0..360.0).contains(&heading_deg), "{heading_deg}");
    let nan = UnitQuaternion::new_unchecked(lapwing_link::lapwing::nalgebra::Quaternion::new(
        f32::NAN,
        0.0,
        0.0,
        0.0,
    ));
    check!(Attitude::from_quaternion(&nan).is_none());
}

#[test]
fn the_table_names_each_failure() {
    let rows = [
        Row::new("a", true, "1", "1", "src"),
        Row::new("b", false, "2", "1", "src"),
        Row::skip("c", "why"),
    ];
    let text = table(&rows);
    check!(text.contains("| a | pass | 1 | 1 | src |"));
    check!(text.contains("| b | FAIL | 2 | 1 | src |"));
    check!(text.contains("| c | skip | why |  |  |"));
    check!(text.ends_with("board check FAILED: b"));
    check!(table(&rows[..1]).ends_with("board check passed"));
    check!(rows[1].json()["verdict"] == "fail");
    check!(rows[2].json()["value"] == "why");
}
