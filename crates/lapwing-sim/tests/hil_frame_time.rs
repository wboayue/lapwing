//! A HIL board's copter autotune on frames that come late. RealFlight flies on in real time
//! while a frame is late, and the board integrates its gyro over the `dt` the frame tells it: a
//! frame told the host's 4 ms grid after 17 ms loses the rest of the turn from the board's
//! attitude estimate (#1009). Flown here as the board flies it (the airframe's configs on
//! `FusionNav`'s estimate of synthesized readings, the fits spread as the firmware spreads
//! them, the autotune stepped between ticks), in one process: `tests/hil.rs` shows the board
//! over the link flies exactly as this loop on `Sensed` does.

mod common;

use std::cell::Cell;
use std::num::NonZeroUsize;
use std::rc::Rc;
use std::time::Duration;

use assert2::check;
use lapwing::commanders::{AutotuneHold, AutotuneHoldConfig};
use lapwing::estimation::fusion_nav::{FusionNav, FusionNavConfig};
use lapwing::estimation::synthetic::{DEFAULT_BARO_NOISE_M, SensorModel, SensorModelConfig};
use lapwing::guidance::copter::CopterGuidance;
use lapwing::stabilizers::copter::CopterStabilizer;
use lapwing::tuning::autotune::{
    Autotune, AutotuneAbort, AutotuneEvent, Envelope, StagePlan, held,
};
use lapwing::{
    Actuator, ActuatorCommand, Command, Commander, FlightLoop, FlyOn, Sensed, StateSource,
    VehicleState,
};
use lapwing_sim::{SimCopter, airframes};
use lapwing_sitl::hil::FrameClock;

use common::{Hover, TICK};

/// The late frames: every [`BURST_EVERY_S`] of the host's 4 ms grid, [`BURST_FRAMES`] in a row, each
/// [`LATE_FRAME`] after the last. #1009's failed HIL run reversed its failed roll try through 10
/// late frames of 7–27 ms (17 ms the mean of its late frames); a burst every 3 s lands one on
/// most steps, where one late frame at a time alone did no harm.
const BURST_EVERY_S: f32 = 3.0;
const BURST_FRAMES: u32 = 10;
const LATE_FRAME: Duration = Duration::from_millis(17);

/// RealFlight's speed against the host's clock: 1.000 over both of #1009's HIL runs (its clock
/// spanned 123.31 and 432.44 s against the host's 123.31 and 432.41 s). A RealFlight slowed by
/// host load runs slower, which `FrameClock`'s unit tests cover at 0.8.
const REALFLIGHT_SPEED: f64 = 1.0;

/// RealFlight's clock at the start, in s: #1009's runs read it about 6.8 days up, an `f32`
/// stepping 62.5 ms.
const REALFLIGHT_UPTIME_S: f64 = 589_000.0;

/// How long the board hovers after arming before the autotune starts, in s: #1009's runs started
/// about 9 s after arming.
const HOVER_BEFORE_S: f32 = 12.0;

/// The autotune's longest run here, in s: a completed one took 261 s on this seed.
const RUN_LIMIT_S: f32 = 900.0;

/// The gyro's white noise the host synthesizes, rad/s: the HIL host's default (#1009's failed run).
const GYRO_NOISE_RADPS: f32 = 0.01;

/// Most the estimate's roll and pitch may stray from the truth on frames told the time flown,
/// in degrees: `COPTER_STEP_SETTLE`'s tilt band, inside which the autotune takes the vehicle for
/// level. Told the grid, the estimate leaned up to 15.6° away in #1009's sweep; told the time
/// flown, at most 2.0° over 160 runs. Told honestly, a late frame still carries one gyro
/// reading for its whole time, so the estimate misses how the rate changed within it: a HIL
/// limit no `dt` fixes. On bursts of 10 frames of 28 ms (#1009's longest) it reached 1.92°, and
/// 2.49° with the host's clock at 0.997: this band holds for the 17 ms bursts here, with no
/// margin for much longer frames.
const MAX_TILT_ERROR_DEG: f32 = 2.5;

/// What each frame tells the board.
#[derive(Clone, Copy, Debug)]
enum Told {
    /// The host's 4 ms grid, whatever the simulator flew.
    Grid,
    /// The time the simulator flew, as the HIL host times it (`FrameClock`).
    TimeFlown,
}

/// The simulator, stepped by the time it flies, whatever the board is told: under HIL the board
/// steps on the frame's `dt` while RealFlight runs for the real time between frames.
struct Clocked {
    inner: SimCopter,
    flies: Rc<Cell<Duration>>,
}

impl StateSource for Clocked {
    fn state(&mut self, dt: Duration) -> VehicleState {
        // A zero `dt` is the prime's read, taken as it is.
        let flown = if dt.is_zero() { dt } else { self.flies.get() };
        self.inner.state(flown)
    }
}

impl Actuator for Clocked {
    fn actuate(&mut self, command: &ActuatorCommand) {
        self.inner.actuate(command);
    }
}

/// Disarmed until the estimate has had a position for a second (`FusionNav` trusts its tilt
/// once held 0.5 s), then the hover point.
struct ArmThenHover {
    hover: Hover,
    positioned_s: Option<f32>,
}

impl Commander for ArmThenHover {
    fn next_command(&mut self, dt: f32, state: &VehicleState) -> Command {
        if let Some(seconds) = self.positioned_s.as_mut() {
            *seconds += dt;
        } else if state.position_m.xy().iter().all(|m| m.is_finite()) {
            self.positioned_s = Some(0.0);
        }
        let mut command = self.hover.next_command(dt, state);
        command.arm = self.positioned_s.is_some_and(|s| s >= 1.0);
        command
    }
}

/// The frames' times: 4 ms each but for the bursts, the host's clock RealFlight's at
/// [`REALFLIGHT_SPEED`], and what each frame tells.
struct Frames {
    told: Told,
    clock: FrameClock,
    /// Simulator time flown since the first frame.
    flown: Duration,
    /// The host's grid since the last burst began, in s.
    since_burst_s: f32,
    late_left: u32,
}

impl Frames {
    fn new(told: Told) -> Self {
        Self {
            told,
            clock: FrameClock::new(TICK),
            flown: Duration::ZERO,
            since_burst_s: 0.0,
            late_left: 0,
        }
    }

    /// The next frame's simulator time and the `dt` it tells.
    fn next(&mut self) -> (Duration, Duration) {
        self.since_burst_s += TICK.as_secs_f32();
        if self.since_burst_s >= BURST_EVERY_S {
            self.since_burst_s = 0.0;
            self.late_left = BURST_FRAMES;
        }
        let flies = if self.late_left > 0 {
            self.late_left -= 1;
            LATE_FRAME
        } else {
            TICK
        };
        self.flown += flies;
        let host_read_at = self.flown.div_f64(REALFLIGHT_SPEED);
        let sim_time_s = (REALFLIGHT_UPTIME_S + self.flown.as_secs_f64()) as f32;
        let time_flown = self.clock.dt(host_read_at, Some(sim_time_s));
        let dt = match self.told {
            Told::Grid => TICK,
            Told::TimeFlown => time_flown,
        };
        (flies, dt)
    }
}

/// How a run ended, and the estimate's worst roll and pitch error against the truth, in deg.
#[derive(Debug)]
struct Run {
    failed: Option<(lapwing::stabilizers::copter::TunedLoop, AutotuneAbort)>,
    completed: bool,
    worst_tilt_error_deg: f32,
}

/// The board's copter design search on `lapwing-sim`'s QuadCopterX, every frame telling `told`.
fn autotune(told: Told) -> Run {
    let plant = common::yaw::yaw_trimmed(airframes::quadcopter_x());
    let airframe = airframes::quadcopter_x();
    let mut stabilizer = airframe.stabilizer;
    stabilizer.body_rate.yaw_trim = common::yaw::QUADCOPTER_X_YAW_TRIM;
    let flies = Rc::new(Cell::new(TICK));
    let vehicle = Clocked {
        inner: plant.vehicle(),
        flies: Rc::clone(&flies),
    };
    let sensors = SensorModel::new(SensorModelConfig {
        gyro_noise_radps: GYRO_NOISE_RADPS,
        ..SensorModelConfig::default()
    });
    // The board's estimator under `hil`: told the synthesized barometer's noise.
    let estimator = FusionNav::new(FusionNavConfig {
        baro_noise_m: DEFAULT_BARO_NOISE_M,
        ..FusionNavConfig::default()
    });
    let commander = AutotuneHold::new(
        ArmThenHover {
            hover: common::hover_follower(),
            positioned_s: None,
        },
        AutotuneHoldConfig::default(),
    )
    .expect("valid hold");
    let mut flight_loop = FlightLoop::new(
        commander,
        Sensed::new(vehicle, sensors, estimator, FlyOn::Estimate),
        CopterGuidance::new(airframe.guidance),
        CopterStabilizer::new(stabilizer),
        plant.airframe.mixer,
        (),
    );
    flight_loop.prime();
    flight_loop.lend_probe_buffer(Box::leak(Box::default()));
    // The ARK FPV's spread (`AUTOTUNE_FIT_ROWS_PER_TICK`, `AUTOTUNE_WALKS_PER_UPDATE`).
    let plan = StagePlan::copter_design_search()
        .map(|stage| stage.spread(NonZeroUsize::new(1_400), NonZeroUsize::new(1)));
    let mut autotune = Autotune::new(&plan, Envelope::default()).expect("valid plan");

    let mut frames = Frames::new(told);
    // The next frame: the simulator set to fly its time, the `dt` it tells returned.
    let mut next_frame = || {
        let (flown, dt) = frames.next();
        flies.set(flown);
        dt
    };
    let mut armed_s = 0.0;
    while armed_s < HOVER_BEFORE_S {
        let dt = next_frame();
        flight_loop.step(dt);
        if flight_loop.armed() {
            armed_s += dt.as_secs_f32();
        }
    }
    held::start(&mut autotune, &mut flight_loop).expect("the autotune starts");

    let mut run = Run {
        failed: None,
        completed: false,
        worst_tilt_error_deg: 0.0,
    };
    let mut run_s = 0.0;
    while autotune.is_running() && run_s < RUN_LIMIT_S {
        let dt = next_frame();
        // As the board's flight step: the autotune between ticks, then the tick.
        match held::step(&mut autotune, &mut flight_loop, dt.as_secs_f32()).event {
            Some(AutotuneEvent::StageFailed { target, reason }) => {
                run.failed = Some((target, reason))
            }
            Some(AutotuneEvent::Complete) => run.completed = true,
            _ => {}
        }
        flight_loop.step(dt);
        run_s += dt.as_secs_f32();
        let error_deg = tilt_error_deg(flight_loop.state(), flight_loop.vehicle().truth());
        run.worst_tilt_error_deg = run.worst_tilt_error_deg.max(error_deg);
    }
    run
}

/// The estimate's roll and pitch error against the truth, in degrees.
fn tilt_error_deg(estimate: &VehicleState, truth: &VehicleState) -> f32 {
    let (roll_rad, pitch_rad, _) = lapwing::euler_angles(&estimate.attitude);
    let (true_roll_rad, true_pitch_rad, _) = lapwing::euler_angles(&truth.attitude);
    (roll_rad - true_roll_rad)
        .hypot(pitch_rad - true_pitch_rad)
        .to_degrees()
}

/// Late frames told the 4 ms grid lean the board's estimate off the truth, the vehicle flies
/// off on it, and the autotune gives up waiting for it to settle; told the time flown, the
/// estimate holds and the autotune completes.
#[test]
fn a_hil_autotune_on_late_frames_completes_when_each_frame_tells_the_time_flown() {
    let grid = autotune(Told::Grid);
    check!(
        matches!(grid.failed, Some((_, AutotuneAbort::NotSettled))),
        "told the grid: {grid:?}"
    );
    check!(
        grid.worst_tilt_error_deg > MAX_TILT_ERROR_DEG,
        "told the grid: {grid:?}"
    );

    let flown = autotune(Told::TimeFlown);
    check!(flown.completed, "told the time flown: {flown:?}");
    check!(
        flown.worst_tilt_error_deg <= MAX_TILT_ERROR_DEG,
        "told the time flown: {flown:?}"
    );
}
