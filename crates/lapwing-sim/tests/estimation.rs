//! The copter flown on an estimate instead of the true state, from readings synthesized on the
//! simulated vehicle (`Sensed`): the reference estimator (`ComplementaryFilter`), and the board
//! estimator (`FusionNav`) navigating on GNSS.

mod common;

use std::cell::Cell;
use std::f32::consts::SQRT_2;
use std::rc::Rc;
use std::time::Duration;

use assert2::check;
use lapwing::commanders::{
    AutotuneHold, AutotuneHoldConfig, DEFAULT_ACCEL_FILTER_S, DEFAULT_CUT_S,
    DEFAULT_TOUCHDOWN_HOLD_S, EstimatorFailsafe, EstimatorFailsafeConfig, FailsafeCommander,
    FailsafeConfig, HoldCommander, LinkedCommander, RouteEnd, WaypointFollower,
};
use lapwing::estimation::complementary::{ComplementaryFilter, DEFAULT_ALIGN_S};
use lapwing::estimation::fusion_nav::{
    DEFAULT_GNSS_REJECTION_TIMEOUT_S, FusionNav, FusionNavConfig,
};
use lapwing::estimation::synthetic::{
    DEFAULT_BARO_NOISE_M, DEFAULT_GNSS_HORIZONTAL_ERROR_M, GnssFault, GnssFaultKind, GnssFaults,
    GnssModelConfig, SensorModel, SensorModelConfig,
};
use lapwing::estimation::{Estimator, EstimatorHealth, SensorFrame};
use lapwing::guidance::copter::{CopterGuidance, DEFAULT_DESCEND_SPEED_MPS};
use lapwing::mixers::TableMixer;
use lapwing::nalgebra::UnitQuaternion;
use lapwing::stabilizers::copter::CopterStabilizer;
use lapwing::{
    Actuator, ActuatorCommand, AltitudeHoldCommand, Command, Commander, ControlInput, FlightLoop,
    FlightRegime, FlyOn, Guidance, LandCommand, Sensed, Setpoint, StateSource, Vec2, Vec3,
    VehicleState, WaypointCommand, wrap_angle,
};
use lapwing_sim::{SimCopter, Wind, airframes};
use lapwing_sitl::runner::SimClock;

use common::{Plant, TICK, seconds, ticks};

/// Climbs for 4 s on altitude hold, then flies what `then` says at each second, counted from
/// when the estimate starts (finite body rates): it asks to arm from then, as an arm before
/// is refused.
struct ClimbThen<F> {
    elapsed_s: f32,
    then: F,
    /// Whether the estimate has started.
    started: fn(&VehicleState) -> bool,
    /// How long after the start it asks to arm, in s.
    arm_after_s: f32,
}

impl<F> ClimbThen<F> {
    fn new(then: F) -> Self {
        Self {
            elapsed_s: 0.0,
            then,
            started: |state| state.angular_velocity_radps.iter().all(|r| r.is_finite()),
            arm_after_s: 0.0,
        }
    }

    /// Counted from when the estimate has a horizontal position instead, and asking to arm a
    /// second later: [`FusionNav`] reports the raw gyro's rates while it aligns, a position
    /// once it has fused a fix, and trusts its tilt only after holding it 0.5 s
    /// (`DEFAULT_TILT_HOLD_S`).
    fn once_positioned(then: F) -> Self {
        Self {
            started: |state| state.position_m.xy().iter().all(|m| m.is_finite()),
            arm_after_s: 1.0,
            ..Self::new(then)
        }
    }
}

impl<F: FnMut(f32) -> ControlInput> Commander for ClimbThen<F> {
    fn next_command(&mut self, dt: f32, state: &VehicleState) -> Command {
        if self.elapsed_s > 0.0 || (self.started)(state) {
            self.elapsed_s += dt;
        }
        let input = if self.elapsed_s < 4.0 {
            ControlInput::AltitudeHold(AltitudeHoldCommand {
                climb: 1.0,
                ..Default::default()
            })
        } else {
            (self.then)(self.elapsed_s)
        };
        Command::new(self.elapsed_s > self.arm_after_s, input)
    }
}

type SensedLoop<C, E = ComplementaryFilter> = FlightLoop<
    EstimatorFailsafe<C>,
    Sensed<SimCopter, E>,
    CopterGuidance,
    CopterStabilizer,
    TableMixer<4>,
    (),
>;

/// `plant` on the ground, flown by `commander` on the estimate from `sensors`, primed. An
/// [`EstimatorFailsafe`] over `commander` holds it disarmed until the estimate aligns.
fn sensed_loop<C: Commander>(
    plant: &Plant,
    sensors: SensorModelConfig,
    commander: C,
) -> SensedLoop<C> {
    sensed_loop_on(
        plant,
        sensors,
        commander,
        FlyOn::Estimate,
        EstimatorFailsafeConfig::default(),
    )
}

/// [`sensed_loop`], flown on `fly_on` (the estimate, or the true state with the estimator
/// beside it), with the failsafe per `failsafe`.
fn sensed_loop_on<C: Commander>(
    plant: &Plant,
    sensors: SensorModelConfig,
    commander: C,
    fly_on: FlyOn,
    failsafe: EstimatorFailsafeConfig,
) -> SensedLoop<C> {
    sensed_loop_with(
        plant,
        sensors,
        commander,
        ComplementaryFilter::default(),
        fly_on,
        failsafe,
    )
}

/// [`sensed_loop_on`], estimated by `estimator`.
fn sensed_loop_with<C: Commander, E: Estimator>(
    plant: &Plant,
    sensors: SensorModelConfig,
    commander: C,
    estimator: E,
    fly_on: FlyOn,
    failsafe: EstimatorFailsafeConfig,
) -> SensedLoop<C, E> {
    let commander = EstimatorFailsafe::new(commander, failsafe).expect("valid config");
    let mut flight_loop = FlightLoop::new(
        commander,
        Sensed::new(
            plant.vehicle(),
            SensorModel::new(sensors),
            estimator,
            fly_on,
        ),
        CopterGuidance::new(plant.airframe.guidance),
        CopterStabilizer::new(plant.airframe.stabilizer),
        plant.airframe.mixer,
        (),
    );
    flight_loop.prime();
    flight_loop
}

/// Flies `flight_loop` for `seconds`, handing the commander the estimator's health and guidance's
/// ground reading before each tick, as a copter's application does, and calling `each` after it
/// with the time flown.
fn fly<C: Commander, E: Estimator>(
    flight_loop: &mut SensedLoop<C, E>,
    seconds: f32,
    mut each: impl FnMut(&SensedLoop<C, E>, f32),
) {
    for tick in 1..=ticks(seconds) {
        let health = flight_loop.vehicle().estimator().health();
        let landed = flight_loop.guidance().landed();
        let commander = flight_loop.commander_mut();
        commander.set_health(health);
        commander.set_landed(landed);
        flight_loop.step(TICK);
        each(flight_loop, self::seconds(tick));
    }
}

/// [`fly`], over a link failsafe, which takes guidance's ground reading too.
fn fly_linked<P: LinkedCommander, E: Estimator>(
    flight_loop: &mut SensedLoop<FailsafeCommander<P, HoldCommander>, E>,
    seconds: f32,
    mut each: impl FnMut(&SensedLoop<FailsafeCommander<P, HoldCommander>, E>, f32),
) {
    for tick in 1..=ticks(seconds) {
        let health = flight_loop.vehicle().estimator().health();
        let landed = flight_loop.guidance().landed();
        let commander = flight_loop.commander_mut();
        commander.set_health(health);
        commander.set_landed(landed);
        commander.inner_mut().set_landed(landed);
        flight_loop.step(TICK);
        each(flight_loop, self::seconds(tick));
    }
}

/// Angle between the down axes of two attitudes, in degrees.
fn tilt_between_deg(a: &UnitQuaternion<f32>, b: &UnitQuaternion<f32>) -> f32 {
    let down = Vec3::new(0.0, 0.0, 1.0);
    (a.inverse() * down)
        .angle(&(b.inverse() * down))
        .to_degrees()
}

/// Half stick each way on roll, then on pitch, then a turn, hovering between, on altitude hold.
fn stick_pushes(t: f32) -> ControlInput {
    let (roll, pitch, yaw) = match t {
        12.0..14.0 => (0.5, 0.0, 0.0),
        14.0..16.0 => (-0.5, 0.0, 0.0),
        20.0..22.0 => (0.0, -0.5, 0.0),
        22.0..24.0 => (0.0, 0.5, 0.0),
        30.0..33.0 => (0.0, 0.0, 0.5),
        _ => (0.0, 0.0, 0.0),
    };
    ControlInput::AltitudeHold(AltitudeHoldCommand {
        roll,
        pitch,
        yaw,
        climb: 0.0,
    })
}

/// The estimate's worst errors over a flight, and how it ended.
#[derive(Debug)]
struct Flown {
    tilt_error_deg: f32,
    heading_error_deg: f32,
    height_error_m: f32,
    /// The most the vehicle truly tilted.
    tilt_deg: f32,
    end_speed_mps: f32,
    end_height_m: f32,
}

/// A minute of [`stick_pushes`] on `plant`, after the estimate aligns, flown on it from
/// `sensors`.
fn fly_stick_pushes(plant: &Plant, sensors: SensorModelConfig) -> Flown {
    let mut flight_loop = sensed_loop(plant, sensors, ClimbThen::new(stick_pushes));
    let mut flown = Flown {
        tilt_error_deg: 0.0,
        heading_error_deg: 0.0,
        height_error_m: 0.0,
        tilt_deg: 0.0,
        end_speed_mps: 0.0,
        end_height_m: 0.0,
    };
    fly(
        &mut flight_loop,
        DEFAULT_ALIGN_S + 60.0,
        |flight_loop, _| {
            let truth = flight_loop.vehicle().truth();
            let estimate = flight_loop.state();
            let tilt_error_deg = tilt_between_deg(&estimate.attitude, &truth.attitude);
            let heading_error_rad = wrap_angle(estimate.heading_rad - truth.heading_rad);
            let height_error_m = estimate.position_m.z - truth.position_m.z;
            let tilt_deg = tilt_between_deg(&truth.attitude, &UnitQuaternion::identity());
            flown.tilt_error_deg = flown.tilt_error_deg.max(tilt_error_deg);
            flown.heading_error_deg = flown
                .heading_error_deg
                .max(heading_error_rad.abs().to_degrees());
            flown.height_error_m = flown.height_error_m.max(height_error_m.abs());
            flown.tilt_deg = flown.tilt_deg.max(tilt_deg);
        },
    );
    let truth = flight_loop.vehicle().truth();
    flown.end_speed_mps = truth.velocity_mps.norm();
    flown.end_height_m = truth.position_m.z;
    flown
}

#[test]
fn altitude_hold_flies_on_the_estimate_through_stick_pushes() {
    /// The most each error may be: the worst measured over seeds 0–19 (#79, #728), a third over.
    struct Bands {
        /// Most of it from the pushes, which an accelerometer reads as tilt.
        tilt_error_deg: f32,
        /// Through the pushes and the turn.
        heading_error_deg: f32,
        height_error_m: f32,
        /// The drift the pushes leave, and an accelerometer bias, which nothing measures.
        end_speed_mps: f32,
    }
    let noise_free = [SensorModelConfig::noise_free()];
    // Among them the worst of the 20 for height (12, 13), heading (14), tilt (15), and speed (19).
    let noisy = [0, 12, 13, 14, 15, 19].map(|seed| SensorModelConfig {
        seed,
        ..Default::default()
    });
    let rows: [(&str, f32, &[SensorModelConfig], Bands); 3] = [
        (
            "noise-free",
            1.0,
            &noise_free,
            // Measured 6.7°, 7.5°, 0.20 m, 0.07 m/s.
            Bands {
                tilt_error_deg: 9.0,
                heading_error_deg: 10.0,
                height_error_m: 0.27,
                end_speed_mps: 0.1,
            },
        ),
        (
            "noisy",
            1.0,
            &noisy,
            // Measured 7.3°, 9.1°, 0.25 m, 0.39 m/s.
            Bands {
                tilt_error_deg: 9.8,
                heading_error_deg: 12.2,
                height_error_m: 0.33,
                end_speed_mps: 0.52,
            },
        ),
        (
            // RealFlight at 223 Hz under the 250 Hz loop.
            "noisy, physics 12% ahead of the ticks",
            1.12,
            &noisy,
            // Measured 9.9°, 10.1°, 0.26 m, 0.35 m/s.
            Bands {
                tilt_error_deg: 13.2,
                heading_error_deg: 13.5,
                height_error_m: 0.34,
                end_speed_mps: 0.46,
            },
        ),
    ];
    for (name, time_scale, sensors, bands) in rows {
        let mut plant = Plant::clean(airframes::quad_x());
        plant.perturbations.time_scale = time_scale;
        for &config in sensors {
            let flown = fly_stick_pushes(&plant, config);
            let row = format!("{name}, seed {}: {flown:?}", config.seed);
            check!(flown.tilt_deg > 15.0, "the pushes should tilt it; {row}");
            check!(flown.tilt_error_deg < bands.tilt_error_deg, "{row}");
            check!(flown.heading_error_deg < bands.heading_error_deg, "{row}");
            check!(flown.height_error_m < bands.height_error_m, "{row}");
            check!(flown.end_speed_mps < bands.end_speed_mps, "{row}");
            check!(flown.end_height_m > 5.0, "{row}");
        }
    }
}

#[test]
fn a_waypoint_with_no_position_to_fly_by_is_hovered_level() {
    /// Worst tilt, in degrees, and distance from 8 m over the start at the end, in m: both
    /// measured 0 in still air (#241). Flown on a position of 0 they are 39° and 578 m.
    const TILT_DEG: f32 = 0.5;
    const OFF_M: f32 = 0.1;

    let plant = Plant::clean(airframes::quad_x());
    // Guidance alone: the failsafe's land on the missing position held off.
    let failsafe = EstimatorFailsafeConfig {
        lost_for_s: 1e6,
        ..Default::default()
    };
    let mut flight_loop = sensed_loop_on(
        &plant,
        SensorModelConfig::noise_free(),
        ClimbThen::new(|_| {
            ControlInput::Waypoint(WaypointCommand {
                position_m: Vec2::new(10.0, 0.0),
                altitude_m: 8.0,
                ..Default::default()
            })
        }),
        FlyOn::Estimate,
        failsafe,
    );
    let mut tilt_deg = 0.0_f32;
    fly(&mut flight_loop, 40.0, |flight_loop, _| {
        let truth = flight_loop.vehicle().truth();
        tilt_deg = tilt_deg.max(tilt_between_deg(
            &truth.attitude,
            &UnitQuaternion::identity(),
        ));
    });

    let vehicle = flight_loop.vehicle();
    check!(tilt_deg < TILT_DEG);
    check!((vehicle.truth().position_m - Vec3::new(0.0, 0.0, 8.0)).norm() < OFF_M);
    let everything_but_horizontal = EstimatorHealth {
        tilt: true,
        heading: true,
        vertical: true,
        horizontal: false,
    };
    check!(vehicle.estimator().health() == everything_but_horizontal);
}

/// A link that arms, climbs, and hovers on altitude hold, flies `stick` for its last 2 s, and goes
/// quiet.
struct LostLink {
    elapsed_s: f32,
    stick: f32,
    requested_arm: bool,
    armed: bool,
}

impl LostLink {
    /// When it arms, once the failsafe has taken the link up and the estimate aligned (an arm
    /// before is refused), and how long it climbs, in s.
    const ARM_S: f32 = DEFAULT_ALIGN_S + 0.5;
    const CLIMB_S: f32 = 4.0;
    /// When it was last heard, in s.
    const LAST_HEARD_S: f32 = 14.0;

    fn new(stick: f32) -> Self {
        Self {
            elapsed_s: 0.0,
            stick,
            requested_arm: false,
            armed: false,
        }
    }
}

impl Commander for LostLink {
    fn next_command(&mut self, dt: f32, _state: &VehicleState) -> Command {
        self.elapsed_s += dt;
        if self.elapsed_s >= Self::ARM_S && !self.requested_arm {
            self.requested_arm = true;
            self.armed = true;
        }
        let climb = if self.elapsed_s < Self::ARM_S + Self::CLIMB_S {
            1.0
        } else if self.elapsed_s > Self::LAST_HEARD_S - 2.0 {
            self.stick
        } else {
            0.0
        };
        Command::new(
            self.armed,
            ControlInput::AltitudeHold(AltitudeHoldCommand {
                climb,
                ..Default::default()
            }),
        )
    }
}

impl LinkedCommander for LostLink {
    fn since_update_s(&self) -> Option<f32> {
        Some((self.elapsed_s - Self::LAST_HEARD_S).max(0.0))
    }

    fn sync_arm(&mut self, armed: bool) {
        self.armed = armed;
    }

    fn sync_regime(&mut self, _regime: FlightRegime) {}
}

#[test]
fn a_lost_link_holds_the_height_without_a_position() {
    /// The furthest the height may go from where the hold took over, in m, over 30 s: a third
    /// over the worst measured over seeds 0–19, 0.098 m from a hover (seed 13) and 1.58 m from a
    /// full climb (seed 16), which is the braking (#715, #728).
    const FROM_HOVER_M: f32 = 0.13;
    const FROM_CLIMB_M: f32 = 2.1;

    // The hold alone, past the land a link lost for good ends in
    // (`a_link_lost_for_good_lands_without_a_position`).
    let failsafe = FailsafeConfig {
        land_after_s: 0.0,
        ..FailsafeConfig::default()
    };
    let engaged_s = LostLink::LAST_HEARD_S + failsafe.timeout_s;
    for (stick, band_m) in [(0.0, FROM_HOVER_M), (1.0, FROM_CLIMB_M)] {
        // Motors 10% weak, as tuned, and 10% strong: hover thrust alone sinks or climbs.
        for thrust in [0.9, 1.0, 1.1] {
            for seed in [0, 10, 13, 16] {
                let mut plant = Plant::clean(airframes::quad_x());
                plant.perturbations.motor_thrust_scale = [thrust; 8];
                let sensors = SensorModelConfig {
                    seed,
                    ..Default::default()
                };
                let commander = FailsafeCommander::new(
                    LostLink::new(stick),
                    HoldCommander::default(),
                    failsafe,
                )
                .expect("valid config");
                let mut flight_loop = sensed_loop(&plant, sensors, commander);
                let mut held_m = 0.0;
                let mut off_m = 0.0_f32;
                fly_linked(&mut flight_loop, engaged_s + 30.0, |flight_loop, t| {
                    let height_m = flight_loop.vehicle().truth().position_m.z;
                    if t <= engaged_s {
                        held_m = height_m;
                    } else {
                        off_m = off_m.max((height_m - held_m).abs());
                    }
                });
                let row = format!("stick {stick}, thrust {thrust}, seed {seed}");
                check!(held_m > 5.0, "{row}: should be flying");
                check!(off_m < band_m, "{row}: left {held_m:.1} m by {off_m:.3} m");
            }
        }
    }
}

/// A link lost for good over a vehicle with no position estimate: the hold keeps the height,
/// then lands level where it is (`FS_LAND_AFTER`), and disarms on the ground (#1034).
#[test]
fn a_link_lost_for_good_lands_without_a_position() {
    /// Seconds past the hold, the descent at `land_speed_mps`, and the touchdown hold the land
    /// may take: the descent's ramp and the detector's descent check measured 0.3–0.7 s over
    /// seeds 0, 10, 13, 16 and thrust 0.9–1.1, and the rest is margin.
    const OVERHEAD_S: f32 = 1.5;

    let failsafe = FailsafeConfig::default();
    let land_speed_mps = airframes::quad_x().guidance.land_speed_mps;
    let engaged_s = LostLink::LAST_HEARD_S + failsafe.timeout_s;
    // Motors 10% weak, as tuned, and 10% strong: hover thrust alone sinks or climbs.
    for thrust in [0.9, 1.0, 1.1] {
        for seed in [0, 10, 13, 16] {
            let mut plant = Plant::clean(airframes::quad_x());
            plant.perturbations.motor_thrust_scale = [thrust; 8];
            let sensors = SensorModelConfig {
                seed,
                ..Default::default()
            };
            let commander =
                FailsafeCommander::new(LostLink::new(0.0), HoldCommander::default(), failsafe)
                    .expect("valid config");
            let mut flight_loop = sensed_loop(&plant, sensors, commander);
            let mut held_m = 0.0;
            let mut disarmed: Option<(f32, f32)> = None;
            fly_linked(&mut flight_loop, engaged_s + 40.0, |flight_loop, t| {
                let height_m = flight_loop.vehicle().truth().position_m.z;
                if t <= engaged_s {
                    held_m = height_m;
                } else if !flight_loop.armed() && disarmed.is_none() {
                    disarmed = Some((t - engaged_s, height_m));
                }
            });
            let row = format!("thrust {thrust}, seed {seed}");
            check!(held_m > 5.0, "{row}: should be flying");
            let by_s = failsafe.land_after_s
                + held_m / land_speed_mps
                + failsafe.touchdown.hold_s
                + OVERHEAD_S;
            check!(
                disarmed.is_some_and(|(s, height_m)| s <= by_s && height_m < 0.05),
                "{row}: from {held_m:.1} m, disarmed (s, m) {disarmed:?}, by {by_s:.1} s"
            );
        }
    }
}

/// A link that asks to arm once at `arm_s`, on the ground under a waypoint at 0 m and
/// `position_m`, and is last heard at `last_heard_s`.
struct ArmsOnTheGround {
    position_m: Vec2,
    elapsed_s: f32,
    arm_s: f32,
    last_heard_s: f32,
    requested_arm: bool,
    armed: bool,
}

impl Commander for ArmsOnTheGround {
    fn next_command(&mut self, dt: f32, _state: &VehicleState) -> Command {
        self.elapsed_s += dt;
        if self.elapsed_s >= self.arm_s && !self.requested_arm {
            self.requested_arm = true;
            self.armed = true;
        }
        let waypoint = WaypointCommand {
            position_m: self.position_m,
            ..Default::default()
        };
        Command::new(self.armed, ControlInput::Waypoint(waypoint))
    }
}

impl LinkedCommander for ArmsOnTheGround {
    fn since_update_s(&self) -> Option<f32> {
        Some((self.elapsed_s - self.last_heard_s).max(0.0))
    }

    fn sync_arm(&mut self, armed: bool) {
        self.armed = armed;
    }

    fn sync_regime(&mut self, _regime: FlightRegime) {}
}

/// A copter armed on the ground whose link is lost for good disarms there flown on an estimate
/// too, under the estimator failsafe: on [`ComplementaryFilter`], which has no position, held at
/// none (the estimator failsafe lands one held at a position before the link is lost), and on
/// [`FusionNav`] with GNSS (#1047).
#[test]
fn a_link_lost_for_good_on_the_ground_disarms_on_an_estimate() {
    /// The longest from the last message to the disarm, in s: ArduPilot's `FS_GCS_TIMEOUT` (5 s),
    /// when `Copter::should_disarm_on_failsafe` disarms a landed copter, and 0.1 s of margin
    /// (measured 5.004 s on every row). These seeds' climb rate settles at once; a noisier one
    /// takes longer (2 of `FusionNav`'s seeds 0 to 99 pass 5.1 s, 12.4 s at worst).
    const DISARM_BY_S: f32 = 5.1;

    fn disarm_s<E: Estimator>(
        estimator: E,
        seed: u64,
        arm_s: f32,
        position_m: Vec2,
    ) -> (Option<(f32, f32)>, bool) {
        let sensors = SensorModelConfig {
            seed,
            ..Default::default()
        };
        let last_heard_s = arm_s + 4.0;
        let link = ArmsOnTheGround {
            position_m,
            elapsed_s: 0.0,
            arm_s,
            last_heard_s,
            requested_arm: false,
            armed: false,
        };
        let commander =
            FailsafeCommander::new(link, HoldCommander::default(), FailsafeConfig::default())
                .expect("valid config");
        let mut flight_loop = sensed_loop_with(
            &Plant::clean(airframes::quad_x()),
            sensors,
            commander,
            estimator,
            FlyOn::Estimate,
            EstimatorFailsafeConfig::default(),
        );
        let mut armed_at_loss = false;
        let mut disarmed: Option<(f32, f32)> = None;
        let mut armed_again = false;
        fly_linked(&mut flight_loop, last_heard_s + 30.0, |flight_loop, t| {
            let armed = flight_loop.armed();
            if t <= last_heard_s {
                armed_at_loss = armed;
            } else if disarmed.is_some() {
                armed_again |= armed;
            } else if armed_at_loss && !armed {
                let height_m = flight_loop.vehicle().truth().position_m.z;
                disarmed = Some((t - last_heard_s, height_m));
            }
        });
        (disarmed, armed_again)
    }

    for seed in [0, 10, 13, 16] {
        // Each arms once the estimate is trusted: aligned, and for `FusionNav` positioned.
        let rows = [
            (
                "ComplementaryFilter",
                disarm_s(
                    ComplementaryFilter::default(),
                    seed,
                    8.0,
                    Vec2::repeat(f32::NAN),
                ),
            ),
            (
                "FusionNav",
                disarm_s(FusionNav::default(), seed, 20.0, Vec2::zeros()),
            ),
        ];
        for (estimator, (disarmed, armed_again)) in rows {
            let row = format!("{estimator}, seed {seed}: disarmed (s, m) {disarmed:?}");
            check!(
                disarmed.is_some_and(|(s, m)| s <= DISARM_BY_S && m < 0.05),
                "{row}"
            );
            check!(!armed_again, "{row}");
        }
    }
}

/// Arms at 8 s, once the estimate has aligned, holds `altitude_m` at no position, then from
/// [`LOSES_AT_S`](Self::LOSES_AT_S) flies 10 m north, to a position [`ComplementaryFilter`] never
/// has.
struct HoldsThenGoesNorth {
    altitude_m: f32,
    elapsed_s: f32,
}

impl HoldsThenGoesNorth {
    const LOSES_AT_S: f32 = 30.0;
}

impl Commander for HoldsThenGoesNorth {
    fn next_command(&mut self, dt: f32, _state: &VehicleState) -> Command {
        self.elapsed_s += dt;
        let position_m = if self.elapsed_s < Self::LOSES_AT_S {
            Vec2::repeat(f32::NAN)
        } else {
            Vec2::new(10.0, 0.0)
        };
        let waypoint = WaypointCommand {
            position_m,
            altitude_m: self.altitude_m,
            ..Default::default()
        };
        Command::new(self.elapsed_s > 8.0, ControlInput::Waypoint(waypoint))
    }
}

/// The estimator failsafe's land of a waypoint whose position is lost disarms a copter already on
/// the ground, which never descends, within 1.1 s of its start; from a 5 m hover, only once it is
/// down, though its descent speeds up so gently that the copter is as still as on the ground for
/// longer than the touchdown hold (#1066).
#[test]
fn an_estimator_failsafes_land_disarms_on_the_ground_wherever_it_starts() {
    /// The longest from the land's start to the disarm on the ground, in s: ArduCopter's
    /// `LAND_DETECTOR_TRIGGER_SEC` and PX4's `MulticopterLandDetector` both wait 1 s; 0.1 s of
    /// margin (measured 1.00 s on every seed).
    const DISARM_BY_S: f32 = 1.1;
    /// The descent's acceleration, in m/s²: 2 s to pass the 0.1 m/s that counts as stopped.
    const GENTLE_DESCENT_MPS2: f32 = 0.05;
    let mut plant = Plant::clean(airframes::quad_x());
    plant.airframe.guidance.descent_accel_mps2 = GENTLE_DESCENT_MPS2;
    for seed in [0, 10, 13, 16] {
        for hover_m in [0.0, 5.0] {
            let sensors = SensorModelConfig {
                seed,
                ..Default::default()
            };
            let commander = HoldsThenGoesNorth {
                altitude_m: hover_m,
                elapsed_s: 0.0,
            };
            let mut flight_loop = sensed_loop(&plant, sensors, commander);
            // The start of the land, in s, and the true height there, in m.
            let mut land: Option<(f32, f32)> = None;
            let mut disarmed: Option<(f32, f32)> = None;
            let mut armed_again = false;
            fly(&mut flight_loop, 60.0, |flight_loop, t| {
                let height_m = flight_loop.vehicle().truth().position_m.z;
                if flight_loop.commander().is_landing() {
                    land.get_or_insert((t, height_m));
                }
                if disarmed.is_some() {
                    armed_again |= flight_loop.armed();
                } else if land.is_some() && !flight_loop.armed() {
                    disarmed = Some((t, height_m));
                }
            });
            let row = format!(
                "from {hover_m} m, seed {seed}: land (s, m) {land:?}, disarmed {disarmed:?}"
            );
            let (Some((land_s, land_m)), Some((disarm_s, disarm_m))) = (land, disarmed) else {
                panic!("{row}: should land and disarm");
            };
            // The estimated height drifts by the barometer's noise.
            check!((land_m - hover_m).abs() < 0.5, "{row}");
            check!(disarm_m < ON_GROUND_M, "{row}: disarmed off the ground");
            check!(!armed_again, "{row}");
            if hover_m == 0.0 {
                check!(disarm_s - land_s <= DISARM_BY_S, "{row}");
            }
        }
    }
}

/// A link that arms, climbs on altitude hold, hovers, then lands at `position_m`.
struct LandsAt {
    position_m: Vec2,
    elapsed_s: f32,
    requested_arm: bool,
    armed: bool,
}

impl LandsAt {
    /// When it arms, once the failsafe has taken the link up and the estimate aligned (an arm
    /// before is refused), stops climbing, and lands, in s.
    const ARM_S: f32 = DEFAULT_ALIGN_S + 0.5;
    const CLIMB_END_S: f32 = Self::ARM_S + 4.0;
    const LAND_S: f32 = Self::ARM_S + 8.0;
}

impl Commander for LandsAt {
    fn next_command(&mut self, dt: f32, _state: &VehicleState) -> Command {
        self.elapsed_s += dt;
        if self.elapsed_s >= Self::ARM_S && !self.requested_arm {
            self.requested_arm = true;
            self.armed = true;
        }
        let input = if self.elapsed_s < Self::LAND_S {
            let climb = if self.elapsed_s < Self::CLIMB_END_S {
                1.0
            } else {
                0.0
            };
            ControlInput::AltitudeHold(AltitudeHoldCommand {
                climb,
                ..Default::default()
            })
        } else {
            ControlInput::Land(LandCommand {
                position_m: self.position_m,
            })
        };
        Command::new(self.armed, input)
    }
}

impl LinkedCommander for LandsAt {
    fn since_update_s(&self) -> Option<f32> {
        Some(0.0)
    }

    fn sync_arm(&mut self, armed: bool) {
        self.armed = armed;
    }

    fn sync_regime(&mut self, _regime: FlightRegime) {}
}

/// Longest from touchdown to disarm on a land, in s: PX4's land detector waits 1 s
/// (`MulticopterLandDetector::_update_topics`, near the ground) and ArduPilot's
/// `LAND_DETECTOR_TRIGGER_SEC` 1 s; measured 1.04 s with no position (#421), so 0.46 s of
/// margin. On a failsafe land with GNSS fused, seeds 0–9 measure at most 1.05 s but for
/// [`CLIMB_RATE_TAIL`]; over seeds 0–99, 1 land from 5 m in 100 exceeds it, the noisy climb
/// rate's tail (#923, #937, #942).
const DISARM_WITHIN_S: f32 = 1.5;

/// The lands of [`a_failsafe_land_with_gnss_fused_disarms_on_touchdown`] in the climb rate's
/// tail, and the longest each may take from touchdown to disarm, in s: from 5 m on seed 0 a
/// GNSS solution measured 36 ms after touchdown leaves the climb rate at 0.09–0.11 m/s for a
/// second, and the land waits 2.26 s; 0.5 s of margin (#942). TODO(#937): within
/// [`DISARM_WITHIN_S`] once touchdown has a second evidence.
const CLIMB_RATE_TAIL: [(&str, f32); 1] = [("from 5 m, seed 0", 2.75)];

#[test]
fn a_land_with_no_position_descends_level_and_disarms() {
    /// Mean sink from 4 m to 1 m, in m/s: PX4's `MPC_LAND_SPEED` (0.7), the land speed copter
    /// guidance defaults to, ± 0.1. Measured 0.698–0.709 (#421, #728).
    const LAND_SPEED_MPS: f32 = 0.7;
    const SINK_BAND_MPS: f32 = 0.1;
    /// Change in the estimated heading from the land's start to the disarm, in degrees: guidance
    /// holds it, as PX4's `FlightTaskDescend` keeps its heading. Twice the most measured, 0.49°
    /// (#728); the true heading turns more with the estimate's heading drift
    /// (#421).
    const HEADING_DEG: f32 = 1.0;
    /// True height under which the vehicle is on the ground, in m: it rests at 0.00 on the sim's
    /// ground, so 3 cm is contact settling, not a hop off it.
    const ON_GROUND_M: f32 = 0.03;

    for (name, airframe) in [
        ("quad_x", airframes::quad_x()),
        ("heavy_quad", airframes::heavy_quad()),
    ] {
        // On the estimate, with no horizontal position: NaN, and 10 m north, which it can't fly
        // to and ignores. On the truth, with a position: NaN, no position to hold, in a 3 m/s
        // crosswind that carries it off the spot it climbed from.
        let nan = Vec2::repeat(f32::NAN);
        let crosswind_mps = Vec3::new(0.0, 3.0, 0.0);
        for (fly_on, land_m, wind_mps) in [
            (FlyOn::Estimate, nan, Vec3::zeros()),
            (FlyOn::Estimate, Vec2::new(10.0, 0.0), Vec3::zeros()),
            (FlyOn::Truth, nan, crosswind_mps),
        ] {
            // Motors 10% weak, as tuned, and 10% strong: hover thrust alone sinks or climbs.
            for thrust in [0.9, 1.0, 1.1] {
                for seed in [0, 10] {
                    let wind = Wind {
                        steady_mps: wind_mps,
                        gust: None,
                    };
                    let mut plant = Plant::in_wind(airframe, wind);
                    plant.perturbations.motor_thrust_scale = [thrust; 8];
                    let sensors = SensorModelConfig {
                        seed,
                        ..Default::default()
                    };
                    let commander = FailsafeCommander::new(
                        LandsAt {
                            position_m: land_m,
                            elapsed_s: 0.0,
                            requested_arm: false,
                            armed: false,
                        },
                        HoldCommander::default(),
                        FailsafeConfig::default(),
                    )
                    .expect("valid config");
                    let mut flight_loop = sensed_loop_on(
                        &plant,
                        sensors,
                        commander,
                        fly_on,
                        EstimatorFailsafeConfig::default(),
                    );
                    let mut below_4_m_s = None;
                    let mut below_1_m_s = None;
                    let mut touchdown_s = None;
                    let mut disarm = None;
                    let mut land_heading_rad = f32::NAN;
                    let mut level = true;
                    fly_linked(&mut flight_loop, 60.0, |flight_loop, t| {
                        let truth = flight_loop.vehicle().truth();
                        let height_m = truth.position_m.z;
                        if t < LandsAt::LAND_S {
                            land_heading_rad = flight_loop.state().heading_rad;
                            return;
                        }
                        if let (None, Setpoint::Attitude(setpoint)) =
                            (disarm, flight_loop.setpoint())
                        {
                            // `==` is false for NaN: a NaN tilt isn't level.
                            level &= setpoint.roll_rad == 0.0 && setpoint.pitch_rad == 0.0;
                        }
                        if height_m < 4.0 {
                            below_4_m_s.get_or_insert(t);
                        }
                        if height_m < 1.0 {
                            below_1_m_s.get_or_insert(t);
                        }
                        if height_m < ON_GROUND_M {
                            touchdown_s.get_or_insert(t);
                        }
                        if disarm.is_none() && !flight_loop.armed() {
                            disarm = Some((t, height_m, flight_loop.state().heading_rad));
                        }
                    });
                    let row = format!(
                        "{name} on {fly_on:?}, land at ({}, {}), thrust {thrust}, seed {seed}",
                        land_m.x, land_m.y
                    );
                    let (
                        Some(from_s),
                        Some(to_s),
                        Some(touchdown_s),
                        Some((disarm_s, disarm_m, heading_rad)),
                    ) = (below_4_m_s, below_1_m_s, touchdown_s, disarm)
                    else {
                        panic!("{row}: should descend through 4 and 1 m, touch down, and disarm");
                    };
                    let sink_mps = 3.0 / (to_s - from_s);
                    let turned_deg = wrap_angle(heading_rad - land_heading_rad)
                        .abs()
                        .to_degrees();
                    check!(
                        (sink_mps - LAND_SPEED_MPS).abs() < SINK_BAND_MPS,
                        "{row}: sank at {sink_mps:.2} m/s"
                    );
                    check!(level, "{row}: asked for a tilt");
                    check!(disarm_m < ON_GROUND_M, "{row}: disarmed {disarm_m:.2} m up");
                    check!(
                        disarm_s - touchdown_s < DISARM_WITHIN_S,
                        "{row}: disarmed {:.2} s after touchdown",
                        disarm_s - touchdown_s
                    );
                    check!(turned_deg < HEADING_DEG, "{row}: turned {turned_deg:.1}°");
                }
            }
        }
    }
}

/// A companion that repeats its arm request on every 0.2 s pass (`link_pilot`'s interval):
/// climbs, then flies what `then` says at each second. The test stops its stream and asks once
/// more.
struct StreamsArm {
    elapsed_s: f32,
    /// When it last sent, in s.
    sent_s: f32,
    /// Whether it repeats its arm request.
    streams: bool,
    /// The latched arm request, as the link holds it.
    armed: bool,
    /// What it flies after the climb.
    then: Flight,
}

impl StreamsArm {
    /// Time between its passes, in s: `link_pilot`'s `SEND_INTERVAL`.
    const PASS_S: f32 = 0.2;
    const CLIMB_END_S: f32 = LandsAt::ARM_S + 4.0;

    fn new(then: Flight) -> Self {
        Self {
            elapsed_s: 0.0,
            sent_s: 0.0,
            streams: true,
            armed: false,
            then,
        }
    }
}

impl Commander for StreamsArm {
    fn next_command(&mut self, dt: f32, _state: &VehicleState) -> Command {
        self.elapsed_s += dt;
        if self.streams && self.elapsed_s - self.sent_s >= Self::PASS_S {
            self.sent_s = self.elapsed_s;
            self.armed |= self.elapsed_s >= LandsAt::ARM_S;
        }
        let input = if self.elapsed_s < Self::CLIMB_END_S {
            ControlInput::AltitudeHold(AltitudeHoldCommand {
                climb: 1.0,
                ..Default::default()
            })
        } else {
            (self.then)(self.elapsed_s)
        };
        Command::new(self.armed, input)
    }
}

impl LinkedCommander for StreamsArm {
    fn since_update_s(&self) -> Option<f32> {
        Some(0.0)
    }

    fn sync_arm(&mut self, armed: bool) {
        self.armed = armed;
    }

    fn sync_regime(&mut self, _regime: FlightRegime) {}
}

/// A waypoint 10 m north, which the reference filter has no position for: the estimator
/// failsafe lands.
fn to_the_north(_t: f32) -> ControlInput {
    ControlInput::Waypoint(WaypointCommand {
        position_m: Vec2::new(10.0, 0.0),
        ..Default::default()
    })
}

/// A hold, then the companion's own land at no position, at [`LandsAt::LAND_S`].
fn holds_then_lands(t: f32) -> ControlInput {
    if t < LandsAt::LAND_S {
        ControlInput::AltitudeHold(AltitudeHoldCommand::default())
    } else {
        ControlInput::Land(LandCommand {
            position_m: Vec2::repeat(f32::NAN),
        })
    }
}

/// A companion still repeating its arm request after a land disarms the vehicle doesn't re-arm
/// it, whether the estimator failsafe landed it (#925) or the companion did (#933); once its
/// requests stop for the default 1 s re-arm quiet, a new one does.
#[test]
fn a_land_stays_disarmed_while_the_arm_request_repeats() {
    /// How long the stream goes on after the disarm, in s: tens of its passes.
    const STREAM_AFTER_S: f32 = 10.0;
    /// How long the companion stays quiet before asking again, in s: past the default 1 s
    /// `DEFAULT_REARM_QUIET_S`, clear of rounding.
    const QUIET_S: f32 = 1.5;
    let lands: [(&str, Flight); 2] = [
        ("the estimator failsafe's land", to_the_north),
        ("the companion's land", holds_then_lands),
    ];
    for (land, then) in lands {
        for seed in [0, 10] {
            let plant = Plant::clean(airframes::quad_x());
            let sensors = SensorModelConfig {
                seed,
                ..Default::default()
            };
            let commander = FailsafeCommander::new(
                StreamsArm::new(then),
                HoldCommander::default(),
                FailsafeConfig::default(),
            )
            .expect("valid config");
            let mut flight_loop = sensed_loop(&plant, sensors, commander);
            let mut flew = false;
            let mut disarm = None;
            let mut armed_after_land = None;
            let mut asked_s = None;
            for tick in 1..=ticks(60.0) {
                let t = seconds(tick);
                let health = flight_loop.vehicle().estimator().health();
                // Before the companion's pass, as a host polls the link after it.
                flight_loop.commander_mut().update_health(health);
                let landed = flight_loop.guidance().landed();
                let commander = flight_loop.commander_mut();
                commander.set_landed(landed);
                commander.inner_mut().set_landed(landed);
                let companion = flight_loop.commander_mut().inner_mut().primary_mut();
                match (disarm, asked_s) {
                    (Some((at_s, _)), None) if t >= at_s + STREAM_AFTER_S + QUIET_S => {
                        companion.armed = true;
                        asked_s = Some(t);
                    }
                    (Some((at_s, _)), None) if t >= at_s + STREAM_AFTER_S => {
                        companion.streams = false;
                    }
                    _ => {}
                }
                flight_loop.step(TICK);
                let armed = flight_loop.armed();
                flew |= armed;
                if flew && disarm.is_none() && !armed {
                    disarm = Some((t, flight_loop.vehicle().truth().position_m.z));
                }
                if disarm.is_some() && armed && armed_after_land.is_none() {
                    armed_after_land = Some(t);
                }
                if asked_s.is_some_and(|asked_s| t > asked_s + 1.0) {
                    break;
                }
            }
            let row = format!(
                "{land}, seed {seed}: disarmed (s, m up) at {disarm:?}, asked again at \
                 {asked_s:?}, armed again at {armed_after_land:?}"
            );
            let (Some((disarm_s, disarm_m)), Some(asked_s)) = (disarm, asked_s) else {
                panic!("{row}: should land, disarm, and ask again");
            };
            check!(disarm_m < ON_GROUND_M, "{row}: disarmed off the ground");
            check!(
                armed_after_land.is_some_and(|armed_s| armed_s >= asked_s),
                "{row}: re-armed while the request repeated"
            );
            check!(disarm_s + STREAM_AFTER_S < asked_s, "{row}");
        }
    }
}

/// What a commander flies at each second.
type Flight = fn(f32) -> ControlInput;

/// A sensor that stops reading.
#[derive(Debug, Clone, Copy)]
enum Sensor {
    Barometer,
    Magnetometer,
}

/// The reference filter, with `lost`'s readings, if any, dropped from `after_s` on.
struct Losing {
    filter: ComplementaryFilter,
    lost: Option<Sensor>,
    after_s: f32,
    elapsed_s: f32,
}

impl Estimator for Losing {
    fn estimate(&mut self, dt: Duration, frame: &SensorFrame) -> VehicleState {
        self.elapsed_s += dt.as_secs_f32();
        let mut frame = *frame;
        if self.elapsed_s >= self.after_s {
            match self.lost {
                Some(Sensor::Barometer) => frame.baro = None,
                Some(Sensor::Magnetometer) => frame.mag = None,
                None => {}
            }
        }
        self.filter.estimate(dt, &frame)
    }

    fn health(&self) -> EstimatorHealth {
        self.filter.health()
    }
}

#[test]
fn a_waypoint_that_loses_its_position_lands_and_a_hover_that_loses_its_height_descends() {
    /// When the sensor stops, in s: hovering at about 10 m after the climb.
    const LOST_S: f32 = 12.0;
    /// Height under which the vehicle is on the ground, in m (as in the land test).
    const ON_GROUND_M: f32 = 0.03;

    let hover = |_| ControlInput::AltitudeHold(AltitudeHoldCommand::default());
    let to_10_m_north = |_| {
        ControlInput::Waypoint(WaypointCommand {
            position_m: Vec2::new(10.0, 0.0),
            altitude_m: 4.0,
            ..Default::default()
        })
    };
    // (what, its flight, the sensor lost, lands, descends): a waypoint to a position lands once
    // the flight has had none for a second, as the reference filter never has one; a flight on
    // the height descends once it has had none for a second, a land included.
    let rows: [(&str, Flight, Option<Sensor>, bool, bool); 4] = [
        (
            "height, holding altitude",
            hover,
            Some(Sensor::Barometer),
            false,
            true,
        ),
        (
            "position, then height, to a waypoint",
            to_10_m_north,
            Some(Sensor::Barometer),
            true,
            true,
        ),
        (
            "heading, holding altitude",
            hover,
            Some(Sensor::Magnetometer),
            false,
            false,
        ),
        ("position, to a waypoint", to_10_m_north, None, true, false),
    ];
    for (what, flight, lost, lands, descends) in rows {
        for seed in [0, 10] {
            let plant = Plant::clean(airframes::quad_x());
            let sensors = SensorModelConfig {
                seed,
                ..Default::default()
            };
            let estimator = Losing {
                filter: ComplementaryFilter::default(),
                lost,
                after_s: LOST_S,
                elapsed_s: 0.0,
            };
            let mut flight_loop = sensed_loop_with(
                &plant,
                sensors,
                ClimbThen::new(flight),
                estimator,
                FlyOn::Estimate,
                EstimatorFailsafeConfig::default(),
            );
            let (mut landed, mut descended) = (false, false);
            let mut level = true;
            let mut disarm = None;
            fly(&mut flight_loop, 60.0, |flight_loop, t| {
                let failsafe = flight_loop.commander();
                landed |= failsafe.is_landing();
                descended |= failsafe.is_descending();
                if (failsafe.is_landing() || failsafe.is_descending())
                    && let Setpoint::Attitude(setpoint) = flight_loop.setpoint()
                {
                    level &= setpoint.roll_rad == 0.0 && setpoint.pitch_rad == 0.0;
                }
                if disarm.is_none() && (landed || descended) && !flight_loop.armed() {
                    disarm = Some((t, flight_loop.vehicle().truth().position_m.z));
                }
            });
            let row = format!(
                "{what}, seed {seed}: landed {landed}, descended {descended}, disarmed {disarm:?}"
            );
            let height_m = flight_loop.vehicle().truth().position_m.z;
            check!(landed == lands && descended == descends, "{row}");
            if !lands && !descends {
                check!(flight_loop.armed(), "{row}: at {height_m:.1} m");
                continue;
            }
            check!(level, "{row}: asked for a tilt");
            check!(
                disarm.is_some_and(|(_, height_m)| height_m < ON_GROUND_M),
                "{row}"
            );
        }
    }
}

#[test]
fn a_hover_that_loses_its_height_descends_and_disarms_on_the_ground() {
    /// When the barometer stops, in s after the estimate starts: hovering after the climb.
    const LOST_S: f32 = 16.0;
    /// Height under which the vehicle is on the ground, in m (as in the land test).
    const ON_GROUND_M: f32 = 0.03;
    /// Fastest touchdown, in m/s: the descend's sink rate, `DEFAULT_DESCEND_SPEED_MPS`. Its
    /// climb rate, integrated from the accelerometer alone, drifts toward reading a faster sink
    /// than the vehicle flies on this airframe, so it touches down slower: measured 0.46–0.85
    /// m/s from 6, 11, and 26 m (#736).
    const TOUCHDOWN_MPS: f32 = DEFAULT_DESCEND_SPEED_MPS;
    /// Latest disarm after touchdown, in s: held still for `DEFAULT_TOUCHDOWN_HOLD_S` (1 s,
    /// ArduCopter's `LAND_DETECTOR_TRIGGER_SEC`), then a `DEFAULT_CUT_S` (0.2 s) thrust cut that
    /// moves nothing, after three `DEFAULT_ACCEL_FILTER_S` (0.25 s) for the acceleration's
    /// low-pass to shed the landing's jolt; measured 1.50–1.81 s (#736).
    const DISARM_WITHIN_S: f32 =
        DEFAULT_TOUCHDOWN_HOLD_S + DEFAULT_CUT_S + 3.0 * DEFAULT_ACCEL_FILTER_S;

    // (what, climb past `ClimbThen`'s 4 s in s, then sink in s): the climb stick at full
    // either way.
    let rows = [
        ("from 6 m", 0.0, 4.0),
        ("from 11 m", 0.0, 0.0),
        ("from 26 m", 6.0, 0.0),
    ];
    // The airframe's drag, and none: without drag the climb rate drifts the other way and the
    // vehicle touches down faster than the descend's sink rate, 0.98–1.89 m/s measured (#736),
    // so that case is held only to touching down and disarming on the ground.
    let drags = [("its drag", None), ("no drag", Some(0.0))];
    for ((what, climb_s, sink_s), (drag, drag_n_per_mps), seed) in rows
        .into_iter()
        .flat_map(|row| drags.into_iter().map(move |drag| (row, drag)))
        .flat_map(|(row, drag)| [0, 10].map(|seed| (row, drag, seed)))
    {
        let flight = move |t: f32| {
            let climb = if t < 4.0 + climb_s {
                1.0
            } else if t < 4.0 + climb_s + sink_s {
                -1.0
            } else {
                0.0
            };
            ControlInput::AltitudeHold(AltitudeHoldCommand {
                climb,
                ..Default::default()
            })
        };
        let mut plant = Plant::clean(airframes::quad_x());
        if let Some(drag_n_per_mps) = drag_n_per_mps {
            plant.airframe.model.drag_n_per_mps = drag_n_per_mps;
        }
        let sensors = SensorModelConfig {
            seed,
            ..Default::default()
        };
        let estimator = Losing {
            filter: ComplementaryFilter::default(),
            lost: Some(Sensor::Barometer),
            after_s: LOST_S,
            elapsed_s: 0.0,
        };
        let mut flight_loop = sensed_loop_with(
            &plant,
            sensors,
            ClimbThen::new(flight),
            estimator,
            FlyOn::Estimate,
            EstimatorFailsafeConfig::default(),
        );
        let mut descending = false;
        let mut level = true;
        let mut touchdown = None;
        let mut last_climb_mps = 0.0;
        let mut disarm = None;
        fly(&mut flight_loop, 90.0, |flight_loop, t| {
            let truth = flight_loop.vehicle().truth();
            descending |= flight_loop.commander().is_descending();
            if !descending || disarm.is_some() {
                last_climb_mps = truth.velocity_mps.z;
                return;
            }
            if let Setpoint::Attitude(setpoint) = flight_loop.setpoint() {
                level &= setpoint.roll_rad == 0.0 && setpoint.pitch_rad == 0.0;
            }
            if touchdown.is_none() && truth.position_m.z < ON_GROUND_M {
                touchdown = Some((t, -last_climb_mps));
            }
            if !flight_loop.armed() {
                disarm = Some((t, truth.position_m.z));
            }
            last_climb_mps = truth.velocity_mps.z;
        });
        let row =
            format!("{what}, {drag}, seed {seed}: touched down {touchdown:?}, disarmed {disarm:?}");
        let (Some((touchdown_s, sink_mps)), Some((disarm_s, disarm_m))) = (touchdown, disarm)
        else {
            panic!("{row}: should descend, touch down, and disarm");
        };
        check!(level, "{row}: asked for a tilt");
        check!(
            drag_n_per_mps.is_some() || sink_mps < TOUCHDOWN_MPS,
            "{row}: touched down at {sink_mps:.2} m/s"
        );
        check!(disarm_m < ON_GROUND_M, "{row}: disarmed {disarm_m:.2} m up");
        check!(
            disarm_s - touchdown_s < DISARM_WITHIN_S,
            "{row}: disarmed {:.2} s after touchdown",
            disarm_s - touchdown_s
        );
    }
}

#[test]
fn arms_once_aligned_and_climbs_on_a_settled_estimate() {
    /// Worst tilt error from arming through a 4 s climb and 6 s hover, in degrees: PX4's EKF2
    /// calls its tilt aligned at 3° (`controlFusionModes`, its tilt variance under (3°)²).
    const TILT_DEG: f32 = 3.0;
    /// Worst heading error over the same, in degrees: the most measured, 1.3°, a third over
    /// (#728). Armed 5 s after an unaligned start it was 5.8°, and 44° on 8 times the gyro bias.
    const HEADING_DEG: f32 = 1.75;
    /// Latest arming after the start, in s: the alignment, the tick it ends on, and the tick
    /// its health takes to reach the commander (measured 2.008 s).
    const ARMED_BY_S: f32 = DEFAULT_ALIGN_S + 0.02;

    let default_bias_radps = SensorModelConfig::default().gyro_bias_radps;
    let rows = [0, 10, 20]
        .map(|seed| SensorModelConfig {
            seed,
            ..Default::default()
        })
        .into_iter()
        .chain([4.0, 8.0].map(|times| SensorModelConfig {
            gyro_bias_radps: default_bias_radps.component_mul(&Vec3::new(times, -times, times)),
            ..Default::default()
        }));
    for sensors in rows {
        let plant = Plant::clean(airframes::quad_x());
        let mut flight_loop = sensed_loop(
            &plant,
            sensors,
            ClimbThen::new(|_| ControlInput::AltitudeHold(AltitudeHoldCommand::default())),
        );
        let mut armed_s = None;
        let mut tilt_deg = 0.0_f32;
        let mut heading_deg = 0.0_f32;
        fly(&mut flight_loop, ARMED_BY_S + 10.0, |flight_loop, t| {
            if !flight_loop.armed() {
                return;
            }
            armed_s.get_or_insert(t);
            let truth = flight_loop.vehicle().truth();
            let estimate = flight_loop.state();
            tilt_deg = tilt_deg.max(tilt_between_deg(&estimate.attitude, &truth.attitude));
            let heading_error_rad = wrap_angle(estimate.heading_rad - truth.heading_rad);
            heading_deg = heading_deg.max(heading_error_rad.abs().to_degrees());
        });
        let row = format!(
            "seed {}, gyro bias {:?}: armed at {armed_s:?}, {tilt_deg:.2}°, {heading_deg:.2}°",
            sensors.seed, sensors.gyro_bias_radps
        );
        check!(armed_s.is_some_and(|s| s <= ARMED_BY_S), "{row}");
        check!(tilt_deg < TILT_DEG, "{row}");
        check!(heading_deg < HEADING_DEG, "{row}");
    }
}

/// ArduPilot's waypoint radius (`AC_WPNav`, `WPNAV_RADIUS_M`, 2 m): within it of a waypoint, a
/// copter has reached it. Both the route's acceptance radius and its track band.
const WPNAV_RADIUS_M: f32 = 2.0;

/// Climbs as [`ClimbThen`] does, then flies `route`.
struct ClimbThenRoute {
    climb: ClimbThen<fn(f32) -> ControlInput>,
    route: WaypointFollower<[WaypointCommand; 4]>,
}

impl ClimbThenRoute {
    fn new(route: [WaypointCommand; 4]) -> Self {
        let hover: fn(f32) -> ControlInput =
            |_| ControlInput::AltitudeHold(AltitudeHoldCommand::default());
        Self {
            climb: ClimbThen::once_positioned(hover),
            route: WaypointFollower::new(route)
                .expect("waypoints")
                .with_route_end(RouteEnd::Hold)
                .with_acceptance_radius(WPNAV_RADIUS_M),
        }
    }
}

impl Commander for ClimbThenRoute {
    fn next_command(&mut self, dt: f32, state: &VehicleState) -> Command {
        let climbing = self.climb.next_command(dt, state);
        if self.climb.elapsed_s < 4.0 {
            return climbing;
        }
        self.route.next_command(dt, state)
    }
}

/// Where `point` is on the leg from `from` to `to`: the fraction of the leg flown along it,
/// and the distance off its line, in m.
fn leg_position(point: Vec2, from: Vec2, to: Vec2) -> (f32, f32) {
    let leg = to - from;
    let along = (point - from).dot(&leg) / leg.norm_squared();
    (along, (point - (from + leg * along)).norm())
}

/// Latest a GNSS route may finish, in s: 80 m at 3 m/s after the 2 s alignment and 4 s climb,
/// with 10 s of corners and hold left before the flight's 90 s end.
const COMPLETED_BY_S: f32 = 80.0;
/// Furthest the estimate may stray from the truth on the noisy receiver, in m: the worst
/// measured over seeds 0–19, 4.51 m (seed 3), a third over (#862). The receiver's
/// start-relative error alone is its error now less its error at the first fix, at most
/// √2 × its 1.7 m σ, 2.4 m on each axis.
const NOISY_ESTIMATE_M: f32 = 6.0;
/// How far the truth may be from a leg's line or the route's end on the noisy receiver, in
/// m. It is wider than the waypoint radius because guidance holds the estimate within the
/// radius, and the estimate sits off the truth by the receiver's error now less its error at
/// the first fix: at most √2 × its 1.7 m σ ([`DEFAULT_GNSS_HORIZONTAL_ERROR_M`]), 2.4 m on
/// each axis. Radius plus 2σ: 6.81 m, 0.90 m over the worst of seeds 0–19 (4.23 m off a leg,
/// seed 0; 5.91 m from the end, seed 15) (#862).
const NOISY_TRUTH_M: f32 = WPNAV_RADIUS_M + 2.0 * SQRT_2 * DEFAULT_GNSS_HORIZONTAL_ERROR_M;

/// How a route flown on [`FusionNav`] went.
#[derive(Debug)]
struct RouteFlown {
    /// Furthest the true position strayed from a leg's line on its middle half, from the first
    /// corner on; the ends round the corners, which the follower switches 2 m short of.
    true_off_track_m: f32,
    /// Furthest the estimate strayed from the truth while the route was flown.
    estimate_error_m: f32,
    completed_s: Option<f32>,
    /// From the last corner at the end of a 10 s hold on it: the estimate's distance and the
    /// truth's.
    estimate_from_end_m: f32,
    truth_from_end_m: f32,
    /// Whether the horizontal health held from the climb's end.
    healthy: bool,
}

/// The host a flight runs on, as the SITL runner meets it.
#[derive(Debug, Clone, Copy)]
struct Host {
    /// Simulator seconds per tick's nominal `dt`: above 1, a host that ticks slower than the
    /// loop's rate while the simulator's physics keeps its own clock (RealFlight's follows the
    /// wall's at any exchange rate, #874).
    physics_per_tick: f32,
    /// Whether each tick's `dt` follows the simulator's clock as the runner's
    /// `run_on_sim_clock` gives it ([`SimClock`]), rather than the nominal [`TICK`].
    on_sim_clock: bool,
}

impl Host {
    /// A host that keeps the loop's rate.
    const KEEPING: Host = Host {
        physics_per_tick: 1.0,
        on_sim_clock: false,
    };
}

/// A simulator on its own clock: each step advances the copter's physics by `step`, whatever
/// `dt` the loop passes, as RealFlight's does.
struct OwnClock {
    copter: SimCopter,
    step: Duration,
}

impl StateSource for OwnClock {
    fn state(&mut self, dt: Duration) -> VehicleState {
        // Priming (`Duration::ZERO`) steps nothing, as on the copter itself.
        let step = if dt.is_zero() { dt } else { self.step };
        self.copter.state(step)
    }
}

impl Actuator for OwnClock {
    fn actuate(&mut self, actuator_command: &ActuatorCommand) {
        self.copter.actuate(actuator_command);
    }
}

/// A 20 m square at 5 m and 3 m/s, flown on [`FusionNav`] from `sensors` on `host`, ending in
/// a hold. Times are the simulator's.
fn fly_square_on_gnss(sensors: SensorModelConfig, host: Host) -> RouteFlown {
    let corner = |north_m, east_m| WaypointCommand {
        position_m: Vec2::new(north_m, east_m),
        altitude_m: 5.0,
        cruise_speed_mps: 3.0,
        ..Default::default()
    };
    let route = [
        corner(20.0, 0.0),
        corner(20.0, 20.0),
        corner(0.0, 20.0),
        corner(0.0, 0.0),
    ];
    let corners = route.map(|corner| corner.position_m);
    let end_m = route[3].position_m;
    let plant = Plant::clean(airframes::quad_x());
    let commander = EstimatorFailsafe::new(
        ClimbThenRoute::new(route),
        EstimatorFailsafeConfig::default(),
    )
    .expect("valid config");
    let vehicle = OwnClock {
        copter: plant.vehicle(),
        step: TICK.mul_f32(host.physics_per_tick),
    };
    let mut flight_loop = FlightLoop::new(
        commander,
        Sensed::new(
            vehicle,
            SensorModel::new(sensors),
            FusionNav::default(),
            FlyOn::Estimate,
        ),
        CopterGuidance::new(plant.airframe.guidance),
        CopterStabilizer::new(plant.airframe.stabilizer),
        plant.airframe.mixer,
        (),
    );
    flight_loop.prime();
    let mut flown = RouteFlown {
        true_off_track_m: 0.0,
        estimate_error_m: 0.0,
        completed_s: None,
        estimate_from_end_m: f32::NAN,
        truth_from_end_m: f32::NAN,
        healthy: true,
    };
    let mut sim_clock = SimClock::new();
    let mut tick = 0_u32;
    let sim_time_s = |flight_loop: &FlightLoop<_, Sensed<OwnClock, FusionNav>, _, _, _, _>| {
        flight_loop.vehicle().vehicle().copter.time_s()
    };
    while sim_time_s(&flight_loop) < 90.0 {
        let health = flight_loop.vehicle().estimator().health();
        flight_loop.commander_mut().set_health(health);
        let dt = if host.on_sim_clock {
            let loop_time_s = f64::from(tick) * TICK.as_secs_f64();
            sim_clock.observe(Some(sim_time_s(&flight_loop) as f32), loop_time_s);
            TICK.mul_f32(sim_clock.ratio())
        } else {
            TICK
        };
        flight_loop.step(dt);
        tick += 1;
        let t = sim_time_s(&flight_loop) as f32;

        let failsafe = flight_loop.commander();
        let commander = failsafe.inner();
        if commander.climb.elapsed_s < 4.0 {
            continue;
        }
        flown.healthy &= flight_loop.vehicle().estimator().health().horizontal;
        let truth = flight_loop.vehicle().truth().position_m.xy();
        let estimate = flight_loop.state().position_m.xy();
        let route = &commander.route;
        let leg = route.current_index();
        if leg >= 1 && flown.completed_s.is_none() {
            let (along, off_m) = leg_position(truth, corners[leg - 1], corners[leg]);
            if (0.25..=0.75).contains(&along) {
                flown.true_off_track_m = flown.true_off_track_m.max(off_m);
            }
            flown.estimate_error_m = flown.estimate_error_m.max((estimate - truth).norm());
        }
        if route.is_complete() {
            flown.completed_s.get_or_insert(t);
        }
        flown.estimate_from_end_m = (estimate - end_m).norm();
        flown.truth_from_end_m = (truth - end_m).norm();
    }
    flown
}

#[test]
fn flies_a_waypoint_route_on_gnss() {
    let noise_free = SensorModelConfig::noise_free();
    let noisy = |seed| SensorModelConfig {
        seed,
        ..Default::default()
    };
    let rows = [("noise-free", noise_free)]
        .into_iter()
        // The worst of seeds 0–19 for the estimate's error (3, 19), its distance from the end
        // (8, 1.31 m), and the truth's off a leg (0, 3) and from the end (15, 16).
        .chain([3, 19, 8, 0, 15, 16].map(|seed| ("noisy", noisy(seed))));
    for (what, sensors) in rows {
        let flown = fly_square_on_gnss(sensors, Host::KEEPING);
        let row = format!("{what}, seed {}: {flown:?}", sensors.seed);
        check!(flown.healthy, "{row}");
        check!(
            flown.completed_s.is_some_and(|s| s < COMPLETED_BY_S),
            "{row}"
        );
        // Guidance flies the estimate to the waypoint.
        check!(flown.estimate_from_end_m < WPNAV_RADIUS_M, "{row}");
        if what == "noise-free" {
            // On a perfect receiver the truth follows: on the route's lines and at its end.
            check!(flown.true_off_track_m < WPNAV_RADIUS_M, "{row}");
            check!(flown.truth_from_end_m < WPNAV_RADIUS_M, "{row}");
        } else {
            check!(flown.estimate_error_m < NOISY_ESTIMATE_M, "{row}");
            check!(flown.true_off_track_m < NOISY_TRUTH_M, "{row}");
            check!(flown.truth_from_end_m < NOISY_TRUTH_M, "{row}");
        }
    }
}

/// On a host that ticks the loop 1.3 times slower than the simulator's clock runs, each tick's
/// `dt` following that clock as the SITL runner gives it keeps [`FusionNav`]'s horizontal
/// estimate, and the route flies as on a host that keeps time: the same bands as
/// [`flies_a_waypoint_route_on_gnss`]. On the nominal `dt` the estimator undercounts every turn by
/// the 23% of physics it misses and rejects the GNSS; these seeds lost the horizontal health
/// (21 of seeds 0–39 did), and seed 13 ended 93 m from the route's end (#874).
#[test]
fn a_slow_host_on_the_simulator_clock_keeps_the_estimate() {
    /// RealFlight at 192 Hz under a 250 Hz loop: the run that lost the estimate spent 6.6 s at
    /// 1.5 (#874).
    const SLOW: Host = Host {
        physics_per_tick: 1.3,
        on_sim_clock: true,
    };

    // The seeds furthest off on the nominal `dt`: the estimate's distance from the end (13),
    // the truth's (26), the truth off a leg (21), and the estimate's error (25).
    for seed in [13, 26, 21, 25] {
        let sensors = SensorModelConfig {
            seed,
            ..Default::default()
        };
        let flown = fly_square_on_gnss(sensors, SLOW);
        let row = format!("seed {seed}: {flown:?}");
        check!(flown.healthy, "{row}");
        check!(
            flown.completed_s.is_some_and(|s| s < COMPLETED_BY_S),
            "{row}"
        );
        check!(flown.estimate_from_end_m < WPNAV_RADIUS_M, "{row}");
        check!(flown.estimate_error_m < NOISY_ESTIMATE_M, "{row}");
        check!(flown.true_off_track_m < NOISY_TRUTH_M, "{row}");
        check!(flown.truth_from_end_m < NOISY_TRUTH_M, "{row}");
    }
}

/// When a GNSS fault starts on the leg north, in s from the start, at about 3 m/s.
const FAULT_AT_S: f32 = 14.0;
/// Latest the failsafe may land after the flag, in s: `DEFAULT_LOST_FOR_S` (ArduPilot's
/// `Copter::ekf_check`, 1 s), and three ticks for the summed `f32` time (measured 1.000 s).
const LANDS_WITHIN_S: f32 = 1.0 + 3.0 * 0.004;
/// Height under which the vehicle is on the ground, in m (as in the land test).
const ON_GROUND_M: f32 = 0.03;

/// A 60 m leg north at 3 m/s: its height, and when its GNSS fault starts.
#[derive(Debug, Clone, Copy)]
struct Leg {
    altitude_m: f32,
    /// In s from the start.
    fault_at_s: f32,
}

/// The leg most fault tests fly: at 5 m, the fault at [`FAULT_AT_S`].
const LOW_LEG: Leg = Leg {
    altitude_m: 5.0,
    fault_at_s: FAULT_AT_S,
};

/// The noisy sensors of `seed`, the GNSS receiver among them.
fn noisy(seed: u64) -> SensorModelConfig {
    SensorModelConfig {
        seed,
        ..Default::default()
    }
}

/// How a 60 m leg north on [`FusionNav`] went through a GNSS fault.
#[derive(Debug)]
struct LegFlown {
    /// Whether the horizontal health held from 8 s until the fault.
    healthy_before: bool,
    /// Fastest the truth moved over the ground before the fault, in m/s.
    moving_mps: f32,
    /// When the horizontal health first went from the fault on.
    flagged_s: Option<f32>,
    /// When the failsafe began to land.
    landing_s: Option<f32>,
    /// Whether the land asked for no tilt.
    level: bool,
    /// When the truth first came under [`ON_GROUND_M`] after the land began.
    touchdown_s: Option<f32>,
    /// When, and at what true height, it disarmed after landing.
    disarmed_s: Option<f32>,
    disarmed_at_m: Option<f32>,
    /// The truth's distance from the leg's end at the flight's end, in m.
    from_end_m: f32,
}

/// A climb, then `leg` on [`FusionNav`] under the estimator failsafe, for `seconds`, on
/// `sensors` with `fault` on their GNSS receiver from the leg's fault time until `end_s`.
fn fly_north_through(
    leg: Leg,
    fault: GnssFaultKind,
    end_s: f32,
    sensors: SensorModelConfig,
    seconds: f32,
) -> LegFlown {
    let leg_end = Vec2::new(60.0, 0.0);
    let north = move |_| {
        ControlInput::Waypoint(WaypointCommand {
            position_m: leg_end,
            altitude_m: leg.altitude_m,
            cruise_speed_mps: 3.0,
            ..Default::default()
        })
    };
    let gnss = GnssModelConfig {
        faults: GnssFaults::NONE.with(GnssFault {
            start: Duration::from_secs_f32(leg.fault_at_s),
            end: Duration::from_secs_f32(end_s),
            kind: fault,
        }),
        ..sensors.gnss.unwrap_or_default()
    };
    let sensors = SensorModelConfig {
        gnss: Some(gnss),
        ..sensors
    };
    let plant = Plant::clean(airframes::quad_x());
    let mut flight_loop = sensed_loop_with(
        &plant,
        sensors,
        ClimbThen::once_positioned(north),
        FusionNav::default(),
        FlyOn::Estimate,
        EstimatorFailsafeConfig::default(),
    );
    let mut flown = LegFlown {
        healthy_before: true,
        moving_mps: 0.0,
        flagged_s: None,
        landing_s: None,
        level: true,
        touchdown_s: None,
        disarmed_s: None,
        disarmed_at_m: None,
        from_end_m: f32::NAN,
    };
    fly(&mut flight_loop, seconds, |flight_loop, t| {
        let horizontal = flight_loop.vehicle().estimator().health().horizontal;
        let truth = flight_loop.vehicle().truth();
        if t > 8.0 && t < leg.fault_at_s {
            flown.healthy_before &= horizontal;
            flown.moving_mps = flown.moving_mps.max(truth.velocity_mps.xy().norm());
        }
        if t >= leg.fault_at_s && !horizontal {
            flown.flagged_s.get_or_insert(t);
        }
        if flight_loop.commander().is_landing() {
            flown.landing_s.get_or_insert(t);
            if let Setpoint::Attitude(setpoint) = flight_loop.setpoint() {
                flown.level &= setpoint.roll_rad == 0.0 && setpoint.pitch_rad == 0.0;
            }
        }
        if flown.landing_s.is_some() && truth.position_m.z < ON_GROUND_M {
            flown.touchdown_s.get_or_insert(t);
        }
        if flown.landing_s.is_some() && flown.disarmed_s.is_none() && !flight_loop.armed() {
            flown.disarmed_s = Some(t);
            flown.disarmed_at_m = Some(truth.position_m.z);
        }
        flown.from_end_m = (truth.position_m.xy() - leg_end).norm();
    });
    flown
}

/// Checks that `flown` was on the leg and healthy before the fault, was flagged no later than
/// `flagged_within_s` after it, and then landed level and disarmed on the ground.
fn check_flagged_and_landed(row: &str, flown: &LegFlown, flagged_within_s: f32) {
    check!(flown.healthy_before, "{row}");
    check!(flown.moving_mps > 2.0, "{row}: should be on the leg");
    check!(
        flown
            .flagged_s
            .is_some_and(|s| s <= FAULT_AT_S + flagged_within_s),
        "{row}"
    );
    check!(
        flown
            .landing_s
            .zip(flown.flagged_s)
            .is_some_and(|(landing, flagged)| landing - flagged <= LANDS_WITHIN_S),
        "{row}"
    );
    check!(flown.level, "{row}: asked for a tilt");
    check!(
        flown.disarmed_at_m.is_some_and(|m| m < ON_GROUND_M),
        "{row}"
    );
}

#[test]
fn a_fix_lost_mid_leg_is_flagged_and_the_failsafe_lands() {
    /// Latest the estimator may flag the position after the last fix, in s: fusion-nav's
    /// dead-reckoning timeout, PX4's `EKF2_NOAID_TOUT`. A stuck receiver's repeats are dropped,
    /// so it is lost as a silent one is (measured 1.64–1.97 s, #812).
    const FLAGGED_WITHIN_S: f32 = 5.0;

    for kind in [
        GnssFaultKind::Silent,
        GnssFaultKind::NoFix,
        GnssFaultKind::Stuck,
    ] {
        for seed in [0, 10] {
            let flown = fly_north_through(LOW_LEG, kind, 1000.0, noisy(seed), 60.0);
            let row = format!("{kind:?}, seed {seed}: {flown:?}");
            check_flagged_and_landed(&row, &flown, FLAGGED_WITHIN_S);
        }
    }
}

/// A jump the innovation gate keeps rejecting would be adopted after fusion-nav's 7 s
/// recovery, and the copter flown 50 m off its route; the estimator flags it first, and the
/// failsafe lands where the estimate still holds the truth (#812).
#[test]
fn a_lasting_jump_mid_leg_is_flagged_and_the_failsafe_lands() {
    /// Latest the estimator may flag the position after the jump, in s: the rejection timeout,
    /// counted from the last fix accepted, and a tick (measured 1.82 s).
    const FLAGGED_WITHIN_S: f32 = DEFAULT_GNSS_REJECTION_TIMEOUT_S + 0.1;

    let jump = GnssFaultKind::Jump {
        offset_ned_m: Vec3::new(0.0, 50.0, 0.0),
    };
    for seed in [0, 10] {
        let flown = fly_north_through(LOW_LEG, jump, 1000.0, noisy(seed), 60.0);
        let row = format!("seed {seed}: {flown:?}");
        check_flagged_and_landed(&row, &flown, FLAGGED_WITHIN_S);
    }
}

/// A failsafe land with GNSS still fused disarms on touchdown, as it does with no position:
/// the climb rate [`FusionNav`] estimates from the receiver's velocity holds still enough on
/// the ground for the touchdown detector on seeds 0–9, but for [`CLIMB_RATE_TAIL`] (#923).
#[test]
fn a_failsafe_land_with_gnss_fused_disarms_on_touchdown() {
    let jump = GnssFaultKind::Jump {
        offset_ned_m: Vec3::new(0.0, 50.0, 0.0),
    };
    // From 5 m, and from 30 m: a 43 s descent at the land speed, long enough for a noisy climb
    // rate to read as stopped in the air. The fault while still on the leg.
    let legs = [
        (LOW_LEG, 60.0),
        (
            Leg {
                altitude_m: 30.0,
                fault_at_s: 25.0,
            },
            130.0,
        ),
    ];
    let receivers = std::iter::once(("noise-free".to_string(), SensorModelConfig::noise_free()))
        .chain((0..10).map(|seed| (format!("seed {seed}"), noisy(seed))));
    let mut failures = Vec::new();
    for (what, sensors) in receivers {
        for (leg, seconds) in legs {
            let flown = fly_north_through(leg, jump, 1000.0, sensors, seconds);
            let row = format!("from {} m, {what}", leg.altitude_m);
            let (Some(_), Some(touchdown_s), Some(disarmed_s), Some(disarmed_m)) = (
                flown.landing_s,
                flown.touchdown_s,
                flown.disarmed_s,
                flown.disarmed_at_m,
            ) else {
                failures.push(format!(
                    "{row}: should land, touch down, and disarm: {flown:?}"
                ));
                continue;
            };
            let wait_s = disarmed_s - touchdown_s;
            let within_s = CLIMB_RATE_TAIL
                .iter()
                .find(|(tail, _)| *tail == row)
                .map_or(DISARM_WITHIN_S, |&(_, within_s)| within_s);
            if disarmed_m >= ON_GROUND_M || wait_s >= within_s {
                failures.push(format!(
                    "{row}: disarmed {disarmed_m:.2} m up, {wait_s:.2} s after touchdown"
                ));
            }
        }
    }
    check!(failures.is_empty(), "{failures:#?}");
}

#[test]
fn a_short_glitch_mid_leg_is_flown_through() {
    let jump = GnssFaultKind::Jump {
        offset_ned_m: Vec3::new(0.0, 50.0, 0.0),
    };
    // A 1 s jump the gate rejects, and a receiver stuck for 1 s: under the rejection timeout,
    // and under the 1.55 s a lost fix takes to flag.
    for kind in [jump, GnssFaultKind::Stuck] {
        for seed in [0, 10] {
            let flown = fly_north_through(LOW_LEG, kind, FAULT_AT_S + 1.0, noisy(seed), 45.0);
            let row = format!("{kind:?}, seed {seed}: {flown:?}");
            check!(flown.healthy_before, "{row}");
            check!(flown.moving_mps > 2.0, "{row}: should be on the leg");
            check!(flown.flagged_s.is_none(), "{row}");
            check!(flown.landing_s.is_none(), "{row}");
            check!(flown.from_end_m < NOISY_TRUTH_M, "{row}");
        }
    }
}

/// A copter whose height reads too high, coming on between 12 and 27 s: the ground is really that
/// much higher than it knows, and it touches it at a height it takes for the air.
struct OnHigherGround {
    copter: SimCopter,
    ground_m: f32,
    elapsed_s: f32,
    /// The copter's true height over the sim's ground, in m.
    height_m: Rc<Cell<f32>>,
}

impl StateSource for OnHigherGround {
    fn state(&mut self, dt: Duration) -> VehicleState {
        let mut state = self.copter.state(dt);
        self.height_m.set(state.position_m.z);
        self.elapsed_s += dt.as_secs_f32();
        state.position_m.z += self.ground_m * ((self.elapsed_s - 12.0) / 15.0).clamp(0.0, 1.0);
        state
    }
}

impl Actuator for OnHigherGround {
    fn actuate(&mut self, actuator_command: &ActuatorCommand) {
        self.copter.actuate(actuator_command);
    }
}

/// Armed from 5 s, once [`FusionNav`] has aligned, a waypoint at 3 m, then one at the known
/// ground from 30 s.
struct ComesDownLow {
    elapsed_s: f32,
}

impl Commander for ComesDownLow {
    fn next_command(&mut self, dt: f32, _state: &VehicleState) -> Command {
        self.elapsed_s += dt;
        let altitude_m = if self.elapsed_s < 30.0 { 3.0 } else { 0.0 };
        let waypoint = common::waypoint(0.0, 0.0, altitude_m);
        Command::new(self.elapsed_s >= 5.0, ControlInput::Waypoint(waypoint))
    }
}

/// A touch in wind levels the copter while the estimate keeps its lean, so the estimate
/// accelerates away from a receiver that is right, and the innovation gate rejects the receiver.
/// The position then reads NaN, as [`FusionNav`] withholds one it doesn't trust: it is reported on
/// the same tick, fusion-nav's own state stays finite, and the estimator failsafe lands level and
/// disarms (#1114).
#[test]
fn a_position_lost_to_a_touch_is_reported_and_the_failsafe_lands() {
    /// Latest disarm after the loss, in s: 1 s to the land, and the land's own time. 23.2 s was
    /// the most over the 56 losses in 1,200 such flights (#1114), with half again.
    const DISARM_WITHIN_S: f32 = 35.0;
    /// Most time the position may be withheld before the land, in s, every loss counted: one that
    /// flickers restarts the failsafe's delay each time it comes back. 2.09 s was the most over
    /// the 338 lands in 600 such flights (#1104); this is half again that.
    const WITHHELD_WITHIN_S: f32 = 3.2;

    let rows = [
        ("quail_x4", airframes::quail_x4(), 1.0, 4),
        ("quail_x4", airframes::quail_x4(), 1.0, 5),
        // Loses the position for 0.2 s, then for good 9.5 s later (#1104).
        ("quail_x4", airframes::quail_x4(), 1.0, 2),
        ("quadcopter_x", airframes::quadcopter_x(), 0.7, 2),
        ("quadcopter_x", airframes::quadcopter_x(), 1.0, 1),
    ];
    for (name, airframe, ground_m, seed) in rows {
        let crosswind = Wind {
            steady_mps: Vec3::new(0.0, 6.0, 0.0),
            gust: None,
        };
        let height_m = Rc::new(Cell::new(0.0));
        let copter = OnHigherGround {
            copter: Plant::in_wind(airframe, crosswind).vehicle(),
            ground_m,
            elapsed_s: 0.0,
            height_m: Rc::clone(&height_m),
        };
        let commander = EstimatorFailsafe::new(
            ComesDownLow { elapsed_s: 0.0 },
            EstimatorFailsafeConfig::default(),
        )
        .expect("valid config");
        let mut flight_loop = FlightLoop::new(
            commander,
            Sensed::new(
                copter,
                SensorModel::new(noisy(seed)),
                FusionNav::default(),
                FlyOn::Estimate,
            ),
            CopterGuidance::new(airframe.guidance),
            CopterStabilizer::new(airframe.stabilizer),
            airframe.mixer,
            (),
        );
        flight_loop.prime();

        let row = format!("{name}, ground {ground_m} m higher, seed {seed}");
        let mut lost_s = None;
        let mut withheld_ticks = 0;
        let mut landing_s = None;
        let mut disarmed = None;
        for tick in 1..=ticks(90.0) {
            let health = flight_loop.vehicle().estimator().health();
            let landed = flight_loop.guidance().landed();
            flight_loop.commander_mut().set_health(health);
            flight_loop.commander_mut().set_landed(landed);
            flight_loop.step(TICK);
            let t = seconds(tick);
            if t < 10.0 {
                continue; // aligning, then taking off
            }

            let estimator = flight_loop.vehicle().estimator();
            let healthy = estimator.health().horizontal;
            let state = flight_loop.state();
            let horizontal = [state.position_m.xy(), state.velocity_mps.xy()];
            let reads_nan = horizontal.iter().flatten().any(|c| !c.is_finite());
            assert!(!(reads_nan && healthy), "{row}, {t} s: NaN while healthy");
            let own = estimator.filter().state();
            let own = [own.position.to_array(), own.velocity.to_array()];
            assert!(
                own.as_flattened().iter().all(|c| c.is_finite()),
                "{row}, {t} s"
            );

            if !healthy {
                lost_s.get_or_insert(t);
                withheld_ticks += usize::from(landing_s.is_none());
            } else if landing_s.is_none()
                && let Some(lost_s) = lost_s.take()
            {
                // Back before the failsafe acts: the land is timed from the loss that lasts.
                check!(t - lost_s <= LANDS_WITHIN_S, "{row}, {t} s: lost, no land");
            }
            if flight_loop.commander().is_landing() {
                landing_s.get_or_insert(t);
                if let Setpoint::Attitude(setpoint) = flight_loop.setpoint() {
                    let level = setpoint.roll_rad == 0.0 && setpoint.pitch_rad == 0.0;
                    assert!(level, "{row}, {t} s: asked for a tilt");
                }
            }
            if disarmed.is_none() && !flight_loop.armed() {
                disarmed = Some((t, height_m.get()));
            }
        }
        check!(seconds(withheld_ticks) <= WITHHELD_WITHIN_S, "{row}");
        let (Some(lost_s), Some(landing_s), Some((disarmed_s, disarmed_at_m))) =
            (lost_s, landing_s, disarmed)
        else {
            panic!("{row}: lost {lost_s:?}, landing {landing_s:?}, disarmed {disarmed:?}");
        };
        check!(landing_s - lost_s <= LANDS_WITHIN_S, "{row}");
        check!(disarmed_s - lost_s < DISARM_WITHIN_S, "{row}");
        check!(disarmed_at_m < ON_GROUND_M, "{row}");
    }
}

/// An estimator whose gyro reads `extra_radps` more than the sensors do: a tilt error injected
/// into the estimate while the vehicle flies on.
struct Knocked<E> {
    inner: E,
    extra_radps: Rc<Cell<Vec3>>,
}

impl<E: Estimator> Estimator for Knocked<E> {
    fn estimate(&mut self, dt: Duration, frame: &SensorFrame) -> VehicleState {
        let mut frame = *frame;
        if let Some(imu) = frame.imu.as_mut() {
            imu.gyro_radps += self.extra_radps.get();
        }
        self.inner.estimate(dt, &frame)
    }

    fn health(&self) -> EstimatorHealth {
        self.inner.health()
    }
}

/// How long the knock lasts, in s: a gyro lie of `knock / KNOCK_S` over it tilts the estimate
/// by `knock`, as #1009's late frames did over 0.1–0.3 s.
const KNOCK_S: f32 = 0.1;

/// How a tilt error injected into the board's estimate in hover came off.
#[derive(Debug)]
struct Recovery {
    /// The estimate's tilt error as the knock ended, in degrees.
    knocked_deg: f32,
    /// Time from the knock's end to the first tick under 1° of tilt error, in s; `None` if it
    /// stayed over through the watch.
    under_1deg_s: Option<f32>,
    /// Whether the estimator called its tilt and its horizontal estimate healthy throughout.
    healthy: bool,
}

/// The QuadCopterX as the board flies it (its configs on `FusionNav`'s estimate of synthesized
/// readings at `gyro_noise_radps`), hovering on GNSS 10 s after arming, when its estimate is
/// knocked `knock_deg` off about `axis` (a body unit vector: x rolls it right, y pitches it nose
/// up), then watched for `watch_s`.
fn knocked_board_hover(
    seed: u64,
    gyro_noise_radps: f32,
    knock_deg: f32,
    axis: Vec3,
    watch_s: f32,
) -> Recovery {
    /// Armed hover before the knock, in s: the climb to the hover point and its settling.
    const SETTLE_S: f32 = 10.0;

    let plant = common::yaw::yaw_trimmed(airframes::quadcopter_x());
    let mut stabilizer = plant.airframe.stabilizer;
    stabilizer.body_rate.yaw_trim = common::yaw::QUADCOPTER_X_YAW_TRIM;
    let sensors = SensorModel::new(SensorModelConfig {
        gyro_noise_radps,
        seed,
        ..SensorModelConfig::default()
    });
    let extra_radps = Rc::new(Cell::new(Vec3::zeros()));
    let estimator = Knocked {
        // The board's estimator under `hil`: told the synthesized barometer's noise.
        inner: FusionNav::new(FusionNavConfig {
            baro_noise_m: DEFAULT_BARO_NOISE_M,
            ..FusionNavConfig::default()
        }),
        extra_radps: Rc::clone(&extra_radps),
    };
    let mut flight_loop = FlightLoop::new(
        common::ArmThenHover::default(),
        Sensed::new(plant.vehicle(), sensors, estimator, FlyOn::Estimate),
        CopterGuidance::new(plant.airframe.guidance),
        CopterStabilizer::new(stabilizer),
        plant.airframe.mixer,
        (),
    );
    flight_loop.prime();
    let tilt_error_deg = |flight_loop: &FlightLoop<_, Sensed<SimCopter, _>, _, _, _, _>| {
        tilt_between_deg(
            &flight_loop.state().attitude,
            &flight_loop.vehicle().truth().attitude,
        )
    };

    let mut armed_s = 0.0;
    for _ in 0..ticks(60.0) {
        flight_loop.step(TICK);
        if flight_loop.armed() {
            armed_s += TICK.as_secs_f32();
        }
        if armed_s >= SETTLE_S {
            break;
        }
    }
    assert!(armed_s >= SETTLE_S, "seed {seed}: never armed");

    extra_radps.set(axis * (knock_deg.to_radians() / KNOCK_S));
    common::fly(&mut flight_loop, KNOCK_S, |_, _| {});
    extra_radps.set(Vec3::zeros());

    let mut recovery = Recovery {
        knocked_deg: tilt_error_deg(&flight_loop),
        under_1deg_s: None,
        healthy: true,
    };
    common::fly(&mut flight_loop, watch_s, |flight_loop, t| {
        let health = flight_loop.vehicle().estimator().health();
        recovery.healthy &= health.tilt && health.horizontal;
        if recovery.under_1deg_s.is_none() && tilt_error_deg(flight_loop) < 1.0 {
            recovery.under_1deg_s = Some(t);
        }
    });
    recovery
}

/// The board's estimate sheds a 5° or an 8° tilt error in hover, on GNSS, as fast as PX4's EKF2
/// does at its defaults. In flight the accelerometer reads the thrust along body z whatever the
/// lean, so neither filter can see a tilt error directly: each learns it from the velocity it
/// drifts off the receiver's. The hover carries a standing estimate error of a few tenths of a
/// degree, which a knock adds to or takes from, so each direction is a row of its own.
#[test]
fn sheds_a_tilt_error_in_hover_as_fast_as_ekf2() {
    /// EKF2's time for a tilt error to fall from 5° and from 8° under 1° in hover, in s. PX4
    /// states none; these come from a steady-state Kalman model of EKF2's tilt, velocity and
    /// position at its defaults (`EKF2_GYR_NOISE`, `EKF2_ACC_NOISE`, `EKF2_GPS_V_NOISE`,
    /// `EKF2_GPS_P_NOISE`); ArduPilot's EKF3 at its defaults models at 6.6 and 7.4 s. The model
    /// propagates the mean error, so each direction's median over seeds is held to it. It reads
    /// `FusionNav` faster than flown here, so the band isn't tightened for that
    /// (`docs/findings/fusion-nav-tilt-recovery.md`).
    const EKF2_5DEG_S: f32 = 6.8;
    const EKF2_8DEG_S: f32 = 7.6;
    /// Seeds a row: an odd count, so the median is one run's.
    const SEEDS: u64 = 7;

    let directions = [
        ("right roll", Vec3::x()),
        ("left roll", -Vec3::x()),
        ("nose-up pitch", Vec3::y()),
        ("nose-down pitch", -Vec3::y()),
    ];
    for (knock_deg, band_s) in [(5.0, EKF2_5DEG_S), (8.0, EKF2_8DEG_S)] {
        // The HIL host's synthesized gyro, and three times it.
        for gyro_noise_radps in [0.01, 0.03] {
            for (direction, axis) in directions {
                let what = format!("{knock_deg}° {direction} at {gyro_noise_radps} rad/s");
                let mut times_s = Vec::new();
                for seed in 0..SEEDS {
                    let recovery =
                        knocked_board_hover(seed, gyro_noise_radps, knock_deg, axis, 15.0);
                    let row = format!("{what}, seed {seed}");
                    // The knock landed within 1.5° of what it was meant to: the hover's standing
                    // error (about 0.35°) adds or takes away, and at 0.03 rad/s its noise peaks
                    // at 1.05°.
                    check!(
                        (recovery.knocked_deg - knock_deg).abs() < 1.5,
                        "{row}: {recovery:?}"
                    );
                    check!(recovery.healthy, "{row}: {recovery:?}");
                    times_s.push(recovery.under_1deg_s.unwrap_or(f32::INFINITY));
                }
                times_s.sort_by(f32::total_cmp);
                let median_s = times_s[times_s.len() / 2];
                check!(median_s < band_s, "{what}: under 1° after {times_s:?} s");
            }
        }
    }
}

/// A flight loop's records carry what its vehicle says of its estimator: nothing for a
/// simulator reporting its true state, and on `Sensed` the estimator's own health, flown on the
/// estimate or on the truth beside it (whose state is fully trusted, while the estimator
/// aligns).
#[test]
fn records_carry_the_estimators_health() {
    use lapwing::testing::{ConstantCommander, RecordingTelemetry};

    let plant = Plant::clean(airframes::quad_x());
    let mut truth_loop = FlightLoop::new(
        ConstantCommander::default(),
        plant.vehicle(),
        CopterGuidance::new(plant.airframe.guidance),
        CopterStabilizer::new(plant.airframe.stabilizer),
        plant.airframe.mixer,
        RecordingTelemetry::<1>::new(),
    );
    truth_loop.prime();
    truth_loop.step(TICK);
    let record = truth_loop.telemetry().last().expect("a record");
    check!(record.estimator_health == None);

    for fly_on in [FlyOn::Estimate, FlyOn::Truth] {
        let mut flight_loop = FlightLoop::new(
            ConstantCommander::default(),
            Sensed::new(
                plant.vehicle(),
                SensorModel::new(SensorModelConfig::default()),
                ComplementaryFilter::default(),
                fly_on,
            ),
            CopterGuidance::new(plant.airframe.guidance),
            CopterStabilizer::new(plant.airframe.stabilizer),
            plant.airframe.mixer,
            RecordingTelemetry::<1>::new(),
        );
        flight_loop.prime();
        let mut tilt_trusted = Vec::new();
        for _ in 0..ticks(DEFAULT_ALIGN_S + 1.0) {
            flight_loop.step(TICK);
            let record = flight_loop.telemetry().last().expect("a record");
            let health = flight_loop.vehicle().estimator().health();
            check!(record.estimator_health == Some(health), "{fly_on:?}");
            tilt_trusted.push(health.tilt);
        }
        // Aligning, then aligned: the records follow a health that changes.
        check!(tilt_trusted.first() == Some(&false), "{fly_on:?}");
        check!(tilt_trusted.last() == Some(&true), "{fly_on:?}");
    }
}

type HeldLoop<C, E> = FlightLoop<
    AutotuneHold<EstimatorFailsafe<C>>,
    Sensed<SimCopter, E>,
    CopterGuidance,
    CopterStabilizer,
    TableMixer<4>,
    (),
>;

/// How a hover under an autotune's hold went through an estimator fault.
#[derive(Debug)]
struct HoldFlown {
    /// When the hold engaged, and when it let go, in s.
    engaged_s: Option<f32>,
    released_s: Option<f32>,
    /// Whether the failsafe landed or descended.
    landed: bool,
    descended: bool,
    /// Fastest true sink from the release until the disarm, in m/s.
    peak_sink_mps: f32,
    /// When, and at what true height, it disarmed.
    disarmed_s: Option<f32>,
    disarmed_at_m: Option<f32>,
}

/// When the hold engages, in s from when [`ClimbThen`] starts counting: hovering after the climb.
const HOLD_AT_S: f32 = 7.0;

/// A climb, a hover on altitude hold, the hold engaged at [`HOLD_AT_S`] where the copter is, and
/// from a second later the pilot's sticks resting at zero throttle under it, as a companion's arm
/// service streams them; flown by `estimator` for `seconds`.
fn fly_held<E: Estimator>(
    sensors: SensorModelConfig,
    estimator: E,
    positioned: bool,
    seconds: f32,
) -> HoldFlown {
    let flight = |t: f32| {
        if t < HOLD_AT_S + 1.0 {
            ControlInput::AltitudeHold(AltitudeHoldCommand::default())
        } else {
            ControlInput::Attitude(Default::default())
        }
    };
    let commander = if positioned {
        ClimbThen::once_positioned(flight)
    } else {
        ClimbThen::new(flight)
    };
    let plant = Plant::clean(airframes::quad_x());
    let guarded = EstimatorFailsafe::new(commander, EstimatorFailsafeConfig::default())
        .expect("valid config");
    let hold = AutotuneHold::new(guarded, AutotuneHoldConfig::default()).expect("valid config");
    let mut flight_loop: HeldLoop<_, E> = FlightLoop::new(
        hold,
        Sensed::new(
            plant.vehicle(),
            SensorModel::new(sensors),
            estimator,
            FlyOn::Estimate,
        ),
        CopterGuidance::new(plant.airframe.guidance),
        CopterStabilizer::new(plant.airframe.stabilizer),
        plant.airframe.mixer,
        (),
    );
    flight_loop.prime();
    let mut flown = HoldFlown {
        engaged_s: None,
        released_s: None,
        landed: false,
        descended: false,
        peak_sink_mps: 0.0,
        disarmed_s: None,
        disarmed_at_m: None,
    };
    for tick in 1..=ticks(seconds) {
        let t = self::seconds(tick);
        let health = flight_loop.vehicle().estimator().health();
        let landed = flight_loop.guidance().landed();
        let failsafe = flight_loop.commander_mut().inner_mut();
        failsafe.set_health(health);
        failsafe.set_landed(landed);
        flight_loop.step(TICK);
        let hold = flight_loop.commander();
        if flown.engaged_s.is_none() && hold.inner().inner().elapsed_s >= HOLD_AT_S {
            let state = flight_loop.state().clone();
            flight_loop.commander_mut().engage(&state);
            flown.engaged_s = Some(t);
            continue;
        }
        if flown.engaged_s.is_none() || flown.disarmed_s.is_some() {
            continue;
        }
        if !hold.is_engaged() {
            flown.released_s.get_or_insert(t);
        }
        flown.landed |= hold.inner().is_landing();
        flown.descended |= hold.inner().is_descending();
        let truth = flight_loop.vehicle().truth();
        if flown.released_s.is_some() {
            flown.peak_sink_mps = flown.peak_sink_mps.max(-truth.velocity_mps.z);
        }
        if !flight_loop.armed() {
            flown.disarmed_s = Some(t);
            flown.disarmed_at_m = Some(truth.position_m.z);
        }
    }
    flown
}

/// An autotune's hold that loses the position it holds lands, and one that loses the height
/// descends: the estimator failsafe judges what the hold flies, and the land or descend keeps
/// flying under the pilot's resting sticks instead of handing the copter to their zero throttle
/// (#1001).
#[test]
fn an_autotune_hold_that_loses_its_estimate_lands_or_descends_without_dropping() {
    /// When the fault starts, in s of sensor time: hovering under the hold by then.
    const FAULT_AT_S: f32 = 20.0;
    /// Fastest true sink allowed once the hold lets go, in m/s: measured 0.72–0.77 on the land
    /// (`DEFAULT_LAND_SPEED_MPS`, PX4's `MPC_LAND_SPEED`, 0.7) and 1.00–1.01 on the descend,
    /// whose climb rate drifts on the accelerometer alone (#736), with 50% margin. Handed to the
    /// resting sticks' zero throttle, the copter falls far past it.
    const PEAK_SINK_MPS: f32 = 1.5;

    for seed in [0, 10] {
        let gnss = GnssModelConfig {
            faults: GnssFaults::NONE.with(GnssFault {
                start: Duration::from_secs_f32(FAULT_AT_S),
                end: Duration::from_secs_f32(1000.0),
                kind: GnssFaultKind::Silent,
            }),
            ..noisy(seed).gnss.unwrap_or_default()
        };
        let with_gnss = SensorModelConfig {
            gnss: Some(gnss),
            ..noisy(seed)
        };
        let position = fly_held(with_gnss, FusionNav::default(), true, 70.0);
        let losing_baro = Losing {
            filter: ComplementaryFilter::default(),
            lost: Some(Sensor::Barometer),
            after_s: FAULT_AT_S,
            elapsed_s: 0.0,
        };
        let height = fly_held(noisy(seed), losing_baro, false, 90.0);
        // (what, how it went, lands, descends)
        for (what, flown, lands, descends) in [
            ("position lost", position, true, false),
            ("height lost", height, false, true),
        ] {
            let row = format!("{what}, seed {seed}: {flown:?}");
            check!(
                flown.engaged_s.is_some_and(|s| s < FAULT_AT_S - 5.0),
                "{row}"
            );
            check!(flown.released_s.is_some_and(|s| s > FAULT_AT_S), "{row}");
            check!(
                flown.landed == lands && flown.descended == descends,
                "{row}"
            );
            check!(flown.peak_sink_mps < PEAK_SINK_MPS, "{row}");
            check!(
                flown.disarmed_at_m.is_some_and(|m| m < ON_GROUND_M),
                "{row}"
            );
        }
    }
}
