//! Hardware in the loop over the link (`lapwing_link::hil`): a board's flight loop flies on
//! `Fused<LinkSensors, FusionNav>`, stepping once per sensor frame, while the host reads the
//! simulated vehicle through a `HilPlant` and applies the board's answers. In lockstep it flies
//! exactly as the same loop on `Sensed` does in one process: the link moves the readings and the
//! commands, and changes nothing.

mod common;

use std::time::Duration;

use assert2::check;
use lapwing::estimation::fusion_nav::FusionNav;
use lapwing::estimation::synthetic::{SensorModel, SensorModelConfig};
use lapwing::estimation::{Estimator, EstimatorHealth, Fused};
use lapwing::guidance::copter::CopterGuidance;
use lapwing::nalgebra::UnitQuaternion;
use lapwing::stabilizers::copter::CopterStabilizer;
use lapwing::testing::{NullVehicle, RecordingTelemetry};
use lapwing::{
    AltitudeHoldCommand, Command, Commander, ComposedVehicle, ControlInput, FlightLoop, FlyOn,
    Sensed, Vec3, VehicleState,
};
use lapwing_link::fc::FcLink;
use lapwing_link::hil::{HilLink, HilPlant};
use lapwing_link::loopback::{Loopback, LoopbackLink};
use lapwing_link::{Downlink, MAX_FRAME_LEN, RecvMessage, SendMessage, Uplink};
use lapwing_sim::airframes;

use common::{Plant, TICK, ticks};

/// Loopback queue depth, in frames: one tick's telemetry and answer fit many times over.
const DEPTH: usize = 64;

/// How long each flight lasts, in s: alignment, the climb, and every push.
const FLIGHT_S: f32 = 40.0;

/// Climbs on altitude hold once the estimate has a position, then pushes the sticks: half roll
/// each way, then half pitch each way, hovering between. Arms a second after the position, as
/// `FusionNav` trusts its tilt only after holding it 0.5 s (`DEFAULT_TILT_HOLD_S`).
#[derive(Default)]
struct ClimbAndPush {
    /// Seconds since the estimate first had a position; `None` before.
    positioned_s: Option<f32>,
}

impl Commander for ClimbAndPush {
    fn next_command(&mut self, dt: f32, state: &VehicleState) -> Command {
        if let Some(seconds) = self.positioned_s.as_mut() {
            *seconds += dt;
        } else if state.position_m.xy().iter().all(|m| m.is_finite()) {
            self.positioned_s = Some(0.0);
        }
        let t = self.positioned_s.unwrap_or(0.0);
        let (roll, pitch, climb) = match t {
            ..1.0 => (0.0, 0.0, 0.0),
            1.0..5.0 => (0.0, 0.0, 1.0),
            10.0..12.0 => (0.5, 0.0, 0.0),
            12.0..14.0 => (-0.5, 0.0, 0.0),
            18.0..20.0 => (0.0, -0.5, 0.0),
            20.0..22.0 => (0.0, 0.5, 0.0),
            _ => (0.0, 0.0, 0.0),
        };
        let input = ControlInput::AltitudeHold(AltitudeHoldCommand {
            roll,
            pitch,
            yaw: 0.0,
            climb,
        });
        Command::new(t >= 1.0, input)
    }
}

/// Each tick's true state and the estimate the loop flew on, as `Debug` text: equal text is
/// equal values, NaNs (no position before the estimate has one) included.
#[derive(Debug, Default, PartialEq)]
struct Flown {
    truth: Vec<String>,
    estimate: Vec<String>,
    /// Each tick's estimator health, as the board's telemetry record carried it.
    health: Vec<Option<EstimatorHealth>>,
}

impl Flown {
    fn push(&mut self, truth: &VehicleState, estimate: &VehicleState) {
        self.truth.push(format!("{truth:?}"));
        self.estimate.push(format!("{estimate:?}"));
    }
}

/// The flight on `Sensed` in one process.
fn fly_sensed(plant: &Plant, sensors: SensorModelConfig) -> (Flown, Vec<VehicleState>) {
    let mut flight_loop = FlightLoop::new(
        ClimbAndPush::default(),
        Sensed::new(
            plant.vehicle(),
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
    let mut flown = Flown::default();
    let mut truths = Vec::new();
    for _ in 0..ticks(FLIGHT_S) {
        flight_loop.step(TICK);
        let truth = flight_loop.vehicle().truth();
        flown.push(truth, flight_loop.state());
        truths.push(truth.clone());
    }
    (flown, truths)
}

fn send(host: &mut LoopbackLink<'_, DEPTH>, message: Uplink) {
    host.send_message(&message, &mut [0u8; MAX_FRAME_LEN])
        .expect("loopback has room");
}

/// The same flight with the loop on a board, over the link: the board steps once per frame, on
/// its `dt`, and the host answers each tick's actuators with the next frame.
fn fly_hil(plant: &Plant, sensors: SensorModelConfig) -> Flown {
    let loopback = Loopback::<DEPTH>::new();
    let (mut host, board_end) = loopback.split();
    let (rx, tx) = board_end.into_halves();
    let mut fc_link = FcLink::<16, 8>::new();
    let mut hil = HilLink::new();
    let (poller, publisher) = fc_link.wire(rx, tx);
    let (mut poller, publisher, link_sensors) = hil.wire(poller, publisher);
    let mut board = FlightLoop::new(
        ClimbAndPush::default(),
        ComposedVehicle::new(
            Fused::new(link_sensors, FusionNav::default()),
            NullVehicle::new(),
        ),
        CopterGuidance::new(plant.airframe.guidance),
        CopterStabilizer::new(plant.airframe.stabilizer),
        plant.airframe.mixer,
        (publisher, RecordingTelemetry::<1>::new()),
    );
    let mut hil_plant = HilPlant::new(plant.vehicle(), SensorModel::new(sensors));
    let mut recv = [0u8; MAX_FRAME_LEN];

    // The board primes on the vehicle as it starts, as `Sensed` does; then the first tick's.
    send(&mut host, Uplink::Sensors(hil_plant.read(Duration::ZERO)));
    poller.poll(&mut board).expect("loopback receives");
    board.prime();
    send(&mut host, Uplink::Sensors(hil_plant.read(TICK)));

    let mut flown = Flown::default();
    for _ in 0..ticks(FLIGHT_S) {
        poller.poll(&mut board).expect("loopback receives");
        let dt = board
            .vehicle()
            .source()
            .sensors()
            .pending_dt()
            .expect("in lockstep a frame waits each tick");
        board.step(dt);
        flown.push(hil_plant.truth(), board.state());
        let record = board.telemetry().1.last().expect("a record each tick");
        flown.health.push(record.estimator_health);
        check!(record.estimator_health == Some(board.vehicle().source().estimator().health()));

        let mut answered = 0;
        while let Some(message) = host
            .recv_message::<Downlink>(&mut recv)
            .expect("valid frame")
        {
            if let Downlink::Actuators(answer) = message {
                check!(hil_plant.actuate(&answer), "answers the last frame");
                answered += 1;
            }
        }
        check!(answered == 1);
        send(&mut host, Uplink::Sensors(hil_plant.read(TICK)));
    }
    flown
}

/// Angle between the down axes of an attitude and level, in degrees.
fn tilt_deg(attitude: &UnitQuaternion<f32>) -> f32 {
    let down = Vec3::new(0.0, 0.0, 1.0);
    (attitude.inverse() * down).angle(&down).to_degrees()
}

#[test]
fn a_board_in_the_loop_flies_as_the_same_loop_in_one_process() {
    let plant = Plant::clean(airframes::quad_x());
    // Noisy: the readings' noise and biases come off the model's random stream, so a frame
    // read out of order shows.
    let sensors = SensorModelConfig::default();
    let (sensed, truths) = fly_sensed(&plant, sensors);
    let hil = fly_hil(&plant, sensors);

    // The flight must do something for the match to mean something: climb and tilt.
    let most_tilt_deg = truths
        .iter()
        .map(|truth| tilt_deg(&truth.attitude))
        .fold(0.0, f32::max);
    let end_height_m = truths.last().map_or(0.0, |truth| truth.position_m.z);
    check!(most_tilt_deg > 15.0);
    check!(end_height_m > 3.0);

    let first_apart = (0..sensed.truth.len()).find(|&tick| {
        sensed.truth[tick] != hil.truth[tick] || sensed.estimate[tick] != hil.estimate[tick]
    });
    check!(first_apart == None);
}

/// The board's telemetry record carries its estimator's health each tick, through
/// `ComposedVehicle` and `Fused`, and it changes over the flight: aligning, then trusted.
#[test]
fn a_boards_records_carry_its_estimators_health() {
    let plant = Plant::clean(airframes::quad_x());
    let hil = fly_hil(&plant, SensorModelConfig::default());

    let tilt = |health: &Option<EstimatorHealth>| health.map(|health| health.tilt);
    check!(
        tilt(&hil.health[0]) == Some(false),
        "aligning on the first tick"
    );
    check!(hil.health.iter().any(|health| tilt(health) == Some(true)));
    let horizontal = |health: &Option<EstimatorHealth>| health.is_some_and(|h| h.horizontal);
    check!(horizontal(hil.health.last().expect("ticks flown")));
}
