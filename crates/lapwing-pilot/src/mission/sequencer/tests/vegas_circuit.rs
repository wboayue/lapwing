//! `flights/alia_vegas_circuit.plan` flown whole by the [`Sequencer`] on `lapwing-sim`'s Alia 250,
//! from its takeoff through both transitions to its landing, streamed to the flight loop at the
//! companion's 10 Hz (#352).

use std::time::{Duration, Instant};

use assert2::{assert, check};
use lapwing_link::lapwing::guidance::vtol::QuadPlaneGuidance;
use lapwing_link::lapwing::stabilizers::vtol::QuadPlaneStabilizer;
use lapwing_link::lapwing::{
    Command, Commander, FlightLoop, FlightMode, Guidance, Vec3, VehicleState,
};
use lapwing_mavlink::{FlatEarth, GeodeticOrigin};
use lapwing_sim::{SimQuadPlane, airframes};

use super::super::{Sequencer, Vehicle, place};
use super::SETTINGS;
use crate::plan;

const PLAN: &[u8] = include_bytes!("../../../../../../flights/alia_vegas_circuit.plan");

/// Where X-Plane starts the Alia at KLAS, which the plan takes off from and lands on.
const SPAWN: GeodeticOrigin = GeodeticOrigin {
    latitude_deg: 36.0755653,
    longitude_deg: -115.1702652,
    altitude_m: 0.0,
};

const TICK: Duration = Duration::from_millis(4);

/// Seconds between the sequencer's orders: the companion's 10 Hz.
const ORDER_PERIOD_S: f32 = 0.1;

/// Longest the flight may take, in s.
const TIMEOUT_S: f32 = 900.0;

/// The sequencer as the flight loop's commander, told the mode flown last tick.
struct Companion {
    sequencer: Sequencer,
    start: Instant,
    elapsed_s: f32,
    since_order_s: f32,
    mode: FlightMode,
    command: Command,
}

impl Commander for Companion {
    fn next_command(&mut self, dt: f32, state: &VehicleState) -> Command {
        self.elapsed_s += dt;
        self.since_order_s += dt;
        if self.since_order_s >= ORDER_PERIOD_S {
            self.since_order_s = 0.0;
            let vehicle = Vehicle {
                armed: true,
                position_m: state.position_m,
                climb_mps: state.velocity_mps.z,
                flight_mode: self.mode,
            };
            let now = self.start + Duration::from_secs_f32(self.elapsed_s);
            if let Some(order) = self.sequencer.step(&vehicle, now) {
                let regime = order.regime.unwrap_or(self.command.regime);
                self.command = Command::new(true, order.input).with_regime(regime);
            }
        }
        self.command
    }
}

/// The height the plan flies its plane legs at, over the spawn, in m.
const CRUISE_UP_M: f32 = 150.0;

/// How long the wing has to settle with the weight it takes over, in s of plane flight. The rest of
/// the leg up the Strip, beside the towers, is held to [`CRUISE_MARGIN_M`].
const ENTRY_S: f32 = 20.0;

/// How far off that height it may be while the wing settles, in m: PX4's transition altitude loss
/// (`VT_QC_T_ALT_LOSS`, `vtol_att_control_params.yaml`). Measured 9.0 m low, 4 s into plane flight.
const ENTRY_MARGIN_M: f32 = 20.0;

/// How far off it the rest of the plane flight may be, in m, past the towers and through the turns.
/// Measured 1.7 m.
const CRUISE_MARGIN_M: f32 = 5.0;

/// How far from the spawn it may touch down, in m. Measured 0.01 m in the sim's calm air, and
/// 0.17 m in X-Plane on the copter plan, `alia_vegas_strip.plan` (#931).
const TOUCHDOWN_MARGIN_M: f32 = 0.5;

#[test]
fn the_vegas_circuit_flies_from_takeoff_to_landing() {
    let earth = FlatEarth::new(SPAWN).expect("valid origin");
    let items = plan::parse(PLAN).expect("a plan");
    let placed = place(&items, &earth, Vec3::zeros()).expect("placed");
    let airframe = airframes::alia250();
    let companion = Companion {
        sequencer: Sequencer::new(placed, 0, SETTINGS, Vec3::zeros(), Vec3::zeros()),
        start: Instant::now(),
        elapsed_s: 0.0,
        since_order_s: ORDER_PERIOD_S,
        mode: FlightMode::Copter,
        command: Command::default(),
    };
    let vehicle = SimQuadPlane::new(airframe.model, &airframe.mixer).expect("valid airframe");
    let mut flight_loop = FlightLoop::new(
        companion,
        vehicle,
        QuadPlaneGuidance::new(airframe.guidance),
        QuadPlaneStabilizer::new(airframe.stabilizer),
        airframe.mixer,
        (),
    );
    flight_loop.prime();

    let mut modes = vec![FlightMode::Copter];
    let (mut flown, mut landed) = (false, false);
    let mut plane_s = 0.0;
    let (mut entry_error_m, mut cruise_error_m) = (0.0_f32, 0.0_f32);
    for _ in 0..(TIMEOUT_S / TICK.as_secs_f32()) as usize {
        flight_loop.step(TICK);
        let mode = flight_loop.guidance().flight_mode().expect("a VTOL").mode;
        flight_loop.commander_mut().mode = mode;
        if modes.last() != Some(&mode) {
            modes.push(mode);
        }
        let up_m = flight_loop.state().position_m.z;
        if mode == FlightMode::Plane {
            plane_s += TICK.as_secs_f32();
            let error_m = if plane_s <= ENTRY_S {
                &mut entry_error_m
            } else {
                &mut cruise_error_m
            };
            *error_m = error_m.max((up_m - CRUISE_UP_M).abs());
        }
        flown |= up_m > CRUISE_UP_M / 2.0;
        landed = flown && flight_loop.vehicle().on_ground();
        if landed {
            break;
        }
    }

    let progress = flight_loop.commander().sequencer.progress();
    assert!(landed, "{progress:?} after {TIMEOUT_S} s");
    check!(progress.current + 1 == progress.total, "on its land");
    check!(
        modes
            == [
                FlightMode::Copter,
                FlightMode::ToPlane,
                FlightMode::Plane,
                FlightMode::ToCopter,
                FlightMode::Copter,
            ]
    );
    check!(entry_error_m < ENTRY_MARGIN_M);
    check!(cruise_error_m < CRUISE_MARGIN_M);
    check!(flight_loop.state().position_m.xy().norm() < TOUCHDOWN_MARGIN_M);
}
