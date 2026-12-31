//! A mission to a low waypoint flown on `lapwing-sim`'s quad, where guidance climbs off a touch and
//! hovers over the waypoint's altitude acceptance: the [`Sequencer`] still flies on to its land
//! (#1104).

use std::time::{Duration, Instant};

use assert2::check;
use lapwing_link::lapwing::guidance::copter::CopterGuidance;
use lapwing_link::lapwing::stabilizers::copter::CopterStabilizer;
use lapwing_link::lapwing::{
    Actuator, ActuatorCommand, Command, Commander, FlightLoop, FlightMode, FlightRegime, Guidance,
    StateSource, Vec2, Vec3, VehicleState,
};
use lapwing_sim::airframes;
use lapwing_sim::{Gust, SimCopter, Wind};

use super::super::{Placed, ReachedHigh, Sequencer, Vehicle};
use super::SETTINGS;

const TICK: Duration = Duration::from_millis(4);

/// Seconds between the sequencer's orders: the companion's 10 Hz.
const ORDER_PERIOD_S: f32 = 0.1;

/// When the mission goes down to its low waypoint, in s: its first one holds this long.
const LOW_AT_S: f32 = 30.0;

/// The sim's copter, its height read `off_m` too high from 10 s on, coming on over 10 s: over
/// ground that much higher than known.
struct OnHigherGround {
    copter: SimCopter,
    off_m: f32,
    elapsed_s: f32,
}

impl StateSource for OnHigherGround {
    fn state(&mut self, dt: Duration) -> VehicleState {
        self.elapsed_s += dt.as_secs_f32();
        let mut state = self.copter.state(dt);
        state.position_m.z += self.off_m * ((self.elapsed_s - 10.0) / 10.0).clamp(0.0, 1.0);
        state
    }
}

impl Actuator for OnHigherGround {
    fn actuate(&mut self, command: &ActuatorCommand) {
        self.copter.actuate(command);
    }
}

/// The sequencer as the flight loop's commander: a new order every [`ORDER_PERIOD_S`].
struct Companion {
    sequencer: Sequencer,
    start: Instant,
    elapsed_s: f32,
    since_order_s: f32,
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
                flight_mode: FlightMode::Copter,
            };
            let now = self.start + Duration::from_secs_f32(self.elapsed_s);
            if let Some(order) = self.sequencer.step(&vehicle, now) {
                self.command = Command::new(true, order.input).with_regime(FlightRegime::Copter);
            }
        }
        self.command
    }
}

fn waypoint(up_m: f32, hold_s: f32) -> Placed {
    Placed::Waypoint {
        at: Vec2::zeros(),
        up_m,
        hold_s,
        acceptance_radius_m: 3.0,
        heading_rad: None,
    }
}

/// Flies a takeoff to 3 m, a hold there, waypoints 0.5 m over home held for each of `low_holds_s`,
/// and a land, returning whether the vehicle landed, how many items were left at the end, and the
/// last waypoint reached high.
fn fly(
    off_m: f32,
    gust: Option<Gust>,
    low_holds_s: &[f32],
) -> (Option<bool>, usize, Option<ReachedHigh>) {
    let airframe = airframes::quad_x();
    let mut items = vec![
        Placed::Takeoff {
            at: None,
            up_m: 3.0,
            vtol: false,
        },
        waypoint(3.0, LOW_AT_S),
    ];
    items.extend(low_holds_s.iter().map(|&hold_s| waypoint(0.5, hold_s)));
    items.push(Placed::Land {
        at: None,
        vtol: false,
    });
    let last_item = items.len() - 1;
    let companion = Companion {
        sequencer: Sequencer::new(items, 0, SETTINGS, Vec3::zeros(), Vec3::zeros()),
        start: Instant::now(),
        elapsed_s: 0.0,
        since_order_s: ORDER_PERIOD_S,
        command: Command::default(),
    };
    let copter = SimCopter::new(airframe.model, &airframe.mixer)
        .expect("valid airframe")
        .with_wind(Wind {
            steady_mps: Vec3::zeros(),
            gust,
        });
    let mut flight_loop = FlightLoop::new(
        companion,
        OnHigherGround {
            copter,
            off_m,
            elapsed_s: 0.0,
        },
        CopterGuidance::new(airframe.guidance),
        CopterStabilizer::new(airframe.stabilizer),
        airframe.mixer,
        (),
    );
    flight_loop.prime();
    for _ in 0..(90.0 / TICK.as_secs_f32()) as usize {
        flight_loop.step(TICK);
    }
    let landed = flight_loop.guidance().landed();
    let sequencer = &mut flight_loop.commander_mut().sequencer;
    let items_left = last_item - usize::from(sequencer.progress().current);
    (landed, items_left, sequencer.take_reached_high())
}

/// On ground 1.6 m higher than known, the vehicle hovers too high over a low waypoint to reach it,
/// and over the next one after a hold there, counts each as reached, and lands. On ground the
/// altitude acceptance covers, in 4 m/s of rising air, held or not, and on known ground, it reaches
/// each waypoint and lands as usual.
#[test]
fn a_mission_to_a_low_waypoint_it_hovers_over_still_lands() {
    let rising = Some(Gust {
        start_s: LOW_AT_S + 10.0,
        duration_s: 20.0,
        peak_mps: Vec3::new(0.0, 0.0, 4.0),
    });
    // (case, ground m over the known, gust, low waypoints' holds in s, item reached high)
    type Case<'a> = (&'a str, f32, Option<Gust>, &'a [f32], Option<u16>);
    let cases: [Case; 6] = [
        ("higher ground", 1.6, None, &[0.0], Some(2)),
        ("higher ground, held", 1.6, None, &[20.0, 0.0], Some(3)),
        ("ground within the acceptance", 1.2, None, &[0.0], None),
        ("rising air, held", 0.0, rising, &[30.0, 0.0], None),
        ("rising air", 0.0, rising, &[0.0], None),
        ("known ground", 0.0, None, &[30.0, 0.0], None),
    ];
    for (case, off_m, gust, low_holds_s, high) in cases {
        let (landed, items_left, reached_high) = fly(off_m, gust, low_holds_s);
        check!(landed == Some(true), "{case}");
        check!(items_left == 0, "{case}");
        check!(
            reached_high.map(|h| h.item) == high,
            "{case}: {reached_high:?}"
        );
    }
}
