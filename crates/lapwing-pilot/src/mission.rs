//! The mission service: flies the plan a ground station uploaded through the bridge. See
//! [`MissionService`] and [`MissionPlan`].

mod sequencer;

use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::time::{Duration, Instant};

use lapwing_bridge::{MissionBusy, MissionProgress, MissionRefused, Missions};
use lapwing_link::lapwing::home::Home;
use lapwing_link::lapwing::{Command, FlightMode, Vec3};
use lapwing_link::{Control, Downlink, Uplink};
use lapwing_mavlink::FlatEarth;
use lapwing_mavlink::mission::MissionItem;

use crate::fc::DEFAULT_FC_TIMEOUT;
use crate::service::{Service, ServiceActivity};
pub use sequencer::Settings;
use sequencer::{Order, Sequencer, Vehicle, place};

#[cfg(test)]
mod tests;

/// The mission service's name.
pub const MISSION: &str = "mission";

/// How often a mission sends the flight controller its order and a link heartbeat: 10 Hz, as
/// the bridge forwards a ground station's setpoints, well inside the link's staleness timeout.
const ORDER_INTERVAL: Duration = Duration::from_millis(100);

/// How long a [start that arms](MissionPlan::start_arming) waits for the flight controller to
/// report the vehicle armed before it disarms it and stops the mission: long enough for a few
/// link heartbeats (each 0.5 s at most apart) and the arm itself.
const ARM_TIMEOUT: Duration = Duration::from_secs(5);

/// The default horizontal speed, in m/s: PX4's `MPC_XY_CRUISE` default.
pub const DEFAULT_CRUISE_SPEED_MPS: f32 = 5.0;

/// The default least return altitude above home, in meters: ArduCopter's `RTL_ALT_M` default.
pub const DEFAULT_RETURN_ALTITUDE_M: f32 = 15.0;

/// What the plan's store and the service share.
#[derive(Debug)]
struct Shared {
    plan: Vec<MissionItem>,
    /// The mission started from the plan; `None` before a start, or after the plan changed.
    run: Option<Sequencer>,
    /// Whether the mission arms the vehicle before it flies: a
    /// [start that arms](MissionPlan::start_arming) on a disarmed vehicle, until it arms or the
    /// start gives up.
    arming: Option<Arming>,
    vehicle: Option<Vehicle>,
    home: Home,
    earth: Option<FlatEarth>,
    settings: Settings,
}

/// Where a [start that arms](MissionPlan::start_arming) is.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Arming {
    /// Asking the flight controller to arm since then.
    Since(Instant),
    /// Not armed in time: the disarm went out, and the mission stops on the next pass.
    GivingUp,
}

/// The plan, kept for the bridge ([`Missions`]): what a ground station uploads, reads back, and
/// clears, and starts, pauses, or takes back. Shared with the [`MissionService`] that flies it.
#[derive(Debug, Clone)]
pub struct MissionPlan(Arc<Mutex<Shared>>);

impl MissionPlan {
    fn lock(&self) -> MutexGuard<'_, Shared> {
        self.0.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// Starts the plan from `first` as [`Missions::start`] does, arming a disarmed vehicle
    /// first: an agent's start (`POST /mission/start`), with no ground station to arm it, as
    /// ArduCopter's `AUTO_OPTIONS` "Allow Arming" lets a start in Auto arm
    /// (`ModeAuto::allows_arming`). The [`MissionService`] takes control and asks the flight
    /// controller to arm, staying where the vehicle is; once armed it flies the plan. If the
    /// vehicle isn't armed within 5 s of `now`, it sends a disarm, in case a late arm lands
    /// after it gave up, and the mission stops.
    ///
    /// # Errors
    ///
    /// [`MissionRefused`] as [`Missions::start`] refuses.
    pub fn start_arming(&mut self, first: u16, now: Instant) -> Result<(), MissionRefused> {
        // One lock for both, so the service can't step the started mission on a disarmed
        // vehicle, stopping it, before it is marked arming.
        let mut shared = self.lock();
        start(&mut shared, first)?;
        let disarmed = shared.vehicle.is_some_and(|v| !v.armed);
        shared.arming = disarmed.then_some(Arming::Since(now));
        Ok(())
    }
}

/// [`Missions::start`] on the locked `shared`.
fn start(shared: &mut Shared, first: u16) -> Result<(), MissionRefused> {
    let plan = |reason: &str| MissionRefused::Plan(reason.to_owned());
    let earth = shared
        .earth
        .ok_or_else(|| plan("no origin (--no-origin)"))?;
    let home_m = shared.home.local_m().ok_or_else(|| plan("no home yet"))?;
    let vehicle_m = shared
        .vehicle
        .map(|v| v.position_m)
        .filter(|p| p.iter().all(|v| v.is_finite()))
        .ok_or_else(|| plan("no position"))?;
    if usize::from(first) >= shared.plan.len() {
        return Err(plan(if shared.plan.is_empty() {
            "no plan"
        } else {
            "start past the plan's end"
        }));
    }
    let items = place(&shared.plan, &earth, home_m).map_err(MissionRefused::Plan)?;
    shared.run = Some(Sequencer::new(
        items,
        usize::from(first),
        shared.settings,
        home_m,
        vehicle_m,
    ));
    shared.arming = None;
    Ok(())
}

impl Missions for MissionPlan {
    /// Refused while a mission flies the plan or holds at its end; a new plan ends a mission
    /// that stopped or completed.
    fn replace(&mut self, items: Vec<MissionItem>) -> Result<(), MissionBusy> {
        let mut shared = self.lock();
        if shared.run.as_ref().is_some_and(Sequencer::commands) {
            return Err(MissionBusy);
        }
        shared.plan = items;
        shared.run = None;
        shared.arming = None;
        Ok(())
    }

    fn items(&self) -> Vec<MissionItem> {
        self.lock().plan.clone()
    }

    /// Places the plan in the local frame and flies it from `first`, from where the vehicle
    /// is. Refused without an origin, home, or position, for an item past the plan's end, or a
    /// plan it can't place (a takeoff at or below home).
    fn start(&mut self, first: u16) -> Result<(), MissionRefused> {
        start(&mut self.lock(), first)
    }

    fn pause(&mut self, pause: bool) -> Result<(), MissionRefused> {
        let mut shared = self.lock();
        let vehicle_m = shared
            .vehicle
            .map_or(Vec3::from_element(f32::NAN), |v| v.position_m);
        let paused = shared
            .run
            .as_mut()
            .is_some_and(|run| run.pause(pause, vehicle_m));
        if paused {
            Ok(())
        } else {
            Err(MissionRefused::NotFlying)
        }
    }

    fn take_over(&mut self) -> bool {
        let Some(run) = &mut self.lock().run else {
            return false;
        };
        let commanding = run.commands();
        run.stop();
        commanding
    }

    fn progress(&self) -> Option<MissionProgress> {
        self.lock().run.as_ref().map(Sequencer::progress)
    }
}

/// Flies the [`MissionPlan`] once a ground station or an agent starts it: the service named
/// `"mission"`. While the mission flies (active or paused, or holding at the end of a plan that
/// didn't land) and the vehicle is armed, it [claims control](Service::claims_control) and
/// sends the flight controller its order for the item flown (how each item flies: the crate
/// README) and a link heartbeat every 100 ms; once it stops, lands, or the vehicle disarms,
/// control goes back to the hub's default source, the ground station. A flight controller
/// quiet for [`DEFAULT_FC_TIMEOUT`] stops the mission, which flies again only on a new start.
///
/// It arms only for a [start that arms](MissionPlan::start_arming): claiming control from the
/// start, it sends a link heartbeat, an arm, and a hold where the vehicle is every 100 ms until
/// the flight controller reports it armed, then flies. Taken over, the mission stops; not armed
/// within 5 s, it sends a disarm at once (a late arm must not leave the vehicle armed on the
/// ground with no source heartbeating it) and stops. It disarms no vehicle it flew: a land
/// item's touchdown does.
#[derive(Debug)]
pub struct MissionService {
    plan: MissionPlan,
    last_order: Option<Instant>,
    /// When the flight controller's latest heartbeat came.
    heard_fc: Option<Instant>,
}

impl MissionService {
    /// A service flying an empty plan placed through `earth` (none: no mission can start), and
    /// the plan's store for the bridge.
    pub fn new(earth: Option<FlatEarth>, settings: Settings) -> (Self, MissionPlan) {
        let plan = MissionPlan(Arc::new(Mutex::new(Shared {
            plan: Vec::new(),
            run: None,
            arming: None,
            vehicle: None,
            home: Home::default(),
            earth,
            settings,
        })));
        let service = Self {
            plan: plan.clone(),
            last_order: None,
            heard_fc: None,
        };
        (service, plan)
    }

    fn commands(&self) -> bool {
        self.plan
            .lock()
            .run
            .as_ref()
            .is_some_and(Sequencer::commands)
    }
}

impl Service for MissionService {
    fn name(&self) -> &'static str {
        MISSION
    }

    fn on_downlink(&mut self, msg: &Downlink, now: Instant) {
        if matches!(msg, Downlink::Heartbeat { .. }) {
            self.heard_fc = Some(now);
        }
        let mut shared = self.plan.lock();
        match msg {
            Downlink::Heartbeat {
                armed,
                flight_mode,
                home,
                ..
            } => {
                let vehicle = shared.vehicle.get_or_insert(Vehicle {
                    armed: false,
                    position_m: Vec3::from_element(f32::NAN),
                    flight_mode: FlightMode::default(),
                });
                vehicle.armed = *armed;
                vehicle.flight_mode = flight_mode.mode;
                shared.home = *home;
            }
            Downlink::State(state) => {
                if let Some(vehicle) = &mut shared.vehicle {
                    vehicle.position_m = state.position_m;
                }
            }
            _ => {}
        }
    }

    fn step(&mut self, now: Instant, to_fc: &mut Vec<Uplink>) -> ServiceActivity {
        let mut shared = self.plan.lock();
        let Some(vehicle) = shared.vehicle else {
            return ServiceActivity::default();
        };
        let quiet = self
            .heard_fc
            .is_none_or(|heard| now.saturating_duration_since(heard) > DEFAULT_FC_TIMEOUT);
        if let Some(run) = shared.run.as_mut().filter(|run| run.commands() && quiet) {
            // What it knows of the vehicle is stale, and a mission resumes only on a new start.
            log::info!("mission stopped: the flight controller went quiet");
            run.stop();
        }
        let (order, arm_to) = match arm(&mut shared, &vehicle, now) {
            Some((order, arm_to)) => (Some(order), Some(arm_to)),
            None => (
                shared.run.as_mut().and_then(|run| run.step(&vehicle, now)),
                None,
            ),
        };
        let Some(order) = order else {
            return ServiceActivity::default();
        };
        // The disarm goes out in its pass, due or not: the next pass stops the mission.
        let disarm = arm_to == Some(false);
        if !disarm
            && self
                .last_order
                .is_some_and(|last| now.saturating_duration_since(last) < ORDER_INTERVAL)
        {
            return ServiceActivity::default();
        }
        self.last_order = Some(now);
        send(order, arm_to, to_fc);
        ServiceActivity::default()
    }

    fn alive(&self, _now: Instant) -> bool {
        self.commands()
    }

    fn claims_control(&self) -> bool {
        let shared = self.plan.lock();
        let armed = shared.vehicle.is_some_and(|v| v.armed);
        let commands = shared.run.as_ref().is_some_and(Sequencer::commands);
        commands && (armed || shared.arming.is_some())
    }
}

/// One pass at `now` of arming `vehicle` for `shared`'s mission: the order to stay put and
/// whether to arm (`true` while it asks, `false` once, when it gives up after
/// [`ARM_TIMEOUT`]), or `None` when it doesn't arm (armed: the mission flies; taken over, or
/// given up: the mission stops).
fn arm(shared: &mut Shared, vehicle: &Vehicle, now: Instant) -> Option<(Order, bool)> {
    let arming = shared.arming?;
    let run = shared.run.as_mut().filter(|run| run.commands());
    match (run, arming) {
        (Some(run), Arming::Since(since)) if !vehicle.armed => {
            let stay = run.stay_at(vehicle.position_m);
            if now.saturating_duration_since(since) <= ARM_TIMEOUT {
                return Some((stay, true));
            }
            log::info!(
                "mission stopping: the vehicle didn't arm within {ARM_TIMEOUT:?}: refused, or a \
                 start within FS_REARM_QUIET of a touchdown"
            );
            shared.arming = Some(Arming::GivingUp);
            return Some((stay, false));
        }
        (Some(run), Arming::GivingUp) => run.stop(),
        _ => {}
    }
    shared.arming = None;
    None
}

/// Queues `order` for the flight controller: a link heartbeat, an arm or disarm when `arm_to`
/// says, the regime it needs, and what to fly.
fn send(order: Order, arm_to: Option<bool>, to_fc: &mut Vec<Uplink>) {
    to_fc.push(Uplink::Control(Control::Heartbeat));
    if let Some(arm) = arm_to {
        to_fc.push(Uplink::Control(Control::Arm(arm)));
    }
    if let Some(regime) = order.regime {
        to_fc.push(Uplink::Control(Control::Regime(regime)));
    }
    to_fc.push(Uplink::Control(Control::Command(Command::armed(
        order.input,
    ))));
}
