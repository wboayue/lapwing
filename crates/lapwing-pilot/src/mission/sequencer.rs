//! Flying a mission plan, one item after another: see [`Sequencer`].

use std::time::{Duration, Instant};

use lapwing_bridge::{MissionProgress, MissionState};
use lapwing_link::lapwing::commanders::waypoint::{
    DEFAULT_ACCEPTANCE_RADIUS_M, DEFAULT_ALTITUDE_ACCEPTANCE_M, DEFAULT_CORNER_RANGE_M,
    DEFAULT_PLANE_ALTITUDE_ACCEPTANCE_M,
};
use lapwing_link::lapwing::guidance::copter::{
    DEFAULT_ALTITUDE_LEASH_M, DEFAULT_MAX_GROUND_RAISE_M, DEFAULT_WAYPOINT_CLEARANCE_M,
};
use lapwing_link::lapwing::guidance::horizon::passed_waypoint;
use lapwing_link::lapwing::{
    ControlInput, FlightMode, FlightRegime, LandCommand, Vec2, Vec3, WaypointCommand,
};
use lapwing_mavlink::FlatEarth;
use lapwing_mavlink::mission::{Altitude, AltitudeFrame, MissionItem, SpeedKind};

#[cfg(test)]
mod tests;

/// Highest over home, in m, that guidance raises a low waypoint's hover by touches of the ground, at
/// its default `GUID_GND_CLR` and `GUID_GND_RAISE`.
const MAX_RAISED_HOVER_M: f32 = DEFAULT_WAYPOINT_CLEARANCE_M + DEFAULT_MAX_GROUND_RAISE_M;

/// Fastest a raised hover moves vertically, in m/s. Higher: a slow descent looks like a hover; lower:
/// the estimate's noise keeps starting the time over. On the sim, over ground 1.5 m higher than
/// known, every multirotor's and quadplane's hover counts within 11.9 s at 0.3 m/s, and within
/// 13.3 s at 0.1 (100 flights) (#1104). A flight controller set to descend slower than this
/// (`GUID_DESC_MAX`) can count a low waypoint early, up to 2.8 m over it.
const RAISED_HOVER_CLIMB_MPS: f32 = 0.3;

/// How long the vehicle hovers over a low waypoint before it counts as reached from above. On its way
/// down from 3 m, a vehicle is slower than [`RAISED_HOVER_CLIMB_MPS`] for at most 0.53 s before it
/// reaches the waypoint, on every sim airframe, in winds to 6 m/s and updrafts to 4 m/s (882
/// flights) (#1104).
const RAISED_HOVER_FOR: Duration = Duration::from_secs(5);

/// The vehicle as the flight controller last reported it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Vehicle {
    /// Motors armed.
    pub(crate) armed: bool,
    /// Local north, east, up, in meters; NaN where it has none.
    pub(crate) position_m: Vec3,
    /// Vertical speed, up positive, in m/s; NaN where it has none.
    pub(crate) climb_mps: f32,
    /// What guidance flies.
    pub(crate) flight_mode: FlightMode,
}

/// What a mission flies that the plan doesn't say.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Settings {
    /// Horizontal speed until a speed item changes it, in m/s.
    pub cruise_speed_mps: f32,
    /// The least height above home a return flies home at, in meters; higher if the vehicle
    /// already is.
    pub return_altitude_m: f32,
}

/// A low copter waypoint counted as reached from over its altitude acceptance.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct ReachedHigh {
    /// The waypoint's item, counted from 0.
    pub(crate) item: u16,
    /// How far over the waypoint the vehicle hovers, in m.
    pub(crate) over_m: f32,
}

/// What a [`Sequencer::step`] asks the flight controller to fly.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Order {
    /// What to fly.
    pub(crate) input: ControlInput,
    /// The regime to fly it in, while an item needs one (a transition, a VTOL land).
    pub(crate) regime: Option<FlightRegime>,
}

/// A [`MissionItem`] placed in the local frame (north, east, up from the flight controller's
/// origin), its altitudes resolved against home.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) enum Placed {
    /// Climb to `up_m`, over `at` or where the vehicle is; in copter flight for a VTOL.
    Takeoff {
        at: Option<Vec2>,
        up_m: f32,
        vtol: bool,
    },
    /// Fly to `at` at `up_m`, then hold there `hold_s` seconds.
    Waypoint {
        at: Vec2,
        up_m: f32,
        hold_s: f32,
        acceptance_radius_m: f32,
        heading_rad: Option<f32>,
    },
    /// Fly to `at` at the height flown, then land there (where the vehicle is, without `at`);
    /// in copter flight for a VTOL.
    Land { at: Option<Vec2>, vtol: bool },
    /// Climb to the return altitude, fly home, and land.
    Return,
    /// Fly at this horizontal speed from now, in m/s.
    Speed(f32),
    /// Fly in `regime` from now.
    Transition(FlightRegime),
    /// Nothing to fly: a marker (land start), a speed with no change, or one the flight
    /// controller has no setting for (climb, descent).
    Skip,
}

/// Places `items` in the local frame through `earth`, with altitudes above home taken from
/// `home_m` (local north, east, up).
///
/// # Errors
///
/// Why the plan can't be flown: a takeoff at or below home, or a waypoint in copter flight at
/// home's height ([`held_off_the_ground`]). A plan flies copter until it transitions.
pub(crate) fn place(
    items: &[MissionItem],
    earth: &FlatEarth,
    home_m: Vec3,
) -> Result<Vec<Placed>, String> {
    let up_m = |altitude: Altitude| match altitude.frame {
        AltitudeFrame::AboveHome => home_m.z + altitude.up_m,
        AltitudeFrame::AboveMeanSeaLevel => earth.local_up_m(altitude.up_m),
    };
    let mut regime = FlightRegime::Copter;
    items
        .iter()
        .enumerate()
        .map(|(seq, item)| {
            match *item {
                MissionItem::Transition(to) => regime = to,
                MissionItem::VtolTakeoff { .. } | MissionItem::VtolLand { .. } => {
                    regime = FlightRegime::Copter;
                }
                MissionItem::Waypoint { altitude, .. } if regime == FlightRegime::Copter => {
                    let over_home_m = match altitude.frame {
                        AltitudeFrame::AboveHome => altitude.up_m,
                        AltitudeFrame::AboveMeanSeaLevel => up_m(altitude) - home_m.z,
                    };
                    if held_off_the_ground(over_home_m) {
                        return Err(format!(
                            "item {seq}: waypoint {over_home_m:.1} m above home, at the ground: \
                             end with a land"
                        ));
                    }
                }
                _ => {}
            }
            let placed = match *item {
                MissionItem::Takeoff { at, altitude, .. }
                | MissionItem::VtolTakeoff { at, altitude, .. } => {
                    let up_m = up_m(altitude);
                    // A NaN altitude climbs nowhere either.
                    if up_m.is_nan() || up_m <= home_m.z {
                        return Err(format!("item {seq}: takeoff at or below home"));
                    }
                    Placed::Takeoff {
                        at: at.map(|at| earth.local_m(at)),
                        up_m,
                        vtol: matches!(item, MissionItem::VtolTakeoff { .. }),
                    }
                }
                MissionItem::Waypoint {
                    at,
                    altitude,
                    hold_s,
                    acceptance_radius_m,
                    heading_deg,
                } => Placed::Waypoint {
                    at: earth.local_m(at),
                    up_m: up_m(altitude),
                    hold_s,
                    acceptance_radius_m: acceptance_radius_m.unwrap_or(DEFAULT_ACCEPTANCE_RADIUS_M),
                    heading_rad: heading_deg.map(f32::to_radians),
                },
                MissionItem::Land { at, .. } | MissionItem::VtolLand { at, .. } => Placed::Land {
                    at: at.map(|at| earth.local_m(at)),
                    vtol: matches!(item, MissionItem::VtolLand { .. }),
                },
                MissionItem::ReturnToLaunch => Placed::Return,
                // No speed is MAVLink's "no change".
                MissionItem::ChangeSpeed { kind, speed_mps } => match (kind, speed_mps) {
                    (SpeedKind::Air | SpeedKind::Ground, Some(speed_mps)) => {
                        Placed::Speed(speed_mps)
                    }
                    _ => Placed::Skip,
                },
                MissionItem::Transition(regime) => Placed::Transition(regime),
                MissionItem::LandStart => Placed::Skip,
            };
            Ok(placed)
        })
        .collect()
}

/// Whether the flight controller holds a copter waypoint `over_home_m` above home, in meters, off
/// the ground instead of flying to it, at its default `GUID_GND_CLR` and `GUID_ALT_LEASH`. Only a
/// land goes down to the ground, and a waypoint more than 0.3 m under home would never count as
/// reached: the mission would hover there until the battery ran out (#1104). One further down is
/// flown to, into a valley.
fn held_off_the_ground(over_home_m: f32) -> bool {
    (-DEFAULT_ALTITUDE_LEASH_M..DEFAULT_WAYPOINT_CLEARANCE_M).contains(&over_home_m)
}

/// Flies placed items in order, from the vehicle's reports, as PX4's `Mission` and ArduPilot's
/// `ModeAuto` step a plan:
///
/// - **Takeoff:** climb over the takeoff point (or where the vehicle is) until within
///   [`DEFAULT_ALTITUDE_ACCEPTANCE_M`] of its altitude. A VTOL's takes off in copter flight.
/// - **Waypoint:** fly to it, stopping on it, until within its acceptance radius (or past it along
///   the leg from the previous target, missed wide) and its altitude acceptance (wider in plane
///   flight), as [`WaypointFollower`](lapwing_link::lapwing::commanders::WaypointFollower)
///   does; then hold there `hold_s`. In plane flight, a waypoint without a hold whose next
///   item with a place is a waypoint goes out with the [target
///   horizon](lapwing_link::lapwing::guidance::horizon): the leg into it at the cruise speed,
///   and the next waypoint. Guidance turns onto the next leg before reaching it, and the
///   waypoint is passed on the corner's bisector ([`passed_waypoint`]), where the turn crosses.
///   A plane that arrives outside the altitude acceptance loses the horizon and loiters over
///   the waypoint until within it, as `WaypointFollower::with_wait_for_altitude` does (#451).
/// - **Land:** fly to its point at the height flown, then land on it; the flight controller
///   disarms on touchdown, which completes the mission. A VTOL's lands in copter flight.
/// - **Return:** climb over where the vehicle is to the return altitude above home, or stay
///   higher, as ArduCopter's `ModeRTL::compute_return_target` does; fly home; land there.
/// - **Speed:** cruise at it from now. **Transition:** ask for the regime,
///   hold the last target until guidance flies it.
///
/// After the last item, a plan that didn't land holds over its last target (complete, still
/// [commanding](Self::commands)). A disarm stops the mission, or completes it while it lands. A
/// pause holds where the vehicle was until continued; a [`stop`](Self::stop) (the ground station
/// took over, or the flight controller went quiet) ends it, or the hold at the plan's end.
#[derive(Debug, Clone)]
pub(crate) struct Sequencer {
    items: Vec<Placed>,
    current: usize,
    /// Step within the current item: see each item's flight above.
    phase: u8,
    state: MissionState,
    return_altitude_m: f32,
    cruise_speed_mps: f32,
    home_m: Vec3,
    /// Where the vehicle was when the current item began.
    entry_m: Vec3,
    /// When the current item's hold began.
    held_since: Option<Instant>,
    /// Whether a plane arrived at the current waypoint outside its altitude acceptance and
    /// loiters over it until within.
    waiting_for_altitude: bool,
    /// Since when the vehicle has hovered over the current waypoint, too high to reach it
    /// ([`hovers_raised`](Self::hovers_raised)).
    raised_since: Option<Instant>,
    /// The latest waypoint reached that way, until [taken](Self::take_reached_high).
    reached_high: Option<ReachedHigh>,
    /// What was flown last: held through a transition, a pause, or the plan's end.
    last: Option<WaypointCommand>,
    /// The horizontal target before the current one: the leg a waypoint is passed along.
    leg_from_m: Option<Vec2>,
    /// Where a pause holds.
    pause_m: Option<Vec3>,
    /// Whether the plan ran out without a land and the mission holds over its last target.
    holds_end: bool,
}

impl Sequencer {
    /// Flies `items` from item `first`, with the vehicle at `vehicle_m` (local north, east, up)
    /// and home at `home_m`.
    pub(crate) fn new(
        items: Vec<Placed>,
        first: usize,
        settings: Settings,
        home_m: Vec3,
        vehicle_m: Vec3,
    ) -> Self {
        Self {
            items,
            current: first,
            phase: 0,
            state: MissionState::Active,
            return_altitude_m: settings.return_altitude_m,
            cruise_speed_mps: settings.cruise_speed_mps,
            home_m,
            entry_m: vehicle_m,
            held_since: None,
            waiting_for_altitude: false,
            raised_since: None,
            reached_high: None,
            last: None,
            leg_from_m: Some(vehicle_m.xy()),
            pause_m: None,
            holds_end: false,
        }
    }

    /// Whether the mission commands the vehicle: flying (active or paused), or holding at the
    /// end of a plan that didn't land.
    pub(crate) fn commands(&self) -> bool {
        self.state.flies() || self.holds_end
    }

    /// Where the mission is: the item flown or last flown.
    pub(crate) fn progress(&self) -> MissionProgress {
        let last = self.items.len().saturating_sub(1);
        MissionProgress {
            // A plan from an upload has at most `u16::MAX` items.
            current: u16::try_from(self.current.min(last)).unwrap_or(u16::MAX),
            total: u16::try_from(self.items.len()).unwrap_or(u16::MAX),
            state: self.state,
        }
    }

    /// The waypoint reached from too high since the last call, if any.
    pub(crate) fn take_reached_high(&mut self) -> Option<ReachedHigh> {
        self.reached_high.take()
    }

    /// Pauses, holding at `vehicle_m`, or continues. Only a mission flying pauses or continues;
    /// returns whether this one does.
    pub(crate) fn pause(&mut self, pause: bool, vehicle_m: Vec3) -> bool {
        match (self.state, pause) {
            (MissionState::Active, true) => {
                self.state = MissionState::Paused;
                // No position: hold the last target instead (where to fly it, if none either).
                self.pause_m = if vehicle_m.iter().all(|v| v.is_finite()) {
                    Some(vehicle_m)
                } else {
                    self.last.map(|last| {
                        Vec3::new(last.position_m.x, last.position_m.y, last.altitude_m)
                    })
                };
            }
            (MissionState::Paused, false) => self.state = MissionState::Active,
            (MissionState::Active | MissionState::Paused, _) => {}
            _ => return false,
        }
        true
    }

    /// What to fly while the vehicle arms to start the mission: stay at `vehicle_m` (local
    /// north, east, up), where it sits on the ground.
    pub(crate) fn stay_at(&self, vehicle_m: Vec3) -> Order {
        self.order(self.stop_at(vehicle_m.xy(), vehicle_m.z))
    }

    /// Ends the mission where it is, or its hold at the plan's end.
    pub(crate) fn stop(&mut self) {
        if self.state.flies() {
            self.state = MissionState::Stopped;
        }
        self.holds_end = false;
    }

    /// What to fly at `now` for `vehicle`, advancing past items it has finished; `None` once
    /// the mission no longer commands the vehicle (stopped, disarmed).
    pub(crate) fn step(&mut self, vehicle: &Vehicle, now: Instant) -> Option<Order> {
        if !vehicle.armed {
            self.holds_end = false;
            if self.state.flies() {
                self.state = if self.landing() {
                    MissionState::Complete
                } else {
                    MissionState::Stopped
                };
            }
            return None;
        }
        match self.state {
            MissionState::Active => {}
            MissionState::Paused => {
                self.raised_since = None;
                let hold_m = self.pause_m.unwrap_or(vehicle.position_m);
                return Some(self.fly(self.stop_at(hold_m.xy(), hold_m.z)));
            }
            MissionState::Complete if self.holds_end => {
                return self.last.map(|last| self.order(last));
            }
            MissionState::Complete | MissionState::Stopped => return None,
        }
        // Each pass either orders something or finishes an item; the plan bounds the passes.
        for _ in 0..=self.items.len() {
            let Some(&item) = self.items.get(self.current) else {
                self.state = MissionState::Complete;
                self.holds_end = true;
                let last = self
                    .last
                    .unwrap_or_else(|| self.stop_at(vehicle.position_m.xy(), vehicle.position_m.z));
                self.last = Some(last);
                return Some(self.order(last));
            };
            match self.fly_item(item, vehicle, now) {
                Some(order) => return Some(order),
                None => self.next(vehicle),
            }
        }
        None
    }

    /// Whether the current item is coming down to land.
    fn landing(&self) -> bool {
        match self.items.get(self.current) {
            Some(Placed::Land { .. }) => true,
            Some(Placed::Return) => self.phase >= RETURN_LAND,
            _ => false,
        }
    }

    /// The order for `item` now, or `None` when it is done.
    fn fly_item(&mut self, item: Placed, vehicle: &Vehicle, now: Instant) -> Option<Order> {
        let position_m = vehicle.position_m;
        match item {
            Placed::Takeoff { at, up_m, vtol } => {
                let at = at.unwrap_or(self.entry_m.xy());
                if at_altitude(position_m.z, up_m, DEFAULT_ALTITUDE_ACCEPTANCE_M) {
                    return None;
                }
                let order = self.fly(self.stop_at(at, up_m));
                Some(if vtol { copter(order) } else { order })
            }
            Placed::Waypoint {
                at,
                up_m,
                hold_s,
                acceptance_radius_m,
                heading_rad,
            } => {
                if self.held_since.is_none() {
                    let arrived = self.arrived(at, acceptance_radius_m, hold_s, vehicle);
                    let reached = self.at_waypoint_altitude(arrived, up_m, vehicle);
                    if reached || self.hovers_raised(arrived, up_m, vehicle, now) {
                        self.held_since = Some(now);
                    }
                }
                let (velocity_mps, next_position_m) = self
                    .horizon(at, hold_s, vehicle)
                    .map_or((None, None), |(leg_mps, next_m)| {
                        (Some(leg_mps), Some(next_m))
                    });
                let target = WaypointCommand {
                    heading_rad,
                    velocity_mps,
                    next_position_m,
                    ..self.stop_at(at, up_m)
                };
                let held = self
                    .held_since
                    .is_some_and(|since| now.saturating_duration_since(since) >= hold(hold_s));
                if held {
                    return None;
                }
                Some(self.fly(target))
            }
            Placed::Land { at, vtol } => {
                if vtol && vehicle.flight_mode != FlightMode::Copter {
                    let hold = self
                        .last
                        .unwrap_or_else(|| self.stop_at(position_m.xy(), position_m.z));
                    return Some(copter(self.order(hold)));
                }
                let at = at.unwrap_or(self.entry_m.xy());
                if self.phase == 0 && !within(position_m.xy(), at, DEFAULT_ACCEPTANCE_RADIUS_M) {
                    let order = self.fly(self.stop_at(at, self.entry_m.z));
                    return Some(if vtol { copter(order) } else { order });
                }
                self.phase = 1;
                let land = ControlInput::Land(LandCommand { position_m: at });
                Some(Order {
                    input: land,
                    regime: vtol.then_some(FlightRegime::Copter),
                })
            }
            Placed::Return => Some(self.fly_return(vehicle)),
            Placed::Speed(speed_mps) => {
                self.cruise_speed_mps = speed_mps;
                None
            }
            Placed::Transition(regime) => {
                if vehicle.flight_mode == flown(regime) {
                    return None;
                }
                let hold = self
                    .last
                    .unwrap_or_else(|| self.stop_at(position_m.xy(), position_m.z));
                Some(Order {
                    regime: Some(regime),
                    ..self.order(hold)
                })
            }
            Placed::Skip => None,
        }
    }

    /// A return's order: climb, fly home, land.
    fn fly_return(&mut self, vehicle: &Vehicle) -> Order {
        let position_m = vehicle.position_m;
        let home = self.home_m.xy();
        let return_up_m = self.entry_m.z.max(self.home_m.z + self.return_altitude_m);
        if self.phase == RETURN_CLIMB {
            if !at_altitude(position_m.z, return_up_m, DEFAULT_ALTITUDE_ACCEPTANCE_M) {
                return self.fly(self.stop_at(self.entry_m.xy(), return_up_m));
            }
            self.phase = RETURN_HOME;
        }
        if self.phase == RETURN_HOME {
            if !within(position_m.xy(), home, DEFAULT_ACCEPTANCE_RADIUS_M) {
                return self.fly(self.stop_at(home, return_up_m));
            }
            self.phase = RETURN_LAND;
        }
        Order {
            input: ControlInput::Land(LandCommand { position_m: home }),
            regime: None,
        }
    }

    /// Moves to the next item, from where `vehicle` is.
    fn next(&mut self, vehicle: &Vehicle) {
        if let Some(last) = self.last {
            self.leg_from_m = Some(last.position_m);
        }
        self.current += 1;
        self.phase = 0;
        self.held_since = None;
        self.waiting_for_altitude = false;
        self.raised_since = None;
        self.entry_m = vehicle.position_m;
    }

    /// Whether `vehicle` is at a waypoint at `at`, held `hold_s`, horizontally: within `radius_m` or
    /// past it ([`passed_waypoint`]: on the corner's bisector when the order carries the horizon,
    /// else square to the leg). A plane waiting for its altitude stays arrived until it leaves
    /// plane flight.
    fn arrived(&mut self, at: Vec2, radius_m: f32, hold_s: f32, vehicle: &Vehicle) -> bool {
        // The wait is a plane's: one that leaves plane flight (a fallback to hover) reaches
        // the waypoint as a copter does.
        self.waiting_for_altitude &= vehicle.flight_mode == FlightMode::Plane;
        // The next target the order carries, so the commander passes the waypoint where
        // guidance turns.
        let next_m = self.horizon(at, hold_s, vehicle).map(|(_, next_m)| next_m);
        let position_m = vehicle.position_m.xy();
        let passed = passed_waypoint(
            position_m,
            at,
            self.leg_from_m.map(|from| at - from),
            next_m,
            DEFAULT_CORNER_RANGE_M,
        );
        within(position_m, at, radius_m) || passed || self.waiting_for_altitude
    }

    /// Whether `vehicle`, [`arrived`](Self::arrived) at a waypoint `up_m` high, is within the
    /// altitude acceptance of it (wider in plane flight): it is reached. A plane outside it starts
    /// waiting for it, until within it or out of plane flight.
    fn at_waypoint_altitude(&mut self, arrived: bool, up_m: f32, vehicle: &Vehicle) -> bool {
        let plane = vehicle.flight_mode == FlightMode::Plane;
        let acceptance_m = if plane {
            DEFAULT_PLANE_ALTITUDE_ACCEPTANCE_M
        } else {
            DEFAULT_ALTITUDE_ACCEPTANCE_M
        };
        let level = at_altitude(vehicle.position_m.z, up_m, acceptance_m);
        if plane && arrived && !level {
            self.waiting_for_altitude = true;
        }
        arrived && level
    }

    /// Whether a copter, [`arrived`](Self::arrived) at a waypoint `up_m` high, has hovered over it
    /// for [`RAISED_HOVER_FOR`]: guidance holds a low waypoint over where the vehicle touched ground
    /// higher than known (or rising air looked like it), which can be above the altitude acceptance
    /// for good, and the mission would hover there instead of flying on to its land (#1104). So the
    /// waypoint counts as reached, noted for [`take_reached_high`](Self::take_reached_high).
    ///
    /// Only for a hover as low as guidance raises one ([`MAX_RAISED_HOVER_M`] over home, and the
    /// altitude acceptance), so a waypoint that low, and only from above. A plane that low is within
    /// its altitude acceptance already. Moving vertically, as on the way down, or an unknown height
    /// or speed starts the time over.
    fn hovers_raised(&mut self, arrived: bool, up_m: f32, vehicle: &Vehicle, now: Instant) -> bool {
        let over_home_m = up_m - self.home_m.z;
        let over_waypoint_m = vehicle.position_m.z - up_m;
        let hover_m = vehicle.position_m.z - self.home_m.z;
        // Each is false for NaN.
        let raised = arrived
            && over_home_m >= 0.0
            && over_waypoint_m > 0.0
            && hover_m <= MAX_RAISED_HOVER_M + DEFAULT_ALTITUDE_ACCEPTANCE_M
            && vehicle.climb_mps.abs() < RAISED_HOVER_CLIMB_MPS;
        if !raised {
            self.raised_since = None;
            return false;
        }
        let since = *self.raised_since.get_or_insert(now);
        if now.saturating_duration_since(since) < RAISED_HOVER_FOR {
            return false;
        }
        self.reached_high = Some(ReachedHigh {
            item: self.progress().current,
            over_m: over_waypoint_m,
        });
        true
    }

    /// The target horizon for a waypoint at `at` held `hold_s`: the leg into it from the
    /// previous target at the cruise speed (m/s, north, east), and the next waypoint (local
    /// north, east, m). Only in plane flight, for a waypoint without a hold whose next item
    /// with a place (past speed items and markers) is a waypoint, and not while waiting for
    /// altitude; `None` also for a zero-length or non-finite leg or no positive cruise speed.
    fn horizon(&self, at: Vec2, hold_s: f32, vehicle: &Vehicle) -> Option<(Vec2, Vec2)> {
        if vehicle.flight_mode != FlightMode::Plane
            || !hold(hold_s).is_zero()
            || self.waiting_for_altitude
        {
            return None;
        }
        let next_m = self.next_waypoint_m()?;
        // A NaN speed passes here and fails the finiteness check below.
        if self.cruise_speed_mps <= 0.0 {
            return None;
        }
        let leg = (at - self.leg_from_m?).try_normalize(0.0)?;
        let leg_mps = leg * self.cruise_speed_mps;
        leg_mps
            .iter()
            .all(|v| v.is_finite())
            .then_some((leg_mps, next_m))
    }

    /// Where the waypoint after the current item is, when the next item with a place is one:
    /// speed items and markers are passed over; a takeoff, land, return, or transition ends
    /// the horizon, as does the plan's end.
    fn next_waypoint_m(&self) -> Option<Vec2> {
        let after = self.items.get(self.current + 1..)?;
        let placed = after
            .iter()
            .find(|item| !matches!(item, Placed::Speed(_) | Placed::Skip))?;
        match *placed {
            Placed::Waypoint { at, .. } => Some(at),
            _ => None,
        }
    }

    /// A waypoint stopping on `at` at `up_m`, at the cruise speed.
    fn stop_at(&self, at: Vec2, up_m: f32) -> WaypointCommand {
        WaypointCommand {
            position_m: at,
            velocity_mps: None,
            altitude_m: up_m,
            cruise_speed_mps: self.cruise_speed_mps,
            heading_rad: None,
            next_position_m: None,
        }
    }

    /// Flies `target`, kept as the last flown.
    fn fly(&mut self, target: WaypointCommand) -> Order {
        self.last = Some(target);
        self.order(target)
    }

    /// The order to fly `target`.
    fn order(&self, target: WaypointCommand) -> Order {
        Order {
            input: ControlInput::Waypoint(target),
            regime: None,
        }
    }
}

/// A return's phases: climbing, flying home, landing.
const RETURN_CLIMB: u8 = 0;
const RETURN_HOME: u8 = 1;
const RETURN_LAND: u8 = 2;

/// `order` in copter flight.
fn copter(order: Order) -> Order {
    Order {
        regime: Some(FlightRegime::Copter),
        ..order
    }
}

/// The flight mode that flies `regime` (not a transition to it).
fn flown(regime: FlightRegime) -> FlightMode {
    match regime {
        FlightRegime::Plane => FlightMode::Plane,
        _ => FlightMode::Copter,
    }
}

/// How long a waypoint's `hold_s` holds; NaN or negative, none.
fn hold(hold_s: f32) -> Duration {
    Duration::try_from_secs_f32(hold_s).unwrap_or(Duration::ZERO)
}

/// Whether `up_m` is within `acceptance_m` of `target_up_m`; never for NaN.
fn at_altitude(up_m: f32, target_up_m: f32, acceptance_m: f32) -> bool {
    (up_m - target_up_m).abs() <= acceptance_m
}

/// Whether `position_m` is within `radius_m` of `at`, horizontally; never for NaN.
fn within(position_m: Vec2, at: Vec2, radius_m: f32) -> bool {
    (at - position_m).norm() <= radius_m
}
