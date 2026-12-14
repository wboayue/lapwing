//! The MAVLink mission protocol, for the plan a ground station uploads, reads back, and clears:
//! see [`MissionService`]. Where the plan is kept is the host's: [`Missions`].

use std::fmt;
use std::time::{Duration, Instant};

use mavlink::MavHeader;
use mavlink::common::*;
use stable_flight_mavlink::mission::MissionItem;
use thiserror::Error;

use crate::encode;
use crate::interval::Interval;
use crate::outbox::Outbox;

#[cfg(test)]
mod tests;

/// How long an upload waits for the item it requested before asking again. QGC's `PlanManager`
/// gives up 1.5 s after sending an item if the next isn't asked for (`_ackTimeout`, "Vehicle did
/// not request all items"), so a lost request must be asked again well inside that.
const ITEM_TIMEOUT: Duration = Duration::from_millis(500);

/// How many times an upload asks again for an item before giving up: 2.5 s of silence.
const MAX_RETRIES: u8 = 5;

/// How often `MISSION_CURRENT` goes out while there is progress to show, besides at once on a
/// change: 1 Hz, as ArduPilot streams it.
const PROGRESS_INTERVAL: Duration = Duration::from_secs(1);

/// Where a ground station's mission plan is kept: the host's mission service, which flies it,
/// or a [`MissionList`]. The bridge only moves the plan between it and the ground station.
///
/// # Examples
///
/// ```
/// use stable_flight_bridge::{MissionList, Missions};
/// use stable_flight_mavlink::mission::MissionItem;
///
/// let mut plan = MissionList::default();
/// plan.replace(vec![MissionItem::ReturnToLaunch])?;
/// assert_eq!(plan.items(), [MissionItem::ReturnToLaunch]);
/// # Ok::<(), stable_flight_bridge::MissionBusy>(())
/// ```
pub trait Missions: fmt::Debug + Send {
    /// Replaces the plan with `items`, as a ground station uploaded it; empty clears it.
    ///
    /// # Errors
    ///
    /// [`MissionBusy`] if the plan can't change now (a mission commands the vehicle: flying, paused, or holding at
    /// its end); the plan stays.
    fn replace(&mut self, items: Vec<MissionItem>) -> Result<(), MissionBusy>;

    /// The plan, first item first.
    fn items(&self) -> Vec<MissionItem>;

    /// Starts flying the plan from item `first` (`MAV_CMD_MISSION_START`), or restarts it there.
    /// The bridge asks only while the flight controller is armed.
    ///
    /// # Errors
    ///
    /// [`MissionRefused`]: nothing here flies missions, or the plan can't be flown from
    /// `first`. Unsupported by default.
    fn start(&mut self, first: u16) -> Result<(), MissionRefused> {
        let _ = first;
        Err(MissionRefused::Unsupported)
    }

    /// Pauses the mission flying, holding where the vehicle is (`pause`), or continues it
    /// (`MAV_CMD_DO_PAUSE_CONTINUE`).
    ///
    /// # Errors
    ///
    /// [`MissionRefused::NotFlying`] with no mission to pause or continue, the default.
    fn pause(&mut self, pause: bool) -> Result<(), MissionRefused> {
        let _ = pause;
        Err(MissionRefused::NotFlying)
    }

    /// The ground station took control back (a stick moved on purpose, an offboard setpoint, an
    /// arm, land, or transition command): stop flying the mission, which a start resumes.
    /// Returns whether a mission was commanding the vehicle (active, paused, or holding at a
    /// plan's end), which the bridge tells the ground station. Nothing, `false`, by default.
    fn take_over(&mut self) -> bool {
        false
    }

    /// Where the mission is, for `MISSION_CURRENT`; `None` before one starts. None by default.
    fn progress(&self) -> Option<MissionProgress> {
        None
    }
}

/// [`Missions::start`] or [`Missions::pause`] refused.
#[derive(Debug, Clone, PartialEq, Eq, Error)]
pub enum MissionRefused {
    /// Nothing here flies missions: acked `UNSUPPORTED`.
    #[error("missions aren't flown here")]
    Unsupported,
    /// No mission flies to pause or continue: acked `DENIED`.
    #[error("no mission flying")]
    NotFlying,
    /// The plan can't be flown, and why (no origin, an item out of range): acked `DENIED`, with
    /// the reason in a `STATUSTEXT`.
    #[error("{0}")]
    Plan(String),
}

/// Where a mission is: [`Missions::progress`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MissionProgress {
    /// The item flown or last flown, counted from 0.
    pub current: u16,
    /// Items in the plan.
    pub total: u16,
    /// What the mission is doing.
    pub state: MissionState,
}

/// What a mission is doing: [`MissionProgress::state`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MissionState {
    /// Flying item `current`.
    Active,
    /// Paused at item `current`, holding where the vehicle was.
    Paused,
    /// Flew the plan to its end: holding over the last item, or landed.
    Complete,
    /// Stopped at item `current`: the ground station took over, or the vehicle disarmed.
    Stopped,
}

impl MissionState {
    /// Whether the mission commands the vehicle: active or paused.
    pub fn flies(self) -> bool {
        matches!(self, MissionState::Active | MissionState::Paused)
    }
}

/// [`Missions::replace`] refused: the plan can't change while a mission commands the vehicle.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Error)]
#[error("the plan can't change while a mission commands the vehicle")]
pub struct MissionBusy;

/// A plan kept in memory and never busy: what a bridge keeps when its host gives it no
/// [`Missions`].
#[derive(Debug, Default, Clone, PartialEq)]
pub struct MissionList(Vec<MissionItem>);

impl Missions for MissionList {
    fn replace(&mut self, items: Vec<MissionItem>) -> Result<(), MissionBusy> {
        self.0 = items;
        Ok(())
    }

    fn items(&self) -> Vec<MissionItem> {
        self.0.clone()
    }
}

/// Moves a ground station's plan of mission type `MISSION` to and from [`Missions`], as QGC's
/// `PlanManager` expects:
///
/// - **Upload:** `MISSION_COUNT` → `MISSION_REQUEST_INT` for each item in turn → its
///   `MISSION_ITEM_INT` → `MISSION_ACK`. An item asked for gets [`ITEM_TIMEOUT`] to come, then is
///   asked for again, [`MAX_RETRIES`] times before the upload ends with `OPERATION_CANCELLED`.
///   An item out of turn is asked for again in turn. An item that isn't a [`MissionItem`]
///   ends the upload with the ack its [`ItemError`](stable_flight_mavlink::mission::ItemError)
///   gives, and the plan stays as it was. With every item in, the plan is replaced and acked
///   `ACCEPTED`, or `DENIED` if [`MissionBusy`]. The last item sent again (its ack was lost) is
///   acked again. A new `MISSION_COUNT` from the same ground station starts over; one from
///   another while an upload is in progress is acked `DENIED`.
/// - **Download:** `MISSION_REQUEST_LIST` → `MISSION_COUNT`; each `MISSION_REQUEST_INT` → that
///   item's `MISSION_ITEM_INT`, from the plan as it was at the count, until the ground station's
///   `MISSION_ACK`. A request past the end is acked `INVALID_SEQUENCE`.
/// - **Clear:** `MISSION_CLEAR_ALL` → the plan emptied, acked `ACCEPTED`, or `DENIED` if
///   [`MissionBusy`].
///
/// Flying the plan is the [`Missions`] host's; the service passes on
/// `MAV_CMD_MISSION_START` (param1, the item to start from: 0 when not a whole number in range),
/// refused `DENIED` while disarmed, and `MAV_CMD_DO_PAUSE_CONTINUE` (param1 0 pauses, 1
/// continues), acked as the host answers, with a refusal's reason as a `STATUSTEXT`. QGC offers
/// neither for a generic autopilot: they are MAVLink Actions (`qgc/MissionActions.json`). Once a
/// mission starts, `MISSION_CURRENT` reports its item and state every second and at once on a
/// change; QGC's plan view follows the item (`MissionManager::_handleMissionCurrent`).
///
/// Fence and rally plans are always empty: listed with a count of 0, an upload of 0 or a clear
/// acked `ACCEPTED`, an upload of more acked `UNSUPPORTED`. The bridge's `AUTOPILOT_VERSION`
/// advertises neither, so QGC sends neither.
#[derive(Debug)]
pub(crate) struct MissionService {
    plan: Box<dyn Missions>,
    upload: Option<Upload>,
    /// The last upload that ended, to ack again if its last item comes again.
    finished: Option<Finished>,
    /// The plan as it was at the count a ground station is reading it back from.
    download: Vec<MissionItem>,
    /// When `MISSION_CURRENT` is due again.
    progress_interval: Interval,
    /// The progress last reported.
    reported: Option<MissionProgress>,
}

/// An upload in progress.
#[derive(Debug)]
struct Upload {
    /// The uploading ground station's system and component.
    peer: (u8, u8),
    count: u16,
    items: Vec<MissionItem>,
    /// When the item due next was last asked for.
    asked_at: Instant,
    /// Times it was asked for again.
    retries: u8,
}

/// How an upload ended.
#[derive(Debug, Clone, Copy)]
struct Finished {
    peer: (u8, u8),
    last_seq: u16,
    result: MavMissionResult,
}

impl MissionService {
    /// A service keeping the plan in `plan`.
    pub(crate) fn new(plan: Box<dyn Missions>) -> Self {
        Self {
            plan,
            upload: None,
            finished: None,
            download: Vec::new(),
            progress_interval: Interval::new(PROGRESS_INTERVAL),
            reported: None,
        }
    }

    /// Keeps the plan in `plan` from now on, ending any transfer in progress.
    pub(crate) fn set_plan(&mut self, plan: Box<dyn Missions>) {
        *self = Self::new(plan);
    }

    /// Handles a `MAV_CMD_MISSION_START` or `MAV_CMD_DO_PAUSE_CONTINUE` from `sender`, with the
    /// flight controller's arm state while it is alive. Returns whether `data` was one.
    pub(crate) fn on_command_long(
        &mut self,
        sender: &MavHeader,
        data: &COMMAND_LONG_DATA,
        armed: Option<bool>,
        out: &mut Outbox,
    ) -> bool {
        let answer = match data.command {
            MavCmd::MAV_CMD_MISSION_START => match armed {
                None => Err(MavResult::MAV_RESULT_TEMPORARILY_REJECTED),
                Some(false) => {
                    out.to_gcs.push(MavMessage::STATUSTEXT(encode::statustext(
                        "mission: arm first",
                    )));
                    Err(MavResult::MAV_RESULT_DENIED)
                }
                Some(true) => self
                    .plan
                    .start(first_item(data.param1))
                    .map_err(|e| refused(&e, out)),
            },
            MavCmd::MAV_CMD_DO_PAUSE_CONTINUE => match data.param1 {
                0.0 => self.plan.pause(true).map_err(|e| refused(&e, out)),
                1.0 => self.plan.pause(false).map_err(|e| refused(&e, out)),
                _ => Err(MavResult::MAV_RESULT_DENIED),
            },
            _ => return false,
        };
        let result = answer.map_or_else(|result| result, |()| MavResult::MAV_RESULT_ACCEPTED);
        let ack = encode::command_ack(sender, data.command, result);
        out.to_gcs.push(MavMessage::COMMAND_ACK(ack));
        true
    }

    /// The ground station took control back: a mission commanding stops, and says so.
    pub(crate) fn take_over(&mut self, out: &mut Outbox) {
        if !self.plan.take_over() {
            return;
        }
        out.to_gcs.push(MavMessage::STATUSTEXT(encode::statustext(
            "mission: ground station took control",
        )));
    }

    /// Sends `MISSION_CURRENT` at `now` when the progress changed, or every
    /// [`PROGRESS_INTERVAL`]; nothing before a mission starts.
    fn report_progress(&mut self, now: Instant, out: &mut Outbox) {
        let Some(progress) = self.plan.progress() else {
            self.reported = None;
            return;
        };
        if self.reported != Some(progress) {
            self.progress_interval.start(now);
        }
        if self.progress_interval.due(now) {
            out.to_gcs
                .push(MavMessage::MISSION_CURRENT(mission_current(progress)));
        }
        self.reported = Some(progress);
    }

    /// Starts an upload of `data.count` items from `sender` at `now`.
    pub(crate) fn on_count(
        &mut self,
        sender: &MavHeader,
        data: &MISSION_COUNT_DATA,
        now: Instant,
        out: &mut Outbox,
    ) {
        if data.mission_type != MavMissionType::MAV_MISSION_TYPE_MISSION {
            let result = if data.count == 0 {
                MavMissionResult::MAV_MISSION_ACCEPTED
            } else {
                MavMissionResult::MAV_MISSION_UNSUPPORTED
            };
            ack(sender, data.mission_type, result, out);
            return;
        }
        if self.upload.as_ref().is_some_and(|u| u.peer != peer(sender)) {
            ack(
                sender,
                data.mission_type,
                MavMissionResult::MAV_MISSION_DENIED,
                out,
            );
            return;
        }
        self.upload = None;
        self.finished = None;
        if data.count == 0 {
            let result = self.replace(Vec::new());
            ack(sender, data.mission_type, result, out);
            return;
        }
        let upload = Upload {
            peer: peer(sender),
            count: data.count,
            items: Vec::new(),
            asked_at: now,
            retries: 0,
        };
        request(&upload, out);
        self.upload = Some(upload);
    }

    /// Takes item `data.seq` of the upload from `sender` at `now`.
    pub(crate) fn on_item(
        &mut self,
        sender: &MavHeader,
        data: &MISSION_ITEM_INT_DATA,
        now: Instant,
        out: &mut Outbox,
    ) {
        if data.mission_type != MavMissionType::MAV_MISSION_TYPE_MISSION {
            return;
        }
        let Some(upload) = self.upload.as_mut().filter(|u| u.peer == peer(sender)) else {
            if let Some(done) = self.finished
                && done.peer == peer(sender)
                && done.last_seq == data.seq
            {
                ack(sender, data.mission_type, done.result, out);
            }
            return;
        };
        if usize::from(data.seq) != upload.items.len() {
            upload.asked_at = now;
            request(upload, out);
            return;
        }
        let item = match MissionItem::from_mavlink(data) {
            Ok(item) => item,
            Err(e) => {
                self.finish(sender, data.seq, e.result(), out);
                return;
            }
        };
        upload.items.push(item);
        upload.asked_at = now;
        upload.retries = 0;
        if upload.items.len() < usize::from(upload.count) {
            request(upload, out);
            return;
        }
        let items = std::mem::take(&mut upload.items);
        let result = self.replace(items);
        self.finish(sender, data.seq, result, out);
    }

    /// Answers a `MISSION_REQUEST_LIST` from `sender`: the plan's count, kept as it is now for
    /// the requests that follow.
    pub(crate) fn on_request_list(
        &mut self,
        sender: &MavHeader,
        data: &MISSION_REQUEST_LIST_DATA,
        out: &mut Outbox,
    ) {
        let count = if data.mission_type == MavMissionType::MAV_MISSION_TYPE_MISSION {
            self.download = self.plan.items();
            self.download.len()
        } else {
            0
        };
        out.to_gcs
            .push(MavMessage::MISSION_COUNT(MISSION_COUNT_DATA {
                // A plan from an upload has at most `u16::MAX` items.
                count: u16::try_from(count).unwrap_or(u16::MAX),
                target_system: sender.system_id,
                target_component: sender.component_id,
                mission_type: data.mission_type,
                opaque_id: 0,
            }));
    }

    /// Answers a `MISSION_REQUEST_INT` from `sender` with the item it asks for.
    pub(crate) fn on_request(
        &self,
        sender: &MavHeader,
        data: &MISSION_REQUEST_INT_DATA,
        out: &mut Outbox,
    ) {
        if data.mission_type != MavMissionType::MAV_MISSION_TYPE_MISSION {
            ack(
                sender,
                data.mission_type,
                MavMissionResult::MAV_MISSION_INVALID_SEQUENCE,
                out,
            );
            return;
        }
        let Some(item) = self.download.get(usize::from(data.seq)) else {
            ack(
                sender,
                data.mission_type,
                MavMissionResult::MAV_MISSION_INVALID_SEQUENCE,
                out,
            );
            return;
        };
        let mut answer = item.to_mavlink(data.seq);
        answer.target_system = sender.system_id;
        answer.target_component = sender.component_id;
        out.to_gcs.push(MavMessage::MISSION_ITEM_INT(answer));
    }

    /// A ground station's `MISSION_ACK`: it has read the plan back.
    pub(crate) fn on_ack(&mut self, data: &MISSION_ACK_DATA) {
        if data.mission_type == MavMissionType::MAV_MISSION_TYPE_MISSION {
            self.download = Vec::new();
        }
    }

    /// Clears the plan for a `MISSION_CLEAR_ALL` from `sender`.
    pub(crate) fn on_clear_all(
        &mut self,
        sender: &MavHeader,
        data: &MISSION_CLEAR_ALL_DATA,
        out: &mut Outbox,
    ) {
        let result = match data.mission_type {
            MavMissionType::MAV_MISSION_TYPE_MISSION | MavMissionType::MAV_MISSION_TYPE_ALL => {
                self.upload = None;
                self.replace(Vec::new())
            }
            _ => MavMissionResult::MAV_MISSION_ACCEPTED,
        };
        ack(sender, data.mission_type, result, out);
    }

    /// Asks again for an upload's item not answered within [`ITEM_TIMEOUT`] of `now`, and ends
    /// the upload once it has asked [`MAX_RETRIES`] times.
    pub(crate) fn poll(&mut self, now: Instant, out: &mut Outbox) {
        self.report_progress(now, out);
        let Some(upload) = &mut self.upload else {
            return;
        };
        if now.saturating_duration_since(upload.asked_at) < ITEM_TIMEOUT {
            return;
        }
        if upload.retries < MAX_RETRIES {
            upload.retries += 1;
            upload.asked_at = now;
            request(upload, out);
            return;
        }
        let (system_id, component_id) = upload.peer;
        self.upload = None;
        let sender = MavHeader {
            system_id,
            component_id,
            sequence: 0,
        };
        ack(
            &sender,
            MavMissionType::MAV_MISSION_TYPE_MISSION,
            MavMissionResult::MAV_MISSION_OPERATION_CANCELLED,
            out,
        );
    }

    /// Replaces the plan with `items`: the ack that says whether it did.
    fn replace(&mut self, items: Vec<MissionItem>) -> MavMissionResult {
        match self.plan.replace(items) {
            Ok(()) => MavMissionResult::MAV_MISSION_ACCEPTED,
            Err(MissionBusy) => MavMissionResult::MAV_MISSION_DENIED,
        }
    }

    /// Ends the upload from `sender` at item `last_seq` with `result`, and acks it.
    fn finish(
        &mut self,
        sender: &MavHeader,
        last_seq: u16,
        result: MavMissionResult,
        out: &mut Outbox,
    ) {
        self.upload = None;
        self.finished = Some(Finished {
            peer: peer(sender),
            last_seq,
            result,
        });
        ack(
            sender,
            MavMissionType::MAV_MISSION_TYPE_MISSION,
            result,
            out,
        );
    }
}

/// The item `MAV_CMD_MISSION_START`'s param1 names, 0 unless a whole number in range.
fn first_item(param1: f32) -> u16 {
    if param1.fract() == 0.0 && (0.0..=f32::from(u16::MAX)).contains(&param1) {
        // A whole number in `u16`'s range.
        param1 as u16
    } else {
        0
    }
}

/// The ack for a host's refusal, its reason sent as a `STATUSTEXT` when it has one.
fn refused(refusal: &MissionRefused, out: &mut Outbox) -> MavResult {
    match refusal {
        MissionRefused::Unsupported => MavResult::MAV_RESULT_UNSUPPORTED,
        MissionRefused::NotFlying => MavResult::MAV_RESULT_DENIED,
        MissionRefused::Plan(reason) => {
            out.to_gcs
                .push(MavMessage::STATUSTEXT(encode::statustext(&format!(
                    "mission: {reason}"
                ))));
            MavResult::MAV_RESULT_DENIED
        }
    }
}

/// `MISSION_CURRENT` for `progress`. In mission mode (1) while the mission commands the vehicle,
/// suspended (2) otherwise.
fn mission_current(progress: MissionProgress) -> MISSION_CURRENT_DATA {
    let mission_state = match progress.state {
        MissionState::Active => mavlink::common::MissionState::MISSION_STATE_ACTIVE,
        MissionState::Paused | MissionState::Stopped => {
            mavlink::common::MissionState::MISSION_STATE_PAUSED
        }
        MissionState::Complete => mavlink::common::MissionState::MISSION_STATE_COMPLETE,
    };
    MISSION_CURRENT_DATA {
        seq: progress.current,
        total: progress.total,
        mission_state,
        mission_mode: if progress.state.flies() { 1 } else { 2 },
        ..MISSION_CURRENT_DATA::DEFAULT
    }
}

fn peer(header: &MavHeader) -> (u8, u8) {
    (header.system_id, header.component_id)
}

/// Asks `upload`'s ground station for the item due next.
fn request(upload: &Upload, out: &mut Outbox) {
    let (target_system, target_component) = upload.peer;
    out.to_gcs
        .push(MavMessage::MISSION_REQUEST_INT(MISSION_REQUEST_INT_DATA {
            // Below `count`, a `u16`.
            seq: u16::try_from(upload.items.len()).unwrap_or(u16::MAX),
            target_system,
            target_component,
            mission_type: MavMissionType::MAV_MISSION_TYPE_MISSION,
        }));
}

/// `MISSION_ACK` with `result` for a `mission_type` transfer, addressed back to `sender`.
fn ack(
    sender: &MavHeader,
    mission_type: MavMissionType,
    result: MavMissionResult,
    out: &mut Outbox,
) {
    out.to_gcs.push(MavMessage::MISSION_ACK(MISSION_ACK_DATA {
        target_system: sender.system_id,
        target_component: sender.component_id,
        mavtype: result,
        mission_type,
        opaque_id: 0,
    }));
}
