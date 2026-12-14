//! QGroundControl's plan file (`.plan`) read into a mission: see [`parse`].

use num_traits::FromPrimitive;
use serde::Deserialize;
use serde_json::Value;
use stable_flight_mavlink::mavlink::common::{MISSION_ITEM_INT_DATA, MavCmd, MavFrame};
use stable_flight_mavlink::mission::MissionItem;
use thiserror::Error;

#[cfg(test)]
mod tests;

/// The mission file version QGC writes and this reads (`MissionController`'s
/// `_loadJsonMissionFileV2`).
const MISSION_VERSION: u64 = 2;

/// Degrees in a `MISSION_ITEM_INT` latitude or longitude unit.
const DEGREES_E7: f64 = 1e7;

/// Why a plan file isn't a mission this pilot flies. An item is numbered from 0, as it sits in
/// the file's `mission.items`.
#[derive(Debug, Clone, PartialEq, Error)]
pub enum PlanError {
    /// Not JSON, or not shaped as a plan file.
    #[error("not a plan file: {0}")]
    Json(String),
    /// `fileType` isn't `"Plan"`.
    #[error("fileType {0:?}, not \"Plan\"")]
    FileType(String),
    /// `mission.version` isn't 2.
    #[error("mission version {0}; this reads version 2")]
    Version(u64),
    /// A complex item (survey, corridor scan, landing pattern): only QGC expands those.
    #[error("item {index}: a {kind} complex item; this flies only simple items")]
    Complex {
        /// The item's place in `mission.items`.
        index: usize,
        /// Its `complexItemType`.
        kind: String,
    },
    /// An item that isn't a mission item this pilot flies.
    #[error("item {index}: {reason}")]
    Item {
        /// The item's place in `mission.items`.
        index: usize,
        /// What is wrong with it.
        reason: String,
    },
    /// A geofence or rally points, which no mission here flies (#657).
    #[error("the plan has {0}, which this pilot doesn't fly")]
    Unflown(&'static str),
    /// More items than a mission numbers (`u16`).
    #[error("{0} items; a mission holds at most 65535")]
    TooLong(usize),
}

/// The parts of a plan file read (`PlanMasterController::_loadPlanJson`).
#[derive(Debug, Deserialize)]
#[serde(rename_all = "camelCase")]
struct PlanFile {
    file_type: String,
    mission: Mission,
    #[serde(default)]
    geo_fence: Option<Value>,
    #[serde(default)]
    rally_points: Option<Value>,
}

/// The plan file's `mission`.
#[derive(Debug, Deserialize)]
struct Mission {
    version: u64,
    items: Vec<Value>,
}

/// One `SimpleItem` (`SimpleMissionItem::load`, `MissionItem::load`): a MAVLink mission item.
#[derive(Debug, Deserialize)]
struct SimpleItem {
    command: u16,
    frame: u8,
    /// param1 to param4, then latitude, longitude, and altitude; `null` for NaN.
    params: Vec<Option<f64>>,
}

/// The mission in QGC plan file `json`, item by item as an upload of the same plan would give
/// it: each `SimpleItem` read as a `MISSION_ITEM_INT` ([`MissionItem::from_mavlink`], the same
/// checks), with its params (`null` for NaN), latitude, and longitude in degrees, and
/// altitude. The planned home, speeds, and vehicle type are ignored: home is where the flight
/// controller set it, and speeds come from the plan's speed items and `--mission-speed`.
///
/// # Errors
///
/// [`PlanError`] for a file that isn't a version 2 plan, a complex item, an item this pilot
/// doesn't fly, a geofence or rally point, or more than 65535 items.
///
/// # Examples
///
/// ```
/// use stable_flight_mavlink::mission::MissionItem;
/// use stable_flight_pilot::plan;
///
/// let file = br#"{
///     "fileType": "Plan", "version": 1, "groundStation": "QGroundControl",
///     "mission": {"version": 2, "items": [
///         {"type": "SimpleItem", "command": 22, "frame": 3, "autoContinue": true,
///          "doJumpId": 1, "params": [0, 0, 0, null, 0, 0, 10]},
///         {"type": "SimpleItem", "command": 20, "frame": 2, "autoContinue": true,
///          "doJumpId": 2, "params": [0, 0, 0, 0, 0, 0, 0]}
///     ]},
///     "geoFence": {"circles": [], "polygons": [], "version": 2},
///     "rallyPoints": {"points": [], "version": 2}
/// }"#;
/// let items = plan::parse(file)?;
/// assert!(matches!(items[0], MissionItem::Takeoff { at: None, .. }));
/// assert_eq!(items[1], MissionItem::ReturnToLaunch);
/// # Ok::<(), plan::PlanError>(())
/// ```
pub fn parse(json: &[u8]) -> Result<Vec<MissionItem>, PlanError> {
    let file: PlanFile =
        serde_json::from_slice(json).map_err(|e| PlanError::Json(e.to_string()))?;
    if file.file_type != "Plan" {
        return Err(PlanError::FileType(file.file_type));
    }
    if file.mission.version != MISSION_VERSION {
        return Err(PlanError::Version(file.mission.version));
    }
    if holds_any(file.geo_fence.as_ref(), &["circles", "polygons"]) {
        return Err(PlanError::Unflown("a geofence"));
    }
    if holds_any(file.rally_points.as_ref(), &["points"]) {
        return Err(PlanError::Unflown("rally points"));
    }
    if file.mission.items.len() > usize::from(u16::MAX) {
        return Err(PlanError::TooLong(file.mission.items.len()));
    }
    file.mission
        .items
        .iter()
        .enumerate()
        .map(|(index, item)| item_at(index, item))
        .collect()
}

/// Whether any of `section`'s `lists` (a geofence's polygons) has an entry.
fn holds_any(section: Option<&Value>, lists: &[&str]) -> bool {
    section.is_some_and(|section| {
        lists
            .iter()
            .any(|list| section[list].as_array().is_some_and(|a| !a.is_empty()))
    })
}

/// Item `index` of the file's mission.
fn item_at(index: usize, item: &Value) -> Result<MissionItem, PlanError> {
    let invalid = |reason: String| PlanError::Item { index, reason };
    match item["type"].as_str() {
        Some("SimpleItem") => {}
        Some("ComplexItem") => {
            let kind = item["complexItemType"].as_str().unwrap_or("unnamed");
            return Err(PlanError::Complex {
                index,
                kind: kind.to_owned(),
            });
        }
        other => return Err(invalid(format!("type {other:?}, not a SimpleItem"))),
    }
    let simple = SimpleItem::deserialize(item).map_err(|e| invalid(e.to_string()))?;
    let command = MavCmd::from_u16(simple.command)
        .ok_or_else(|| invalid(format!("unknown command {}", simple.command)))?;
    let frame = MavFrame::from_u8(simple.frame)
        .ok_or_else(|| invalid(format!("unknown frame {}", simple.frame)))?;
    let [p1, p2, p3, p4, latitude, longitude, altitude] =
        <[Option<f64>; 7]>::try_from(simple.params)
            .map_err(|params| invalid(format!("{} params, not 7", params.len())))?;
    let param = |value: Option<f64>| value.map_or(f32::NAN, |v| v as f32);
    let data = MISSION_ITEM_INT_DATA {
        param1: param(p1),
        param2: param(p2),
        param3: param(p3),
        param4: param(p4),
        x: degrees_e7(latitude),
        y: degrees_e7(longitude),
        z: param(altitude),
        command,
        frame,
        ..Default::default()
    };
    MissionItem::from_mavlink(&data).map_err(|e| invalid(e.to_string()))
}

/// `degrees` in `MISSION_ITEM_INT`'s units: 0 (no position) for `null` or NaN, and a value
/// past `i32` saturated, so the item's range check refuses it.
fn degrees_e7(degrees: Option<f64>) -> i32 {
    degrees.map_or(0, |d| (d * DEGREES_E7).round() as i32)
}
